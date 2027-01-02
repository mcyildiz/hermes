#include "hermes/route/kept_tracks.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <numeric>
#include <tuple>

#include "hermes/db/geometry.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

namespace {

/// A wire's center line.
struct Line {
  int layer;
  bool vertical;
  Dbu at, lo, hi;
  int track;  // the same for lines so close that their metal overlaps
};

/// Calls f(GCell index along the line, length in it) for [lo, hi) in one direction.
template <class F>
void each_part(Dbu lo, Dbu hi, Dbu origin, Dbu size, int n, F&& f) {
  const auto bin = [&](Dbu v) { return static_cast<int>(std::clamp<Dbu>((v - origin) / size, 0, n - 1)); };
  for (int k = bin(lo); lo < hi; ++k) {
    const Dbu end = k >= n - 1 ? hi : std::min(hi, origin + (k + 1) * size);
    if (end > lo) f(k, end - lo);
    lo = std::max(lo, end);
  }
}

/// How far apart two intervals are, and where: the nearest ends.
Dbu apart(Dbu a0, Dbu a1, Dbu b0, Dbu b1, Dbu& lo, Dbu& hi) {
  if (a1 < b0) return lo = a1, hi = b0, b0 - a1;
  if (b1 < a0) return lo = b1, hi = a0, a0 - b1;
  lo = hi = std::max(a0, b0);
  return 0;
}

/// Boxes of the wires that join pieces with these boxes the shortest way.
void join_pieces(const std::vector<Rect>& piece, std::vector<Rect>& out) {
  const auto gap = [&](std::size_t a, std::size_t b, Rect& r) {
    return apart(piece[a].xlo, piece[a].xhi, piece[b].xlo, piece[b].xhi, r.xlo, r.xhi) + apart(piece[a].ylo, piece[a].yhi, piece[b].ylo, piece[b].yhi, r.ylo, r.yhi);
  };
  Rect r;
  if (piece.size() > 1024) {  // one after the other, as they are sorted
    for (std::size_t i = 1; i < piece.size(); ++i)
      if (gap(i - 1, i, r) > 0) out.push_back(r);
    return;
  }
  std::vector<std::size_t> left(piece.size() - 1);
  std::iota(left.begin(), left.end(), 1);
  std::vector<std::pair<Dbu, std::size_t>> best(piece.size());
  for (std::size_t i : left) best[i] = {gap(0, i, r), 0};
  while (!left.empty()) {
    const auto it = std::min_element(left.begin(), left.end(), [&](std::size_t a, std::size_t b) { return best[a].first < best[b].first; });
    const std::size_t next = *it;
    left.erase(it);
    if (gap(best[next].second, next, r) > 0) out.push_back(r);
    for (std::size_t i : left)
      if (const Dbu q = gap(next, i, r); q < best[i].first) best[i] = {q, next};
  }
}

}  // namespace

KeptTracks::KeptTracks(const Design& d, const StoredWires& wires, const LayerStack& stack, const BinGrid& grid) : grid_(grid) {
  const auto all = wires.nets();
  const int nx = grid.nx(), ny = grid.ny();
  const std::size_t N = grid.size(), L = stack.layers.size();
  const auto of = [&](const LayerInfo& l) { return l.dir == LayerDir::Vertical; };
  // Routing layers that all run one way carry wires of both (RouteGraph).
  bool any_h = false, any_v = false;
  for (const LayerInfo& l : stack.layers)
    if (l.routable) (of(l) ? any_v : any_h) = true;
  const bool both = any_h != any_v;

  struct Part {
    std::vector<Id> nets;
    std::vector<std::uint32_t> count;  // nodes
    std::vector<std::uint8_t> crosses;
    std::vector<int> nodes;
    std::vector<Rect> gaps;
  };
  constexpr std::size_t kBlock = 2048;
  std::vector<Part> parts((all.size() + kBlock - 1) / kBlock);
  std::vector<std::atomic<std::int64_t>> h(N), v(N);
  // Made at once for all routable layers: a few numbers per GCell.
  std::vector<std::vector<std::atomic<std::int32_t>>> right, up;
  for (std::size_t l = 0; l < L; ++l) {
    right.emplace_back(stack.layers[l].routable && (both || !of(stack.layers[l])) ? N : 0);
    up.emplace_back(stack.layers[l].routable && (both || of(stack.layers[l])) ? N : 0);
  }
  const Point from = wires.from();
  const Rect& box = grid.region();

  par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
    Part& p = parts[b];
    std::vector<Line> lines;
    std::vector<std::pair<int, int>> touch;  // GCell, wire or via: to find the pieces
    std::vector<std::tuple<bool, int, int>> cross;  // upwards, GCell, layer
    std::vector<int> root, nodes;
    std::vector<Rect> piece;
    std::vector<int> of_root;
    const auto find = [&](int a) {
      while (root[static_cast<std::size_t>(a)] != a) a = root[static_cast<std::size_t>(a)] = root[static_cast<std::size_t>(root[static_cast<std::size_t>(a)])];
      return a;
    };
    for (std::size_t i = b * kBlock; i < std::min(all.size(), (b + 1) * kBlock); ++i) {
      const Id net = all[i].net;
      if (static_cast<std::size_t>(net) >= d.num_nets() || d.net(net).removed) continue;
      lines.clear();
      touch.clear();
      cross.clear();
      int shapes = 0;
      wires.each(
          i,
          [&](const WireShape& w, WireStatus st) {
            if (!wire_kept(st)) return;
            const Point lo{from.x + w.x, from.y + w.y}, hi{from.x + w.x1(), from.y + w.y1()};
            const auto [x0, y0] = grid.bin_of(lo);
            const auto [x1, y1] = grid.bin_of(hi);
            for (int y = y0; y <= y1; ++y)
              for (int x = x0; x <= x1; ++x) touch.push_back({y * nx + x, shapes});
            ++shapes;
            if (!stack.layers[w.layer].routable) return;
            lines.push_back({w.layer, w.vertical, w.vertical ? lo.x : lo.y, w.vertical ? lo.y : lo.x, w.vertical ? hi.y : hi.x, 0});
            const auto& there = w.vertical ? up[w.layer] : right[w.layer];
            if (there.empty()) return;  // against its layer: no track from GCell to GCell
            for (int x = x0; x < x1; ++x) cross.push_back({false, y0 * nx + x, w.layer});
            for (int y = y0; y < y1; ++y) cross.push_back({true, y * nx + x0, w.layer});
          },
          [&](const ViaStack& q, WireStatus st) {
            if (!wire_kept(st)) return;
            const auto [x, y] = grid.bin_of({from.x + q.x, from.y + q.y});
            touch.push_back({y * nx + x, shapes++});
          });
      if (shapes == 0) continue;

      // One track per GCell border, as the router counts a net.
      std::sort(cross.begin(), cross.end());
      cross.erase(std::unique(cross.begin(), cross.end(), [](const auto& a, const auto& c) { return std::get<0>(a) == std::get<0>(c) && std::get<1>(a) == std::get<1>(c); }), cross.end());
      for (const auto& [vertical, n, l] : cross) (vertical ? up : right)[static_cast<std::size_t>(l)][static_cast<std::size_t>(n)].fetch_add(1, std::memory_order_relaxed);

      // Length: metal that overlaps counts once.
      std::sort(lines.begin(), lines.end(), [](const Line& a, const Line& c) { return std::tie(a.layer, a.vertical, a.at) < std::tie(c.layer, c.vertical, c.at); });
      for (std::size_t k = 1; k < lines.size(); ++k) {
        const Line& a = lines[k - 1];
        Line& c = lines[k];
        const bool same = a.layer == c.layer && a.vertical == c.vertical && c.at - a.at < std::max<Dbu>(1, stack.wire_width(c.layer, d.net(net).rule));
        c.track = a.track + !same;
      }
      std::sort(lines.begin(), lines.end(), [](const Line& a, const Line& c) { return std::tie(a.track, a.lo) < std::tie(c.track, c.lo); });
      for (std::size_t k = 0; k < lines.size();) {
        const Line& a = lines[k];
        Dbu hi = a.hi;
        for (++k; k < lines.size() && lines[k].track == a.track && lines[k].lo <= hi; ++k) hi = std::max(hi, lines[k].hi);
        auto& sum = of(stack.layers[static_cast<std::size_t>(a.layer)]) ? v : h;
        const auto [x, y] = grid.bin_of(a.vertical ? Point{a.at, a.lo} : Point{a.lo, a.at});
        if (a.vertical) each_part(a.lo, hi, box.ylo, grid.bin_height(), ny, [&, x = x](int q, Dbu len) { sum[grid.index(x, q)].fetch_add(len, std::memory_order_relaxed); });
        else each_part(a.lo, hi, box.xlo, grid.bin_width(), nx, [&, y = y](int q, Dbu len) { sum[grid.index(q, y)].fetch_add(len, std::memory_order_relaxed); });
      }

      // The GCells, and the pieces: what meets in a GCell counts as joined.
      std::sort(touch.begin(), touch.end());
      root.resize(static_cast<std::size_t>(shapes));
      std::iota(root.begin(), root.end(), 0);
      nodes.clear();
      int pieces = shapes;
      for (std::size_t k = 0; k < touch.size(); ++k) {
        if (k == 0 || touch[k].first != touch[k - 1].first) {
          nodes.push_back(touch[k].first);
        } else if (const int a = find(touch[k].second), c = find(touch[k - 1].second); a != c) {
          root[static_cast<std::size_t>(a)] = c;
          --pieces;
        }
      }
      if (pieces > 1) {
        piece.clear();
        of_root.assign(static_cast<std::size_t>(shapes), -1);
        for (const auto& [n, s] : touch) {
          const Point c = grid.bin_rect(n % nx, n / nx).center();
          int& k = of_root[static_cast<std::size_t>(find(s))];
          if (k < 0) {
            k = static_cast<int>(piece.size());
            piece.push_back({c.x, c.y, c.x, c.y});
          }
          Rect& r = piece[static_cast<std::size_t>(k)];
          r = {std::min(r.xlo, c.x), std::min(r.ylo, c.y), std::max(r.xhi, c.x), std::max(r.yhi, c.y)};
        }
        join_pieces(piece, p.gaps);
      }
      p.nets.push_back(net);
      p.count.push_back(static_cast<std::uint32_t>(nodes.size()));
      p.crosses.push_back(nodes.size() > 1);
      p.nodes.insert(p.nodes.end(), nodes.begin(), nodes.end());
    }
  });

  flag_.assign(d.num_nets(), kNone);
  std::size_t nets = 0, nodes = 0;
  for (const Part& p : parts) nets += p.nets.size(), nodes += p.nodes.size();
  nets_.reserve(nets);
  begin_.reserve(nets + 1);
  node_.reserve(nodes);
  begin_.push_back(0);
  for (const Part& p : parts) {
    for (std::size_t i = 0; i < p.nets.size(); ++i) {
      nets_.push_back(p.nets[i]);
      begin_.push_back(begin_.back() + p.count[i]);
      flag_[static_cast<std::size_t>(p.nets[i])] = p.crosses[i] ? kCrosses : kInside;
    }
    node_.insert(node_.end(), p.nodes.begin(), p.nodes.end());
    gaps_.insert(gaps_.end(), p.gaps.begin(), p.gaps.end());
  }
  const auto plain = [&](auto& from_, auto& to) {
    to.resize(from_.size());
    for (std::size_t k = 0; k < to.size(); ++k) to[k] = from_[k].load(std::memory_order_relaxed);
  };
  plain(h, len_h_);
  plain(v, len_v_);
  right_.resize(L);
  up_.resize(L);
  for (std::size_t l = 0; l < L; ++l) plain(right[l], right_[l]), plain(up[l], up_[l]);
}

std::span<const int> KeptTracks::nodes(Id net) const {
  if (!has(net)) return {};
  const auto i = static_cast<std::size_t>(std::lower_bound(nets_.begin(), nets_.end(), net) - nets_.begin());
  return std::span(node_).subspan(begin_[i], begin_[i + 1] - begin_[i]);
}

void KeptTracks::take_from(RouteGraph& g) const {
  for (const bool upwards : {false, true})
    for (int l : upwards ? g.v_layers() : g.h_layers()) {
      const auto& n = (upwards ? up_ : right_)[static_cast<std::size_t>(l)];
      for (int y = 0; y < (n.empty() ? 0 : g.ny() - upwards); ++y)
        for (int x = 0; x < g.nx() - !upwards; ++x)
          if (const std::int32_t k = n[static_cast<std::size_t>(g.node(x, y))]; k > 0) g.take_tracks(l, upwards ? g.v_edge(x, y) : g.h_edge(x, y), static_cast<float>(k));
    }
}

void KeptTracks::add_to(CongestionMap& map, bool tracks) const {
  const double fh = tracks ? 1.0 / static_cast<double>(grid_.bin_width()) : 1.0, fv = tracks ? 1.0 / static_cast<double>(grid_.bin_height()) : 1.0;
  for (int y = 0; y < grid_.ny(); ++y)
    for (int x = 0; x < grid_.nx(); ++x) {
      const std::size_t k = grid_.index(x, y);
      if (len_h_[k] + len_v_[k] > 0) map.add_demand(x, y, fh * static_cast<double>(len_h_[k]) + fv * static_cast<double>(len_v_[k]));
    }
}

void KeptTracks::open_boxes(const Design& d, std::size_t i, std::vector<Rect>& out) const {
  const auto pins = d.net_pins(nets_[i]);
  if (pins.size() < 2) return;
  const int nx = grid_.nx();
  const int* const a = node_.data() + begin_[i];
  const int* const b = node_.data() + begin_[i + 1];
  // Either each open pin has its own way to the wires, or one wire goes to all of them.
  const std::size_t first = out.size();
  Rect all{std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::min(), std::numeric_limits<Dbu>::min()};
  Dbu sum = 0, least = std::numeric_limits<Dbu>::max();
  Rect nearest{};
  for (Id q : pins) {
    const Point p = pin_location(d, q);
    const auto [px, py] = grid_.bin_of(p);
    const int* const at = std::lower_bound(a, b, py * nx + px);
    if (at != b && *at == py * nx + px) continue;
    Dbu best = std::numeric_limits<Dbu>::max();
    Point to = p;
    const auto offer = [&](const int* n) {
      const Rect r = grid_.bin_rect(*n % nx, *n / nx);
      const Point c{std::clamp(p.x, r.xlo, r.xhi), std::clamp(p.y, r.ylo, r.yhi)};
      if (const Dbu q2 = std::abs(c.x - p.x) + std::abs(c.y - p.y); q2 < best) best = q2, to = c;
    };
    // By rows, away from the pin's: in each, the nearest on both sides.
    const auto row = [&](int y, const int* lo, const int* hi) {
      const int* const m = std::lower_bound(lo, hi, y * nx + px);
      if (m != hi) offer(m);
      if (m != lo) offer(m - 1);
    };
    for (const int* k = at; k != b;) {  // this row's rest and up
      const int y = *k / nx;
      if (y > py && grid_.bin_rect(0, y).ylo - p.y >= best) break;
      const int* const end = std::lower_bound(k, b, (y + 1) * nx);
      row(y, k, end);
      k = end;
    }
    for (const int* k = at; k != a;) {
      const int y = *(k - 1) / nx;
      if (y < py && p.y - grid_.bin_rect(0, y).yhi >= best) break;
      const int* const begin = std::lower_bound(a, k, y * nx);
      row(y, begin, k);
      k = begin;
    }
    const Rect r{std::min(p.x, to.x), std::min(p.y, to.y), std::max(p.x, to.x), std::max(p.y, to.y)};
    out.push_back(r);
    sum += best;
    if (best < least) least = best, nearest = r;
    all = {std::min(all.xlo, p.x), std::min(all.ylo, p.y), std::max(all.xhi, p.x), std::max(all.yhi, p.y)};
  }
  if (out.size() < first + 2) return;
  all = {std::min(all.xlo, nearest.xlo), std::min(all.ylo, nearest.ylo), std::max(all.xhi, nearest.xhi), std::max(all.yhi, nearest.yhi)};
  if (all.width() + all.height() >= sum) return;
  out.resize(first);
  out.push_back(all);
}

RudyNets KeptTracks::still_needed(const Design& d) const {
  RudyNets r;
  r.skip = flag_;
  constexpr std::size_t kBlock = 4096;
  std::vector<std::vector<Rect>> part((nets_.size() + kBlock - 1) / kBlock);
  par::parallel_for_each(0, part.size(), [&](std::size_t b) {
    for (std::size_t i = b * kBlock; i < std::min(nets_.size(), (b + 1) * kBlock); ++i) open_boxes(d, i, part[b]);
  });
  r.boxes = gaps_;
  for (const auto& p : part) r.boxes.insert(r.boxes.end(), p.begin(), p.end());
  return r;
}

std::size_t KeptTracks::memory_bytes() const {
  const auto of = [](const auto& v) { return v.capacity() * sizeof(v[0]); };
  std::size_t n = of(flag_) + of(nets_) + of(begin_) + of(node_) + of(gaps_) + of(len_h_) + of(len_v_);
  for (const auto& v : right_) n += of(v);
  for (const auto& v : up_) n += of(v);
  return n;
}

}  // namespace hermes
