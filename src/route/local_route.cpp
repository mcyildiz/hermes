#include "local_route.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "net_tree.hpp"

namespace hermes {

long long LocalRoute::length() const {
  long long s = 0;
  for (const WireSegment& w : wires) s += (w.b.x - w.a.x) + (w.b.y - w.a.y);
  return s;
}

std::uint32_t LocalRoute::via_count() const {
  std::uint32_t n = 0;
  for (const ViaShape& v : vias) n += static_cast<std::uint32_t>(v.to - v.from);
  return n;
}

namespace {
/// A piece of wire: from lo to hi along its direction, at `at` across it.
struct Run {
  int at, lo, hi;
  bool operator<(const Run& o) const { return at != o.at ? at < o.at : lo != o.lo ? lo < o.lo : hi < o.hi; }
};
/// A place where a wire ends or a pin sits, and one layer needed there.
struct Stop {
  int x, y, layer;
  bool operator<(const Stop& o) const { return y != o.y ? y < o.y : x != o.x ? x < o.x : layer < o.layer; }
};

/// Joins runs that overlap or touch.
void merge(std::vector<Run>& r) {
  std::sort(r.begin(), r.end());
  std::size_t w = 0;
  for (std::size_t i = 0; i < r.size(); ++i) {
    if (w > 0 && r[w - 1].at == r[i].at && r[i].lo <= r[w - 1].hi)
      r[w - 1].hi = std::max(r[w - 1].hi, r[i].hi);
    else
      r[w++] = r[i];
  }
  r.resize(w);
}
}  // namespace

void route_local(std::span<const Point> pins, int h_layer, int v_layer, LocalRoute& out) {
  out.wires.clear();
  out.vias.clear();
  if (pins.size() < 2) return;
  Point o = pins[0];
  for (const Point& p : pins) o = {std::min(o.x, p.x), std::min(o.y, p.y)};
  thread_local std::vector<TreePoint> pts;
  pts.clear();
  for (const Point& p : pins) pts.push_back({static_cast<int>(p.x - o.x), static_cast<int>(p.y - o.y)});
  std::sort(pts.begin(), pts.end(), [](TreePoint a, TreePoint b) { return a.y != b.y ? a.y < b.y : a.x < b.x; });
  pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
  if (pts.size() < 2) return;

  const NetTree t = steiner_tree(pts);
  thread_local std::vector<char> vertical_first;
  choose_l_shapes(t, [](std::size_t, bool) { return 0.0; }, vertical_first);

  thread_local std::vector<Run> hs, vs;
  thread_local std::vector<Stop> stops;
  hs.clear();
  vs.clear();
  stops.clear();
  for (int i = 0; i < t.pins; ++i) stops.push_back({t.pts[static_cast<std::size_t>(i)].x, t.pts[static_cast<std::size_t>(i)].y, 0});
  auto horizontal = [&](int y, int a, int b) {
    if (a == b) return;
    hs.push_back({y, std::min(a, b), std::max(a, b)});
    stops.push_back({a, y, h_layer});
    stops.push_back({b, y, h_layer});
  };
  auto vertical = [&](int x, int a, int b) {
    if (a == b) return;
    vs.push_back({x, std::min(a, b), std::max(a, b)});
    stops.push_back({x, a, v_layer});
    stops.push_back({x, b, v_layer});
  };
  for (std::size_t i = 0; i < t.edges.size(); ++i) {
    const TreePoint a = t.pts[static_cast<std::size_t>(t.edges[i].first)], b = t.pts[static_cast<std::size_t>(t.edges[i].second)];
    if (vertical_first[i]) {
      vertical(a.x, a.y, b.y);
      horizontal(b.y, a.x, b.x);
    } else {
      horizontal(a.y, a.x, b.x);
      vertical(b.x, a.y, b.y);
    }
  }
  merge(hs);
  merge(vs);
  for (const Run& r : hs) out.wires.push_back({{o.x + r.lo, o.y + r.at}, {o.x + r.hi, o.y + r.at}, h_layer, 0});
  for (const Run& r : vs) out.wires.push_back({{o.x + r.at, o.y + r.lo}, {o.x + r.at, o.y + r.hi}, v_layer, 0});
  // Where wires of both layers end at one point, or a wire meets a pin.
  std::sort(stops.begin(), stops.end());
  for (std::size_t i = 0; i < stops.size();) {
    std::size_t j = i + 1;
    while (j < stops.size() && stops[j].x == stops[i].x && stops[j].y == stops[i].y) ++j;
    if (stops[j - 1].layer > stops[i].layer)
      out.vias.push_back({{o.x + stops[i].x, o.y + stops[i].y}, stops[i].layer, stops[j - 1].layer});
    i = j;
  }
}

namespace {

/// Consecutive runs in one row or column: one coordinate for all of them.
struct Line {
  int at, lo, hi;      // GCells
  int r0, r1;          // its runs [r0, r1)
  Dbu c = 0;           // where it runs, across its direction
  Dbu from = 0, to = 0;  // its ends, along its direction
};
struct Junction {
  int h, v;  // lines
};
struct Pull {
  int line;
  Dbu at;
  bool pin;
};
/// A wire inside the current GCell.
struct Seg {
  bool h;
  Dbu at, a, b;  // across; from a to b along
  int layer;
  int line, end;  // of a Line: its index, and which end lies here (bit 0: from, bit 1: to)
  Point nearest(Point p) const {
    return h ? Point{std::clamp(p.x, a, b), at} : Point{at, std::clamp(p.y, a, b)};
  }
};
struct Piece {
  int layer;
  bool h;
  Dbu at, a, b;
  bool operator<(const Piece& o) const {
    if (h != o.h) return h;
    if (layer != o.layer) return layer < o.layer;
    return at != o.at ? at < o.at : a != o.a ? a < o.a : b < o.b;
  }
};
/// As Stop, with the place in one number (from `corner`): faster to sort.
struct PStop {
  std::uint64_t at;  // y, x
  int layer;
  bool operator<(const PStop& o) const { return at != o.at ? at < o.at : layer < o.layer; }
};
Dbu gap(Point a, Point b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

struct PinRouter {
  std::vector<Line> lines;
  std::vector<Dbu> cut;  // per run: where it hands over to the next run of its line
  std::vector<Junction> joints;
  std::vector<Pull> pulls;
  std::vector<Seg> segs;
  std::vector<Piece> pieces;
  std::vector<PStop> stops, kept;  // of the last draw(); of the wires kept so far
  Point corner;
  void stop(Dbu x, Dbu y, int layer) {
    stops.push_back({static_cast<std::uint64_t>(y - corner.y) << 32 | static_cast<std::uint64_t>(x - corner.x), layer});
  }
  struct Pin {
    int gx, gy, h, v;
    Point p;
  };
  std::vector<Pin> pin;
  struct Best {
    Dbu d;
    int seg;
  };
  std::vector<Best> best;
  std::vector<int> open;
  std::vector<Pull> fixed, joined;  // pulls of other lines; pins that joined a line directly
  LocalRoute next;

  void run(const BinGrid& g, std::span<const GcellRun> runs, std::span<const Point> pins, int hl, int vl,
           std::uint32_t seed, LocalRoute& out);
  void draw(const BinGrid& g, std::span<const GcellRun> runs, int nh, int hl, int vl, LocalRoute& out);
  void place_lines(const BinGrid& g, int nh, std::uint32_t seed);
  void connect_pins(const BinGrid& g, std::span<const GcellRun> runs, std::size_t lo, std::size_t hi, int hl, int vl);
};

/// Lowest and highest position inside GCell column / row i.
std::pair<Dbu, Dbu> span_x(const BinGrid& g, int i) {
  const Rect r = g.bin_rect(i, 0);
  return {r.xlo, std::max(r.xlo, r.xhi - 1)};
}
std::pair<Dbu, Dbu> span_y(const BinGrid& g, int i) {
  const Rect r = g.bin_rect(0, i);
  return {r.ylo, std::max(r.ylo, r.yhi - 1)};
}

/// Every line to the median of what it connects to: that is where the wires
/// across it are shortest. A line of the other direction that ends on it
/// pulls it all the way toward its side; one that goes through does not pull.
void PinRouter::place_lines(const BinGrid& g, int nh, std::uint32_t seed) {
  std::sort(pulls.begin(), pulls.end(), [](const Pull& a, const Pull& b) {
    return a.line != b.line ? a.line < b.line : a.at != b.at ? a.at < b.at : a.pin > b.pin;
  });
  std::size_t k = 0;
  for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
    const std::size_t k0 = k;
    while (k < pulls.size() && pulls[k].line == i) ++k;
    Line& l = lines[static_cast<std::size_t>(i)];
    auto [a, b] = i < nh ? span_y(g, l.at) : span_x(g, l.at);
    bool pa = false, pb = false;
    if (k > k0) {
      const Pull &x = pulls[k0 + (k - k0 - 1) / 2], &y = pulls[k0 + (k - k0) / 2];
      a = x.at;
      b = y.at;
      pa = x.pin;
      pb = y.pin;
    }
    if (a == b || pa) {
      l.c = a;
    } else if (pb) {
      l.c = b;
    } else {  // any place between is as short: spread the nets
      const double u = (static_cast<double>(seed) + 1.0) * (i < nh ? 0.5698402909980532 : 0.7548776662466927);
      l.c = a + static_cast<Dbu>((u - std::floor(u)) * static_cast<double>(b - a));
    }
  }
}

/// Connects pin[lo, hi), all in one GCell, to the wires there: the closest
/// pin first, each to the nearest wire so far.
void PinRouter::connect_pins(const BinGrid& g, std::span<const GcellRun> runs, std::size_t lo, std::size_t hi, int hl,
                             int vl) {
  const int gx = pin[lo].gx, gy = pin[lo].gy;
  segs.clear();
  auto add_line = [&](int li, bool h, int node) {
    const Line& l = lines[static_cast<std::size_t>(li)];
    const auto [c0, c1] = h ? span_x(g, node) : span_y(g, node);
    for (int r = l.r0; r < l.r1; ++r) {
      const GcellRun& q = runs[static_cast<std::size_t>(r)];
      if (q.hi < node) continue;
      if (q.lo > node) break;
      Seg s{h, l.c, r == l.r0 ? l.from : cut[static_cast<std::size_t>(r - 1)],
            r + 1 == l.r1 ? l.to : cut[static_cast<std::size_t>(r)], q.layer, li, 0};
      if (l.lo == node && r == l.r0) s.end |= 1;
      else s.a = std::max(s.a, c0);
      if (l.hi == node && r + 1 == l.r1) s.end |= 2;
      else s.b = std::min(s.b, c1 + 1);
      if (s.a <= s.b) segs.push_back(s);
    }
  };
  if (pin[lo].h >= 0) add_line(pin[lo].h, true, gx);
  if (pin[lo].v >= 0) add_line(pin[lo].v, false, gy);

  best.assign(hi - lo, {std::numeric_limits<Dbu>::max(), -1});
  open.clear();
  auto offer = [&](std::size_t i, int s) {
    const Dbu d = gap(pin[lo + i].p, segs[static_cast<std::size_t>(s)].nearest(pin[lo + i].p));
    if (d < best[i].d) best[i] = {d, s};
  };
  for (std::size_t i = 0; i < hi - lo; ++i) {
    for (int s = 0; s < static_cast<int>(segs.size()); ++s) offer(i, s);
    open.push_back(static_cast<int>(i));
    stop(pin[lo + i].p.x, pin[lo + i].p.y, 0);
  }
  while (!open.empty()) {
    std::size_t m = 0;
    for (std::size_t k = 1; k < open.size(); ++k)
      if (best[static_cast<std::size_t>(open[k])].d < best[static_cast<std::size_t>(open[m])].d) m = k;
    const auto i = static_cast<std::size_t>(open[m]);
    open.erase(open.begin() + static_cast<std::ptrdiff_t>(m));
    const Point p = pin[lo + i].p;
    const int si = best[i].seg;
    const Seg s = segs[static_cast<std::size_t>(si)];
    const Point q = s.nearest(p);
    stop(q.x, q.y, s.layer);
    if (s.line >= 0) {
      const auto [a, b] = s.h ? span_y(g, gy) : span_x(g, gx);
      joined.push_back({s.line, std::clamp(s.h ? p.y : p.x, a, b), true});
    }
    if (q == p) continue;
    const std::size_t first = segs.size();
    auto wire = [&](Point a, Point b, int layer) {
      if (a == b) return;
      const bool h = a.y == b.y;
      segs.push_back({h, h ? a.y : a.x, h ? std::min(a.x, b.x) : std::min(a.y, b.y), h ? std::max(a.x, b.x) : std::max(a.y, b.y), layer, -1, 0});
    };
    // Straight on along the wire first, or away from it first.
    const Point on = s.h ? Point{p.x, q.y} : Point{q.x, p.y}, off = s.h ? Point{q.x, p.y} : Point{p.x, q.y};
    const int across = s.h ? vl : hl, along = s.h ? hl : vl;
    bool straight = true;
    if (q.x != p.x && q.y != p.y && !open.empty() && open.size() <= 64) {
      Dbu c_on = 0, c_off = 0;
      auto seg_gap = [](Point z, Point a, Point b) {
        return gap(z, {std::clamp(z.x, std::min(a.x, b.x), std::max(a.x, b.x)), std::clamp(z.y, std::min(a.y, b.y), std::max(a.y, b.y))});
      };
      for (int k : open) {
        const Point z = pin[lo + static_cast<std::size_t>(k)].p;
        const Dbu d = best[static_cast<std::size_t>(k)].d;
        c_on += std::min({d, seg_gap(z, q, on), seg_gap(z, on, p)});
        c_off += std::min({d, seg_gap(z, q, off), seg_gap(z, off, p)});
      }
      straight = c_on <= c_off;
    }
    if (straight) {
      if (q != on) {
        // The end of a line moves; other wires grow by a piece.
        const bool low = s.h ? on.x < q.x : on.y < q.y;
        if (s.line >= 0 && (s.end & (low ? 1 : 2))) {
          Line& l = lines[static_cast<std::size_t>(s.line)];
          Seg& e = segs[static_cast<std::size_t>(si)];
          const Dbu to = s.h ? on.x : on.y;
          (low ? l.from : l.to) = to;
          (low ? e.a : e.b) = to;
          for (int k : open) offer(static_cast<std::size_t>(k), si);
          stop(on.x, on.y, s.layer);
        } else {
          wire(q, on, s.layer);
        }
      }
      wire(on, p, across);
    } else {
      wire(q, off, across);
      wire(off, p, along);
    }
    for (std::size_t n = first; n < segs.size(); ++n) {
      const Seg& e = segs[n];
      pieces.push_back({e.layer, e.h, e.at, e.a, e.b});
      if (e.h) {
        stop(e.a, e.at, e.layer);
        stop(e.b, e.at, e.layer);
      } else {
        stop(e.at, e.a, e.layer);
        stop(e.at, e.b, e.layer);
      }
      for (int k : open) offer(static_cast<std::size_t>(k), static_cast<int>(n));
    }
  }
}

void PinRouter::run(const BinGrid& g, std::span<const GcellRun> runs, std::span<const Point> pins, int hl, int vl,
                    std::uint32_t seed, LocalRoute& out) {
  corner = Point{g.region().xlo, g.region().ylo} - Point{1 << 30, 1 << 30};  // pins may be outside
  lines.clear();
  joints.clear();
  pin.clear();
  int nh = 0;
  for (std::size_t r = 0; r < runs.size(); ++r) {
    const GcellRun& q = runs[r];
    if (r > 0 && runs[r - 1].horizontal == q.horizontal && runs[r - 1].at == q.at && runs[r - 1].hi == q.lo) {
      lines.back().hi = q.hi;
      lines.back().r1 = static_cast<int>(r) + 1;
      continue;
    }
    lines.push_back({q.at, q.lo, q.hi, static_cast<int>(r), static_cast<int>(r) + 1});
    nh += q.horizontal;
  }
  const int nl = static_cast<int>(lines.size());
  // The line through a GCell: `at` across, `n` along; -1 if none.
  auto find = [&](int a, int b, int at, int n) {
    const auto it = std::upper_bound(lines.begin() + a, lines.begin() + b, std::pair{at, n},
                                     [](const std::pair<int, int>& k, const Line& l) { return k.first != l.at ? k.first < l.at : k.second < l.lo; });
    if (it == lines.begin() + a) return -1;
    const Line& l = *(it - 1);
    return l.at == at && l.lo <= n && n <= l.hi ? static_cast<int>(it - lines.begin()) - 1 : -1;
  };
  pulls.clear();
  if (nh < nl)
    for (int h = 0; h < nh; ++h) {
      const Line& a = lines[static_cast<std::size_t>(h)];
      for (int x = a.lo; x <= a.hi; ++x) {
        const int v = find(nh, nl, x, a.at);
        if (v < 0) continue;
        const Line& b = lines[static_cast<std::size_t>(v)];
        joints.push_back({h, v});
        if (b.lo == a.at) pulls.push_back({h, span_y(g, a.at).second, false});
        if (b.hi == a.at) pulls.push_back({h, span_y(g, a.at).first, false});
        if (a.lo == x) pulls.push_back({v, span_x(g, x).second, false});
        if (a.hi == x) pulls.push_back({v, span_x(g, x).first, false});
      }
    }
  for (const Point& p : pins) {
    const auto [x, y] = g.bin_of(p);
    const int h = find(0, nh, y, x), v = find(nh, nl, x, y);
    if (h >= 0 || v >= 0) pin.push_back({x, y, h, v, p});
  }
  std::sort(pin.begin(), pin.end(), [](const Pin& a, const Pin& b) {
    return a.gy != b.gy ? a.gy < b.gy : a.gx != b.gx ? a.gx < b.gx : a.p.y != b.p.y ? a.p.y < b.p.y : a.p.x < b.p.x;
  });
  pin.erase(std::unique(pin.begin(), pin.end(), [](const Pin& a, const Pin& b) { return a.p == b.p; }), pin.end());
  // Pins pull the line they join; where a GCell has both kinds, the nearer
  // one, known once the lines are placed.
  const std::size_t base = pulls.size();
  bool both = false;
  auto pull_pins = [&](bool placed) {
    for (const Pin& p : pin) {
      int l = p.h >= 0 ? p.h : p.v;
      if (p.h >= 0 && p.v >= 0) {
        both = true;
        if (!placed) continue;
        if (std::abs(p.p.x - lines[static_cast<std::size_t>(p.v)].c) < std::abs(p.p.y - lines[static_cast<std::size_t>(p.h)].c)) l = p.v;
      }
      const auto [a, b] = l < nh ? span_y(g, p.gy) : span_x(g, p.gx);
      pulls.push_back({l, std::clamp(l < nh ? p.p.y : p.p.x, a, b), true});
    }
  };
  fixed.assign(pulls.begin(), pulls.begin() + static_cast<std::ptrdiff_t>(base));
  pull_pins(false);
  place_lines(g, nh, seed);
  for (int pass = 0; both && pass < 2; ++pass) {
    pulls.assign(fixed.begin(), fixed.end());
    pull_pins(true);
    place_lines(g, nh, seed);
  }
  draw(g, runs, nh, hl, vl, out);
  std::swap(kept, stops);
  // Again with only the pins that joined a line directly: the others reach it
  // over their neighbors' wire. Kept while the net gets shorter.
  long long len = out.length();
  for (int pass = 0; pass < 3 && joined.size() > 1; ++pass) {
    pulls.assign(fixed.begin(), fixed.end());
    pulls.insert(pulls.end(), joined.begin(), joined.end());
    place_lines(g, nh, seed);
    draw(g, runs, nh, hl, vl, next);
    const long long l = next.length();
    if (l >= len) break;
    len = l;
    std::swap(out.wires, next.wires);
    std::swap(kept, stops);
  }
  // Vias where layers meet.
  out.vias.clear();
  std::sort(kept.begin(), kept.end());
  for (std::size_t i = 0; i < kept.size();) {
    std::size_t j = i + 1;
    while (j < kept.size() && kept[j].at == kept[i].at) ++j;
    if (kept[j - 1].layer > kept[i].layer)
      out.vias.push_back({corner + Point{static_cast<Dbu>(kept[i].at & 0xffffffffu), static_cast<Dbu>(kept[i].at >> 32)},
                          kept[i].layer, kept[j - 1].layer});
    i = j;
  }
}

/// The wires for the lines as placed, and the stops for their vias.
void PinRouter::draw(const BinGrid& g, std::span<const GcellRun> runs, int nh, int hl, int vl, LocalRoute& out) {
  const int nl = static_cast<int>(lines.size());
  out.wires.clear();
  pieces.clear();
  stops.clear();
  joined.clear();
  // Ends: at the border of the last GCell, or on the line met there. Pins
  // move them further when they join.
  for (int i = 0; i < nl; ++i) {
    Line& l = lines[static_cast<std::size_t>(i)];
    l.from = i < nh ? span_x(g, l.lo + 1).first : span_y(g, l.lo + 1).first;
    l.to = i < nh ? span_x(g, l.hi).first : span_y(g, l.hi).first;
  }
  cut.assign(runs.size(), std::numeric_limits<Dbu>::min());
  auto run_at = [&](const Line& l, int n) {
    int r = l.r0;
    while (runs[static_cast<std::size_t>(r)].hi < n) ++r;
    return r;
  };
  for (const Junction& j : joints) {
    Line &h = lines[static_cast<std::size_t>(j.h)], &v = lines[static_cast<std::size_t>(j.v)];
    if (h.lo == v.at) h.from = v.c;
    if (h.hi == v.at) h.to = v.c;
    if (v.lo == h.at) v.from = h.c;
    if (v.hi == h.at) v.to = h.c;
    const int rh = run_at(h, v.at), rv = run_at(v, h.at);
    stop(v.c, h.c, runs[static_cast<std::size_t>(rh)].layer);
    stop(v.c, h.c, runs[static_cast<std::size_t>(rv)].layer);
    if (runs[static_cast<std::size_t>(rh)].hi == v.at) cut[static_cast<std::size_t>(rh)] = v.c;
    if (runs[static_cast<std::size_t>(rv)].hi == h.at) cut[static_cast<std::size_t>(rv)] = h.c;
  }
  for (int i = 0; i < nl; ++i) {
    const Line& l = lines[static_cast<std::size_t>(i)];
    for (int r = l.r0; r + 1 < l.r1; ++r) {
      Dbu& c = cut[static_cast<std::size_t>(r)];
      if (c == std::numeric_limits<Dbu>::min()) {
        const auto [a, b] = i < nh ? span_x(g, runs[static_cast<std::size_t>(r)].hi) : span_y(g, runs[static_cast<std::size_t>(r)].hi);
        c = a + (b - a) / 2;
      }
      for (int k : {r, r + 1}) stop(i < nh ? c : l.c, i < nh ? l.c : c, runs[static_cast<std::size_t>(k)].layer);
    }
  }
  for (std::size_t a = 0; a < pin.size();) {
    std::size_t b = a + 1;
    while (b < pin.size() && pin[b].gx == pin[a].gx && pin[b].gy == pin[a].gy) ++b;
    connect_pins(g, runs, a, b, hl, vl);
    a = b;
  }
  for (int i = 0; i < nl; ++i) {
    const Line& l = lines[static_cast<std::size_t>(i)];
    for (int r = l.r0; r < l.r1; ++r) {
      const Dbu a = r == l.r0 ? l.from : cut[static_cast<std::size_t>(r - 1)], b = r + 1 == l.r1 ? l.to : cut[static_cast<std::size_t>(r)];
      if (a < b) pieces.push_back({runs[static_cast<std::size_t>(r)].layer, i < nh, l.c, a, b});
    }
  }
  // Joined pieces.
  std::sort(pieces.begin(), pieces.end());
  for (std::size_t i = 0; i < pieces.size();) {
    Piece p = pieces[i++];
    while (i < pieces.size() && pieces[i].h == p.h && pieces[i].layer == p.layer && pieces[i].at == p.at && pieces[i].a <= p.b)
      p.b = std::max(p.b, pieces[i++].b);
    if (p.h) out.wires.push_back({{p.a, p.at}, {p.b, p.at}, p.layer, 0});
    else out.wires.push_back({{p.at, p.a}, {p.at, p.b}, p.layer, 0});
  }
}

}  // namespace

void route_pins(const BinGrid& grid, std::span<const GcellRun> runs, std::span<const Point> pins, int h_layer,
                int v_layer, std::uint32_t seed, LocalRoute& out) {
  thread_local PinRouter r;
  r.run(grid, runs, pins, h_layer, v_layer, seed, out);
}

}  // namespace hermes
