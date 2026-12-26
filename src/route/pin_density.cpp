#include "hermes/route/pin_density.hpp"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <memory>
#include <tuple>

#include "hermes/db/geometry.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/route/pin_access.hpp"
#include "hermes/route/tracks.hpp"

namespace hermes {

namespace {
/// How many nets can leave GCell n if they start below the routing layers, or
/// on layer l or above (high[l][n] of them).
struct Leave {
  double tracks;  // vias take tracks, but one always fits
  double room;    // they must fit, too
};
Leave can_leave(const RouteGraph& g, int n, const std::vector<std::vector<int>>& high) {
  // From the top: with `t` nets on the layers above, a layer takes as many as
  // its tracks less their vias. One via costs less than the track of a wire,
  // so more nets above is always better.
  Leave t{0.0, 0.0};
  for (int l = g.num_layers() - 1; l >= 0; --l) {
    std::uint32_t edge[4];
    int m = 0;
    g.for_each_edge_at(l, n, [&](std::uint32_t e) { edge[m++] = e; });
    if (m == 0) continue;
    // A net may also use a wire here on its way up.
    const double via = std::min<double>(g.stack_tracks(l), 1.0 / m);
    const double free = high.empty() ? 0.0 : high[static_cast<std::size_t>(l)][static_cast<std::size_t>(n)];
    const auto left = [&](double above) {
      double c = 0.0;
      for (int i = 0; i < m; ++i)
        c += std::clamp<double>(g.layer_open(l, edge[i]) - via * std::max(0.0, above - free), 0.0, g.layer_cap(l, edge[i]));
      return c;
    };
    t.tracks += left(t.tracks);
    if (via > 0.0 && !g.via_room().empty()) t.room = std::min(t.room, free + g.via_room()[static_cast<std::size_t>(l)][static_cast<std::size_t>(n)] / via);
    t.room += left(t.room);
  }
  return t;
}
}  // namespace

DenseSpots find_dense_spots(const RouteGraph& g, std::size_t num_nets, const NetPinNodes& pins, const DenseSpotOptions& o,
                            const std::vector<std::vector<int>>& high) {
  DenseSpots res;
  const int nx = g.nx(), ny = g.ny(), K = std::min({o.max_size, nx, ny});
  const std::size_t N = g.num_nodes();
  // Nets with a pin in each GCell, as sums over [0, x) x [0, y): a window has
  // no more nets than this.
  std::vector<std::int64_t> sum;
  const auto at = [&](int x, int y) -> std::int64_t& { return sum[static_cast<std::size_t>(y) * (nx + 1) + x]; };
  if (!o.routed) {
    std::vector<std::atomic<int>> count(N);
    par::parallel_for(0, num_nets, 1024, [&](std::size_t lo, std::size_t hi) {
      std::vector<int> p;
      for (std::size_t n = lo; n < hi; ++n) {
        pins(static_cast<Id>(n), p);
        if (p.size() < 2) continue;
        for (int v : p) count[static_cast<std::size_t>(v)].fetch_add(1, std::memory_order_relaxed);
      }
    });
    sum.assign(static_cast<std::size_t>(nx + 1) * (ny + 1), 0);
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x)
        at(x + 1, y + 1) = at(x, y + 1) + at(x + 1, y) - at(x, y) + count[static_cast<std::size_t>(g.node(x, y))].load(std::memory_order_relaxed);
  }

  const bool vias = o.vias && !g.has_stacks();
  std::vector<double> room(vias ? N : 0);  // can_leave(); used where `cand` has the GCell

  // Windows that may have too many nets.
  std::vector<DenseSpot> cand;
  for (int k = 1; k <= K; k = !o.coarse || k < 2 ? k + (o.near.empty() ? 1 : std::max(1, k / 16)) : (k & (k - 1)) ? k / 3 * 4 : k / 2 * 3) {
    const int step = std::max(1, o.coarse ? k / 4 : !o.near.empty() ? k / 16 : 1);
    std::vector<std::uint8_t> wanted;  // [y][x], with `near`
    bool any = o.near.empty();
    for (const DenseSpot& s : o.near) {
      const int m = s.size / 4;
      if (std::abs(k - s.size) > m) continue;
      any = true;
      wanted.resize(N, 0);
      for (int y = std::max(0, s.y - m); y <= std::min(ny - k, s.y + m); ++y)
        for (int x = std::max(0, s.x - m); x <= std::min(nx - k, s.x + m); ++x) wanted[static_cast<std::size_t>(g.node(x, y))] = 1;
    }
    if (!any) continue;
    std::vector<std::vector<DenseSpot>> rows(static_cast<std::size_t>((ny - k) / step + 1));
    par::parallel_for_each(0, rows.size(), [&](std::size_t r) {
      const int y = static_cast<int>(r) * step;
      for (int x = 0; x + k <= nx; x += step) {
        if (!wanted.empty() && !wanted[static_cast<std::size_t>(g.node(x, y))]) continue;
        double cap = 0.0, use = 0.0;
        for_each_border_edge(g, x, y, k, [&](std::uint32_t e, int) {
          cap += g.cap(e);
          use += g.use(e);
        });
        if (vias && k == 1) {
          const auto n = static_cast<std::size_t>(g.node(x, y));
          const Leave t = can_leave(g, static_cast<int>(n), high);
          cap = std::min(cap, t.tracks);
          room[n] = std::min(cap, t.room);
        }
        cap *= o.usable;
        const double most = o.routed ? use : static_cast<double>(at(x + k, y + k) - at(x, y + k) - at(x + k, y) + at(x, y));
        const double fit = vias && k == 1 ? std::min(cap, room[static_cast<std::size_t>(g.node(x, y))]) : cap;
        if (most <= fit + 1e-3 || (k == nx && k == ny)) continue;
        const Rect a = g.grid().bin_rect(x, y), b = g.grid().bin_rect(x + k - 1, y + k - 1);
        rows[r].push_back({x, y, k, Rect{a.xlo, a.ylo, b.xhi, b.yhi}, 0, cap});
      }
    });
    for (auto& r : rows) cand.insert(cand.end(), r.begin(), r.end());
  }
  if (cand.empty()) return res;

  // The windows of each GCell, then the nets that must leave them.
  std::vector<std::uint32_t> begin(N + 1, 0), in;
  const auto each_node = [&](const DenseSpot& w, auto&& f) {
    for (int y = w.y; y < w.y + w.size; ++y)
      for (int x = w.x; x < w.x + w.size; ++x) f(static_cast<std::size_t>(g.node(x, y)));
  };
  for (const DenseSpot& w : cand) each_node(w, [&](std::size_t n) { ++begin[n + 1]; });
  for (std::size_t n = 0; n < N; ++n) begin[n + 1] += begin[n];
  in.resize(begin[N]);
  {
    std::vector<std::uint32_t> pos(begin.begin(), begin.end() - 1);
    for (std::size_t i = 0; i < cand.size(); ++i) each_node(cand[i], [&](std::size_t n) { in[pos[n]++] = static_cast<std::uint32_t>(i); });
  }
  std::vector<std::atomic<int>> nets(cand.size());
  par::parallel_for(0, num_nets, 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> p;
    std::vector<std::uint32_t> ws;
    for (std::size_t n = lo; n < hi; ++n) {
      pins(static_cast<Id>(n), p);
      if (p.size() < 2) continue;
      ws.clear();
      for (int v : p) ws.insert(ws.end(), in.begin() + begin[static_cast<std::size_t>(v)], in.begin() + begin[static_cast<std::size_t>(v) + 1]);
      if (ws.empty()) continue;
      std::sort(ws.begin(), ws.end());
      for (std::size_t i = 0, j; i < ws.size(); i = j) {
        for (j = i + 1; j < ws.size() && ws[j] == ws[i];) ++j;
        if (j - i < p.size()) nets[ws[i]].fetch_add(1, std::memory_order_relaxed);
      }
    }
  });
  for (std::size_t i = 0; i < cand.size(); ++i) {
    cand[i].nets = nets[i].load(std::memory_order_relaxed);
    if (cand[i].excess() > 1e-3) res.spots.push_back(cand[i]);
    if (!vias || cand[i].size > 1) continue;
    DenseSpot v = cand[i];
    v.tracks = std::min(v.tracks, room[static_cast<std::size_t>(g.node(v.x, v.y))]);
    if (v.excess() <= 1e-3) continue;
    res.via_excess += v.excess() - std::max(0.0, cand[i].excess());
    res.no_via_room.push_back(v);
  }
  for (auto* v : {&res.spots, &res.no_via_room})
    std::sort(v->begin(), v->end(), [](const DenseSpot& a, const DenseSpot& b) {
      return std::tuple(-a.excess(), a.size, a.y, a.x) < std::tuple(-b.excess(), b.size, b.y, b.x);
    });
  std::vector<std::uint8_t> used(g.num_edges(), 0);
  for (const DenseSpot& w : res.spots) {
    bool free = true;
    for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t e, int) { free = free && !used[e]; });
    if (!free) continue;
    for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t e, int) { used[e] = 1; });
    res.overflow += w.excess();
  }
  return res;
}

DenseSpots find_dense_spots(const Design& d, const RouteGraph& g, const DenseSpotOptions& o) {
  std::vector<std::vector<int>> high;
  if (o.vias && !g.has_stacks() && !g.h_layers().empty() && !g.v_layers().empty()) {
    const auto shapes = g.stack().source == "lef" ? d.pin_shapes() : nullptr;
    std::vector<std::uint8_t> layer;
    if (shapes) layer = pin_layers(TrackMap(d, g.stack(), g.h_layers(), g.v_layers()), shapes.get());
    const std::size_t L = static_cast<std::size_t>(g.num_layers()), N = g.num_nodes();
    std::vector<std::atomic<int>> top(L * N);  // by the pin's layer
    std::atomic<bool> any = false;
    par::parallel_for(0, d.num_pins(), 1 << 14, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t i = lo; i < hi; ++i) {
        const Pin& pin = d.pin(static_cast<Id>(i));
        std::size_t l = 0;
        if (pin.net < 0 || (pin.cell >= 0 && d.cell(pin.cell).removed)) continue;
        if (pin.shape >= 0 && static_cast<std::size_t>(pin.shape) < layer.size()) l = layer[static_cast<std::size_t>(pin.shape)];
        // The model lets a macro without shapes block the layers over its own
        // pins, too: they do not climb through that.
        else if (!shapes && pin.cell >= 0 && d.cell(pin.cell).is_macro) l = L - 1;
        if (l == 0) continue;
        const auto [x, y] = g.grid().bin_of(pin_location(d, static_cast<Id>(i)));
        top[l * N + static_cast<std::size_t>(g.node(x, y))].fetch_add(1, std::memory_order_relaxed);
        any.store(true, std::memory_order_relaxed);
      }
    });
    if (any.load()) {
      high.assign(L, std::vector<int>(N, 0));
      for (std::size_t l = L; l-- > 0;)
        for (std::size_t n = 0; n < N; ++n) high[l][n] = top[l * N + n].load(std::memory_order_relaxed) + (l + 1 < L ? high[l + 1][n] : 0);
    }
  }
  return find_dense_spots(
      g, d.num_nets(),
      [&](Id net, std::vector<int>& out) {
        out.clear();
        if (d.net(net).removed) return;
        for (Id p : d.net_pins(net)) {
          const auto [x, y] = g.grid().bin_of(pin_location(d, p));
          out.push_back(g.node(x, y));
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
        if (o.drop) o.drop(net, out);
      },
      o, high);
}

}  // namespace hermes
