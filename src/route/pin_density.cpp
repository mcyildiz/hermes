#include "hermes/route/pin_density.hpp"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <memory>
#include <tuple>

#include "hermes/db/geometry.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

DenseSpots find_dense_spots(const RouteGraph& g, std::size_t num_nets, const NetPinNodes& pins, const DenseSpotOptions& o) {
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
        cap *= o.usable;
        const double most = o.routed ? use : static_cast<double>(at(x + k, y + k) - at(x, y + k) - at(x + k, y) + at(x, y));
        if (most <= cap + 1e-3 || (k == nx && k == ny)) continue;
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
  }
  std::sort(res.spots.begin(), res.spots.end(), [](const DenseSpot& a, const DenseSpot& b) {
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
      },
      o);
}

}  // namespace hermes
