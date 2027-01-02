#include "density_screen.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>

#include "hermes/db/geometry.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/route/pin_density.hpp"

namespace hermes {

namespace {

/// Sums over [0, x) x [0, y) of per-GCell values.
struct Sums {
  int nx;
  std::vector<double> s;
  Sums(const BinGrid& g, const std::vector<double>& v) : nx(g.nx()), s(static_cast<std::size_t>(g.nx() + 1) * (g.ny() + 1), 0.0) {
    for (int y = 0; y < g.ny(); ++y)
      for (int x = 0; x < nx; ++x) at(x + 1, y + 1) = at(x, y + 1) + at(x + 1, y) - at(x, y) + v[g.index(x, y)];
  }
  double& at(int x, int y) { return s[static_cast<std::size_t>(y) * (nx + 1) + x]; }
  double in(int x, int y, int k) const {
    const auto f = [&](int a, int b) { return s[static_cast<std::size_t>(b) * (nx + 1) + a]; };
    return f(x + k, y + k) - f(x, y + k) - f(x + k, y) + f(x, y);
  }
};

}  // namespace

DensityScreen density_screen(const Design& d, const GlobalRouter& router, const RowArea& rows, int max_size, double usable, double closed) {
  RouteGraph graph = router.empty_graph(d);
  DensityScreen r;
  r.grid = graph.grid();
  const BinGrid& g = r.grid;
  const int nx = g.nx(), ny = g.ny();
  const std::size_t N = g.size();
  const auto kept = router.kept_tracks(d, g);  // their nets have their tracks

  std::vector<double> open(N, 0.0), cells(N, 0.0), macro(N, 0.0);  // free row area, std cells, movable macro area
  const auto add = [&](const Rect& q, std::vector<double>& to, double f) {
    g.for_each_bin(q, [&](int x, int y) { to[g.index(x, y)] += f * static_cast<double>(g.bin_rect(x, y).overlap_area(q)); });
  };
  for (const Rect& q : rows.rects) add(q, open, 1.0);
  for (const Cell& c : d.cells()) {
    if (c.removed) continue;
    if (!c.is_macro && c.movable()) {
      const auto [x, y] = g.bin_of(c.center());
      cells[g.index(x, y)] += 1.0;
      continue;
    }
    rows.for_each_part(c.bbox(), [&](const Rect& p) { add(p, open, -1.0); });
    if (c.movable()) add(c.bbox(), macro, 1.0);
  }
  r.macro_share.resize(N);
  for (int y = 0; y < ny; ++y)
    for (int x = 0; x < nx; ++x) {
      const std::size_t i = g.index(x, y);
      open[i] = std::max(0.0, open[i]);
      r.macro_share[i] = static_cast<float>(std::min(1.0, macro[i] / static_cast<double>(g.bin_rect(x, y).area())));
    }
  const Sums sum_open(g, open), sum_cells(g, cells);

  // Rent's rule: nets that leave the tiles of several tilings, against their cells.
  std::vector<int> side;
  for (int k = 2; k <= max_size && 2 * k <= std::min(nx, ny); k *= 2) side.push_back(k);
  std::vector<std::vector<std::atomic<int>>> leave;
  for (int k : side) leave.emplace_back(static_cast<std::size_t>((nx + k - 1) / k) * ((ny + k - 1) / k));
  par::parallel_for(0, d.num_nets(), 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<std::pair<int, int>> at;
    std::vector<int> tile;
    for (std::size_t n = lo; n < hi; ++n) {
      if (d.net(static_cast<Id>(n)).removed || (kept && kept->crosses(static_cast<Id>(n)))) continue;
      at.clear();
      for (Id p : d.net_pins(static_cast<Id>(n))) at.push_back(g.bin_of(pin_location(d, p)));
      for (std::size_t l = 0; l < side.size(); ++l) {
        const int k = side[l], across = (nx + k - 1) / k;
        tile.clear();
        for (const auto& [x, y] : at) tile.push_back(y / k * across + x / k);
        std::sort(tile.begin(), tile.end());
        tile.erase(std::unique(tile.begin(), tile.end()), tile.end());
        if (tile.size() < 2) break;  // inside one tile, so also inside one of the larger ones
        for (int t : tile) leave[l][static_cast<std::size_t>(t)].fetch_add(1, std::memory_order_relaxed);
      }
    }
  });
  double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (std::size_t l = 0; l < side.size(); ++l) {
    const int k = side[l], across = (nx + k - 1) / k;
    for (int y = 0; y + k <= ny; y += k)
      for (int x = 0; x + k <= nx; x += k) {
        const double c = sum_cells.in(x, y, k), e = leave[l][static_cast<std::size_t>(y / k * across + x / k)].load(std::memory_order_relaxed);
        if (c < 20 || e < 1) continue;
        const double w = k * k, a = std::log(c), b = std::log(e);  // each tiling counts the same
        sw += w, sx += w * a, sy += w * b, sxx += w * a * a, sxy += w * a * b;
      }
  }
  const double den = sw * sxx - sx * sx;
  if (sw <= 0.0 || den <= 1e-9 * sw * sw) return r;
  r.rent_p = std::clamp((sw * sxy - sx * sy) / den, 0.4, 0.9);
  r.rent_c = std::exp((sy - r.rent_p * sx) / sw);

  // Nets that must leave each window now, where they take over kKnown of the tracks.
  constexpr double kKnown = 0.5;
  const DenseSpots now = router.dense_spots(d, {.max_size = max_size, .coarse = true, .usable = kKnown, .vias = false});
  std::vector<std::vector<const DenseSpot*>> known(static_cast<std::size_t>(max_size) + 1);
  for (const DenseSpot& w : now.spots) known[static_cast<std::size_t>(w.size)].push_back(&w);

  // Tracks across an open GCell border, for each direction.
  double open_h = 0.0, open_v = 0.0;
  {
    std::vector<float> h, v;
    for (std::uint32_t e = 0; e < graph.num_edges(); ++e) (graph.is_h(e) ? h : v).push_back(graph.cap(e));
    const auto high = [](std::vector<float>& c) -> double {
      if (c.empty()) return 0.0;
      const auto at = c.begin() + static_cast<std::ptrdiff_t>((c.size() - 1) * 19 / 20);
      std::nth_element(c.begin(), at, c.end());
      return *at;
    };
    open_h = high(h);
    open_v = high(v);
  }
  if (kept) kept->take_from(graph);

  r.cells_per_area.assign(N, std::numeric_limits<float>::infinity());
  for (int k = 2; k <= std::min({max_size, nx, ny}); k = (k & (k - 1)) ? k / 3 * 4 : k / 2 * 3) {
    const int step = std::max(1, k / 4);
    const std::size_t across = static_cast<std::size_t>((nx - k) / step + 1), up = static_cast<std::size_t>((ny - k) / step + 1);
    std::vector<int> nets(across * up, 0);
    for (const DenseSpot* w : known[static_cast<std::size_t>(k)]) nets[static_cast<std::size_t>(w->y / step) * across + static_cast<std::size_t>(w->x / step)] = w->nets;
    std::vector<float> limit(across * up, std::numeric_limits<float>::infinity());
    par::parallel_for(0, up, 4, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t j = lo; j < hi; ++j)
        for (std::size_t i = 0; i < across; ++i) {
          const int x = static_cast<int>(i) * step, y = static_cast<int>(j) * step;
          const double area = sum_open.in(x, y, k);
          if (area <= 0.0) continue;
          double tracks = 0.0, without = 0.0;
          for_each_border_edge(graph, x, y, k, [&](std::uint32_t e, int) {
            tracks += graph.cap(e);
            without += graph.is_h(e) ? open_h : open_v;
          });
          if (tracks > closed * without) continue;
          // c of this window's own cells; the design's where few cells are yet.
          const double here = sum_cells.in(x, y, k), scale = here > 0.0 ? std::pow(here, r.rent_p) : 0.0;
          const int e = nets[j * across + i];
          double c = r.rent_c;
          if (e > 0 && here >= 20.0) c = e / scale;
          else if (here > 0.0 && tracks > 0.0) c = std::min(c, kKnown * tracks / scale);
          limit[j * across + i] = static_cast<float>(std::pow(usable * tracks / c, 1.0 / r.rent_p) / area);
        }
    });
    par::parallel_for(0, static_cast<std::size_t>(ny), 8, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t j = 0; j < up; ++j) {
        const int y = static_cast<int>(j) * step;
        const int a = std::max(y, static_cast<int>(lo)), b = std::min(y + k, static_cast<int>(hi));
        for (int q = a; q < b; ++q)
          for (std::size_t i = 0; i < across; ++i) {
            float* row = &r.cells_per_area[g.index(static_cast<int>(i) * step, q)];
            for (int x = 0; x < k; ++x) row[x] = std::min(row[x], limit[j * across + i]);
          }
      }
    });
  }
  return r;
}

}  // namespace hermes
