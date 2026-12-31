#include "gui/scene/layer_usage.hpp"

#include <algorithm>
#include <format>
#include <vector>

namespace hermes::gui {
namespace {

/// Demand and capacity per GCell, summed over the chosen layers of `dir`.
struct DirSum {
  std::vector<int> layers;
  std::vector<float> demand, capacity;
};

std::vector<int> layers_of(const RouteUsage3D& u, const LayerMask& metals, LayerDir dir) {
  std::vector<int> v;
  for (int l = 0; l < u.num_layers(); ++l)
    if (metals[static_cast<std::size_t>(l)] && u.stack.layers[static_cast<std::size_t>(l)].dir == dir) v.push_back(l);
  return v;
}

DirSum sum_of(const RouteUsage3D& u, const LayerMask& metals, LayerDir dir) {
  DirSum s;
  s.layers = layers_of(u, metals, dir);
  if (s.layers.empty()) return s;
  s.demand.assign(u.grid.size(), 0.0f);
  s.capacity.assign(u.grid.size(), 0.0f);
  for (int l : s.layers) {
    const auto& d = u.demand[static_cast<std::size_t>(l)];
    const auto& c = u.capacity[static_cast<std::size_t>(l)];
    for (std::size_t k = 0; k < s.demand.size(); ++k) {
      s.demand[k] += d[k];
      s.capacity[k] += c[k];
    }
  }
  return s;
}

std::string names_of(const RouteUsage3D& u, const std::vector<int>& layers) {
  std::string s;
  for (int l : layers) s += (s.empty() ? "" : "+") + u.stack.layers[static_cast<std::size_t>(l)].name;
  return s;
}

std::string amount(double demand, double capacity) {
  const double v = demand - capacity;
  return std::format("{:.6g} of {:.6g} tracks used, {:.6g} {}", demand, capacity, v > 0 ? v : -v, v > 0 ? "OVER" : "free");
}

constexpr LayerDir kDirs[] = {LayerDir::Horizontal, LayerDir::Vertical};

}  // namespace

ScalarImage overflow_image(const RouteUsage3D& u, const LayerMask& metals) {
  ScalarImage img;
  img.w = u.grid.nx();
  img.h = u.grid.ny();
  // Whole GCells, so the image lines up with the grid. (The last row and
  // column also hold what the division leaves over; that strip stays empty.)
  const Rect r = u.grid.region();
  img.region = {r.xlo, r.ylo, r.xlo + img.w * u.grid.bin_width(), r.ylo + img.h * u.grid.bin_height()};
  img.name = "overflow";
  img.unit = "tracks";
  img.values.assign(u.grid.size(), kNoTracks);
  for (const LayerDir dir : kDirs) {
    const DirSum s = sum_of(u, metals, dir);
    for (std::size_t k = 0; k < s.demand.size(); ++k)
      if (s.capacity[k] > 0.0f || s.demand[k] > 0.0f) img.values[k] = std::max(img.values[k], s.demand[k] - s.capacity[k]);
  }
  for (const float v : img.values) {
    if (v == kNoTracks) continue;
    img.vmin = std::min(img.vmin, v);
    img.vmax = std::max(img.vmax, v);
  }
  return img;
}

std::string overflow_text(const RouteUsage3D& u, const LayerMask& metals, Point p) {
  const Rect r = u.grid.region();
  if (p.x < r.xlo || p.y < r.ylo || p.x >= r.xhi || p.y >= r.yhi) return {};
  const auto [ix, iy] = u.grid.bin_of(p);
  const std::size_t k = u.grid.index(ix, iy);
  std::string s = std::format("GCell {}, {}", ix, iy);
  for (const LayerDir dir : kDirs) {
    const std::vector<int> layers = layers_of(u, metals, dir);
    if (layers.empty()) continue;
    double d = 0, c = 0;
    std::string each;
    for (int l : layers) {
      const double dl = u.demand[static_cast<std::size_t>(l)][k], cl = u.capacity[static_cast<std::size_t>(l)][k];
      d += dl;
      c += cl;
      if (layers.size() > 1)
        each += std::format("\n    {}: {}", u.stack.layers[static_cast<std::size_t>(l)].name, amount(dl, cl));
    }
    s += std::format("\n{} {}: {}{}", dir == LayerDir::Horizontal ? "H" : "V", names_of(u, layers), amount(d, c), each);
  }
  return s;
}

std::string overflow_summary(const RouteUsage3D& u, const LayerMask& metals) {
  std::string out;
  for (const LayerDir dir : kDirs) {
    const DirSum s = sum_of(u, metals, dir);
    if (s.layers.empty()) continue;
    double over = 0, free = 0;
    std::size_t n = 0;
    for (std::size_t k = 0; k < s.demand.size(); ++k) {
      const double v = static_cast<double>(s.demand[k]) - s.capacity[k];
      over += std::max(0.0, v);
      free += std::max(0.0, -v);
      n += v > 1e-9;
    }
    out += std::format("{}{} {}: {:.1f} over in {} GCells, {:.0f} free", out.empty() ? "" : "\n",
                       dir == LayerDir::Horizontal ? "H" : "V", names_of(u, s.layers), over, n, free);
  }
  return out;
}

}  // namespace hermes::gui
