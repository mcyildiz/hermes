#include "hermes/route/route_graph.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "hermes/par/parallel.hpp"

namespace hermes {

RouteGraph::RouteGraph(const Design& d, const BinGrid& grid, const RouteUsageOptions& o)
    : grid_(grid), stack_(layer_stack_for(d, o)), nx_(grid.nx()), ny_(grid.ny()) {
  nh_ = static_cast<std::uint32_t>(std::max(0, nx_ - 1) * ny_);
  nv_ = static_cast<std::uint32_t>(nx_ * std::max(0, ny_ - 1));
  const int L = stack_.num_layers();
  for (int l = 0; l < L; ++l) {
    const LayerInfo& li = stack_.layers[static_cast<std::size_t>(l)];
    if (!li.routable) continue;
    (li.dir == LayerDir::Horizontal ? hl_ : vl_).push_back(l);
  }
  // Single-direction stacks (unusual inputs): let both directions use them.
  if (hl_.empty()) hl_ = vl_;
  if (vl_.empty()) vl_ = hl_;
  gcap_ = layer_capacity(d, stack_, grid_, o);
  const std::uint32_t E = num_edges();
  cap_.assign(E, 0.0f);
  hist_.assign(E, 0.0f);
  use_.assign(E, 0);
  lcap_.assign(static_cast<std::size_t>(L), {});
  luse_.assign(static_cast<std::size_t>(L), {});
  for (int l = 0; l < L; ++l) {
    const bool in_h = std::find(hl_.begin(), hl_.end(), l) != hl_.end();
    const bool in_v = std::find(vl_.begin(), vl_.end(), l) != vl_.end();
    if (!in_h && !in_v) continue;
    auto& lc = lcap_[static_cast<std::size_t>(l)];
    lc.assign(E, 0.0f);
    luse_[static_cast<std::size_t>(l)].assign(E, 0);
    const auto& gc = gcap_[static_cast<std::size_t>(l)];
    par::parallel_for(0, E, 1 << 14, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t e = lo; e < hi; ++e) {
        const bool h = e < nh_;
        if ((h && !in_h) || (!h && !in_v)) continue;
        const auto [a, b] = ends(static_cast<std::uint32_t>(e));
        // Whole tracks: a layer holds an integer number of wires, so the 2-D
        // capacity (their sum) is what layer assignment can actually reach.
        lc[e] = std::floor(std::min(gc[static_cast<std::size_t>(a)], gc[static_cast<std::size_t>(b)]) + 1e-3f);
      }
    });
  }
  // Capacity adjustments of the route file: one edge on one layer.
  const RouteGrid& rg = d.route_grid();
  if (stack_.source == "route file" && rg.nx == nx_ && rg.ny == ny_) {
    for (std::size_t k = 0; k < rg.adjust_capacity.size(); ++k) {
      const std::int32_t* v = &rg.adjust_edges[6 * k];
      const int l = v[2] - 1;
      const bool same_layer = v[5] == v[2] && l >= 0 && l < L;
      const bool inside = std::min(v[0], v[3]) >= 0 && std::max(v[0], v[3]) < nx_ && std::min(v[1], v[4]) >= 0 &&
                          std::max(v[1], v[4]) < ny_;
      if (!same_layer || !inside || std::abs(v[0] - v[3]) + std::abs(v[1] - v[4]) != 1) continue;
      auto& lc = lcap_[static_cast<std::size_t>(l)];
      const std::uint32_t e = edge_between(node(v[0], v[1]), node(v[3], v[4]));
      const auto& ls = layers_of(e);
      if (lc.empty() || std::find(ls.begin(), ls.end(), l) == ls.end()) continue;
      const double pitch = std::max(1.0, stack_.layers[static_cast<std::size_t>(l)].pitch);
      lc[e] = static_cast<float>(std::floor(std::max(0.0, rg.adjust_capacity[k]) / pitch + 1e-3));
    }
  }
  lcap0_ = lcap_;
  taken_.assign(static_cast<std::size_t>(L), {});
  par::parallel_for(0, E, 1 << 14, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t e = lo; e < hi; ++e) {
      float c = 0.0f;
      for (int l : (e < nh_ ? hl_ : vl_)) c += lcap_[static_cast<std::size_t>(l)][e];
      cap_[e] = c;
    }
  });
}

void RouteGraph::refresh_capacity(std::uint32_t e) {
  const auto [a, b] = ends(e);
  const auto i = static_cast<std::size_t>(a), j = static_cast<std::size_t>(b);
  float c = 0.0f;
  for (int layer : layers_of(e)) {
    const auto l = static_cast<std::size_t>(layer);
    float& lc = lcap_[l][e];
    if (const auto& t = taken_[l]; !t.empty()) {
      const auto& gc = gcap_[l];
      const float full = lcap0_[l][e];
      float left = std::min(gc[i] - t[i], gc[j] - t[j]);
      // An edge the route file limits further.
      if (full < std::floor(std::min(gc[i], gc[j]) + 1e-3f)) left = std::min(left, full - std::max(t[i], t[j]));
      lc = std::clamp(std::floor(left + 1e-3f), 0.0f, full);
    }
    c += lc;
  }
  cap_[e] = c;
}

double RouteGraph::edge_length(std::uint32_t e) const {
  const auto [a, b] = ends(e);
  const Rect ra = grid_.bin_rect(node_x(a), node_y(a));
  const Rect rb = grid_.bin_rect(node_x(b), node_y(b));
  if (is_h(e)) return 0.5 * static_cast<double>(ra.width() + rb.width());
  return 0.5 * static_cast<double>(ra.height() + rb.height());
}

void RouteGraph::clear_usage() {
  std::fill(use_.begin(), use_.end(), 0);
  std::fill(hist_.begin(), hist_.end(), 0.0f);
  for (auto& v : luse_) std::fill(v.begin(), v.end(), 0);
}

}  // namespace hermes
