#include "hermes/route/route_graph.hpp"

#include <stdexcept>
#include <limits>
#include <format>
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
  check_layer_count(L);
  // The router numbers a layer in a GCell with 32 bits.
  if (static_cast<long long>(nx_) * ny_ * std::max(1, L) > std::numeric_limits<std::uint32_t>::max())
    throw std::runtime_error(std::format("{} x {} GCells with {} layers are too many for the router: take larger GCells (gr.user.gcell_rows)", nx_, ny_, L));
  for (int l = 0; l < L; ++l) {
    const LayerInfo& li = stack_.layers[static_cast<std::size_t>(l)];
    if (!li.routable) continue;
    (li.dir == LayerDir::Horizontal ? hl_ : vl_).push_back(l);
  }
  // Single-direction stacks (unusual inputs): let both directions use them.
  if (hl_.empty()) hl_ = vl_;
  if (vl_.empty()) vl_ = hl_;
  const std::uint32_t E = num_edges();
  const auto nl = static_cast<std::size_t>(L);
  cap_.assign(E, 0.0f);
  hist_.assign(E, 0.0f);
  use_.assign(E, 0);
  lcap_.assign(nl, {});
  luse_.assign(nl, {});
  taken_.assign(nl, {});
  stacks_.assign(nl, {});
  stack_tracks_.assign(nl, 0.0f);
  on_h_.assign(nl, 0);
  on_v_.assign(nl, 0);
  for (int l : hl_) on_h_[static_cast<std::size_t>(l)] = 1;
  for (int l : vl_) on_v_[static_cast<std::size_t>(l)] = 1;
  for (std::size_t l = 0; l < nl; ++l) {
    if (!on_h_[l] && !on_v_[l]) continue;
    lcap_[l].assign(E, 0.0f);
    luse_[l].assign(E, 0);
    if (o.stacked_via_tracks) stack_tracks_[l] = static_cast<float>(stacked_via_demand(d, stack_, grid_, static_cast<int>(l)));
  }
  update_blocked(d, o);
}

void RouteGraph::update_blocked(const Design& d, const RouteUsageOptions& o) {
  const std::uint32_t E = num_edges();
  const int L = stack_.num_layers();
  std::vector<std::vector<float>> open;
  gcap_ = layer_capacity(d, stack_, grid_, o, &open, o.via_room ? &via_room_ : nullptr);
  lcap0_.assign(static_cast<std::size_t>(L), {});
  for (std::size_t l = 0; l < static_cast<std::size_t>(L); ++l) {
    if (!on_h_[l] && !on_v_[l]) continue;
    auto& lc = lcap0_[l];
    lc.assign(E, 0.0f);
    const bool horiz = stack_.layers[l].dir == LayerDir::Horizontal;
    const auto& gc = gcap_[l];
    par::parallel_for(0, E, 1 << 14, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t e = lo; e < hi; ++e) {
        const bool h = e < nh_;
        if (h ? !on_h_[l] : !on_v_[l]) continue;
        const auto [a, b] = ends(static_cast<std::uint32_t>(e));
        // Stacks with one direction use their layers across it, too.
        lc[e] = h == horiz ? open[l][static_cast<std::size_t>(a)] : std::min(gc[static_cast<std::size_t>(a)], gc[static_cast<std::size_t>(b)]);
      }
    });
    std::vector<float>().swap(open[l]);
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
      auto& lc = lcap0_[static_cast<std::size_t>(l)];
      const std::uint32_t e = edge_between(node(v[0], v[1]), node(v[3], v[4]));
      const auto& ls = layers_of(e);
      if (lc.empty() || std::find(ls.begin(), ls.end(), l) == ls.end()) continue;
      const double pitch = std::max(1.0, stack_.layers[static_cast<std::size_t>(l)].pitch);
      lc[e] = static_cast<float>(std::max(0.0, rg.adjust_capacity[k]) / pitch);
    }
  }
  par::parallel_for(0, E, 1 << 14, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t e = lo; e < hi; ++e) refresh_capacity(static_cast<std::uint32_t>(e));
  });
}

void RouteGraph::refresh_capacity(std::uint32_t e) {
  const auto [a, b] = ends(e);
  float c = 0.0f;
  for (int layer : layers_of(e)) {
    const auto l = static_cast<std::size_t>(layer);
    // Whole tracks: a layer holds an integer number of wires, so the 2-D
    // capacity (their sum) is what layer assignment can actually reach.
    lcap_[l][e] = std::max(0.0f, std::floor(lcap0_[l][e] - std::max(inside(layer, a), inside(layer, b)) + 1e-3f));
    c += lcap_[l][e];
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
