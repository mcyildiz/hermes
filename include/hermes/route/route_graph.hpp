#pragma once

// 2-D global routing graph over a GCell grid, with per-layer capacities and
// usage for layer assignment.
//
// Nodes are GCells (node = y * nx + x). Edges join horizontal and vertical
// neighbours:
//   horizontal edge (x, y) -- (x + 1, y): id y * (nx - 1) + x          (x < nx - 1)
//   vertical   edge (x, y) -- (x, y + 1): id H + y * nx + x            (y < ny - 1)
// with H = (nx - 1) * ny. Edge capacity on a layer is the
// tracks open from one GCell's center to the other's (layer_capacity(); single
// edges: the route file's capacity adjustments), less what wires and vias
// inside the two GCells take, rounded down to whole tracks. So a route with no
// edge overflow also has no GCell overflow in the QoR track model. The 2-D capacity of an edge is the sum over the layers of its direction.
//
// Usage is in tracks (integers), one per net per edge.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/route/route_usage.hpp"

namespace hermes {

class RouteGraph {
 public:
  RouteGraph() = default;
  RouteGraph(const Design& d, const BinGrid& grid, const RouteUsageOptions& o);

  const BinGrid& grid() const { return grid_; }
  const LayerStack& stack() const { return stack_; }
  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int num_layers() const { return stack_.num_layers(); }
  std::size_t num_nodes() const { return static_cast<std::size_t>(nx_) * ny_; }
  std::uint32_t num_h_edges() const { return nh_; }
  std::uint32_t num_edges() const { return nh_ + nv_; }

  int node(int x, int y) const { return y * nx_ + x; }
  int node_x(int n) const { return n % nx_; }
  int node_y(int n) const { return n / nx_; }
  std::uint32_t h_edge(int x, int y) const { return static_cast<std::uint32_t>(y * (nx_ - 1) + x); }
  std::uint32_t v_edge(int x, int y) const { return nh_ + static_cast<std::uint32_t>(y * nx_ + x); }
  bool is_h(std::uint32_t e) const { return e < nh_; }
  /// Lower-left / lower end node of an edge, and the other end.
  std::pair<int, int> ends(std::uint32_t e) const {
    if (e < nh_) {
      const int y = static_cast<int>(e) / (nx_ - 1), x = static_cast<int>(e) % (nx_ - 1);
      return {node(x, y), node(x + 1, y)};
    }
    const int n = static_cast<int>(e - nh_);
    return {n, n + nx_};
  }
  /// Edge between two neighbouring nodes.
  std::uint32_t edge_between(int a, int b) const {
    if (a > b) std::swap(a, b);
    return b == a + 1 ? h_edge(node_x(a), node_y(a)) : v_edge(node_x(a), node_y(a));
  }
  /// Length of an edge in DBU (GCell center to center).
  double edge_length(std::uint32_t e) const;

  /// Routable layers of each direction, bottom to top.
  const std::vector<int>& h_layers() const { return hl_; }
  const std::vector<int>& v_layers() const { return vl_; }
  const std::vector<int>& layers_of(std::uint32_t e) const { return is_h(e) ? hl_ : vl_; }

  // 2-D capacity / usage / history.
  float cap(std::uint32_t e) const { return cap_[e]; }
  std::int32_t use(std::uint32_t e) const { return use_[e]; }
  float hist(std::uint32_t e) const { return hist_[e]; }
  float overflow(std::uint32_t e) const {
    const float o = static_cast<float>(use_[e]) - cap_[e];
    return o > 1e-4f ? o : 0.0f;
  }

  // Per layer, indexed by edge id (only edges of the layer's direction).
  float layer_cap(int l, std::uint32_t e) const { return lcap_[static_cast<std::size_t>(l)][e]; }
  /// Open tracks before rounding, without what wires and vias inside the GCells take.
  float layer_open(int l, std::uint32_t e) const { return lcap0_[static_cast<std::size_t>(l)][e]; }
  std::int32_t layer_use(int l, std::uint32_t e) const { return luse_[static_cast<std::size_t>(l)][e]; }
  /// [layer][gcell] track capacities (layer_capacity()).
  const std::vector<std::vector<float>>& gcell_capacity() const { return gcap_; }

  // --- Mutation (router internals) ---------------------------------------------
  std::vector<std::int32_t>& use_vec() { return use_; }
  std::vector<float>& hist_vec() { return hist_; }
  std::vector<std::int32_t>& layer_use_vec(int l) { return luse_[static_cast<std::size_t>(l)]; }
  /// GlobalRouterOptions::full_cost, for the router's edge costs.
  float full_cost() const { return full_cost_; }
  void set_full_cost(float c) { full_cost_ = c; }
  void clear_usage();
  /// Sets the tracks of layer l in GCell n that wires inside it take from the
  /// edges. refresh_capacity() then updates the capacity of one edge.
  void set_taken(int l, int n, float tracks) {
    auto& t = taken_[static_cast<std::size_t>(l)];
    if (t.empty()) t.assign(num_nodes(), 0.0f);
    t[static_cast<std::size_t>(n)] = tracks;
  }
  void refresh_capacity(std::uint32_t e);
  /// Takes tracks of layer l off edge e for good, as if something blocked them.
  void take_tracks(int l, std::uint32_t e, float tracks) {
    float& open = lcap0_[static_cast<std::size_t>(l)][e];
    open = std::max(0.0f, open - tracks);
    refresh_capacity(e);
  }
  /// Tracks a via takes on layer l where its net has no wire (0: not counted).
  float stack_tracks(int l) const { return stack_tracks_[static_cast<std::size_t>(l)]; }
  /// [layer][gcell] free area in tracks, with RouteUsageOptions::via_room.
  const std::vector<std::vector<float>>& via_room() const { return via_room_; }
  /// Vias that pass through layer l in GCell n. refresh_capacity() as above.
  std::int32_t stacks(int l, int n) const {
    const auto& t = stacks_[static_cast<std::size_t>(l)];
    return t.empty() ? 0 : t[static_cast<std::size_t>(n)];
  }
  /// Does the graph know the stacked vias of a routing?
  bool has_stacks() const {
    return std::any_of(stacks_.begin(), stacks_.end(), [](const auto& t) { return !t.empty(); });
  }
  /// Counters of all GCells for a layer with stack_tracks(l) > 0.
  std::vector<std::int32_t>& stacks_vec(int l) {
    auto& t = stacks_[static_cast<std::size_t>(l)];
    if (t.empty()) t.assign(num_nodes(), 0);
    return t;
  }
  /// Calls f(edge) for the edges of layer l at GCell n.
  template <class F>
  void for_each_edge_at(int l, int n, F&& f) const {
    const int x = node_x(n), y = node_y(n);
    if (on_h_[static_cast<std::size_t>(l)]) {
      if (x > 0) f(h_edge(x - 1, y));
      if (x + 1 < nx_) f(h_edge(x, y));
    }
    if (on_v_[static_cast<std::size_t>(l)]) {
      if (y > 0) f(v_edge(x, y - 1));
      if (y + 1 < ny_) f(v_edge(x, y));
    }
  }
  /// refresh_capacity() for one layer. True if the capacity changed.
  bool refresh_layer(int layer, std::uint32_t e) {
    const auto l = static_cast<std::size_t>(layer);
    const auto [a, b] = ends(e);
    const float c = std::max(0.0f, std::floor(lcap0_[l][e] - std::max(inside(layer, a), inside(layer, b)) + 1e-3f));
    if (c == lcap_[l][e]) return false;
    cap_[e] += c - lcap_[l][e];  // whole numbers
    lcap_[l][e] = c;
    return true;
  }
  /// Capacity of edge e on layer l with `more` more stacked vias in GCell n,
  /// one of its ends.
  float cap_with_stacks(int layer, std::uint32_t e, int n, int more) const {
    const auto [a, b] = ends(e);
    const float i = inside(layer, a) + (a == n ? static_cast<float>(more) * stack_tracks(layer) : 0.0f);
    const float j = inside(layer, b) + (b == n ? static_cast<float>(more) * stack_tracks(layer) : 0.0f);
    return std::max(0.0f, std::floor(lcap0_[static_cast<std::size_t>(layer)][e] - std::max(i, j) + 1e-3f));
  }
  /// Reads again what blocks the tracks (cells moved); usage stays.
  void update_blocked(const Design& d, const RouteUsageOptions& o);

 private:
  /// Tracks that wires and vias inside GCell n take on a layer.
  float inside(int layer, int n) const {
    const auto l = static_cast<std::size_t>(layer), i = static_cast<std::size_t>(n);
    return (taken_[l].empty() ? 0.0f : taken_[l][i]) + (stacks_[l].empty() ? 0.0f : stack_tracks_[l] * static_cast<float>(stacks_[l][i]));
  }
  BinGrid grid_;
  float full_cost_ = 0.0f;
  LayerStack stack_;
  int nx_ = 0, ny_ = 0;
  std::uint32_t nh_ = 0, nv_ = 0;
  std::vector<int> hl_, vl_;
  std::vector<float> cap_, hist_;
  std::vector<std::int32_t> use_;
  std::vector<std::vector<float>> lcap_;
  std::vector<std::vector<float>> lcap0_;  // open tracks, not rounded, before wires and vias inside GCells
  std::vector<std::vector<float>> taken_;  // [layer][gcell] taken by local wires (empty: none)
  std::vector<std::vector<std::int32_t>> stacks_;  // [layer][gcell] (empty: none)
  std::vector<float> stack_tracks_;
  std::vector<std::uint8_t> on_h_, on_v_;  // [layer] carries horizontal / vertical edges
  std::vector<std::vector<std::int32_t>> luse_;
  std::vector<std::vector<float>> gcap_, via_room_;
};

}  // namespace hermes
