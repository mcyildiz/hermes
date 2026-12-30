#pragma once

// 3-D routing usage on a GCell grid: per metal layer and GCell, demand and
// capacity in tracks of the layer's preferred direction, wirelength per
// layer and via counts per cut layer.
//
// This is the one congestion model the QoR report uses, for the routed
// result and (in 2-D, per direction) for the RUDY placement estimate, so the
// two are on the same scale:
//
//   capacity(layer, g) = tracks crossing GCell g in the layer's direction
//                        (GCell height / pitch for a horizontal layer),
//                        less those that macros, cell obstructions and
//                        power/ground metal block (src/route/blocked_tracks.hpp)
//   demand(layer, g)   = wire length on the layer inside g / GCell length
//                        along the direction (1.0 = one full track used),
//                        plus the metal of vias that pass through the layer
//                        (stacked_via_demand())
//
// Today the global router is a stub (star decomposition, L-shapes, no layer
// assignment, no rip-up), so build_route_usage() adds a greedy, congestion-
// unaware layer assignment on top of the router's L-shapes: short runs on
// low layers, long runs on high layers. The per-layer split and the via
// counts are therefore ESTIMATES until a real 3-D router fills this
// structure itself.

#include <cstdint>
#include <string>
#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/db/design.hpp"

namespace hermes {

struct LayerInfo {
  std::string name;
  LayerDir dir = LayerDir::Horizontal;
  double pitch = 0;       ///< Track pitch used for capacity (DBU; whole unless assumed).
  bool routable = true;   ///< false: no wires of the global router (not between the bottom and top routing layer, or reserved).
  bool reserved = false;  ///< The LEF/DEF keeps signal wires off it (RoutingLayer::reserved).
  Dbu width = 0;          ///< Default wire width (> 0; half the pitch when the input gives none).
  /// `width` before it was made whole. They differ only when it is half of an
  /// assumed pitch: rows of 12 units give a pitch of 1.33 and a width of 0.67.
  double exact_width = 0;
  bool right_way_only = false;  ///< No wire against `dir` (RoutingLayer::right_way_only).
};

/// Metal layers bottom to top, and where they came from.
struct LayerStack {
  std::vector<LayerInfo> layers;
  /// "lef" (technology LEF), "route file" (Bookshelf .route) or
  /// "default (assumed)" when the input has no layer data.
  std::string source;
  /// Wire widths of the design's non-default rules: [rule][layer], every
  /// entry > 0 (the layer's default where the rule gives none).
  std::vector<std::vector<Dbu>> rule_width;
  int num_layers() const { return static_cast<int>(layers.size()); }
  /// Width of a wire on `layer` of a net with routing rule `rule` (Net::rule).
  Dbu wire_width(int layer, Id rule = kInvalidId) const {
    const auto l = static_cast<std::size_t>(layer);
    return rule >= 0 && static_cast<std::size_t>(rule) < rule_width.size()
               ? rule_width[static_cast<std::size_t>(rule)][l]
               : layers[l].width;
  }
  /// The same for drawing and reports: not rounded to whole units, which can
  /// make a wire as wide as the distance between two tracks.
  double exact_wire_width(int layer, Id rule = kInvalidId) const {
    const LayerInfo& l = layers[static_cast<std::size_t>(layer)];
    const Dbu w = wire_width(layer, rule);
    return w == l.width && l.exact_width > 0 ? l.exact_width : static_cast<double>(w);
  }
};

struct RouteUsageOptions {
  /// GCell grid when the design has no input route grid (Bookshelf .route);
  /// the GlobalRouter passes its own grid so both use the same GCells.
  int grid_x = 64;
  int grid_y = 64;
  bool use_route_grid = true;     ///< Use the design's RouteGrid tiles/capacities if present.
  /// Wires go from the bottom to the top routing layer: layer_index() names.
  /// Empty: the second and the highest wiring layer, without those the LEF/DEF
  /// reserves (RoutingLayer::reserved); from the lowest if there are fewer
  /// than three; with a route file, the layers that have capacity.
  std::string bottom_routing_layer, top_routing_layer;
  /// Macros without obstructions in the library (every macro of a Bookshelf
  /// design) block layers [0, macro_blocked_layers) (clamped so the top two
  /// layers stay open). Ignored with a route file that lists blockages.
  int macro_blocked_layers = 4;
  /// Share of each layer's tracks kept free for power/ground on designs that
  /// have no PG shapes (Design::pg() is null, e.g. Bookshelf): 0 .. 1 per
  /// layer, bottom to top. One value counts for all layers, missing ones
  /// are 0. Ignored, with a warning, when the design has PG shapes.
  std::vector<double> pg_reserve;
  /// Pessimism when closing the gaps that PG shapes leave along a track: a
  /// gap counts as free only if a wire this many times the shortest legal
  /// one (minimum area / width) fits between its two end-of-line spacings.
  /// Shorter ones are legal but too hard for a router to hit.
  double pg_mar_factor = 2.0;
  /// Take tracks away where the design has routing blockages
  /// (Design::routing_blockages()).
  bool routing_blockages = true;
  /// Count vias that pass through a layer on which their net has no wire
  /// (stacked_via_demand()).
  bool stacked_via_tracks = true;
  /// RouteGraph keeps the free area of the GCells (RouteGraph::via_room()).
  bool via_room = false;
};

/// Index of a layer by name, else by the number at the end of the name (M2
/// for metal2), else by position from 1; -1 if there is none.
int layer_index(const LayerStack& stack, const std::string& name);

/// The layer stack for a design: LEF routing layers, else the route file's
/// layers, else a default 6-layer stack derived from the row height.
LayerStack layer_stack_for(const Design& d, const RouteUsageOptions& o = {});

struct RouteUsage3D {
  BinGrid grid;
  LayerStack stack;
  /// [layer][gcell] in tracks (gcell = grid.index(ix, iy)).
  std::vector<std::vector<float>> demand;
  std::vector<std::vector<float>> capacity;
  /// The same for only those nets that other nets make way for: with a range
  /// of layers (Net::min_layer), and clocks. A layer without any is left empty.
  /// Power and ground are not in here, they are taken off the capacity.
  std::vector<std::vector<float>> first;
  /// [cut][gcell]: vias between layer cut and cut + 1.
  std::vector<std::vector<std::uint32_t>> vias;
  std::vector<double> wirelength;         ///< [layer] DBU
  std::vector<std::uint64_t> via_count;   ///< [cut]
  std::size_t num_segments = 0;           ///< Two-pin connections routed.
  /// How the usage was produced (printed in reports).
  std::string source;
  bool layers_estimated = true;           ///< Layer split / vias are estimates.

  int num_layers() const { return stack.num_layers(); }
  double total_wirelength() const;
  std::uint64_t total_vias() const;
};

/// The GCell grid of the 3-D usage: the design's route grid (Bookshelf
/// .route tiles) when present and allowed, else grid_x * grid_y over the die.
BinGrid route_gcell_grid(const Design& d, const RouteUsageOptions& o = {});

/// Capacity in tracks per [layer][gcell] on `grid`: tracks of the layer's
/// direction crossing the GCell, less those that metal in the way blocks, each
/// shape with its spacing: obstructions and power/ground pins of the cells
/// (LEF OBS), whole macros where there are none (route-file blockages, else
/// the lowest layers), and power/ground: the PG shapes of the design, or
/// RouteUsageOptions::pg_reserve. Fully blocked GCells get exactly 0. The
/// global router and build_route_usage() share it, so routed and estimated
/// usage have the same capacities. `edge`, if given, gets the tracks open from
/// each GCell's center to the next GCell's center along the layer (0 for the
/// last one), not rounded. `via_room`, if given, gets the free area of each
/// GCell, in tracks: a via fits beside metal that no wire passes.
std::vector<std::vector<float>> layer_capacity(const Design& d, const LayerStack& stack, const BinGrid& grid,
                                               const RouteUsageOptions& o = {},
                                               std::vector<std::vector<float>>* edge = nullptr,
                                               std::vector<std::vector<float>>* via_room = nullptr);

/// Tracks of a GCell that a via takes on a layer its net only passes through:
/// a via needs metal there of the layer's minimum area (at least a square of
/// the wire's width) and the end-of-line spacing to the next wire, over the
/// length of a GCell. One track wide, also where the via is off track because
/// the pitches of the layers differ.
double stacked_via_demand(const Design& d, const LayerStack& stack, const BinGrid& grid, int layer);

/// Estimated usage without a router (used by the QoR report when no routed
/// usage is given). Routes every net as the old stub router did (star from the driver,
/// horizontal-then-vertical L per sink) and assigns each horizontal and
/// vertical run to a layer of that direction by its length in GCells (log4
/// tiers: < 3 GCells on the lowest layer, 3-14 the next, ...). Pins are on
/// the lowest layer; vias stack from it to the run's layer, and at each bend
/// between the two layers. Parallel and deterministic (integer
/// accumulation).
RouteUsage3D build_route_usage(const Design& d, const RouteUsageOptions& o = {});

}  // namespace hermes
