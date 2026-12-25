#pragma once

// Wires on real positions.
//
// route_local(): nets whose pins all lie in one GCell. The GCell graph has no
// edge for them: a Steiner tree whose L shapes are chosen together to share
// wire, on the lowest routing layer of each direction.
//
// route_pins(): nets routed on the GCell graph. The GCells and layers of the
// route stay; inside them, each straight wire goes where the net gets
// shortest, and every pin joins the nearest wire of its net.

#include <span>
#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/route/route_shapes.hpp"

namespace hermes {

struct LocalRoute {
  std::vector<WireSegment> wires;  ///< No two overlap. Widths are left 0.
  std::vector<ViaShape> vias;      ///< Pins are on layer 0.
  long long length() const;
  std::uint32_t via_count() const;
};

/// Routes pins at `pins` (any order, repeats allowed). The result depends
/// only on the set of positions. Fewer than two distinct ones: empty.
void route_local(std::span<const Point> pins, int h_layer, int v_layer, LocalRoute& out);

/// A straight piece of a route on the GCell graph, on one layer: GCells lo to
/// hi (lo < hi) of row `at` (horizontal) or column `at`.
struct GcellRun {
  bool horizontal;
  int at, lo, hi, layer;
};

/// Real wires for a route. `runs`: the horizontal ones first, each kind
/// ordered by `at`, then `lo`. Pins in a GCell the route does not reach are
/// left out. `seed` (the net id) spreads the wires of different nets where
/// their position does not matter.
void route_pins(const BinGrid& grid, std::span<const GcellRun> runs, std::span<const Point> pins, int h_layer,
                int v_layer, std::uint32_t seed, LocalRoute& out);

}  // namespace hermes
