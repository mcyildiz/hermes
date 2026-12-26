#pragma once

// Wires on tracks.
//
// Every wire lies on a track of its layer and runs in the layer's direction.
// Wires of different nets may lie on each other: that is for the detailed
// router. The only exception is a pin that is on no track of the layer it
// joins: a piece of at most about half a pitch leads to the nearest one. It
// runs in the direction of its layer if any layer allows that
// (TrackMap::right_way_layer(): the pin's own, or one with a track through the
// pin). Only else it runs against it, on TrackMap::jog (the bottom routing
// layer) or below, never higher, and not where the LEF forbids that
// (TrackMap::wrong_way_layer()). From there vias go up to the net's wire.
//
// Pins on higher layers are joined on their own layer: by a wire on it, along
// the track through the pin, or by a via to a wire of the next layer whose
// track crosses the pin.
//
// route_local(): nets whose pins all lie in one GCell. The GCell graph has no
// edge for them: a Steiner tree whose L shapes are chosen together to share
// wire, on the lowest routing layer of each direction.
//
// route_pins(): nets routed on the GCell graph. The GCells and layers of the
// route stay; inside them, each straight wire goes to the track where the net
// gets shortest, and every pin joins the nearest wire of its net.

#include <span>
#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/route/route_shapes.hpp"
#include "hermes/route/tracks.hpp"

namespace hermes {

struct LocalRoute {
  std::vector<WireSegment> wires;  ///< No two overlap; they may cross or touch. Widths are left 0.
  std::vector<ViaShape> vias;      ///< Down (or up) to the layers of the pins.
  long long length() const;
  std::uint32_t via_count() const;
};

/// A place to connect: on a pin (pin_spot()), on metal `layer`.
struct RoutePin {
  Point at;
  int layer = 0;
  int gx = 0, gy = 0;  ///< GCell the graph's route has for it (route_pins()).
};

class ShortWires;

/// Routes pins at `pins` (any order, repeats allowed). The result depends
/// only on the set of positions. Fewer than two distinct ones: empty.
void route_local(const TrackMap& tracks, std::span<const RoutePin> pins, LocalRoute& out);
/// The same, with direct connections where `direct` allows them.
void route_local(const TrackMap& tracks, const ShortWires& direct, std::span<const RoutePin> pins, LocalRoute& out);

/// A straight piece of a route on the GCell graph, on one layer: GCells lo to
/// hi (lo < hi) of row `at` (horizontal) or column `at`.
struct GcellRun {
  bool horizontal;
  int at, lo, hi, layer;
};

/// Real wires for a route. `runs`: the horizontal ones first, each kind
/// ordered by `at`, then `lo`. Pins close to one that is joined already are
/// joined to it directly where `direct` allows it and that is no longer; so are pins
/// in a GCell the route does not reach, else those are left out. `seed` (the net id) spreads the wires of different nets where
/// their position does not matter.
void route_pins(const BinGrid& grid, const TrackMap& tracks, std::span<const GcellRun> runs,
                std::span<const RoutePin> pins, const ShortWires& direct, std::uint32_t seed, LocalRoute& out);

}  // namespace hermes
