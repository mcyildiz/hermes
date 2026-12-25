#pragma once

// Routes of nets whose pins all lie in one GCell. The GCell graph has no edge
// for them, so they are routed on their real pin positions: a Steiner tree
// whose L shapes are chosen together to share wire, on the lowest routing
// layer of each direction.

#include <span>
#include <vector>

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

}  // namespace hermes
