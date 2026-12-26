#pragma once

// Where a wire or via lands on a pin.
//
// A pin with shapes (LEF PORT, DEF PINS) is joined on the highest layer that
// has room: a point at least half the layer's wire width inside a shape, so
// that a wire ending there does not stick out. On that layer, a crossing of
// tracks is best (a via there is easy), then a point on one track, then the
// point nearest to a track. A shape narrower than a wire is joined at its
// middle, and only if no other layer has room. Via metal wider than the wire
// may stick out. A pin without shapes is a point on the lowest metal.

#include <span>

#include "hermes/db/floorplan.hpp"
#include "hermes/route/tracks.hpp"

namespace hermes {

struct PinSpot {
  Point at;
  int layer = 0;
  enum Fit : unsigned char { Free, OneTrack, Crossing } fit = Free;  ///< Tracks through it.
  bool fits = false;  ///< Half a wire width or more inside the shape.
};

/// `at`: the pin's location, `boxes`: its shapes, relative to it.
PinSpot pin_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes);

}  // namespace hermes
