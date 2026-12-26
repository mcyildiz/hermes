#pragma once

// Where a wire or via lands on a pin.
//
// A pin with shapes (LEF PORT, DEF PINS) is joined on the highest layer that
// has room: a point at least half a track inside a shape, so that neither a
// wire nor a via's metal sticks out at the sides. On that layer, a crossing of
// tracks is best (a via there is easy), then a point on one track, then the
// point nearest to a track. A shape narrower than a full track cannot give
// that margin across its width: there half the layer's wire width counts, and
// the middle of the shape if even a wire is wider. A pin without shapes is a
// point on the lowest metal.

#include <span>

#include "hermes/db/floorplan.hpp"
#include "hermes/route/tracks.hpp"

namespace hermes {

struct PinSpot {
  Point at;
  int layer = 0;
  enum Fit : unsigned char { Free, OneTrack, Crossing } fit = Free;  ///< Tracks through it.
  enum Room : unsigned char { None, Wire, Half } room = None;  ///< Margin in the narrower direction: under half a wire, half a wire, half a track.
};

/// `at`: the pin's location, `boxes`: its shapes, relative to it.
PinSpot pin_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes);

}  // namespace hermes
