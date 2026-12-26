#pragma once

// Where a wire or via lands on a pin.
//
// A pin with shapes (LEF PORT, DEF PINS) is joined on the highest layer that
// has room: a point at least half the layer's wire width inside a shape, so
// that a wire ending there does not stick out. On that layer, a crossing of
// tracks is best (a via there is easy), then a point on one track (of the
// lowest routing layer, if that is above), then the point nearest to a track.
// A layer where only a wire against a layer's direction would reach the pin
// loses to a lower one where none is needed. A shape narrower than a wire is joined at its
// middle, and only if no other layer has room. Via metal wider than the wire
// may stick out. A pin without shapes is a point on the lowest metal.

#include <cstdint>
#include <span>
#include <vector>

#include "hermes/db/floorplan.hpp"
#include "hermes/route/tracks.hpp"

namespace hermes {

struct PinSpot {
  Point at;
  int layer = 0;
  enum Fit : unsigned char { Free, OneTrack, Crossing } fit = Free;  ///< Tracks through it.
  bool fits = false;  ///< Half a wire width or more inside the shape.
};

/// How wires get to a spot.
enum class PinReach : unsigned char {
  Track,     ///< A track runs through it: a wire or a via.
  RightWay,  ///< Over a short piece in the direction of its layer.
  WrongWay,  ///< Only over one against it, on a layer that allows that.
  None,      ///< Only over one that the LEF forbids. It is still drawn.
};
PinReach pin_reach(const TrackMap& t, Point at, int layer);

/// `at`: the pin's location, `boxes`: its shapes, relative to it.
PinSpot pin_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes);

/// The layer pin_spot() joins a pin on, for each entry of `shapes`, wherever
/// the pin is. (A pin that no track meets there may use a lower one.) Empty if that is the lowest layer for all.
std::vector<std::uint8_t> pin_layers(const TrackMap& t, const PinShapes* shapes);

}  // namespace hermes
