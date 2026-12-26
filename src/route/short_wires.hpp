#pragma once

// Short connections on the lowest metal (M1).
//
// The router's wires start on first_routing_layer (M2). Two pins of a net that
// are close may instead be joined right on M1, without a via up, if one of
// them is on M1: M1 to M1, or M1 to a pin above it, never two pins that are
// both higher. "Close" is GlobalRouterOptions::direct_pin_connection_gcells or
// direct_pin_connection_length. Such a wire lies on M1 tracks and may run both ways there. M1 has no congestion
// count: a detailed router finds the way for wires this short.
//
// In designs with a LEF both pins must be in the same row: the power and
// ground rails between rows are on M1, too, and no wire crosses them there.
//
// A GCell whose pins can all be joined to pins of the net in other GCells
// needs no wire of the global router (drop()): the net does not go there.

#include <cstdlib>
#include <vector>

#include "local_route.hpp"

namespace hermes {

class ShortWires {
 public:
  ShortWires() = default;
  /// `tracks`: of the global router. Off if `length` <= 0, or if the router
  /// uses the lowest layer itself.
  ShortWires(const Design& d, const LayerStack& stack, const TrackMap& tracks, double length);

  bool on() const { return length_ > 0; }
  Dbu length() const { return length_; }
  /// The tracks for them: everything on the lowest layer.
  const TrackMap& tracks() const { return m1_; }
  /// May a wire on M1 join these pins?
  bool joins(const RoutePin& a, const RoutePin& b) const {
    return (a.layer == 0 || b.layer == 0) && gap(a.at, b.at) < length_ && (row_height_ <= 0 || row(a.at) == row(b.at));
  }
  static Dbu gap(Point a, Point b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }
  /// Takes GCells out of `nodes` (y * nx + x of the net's pins, sorted) that
  /// need no wire of the global router. At least one stays.
  void drop(const Design& d, const BinGrid& g, Id net, std::vector<int>& nodes) const;

 private:
  Dbu row(Point p) const { return (p.y - row_lo_) / row_height_; }
  Dbu length_ = 0, row_lo_ = 0, row_height_ = 0;
  bool lef_ = false;
  TrackMap up_, m1_;
};

/// Where the pins of a net are joined (pin_spot()), with the GCells they
/// belong to. `shapes`: whether to use the pins' shapes (stack from a LEF).
void route_pins_of(const Design& d, const BinGrid& g, const TrackMap& t, bool shapes, Id net, std::vector<RoutePin>& out);

}  // namespace hermes
