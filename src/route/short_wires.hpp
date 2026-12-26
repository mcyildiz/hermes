#pragma once

// Short direct connections between pins below the routing layers.
//
// The router's wires start on the bottom routing layer. Two pins of a net that
// are close may instead be joined right on the layer of the lower one, without
// a via up, if that is below the bottom routing layer: with M2 as the bottom
// one, M1 to M1 or M1 to a pin above it, never two pins that are both higher.
// "Close" is GlobalRouterOptions::direct_pin_connection_gcells or
// direct_pin_connection_length. Such a wire lies on that layer's tracks and may
// run both ways there, unless the LEF forbids that. These layers have no congestion count: a detailed router
// finds the way for wires this short.
//
// In designs with a LEF both pins must be in the same row: the power and
// ground rails between rows are on such layers, too, and no wire crosses them.
//
// A GCell whose pins can all be joined to pins of the net in other GCells
// needs no wire of the global router (drop()): the net does not go there.

#include <cstdint>
#include <cstdlib>
#include <vector>

#include "local_route.hpp"

namespace hermes {

class ShortWires {
 public:
  ShortWires() = default;
  /// `tracks`: of the global router. Off if `length` <= 0, or if the router
  /// uses all layers itself.
  ShortWires(const Design& d, const LayerStack& stack, const TrackMap& tracks, double length);

  bool on() const { return length_ > 0; }
  Dbu length() const { return length_; }
  /// The layers they are on are all below this one.
  int bottom() const { return static_cast<int>(tracks_.size()); }
  /// The tracks for them: everything on `layer`.
  const TrackMap& tracks(int layer) const { return tracks_[static_cast<std::size_t>(layer)]; }
  /// The layer of a wire that joins these pins, if it may (joins()).
  static int layer(const RoutePin& a, const RoutePin& b) { return a.layer < b.layer ? a.layer : b.layer; }
  bool on_layer(int l) const { return l < 32 && ((layers_ >> l) & 1u) != 0; }
  /// May a direct wire join these pins?
  bool joins(const RoutePin& a, const RoutePin& b) const {
    return on_layer(layer(a, b)) && straight(a.at, b.at, layer(a, b)) && gap(a.at, b.at) < length_ && (row_height_ <= 0 || row(a.at) == row(b.at));
  }
  static Dbu gap(Point a, Point b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }
  /// Takes GCells out of `nodes` (y * nx + x of the net's pins, sorted) that
  /// need no wire of the global router. At least one stays.
  void drop(const Design& d, const BinGrid& g, Id net, std::vector<int>& nodes) const;

 private:
  /// Layers without wires against their direction: only pins on one track.
  bool straight(Point a, Point b, int l) const {
    if (((only_h_ | only_v_) >> l & 1u) == 0) return true;
    const bool h = (only_h_ >> l & 1u) != 0;
    return (h ? a.y == b.y : a.x == b.x) && tracks_[static_cast<std::size_t>(l)].axis(h, l).on(h ? a.y : a.x);
  }
  Dbu row(Point p) const { return (p.y - row_lo_) / row_height_; }
  Dbu length_ = 0, row_lo_ = 0, row_height_ = 0;
  bool lef_ = false;
  std::uint32_t layers_ = 0;  // bit l: such wires may be on layer l
  std::uint32_t only_h_ = 0, only_v_ = 0;  // bit l: only horizontal / vertical ones
  TrackMap up_;
  std::vector<TrackMap> tracks_;
};

/// Where the pins of a net are joined (pin_spot()), with the GCells they
/// belong to. `shapes`: whether to use the pins' shapes (stack from a LEF).
void route_pins_of(const Design& d, const BinGrid& g, const TrackMap& t, bool shapes, Id net, std::vector<RoutePin>& out);

}  // namespace hermes
