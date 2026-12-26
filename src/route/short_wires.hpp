#pragma once

// Short direct connections between pins below the routing layers.
//
// The router's wires start on the bottom routing layer. Two pins of a net that
// are close may instead be joined right on the layer of the lower one, without
// a via up, if that is below the bottom routing layer: with M2 as the bottom
// one, M1 to M1 or M1 to a pin above it, never two pins that are both higher.
// "Close" is GlobalRouterOptions::direct_pin_connection_gcells or
// direct_pin_connection_length. No wire runs against its layer's direction:
// where the pins are not on one line, the part across is on the next layer up,
// and must not leave its GCell. The
// layers below the routing layers have no congestion count: a detailed router
// finds the way for wires this short.
//
// A pin may also get to a wire of its net on the next layer that way
// (reaches()), instead of over the layer above that.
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
  /// The tracks for them: `layer` in its direction, the next one up across it.
  const TrackMap& tracks(int layer) const { return tracks_[static_cast<std::size_t>(layer)]; }
  /// The layer of a wire that joins these pins, if it may (joins()).
  static int layer(const RoutePin& a, const RoutePin& b) { return a.layer < b.layer ? a.layer : b.layer; }
  bool on_layer(int l) const { return l < 32 && ((layers_ >> l) & 1u) != 0; }
  /// May a direct wire join these pins?
  bool joins(const RoutePin& a, const RoutePin& b) const {
    const int l = layer(a, b);
    if (!on_layer(l) || gap(a.at, b.at) >= length_ || (row_height_ > 0 && row(a.at) != row(b.at))) return false;
    const TrackMap& t = tracks(l);
    // Only the wire on layer l may leave the GCell: the graph counts the others.
    if (t.hl == l ? a.gy != b.gy : a.gx != b.gx) return false;
    return !t.rule[static_cast<std::size_t>(l)].right_way_only || (t.crossed(a.at, l) && t.crossed(b.at, l));
  }
  /// Whether one wire on their layer joins them.
  bool straight(const RoutePin& a, const RoutePin& b) const {
    const int l = layer(a, b);
    return tracks(l).hl == l ? a.at.y == b.at.y : a.at.x == b.at.x;
  }
  /// May a wire on the pin's layer, on a track there, lead from it to a wire
  /// across that layer's direction at `to`?
  bool reaches(const RoutePin& p, Dbu to) const {
    if (!on_layer(p.layer)) return false;
    const TrackMap& t = tracks(p.layer);
    const bool h = t.hl == p.layer;
    const Point end = h ? Point{to, p.at.y} : Point{p.at.x, to};
    return gap(p.at, end) < length_ && (row_height_ <= 0 || row(p.at) == row(end)) && t.axis(h, p.layer).on(h ? p.at.y : p.at.x);
  }
  static Dbu gap(Point a, Point b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }
  /// Takes GCells out of `nodes` (y * nx + x of the net's pins, sorted) that
  /// need no wire of the global router. At least one stays.
  void drop(const Design& d, const BinGrid& g, Id net, std::vector<int>& nodes) const;

 private:
  Dbu row(Point p) const { return (p.y - row_lo_) / row_height_; }
  Dbu length_ = 0, row_lo_ = 0, row_height_ = 0;
  bool lef_ = false;
  std::uint32_t layers_ = 0;  // bit l: such wires may be on layer l
  TrackMap up_;
  std::vector<TrackMap> tracks_;
};

/// Where the pins of a net are joined (pin_spot()), with the GCells they
/// belong to. `shapes`: whether to use the pins' shapes (stack from a LEF).
void route_pins_of(const Design& d, const BinGrid& g, const TrackMap& t, bool shapes, Id net, std::vector<RoutePin>& out);

}  // namespace hermes
