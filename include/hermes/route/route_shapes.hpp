#pragma once

// Wire shapes of the global router's routes, for viewers and reports that
// want to SEE wires (the GUI), not just usage totals.
//
// RouteShapes is an immutable copy of every net's route (GlobalRouter::
// shapes()), so it can be read from any thread while the router works on.
// Every wire lies on a track of its layer; wires of different nets may lie on
// each other. Pins with shapes (LEF/DEF) are joined on their own layer, at the
// point pin_spot() chooses. Every wire runs in its layer's direction;
// a pin off the tracks has a short piece on its own layer to the nearest one.

#include <algorithm>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "hermes/core/types.hpp"
#include "hermes/db/bin_grid.hpp"
#include "hermes/route/packed_wire.hpp"
#include "hermes/route/route_usage.hpp"

namespace hermes {

struct WireSegment {
  Point a, b;        ///< Axis-parallel: a.x == b.x or a.y == b.y.
  int layer = 0;     ///< Index into the LayerStack.
  std::int32_t width = 0;  ///< Wire width in DBU, always > 0 (LayerStack::wire_width).
};
static_assert(sizeof(WireSegment) == 40);  // width sits in what was padding

struct ViaShape {
  Point at;
  int from = 0, to = 0;  ///< Layers (from < to): one via per cut in between.
  std::int32_t type = -1;  ///< Index into Design::via_types(); -1: the ordinary one of each cut layer (ViaChoice).
  std::size_t count() const { return static_cast<std::size_t>(to - from); }
};

/// How full the tracks of each layer are.
struct TrackFill {
  BinGrid grid;
  /// [layer of the wires][GCell] in 1/255 of the tracks: wires together with
  /// power/ground metal and what else blocks tracks, and the wires alone.
  /// Empty: no wires of the router there.
  std::vector<std::vector<std::uint8_t>> share, wires;
  std::vector<double> tracks;  ///< [layer] of one GCell.
};

class RouteShapes {
 public:
  /// In DBU from the lower left corner of grid().region().
  using Wire = WireShape;
  using Via = ViaStack;

  const LayerStack& stack() const { return stack_; }
  const BinGrid& grid() const { return grid_; }
  std::size_t num_nets() const { return wire_begin_.empty() ? 0 : wire_begin_.size() - 1; }
  std::size_t num_wires() const { return num_wires_; }
  std::size_t num_vias() const { return vias_.size(); }
  /// Wires of the whole design on one layer.
  std::size_t wires_on(int layer) const { return per_layer_[static_cast<std::size_t>(layer)]; }

  /// Empty for a net without a route.
  WireRange wires(Id net) const { return {slice(wires_, wire_begin_, net), vertical_}; }
  std::span<const Via> vias(Id net) const { return slice(vias_, via_begin_, net); }
  /// The type (index into Design::via_types()) that `v` is between routing
  /// layers `lower` and `lower` + 1; -1: the design has none there.
  std::int32_t via_type(const Via& v, std::size_t lower) const {
    return v.type() >= 0 ? v.type() : lower < ordinary_vias_.size() ? ordinary_vias_[lower] : -1;
  }

  /// Width of a wire with WireShape::own_rule; `it`: from wires().
  std::int32_t own_width(const WireRange::iterator& it) const {
    const auto k = static_cast<std::uint32_t>(it.piece() - wires_.data());
    const auto w = std::lower_bound(widths_.begin(), widths_.end(), k, [](const auto& a, std::uint32_t b) { return a.first < b; });
    return w != widths_.end() && w->first == k ? w->second : 0;
  }
  /// A rectangle of metal of a net besides its wires (WirePatch).
  struct Patch {
    Id net;
    std::int32_t layer, xlo, ylo, xhi, yhi;
  };
  std::span<const Patch> patches(Id net) const {
    const auto [a, b] = std::equal_range(patches_.begin(), patches_.end(), Patch{net, 0, 0, 0, 0, 0}, [](const Patch& x, const Patch& y) { return x.net < y.net; });
    return {a, b};
  }

  std::size_t memory_bytes() const {
    return wires_.capacity() * sizeof(PackedWire) + vias_.capacity() * sizeof(Via) +
           widths_.capacity() * sizeof(widths_[0]) + patches_.capacity() * sizeof(Patch) + (wire_begin_.capacity() + via_begin_.capacity()) * sizeof(std::uint32_t);
  }

 private:
  friend class GlobalRouter;
  template <class T>
  static std::span<const T> slice(const std::vector<T>& v, const std::vector<std::uint32_t>& begin, Id net) {
    const auto i = static_cast<std::size_t>(net);
    if (net < 0 || i + 1 >= begin.size()) return {};
    return {v.data() + begin[i], v.data() + begin[i + 1]};
  }

  LayerStack stack_;
  BinGrid grid_;
  std::vector<std::uint32_t> wire_begin_, via_begin_;  // num nets + 1
  LayerDirections vertical_;
  std::vector<PackedWire> wires_;
  std::size_t num_wires_ = 0;
  std::vector<Via> vias_;
  std::vector<std::int32_t> ordinary_vias_;  // ViaChoice::ordinary()
  std::vector<std::pair<std::uint32_t, std::int32_t>> widths_;  // ascending: place in wires_, width
  std::vector<Patch> patches_;  // by net
  std::vector<std::size_t> per_layer_;
};

}  // namespace hermes
