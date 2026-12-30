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

#include <cstdint>
#include <span>
#include <vector>

#include "hermes/core/types.hpp"
#include "hermes/db/bin_grid.hpp"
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
  /// A straight wire, in DBU from the lower left corner of grid().region().
  struct Wire {
    std::int32_t x, y;        ///< Its left or lower end.
    std::int32_t length;      ///< Upwards if vertical, else to the right.
    std::uint16_t layer;      ///< Index into stack().layers.
    std::uint16_t vertical;
    std::int32_t x1() const { return vertical ? x : x + length; }
    std::int32_t y1() const { return vertical ? y + length : y; }
  };
  /// Vias at (x, y) from layer lo up to layer hi.
  struct Via {
    std::int32_t x, y;
    std::uint16_t lo, hi;
  };
  static_assert(sizeof(Wire) == 16 && sizeof(Via) == 12);

  const LayerStack& stack() const { return stack_; }
  const BinGrid& grid() const { return grid_; }
  std::size_t num_nets() const { return wire_begin_.empty() ? 0 : wire_begin_.size() - 1; }
  std::size_t num_wires() const { return wires_.size(); }
  std::size_t num_vias() const { return vias_.size(); }
  /// Wires of the whole design on one layer.
  std::size_t wires_on(int layer) const { return per_layer_[static_cast<std::size_t>(layer)]; }

  /// Empty for a net without a route.
  std::span<const Wire> wires(Id net) const { return slice(wires_, wire_begin_, net); }
  std::span<const Via> vias(Id net) const { return slice(vias_, via_begin_, net); }

  std::size_t memory_bytes() const {
    return wires_.capacity() * sizeof(Wire) + vias_.capacity() * sizeof(Via) +
           (wire_begin_.capacity() + via_begin_.capacity()) * sizeof(std::uint32_t);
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
  std::vector<Wire> wires_;
  std::vector<Via> vias_;
  std::vector<std::size_t> per_layer_;
};

}  // namespace hermes
