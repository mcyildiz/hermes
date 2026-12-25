#pragma once

// Wire shapes of the global router's routes, for viewers and reports that
// want to SEE wires (the GUI), not just usage totals.
//
// RouteShapes is an immutable copy of every net's route (GlobalRouter::
// shapes()), so it can be read from any thread while the router works on.
// Global routes run from GCell center to GCell center; they have a layer but
// no track inside the GCell. Coordinates are therefore stored as GCell
// indices (10 bytes per wire, 6 per via).
// Nets with all pins in one GCell are routed on their real pin positions:
// their wires and vias are LocalWire and LocalVia, in DBU.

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

class RouteShapes {
 public:
  /// A straight wire from GCell (x0, y0) to (x1, y1), x0 <= x1, y0 <= y1.
  struct Wire {
    std::uint16_t x0, y0, x1, y1;
    std::uint16_t layer;      ///< Index into stack().layers.
  };
  /// Vias at GCell (x, y) from layer lo up to layer hi.
  struct Via {
    std::uint16_t x, y;
    std::uint8_t lo, hi;
  };
  static_assert(sizeof(Wire) == 10 && sizeof(Via) == 6);
  /// A wire and a via stack inside one GCell, in DBU from the lower left
  /// corner of grid().region().
  struct LocalWire {
    std::int32_t x0, y0, x1, y1;
    std::int32_t layer;
  };
  struct LocalVia {
    std::int32_t x, y;
    std::int32_t lo, hi;
  };

  const LayerStack& stack() const { return stack_; }
  const BinGrid& grid() const { return grid_; }
  std::size_t num_nets() const { return wire_begin_.empty() ? 0 : wire_begin_.size() - 1; }
  std::size_t num_wires() const { return wires_.size() + local_wires_.size(); }
  std::size_t num_vias() const { return vias_.size() + local_vias_.size(); }
  /// Wires of the whole design on one layer.
  std::size_t wires_on(int layer) const { return per_layer_[static_cast<std::size_t>(layer)]; }

  /// Empty for a net the router does not know, or one inside a single GCell.
  std::span<const Wire> wires(Id net) const { return slice(wires_, wire_begin_, net); }
  std::span<const Via> vias(Id net) const { return slice(vias_, via_begin_, net); }
  /// Only for a net inside a single GCell.
  std::span<const LocalWire> local_wires(Id net) const { return slice(local_wires_, local_wire_begin_, net); }
  std::span<const LocalVia> local_vias(Id net) const { return slice(local_vias_, local_via_begin_, net); }

  std::size_t memory_bytes() const {
    return wires_.capacity() * sizeof(Wire) + vias_.capacity() * sizeof(Via) +
           local_wires_.capacity() * sizeof(LocalWire) + local_vias_.capacity() * sizeof(LocalVia) +
           (wire_begin_.capacity() + via_begin_.capacity() + local_wire_begin_.capacity() + local_via_begin_.capacity()) *
               sizeof(std::uint32_t);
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
  std::vector<std::uint32_t> local_wire_begin_, local_via_begin_;  // num nets + 1
  std::vector<LocalWire> local_wires_;
  std::vector<LocalVia> local_vias_;
  std::vector<std::size_t> per_layer_;
};

}  // namespace hermes
