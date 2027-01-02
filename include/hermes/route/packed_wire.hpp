#pragma once

// Wires and vias as they are stored, 12 bytes each.
//
// A wire has no direction of its own: it runs in that of its layer
// (LayerDirections), unless it is marked as special. Wires longer than
// PackedWire::kMaxLength are stored in pieces, one after the other. WireRange
// joins them again, so whoever reads wires sees each of them once.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <stdexcept>
#include <vector>

#include "hermes/core/types.hpp"
#include "hermes/db/layer_limits.hpp"

namespace hermes {

/// Bit l: wires on layer l run vertically.
using LayerDirections = LayerMask;

/// A straight wire. Coordinates are from a corner that its owner knows.
struct WireShape {
  std::int32_t x = 0, y = 0;  ///< Its left or lower end.
  std::int32_t length = 0;    ///< Upwards if vertical, else to the right.
  std::uint8_t layer = 0;     ///< Index into the LayerStack.
  bool vertical = false;
  bool own_rule = false;      ///< Not as wide as the net's other wires: see WireForm::rule.
  std::int32_t x1() const { return vertical ? x : x + length; }
  std::int32_t y1() const { return vertical ? y + length : y; }
  bool operator==(const WireShape&) const = default;
};

/// Vias at (x, y) from layer lo up to layer hi: either any vias that join
/// these layers, as the global router makes them, or one via of a known type
/// (Design::via_types()). A type covers one cut layer, so a stack of typed vias
/// is several of these at one point.
struct ViaStack {
  /// Bits for the type: what two layers leave of 32. Types from kMaxTypes on
  /// cannot be used for wires' vias.
  static constexpr int kTypeBits = 32 - 2 * kLayerBits;
  static constexpr std::int32_t kMaxTypes = (1 << kTypeBits) - 1;
  std::int32_t x = 0, y = 0;
  std::uint32_t lo : kLayerBits = 0;
  std::uint32_t hi : kLayerBits = 0;
  std::uint32_t type_code : kTypeBits = 0;  ///< Type + 1; 0: none.

  ViaStack() = default;
  ViaStack(std::int32_t x_, std::int32_t y_, int lo_, int hi_, std::int32_t type = -1)
      : x(x_), y(y_), lo(static_cast<std::uint32_t>(lo_) & kMaxRoutingLayers), hi(static_cast<std::uint32_t>(hi_) & kMaxRoutingLayers), type_code(static_cast<std::uint32_t>(type + 1) & kMaxTypes) {
    if (type >= kMaxTypes) throw std::out_of_range("too many via types");
  }
  std::int32_t type() const { return static_cast<std::int32_t>(type_code) - 1; }
  /// How many vias it is: one per cut layer.
  std::size_t count() const { return hi - lo; }
  bool operator==(const ViaStack&) const = default;
};

struct PackedWire {
  static constexpr int kLengthBits = 23;
  static constexpr std::int32_t kMaxLength = (1 << kLengthBits) - 1;
  std::int32_t x, y;
  std::uint32_t length : kLengthBits;  ///< kMaxLength: the next wire goes on from here.
  std::uint32_t special : 1;           ///< Runs across its layer's direction.
  std::uint32_t layer : kLayerBits;
  std::uint32_t own_rule : 1;          ///< WireShape::own_rule.
};
static_assert(sizeof(PackedWire) == 12 && sizeof(ViaStack) == 12 && PackedWire::kLengthBits + 2 + kLayerBits <= 32);

/// Appends a wire, in as many pieces as it takes.
template <class Out>
void pack_wire(const WireShape& w, const LayerDirections& vertical, Out&& out) {
  const bool special = w.vertical != vertical[w.layer];
  std::int32_t at = 0;
  for (;; at += PackedWire::kMaxLength) {
    const std::int32_t left = w.length - at;
    out(PackedWire{w.vertical ? w.x : w.x + at, w.vertical ? w.y + at : w.y,
                   static_cast<std::uint32_t>(std::min(left, PackedWire::kMaxLength)), special, w.layer, w.own_rule});
    if (left < PackedWire::kMaxLength) return;
  }
}

/// The wires in a list of packed ones.
class WireRange {
 public:
  class iterator {
   public:
    using value_type = WireShape;
    using difference_type = std::ptrdiff_t;
    using iterator_category = std::input_iterator_tag;
    using pointer = const WireShape*;
    using reference = WireShape;
    iterator() = default;
    iterator(const PackedWire* p, const LayerDirections* v) : p_(p), v_(v) {}
    WireShape operator*() const {
      WireShape w{p_->x, p_->y, static_cast<std::int32_t>(p_->length), static_cast<std::uint8_t>(p_->layer), (*v_)[p_->layer] != (p_->special != 0), p_->own_rule != 0};
      for (const PackedWire* q = p_; q->length == PackedWire::kMaxLength; w.length += static_cast<std::int32_t>(q->length)) ++q;
      return w;
    }
    iterator& operator++() {
      while (p_->length == PackedWire::kMaxLength) ++p_;
      ++p_;
      return *this;
    }
    iterator operator++(int) {
      const iterator was = *this;
      ++*this;
      return was;
    }
    bool operator==(const iterator& o) const { return p_ == o.p_; }
    /// The first piece.
    const PackedWire* piece() const { return p_; }

   private:
    const PackedWire* p_ = nullptr;
    const LayerDirections* v_ = nullptr;
  };

  WireRange() = default;
  /// Both must outlive the range.
  WireRange(std::span<const PackedWire> w, const LayerDirections& vertical) : w_(w), v_(&vertical) {}
  iterator begin() const { return {w_.data(), v_}; }
  iterator end() const { return {w_.data() + w_.size(), v_}; }
  bool empty() const { return w_.empty(); }
  /// Counts them: a wire in pieces is one.
  std::size_t size() const {
    return w_.size() - static_cast<std::size_t>(std::count_if(w_.begin(), w_.end(), [](const PackedWire& p) { return p.length == PackedWire::kMaxLength; }));
  }

 private:
  std::span<const PackedWire> w_;
  const LayerDirections* v_ = nullptr;
};

}  // namespace hermes
