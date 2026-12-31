#pragma once

// How many routing layers hermes takes. Everything that depends on it (stored
// wires, masks, array sizes, the layer list and the shaders of the GUI, the
// checks when a design is read) uses these constants: change kLayerBits to
// change it.

#include <bitset>
#include <cstdint>
#include <format>
#include <stdexcept>

namespace hermes {

inline constexpr int kLayerBits = 7;
/// Layers are 0 .. kMaxRoutingLayers - 1. One number less than the bits have.
inline constexpr int kMaxRoutingLayers = (1 << kLayerBits) - 1;
/// "No layer", where a layer is one byte.
inline constexpr std::uint8_t kNoLayer = 0xff;
static_assert(kMaxRoutingLayers <= kNoLayer, "layers are stored in one byte");

/// Bit l: layer l.
using LayerMask = std::bitset<kMaxRoutingLayers>;

/// A layer or none (-1) in one byte.
class LayerOrNone {
 public:
  constexpr LayerOrNone() = default;
  constexpr LayerOrNone(int l) : v_(l < 0 ? kNoLayer : static_cast<std::uint8_t>(l)) {}
  constexpr operator int() const { return v_ == kNoLayer ? -1 : v_; }
  /// As files have it: -1 is 0xff.
  constexpr std::int8_t raw() const { return static_cast<std::int8_t>(v_); }
  static constexpr LayerOrNone of_raw(std::int8_t b) { return static_cast<int>(static_cast<std::uint8_t>(b)) == kNoLayer ? LayerOrNone() : LayerOrNone(static_cast<std::uint8_t>(b)); }

 private:
  std::uint8_t v_ = kNoLayer;
};

/// Throws if a design has more routing layers than hermes takes.
inline void check_layer_count(long long layers) {
  if (layers > kMaxRoutingLayers) throw std::runtime_error(std::format("the design has {} routing layers; hermes takes up to {}", layers, kMaxRoutingLayers));
}

}  // namespace hermes
