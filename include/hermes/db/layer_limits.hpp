#pragma once

// How many routing layers hermes takes. Everything that depends on it (stored
// wires, masks, array sizes, the layer list and the shaders of the GUI, the
// checks when a design is read) uses these constants: change kLayerBits to
// change it.

#include <bitset>
#include <cstdint>

namespace hermes {

inline constexpr int kLayerBits = 7;
/// Layers are 0 .. kMaxRoutingLayers - 1. One number less than the bits have.
inline constexpr int kMaxRoutingLayers = (1 << kLayerBits) - 1;
/// "No layer", where a layer is one byte.
inline constexpr std::uint8_t kNoLayer = 0xff;
static_assert(kMaxRoutingLayers <= kNoLayer, "layers are stored in one byte");

/// Bit l: layer l.
using LayerMask = std::bitset<kMaxRoutingLayers>;

}  // namespace hermes
