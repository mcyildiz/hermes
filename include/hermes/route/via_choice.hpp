#pragma once

// Which via type a via of the global router is.
//
// The router makes stacks: a point, the lowest and the highest layer. The type
// on each cut layer follows from the design's via types, so it is not stored:
//
//   * ordinary(): one per cut layer. One cut, metal along both layers'
//     directions, then what the LEF calls DEFAULT, then what keeps the design
//     rules, then the least metal.
//   * at_pin(): where a stack starts on a pin that the ordinary type's metal
//     would stick out of, another one-cut type that fits inside, if there is
//     one. These few vias carry their type (ViaStack::type()).
//
// Viewers, writers and reports ask here, so they all show the same vias.

#include <cstdint>
#include <span>
#include <vector>

#include "hermes/db/design.hpp"

namespace hermes {

class ViaChoice {
 public:
  ViaChoice() = default;  ///< No types.
  ViaChoice(const ViaTypes& types, std::span<const RoutingLayer> layers, double dbu_per_um);
  explicit ViaChoice(const Design& d);

  /// By the lower routing layer; -1: the design has no type there. Empty
  /// without via types.
  std::span<const std::int32_t> ordinary() const { return ordinary_; }

  /// Are there layers where at_pin() can differ from ordinary()?
  bool depends_on_pins() const { return !at_pin_.empty(); }
  /// Types to try for a via up from a pin on `layer`, the ordinary one first;
  /// empty if there is nothing to choose.
  struct Option {
    std::int32_t type;
    Rect metal;  ///< On the pin's layer, around the via.
  };
  std::span<const Option> at_pin(std::size_t layer) const {
    return layer < at_pin_.size() ? std::span<const Option>(at_pin_[layer]) : std::span<const Option>{};
  }

 private:
  std::vector<std::int32_t> ordinary_;
  std::vector<std::vector<Option>> at_pin_;
};

}  // namespace hermes
