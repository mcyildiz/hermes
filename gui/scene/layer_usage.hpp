#pragma once

// Overflow and free tracks of the routing layers that are shown: track demand
// minus capacity per GCell, from the global router's usage (the numbers of
// the QoR report). Layers of one direction are added up; the two directions
// never are.

#include <cstdint>
#include <string>

#include "gui/scene/scene.hpp"
#include "hermes/route/route_usage.hpp"

namespace hermes::gui {

/// Value of a GCell where the chosen layers have no tracks and no wires.
inline constexpr float kNoTracks = -1e30f;

/// Demand minus capacity of the chosen layers (bit l of `metals` = stack
/// layer l) in tracks: > 0 overflow, < 0 free. With both directions chosen
/// each GCell shows its worse one. vmin / vmax ignore kNoTracks.
ScalarImage overflow_image(const RouteUsage3D& u, const LayerMask& metals);

/// The exact numbers of the GCell at `p` (world DBU): one line per direction,
/// and per layer where several are added up. Empty outside the grid.
std::string overflow_text(const RouteUsage3D& u, const LayerMask& metals, Point p);

/// Per direction of the chosen layers: overflowed GCells, total overflow and
/// free tracks over the die.
std::string overflow_summary(const RouteUsage3D& u, const LayerMask& metals);

}  // namespace hermes::gui
