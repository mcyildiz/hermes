#pragma once

// Where the wires of a placement will go, for steps that only need to know
// which GCells are nearly full: tracks used and available per GCell and
// direction. GlobalRouter::pattern_demand() finds it.

#include <functional>
#include <vector>

#include "hermes/db/bin_grid.hpp"

namespace hermes {

class Design;

struct RouteDemand {
  BinGrid grid;  ///< GCells. Empty vectors below: nothing known.
  /// Per GCell, of the fuller one of its two edges in that direction: tracks
  /// the nets use, and tracks there are.
  std::vector<float> h_use, h_cap, v_use, v_cap;
};

/// Anything that can say it.
using RouteDemandSource = std::function<RouteDemand(const Design&)>;

}  // namespace hermes
