#pragma once

// The placer's options as a user sets them (option area "pl"): PlacerOptions
// plus what depends on the design's units and what only legalization needs.

#include <vector>

#include "hermes/place/placer.hpp"

namespace hermes {

/// A density limit in microns (pl.user.density_regions).
struct DensityRegionUm {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0, limit = 1;
};

struct PlacementOptions : PlacerOptions {
  std::vector<DensityRegionUm> regions_um;
  bool legalize_macros = true, legalize_cells = true;  ///< The 'legalize' command.

  /// For a design with this many database units per micron.
  PlacerOptions placer(double dbu_per_micron) const;
};

}  // namespace hermes
