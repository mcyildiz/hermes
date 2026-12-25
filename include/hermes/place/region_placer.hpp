#pragma once

// Global placement inside one region of a design.
//
// The cells of a region::Scope are placed again, from where they are, with the
// same analytic engine as the whole design (MixedSizePlacer): the region is the
// die, everything else in it is an obstacle, and nets that leave it pull on
// their cells from where their other pins are. Then the cells are legalized in
// the region. Nothing outside the scope is changed, and apart from the scope
// nothing is read but the pins of its nets.

#include <string>
#include <vector>

#include "hermes/par/job.hpp"
#include "hermes/par/stage_clock.hpp"
#include "hermes/place/placer.hpp"
#include "hermes/region/region.hpp"

namespace hermes {

struct RegionPlaceOptions {
  /// As for the whole design. The feedback intervals are not used: timing and
  /// congestion come in through the two arrays below. If the cells need more
  /// room than target_density gives them, the region gets just the density it
  /// needs (RegionPlaceResult::density).
  PlacerOptions placer;
  std::vector<double> net_weight;  ///< Per Scope::nets; empty = the nets' own weights.
  std::vector<double> inflation;   ///< Per Scope::cells (>= 1); empty = none.
};

struct RegionPlaceResult {
  Rect area;
  std::size_t cells = 0;        ///< Cells that could move.
  std::size_t across = 0;       ///< Std cells that stayed because they cross the border.
  std::size_t macros = 0;       ///< Movable macros that stayed.
  int iterations = 0;
  double utilization = 0.0;     ///< Cell area over the free area on the region's whole rows.
  double density = 0.0;         ///< Target density used.
  bool density_raised = false;  ///< The cells needed more than placer.target_density.
  double density_overflow = 0.0;
  double hpwl_before = 0.0, hpwl_after = 0.0;  ///< Of the nets on the region's cells.
  CellLegalizeResult legalize;
  /// Why the region was put back as it was ("" = it was placed). Happens when
  /// its cells do not fit, and on cancel.
  std::string restored;
  bool cancelled = false;
  std::vector<par::StageTime> stages;
};

/// Places the scope's cells. The result is all or nothing: every cell legal
/// (unless placer.legalize is off), or every cell back where it was. Flushes
/// the design.
RegionPlaceResult place_region(Design& design, const region::Scope& scope, const RegionPlaceOptions& opts,
                               RunControl* ctl = nullptr);

}  // namespace hermes
