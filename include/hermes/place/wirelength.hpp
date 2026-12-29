#pragma once

#include <span>

#include "hermes/db/design.hpp"

namespace hermes {

struct WirelengthOptions {
  /// Cells that may move. Empty = every movable std cell (inside `fence` if
  /// one is given). Nothing else moves.
  std::span<const Id> cells;
  /// Non-empty: only cells fully inside it move, and they stay inside.
  Rect fence{};
  int padding_sites = 1;   ///< As in CellLegalizerOptions.
  bool hard_blockages = true;  ///< As in CellLegalizerOptions.
  int passes = 3;          ///< Sweeps over all rows (stops early when nothing moves).
};

struct WirelengthResult {
  int shifts = 0;          ///< Cells slid within their gap.
  int swaps = 0;           ///< Neighbors that changed places.
  double hpwl_before = 0.0;
  double hpwl_after = 0.0;
};

/// Shortens wires on a legal placement and keeps it legal: slides cells in
/// the free space beside them and swaps neighbors in a row whenever that
/// lowers HPWL. Cells never change rows; multi-row cells do not move. Nets
/// with more than 100 pins are ignored. Writes the design in one
/// move_cells() batch (not flushed).
WirelengthResult improve_wirelength(Design& design, const WirelengthOptions& opts = {});

}  // namespace hermes
