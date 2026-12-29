#pragma once

#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/route/route_demand.hpp"

namespace hermes {

struct DetailedPlacementOptions {
  /// Cells that may move. Empty = every movable std cell (inside `fence` if
  /// one is given). Nothing else moves.
  std::span<const Id> cells;
  /// Cells without a legal place yet (moved, resized, new). Each is first put
  /// into the rows at the legal place that moves it, and up to eight neighbors
  /// that make room, least from where it is now. Then it counts as one of `cells`.
  std::span<const Id> insert;
  /// Cells do not move into or out of these areas, and none is inserted there.
  std::span<const Rect> closed;
  /// With `cells` and `fence`: the other cells in and beside the fence
  /// (region::Scope::obstacles), so that nothing else of the design is read.
  std::optional<std::span<const Id>> obstacles;
  /// Non-empty: only cells wholly inside it move, and they stay inside.
  Rect fence{};
  /// Weight per net id (e.g. from timing). Empty = every net counts the same.
  std::span<const double> net_weight;
  /// Extra price per net id as the cells are now, as a share of the wire length
  /// (net_timing_price()); asked before each round, so prices follow the moves.
  /// A net costs net_weight * (1 + price) * length. May flush the design, not
  /// change it. Empty function or empty result = no net costs more.
  std::function<std::vector<double>(Design&)> timing;
  int padding_sites = 1;        ///< As in CellLegalizerOptions.
  bool hard_blockages = true;   ///< As in CellLegalizerOptions.
  /// A cell moves into free space only where that leaves the area around it
  /// (about 8 x 8 rows) no fuller than this. Areas that global placement kept
  /// emptier, such as those with few routing tracks, stay about as full as
  /// they are (see `max_growth`). Swaps are not limited.
  double max_density = 0.85;
  /// Most cell area free moves may add to such an area, as a share of the area.
  double max_growth = 0.02;
  /// Where wires go and how much room there is, e.g.
  /// GlobalRouter::pattern_demand(); asked once, then kept up to date as cells
  /// move. With it a move must lower
  ///   HPWL + surcharge for wire in GCells that are nearly full,
  /// so a large gain in length still wins over some congestion, and moving out
  /// of full GCells is worth a little length. Empty = HPWL alone. Without
  /// full GCells the result is the same as without it.
  RouteDemandSource congestion;
  /// Surcharge where the last track of a GCell is taken, as a share of the wire
  /// length there. It starts at `congestion_start` of the tracks and grows with
  /// the overflow, up to three times this.
  double congestion_weight = 0.15;
  double congestion_start = 0.8;
  int passes = 3;               ///< Most rounds of all moves.
  double min_gain = 0.002;      ///< Stop after a round that shortens the wires by less than this share.
};

struct DetailedPlacementResult {
  int inserted = 0;
  std::vector<Id> left;         ///< Of `insert`: no room, or taller than a row. They are where they were.
  int swaps = 0;                ///< Pairs of cells that changed places.
  int moves = 0;                ///< Cells moved into free space elsewhere.
  int reorders = 0;             ///< Groups of neighbors put in another order.
  int shifts = 0;               ///< Cells slid within their gap.
  int passes = 0;
  /// Of the whole design, or of the nets on `cells` if those are given.
  double hpwl_before = 0.0;
  double hpwl_after = 0.0;
};

/// Shortens wires on a legal placement and keeps it legal. Each round
///   - moves cells toward the middle of their nets, by trading places with a
///     cell there or into free space,
///   - puts groups of three neighbors in a row into their best order,
///   - slides cells in the free space beside them,
/// whenever that lowers HPWL. Padding, cell edge spacing and hard blockages are
/// kept as in legalize_cells(); where a row segment has no padding now, none
/// is asked for. Multi-row cells and macros do not move. Nets with more than
/// 100 pins are ignored. The result does not depend on the number of threads.
/// Does not flush, but `timing` may.
DetailedPlacementResult detailed_placement(Design& design, const DetailedPlacementOptions& opts = {});

}  // namespace hermes
