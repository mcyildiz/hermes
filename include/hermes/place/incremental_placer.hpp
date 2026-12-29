#pragma once

// Incremental placement: makes a placement legal and good again after a
// change, from one moved cell to a large part of the design, and moves only
// cells near the change.

#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/par/job.hpp"
#include "hermes/place/placer.hpp"
#include "hermes/route/global_router.hpp"

namespace hermes {

struct IncrementalPlaceOptions {
  /// Density, padding, blockages, detailed placement: as for the whole design.
  PlacerOptions placer;
  /// Non-empty: nothing outside it changes; changed cells outside it, or
  /// across its border, are left as they are.
  Rect fence{};
  /// Cells up to this many rows from a changed cell may move, too; twice as
  /// far, and so on, where there is no room.
  int margin_rows = 6;
  /// Changed cells are put into the rows one by one where they are at most
  /// this share of the cell area around them. Above it, all cells there are
  /// legalized together; if the new cells (without a location) alone are more
  /// than that, global placement of all cells there comes first.
  double insert_share = 0.25;
};

struct IncrementalPlaceResult {
  std::size_t changed = 0;       ///< Cells that needed a new place.
  std::size_t windows = 0;       ///< Separate parts of the design they are in.
  std::size_t legalized_windows = 0;  ///< Of these, legalized as a whole.
  std::size_t global_windows = 0;     ///< Of these, placed by global placement first.
  std::size_t candidates = 0;    ///< Cells that could move.
  std::size_t moved = 0;         ///< Cells that have another place than before.
  std::size_t failed = 0;        ///< Changed cells without a legal place, left where they were.
  std::size_t outside = 0;       ///< Changed cells left alone because of the fence.
  double hpwl_before = 0.0, hpwl_after = 0.0;  ///< Of the nets on the candidates.
  bool cancelled = false;
  double seconds = 0.0;
};

class IncrementalPlacer {
 public:
  IncrementalPlacer();
  ~IncrementalPlacer();
  IncrementalPlacer(const IncrementalPlacer&) = delete;
  IncrementalPlacer& operator=(const IncrementalPlacer&) = delete;

  /// Finds legal places for `cells` near where they are now (moved, resized
  /// or added cells; one without a location starts in the middle of its nets)
  /// and, with detailed placement on, shortens the wires around them. For a
  /// macro or fixed cell in the list, the std cells under it are moved.
  /// The rest of the design is not changed. Flushes the design.
  IncrementalPlaceResult place(Design& design, std::span<const Id> cells, const IncrementalPlaceOptions& opts, RunControl* ctl = nullptr);

  /// place() for every std cell that is not legal now. Attached to a design
  /// with tracking on, only cells changed since the last call are checked;
  /// otherwise all are.
  IncrementalPlaceResult update(Design& design, const IncrementalPlaceOptions& opts, RunControl* ctl = nullptr);

  /// Follows the design's flushes, so that the cost of a call depends on the
  /// change and not on the size of the design. Needs Design::set_tracking(true).
  void attach(Design& design);
  void detach();

  struct State;

 private:
  std::unique_ptr<State> st_;
};

/// Std cells that are not legal: without a location, off the rows or sites,
/// on a hard blockage (if asked for), overlapping or too close (cell edge
/// spacing) to another cell. Of two movable std cells in conflict, the one
/// with the higher id. Ascending.
std::vector<Id> illegal_cells(const Design& design, bool hard_blockages = true);

struct DenseSpotFixOptions {
  PlacerOptions placer;
  Rect fence{};                 ///< Non-empty: only spots in it, and nothing outside it moves.
  int rounds = 4;               ///< Most searches for spots.
  int max_size = 40;            ///< Largest spot, GCells a side.
  /// Cells leave until the nets that must cross a spot's border are at most
  /// this share of its tracks.
  double usable = 0.95;
};

struct DenseSpotFixResult {
  int rounds = 0;
  std::size_t spots = 0;         ///< Places with a spot at the start (overlapping windows count once).
  std::size_t moved = 0;         ///< Cells taken out of them.
  double overflow_before = 0.0;  ///< DenseSpots::overflow.
  double overflow_after = 0.0;
  DenseSpots left;               ///< What could not be fixed.
};

/// Takes cells out of the spots that more nets must leave than there are
/// tracks (GlobalRouter::dense_spots()), mostly small pockets between macros:
/// those cells that take the most nets with them. Each goes to a legal place
/// outside, near the other cells of its nets. `found`: the spots, if known.
/// Flushes the design if something moved.
DenseSpotFixResult fix_dense_spots(Design& design, const GlobalRouter& router, const DenseSpotFixOptions& opts,
                                   const DenseSpots* found = nullptr, RunControl* ctl = nullptr);

}  // namespace hermes
