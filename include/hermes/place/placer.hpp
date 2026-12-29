#pragma once

#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/par/job.hpp"
#include "hermes/par/stage_clock.hpp"
#include "hermes/place/detailed_placement.hpp"
#include "hermes/place/legalizer.hpp"
#include "hermes/route/global_router.hpp"
#include "hermes/place/timing_price.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

/// Upper limit on how full a part of the die may get.
struct DensityRegion {
  Rect area;                 ///< DBU; clipped to the die.
  double max_density = 1.0;  ///< In (0, 1]. Above target_density it changes nothing.
};

struct PlacerOptions {
  int max_iterations = 1000;        ///< Upper bound; usually stops on stop_overflow.
  /// Target bin utilization. Filler cells make up the difference so the
  /// electrostatic equilibrium spreads cells to this density, not to 100%.
  /// Only area on placement rows counts. Where the cells fill more of it than
  /// this, global placement warns and uses the fullness they need.
  double target_density = 0.85;
  /// Optional local limits below target_density (none by default). Where
  /// regions overlap the lowest limit counts.
  std::vector<DensityRegion> density_regions;
  /// Free sites kept beside every std cell (CellLegalizerOptions::
  /// padding_sites). Global placement counts them as cell area, so it leaves
  /// the room legalization needs. If the padded cells exceed what the target
  /// density can hold, global placement counts only the share that fits.
  int padding_sites = 1;
  /// Keep movable cells off the input's hard placement blockages
  /// (Design::hard_blockages()) in every placement step.
  bool hard_blockages = true;

  // Analytic global placement: Nesterov's method on
  //   sum_nets w * WA(gamma) + lambda * electrostatic energy
  // (ePlace / RePlAce). Macros sit in the same density field as std cells.
  double stop_overflow = 0.07;      ///< Stop once density overflow is below this.
  int bins_x = 0;                   ///< Density grid (0 = auto; rounded up to 2^k).
  int bins_y = 0;
  double initial_density_penalty = 8e-5;  ///< lambda_0 = this * |grad WL| / |grad D|.
  int max_backtracks = 10;          ///< Step-size backtracking per Nesterov step.
  unsigned seed = 1;                ///< Initial jitter and filler positions.
  /// Global-placement progress goes to log channel "place.gp": every
  /// iteration at Debug, and every `log_interval` iterations (and the first)
  /// at Verbose. 0 = Debug only. Turn it on with e.g. `--log place.gp=verbose`.
  int log_interval = 50;

  // Timing-driven: net weight = 1 + timing_weight * criticality^timing_exponent
  int timing_interval = 25;         ///< Iterations between STA updates (0 = off).
  double timing_weight = 2.0;
  double timing_exponent = 2.0;

  // Routability-driven: cells in bins over `inflation_threshold` utilization
  // are virtually inflated so density spreading pushes them apart.
  int routability_interval = 25;    ///< Iterations between congestion updates (0 = off).
  double inflation_threshold = 1.0;
  double max_inflation = 2.5;
  /// Inflation only starts once density overflow is below this: before cells
  /// have spread, the congestion estimate says little about the final layout.
  double routability_start_overflow = 0.3;
  /// Pin density: near the end of global placement, windows of GCells that
  /// more nets must leave than there are tracks across the border
  /// (pin_density.hpp) get their cells enlarged too, and placement goes on.
  /// In finished placements these are mostly pockets of cells between macros,
  /// 16 to 32 GCells wide. Needs a router and
  /// routability_interval > 0.
  bool pin_density = true;
  double pin_density_start_overflow = 0.15;  ///< Checked below this density overflow.
  int pin_density_interval = 20;             ///< Iterations between checks.
  int pin_density_rounds = 4;                ///< Most checks that enlarge cells.
  int pin_density_window = 32;               ///< Largest window side, GCells.
  double pin_density_usable = 0.85;          ///< Share of the tracks counted (DenseSpotOptions::usable).

  /// Density screen: from early in global placement, areas get a lower
  /// density limit where the cells they could hold have more nets than the
  /// tracks inside and leading out can take (src/place/density_screen.hpp).
  /// Only areas that are hard to leave, such as between macros: their border has
  /// at most screen_closed of the tracks of an open one. Needs a router and routability_interval > 0.
  bool screen = true;
  double screen_start_overflow = 0.8;  ///< Set up below this density overflow, then updated
  double screen_stop_overflow = 0.3;   ///< every screen_interval iterations down to this one.
  int screen_interval = 25;            ///< (Not where the cells have hardly spread since.)
  double screen_closed = 0.5;          ///< 1: every area.
  int screen_window = 32;              ///< Largest area looked at, GCells per side.
  double screen_usable = 0.85;         ///< Share of the tracks counted on.

  bool legalize = true;
  /// Mixed-size refinement: once macro legalization has fixed the macros,
  /// std cells still sitting on them would be pushed off by the legalizer
  /// in a staircase that costs wirelength. If more than `refine_min_overlap`
  /// of the std-cell area overlaps a macro, a short global-placement pass
  /// (macros fixed, fillers and density penalty carried over) re-spreads the
  /// cells first, for at most `refine_iterations` iterations or until the
  /// density overflow is below stop_overflow. 0 iterations = off, the default:
  /// on ISPD 2006 newblue1 and newblue2 the pass made wires longer (HPWL +2.5%
  /// and +6.4%) and took nearly all of the legalization time. Designs without
  /// movable macros never run it.
  int refine_iterations = 0;
  double refine_min_overlap = 0.002;
  /// Starting density penalty = this * the global placer's final penalty.
  double refine_lambda_scale = 1.0;
  /// Shorten wires after legalization (hermes::detailed_placement()): swaps,
  /// moves and reorders cells. Off = the legalized global placement as it is.
  bool detailed_placement = true;
  int detailed_passes = 3;             ///< DetailedPlacementOptions::passes.
  double detailed_min_gain = 0.002;    ///< DetailedPlacementOptions::min_gain.
  double detailed_max_growth = 0.02;   ///< DetailedPlacementOptions::max_growth.
  /// Detailed placement looks at routing congestion too (needs a router): one
  /// quick pattern route on GCells of detailed_congestion_rows rows, then moves
  /// are judged by wire length + a surcharge in nearly full GCells
  /// (DetailedPlacementOptions::congestion and the two after it). Whole-design
  /// placement and legalization only, not regions or incremental placement.
  bool detailed_congestion = true;
  double detailed_congestion_rows = 12.0;
  double detailed_congestion_weight = 0.15;
  double detailed_congestion_start = 0.8;
  /// Detailed placement looks at slack too (needs a timing engine): before each
  /// round the engine says which nets are critical, and their wires cost more
  /// (net_timing_price()). Whole-design placement and legalization only.
  bool detailed_timing = true;
  double detailed_timing_weight = TimingPriceOptions{}.weight;
  double detailed_timing_exponent = TimingPriceOptions{}.exponent;
  TimingPriceOptions timing_price() const { return {detailed_timing_weight, detailed_timing_exponent}; }
  /// Options of detailed placement for the whole design, without net weights, congestion and timing.
  DetailedPlacementOptions detailed() const;
  /// Then take cells out of places that more nets must leave than there are
  /// tracks, such as pockets between macros (hermes::fix_dense_spots()).
  bool fix_dense_spots = true;
  int dense_spot_rounds = 4;           ///< DenseSpotFixOptions::rounds.
  double dense_spot_usable = 0.95;     ///< DenseSpotFixOptions::usable.
  /// Incremental placement (IncrementalPlaceOptions).
  int incremental_margin_rows = 6;
  double incremental_insert_share = 0.25;
  /// Start cells with Cell::placed (DEF PLACED/FIXED, a placed .pl, a saved
  /// result) at their current location instead of the center of the rows.
  bool keep_placed = true;
};

struct PlacementResult {
  int iterations = 0;
  double hpwl = 0.0;
  double wns_ps = 0.0;
  double tns_ps = 0.0;
  double overflow = 0.0;             ///< Routing (congestion map) overflow.
  int pin_density_rounds = 0;        ///< Checks that enlarged cells in dense spots.
  /// Areas of the result that more nets must leave than there are tracks, and
  /// the overflow every routing has there (at least). Only with pin_density, screen or fix_dense_spots.
  DenseSpots dense;
  std::size_t dense_cells_moved = 0; ///< Cells taken out of such areas after legalization.
  double max_utilization = 0.0;
  double density_overflow = 0.0;     ///< Global-placement density overflow at exit.
  bool diverged = false;             ///< Global placement ran away (warning PLC-0007): HPWL is far too long.
  double global_hpwl = 0.0;          ///< HPWL right after global placement.
  /// Fraction of std-cell area on (legalized) macros before refinement, and
  /// the refinement iterations run (0 = skipped).
  double macro_overlap = 0.0;
  int refine_iterations = 0;
  double legalize_ms = 0.0;          ///< Macro + cell legalization (and refinement) time.
  bool cancelled = false;            ///< Stopped early by RunControl::request_cancel().
  std::size_t instances = 0;         ///< Movable cells and macros at the start.
  std::vector<par::StageTime> stages;  ///< Time per step, in order.
};

/// Placer-owned per-object state, in arrays indexed by design ids. Created by
/// MixedSizePlacer::run(); the Design never sees it.
struct PlacerState {
  /// Working net weights: Net::weight * (1 + timing_weight * crit^exp).
  std::vector<double> net_weight;
  /// Virtual inflation factor per cell (1.0 = none). It scales the cell's
  /// area in the density field (each side by sqrt(factor)).
  std::vector<double> inflation;
};

/// Mixed-size global placer (macros + standard cells placed together) with
/// embedded timing and routability feedback, followed by legalization and
/// detailed placement.
///
/// Flow inside run():
///   1. initial placement
///   2. global placement loop (Nesterov, WA wirelength + electrostatics)
///        - one Nesterov step, until density overflow < stop_overflow
///        - every `timing_interval`:      STA -> net re-weighting
///        - every `routability_interval`: router congestion -> cell inflation
///   3. macro legalization (fix macros), then, if turned on, a short refinement pass
///      when std cells overlap the macros (see PlacerOptions::refine_iterations)
///   4. standard-cell legalization
///   5. detailed placement
/// The design is flushed (Design::flush) after each step that writes
/// positions back, so listeners and snapshot readers follow progress.
class MixedSizePlacer {
 public:
  explicit MixedSizePlacer(PlacerOptions opts = {}) : opts_(opts) {}

  /// `sta` and `router` may be null to disable timing / routability feedback.
  /// With `ctl` (e.g. from a background job, see "hermes/par/job.hpp") the
  /// placer reports progress, writes back and flushes whenever
  /// ctl->publish_due() (so snapshot readers follow global placement), and
  /// stops at the next iteration when cancelled, leaving the design flushed
  /// at the last written-back positions (result.cancelled = true).
  PlacementResult run(Design& design, StaEngine* sta, const GlobalRouter* router,
                      RunControl* ctl = nullptr);

  /// State of the last run (net weights, inflation), indexed by design ids.
  const PlacerState& state() const { return state_; }
  /// Current virtual inflation factor per cell (see PlacerState::inflation).
  const std::vector<double>& inflation() const { return state_.inflation; }

  /// Statistics from the last run's legalization steps.
  const MacroLegalizeResult& macro_legalize_result() const { return macro_result_; }
  const CellLegalizeResult& cell_legalize_result() const { return cell_result_; }
  const DetailedPlacementResult& detailed_placement_result() const { return detailed_result_; }

 private:
  void initial_placement(Design& design);
  void update_timing_weights(Design& design, StaEngine& sta);
  /// Returns true if any cell's inflation changed.
  bool update_routability(Design& design, const GlobalRouter& router,
                          CongestionMap& map);
  /// Enlarges the cells in dense spots. Returns true if any changed.
  bool update_pin_density(const Design& design, const GlobalRouter& router);
  DenseSpots find_dense_spots(const Design& design, const GlobalRouter& router) const;
  /// Warns about PlacementResult::dense.
  void report_dense_spots(const PlacementResult& res) const;
  void legalize_macros(Design& design);
  /// Mixed-size refinement after macro legalization; returns iterations run.
  int refine_after_macros(Design& design, const std::vector<double>& fillers, double lambda,
                          PlacementResult& res, RunControl* ctl);
  void legalize_cells(Design& design);
  void detailed_place(Design& design, const GlobalRouter* router, StaEngine* sta);
  void clamp_to_die(Design& design, Id cell) const;

  PlacerOptions opts_;
  PlacerState state_;
  MacroLegalizeResult macro_result_;
  CellLegalizeResult cell_result_;
  DetailedPlacementResult detailed_result_;
};

}  // namespace hermes
