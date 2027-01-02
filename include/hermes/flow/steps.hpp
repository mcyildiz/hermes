#pragma once

// Flow steps: each engine as one call on a Design plus the engine state that
// lives between calls (FlowEngines, kept outside Design).
//
// The console commands (place, global_place, legalize, global_route,
// timing, qor, flow) and run_flow() are all built on these, so a step run
// on its own behaves exactly as it does inside the full flow.
//
//   FlowEngines eng;
//   place_design(d, eng, popts, &ctl);       // GP (router as congestion oracle) + legalization
//   global_route_design(d, eng);             // full route (placement changed)
//   d.move_cell(c, p); d.flush();
//   global_route_design(d, eng);             // incremental: only nets whose pins changed GCell
//   time_design(d, eng);
//   QorReport q = qor_design(d, eng);        // uses the router's routes when it has them
//
// Placement, legalization and routing steps end by logging a runtime report
// (runtime_report.hpp): time per 1M instances or nets, threads, CPU vs wall time.

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/flow/runtime_report.hpp"
#include "hermes/opt/optimizer.hpp"
#include "hermes/par/job.hpp"
#include "hermes/place/legalizer.hpp"
#include "hermes/place/placer.hpp"
#include "hermes/place/region_placer.hpp"
#include "hermes/place/detailed_placement.hpp"
#include "hermes/place/incremental_placer.hpp"
#include "hermes/qor/qor.hpp"
#include "hermes/io/common.hpp"
#include "hermes/route/global_router.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

/// Engine state that persists between steps. One per design; never stored
/// in Design. Not thread safe: one step at a time (e.g. one background job).
struct FlowEngines {
  explicit FlowEngines(GlobalRouterOptions router_opts = {});
  ~FlowEngines();

  /// Holds the global routes between steps. Steps that move most cells
  /// (place_design, global_place) drop its routes, so the next
  /// global_route_design() is a full route; small changes (legalize in a
  /// region, a moved cell) keep them and the next route is incremental.
  GlobalRouter router;
  /// Makes changed cells legal again. It may be attached to the design, which
  /// must then outlive this.
  IncrementalPlacer incremental;
  /// Timing settings; may change between steps.
  TimingOptions timing;
  /// Design version the routes were last brought up to date with (0 = none).
  std::uint64_t routed_version = 0;

  /// Drops the routes, but for wires that are kept (wire_kept()). Warns if
  /// there were detailed ones.
  void clear_routes();

  /// The timing engine that `timing` asks for, null if timing is off. Made
  /// when it is first needed, and again when `timing` changes. It takes its
  /// wires from the routes while they fit the design, else from the pins.
  /// Throws std::runtime_error if the engine cannot be made.
  StaEngine* sta(const Design& design);
  /// The same, up to date with the routes as they are in the middle of a route.
  /// For the router; the next sta() takes the wires as usual.
  StaEngine* draft_sta(const Design& design);
  /// How the routes keep to the layers of nets, for as long as this lives and
  /// the engine does not change. `climb`: um, less than 0: two GCells.
  std::shared_ptr<const LayerAdherence> adherence(const Design& design, double climb = -1.0);
  /// Lets the timing engine follow the changes of this design (tracking on),
  /// which must then outlive this. Else every update looks at all nets.
  void attach_timing(Design& design) { followed_ = &design; }
  /// Every step that makes routes calls it.
  void routes_changed() { ++route_serial_; }
  /// Changes with every routes_changed().
  std::uint64_t route_serial() const { return route_serial_; }

 private:
  class RouteWires;
  Design* followed_ = nullptr;
  std::uint64_t route_serial_ = 0, wires_serial_ = 0;
  TimingOptions made_with_;
  std::unique_ptr<RouteWires> wires_;
  std::unique_ptr<StaEngine> sta_;  ///< Reads *wires_: goes first.
};

// --- Placement -----------------------------------------------------------------

/// Mixed-size placement: global placement with timing and routability
/// feedback (the router is the congestion oracle), then legalization and
/// detailed placement as `opts` says. Drops the router's routes.
PlacementResult place_design(Design& design, FlowEngines& eng, const PlacerOptions& opts,
                             RunControl* ctl = nullptr);

/// The runtime report of a placement (place_design() has logged it already).
RuntimeReport placement_runtime(const PlacementResult& r);

/// Global placement only (no legalization, no detailed placement).
PlacementResult global_place_design(Design& design, FlowEngines& eng, PlacerOptions opts,
                                    RunControl* ctl = nullptr);

/// Global placement (and legalization, unless opts.legalize is off) inside
/// `area` only; see place_region(). Timing and congestion of the whole design
/// are looked at once, at the start (off with the intervals at 0). Keeps the
/// router's routes: reroute the region, or run an incremental route, next.
struct RegionPlaceStepResult {
  RegionPlaceResult place;
  double seconds = 0.0;
  RuntimeReport runtime;
};
RegionPlaceStepResult place_region_design(Design& design, FlowEngines& eng, const PlacerOptions& opts, const Rect& area,
                                          RunControl* ctl = nullptr);

struct LegalizeStepOptions {
  bool macros = true;   ///< Legalize movable macros (whole design; then they are fixed).
  bool cells = true;    ///< Std cells, to the nearest legal locations.
  int padding_sites = 1;  ///< See CellLegalizerOptions::padding_sites.
  bool hard_blockages = true;  ///< See CellLegalizerOptions::hard_blockages.
  bool detailed_placement = true;  ///< Then shorten wires (see hermes::detailed_placement()).
  DetailedPlacementOptions detailed;  ///< Its options; the cells and the fence come from below.
  /// For `detailed`: a look at congestion, with the kept wires of a router if
  /// one is given. Empty: wire length alone.
  std::function<RouteDemand(const Design&, const GlobalRouter* kept)> congestion;
  bool detailed_timing = true;  ///< Look at slack too, if `eng` has a timing engine (PlacerOptions::detailed_timing).
  TimingPriceOptions timing_price;
  /// Non-empty: only std cells wholly inside this rectangle move, and only
  /// they are checked and counted in the HPWL (see region::Scope).
  Rect fence{};
};

struct LegalizeStepResult {
  MacroLegalizeResult macros;
  CellLegalizeResult cells;
  DetailedPlacementResult detailed;  ///< All 0 unless detailed_placement was set.
  double hpwl_before = 0.0;
  double hpwl_after = 0.0;
  bool legal = false;       ///< check_legal() after the step.
  std::string violation;    ///< First violation when !legal.
  double seconds = 0.0;
  RuntimeReport runtime;
};

/// Legalizes the current placement (macros, then std cells). Keeps the
/// router's routes: the next global route updates them incrementally.
LegalizeStepResult legalize_design(Design& design, const LegalizeStepOptions& opts = {});
/// The same with eng.timing and the kept wires of eng.router for detailed placement (not in a fence).
LegalizeStepResult legalize_design(Design& design, FlowEngines& eng, LegalizeStepOptions opts);

struct IncrementalPlaceStepResult {
  IncrementalPlaceResult place;
  double seconds = 0.0;
  RuntimeReport runtime;
};

/// Finds legal places near where they are for `cells`, and for every std cell
/// that is not legal, and moves only cells near them (IncrementalPlacer).
/// Keeps the router's routes: the next global route updates them.
IncrementalPlaceStepResult incremental_place_design(Design& design, FlowEngines& eng, std::span<const Id> cells,
                                                    const IncrementalPlaceOptions& opts = {}, RunControl* ctl = nullptr);

struct DenseSpotStepResult {
  DenseSpotFixResult fix;
  double hpwl_before = 0.0;
  double hpwl_after = 0.0;
  double seconds = 0.0;
  RuntimeReport runtime;
};

/// Takes cells out of spots that cannot be routed (fix_dense_spots()).
/// Keeps the router's routes.
DenseSpotStepResult fix_dense_spots_design(Design& design, FlowEngines& eng, const DenseSpotFixOptions& opts = {}, RunControl* ctl = nullptr);

// --- Routing -------------------------------------------------------------------

enum class RouteMode {
  Auto,         ///< Incremental when the router has routes for this design, else full.
  Full,         ///< Route every net from scratch.
  Incremental,  ///< Reroute only nets whose pins changed GCell (routes first if needed).
};

struct RouteStepResult {
  GlobalRouteResult stats;      ///< Totals after the step (router.stats() for an incremental step).
  bool incremental = false;
  std::optional<RouteStage> stage;  ///< Set if only this step ran.
  RerouteResult reroute;        ///< Incremental / region steps.
  double seconds = 0.0;
  GlobalRouter::KeptNets kept;  ///< Nets with fixed wires, after the step.
  std::size_t detailed = 0;     ///< Nets with detailed wires, after the step.
  std::size_t detailed_lost = 0;  ///< Nets whose detailed wires the step replaced (a warning says so).
  RuntimeReport runtime;        ///< Per net routed (incremental: per net rerouted).
};

/// Global routing on the current placement. Works on any placed design
/// (e.g. one just loaded from DEF): it does not need a placement step first.
RouteStepResult global_route_design(const Design& design, FlowEngines& eng, RouteMode mode = RouteMode::Auto,
                                    RunControl* ctl = nullptr);

/// One step of a full route (GlobalRouter::run_stage()). Until the routes have
/// layers, the next global_route_design() is a full route.
RouteStepResult global_route_stage_design(const Design& design, FlowEngines& eng, RouteStage stage,
                                          RunControl* ctl = nullptr);

/// Reroutes every net with a pin in or a route through `area` (DBU); routes
/// outside it are untouched. Routes the whole design first if needed.
RouteStepResult reroute_region_design(const Design& design, FlowEngines& eng, const Rect& area,
                                      RunControl* ctl = nullptr);

/// Wires that a file had (io::LoadInfo::wires) become the routes; null: nothing
/// happens. See GlobalRouter::set_wires(). Returns what to tell the user.
struct WiresReadResult {
  GlobalRouter::WiresTaken nets;
  std::string text;
};
WiresReadResult use_wires_design(const Design& design, FlowEngines& eng, std::shared_ptr<StoredWires> wires);

/// io::write_design() with the wires of the nets, as the io options say; what
/// is not written is in the log.
void write_design_and_wires(const Design& design, const FlowEngines& eng, const std::string& path, std::string_view format = {}, const io::Options& opts = {});

class UndoStep;

/// Status of wires (hermes/route/wire_status.hpp): sets it, or asks.
struct WireStatusRequest {
  std::optional<WireStatus> set;  ///< None: only the report.
  std::vector<Id> nets;           ///< All wires of these nets. Else, the first that is there of:
  std::vector<GlobalRouter::WirePick> wires;  ///< single wires,
  std::optional<Rect> area;       ///< the wires that touch it and the vias inside,
  bool all = false;               ///< all.
};
struct WireStatusResult {
  GlobalRouter::StatusChange change;
  GlobalRouter::StatusCount count;  ///< Of the wires asked for, afterwards.
  std::size_t no_wires = 0;       ///< Nets asked for without any.
  GlobalRouter::KeptNets kept;    ///< Of the whole design, afterwards.
  std::string text;
};
/// `undo` (hermes/flow/delete.hpp): how to take it back with undo_edit().
WireStatusResult wire_status_design(Design& design, FlowEngines& eng, const WireStatusRequest& req, UndoStep* undo = nullptr);

// --- Timing / QoR --------------------------------------------------------------

struct TimingStepResult {
  bool ran = false;                ///< false: timing is off (engine "none").
  std::string engine;              ///< Name of the engine.
  std::string model;               ///< What it says about its model.
  double wns_ps = 0.0;
  double tns_ps = 0.0;
  double clock_period_ps = 0.0;    ///< sta.user.clock_period_ps (only the engine "wire" uses it).
  TimingSummary setup;
  std::optional<TimingSummary> hold;
  /// The worst paths, worst first (TimingOptions::report_paths).
  struct PathPoint {
    std::string pin, master;       ///< "cell/pin" or the port.
    bool rise = false;
    double arrival = 0.0, slew = 0.0;
  };
  struct Path {
    double slack = 0.0, required = 0.0;
    std::vector<PathPoint> points;
  };
  std::vector<Path> paths;
  double seconds = 0.0;
  RuntimeReport runtime;
};

/// Static timing on the current placement, or on the routes if they fit it.
/// Does nothing if timing is off.
TimingStepResult time_design(const Design& design, FlowEngines& eng);

/// Layer adherence of all nets with a range of layers, on routes that are up
/// to date (it routes first if there are none), with timing if it is on.
struct LayerAdherenceStepResult {
  LayerAdherenceReport report;
  std::string text;
  double seconds = 0.0;
};
struct LayerAdherenceStepOptions {
  std::size_t count = 20;   ///< Nets in the text.
  std::string net;          ///< Only this net, with all its sinks.
  std::vector<Id> nets;     ///< The same for several nets.
  double climb = -1.0;      ///< See FlowEngines::adherence().
};
LayerAdherenceStepResult layer_adherence_design(const Design& design, FlowEngines& eng, const LayerAdherenceStepOptions& opts = {}, RunControl* ctl = nullptr);

/// QoR report. Uses the router's 3-D usage when it has routes, else the
/// estimate on the router's GCell grid (the report says which).
/// Timing optimization (hermes/opt/optimizer.hpp) with the engines of the
/// flow: its place, route and timing steps are the incremental ones here.
/// Routes the design first if a step needs a congestion map and there are no
/// routes. Turns on change tracking.
OptResult optimize_design(Design& design, FlowEngines& eng, const OptOptions& opts, const IncrementalPlaceOptions& place, RunControl* ctl = nullptr);

/// A table with a line per step.
std::string optimization_text(const OptResult& r);

QorReport qor_design(const Design& design, const FlowEngines& eng, QorOptions opts = {});

}  // namespace hermes
