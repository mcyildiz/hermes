#include "hermes/flow/steps.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <utility>

#include "hermes/db/geometry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

namespace {
HERMES_LOG_CHANNEL(log_step, "flow.step");

double seconds_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

RuntimeReport route_runtime(const char* step, std::size_t nets, std::vector<par::StageTime> stages, bool cancelled) {
  return make_runtime_report(step, "net", nets, std::move(stages), cancelled, /*uses_backend=*/false);
}
}  // namespace

void FlowEngines::clear_routes() {
  router = GlobalRouter(router.options());
  routed_version = 0;
}

PlacementResult place_design(Design& design, FlowEngines& eng, const PlacerOptions& opts, RunControl* ctl) {
  eng.clear_routes();  // Placement moves (nearly) everything: the old routes say nothing.
  WireDelaySta sta(eng.clock_period_ps, eng.wire_delay_ps_per_dbu);
  MixedSizePlacer placer(opts);
  PlacementResult r = placer.run(design, &sta, &eng.router, ctl);
  design.flush();
  log_runtime(placement_runtime(r));
  return r;
}

RuntimeReport placement_runtime(const PlacementResult& r) {
  return make_runtime_report("placement", "instance", r.instances, r.stages, r.cancelled, /*uses_backend=*/true);
}

PlacementResult global_place_design(Design& design, FlowEngines& eng, PlacerOptions opts, RunControl* ctl) {
  opts.legalize = false;
  opts.detailed_placement = false;
  return place_design(design, eng, opts, ctl);
}

namespace {
region::Scope step_scope(const Design& design, const Rect& area, int padding_sites) {
  region::ScopeOptions so;
  so.reach = legalizer_reach(design, padding_sites);
  return region::make_scope(design, area, so);
}
}  // namespace

RegionPlaceStepResult place_region_design(Design& design, FlowEngines& eng, const PlacerOptions& opts, const Rect& area,
                                          RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  par::StageClock clock("region cells");
  const region::Scope scope = step_scope(design, area, opts.padding_sites);
  RegionPlaceOptions ro;
  ro.placer = opts;
  if (!scope.cells.empty() && opts.timing_interval > 0) {
    clock.stage("timing");
    WireDelaySta sta(eng.clock_period_ps, eng.wire_delay_ps_per_dbu);
    sta.update(design);
    for (Id n : scope.nets)
      ro.net_weight.push_back(design.net(n).weight *
                              (1.0 + opts.timing_weight * std::pow(sta.net_criticality(n), opts.timing_exponent)));
  }
  if (!scope.cells.empty() && opts.routability_interval > 0) {
    clock.stage("congestion");
    CongestionMap map = eng.router.make_map(design);
    eng.router.estimate_congestion(design, map);
    for (Id c : scope.cells) {
      const auto [ix, iy] = map.bin_of(design.cell(c).center());
      const double u = map.utilization(ix, iy);
      ro.inflation.push_back(u > opts.inflation_threshold ? std::min(opts.max_inflation, std::sqrt(std::max(1.0, u))) : 1.0);
    }
  }
  std::vector<par::StageTime> stages = clock.finish();
  RegionPlaceStepResult r;
  r.place = place_region(design, scope, ro, ctl);
  stages.insert(stages.end(), r.place.stages.begin(), r.place.stages.end());
  r.seconds = seconds_since(t0);
  r.runtime = make_runtime_report("region placement", "instance", r.place.cells, std::move(stages), r.place.cancelled,
                                  /*uses_backend=*/true);
  log_runtime(r.runtime);
  return r;
}

LegalizeStepResult legalize_design(Design& design, const LegalizeStepOptions& opts) {
  const auto t0 = std::chrono::steady_clock::now();
  par::StageClock clock("setup");
  LegalizeStepResult r;
  design.own_cells();
  const bool region = opts.fence.width() > 0 && opts.fence.height() > 0;
  region::Scope scope;
  if (region) scope = step_scope(design, opts.fence, opts.padding_sites);
  const auto wires = [&] { return region ? region::hpwl(design, scope) : total_hpwl(design); };
  r.hpwl_before = wires();
  if (opts.macros && !region) {
    clock.stage("macro legalization");
    // Same as the placer: clamp into the die, remove overlap, then fix.
    const Rect& die = design.die();
    for (Id ci = 0; ci < static_cast<Id>(design.num_cells()); ++ci) {
      const Cell& c = design.cell(ci);
      if (!c.is_macro || !c.movable()) continue;
      const Point p{std::clamp(c.loc.x, die.xlo, std::max(die.xlo, die.xhi - c.width)),
                    std::clamp(c.loc.y, die.ylo, std::max(die.ylo, die.yhi - c.height))};
      if (p != c.loc) design.move_cell(ci, p);
    }
    MacroLegalizerOptions mo;
    mo.hard_blockages = opts.hard_blockages;
    r.macros = legalize_macros(design, mo);
    for (Id ci = 0; ci < static_cast<Id>(design.num_cells()); ++ci) {
      const Cell& c = design.cell(ci);
      if (c.is_macro && !c.removed) design.set_fixed(ci, true);
    }
    design.flush();
  }
  // An empty cell list would mean every cell.
  if (opts.cells && !(region && scope.cells.empty())) {
    clock.stage("cell legalization");
    CellLegalizerOptions co;
    if (region) {
      co.cells = scope.cells;
      co.obstacles = scope.obstacles;
      co.fence = scope.area;
    }
    co.padding_sites = opts.padding_sites;
    co.hard_blockages = opts.hard_blockages;
    r.cells = legalize_cells(design, co);
    design.flush();
  }
  if (opts.detailed_placement && !(region && scope.cells.empty())) {
    clock.stage("detailed placement");
    DetailedPlacementOptions dp = opts.detailed;
    if (region) {
      dp.cells = scope.cells;
      dp.obstacles = scope.obstacles;
      dp.fence = scope.area;
      dp.congestion = nullptr;  // Too small for a look at the whole design to pay.
    }
    r.detailed = detailed_placement(design, dp);
    design.flush();
  }
  clock.stage("legality check");
  r.hpwl_after = wires();
  const Dbu rh = legalizer_row_height(design);
  r.legal = region ? check_legal(design, rh, scope.cells, scope.obstacles, scope.area, &r.violation, opts.hard_blockages)
                   : check_legal(design, rh, &r.violation, opts.hard_blockages);
  r.seconds = seconds_since(t0);
  r.runtime = make_runtime_report("legalization", "instance", static_cast<std::size_t>(r.cells.legalized + r.macros.moved),
                                  clock.finish(), false, /*uses_backend=*/false);
  log_runtime(r.runtime);
  return r;
}

IncrementalPlaceStepResult incremental_place_design(Design& design, FlowEngines& eng, std::span<const Id> cells,
                                                    const IncrementalPlaceOptions& opts, RunControl* ctl) {
  par::StageClock clock("listed cells");
  IncrementalPlaceStepResult r;
  IncrementalPlaceResult listed;
  if (!cells.empty()) listed = eng.incremental.place(design, cells, opts, ctl);
  clock.stage("cells that are not legal");
  r.place = eng.incremental.update(design, opts, ctl);
  r.place.changed += listed.changed;
  r.place.windows += listed.windows;
  r.place.legalized_windows += listed.legalized_windows;
  r.place.global_windows += listed.global_windows;
  r.place.candidates += listed.candidates;
  r.place.moved += listed.moved;
  r.place.hpwl_before += listed.hpwl_before;
  r.place.hpwl_after += listed.hpwl_after;
  r.seconds = r.place.seconds += listed.seconds;
  r.runtime = make_runtime_report("incremental placement", "instance", r.place.changed, clock.finish(), r.place.cancelled, /*uses_backend=*/false);
  log_runtime(r.runtime);
  return r;
}

DenseSpotStepResult fix_dense_spots_design(Design& design, FlowEngines& eng, const DenseSpotFixOptions& opts, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  par::StageClock clock("dense spots");
  DenseSpotStepResult r;
  design.flush();
  r.hpwl_before = total_hpwl(design);
  r.fix = fix_dense_spots(design, eng.router, opts, nullptr, ctl);
  r.hpwl_after = total_hpwl(design);
  r.seconds = seconds_since(t0);
  r.runtime = make_runtime_report("dense spots", "instance", r.fix.moved, clock.finish(), false, /*uses_backend=*/false);
  log_runtime(r.runtime);
  return r;
}

RouteStepResult global_route_design(const Design& design, FlowEngines& eng, RouteMode mode, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  RouteStepResult r;
  const bool have = eng.router.complete();
  if (mode == RouteMode::Full || !have) {
    r.stats = eng.router.route(design, ctl);
    r.runtime = route_runtime("global route", r.stats.nets_routed, r.stats.stages, r.stats.cancelled);
  } else {
    r.incremental = true;
    par::StageClock clock("incremental reroute");
    r.reroute = eng.router.update(design, ctl);
    r.stats = eng.router.stats();
    r.stats.nets_routed = r.reroute.nets_rerouted;
    r.stats.cancelled = r.reroute.cancelled;
    r.runtime = route_runtime("incremental global route", r.stats.nets_routed, clock.finish(), r.stats.cancelled);
  }
  if (!r.stats.cancelled) eng.routed_version = design.version();
  r.seconds = seconds_since(t0);
  log_runtime(r.runtime);
  return r;
}

RouteStepResult global_route_stage_design(const Design& design, FlowEngines& eng, RouteStage stage, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  RouteStepResult r;
  r.stage = stage;
  r.stats = eng.router.run_stage(design, stage, ctl);
  r.runtime = route_runtime((std::string("global route ") + route_stage_name(stage)).c_str(), r.stats.nets_routed,
                            r.stats.stages, r.stats.cancelled);
  if (stage != RouteStage::Steiner && !r.stats.cancelled) eng.routed_version = design.version();
  r.seconds = seconds_since(t0);
  log_runtime(r.runtime);
  return r;
}

RouteStepResult reroute_region_design(const Design& design, FlowEngines& eng, const Rect& area, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  RouteStepResult r;
  if (!eng.router.complete()) {
    HLOG_INFO(log_step, "no routes yet: routing the whole design first");
    eng.router.route(design, ctl);
    if (ctl && ctl->cancelled()) {
      r.stats = eng.router.stats();
      r.stats.cancelled = true;
      return r;
    }
  }
  r.incremental = true;
  par::StageClock clock("region reroute");
  r.reroute = eng.router.reroute_region(design, area, true, ctl, true);
  r.stats = eng.router.stats();
  r.stats.nets_routed = r.reroute.nets_rerouted;
  r.stats.cancelled = r.reroute.cancelled;
  r.seconds = seconds_since(t0);
  r.runtime = route_runtime("region global route", r.stats.nets_routed, clock.finish(), r.stats.cancelled);
  log_runtime(r.runtime);
  return r;
}

TimingStepResult time_design(const Design& design, const FlowEngines& eng) {
  const auto t0 = std::chrono::steady_clock::now();
  WireDelaySta sta(eng.clock_period_ps, eng.wire_delay_ps_per_dbu);
  sta.update(design);
  TimingStepResult r;
  r.wns_ps = sta.wns();
  r.tns_ps = sta.tns();
  r.clock_period_ps = eng.clock_period_ps;
  r.seconds = seconds_since(t0);
  return r;
}

QorReport qor_design(const Design& design, const FlowEngines& eng, QorOptions opts) {
  if (eng.router.routed()) {
    const auto tu = std::chrono::steady_clock::now();
    const RouteUsage3D usage = eng.router.route_usage(design);
    const double us = seconds_since(tu);
    QorReport q = compute_qor(design, opts, &usage);
    q.seconds.insert(q.seconds.begin(), {"route usage", us});
    q.total_seconds += us;
    if (eng.routed_version != design.version())
      q.notes.push_back(
          "The design changed after the last global route; congestion is from the routes as they were then "
          "(run global_route to update them incrementally).");
    return q;
  }
  const BinGrid g = eng.router.gcell_grid(design);
  opts.pg_reserve = eng.router.options().pg_reserve;
  opts.pg_mar_factor = eng.router.options().pg_mar_factor;
  opts.routing_blockages = eng.router.options().routing_blockages;
  opts.stacked_via_tracks = eng.router.options().stacked_via_tracks;
  return compute_qor(design, opts, nullptr, g.nx(), g.ny());
}

}  // namespace hermes
