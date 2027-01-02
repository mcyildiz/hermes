#include "hermes/flow/flow.hpp"

#include <utility>

#include <chrono>
#include <format>

#include "hermes/config/declare.hpp"
#include "hermes/core/json.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/place/placement_options.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

namespace {
HERMES_LOG_CHANNEL(log_flow, "flow");

double seconds_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

FlowReport run_flow(Design& design, const FlowOptions& opts, RunControl* ctl) {
  FlowEngines eng(opts.router);
  return run_flow(design, eng, opts, ctl);
}

FlowReport run_flow(Design& design, FlowEngines& eng, const FlowOptions& opts, RunControl* ctl) {
  FlowReport rep;
  HLOG_INFO(log_flow, "design {}: {} cells ({} macros), {} nets", design.name(),
            design.cells().size(), count_macros(design), design.nets().size());
  auto t0 = std::chrono::steady_clock::now();
  eng.router.set_options(opts.router);
  eng.timing = opts.timing;

  // Placement with the router in the loop for congestion feedback.
  if (ctl) ctl->begin_stage("placement", 0.0, opts.run_optimization ? 0.80 : opts.run_routing ? 0.85 : 0.98);
  rep.placement = place_design(design, eng, opts.placer, ctl);
  rep.runtime.push_back(placement_runtime(rep.placement));
  if (rep.placement.cancelled || (ctl && ctl->cancelled())) {
    rep.cancelled = true;
    HLOG_INFO(log_flow, "flow cancelled after {:.3f} s", seconds_since(t0));
    return rep;
  }
  HLOG_INFO(log_flow, "placement done in {:.3f} s: HPWL {:.6g}, routing overflow {:.4g}",
            seconds_since(t0), rep.placement.hpwl, rep.placement.overflow);
  rep.stage_seconds.emplace_back("placement", seconds_since(t0));
  if (opts.on_stage_done) opts.on_stage_done("placement", design);

  if (opts.run_optimization) {
    t0 = std::chrono::steady_clock::now();
    if (ctl) ctl->begin_stage("optimization", 0.80, 0.85);
    IncrementalPlaceOptions place;
    place.placer = opts.placer;
    place.margin_rows = opts.placer.incremental_margin_rows;
    place.insert_share = opts.placer.incremental_insert_share;
    rep.optimization = optimize_design(design, eng, opts.optimization, place, ctl);
    rep.stage_seconds.emplace_back("optimization", seconds_since(t0));
    HLOG_INFO(log_flow, "optimization:\n{}", optimization_text(rep.optimization));
    if (ctl && ctl->cancelled()) {
      rep.cancelled = true;
      return rep;
    }
    if (opts.on_stage_done) opts.on_stage_done("optimization", design);
  }

  if (opts.run_routing) {
    t0 = std::chrono::steady_clock::now();
    if (ctl) ctl->begin_stage("global route", 0.85, 0.95);
    const RouteStepResult gr = global_route_design(design, eng, rep.optimization.ran ? RouteMode::Auto : RouteMode::Full, ctl);  // else other wires than timing was optimized for
    rep.global_route = gr.stats;
    rep.runtime.push_back(gr.runtime);
    rep.stage_seconds.emplace_back("global route", seconds_since(t0));
    if (rep.global_route.cancelled || (ctl && ctl->cancelled())) {
      rep.cancelled = true;
      return rep;
    }
    if (opts.run_detailed_route) {
      const auto td = std::chrono::steady_clock::now();
      if (ctl) ctl->begin_stage("detailed route", 0.95, 0.98);
      DetailedRouter droute;
      rep.detailed_route = droute.route(design, rep.global_route);
      // Empty until the detailed router does work: then nothing is reported.
      if (const DetailedRouteResult& dr = rep.detailed_route; !dr.stages.empty()) {
        rep.runtime.push_back(make_runtime_report("detailed route", "net", dr.nets_routed, dr.stages, false,
                                                  /*uses_backend=*/false));
        log_runtime(rep.runtime.back());
      }
      rep.stage_seconds.emplace_back("detailed route", seconds_since(td));
    }
    HLOG_INFO(log_flow, "routing done in {:.3f} s", seconds_since(t0));
    if (opts.on_stage_done) opts.on_stage_done("route", design);
  }

  // Timing, on the routes if there are any.
  if (opts.timing.engine != "none") {
    const auto tt = std::chrono::steady_clock::now();
    if (ctl) ctl->begin_stage("timing", 0.98, 0.99);
    rep.timing = time_design(design, eng);
    rep.final_wns_ps = rep.timing.wns_ps;
    rep.final_tns_ps = rep.timing.tns_ps;
    if (opts.run_routing) rep.stage_seconds.emplace_back("timing", seconds_since(tt));
    HLOG_INFO(log_flow, "timing: WNS {:.2f} ps, TNS {:.2f} ps", rep.final_wns_ps, rep.final_tns_ps);
  }

  if (opts.report_qor) {
    if (ctl) ctl->begin_stage("report", 0.99, 1.0);
    const auto tq = std::chrono::steady_clock::now();
    QorOptions qo = opts.qor;
    qo.target_density = opts.placer.target_density;
    rep.qor = qor_design(design, eng, qo);
    if (opts.run_routing)
      rep.qor.notes.push_back(std::format(
          "Placement 'routing overflow' {:.4g} is the RUDY estimate on the router's GCell grid in tracks; global "
          "route overflow {:.4g} is the router's 2-D edge overflow (tracks) after rip-up and reroute.",
          rep.placement.overflow, rep.global_route.total_overflow));
    rep.has_qor = true;
    rep.stage_seconds.emplace_back("report", seconds_since(tq));
  }
  return rep;
}

std::string flow_options_json(const FlowOptions& o) {
  JsonWriter j;
  j.begin_object();
  const PlacerOptions& p = o.placer;
  j.key("placer").begin_object();
  j.kv("max_iterations", p.max_iterations).kv("target_density", p.target_density).kv("stop_overflow", p.stop_overflow);
  j.kv("bins_x", p.bins_x).kv("bins_y", p.bins_y).kv("initial_density_penalty", p.initial_density_penalty);
  j.kv("seed", p.seed).kv("timing_interval", p.timing_interval).kv("timing_weight", p.timing_weight);
  j.kv("timing_exponent", p.timing_exponent).kv("routability_interval", p.routability_interval);
  j.kv("inflation_threshold", p.inflation_threshold).kv("max_inflation", p.max_inflation);
  j.kv("routability_start_overflow", p.routability_start_overflow).kv("legalize", p.legalize);
  j.kv("detailed_passes", p.detailed_passes).kv("detailed_max_growth", p.detailed_max_growth).kv("detailed_min_gain", p.detailed_min_gain);
  j.kv("fix_dense_spots", p.fix_dense_spots).kv("dense_spot_rounds", p.dense_spot_rounds).kv("dense_spot_usable", p.dense_spot_usable);
  j.kv("detailed_placement", p.detailed_placement).kv("detailed_congestion", p.detailed_congestion).kv("detailed_timing", p.detailed_timing).kv("keep_placed", p.keep_placed);
  j.kv("padding_sites", p.padding_sites).kv("hard_blockages", p.hard_blockages);
  j.kv("pin_density", p.pin_density).kv("pin_density_start_overflow", p.pin_density_start_overflow);
  j.kv("pin_density_interval", p.pin_density_interval).kv("pin_density_rounds", p.pin_density_rounds);
  j.kv("pin_density_window", p.pin_density_window).kv("pin_density_usable", p.pin_density_usable);
  j.kv("screen", p.screen).kv("screen_start_overflow", p.screen_start_overflow).kv("screen_stop_overflow", p.screen_stop_overflow);
  j.kv("screen_interval", p.screen_interval).kv("screen_window", p.screen_window).kv("screen_usable", p.screen_usable).kv("screen_closed", p.screen_closed);
  if (!p.density_regions.empty()) {
    j.key("density_regions").begin_array();
    for (const DensityRegion& r : p.density_regions) {
      j.begin_object();
      j.kv("xlo", r.area.xlo).kv("ylo", r.area.ylo).kv("xhi", r.area.xhi).kv("yhi", r.area.yhi);
      j.kv("max_density", r.max_density);
      j.end_object();
    }
    j.end_array();
  }
  j.end_object();
  j.key("router").begin_object();
  j.kv("grid_x", o.router.grid_x).kv("grid_y", o.router.grid_y).kv("capacity_per_gcell", o.router.capacity_per_gcell);
  j.kv("macro_blockage", o.router.macro_blockage);
  j.kv("bottom_routing_layer", o.router.bottom_routing_layer).kv("top_routing_layer", o.router.top_routing_layer);
  j.kv("macro_blocked_layers", o.router.macro_blocked_layers);
  j.key("pg_reserve").begin_array();
  for (double r : o.router.pg_reserve) j.value(r);
  j.end_array();
  j.kv("pg_mar_factor", o.router.pg_mar_factor).kv("routing_blockages", o.router.routing_blockages);
  j.kv("stacked_via_tracks", o.router.stacked_via_tracks);
  j.kv("direct_pin_connection_gcells", o.router.direct_pin_connection_gcells).kv("direct_pin_connection_length", o.router.direct_pin_connection_length).kv("direct_pin_connection_in_dbu", o.router.direct_pin_connection_in_dbu);
  j.kv("timing", o.router.timing).kv("pin_timing", o.router.pin_timing).kv("timing_balance", o.router.timing_balance).kv("layer_group_priority", o.router.layer_group_priority == LayerGroupPriority::Off ? "off" : o.router.layer_group_priority == LayerGroupPriority::First ? "first" : "together");
  j.kv("max_iterations", o.router.max_iterations).kv("stall_iterations", o.router.stall_iterations);
  j.kv("stall_min_gain", o.router.stall_min_gain).kv("chunk_nets", o.router.chunk_nets).kv("max_chunk_nets", o.router.max_chunk_nets).kv("nets_per_spot", o.router.nets_per_spot);
  j.end_object();
  j.key("timing").begin_object();
  j.kv("engine", o.timing.engine);
  if (o.timing.engine == "wire") {
    j.kv("clock_period_ps", o.timing.clock_period_ps).kv("wire_delay_ps_per_dbu", o.timing.wire_delay_ps_per_dbu);
  } else if (o.timing.engine != "none") {
    j.key("liberty").begin_array();
    for (const std::string& f : o.timing.liberty) j.value(f);
    j.end_array();
    j.kv("sdc", o.timing.sdc).kv("wire_rc", o.timing.wire_rc).kv("extraction_rules", o.timing.extraction_rules).kv("coupling", o.timing.coupling);
    j.kv("wire_res_kohm_per_um", o.timing.wire_res_kohm_per_um).kv("wire_cap_ff_per_um", o.timing.wire_cap_ff_per_um);
    j.kv("routed_wires", o.timing.routed_wires).kv("hold", o.timing.hold);
  }
  j.end_object();
  j.kv("run_optimization", o.run_optimization);
  if (o.run_optimization) {
    j.key("optimization").begin_object();
    j.key("steps").begin_array();
    for (const std::string& s : o.optimization.steps) j.value(s);
    j.end_array();
    j.kv("place", o.optimization.place).kv("route", o.optimization.route).kv("target_slack", o.optimization.target_slack).kv("hold_slack", o.optimization.hold_slack);
    j.kv("keep_slack", o.optimization.keep_slack).kv("max_growth", o.optimization.max_growth).kv("layer_room", o.optimization.layer_room);
    j.end_object();
  }
  j.kv("run_routing", o.run_routing).kv("run_detailed_route", o.run_detailed_route).kv("report_qor", o.report_qor);
  j.key("qor").begin_object().kv("bin_rows", o.qor.bin_rows).kv("min_free_fraction", o.qor.min_free_fraction).end_object();
  j.end_object();
  return j.take();
}

JobHandle start_flow_job(Design& design, const FlowOptions& opts, FlowReport* report,
                         JobOptions job) {
  return start_job(
      "flow",
      [&design, opts, report](RunControl& ctl) {
        FlowReport r = run_flow(design, opts, &ctl);
        if (report) *report = r;
      },
      std::move(job));
}

// --- Options -------------------------------------------------------------------

QorOptions qor_options(const Config& cfg) {
  QorOptions o = cfg.of<QorOptions>();
  o.target_density = cfg.of<PlacementOptions>().target_density;
  return o;
}

LegalizeStepOptions legalize_options(const Config& cfg) {
  const auto& pl = cfg.of<PlacementOptions>();
  LegalizeStepOptions o;
  o.macros = pl.legalize_macros;
  o.cells = pl.legalize_cells;
  o.padding_sites = pl.padding_sites;
  o.hard_blockages = pl.hard_blockages;
  o.detailed_placement = pl.detailed_placement;
  o.detailed = pl.detailed();
  o.detailed_timing = pl.detailed_timing;
  o.timing_price = pl.timing_price();
  if (pl.detailed_congestion)
    o.detailed.congestion = [router = cfg.of<GlobalRouterOptions>(), rows = pl.detailed_congestion_rows](const Design& d) { return GlobalRouter(router).pattern_demand(d, rows); };
  return o;
}

IncrementalPlaceOptions incremental_place_options(const Config& cfg, double dbu_per_micron) {
  IncrementalPlaceOptions o;
  o.placer = cfg.of<PlacementOptions>().placer(dbu_per_micron);
  o.margin_rows = o.placer.incremental_margin_rows;
  o.insert_share = o.placer.incremental_insert_share;
  return o;
}

DenseSpotFixOptions dense_spot_options(const Config& cfg, double dbu_per_micron) {
  DenseSpotFixOptions o;
  o.placer = cfg.of<PlacementOptions>().placer(dbu_per_micron);
  o.rounds = o.placer.dense_spot_rounds;
  o.usable = o.placer.dense_spot_usable;
  o.max_size = o.placer.pin_density_window + o.placer.pin_density_window / 4;
  return o;
}

FlowOptions flow_options(const Config& cfg, double dbu_per_micron) {
  FlowOptions f;
  f.placer = cfg.of<PlacementOptions>().placer(dbu_per_micron);
  f.router = cfg.of<GlobalRouterOptions>();
  f.timing = cfg.of<TimingOptions>();
  const auto& steps = cfg.of<FlowSteps>();
  f.run_routing = steps.global_route;
  f.run_detailed_route = steps.detailed_route;
  f.report_qor = steps.qor;
  f.run_optimization = steps.optimize;
  f.optimization = cfg.of<OptOptions>();
  f.qor = qor_options(cfg);
  return f;
}

namespace {
const OptionArea<FlowSteps> kFlowOptions("flow", "The 'flow' command", 50, [](auto& o) {
  o.user("optimize", &FlowSteps::optimize, "Timing optimization after placement (area opt); needs sta.user.engine = graph").shorts({"opt"});
  o.user("global_route", &FlowSteps::global_route, "Route after placement").shorts({"route"});
  o.user("detailed_route", &FlowSteps::detailed_route, "Detailed route after global route").shorts({"dr"});
  o.user("qor", &FlowSteps::qor, "QoR report at the end").shorts({"qor"});
});
}  // namespace

}  // namespace hermes
