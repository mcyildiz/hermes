#include "hermes/flow/steps.hpp"

#include "hermes/flow/delete.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <utility>

#include "hermes/db/geometry.hpp"
#include "hermes/io/registry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/timing/timing_model.hpp"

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

/// The routes of the global router as the timing engine reads them.
class FlowEngines::RouteWires final : public WireSource {
 public:
  explicit RouteWires(const GlobalRouter& r) : router_(r) {}
  bool net_wires(const Design& design, Id net, std::vector<WireSegment>& wires, std::vector<ViaShape>& vias) const override {
    if (!draft && !router_.route_is_current(design, net)) return false;
    router_.net_shapes(design, net, wires, &vias);
    return !wires.empty() || !vias.empty();
  }
  std::string_view layer_name(int layer) const override {
    if (draft) return {};  // no layers yet: the engine takes the average
    const RouteGraph* g = router_.graph();
    return g && layer >= 0 && static_cast<std::size_t>(layer) < g->stack().layers.size() ? std::string_view(g->stack().layers[static_cast<std::size_t>(layer)].name)
                                                                                         : std::string_view();
  }

  std::shared_ptr<const TrackFill> track_fill() const override { return draft ? nullptr : router_.track_fill(); }

  bool draft = false;  ///< During a route: the routes as they are.

 private:
  const GlobalRouter& router_;
};

StaEngine* FlowEngines::draft_sta(const Design& design) {
  StaEngine* const sta = this->sta(design);
  if (!sta) return nullptr;
  wires_->draft = true;
  sta->set_wires(wires_.get());
  sta->update(design);
  wires_->draft = false;
  wires_serial_ = ~std::uint64_t{0};  // not for anyone else
  return sta;
}

namespace {
/// The timing of a net for the router. Delays grow with the wire by the
/// resistance of the driver times the capacitance of the wire, and on the way
/// to a sink by the resistance of the wire times what is behind it.
bool net_timing(const Design& d, const StaEngine& sta, const TimingModel& m, Id net, NetTiming& out) {
  out.driver = m.driver(net);
  out.sinks.clear();
  if (out.driver == kInvalidId) return false;
  const Net& x = d.nets()[static_cast<std::size_t>(net)];
  const TimingModel::WireClass w = m.wire_class(x.min_layer, x.max_layer);
  const Id cell = d.pin(out.driver).cell;
  const auto masters = d.cell_master_ids();
  const double r = cell == kInvalidId || static_cast<std::size_t>(cell) >= masters.size() ? 0.0 : static_cast<double>(m.drive_resistance(masters[static_cast<std::size_t>(cell)]));
  out.load_ps = r * w.cap;
  out.load_off = out.path_off = 1.0;
  if (x.has_layers()) {
    const TimingModel::WireClass any = m.wire_class();
    if (w.cap > 0.0) out.load_off = any.cap / w.cap;
    if (w.res > 0.0) out.path_off = any.res / w.res;
  }
  const Point from = pin_location(d, out.driver);
  const double um = 1.0 / std::max(1.0, d.dbu_per_micron());
  for (Id p : d.net_pins(net)) {
    if (p == out.driver) continue;
    const double slack = sta.pin_slack(p);
    if (!(slack < std::numeric_limits<double>::infinity())) continue;
    const Point to = pin_location(d, p);
    const auto c = m.pin_cap(p);
    const double len = static_cast<double>(std::abs(to.x - from.x) + std::abs(to.y - from.y)) * um;
    out.sinks.push_back({p, slack, w.res * (std::max(c[0], c[1]) + w.cap * len)});
  }
  return !out.sinks.empty();
}

/// While it lives, the router can ask the timing engine (if one is on) for
/// the slack of nets. It does where layer groups and other nets compete for
/// tracks; nothing is computed before.
class RouterTiming {
 public:
  RouterTiming(const Design& design, FlowEngines& eng) : router_(eng.router) {
    if (eng.timing.engine == "none" || (eng.router.options().layer_group_priority != LayerGroupPriority::Together && !eng.router.options().timing && !eng.router.options().pin_timing)) return;
    router_.set_timing([&design, &eng]() -> std::function<double(Id)> {
      StaEngine* const sta = eng.sta(design);
      if (!sta) return nullptr;
      sta->update(design);
      return [sta](Id net) { return sta->net_slack(net); };
    });
    if (!eng.router.options().pin_timing) return;
    router_.set_pin_timing([&design, &eng](bool draft) -> NetTimings {
      StaEngine* const sta = draft ? eng.draft_sta(design) : eng.sta(design);
      if (!sta) return nullptr;
      if (!draft) sta->update(design);
      const TimingModel* const model = sta->model();
      if (!model) return nullptr;
      return [&design, sta, model](Id net, NetTiming& out) { return net_timing(design, *sta, *model, net, out); };
    });
  }
  ~RouterTiming() {
    router_.set_timing(nullptr);
    router_.set_pin_timing(nullptr);
  }
  RouterTiming(const RouterTiming&) = delete;
  RouterTiming& operator=(const RouterTiming&) = delete;

 private:
  GlobalRouter& router_;
};
}  // namespace

FlowEngines::FlowEngines(GlobalRouterOptions router_opts) : router(router_opts), wires_(std::make_unique<RouteWires>(router)) {}
FlowEngines::~FlowEngines() = default;

void FlowEngines::clear_routes() {
  if (const std::size_t n = router.detailed_nets(); n > 0)
    HLOG_WARN_ID(log_step, "FLOW-0001", "the detailed wires of {} nets are dropped, for the placement changes (fixed ones stay)", n);
  router.clear_routes();
  routed_version = 0;
  routes_changed();
}

StaEngine* FlowEngines::sta(const Design& design) {
  if (!sta_ || !(made_with_ == timing)) {
    sta_.reset();
    sta_ = make_sta_engine(timing);
    made_with_ = timing;
    wires_serial_ = 0;
    if (sta_ && followed_ == &design) sta_->attach(*followed_);
  }
  if (!sta_) return nullptr;
  // 0: estimated wires. Else the same for nets whose pins or layers changed since they were routed.
  const std::uint64_t want = timing.routed_wires && router.complete() ? route_serial_ + 1 : 0;
  if (want != wires_serial_) {
    sta_->set_wires(want ? wires_.get() : nullptr);
    wires_serial_ = want;
  }
  return sta_.get();
}

std::shared_ptr<const LayerAdherence> FlowEngines::adherence(const Design& design, double climb) {
  if (climb < 0) {
    const BinGrid g = router.gcell_grid(design);
    climb = 2.0 * static_cast<double>(std::max(g.bin_width(), g.bin_height())) / std::max(1.0, design.dbu_per_micron());
  }
  return std::make_shared<LayerAdherence>(design, *wires_, sta(design), climb);
}

LayerAdherenceStepResult layer_adherence_design(const Design& design, FlowEngines& eng, const LayerAdherenceStepOptions& opts, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  LayerAdherenceStepResult r;
  if (!eng.router.complete()) {
    HLOG_INFO(log_step, "no routes yet: routing the design first");
    global_route_design(design, eng, RouteMode::Full, ctl);
  }
  if (StaEngine* const sta = eng.sta(design)) sta->update(design);
  const auto meter = eng.adherence(design, opts.climb);
  std::vector<Id> nets = opts.nets;
  if (!opts.net.empty()) {
    nets.push_back(design.find_net(opts.net));
    if (nets.back() == kInvalidId) throw std::invalid_argument("no net '" + opts.net + "'");
  }
  if (nets.empty()) {
    r.report = layer_adherence(design, *meter);
    r.text = layer_adherence_text(design, r.report, opts.count);
  } else {
    r.report.climb = meter->climb();
    for (const Id net : nets) {
      NetAdherence a;
      if (meter->measure(net, a)) r.report.nets.push_back(a);
      if (!r.text.empty()) r.text += "\n";
      if (nets.size() > 1 && a.net == kInvalidId) r.text += std::format("net {}: ", design.net_name(net));
      r.text += layer_adherence_text(design, a);
    }
  }
  r.seconds = seconds_since(t0);
  return r;
}

PlacementResult place_design(Design& design, FlowEngines& eng, const PlacerOptions& opts, RunControl* ctl) {
  eng.clear_routes();  // Placement moves (nearly) everything: the old routes say nothing.
  StaEngine* sta = eng.sta(design);
  MixedSizePlacer placer(opts);
  PlacementResult r = placer.run(design, sta, &eng.router, ctl);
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
  if (StaEngine* sta = !scope.cells.empty() && opts.timing_interval > 0 ? eng.sta(design) : nullptr) {
    clock.stage("timing");
    sta->update(design);
    for (Id n : scope.nets)
      ro.net_weight.push_back(design.net(n).weight *
                              (1.0 + opts.timing_weight * std::pow(sta->net_criticality(n), opts.timing_exponent)));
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

LegalizeStepResult legalize_design(Design& design, FlowEngines& eng, LegalizeStepOptions opts) {
  const bool region = opts.fence.width() > 0 && opts.fence.height() > 0;
  if (opts.detailed_placement && opts.detailed_timing && !region && eng.timing.engine != "none")
    opts.detailed.timing = [&eng, price = opts.timing_price](Design& d) {
      d.flush();  // The routes are out of date once cells moved.
      return net_timing_price(d, *eng.sta(d), price);
    };
  if (opts.congestion && !opts.detailed.congestion)
    opts.detailed.congestion = [&eng, look = opts.congestion](const Design& d) { return look(d, &eng.router); };
  return legalize_design(design, opts);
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
    if (opts.congestion && !dp.congestion) dp.congestion = [&](const Design& d) { return opts.congestion(d, nullptr); };
    if (region) {
      dp.cells = scope.cells;
      dp.obstacles = scope.obstacles;
      dp.fence = scope.area;
      dp.timing = nullptr;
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

namespace {
/// For the result of a routing step: the nets it left alone.
GlobalRouter::KeptNets report_kept(const Design& design, const GlobalRouter& router) {
  const GlobalRouter::KeptNets k = router.kept_nets(design);
  if (k.open > 0)
    HLOG_WARN(log_step, "{} of {} nets with fixed wires are not connected ({} pins without a wire): their pins moved or changed, or their other wires are gone", k.open, k.nets, k.open_pins);
  return k;
}

/// Says how many nets lose detailed wires in a routing step.
class DetailedNets {
 public:
  explicit DetailedNets(const GlobalRouter& router) : router_(router), before_(router.detailed_nets()) {}
  void report(RouteStepResult& r) const {
    r.detailed = before_ > 0 ? router_.detailed_nets() : 0;
    r.detailed_lost = lost(r.detailed);
  }
  void report() const { lost(before_ > 0 ? router_.detailed_nets() : 0); }

 private:
  std::size_t lost(std::size_t now) const {
    const std::size_t n = before_ - std::min(before_, now);
    if (n > 0)
      HLOG_WARN_ID(log_step, "FLOW-0002", "the detailed wires of {} of {} nets were replaced by global routes: {}", n, before_,
                   router_.options().keep_detailed ? "they did not connect all pins, or pins moved" : "gr.user.keep_detailed is off");
    return n;
  }
  const GlobalRouter& router_;
  std::size_t before_;
};
}  // namespace

WiresReadResult use_wires_design(const Design& design, FlowEngines& eng, std::shared_ptr<StoredWires> wires) {
  WiresReadResult r;
  if (!wires || wires->empty()) return r;
  const StoredWires::Totals t = wires->totals();
  r.nets = eng.router.set_wires(design, std::move(wires));
  eng.routed_version = 0;
  eng.routes_changed();
  const auto at = [](const std::vector<std::size_t>& v, WireStatus s) { return v[static_cast<std::size_t>(s)]; };
  r.text = std::format("wires of {} nets", r.nets.nets);
  const char* sep = ": ";
  for (const WireStatusInfo& i : wire_statuses())
    if (at(t.nets, i.status) > 0) r.text += std::format("{}{} wires and {} vias {}", std::exchange(sep, ", "), at(t.wires, i.status), at(t.vias, i.status), i.name);
  if (r.nets.open > 0) r.text += std::format("; those of {} nets do not connect all pins", r.nets.open);
  HLOG_INFO(log_step, "{}", r.text);
  return r;
}

void write_design_and_wires(const Design& design, const FlowEngines& eng, const std::string& path, std::string_view format, const io::Options& opts) {
  const io::Registry& reg = io::Registry::global();
  const io::Writer* const w = format.empty() ? reg.writer_for(path) : reg.writer(format);
  std::shared_ptr<const StoredWires> wires;
  if (w && w->takes_wires() && opts.get_bool(std::string(w->name()) + ".wires", true)) {
    const bool global = opts.get_bool(std::string(w->name()) + ".global_wires", false);
    wires = eng.router.wires(design, global);
    if (!global && eng.router.has_global_wires())
      HLOG_INFO(log_step, "{}: wires of the global router are left out, detailed and fixed ones are written (io.user.{}.global_wires=true writes all)", path, w->name());
  } else if (w && !w->takes_wires() && (eng.router.detailed_nets() > 0 || eng.router.kept_nets(design).nets > 0)) {
    HLOG_WARN_ID(log_step, "FLOW-0003", "{}: this format has no wires; .def and .hdb keep the detailed and fixed ones", path);
  }
  io::write_design(design, path, format, opts, reg, wires.get());
}

RouteStepResult global_route_design(const Design& design, FlowEngines& eng, RouteMode mode, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  RouteStepResult r;
  const RouterTiming timing(design, eng);
  const DetailedNets detailed(eng.router);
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
  eng.routes_changed();
  if (!r.stats.cancelled) eng.routed_version = design.version();
  r.seconds = seconds_since(t0);
  log_runtime(r.runtime);
  r.kept = report_kept(design, eng.router);
  detailed.report(r);
  return r;
}

RouteStepResult global_route_stage_design(const Design& design, FlowEngines& eng, RouteStage stage, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  RouteStepResult r;
  const RouterTiming timing(design, eng);
  const DetailedNets detailed(eng.router);
  r.stage = stage;
  r.stats = eng.router.run_stage(design, stage, ctl);
  eng.routes_changed();
  r.runtime = route_runtime((std::string("global route ") + route_stage_name(stage)).c_str(), r.stats.nets_routed,
                            r.stats.stages, r.stats.cancelled);
  if (stage != RouteStage::Steiner && !r.stats.cancelled) eng.routed_version = design.version();
  r.seconds = seconds_since(t0);
  log_runtime(r.runtime);
  r.kept = report_kept(design, eng.router);
  detailed.report(r);
  return r;
}

RouteStepResult reroute_region_design(const Design& design, FlowEngines& eng, const Rect& area, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  RouteStepResult r;
  const DetailedNets detailed(eng.router);
  if (!eng.router.complete()) {
    HLOG_INFO(log_step, "no routes yet: routing the whole design first");
    eng.router.route(design, ctl);
    eng.routes_changed();
    if (ctl && ctl->cancelled()) {
      r.stats = eng.router.stats();
      r.stats.cancelled = true;
      return r;
    }
  }
  r.incremental = true;
  const RouterTiming timing(design, eng);
  par::StageClock clock("region reroute");
  r.reroute = eng.router.reroute_region(design, area, true, ctl, true);
  eng.routes_changed();
  r.stats = eng.router.stats();
  r.stats.nets_routed = r.reroute.nets_rerouted;
  r.stats.cancelled = r.reroute.cancelled;
  r.seconds = seconds_since(t0);
  r.runtime = route_runtime("region global route", r.stats.nets_routed, clock.finish(), r.stats.cancelled);
  log_runtime(r.runtime);
  r.kept = report_kept(design, eng.router);
  detailed.report(r);
  return r;
}

WireStatusResult wire_status_design(Design& design, FlowEngines& eng, const WireStatusRequest& req, UndoStep* undo) {
  WireStatusResult r;
  GlobalRouter& router = eng.router;
  std::vector<Id> nets = req.nets;
  std::vector<GlobalRouter::WirePick> wires;
  if (nets.empty() && !req.wires.empty()) {
    wires = req.wires;
  } else if (nets.empty() && req.area) {
    wires = router.wires_in(design, *req.area);
  } else if (nets.empty() && req.all) {
    for (std::size_t n = 0; n < design.num_nets(); ++n)
      if (router.has_wires(static_cast<Id>(n))) nets.push_back(static_cast<Id>(n));
  }
  std::sort(nets.begin(), nets.end());
  nets.erase(std::unique(nets.begin(), nets.end()), nets.end());
  const auto count = [](std::size_t n, const char* what) { return std::format("{} {}{}", n, what, n == 1 ? "" : "s"); };
  if (req.set) {
    GlobalRouter::StatusUndo* const was = undo ? &undo->statuses_ : nullptr;
    if (undo) undo->begin(design, eng, "wire_status " + std::string(wire_status_name(*req.set)));
    r.change = wires.empty() ? router.set_wire_status(design, nets, *req.set, was) : router.set_wire_status(design, wires, *req.set, was);
    const auto& c = r.change;
    const bool routed = router.routed();
    if (c.released > 0) eng.routes_changed();
    if (c.outdated > 0) eng.routed_version = 0;
    if (undo) undo->serial_ = eng.route_serial();
    if (undo && c.nets == 0) undo->keep();
    r.text = std::format("{} and {} of {} now {}", count(c.wires, "wire"), count(c.vias, "via"), count(c.nets, "net"), wire_status_name(*req.set));
    if (c.same > 0) r.text += std::format(", those of {} already were", count(c.same, "net"));
    if (c.no_wires > 0) r.text += std::format("; {} without wires, which have no status", count(c.no_wires, "net"));
    if (c.no_layers > 0) r.text += std::format("; {} left as they were: their wires have no layers yet (global_route layer_assign)", count(c.no_layers, "net"));
    if (c.released > 0 && !routed) r.text += "; there are no other routes, so the next global_route makes these wires new";
    else if (c.outdated > 0) r.text += std::format("; {} changed meanwhile and will be rerouted by the next global_route", count(c.outdated, "net"));
  }
  r.count = wires.empty() ? router.count_statuses(design, nets) : router.count_statuses(design, wires);
  r.no_wires = (wires.empty() ? nets.size() : wires.size()) - r.count.nets;
  r.kept = router.kept_nets(design);
  if (!req.set) {
    if (wires.empty() && nets.size() == 1) r.text = std::format("net {}:", design.net_name(nets[0]));
    else r.text = std::format("wire status of {}:", count(r.count.nets, "net"));
    if (r.count.nets == 0) {
      r.text += " no wires";
    } else {
      bool first = true;
      for (const WireStatusInfo& i : wire_statuses()) {
        const std::size_t w = r.count.wires[static_cast<std::size_t>(i.status)], v = r.count.vias[static_cast<std::size_t>(i.status)];
        if (w + v == 0) continue;
        r.text += std::format("{} {} {} and {}", first ? "" : ",", i.name, count(w, "wire"), count(v, "via"));
        first = false;
      }
      if (nets.size() != 1 && r.count.nets_kept > 0) r.text += std::format("; {} with fixed wires", count(r.count.nets_kept, "net"));
      if (r.no_wires > 0) r.text += std::format("; {} without wires", count(r.no_wires, "net"));
    }
    if (r.kept.open > 0) r.text += std::format("; in the design, {} with fixed wires not connected ({} without a wire)", count(r.kept.open, "net"), count(r.kept.open_pins, "pin"));
  }
  return r;
}

OptResult optimize_design(Design& design, FlowEngines& eng, const OptOptions& opts, const IncrementalPlaceOptions& place, RunControl* ctl) {
  OptHooks h;
  h.timing = [&] { return eng.sta(design); };
  h.place = [&] {
    // Without the runtime reports of the steps: this can be after each batch.
    const IncrementalPlaceResult r = eng.incremental.update(design, place, ctl);
    if (r.failed > 0) HLOG_WARN(log_step, "{} cells without a legal place", r.failed);
  };
  h.route = [&] {
    if (!eng.router.complete()) {
      global_route_design(design, eng, RouteMode::Full, ctl);
      return;
    }
    const RouterTiming timing(design, eng);
    const RerouteResult r = eng.router.update(design, ctl);
    if (r.nets_rerouted > 0 || r.nets_repaired > 0 || r.cancelled) eng.routes_changed();
    if (!r.cancelled) eng.routed_version = design.version();
  };
  h.usage = [&]() -> std::shared_ptr<const RouteUsage3D> {
    if (!eng.router.complete()) {
      HLOG_INFO(log_step, "no routes yet: routing the design first, for its congestion map");
      global_route_design(design, eng, RouteMode::Full, ctl);
    }
    StaEngine* const sta = eng.sta(design);
    const TimingModel* const model = sta ? sta->model() : nullptr;
    return std::make_shared<RouteUsage3D>(eng.router.route_usage(design, [model](Id net) { return model && model->on_clock(net); }));
  };
  const DetailedNets detailed(eng.router);
  h.fixed_wires = [&](Id net) { return eng.router.has_kept(net); };
  h.adherence = [&]() -> std::shared_ptr<const LayerAdherence> { return eng.router.complete() ? eng.adherence(design) : nullptr; };
  OptResult r = optimize(design, opts, h, ctl);
  detailed.report();
  return r;
}

std::string optimization_text(const OptResult& r) {
  if (!r.ran) return "no optimization: " + r.why_not;
  std::string t = std::format("{:<15}{:>9}{:>8}{:>13}{:>14}{:>9}{:>12}{:>10}{:>9}\n", "step", "changes", "undone", "worst ps", "TNS ps", "fail", "area um^2", "wire um", "s");
  t += std::format("{:<15}{:>9}{:>8}{:>13.2f}{:>14.1f}{:>9}{:>12}{:>10}{:>9}\n", "before", "", "", r.before.worst_slack, r.before.tns, r.before.violations, "", "", "");
  for (const OptStepReport& s : r.steps)
    t += std::format("{:<15}{:>9}{:>8}{:>13.2f}{:>14.1f}{:>9}{:>+12.2f}{:>+10.0f}{:>9.3f}{}{}\n", s.name, s.changes, s.undone, s.after.worst_slack, s.after.tns, s.after.violations, s.area, s.wire,
                     s.seconds, s.note.empty() ? "" : "  ", s.note);
  t += std::format("{} cells resized, {} buffers added, {} removed, {} nets with a layer range, cell area {:+.2f}% ({:+.1f} um^2), {:.2f} s{}", r.cells_resized, r.buffers_added,
                   r.buffers_removed, r.nets_on_layers, r.cell_area > 0 ? 100.0 * r.area / r.cell_area : 0.0, r.area, r.seconds, r.cancelled ? ", stopped early" : "");
  return t;
}

TimingStepResult time_design(const Design& design, FlowEngines& eng) {
  const auto t0 = std::chrono::steady_clock::now();
  TimingStepResult r;
  r.engine = eng.timing.engine;
  r.clock_period_ps = eng.timing.clock_period_ps;
  par::StageClock clock("engine setup");
  StaEngine* sta = eng.sta(design);
  if (!sta) return r;
  r.ran = true;
  clock.stage("timing update");
  sta->update(design);
  clock.stage("paths");
  r.wns_ps = sta->wns();
  r.tns_ps = sta->tns();
  r.model = sta->description();
  r.setup = sta->summary(false);
  if (eng.timing.hold)
    if (const TimingSummary h = sta->summary(true); h.endpoints > 0) r.hold = h;
  if (eng.timing.report_paths > 0)
    for (const TimingPath& p : sta->worst_paths(design, static_cast<std::size_t>(eng.timing.report_paths))) {
      TimingStepResult::Path& q = r.paths.emplace_back();
      q.slack = p.slack;
      q.required = p.required;
      for (const TimingPath::Point& x : p.points) {
        const Id cell = design.pin(x.pin).cell;
        TimingStepResult::PathPoint& y = q.points.emplace_back();
        if (cell != kInvalidId) {
          y.pin = std::string(design.cell_name(cell)) + "/";
          y.master = design.cell_master(cell);
        }
        y.pin += design.pin_name(x.pin);
        y.rise = x.rise;
        y.arrival = x.arrival;
        y.slew = x.slew;
      }
    }
  r.seconds = seconds_since(t0);
  r.runtime = make_runtime_report("timing", "net", design.num_nets(), clock.finish(), false, /*uses_backend=*/false);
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
