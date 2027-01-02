#include "gui/scene/session.hpp"

#include "gui/scene/layer_info.hpp"

#include <numeric>
#include <algorithm>
#include <chrono>
#include <thread>
#include <filesystem>
#include <format>

#include "hermes/config/declare.hpp"
#include "hermes/io/design_file.hpp"
#include "hermes/io/registry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/route/global_router.hpp"

namespace hermes::gui {

HERMES_LOG_CHANNEL(log_gui, "gui");
HERMES_LOG_CHANNEL(log_cmd, "cmd");

namespace {
double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

struct Session::Loaded {
  std::unique_ptr<Design> design;
  std::unique_ptr<SnapshotPublisher> pub;
  std::shared_ptr<TechInfo> tech;
  std::string source;
  double seconds = 0.0;
  std::vector<io::InputItem> timing_files;  ///< From the manifest.
  std::unique_ptr<FlowEngines> engines;     ///< With the wires of the file; null: it has none.
  std::shared_ptr<const RouteShapes> routes;
  std::shared_ptr<const StoredWires> statuses;
};

namespace {
/// The timing files of the manifest become the values of sta.user.*, except
/// where the user has set them. Those of the design before are forgotten.
void use_timing_files(Config& cfg, const std::vector<io::InputItem>& files) {
  static constexpr std::string_view kFrom = "the input's manifest";
  static constexpr std::pair<std::string_view, std::string_view> kOptions[] = {
      {"lib", "sta.user.liberty"}, {"sdc", "sta.user.sdc"}, {"rc", "sta.user.wire_rc"}, {"rcx", "sta.user.extraction_rules"}};
  for (const auto& [role, name] : kOptions) {
    const std::string origin = cfg.origin(name);
    if (!origin.empty() && origin != kFrom) continue;
    std::vector<std::string> paths;
    for (const io::InputItem& f : files)
      if (f.role == role) paths.push_back(f.path);
    if (!paths.empty()) cfg.set(name, role == "lib" ? list_option(paths) : quote_option(paths.back()), std::string(kFrom));
    else if (!origin.empty()) cfg.reset(name);
  }
}
}  // namespace

std::shared_ptr<TechInfo> make_tech_info(const Design& d, const GlobalRouterOptions& router) {
  RouteUsageOptions o;
  o.grid_x = router.grid_x;
  o.grid_y = router.grid_y;
  o.bottom_routing_layer = router.bottom_routing_layer;
  o.top_routing_layer = router.top_routing_layer;
  o.macro_blocked_layers = router.macro_blocked_layers;
  o.pg_reserve = router.pg_reserve;
  o.pg_mar_factor = router.pg_mar_factor;
  o.routing_blockages = router.routing_blockages;
  o.stacked_via_tracks = router.stacked_via_tracks;
  LayerStack st = layer_stack_for(d, o);
  // Same GCell grid as the global router.
  const BinGrid g = GlobalRouter(router).gcell_grid(d);
  auto t = std::make_shared<TechInfo>();
  t->stack = std::move(st);
  t->grid = g;
  add_layer_rules(*t, d);
  return t;
}

Session::Session() {
  sink_id_ = log::add_sink(std::make_shared<log::CallbackSink>([this](const log::Record& r) {
    if (static_cast<int>(r.level) > static_cast<int>(log::Level::Info)) return;
    std::lock_guard lk(log_mu_);
    log_.push_back({r.level, std::string(r.channel), std::string(r.text), r.elapsed_s});
    if (log_.size() > 5000) log_.pop_front();
    log_count_.fetch_add(1, std::memory_order_relaxed);
  }));
}

Session::~Session() {
  if (job_.valid()) {
    job_.cancel();
    job_.wait();
  }
  job_ = {};
  log::remove_sink(sink_id_);
  if (task_out_ && task_out_->undo) undo_.push_back(std::move(task_out_->undo));
  keep_edits();
  pub_.reset();
  engines_.reset();  // follows the design
  design_.reset();
}

void Session::note(std::string text, log::Level level) {
  std::lock_guard lk(log_mu_);
  log_.push_back({level, "gui", std::move(text), 0.0});
  if (log_.size() > 5000) log_.pop_front();
  log_count_.fetch_add(1, std::memory_order_relaxed);
}

std::vector<LogLine> Session::log_lines(std::size_t max) const {
  std::lock_guard lk(log_mu_);
  const std::size_t n = std::min(max, log_.size());
  return {log_.end() - static_cast<std::ptrdiff_t>(n), log_.end()};
}

std::shared_ptr<const DesignSnapshot> Session::snapshot() const { return pub_ ? pub_->latest() : nullptr; }

bool Session::busy() const { return job_.valid() && job_.running(); }

JobProgress Session::job_progress() const { return job_.valid() ? job_.progress() : JobProgress{}; }

void Session::set_config(Config c) {
  if (const int n = c.of<RunOptions>().threads; n != config_.of<RunOptions>().threads) job_threads_ = n;
  config_ = std::move(c);
}

int Session::job_threads() const {
  if (job_threads_ > 0) return job_threads_;
  return std::max(1, par::hardware_threads() - 1);
}

bool Session::check_free(std::string* why) {
  poll();  // A job that ended since the last poll: take its result before the next one starts.
  if (busy()) {
    if (why) *why = "a job is running (" + job_kind_ + "); wait for it or cancel it";
    return false;
  }
  return true;
}

void Session::install(std::unique_ptr<Loaded> l) {
  keep_edits();
  // The previous design's snapshots stay valid for whoever holds them.
  pub_.reset();
  engines_.reset();  // follows the design
  design_ = std::move(l->design);
  pub_ = std::move(l->pub);
  tech_ = std::move(l->tech);
  source_ = std::move(l->source);
  load_seconds_ = l->seconds;
  flow_report_done_.reset();
  qor_.reset();
  placement_.reset();
  legalize_.reset();
  region_place_.reset();
  region_.reset();
  route_.reset();
  timing_.reset();
  routes_.reset();
  usage_.reset();
  statuses_.reset();
  routes_version_ = 0;
  use_timing_files(config_, l->timing_files);
  if (l->engines) {
    engines_ = std::move(l->engines);
    engines_->router.set_options(config_.of<GlobalRouterOptions>());  // they may have changed since
    routes_ = std::move(l->routes);
    statuses_ = std::move(l->statuses);
  } else {
    engines_ = std::make_unique<FlowEngines>(config_.of<GlobalRouterOptions>());
  }
  engines_->timing = config_.of<TimingOptions>();
  engines_->attach_timing(*design_);
  engines_->incremental.attach(*design_);
  ++generation_;
}

bool Session::open(const std::string& path, const io::Options& given, std::string* why) {
  if (!check_free(why)) return false;
  io::Options opts = given;
  opts.merge_defaults(config_.of<io::Options>());
  job_kind_ = "load";
  JobOptions jo;
  jo.max_threads = job_threads();
  job_ = start_job(
      "load " + path,
      [this, path, opts, gr = config_.of<GlobalRouterOptions>(), via = config_.of<ViaOptions>()](RunControl& ctl) {
        const double t0 = now_s();
        try {
          ctl.begin_stage("read", 0.0, 0.8);
          io::LoadInfo info;
          Design d = io::load_input(path, opts, &info);
          ctl.check_cancelled();
          ctl.begin_stage("snapshot", 0.8, 1.0);
          auto l = std::make_unique<Loaded>();
          l->design = std::make_unique<Design>(std::move(d));
          l->design->set_tracking(true);
          if (via.generate_at_load) {
            const ViaGenerateResult r = generate_vias(*l->design, {{}, {}, via.max_cuts});
            if (r.made) HLOG_INFO(log_gui, "made {} via types from the design rules ('generate_vias' shows how)", r.made);
          }
          l->tech = make_tech_info(*l->design, gr);
          l->pub = std::make_unique<SnapshotPublisher>(*l->design);
          l->source = path;
          l->timing_files = std::move(info.plan.timing);
          if (info.wires) {
            ctl.stage_progress(0.5, "wires");
            l->engines = std::make_unique<FlowEngines>(gr);
            use_wires_design(*l->design, *l->engines, std::move(info.wires));
            l->routes = l->engines->router.shapes(*l->design);
            l->statuses = l->engines->router.statuses();
          }
          l->seconds = now_s() - t0;
          HLOG_INFO(log_gui, "loaded {} ({} cells, {} nets) in {:.3f} s", path, l->design->num_cells(),
                    l->design->num_nets(), l->seconds);
          std::lock_guard lk(mu_);
          loaded_ = std::move(l);
        } catch (const Cancelled&) {
          throw;
        } catch (const std::exception& e) {
          std::lock_guard lk(mu_);
          load_error_ = e.what();
          throw;
        }
      },
      jo);
  return true;
}

bool Session::open_synthetic(const SyntheticOptions& o, std::string* why) {
  if (!check_free(why)) return false;
  job_kind_ = "load";
  JobOptions jo;
  jo.max_threads = job_threads();
  job_ = start_job(
      "synthetic",
      [this, o, gr = config_.of<GlobalRouterOptions>()](RunControl& ctl) {
        const double t0 = now_s();
        ctl.begin_stage("generate", 0.0, 0.9);
        auto l = std::make_unique<Loaded>();
        l->design = std::make_unique<Design>(make_synthetic_design(o));
        l->design->set_tracking(true);
        l->tech = make_tech_info(*l->design, gr);
        l->pub = std::make_unique<SnapshotPublisher>(*l->design);
        l->source = "synthetic " + std::to_string(o.cells);
        l->seconds = now_s() - t0;
        HLOG_INFO(log_gui, "generated a synthetic design with {} cells in {:.3f} s", l->design->num_cells(),
                  l->seconds);
        std::lock_guard lk(mu_);
        loaded_ = std::move(l);
      },
      jo);
  return true;
}

void Session::adopt(Design design, std::string source) {
  wait();
  auto l = std::make_unique<Loaded>();
  l->design = std::make_unique<Design>(std::move(design));
  l->design->set_tracking(true);
  l->tech = make_tech_info(*l->design, config_.of<GlobalRouterOptions>());
  l->pub = std::make_unique<SnapshotPublisher>(*l->design);
  l->source = std::move(source);
  install(std::move(l));
}

void Session::keep_edits() {
  while (!undo_.empty()) {
    undo_.back()->keep();
    undo_.pop_back();
  }
}

bool Session::start_task(std::string kind, SessionTask task, bool edits, std::string* why) {
  return launch(std::move(kind), std::move(task), edits ? Effect::Rebuilds : Effect::ReadOnly, why);
}

bool Session::start_undoable(std::string kind, SessionTask task, std::string* why) {
  return launch(std::move(kind), std::move(task), Effect::Undoable, why);
}

bool Session::start_delete(DeleteKind kind, DeleteTarget target, std::string* why) {
  return start_undoable(
      "delete",
      [kind, target = std::move(target)](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
        ctl.begin_stage("delete", 0.0, 1.0);
        auto step = std::make_shared<UndoStep>();
        const DeleteResult r = delete_objects(d, eng, kind, target, step.get(), &ctl);
        if (r.objects > 0) out.undo = std::move(step);
        out.summary = delete_text(kind, r);
      },
      why);
}

bool Session::start_generate_vias(ViaGenerateRequest req, std::string* why) {
  return start_task(
      "generate vias",
      [req = std::move(req)](Design& d, FlowEngines&, RunControl& ctl, TaskOutput& out) {
        ctl.begin_stage("generate vias", 0.0, 1.0);
        const ViaGenerateResult r = generate_vias(d, req);
        out.via_types_changed = r.made > 0;
        out.summary = via_generate_report(r, d, !req.cut_layer.empty() || !req.cut_class.empty());
      },
      false, why);
}

bool Session::start_wire_status(WireStatusRequest req, std::string* why) {
  const bool sets = req.set.has_value();
  SessionTask task = [req = std::move(req)](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
    ctl.begin_stage("wire status", 0.0, 1.0);
    auto step = std::make_shared<UndoStep>();
    const WireStatusResult r = wire_status_design(d, eng, req, req.set ? step.get() : nullptr);
    if (r.change.nets > 0) out.undo = std::move(step);
    out.routes_same = r.change.released == 0;
    out.routes_changed = !out.routes_same;
    out.summary = r.text;
  };
  return sets ? start_undoable("wire status", std::move(task), why) : start_task("wire status", std::move(task), false, why);
}

Session::WireStatusCount Session::wire_status(Id net) const {
  WireStatusCount c;
  const auto r = routes();
  if (!r || (r->wires(net).empty() && r->vias(net).empty())) return c;
  c.wires.assign(wire_statuses().size(), 0);
  c.vias = c.wires;
  if (const std::size_t i = statuses_ ? statuses_->find(net) : StoredWires::kNone; i != StoredWires::kNone)
    statuses_->each(
        i, [&](const WireShape&, WireStatus s) { ++c.wires[static_cast<std::size_t>(s)]; }, [&](const ViaStack& q, WireStatus s) { c.vias[static_cast<std::size_t>(s)] += q.count(); });
  // Wires that are not stored there are global.
  constexpr auto g = static_cast<std::size_t>(WireStatus::Global);
  c.wires[g] += r->wires(net).size() - std::accumulate(c.wires.begin(), c.wires.end(), std::size_t{0});
  std::size_t vias = 0;  // one per cut layer
  for (const ViaStack& q : r->vias(net)) vias += q.count();
  c.vias[g] += vias - std::accumulate(c.vias.begin(), c.vias.end(), std::size_t{0});
  return c;
}

std::string Session::WireStatusCount::text(WireStatus s) const {
  const auto k = static_cast<std::size_t>(s);
  if (empty() || wires[k] + vias[k] == 0) return {};
  return std::format("{}, {} via{}", wires[k], vias[k], vias[k] == 1 ? "" : "s");
}

bool Session::launch(std::string kind, SessionTask task, Effect effect, std::string* why) {
  if (!has_design()) {
    if (why) *why = "no design loaded";
    return false;
  }
  if (!check_free(why)) return false;
  const bool edits = effect == Effect::Rebuilds;
  if (edits) keep_edits();  // The task moves cells; old undo entries would fight it.
  job_kind_ = kind;
  job_edits_ = edits;
  auto out = std::make_shared<TaskOutput>();
  task_out_ = out;
  JobOptions jo;
  jo.max_threads = job_threads();
  jo.publish_interval_s = 0.2;
  Design* d = design_.get();
  FlowEngines* eng = engines_.get();
  job_ = start_job(
      kind,
      [d, eng, out, edits, effect, task = std::move(task)](RunControl& ctl) {
        // What the GUI draws: the routes the router holds now, whether the
        // task finished or was cancelled halfway.
        auto take_routes = [&] {
          out->statuses = eng->router.statuses();
          if ((effect == Effect::ReadOnly || out->routes_same) && !out->route && !out->routes_changed && !ctl.cancelled()) return;  // timing, QoR, save
          out->routes_changed = true;
          out->routes = eng->router.shapes(*d);
          if (out->routes && eng->router.routed()) out->usage = std::make_shared<RouteUsage3D>(eng->router.route_usage(*d));
          out->routes_version = eng->routed_version;
        };
        try {
          task(*d, *eng, ctl, *out);
        } catch (...) {
          if (effect == Effect::Undoable && !d->pending().empty()) d->flush();  // what was taken back
          take_routes();
          throw;
        }
        take_routes();
        // Whatever an editing task left unflushed reaches the snapshots. A
        // read-only task (route, timing, QoR) must not flush: that bumps the
        // design version and would mark the routes as out of date.
        if (edits) {
          const std::uint64_t before = d->version();
          d->flush();
          // A flow leaves nothing unflushed after routing.
          if (out->routes_version == before) out->routes_version = d->version();
        }
      },
      jo);
  return true;
}

bool Session::start_flow(const FlowOptions& opts, std::string* why) {
  const std::string kind = opts.run_routing ? "flow" : "placement";
  return start_task(
      kind,
      [opts](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
        auto r = std::make_shared<FlowReport>(run_flow(d, eng, opts, &ctl));
        out.placement = r->placement;
        if (opts.run_routing && !r->cancelled) {
          RouteStepResult rs;
          rs.stats = r->global_route;
          rs.runtime = r->runtime.at(1);  // placement, global route
          out.route = rs;
        }
        if (!r->cancelled) out.timing = r->timing;
        if (r->has_qor) out.qor = std::make_shared<QorReport>(r->qor);
        out.flow = std::move(r);
      },
      true, why);
}

bool Session::start_qor(std::string* why) {
  return start_task(
      "qor",
      [opts = qor_options(config_), gr = config_.of<GlobalRouterOptions>()](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
        ctl.begin_stage("qor", 0.0, 1.0);
        if (!eng.router.routed()) eng.router.set_options(gr);  // Else the report is about the routes there are.
        out.qor = std::make_shared<QorReport>(qor_design(d, eng, opts));  // Reads the design only.
        out.summary = "QoR report ready ('report' prints it)";
      },
      false, why);
}

bool Session::save(const std::string& path, std::string* why, const io::Options& given) {
  io::Options opts = given;
  opts.merge_defaults(config_.of<io::Options>());
  return start_task(
      "save",
      [path, opts](Design& d, FlowEngines& eng, RunControl&, TaskOutput& out) {
        const double t0 = now_s();
        write_design_and_wires(d, eng, path, {}, opts);
        std::error_code ec;
        const auto bytes = std::filesystem::path(path).extension() == ".hdb" ? std::filesystem::file_size(path, ec) : 0;
        out.summary = bytes > 0 && !ec ? std::format("saved {} ({:.1f} MB) in {:.3f} s", path, static_cast<double>(bytes) / 1e6, now_s() - t0)
                                       : std::format("wrote {} in {:.3f} s", path, now_s() - t0);
      },
      false, why);
}

void Session::cancel() {
  if (job_.valid()) job_.cancel();
}

void Session::wait() {
  if (job_.valid()) job_.wait();
  poll();
}

void Session::poll() {
  if (!job_.valid() || job_.running()) return;
  const JobState st = job_.state();
  const std::string kind = job_kind_;
  std::unique_ptr<Loaded> l;
  {
    std::lock_guard lk(mu_);
    l = std::move(loaded_);
  }
  if (l) install(std::move(l));
  std::string fail_msg;
  if (st == JobState::Failed) {
    std::string& msg = fail_msg;
    try {
      job_.rethrow_if_failed();
    } catch (const std::exception& e) {
      msg = e.what();
    } catch (...) {
      msg = "unknown error";
    }
    note(kind + " failed: " + msg, log::Level::Error);
  } else if (st == JobState::Cancelled) {
    note(kind + " cancelled", log::Level::Warn);
  }
  std::shared_ptr<TaskOutput> out = std::move(task_out_);
  if (out && out->routes_changed) {
    routes_ = std::move(out->routes);
    usage_ = std::move(out->usage);
    routes_version_ = out->routes_version;
  }
  if (out) statuses_ = std::move(out->statuses);
  if (out && out->undo) undo_.push_back(std::move(out->undo));  // also if it was cancelled too late
  if (out && out->via_types_changed && tech_) {
    auto t = std::make_shared<TechInfo>(*tech_);
    t->via_types = design_->via_types();
    tech_ = std::move(t);
  }
  if (out && st == JobState::Done) {
    if (out->placement) placement_ = std::make_shared<PlacementResult>(*out->placement);
    if (out->legalize) legalize_ = std::make_shared<LegalizeStepResult>(*out->legalize);
    if (out->region_place) region_place_ = std::make_shared<RegionPlaceResult>(*out->region_place);
    if (out->route) route_ = std::make_shared<RouteStepResult>(*out->route);
    if (out->timing) timing_ = std::make_shared<TimingStepResult>(*out->timing);
    if (out->flow) flow_report_done_ = out->flow;
    if (out->qor) {
      qor_ = out->qor;
      qor_version_ = design_ ? design_->version() : 0;
    }
    if (!out->summary.empty()) HLOG_INFO(log_cmd, "{}", out->summary);
    else if (kind != "load") HLOG_INFO(log_cmd, "{} finished", kind);
  } else if (out && st == JobState::Cancelled && out->placement) {
    placement_ = std::make_shared<PlacementResult>(*out->placement);  // partial, marked cancelled
  }
  last_end_.kind = kind;
  last_end_.state = st;
  last_end_.error = fail_msg;
  ++last_end_.serial;
  job_ = {};
  job_kind_.clear();
}

bool Session::move_cell(Id cell, Point loc, std::string* why) {
  if (!has_design()) {
    if (why) *why = "no design loaded";
    return false;
  }
  if (!check_free(why)) return false;
  if (cell < 0 || static_cast<std::size_t>(cell) >= design_->num_cells() || design_->cell(cell).removed) {
    if (why) *why = "no such cell";
    return false;
  }
  if (design_->cell(cell).fixed) {
    if (why) *why = "cell is fixed";
    return false;
  }
  auto step = std::make_shared<UndoStep>();
  step->begin(*design_, *engines_, "move");
  step->quick = true;
  undo_.push_back(std::move(step));
  design_->move_cell(cell, loc);
  design_->set_placed(cell, true);
  design_->flush();  // Publishes a snapshot (one chunk with tracking on).
  return true;
}

bool Session::set_region(const Rect& r, std::string* why) {
  if (!tech_) {
    if (why) *why = "no design loaded";
    return false;
  }
  const Rect& die = tech_->die;
  const Rect c{std::max(r.xlo, die.xlo), std::max(r.ylo, die.ylo), std::min(r.xhi, die.xhi), std::min(r.yhi, die.yhi)};
  if (c.xhi <= c.xlo || c.yhi <= c.ylo) {
    if (why) *why = "the region is outside the die";
    return false;
  }
  region_ = c;
  return true;
}

bool Session::undo(std::string* why) {
  if (!check_free(why)) return false;
  if (undo_.empty()) {
    if (why) *why = "nothing to undo";
    return false;
  }
  const std::shared_ptr<UndoStep> step = std::move(undo_.back());
  undo_.pop_back();
  if (step->quick) {
    undo_edit(*design_, *engines_, *step);
    if (routes_) routes_version_ = engines_->routed_version;
    return true;
  }
  return start_undoable(
      "undo",
      [step](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
        ctl.begin_stage("undo", 0.0, 1.0);
        const UndoResult r = undo_edit(d, eng, *step);
        out.routes_same = r.same_wires;
        out.summary = undo_text(*step, r);
      },
      why);
}

// --- Options -------------------------------------------------------------------

namespace {

void set_window_size(GuiOptions& o, const OptionValue& v) {
  OptionValue w = v;
  std::replace(w.text.begin(), w.text.end(), 'x', ',');  // 1600x1000
  w.quoted = false;
  const auto t = w.as_items();
  if (t.size() != 2) throw ConfigError("expected width and height, e.g. [1600, 1000]");
  const double x = OptionValue::number(t[0]), y = OptionValue::number(t[1]);
  if (x < 100 || y < 100 || x > 20000 || y > 20000 || x != static_cast<int>(x) || y != static_cast<int>(y))
    throw ConfigError("width and height must be whole numbers from 100 to 20000");
  o.width = static_cast<int>(x);
  o.height = static_cast<int>(y);
}

const OptionArea<GuiOptions> kGuiOptions("gui", "GUI", 70, [](auto& o) {
  using G = GuiOptions;
  o.custom(OptionLevel::User, "window_size", "list", set_window_size,
           [](const G& x) { return std::format("[{}, {}]", x.width, x.height); }, "Width and height of the window")
      .startup_only();
  o.user("show_layers", &G::show_layers, "Layers panel open at start").startup_only();
  o.user("show_inspector", &G::show_inspector, "Inspector open at start").startup_only();
  o.user("show_console", &G::show_console, "Console open at start").startup_only();
  o.user("show_assistant", &G::show_assistant, "Assistant panel open at start").startup_only();
  o.user("undo_button", &G::undo_button, "Undo button in the toolbar (Cmd/Ctrl-Z works without it)");
  o.user("heatmap_opacity", &G::heatmap_opacity, "Heatmap opacity at start", OptionRange{0.05, 1}).startup_only();
  o.debug("show_stats", &G::show_stats, "Frame statistics open at start").startup_only();
  o.debug("vsync", &G::vsync, "Wait for the display; false = draw as fast as possible").startup_only();
  o.debug("hidden", &G::hidden, "No visible window (screenshots from scripts)").startup_only();
});

}  // namespace

}  // namespace hermes::gui
