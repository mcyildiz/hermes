#pragma once

// The GUI's controller: owns the Design, runs every engine as a background
// job, and hands the UI thread only immutable snapshots. It has no
// rendering code, so it is tested headless.
//
// Threading rules (what keeps the GUI non-blocking):
//  * At most one job uses the Design at a time (load, flow, QoR, save).
//    While it runs, the UI thread reads only snapshot() (a published
//    DesignSnapshot) and job_progress(); it never touches the Design.
//  * Moving one cell, and undoing that, runs on the UI thread, and only
//    when no job is running (can_edit()). It is cheap (a tracked flush and a
//    one-chunk publish). Deleting and undoing a delete are jobs.
//  * poll() on the UI thread picks up finished jobs (a loaded design, a flow
//    report, a QoR report) and queues messages for the console.
//
// Jobs leave a core free for the UI (JobOptions::max_threads).

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <functional>
#include <string>
#include <vector>

#include "gui/scene/scene.hpp"
#include "hermes/config/config.hpp"
#include "hermes/db/design.hpp"
#include "hermes/db/snapshot.hpp"
#include "hermes/db/synthetic.hpp"
#include "hermes/flow/delete.hpp"
#include "hermes/flow/flow.hpp"
#include "hermes/flow/steps.hpp"
#include "hermes/io/common.hpp"
#include "hermes/log/sinks.hpp"
#include "hermes/par/job.hpp"
#include "hermes/qor/qor.hpp"
#include "hermes/route/via_generator.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes::gui {

/// How the GUI starts (option area "gui").
struct GuiOptions {
  int width = 1600, height = 1000;
  bool show_layers = true, show_inspector = true, show_console = false, show_assistant = false, show_stats = false;
  bool undo_button = false;  ///< In the toolbar; can change while hermes runs.
  double heatmap_opacity = 0.65;
  bool vsync = true, hidden = false;
};

struct LogLine {
  log::Level level = log::Level::Info;
  std::string channel;
  std::string text;
  double elapsed_s = 0.0;
};

/// What a background task leaves behind; poll() publishes it on the UI
/// thread (Session::last_placement() etc.).
struct TaskOutput {
  std::optional<PlacementResult> placement;
  std::optional<LegalizeStepResult> legalize;
  std::optional<RegionPlaceResult> region_place;
  std::optional<RouteStepResult> route;
  std::optional<TimingStepResult> timing;
  std::shared_ptr<QorReport> qor;
  std::shared_ptr<FlowReport> flow;
  /// The router's routes after the task, if it may have changed them (set by
  /// Session; null routes = the router has none).
  bool routes_changed = false;
  std::shared_ptr<const RouteShapes> routes;
  std::shared_ptr<const RouteUsage3D> usage;
  std::uint64_t routes_version = 0;
  std::shared_ptr<const StoredWires> statuses;  ///< As routes, after every task. Null: all global.
  bool routes_same = false;  ///< start_undoable(): no wire on screen is another one, only its status.
  /// How to take back what the task did (start_undoable()).
  std::shared_ptr<UndoStep> undo;
  bool via_types_changed = false;  ///< tech() gets the design's new table.
  /// Logged (channel "cmd") and shown in the console when the task ends.
  std::string summary;
};

/// A background task on the session's design and engine state. It runs on
/// the job thread with exclusive access to both.
using SessionTask = std::function<void(Design&, FlowEngines&, RunControl&, TaskOutput&)>;

/// How the last job ended (scripts stop on a failed job).
struct JobEnd {
  std::string kind;
  JobState state = JobState::Done;
  std::string error;
  std::uint64_t serial = 0;   ///< Counts finished jobs.
};

class Session {
 public:
  Session();
  ~Session();
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  // --- Options (UI thread) ----------------------------------------------------
  /// The options every step starts from (hermes/config/config.hpp). A job
  /// works on the copy it started with.
  const Config& config() const { return config_; }
  void set_config(Config c);

  // --- Design lifecycle (UI thread) -----------------------------------------
  /// Loads a directory or file (anything `hermes <path>` reads) in the
  /// background. False (and *why) if a job is running.
  bool open(const std::string& path, const io::Options& opts = {}, std::string* why = nullptr);
  bool open_synthetic(const SyntheticOptions& o, std::string* why = nullptr);
  /// Takes a design synchronously (tests, embedding).
  void adopt(Design design, std::string source = "memory");

  bool has_design() const { return design_ != nullptr; }
  /// Increments whenever a different design is adopted.
  std::uint64_t generation() const { return generation_; }
  /// Latest published snapshot (null without a design). Any thread.
  std::shared_ptr<const DesignSnapshot> snapshot() const;
  std::shared_ptr<const TechInfo> tech() const { return tech_; }
  const std::string& source() const { return source_; }
  double load_seconds() const { return load_seconds_; }

  // --- Region (UI thread) -----------------------------------------------------
  /// Where place, legalize and global_route work until it is cleared (DBU);
  /// none = the whole design. A running job keeps the region it started with.
  const std::optional<Rect>& region() const { return region_; }
  /// Clips to the die. False (and *why) without a design or off the die.
  bool set_region(const Rect& r, std::string* why = nullptr);
  void clear_region() { region_.reset(); }

  // --- Jobs (UI thread) --------------------------------------------------------
  bool busy() const;
  /// A job was started and poll() has not taken its result yet; it may have ended already.
  bool job_pending() const { return job_.valid(); }
  const JobHandle& job() const { return job_; }
  std::string job_kind() const { return job_kind_; }
  JobProgress job_progress() const;
  /// Runs `task` as a background job named `kind` ("placement", "global
  /// route", ...). `edits`: the task changes the design (undo history is
  /// dropped). False (and *why) without a design or while a job runs.
  bool start_task(std::string kind, SessionTask task, bool edits, std::string* why = nullptr);
  /// A task that changes the design through one UndoStep, which it leaves in
  /// TaskOutput::undo. The undo history stays, and so do the routes on screen
  /// while it runs.
  bool start_undoable(std::string kind, SessionTask task, std::string* why = nullptr);
  /// Deletes objects in the background (delete_objects()).
  bool start_delete(DeleteKind kind, DeleteTarget target, std::string* why = nullptr);
  /// Sets or reports the status of wires (wire_status_design()).
  bool start_wire_status(WireStatusRequest req, std::string* why = nullptr);
  /// Makes via types from the design rules (generate_vias()).
  bool start_generate_vias(ViaGenerateRequest req, std::string* why = nullptr);
  /// The full flow (place, route, timing, QoR) on the session's engines.
  bool start_flow(const FlowOptions& opts, std::string* why = nullptr);
  /// The QoR report, with the options in config().
  bool start_qor(std::string* why = nullptr);
  /// Saves (.hdb) or writes (.def .pl .aux: io::write_design) the design.
  bool save(const std::string& path, std::string* why = nullptr, const io::Options& opts = {});
  void cancel();
  /// Blocks until the current job ends (scripts, tests), then polls.
  void wait();
  /// Picks up finished jobs. Call once per frame.
  void poll();
  /// Threads a job may use (0 = all but one hardware thread).
  void set_job_threads(int n) { job_threads_ = n; }
  int job_threads() const;

  /// How the last finished job ended (null before any).
  const JobEnd* last_end() const { return last_end_.serial ? &last_end_ : nullptr; }

  // --- Results (UI thread; set when a task ends) -----------------------------
  std::shared_ptr<const FlowReport> last_flow() const { return flow_report_done_; }
  std::shared_ptr<const PlacementResult> last_placement() const { return placement_; }
  std::shared_ptr<const LegalizeStepResult> last_legalize() const { return legalize_; }
  std::shared_ptr<const RegionPlaceResult> last_region_place() const { return region_place_; }
  std::shared_ptr<const RouteStepResult> last_route() const { return route_; }
  std::shared_ptr<const TimingStepResult> last_timing() const { return timing_; }
  /// The global router's routes as of the last finished task. Null without
  /// routes, and while a task that moves cells runs.
  std::shared_ptr<const RouteShapes> routes() const { return busy() && job_edits_ ? nullptr : routes_; }
  /// How many wires and vias of a net in routes() have each WireStatus; empty
  /// without wires.
  struct WireStatusCount {
    std::vector<std::size_t> wires, vias;
    bool empty() const { return wires.empty(); }
    std::string text(WireStatus s) const;  ///< "12, 3 vias"; empty: none of this status
  };
  WireStatusCount wire_status(Id net) const;
  /// Status of wire k of the net, as routes() counts them.
  WireStatus wire_status(Id net, std::size_t k) const { return statuses_ ? statuses_->of_wire(net, k) : WireStatus::Global; }
  /// Track demand and capacity of those routes, per layer and GCell.
  std::shared_ptr<const RouteUsage3D> usage() const { return busy() && job_edits_ ? nullptr : usage_; }
  /// The design changed after the last global route.
  bool routes_stale() const { return routes_ && design_ && !busy() && design_->version() != routes_version_; }
  std::shared_ptr<const QorReport> qor() const { return qor_; }
  std::uint64_t qor_version() const { return qor_version_; }

  // --- Edits (UI thread, only when !busy()) ----------------------------------
  bool can_edit() const { return has_design() && !busy(); }
  bool move_cell(Id cell, Point loc, std::string* why = nullptr);
  /// Takes back the last edit: a move at once, a delete as a background job.
  /// The history ends at a step that changes the whole design (place, ...).
  bool undo(std::string* why = nullptr);
  std::size_t undo_depth() const { return undo_.size(); }
  /// What undo() would take back ("delete insts"), empty if nothing.
  std::string undo_what() const { return undo_.empty() ? std::string() : undo_.back()->what(); }

  // --- Messages -----------------------------------------------------------------
  /// Log records (Info and above) from every thread, newest last.
  std::vector<LogLine> log_lines(std::size_t max = 2000) const;
  std::uint64_t log_count() const { return log_count_.load(); }
  void note(std::string text, log::Level level = log::Level::Info);

 private:
  struct Loaded;
  void install(std::unique_ptr<Loaded> l);
  bool check_free(std::string* why);
  enum class Effect { ReadOnly, Undoable, Rebuilds };
  bool launch(std::string kind, SessionTask task, Effect effect, std::string* why);
  void keep_edits();  ///< Empties the undo history; the design stays as it is.

  Config config_;
  std::unique_ptr<Design> design_;
  std::unique_ptr<SnapshotPublisher> pub_;
  std::shared_ptr<const TechInfo> tech_;
  std::string source_;
  double load_seconds_ = 0.0;
  std::uint64_t generation_ = 0;

  JobHandle job_;
  std::string job_kind_;
  bool job_edits_ = false;  ///< Effect::Rebuilds
  JobEnd last_end_;
  /// Engine state for the current design (routes, timing settings). Only
  /// jobs touch it.
  std::unique_ptr<FlowEngines> engines_;
  std::shared_ptr<TaskOutput> task_out_;
  std::shared_ptr<const PlacementResult> placement_;
  std::shared_ptr<const LegalizeStepResult> legalize_;
  std::shared_ptr<const RegionPlaceResult> region_place_;
  std::optional<Rect> region_;
  std::shared_ptr<const RouteStepResult> route_;
  std::shared_ptr<const TimingStepResult> timing_;
  std::shared_ptr<const RouteShapes> routes_;
  std::shared_ptr<const RouteUsage3D> usage_;
  std::shared_ptr<const StoredWires> statuses_;
  std::uint64_t routes_version_ = 0;
  int job_threads_ = 0;
  // Job outputs, filled on the job thread, picked up by poll().
  std::mutex mu_;
  std::unique_ptr<Loaded> loaded_;
  std::string load_error_;
  std::shared_ptr<const FlowReport> flow_report_done_;
  std::shared_ptr<const QorReport> qor_;
  std::uint64_t qor_version_ = 0;

  /// Edits, oldest first. Each holds an open Transaction of design_: they end
  /// newest first, and before design_ goes.
  std::vector<std::shared_ptr<UndoStep>> undo_;

  mutable std::mutex log_mu_;
  std::deque<LogLine> log_;
  std::atomic<std::uint64_t> log_count_{0};
  log::SinkId sink_id_ = -1;
};

/// The layer stack and wire model for a design (call while no job writes it).
std::shared_ptr<TechInfo> make_tech_info(const Design& d, const GlobalRouterOptions& router = {});

}  // namespace hermes::gui
