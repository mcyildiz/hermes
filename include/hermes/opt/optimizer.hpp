#pragma once

// Timing optimization on a placed design, as separate operations:
//
//   size_up         stronger gates where that helps timing
//   size_down       smaller gates where the timing allows it
//   buffer          buffers in slow nets, and in front of sinks that can wait
//   remove_buffers  buffers out where the timing allows it
//   assign_layers   fast routing layers for nets that need them (Net::min_layer)
//   release_layers  back to any layer
//   fix_hold        delays where signals come too early, out of the setup slack
//   release_hold    delays of fix_hold out where hold does not need them
//
// With hold checks on (sta.user.hold), what saves area must not harm hold
// either. Operations for setup may: fix_hold comes after them.
//
// Each works on the design as it finds it, so they can run in any order, any
// number of times, with placement and routing in between ("place" and "route"
// are steps like the others). Each has one that takes back what it overdid.
//
// How an operation works. It looks for targets (cells or nets) and tries, in
// parallel, several changes for each against the same frozen timing: every
// size, many ways to buffer, ... The best change of each target gets a score:
// what the slacks of the nets around gain, less a price for area. Then, in
// order of the score, changes are taken that touch no net in common, applied
// together, and the timing is updated. If the design did not get better the
// changes are undone and those tried again that did their part. This repeats
// until nothing helps. Results do not depend on the number of threads.
//
// Another operation is one class and one call at startup:
//
//   class MyStep : public OptOperation { ... };
//   register_opt_operation("my_step", "what it does", [] { return std::make_unique<MyStep>(); });
//
// and it can be used in opt.user.steps. Timing comes through StaEngine and
// TimingModel, so every engine that has a model will do.

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/par/job.hpp"
#include "hermes/route/route_usage.hpp"
#include "hermes/timing/layer_adherence.hpp"
#include "hermes/timing/sta.hpp"
#include "hermes/timing/timing_model.hpp"

namespace hermes {

/// Settings (option area "opt").
struct OptOptions {
  /// Operations, "place" (legal places for changed cells), "route" (new routes
  /// for changed nets) and "timing" (a line in the log), in this order.
  std::vector<std::string> steps{"remove_buffers", "size_down", "assign_layers", "size_up", "buffer", "size_up", "remove_buffers",
                                 "size_down",      "place",     "route",         "size_up", "buffer", "fix_hold", "place", "route",
                                 "size_up",        "buffer",    "fix_hold",      "place",   "route"};
  /// When to place and route besides that: "never", "step" (after each operation) or "batch" (after each batch of changes).
  std::string place = "never", route = "never";
  std::vector<std::string> dont_use;     ///< Library cells not to pick; '*' and '?' allowed.
  double target_slack = 3.0;             ///< ps. Slack below this is worked on; a little more than 0, as routing changes timing.
  double hold_slack = 3.0;               ///< ps. The same for fix_hold, which keeps target_slack for setup.
  double keep_slack = 10.0;              ///< ps. size_down, remove_buffers and release_layers leave this much.
  double spend_slack = 0.25;             ///< ... and take at most this share of the slack in one change.
  double area_price = 2.0;               ///< Slack (ps, summed over the nets around) that 1 um^2 must bring.
  double wire_price = 0.05;              ///< The same for 1 um of wire. A change that saves wire gains as much.
  double buffer_price = 0.5;             ///< The same for a buffer, besides its area.
  int max_delays = 8;                    ///< Most delay cells that fix_hold puts in a row.
  double max_growth = 0.10;              ///< Most that all std cells together may grow, as a share of their area.
  int rounds = 20;                       ///< Most batches of one operation.
  double min_gain = 0.002;               ///< An operation ends when a batch improves TNS by less than this share.
  int max_fanout = 64;                   ///< Nets with more sinks get no buffer tree, only buffers in front of groups of sinks.
  int buffer_sizes = 4;                  ///< Different buffers to try.
  std::vector<std::string> layer_group;  ///< Lowest and highest layer of the group for assign_layers; empty: the fastest pair.
  int layer_groups = 1;                  ///< How many groups assign_layers may use, fastest first.
  double layer_price = 0.02;             ///< Slack (ps) that 1 um of a net on such a group must bring.
  double keep_adherence = 0.9;           ///< release_layers gives up failing nets that keep a smaller share of their wire on the layers.
  double layer_room = 0.8;               ///< assign_layers fills the group in a GCell up to this share.

  bool operator==(const OptOptions&) const = default;
};

/// Layers that a net can be given together: one horizontal, one vertical or more.
struct LayerGroup {
  int lo = -1, hi = -1;
  double ps_per_um = 0.0;    ///< Delay of a long line with the best buffers at the best distance.
  double buffer_um = 0.0;    ///< That distance.
};

/// What the flow does for the optimizer. All may be empty.
struct OptHooks {
  std::function<void()> place;                       ///< Finds legal places for changed cells.
  std::function<void()> route;                       ///< Brings the routes up to date.
  std::function<StaEngine*()> timing;                ///< The engine, with the wires it should use now. Required.
  std::function<std::shared_ptr<const RouteUsage3D>()> usage;  ///< Demand and capacity per layer; null: not known.
  /// How the routes keep to the layers of nets; null: not known.
  std::function<std::shared_ptr<const LayerAdherence>()> adherence;
  /// Nets whose wires must stay: they get no buffers and no other layers.
  std::function<bool(Id)> fixed_wires;
  /// Called after each operation, place or route step.
  std::function<void(const struct OptStepReport&)> on_step;
};

/// A buffer to add. `parent`: the buffer that drives it, or -1 for the net's driver.
struct NewBuffer {
  Id master = kInvalidId;
  Point at;                  ///< Center.
  int parent = -1;
  std::vector<Id> sinks;     ///< Pins it drives.
};

/// A change that an operation would make to one target.
struct OptChange {
  Id target = kInvalidId;    ///< Cell or net.
  double score = 0.0;        ///< Larger is better, > 0.
  double area = 0.0;         ///< Growth, um^2.
  double wire = 0.0;         ///< Growth of the estimated wires, um.
  Id master = kInvalidId;    ///< Sizing.
  std::vector<NewBuffer> buffers;
  int lo = -1, hi = -1;      ///< Layers.
  bool given_up = false;     ///< The routes do not keep to the layers: none again.
  std::vector<Id> nets;      ///< Nets whose timing it changes: no other change of the batch may.
};

struct OptContext {
  Design& design;
  const OptOptions& options;
  RunControl* ctl = nullptr;
  const TimingModel* model = nullptr;   ///< Of the last timing update.
  const StaEngine* sta = nullptr;
  const TimingModel* hold = nullptr;    ///< Early times. Null: no hold checks.
  std::shared_ptr<const RouteUsage3D> usage;
  std::shared_ptr<const LayerAdherence> adherence;  ///< Of nets whose routes fit them. Null: not known.
  std::function<bool(Id)> fixed_wires;  ///< OptHooks::fixed_wires; may be empty.
  double um = 0.001;                    ///< Per database unit.
  double area_left = 0.0;               ///< Growth that is still allowed, um^2.
  std::vector<LayerGroup> groups;       ///< Of the design, fastest first. assign_layers uses the first OptOptions::layer_groups.
  /// A buffer to pick, with its delay for a typical signal: fixed + load * per_load.
  struct Buffer {
    TimingModel::Buffer cell;
    double fixed = 0.0, per_load = 0.0;  ///< ps, ps per fF.
    double cap = 0.0, max_load = 0.0;    ///< fF.
    double area = 0.0;                   ///< um^2.
  };
  std::vector<Buffer> buffers;          ///< Weakest first.
  /// A buffer that fix_hold may pick as a delay, with what it adds to early and late signals, about.
  struct Delay {
    TimingModel::Buffer cell;
    double early = 0.0, late = 0.0;      ///< ps.
    double area = 0.0;                   ///< um^2.
  };
  std::vector<Delay> delays;            ///< Smallest first. Only with hold checks.

  bool usable(Id master) const;         ///< In the LEF and the Liberty files, and not in dont_use.
  double area_of(Id master) const;      ///< um^2.
  /// The nearest place outside of macros and blockages.
  Point free_spot(Point p) const;
  std::vector<std::uint8_t> allowed;    ///< usable(), per master.
  std::vector<Rect> obstacles;
  Id fresh = 0;                         ///< Number for the next new name.
};

class OptOperation {
 public:
  virtual ~OptOperation() = default;
  /// true: makes timing better at some cost. false: saves area or tracks and must not make timing worse.
  virtual bool for_timing() const = 0;
  /// It repairs hold: for_timing() is true, and setup must not get worse.
  virtual bool for_hold() const { return false; }
  /// It does nothing without hold checks.
  virtual bool needs_hold() const { return for_hold(); }
  /// Before targets(), each time.
  virtual void begin_round(OptContext& /*c*/) {}
  /// Cells or nets worth a look.
  virtual std::vector<Id> targets(const OptContext& c) const = 0;
  virtual bool targets_nets() const = 0;   ///< false: cells.
  /// The best change for a target; false: none. Called from many threads.
  virtual bool evaluate(const OptContext& c, Id target, OptChange& best) const = 0;
  /// Last check before a change joins the batch, best score first, one at a
  /// time: for what changes share besides nets, such as routing tracks.
  virtual bool reserve(OptContext& /*c*/, const OptChange& /*change*/) { return true; }
  /// Before that: would it do the same work as a change that is in the batch? It gets another chance in the next one.
  virtual bool must_wait(const OptContext& /*c*/, const OptChange& /*change*/) const { return false; }
  virtual void begin_batch(OptContext& /*c*/) {}
  /// It reads OptContext::usage.
  virtual bool needs_usage() const { return false; }
  virtual void apply(OptContext& c, const OptChange& change) = 0;
  /// For the log, after the operation. May be empty.
  virtual std::string note() const { return {}; }
};

using OptOperationFactory = std::function<std::unique_ptr<OptOperation>()>;
void register_opt_operation(std::string name, std::string help, OptOperationFactory make);
struct OptOperationInfo {
  std::string name, help;
};
std::vector<OptOperationInfo> opt_operations();

struct OptStepReport {
  std::string name;
  std::size_t targets = 0;     ///< Looked at in the first round.
  std::size_t changes = 0;     ///< Kept.
  std::size_t undone = 0;      ///< Tried and taken back.
  int batches = 0;
  TimingSummary before, after;
  TimingSummary hold_before, hold_after;   ///< No endpoints: no hold checks.
  double area = 0.0;           ///< Growth, um^2.
  double wire = 0.0;           ///< Growth of the estimated wires by its changes, um.
  double seconds = 0.0;
  double evaluate_seconds = 0.0, timing_seconds = 0.0;
  std::string note;
};

struct OptResult {
  bool ran = false;
  std::string why_not;         ///< When it did not.
  std::vector<OptStepReport> steps;
  TimingSummary before, after;
  TimingSummary hold_before, hold_after;
  double cell_area = 0.0, area = 0.0;  ///< Of the std cells before, and what was added.
  std::size_t buffers_added = 0, buffers_removed = 0, cells_resized = 0, nets_on_layers = 0;
  bool cancelled = false;
  double seconds = 0.0;
};

/// Runs options.steps. Throws std::invalid_argument for a step that is not there.
/// Turns on the design's change tracking. The design is legal afterwards only
/// if a place step comes last.
OptResult optimize(Design& design, const OptOptions& options, const OptHooks& hooks, RunControl* ctl = nullptr);

/// Delay per um on the pairs of neighboring layers [lo, hi] with these buffers, fastest first.
std::vector<LayerGroup> layer_groups(const Design& design, const TimingModel& model, std::span<const OptContext::Buffer> buffers, int lo, int hi);

}  // namespace hermes
