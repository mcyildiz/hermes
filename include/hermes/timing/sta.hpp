#pragma once

// What the flow knows about timing: one interface, StaEngine, and the option
// that picks the engine behind it. The placer, the flow steps, the console and
// the reports use nothing else, so timing can be turned off or done by
// any engine.
//
//   sta.user.engine = none     (default) no timing: the flow runs without it
//   sta.user.engine = wire     placeholder, delay = wire length (WireDelaySta)
//   sta.user.engine = graph    static timing with Liberty and SDC (graph_sta.hpp)
//
// Another engine is one class and one call at startup:
//
//   class MySta : public StaEngine { ... };
//   register_sta_engine("mine", "what it is",
//                       [](const TimingOptions& o) { return std::make_unique<MySta>(o); });
//
// and sta.user.engine = mine. Only update(), wns(), tns() and
// net_criticality() must be there; the rest has defaults that say "not known".

#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/route/route_shapes.hpp"

namespace hermes {

class TimingModel;  // hermes/timing/timing_model.hpp

/// Real wires for engines that look at them, e.g. those of the global router.
class WireSource {
 public:
  virtual ~WireSource() = default;
  /// Appends the wires and vias of a net. False: it has none (yet), the engine
  /// estimates them from the pins. Called from many threads at once.
  virtual bool net_wires(const Design& design, Id net, std::vector<WireSegment>& wires,
                         std::vector<ViaShape>& vias) const = 0;
  /// Name of the layer with the index that the wires use.
  virtual std::string_view layer_name(int layer) const = 0;
  /// What surrounds the wires, for the capacitance to their neighbors. It
  /// stays as it is until the next StaEngine::set_wires(). Null: not known.
  virtual std::shared_ptr<const TrackFill> track_fill() const { return nullptr; }
};

/// Slack of all endpoints together, ps. Negative slack is a violation.
struct TimingSummary {
  double wns = 0.0;                ///< Worst slack, 0 if none is negative.
  double tns = 0.0;                ///< Sum of the negative slacks of the endpoints.
  double worst_slack = std::numeric_limits<double>::infinity();  ///< Also if positive; infinity: no constrained endpoint.
  std::size_t endpoints = 0;       ///< Endpoints with a constraint.
  std::size_t violations = 0;      ///< Endpoints with negative slack.
};

/// A path, from the pin where the data starts to the endpoint. Times in ps.
struct TimingPath {
  struct Point {
    Id pin = kInvalidId;
    bool rise = false;
    double arrival = 0.0, slew = 0.0;
  };
  std::vector<Point> points;
  double slack = 0.0, required = 0.0;
};

/// Static timing analysis as the flow sees it.
///
/// The placer calls `update()` periodically during global placement, then
/// reads per-net criticality to re-weight nets. An engine keeps its state to
/// itself, never in the Design, and only reads the design.
class StaEngine {
 public:
  virtual ~StaEngine() = default;

  /// Brings all results up to date with the design as it is now. An attached
  /// engine may look only at what changed.
  virtual void update(const Design& design) = 0;

  /// Worst negative slack and total negative slack, in picoseconds.
  virtual double wns() const = 0;
  virtual double tns() const = 0;

  /// Per-net criticality in [0, 1]; 1 = on the worst path.
  virtual double net_criticality(Id net) const = 0;

  // --- Optional -----------------------------------------------------------------
  /// Setup (`hold` = false) or hold slack of all endpoints.
  virtual TimingSummary summary(bool hold = false) const {
    TimingSummary s;
    if (!hold) s.wns = wns(), s.tns = tns();
    return s;
  }
  /// Worst setup (or hold) slack of the paths through a pin or net, ps; infinity: not known or not constrained.
  virtual double pin_slack(Id /*pin*/, bool /*hold*/ = false) const { return std::numeric_limits<double>::infinity(); }
  virtual double net_slack(Id /*net*/, bool /*hold*/ = false) const { return std::numeric_limits<double>::infinity(); }
  /// The worst path of each of the `count` worst endpoints, worst first.
  virtual std::vector<TimingPath> worst_paths(const Design& /*design*/, std::size_t /*count*/) const { return {}; }
  /// Wires to use from the next update() on; null: estimate them from the pin
  /// locations. The source must outlive its use.
  virtual void set_wires(const WireSource* /*wires*/) {}
  /// What cells and nets would do after a change, for optimization; null: the
  /// engine cannot say. Valid between update() and the next change.
  virtual const TimingModel* model() const { return nullptr; }
  /// Follows the changes the design reports on flush() (turn its tracking on),
  /// so that update() costs little after a small change. The design must
  /// outlive the engine or detach().
  virtual void attach(Design& /*design*/) {}
  virtual void detach() {}
  /// One line about the model, for reports.
  virtual std::string description() const { return {}; }
  /// Heap memory held, 0 if not known.
  virtual std::size_t memory_bytes() const { return 0; }
};

/// Timing settings (option area "sta").
struct TimingOptions {
  std::string engine = "none";
  // Engine "wire".
  double clock_period_ps = 1000.0;
  double wire_delay_ps_per_dbu = 0.001;
  // Engine "graph" (and others that read these files).
  std::vector<std::string> liberty;  ///< .lib or .lib.gz; '*' and '?' allowed in the file name.
  std::string sdc;
  std::string wire_rc;               ///< Tcl file with set_layer_rc / set_wire_rc lines.
  double wire_res_kohm_per_um = 0.0; ///< > 0: instead of the values in wire_rc or the LEF.
  double wire_cap_ff_per_um = 0.0;
  std::string extraction_rules;      ///< OpenRCX rules file: capacitance by the distance to other wires.
  bool coupling = true;              ///< With extraction_rules: routed wires get the capacitance that fits how full the tracks around them are.
  bool routed_wires = true;          ///< Use the global routes where there are any.
  bool hold = false;                 ///< Hold checks as well.
  // Any engine.
  int report_paths = 1;              ///< Worst paths that the timing step reports.
  double incremental_share = 0.1;    ///< Up to this share of changed nets, only what depends on them is computed again.

  bool operator==(const TimingOptions&) const = default;
};

/// Makes an engine from its options. Throws std::runtime_error if it cannot
/// work, e.g. without its files.
using StaFactory = std::function<std::unique_ptr<StaEngine>(const TimingOptions&)>;
/// Adds (or replaces) an engine. Not while a step runs.
void register_sta_engine(std::string name, std::string help, StaFactory make);
struct StaEngineInfo {
  std::string name, help;
};
std::vector<StaEngineInfo> sta_engines();
/// The engine that o.engine names; null for "none". Throws std::runtime_error for an unknown name.
std::unique_ptr<StaEngine> make_sta_engine(const TimingOptions& o);

/// Simple placeholder model: delay proportional to net HPWL, every net its own
/// path within a single clock period. Needs no files.
class WireDelaySta final : public StaEngine {
 public:
  /// `ps_per_dbu`: wire delay per database unit of HPWL.
  WireDelaySta(double clock_period_ps, double ps_per_dbu)
      : period_ps_(clock_period_ps), ps_per_dbu_(ps_per_dbu) {}

  void update(const Design& design) override;
  double wns() const override { return wns_; }
  double tns() const override { return tns_; }
  double net_criticality(Id net) const override;
  std::string description() const override;

 private:
  double period_ps_;
  double ps_per_dbu_;
  double wns_ = 0.0;
  double tns_ = 0.0;
  std::vector<double> criticality_;
};

}  // namespace hermes
