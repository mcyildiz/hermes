#pragma once

// Static timing analysis with Liberty cells and SDC constraints
// (sta.user.engine = graph).
//
// Delays. Cells: NLDM tables, at the effective capacitance of the net (the
// wire hides part of the far load from a fast driver). Wires: a Steiner tree
// over the pins, or the global routes (set_wires()), with the resistance and
// capacitance of wire_rc or the LEF. The delay to each sink is that of an RC
// stage with the net's Elmore time constant, driven by the driver's edge.
//
// Graph. One step per net: from the inputs of the cell that drives it to its
// sinks. Nets are sorted by level and the nets of a level run in parallel;
// results do not depend on the thread count. Slew is one value per pin and
// edge, the worst one. Arrival and required times are kept per group of start
// points: two starts are in one group if no constraint tells them apart but
// for a constant. Most designs need one or two groups.
//
// Clocks are ideal: every register gets its edge at the clock's latency. The
// nets of a clock get no delays. Inferred clock gating checks and arrival of
// a clock as data are not looked at. Latches do not borrow: data must arrive
// before the latch opens (slack is never too good because of it).
//
// Changes. Attached to a design that tracks its changes, update() computes
// again only the wires that changed and what depends on them, as far as
// results differ. The outcome is bit for bit that of a full update.

#include <memory>

#include "hermes/timing/liberty.hpp"
#include "hermes/timing/sdc.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

class GraphSta final : public StaEngine {
 public:
  /// Reads the Liberty files. Throws std::runtime_error if options are
  /// missing or a file cannot be read. The SDC is read with the first design.
  explicit GraphSta(const TimingOptions& o);
  /// With a library that is there already (o.liberty is not used), and the
  /// text of an SDC file instead of o.sdc.
  GraphSta(const TimingOptions& o, std::shared_ptr<const TimingLibrary> lib, std::string sdc_text);
  ~GraphSta() override;
  GraphSta(const GraphSta&) = delete;
  GraphSta& operator=(const GraphSta&) = delete;

  void update(const Design& design) override;
  double wns() const override { return summary().wns; }
  double tns() const override { return summary().tns; }
  /// 1 for the worst negative slack, 0 for nets that meet their constraint.
  double net_criticality(Id net) const override;
  TimingSummary summary(bool hold = false) const override;
  double pin_slack(Id pin, bool hold = false) const override;
  double net_slack(Id net, bool hold = false) const override;
  std::vector<TimingPath> worst_paths(const Design& design, std::size_t count) const override;
  void set_wires(const WireSource* wires) override;
  const TimingModel* model() const override;
  void attach(Design& design) override;
  void detach() override;
  std::string description() const override;
  std::size_t memory_bytes() const override;

  // --- For reports and tests ------------------------------------------------------
  /// Slew (ps, 10% to 90%) and arrival at a pin; NaN if no signal gets there.
  double pin_slew(Id pin, bool rise) const;
  double pin_arrival(Id pin, bool rise) const;
  const Sdc& constraints() const;
  /// What the last update() did.
  struct UpdateStats {
    bool rebuilt = false, full = false;
    std::size_t nets = 0;        ///< Nets whose delays were computed.
    std::size_t groups = 0, levels = 0;
  };
  UpdateStats last_update() const;

 private:
  struct State;
  std::unique_ptr<State> st_;
};

}  // namespace hermes
