#pragma once

// What an optimizer may ask a timing engine besides slacks: which library
// cells do the same, and what a net or a gate would be like after a change.
// An engine that can answer returns a TimingModel from StaEngine::model();
// optimization steps use nothing else, so any engine with a model will do.
//
// Everything here reads the state of the last StaEngine::update() and may be
// called from many threads until the next one. Pins and nets are those of the
// design as it was then; asking about a change does not change anything.
//
// Units: ps, fF, kohm. Pairs are [falling edge, rising edge].
// Times come per group of paths that share their constraints: [group * 2 + edge],
// timing_values() of them. A model is about setup (late times); the one that
// hold() returns answers the same questions with early times and hold slacks.

#include <array>
#include <limits>
#include <span>
#include <vector>

#include "hermes/core/types.hpp"

namespace hermes {

/// The net as its driver sees it: c_near - r - c_far, [edge: 0 falling, 1 rising].
struct DriverLoad {
  float c_near[2] = {}, c_far[2] = {}, r[2] = {};
  float total(int e) const { return c_near[e] + c_far[e]; }
  /// The capacitance that takes the same charge until the output is halfway,
  /// for an edge with this slew.
  float effective(int e, float slew) const;
  /// Does the wire hide so much of the load that effective() matters?
  bool resistive(int e, float slew) const { return r[e] * c_far[e] > 0.01f * slew; }
  /// Slew at the driver, given that of the cell for effective() and total().
  /// The far capacitance keeps drawing current after the first half of the
  /// edge, so the second half is slower than with effective() alone.
  float driver_slew(int e, float at_effective, float at_total) const;
};

/// A signal at a pin: slew (10% to 90%, < 0: no such edge) and arrival times.
struct Signal {
  std::array<float, 2> slew{-1.0f, -1.0f};
  std::vector<float> arrival;
};

class TimingModel {
 public:
  virtual ~TimingModel() = default;

  /// The same for hold: earliest times, slack against the hold checks. Null:
  /// the engine does not look at hold.
  virtual const TimingModel* hold() const { return nullptr; }

  // --- Library cells, by Design::master_names() id ---------------------------------
  /// Cells that do the same with the same pins, itself included, from the
  /// weakest to the strongest. Empty: not known.
  virtual std::span<const Id> alternatives(Id master) const = 0;
  /// The library asks not to pick this cell.
  virtual bool dont_use(Id master) const = 0;
  /// Largest load an output of the cell may have.
  virtual float max_load(Id master) const = 0;
  /// Resistance the cell drives its output with, about.
  virtual float drive_resistance(Id master) const = 0;
  struct Buffer {
    Id master = kInvalidId;
    Id in = kInvalidId, out = kInvalidId;  ///< Design::pin_names() ids.
    std::array<float, 2> cap{};            ///< Of the input.
    float resistance = 0.0f;
  };
  /// From the weakest to the strongest.
  virtual std::span<const Buffer> buffers() const = 0;

  // --- The design as it is ------------------------------------------------------------
  virtual std::size_t timing_values() const = 0;
  virtual double shortest_period() const = 0;  ///< Of the clocks, 0 without any.
  /// The pin that drives a net, if the net has times: no clock, no constant.
  virtual Id driver(Id net) const = 0;
  /// Is the net part of a clock?
  virtual bool on_clock(Id /*net*/) const { return false; }
  /// Input capacitance of a pin, or what it would be if its cell were `master`.
  virtual std::array<float, 2> pin_cap(Id pin, Id master = kInvalidId) const = 0;
  virtual Signal signal(Id pin) const = 0;
  /// Adds the nets that a net reaches through one gate, and those that reach
  /// it. Not through registers. A net can come more than once.
  virtual void next_nets(Id /*net*/, std::vector<Id>& /*out*/) const {}
  virtual void previous_nets(Id /*net*/, std::vector<Id>& /*out*/) const {}
  /// Per pin: about how many endpoints with a slack below `below` are helped
  /// by a change of the slack there. 1 for such an endpoint. In front of a
  /// gate it is that behind it, divided by the inputs that are too slow (for
  /// hold: too fast), as all of them have to change. Empty: not known.
  virtual void endpoints_behind(double /*below*/, std::vector<float>& weight) const { weight.clear(); }

  // --- What if --------------------------------------------------------------------------
  /// Wires. Without a range of layers: as for any net.
  struct WireClass {
    double res = 0.0, cap = 0.0;   ///< Per um.
    double pin_res = 0.0;          ///< From a pin up to the wires.
  };
  virtual WireClass wire_class(int min_layer = -1, int max_layer = -1) const = 0;
  struct NetPin {
    Point at;
    std::array<float, 2> cap{};
  };
  struct Wires {
    DriverLoad load;
    std::vector<float> tau;        ///< Time constants to pins[1..]: [(i - 1) * 2 + edge].
    double length = 0.0;           ///< um.
  };
  /// A net with these pins, pins[0] is the driver. Estimated with a Steiner tree.
  virtual void wires(std::span<const NetPin> pins, const WireClass& w, Wires& out) const = 0;
  /// A signal that a pin would have instead of the one in the design.
  struct Changed {
    Id pin;
    const Signal* signal;
  };
  /// The signal at an output or top-level input of the design, driving this
  /// load. `master`: its cell were this one of alternatives(). False: no signal.
  virtual bool drive(Id driver, Id master, std::span<const Changed> changed, const DriverLoad& load, Signal& out) const = 0;
  virtual bool drive(const Buffer& buffer, const Signal& in, const DriverLoad& load, Signal& out) const = 0;
  /// From the driver of a net to a sink with this time constant.
  virtual void at_sink(const Signal& driver, const float* tau, Signal& out) const = 0;
  /// Slack of the paths through a sink if it had this signal. Counts what
  /// another slew does to the delay of the cell behind it, not further.
  /// `master`: with the checks of this one of alternatives() at the sink.
  virtual float slack(Id sink, const Signal& s, Id master = kInvalidId) const = 0;
  /// What this signal does to other paths: the slowest edge at an input of a
  /// gate gives the slew behind it, also for paths through another input. ps
  /// of slack below `target` they lose, about; 0 if nothing. Not counted for hold.
  virtual float harm(Id sink, const Signal& s, double target) const = 0;
};

}  // namespace hermes
