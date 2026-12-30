#pragma once

// A net after a change, evaluated against the frozen timing: shared by the operations.

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "hermes/db/geometry.hpp"
#include "hermes/opt/optimizer.hpp"

namespace hermes::opt {

/// The slacks of a set of sinks as one figure of merit.
struct Slacks {
  double negative = 0.0;     ///< Sum of what they miss the target by, <= 0.
  float worst = std::numeric_limits<float>::infinity();
  void add(float slack, double target) {
    worst = std::min(worst, slack);
    negative += std::min(0.0, static_cast<double>(slack) - target);
  }
  /// A sink with this signal, and what that does to paths through other pins of its cell.
  void add(const TimingModel& m, Id sink, const Signal& s, double target, Id master = kInvalidId) {
    add(m.slack(sink, s, master), target);
    negative -= m.harm(sink, s, target);
  }
};

inline std::size_t idx(Id i) { return static_cast<std::size_t>(i); }

/// Pins of a net for TimingModel::wires(), driver first.
struct NetPins {
  std::vector<Id> pins;
  std::vector<TimingModel::NetPin> at;

  bool read(const OptContext& c, Id net) {
    const Design& d = c.design;
    pins.clear();
    at.clear();
    const Id drv = c.model->driver(net);
    if (drv == kInvalidId) return false;
    pins.push_back(drv);
    at.push_back({pin_location(d, drv), {}});
    for (Id p : d.net_pins(net))
      if (p != drv) {
        pins.push_back(p);
        at.push_back({pin_location(d, p), c.model->pin_cap(p)});
      }
    return true;
  }
  std::size_t sinks() const { return pins.size() - 1; }
};

inline TimingModel::WireClass wires_of(const OptContext& c, Id net) {
  const Net& n = c.design.nets()[idx(net)];
  return c.model->wire_class(n.min_layer, n.max_layer);
}

/// Slacks of the sinks of a net with this signal at its driver.
inline Slacks sinks_of(const TimingModel& m, const NetPins& net, const TimingModel::Wires& w, const Signal& at_driver, double target) {
  thread_local Signal s;
  Slacks r;
  for (std::size_t i = 1; i < net.pins.size(); ++i) {
    m.at_sink(at_driver, &w.tau[(i - 1) * 2], s);
    r.add(m, net.pins[i], s, target);
  }
  return r;
}

/// Changes are computed with estimated wires. Where the routed ones are slower,
/// the target for the estimates is higher by that much; else an operation sees
/// nothing to repair there. `real`: the worst slack of the same pins.
inline double target_for(const OptContext& c, float estimated, double real) {
  const double off = static_cast<double>(estimated) - real;
  return c.options.target_slack + (std::isfinite(off) && off > 0.05 ? off : 0.0);
}

/// The net as it is, with estimated wires: what changes are compared to.
inline bool as_it_is(const OptContext& c, const NetPins& net, const TimingModel::WireClass& cls, TimingModel::Wires& w, Signal& drv, Slacks& s) {
  c.model->wires(net.at, cls, w);
  if (!c.model->drive(net.pins[0], kInvalidId, {}, w.load, drv)) return false;
  s = sinks_of(*c.model, net, w, drv, c.options.target_slack);
  return true;
}

/// May a change that saves something take the slack from `was` to `is`?
inline bool affordable(const OptOptions& o, const Slacks& was, const Slacks& is) {
  if (!(was.worst < std::numeric_limits<float>::infinity())) return false;
  if (is.negative < was.negative - 1e-3) return false;
  if (is.worst >= was.worst) return true;
  const double floor = o.target_slack + o.keep_slack;
  return is.worst >= floor && was.worst - is.worst <= o.spend_slack * (was.worst - floor);
}

void register_sizing();
void register_buffering();
void register_layers();

}  // namespace hermes::opt
