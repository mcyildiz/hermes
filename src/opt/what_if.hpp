#pragma once

// A net after a change, evaluated against the frozen timing: shared by the operations.

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>
#include <utility>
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

  /// `hold`: with the input capacitances for early signals.
  bool read(const OptContext& c, Id net, bool hold = false) {
    const Design& d = c.design;
    const TimingModel& m = hold ? *c.hold : *c.model;
    pins.clear();
    at.clear();
    const Id drv = c.model->driver(net);
    if (drv == kInvalidId) return false;
    pins.push_back(drv);
    at.push_back({pin_location(d, drv), {}});
    for (Id p : d.net_pins(net))
      if (p != drv) {
        pins.push_back(p);
        at.push_back({pin_location(d, p), m.pin_cap(p)});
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

inline const TimingModel::Buffer* buffer_of(const TimingModel& m, Id master) {
  for (const TimingModel::Buffer& b : m.buffers())
    if (b.master == master) return &b;
  return nullptr;
}

/// The net with these buffers in it, by the tables: each(i, signal) for pins
/// 1.. of `net`. False: a buffer has too much load, or nothing to drive.
template <class Fn>
bool buffered_net(const TimingModel& m, const NetPins& net, const TimingModel::WireClass& cls, const std::vector<NewBuffer>& bufs, double& length, Fn&& each) {
  // Who drives each sink: index into bufs + 1.
  std::vector<int> by(net.pins.size(), 0);
  std::vector<std::pair<Id, int>> moved;
  for (std::size_t b = 0; b < bufs.size(); ++b)
    for (Id p : bufs[b].sinks) moved.push_back({p, static_cast<int>(b) + 1});
  std::sort(moved.begin(), moved.end());
  for (std::size_t i = 1; i < net.pins.size(); ++i) {
    const auto it = std::lower_bound(moved.begin(), moved.end(), std::pair{net.pins[i], 0});
    if (it != moved.end() && it->first == net.pins[i]) by[i] = it->second;
  }
  std::vector<Signal> in(bufs.size());
  std::vector<TimingModel::NetPin> at;
  std::vector<int> what;  // sink index, or -1 - buffer
  TimingModel::Wires w;
  Signal drv, s;
  length = 0.0;
  for (std::size_t k = 0; k <= bufs.size(); ++k) {
    const TimingModel::Buffer* cell = nullptr;
    at.clear();
    what.clear();
    if (k == 0) {
      at.push_back(net.at[0]);
    } else {
      cell = buffer_of(m, bufs[k - 1].master);
      if (!cell) return false;
      at.push_back({bufs[k - 1].at, {}});
    }
    for (std::size_t i = 1; i < net.pins.size(); ++i)
      if (by[i] == static_cast<int>(k)) at.push_back(net.at[i]), what.push_back(static_cast<int>(i));
    for (std::size_t b = k; b < bufs.size(); ++b)
      if (bufs[b].parent + 1 == static_cast<int>(k)) {
        if (const auto* x = buffer_of(m, bufs[b].master)) at.push_back({bufs[b].at, x->cap});
        else return false;
        what.push_back(-1 - static_cast<int>(b));
      }
    if (what.empty()) return false;
    m.wires(at, cls, w);
    length += w.length;
    if (cell && std::max(w.load.total(0), w.load.total(1)) > m.max_load(cell->master)) return false;
    if (!(cell ? m.drive(*cell, in[k - 1], w.load, drv) : m.drive(net.pins[0], kInvalidId, {}, w.load, drv))) return false;
    for (std::size_t i = 0; i < what.size(); ++i) {
      m.at_sink(drv, &w.tau[i * 2], s);
      if (what[i] >= 0) each(static_cast<std::size_t>(what[i]), s);
      else in[static_cast<std::size_t>(-1 - what[i])] = s;
    }
  }
  return true;
}

/// Names of the cells of fix_hold.
inline constexpr std::string_view kHoldCell = "opt_hold_";
/// Puts buffers into a net. Cells are named `cell` and a number.
void insert_buffers(OptContext& c, Id net, const std::vector<NewBuffer>& buffers, std::string_view cell);

/// A change that is for something else must not take hold slack below the
/// target. `real`: see target_for(). slacks(target) gives those before and after.
template <class Fn>
bool hold_allows(const OptContext& c, double real, Fn&& slacks) {
  std::pair<Slacks, Slacks> s = slacks(c.options.hold_slack);
  const double off = static_cast<double>(s.first.worst) - real;
  if (std::isfinite(off) && off > 0.05) s = slacks(c.options.hold_slack + off);
  return s.second.negative >= s.first.negative - 1e-3;
}

void register_sizing();
void register_buffering();
void register_hold();
void register_layers();

}  // namespace hermes::opt
