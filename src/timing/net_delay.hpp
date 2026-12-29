#pragma once

// Wires as RC trees, and what a driver and the sinks of a net see of them.
// Units: ps, fF, kohm, um.

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/timing/liberty.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

/// Resistance and capacitance of wires.
struct WireRc {
  double res = 0.0, cap = 0.0;     ///< Per um, for wires without a layer.
  double pin_res = 0.0;            ///< From a pin up to the wires.
  std::vector<double> layer_res, layer_cap;  ///< By index of Design::routing_layers(); < 0: not known.
  std::vector<double> via_res;     ///< Between layer i and i + 1.
  std::string source;              ///< For reports.
};
/// From the options, the file they name, or the LEF. Throws std::runtime_error if there is nothing.
WireRc read_wire_rc(const TimingOptions& o, const Design& design, const TimingLibrary& lib);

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

/// An RC tree under construction. Node 0 is the driver.
class RcTree {
 public:
  void clear() {
    adj_.clear();
    node_c_.clear();
  }
  int add_node() {
    node_c_.push_back({0.0f, 0.0f});
    return static_cast<int>(node_c_.size()) - 1;
  }
  int nodes() const { return static_cast<int>(node_c_.size()); }
  void add_cap(int n, float fall, float rise) {
    node_c_[static_cast<std::size_t>(n)][0] += fall;
    node_c_[static_cast<std::size_t>(n)][1] += rise;
  }
  void add_wire(int a, int b, float r, float c) {
    adj_.push_back({a, b, r});
    add_cap(a, c / 2, c / 2);
    add_cap(b, c / 2, c / 2);
  }
  /// Delays from the driver. False if a node is not connected to it. `root_res` sits before node 0.
  bool solve(float root_res, DriverLoad& load);
  float elmore(int n, int e) const { return elmore_[static_cast<std::size_t>(n)][static_cast<std::size_t>(e)]; }

 private:
  struct Edge {
    int a, b;
    float r;
  };
  std::vector<Edge> adj_;
  std::vector<std::array<float, 2>> node_c_, elmore_, down_;
  std::vector<int> begin_, list_, order_, parent_;
  std::vector<float> up_r_;
};

/// A pin of a net for the wire builders.
struct NetPin {
  Point at;
  float cap[2] = {0.0f, 0.0f};
};

/// Scratch memory of one thread.
struct NetScratch {
  RcTree tree;
  std::vector<NetPin> pins;        ///< pins[0] is the driver.
  std::vector<int> node;           ///< Node of each pin.
  std::vector<WireSegment> wires;
  std::vector<ViaShape> vias;
};

/// Load and the Elmore time constants of pins[1..] (elmore[i * 2 + edge])
/// for wires estimated with a Steiner tree.
void estimated_net(NetScratch& s, const WireRc& rc, double um_per_dbu, DriverLoad& load, std::vector<float>& elmore);
/// The same for s.wires and s.vias; `layer`: their layer index to that of
/// WireRc. False if they do not join all pins.
bool routed_net(NetScratch& s, const WireRc& rc, std::span<const int> layer, double um_per_dbu, DriverLoad& load, std::vector<float>& elmore);

/// Delay (50% to 50%) and slew behind an RC stage with time constant tau, for
/// an input edge with this slew.
struct StageDelay {
  float delay, slew;
};
StageDelay stage_delay(float tau, float slew);

}  // namespace hermes
