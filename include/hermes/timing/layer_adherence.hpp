#pragma once

// How well the routes of nets with a range of layers (Net::min_layer,
// max_layer) keep to it: for the net, from its driver on, and on the way to
// each sink. And what the loss costs in delay, with a timing engine that has a
// TimingModel. Reads routes through WireSource and timing through StaEngine only.

#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

/// Wire that is not on the layers is one of two things. Access: near a pin
/// (closer than the climb), which it cannot avoid, or in a direction that the
/// range has no layer for. Lost: all the rest. Lengths in um, delays in ps.
struct NetAdherence {
  static constexpr double kNever = std::numeric_limits<double>::infinity();

  struct Path {
    Id sink = kInvalidId;           ///< Pin.
    double length = 0.0;            ///< From the driver, along the wire.
    double direct = 0.0;            ///< |dx| + |dy|.
    double kept = 0.0, lost = 0.0;  ///< Of the length; the rest is access.
    double first_loss = kNever;     ///< Distance from the driver.
    double slack = kNever;          ///< kNever: not known or no constraint.
    double delay_lost = 0.0;        ///< Against the same path with what is lost on the layers; driver and wire.
    double share() const { return kept + lost > 0 ? kept / (kept + lost) : 1.0; }
  };

  Id net = kInvalidId;
  int lo = -1, hi = -1;             ///< The range.
  bool user = false;                ///< From the user, not from hermes.
  bool timed = false;               ///< delay_lost is known.
  double length = 0.0, kept = 0.0, lost = 0.0;  ///< Of all its wire.
  double from_driver = 0.0;         ///< Kept wire that the signal reaches before any loss.
  double first_loss = kNever;       ///< The nearest to the driver.
  double slack = kNever;            ///< Of the net.
  std::vector<Path> paths;          ///< Per sink, by pin id.
  int worst = -1;                   ///< The path that loses the most delay (without timing: wire).

  double access() const { return length - kept - lost; }
  double share() const { return kept + lost > 0 ? kept / (kept + lost) : 1.0; }
  double driver_share() const { return kept + lost > 0 ? from_driver / (kept + lost) : 1.0; }
  double delay_lost() const { return worst >= 0 ? paths[static_cast<std::size_t>(worst)].delay_lost : 0.0; }
};

/// Measures one net at a time, from any thread. What it reads must outlive it;
/// `sta` may be null, and must be up to date.
class LayerAdherence {
 public:
  /// `climb`: um of wire around a pin that count as access.
  LayerAdherence(const Design& design, const WireSource& wires, const StaEngine* sta, double climb);
  /// False: the net has no layers or no routes that fit it.
  bool measure(Id net, NetAdherence& out) const;
  double climb() const { return climb_; }

 private:
  const Design& design_;
  const WireSource& wires_;
  const StaEngine* sta_;
  double climb_;
  std::vector<int> layer_;  // of a wire -> index into Design::routing_layers()
};

struct LayerAdherenceReport {
  struct Group {
    int lo = -1, hi = -1;
    bool user = false;
    std::size_t nets = 0, not_routed = 0;
    std::size_t below_90 = 0, below_50 = 0;    ///< Nets with a smaller share than that, in %.
    double kept = 0.0, lost = 0.0, access = 0.0, from_driver = 0.0;  ///< um.
    double share() const { return kept + lost > 0 ? kept / (kept + lost) : 1.0; }
    double driver_share() const { return kept + lost > 0 ? from_driver / (kept + lost) : 1.0; }
  };
  std::vector<Group> groups;
  std::vector<NetAdherence> nets;   ///< All measured, the largest delay (else wire) lost first.
  bool timed = false;
  double climb = 0.0;
};
LayerAdherenceReport layer_adherence(const Design& design, const LayerAdherence& meter);

/// Summary, and a line for each of the `count` worst nets that lost something.
std::string layer_adherence_text(const Design& design, const LayerAdherenceReport& r, std::size_t count = 20);
/// All sinks of a net.
std::string layer_adherence_text(const Design& design, const NetAdherence& n);

}  // namespace hermes
