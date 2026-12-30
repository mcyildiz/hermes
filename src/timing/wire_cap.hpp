#pragma once

// The capacitance of a wire by what is around it: neighbors on its own layer
// and metal on the layers below and above. The numbers per layer and distance
// come from a file of extraction rules (OpenRCX format), how full the layers
// are from the router's congestion map (TrackFill).
//
// Before detailed routing nobody knows which track a neighbor is on. With a
// share u of the tracks taken, the nearest wire on a side is k tracks away
// with probability u (1 - u)^(k - 1); the capacitance is the mean over k. In
// the same way a layer below or above shields what lies behind it with
// probability u.

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/db/design.hpp"
#include "hermes/route/route_shapes.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

/// Extraction rules for the wire widths and pitches of a design.
class WireCapTables {
 public:
  WireCapTables() = default;
  /// Throws io::ParseError or std::runtime_error.
  WireCapTables(std::string_view text, const std::string& path, const Design& design);

  bool empty() const { return tables_.empty(); }
  /// Mean capacitance of a wire on a layer, fF per um. `fill`: share of the
  /// tracks taken on each layer, by index of Design::routing_layers(). < 0: no rules.
  float cap(int layer, std::span<const float> fill) const;

 private:
  static constexpr int kSteps = 32;       ///< Of the share of the own layer.
  static constexpr int kDepth = 3;        ///< Layers that count below and above.
  using Table = std::array<float, kSteps + 1>;
  /// Metal at `below` (-1: none, only the substrate) and `above` (layers: none); null: no rule.
  const Table* find(int layer, int below, int above) const;
  std::size_t at(int layer, int below, int above) const {
    const int n = layers_ + 1;
    return static_cast<std::size_t>((layer * n + below + 1) * n + above);
  }
  int layers_ = 0;
  std::vector<int> index_;                ///< at() to tables_, or -1.
  std::vector<Table> tables_;
};

/// Capacitance per um on each layer and GCell.
class WireCapMap {
 public:
  WireCapMap() = default;
  /// `layer`: of the wires' layers to that of Design::routing_layers().
  WireCapMap(const WireCapTables& tables, const TrackFill& fill, std::span<const int> layer);

  /// fF of a straight wire between two points on a layer of the wires; < 0: not known.
  double wire(int layer, Point a, Point b, double um_per_dbu) const;
  /// Mean per um of the wires that a layer has; < 0: not known.
  double mean(int layer) const { return layer >= 0 && static_cast<std::size_t>(layer) < mean_.size() ? mean_[static_cast<std::size_t>(layer)] : -1.0; }
  /// The same of all wires.
  double mean() const { return all_; }
  /// For a wire that is not routed yet, on any layer: its capacitance between
  /// two points over that of a mean wire. L shapes, both ways alike.
  double factor(Point a, Point b) const;
  std::size_t memory_bytes() const;

 private:
  static constexpr double kUnit = 1e-4;   ///< fF per um of a step of cap_.
  BinGrid grid_;
  std::vector<std::vector<std::uint16_t>> cap_;  ///< [layer of the wires][GCell]; empty: not known.
  std::vector<std::uint16_t> mix_;        ///< [GCell]: of the layers together, as its wires use them.
  std::vector<double> mean_;
  double all_ = -1.0;
  double along(const std::vector<std::uint16_t>& cap, bool horizontal, Point a, Point b) const;  ///< In kUnit * DBU.
};

}  // namespace hermes
