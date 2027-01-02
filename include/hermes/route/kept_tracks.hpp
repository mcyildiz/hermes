#pragma once

// What wires that stay where they are (wire_kept()) mean for estimates made
// without routes, as placement needs them: the tracks they take, and which
// wires their nets still need.
//
// A net with such wires has no estimated route of its own. What counts for it
// instead is the metal there is, each place once however many shapes lie on
// it, and a wire to every pin that is in none of the GCells the metal is in.
//
// Made once for a grid: kept wires do not move while cells are placed.

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/place/congestion.hpp"
#include "hermes/route/route_graph.hpp"
#include "hermes/route/wire_status.hpp"

namespace hermes {

class KeptTracks {
 public:
  /// Of the nets in the design. Only wires on routable layers of `stack` take tracks.
  KeptTracks(const Design& d, const StoredWires& wires, const LayerStack& stack, const BinGrid& grid);

  /// No net has a kept wire.
  bool empty() const { return nets_.empty(); }
  const BinGrid& grid() const { return grid_; }
  bool has(Id net) const { return static_cast<std::size_t>(net) < flag_.size() && flag_[static_cast<std::size_t>(net)] != 0; }
  /// Are they in more than one GCell? Then the net has its way across GCell
  /// borders, and is not counted among those that still need a track.
  bool crosses(Id net) const { return static_cast<std::size_t>(net) < flag_.size() && flag_[static_cast<std::size_t>(net)] == kCrosses; }
  /// The GCells (RouteGraph::node()) with kept wires of a net, sorted.
  std::span<const int> nodes(Id net) const;

  /// Takes their tracks off the capacities of a graph on the same grid without routes.
  void take_from(RouteGraph& g) const;
  /// Adds them to the demand of a map on the same grid; `tracks`: it counts
  /// tracks (GlobalRouter::make_map()), else wire length.
  void add_to(CongestionMap& map, bool tracks) const;
  /// For estimate_rudy(): these nets are left out, and the boxes of the wires
  /// that they need with the cells where they are now come in.
  RudyNets still_needed(const Design& d) const;

  std::size_t memory_bytes() const;

 private:
  enum Flag : std::uint8_t { kNone, kInside, kCrosses };
  void open_boxes(const Design& d, std::size_t i, std::vector<Rect>& out) const;

  BinGrid grid_;
  std::vector<std::uint8_t> flag_;    // per net of the design: Flag
  std::vector<Id> nets_;              // those with kept wires, ascending
  std::vector<std::size_t> begin_;    // of each, in node_
  std::vector<int> node_;
  std::vector<Rect> gaps_;            // between kept wires of one net that are not connected
  /// [layer][GCell]: nets that cross its border to the right, or to the top. Empty: none.
  std::vector<std::vector<std::int32_t>> right_, up_;
  std::vector<std::int64_t> len_h_, len_v_;  // per GCell, DBU: on layers of each direction
};

}  // namespace hermes
