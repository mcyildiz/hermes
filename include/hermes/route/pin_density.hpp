#pragma once

// Spots where no routing can avoid overflow, because too many nets start there.
//
// A net with one pin inside a window of GCells and one outside must cross the
// window's border at least once. With more such nets than the border has
// tracks, the excess overflows whatever the routes are: only moving cells
// helps. Tested for all windows of 1x1 to max_size x max_size GCells, so dense
// spots that need another shape or size to be proven are missed.
//
// Vias: without routes, a GCell on its own (1x1) also pays for the vias. Its
// nets fill the layers from the bottom up, and each net that goes higher takes
// part of a track (RouteGraph::stack_tracks()) on every layer it passes, so
// fewer of the other nets fit there. In larger windows a net may climb where no track of
// the border is lost, so nothing is taken off there. DenseSpots::no_via_room:
// GCells where the vias themselves do not fit side by side. The router does
// not see that as overflow; the detailed router would.

#include <cstddef>
#include <functional>
#include <vector>

#include "hermes/route/route_graph.hpp"

namespace hermes {

struct DenseSpot {
  int x = 0, y = 0, size = 1;  ///< GCells [x, x + size) x [y, y + size).
  Rect area;                   ///< The same in DBU.
  int nets = 0;                ///< Nets that must leave.
  double tracks = 0.0;         ///< Tracks across the border, less what the vias take: the nets that can leave.
  double excess() const { return nets - tracks; }
};

struct DenseSpots {
  /// All windows with an excess, the largest excess first. They overlap: a
  /// dense GCell is usually in several.
  std::vector<DenseSpot> spots;
  /// Overflow that every routing has at least: the sum over windows that
  /// share no border edge.
  double overflow = 0.0;
  /// GCells with more nets than can leave if their vias need room, too, most
  /// excess first (tracks: how many can), and the sum of what is not in the
  /// excess on tracks alone.
  std::vector<DenseSpot> no_via_room;
  double via_excess = 0.0;
};

/// The pin GCells (RouteGraph::node()) of a net, sorted, each once.
using NetPinNodes = std::function<void(Id, std::vector<int>&)>;

struct DenseSpotOptions {
  int max_size = 4;
  /// Only windows of 1, 2, 3, 4, 6, 8, 12, 16, ... GCells, at steps of a quarter of their
  /// size: makes large max_size affordable.
  bool coarse = false;
  /// Share of the tracks that counts as usable (DenseSpot::tracks). Below 1 it
  /// also finds windows that could be routed only if nearly nothing else
  /// crossed their border; the excess is then no proof of overflow.
  double usable = 1.0;
  /// If not empty: only windows whose place and size are within a quarter of
  /// the size of one of these. Finds the provable spots among large windows:
  /// a coarse search with usable < 1 first, then the windows near what it
  /// found, at steps of 1/16 of their size (from 32 GCells: 2).
  std::vector<DenseSpot> near;
  /// The graph holds routes that connect all nets: windows where they fit are skipped early.
  bool routed = false;
  /// Count vias. Not if the graph has a routing's vias: its capacities know them then.
  bool vias = true;
  /// Takes the GCells out of a net's sorted pin GCells where it needs no
  /// track, such as pins joined directly (ShortWires). Called from several threads at once.
  NetPinNodes drop;
};

/// `pins` is called from several threads at once.
/// `high`: [layer][GCell] pins on that layer or above (empty: none), whose
/// nets need no via through it.
DenseSpots find_dense_spots(const RouteGraph& g, std::size_t num_nets, const NetPinNodes& pins, const DenseSpotOptions& o = {},
                            const std::vector<std::vector<int>>& high = {});

/// With the cells where they are now. The capacities are the graph's: without
/// routes, they do not know the tracks that short wires take and only some of
/// those for vias, so fewer spots are found than after routing.
DenseSpots find_dense_spots(const Design& d, const RouteGraph& g, const DenseSpotOptions& o = {});

/// Calls f(edge, inner) for the edges across a window's border; inner: its
/// end inside the window.
template <class F>
void for_each_border_edge(const RouteGraph& g, int x, int y, int k, F&& f) {
  for (int i = 0; i < k; ++i) {
    if (x > 0) f(g.h_edge(x - 1, y + i), g.node(x, y + i));
    if (x + k < g.nx()) f(g.h_edge(x + k - 1, y + i), g.node(x + k - 1, y + i));
    if (y > 0) f(g.v_edge(x + i, y - 1), g.node(x + i, y));
    if (y + k < g.ny()) f(g.v_edge(x + i, y + k - 1), g.node(x + i, y + k - 1));
  }
}

}  // namespace hermes
