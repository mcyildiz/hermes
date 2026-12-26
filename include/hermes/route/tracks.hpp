#pragma once

// Routing tracks: where wires may run. The input's tracks (DEF TRACKS) where
// it has them. Otherwise one every pitch: with a LEF from the layer's OFFSET
// (relative to the design's origin; half a pitch if not given), else from half
// a pitch inside the die's lower left corner. An assumed pitch can be
// fractional (rows of 12 units: 1.33); each track is then rounded to the
// nearest whole unit, so on average there are as many as the capacity says.

#include <algorithm>
#include <cstdint>
#include <span>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/route/route_usage.hpp"

namespace hermes {

/// `count` lines at start + k * step, k >= 0, rounded to whole units.
struct TrackLines {
  std::int32_t layer = 0;  ///< Index into the LayerStack.
  LayerDir dir = LayerDir::Horizontal;
  double start = 0, step = 0;
  std::int64_t count = 0;
};

/// Appends the tracks of layer `l` for wires in direction `dir`, inside the
/// die. False if they come from the pitch and not from the input.
bool track_lines(const Design& d, const LayerStack& stack, int l, LayerDir dir, std::vector<TrackLines>& out);

/// The tracks of one layer and direction, for snapping.
class TrackAxis {
 public:
  TrackAxis() = default;
  /// `extend`: the lines go on past the first and last one.
  TrackAxis(std::span<const TrackLines> lines, bool extend);
  /// The track nearest to v. v itself if there are none.
  Dbu nearest(Dbu v) const;
  /// The nearest one in [lo, hi]; the nearest of all if none is in there.
  Dbu nearest_in(Dbu v, Dbu lo, Dbu hi) const;
  bool on(Dbu v) const { return nearest(v) == v; }
  /// Largest distance between neighbors (0 = no tracks).
  double pitch() const { return pitch_; }

 private:
  struct Set {
    double start, step, inv, first, last;  // first, last: range of k
    Dbu at(double k) const;
    double index(Dbu v) const;
  };
  std::vector<Set> sets_;
  double pitch_ = 0;
};

/// Tracks of every layer, and which layers wires use.
struct TrackMap {
  std::vector<TrackAxis> h, v;          ///< [layer]: for horizontal (y) and vertical (x) wires.
  std::vector<int> h_layers, v_layers;  ///< Routing layers of each direction, bottom to top.
  int hl = 0, vl = 0;                   ///< The lowest of each.
  /// The bottom routing layer.
  int jog = 0;
  std::vector<Dbu> width;               ///< [layer]: default wire width.

  struct Rule {
    bool horizontal;      ///< The layer's direction.
    bool right_way_only;  ///< The LEF wants wires on tracks and in that direction (RoutingLayer::right_way_only).
  };
  std::vector<Rule> rule;               ///< [layer]

  TrackMap() = default;
  TrackMap(const Design& d, const LayerStack& stack, std::span<const int> h_layers, std::span<const int> v_layers);
  const TrackAxis& axis(bool horizontal, int layer) const {
    return (horizontal ? h : v)[static_cast<std::size_t>(layer)];
  }
  /// Where a via on a pin of `layer` meets the tracks: the layers whose
  /// vertical (x) and horizontal (y) tracks count. For pins up to the lowest
  /// routing layer the lowest one of each direction, else the pin's layer and
  /// the next one across it (above if there is one).
  struct Crossing {
    int x, y;
  };
  Crossing crossing_layers(int layer) const { return cross_[static_cast<std::size_t>(layer)]; }
  /// The same tracks with other lowest routing layers.
  TrackMap with_lowest(int h_layer, int v_layer) const;
  /// Whether a track runs through a pin at `p` on metal `base`.
  bool crossed(Point p, int base) const {
    const Crossing c = crossing_layers(base);
    return axis(false, c.x).on(p.x) || axis(true, c.y).on(p.y);
  }
  /// Layer for a short piece from a pin at `p` on metal `base` along
  /// `horizontal`, always one of that direction: the pin's own if that is
  /// below the routing layers, else one where the piece lies on a track, else,
  /// for a pin that no track crosses, its own off the tracks. -1 if none.
  int right_way_layer(Point p, int base, bool horizontal) const {
    const Dbu at = horizontal ? p.y : p.x;
    const Rule& r = rule[static_cast<std::size_t>(base)];
    const bool own = r.horizontal == horizontal;
    if (own && ((base < jog && !r.right_way_only) || axis(horizontal, base).on(at))) return base;
    const Crossing c = crossing_layers(base);
    for (const int l : {horizontal ? c.y : c.x, horizontal ? hl : vl})
      if (rule[static_cast<std::size_t>(l)].horizontal == horizontal && axis(horizontal, l).on(at)) return l;
    return own && !crossed(p, base) ? base : -1;
  }
  /// A layer of that direction between two others, else the lowest one.
  int between(int a, int b, bool horizontal) const;

 private:
  std::vector<Crossing> cross_;
};

}  // namespace hermes
