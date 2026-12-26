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
  /// The bottom routing layer: the usual one for a piece against the layer's
  /// direction, where a pin can be joined in no other way (right_way_layer()).
  int jog = 0;
  std::vector<Dbu> width;               ///< [layer]: default wire width.

  struct Rule {
    bool horizontal;      ///< The layer's direction.
    bool right_way_only;  ///< No wire against it.
    bool wires;           ///< May have wires, at least short ones at pins.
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
  /// Layer for a short piece from a pin at `p` on metal `base`, in the
  /// direction the layer has: the pin's own, the next one across it (pins
  /// above the bottom routing layer), or the lowest routing layer of that
  /// direction. It lies on a track, except on layers below the routing layers
  /// that do not ask for that. -1 if there is none.
  int right_way_layer(Point p, int base, bool horizontal) const {
    const Rule& r = rule[static_cast<std::size_t>(base)];
    if (base < jog && r.horizontal == horizontal && r.wires && (!r.right_way_only || axis(horizontal, base).on(horizontal ? p.y : p.x))) return base;
    const Crossing c = crossing_layers(base);
    for (const int l : {horizontal ? c.y : c.x, horizontal ? hl : vl})
      if (rule[static_cast<std::size_t>(l)].horizontal == horizontal && axis(horizontal, l).on(horizontal ? p.y : p.x)) return l;
    return -1;
  }
  /// Layer for a short piece against a layer's direction: the bottom routing
  /// layer or, where that may have none, one below it down to the pin's metal.
  /// -1 if the LEF forbids it on all of them.
  int wrong_way_layer(int base) const {
    for (int l = jog; l >= std::min(base, jog); --l)
      if (const Rule& r = rule[static_cast<std::size_t>(l)]; r.wires && !r.right_way_only) return l;
    return -1;
  }
  /// A layer of that direction between two others, else the lowest one.
  int between(int a, int b, bool horizontal) const;

 private:
  std::vector<Crossing> cross_;
};

}  // namespace hermes
