#pragma once

// Which wires and vias of a net are connected, from where they are: wires that
// touch on a layer, and vias on them.

#include <algorithm>
#include <iterator>
#include <limits>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

#include "hermes/route/route_shapes.hpp"

namespace hermes {

class WireParts {
 public:
  /// Both must outlive it.
  WireParts(std::span<const WireSegment> wires, std::span<const ViaShape> vias);
  int count() const { return count_; }
  int of_wire(std::size_t i) const { return part_[i]; }
  int of_via(std::size_t i) const { return part_[wires_.size() + i]; }
  /// f(part) for every wire on this layer whose middle line meets the area, and every via there.
  template <class F>
  void in(const Rect& a, int layer, F&& f) const {
    each_wire(a, layer, [&](int i) { f(of_wire(static_cast<std::size_t>(i))); });
    each_via(a, [&](int i) {
      if (const ViaShape& v = vias_[static_cast<std::size_t>(i)]; v.from <= layer && layer <= v.to) f(of_via(static_cast<std::size_t>(i)));
    });
  }

 private:
  struct Line {
    int layer;
    bool vertical;
    Dbu at, lo, hi;
    int wire;
    Dbu reach;  // the largest hi on the track up to this one
  };
  /// f(wire), from the track: no net is too large for a search per pin.
  template <class F>
  void each_wire(const Rect& a, int layer, F&& f) const {
    for (const bool vertical : {false, true}) {
      const Dbu at0 = vertical ? a.xlo : a.ylo, at1 = vertical ? a.xhi : a.yhi, lo = vertical ? a.ylo : a.xlo, hi = vertical ? a.yhi : a.xhi;
      const auto first = [&](Dbu at, Dbu from) {  // the first line at or after this
        return std::lower_bound(lines_.begin(), lines_.end(), std::tuple(layer, vertical, at, from),
                                [](const Line& l, const auto& k) { return std::tuple(l.layer, l.vertical, l.at, l.lo) < k; });
      };
      const auto on = [&](auto it) { return it != lines_.end() && it->layer == layer && it->vertical == vertical; };
      for (auto it = first(at0, std::numeric_limits<Dbu>::min()); on(it) && it->at <= at1;) {
        const Dbu at = it->at;
        for (auto q = first(at, hi + 1); q != it && std::prev(q)->reach >= lo;)
          if (--q; q->hi >= lo) f(q->wire);
        it = first(at + 1, std::numeric_limits<Dbu>::min());
      }
    }
  }
  /// f(via) for those in `a`.
  template <class F>
  void each_via(const Rect& a, F&& f) const {
    const auto at = [&](int i) { return vias_[static_cast<std::size_t>(i)].at; };
    const auto first = [&](Dbu y, Dbu x) {
      return std::lower_bound(order_.begin(), order_.end(), std::pair(y, x), [&](int i, const auto& k) { return std::pair(at(i).y, at(i).x) < k; });
    };
    for (auto it = first(a.ylo, a.xlo); it != order_.end() && at(*it).y <= a.yhi;) {
      const Dbu y = at(*it).y;
      if (at(*it).x < a.xlo) it = first(y, a.xlo);
      else if (at(*it).x > a.xhi) it = first(y + 1, a.xlo);
      else f(*it++);
    }
  }

  std::span<const WireSegment> wires_;
  std::span<const ViaShape> vias_;
  std::vector<Line> lines_;   // sorted
  std::vector<int> order_;    // vias by place
  std::vector<int> part_;     // wires, then vias
  int count_ = 0;
};

}  // namespace hermes
