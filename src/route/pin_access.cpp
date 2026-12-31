#include "hermes/route/pin_access.hpp"

#include <algorithm>
#include <cstdlib>
#include <limits>

namespace hermes {

namespace {
/// The best position in [lo, hi] (relative to the pin, at `at` in the design).
struct Place {
  Dbu pos;
  bool track;
  bool fits;
};
Place place(const TrackAxis& a, Dbu half_wire, Dbu at, Dbu lo, Dbu hi) {
  const bool fits = 2 * half_wire <= hi - lo;
  Dbu m = fits ? half_wire : (hi - lo) / 2;
  const Dbu a0 = at + lo + m, a1 = std::max(a0, at + hi - m);
  const Dbu t = a.nearest_in(at, a0, a1);
  if (t >= a0 && t <= a1) return {t, true, fits};
  // No track: as near to one as possible.
  const Dbu p0 = a.nearest(a0), p1 = a.nearest(a1);
  return {std::abs(p0 - a0) <= std::abs(p1 - a1) ? a0 : a1, false, fits};
}
}  // namespace

Rect pin_contact(const TrackMap& t, Point at, const PinShapes::Box& b) {
  const Dbu half = (t.width[static_cast<std::size_t>(b.layer)] + 1) / 2;
  const Dbu mx = std::min<Dbu>(half, (b.xhi - b.xlo) / 2), my = std::min<Dbu>(half, (b.yhi - b.ylo) / 2);
  return {at.x + b.xlo + mx, at.y + b.ylo + my, at.x + b.xhi - mx, at.y + b.yhi - my};
}

PinReach pin_reach(const TrackMap& t, Point at, int layer) {
  if (t.crossed(at, layer)) return PinReach::Track;
  const TrackMap::Rule& r = t.rule[static_cast<std::size_t>(layer)];
  if (r.right_way_only && !t.axis(r.horizontal, layer).on(r.horizontal ? at.y : at.x)) return PinReach::None;
  return layer < t.jog ? PinReach::RightWay : PinReach::OffTrack;
}

namespace {
/// `anywhere`: the result's layer must not depend on `at`.
PinSpot choose_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes, bool anywhere) {
  PinSpot best{at, 0, PinSpot::Free, false};
  Dbu best_d = std::numeric_limits<Dbu>::max();
  bool have = false;
  int layer = -1, best_k = 0;
  const bool low_h = t.hl < t.vl;
  const TrackAxis *ax = nullptr, *ay = nullptr;
  Dbu half_wire = 0;
  for (const PinShapes::Box& b : boxes) {
    if (b.layer != layer) {
      layer = b.layer;
      const auto [x, y] = t.crossing_layers(layer);
      ax = &t.axis(false, x);
      ay = &t.axis(true, y);
      half_wire = (t.width[static_cast<std::size_t>(layer)] + 1) / 2;
    }
    const Place x = place(*ax, half_wire, at.x, b.xlo, b.xhi), y = place(*ay, half_wire, at.y, b.ylo, b.yhi);
    const PinSpot s{{x.pos, y.pos}, layer, x.track && y.track ? PinSpot::Crossing : x.track || y.track ? PinSpot::OneTrack : PinSpot::Free,
                    x.fits && y.fits};
    const Dbu d = std::abs(s.at.x - at.x) + std::abs(s.at.y - at.y);
    // A wire fits (or not), one needs no way beside the tracks,
    // then the layer, the tracks, the way. Of two single tracks, that of the
    // lowest routing layer: the other one needs a via more.
    const bool right = anywhere || s.fit != PinSpot::Free || pin_reach(t, s.at, layer) <= PinReach::RightWay;
    const bool low = layer <= t.jog && (low_h ? y.track : x.track);
    const int k = (((((s.fits << 1) + right) << 8) + layer) << 3) + (s.fit << 1) + low;
    if (!have || k > best_k || (k == best_k && d < best_d)) {
      best = s;
      best_k = k;
      best_d = d;
      have = true;
    }
  }
  return best;
}

}  // namespace

PinSpot pin_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes) { return choose_spot(t, at, boxes, false); }

std::vector<std::uint8_t> pin_layers(const TrackMap& t, const PinShapes* shapes) {
  std::vector<std::uint8_t> v(shapes ? shapes->size() : 0, 0);
  bool high = false;
  for (std::size_t i = 0; i < v.size(); ++i) {
    v[i] = static_cast<std::uint8_t>(choose_spot(t, {0, 0}, shapes->of(static_cast<std::int32_t>(i)), true).layer);
    high = high || v[i] > 0;
  }
  if (!high) v.clear();
  return v;
}

}  // namespace hermes
