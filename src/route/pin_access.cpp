#include "hermes/route/pin_access.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hermes {

namespace {
/// The best position in [lo, hi] (relative to the pin, at `at` in the design).
struct Place {
  Dbu pos;
  bool track;
  PinSpot::Room room;
};
Place place(const TrackAxis& a, Dbu half_wire, Dbu at, Dbu lo, Dbu hi) {
  const Dbu half_track = static_cast<Dbu>(std::ceil(a.pitch() / 2));
  Dbu m = (hi - lo) / 2;
  PinSpot::Room room = PinSpot::None;
  if (half_track > 0 && 2 * half_track <= hi - lo) m = half_track, room = PinSpot::Half;
  else if (2 * half_wire <= hi - lo) m = half_wire, room = PinSpot::Wire;
  const Dbu a0 = at + lo + m, a1 = std::max(a0, at + hi - m);
  const Dbu t = a.nearest_in(at, a0, a1);
  if (t >= a0 && t <= a1) return {t, true, room};
  // No track: as near to one as possible.
  const Dbu p0 = a.nearest(a0), p1 = a.nearest(a1);
  return {std::abs(p0 - a0) <= std::abs(p1 - a1) ? a0 : a1, false, room};
}
}  // namespace

PinSpot pin_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes) {
  PinSpot best{at, 0, PinSpot::Free, PinSpot::None};
  Dbu best_d = std::numeric_limits<Dbu>::max();
  bool have = false;
  int layer = -1;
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
                    std::min(x.room, y.room)};
    const Dbu d = std::abs(s.at.x - at.x) + std::abs(s.at.y - at.y);
    // A wire fits (or not), then the layer, the tracks, the margin, the way.
    const auto key = [](const PinSpot& q) { return ((((q.room > PinSpot::None) << 8) + q.layer) << 4) + (q.fit << 2) + q.room; };
    const int k = key(s), kb = key(best);
    if (!have || k > kb || (k == kb && d < best_d)) {
      best = s;
      best_d = d;
      have = true;
    }
  }
  return best;
}

}  // namespace hermes
