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

PinSpot pin_spot(const TrackMap& t, Point at, std::span<const PinShapes::Box> boxes) {
  PinSpot best{at, 0, PinSpot::Free, false};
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
                    x.fits && y.fits};
    const Dbu d = std::abs(s.at.x - at.x) + std::abs(s.at.y - at.y);
    // A wire fits (or not), then the layer, the tracks, the way.
    const auto key = [](const PinSpot& q) { return (((q.fits << 8) + q.layer) << 2) + q.fit; };
    const int k = key(s), kb = key(best);
    if (!have || k > kb || (k == kb && d < best_d)) {
      best = s;
      best_d = d;
      have = true;
    }
  }
  return best;
}

std::vector<std::uint8_t> pin_layers(const TrackMap& t, const PinShapes* shapes) {
  std::vector<std::uint8_t> v(shapes ? shapes->size() : 0, 0);
  bool high = false;
  for (std::size_t i = 0; i < v.size(); ++i) {
    v[i] = static_cast<std::uint8_t>(pin_spot(t, {0, 0}, shapes->of(static_cast<std::int32_t>(i))).layer);
    high = high || v[i] > 0;
  }
  if (!high) v.clear();
  return v;
}

}  // namespace hermes
