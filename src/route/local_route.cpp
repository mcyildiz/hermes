#include "local_route.hpp"

#include <algorithm>

#include "net_tree.hpp"

namespace hermes {

long long LocalRoute::length() const {
  long long s = 0;
  for (const WireSegment& w : wires) s += (w.b.x - w.a.x) + (w.b.y - w.a.y);
  return s;
}

std::uint32_t LocalRoute::via_count() const {
  std::uint32_t n = 0;
  for (const ViaShape& v : vias) n += static_cast<std::uint32_t>(v.to - v.from);
  return n;
}

namespace {
/// A piece of wire: from lo to hi along its direction, at `at` across it.
struct Run {
  int at, lo, hi;
  bool operator<(const Run& o) const { return at != o.at ? at < o.at : lo != o.lo ? lo < o.lo : hi < o.hi; }
};
/// A place where a wire ends or a pin sits, and one layer needed there.
struct Stop {
  int x, y, layer;
  bool operator<(const Stop& o) const { return y != o.y ? y < o.y : x != o.x ? x < o.x : layer < o.layer; }
};

/// Joins runs that overlap or touch.
void merge(std::vector<Run>& r) {
  std::sort(r.begin(), r.end());
  std::size_t w = 0;
  for (std::size_t i = 0; i < r.size(); ++i) {
    if (w > 0 && r[w - 1].at == r[i].at && r[i].lo <= r[w - 1].hi)
      r[w - 1].hi = std::max(r[w - 1].hi, r[i].hi);
    else
      r[w++] = r[i];
  }
  r.resize(w);
}
}  // namespace

void route_local(std::span<const Point> pins, int h_layer, int v_layer, LocalRoute& out) {
  out.wires.clear();
  out.vias.clear();
  if (pins.size() < 2) return;
  Point o = pins[0];
  for (const Point& p : pins) o = {std::min(o.x, p.x), std::min(o.y, p.y)};
  thread_local std::vector<TreePoint> pts;
  pts.clear();
  for (const Point& p : pins) pts.push_back({static_cast<int>(p.x - o.x), static_cast<int>(p.y - o.y)});
  std::sort(pts.begin(), pts.end(), [](TreePoint a, TreePoint b) { return a.y != b.y ? a.y < b.y : a.x < b.x; });
  pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
  if (pts.size() < 2) return;

  const NetTree t = steiner_tree(pts);
  thread_local std::vector<char> vertical_first;
  choose_l_shapes(t, [](std::size_t, bool) { return 0.0; }, vertical_first);

  thread_local std::vector<Run> hs, vs;
  thread_local std::vector<Stop> stops;
  hs.clear();
  vs.clear();
  stops.clear();
  for (int i = 0; i < t.pins; ++i) stops.push_back({t.pts[static_cast<std::size_t>(i)].x, t.pts[static_cast<std::size_t>(i)].y, 0});
  auto horizontal = [&](int y, int a, int b) {
    if (a == b) return;
    hs.push_back({y, std::min(a, b), std::max(a, b)});
    stops.push_back({a, y, h_layer});
    stops.push_back({b, y, h_layer});
  };
  auto vertical = [&](int x, int a, int b) {
    if (a == b) return;
    vs.push_back({x, std::min(a, b), std::max(a, b)});
    stops.push_back({x, a, v_layer});
    stops.push_back({x, b, v_layer});
  };
  for (std::size_t i = 0; i < t.edges.size(); ++i) {
    const TreePoint a = t.pts[static_cast<std::size_t>(t.edges[i].first)], b = t.pts[static_cast<std::size_t>(t.edges[i].second)];
    if (vertical_first[i]) {
      vertical(a.x, a.y, b.y);
      horizontal(b.y, a.x, b.x);
    } else {
      horizontal(a.y, a.x, b.x);
      vertical(b.x, a.y, b.y);
    }
  }
  merge(hs);
  merge(vs);
  for (const Run& r : hs) out.wires.push_back({{o.x + r.lo, o.y + r.at}, {o.x + r.hi, o.y + r.at}, h_layer, 0});
  for (const Run& r : vs) out.wires.push_back({{o.x + r.at, o.y + r.lo}, {o.x + r.at, o.y + r.hi}, v_layer, 0});
  // Where wires of both layers end at one point, or a wire meets a pin.
  std::sort(stops.begin(), stops.end());
  for (std::size_t i = 0; i < stops.size();) {
    std::size_t j = i + 1;
    while (j < stops.size() && stops[j].x == stops[i].x && stops[j].y == stops[i].y) ++j;
    if (stops[j - 1].layer > stops[i].layer)
      out.vias.push_back({{o.x + stops[i].x, o.y + stops[i].y}, stops[i].layer, stops[j - 1].layer});
    i = j;
  }
}

}  // namespace hermes
