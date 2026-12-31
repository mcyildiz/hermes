#include "short_wires.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "hermes/db/geometry.hpp"
#include "hermes/route/pin_access.hpp"

namespace hermes {

namespace {
/// A pin belongs to the GCell of its location; the spot where it is joined may
/// lie in the next one.
RoutePin route_pin(const Design& d, const TrackMap& t, const PinShapes* shapes, Id p, Point at, int x, int y) {
  const std::int32_t q = shapes ? d.pin(p).shape : -1;
  if (q < 0) return {at, 0, x, y};
  const PinSpot spot = pin_spot(t, at, shapes->of(q));
  return {spot.at, spot.layer, x, y};
}
}  // namespace

void route_pins_of(const Design& d, const BinGrid& g, const TrackMap& t, bool lef, Id net, std::vector<RoutePin>& out) {
  out.clear();
  const PinShapes* shapes = lef ? d.pin_shapes().get() : nullptr;
  for (Id p : d.net_pins(net)) {
    const Point at = pin_location(d, p);
    const auto [x, y] = g.bin_of(at);
    out.push_back(route_pin(d, t, shapes, p, at, x, y));
  }
}

ShortWires::ShortWires(const Design& d, const LayerStack& stack, const TrackMap& tracks, double length) {
  if (length <= 0 || std::min(tracks.hl, tracks.vl) <= 0) return;
  length_ = static_cast<Dbu>(std::ceil(length));
  lef_ = stack.source == "lef";
  if (lef_ && d.row_height() > 0 && !d.rows().empty()) {
    row_height_ = d.row_height();
    row_lo_ = d.rows().front().origin.y;
    for (const Row& r : d.rows()) row_lo_ = std::min(row_lo_, r.origin.y);
    // Below the first row, too.
    row_lo_ -= ((row_lo_ - d.die().ylo) / row_height_ + 2) * row_height_;
  }
  up_ = tracks;
  const int bottom = std::min(tracks.hl, tracks.vl);
  tracks_.assign(static_cast<std::size_t>(bottom), tracks);
  for (int l = 0; l < bottom; ++l) {
    if (stack.layers[static_cast<std::size_t>(l)].reserved) continue;
    const bool h = tracks.rule[static_cast<std::size_t>(l)].horizontal;
    // The next layer across it that has wires.
    int up = l + 1;
    for (; up < stack.num_layers(); ++up)
      if (const LayerInfo& i = stack.layers[static_cast<std::size_t>(up)]; tracks.rule[static_cast<std::size_t>(up)].horizontal != h && (up < bottom ? !i.reserved : i.routable)) break;
    if (up >= stack.num_layers()) continue;
    tracks_[static_cast<std::size_t>(l)] = tracks.with_lowest(h ? l : up, h ? up : l);
    layers_.set(static_cast<std::size_t>(l));
  }
  if (layers_.none()) length_ = 0;
}

void ShortWires::drop(const Design& d, const BinGrid& g, Id net, std::vector<int>& nodes) const {
  constexpr std::size_t kMost = 256;  // GCells: above, not worth the search
  const std::size_t n = nodes.size();
  if (!on() || n < 2 || n > kMost) return;
  const int nx = g.nx();
  // The nodes are sorted: by row, then by column.
  int nodes_x[kMost], nodes_y[kMost];
  for (std::size_t i = 0; i < n; ++i) nodes_x[i] = nodes[i] % nx, nodes_y[i] = nodes[i] / nx;
  const auto apart = [&](std::size_t a, std::size_t b) { return std::abs(nodes_x[a] - nodes_x[b]) + std::abs(nodes_y[a] - nodes_y[b]); };
  // Pins this far apart, in GCells, can still be close enough.
  const Dbu reach_x = length_ / std::max<Dbu>(1, g.bin_width()) + 2, reach_y = length_ / std::max<Dbu>(1, g.bin_height()) + 2;
  // Per GCell the range of those in rows close enough, and if one is near.
  std::size_t from[kMost], to[kMost];
  bool has_near[kMost] = {}, any = false;
  for (std::size_t i = 0, lo = 0; i < n; ++i) {
    while (nodes_y[i] - nodes_y[lo] >= reach_y) ++lo;
    from[i] = lo;
    std::size_t k = i + 1;
    for (; k < n && nodes_y[k] - nodes_y[i] < reach_y; ++k)
      if (std::abs(nodes_x[k] - nodes_x[i]) < reach_x) any = has_near[i] = has_near[k] = true;
    to[i] = k;
  }
  if (!any) return;
  // The pins of those GCells; the others stay whatever their pins are.
  struct Pin {
    RoutePin p;
    std::size_t node;
  };
  thread_local std::vector<Pin> pins;
  pins.clear();
  bool low = false;
  const PinShapes* shapes = lef_ ? d.pin_shapes().get() : nullptr;
  for (Id q : d.net_pins(net)) {
    const Point at = pin_location(d, q);
    const auto [x, y] = g.bin_of(at);
    const auto k = static_cast<std::size_t>(std::lower_bound(nodes.begin(), nodes.end(), y * nx + x) - nodes.begin());
    if (k >= n || !has_near[k]) continue;
    pins.push_back({route_pin(d, up_, shapes, q, at, x, y), k});
    low |= on_layer(pins.back().p.layer);
  }
  if (!low) return;
  std::stable_sort(pins.begin(), pins.end(), [](const Pin& a, const Pin& b) { return a.node < b.node; });
  std::size_t begin[kMost + 1];
  for (std::size_t k = 0, i = 0; k <= n; ++k) {
    while (i < pins.size() && pins[i].node < k) ++i;
    begin[k] = i;
  }
  // Each GCell goes if its pins reach others that stay, and those are at
  // least as close to the rest of the net: else the route would only get
  // longer, or pass here anyway.
  enum : char { Open, Stays, Gone };
  char state[kMost] = {};
  std::size_t left = n;
  for (std::size_t b = 0; b < n && left > 1; ++b) {
    if (state[b] == Stays || !has_near[b]) continue;
    std::size_t anchors[8], na = 0;
    bool ok = begin[b + 1] - begin[b] <= std::size(anchors);
    for (std::size_t i = begin[b]; i < begin[b + 1] && ok; ++i) {
      Dbu best = std::numeric_limits<Dbu>::max();
      std::size_t at = n;
      for (std::size_t a = from[b]; a < to[b]; ++a) {
        if (a == b || state[a] == Gone || std::abs(nodes_x[a] - nodes_x[b]) >= reach_x) continue;
        for (std::size_t k = begin[a]; k < begin[a + 1]; ++k)
          if (const Dbu q = gap(pins[i].p.at, pins[k].p.at); q < best && joins(pins[i].p, pins[k].p)) best = q, at = a;
      }
      ok = at < n;
      if (ok) anchors[na++] = at;
    }
    if (!ok) continue;
    const auto rest = [&](std::size_t of, std::size_t but) {
      int r = std::numeric_limits<int>::max();
      for (std::size_t o = 0; o < n; ++o)
        if (o != of && o != but && state[o] != Gone) r = std::min(r, apart(of, o));
      return r;
    };
    for (std::size_t k = 0; k < na && ok; ++k) ok = rest(anchors[k], b) <= rest(b, anchors[k]);
    if (!ok) continue;
    state[b] = Gone;
    --left;
    for (std::size_t k = 0; k < na; ++k) state[anchors[k]] = Stays;
  }
  std::size_t w = 0;
  for (std::size_t i = 0; i < n; ++i)
    if (state[i] != Gone) nodes[w++] = nodes[i];
  nodes.resize(w);
}

}  // namespace hermes
