#include "short_wires.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "hermes/db/geometry.hpp"
#include "hermes/route/pin_access.hpp"

namespace hermes {

void route_pins_of(const Design& d, const BinGrid& g, const TrackMap& t, bool lef, Id net, std::vector<RoutePin>& out) {
  out.clear();
  // A pin belongs to the GCell of its location; the spot where it is joined
  // may lie in the next one.
  const PinShapes* shapes = lef ? d.pin_shapes().get() : nullptr;
  for (Id p : d.net_pins(net)) {
    const Point at = pin_location(d, p);
    const auto [x, y] = g.bin_of(at);
    const std::int32_t q = shapes ? d.pin(p).shape : -1;
    if (q < 0) {
      out.push_back({at, 0, x, y});
      continue;
    }
    const PinSpot spot = pin_spot(t, at, shapes->of(q));
    out.push_back({spot.at, spot.layer, x, y});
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
  m1_ = tracks;
  m1_.hl = m1_.vl = m1_.jog = 0;
}

void ShortWires::drop(const Design& d, const BinGrid& g, Id net, std::vector<int>& nodes) const {
  constexpr std::size_t kMost = 256;  // GCells: above, not worth the search
  const std::size_t n = nodes.size();
  if (!on() || n < 2 || n > kMost) return;
  const int nx = g.nx();
  const auto apart = [&](int a, int b) { return std::abs(a % nx - b % nx) + std::abs(a / nx - b / nx); };
  // Pins this far apart, in GCells, can still be close enough.
  const Dbu reach_x = length_ / std::max<Dbu>(1, g.bin_width()) + 2, reach_y = length_ / std::max<Dbu>(1, g.bin_height()) + 2;
  const auto near = [&](int a, int b) { return std::abs(a % nx - b % nx) < reach_x && std::abs(a / nx - b / nx) < reach_y; };
  bool any = false;
  for (std::size_t i = 0; i < n && !any; ++i)
    for (std::size_t j = i + 1; j < n && !any; ++j) any = near(nodes[i], nodes[j]);
  if (!any) return;
  thread_local std::vector<RoutePin> pins;
  route_pins_of(d, g, up_, lef_, net, pins);
  if (std::none_of(pins.begin(), pins.end(), [](const RoutePin& p) { return p.layer == 0; })) return;
  const auto node_of = [&](const RoutePin& p) { return p.gy * nx + p.gx; };
  std::sort(pins.begin(), pins.end(), [&](const RoutePin& a, const RoutePin& b) { return node_of(a) < node_of(b); });
  thread_local std::vector<std::size_t> begin;
  begin.clear();
  for (std::size_t i = 0; i < pins.size(); ++i)
    if (i == 0 || node_of(pins[i]) != node_of(pins[i - 1])) begin.push_back(i);
  begin.push_back(pins.size());
  // Each GCell goes if its pins reach others that stay, and those are at
  // least as close to the rest of the net: else the route would only get
  // longer, or pass here anyway.
  enum : char { Open, Stays, Gone };
  char state[kMost] = {};
  std::size_t left = n;
  for (std::size_t b = 0; b < n && left > 1; ++b) {
    if (state[b] == Stays) continue;
    std::size_t anchors[8], na = 0;
    bool ok = begin[b + 1] - begin[b] <= std::size(anchors);
    for (std::size_t i = begin[b]; i < begin[b + 1] && ok; ++i) {
      Dbu best = std::numeric_limits<Dbu>::max();
      std::size_t at = n;
      for (std::size_t a = 0; a < n; ++a) {
        if (a == b || state[a] == Gone || !near(nodes[a], nodes[b])) continue;
        for (std::size_t k = begin[a]; k < begin[a + 1]; ++k)
          if (const Dbu q = gap(pins[i].at, pins[k].at); q < best && joins(pins[i], pins[k])) best = q, at = a;
      }
      ok = at < n;
      if (ok) anchors[na++] = at;
    }
    if (!ok) continue;
    const auto rest = [&](std::size_t from, std::size_t but) {
      int r = std::numeric_limits<int>::max();
      for (std::size_t o = 0; o < n; ++o)
        if (o != from && o != but && state[o] != Gone) r = std::min(r, apart(nodes[from], nodes[o]));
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
