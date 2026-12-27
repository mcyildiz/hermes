#include "hermes/route/tracks.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hermes {

bool track_lines(const Design& d, const LayerStack& stack, int l, LayerDir dir, std::vector<TrackLines>& out) {
  const LayerInfo& li = stack.layers[static_cast<std::size_t>(l)];
  const bool lef = stack.source == "lef";
  bool given = false;
  if (lef)
    for (const TrackGrid& g : d.tracks()) {
      if (g.layer != l || g.dir != dir || g.count <= 0) continue;
      out.push_back({l, dir, static_cast<double>(g.start), static_cast<double>(g.step), g.count});
      given = true;
    }
  if (given || li.pitch <= 0) return given;
  const bool h = dir == LayerDir::Horizontal;
  const Dbu lo = h ? d.die().ylo : d.die().xlo, hi = h ? d.die().yhi : d.die().xhi;
  double start = static_cast<double>(lo) + li.pitch / 2;
  if (lef) {
    const Dbu given_offset = d.routing_layers()[static_cast<std::size_t>(l)].offset;
    const double off = given_offset >= 0 && dir == li.dir ? static_cast<double>(given_offset) : std::floor(li.pitch / 2);
    start = off + std::ceil((static_cast<double>(lo) - off) / li.pitch) * li.pitch;
  }
  if (start <= static_cast<double>(hi))
    out.push_back({l, dir, start, li.pitch, static_cast<std::int64_t>((static_cast<double>(hi) - start) / li.pitch + 1e-9) + 1});
  return false;
}

Dbu TrackAxis::Set::at(double k) const { return static_cast<Dbu>(std::floor(start + k * step + 0.5)); }
double TrackAxis::Set::index(Dbu v) const {
  return std::clamp(std::floor((static_cast<double>(v) - start) * inv + 0.5), first, last);
}

TrackAxis::TrackAxis(std::span<const TrackLines> lines, bool extend) {
  for (const TrackLines& t : lines) {
    if (t.count <= 0) continue;
    const double step = std::max(t.step, 1.0);  // closer ones would share whole units
    const double inf = std::numeric_limits<double>::max();
    sets_.push_back({t.start, step, 1.0 / step, extend ? -inf : 0.0, extend ? inf : static_cast<double>(t.count - 1)});
    pitch_ = std::max(pitch_, step);
  }
}

Dbu TrackAxis::nearest(Dbu v) const {
  if (sets_.empty()) return v;
  Dbu best = sets_[0].at(sets_[0].index(v));
  for (std::size_t i = 1; i < sets_.size(); ++i) {
    const Dbu t = sets_[i].at(sets_[i].index(v));
    if (std::abs(t - v) < std::abs(best - v)) best = t;
  }
  return best;
}

Dbu TrackAxis::nearest_in(Dbu v, Dbu lo, Dbu hi) const {
  v = std::clamp(v, lo, hi);
  Dbu best = nearest(v);
  if (best >= lo && best <= hi) return best;
  bool in = false;
  for (const Set& s : sets_) {
    const double k = s.index(v);
    for (const double j : {k - 1, k, k + 1}) {
      if (j < s.first || j > s.last) continue;
      const Dbu t = s.at(j);
      if (t < lo || t > hi || (in && std::abs(t - v) >= std::abs(best - v))) continue;
      best = t;
      in = true;
    }
  }
  return best;
}

TrackMap::TrackMap(const Design& d, const LayerStack& stack, std::span<const int> hs, std::span<const int> vs)
    : h_layers(hs.begin(), hs.end()), v_layers(vs.begin(), vs.end()) {
  hl = h_layers.empty() ? 0 : h_layers.front();
  vl = v_layers.empty() ? 0 : v_layers.front();
  jog = std::min(hl, vl);
  std::vector<TrackLines> t;
  for (int l = 0; l < stack.num_layers(); ++l)
    for (const LayerDir dir : {LayerDir::Horizontal, LayerDir::Vertical}) {
      t.clear();
      const bool given = track_lines(d, stack, l, dir, t);
      (dir == LayerDir::Horizontal ? h : v).emplace_back(t, !given);
    }
  for (int l = 0; l < stack.num_layers(); ++l) {
    const LayerInfo& li = stack.layers[static_cast<std::size_t>(l)];
    width.push_back(li.width);
    rule.push_back({li.dir == LayerDir::Horizontal, li.right_way_only});
    if (l <= std::max(jog, std::min(hl, vl))) {
      cross_.push_back({vl, hl});
      continue;
    }
    const bool horizontal = li.dir == LayerDir::Horizontal;
    const std::vector<int>& other = horizontal ? v_layers : h_layers;
    int n = horizontal ? vl : hl;
    for (int k : other) {
      if (k == l) continue;
      n = k;
      if (k > l) break;
    }
    cross_.push_back(horizontal ? Crossing{n, l} : Crossing{l, n});
  }
}

TrackMap TrackMap::with_lowest(int h_layer, int v_layer) const {
  TrackMap t = *this;
  t.hl = h_layer;
  t.vl = v_layer;
  t.jog = std::min(h_layer, v_layer);
  for (int l = 0; l < std::max(h_layer, v_layer); ++l) t.cross_[static_cast<std::size_t>(l)] = {v_layer, h_layer};
  return t;
}

int TrackMap::between(int a, int b, bool horizontal) const {
  if (a > b) std::swap(a, b);
  for (int l : horizontal ? h_layers : v_layers)
    if (l > a && l < b) return l;
  return horizontal ? hl : vl;
}

}  // namespace hermes
