#include "route/pg_capacity.hpp"

#include <algorithm>
#include <cmath>
#include <span>
#include <tuple>
#include <utility>

namespace hermes {
namespace {

// Across the layer, coordinates are integer wire-center positions in half
// open intervals. A center exactly at minimum spacing is legal, so a shape
// [lo, hi] blocks the positions strictly between lo - clear and hi + clear.

/// Tracks of one layer between two positions: those of the input, or length
/// where it has none.
class TrackCount {
 public:
  TrackCount(std::span<const TrackGrid> tracks, int layer, LayerDir dir) {
    for (const TrackGrid& t : tracks)
      if (t.layer == layer && t.dir == dir && t.count > 0 && t.step > 0) grids_.push_back(t);
  }
  bool any(Dbu a, Dbu b) const { return below(b) > below(a); }
  /// Tracks at positions [a, b).
  double count(Dbu a, Dbu b, bool by_length) const {
    return b <= a ? 0.0 : static_cast<double>(by_length ? b - a : below(b) - below(a));
  }

 private:
  std::int64_t below(Dbu x) const {
    std::int64_t n = 0;
    for (const TrackGrid& t : grids_)
      if (x > t.start) n += std::min<std::int64_t>(t.count, (x - t.start - 1) / t.step + 1);
    return n;
  }
  std::vector<TrackGrid> grids_;
};

/// Blocked: positions [c0, c1) across (from the lane's start), [a0, a1] along
/// (from the region's start).
struct Band {
  std::int32_t c0, c1, a0, a1;
};
struct Span {
  Dbu a0, a1;
  bool pg;
};
/// Bands with the same positions across; `spans` are merged and sorted.
struct Group {
  std::int32_t c0, c1;
  std::uint32_t begin, end;
};

}  // namespace

std::vector<float> pg_blocked_share(const Design& d, const PgNetwork& pg, const LayerInfo& li, int layer,
                                    const BinGrid& g, const std::vector<Rect>& blockages,
                                    double mar_factor) {
  const bool horiz = li.dir == LayerDir::Horizontal;
  const auto lz = static_cast<std::size_t>(layer);
  const RoutingLayer& rl = d.routing_layers()[lz];
  const Dbu spacing = rl.spacing > 0 ? rl.spacing : std::max<Dbu>(0, static_cast<Dbu>(li.pitch) - li.width);
  const Dbu eol = rl.eol_spacing > 0 ? rl.eol_spacing : spacing;
  const Dbu min_len = static_cast<Dbu>(std::ceil(mar_factor * static_cast<double>(rl.min_wire_length(li.width)) - 1e-6));
  const Dbu half = (li.width + 1) / 2;
  const PgNetwork::SpacingTable no_table;
  const PgNetwork::SpacingTable& table = lz < pg.spacing.size() ? pg.spacing[lz] : no_table;
  struct Pad {
    Rect box;
    Dbu across, along;  // clearance of a wire's center line / end
  };
  const auto pad = [&](const Rect& r) { return Pad{r, half + table.at(r, spacing), std::max(eol, table.at(r, li.width, spacing))}; };

  // The pads of each via type on this layer.
  std::vector<std::vector<Pad>> pads(pg.via_defs.size());
  bool any = false;
  for (std::size_t v = 0; v < pads.size(); ++v)
    for (const auto& p : pg.via_defs[v].pads)
      if (p.layer == layer) {
        pads[v].push_back(pad(p.box));
        any = true;
      }
  any = any || std::any_of(pg.wires.begin(), pg.wires.end(), [&](const auto& w) { return w.layer == layer; });
  if (!any) return {};

  // Lanes are the GCell rows of a horizontal layer, the columns of a
  // vertical one.
  const Rect& reg = g.region();
  const int lanes = horiz ? g.ny() : g.nx(), len = horiz ? g.nx() : g.ny();
  const Dbu along_lo = horiz ? reg.xlo : reg.ylo, along_hi = horiz ? reg.xhi : reg.yhi;
  const Dbu cross_lo = horiz ? reg.ylo : reg.xlo, cross_hi = horiz ? reg.yhi : reg.xhi;
  const Dbu lane_w = horiz ? g.bin_height() : g.bin_width(), cell_w = horiz ? g.bin_width() : g.bin_height();
  const auto lane_of = [&](Dbu c) { return static_cast<int>(std::min<Dbu>((c - cross_lo) / lane_w, lanes - 1)); };

  // Calls f(lane, band) for a rectangle grown by its clearances.
  const auto emit = [&](const Rect& r, Dbu across, Dbu along, auto&& f) {
    const Dbu a0 = std::max(along_lo, (horiz ? r.xlo : r.ylo) - along), a1 = std::min(along_hi, (horiz ? r.xhi : r.yhi) + along);
    const Dbu c0 = std::max(cross_lo, (horiz ? r.ylo : r.xlo) - across + (across > 0));
    const Dbu c1 = std::min(cross_hi, (horiz ? r.yhi : r.xhi) + across);
    if (a0 >= a1 || c0 >= c1) return;
    for (int l = lane_of(c0), e = lane_of(c1 - 1); l <= e; ++l) {
      const Dbu lo = cross_lo + l * lane_w, hi = l == lanes - 1 ? cross_hi : lo + lane_w;
      f(l, Band{static_cast<std::int32_t>(std::max(c0, lo) - lo), static_cast<std::int32_t>(std::min(c1, hi) - lo),
                static_cast<std::int32_t>(a0 - along_lo), static_cast<std::int32_t>(a1 - along_lo)});
    }
  };
  const auto each_pg = [&](auto&& f) {
    for (const auto& w : pg.wires)
      if (w.layer == layer) {
        const Pad p = pad(w.box);
        emit(p.box, p.across, p.along, f);
      }
    for (const auto& v : pg.vias)
      for (const Pad& p : pads[static_cast<std::size_t>(v.def)])
        emit({v.at.x + p.box.xlo, v.at.y + p.box.ylo, v.at.x + p.box.xhi, v.at.y + p.box.yhi}, p.across, p.along, f);
  };
  const auto each_blockage = [&](auto&& f) {
    for (const Rect& r : blockages) emit(r, 0, 0, f);
  };
  // Bands by lane (counting sort).
  struct Buckets {
    std::vector<std::size_t> begin;
    std::vector<Band> bands;
    std::span<Band> of(int l) {
      return std::span(bands).subspan(begin[static_cast<std::size_t>(l)], begin[static_cast<std::size_t>(l) + 1] - begin[static_cast<std::size_t>(l)]);
    }
  };
  const auto bucket = [&](auto&& each) {
    Buckets b;
    b.begin.assign(static_cast<std::size_t>(lanes) + 1, 0);
    each([&](int l, const Band&) { ++b.begin[static_cast<std::size_t>(l) + 1]; });
    for (std::size_t l = 0; l < static_cast<std::size_t>(lanes); ++l) b.begin[l + 1] += b.begin[l];
    b.bands.resize(b.begin.back());
    std::vector<std::size_t> pos(b.begin.begin(), b.begin.end() - 1);
    each([&](int l, const Band& x) { b.bands[pos[static_cast<std::size_t>(l)]++] = x; });
    return b;
  };
  Buckets metal = bucket(each_pg), block = bucket(each_blockage);

  const TrackCount tracks(d.tracks(), layer, li.dir);
  std::vector<float> share(g.size(), 0.0f);
  std::vector<double> lost(static_cast<std::size_t>(len));
  std::vector<Group> groups;
  std::vector<Span> spans, now;
  std::vector<std::uint32_t> active;
  std::vector<std::int32_t> cuts;

  // Joins sorted spans that touch, or whose gap no wire fits in. Next to a
  // blockage the wire's end needs its spacing as well (PG spans have it).
  const auto closes = [&](const Span& x, const Span& y) {
    const Dbu gap = y.a0 - x.a1;
    if (gap <= 0) return true;
    return (x.pg || y.pg) && gap < min_len + (x.pg ? 0 : eol) + (y.pg ? 0 : eol);
  };
  const auto join = [&](Span& x, const Span& y) {
    if (y.a1 > x.a1) {
      x.a1 = y.a1;
      x.pg = y.pg;
    } else if (y.a1 == x.a1) {
      x.pg |= y.pg;
    }
  };
  // Halves of the GCells along a lane: half h is [half_at(h), half_at(h + 1)).
  const Dbu region_len = along_hi - along_lo;
  const auto half_at = [&](int h) {
    if (h >= 2 * len) return region_len;
    const Dbu lo = (h / 2) * cell_w, hi = h / 2 == len - 1 ? region_len : lo + cell_w;
    return h % 2 ? lo + (hi - lo) / 2 : lo;
  };
  const auto half_of = [&](Dbu a) {
    const int c = static_cast<int>(std::min<Dbu>(a / cell_w, len - 1));
    return 2 * c + (a >= half_at(2 * c + 1));
  };
  // Part of each half under blockages, for the tracks at hand.
  std::vector<double> covered(static_cast<std::size_t>(2 * len));
  const auto cover = [&](Dbu a0, Dbu a1) {
    for (int h = half_of(a0); h < 2 * len && half_at(h) < a1; ++h) {
      const Dbu lo = half_at(h), hi = half_at(h + 1);
      covered[static_cast<std::size_t>(h)] += static_cast<double>(std::min(a1, hi) - std::max(a0, lo)) / static_cast<double>(hi - lo);
    }
  };

  for (int l = 0; l < lanes; ++l) {
    const std::span<Band> mb = metal.of(l);
    if (mb.empty()) continue;
    const std::span<Band> bb = block.of(l);
    // Bands of one rail or strap share their positions across: merge each
    // such group along the layer once.
    std::sort(mb.begin(), mb.end(), [](const Band& x, const Band& y) { return std::tie(x.c0, x.c1, x.a0) < std::tie(y.c0, y.c1, y.a0); });
    groups.clear();
    spans.clear();
    cuts.clear();
    for (std::size_t i = 0; i < mb.size();) {
      Group gr{mb[i].c0, mb[i].c1, static_cast<std::uint32_t>(spans.size()), 0};
      for (; i < mb.size() && mb[i].c0 == gr.c0 && mb[i].c1 == gr.c1; ++i) {
        const Span s{mb[i].a0, mb[i].a1, true};
        if (spans.size() > gr.begin && closes(spans.back(), s)) join(spans.back(), s);
        else spans.push_back(s);
      }
      gr.end = static_cast<std::uint32_t>(spans.size());
      groups.push_back(gr);
      cuts.push_back(gr.c0);
      cuts.push_back(gr.c1);
    }
    for (const Band& b : bb) {
      cuts.push_back(b.c0);
      cuts.push_back(b.c1);
    }
    std::sort(cuts.begin(), cuts.end());
    cuts.erase(std::unique(cuts.begin(), cuts.end()), cuts.end());

    const Dbu lo = cross_lo + l * lane_w, hi = l == lanes - 1 ? cross_hi : lo + lane_w;
    const bool by_length = !tracks.any(lo, hi);
    std::fill(lost.begin(), lost.end(), 0.0);
    active.clear();
    std::size_t next = 0;
    // Between two cuts all tracks see the same metal.
    for (std::size_t k = 0; k + 1 < cuts.size(); ++k) {
      const std::int32_t c0 = cuts[k], c1 = cuts[k + 1];
      std::erase_if(active, [&](std::uint32_t i) { return groups[i].c1 <= c0; });
      for (; next < groups.size() && groups[next].c0 <= c0; ++next) active.push_back(static_cast<std::uint32_t>(next));
      if (active.empty()) continue;
      const double n = tracks.count(lo + c0, lo + c1, by_length);
      if (n <= 0) continue;
      now.clear();
      for (std::uint32_t i : active)
        now.insert(now.end(), spans.begin() + groups[i].begin, spans.begin() + groups[i].end);
      const std::size_t np = now.size();
      for (const Band& b : bb)
        if (b.c0 <= c0 && b.c1 >= c1) now.push_back({b.a0, b.a1, false});
      const auto by_start = [](const Span& x, const Span& y) { return x.a0 < y.a0; };
      if (now.size() > np) {
        // What blockages cover is already taken from the capacity.
        std::sort(now.begin() + static_cast<std::ptrdiff_t>(np), now.end(), by_start);
        std::fill(covered.begin(), covered.end(), 0.0);
        Dbu at = 0;
        for (std::size_t i = np; i < now.size(); ++i) {
          const Dbu from = std::max(at, now[i].a0);
          if (now[i].a1 > from) cover(from, now[i].a1);
          at = std::max(at, now[i].a1);
        }
      }
      if (active.size() > 1 || now.size() > np) std::sort(now.begin(), now.end(), by_start);
      // PG metal or a closed gap in [a0, a1): no wire passes, so these tracks
      // lose the halves it is in. Called with a0 ascending.
      int done = 0;
      const auto cut = [&](Dbu a0, Dbu a1) {
        for (int h = std::max(done, half_of(a0)); h < 2 * len && half_at(h) < a1; ++h) {
          const double open = now.size() > np ? std::max(0.0, 1.0 - covered[static_cast<std::size_t>(h)]) : 1.0;
          lost[static_cast<std::size_t>(h / 2)] += 0.5 * n * open;
          done = h + 1;
        }
      };
      Span cur = now.front();
      if (cur.pg) cut(cur.a0, cur.a1);
      for (std::size_t i = 1; i < now.size(); ++i) {
        const Span& s = now[i];
        const bool closed = closes(cur, s);
        if (closed && s.a0 > cur.a1) cut(cur.a1, s.a0);
        if (s.pg) cut(s.a0, s.a1);
        if (closed) join(cur, s);
        else cur = s;
      }
    }
    const double total = tracks.count(lo, hi, by_length);
    for (int i = 0; i < len; ++i)
      share[horiz ? g.index(i, l) : g.index(l, i)] = static_cast<float>(std::clamp(lost[static_cast<std::size_t>(i)] / total, 0.0, 1.0));
  }
  return share;
}

}  // namespace hermes
