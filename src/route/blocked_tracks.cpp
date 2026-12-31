#include "route/blocked_tracks.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <span>
#include <tuple>
#include <utility>

#include "hermes/par/parallel.hpp"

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
  bool cell;  // metal of a cell, else power/ground
};
struct Span {
  Dbu a0, a1;
  bool cell0, cell1;  // what it starts and ends with is metal of a cell
  void join(const Span& y) {  // y starts later
    if (y.a1 > a1) a1 = y.a1, cell1 = y.cell1;
    else if (y.a1 == a1) cell1 = cell1 || y.cell1;
    if (y.a0 == a0) cell0 = cell0 || y.cell0;
  }
};
/// Bands with the same positions across; `spans` are merged and sorted.
struct Group {
  std::int32_t c0, c1;
  std::uint32_t begin, end;
};

}  // namespace

BlockedShare blocked_tracks(const Design& d, const LayerInfo& li, int layer, bool lef_layers, const BinGrid& g,
                            const std::vector<Rect>& boxes, double mar_factor, bool metal_share, bool blockages) {
  const bool horiz = li.dir == LayerDir::Horizontal;
  const auto lz = static_cast<std::size_t>(layer);
  const RoutingLayer rl = lef_layers ? d.routing_layers()[lz] : RoutingLayer{};
  // Pitches without a LEF are not whole numbers (1.33 on Bookshelf designs).
  const double gap = std::max(0.0, li.pitch - static_cast<double>(li.width));
  const Dbu spacing = rl.spacing > 0 ? rl.spacing : static_cast<Dbu>(std::llround(gap));
  const Dbu eol = rl.eol_spacing > 0 ? rl.eol_spacing : spacing;
  const Dbu min_len = static_cast<Dbu>(std::ceil(mar_factor * static_cast<double>(rl.min_wire_length(li.width)) - 1e-6));
  const Dbu half = (li.width + 1) / 2;
  const PgNetwork* const pg = lef_layers ? d.pg().get() : nullptr;
  const MasterShapes* const ms = lef_layers ? d.master_shapes().get() : nullptr;
  const PgNetwork::SpacingTable no_table;
  const auto table_of = [&](const auto* from) -> const PgNetwork::SpacingTable& { return from && lz < from->spacing.size() ? from->spacing[lz] : no_table; };
  struct Pad {
    Rect box;
    Dbu across, along;  // clearance of a wire's center line / end
  };
  const auto metal_pad = [&](const PgNetwork::SpacingTable& table, const Rect& r) {
    return Pad{r, half + table.at(r, spacing), std::max(eol, table.at(r, li.width, spacing))};
  };
  const auto pad = [&](const Rect& r) { return metal_pad(table_of(pg), r); };
  // Whole macros: minimum spacing, as for the obstructions they stand for.
  const Dbu box_across = rl.spacing > 0 ? half + spacing : static_cast<Dbu>(std::llround(0.5 * static_cast<double>(li.width) + gap));

  // An obstruction with the spacing its input asks for.
  const auto obstruction = [&](const auto& q) {
    const PgNetwork::SpacingTable& table = ms ? table_of(ms) : table_of(pg);
    if (q.spacing >= 0) return Pad{q.box, half + q.spacing, q.spacing};
    if (q.rule_width == 0) return Pad{q.box, half + spacing, eol};
    if (q.rule_width < 0) return metal_pad(table, q.box);
    Pad p = metal_pad(table, {0, 0, q.rule_width, std::max({q.rule_width, q.box.width(), q.box.height()})});
    p.box = q.box;
    return p;
  };

  // The pads of each via type on this layer.
  std::vector<std::vector<Pad>> pads(pg && d.via_types() ? d.via_types()->size() : 0);
  bool any = !boxes.empty();
  for (std::size_t v = 0; v < pads.size(); ++v)
    for (const ViaType::Pad& p : d.via_types()->all()[v].pads)
      if (p.layer == layer) pads[v].push_back(pad(p.box));
  any = any || (pg && std::any_of(pg->vias.begin(), pg->vias.end(), [&](const auto& v) { return !pads[static_cast<std::size_t>(v.type)].empty(); }));
  any = any || (pg && std::any_of(pg->wires.begin(), pg->wires.end(), [&](const auto& w) { return w.layer == layer; }));

  // The shapes of each library cell on this layer.
  std::vector<std::vector<Pad>> shapes(ms ? ms->masters.size() : 0);
  bool any_shape = false;
  for (std::size_t m = 0; m < shapes.size(); ++m)
    for (std::uint32_t k = ms->masters[m].begin; k < ms->masters[m].end; ++k) {
      const MasterShapes::Shape& q = ms->shapes[k];
      if (q.layer != layer) continue;
      any_shape = true;
      shapes[m].push_back(obstruction(q));
    }
  std::vector<Pad> closed;
  if (lef_layers && blockages)
    for (const RoutingBlockage& b : d.routing_blockages())
      if (b.layer == layer) closed.push_back(obstruction(b));
  any = any || any_shape || !closed.empty();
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
  const auto emit = [&](const Rect& r, Dbu across, Dbu along, bool cell, auto&& f) {
    const Dbu a0 = std::max(along_lo, (horiz ? r.xlo : r.ylo) - along), a1 = std::min(along_hi, (horiz ? r.xhi : r.yhi) + along);
    const Dbu c0 = std::max(cross_lo, (horiz ? r.ylo : r.xlo) - across + (across > 0));
    const Dbu c1 = std::min(cross_hi, (horiz ? r.yhi : r.xhi) + across);
    if (a0 >= a1 || c0 >= c1) return;
    for (int l = lane_of(c0), e = lane_of(c1 - 1); l <= e; ++l) {
      const Dbu lo = cross_lo + l * lane_w, hi = l == lanes - 1 ? cross_hi : lo + lane_w;
      f(l, Band{static_cast<std::int32_t>(std::max(c0, lo) - lo), static_cast<std::int32_t>(std::min(c1, hi) - lo),
                static_cast<std::int32_t>(a0 - along_lo), static_cast<std::int32_t>(a1 - along_lo), cell});
    }
  };
  const auto each_shape = [&](auto&& f) {
    for (const Rect& r : boxes) emit(r, box_across, eol, true, f);
    for (const Pad& p : closed) emit(p.box, p.across, p.along, true, f);
    if (pg) {
      for (const auto& w : pg->wires)
        if (w.layer == layer) {
          const Pad p = pad(w.box);
          emit(p.box, p.across, p.along, false, f);
        }
      for (const auto& v : pg->vias)
        for (const Pad& p : pads[static_cast<std::size_t>(v.type)])
          emit({v.at.x + p.box.xlo, v.at.y + p.box.ylo, v.at.x + p.box.xhi, v.at.y + p.box.yhi}, p.across, p.along, false, f);
    }
    if (!any_shape) return;
    const auto master = d.cell_master_ids();
    par::parallel_for(0, std::min(master.size(), d.num_cells()), 1 << 13, [&](std::size_t first, std::size_t last) {
      for (std::size_t c = first; c < last; ++c) {
        const auto m = static_cast<std::size_t>(master[c]);
        if (master[c] < 0 || m >= shapes.size() || shapes[m].empty()) continue;
        const Cell& cell = d.cells()[c];
        if (cell.removed) continue;
        const Rect at = cell.bbox();
        for (const Pad& p : shapes[m]) {
          // The axes swap with the cell; the clearances belong to the wire.
          emit(MasterShapes::placed(p.box, ms->masters[m], cell.orient, {at.xlo, at.ylo}), p.across, p.along, true, f);
        }
      }
    });
  };
  // Bands by lane (counting sort). Cells come in parallel; the order within a
  // lane does not matter, it is sorted below.
  const auto next_of = [](std::size_t& n) { return std::atomic_ref<std::size_t>(n).fetch_add(1, std::memory_order_relaxed); };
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
    each([&](int l, const Band&) { next_of(b.begin[static_cast<std::size_t>(l) + 1]); });
    for (std::size_t l = 0; l < static_cast<std::size_t>(lanes); ++l) b.begin[l + 1] += b.begin[l];
    b.bands.resize(b.begin.back());
    std::vector<std::size_t> pos(b.begin.begin(), b.begin.end() - 1);
    each([&](int l, const Band& x) { b.bands[next_of(pos[static_cast<std::size_t>(l)])] = x; });
    return b;
  };
  Buckets metal = bucket(each_shape);

  const TrackCount tracks(d.tracks(), layer, li.dir);
  BlockedShare out;
  out.share.assign(g.size(), 0.0f);
  out.edge.assign(g.size(), 0.0f);
  if (metal_share) out.metal.assign(g.size(), 0.0f);

  // Joins sorted spans that touch, or whose gap no wire fits in (they have
  // the spacing of a wire's end).
  const auto closes = [&](const Span& x, const Span& y) { return y.a0 <= x.a1 || y.a0 - x.a1 < min_len; };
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
  par::parallel_for(0, static_cast<std::size_t>(lanes), 4, [&](std::size_t first_lane, std::size_t last_lane) {
    std::vector<double> lost(static_cast<std::size_t>(len)), lost_edge(static_cast<std::size_t>(len)), covered(static_cast<std::size_t>(len));
    std::vector<Group> groups;
    std::vector<Span> spans, now;
    std::vector<std::uint32_t> active;
    std::vector<std::int32_t> cuts;
    for (int l = static_cast<int>(first_lane); l < static_cast<int>(last_lane); ++l) {
      const std::span<Band> mb = metal.of(l);
      if (mb.empty()) continue;
      // Bands of one rail or strap share their positions across: merge each
      // such group along the layer once.
      std::sort(mb.begin(), mb.end(), [](const Band& x, const Band& y) { return std::tie(x.c0, x.c1, x.a0, x.a1, x.cell) < std::tie(y.c0, y.c1, y.a0, y.a1, y.cell); });
      groups.clear();
      spans.clear();
      cuts.clear();
      for (std::size_t i = 0; i < mb.size();) {
        Group gr{mb[i].c0, mb[i].c1, static_cast<std::uint32_t>(spans.size()), 0};
        for (; i < mb.size() && mb[i].c0 == gr.c0 && mb[i].c1 == gr.c1; ++i) {
          const Span s{mb[i].a0, mb[i].a1, mb[i].cell, mb[i].cell};
          if (spans.size() > gr.begin && closes(spans.back(), s)) spans.back().join(s);
          else spans.push_back(s);
        }
        gr.end = static_cast<std::uint32_t>(spans.size());
        groups.push_back(gr);
        cuts.push_back(gr.c0);
        cuts.push_back(gr.c1);
      }
      std::sort(cuts.begin(), cuts.end());
      cuts.erase(std::unique(cuts.begin(), cuts.end()), cuts.end());

      const Dbu lo = cross_lo + l * lane_w, hi = l == lanes - 1 ? cross_hi : lo + lane_w;
      const bool by_length = !tracks.any(lo, hi);
      std::fill(lost.begin(), lost.end(), 0.0);
      std::fill(lost_edge.begin(), lost_edge.end(), 0.0);
      std::fill(covered.begin(), covered.end(), 0.0);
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
        if (active.size() > 1) std::sort(now.begin(), now.end(), [](const Span& x, const Span& y) { return x.a0 < y.a0; });
        // Metal or a closed gap in [a0, a1): no wire passes, so these tracks
        // lose the halves it is in. Where the metal of a cell starts or ends
        // in a GCell whose center it covers, that half stays: a wire can come
        // up to it, and the next edge is lost anyway. Spans come in order.
        int done = 0, done_edge = 0;
        const auto cut = [&](const Span& s) {
          const Dbu a0 = s.a0, a1 = s.a1;
          if (metal_share)
            for (int i = half_of(a0) / 2; i <= half_of(a1 - 1) / 2; ++i) {
              const Dbu c_lo = half_at(2 * i), c_hi = half_at(2 * i + 2);
              covered[static_cast<std::size_t>(i)] += n * static_cast<double>(std::min(a1, c_hi) - std::max(a0, c_lo)) / static_cast<double>(c_hi - c_lo);
            }
          int first = half_of(a0), last = half_of(a1 - 1);
          const bool from = s.cell0 && first % 2 == 0 && last > first && a0 > half_at(first);
          const bool to = s.cell1 && last % 2 == 1 && last > first && a1 < half_at(last + 1);
          if (!(from && to && last == first + 1)) first += from, last -= to;
          for (int h = std::max(done, first); h <= last; ++h) {
            lost[static_cast<std::size_t>(h / 2)] += 0.5 * n;
            done = h + 1;
            // Halves 2i + 1 and 2i + 2 lie between the centers of GCells i and i + 1.
            if (const int e = (h - 1) / 2; h > 0 && e >= done_edge) {
              lost_edge[static_cast<std::size_t>(e)] += n;
              done_edge = e + 1;
            }
          }
        };
        Span cur = now.front();
        for (std::size_t i = 1; i < now.size(); ++i) {
          if (closes(cur, now[i])) {
            cur.join(now[i]);
          } else {
            cut(cur);
            cur = now[i];
          }
        }
        cut(cur);
      }
      const double total = tracks.count(lo, hi, by_length);
      const auto part = [&](double x) {
        const double f = std::clamp(x / total, 0.0, 1.0);
        return f > 1.0 - 1e-6 ? 1.0f : static_cast<float>(f);
      };
      for (int i = 0; i < len; ++i) {
        const std::size_t at = horiz ? g.index(i, l) : g.index(l, i);
        out.share[at] = part(lost[static_cast<std::size_t>(i)]);
        out.edge[at] = part(lost_edge[static_cast<std::size_t>(i)]);
        if (metal_share) out.metal[at] = part(covered[static_cast<std::size_t>(i)]);
      }
    }
  });
  return out;
}

}  // namespace hermes
