#include "hermes/place/legalizer.hpp"

#include "cell_gaps.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <numeric>
#include <cstdint>
#include <utility>
#include <vector>

namespace hermes {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

Dbu manhattan(Point a, Point b) { return std::llabs(a.x - b.x) + std::llabs(a.y - b.y); }

Rect grow(const Rect& r, Dbu d) { return {r.xlo - d, r.ylo - d, r.xhi + d, r.yhi + d}; }

bool is_movable_std(const Cell& c) { return !c.is_macro && c.movable(); }

}  // namespace

// ===========================================================================
// Macro legalization
// ===========================================================================

namespace {

/// The obstacles of macro legalization in a uniform grid of bins, so that a
/// position is checked against its neighborhood and not against everything.
class ObstacleGrid {
 public:
  ObstacleGrid(const Rect& area, std::size_t expected) : area_(area) {
    const Dbu n = std::clamp<Dbu>(static_cast<Dbu>(std::sqrt(static_cast<double>(expected))), 1, 256);
    bw_ = std::max<Dbu>(1, (area.width() + n - 1) / n);
    bh_ = std::max<Dbu>(1, (area.height() + n - 1) / n);
    n_ = static_cast<int>(n);
    bins_.resize(static_cast<std::size_t>(n) * static_cast<std::size_t>(n));
  }

  void add(const Rect& r) {
    for_bins(r, [&](std::size_t b) { bins_[b].push_back(r); });
  }

  /// If `r` overlaps an obstacle: true, with the smallest left and the largest
  /// right edge among those it overlaps.
  bool clash(const Rect& r, Dbu& left, Dbu& right) const {
    bool any = false;
    left = std::numeric_limits<Dbu>::max();
    right = std::numeric_limits<Dbu>::min();
    for_bins(r, [&](std::size_t b) {
      for (const Rect& o : bins_[b]) {
        if (!r.overlaps(o)) continue;
        any = true;
        left = std::min(left, o.xlo);
        right = std::max(right, o.xhi);
      }
    });
    return any;
  }

 private:
  // Anything outside the area counts to the bins at its edge.
  int bin_x(Dbu x) const { return static_cast<int>(std::clamp<Dbu>((x - area_.xlo) / bw_, 0, n_ - 1)); }
  int bin_y(Dbu y) const { return static_cast<int>(std::clamp<Dbu>((y - area_.ylo) / bh_, 0, n_ - 1)); }
  template <class F>
  void for_bins(const Rect& r, F&& f) const {
    const int x0 = bin_x(r.xlo), x1 = bin_x(r.xhi), y1 = bin_y(r.yhi);
    for (int y = bin_y(r.ylo); y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) f(static_cast<std::size_t>(y) * static_cast<std::size_t>(n_) + static_cast<std::size_t>(x));
  }

  Rect area_;
  Dbu bw_ = 1, bh_ = 1;
  int n_ = 1;
  std::vector<std::vector<Rect>> bins_;
};

}  // namespace

MacroLegalizeResult legalize_macros(Design& design, const MacroLegalizerOptions& opts) {
  MacroLegalizeResult res;
  design.own_cells();  // `cells` is read again after the moves.
  const auto cells = design.cells();
  const Rect& die = design.die();
  const Dbu rh = design.row_height();
  const bool snap = opts.snap_to_rows && rh > 0;

  // Obstacles: fixed cells (macros or not). Placed macros are appended.
  std::vector<Rect> placed;
  std::vector<Id> movable;
  for (Id i = 0; i < static_cast<Id>(cells.size()); ++i) {
    const Cell& c = cells[i];
    if (c.removed) continue;
    if (c.fixed) placed.push_back(c.bbox());
    else if (c.is_macro) movable.push_back(i);
  }
  if (opts.hard_blockages) placed.insert(placed.end(), design.hard_blockages().begin(), design.hard_blockages().end());
  // Largest first: big macros are hardest to fit; small ones fill the gaps.
  std::stable_sort(movable.begin(), movable.end(), [&](Id a, Id b) {
    return cells[a].width * cells[a].height > cells[b].width * cells[b].height;
  });

  ObstacleGrid grid(die, placed.size() + movable.size());
  for (const Rect& p : placed) grid.add(p);

  for (Id mi : movable) {
    const Cell& m = cells[mi];
    const Point target = m.loc;
    const Dbu w = m.width, h = m.height;
    const Dbu xmax = std::max(die.xlo, die.xhi - w);
    const Dbu ymax = std::max(die.ylo, die.yhi - h);

    // Pass 1: the overlap-free position with the least displacement (ties: the
    // lowest, then the leftmost). In each row, taken outward from the target,
    // it is the first free x on either side of the target; a blocked x jumps
    // straight past the obstacles that block it.
    Point best = target;
    Dbu best_cost = std::numeric_limits<Dbu>::max();
    bool found = false;
    const Dbu x0 = std::clamp(target.x, die.xlo, xmax);
    auto offer = [&](Dbu x, Dbu y) {
      const Dbu cost = manhattan({x, y}, target);
      if (cost > best_cost) return;
      if (cost == best_cost && (y != best.y ? y > best.y : x >= best.x)) return;
      best = {x, y};
      best_cost = cost;
      found = true;
    };
    auto try_row = [&](Dbu y) {
      const Dbu dy = std::llabs(y - target.y);
      const Dbu reach = best_cost - dy;  // An x further away cannot win.
      const Dbu ylo = y - opts.halo, yhi = y + h + opts.halo;
      Dbu left = 0, right = 0;
      auto blocked = [&](Dbu x) { return grid.clash({x - opts.halo, ylo, x + w + opts.halo, yhi}, left, right); };
      if (!blocked(x0)) return offer(x0, y);
      Dbu lx = left - opts.halo - w, rx = right + opts.halo;
      while (lx >= die.xlo && std::llabs(lx - target.x) <= reach) {
        if (!blocked(lx)) { offer(lx, y); break; }
        lx = left - opts.halo - w;
      }
      while (rx <= xmax && std::llabs(rx - target.x) <= reach) {
        if (!blocked(rx)) { offer(rx, y); break; }
        rx = right + opts.halo;
      }
    };
    if (snap) {
      const Dbu ytop = std::max(die.ylo, row_floor(ymax, die.ylo, rh));
      Dbu down = std::clamp(row_floor(target.y, die.ylo, rh), die.ylo, ytop);
      Dbu up = down + rh;
      while (down >= die.ylo || up <= ytop) {
        const bool lower = up > ytop || (down >= die.ylo && std::llabs(down - target.y) <= std::llabs(up - target.y));
        Dbu& y = lower ? down : up;
        if (std::llabs(y - target.y) > best_cost) break;
        try_row(y);
        y += lower ? -rh : rh;
      }
    } else {
      // Without rows, y is the target's own or the edge of an obstacle.
      std::vector<Dbu> ys{target.y, die.ylo, die.yhi - h};
      for (const Rect& p : placed) {
        ys.push_back(p.yhi + opts.halo);
        ys.push_back(p.ylo - opts.halo - h);
      }
      for (Dbu& y : ys) y = std::clamp(y, die.ylo, ymax);
      std::sort(ys.begin(), ys.end(), [&](Dbu a, Dbu b) {
        const Dbu da = std::llabs(a - target.y), db = std::llabs(b - target.y);
        return da != db ? da < db : a < b;
      });
      ys.erase(std::unique(ys.begin(), ys.end()), ys.end());
      for (Dbu y : ys) {
        if (std::llabs(y - target.y) > best_cost) break;
        try_row(y);
      }
    }
    // Pass 2 (only if there is none): the obstacle edge position with the
    // least total overlap, then displacement.
    if (!found) {
      std::vector<Dbu> xs{target.x, die.xlo, die.xhi - w};
      std::vector<Dbu> ys{target.y, die.ylo, die.yhi - h};
      for (const Rect& p : placed) {
        xs.push_back(p.xhi + opts.halo);
        xs.push_back(p.xlo - opts.halo - w);
        ys.push_back(p.yhi + opts.halo);
        ys.push_back(p.ylo - opts.halo - h);
      }
      for (Dbu& x : xs) x = std::clamp(x, die.xlo, xmax);
      if (snap) {
        // Row-aligned macro rows: try the grid point on either side of each y.
        std::vector<Dbu> snapped;
        snapped.reserve(ys.size() * 2);
        for (Dbu y : ys) {
          snapped.push_back(row_floor(y, die.ylo, rh));
          snapped.push_back(row_ceil(y, die.ylo, rh));
        }
        ys = std::move(snapped);
        const Dbu ymax_aligned = row_floor(ymax, die.ylo, rh);
        for (Dbu& y : ys) y = std::clamp(y, die.ylo, std::max(die.ylo, ymax_aligned));
      } else {
        for (Dbu& y : ys) y = std::clamp(y, die.ylo, ymax);
      }
      std::sort(xs.begin(), xs.end());
      xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
      std::sort(ys.begin(), ys.end());
      ys.erase(std::unique(ys.begin(), ys.end()), ys.end());
      Dbu best_ov = std::numeric_limits<Dbu>::max();
      for (Dbu y : ys) {
        for (Dbu x : xs) {
          const Rect r{x, y, x + w, y + h};
          Dbu ov = 0;
          for (const Rect& o : placed) ov += r.overlap_area(o);
          const Dbu cost = manhattan({x, y}, target);
          if (ov < best_ov || (ov == best_ov && cost < best_cost)) {
            best_ov = ov; best_cost = cost; best = {x, y};
          }
        }
      }
      ++res.unresolved;
    }

    design.move_cell(mi, best);
    placed.push_back(m.bbox());
    grid.add(placed.back());
    ++res.moved;
    const Dbu d = manhattan(best, target);
    res.total_displacement += static_cast<double>(d);
    res.max_displacement = std::max(res.max_displacement, d);
  }
  return res;
}

// ===========================================================================
// Standard-cell legalization
// ===========================================================================

namespace {

/// Snaps `x` onto the site grid {origin + k * step}: down, up or nearest.
Dbu grid_floor(Dbu x, Dbu origin, Dbu step) { return row_floor(x, origin, step); }
Dbu grid_ceil(Dbu x, Dbu origin, Dbu step) { return row_ceil(x, origin, step); }
Dbu grid_round(double x, Dbu origin, Dbu step) {
  const double k = std::floor((x - static_cast<double>(origin)) / static_cast<double>(step) + 0.5);
  return origin + static_cast<Dbu>(k) * step;
}

/// Cells packed without free space between them (only the gaps they need).
struct Cluster {
  double e = 0;      ///< Total weight.
  double q = 0;      ///< Weighted sum of (target x - offset in cluster).
  Dbu w = 0;         ///< Total width: site-rounded cells and the gaps between them.
  double x = 0;      ///< Optimal (clamped, continuous) left edge.
  Dbu gap = 0;       ///< Gap needed before its first cell (0 if first in the segment).
  Dbu lo = 0, hi = 0;  ///< Limits for its left edge and its right edge.
  int first = 0;     ///< Index into Segment::cells of the first cell.
};

/// A free span of one row. Cells sit on its site grid {origin + k * step};
/// lo and hi are on that grid.
struct Segment {
  Dbu lo = 0, hi = 0;          ///< Free span [lo, hi).
  Dbu origin = 0, step = 1;    ///< Site grid.
  Dbu pad = 0;                 ///< Padding between std cells (0 once relaxed).
  /// Nearest obstacles on either side (kInvalidId = none) and their facing edge.
  Id left_nb = kInvalidId, right_nb = kInvalidId;
  Dbu left_x = 0, right_x = 0;
  Dbu used = 0;                ///< Cells and the gaps between them.
  Dbu tight = 0;               ///< The same without padding.
  std::vector<Id> cells;       ///< In insertion (= left-to-right) order.
  std::vector<Dbu> widths;     ///< Site-rounded width of each cell.
  std::vector<double> targets;  ///< x each cell wants.
  std::vector<Dbu> gaps;       ///< Gap before each cell (0 for the first).
  std::vector<Cluster> clusters;
};

/// One row span from the floorplan (a DEF ROW / Bookshelf subrow, clipped to
/// the window), before obstacles are cut out.
struct Span {
  Dbu lo = 0, hi = 0, origin = 0, step = 1, pad = 0;
};

/// Part of a row covered by a cell that does not move.
struct Block {
  Dbu lo = 0, hi = 0;
  Id cell = kInvalidId;
  bool operator<(const Block& o) const {
    return lo != o.lo ? lo < o.lo : (hi != o.hi ? hi < o.hi : cell < o.cell);
  }
};

struct LRow {
  Dbu y = 0, h = 0;
  std::vector<Span> spans;           ///< Sorted by lo.
  std::vector<Block> blocked;        ///< Obstacles.
  std::vector<Segment> segs;         ///< Sorted by lo, disjoint.
};

class RowLegalizer {
 public:
  /// `in_set[i]` marks the cells being legalized; every other live cell that
  /// overlaps `window` is an obstacle (opts.obstacles lists them if given). Only rows fully inside `window` are used.
  RowLegalizer(const Design& d, Dbu rh, const Rect& window, const std::vector<std::uint8_t>& in_set,
               const CellLegalizerOptions& opts)
      : d_(d), edge_(d), rh_(rh), width_weight_(opts.width_weight) {
    build_rows(window, opts.snap_to_sites, std::max(0, opts.padding_sites));
    // Cells just outside the window still need their gap to the ones inside.
    Dbu reach = edge_.max();
    for (const LRow& r : rows_)
      for (const Span& s : r.spans) reach = std::max(reach, s.pad);
    const Rect near{window.xlo - reach, window.ylo, window.xhi + reach, window.yhi};
    const auto cells = d.cells();
    if (opts.obstacles) {
      for (Id i : *opts.obstacles)
        if (const Rect b = cells[i].bbox(); b.overlaps(near)) add_obstacle(b, i);
    } else {
      for (Id i = 0; i < static_cast<Id>(cells.size()); ++i) {
        const Cell& c = cells[i];
        if (c.removed || in_set[i]) continue;
        const Rect b = c.bbox();
        if (b.overlaps(near)) add_obstacle(b, i);
      }
    }
    if (opts.hard_blockages)
      for (Rect b : d.hard_blockages()) {
        // An obstacle without a cell needs no gap. Where cell edge spacing
        // reaches across it, it is widened to that spacing.
        if (b.width() <= 0) continue;
        b.xhi = std::max(b.xhi, b.xlo + edge_.max());
        if (b.overlaps(near)) add_obstacle(b, kInvalidId);
      }
    for (int ri = 0; ri < num_rows(); ++ri) rebuild(ri);
  }

  int num_rows() const { return static_cast<int>(rows_.size()); }
  int relaxed_segments() const { return relaxed_; }
  int unpadded_cells() const {
    int n = unpadded_multi_;
    if (relaxed_ > 0)
      for (const LRow& row : rows_)
        for (const Segment& s : row.segs)
          if (s.pad == 0) n += static_cast<int>(s.cells.size());
    return n;
  }

  /// Greedy nearest placement of a cell spanning `k` rows; becomes an
  /// obstacle. Gives up its padding only if it fits nowhere with it.
  bool place_multi_row(Id ci, int k, bool may_relax) {
    if (place_multi_row_padded(ci, k, true)) return true;
    if (!may_relax || !place_multi_row_padded(ci, k, false)) return false;
    ++unpadded_multi_;
    return true;
  }

  /// If cells of total width `width` (`count` of them) cannot all have their
  /// padding, takes it from just enough segments, spread evenly over the rows.
  void relax_overfull(Dbu width, std::size_t count) {
    double room = 0, pad = 0;
    std::size_t n = 0;
    for (const LRow& row : rows_)
      for (const Segment& s : row.segs) {
        room += static_cast<double>(s.hi - s.lo);
        pad += static_cast<double>(s.pad);
        ++n;
      }
    if (n == 0 || pad <= 0) return;
    const double want = pad / static_cast<double>(n) * static_cast<double>(count);
    const double excess = static_cast<double>(width) + want - room;
    if (excess <= 0) return;
    const double share = std::min(1.0, 1.05 * excess / want);
    double acc = 0;
    for (LRow& row : rows_)
      for (Segment& s : row.segs) {
        acc += share;
        if (acc >= 1.0 && s.pad > 0) {
          acc -= 1.0;
          s.pad = 0;
          ++relaxed_;
        }
      }
  }

  /// Places one single-row cell into the best row/segment; returns false if
  /// no segment has room.
  bool place(Id ci) {
    const Cell& c = d_.cell(ci);
    const double tx = static_cast<double>(c.loc.x);
    double best = kInf;
    Segment* seg = nullptr;
    const double wt = weight(c);
    search(c, best, [&](Segment& s, double dy) {
      const double cost = dy + trial(s, ci, rounded(c.width, s.step), tx, wt, best - dy);
      if (cost < best) {
        best = cost;
        seg = &s;
      }
    });
    if (!seg) return false;
    commit(*seg, ci, rounded(c.width, seg->step), tx, wt);
    return true;
  }

  /// For a cell with no room anywhere: takes the padding out of the nearest
  /// segment that then has room for it.
  bool place_relaxed(Id ci) {
    const Cell& c = d_.cell(ci);
    const double tx = static_cast<double>(c.loc.x);
    double best = kInf;
    Segment* seg = nullptr;
    search(c, best, [&](Segment& s, double dy) {
      if (s.pad == 0) return;
      const Dbu w = rounded(c.width, s.step);
      const Dbu pad = std::exchange(s.pad, 0);
      const Dbu lo = left_limit(s, s.cells.empty() ? ci : s.cells.front());
      const Dbu hi = right_limit(s, ci);
      const Dbu g = s.cells.empty() ? 0 : gap_after(s, ci);
      s.pad = pad;
      if (hi - lo < s.tight + g + w) return;
      const double x = std::clamp(tx, static_cast<double>(s.lo), static_cast<double>(std::max(s.lo, s.hi - w)));
      const double cost = dy + std::fabs(x - tx);
      if (cost < best) {
        best = cost;
        seg = &s;
      }
    });
    if (!seg) return false;
    relax(*seg);
    commit(*seg, ci, rounded(c.width, seg->step), tx, weight(c));
    return true;
  }

  /// Final locations of every placed cell (multi-row first, then rows).
  void results(std::vector<std::pair<Id, Point>>& out) const {
    out.insert(out.end(), multi_.begin(), multi_.end());
    for (const LRow& row : rows_) {
      for (const Segment& s : row.segs) {
        for (std::size_t k = 0; k < s.clusters.size(); ++k) {
          const Cluster& cl = s.clusters[k];
          const int end = k + 1 < s.clusters.size() ? s.clusters[k + 1].first
                                                    : static_cast<int>(s.cells.size());
          // Snapping to the grid is monotone and cluster widths and gaps are
          // whole sites, so cluster order (and thus legality) survives.
          Dbu x = grid_round(cl.x, s.origin, s.step);
          x = std::clamp(x, cl.lo, cl.hi - cl.w);
          for (int i = cl.first; i < end; ++i) {
            if (i > cl.first) x += s.gaps[i];
            out.emplace_back(s.cells[i], Point{x, row.y});
            x += s.widths[i];
          }
        }
      }
    }
  }

 private:
  static Dbu rounded(Dbu w, Dbu step) { return (w + step - 1) / step * step; }
  double weight(const Cell& c) const {
    return width_weight_ > 0.0 ? 1.0 + width_weight_ * (static_cast<double>(c.width) / rh_) : 1.0;
  }

  /// Whole-site gap between the last cell of `s` and `c` placed after it.
  Dbu gap_after(const Segment& s, Id c) const { return edge_.any() ? rounded(std::max(s.pad, edge_gap(s, c)), s.step) : s.pad; }
  /// The part of it that cell edge spacing needs. A rule also holds across a
  /// cell narrower than its spacing, so this looks past the last cell.
  Dbu edge_gap(const Segment& s, Id c) const {
    Dbu g = 0, between = 0;
    for (std::size_t k = s.cells.size(); k-- > 0 && between < edge_.max();) {
      g = std::max(g, edge_(s.cells[k], c) - between);
      between += s.widths[k] + s.gaps[k];
    }
    return g;
  }
  /// Extra distance to an obstacle too narrow to separate the cells on its
  /// two sides: what lies behind it then counts as well.
  Dbu narrow_gap(Id nb) const { return std::max<Dbu>(0, edge_.max() - d_.cells()[nb].width); }
  /// Gap to an obstacle: padding is kept to std cells, not to macros.
  Dbu obstacle_pad(const Segment& s, Id nb) const { return d_.cells()[nb].is_macro ? 0 : s.pad; }
  /// Lowest left edge of `c` as the first cell of `s` ...
  Dbu left_limit(const Segment& s, Id c) const {
    if (s.left_nb == kInvalidId) return s.lo;
    const Dbu g = std::max(obstacle_pad(s, s.left_nb), edge_.any() ? std::max(edge_(s.left_nb, c), narrow_gap(s.left_nb)) : 0);
    return g == 0 ? s.lo : std::max(s.lo, grid_ceil(s.left_x + g, s.origin, s.step));
  }
  /// ... and highest right edge (site-rounded) of `c` as the last one.
  Dbu right_limit(const Segment& s, Id c) const {
    if (s.right_nb == kInvalidId) return s.hi;
    const Dbu g = std::max(obstacle_pad(s, s.right_nb), edge_.any() ? std::max(edge_(c, s.right_nb), narrow_gap(s.right_nb)) : 0);
    return g == 0 ? s.hi : std::min(s.hi, grid_floor(s.right_x - g, s.origin, s.step));
  }

  /// Calls visit(segment, dy) for the segments that may beat `best` (a
  /// distance the visitor lowers), nearest row first.
  template <class Visit>
  void search(const Cell& c, double& best, Visit&& visit) {
    const double tx = static_cast<double>(c.loc.x);
    const double ty = static_cast<double>(c.loc.y);
    const int n = num_rows();
    if (n == 0) return;
    // Nearest row by y.
    auto it = std::lower_bound(rows_.begin(), rows_.end(), c.loc.y,
                               [](const LRow& r, Dbu y) { return r.y < y; });
    int r0 = static_cast<int>(it - rows_.begin());
    if (r0 == n || (r0 > 0 && ty - static_cast<double>(rows_[r0 - 1].y) <
                                  static_cast<double>(rows_[r0].y) - ty)) {
      r0 = std::max(0, r0 - 1);
    }
    auto try_seg = [&](Segment& s, double dy) {
      const Dbu w = rounded(c.width, s.step);
      if (s.hi - s.lo < w) return;
      const double lo = static_cast<double>(s.lo), hi = static_cast<double>(s.hi - w);
      const double dx = tx < lo ? lo - tx : (tx > hi ? tx - hi : 0.0);
      if (dy + dx < best) visit(s, dy);
    };
    auto try_row = [&](LRow& row, double dy) {
      if (c.height > row.h) return;
      const int ns = static_cast<int>(row.segs.size());
      // First segment whose lo is right of the target; scan both ways.
      const int k = static_cast<int>(std::upper_bound(row.segs.begin(), row.segs.end(), c.loc.x,
                                                      [](Dbu x, const Segment& s) { return x < s.lo; }) -
                                     row.segs.begin());
      for (int si = k - 1; si >= 0; --si) {
        const double dx = std::max(0.0, tx - static_cast<double>(row.segs[si].hi));
        if (dy + dx >= best) break;
        try_seg(row.segs[si], dy);
      }
      for (int si = k; si < ns; ++si) {
        const double dx = std::max(0.0, static_cast<double>(row.segs[si].lo) - tx);
        if (dy + dx >= best) break;
        try_seg(row.segs[si], dy);
      }
    };
    // Search outward from the nearest row; stop once vertical distance alone
    // exceeds the best cost found.
    for (int k = 0; k < n; ++k) {
      bool any = false;
      for (int ri : {r0 - k, r0 + k}) {
        if (ri < 0 || ri >= n) continue;
        const double dy = std::fabs(static_cast<double>(rows_[ri].y) - ty);
        if (dy >= best) continue;
        any = true;
        try_row(rows_[ri], dy);
        if (k == 0) break;
      }
      if (!any && best < kInf) break;
    }
  }

  bool place_multi_row_padded(Id ci, int k, bool padded) {
    const Cell& c = d_.cell(ci);
    const Point t = c.loc;
    double best = kInf;
    Point bp{};
    std::vector<Span> inter, next;
    // The free spans of row r for this cell, gaps to its neighbors taken off.
    auto spans_of = [&](int r, std::vector<Span>& out) {
      out.clear();
      for (Segment& s : rows_[r].segs) {
        const Dbu pad = s.pad;
        if (!padded) s.pad = 0;
        const Dbu lo = left_limit(s, ci), hi = right_limit(s, ci);
        s.pad = pad;
        if (hi > lo) out.push_back({lo, hi, s.origin, s.step, 0});
      }
    };
    std::vector<Span> row_spans;
    for (int r0 = 0; r0 + k <= num_rows(); ++r0) {
      const double dy = std::fabs(static_cast<double>(rows_[r0].y - t.y));
      if (dy >= best) continue;
      // Rows r0 .. r0+k-1 must be stacked without gaps.
      bool stacked = true;
      for (int r = r0 + 1; r < r0 + k; ++r) {
        if (rows_[r].y != rows_[r - 1].y + rows_[r - 1].h) { stacked = false; break; }
      }
      if (!stacked) continue;
      spans_of(r0, inter);
      for (int r = r0 + 1; r < r0 + k && !inter.empty(); ++r) {
        next.clear();
        spans_of(r, row_spans);
        for (const Span& a : inter) {
          for (const Span& s : row_spans) {
            const Dbu lo = std::max(a.lo, s.lo), hi = std::min(a.hi, s.hi);
            if (hi > lo) next.push_back({lo, hi, a.origin, a.step, 0});
          }
        }
        std::swap(inter, next);
      }
      for (const Span& a : inter) {
        const Dbu lo = grid_ceil(a.lo, a.origin, a.step);
        const Dbu hi = grid_floor(a.hi - c.width, a.origin, a.step);  // last legal x
        if (hi < lo) continue;
        const Dbu x = std::clamp(grid_round(static_cast<double>(t.x), a.origin, a.step), lo, hi);
        const double cost = std::hypot(dy, static_cast<double>(x - t.x));
        if (cost < best) { best = cost; bp = {x, rows_[r0].y}; }
      }
    }
    if (best == kInf) return false;
    multi_.emplace_back(ci, bp);
    for (int r = 0; r < num_rows(); ++r) {
      const Dbu y = rows_[r].y;
      if (bp.y < y + rows_[r].h && y < bp.y + c.height) {
        auto& b = rows_[r].blocked;
        const Block nb{bp.x, bp.x + c.width, ci};
        b.insert(std::upper_bound(b.begin(), b.end(), nb), nb);
        rebuild(r);
      }
    }
    return true;
  }

  void build_rows(const Rect& win, bool snap, int padding_sites) {
    const auto rows = d_.rows();
    std::vector<std::pair<Dbu, Span>> spans;  // (y, span), height = rh_ unless rows say
    std::vector<std::pair<Dbu, Dbu>> heights;
    if (!rows.empty()) {
      for (const Row& r : rows) {
        const Dbu h = r.site_height > 0 ? r.site_height : rh_;
        if (r.origin.y < win.ylo || r.origin.y + h > win.yhi) continue;
        const Dbu step = snap && r.site_step > 0 ? r.site_step : 1;
        Span s{std::max(r.origin.x, win.xlo), std::min(r.xhi(), win.xhi), r.origin.x, step,
               padding_sites * std::max<Dbu>(0, r.site_step)};
        if (s.hi <= s.lo) continue;
        spans.push_back({r.origin.y, s});
        heights.push_back({r.origin.y, h});
      }
    } else {
      // No floorplan rows: rows of height rh_ from the die's bottom edge.
      // There are no sites then, so no padding either.
      const Rect& die = d_.die();
      const Dbu n = die.height() / rh_;
      for (Dbu k = 0; k < n; ++k) {
        const Dbu y = die.ylo + k * rh_;
        if (y < win.ylo || y + rh_ > win.yhi) continue;
        Span s{std::max(die.xlo, win.xlo), std::min(die.xhi, win.xhi), die.xlo, 1, 0};
        if (s.hi <= s.lo) continue;
        spans.push_back({y, s});
        heights.push_back({y, rh_});
      }
    }
    std::stable_sort(spans.begin(), spans.end(), [](const auto& a, const auto& b) {
      return a.first != b.first ? a.first < b.first : a.second.lo < b.second.lo;
    });
    std::sort(heights.begin(), heights.end());
    for (const auto& [y, s] : spans) {
      if (rows_.empty() || rows_.back().y != y) {
        LRow r;
        r.y = y;
        r.h = std::lower_bound(heights.begin(), heights.end(), std::pair<Dbu, Dbu>{y, 0})->second;
        rows_.push_back(std::move(r));
      }
      auto& have = rows_.back().spans;
      // Abutting rows on one site grid are one row (gaps count across the seam).
      if (!have.empty() && have.back().hi == s.lo && have.back().step == s.step && have.back().pad == s.pad &&
          (s.origin - have.back().origin) % s.step == 0) {
        have.back().hi = s.hi;
      } else {
        have.push_back(s);
      }
    }
  }

  void add_obstacle(const Rect& r, Id cell) {
    // Rows are sorted by y: find the first row that can overlap.
    auto it = std::lower_bound(rows_.begin(), rows_.end(), r.ylo,
                               [](const LRow& row, Dbu y) { return row.y + row.h <= y; });
    for (; it != rows_.end() && it->y < r.yhi; ++it) {
      if (r.ylo < it->y + it->h) it->blocked.push_back({r.xlo, r.xhi, cell});
    }
  }

  /// Cuts the row's spans into free segments around its obstacles.
  void rebuild(int ri) {
    LRow& row = rows_[ri];
    if (!std::is_sorted(row.blocked.begin(), row.blocked.end())) {
      std::sort(row.blocked.begin(), row.blocked.end());
    }
    row.segs.clear();
    for (const Span& sp : row.spans) {
      // `left` = the obstacle reaching furthest right so far.
      Block left{std::numeric_limits<Dbu>::min(), std::numeric_limits<Dbu>::min(), kInvalidId};
      auto add = [&](Dbu a, Dbu b, const Block* right) {
        Segment s;
        s.origin = sp.origin;
        s.step = sp.step;
        s.pad = sp.pad;
        s.lo = grid_ceil(a, sp.origin, sp.step);
        s.hi = grid_floor(b, sp.origin, sp.step);
        s.left_nb = left.cell;
        s.left_x = left.hi;
        if (right) {
          s.right_nb = right->cell;
          s.right_x = right->lo;
        }
        if (s.hi > s.lo) row.segs.push_back(std::move(s));
      };
      bool open = true;
      for (const Block& b : row.blocked) {
        const Dbu from = std::max(sp.lo, left.hi);
        if (b.lo > from) add(from, std::min(b.lo, sp.hi), &b);
        if (b.hi > left.hi) left = b;
        if (b.lo >= sp.hi || left.hi >= sp.hi) {
          open = false;
          break;
        }
      }
      if (open) {
        const Dbu from = std::max(sp.lo, left.hi);
        if (from < sp.hi) add(from, sp.hi, nullptr);
      }
    }
  }

  /// Left edge of the lowest-cost position of cluster `c`. Its cells fit, so
  /// lo <= hi - w whenever it cannot merge any further.
  static double optimum(const Cluster& c) {
    return std::max(static_cast<double>(c.lo), std::min(c.q / c.e, static_cast<double>(c.hi - c.w)));
  }
  /// `next` becomes the tail of `c`.
  static void absorb(Cluster& c, const Cluster& next) {
    const double off = static_cast<double>(c.w + next.gap);
    c.q += next.q - next.e * off;
    c.e += next.e;
    c.w += next.gap + next.w;
    c.hi = next.hi;
  }
  static bool touches(const Cluster& c, const Cluster& next) {
    return c.x + static_cast<double>(c.w + next.gap) > next.x;
  }

  /// The new cell as a cluster of its own at the end of `s`; false if `s`
  /// has no room for it.
  bool single(const Segment& s, Id ci, Dbu w, double tx, double wt, Cluster& c) const {
    c.hi = right_limit(s, ci);
    c.gap = s.cells.empty() ? 0 : gap_after(s, ci);
    c.lo = s.cells.empty() ? left_limit(s, ci) : s.lo;
    const Dbu lo = s.clusters.empty() ? c.lo : s.clusters.front().lo;
    if (c.hi - lo < s.used + c.gap + w) return false;
    c.e = wt;
    c.q = wt * tx;
    c.w = w;
    c.x = optimum(c);
    return true;
  }

  /// Distance moved in x, summed over the segment, that appending the cell
  /// adds: its own and the change for the cells it pushes aside. Gives up
  /// (returns kInf) once that must reach `limit`, or without room. Does not
  /// change `s`.
  double trial(const Segment& s, Id ci, Dbu w, double tx, double wt, double limit) const {
    Cluster c;
    if (!single(s, ci, w, tx, wt, c)) return kInf;
    std::size_t k = s.clusters.size();
    for (; k > 0 && touches(s.clusters[k - 1], c); --k) {
      Cluster p = s.clusters[k - 1];
      absorb(p, c);
      p.x = optimum(p);
      c = p;
    }
    double cost = std::fabs(c.x + static_cast<double>(c.w - w) - tx);
    if (k == s.clusters.size() || cost >= limit) return cost;
    // The cells of clusters k, k + 1, ... now follow each other from c.x on.
    double push = 0;
    double at = c.x;
    for (std::size_t n = k; n < s.clusters.size(); ++n) {
      const Cluster& o = s.clusters[n];
      const std::size_t end = n + 1 < s.clusters.size() ? static_cast<std::size_t>(s.clusters[n + 1].first) : s.cells.size();
      double was = o.x;
      for (std::size_t i = static_cast<std::size_t>(o.first); i < end; ++i) {
        if (i > static_cast<std::size_t>(s.clusters[k].first)) at += static_cast<double>(s.gaps[i]);
        if (i > static_cast<std::size_t>(o.first)) was += static_cast<double>(s.gaps[i]);
        push += std::fabs(at - s.targets[i]) - std::fabs(was - s.targets[i]);
        at += static_cast<double>(s.widths[i]);
        was += static_cast<double>(s.widths[i]);
      }
    }
    return cost + push;
  }

  /// Appends cell `ci` (rounded width `w`, target `tx`, weight `wt`) to `s`,
  /// which must have room for it.
  void commit(Segment& s, Id ci, Dbu w, double tx, double wt) const {
    Cluster c;
    single(s, ci, w, tx, wt, c);
    c.first = static_cast<int>(s.cells.size());
    s.tight += w + (s.cells.empty() || !edge_.any() ? 0 : rounded(edge_gap(s, ci), s.step));
    s.used += w + c.gap;
    s.cells.push_back(ci);
    s.widths.push_back(w);
    s.gaps.push_back(c.gap);
    s.targets.push_back(tx);
    s.clusters.push_back(c);
    while (s.clusters.size() > 1) {
      Cluster& p = s.clusters[s.clusters.size() - 2];
      if (!touches(p, s.clusters.back())) break;
      absorb(p, s.clusters.back());
      p.x = optimum(p);
      s.clusters.pop_back();
    }
  }

  /// Repacks a segment without padding.
  void relax(Segment& s) {
    std::vector<Id> cells = std::move(s.cells);
    s.cells.clear();
    s.widths.clear();
    s.gaps.clear();
    s.targets.clear();
    s.clusters.clear();
    s.used = s.tight = s.pad = 0;
    for (Id ci : cells) {
      const Cell& c = d_.cell(ci);
      commit(s, ci, rounded(c.width, s.step), static_cast<double>(c.loc.x), weight(c));
    }
    ++relaxed_;
  }

  const Design& d_;
  EdgeGaps edge_;
  Dbu rh_;
  double width_weight_;
  std::vector<LRow> rows_;
  std::vector<std::pair<Id, Point>> multi_;
  int relaxed_ = 0, unpadded_multi_ = 0;
};

Rect intersect(const Rect& a, const Rect& b) {
  return {std::max(a.xlo, b.xlo), std::max(a.ylo, b.ylo), std::min(a.xhi, b.xhi),
          std::min(a.yhi, b.yhi)};
}
bool empty_rect(const Rect& r) { return r.xhi <= r.xlo || r.yhi <= r.ylo; }

}  // namespace

Dbu legalizer_row_height(const Design& design) {
  Dbu rh = design.row_height();
  if (rh > 0) return rh;
  for (const Cell& c : design.cells()) {
    if (is_movable_std(c) && c.height > 0 && (rh <= 0 || c.height < rh)) rh = c.height;
  }
  return rh;
}

Dbu padding_width(const Design& design, int sites) {
  std::map<Dbu, std::int64_t> steps;
  for (const Row& r : design.rows()) steps[r.site_step] += r.num_sites;
  Dbu best = 0;
  std::int64_t n = 0;
  for (const auto& [step, count] : steps)
    if (step > 0 && count > n) {
      best = step;
      n = count;
    }
  return std::max(0, sites) * best;
}

CellLegalizeResult legalize_cells(Design& design, const CellLegalizerOptions& opts) {
  CellLegalizeResult res;
  design.own_cells();  // `cells` is read again after the moves.
  const auto cells = design.cells();
  const Rect& die = design.die();
  const Dbu rh = legalizer_row_height(design);
  if (rh <= 0) return res;  // No movable std cells.

  // The cells to legalize.
  const bool has_fence = !empty_rect(opts.fence);
  const Rect fence = has_fence ? intersect(opts.fence, die) : die;
  std::vector<Id> todo;
  if (!opts.cells.empty()) {
    for (Id ci : opts.cells) {
      if (ci >= 0 && ci < static_cast<Id>(cells.size()) && is_movable_std(cells[ci]) &&
          !cells[ci].removed) {
        todo.push_back(ci);
      }
    }
    std::sort(todo.begin(), todo.end());
    todo.erase(std::unique(todo.begin(), todo.end()), todo.end());
  } else {
    for (Id i = 0; i < static_cast<Id>(cells.size()); ++i) {
      const Cell& c = cells[i];
      if (c.removed || !is_movable_std(c)) continue;
      if (has_fence && !fence.contains(c.bbox().center())) continue;
      todo.push_back(i);
    }
  }
  if (todo.empty()) return res;
  std::vector<std::uint8_t> in_set(opts.obstacles ? 0 : cells.size(), 0);
  if (!opts.obstacles)
    for (Id ci : todo) in_set[ci] = 1;

  // Window: the fence, the die, or (a cell list without a fence) the cells'
  // bounding box plus a margin that doubles until everything fits.
  const bool windowed = !opts.cells.empty() && !has_fence;
  Rect window = fence;
  Dbu margin = 0;
  if (windowed) {
    Rect bb{std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::max(),
            std::numeric_limits<Dbu>::min(), std::numeric_limits<Dbu>::min()};
    Dbu maxw = 0;
    for (Id ci : todo) {
      const Rect b = cells[ci].bbox();
      bb = {std::min(bb.xlo, b.xlo), std::min(bb.ylo, b.ylo), std::max(bb.xhi, b.xhi),
            std::max(bb.yhi, b.yhi)};
      maxw = std::max(maxw, cells[ci].width);
    }
    margin = std::max<Dbu>(std::max(1, opts.window_margin_rows) * rh, 2 * maxw);
    window = intersect(grow(bb, margin), die);
  }

  std::vector<Point> orig(todo.size());
  for (std::size_t k = 0; k < todo.size(); ++k) orig[k] = cells[todo[k]].loc;

  std::vector<Id> single, multi;
  for (Id ci : todo) (cells[ci].height > rh ? multi : single).push_back(ci);
  // Multi-row cells first (largest first), then they block rows.
  std::stable_sort(multi.begin(), multi.end(), [&](Id a, Id b) {
    return cells[a].width * cells[a].height > cells[b].width * cells[b].height;
  });
  // Left to right by target x (ties by id for determinism).
  std::stable_sort(single.begin(), single.end(),
                   [&](Id a, Id b) { return cells[a].loc.x < cells[b].loc.x; });

  std::vector<std::pair<Id, Point>> placed;
  std::vector<Id> unplaced;
  Dbu single_width = 0;
  for (Id ci : single) single_width += cells[ci].width;
  for (;;) {
    ++res.attempts;
    const bool whole = window.xlo <= die.xlo && window.ylo <= die.ylo && window.xhi >= die.xhi &&
                       window.yhi >= die.yhi;
    // A cell list first looks for room with padding in two wider windows.
    const bool may_relax = !windowed || whole || res.attempts > 2;
    RowLegalizer lg(design, rh, window, in_set, opts);
    unplaced.clear();
    res.multi_row = 0;
    for (Id ci : multi) {
      const int k = static_cast<int>((cells[ci].height + rh - 1) / rh);
      ++res.multi_row;
      if (!lg.place_multi_row(ci, k, may_relax)) unplaced.push_back(ci);
    }
    if (may_relax) lg.relax_overfull(single_width, single.size());
    for (Id ci : single) {
      if (!lg.place(ci) && !(may_relax && lg.place_relaxed(ci))) unplaced.push_back(ci);
    }
    if (!unplaced.empty() && windowed && !whole) {
      margin *= 2;  // Not enough room nearby: widen the window and retry.
      window = intersect(grow(window, margin), die);
      continue;
    }
    placed.clear();
    lg.results(placed);
    res.unpadded = lg.unpadded_cells();
    res.unpadded_segments = lg.relaxed_segments();
    break;
  }

  // Write back in one batch.
  std::vector<Id> ids;
  std::vector<Point> locs;
  ids.reserve(placed.size() + unplaced.size());
  locs.reserve(placed.size() + unplaced.size());
  for (const auto& [ci, p] : placed) {
    ids.push_back(ci);
    locs.push_back(p);
  }
  for (Id ci : unplaced) {  // Left where they are, clamped into the fence.
    const Cell& c = cells[ci];
    ids.push_back(ci);
    locs.push_back({std::clamp(c.loc.x, fence.xlo, std::max(fence.xlo, fence.xhi - c.width)),
                    std::clamp(c.loc.y, fence.ylo, std::max(fence.ylo, fence.yhi - c.height))});
  }
  design.move_cells(ids, locs);
  res.legalized = static_cast<int>(placed.size());
  res.failed = static_cast<int>(unplaced.size());

  for (std::size_t k = 0; k < todo.size(); ++k) {
    const Dbu d = manhattan(cells[todo[k]].loc, orig[k]);
    res.total_displacement += static_cast<double>(d);
    res.max_displacement = std::max(res.max_displacement, d);
  }
  return res;
}
// ===========================================================================
// Legality check
// ===========================================================================

namespace {

/// Checks the cells of `order` for which ours(id) holds, against each other
/// and against the rest of `order`.
template <class Ours>
bool check_cells(const Design& design, Dbu row_height, const Rect& area, const char* outside, std::vector<Id> order,
                 Ours&& ours, std::string* why, bool hard_blockages) {
  const auto cells = design.cells();
  auto fail = [&](std::string msg) {
    if (why) *why = std::move(msg);
    return false;
  };
  auto name = [&](Id id) { return std::string(design.cell_name(id)); };
  // Floorplan rows by y (when the design has them): a movable std cell must
  // start on a row, inside one of its spans, on that span's site grid.
  std::vector<Row> rows(design.rows().begin(), design.rows().end());
  std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
    return a.origin.y != b.origin.y ? a.origin.y < b.origin.y : a.origin.x < b.origin.x;
  });
  auto on_row = [&](const Cell& c) {
    auto it = std::lower_bound(rows.begin(), rows.end(), c.loc.y,
                               [](const Row& r, Dbu y) { return r.origin.y < y; });
    for (; it != rows.end() && it->origin.y == c.loc.y; ++it) {
      const Dbu step = it->site_step > 0 ? it->site_step : 1;
      if (c.loc.x >= it->origin.x && c.loc.x + c.width <= it->xhi() &&
          (c.loc.x - it->origin.x) % step == 0) {
        return true;
      }
    }
    return false;
  };
  for (Id id : order) {
    if (!ours(id)) continue;
    const Cell& c = cells[id];
    const Rect b = c.bbox();
    if (b.xlo < area.xlo || b.ylo < area.ylo || b.xhi > area.xhi || b.yhi > area.yhi) {
      return fail("cell " + name(id) + " outside " + outside);
    }
    if (row_height > 0 && is_movable_std(c)) {
      if (!rows.empty()) {
        if (!on_row(c)) return fail("cell " + name(id) + " not on a row site");
      } else if ((c.loc.y - design.die().ylo) % row_height != 0) {
        return fail("cell " + name(id) + " not on a row");
      }
    }
  }
  if (const auto blockages = design.hard_blockages(); hard_blockages && !blockages.empty()) {
    ObstacleGrid grid(area, blockages.size());
    for (const Rect& b : blockages) grid.add(b);
    Dbu left = 0, right = 0;
    for (Id id : order)
      if (ours(id) && grid.clash(cells[id].bbox(), left, right)) return fail("cell " + name(id) + " on a hard placement blockage");
  }
  std::sort(order.begin(), order.end(),
            [&](Id a, Id b) { return cells[a].loc.x < cells[b].loc.x; });
  for (std::size_t i = 0; i < order.size(); ++i) {
    const Rect a = cells[order[i]].bbox();
    for (std::size_t j = i + 1; j < order.size(); ++j) {
      const Rect b = cells[order[j]].bbox();
      if (b.xlo >= a.xhi) break;
      if (a.overlaps(b) && (ours(order[i]) || ours(order[j]))) {
        return fail("cells " + name(order[i]) + " and " + name(order[j]) +
                    " overlap");
      }
    }
  }
  // Cell edge spacing, between row neighbors.
  if (const EdgeGaps edge(design); edge.any()) {
    for (std::size_t i = 0; i < order.size(); ++i) {
      const Rect a = cells[order[i]].bbox();
      for (std::size_t j = i + 1; j < order.size(); ++j) {
        const Rect b = cells[order[j]].bbox();
        if (b.xlo > a.xhi + edge.max()) break;
        if (b.xlo < a.xhi || b.ylo >= a.yhi || a.ylo >= b.yhi) continue;
        if (!ours(order[i]) && !ours(order[j])) continue;
        if (edge.rule(order[i], order[j]).violated_by(b.xlo - a.xhi)) {
          return fail("cells " + name(order[i]) + " and " + name(order[j]) + " break the cell edge spacing");
        }
      }
    }
  }
  return true;
}

}  // namespace

bool check_legal(const Design& design, Dbu row_height, std::string* why, bool hard_blockages) {
  const auto cells = design.cells();
  std::vector<Id> order;
  for (Id id = 0; id < static_cast<Id>(cells.size()); ++id) {
    if (!cells[id].removed) order.push_back(id);
  }
  // Fixed cells are input: pads may sit outside the die, and they may overlap.
  return check_cells(design, row_height, design.die(), "die", std::move(order), [&](Id id) { return !cells[id].fixed; }, why, hard_blockages);
}

bool check_legal(const Design& design, Dbu row_height, std::span<const Id> cells, std::span<const Id> around,
                 const Rect& area, std::string* why, bool hard_blockages) {
  std::vector<Id> order(cells.begin(), cells.end());
  order.insert(order.end(), around.begin(), around.end());
  return check_cells(design, row_height, area, "the region", std::move(order),
                     [&](Id id) { return std::binary_search(cells.begin(), cells.end(), id); }, why, hard_blockages);
}

Dbu legalizer_reach(const Design& design, int padding_sites) {
  Dbu r = EdgeGaps(design).max();
  for (const Row& row : design.rows()) r = std::max(r, std::max(0, padding_sites) * row.site_step);
  return r;
}

}  // namespace hermes
