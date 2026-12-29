#include "hermes/place/wirelength.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <vector>

#include "cell_gaps.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/place/legalizer.hpp"

namespace hermes {

namespace {

constexpr std::size_t kMaxNetPins = 100;

/// Everything in one row span, left to right.
struct RowCells {
  Dbu lo = 0, hi = 0, origin = 0, step = 1, pad = 0;
  std::vector<Id> cells;
};

class RowImprover {
 public:
  RowImprover(const Design& d, const std::vector<std::uint8_t>& may_move, const Rect& bounds, int padding_sites, bool hard_blockages)
      : d_(d), edge_(d), may_move_(may_move), bounds_(bounds) {
    x_.resize(d.num_cells());
    for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) x_[idx(i)] = d.cells()[idx(i)].loc.x;
    build_rows(padding_sites, hard_blockages);
  }

  bool sweep(WirelengthResult& res) {
    const int before = res.shifts + res.swaps;
    for (RowCells& r : rows_) {
      for (std::size_t k = 0; k < r.cells.size(); ++k) {
        if (!may_move_[idx(r.cells[k])]) continue;
        if (k + 1 < r.cells.size() && may_move_[idx(r.cells[k + 1])]) res.swaps += try_swap(r, k);
        res.shifts += try_shift(r, k);
      }
    }
    return res.shifts + res.swaps > before;
  }

  void moved(std::vector<Id>& ids, std::vector<Point>& locs) const {
    for (Id i = 0; i < static_cast<Id>(x_.size()); ++i) {
      const Cell& c = d_.cells()[idx(i)];
      if (x_[idx(i)] == c.loc.x) continue;
      ids.push_back(i);
      locs.push_back({x_[idx(i)], c.loc.y});
    }
  }

 private:
  static std::size_t idx(Id i) { return static_cast<std::size_t>(i); }
  Dbu width(Id c) const { return d_.cells()[idx(c)].width; }

  void build_rows(int padding_sites, bool hard_blockages) {
    const Rect& die = d_.die();
    std::vector<std::pair<Dbu, RowCells>> spans;  // by (y, lo)
    for (const Row& r : d_.rows()) {
      const Dbu step = std::max<Dbu>(1, r.site_step);
      spans.push_back({r.origin.y, {r.origin.x, r.xhi(), r.origin.x, step,
                                    std::max(0, padding_sites) * std::max<Dbu>(0, r.site_step), {}}});
    }
    if (const Dbu rh = legalizer_row_height(d_); spans.empty() && rh > 0) {
      for (Dbu y = die.ylo; y + rh <= die.yhi; y += rh) spans.push_back({y, {die.xlo, die.xhi, die.xlo, 1, 0, {}}});
    }
    std::sort(spans.begin(), spans.end(), [](const auto& a, const auto& b) {
      return a.first != b.first ? a.first < b.first : a.second.lo < b.second.lo;
    });
    std::vector<Dbu> ys;
    if (const auto blockages = hard_blockages ? sorted_blockages(d_, die) : std::vector<Rect>{}; !blockages.empty()) {
      const Dbu rh = legalizer_row_height(d_);
      std::vector<std::pair<Dbu, RowCells>> cut;
      for (const auto& [y, s] : spans)
        beside({s.lo, y, s.hi, y + rh}, blockages, [&](const Rect& p) {
          cut.push_back({y, s});
          cut.back().second.lo = p.xlo;
          cut.back().second.hi = p.xhi;
        });
      spans = std::move(cut);
    }
    for (auto& [y, s] : spans) {
      // Abutting rows on one site grid are one row, as in the legalizer.
      if (!ys.empty() && ys.back() == y && rows_.back().hi == s.lo && rows_.back().step == s.step &&
          (s.origin - rows_.back().origin) % s.step == 0) {
        rows_.back().hi = s.hi;
        continue;
      }
      ys.push_back(y);
      rows_.push_back(std::move(s));
    }
    // Every cell that touches a span, obstacles included. A cell also counts
    // as a neighbor just outside the span (its gap still matters).
    const Dbu rh = legalizer_row_height(d_);
    const auto cells = d_.cells();
    for (Id i = 0; i < static_cast<Id>(cells.size()); ++i) {
      const Cell& c = cells[idx(i)];
      if (c.removed || c.width <= 0 || c.height <= 0) continue;
      auto it = std::upper_bound(ys.begin(), ys.end(), c.loc.y - rh);
      for (auto k = static_cast<std::size_t>(it - ys.begin()); k < ys.size() && ys[k] < c.loc.y + c.height; ++k) {
        RowCells& r = rows_[k];
        const Dbu reach = std::max(r.pad, edge_.max());
        if (c.loc.x < r.hi + reach && c.loc.x + c.width > r.lo - reach) r.cells.push_back(i);
      }
    }
    for (RowCells& r : rows_)
      std::sort(r.cells.begin(), r.cells.end(), [&](Id a, Id b) {
        return x_[idx(a)] != x_[idx(b)] ? x_[idx(a)] < x_[idx(b)] : a < b;
      });
  }

  /// Free space needed between two neighbors.
  Dbu gap(const RowCells& r, Id left, Id right) const {
    const auto cells = d_.cells();
    const Dbu pad = cells[idx(left)].is_macro || cells[idx(right)].is_macro ? 0 : r.pad;
    return std::max(pad, edge_(left, right));
  }
  /// Range of legal x for `c` as entry k of the row (hi < lo: none).
  Dbu lowest(const RowCells& r, std::size_t k, Id c) const {
    Dbu lo = std::max(r.lo, bounds_.xlo);
    if (k > 0) {
      const Id p = r.cells[k - 1];
      lo = std::max(lo, x_[idx(p)] + width(p) + gap(r, p, c));
      // Edge rules also hold across a cell narrower than their spacing.
      for (std::size_t j = k - 1; edge_.any() && j-- > 0;) {
        const Dbu end = x_[idx(r.cells[j])] + width(r.cells[j]);
        if (end + edge_.max() <= lo) break;
        lo = std::max(lo, end + edge_(r.cells[j], c));
      }
    }
    return row_ceil(lo, r.origin, r.step);
  }
  Dbu highest(const RowCells& r, std::size_t k, Id c) const {
    Dbu hi = std::min(r.hi, bounds_.xhi);
    if (k + 1 < r.cells.size()) {
      const Id n = r.cells[k + 1];
      hi = std::min(hi, x_[idx(n)] - gap(r, c, n));
      for (std::size_t j = k + 2; edge_.any() && j < r.cells.size(); ++j) {
        const Dbu start = x_[idx(r.cells[j])];
        if (start - edge_.max() >= hi) break;
        hi = std::min(hi, start - edge_(c, r.cells[j]));
      }
    }
    return row_floor(hi - width(c), r.origin, r.step);
  }

  Dbu pin_x(Id pid) const {
    const Pin& p = d_.pins()[idx(pid)];
    return p.cell == kInvalidId ? p.offset.x : x_[idx(p.cell)] + p.offset.x;
  }

  /// Slides entry k to the x with the shortest wires in its gap. HPWL is
  /// convex in x, so that is the middle of its nets' interval ends.
  int try_shift(RowCells& r, std::size_t k) {
    const Id c = r.cells[k];
    const Dbu lo = lowest(r, k, c), hi = highest(r, k, c), x = x_[idx(c)];
    if (hi <= lo || x < lo || x > hi) return 0;
    ends_.clear();
    for (Id pid : d_.cell_pins(c)) {
      const Pin& p = d_.pins()[idx(pid)];
      if (p.net == kInvalidId) continue;
      const auto pins = d_.net_pins(p.net);
      if (pins.size() < 2 || pins.size() > kMaxNetPins) continue;
      Dbu a = std::numeric_limits<Dbu>::max(), b = std::numeric_limits<Dbu>::min();
      for (Id q : pins) {
        if (d_.pins()[idx(q)].cell == c) continue;
        const Dbu v = pin_x(q);
        a = std::min(a, v);
        b = std::max(b, v);
      }
      if (a > b) continue;  // all on this cell
      ends_.push_back(a - p.offset.x);
      ends_.push_back(b - p.offset.x);
    }
    if (ends_.empty()) return 0;
    std::sort(ends_.begin(), ends_.end());
    const Dbu m0 = ends_[ends_.size() / 2 - 1], m1 = ends_[ends_.size() / 2];
    if (x >= m0 && x <= m1) return 0;
    const Dbu want = std::clamp(x < m0 ? row_floor(m0, r.origin, r.step) : row_ceil(m1, r.origin, r.step), lo, hi);
    if (want == x) return 0;
    const Id one[] = {c};
    const std::int64_t before = wires(one);
    x_[idx(c)] = want;
    if (wires(one) < before) return 1;
    x_[idx(c)] = x;
    return 0;
  }

  /// Swaps entries k and k + 1 inside the span they cover now.
  int try_swap(RowCells& r, std::size_t k) {
    const Id a = r.cells[k], b = r.cells[k + 1];
    const Dbu xa = x_[idx(a)], xb = x_[idx(b)];
    const Dbu nb = std::max(xa, lowest(r, k, b));
    std::swap(r.cells[k], r.cells[k + 1]);
    const Dbu right = std::min(row_floor(xb + width(b) - width(a), r.origin, r.step), highest(r, k + 1, a));
    if (nb + width(b) + gap(r, b, a) <= right) {
      const Id both[] = {a, b};
      const std::int64_t before = wires(both);
      x_[idx(b)] = nb;
      x_[idx(a)] = right;
      const bool legal = !edge_.any() || (nb >= lowest(r, k, b) && nb <= highest(r, k, b) &&
                                          right >= lowest(r, k + 1, a) && right <= highest(r, k + 1, a));
      if (legal && wires(both) < before) return 1;
      x_[idx(a)] = xa;
      x_[idx(b)] = xb;
    }
    std::swap(r.cells[k], r.cells[k + 1]);
    return 0;
  }

  /// x-extent of the nets on the given cells, each net once.
  std::int64_t wires(std::span<const Id> cells) {
    nets_.clear();
    for (Id c : cells)
      for (Id pid : d_.cell_pins(c)) {
        const Id n = d_.pins()[idx(pid)].net;
        if (n != kInvalidId && std::find(nets_.begin(), nets_.end(), n) == nets_.end()) nets_.push_back(n);
      }
    std::int64_t sum = 0;
    for (Id n : nets_) {
      const auto pins = d_.net_pins(n);
      if (pins.size() < 2 || pins.size() > kMaxNetPins) continue;
      Dbu a = std::numeric_limits<Dbu>::max(), b = std::numeric_limits<Dbu>::min();
      for (Id q : pins) {
        const Dbu v = pin_x(q);
        a = std::min(a, v);
        b = std::max(b, v);
      }
      sum += b - a;
    }
    return sum;
  }

  const Design& d_;
  EdgeGaps edge_;
  const std::vector<std::uint8_t>& may_move_;
  Rect bounds_;
  std::vector<Dbu> x_;            ///< Working x per cell.
  std::vector<RowCells> rows_;
  std::vector<Dbu> ends_;
  std::vector<Id> nets_;
};

}  // namespace

WirelengthResult improve_wirelength(Design& design, const WirelengthOptions& opts) {
  WirelengthResult res;
  res.hpwl_before = res.hpwl_after = total_hpwl(design);
  const Dbu rh = legalizer_row_height(design);
  if (rh <= 0) return res;
  design.own_cells();  // Spans taken from here on see the moves.
  const auto cells = design.cells();
  const bool fenced = opts.fence.width() > 0 && opts.fence.height() > 0;
  const Rect bounds = fenced ? opts.fence : design.die();
  std::vector<std::uint8_t> may_move(cells.size(), opts.cells.empty() ? 1 : 0);
  for (Id c : opts.cells)
    if (c >= 0 && static_cast<std::size_t>(c) < cells.size()) may_move[static_cast<std::size_t>(c)] = 1;
  for (std::size_t i = 0; i < cells.size(); ++i) {
    const Cell& c = cells[i];
    const Rect b = c.bbox();
    may_move[i] = may_move[i] && c.movable() && !c.is_macro && c.height <= rh && b.xlo >= bounds.xlo &&
                  b.ylo >= bounds.ylo && b.xhi <= bounds.xhi && b.yhi <= bounds.yhi;
  }
  RowImprover rows(design, may_move, bounds, opts.padding_sites, opts.hard_blockages);
  for (int k = 0; k < opts.passes; ++k)
    if (!rows.sweep(res)) break;
  std::vector<Id> ids;
  std::vector<Point> locs;
  rows.moved(ids, locs);
  design.move_cells(ids, locs);
  res.hpwl_after = total_hpwl(design);
  return res;
}

}  // namespace hermes
