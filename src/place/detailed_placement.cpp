#include "hermes/place/detailed_placement.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "cell_gaps.hpp"
#include "congestion_cost.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/place/legalizer.hpp"

namespace hermes {

namespace {

constexpr std::size_t kMaxNetPins = 100;
constexpr Dbu kMin = std::numeric_limits<Dbu>::min();
constexpr Dbu kMax = std::numeric_limits<Dbu>::max();

std::size_t idx(Id i) { return static_cast<std::size_t>(i); }

struct Interval {
  Dbu lo = kMax, hi = kMin;
  void add(Dbu a, Dbu b) {
    lo = std::min(lo, a);
    hi = std::max(hi, b);
  }
  bool empty() const { return lo > hi; }
};
/// Extent of `i` together with [a, b].
Dbu extent(const Interval& i, Dbu a, Dbu b) { return std::max(i.hi, b) - std::min(i.lo, a); }

/// The free part of a row between two obstacles, and the cells in it.
struct Segment {
  Dbu y = 0, h = 0;
  Dbu lo = 0, hi = 0;        ///< Where cells may be, gaps to the obstacles not taken off.
  Dbu origin = 0, step = 1;  ///< Site grid.
  Dbu pad = 0;               ///< Padding between cells; 0 if they do not have it now.
  Id left_nb = kInvalidId, right_nb = kInvalidId;  ///< Cells beside it (kInvalidId = none).
  Dbu left_x = 0, right_x = 0;                     ///< Their facing edges.
  std::vector<Id> cells;     ///< Left to right; all of them may move.
};

struct RowSegments {
  Dbu y = 0, h = 0;
  std::vector<Segment> segs;  ///< Left to right.
};

/// A cell's net, its other pins and its own ones (as offsets).
struct CellNet {
  Id net = kInvalidId;
  double weight = 1.0;
  Interval x, y;    ///< Of the other pins.
  Interval ox, oy;  ///< Of the cell's pins on it.
};

/// Where a cell is in the rows.
struct Slot {
  Segment* seg = nullptr;
  std::size_t k = 0;
};

struct Move {
  Id cell = kInvalidId, other = kInvalidId;  ///< other: trades places with this one.
  Segment* to = nullptr;                     ///< Without `other`: into this segment.
  Point at, other_at;
  double gain = 0.0;
};

/// A cell put between others, and the neighbors that make room for it.
struct Insertion {
  Point at;
  std::size_t first = 0;  ///< Entry of push[0].
  std::vector<Dbu> push;  ///< New x of the entries from `first` on.
};

/// New order and places of up to three neighbors, from entry k on.
struct Order {
  Segment* seg = nullptr;
  std::size_t k = 0;
  int n = 0;
  std::array<Id, 3> cells{};
  std::array<Dbu, 3> x{};
  double gain = 0.0;
};

/// Reused by one thread.
struct Scratch {
  std::vector<CellNet> a, b;
  std::vector<std::pair<Dbu, double>> ends;
  Insertion in;
  std::vector<Id> moved, ids;
  std::vector<Point> to;
};

class DetailedPlacer {
 public:
  DetailedPlacer(Design& d, const DetailedPlacementOptions& o, Dbu rh)
      : d_(d), o_(o), edge_(d), rh_(rh), cells_(d.cells()), pins_(d.pins()) {
    fenced_ = o.fence.width() > 0 && o.fence.height() > 0;
    bounds_ = fenced_ ? o.fence : d.die();
    build();
  }

  const std::vector<Id>& movable() const { return movable_; }

  void insert(DetailedPlacementResult& r) {
    std::vector<Id> todo = loose_;
    // The largest first: they are hardest to fit.
    std::stable_sort(todo.begin(), todo.end(), [&](Id a, Id b) { return area(a) > area(b); });
    for (Id c : todo) {
      if (insert_one(c)) {
        ++r.inserted;
        movable_.insert(std::lower_bound(movable_.begin(), movable_.end(), c), c);
      } else {
        r.left.push_back(c);
      }
    }
  }

  void run(DetailedPlacementResult& r, double wires) {
    for (int p = 0; p < o_.passes; ++p) {
      gain_ = 0.0;
      if (o_.timing) {
        price_ = o_.timing(d_);
        // It may have flushed: a snapshot may have the cells now.
        d_.own_cells();
        cells_ = d_.cells();
      }
      if (o_.congestion && p == 0) crowd_ = CongestionCost(o_.congestion(d_), o_.congestion_weight, o_.congestion_start);
      full_ = crowd_.any();
      relocate(r);
      full_ = false;  // The rest only moves cells within a few sites.
      reorder(r);
      shift(r);
      ++r.passes;
      if (gain_ <= o_.min_gain * wires) break;
      wires -= gain_;
    }
  }

 private:
  const Cell& cell(Id c) const { return cells_[idx(c)]; }
  double weight(Id net) const {
    const double w = idx(net) < o_.net_weight.size() ? o_.net_weight[idx(net)] : 1.0;
    return idx(net) < price_.size() ? w * (1.0 + price_[idx(net)]) : w;
  }

  // --- Rows ------------------------------------------------------------------

  bool may_move(const Cell& c) const {
    return c.movable() && !c.is_macro && c.width > 0 && c.height > 0 && c.height <= rh_ && c.loc.x >= bounds_.xlo && c.loc.y >= bounds_.ylo &&
           c.loc.x + c.width <= bounds_.xhi && c.loc.y + c.height <= bounds_.yhi;
  }

  void build() {
    struct Span {
      Dbu y, h, lo, hi, origin, step, pad;
    };
    std::vector<Span> spans;
    for (const Row& r : d_.rows()) {
      const Dbu h = r.site_height > 0 ? r.site_height : rh_;
      if (r.origin.y < bounds_.ylo || r.origin.y + h > bounds_.yhi) continue;
      spans.push_back({r.origin.y, h, std::max(r.origin.x, bounds_.xlo), std::min(r.xhi(), bounds_.xhi), r.origin.x, std::max<Dbu>(1, r.site_step),
                       std::max(0, o_.padding_sites) * std::max<Dbu>(0, r.site_step)});
    }
    if (const Rect& die = d_.die(); d_.rows().empty()) {
      for (Dbu y = die.ylo; y + rh_ <= die.yhi; y += rh_)
        if (y >= bounds_.ylo && y + rh_ <= bounds_.yhi)
          spans.push_back({y, rh_, std::max(die.xlo, bounds_.xlo), std::min(die.xhi, bounds_.xhi), die.xlo, 1, 0});
    }
    std::erase_if(spans, [](const Span& s) { return s.hi <= s.lo; });
    std::sort(spans.begin(), spans.end(), [](const Span& a, const Span& b) { return a.y != b.y ? a.y < b.y : a.lo < b.lo; });
    // Abutting rows on one site grid are one row, as in the legalizer.
    std::vector<Span> joined;
    for (const Span& s : spans) {
      if (!joined.empty() && joined.back().y == s.y && joined.back().hi == s.lo && joined.back().step == s.step &&
          (s.origin - joined.back().origin) % s.step == 0)
        joined.back().hi = s.hi;
      else
        joined.push_back(s);
    }
    Dbu tallest = rh_;
    for (const Span& s : joined) {
      if (rows_.empty() || rows_.back().y != s.y) rows_.push_back({s.y, 0, {}});
      rows_.back().h = std::max(rows_.back().h, s.h);
      tallest = std::max(tallest, s.h);
    }

    // What stands in each row: obstacles, and the cells that may move.
    struct Block {
      Dbu lo, hi;
      Id cell;
    };
    std::vector<std::vector<Block>> blocks(rows_.size());
    std::vector<std::vector<Id>> inside(rows_.size());
    const auto block = [&](const Rect& b, Id c) {
      auto it = std::upper_bound(rows_.begin(), rows_.end(), b.ylo - tallest, [](Dbu y, const RowSegments& r) { return y < r.y; });
      for (; it != rows_.end() && it->y < b.yhi; ++it)
        if (it->y + it->h > b.ylo) blocks[static_cast<std::size_t>(it - rows_.begin())].push_back({b.xlo, b.xhi, c});
    };
    Dbu reach = edge_.max();
    for (const Span& s : joined) reach = std::max(reach, s.pad);
    const Rect near{bounds_.xlo - reach, bounds_.ylo, bounds_.xhi + reach, bounds_.yhi};
    std::vector<std::uint8_t> listed;
    if (!o_.cells.empty() && !o_.obstacles) {
      listed.assign(cells_.size(), 0);
      for (Id c : o_.cells)
        if (c >= 0 && idx(c) < cells_.size()) listed[idx(c)] = 1;
    }
    loose_.assign(o_.insert.begin(), o_.insert.end());
    std::sort(loose_.begin(), loose_.end());
    loose_.erase(std::unique(loose_.begin(), loose_.end()), loose_.end());
    const auto take = [&](Id i, bool ours) {
      if (!loose_.empty() && std::binary_search(loose_.begin(), loose_.end(), i)) return;
      const Cell& c = cells_[idx(i)];
      if (c.removed || c.width <= 0 || c.height <= 0) return;
      const Rect b = c.bbox();
      if (!b.overlaps(near)) return;
      if (ours && may_move(c)) {
        // On a row; anything else is not legal and stays.
        const auto it = std::lower_bound(rows_.begin(), rows_.end(), c.loc.y, [](const RowSegments& r, Dbu y) { return r.y < y; });
        if (it != rows_.end() && it->y == c.loc.y) {
          inside[static_cast<std::size_t>(it - rows_.begin())].push_back(i);
          return;
        }
      }
      block(b, i);
    };
    if (o_.obstacles) {
      for (Id i : o_.cells) take(i, true);
      for (Id i : *o_.obstacles) take(i, false);
    } else {
      for (Id i = 0; i < static_cast<Id>(cells_.size()); ++i) take(i, listed.empty() || listed[idx(i)]);
    }
    if (o_.hard_blockages)
      for (Rect b : d_.hard_blockages()) {
        if (b.width() <= 0) continue;
        b.xhi = std::max(b.xhi, b.xlo + edge_.max());  // As in the legalizer.
        if (b.overlaps(near)) block(b, kInvalidId);
      }

    const auto span_row = [&](std::size_t r) {
      return std::equal_range(joined.begin(), joined.end(), Span{rows_[r].y, 0, 0, 0, 0, 0, 0}, [](const Span& a, const Span& b) { return a.y < b.y; });
    };
    par::parallel_for(0, rows_.size(), 16, [&](std::size_t from, std::size_t to) {
      for (std::size_t r = from; r < to; ++r) {
        auto& bl = blocks[r];
        std::sort(bl.begin(), bl.end(), [](const Block& a, const Block& b) { return a.lo != b.lo ? a.lo < b.lo : (a.hi != b.hi ? a.hi < b.hi : a.cell < b.cell); });
        const auto [s0, s1] = span_row(r);
        for (auto s = s0; s != s1; ++s) cut(*s, bl, rows_[r].segs);
        std::sort(inside[r].begin(), inside[r].end(),
                  [&](Id a, Id b) { return cell(a).loc.x != cell(b).loc.x ? cell(a).loc.x < cell(b).loc.x : a < b; });
        for (Id c : inside[r]) {
          Segment* s = segment_at(rows_[r], cell(c).loc.x);
          if (s && cell(c).loc.x + cell(c).width <= s->hi) {
            s->cells.push_back(c);
            continue;
          }
          // Across the end of a segment, so not legal: leave alone what it touches.
          for (Segment& t : rows_[r].segs)
            if (cell(c).loc.x < t.hi && cell(c).loc.x + cell(c).width > t.lo) t.h = 0;
        }
        for (Segment& s : rows_[r].segs) {
          if (s.h == 0) s.cells.clear();
          relax(s);
        }
      }
    });
    for (const RowSegments& r : rows_)
      for (const Segment& s : r.segs) movable_.insert(movable_.end(), s.cells.begin(), s.cells.end());
    // By id, so that a batch is spread over the design and its moves rarely clash.
    std::sort(movable_.begin(), movable_.end());
    build_bins();
  }

  template <class Span, class Block>
  static void cut(const Span& sp, const std::vector<Block>& blocks, std::vector<Segment>& out) {
    Block left{kMin, kMin, kInvalidId};
    const auto add = [&](Dbu a, Dbu b, const Block* right) {
      Segment s;
      s.y = sp.y;
      s.h = sp.h;
      s.origin = sp.origin;
      s.step = sp.step;
      s.pad = sp.pad;
      s.lo = row_ceil(a, sp.origin, sp.step);
      s.hi = b;
      s.left_nb = left.cell;
      s.left_x = left.hi;
      if (right) {
        s.right_nb = right->cell;
        s.right_x = right->lo;
      }
      if (s.hi > s.lo) out.push_back(std::move(s));
    };
    for (const Block& b : blocks) {
      const Dbu from = std::max(sp.lo, left.hi);
      if (from >= sp.hi) return;
      if (b.lo > from) add(from, std::min(b.lo, sp.hi), &b);
      if (b.hi > left.hi) left = b;
    }
    if (const Dbu from = std::max(sp.lo, left.hi); from < sp.hi) add(from, sp.hi, nullptr);
  }

  static Segment* segment_at(RowSegments& r, Dbu x) {
    auto it = std::upper_bound(r.segs.begin(), r.segs.end(), x, [](Dbu v, const Segment& s) { return v < s.lo; });
    return it == r.segs.begin() ? nullptr : &*(it - 1);
  }

  /// Legalization gives up the padding of whole segments where there is no
  /// room for it: do not ask for it there.
  void relax(Segment& s) const {
    if (s.pad == 0 || s.cells.empty()) return;
    const Dbu pad = s.pad;
    bool tight = first_x(s, s.cells.front()) > cell(s.cells.front()).loc.x || last_end(s, s.cells.back()) < cell(s.cells.back()).loc.x + cell(s.cells.back()).width;
    for (std::size_t k = 1; k < s.cells.size() && !tight; ++k)
      tight = cell(s.cells[k]).loc.x - cell(s.cells[k - 1]).loc.x - cell(s.cells[k - 1]).width < pad;
    if (tight) s.pad = 0;
  }

  Slot find(Id c) {
    const Point p = cell(c).loc;
    const auto it = std::lower_bound(rows_.begin(), rows_.end(), p.y, [](const RowSegments& r, Dbu y) { return r.y < y; });
    Segment* s = segment_at(*it, p.x);
    return {s, entry_at(*s, p.x)};
  }
  /// First entry at or right of x.
  std::size_t entry_at(const Segment& s, Dbu x) const {
    return static_cast<std::size_t>(std::lower_bound(s.cells.begin(), s.cells.end(), x, [&](Id c, Dbu v) { return cell(c).loc.x < v; }) - s.cells.begin());
  }

  // --- Legal places ------------------------------------------------------------

  Dbu obstacle_gap(const Segment& s, Id nb, Dbu edge) const {
    // An obstacle narrower than the edge spacing does not separate its two sides.
    if (edge_.any()) edge = std::max(edge, edge_.max() - cell(nb).width);
    return std::max(cell(nb).is_macro ? 0 : s.pad, edge);
  }
  /// Lowest x of `c` as the first cell, and highest right edge as the last one.
  Dbu first_x(const Segment& s, Id c) const {
    return s.left_nb == kInvalidId ? s.lo : std::max(s.lo, s.left_x + obstacle_gap(s, s.left_nb, edge_(s.left_nb, c)));
  }
  Dbu last_end(const Segment& s, Id c) const {
    return s.right_nb == kInvalidId ? s.hi : std::min(s.hi, s.right_x - obstacle_gap(s, s.right_nb, edge_(c, s.right_nb)));
  }
  /// Lowest x of `c` right of entries [0, k).
  Dbu lowest(const Segment& s, std::size_t k, Id c) const {
    Dbu lo = first_x(s, c);
    if (k > 0) {
      const Cell& p = cell(s.cells[k - 1]);
      lo = std::max(lo, p.loc.x + p.width + std::max(s.pad, edge_(s.cells[k - 1], c)));
      // Edge spacing also holds across a cell narrower than it.
      for (std::size_t j = k - 1; edge_.any() && j-- > 0;) {
        const Dbu end = cell(s.cells[j]).loc.x + cell(s.cells[j]).width;
        if (end + edge_.max() <= lo) break;
        lo = std::max(lo, end + edge_(s.cells[j], c));
      }
    }
    return row_ceil(lo, s.origin, s.step);
  }
  /// Highest x of `c` left of entries [k, end).
  Dbu highest(const Segment& s, std::size_t k, Id c) const {
    Dbu hi = last_end(s, c);
    if (k < s.cells.size()) {
      hi = std::min(hi, cell(s.cells[k]).loc.x - std::max(s.pad, edge_(c, s.cells[k])));
      for (std::size_t j = k + 1; edge_.any() && j < s.cells.size(); ++j) {
        const Dbu start = cell(s.cells[j]).loc.x;
        if (start - edge_.max() >= hi) break;
        hi = std::min(hi, start - edge_(c, s.cells[j]));
      }
    }
    return row_floor(hi - cell(c).width, s.origin, s.step);
  }

  // --- Wires -------------------------------------------------------------------

  /// The nets of `c`, with their other pins as they are now.
  void nets_of(Id c, std::vector<CellNet>& out) const {
    out.clear();
    for (Id pid : d_.cell_pins(c)) {
      const Pin& p = pins_[idx(pid)];
      if (p.net == kInvalidId) continue;
      const auto it = std::find_if(out.begin(), out.end(), [&](const CellNet& n) { return n.net == p.net; });
      if (it != out.end()) {
        it->ox.add(p.offset.x, p.offset.x);
        it->oy.add(p.offset.y, p.offset.y);
        continue;
      }
      const auto net = d_.net_pins(p.net);
      if (net.size() < 2 || net.size() > kMaxNetPins) continue;
      CellNet n;
      n.net = p.net;
      n.weight = weight(p.net);
      n.ox.add(p.offset.x, p.offset.x);
      n.oy.add(p.offset.y, p.offset.y);
      for (Id q : net) {
        const Pin& o = pins_[idx(q)];
        if (o.cell == c) continue;
        const Point at = o.cell == kInvalidId ? o.offset : cell(o.cell).loc + o.offset;
        n.x.add(at.x, at.x);
        n.y.add(at.y, at.y);
      }
      if (!n.x.empty()) out.push_back(n);  // else all on this cell
    }
  }

  /// Where the nets are shortest along one axis: between the two middle ends.
  template <class Range, class Offset>
  static std::pair<Dbu, Dbu> middle(const std::vector<CellNet>& nets, std::vector<std::pair<Dbu, double>>& ends, Range range, Offset offset) {
    ends.clear();
    double total = 0.0;
    for (const CellNet& n : nets) {
      const Interval& r = range(n);
      const Interval& o = offset(n);
      ends.push_back({r.lo - o.lo, n.weight});
      ends.push_back({r.hi - o.hi, n.weight});
      total += n.weight;
    }
    std::sort(ends.begin(), ends.end());
    double sum = 0.0;
    std::size_t k = 0;
    while (k + 1 < ends.size() && sum + ends[k].second < total * (1.0 - 1e-9)) sum += ends[k++].second;
    const bool level = sum + ends[k].second <= total * (1.0 + 1e-9) && k + 1 < ends.size();
    return {ends[k].first, ends[level ? k + 1 : k].first};
  }
  static std::pair<Dbu, Dbu> best_x(const std::vector<CellNet>& nets, std::vector<std::pair<Dbu, double>>& ends) {
    return middle(nets, ends, [](const CellNet& n) -> const Interval& { return n.x; }, [](const CellNet& n) -> const Interval& { return n.ox; });
  }
  static std::pair<Dbu, Dbu> best_y(const std::vector<CellNet>& nets, std::vector<std::pair<Dbu, double>>& ends) {
    return middle(nets, ends, [](const CellNet& n) -> const Interval& { return n.y; }, [](const CellNet& n) -> const Interval& { return n.oy; });
  }
  /// The place in [lo, hi] (both on the site grid) nearest to `x` that is between the middle ends.
  static Dbu place_x(const Segment& s, Dbu x, std::pair<Dbu, Dbu> mid, Dbu lo, Dbu hi) {
    if (x < mid.first) x = row_floor(mid.first, s.origin, s.step);
    else if (x > mid.second) x = row_ceil(mid.second, s.origin, s.step);
    else x = row_floor(x, s.origin, s.step);
    return std::clamp(x, lo, hi);
  }

  /// What a net with this pin box costs: its length, more where GCells are full.
  double cost(const Interval& x, const Interval& y) const {
    const double w = static_cast<double>(x.hi - x.lo + y.hi - y.lo);
    return full_ ? w + crowd_.surcharge(x.lo, x.hi, y.lo, y.hi) : w;
  }
  double length(const CellNet& n, Point at) const {
    Interval x = n.x, y = n.y;
    x.add(at.x + n.ox.lo, at.x + n.ox.hi);
    y.add(at.y + n.oy.lo, at.y + n.oy.hi);
    return n.weight * cost(x, y);
  }
  double length(const std::vector<CellNet>& nets, Point at) const {
    double w = 0.0;
    for (const CellNet& n : nets) w += length(n, at);
    return w;
  }
  /// Before (-1) and after (+1) cells move: the wires of their nets in the
  /// demand map.
  void count_wires(std::initializer_list<Id> one, const std::vector<Id>& more, double sign) {
    if (!full_) return;
    nets_.clear();
    const auto nets = [&](Id c) {
      for (Id p : d_.cell_pins(c))
        if (const Id n = pins_[idx(p)].net; n != kInvalidId) nets_.push_back(n);
    };
    for (Id c : one)
      if (c != kInvalidId) nets(c);
    for (Id c : more) nets(c);
    std::sort(nets_.begin(), nets_.end());
    nets_.erase(std::unique(nets_.begin(), nets_.end()), nets_.end());
    for (Id n : nets_) {
      const auto net = d_.net_pins(n);
      if (net.size() < 2 || net.size() > kMaxNetPins) continue;
      Interval x, y;
      for (Id q : net) {
        const Pin& o = pins_[idx(q)];
        const Point at = o.cell == kInvalidId ? o.offset : cell(o.cell).loc + o.offset;
        x.add(at.x, at.x);
        y.add(at.y, at.y);
      }
      crowd_.add(crowd_.box(x.lo, x.hi, y.lo, y.hi), sign);
    }
  }

  /// Gain of `a` (nets `na`) going to `pa` while `b` goes to `pb`. `half` is
  /// the gain of `a` alone.
  double swap_gain(const std::vector<CellNet>& na, Id a, Point pa, double half, Id b, Point pb, std::vector<CellNet>& nb) const {
    nets_of(b, nb);
    const Point a0 = cell(a).loc, b0 = cell(b).loc;
    double gain = half;
    for (const CellNet& n : nb) {
      const auto it = std::find_if(na.begin(), na.end(), [&](const CellNet& m) { return m.net == n.net; });
      if (it == na.end()) {
        gain += length(n, b0) - length(n, pb);
        continue;
      }
      // Both are on it: take out what `a` alone would gain, count the whole net.
      gain -= length(*it, a0) - length(*it, pa);
      Interval x0, y0, x1, y1;
      for (Id q : d_.net_pins(n.net)) {
        const Pin& o = pins_[idx(q)];
        const Point was = o.cell == kInvalidId ? o.offset : cell(o.cell).loc + o.offset;
        const Point is = o.cell == a ? pa + o.offset : (o.cell == b ? pb + o.offset : was);
        x0.add(was.x, was.x);
        y0.add(was.y, was.y);
        x1.add(is.x, is.x);
        y1.add(is.y, is.y);
      }
      gain += n.weight * (cost(x0, y0) - cost(x1, y1));
    }
    return gain;
  }

  // --- How full areas are --------------------------------------------------------

  void build_bins() {
    const Dbu side = 8 * rh_;
    nx_ = static_cast<int>(std::max<Dbu>(1, (bounds_.width() + side - 1) / side));
    ny_ = static_cast<int>(std::max<Dbu>(1, (bounds_.height() + side - 1) / side));
    used_.assign(static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_), 0.0);
    std::vector<double> room(used_.size(), 0.0);
    for (const RowSegments& r : rows_)
      for (const Segment& s : r.segs) {
        for (Dbu x = s.lo; x < s.hi;) {
          const Dbu end = std::min(s.hi, bounds_.xlo + ((x - bounds_.xlo) / side + 1) * side);
          room[bin({x, s.y})] += static_cast<double>(end - x) * static_cast<double>(s.h);
          x = end;
        }
        for (Id c : s.cells) used_[bin(cell(c).loc)] += area(c);
      }
    most_.resize(used_.size());
    for (std::size_t b = 0; b < used_.size(); ++b)
      most_[b] = std::max(used_[b], std::min(o_.max_density * room[b], used_[b] + o_.max_growth * room[b]));
  }
  std::size_t bin(Point p) const {
    const Dbu side = 8 * rh_;
    const auto x = std::clamp<Dbu>((p.x - bounds_.xlo) / side, 0, nx_ - 1), y = std::clamp<Dbu>((p.y - bounds_.ylo) / side, 0, ny_ - 1);
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(nx_) + static_cast<std::size_t>(x);
  }
  double area(Id c) const { return static_cast<double>(cell(c).width) * static_cast<double>(cell(c).height); }
  /// Into or out of a closed area.
  bool crosses(Point from, Point to) const {
    return std::any_of(o_.closed.begin(), o_.closed.end(), [&](const Rect& r) { return r.contains(from) != r.contains(to); });
  }
  bool room_for(Id c, Point at) const {
    const std::size_t from = bin(cell(c).loc), to = bin(at);
    return from == to || (used_[to] + area(c) <= most_[to] && !crosses(cell(c).loc, at));
  }

  // --- Moves -----------------------------------------------------------------------

  /// Best places for `c` and the cell it trades with, as things are now.
  bool swap_places(Slot a, Slot b, std::pair<Dbu, Dbu> mid, Move& m) const {
    const Id c = a.seg->cells[a.k], e = b.seg->cells[b.k];
    if (a.seg == b.seg && (a.k > b.k ? a.k - b.k : b.k - a.k) < 2) return false;  // neighbors: reorder()
    if (cell(c).height > b.seg->h || cell(e).height > a.seg->h) return false;
    if (!o_.closed.empty() && (crosses(cell(c).loc, cell(e).loc) || crosses(cell(e).loc, cell(c).loc))) return false;
    const Dbu lo = lowest(*b.seg, b.k, c), hi = highest(*b.seg, b.k + 1, c);
    if (lo > hi) return false;
    const Dbu lo2 = lowest(*a.seg, a.k, e), hi2 = highest(*a.seg, a.k + 1, e);
    if (lo2 > hi2) return false;
    m.cell = c;
    m.other = e;
    m.at = {place_x(*b.seg, cell(e).loc.x, mid, lo, hi), b.seg->y};
    m.other_at = {std::clamp(row_floor(cell(c).loc.x, a.seg->origin, a.seg->step), lo2, hi2), a.seg->y};
    return true;
  }

  Move best_move(Id c, Scratch& t) {
    Move best;
    nets_of(c, t.a);
    if (t.a.empty()) return best;
    const Point p = cell(c).loc;
    const auto mx = best_x(t.a, t.ends);
    const auto my = best_y(t.a, t.ends);
    const bool there = p.x >= mx.first && p.x <= mx.second && p.y >= my.first && p.y <= my.second;
    if (there && !full_) return best;
    const Point want{std::clamp(p.x, mx.first, mx.second), std::clamp(p.y, my.first, my.second)};
    const double now = length(t.a, p);
    if (!there) near(c, want, mx, now, t, best);
    if (Point out; full_ && detour(t.a, want, out)) near(c, out, {out.x, out.x}, now, t, best);
    return best;
  }

  /// A place up to two GCells from `at` where the nets cost less, if any.
  bool detour(const std::vector<CellNet>& nets, Point at, Point& out) const {
    double plain = 0.0;
    for (const CellNet& n : nets) {
      Interval x = n.x, y = n.y;
      x.add(at.x + n.ox.lo, at.x + n.ox.hi);
      y.add(at.y + n.oy.lo, at.y + n.oy.hi);
      plain += n.weight * static_cast<double>(x.hi - x.lo + y.hi - y.lo);
    }
    const double here = length(nets, at);
    if (here <= plain) return false;
    double least = here;
    const Dbu w = crowd_.width(), h = crowd_.height();
    for (int dy = -2; dy <= 2; ++dy)
      for (int dx = -2; dx <= 2; ++dx) {
        const Point q{at.x + dx * w, at.y + dy * h};
        if ((dx == 0 && dy == 0) || !bounds_.contains(q)) continue;
        if (const double l = length(nets, q); l < least) {
          least = l;
          out = q;
        }
      }
    return least < here;
  }

  /// Best move of `c` to a place near `want`, if better than `best`.
  void near(Id c, Point want, std::pair<Dbu, Dbu> mx, double now, Scratch& t, Move& best) {
    const Slot from = find(c);
    // The rows nearest to the wanted y, and in each the entries nearest to the wanted x.
    constexpr int kRows = 5, kEntries = 6;
    auto up = static_cast<std::ptrdiff_t>(std::lower_bound(rows_.begin(), rows_.end(), want.y, [](const RowSegments& r, Dbu y) { return r.y < y; }) - rows_.begin());
    std::ptrdiff_t down = up - 1;
    const auto n = static_cast<std::ptrdiff_t>(rows_.size());
    for (int i = 0; i < kRows && (up < n || down >= 0); ++i) {
      const bool lower = up >= n || (down >= 0 && want.y - rows_[static_cast<std::size_t>(down)].y <= rows_[static_cast<std::size_t>(up)].y - want.y);
      RowSegments& row = rows_[static_cast<std::size_t>(lower ? down-- : up++)];
      if (row.segs.empty()) continue;
      Segment* s = segment_at(row, want.x);
      if (!s) s = &row.segs.front();
      if (want.x > s->hi && s != &row.segs.back() && (s + 1)->lo - want.x < want.x - s->hi) ++s;
      if (cell(c).height > s->h) continue;
      // Even at the wanted x it would not beat the best so far.
      if (now - length(t.a, {want.x, s->y}) <= best.gain) continue;
      const std::size_t mid = entry_at(*s, want.x);
      const std::size_t k0 = mid > kEntries / 2 ? mid - kEntries / 2 : 0, k1 = std::min(s->cells.size(), mid + kEntries / 2);
      for (std::size_t k = k0; k <= k1; ++k) {
        // Between entries k - 1 and k. Beside itself: shift() and reorder().
        if (!(s == from.seg && (k == from.k || k == from.k + 1)) && insertion(*s, k, from, c, want.x, mx, t.in) && room_for(c, t.in.at)) {
          double gain = now - length(t.a, t.in.at);
          for (std::size_t i = 0; i < t.in.push.size() && gain > best.gain; ++i) {
            const Id e = s->cells[t.in.first + i];
            if (const Point q = cell(e).loc; q.x != t.in.push[i]) {
              nets_of(e, t.b);
              gain += length(t.b, q) - length(t.b, {t.in.push[i], q.y});
            }
          }
          if (gain > best.gain) best = {c, kInvalidId, s, t.in.at, {}, gain};
        }
        if (k == k1 || (s == from.seg && k == from.k)) continue;
        Move m;
        if (!swap_places(from, {s, k}, mx, m)) continue;
        const double half = now - length(t.a, m.at);
        if (half <= 0.0) continue;
        m.gain = swap_gain(t.a, c, m.at, half, m.other, m.other_at, t.b);
        if (m.gain > best.gain) best = m;
      }
    }
  }

  /// Puts `c` between entries k - 1 and k of `s`, near `want`; up to kPush
  /// neighbors on either side move away as far as they must. False without room.
  bool insertion(const Segment& s, std::size_t k, Slot from, Id c, Dbu want, std::pair<Dbu, Dbu> mid, Insertion& in) const {
    constexpr std::size_t kPush = 4;
    const bool same = from.seg == &s;  // from.seg: null for a cell that is in no row yet
    const auto gap = [&](Id a, Id b) { return std::max(s.pad, edge_(a, b)); };
    // How far left the ones before it can go, and how far right the ones after it.
    std::size_t l = k, h = k;  // entries [l, h) may move
    for (std::size_t n = 0; l > 0 && n < kPush && !(same && l - 1 == from.k); ++n) --l;
    for (std::size_t n = 0; h < s.cells.size() && n < kPush && !(same && h == from.k); ++n) ++h;
    // Its own old place is free: the entry behind it is the next limit.
    const auto low = [&](std::size_t i, Id e) {
      return same && i > 0 && i - 1 == from.k ? lowest(s, i - 1, e) : lowest(s, i, e);
    };
    const auto high = [&](std::size_t i, Id e) {
      return same && i < s.cells.size() && i == from.k ? highest(s, i + 1, e) : highest(s, i, e);
    };
    Dbu lo = low(l, l < k ? s.cells[l] : c);
    for (std::size_t i = l; i < k; ++i)
      lo = row_ceil(lo + cell(s.cells[i]).width + gap(s.cells[i], i + 1 < k ? s.cells[i + 1] : c), s.origin, s.step);
    Dbu hi = high(h, h > k ? s.cells[h - 1] : c);
    for (std::size_t i = h; i-- > k;) {
      const Id before = i > k ? s.cells[i - 1] : c;
      hi = row_floor(hi - gap(before, s.cells[i]) - cell(before).width, s.origin, s.step);
    }
    if (lo > hi) return false;
    in.at = {place_x(s, want, mid, lo, hi), s.y};
    in.push.clear();
    in.first = l;
    for (std::size_t i = l; i < h; ++i) in.push.push_back(cell(s.cells[i]).loc.x);
    Dbu limit = in.at.x;
    for (std::size_t i = k; i-- > l;) {
      const Id e = s.cells[i];
      Dbu& x = in.push[i - l];
      x = std::min(x, row_floor(limit - gap(e, i + 1 < k ? s.cells[i + 1] : c) - cell(e).width, s.origin, s.step));
      limit = x;
    }
    limit = in.at.x + cell(c).width;
    for (std::size_t i = k; i < h; ++i) {
      const Id e = s.cells[i];
      Dbu& x = in.push[i - l];
      x = std::max(x, row_ceil(limit + gap(i > k ? s.cells[i - 1] : c, e), s.origin, s.step));
      limit = x + cell(e).width;
    }
    return true;
  }

  /// Wires saved if t.moved go to t.to, all at once.
  double gain_of(Scratch& t) const {
    t.ids.clear();
    double gain = 0.0;
    for (Id c : t.moved)
      for (Id pid : d_.cell_pins(c)) {
        const Id n = pins_[idx(pid)].net;
        if (n == kInvalidId || std::find(t.ids.begin(), t.ids.end(), n) != t.ids.end()) continue;
        t.ids.push_back(n);
        const auto net = d_.net_pins(n);
        if (net.size() < 2 || net.size() > kMaxNetPins) continue;
        Interval x0, y0, x1, y1;
        for (Id q : net) {
          const Pin& o = pins_[idx(q)];
          Point was = o.cell == kInvalidId ? Point{} : cell(o.cell).loc, is = was;
          if (o.cell != kInvalidId)
            if (const auto it = std::find(t.moved.begin(), t.moved.end(), o.cell); it != t.moved.end()) is = t.to[static_cast<std::size_t>(it - t.moved.begin())];
          was = was + o.offset;
          is = is + o.offset;
          x0.add(was.x, was.x);
          y0.add(was.y, was.y);
          x1.add(is.x, is.x);
          y1.add(is.y, is.y);
        }
        gain += weight(n) * (cost(x0, y0) - cost(x1, y1));
      }
    return gain;
  }

  /// Checks a move against the design as it is now, and makes it.
  bool apply(const Move& m, Scratch& t, DetailedPlacementResult& r) {
    const Point p = cell(m.cell).loc;
    const Slot a = find(m.cell);
    nets_of(m.cell, t.a);
    const double now = length(t.a, p);
    if (m.other != kInvalidId) {
      const Slot b = find(m.other);
      Move n;
      if (!swap_places(a, b, full_ ? std::pair{m.at.x, m.at.x} : best_x(t.a, t.ends), n)) return false;
      const double gain = swap_gain(t.a, m.cell, n.at, now - length(t.a, n.at), m.other, n.other_at, t.b);
      if (gain <= 0.0) return false;
      const Point q = cell(m.other).loc;
      count_wires({m.cell, m.other}, {}, -1);
      put(m.cell, n.at);
      put(m.other, n.other_at);
      std::swap(a.seg->cells[a.k], b.seg->cells[b.k]);
      if (edge_.any() && !(fits(b) && fits(a))) {  // Each is near the other's old place.
        std::swap(a.seg->cells[a.k], b.seg->cells[b.k]);
        put(m.cell, p);
        put(m.other, q);
        count_wires({m.cell, m.other}, {}, +1);
        return false;
      }
      count_wires({m.cell, m.other}, {}, +1);
      gain_ += gain;
      ++r.swaps;
      return true;
    }
    Segment& s = *m.to;
    const std::size_t k = entry_at(s, m.at.x);
    if (&s == a.seg && (k == a.k || k == a.k + 1)) return false;
    if (!insertion(s, k, a, m.cell, m.at.x, {m.at.x, m.at.x}, t.in) || !room_for(m.cell, t.in.at)) return false;
    t.moved.assign(1, m.cell);
    t.to.assign(1, t.in.at);
    for (std::size_t i = 0; i < t.in.push.size(); ++i) {
      const Id e = s.cells[t.in.first + i];
      if (t.in.push[i] == cell(e).loc.x) continue;
      t.moved.push_back(e);
      t.to.push_back({t.in.push[i], s.y});
    }
    const double gain = gain_of(t);
    if (gain <= 0.0) return false;
    count_wires({}, t.moved, -1);
    a.seg->cells.erase(a.seg->cells.begin() + static_cast<std::ptrdiff_t>(a.k));
    const std::size_t to = &s == a.seg && k > a.k ? k - 1 : k;
    s.cells.insert(s.cells.begin() + static_cast<std::ptrdiff_t>(to), m.cell);
    for (std::size_t i = 0; i < t.moved.size(); ++i) {
      const Point old = cell(t.moved[i]).loc;
      put(t.moved[i], t.to[i]);
      t.to[i] = old;
    }
    if (edge_.any() && !fits_around(s, to)) {
      for (std::size_t i = 0; i < t.moved.size(); ++i) put(t.moved[i], t.to[i]);
      s.cells.erase(s.cells.begin() + static_cast<std::ptrdiff_t>(to));
      a.seg->cells.insert(a.seg->cells.begin() + static_cast<std::ptrdiff_t>(a.k), m.cell);
      count_wires({}, t.moved, +1);
      return false;
    }
    count_wires({}, t.moved, +1);
    gain_ += gain;
    ++r.moves;
    return true;
  }
  bool insert_one(Id c) {
    const Point p = cell(c).loc;
    double best = std::numeric_limits<double>::infinity();
    Segment* to = nullptr;
    std::size_t entry = 0;
    Scratch& t = scratch_;
    Insertion found;
    const auto n = static_cast<std::ptrdiff_t>(rows_.size());
    auto up = static_cast<std::ptrdiff_t>(std::lower_bound(rows_.begin(), rows_.end(), p.y, [](const RowSegments& r, Dbu y) { return r.y < y; }) - rows_.begin());
    std::ptrdiff_t down = up - 1;
    const std::pair<Dbu, Dbu> mid{p.x, p.x};
    while (up < n || down >= 0) {
      const bool lower = up >= n || (down >= 0 && p.y - rows_[static_cast<std::size_t>(down)].y <= rows_[static_cast<std::size_t>(up)].y - p.y);
      RowSegments& row = rows_[static_cast<std::size_t>(lower ? down-- : up++)];
      const double dy = std::fabs(static_cast<double>(row.y - p.y));
      if (dy >= best) break;
      const auto try_at = [&](Segment& s, std::size_t k) {
        if (!insertion(s, k, {}, c, p.x, mid, t.in)) return;
        const Rect b{t.in.at.x, s.y, t.in.at.x + cell(c).width, s.y + cell(c).height};
        if (std::any_of(o_.closed.begin(), o_.closed.end(), [&](const Rect& r) { return r.overlaps(b); })) return;
        double cost = dy + std::fabs(static_cast<double>(t.in.at.x - p.x));
        for (std::size_t i = 0; i < t.in.push.size(); ++i) cost += std::fabs(static_cast<double>(t.in.push[i] - cell(s.cells[t.in.first + i]).loc.x));
        if (cost >= best) return;
        best = cost;
        to = &s;
        entry = k;
        std::swap(found, t.in);
      };
      const auto try_segment = [&](Segment& s) {
        if (cell(c).height > s.h || s.hi - s.lo < cell(c).width) return;
        const std::size_t mid_k = entry_at(s, p.x);
        for (std::size_t k = mid_k; k <= s.cells.size(); ++k) {
          if (k > mid_k && dy + static_cast<double>(cell(s.cells[k - 1]).loc.x - p.x) >= best) break;
          try_at(s, k);
        }
        for (std::size_t k = mid_k; k-- > 0;) {
          if (dy + static_cast<double>(p.x - cell(s.cells[k]).loc.x - cell(s.cells[k]).width - cell(c).width) >= best) break;
          try_at(s, k);
        }
      };
      const auto first = std::upper_bound(row.segs.begin(), row.segs.end(), p.x, [](Dbu x, const Segment& s) { return x < s.lo; });
      for (auto s = first; s != row.segs.end() && dy + static_cast<double>(s->lo - p.x) < best; ++s) try_segment(*s);
      for (auto s = first; s != row.segs.begin();) {
        --s;
        if (dy + static_cast<double>(p.x - s->hi) >= best) break;
        try_segment(*s);
      }
    }
    if (!to) return false;
    std::vector<Dbu> old;
    for (std::size_t i = 0; i < found.push.size(); ++i) {
      const Id e = to->cells[found.first + i];
      old.push_back(cell(e).loc.x);
      put(e, {found.push[i], to->y});
    }
    d_.move_cell(c, found.at);
    to->cells.insert(to->cells.begin() + static_cast<std::ptrdiff_t>(entry), c);
    if (edge_.any() && !fits_around(*to, entry)) {
      to->cells.erase(to->cells.begin() + static_cast<std::ptrdiff_t>(entry));
      for (std::size_t i = 0; i < old.size(); ++i) put(to->cells[found.first + i], {old[i], to->y});
      d_.move_cell(c, p);
      return false;
    }
    const std::size_t b = bin(found.at);
    used_[b] += area(c);
    most_[b] = std::max(most_[b], used_[b]);
    return true;
  }
  bool fits(Slot a) const {
    const Id c = a.seg->cells[a.k];
    return cell(c).loc.x >= lowest(*a.seg, a.k, c) && cell(c).loc.x <= highest(*a.seg, a.k + 1, c);
  }
  /// Entry k and the neighbors insertion() may have moved.
  bool fits_around(Segment& s, std::size_t k) const {
    for (std::size_t i = k > 5 ? k - 5 : 0; i < std::min(s.cells.size(), k + 6); ++i)
      if (!fits({&s, i})) return false;
    return true;
  }
  void put(Id c, Point at) {
    const std::size_t from = bin(cell(c).loc), to = bin(at);
    if (from != to) {
      used_[from] -= area(c);
      used_[to] += area(c);
    }
    d_.move_cell(c, at);
  }

  /// Finds something for each of [0, n) in parallel with the design as it is,
  /// then does it one after another: batch by batch, so that few finds are
  /// stale and the result does not depend on the threads.
  template <class T, class Find, class Do>
  void batches(std::size_t n, std::vector<T>& found, Find&& find_one, Do&& do_one) {
    const std::size_t batch = std::clamp<std::size_t>(n / 64, 256, 8192);
    for (std::size_t from = 0; from < n; from += batch) {
      const std::size_t count = std::min(batch, n - from);
      found.assign(count, T{});
      par::parallel_for(0, count, 64, [&](std::size_t lo, std::size_t hi) {
        thread_local Scratch t;
        for (std::size_t i = lo; i < hi; ++i) found[i] = find_one(from + i, t);
      });
      for (const T& f : found)
        if (f.gain > 0.0) do_one(f);
      if (full_) crowd_.refresh();
    }
  }

  void relocate(DetailedPlacementResult& r) {
    batches(movable_.size(), moves_, [&](std::size_t i, Scratch& t) { return best_move(movable_[i], t); },
            [&](const Move& m) { apply(m, scratch_, r); });
  }

  /// Up to three neighbors and the nets on them.
  struct Group {
    struct Net {
      double weight;
      Interval others;                  ///< x of the pins on other cells.
      std::array<Interval, 3> on;       ///< Offsets of the pins on each cell.
      Dbu extent(const std::array<Dbu, 3>& x, int n) const {
        Interval i = others;
        for (int j = 0; j < n; ++j)
          if (!on[static_cast<std::size_t>(j)].empty()) i.add(x[static_cast<std::size_t>(j)] + on[static_cast<std::size_t>(j)].lo, x[static_cast<std::size_t>(j)] + on[static_cast<std::size_t>(j)].hi);
        return i.hi - i.lo;
      }
    };
    std::vector<Net> nets;
    std::vector<Id> ids;
    double length(const std::array<Dbu, 3>& x, int n) const {
      double w = 0.0;
      for (const Net& e : nets) w += e.weight * static_cast<double>(e.extent(x, n));
      return w;
    }
  };

  /// Best order and places of entries k .. k + 2.
  Order best_order(Segment& s, std::size_t k, Scratch& t) const {
    Order best;
    const int n = static_cast<int>(std::min<std::size_t>(3, s.cells.size() - k));
    if (n < 2) return best;
    thread_local Group g;
    g.nets.clear();
    g.ids.clear();
    std::array<Id, 3> c{};
    std::array<Dbu, 3> x0{}, want{};
    for (int i = 0; i < n; ++i) {
      const auto u = static_cast<std::size_t>(i);
      c[u] = s.cells[k + u];
      x0[u] = cell(c[u]).loc.x;
      for (Id pid : d_.cell_pins(c[u])) {
        const Pin& p = pins_[idx(pid)];
        if (p.net == kInvalidId) continue;
        const auto it = std::find(g.ids.begin(), g.ids.end(), p.net);
        std::size_t at = static_cast<std::size_t>(it - g.ids.begin());
        if (it == g.ids.end()) {
          g.ids.push_back(p.net);
          const auto net = d_.net_pins(p.net);
          Group::Net e{net.size() < 2 || net.size() > kMaxNetPins ? 0.0 : weight(p.net), {}, {}};
          if (e.weight > 0.0)
            for (Id q : net) {
              const Pin& o = pins_[idx(q)];
              bool ours = false;
              for (int j = 0; j < n; ++j) ours = ours || o.cell == s.cells[k + static_cast<std::size_t>(j)];
              if (ours) continue;
              const Dbu v = o.cell == kInvalidId ? o.offset.x : cell(o.cell).loc.x + o.offset.x;
              e.others.add(v, v);
            }
          g.nets.push_back(e);
        }
        g.nets[at].on[u].add(p.offset.x, p.offset.x);
      }
    }
    // Each cell's own best x, for its nets that go on to other cells.
    for (int i = 0; i < n; ++i) {
      const auto u = static_cast<std::size_t>(i);
      t.a.clear();
      for (const Group::Net& e : g.nets)
        if (e.weight > 0.0 && !e.on[u].empty() && !e.others.empty()) t.a.push_back({0, e.weight, e.others, {}, e.on[u], {}});
      if (t.a.empty()) {
        want[u] = x0[u];
        continue;
      }
      const auto m = best_x(t.a, t.ends);
      want[u] = std::clamp(x0[u], m.first, m.second);
    }
    const double now = g.length(x0, n);
    static constexpr std::array<std::array<int, 3>, 6> kOrders{{{0, 1, 2}, {1, 0, 2}, {0, 2, 1}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
    for (int o = 0; o < (n == 3 ? 6 : 2); ++o) {
      const auto& order = kOrders[static_cast<std::size_t>(o)];
      std::array<Dbu, 3> lo{}, hi{}, x{};  // by position, by position, by cell
      const auto at = [&](int i) { return static_cast<std::size_t>(order[static_cast<std::size_t>(i)]); };
      const auto gap = [&](int i) { return std::max(s.pad, edge_(c[at(i)], c[at(i + 1)])); };
      lo[0] = lowest(s, k, c[at(0)]);
      for (int i = 1; i < n; ++i)
        lo[static_cast<std::size_t>(i)] = std::max(lowest(s, k, c[at(i)]),
                                                   row_ceil(lo[static_cast<std::size_t>(i - 1)] + cell(c[at(i - 1)]).width + gap(i - 1), s.origin, s.step));
      const std::size_t after = k + static_cast<std::size_t>(n);
      hi[static_cast<std::size_t>(n - 1)] = highest(s, after, c[at(n - 1)]);
      for (int i = n - 1; i-- > 0;)
        hi[static_cast<std::size_t>(i)] = std::min(highest(s, after, c[at(i)]),
                                                   row_floor(hi[static_cast<std::size_t>(i + 1)] - gap(i) - cell(c[at(i)]).width, s.origin, s.step));
      bool ok = true;
      for (int i = 0; i < n; ++i) ok = ok && lo[static_cast<std::size_t>(i)] <= hi[static_cast<std::size_t>(i)];
      if (!ok) continue;
      // Left to right: where it wants to be, as far as the ones before it allow.
      Dbu from = kMin;
      for (int i = 0; i < n; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const Dbu w = std::clamp(row_floor(want[at(i)], s.origin, s.step), lo[u], hi[u]);
        x[at(i)] = std::max(w, from);
        if (i + 1 < n) from = row_ceil(x[at(i)] + cell(c[at(i)]).width + gap(i), s.origin, s.step);
      }
      const double gain = now - g.length(x, n);
      if (gain <= best.gain || gain < 0.5) continue;
      if (edge_.any() && n == 3 && x[at(2)] < x[at(0)] + cell(c[at(0)]).width + edge_(c[at(0)], c[at(2)])) continue;
      best = {&s, k, n, {}, {}, gain};
      for (int i = 0; i < n; ++i) {
        best.cells[static_cast<std::size_t>(i)] = c[at(i)];
        best.x[static_cast<std::size_t>(i)] = x[at(i)];
      }
    }
    return best;
  }

  void reorder(DetailedPlacementResult& r) {
    std::vector<std::pair<Segment*, std::uint32_t>> groups;
    for (std::size_t phase = 0; phase < 3; ++phase) {  // Within one, groups share no cell.
      groups.clear();
      for (RowSegments& row : rows_)
        for (Segment& s : row.segs)
          for (std::size_t k = phase; k + 1 < s.cells.size(); k += 3) groups.push_back({&s, static_cast<std::uint32_t>(k)});
      batches(groups.size(), orders_, [&](std::size_t i, Scratch& t) { return best_order(*groups[i].first, groups[i].second, t); },
              [&](const Order& f) {
                const Order o = best_order(*f.seg, f.k, scratch_);
                if (o.gain <= 0.0) return;
                bool same = true;
                for (std::size_t i = 0; i < static_cast<std::size_t>(o.n); ++i) {
                  same = same && o.seg->cells[o.k + i] == o.cells[i];
                  o.seg->cells[o.k + i] = o.cells[i];
                  put(o.cells[i], {o.x[i], cell(o.cells[i]).loc.y});
                }
                gain_ += o.gain;
                ++(same ? r.shifts : r.reorders);
              });
    }
  }

  void shift(DetailedPlacementResult& r) {
    const auto best = [&](Id c, Scratch& t) {
      Move m;
      nets_of(c, t.a);
      if (t.a.empty()) return m;
      const Point p = cell(c).loc;
      const auto mid = best_x(t.a, t.ends);
      if (p.x >= mid.first && p.x <= mid.second) return m;
      const Slot a = find(c);
      const Dbu lo = lowest(*a.seg, a.k, c), hi = highest(*a.seg, a.k + 1, c);
      if (lo > hi) return m;
      const Point at{place_x(*a.seg, p.x, mid, lo, hi), p.y};
      return Move{c, kInvalidId, nullptr, at, {}, length(t.a, p) - length(t.a, at)};
    };
    batches(movable_.size(), moves_, [&](std::size_t i, Scratch& t) { return best(movable_[i], t); },
            [&](const Move& f) {
              const Move m = best(f.cell, scratch_);
              if (m.gain <= 0.0) return;
              put(m.cell, m.at);
              gain_ += m.gain;
              ++r.shifts;
            });
  }

  Design& d_;
  const DetailedPlacementOptions& o_;
  EdgeGaps edge_;
  Dbu rh_;
  std::span<const Cell> cells_;
  std::span<const Pin> pins_;
  Rect bounds_;
  bool fenced_ = false;
  std::vector<RowSegments> rows_;  ///< By y.
  std::vector<Id> movable_;        ///< The cells in the rows; ascending.
  std::vector<Id> loose_;          ///< Cells to insert; ascending.
  int nx_ = 1, ny_ = 1;
  std::vector<double> used_, most_;  ///< Cell area per bin, and its limit.
  std::vector<double> price_;  ///< Extra per net, from timing.
  CongestionCost crowd_;
  bool full_ = false;  ///< Some GCells are nearly full: crowd_ counts.
  std::vector<Id> nets_;
  std::vector<Move> moves_;
  std::vector<Order> orders_;
  Scratch scratch_;
  double gain_ = 0.0;
};

/// Total HPWL, or that of the nets on `cells`.
double wires(const Design& d, std::vector<Id>& nets, std::span<const Id> cells) {
  if (cells.empty()) return total_hpwl(d);
  if (nets.empty()) {
    for (Id c : cells)
      for (Id p : d.cell_pins(c))
        if (const Id n = d.pin(p).net; n != kInvalidId) nets.push_back(n);
    std::sort(nets.begin(), nets.end());
    nets.erase(std::unique(nets.begin(), nets.end()), nets.end());
  }
  double sum = 0.0;
  for (Id n : nets) sum += static_cast<double>(net_hpwl(d, n));
  return sum;
}

}  // namespace

DetailedPlacementResult detailed_placement(Design& design, const DetailedPlacementOptions& opts) {
  DetailedPlacementResult res;
  std::vector<Id> nets;
  res.hpwl_before = res.hpwl_after = wires(design, nets, opts.cells);
  const Dbu rh = legalizer_row_height(design);
  if (rh <= 0) return res;
  design.own_cells();  // Spans taken from here on see the moves.
  DetailedPlacer placer(design, opts, rh);
  placer.insert(res);
  if (!placer.movable().empty()) placer.run(res, res.hpwl_before);
  res.hpwl_after = wires(design, nets, opts.cells);
  return res;
}

}  // namespace hermes
