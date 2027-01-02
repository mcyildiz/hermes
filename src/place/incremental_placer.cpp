#include "hermes/place/incremental_placer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

#include "cell_gaps.hpp"
#include "hermes/db/bin_grid.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/place/detailed_placement.hpp"
#include "hermes/place/legalizer.hpp"
#include "hermes/place/region_placer.hpp"
#include "hermes/region/region.hpp"

namespace hermes {

namespace {

HERMES_LOG_CHANNEL(log_ip, "place.incremental");

std::size_t idx(Id i) { return static_cast<std::size_t>(i); }
bool std_cell(const Cell& c) { return c.movable() && !c.is_macro; }
bool empty(const Rect& r) { return r.xhi <= r.xlo || r.yhi <= r.ylo; }
Rect grow(const Rect& r, Dbu d) { return {r.xlo - d, r.ylo - d, r.xhi + d, r.yhi + d}; }
Rect join(const Rect& a, const Rect& b) { return {std::min(a.xlo, b.xlo), std::min(a.ylo, b.ylo), std::max(a.xhi, b.xhi), std::max(a.yhi, b.yhi)}; }
Rect clip(const Rect& a, const Rect& b) { return {std::max(a.xlo, b.xlo), std::max(a.ylo, b.ylo), std::min(a.xhi, b.xhi), std::min(a.yhi, b.yhi)}; }
bool inside(const Rect& a, const Rect& b) { return a.xlo >= b.xlo && a.ylo >= b.ylo && a.xhi <= b.xhi && a.yhi <= b.yhi; }

/// The cells by place: each in the bin of its lower-left corner, those larger
/// than a bin in a list of their own.
class CellIndex {
 public:
  void build(const Design& d) {
    const Dbu rh = std::max<Dbu>(1, legalizer_row_height(d));
    const Dbu side = 8 * rh;
    const auto n = [&](Dbu e) { return static_cast<int>(std::clamp<Dbu>(e / side, 1, 2048)); };
    grid_ = BinGrid(d.die(), n(d.die().width()), n(d.die().height()));
    bins_.assign(grid_.size(), {});
    where_.assign(d.num_cells(), kNone);
    large_.clear();
    for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) add(d, i);
  }
  std::size_t size() const { return where_.size(); }

  /// Cell `i` was moved, resized, added or removed.
  void update(const Design& d, Id i) {
    if (idx(i) >= where_.size()) where_.resize(idx(i) + 1, kNone);
    std::vector<Id>* v = where_[idx(i)] == kNone ? nullptr : (where_[idx(i)] == kLarge ? &large_ : &bins_[static_cast<std::size_t>(where_[idx(i)])]);
    if (v) {
      const auto it = std::find(v->begin(), v->end(), i);
      if (it != v->end()) {
        *it = v->back();
        v->pop_back();
      }
    }
    where_[idx(i)] = kNone;
    add(d, i);
  }

  /// Calls f(id) for the cells that may overlap `r`, and others near it.
  template <class F>
  void near(const Rect& r, F&& f) const {
    for (Id i : large_) f(i);
    const Rect a{r.xlo - grid_.bin_width(), r.ylo - grid_.bin_height(), r.xhi, r.yhi};
    grid_.for_each_bin(a, [&](int x, int y) {
      for (Id i : bins_[grid_.index(x, y)]) f(i);
    });
  }

 private:
  static constexpr std::int32_t kNone = -1, kLarge = -2;
  void add(const Design& d, Id i) {
    const Cell& c = d.cells()[idx(i)];
    if (c.removed || c.width <= 0 || c.height <= 0 || !(c.placed || c.fixed)) return;
    if (c.width > grid_.bin_width() || c.height > grid_.bin_height()) {
      where_[idx(i)] = kLarge;
      large_.push_back(i);
      return;
    }
    const auto [x, y] = grid_.bin_of(c.loc);
    where_[idx(i)] = static_cast<std::int32_t>(grid_.index(x, y));
    bins_[grid_.index(x, y)].push_back(i);
  }

  BinGrid grid_;
  std::vector<std::vector<Id>> bins_;
  std::vector<Id> large_;
  std::vector<std::int32_t> where_;
};

/// Says whether a std cell is legal where it is.
class LegalCheck {
 public:
  LegalCheck(const Design& d, const CellIndex& index, bool hard_blockages)
      : d_(d), index_(index), edge_(d), rh_(legalizer_row_height(d)), rows_(d.rows().begin(), d.rows().end()) {
    std::sort(rows_.begin(), rows_.end(), [](const Row& a, const Row& b) { return a.origin.y != b.origin.y ? a.origin.y < b.origin.y : a.origin.x < b.origin.x; });
    if (hard_blockages) blockages_ = sorted_blockages(d, d.die());
  }

  /// `yields(other)`: in a conflict with this movable std cell, `i` is to blame.
  template <class Yields>
  bool legal(Id i, Yields&& yields) const {
    const Cell& c = d_.cells()[idx(i)];
    const Rect b = c.bbox();
    if (!c.placed || !inside(b, d_.die()) || !on_row(c)) return false;
    if (std::any_of(blockages_.begin(), blockages_.end(), [&](const Rect& r) { return r.overlaps(b); })) return false;
    bool ok = true;
    index_.near({b.xlo - edge_.max(), b.ylo, b.xhi + edge_.max(), b.yhi}, [&](Id o) {
      if (!ok || o == i) return;
      const Cell& e = d_.cells()[idx(o)];
      const Rect q = e.bbox();
      if (q.ylo >= b.yhi || b.ylo >= q.yhi) return;
      const bool left = q.xlo < b.xlo || (q.xlo == b.xlo && o < i);
      const Dbu gap = left ? b.xlo - q.xhi : q.xlo - b.xhi;
      if (gap >= 0 && (!edge_.any() || gap > edge_.max() || !edge_.rule(left ? o : i, left ? i : o).violated_by(gap))) return;
      ok = std_cell(e) && !yields(o);
    });
    return ok;
  }

 private:
  bool on_row(const Cell& c) const {
    if (rows_.empty()) return rh_ <= 0 || (c.loc.y - d_.die().ylo) % rh_ == 0;
    auto it = std::lower_bound(rows_.begin(), rows_.end(), c.loc.y, [](const Row& r, Dbu y) { return r.origin.y < y; });
    for (; it != rows_.end() && it->origin.y == c.loc.y; ++it)
      if (c.loc.x >= it->origin.x && c.loc.x + c.width <= it->xhi() && (c.loc.x - it->origin.x) % std::max<Dbu>(1, it->site_step) == 0) return true;
    return false;
  }

  const Design& d_;
  const CellIndex& index_;
  EdgeGaps edge_;
  Dbu rh_;
  std::vector<Row> rows_;
  std::vector<Rect> blockages_;
};

/// Of `listed`, or of all cells: the std cells that are not legal.
template <class Yields>
std::vector<Id> find_illegal(const Design& d, const CellIndex& index, bool hard_blockages, std::optional<std::span<const Id>> listed, Yields&& yields) {
  const LegalCheck check(d, index, hard_blockages);
  std::vector<Id> out = par::parallel_reduce(
      0, listed ? listed->size() : d.num_cells(), 4096, std::vector<Id>{},
      [&](std::size_t lo, std::size_t hi) {
        std::vector<Id> v;
        for (std::size_t k = lo; k < hi; ++k) {
          const Id i = listed ? (*listed)[k] : static_cast<Id>(k);
          if (idx(i) < d.num_cells() && std_cell(d.cells()[idx(i)]) && d.cells()[idx(i)].height > 0 && !check.legal(i, [&](Id o) { return yields(i, o); })) v.push_back(i);
        }
        return v;
      },
      [](std::vector<Id> a, const std::vector<Id>& b) {
        a.insert(a.end(), b.begin(), b.end());
        return a;
      });
  std::sort(out.begin(), out.end());
  return out;
}

/// Gives cells without a location the average place of the pins they are
/// connected to. Cells connected only to such cells get theirs in a later round.
void locate(Design& d, std::span<const Id> cells) {
  std::vector<Id> todo(cells.begin(), cells.end());
  while (!todo.empty()) {
    std::vector<Id> later, now;
    std::vector<Point> at;
    for (Id c : todo) {
      double x = 0.0, y = 0.0, n = 0.0;
      for (Id p : d.cell_pins(c)) {
        const Id net = d.pin(p).net;
        if (net == kInvalidId || d.net_pins(net).size() > 100) continue;
        double nx = 0.0, ny = 0.0, m = 0.0;
        for (Id q : d.net_pins(net)) {
          const Id o = d.pin(q).cell;
          if (o == c || (o != kInvalidId && !d.cell(o).placed && !d.cell(o).fixed)) continue;
          const Point l = pin_location(d, q);
          nx += static_cast<double>(l.x);
          ny += static_cast<double>(l.y);
          m += 1.0;
        }
        if (m == 0.0) continue;
        x += nx / m;
        y += ny / m;
        n += 1.0;
      }
      if (n == 0.0) {
        later.push_back(c);
        continue;
      }
      now.push_back(c);
      at.push_back({static_cast<Dbu>(x / n) - d.cell(c).width / 2, static_cast<Dbu>(y / n) - d.cell(c).height / 2});
    }
    if (now.empty()) {  // Connected to nothing that has a place.
      now = later;
      later.clear();
      for (Id c : now) at.push_back({d.die().center().x - d.cell(c).width / 2, d.die().center().y - d.cell(c).height / 2});
    }
    for (std::size_t k = 0; k < now.size(); ++k) {
      const Cell& c = d.cell(now[k]);
      const Rect& die = d.die();
      d.move_cell(now[k], {std::clamp(at[k].x, die.xlo, std::max(die.xlo, die.xhi - c.width)), std::clamp(at[k].y, die.ylo, std::max(die.ylo, die.yhi - c.height))});
      d.set_placed(now[k], true);
    }
    todo = std::move(later);
  }
}

/// Changed cells that are close to each other, and the area around them.
struct Window {
  Rect area;
  std::vector<Id> cells;
};

/// Groups cells whose areas, grown by `margin`, overlap.
std::vector<Window> group(const Design& d, std::span<const Id> cells, Dbu margin, const Rect& bounds) {
  // Bins of that size first: cells in the same or in neighboring bins belong together.
  const auto n = [&](Dbu e) { return static_cast<int>(std::clamp<Dbu>(e / std::max<Dbu>(1, 2 * margin), 1, 4096)); };
  const BinGrid g(bounds, n(bounds.width()), n(bounds.height()));
  std::vector<std::pair<std::size_t, Id>> at;
  for (Id c : cells) {
    const auto [x, y] = g.bin_of(d.cell(c).center());
    at.push_back({g.index(x, y), c});
  }
  std::sort(at.begin(), at.end());
  std::vector<std::uint8_t> open(at.size(), 1);
  std::vector<Window> out;
  std::vector<std::size_t> stack;
  for (std::size_t s = 0; s < at.size(); ++s) {
    if (!open[s]) continue;
    Window w;
    w.area = d.cell(at[s].second).bbox();
    stack.assign(1, s);
    open[s] = 0;
    while (!stack.empty()) {
      const std::size_t k = stack.back();
      stack.pop_back();
      w.cells.push_back(at[k].second);
      w.area = join(w.area, d.cell(at[k].second).bbox());
      const int bx = static_cast<int>(at[k].first % static_cast<std::size_t>(g.nx())), by = static_cast<int>(at[k].first / static_cast<std::size_t>(g.nx()));
      for (int y = std::max(0, by - 1); y <= std::min(g.ny() - 1, by + 1); ++y)
        for (int x = std::max(0, bx - 1); x <= std::min(g.nx() - 1, bx + 1); ++x)
          for (auto it = std::lower_bound(at.begin(), at.end(), std::pair<std::size_t, Id>{g.index(x, y), std::numeric_limits<Id>::min()});
               it != at.end() && it->first == g.index(x, y); ++it) {
            const auto j = static_cast<std::size_t>(it - at.begin());
            if (!open[j]) break;  // A bin's cells are taken together.
            open[j] = 0;
            stack.push_back(j);
          }
    }
    out.push_back(std::move(w));
  }
  for (Window& w : out) w.area = clip(grow(w.area, margin), bounds);
  // Windows are boxes: join those that still overlap.
  for (bool again = out.size() > 1; again;) {
    again = false;
    std::sort(out.begin(), out.end(), [](const Window& a, const Window& b) { return a.area.xlo != b.area.xlo ? a.area.xlo < b.area.xlo : a.area.ylo < b.area.ylo; });
    std::vector<Window> kept;
    std::vector<std::size_t> live;  // of `kept`, those that reach to the current xlo
    for (Window& w : out) {
      std::erase_if(live, [&](std::size_t k) { return kept[k].area.xhi <= w.area.xlo; });
      const auto it = std::find_if(live.begin(), live.end(), [&](std::size_t k) { return kept[k].area.overlaps(w.area); });
      if (it == live.end()) {
        live.push_back(kept.size());
        kept.push_back(std::move(w));
        continue;
      }
      Window& k = kept[*it];
      k.area = join(k.area, w.area);
      k.cells.insert(k.cells.end(), w.cells.begin(), w.cells.end());
      again = true;
    }
    out = std::move(kept);
  }
  for (Window& w : out) std::sort(w.cells.begin(), w.cells.end());
  return out;
}

}  // namespace

struct IncrementalPlacer::State {
  struct Listener final : DesignListener {
    State* s = nullptr;
    void on_flush(const Design&, const ChangeSet& c) override {
      if (c.all || c.floorplan) s->all = true;
      if (s->all) return;
      for (Id i : c.cells.ids()) {
        s->moved.mark(i);
        if (!s->own) s->changed.mark(i);
      }
    }
  } listener;
  Design* attached = nullptr;
  bool all = true;     ///< Nothing is known about the design as it is now.
  bool own = false;    ///< The flushes are of our own moves, which are legal.
  DirtySet moved;      ///< Not yet in the index.
  DirtySet changed;    ///< Not yet checked by update().
  CellIndex index;
  bool built = false;

  ~State() {
    if (attached) attached->unsubscribe(&listener);
  }

  /// Brings the index up to date; the design has been flushed.
  void sync(const Design& d) {
    if (attached != &d || all || !built || index.size() > d.num_cells()) {
      index.build(d);
      built = true;
    } else {
      for (Id i : moved.ids())
        if (idx(i) < d.num_cells()) index.update(d, i);
    }
    moved.clear();
  }
};

IncrementalPlacer::IncrementalPlacer() : st_(std::make_unique<State>()) { st_->listener.s = st_.get(); }
IncrementalPlacer::~IncrementalPlacer() = default;

void IncrementalPlacer::attach(Design& design) {
  if (st_->attached == &design) return;
  detach();
  design.subscribe(&st_->listener);
  st_->attached = &design;
  st_->all = true;
}

void IncrementalPlacer::detach() {
  if (!st_->attached) return;
  st_->attached->unsubscribe(&st_->listener);
  st_->attached = nullptr;
  st_->all = true;
}

std::vector<Id> illegal_cells(const Design& design, bool hard_blockages) {
  CellIndex index;
  index.build(design);
  return find_illegal(design, index, hard_blockages, std::nullopt, [](Id i, Id o) { return i > o; });
}

IncrementalPlaceResult IncrementalPlacer::update(Design& design, const IncrementalPlaceOptions& opts, RunControl* ctl) {
  State& s = *st_;
  design.flush();
  s.sync(design);
  const bool known = s.attached == &design && !s.all;
  std::vector<Id> list(s.changed.ids().begin(), s.changed.ids().end());
  // A changed cell that cannot move itself: look at the ones it is on.
  if (known)
    for (std::size_t k = 0, n = list.size(); k < n; ++k)
      if (idx(list[k]) < design.num_cells() && !std_cell(design.cell(list[k])) && !design.cell(list[k]).removed) {
        const Rect b = design.cell(list[k]).bbox();
        s.index.near(b, [&](Id o) { if (design.cell(o).bbox().overlaps(b)) list.push_back(o); });
      }
  std::sort(list.begin(), list.end());
  list.erase(std::unique(list.begin(), list.end()), list.end());
  // Of two cells in conflict the changed one goes elsewhere.
  const std::vector<Id> bad = find_illegal(design, s.index, opts.placer.hard_blockages, known ? std::optional<std::span<const Id>>(list) : std::nullopt,
                                           [&](Id i, Id o) { return i > o || (known && !std::binary_search(list.begin(), list.end(), o)); });
  s.changed.clear();
  s.all = false;
  IncrementalPlaceResult r = place(design, bad, opts, ctl);
  // Cells that are still not legal are looked at again next time.
  if (r.failed + r.outside > 0 || r.cancelled)
    for (Id i : bad) s.changed.mark(i);
  return r;
}

IncrementalPlaceResult IncrementalPlacer::place(Design& design, std::span<const Id> cells, const IncrementalPlaceOptions& opts, RunControl* ctl) {
  const auto t0 = std::chrono::steady_clock::now();
  IncrementalPlaceResult r;
  State& s = *st_;
  const PlacerOptions& po = opts.placer;
  design.own_cells();
  design.flush();  // so that what is dirty from here on is ours
  const auto done = [&] {
    s.own = true;
    design.flush();
    s.own = false;
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return r;
  };
  const Dbu rh = legalizer_row_height(design);
  if (cells.empty() || rh <= 0) return done();
  s.sync(design);

  const bool fenced = !empty(opts.fence);
  const Rect bounds = fenced ? clip(opts.fence, design.die()) : design.die();
  std::vector<Id> todo, homeless;
  for (Id i : cells) {
    const Cell& c = design.cell(i);
    if (c.removed) continue;
    if (std_cell(c)) {
      todo.push_back(i);
      continue;
    }
    // Something that stays: the std cells under it must go.
    s.index.near(c.bbox(), [&](Id o) { if (std_cell(design.cell(o)) && design.cell(o).bbox().overlaps(c.bbox())) todo.push_back(o); });
  }
  std::sort(todo.begin(), todo.end());
  todo.erase(std::unique(todo.begin(), todo.end()), todo.end());
  for (Id i : todo)
    if (!design.cell(i).placed) homeless.push_back(i);
  locate(design, homeless);
  if (fenced) {
    const std::size_t n = todo.size();
    std::erase_if(todo, [&](Id i) { return !inside(design.cell(i).bbox(), bounds); });
    r.outside = n - todo.size();
  }
  r.changed = todo.size();
  if (todo.empty()) return done();

  const Dbu reach = legalizer_reach(design, po.padding_sites);
  std::vector<std::uint8_t> marked;
  std::vector<Id> near;
  std::vector<Point> before;
  DetailedPlacementOptions dp = po.detailed();
  if (!po.detailed_placement) dp.passes = 0;

  // Windows without room are tried again with a wider margin.
  for (Dbu margin = std::max(1, opts.margin_rows) * rh; !todo.empty(); margin *= 2) {
    std::vector<Window> windows = group(design, todo, margin, bounds);
    r.windows = std::max(r.windows, windows.size());
    std::vector<Id> again;
    bool whole = false;
    std::size_t done_windows = 0;
    for (Window& w : windows) {
      if (ctl && ctl->cancelled()) {
        r.cancelled = true;
        r.failed = todo.size();
        return done();
      }
      if (ctl) ctl->stage_progress(static_cast<double>(done_windows++) / static_cast<double>(windows.size()), "incremental placement");
      const bool last = inside(bounds, w.area);
      whole = whole || last;
      // The cells that may move: those near a changed one, not all of a large box.
      const Dbu bin = std::max<Dbu>(margin, 1);
      const BinGrid mask(w.area, static_cast<int>(std::clamp<Dbu>(w.area.width() / bin, 1, 4096)), static_cast<int>(std::clamp<Dbu>(w.area.height() / bin, 1, 4096)));
      marked.assign(mask.size(), last && margin > std::max(1, opts.margin_rows) * rh);
      for (Id i : w.cells) mask.for_each_bin(clip(grow(design.cell(i).bbox(), margin), w.area), [&](int x, int y) { marked[mask.index(x, y)] = 1; });
      near.clear();
      s.index.near(grow(w.area, reach), [&](Id i) { near.push_back(i); });
      std::vector<Id> movable;
      double area = 0.0, changed = 0.0, fresh = 0.0;  // of all movable, the changed and the new cells
      bool tall = false;
      for (Id i : near) {
        const Cell& c = design.cell(i);
        if (!std_cell(c) || !inside(c.bbox(), w.area)) continue;
        const auto [x, y] = mask.bin_of(c.center());
        if (!marked[mask.index(x, y)] && !std::binary_search(w.cells.begin(), w.cells.end(), i)) continue;
        movable.push_back(i);
        area += static_cast<double>(c.width) * static_cast<double>(c.height);
      }
      for (Id i : w.cells) {
        const Cell& c = design.cell(i);
        changed += static_cast<double>(c.width) * static_cast<double>(c.height);
        if (std::binary_search(homeless.begin(), homeless.end(), i)) fresh += static_cast<double>(c.width) * static_cast<double>(c.height);
        tall = tall || c.height > rh;
        movable.push_back(i);  // New ones are not in the index yet.
        near.push_back(i);
      }
      region::ScopeOptions so;
      std::sort(movable.begin(), movable.end());
      movable.erase(std::unique(movable.begin(), movable.end()), movable.end());
      so.cells = movable;
      so.candidates = near;
      so.reach = reach;
      const region::Scope scope = region::make_scope(design, w.area, so);
      before.clear();
      for (Id i : scope.cells) before.push_back(design.cell(i).loc);
      const double h0 = region::hpwl(design, scope);

      dp.cells = scope.cells;
      dp.obstacles = scope.obstacles;
      dp.fence = w.area;
      bool ok = false;
      bool legalized = tall || changed > opts.insert_share * area;
      if (!legalized) {
        dp.insert = w.cells;
        ok = detailed_placement(design, dp).left.empty();
        if (!ok) design.move_cells(scope.cells, before);
        legalized = !ok && last;
      }
      bool placed = false;
      if (legalized && fresh > opts.insert_share * area) {
        // The new cells start in a pile in the middle of their nets, not where
        // someone wants them: spread them first.
        RegionPlaceOptions ro;
        ro.placer = po;
        // The rest is placed well: a stronger density force from the start
        // keeps it from collapsing first.
        ro.placer.initial_density_penalty = std::max(1e-3, po.initial_density_penalty);
        s.own = true;
        const RegionPlaceResult g = place_region(design, scope, ro, ctl);
        s.own = false;
        placed = ok = g.restored.empty();
        r.global_windows += ok;
        if (!ok) HLOG_VERBOSE(log_ip, "global placement of {} cells: {}", scope.cells.size(), g.restored);
      }
      if (legalized && !placed) {
        CellLegalizerOptions lo;
        lo.cells = scope.cells;
        lo.obstacles = scope.obstacles;
        lo.fence = w.area;
        lo.padding_sites = po.padding_sites;
        lo.hard_blockages = po.hard_blockages;
        ok = legalize_cells(design, lo).failed == 0;
        if (!ok) design.move_cells(scope.cells, before);
        if (ok && dp.passes > 0) {
          dp.insert = {};
          detailed_placement(design, dp);
        }
      }
      if (!ok) {
        again.insert(again.end(), w.cells.begin(), w.cells.end());
        continue;
      }
      r.legalized_windows += legalized;
      r.candidates += scope.cells.size();
      r.hpwl_before += h0;
      r.hpwl_after += region::hpwl(design, scope);
      for (std::size_t k = 0; k < scope.cells.size(); ++k) {
        r.moved += design.cell(scope.cells[k]).loc != before[k];
        // The next windows look at the index.
        s.index.update(design, scope.cells[k]);
      }
    }
    std::sort(again.begin(), again.end());
    todo = std::move(again);
    if (whole && !todo.empty()) break;
  }
  r.failed = todo.size();
  done();
  HLOG_VERBOSE(log_ip, "incremental placement: {} changed cells in {} windows, {} of {} cells moved, {} without a place, {:.4f} s", r.changed, r.windows, r.moved,
               r.candidates, r.failed, r.seconds);
  return r;
}

// ===========================================================================
// Dense spots
// ===========================================================================

namespace {

/// Cells to take out of `area` until at most `most` nets must cross its border.
/// `kept`: nets that have their tracks already; may be null.
std::vector<Id> cells_to_move(const Design& d, const Rect& area, double most, std::span<const Id> cells, const KeptTracks* kept) {
  // Per net: its pins' cells inside, and whether it has a pin outside.
  struct NetSide {
    int inside = 0;  // cells and other pins in the area
    bool outside = false;
  };
  std::vector<Id> ids;
  for (Id c : cells)
    for (Id p : d.cell_pins(c))
      if (const Id n = d.pin(p).net; n != kInvalidId) ids.push_back(n);
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  const auto slot = [&](Id n) { return static_cast<std::size_t>(std::lower_bound(ids.begin(), ids.end(), n) - ids.begin()); };
  std::vector<NetSide> nets(ids.size());
  std::vector<std::uint8_t> in(cells.size(), 0);
  const auto cell_slot = [&](Id c) {
    const auto it = std::lower_bound(cells.begin(), cells.end(), c);
    return it != cells.end() && *it == c ? static_cast<std::ptrdiff_t>(it - cells.begin()) : -1;
  };
  double crossing = 0.0;
  std::vector<Id> seen;
  for (std::size_t k = 0; k < ids.size(); ++k) {
    if (kept && kept->crosses(ids[k])) continue;
    seen.clear();
    for (Id p : d.net_pins(ids[k])) {
      if (!area.contains(pin_location(d, p))) {
        nets[k].outside = true;
        continue;
      }
      const Id c = d.pin(p).cell;
      if (c != kInvalidId && std::find(seen.begin(), seen.end(), c) != seen.end()) continue;
      seen.push_back(c);
      ++nets[k].inside;
    }
    crossing += nets[k].outside && nets[k].inside > 0;
  }
  // Nets that no longer cross if the cell leaves, less those that start to.
  const auto gain = [&](Id c) {
    int g = 0;
    Id last[32];
    int m = 0;
    for (Id p : d.cell_pins(c)) {
      const Id n = d.pin(p).net;
      if (n == kInvalidId || std::find(last, last + m, n) != last + m) continue;
      if (m < 32) last[m++] = n;
      if (kept && kept->crosses(n)) continue;
      const NetSide& s = nets[slot(n)];
      if (s.outside && s.inside == 1) ++g;
      if (!s.outside && s.inside > 1) --g;
    }
    return g;
  };
  // Among equal gains, the cell nearest to the border: it has the shortest way out.
  struct Entry {
    int gain;
    Dbu way;
    Id cell;
    bool operator<(const Entry& o) const { return gain != o.gain ? gain < o.gain : (way != o.way ? way > o.way : cell > o.cell); }
  };
  const auto entry = [&](Id c) {
    const Point p = d.cell(c).center();
    return Entry{gain(c), std::min({p.x - area.xlo, area.xhi - p.x, p.y - area.ylo, area.yhi - p.y}), c};
  };
  std::priority_queue<Entry> queue;
  for (std::size_t k = 0; k < cells.size(); ++k) {
    const Cell& c = d.cell(cells[k]);
    if (!std_cell(c) || !area.contains(c.center())) continue;
    in[k] = 1;
    queue.push(entry(cells[k]));
  }
  std::vector<Id> out;
  const std::size_t limit = cells.size() / 4;  // More would be another placement, not a repair.
  while (crossing > most && !queue.empty() && out.size() < limit) {
    const Entry e = queue.top();
    queue.pop();
    const auto k = static_cast<std::size_t>(cell_slot(e.cell));
    if (!in[k]) continue;
    if (const Entry now = entry(e.cell); now.gain != e.gain) {
      queue.push(now);
      continue;
    }
    if (e.gain <= 0) break;
    in[k] = 0;
    out.push_back(e.cell);
    crossing -= e.gain;
    seen.clear();
    for (Id p : d.cell_pins(e.cell)) {
      const Id n = d.pin(p).net;
      if (n == kInvalidId || std::find(seen.begin(), seen.end(), n) != seen.end()) continue;
      seen.push_back(n);
      if (kept && kept->crosses(n)) continue;
      NetSide& s = nets[slot(n)];
      --s.inside;
      s.outside = true;
      // Others on it may gain now.
      if (d.net_pins(n).size() <= 100)
        for (Id q : d.net_pins(n))
          if (const Id o = d.pin(q).cell; o != kInvalidId)
            if (const std::ptrdiff_t j = cell_slot(o); j >= 0 && in[static_cast<std::size_t>(j)]) queue.push(entry(o));
    }
  }
  if (crossing > most && out.size() < limit) HLOG_VERBOSE(log_ip, "dense spot: {} nets still cross, no single cell helps", crossing);
  std::sort(out.begin(), out.end());
  return out;
}

/// The middle of the other pins of the cell's nets.
Point wanted_place(const Design& d, Id c) {
  std::vector<Dbu> xs, ys;
  for (Id p : d.cell_pins(c)) {
    const Id n = d.pin(p).net;
    if (n == kInvalidId || d.net_pins(n).size() > 100) continue;
    Rect b{std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::min(), std::numeric_limits<Dbu>::min()};
    bool any = false;
    for (Id q : d.net_pins(n)) {
      if (d.pin(q).cell == c) continue;
      const Point l = pin_location(d, q);
      b = join(b, {l.x, l.y, l.x, l.y});
      any = true;
    }
    if (!any) continue;
    xs.insert(xs.end(), {b.xlo, b.xhi});
    ys.insert(ys.end(), {b.ylo, b.yhi});
  }
  const Cell& e = d.cell(c);
  if (xs.empty()) return e.loc;
  std::sort(xs.begin(), xs.end());
  std::sort(ys.begin(), ys.end());
  // Between the middle ends, as near as possible to where it is.
  const auto mid = [](const std::vector<Dbu>& v, Dbu at) { return std::clamp(at, v[v.size() / 2 - 1], v[v.size() / 2]); };
  return {mid(xs, e.center().x) - e.width / 2, mid(ys, e.center().y) - e.height / 2};
}

}  // namespace

DenseSpotFixResult fix_dense_spots(Design& design, const GlobalRouter& router, const DenseSpotFixOptions& opts, const DenseSpots* found, RunControl* ctl) {
  DenseSpotFixResult r;
  const bool fenced = !empty(opts.fence);
  const Rect bounds = fenced ? clip(opts.fence, design.die()) : design.die();
  // Everywhere after each round: the cells that left may be too many for where they are now.
  const auto search = [&]() -> DenseSpots {
    if (opts.max_size <= 8) return router.dense_spots(design, opts.max_size);
    const DenseSpots coarse = router.dense_spots(design, {.max_size = opts.max_size * 4 / 5, .coarse = true, .usable = 0.85});
    if (coarse.spots.empty()) return {};
    return router.dense_spots(design, {.max_size = opts.max_size, .near = coarse.spots});
  };
  DenseSpots now = found ? *found : search();
  r.overflow_before = r.overflow_after = now.overflow;
  if (now.spots.empty()) return r;
  design.own_cells();
  const auto kept = router.kept_tracks(design, router.gcell_grid(design));
  for (r.rounds = 0; r.rounds < opts.rounds && !now.spots.empty(); ++r.rounds) {
    if (ctl && ctl->cancelled()) break;
    // The worst window of each place.
    std::vector<DenseSpot> places;
    for (const DenseSpot& s : now.spots)
      if (inside(s.area, bounds) && std::none_of(places.begin(), places.end(), [&](const DenseSpot& p) { return p.area.overlap_area(s.area) > 0; })) places.push_back(s);
    if (r.rounds == 0) r.spots = places.size();
    std::vector<Rect> closed;
    for (const DenseSpot& p : places) closed.push_back(p.area);
    std::vector<Id> cells;
    std::vector<Id> out;
    for (const DenseSpot& p : places) {
      cells.clear();
      for (Id i = 0; i < static_cast<Id>(design.num_cells()); ++i)
        if (const Cell& c = design.cells()[idx(i)]; !c.removed && c.bbox().overlaps(p.area)) cells.push_back(i);
      const std::vector<Id> go = cells_to_move(design, p.area, opts.usable * p.tracks, cells, kept.get());
      out.insert(out.end(), go.begin(), go.end());
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    std::erase_if(out, [&](Id i) { return !inside(design.cell(i).bbox(), bounds); });
    if (out.empty()) break;
    std::vector<Point> old;
    for (Id i : out) old.push_back(design.cell(i).loc);
    // Out of the spot on the side of the wanted place; the search for a legal
    // place starts there.
    for (Id i : out) {
      const Cell& c = design.cell(i);
      Point p = wanted_place(design, i);
      for (const Rect& a : closed) {
        const Rect b{p.x, p.y, p.x + c.width, p.y + c.height};
        if (!b.overlaps(a)) continue;
        const Dbu l = b.xhi - a.xlo, rt = a.xhi - b.xlo, dn = b.yhi - a.ylo, up = a.yhi - b.ylo;
        const Dbu m = std::min({l, rt, dn, up});
        if (m == l) p.x -= l;
        else if (m == rt) p.x += rt;
        else if (m == dn) p.y -= dn;
        else p.y += up;
      }
      p.x = std::clamp(p.x, bounds.xlo, std::max(bounds.xlo, bounds.xhi - c.width));
      p.y = std::clamp(p.y, bounds.ylo, std::max(bounds.ylo, bounds.yhi - c.height));
      design.move_cell(i, p);
    }
    DetailedPlacementOptions dp = opts.placer.detailed();
    dp.insert = out;
    dp.closed = closed;
    dp.passes = 0;
    if (fenced) dp.fence = bounds;
    const std::vector<Id> left = detailed_placement(design, dp).left;
    for (std::size_t k = 0; k < out.size(); ++k)
      if (std::find(left.begin(), left.end(), out[k]) != left.end()) design.move_cell(out[k], old[k]);
    if (left.size() == out.size()) break;
    r.moved += out.size() - left.size();
    now = search();
    HLOG_VERBOSE(log_ip, "dense spots, round {}: {} cells moved out of {} places, overflow of at least {:.0f} left", r.rounds + 1, out.size() - left.size(),
                 places.size(), now.overflow);
  }
  r.overflow_after = now.overflow;
  r.left = std::move(now);
  if (r.moved > 0) design.flush();
  return r;
}

}  // namespace hermes
