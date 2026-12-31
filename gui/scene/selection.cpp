#include "gui/scene/selection.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iterator>
#include <utility>

namespace hermes::gui {

namespace {

using Kind = PickResult::Kind;

std::size_t idx(Id i) { return static_cast<std::size_t>(i); }
bool inside(const Rect& a, const Rect& b) { return a.xlo >= b.xlo && a.ylo >= b.ylo && a.xhi <= b.xhi && a.yhi <= b.yhi; }

/// Looks at the stop flag now and then.
class Stop {
 public:
  explicit Stop(const std::atomic<bool>* f) : f_(f) {}
  bool operator()() { return f_ && (++n_ & 0xfff) == 0 && f_->load(std::memory_order_relaxed); }
  bool now() const { return f_ && f_->load(std::memory_order_relaxed); }

 private:
  const std::atomic<bool>* f_;
  std::uint32_t n_ = 0;
};

void sort_unique(std::vector<Id>& v) {
  if (!std::is_sorted(v.begin(), v.end())) std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
}

std::vector<Id> merge(const std::vector<Id>& a, const std::vector<Id>& b, SelectionRequest::Op op) {
  using Op = SelectionRequest::Op;
  std::vector<Id> out;
  if (op == Op::Replace) return b;
  if (op == Op::Remove) {
    std::set_difference(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(out));
  } else if (op == Op::Toggle) {
    out.reserve(a.size() + b.size());
    std::set_symmetric_difference(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(out));
  } else {
    out.reserve(a.size() + b.size());
    std::set_union(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(out));
  }
  return out;
}

bool net_inside(const DesignSnapshot& s, Id net, const Rect& r) {
  const auto pins = s.net_pins(net);
  return !pins.empty() && std::all_of(pins.begin(), pins.end(), [&](Id p) { return r.contains(s.pin_location(p)); });
}

const char* plural(std::size_t n) { return n == 1 ? "" : "s"; }

std::string grouped(std::size_t n) {
  std::string s = std::to_string(n);
  for (int i = static_cast<int>(s.size()) - 3; i > 0; i -= 3) s.insert(static_cast<std::size_t>(i), ",");
  return s;
}

}  // namespace

bool SelectionSet::contains(const Selection& s) const {
  switch (s.kind) {
    case Kind::Cell: return std::binary_search(cells.begin(), cells.end(), s.id);
    case Kind::Net: return std::binary_search(nets.begin(), nets.end(), s.id);
    case Kind::Pin: return std::binary_search(pins.begin(), pins.end(), s.id);
    case Kind::None: return false;
    default: return std::find(metal.begin(), metal.end(), s) != metal.end();
  }
}

Selection SelectionSet::at(std::size_t i) const {
  if (i < cells.size()) return {Kind::Cell, cells[i]};
  i -= cells.size();
  if (i < nets.size()) return {Kind::Net, nets[i]};
  i -= nets.size();
  if (i < pins.size()) return {Kind::Pin, pins[i]};
  i -= pins.size();
  return i < metal.size() ? metal[i] : Selection{};
}

SelectionSet make_selection_set(const Selection& s) {
  SelectionSet out;
  if (s.kind == Kind::Cell) out.cells = {s.id};
  else if (s.kind == Kind::Net) out.nets = {s.id};
  else if (s.kind == Kind::Pin) out.pins = {s.id};
  else if (!s.empty()) out.metal = {s};
  return out;
}

std::shared_ptr<const SelectionSet> drop_removed(const DesignSnapshot& s, const std::shared_ptr<const SelectionSet>& set) {
  const auto no_cell = [&](Id i) { return idx(i) >= s.num_cells() || s.cell(i).removed; };
  const auto no_net = [&](Id i) { return idx(i) >= s.num_nets() || s.net(i).removed; };
  const auto no_pin = [&](Id i) { return idx(i) >= s.num_pins() || (s.pin(i).cell != kInvalidId && no_cell(s.pin(i).cell)); };
  const auto no_metal = [&](const Selection& m) { return m.kind == Kind::Obs && no_cell(m.id); };
  if (std::none_of(set->cells.begin(), set->cells.end(), no_cell) && std::none_of(set->nets.begin(), set->nets.end(), no_net) &&
      std::none_of(set->pins.begin(), set->pins.end(), no_pin) && std::none_of(set->metal.begin(), set->metal.end(), no_metal))
    return set;
  auto out = std::make_shared<SelectionSet>(*set);
  std::erase_if(out->cells, no_cell);
  std::erase_if(out->nets, no_net);
  std::erase_if(out->pins, no_pin);
  std::erase_if(out->metal, no_metal);
  return out;
}

bool has_wildcard(std::string_view n) { return n.find_first_of("*?") != std::string_view::npos; }

bool wildcard_match(std::string_view name, std::string_view pat) {
  std::size_t n = 0, p = 0, star = std::string_view::npos, mark = 0;
  while (n < name.size()) {
    if (p < pat.size() && pat[p] == '*') {
      star = p++;
      mark = n;
    } else if (p < pat.size() && (pat[p] == '?' || pat[p] == name[n])) {
      ++n;
      ++p;
    } else if (star != std::string_view::npos) {
      p = star + 1;
      n = ++mark;
    } else {
      return false;
    }
  }
  while (p < pat.size() && pat[p] == '*') ++p;
  return p == pat.size();
}

std::optional<SelectionSet> change_selection(const DesignSnapshot& s, const RouteShapes* routes, const SelectionSet& before,
                                             const SelectionRequest& r, std::string* why, const std::atomic<bool>* stop_flag) {
  Stop stop(stop_flag);
  SelectionSet found;
  const auto alive = [&](bool net, std::size_t i) {
    return net ? !s.net(static_cast<Id>(i)).removed : !s.cell(static_cast<Id>(i)).removed;
  };
  if (r.box && r.region) {
    const LayerSet& L = r.box->layers;
    const Rect& box = *r.region;
    const bool std_cells = L.pickable(LayerSet::kStdCells), macros = L.pickable(LayerSet::kMacros);
    for (std::size_t i = 0; (std_cells || macros) && i < s.num_cells(); ++i) {
      if (stop()) return std::nullopt;
      const Cell& c = s.cell(static_cast<Id>(i));
      if (!c.removed && (c.is_macro ? macros : std_cells) && inside(c.bbox(), box)) found.cells.push_back(static_cast<Id>(i));
    }
    if (L.pickable(LayerSet::kIoPins))
      for (Id p : s.io_pins())
        if (box.contains(s.pin_location(p))) found.pins.push_back(p);
    std::uint32_t metals = 0;
    for (int l = LayerSet::kFirstMetal; l < L.size(); ++l)
      if (L.wires_on() && L.pickable(l)) metals |= 1u << (l - LayerSet::kFirstMetal);
    if (routes && metals) {
      const Point o{routes->grid().region().xlo, routes->grid().region().ylo};
      for (std::size_t i = 0; i < s.num_nets(); ++i) {
        if (stop()) return std::nullopt;
        const Id n = static_cast<Id>(i);
        if (s.net(n).removed || (r.box->only_ndr && s.net(n).rule == kInvalidId)) continue;
        for (const RouteShapes::Wire& w : routes->wires(n))
          if ((metals >> w.layer & 1u) && inside({o.x + w.x, o.y + w.y, o.x + w.x1(), o.y + w.y1()}, box)) {
            found.nets.push_back(n);
            break;
          }
      }
    }
    sort_unique(found.pins);
  } else if (!r.names.empty() || r.region) {
    std::vector<Id>& out = r.nets ? found.nets : found.cells;
    const std::size_t n = r.nets ? s.num_nets() : s.num_cells();
    const auto in_region = [&](Id i) {
      if (!r.region) return true;
      return r.nets ? net_inside(s, i, *r.region) : inside(s.cell(i).bbox(), *r.region);
    };
    const char* kind = r.nets ? "net" : "cell";
    std::vector<std::string_view> patterns;
    std::string missing;
    std::size_t num_missing = 0;
    const auto miss = [&](std::string_view name) {
      if (++num_missing <= 5) missing += (missing.empty() ? "'" : ", '") + std::string(name) + "'";
    };
    for (const std::string& name : r.names) {
      const Id i = r.nets ? s.find_net(name) : s.find_cell(name);
      if (i != kInvalidId) {
        if (in_region(i)) out.push_back(i);
      } else if (has_wildcard(name)) {
        patterns.push_back(name);
      } else {
        miss(name);
      }
    }
    if (num_missing) {
      if (why) *why = std::format("no {} named {}{}", kind, missing, num_missing > 5 ? std::format(" and {} more", num_missing - 5) : "");
      return std::nullopt;
    }
    std::vector<char> hit(patterns.size(), 0);
    if (!patterns.empty() || r.names.empty())
      for (std::size_t i = 0; i < n; ++i) {
        if (stop()) return std::nullopt;
        if (!alive(r.nets, i)) continue;
        const Id id = static_cast<Id>(i);
        bool take = r.names.empty();
        const std::string_view name = take ? std::string_view() : r.nets ? s.net_name(id) : s.cell_name(id);
        for (std::size_t k = 0; k < patterns.size(); ++k)
          if ((!take || !hit[k]) && wildcard_match(name, patterns[k])) take = hit[k] = 1;
        if (take && in_region(id)) out.push_back(id);
      }
    for (std::size_t k = 0; k < patterns.size(); ++k)
      if (!hit[k]) miss(patterns[k]);
    if (num_missing) {
      if (why) *why = std::format("no {} matches {}", kind, missing);
      return std::nullopt;
    }
    sort_unique(out);
  }
  for (const Selection& o : r.objects) {
    if (o.kind == Kind::Cell) found.cells.push_back(o.id);
    else if (o.kind == Kind::Net) found.nets.push_back(o.id);
    else if (o.kind == Kind::Pin) found.pins.push_back(o.id);
    else if (!o.empty() && std::find(found.metal.begin(), found.metal.end(), o) == found.metal.end()) found.metal.push_back(o);
  }
  if (!r.objects.empty())
    for (auto* v : {&found.cells, &found.nets, &found.pins}) sort_unique(*v);

  using Op = SelectionRequest::Op;
  if (r.op == Op::Replace) return found;
  SelectionSet out;
  out.cells = merge(before.cells, found.cells, r.op);
  out.nets = merge(before.nets, found.nets, r.op);
  out.pins = merge(before.pins, found.pins, r.op);
  out.metal = before.metal;
  for (const Selection& m : found.metal) {
    const auto it = std::find(out.metal.begin(), out.metal.end(), m);
    if (it == out.metal.end()) {
      if (r.op != Op::Remove) out.metal.push_back(m);
    } else if (r.op != Op::Add) {
      out.metal.erase(it);
    }
  }
  if (stop.now()) return std::nullopt;
  return out;
}

SelectionTotals selection_totals(const DesignSnapshot& s, const RouteShapes* routes, const SelectionSet& set,
                                 const std::atomic<bool>* stop_flag) {
  Stop stop(stop_flag);
  SelectionTotals t;
  const auto cover = [&](const Rect& r) {
    if (!t.box) t.box = r;
    else t.box = Rect{std::min(t.box->xlo, r.xlo), std::min(t.box->ylo, r.ylo), std::max(t.box->xhi, r.xhi), std::max(t.box->yhi, r.yhi)};
  };
  for (Id i : set.cells) {
    if (stop()) return t;
    if (idx(i) >= s.num_cells()) continue;
    const Cell& c = s.cell(i);
    if (c.removed) continue;
    const double a = static_cast<double>(c.width) * static_cast<double>(c.height);
    (c.is_macro ? t.macros : t.std_cells) += 1;
    (c.is_macro ? t.macro_area : t.std_area) += a;
    t.fixed += c.fixed;
    cover(c.bbox());
  }
  for (Id n : set.nets) {
    if (stop()) return t;
    if (idx(n) >= s.num_nets() || s.net(n).removed) continue;
    ++t.nets;
    t.net_pins += s.net_pins(n).size();
    if (!s.net_pins(n).empty()) {
      const Rect b = s.net_bbox(n);
      t.hpwl += static_cast<double>(b.width() + b.height());
      cover(b);
    }
    const auto ws = routes ? routes->wires(n) : std::span<const RouteShapes::Wire>{};
    for (const RouteShapes::Wire& w : ws) t.wirelength += w.length;
    t.routed_nets += !ws.empty() || (routes && !routes->vias(n).empty());
  }
  for (Id p : set.pins) {
    if (idx(p) >= s.num_pins()) continue;
    ++t.pins;
    const Point q = s.pin_location(p);
    cover({q.x, q.y, q.x, q.y});
  }
  t.metal = set.metal.size();
  return t;
}

std::string selection_counts(const SelectionSet& set) {
  if (set.empty()) return "nothing selected";
  std::string t;
  const auto add = [&](std::size_t n, const char* what) {
    if (n) t += std::format("{}{} {}{}", t.empty() ? "" : ", ", grouped(n), what, plural(n));
  };
  add(set.cells.size(), "cell");
  add(set.nets.size(), "net");
  add(set.pins.size(), "pin");
  add(set.metal.size(), "metal shape");
  return t;
}

std::string selection_summary(const DesignSnapshot& s, const SelectionSet& set, const SelectionTotals& t) {
  if (set.empty()) return {};
  const bool um = s.dbu_per_micron() > 0;
  const double u = um ? s.dbu_per_micron() : 1.0;
  std::string out;
  const auto part = [&](const std::string& x) { out += (out.empty() ? "" : "; ") + x; };
  const auto names = [&](const std::vector<Id>& v, const char* what, auto&& name) {
    if (v.empty()) return;
    std::string x = std::format("{} {}{}: ", grouped(v.size()), what, plural(v.size()));
    constexpr std::size_t kNames = 8;
    for (std::size_t i = 0; i < std::min(kNames, v.size()); ++i) x += (i ? ", " : "") + std::string(name(v[i]));
    if (v.size() > kNames) x += ", ...";
    part(x);
  };
  names(set.cells, "cell", [&](Id i) { return s.cell_name(i); });
  if (!set.cells.empty()) part(std::format("cell area {:.6g}{}", (t.std_area + t.macro_area) / (u * u), um ? " um^2" : ""));
  names(set.nets, "net", [&](Id i) { return s.net_name(i); });
  if (!set.nets.empty())
    part(std::format("HPWL {:.6g}{}, routed wire {:.6g}{}", t.hpwl / u, um ? " um" : "", t.wirelength / u, um ? " um" : ""));
  names(set.pins, "pin", [&](Id i) {
    const Id c = s.pin(i).cell;
    return (c == kInvalidId ? std::string() : std::string(s.cell_name(c)) + "/") + std::string(s.pin_name(i));
  });
  if (!set.metal.empty()) part(std::format("{} metal shape{}", grouped(set.metal.size()), plural(set.metal.size())));
  return out;
}

// --- Highlight --------------------------------------------------------------------

namespace {

/// Area of the selected cells over the die, in bins.
std::shared_ptr<const ScalarImage> area_image(const DesignSnapshot& s, const Rect& die, const std::vector<Id>& cells, Stop& stop) {
  auto img = std::make_shared<ScalarImage>();
  constexpr double kSide = 1024;
  const double w = std::max(1.0, static_cast<double>(die.width())), h = std::max(1.0, static_cast<double>(die.height()));
  img->w = std::max(1, static_cast<int>(std::lround(kSide * w / std::max(w, h))));
  img->h = std::max(1, static_cast<int>(std::lround(kSide * h / std::max(w, h))));
  img->region = die;
  img->values.assign(static_cast<std::size_t>(img->w) * static_cast<std::size_t>(img->h), 0.0f);
  const double bw = w / img->w, bh = h / img->h;
  for (Id i : cells) {
    if (stop()) break;
    if (idx(i) >= s.num_cells() || s.cell(i).removed) continue;
    const Rect b = s.cell(i).bbox();
    const double x0 = static_cast<double>(b.xlo - die.xlo) / bw, x1 = static_cast<double>(b.xhi - die.xlo) / bw;
    const double y0 = static_cast<double>(b.ylo - die.ylo) / bh, y1 = static_cast<double>(b.yhi - die.ylo) / bh;
    const int ix1 = std::min(img->w - 1, static_cast<int>(x1)), iy1 = std::min(img->h - 1, static_cast<int>(y1));
    for (int iy = std::max(0, static_cast<int>(y0)); iy <= iy1; ++iy)
      for (int ix = std::max(0, static_cast<int>(x0)); ix <= ix1; ++ix) {
        const double ox = std::min(x1, ix + 1.0) - std::max(x0, static_cast<double>(ix));
        const double oy = std::min(y1, iy + 1.0) - std::max(y0, static_cast<double>(iy));
        if (ox > 0 && oy > 0) img->values[static_cast<std::size_t>(iy) * static_cast<std::size_t>(img->w) + static_cast<std::size_t>(ix)] += static_cast<float>(ox * oy);
      }
  }
  img->vmax = 1.0f;
  return img;
}

}  // namespace

SelectionHighlight build_highlight(const Scene& sc, const RouteShapes* routes, const TechInfo* tech, const SelectionSet& set,
                                   const Rect& window, const HighlightLimits& lim, std::shared_ptr<const ScalarImage> image,
                                   const std::atomic<bool>* stop_flag) {
  Stop stop(stop_flag);
  const DesignSnapshot& s = *sc.snap;
  SelectionHighlight h;
  h.version = sc.version;
  h.window = window;
  const std::uint32_t rs = style::make(LayerSet::kStdCells);
  const auto add_rect = [&](const Rect& b) { h.rects.push_back({sc.fx(b.xlo), sc.fy(b.ylo), sc.fx(b.xhi), sc.fy(b.yhi), rs}); };
  const auto add_pin = [&](Id p) {
    const Point q = s.pin_location(p);
    h.markers.push_back({sc.fx(q.x), sc.fy(q.y), 3.0f, 0, style::make(LayerSet::kPins, style::kMarker)});
  };

  h.cells_in_window = set.cells.size() > lim.cells;
  if (h.cells_in_window) h.image = image ? std::move(image) : area_image(s, sc.die, set.cells, stop);
  for (Id i : set.cells) {
    if (stop()) return h;
    if (idx(i) >= s.num_cells() || s.cell(i).removed) continue;
    const Rect b = s.cell(i).bbox();
    if (h.cells_in_window) {
      if (!b.overlaps(window)) continue;
      if (h.rects.size() >= lim.cells) {
        h.rects = {};
        h.rects_complete = false;
        break;
      }
    }
    add_rect(b);
  }
  for (const Selection& m : set.metal)
    if (tech)
      if (const auto b = metal_shape(*tech, s, m.kind, m.id, m.part)) add_rect(b->box);

  for (Id p : set.pins)
    if (idx(p) < s.num_pins() && h.markers.size() < lim.markers) add_pin(p);
  for (Id n : set.nets) {
    if (stop()) return h;
    if (idx(n) >= s.num_nets() || s.net(n).removed) continue;
    const auto pins = s.net_pins(n);
    const std::size_t nw = routes ? routes->wires(n).size() : 0;
    if (h.wires.size() + nw > lim.wires) {
      ++h.nets_without_wires;
      continue;
    }
    if (nw) net_wires(*routes, n, sc, h.wires);
    // A net has at most one line per pin.
    if (h.lines.size() + pins.size() <= lim.lines) net_guides(routes, n, sc, h.lines);
    else ++h.nets_without_lines;
    if (h.markers.size() + pins.size() <= lim.markers)
      for (Id p : pins) add_pin(p);
  }
  return h;
}

// --- Worker -----------------------------------------------------------------------

SelectionWorker::SelectionWorker(std::function<void()> on_ready) : on_ready_(std::move(on_ready)) {
  th_ = std::thread([this] { run(); });
}

SelectionWorker::~SelectionWorker() {
  {
    std::lock_guard lk(mu_);
    quit_ = true;
    stop_change_ = stop_view_ = true;
  }
  cv_.notify_all();
  th_.join();
}

std::uint64_t SelectionWorker::change(SelectionRequest r, Set now, std::shared_ptr<const DesignSnapshot> snap,
                                      std::shared_ptr<const RouteShapes> routes) {
  std::uint64_t ticket;
  {
    std::lock_guard lk(mu_);
    if (changes_.empty() && !changing_ && replies_.empty()) now_ = std::move(now);
    ticket = ++tickets_;
    changes_.push_back({ticket, std::move(r), std::move(snap), std::move(routes)});
    stop_view_ = true;  // The highlight of the old selection can wait.
  }
  cv_.notify_all();
  return ticket;
}

std::vector<SelectionWorker::Reply> SelectionWorker::take_replies() {
  std::lock_guard lk(mu_);
  return std::exchange(replies_, {});
}

bool SelectionWorker::busy() const {
  std::lock_guard lk(mu_);
  return changing_ || !changes_.empty() || !replies_.empty();
}

void SelectionWorker::cancel() {
  std::lock_guard lk(mu_);
  ++epoch_;
  changes_.clear();
  replies_.clear();
  changing_ = false;
  want_view_.reset();
  view_.reset();
  now_.reset();
  stop_change_ = stop_view_ = true;
}

void SelectionWorker::request_view(Set set, std::shared_ptr<const Scene> scene, std::shared_ptr<const RouteShapes> routes,
                                   std::shared_ptr<const TechInfo> tech, const Rect& window) {
  {
    std::lock_guard lk(mu_);
    if (viewing_ && viewing_set_ != set) stop_view_ = true;
    want_view_ = ViewRequest{std::move(set), std::move(scene), std::move(routes), std::move(tech), window};
  }
  cv_.notify_all();
}

std::shared_ptr<const SelectionWorker::View> SelectionWorker::take_view() {
  std::lock_guard lk(mu_);
  return std::exchange(view_, nullptr);
}

bool SelectionWorker::view_pending() const {
  std::lock_guard lk(mu_);
  return viewing_ || want_view_ || view_;
}

void SelectionWorker::run() {
  // The image does not depend on the window: kept while someone zooms and pans.
  std::weak_ptr<const SelectionSet> image_set;
  std::uint64_t image_version = 0;
  std::shared_ptr<const ScalarImage> image;
  SelectionTotals totals;  // Of image_set, too.
  std::shared_ptr<const RouteShapes> totals_routes;

  std::unique_lock lk(mu_);
  for (;;) {
    cv_.wait(lk, [&] { return quit_ || !changes_.empty() || want_view_; });
    if (quit_) return;
    const std::uint64_t epoch = epoch_;
    if (!changes_.empty()) {
      Change c = std::move(changes_.front());
      changes_.pop_front();
      const Set before = now_;
      changing_ = true;
      stop_change_ = false;
      lk.unlock();
      Reply a;
      a.ticket = c.ticket;
      static const SelectionSet kNone;
      std::string why;
      auto set = change_selection(*c.snap, c.routes.get(), before ? *before : kNone, c.r, &why, &stop_change_);
      a.ok = set.has_value();
      if (set) {
        a.totals = selection_totals(*c.snap, c.routes.get(), *set, &stop_change_);
        a.text = set->empty() ? "nothing selected" : selection_counts(*set) + " selected";
        a.set = std::make_shared<const SelectionSet>(std::move(*set));
        a.zoom = c.r.zoom;
        a.version = c.snap->version();
        a.routes = c.routes;
      } else {
        a.text = std::move(why);
      }
      c = {};
      lk.lock();
      if (epoch == epoch_) {
        changing_ = false;
        if (a.set) now_ = a.set;
        replies_.push_back(std::move(a));
      }
    } else {
      ViewRequest q = std::move(*want_view_);
      want_view_.reset();
      viewing_ = true;
      viewing_set_ = q.set;
      stop_view_ = false;
      lk.unlock();
      auto v = std::make_shared<View>();
      v->set = q.set;
      v->version = q.scene->version;
      v->routes = q.routes;
      v->alive = drop_removed(*q.scene->snap, q.set);
      const bool same = image_set.lock() == q.set && image_version == q.scene->version;
      if (!same || totals_routes != q.routes) {
        totals = selection_totals(*q.scene->snap, q.routes.get(), *q.set, &stop_view_);
        if (!same) image.reset();
      }
      v->totals = totals;
      v->highlight = build_highlight(*q.scene, q.routes.get(), q.tech.get(), *q.set, q.window, {}, image, &stop_view_);
      const bool stopped = stop_view_;
      if (stopped) {
        image_set.reset();
        image.reset();
      } else {
        image_set = q.set;
        image_version = q.scene->version;
        image = v->highlight.image;
        totals_routes = q.routes;
      }
      lk.lock();
      viewing_ = false;
      viewing_set_.reset();
      if (epoch == epoch_ && !stopped) view_ = std::move(v);
      // Stopped by a change of the selection: that asks for a new highlight,
      // unless it fails, and then this one is still wanted.
      else if (epoch == epoch_ && !want_view_ && !quit_) want_view_ = std::move(q);
    }
    if (on_ready_) {
      lk.unlock();
      on_ready_();
      lk.lock();
    }
  }
}

}  // namespace hermes::gui
