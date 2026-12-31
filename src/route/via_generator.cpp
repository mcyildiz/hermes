#include "hermes/route/via_generator.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>

#include "hermes/config/declare.hpp"

namespace hermes {

namespace {

const OptionArea<ViaOptions> kViaOptions("via", "Via types", 25, [](auto& o) {
  using V = ViaOptions;
  o.user("generate_at_load", &V::generate_at_load, "Make via types from the design rules when a design is loaded ('generate_vias' does it at any time)");
  o.user("max_cuts", &V::max_cuts, "Most cuts of a generated via", OptionRange{1, 16}).shorts({"max_cuts"});
});

std::string um(Dbu v, double dbu) { return std::format("{:.6g}", static_cast<double>(v) / dbu); }

Rect around(const Rect& a, const Rect& b) { return {std::min(a.xlo, b.xlo), std::min(a.ylo, b.ylo), std::max(a.xhi, b.xhi), std::max(a.yhi, b.yhi)}; }
Rect around(std::span<const Rect> v) {
  Rect r = v[0];
  for (const Rect& x : v) r = around(r, x);
  return r;
}
bool holds(const Rect& a, const Rect& b) { return a.xlo <= b.xlo && a.ylo <= b.ylo && a.xhi >= b.xhi && a.yhi >= b.yhi; }

Dbu down(Dbu v, Dbu grid) {
  const Dbu m = ((v % grid) + grid) % grid;
  return v - m;
}
Dbu up(Dbu v, Dbu grid) { return -down(-v, grid); }

// --- Cut spacing -------------------------------------------------------------

using Edge = CutSpacingTable::Edge;

/// The edge of a cut that faces a neighbor to the side (across = x) or above.
Edge facing_edge(const Rect& r, bool to_side) {
  if (r.width() == r.height()) return Edge::Any;
  return (to_side ? r.height() > r.width() : r.width() > r.height()) ? Edge::Side : Edge::End;
}

/// Tables and plain spacings that hold between the cuts of one via: those of
/// the narrowest group there is.
template <class T>
CutsOf narrowest(const std::vector<T>& v) {
  CutsOf m = CutsOf::AnyNet;
  for (const T& t : v) {
    if constexpr (requires { t.adjacent; })
      if (t.adjacent > 0) continue;
    m = std::max(m, t.between);
  }
  return m;
}

/// Gap and center distance of two cuts.
struct Apart {
  double edges, centers;
  bool side, above;  ///< They run along each other: next to, over each other.
  Dbu run;
};
Apart apart(const Rect& a, const Rect& b) {
  const Dbu dx = std::max(a.xlo, b.xlo) - std::min(a.xhi, b.xhi), dy = std::max(a.ylo, b.ylo) - std::min(a.yhi, b.yhi);
  const double cx = 0.5 * static_cast<double>(a.xlo + a.xhi - b.xlo - b.xhi), cy = 0.5 * static_cast<double>(a.ylo + a.yhi - b.ylo - b.yhi);
  return {std::hypot(static_cast<double>(std::max<Dbu>(dx, 0)), static_cast<double>(std::max<Dbu>(dy, 0))), std::hypot(cx, cy), dy < 0, dx < 0, -std::min(dx, dy)};
}

struct Need {
  Dbu spacing = 0;
  bool centers = false;
  bool ok(const Apart& a) const { return (centers ? a.centers : a.edges) >= static_cast<double>(spacing) - 1e-6; }
};

/// What two cuts of one via have to keep, besides ADJACENTCUTS.
void needs_of(const CutRules& r, const Rect& a, const Rect& b, const Apart& at, std::vector<Need>& out) {
  out.clear();
  const CutsOf group = narrowest(r.spacings), tables = narrowest(r.tables);
  const std::int32_t ca = r.class_of(a.width(), a.height()), cb = r.class_of(b.width(), b.height());
  const auto area = [](const Rect& c) { return static_cast<double>(c.width()) * static_cast<double>(c.height()); };
  bool from_table = false;
  for (const CutSpacingTable& t : r.tables) {
    if (t.between != tables) continue;
    // The closest entry: a class before ALL, an edge before none.
    const auto fit = [&](const CutSpacingTable::Key& k, std::int32_t cls, Edge e) {
      if (k.cut_class != -1 && k.cut_class != cls) return -1;
      if (k.edge != Edge::Any && e != Edge::Any && k.edge != e) return -1;
      return (k.cut_class != -1 ? 2 : 0) + (k.edge != Edge::Any ? 1 : 0);
    };
    const bool to_side = at.side || !at.above;
    const Edge ea = facing_edge(a, to_side), eb = facing_edge(b, to_side);
    int best = -1;
    Dbu value = -1;
    for (std::size_t i = 0; i < t.rows.size(); ++i)
      for (std::size_t j = 0; j < t.cols.size(); ++j)
        for (const bool swapped : {false, true}) {
          const int x = fit(t.rows[i], swapped ? cb : ca, swapped ? eb : ea), y = fit(t.cols[j], swapped ? ca : cb, swapped ? ea : eb);
          if (x < 0 || y < 0 || x + y <= best) continue;
          best = x + y;
          value = ((at.side || at.above) && at.run > t.prl ? t.facing : t.apart)[i * t.cols.size() + j];
        }
    if (value >= 0) out.push_back({value, t.centers}), from_table = true;
  }
  if (from_table) return;  // The table replaces the plain spacing.
  for (const CutSpacing& s : r.spacings)
    if (s.adjacent == 0 && s.between == group && std::max(area(a), area(b)) >= s.min_area) out.push_back({s.spacing, s.centers});
}

ViaCheck check_spacing(const std::vector<Rect>& cuts, const CutRules& r, const std::string& layer, double dbu) {
  if (cuts.size() < 2) return {};
  std::vector<const Rect*> order;
  for (const Rect& c : cuts) order.push_back(&c);
  std::ranges::sort(order, {}, [](const Rect* c) { return c->xlo; });
  Dbu reach = 0;  // No rule is about cuts further apart than this.
  for (const CutSpacing& s : r.spacings) reach = std::max({reach, s.spacing, s.within});
  for (const CutSpacingTable& t : r.tables)
    for (const auto* v : {&t.apart, &t.facing})
      for (const Dbu x : *v) reach = std::max(reach, x);
  std::vector<int> close(cuts.size());
  std::vector<double> nearest(cuts.size());
  std::vector<Need> needs;
  const auto pairs = [&](auto&& f) {
    for (std::size_t i = 0; i < order.size(); ++i)
      for (std::size_t j = i + 1; j < order.size() && order[j]->xlo - order[i]->xhi <= reach; ++j)
        if (std::max(order[i]->ylo, order[j]->ylo) - std::min(order[i]->yhi, order[j]->yhi) <= reach)
          if (!f(i, j, apart(*order[i], *order[j]))) return false;
    return true;
  };
  const auto fault = [&](double have, Dbu need, const char* what) {
    return ViaCheck{ViaFault::CutSpacing, std::format("cuts {:.6g} apart on {}, needs {}{}", have / dbu, layer, um(need, dbu), what)};
  };
  ViaCheck bad;
  pairs([&](std::size_t i, std::size_t j, const Apart& a) {
    needs_of(r, *order[i], *order[j], a, needs);
    for (const Need& n : needs)
      if (!n.ok(a)) {
        bad = fault(n.centers ? a.centers : a.edges, n.spacing, n.centers ? " between centers" : "");
        return false;
      }
    return true;
  });
  if (!bad.ok()) return bad;
  for (const CutSpacing& s : r.spacings) {
    if (s.adjacent == 0 || cuts.size() <= static_cast<std::size_t>(s.adjacent)) continue;
    std::ranges::fill(close, 0);
    std::ranges::fill(nearest, 1e300);
    pairs([&](std::size_t i, std::size_t j, const Apart& a) {
      const double d = s.centers ? a.centers : a.edges;
      for (const std::size_t k : {i, j}) {
        close[k] += d < static_cast<double>(s.within);
        nearest[k] = std::min(nearest[k], d);
      }
      return true;
    });
    for (std::size_t k = 0; k < cuts.size(); ++k)
      if (close[k] >= s.adjacent && nearest[k] < static_cast<double>(s.spacing) - 1e-6)
        return fault(nearest[k], s.spacing, std::format(" for a cut with {} or more others within {}", s.adjacent, um(s.within, dbu)).c_str());
  }
  return {};
}

/// Smallest gap at which two equal cuts side by side (or one over the other)
/// keep all rules; -1: the rules give no spacing.
Dbu gap_of(const CutRules& r, Dbu w, Dbu h, bool to_side) {
  const Rect a{0, 0, w, h};
  const Dbu across = to_side ? w : h;
  Dbu gap = -1;
  Apart at = apart(a, to_side ? Rect{w, 0, 2 * w, h} : Rect{0, h, w, 2 * h});
  std::vector<Need> needs;
  needs_of(r, a, a, at, needs);
  for (const Need& n : needs) gap = std::max(gap, n.centers ? std::max<Dbu>(n.spacing - across, 0) : n.spacing);
  return gap;
}

// --- Enclosure -----------------------------------------------------------------

/// The enclosure rules for a cut on one metal layer: those of its class, else
/// those without a class.
std::vector<const CutEnclosure*> enclosures_of(const CutRules& r, std::int32_t cls, bool below) {
  std::vector<const CutEnclosure*> own, any;
  for (const CutEnclosure& e : r.enclosures) {
    if (!(below ? e.below : e.above)) continue;
    if (e.cut_class < 0) any.push_back(&e);
    else if (e.cut_class == cls) own.push_back(&e);
  }
  return own.empty() ? any : own;
}

/// Of those, the ones that count for metal of this width and length.
void keep_for(std::vector<const CutEnclosure*>& v, Dbu width, Dbu length) {
  std::erase_if(v, [&](const CutEnclosure* e) {
    return e->min_width > width || e->min_length > length || (e->kind == CutEnclosure::Kind::LineEnd && width >= e->eol_width);
  });
  Dbu most = 0;
  for (const CutEnclosure* e : v) most = std::max(most, e->min_width);
  std::erase_if(v, [&](const CutEnclosure* e) { return e->min_width < most; });
}

/// `x`, `y`: how far the metal reaches over the cuts each way.
bool keeps(const CutEnclosure& e, Dbu x, Dbu y, const Rect& cut, const Rect& pad) {
  const auto along = [&](bool long_in_x) { return (long_in_x ? x : y) >= e.a && (long_in_x ? y : x) >= e.b; };
  if (e.kind == CutEnclosure::Kind::EndSide && cut.width() != cut.height()) return along(cut.width() > cut.height());
  if (e.kind == CutEnclosure::Kind::LineEnd && pad.width() != pad.height()) return along(pad.width() > pad.height());
  return along(true) || along(false);
}

ViaCheck check_enclosure(const ViaType& t, const Rect& pad, const CutLayer& cl, bool below, const std::string& metal, double dbu) {
  const Rect all = around(t.cuts);
  const Dbu x = std::min(all.xlo - pad.xlo, pad.xhi - all.xhi), y = std::min(all.ylo - pad.ylo, pad.yhi - all.yhi);
  const Dbu width = std::min(pad.width(), pad.height()), length = std::max(pad.width(), pad.height());
  const auto have = [&] { return std::format("metal {} {} over the cut on {}", um(x, dbu), um(y, dbu), metal); };
  if (x < 0 || y < 0) return {ViaFault::Enclosure, std::format("the metal on {} does not cover the cut", metal)};
  std::vector<std::int32_t> seen;
  for (const Rect& c : t.cuts) {
    const std::int32_t cls = cl.rules.class_of(c.width(), c.height());
    if (std::ranges::find(seen, cls) != seen.end()) continue;
    seen.push_back(cls);
    auto rules = enclosures_of(cl.rules, cls, below);
    keep_for(rules, width, length);
    if (!rules.empty() && std::ranges::none_of(rules, [&](const CutEnclosure* e) { return keeps(*e, x, y, c, pad); })) {
      std::string need;
      for (const CutEnclosure* e : rules)
        need += std::format("{}{} {}{}", need.empty() ? "" : " or ", um(e->a, dbu), um(e->b, dbu),
                            e->kind == CutEnclosure::Kind::EndSide ? " (end, side)" : e->kind == CutEnclosure::Kind::LineEnd ? " (line end, side)" : "");
      return {ViaFault::Enclosure, std::format("{}, needs {}", have(), need)};
    }
    for (const CutLineEnd& e : cl.rules.line_ends) {
      if (!(below ? e.below : e.above) || (e.cut_class >= 0 && e.cut_class != cls) || width >= e.width) continue;
      const Dbu end = pad.width() == pad.height() ? std::max(x, y) : pad.width() > pad.height() ? x : y;
      if (end < e.reach) return {ViaFault::LineEnd, std::format("{}, needs {} at the ends of metal narrower than {}", have(), um(e.reach, dbu), um(e.width, dbu))};
    }
  }
  return {};
}

// --- Metal width -----------------------------------------------------------------

/// The width table for metal that runs along the layer's direction or not.
const std::vector<Dbu>& table_of(const RoutingLayer& l, bool with_layer) {
  return with_layer || l.wrong_way_width_table.empty() ? l.width_table : l.wrong_way_width_table;
}

ViaCheck check_metal(const Rect& pad, const RoutingLayer& l, bool below, std::size_t cuts, double dbu) {
  const Dbu width = std::min(pad.width(), pad.height());
  const auto fault = [&](ViaFault f, std::string text) { return ViaCheck{f, std::format("metal {} wide on {}{}", um(width, dbu), l.name, text)}; };
  const Dbu least = l.min_width > 0 ? l.min_width : l.width;
  if (width < least) return fault(ViaFault::MetalWidth, ", needs " + um(least, dbu));
  if (l.max_width > 0 && width > l.max_width) return fault(ViaFault::MetalWidth, ", at most " + um(l.max_width, dbu));
  const bool horizontal = l.dir == LayerDir::Horizontal;
  const Dbu along = horizontal ? pad.width() : pad.height(), across = horizontal ? pad.height() : pad.width();
  const auto& table = table_of(l, along >= across);
  if (!table.empty() && !std::ranges::binary_search(table, width)) return fault(ViaFault::MetalWidth, ", which is not in its width table");
  if (l.right_way_only && across > along && across > l.width)
    return {ViaFault::Direction, std::format("metal runs across {}, which allows none against its direction", l.name)};
  for (const auto& m : l.min_cuts)
    if (width > m.width && (below ? m.from_above : m.from_below) && cuts < static_cast<std::size_t>(m.cuts))
      return fault(ViaFault::MinCuts, std::format(", needs {} cuts above {}", m.cuts, um(m.width, dbu)));
  return {};
}

}  // namespace

std::string_view via_fault_name(ViaFault f) {
  switch (f) {
    case ViaFault::CutSize: return "cut size";
    case ViaFault::CutSpacing: return "cut spacing";
    case ViaFault::Enclosure: return "enclosure";
    case ViaFault::LineEnd: return "line end enclosure";
    case ViaFault::MetalWidth: return "metal width";
    case ViaFault::Direction: return "layer direction";
    case ViaFault::MinCuts: return "minimum cuts";
    case ViaFault::Grid: return "manufacturing grid";
    case ViaFault::None: break;
  }
  return "none";
}

ViaCheck check_via(const ViaType& t, const ViaTypes& types, std::span<const RoutingLayer> layers, double dbu_per_um) {
  if (t.cut_layer < 0 || t.cuts.empty()) return {};
  const double dbu = dbu_per_um > 0 ? dbu_per_um : 1.0;
  const CutLayer& cl = types.cut_layers()[static_cast<std::size_t>(t.cut_layer)];
  std::size_t cuts = 0;
  for (const Rect& c : t.cuts) {
    const std::int32_t k = cl.rules.class_of(c.width(), c.height());
    cuts += k < 0 ? 1 : static_cast<std::size_t>(cl.rules.classes[static_cast<std::size_t>(k)].cuts);
    const bool turned = k >= 0 && cl.rules.classes[static_cast<std::size_t>(k)].turn != CutClass::Turn::Any && c.width() != c.height() &&
                        (c.width() > c.height()) != (cl.rules.classes[static_cast<std::size_t>(k)].turn == CutClass::Turn::Horizontal);
    if (turned || (cl.rules.classes.empty() ? std::min(c.width(), c.height()) < cl.rules.width : k < 0))
      return {ViaFault::CutSize, std::format("a cut of {} x {} on {} {}", um(c.width(), dbu), um(c.height(), dbu), cl.name,
                                             turned ? "is turned the wrong way" : cl.rules.classes.empty() ? "is smaller than " + um(cl.rules.width, dbu) : "has no cut class")};
  }
  if (ViaCheck c = check_spacing(t.cuts, cl.rules, cl.name, dbu); !c.ok()) return c;
  const Rect all = around(t.cuts);
  for (const std::int32_t l : {cl.below, cl.above}) {
    if (l < 0) continue;
    // A pad of several boxes counts as the one over all cuts, if there is one.
    const Rect* pad = nullptr;
    Rect whole;
    for (const ViaType::Pad& p : t.pads) {
      if (p.layer != l) continue;
      whole = pad ? around(whole, p.box) : p.box;
      if (!pad || (holds(p.box, all) && !holds(*pad, all))) pad = &p.box;
    }
    if (!pad) continue;
    Rect box = holds(*pad, all) ? *pad : whole;
    const RoutingLayer& metal = layers[static_cast<std::size_t>(l)];
    // Metal narrower than a wire lies under the wire that joins it.
    const auto widen = [&](Dbu& lo, Dbu& hi) {
      if (const Dbu more = metal.width - (hi - lo); more > 0) lo -= more / 2, hi += more - more / 2;
    };
    widen(box.xlo, box.xhi);
    widen(box.ylo, box.yhi);
    if (ViaCheck c = check_enclosure(t, box, cl, l == cl.below, metal.name, dbu); !c.ok()) return c;
    if (ViaCheck c = check_metal(box, metal, l == cl.below, cuts, dbu); !c.ok()) return c;
  }
  if (const Dbu g = types.grid(); g > 1) {
    const auto off = [&](const Rect& r) { return r.xlo % g || r.ylo % g || r.xhi % g || r.yhi % g; };
    if (std::ranges::any_of(t.cuts, off) || std::ranges::any_of(t.pads, [&](const ViaType::Pad& p) { return off(p.box); }))
      return {ViaFault::Grid, "corners off the grid of " + um(g, dbu)};
  }
  return {};
}

namespace {

/// One kind of cut to try.
struct CutShape {
  Dbu w = 0, h = 0;
  std::int32_t cut_class = -1;
  std::int32_t cuts = 1;
  std::vector<const ViaRule*> rules;  ///< VIARULEs with this cut.
};

struct Reach {
  Dbu x, y;
  bool operator==(const Reach&) const = default;
};

class LayerGenerator {
 public:
  LayerGenerator(const Design& d, const ViaTypes& types, std::int32_t cut_layer, const ViaGenerateRequest& req, ViaLayerReport& out)
      : types_(types), layers_(d.routing_layers()), cl_(types.cut_layers()[static_cast<std::size_t>(cut_layer)]), req_(req), out_(out), k_(cut_layer),
        dbu_(d.dbu_per_micron() > 0 ? d.dbu_per_micron() : 1.0), grid_(std::max<Dbu>(types.grid(), 1)) {}

  void run() {
    if (cl_.below < 0 || cl_.above < 0) {
      out_.notes.push_back("no routing layer on both sides");
      return;
    }
    if (metal(0).width <= 0 || metal(1).width <= 0) {
      out_.notes.push_back("no wire width for " + (metal(0).width <= 0 ? metal(0) : metal(1)).name);
      return;
    }
    const std::vector<CutShape> shapes = cut_shapes();
    if (shapes.empty() && out_.notes.empty()) out_.notes.push_back(req_.cut_class.empty() ? "the rules give no cut size" : "no cuts of class " + req_.cut_class);
    for (const CutShape& s : shapes)
      for (int rows = 1; rows * s.cuts <= req_.max_cuts; ++rows)
        for (int cols = 1; rows * cols * s.cuts <= req_.max_cuts; ++cols) array(s, cols, rows);
    drop_larger();
  }

 private:
  const RoutingLayer& metal(int side) const { return layers_[static_cast<std::size_t>(side == 0 ? cl_.below : cl_.above)]; }
  void note(std::string n) {
    if (std::ranges::find(out_.notes, n) == out_.notes.end()) out_.notes.push_back(std::move(n));
  }

  std::vector<CutShape> cut_shapes() {
    std::vector<CutShape> v;
    const auto at = [&](Dbu w, Dbu h) -> CutShape& {
      for (CutShape& s : v)
        if (s.w == w && s.h == h) return s;
      CutShape& s = v.emplace_back();
      s.w = w, s.h = h;
      s.cut_class = cl_.rules.class_of(w, h);
      if (s.cut_class >= 0) s.cuts = cl_.rules.classes[static_cast<std::size_t>(s.cut_class)].cuts;
      return s;
    };
    for (const CutClass& c : cl_.rules.classes) {
      if (c.turn != CutClass::Turn::Vertical) at(c.length, c.width);
      if (c.turn != CutClass::Turn::Horizontal) at(c.width, c.length);
    }
    if (v.empty() && cl_.rules.width > 0) at(cl_.rules.width, cl_.rules.width);
    if (cl_.rules.classes.empty() && enclosures_of(cl_.rules, -1, true).empty() && enclosures_of(cl_.rules, -1, false).empty()) {
      // The input's vias stand in for the rules: their cuts too, where they have other sizes only.
      std::vector<Rect> own;
      for (const ViaType& t : types_.all())
        if (t.cut_layer == k_ && t.source != ViaSource::Generated && t.cuts.size() == 1) own.push_back({0, 0, t.cuts[0].width(), t.cuts[0].height()});
      if (!own.empty() && std::ranges::none_of(own, [&](const Rect& r) { return !v.empty() && r.xhi == v[0].w && r.yhi == v[0].h; })) {
        v.clear();
        for (const Rect& r : own) at(r.xhi, r.yhi);
        note("cut sizes as in the input's vias: it has none of the layer's WIDTH");
      }
    }
    for (const ViaRule& r : types_.rules()) {
      if (r.cut_layer != k_ || r.cut.width() <= 0 || r.cut.height() <= 0) continue;
      bool fits = true;
      for (int s = 0; s < 2; ++s) {
        const ViaRule::Metal& m = r.metal[s];
        if (m.max_width > 0 && (metal(s).width < m.min_width || metal(s).width > m.max_width)) fits = false;
      }
      if (fits) at(r.cut.width(), r.cut.height()).rules.push_back(&r);
      else note("VIARULE " + r.name + " is for other wire widths");
    }
    if (!req_.cut_class.empty()) {
      const std::int32_t want = cl_.rules.find_class(req_.cut_class);
      std::erase_if(v, [&](const CutShape& s) { return want < 0 || s.cut_class != want; });
    }
    std::string big;
    for (const CutShape& s : v)
      if (s.cuts > req_.max_cuts) {
        const std::string& n = cl_.rules.classes[static_cast<std::size_t>(s.cut_class)].name;
        if (big.find(n) == std::string::npos) big += (big.empty() ? "" : ", ") + std::format("{} ({})", n, s.cuts);
      }
    if (!big.empty()) note(std::format("cut classes that count as more than {} cuts are left out: {}", req_.max_cuts, big));
    return v;
  }

  /// Enclosures to try on one side, as rules, VIARULEs and else the input's
  /// vias give them, each with the long reach in x and in y.
  std::vector<Reach> reaches(const CutShape& s, int side) {
    std::vector<Reach> v;
    const auto add = [&](Dbu x, Dbu y) {
      if (std::ranges::find(v, Reach{x, y}) == v.end()) v.push_back({x, y});
    };
    const auto both = [&](Dbu a, Dbu b) { add(std::max(a, b), std::min(a, b)), add(std::min(a, b), std::max(a, b)); };
    const Dbu width = metal(side).width;
    auto rules = enclosures_of(cl_.rules, s.cut_class, side == 0);
    keep_for(rules, width, std::numeric_limits<Dbu>::max());
    for (const CutEnclosure* e : rules) {
      if (e->kind == CutEnclosure::Kind::EndSide && s.w != s.h) s.w > s.h ? add(e->a, e->b) : add(e->b, e->a);
      else add(e->a, e->b), add(e->b, e->a);
    }
    for (const ViaRule* r : s.rules)
      if (const ViaRule::Metal& m = r->metal[side]; m.a >= 0 && m.b >= 0) both(m.a, m.b);
    if (v.empty()) {
      const std::int32_t l = side == 0 ? cl_.below : cl_.above;
      for (const ViaType& t : types_.all()) {
        if (t.cut_layer != k_ || t.source == ViaSource::Generated || t.cuts.size() != 1 || t.cuts[0].width() != s.w || t.cuts[0].height() != s.h) continue;
        for (const ViaType::Pad& p : t.pads)
          if (p.layer == l && holds(p.box, t.cuts[0]))
            both(std::min(t.cuts[0].xlo - p.box.xlo, p.box.xhi - t.cuts[0].xhi), std::min(t.cuts[0].ylo - p.box.ylo, p.box.yhi - t.cuts[0].yhi));
      }
      const std::string what = std::format("no enclosure rule for cuts of {} x {} on {}", um(s.w, dbu_), um(s.h, dbu_), metal(side).name);
      note(what + (v.empty() ? " and no input via to take one from: not made" : ": enclosures as in the input's vias"));
    }
    return v;
  }

  /// Metal around `cuts` with at least this reach, as wide as a wire.
  Rect pad_for(const Rect& cuts, Reach r, int side) const {
    const RoutingLayer& l = metal(side);
    // Narrow metal may need more at its ends.
    const bool x_long = cuts.width() + 2 * r.x > cuts.height() + 2 * r.y || (cuts.width() + 2 * r.x == cuts.height() + 2 * r.y && l.dir == LayerDir::Horizontal);
    const Dbu across = std::max(x_long ? cuts.height() + 2 * r.y : cuts.width() + 2 * r.x, l.width);
    for (const CutLineEnd& e : cl_.rules.line_ends)
      if ((side == 0 ? e.below : e.above) && across < e.width) (x_long ? r.x : r.y) = std::max(x_long ? r.x : r.y, e.reach);
    Rect p{down(cuts.xlo - r.x, grid_), down(cuts.ylo - r.y, grid_), up(cuts.xhi + r.x, grid_), up(cuts.yhi + r.y, grid_)};
    const auto widen = [&](Dbu& lo, Dbu& hi, Dbu w) {
      if (hi - lo >= w) return;
      lo = down(lo - (w - (hi - lo)) / 2, grid_);
      hi = lo + w;
    };
    widen(p.xlo, p.xhi, l.width);
    widen(p.ylo, p.yhi, l.width);
    // The shorter side is its width, and has to be in the width table.
    const bool x_short = p.width() < p.height();
    const Dbu w = std::min(p.width(), p.height());
    const auto& table = table_of(l, x_short == (l.dir == LayerDir::Vertical) || p.width() == p.height());
    if (const auto it = std::ranges::lower_bound(table, w); it != table.end() && *it != w) {
      if (x_short || p.width() == p.height()) widen(p.xlo, p.xhi, *it);
      if (!x_short) widen(p.ylo, p.yhi, *it);
    }
    return p;
  }

  void array(const CutShape& s, int cols, int rows) {
    const auto pitch = [&](bool to_side) -> Dbu {
      const Dbu size = to_side ? s.w : s.h, gap = gap_of(cl_.rules, s.w, s.h, to_side);
      Dbu p = gap < 0 ? 0 : size + gap;
      if (gap < 0)
        for (const ViaRule* r : s.rules) p = std::max(p, to_side ? r->pitch_x : r->pitch_y);
      return p;
    };
    const auto lo_of = [&](int n, Dbu size, Dbu& p) {
      p = up(p, grid_);
      return down(-(static_cast<Dbu>(n - 1) * p + size) / 2, grid_);
    };
    Dbu px = cols > 1 ? pitch(true) : 0, py = rows > 1 ? pitch(false) : 0;
    if ((cols > 1 && px <= 0) || (rows > 1 && py <= 0)) {
      note("the rules give no cut spacing: only vias of one cut");
      return;
    }
    const Dbu x0 = lo_of(cols, s.w, px), y0 = lo_of(rows, s.h, py);
    ViaType t;
    t.source = ViaSource::Generated;
    t.cut_layer = k_;
    for (int j = 0; j < rows; ++j)
      for (int i = 0; i < cols; ++i) t.cuts.push_back({x0 + i * px, y0 + j * py, x0 + i * px + s.w, y0 + j * py + s.h});
    // Without a resistance per cut, that of an input via with one such cut.
    if (cl_.resistance < 0)
      for (const ViaType& o : types_.all())
        if (o.cut_layer == k_ && o.source != ViaSource::Generated && o.cuts.size() == 1 && o.resistance >= 0 && o.cuts[0].width() == s.w && o.cuts[0].height() == s.h) {
          t.resistance = o.resistance / static_cast<double>(t.cuts.size());
          break;
        }
    const Rect all = around(t.cuts);
    for (const Reach& lo : reaches(s, 0))
      for (const Reach& hi : reaches(s, 1)) {
        t.pads = {{cl_.below, pad_for(all, lo, 0)}, {cl_.above, pad_for(all, hi, 1)}};
        if (std::ranges::any_of(out_.tried, [&](const ViaCandidate& c) { return c.type.cuts == t.cuts && c.type.pads == t.pads; })) continue;
        ViaCandidate& c = out_.tried.emplace_back();
        c.type = t;
        c.type.name = std::format("{}_{}x{}{}_{}{}", cl_.name, cols, rows, shape_name(s), way(t.pads[0].box, all), way(t.pads[1].box, all));
        for (const ViaRule* r : s.rules)
          if (c.type.rule.empty()) c.type.rule = r->name;
        c.check = check_via(c.type, types_, layers_, dbu_);
        if (!c.check.ok()) c.fate = ViaCandidate::Fate::Rejected;
      }
  }

  /// Names the cut where the layer has several kinds.
  std::string shape_name(const CutShape& s) const {
    std::string n;
    if (cl_.rules.classes.size() > 1 && s.cut_class >= 0) n = "_" + cl_.rules.classes[static_cast<std::size_t>(s.cut_class)].name;
    if (s.w != s.h) n += s.w > s.h ? "_h" : "_v";
    return n;
  }
  /// H: the metal reaches further in x, V: in y, S: the same.
  static char way(const Rect& pad, const Rect& cuts) {
    const Dbu x = pad.width() - cuts.width(), y = pad.height() - cuts.height();
    return x > y ? 'H' : x < y ? 'V' : 'S';
  }

  /// Of two allowed vias with the same cuts, one with less metal on both
  /// layers can stand in for the other everywhere.
  void drop_larger() {
    for (ViaCandidate& c : out_.tried) {
      if (!c.check.ok()) continue;
      for (const ViaCandidate& o : out_.tried)
        if (&o != &c && o.check.ok() && o.type.cuts == c.type.cuts && o.type.pads != c.type.pads && holds(c.type.pads[0].box, o.type.pads[0].box) &&
            holds(c.type.pads[1].box, o.type.pads[1].box)) {
          c.fate = ViaCandidate::Fate::NotNeeded;
          break;
        }
    }
  }

  const ViaTypes& types_;
  std::span<const RoutingLayer> layers_;
  const CutLayer& cl_;
  const ViaGenerateRequest& req_;
  ViaLayerReport& out_;
  std::int32_t k_;
  double dbu_;
  Dbu grid_;
};

}  // namespace

ViaGenerateResult generate_vias(Design& d, const ViaGenerateRequest& req) {
  ViaGenerateResult out;
  const std::shared_ptr<const ViaTypes> types = d.via_types();
  if (!types) {
    if (!req.cut_layer.empty() || !req.cut_class.empty()) throw std::invalid_argument("the design has no cut layers");
    return out;
  }
  const auto cut_layers = types->cut_layers();
  const std::int32_t only = req.cut_layer.empty() ? -1 : types->find_cut_layer(req.cut_layer);
  if (!req.cut_layer.empty() && only < 0) throw std::invalid_argument("no cut layer named '" + req.cut_layer + "'");
  const auto has_class = [&](std::size_t k) { return req.cut_class.empty() || cut_layers[k].rules.find_class(req.cut_class) >= 0; };
  std::vector<ViaType> add;
  for (std::size_t k = 0; k < cut_layers.size(); ++k) {
    if ((only >= 0 && static_cast<std::int32_t>(k) != only) || !has_class(k)) continue;
    ViaLayerReport& r = out.layers.emplace_back();
    r.cut_layer = static_cast<std::int32_t>(k);
    LayerGenerator(d, *types, r.cut_layer, req, r).run();
    bool has_default = false;
    for (std::size_t i = 0; i < types->size(); ++i) {
      const ViaType& t = (*types)[static_cast<std::int32_t>(i)];
      if (t.cut_layer != r.cut_layer) continue;
      has_default |= t.is_default;
      if (t.source == ViaSource::Generated) continue;
      ++r.input_types;
      if (ViaCheck c = check_via(t, *types, d.routing_layers(), d.dbu_per_micron()); !c.ok()) r.broken.push_back({static_cast<std::int32_t>(i), std::move(c)});
    }
    for (ViaCandidate& c : r.tried) {
      if (c.fate == ViaCandidate::Fate::Rejected) {
        ++out.rejected;
        continue;
      }
      if (c.fate == ViaCandidate::Fate::NotNeeded) {
        ++out.not_needed;
        continue;
      }
      if ((c.number = types->find_shape(c.type)) >= 0) {
        c.fate = ViaCandidate::Fate::Exists;
        ++out.existing;
        continue;
      }
      // For ordinary wires: one cut, metal along both layers. Only where the input names none.
      const auto along = [&](int s) {
        const ViaType::Pad& p = c.type.pads[static_cast<std::size_t>(s)];
        return d.routing_layers()[static_cast<std::size_t>(p.layer)].dir == LayerDir::Horizontal ? p.box.width() >= p.box.height() : p.box.height() >= p.box.width();
      };
      if (!has_default && c.type.cuts.size() == 1 && along(0) && along(1)) c.type.is_default = has_default = true;
      const std::string base = c.type.name;
      const auto taken = [&](const std::string& n) { return types->find(n) >= 0 || std::ranges::any_of(add, [&](const ViaType& t) { return t.name == n; }); };
      for (int i = 2; taken(c.type.name); ++i) c.type.name = std::format("{}_{}", base, i);
      c.number = static_cast<std::int32_t>(types->size() + add.size());
      add.push_back(c.type);
      ++out.made;
    }
  }
  if (out.layers.empty() && !req.cut_class.empty()) throw std::invalid_argument("no cut class named '" + req.cut_class + "'" + (only >= 0 ? " on " + req.cut_layer : ""));
  // Which smaller via stands in for a larger one, now that they have numbers.
  for (ViaLayerReport& r : out.layers)
    for (ViaCandidate& c : r.tried)
      if (c.fate == ViaCandidate::Fate::NotNeeded)
        for (const ViaCandidate& o : r.tried)
          if (o.number >= 0 && o.fate != ViaCandidate::Fate::NotNeeded && o.type.cuts == c.type.cuts && holds(c.type.pads[0].box, o.type.pads[0].box) &&
              holds(c.type.pads[1].box, o.type.pads[1].box))
            c.number = o.number;
  if (!add.empty()) d.add_via_types(std::move(add));
  return out;
}

std::string via_generate_report(const ViaGenerateResult& r, const Design& d, bool each) {
  if (r.layers.empty()) return "The design has no cut layers: they come from a LEF.";
  const ViaTypes& types = *d.via_types();
  const double dbu = d.dbu_per_micron() > 0 ? d.dbu_per_micron() : 1.0;
  const auto layers = d.routing_layers();
  std::size_t before = 0;
  for (const ViaLayerReport& l : r.layers)
    for (const ViaCandidate& c : l.tried) before += c.fate == ViaCandidate::Fate::Exists && types[c.number].source == ViaSource::Generated;
  std::string s = std::format("{} via types made now, {} made before, {} the same as the input's, {} not needed, {} rejected\n", r.made, before, r.existing - before, r.not_needed, r.rejected);
  const auto put = [&]<class... A>(std::format_string<A...> f, A&&... a) { std::format_to(std::back_inserter(s), f, std::forward<A>(a)...); };
  using Fate = ViaCandidate::Fate;
  for (const ViaLayerReport& l : r.layers) {
    const CutLayer& cl = types.cut_layers()[static_cast<std::size_t>(l.cut_layer)];
    const auto name = [&](std::int32_t m) { return m < 0 ? std::string("no routing layer") : layers[static_cast<std::size_t>(m)].name; };
    put("\n{} ({} to {})\n", cl.name, name(cl.below), name(cl.above));
    std::size_t wide = 0;
    for (const ViaCandidate& c : l.tried)
      if (each || c.fate == Fate::Made || c.fate == Fate::Exists) wide = std::max(wide, c.type.name.size());
    std::map<ViaFault, std::pair<std::size_t, const ViaCandidate*>> why;
    std::size_t larger = 0;
    for (const ViaCandidate& c : l.tried) {
      if (c.fate == Fate::Rejected) {
        auto& w = why[c.check.fault];
        if (w.first++ == 0) w.second = &c;
      }
      larger += c.fate == Fate::NotNeeded;
      if (!each && (c.fate == Fate::Rejected || c.fate == Fate::NotNeeded)) continue;
      const Rect all = around(c.type.cuts);
      const auto over = [&](std::size_t p) {
        const Rect& b = c.type.pads[p].box;
        return um(std::min(all.xlo - b.xlo, b.xhi - all.xhi), dbu) + " " + um(std::min(all.ylo - b.ylo, b.yhi - all.yhi), dbu);
      };
      const bool made_before = c.fate == Fate::Exists && types[c.number].source == ViaSource::Generated;
      put("  {:<11} {:<{}}  {} cut{} {} x {}, enclosure {} below, {} above", c.fate == Fate::Made ? "made" : made_before ? "made before" : c.fate == Fate::Exists ? "in input" : c.fate == Fate::Rejected ? "rejected" : "not needed",
          c.type.name, wide, c.type.cuts.size(), c.type.cuts.size() == 1 ? "" : "s", um(c.type.cuts[0].width(), dbu), um(c.type.cuts[0].height(), dbu), over(0), over(1));
      if (c.fate == Fate::Rejected) put(": {}, {}", via_fault_name(c.check.fault), c.check.text);
      else if (c.fate == Fate::NotNeeded && c.number >= 0) put(": more metal than {}", types[c.number].name);
      else if (c.fate == Fate::Exists && types[c.number].name != c.type.name) put(": {}", types[c.number].name);
      s += '\n';
    }
    if (!each)
      for (const auto& [f, w] : why) put("  {} rejected by {}, e.g. {}: {}\n", w.first, via_fault_name(f), w.second->type.name, w.second->check.text);
    if (!each && larger) put("  {} not needed: more metal than another with the same cuts\n", larger);
    for (const std::string& n : l.notes) put("  {}\n", n);
    if (l.input_types) {
      put("  {} via type{} of the input checked", l.input_types, l.input_types == 1 ? "" : "s");
      if (l.broken.empty()) s += ", no rule broken\n";
      else put(", {} break{} a rule{}\n", l.broken.size(), l.broken.size() == 1 ? "s" : "", each ? ":" : std::format(", e.g. {}: {}, {}", types[l.broken[0].type].name, via_fault_name(l.broken[0].check.fault), l.broken[0].check.text));
      if (each)
        for (const auto& b : l.broken) put("    {}: {}, {}\n", types[b.type].name, via_fault_name(b.check.fault), b.check.text);
    }
    if (!cl.rules.not_applied.empty()) {
      s += "  rules of the LEF that are not applied:";
      for (const std::string& n : cl.rules.not_applied) s += " " + n;
      s += '\n';
    }
  }
  s += std::format("\nLengths in {}. {}", d.dbu_per_micron() > 0 ? "um" : "design units", each ? "'via_types' lists all types." : "'generate_vias <cut layer>' lists every shape tried.");
  return s;
}

}  // namespace hermes
