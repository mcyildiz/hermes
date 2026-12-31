#include "lef_cut_rules.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <optional>

namespace hermes::io {

namespace {

/// Reads the words of one statement in order. A step that does not find what
/// it wants returns nothing and, for number(), clears ok().
class Words {
 public:
  Words(const LefStatement& s, double dbu) : w_(s.words), dbu_(dbu) {}
  bool at_end() const { return i_ >= w_.size(); }
  bool ok() const { return ok_; }
  void bad() { ok_ = false; }
  std::string next() { return at_end() ? (bad(), std::string()) : w_[i_++]; }
  bool take(std::string_view word) {
    if (at_end() || w_[i_] != word) return false;
    ++i_;
    return true;
  }
  std::optional<double> try_number() {
    if (at_end()) return {};
    double v = 0;
    const std::string& s = w_[i_];
    const auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
    if (ec != std::errc() || p != s.data() + s.size()) return {};
    ++i_;
    return v;
  }
  double number() {
    const auto v = try_number();
    if (!v) bad();
    return v.value_or(0.0);
  }
  Dbu length() { return static_cast<Dbu>(std::llround(number() * dbu_)); }
  double area() { return number() * dbu_ * dbu_; }

 private:
  const std::vector<std::string>& w_;
  double dbu_;
  std::size_t i_ = 0;
  bool ok_ = true;
};

// CUTCLASS name WIDTH w [LENGTH l] [CUTS n] [ORIENT HORIZONTAL|VERTICAL]
bool cut_class(Words& w, CutRules& r) {
  CutClass c;
  c.name = w.next();
  if (!w.take("WIDTH")) return false;
  c.width = c.length = w.length();
  if (w.take("LENGTH")) c.length = w.length();
  if (w.take("CUTS")) c.cuts = static_cast<std::int32_t>(w.number());
  if (w.take("ORIENT")) c.turn = w.take("HORIZONTAL") ? CutClass::Turn::Horizontal : w.take("VERTICAL") ? CutClass::Turn::Vertical : (w.bad(), CutClass::Turn::Any);
  if (!w.ok() || !w.at_end() || c.width <= 0 || c.cuts < 1) return false;
  if (c.length < c.width) std::swap(c.length, c.width);
  r.classes.push_back(std::move(c));
  return true;
}

// SPACING s [CENTERTOCENTER] [SAMENET] [ADJACENTCUTS n [EXCEPTSAMEPGNET] WITHIN w | AREA a]
bool spacing(Words& w, CutRules& r) {
  CutSpacing s;
  s.spacing = w.length();
  s.centers = w.take("CENTERTOCENTER");
  if (w.take("SAMENET")) s.between = CutsOf::SameNet;
  if (w.take("ADJACENTCUTS")) {
    s.adjacent = static_cast<std::int32_t>(w.number());
    w.take("EXCEPTSAMEPGNET");
    if (!w.take("WITHIN")) return false;
    s.within = w.length();
  } else if (w.take("AREA")) {
    s.min_area = w.area();
  } else if (w.take("PARALLELOVERLAP") && w.at_end()) {
    return true;  // Between cuts on different metal: never within a via.
  }
  if (!w.ok() || !w.at_end()) return false;
  r.spacings.push_back(s);
  return true;
}

// SPACINGTABLE [DEFAULT s] [SAMENET|SAMEMETAL|SAMEVIA] [PRL p] CUTCLASS
//   {class|ALL [SIDE|END]}... {class|ALL [SIDE|END] {s1|- s2|-}...}...
bool spacing_table(Words& w, CutRules& r) {
  CutSpacingTable t;
  const Dbu other = w.take("DEFAULT") ? w.length() : -1;
  if (w.take("SAMENET")) t.between = CutsOf::SameNet;
  else if (w.take("SAMEMETAL")) t.between = CutsOf::SameMetal;
  else if (w.take("SAMEVIA")) t.between = CutsOf::SameVia;
  if (w.take("PRL")) t.prl = w.length();
  if (!w.take("CUTCLASS")) return false;  // LAYER, CENTERTOCENTER, ORTHOGONAL, ...
  using Key = CutSpacingTable::Key;
  using Edge = CutSpacingTable::Edge;
  const auto key = [&](Key& k) {
    const std::string n = w.next();
    if (n != "ALL" && (k.cut_class = r.find_class(n)) < 0) return false;
    if (w.take("SIDE")) k.edge = Edge::Side;
    else if (w.take("END")) k.edge = Edge::End;
    return true;
  };
  const auto value = [&] { return w.take("-") ? other : w.length(); };
  std::vector<Key> names;
  // Column names, then the name of the first row.
  const auto at_value = [&] {
    Words ahead = w;
    return ahead.take("-") || ahead.try_number().has_value();
  };
  while (!w.at_end() && !at_value()) {
    Key k;
    if (!key(k)) return false;
    names.push_back(k);
  }
  if (names.size() < 2) return false;
  Key row = names.back();
  names.pop_back();
  t.cols = std::move(names);
  for (;;) {
    t.rows.push_back(row);
    for (std::size_t i = 0; i < t.cols.size(); ++i) {
      t.apart.push_back(value());
      t.facing.push_back(value());
    }
    if (!w.ok()) return false;
    if (w.at_end()) break;
    if (!key(row = Key{})) return false;
  }
  r.tables.push_back(std::move(t));
  return true;
}

// ENCLOSURE [CUTCLASS c] [ABOVE|BELOW] {o1 o2 | END o1 SIDE o2 |
//   EOL w [MINLENGTH l] o1 o2} [WIDTH w | LENGTH l]
bool enclosure(Words& w, CutRules& r) {
  CutEnclosure e;
  if (w.take("CUTCLASS") && (e.cut_class = r.find_class(w.next())) < 0) return false;
  if (w.take("ABOVE")) e.below = false;
  else if (w.take("BELOW")) e.above = false;
  if (w.take("END")) {
    e.kind = CutEnclosure::Kind::EndSide;
    e.a = w.length();
    if (!w.take("SIDE")) return false;
    e.b = w.length();
  } else {
    if (w.take("EOL")) {
      e.kind = CutEnclosure::Kind::LineEnd;
      e.eol_width = w.length();
      if (w.take("MINLENGTH")) e.min_length = w.length();
    }
    e.a = w.length();
    e.b = w.length();
  }
  if (w.take("WIDTH")) {
    e.min_width = w.length();
    if (w.take("EXCEPTEXTRACUT")) {  // Fewer rules for vias with a second cut nearby: keep the strict one.
      w.length();
      w.take("PRL") || w.take("NOSHAREDEDGE");
    }
  } else if (w.take("LENGTH")) {
    e.min_length = w.length();
  }
  if (!w.ok() || !w.at_end()) return false;
  r.enclosures.push_back(e);
  return true;
}

// EOLENCLOSURE w [CUTCLASS c] [ABOVE|BELOW] o
bool line_end(Words& w, CutRules& r) {
  CutLineEnd e;
  e.width = w.length();
  if (w.take("CUTCLASS") && (e.cut_class = r.find_class(w.next())) < 0) return false;
  if (w.take("ABOVE")) e.below = false;
  else if (w.take("BELOW")) e.above = false;
  e.reach = w.length();
  if (!w.ok() || !w.at_end()) return false;
  r.line_ends.push_back(e);
  return true;
}

}  // namespace

CutRules read_cut_rules(const LefCutLayer& l, double dbu) {
  CutRules r;
  const auto skip = [&](const LefStatement& s) {
    const std::string n = s.property.empty() ? s.words[0] : s.property;
    if (std::ranges::find(r.not_applied, n) == r.not_applied.end()) r.not_applied.push_back(n);
  };
  // The other rules name the classes, which may come after them.
  for (const LefStatement& s : l.rules)
    if (s.property == "LEF58_CUTCLASS") {
      Words w(s, dbu);
      if (!w.take("CUTCLASS") || !cut_class(w, r)) skip(s);
    }
  for (const LefStatement& s : l.rules) {
    if (s.property == "LEF58_CUTCLASS" || s.property == "LEF58_TYPE" || s.property == "LEF58_BACKSIDE") continue;
    Words w(s, dbu);
    const std::string k = w.next();
    bool ok = false;
    if (k == "WIDTH") {
      r.width = w.length();
      ok = w.ok();
    } else if (k == "SPACING") {
      ok = spacing(w, r);
    } else if (k == "SPACINGTABLE") {
      ok = spacing_table(w, r);
    } else if (k == "ENCLOSURE") {
      ok = enclosure(w, r);
    } else if (k == "EOLENCLOSURE") {
      ok = line_end(w, r);
    }
    if (!ok) skip(s);
  }
  return r;
}

void read_metal_rules(const LefLayer& l, double dbu, RoutingLayer& out) {
  for (const LefStatement& s : l.via_rules) {
    Words w(s, dbu);
    const std::string k = w.next();
    if (k == "MINWIDTH") {
      const Dbu v = w.length();
      if (w.at_end()) out.min_width = v;  // Not WRONGDIRECTION and the like.
    } else if (k == "MAXWIDTH") {
      out.max_width = w.length();
    } else if (k == "WIDTHTABLE") {
      std::vector<Dbu> t;
      while (const auto v = w.try_number()) t.push_back(static_cast<Dbu>(std::llround(*v * dbu)));
      std::ranges::sort(t);
      if (w.take("WRONGDIRECTION")) out.wrong_way_width_table = std::move(t);
      else out.width_table = std::move(t);
    } else if (k == "MINIMUMCUT") {
      RoutingLayer::MinCuts m;
      m.cuts = static_cast<std::int32_t>(w.number());
      if (!w.take("WIDTH")) continue;
      m.width = w.length();
      if (w.take("WITHIN")) w.length();
      if (w.take("FROMABOVE")) m.from_below = false;
      else if (w.take("FROMBELOW")) m.from_above = false;
      if (w.ok() && w.at_end()) out.min_cuts.push_back(m);  // LENGTH, AREA: wide metal nearby, not the via's own.
    }
  }
}

}  // namespace hermes::io
