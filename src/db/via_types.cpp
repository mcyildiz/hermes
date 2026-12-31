#include "hermes/db/via_types.hpp"

#include <array>
#include <map>
#include <algorithm>
#include <stdexcept>

namespace hermes {

std::string_view via_source_name(ViaSource s) {
  switch (s) {
    case ViaSource::Lef: return "LEF";
    case ViaSource::Def: return "DEF";
    case ViaSource::Generated: return "generated";
    case ViaSource::Unknown: break;
  }
  return "unknown";
}

std::int32_t ViaTypes::find_cut_layer(std::string_view name) const {
  const auto it = std::find_if(cut_layers_.begin(), cut_layers_.end(), [&](const CutLayer& c) { return c.name == name; });
  return it == cut_layers_.end() ? -1 : static_cast<std::int32_t>(it - cut_layers_.begin());
}

std::int32_t ViaTypes::find(std::string_view name) const {
  const auto it = by_name_.find(name);
  return it == by_name_.end() ? -1 : it->second;
}

std::int32_t ViaTypes::find_shape(const ViaType& t) const {
  for (std::size_t i = 0; i < types_.size(); ++i) {
    const ViaType& o = types_[i];
    if (o.cut_layer == t.cut_layer && o.cuts.size() == t.cuts.size() && o.pads.size() == t.pads.size() &&
        std::ranges::is_permutation(o.cuts, t.cuts) && std::ranges::is_permutation(o.pads, t.pads))
      return static_cast<std::int32_t>(i);
  }
  return -1;
}

std::int32_t ViaTypes::add(ViaType t) {
  const auto i = static_cast<std::int32_t>(types_.size());
  if (t.orient == Orient::N) by_name_.try_emplace(t.name, i);
  types_.push_back(std::move(t));
  return i;
}

double ViaTypes::resistance(std::int32_t i) const {
  const ViaType& t = (*this)[i];
  if (t.resistance >= 0.0) return t.resistance;
  if (t.cut_layer < 0 || t.cuts.empty()) return -1.0;
  const double r = cut_layers_[static_cast<std::size_t>(t.cut_layer)].resistance;
  return r < 0.0 ? -1.0 : r / static_cast<double>(t.cuts.size());
}

void ViaTypes::check(std::size_t num_routing_layers) const {
  const auto in = [](std::int32_t i, std::size_t n) { return i >= 0 && static_cast<std::size_t>(i) < n; };
  bool ok = true;
  for (const CutLayer& c : cut_layers_) ok = ok && (c.below == -1 || in(c.below, num_routing_layers)) && (c.above == -1 || in(c.above, num_routing_layers));
  for (const CutLayer& c : cut_layers_) {
    const auto known = [&](std::int32_t k) { return k == -1 || in(k, c.rules.classes.size()); };
    for (const CutEnclosure& e : c.rules.enclosures) ok = ok && known(e.cut_class);
    for (const CutLineEnd& e : c.rules.line_ends) ok = ok && known(e.cut_class);
    for (const CutSpacingTable& t : c.rules.tables) {
      for (const auto& k : t.cols) ok = ok && known(k.cut_class);
      for (const auto& k : t.rows) ok = ok && known(k.cut_class);
      ok = ok && t.apart.size() == t.rows.size() * t.cols.size() && t.facing.size() == t.apart.size();
    }
  }
  for (const ViaRule& r : rules_) {
    ok = ok && in(r.cut_layer, cut_layers_.size());
    for (const ViaRule::Metal& m : r.metal) ok = ok && (m.layer == -1 || in(m.layer, num_routing_layers));
  }
  for (const ViaType& t : types_) {
    ok = ok && (t.cut_layer == -1 || in(t.cut_layer, cut_layers_.size()));
    for (const ViaType::Pad& p : t.pads) ok = ok && in(p.layer, num_routing_layers);
  }
  if (!ok) throw std::invalid_argument("Design: via types on unknown layers");
}

std::size_t ViaTypes::memory_bytes() const {
  std::size_t n = cut_layers_.capacity() * sizeof(CutLayer) + rules_.capacity() * sizeof(ViaRule) + types_.capacity() * sizeof(ViaType);
  for (const CutLayer& c : cut_layers_)
    n += c.rules.classes.capacity() * sizeof(CutClass) + c.rules.spacings.capacity() * sizeof(CutSpacing) + c.rules.tables.capacity() * sizeof(CutSpacingTable) +
         c.rules.enclosures.capacity() * sizeof(CutEnclosure) + c.rules.line_ends.capacity() * sizeof(CutLineEnd);
  for (const ViaType& t : types_) n += t.cuts.capacity() * sizeof(Rect) + t.pads.capacity() * sizeof(ViaType::Pad);
  return n + by_name_.size() * (sizeof(std::string) + 32);
}

std::vector<std::int32_t> match_via_types(const ViaTypes& here, const ViaTypes& there) {
  std::map<std::pair<std::string_view, Orient>, std::int32_t> by_name;
  for (std::size_t i = 0; i < here.size(); ++i) by_name.try_emplace({here.all()[i].name, here.all()[i].orient}, static_cast<std::int32_t>(i));
  const auto shape = [](const ViaType& t) {
    std::vector<std::array<Dbu, 5>> v;
    for (const ViaType::Pad& p : t.pads) v.push_back({p.layer, p.box.xlo, p.box.ylo, p.box.xhi, p.box.yhi});
    for (const Rect& r : t.cuts) v.push_back({-1 - t.cut_layer, r.xlo, r.ylo, r.xhi, r.yhi});
    std::sort(v.begin(), v.end());
    return v;
  };
  std::vector<std::int32_t> out;
  for (const ViaType& t : there.all()) {
    const auto it = by_name.find({t.name, t.orient});
    out.push_back(it != by_name.end() && shape(here[it->second]) == shape(t) ? it->second : -2);
  }
  return out;
}

}  // namespace hermes
