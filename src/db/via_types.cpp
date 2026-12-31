#include "hermes/db/via_types.hpp"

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
  for (const ViaType& t : types_) {
    ok = ok && (t.cut_layer == -1 || in(t.cut_layer, cut_layers_.size()));
    for (const ViaType::Pad& p : t.pads) ok = ok && in(p.layer, num_routing_layers);
  }
  if (!ok) throw std::invalid_argument("Design: via types on unknown layers");
}

std::size_t ViaTypes::memory_bytes() const {
  std::size_t n = cut_layers_.capacity() * sizeof(CutLayer) + types_.capacity() * sizeof(ViaType);
  for (const ViaType& t : types_) n += t.cuts.capacity() * sizeof(Rect) + t.pads.capacity() * sizeof(ViaType::Pad);
  return n + by_name_.size() * (sizeof(std::string) + 32);
}

}  // namespace hermes
