#include "hermes/route/via_choice.hpp"

#include <algorithm>
#include <tuple>

#include "hermes/route/packed_wire.hpp"
#include "hermes/route/via_generator.hpp"

namespace hermes {

namespace {
/// The metal of a type on one layer; empty if there is none.
Rect metal_on(const ViaType& t, std::int32_t layer) {
  Rect r{0, 0, 0, 0};
  bool any = false;
  for (const ViaType::Pad& p : t.pads) {
    if (p.layer != layer) continue;
    r = any ? Rect{std::min(r.xlo, p.box.xlo), std::min(r.ylo, p.box.ylo), std::max(r.xhi, p.box.xhi), std::max(r.yhi, p.box.yhi)} : p.box;
    any = true;
  }
  return r;
}
bool along(const Rect& r, LayerDir dir) { return dir == LayerDir::Horizontal ? r.width() >= r.height() : r.height() >= r.width(); }
}  // namespace

ViaChoice::ViaChoice(const Design& d) {
  if (d.via_types()) *this = ViaChoice(*d.via_types(), d.routing_layers(), d.dbu_per_micron());
}

ViaChoice::ViaChoice(const ViaTypes& types, std::span<const RoutingLayer> layers, double dbu_per_um) {
  ordinary_.assign(layers.size(), -1);
  // Smaller is better.
  using Rank = std::tuple<bool, bool, bool, bool, double, std::int32_t>;
  struct Candidate {
    Rank rank;
    bool upper_along, rules_ok;
    Option option;
  };
  std::vector<std::vector<Candidate>> by_layer(layers.size());
  const std::size_t n = std::min(types.size(), static_cast<std::size_t>(ViaStack::kMaxTypes));
  for (std::size_t i = 0; i < n; ++i) {
    const auto k = static_cast<std::int32_t>(i);
    const ViaType& t = types[k];
    const std::int32_t lo = t.lower();
    if (t.orient != Orient::N || lo < 0 || t.upper() != lo + 1) continue;
    const auto l = static_cast<std::size_t>(lo);
    const Rect below = metal_on(t, lo), above = metal_on(t, lo + 1);
    const bool up = along(above, layers[l + 1].dir), one = t.cuts.size() == 1;
    const bool ok = one && check_via(t, types, layers, dbu_per_um).ok();
    const auto area = [](const Rect& r) { return static_cast<double>(r.width()) * static_cast<double>(r.height()); };
    by_layer[l].push_back({{!one, !(up && along(below, layers[l].dir)), !t.is_default, !ok, area(below) + area(above), k}, up, ok, {k, below}});
  }
  for (std::size_t l = 0; l < layers.size(); ++l) {
    auto& c = by_layer[l];
    if (c.empty()) continue;
    std::ranges::sort(c, {}, &Candidate::rank);
    ordinary_[l] = c[0].option.type;
    std::vector<Option> pin{c[0].option};
    for (std::size_t i = 1; i < c.size(); ++i) {
      // Not those of the DEF: they are for power and ground.
      if (std::get<0>(c[i].rank) || !c[i].upper_along || !c[i].rules_ok || types[c[i].option.type].source == ViaSource::Def) continue;
      const Rect& m = c[i].option.metal;
      // One that covers a better one's metal never fits where that does not.
      if (std::ranges::any_of(pin, [&](const Option& o) { return o.metal.xlo >= m.xlo && o.metal.ylo >= m.ylo && o.metal.xhi <= m.xhi && o.metal.yhi <= m.yhi; })) continue;
      pin.push_back(c[i].option);
    }
    if (pin.size() < 2) continue;
    at_pin_.resize(layers.size());
    at_pin_[l] = std::move(pin);
  }
}

}  // namespace hermes
