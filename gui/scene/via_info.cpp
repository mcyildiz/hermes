#include "gui/scene/via_info.hpp"

#include <algorithm>
#include <format>
#include <iterator>
#include <map>

#include "hermes/io/common.hpp"

namespace hermes::gui {

namespace {
struct Unit {
  double scale;
  const char* name;
  explicit Unit(double dbu_per_um) : scale(dbu_per_um > 1.0 ? dbu_per_um : 1.0), name(dbu_per_um > 1.0 ? "um" : "design units") {}
  std::string operator()(Dbu v) const { return std::format("{:.6g}", static_cast<double>(v) / scale); }
};

Rect around(const Rect& a, const Rect& b) { return {std::min(a.xlo, b.xlo), std::min(a.ylo, b.ylo), std::max(a.xhi, b.xhi), std::max(a.yhi, b.yhi)}; }

/// Sizes of the cuts with their number: "0.05 x 0.05", "0.05 x 0.05 (2), ...".
std::string cut_sizes(const ViaType& t, const Unit& u) {
  std::map<std::pair<Dbu, Dbu>, std::size_t> n;
  for (const Rect& r : t.cuts) ++n[{r.width(), r.height()}];
  std::string s;
  for (const auto& [size, k] : n)
    s += std::format("{}{} x {}{}", s.empty() ? "" : ", ", u(size.first), u(size.second), n.size() > 1 ? std::format(" ({})", k) : "");
  return s;
}

/// How far the metal of a layer reaches over the cuts, in x and y (the
/// smaller side of each).
std::string enclosure(const ViaType& t, std::int32_t layer, const Unit& u) {
  if (t.cuts.empty() || layer < 0) return "-";
  Rect c = t.cuts[0], m;
  for (const Rect& r : t.cuts) c = around(c, r);
  bool any = false;
  for (const ViaType::Pad& p : t.pads)
    if (p.layer == layer) m = any ? around(m, p.box) : p.box, any = true;
  if (!any) return "-";
  return u(std::min(c.xlo - m.xlo, m.xhi - c.xhi)) + " " + u(std::min(c.ylo - m.ylo, m.yhi - c.yhi));
}
}  // namespace

std::string via_cuts_text(const ViaTypes& types, std::int32_t type, double dbu_per_um) {
  const ViaType& t = types[type];
  if (t.cuts.empty() || t.cut_layer < 0) return {};
  const Unit u(dbu_per_um);
  return std::format("{} cut{} of {} {} on {}", t.cuts.size(), t.cuts.size() == 1 ? "" : "s", cut_sizes(t, u), u.name,
                     types.cut_layers()[static_cast<std::size_t>(t.cut_layer)].name);
}

std::string via_type_report(const TechInfo& tech, double dbu_per_um, std::string_view only) {
  if (!tech.via_types) return only.empty() ? "The design has no via types: they come from a LEF or DEF." : "";
  const ViaTypes& types = *tech.via_types;
  const Unit u(dbu_per_um);
  const auto metal = [&](std::int32_t l) { return l < 0 ? std::string("-") : tech.stack.layers[static_cast<std::size_t>(l)].name; };
  const auto cut_name = [&](std::int32_t l) { return l < 0 ? std::string("-") : types.cut_layers()[static_cast<std::size_t>(l)].name; };
  const auto res = [&](std::int32_t i) { return types.resistance(i) < 0.0 ? std::string("-") : std::format("{:.4g}", types.resistance(i)); };
  const auto name = [](const ViaType& t) { return t.orient == Orient::N ? t.name : std::format("{} {}", t.name, io::orient_name(t.orient)); };

  if (const std::int32_t i = only.empty() ? -1 : types.find(only); i >= 0) {
    const ViaType& t = types[i];
    std::string s = std::format("{}: source {}{}{}, {} to {}, R {} ohm\n", t.name, via_source_name(t.source), t.is_default ? ", default" : "",
                                t.rule.empty() ? "" : ", rule " + t.rule, metal(t.lower()), metal(t.upper()), res(i));
    const auto shape = [&](const std::string& layer, const Rect& r) {
      s += std::format("  {:<10} {} {}  {} {}\n", layer, u(r.xlo), u(r.ylo), u(r.xhi), u(r.yhi));
    };
    for (const ViaType::Pad& p : t.pads) shape(metal(p.layer), p.box);
    for (const Rect& r : t.cuts) shape(cut_name(t.cut_layer), r);
    return s + "Corners from the via's origin, in " + u.name + ".";
  }

  const std::int32_t want = only.empty() ? -1 : types.find_cut_layer(only);
  if (!only.empty() && want < 0) return {};
  std::vector<std::int32_t> show;
  std::size_t wide = 4;
  for (std::int32_t i = 0; i < static_cast<std::int32_t>(types.size()); ++i)
    if (want < 0 || types[i].cut_layer == want) {
      show.push_back(i);
      wide = std::max(wide, name(types[i]).size());
    }
  std::ranges::stable_sort(show, {}, [&](std::int32_t i) { return types[i].cut_layer; });
  std::string s = std::format("{} via types, lengths in {}\n", show.size(), u.name);
  const auto line = [&](const std::string& n, std::string_view src, const std::string& cut, const std::string& from, const std::string& to, const std::string& cuts,
                        const std::string& size, const std::string& lo, const std::string& hi, const std::string& r) {
    std::format_to(std::back_inserter(s), "{:<{}} {:<9} {:<8} {:<8} {:<8} {:>5}  {:<16} {:<14} {:<14} {:>7}\n", n, wide, src, cut, from, to, cuts, size, lo, hi, r);
  };
  line("type", "source", "cut", "below", "above", "cuts", "cut size", "encl. below", "encl. above", "R ohm");
  for (const std::int32_t i : show) {
    const ViaType& t = types[i];
    line(name(t), via_source_name(t.source), cut_name(t.cut_layer), metal(t.lower()), metal(t.upper()), std::to_string(t.cuts.size()),
         t.cuts.empty() ? "-" : cut_sizes(t, u), enclosure(t, t.lower(), u), enclosure(t, t.upper(), u), res(i));
  }
  return s + "Enclosure: how far the metal reaches over the cuts, in x and y. 'via_types <type>' lists the shapes of one.";
}

}  // namespace hermes::gui
