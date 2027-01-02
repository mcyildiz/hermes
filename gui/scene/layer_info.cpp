#include "gui/scene/layer_info.hpp"

#include <algorithm>
#include <cmath>
#include <format>

#include "gui/scene/layers.hpp"

namespace hermes::gui {

void set_via_types(TechInfo& t, const Design& d) {
  t.via_types = t.stack.source == "lef" ? d.via_types() : nullptr;
  t.cut_size.assign(t.stack.layers.size(), 0);
  if (!t.via_types) return;
  for (const ViaType& v : t.via_types->all()) {
    const std::int32_t lo = v.lower();
    if (lo < 0 || static_cast<std::size_t>(lo) >= t.cut_size.size()) continue;
    Dbu& s = t.cut_size[static_cast<std::size_t>(lo)];
    for (const Rect& c : v.cuts)
      if (const Dbu q = std::min(c.width(), c.height()); s == 0 || q < s) s = q;
  }
}

LayerMask visible_cuts(const TechInfo& t, double px_per_dbu) {
  LayerMask m;
  for (std::size_t l = 0; l < t.cut_size.size(); ++l) m[l] = static_cast<double>(t.cut_size[l]) * px_per_dbu >= 2.0;
  return m;
}

void add_layer_rules(TechInfo& t, const Design& d) {
  const std::size_t n = t.stack.layers.size();
  t.die = d.die();
  t.pg = t.stack.source == "lef" ? d.pg() : nullptr;
  set_via_types(t, d);
  t.obs = t.stack.source == "lef" ? d.master_shapes() : nullptr;
  if (t.obs && std::ranges::none_of(t.obs->masters, [](const auto& m) { return m.obs_end > m.begin; })) t.obs = nullptr;
  t.rules.assign(n, {});
  if (t.stack.source == "lef") {
    t.rules.assign(d.routing_layers().begin(), d.routing_layers().end());
  } else if (t.stack.source == "route file") {
    const RouteGrid& g = d.route_grid();
    for (std::size_t l = 0; l < n; ++l) {
      if (l < g.min_wire_width.size()) t.rules[l].width = std::llround(g.min_wire_width[l]);
      if (l < g.min_wire_spacing.size()) t.rules[l].spacing = std::llround(g.min_wire_spacing[l]);
    }
  }
  t.tracks.clear();
  t.tracks_derived.assign(n, false);
  for (std::size_t l = 0; l < n; ++l) {
    const bool given = track_lines(d, t.stack, static_cast<int>(l), t.stack.layers[l].dir, t.tracks);
    t.tracks_derived[l] = !given && t.stack.layers[l].pitch > 0;
  }
}

std::string pin_layer_names(const DesignSnapshot& s, const LayerStack* stack, Id pin, bool* assumed) {
  if (assumed) *assumed = false;
  const auto metals = s.routing_layers();
  std::vector<std::int32_t> on;
  for (const PinShapes::Box& b : s.pin_boxes(pin))
    if (b.layer >= 0 && static_cast<std::size_t>(b.layer) < metals.size()) on.push_back(b.layer);
  std::ranges::sort(on);
  on.erase(std::unique(on.begin(), on.end()), on.end());
  std::string names;
  for (std::int32_t l : on) names += (names.empty() ? "" : ", ") + metals[static_cast<std::size_t>(l)].name;
  if (on.empty() && stack && !stack->layers.empty()) {
    if (assumed) *assumed = true;
    names = stack->layers[0].name;
  }
  return names;
}

std::string layer_report(const TechInfo& t, double dbu_per_um, std::string_view only) {
  const bool um = dbu_per_um > 1.0;
  const double u = um ? dbu_per_um : 1.0;
  LayerSet names;
  names.set_metals(t.stack);
  const int want = only.empty() ? -1 : names.find(only) - LayerSet::kFirstMetal;
  if (!only.empty() && want < 0) return {};

  // '*' marks a value the input does not give.
  auto len = [&](double v, bool read) { return std::format("{:.6g}{}", v / u, read ? "" : "*"); };
  auto rc = [](double v) { return v < 0 ? std::string("-") : std::format("{:.6g}", v); };
  std::string s = std::format("Default rule, {}\n", um ? "lengths in um" : "lengths in design units");
  const char* row = "{:<9} {:<3} {:>9} {:>9} {:>9} {:>10} {:>12} {:>11} {:>10} {:>10}  {}\n";
  auto line = [&](const std::string& a, const std::string& b, const std::string& c, const std::string& d,
                  const std::string& e, const std::string& f, const std::string& g, const std::string& h,
                  const std::string& i, const std::string& j, const std::string& k) {
    s += std::vformat(row, std::make_format_args(a, b, c, d, e, f, g, h, i, j, k));
  };
  line("layer", "dir", "width", "spacing", "pitch", "R ohm/sq", "Carea pF/um2", "Cedge pF/um", "R ohm/um", "C fF/um", "tracks");
  bool any_rc = false, derived = false, tracks_read = false;
  for (int l = 0; l < t.stack.num_layers(); ++l) {
    if (want >= 0 && l != want) continue;
    const auto i = static_cast<std::size_t>(l);
    const LayerInfo& li = t.stack.layers[i];
    const RoutingLayer& r = t.rules[i];
    const double width = t.stack.exact_wire_width(l);
    const bool w_read = r.width > 0, s_read = r.spacing > 0, p_read = r.pitch > 0;
    const double spacing = s_read ? static_cast<double>(r.spacing) : std::max(0.0, li.pitch - width);
    // The pitch only when it says more than width + spacing.
    const bool same = std::abs(li.pitch - (width + spacing)) < 1e-6;
    derived |= !w_read || !s_read || !p_read || t.tracks_derived[i];
    tracks_read |= !t.tracks_derived[i];
    any_rc |= r.res_sq >= 0 || r.cap_area >= 0 || r.cap_edge >= 0;
    std::string rum = "-", cum = "-";
    const double wu = width / u;
    if (um && r.res_sq >= 0 && wu > 0) rum = std::format("{:.5g}*", r.res_sq / wu);
    if (um && r.cap_area >= 0 && r.cap_edge >= 0) cum = std::format("{:.5g}*", 1000.0 * (r.cap_area * wu + 2.0 * r.cap_edge));
    std::string tr;
    for (const TrackLines& g : t.tracks)
      if (g.layer == l)
        tr += std::format("{}{} from {:.6g} step {:.6g}{}", tr.empty() ? "" : ", ", g.count,
                          g.start / u, g.step / u, t.tracks_derived[i] ? "*" : "");
    line(li.name, li.dir == LayerDir::Horizontal ? "H" : "V", len(width, w_read),
         spacing > 0 ? len(spacing, s_read) : "-", same && spacing > 0 ? (p_read ? "= w+s" : "= w+s*") : len(li.pitch, p_read),
         rc(r.res_sq), rc(r.cap_area), rc(r.cap_edge), rum, cum, tr.empty() ? "-" : tr);
  }
  s += "Source: " + (t.stack.source == "lef"          ? std::string(tracks_read ? "the technology LEF, tracks from the DEF" : "the technology LEF")
                     : t.stack.source == "route file" ? std::string("the Bookshelf .route file")
                                                      : std::string("none; the design has no layer data, so the layers and all their values are assumed")) + ".";
  if (derived || any_rc) s += "\n* derived by hermes, not read from the design files.";
  if (any_rc) s += " R and C per um are for a default-width wire; C is to ground, without coupling.";
  else s += "\n- not given: the design files have no resistance or capacitance.";
  return s;
}

bool visible_tracks(const TechInfo& t, int metal, const Rect& view, Point origin, double px_per_dbu, double min_px,
                    std::vector<Instance>& out) {
  const Rect v{std::max(view.xlo, t.die.xlo), std::max(view.ylo, t.die.ylo), std::min(view.xhi, t.die.xhi),
               std::min(view.yhi, t.die.yhi)};
  if (v.xlo >= v.xhi || v.ylo >= v.yhi) return true;
  const std::uint32_t st = style::make(LayerSet::kFirstMetal + metal);
  bool all = true;
  for (const TrackLines& g : t.tracks) {
    if (g.layer != metal) continue;
    if (g.step * px_per_dbu < min_px) {
      all = false;
      continue;
    }
    const bool h = g.dir == LayerDir::Horizontal;
    const Dbu lo = h ? v.ylo : v.xlo, hi = h ? v.yhi : v.xhi;
    std::int64_t k = std::max<std::int64_t>(0, static_cast<std::int64_t>(std::ceil((static_cast<double>(lo) - g.start) / g.step - 1e-9)));
    for (; k < g.count; ++k) {
      const double p = std::floor(g.start + static_cast<double>(k) * g.step + 0.5);  // where the wires are
      if (p > static_cast<double>(hi)) break;
      const auto fx = [&](auto x) { return static_cast<float>(static_cast<double>(x) - static_cast<double>(origin.x)); };
      const auto fy = [&](auto y) { return static_cast<float>(static_cast<double>(y) - static_cast<double>(origin.y)); };
      out.push_back(h ? Instance{fx(v.xlo), fy(p), fx(v.xhi), fy(p), st} : Instance{fx(p), fy(v.ylo), fx(p), fy(v.yhi), st});
    }
  }
  return all;
}

}  // namespace hermes::gui
