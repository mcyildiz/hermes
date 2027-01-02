#include "gui/scene/commands.hpp"

#include <cmath>
#include <cstdlib>
#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "gui/scene/layer_info.hpp"
#include "gui/scene/selection.hpp"
#include "gui/scene/session.hpp"
#include "gui/scene/via_info.hpp"
#include "hermes/config/declare.hpp"
#include "hermes/io/ispd_gr.hpp"
#include "hermes/log/log_options.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/place/placement_options.hpp"
#include "hermes/qor/qor.hpp"

namespace hermes::gui {

std::vector<std::string> split_command_line(std::string_view line) {
  std::vector<std::string> out;
  std::string cur;
  bool quote = false, any = false;
  for (char c : line) {
    if (c == '"') {
      quote = !quote;
      any = true;
    } else if (!quote && (c == ' ' || c == '\t')) {
      if (any) out.push_back(std::move(cur));
      cur.clear();
      any = false;
    } else {
      cur += c;
      any = true;
    }
  }
  if (any) out.push_back(std::move(cur));
  return out;
}

namespace {

CommandResult fail(std::string t) { return {false, std::move(t), {}, {}}; }
CommandResult ok(std::string t = {}) { return {true, std::move(t), {}, {}}; }

double dbu_per_um(const Session& s) {
  auto snap = s.snapshot();
  return snap && snap->dbu_per_micron() > 0 ? snap->dbu_per_micron() : 1.0;
}

bool parse_double(const std::string& s, double& v) {
  char* e = nullptr;
  v = std::strtod(s.c_str(), &e);
  return e && *e == 0 && !s.empty();
}

/// A step command's key=value arguments. Options count for this step only,
/// on top of the session's; keys that are no options (region, mode) stay text.
struct StepArgs {
  Config cfg;
  std::map<std::string, std::string, std::less<>> own;
  /// gr, db.model and sta options: the engines keep them between steps, so
  /// they stay set for the session (keep_options()).
  std::vector<std::string> kept;
  bool router = false;  ///< Router options were given.
  bool has(std::string_view k) const { return own.find(k) != own.end(); }
};

using Names = std::initializer_list<std::string_view>;

/// `shorts`: short names the step takes (Config::from_short), `areas`: the
/// prefixes of full names, `own`: keys that are no options.
bool parse_step(const CommandContext& c, const std::vector<std::string>& a, Names shorts, Names areas, Names own,
                StepArgs& st, std::string* why) {
  st.cfg = c.session.config();
  const auto in = [](Names l, std::string_view k) { return std::find(l.begin(), l.end(), k) != l.end(); };
  for (std::size_t i = 1; i < a.size(); ++i) {
    const auto eq = a[i].find('=');
    if (eq == std::string::npos || eq == 0) {
      *why = "expected key=value, got '" + a[i] + "'";
      return false;
    }
    const std::string k = a[i].substr(0, eq), v = a[i].substr(eq + 1);
    if (in(own, k)) {
      st.own[k] = v;
      continue;
    }
    std::vector<std::string> names;
    if (in(shorts, k)) names = Config::from_short(k);
    else if (const OptionInfo* o = Config::find(k);
             o && (in(areas, o->area) || std::any_of(o->shorts.begin(), o->shorts.end(), [&](auto& x) { return in(shorts, x); })))
      names = {k};
    if (names.empty()) {
      if (Config::find(k)) {
        *why = "'" + a[0] + "' does not use " + k;
      } else if (k.find('.') != std::string::npos) {
        *why = Config::unknown_message(k);
      } else {
        std::string list;
        for (Names l : {own, shorts})
          for (auto x : l) list += (list.empty() ? "" : " ") + std::string(x);
        *why = "unknown option '" + k + "' (" + list + ", or a full name; see 'options')";
      }
      return false;
    }
    try {
      for (const std::string& n : names) {
        st.cfg.set(n, v, a[0]);
        const std::string& area = Config::find(n)->area;
        const bool router = area == "gr" || area == "db.model";
        st.router |= router;
        if (router || area == "sta") st.kept.push_back(n);
      }
    } catch (const ConfigError& e) {
      *why = e.what();
      return false;
    }
  }
  return true;
}

/// After the step started: its router and timing options stay set. Says so.
std::string keep_options(CommandContext& c, const StepArgs& st) {
  if (st.kept.empty()) return {};
  Config cfg = c.session.config();
  std::string t;
  for (const auto& n : st.kept) {
    cfg.set(n, st.cfg.get(n), st.cfg.origin(n));
    t += (t.empty() ? "" : ", ") + n + " = " + st.cfg.get(n);
  }
  c.session.set_config(std::move(cfg));
  return " (stays set: " + t + ")";
}

void set_timing(FlowEngines& eng, const Config& cfg) {
  eng.timing = cfg.of<TimingOptions>();
}

/// "x0,y0,x1,y1" in microns.
bool parse_region(std::string t, double dbu_per_um, Rect& r, std::string* why) {
  double v[4];
  for (char& ch : t)
    if (ch == ',') ch = ' ';
  const auto w = split_command_line(t);
  bool good = w.size() == 4;
  for (int i = 0; good && i < 4; ++i) good = parse_double(w[static_cast<std::size_t>(i)], v[i]);
  if (!good || !(v[2] > v[0]) || !(v[3] > v[1])) {
    *why = "region must be x0,y0,x1,y1 in microns with x1>x0, y1>y0";
    return false;
  }
  r = {static_cast<Dbu>(std::llround(v[0] * dbu_per_um)), static_cast<Dbu>(std::llround(v[1] * dbu_per_um)),
       static_cast<Dbu>(std::llround(v[2] * dbu_per_um)), static_cast<Dbu>(std::llround(v[3] * dbu_per_um))};
  return true;
}

/// Where a step works: its region= if given ("all" = the whole design), else
/// the session's region ('region set'). Empty = the whole design.
bool step_region(const Session& s, const StepArgs& st, std::optional<Rect>& r, std::string* why) {
  auto it = st.own.find("region");
  if (it == st.own.end()) {
    r = s.region();
    return true;
  }
  if (it->second == "all") return true;
  Rect a;
  if (!parse_region(it->second, dbu_per_um(s), a, why)) return false;
  r = a;
  return true;
}

/// " in region ..." for a step's start message.
std::string in_region(const std::optional<Rect>& r, double s) { return r ? " in region " + region_text(*r, s) : ""; }

/// Reader and writer options of open/save: "def.nets=0" or "io.user.def.nets=0".
bool parse_io(const std::vector<std::string>& a, io::Options& o, std::string* why) {
  Config check;
  for (std::size_t i = 2; i < a.size(); ++i) {
    const auto eq = a[i].find('=');
    std::string k = a[i].substr(0, eq);
    if (!k.starts_with("io.")) k = "io.user." + k;
    try {
      check.set(k, eq == std::string::npos ? "1" : a[i].substr(eq + 1), a[0]);
    } catch (const ConfigError& e) {
      *why = e.what();
      return false;
    }
  }
  o = check.of<io::Options>();
  return true;
}

/// One option per line; `what`: "" = user options, "all", "changed", or a
/// part of a name (that finds debug and private ones too).
std::string options_text(const Config& cfg, const std::string& what) {
  std::string s;
  for (const OptionInfo& o : Config::options()) {
    const std::string from = cfg.origin(o.name);
    const bool show = what == "all" ? true
                      : what == "changed" ? !from.empty()
                      : what.empty() ? o.level == OptionLevel::User
                      : Config::find(what) ? o.name == what
                                     : o.name.find(what) != std::string::npos;
    if (!show) continue;
    s += std::format("{:<38} {}\n    {}{}{}\n", o.name + " = " + cfg.get(o.name),
                     from.empty() ? "" : "[" + from + "; default " + o.default_value + "]", o.help,
                     o.range.empty() ? "" : "  (" + o.range + ")", o.startup_only ? "  (read at startup only)" : "");
  }
  if (!s.empty()) s.pop_back();
  return s;
}

/// After options changed: log levels count at once, the rest from the next step.
std::string applied(const Session& s) {
  return s.busy() ? "\n(" + s.job_kind() + " is running with the options it started with; the change counts from the next step)" : "";
}

std::string um_text(double dbu, double dbu_per_um) {
  return dbu_per_um > 1.0 ? std::format("{:.6g} um", dbu / dbu_per_um) : std::format("{:.6g}", dbu);
}

std::string region_place_text(const RegionPlaceResult& r, double s) {
  const std::string head = "placement in region " + region_text(r.area, s) + ": ";
  if (r.cells == 0) return head + "no placed std cell lies wholly inside, nothing moved";
  if (!r.restored.empty()) return head + "nothing changed: " + r.restored;
  std::string t = head + std::format("{} cells, {} iterations, HPWL of their nets {} -> {} ({:+.2f}%), density overflow {:.4f}",
                                     r.cells, r.iterations, um_text(r.hpwl_before, s), um_text(r.hpwl_after, s),
                                     r.hpwl_before > 0 ? 100.0 * (r.hpwl_after / r.hpwl_before - 1.0) : 0.0, r.density_overflow);
  t += r.legalize.legalized > 0 ? ", legal" : ", not legalized";
  if (r.density_raised)
    t += std::format("\n  density {:.2f}: the cells there need more than the target density", r.density);
  if (r.across > 0) t += std::format("\n  {} cells cross the border and stayed", r.across);
  if (r.macros > 0) t += std::format("\n  {} movable macros stayed", r.macros);
  return t;
}

std::string placement_text(const PlacementResult& r, bool legalized, double dbu_per_um) {
  return std::format("placement{}: {} iterations, HPWL {}, density overflow {:.4f}, est. routing overflow {:.4g}{}",
                     r.cancelled ? " (cancelled)" : "", r.iterations, um_text(r.hpwl, dbu_per_um), r.density_overflow,
                     r.overflow,
                     legalized ? std::format(", legalized in {:.0f} ms", r.legalize_ms) : ", not legalized");
}

/// The overflow, and how much of it no route avoids.
std::string overflow_text(const GlobalRouteResult& g) {
  std::string t = std::format("overflow {:.4g} on {} edges", g.total_overflow, g.overflow_edges);
  if (g.pin_overflow > 0) t += std::format(" (at least {:.4g} from pin density: only moving cells helps)", g.pin_overflow);
  return t;
}

std::string route_text(const RouteStepResult& r, double dbu_per_um) {
  const GlobalRouteResult& g = r.stats;
  if (r.stage) {
    const std::string name = std::format("global_route {}{}", route_stage_name(*r.stage), g.cancelled ? " (cancelled)" : "");
    if (*r.stage == RouteStage::Steiner)
      return std::format("{}: {} nets, tree length {} (spanning trees {}, {:+.2f}%), {} Steiner points, {} moved off "
                         "blocked GCells, {} dropped, {:.3f} s. The next 'global_route pattern' uses these trees",
                         name, g.nets_routed, um_text(g.wirelength, dbu_per_um), um_text(g.spanning_length, dbu_per_um),
                         g.spanning_length > 0 ? 100.0 * (g.wirelength / g.spanning_length - 1.0) : 0.0, g.steiner_points,
                         g.steiner_moved, g.steiner_dropped, r.seconds);
    std::string t = std::format("{}: WL {}, {}, max util {:.2f}", name, um_text(g.wirelength, dbu_per_um),
                                overflow_text(g), g.max_utilization);
    if (*r.stage == RouteStage::Pattern)
      t += g.steiner_points > 0 ? std::format(", on Steiner trees ({} points, {} moved off full or blocked GCells, {} dropped)",
                                              g.steiner_points, g.steiner_moved, g.steiner_dropped)
                                : std::string(", on spanning trees");
    if (*r.stage == RouteStage::RipupReroute) t += std::format(", {} iterations", g.iterations);
    if (*r.stage == RouteStage::LayerAssign) t += std::format(", {} vias", g.vias);
    return t + std::format(", {:.3f} s", r.seconds);
  }
  std::string head = r.incremental ? std::format("global route (incremental, {} nets rerouted, {} repaired)",
                                                 r.reroute.nets_rerouted, r.reroute.nets_repaired)
                                   : std::format("global route ({} nets, {} RRR iterations)", g.nets_routed, g.iterations);
  std::string t = std::format("{}{}: WL {}, {}, max util {:.2f}, {} vias, {:.3f} s", head,
                              g.cancelled ? " (cancelled)" : "", um_text(g.wirelength, dbu_per_um), overflow_text(g),
                              g.max_utilization, g.vias, r.seconds);
  if (r.kept.nets > 0) t += std::format("; fixed wires of {} net{} stayed", r.kept.nets, r.kept.nets == 1 ? "" : "s");
  if (r.kept.open > 0) t += std::format(", {} of these nets are not connected ({} pins without a wire)", r.kept.open, r.kept.open_pins);
  if (r.detailed > 0) t += std::format("; detailed wires of {} net{} stayed", r.detailed, r.detailed == 1 ? "" : "s");
  if (r.detailed_lost > 0) t += std::format("; detailed wires of {} net{} were replaced", r.detailed_lost, r.detailed_lost == 1 ? "" : "s");
  return t;
}

std::string timing_text(const TimingStepResult& t) {
  if (!t.ran) return "timing is off (sta.user.engine = none; graph uses Liberty and SDC)";
  const auto line = [](const TimingSummary& s) {
    return std::format("worst slack {:.2f} ps, TNS {:.2f} ps, {} of {} endpoints fail", s.worst_slack, s.tns, s.violations, s.endpoints);
  };
  if (t.setup.endpoints == 0 && !t.hold) return std::format("timing: WNS {:.2f} ps, TNS {:.2f} ps ({})", t.wns_ps, t.tns_ps, t.model);
  std::string s = std::format("timing: {} ({})", line(t.setup), t.model);
  if (t.hold) s += "\n  hold: " + line(*t.hold);
  return s;
}

/// The worst paths, one line per pin.
std::string path_text(const TimingStepResult& t) {
  std::string s;
  for (const TimingStepResult::Path& p : t.paths) {
    s += std::format("\npath with slack {:.2f} ps: arrival {:.2f}, required {:.2f}\n     arrival     delay      slew", p.slack,
                     p.required - p.slack, p.required);
    double last = p.points.empty() ? 0.0 : p.points.front().arrival;
    for (const TimingStepResult::PathPoint& x : p.points) {
      s += std::format("\n  {:10.2f}{:10.2f}{:10.2f}  {} {}{}", x.arrival, x.arrival - last, x.slew, x.rise ? "rise" : "fall", x.pin,
                       x.master.empty() ? "" : " (" + x.master + ")");
      last = x.arrival;
    }
  }
  return s;
}

std::string legalize_text(const LegalizeStepResult& r, double dbu_per_um) {
  const double d = r.hpwl_before > 0 ? 100.0 * (r.hpwl_after / r.hpwl_before - 1.0) : 0.0;
  const int n = r.cells.legalized + r.cells.failed;
  std::string cells = std::format("{} cells ({} failed", r.cells.legalized, r.cells.failed);
  if (r.cells.unpadded > 0) cells += std::format(", {} without room for padding", r.cells.unpadded);
  cells += std::format(") moved {} on average", um_text(n > 0 ? r.cells.total_displacement / n : 0.0, dbu_per_um));
  if (const DetailedPlacementResult& p = r.detailed; p.passes > 0)
    cells += std::format(", detailed placement {:+.2f}%", 100.0 * (p.hpwl_after / std::max(1.0, p.hpwl_before) - 1.0));
  return std::format("legalize: {}, {} macros, HPWL {} -> {} ({:+.2f}%), {}, {:.3f} s",
                     cells, r.macros.moved, um_text(r.hpwl_before, dbu_per_um),
                     um_text(r.hpwl_after, dbu_per_um), d,
                     r.legal ? "legal" : "NOT legal: " + r.violation, r.seconds);
}

/// "routes|insts|nets <name>... | region=... | all"
std::string delete_args() {
  std::string t;
  for (const DeleteType& d : delete_types()) t += (t.empty() ? "" : "|") + std::string(d.name);
  return t + " <name>... | selected | region=x0,y0,x1,y1 | all [fixed=yes]";
}

/// "[global|detailed|fixed] [<net>... | ...]"
std::string wire_status_args() {
  std::string t;
  for (const WireStatusInfo& s : wire_statuses()) t += (t.empty() ? "[" : "|") + std::string(s.name);
  return t + "] [<net>... | selected | clicked | region=x0,y0,x1,y1 | all]";
}

/// Names of cells or nets in a step's argument: a,b,c; "selected" stands for
/// the selected ones.
bool parse_objects(const CommandContext& c, const std::string& list, bool nets, std::vector<Id>& ids, std::string* why) {
  const auto snap = c.session.snapshot();
  if (!snap) {
    *why = "no design loaded";
    return false;
  }
  const char* kind = nets ? "net" : "cell";
  std::stringstream ss(list);
  for (std::string n; std::getline(ss, n, ',');) {
    if (n == "selected") {
      const auto set = c.view.selected();
      if (!set || (nets ? set->nets : set->cells).empty()) {
        *why = std::format("no {} is selected", kind);
        return false;
      }
      const auto& v = nets ? set->nets : set->cells;
      ids.insert(ids.end(), v.begin(), v.end());
      continue;
    }
    ids.push_back(nets ? snap->find_net(n) : snap->find_cell(n));
    if (ids.back() == kInvalidId) {
      *why = std::format("no {} named '{}'", kind, n);
      return false;
    }
  }
  return true;
}

/// Starts place / global_place in a region.
bool start_region_place(CommandContext& c, const PlacerOptions& p, const Config& cfg, const Rect& region, bool route,
                        std::string* why) {
  return c.session.start_task(
      route ? "placement + route" : "placement",
      [p, cfg, region, route, s = dbu_per_um(c.session)](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
        set_timing(eng, cfg);
        ctl.begin_stage("region placement", 0.0, route ? 0.6 : 1.0);
        out.region_place = place_region_design(d, eng, p, region, &ctl).place;
        out.summary = region_place_text(*out.region_place, s);
        if (!route || ctl.cancelled()) return;
        ctl.begin_stage("global route", 0.6, 1.0);
        out.route = reroute_region_design(d, eng, region, &ctl);
        out.summary += "\n" + route_text(*out.route, s);
      },
      true, why);
}

}  // namespace

CommandResult selection_result(ViewApi& v, std::uint64_t ticket) {
  auto reply = std::make_shared<std::optional<ViewApi::SelectionReply>>(v.selection_reply(ticket));
  const auto result = [reply] { return CommandResult{(*reply)->ok, (*reply)->text, {}, {}}; };
  if (*reply) return result();
  CommandResult c;
  c.wait_until = [&v, ticket, reply] {
    if (!*reply) *reply = v.selection_reply(ticket);
    return reply->has_value();
  };
  c.finish = result;
  return c;
}

std::string region_text(const Rect& r, double s) {
  return std::format("{:.10g},{:.10g},{:.10g},{:.10g}", static_cast<double>(r.xlo) / s, static_cast<double>(r.ylo) / s,
                     static_cast<double>(r.xhi) / s, static_cast<double>(r.yhi) / s);
}

CommandRegistry::CommandRegistry() {
  add({"help", "[command]", "List commands, or show one command's help", false,
       [this](CommandContext&, const std::vector<std::string>& a) {
         if (a.size() > 1) {
           const Command* c = find(a[1]);
           if (!c) return fail("no command '" + a[1] + "'");
           return ok(c->name + " " + c->args + "\n  " + c->help + (c->edits_design ? "\n  (changes the design)" : ""));
         }
         return ok(help());
       }});
  add({"open", "<path> [key=value ...]", "Open a directory or file (LEF/DEF, Bookshelf, .hdb) in the background",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: open <path> [key=value ...]");
         io::Options o;
         std::string why;
         if (!parse_io(a, o, &why)) return fail(why);
         if (!c.session.open(a[1], o, &why)) return fail(why);
         return ok("loading " + a[1] + " ...");
       }});
  add({"synth", "<cells> [ordered|random|unplaced]", "Generate a synthetic design (benchmarks, demos)", true,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: synth <cells> [ordered|random|unplaced]");
         SyntheticOptions o;
         double n = 0;
         if (!parse_double(a[1], n) || n < 1) return fail("bad cell count '" + a[1] + "'");
         o.cells = static_cast<int>(n);
         if (a.size() > 2) {
           if (a[2] == "random") o.placement = SyntheticOptions::Placement::Random;
           else if (a[2] == "unplaced") o.placement = SyntheticOptions::Placement::Unplaced;
           else if (a[2] != "ordered") return fail("placement must be ordered, random or unplaced");
         }
         std::string why;
         if (!c.session.open_synthetic(o, &why)) return fail(why);
         return ok(std::format("generating {} cells ...", o.cells));
       }});
  add({"flow", "[key=value ...]",
       "Run the whole flow as one background job: place, global route, timing, QoR. Options: density iters "
       "overflow density_regions padding route dr dp dp_congestion dp_timing legalize refine keep_placed timing routability pin_density screen seed grid clock qor, "
       "or full names (see 'options')",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"density", "density_regions", "padding", "iters", "overflow", "route", "dr", "dp", "dp_congestion", "dp_timing", "spots",
                                "legalize", "refine", "keep_placed", "timing", "routability", "pin_density", "screen", "seed", "grid", "clock", "qor", "pg_reserve", "pg_mar_factor", "routing_blockages", "stacked_via_tracks"},
                         {"pl", "gr", "db.model", "sta", "flow", "qor"}, {}, st, &why))
           return fail(why);
         if (c.session.region())
           return fail("a region is set, and '" + a[0] + "' works on the whole design: 'region clear' first, or run place, "
                       "legalize and global_route, which stay in the region");
         const FlowOptions f = flow_options(st.cfg, dbu_per_um(c.session));
         if (!c.session.start_flow(f, &why)) return fail(why);
         return ok(std::string(f.run_routing ? "flow" : "flow (no routing)") +
                   " started in the background; the view updates live" + keep_options(c, st));
       }});
  add({"run", "[key=value ...]", "Same as 'flow'", true,
       [this](CommandContext& c, const std::vector<std::string>& a) { return find("flow")->run(c, a); }});

  add({"region", "[set <x0,y0,x1,y1> | clear]",
       "Work in one part of the design: place, global_place, legalize and global_route stay inside the region (microns) "
       "until it is cleared. A region= given to a step counts for that step only; region=all is the whole design. In the "
       "GUI, press R and draw a box. Without arguments: show the region",
       false, [](CommandContext& c, const std::vector<std::string>& a) {
         const double s = dbu_per_um(c.session);
         const auto show = [&] {
           return c.session.region() ? ok("region " + region_text(*c.session.region(), s) + " um")
                                     : ok("no region: steps work on the whole design");
         };
         if (a.size() == 1) return show();
         if (a.size() == 2 && a[1] == "clear") {
           c.session.clear_region();
           return show();
         }
         if (a.size() < 3 || a[1] != "set") return fail("usage: region [set <x0,y0,x1,y1> | clear]");
         std::string t, why;
         for (std::size_t i = 2; i < a.size(); ++i) t += a[i] + " ";
         Rect r;
         if (!parse_region(t, s, r, &why) || !c.session.set_region(r, &why)) return fail(why);
         return show();
       }});
  add({"place", "[key=value ...]",
       std::string("Mixed-size placement: global placement with timing and routability feedback (the global router "
                   "is the congestion oracle), then legalization to the nearest legal locations. padding = free sites kept "
                   "between cells (default 1); density_regions=x0,y0,x1,y1,limit[,...] (microns) keeps parts of the die "
                   "emptier; dp=1 shortens wires after legalization, with dp_congestion=1 also looking at routing congestion and with dp_timing=1 at slack (if a timing engine is on); route=1 also global-routes the result. Options: ") +
           "density density_regions padding iters overflow legalize refine dp dp_congestion dp_timing keep_placed timing routability pin_density screen seed clock "
           "route, or full names (see 'options'). region=x0,y0,x1,y1 (microns; or 'region set'): only the std cells wholly "
           "inside move, from where they are; the rest stays, also macros and cells across the border",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"density", "density_regions", "padding", "iters", "overflow", "legalize", "refine", "dp", "dp_congestion", "dp_timing", "spots",
                                "keep_placed", "timing", "routability", "pin_density", "screen", "seed", "clock"},
                         {"pl", "gr", "db.model", "sta"}, {"route", "region"}, st, &why))
           return fail(why);
         double rv = 0;
         if (st.has("route") && !parse_double(st.own["route"], rv)) return fail("route must be 0 or 1");
         const bool route = rv != 0;
         const double s = dbu_per_um(c.session);
         const PlacerOptions p = st.cfg.of<PlacementOptions>().placer(s);
         std::optional<Rect> region;
         if (!step_region(c.session, st, region, &why)) return fail(why);
         if (region) {
           if (!start_region_place(c, p, st.cfg, *region, route, &why)) return fail(why);
           return ok("placement started in the background" + in_region(region, s) + keep_options(c, st));
         }
         if (!c.session.start_task(
                 route ? "placement + route" : "placement",
                 [p, cfg = st.cfg, route, s](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   set_timing(eng, cfg);
                   eng.router.set_options(cfg.of<GlobalRouterOptions>());
                   ctl.begin_stage("placement", 0.0, route ? 0.85 : 1.0);
                   out.placement = place_design(d, eng, p, &ctl);
                   out.summary = placement_text(*out.placement, p.legalize, s);
                   if (!route || out.placement->cancelled || ctl.cancelled()) return;
                   ctl.begin_stage("global route", 0.85, 1.0);
                   out.route = global_route_design(d, eng, RouteMode::Full, &ctl);
                   out.summary += "\n" + route_text(*out.route, s);
                 },
                 true, &why))
           return fail(why);
         return ok(std::string(route ? "placement + global route" : "placement") + " started in the background" +
                   keep_options(c, st));
       }});

  add({"global_place", "[key=value ...]",
       "Global placement only (no legalization), with timing and routability feedback. Options: density density_regions padding iters "
       "overflow keep_placed timing routability pin_density screen seed clock region (as for place)",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"density", "density_regions", "padding", "iters", "overflow", "keep_placed", "timing",
                                "routability", "pin_density", "screen", "seed", "clock"},
                         {"pl", "gr", "db.model", "sta"}, {"region"}, st, &why))
           return fail(why);
         PlacerOptions p = st.cfg.of<PlacementOptions>().placer(dbu_per_um(c.session));
         const double s = dbu_per_um(c.session);
         std::optional<Rect> region;
         if (!step_region(c.session, st, region, &why)) return fail(why);
         if (region) {
           p.legalize = p.detailed_placement = false;
           if (!start_region_place(c, p, st.cfg, *region, false, &why)) return fail(why);
           return ok("global placement started in the background" + in_region(region, s) + keep_options(c, st));
         }
         if (!c.session.start_task(
                 "global placement",
                 [p, cfg = st.cfg, s](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   set_timing(eng, cfg);
                   eng.router.set_options(cfg.of<GlobalRouterOptions>());
                   ctl.begin_stage("global placement", 0.0, 1.0);
                   out.placement = global_place_design(d, eng, p, &ctl);
                   out.summary = placement_text(*out.placement, false, s);
                 },
                 true, &why))
           return fail(why);
         return ok("global placement started in the background" + keep_options(c, st));
       }});

  add({"legalize", "[macros=0|1] [cells=0|1] [padding=SITES] [wirelength=0|1] [dp_congestion=0|1] [dp_timing=0|1] [region=x0,y0,x1,y1]",
       "Legalize the current placement: macros (then fixed), then std cells to the nearest legal locations, "
       "with padding free sites between them (default 1). Detailed placement then shortens the wires (wirelength=0: not; dp_congestion=0: without looking at routing congestion; dp_timing=0: nor at slack, when a timing engine is on). With "
       "region (microns; or 'region set') only std cells wholly inside it move, and the HPWL shown is that of their nets. Keeps global routes; the next global_route is incremental",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"macros", "cells", "padding", "wirelength", "dp_congestion", "dp_timing"}, {"sta"}, {"region"}, st, &why)) return fail(why);
         LegalizeStepOptions o = legalize_options(st.cfg);
         std::optional<Rect> region;
         if (!step_region(c.session, st, region, &why)) return fail(why);
         if (region) o.fence = *region;
         const double s = dbu_per_um(c.session);
         if (!c.session.start_task(
                 "legalization",
                 [o, s, cfg = st.cfg](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   set_timing(eng, cfg);
                   ctl.begin_stage("legalization", 0.0, 1.0);
                   out.legalize = legalize_design(d, eng, o);
                   out.summary = legalize_text(*out.legalize, s);
                 },
                 true, &why))
           return fail(why);
         return ok("legalization started in the background" + keep_options(c, st) + in_region(region, s));
       }});

  add({"incremental_place", "[cells=NAME[,NAME...]|selected] [wirelength=0|1] [region=x0,y0,x1,y1]",
       "Legal places for the listed cells (cells=selected: the selected ones) and for every std cell that is not legal now (moved, resized, new, or under a macro), near where they are. "
       "Only cells near them move, too (wirelength=0: only as far as needed); with region (microns; or 'region set') nothing outside it. Keeps global "
       "routes; the next global_route is incremental",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"wirelength", "padding"}, {}, {"region", "cells"}, st, &why)) return fail(why);
         const double s = dbu_per_um(c.session);
         IncrementalPlaceOptions o = incremental_place_options(st.cfg, s);
         std::optional<Rect> region;
         if (!step_region(c.session, st, region, &why)) return fail(why);
         if (region) o.fence = *region;
         std::vector<Id> cells;
         if (st.has("cells") && !parse_objects(c, st.own["cells"], false, cells, &why)) return fail(why);
         if (!c.session.start_task(
                 "incremental placement",
                 [o, s, cells](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   ctl.begin_stage("incremental placement", 0.0, 1.0);
                   const IncrementalPlaceResult r = incremental_place_design(d, eng, cells, o, &ctl).place;
                   out.summary = std::format("incremental placement: {} changed cells in {} places, {} cells moved, HPWL of the nets there {} -> {}", r.changed,
                                             r.windows, r.moved, um_text(r.hpwl_before, s), um_text(r.hpwl_after, s));
                   if (r.failed > 0) out.summary += std::format(", {} WITHOUT a legal place", r.failed);
                   if (r.outside > 0) out.summary += std::format(", {} outside the region left as they are", r.outside);
                   out.summary += std::format(", {:.4f} s", r.seconds);
                 },
                 true, &why))
           return fail(why);
         return ok("incremental placement started in the background" + in_region(region, s));
       }});

  add({"fix_dense_spots", "[region=x0,y0,x1,y1]",
       "Take cells out of places that more nets must leave than there are tracks, such as pockets between macros. place and flow do this after "
       "legalization (spots=0: not). With region (microns; or 'region set') only places wholly inside it, and nothing outside it moves",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"padding"}, {}, {"region"}, st, &why)) return fail(why);
         const double s = dbu_per_um(c.session);
         DenseSpotFixOptions o = dense_spot_options(st.cfg, s);
         std::optional<Rect> region;
         if (!step_region(c.session, st, region, &why)) return fail(why);
         if (region) o.fence = *region;
         if (!c.session.start_task(
                 "dense spots",
                 [o, s](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   ctl.begin_stage("dense spots", 0.0, 1.0);
                   const DenseSpotStepResult r = fix_dense_spots_design(d, eng, o, &ctl);
                   out.summary = std::format("dense spots: {} cells moved out of {} places in {} rounds, overflow of at least {:.0f} -> {:.0f}, HPWL {} -> {} ({:+.3f}%), {:.3f} s",
                                             r.fix.moved, r.fix.spots, r.fix.rounds, r.fix.overflow_before, r.fix.overflow_after, um_text(r.hpwl_before, s),
                                             um_text(r.hpwl_after, s), 100.0 * (r.hpwl_after / std::max(1.0, r.hpwl_before) - 1.0), r.seconds);
                 },
                 true, &why))
           return fail(why);
         return ok("fixing dense spots in the background" + in_region(region, s));
       }});

  add({"global_route", "[steiner|pattern|ripup_reroute|layer_assign] [mode=auto|full|incremental] [region=x0,y0,x1,y1] [grid=N gcell_rows=R gcell_tracks=N:LAYER local_net_tracks=0|1 rrr_iters=N pg_reserve=P[,P...] pg_mar_factor=K routing_blockages=0|1 stacked_via_tracks=0|1 direct_pin_connection_length=1x|1.5um|300dbu|0 bottom_routing_layer=M2 top_routing_layer=M9]",
       "Global routing on the current placement (any placed design, e.g. one loaded from DEF). auto: incremental "
       "when routes exist (only nets whose pins changed GCell), else full. region (microns; or 'region set'): reroute only there. "
       "One step alone: steiner makes Steiner trees for the next pattern step (a plain global_route always uses spanning "
       "trees), pattern makes new L and Z routes, ripup_reroute resolves overflow from the current routes (repeat it for "
       "more), layer_assign puts them on layers, which the GUI needs to draw them. "
       "New router options force a full route and stay set. pg_reserve, pg_mar_factor: see 'options pg_'. "
       "stacked_via_tracks=0: vias take no tracks on the layers they pass through. "
       "direct_pin_connection_length: pins closer than this are joined right on the layer of the lower one if that is below the bottom routing layer "
       "(x: GCell sides; 0: never). bottom_routing_layer, top_routing_layer: the lowest and highest layer for wires, such as M2 (auto: the second and the highest one)",
       false, [](CommandContext& c, const std::vector<std::string>& args) {
         StepArgs st;
         std::string why;
         std::vector<std::string> a = args;
         std::optional<RouteStage> stage;
         if (a.size() > 1 && a[1].find('=') == std::string::npos) {
           for (RouteStage x : {RouteStage::Steiner, RouteStage::Pattern, RouteStage::RipupReroute, RouteStage::LayerAssign})
             if (a[1] == route_stage_name(x)) stage = x;
           if (!stage) return fail("no step '" + a[1] + "' (steiner, pattern, ripup_reroute, layer_assign)");
           a.erase(a.begin() + 1);
         }
         if (!parse_step(c, a, {"grid", "gcell_rows", "gcell_tracks", "local_net_tracks", "rrr_iters", "layer_assignment", "pg_reserve", "pg_mar_factor", "routing_blockages", "stacked_via_tracks", "direct_pin_connection_length", "bottom_routing_layer", "top_routing_layer"}, {"gr", "db.model"},
                         {"mode", "region"}, st, &why))
           return fail(why);
         RouteMode mode = RouteMode::Auto;
         if (auto it = st.own.find("mode"); it != st.own.end()) {
           if (it->second == "full") mode = RouteMode::Full;
           else if (it->second == "incremental" || it->second == "incr") mode = RouteMode::Incremental;
           else if (it->second != "auto") return fail("mode must be auto, full or incremental");
         }
         std::optional<Rect> region;
         const double s = dbu_per_um(c.session);
         if (!step_region(c.session, st, region, &why)) return fail(why);
         if (stage && (st.has("region") || st.has("mode"))) return fail("mode and region do not go with a single step");
         if (region && !st.has("region") && (stage || mode != RouteMode::Auto))
           return fail("a region is set, and this routes the whole design: 'region clear' first");
         if (stage) {
           const std::string name = std::string("global_route ") + route_stage_name(*stage);
           if (!c.session.start_task(
                   name,
                   [gr = st.cfg.of<GlobalRouterOptions>(), stage = *stage, name, s](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                     eng.router.set_options(gr);
                     ctl.begin_stage(name, 0.0, 1.0);
                     out.route = global_route_stage_design(d, eng, stage, &ctl);
                     out.summary = route_text(*out.route, s);
                   },
                   false, &why))
             return fail(why);
           return ok(name + " started in the background" + keep_options(c, st));
         }
         if (!c.session.start_task(
                 "global route",
                 [gr = st.cfg.of<GlobalRouterOptions>(), given = st.router, mode, region, s](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   RouteMode m = mode;
                   if (given || !(gr == eng.router.options())) {
                     eng.router.set_options(gr);
                     if (m == RouteMode::Auto) m = RouteMode::Full;
                   }
                   ctl.begin_stage("global route", 0.0, 1.0);
                   out.route = region ? reroute_region_design(d, eng, *region, &ctl)
                                      : global_route_design(d, eng, m, &ctl);
                   out.summary = route_text(*out.route, s);
                 },
                 false, &why))
           return fail(why);
         return ok("global route started in the background" + in_region(region, s) + keep_options(c, st));
       }});

  add({"timing", "[engine=none|wire|graph] [hold=1] [paths=N] [clock=PS]",
       "Static timing on the current placement, or on the global routes if they are up to date; prints the worst slack, "
       "TNS and the worst paths. engine=graph reads Liberty (sta.user.liberty) and SDC (sta.user.sdc) files; wire is a "
       "placeholder (delay = wire length, clock = its period); none turns timing off for all steps",
       false, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"engine", "hold", "paths", "clock", "wire_delay"}, {"sta"}, {}, st, &why)) return fail(why);
         if (!c.session.start_task(
                 "timing",
                 [cfg = st.cfg](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   set_timing(eng, cfg);
                   ctl.begin_stage("timing", 0.0, 1.0);
                   out.timing = time_design(d, eng);
                   out.summary = timing_text(*out.timing) + path_text(*out.timing);
                 },
                 false, &why))
           return fail(why);
         return ok("timing started in the background" + keep_options(c, st));
       }});

  add({"layer_adherence", "[nets=N] [net=NAME[,NAME...]|selected] [climb=UM]",
       "How well the global routes keep nets with a range of layers on them: per group of layers, and for the N nets (20) that lose the most delay "
       "(without a timing engine: the most wire). kept = share of the wire on the layers; from driver = share that the signal reaches before the "
       "first loss. net= shows every sink of the listed nets (selected: of the selected ones, at most 50). Wire closer than climb (two GCells) to a pin is not a loss",
       false, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {}, {"sta"}, {"nets", "net", "climb"}, st, &why)) return fail(why);
         LayerAdherenceStepOptions o;
         try {
           if (st.has("nets")) o.count = static_cast<std::size_t>(std::max(0, std::stoi(st.own["nets"])));
           if (st.has("climb")) o.climb = std::stod(st.own["climb"]);
         } catch (const std::exception&) {
           return fail("nets= and climb= take a number");
         }
         std::vector<Id> nets;
         if (st.has("net") && !parse_objects(c, st.own["net"], true, nets, &why)) return fail(why);
         constexpr std::size_t kMaxNets = 50;
         const std::size_t more = nets.size() > kMaxNets ? nets.size() - kMaxNets : 0;
         nets.resize(nets.size() - more);
         o.nets = nets;
         if (!c.session.start_task(
                 "layer adherence",
                 [cfg = st.cfg, o, more](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   set_timing(eng, cfg);
                   ctl.begin_stage("layer adherence", 0.0, 1.0);
                   out.summary = layer_adherence_design(d, eng, o, &ctl).text;
                   if (more) out.summary += std::format("\n... and {} more nets", more);
                 },
                 false, &why))
           return fail(why);
         return ok("layer adherence started in the background" + keep_options(c, st));
       }});

  add({"optimize", "[steps=NAME[,NAME...]] [place=never|step|batch] [route=never|step|batch] [hold=1]",
       "Timing optimization of the placed design. The steps run in the order given, any number of times: size_up, size_down, buffer, "
       "remove_buffers, assign_layers (fast routing layers for a net), release_layers, fix_hold (delays where signals come too early; needs hold checks: "
       "hold=1), release_hold, and place (legal places for changed cells), route "
       "(changed nets) and timing. place= and route= do that after every step or batch of changes, too. Needs sta.user.engine = graph; "
       "options in the area opt",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         StepArgs st;
         std::string why;
         if (!parse_step(c, a, {"steps", "hold"}, {"opt", "sta"}, {"place", "route"}, st, &why)) return fail(why);
         for (const char* k : {"place", "route"})
           if (st.has(k)) st.cfg.set(std::string("opt.user.") + k, st.own[k], a[0]);
         const double s = dbu_per_um(c.session);
         if (!c.session.start_task(
                 "optimization",
                 [cfg = st.cfg, o = incremental_place_options(st.cfg, s)](Design& d, FlowEngines& eng, RunControl& ctl, TaskOutput& out) {
                   set_timing(eng, cfg);
                   ctl.begin_stage("optimization", 0.0, 1.0);
                   out.summary = optimization_text(optimize_design(d, eng, cfg.of<OptOptions>(), o, &ctl));
                 },
                 true, &why))
           return fail(why);
         return ok("optimization started in the background" + keep_options(c, st));
       }});

  add({"set", "<name> [<value>] | <name>=<value> ...",
       "Set options, e.g. set pl.user.density 0.7. The change counts for every step that starts after it (a step that "
       "runs keeps its own). Without a value: show the option. A key=value given to a step itself is for that step only",
       false, [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: set <name> <value> ('options' lists the names)");
         std::vector<std::string> args(a.begin() + 1, a.end());
         if (args[0].find('=') == std::string::npos) {
           if (args.size() == 1) {
             if (!Config::find(args[0])) return fail(Config::unknown_message(args[0]));
             return ok(options_text(c.session.config(), args[0]));
           }
           std::string v = args[1];
           for (std::size_t i = 2; i < args.size(); ++i) v += " " + args[i];
           args = {args[0] + "=" + v};
         }
         Config cfg = c.session.config();
         std::string t;
         bool log = false;
         for (const auto& kv : args) {
           const auto eq = kv.find('=');
           if (eq == std::string::npos) return fail("expected name=value, got '" + kv + "'");
           const std::string n = kv.substr(0, eq);
           const OptionInfo* o = Config::find(n);
           if (!o) return fail(Config::unknown_message(n));
           if (o->startup_only)
             return fail(n + " is read at startup only: put it in the option file, or start hermes with --set " + kv);
           cfg.set(n, kv.substr(eq + 1), "set");
           log |= o->area == "log";
           t += (t.empty() ? "" : "\n") + n + " = " + cfg.get(n);
           if (o->level == OptionLevel::Private) t += "  (private option: it can change or go away without notice)";
         }
         if (log) log::apply_levels(cfg);
         c.session.set_config(std::move(cfg));
         return ok(t + applied(c.session));
       },
       true});  // As a design edit for the assistant: it changes later results.
  add({"reset", "<name> ... | all", "Put options back to their defaults", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: reset <name> ... | all");
         Config cfg = c.session.config();
         const bool all = a.size() == 2 && a[1] == "all";
         const std::vector<std::string> names = all ? cfg.changed() : std::vector<std::string>(a.begin() + 1, a.end());
         std::string t;
         for (const auto& n : names) {
           const OptionInfo* o = Config::find(n);
           if (!o) return fail(Config::unknown_message(n));
           // Log levels have no single state to go back to.
           if (o->startup_only || o->area == "log") {
             if (all) continue;
             return fail(o->startup_only ? n + " is read at startup only" : n + ": set the value you want instead");
           }
           cfg.reset(n);
           t += (t.empty() ? "" : "\n") + n + " = " + cfg.get(n);
         }
         if (t.empty()) return ok("nothing to reset");
         c.session.set_config(std::move(cfg));
         return ok(t + applied(c.session));
       },
       true});
  add({"options", "[all|changed|<part of a name>]",
       "List options with their values and what they do: those for users, all (with debug and private ones), those "
       "that were changed, or by name",
       false, [](CommandContext& c, const std::vector<std::string>& a) {
         const std::string what = a.size() > 1 ? a[1] : "";
         const std::string t = options_text(c.session.config(), what);
         if (t.empty()) return what == "changed" ? ok("every option has its default") : fail("no option has '" + what + "' in its name");
         return ok(t);
       }});
  add({"read_options", "<file>", "Read an option file; it counts for the steps that start after this", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() != 2) return fail("usage: read_options <file>");
         const Config& old = c.session.config();
         Config cfg = old;
         cfg.read_file(a[1]);
         std::string late;
         for (const auto& n : cfg.changed()) {
           if (!Config::find(n)->startup_only || cfg.get(n) == old.get(n)) continue;
           late += (late.empty() ? "" : ", ") + n;
           if (old.origin(n).empty()) cfg.reset(n);
           else cfg.set(n, old.get(n), old.origin(n));
         }
         log::apply_levels(cfg);
         std::string t = "read " + a[1];
         if (!late.empty()) t += "\nread at startup only, not changed now: " + late;
         for (const auto& w : cfg.warnings()) t += "\n" + w;
         c.session.set_config(std::move(cfg));
         return ok(t + applied(c.session));
       },
       true});
  add({"write_options", "<file>", "Write the options as they are now to a file for --config (a new file only)", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() != 2) return fail("usage: write_options <file>");
         if (std::filesystem::exists(a[1])) return fail(a[1] + " exists; not overwritten");
         std::ofstream f(a[1]);
         f << c.session.config().to_file();
         f.close();
         return f ? ok("wrote " + a[1]) : fail("cannot write " + a[1]);
       },
       true});
  add({"cancel", "", "Cancel the running job at its next safe point", false,
       [](CommandContext& c, const std::vector<std::string>&) {
         if (!c.session.busy()) return ok("no job running");
         c.session.cancel();
         return ok("cancel requested");
       },
       false, true});
  add({"wait", "", "Wait for the running job to finish (scripts wait on their own before each step)", false,
       [](CommandContext& c, const std::vector<std::string>&) {
         CommandResult r = ok();
         Session* s = &c.session;
         r.wait_until = [s] { return !s->busy(); };
         return r;
       },
       false, true});
  add({"settle", "", "Wait until the view shows the latest design with full detail (scripts)", false,
       [](CommandContext& c, const std::vector<std::string>&) {
         CommandResult r = ok();
         ViewApi* v = &c.view;
         r.wait_until = [v] { return v->view_settled(); };
         return r;
       }});
  add({"qor", "", "Compute the QoR report (density, congestion from the global routes if any, wirelength) in the "
       "background; 'report' prints it", false,
       [](CommandContext& c, const std::vector<std::string>&) {
         std::string why;
         if (!c.session.start_qor(&why)) return fail(why);
         return ok("computing QoR ...");
       }});
  add({"report", "[file.txt|file.json]", "Print the last QoR report; with a file, also write it there", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         auto q = c.session.qor();
         if (!q) return fail("no QoR report yet (run 'qor' or 'flow')");
         const std::string text = format_qor(*q);
         if (a.size() > 1) {
           const bool json = std::filesystem::path(a[1]).extension() == ".json";
           std::ofstream f(a[1]);
           if (!f) return fail("cannot write " + a[1]);
           f << (json ? qor_to_json(*q) : text);
           return ok(text + "\nwrote " + a[1]);
         }
         return ok(text);
       },
       true});
  add({"results", "", "One line per step: the last placement, legalization, global route, timing and QoR results",
       false, [](CommandContext& c, const std::vector<std::string>&) {
         const Session& s = c.session;
         std::string t;
         if (auto p = s.last_placement()) t += placement_text(*p, p->legalize_ms > 0, dbu_per_um(s)) + "\n";
         if (auto p = s.last_region_place()) t += region_place_text(*p, dbu_per_um(s)) + "\n";
         if (auto l = s.last_legalize()) t += legalize_text(*l, dbu_per_um(s)) + "\n";
         if (auto r = s.last_route()) t += route_text(*r, dbu_per_um(s)) + "\n";
         if (auto tm = s.last_timing()) t += timing_text(*tm) + "\n";
         if (auto q = s.qor())
           t += std::format("qor: HPWL {}, density overflow {:.4f}, congestion overflow {:.4g} ({})\n",
                            um_text(q->wirelength.hpwl, dbu_per_um(s)), q->density.overflow, q->congestion.total_overflow,
                            q->congestion.routed ? "global routes" : "estimate");
         if (t.empty()) return ok("no results yet");
         t.pop_back();
         return ok(t);
       }});
  add({"save", "<file.hdb|.def|.pl|.aux> [key=value ...]",
       "Save the design (.hdb: native, fast) or write it as DEF / Bookshelf, in the background", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: save <file.hdb|.def|.pl|.aux> [key=value ...]");
         io::Options o;
         std::string why;
         if (!parse_io(a, o, &why)) return fail(why);
         if (!c.session.save(a[1], &why, o)) return fail(why);
         return ok("saving " + a[1] + " ...");
       },
       true});
  add({"save_routes", "<file>", "Write the global routes in the format of the ISPD 2007/2008 routing contests", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() != 2) return fail("usage: save_routes <file>");
         std::string why;
         if (!c.session.start_task(
                 "save routes",
                 [path = a[1]](Design& d, FlowEngines& eng, RunControl&, TaskOutput& out) {
                   io::write_ispd_routes(d, eng.router, path);
                   out.summary = "wrote routes " + path;
                 },
                 false, &why))
           return fail(why);
         return ok("saving routes ...");
       },
       true});
  add({"write", "<file> [key=value ...]", "Same as 'save'", false,
       [this](CommandContext& c, const std::vector<std::string>& a) { return find("save")->run(c, a); }, true});
  add({"source", "<file>", "Run the commands in a file (one per line, # comments)", false,
       [](CommandContext&, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: source <file>");
         CommandResult r = ok();
         r.insert_lines = read_command_file(a[1]);
         return r;
       }});
  add({"select", "[add|remove] cell|net <name> ... [region=x0,y0,x1,y1]",
       "Select cells or nets by name and zoom to them. Names may have the wildcards * and ?, such as clk*. With region (microns): "
       "only cells wholly inside, or nets with all pins inside; without names: all of them (select region=... takes cells). add and "
       "remove change the selection instead of replacing it. Steps take it as cells=selected or net=selected. In the GUI: Shift-click adds or "
       "removes an object, Option/Alt-drag selects what is shown in a box, with Shift it adds that",
       false, [](CommandContext& c, const std::vector<std::string>& a) {
         const auto usage = [] { return fail("usage: select [add|remove] cell|net <name> ... [region=x0,y0,x1,y1]"); };
         SelectionRequest r;
         std::string why;
         std::size_t i = 1;
         if (i < a.size() && (a[i] == "add" || a[i] == "remove"))
           r.op = a[i++] == "add" ? SelectionRequest::Op::Add : SelectionRequest::Op::Remove;
         const bool kind = i < a.size() && (a[i] == "cell" || a[i] == "net");
         if (kind) r.nets = a[i++] == "net";
         for (; i < a.size(); ++i) {
           if (!a[i].starts_with("region=")) {
             r.names.push_back(a[i]);
             continue;
           }
           Rect box;
           if (r.region) return usage();
           if (!parse_region(a[i].substr(7), dbu_per_um(c.session), box, &why)) return fail(why);
           r.region = box;
         }
         if ((r.names.empty() && !r.region) || (!kind && !r.names.empty())) return usage();
         if (r.names.size() == 1 && !r.region && r.op == SelectionRequest::Op::Replace && !has_wildcard(r.names[0]))
           return (r.nets ? c.view.select_net(r.names[0], true, &why) : c.view.select_cell(r.names[0], true, &why)) ? ok() : fail(why);
         if (!c.session.snapshot()) return fail("no design loaded");
         r.zoom = r.op != SelectionRequest::Op::Remove;
         return selection_result(c.view, c.view.change_selection(std::move(r)));
       }});
  add({"selection", "", "Show what is selected", false, [](CommandContext& c, const std::vector<std::string>&) {
         const std::string t = c.view.selection_text();
         return ok(t.empty() ? "nothing selected" : t);
       }});
  add({"find", "<name>", "Select a cell, else a net, by name and zoom to it", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: find <name>");
         std::string why;
         if (c.view.select_cell(a[1], true, &why)) return ok();
         if (c.view.select_net(a[1], true, &why)) return ok();
         return fail("no cell or net named '" + a[1] + "'");
       }});
  add({"clear", "", "Clear the selection", false, [](CommandContext& c, const std::vector<std::string>&) {
         c.view.clear_selection();
         return ok();
       }});
  add({"zoom", "fit | in|out [factor] | back | <x0> <y0> <x1> <y1> (um)",
       "Zoom to the whole die, in/out about the center, back to the previous view, or a window in microns", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() == 2 && a[1] == "fit") {
           c.view.zoom_fit();
           return ok();
         }
         if (a.size() >= 2 && a.size() <= 3 && (a[1] == "in" || a[1] == "out")) {
           double f = 2.0;
           if (a.size() == 3 && (!parse_double(a[2], f) || f <= 0)) return fail("bad factor");
           c.view.zoom_by(a[1] == "in" ? f : 1.0 / f);
           return ok();
         }
         if (a.size() == 2 && a[1] == "back") {
           if (!c.view.zoom_back()) return fail("no previous view");
           return ok();
         }
         if (a.size() != 5) return fail("usage: zoom fit | zoom in|out [factor] | zoom back | zoom <x0> <y0> <x1> <y1>");
         double v[4];
         for (int i = 0; i < 4; ++i)
           if (!parse_double(a[static_cast<std::size_t>(i) + 1], v[i])) return fail("bad number");
         const double s = dbu_per_um(c.session);
         c.view.zoom_to({static_cast<Dbu>(std::llround(v[0] * s)), static_cast<Dbu>(std::llround(v[1] * s)),
                         static_cast<Dbu>(std::llround(v[2] * s)), static_cast<Dbu>(std::llround(v[3] * s))});
         return ok();
       }});
  add({"layer", "<name> on|off|select|noselect", "Show, hide, or make a layer (not) selectable; 'metals' = all routing layers", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 3) return fail("usage: layer <name> on|off|select|noselect");
         int vis = -1, sel = -1;
         for (std::size_t i = 2; i < a.size(); ++i) {
           if (a[i] == "on") vis = 1;
           else if (a[i] == "off") vis = 0;
           else if (a[i] == "select") sel = 1;
           else if (a[i] == "noselect") sel = 0;
           else return fail("expected on|off|select|noselect, got '" + a[i] + "'");
         }
         std::string why;
         if (!c.view.set_layer(a[1], vis, sel, &why)) return fail(why);
         return ok();
       }});
  add({"layers", "", "List display layers", false,
       [](CommandContext& c, const std::vector<std::string>&) { return ok(c.view.layer_list()); }});
  add({"layer_info", "[layer]", "Width, spacing, pitch, RC and tracks of the routing layers (default rule)", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         const auto t = c.session.tech();
         if (!t) return fail("no design loaded");
         std::string s = layer_report(*t, dbu_per_um(c.session), a.size() > 1 ? a[1] : std::string());
         return s.empty() ? fail("no routing layer named '" + a[1] + "' (see 'layer_info')") : ok(std::move(s));
       }});
  add({"via_types", "[<cut layer>|<type>]", "Via types of the design: cuts, enclosures, resistance and source. With a cut layer: its types; with a type: all its shapes", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         const auto t = c.session.tech();
         if (!t) return fail("no design loaded");
         std::string s = via_type_report(*t, dbu_per_um(c.session), a.size() > 1 ? a[1] : std::string());
         return s.empty() ? fail("no cut layer or via type named '" + a[1] + "' (see 'via_types')") : ok(std::move(s));
       }});
  add({"generate_vias", "[<cut layer>] [class=<cut class>] [max_cuts=N]",
       "Make via types from the design rules: cut sizes, spacing, enclosures and metal widths. Shows per cut layer the types made and what each rule "
       "rejected; with a cut layer or class: only those, and every shape tried. A shape that the design has already is not made again. "
       "Runs by itself when a design is loaded (via.user.generate_at_load)",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         std::vector<std::string> rest = a;
         ViaGenerateRequest q;
         if (rest.size() > 1 && rest[1].find('=') == std::string::npos) {
           q.cut_layer = rest[1];
           rest.erase(rest.begin() + 1);
         }
         StepArgs st;
         std::string why;
         if (!parse_step(c, rest, {"max_cuts"}, {"via"}, {"class"}, st, &why)) return fail(why);
         q.max_cuts = st.cfg.of<ViaOptions>().max_cuts;
         if (st.has("class")) q.cut_class = st.own["class"];
         if (!c.session.start_generate_vias(std::move(q), &why)) return fail(why);
         return ok();
       }});
  add({"heatmap", "<name>|off", "Show a heatmap overlay (see 'heatmaps')", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: heatmap <name>|off");
         std::string why;
         if (!c.view.set_heatmap(a[1], &why)) return fail(why);
         return ok();
       }});
  add({"heatmaps", "", "List available heatmaps", false,
       [](CommandContext& c, const std::vector<std::string>&) { return ok(c.view.heatmap_list()); }});
  add({"move", "<cell> <x_um> <y_um>", "Move a cell (lower-left corner, microns); undo with 'undo'", true,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() != 4) return fail("usage: move <cell> <x_um> <y_um>");
         auto snap = c.session.snapshot();
         if (!snap) return fail("no design loaded");
         const Id id = snap->find_cell(a[1]);
         if (id == kInvalidId) return fail("no cell named '" + a[1] + "'");
         double x, y;
         if (!parse_double(a[2], x) || !parse_double(a[3], y)) return fail("bad number");
         const double s = dbu_per_um(c.session);
         std::string why;
         if (!c.session.move_cell(id, {static_cast<Dbu>(std::llround(x * s)), static_cast<Dbu>(std::llround(y * s))},
                                  &why))
           return fail(why);
         return ok();
       }});
  add({"delete", delete_args(),
       "Delete objects. routes: the wires and vias of nets; cells, power and ground stay, the tracks are free again, timing "
       "estimates these wires, and the next global_route makes new ones. insts: cells; their nets stay, without these pins. nets: "
       "nets with their wires; the cells stay. By name, the selected ones, all of them, or by region (microns): the whole route of every net with a "
       "wire that touches it, the cells wholly inside, the nets with all pins inside. Fixed cells and fixed wires ('wire_status') stay; fixed=yes deletes them too. Bring them back with 'undo'",
       true, [](CommandContext& c, std::vector<std::string> a) {
         const std::string usage = "usage: delete " + delete_args();
         const DeleteType* type = nullptr;
         if (a.size() > 1)
           for (const DeleteType& t : delete_types())
             if (a[1] == t.name || a[1] == t.one) type = &t;
         if (!type) return fail(a.size() > 1 ? "cannot delete '" + a[1] + "'; " + usage : usage);
         DeleteTarget t;
         for (std::size_t i = 2; i < a.size();) {
           if (!a[i].starts_with("fixed=")) {
             ++i;
             continue;
           }
           OptionValue v;
           v.text = a[i].substr(6);
           try {
             t.fixed = v.as_bool();
           } catch (const ConfigError&) {
             return fail("fixed= takes yes or no; " + usage);
           }
           a.erase(a.begin() + static_cast<std::ptrdiff_t>(i));
         }
         if (a.size() < 3) return fail("say which " + std::string(type->name) + " to delete; " + usage);
         std::string why;
         if (a[2] == "all" || a[2].starts_with("region=")) {
           if (a.size() > 3) return fail("'" + a[2] + "' goes alone; " + usage);
           if (a[2] == "all") {
             t.all = true;
           } else {
             Rect r;
             if (!parse_region(a[2].substr(7), dbu_per_um(c.session), r, &why)) return fail(why);
             t.area = r;
           }
         } else {
           for (std::size_t i = 2; i < a.size(); ++i)
             if (!parse_objects(c, a[i], !type->cells, t.ids, &why)) return fail(why + "; nothing deleted");
         }
         if (!c.session.start_delete(type->kind, std::move(t), &why)) return fail(why);
         return ok("deleting " + std::string(type->name) + " ...");
       }});
  add({"wire_status", wire_status_args(),
       "Set the status of wires: all wires and vias of nets, by name, the selected ones or all; the one wire that was clicked; or by region "
       "(microns: the wires that touch it and the vias inside). Without a status, show how many have which. " + [] {
         std::string t;
         for (const WireStatusInfo& s : wire_statuses()) t += std::format("{}{}: {}", t.empty() ? "" : ". ", s.name, s.help);
         return t;
       }() + ". Routing goes around fixed wires, placement and global_route leave them, 'delete' too unless fixed=yes. They do not follow "
       "cells that move: global_route joins the pins to them with new wires",
       true, [](CommandContext& c, const std::vector<std::string>& a) {
         const std::string usage = "usage: wire_status " + wire_status_args();
         WireStatusRequest q;
         std::string why;
         std::size_t i = 1;
         if (a.size() > 1) q.set = parse_wire_status(a[1]);
         if (q.set) ++i;
         if (i == a.size()) {
           if (q.set) return fail("say which wires; " + usage);
           q.all = true;
         } else if (a[i] == "all" || a[i] == "clicked" || a[i].starts_with("region=")) {
           if (a.size() > i + 1) return fail("'" + a[i] + "' goes alone; " + usage);
           Rect r;
           if (a[i] == "clicked") {
             const auto w = c.view.clicked();
             if (!w) return fail("no wire was clicked");
             q.wires = {{w->first, false, {w->second}, {}}};
           } else
           if (a[i] == "all") q.all = true;
           else if (!parse_region(a[i].substr(7), dbu_per_um(c.session), r, &why)) return fail(why);
           else q.area = r;
         } else {
           for (; i < a.size(); ++i)
             if (!parse_objects(c, a[i], true, q.nets, &why)) return fail(why + "; " + usage);
         }
         if (!c.session.start_wire_status(std::move(q), &why)) return fail(why);
         return ok();
       }});
  add({"undo", "", "Undo the last edit (move, delete). Steps that place cells or optimize end the history", true,
       [](CommandContext& c, const std::vector<std::string>&) {
         std::string why;
         if (!c.session.undo(&why)) return fail(why);
         return ok();
       }});
  add({"info", "", "Design, job and view statistics", false,
       [](CommandContext& c, const std::vector<std::string>&) { return ok(c.view.stats()); }});
  add({"threads", "[n]", "Show or set the threads background jobs use", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() > 1) {
           double n = 0;
           if (!parse_double(a[1], n) || n < 0) return fail("bad thread count");
           c.session.set_job_threads(static_cast<int>(n));
         }
         return ok(std::format("jobs use {} of {} hardware threads", c.session.job_threads(), par::hardware_threads()));
       }});
  add({"screenshot", "<file.png>", "Save the current view as PNG", false,
       [](CommandContext& c, const std::vector<std::string>& a) {
         if (a.size() < 2) return fail("usage: screenshot <file.png>");
         std::string why;
         if (!c.view.screenshot(a[1], &why)) return fail(why);
         CommandResult r = ok();
         ViewApi* v = &c.view;
         r.wait_until = [v] { return !v->screenshot_pending(); };
         return r;
       },
       true});
  add({"echo", "<text>", "Print text (scripts)", false, [](CommandContext&, const std::vector<std::string>& a) {
         std::string t;
         for (std::size_t i = 1; i < a.size(); ++i) t += (i > 1 ? " " : "") + a[i];
         return ok(t);
       }});
  add({"quit", "", "Close the GUI (cancels a running job)", false,
       [](CommandContext& c, const std::vector<std::string>&) {
         c.view.request_quit();
         return ok();
       }});
}

void CommandRegistry::add(Command c) {
  if (c.name == "help" || c.name == "select" || c.name == "selection" || c.name == "find" || c.name == "clear" || c.name == "zoom" ||
      c.name == "layer" || c.name == "layers" || c.name == "layer_info" || c.name == "heatmap" || c.name == "heatmaps" || c.name == "info" ||
      c.name == "threads" || c.name == "options" || c.name == "set" || c.name == "reset" ||
      c.name == "read_options" || c.name == "ai" || c.name == "frames" ||
      c.name == "sleep" || c.name == "bench_frames" || c.name == "zoomfrac" || c.name == "chat" || c.name == "panel")
    c.immediate = true;
  std::string n = c.name;
  cmds_[std::move(n)] = std::move(c);
}

const Command* CommandRegistry::find(std::string_view name) const {
  auto it = cmds_.find(name);
  return it == cmds_.end() ? nullptr : &it->second;
}

std::vector<const Command*> CommandRegistry::list() const {
  std::vector<const Command*> v;
  for (const auto& [k, c] : cmds_) v.push_back(&c);
  return v;
}

CommandResult CommandRegistry::run(CommandContext& ctx, std::string_view line) const {
  const auto words = split_command_line(line);
  if (words.empty() || words[0].starts_with("#")) return ok();
  const Command* c = find(words[0]);
  if (!c) return fail("unknown command '" + words[0] + "' (try 'help')");
  if (c->edits_design && ctx.session.busy())
    return fail("'" + c->name + "' changes the design; not available while " + ctx.session.job_kind() +
                " runs (cancel it or wait)");
  try {
    return c->run(ctx, words);
  } catch (const std::exception& e) {
    return fail(e.what());
  }
}

std::vector<std::string> CommandRegistry::complete(std::string_view prefix) const {
  std::vector<std::string> v;
  for (const auto& [k, c] : cmds_)
    if (k.starts_with(prefix)) v.push_back(k);
  return v;
}

std::string CommandRegistry::help() const {
  std::string s;
  for (const auto& [k, c] : cmds_) {
    std::string head = c.name + (c.args.empty() ? "" : " " + c.args);
    if (head.size() < 34) head.resize(34, ' ');
    s += head + " " + c.help + (c.edits_design ? " *" : "") + "\n";
  }
  s += "(* = changes the design: not available while a job runs)";
  return s;
}

// --- Scripts -------------------------------------------------------------------

void ScriptRunner::add(const std::vector<std::string>& lines) {
  for (const auto& l : lines) lines_.push_back(l);
}

void ScriptRunner::clear() {
  lines_.clear();
  wait_ = nullptr;
  finish_ = nullptr;
}

bool ScriptRunner::check_job(CommandContext& ctx) {
  if (!watch_job_) return true;
  if (ctx.session.busy()) return false;
  ctx.session.poll();
  watch_job_ = false;
  const JobEnd* e = ctx.session.last_end();
  if (e && e->serial > job_serial_ && e->state == JobState::Failed) {
    failed_ = true;
    error_ = e->kind + " failed: " + e->error;
    lines_.clear();
  }
  return true;
}

void ScriptRunner::step(CommandContext& ctx, const CommandRegistry& reg, const Echo& echo) {
  while (true) {
    if (wait_) {
      if (!wait_()) return;
      wait_ = nullptr;
      if (const auto finish = std::exchange(finish_, nullptr)) {
        const CommandResult r = finish();
        if (echo) echo(finish_line_, r);
        if (!r.ok) {
          failed_ = true;
          error_ = r.text;
          lines_.clear();
          return;
        }
      }
    }
    if (lines_.empty()) {
      check_job(ctx);  // Report a failure of the last job.
      return;
    }
    const auto words = split_command_line(lines_.front());
    if (words.empty() || words[0].starts_with("#")) {
      lines_.pop_front();
      continue;
    }
    const Command* c = reg.find(words[0]);
    const bool immediate = c && c->immediate;
    if (!immediate) {
      if (ctx.session.busy()) return;  // Wait for the job before this step.
      check_job(ctx);
      if (failed_) return;
    }
    const std::string line = std::move(lines_.front());
    lines_.pop_front();
    const std::uint64_t serial = ctx.session.last_end() ? ctx.session.last_end()->serial : 0;
    const bool was_busy = ctx.session.busy();
    CommandResult r = reg.run(ctx, line);
    ++run_;
    if (echo && !r.finish) echo(line, r);
    if (!r.ok) {
      failed_ = true;
      error_ = r.text;
      lines_.clear();
      return;
    }
    for (auto it = r.insert_lines.rbegin(); it != r.insert_lines.rend(); ++it) lines_.push_front(*it);
    if (r.wait_until) wait_ = std::move(r.wait_until);
    if (r.finish) finish_ = std::move(r.finish), finish_line_ = line;
    if (!was_busy && ctx.session.job_pending()) {  // The command started a job (which may have ended already): watch how it ends.
      watch_job_ = true;
      job_serial_ = serial;
    }
  }
}

std::string ScriptRunner::waiting_for(const CommandContext& ctx) const {
  if (wait_) return "wait";
  if (!lines_.empty() && ctx.session.busy()) return ctx.session.job_kind();
  return {};
}

std::vector<std::string> read_command_file(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read command file " + path);
  std::vector<std::string> out;
  std::string cont;
  for (std::string line; std::getline(f, line);) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (!line.empty() && line.back() == '\\') {
      line.pop_back();
      cont += line + " ";
      continue;
    }
    out.push_back(cont + line);
    cont.clear();
  }
  if (!cont.empty()) out.push_back(cont);
  return out;
}

std::vector<std::string> split_commands(std::string_view text) {
  std::vector<std::string> out;
  std::string cur;
  bool quote = false;
  auto push = [&] {
    const auto b = cur.find_first_not_of(" \t");
    if (b != std::string::npos) out.push_back(cur.substr(b));
    cur.clear();
  };
  for (char ch : text) {
    if (ch == '"') quote = !quote;
    if ((ch == ';' || ch == '\n') && !quote) push();
    else cur += ch;
  }
  push();
  return out;
}

}  // namespace hermes::gui
