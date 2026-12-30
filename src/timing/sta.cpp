#include "hermes/timing/sta.hpp"

#include <algorithm>
#include <filesystem>
#include <map>
#include <stdexcept>
#include <system_error>

#include "hermes/config/declare.hpp"
#include "hermes/timing/graph_sta.hpp"
#include "timing/file_glob.hpp"

namespace hermes {

namespace {

struct Entry {
  std::string help;
  StaFactory make;
};

std::map<std::string, Entry>& registry() {
  static std::map<std::string, Entry> r{
      {"none", {"no timing", [](const TimingOptions&) { return std::unique_ptr<StaEngine>(); }}},
      {"wire",
       {"placeholder: delay = wire length",
        [](const TimingOptions& o) { return std::make_unique<WireDelaySta>(o.clock_period_ps, o.wire_delay_ps_per_dbu); }}},
      {"graph", {"static timing with Liberty and SDC", [](const TimingOptions& o) { return std::make_unique<GraphSta>(o); }}},
  };
  return r;
}

bool matches(std::string_view pat, std::string_view s) {
  if (pat.empty()) return s.empty();
  if (pat[0] == '*') return matches(pat.substr(1), s) || (!s.empty() && matches(pat, s.substr(1)));
  return !s.empty() && (pat[0] == '?' || pat[0] == s[0]) && matches(pat.substr(1), s.substr(1));
}

}  // namespace

void register_sta_engine(std::string name, std::string help, StaFactory make) {
  registry()[std::move(name)] = {std::move(help), std::move(make)};
}

std::vector<StaEngineInfo> sta_engines() {
  std::vector<StaEngineInfo> v;
  for (const auto& [name, e] : registry()) v.push_back({name, e.help});
  return v;
}

std::unique_ptr<StaEngine> make_sta_engine(const TimingOptions& o) {
  const auto it = registry().find(o.engine);
  if (it == registry().end()) {
    std::string all;
    for (const auto& [name, e] : registry()) all += (all.empty() ? "" : ", ") + name;
    throw std::runtime_error("unknown timing engine '" + o.engine + "' in sta.user.engine (there are: " + all + ")");
  }
  return it->second.make(o);
}

std::vector<std::string> expand_files(const std::vector<std::string>& patterns) {
  namespace fs = std::filesystem;
  std::vector<std::string> out;
  for (const std::string& p : patterns) {
    const fs::path path(p);
    const std::string file = path.filename().string();
    std::error_code ec;
    if (file.find_first_of("*?") == std::string::npos) {
      if (!fs::is_regular_file(path, ec)) throw std::runtime_error("file not found: " + p);
      out.push_back(p);
      continue;
    }
    std::vector<std::string> hits;
    const fs::path dir = path.parent_path().empty() ? fs::path(".") : path.parent_path();
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
      if (std::error_code e2; it->is_regular_file(e2) && matches(file, it->path().filename().string())) hits.push_back(it->path().string());
    if (hits.empty()) throw std::runtime_error("no file matches " + p);
    std::sort(hits.begin(), hits.end());
    out.insert(out.end(), hits.begin(), hits.end());
  }
  return out;
}

// --- Options -------------------------------------------------------------------

namespace {
const OptionArea<TimingOptions> kTimingOptions("sta", "Timing", 40, [](auto& o) {
  using T = TimingOptions;
  o.user("engine", &T::engine, "none (no timing), wire (placeholder, delay = wire length) or graph (Liberty and SDC)").shorts({"engine"});
  o.user("liberty", &T::liberty, "graph: Liberty files (.lib, .lib.gz; * and ? allowed)");
  o.user("sdc", &T::sdc, "graph: SDC file with the clocks and constraints");
  o.user("wire_rc", &T::wire_rc, "graph: file with set_layer_rc and set_wire_rc lines; without it the RC of the LEF counts");
  o.user("extraction_rules", &T::extraction_rules, "graph: file with capacitance by the distance between wires (OpenRCX rules); without it a layer has one capacitance per um");
  o.user("coupling", &T::coupling, "graph: with extraction_rules, the capacitance of routed wires follows how full the tracks around them are; off: as without the file").shorts({"coupling"});
  o.user("wire_res_kohm_per_um", &T::wire_res_kohm_per_um, "graph: wire resistance before routing, instead of the files; 0 = from the files", at_least(0));
  o.user("wire_cap_ff_per_um", &T::wire_cap_ff_per_um, "graph: wire capacitance before routing, instead of the files; 0 = from the files", at_least(0));
  o.user("routed_wires", &T::routed_wires, "graph: use the global routes once there are any, not estimated wires");
  o.user("hold", &T::hold, "graph: hold checks too").shorts({"hold"});
  o.user("report_paths", &T::report_paths, "Worst paths that the timing step prints", at_least(0)).shorts({"paths"});
  o.user("clock_period_ps", &T::clock_period_ps, "wire: clock period, ps (graph: the SDC has it)", above(0)).shorts({"clock"});
  o.user("wire_delay_ps_per_dbu", &T::wire_delay_ps_per_dbu, "wire: delay, ps per database unit", at_least(0)).shorts({"wire_delay"});
  o.priv("incremental_share", &T::incremental_share, "graph: up to this share of changed nets, only what depends on them is computed again", at_least(0));
});
}  // namespace

}  // namespace hermes
