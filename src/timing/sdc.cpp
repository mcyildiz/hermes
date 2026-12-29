#include "hermes/timing/sdc.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>

#include "hermes/io/common.hpp"
#include "hermes/log/log.hpp"
#include "timing/tcl.hpp"

namespace hermes {

namespace {

HERMES_LOG_CHANNEL(log_sdc, "sta.sdc");

bool matches(std::string_view pat, std::string_view s) {
  std::size_t p = 0, i = 0, star = std::string_view::npos, mark = 0;
  while (i < s.size()) {
    if (p < pat.size() && (pat[p] == '?' || pat[p] == s[i])) {
      ++p;
      ++i;
    } else if (p < pat.size() && pat[p] == '*') {
      star = p++;
      mark = i;
    } else if (star != std::string_view::npos) {
      p = star + 1;
      i = ++mark;
    } else {
      return false;
    }
  }
  while (p < pat.size() && pat[p] == '*') ++p;
  return p == pat.size();
}
bool wild(std::string_view s) { return s.find_first_of("*?") != std::string_view::npos; }

/// What get_ports and the like return; the Tcl text is its number, "_obj12".
struct Objects {
  std::vector<Id> pins, cells, nets;
  std::vector<int> clocks;
  bool empty() const { return pins.empty() && cells.empty() && nets.empty() && clocks.empty(); }
  void add(const Objects& o) {
    pins.insert(pins.end(), o.pins.begin(), o.pins.end());
    cells.insert(cells.end(), o.cells.begin(), o.cells.end());
    nets.insert(nets.end(), o.nets.begin(), o.nets.end());
    clocks.insert(clocks.end(), o.clocks.begin(), o.clocks.end());
  }
};

/// A command split into flags, options with a value and the rest.
class Args {
 public:
  Args(const Tcl::Words& w, std::initializer_list<std::string_view> flags, std::initializer_list<std::string_view> valued) : cmd_(w[0]) {
    for (std::size_t i = 1; i < w.size(); ++i) {
      double number;
      if (w[i].size() < 2 || w[i][0] != '-' || io::parse_double(w[i], number)) {
        rest.push_back(w[i]);
      } else if (std::find(flags.begin(), flags.end(), w[i]) != flags.end()) {
        flags_.insert(w[i]);
      } else if (std::find(valued.begin(), valued.end(), w[i]) != valued.end()) {
        if (++i >= w.size()) throw std::runtime_error(cmd_ + ": " + w[i - 1] + " needs a value");
        values_[w[i - 1]].push_back(w[i]);
      } else {
        throw std::runtime_error(cmd_ + ": hermes does not know " + w[i]);
      }
    }
  }
  bool has(std::string_view f) const { return flags_.count(f) || values_.count(f); }
  const std::string* value(std::string_view f) const {
    const auto it = values_.find(f);
    return it == values_.end() ? nullptr : &it->second.back();
  }
  const std::vector<std::string>& all(std::string_view f) const {
    static const std::vector<std::string> none;
    const auto it = values_.find(f);
    return it == values_.end() ? none : it->second;
  }
  static double number(const std::string& t) {
    double v = 0;
    if (!io::parse_double(t, v)) throw std::runtime_error("expected a number, got '" + t + "'");
    return v;
  }
  double number_at(std::size_t i) const {
    if (i >= rest.size()) throw std::runtime_error(cmd_ + ": a value is missing");
    return number(rest[i]);
  }
  std::vector<std::string> rest;

 private:
  std::string cmd_;
  std::set<std::string, std::less<>> flags_;
  std::map<std::string, std::vector<std::string>, std::less<>> values_;
};

template <class T>
void sort_unique(std::vector<T>& v) {
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
}

#define SDC_WARN(id, text)                      \
  do {                                          \
    out_.warnings.push_back(text);              \
    HLOG_WARN_ID(log_sdc, id, "{}", out_.warnings.back()); \
  } while (0)

class SdcReader {
 public:
  SdcReader(const std::string& name, const Design& d, const TimingLibrary& lib)
      : d_(d), lib_(lib), tcl_(name, [this](const Tcl::Words& w) { return command(w); }), time_(lib.time_unit_ps), cap_(lib.cap_unit_ff) {}

  Sdc read(std::string_view text) {
    tcl_.run(text);
    if (!skipped_.empty()) {
      std::string t;
      for (const auto& [name, n] : skipped_) t += (t.empty() ? "" : ", ") + name + (n > 1 ? " (" + std::to_string(n) + " times)" : "");
      SDC_WARN("STA-0010", "SDC commands without effect in hermes: " + t);
    }
    if (through_ > 0)
      SDC_WARN("STA-0011", std::to_string(through_) + " SDC exceptions with -through are left out: those paths keep the normal constraint");
    if (missing_ > 0)
      SDC_WARN("STA-0012", std::to_string(missing_) + " object names in the SDC match nothing in the design, first: " + first_missing_);
    return std::move(out_);
  }

 private:

  // --- Objects ----------------------------------------------------------------

  std::string give(Objects o) {
    if (o.empty()) return {};
    objects_.push_back(std::move(o));
    return "_obj" + std::to_string(objects_.size() - 1);
  }
  void missing(const std::string& name) {
    if (missing_++ == 0) first_missing_ = name;
  }

  /// Objects named by a word list: results of get_* or plain names, which are
  /// looked up as clocks, ports, pins and cells.
  Objects objects(const std::string& text) {
    Objects o;
    for (const std::string& w : Tcl::list(text)) {
      if (w.starts_with("_obj")) {
        o.add(objects_.at(static_cast<std::size_t>(std::stoul(w.substr(4)))));
        continue;
      }
      Objects x;
      find_clocks(w, x);
      if (x.empty()) find_ports(w, x);
      if (x.empty()) find_pins(w, x);
      if (x.empty()) find_cells(w, x);
      if (x.empty()) missing(w);
      o.add(x);
    }
    return o;
  }

  void find_clocks(const std::string& pat, Objects& o) const {
    for (std::size_t i = 0; i < out_.clocks.size(); ++i)
      if (matches(pat, out_.clocks[i].name)) o.clocks.push_back(static_cast<int>(i));
  }
  void find_ports(const std::string& name, Objects& o) {
    const std::string pat = plain_name(name);
    if (ports_.empty())
      for (Id p : d_.io_pins()) ports_.emplace(plain_name(d_.pin_name(p)), p);
    if (!wild(pat)) {
      const auto [a, b] = ports_.equal_range(pat);
      for (auto it = a; it != b; ++it) o.pins.push_back(it->second);
      return;
    }
    for (Id p : d_.io_pins())
      if (matches(pat, plain_name(d_.pin_name(p)))) o.pins.push_back(p);
  }
  void find_cells(const std::string& name, Objects& o) {
    const std::string pat = plain_name(name);
    if (!wild(pat)) {
      Id c = d_.find_cell(name);
      if (c == kInvalidId) c = d_.find_cell(pat);
      if (c == kInvalidId) {
        if (cells_.empty())
          for (Id i = 0; i < static_cast<Id>(d_.num_cells()); ++i)
            if (!d_.cell(i).removed && d_.cell_name(i).find('\\') != std::string_view::npos) cells_.emplace(plain_name(d_.cell_name(i)), i);
        if (const auto it = cells_.find(pat); it != cells_.end()) c = it->second;
      }
      if (c != kInvalidId) o.cells.push_back(c);
      return;
    }
    for (Id i = 0; i < static_cast<Id>(d_.num_cells()); ++i)
      if (!d_.cell(i).removed && matches(pat, plain_name(d_.cell_name(i)))) o.cells.push_back(i);
  }
  void find_pins(const std::string& name, Objects& o) {
    const std::size_t slash = name.rfind('/');
    if (slash == std::string::npos) return;
    Objects c;
    find_cells(name.substr(0, slash), c);
    const std::string pat = plain_name(name.substr(slash + 1));
    for (Id cell : c.cells)
      for (Id p : d_.cell_pins(cell))
        if (matches(pat, d_.pin_name(p))) o.pins.push_back(p);
  }
  void find_nets(const std::string& name, Objects& o) const {
    const std::string pat = plain_name(name);
    for (Id i = 0; i < static_cast<Id>(d_.num_nets()); ++i)
      if (!d_.net(i).removed && matches(pat, plain_name(d_.net_name(i)))) o.nets.push_back(i);
  }

  const TimingCell* lib_cell(Id cell) const {
    const int i = lib_.find(d_.cell_master(cell));
    return i < 0 ? nullptr : &lib_.cells[static_cast<std::size_t>(i)];
  }

  std::string get(const Tcl::Words& w) {
    const Args a(w, {"-quiet", "-hierarchical", "-nocase", "-regexp"}, {"-filter", "-of_objects"});
    if (a.has("-filter") || a.has("-of_objects") || a.has("-regexp")) throw std::runtime_error(w[0] + ": -filter, -of_objects and -regexp are not supported");
    Objects o;
    for (const std::string& r : a.rest)
      for (const std::string& n : Tcl::list(r)) {
        if (n.starts_with("_obj")) {
          o.add(objects_.at(static_cast<std::size_t>(std::stoul(n.substr(4)))));
          continue;
        }
        Objects x;
        if (w[0] == "get_ports") find_ports(n, x);
        else if (w[0] == "get_pins") find_pins(n, x);
        else if (w[0] == "get_cells") find_cells(n, x);
        else if (w[0] == "get_nets") find_nets(n, x);
        else find_clocks(n, x);
        if (x.empty() && !a.has("-quiet")) missing(n);
        o.add(x);
      }
    return give(std::move(o));
  }

  std::string all(const Tcl::Words& w) {
    const Args a(w, {"-no_clocks", "-clock_pins", "-data_pins", "-output_pins", "-cells", "-edge_triggered", "-level_sensitive"}, {"-clock"});
    Objects o;
    if (w[0] == "all_clocks") {
      for (std::size_t i = 0; i < out_.clocks.size(); ++i) o.clocks.push_back(static_cast<int>(i));
    } else if (w[0] == "all_registers") {
      if (a.has("-clock")) throw std::runtime_error("all_registers: -clock is not supported");
      const auto ids = d_.cell_master_ids();
      std::vector<const TimingCell*> reg(d_.master_names().size(), nullptr);
      for (std::size_t m = 0; m < reg.size(); ++m)
        if (const int i = lib_.find(d_.master_names().name(static_cast<Id>(m))); i >= 0 && lib_.cells[static_cast<std::size_t>(i)].sequential)
          reg[m] = &lib_.cells[static_cast<std::size_t>(i)];
      const bool pins = a.has("-clock_pins") || a.has("-data_pins") || a.has("-output_pins");
      for (std::size_t c = 0; c < ids.size(); ++c) {
        if (ids[c] == kInvalidId || !reg[static_cast<std::size_t>(ids[c])] || d_.cell(static_cast<Id>(c)).removed) continue;
        if (!pins) {
          o.cells.push_back(static_cast<Id>(c));
          continue;
        }
        for (Id p : d_.cell_pins(static_cast<Id>(c))) {
          const TimingCell& t = *reg[static_cast<std::size_t>(ids[c])];
          const int i = t.find_pin(d_.pin_name(p));
          if (i < 0) continue;
          const TimingCellPin& x = t.pins[static_cast<std::size_t>(i)];
          if (x.output ? a.has("-output_pins") : a.has(x.clock ? "-clock_pins" : "-data_pins")) o.pins.push_back(p);
        }
      }
    } else {
      // A top-level input drives its net: the design has it as an output.
      const bool in = w[0] == "all_inputs";
      for (Id p : d_.io_pins()) {
        const PinDir dir = d_.pin(p).dir;
        if (dir != PinDir::Inout && (dir == PinDir::Output) != in) continue;
        if (a.has("-no_clocks") && std::any_of(out_.clocks.begin(), out_.clocks.end(), [&](const SdcClock& c) {
              return std::find(c.sources.begin(), c.sources.end(), p) != c.sources.end();
            }))
          continue;
        o.pins.push_back(p);
      }
    }
    return give(std::move(o));
  }

  // --- Commands ---------------------------------------------------------------

  std::string command(const Tcl::Words& w) {
    const std::string& c = w[0];
    if (c == "get_ports" || c == "get_pins" || c == "get_cells" || c == "get_nets" || c == "get_clocks") return get(w);
    if (c == "all_inputs" || c == "all_outputs" || c == "all_clocks" || c == "all_registers") return all(w);
    if (c == "create_clock") create_clock(w);
    else if (c == "create_generated_clock") create_generated_clock(w);
    else if (c == "set_clock_latency") clock_latency(w);
    else if (c == "set_clock_uncertainty") clock_uncertainty(w);
    else if (c == "set_clock_transition") clock_transition(w);
    else if (c == "set_clock_groups") clock_groups(w);
    else if (c == "set_input_delay" || c == "set_output_delay") io_delay(w);
    else if (c == "set_input_transition") port_value(w, out_.input_transition, time_);
    else if (c == "set_load") port_value(w, out_.port_load, cap_);
    else if (c == "set_false_path" || c == "set_multicycle_path" || c == "set_max_delay" || c == "set_min_delay") exception(w);
    else if (c == "set_case_analysis") case_analysis(w);
    else if (c == "set_units") set_units(w);
    else if (c != "current_design" && c != "group_path" && c != "set_max_transition" && c != "set_max_capacitance" &&
             c != "set_max_fanout" && c != "set_max_area" && c != "set_min_capacitance")
      ++skipped_[c];
    return {};
  }

  void case_analysis(const Tcl::Words& w) {
    if (w.size() != 3) throw std::runtime_error("set_case_analysis needs a value and pins");
    const bool one = w[1] == "1" || w[1] == "one";
    if (!one && w[1] != "0" && w[1] != "zero") {
      ++skipped_["set_case_analysis " + w[1]];
      return;
    }
    for (Id p : objects(w[2]).pins) out_.constants.push_back({p, one});
  }

  void create_clock(const Tcl::Words& w) {
    const Args a(w, {"-add"}, {"-name", "-period", "-waveform", "-comment"});
    SdcClock k;
    if (!a.value("-period")) throw std::runtime_error("create_clock needs -period");
    k.period = Args::number(*a.value("-period")) * time_;
    if (!(k.period > 0)) throw std::runtime_error("create_clock: the period must be positive");
    for (const std::string& r : a.rest) k.sources = objects(r).pins;
    k.fall = k.period / 2;
    if (const std::string* v = a.value("-waveform")) {
      const auto e = Tcl::list(*v);
      if (e.size() != 2) throw std::runtime_error("create_clock: hermes takes waveforms with two edges");
      k.rise = Args::number(e[0]) * time_;
      k.fall = Args::number(e[1]) * time_;
    }
    if (a.value("-name")) k.name = *a.value("-name");
    else if (!k.sources.empty()) k.name = plain_name(d_.pin_name(k.sources[0]));
    else throw std::runtime_error("create_clock needs -name or a port");
    add_clock(std::move(k), a.has("-add"));
  }

  void create_generated_clock(const Tcl::Words& w) {
    const Args a(w, {"-add", "-invert", "-combinational"},
                 {"-name", "-source", "-divide_by", "-multiply_by", "-master_clock", "-comment", "-duty_cycle", "-edges", "-edge_shift"});
    if (a.has("-edges") || a.has("-edge_shift")) throw std::runtime_error("create_generated_clock: -edges and -edge_shift are not supported");
    int master = -1;
    if (const std::string* m = a.value("-master_clock")) {
      const Objects o = objects(*m);
      if (!o.clocks.empty()) master = o.clocks[0];
    } else if (const std::string* s = a.value("-source")) {
      const Objects o = objects(*s);
      for (std::size_t i = 0; i < out_.clocks.size() && master < 0; ++i)
        for (Id p : o.pins)
          if (std::find(out_.clocks[i].sources.begin(), out_.clocks[i].sources.end(), p) != out_.clocks[i].sources.end()) master = static_cast<int>(i);
    }
    if (master < 0 && out_.clocks.size() == 1) master = 0;
    if (master < 0) throw std::runtime_error("create_generated_clock: cannot tell the master clock; give -master_clock");
    const SdcClock& m = out_.clocks[static_cast<std::size_t>(master)];
    SdcClock k;
    const double f = (a.value("-divide_by") ? Args::number(*a.value("-divide_by")) : 1.0) /
                     (a.value("-multiply_by") ? Args::number(*a.value("-multiply_by")) : 1.0);
    if (!(f > 0)) throw std::runtime_error("create_generated_clock: factors must be positive");
    k.period = m.period * f;
    k.rise = m.rise;
    k.fall = f == 1.0 ? m.fall : m.rise + k.period / 2;
    if (a.has("-invert")) {
      std::swap(k.rise, k.fall);
      if (k.fall < k.rise) k.fall += k.period;
    }
    std::copy(std::begin(m.latency), std::end(m.latency), k.latency);
    for (const std::string& r : a.rest) k.sources = objects(r).pins;
    if (a.value("-name")) k.name = *a.value("-name");
    else if (!k.sources.empty()) k.name = plain_name(d_.pin_name(k.sources[0]));
    else throw std::runtime_error("create_generated_clock needs -name or a pin");
    add_clock(std::move(k), a.has("-add"));
  }

  void add_clock(SdcClock k, bool add) {
    if (!add)  // a clock on the same pin replaces the one there
      for (SdcClock& o : out_.clocks)
        std::erase_if(o.sources, [&](Id p) { return o.name != k.name && std::find(k.sources.begin(), k.sources.end(), p) != k.sources.end(); });
    for (SdcClock& o : out_.clocks)
      if (o.name == k.name) {
        o = std::move(k);
        return;
      }
    out_.clocks.push_back(std::move(k));
  }

  /// late / early (or setup / hold): both unless one is named.
  template <class F>
  static void sides(bool first, bool second, F&& f) {
    if (first || !second) f(0);
    if (second || !first) f(1);
  }

  void clock_latency(const Tcl::Words& w) {
    const Args a(w, {"-source", "-rise", "-fall", "-min", "-max", "-late", "-early"}, {"-clock"});
    const double v = a.number_at(0) * time_;
    auto& known = a.has("-source") ? source_latency_ : network_latency_;
    for (std::size_t i = 1; i < a.rest.size(); ++i)
      for (int c : clocks_of(a.rest[i]))
        sides(a.has("-max") || a.has("-late"), a.has("-min") || a.has("-early"), [&](int e) {
          double& old = known[{c, e}];
          out_.clocks[static_cast<std::size_t>(c)].latency[e] += v - old;
          old = v;
        });
  }
  void clock_uncertainty(const Tcl::Words& w) {
    const Args a(w, {"-setup", "-hold", "-rise", "-fall"}, {"-from", "-to", "-rise_from", "-rise_to", "-fall_from", "-fall_to"});
    if (a.has("-from") || a.has("-rise_from") || a.has("-fall_from")) {
      ++skipped_["set_clock_uncertainty -from"];
      return;
    }
    const double v = a.number_at(0) * time_;
    for (std::size_t i = 1; i < a.rest.size(); ++i)
      for (int c : clocks_of(a.rest[i]))
        sides(a.has("-setup"), a.has("-hold"), [&](int e) { out_.clocks[static_cast<std::size_t>(c)].uncertainty[e] = v; });
  }
  void clock_transition(const Tcl::Words& w) {
    const Args a(w, {"-rise", "-fall", "-min", "-max"}, {});
    const double v = a.number_at(0) * time_;
    for (std::size_t i = 1; i < a.rest.size(); ++i)
      for (int c : clocks_of(a.rest[i])) out_.clocks[static_cast<std::size_t>(c)].transition = v;
  }
  /// Clocks named, or with a source among the ports and pins named.
  std::vector<int> clocks_of(const std::string& text) {
    const Objects o = objects(text);
    std::vector<int> v = o.clocks;
    for (std::size_t i = 0; i < out_.clocks.size(); ++i)
      for (Id p : o.pins)
        if (std::find(out_.clocks[i].sources.begin(), out_.clocks[i].sources.end(), p) != out_.clocks[i].sources.end()) v.push_back(static_cast<int>(i));
    return v;
  }

  void clock_groups(const Tcl::Words& w) {
    const Args a(w, {"-asynchronous", "-logically_exclusive", "-physically_exclusive", "-allow_paths"}, {"-name", "-group", "-comment"});
    std::vector<std::vector<int>> g;
    for (const std::string& t : a.all("-group")) g.push_back(objects(t).clocks);
    if (g.size() == 1) {  // against every other clock
      std::vector<int> rest;
      for (int c = 0; c < static_cast<int>(out_.clocks.size()); ++c)
        if (std::find(g[0].begin(), g[0].end(), c) == g[0].end()) rest.push_back(c);
      g.push_back(std::move(rest));
    }
    for (std::size_t i = 0; i < g.size(); ++i)
      for (std::size_t j = i + 1; j < g.size(); ++j)
        for (int x : g[i])
          for (int y : g[j]) {
            out_.unrelated.emplace_back(x, y);
            out_.unrelated.emplace_back(y, x);
          }
  }

  void io_delay(const Tcl::Words& w) {
    const Args a(w, {"-rise", "-fall", "-max", "-min", "-clock_fall", "-add_delay", "-source_latency_included", "-network_latency_included"},
                 {"-clock", "-reference_pin"});
    const double v = a.number_at(0) * time_;
    int clock = -1;
    if (const std::string* c = a.value("-clock")) {
      const Objects o = objects(*c);
      if (o.clocks.empty()) throw std::runtime_error(w[0] + ": no such clock");
      clock = o.clocks[0];
    }
    auto& list = w[0] == "set_input_delay" ? out_.input_delays : out_.output_delays;
    auto& index = w[0] == "set_input_delay" ? input_index_ : output_index_;
    for (std::size_t i = 1; i < a.rest.size(); ++i)
      for (Id p : objects(a.rest[i]).pins) {
        auto& mine = index[p];
        if (!a.has("-add_delay"))
          for (std::size_t j : mine)
            if (list[j].clock != clock || list[j].clock_fall != a.has("-clock_fall")) list[j].pin = kInvalidId;
        const auto it = std::find_if(mine.begin(), mine.end(), [&](std::size_t j) {
          return list[j].pin == p && list[j].clock == clock && list[j].clock_fall == a.has("-clock_fall");
        });
        std::size_t j;
        if (it != mine.end()) {
          j = *it;
        } else {
          j = list.size();
          SdcIoDelay x;
          x.pin = p;
          x.clock = clock;
          x.clock_fall = a.has("-clock_fall");
          list.push_back(x);
          mine.push_back(j);
        }
        sides(a.has("-max"), a.has("-min"), [&](int e) {
          sides(a.has("-fall"), a.has("-rise"), [&](int edge) {
            list[j].value[e][edge] = v;
            list[j].given[e][edge] = true;
          });
        });
      }
  }

  void port_value(const Tcl::Words& w, std::vector<std::pair<Id, double>>& out, double unit) {
    const Args a(w, {"-rise", "-fall", "-max", "-min", "-pin_load", "-wire_load", "-subtract_pin_load"}, {"-clock"});
    const double v = a.number_at(0) * unit;
    for (std::size_t i = 1; i < a.rest.size(); ++i)
      for (Id p : objects(a.rest[i]).pins) out.emplace_back(p, v);
  }

  SdcPoints points(const Args& a, const char* flag) {
    SdcPoints p;
    for (const std::string& t : a.all(flag)) {
      p.given = true;
      Objects o = objects(t);
      p.clocks.insert(p.clocks.end(), o.clocks.begin(), o.clocks.end());
      p.pins.insert(p.pins.end(), o.pins.begin(), o.pins.end());
      p.cells.insert(p.cells.end(), o.cells.begin(), o.cells.end());
    }
    sort_unique(p.clocks);
    sort_unique(p.pins);
    sort_unique(p.cells);
    return p;
  }

  void exception(const Tcl::Words& w) {
    const Args a(w, {"-setup", "-hold", "-rise", "-fall", "-start", "-end", "-ignore_clock_latency", "-reset_path"},
                 {"-from", "-to", "-through", "-rise_from", "-fall_from", "-rise_to", "-fall_to", "-rise_through", "-fall_through", "-comment"});
    if (a.has("-through") || a.has("-rise_through") || a.has("-fall_through")) {
      ++through_;
      return;
    }
    if (a.has("-rise") || a.has("-fall") || a.has("-rise_from") || a.has("-fall_from") || a.has("-rise_to") || a.has("-fall_to")) {
      ++skipped_[w[0] + " for one edge"];
      return;
    }
    SdcException x;
    using K = SdcException::Kind;
    x.kind = w[0] == "set_false_path" ? K::FalsePath : w[0] == "set_multicycle_path" ? K::Multicycle : w[0] == "set_max_delay" ? K::MaxDelay : K::MinDelay;
    x.from = points(a, "-from");
    x.to = points(a, "-to");
    if (x.kind == K::MaxDelay) x.hold = false;
    if (x.kind == K::MinDelay) x.setup = false;
    if (x.kind == K::FalsePath || x.kind == K::Multicycle) {
      if (a.has("-setup") && !a.has("-hold")) x.hold = false;
      if (a.has("-hold") && !a.has("-setup")) x.setup = false;
    }
    if (x.kind != K::FalsePath) x.value = a.number_at(0) * (x.kind == K::Multicycle ? 1.0 : time_);
    x.ignore_clock_latency = a.has("-ignore_clock_latency");
    x.start_clock = a.has("-start");
    out_.exceptions.push_back(std::move(x));
  }

  void set_units(const Tcl::Words& w) {
    const Args a(w, {}, {"-time", "-capacitance", "-resistance", "-voltage", "-current", "-power", "-distance"});
    const auto scale = [](const std::string& t) {
      double v = 1.0;
      std::size_t n = 0;
      while (n < t.size() && (std::isdigit(static_cast<unsigned char>(t[n])) || t[n] == '.')) ++n;
      if (n > 0) v = Args::number(t.substr(0, n));
      const char p = n < t.size() ? t[n] : ' ';
      return v * (p == 'f' ? 1e-15 : p == 'p' ? 1e-12 : p == 'n' ? 1e-9 : p == 'u' ? 1e-6 : p == 'm' ? 1e-3 : 1.0);
    };
    if (const std::string* t = a.value("-time")) time_ = scale(*t) * 1e12;
    if (const std::string* t = a.value("-capacitance")) cap_ = scale(*t) * 1e15;
  }

  const Design& d_;
  const TimingLibrary& lib_;
  Tcl tcl_;
  double time_, cap_;
  Sdc out_;
  std::vector<Objects> objects_;
  std::multimap<std::string, Id> ports_;
  std::unordered_map<std::string, Id> cells_;
  std::map<std::pair<int, int>, double> source_latency_, network_latency_;
  std::unordered_map<Id, std::vector<std::size_t>> input_index_, output_index_;
  std::map<std::string, int> skipped_;
  int through_ = 0, missing_ = 0;
  std::string first_missing_;
};

}  // namespace

std::string plain_name(std::string_view n) {
  std::string s;
  s.reserve(n.size());
  for (std::size_t i = 0; i < n.size(); ++i) {
    if (n[i] == '\\' && i + 1 < n.size()) ++i;
    s += n[i];
  }
  return s;
}

Sdc read_sdc_text(std::string_view text, const std::string& name, const Design& design, const TimingLibrary& lib) {
  Sdc s = SdcReader(name, design, lib).read(text);
  std::erase_if(s.input_delays, [](const SdcIoDelay& x) { return x.pin == kInvalidId; });
  std::erase_if(s.output_delays, [](const SdcIoDelay& x) { return x.pin == kInvalidId; });
  return s;
}

Sdc read_sdc(const std::string& path, const Design& design, const TimingLibrary& lib) {
  const io::InputFile f(path);
  return read_sdc_text(f.text(), path, design, lib);
}

}  // namespace hermes
