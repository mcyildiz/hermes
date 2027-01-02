// Timing optimization: every operation alone and in any order, on random
// logic with a small library of several sizes.

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <random>
#include <set>
#include <string>

#include "hermes/db/geometry.hpp"
#include "hermes/flow/flow.hpp"
#include "hermes/opt/optimizer.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/timing/graph_sta.hpp"
#include "hermes/timing/liberty.hpp"

using namespace hermes;

namespace {

int g_failures = 0;
#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

template <class F>
bool throws(F&& f, std::string_view text) {
  try {
    f();
  } catch (const std::exception& e) {
    return std::string_view(e.what()).find(text) != std::string_view::npos;
  }
  return false;
}

// Function, inputs, output, delay without load; sizes 1, 2, 4, 8. Resistance
// 4 / size kohm, input 0.5 * size fF (AND: 1 fF, whatever the size).
struct Kind {
  const char* name;
  std::vector<std::string> in;
  const char* out;
  const char* function;
  double delay;
};
const std::vector<Kind> kKinds{{"BUF", {"A"}, "Y", "A", 8}, {"INV", {"A"}, "Y", "!A", 4}, {"AND", {"A", "B"}, "Y", "(A * B)", 10}, {"FF", {"CK", "D"}, "Q", "IQ", 20}};
constexpr int kSizes[] = {1, 2, 4, 8};
std::string master(const std::string& kind, int size) { return kind + "x" + std::to_string(size); }

std::string library_text() {
  std::string s = R"(library (sizes) { time_unit : "1ps"; capacitive_load_unit (1, ff); pulling_resistance_unit : "1kohm";
  slew_lower_threshold_pct_rise : 10; slew_upper_threshold_pct_rise : 90; slew_lower_threshold_pct_fall : 10; slew_upper_threshold_pct_fall : 90;
  lu_table_template (t) { variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0, 100"); index_2 ("0, 20, 100"); }
  lu_table_template (c) { variable_1 : constrained_pin_transition; index_1 ("0"); }
)";
  const auto table = [](const char* name, double d0, double k, double slew) {
    const auto v = [&](double x, double y) { return d0 + k * y + slew * x; };
    return std::format("{}(t) {{ values(\"{}, {}, {}\", \"{}, {}, {}\"); }}\n", name, v(0, 0), v(0, 20), v(0, 100), v(100, 0), v(100, 20), v(100, 100));
  };
  for (const Kind& k : kKinds)
    for (int z : kSizes) {
      const bool ff = std::strcmp(k.name, "FF") == 0;
      const double cap = std::strcmp(k.name, "AND") == 0 ? 1.0 : 0.5 * z, r = 4.0 / z;
      s += "cell (" + master(k.name, z) + ") {";
      if (ff) s += "ff (IQ, IQN) { next_state : \"D\"; clocked_on : \"CK\"; }";
      std::string arcs;
      for (const std::string& i : k.in) {
        const bool clock = i == "CK";
        s += std::format("pin({}) {{ direction : input; capacitance : {}; {}", i, cap, clock ? "clock : true;" : "");
        if (ff && !clock)
          s += "timing() { related_pin : \"CK\"; timing_type : setup_rising; rise_constraint(c) { values(\"8\"); } fall_constraint(c) { values(\"8\"); } }"
               "timing() { related_pin : \"CK\"; timing_type : hold_rising; rise_constraint(c) { values(\"3\"); } fall_constraint(c) { values(\"3\"); } }";
        s += "}\n";
        if (ff && !clock) continue;
        const char* sense = ff ? "non_unate" : std::strcmp(k.name, "INV") == 0 ? "negative_unate" : "positive_unate";
        arcs += std::format("timing() {{ related_pin : \"{}\"; timing_sense : {}; timing_type : {};\n", i, sense, ff ? "rising_edge" : "combinational") +
                table("cell_rise", k.delay, 0.69 * r, 0.1) + table("cell_fall", k.delay, 0.6 * r, 0.1) + table("rise_transition", 5, 1.5 * r, 0.05) +
                table("fall_transition", 5, 1.4 * r, 0.05) + "}\n";
      }
      s += std::format("pin({}) {{ direction : output; max_capacitance : {}; function : \"{}\"; {} }}\n}}\n", k.out, 20 * z, k.function, arcs);
    }
  return s + "}\n";
}

const char* const kSdc = "create_clock -name a -period {} clk\nset_input_delay 20 -clock a [all_inputs]\nset_output_delay 20 -clock a [all_outputs]\n";

const std::filesystem::path& folder() {
  static const std::filesystem::path dir = [] {
    const auto d = std::filesystem::temp_directory_path() / std::format("hermes_opt_test_{}", std::chrono::steady_clock::now().time_since_epoch().count());
    std::filesystem::create_directories(d);
    std::ofstream(d / "sizes.lib") << library_text();
    for (int p : {120, 300, 100000}) {
      std::ofstream(d / std::format("{}.sdc", p)) << std::vformat(kSdc, std::make_format_args(p));
      for (int early : {0, 60}) std::ofstream(d / std::format("{}_{}.sdc", p, early)) << std::vformat(kSdc, std::make_format_args(p)) << "set_clock_uncertainty -hold " << early << " a\n";
    }
    return d;
  }();
  return dir;
}

TimingOptions timing(int period) {
  TimingOptions o;
  o.engine = "graph";
  o.liberty = {(folder() / "sizes.lib").string()};
  o.sdc = (folder() / std::format("{}.sdc", period)).string();
  return o;
}

/// With hold checks, and this much more that signals have to stay.
TimingOptions hold_timing(int period, int early) {
  TimingOptions o = timing(period);
  o.hold = true;
  o.sdc = (folder() / std::format("{}_{}.sdc", period, early)).string();
  return o;
}

/// Random logic on rows, 1000 units per um; cells are 0.2 * size + 0.2 um wide.
Design logic(int cells, unsigned seed) {
  Design d("logic");
  d.set_dbu_per_micron(1000);
  const int side = static_cast<int>(std::sqrt(cells * 3.0)) + 4;
  d.set_die({0, 0, side * 1000, side * 1000});
  d.set_row_height(1000);
  std::vector<RoutingLayer> layers(6);
  for (std::size_t l = 0; l < layers.size(); ++l) {
    layers[l].name = "M" + std::to_string(l + 1);
    layers[l].dir = l % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
    layers[l].pitch = l < 4 ? 100 : 200;
    layers[l].width = layers[l].spacing = layers[l].pitch / 2;
    // 0.02 and, on the top two, 0.002 kohm per um, 0.2 fF per um.
    layers[l].res_sq = l < 4 ? 1.0 : 0.2;
    layers[l].cap_area = 0.0;
    layers[l].cap_edge = 1e-4;
  }
  d.set_routing_layers(layers);
  auto lib = std::make_shared<CellLibrary>();
  std::map<std::string, Id> masters;
  for (const Kind& k : kKinds)
    for (int z : kSizes) {
      // Interned by a cell that goes again.
      const Id c = d.add_cell("tmp", 1, 1);
      d.set_cell_master(c, master(k.name, z));
      const Id m = d.cell_master_ids()[static_cast<std::size_t>(c)];
      CellLibrary::Master x;
      x.width = 200 * z + 200;
      x.height = 1000;
      x.begin = static_cast<std::uint32_t>(lib->pins.size());
      std::vector<std::pair<std::string, PinDir>> pins{{k.out, PinDir::Output}};
      for (const std::string& i : k.in) pins.push_back({i, PinDir::Input});
      Dbu at = 0;
      for (const auto& [name, dir] : pins) {
        const Id p = d.add_pin(c, name, {}, dir);
        CellLibrary::MasterPin q;
        q.name = d.pin_name_ids()[static_cast<std::size_t>(p)];
        q.dir = dir;
        at += 100;
        q.at = {Point{at, 500}, Point{x.width - at, 500}, Point{x.width - at, 500}, Point{at, 500}};
        lib->pins.push_back(q);
      }
      x.end = static_cast<std::uint32_t>(lib->pins.size());
      if (lib->masters.size() <= static_cast<std::size_t>(m)) lib->masters.resize(static_cast<std::size_t>(m) + 1);
      lib->masters[static_cast<std::size_t>(m)] = x;
      masters[master(k.name, z)] = m;
      d.remove_cell(c);
    }
  d.set_library(lib);
  std::mt19937 rng(seed);
  const auto io = [&](const std::string& n, PinDir dir) {
    const Id net = d.find_net(n) == kInvalidId ? d.add_net(n) : d.find_net(n);
    d.connect(kInvalidId, net, n, {static_cast<Dbu>(rng() % static_cast<unsigned>(d.die().xhi)), 0}, dir);
  };
  io("clk", PinDir::Output);
  std::vector<std::string> nets;
  for (int i = 0; i < 20; ++i) nets.push_back("in" + std::to_string(i)), io(nets.back(), PinDir::Output);
  const auto pick = [&] { return nets[nets.size() - 1 - rng() % std::min<std::size_t>(nets.size(), 150)]; };
  for (int i = 0; i < cells; ++i) {
    const Kind& k = kKinds[std::array<std::size_t, 6>{0, 1, 2, 2, 3, 3}[rng() % 6]];
    // Places in columns of 3 um, so that nothing overlaps.
    const Point p{static_cast<Dbu>(i % (side / 3)) * 3000, static_cast<Dbu>(i / (side / 3)) * 1000};
    const Id c = d.add_library_cell("c" + std::to_string(i), masters.at(master(k.name, kSizes[rng() % 3])), p, p.y / 1000 % 2 ? Orient::FS : Orient::N);
    const Id y = d.add_net("n" + std::to_string(i));
    const std::vector<Id> pins(d.cell_pins(c).begin(), d.cell_pins(c).end());
    for (Id q : pins) {
      const std::string name(d.pin_name(q));
      d.connect_pin(q, name == k.out ? y : d.find_net(name == "CK" ? "clk" : pick()));
    }
    nets.push_back("n" + std::to_string(i));
  }
  for (int i = 0; i < 10; ++i) io(nets[nets.size() - 1 - static_cast<std::size_t>(i)], PinDir::Input);
  return d;
}

/// What the logic does: per pin that is not one of a buffer the driver behind all buffers, and each cell's function.
std::map<std::string, std::string> function_of(const Design& d) {
  const auto kind = [&](Id c) { return std::string(d.cell_master(c).substr(0, d.cell_master(c).find('x'))); };
  const auto name = [&](Id p) {
    const Id c = d.pin(p).cell;
    return (c == kInvalidId ? std::string("io") : std::string(d.cell_name(c))) + "/" + std::string(d.pin_name(p));
  };
  std::map<std::string, std::string> f;
  for (std::size_t i = 0; i < d.num_pins(); ++i) {
    const Id p = static_cast<Id>(i);
    const Pin& x = d.pin(p);
    const bool sink = x.cell == kInvalidId ? x.dir == PinDir::Input : x.dir == PinDir::Input;
    if (!sink || x.net == kInvalidId || (x.cell != kInvalidId && (d.cell(x.cell).removed || kind(x.cell) == "BUF"))) continue;
    Id q = p;
    for (;;) {
      Id drv = kInvalidId;
      int drivers = 0;
      for (Id r : d.net_pins(d.pin(q).net))
        if (d.pin(r).dir == PinDir::Output) drv = r, ++drivers;
      if (drivers != 1) return {{"net " + std::string(d.net_name(d.pin(q).net)), std::to_string(drivers) + " drivers"}};
      q = drv;
      if (d.pin(q).cell == kInvalidId || kind(d.pin(q).cell) != "BUF") break;
      for (Id r : d.cell_pins(d.pin(q).cell))
        if (d.pin(r).dir == PinDir::Input) q = r;
    }
    f[name(p)] = name(q);
  }
  for (std::size_t i = 0; i < d.num_cells(); ++i)
    if (!d.cells()[i].removed && kind(static_cast<Id>(i)) != "BUF") f[std::string(d.cell_name(static_cast<Id>(i)))] = kind(static_cast<Id>(i));
  return f;
}

/// Everything an optimization can change.
std::string picture(const Design& d) {
  std::string s;
  for (std::size_t i = 0; i < d.num_cells(); ++i) {
    const Cell& c = d.cells()[i];
    if (!c.removed) s += std::format("{} {} {} {} {}\n", d.cell_name(static_cast<Id>(i)), d.cell_master(static_cast<Id>(i)), c.loc.x, c.loc.y, c.width);
  }
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    const Net& x = d.nets()[n];
    if (x.removed) continue;
    s += std::format("{} {} {}:", d.net_name(static_cast<Id>(n)), int{x.min_layer}, int{x.max_layer});
    for (Id p : d.net_pins(static_cast<Id>(n))) s += std::format(" {}", p);
    s += '\n';
  }
  return s;
}

double cell_area(const Design& d) {
  double a = 0;
  for (const Cell& c : d.cells())
    if (!c.removed) a += static_cast<double>(c.width) * static_cast<double>(c.height) * 1e-6;
  return a;
}

struct Bench {
  Design d;
  FlowEngines eng;
  explicit Bench(int period, int cells = 1500, unsigned seed = 1) : d(logic(cells, seed)) { eng.timing = timing(period); }
  OptResult run(const std::vector<std::string>& steps, OptOptions o = {}) {
    o.steps = steps;
    return optimize_design(d, eng, o, {});
  }
  /// The timing of the engine that followed all changes is that of a new one.
  bool timing_is_right() {
    StaEngine* a = eng.sta(d);
    a->update(d);
    FlowEngines fresh;
    fresh.timing = eng.timing;
    fresh.timing.routed_wires = false;
    eng.timing.routed_wires = false;
    StaEngine *c = eng.sta(d), *b = fresh.sta(d);
    c->update(d);
    b->update(d);
    eng.timing.routed_wires = true;
    const TimingSummary x = c->summary(true), y = b->summary(true);
    if (eng.timing.hold && !(std::abs(x.tns - y.tns) < 1e-3 * (1 + std::abs(y.tns)) && std::abs(x.worst_slack - y.worst_slack) < 1e-2)) return false;
    return std::abs(c->tns() - b->tns()) < 1e-3 * (1 + std::abs(b->tns())) && std::abs(c->wns() - b->wns()) < 1e-2;
  }
};

// ----------------------------------------------------------------------------

bool same_times(const Design& d, const StaEngine& a, const StaEngine& b) {
  for (std::size_t p = 0; p < d.num_pins(); ++p) {
    const double x = a.pin_slack(static_cast<Id>(p)), y = b.pin_slack(static_cast<Id>(p));
    if (!(x == y || (std::isnan(x) && std::isnan(y)))) return false;
  }
  return true;
}

/// Swaps, new buffers and layer ranges: the engine that follows them agrees with one that starts anew.
void test_changes_against_new_engine() {
  Bench b(300);
  b.d.set_tracking(true);
  b.d.flush();
  b.eng.attach_timing(b.d);
  StaEngine* sta = b.eng.sta(b.d);
  sta->update(b.d);
  const auto fresh = [&] {
    FlowEngines e;
    e.timing = b.eng.timing;
    StaEngine* f = e.sta(b.d);
    f->update(b.d);
    return same_times(b.d, *sta, *f);
  };
  CHECK(fresh());
  std::mt19937 rng(3);
  for (int round = 0; round < 12; ++round) {
    std::optional<Transaction> undo;
    if (round % 4 == 3) undo.emplace(b.d);
    for (int i = 0; i < (round % 2 ? 200 : 3); ++i) {
      const Id c = static_cast<Id>(rng() % b.d.num_cells());
      if (b.d.cell(c).removed) continue;
      const auto family = sta->model()->alternatives(b.d.cell_master_ids()[static_cast<std::size_t>(c)]);
      CHECK(family.size() == 4);
      b.d.swap_master(c, family[rng() % family.size()]);
      if (i % 10 == 0) b.d.set_net_layers(static_cast<Id>(rng() % b.d.num_nets()), 4, 5);
    }
    b.d.flush();
    sta->update(b.d);
    CHECK(fresh());
    if (undo) {
      undo->rollback();
      b.d.flush();
      sta->update(b.d);
      CHECK(fresh());
    }
  }
}

/// What the model says about the design as it is, and about another size, is what the engine finds.
void model_is_right(bool hold) {
  Bench b(300);
  if (hold) b.eng.timing = hold_timing(300, 60);
  b.d.set_tracking(true);
  b.d.flush();
  StaEngine* sta = b.eng.sta(b.d);
  sta->update(b.d);
  const auto predict = [&](Id net, Id master, double& worst) {
    const TimingModel& m = hold ? *sta->model()->hold() : *sta->model();
    std::vector<TimingModel::NetPin> at{{pin_location(b.d, m.driver(net)), {}}};
    std::vector<Id> pins;
    for (Id p : b.d.net_pins(net))
      if (p != m.driver(net)) pins.push_back(p), at.push_back({pin_location(b.d, p), m.pin_cap(p)});
    TimingModel::Wires w;
    m.wires(at, m.wire_class(), w);
    Signal drv, s;
    if (!m.drive(m.driver(net), master, {}, w.load, drv)) return false;
    worst = 1e30;
    for (std::size_t i = 0; i < pins.size(); ++i) {
      m.at_sink(drv, &w.tau[i * 2], s);
      worst = std::min(worst, static_cast<double>(m.slack(pins[i], s)));
    }
    return true;
  };
  int checked = 0;
  for (std::size_t n = 0; n < b.d.num_nets(); ++n) {
    double w = 0;
    const Id net = static_cast<Id>(n);
    if (sta->model()->driver(net) == kInvalidId || b.d.net_pins(net).size() < 2 || !predict(net, kInvalidId, w)) continue;
    if (!std::isfinite(sta->net_slack(net, hold)) || w > 1e20) continue;
    ++checked;
    if (std::abs(w - sta->net_slack(net, hold)) > 0.02) CHECK(false && "net as it is");
  }
  CHECK(checked > 500);
  // An AND has the same input capacitance in all sizes: only its output changes.
  int ands = 0;
  for (Id c = 0; c < static_cast<Id>(b.d.num_cells()) && ands < 40; ++c) {
    if (b.d.cell(c).removed || b.d.cell_master(c) != "ANDx1") continue;
    Id net = kInvalidId;
    for (Id p : b.d.cell_pins(c))
      if (b.d.pin(p).dir == PinDir::Output) net = b.d.pin(p).net;
    if (b.d.net_pins(net).size() < 2) continue;
    const Id big = sta->model()->alternatives(b.d.cell_master_ids()[static_cast<std::size_t>(c)]).back();
    CHECK(b.d.master_names().name(big) == "ANDx8");
    double before = 0;
    // With the pins where they are after the swap.
    Transaction undo(b.d);
    b.d.swap_master(c, big);
    b.d.flush();
    sta->update(b.d);
    if (!predict(net, kInvalidId, before)) continue;
    const double after = sta->net_slack(net, hold);
    if (!std::isfinite(after)) continue;
    ++ands;
    CHECK(std::abs(before - after) < 0.05);
    undo.rollback();
    b.d.flush();
    sta->update(b.d);
    double say = 0;
    CHECK(predict(net, big, say) && std::abs(say - after) < 2.0);  // the wires on its pins moved a little
  }
  CHECK(ands >= 10);
}
void test_model_is_right() {
  model_is_right(false);
  model_is_right(true);
  Bench b(300);
  b.eng.sta(b.d)->update(b.d);
  CHECK(b.eng.sta(b.d)->model()->hold() == nullptr);  // no hold checks asked for
}

void test_each_alone() {
  for (const char* step : {"size_up", "buffer", "assign_layers"}) {
    Bench b(300);
    const auto logic = function_of(b.d);
    const OptResult r = b.run({step});
    CHECK(r.ran && r.steps.size() == 1);
    CHECK(r.before.violations > 50);
    CHECK(r.steps[0].changes > 0);
    CHECK(r.after.tns >= r.before.tns);
    if (std::strcmp(step, "assign_layers") != 0) CHECK(r.after.tns > 0.8 * r.before.tns);
    CHECK(function_of(b.d) == logic);
    CHECK(b.timing_is_right());
    std::fprintf(stderr, "  %-14s %4zu changes: worst slack %.1f -> %.1f ps, TNS %.0f -> %.0f ps\n", step, r.steps[0].changes, r.before.worst_slack, r.after.worst_slack,
                 r.before.tns, r.after.tns);
  }
  for (const char* step : {"size_down", "remove_buffers"}) {
    Bench b(300);
    const auto logic = function_of(b.d);
    const double area = cell_area(b.d);
    const OptResult r = b.run({step});
    CHECK(r.steps[0].changes > 20);
    CHECK(r.after.tns >= r.before.tns - 0.1 && r.after.worst_slack >= r.before.worst_slack - 0.1);
    CHECK(cell_area(b.d) < area && std::abs(cell_area(b.d) - area - r.area) < 1e-3);
    CHECK(function_of(b.d) == logic);
    CHECK(b.timing_is_right());
  }
}

/// Each has one that takes back what it did when there is no need for it.
void test_counterparts() {
  Bench b(300);
  const auto logic = function_of(b.d);
  b.run({"size_up", "buffer"});
  std::size_t given = 0;
  for (std::size_t n = 0; n < b.d.num_nets(); n += 5)
    if (!b.d.nets()[n].removed) b.d.set_net_layers(static_cast<Id>(n), 4, 5, LayersBy::Hermes), ++given;
  b.d.flush();
  const double area = cell_area(b.d);
  b.eng.timing = timing(100000);  // now a slow clock
  OptOptions o;
  o.rounds = 100;
  const OptResult r = b.run({"release_layers", "remove_buffers", "size_down"}, o);
  std::size_t left = 0, big = 0, buffers = 0, cells = 0;
  for (std::size_t n = 0; n < b.d.num_nets(); ++n) left += !b.d.nets()[n].removed && b.d.nets()[n].has_layers();
  for (std::size_t c = 0; c < b.d.num_cells(); ++c)
    if (!b.d.cells()[c].removed) {
      const std::string m(b.d.cell_master(static_cast<Id>(c)));
      ++cells, buffers += m.starts_with("BUF");
      // Those behind which nothing has a constraint stay as they are.
      for (Id p : b.d.cell_pins(static_cast<Id>(c)))
        if (b.d.pin(p).dir == PinDir::Output) big += m.back() != '1' && std::isfinite(b.eng.sta(b.d)->net_slack(b.d.pin(p).net));
    }
  std::fprintf(stderr, "  slow clock: %zu of %zu layer ranges left, %zu buffers of %zu cells left, %zu not of the smallest size, area %.0f -> %.0f\n", left, given, buffers, cells, big,
               area, cell_area(b.d));
  CHECK(r.after.violations == 0);
  CHECK(left * 10 < given && buffers * 20 < cells && big * 5 < cells);
  CHECK(function_of(b.d) == logic);
}

void test_any_order() {
  const std::vector<std::string> all{"assign_layers", "size_up", "buffer", "remove_buffers", "size_down", "release_layers", "place", "route", "timing"};
  for (unsigned seed = 1; seed <= 4; ++seed) {
    Bench b(seed % 2 ? 300 : 120, 800, seed);
    const auto logic = function_of(b.d);
    std::mt19937 rng(seed);
    std::vector<std::string> steps;
    for (int i = 0; i < 9; ++i) steps.push_back(all[rng() % all.size()]);
    steps.push_back("place");
    steps.push_back("route");
    const OptResult r = b.run(steps);
    CHECK(r.ran && r.steps.size() == steps.size());
    CHECK(function_of(b.d) == logic);
    CHECK(b.timing_is_right());
    std::string why;
    CHECK(check_legal(b.d, 1000, &why));
    if (!why.empty()) std::fprintf(stderr, "  %s\n", why.c_str());
    for (Id n = 0; n < static_cast<Id>(b.d.num_nets()); ++n)
      if (!b.d.net(n).removed && b.d.net_pins(n).size() > 1 && !b.eng.router.route_is_current(b.d, n)) {
        CHECK(false && "every net has its route");
        break;
      }
  }
}

void test_place_and_route_per_batch() {
  Bench b(300);
  const auto logic = function_of(b.d);
  OptOptions o;
  o.place = "batch";
  o.route = "batch";
  int steps = 0, routes = 0;
  const OptResult r = b.run({"size_up", "buffer"}, o);
  std::string why;
  CHECK(check_legal(b.d, 1000, &why));
  CHECK(r.after.tns > r.before.tns && function_of(b.d) == logic);
  // The hooks: called after each step, or after each batch.
  Bench c(300, 600);
  OptHooks h;
  h.timing = [&] { return c.eng.sta(c.d); };
  h.route = [&] { ++routes; };
  h.on_step = [&](const OptStepReport&) { ++steps; };
  OptOptions p;
  p.steps = {"size_up", "size_down"};
  p.route = "step";
  optimize(c.d, p, h);
  CHECK(steps == 4 && routes == 2);
}

void test_threads() {
  std::string first;
  for (int t : {1, 3, 8}) {
    par::set_num_threads(t);
    Bench b(120, 1000);
    b.run({"assign_layers", "size_up", "buffer", "place", "route", "size_up", "remove_buffers", "size_down", "place"});
    if (t == 1) first = picture(b.d);
    else CHECK(picture(b.d) == first);
  }
  par::set_num_threads(0);
}

/// The higher the price of wire, the less of it buffers add.
void test_wire_price() {
  double last = 1e30;
  for (const double price : {0.0, 1.0, 1000.0}) {
    Bench b(300);
    OptOptions o;
    o.wire_price = price;
    const OptResult r = b.run({"buffer"}, o);
    CHECK(r.steps[0].wire <= last);
    if (price == 0.0) CHECK(r.steps[0].wire > 0);
    if (price == 1000.0) CHECK(r.steps[0].wire <= 0);
    last = r.steps[0].wire;
  }
}

void test_undo() {
  Bench b(300);
  b.d.set_tracking(true);
  b.d.flush();
  const std::string before = picture(b.d);
  Transaction undo(b.d);
  b.run({"assign_layers", "size_up", "buffer", "remove_buffers", "size_down", "place"});
  CHECK(picture(b.d) != before);
  undo.rollback();
  CHECK(picture(b.d) == before);
}

void test_limits() {
  Bench b(120);
  OptOptions o;
  o.dont_use = {"*x8", "BUFx4"};
  o.max_growth = 0.2;
  for (Id c = 0; c < static_cast<Id>(b.d.num_cells()); c += 2)
    if (!b.d.cell(c).removed) b.d.set_fixed(c, true);
  std::vector<std::string> was;
  for (std::size_t c = 0; c < b.d.num_cells(); ++c) was.emplace_back(b.d.cell_master(static_cast<Id>(c)));
  const double area = cell_area(b.d);
  const OptResult r = b.run({"size_up", "buffer", "size_down"}, o);
  CHECK(r.steps[0].changes > 0 && r.steps[1].changes > 0);
  CHECK(cell_area(b.d) <= 1.2 * area + 1e-6);
  for (std::size_t c = 0; c < b.d.num_cells(); ++c) {
    const std::string m(b.d.cell_master(static_cast<Id>(c)));
    if (c < was.size() && b.d.cells()[c].fixed) CHECK(m == was[c]);
    if (c >= was.size() || m != was[c]) CHECK(!m.ends_with("x8") && m != "BUFx4");
  }
}

/// assign_layers takes no layers that are full of clocks and nets with layers.
/// All other nets make way.
void test_layers_need_room() {
  Bench b(120);
  const auto count = [&](float use, bool others = false) {
    OptOptions o;
    o.steps = {"assign_layers"};
    OptHooks h;
    h.timing = [&] { return b.eng.sta(b.d); };
    global_route_design(b.d, b.eng);
    h.usage = [&] {
      auto u = std::make_shared<RouteUsage3D>(b.eng.router.route_usage(b.d));
      for (std::size_t l = 0; l < u->demand.size(); ++l)
        for (std::size_t k = 0; k < u->demand[l].size(); ++k) u->demand[l][k] = use * u->capacity[l][k];
      if (!others) u->first = u->demand;
      return u;
    };
    Transaction undo(b.d);
    return optimize(b.d, o, h).steps[0];
  };
  const OptStepReport full = count(0.95f);
  CHECK(full.changes == 0);
  CHECK(count(0.0f).changes > 0);
  CHECK(count(0.95f, true).changes > 0);
  CHECK(full.note.find("no room") != std::string::npos);
}

/// Nets with fixed wires get no buffers and no layers; the same design without fixed wires gets both.
void test_fixed_wires_stay() {
  for (const bool fixed : {false, true}) {
    Bench b(300);
    global_route_design(b.d, b.eng, RouteMode::Full, nullptr);
    WireStatusRequest q;
    q.all = true;
    if (fixed) q.set = WireStatus::Fixed;
    wire_status_design(b.d, b.eng, q);
    const std::size_t nets = b.d.num_nets();
    const OptResult r = b.run({"buffer", "assign_layers"});
    CHECK(r.ran);
    CHECK((r.buffers_added == 0) == fixed);
    CHECK((r.nets_on_layers == 0) == fixed);
    CHECK((b.d.num_nets() == nets) == fixed);
  }
}

/// Layers from the user stay, whatever the steps do; new nets behind buffers get them, too.
void test_user_layers_stay() {
  Bench b(300);
  std::vector<Id> user;
  for (std::size_t n = 0; n < b.d.num_nets(); n += 3)
    if (!b.d.nets()[n].removed) b.d.set_net_layers(static_cast<Id>(n), 2, 3), user.push_back(static_cast<Id>(n));
  b.d.flush();
  const auto stay = [&] {
    return std::all_of(user.begin(), user.end(), [&](Id n) {
      const Net& x = b.d.nets()[static_cast<std::size_t>(n)];
      return !x.removed && x.min_layer == 2 && x.max_layer == 3 && x.user_layers();
    });
  };
  const auto count = [&](bool from_user) {
    std::size_t k = 0;
    for (const Net& x : b.d.nets()) k += !x.removed && x.has_layers() && x.user_layers() == from_user;
    return k;
  };
  b.run({"buffer", "assign_layers", "size_up"});
  CHECK(stay());
  std::fprintf(stderr, "  %zu nets with layers from the user, %zu with buffers behind; %zu from assign_layers\n", user.size(), count(true), count(false));
  CHECK(count(true) > user.size() && count(false) > 0);
  b.eng.timing = timing(100000);
  OptOptions o;
  o.rounds = 100;
  b.run({"release_layers", "remove_buffers", "size_down"}, o);
  std::fprintf(stderr, "  slow clock: %zu from the user, %zu from assign_layers\n", count(true), count(false));
  std::size_t kept = 0;
  for (Id n : user) kept += !b.d.nets()[static_cast<std::size_t>(n)].removed;
  CHECK(kept > 0 && std::all_of(user.begin(), user.end(), [&](Id n) {
    const Net& x = b.d.nets()[static_cast<std::size_t>(n)];
    return x.removed || (x.min_layer == 2 && x.max_layer == 3 && x.user_layers());
  }));
  CHECK(count(false) * 10 < b.d.num_nets());
}

/// Straight wires given by hand.
class HandWires final : public WireSource {
 public:
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  bool net_wires(const Design&, Id, std::vector<WireSegment>& wires, std::vector<ViaShape>& vias) const override {
    wires = w, vias = v;
    return !w.empty();
  }
  std::string_view layer_name(int l) const override {
    static const std::array<std::string, 6> names{"M1", "M2", "M3", "M4", "M5", "M6"};
    return l >= 0 && l < 6 ? std::string_view(names[static_cast<std::size_t>(l)]) : std::string_view();
  }
};

/// Driver at x = 0, on M5 (horizontal) to 40 um, 30 um on M3, on M5 to a sink
/// at 100 um; another sink on a branch at 20 um.
void test_layer_adherence() {
  Bench b(300);
  Design& d = b.d;
  const auto layers = d.routing_layers();
  CHECK(layers.size() == 6 && layers[4].dir == LayerDir::Horizontal && layers[2].dir == LayerDir::Horizontal);
  Id net = kInvalidId;
  StaEngine* sta = b.eng.sta(d);
  sta->update(d);
  for (std::size_t n = 0; n < d.num_nets() && net == kInvalidId; ++n)
    if (const Id p = sta->model()->driver(static_cast<Id>(n)); p != kInvalidId && d.pin(p).cell != kInvalidId && d.net_pins(static_cast<Id>(n)).size() == 3) net = static_cast<Id>(n);
  CHECK(net != kInvalidId);
  const Id from = sta->model()->driver(net);
  std::vector<Id> sinks;
  for (Id p : d.net_pins(net))
    if (p != from) sinks.push_back(p);
  std::sort(sinks.begin(), sinks.end());
  const auto put = [&](Id pin, Dbu x) {
    const Id c = d.pin(pin).cell;
    const Point at = pin_location(d, pin);
    d.move_cell(c, {d.cell(c).loc.x + x - at.x, d.cell(c).loc.y + 5000 - at.y});
  };
  // Both sinks on other cells than the driver, or there is nothing to test.
  std::set<Id> cells{d.pin(from).cell, d.pin(sinks[0]).cell, d.pin(sinks[1]).cell};
  CHECK(cells.size() == 3 && !cells.contains(kInvalidId));
  if (g_failures) return;
  const Dbu um = 1000;
  put(from, 0), put(sinks[0], 100 * um), put(sinks[1], 20 * um);
  HandWires w;
  const auto wire = [&](Dbu x0, Dbu x1, int l) { w.w.push_back({{x0 * um, 5000}, {x1 * um, 5000}, l, 100}); };
  const auto via = [&](Dbu x, int l0, int l1) { w.v.push_back({{x * um, 5000}, l0, l1}); };
  wire(0, 40, 4), wire(40, 70, 2), wire(70, 100, 4);
  via(20, 3, 4), via(40, 2, 4), via(70, 2, 4);
  NetAdherence a;
  CHECK(!LayerAdherence(d, w, nullptr, 0).measure(net, a));  // no layers
  d.set_net_layers(net, 4, 5);
  d.flush();
  sta->update(d);
  const auto near = [](double x, double y) { return std::abs(x - y) < 1e-6 * (1 + std::abs(y)); };
  CHECK(LayerAdherence(d, w, nullptr, 2.0).measure(net, a));
  CHECK(a.user && !a.timed && near(a.length, 100) && near(a.kept, 70) && near(a.lost, 30) && near(a.access(), 0));
  CHECK(near(a.from_driver, 40) && near(a.first_loss, 40) && near(a.share(), 0.7) && near(a.driver_share(), 0.4));
  CHECK(a.paths.size() == 2 && a.worst == 0);
  CHECK(near(a.paths[0].length, 100) && near(a.paths[0].lost, 30) && near(a.paths[0].first_loss, 40) && near(a.paths[0].direct, 100));
  CHECK(near(a.paths[1].length, 20) && a.paths[1].lost == 0 && a.paths[1].share() == 1.0 && a.paths[1].first_loss == NetAdherence::kNever);
  // Close to a pin it is access: up to 45 um from the driver, 25 um from the sink at 20 and 45 from the one at 100.
  CHECK(LayerAdherence(d, w, nullptr, 45.0).measure(net, a));
  CHECK(near(a.lost, 0) && near(a.access(), 30));
  CHECK(LayerAdherence(d, w, nullptr, 35.0).measure(net, a));  // reaches 55 and 65
  CHECK(near(a.lost, 10) && near(a.first_loss, 55));
  // The delay by hand: 30 um on the other layer, seen by the driver and by what is behind.
  CHECK(LayerAdherence(d, w, sta, 2.0).measure(net, a));
  const TimingModel& m = *sta->model();
  const auto lost = m.wire_class(2, 2), kept = m.wire_class(4, 4);
  const double drive = m.drive_resistance(d.cell_master_ids()[static_cast<std::size_t>(d.pin(from).cell)]);
  const auto cap = m.pin_cap(sinks[0]);
  const double behind = 30 * kept.cap + 0.5 * (cap[0] + cap[1]), more = 30 * (lost.cap - kept.cap);
  // Vias carry the more load, too, those down to M3.
  const double cut = m.wire_class(4, 4).pin_res - m.wire_class(2, 2).pin_res;
  const double wires = drive * more + 40 * kept.res * more + 30 * lost.res * (behind + 15 * lost.cap) - 30 * kept.res * (behind + 15 * kept.cap) + cut * more;
  std::fprintf(stderr, "  delay lost %.3f ps, by hand %.3f\n", a.paths[0].delay_lost, 0.69 * wires);
  CHECK(a.timed && lost.res > kept.res && std::abs(a.paths[0].delay_lost - 0.69 * wires) < 1e-3 * wires);
  CHECK(std::abs(a.paths[1].delay_lost - 0.69 * more * (drive + 20 * kept.res)) < 1e-3);
  CHECK(layer_adherence_text(d, a).find("70.0% kept, 40.0% from the driver") != std::string::npos);
  const LayerAdherenceReport r = layer_adherence(d, LayerAdherence(d, w, sta, 2.0));
  CHECK(r.groups.size() == 1 && r.nets.size() == 1 && r.groups[0].user && r.groups[0].below_90 == 1 && r.groups[0].below_50 == 0);
  // One horizontal layer: vertical wire has nowhere to go and is no loss.
  w.w.push_back({{20 * um, 5000}, {20 * um, 5000 + 10 * um}, 3, 100});
  d.set_net_layers(net, 4, 4);
  CHECK(LayerAdherence(d, w, nullptr, 0.0).measure(net, a));
  CHECK(near(a.length, 110) && near(a.lost, 30) && near(a.access(), 10));
}

/// Nets whose routes do not keep to their layers lose them if they fail, for good, unless they are the user's.
void test_layers_given_up() {
  Bench b(120);
  std::vector<Id> nets;
  global_route_design(b.d, b.eng);
  for (std::size_t n = 0; n < b.d.num_nets(); ++n)
    if (!b.d.nets()[n].removed && b.eng.router.net_edges(static_cast<Id>(n)).size() >= 4) nets.push_back(static_cast<Id>(n));
  for (std::size_t i = 0; i < nets.size(); ++i) b.d.set_net_layers(nets[i], 4, 5, i % 4 ? LayersBy::Hermes : LayersBy::User);
  b.d.flush();
  global_route_design(b.d, b.eng);
  // Wires two layers lower than the net has to be: none is kept.
  class Low final : public WireSource {
   public:
    const FlowEngines& e;
    explicit Low(const FlowEngines& x) : e(x) {}
    bool net_wires(const Design& d, Id n, std::vector<WireSegment>& w, std::vector<ViaShape>& v) const override {
      if (!e.router.route_is_current(d, n)) return false;
      e.router.net_shapes(d, n, w, &v);
      for (WireSegment& x : w) x.layer = x.layer >= 4 ? x.layer - 2 : x.layer;
      for (ViaShape& x : v) x.to = std::max(x.from + 1, std::min(x.to, 3));
      return !w.empty();
    }
    std::string_view layer_name(int l) const override { return HandWires().layer_name(l); }
  } low(b.eng);
  const auto run = [&](const char* step, double keep) {
    OptOptions o;
    o.steps = {step};
    o.keep_adherence = keep;
    OptHooks h;
    h.timing = [&] {
      StaEngine* s = b.eng.sta(b.d);
      s->set_wires(&low);
      return s;
    };
    h.adherence = [&] { return std::make_shared<LayerAdherence>(b.d, low, b.eng.sta(b.d), 0.0); };
    h.usage = [&] { return std::make_shared<RouteUsage3D>(b.eng.router.route_usage(b.d)); };
    return optimize(b.d, o, h).steps[0];
  };
  const auto given_up = [&] {
    std::size_t k = 0;
    for (const Net& x : b.d.nets()) k += x.layers_by == LayersBy::GivenUp;
    return k;
  };
  run("release_layers", 0.0);
  CHECK(given_up() == 0);
  const OptStepReport r = run("release_layers", 0.9);
  std::fprintf(stderr, "  %zu nets with layers, %zu given up\n", nets.size(), given_up());
  CHECK(given_up() > 0 && r.after.tns >= r.before.tns - 1.0);
  for (std::size_t i = 0; i < nets.size(); i += 4) CHECK(b.d.net(nets[i]).user_layers());
  const std::size_t k = given_up();
  run("assign_layers", 0.9);
  CHECK(given_up() == k);  // they do not get layers again
}

std::size_t count_cells(const Design& d, std::string_view start) {
  std::size_t k = 0;
  for (std::size_t i = 0; i < d.num_cells(); ++i) k += !d.cells()[i].removed && d.cell_name(static_cast<Id>(i)).starts_with(start);
  return k;
}

/// Every failing endpoint counts once in all: what is at the starts of the paths adds up to their number.
void test_endpoints_behind() {
  for (const bool hold : {false, true}) {
    Bench b(hold ? 300 : 120);
    b.eng.timing = hold_timing(hold ? 300 : 120, 60);
    StaEngine* sta = b.eng.sta(b.d);
    sta->update(b.d);
    const TimingModel& m = hold ? *sta->model()->hold() : *sta->model();
    std::vector<float> w;
    m.endpoints_behind(0.0, w);
    CHECK(w.size() == b.d.num_pins());
    double starts = 0;
    for (std::size_t n = 0; n < b.d.num_nets(); ++n) {
      const Id p = m.driver(static_cast<Id>(n));
      if (p == kInvalidId) continue;
      double sinks = 0;
      for (Id q : b.d.net_pins(static_cast<Id>(n))) {
        if (q != p) sinks += w[static_cast<std::size_t>(q)];
        if (w[static_cast<std::size_t>(q)] > 0) CHECK(sta->pin_slack(q, hold) < 1e-3);
      }
      CHECK(std::abs(sinks - w[static_cast<std::size_t>(p)]) < 1e-3 * (1 + sinks));
      const Id c = b.d.pin(p).cell;
      if (c == kInvalidId || b.d.cell_master(c).starts_with("FF")) starts += sinks;
    }
    const auto fail = static_cast<double>(sta->summary(hold).violations);
    std::fprintf(stderr, "  %s: %.0f endpoints fail, %.2f at the starts\n", hold ? "hold" : "setup", fail, starts);
    CHECK(fail > 20 && std::abs(starts - fail) < 0.01 * fail);
  }
}

void test_fix_hold() {
  for (const int period : {100000, 300}) {
    Bench b(period);
    b.eng.timing = hold_timing(period, 60);
    const auto logic = function_of(b.d);
    OptOptions o;
    o.max_growth = 1.0;
    const OptResult r = b.run({"fix_hold", "place"}, o);
    const OptStepReport& s = r.steps[0];
    std::fprintf(stderr, "  period %d: %zu changes, %zu delays, hold %.1f -> %.1f ps, %zu -> %zu fail; setup %.1f -> %.1f ps, TNS %.0f -> %.0f\n", period, s.changes,
                 count_cells(b.d, "opt_hold_"), s.hold_before.worst_slack, s.hold_after.worst_slack, s.hold_before.violations, s.hold_after.violations, s.before.worst_slack,
                 s.after.worst_slack, s.before.tns, s.after.tns);
    CHECK(s.hold_before.violations > 50 && s.changes > 0 && count_cells(b.d, "opt_hold_") == r.buffers_added);
    CHECK(s.after.tns >= s.before.tns - 0.1 && s.after.worst_slack >= std::min(s.before.worst_slack, o.target_slack) - 0.1);
    if (period == 100000) CHECK(s.hold_after.violations == 0);
    else CHECK(s.hold_after.tns > 0.5 * s.hold_before.tns);
    CHECK(function_of(b.d) == logic);
    CHECK(b.timing_is_right());
    std::string why;
    CHECK(check_legal(b.d, 1000, &why));
  }
  // Without hold checks it does nothing, and says why.
  Bench b(300);
  const std::string before = picture(b.d);
  const OptResult r = b.run({"fix_hold", "release_hold"});
  CHECK(r.ran && r.steps[0].changes == 0 && r.steps[0].note.find("sta.user.hold") != std::string::npos && r.steps[1].note == r.steps[0].note);
  CHECK(picture(b.d) == before);
}

/// The delays go when hold does not need them, and only then. What saves area keeps hold.
void test_release_hold() {
  Bench b(100000);
  b.eng.timing = hold_timing(100000, 60);
  const auto logic = function_of(b.d);
  OptOptions o;
  o.max_growth = 1.0;
  o.rounds = 100;
  CHECK(b.run({"fix_hold"}, o).hold_after.violations == 0);
  const std::size_t all = count_cells(b.d, "opt_hold_");
  const OptResult keep = b.run({"release_hold", "remove_buffers", "size_down"}, o);
  CHECK(keep.hold_after.violations == 0);
  CHECK(count_cells(b.d, "opt_hold_") * 2 > all);
  const std::size_t needed = count_cells(b.d, "opt_hold_");
  // Nobody looks at hold: they stay.
  b.eng.timing = timing(100000);
  b.run({"remove_buffers"}, o);
  CHECK(count_cells(b.d, "opt_hold_") == needed);
  // Nothing more to wait for: they go, and only they.
  b.eng.timing = hold_timing(100000, 0);
  const std::size_t cells = count_cells(b.d, "");
  b.run({"release_hold"}, o);
  const std::size_t left = count_cells(b.d, "opt_hold_");
  std::fprintf(stderr, "  %zu delays, %zu needed, %zu left without the need\n", all, needed, left);
  CHECK(left * 20 < needed && cells - count_cells(b.d, "") == needed - left);
  CHECK(function_of(b.d) == logic);
  CHECK(b.timing_is_right());
}

/// Hold steps between all others, in any order.
void test_hold_in_any_order() {
  const std::vector<std::string> all{"assign_layers", "size_up", "buffer", "remove_buffers", "size_down", "release_layers", "fix_hold", "release_hold", "place", "route"};
  for (unsigned seed = 1; seed <= 4; ++seed) {
    Bench b(seed % 2 ? 300 : 120, 800, seed);
    b.eng.timing = hold_timing(seed % 2 ? 300 : 120, 60);
    const auto logic = function_of(b.d);
    std::mt19937 rng(seed);
    std::vector<std::string> steps{"fix_hold"};
    for (int i = 0; i < 9; ++i) steps.push_back(all[rng() % all.size()]);
    steps.insert(steps.end(), {"fix_hold", "place", "route"});
    const OptResult r = b.run(steps);
    for (const OptStepReport& s : r.steps)
      if (s.name == "remove_buffers" || s.name == "size_down" || s.name == "release_hold") CHECK(s.hold_after.tns >= s.hold_before.tns - 0.05 * std::abs(s.hold_before.tns) - 0.5);
    CHECK(function_of(b.d) == logic);
    CHECK(b.timing_is_right());
    std::string why;
    CHECK(check_legal(b.d, 1000, &why));
  }
}

void test_hold_threads_and_undo() {
  std::string first;
  for (int t : {1, 3, 8}) {
    par::set_num_threads(t);
    Bench b(300, 1000);
    b.eng.timing = hold_timing(300, 60);
    b.d.set_tracking(true);
    b.d.flush();
    const std::string before = picture(b.d);
    Transaction undo(b.d);
    b.run({"size_up", "fix_hold", "place", "remove_buffers", "size_down", "fix_hold", "release_hold", "place"});
    if (t == 1) first = picture(b.d);
    else CHECK(picture(b.d) == first);
    CHECK(picture(b.d) != before);
    undo.rollback();
    CHECK(picture(b.d) == before);
  }
  par::set_num_threads(0);
}

class Mark final : public OptOperation {
 public:
  bool for_timing() const override { return false; }
  bool targets_nets() const override { return true; }
  std::vector<Id> targets(const OptContext&) const override { return {0, 1, 2}; }
  bool evaluate(const OptContext& c, Id n, OptChange& x) const override {
    x.score = 1;
    x.nets = {n};
    return !c.design.net(n).has_layers();
  }
  void apply(OptContext& c, const OptChange& x) override { c.design.set_net_layers(x.target, 1, -1); }
};

void test_plug_in_and_errors() {
  register_opt_operation("mark", "a test", [] { return std::make_unique<Mark>(); });
  Bench b(100000, 300);
  CHECK(b.run({"mark"}).steps[0].changes == 3);
  CHECK(opt_operations().size() == 9);
  CHECK(throws([&] { b.run({"size_sideways"}); }, "there are size_up"));
  OptOptions o;
  o.route = "always";
  CHECK(throws([&] { b.run({"size_up"}, o); }, "never, step or batch"));
  b.eng.timing.engine = "wire";
  const OptResult r = b.run({"size_up"});
  CHECK(!r.ran && r.why_not.find("graph") != std::string::npos);
  b.eng.timing.engine = "none";
  CHECK(!b.run({"size_up"}).ran);
  Design plain("p");
  plain.set_die({0, 0, 1000, 1000});
  FlowEngines eng;
  CHECK(optimize_design(plain, eng, {}, {}).why_not.find("LEF") != std::string::npos);
}

void test_in_the_flow() {
  Design d = logic(1200, 5);
  const auto was = function_of(d);
  FlowOptions f;
  f.timing = timing(300);
  f.run_detailed_route = f.report_qor = false;
  Design e = d;
  const FlowReport without = run_flow(e, f);
  f.run_optimization = true;
  const FlowReport with = run_flow(d, f);
  CHECK(with.optimization.ran && !without.optimization.ran);
  CHECK(with.final_tns_ps > without.final_tns_ps || without.final_tns_ps == 0);
  CHECK(function_of(d) == was);
  std::string why;
  CHECK(check_legal(d, 1000, &why));
  CHECK(flow_options_json(f).find("size_up") != std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  struct {
    const char* name;
    void (*fn)();
  } tests[] = {
      {"changes_against_new_engine", test_changes_against_new_engine},
      {"model_is_right", test_model_is_right},
      {"each_alone", test_each_alone},
      {"counterparts", test_counterparts},
      {"any_order", test_any_order},
      {"place_and_route_per_batch", test_place_and_route_per_batch},
      {"threads", test_threads},
      {"wire_price", test_wire_price},
      {"undo", test_undo},
      {"limits", test_limits},
      {"layers_need_room", test_layers_need_room},
      {"fixed_wires_stay", test_fixed_wires_stay},
      {"user_layers_stay", test_user_layers_stay},
      {"layer_adherence", test_layer_adherence},
      {"layers_given_up", test_layers_given_up},
      {"endpoints_behind", test_endpoints_behind},
      {"fix_hold", test_fix_hold},
      {"release_hold", test_release_hold},
      {"hold_in_any_order", test_hold_in_any_order},
      {"hold_threads_and_undo", test_hold_threads_and_undo},
      {"plug_in_and_errors", test_plug_in_and_errors},
      {"in_the_flow", test_in_the_flow},
  };
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (const auto& t : tests) {
    if (only && std::string_view(t.name).find(only) == std::string_view::npos) continue;
    const int before = g_failures;
    const auto t0 = std::chrono::steady_clock::now();
    try {
      t.fn();
    } catch (const std::exception& e) {
      std::fprintf(stderr, "  FAIL: %s\n", e.what());
      ++g_failures;
    }
    std::fprintf(stderr, "%s %s (%.2f s)\n", g_failures == before ? "ok  " : "FAIL", t.name,
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }
  std::filesystem::remove_all(folder());
  if (g_failures) {
    std::fprintf(stderr, "FAILED (%d failures)\n", g_failures);
    return 1;
  }
  std::fprintf(stderr, "all optimization tests passed\n");
  return 0;
}
