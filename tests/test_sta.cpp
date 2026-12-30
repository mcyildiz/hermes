// Timing engines: Liberty and SDC readers, delays of wires, the timing graph
// against values computed by hand, constraints, incremental updates, and the
// interface that lets the flow run with any engine or none.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <format>
#include <fstream>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/config/config.hpp"
#include "hermes/flow/flow.hpp"
#include "hermes/io/common.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/timing/graph_sta.hpp"
#include "timing/net_delay.hpp"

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
#define CHECK_NEAR(a, b, tol)                                                                                         \
  do {                                                                                                                \
    const double va = (a), vb = (b);                                                                                  \
    if (!(std::abs(va - vb) <= (tol))) {                                                                              \
      std::fprintf(stderr, "  FAIL %s:%d: %s = %.6g, not %.6g\n", __FILE__, __LINE__, #a, va, vb);                     \
      ++g_failures;                                                                                                   \
    }                                                                                                                 \
  } while (0)

template <class F>
bool throws(F&& f, std::string_view text = {}) {
  try {
    f();
  } catch (const std::exception& e) {
    if (std::string_view(e.what()).find(text) != std::string_view::npos) return true;
    std::fprintf(stderr, "  message: %s\n", e.what());
  }
  return false;
}

// --- A small library ------------------------------------------------------------
//
// Delays are linear in the load, so that sums are easy: delay = d0 + k * load
// (+ s * slew), and the output slew is always 10.

std::string table(std::string_view name, double d0, double k, double s = 0) {
  const auto v = [&](double slew, double load) { return d0 + k * load + s * slew; };
  return std::format("{}(t) {{ values(\"{}, {}\", \"{}, {}\"); }}\n", name, v(0, 0), v(0, 100), v(100, 0), v(100, 100));
}
std::string arc(std::string_view from, std::string_view sense, std::string_view type, double rise, double fall, double k = 0, std::string_view extra = "") {
  return std::format("timing() {{ related_pin : \"{}\"; timing_sense : {}; timing_type : {}; {}\n", from, sense, type, extra) + table("cell_rise", rise, k) +
         table("cell_fall", fall, k) + table("rise_transition", 10, 0) + table("fall_transition", 10, 0) + "}\n";
}
std::string check(std::string_view clock, std::string_view type, double margin) {
  return std::format("timing() {{ related_pin : \"{}\"; timing_type : {};\n rise_constraint(c) {{ values(\"{}\"); }} fall_constraint(c) {{ values(\"{}\"); }} }}\n",
                     clock, type, margin, margin);
}
std::string in(std::string_view name, double cap, std::string_view more = "") {
  return std::format("pin({}) {{ direction : input; capacitance : {}; {} }}\n", name, cap, more);
}
std::string out(std::string_view name, std::string_view function, std::string_view arcs) {
  return std::format("pin({}) {{ direction : output; function : \"{}\"; {} }}\n", name, function, arcs);
}

std::string small_library() {
  std::string s = R"(
library (small) {
  /* comment */
  time_unit : "1ps"; capacitive_load_unit (1, ff); pulling_resistance_unit : "1kohm";
  slew_lower_threshold_pct_rise : 10; slew_upper_threshold_pct_rise : 90;
  slew_lower_threshold_pct_fall : 10; slew_upper_threshold_pct_fall : 90;
  lu_table_template (t) { variable_1 : input_net_transition; variable_2 : total_output_net_capacitance;
    index_1 ("0, 100"); index_2 ("0, 100"); }
  lu_table_template (c) { variable_1 : constrained_pin_transition; index_1 ("0"); }
)";
  s += "cell (BUF) {" + in("A", 1) + out("Y", "A", arc("A", "positive_unate", "combinational", 10, 12, 1)) + "}\n";
  s += "cell (INV) {" + in("A", 1) + out("Y", "!A", arc("A", "negative_unate", "combinational", 7, 5)) + "}\n";
  s += "cell (AND) {" + in("A", 1) + in("B", 1) +
       out("Y", "(A * B)", arc("A", "positive_unate", "combinational", 20, 20) + arc("B", "positive_unate", "combinational", 30, 30)) + "}\n";
  s += "cell (XOR) {" + in("A", 1) + in("B", 1) +
       out("Y", "A ^ B", arc("A", "non_unate", "combinational", 40, 50) + arc("B", "non_unate", "combinational", 40, 50)) + "}\n";
  s += "cell (TIE0) {" + out("L", "0", "") + "}\ncell (TIE1) {" + out("H", "1", "") + "}\n";
  s += "cell (FF) { ff (IQ, IQN) { next_state : \"D\"; clocked_on : \"CK\"; }" + in("CK", 1, "clock : true;") +
       in("D", 1, check("CK", "setup_rising", 8) + check("CK", "hold_rising", 3)) + out("Q", "IQ", arc("CK", "non_unate", "rising_edge", 25, 27)) + "}\n";
  s += "cell (LAT) { latch (IQ, IQN) { data_in : \"D\"; enable : \"G\"; }" + in("G", 1, "clock : true;") +
       in("D", 1, check("G", "setup_falling", 8)) + out("Q", "IQ", arc("G", "non_unate", "rising_edge", 25, 27) + arc("D", "positive_unate", "combinational", 9, 9)) + "}\n";
  return s + "}\n";
}

std::shared_ptr<const TimingLibrary> library() {
  static const auto lib = [] {
    auto l = std::make_shared<TimingLibrary>();
    l->merge(read_liberty_text(small_library(), "small.lib"));
    return l;
  }();
  return lib;
}

/// Netlist by hand: add("u1", "BUF", {{"A", "n1"}, {"Y", "n2"}}).
struct Netlist {
  Design d{"t"};
  Netlist() {
    d.set_die({0, 0, 1000000, 1000000});
    d.set_dbu_per_micron(1000);
  }
  Id net(const std::string& n) {
    const Id i = d.find_net(n);
    return i != kInvalidId ? i : d.add_net(n);
  }
  Id add(const std::string& name, const std::string& master, std::vector<std::pair<std::string, std::string>> pins, Point at = {}) {
    const Id c = d.add_cell(name, 100, 100);
    d.set_cell_master(c, master);
    d.move_cell(c, at);
    const int m = library()->find(master);
    for (const auto& [p, n] : pins) {
      const auto& cell = library()->cells[static_cast<std::size_t>(m)];
      const bool o = cell.pins[static_cast<std::size_t>(cell.find_pin(p))].output;
      if (n.empty()) d.add_pin(c, p, {}, o ? PinDir::Output : PinDir::Input);
      else d.connect(c, net(n), p, {}, o ? PinDir::Output : PinDir::Input);
    }
    return c;
  }
  Id input(const std::string& n) { return d.connect(kInvalidId, net(n), n, {}, PinDir::Output); }
  Id output(const std::string& n) { return d.connect(kInvalidId, net(n), n, {}, PinDir::Input); }
  Id pin(const std::string& cell, const std::string& p) const { return d.find_pin(d.find_cell(cell), p); }
};

TimingOptions ideal(bool hold = false) {
  TimingOptions o;
  o.engine = "graph";
  o.wire_cap_ff_per_um = 1e-9;
  o.wire_res_kohm_per_um = 1e-9;
  o.hold = hold;
  return o;
}

double slack(const Netlist& n, const std::string& sdc, bool hold = false) {
  GraphSta s(ideal(hold), library(), sdc);
  s.update(n.d);
  return s.summary(hold).worst_slack;
}

// --- Readers -------------------------------------------------------------------------

void test_liberty() {
  const auto lib = library();
  CHECK(lib->cells.size() == 8);
  const TimingCell& buf = lib->cells[static_cast<std::size_t>(lib->find("BUF"))];
  CHECK(buf.arcs.size() == 2 && !buf.sequential);
  for (const TimingArc& a : buf.arcs) {
    CHECK(a.in_rise == a.out_rise);
    CHECK_NEAR(lib->worst(a.delay[0], 50, 30), (a.out_rise ? 10 : 12) + 30, 1e-4);
    CHECK_NEAR(lib->worst(a.delay[0], 50, 200), (a.out_rise ? 10 : 12) + 200, 1e-3);  // extrapolated
    CHECK_NEAR(lib->worst(a.slew[0], 50, 30), 10, 1e-4);
  }
  const TimingCell& ff = lib->cells[static_cast<std::size_t>(lib->find("FF"))];
  CHECK(ff.sequential && !ff.latch && ff.checks.size() == 4 && ff.arcs.size() == 2 && ff.arcs[0].clocked);
  CHECK(lib->cells[static_cast<std::size_t>(lib->find("LAT"))].latch);
  CHECK(lib->find("NONE") < 0);

  // Truth tables.
  const TimingCell& x = lib->cells[static_cast<std::size_t>(lib->find("XOR"))];
  const TimingCellPin& y = x.pins[static_cast<std::size_t>(x.find_pin("Y"))];
  CHECK(y.function_of.size() == 2 && y.function.size() == 1 && y.function[0] == 0b0110);
  const auto one_pin = [](std::string f) {
    const TimingLibrary l = read_liberty_text("library(l) { cell(X) { pin(A) { direction : input; } pin(B) { direction : input; } pin(C) { direction : input; }"
                                              " pin(Y) { direction : output; function : \"" + f + "\"; } } }", "f");
    return l.cells[0].pins[3].function;
  };
  CHECK(one_pin("(!A) + (B C')")[0] == 0b01011101);
  CHECK(one_pin("!(A * B) ^ C")[0] == 0b10000111);
  CHECK(one_pin("IQ").empty());

  // Units and slew thresholds: ns, pF, 20% to 80% become ps, fF, 10% to 90%.
  const TimingLibrary u = read_liberty_text(R"(library (u) { time_unit : "1ns"; capacitive_load_unit (1, pf);
    slew_lower_threshold_pct_rise : 20; slew_upper_threshold_pct_rise : 80;
    lu_table_template (t) { variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0.0, 0.06"); index_2 ("0.0, 0.1"); }
    cell (B) { pin (A) { direction : input; capacitance : 0.002; }
      pin (Y) { direction : output; timing () { related_pin : "A"; timing_sense : positive_unate;
        cell_rise (t) { values ("0.1, 0.2", "0.3, 0.4"); } rise_transition (t) { values ("0.03, 0.03", "0.03, 0.03"); } } } } })", "u.lib");
  CHECK_NEAR(u.time_unit_ps, 1000, 1e-6);
  CHECK_NEAR(u.cells[0].pins[0].cap[0], 2, 1e-5);
  CHECK(u.cells[0].arcs.size() == 1);
  CHECK_NEAR(u.worst(u.cells[0].arcs[0].delay[0], 80, 100), 400, 1e-2);
  CHECK_NEAR(u.worst(u.cells[0].arcs[0].slew[0], 0, 0), 40, 1e-3);

  // Several tables for the same edges: the worst one late, the best one early.
  const TimingLibrary w = read_liberty_text("library (w) { time_unit : \"1ps\"; capacitive_load_unit (1, ff); lu_table_template (t) { variable_1 : input_net_transition; "
                                            "variable_2 : total_output_net_capacitance; index_1 (\"0, 100\"); index_2 (\"0, 100\"); } cell (C) {" + in("A", 1) + in("B", 1) +
                                            out("Y", "A ^ B", arc("A", "positive_unate", "combinational", 10, 10, 0, "when : \"!B\";") +
                                                                  arc("A", "positive_unate", "combinational", 30, 5, 0, "when : \"B\";")) + "} }", "w.lib");
  for (const TimingArc& a : w.cells[0].arcs) {
    CHECK_NEAR(w.worst(a.delay[0], 0, 0), a.out_rise ? 30 : 10, 1e-4);
    CHECK_NEAR(w.best(a.delay[1], 0, 0), a.out_rise ? 10 : 5, 1e-4);
  }
  CHECK(throws([] { read_liberty_text("library (x) { cell (A) { pin (", "bad.lib"); }, "bad.lib:1"));
  CHECK(throws([] { read_liberty_files({"/no/such/dir/*.lib"}); }, "no file matches"));
}

void test_sdc() {
  Netlist n;
  n.input("clk");
  n.input("a[0]");
  n.input("a[1]");
  n.output("z");
  n.add("r1", "FF", {{"CK", "clk"}, {"D", "a[0]"}, {"Q", "q1"}});
  n.add("u1", "BUF", {{"A", "q1"}, {"Y", "z"}});
  const Sdc s = read_sdc_text(R"(
# comment
set period 500
create_clock -name c -period $period [get_ports clk]
create_clock -name virtual -period [expr {$period * 2}] -waveform {100 300}
set_clock_latency 20 [get_clocks c]
set_clock_uncertainty -setup 7 [all_clocks]
foreach p {0 1} { set_input_delay [expr 10 + $p] -clock c [get_ports "a\[$p\]"] }
set_output_delay -max 50 -clock [get_clocks virtual] \
    [all_outputs]
set_false_path -from [get_pins r1/CK] -to [get_ports z]
set_max_delay 77 -from [get_cells r*]
set_load 3 [get_ports z]
set_case_analysis 0 [get_ports {a[1]}]
set_dont_touch u1
set_false_path -to [get_ports nothing]
)", "x.sdc", n.d, *library());
  CHECK(s.clocks.size() == 2);
  CHECK(s.clocks[0].period == 500 && s.clocks[0].sources.size() == 1 && s.clocks[0].latency[0] == 20 && s.clocks[0].uncertainty[0] == 7);
  CHECK(s.clocks[1].period == 1000 && s.clocks[1].rise == 100 && s.clocks[1].fall == 300 && s.clocks[1].sources.empty());
  CHECK(s.input_delays.size() == 2 && s.input_delays[1].value[0][1] == 11);
  CHECK(s.output_delays.size() == 1 && s.output_delays[0].clock == 1 && s.output_delays[0].value[0][0] == 50);
  CHECK(s.exceptions.size() >= 2 && s.exceptions[0].kind == SdcException::Kind::FalsePath && s.exceptions[1].value == 77);
  CHECK(s.port_load.size() == 1 && s.port_load[0].second == 3);
  CHECK(s.constants.size() == 1 && !s.constants[0].second);
  CHECK(s.warnings.size() == 2);  // set_dont_touch, "nothing"
  CHECK(throws([&] { read_sdc_text("\n\ncreate_clock [get_ports clk]\n", "y.sdc", n.d, *library()); }, "y.sdc:3"));
}

// --- Wires -----------------------------------------------------------------------------

void test_wire_delay() {
  // Limits of an RC stage: a step in gives ln 2 and ln 9, a slow edge the time constant.
  CHECK_NEAR(stage_delay(10, 0).delay, 6.93, 0.01);
  CHECK_NEAR(stage_delay(10, 0).slew, 21.97, 0.02);
  CHECK_NEAR(stage_delay(10, 5000).delay, 10, 0.01);
  CHECK_NEAR(stage_delay(10, 5000).slew, 5000, 3);
  CHECK(stage_delay(0, 30).delay == 0 && stage_delay(0, 30).slew == 30);

  // One wire of 100 um, 0.01 kohm/um, 0.2 fF/um, a sink of 5 fF.
  WireRc rc;
  rc.res = 0.01;
  rc.cap = 0.2;
  NetScratch s;
  DriverLoad load;
  std::vector<float> tau;
  s.pins = {{{0, 0}, {0, 0}}, {{60000, 40000}, {5, 5}}};
  estimated_net(s, {rc.res, rc.cap, rc.pin_res}, nullptr, 0.001, load, tau);
  CHECK_NEAR(load.total(0), 25, 1e-3);
  CHECK_NEAR(tau[0], 1.0 * (10 + 5), 1e-3);
  CHECK(load.effective(0, 1) < load.effective(0, 100) && load.effective(0, 1e6) < 25.001f && load.effective(0, 1e6) > 24.9f);
  CHECK(load.driver_slew(0, 20, 30) >= 20 && load.driver_slew(0, 20, 30) < 40);

  // The same as routed wires on two layers, cut by a branch. Layer RC is used.
  rc.layer_res = {0.01, 0.01};
  rc.layer_cap = {0.2, 0.2};
  rc.via_res = {0.5};
  const std::vector<int> layer{0, 1};
  s.pins.push_back({{30000, 0}, {2, 2}});
  s.wires.clear();
  WireSegment w{};
  w.layer = 0;
  w.a = {0, 0};
  w.b = {60000, 0};
  s.wires.push_back(w);
  w.layer = 1;
  w.a = {60000, 0};
  w.b = {60000, 40000};
  s.wires.push_back(w);
  ViaShape v{};
  v.from = 0;
  v.to = 1;
  v.at = {60000, 0};
  s.vias = {v};
  // The branch pin is on the wire but not at its end: a via there makes it a node.
  ViaShape b = v;
  b.at = {30000, 0};
  s.vias.push_back(b);
  CHECK(routed_net(s, rc, layer, nullptr, 0.001, load, tau));
  CHECK_NEAR(load.total(0), 27, 1e-3);
  // To the branch: 30 um before all other capacitance; half of its own.
  CHECK_NEAR(tau[2], 0.3 * (3 + 2 + 6 + 8 + 5), 1e-3);
  CHECK_NEAR(tau[0], tau[2] + 0.3 * (3 + 8 + 5) + 0.5 * (8 + 5) + 0.4 * (4 + 5), 1e-3);
  s.vias.clear();
  CHECK(!routed_net(s, rc, layer, nullptr, 0.001, load, tau));  // the layers do not meet
}

// --- Graph ----------------------------------------------------------------------------------

/// in -> r1 -> INV -> AND -> r2 -> out, a second way to the AND.
Netlist pipeline() {
  Netlist n;
  n.input("clk");
  n.input("a");
  n.output("z");
  n.add("r1", "FF", {{"CK", "clk"}, {"D", "a"}, {"Q", "q1"}});
  n.add("i1", "INV", {{"A", "q1"}, {"Y", "x1"}});
  n.add("g1", "AND", {{"A", "x1"}, {"B", "q1"}, {"Y", "x2"}});
  n.add("r2", "FF", {{"CK", "clk"}, {"D", "x2"}, {"Q", "z"}});
  return n;
}

void test_path() {
  Netlist n = pipeline();
  GraphSta s(ideal(true), library(), "create_clock -name c -period 100 [get_ports clk]\nset_input_delay 60 -clock c a\nset_output_delay 70 -clock c z\n");
  s.update(n.d);
  // r1 25/27, then INV 7/5 and AND A 20: 27 + 7 + 20 = 54 rising; AND B 30: 57 falling.
  CHECK_NEAR(s.pin_arrival(n.pin("g1", "Y"), true), 55, 1e-3);
  CHECK_NEAR(s.pin_arrival(n.pin("g1", "Y"), false), 57, 1e-3);
  CHECK_NEAR(s.pin_slack(n.pin("r2", "D")), 100 - 8 - 57, 1e-3);
  CHECK_NEAR(s.pin_slack(n.pin("r1", "D")), 100 - 8 - 60, 1e-3);
  CHECK_NEAR(s.pin_slack(n.pin("r2", "Q")), 100 - 70 - 27, 1e-3);
  CHECK_NEAR(s.pin_slack(n.pin("i1", "A")), 92 - 54, 1e-3);
  const TimingSummary t = s.summary();
  CHECK(t.endpoints == 3 && t.violations == 0 && t.wns == 0 && t.tns == 0);
  CHECK_NEAR(t.worst_slack, 3, 1e-3);
  // Hold: the shortest way is INV fall 25 + 5 + 20 = 50 against 3.
  const TimingSummary h = s.summary(true);
  CHECK_NEAR(h.worst_slack, std::min(50.0 - 3, 60.0 - 3), 1e-3);
  const auto p = s.worst_paths(n.d, 2);
  CHECK(p.size() == 2 && p[0].slack <= p[1].slack);
  CHECK(!p[0].points.empty() && p[0].points.front().pin == n.pin("r2", "CK") && p[0].points.front().arrival == 0);
  CHECK(n.d.pin(p[0].points.back().pin).cell == kInvalidId);
  CHECK(s.net_criticality(n.net("q1")) == 0);  // nothing fails

  GraphSta f(ideal(), library(), "create_clock -name c -period 50 clk\n");
  f.update(n.d);
  CHECK_NEAR(f.wns(), 50 - 8 - 57, 1e-3);
  CHECK_NEAR(f.tns(), -15, 1e-3);
  CHECK_NEAR(f.net_criticality(n.net("q1")), 1, 1e-6);
  CHECK(f.net_criticality(n.net("a")) == 0 && f.net_criticality(n.net("clk")) == 0);
}

void test_constraints() {
  const Netlist n = pipeline();
  const std::string clk = "create_clock -name c -period 100 clk\n";
  const double base = 100 - 8 - 57;
  CHECK_NEAR(slack(n, clk), base, 1e-3);
  CHECK_NEAR(slack(n, clk + "set_clock_uncertainty 5 c"), base - 5, 1e-3);
  CHECK_NEAR(slack(n, clk + "set_clock_latency 40 c"), base, 1e-3);  // on both sides
  CHECK_NEAR(slack(n, clk + "set_multicycle_path 2 -setup -to [get_pins r2/D]"), base + 100, 1e-3);
  CHECK_NEAR(slack(n, clk + "set_max_delay 60 -from [get_cells r1] -to [get_cells r2]"), 60 - 8 - 57, 1e-3);
  CHECK(std::isinf(slack(n, clk + "set_false_path -from [get_clocks c] -to [get_cells r2]")));
  CHECK_NEAR(slack(n, clk + "set_false_path -from [get_cells r2]"), base, 1e-3);
  // Hold follows a setup multicycle by its cycles, unless told otherwise.
  CHECK_NEAR(slack(n, clk + "set_multicycle_path 2 -setup -from [get_cells r1]", true), 47 - 100, 1e-3);
  CHECK_NEAR(slack(n, clk + "set_multicycle_path 2 -setup -from [get_cells r1]\nset_multicycle_path 1 -hold -from [get_cells r1]", true), 47, 1e-3);

  // Two clocks: the closest edges count. 100 against 150: 50 apart.
  Netlist m;
  m.input("c1");
  m.input("c2");
  m.add("r1", "FF", {{"CK", "c1"}, {"Q", "q"}});
  m.add("r2", "FF", {{"CK", "c2"}, {"D", "q"}});
  m.add("r3", "FF", {{"CK", "c1"}, {"D", "q"}});
  const std::string two = "create_clock -name a -period 100 c1\ncreate_clock -name b -period 150 c2\n";
  CHECK_NEAR(slack(m, two), 50 - 8 - 27, 1e-3);
  CHECK_NEAR(slack(m, two + "set_clock_groups -asynchronous -group a -group b"), 100 - 8 - 27, 1e-3);

  // A clock through an inverter: half a period.
  Netlist i;
  i.input("clk");
  i.add("inv", "INV", {{"A", "clk"}, {"Y", "clkn"}});
  i.add("r1", "FF", {{"CK", "clk"}, {"Q", "q"}});
  i.add("r2", "FF", {{"CK", "clkn"}, {"D", "q"}});
  CHECK_NEAR(slack(i, clk), 50 - 8 - 27, 1e-3);

  // A latch: the data must be there when it opens.
  Netlist l;
  l.input("clk");
  l.add("r1", "FF", {{"CK", "clk"}, {"Q", "q"}});
  l.add("l1", "LAT", {{"G", "clk"}, {"D", "q"}, {"Q", "y"}});
  CHECK_NEAR(slack(l, clk), 100 - 27, 1e-3);
}

void test_constants() {
  // B of the XOR is 0: only rising to rising and falling to falling are left.
  Netlist n;
  n.input("clk");
  n.add("t0", "TIE0", {{"L", "zero"}});
  n.add("r1", "FF", {{"CK", "clk"}, {"Q", "q"}});
  n.add("x", "XOR", {{"A", "q"}, {"B", "zero"}, {"Y", "y"}});
  n.add("a", "AND", {{"A", "q"}, {"B", "zero"}, {"Y", "dead"}});
  n.add("r2", "FF", {{"CK", "clk"}, {"D", "y"}});
  n.add("r3", "FF", {{"CK", "clk"}, {"D", "dead"}});
  GraphSta s(ideal(), library(), "create_clock -name c -period 100 clk\n");
  s.update(n.d);
  CHECK_NEAR(s.pin_arrival(n.pin("x", "Y"), true), 25 + 40, 1e-3);
  CHECK_NEAR(s.pin_arrival(n.pin("x", "Y"), false), 27 + 50, 1e-3);
  CHECK(std::isnan(s.pin_arrival(n.pin("a", "Y"), true)));
  CHECK(s.summary().endpoints == 1);
  GraphSta c(ideal(), library(), "create_clock -name c -period 100 clk\nset_case_analysis 1 [get_pins a/A]\n");
  c.update(n.d);
  CHECK(c.summary().endpoints == 1);
}

void test_loop() {
  Netlist n;
  n.input("clk");
  n.add("r1", "FF", {{"CK", "clk"}, {"Q", "q"}});
  n.add("g1", "AND", {{"A", "q"}, {"B", "y2"}, {"Y", "y1"}});
  n.add("g2", "BUF", {{"A", "y1"}, {"Y", "y2"}});
  n.add("r2", "FF", {{"CK", "clk"}, {"D", "y2"}});
  GraphSta s(ideal(), library(), "create_clock -name c -period 100 clk\n");
  s.update(n.d);
  // Cut somewhere, and what is left is timed.
  CHECK(s.summary().endpoints == 1);
  CHECK_NEAR(s.summary().worst_slack, 100 - 8 - (27 + 20 + 12 + 2), 0.01);
}

// --- Incremental updates -------------------------------------------------------------------------

/// Random logic between registers of two clock domains, with exceptions.
Netlist random_logic(int cells, unsigned seed) {
  Netlist n;
  std::mt19937 rng(seed);
  n.input("clk");
  n.input("clk2");
  std::vector<std::string> nets;
  for (int i = 0; i < 20; ++i) nets.push_back("in" + std::to_string(i)), n.input(nets.back());
  const auto pick = [&] { return nets[nets.size() - 1 - rng() % std::min<std::size_t>(nets.size(), 200)]; };
  const auto at = [&] { return Point{static_cast<Dbu>(rng() % 200000), static_cast<Dbu>(rng() % 200000)}; };
  for (int i = 0; i < cells; ++i) {
    const std::string y = "n" + std::to_string(i), c = "c" + std::to_string(i);
    switch (rng() % 6) {
      case 0: n.add(c, "FF", {{"CK", rng() % 4 ? "clk" : "clk2"}, {"D", pick()}, {"Q", y}}, at()); break;
      case 1: n.add(c, "BUF", {{"A", pick()}, {"Y", y}}, at()); break;
      case 2: n.add(c, "INV", {{"A", pick()}, {"Y", y}}, at()); break;
      case 3: n.add(c, "XOR", {{"A", pick()}, {"B", pick()}, {"Y", y}}, at()); break;
      default: n.add(c, "AND", {{"A", pick()}, {"B", pick()}, {"Y", y}}, at()); break;
    }
    nets.push_back(y);
  }
  for (int i = 0; i < 10; ++i) n.output(nets[nets.size() - 1 - static_cast<std::size_t>(i)]);
  return n;
}
const char* const kRandomSdc =
    "create_clock -name a -period 400 clk\ncreate_clock -name b -period 300 clk2\n"
    "set_input_delay 20 -clock a [all_inputs]\nset_output_delay 30 -clock b [all_outputs]\n"
    "set_false_path -from [get_cells c1*] -to [get_cells c2*]\nset_multicycle_path 2 -setup -from [get_clocks b] -to [get_clocks a]\n";

bool equal(const Design& d, const GraphSta& a, const GraphSta& b) {
  const auto eq = [](double x, double y) { return x == y || (std::isnan(x) && std::isnan(y)); };
  for (std::size_t i = 0; i < d.num_pins(); ++i) {
    const Id p = static_cast<Id>(i);
    if (!eq(a.pin_slack(p), b.pin_slack(p))) return false;
    for (bool r : {false, true})
      if (!eq(a.pin_slew(p, r), b.pin_slew(p, r)) || !eq(a.pin_arrival(p, r), b.pin_arrival(p, r))) return false;
  }
  for (bool h : {false, true})
    if (a.summary(h).tns != b.summary(h).tns || a.summary(h).worst_slack != b.summary(h).worst_slack || a.summary(h).endpoints != b.summary(h).endpoints) return false;
  return true;
}

void test_incremental() {
  Netlist n = random_logic(6000, 3);
  TimingOptions o;
  o.wire_cap_ff_per_um = 0.2;
  o.wire_res_kohm_per_um = 0.02;
  o.hold = true;
  o.incremental_share = 0.5;
  n.d.set_tracking(true);
  n.d.flush();
  GraphSta s(o, library(), kRandomSdc);
  s.attach(n.d);
  s.update(n.d);
  CHECK(s.last_update().rebuilt && s.last_update().full && s.last_update().groups > 2);
  CHECK(s.summary().violations > 0);
  const auto fresh = [&] {
    GraphSta f(o, library(), kRandomSdc);
    f.update(n.d);
    return equal(n.d, s, f);
  };
  s.update(n.d);
  CHECK(!s.last_update().full && s.last_update().nets == 0);
  std::mt19937 rng(7);
  for (int round = 0; round < 30; ++round) {
    const int moves = round % 3 == 0 ? 1 : round % 3 == 1 ? 10 : 300;
    for (int i = 0; i < moves; ++i)
      n.d.move_cell(static_cast<Id>(rng() % n.d.num_cells()), {static_cast<Dbu>(rng() % 200000), static_cast<Dbu>(rng() % 200000)});
    n.d.flush();
    s.update(n.d);
    CHECK(!s.last_update().rebuilt && !s.last_update().full);
    if (moves == 1) CHECK(s.last_update().nets < 3000);
    CHECK(fresh());
  }
  // Several flushes before one update, and a rollback.
  n.d.move_cell(5, {0, 0});
  n.d.flush();
  {
    Transaction t(n.d);
    n.d.move_cell(6, {0, 0});
    n.d.flush();
    s.update(n.d);
    t.rollback();
  }
  n.d.flush();
  s.update(n.d);
  CHECK(fresh());
  // Changed connections: built again.
  const Id p = n.pin("c100", "Y") != kInvalidId ? n.d.net_pins(n.net("n100")).back() : n.d.net_pins(n.net("n100")).back();
  n.d.reconnect_pin(p, n.net("n50"));
  n.d.flush();
  s.update(n.d);
  CHECK(s.last_update().rebuilt);
  CHECK(fresh());
  // Again and again, with moves: wires of nets that did not change are not computed again.
  for (int round = 0; round < 12; ++round) {
    for (int i = 0; i < 1 + round * 3; ++i) {
      const Id a = n.net("n" + std::to_string(rng() % 6000)), b = n.net("n" + std::to_string(rng() % 6000));
      const auto pins = n.d.net_pins(a);
      if (pins.empty()) continue;
      const Id q = pins[rng() % pins.size()];  // a driver too: that net loses it, the other one has two
      n.d.reconnect_pin(q, b);
      n.d.move_cell(static_cast<Id>(rng() % n.d.num_cells()), {static_cast<Dbu>(rng() % 200000), static_cast<Dbu>(rng() % 200000)});
    }
    n.d.flush();
    s.update(n.d);
    CHECK(fresh());
  }
  // Not attached: moves are found out about all the same.
  s.detach();
  n.d.move_cell(9, {100000, 0});
  s.update(n.d);
  CHECK(!s.last_update().rebuilt && s.last_update().full);
  CHECK(fresh());
}

void test_threads() {
  const Netlist n = random_logic(6000, 5);
  TimingOptions o;
  o.wire_cap_ff_per_um = 0.2;
  o.wire_res_kohm_per_um = 0.02;
  o.hold = true;
  const int before = par::num_threads();
  par::set_num_threads(1);
  GraphSta one(o, library(), kRandomSdc);
  one.update(n.d);
  par::set_num_threads(4);
  GraphSta four(o, library(), kRandomSdc);
  four.update(n.d);
  par::set_num_threads(before);
  CHECK(equal(n.d, one, four));
}

// --- The interface ---------------------------------------------------------------------------------

struct CountingSta final : StaEngine {
  static inline int made = 0, updates = 0;
  CountingSta() { ++made; }
  void update(const Design&) override { ++updates; }
  double wns() const override { return -5; }
  double tns() const override { return -50; }
  double net_criticality(Id net) const override { return net == 0 ? 1.0 : 0.0; }
};

void test_engines() {
  TimingOptions o;
  o.engine = "none";
  CHECK(make_sta_engine(o) == nullptr);
  o.engine = "nope";
  CHECK(throws([&] { make_sta_engine(o); }, "there are: graph, none, wire"));
  o.engine = "graph";
  CHECK(throws([&] { make_sta_engine(o); }, "sta.user.liberty"));
  o.liberty = {"/no/such/file.lib"};
  o.sdc = "x.sdc";
  CHECK(throws([&] { make_sta_engine(o); }, "file not found"));

  // The flow with any engine, and with none.
  Netlist n = random_logic(400, 1);
  n.d.set_die({0, 0, 20000, 20000});
  std::vector<Row> rows;
  FlowOptions f;
  f.run_routing = false;
  f.report_qor = false;
  f.placer.max_iterations = 60;
  f.placer.legalize = false;
  f.placer.detailed_placement = false;
  register_sta_engine("counting", "for this test", [](const TimingOptions&) { return std::make_unique<CountingSta>(); });
  const auto run = [&](const std::string& engine) {
    Design d = n.d;
    f.timing.engine = engine;
    const FlowReport r = run_flow(d, f);
    return std::pair(r, d.cell(17).loc);
  };
  const auto [counted, at1] = run("counting");
  CHECK(counted.timing.ran && counted.final_wns_ps == -5 && counted.timing.tns_ps == -50);
  CHECK(CountingSta::made == 1 && CountingSta::updates >= 3);
  const auto [none, at2] = run("none");
  CHECK(!none.timing.ran && none.final_wns_ps == 0 && none.placement.wns_ps == 0);
  const auto [wire, at3] = run("wire");
  CHECK(wire.timing.ran && !wire.timing.model.empty());
  // Legalization asks the engine as well, unless it is told not to.
  FlowEngines eng;
  eng.timing.engine = "counting";
  Design d = n.d;
  d.set_row_height(1000);
  CountingSta::updates = 0;
  LegalizeStepOptions lo;
  legalize_design(d, eng, lo);
  CHECK(CountingSta::updates > 0);
  CountingSta::updates = 0;
  lo.detailed_timing = false;
  legalize_design(d, eng, lo);
  CHECK(CountingSta::updates == 0);
  // Without timing: exactly the placement of a flow that does not look at it.
  f.placer.timing_interval = 0;
  CHECK(run("wire").second == at2);
}

void test_flow_with_files() {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / std::format("hermes_sta_test_{}", std::chrono::steady_clock::now().time_since_epoch().count());
  fs::create_directories(dir);
  std::ofstream(dir / "small.lib") << small_library();
  std::ofstream(dir / "x.sdc") << kRandomSdc;
  Netlist n = random_logic(1500, 2);
  FlowEngines eng;
  eng.timing.engine = "graph";
  eng.timing.liberty = {(dir / "*.lib").string()};
  eng.timing.sdc = (dir / "x.sdc").string();
  eng.timing.wire_cap_ff_per_um = 0.2;
  eng.timing.wire_res_kohm_per_um = 0.02;
  eng.timing.hold = true;
  eng.timing.report_paths = 3;
  const TimingStepResult a = time_design(n.d, eng);
  CHECK(a.ran && a.setup.endpoints > 0 && a.hold && a.paths.size() == 3 && a.wns_ps < 0);
  CHECK(a.model.find("estimated") != std::string::npos);
  CHECK(!a.paths[0].points.empty() && std::abs(a.paths[0].slack - a.setup.worst_slack) < 0.01);
  StaEngine* const engine = eng.sta(n.d);
  // With routes: they are used, and the numbers stay close to the estimate.
  n.d.set_row_height(1000);
  global_route_design(n.d, eng);
  const TimingStepResult b = time_design(n.d, eng);
  CHECK(eng.sta(n.d) == engine);  // the same engine goes on
  CHECK(b.model.find("routed") != std::string::npos);
  CHECK(b.wns_ps != a.wns_ps && std::abs(b.wns_ps - a.wns_ps) < 0.5 * std::abs(a.wns_ps));
  std::fprintf(stderr, "  worst slack %.1f ps estimated, %.1f ps routed\n", a.wns_ps, b.wns_ps);
  eng.timing.routed_wires = false;
  CHECK(time_design(n.d, eng).wns_ps == a.wns_ps);
  eng.timing.routed_wires = true;
  n.d.move_cell(3, {0, 0});
  n.d.flush();
  // Only the moved cell's nets are estimated until they are routed again.
  const TimingStepResult c = time_design(n.d, eng);
  CHECK(c.model.find("routed") != std::string::npos);
  CHECK(!eng.router.route_is_current(n.d, n.d.pin(n.d.cell_pins(3)[0]).net) && eng.router.route_is_current(n.d, n.d.pin(n.d.cell_pins(4)[0]).net));
  eng.timing.engine = "none";
  CHECK(!time_design(n.d, eng).ran && eng.sta(n.d) == nullptr);
  fs::remove_all(dir);
}

// --- Capacitance by what is around a wire --------------------------------------------------------------

/// Three layers, pitch 100 and width 40. Rules: next to a wire 60 away 0.1 fF
/// per um and side, further away less; more ground with metal below or above.
std::vector<RoutingLayer> three_layers() {
  std::vector<RoutingLayer> layers(3);
  for (std::size_t i = 0; i < 3; ++i) {
    layers[i].name = "M" + std::to_string(i + 1);
    layers[i].dir = i % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
    layers[i].pitch = 100;
    layers[i].width = 40;
    layers[i].spacing = 60;
  }
  return layers;
}
std::string three_layer_rules() {
  std::string t = "Extraction Rules for OpenRCX\n\nLayerCount 4\nMetal 1 RESOVER 0\nDIST count 1 width 0.04\n0 0 0 0.03\nEND DIST\n";
  const auto table = [&](const std::string& head, double ground) {
    t += head + "\nDIST count 3 width 0.08\n0.06 1 1 0.01\n0.16 1 1 0.01\n0.3 1 1 0.01\nEND DIST\n";  // another width
    t += std::format("DIST count 3 width 0.04\n0.06 {} {} 0.01\n0.16 {} {} 0.01\n0.26 0 {} 0.01\nEND DIST\n\n", 8e-5, 2e-5, 3e-5, ground, ground + 1e-5);
  };
  for (int l = 1; l <= 3; ++l) {
    for (int b = 0; b < l; ++b) {
      table(std::format("Metal {} OVER {}", l, b), b ? 3e-5 : 2e-5);
      for (int a = l + 1; a <= 4; ++a) table(std::format("Metal {} OVER {} UNDER {}", l, b, a), b ? 5e-5 : 4e-5);
    }
    table(std::format("Metal {} DIAGUNDER 4", l), 9.0);
  }
  return t;
}

void test_coupling() {
  Netlist n = random_logic(1500, 2);
  n.d.set_dbu_per_micron(1000);
  n.d.set_routing_layers(three_layers());
  const WireCapTables t(three_layer_rules(), "rules", n.d);
  const auto cap = [&](int l, std::vector<float> fill) { return static_cast<double>(t.cap(l, fill)); };
  CHECK_NEAR(cap(1, {0, 0, 0}), 2 * 0.03, 1e-5);     // alone above the substrate
  CHECK_NEAR(cap(1, {0, 1, 0}), 2 * 0.10, 1e-5);     // a neighbor on both sides
  CHECK_NEAR(cap(1, {0, 0.5f, 0}), 2 * (0.5 * 0.1 + 0.25 * 0.05 + 0.25 * 0.03), 1e-4);
  CHECK_NEAR(cap(1, {1, 0, 0}), 2 * 0.04, 1e-5);     // a full layer below shields the substrate
  CHECK_NEAR(cap(1, {1, 0, 1}), 2 * 0.06, 1e-5);
  CHECK_NEAR(cap(1, {0.5f, 0, 0.5f}), 2 * 0.25 * (0.06 + 0.04 + 0.05 + 0.03), 1e-5);
  for (int i = 0; i < 20; ++i) CHECK(cap(1, {0, static_cast<float>(i) / 20, 0}) < cap(1, {0, static_cast<float>(i + 1) / 20, 0}));
  CHECK(cap(5, {0, 0, 0}) < 0);
  CHECK(throws([&] { WireCapTables("Metal 1 OVER 0\nDIST count 1 width 0.04\n0.1 x 1 1\n", "rules", n.d); }, "rules:3: expected a number"));
  CHECK(throws([&] { WireCapTables("Metal 7 OVER 0\nDIST count 1 width 0.04\n0.1 1 1 1\nEND DIST\n", "rules", n.d); }, "no capacitance rules"));

  // A wire through GCells that are full, empty and full.
  TrackFill fill;
  fill.grid = BinGrid({0, 0, 3000, 1000}, 3, 1);
  fill.share = {{255, 0, 255}, {}, {0, 0, 0}};
  fill.wires = {{255, 0, 0}, {}, {0, 0, 0}};
  fill.tracks = {10, 0, 10};
  const std::vector<int> same{0, 1, 2};
  const WireCapMap m(t, fill, same);
  CHECK_NEAR(m.wire(0, {500, 100}, {2100, 100}, 1e-3), 0.6 * 0.20 + 1.0 * 0.06, 2e-3);
  CHECK(m.wire(0, {2100, 100}, {500, 100}, 1e-3) == m.wire(0, {500, 100}, {2100, 100}, 1e-3));
  CHECK(m.wire(1, {500, 100}, {500, 900}, 1e-3) < 0 && m.wire(9, {0, 0}, {1, 0}, 1e-3) < 0);

  CHECK_NEAR(m.mean(0), 0.20, 1e-3);  // all wires are in the first GCell
  CHECK_NEAR(m.mean(), 0.20, 1e-3);
  CHECK(m.mean(1) < 0);
  CHECK_NEAR(m.factor({100, 100}, {200, 300}), 1.0, 1e-3);
  CHECK_NEAR(m.factor({500, 100}, {1500, 100}), (0.5 * 0.20 + 0.5 * 0.06) / 0.20, 5e-3);
  CHECK(m.factor({500, 100}, {1500, 700}) == m.factor({1500, 700}, {500, 100}));

  // In the flow.
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / std::format("hermes_rcx_test_{}", std::chrono::steady_clock::now().time_since_epoch().count());
  fs::create_directories(dir);
  std::ofstream(dir / "small.lib") << small_library();
  std::ofstream(dir / "x.sdc") << kRandomSdc;
  std::ofstream(dir / "x.rules") << three_layer_rules();
  n.d.set_tracking(true);
  n.d.set_row_height(1000);
  n.d.flush();
  FlowEngines eng;
  eng.timing.engine = "graph";
  eng.timing.liberty = {(dir / "small.lib").string()};
  eng.timing.sdc = (dir / "x.sdc").string();
  eng.timing.wire_cap_ff_per_um = 0.1;
  eng.timing.wire_res_kohm_per_um = 0.02;
  eng.timing.hold = true;
  eng.timing.incremental_share = 0.5;
  const TimingStepResult before = time_design(n.d, eng);
  global_route_design(n.d, eng);
  const TimingStepResult plain = time_design(n.d, eng);
  eng.timing.extraction_rules = (dir / "x.rules").string();
  const TimingStepResult with = time_design(n.d, eng);
  CHECK(with.model.find("coupling") != std::string::npos && plain.model.find("coupling") == std::string::npos);
  CHECK(with.tns_ps != plain.tns_ps);
  eng.timing.coupling = false;
  CHECK(time_design(n.d, eng).tns_ps == plain.tns_ps);
  eng.timing.coupling = true;
  // One engine that follows the changes against a new one, on the same routes.
  const auto slacks = [&](StaEngine& s) {
    std::vector<double> v{s.tns(), s.summary(true).tns};
    for (std::size_t p = 0; p < n.d.num_pins(); ++p) v.push_back(s.pin_slack(static_cast<Id>(p)));
    return v;
  };
  StaEngine* sta = eng.sta(n.d);
  sta->attach(n.d);
  sta->update(n.d);
  std::mt19937 rng(5);
  for (int round = 0; round < 8; ++round) {
    for (int i = 0; i < 1 + round * 5; ++i) n.d.move_cell(static_cast<Id>(rng() % n.d.num_cells()), {static_cast<Dbu>(rng() % 200000), static_cast<Dbu>(rng() % 200000)});
    n.d.flush();
    if (round % 2) global_route_design(n.d, eng, RouteMode::Incremental);
    sta = eng.sta(n.d);
    sta->update(n.d);
    CHECK(static_cast<GraphSta*>(sta)->last_update().full == (round % 2 == 1));
    const std::vector<double> kept = slacks(*sta);
    // Turned off and on: made again, for the same routes.
    sta->detach();
    eng.timing.coupling = false;
    eng.sta(n.d);
    eng.timing.coupling = true;
    sta = eng.sta(n.d);
    sta->update(n.d);
    CHECK(slacks(*sta) == kept);
    sta->attach(n.d);
    sta->update(n.d);
  }
  sta->detach();
  eng.timing.routed_wires = false;
  eng.timing.coupling = true;
  CHECK(time_design(n.d, eng).model.find("coupling") == std::string::npos);
  CHECK(before.ran);
  fs::remove_all(dir);
}

void test_options() {
  Config c;
  c.set("sta.user.engine", "graph", "test");
  c.set("sta.user.liberty", "a.lib, b/*.lib.gz", "test");
  c.set("sta.user.hold", "true", "test");
  const auto& o = c.of<TimingOptions>();
  CHECK(o.engine == "graph" && o.liberty.size() == 2 && o.liberty[1] == "b/*.lib.gz" && o.hold);
  CHECK(flow_options(c, 1000).timing == o);
}

}  // namespace

int main(int argc, char** argv) {
  struct {
    const char* name;
    void (*fn)();
  } tests[] = {
      {"liberty", test_liberty},
      {"sdc", test_sdc},
      {"wire_delay", test_wire_delay},
      {"path", test_path},
      {"constraints", test_constraints},
      {"constants", test_constants},
      {"loop", test_loop},
      {"incremental", test_incremental},
      {"threads", test_threads},
      {"engines", test_engines},
      {"flow_with_files", test_flow_with_files},
      {"coupling", test_coupling},
      {"options", test_options},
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
  if (g_failures) {
    std::fprintf(stderr, "FAILED (%d failures)\n", g_failures);
    return 1;
  }
  std::fprintf(stderr, "all timing tests passed\n");
  return 0;
}
