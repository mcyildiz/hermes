// Timing engine: runtime and memory of full and incremental updates, and a
// comparison with the numbers of another tool.
//
//   ./build/hermes_sta_bench <input> --lib a.lib.gz,b.lib --sdc x.sdc [--rc setRC.tcl]
//                            [--res kohm/um] [--cap fF/um]   (0.0000001 = ideal wires)
//                            [--hold] [--threads 1,4,0] [--paths N]
//                            [--moves 1,10,100,1000]   cells moved per incremental update
//                            [--copies N]     N copies of the logic behind the same input ports
//                            [--no-check]     do not compare incremental updates with full ones
//                            [--dump FILE]
//
// --dump writes "pin slew_rise slew_fall slack arrival_rise arrival_fall" per
// cell pin, NaN or inf where there is none. Every incremental update is
// checked bit for bit against a full one.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "hermes/io/registry.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/timing/graph_sta.hpp"

using namespace hermes;

namespace {

using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

std::vector<std::string> split(const std::string& s) {
  std::vector<std::string> v;
  std::size_t p = 0;
  while (p <= s.size()) {
    const std::size_t e = std::min(s.find(',', p), s.size());
    if (e > p) v.push_back(s.substr(p, e - p));
    p = e + 1;
  }
  return v;
}

std::string pin_text(const Design& d, Id p) {
  const Id c = d.pin(p).cell;
  return (c == kInvalidId ? std::string() : plain_name(d.cell_name(c)) + "/") + plain_name(d.pin_name(p));
}

/// `n` copies of the cells side by side; nets driven by an input port are shared.
Design copies(const Design& a, int n) {
  Design d(std::string(a.name()));
  d.set_die({a.die().xlo, a.die().ylo, a.die().xlo + a.die().width() * n, a.die().yhi});
  d.set_row_height(a.row_height());
  d.set_dbu_per_micron(a.dbu_per_micron());
  d.set_routing_layers({a.routing_layers().begin(), a.routing_layers().end()});
  const auto k = static_cast<std::size_t>(n);
  d.reserve(a.num_cells() * k, a.num_nets() * k, a.num_pins() * k);
  std::vector<bool> shared(a.num_nets(), false);
  for (Id p : a.io_pins())
    if (a.pin(p).dir == PinDir::Output && a.pin(p).net != kInvalidId) shared[static_cast<std::size_t>(a.pin(p).net)] = true;
  std::vector<Id> net(a.num_nets()), cell(a.num_cells());
  for (int c = 0; c < n; ++c) {
    const std::string tail = c ? "_copy" + std::to_string(c) : "";
    for (std::size_t i = 0; i < net.size(); ++i)
      if (c == 0 || !shared[i]) net[i] = d.add_net(std::string(a.net_name(static_cast<Id>(i))) + tail);
    for (std::size_t i = 0; i < cell.size(); ++i) {
      const Id from = static_cast<Id>(i);
      const Cell& x = a.cell(from);
      cell[i] = d.add_cell(std::string(a.cell_name(from)) + tail, x.width, x.height, x.is_macro);
      d.set_cell_master(cell[i], a.cell_master(from));
      d.move_cell(cell[i], {x.loc.x + a.die().width() * c, x.loc.y});
      d.set_fixed(cell[i], x.fixed);
    }
    for (std::size_t i = 0; i < a.num_pins(); ++i) {
      const Id from = static_cast<Id>(i);
      const Pin& p = a.pin(from);
      if (p.cell == kInvalidId && c > 0) continue;
      const Id owner = p.cell == kInvalidId ? kInvalidId : cell[static_cast<std::size_t>(p.cell)];
      if (p.net == kInvalidId) d.add_pin(owner, a.pin_name(from), p.offset, p.dir);
      else d.connect(owner, net[static_cast<std::size_t>(p.net)], a.pin_name(from), p.offset, p.dir);
    }
  }
  d.compact();
  return d;
}

void report(const GraphSta& s, bool hold) {
  for (bool h : {false, true}) {
    if (h && !hold) continue;
    const TimingSummary t = s.summary(h);
    std::printf("%s: worst slack %.2f, TNS %.2f, %zu of %zu endpoints fail\n", h ? "hold " : "setup", t.worst_slack, t.tns, t.violations, t.endpoints);
  }
}

bool same(const Design& d, const GraphSta& a, const GraphSta& b, bool hold) {
  const auto eq = [](double x, double y) { return x == y || (x != x && y != y); };
  for (std::size_t p = 0; p < d.num_pins(); ++p) {
    const Id i = static_cast<Id>(p);
    if (!eq(a.pin_slack(i), b.pin_slack(i))) return false;
    for (bool r : {false, true})
      if (!eq(a.pin_slew(i, r), b.pin_slew(i, r)) || !eq(a.pin_arrival(i, r), b.pin_arrival(i, r))) return false;
  }
  for (bool h : {false, true})
    if ((!h || hold) && (a.summary(h).tns != b.summary(h).tns || a.summary(h).worst_slack != b.summary(h).worst_slack)) return false;
  return true;
}

}  // namespace

int main(int argc, char** argv) try {
  TimingOptions o;
  std::string input, dump;
  std::vector<int> threads, moves;
  std::size_t paths = 0;
  int copy = 1;
  bool check = true;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto next = [&] { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
    if (a == "--lib") o.liberty = split(next());
    else if (a == "--sdc") o.sdc = next();
    else if (a == "--rc") o.wire_rc = next();
    else if (a == "--res") o.wire_res_kohm_per_um = std::atof(next().c_str());
    else if (a == "--cap") o.wire_cap_ff_per_um = std::atof(next().c_str());
    else if (a == "--hold") o.hold = true;
    else if (a == "--copies") copy = std::atoi(next().c_str());
    else if (a == "--no-check") check = false;
    else if (a == "--dump") dump = next();
    else if (a == "--paths") paths = static_cast<std::size_t>(std::atoi(next().c_str()));
    else if (a == "--threads") for (const auto& x : split(next())) threads.push_back(std::atoi(x.c_str()));
    else if (a == "--moves") for (const auto& x : split(next())) moves.push_back(std::atoi(x.c_str()));
    else input = a;
  }
  auto t = Clock::now();
  Design d = io::load_input(input);
  if (copy > 1) d = copies(d, copy);
  std::printf("%zu cells, %zu nets, %zu pins, read in %.0f ms\n", d.num_cells(), d.num_nets(), d.num_pins(), ms_since(t));
  t = Clock::now();
  GraphSta sta(o);
  std::printf("Liberty %.0f ms\n", ms_since(t));
  t = Clock::now();
  sta.update(d);
  std::printf("first update %.1f ms (%zu levels, %zu groups), memory %.1f MB (%.0f bytes per pin)\n", ms_since(t), sta.last_update().levels,
              sta.last_update().groups, static_cast<double>(sta.memory_bytes()) / 1e6,
              static_cast<double>(sta.memory_bytes()) / static_cast<double>(d.num_pins()));
  std::printf("%s\n", sta.description().c_str());
  report(sta, o.hold);
  for (const TimingPath& p : sta.worst_paths(d, paths)) {
    std::printf("path: slack %.2f, required %.2f\n", p.slack, p.required);
    for (const auto& x : p.points) std::printf("  %9.2f %s slew %7.2f  %s\n", x.arrival, x.rise ? "^" : "v", x.slew, pin_text(d, x.pin).c_str());
  }
  if (!dump.empty()) {
    std::ofstream f(dump);
    for (std::size_t p = 0; p < d.num_pins(); ++p) {
      const Id i = static_cast<Id>(p);
      if (d.pin(i).cell == kInvalidId) continue;
      f << pin_text(d, i) << ' ' << sta.pin_slew(i, true) << ' ' << sta.pin_slew(i, false) << ' ' << sta.pin_slack(i) << ' '
        << sta.pin_arrival(i, true) << ' ' << sta.pin_arrival(i, false) << '\n';
    }
  }
  for (int n : threads) {
    par::set_num_threads(n);
    double best = 1e30;
    for (int r = 0; r < 5; ++r) {
      t = Clock::now();
      sta.update(d);
      best = std::min(best, ms_since(t));
    }
    std::printf("full update, %d threads: %.1f ms\n", par::num_threads(), best);
  }
  par::set_num_threads(0);
  if (!moves.empty()) {
    d.set_tracking(true);
    d.flush();
    sta.attach(d);
    sta.update(d);
    std::mt19937 rng(1);
    const Dbu step = d.row_height() * 10;
    for (int n : moves) {
      double ms = 0;
      std::size_t nets = 0;
      bool ok = true;
      constexpr int kRounds = 5;
      for (int r = 0; r < kRounds; ++r) {
        for (int k = 0; k < n; ++k) {
          const Id c = static_cast<Id>(rng() % d.num_cells());
          if (!d.cell(c).movable()) continue;
          const Point at = d.cell(c).loc;
          d.move_cell(c, {at.x + static_cast<Dbu>(rng() % 21) * step / 20 - step / 2, at.y + static_cast<Dbu>(rng() % 21) * step / 20 - step / 2});
        }
        d.flush();
        t = Clock::now();
        sta.update(d);
        ms += ms_since(t);
        nets += sta.last_update().nets;
        if (!check) continue;
        GraphSta fresh(o);
        fresh.update(d);
        ok = ok && same(d, sta, fresh, o.hold);
      }
      std::printf("%d cells moved: %.2f ms, %zu nets computed%s, %s\n", n, ms / kRounds, nets / kRounds, sta.last_update().full ? " (full)" : "",
                  !check ? "not compared" : ok ? "same as a full update" : "DIFFERENT FROM A FULL UPDATE");
      if (!ok) return 1;
    }
  }
  return 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "error: %s\n", e.what());
  return 1;
}
