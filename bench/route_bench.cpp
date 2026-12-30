// Global router speed: full route (threads, GCell sizes) and incremental
// reroute at scales from 1 net to half the nets.
//
//   ./build/hermes_route_bench <input> [--place] [--save placed.hdb]
//                              [--gcell-rows R] [--threads 1,4,0] [--seed S]
//                              [--inc-penalty P]   (0 = the full route's final penalty)
//                              [--repair-iters N] [--skip-sweep]
//                              [--full-only] [--iters N] [--stall N]
//                              [--first-layer L]   (higher = fewer tracks, a more congested case)
//                              [--overlap W]   (choose L shapes together; W = weight of congestion, default 0; -1 = one by one)
//                              [--layer-group PERCENT] (this share of the nets, evenly among those over 8 GCells
//                                              long, has to stay on the two highest layers)
//                              [--group-priority off|first|together]
//                              [--steiner]     (the full route's steps on Steiner trees)
//
// <input> is anything hermes reads (Bookshelf dir/.aux, LEF/DEF dir, .hdb).
// Without a placement in the input (or with --place) it runs the placer
// first (flow without routing); --save writes the placed design so later
// runs skip that. Every incremental case runs inside a router trial (and a
// design Transaction for moves) and is rolled back, so all cases start from
// the same routed state.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
#include <numeric>
#include <random>
#include <span>
#include <string>
#include <vector>

#include "hermes/db/geometry.hpp"
#include "hermes/flow/flow.hpp"
#include "hermes/io/design_file.hpp"
#include "hermes/io/lefdef.hpp"
#include "hermes/io/registry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/route/global_router.hpp"
#include "hermes/route/pin_access.hpp"
#include "hermes/route/tracks.hpp"

using namespace hermes;

namespace {

using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

std::vector<int> parse_list(const char* s) {
  std::vector<int> v;
  for (const char* p = s; *p;) {
    v.push_back(std::atoi(p));
    while (*p && *p != ',') ++p;
    if (*p) ++p;
  }
  return v;
}

/// Equal for two routers exactly when (up to collisions) all routes and layers are.
std::uint64_t route_hash(const Design& d, const GlobalRouter& r) {
  std::uint64_t h = 0xcbf29ce484222325ULL;
  auto mix = [&](std::uint64_t v) { h = (h ^ v) * 0x100000001b3ULL; };
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    mix(n);
    for (std::uint32_t e : r.net_edges(static_cast<Id>(n))) mix(e);
    for (std::uint8_t l : r.net_layers(static_cast<Id>(n))) mix(l);
  }
  return h;
}

/// Wires by whether they lie on a track and run in their layer's direction,
/// and how pins are reached (PinReach).
void report_tracks(const Design& d, const GlobalRouter& r) {
  const RouteGraph& g = *r.graph();
  const TrackMap t(d, g.stack(), g.h_layers(), g.v_layers());
  std::size_t on = 0;
  struct Kind {
    std::size_t n = 0;
    double length = 0.0;
  };
  std::map<int, Kind> off, against;  // by layer
  Dbu longest = 0;
  std::size_t reach[4] = {}, lower = 0;
  const PinShapes* shapes = g.stack().source == "lef" ? d.pin_shapes().get() : nullptr;
  const std::vector<std::uint8_t> layers = pin_layers(t, shapes);
  std::vector<WireSegment> w;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    if (d.net_pins(n).size() < 2) continue;
    w.clear();
    r.net_shapes(d, n, w);
    for (const WireSegment& q : w) {
      const bool h = q.a.y == q.b.y;
      const Dbu len = q.b.x - q.a.x + q.b.y - q.a.y;
      const bool right = (g.stack().layers[static_cast<std::size_t>(q.layer)].dir == LayerDir::Horizontal) == h;
      if (right && t.axis(h, q.layer).on(h ? q.a.y : q.a.x)) {
        ++on;
        continue;
      }
      Kind& k = (right ? off : against)[q.layer];
      ++k.n;
      k.length += static_cast<double>(len);
      if (!right && q.layer >= t.jog) longest = std::max(longest, len);
    }
    for (Id p : d.net_pins(n)) {
      const std::int32_t q = shapes ? d.pin(p).shape : -1;
      const PinSpot s = q < 0 ? PinSpot{pin_location(d, p)} : pin_spot(t, pin_location(d, p), shapes->of(q));
      ++reach[static_cast<std::size_t>(pin_reach(t, s.at, s.layer))];
      lower += q >= 0 && !layers.empty() && s.layer < layers[static_cast<std::size_t>(q)];
    }
  }
  const auto print = [&](const char* what, const std::map<int, Kind>& m) {
    std::printf("; %s:", what);
    if (m.empty()) std::printf(" none");
    for (const auto& [l, k] : m)
      std::printf(" %s%s %zu (%.4g long)", g.stack().layers[static_cast<std::size_t>(l)].name.c_str(), l < t.jog ? " (below the routing layers)" : "", k.n, k.length);
  };
  std::printf("tracks: %zu wires on a track", on);
  print("off", off);
  print("against the layer's direction", against);
  std::printf(", longest on a routing layer %lld\n", static_cast<long long>(longest));
  std::printf("reach: %zu pins on a track, %zu over a piece in its layer's direction, %zu beside the tracks of a routing layer, %zu not by the LEF's rules; %zu on a lower layer for that\n",
              reach[0], reach[1], reach[2], reach[3], lower);
}

/// How pins are joined: by their metal, tracks through the spot, and margin.
/// Whether `r` lies in the union of the shapes on its layer, from box `i` on.
bool covered(Rect r, int layer, std::span<const PinShapes::Box> b, std::size_t i = 0) {
  if (r.xlo >= r.xhi || r.ylo >= r.yhi) return true;
  for (; i < b.size(); ++i) {
    const auto& q = b[i];
    if (q.layer != layer || q.xlo >= r.xhi || q.xhi <= r.xlo || q.ylo >= r.yhi || q.yhi <= r.ylo) continue;
    const Dbu x0 = std::max<Dbu>(r.xlo, q.xlo), x1 = std::min<Dbu>(r.xhi, q.xhi);
    return covered({r.xlo, r.ylo, x0, r.yhi}, layer, b, i + 1) && covered({x1, r.ylo, r.xhi, r.yhi}, layer, b, i + 1) &&
           covered({x0, r.ylo, x1, q.ylo}, layer, b, i + 1) && covered({x0, q.yhi, x1, r.yhi}, layer, b, i + 1);
  }
  return false;
}

/// The LEF files of a LEF/DEF directory, for their vias (a Design has none).
io::LefLibrary read_vias(const std::string& dir) {
  io::LefLibrary lib;
  if (!std::filesystem::is_directory(dir)) return lib;
  for (const auto& f : std::filesystem::directory_iterator(dir))
    if (f.path().extension() == ".lef") io::read_lef(f.path().string(), lib);
  return lib;
}

void report_pins(const Design& d, const GlobalRouter& r, const io::LefLibrary& lib) {
  if (!d.pin_shapes()) return;
  const RouteGraph& g = *r.graph();
  const TrackMap t(d, g.stack(), g.h_layers(), g.v_layers());
  std::map<int, std::array<std::size_t, 6>> n;
  std::size_t points = 0, lost = 0, ends = 0, out = 0;
  std::map<int, std::size_t> sticks;  // by the pin's layer
  // Metal of the LEF's vias on each layer: [0] of vias down from it, [1] up.
  std::vector<std::array<std::vector<Rect>, 2>> pads(g.stack().layers.size());
  const auto dbu = [&](double um) { return static_cast<Dbu>(std::llround(um * static_cast<double>(d.dbu_per_micron()))); };
  for (const auto& [name, via] : lib.vias) {
    std::map<int, Rect> m;
    for (const auto& q : via.shapes)
      for (std::size_t l = 0; l < pads.size(); ++l)
        if (g.stack().layers[l].name == q.layer) m[static_cast<int>(l)] = {dbu(q.xlo), dbu(q.ylo), dbu(q.xhi), dbu(q.yhi)};
    if (m.size() != 2) continue;
    pads[static_cast<std::size_t>(m.begin()->first)][1].push_back(m.begin()->second);
    pads[static_cast<std::size_t>(m.rbegin()->first)][0].push_back(m.rbegin()->second);
  }
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  for (Id net = 0; net < static_cast<Id>(d.num_nets()); ++net) {
    if (d.net_pins(net).size() < 2) continue;
    w.clear();
    v.clear();
    r.net_shapes(d, net, w, &v);
    const bool check = d.net_pins(net).size() <= 200;
    Point first;
    int layer = -1;  // of the net's first pin; pins on one spot need no metal
    for (Id p : d.net_pins(net)) {
      const auto boxes = d.pin_shapes()->of(d.pin(p).shape);
      if (boxes.empty()) {
        ++points;
        continue;
      }
      const PinSpot s = pin_spot(t, pin_location(d, p), boxes);
      ++n[s.layer][static_cast<std::size_t>(2 * s.fit + s.fits)];
      const auto on = [&](const WireSegment& q) {
        return q.layer == s.layer && s.at.x >= q.a.x && s.at.x <= q.b.x && s.at.y >= q.a.y && s.at.y <= q.b.y;
      };
      // A via on the pin: does any via type of the LEF fit inside it?
      for (const bool up : {false, true}) {
        if (std::none_of(v.begin(), v.end(), [&](const ViaShape& q) { return q.at == s.at && (up ? q.from <= s.layer && q.to > s.layer : q.from < s.layer && q.to >= s.layer); })) continue;
        const Point o = s.at - pin_location(d, p);
        const auto& pp = pads[static_cast<std::size_t>(s.layer)][up];
        ++ends;
        if (std::none_of(pp.begin(), pp.end(), [&](const Rect& q) { return covered({q.xlo + o.x, q.ylo + o.y, q.xhi + o.x, q.yhi + o.y}, s.layer, boxes); }))
          ++out, ++sticks[s.layer];
      }
      const bool here = layer < 0 || (s.at == first && s.layer == layer);
      if (layer < 0) first = s.at, layer = s.layer;
      if (here && w.empty() && v.empty()) continue;
      lost += check && std::none_of(v.begin(), v.end(), [&](const ViaShape& q) { return q.at == s.at && q.from <= s.layer && q.to >= s.layer; }) &&
              std::none_of(w.begin(), w.end(), on);
    }
  }
  std::printf("pins: %zu points, %zu not joined on their layer. In a shape narrower than a wire / wider\n", points, lost);
  for (const auto& [l, c] : n)
    std::printf("  %-8s crossing %zu / %zu   one track %zu / %zu   none %zu / %zu\n",
                g.stack().layers[static_cast<std::size_t>(l)].name.c_str(), c[4], c[5], c[2], c[3], c[0], c[1]);
  if (!lib.vias.empty()) {
    std::printf("vias: %zu end on a pin; at %zu no via of the LEF fits inside the pin", ends, out);
    for (const auto& [l, c] : sticks) std::printf(", %s %zu", g.stack().layers[static_cast<std::size_t>(l)].name.c_str(), c);
    std::printf("\n");
  }
}

/// Small changes, `samples` different ones of each size: the time and the
/// overflow of a single one depend much on where it happens to be.
void sample_changes(Design& d, GlobalRouter& r, unsigned seed, int samples) {
  std::mt19937 rng(seed);
  std::vector<Id> nets, cells;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
    if (!d.net(n).removed && d.net_pins(n).size() >= 2) nets.push_back(n);
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c)
    if (d.cell(c).movable() && !d.cell(c).is_macro) cells.push_back(c);
  d.set_tracking(true);
  r.attach(d);
  d.flush();
  r.update(d);
  const BinGrid g = r.gcell_grid(d);
  const double before = r.stats().total_overflow, wl = r.stats().wirelength;
  std::uniform_int_distribution<Dbu> dx(-2 * g.bin_width(), 2 * g.bin_width()), dy(-2 * g.bin_height(), 2 * g.bin_height());
  std::printf("\n%d different changes of each size, each rolled back\n%-14s %8s %9s %9s %9s %14s %12s %10s\n", samples, "", "count",
              "mean ms", "median", "worst", "mean overflow", "worst", "wl delta %");
  for (const bool move : {false, true})
    for (const int k : {1, 10, 100, 1000}) {
      const std::vector<Id>& from = move ? cells : nets;
      if (from.size() < static_cast<std::size_t>(k)) continue;
      std::vector<double> ms, of;
      double more = 0.0;
      for (int i = 0; i < samples; ++i) {
        RerouteRequest req;
        Transaction tx(d);
        r.begin_trial();
        for (int j = 0; j < k; ++j) {
          const Id id = from[std::uniform_int_distribution<std::size_t>(0, from.size() - 1)(rng)];
          if (!move) {
            req.nets.push_back(id);
            continue;
          }
          const Rect& die = d.die();
          const Cell& c = d.cell(id);
          d.move_cell(id, {std::clamp(c.loc.x + dx(rng), die.xlo, die.xhi - c.width), std::clamp(c.loc.y + dy(rng), die.ylo, die.yhi - c.height)});
        }
        d.flush();
        const auto t0 = Clock::now();
        if (move) r.update(d);
        else r.reroute(d, req);
        ms.push_back(ms_since(t0));
        const GlobalRouteResult s = r.stats();
        of.push_back(s.total_overflow - before);
        more += s.wirelength - wl;
        tx.rollback();
        d.flush();
        r.rollback_trial();
        r.update(d);
      }
      std::sort(ms.begin(), ms.end());
      const auto mean = [&](const std::vector<double>& v) { return std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size()); };
      std::printf("%-14s %8d %9.2f %9.2f %9.2f %+14.2f %+12.1f %10.4f\n", move ? "cells moved" : "nets rerouted", k, mean(ms), ms[ms.size() / 2], ms.back(),
                  mean(of), *std::max_element(of.begin(), of.end()), wl > 0 ? 100.0 * more / samples / wl : 0.0);
    }
}

struct GridBox {
  int x0 = 1 << 30, y0 = 1 << 30, x1 = -1, y1 = -1;
  void add(std::pair<int, int> p) {
    x0 = std::min(x0, p.first), x1 = std::max(x1, p.first);
    y0 = std::min(y0, p.second), y1 = std::max(y1, p.second);
  }
  int length() const { return x1 - x0 + y1 - y0; }
};

/// Whether nets with a layer range got their layers, and what it cost them and the others.
void report_groups(const Design& d, const GlobalRouter& r) {
  const auto s = r.range_stats(d);
  if (s.nets == 0) return;
  double edges[2] = {}, boxes[2] = {};
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    if (d.net(n).removed || r.net_edges(n).empty()) continue;
    GridBox b;
    for (Id p : d.net_pins(n)) b.add(r.graph()->grid().bin_of(pin_location(d, p)));
    edges[d.nets()[static_cast<std::size_t>(n)].has_layers()] += static_cast<double>(r.net_edges(n).size());
    boxes[d.nets()[static_cast<std::size_t>(n)].has_layers()] += b.length();
  }
  std::printf("  layer group: %zu of %zu nets with wire elsewhere, %.3f%% of their wire; length / half-perimeter: group %.4f, others %.4f\n", s.nets_outside, s.nets,
              100.0 * static_cast<double>(s.edges_outside) / static_cast<double>(std::max<std::size_t>(1, s.edges)), edges[1] / boxes[1], edges[0] / boxes[0]);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s <input> [--place] [--save out.hdb] [--gcell-rows R] [--threads 1,4,0] [--seed S]\n"
                 "       [--inc-penalty P] [--repair-iters N] [--skip-sweep] [--samples N]\n"
                 "       [--full-only] [--iters N] [--stall N] [--first-layer L]\n"
                 "       [--overlap W] [--steiner] [--layer-group PERCENT] [--group-priority off|first|together]\n",
                 argv[0]);
    return 2;
  }
  log::set_level("", log::Level::Warn);
  std::string input = argv[1], save;
  bool place = false, skip_sweep = false, full_only = false;
  int samples = 0;
  int iters = -1, stall = -1, first_layer = -1;
  double gcell_rows = 6.0;
  std::vector<int> threads = {1, 4, 0};
  unsigned seed = 5;
  double inc_penalty = -1.0;
  int repair_iters = -1;
  double overlap = 0.0;
  bool steiner = false;
  double layer_group = 0.0;
  std::string group_priority = "together";
  for (int i = 2; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--place")) place = true;
    else if (!std::strcmp(argv[i], "--save") && i + 1 < argc) save = argv[++i];
    else if (!std::strcmp(argv[i], "--gcell-rows") && i + 1 < argc) gcell_rows = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--threads") && i + 1 < argc) threads = parse_list(argv[++i]);
    else if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) seed = static_cast<unsigned>(std::atoi(argv[++i]));
    else if (!std::strcmp(argv[i], "--inc-penalty") && i + 1 < argc) inc_penalty = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--repair-iters") && i + 1 < argc) repair_iters = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--skip-sweep")) skip_sweep = true;
    else if (!std::strcmp(argv[i], "--samples") && i + 1 < argc) samples = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--overlap") && i + 1 < argc) overlap = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--layer-group") && i + 1 < argc) layer_group = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--group-priority") && i + 1 < argc) group_priority = argv[++i];
    else if (!std::strcmp(argv[i], "--steiner")) steiner = true;
    else if (!std::strcmp(argv[i], "--full-only")) full_only = true;
    else if (!std::strcmp(argv[i], "--iters") && i + 1 < argc) iters = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--stall") && i + 1 < argc) stall = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--first-layer") && i + 1 < argc) first_layer = std::atoi(argv[++i]);
  }
  auto t0 = Clock::now();
  Design d = io::is_design_file(input) ? io::load_design(input) : io::load_input(input);
  std::size_t movable = 0, placed = 0;
  for (const Cell& c : d.cells()) {
    movable += c.movable();
    placed += c.movable() && c.placed;
  }
  std::printf("design %s: %zu cells (%zu movable, %zu placed), %zu nets, load %.0f ms, %d threads available\n",
              d.name().c_str(), d.num_cells(), movable, placed, d.num_nets(), ms_since(t0), par::hardware_threads());
  if (place || placed < movable / 2) {
    t0 = Clock::now();
    FlowOptions fo;
    fo.run_routing = false;
    fo.report_qor = false;
    const FlowReport r = run_flow(d, fo);
    std::printf("placed in %.2f s, HPWL %.6g\n", ms_since(t0) / 1000.0, r.placement.hpwl);
    if (!save.empty()) {
      io::save_design(d, save);
      std::printf("saved %s\n", save.c_str());
    }
  }
  d.flush();
  std::printf("HPWL %.6g\n\n", total_hpwl(d));

  GlobalRouterOptions ro;
  ro.gcell_rows = gcell_rows;
  if (inc_penalty >= 0) ro.incremental_penalty = inc_penalty;
  if (repair_iters >= 0) ro.repair_iterations = repair_iters;

  ro.pattern_overlap = overlap >= 0;
  ro.pattern_congestion = std::max(overlap, 0.0);
  if (iters >= 0) ro.max_iterations = iters;
  if (stall >= 0) ro.stall_iterations = stall;
  if (first_layer >= 0) ro.bottom_routing_layer = std::to_string(first_layer + 1);

  ro.layer_group_priority = group_priority == "off" ? LayerGroupPriority::Off : group_priority == "first" ? LayerGroupPriority::First : LayerGroupPriority::Together;
  if (layer_group > 0) {
    const GlobalRouter probe(ro);
    const RouteGraph g = probe.empty_graph(d);
    const int top = std::max(g.h_layers().back(), g.v_layers().back());
    std::vector<Id> longer;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
      if (d.net(n).removed || d.net_pins(n).size() < 2) continue;
      GridBox b;
      for (Id p : d.net_pins(n)) b.add(g.grid().bin_of(pin_location(d, p)));
      if (b.length() >= 8) longer.push_back(n);
    }
    const double want = std::min(static_cast<double>(longer.size()), layer_group / 100.0 * static_cast<double>(d.num_nets()));
    std::shuffle(longer.begin(), longer.end(), std::mt19937(seed));
    longer.resize(static_cast<std::size_t>(want));
    for (Id n : longer) d.set_net_layers(n, top - 1, top);
    d.flush();
    std::printf("layer group: %zu nets on the two highest layers, priority %s\n", longer.size(), group_priority.c_str());
  }

  // --- Full route: threads -------------------------------------------------------
  std::printf("full route, %.1f rows per GCell\n", gcell_rows);
  std::printf("%8s %8s %10s %10s %10s %8s %12s %10s %5s  %s\n", "threads", "grid", "total ms", "pattern", "rrr", "pins", "wirelength",
              "overflow", "iter", "vias / 3-D overflow / route hash");
  GlobalRouter best(ro);
  for (int t : threads) {
    par::set_num_threads(t);
    GlobalRouter r(ro);
    t0 = Clock::now();
    GlobalRouteResult res;
    if (!steiner) {
      res = r.route(d);
    } else {
      const GlobalRouteResult tree = r.run_stage(d, RouteStage::Steiner), pat = r.run_stage(d, RouteStage::Pattern);
      const GlobalRouteResult rrr = r.run_stage(d, RouteStage::RipupReroute);
      res = r.run_stage(d, RouteStage::LayerAssign);
      res.iterations = rrr.iterations;
      res.stages.insert(res.stages.end(), pat.stages.begin(), pat.stages.end());
      res.stages.insert(res.stages.end(), rrr.stages.begin(), rrr.stages.end());
      std::printf("  trees: length %.6g, spanning %.6g; %zu points, %zu moved, %zu dropped (blocked); pattern: %zu moved, %zu dropped\n",
                  tree.wirelength, tree.spanning_length, tree.steiner_points, tree.steiner_moved, tree.steiner_dropped,
                  pat.steiner_moved, pat.steiner_dropped);
    }
    const double ms = ms_since(t0);
    auto sec = [&](const char* k) {
      for (const par::StageTime& s : res.stages)
        if (s.name == k) return s.wall_s * 1000.0;
      return 0.0;
    };
    std::printf("%8d %4dx%-4d %10.1f %10.1f %10.1f %8.1f %12.6g %10.4g %5d  %llu / %.4g / %016llx\n", par::num_threads(),
                r.graph()->nx(), r.graph()->ny(), ms, sec("pattern route"), sec("rip-up and reroute"), sec("pin connections"), res.wirelength,
                res.total_overflow, res.iterations, static_cast<unsigned long long>(res.vias), res.layer_overflow,
                static_cast<unsigned long long>(route_hash(d, r)));
    report_groups(d, r);
    if (t == threads.back()) best = std::move(r);
  }
  report_tracks(d, best);
  report_pins(d, best, read_vias(input));
  if (full_only) return 0;
  // GCell size sweep at the last thread count.
  std::printf("\nGCell size (threads %d)\n", par::num_threads());
  for (double rows : skip_sweep ? std::vector<double>{} : std::vector<double>{3.0, 4.0, 6.0, 10.0}) {
    GlobalRouterOptions o = ro;
    o.gcell_rows = rows;
    GlobalRouter r(o);
    t0 = Clock::now();
    const GlobalRouteResult res = r.route(d);
    std::printf("  %4.1f rows: %4dx%-4d %9.1f ms  wirelength %.6g  overflow %.4g (%zu edges)  vias %llu  iter %d\n",
                rows, r.graph()->nx(), r.graph()->ny(), ms_since(t0), res.wirelength, res.total_overflow,
                res.overflow_edges, static_cast<unsigned long long>(res.vias), res.iterations);
  }

  GlobalRouter& r = best;
  if (samples > 0) {
    sample_changes(d, r, seed, samples);
    return 0;
  }
  const GlobalRouteResult base = r.stats();
  std::mt19937 rng(seed);
  std::vector<Id> live;
  for (std::size_t n = 0; n < d.num_nets(); ++n)
    if (!d.net(static_cast<Id>(n)).removed && d.net_pins(static_cast<Id>(n)).size() >= 2) live.push_back(static_cast<Id>(n));
  const std::size_t N = live.size();
  auto ladder = [](std::size_t n) {
    std::vector<std::size_t> v;
    for (std::size_t k : {std::size_t{1}, std::size_t{10}, std::size_t{100}, std::size_t{1000}, n / 100, n / 10, n / 2})
      if (k > 0 && k <= n && (v.empty() || k > v.back())) v.push_back(k);
    return v;
  };
  const std::vector<std::size_t> scales = ladder(N);

  // --- Reroute k random nets ---------------------------------------------------
  std::printf("\nreroute k random nets (rip up + A*), then repair; rolled back after each\n");
  std::printf("%10s %12s %12s %12s %12s %14s %10s\n", "k", "reroute ms", "+repair ms", "us/net", "rollback ms",
              "overflow", "wl delta %");
  for (std::size_t k : scales) {
    if (k == 0 || k > N) continue;
    std::vector<Id> pick = live;
    std::shuffle(pick.begin(), pick.end(), rng);
    pick.resize(k);
    RerouteRequest req;
    req.nets = pick;
    req.repair = false;  // timed without report: totals are measured outside
    r.begin_trial();
    t0 = Clock::now();
    const RerouteResult a = r.reroute(d, req);
    const double ms_a = ms_since(t0);
    t0 = Clock::now();
    r.rollback_trial();
    const double ms_rb = ms_since(t0);
    req.repair = true;
    r.begin_trial();
    t0 = Clock::now();
    r.reroute(d, req);
    const double ms_b = ms_since(t0);
    const GlobalRouteResult after = r.stats();
    r.rollback_trial();
    std::printf("%10zu %12.3f %12.3f %12.2f %12.3f %6.4g->%-7.4g %10.3f\n", k, ms_a, ms_b, 1000.0 * ms_a / k, ms_rb,
                base.total_overflow, after.total_overflow,
                base.wirelength > 0 ? 100.0 * (after.wirelength - base.wirelength) / base.wirelength : 0.0);
    (void)a;
  }

  // --- Cell moves + update() ---------------------------------------------------
  std::printf("\nmove k random std cells by up to 2 GCells, flush, update() (tracking on, attached)\n");
  std::printf("%10s %10s %12s %12s %12s %14s\n", "k", "nets", "update ms", "no-op ms", "rollback ms", "overflow");
  d.set_tracking(true);
  r.attach(d);
  d.flush();
  r.update(d);  // consume the attach's "all"
  const BinGrid g = r.gcell_grid(d);
  std::vector<Id> cells;
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c)
    if (d.cell(c).movable() && !d.cell(c).is_macro) cells.push_back(c);
  for (std::size_t k : ladder(cells.size() / 5)) {
    if (k == 0 || k > cells.size()) continue;
    std::vector<Id> pick = cells;
    std::shuffle(pick.begin(), pick.end(), rng);
    pick.resize(k);
    std::uniform_int_distribution<Dbu> dx(-2 * g.bin_width(), 2 * g.bin_width()), dy(-2 * g.bin_height(), 2 * g.bin_height());
    Transaction tx(d);
    r.begin_trial();
    for (Id c : pick) {
      const Rect& die = d.die();
      const Cell& cell = d.cell(c);
      d.move_cell(c, {std::clamp(cell.loc.x + dx(rng), die.xlo, die.xhi - cell.width),
                      std::clamp(cell.loc.y + dy(rng), die.ylo, die.yhi - cell.height)});
    }
    d.flush();
    t0 = Clock::now();
    const RerouteResult u = r.update(d);
    const double ms_u = ms_since(t0);
    const double after_overflow = r.stats().total_overflow;
    t0 = Clock::now();
    r.update(d);
    const double ms_noop = ms_since(t0);
    tx.rollback();
    d.flush();
    t0 = Clock::now();
    r.rollback_trial();
    const double ms_rb = ms_since(t0);
    r.update(d);  // nothing to do after the rollback
    std::printf("%10zu %10zu %12.3f %12.3f %12.3f %6.4g->%-7.4g\n", k, u.nets_rerouted, ms_u, ms_noop, ms_rb,
                base.total_overflow, after_overflow);
  }
  {
    // update() without attach: scans every net's pin key.
    GlobalRouter scan = r;
    t0 = Clock::now();
    scan.update(d);
    std::printf("update() with no changes, not attached (scans all %zu nets): %.3f ms\n", d.num_nets(), ms_since(t0));
  }
  r.detach();

  // --- Region reroute -----------------------------------------------------------
  std::printf("\nregion reroute (every net with a pin or route in the region; only route edges inside change)\n");
  for (int parts : {16, 8, 4, 2}) {
    const Rect& die = d.die();
    const Dbu w = die.width() / parts, h = die.height() / parts;
    const Rect area{die.xlo + (parts / 2) * w - w / 2, die.ylo + (parts / 2) * h - h / 2,
                    die.xlo + (parts / 2) * w + w / 2, die.ylo + (parts / 2) * h + h / 2};
    // Each from the same full route (a copy: rollback keeps the history).
    GlobalRouter first = r, both = r;
    const RerouteResult f = first.reroute_region(d, area, false, nullptr, true);
    t0 = Clock::now();
    both.reroute_region(d, area, true);
    const double ms = ms_since(t0);
    std::printf("  1/%-3d of the die side: %8zu nets  %10.3f ms  overflow in region %.4g -> %.4g, repaired %.4g  "
                "(whole design %.6g -> %.6g)\n",
                parts, f.nets_rerouted, ms, r.overflow_in(area), first.overflow_in(area), both.overflow_in(area),
                r.stats().total_overflow, both.stats().total_overflow);
  }
  return 0;
}
