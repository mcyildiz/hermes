// Global router: full route, negotiated congestion, incremental reroute of
// nets and regions, change-tracking updates, trials, cancellation, 3-D usage.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <numeric>
#include <random>
#include <string_view>
#include <thread>
#include <vector>

#include "hermes/config/config.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/job.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/place/incremental_placer.hpp"
#include "hermes/place/congestion.hpp"
#include "hermes/place/legalizer.hpp"
#include "hermes/place/placer.hpp"
#include "hermes/qor/qor.hpp"
#include "hermes/route/global_router.hpp"
#include "hermes/route/pin_access.hpp"
#include "hermes/route/tracks.hpp"
#include "../src/route/net_tree.hpp"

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

// Uniform cells on a die, nets of 2-5 pins within `radius` of a seed cell.
inline hermes::Design local_design(int cells, double radius_frac, hermes::Dbu pitch, unsigned seed) {
  using namespace hermes;
  std::mt19937 rng(seed);
  Design d("local");
  const Dbu side = 1000 * static_cast<Dbu>(std::sqrt(double(cells)) * 4);
  d.set_die({0, 0, side, side});
  d.set_row_height(1000);
  // Plain modulo instead of std distributions: same design with libstdc++ and libc++.
  auto u = [&](std::mt19937&) { return static_cast<Dbu>(rng() % static_cast<std::uint32_t>(side - 2000 + 1)); };
  std::vector<Point> loc(cells);
  for (int i = 0; i < cells; ++i) {
    const Id c = d.add_cell("c" + std::to_string(i), 2000, 1000);
    loc[i] = {u(rng), u(rng) / 1000 * 1000};
    d.move_cell(c, loc[i]);
  }
  // Spatial buckets to find neighbours.
  const int B = std::max(1, static_cast<int>(std::sqrt(double(cells)) / 2));
  std::vector<std::vector<int>> bucket(B * B);
  auto bk = [&](Point p) { int x = std::min<int>(B - 1, p.x * B / side), y = std::min<int>(B - 1, p.y * B / side); return y * B + x; };
  for (int i = 0; i < cells; ++i) bucket[bk(loc[i])].push_back(i);
  const Dbu R = static_cast<Dbu>(radius_frac * side);
  auto pc = [&](std::mt19937&) { return static_cast<int>(rng() % static_cast<std::uint32_t>(cells)); };
  auto np = [&](std::mt19937&) { return 2 + static_cast<int>(rng() % 4); };
  for (int n = 0; n < cells; ++n) {
    const Id net = d.add_net("n" + std::to_string(n));
    const int a = pc(rng);
    d.connect(a, net, "Z", {1000, 500}, PinDir::Output);
    const int k = np(rng);
    for (int j = 1; j < k; ++j) {
      auto off = [&](std::mt19937&) { return static_cast<Dbu>(rng() % static_cast<std::uint32_t>(2 * R + 1)) - R; };
      const Point q{std::clamp<Dbu>(loc[a].x + off(rng), 0, side - 1), std::clamp<Dbu>(loc[a].y + off(rng), 0, side - 1)};
      const auto& b = bucket[bk(q)];
      if (b.empty()) continue;
      const int c = b[rng() % b.size()];
      if (c != a) d.connect(c, net, "A" + std::to_string(j), {500, 500});
    }
  }
  if (pitch > 0) {
    std::vector<RoutingLayer> ls;
    for (int i = 0; i < 6; ++i)
      ls.push_back({"M" + std::to_string(i + 1), i % 2 == 0 ? LayerDir::Horizontal : LayerDir::Vertical, pitch * (i >= 3 ? 2 : 1), 0, 0});
    d.set_routing_layers(ls);
  }
  d.flush();
  return d;
}

/// Local nets (2-5 pins within 2% of the die side); `pitch` sets the track
/// pitch of a 6-layer stack: 900 is mildly congested, 1300 congested.
Design make(int cells, Dbu pitch = 900, unsigned seed = 1) { return local_design(cells, 0.02, pitch, seed); }

GlobalRouterOptions opts(int grid = 0) {
  GlobalRouterOptions o;
  o.grid_x = o.grid_y = grid;  // 0: auto (6 rows per GCell)
  return o;
}

/// The same without the tracks that vias take on layers they pass through.
GlobalRouterOptions opts_wires_only() {
  GlobalRouterOptions o = opts();
  o.stacked_via_tracks = false;
  return o;
}

/// The same without short wires on M1: the route reaches every pin's GCell.
GlobalRouterOptions opts_no_m1() {
  GlobalRouterOptions o = opts();
  o.direct_pin_connection_gcells = 0.0;
  return o;
}

std::vector<int> pin_nodes(const Design& d, const RouteGraph& g, Id n) {
  std::vector<int> v;
  for (Id p : d.net_pins(n)) {
    const auto [x, y] = g.grid().bin_of(pin_location(d, p));
    v.push_back(g.node(x, y));
  }
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
  return v;
}

bool local_net_ok(const Design& d, Id net, const std::vector<WireSegment>& w, const std::vector<ViaShape>& v, const TrackMap* t = nullptr);

/// The net's route edges connect its pin GCells. Pins of GCells they do not
/// reach are joined by real wires, below the routing layers.
bool connected(const Design& d, const GlobalRouter& r, Id n) {
  const RouteGraph& g = *r.graph();
  auto pins = pin_nodes(d, g, n);
  if (pins.size() < 2) return r.net_edges(n).empty();
  std::set<int> reached;
  for (std::uint32_t e : r.net_edges(n)) reached.insert({g.ends(e).first, g.ends(e).second});
  if (std::erase_if(pins, [&](int q) { return !reached.count(q); }) > 0) {
    const TrackMap t(d, g.stack(), g.h_layers(), g.v_layers());
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    r.net_shapes(d, n, w, &v);
    if (std::none_of(w.begin(), w.end(), [&](const WireSegment& q) { return q.layer < t.jog; }) || !local_net_ok(d, n, w, v, &t)) return false;
    if (pins.empty()) return r.net_edges(n).empty();
  }
  std::vector<int> par(g.num_nodes());
  std::iota(par.begin(), par.end(), 0);
  auto find = [&](int a) {
    while (par[static_cast<std::size_t>(a)] != a) a = par[static_cast<std::size_t>(a)] = par[static_cast<std::size_t>(par[static_cast<std::size_t>(a)])];
    return a;
  };
  for (std::uint32_t e : r.net_edges(n)) {
    const auto [a, b] = g.ends(e);
    par[static_cast<std::size_t>(find(a))] = find(b);
  }
  for (int p : pins)
    if (find(p) != find(pins[0])) return false;
  return true;
}

bool all_connected(const Design& d, const GlobalRouter& r) {
  for (std::size_t n = 0; n < d.num_nets(); ++n)
    if (!d.net(static_cast<Id>(n)).removed && !connected(d, r, static_cast<Id>(n))) {
      std::fprintf(stderr, "  net %zu not connected\n", n);
      return false;
    }
  return true;
}

/// Graph usage (2-D and per layer) equals the sum of the nets' routes.
bool usage_consistent(const Design& d, const GlobalRouter& r) {
  const RouteGraph& g = *r.graph();
  std::vector<int> use(g.num_edges(), 0);
  std::vector<std::vector<int>> lu(static_cast<std::size_t>(g.num_layers()), std::vector<int>(g.num_edges(), 0));
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    const auto E = r.net_edges(static_cast<Id>(n));
    const auto L = r.net_layers(static_cast<Id>(n));
    if (E.size() != L.size()) return false;
    for (std::size_t k = 0; k < E.size(); ++k) {
      if (k && E[k] <= E[k - 1]) return false;  // sorted, distinct
      ++use[E[k]];
      if (L[k] != 0xff) ++lu[L[k]][E[k]];
    }
  }
  for (std::uint32_t e = 0; e < g.num_edges(); ++e) {
    if (use[e] != g.use(e)) return false;
    for (int l : g.layers_of(e))
      if (lu[static_cast<std::size_t>(l)][e] != g.layer_use(l, e)) return false;
  }
  return true;
}

std::vector<std::vector<std::uint32_t>> routes(const Design& d, const GlobalRouter& r) {
  std::vector<std::vector<std::uint32_t>> v(d.num_nets());
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    const auto e = r.net_edges(static_cast<Id>(n));
    v[n].assign(e.begin(), e.end());
  }
  return v;
}

/// First cell at or after `c` with a pin on a net that has a route.
Id routed_cell(const Design& d, const GlobalRouter& r, Id c) {
  for (;; ++c) {
    for (Id p : d.cell_pins(c))
      if (d.pin(p).net != kInvalidId && !r.net_edges(d.pin(p).net).empty()) return c;
  }
}

// --- Tests -----------------------------------------------------------------------

void test_capacity_snaps_blocked_gcells() {
  // Two overlapping macros over the same GCell: blocked fraction >= 1, and
  // float sums just below 1 must give exactly 0, not ~1e-6 tracks.
  Design d("snap");
  d.set_die({0, 0, 3000, 3000});
  d.set_row_height(100);
  for (int i = 0; i < 3; ++i) {
    const Id m = d.add_cell("m" + std::to_string(i), 1000, 1000, true);
    d.move_cell(m, {0, 0});
  }
  d.flush();
  RouteUsageOptions o;
  o.grid_x = o.grid_y = 3;
  const LayerStack st = layer_stack_for(d, o);
  const auto cap = layer_capacity(d, st, BinGrid(d.die(), 3, 3), o);
  for (int l = 0; l < 4; ++l) CHECK(cap[static_cast<std::size_t>(l)][0] == 0.0f);
  CHECK(cap[4][0] > 0.0f);
  CHECK(cap[1][4] > 0.0f);
}

/// 10 GCells of 1000 along M2, each with 10 tracks (50, 150, ... 950). M2:
/// width 50, spacing 50, end-of-line spacing 60, shortest wire 400.
Design pg_design(std::vector<Rect> m2, bool with_tracks = true) {
  Design d("pg");
  d.set_die({0, 0, 10000, 1000});
  d.set_row_height(100);
  RoutingLayer m;
  m.name = "M1";
  m.dir = LayerDir::Vertical;
  m.pitch = 100;
  m.width = m.spacing = 50;
  m.eol_spacing = 60;
  m.min_area = 50 * 400;
  std::vector<RoutingLayer> layers{m, m, m, m};
  layers[2].name = "M3";
  layers[3].name = "M4";
  layers[1].name = "M2";
  layers[1].dir = LayerDir::Horizontal;
  d.set_routing_layers(layers);
  if (with_tracks) {
    TrackGrid t;
    t.layer = 1;
    t.dir = LayerDir::Horizontal;
    t.start = 50;
    t.step = 100;
    t.count = 10;
    d.set_tracks({t});
  }
  auto pg = std::make_shared<PgNetwork>();
  pg->nets.push_back({"VDD", PgNetwork::Use::Power});
  for (const Rect& r : m2) pg->wires.push_back({r, 0, 1});
  d.set_pg(pg);
  return d;
}
std::vector<float> m2_capacity(const Design& d, RouteUsageOptions o = {}) {
  o.grid_x = 10;
  o.grid_y = 1;
  return layer_capacity(d, layer_stack_for(d, o), BinGrid(d.die(), 10, 1), o)[1];
}
bool near(double a, double b) { return std::abs(a - b) < 1e-3; }

void test_pg_blocks_tracks() {
  // A rail between tracks 450 and 550 blocks both; metal inside it is free.
  const Rect rail{0, 475, 10000, 525};
  CHECK(near(m2_capacity(pg_design({rail}))[1], 8));
  CHECK(near(m2_capacity(pg_design({rail, rail, {1200, 480, 1400, 520}}))[1], 8));
  // An enclosure sticking out blocks 350 and 650 as well, for the half GCell
  // it is in: a wire from the other side can still end before it.
  const auto cap = m2_capacity(pg_design({rail, {1200, 400, 1300, 600}}));
  CHECK(near(cap[0], 8) && near(cap[1], 8 - 2 * 0.5) && near(cap[2], 8));
  // In the middle it cuts both halves; two in one half cut it once.
  CHECK(near(m2_capacity(pg_design({{1450, 540, 1550, 560}}))[1], 9));
  CHECK(near(m2_capacity(pg_design({{1100, 540, 1150, 560}, {1300, 540, 1350, 560}}))[1], 9.5));
  // Exactly minimum spacing to a track is legal: 50 / 2 + 50 = 75.
  CHECK(near(m2_capacity(pg_design({{0, 525, 10000, 575}}))[1], 9));
  CHECK(near(m2_capacity(pg_design({{0, 524, 10000, 576}}))[1], 7));
  CHECK(near(m2_capacity(pg_design({{0, 525, 10000, 576}}))[1], 8));
  CHECK(near(m2_capacity(pg_design({{0, 525, 10000, 625}}))[1], 8));
  // Two rails with one track between them, legal for a wire: it stays.
  CHECK(near(m2_capacity(pg_design({{0, 425, 10000, 475}, {0, 625, 10000, 675}}))[1], 8));
  // Without DEF TRACKS: length over pitch. [474, 526] +- 75 is 201 positions.
  CHECK(near(m2_capacity(pg_design({{0, 475, 10000, 525}}, false))[1], 10 - 1.99));
}

void test_pg_gaps_along_tracks() {
  // Via enclosures on the track at 550, in the first halves of GCells 1 and
  // 2. The gap between them has the second half of GCell 1.
  const auto two = [](Dbu gap) { return pg_design({{1190, 540, 1290, 560}, {1290 + gap, 540, 1390 + gap, 560}}); };
  RouteUsageOptions o;
  CHECK(o.pg_mar_factor == 2.0 && GlobalRouterOptions{}.pg_mar_factor == 2.0);
  // Default: closed below 2 * 60 + 2 * 400 = 920.
  CHECK(near(m2_capacity(two(919), o)[1], 9) && near(m2_capacity(two(919), o)[2], 9.5));
  CHECK(near(m2_capacity(two(920), o)[1], 9.5) && near(m2_capacity(two(920), o)[2], 9.5));
  // The factor scales the wire length only: 2 * 60 + 1.75 * 400 = 820.
  o.pg_mar_factor = 1.75;
  CHECK(near(m2_capacity(two(819), o)[1], 9));
  CHECK(near(m2_capacity(two(820), o)[1], 9.5));
  o.pg_mar_factor = 2.0;
  // PG metal over a macro that blocks the layer is not counted twice.
  // The macro covers GCell 0 and the first half of GCell 1.
  Design m = pg_design({{0, 475, 10000, 525}});
  const Id c = m.add_cell("ram", 1500, 1000, true);
  m.move_cell(c, {0, 0});
  m.flush();
  o.macro_blocked_layers = 2;
  const auto cap = m2_capacity(m, o);
  CHECK(cap[0] == 0.0f && near(cap[1], 5 - 2 * 0.5) && near(cap[2], 8));
}

/// pg_design() with a macro of 3000 x 1000 at (2000, 0) that has these shapes.
Design obs_design(std::vector<MasterShapes::Shape> shapes, std::vector<Rect> pg = {}, bool has_obs = true, Orient o = Orient::N) {
  Design d = pg_design(pg);
  const Id c = d.add_cell("ram", 3000, 1000, true);
  d.set_cell_master(c, "RAM");
  auto ms = std::make_shared<MasterShapes>();
  ms->masters.resize(d.master_names().size());
  auto& m = ms->masters[static_cast<std::size_t>(d.cell_master_ids()[static_cast<std::size_t>(c)])];
  m.width = 3000;
  m.height = 1000;
  m.has_obs = has_obs;
  m.end = static_cast<std::uint32_t>(shapes.size());
  ms->shapes = std::move(shapes);
  PgNetwork::SpacingTable t;  // 150 next to metal wider than 40
  t.widths = {0, 40};
  t.lengths = {0};
  t.spacing = {50, 150};
  ms->spacing.assign(4, t);
  d.set_master_shapes(ms);
  d.move_cell(c, {2000, 0});
  d.set_orient(c, o);
  d.flush();
  return d;
}

// Obstructions of a macro block tracks shape by shape, each with its spacing.
void test_obstructions_block_tracks() {
  const auto edges = [](const Design& d, int layer) {
    RouteUsageOptions o;
    std::vector<std::vector<float>> e;
    layer_capacity(d, layer_stack_for(d, o), BinGrid(d.die(), 10, 1), o, &e);
    return e[static_cast<std::size_t>(layer)];
  };
  // Between tracks 450 and 550: both are closer than 50 / 2 + 50. Not the
  // whole macro, and no other layer.
  const Rect bar{100, 475, 2900, 525};
  const Design d = obs_design({{bar, 1}});
  auto cap = m2_capacity(d);
  CHECK(near(cap[1], 10) && near(cap[3], 8) && near(cap[5], 10));
  // It starts and ends within GCells 2 and 4: wires can come up to it there,
  // but none passes.
  CHECK(near(cap[2], 9) && near(cap[4], 9));
  auto e = edges(d, 1);
  CHECK(near(e[1], 10) && near(e[2], 8) && near(e[3], 8) && near(e[4], 10) && e[9] == 0.0f);
  const RouteUsageOptions o;
  CHECK(layer_capacity(d, layer_stack_for(d, o), BinGrid(d.die(), 10, 1), o)[2] ==
        layer_capacity(pg_design({}), layer_stack_for(d, o), BinGrid(d.die(), 10, 1), o)[2]);
  // Rules: spacing by real width (150), DESIGNRULEWIDTH, SPACING.
  CHECK(near(m2_capacity(obs_design({{bar, 1, -1}}))[3], 6));
  CHECK(near(m2_capacity(obs_design({{bar, 1, 41}}))[3], 6) && near(m2_capacity(obs_design({{bar, 1, 40}}))[3], 8));
  CHECK(near(m2_capacity(obs_design({{bar, 1, 0, 0}}))[3], 10) && near(m2_capacity(obs_design({{bar, 1, 0, 150}}))[3], 6));
  // Power/ground metal and obstructions on the same tracks count once.
  cap = m2_capacity(obs_design({{bar, 1}, {bar, 1}, {{0, 480, 3000, 520}, 1}}, {{0, 475, 10000, 525}}));
  CHECK(near(cap[3], 8) && near(cap[7], 8));
  // The shapes turn with the cell: tracks 50 and 150 in GCell 2, or 850 and
  // 950 in GCell 4.
  const std::vector<MasterShapes::Shape> corner{{{100, 75, 900, 125}, 1}};
  cap = m2_capacity(obs_design(corner));
  CHECK(near(cap[2], 8) && near(cap[4], 10));
  cap = m2_capacity(obs_design(corner, {}, true, Orient::S));
  CHECK(near(cap[2], 10) && near(cap[4], 8));
  // A macro without obstructions in the library blocks whole layers.
  RouteUsageOptions low;
  low.macro_blocked_layers = 2;
  cap = m2_capacity(obs_design({}, {}, false), low);
  CHECK(cap[3] == 0.0f && near(cap[1], 5) && near(cap[6], 10));  // the spacing reaches into GCell 1
  CHECK(near(m2_capacity(obs_design({}), low)[3], 10));
}

// Routing blockages take the tracks an obstruction there would, on their layer
// only and unless the option is off; and the router goes around them.
void test_routing_blockages() {
  const Rect bar{2100, 475, 4900, 525};  // as in obs_design()
  const auto with = [&](RoutingBlockage b) {
    Design d = obs_design({});
    d.set_routing_blockages({b});
    d.flush();
    return m2_capacity(d);
  };
  const Rect in{100, 475, 2900, 525};
  CHECK(with({bar, 1}) == m2_capacity(obs_design({{in, 1}})) && near(with({bar, 1})[3], 8));
  CHECK(with({bar, 1, -1}) == m2_capacity(obs_design({{in, 1, -1}})) && near(with({bar, 1, -1})[3], 6));
  CHECK(with({bar, 1, 41}) == m2_capacity(obs_design({{in, 1, 41}})));
  CHECK(with({bar, 1, 0, 150}) == m2_capacity(obs_design({{in, 1, 0, 150}})));
  CHECK(with({bar, 2}) == m2_capacity(obs_design({})));
  {
    Design d = pg_design({});  // no cell shapes at all
    d.set_routing_blockages({{bar, 1}});
    RouteUsageOptions off;
    off.routing_blockages = false;
    CHECK(near(m2_capacity(d)[3], 8) && m2_capacity(d, off) == m2_capacity(pg_design({})));
  }
  // A blockage in the middle of the die, on all layers but the top one of
  // each direction.
  Design d = make(4000, 1200);
  const Rect die = d.die();
  const Rect wall{die.xlo + die.width() / 3, die.ylo + die.height() / 3, die.xlo + die.width() / 2, die.ylo + die.height() / 2};
  std::vector<RoutingBlockage> b;
  const int L = static_cast<int>(d.routing_layers().size());
  for (int l = 0; l + 2 < L; ++l) b.push_back({wall, l});
  d.set_routing_blockages(b);
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c)  // no pins in it
    if (const Rect q = d.cell(c).bbox(); d.cell(c).movable() && q.xhi > wall.xlo - 2000 && q.xlo < wall.xhi + 2000 && q.yhi > wall.ylo - 2000 && q.ylo < wall.yhi + 2000)
      d.move_cell(c, {q.xlo - wall.width() - 4000, q.ylo});
  d.flush();
  const auto inside = [&](bool on) {
    GlobalRouterOptions o = opts();
    o.routing_blockages = on;
    GlobalRouter r(o);
    r.route(d);
    CHECK(all_connected(d, r));
    const RouteUsage3D u = r.route_usage(d);
    double used = 0.0;
    for (int l = 1; l + 2 < L; ++l)
      for (int y = 0; y < u.grid.ny(); ++y)
        for (int x = 0; x < u.grid.nx(); ++x) {
          const Rect q = u.grid.bin_rect(x, y);
          if (q.xlo >= wall.xlo && q.ylo >= wall.ylo && q.xhi <= wall.xhi && q.yhi <= wall.yhi) used += u.demand[static_cast<std::size_t>(l)][u.grid.index(x, y)];
        }
    return used;
  };
  const double off = inside(false), on = inside(true);
  std::printf("  tracks used in the blockage: %.0f, %.0f if it is ignored (%d layers)\n", on, off, L);
  CHECK(L > 3 && off > 0 && on < 0.3 * off);
}

// All turns of a shape agree with the cell's box.
void test_master_shapes_turn() {
  MasterShapes::Master m;
  m.width = 30;
  m.height = 10;
  const Rect r{1, 2, 7, 5};
  const auto is = [&](Orient o, const Rect& q) {
    const Rect a = MasterShapes::placed(r, m, o, {100, 200});
    return a.xlo == 100 + q.xlo && a.ylo == 200 + q.ylo && a.xhi == 100 + q.xhi && a.yhi == 200 + q.yhi;
  };
  CHECK(is(Orient::N, {1, 2, 7, 5}) && is(Orient::S, {23, 5, 29, 8}));
  CHECK(is(Orient::W, {5, 1, 8, 7}) && is(Orient::E, {2, 23, 5, 29}));
  CHECK(is(Orient::FN, {23, 2, 29, 5}) && is(Orient::FS, {1, 5, 7, 8}));
  CHECK(is(Orient::FW, {2, 1, 5, 7}) && is(Orient::FE, {5, 23, 8, 29}));
}

// A macro that blocks all layers can be connected: a way to each pin.
void test_pins_of_blocked_macros() {
  std::vector<MasterShapes::Shape> all;
  for (int l = 0; l < 4; ++l) all.push_back({{0, 0, 3000, 1000}, l});
  Design d = obs_design(all);
  const Id c = d.add_cell("inv", 100, 100);
  d.move_cell(c, {8000, 500});
  const Id n = d.add_net("n");
  d.connect(static_cast<Id>(0), n, "q", {2500, 500}, PinDir::Output);  // 500 from its right side
  d.connect(c, n, "a");
  d.flush();
  GlobalRouterOptions o = opts();
  o.grid_x = 10;
  o.grid_y = 1;
  GlobalRouter r(o);
  const GlobalRouteResult res = r.route(d);
  const RouteGraph& g = *r.graph();
  CHECK(res.total_overflow == 0 && all_connected(d, r));
  CHECK(g.cap(g.h_edge(4, 0)) > 0 && g.layer_cap(1, g.h_edge(2, 0)) == 0 && g.layer_cap(1, g.h_edge(3, 0)) == 0);

  // A pin with shapes: the track is on its own layer if that runs towards the
  // side, else on the next one above that does. M2 and M4 are horizontal here.
  std::vector<RoutingLayer> layers(d.routing_layers().begin(), d.routing_layers().end());
  layers[3].dir = LayerDir::Horizontal;
  d.set_routing_layers(layers);
  const LayerStack st = layer_stack_for(d, {});
  for (int pin_layer = 0; pin_layer < 4; ++pin_layer) {
    auto ps = std::make_shared<PinShapes>();
    const PinShapes::Box b{-50, -50, 50, 50, pin_layer};
    const std::int32_t id = ps->add({&b, 1});
    d.set_pin_shapes(ps);
    d.set_pin_shape(d.net_pins(n)[0], id);
    std::vector<std::vector<float>> edge;
    layer_capacity(d, st, g.grid(), {}, &edge);
    const bool low = pin_layer < 2;
    CHECK(edge[low ? 1 : 3][4] >= edge[low ? 3 : 1][4] + 0.99f);
  }
}

// Vias start at a pin's own layer: a pin on the layer of its wire has none.
void test_stacks_from_pin_layers() {
  Design d = pg_design({});
  std::vector<RoutingLayer> layers(d.routing_layers().begin(), d.routing_layers().end());
  layers[1].dir = LayerDir::Vertical;  // M4 is the only horizontal layer
  layers[3].dir = LayerDir::Horizontal;
  d.set_routing_layers(layers);
  d.set_tracks({});
  const Id a = d.add_cell("a", 100, 100), b = d.add_cell("b", 100, 100);
  d.move_cell(a, {500, 500});
  d.move_cell(b, {8500, 500});
  const Id n = d.add_net("n");
  d.connect(a, n, "o", {50, 50}, PinDir::Output);
  d.connect(b, n, "i", {50, 50});
  d.flush();
  auto ps = std::make_shared<PinShapes>();
  for (int l = 0; l < 4; ++l) {
    const PinShapes::Box box{-50, -50, 50, 50, l};
    ps->add({&box, 1});
  }
  d.set_pin_shapes(ps);
  GlobalRouterOptions o = opts();
  o.grid_x = 10;
  o.grid_y = 1;
  for (int l = 0; l < 4; ++l) {
    for (Id p : d.net_pins(n)) d.set_pin_shape(p, l);
    GlobalRouter r(o);
    r.route(d);
    const RouteGraph& g = *r.graph();
    int through = 0;
    for (int k = 0; k < 4; ++k)
      for (int q = 0; q < static_cast<int>(g.num_nodes()); ++q) through += g.stacks(k, q);
    CHECK(through == (l == 0 ? 4 : l == 1 ? 2 : 0));
    std::vector<WireSegment> wires;
    std::vector<ViaShape> vias;
    r.net_gcell_shapes(d, n, wires, &vias);
    CHECK(vias.size() == (l == 3 ? 0u : 2u));
    for (const ViaShape& v : vias) CHECK(v.from == l && v.to == 3);
  }
}

// Vias passing through a layer without a wire of their net take tracks there,
// always as many as the routes say, also after incremental changes.
void test_stacked_vias() {
  // The shortest wire (400) and the end-of-line spacing (60), of 1000.
  const Design p = pg_design({});
  const LayerStack st = layer_stack_for(p, {});
  CHECK(near(stacked_via_demand(p, st, BinGrid(p.die(), 10, 1), 1), 0.46));
  CHECK(stacked_via_demand(p, st, BinGrid(p.die(), 10, 1), 0) == 0.0);    // pins only
  CHECK(stacked_via_demand(p, st, BinGrid(p.die(), 100, 1), 1) == 1.0);  // no more than its track

  Design d = make(8000);
  GlobalRouterOptions no_vias = opts_no_m1();
  no_vias.stacked_via_tracks = false;
  GlobalRouter r(opts_no_m1()), off(no_vias);
  r.route(d);
  off.route(d);
  const auto counted = [&](const GlobalRouter& gr) {
    const RouteGraph& g = *gr.graph();
    const int L = g.num_layers();
    std::vector<int> want(g.num_nodes() * static_cast<std::size_t>(L), 0);
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
      const auto E = gr.net_edges(n);
      const auto Lv = gr.net_layers(n);
      if (E.empty()) continue;
      std::map<int, std::set<int>> at;
      for (int q : pin_nodes(d, g, n)) at[q].insert(0);
      for (std::size_t k = 0; k < E.size(); ++k) {
        at[g.ends(E[k]).first].insert(Lv[k]);
        at[g.ends(E[k]).second].insert(Lv[k]);
      }
      for (const auto& [node, ls] : at)
        for (int l = *ls.begin() + 1; l < *ls.rbegin(); ++l)
          if (!ls.count(l) && g.stack_tracks(l) > 0) ++want[static_cast<std::size_t>(node) * static_cast<std::size_t>(L) + static_cast<std::size_t>(l)];
    }
    long sum = 0;
    bool same = true;
    for (int n = 0; n < static_cast<int>(g.num_nodes()); ++n)
      for (int l = 0; l < L; ++l) {
        const int w = want[static_cast<std::size_t>(n) * static_cast<std::size_t>(L) + static_cast<std::size_t>(l)];
        sum += w;
        same = same && g.stacks(l, n) == w;
      }
    CHECK(sum > 1000);
    return same;
  };
  const auto caps = [](const GlobalRouter& gr) {
    std::vector<float> c;
    for (std::uint32_t e = 0; e < gr.graph()->num_edges(); ++e) c.push_back(gr.graph()->cap(e));
    return c;
  };
  CHECK(counted(r));
  const auto full = caps(off), first = caps(r);
  std::size_t less = 0, more = 0;
  for (std::size_t i = 0; i < full.size(); ++i) less += first[i] < full[i], more += first[i] > full[i];
  CHECK(less > 100 && more == 0);
  // The usage report has them: the tracks of the wires plus these.
  double extra = 0.0, tracks = 0.0;
  const RouteUsage3D u = r.route_usage(d);
  const RouteGraph& g = *r.graph();
  for (int l = 0; l < g.num_layers(); ++l)
    for (int n = 0; n < static_cast<int>(g.num_nodes()); ++n) {
      extra += static_cast<double>(g.stack_tracks(l)) * g.stacks(l, n);
      tracks += static_cast<double>(u.demand[static_cast<std::size_t>(l)][static_cast<std::size_t>(n)]);
      g.for_each_edge_at(l, n, [&](std::uint32_t e) { tracks -= 0.5 * g.layer_use(l, e); });
    }
  CHECK(std::abs(tracks - extra) < 1e-3 * extra);
  // A trial and back; then for good. An edge's capacity is always that of
  // the vias at its ends.
  auto move = [&] {
    for (Id c = 0; c < 60; ++c) d.move_cell(c, d.cell(c + 1000).loc);
    d.flush();
    r.update(d);
  };
  std::vector<Point> home;
  for (Id c = 0; c < 60; ++c) home.push_back(d.cell(c).loc);
  r.begin_trial();
  move();
  CHECK(counted(r) && caps(r) != first);
  r.rollback_trial();
  CHECK(caps(r) == first);
  for (Id c = 0; c < 60; ++c) d.move_cell(c, home[static_cast<std::size_t>(c)]);
  d.flush();
  CHECK(r.update(d).nets_rerouted == 0 && counted(r));
  move();
  CHECK(counted(r) && usage_consistent(d, r) && all_connected(d, r));
  r.run_stage(d, RouteStage::RipupReroute);
  CHECK(counted(r));
  bool right = true;
  for (std::uint32_t e = 0; e < g.num_edges(); ++e)
    for (int l : g.layers_of(e)) right = right && g.layer_cap(l, e) == g.cap_with_stacks(l, e, g.ends(e).first, 0);
  CHECK(right);
}

// A cell with metal on a routing layer moves: the capacities follow, without a
// full route.
void test_moved_obstructions() {
  Design d = obs_design({{{100, 475, 900, 525}, 1}});
  const Id c = d.add_cell("std", 1000, 1000);
  d.set_cell_master(c, "RAM");
  d.move_cell(c, {7000, 0});
  const Id a = d.add_cell("a", 100, 100), b = d.add_cell("b", 100, 100), n = d.add_net("n");
  d.move_cell(b, {1500, 0});
  d.connect(a, n, "z", {}, PinDir::Output);
  d.connect(b, n, "a");
  d.flush();
  GlobalRouterOptions o = opts();
  o.grid_x = 10;
  o.grid_y = 1;
  GlobalRouter r(o);
  r.route(d);
  CHECK(near(r.graph()->gcell_capacity()[1][7], 8) && near(r.graph()->gcell_capacity()[1][9], 10));
  d.move_cell(c, {9000, 0});
  d.flush();
  CHECK(!r.routes_current(d));
  CHECK(r.update(d).nets_rerouted == 0);
  CHECK(near(r.graph()->gcell_capacity()[1][7], 10) && near(r.graph()->gcell_capacity()[1][9], 8));
  CHECK(r.routes_current(d));
}

void test_pg_reserve() {
  Design d = make(500);
  RouteUsageOptions o;
  const LayerStack st = layer_stack_for(d, o);
  const BinGrid g(d.die(), 4, 4);
  const auto base = layer_capacity(d, st, g, o);
  o.pg_reserve = {0.2};
  const auto all = layer_capacity(d, st, g, o);
  o.pg_reserve = {0, 0, 0.5};
  const auto one = layer_capacity(d, st, g, o);
  CHECK(near(all[1][5], 0.8 * base[1][5]) && near(all[3][5], 0.8 * base[3][5]));
  CHECK(one[1][5] == base[1][5] && near(one[2][5], 0.5 * base[2][5]) && one[3][5] == base[3][5]);
  // Ignored where the design has its own PG shapes.
  const Design p = pg_design({{0, 475, 10000, 525}});
  CHECK(m2_capacity(p, o) == m2_capacity(p));
}

void test_full_route_connects_and_is_consistent() {
  Design d = make(8000);
  GlobalRouter r(opts());
  const GlobalRouteResult res = r.route(d);
  CHECK(r.routed());
  CHECK(res.nets_routed > 0);
  CHECK(res.wirelength > 0);
  CHECK(res.vias > 0);
  CHECK(all_connected(d, r));
  CHECK(usage_consistent(d, r));
  // Every edge has a layer of its direction.
  const RouteGraph& g = *r.graph();
  bool layers_ok = true;
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    const auto E = r.net_edges(static_cast<Id>(n));
    const auto L = r.net_layers(static_cast<Id>(n));
    for (std::size_t k = 0; k < E.size(); ++k) {
      const auto& ls = g.layers_of(E[k]);
      layers_ok = layers_ok && std::find(ls.begin(), ls.end(), L[k]) != ls.end();
    }
  }
  CHECK(layers_ok);
}

void test_deterministic_across_threads() {
  Design d = make(20000, 1100);
  par::set_num_threads(1);
  GlobalRouter a(opts());
  const GlobalRouteResult ra = a.route(d);
  par::set_num_threads(4);
  GlobalRouter b(opts());
  const GlobalRouteResult rb = b.route(d);
  par::set_num_threads(0);
  CHECK(ra.total_overflow == rb.total_overflow);
  CHECK(ra.wirelength == rb.wirelength);
  CHECK(ra.vias == rb.vias);
  CHECK(routes(d, a) == routes(d, b));
}

/// Rip-up and reroute with many conflicts, then incremental reroutes with
/// repair: same routes with any number of threads; a trial restores them.
void test_congested_reroute_deterministic() {
  Design d = make(20000, 1500);
  std::vector<Id> pick;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 7) pick.push_back(n);
  const Rect& die = d.die();
  const Rect area{die.xlo + die.width() / 4, die.ylo + die.height() / 4, die.xhi - die.width() / 4,
                  die.yhi - die.height() / 4};
  decltype(routes(d, GlobalRouter())) full, inc;
  for (int threads : {1, 2, 3, 7, 0}) {
    par::set_num_threads(threads);
    GlobalRouterOptions o = opts();
    o.max_iterations = 8;
    GlobalRouter r(o);
    const GlobalRouteResult res = r.route(d);
    CHECK(res.total_overflow > 0);  // congested to the end
    const auto a = routes(d, r);
    r.begin_trial();
    RerouteRequest req;
    req.nets = pick;
    r.reroute(d, req);
    r.reroute_region(d, area);
    const auto b = routes(d, r);
    CHECK(usage_consistent(d, r));
    if (threads == 1) {
      full = a;
      inc = b;
      CHECK(a != b);
      CHECK(all_connected(d, r));
    } else {
      CHECK(a == full);
      CHECK(b == inc);
    }
    r.rollback_trial();
    CHECK(routes(d, r) == a);
    CHECK(usage_consistent(d, r));
  }
  // The nets of a congested spot are spread over groups; without that, other routes.
  GlobalRouterOptions same = opts();
  same.max_iterations = 8;
  same.nets_per_spot = 0;
  GlobalRouter r(same);
  r.route(d);
  CHECK(all_connected(d, r) && usage_consistent(d, r));
  CHECK(routes(d, r) != full);
  par::set_num_threads(0);
}

/// Pulls the cells around some points onto them.
void pile_up(Design& d, int points, Dbu radius) {
  const Rect die = d.die();
  for (int i = 0; i < points; ++i) {
    const Point at{die.xlo + die.width() * (2 * i + 1) / (2 * points), die.ylo + die.height() * ((3 * i) % points * 2 + 1) / (2 * points)};
    for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c) {
      const Point p = d.cell(c).loc;
      if (d.cell(c).movable() && std::abs(p.x - at.x) < radius && std::abs(p.y - at.y) < radius)
        d.move_cell(c, {at.x + (p.x - at.x) / 16, at.y + (p.y - at.y) / 16});
    }
  }
  d.flush();
}

// The windows with more nets to leave than tracks, against counting them one
// window at a time; and no routing has less overflow than they say.
void test_dense_spots() {
  Design d = make(8000, 900);
  GlobalRouter r(opts_no_m1());
  pile_up(d, 5, d.die().width() / 10);
  const DenseSpots found = r.dense_spots(d);
  CHECK(!found.spots.empty());
  CHECK(found.overflow >= found.spots.front().excess());
  const GlobalRouteResult res = r.route(d);
  const RouteGraph& g = *r.graph();
  const DenseSpots after = find_dense_spots(d, g), routed = find_dense_spots(d, g, {.routed = true});
  CHECK(after.overflow > 0 && after.overflow <= res.total_overflow + 1e-3);
  CHECK(res.pin_overflow == after.overflow && res.dense_spots == after.spots.size());
  CHECK(routed.overflow == after.overflow && routed.spots.size() == after.spots.size());
  std::size_t want = 0;
  std::vector<std::vector<int>> pins;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) pins.push_back(pin_nodes(d, g, n));
  for (int k = 1; k <= 4; ++k)
    for (int y = 0; y + k <= g.ny(); ++y)
      for (int x = 0; x + k <= g.nx(); ++x) {
        int nets = 0;
        for (const auto& p : pins) {
          const auto in = std::count_if(p.begin(), p.end(), [&](int v) {
            return g.node_x(v) >= x && g.node_x(v) < x + k && g.node_y(v) >= y && g.node_y(v) < y + k;
          });
          nets += in > 0 && in < static_cast<std::ptrdiff_t>(p.size());
        }
        double cap = 0;
        for_each_border_edge(g, x, y, k, [&](std::uint32_t e, int) { cap += g.cap(e); });
        const auto it = std::find_if(after.spots.begin(), after.spots.end(), [&](const DenseSpot& w) { return w.x == x && w.y == y && w.size == k; });
        CHECK((it != after.spots.end()) == (nets > cap + 1e-3));
        if (it != after.spots.end()) CHECK(it->nets == nets && it->tracks == cap);
        want += nets > cap + 1e-3;
      }
  CHECK(after.spots.size() == want);
  std::printf("  %zu dense windows, overflow at least %.0f of %.0f; %zu before routing\n", want, after.overflow, res.total_overflow, found.spots.size());
  // Left alone at the pins, the router ends sooner and about as good; the
  // result does not depend on the threads.
  CHECK(all_connected(d, r) && usage_consistent(d, r));
  GlobalRouterOptions o = opts_no_m1();
  o.dense_spot_size = 0;
  GlobalRouter off(o);
  const GlobalRouteResult plain = off.route(d);
  CHECK(plain.pin_overflow == 0.0);
  CHECK(res.total_overflow <= 1.1 * plain.total_overflow);
  std::printf("  overflow %.0f, %.0f if rerouted at the pins, too\n", res.total_overflow, plain.total_overflow);
  const auto want_routes = routes(d, r);
  par::set_num_threads(1);
  CHECK(r.dense_spots(d).overflow == found.overflow);
  r.route(d);
  CHECK(routes(d, r) == want_routes);
  par::set_num_threads(0);
  // One GCell holds everything: nothing has to leave.
  GlobalRouterOptions one = opts(1);
  CHECK(GlobalRouter(one).dense_spots(d).spots.empty());
}

// Cells leave the spots until the rest can be routed, for legal places.
void test_fix_dense_spots() {
  Design d = make(8000, 900);
  GlobalRouter r(opts_no_m1());
  pile_up(d, 3, d.die().width() / 12);
  CHECK(legalize_cells(d).failed == 0);
  d.flush();
  const DenseSpots before = r.dense_spots(d);
  CHECK(!before.spots.empty());
  DenseSpotFixOptions o;
  o.max_size = 4;
  Design one = d, fenced = d;
  const DenseSpotFixResult f = fix_dense_spots(d, r, o);
  std::printf("  %zu spots, overflow %.0f -> %.0f, %zu cells moved in %d rounds\n", f.spots, f.overflow_before, f.overflow_after, f.moved, f.rounds);
  CHECK(f.moved > 0 && f.overflow_after < 0.2 * f.overflow_before);
  CHECK(r.dense_spots(d).overflow < 0.2 * before.overflow);
  std::string why;
  CHECK(check_legal(d, legalizer_row_height(d), &why));
  {
    par::ThreadLimit limit(1);
    fix_dense_spots(one, r, o);
  }
  o.fence = {d.die().xlo, d.die().ylo, d.die().center().x, d.die().yhi};
  const Design was = fenced;
  fix_dense_spots(fenced, r, o);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) {
    CHECK(one.cell(i).loc == d.cell(i).loc);
    if (fenced.cell(i).loc != was.cell(i).loc) CHECK(was.cell(i).bbox().xhi <= o.fence.xhi && fenced.cell(i).bbox().xhi <= o.fence.xhi);
  }
}

// The quick look for detailed placement: the pattern stage's usage, and the
// router's own routes stay.
void test_pattern_demand() {
  const Design d = make(4000, 900);
  GlobalRouter r(opts());
  const RouteDemand own = r.pattern_demand(d), wide = r.pattern_demand(d, 12.0);
  CHECK(!r.routed());
  r.run_stage(d, RouteStage::Pattern);
  const RouteGraph& g = *r.graph();
  CHECK(own.grid.nx() == g.nx() && own.grid.ny() == g.ny() && own.h_use.size() == g.num_nodes());
  for (int y = 0; y < g.ny(); ++y)
    for (int x = 0; x + 1 < g.nx(); ++x) {
      const std::uint32_t e = g.h_edge(x, y);
      const auto k = static_cast<std::size_t>(g.node(x, y));
      CHECK(own.h_cap[k] - own.h_use[k] <= g.cap(e) - static_cast<float>(g.use(e)) + 1e-3f);
    }
  CHECK(wide.grid.nx() < g.nx());
  const double before = r.stats().wirelength;
  r.pattern_demand(d, 12.0);
  CHECK(r.routed() && r.stats().wirelength == before);
}

// Without routes, nets that climb take tracks of the layers they pass, and
// their vias need room.
void test_dense_spots_vias() {
  Design d = make(8000, 900);
  pile_up(d, 5, d.die().width() / 10);
  GlobalRouter r(opts());
  const DenseSpots plain = r.dense_spots(d, {.max_size = 1, .vias = false}), with = r.dense_spots(d, 1);
  CHECK(plain.no_via_room.empty() && plain.via_excess == 0.0);
  CHECK(!plain.spots.empty() && with.spots.size() >= plain.spots.size() && with.overflow > plain.overflow);
  for (const DenseSpot& a : plain.spots) {
    const auto it = std::find_if(with.spots.begin(), with.spots.end(), [&](const DenseSpot& b) { return a.x == b.x && a.y == b.y; });
    CHECK(it != with.spots.end() && it->nets == a.nets && it->tracks <= a.tracks);
  }
  // Still no more than any routing has.
  const GlobalRouteResult res = r.route(d);
  CHECK(with.overflow <= res.layer_overflow + 1e-3);
  // A routed graph knows its vias: counted once.
  CHECK(r.graph()->has_stacks());
  CHECK(find_dense_spots(d, *r.graph()).overflow == find_dense_spots(d, *r.graph(), {.vias = false}).overflow);

  // Cells under a macro cannot climb through it; the macro's own pins can.
  Design m = make(2000, 900);
  const Rect die = m.die();
  const Dbu side = die.width() / 3;
  const Id big = m.add_cell("block", side, side, true);
  m.move_cell(big, die.center() - Point{side / 2, side / 2});
  const std::size_t before = r.dense_spots(m, 1).no_via_room.size();
  const Id net = m.add_net("block_net");
  for (int k = 0; k < 2; ++k) m.connect(k ? Id{0} : big, net, "P", k ? Point{} : Point{side / 2, side / 2});
  const DenseSpots under = r.dense_spots(m, 1);
  CHECK(before > 0 && under.no_via_room.size() <= before + 1);
  for (const DenseSpot& w : under.no_via_room) {
    const Rect b = m.cell(big).bbox();
    CHECK(b.xlo < w.area.xhi && w.area.xlo < b.xhi && b.ylo < w.area.yhi && w.area.ylo < b.yhi && w.tracks < w.nets);
  }
  std::printf("  1x1: overflow at least %.0f, %.0f with vias, %.0f routed; %zu GCells under a macro without room for vias\n", plain.overflow, with.overflow,
              res.layer_overflow, before);
}

// The quick search for large windows finds only windows the full one has, and
// nearly the largest excess.
void test_dense_spots_near() {
  Design d = make(8000, 900);
  GlobalRouter r(opts());
  pile_up(d, 5, d.die().width() / 10);
  const DenseSpots all = r.dense_spots(d, 12);
  const DenseSpots coarse = r.dense_spots(d, {.max_size = 12, .coarse = true, .usable = 0.85});
  const DenseSpots near = r.dense_spots(d, {.max_size = 15, .near = coarse.spots});
  CHECK(!all.spots.empty() && !coarse.spots.empty() && !near.spots.empty());
  if (all.spots.empty() || near.spots.empty()) return;
  CHECK(near.spots.front().excess() >= 0.95 * all.spots.front().excess());
  for (const DenseSpot& w : near.spots) {
    if (w.size > 12) continue;
    CHECK(std::any_of(all.spots.begin(), all.spots.end(), [&](const DenseSpot& a) {
      return a.x == w.x && a.y == w.y && a.size == w.size && a.nets == w.nets && a.tracks == w.tracks;
    }));
  }
}

// Global placement spreads cells where more nets must leave than there are
// tracks: less overflow that no routing avoids, same result on any threads.
void test_pin_density_feedback() {
  const auto place = [](bool on, int threads, PlacementResult& res) {
    par::set_num_threads(threads);
    Design d = make(3000, 1700);
    GlobalRouter r(opts_no_m1());
    PlacerOptions po;
    po.timing_interval = 0;
    po.keep_placed = false;
    po.screen = false;
    po.detailed_placement = false;  // This is about global placement.
    po.fix_dense_spots = false;
    po.pin_density = on;
    po.pin_density_usable = 0.85;
    MixedSizePlacer placer(po);
    res = placer.run(d, nullptr, &r);
    par::set_num_threads(0);
    return r.dense_spots(d, 16).overflow;
  };
  PlacementResult off, on, one;
  const double before = place(false, 0, off), after = place(true, 0, on);
  std::printf("  overflow at least %.0f -> %.0f, %d rounds, HPWL %.4g -> %.4g\n", before, after, on.pin_density_rounds, off.hpwl, on.hpwl);
  CHECK(off.pin_density_rounds == 0 && off.dense.spots.empty());  // not looked for
  CHECK(on.pin_density_rounds > 0 && !on.diverged);
  CHECK(before > 0 && after < before);
  CHECK(on.hpwl < 1.15 * off.hpwl);
  CHECK(place(true, 1, one) == after && one.hpwl == on.hpwl);
}

// Four fixed macros around a pocket in the middle of the die, where the wires
// pull the cells: only the top layers lead out. The density screen keeps
// enough cells out of it, and the result is the same on any threads.
void test_density_screen() {
  const auto place = [](bool on, int threads, PlacementResult& res) {
    par::set_num_threads(threads);
    Design d = make(4000, 1100);
    const Dbu u = d.die().width() / 20 / 1000 * 1000;
    const auto macro = [&](const char* name, Dbu x, Dbu y, Dbu w, Dbu h) {
      const Id c = d.add_cell(name, w * u, h * u, true);
      d.move_cell(c, {x * u, y * u});
      d.set_fixed(c, true);
    };
    macro("left", 4, 4, 3, 12);
    macro("right", 13, 4, 3, 12);
    macro("bottom", 7, 4, 6, 3);
    macro("top", 7, 13, 6, 3);
    d.flush();
    GlobalRouter r(opts_no_m1());
    PlacerOptions po;
    po.timing_interval = 0;
    po.keep_placed = false;
    po.pin_density = false;
    po.fix_dense_spots = false;
    po.detailed_placement = false;  // This is about global placement.
    po.screen = on;
    MixedSizePlacer placer(po);
    res = placer.run(d, nullptr, &r);
    par::set_num_threads(0);
    return r.dense_spots(d, 16).overflow;
  };
  PlacementResult off, on, one;
  const double before = place(false, 0, off), after = place(true, 0, on);
  std::printf("  overflow at least %.0f -> %.0f, HPWL %.4g -> %.4g\n", before, after, off.hpwl, on.hpwl);
  CHECK(before > 0 && after < before && !on.diverged);
  CHECK(on.hpwl < 1.15 * off.hpwl);
  CHECK(place(true, 1, one) == after && one.hpwl == on.hpwl);
}

// Dense everywhere, but nothing closes any area off: the screen changes nothing.
void test_density_screen_open_areas() {
  const auto place = [](bool on) {
    Design d = make(3000, 1700);
    GlobalRouter r(opts_no_m1());
    PlacerOptions po;
    po.timing_interval = 0;
    po.keep_placed = false;
    po.pin_density = false;
    po.fix_dense_spots = false;
    po.screen = on;
    MixedSizePlacer placer(po);
    const double hpwl = placer.run(d, nullptr, &r).hpwl;
    return std::pair{hpwl, r.dense_spots(d, 16).overflow};
  };
  const auto off = place(false), on = place(true);
  std::printf("  overflow at least %.0f -> %.0f, HPWL %.6g -> %.6g\n", off.second, on.second, off.first, on.first);
  CHECK(off.second > 0 && on == off);
}

void test_region_reroute_never_adds_overflow() {
  Design d = make(20000, 1500);
  GlobalRouterOptions o = opts();
  o.max_iterations = 8;
  GlobalRouter r(o);
  CHECK(r.route(d).total_overflow > 0);
  const Rect& die = d.die();
  for (int parts : {8, 4, 2, 1})
    for (bool repair : {false, true}) {
      const Dbu w = die.width() / (2 * parts), h = die.height() / (2 * parts);
      const Dbu cx = die.xlo + die.width() / 2, cy = die.ylo + die.height() / 2;
      const Rect area{cx - w, cy - h, cx + w, cy + h};
      GlobalRouter t = r;
      const double in = t.overflow_in(area), all = t.stats().total_overflow;
      t.reroute_region(d, area, repair);
      CHECK(t.overflow_in(area) <= in + 1e-3);
      CHECK(t.stats().total_overflow <= all + 1e-3);
      CHECK(usage_consistent(d, t));
      CHECK(all_connected(d, t));
    }
}

void test_rip_up_and_reroute_reduces_overflow() {
  // Random placement with coarse pitches: heavily congested.
  Design d = make(20000, 1100);
  GlobalRouterOptions o = opts();
  o.max_iterations = 0;
  GlobalRouter pattern(o);
  const GlobalRouteResult p = pattern.route(d);
  o.max_iterations = 30;
  GlobalRouter nego(o);
  const GlobalRouteResult n = nego.route(d);
  std::fprintf(stderr, "  pattern overflow %.1f (%zu edges), negotiated %.1f (%zu edges), %d iterations\n",
               p.total_overflow, p.overflow_edges, n.total_overflow, n.overflow_edges, n.iterations);
  CHECK(p.total_overflow > 0);
  CHECK(n.total_overflow < 0.5 * p.total_overflow);
  CHECK(n.iterations > 0);
  CHECK(all_connected(d, nego));
  CHECK(usage_consistent(d, nego));
}

// Rerouting single connections keeps every route a tree whose ends are pins,
// and gets about as low as rerouting whole nets.
void test_reroute_connections() {
  Design d = make(20000, 1500);
  GlobalRouterOptions o = opts();
  o.max_iterations = 30;
  GlobalRouter r(o);
  const double of = r.route(d).total_overflow;
  const RouteGraph& g = *r.graph();
  std::size_t loops = 0, loose = 0;
  std::vector<int> deg(g.num_nodes(), 0);
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    const auto E = r.net_edges(n);
    if (E.empty()) continue;
    std::vector<int> nodes;
    for (std::uint32_t e : E) {
      const auto [x, y] = g.ends(e);
      for (int k : {x, y})
        if (deg[static_cast<std::size_t>(k)]++ == 0) nodes.push_back(k);
    }
    loops += nodes.size() != E.size() + 1;
    const auto pins = pin_nodes(d, g, n);
    for (int k : nodes) {
      loose += deg[static_cast<std::size_t>(k)] == 1 && !std::binary_search(pins.begin(), pins.end(), k);
      deg[static_cast<std::size_t>(k)] = 0;
    }
  }
  CHECK(loops == 0 && loose == 0);
  o.local_rrr = false;
  GlobalRouter whole(o);
  const double whole_of = whole.route(d).total_overflow;
  std::fprintf(stderr, "  overflow %.1f, whole nets %.1f\n", of, whole_of);
  CHECK(of < 1.02 * whole_of);
  CHECK(all_connected(d, whole) && usage_consistent(d, whole));
}

void test_reroute_nets_changes_only_scope() {
  Design d = make(8000);
  GlobalRouter r(opts());
  r.route(d);
  const auto before = routes(d, r);
  // Move one cell far away; reroute its nets without repair: only they change.
  const Id c = routed_cell(d, r, 100);
  d.move_cell(c, {d.die().xhi - 50000, d.die().yhi - 50000});
  d.flush();
  std::vector<Id> nets;
  for (Id p : d.cell_pins(c))
    if (d.pin(p).net != kInvalidId) nets.push_back(d.pin(p).net);
  std::sort(nets.begin(), nets.end());
  nets.erase(std::unique(nets.begin(), nets.end()), nets.end());
  RerouteRequest req;
  req.nets = nets;
  req.repair = false;
  const RerouteResult res = r.reroute(d, req);
  CHECK(res.nets_rerouted == nets.size());
  const auto after = routes(d, r);
  std::size_t changed = 0, outside = 0;
  for (std::size_t n = 0; n < before.size(); ++n) {
    if (before[n] == after[n]) continue;
    ++changed;
    outside += std::find(nets.begin(), nets.end(), static_cast<Id>(n)) == nets.end();
  }
  CHECK(changed > 0);
  CHECK(outside == 0);
  CHECK(all_connected(d, r));
  CHECK(usage_consistent(d, r));
}

void test_region_reroute_keeps_outside() {
  Design d = make(20000, 900);
  GlobalRouter r(opts());
  r.route(d);
  const RouteGraph& g = *r.graph();
  const auto before = routes(d, r);
  const Rect die = d.die();
  const Rect area{die.xlo + die.width() / 4, die.ylo + die.height() / 4, die.xlo + die.width() / 2,
                  die.ylo + die.height() / 2};
  // Some cells inside move a little (as a local placer would); the region
  // reroute reconnects them inside.
  std::mt19937 rng(3);
  const Dbu step = die.width() / 50;
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c) {
    const Cell& cell = d.cell(c);
    if (!cell.movable() || !area.contains(cell.center()) || rng() % 3) continue;
    const Dbu dx = static_cast<Dbu>(rng() % static_cast<unsigned>(2 * step)) - step;
    const Dbu dy = static_cast<Dbu>(rng() % static_cast<unsigned>(2 * step)) - step;
    d.move_cell(c, {std::clamp(cell.loc.x + dx, area.xlo, area.xhi - cell.width),
                    std::clamp(cell.loc.y + dy, area.ylo, area.yhi - cell.height)});
  }
  d.flush();
  const RerouteResult res = r.reroute_region(d, area, true, nullptr, true);
  std::fprintf(stderr, "  region reroute: %zu nets, %zu repaired, overflow %.1f -> %.1f, %.4f s\n",
               res.nets_rerouted, res.nets_repaired, res.overflow_before, res.overflow_after, res.seconds);
  CHECK(res.nets_rerouted > 0);
  CHECK(res.overflow_after <= res.overflow_before + 0.05 * res.overflow_before + 20.0);
  const auto after = routes(d, r);
  // Edges with an end outside the area are exactly as before.
  const auto [ax0, ay0] = g.grid().bin_of({area.xlo, area.ylo});
  const auto [ax1, ay1] = g.grid().bin_of({area.xhi - 1, area.yhi - 1});
  auto inside = [&](std::uint32_t e) {
    const auto [a, b] = g.ends(e);
    auto in = [&](int n) {
      return g.node_x(n) >= ax0 && g.node_x(n) <= ax1 && g.node_y(n) >= ay0 && g.node_y(n) <= ay1;
    };
    return in(a) && in(b);
  };
  bool outside_same = true;
  for (std::size_t n = 0; n < before.size(); ++n) {
    std::vector<std::uint32_t> o1, o2;
    for (auto e : before[n])
      if (!inside(e)) o1.push_back(e);
    for (auto e : after[n])
      if (!inside(e)) o2.push_back(e);
    outside_same = outside_same && o1 == o2;
  }
  CHECK(outside_same);
  CHECK(usage_consistent(d, r));
  // Moved pins stayed inside the area, so every net is connected again. Only
  // pins outside that were joined on M1 to one that moved wait for update().
  std::size_t open = 0;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) open += !connected(d, r, n);
  CHECK(open <= res.nets_skipped && open < 5);
  r.update(d);
  CHECK(all_connected(d, r));
}

void test_update_follows_design_changes() {
  Design d = make(8000);
  d.set_tracking(true);
  GlobalRouter r(opts());
  r.attach(d);
  r.route(d);
  // A move inside the same GCell: nothing to reroute.
  const Id c = routed_cell(d, r, 200);
  d.move_cell(c, d.cell(c).loc + Point{1, 0});
  d.flush();
  RerouteResult u = r.update(d);
  CHECK(u.nets_rerouted == 0);
  // A move across the die: its nets are rerouted, all connected.
  d.move_cell(c, {d.die().xlo + 1000, d.die().yhi - 20000});
  d.flush();
  u = r.update(d);
  CHECK(u.nets_rerouted > 0);
  CHECK(all_connected(d, r));
  CHECK(usage_consistent(d, r));
  // New net: routed by the next update.
  const Id n = d.add_net("extra");
  d.connect(10, n, "X");
  d.connect(5000, n, "Y");
  d.flush();
  u = r.update(d);
  CHECK(!r.net_edges(n).empty());
  CHECK(connected(d, r, n));
  // Removed net: ripped up.
  d.remove_net(n);
  d.flush();
  r.update(d);
  CHECK(r.net_edges(n).empty());
  CHECK(usage_consistent(d, r));
  // Without attach (no tracking), update() finds the changes by pin key.
  GlobalRouter r2(opts());
  r2.route(d);
  const Id mc = routed_cell(d, r2, 300);
  d.move_cell(mc, {d.die().xhi - 30000, d.die().ylo + 1000});
  d.flush();
  u = r2.update(d);
  CHECK(u.nets_rerouted > 0);
  CHECK(all_connected(d, r2));
  r.detach();
}

/// Nets with a layer range: kept to it by a full route and by an update.
void test_net_layer_range() {
  Design d = make(8000);
  d.set_tracking(true);
  GlobalRouter r(opts());
  r.attach(d);
  r.route(d);
  const int top = r.graph()->num_layers() - 1;
  std::vector<Id> nets;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()) && nets.size() < 100; ++n)
    if (r.net_edges(n).size() >= 4) nets.push_back(n);
  CHECK(nets.size() >= 20);
  const double before = r.stats().total_overflow;
  // Down to the two lowest layers in use, or up to the two highest: whatever they are on now, some must move.
  for (Id n : nets) d.set_net_layers(n, top - 1, top);
  CHECK(!r.route_is_current(d, nets[0]));
  d.flush();
  const RerouteResult u = r.update(d);
  CHECK(u.nets_rerouted == nets.size());
  CHECK(r.route_is_current(d, nets[0]));
  const auto a = r.range_stats(d);
  CHECK(a.nets == nets.size() && a.edges_outside * 50 <= a.edges);
  CHECK(all_connected(d, r));
  CHECK(usage_consistent(d, r));
  CHECK(r.stats().total_overflow <= before + 1.0);
  GlobalRouter full(opts());
  full.route(d);
  const auto b = full.range_stats(d);
  CHECK(b.nets == nets.size() && b.edges_outside * 50 <= b.edges);
  std::printf("  layer range: %zu of %zu edges outside after an update, %zu of %zu after a full route\n", a.edges_outside, a.edges, b.edges_outside, b.edges);
  // Released again: routed anew.
  for (Id n : nets) d.set_net_layers(n, -1, -1);
  d.flush();
  CHECK(r.update(d).nets_rerouted == nets.size());
  CHECK(r.range_stats(d).nets == 0);
  CHECK(usage_consistent(d, r));
  r.detach();
}

/// Layer groups in a congested design: they get their layers, the other nets
/// make way; and the same after an update, a release and a rollback.
void test_layer_group_priority() {
  Design base = make(8000);
  GlobalRouterOptions o = opts();
  std::vector<Id> nets;
  int top = 0;
  {
    // Every net over some length: more than the two highest layers easily hold.
    GlobalRouter r(o);
    r.route(base);
    top = r.graph()->num_layers() - 1;
    for (Id n = 0; n < static_cast<Id>(base.num_nets()); ++n)
      if (r.net_edges(n).size() >= 4) nets.push_back(n);
    std::printf("  %zu nets in the group, %d layers\n", nets.size(), top + 1);
  }
  Design d = base;
  for (Id n : nets) d.set_net_layers(n, top - 1, top);
  double outside[3] = {}, overflow[3] = {};
  const LayerGroupPriority modes[3] = {LayerGroupPriority::Off, LayerGroupPriority::First, LayerGroupPriority::Together};
  for (int m = 0; m < 3; ++m) {
    o.layer_group_priority = modes[m];
    GlobalRouter r(o);
    r.route(d);
    const auto s = r.range_stats(d);
    CHECK(s.nets == nets.size());
    outside[m] = static_cast<double>(s.edges_outside) / static_cast<double>(s.edges);
    overflow[m] = r.stats().total_overflow;
    CHECK(all_connected(d, r));
    CHECK(usage_consistent(d, r));
    // Without layer ranges the option changes nothing.
    GlobalRouter plain(o);
    plain.route(base);
    static std::vector<std::vector<std::uint32_t>> none;
    std::vector<std::vector<std::uint32_t>> now;
    for (Id n = 0; n < static_cast<Id>(base.num_nets()); ++n) now.emplace_back(plain.net_edges(n).begin(), plain.net_edges(n).end());
    if (m == 0) none = now;
    CHECK(now == none);
  }
  std::printf("  layer group: %.2f / %.2f / %.2f %% of its wire elsewhere, overflow %.0f / %.0f / %.0f (off / first / together)\n", 100 * outside[0], 100 * outside[1],
              100 * outside[2], overflow[0], overflow[1], overflow[2]);
  CHECK(outside[0] > 0.005);
  CHECK(outside[1] <= 0.2 * outside[0]);
  CHECK(outside[2] <= 0.2 * outside[0]);
  CHECK(overflow[2] <= overflow[1] + 1.0);

  double updated = 0.0;  // off
  for (const LayerGroupPriority mode : modes) {
    o.layer_group_priority = mode;
    Design e = base;
    e.set_tracking(true);
    GlobalRouter r(o);
    r.attach(e);
    e.flush();
    r.route(e);
    const auto before = routes(e, r);
    r.begin_trial();
    for (Id n : nets) e.set_net_layers(n, top - 1, top);
    e.flush();
    CHECK(r.update(e).nets_rerouted == nets.size());
    const auto s = r.range_stats(e);
    std::printf("  after an update: %zu of %zu edges elsewhere, overflow %.0f\n", s.edges_outside, s.edges, r.stats().total_overflow);
    const double share = static_cast<double>(s.edges_outside) / static_cast<double>(s.edges);
    if (mode == LayerGroupPriority::Off) updated = share;
    else CHECK(share <= 0.5 * updated);
    CHECK(all_connected(e, r));
    CHECK(usage_consistent(e, r));
    r.rollback_trial();
    CHECK(routes(e, r) == before);
    CHECK(usage_consistent(e, r));
    for (Id n : nets) e.set_net_layers(n, -1, -1);
    e.flush();
    r.update(e);
    CHECK(r.range_stats(e).nets == 0);
    CHECK(usage_consistent(e, r));
    r.detach();
  }

  // Timing is asked for only where overflow stays, and nets with slack to
  // spare then make way for nets that fail.
  o.layer_group_priority = LayerGroupPriority::Together;
  o.layer_group_patience = 1;
  const auto with = [&](double group_slack) {
    GlobalRouter r(o);
    int asked = 0;
    r.set_timing([&]() -> std::function<double(Id)> {
      ++asked;
      return [&, group_slack](Id n) { return d.nets()[static_cast<std::size_t>(n)].has_layers() ? group_slack : -10.0; };
    });
    r.route(d);
    CHECK(asked <= 2);
    CHECK(usage_consistent(d, r));
    return routes(d, r);
  };
  const auto tight = with(0.0), spare = with(1000.0);
  o.layer_group_patience = 0;
  const auto never = with(1000.0);
  CHECK(tight == never);
  if (overflow[2] > 50) CHECK(spare != never);
}

/// gr.user.timing: nets that fail come first, whatever the number of threads.
void test_timing_aware_routing() {
  const Design d = make(8000, 1500);  // congested, or there is nothing to come first at
  GlobalRouterOptions o = opts();
  GlobalRouter plain(o);
  plain.route(d);
  CHECK(plain.stats().total_overflow > 0);
  const auto usual = routes(d, plain);
  // The longest nets fail.
  std::vector<std::pair<double, Id>> failing;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) failing.emplace_back(-static_cast<double>(plain.net_edges(n).size()), n);
  std::sort(failing.begin(), failing.end());
  failing.resize(failing.size() / 20);
  std::vector<char> late(d.num_nets(), 0);
  for (const auto& [x, n] : failing) late[static_cast<std::size_t>(n)] = 1;
  int asked = 0;
  const auto slack = [&]() -> std::function<double(Id)> {
    ++asked;
    return [&](Id n) { return late[static_cast<std::size_t>(n)] ? -50.0 : 20.0; };
  };
  const auto wire = [&](const GlobalRouter& r) {
    std::size_t e = 0;
    for (const auto& [x, n] : failing) e += r.net_edges(n).size();
    return e;
  };
  // Off: timing is not asked for. On without an engine, or with no net that fails: the same routes.
  {
    GlobalRouter r(o);
    r.set_timing(slack);
    r.route(d);
    CHECK(asked == 0);
    CHECK(routes(d, r) == usual);
  }
  o.timing = true;
  {
    GlobalRouter r(o);
    r.route(d);
    CHECK(routes(d, r) == usual);
    r.set_timing([] { return [](Id) { return std::numeric_limits<double>::infinity(); }; });
    r.route(d);
    CHECK(routes(d, r) == usual);
  }
  std::vector<std::vector<std::vector<std::uint32_t>>> by_threads;
  for (const int threads : {1, 4}) {
    par::set_num_threads(threads);
    GlobalRouter r(o);
    r.set_timing(slack);
    r.route(d);
    CHECK(all_connected(d, r));
    CHECK(usage_consistent(d, r));
    by_threads.push_back(routes(d, r));
    std::printf("  %d threads: failing nets %zu GCell edges, %zu without timing; overflow %.0f, %.0f\n", threads, wire(r), wire(plain), r.stats().total_overflow, plain.stats().total_overflow);
    CHECK(wire(r) < wire(plain));
  }
  par::set_num_threads(0);
  CHECK(by_threads[0] == by_threads[1]);

  // Incremental, and back.
  Design e = d;
  e.set_tracking(true);
  GlobalRouter r(o);
  r.set_timing(slack);
  r.attach(e);
  e.flush();
  r.route(e);
  const auto before = routes(e, r);
  {
    Transaction t(e);
    r.begin_trial();
    for (Id c = 50; c < 80; ++c) e.move_cell(c, {e.die().xhi - 40000, e.die().yhi - 40000});
    e.flush();
    CHECK(r.update(e).nets_rerouted > 0);
    CHECK(all_connected(e, r));
    CHECK(usage_consistent(e, r));
    t.rollback();
    e.flush();
    r.rollback_trial();
  }
  CHECK(routes(e, r) == before);
  CHECK(usage_consistent(e, r));
  r.detach();
}

/// Made-up timing: the first pin drives, the last sink of each net in `late` fails.
std::function<NetTimings(bool)> pin_slacks(const Design& d, const std::vector<char>& late, int* asked = nullptr) {
  return [&d, &late, asked](bool) -> NetTimings {
    if (asked) ++*asked;
    return [&](Id n, NetTiming& t) {
      const auto pins = d.net_pins(n);
      t = {};
      t.driver = pins[0];
      t.load_ps = 0.5;
      t.load_off = 1.0;
      t.path_off = 1.5;
      for (std::size_t i = 1; i < pins.size(); ++i) t.sinks.push_back({pins[i], late[static_cast<std::size_t>(n)] && i + 1 == pins.size() ? -50.0 : 1e12, 0.5});
      return true;
    };
  };
}
/// GCell edges between the driver of a net and its last pin.
std::size_t way_to_last(const Design& d, const GlobalRouter& r, Id net) {
  const RouteGraph& g = *r.graph();
  const auto node = [&](Id p) {
    const auto [x, y] = g.grid().bin_of(pin_location(d, p));
    return g.node(x, y);
  };
  const int from = node(d.net_pins(net).front()), to = node(d.net_pins(net).back());
  std::map<int, std::vector<int>> next;
  for (std::uint32_t e : r.net_edges(net)) {
    const auto [a, b] = g.ends(e);
    next[a].push_back(b);
    next[b].push_back(a);
  }
  std::map<int, std::size_t> far{{from, 0}};
  std::vector<int> queue{from};
  for (std::size_t i = 0; i < queue.size(); ++i)
    for (int m : next[queue[i]])
      if (far.emplace(m, far[queue[i]] + 1).second) queue.push_back(m);
  CHECK(far.count(to) == 1);
  return far[to];
}

/// gr.user.pin_timing: short ways to critical sinks, whatever the number of threads.
void test_pin_timing() {
  const Design d = make(8000, 1500);
  GlobalRouterOptions o = opts_no_m1();
  GlobalRouter plain(o);
  plain.route(d);
  CHECK(plain.stats().total_overflow > 0);
  const auto usual = routes(d, plain);
  std::vector<char> late(d.num_nets(), 0);
  std::vector<Id> critical;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
    if (n % 5 == 0 && d.net_pins(n).size() >= 3 && plain.net_edges(n).size() >= 4) late[static_cast<std::size_t>(n)] = 1, critical.push_back(n);
  const auto ways = [&](const GlobalRouter& r) {
    std::size_t sum = 0;
    for (Id n : critical) sum += way_to_last(d, r, n);
    return sum;
  };
  int asked = 0;
  const auto timing = pin_slacks(d, late, &asked);
  CHECK(o.pin_timing);  // The default.
  // Off, a balance of 0, no engine or nothing critical: the same routes.
  o.pin_timing = false;
  {
    GlobalRouter r(o);
    r.set_pin_timing(timing);
    r.route(d);
    CHECK(asked == 0);
    CHECK(routes(d, r) == usual);
  }
  o.pin_timing = true;
  {
    GlobalRouterOptions zero = o;
    zero.timing_balance = 0.0;
    GlobalRouter r(zero);
    r.route(d);
    CHECK(routes(d, r) == usual);
    r.set_pin_timing(timing);
    r.route(d);
    CHECK(routes(d, r) == usual);
    const std::vector<char> none(d.num_nets(), 0);
    GlobalRouter q(o);
    q.set_pin_timing(pin_slacks(d, none));
    q.route(d);
    CHECK(routes(d, q) == usual);
    q.set_pin_timing([](bool) { return NetTimings(); });
    q.route(d);
    CHECK(routes(d, q) == usual);
  }
  std::vector<std::vector<std::vector<std::uint32_t>>> by_threads;
  for (const int threads : {1, 4}) {
    par::set_num_threads(threads);
    GlobalRouter r(o);
    r.set_pin_timing(timing);
    asked = 0;
    r.route(d);
    CHECK(asked >= 2 && asked <= 1 + o.timing_updates);
    CHECK(all_connected(d, r));
    CHECK(usage_consistent(d, r));
    by_threads.push_back(routes(d, r));
    const auto a = r.stats(), b = plain.stats();
    std::printf("  %d threads: %zu critical nets, %zu GCells to their critical sinks, %zu without timing; wire %+.2f %%, overflow %.0f, %.0f\n", threads, critical.size(), ways(r), ways(plain),
                100.0 * (a.wirelength / b.wirelength - 1.0), a.total_overflow, b.total_overflow);
    CHECK(static_cast<double>(ways(r)) < 0.95 * static_cast<double>(ways(plain)));
    CHECK(a.wirelength < 1.03 * b.wirelength);
  }
  par::set_num_threads(0);
  CHECK(by_threads[0] == by_threads[1]);

  // Incremental, and back.
  Design e = d;
  e.set_tracking(true);
  GlobalRouter r(o);
  r.set_pin_timing(pin_slacks(e, late));
  r.attach(e);
  e.flush();
  r.route(e);
  const auto before = routes(e, r);
  for (int round = 0; round < 2; ++round) {
    Transaction t(e);
    r.begin_trial();
    for (Id c = 50; c < 80; ++c) e.move_cell(c, {e.die().xhi - 40000, e.die().yhi - 40000});
    e.flush();
    CHECK(r.update(e).nets_rerouted > 0);
    CHECK(all_connected(e, r));
    CHECK(usage_consistent(e, r));
    t.rollback();
    e.flush();
    r.rollback_trial();
    CHECK(routes(e, r) == before);
    CHECK(usage_consistent(e, r));
  }
  r.detach();
}

/// More nets on two layers than fit: critical ones take others if that is faster.
void test_pin_timing_layer_choice() {
  Design d = make(8000);
  GlobalRouterOptions o = opts_no_m1();
  std::vector<char> late(d.num_nets(), 0);
  std::vector<Id> nets;
  {
    GlobalRouter r(o);
    r.route(d);
    const int top = r.graph()->num_layers() - 1;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
      if (r.net_edges(n).size() >= 3) nets.push_back(n);
    for (Id n : nets) d.set_net_layers(n, top - 1, top), late[static_cast<std::size_t>(n)] = 1;
  }
  o.pin_timing = true;
  std::size_t way[2] = {}, outside[2] = {};
  std::vector<std::vector<std::uint32_t>> one;
  for (const int k : {0, 1, 2}) {
    o.timing_layer_choice = k > 0;
    par::set_num_threads(k == 2 ? 1 : 4);
    GlobalRouter r(o);
    r.set_pin_timing(pin_slacks(d, late));
    r.route(d);
    CHECK(all_connected(d, r));
    CHECK(usage_consistent(d, r));
    if (k == 2) {
      CHECK(routes(d, r) == one);
      break;
    }
    one = routes(d, r);
    for (Id n : nets) way[k] += way_to_last(d, r, n);
    outside[k] = r.range_stats(d).edges_outside;
    std::printf("  %s: %zu GCells to %zu critical sinks, %zu GCell edges on other layers, overflow %.0f\n", k ? "faster of both" : "its layers only", way[k], nets.size(), outside[k], r.stats().total_overflow);
  }
  par::set_num_threads(0);
  CHECK(outside[1] > outside[0]);
  CHECK(way[1] < way[0]);
  // With short wires on M1, some pins are on no GCell edge.
  o.direct_pin_connection_gcells = opts().direct_pin_connection_gcells;
  for (const int threads : {1, 4}) {
    par::set_num_threads(threads);
    GlobalRouter r(o);
    r.set_pin_timing(pin_slacks(d, late));
    r.route(d);
    CHECK(usage_consistent(d, r));
    if (threads == 1) one = routes(d, r);
    else CHECK(routes(d, r) == one);
  }
  par::set_num_threads(0);
}

/// RouteUsage3D::first: only nets with layers and clocks, on their layers.
void test_first_usage() {
  Design d = make(8000);
  GlobalRouter r(opts());
  r.route(d);
  const int top = r.graph()->num_layers() - 1;
  const auto sum = [](const std::vector<std::vector<float>>& v, int lo = 0, int hi = 255) {
    double x = 0;
    for (int l = lo; l <= std::min<int>(hi, static_cast<int>(v.size()) - 1); ++l) x = std::accumulate(v[static_cast<std::size_t>(l)].begin(), v[static_cast<std::size_t>(l)].end(), x);
    return x;
  };
  CHECK(sum(r.route_usage(d).first) == 0.0);  // whatever the others take
  std::vector<Id> nets;
  double edges = 0;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
    if (r.net_edges(n).size() >= 4) nets.push_back(n), edges += static_cast<double>(r.net_edges(n).size());
  // Clocks count where they are.
  const std::set<Id> clocks(nets.begin(), nets.end());
  const RouteUsage3D c = r.route_usage(d, [&](Id n) { return clocks.contains(n); });
  CHECK(std::abs(sum(c.first) - edges) < 1e-3 * edges);
  for (std::size_t l = 0; l < c.first.size(); ++l)
    for (std::size_t b = 0; b < c.first[l].size(); ++b) CHECK(c.first[l][b] <= c.demand[l][b] + 1e-3f);
  // Nets with layers on these layers, before the router put them there, too.
  for (Id n : nets) d.set_net_layers(n, top - 1, top);
  const RouteUsage3D u = r.route_usage(d);
  CHECK(std::abs(sum(u.first, top - 1, top) - edges) < 1e-3 * edges);
  CHECK(sum(u.first, 0, top - 2) == 0.0);
  for (int l = 0; l < top - 1; ++l) CHECK(u.first[static_cast<std::size_t>(l)].empty());  // takes no memory
  // And where its pins went.
  const Id net = nets.front();
  for (Id p : std::vector<Id>(d.net_pins(net).begin(), d.net_pins(net).end()))
    if (const Id cell = d.pin(p).cell; cell != kInvalidId) d.move_cell(cell, {d.die().xlo, d.die().ylo});
  CHECK(sum(r.route_usage(d).first) != sum(u.first));
}

void test_trial_rollback_restores_routes() {
  Design d = make(8000);
  d.set_tracking(true);
  GlobalRouter r(opts());
  r.attach(d);
  r.route(d);
  const auto before = routes(d, r);
  const GlobalRouteResult s0 = r.stats();
  {
    Transaction t(d);
    r.begin_trial();
    for (Id c = 50; c < 60; ++c) d.move_cell(c, {d.die().xhi - 40000, d.die().yhi - 40000});
    d.flush();
    const RerouteResult u = r.update(d);
    CHECK(u.nets_rerouted > 0);
    CHECK(routes(d, r) != before);
    t.rollback();
    d.flush();
    r.rollback_trial();
  }
  CHECK(routes(d, r) == before);
  const GlobalRouteResult s1 = r.stats();
  CHECK(s1.wirelength == s0.wirelength && s1.vias == s0.vias);
  CHECK(usage_consistent(d, r));
  // The design is back where the routes are: update() has nothing to do.
  CHECK(r.update(d).nets_rerouted == 0);
  r.detach();
}

void test_cancel_leaves_consistent_state() {
  Design d = make(40000, 1300);
  GlobalRouter r(opts());
  RunControl ctl;
  ctl.request_cancel();
  const GlobalRouteResult res = r.route(d, &ctl);
  CHECK(res.cancelled);
  CHECK(usage_consistent(d, r));
  // In a job, cancelled midway.
  GlobalRouter r2(opts());
  JobHandle job = start_job("route", [&](RunControl& c) { r2.route(d, &c); });
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  job.cancel();
  job.wait();
  CHECK(job.state() == JobState::Done || job.state() == JobState::Cancelled);
  CHECK(usage_consistent(d, r2));
}

void test_route_usage_matches_stats() {
  Design d = make(8000);
  GlobalRouter r(opts());
  const GlobalRouteResult res = r.route(d);
  const RouteUsage3D u = r.route_usage(d);
  CHECK(!u.layers_estimated);
  CHECK(std::abs(u.total_wirelength() - res.wirelength) < 1e-6 * res.wirelength);
  CHECK(u.total_vias() == res.vias);
  // Shapes add up to the same wirelength and vias.
  double wl = 0.0;
  std::uint64_t vias = 0;
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    w.clear();
    v.clear();
    r.net_shapes(d, static_cast<Id>(n), w, &v);
    for (const auto& s : w) wl += static_cast<double>(std::abs(s.b.x - s.a.x) + std::abs(s.b.y - s.a.y));
    for (const auto& s : v) vias += static_cast<std::uint64_t>(s.to - s.from);
  }
  CHECK(vias == res.vias);
  CHECK(wl == res.wirelength);
  // QoR on the routed usage: no estimate note.
  const QorReport q = compute_qor(d, {}, &u);
  CHECK(q.congestion.routed);
}

// The immutable copy a viewer draws: the same wires and vias as the router's
// own, each on a layer of its direction, adding up per layer to the usage.
void test_shapes_match_routes() {
  Design d = make(8000);
  GlobalRouter r(opts());
  CHECK(r.shapes(d) == nullptr);
  r.route(d);
  const auto check = [&] {
    const auto sh = r.shapes(d);
    CHECK(sh && sh->num_nets() == d.num_nets());
    if (!sh) return;
    const RouteUsage3D u = r.route_usage(d);
    std::vector<double> wl(static_cast<std::size_t>(u.num_layers()), 0.0);
    std::vector<std::size_t> count(wl.size(), 0);
    const BinGrid& g = sh->grid();
    std::size_t differ = 0, wrong_dir = 0, used = 0;
    std::uint64_t vias = 0;
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    for (std::size_t n = 0; n < d.num_nets(); ++n) {
      const Id net = static_cast<Id>(n);
      w.clear();
      v.clear();
      r.net_shapes(d, net, w, &v);
      const auto sw = sh->wires(net);
      const auto sv = sh->vias(net);
      CHECK(sw.size() == w.size() && sv.size() == v.size());
      const Point o{g.region().xlo, g.region().ylo};
      std::size_t k = 0;
      for (const RouteShapes::Wire q : sw) {
        if (k == w.size()) break;
        differ += o + Point{q.x, q.y} != w[k].a || o + Point{q.x1(), q.y1()} != w[k].b || q.layer != w[k].layer || q.length <= 0;
        wrong_dir += ((sh->stack().layers[q.layer].dir == LayerDir::Vertical) != (q.vertical != 0)) || (q.layer > 0 && !sh->stack().layers[q.layer].routable);
        wl[q.layer] += static_cast<double>(q.length);
        ++count[q.layer];
        ++k;
      }
      for (const auto& q : sv) vias += static_cast<std::uint64_t>(q.hi - q.lo);
    }
    CHECK(differ == 0 && wrong_dir == 0);
    CHECK(vias == u.total_vias());
    for (std::size_t l = 0; l < wl.size(); ++l) {
      CHECK(wl[l] == u.wirelength[l]);
      CHECK(count[l] == sh->wires_on(static_cast<int>(l)));
      used += count[l] > 0;
    }
    CHECK(used >= 3);
  };
  check();
  // After an incremental reroute too.
  for (Id c = 0; c < 50; ++c) d.move_cell(c, d.cell(c + 1000).loc);
  d.flush();
  r.update(d);
  check();
}

/// Where the router joins a pin.
PinSpot spot_of(const Design& d, const TrackMap& t, Id p) {
  if (!d.pin_shapes() || d.pin(p).shape < 0) return {pin_location(d, p)};
  return pin_spot(t, pin_location(d, p), d.pin_shapes()->of(d.pin(p).shape));
}

/// Every wire in its layer's direction and on a track; else a piece of at most
/// half a pitch from a pin to a track, on the pin's layer. Counts those.
bool on_tracks(const Design& d, const RouteGraph& g, Id net, const std::vector<WireSegment>& w, std::size_t* short_pieces = nullptr) {
  const TrackMap t(d, g.stack(), g.h_layers(), g.v_layers());
  for (const WireSegment& q : w) {
    const bool h = q.a.y == q.b.y;
    const LayerInfo& l = g.stack().layers[static_cast<std::size_t>(q.layer)];
    if ((l.dir == LayerDir::Horizontal) != h) return false;
    if (t.axis(h, q.layer).on(h ? q.a.y : q.a.x)) continue;
    const auto pins = d.net_pins(net);
    // Two pins may share a track from both sides.
    const Dbu len = q.b.x - q.a.x + q.b.y - q.a.y;
    const auto at_pin = std::count_if(pins.begin(), pins.end(), [&](Id p) {
      const PinSpot s = spot_of(d, t, p);
      const bool on = s.at.x >= q.a.x && s.at.x <= q.b.x && s.at.y >= q.a.y && s.at.y <= q.b.y;
      return on && s.layer == q.layer && (q.layer < t.jog || pin_reach(t, s.at, s.layer) == PinReach::OffTrack);
    });
    if (static_cast<double>(len) > static_cast<double>(at_pin) * (l.pitch + 2)) return false;
    if (short_pieces) ++*short_pieces;
  }
  return true;
}

/// Joins what the wires and vias of a net connect; true if all its pins
/// are in one piece and no two wires overlap. Wires of one layer that cross or
/// touch are connected. Pins are points on layer 0; with `t`, pins with shapes
/// are joined on the layer and at the point pin_spot() chose.
bool local_net_ok(const Design& d, Id net, const std::vector<WireSegment>& w, const std::vector<ViaShape>& v, const TrackMap* t) {
  std::vector<std::size_t> up(w.size() + v.size());
  std::iota(up.begin(), up.end(), std::size_t{0});
  auto find = [&](std::size_t a) {
    while (up[a] != a) a = up[a] = up[up[a]];
    return a;
  };
  auto on = [](const WireSegment& s, Point p) {
    return p.x >= s.a.x && p.x <= s.b.x && p.y >= s.a.y && p.y <= s.b.y;
  };
  for (std::size_t i = 0; i < v.size(); ++i)
    for (std::size_t k = 0; k < w.size(); ++k)
      if (w[k].layer >= v[i].from && w[k].layer <= v[i].to && on(w[k], v[i].at)) up[find(w.size() + i)] = find(k);
  for (std::size_t i = 0; i < w.size(); ++i)
    for (std::size_t k = i + 1; k < w.size(); ++k)
      if (w[i].layer == w[k].layer && std::max(w[i].a.x, w[k].a.x) <= std::min(w[i].b.x, w[k].b.x) &&
          std::max(w[i].a.y, w[k].a.y) <= std::min(w[i].b.y, w[k].b.y)) {
        if ((w[i].a.x == w[i].b.x) == (w[k].a.x == w[k].b.x)) return false;
        up[find(i)] = find(k);
      }
  std::size_t root = up.size();
  for (Id p : d.net_pins(net)) {
    std::size_t at = up.size();
    const PinSpot s = t ? spot_of(d, *t, p) : PinSpot{pin_location(d, p)};
    for (std::size_t i = 0; i < v.size(); ++i)
      if (v[i].from <= s.layer && s.layer <= v[i].to && v[i].at == s.at) at = find(w.size() + i);
    for (std::size_t k = 0; k < w.size(); ++k)
      if (w[k].layer == s.layer && on(w[k], s.at)) at = find(k);
    if (at == up.size() || (root != up.size() && at != root)) return false;
    root = at;
  }
  return true;
}

// Nets inside one GCell: connected on the real pin positions, no longer than
// a spanning tree and no shorter than the half-perimeter, in the totals, and
// kept up to date by update(), trials and full routes alike.
void test_nets_inside_one_gcell() {
  Design d = make(8000);
  GlobalRouter r(opts());
  const GlobalRouteResult res = r.route(d);
  auto check = [&](const GlobalRouter& gr) {
    const RouteGraph& g = *gr.graph();
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    std::size_t nets = 0, bad = 0, multi = 0;
    // To a track and back, in both directions.
    const double slack = 2.0 * (g.stack().layers[1].pitch + g.stack().layers[2].pitch);
    double wl = 0.0;
    std::uint64_t vias = 0;
    for (std::size_t n = 0; n < d.num_nets(); ++n) {
      const Id net = static_cast<Id>(n);
      if (d.net(net).removed || d.net_pins(net).size() < 2 || !gr.net_edges(net).empty()) continue;
      w.clear();
      v.clear();
      gr.net_shapes(d, net, w, &v);
      double len = 0.0;
      for (const auto& s : w) len += static_cast<double>(s.b.x - s.a.x + s.b.y - s.a.y);
      for (const auto& s : v) vias += static_cast<std::uint64_t>(s.to - s.from);
      const auto pins = d.net_pins(net);
      const bool apart = std::any_of(pins.begin(), pins.end(), [&](Id p) { return pin_location(d, p) != pin_location(d, pins[0]); });
      double star = 0.0;
      for (Id p : pins) {
        const Point a = pin_location(d, p), b = pin_location(d, pins[0]);
        star += static_cast<double>(std::abs(a.x - b.x) + std::abs(a.y - b.y));
      }
      bad += len < static_cast<double>(net_hpwl(d, net)) || len > star + slack * static_cast<double>(pins.size()) || !on_tracks(d, g, net, w) || (apart && !local_net_ok(d, net, w, v)) || !gr.net_edges(net).empty();
      multi += pins.size() > 2;
      wl += len;
      ++nets;
    }
    const GlobalRouteResult t = gr.stats();
    CHECK(nets > 100 && multi > 10 && bad == 0);
    CHECK(t.local_nets == nets && t.local_wirelength == wl && t.local_vias == vias);
    CHECK(t.wirelength > wl + 0.5 * t.gcell_wirelength && t.vias > vias && t.nets_routed > nets);
    return t;
  };
  const GlobalRouteResult t0 = check(r);
  CHECK(res.local_nets == t0.local_nets && res.wirelength == t0.wirelength && res.vias == t0.vias);

  // A cell that moves inside its GCell: only the nets that live there change.
  const RouteGraph& g = *r.graph();
  Id cell = kInvalidId;
  for (Id c = 0; c < static_cast<Id>(d.num_cells()) && cell == kInvalidId; ++c) {
    if (!d.cell(c).movable() || d.cell(c).is_macro) continue;
    bool stays = true, local = false;
    for (Id p : d.cell_pins(c)) {
      const Id n = d.pin(p).net;
      if (n == kInvalidId) continue;
      local |= d.net_pins(n).size() > 1 && pin_nodes(d, g, n).size() == 1;
      stays &= g.grid().bin_of(pin_location(d, p)) == g.grid().bin_of(pin_location(d, p) + Point{1, 0});
    }
    if (stays && local) cell = c;
  }
  CHECK(cell != kInvalidId);
  if (cell == kInvalidId) return;
  const Point home = d.cell(cell).loc;
  const auto before = routes(d, r);
  r.begin_trial();
  d.move_cell(cell, home + Point{1, 0});
  d.flush();
  CHECK(r.routes_current(d));
  const RerouteResult u = r.update(d);
  CHECK(u.nets_local > 0 && u.nets_rerouted == 0 && before == routes(d, r));
  check(r);
  CHECK(r.update(d).nets_local == 0);
  d.move_cell(cell, home);
  d.flush();
  r.rollback_trial();
  CHECK(r.update(d).nets_local == 0);
  const GlobalRouteResult t1 = check(r);
  CHECK(t1.wirelength == t0.wirelength && t1.vias == t0.vias);
  // Cells that leave their GCell and come back; then the same as a new router.
  for (Id c = 0; c < 60; ++c) d.move_cell(c, d.cell(c + 1000).loc);
  d.flush();
  r.update(d);
  const GlobalRouteResult t2 = check(r);
  GlobalRouter fresh(opts());
  fresh.route(d);
  const GlobalRouteResult t3 = check(fresh);
  CHECK(t2.local_nets == t3.local_nets && t2.local_wirelength == t3.local_wirelength && t2.local_vias == t3.local_vias);
}

// Pins closer than the limit are joined on M1 if one of them is on M1, never
// two higher ones; no tracks are counted for that; the limit is an option.
void test_short_wires_on_m1() {
  // A row of cells, one pin each in the middle, at `at` with pin shapes on layer `layer`.
  struct P {
    Point at;
    int layer;
  };
  const auto route = [](const std::vector<P>& pins, const std::string& limit, std::vector<WireSegment>& w, std::vector<ViaShape>& v, bool lef = false) {
    Design d("m1");
    d.set_die({0, 0, 40000, 40000});
    d.set_row_height(1000);
    if (lef) {
      std::vector<RoutingLayer> ls;
      for (int i = 0; i < 6; ++i) {
        RoutingLayer m;
        m.name = "M" + std::to_string(i + 1);
        m.dir = i % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
        m.pitch = 100;
        m.width = 50;
        ls.push_back(m);
      }
      d.set_routing_layers(ls);
      std::vector<Row> rows;
      for (int i = 0; i < 40; ++i) {
        Row row;
        row.origin = {0, i * 1000};
        row.site_width = row.site_step = 100;
        row.site_height = 1000;
        row.num_sites = 400;
        rows.push_back(row);
      }
      d.set_rows(rows);
    }
    auto shapes = std::make_shared<PinShapes>();
    for (int l = 0; l < 4; ++l) {
      const PinShapes::Box b{-60, -60, 60, 60, l};
      shapes->add({&b, 1});
    }
    if (lef) d.set_pin_shapes(shapes);
    const Id net = d.add_net("n");
    for (std::size_t i = 0; i < pins.size(); ++i) {
      const Id c = d.add_cell("c" + std::to_string(i), 100, 1000);
      d.move_cell(c, {pins[i].at.x, pins[i].at.y / 1000 * 1000});
      const Id p = d.connect(c, net, "A", {0, pins[i].at.y % 1000});
      if (lef) d.set_pin_shape(p, pins[i].layer);
    }
    d.flush();
    Config c;
    c.edit<GlobalRouterOptions>() = opts(10);  // GCells of 4000
    c.set("gr.user.direct_pin_connection_length", limit, "test");
    GlobalRouter r(c.of<GlobalRouterOptions>());
    const GlobalRouteResult res = r.route(d);
    w.clear();
    v.clear();
    r.net_shapes(d, net, w, &v);
    const TrackMap t(d, r.graph()->stack(), r.graph()->h_layers(), r.graph()->v_layers());
    CHECK(local_net_ok(d, net, w, v, &t) && on_tracks(d, *r.graph(), net, w));
    CHECK(r.net_edges(net).empty() || res.gcell_wirelength > 0);
    return std::all_of(w.begin(), w.end(), [](const WireSegment& q) { return q.layer == 0; });
  };
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  // On one line, in one GCell and across a border: one wire on M1.
  CHECK(route({{{1000, 500}, 0}, {{3000, 500}, 0}}, "1x", w, v) && v.empty() && w.size() == 1);
  CHECK(route({{{3000, 500}, 0}, {{5000, 500}, 0}}, "1x", w, v) && v.empty() && w.size() == 1);
  // Else the part across is on M2, not on M3: M1 is horizontal.
  const auto highest = [&] { return std::accumulate(w.begin(), w.end(), 0, [](int l, const WireSegment& q) { return std::max(l, q.layer); }); };
  for (const auto& [from, to] : {std::pair{Point{1500, 500}, Point{3000, 2900}}, {Point{3000, 500}, Point{5000, 700}}, {Point{3000, 500}, Point{5000, 1900}}}) {
    route({{from, 0}, {to, 0}}, "1x", w, v);
    CHECK(highest() == 1 && v.size() == 2);
  }
  // Not where M2 would leave the GCell: the graph counts that wire.
  route({{{3000, 3500}, 0}, {{3000, 5000}, 0}}, "1x", w, v);
  CHECK(highest() == 1 && v.size() == 2);
  // Too far; the limit as a length, and off.
  CHECK(!route({{{3000, 500}, 0}, {{7500, 500}, 0}}, "1x", w, v) && v.size() >= 2);
  CHECK(route({{{3000, 500}, 0}, {{7500, 500}, 0}}, "1.5x", w, v) && v.empty());
  CHECK(route({{{3000, 500}, 0}, {{11500, 500}, 0}}, "9000dbu", w, v) && v.empty());
  CHECK(!route({{{3000, 500}, 0}, {{5000, 500}, 0}}, "2000dbu", w, v));
  CHECK(!route({{{1000, 500}, 0}, {{1500, 500}, 0}}, "0", w, v));
  // M1 to M2 has one via, M2 to M2 no wire on M1. Pins on track crossings.
  CHECK(route({{{3050, 450}, 0}, {{5050, 450}, 1}}, "1x", w, v, true) && v.size() == 1 && v[0].from == 0 && v[0].to == 1);
  route({{{3050, 450}, 1}, {{5050, 450}, 1}}, "1x", w, v, true);
  CHECK(!w.empty() && std::none_of(w.begin(), w.end(), [](const WireSegment& q) { return q.layer == 0; }));
  // Two higher pins with one on M1 between them.
  CHECK(route({{{3050, 450}, 1}, {{3550, 450}, 0}, {{4550, 450}, 2}}, "1x", w, v, true));
  // The rails between two rows are on M1: only the usual way there.
  CHECK(!route({{{3000, 900}, 0}, {{3500, 1100}, 0}}, "1x", w, v, true));
  // Three pins, one far away: the close two on M1, one route for the third.
  route({{{3000, 500}, 0}, {{5000, 500}, 0}, {{30000, 700}, 0}}, "1x", w, v);
  CHECK(std::any_of(w.begin(), w.end(), [](const WireSegment& q) { return q.layer == 0; }));

  // The option's text.
  const auto text = [](const std::string& t) {
    Config c;
    c.set("gr.user.direct_pin_connection_length", t, "test");
    const GlobalRouterOptions o = c.of<GlobalRouterOptions>();
    return std::tuple(o.direct_pin_connection_gcells, o.direct_pin_connection_length, o.direct_pin_connection_in_dbu);
  };
  CHECK(text("0.5x") == std::tuple(0.5, 0.0, false) && text("1.5 um") == std::tuple(0.0, 1.5, false) && text("300dbu") == std::tuple(0.0, 300.0, true));
  CHECK(text("0") == std::tuple(0.0, 0.0, false));
  for (const char* bad : {"5", "x", "-1x", "1mm", ""}) {
    bool thrown = false;
    try {
      text(bad);
    } catch (const std::exception&) {
      thrown = true;
    }
    CHECK(thrown);
  }

  // A whole design: fewer wires in the GCell graph, and no more vias; the
  // check for dense spots leaves out the nets M1 joins.
  Design d = make(8000);
  GlobalRouter on(opts()), off(opts_no_m1());
  const GlobalRouteResult a = on.route(d), b = off.route(d);
  CHECK(all_connected(d, on) && all_connected(d, off));
  CHECK(static_cast<double>(a.vias) < 1.01 * static_cast<double>(b.vias) && a.gcell_wirelength < b.gcell_wirelength && a.wirelength < 1.02 * b.wirelength);
  std::printf("  M1: vias %llu -> %llu, wirelength %.4g -> %.4g, in the graph %.4g -> %.4g\n", (unsigned long long)b.vias, (unsigned long long)a.vias, b.wirelength,
              a.wirelength, b.gcell_wirelength, a.gcell_wirelength);
  CHECK(!off.routes_current(d) || !(GlobalRouter(opts()).routes_current(d)));
  Design p = make(8000, 900);
  pile_up(p, 5, p.die().width() / 10);
  CHECK(on.dense_spots(p).overflow < off.dense_spots(p).overflow);
}

// Wires stay between the bottom and the top routing layer, whichever these
// are; below them only direct pin connections, and nothing above.
void test_routing_layer_range() {
  const auto used = [](const LayerStack& st) {
    std::string s;
    for (const LayerInfo& l : st.layers) s += l.routable ? '1' : '0';
    return s;
  };
  // Which layers: by default, by name or number, and with reserved ones.
  Design t("t");
  t.set_die({0, 0, 40000, 40000});
  const auto layers = [&](std::initializer_list<const char*> reserved) {
    std::vector<RoutingLayer> ls;
    int i = 0;
    for (const char* r : reserved) {
      RoutingLayer m;
      m.name = "Metal" + std::to_string(++i);
      m.dir = i % 2 ? LayerDir::Horizontal : LayerDir::Vertical;
      m.pitch = 200, m.width = 100, m.reserved = r;
      ls.push_back(m);
    }
    t.set_routing_layers(ls);
  };
  const auto range = [&](const char* bottom, const char* top) {
    RouteUsageOptions o;
    o.bottom_routing_layer = bottom;
    o.top_routing_layer = top;
    try {
      return used(layer_stack_for(t, o));
    } catch (const std::runtime_error&) {
      return std::string("error");
    }
  };
  layers({"", "", "", "", ""});
  CHECK(range("", "") == "01111" && range("M1", "") == "11111" && range("metal1", "4") == "11110" && range("3", "Metal4") == "00110");
  CHECK(range("M7", "") == "error" && range("", "0") == "error" && range("M4", "M3") == "error" && range("", "M2") == "11000");
  layers({"", "", "", "", "blockage"});
  CHECK(range("", "") == "01110" && range("", "M5") == "01111");
  layers({"poly", "", "", "x", "", "x"});
  CHECK(range("", "") == "00101" "0" && range("1", "") == "111010");
  layers({"", ""});
  CHECK(range("", "") == "11");

  // Routes, with pins on several layers.
  Design d = make(3000);
  auto shapes = std::make_shared<PinShapes>();
  for (int l : {0, 0, 0, 1, 1, 3}) {
    const PinShapes::Box b{-300, -300, 300, 300, l};
    shapes->add({&b, 1});
  }
  std::vector<RoutingLayer> ls;
  for (const LayerInfo& i : layer_stack_for(d).layers) {
    RoutingLayer m;
    m.name = i.name, m.dir = i.dir, m.pitch = static_cast<Dbu>(i.pitch), m.width = m.pitch / 2;
    ls.push_back(m);
  }
  d.set_routing_layers(ls);
  d.set_pin_shapes(shapes);
  for (Id p = 0; p < static_cast<Id>(d.num_pins()); ++p) d.set_pin_shape(p, p % 6);
  d.flush();
  const std::vector<std::tuple<const char*, const char*, int, int>> cases{
      {"", "", 1, 5}, {"M1", "", 0, 5}, {"M3", "", 2, 5}, {"M4", "M5", 3, 4}, {"", "M4", 1, 3}};
  for (const auto& [bottom, top, lo, hi] : cases) {
    GlobalRouterOptions o = opts();
    o.bottom_routing_layer = bottom;
    o.top_routing_layer = top;
    GlobalRouter r(o);
    r.route(d);
    const RouteGraph& g = *r.graph();
    const TrackMap tm(d, g.stack(), g.h_layers(), g.v_layers());
    CHECK(tm.jog == lo && all_connected(d, r) && usage_consistent(d, r) && r.routes_current(d));
    // What the placer's density checks see.
    const RouteGraph before = r.empty_graph(d);
    CHECK(before.h_layers() == g.h_layers() && before.v_layers() == g.v_layers());
    std::size_t bad = 0, off = 0, open = 0;
    std::vector<std::size_t> on(6, 0);
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
      if (d.net_pins(n).size() < 2) continue;
      w.clear();
      v.clear();
      r.net_shapes(d, n, w, &v);
      if (w.empty() && v.empty()) continue;
      for (const WireSegment& q : w) ++on[static_cast<std::size_t>(q.layer)], bad += q.layer > hi;
      // Below: no wire on a layer that no pin of the net is on, nor right below.
      for (const WireSegment& q : w)
        if (q.layer < lo) {
          const auto pins = d.net_pins(n);
          bad += std::none_of(pins.begin(), pins.end(), [&](Id p) { const int l = spot_of(d, tm, p).layer; return l == q.layer || l + 1 == q.layer; });
        }
      off += !on_tracks(d, g, n, w);
      open += !local_net_ok(d, n, w, v, &tm);
    }
    std::printf("  %s-%s: %zu bad, %zu off tracks, %zu open, wires", bottom, top, bad, off, open);
    for (std::size_t k : on) std::printf(" %zu", k);
    std::printf("\n");
    CHECK(bad == 0 && off == 0 && open == 0 && on[static_cast<std::size_t>(lo)] > 0 && (!*top || on[static_cast<std::size_t>(hi)] > 0));
    // Direct connections on every layer with pins below the bottom one.
    for (int l = 0; l < lo; ++l) CHECK((on[static_cast<std::size_t>(l)] > 0) == (l < 3));
    o.top_routing_layer = "M6", o.bottom_routing_layer = "M5";
    GlobalRouter other(r);
    other.set_options(o);
    CHECK(!other.routes_current(d));
  }
}

// Nets over several GCells: the real wires join all pins, stay in the GCells
// of the route's straight runs or the pins', add up to the totals, and follow
// pins that move inside their GCells, in trials too.
void test_wires_reach_pins() {
  Design d = make(8000);
  GlobalRouter r(opts());
  const GlobalRouteResult res = r.route(d);
  auto check = [&](const GlobalRouter& gr) {
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    std::size_t nets = 0, bad = 0, pieces = 0;
    double wl = 0.0;
    std::uint64_t vias = 0;
    for (std::size_t n = 0; n < d.num_nets(); ++n) {
      const Id net = static_cast<Id>(n);
      w.clear();
      v.clear();
      gr.net_shapes(d, net, w, &v);
      double len = 0.0;
      for (const auto& s : w) len += static_cast<double>(s.b.x - s.a.x + s.b.y - s.a.y);
      for (const auto& s : v) vias += static_cast<std::uint64_t>(s.to - s.from);
      wl += len;
      if (gr.net_edges(net).empty()) continue;
      ++nets;
      bad += len < static_cast<double>(net_hpwl(d, net)) || !local_net_ok(d, net, w, v) || !on_tracks(d, *gr.graph(), net, w, &pieces);
    }
    const GlobalRouteResult t = gr.stats();
    CHECK(nets > 1000 && bad == 0 && pieces > 0);
    CHECK(t.wirelength == wl && t.vias == vias);
    return t;
  };
  const GlobalRouteResult t0 = check(r);
  CHECK(res.wirelength == t0.wirelength && res.vias == t0.vias && res.gcell_wirelength == t0.gcell_wirelength);
  // The same for any number of threads.
  {
    const int threads = par::num_threads();
    par::set_num_threads(1);
    GlobalRouter one(opts());
    const GlobalRouteResult t = one.route(d);
    CHECK(t.wirelength == t0.wirelength && t.vias == t0.vias);
    par::set_num_threads(threads);
  }
  // Every cell one DBU to the right: most pins stay in their GCells. After
  // the update all wires fit the pins again; a rollback brings all back.
  const auto before = routes(d, r);
  r.begin_trial();
  std::vector<std::pair<Id, Point>> old;
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); c += 7) {
    if (!d.cell(c).movable() || d.cell(c).is_macro) continue;
    old.emplace_back(c, d.cell(c).loc);
    d.move_cell(c, d.cell(c).loc + Point{1, 0});
  }
  d.flush();
  const RerouteResult u = r.update(d);
  CHECK(u.nets_local > 1000 && u.nets_local > 20 * u.nets_rerouted);
  check(r);
  for (const auto& [c, at] : old) d.move_cell(c, at);
  d.flush();
  r.rollback_trial();
  CHECK(before == routes(d, r) && r.update(d).nets_local == 0);
  const GlobalRouteResult t1 = check(r);
  CHECK(t1.wirelength == t0.wirelength && t1.vias == t0.vias);
  // A pin that left its GCell: until update(), the net shows its old route.
  const Id net = [&] {
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
      if (r.net_edges(n).size() > 3 && d.cell(d.pin(d.net_pins(n)[0]).cell).movable()) return n;
    return kInvalidId;
  }();
  CHECK(net != kInvalidId);
  if (net == kInvalidId) return;
  const Id cell = d.pin(d.net_pins(net)[0]).cell;
  const Point c = d.die().center();
  d.move_cell(cell, {d.cell(cell).loc.x < c.x ? d.die().xhi - 2000 : d.die().xlo, d.cell(cell).loc.y});
  d.flush();
  std::vector<WireSegment> w, g;
  r.net_shapes(d, net, w);
  r.net_gcell_shapes(d, net, g);
  auto length = [](const std::vector<WireSegment>& x) {
    double sum = 0.0;
    for (const auto& s : x) sum += static_cast<double>(std::abs(s.b.x - s.a.x) + std::abs(s.b.y - s.a.y));
    return sum;
  };
  CHECK(!g.empty() && length(w) > 0 && length(g) > 0 && on_tracks(d, *r.graph(), net, w));
  // Rerouting something else leaves it to update().
  r.reroute(d, {.nets = {net == 0 ? 1 : 0}});
  CHECK(r.update(d).nets_rerouted > 0);
  check(r);
}

// The point on a pin: the highest layer, then a crossing of tracks, at least
// half a wire width inside where the shape is wide enough.
void test_pin_spot() {
  Design d("spot");
  d.set_die({0, 0, 100000, 100000});
  d.set_row_height(1000);
  std::vector<RoutingLayer> ls;
  std::vector<TrackGrid> ts;
  for (int i = 0; i < 6; ++i) {
    RoutingLayer m;
    m.name = "M" + std::to_string(i + 1);
    m.dir = i % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
    m.pitch = i < 4 ? 200 : 400;
    m.width = i < 4 ? 80 : 200;
    ls.push_back(m);
    TrackGrid t;
    t.layer = i;
    t.dir = m.dir;
    t.start = 0;
    t.step = m.pitch;
    t.count = 100000 / m.pitch + 1;
    ts.push_back(t);
  }
  d.set_routing_layers(ls);
  d.set_tracks(ts);
  const LayerStack stack = layer_stack_for(d, {});
  const std::vector<int> hs{2, 4}, vs{1, 3, 5};
  const TrackMap t(d, stack, hs, vs);
  using Box = PinShapes::Box;
  auto spot = [&](Point at, std::vector<Box> b) { return pin_spot(t, at, b); };
  auto is = [](const PinSpot& s, Point at, int layer, PinSpot::Fit fit, bool fits) {
    const bool ok = s.at == at && s.layer == layer && s.fit == fit && s.fits == fits;
    if (!ok) std::fprintf(stderr, "  spot (%lld, %lld) layer %d fit %d fits %d\n", (long long)s.at.x, (long long)s.at.y, s.layer, s.fit, s.fits);
    return ok;
  };
  // Tracks at multiples of 200, wires 80 wide. The nearest crossing with 40 to the edges.
  CHECK(is(spot({1050, 1050}, {{-250, -250, 250, 250, 0}}), {1000, 1000}, 0, PinSpot::Crossing, true));
  // The same in a narrow shape: 910..1090.
  CHECK(is(spot({1000, 1050}, {{-90, -250, 90, 250, 0}}), {1000, 1000}, 0, PinSpot::Crossing, true));
  // The track at 1000 is just half a wire inside 960..1260, and too close to the edge of 961..1261.
  CHECK(is(spot({1110, 1000}, {{-150, -150, 150, 150, 0}}), {1200, 1000}, 0, PinSpot::Crossing, true));
  CHECK(is(spot({1060, 1000}, {{-100, -150, 100, 150, 0}}), {1000, 1000}, 0, PinSpot::Crossing, true));
  CHECK(is(spot({1061, 1000}, {{-100, -150, 100, 150, 0}}), {1001, 1000}, 0, PinSpot::OneTrack, true));
  // Narrower than a wire: its middle.
  CHECK(is(spot({1010, 1000}, {{-20, -200, 20, 200, 0}}), {1010, 1000}, 0, PinSpot::OneTrack, false));
  // The higher layer wins, also when only the lower one has a crossing...
  CHECK(is(spot({1100, 1000}, {{-300, -300, 300, 300, 0}, {-50, -50, 50, 50, 2}}), {1090, 1000}, 2, PinSpot::OneTrack, true));
  // ...unless a wire beside the tracks would be needed there...
  CHECK(is(spot({1100, 1100}, {{-300, -300, 300, 300, 0}, {-50, -50, 50, 50, 2}}), {1200, 1200}, 0, PinSpot::Crossing, true));
  CHECK(is(spot({1100, 1100}, {{-50, -50, 50, 50, 2}}), {1090, 1090}, 2, PinSpot::Free, true));
  // ...or no wire fits on it.
  CHECK(spot({1100, 1100}, {{-300, -300, 300, 300, 0}, {-20, -20, 20, 20, 2}}).layer == 0);
  // On one layer, the shape with a crossing.
  CHECK(is(spot({1100, 1000}, {{-60, -200, 60, 200, 0}, {100, -100, 500, 100, 0}}), {1400, 1000}, 0, PinSpot::Crossing, true));
  // M5 with M6 above: tracks at multiples of 400, 200 to the edges.
  CHECK(is(spot({2100, 2100}, {{-500, -500, 500, 500, 4}}), {2000, 2000}, 4, PinSpot::Crossing, true));
  // No shapes: the point itself on the lowest metal.
  CHECK(is(spot({123, 456}, {}), {123, 456}, 0, PinSpot::Free, false));
}

// Pins off the tracks: no wire against its layer's direction where there is
// another way, and none on a layer that forbids it.
void test_right_way_pins() {
  struct Out {
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    PinSpot spot;
    PinReach reach = PinReach::Track;
  };
  using Box = PinShapes::Box;
  // M1 runs in direction `m1`, M2 vertically, M3 horizontally, ...; tracks at multiples of 200, wires 80 wide.
  const auto run = [](LayerDir m1, std::initializer_list<int> only, const std::vector<Box>& boxes, Point at, Point other, const char* direct = "0") {
    Design d("right");
    d.set_die({0, 0, 40000, 40000});
    d.set_row_height(1000);
    std::vector<RoutingLayer> ls;
    std::vector<TrackGrid> ts;
    for (int i = 0; i < 6; ++i) {
      RoutingLayer m;
      m.name = "M" + std::to_string(i + 1);
      m.dir = i == 0 ? m1 : i % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
      m.pitch = 200;
      m.width = 80;
      m.right_way_only = std::find(only.begin(), only.end(), i) != only.end();
      ls.push_back(m);
      for (const LayerDir dir : {LayerDir::Horizontal, LayerDir::Vertical}) ts.push_back({i, dir, 0, 200, 201});
    }
    d.set_routing_layers(ls);
    d.set_tracks(ts);
    auto shapes = std::make_shared<PinShapes>();
    shapes->add(boxes);
    d.set_pin_shapes(shapes);
    const Id net = d.add_net("n");
    for (const Point p : {at, other}) {
      const Id c = d.add_cell(p == at ? "a" : "b", 100, 1000);
      d.move_cell(c, p);
      d.set_pin_shape(d.connect(c, net, "A", {0, 0}), 0);
    }
    d.flush();
    Config c;
    c.edit<GlobalRouterOptions>() = opts(10);
    c.set("gr.user.direct_pin_connection_length", direct, "test");
    GlobalRouter r(c.of<GlobalRouterOptions>());
    r.route(d);
    Out o;
    r.net_shapes(d, net, o.w, &o.v);
    const TrackMap t(d, r.graph()->stack(), r.graph()->h_layers(), r.graph()->v_layers());
    o.spot = spot_of(d, t, d.net_pins(net)[0]);
    o.reach = pin_reach(t, o.spot.at, o.spot.layer);
    CHECK(local_net_ok(d, net, o.w, o.v, &t));
    return o;
  };
  // Wires against the direction of their layer, by layer; M1 runs in direction m1.
  const auto against = [](const Out& o, LayerDir m1) {
    std::vector<int> n(6, 0);
    for (const WireSegment& q : o.w) {
      const bool h = q.a.y == q.b.y;
      n[static_cast<std::size_t>(q.layer)] += h != (q.layer == 0 ? m1 == LayerDir::Horizontal : q.layer % 2 == 0);
    }
    return n;
  };
  const std::vector<int> none(6, 0);
  const LayerDir H = LayerDir::Horizontal, V = LayerDir::Vertical;
  for (const Point other : {Point{3090, 2090}, Point{30090, 25090}}) {  // in one GCell, and over several
    // Of two shapes with one track each, the one on a track of M2.
    Out o = run(H, {}, {{-60, 60, 60, 160, 0}, {60, -60, 160, 60, 0}}, {1090, 1090}, other);
    CHECK(o.spot.at == (Point{1200, 1070}) && o.reach == PinReach::Track && against(o, H) == none);
    // On a track of M3 only.
    o = run(V, {}, {{-50, -50, 50, 160, 0}}, {1090, 1090}, other);
    CHECK(o.spot.at.y == 1200 && o.spot.at.x != 1200 && o.reach == PinReach::Track && against(o, V) == none);
    // On none: a piece on M1, in its direction or not, whatever M2 allows.
    for (const std::initializer_list<int>& only : {std::initializer_list<int>{}, {1}, {1, 2}}) {
      o = run(H, only, {{-50, -50, 50, 50, 0}}, {1090, 1090}, other);
      CHECK(o.reach == PinReach::RightWay && against(o, H) == none);
      CHECK(std::any_of(o.w.begin(), o.w.end(), [](const WireSegment& q) { return q.layer == 0; }));
      o = run(V, only, {{-50, -50, 50, 50, 0}}, {1090, 1090}, other);
      CHECK(o.reach == PinReach::RightWay && against(o, V) == none);
    }
    // A pin on M2: beside the tracks there, if that is allowed, or by no rule.
    o = run(H, {}, {{-50, -50, 50, 50, 1}}, {1090, 1090}, other);
    CHECK(o.reach == PinReach::OffTrack && against(o, H) == none);
    o = run(H, {1}, {{-50, -50, 50, 50, 1}}, {1090, 1090}, other);
    CHECK(o.reach == PinReach::None && against(o, H) == none);
    // Not if it has a lower shape with a way.
    o = run(H, {}, {{-50, -50, 50, 50, 1}, {-50, -50, 50, 50, 0}}, {1090, 1090}, other);
    CHECK(o.spot.layer == 0 && o.reach == PinReach::RightWay && against(o, H) == none);
    // M1 with a rule: only on its tracks.
    o = run(H, {0, 1}, {{-50, -50, 50, 50, 0}}, {1090, 1090}, other);
    CHECK(o.reach == PinReach::None && against(o, H) == none);
  }
  // Direct connections do not either, whatever the LEF allows.
  Out o;
  for (const std::initializer_list<int>& only : {std::initializer_list<int>{}, {0}})
    for (const LayerDir m1 : {H, V}) {
      o = run(m1, only, {{-100, -100, 100, 100, 0}}, {1000, 1000}, {2000, 1400}, "1x");
      CHECK(!o.v.empty() && against(o, m1) == none);
    }
  o = run(H, {0}, {{-100, -100, 100, 100, 0}}, {1000, 1000}, {2000, 1000}, "1x");
  CHECK(o.v.empty() && o.w.size() == 1 && against(o, H) == none);
}

// Pins with shapes on several layers: joined on their layer at the chosen
// point, no piece against the layer's direction above M2, also after updates.
void test_pins_on_their_layers() {
  Design d = make(8000);
  auto shapes = std::make_shared<PinShapes>();
  using Box = PinShapes::Box;
  for (const std::vector<Box>& b : std::initializer_list<std::vector<Box>>{
           {{-50, -50, 50, 50, 0}},                                       // no track
           {{-1000, -1000, 1000, 1000, 0}},                               // a crossing
           {{-1000, -1000, 1000, 1000, 0}, {-900, -900, 900, 900, 2}},    // M3 over M1
           {{-2000, -2000, 2000, 2000, 4}},                               // M5
           {{-450, -450, 450, 450, 3}},                                   // M4, often off the tracks
           {{-900, -300, 900, 300, 5}}})
    shapes->add(b);
  d.set_pin_shapes(shapes);
  for (Id p = 0; p < static_cast<Id>(d.num_pins()); ++p) d.set_pin_shape(p, p % 7 - 1);
  d.flush();
  GlobalRouter r(opts());
  r.route(d);
  auto check = [&](const GlobalRouter& gr) {
    const TrackMap t(d, gr.graph()->stack(), gr.graph()->h_layers(), gr.graph()->v_layers());
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    std::size_t nets = 0, off = 0, open = 0, pieces = 0;
    for (Id net = 0; net < static_cast<Id>(d.num_nets()); ++net) {
      if (d.net_pins(net).size() < 2) continue;
      w.clear();
      v.clear();
      gr.net_shapes(d, net, w, &v);
      if (w.empty() && v.empty()) continue;
      ++nets;
      off += !on_tracks(d, *gr.graph(), net, w, &pieces);
      open += !local_net_ok(d, net, w, v, &t);
    }
    if (off || open) std::fprintf(stderr, "  %zu nets: %zu off tracks, %zu open\n", nets, off, open);
    CHECK(nets > 5000 && off == 0 && open == 0 && pieces > 0);
  };
  check(r);
  // The graph's routes depend on the layer a pin is joined on, not on where
  // in its shape.
  // (Not with M1: a pin's place in its shape decides what it is close to.)
  GlobalRouter s(opts_no_m1());
  s.route(d);
  check(s);
  Design points = make(8000);
  auto small = std::make_shared<PinShapes>();
  for (int l : {0, 0, 2, 4, 3, 5}) {
    const PinShapes::Box b{-300, -300, 300, 300, l};
    small->add({&b, 1});
  }
  points.set_pin_shapes(small);
  for (Id p = 0; p < static_cast<Id>(points.num_pins()); ++p) points.set_pin_shape(p, p % 7 - 1);
  GlobalRouter q(opts_no_m1());
  q.route(points);
  CHECK(routes(d, s) == routes(points, q));
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); c += 5)
    if (d.cell(c).movable()) d.move_cell(c, d.cell(c).loc + Point{70, 0});
  d.flush();
  CHECK(r.update(d).nets_local > 0);
  check(r);
}

// Snapping: tracks of the input with their range, several sets, and assumed
// ones with a fractional pitch.
void test_track_axis() {
  const std::vector<TrackLines> one{{0, LayerDir::Horizontal, 100, 200, 5}};  // 100 .. 900
  const TrackAxis a(one, false), more(one, true);
  CHECK(a.nearest(199) == 100 && a.nearest(201) == 300 && a.nearest(-500) == 100 && a.nearest(5000) == 900);
  CHECK(more.nearest(-500) == -500 && more.nearest(5001) == 5100 && a.on(300) && !a.on(301));
  CHECK(a.nearest_in(390, 200, 420) == 300 && a.nearest_in(420, 410, 650) == 500 && a.nearest_in(350, 320, 480) == 300);
  const std::vector<TrackLines> two{{0, LayerDir::Horizontal, 0, 200, 5}, {0, LayerDir::Horizontal, 1000, 300, 4}};
  const TrackAxis b(two, false);
  CHECK(b.nearest(710) == 800 && b.nearest(1020) == 1000 && b.nearest(1290) == 1300);
  const std::vector<TrackLines> third{{0, LayerDir::Horizontal, 2.0 / 3, 4.0 / 3, 900}};
  const TrackAxis c(third, true);
  std::size_t tracks = 0;
  for (Dbu v = 0; v < 1200; ++v) {
    CHECK(std::abs(c.nearest(v) - v) <= 1 && c.on(c.nearest(v)));
    tracks += c.on(v);
  }
  CHECK(tracks == 900);  // as many as the pitch says
  CHECK(TrackAxis().nearest(7) == 7);
}

// GCells of a number of tracks of one layer.
void test_gcell_tracks() {
  Design d = make(8000);
  auto grid = [&](double tracks, const std::string& layer) {
    GlobalRouterOptions o = opts();
    o.gcell_tracks = tracks;
    o.gcell_layer = layer;
    return GlobalRouter(o).gcell_grid(d);
  };
  const LayerStack st = layer_stack_for(d);
  for (const auto& [layer, l] : {std::pair<std::string, std::size_t>{"M2", 1}, {"m2", 1}, {"metal2", 1}, {"2", 1}, {"M5", 4}}) {
    const BinGrid g = grid(15, layer);
    const double side = 15 * st.layers[l].pitch;
    CHECK(static_cast<double>(g.bin_width()) >= side && static_cast<double>(g.bin_width()) < 1.1 * side + 1);
    CHECK(static_cast<double>(g.bin_height()) >= side && static_cast<double>(g.bin_height()) < 1.1 * side + 1);
  }
  for (const char* bad : {"M9", "poly", "0", ""}) {
    bool thrown = false;
    try {
      grid(15, bad);
    } catch (const std::runtime_error&) {
      thrown = true;
    }
    CHECK(thrown);
  }
}

// local_net_tracks: nets inside one GCell lower the capacities around it, and
// the capacities follow moves and trials.
void test_local_net_tracks() {
  Design d = make(8000);
  GlobalRouterOptions o = opts_wires_only();
  GlobalRouter off(o);
  off.route(d);
  o.local_net_tracks = true;
  GlobalRouter r(o);
  r.route(d);
  auto caps = [](const GlobalRouter& gr) {
    std::vector<float> c;
    for (std::uint32_t e = 0; e < gr.graph()->num_edges(); ++e) {
      c.push_back(gr.graph()->cap(e));
      for (int l : gr.graph()->layers_of(e)) c.push_back(gr.graph()->layer_cap(l, e));
    }
    return c;
  };
  const auto full = caps(off), first = caps(r);
  std::size_t less = 0, more = 0;
  for (std::size_t i = 0; i < full.size(); ++i) less += first[i] < full[i], more += first[i] > full[i];
  CHECK(less > 100 && more == 0);
  CHECK(r.route_usage(d).total_wirelength() == r.stats().wirelength);
  // Moves in a trial, rolled back; then for good: as a new router.
  std::vector<Point> home;
  for (Id c = 0; c < 60; ++c) home.push_back(d.cell(c).loc);
  auto move = [&] {
    for (Id c = 0; c < 60; ++c) d.move_cell(c, d.cell(c + 1000).loc);
    d.flush();
    r.update(d);
  };
  r.begin_trial();
  move();
  CHECK(caps(r) != first);
  r.rollback_trial();
  CHECK(caps(r) == first);
  for (Id c = 0; c < 60; ++c) d.move_cell(c, home[static_cast<std::size_t>(c)]);
  d.flush();
  CHECK(r.update(d).nets_rerouted == 0 && caps(r) == first);
  move();
  GlobalRouter fresh(o);
  fresh.route(d);
  CHECK(caps(r) == caps(fresh));
}

/// Real wires and vias of a net, to compare.
std::vector<std::array<Dbu, 5>> real_wires(const Design& d, const GlobalRouter& r, Id n) {
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  r.net_shapes(d, n, w, &v);
  std::vector<std::array<Dbu, 5>> out;
  for (const auto& q : w) out.push_back({q.a.x, q.a.y, q.b.x, q.b.y, q.layer});
  for (const auto& q : v) out.push_back({q.at.x, q.at.y, q.from, q.to, -1});
  return out;
}

/// The wires and vias of a net with this status, as real_wires() gives them.
std::vector<std::array<Dbu, 5>> wires_with(const GlobalRouter& r, Id n, WireStatus want) {
  std::vector<std::array<Dbu, 5>> out;
  const auto t = r.statuses();
  const std::size_t i = t ? t->find(n) : StoredWires::kNone;
  if (i == StoredWires::kNone) return out;
  const Point o = t->from();
  t->each(
      i,
      [&](const WireShape& w, WireStatus s) {
        if (s == want) out.push_back({o.x + w.x, o.y + w.y, o.x + w.x1(), o.y + w.y1(), w.layer});
      },
      [&](const ViaStack& v, WireStatus s) {
        if (s == want) out.push_back({o.x + v.x, o.y + v.y, v.lo, v.hi, -1});
      });
  return out;
}

/// Cells with pins that have shapes on several layers, and wire widths.
Design lef_like_design() {
  Design d = make(3000, 1200);
  auto shapes = std::make_shared<PinShapes>();
  for (int l : {0, 0, 0, 1, 1, 3}) {
    const PinShapes::Box b{-400, -400, 400, 400, l};
    shapes->add({&b, 1});
  }
  std::vector<RoutingLayer> ls(d.routing_layers().begin(), d.routing_layers().end());
  for (RoutingLayer& l : ls) l.width = l.pitch / 2;
  d.set_routing_layers(ls);
  d.set_pin_shapes(shapes);
  for (Id p = 0; p < static_cast<Id>(d.num_pins()); ++p) d.set_pin_shape(p, p % 6);
  d.flush();
  return d;
}

/// In how many pieces a net is, from nothing but where its wires, vias and pins
/// are. Every shape with every other one.
int pieces(const Design& d, const GlobalRouter& r, Id n) {
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  r.net_shapes(d, n, w, &v);
  const auto pins = d.net_pins(n);
  std::vector<std::size_t> up(w.size() + v.size() + pins.size());
  std::iota(up.begin(), up.end(), std::size_t{0});
  const auto find = [&](std::size_t a) {
    while (up[a] != a) a = up[a];
    return a;
  };
  const auto on = [](const WireSegment& q, Rect b, int l) { return q.layer == l && q.a.x <= b.xhi && q.b.x >= b.xlo && q.a.y <= b.yhi && q.b.y >= b.ylo; };
  const auto at = [](Point p) { return Rect{p.x, p.y, p.x, p.y}; };
  const TrackMap tracks(d, r.graph()->stack(), r.graph()->h_layers(), r.graph()->v_layers());
  for (std::size_t a = 0; a < w.size(); ++a)
    for (std::size_t b = 0; b < a; ++b)
      if (on(w[a], {w[b].a.x, w[b].a.y, w[b].b.x, w[b].b.y}, w[b].layer)) up[find(a)] = find(b);
  for (std::size_t a = 0; a < v.size(); ++a) {
    for (std::size_t b = 0; b < w.size(); ++b)
      if (w[b].layer >= v[a].from && w[b].layer <= v[a].to && on(w[b], at(v[a].at), w[b].layer)) up[find(w.size() + a)] = find(b);
    for (std::size_t b = 0; b < a; ++b)
      if (v[a].at == v[b].at && v[a].from <= v[b].to && v[b].from <= v[a].to) up[find(w.size() + a)] = find(w.size() + b);
  }
  for (std::size_t k = 0; k < pins.size(); ++k) {
    const std::size_t me = w.size() + v.size() + k;
    const Point p = pin_location(d, pins[k]);
    const auto touch = [&](Rect box, int l) {
      for (std::size_t b = 0; b < w.size(); ++b)
        if (on(w[b], box, l)) up[find(me)] = find(b);
      for (std::size_t b = 0; b < v.size(); ++b)
        if (v[b].from <= l && l <= v[b].to && v[b].at.x >= box.xlo && v[b].at.x <= box.xhi && v[b].at.y >= box.ylo && v[b].at.y <= box.yhi) up[find(me)] = find(w.size() + b);
    };
    const std::int32_t q = d.pin_shapes() && r.graph()->stack().source == "lef" ? d.pin(pins[k]).shape : -1;
    if (q < 0) touch(at(p), 0);
    else
      for (const PinShapes::Box& b : d.pin_shapes()->of(q)) {
        // The router's own wires end well inside the pin; stored ones may have been made for other places, and count if the metal touches.
        const Dbu h = r.has_kept(n) ? tracks.width[static_cast<std::size_t>(b.layer)] / 2 : -1;
        touch(h < 0 ? pin_contact(tracks, p, b) : Rect{p.x + b.xlo - h, p.y + b.ylo - h, p.x + b.xhi + h, p.y + b.yhi + h}, b.layer);
      }
  }
  int count = 0;
  for (std::size_t a = 0; a < up.size(); ++a) count += find(a) == a;
  return count;
}
/// All of them.
std::vector<std::vector<std::array<Dbu, 5>>> shape_list(const Design& d, const GlobalRouter& r) {
  std::vector<std::vector<std::array<Dbu, 5>>> v;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) v.push_back(real_wires(d, r, n));
  return v;
}
Dbu length_of(const WireSegment& w) { return w.b.x - w.a.x + w.b.y - w.a.y; }

std::size_t open_nets(const Design& d, const GlobalRouter& r, const char* after) {
  std::size_t bad = 0;
  Id one = kInvalidId;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
    if (!d.net(n).removed && d.net_pins(n).size() > 1 && pieces(d, r, n) != 1) ++bad, one = n;
  if (bad) std::fprintf(stderr, "  %zu nets not connected after %s, such as %d (fixed wires: %d, all: %d)\n", bad, after, static_cast<int>(one), r.has_kept(one), r.all_kept(one));
  return bad;
}

/// The bits per net against all wires.
bool bits_right(const Design& d, const GlobalRouter& r) {
  const auto t = r.statuses();
  std::size_t bad = 0;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    const std::size_t fixed = wires_with(r, n, WireStatus::Fixed).size();
    bad += r.has_kept(n) != (fixed > 0);
    if (r.all_kept(n)) bad += fixed != real_wires(d, r, n).size();
  }
  std::size_t shapes = 0;
  if (t)
    for (const auto& q : t->nets()) {
      const auto c = t->count(q.net);
      shapes += c[1] + c[2];
      bad += c[1] + c[2] == 0;  // a net without any of these has nothing to store
    }
  if (bad) std::fprintf(stderr, "  bits of %zu nets do not fit their wires\n", bad);
  return bad == 0 && (t == nullptr) == (shapes == 0);
}

// Fixed wires stay to the last segment through every way to change routes, and
// count in the usage; the other nets go around them, and pins that move away
// are joined to them.
void test_fixed_wires() {
  for (const bool local_tracks : {false, true}) {
    Design d = make(6000, 1200);
    d.set_tracking(true);
    GlobalRouterOptions o = opts();
    o.local_net_tracks = local_tracks;
    o.max_iterations = 20;
    GlobalRouter r(o);
    CHECK(!r.has_wires(0) && !r.statuses());
    r.attach(d);
    r.route(d);
    CHECK(!r.statuses() && open_nets(d, r, "the first route") == 0);  // costs nothing before there is another status
    std::vector<Id> some;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 7)
      if (r.has_wires(n)) some.push_back(n);
    CHECK(some.size() > 500 && !r.has_kept(some[0]));
    const auto c = r.set_wire_status(d, some, WireStatus::Fixed);
    CHECK(c.nets == some.size() && c.released == 0 && r.set_wire_status(d, some, WireStatus::Fixed).same == some.size());
    std::map<Id, std::vector<std::array<Dbu, 5>>> was;
    std::size_t with_edges = 0;
    for (Id n : some) was[n] = real_wires(d, r, n), with_edges += !r.net_edges(n).empty();
    CHECK(with_edges > 300);
    const auto same = [&](const char* after) {
      std::size_t bad = 0;
      for (const auto& [n, w] : was) bad += wires_with(r, n, WireStatus::Fixed) != w || !r.has_kept(n);
      if (bad) std::fprintf(stderr, "  %zu fixed nets changed after %s\n", bad, after);
      return bad == 0 && bits_right(d, r);
    };
    CHECK(same("fixing") && usage_consistent(d, r));
    const auto edges = routes(d, r);

    // A full route, on the same grid: the same tracks.
    r.route(d);
    CHECK(same("a full route") && usage_consistent(d, r) && all_connected(d, r) && open_nets(d, r, "a full route") == 0);
    std::size_t other = 0;
    const auto now = routes(d, r);
    for (Id n : some) other += now[static_cast<std::size_t>(n)] != edges[static_cast<std::size_t>(n)];
    if (other) std::fprintf(stderr, "  %zu of %zu fixed nets take other GCell edges\n", other, some.size());
    CHECK(other == 0);
    for (RouteStage st : {RouteStage::Pattern, RouteStage::RipupReroute, RouteStage::LayerAssign, RouteStage::RipupReroute}) {
      r.run_stage(d, st);
      CHECK(same(route_stage_name(st)) && usage_consistent(d, r));
    }

    // Asked to reroute them, or their region.
    CHECK(r.reroute(d, {.nets = some}).nets_kept == some.size() && same("reroute"));
    CHECK(r.reroute_region(d, {0, 0, d.die().xhi / 2, d.die().yhi / 2}).nets_kept > 50 && same("a region") && usage_consistent(d, r));

    // Cells move: the wires stay, and new ones lead to the pins.
    std::vector<Point> home;
    for (Id i = 0; i < 300; ++i) home.push_back(d.cell(i).loc);
    for (Id i = 0; i < 300; ++i) d.move_cell(i, home[static_cast<std::size_t>((i + 150) % 300)]);
    d.flush();
    const auto k = r.kept_nets(d);
    CHECK(k.nets == some.size() && k.open > 20 && k.open < 400 && k.open_pins >= k.open);
    r.update(d);
    CHECK(r.kept_nets(d).open == 0 && same("moves") && usage_consistent(d, r) && open_nets(d, r, "moves") == 0);
    CHECK(r.routes_current(d));
    r.route(d);
    CHECK(same("a full route after moves") && usage_consistent(d, r) && open_nets(d, r, "a full route after moves") == 0);
    CHECK(r.routes_current(d) && r.kept_nets(d).open == 0);
    CHECK(r.update(d).nets_rerouted == 0);
    for (RouteStage st : {RouteStage::Pattern, RouteStage::RipupReroute, RouteStage::LayerAssign}) {
      r.run_stage(d, st);
      CHECK(same(route_stage_name(st)) && usage_consistent(d, r));
    }
    CHECK(open_nets(d, r, "stages after moves") == 0);

    // Without a graph, and on another one.
    r.clear_routes();
    CHECK(!r.routed() && !r.complete() && same("clear_routes") && r.nets_through(d, d.die()).size() == some.size());
    const auto alone = r.shapes(d);
    CHECK(alone && alone->num_wires() > 0 && alone->wires(some[1]).size() + alone->vias(some[1]).size() == was[some[1]].size());
    GlobalRouterOptions coarse = o;
    coarse.gcell_rows = 9.0;
    r.set_options(coarse);
    r.route(d);
    CHECK(same("another grid") && usage_consistent(d, r) && open_nets(d, r, "another grid") == 0);
    r.set_options(o);
    r.route(d);
    const GlobalRouter copy = r;
    CHECK(wires_with(copy, some[0], WireStatus::Fixed) == was[some[0]]);

    // Taken out with the others left, and back.
    auto all = r.remove_all_routes();
    CHECK(!r.routed() && same("removing the others"));
    CHECK(r.restore_routes(std::move(all)) > 0 && r.routed() && same("undo") && usage_consistent(d, r) && open_nets(d, r, "undo") == 0);
    auto gone = r.remove_routes(d, some);
    CHECK(gone.nets() == some.size() && !r.has_wires(some[0]) && r.kept_nets(d).nets == 0 && usage_consistent(d, r) && bits_right(d, r));
    CHECK(r.restore_routes(std::move(gone)) == some.size() && same("putting them back") && usage_consistent(d, r));

    // Free again: like any other net.
    const auto free = r.set_wire_status(d, some, WireStatus::Global);
    CHECK(free.released == some.size() && free.outdated >= k.open && !r.statuses() && bits_right(d, r));
    r.update(d);
    CHECK(all_connected(d, r) && usage_consistent(d, r) && open_nets(d, r, "freeing them") == 0);
    for (Id n : some) CHECK(r.route_is_current(d, n));
  }

  // Detailed: replaced where a net's pins moved, and everywhere if keep_detailed is off.
  Design d = make(3000, 1200);
  GlobalRouterOptions o = opts();
  GlobalRouter r(o);
  r.route(d);
  const Id c = routed_cell(d, r, 5);
  Id net = kInvalidId;
  for (Id p : d.cell_pins(c))
    if (const Id n = d.pin(p).net; n != kInvalidId && !r.net_edges(n).empty()) net = n;
  std::vector<Id> all(d.num_nets());
  std::iota(all.begin(), all.end(), 0);
  r.set_wire_status(d, all, WireStatus::Detailed);
  const std::size_t marked = r.detailed_nets();
  d.move_cell(c, {d.die().xhi - d.cell(c).loc.x - 2000, d.cell(c).loc.y});
  d.flush();
  r.update(d);
  const auto n = r.count_statuses(d, all);
  CHECK(wires_with(r, net, WireStatus::Detailed).empty() && n.wires[0] > 0 && n.wires[1] > 10 * n.wires[0] && n.wires[2] == 0 && n.nets_kept == 0 && bits_right(d, r));
  CHECK(usage_consistent(d, r) && open_nets(d, r, "moving a cell with detailed wires") == 0 && r.detailed_nets() < marked);
  const auto was = shape_list(d, r);
  const std::size_t left = r.detailed_nets();
  r.route(d);
  CHECK(r.detailed_nets() == left && usage_consistent(d, r) && bits_right(d, r) && open_nets(d, r, "a route around detailed wires") == 0);
  const auto now = shape_list(d, r);
  std::size_t changed = 0;
  for (Id k : all) changed += !wires_with(r, k, WireStatus::Detailed).empty() && now[static_cast<std::size_t>(k)] != was[static_cast<std::size_t>(k)];
  CHECK(changed == 0);
  // Taken to another router, as from a file.
  GlobalRouter r2(o);
  auto file = std::make_shared<StoredWires>(*r.wires(d, true));
  const StoredWires sent = *file;
  const auto took = r2.set_wires(d, file);
  CHECK(took.nets == sent.nets().size() && took.global == took.nets - left && took.open == 0 && took.fixed == 0 && !r2.routed());
  CHECK(r2.wires(d, true)->same_wires(sent) && r2.shapes(d)->num_wires() == r.shapes(d)->num_wires());
  r2.route(d);
  CHECK(r2.detailed_nets() == left && usage_consistent(d, r2) && bits_right(d, r2) && open_nets(d, r2, "a route around wires that were read") == 0);
  // A pin that these wires miss: only this net is routed anew.
  file = std::make_shared<StoredWires>(sent);
  const Id lone = routed_cell(d, r, 40);
  const Point home = d.cell(lone).loc;
  d.move_cell(lone, {d.die().xhi - home.x - 2000, home.y});
  d.flush();
  const auto moved = r2.set_wires(d, file);
  CHECK(moved.open > 0 && moved.open <= d.cell_pins(lone).size());
  r2.route(d);
  CHECK(r2.detailed_nets() == left - moved.open && usage_consistent(d, r2) && open_nets(d, r2, "a route of what was open") == 0);
  // The option, in an update and in a full route.
  o.keep_detailed = false;
  r2.set_options(o);
  std::vector<Id> some(all.begin(), all.begin() + 200);
  CHECK(r2.reroute(d, {.nets = some}).nets_kept == 0 && usage_consistent(d, r2));
  r2.route(d);
  CHECK(!r2.statuses() && r2.detailed_nets() == 0 && usage_consistent(d, r2));
  r.set_wire_status(d, all, WireStatus::Detailed);
  r.clear_routes();
  CHECK(!r.statuses() && !r.routed());  // for the placement: only fixed ones stay
}

// Single fixed wires of a net: the router keeps those and makes the rest.
double total_demand(const CongestionMap& m) {
  double sum = 0.0;
  for (int y = 0; y < m.ny(); ++y)
    for (int x = 0; x < m.nx(); ++x) sum += m.demand(x, y);
  return sum;
}
double total_demand(const RouteDemand& d) { return std::accumulate(d.h_use.begin(), d.h_use.end(), 0.0) + std::accumulate(d.v_use.begin(), d.v_use.end(), 0.0); }

// What placement sees of fixed wires: the tracks they take, once, and only
// what their nets still need.
void test_fixed_wires_in_estimates() {
  Design d = make(6000, 1200);
  GlobalRouter r(opts());
  const GlobalRouter empty(opts());
  r.route(d);
  // Without fixed wires: as if there were none of this.
  CongestionMap plain = r.make_map(d), rudy = plain;
  CHECK(!r.kept_tracks(d, plain.grid()));
  r.estimate_congestion(d, plain);
  estimate_rudy(d, rudy);
  rudy.scale_demand(0.5 * (1.0 / static_cast<double>(rudy.grid().bin_width()) + 1.0 / static_cast<double>(rudy.grid().bin_height())));
  std::size_t other = 0;
  for (int y = 0; y < plain.ny(); ++y)
    for (int x = 0; x < plain.nx(); ++x) other += plain.demand(x, y) != rudy.demand(x, y);
  CHECK(other == 0);
  const RouteDemand look = empty.pattern_demand(d), same = r.pattern_demand(d);
  CHECK(look.h_use == same.h_use && look.v_use == same.v_use && look.h_cap == same.h_cap);

  // All wires fixed: the map has their length, and nothing else.
  std::vector<Id> all(d.num_nets());
  std::iota(all.begin(), all.end(), 0);
  r.set_wire_status(d, all, WireStatus::Fixed);
  const auto edges = routes(d, r);
  r.clear_routes();
  CongestionMap m = r.make_map(d);
  r.estimate_congestion(d, m);
  const LayerStack st = layer_stack_for(d);
  double tracks = 0.0;
  std::vector<WireSegment> w;
  for (Id n : all) {
    w.clear();
    r.net_shapes(d, n, w);
    for (const WireSegment& q : w)
      if (q.layer > 0) tracks += static_cast<double>(length_of(q)) / static_cast<double>(st.layers[static_cast<std::size_t>(q.layer)].dir == LayerDir::Vertical ? m.grid().bin_height() : m.grid().bin_width());
  }
  const double fixed = total_demand(m);
  std::fprintf(stderr, "  tracks in use: %.0f estimated, %.0f with all wires fixed (their length: %.0f)\n", total_demand(plain), fixed, tracks);
  CHECK(fixed > 0.97 * tracks && fixed < 1.1 * tracks);
  CHECK(r.kept_tracks(d, m.grid()) == r.kept_tracks(d, m.grid()));  // made once
  // The quick pass has their edges, no others.
  std::size_t use = 0;
  for (const auto& e : edges) use += e.size();
  const RouteGraph clean = r.empty_graph(d);
  RouteGraph g = clean;
  r.kept_tracks(d, m.grid())->take_from(g);
  double taken = 0.0;
  for (std::uint32_t e = 0; e < g.num_edges(); ++e) taken += clean.cap(e) - g.cap(e);
  CHECK(taken > 0.9 * static_cast<double>(use) && taken < 1.1 * static_cast<double>(use));
  const RouteDemand q = r.pattern_demand(d, 12.0), q0 = empty.pattern_demand(d, 12.0), qk = empty.pattern_demand(d, 12.0, &r);
  CHECK(q.h_use == qk.h_use && q.v_use == qk.v_use && q.h_use != q0.h_use);
  // These GCells are larger, and pins of one GCell or two can be joined on M1 there: not with wires that are fixed.
  const double no_m1 = total_demand(GlobalRouter(opts_no_m1()).pattern_demand(d, 12.0));
  std::fprintf(stderr, "  quick pass: %.0f with all wires fixed, %.0f with none (%.0f without M1)\n", total_demand(q), total_demand(q0), no_m1);
  CHECK(total_demand(q) > 0.9 * no_m1 && total_demand(q) < 1.15 * no_m1);
  // Nets with their tracks are not counted as nets that need one.
  CHECK(!empty.dense_spots(d, {.max_size = 4, .usable = 0.5}).spots.empty() && r.dense_spots(d, {.max_size = 4, .usable = 0.5}).spots.empty());

  // A cell far away: one wire from the pin to what is there.
  const Id c = 5;
  const Point home = d.cell(c).loc, away{d.die().xhi - home.x - 2000, home.y};
  d.move_cell(c, away);
  d.flush();
  CongestionMap far = r.make_map(d);
  r.estimate_congestion(d, far);
  const double way = static_cast<double>(std::abs(away.x - home.x)) * 0.5 * (1.0 / static_cast<double>(m.grid().bin_width()) + 1.0 / static_cast<double>(m.grid().bin_height()));
  std::size_t nets = 0;
  for (Id p : d.cell_pins(c)) nets += d.pin(p).net != kInvalidId && d.net_pins(d.pin(p).net).size() > 1;
  CHECK(nets > 0);
  CHECK(total_demand(far) - fixed > 0.8 * way && total_demand(far) - fixed < 1.3 * way * static_cast<double>(nets));
  CHECK(total_demand(r.pattern_demand(d, 12.0)) > total_demand(q));
  d.move_cell(c, home);
  d.flush();

  // Each wire twice, as in some DEF files: counts once.
  const auto stored = r.statuses();
  auto twice = std::make_shared<StoredWires>(stored->from(), stored->vertical());
  for (std::size_t i = 0; i < stored->nets().size(); ++i) {
    twice->begin_net(stored->nets()[i].net, 0);
    for (int k = 0; k < 2; ++k) stored->each(i, [&](const WireShape& x, WireStatus s) { twice->add(x, s); }, [&](const ViaStack& v, WireStatus s) { twice->add(v, s); });
  }
  GlobalRouter r2(opts());
  r2.set_wires(d, twice);
  CongestionMap m2 = r2.make_map(d);
  r2.estimate_congestion(d, m2);
  CHECK(std::abs(total_demand(m2) - fixed) < 1e-6 * fixed);

  // Half of the nets: between the two, not the sum.
  std::vector<Id> half;
  for (Id n : all)
    if (n % 2 == 1) half.push_back(n);
  r.remove_routes(d, half);
  CongestionMap mixed = r.make_map(d);
  r.estimate_congestion(d, mixed);
  const double lo = std::min(fixed, total_demand(plain)), hi = std::max(fixed, total_demand(plain));
  CHECK(total_demand(mixed) > 0.95 * lo && total_demand(mixed) < 1.05 * hi);

  // The whole placer with them, all wires in place afterwards; and by part of a net.
  PlacerOptions po;
  po.timing_interval = 0;
  po.max_iterations = 60;
  const auto before = r.statuses();
  const PlacementResult pr = MixedSizePlacer(po).run(d, nullptr, &r);
  CHECK(pr.hpwl > 0.0 && r.statuses()->same_wires(*before) && !r.routed());
}

// Each change of a status can be taken back: exactly if nothing was routed
// since, else as far as the wires are still there.
struct StatusState {
  std::shared_ptr<const StoredWires> stored;
  std::vector<std::vector<std::array<Dbu, 5>>> wires;
  std::vector<std::vector<std::uint32_t>> edges;
  std::vector<std::uint8_t> kept;
  double length = 0.0;
  bool current = false;
};
StatusState state_of(const Design& d, const GlobalRouter& r) {
  StatusState s{r.statuses(), shape_list(d, r), routes(d, r), {}, r.stats().wirelength, r.routes_current(d)};
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) s.kept.push_back(static_cast<std::uint8_t>(r.has_kept(n) + 2 * r.all_kept(n)));
  return s;
}
bool same_state(const StatusState& a, const StatusState& b, const char* what) {
  const bool stored = !a.stored || !b.stored ? a.stored == b.stored : a.stored->same_wires(*b.stored) && a.stored->nets().size() == b.stored->nets().size();
  const bool same = stored && a.wires == b.wires && a.edges == b.edges && a.kept == b.kept && a.length == b.length && a.current == b.current;
  if (!same) std::fprintf(stderr, "  not as before %s: stored %d, wires %d, edges %d, bits %d, length %d, current %d\n", what, stored, a.wires == b.wires, a.edges == b.edges, a.kept == b.kept, a.length == b.length, a.current == b.current);
  return same;
}
void test_undo_wire_status() {
  Design d = make(3000, 1200);
  d.set_tracking(true);
  GlobalRouter r(opts());
  r.attach(d);
  r.route(d);
  std::mt19937 rng(7);
  std::vector<Id> all(d.num_nets());
  std::iota(all.begin(), all.end(), 0);
  const auto change = [&](int kind, WireStatus to, GlobalRouter::StatusUndo& u) {
    if (kind == 0) return r.set_wire_status(d, all, to, &u);
    if (kind == 1) {
      std::vector<Id> some;
      for (Id n : all)
        if (rng() % 3 == 0) some.push_back(n);
      return r.set_wire_status(d, some, to, &u);
    }
    std::vector<GlobalRouter::WirePick> w;
    for (Id n : all)
      if (rng() % 2 == 0) w.push_back({n, false, {static_cast<std::uint32_t>(rng() % 4)}, {static_cast<std::uint32_t>(rng() % 3)}});
    return r.set_wire_status(d, w, to, &u);
  };
  // Back step by step, with a graph and without one.
  for (const bool graph : {true, false}) {
    std::vector<StatusState> was;
    std::vector<GlobalRouter::StatusUndo> undo;
    if (!graph) {
      GlobalRouter::StatusUndo u;
      change(2, WireStatus::Fixed, u);
      r.clear_routes();
    }
    for (int i = 0; i < 24; ++i) {
      was.push_back(state_of(d, r));
      undo.emplace_back();
      const auto c = change(i % 7 == 6 ? 0 : 1 + static_cast<int>(rng() % 2), static_cast<WireStatus>(rng() % 3), undo.back());
      CHECK((c.nets == 0) == (undo.back().nets() == 0) && undo.back().nets() == c.nets);
      if (graph) CHECK(bits_right(d, r) && usage_consistent(d, r));
    }
    while (!was.empty()) {
      const std::size_t n = undo.back().nets();
      const auto back = r.restore_statuses(d, std::move(undo.back()));
      CHECK(back.nets == n && back.lost == 0 && same_state(was.back(), state_of(d, r), "an undo"));
      if (graph) CHECK(bits_right(d, r) && usage_consistent(d, r));
      undo.pop_back();
      was.pop_back();
    }
    r.route(d);
  }

  // What it holds: little where only the status changes.
  r.set_wire_status(d, all, WireStatus::Global);
  GlobalRouter::StatusUndo first, second, third;
  r.set_wire_status(d, all, WireStatus::Fixed, &first);
  const std::size_t stored = r.statuses()->memory_bytes();
  r.set_wire_status(d, all, WireStatus::Detailed, &second);
  r.set_wire_status(d, std::span(&all[9], 1), WireStatus::Global, &third);
  std::fprintf(stderr, "  undo holds %zu, %zu and %zu bytes; the wires take %zu\n", first.memory_bytes(), second.memory_bytes(), third.memory_bytes(), stored);
  CHECK(first.memory_bytes() < stored / 10 && second.memory_bytes() < stored / 2 && third.memory_bytes() < 4000);
  r.restore_statuses(d, std::move(third));
  r.restore_statuses(d, std::move(second));
  r.restore_statuses(d, std::move(first));
  CHECK(!r.statuses());

  // Routed in between. Fixed wires that were set free come back, and the router goes on from them.
  std::vector<Id> some;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 5)
    if (r.has_wires(n)) some.push_back(n);
  r.set_wire_status(d, some, WireStatus::Fixed);
  const auto fixed = shape_list(d, r);
  const auto intact = [&](const char* after) {
    std::size_t bad = 0;
    for (Id n : some) bad += wires_with(r, n, WireStatus::Fixed) != fixed[static_cast<std::size_t>(n)];
    if (bad) std::fprintf(stderr, "  %zu of %zu nets without their fixed wires after %s\n", bad, some.size(), after);
    return bad == 0 && bits_right(d, r) && usage_consistent(d, r);
  };
  for (const int between : {0, 1, 2, 3}) {
    GlobalRouter::StatusUndo u;
    r.set_wire_status(d, some, WireStatus::Global, &u);
    std::vector<Point> home;
    for (Id i = 0; i < 200; ++i) home.push_back(d.cell(i).loc);
    if (between != 0)
      for (Id i = 0; i < 200; ++i) d.move_cell(i, home[static_cast<std::size_t>((i + 70) % 200)]);
    d.flush();
    if (between == 0 || between == 2) r.route(d);
    else r.update(d);
    if (between == 3) r.clear_routes();
    const auto back = r.restore_statuses(d, std::move(u));
    CHECK(back.nets == some.size() && back.lost == 0 && back.wires);
    if (r.routed()) CHECK(intact("an undo after routing"));
    else r.route(d);
    r.update(d);
    CHECK(intact("the next route") && open_nets(d, r, "an undo after routing") == 0 && r.routes_current(d));
    for (Id i = 0; i < 200; ++i) d.move_cell(i, home[static_cast<std::size_t>(i)]);
    d.flush();
    r.update(d);
    CHECK(intact("moving back") && open_nets(d, r, "moving back") == 0);
  }
  // Fixing taken back after a route: free again.
  r.set_wire_status(d, all, WireStatus::Global);
  GlobalRouter::StatusUndo u;
  r.set_wire_status(d, some, WireStatus::Fixed, &u);
  r.route(d);
  r.restore_statuses(d, std::move(u));
  CHECK(!r.statuses() && usage_consistent(d, r));
  r.update(d);
  CHECK(open_nets(d, r, "taking back a fix") == 0 && r.routes_current(d));
}

void test_partly_fixed_nets() {
  for (const bool lef : {false, true}) {
    Design d = lef ? lef_like_design() : make(6000, 1200);
    d.set_tracking(true);
    GlobalRouterOptions o = opts();
    o.max_iterations = 20;
    GlobalRouter r(o);
    r.attach(d);
    r.route(d);
    CHECK(open_nets(d, r, "the first route") == 0);
    // Every third wire and fifth via of every other net.
    std::vector<GlobalRouter::WirePick> picks;
    std::map<Id, std::vector<std::array<Dbu, 5>>> was;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 2) {
      std::vector<WireSegment> w;
      std::vector<ViaShape> v;
      r.net_shapes(d, n, w, &v);
      GlobalRouter::WirePick p{n, false, {}, {}};
      for (std::uint32_t i = static_cast<std::uint32_t>(n) % 3; i < w.size(); i += 3) p.wires.push_back(i);
      for (std::uint32_t i = static_cast<std::uint32_t>(n) % 5; i < v.size(); i += 5) p.vias.push_back(i);
      if (p.wires.empty() && p.vias.empty()) continue;
      const auto all = real_wires(d, r, n);
      for (std::uint32_t i : p.wires) was[n].push_back(all[i]);
      for (std::uint32_t i : p.vias) was[n].push_back(all[w.size() + i]);
      picks.push_back(std::move(p));
    }
    const auto before = shape_list(d, r);
    const auto c = r.set_wire_status(d, picks, WireStatus::Fixed);
    CHECK(c.nets == picks.size() && c.nets > (lef ? 20u : 1000u) && c.released == 0 && c.outdated == 0);
    CHECK(shape_list(d, r) == before);  // nothing but the status changed
    const auto good = [&](const char* after, bool joined = true) {
      std::size_t bad = 0;
      for (const auto& [n, w] : was) bad += wires_with(r, n, WireStatus::Fixed) != w;
      if (bad) std::fprintf(stderr, "  the fixed wires of %zu nets changed after %s\n", bad, after);
      const bool use = !r.routed() || usage_consistent(d, r);
      if (!use) std::fprintf(stderr, "  usage wrong after %s\n", after);
      return bad == 0 && use && bits_right(d, r) && (!joined || open_nets(d, r, after) == 0);
    };
    CHECK(good("fixing") && r.kept_nets(d).open == 0);
    std::vector<Id> nets;
    for (const auto& [n, w] : was) nets.push_back(n);
    const double length = r.stats().wirelength;
    CHECK(r.reroute(d, {.nets = nets}).nets_rerouted > 0 && good("reroute"));
    r.route(d);
    CHECK(good("a full route") && r.kept_nets(d).open == 0 && r.stats().wirelength < 1.3 * length);
    for (RouteStage st : {RouteStage::Pattern, RouteStage::RipupReroute, RouteStage::LayerAssign, RouteStage::RipupReroute}) {
      r.run_stage(d, st);
      CHECK(good(route_stage_name(st)));
    }
    r.reroute_region(d, {0, 0, d.die().xhi / 2, d.die().yhi / 2});
    CHECK(good("a region"));

    // Moves, also in a trial that is taken back.
    const Id some = static_cast<Id>(std::min<std::size_t>(200, d.num_cells()));
    std::vector<Point> home;
    for (Id i = 0; i < some; ++i) home.push_back(d.cell(i).loc);
    const auto move = [&](bool away) {
      for (Id i = 0; i < some; ++i) d.move_cell(i, home[static_cast<std::size_t>(away ? (i + some / 2) % some : i)]);
      d.flush();
    };
    const auto held = shape_list(d, r);
    r.begin_trial();
    move(true);
    r.update(d);
    CHECK(good("moves in a trial"));
    r.rollback_trial();
    move(false);
    r.update(d);
    CHECK(good("a trial taken back") && shape_list(d, r) == held);
    move(true);
    r.update(d);
    CHECK(good("moves") && r.routes_current(d) && r.kept_nets(d).open == 0);

    // Deleting leaves them; undo brings the others back.
    const auto full = shape_list(d, r);
    auto gone = r.remove_routes(d, nets, false);
    CHECK(gone.nets() > 0 && gone.nets() <= nets.size() && good("deleting the others", false));
    for (const auto& [n, w] : was) CHECK(real_wires(d, r, n) == w);
    CHECK(r.kept_nets(d).open > 0);
    CHECK(r.restore_routes(std::move(gone)) > 0 && good("undo") && shape_list(d, r) == full);
    gone = r.remove_routes(d, nets, true);
    CHECK(gone.nets() == nets.size() && !r.has_wires(nets[0]) && !r.has_kept(nets[0]) && bits_right(d, r) && usage_consistent(d, r));
    CHECK(r.restore_routes(std::move(gone)) == nets.size() && good("undo of all") && shape_list(d, r) == full);
    gone = r.remove_routes(d, nets, false);
    r.update(d);
    CHECK(good("a new route of the rest"));
    r.clear_routes();
    CHECK(good("clear_routes", false));
    r.route(d);
    CHECK(good("a route from nothing but these"));

    // One of them free, then all.
    auto one = picks[1];
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    r.net_shapes(d, one.net, w, &v);
    r.set_wire_status(d, std::span(&one.net, 1), WireStatus::Global);
    CHECK(!r.has_kept(one.net) && bits_right(d, r));
    was.erase(one.net);
    CHECK(good("freeing one", false));
    r.update(d);
    CHECK(good("routing it"));
    r.set_wire_status(d, nets, WireStatus::Global);
    CHECK(!r.statuses() && bits_right(d, r));
    r.update(d);
    CHECK(usage_consistent(d, r) && all_connected(d, r) && open_nets(d, r, "freeing all") == 0);
  }
}

// How a pin and wires count as connected: from where they are.
void test_connected_by_place() {
  Design d = lef_like_design();
  GlobalRouter r(opts());
  d.set_tracking(true);
  r.attach(d);
  r.route(d);
  // A net with two pins on different cells and a wire that leaves room on a pin.
  Id net = kInvalidId, cell = kInvalidId;
  Dbu step = 0;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()) && net == kInvalidId; ++n) {
    if (d.net_pins(n).size() != 2 || r.net_edges(n).empty()) continue;
    r.set_wire_status(d, std::span(&n, 1), WireStatus::Fixed);
    for (Id p : d.net_pins(n)) {
      const Id c = d.pin(p).cell;
      if (c == kInvalidId || d.pin(p).shape < 0) continue;
      const Point at = d.cell(c).loc;
      for (Dbu dx : {10, -10, 20, -20}) {
        d.move_cell(c, {at.x + dx, at.y});
        if (pieces(d, r, n) == 1) net = n, cell = c, step = dx;
        d.move_cell(c, at);
        if (net != kInvalidId) break;
      }
      if (net != kInvalidId) break;
    }
    d.flush();
    if (net == kInvalidId) r.set_wire_status(d, std::span(&n, 1), WireStatus::Global);
  }
  CHECK(net != kInvalidId);
  if (net == kInvalidId) return;
  r.update(d);
  const auto was = real_wires(d, r, net);
  const Point at = d.cell(cell).loc;
  // A pin that moved but is still on its wire: nothing to do.
  d.move_cell(cell, {at.x + step, at.y});
  d.flush();
  CHECK(r.kept_nets(d).open == 0 && r.open_pins(d, net) == 0);
  r.update(d);
  CHECK(real_wires(d, r, net) == was && r.all_kept(net) && r.routes_current(d));
  // One that moved off it: new wires, the old ones stay.
  d.move_cell(cell, {at.x > d.die().width() / 2 ? at.x - 6000 : at.x + 6000, at.y});
  d.flush();
  CHECK(r.kept_nets(d).open == 1 && r.open_pins(d, net) == 1);
  r.update(d);
  CHECK(r.kept_nets(d).open == 0 && pieces(d, r, net) == 1 && wires_with(r, net, WireStatus::Fixed) == was && real_wires(d, r, net).size() > was.size() && !r.all_kept(net));
  CHECK(usage_consistent(d, r) && bits_right(d, r));
  // A fixed net in two pieces: the wire between them is gone.
  std::size_t longest = 0, tried = 0, all_on_wires = 0;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    if (r.has_kept(n) || r.net_edges(n).size() < 2) continue;
    std::vector<WireSegment> w;
    std::vector<ViaShape> v;
    r.net_shapes(d, n, w, &v);
    longest = 0;
    for (std::size_t i = 0; i < w.size(); ++i)
      if (length_of(w[i]) > length_of(w[longest])) longest = i;
    GlobalRouter::WirePick p{n, false, {}, {}};
    for (std::uint32_t i = 0; i < w.size(); ++i)
      if (i != longest) p.wires.push_back(i);
    for (std::uint32_t i = 0; i < v.size(); ++i) p.vias.push_back(i);
    r.set_wire_status(d, std::span(&p, 1), WireStatus::Fixed);
    const auto fixed = wires_with(r, n, WireStatus::Fixed);
    const auto gone = r.remove_routes(d, std::span(&n, 1), false);
    CHECK(gone.nets() == 1 && real_wires(d, r, n) == fixed);
    if (pieces(d, r, n) < 2) continue;
    ++tried;
    // A pin may have been on nothing but the wire that is gone.
    const auto k = r.kept_nets(d);
    CHECK(k.open == 1 && k.open_pins == r.open_pins(d, n) && k.open_pins < static_cast<std::size_t>(pieces(d, r, n)));
    all_on_wires += k.open_pins == 0;
    r.update(d);
    CHECK(pieces(d, r, n) == 1 && r.kept_nets(d).open == 0 && wires_with(r, n, WireStatus::Fixed) == fixed);
  }
  CHECK(tried > 10 && all_on_wires > 0 && usage_consistent(d, r) && bits_right(d, r));
}

// As many routing layers as hermes takes, with pins and nets on high ones; one
// more is an error that says so.
void test_many_layers() {
  const auto with_layers = [](int count) {
    Design d = make(1500);
    std::vector<RoutingLayer> ls;
    for (int i = 0; i < count; ++i) ls.push_back({"M" + std::to_string(i + 1), i % 2 == 0 ? LayerDir::Horizontal : LayerDir::Vertical, 900, 450, 450});
    d.set_routing_layers(ls);
    return d;
  };
  std::string error;
  try {
    with_layers(kMaxRoutingLayers + 1);
  } catch (const std::exception& e) {
    error = e.what();
  }
  CHECK(error.find(std::to_string(kMaxRoutingLayers + 1)) != std::string::npos && error.find("up to " + std::to_string(kMaxRoutingLayers)) != std::string::npos);
  for (int count : {31, 32, 33, 64, 65, kMaxRoutingLayers}) {
    Design d = with_layers(count);
    const int top = count - 1;
    auto shapes = std::make_shared<PinShapes>();
    for (int l : {0, 0, 0, 1, top / 2, top}) {
      const PinShapes::Box b{-400, -400, 400, 400, l};
      shapes->add({&b, 1});
    }
    d.set_pin_shapes(shapes);
    for (Id p = 0; p < static_cast<Id>(d.num_pins()); ++p) d.set_pin_shape(p, p % 6);
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 5) d.set_net_layers(n, top - 1, top);
    d.set_tracking(true);
    d.flush();
    GlobalRouterOptions o = opts();
    o.grid_x = o.grid_y = 24;
    GlobalRouter r(o);
    r.attach(d);
    r.route(d);
    CHECK(usage_consistent(d, r) && open_nets(d, r, "a route on many layers") == 0);
    std::size_t high = 0, on = 0;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 5)
      for (std::uint8_t l : r.net_layers(n)) ++high, on += l >= top - 1;
    // Not all: over more than a hundred layers the vias of a short wire cost more than leaving the range.
    CHECK(high > 100 && on * 10 > high * 8 && int{d.net(0).max_layer} == top);
    // Fixed wires on the top layers.
    std::vector<Id> some;
    std::map<Id, std::vector<std::array<Dbu, 5>>> was;
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); n += 5)
      if (r.has_wires(n)) some.push_back(n), was[n] = real_wires(d, r, n);
    r.set_wire_status(d, some, WireStatus::Fixed);
    for (Id i = 0; i < 100; ++i) d.move_cell(i, d.cell(i + 700).loc);
    d.flush();
    r.update(d);
    std::size_t bad = 0;
    for (const auto& [n, w] : was) bad += wires_with(r, n, WireStatus::Fixed) != w;
    CHECK(bad == 0 && usage_consistent(d, r) && bits_right(d, r) && open_nets(d, r, "moves on many layers") == 0);
    const auto s = r.shapes(d);
    std::size_t up = 0;
    for (Id n : some)
      for (const auto w : s->wires(n)) up += w.layer == top && w.vertical == (s->stack().layers[w.layer].dir == LayerDir::Vertical);
    CHECK(up > 0);
  }
}

// A stored via keeps its type next to the highest layers; one without has none.
void test_typed_vias() {
  const int top = kMaxRoutingLayers - 1;
  const std::int32_t last = ViaStack::kMaxTypes - 1;
  const std::vector<ViaStack> in{{1, -2, 0, top}, {3, 4, top - 1, top, last}, {3, 4, 0, 1, 0}, {5, 6, 2, 3, 77}};
  const LayerDirections vertical;
  StoredWires t({0, 0}, vertical);
  t.begin_net(3, 0);
  for (const ViaStack& v : in) t.add(v, WireStatus::Fixed);
  std::vector<ViaStack> out;
  t.each(0, [](const WireShape&, WireStatus) {}, [&](const ViaStack& v, WireStatus) { out.push_back(v); });
  CHECK(out == in && sizeof(ViaStack) == 12);
  CHECK(out[0].type() == -1 && out[0].hi == static_cast<unsigned>(top) && out[1].type() == last && out[1].lo == static_cast<unsigned>(top - 1) && out[2].type() == 0 && out[3].type() == 77);
  bool threw = false;
  try { ViaStack(0, 0, 0, 1, ViaStack::kMaxTypes); } catch (const std::out_of_range&) { threw = true; }
  CHECK(threw);
}

// Wires longer than one record holds are one wire everywhere.
void test_long_wires() {
  const std::int32_t m = PackedWire::kMaxLength;
  LayerDirections vertical;
  vertical[1] = true;
  const std::vector<WireShape> in{{5, 7, 100, 0, false}, {-3, 0, m, 1, true}, {0, 0, m - 1, 0, false}, {1, 2, 5 * m + 17, 1, true}, {0, 9, 3 * m, 0, true}, {4, 4, 0, kMaxRoutingLayers - 1, false}};
  StoredWires t({0, 0}, vertical);
  t.begin_net(3, 0);
  for (std::size_t i = 0; i < in.size(); ++i) t.add(in[i], i % 2 ? WireStatus::Fixed : WireStatus::Detailed);
  t.begin_net(8, 0);
  t.add(in[0], WireStatus::Fixed);
  std::size_t k = 0;
  bool good = true;
  t.each(
      0,
      [&](const WireShape& w, WireStatus s) {
        const WireShape& q = in[k];
        good = good && w.x == q.x && w.y == q.y && w.length == q.length && w.layer == q.layer && w.vertical == q.vertical && s == t.of_wire(3, k) && (s == WireStatus::Fixed) == (k % 2 == 1);
        ++k;
      },
      [](const ViaStack&, WireStatus) {});
  CHECK(good && k == in.size() && t.of_wire(3, k) == WireStatus::Global && t.count(3)[2] == 3 && t.count(8)[2] == 1);
  // The same in the copy for the GUI.
  Design d("long");
  const Dbu far = 4 * static_cast<Dbu>(m);
  d.set_die({0, 0, far + 40000, 40000});
  d.set_row_height(1000);
  const Id a = d.add_cell("a", 400, 1000), b = d.add_cell("b", 400, 1000), n = d.add_net("n");
  d.move_cell(a, {1000, 20000});
  d.move_cell(b, {far + 20000, 20000});
  d.connect(a, n, "z", {}, PinDir::Output);
  d.connect(b, n, "a");
  d.flush();
  GlobalRouterOptions o = opts();
  o.grid_x = 200;
  o.grid_y = 4;
  GlobalRouter r(o);
  r.route(d);
  std::vector<WireSegment> w;
  std::vector<ViaShape> v;
  r.net_shapes(d, n, w, &v);
  Dbu longest = 0;
  for (const auto& q : w) longest = std::max(longest, length_of(q));
  const auto s = r.shapes(d);
  CHECK(longest > m && s->num_wires() == w.size() && s->wires(n).size() == w.size());
  r.set_wire_status(d, std::span(&n, 1), WireStatus::Fixed);
  const auto c = r.count_statuses(d, std::span(&n, 1));
  std::size_t cuts = 0;  // a stack is one via per cut layer
  for (const ViaShape& q : v) cuts += q.count();
  CHECK(c.wires[2] == w.size() && c.vias[2] == cuts && pieces(d, r, n) == 1);
}

// Every wire has a width: the layer's default, or that of the net's rule.
void test_wire_widths() {
  Design d = make(3000);
  const LayerStack base = layer_stack_for(d);
  RouteRule wide{"WIDE", {}, {}, false};
  for (const LayerInfo& l : base.layers) {
    CHECK(l.width > 0);
    wide.width.push_back(2 * l.width);
  }
  wide.width.back() = 0;  // default on the top layer
  d.set_route_rules({wide});
  for (std::size_t n = 0; n < d.num_nets(); n += 10) d.set_net_rule(static_cast<Id>(n), 0);
  GlobalRouter r(opts());
  r.route(d);
  const LayerStack st = layer_stack_for(d);
  const int top = st.num_layers() - 1;
  std::vector<WireSegment> w;
  std::size_t wrong = 0, ndr = 0, total = 0;
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    w.clear();
    r.net_shapes(d, static_cast<Id>(n), w);
    for (const WireSegment& s : w) {
      const Dbu def = st.layers[static_cast<std::size_t>(s.layer)].width;
      wrong += s.width != (n % 10 == 0 && s.layer != top ? 2 * def : def);
      ndr += s.width != def;
      ++total;
    }
  }
  CHECK(total > 0 && ndr > 0 && wrong == 0);
}

void test_placer_map_in_tracks() {
  Design d = make(8000);
  GlobalRouter r(opts());
  CongestionMap m = r.make_map(d);
  r.estimate_congestion(d, m);
  const RouteUsage3D u = r.route_usage(d);  // estimate before routing, same grid and capacities
  double cap_map = 0.0, cap_u = 0.0;
  for (int y = 0; y < m.ny(); ++y)
    for (int x = 0; x < m.nx(); ++x) cap_map += m.capacity(x, y);
  for (const auto& l : u.capacity)
    for (float c : l) cap_u += c;
  CHECK(std::abs(cap_map - cap_u) < 1e-3 * cap_u);
  // Routed demand on the same map is on the same scale as the estimate.
  CongestionMap rm = r.make_map(d);
  r.route(d, rm);
  double de = 0.0, dr = 0.0;
  for (int y = 0; y < m.ny(); ++y)
    for (int x = 0; x < m.nx(); ++x) {
      de += m.demand(x, y);
      dr += rm.demand(x, y);
    }
  std::fprintf(stderr, "  demand: RUDY %.1f tracks, routed %.1f tracks\n", de, dr);
  CHECK(dr > 0.3 * de && dr < 3.0 * de);
}

void test_routability_feedback_on_track_map() {
  // The placer's routability feedback with the default (track) map: a
  // congested design gets cells inflated where utilization exceeds 1.
  Design d = make(4000, 1800);
  GlobalRouter r(opts());
  CongestionMap m = r.make_map(d);
  r.estimate_congestion(d, m);
  CHECK(m.max_utilization() > 1.0);
  PlacerOptions po;
  po.max_iterations = 40;
  po.timing_interval = 0;
  po.routability_interval = 5;
  po.routability_start_overflow = 1.0;
  po.stop_overflow = 0.0;
  po.legalize = false;
  po.detailed_placement = false;
  po.keep_placed = true;
  MixedSizePlacer placer(po);
  placer.run(d, nullptr, &r);
  const auto& infl = placer.inflation();
  CHECK(std::count_if(infl.begin(), infl.end(), [](double f) { return f > 1.0; }) > 0);
}

// --- Trees and L shapes -----------------------------------------------------

std::vector<TreePoint> random_pins(std::mt19937& rng, int n, int side) {
  std::vector<TreePoint> p;
  while (static_cast<int>(p.size()) < n) {
    const TreePoint q{static_cast<int>(rng() % static_cast<unsigned>(side)), static_cast<int>(rng() % static_cast<unsigned>(side))};
    if (std::find(p.begin(), p.end(), q) == p.end()) p.push_back(q);
  }
  return p;
}

bool is_tree(const NetTree& t) {
  if (t.edges.size() + 1 != t.pts.size()) return false;
  std::vector<int> uf(t.pts.size());
  std::iota(uf.begin(), uf.end(), 0);
  auto find = [&](int a) {
    while (uf[static_cast<std::size_t>(a)] != a) a = uf[static_cast<std::size_t>(a)];
    return a;
  };
  for (const auto& [a, b] : t.edges) {
    if (find(a) == find(b)) return false;
    uf[static_cast<std::size_t>(find(a))] = find(b);
  }
  return true;
}

/// Length of the shortest Steiner tree: Dreyfus-Wagner on the Hanan grid.
int optimal_length(const std::vector<TreePoint>& p) {
  std::vector<int> xs, ys;
  for (TreePoint q : p) xs.push_back(q.x), ys.push_back(q.y);
  std::vector<TreePoint> g;
  for (int x : xs)
    for (int y : ys)
      if (std::find(g.begin(), g.end(), TreePoint{x, y}) == g.end()) g.push_back({x, y});
  const std::size_t k = p.size(), n = g.size();
  std::vector<std::vector<int>> dp(std::size_t{1} << k, std::vector<int>(n, 1 << 28));
  for (std::size_t s = 1; s < dp.size(); ++s) {
    std::vector<int> join(n, 1 << 28);
    for (std::size_t v = 0; v < n; ++v) {
      for (std::size_t i = 0; i < k; ++i)
        if (s == std::size_t{1} << i) join[v] = tree_dist(p[i], g[v]);
      for (std::size_t a = (s - 1) & s; a > 0; a = (a - 1) & s) join[v] = std::min(join[v], dp[a][v] + dp[s ^ a][v]);
    }
    for (std::size_t v = 0; v < n; ++v)
      for (std::size_t u = 0; u < n; ++u) dp[s][v] = std::min(dp[s][v], join[u] + tree_dist(g[u], g[v]));
  }
  return *std::min_element(dp.back().begin(), dp.back().end());
}

void test_steiner_trees() {
  std::mt19937 rng(3);
  double sum = 0, best = 0;
  for (int i = 0; i < 400; ++i) {
    const int n = 3 + i % 5;  // 3..7
    const auto p = random_pins(rng, n, 30);
    const NetTree t = steiner_tree(p);
    CHECK(is_tree(t) && t.pins == n);
    const int o = optimal_length(p);
    CHECK(t.length() >= o && t.length() <= spanning_tree(p).length());
    if (n <= 4) CHECK(t.length() == o);
    sum += static_cast<double>(t.length());
    best += o;
  }
  std::fprintf(stderr, "  3-7 pins: %.3f%% above optimal\n", 100.0 * (sum / best - 1.0));
  CHECK(sum < 1.01 * best);
  double st = 0, mst = 0;
  for (int n : {10, 12, 20, 40, 100, 300}) {
    const auto p = random_pins(rng, n, 200);
    const NetTree t = steiner_tree(p);
    CHECK(is_tree(t));
    std::vector<int> deg(t.pts.size(), 0);
    for (const auto& [a, b] : t.edges) ++deg[static_cast<std::size_t>(a)], ++deg[static_cast<std::size_t>(b)];
    for (std::size_t s = static_cast<std::size_t>(t.pins); s < deg.size(); ++s) CHECK(deg[s] >= 3);
    CHECK(t.length() <= spanning_tree(p).length());
    st += static_cast<double>(t.length());
    mst += static_cast<double>(spanning_tree(p).length());
  }
  std::fprintf(stderr, "  10-300 pins: %.1f%% shorter than spanning trees\n", 100.0 * (1.0 - st / mst));
  CHECK(st < 0.92 * mst);
}

void test_steiner_points_avoid_bad_gcells() {
  const std::vector<TreePoint> p{{0, 0}, {10, 0}, {5, 8}};
  const NetTree good = steiner_tree(p);
  CHECK(good.steiner_points() == 1 && good.pts[3] == (TreePoint{5, 0}) && good.length() == 18);
  // Blocked: next to it, at the lowest cost.
  NetTree t = good;
  SteinerFix f = fix_steiner_points(t, 6, [](TreePoint q, int) { return q != TreePoint{5, 0}; });
  CHECK(f.moved == 1 && f.dropped == 0 && is_tree(t) && t.length() == 19);
  // Nothing free nearby: direct connections, a spanning tree again.
  t = good;
  f = fix_steiner_points(t, 6, [](TreePoint, int) { return false; });
  CHECK(f.moved == 0 && f.dropped == 1 && t.steiner_points() == 0 && is_tree(t));
  CHECK(t.length() == spanning_tree(p).length());
}

void test_l_shapes_share_wire() {
  // From (5, 0) up to (0, 6) and up to (10, 6): both go up first and share
  // the vertical wire. Chosen one by one, ties go to the horizontal leg.
  NetTree t;
  t.pts = {{5, 0}, {0, 6}, {10, 6}};
  t.pins = 3;
  t.edges = {{0, 1}, {2, 0}};
  std::vector<char> v;
  choose_l_shapes(t, [](std::size_t, bool) { return 0.0; }, v);
  CHECK(v[0] == 1 && v[1] == 0);  // the second edge starts at its far end
  // Against all choices on random trees: the most shared wire at the points.
  std::mt19937 rng(7);
  for (int i = 0; i < 300; ++i) {
    const NetTree m = spanning_tree(random_pins(rng, 2 + i % 7, 12));
    std::vector<double> c(2 * m.edges.size());
    for (double& x : c) x = static_cast<double>(rng() % 4);
    auto value = [&](const std::vector<char>& s) {
      double sum = 0;
      for (std::size_t e = 0; e < s.size(); ++e) sum += c[2 * e + static_cast<std::size_t>(s[e])];
      for (int p = 0; p < static_cast<int>(m.pts.size()); ++p) {
        int far[4] = {0, 0, 0, 0};
        for (std::size_t e = 0; e < s.size(); ++e) {
          const auto [a, b] = m.edges[e];
          if (a != p && b != p) continue;
          const TreePoint from = m.pts[static_cast<std::size_t>(p)], to = m.pts[static_cast<std::size_t>(a == p ? b : a)];
          const auto [d, l] = detail::first_leg(from, to, (a == p) == (s[e] != 0));
          sum -= std::min(far[d], l);
          far[d] = std::max(far[d], l);
        }
      }
      return sum;
    };
    choose_l_shapes(m, [&](std::size_t e, bool vert) { return c[2 * e + vert]; }, v);
    double best = 1e9;
    for (unsigned k = 0; k < 1u << m.edges.size(); ++k) {
      std::vector<char> s(m.edges.size());
      for (std::size_t e = 0; e < s.size(); ++e) s[e] = static_cast<char>(k >> e & 1u);
      best = std::min(best, value(s));
    }
    CHECK(std::abs(value(v) - best) < 1e-9);
  }
}

bool same_routes(const Design& d, const GlobalRouter& a, const GlobalRouter& b) {
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n)
    if (!std::ranges::equal(a.net_edges(n), b.net_edges(n)) || !std::ranges::equal(a.net_layers(n), b.net_layers(n))) return false;
  return true;
}

void test_pattern_overlap_shortens_wires() {
  const Design d = make(3000);
  GlobalRouterOptions o = opts();
  GlobalRouter joint(o);
  o.pattern_overlap = false;
  GlobalRouter single(o);
  const auto a = joint.run_stage(d, RouteStage::Pattern), b = single.run_stage(d, RouteStage::Pattern);
  CHECK(a.wirelength < b.wirelength);
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) CHECK(connected(d, joint, n));
}

// The layers of a net are chosen together: nets get the vias they need and no
// more where tracks are free, and layers never overflow where the graph does not.
void test_layers_of_whole_nets() {
  Design d = make(3000);
  GlobalRouterOptions o = opts_wires_only();
  o.layer_fill = o.layer_length = 0;  // vias only
  GlobalRouter r(o);
  const GlobalRouteResult res = r.route(d);
  const RouteGraph& g = *r.graph();
  CHECK(res.total_overflow == 0 && res.layer_overflow == 0);
  // Exhaustive for nets of up to 6 edges: no other choice of layers has fewer
  // vias, except where a cheaper layer is full.
  auto vias = [&](std::span<const std::uint32_t> E, const std::vector<int>& L, const std::vector<int>& pins) {
    std::vector<std::array<int, 3>> at;  // node, lowest, highest
    auto touch = [&](int n, int l) {
      for (auto& a : at)
        if (a[0] == n) {
          a[1] = std::min(a[1], l);
          a[2] = std::max(a[2], l);
          return;
        }
      at.push_back({n, l, l});
    };
    for (int p : pins) touch(p, 0);
    for (std::size_t k = 0; k < E.size(); ++k) {
      touch(g.ends(E[k]).first, L[k]);
      touch(g.ends(E[k]).second, L[k]);
    }
    int v = 0;
    for (const auto& a : at) v += a[2] - a[1];
    return v;
  };
  int checked = 0, worse = 0;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    const auto E = r.net_edges(n);
    if (E.empty() || E.size() > 6) continue;
    const auto pins = pin_nodes(d, g, n);
    const auto now = r.net_layers(n);
    const std::vector<int> mine(now.begin(), now.end());
    const int have = vias(E, mine, pins);
    std::vector<std::size_t> pick(E.size(), 0);
    for (bool more = true; more;) {
      std::vector<int> L(E.size());
      bool fits = true;
      for (std::size_t k = 0; k < E.size(); ++k) {
        L[k] = g.layers_of(E[k])[pick[k]];
        fits = fits && (L[k] == mine[k] || static_cast<float>(g.layer_use(L[k], E[k]) + 1) <= g.layer_cap(L[k], E[k]));
      }
      worse += fits && vias(E, L, pins) < have;
      more = false;
      for (std::size_t k = 0; k < E.size() && !more; ++k) {
        more = ++pick[k] < g.layers_of(E[k]).size();
        if (!more) pick[k] = 0;
      }
    }
    ++checked;
  }
  CHECK(checked > 500);
  CHECK(worse == 0);

  // Another round keeps the wires, and about the same vias or fewer.
  Design c = make(20000, 1100);
  GlobalRouter one(opts_wires_only());
  o = opts_wires_only();
  o.layer_passes = 1;
  GlobalRouter two(o);
  const GlobalRouteResult a = one.route(c), b = two.route(c);
  CHECK(a.gcell_wirelength == b.gcell_wirelength && static_cast<double>(b.vias) <= 1.01 * static_cast<double>(a.vias));
  CHECK(a.layer_overflow <= a.total_overflow + 1e-3);
  CHECK(usage_consistent(c, two));
}

// Shortening keeps every net connected, saves wire and never adds overflow.
void test_shorten_wires() {
  Design d = make(20000, 1500);
  // Without the vias' tracks: those follow the layers, which are chosen later.
  GlobalRouterOptions o = opts_wires_only();
  o.shorten_passes = 0;
  GlobalRouter off(o);
  o.shorten_passes = 2;
  GlobalRouter on(o);
  const GlobalRouteResult a = off.route(d), b = on.route(d);
  std::fprintf(stderr, "  GCell wire %.6g -> %.6g, overflow %.1f -> %.1f\n", a.gcell_wirelength, b.gcell_wirelength, a.total_overflow,
               b.total_overflow);
  CHECK(b.gcell_wirelength < a.gcell_wirelength);
  CHECK(b.total_overflow <= a.total_overflow);
  CHECK(all_connected(d, on));
  CHECK(usage_consistent(d, on));
  // With layers already there, they stay complete.
  on.run_stage(d, RouteStage::RipupReroute);
  CHECK(on.complete() && usage_consistent(d, on) && all_connected(d, on));
}

void test_route_stages() {
  Design d = make(3000, 1300);
  GlobalRouter full(opts()), r(opts());
  full.route(d);
  bool threw = false;
  try {
    r.run_stage(d, RouteStage::RipupReroute);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  CHECK(threw && !r.complete());
  // The steps one by one give the full route.
  const auto p = r.run_stage(d, RouteStage::Pattern);
  CHECK(p.steiner_points == 0 && r.routes_current(d) && !r.complete());
  const auto q = r.run_stage(d, RouteStage::RipupReroute);
  CHECK(q.total_overflow <= p.total_overflow);
  r.run_stage(d, RouteStage::LayerAssign);
  CHECK(r.complete() && same_routes(d, r, full));
  // More rip-up and reroute on routes with layers keeps the layers.
  r.run_stage(d, RouteStage::RipupReroute);
  CHECK(r.complete() && r.shapes(d) != nullptr);
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) CHECK(connected(d, r, n));

  // Steiner trees: routes stay until the next pattern step; the same result
  // for any thread count; a plain route goes back to spanning trees.
  const int threads = par::num_threads();
  std::vector<GlobalRouter> rs;
  for (int t : {1, 3, 8}) {
    par::set_num_threads(t);
    GlobalRouter s = full;
    const auto tr = s.run_stage(d, RouteStage::Steiner);
    CHECK(tr.steiner_points > 0 && tr.wirelength < tr.spanning_length);
    CHECK(s.has_steiner_trees() && same_routes(d, s, full));
    CHECK(s.run_stage(d, RouteStage::Pattern).steiner_points > 0);
    s.run_stage(d, RouteStage::RipupReroute);
    s.run_stage(d, RouteStage::LayerAssign);
    for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) CHECK(connected(d, s, n));
    rs.push_back(std::move(s));
  }
  par::set_num_threads(threads);
  CHECK(same_routes(d, rs[0], rs[1]) && same_routes(d, rs[0], rs[2]) && !same_routes(d, rs[0], full));
  rs[0].route(d);
  CHECK(!rs[0].has_steiner_trees() && same_routes(d, rs[0], full));

  // Moved cells: the routes no longer fit.
  const Rect die = d.die();
  for (Id c = 0; c < 50; ++c) d.move_cell(c, {die.xhi - d.cell(c).loc.x - 2000, d.cell(c).loc.y});
  d.flush();
  CHECK(!r.routes_current(d));
}

}  // namespace

int main(int argc, char** argv) {
  log::set_level("", log::Level::Warn);
  struct T {
    const char* name;
    void (*fn)();
  } tests[] = {
      {"capacity_snaps_blocked_gcells", test_capacity_snaps_blocked_gcells},
      {"full_route_connects_and_is_consistent", test_full_route_connects_and_is_consistent},
      {"pg_blocks_tracks", test_pg_blocks_tracks},
      {"pg_gaps_along_tracks", test_pg_gaps_along_tracks},
      {"pg_reserve", test_pg_reserve},
      {"obstructions_block_tracks", test_obstructions_block_tracks},
      {"routing_blockages", test_routing_blockages},
      {"master_shapes_turn", test_master_shapes_turn},
      {"pins_of_blocked_macros", test_pins_of_blocked_macros},
      {"stacked_vias", test_stacked_vias},
      {"stacks_from_pin_layers", test_stacks_from_pin_layers},
      {"moved_obstructions", test_moved_obstructions},
      {"deterministic_across_threads", test_deterministic_across_threads},
      {"congested_reroute_deterministic", test_congested_reroute_deterministic},
      {"region_reroute_never_adds_overflow", test_region_reroute_never_adds_overflow},
      {"rip_up_and_reroute_reduces_overflow", test_rip_up_and_reroute_reduces_overflow},
      {"layers_of_whole_nets", test_layers_of_whole_nets},
      {"shorten_wires", test_shorten_wires},
      {"reroute_connections", test_reroute_connections},
      {"reroute_nets_changes_only_scope", test_reroute_nets_changes_only_scope},
      {"region_reroute_keeps_outside", test_region_reroute_keeps_outside},
      {"update_follows_design_changes", test_update_follows_design_changes},
      {"net_layer_range", test_net_layer_range},
      {"layer_group_priority", test_layer_group_priority},
      {"timing_aware_routing", test_timing_aware_routing},
      {"pin_timing", test_pin_timing},
      {"pin_timing_layer_choice", test_pin_timing_layer_choice},
      {"first_usage", test_first_usage},
      {"trial_rollback_restores_routes", test_trial_rollback_restores_routes},
      {"steiner_trees", test_steiner_trees},
      {"steiner_points_avoid_bad_gcells", test_steiner_points_avoid_bad_gcells},
      {"l_shapes_share_wire", test_l_shapes_share_wire},
      {"pattern_overlap_shortens_wires", test_pattern_overlap_shortens_wires},
      {"route_stages", test_route_stages},
      {"cancel_leaves_consistent_state", test_cancel_leaves_consistent_state},
      {"route_usage_matches_stats", test_route_usage_matches_stats},
      {"fixed_wires", test_fixed_wires},
      {"partly_fixed_nets", test_partly_fixed_nets},
      {"fixed_wires_in_estimates", test_fixed_wires_in_estimates},
      {"undo_wire_status", test_undo_wire_status},
      {"connected_by_place", test_connected_by_place},
      {"many_layers", test_many_layers},
      {"typed_vias", test_typed_vias},
      {"long_wires", test_long_wires},
      {"wire_widths", test_wire_widths},
      {"shapes_match_routes", test_shapes_match_routes},
      {"nets_inside_one_gcell", test_nets_inside_one_gcell},
      {"wires_reach_pins", test_wires_reach_pins},
      {"short_wires_on_m1", test_short_wires_on_m1},
      {"routing_layer_range", test_routing_layer_range},
      {"pin_spot", test_pin_spot},
      {"right_way_pins", test_right_way_pins},
      {"pins_on_their_layers", test_pins_on_their_layers},
      {"dense_spots", test_dense_spots},
      {"dense_spots_vias", test_dense_spots_vias},
      {"dense_spots_near", test_dense_spots_near},
      {"fix_dense_spots", test_fix_dense_spots},
      {"pattern_demand", test_pattern_demand},
      {"pin_density_feedback", test_pin_density_feedback},
      {"density_screen", test_density_screen},
      {"density_screen_open_areas", test_density_screen_open_areas},
      {"track_axis", test_track_axis},
      {"gcell_tracks", test_gcell_tracks},
      {"local_net_tracks", test_local_net_tracks},
      {"placer_map_in_tracks", test_placer_map_in_tracks},
      {"routability_feedback_on_track_map", test_routability_feedback_on_track_map},
  };
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (const auto& t : tests) {
    if (only && std::string_view(t.name).find(only) == std::string_view::npos) continue;
    const int before = g_failures;
    const auto t0 = std::chrono::steady_clock::now();
    t.fn();
    std::fprintf(stderr, "%s %s (%.2f s)\n", g_failures == before ? "ok  " : "FAIL", t.name,
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }
  if (g_failures) {
    std::fprintf(stderr, "FAILED (%d failures)\n", g_failures);
    return 1;
  }
  std::fprintf(stderr, "all route tests passed\n");
  return 0;
}
