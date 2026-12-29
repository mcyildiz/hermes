// Minimal dependency-free test runner. Swap for GoogleTest/Catch2 when the
// suite grows.

#include <limits>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "hermes/log/sinks.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/db/snapshot.hpp"
#include "hermes/flow/flow.hpp"
#include "hermes/place/analytic.hpp"
#include "hermes/place/congestion.hpp"
#include "hermes/place/legalizer.hpp"
#include "hermes/place/region_placer.hpp"
#include "hermes/flow/steps.hpp"
#include "hermes/par/parallel.hpp"

using namespace hermes;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                     \
    }                                                                   \
  } while (0)

Design two_pin_design() {
  Design d;
  d.set_die({0, 0, 1000, 1000});
  const Id a = d.add_cell("a", 10, 10);
  const Id b = d.add_cell("b", 10, 10);
  d.move_cell(a, {0, 0});
  d.move_cell(b, {300, 400});
  const Id n = d.add_net("n");
  d.connect(a, n, "Z");
  d.connect(b, n, "A");
  return d;
}

void test_hpwl() {
  Design d = two_pin_design();
  CHECK(net_hpwl(d, 0) == 700);
  d.set_net_weight(0, 2.0);
  CHECK(std::abs(total_hpwl(d, true) - 1400.0) < 1e-9);
  CHECK(std::abs(total_hpwl(d, false) - 700.0) < 1e-9);
}

void test_rect() {
  const Rect a{0, 0, 10, 10};
  const Rect b{5, 5, 20, 20};
  CHECK(a.overlap_area(b) == 25);
  CHECK(a.overlaps(b));
  CHECK(Rect({0, 0, 1, 1}).overlap_area({2, 2, 3, 3}) == 0);
}

void test_rudy_conserves_wirelength() {
  Design d = two_pin_design();
  CongestionMap map(d.die(), 10, 10, 1e9);
  estimate_rudy(d, map);
  double total = 0;
  for (int y = 0; y < map.ny(); ++y)
    for (int x = 0; x < map.nx(); ++x) total += map.demand(x, y);
  CHECK(std::abs(total - 700.0) < 1e-6);  // RUDY spreads exactly HPWL.
  CHECK(map.total_overflow() == 0.0);
}

void test_macro_blockage() {
  Design d;
  d.set_die({0, 0, 100, 100});
  const Id m = d.add_cell("m", 50, 50, true);
  d.move_cell(m, {0, 0});
  CongestionMap map(d.die(), 2, 2, 10.0);
  apply_macro_blockages(d, map, 1.0);
  CHECK(map.capacity(0, 0) == 0.0);
  CHECK(map.capacity(1, 1) == 10.0);
}

// A movable macro starts at the die center and is pulled into the lower-left
// corner. The congestion map used for routability feedback must derate
// capacity where the macro is now, not where it started. A std cell tied to
// the corner pad (heavier net) sits under the macro, and a long net from it to the far
// corner puts ~20 units of RUDY demand in every bin: under capacity (50)
// where unblocked, over it (10) under the macro's blockage.
void test_macro_blockages_follow_macros() {
  Design d;
  d.set_die({0, 0, 1000, 1000});
  const Id pad = d.add_cell("pad", 10, 10);
  d.move_cell(pad, {0, 0});
  d.set_fixed(pad, true);
  const Id m = d.add_cell("m", 200, 200, /*is_macro=*/true);
  const Id s = d.add_cell("s", 10, 10);
  const Id n1 = d.add_net("n1");
  d.connect(pad, n1, "Z");
  d.connect(m, n1, "A");
  const Id n2 = d.add_net("n2");
  d.connect(pad, n2, "Z2");
  d.connect(s, n2, "A");
  const Id far = d.add_cell("far", 10, 10);
  d.move_cell(far, {990, 990});
  d.set_fixed(far, true);
  d.set_net_weight(n2, 4.0);  // Keeps s at the pad, under the macro.
  const Id n3 = d.add_net("n3");
  d.connect(s, n3, "Z");
  d.connect(far, n3, "A");

  GlobalRouterOptions ropts;
  ropts.grid_x = ropts.grid_y = 10;
  ropts.capacity_per_gcell = 50.0;
  ropts.macro_blockage = 0.8;
  GlobalRouter router(ropts);

  PlacerOptions popts;
  popts.max_iterations = 20;
  popts.timing_interval = 0;
  popts.routability_interval = 5;
  popts.routability_start_overflow = 1.0;  // Update before cells have spread,
  popts.stop_overflow = 0.0;               // and run all 20 iterations.
  popts.detailed_placement = false;
  MixedSizePlacer placer(popts);
  const PlacementResult r = placer.run(d, nullptr, &router);

  // Reached the corner; legalization pushes it just off the fixed 10x10 pad.
  CHECK(d.cell(m).loc.x <= 10 && d.cell(m).loc.y <= 10);
  // The std cell under the macro's new footprint saw the blocked capacity.
  CHECK(placer.inflation()[s] > 1.0);

  // Reported congestion matches a map built from the final placement.
  CongestionMap fresh = router.make_map(d);
  router.estimate_congestion(d, fresh);
  CHECK(fresh.capacity(0, 0) < ropts.capacity_per_gcell);
  CHECK(fresh.capacity(5, 5) == ropts.capacity_per_gcell);
  CHECK(std::abs(r.max_utilization - fresh.max_utilization()) < 1e-9);
  CHECK(std::abs(r.overflow - fresh.total_overflow()) < 1e-9);
}

void test_timing_weights_increase() {
  Design d = two_pin_design();
  WireDelaySta sta(/*period=*/100.0, /*ps_per_dbu=*/1.0);
  sta.update(d);
  CHECK(sta.wns() == -600.0);
  CHECK(sta.net_criticality(0) == 1.0);
}

void test_flow_runs() {
  Design d = two_pin_design();
  d.set_fixed(0, true);
  FlowOptions opts;
  opts.placer.max_iterations = 20;
  opts.router.grid_x = opts.router.grid_y = 8;
  const double before = total_hpwl(d);
  const FlowReport r = run_flow(d, opts);
  CHECK(r.placement.iterations > 0 && r.placement.iterations <= 20);
  CHECK(r.placement.hpwl < before);  // Movable cell pulled toward its anchor.
  CHECK(d.cell(0).loc == (Point{0, 0}));  // Fixed cell untouched.
}


// --- Legalization -----------------------------------------------------------

bool legal(const Design& d, Dbu rh) {
  std::string why;
  const bool ok = check_legal(d, rh, &why);
  if (!ok) std::fprintf(stderr, "  illegal: %s\n", why.c_str());
  return ok;
}

void test_macro_overlap_removal() {
  Design d;
  d.set_die({0, 0, 1000, 1000});
  d.set_row_height(10);
  const Id f = d.add_cell("fixed", 200, 200, true);
  d.move_cell(f, {400, 400});
  d.set_fixed(f, true);
  const Id a = d.add_cell("a", 300, 300, true);
  const Id b = d.add_cell("b", 100, 100, true);
  d.move_cell(a, {350, 353});  // overlaps the fixed macro
  d.move_cell(b, {420, 420});  // overlaps both
  const MacroLegalizeResult r = legalize_macros(d);
  CHECK(r.moved == 2);
  CHECK(r.unresolved == 0);
  CHECK(d.cell(f).loc == (Point{400, 400}));  // fixed never moves
  CHECK(!d.cell(a).bbox().overlaps(d.cell(f).bbox()));
  CHECK(!d.cell(b).bbox().overlaps(d.cell(f).bbox()));
  CHECK(!d.cell(a).bbox().overlaps(d.cell(b).bbox()));
  CHECK(d.cell(a).loc.y % 10 == 0 && d.cell(b).loc.y % 10 == 0);  // row-aligned
  CHECK(legal(d, 10));
}

void test_macro_minimal_displacement() {
  // A lone movable macro overlapping a fixed one should move the short way.
  Design d;
  d.set_die({0, 0, 1000, 1000});
  const Id f = d.add_cell("f", 100, 100, true);
  d.move_cell(f, {0, 0});
  d.set_fixed(f, true);
  const Id m = d.add_cell("m", 100, 100, true);
  d.move_cell(m, {90, 0});
  const MacroLegalizeResult r = legalize_macros(d);
  CHECK(d.cell(m).loc == (Point{100, 0}));
  CHECK(r.max_displacement == 10);
}

void test_macro_halo() {
  Design d;
  d.set_die({0, 0, 1000, 1000});
  const Id f = d.add_cell("f", 100, 100, true);
  d.move_cell(f, {0, 0});
  d.set_fixed(f, true);
  const Id m = d.add_cell("m", 100, 100, true);
  d.move_cell(m, {90, 0});
  MacroLegalizerOptions o;
  o.halo = 20;
  legalize_macros(d, o);
  CHECK(d.cell(m).loc == (Point{120, 0}));
}

void test_macro_nearest_position() {
  // One macro among random fixed ones: no free position is nearer than the one
  // it gets, checked against every position in the die.
  std::mt19937 rng(11);
  auto pick = [&](Dbu a, Dbu b) { return std::uniform_int_distribution<Dbu>(a, b)(rng); };
  for (int trial = 0; trial < 200; ++trial) {
    Design d;
    d.set_die({0, 0, 100, 100});
    const Dbu rh = trial % 2 ? 5 : 0;
    if (rh > 0) d.set_row_height(rh);
    const int n = static_cast<int>(pick(1, 14));
    for (int i = 0; i < n; ++i) {
      const Id f = d.add_cell("f" + std::to_string(i), pick(1, 30), pick(1, 30), true);
      d.move_cell(f, {pick(-10, 95), pick(-10, 95)});
      d.set_fixed(f, true);
    }
    const Dbu w = pick(5, 30), h = pick(5, 30);
    const Id m = d.add_cell("m", w, h, true);
    const Point t{pick(0, 100 - w), pick(0, 100 - h)};
    d.move_cell(m, t);
    MacroLegalizerOptions o;
    o.halo = trial % 3;
    Dbu nearest = -1;
    for (Dbu y = 0; y <= 100 - h; y += rh > 0 ? rh : 1) {
      for (Dbu x = 0; x <= 100 - w; ++x) {
        const Rect r{x - o.halo, y - o.halo, x + w + o.halo, y + h + o.halo};
        bool free = true;
        for (Id f = 0; f < n && free; ++f) free = !r.overlaps(d.cell(f).bbox());
        const Dbu cost = std::abs(x - t.x) + std::abs(y - t.y);
        if (free && (nearest < 0 || cost < nearest)) nearest = cost;
      }
    }
    const MacroLegalizeResult r = legalize_macros(d, o);
    CHECK((r.unresolved == 0) == (nearest >= 0));
    if (nearest >= 0) CHECK(r.max_displacement == nearest);
  }
}

void test_macro_unresolvable() {
  Design d;
  d.set_die({0, 0, 100, 100});
  const Id a = d.add_cell("a", 80, 80, true);
  const Id b = d.add_cell("b", 80, 80, true);
  d.move_cell(a, {0, 0});
  d.move_cell(b, {10, 10});
  const MacroLegalizeResult r = legalize_macros(d);
  CHECK(r.unresolved == 1);
  CHECK(d.cell(b).bbox().xhi <= 100 && d.cell(b).bbox().yhi <= 100);  // stays in die
}

void test_abacus_cluster_optimum() {
  // Two cells wanting x=100 in one row: Abacus centers the cluster at 95..115.
  Design d;
  d.set_die({0, 0, 1000, 10});
  d.set_row_height(10);
  const Id a = d.add_cell("a", 10, 10);
  const Id b = d.add_cell("b", 10, 10);
  d.move_cell(a, {100, 3});
  d.move_cell(b, {100, 3});
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.legalized == 2 && r.failed == 0);
  const Dbu xa = d.cell(a).loc.x, xb = d.cell(b).loc.x;
  CHECK(std::min(xa, xb) == 95 && std::max(xa, xb) == 105);
  CHECK(d.cell(a).loc.y == 0 && d.cell(b).loc.y == 0);
  CHECK(legal(d, 10));
}

void test_abacus_keeps_legal_placement() {
  Design d;
  d.set_die({0, 0, 1000, 100});
  d.set_row_height(10);
  for (int i = 0; i < 20; ++i) {
    const Id c = d.add_cell("c" + std::to_string(i), 20, 10);
    d.move_cell(c, {static_cast<Dbu>(40 * i), static_cast<Dbu>(10 * (i % 10))});
  }
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.total_displacement == 0.0);
}

void test_abacus_around_macro() {
  Design d;
  d.set_die({0, 0, 1000, 1000});
  d.set_row_height(10);
  const Id m = d.add_cell("ram", 400, 400, true);
  d.move_cell(m, {300, 300});
  d.set_fixed(m, true);
  for (int i = 0; i < 200; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 10, 10);
    d.move_cell(c, {500, 500});  // all piled up inside the macro
  }
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.failed == 0);
  CHECK(d.cell(m).loc == (Point{300, 300}));
  CHECK(legal(d, 10));
  // Cells hug the macro edge. The best possible assignment here averages
  // ~247 DBU of displacement (max 270); allow Abacus's greedy order 1.5x.
  CHECK(r.total_displacement / 200.0 < 370.0);
  CHECK(r.max_displacement < 600);
}

void test_abacus_multi_row() {
  Design d;
  d.set_die({0, 0, 200, 100});
  d.set_row_height(10);
  const Id big = d.add_cell("ff2", 20, 20);  // double-height
  d.move_cell(big, {50, 33});
  for (int i = 0; i < 10; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 10, 10);
    d.move_cell(c, {55, 35});
  }
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.multi_row == 1);
  CHECK(r.failed == 0);
  CHECK(d.cell(big).loc.y % 10 == 0);
  CHECK(legal(d, 10));
}

void test_abacus_full_rows() {
  // Exactly 100% utilization: everything must still fit.
  Design d;
  d.set_die({0, 0, 100, 40});
  d.set_row_height(10);
  for (int i = 0; i < 40; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 10, 10);
    d.move_cell(c, {45, 15});
  }
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.failed == 0);
  CHECK(legal(d, 10));
}

void test_legalize_random_mixed_size() {
  std::mt19937 rng(7);
  Design d;
  d.set_die({0, 0, 20000, 20000});
  d.set_row_height(100);
  std::uniform_int_distribution<Dbu> pos(0, 19000), mw(1000, 4000), cw(1, 8);
  for (int i = 0; i < 12; ++i) {
    const Id m = d.add_cell("m" + std::to_string(i), mw(rng), mw(rng), true);
    d.move_cell(m, {pos(rng), pos(rng)});
    d.set_fixed(m, (i < 3));
  }
  for (int i = 0; i < 3000; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 100 * cw(rng), 100);
    d.move_cell(c, {pos(rng), pos(rng)});
  }
  // Fixed macros may overlap each other from the random draw; drop those.
  for (Id i = 1; i < 3; ++i)
    for (Id j = 0; j < i; ++j)
      if (d.cell(i).bbox().overlaps(d.cell(j).bbox())) d.set_fixed(i, false);

  const MacroLegalizeResult mr = legalize_macros(d);
  CHECK(mr.unresolved == 0);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) if (d.cell(i).is_macro) d.set_fixed(i, true);
  const CellLegalizeResult cr = legalize_cells(d);
  CHECK(cr.failed == 0);
  CHECK(legal(d, 100));
}

// Rows with a site grid that does not start at 0 and a gap between subrows.
void test_abacus_rows_and_sites() {
  Design d;
  d.set_die({0, 0, 1000, 100});
  std::vector<Row> rows;
  for (Dbu y = 0; y < 100; y += 10) {
    rows.push_back({{5, y}, 20, 10, 20, 24, Orient::N, kInvalidId});    // [5, 485)
    rows.push_back({{605, y}, 20, 10, 20, 19, Orient::N, kInvalidId});  // [605, 985)
  }
  d.set_rows(std::move(rows));
  std::mt19937 rng(3);
  std::uniform_int_distribution<Dbu> px(0, 960), py(0, 90);
  std::vector<Id> ids;
  for (int i = 0; i < 30; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 25, 10);  // 1.25 sites: takes 2
    d.move_cell(c, {px(rng), py(rng)});
    ids.push_back(c);
  }
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.failed == 0 && r.legalized == 30);
  CHECK(legal(d, 10));
  for (Id c : ids) {
    const Point p = d.cell(c).loc;
    CHECK((p.x - 5) % 20 == 0);                  // on the site grid of both subrows
    CHECK(p.x + 25 <= 485 || p.x >= 605);        // not in the gap
  }
  // Without site snapping, x may be anywhere in the spans.
  CellLegalizerOptions o;
  o.snap_to_sites = false;
  d.move_cell(ids[0], {300, 33});
  legalize_cells(d, o);
  CHECK(legal(d, 0));
}

// Rows that start above die.ylo (die larger than the core).
void test_abacus_rows_offset_from_die() {
  Design d;
  d.set_die({0, 0, 500, 200});
  std::vector<Row> rows;
  for (Dbu y = 37; y + 12 <= 160; y += 12) rows.push_back({{0, y}, 1, 12, 1, 500, Orient::N, kInvalidId});
  d.set_rows(std::move(rows));
  for (int i = 0; i < 40; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 10, 12);
    d.move_cell(c, {static_cast<Dbu>(12 * i), static_cast<Dbu>(5 * i % 190)});
  }
  const CellLegalizeResult r = legalize_cells(d);
  CHECK(r.failed == 0);
  CHECK(legal(d, 12));
  for (const Cell& c : d.cells()) CHECK(c.loc.y >= 37 && (c.loc.y - 37) % 12 == 0 && c.loc.y + 12 <= 160);
}

// Legal start; a few cells moved onto others are legalized alone.
void test_abacus_cell_list_incremental() {
  Design d;
  d.set_die({0, 0, 2000, 200});
  d.set_row_height(10);
  std::mt19937 rng(9);
  std::uniform_int_distribution<Dbu> px(0, 1980), py(0, 190);
  for (int i = 0; i < 600; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 20, 10);
    d.move_cell(c, {px(rng), py(rng)});
  }
  legalize_cells(d);
  CHECK(legal(d, 10));
  std::vector<Point> before;
  for (const Cell& c : d.cells()) before.push_back(c.loc);
  const Id moved[] = {3, 77, 401};
  d.move_cell(3, d.cell(10).loc);  // right on top of other cells
  d.move_cell(77, d.cell(11).loc);
  d.move_cell(401, {1003, 97});
  CellLegalizerOptions o;
  o.cells = moved;
  const CellLegalizeResult r = legalize_cells(d, o);
  CHECK(r.legalized == 3 && r.failed == 0);
  CHECK(legal(d, 10));
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) {
    if (i != 3 && i != 77 && i != 401) CHECK(d.cell(i).loc == before[i]);
  }
  // Moving a cell back to where it was legal costs nothing.
  d.move_cell(77, before[77]);
  const Id one[] = {77};
  o.cells = one;
  const CellLegalizeResult r2 = legalize_cells(d, o);
  CHECK(r2.total_displacement == 0.0);
}

// No room near the cell: the window widens until the cell fits.
void test_abacus_cell_list_widens_window() {
  Design d;
  d.set_die({0, 0, 4000, 400});
  d.set_row_height(10);
  // Rows 0..39 completely full except a hole far away at x = 3900, row 35.
  for (Dbu y = 0; y < 400; y += 10)
    for (Dbu x = 0; x < 4000; x += 50) {
      if (y == 350 && x == 3900) continue;
      const Id c = d.add_cell("f" + std::to_string(y) + "_" + std::to_string(x), 50, 10);
      d.move_cell(c, {x, y});
    }
  const Id c = d.add_cell("late", 50, 10);
  d.move_cell(c, {100, 20});
  CHECK(!legal(d, 10));
  const Id one[] = {c};
  CellLegalizerOptions o;
  o.cells = one;
  o.window_margin_rows = 2;
  const CellLegalizeResult r = legalize_cells(d, o);
  CHECK(r.failed == 0);
  CHECK(r.attempts > 1);
  CHECK(d.cell(c).loc == (Point{3900, 350}));
  CHECK(legal(d, 10));
}

// A fence: only cells inside it move, and they stay inside.
void test_abacus_fence() {
  Design d;
  d.set_die({0, 0, 1000, 1000});
  d.set_row_height(10);
  std::mt19937 rng(4);
  std::uniform_int_distribution<Dbu> p(0, 980);
  for (int i = 0; i < 1500; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 20, 10);
    d.move_cell(c, {p(rng), p(rng)});  // overlapping everywhere
  }
  const Rect fence{300, 300, 600, 600};
  std::vector<Point> before;
  std::vector<bool> inside;
  for (const Cell& c : d.cells()) {
    before.push_back(c.loc);
    inside.push_back(fence.contains(c.bbox().center()));
  }
  CellLegalizerOptions o;
  o.fence = fence;
  const CellLegalizeResult r = legalize_cells(d, o);
  CHECK(r.failed == 0 && r.legalized > 100);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) {
    const Cell& c = d.cell(i);
    if (!inside[i]) {
      CHECK(c.loc == before[i]);
      continue;
    }
    CHECK(c.loc.x >= 300 && c.loc.x + c.width <= 600 && c.loc.y >= 300 && c.loc.y + c.height <= 600);
    CHECK(c.loc.y % 10 == 0);
    // Cells outside the fence are obstacles: no overlap with anything.
    for (Id j = 0; j < static_cast<Id>(d.num_cells()); ++j) {
      if (j != i) CHECK(!c.bbox().overlaps(d.cell(j).bbox()));
    }
  }
}

// Cells left on a movable macro by global placement are re-spread before
// Abacus (mixed-size refinement), which keeps most of the wirelength.
Design chain_through_macro() {
  Design d("chain");
  d.set_die({0, 0, 100000, 100000});
  d.set_row_height(1000);
  const Id io_in = d.add_cell("io_in", 1000, 1000);
  d.move_cell(io_in, {0, 50000});
  d.set_fixed(io_in, true);
  const Id io_out = d.add_cell("io_out", 1000, 1000);
  d.move_cell(io_out, {99000, 50000});
  d.set_fixed(io_out, true);
  const Id ram = d.add_cell("ram0", 20000, 20000, true);
  Id prev = io_in;
  for (int i = 0; i < 40; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 2000, 1000);
    const Id n = d.add_net("n" + std::to_string(i));
    d.connect(prev, n, "Z", {500, 500}, PinDir::Output);
    d.connect(c, n, "A", {0, 500}, PinDir::Input);
    prev = c;
    if (i == 20) {
      const Id nm = d.add_net("n_ram");
      d.connect(prev, nm, "Z", {2000, 500}, PinDir::Output);
      d.connect(ram, nm, "D", {0, 10000}, PinDir::Input);
      prev = ram;
    }
  }
  const Id nlast = d.add_net("n_out");
  d.connect(prev, nlast, "Z", {2000, 500}, PinDir::Output);
  d.connect(io_out, nlast, "A", {0, 500}, PinDir::Input);
  return d;
}

void test_refine_after_macro_legalization() {
  double loss[2] = {0, 0};
  for (int refine : {0, 1}) {
    Design d = chain_through_macro();
    PlacerOptions o;
    o.detailed_placement = false;
    o.refine_iterations = refine ? 200 : 0;
    MixedSizePlacer p(o);
    const PlacementResult r = p.run(d, nullptr, nullptr);
    CHECK(legal(d, 1000));
    CHECK(r.macro_overlap > 0.01);  // GP left cells on the RAM
    CHECK((r.refine_iterations > 0) == (refine == 1));
    loss[refine] = r.hpwl / r.global_hpwl - 1.0;
  }
  std::printf("  chain: legalization HPWL loss %.1f%% without refinement, %.1f%% with\n",
              100 * loss[0], 100 * loss[1]);
  CHECK(loss[1] < 0.5 * loss[0]);
}

void test_flow_legal_with_macros() {
  Design d;
  d.set_die({0, 0, 10000, 10000});
  d.set_row_height(100);
  const Id io = d.add_cell("io", 100, 100);
  d.move_cell(io, {0, 5000});
  d.set_fixed(io, true);
  const Id m0 = d.add_cell("ram0", 2000, 2000, true);
  const Id m1 = d.add_cell("ram1", 2000, 2000, true);
  Id prev = io;
  for (int i = 0; i < 100; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 200, 100);
    const Id n = d.add_net("n" + std::to_string(i));
    d.connect(prev, n, "Z");
    d.connect(c, n, "A");
    if (i % 25 == 0) d.connect(i % 50 == 0 ? m0 : m1, n, "D");
    prev = c;
  }
  FlowOptions opts;
  opts.placer.max_iterations = 30;
  opts.router.grid_x = opts.router.grid_y = 8;
  run_flow(d, opts);
  CHECK(d.cell(m0).fixed && d.cell(m1).fixed);
  CHECK(legal(d, 100));
}


// --- Analytic global placement ----------------------------------------------

// Random netlist: `n` movable std cells (w x h) on a square die of side
// `side`, 2-4 pin nets, optional fixed I/O pads on the die edge.
Design random_design(int n, Dbu w, Dbu h, Dbu side, int pads, unsigned seed) {
  Design d("rand");
  d.set_die({0, 0, side, side});
  d.set_row_height(h);
  std::mt19937 rng(seed);
  std::vector<Id> ids;
  for (int i = 0; i < pads; ++i) {
    const Id p = d.add_cell("pad" + std::to_string(i), 1, 1);
    const Dbu t = side * i / std::max(1, pads);
    d.move_cell(p, (i % 2) ? Point{0, t} : Point{t, side - 1});
    d.set_fixed(p, true);
    ids.push_back(p);
  }
  for (int i = 0; i < n; ++i) ids.push_back(d.add_cell("u" + std::to_string(i), w, h));
  std::uniform_int_distribution<int> pick(0, static_cast<int>(ids.size()) - 1);
  std::uniform_int_distribution<int> deg(2, 4);
  for (int i = 0; i < n; ++i) {
    const Id net = d.add_net("n" + std::to_string(i));
    d.connect(ids[pads + i], net, "Z", {w / 2, h / 2}, PinDir::Output);
    const int k = deg(rng);
    for (int j = 1; j < k; ++j) d.connect(ids[pick(rng)], net, "A" + std::to_string(j), {w / 2, h / 2});
  }
  return d;
}

PlacerOptions gp_only(int iters = 1000) {
  PlacerOptions o;
  o.max_iterations = iters;
  o.timing_interval = 0;
  o.routability_interval = 0;
  o.legalize = false;
  o.detailed_placement = false;
  return o;
}

// Fraction of movable std-cell area above `target` in a g x g grid.
double grid_overflow(const Design& d, int g, double target) {
  const Rect& die = d.die();
  CongestionMap map(die, g, g, 1.0);
  std::vector<double> use(static_cast<std::size_t>(g) * g, 0.0), cap(use.size(), 0.0);
  double total = 0.0;
  for (int iy = 0; iy < g; ++iy)
    for (int ix = 0; ix < g; ++ix) cap[iy * g + ix] = target * map.bin_rect(ix, iy).area();
  for (const Cell& c : d.cells()) {
    if (c.fixed || c.width * c.height <= 1) continue;
    total += static_cast<double>(c.width * c.height);
    for (int iy = 0; iy < g; ++iy)
      for (int ix = 0; ix < g; ++ix)
        use[iy * g + ix] += static_cast<double>(map.bin_rect(ix, iy).overlap_area(c.bbox()));
  }
  double over = 0.0;
  for (std::size_t b = 0; b < use.size(); ++b) over += std::max(0.0, use[b] - cap[b]);
  return total > 0 ? over / total : 0.0;
}

void test_wa_wirelength() {
  const std::vector<double> x = {3.0, -1.0, 7.5, 2.0, 7.0};
  const double hp = 8.5;
  // Bounded by HPWL, and tends to it as gamma -> 0.
  CHECK(gp::wa_wirelength_1d(x.data(), 5, 2.0, nullptr) < hp);
  CHECK(std::abs(gp::wa_wirelength_1d(x.data(), 5, 0.01, nullptr) - hp) < 1e-3);
  // Analytic gradient matches central differences.
  for (double gamma : {0.5, 2.0, 10.0}) {
    std::vector<double> g(5, 0.0);
    gp::wa_wirelength_1d(x.data(), 5, gamma, g.data());
    double gsum = 0.0;
    for (int i = 0; i < 5; ++i) {
      std::vector<double> xp = x, xm = x;
      const double h = 1e-6;
      xp[i] += h;
      xm[i] -= h;
      const double fd = (gp::wa_wirelength_1d(xp.data(), 5, gamma, nullptr) -
                         gp::wa_wirelength_1d(xm.data(), 5, gamma, nullptr)) / (2 * h);
      CHECK(std::abs(fd - g[i]) < 1e-6);
      gsum += g[i];
    }
    CHECK(std::abs(gsum) < 1e-9);  // Translation invariant.
  }
}

void test_electrostatics() {
  const Rect region{0, 0, 1000, 500};
  gp::ElectrostaticSystem es(region, 32, 16);
  // Uniform density: no field.
  es.add_rect(0, 0, 1000, 500, 0.6);
  es.solve(true);
  double maxf = 0.0;
  for (int iy = 0; iy < 16; ++iy)
    for (int ix = 0; ix < 32; ++ix)
      maxf = std::max({maxf, std::abs(es.field_x(ix, iy)), std::abs(es.field_y(ix, iy))});
  CHECK(maxf < 1e-9);

  // One blob: the field points away from it on every side.
  es.reset();
  es.add_rect(450, 200, 550, 300, 1.0);
  es.solve(true);
  CHECK(es.field_x(28, 8) > 0 && es.field_x(3, 8) < 0);
  CHECK(es.field_y(16, 14) > 0 && es.field_y(16, 1) < 0);
  CHECK(es.potential(16, 8) > es.potential(2, 2));
  // Field is -grad(psi): compare with a finite difference of the potential.
  const double bw = es.bin_w();
  const double fd = -(es.potential(25, 8) - es.potential(23, 8)) / (2 * bw);
  CHECK(std::abs(fd - es.field_x(24, 8)) < 0.1 * std::abs(es.field_x(24, 8)));

  // Energy gradient of a rectangle matches a finite difference of the energy.
  auto energy_at = [&](double cx) {
    es.reset();
    es.add_rect(300, 100, 500, 300, 1.0);          // fixed blob
    es.add_rect(cx - 100, 150, cx + 100, 350, 1.0);  // moving rect
    es.solve(true);
    return es.energy();
  };
  const double cx = 560, h = 1.0;
  energy_at(cx);
  double gx = 0, gy = 0;
  es.rect_gradient(cx - 100, 150, cx + 100, 350, 1.0, gx, gy);
  const double fde = (energy_at(cx + h) - energy_at(cx - h)) / (2 * h);
  CHECK(gx < 0);  // Moving right (away from the blob) lowers the energy.
  CHECK(std::abs(gx - fde) < 0.15 * std::abs(fde));
}

void test_gp_spreads_to_target_density() {
  Design d = random_design(1000, 10, 10, 400, 8, 7);  // 62.5% utilization
  PlacerOptions o = gp_only();
  o.target_density = 0.8;
  MixedSizePlacer placer(o);
  const PlacementResult r = placer.run(d, nullptr, nullptr);
  CHECK(r.density_overflow < o.stop_overflow);
  CHECK(r.iterations < o.max_iterations);
  CHECK(grid_overflow(d, 16, o.target_density) < 0.15);
  for (const Cell& c : d.cells()) {
    CHECK(c.loc.x >= 0 && c.loc.y >= 0 && c.loc.x + c.width <= 400 && c.loc.y + c.height <= 400);
  }
  // Much shorter than a random spread of the same cells.
  Design rnd = random_design(1000, 10, 10, 400, 8, 7);
  std::mt19937 rng(3);
  std::uniform_int_distribution<Dbu> u(0, 390);
  for (Id i = 0; i < static_cast<Id>(rnd.num_cells()); ++i) if (!rnd.cell(i).fixed) rnd.move_cell(i, {u(rng), u(rng)});
  CHECK(r.hpwl < 0.5 * total_hpwl(rnd));
}

// Site rows for the padding tests: `n` rows of `sites` 10-wide sites.
void site_rows(Design& d, int n, int sites) {
  d.set_die({0, 0, 10 * sites, 100 * n});
  std::vector<Row> rows;
  for (int k = 0; k < n; ++k) rows.push_back({{0, 100 * k}, 10, 100, 10, sites, Orient::N, kInvalidId});
  d.set_rows(std::move(rows));
}

/// Smallest free space between two neighbors of a row, macros left out.
Dbu min_gap(const Design& d) {
  Dbu g = std::numeric_limits<Dbu>::max();
  for (const Cell& a : d.cells())
    for (const Cell& b : d.cells())
      if (&a != &b && !a.is_macro && !b.is_macro && a.loc.y < b.loc.y + b.height && b.loc.y < a.loc.y + a.height &&
          b.loc.x >= a.loc.x)
        g = std::min(g, b.loc.x - (a.loc.x + a.width));
  return g;
}

void test_legalize_padding() {
  std::mt19937 rng(21);
  Design d;
  site_rows(d, 20, 200);
  const Id ram = d.add_cell("ram", 500, 500, true);
  d.move_cell(ram, {800, 700});
  d.set_fixed(ram, true);
  const Id tap = d.add_cell("tap", 20, 100);
  d.move_cell(tap, {400, 300});
  d.set_fixed(tap, true);
  std::uniform_int_distribution<Dbu> px(0, 1900), py(0, 1900), w(2, 6);
  for (int i = 0; i < 500; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 10 * w(rng), i % 50 ? 100 : 200);
    d.move_cell(c, {px(rng), std::min<Dbu>(py(rng), 1800)});
  }
  Design e = d;
  CellLegalizeResult r = legalize_cells(d);
  CHECK(r.failed == 0 && r.unpadded == 0);
  CHECK(legal(d, 100));
  CHECK(min_gap(d) >= 10);  // one site by default, also to the fixed tap cell
  CellLegalizerOptions o;
  o.padding_sites = 0;
  r = legalize_cells(e, o);
  CHECK(legal(e, 100));
  CHECK(min_gap(e) == 0);
  // One cell legalized alone keeps its distance from cells that do not move.
  d.move_cell(5, d.cell(9).loc);
  const Id one[] = {5};
  o.padding_sites = 1;
  o.cells = one;
  CHECK(legalize_cells(d, o).failed == 0);
  CHECK(legal(d, 100));
  CHECK(min_gap(d) >= 10);
}

// A cell already on a legal site stays; one on top of a macro takes the
// nearest site beside it.
void test_legalize_nearest() {
  Design d;
  site_rows(d, 10, 100);
  const Id ram = d.add_cell("ram", 300, 300, true);
  d.move_cell(ram, {300, 300});
  d.set_fixed(ram, true);
  const Id a = d.add_cell("a", 30, 100), b = d.add_cell("b", 30, 100);
  d.move_cell(a, {120, 200});
  d.move_cell(b, {560, 410});  // 40 right of it is free; up or down is 110 or more
  legalize_cells(d);
  CHECK(d.cell(a).loc == (Point{120, 200}));
  CHECK(d.cell(b).loc == (Point{600, 400}));
}

// Rows too full for padding: everything still fits, and only as many cells
// as needed lose it.
void test_legalize_padding_no_room() {
  for (int cells : {40, 34}) {
    Design d;
    site_rows(d, 4, 20);  // each row: 10 cells of 2 sites, or 7 with padding
    std::mt19937 rng(2);
    std::uniform_int_distribution<Dbu> px(0, 180), py(0, 300);
    for (int i = 0; i < cells; ++i) d.move_cell(d.add_cell("u" + std::to_string(i), 20, 100), {px(rng), py(rng)});
    const CellLegalizeResult r = legalize_cells(d);
    CHECK(r.failed == 0);
    CHECK(legal(d, 100));
    CHECK(cells == 40 ? r.unpadded == 40 : (r.unpadded > 0 && r.unpadded < cells));
  }
}

// Random edge types and orientations against the rule table.
void test_legalize_cell_edges() {
  std::mt19937 rng(5);
  Design d;
  site_rows(d, 20, 200);
  CellEdgeRules e;
  e.num_classes = 3;
  e.gaps.resize(9);
  auto rule = [&](int a, int b, CellEdgeRules::Gap g) { e.gaps[a * 3 + b] = e.gaps[b * 3 + a] = g; };
  rule(1, 1, {25, false, -1});  // not a whole number of sites
  rule(1, 2, {40, true, -1});
  rule(2, 2, {0, false, 0});    // may not abut
  const Orient os[] = {Orient::N, Orient::S, Orient::FN, Orient::FS};
  std::uniform_int_distribution<Dbu> px(0, 1900), py(0, 1900);
  std::uniform_int_distribution<int> pick(0, 3), cls(0, 2);
  std::vector<std::pair<int, int>> sides;  // per master
  for (int m = 0; m < 6; ++m) sides.push_back({cls(rng), cls(rng)});
  for (int i = 0; i < 400; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 30, 100);
    d.set_cell_master(c, "M" + std::to_string(i % 6));
    d.set_orient(c, os[pick(rng)]);
    d.move_cell(c, {px(rng), py(rng)});
    if (i % 40 == 0) d.move_cell(c, {200 * (i / 40), 300}), d.set_fixed(c, true);
  }
  for (auto [l, r] : sides) {
    e.left.push_back(l);
    e.right.push_back(r);
  }
  d.set_cell_edge_rules(e);
  auto broken = [&] {
    int n = 0;
    for (Id a = 0; a < 400; ++a)
      for (Id b = 0; b < 400; ++b) {
        const Cell &p = d.cell(a), &q = d.cell(b);
        if (a == b || p.loc.y != q.loc.y || q.loc.x < p.loc.x) continue;
        auto flip = [](Orient o) { return o == Orient::S || o == Orient::FN; };
        const int r = flip(p.orient) ? sides[a % 6].first : sides[a % 6].second;
        const int l = flip(q.orient) ? sides[b % 6].second : sides[b % 6].first;
        const Dbu g = q.loc.x - p.loc.x - p.width;
        n += (r == 1 && l == 1 && g < 25) || (r + l == 3 && r != 0 && l != 0 && g < 40 && g != 0) ||
             (r == 2 && l == 2 && g == 0);
      }
    return n;
  };
  for (int pad : {0, 1}) {
    CellLegalizerOptions o;
    o.padding_sites = pad;
    CHECK(legalize_cells(d, o).failed == 0);
    CHECK(broken() == 0);
    CHECK(legal(d, 100));
    DetailedPlacementOptions w;
    w.padding_sites = pad;
    const DetailedPlacementResult r = detailed_placement(d, w);
    CHECK(r.hpwl_after <= r.hpwl_before);
    CHECK(broken() == 0 && legal(d, 100));
  }
  // The checker sees a violation.
  Design v;
  site_rows(v, 1, 20);
  const Id a = v.add_cell("a", 30, 100), b = v.add_cell("b", 30, 100);
  v.set_cell_master(a, "X");
  v.set_cell_master(b, "X");
  e.left = e.right = {1};
  v.set_cell_edge_rules(e);
  v.move_cell(b, {50, 0});
  std::string why;
  CHECK(!check_legal(v, 100, &why) && why.find("edge spacing") != std::string::npos);
  v.move_cell(b, {60, 0});
  CHECK(check_legal(v, 100));
}

std::vector<Point> locations(const Design& d) {
  std::vector<Point> v;
  for (const Cell& c : d.cells()) v.push_back(c.loc);
  return v;
}

void test_detailed_placement() {
  Design d = random_design(600, 20, 100, 6000, 8, 3);
  std::vector<Row> rows;
  for (int k = 0; k < 60; ++k) rows.push_back({{0, 100 * k}, 10, 100, 10, 600, Orient::N, kInvalidId});
  d.set_rows(std::move(rows));
  std::mt19937 rng(8);
  std::uniform_int_distribution<Dbu> px(0, 5900);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i)
    if (!d.cell(i).fixed) d.move_cell(i, {px(rng), px(rng)});
  CHECK(legalize_cells(d).failed == 0);
  std::vector<Point> before;
  for (const Cell& c : d.cells()) before.push_back(c.loc);
  // In a region only what is fully inside it moves, and stays inside.
  DetailedPlacementOptions w;
  w.fence = {1000, 1000, 4000, 4000};
  Design part = d;
  DetailedPlacementResult r = detailed_placement(part, w);
  CHECK(r.hpwl_after < r.hpwl_before && legal(part, 100));
  auto within = [&](const Rect& b) { return b.xlo >= 1000 && b.ylo >= 1000 && b.xhi <= 4000 && b.yhi <= 4000; };
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) {
    const Cell& c = part.cell(i);
    if (c.loc != before[i])
      CHECK(within(c.bbox()) && within(d.cell(i).bbox()));
  }
  const Design legalized = d;
  r = detailed_placement(d);
  CHECK(r.shifts > 0 && r.swaps > 0 && r.moves > 0 && r.reorders > 0);
  CHECK(r.hpwl_after < 0.9 * r.hpwl_before && r.hpwl_after == total_hpwl(d));
  CHECK(legal(d, 100));
  // The same on one thread; and with a cell list, only those cells move.
  Design one = legalized, few = legalized;
  {
    par::ThreadLimit limit(1);
    detailed_placement(one);
  }
  CHECK(locations(one) == locations(d));
  std::vector<Id> list;
  for (Id i = 100; i < 200; ++i) list.push_back(i);
  w = {};
  w.cells = list;
  r = detailed_placement(few, w);
  CHECK(r.hpwl_after < r.hpwl_before && legal(few, 100));
  CHECK(std::fabs((total_hpwl(few) - total_hpwl(legalized)) - (r.hpwl_after - r.hpwl_before)) < 1.0);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) CHECK((i >= 100 && i < 200) || few.cell(i).loc == before[i]);

  // With a look at congestion: the same where there is room everywhere, less
  // wire in a full band but longer wires in all where there is not.
  float tracks = 1000.0f;  // in the band
  int asked = 0;
  w = {};
  w.congestion = [&](const Design& e) {
    ++asked;
    RouteDemand m;
    m.grid = BinGrid(e.die(), 20, 20);
    m.h_use.assign(400, 50.0f);
    m.v_use = m.h_use;
    m.h_cap.assign(400, 1000.0f);
    for (int y = 0; y < 20; ++y)
      for (int x = 8; x < 12; ++x) m.h_cap[static_cast<std::size_t>(y * 20 + x)] = tracks;
    m.v_cap = m.h_cap;
    return m;
  };
  Design roomy = legalized, full = legalized;
  detailed_placement(roomy, w);
  CHECK(asked == 1 && locations(roomy) == locations(d));
  tracks = 40.0f;
  w.congestion_weight = 1.0;
  one = legalized;
  r = detailed_placement(full, w);
  {
    par::ThreadLimit limit(1);
    detailed_placement(one, w);
  }
  CHECK(locations(one) == locations(full) && legal(full, 100));
  const auto in_band = [](const Design& e) {
    double sum = 0.0;
    for (Id n = 0; n < static_cast<Id>(e.num_nets()); ++n) {
      const Rect b = net_bbox(e, n);
      const double x = static_cast<double>(std::max<Dbu>(0, std::min<Dbu>(b.xhi, e.die().xlo + e.die().width() * 12 / 20) - std::max<Dbu>(b.xlo, e.die().xlo + e.die().width() * 8 / 20)));
      sum += x + (b.width() > 0 ? x / static_cast<double>(b.width()) * static_cast<double>(b.height()) : 0.0);
    }
    return sum;
  };
  std::printf("  full band: wire in it %.4g -> %.4g, HPWL %.4g -> %.4g (before %.4g)\n", in_band(d), in_band(full), total_hpwl(d), r.hpwl_after, r.hpwl_before);
  CHECK(in_band(full) < 0.98 * in_band(d));
  CHECK(r.hpwl_after < r.hpwl_before && r.hpwl_after > total_hpwl(d));
}

// With an engine that finds every tenth net critical, detailed placement makes
// those shorter than it does without; asked again before each round.
struct TenthNetSta final : StaEngine {
  double worst = -10.0;
  int updates = 0;
  void update(const Design&) override { ++updates; }
  double wns() const override { return worst; }
  double tns() const override { return worst; }
  double net_criticality(Id net) const override { return net % 10 == 0 ? 1.0 : 0.0; }
};

void test_detailed_placement_timing() {
  Design d = random_design(600, 20, 100, 6000, 8, 3);
  std::vector<Row> rows;
  for (int k = 0; k < 60; ++k) rows.push_back({{0, 100 * k}, 10, 100, 10, 600, Orient::N, kInvalidId});
  d.set_rows(std::move(rows));
  std::mt19937 rng(8);
  std::uniform_int_distribution<Dbu> px(0, 5900);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i)
    if (!d.cell(i).fixed) d.move_cell(i, {px(rng), px(rng)});
  CHECK(legalize_cells(d).failed == 0);
  const auto critical = [](const Design& e) {
    double sum = 0.0;
    for (Id n = 0; n < static_cast<Id>(e.num_nets()); n += 10) sum += static_cast<double>(net_hpwl(e, n));
    return sum;
  };
  TenthNetSta sta;
  DetailedPlacementOptions w;
  w.timing = [&](Design& e) { return net_timing_price(e, sta, {}); };
  Design plain = d, timed = d, one = d, met = d;
  detailed_placement(plain);
  DetailedPlacementResult r;
  {
    // The flush before each round gives the cells to a snapshot.
    SnapshotPublisher pub(timed);
    r = detailed_placement(timed, w);
    timed.flush();
  }
  CHECK(sta.updates == r.passes && r.passes > 1);
  CHECK(legal(timed, 100) && r.hpwl_after == total_hpwl(timed) && r.hpwl_after < r.hpwl_before);
  std::printf("  critical nets: HPWL %.4g -> %.4g, with timing %.4g; all %.4g, with timing %.4g\n", critical(d), critical(plain), critical(timed),
              total_hpwl(plain), total_hpwl(timed));
  CHECK(critical(timed) < 0.9 * critical(plain));
  {
    par::ThreadLimit limit(1);
    detailed_placement(one, w);
  }
  CHECK(locations(one) == locations(timed));
  sta.worst = 0.0;  // Timing is met: length alone.
  detailed_placement(met, w);
  CHECK(locations(met) == locations(plain));
}

// Changed cells get legal places near where they are; what is far away, or
// outside the fence, stays.
void test_incremental_placement() {
  Design d = random_design(600, 20, 100, 6000, 8, 3);
  std::vector<Row> rows;
  for (int k = 0; k < 60; ++k) rows.push_back({{0, 100 * k}, 10, 100, 10, 600, Orient::N, kInvalidId});
  d.set_rows(std::move(rows));
  std::mt19937 rng(8);
  std::uniform_int_distribution<Dbu> at(0, 5900), by(-300, 300);
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i)
    if (!d.cell(i).fixed) {
      d.move_cell(i, {at(rng), at(rng)});
      d.set_placed(i, true);
    }
  CHECK(legalize_cells(d).failed == 0);
  detailed_placement(d);
  d.flush();
  CHECK(illegal_cells(d).empty());
  std::vector<Id> cells;
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i)
    if (d.cell(i).movable() && !d.cell(i).is_macro) cells.push_back(i);
  const auto disturb = [&](Design& e, std::size_t n, bool unplace) {
    std::mt19937 r(5);
    for (std::size_t k = 0; k < n; ++k) {
      const Id i = cells[k * cells.size() / n];
      const Point p = e.cell(i).loc;
      if (unplace) e.set_placed(i, false);
      else e.move_cell(i, {std::clamp<Dbu>(p.x + by(r), 0, 5900), std::clamp<Dbu>(p.y + by(r), 0, 5900)});
    }
  };
  // One cell onto another.
  {
    Design e = d;
    e.set_tracking(true);
    IncrementalPlacer ip;
    ip.attach(e);
    CHECK(ip.update(e, {}).changed == 0);
    const Id a = cells[10], b = cells[400];
    e.move_cell(a, e.cell(b).loc);
    const auto before = locations(e);
    // The one that was moved goes elsewhere, whatever its id.
    const IncrementalPlaceResult r = ip.update(e, {});
    CHECK(r.changed == 1 && r.windows == 1 && r.failed == 0 && r.moved > 0);
    CHECK(legal(e, 100));
    for (Id i = 0; i < static_cast<Id>(e.num_cells()); ++i)
      if (e.cell(i).loc != before[i]) CHECK(std::abs(e.cell(i).loc.x - e.cell(b).loc.x) + std::abs(e.cell(i).loc.y - e.cell(b).loc.y) < 2500);
    CHECK(ip.update(e, {}).changed == 0);
  }
  for (const bool unplace : {false, true})
    for (const std::size_t n : {std::size_t{20}, cells.size() / 10, cells.size() / 2}) {
      Design e = d;
      disturb(e, n, unplace);
      Design one = e;
      CHECK(!illegal_cells(e).empty());
      const IncrementalPlaceResult r = IncrementalPlacer().update(e, {});
      CHECK(r.changed > 0 && r.failed == 0);
      CHECK(legal(e, 100) && illegal_cells(e).empty());
      CHECK(total_hpwl(e) < 1.1 * total_hpwl(d));
      par::ThreadLimit limit(1);
      IncrementalPlacer().update(one, {});
      CHECK(locations(one) == locations(e));
    }
  // Only in the fence.
  {
    Design e = d;
    disturb(e, 100, false);
    const auto before = locations(e);
    IncrementalPlaceOptions o;
    o.fence = {1500, 1500, 4500, 4500};
    const std::size_t bad = illegal_cells(e).size();
    const IncrementalPlaceResult r = IncrementalPlacer().update(e, o);
    CHECK(r.outside > 0 && r.changed > 0 && r.outside + r.changed == bad && r.failed == 0);
    const auto within = [&](const Rect& b) { return b.xlo >= 1500 && b.ylo >= 1500 && b.xhi <= 4500 && b.yhi <= 4500; };
    for (Id i = 0; i < static_cast<Id>(e.num_cells()); ++i)
      if (e.cell(i).loc != before[i]) CHECK(within(e.cell(i).bbox()));
    for (Id i : illegal_cells(e)) CHECK(!within(e.cell(i).bbox()));
  }
  // The cells under something fixed make room.
  {
    Design e = d;
    Id block = kInvalidId;
    for (Id i : cells)
      if (e.cell(i).loc.x > 2000 && e.cell(i).loc.y > 2000 && e.cell(i).loc.x < 4000 && e.cell(i).loc.y < 4000) block = i;
    e.resize_cell(block, 600, 500);
    e.set_fixed(block, true);
    const Id list[] = {block};
    const Point p = e.cell(block).loc;
    const IncrementalPlaceResult r = IncrementalPlacer().place(e, list, {});
    CHECK(r.changed > 0 && r.failed == 0 && e.cell(block).loc == p && legal(e, 100));
  }
}

// A density region keeps its part of the die emptier; without one nothing
// changes.
void test_gp_density_region() {
  auto area_in = [](const std::vector<DensityRegion>& regions) {
    Design d = random_design(1000, 10, 10, 400, 8, 7);  // 62.5% utilization
    PlacerOptions o = gp_only();
    o.target_density = 0.8;
    o.density_regions = regions;
    const PlacementResult r = MixedSizePlacer(o).run(d, nullptr, nullptr);
    CHECK(r.density_overflow < o.stop_overflow);
    double a = 0;
    for (const Cell& c : d.cells())
      if (!c.fixed) a += static_cast<double>(c.bbox().overlap_area({150, 150, 250, 250}));
    return a / 1e4;
  };
  const Rect mid{150, 150, 250, 250};
  const double open = area_in({}), limited = area_in({{mid, 0.3}});
  CHECK(open > 0.6);
  CHECK(limited < 0.42);
  CHECK(area_in({{mid, 0.95}}) == open);  // above the target: no effect
}

// Soft blockages: global placement keeps them free, unless the cells do not
// fit beside them.
void test_gp_soft_blockages() {
  const auto area_in = [](const std::vector<Rect>& soft, const Rect& at) {
    Design d = random_design(1000, 10, 10, 400, 8, 7);  // 62.5% utilization
    d.set_soft_blockages(soft);
    PlacerOptions o = gp_only();
    o.target_density = 0.8;
    const PlacementResult r = MixedSizePlacer(o).run(d, nullptr, nullptr);
    CHECK(r.density_overflow < o.stop_overflow);
    double a = 0;
    for (const Cell& c : d.cells())
      if (!c.fixed) a += static_cast<double>(c.bbox().overlap_area(at));
    return a / at.area();
  };
  const Rect mid{150, 150, 250, 250}, most{0, 0, 400, 200};
  CHECK(area_in({}, mid) > 0.6);
  CHECK(area_in({mid}, mid) < 0.15);
  CHECK(area_in({mid, mid}, mid) < 0.15);
  CHECK(area_in({most}, most) == area_in({}, most));  // no room beside it: ignored
}

// Hard blockages: no step puts a movable cell or macro on one, with and
// without rows, unless they are switched off.
void test_hard_blockages() {
  const std::vector<Rect> blocked{{1005, 1050, 1995, 2010}, {3000, 0, 3300, 4000}, {500, 3000, 503, 3400}};
  const auto on_blockage = [&](const Design& d) {
    int n = 0;
    for (const Cell& c : d.cells())
      n += !c.fixed && std::any_of(blocked.begin(), blocked.end(), [&](const Rect& b) { return b.overlaps(c.bbox()); });
    return n;
  };
  for (bool rows : {true, false})
    for (bool use : {true, false}) {
      Design d = random_design(4000, 20, 100, 4000, 40, 5);
      if (rows) {
        std::vector<Row> r;
        for (int k = 0; k < 40; ++k) r.push_back({{0, 100 * k}, 10, 100, 10, 400, Orient::N, kInvalidId});
        d.set_rows(std::move(r));
      }
      const Id m = d.add_cell("macro", 400, 400, true);
      d.connect(m, 0, "A");
      d.set_hard_blockages(blocked);
      PlacerOptions o;
      o.target_density = 0.8;
      o.legalize = true;
      o.detailed_placement = true;
      o.hard_blockages = use;
      const PlacementResult r = MixedSizePlacer(o).run(d, nullptr, nullptr);
      CHECK(r.density_overflow < o.stop_overflow);
      d.set_fixed(m, false);
      CHECK(check_legal(d, 100, nullptr, use));
      CHECK((on_blockage(d) == 0) == use && check_legal(d, 100) == use);
      if (!use) continue;
      // The same in a region, from cells that start on a blockage.
      const Design whole = d;
      FlowEngines eng;
      const Rect a{900, 900, 2600, 2600};
      const RegionPlaceResult p = place_region_design(d, eng, o, a, nullptr).place;
      CHECK(p.restored.empty() && p.cells > 100 && legal(d, 100) && on_blockage(d) == 0);
    }
  // A macro goes to the nearest place beside a blockage.
  Design d;
  d.set_die({0, 0, 1000, 1000});
  d.set_row_height(10);
  const Id a = d.add_cell("a", 100, 100, true);
  d.move_cell(a, {410, 400});
  d.set_hard_blockages({{400, 300, 800, 700}});
  MacroLegalizerOptions mo;
  mo.hard_blockages = false;
  legalize_macros(d, mo);
  CHECK(d.cell(a).loc == (Point{410, 400}));
  legalize_macros(d);
  CHECK(d.cell(a).loc == (Point{300, 400}));
}

/// A legal placement to work in: rows and sites, pads, a fixed and a movable macro.
Design placed_design() {
  Design d = random_design(4000, 20, 100, 4000, 40, 5);
  std::vector<Row> rows;
  for (int k = 0; k < 40; ++k) rows.push_back({{0, 100 * k}, 10, 100, 10, 400, Orient::N, kInvalidId});
  d.set_rows(std::move(rows));
  for (int m = 0; m < 2; ++m) {
    const Id b = d.add_cell("macro" + std::to_string(m), 400, 400, true);
    d.move_cell(b, m ? Point{2400, 1200} : Point{1400, 2200});
    d.set_placed(b, true);
    d.set_fixed(b, true);
  }
  PlacerOptions o = gp_only();
  o.target_density = 0.7;
  o.legalize = true;
  MixedSizePlacer(o).run(d, nullptr, nullptr);
  d.set_fixed(d.find_cell("macro1"), false);
  return d;
}

bool inside(const Rect& b, const Rect& a) { return b.xlo >= a.xlo && b.ylo >= a.ylo && b.xhi <= a.xhi && b.yhi <= a.yhi; }


void test_region_scope() {
  Design d = placed_design();
  const Id gone = d.find_cell("u1"), nowhere = d.find_cell("u2");
  d.remove_cell(gone);
  d.set_placed(nowhere, false);
  const Rect a{1015, 1050, 3005, 3050};  // cuts through cells and rows
  region::ScopeOptions so;
  so.reach = 10;
  const region::Scope s = region::make_scope(d, a, so);
  CHECK(!s.cells.empty() && s.across > 0 && s.macros == 1);
  std::size_t across = 0;
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) {
    const Cell& c = d.cell(i);
    const bool moves = s.index_of(i) >= 0;
    const bool blocks = std::binary_search(s.obstacles.begin(), s.obstacles.end(), i);
    CHECK(!(moves && blocks));
    if (i == gone || i == nowhere) {
      CHECK(!moves && !blocks);
      continue;
    }
    CHECK(moves == (inside(c.bbox(), a) && c.movable() && !c.is_macro));
    if (c.bbox().overlaps(a)) CHECK(moves || blocks);
    across += c.movable() && !c.is_macro && c.bbox().overlaps(a) && !inside(c.bbox(), a);
  }
  CHECK(across == s.across);
  // Every net on a moving cell, no other.
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    bool on = false;
    for (Id p : d.net_pins(n)) on = on || (d.pin(p).cell != kInvalidId && s.index_of(d.pin(p).cell) >= 0);
    CHECK(on == std::binary_search(s.nets.begin(), s.nets.end(), n));
  }
  // Candidates from an index (any order, too many, repeated) give the same.
  std::vector<Id> cand;
  for (Id i = static_cast<Id>(d.num_cells()) - 1; i >= 0; --i)
    if (d.cell(i).bbox().overlaps({900, 900, 3100, 3100})) cand.push_back(i);
  cand.push_back(cand.front());
  so.candidates = cand;
  const region::Scope t = region::make_scope(d, a, so);
  CHECK(t.cells == s.cells && t.obstacles == s.obstacles && t.nets == s.nets);
  // A cell list: only those move, the others in the area are in the way.
  const std::vector<Id> two{s.cells[7], s.cells[3]};
  so.cells = two;
  const region::Scope u = region::make_scope(d, a, so);
  CHECK((u.cells == std::vector<Id>{s.cells[3], s.cells[7]}));
  CHECK(u.obstacles.size() == s.obstacles.size() + s.cells.size() - 2);
  CHECK(region::make_scope(d, {9000, 9000, 9900, 9900}).cells.empty());  // off the die
}

void test_place_region() {
  const Design start = placed_design();
  CHECK(legal(start, 100));
  const Rect a{1015, 1050, 3005, 3050};
  const auto run = [&](Design& d, int threads, PlacerOptions o, RunControl* ctl = nullptr) {
    par::ThreadLimit limit(threads);
    FlowEngines eng;
    return place_region_design(d, eng, o, a, ctl).place;
  };
  for (bool keep : {true, false}) {
    PlacerOptions o;  // with timing and congestion feedback, legalized
    o.keep_placed = keep;
    Design one = start, four = start;
    const RegionPlaceResult r = run(one, 1, o), r4 = run(four, 4, o);
    CHECK(r.restored.empty() && r.cells > 500 && r.across > 0 && r.macros == 1);
    CHECK(r.density_overflow < o.stop_overflow);
    CHECK(r.hpwl_after < 1.05 * r.hpwl_before);
    CHECK(legal(one, 100));
    CHECK(locations(one) == locations(four) && r.hpwl_after == r4.hpwl_after);
    std::size_t moved = 0;
    for (Id i = 0; i < static_cast<Id>(start.num_cells()); ++i) {
      if (one.cell(i).loc == start.cell(i).loc) continue;
      ++moved;
      CHECK(inside(start.cell(i).bbox(), a) && inside(one.cell(i).bbox(), a) && !start.cell(i).is_macro);
    }
    CHECK(moved > r.cells / 2);
    // The reported change is that of the whole design: other nets did not change.
    CHECK(std::fabs((total_hpwl(one) - total_hpwl(start)) - (r.hpwl_after - r.hpwl_before)) < 1.0);
  }
  // Cancelled, or without room: everything back where it was.
  Design d = start;
  RunControl ctl;
  ctl.request_cancel();
  CHECK(run(d, 2, {}, &ctl).cancelled && locations(d) == locations(start));
  Design full = start;
  const region::Scope s = region::make_scope(full, a);
  for (std::size_t k = 0; k < s.cells.size(); ++k) full.resize_cell(s.cells[k], 40, 100);
  const auto before = locations(full);
  const RegionPlaceResult r = run(full, 2, {});
  CHECK(!r.restored.empty() && r.utilization > 1.0 && locations(full) == before);
  // Fuller than the target density, but it fits: the region gets what it needs.
  PlacerOptions sparse;
  sparse.target_density = 0.4;
  d = start;
  const RegionPlaceResult q = run(d, 2, sparse);
  CHECK(q.density > 0.4 && q.density < 1.0 && q.density_raised && q.restored.empty() && legal(d, 100));
  CHECK(!run(d, 2, {}).density_raised);
  // Only whole rows inside the region count as room: with fewer of them it is
  // fuller, and without any nothing moves.
  const auto keep_rows = [&](Dbu from, Dbu to) {  // drops the rows in [from, to)
    std::vector<Row> rows;
    for (const Row& w : start.rows())
      if (w.origin.y < from || w.origin.y >= to) rows.push_back(w);
    Design g = start;
    g.set_rows(rows);
    return g;
  };
  Design all = start, gap = keep_rows(1500, 1700), none = keep_rows(1000, 3100);
  const double u_all = run(all, 2, {}).utilization, u_gap = run(gap, 2, {}).utilization;
  CHECK(u_gap > 1.05 * u_all);
  const RegionPlaceResult n = run(none, 2, {});
  CHECK(!n.restored.empty() && n.iterations == 0 && locations(none) == locations(start));
}

void test_legalize_region() {
  Design d = placed_design();
  const Rect a{1015, 1050, 3005, 3050};
  const region::Scope s = region::make_scope(d, a);
  for (std::size_t k = 0; k < s.cells.size(); k += 3) {
    const Point p = d.cell(s.cells[k]).loc;
    d.move_cell(s.cells[k], {std::min<Dbu>(p.x + 33, 2985), std::max<Dbu>(p.y - 41, 1050)});
  }
  const auto before = locations(d);
  std::string why;
  CHECK(!check_legal(d, 100, s.cells, s.obstacles, a, &why) && !why.empty());
  // The obstacle list changes nothing but the time.
  CellLegalizerOptions lo;
  lo.cells = s.cells;
  lo.fence = a;
  Design all = d;
  legalize_cells(all, lo);
  LegalizeStepOptions o;
  o.fence = a;
  o.detailed_placement = false;
  LegalizeStepResult r = legalize_design(d, o);
  CHECK(r.legal && r.cells.failed == 0 && legal(d, 100));
  CHECK(locations(d) == locations(all));
  // Detailed placement stays inside, too, and also needs no other cells.
  DetailedPlacementOptions dp;
  dp.cells = s.cells;
  dp.fence = a;
  detailed_placement(all, dp);
  o.cells = false;
  o.detailed_placement = true;
  r = legalize_design(d, o);
  CHECK(r.legal && legal(d, 100) && r.hpwl_after < r.hpwl_before);
  CHECK(locations(d) == locations(all));
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i)
    if (s.index_of(i) < 0) CHECK(d.cell(i).loc == before[i]);
  // Nothing in the region: nothing moves (an empty list must not mean all).
  o.fence = {1450, 2250, 1750, 2550};  // inside the fixed macro
  const auto now = locations(d);
  o.cells = true;
  CHECK(legalize_design(d, o).cells.legalized == 0 && locations(d) == now);
}

void test_gp_target_density_controls_spread() {
  auto spread = [](double target) {
    Design d = random_design(400, 10, 10, 1000, 0, 11);  // 4% utilization
    PlacerOptions o = gp_only();
    o.target_density = target;
    MixedSizePlacer(o).run(d, nullptr, nullptr);
    Dbu xl = 1 << 30, yl = 1 << 30, xh = 0, yh = 0;
    for (const Cell& c : d.cells()) {
      xl = std::min(xl, c.loc.x);
      yl = std::min(yl, c.loc.y);
      xh = std::max(xh, c.loc.x + c.width);
      yh = std::max(yh, c.loc.y + c.height);
    }
    return static_cast<double>((xh - xl) * (yh - yl));
  };
  const double a_loose = spread(0.3), a_tight = spread(0.9);
  // Cell area is 40000: ~133000 at 30%, ~44000 at 90% (plus edge slack).
  CHECK(a_loose > 2.0 * a_tight);
  CHECK(a_tight < 40000.0 / 0.9 * 2.5);
  CHECK(a_loose < 40000.0 / 0.3 * 2.5);
}

void test_gp_chain_between_pads() {
  Design d("chain");
  d.set_die({0, 0, 10000, 10000});
  const Id a = d.add_cell("in", 10, 10);
  d.move_cell(a, {0, 4995});
  d.set_fixed(a, true);
  const Id b = d.add_cell("out", 10, 10);
  d.move_cell(b, {9990, 4995});
  d.set_fixed(b, true);
  Id prev = a;
  constexpr int kN = 20;
  for (int i = 0; i < kN; ++i) {
    const Id c = d.add_cell("c" + std::to_string(i), 100, 100);
    const Id n = d.add_net("n" + std::to_string(i));
    d.connect(prev, n, "Z", prev == a ? Point{5, 5} : Point{50, 50});
    d.connect(c, n, "A", {50, 50});
    prev = c;
  }
  const Id n = d.add_net("nout");
  d.connect(prev, n, "Z", {50, 50});
  d.connect(b, n, "A", {5, 5});
  const PlacementResult r = MixedSizePlacer(gp_only()).run(d, nullptr, nullptr);
  // The straight line between the pads is 9990 long.
  CHECK(r.hpwl < 9990 * 1.15);
  // Cells stay near the line, in chain order.
  int inversions = 0;
  for (int i = 0; i < kN; ++i) {
    CHECK(std::abs(d.cell(2 + i).center().y - 5000) < 500);
    if (i > 0 && d.cell(2 + i).loc.x < d.cell(1 + i).loc.x) ++inversions;
  }
  CHECK(inversions == 0);
  CHECK(d.cell(a).loc == (Point{0, 4995}));  // Fixed cells untouched.
}

void test_gp_macro_in_density_field() {
  // One movable macro and many std cells all tied to it: wirelength pulls
  // everything together, the density field keeps the cells off the macro.
  Design d("mix");
  d.set_die({0, 0, 2000, 2000});
  d.set_row_height(10);
  const Id m = d.add_cell("ram", 400, 400, /*is_macro=*/true);
  std::mt19937 rng(5);
  std::uniform_int_distribution<Dbu> off(0, 399);
  for (int i = 0; i < 3000; ++i) {
    const Id c = d.add_cell("u" + std::to_string(i), 20, 10);
    const Id n = d.add_net("n" + std::to_string(i));
    d.connect(c, n, "Z", {10, 5});
    d.connect(m, n, "D" + std::to_string(i), {off(rng), off(rng)});
  }
  PlacerOptions o = gp_only();
  const PlacementResult r = MixedSizePlacer(o).run(d, nullptr, nullptr);
  CHECK(r.density_overflow < o.stop_overflow);
  const Rect mb = d.cell(m).bbox();
  double over_macro = 0.0, std_area = 0.0;
  for (const Cell& c : d.cells()) {
    if (c.is_macro) continue;
    std_area += static_cast<double>(c.width * c.height);
    over_macro += static_cast<double>(c.bbox().overlap_area(mb));
  }
  CHECK(over_macro < 0.1 * static_cast<double>(mb.area()));
  // Cells pack around the macro instead of filling the die (~39% at target 0.7).
  CHECK(r.hpwl < 0.5 * 3000 * 1000.0);
}

void test_gp_fixed_macro_is_avoided() {
  Design d = random_design(600, 10, 10, 500, 0, 13);
  const Id blk = d.add_cell("blk", 200, 200, /*is_macro=*/true);
  d.move_cell(blk, {150, 150});  // Die center.
  d.set_fixed(blk, true);
  const Rect bb = d.cell(blk).bbox();
  MixedSizePlacer(gp_only()).run(d, nullptr, nullptr);
  double over = 0.0;
  for (const Cell& c : d.cells())
    if (!c.fixed) over += static_cast<double>(c.bbox().overlap_area(bb));
  CHECK(over < 0.05 * static_cast<double>(bb.area()));
  CHECK(d.cell(blk).loc == (Point{150, 150}));
}

// Only area on rows is room for cells: the die outside them, and gaps between
// them, stay empty. Cells that need more than the target density still settle.
void test_gp_uses_rows_only() {
  auto run = [](Dbu row_len, double* outside) {
    Design d = random_design(1000, 10, 10, 1000, 8, 23);  // cell area 100000, die 1000000
    std::vector<Row> rows;
    const auto add = [&](Dbu x, Dbu y, Dbu len) {
      Row r;
      r.origin = {x, y};
      r.site_width = r.site_step = 1;
      r.site_height = 10;
      r.num_sites = static_cast<std::int32_t>(len);
      rows.push_back(r);
    };
    for (Dbu y = 100; y < 500; y += 10) {
      if (y >= 280 && y < 320) continue;  // a gap of four rows
      add(100, y, row_len);
      add(100, y, row_len / 2);  // overlaps the first: counts once
    }
    d.set_rows(rows);
    PlacerOptions o = gp_only();
    o.padding_sites = 0;
    const PlacementResult r = MixedSizePlacer(o).run(d, nullptr, nullptr);
    double out = 0.0;
    for (const Cell& c : d.cells()) {
      if (c.fixed) continue;
      const Rect b = c.bbox();
      out += static_cast<double>(b.area() - b.overlap_area({100, 100, 100 + row_len, 280}) -
                                 b.overlap_area({100, 320, 100 + row_len, 500}));
    }
    *outside = out / 1e5;
    return r;
  };
  double outside = 0.0;
  const PlacementResult roomy = run(450, &outside);  // 62% of the rows
  CHECK(roomy.density_overflow < PlacerOptions{}.stop_overflow);
  CHECK(outside < 0.05);
  const PlacementResult full = run(290, &outside);  // 96%, more than the target 85%
  CHECK(full.density_overflow < PlacerOptions{}.stop_overflow);
  CHECK(outside < 0.05);
}

// One movable macro as large as all std cells together settles. (On newblue1
// such a macro once swung across the die; this small design never showed it.)
void test_gp_large_movable_macro() {
  Design d = random_design(3000, 10, 10, 1000, 40, 29);
  const Id m = d.add_cell("big", 550, 550, /*is_macro=*/true);
  std::mt19937 rng(3);
  std::uniform_int_distribution<Id> pick(40, 3039);
  std::uniform_int_distribution<Dbu> off(0, 549);
  for (int i = 0; i < 200; ++i) {
    const Id n = d.add_net("m" + std::to_string(i));
    d.connect(m, n, "D" + std::to_string(i), {off(rng), off(rng)}, PinDir::Output);
    d.connect(pick(rng), n, "M" + std::to_string(i), {5, 5});
  }
  const PlacementResult r = MixedSizePlacer(gp_only()).run(d, nullptr, nullptr);
  CHECK(!r.diverged);
  CHECK(r.density_overflow < PlacerOptions{}.stop_overflow);
}

void test_gp_deterministic() {
  Design a = random_design(300, 10, 10, 300, 4, 17);
  Design b = random_design(300, 10, 10, 300, 4, 17);
  MixedSizePlacer(gp_only()).run(a, nullptr, nullptr);
  MixedSizePlacer(gp_only()).run(b, nullptr, nullptr);
  bool same = true;
  for (std::size_t i = 0; i < a.cells().size(); ++i) same = same && a.cells()[i].loc == b.cells()[i].loc;
  CHECK(same);
}

void test_gp_inflation_feeds_density() {
  // Tight routing capacity: routability feedback inflates cells in hot bins,
  // and the inflated cells spread out, lowering peak congestion.
  auto run = [](bool feedback, std::vector<double>* infl) {
    Design d = random_design(300, 10, 10, 400, 8, 19);
    GlobalRouterOptions ro;
    ro.grid_x = ro.grid_y = 16;
    ro.capacity_per_gcell = 400.0;
    GlobalRouter router(ro);
    PlacerOptions o = gp_only();
    o.target_density = 0.9;
    o.routability_interval = feedback ? 10 : 0;
    MixedSizePlacer placer(o);
    const PlacementResult r = placer.run(d, nullptr, &router);
    if (infl) *infl = placer.inflation();
    return r;
  };
  std::vector<double> infl;
  const PlacementResult off = run(false, nullptr);
  const PlacementResult on = run(true, &infl);
  const auto inflated = std::count_if(infl.begin(), infl.end(), [](double f) { return f > 1.0; });
  CHECK(inflated > 0);
  CHECK(on.density_overflow < PlacerOptions{}.stop_overflow);
  CHECK(on.max_utilization < off.max_utilization);
  CHECK(on.overflow < off.overflow);
}


void test_name_table() {
  NameTable t;
  CHECK(t.empty() && t.find("a") == kInvalidId);
  CHECK(t.add("a") == 0 && t.add("bb") == 1 && t.add("") == 2);
  CHECK(t.name(0) == "a" && t.name(1) == "bb" && t.name(2).empty());
  CHECK(t.find("bb") == 1 && t.find("") == 2 && t.find("b") == kInvalidId);
  CHECK(t.intern("bb") == 1 && t.intern("ccc") == 3 && t.size() == 4);
  bool threw = false;
  try {
    t.add("a");
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw && t.size() == 4);

  // Many names: forces arena growth and several rehashes.
  NameTable big;
  constexpr int kN = 50000;
  for (int i = 0; i < kN; ++i) big.add("inst_" + std::to_string(i));
  bool ok = big.size() == kN;
  for (int i = 0; i < kN && ok; ++i) {
    const std::string n = "inst_" + std::to_string(i);
    ok = big.find(n) == i && big.name(i) == n;
  }
  CHECK(ok);
  CHECK(big.find("inst_") == kInvalidId && big.find("inst_50000") == kInvalidId);

  // Copies and moves keep working lookups (slots hold ids, not pointers).
  NameTable copy = big;
  NameTable moved = std::move(big);
  CHECK(copy.find("inst_123") == 123 && moved.find("inst_49999") == 49999);
  CHECK(copy.add("new") == kN && copy.find("new") == kN && moved.find("new") == kInvalidId);
}

void test_design_names() {
  Design d;
  const Id a = d.add_cell("u_a", 10, 10);
  const Id b = d.add_cell("u_b", 10, 10);
  const Id n = d.add_net("n0");
  const Id m = d.add_net("n1");
  const Id pa = d.connect(a, n, "Z", {}, PinDir::Output);
  const Id pb = d.connect(b, n, "A");
  const Id pb2 = d.connect(b, m, "B");
  const Id pa2 = d.connect(a, m, "A");
  const Id io = d.connect(kInvalidId, m, "out0", {100, 0});

  CHECK(d.cell_name(a) == "u_a" && d.cell_name(b) == "u_b");
  CHECK(d.net_name(n) == "n0" && d.net_name(m) == "n1");
  CHECK(d.find_cell("u_b") == b && d.find_cell("nope") == kInvalidId);
  CHECK(d.find_net("n1") == m && d.find_net("u_a") == kInvalidId);
  CHECK(d.pin_name(pa) == "Z" && d.pin_name(pb) == "A" && d.pin_name(io) == "out0");
  CHECK(d.find_pin(a, "Z") == pa && d.find_pin(a, "A") == pa2);
  CHECK(d.find_pin(b, "A") == pb && d.find_pin(b, "B") == pb2 && d.find_pin(b, "Z") == kInvalidId);
  CHECK(d.find_pin(kInvalidId, "out0") == io && d.find_pin(kInvalidId, "A") == kInvalidId);
  // "A" appears on two cells but is stored once.
  CHECK(d.pin_names().size() == 4);

  auto throws = [](auto&& fn) {
    try {
      fn();
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  CHECK(throws([&] { d.add_cell("u_a", 1, 1); }));
  CHECK(throws([&] { d.add_net("n0"); }));
  CHECK(d.cells().size() == 2 && d.nets().size() == 2);
  // A cell and a net may share a name (separate namespaces).
  CHECK(d.add_net("u_a") == 2);

  // A copied design resolves names on its own.
  const Design c = d;
  CHECK(c.find_cell("u_b") == b && c.find_pin(b, "B") == pb2 && c.net_name(2) == "u_a");

  // Hot structs carry no names.
  CHECK(sizeof(Pin) <= 32 && sizeof(Net) <= 32 && sizeof(Cell) <= 64);
}

}  // namespace

int main() {
  // Engine progress goes to the log; keep test output to pass/fail lines.
  hermes::log::console_sink()->set_level(hermes::log::Level::Error);
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"hpwl", test_hpwl},
      {"name_table", test_name_table},
      {"design_names", test_design_names},
      {"rect", test_rect},
      {"rudy_conserves_wirelength", test_rudy_conserves_wirelength},
      {"macro_blockage", test_macro_blockage},
      {"macro_blockages_follow_macros", test_macro_blockages_follow_macros},
      {"timing_weights_increase", test_timing_weights_increase},
      {"flow_runs", test_flow_runs},
      {"macro_overlap_removal", test_macro_overlap_removal},
      {"macro_minimal_displacement", test_macro_minimal_displacement},
      {"macro_halo", test_macro_halo},
      {"macro_nearest_position", test_macro_nearest_position},
      {"macro_unresolvable", test_macro_unresolvable},
      {"abacus_cluster_optimum", test_abacus_cluster_optimum},
      {"abacus_keeps_legal_placement", test_abacus_keeps_legal_placement},
      {"abacus_around_macro", test_abacus_around_macro},
      {"abacus_multi_row", test_abacus_multi_row},
      {"abacus_full_rows", test_abacus_full_rows},
      {"legalize_random_mixed_size", test_legalize_random_mixed_size},
      {"abacus_rows_and_sites", test_abacus_rows_and_sites},
      {"abacus_rows_offset_from_die", test_abacus_rows_offset_from_die},
      {"abacus_cell_list_incremental", test_abacus_cell_list_incremental},
      {"abacus_cell_list_widens_window", test_abacus_cell_list_widens_window},
      {"abacus_fence", test_abacus_fence},
      {"legalize_padding", test_legalize_padding},
      {"legalize_nearest", test_legalize_nearest},
      {"legalize_padding_no_room", test_legalize_padding_no_room},
      {"legalize_cell_edges", test_legalize_cell_edges},
      {"detailed_placement", test_detailed_placement},
      {"detailed_placement_timing", test_detailed_placement_timing},
      {"incremental_placement", test_incremental_placement},
      {"gp_density_region", test_gp_density_region},
      {"gp_soft_blockages", test_gp_soft_blockages},
      {"hard_blockages", test_hard_blockages},
      {"region_scope", test_region_scope},
      {"place_region", test_place_region},
      {"legalize_region", test_legalize_region},
      {"refine_after_macro_legalization", test_refine_after_macro_legalization},
      {"flow_legal_with_macros", test_flow_legal_with_macros},
      {"wa_wirelength", test_wa_wirelength},
      {"electrostatics", test_electrostatics},
      {"gp_spreads_to_target_density", test_gp_spreads_to_target_density},
      {"gp_target_density_controls_spread", test_gp_target_density_controls_spread},
      {"gp_chain_between_pads", test_gp_chain_between_pads},
      {"gp_macro_in_density_field", test_gp_macro_in_density_field},
      {"gp_fixed_macro_is_avoided", test_gp_fixed_macro_is_avoided},
      {"gp_uses_rows_only", test_gp_uses_rows_only},
      {"gp_large_movable_macro", test_gp_large_movable_macro},
      {"gp_deterministic", test_gp_deterministic},
      {"gp_inflation_feeds_density", test_gp_inflation_feeds_density},
  };
  for (const auto& [name, fn] : tests) {
    const int before = g_failures;
    fn();
    std::printf("[%s] %s\n", g_failures == before ? " OK " : "FAIL", name.c_str());
  }
  std::printf("%zu tests, %d failures\n", tests.size(), g_failures);
  return g_failures == 0 ? 0 : 1;
}
