// GUI scene-model tests (no graphics needed): estimated wires agree with the
// router's 3-D usage, scenes hold every cell in the right tile, scene builds
// are identical for any thread count, detail windows, picking with layer
// visibility/selectability, the session's background jobs (UI never blocks,
// edits refused while a job runs), and console commands.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <map>
#include <string>
#include <thread>

#include <unistd.h>

#include "gui/scene/commands.hpp"
#include "gui/scene/layer_info.hpp"
#include "gui/scene/via_info.hpp"
#include "gui/scene/layer_usage.hpp"
#include "gui/scene/line_reader.hpp"
#include "gui/scene/scene.hpp"
#include "gui/scene/selection.hpp"
#include "gui/scene/session.hpp"
#include "gui/scene/worker.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/qor/qor.hpp"
#include "hermes/db/synthetic.hpp"
#include "hermes/io/design_file.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/route/route_usage.hpp"

using namespace hermes;
using namespace hermes::gui;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

double now_ms() {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

Design small(int n = 5000, SyntheticOptions::Placement pl = SyntheticOptions::Placement::Ordered) {
  SyntheticOptions o;
  o.cells = n;
  o.placement = pl;
  return make_synthetic_design(o);
}

std::shared_ptr<const DesignSnapshot> snap_of(Design& d) {
  SnapshotPublisher pub(d);
  return pub.latest();
}

std::shared_ptr<const RouteShapes> route(const Design& d) {
  GlobalRouter r;
  r.route(d);
  return r.shapes(d);
}

// Clutter is off until asked for: rows and every routing layer.
void test_layer_defaults() {
  LayerSet l;
  l.set_metals(make_tech_info(small(300))->stack);
  CHECK(l.num_metals() >= 2);
  CHECK(!l.visible(LayerSet::kRows) && !l.visible(LayerSet::kVias) && !l.any_metal_visible());
  CHECK(l.visible(LayerSet::kStdCells) && l.visible(LayerSet::kMacros) && l.visible(LayerSet::kDie));
  // Wires are on, so a layer turned on shows them; the switch leaves layers alone.
  CHECK(l.wires_on() && l.find("wires") == LayerSet::kWires);
  l.show_metals(true);
  l[LayerSet::kWires].visible = false;
  CHECK(!l.wires_on() && l.any_metal_visible());
  l.show_metals(false);
  // The same layers in the next design keep what the user turned on.
  l[LayerSet::kFirstMetal + 1].visible = true;
  l.set_metals(make_tech_info(small(500))->stack);
  CHECK(l.visible(LayerSet::kFirstMetal + 1) && !l.visible(LayerSet::kFirstMetal));
}

void test_snapshot_has_masters_and_rows() {
  Design d = small(300);
  auto s = snap_of(d);
  CHECK(s->cell_master(0).starts_with("CELLW"));
  CHECK(s->rows().size() == d.rows().size());
  CHECK(s->dbu_per_micron() == 2000);
}

void test_scene_holds_every_cell() {
  Design d = small(20000);
  auto snap = snap_of(d);
  auto sc = build_scene(snap);
  std::size_t live_std = 0, macros = 0;
  double area = 0;
  for (const Cell& c : d.cells()) {
    if (c.removed) continue;
    if (c.is_macro) {
      ++macros;
    } else {
      ++live_std;
      area += static_cast<double>(c.width) * c.height;
    }
  }
  CHECK(sc->cells.size() == live_std);
  CHECK(sc->macros.size() == macros);
  CHECK(sc->tile_begin.back() == sc->cells.size());
  for (std::size_t t = 0; t + 1 < sc->tile_begin.size(); ++t) CHECK(sc->tile_begin[t] <= sc->tile_begin[t + 1]);
  // Each cell is in the tile of its center and matches the design.
  int bad = 0;
  auto same_box = [&](const Instance& r, const Cell& c) {
    const float x = static_cast<float>(c.loc.x - d.die().xlo), y = static_cast<float>(c.loc.y - d.die().ylo);
    return r.x0 == x && r.y0 == y && r.x1 == x + static_cast<float>(c.width) && r.y1 == y + static_cast<float>(c.height);
  };
  for (int iy = 0; iy < sc->tiles_y; ++iy)
    for (int ix = 0; ix < sc->tiles_x; ++ix) {
      const auto [b, e] = sc->tile_row_range(iy, ix, ix);
      for (std::uint32_t k = b; k < e; ++k) {
        const Instance& r = sc->cells[k];
        const double cx = 0.5 * (r.x0 + r.x1), cy = 0.5 * (r.y0 + r.y1);
        if (static_cast<int>(cx / sc->tile_w) != ix && !(ix == sc->tiles_x - 1)) ++bad;
        if (static_cast<int>(cy / sc->tile_h) != iy && !(iy == sc->tiles_y - 1)) ++bad;
        const Cell& c = d.cell(sc->cell_ids[k]);
        if (!same_box(r, c)) ++bad;
      }
    }
  for (std::size_t m = 0; m < sc->macros.size(); ++m)
    if (!same_box(sc->macros[m], d.cell(sc->macro_ids[m]))) ++bad;
  CHECK(bad == 0);
  // Density image conserves std-cell area.
  const ScalarImage& img = sc->density;
  double sum = 0;
  for (float v : img.values) sum += v;
  const double bin_area = static_cast<double>(d.die().width()) / img.w * (static_cast<double>(d.die().height()) / img.h);
  CHECK(std::abs(sum * bin_area - area) / area < 1e-3);
  CHECK(img.vmax > 0 && img.vmax < 1.5);
}

void test_scene_identical_across_threads() {
  Design d = small(30000, SyntheticOptions::Placement::Random);
  auto snap = snap_of(d);
  SceneOptions o;
  o.pin_density = true;
  std::shared_ptr<Scene> a, b;
  {
    par::ThreadLimit one(1);
    a = build_scene(snap, o);
  }
  b = build_scene(snap, o);
  CHECK(a->cells.size() == b->cells.size());
  CHECK(std::memcmp(a->cells.data(), b->cells.data(), a->cells.size() * sizeof(Instance)) == 0);
  CHECK(a->cell_ids == b->cell_ids);
  CHECK(a->density.values == b->density.values);
  CHECK(a->pin_density.values == b->pin_density.values);
  CHECK(!a->pin_density.empty());
}

void test_detail_window() {
  Design d = small(20000);
  auto snap = snap_of(d);
  auto sc = build_scene(snap);
  const Rect die = d.die();
  DetailOptions o;
  o.window = {die.xlo + die.width() * 2 / 5, die.ylo + die.height() * 2 / 5, die.xlo + die.width() * 3 / 5,
              die.ylo + die.height() * 3 / 5};
  // Without routes: pins only, no made-up wires.
  auto bare = build_detail(*sc, o);
  CHECK(bare->wires.empty() && bare->vias.empty() && !bare->pins.empty());
  o.routes = route(d);
  auto det = build_detail(*sc, o);
  // Pins: exactly those of cells overlapping the window.
  std::size_t want_pins = 0;
  for (std::size_t c = 0; c < d.num_cells(); ++c) {
    const Rect b = d.cell(static_cast<Id>(c)).bbox();
    if (b.xhi < o.window.xlo || b.xlo > o.window.xhi || b.yhi < o.window.ylo || b.ylo > o.window.yhi) continue;
    want_pins += d.cell_pins(static_cast<Id>(c)).size();
  }
  CHECK(det->pins.size() == want_pins);
  CHECK(!det->wires.empty() && !det->vias.empty() && det->nets > 0);
  CHECK(det->wires.size() == det->wire_nets.size());
  CHECK(!det->truncated);
  // The whole die: every wire of the router, on its layer, in its place.
  o.window = die;
  auto all = build_detail(*sc, o);
  const RouteShapes& R = *o.routes;
  CHECK(all->wires.size() == R.num_wires() && all->vias.size() == R.num_vias());
  std::vector<std::size_t> next(d.num_nets(), 0);
  for (int l = 0; l < R.stack().num_layers(); ++l) {
    const auto L = static_cast<std::size_t>(LayerSet::kFirstMetal + l);
    CHECK(all->layer_begin[L + 1] - all->layer_begin[L] == R.wires_on(l));
  }
  std::size_t off_layer = 0, off_cell = 0;
  for (std::size_t i = 0; i < all->wires.size(); ++i) {
    const Instance& w = all->wires[i];
    const int metal = style::layer_of(w.style) - LayerSet::kFirstMetal;
    bool found = false;
    for (const auto& r : R.wires(all->wire_nets[i]))
      found |= std::abs(static_cast<double>(r.x) - w.x0) < 1 && std::abs(static_cast<double>(r.y) - w.y0) < 1 &&
               std::abs(static_cast<double>(r.x1()) - w.x1) < 1 && std::abs(static_cast<double>(r.y1()) - w.y1) < 1 && r.layer == metal;
    off_cell += !found;
    off_layer += (w.y0 == w.y1) != (R.stack().layers[static_cast<std::size_t>(metal)].dir == LayerDir::Horizontal);
  }
  CHECK(off_cell == 0 && off_layer == 0);
  // One layer on: exactly that layer's wires.
  int top = R.stack().num_layers() - 1;
  while (top > 0 && R.wires_on(top) == 0) --top;
  for (int l : {1, top}) {
    o.layer_mask.reset().set(static_cast<std::size_t>(LayerSet::kFirstMetal + l));
    CHECK(build_detail(*sc, o)->wires.size() == R.wires_on(l) && R.wires_on(l) > 0);
  }
  o.layer_mask.set();
  // Budget.
  o.max_segments = 10;
  auto small_det = build_detail(*sc, o);
  CHECK(small_det->truncated && small_det->wires.size() == 10);
}

// PG shapes: off by default, drawn per visible metal layer, inside the window.
void test_pg_layer() {
  LayerSet ls;
  int pg_layer = -1;
  for (int i = 0; i < ls.size(); ++i)
    if (ls[i].name == "PG") pg_layer = i;
  CHECK(pg_layer == LayerSet::kPg && !ls.visible(pg_layer));

  Design d = small(300);
  RoutingLayer m;
  m.name = "M1";
  m.pitch = 200;
  m.width = m.spacing = 100;
  std::vector<RoutingLayer> rl{m, m};
  rl[1].name = "M2";
  rl[1].dir = LayerDir::Vertical;
  d.set_routing_layers(rl);
  const Rect die = d.die();
  auto pg = std::make_shared<PgNetwork>();
  pg->nets.push_back({"VDD", PgNetwork::Use::Power});
  ViaType vt;
  vt.name = "v";
  vt.pads = {{0, {-50, -50, 50, 50}}, {1, {-60, -40, 60, 40}}};
  CHECK(d.add_via_types({vt}) == 0);
  pg->wires.push_back({{die.xlo, die.ylo, die.xhi, die.ylo + 400}, 0, 0});
  pg->vias.push_back({{die.xlo + 1000, die.ylo + 200}, 0, 0});
  d.set_pg(pg);
  const auto snap = snap_of(d);
  auto sc = build_scene(snap);
  DetailOptions o;
  o.window = die;
  o.pg = make_tech_info(d)->pg;
  o.via_types = make_tech_info(d)->via_types;
  CHECK(o.pg == d.pg());
  o.layer_mask.set();
  CHECK(build_detail(*sc, o)->pg.size() == 3);
  o.layer_mask.reset().set(LayerSet::kFirstMetal + 1);
  CHECK(build_detail(*sc, o)->pg.size() == 1);
  o.pg = nullptr;
  CHECK(build_detail(*sc, o)->pg.empty());
}

// Obstructions of the cells: on their layers, turned with the cell, never the
// power pins; and what a click on PG metal or an obstruction finds.
void test_obstruction_layer() {
  LayerSet ls;
  CHECK(ls.find("obstructions") == LayerSet::kObs && !ls.visible(LayerSet::kObs));
  Design d;
  d.set_die({0, 0, 20000, 10000});
  RoutingLayer m;
  m.name = "M1";
  m.pitch = 200;
  m.width = m.spacing = 100;
  std::vector<RoutingLayer> rl{m, m};
  rl[1].name = "M2";
  rl[1].dir = LayerDir::Vertical;
  d.set_routing_layers(rl);
  const Id ram = d.add_cell("ram", 4000, 2000, true), inv = d.add_cell("inv", 400, 1000);
  d.set_cell_master(ram, "RAM");
  d.set_cell_master(inv, "INV");
  d.move_cell(ram, {10000, 5000});
  d.set_orient(ram, Orient::S);
  d.move_cell(inv, {1000, 1000});
  auto ms = std::make_shared<MasterShapes>();
  ms->masters.resize(d.master_names().size());
  auto& a = ms->masters[static_cast<std::size_t>(d.cell_master_ids()[static_cast<std::size_t>(ram)])];
  a = {0, 3, 2, 4000, 2000, true};  // two obstructions and a power pin
  auto& b = ms->masters[static_cast<std::size_t>(d.cell_master_ids()[static_cast<std::size_t>(inv)])];
  b = {3, 4, 4, 400, 1000, true};
  ms->shapes = {{{0, 0, 4000, 2000}, 0}, {{0, 0, 1000, 500}, 1}, {{0, 1900, 4000, 2000}, 1, -1}, {{100, 100, 300, 900}, 0}};
  d.set_master_shapes(ms);
  auto pg = std::make_shared<PgNetwork>();
  pg->nets.push_back({"VDD", PgNetwork::Use::Power});
  ViaType vt;
  vt.name = "v";
  vt.pads = {{0, {-50, -50, 50, 50}}, {1, {-60, -40, 60, 40}}};
  CHECK(d.add_via_types({vt}) == 0);
  pg->wires.push_back({{0, 0, 20000, 400}, 0, 0});
  pg->vias.push_back({{1000, 200}, 0, 0});
  d.set_pg(pg);
  d.flush();
  const auto snap = snap_of(d);
  const auto sc = build_scene(snap);
  const auto tech = make_tech_info(d);
  CHECK(tech->obs == d.master_shapes());
  DetailOptions o;
  o.window = d.die();
  o.obs = tech->obs;
  o.pg = tech->pg;
  o.via_types = tech->via_types;
  auto det = build_detail(*sc, o);
  CHECK(det->obs.size() == 3 && det->obs_begin[LayerSet::kFirstMetal + 1] == 2);
  const Instance& turned = det->obs.back();  // M2, orientation S: the opposite corner
  CHECK(turned.x0 == 13000 && turned.y0 == 6500 && turned.x1 == 14000 && turned.y1 == 7000);
  CHECK(!(turned.style & style::kPgMetal) && (turned.style & style::kObsMetal) && (det->pg[0].style & style::kPgMetal));

  ls.set_metals(tech->stack);
  ls.show_metals(true);
  PickContext ctx{sc.get(), det.get(), &ls, 1.0, 4.0, tech.get()};
  CHECK(pick(ctx, {13500, 6700}).kind == PickResult::Kind::Cell);  // switched off
  ls[LayerSet::kObs].visible = ls[LayerSet::kPg].visible = true;
  const auto hit = [&](Point p, PickResult::Kind kind, Id id, int layer) {
    const PickResult r = pick(ctx, p);
    const auto s = metal_shape(*tech, *snap, r.kind, r.id, r.part);
    CHECK(r.kind == kind && r.id == id && s && s->layer == layer && s->box.contains(p));
  };
  hit({13500, 6700}, PickResult::Kind::Obs, ram, 1);  // the upper layer
  hit({10500, 5500}, PickResult::Kind::Obs, ram, 0);
  hit({1200, 1500}, PickResult::Kind::Obs, inv, 0);
  hit({5000, 200}, PickResult::Kind::Pg, 0, 0);       // the wire
  hit({1000, 200}, PickResult::Kind::Pg, 1, 1);       // the via's upper pad
  ls[LayerSet::kFirstMetal + 1].visible = false;
  hit({13500, 6700}, PickResult::Kind::Obs, ram, 0);
  hit({1000, 200}, PickResult::Kind::Pg, 1, 0);
  ls[LayerSet::kObs].selectable = false;
  CHECK(pick(ctx, {13500, 6700}).kind == PickResult::Kind::Cell);
  // Zoomed out: only macros, drawn and picked.
  ls[LayerSet::kObs].selectable = true;
  o.cell_obs = false;
  det = build_detail(*sc, o);
  ctx.detail = det.get();
  CHECK(det->obs.size() == 2 && pick(ctx, {1200, 1500}).kind == PickResult::Kind::Cell);
  // A budget smaller than the shapes.
  o.max_segments = 1;
  det = build_detail(*sc, o);
  CHECK(det->truncated && det->obs.size() == 1 && det->obs_begin.back() == 1);
  CHECK(!metal_shape(*tech, *snap, PickResult::Kind::Obs, ram, 2));  // a power pin is none
}

// The layer report marks what the input does not give, and tracks come from
// the design's TRACKS or else from the pitch.
void test_layer_info() {
  Design d = small(300);
  auto has = [](const std::string& s, const char* w) { return s.find(w) != std::string::npos; };
  const auto assumed = make_tech_info(d);
  CHECK(has(layer_report(*assumed, 1.0), "assumed") && has(layer_report(*assumed, 1.0), "not given"));
  CHECK(layer_report(*assumed, 1.0, "nosuch").empty() && layer_report(*assumed, 1.0, "tracks").empty());
  for (std::size_t l = 0; l < assumed->rules.size(); ++l) CHECK(assumed->tracks_derived[l]);

  RoutingLayer a, b;
  a.name = "A", a.pitch = 200, a.width = 100, a.spacing = 100, a.res_sq = 0.2, a.cap_area = 1e-4, a.cap_edge = 5e-5;
  b.name = "B", b.dir = LayerDir::Vertical, b.pitch = 250, b.width = 100, b.spacing = 100, b.offset = 50;
  d.set_routing_layers({a, b});
  const Rect die = d.die();
  // The vertical TRACKS of a horizontal layer are not its wrong-way business.
  d.set_tracks({{0, LayerDir::Horizontal, die.ylo + 70, 200, 5}, {0, LayerDir::Vertical, 0, 200, 9}});
  const auto t = make_tech_info(d);
  const std::string r = layer_report(*t, 1000.0);
  CHECK(has(r, "= w+s") && has(r, "0.25") && has(r, "2*") && has(r, "0.11*"));  // 0.2 / 0.1; 1000 * (1e-5 + 1e-4)
  CHECK(!has(layer_report(*t, 1000.0, "A"), "\nB "));
  CHECK(!t->tracks_derived[0] && t->tracks_derived[1]);
  std::vector<Instance> v;
  CHECK(visible_tracks(*t, 0, die, {die.xlo, die.ylo}, 1.0, 5.0, v) && v.size() == 5);
  CHECK(v[0].y0 == 70.0f && v[4].y0 == 870.0f && v[0].x1 == static_cast<float>(die.width()));
  v.clear();
  // A window: exactly the tracks inside it; and none when too close.
  CHECK(visible_tracks(*t, 0, {die.xlo, die.ylo + 270, die.xhi, die.ylo + 669}, {die.xlo, die.ylo}, 1.0, 5.0, v) && v.size() == 2);
  v.clear();
  CHECK(!visible_tracks(*t, 0, die, {die.xlo, die.ylo}, 0.01, 5.0, v) && v.empty());
  visible_tracks(*t, 1, die, {0, 0}, 1.0, 5.0, v);
  CHECK(!v.empty());
  for (const Instance& i : v) CHECK(static_cast<Dbu>(i.x0) % 250 == 50 && i.x0 == i.x1);
}

void test_via_types_report() {
  Design d = small(300);
  CHECK(via_type_report(*make_tech_info(d), 1.0).starts_with("The design has no via types") && via_type_report(*make_tech_info(d), 1.0, "V1").empty());
  RoutingLayer a, b;
  a.name = "A", b.name = "B", b.dir = LayerDir::Vertical;
  d.set_routing_layers({a, b});
  auto types = std::make_shared<ViaTypes>();
  types->set_cut_layers({{"V1", 0, 1, 6.0}});
  ViaType v;
  v.name = "pair", v.source = ViaSource::Def, v.cut_layer = 0;
  v.cuts = {{-150, -50, -50, 50}, {50, -50, 150, 50}};
  v.pads = {{0, {-170, -50, 170, 50}}, {1, {-150, -80, 150, 90}}};
  types->add(v);
  d.set_via_types(types);
  const auto t = make_tech_info(d);
  CHECK(via_cuts_text(*t->via_types, 0, 1000.0) == "2 cuts of 0.1 x 0.1 um on V1");
  const auto has = [](const std::string& s, const char* w) { return s.find(w) != std::string::npos; };
  const std::string all = via_type_report(*t, 1000.0, "V1");
  CHECK(all == via_type_report(*t, 1000.0) && has(all, "0.02 0 ") && has(all, "0 0.03") && has(all, "DEF") && has(all, " 3\n"));
  CHECK(has(via_type_report(*t, 1000.0, "pair"), "-0.15 -0.05  -0.05 0.05") && via_type_report(*t, 1000.0, "nosuch").empty());
}

void test_pick() {
  Design d = small(5000);
  auto snap = snap_of(d);
  auto sc = build_scene(snap);
  auto tech = make_tech_info(d);
  LayerSet layers;
  layers.set_metals(tech->stack);
  PickContext ctx{sc.get(), nullptr, &layers, 1.0, 0.0};
  const Id c = 1234;
  const Point at = d.cell(c).center();
  PickResult r = pick(ctx, at);
  CHECK(r.kind == PickResult::Kind::Cell && r.id == c);
  layers[LayerSet::kStdCells].selectable = false;
  r = pick(ctx, at);
  CHECK(r.kind != PickResult::Kind::Cell || r.id != c);
  layers[LayerSet::kStdCells].selectable = true;
  layers[LayerSet::kStdCells].visible = false;
  CHECK(pick(ctx, at).kind == PickResult::Kind::None);
  layers[LayerSet::kStdCells].visible = true;
  // Macro.
  Id macro = kInvalidId;
  for (std::size_t i = 0; i < d.num_cells(); ++i)
    if (d.cell(static_cast<Id>(i)).is_macro) macro = static_cast<Id>(i);
  r = pick(ctx, d.cell(macro).center());
  CHECK(r.kind == PickResult::Kind::Cell && r.id == macro);
  // Pin (needs detail) beats the cell under it.
  DetailOptions o;
  o.window = d.cell(c).bbox();
  o.routes = route(d);
  layers.show_metals(true);
  auto det = build_detail(*sc, o);
  ctx.detail = det.get();
  ctx.tolerance_px = 3.0;
  const Id pin = d.cell_pins(c)[0];
  r = pick(ctx, pin_location(d, pin));
  // (Synthetic cells can have several pins at one spot: any of them is fine.)
  CHECK(r.kind == PickResult::Kind::Pin && pin_location(d, r.id) == pin_location(d, pin));
  // Wire: a point on a segment of a net, with pins unselectable.
  layers[LayerSet::kPins].selectable = false;
  o.window = d.die();
  det = build_detail(*sc, o);
  ctx.detail = det.get();
  const Instance& w = det->wires.front();
  const double dx = d.die().xlo, dy = d.die().ylo;
  const Point mid{static_cast<Dbu>(dx + 0.5 * (w.x0 + w.x1)), static_cast<Dbu>(dy + 0.5 * (w.y0 + w.y1))};
  r = pick(ctx, mid);
  CHECK(r.kind == PickResult::Kind::Net);
  // Wires unselectable: click through to the cell/macro below or nothing.
  for (int l = LayerSet::kFirstMetal; l < layers.size(); ++l) layers[l].selectable = false;
  CHECK(pick(ctx, mid).kind != PickResult::Kind::Net);
}

// Rows of 12 units (Bookshelf) give a pitch of 1.33: wires on neighboring
// tracks, at least one whole unit apart, must not touch.
void test_fractional_width() {
  LayerStack st;
  RouteRule rule{"WIDE", {}, {}, false};
  Design d;
  d.set_die({0, 0, 1200, 1200});
  d.set_row_height(12);
  st = layer_stack_for(d);
  CHECK(std::abs(st.layers[1].pitch - 4.0 / 3) < 1e-9 && st.layers[1].width == 1);
  for (const LayerInfo& l : st.layers) rule.width.push_back(3 * l.width);
  d.set_route_rules({rule});
  st = layer_stack_for(d);
  CHECK(std::abs(st.exact_wire_width(1) - 2.0 / 3) < 1e-9 && st.exact_wire_width(1, 0) == 3.0);
  const std::uint32_t s = style::make_wire(LayerSet::kFirstMetal + 1, st.exact_wire_width(1), false);
  CHECK(std::abs(style::width_of(s) - 2.0 / 3) < 0.01 && !style::is_ndr(s) && style::layer_of(s) == LayerSet::kFirstMetal + 1);
  for (const double w : {0.0, 1.0, 140.0, 400000.0}) CHECK(style::width_of(style::make_wire(12, w, true)) == w);
  CHECK(layer_report(*make_tech_info(d), 1.0, "M2").find("0.666667*") != std::string::npos);
}

// Wires carry their width; nets with a non-default rule can be picked out.
void test_ndr_wires() {
  Design d = small(20000);
  const LayerStack base = layer_stack_for(d);
  RouteRule rule{"WIDE", {}, {}, false};
  for (const LayerInfo& l : base.layers) rule.width.push_back(3 * l.width);
  d.set_route_rules({rule});
  for (std::size_t n = 0; n < d.num_nets(); n += 50) d.set_net_rule(static_cast<Id>(n), 0);
  auto snap = snap_of(d);
  CHECK(snap->route_rules().size() == 1);
  auto sc = build_scene(snap);
  auto tech = make_tech_info(d);
  DetailOptions o;
  o.window = d.die();
  o.routes = route(d);
  auto all = build_detail(*sc, o);
  std::size_t wrong = 0, ndr = 0;
  for (std::size_t i = 0; i < all->wires.size(); ++i) {
    const std::uint32_t st = all->wires[i].style;
    const bool want = all->wire_nets[i] % 50 == 0;
    const LayerInfo& li = base.layers[static_cast<std::size_t>(style::layer_of(st) - LayerSet::kFirstMetal)];
    wrong += style::is_ndr(st) != want || std::abs(style::width_of(st) - (want ? static_cast<double>(3 * li.width) : li.exact_width)) > 0.01;
    ndr += want;
  }
  CHECK(wrong == 0 && ndr > 0 && all->ndr_wires == ndr);
  // The filter keeps exactly those nets.
  o.only_ndr = true;
  auto only = build_detail(*sc, o);
  CHECK(only->wires.size() == ndr && only->ndr_wires == ndr);
  // A click near the edge of a wide wire hits it, and names the wire.
  LayerSet layers;
  layers.set_metals(tech->stack);
  layers.show_metals(true);
  layers[LayerSet::kPins].selectable = false;
  layers[LayerSet::kIoPins].selectable = false;
  PickContext ctx{sc.get(), only.get(), &layers, 1.0, 0.5};
  std::size_t tried = 0, miss = 0;
  for (const Instance& w : only->wires) {
    if (w.x0 == w.x1 || ++tried > 100) continue;  // horizontal ones
    const Dbu half = static_cast<Dbu>(style::width_of(w.style) / 2);
    const Point p{d.die().xlo + static_cast<Dbu>(0.5 * (w.x0 + w.x1)), d.die().ylo + static_cast<Dbu>(w.y0) + half};
    const PickResult r = pick(ctx, p);
    miss += r.kind != PickResult::Kind::Net || r.wire < 0 || only->wire_nets[static_cast<std::size_t>(r.wire)] != r.id;
  }
  CHECK(tried > 0 && miss == 0);
  // The whole net of a wire: all its wires, which reach every pin.
  const Id net = only->wire_nets.front();
  std::vector<Instance> wires, lines;
  net_wires(*o.routes, net, *sc, wires);
  net_guides(o.routes.get(), net, *sc, lines);
  const auto pins = snap->net_pins(net);
  CHECK(wires.size() == o.routes->wires(net).size() && lines.empty());
  // A cell that moved since: a line from its pin to one of the wires.
  Design moved = d;
  const Id cell = d.pin(pins[0]).cell;
  moved.move_cell(cell, d.cell(cell).loc + Point{0, d.cell(cell).loc.y > d.die().center().y ? -5000 : 5000});
  moved.flush();
  auto sc2 = build_scene(snap_of(moved), {});
  net_guides(o.routes.get(), net, *sc2, lines);
  CHECK(!lines.empty() && lines.size() < pins.size());
  for (const Instance& l : lines) {
    bool on = false;
    for (const Instance& w : wires) on |= l.x1 >= w.x0 && l.x1 <= w.x1 && l.y1 >= w.y0 && l.y1 <= w.y1;
    CHECK(on);
  }
  // Not routed: fly lines from the driver to each other pin.
  lines.clear();
  CHECK(net_guides(nullptr, net, *sc, lines) == 0);
  CHECK(lines.size() == pins.size() - 1);
  const Id from = net_source(*snap, net);
  CHECK(snap->pin(from).dir == PinDir::Output);
  const Point at = snap->pin_location(from);
  for (const Instance& l : lines) CHECK(l.x0 == sc->fx(at.x) && l.y0 == sc->fy(at.y));
  // Over the limit: the rest is counted.
  for (Id n = 0; n < static_cast<Id>(snap->num_nets()); ++n) {
    const std::size_t np = snap->net_pins(n).size();
    if (np < 4) continue;
    lines.clear();
    CHECK(net_guides(nullptr, n, *sc, lines, 2) == np - 3 && lines.size() == 2);
    break;
  }
}

// Pins with shapes: the route may end anywhere in the shape, and a pin on a
// higher layer has no via down to M1. No guide lines, unless the cell moved.
void test_guides_with_pin_shapes() {
  Design d = small(5000);
  std::vector<RoutingLayer> ls;
  for (int i = 0; i < 6; ++i) {
    RoutingLayer m;
    m.name = "M" + std::to_string(i + 1);
    m.dir = i % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
    m.pitch = 200;
    m.width = 80;
    ls.push_back(m);
  }
  d.set_routing_layers(ls);
  auto shapes = std::make_shared<PinShapes>();
  for (int l : {0, 2, 3}) {
    const PinShapes::Box b{-150, -250, 350, 250, l};
    shapes->add({&b, 1});
  }
  d.set_pin_shapes(shapes);
  for (Id p = 0; p < static_cast<Id>(d.num_pins()); ++p) d.set_pin_shape(p, p % 3);
  d.flush();
  const auto r = route(d);
  auto sc = build_scene(snap_of(d), {});
  std::vector<Instance> lines;
  std::size_t nets = 0, off = 0;
  Id some = kInvalidId;
  for (Id n = 0; n < static_cast<Id>(d.num_nets()); ++n) {
    if (r->wires(n).empty()) continue;
    ++nets;
    net_guides(r.get(), n, *sc, lines);
    const Id c = d.pin(d.net_pins(n)[0]).cell;
    if (some == kInvalidId && c != kInvalidId && d.cell(c).movable()) some = n;
    for (Id p : d.net_pins(n)) off += std::ranges::none_of(r->vias(n), [&](const RouteShapes::Via& v) {
        return Point{v.x, v.y} + Point{r->grid().region().xlo, r->grid().region().ylo} == pin_location(d, p);
      });
  }
  CHECK(nets > 1000 && off > 1000 && lines.empty());
  CHECK(some != kInvalidId);
  if (some == kInvalidId) return;
  const Id cell = d.pin(d.net_pins(some)[0]).cell;
  d.move_cell(cell, d.cell(cell).loc + Point{0, d.cell(cell).loc.y > d.die().center().y ? -5000 : 5000});
  d.flush();
  auto sc2 = build_scene(snap_of(d), {});
  net_guides(r.get(), some, *sc2, lines);
  CHECK(!lines.empty());
}

// The layer shown for a clicked pin.
void test_pin_layer_names() {
  Design d = small(200);
  std::vector<RoutingLayer> ls(3);
  for (std::size_t i = 0; i < ls.size(); ++i) ls[i].name = "metal" + std::to_string(i + 1);
  d.set_routing_layers(ls);
  auto shapes = std::make_shared<PinShapes>();
  const PinShapes::Box one[] = {{-10, -10, 10, 10, 1}};
  const PinShapes::Box two[] = {{-10, -10, 10, 10, 2}, {-10, -10, 10, 10, 0}, {20, -10, 40, 10, 2}};
  shapes->add(one);
  shapes->add(two);
  d.set_pin_shapes(shapes);
  d.set_pin_shape(0, 0);
  d.set_pin_shape(1, 1);
  d.flush();
  const auto s = snap_of(d);
  LayerStack st;
  st.layers.resize(2);
  st.layers[0].name = "low";
  bool assumed = true;
  CHECK(pin_layer_names(*s, &st, 0, &assumed) == "metal2" && !assumed);
  CHECK(pin_layer_names(*s, &st, 1, &assumed) == "metal1, metal3" && !assumed);
  CHECK(pin_layer_names(*s, &st, 2, &assumed) == "low" && assumed);
  CHECK(pin_layer_names(*s, nullptr, 2, &assumed).empty());
}

void test_worker_latest_wins() {
  Design d = small(20000);
  SnapshotPublisher pub(d);
  std::atomic<int> ready{0};
  SceneWorker w([&] { ready.fetch_add(1); });
  for (int i = 0; i < 5; ++i) {
    d.move_cell(static_cast<Id>(i), {d.cell(static_cast<Id>(i)).loc.x + 200, d.cell(static_cast<Id>(i)).loc.y});
    d.flush();
    w.request_scene(pub.latest(), {});
  }
  for (int k = 0; k < 2000 && !(w.idle() && w.scene()); ++k) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  CHECK(w.scene() && w.scene()->version == pub.latest()->version());
  CHECK(ready.load() >= 1);
}

// The UI side never waits on a running flow: snapshot(), busy(),
// job_progress() and scene builds stay fast while placement runs.
void test_session_flow_nonblocking() {
  Session s;
  s.adopt(small(3000, SyntheticOptions::Placement::Unplaced), "test");
  CHECK(s.has_design());
  const std::uint64_t v0 = s.snapshot()->version();
  FlowOptions f;
  f.placer.max_iterations = 150;
  std::string why;
  CHECK(s.start_flow(f, &why));
  CHECK(s.busy());
  CHECK(!s.move_cell(0, {0, 0}, &why));
  CHECK(!s.start_qor(&why));
  double worst_ms = 0;
  std::uint64_t seen = v0;
  int versions = 0, frames = 0;
  while (s.busy()) {
    const double t = now_ms();
    auto snap = s.snapshot();
    (void)s.job_progress();
    worst_ms = std::max(worst_ms, now_ms() - t);
    if (snap->version() != seen) {
      seen = snap->version();
      ++versions;
      auto sc = build_scene(snap);  // as the worker would
      CHECK(sc->cells.size() + sc->macros.size() == snap->num_cells());
    }
    ++frames;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    s.poll();
  }
  s.poll();
  CHECK(worst_ms < 20.0);
  CHECK(versions >= 2);  // live updates during the run
  CHECK(frames > 3);
  CHECK(s.last_flow() != nullptr);
  CHECK(s.qor() != nullptr);
  // Edits now work and undo.
  const Point before = s.snapshot()->cell(5).loc;
  CHECK(s.move_cell(5, {before.x + 400, before.y}, &why));
  CHECK(s.snapshot()->cell(5).loc.x == before.x + 400);
  CHECK(s.undo(&why));
  CHECK(s.snapshot()->cell(5).loc == before);
}

void test_session_open_hdb() {
  const auto dir = std::filesystem::temp_directory_path() / ("hermes_gui_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  const std::string path = (dir / "t.hdb").string();
  {
    Design d = small(2000);
    io::save_design(d, path);
  }
  Session s;
  std::string why;
  CHECK(s.open(path, {}, &why));
  s.wait();
  CHECK(s.has_design());
  CHECK(s.snapshot()->num_cells() == 2000 + 4);
  CHECK(s.generation() == 1);
  // One job at a time. This job runs until released, however fast the machine is.
  std::promise<void> release;
  CHECK(s.start_task("hold", [f = release.get_future().share()](Design&, FlowEngines&, RunControl&, TaskOutput&) { f.wait(); },
                     false, &why));
  why.clear();
  CHECK(!s.open(path, {}, &why));
  CHECK(why.find("a job is running (hold)") != std::string::npos);
  release.set_value();
  s.wait();
  CHECK(s.generation() == 1);
  CHECK(s.open(path + ".missing", {}, &why));
  s.wait();
  CHECK(s.generation() == 1);  // failed load keeps the old design
  bool saw_error = false;
  for (const LogLine& l : s.log_lines())
    if (l.level == log::Level::Error && l.text.find("load failed") != std::string::npos) saw_error = true;
  CHECK(saw_error);
  std::filesystem::remove_all(dir);
}

// Several selected objects: names, wildcards, regions, adding and removing.
void test_selection_changes() {
  CHECK(wildcard_match("clk_12", "clk*") && wildcard_match("clk", "clk*") && !wildcard_match("aclk", "clk*"));
  CHECK(wildcard_match("d[3]", "d[?]") && !wildcard_match("d3", "d[3]") && wildcard_match("a*b", "a*b"));
  CHECK(wildcard_match("abcabd", "*abd") && !wildcard_match("ab", "ab?"));
  Design d = small(2000);
  auto snap = snap_of(d);
  using Op = SelectionRequest::Op;
  SelectionSet now;
  std::string why;
  const auto change = [&](Op op, bool nets, std::vector<std::string> names, std::optional<Rect> region = {}) {
    SelectionRequest r;
    r.op = op;
    r.nets = nets;
    r.names = std::move(names);
    r.region = region;
    auto s = change_selection(*snap, nullptr, now, r, &why);
    if (s) now = *s;
    return s.has_value();
  };
  CHECK(change(Op::Replace, false, {"u3", "u1", "u2", "u1"}));
  CHECK(now.cells == (std::vector<Id>{snap->find_cell("u1"), snap->find_cell("u2"), snap->find_cell("u3")}));
  CHECK(change(Op::Add, true, {std::string(snap->net_name(5))}) && now.size() == 4);
  CHECK(now.contains({PickResult::Kind::Net, 5}) && !now.contains({PickResult::Kind::Net, 6}));
  CHECK(now.at(3) == (Selection{PickResult::Kind::Net, 5}) && now.at(4).empty());
  // An error changes nothing and names what is missing.
  const SelectionSet kept = now;
  CHECK(!change(Op::Replace, false, {"u1", "nope", "zip"}) && why.find("'nope', 'zip'") != std::string::npos);
  CHECK(!change(Op::Replace, false, {"u1*", "zz*"}) && why.find("'zz*'") != std::string::npos);
  CHECK(now == kept);
  CHECK(change(Op::Remove, false, {"u1", "u7"}) && now.cells.size() == 2 && now.nets.size() == 1);
  // Overlapping patterns, against a plain count.
  CHECK(change(Op::Replace, false, {"u1*", "u12*", "u5"}));
  std::size_t n = 0;
  for (Id i = 0; i < static_cast<Id>(snap->num_cells()); ++i) n += snap->cell_name(i).starts_with("u1") || snap->cell_name(i) == "u5";
  CHECK(n > 100 && now.cells.size() == n && now.nets.empty());
  // A region: wholly inside only.
  const Rect die = snap->die();
  const Rect half{die.xlo, die.ylo, die.center().x, die.yhi};
  const auto in = [&](const Rect& r) { return r.xlo >= half.xlo && r.ylo >= half.ylo && r.xhi <= half.xhi && r.yhi <= half.yhi; };
  CHECK(change(Op::Replace, false, {}, half));
  n = 0;
  for (Id i = 0; i < static_cast<Id>(snap->num_cells()); ++i) n += in(snap->cell(i).bbox());
  CHECK(n > 0 && n < snap->num_cells() && now.cells.size() == n);
  CHECK(change(Op::Replace, true, {}, half));
  n = 0;
  for (Id i = 0; i < static_cast<Id>(snap->num_nets()); ++i) n += !snap->net_pins(i).empty() && in(snap->net_bbox(i));
  CHECK(n > 0 && now.nets.size() == n && now.cells.empty());

  // A box drawn with the mouse honors what is shown and can be picked.
  SelectionRequest box;
  box.region = half;
  box.box = SelectionRequest::Box{};
  const auto all = change_selection(*snap, nullptr, {}, box, &why);
  CHECK(all && !all->cells.empty() && all->nets.empty());
  box.box->layers[LayerSet::kStdCells].selectable = false;
  const auto macros = change_selection(*snap, nullptr, {}, box, &why);
  CHECK(macros && macros->cells.size() < all->cells.size());
  for (Id i : macros->cells) CHECK(snap->cell(i).is_macro);
  box.box->layers[LayerSet::kMacros].visible = false;
  CHECK(change_selection(*snap, nullptr, {}, box, &why)->cells.empty());

  // Toggle twice: as before. Metal shapes, too.
  SelectionRequest tog;
  tog.op = Op::Toggle;
  tog.objects = {{PickResult::Kind::Cell, 1}, {PickResult::Kind::Pg, 4, -1}};
  const SelectionSet one = make_selection_set({PickResult::Kind::Cell, 1});
  const auto t1 = change_selection(*snap, nullptr, one, tog, &why);
  CHECK(t1 && t1->cells.empty() && t1->metal.size() == 1);
  CHECK(*change_selection(*snap, nullptr, *t1, tog, &why) == one);

  // Totals, and objects that are gone.
  SelectionSet some;
  some.cells = {1, 2, 3};
  some.nets = {4};
  const SelectionTotals t = selection_totals(*snap, nullptr, some);
  double area = 0;
  for (Id i : some.cells) area += static_cast<double>(snap->cell(i).bbox().area());
  CHECK(t.std_cells + t.macros == 3 && t.std_area + t.macro_area == area && t.nets == 1 && t.net_pins == snap->net_pins(4).size());
  const auto set = std::make_shared<const SelectionSet>(some);
  CHECK(drop_removed(*snap, set) == set);
  Design e = d;
  e.remove_cell(2);
  const auto left = drop_removed(*snap_of(e), set);
  CHECK(left->cells == (std::vector<Id>{1, 3}) && left->nets == some.nets);
}

// The highlight of many objects stays within its limits and says what is missing.
void test_selection_highlight() {
  Design d = small(3000);
  FlowEngines eng;
  global_route_design(d, eng, RouteMode::Full, nullptr);
  const auto routes = eng.router.shapes(d);
  auto sc = build_scene(snap_of(d), {});
  SelectionSet set;
  for (Id i = 0; i < static_cast<Id>(d.num_cells()); ++i) set.cells.push_back(i);
  for (Id i = 0; i < static_cast<Id>(d.num_nets()); ++i) set.nets.push_back(i);
  const Rect die = sc->die;
  auto h = build_highlight(*sc, routes.get(), nullptr, set, die);
  CHECK(h.rects.size() == set.cells.size() && !h.cells_in_window && !h.image && h.wires.size() == routes->num_wires());
  CHECK(h.nets_without_wires == 0 && h.nets_without_lines == 0);
  HighlightLimits lim;
  lim.cells = 500;
  lim.wires = 1000;
  h = build_highlight(*sc, routes.get(), nullptr, set, die, lim);
  CHECK(h.cells_in_window && !h.rects_complete && h.rects.empty() && h.image);
  double area = 0, sum = 0;
  for (Id i : set.cells) area += static_cast<double>(d.cell(i).bbox().overlap_area(die));
  for (float v : h.image->values) sum += v;
  sum *= static_cast<double>(die.width()) / h.image->w * static_cast<double>(die.height()) / h.image->h;
  CHECK(std::abs(sum / area - 1) < 0.01);
  CHECK(h.wires.size() <= 1000 && h.nets_without_wires > 0);
  // Close up: the cells there, one by one.
  const Rect near{die.xlo, die.ylo, die.xlo + die.width() / 6, die.ylo + die.height() / 6};
  h = build_highlight(*sc, routes.get(), nullptr, set, near, lim, h.image);
  std::size_t n = 0;
  for (Id i : set.cells) n += d.cell(i).bbox().overlaps(near);
  CHECK(h.rects_complete && h.rects.size() == n && n > 0);
  // Not routed: fly lines, at most as many as allowed.
  lim.lines = 300;
  h = build_highlight(*sc, nullptr, nullptr, set, die, lim);
  CHECK(h.wires.empty() && !h.lines.empty() && h.lines.size() <= 300 && h.nets_without_lines > 0);
}

// Requests build on each other in order; nothing blocks; cancel drops them.
void test_selection_worker() {
  Design d = small(20000);
  auto snap = snap_of(d);
  SelectionWorker w;
  const auto wait = [&](std::size_t n) {
    std::vector<SelectionWorker::Reply> all;
    for (int k = 0; k < 5000 && all.size() < n; ++k) {
      for (auto& r : w.take_replies()) all.push_back(std::move(r));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return all;
  };
  using Op = SelectionRequest::Op;
  const auto req = [](Op op, std::string name) {
    SelectionRequest r;
    r.op = op;
    r.names = {std::move(name)};
    return r;
  };
  const auto a = w.change(req(Op::Replace, "u1*"), nullptr, snap, nullptr);
  w.change(req(Op::Add, "nope"), nullptr, snap, nullptr);
  const auto b = w.change(req(Op::Remove, "u10*"), nullptr, snap, nullptr);
  CHECK(w.busy());
  const auto r = wait(3);
  CHECK(r.size() == 3 && r[0].ticket == a && r[2].ticket == b);
  if (r.size() == 3) {
    CHECK(r[0].ok && !r[1].ok && !r[1].set && r[2].ok);
    CHECK(r[2].set->size() < r[0].set->size() && !r[2].set->empty());
    CHECK(r[2].totals.std_cells + r[2].totals.macros == r[2].set->size());
  }
  CHECK(!w.busy());
  w.change(req(Op::Replace, "u*"), nullptr, snap, nullptr);
  w.cancel();
  CHECK(!w.busy());
  const auto c = w.change(req(Op::Replace, "u2*"), nullptr, snap, nullptr);
  const auto r2 = wait(1);
  CHECK(r2.size() == 1 && r2[0].ticket == c && r2[0].ok);
  auto sc = build_scene(snap, {});
  if (!r2.empty()) w.request_view(r2[0].set, sc, nullptr, nullptr, sc->die);
  std::shared_ptr<const SelectionWorker::View> v;
  for (int k = 0; k < 5000 && !v; ++k, std::this_thread::sleep_for(std::chrono::milliseconds(1))) v = w.take_view();
  CHECK(v && v->set == r2[0].set && v->alive == v->set && v->highlight.rects.size() == v->set->size());
}

struct StubView : ViewApi {
  std::map<std::string, int> layers;
  bool quit = false;
  void zoom_fit() override {}
  void zoom_to(const Rect&) override {}
  double zoom_factor = 1.0;
  int backs = 0;
  void zoom_by(double f) override { zoom_factor *= f; }
  bool zoom_back() override { return ++backs <= 1; }
  bool set_layer(std::string_view n, int v, int, std::string* why) override {
    if (n != "macros") {
      *why = "no layer";
      return false;
    }
    layers[std::string(n)] = v;
    return true;
  }
  std::string layer_list() const override { return "macros"; }
  bool select_cell(std::string_view, bool, std::string*) override { return true; }
  bool select_net(std::string_view, bool, std::string*) override { return true; }
  void clear_selection() override {}
  bool set_heatmap(std::string_view, std::string*) override { return true; }
  std::string heatmap_list() const override { return ""; }
  bool screenshot(const std::string&, std::string*) override { return true; }
  void request_quit() override { quit = true; }
  bool view_settled() const override { return true; }
  std::string stats() const override { return "stats"; }
};

void test_commands() {
  CHECK((split_command_line("open \"a b\" x=1") == std::vector<std::string>{"open", "a b", "x=1"}));
  Session s;
  s.adopt(small(2000, SyntheticOptions::Placement::Unplaced));
  StubView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  CHECK(reg.run(ctx, "layer macros off").ok);
  CHECK(v.layers["macros"] == 0);
  CHECK(reg.run(ctx, "zoom in").ok && v.zoom_factor == 2.0);
  CHECK(reg.run(ctx, "zoom out 4").ok && v.zoom_factor == 0.5);
  CHECK(!reg.run(ctx, "zoom in x").ok);
  CHECK(reg.run(ctx, "zoom back").ok);
  CHECK(!reg.run(ctx, "zoom back").ok);  // stack empty
  CHECK(reg.run(ctx, "zoom fit").ok);
  CHECK(!reg.run(ctx, "layer nope off").ok);
  CHECK(!reg.run(ctx, "bogus").ok);
  CHECK(reg.run(ctx, "# comment").ok);
  CHECK(!reg.run(ctx, "run density=abc").ok);
  CHECK(reg.run(ctx, "move u7 1.0 2.0").ok);
  CHECK(s.snapshot()->cell(s.snapshot()->find_cell("u7")).loc == (Point{2000, 4000}));
  CHECK(reg.run(ctx, "undo").ok);
  CHECK(reg.run(ctx, "place iters=100").ok);
  CHECK(s.busy());
  const CommandResult r = reg.run(ctx, "move u7 1 2");
  CHECK(!r.ok && r.text.find("not available while") != std::string::npos);
  CHECK(reg.run(ctx, "layer macros on").ok);  // view commands still work
  CommandResult w = reg.run(ctx, "wait");
  CHECK(w.ok && w.wait_until);
  while (!w.wait_until()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  s.poll();
  CHECK(!s.busy());
  CHECK(reg.run(ctx, "help").text.find("screenshot") != std::string::npos);
  CHECK(reg.complete("sc").size() == 1);
  CHECK(reg.run(ctx, "quit").ok && v.quit);
}

/// Runs a script to the end the way the batch mode does.
void run_script(ScriptRunner& sr, CommandContext& ctx, const CommandRegistry& reg, std::vector<std::string>* seen = nullptr) {
  for (int k = 0; k < 20000; ++k) {
    sr.step(ctx, reg, [&](const std::string& line, const CommandResult&) {
      if (seen) seen->push_back(line);
    });
    if (sr.failed()) return;
    if (sr.idle() && !ctx.session.busy()) {
      sr.step(ctx, reg);
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  CHECK(false);  // did not finish
}

// 'region set' holds for every step until it is cleared.
void test_region_commands() {
  Session s;
  StubView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  CHECK(!reg.run(ctx, "region set 0,0,10,10").ok);  // no design
  s.adopt(small(3000));
  const double u = s.snapshot()->dbu_per_micron();
  const Rect die = s.tech()->die;
  CHECK(reg.run(ctx, "region").text.find("no region") != std::string::npos);
  for (const char* bad : {"region set", "region set 1,2,3", "region set 5,5,5,9", "region set -9,-9,-5,-5", "region up", "region set nan,0,1,1"})
    CHECK(!reg.run(ctx, bad).ok && !s.region());
  CHECK(reg.run(ctx, "region set 10 10 30 30").ok);
  const Rect a{static_cast<Dbu>(10 * u), static_cast<Dbu>(10 * u), static_cast<Dbu>(30 * u), static_cast<Dbu>(30 * u)};
  CHECK(s.region() && *s.region() == a);
  CHECK(reg.run(ctx, "region").text.find("10,10,30,30") != std::string::npos);

  // What works on the whole design is refused, not run elsewhere.
  for (const char* whole : {"flow", "global_route mode=full", "global_route pattern"}) CHECK(!reg.run(ctx, whole).ok);

  const auto before = s.snapshot();
  const auto only_inside = [&](const DesignSnapshot& now, const Rect& r) {
    std::size_t moved = 0;
    for (Id i = 0; i < static_cast<Id>(now.num_cells()); ++i) {
      if (now.cell(i).loc == before->cell(i).loc) continue;
      ++moved;
      for (const Rect& b : {now.cell(i).bbox(), before->cell(i).bbox()})
        CHECK(b.xlo >= r.xlo && b.ylo >= r.ylo && b.xhi <= r.xhi && b.yhi <= r.yhi);
    }
    return moved;
  };
  ScriptRunner sr;
  sr.add({"place density=0.95", "legalize", "global_route"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed());
  CHECK(s.last_region_place() && s.last_region_place()->area == a && s.last_region_place()->restored.empty());
  CHECK(!s.last_placement());  // the whole design was not placed
  CHECK(s.last_legalize() && s.last_legalize()->legal);
  CHECK(s.last_route() && s.last_route()->incremental && s.routes());
  CHECK(only_inside(*s.snapshot(), a) > 0);
  CHECK(reg.run(ctx, "results").text.find("placement in region 10,10,30,30") != std::string::npos);

  // One step elsewhere, one on the whole design; the region stays.
  sr.push("global_place region=0,0,8,8 density=0.95");
  run_script(sr, ctx, reg);
  CHECK(s.last_region_place()->legalize.legalized == 0 && s.last_region_place()->area.xhi == static_cast<Dbu>(8 * u));
  sr.push("legalize region=all");
  run_script(sr, ctx, reg);
  CHECK(s.last_legalize()->cells.legalized > 2000 && *s.region() == a);

  // Clipped to the die; gone with 'clear' and with the design.
  CHECK(s.set_region({die.xlo - 100, die.ylo - 100, die.xlo + 500, die.ylo + 500}));
  CHECK(s.region()->xlo == die.xlo && s.region()->ylo == die.ylo);
  CHECK(reg.run(ctx, "region clear").ok && !s.region());
  CHECK(s.set_region(a));
  s.adopt(small(1000));
  CHECK(!s.region());
}

// Each step is its own command; a script runs them in order, each waiting
// for the previous job, with no 'wait' in between.
void test_step_commands() {
  Session s;
  s.adopt(small(3000, SyntheticOptions::Placement::Unplaced));
  StubView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  for (const char* n : {"place", "global_place", "legalize", "global_route", "timing", "qor", "flow", "save", "source"})
    CHECK(reg.find(n) != nullptr);
  CHECK(!reg.run(ctx, "place bogus=1").ok);
  CHECK(!reg.run(ctx, "global_route mode=sideways").ok);
  CHECK(!reg.run(ctx, "legalize region=1,2,3").ok);
  CHECK(!reg.run(ctx, "place density_regions=0,0,10,10").ok);
  CHECK(!reg.run(ctx, "flow density_regions=0,0,10,10,1.5").ok);
  ScriptRunner sr;
  sr.add({"global_place iters=80 density_regions=0,0,10,10,0.5", "legalize padding=1 wirelength=1", "global_route", "timing engine=wire clock=200", "qor"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed());
  CHECK(s.last_placement() && s.last_placement()->iterations > 0);
  CHECK(s.last_legalize() && s.last_legalize()->legal);
  CHECK(s.last_route() && !s.last_route()->incremental && s.last_route()->stats.nets_routed > 0);
  CHECK(s.last_timing() && s.last_timing()->ran && s.last_timing()->clock_period_ps == 200.0);
  // Timing off, and an engine without its files: an error that says what is missing.
  sr = ScriptRunner{};
  sr.add({"timing engine=none"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && s.last_timing() && !s.last_timing()->ran);
  sr = ScriptRunner{};
  sr.add({"timing engine=graph"});
  run_script(sr, ctx, reg);
  CHECK(sr.failed());
  CHECK(!reg.run(ctx, "timing engine=bogus paths=-1").ok);
  // Steps that end at once: no result is lost, and a failure stops the script.
  {
    const auto before = s.last_end()->serial;
    sr = ScriptRunner{};
    for (int i = 0; i < 300; ++i) sr.add({"timing engine=none"});
    run_script(sr, ctx, reg);
    CHECK(!sr.failed() && s.last_end()->serial == before + 300);
    for (int i = 0; i < 100; ++i) {
      sr = ScriptRunner{};
      sr.add({"timing engine=graph", "timing engine=none"});
      run_script(sr, ctx, reg);
      CHECK(sr.failed());
    }
  }
  sr = ScriptRunner{};
  sr.add({"timing engine=wire"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && s.last_timing()->ran);
  CHECK(s.qor() && s.qor()->congestion.routed);
  for (const auto& n : s.qor()->notes) CHECK(n.find("changed after the last global route") == std::string::npos);
  const double wl = s.last_route()->stats.wirelength;
  // The routes to draw: current, then out of date after an edit, then
  // current again; gone after a new placement.
  CHECK(s.routes() && s.routes()->num_wires() > 0 && !s.routes_stale());
  const auto routes0 = s.routes();

  // A small edit, then global_route is incremental (the router kept its routes).
  sr.add({"move u7 30 30", "legalize region=20,20,40,40"});
  run_script(sr, ctx, reg);
  CHECK(s.routes() && s.routes_stale());
  sr.push("global_route");
  run_script(sr, ctx, reg);
  CHECK(!sr.failed());
  CHECK(s.routes() && s.routes() != routes0 && !s.routes_stale());
  CHECK(s.last_route()->incremental);
  CHECK(s.last_route()->stats.wirelength > 0.5 * wl);
  sr.push("global_route mode=full");
  run_script(sr, ctx, reg);
  CHECK(!s.last_route()->incremental);

  // One routing step at a time.
  CHECK(!reg.run(ctx, "global_route sideways").ok);
  CHECK(!reg.run(ctx, "global_route pattern mode=full").ok);
  sr.push("global_route steiner");
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && s.last_route()->stage == RouteStage::Steiner && s.routes());
  sr.push("global_route pattern");
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && !s.routes());  // no layers yet, nothing to draw
  sr.add({"global_route ripup_reroute rrr_iters=5", "global_route layer_assign"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && s.routes() && !s.routes_stale());
  sr.add({"global_route pattern", "global_route"});  // left halfway: a full route
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && !s.last_route()->incremental && !s.last_route()->stage && s.routes());

  // A failing command stops the script; the rest does not run.
  std::vector<std::string> seen;
  sr = ScriptRunner{};
  sr.add({"timing", "move nosuchcell 1 1", "timing"});
  run_script(sr, ctx, reg, &seen);
  CHECK(sr.failed() && sr.error().find("nosuchcell") != std::string::npos);
  CHECK(seen.size() == 2);

  // place route=1 runs placement and then routing in one job.
  sr = ScriptRunner{};
  sr.push("place iters=20");
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && !s.routes());
  sr.push("place iters=60 route=1");
  run_script(sr, ctx, reg);
  CHECK(s.routes() && !s.routes_stale());
  CHECK(!sr.failed() && s.last_route() && !s.last_route()->incremental);

  // source: a command file runs in place, before the next line.
  const auto dir = std::filesystem::temp_directory_path() / ("hermes_gui_test_source_" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  {
    std::ofstream f(dir / "steps.cmd");
    f << "# comment\ntiming \\\n  clock=300\necho done\n";
  }
  const auto lines = read_command_file((dir / "steps.cmd").string());
  CHECK(lines.size() == 3 && lines[1].find("clock=300") != std::string::npos);
  seen.clear();
  sr = ScriptRunner{};
  sr.add({"source \"" + (dir / "steps.cmd").string() + "\"", "echo after"});
  run_script(sr, ctx, reg, &seen);
  CHECK(!sr.failed() && s.last_timing()->clock_period_ps == 300.0);
  CHECK(!seen.empty() && seen.back() == "echo after");
  CHECK((split_commands("place; global_route ;timing") == std::vector<std::string>{"place", "global_route ", "timing"}));
  std::filesystem::remove_all(dir);
}

// Delete by name, region and all; undo; timing and the next route after each.
void test_delete() {
  Session s;
  StubView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  ScriptRunner sr;
  const auto run = [&](std::vector<std::string> lines) {
    sr = ScriptRunner{};
    sr.add(lines);
    run_script(sr, ctx, reg);
    CHECK(!sr.failed());
    if (sr.failed()) std::fprintf(stderr, "  %s: %s\n", lines[0].c_str(), sr.error().c_str());
  };
  CHECK(!reg.run(ctx, "delete routes all").ok);  // no design
  s.adopt(small(3000));
  const std::size_t cells = s.snapshot()->num_cells(), nets = s.snapshot()->num_nets();
  const auto live_cells = [&] {
    std::size_t k = 0;
    for (Id i = 0; i < static_cast<Id>(s.snapshot()->num_cells()); ++i) k += !s.snapshot()->cell(i).removed;
    return k;
  };
  const auto live_nets = [&] {
    std::size_t k = 0;
    for (Id i = 0; i < static_cast<Id>(s.snapshot()->num_nets()); ++i) k += !s.snapshot()->net(i).removed;
    return k;
  };
  const auto wires = [&] {  // of all nets, to compare
    std::vector<std::vector<int>> w;
    if (s.routes())
      for (Id n = 0; n < static_cast<Id>(nets); ++n) {
        auto& x = w.emplace_back();
        for (const auto& q : s.routes()->wires(n)) x.insert(x.end(), {q.x, q.y, q.length, q.layer});
      }
    return w;
  };
  const auto demand = [&] { return s.usage() ? s.usage()->demand : std::vector<std::vector<float>>{}; };
  const auto capacity = [&] { return s.usage() ? s.usage()->capacity : std::vector<std::vector<float>>{}; };

  // Nothing is deleted without saying what.
  for (const char* bad : {"delete", "delete all", "delete routes", "delete insts", "delete cows all", "delete routes nosuchnet", "delete insts u7 nosuchcell",
                          "delete nets region=1,2,3", "delete insts all u7", "delete insts region=0,0,9,9 u7", "delete insts fixed=yes", "delete insts u7 fixed=maybe"})
    CHECK(!reg.run(ctx, bad).ok && !s.busy());
  CHECK(live_cells() == cells && live_nets() == nets && s.undo_depth() == 0);
  run({"delete routes all"});  // there are none
  CHECK(s.undo_depth() == 0);

  run({"global_route", "timing engine=wire"});
  const auto w0 = wires();
  const auto d0 = demand(), c0 = capacity();
  const double wns0 = s.last_timing()->wns_ps;
  Id net = 0;
  while (w0[static_cast<std::size_t>(net)].size() < 12) ++net;
  const std::string name(s.snapshot()->net_name(net));

  // One net's wires.
  run({"delete routes " + name, "timing"});
  CHECK(s.routes() && s.routes()->wires(net).empty() && s.undo_depth() == 1);
  CHECK(live_nets() == nets && demand() != d0);
  auto w1 = wires();
  w1[static_cast<std::size_t>(net)] = w0[static_cast<std::size_t>(net)];
  CHECK(w1 == w0);
  run({"undo", "timing"});
  CHECK(wires() == w0 && demand() == d0 && capacity() == c0 && !s.routes_stale() && s.last_timing()->wns_ps == wns0);
  run({"delete route " + name, "global_route"});  // only that net
  CHECK(s.last_route()->incremental && s.last_route()->stats.nets_routed == 1 && !s.routes()->wires(net).empty());
  run({"undo"});  // the old wires, also after the reroute (which may have changed layers of other nets)
  CHECK(wires()[static_cast<std::size_t>(net)] == w0[static_cast<std::size_t>(net)]);
  run({"global_route mode=full"});
  CHECK(wires() == w0 && demand() == d0);  // no trace of all that

  // Those that touch an area, all, and a full route in between.
  run({"delete routes region=10,10,20,20"});
  const double u = s.snapshot()->dbu_per_micron();
  const Point o{s.routes()->grid().region().xlo, s.routes()->grid().region().ylo};
  std::size_t gone = 0;
  for (Id n = 0; n < static_cast<Id>(nets); ++n) {
    gone += s.routes()->wires(n).empty() && !w0[static_cast<std::size_t>(n)].empty();
    for (const auto& q : s.routes()->wires(n))
      CHECK(static_cast<double>(q.x1() + o.x) < 10 * u || static_cast<double>(q.x + o.x) > 20 * u || static_cast<double>(q.y1() + o.y) < 10 * u || static_cast<double>(q.y + o.y) > 20 * u);
  }
  CHECK(gone > 0 && gone < nets);
  run({"undo", "delete routes all"});
  CHECK(!s.routes() && !s.usage() && live_cells() == cells);
  run({"timing", "qor", "undo"});
  CHECK(wires() == w0 && demand() == d0 && !s.routes_stale());
  run({"delete routes all", "global_route"});
  CHECK(!s.last_route()->incremental && s.routes());
  const auto w2 = wires();
  run({"undo"});  // routed anew: nothing to put back
  CHECK(wires() == w2 && s.undo_depth() == 0);

  // Cells: the nets stay, and get wires without them.
  const Id cell = s.snapshot()->find_cell("u7");
  run({"delete insts u7 u8"});
  CHECK(live_cells() == cells - 2 && live_nets() == nets && s.snapshot()->find_cell("u7") == kInvalidId && s.routes_stale());
  run({"timing", "incremental_place", "global_route", "timing"});
  CHECK(s.last_route()->incremental && s.last_route()->stats.nets_routed < 50 && s.undo_depth() == 0);  // placing ends the history
  run({"delete insts u9", "global_route", "undo"});
  CHECK(live_cells() == cells - 2 && s.snapshot()->find_cell("u9") != kInvalidId);
  run({"global_route"});
  CHECK(!s.routes_stale() && s.snapshot()->cell(cell).removed);
  const auto w3 = wires();
  run({"delete insts region=10,10,20,20", "undo", "delete insts all fixed=yes"});
  CHECK(live_cells() == 0 && live_nets() == nets);
  run({"timing", "qor", "undo"});
  CHECK(live_cells() == cells - 2 && wires() == w3 && !s.routes_stale());

  // Nets: the cells stay; the routes of the others still fit.
  run({"delete nets " + name});
  CHECK(live_nets() == nets - 1 && live_cells() == cells - 2 && s.routes()->wires(net).empty() && !s.routes_stale());
  run({"timing", "global_route", "undo"});
  CHECK(live_nets() == nets && !s.routes()->wires(net).empty());
  run({"delete nets region=10,10,30,30", "global_route", "delete nets all", "timing", "qor"});
  CHECK(live_nets() == 0 && !s.routes() && s.undo_depth() == 2);
  run({"undo", "undo"});
  CHECK(live_nets() == nets && s.routes());

  // Fixed cells stay unless asked for.
  std::vector<Id> fixed;
  for (Id i = 0; i < static_cast<Id>(s.snapshot()->num_cells()); ++i)
    if (!s.snapshot()->cell(i).removed && s.snapshot()->cell(i).fixed) fixed.push_back(i);
  CHECK(!fixed.empty());
  const std::size_t live = live_cells();
  const std::string f0(s.snapshot()->cell_name(fixed[0]));
  run({"delete insts " + f0});
  CHECK(live_cells() == live && s.undo_depth() == 0);
  run({"delete insts u20 " + f0});
  CHECK(live_cells() == live - 1 && s.undo_what() == "delete insts" && s.snapshot()->find_cell(f0) != kInvalidId);
  run({"undo", "delete insts all"});
  CHECK(live_cells() == fixed.size());
  run({"undo", "delete insts " + f0 + " fixed=yes"});
  CHECK(live_cells() == live - 1 && s.snapshot()->find_cell(f0) == kInvalidId);
  run({"undo", "delete insts fixed=1 all"});
  CHECK(live_cells() == 0);
  run({"undo"});
  CHECK(live_cells() == live && s.snapshot()->cell(fixed[0]).fixed && s.undo_what().empty());

  // The undo button is an option that can change at any time.
  CHECK(!s.config().of<GuiOptions>().undo_button);
  run({"set gui.user.undo_button true"});
  CHECK(s.config().of<GuiOptions>().undo_button);

  // Moves and deletes undo in turn; a new design forgets them.
  const Id u12 = s.snapshot()->find_cell("u12");
  const Point at = s.snapshot()->cell(u12).loc;
  run({"move u12 3 3", "delete insts u12", "undo"});
  CHECK(s.snapshot()->cell(u12).loc == (Point{static_cast<Dbu>(3 * u), static_cast<Dbu>(3 * u)}));
  run({"undo"});
  CHECK(s.snapshot()->cell(u12).loc == at && s.undo_depth() == 0);
  run({"delete nets " + name, "delete insts u12"});
  s.adopt(small(300));
  CHECK(s.undo_depth() == 0 && !reg.run(ctx, "undo").ok);
  run({"delete insts u1"});  // left open when the session ends
}

// The status of wires: shown and set by name and region; delete, place and
// global_route leave fixed wires.
// The last of as many routing layers as hermes takes: its switch, its style and
// its wires.
void test_most_layers() {
  LayerStack st;
  for (int i = 0; i < kMaxRoutingLayers; ++i) {
    LayerInfo l;
    l.name = "M" + std::to_string(i + 1);
    l.dir = i % 2 ? LayerDir::Vertical : LayerDir::Horizontal;
    st.layers.push_back(l);
  }
  LayerSet ls;
  ls.set_metals(st);
  const int top = ls.find("M" + std::to_string(kMaxRoutingLayers));
  CHECK(ls.size() == LayerSet::kMaxLayers && top == LayerSet::kMaxLayers - 1 && ls.visible_metals().none());
  ls[top].visible = true;
  CHECK(ls.visible_mask()[static_cast<std::size_t>(top)] && ls.visible_metals().count() == 1 && ls.visible_metals()[kMaxRoutingLayers - 1]);
  const std::uint32_t w = style::make_wire(top, 140.0, true);
  CHECK(style::layer_of(w) == top && style::width_of(w) == 140.0 && style::is_ndr(w) && (w & (style::kMarker | style::kFixed | style::kUnplaced)) == 0);
}

/// A view where a wire was clicked.
struct ClickView : StubView {
  std::optional<std::pair<Id, std::uint32_t>> wire;
  std::optional<std::pair<Id, std::uint32_t>> clicked() const override { return wire; }
};

// Made at load, by command, and not at all.
void test_generate_vias() {
  const auto dir = std::filesystem::temp_directory_path() / ("hermes_gui_vias_" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  const std::string path = (dir / "t.hdb").string();
  {
    Design d = small(300);
    RoutingLayer a, b;
    a.name = "A", b.name = "B", b.dir = LayerDir::Vertical;
    a.width = b.width = 100;
    d.set_routing_layers({a, b});
    auto types = std::make_shared<ViaTypes>();
    CutLayer c{"V1", 0, 1, 6.0, {}};
    c.rules.width = 100;
    c.rules.spacings.push_back({.spacing = 120});
    c.rules.enclosures.push_back({.a = 20});
    types->set_cut_layers({c});
    d.set_via_types(types);
    io::save_design(d, path);
  }
  Session s;
  ClickView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  const auto run = [&](std::vector<std::string> lines) {
    ScriptRunner sr;
    sr.add(lines);
    run_script(sr, ctx, reg);
    return !sr.failed();
  };
  log::set_level("", log::Level::Info);
  const auto count = [&] { return s.tech()->via_types->size(); };
  Config off = s.config();
  off.set("via.user.generate_at_load", "false", "test");
  s.set_config(off);
  CHECK(s.open(path));
  s.wait();
  CHECK(count() == 0);
  const auto before = s.tech();
  CHECK(run({"generate_vias V1 max_cuts=1"}) && count() == 4 && before->via_types->size() == 0);
  CHECK(run({"generate_vias"}) && count() == 12);  // 1x1, 2x1 and 1x2, two ways on both layers
  bool told = false;
  for (const LogLine& l : s.log_lines()) told |= l.text.starts_with("8 via types made now, 4 made before");
  CHECK(told);
  for (const char* bad : {"generate_vias V2", "generate_vias class=X", "generate_vias max_cuts=0", "generate_vias grid=3"}) CHECK(!run({bad}));
  CHECK(count() == 12);
  off.set("via.user.generate_at_load", "true", "test");
  s.set_config(off);
  CHECK(s.open(path));
  s.wait();
  CHECK(count() == 12);
  std::filesystem::remove_all(dir);
}

// Vias of the router: cuts and metal of their type, whatever the Wires switch says.
void test_via_shapes() {
  Design d = small(2000);
  RoutingLayer a, b, c;
  a.name = "A", b.name = "B", c.name = "C";
  b.dir = LayerDir::Vertical;
  a.width = b.width = c.width = 20;
  a.pitch = b.pitch = c.pitch = 40;
  d.set_routing_layers({a, b, c});
  auto types = std::make_shared<ViaTypes>();
  types->set_cut_layers({{"V1", 0, 1, -1, {}}, {"V2", 1, 2, -1, {}}});
  types->add({.name = "low", .source = ViaSource::Lef, .is_default = true, .cut_layer = 0, .cuts = {{-10, -10, 10, 10}}, .pads = {{0, {-15, -10, 15, 10}}, {1, {-10, -18, 10, 18}}}});
  types->add({.name = "high", .source = ViaSource::Lef, .is_default = true, .cut_layer = 1, .cuts = {{-12, -12, 12, 12}}, .pads = {{1, {-12, -19, 12, 19}}, {2, {-16, -12, 16, 12}}}});
  d.set_via_types(types);
  auto sc = build_scene(snap_of(d));
  DetailOptions o;
  o.window = {d.die().xlo - 1000, d.die().ylo - 1000, d.die().xhi + 1000, d.die().yhi + 1000};  // some pins stick out of the die
  o.pins = o.wires = false;  // the Wires switch is off
  o.routes = route(d);
  o.via_types = d.via_types();
  const RouteShapes& R = *o.routes;
  std::size_t n[2] = {0, 0}, stacks = 0;
  for (Id i = 0; i < static_cast<Id>(R.num_nets()); ++i)
    for (const RouteShapes::Via& v : R.vias(i)) {
      ++stacks;
      for (std::size_t l = v.lo; l < v.hi; ++l) {
        ++n[l];
        CHECK(R.via_type(v, l) == static_cast<std::int32_t>(l));
      }
    }
  CHECK(R.stack().source == "lef" && n[0] > 0 && n[1] > 0);
  // Too small to see: a dot per stack.
  auto det = build_detail(*sc, o);
  CHECK(det->wires.empty() && det->num_vias == n[0] + n[1] && det->vias.size() == stacks);
  const auto count = [&](int layer) { return static_cast<std::size_t>(std::ranges::count_if(det->vias, [&](const Instance& i) { return style::layer_of(i.style) == layer && !(i.style & style::kMarker); })); };
  const int m = LayerSet::kFirstMetal;
  o.via_shapes.set();
  det = build_detail(*sc, o);
  CHECK(det->num_vias == n[0] + n[1] && det->vias.size() == 3 * (n[0] + n[1]) && det->via_nets.size() == det->vias.size());
  CHECK(count(m) == n[0] && count(m + 1) == n[0] + n[1] && count(m + 2) == n[1] && count(LayerSet::kVias) == n[0] + n[1]);
  CHECK(style::layer_of(det->vias.back().style) == LayerSet::kVias && det->vias[0].x1 - det->vias[0].x0 == 30 && det->vias[0].y1 - det->vias[0].y0 == 20);
  // A click on one gives its net.
  LayerSet ls;
  ls.set_metals(R.stack());
  ls[LayerSet::kVias].visible = true;
  ls[LayerSet::kWires].visible = ls[LayerSet::kStdCells].visible = ls[LayerSet::kPins].visible = false;
  const Instance& top = det->vias.back();
  const PickContext ctx{sc.get(), det.get(), &ls, 0.1, 4.0, nullptr};
  const PickResult r = pick(ctx, {static_cast<Dbu>(top.x0) + 12 + d.die().xlo, static_cast<Dbu>(top.y0) + 12 + d.die().ylo});
  CHECK(r.kind == PickResult::Kind::Net && r.id == det->via_nets.back());
  // Only the top layer on: its vias, whole. No layer on: all.
  o.layer_mask.reset().set(static_cast<std::size_t>(m + 2));
  det = build_detail(*sc, o);
  CHECK(det->num_vias == n[1] && count(m) == 0 && count(m + 1) == n[1] && count(m + 2) == n[1]);
  o.layer_mask.reset();
  CHECK(build_detail(*sc, o)->num_vias == n[0] + n[1]);
  // Cuts are shown from 2 pixels on.
  TechInfo t;
  t.stack = R.stack();
  set_via_types(t, d);
  CHECK(t.cut_size == (std::vector<Dbu>{20, 24, 0}) && visible_cuts(t, 0.09).to_ulong() == 2 && visible_cuts(t, 0.1).to_ulong() == 3 && visible_cuts(t, 0.01).none());
}

void test_wire_status() {
  Session s;
  ClickView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  const auto run = [&](std::vector<std::string> lines) {
    ScriptRunner sr;
    sr.add(lines);
    run_script(sr, ctx, reg);
    CHECK(!sr.failed());
    if (sr.failed()) std::fprintf(stderr, "  %s: %s\n", lines[0].c_str(), sr.error().c_str());
  };
  log::set_level("", log::Level::Info);
  s.adopt(small(2000));
  const auto wires = [&](Id n) {
    std::vector<int> x;
    if (s.routes())
      for (const auto& q : s.routes()->wires(n)) x.insert(x.end(), {q.x, q.y, q.length, q.layer});
    return x;
  };
  const auto last = [&] {
    const auto l = s.log_lines();
    const auto it = std::find_if(l.rbegin(), l.rend(), [](const LogLine& x) { return x.channel == "cmd"; });
    return it == l.rend() ? std::string() : it->text;
  };
  const auto is = [&](Id n, WireStatus want) {  // all of them
    const auto c = s.wire_status(n);
    if (c.empty()) return false;
    for (const WireStatusInfo& i : wire_statuses())
      if (i.status != want && c.wires[static_cast<std::size_t>(i.status)] + c.vias[static_cast<std::size_t>(i.status)] > 0) return false;
    return true;
  };
  run({"wire_status"});
  CHECK(s.wire_status(0).empty());
  run({"global_route"});
  Id a = 0;
  while (wires(a).size() < 12) ++a;
  Id b = a + 1;
  while (wires(b).size() < 12) ++b;
  const std::string A(s.snapshot()->net_name(a)), B(s.snapshot()->net_name(b));
  CHECK(is(a, WireStatus::Global));
  for (const char* bad : {"wire_status fixed", "wire_status nosuchnet", "wire_status fixed nosuchnet", "wire_status fixed all n1", "wire_status fixed region=1,2"})
    CHECK(!reg.run(ctx, bad).ok && !s.busy());
  const auto before = s.routes();
  run({"wire_status fixed " + A});
  CHECK(is(a, WireStatus::Fixed) && is(b, WireStatus::Global) && s.routes() == before && !s.routes_stale());
  run({"wire_status " + A});
  CHECK(last().find("fixed") != std::string::npos);
  const auto w = wires(a);
  const auto starts = [&](Id n) {
    const auto x = wires(n);
    return x.size() >= w.size() && std::equal(w.begin(), w.end(), x.begin());
  };

  // Deleting.
  run({"delete routes " + A});
  CHECK(wires(a) == w && s.undo_depth() == 0 && last().find("fixed=yes") != std::string::npos);
  run({"delete nets " + A + "," + B});
  CHECK(!s.snapshot()->net(a).removed && s.snapshot()->net(b).removed && wires(a) == w);
  run({"undo", "delete routes all"});
  CHECK(wires(a) == w && wires(b).empty() && is(a, WireStatus::Fixed) && !s.usage());
  run({"global_route"});
  CHECK(!s.last_route()->incremental && wires(a) == w && !wires(b).empty() && s.last_route()->kept.nets == 1 && s.last_route()->kept.open == 0);
  run({"delete routes fixed=yes " + A});
  CHECK(wires(a).empty() && s.wire_status(a).empty());
  run({"undo"});
  CHECK(wires(a) == w && is(a, WireStatus::Fixed));
  run({"delete routes all fixed=yes"});
  CHECK(!s.routes());
  run({"undo", "delete nets all fixed=yes", "undo"});
  CHECK(wires(a) == w && is(a, WireStatus::Fixed));
  run({"delete insts all fixed=yes"});  // the nets have no pins now
  CHECK(wires(a) == w && wires(b).empty());
  run({"undo"});

  // Placement moves the cells away; the wires stay, also on screen.
  run({"place"});
  CHECK(wires(a) == w && wires(b).empty() && is(a, WireStatus::Fixed) && !s.usage());
  run({"timing engine=wire", "global_route", "timing"});
  CHECK(starts(a) && wires(a).size() > w.size() && !wires(b).empty() && s.last_route()->kept.open == 0);  // joined to the pins
  run({"wire_status global " + A});
  CHECK(s.routes_stale() && is(a, WireStatus::Global));
  run({"global_route"});
  CHECK(!s.routes_stale() && wires(a) != w && s.last_route()->kept.nets == 0);
  run({"wire_status fixed region=5,5,15,15", "wire_status"});
  CHECK(last().find(" fixed ") != std::string::npos);
  run({"wire_status fixed all", "delete routes all"});
  CHECK(!wires(a).empty() && !wires(b).empty());
  log::set_level("", log::Level::Warn);

  // One wire, as after a click, and those in an area.
  log::set_level("", log::Level::Info);
  run({"wire_status global all", "global_route mode=full"});
  CHECK(s.wire_status(a).text(WireStatus::Fixed).empty() && !reg.run(ctx, "wire_status fixed clicked").ok);
  v.wire = {a, 2};
  run({"wire_status fixed clicked"});
  CHECK(s.wire_status(a).wires[2] == 1 && s.wire_status(a).vias[2] == 0 && s.wire_status(a, 2) == WireStatus::Fixed && s.wire_status(a, 1) == WireStatus::Global);
  CHECK(last().starts_with("1 wire and 0 vias of 1 net now fixed") && is(b, WireStatus::Global));
  const auto all = wires(a);
  const std::vector<int> third(all.begin() + 8, all.begin() + 12);
  run({"delete routes all"});
  CHECK(wires(a) == third && wires(b).empty() && is(a, WireStatus::Fixed));
  run({"undo"});
  CHECK(wires(a) == all);
  run({"place", "global_route"});
  CHECK(std::equal(third.begin(), third.end(), wires(a).begin()) && wires(a).size() > 4 && s.wire_status(a, 0) == WireStatus::Fixed && s.last_route()->kept.open == 0);
  run({"wire_status global clicked", "wire_status global all", "global_route"});
  CHECK(is(a, WireStatus::Global));
  run({"wire_status fixed region=5,5,15,15"});
  std::size_t part = 0;
  for (Id n = 0; n < static_cast<Id>(s.snapshot()->num_nets()); ++n)
    if (const auto c = s.wire_status(n); !c.empty()) part += c.wires[2] > 0 && c.wires[0] > 0;
  CHECK(part > 0);  // only the wires there, not their nets

  // Saved and loaded again: fixed and detailed wires are there, and stay in the next route.
  run({"wire_status global all", "global_route", "wire_status detailed all", "wire_status fixed " + A});
  const auto kept = wires(a), detailed = wires(b);
  const std::string file = (std::filesystem::temp_directory_path() / "hermes_test_status.hdb").string();
  run({"save " + file, "open " + file});
  CHECK(wires(a) == kept && wires(b) == detailed && is(a, WireStatus::Fixed) && is(b, WireStatus::Detailed) && !s.usage());
  run({"global_route"});
  CHECK(wires(a) == kept && wires(b) == detailed && is(b, WireStatus::Detailed) && s.last_route()->detailed_lost == 0 && s.last_route()->detailed > 1000);
  run({"wire_status global " + B, "global_route"});  // replaced on request
  CHECK(is(b, WireStatus::Global) && wires(a) == kept);
  run({"set gr.user.keep_detailed false", "global_route"});
  CHECK(wires(a) == kept && s.last_route()->detailed == 0 && s.last_route()->detailed_lost > 1000);
  run({"wire_status global all", "set gr.user.keep_detailed true", "global_route", "save " + file, "open " + file});
  CHECK(!s.routes());  // global wires are not saved, unless asked for
  run({"global_route", "wire_status fixed " + A, "save " + file + " hdb.global_wires=true", "open " + file});
  CHECK(!wires(b).empty() && is(b, WireStatus::Global) && is(a, WireStatus::Fixed));
  // A net with one fixed wire: its global ones are left out.
  run({"wire_status global all", "global_route mode=full", "wire_status fixed clicked"});
  const auto before_save = wires(a);
  CHECK(before_save.size() >= 12);
  if (before_save.size() < 12) return;
  const std::vector<int> one(before_save.begin() + 8, before_save.begin() + 12);
  run({"save " + file, "open " + file});
  CHECK(wires(a) == one && wires(b).empty() && is(a, WireStatus::Fixed));
  run({"global_route", "wire_status fixed " + A});
  // Vias are counted as global_route does.
  std::size_t cuts = 0;
  for (Id n = 0; n < static_cast<Id>(s.snapshot()->num_nets()); ++n)
    for (std::size_t k : s.wire_status(n).vias) cuts += k;
  CHECK(cuts == s.last_route()->stats.vias);
  const auto fixed = wires(a);
  run({"place", "global_route"});
  CHECK(std::equal(fixed.begin(), fixed.end(), wires(a).begin()) && s.last_route()->kept.open == 0);
  std::filesystem::remove(file);
  log::set_level("", log::Level::Warn);
}

// Routing on its own: a placed design straight from a file routes without a
// placement step.
void test_route_standalone() {
  Session s;
  s.adopt(small(2000, SyntheticOptions::Placement::Ordered));
  StubView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  ScriptRunner sr;
  sr.add({"global_route", "timing"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed());
  CHECK(!s.last_placement());
  CHECK(s.last_route() && s.last_route()->stats.nets_routed > 0);
}

// The overflow view: the QoR report's numbers for one layer, sums within a
// direction, never across directions; and routes bring their usage along.
void test_overflow_view() {
  Session s;
  s.adopt(small(3000, SyntheticOptions::Placement::Ordered));
  CHECK(!s.usage());
  StubView v;
  CommandContext ctx{s, v};
  CommandRegistry reg;
  ScriptRunner sr;
  sr.add({"global_route", "qor"});
  run_script(sr, ctx, reg);
  CHECK(!sr.failed() && s.qor());
  const auto u = s.usage();
  CHECK(u != nullptr);
  if (!u || !s.qor()) return;
  // Less room, so that something overflows.
  RouteUsage3D t = *u;
  for (auto& c : t.capacity)
    for (std::size_t k = 0; k < c.size(); ++k) c[k] *= k % 3 ? 0.2f : 1.0f;
  Design d = small(3000, SyntheticOptions::Placement::Ordered);
  const QorReport q = compute_qor(d, {}, &t);
  CHECK(q.congestion.total_overflow > 0);
  const int L = t.num_layers();
  for (int l = 0; l < L; ++l) {
    const ScalarImage img = overflow_image(t, LayerMask().set(static_cast<std::size_t>(l)));
    double over = 0;
    for (const float x : img.values) over += x > 0 ? x : 0;
    CHECK(std::abs(over - q.congestion.layers[static_cast<std::size_t>(l)].overflow) <= 1e-4 * (1 + over));
  }
  LayerMask dir[2];
  for (int l = 0; l < L; ++l) dir[t.stack.layers[static_cast<std::size_t>(l)].dir == LayerDir::Vertical].set(static_cast<std::size_t>(l));
  const ScalarImage h = overflow_image(t, dir[0]), w = overflow_image(t, dir[1]), both = overflow_image(t, dir[0] | dir[1]);
  for (std::size_t k = 0; k < both.values.size(); ++k) {
    float sum = 0;
    for (int l = 0; l < L; ++l)
      if (dir[0][static_cast<std::size_t>(l)]) sum += t.demand[static_cast<std::size_t>(l)][k] - t.capacity[static_cast<std::size_t>(l)][k];
    CHECK(h.values[k] == kNoTracks || std::abs(h.values[k] - sum) < 1e-2f);
    CHECK(both.values[k] == std::max(h.values[k], w.values[k]));
  }
  CHECK(overflow_text(t, dir[0] | dir[1], {t.grid.region().xlo - 1, 0}).empty());
  const std::string text = overflow_text(t, dir[0] | dir[1], t.grid.bin_rect(1, 2).center());
  CHECK(text.starts_with("GCell 1, 2\nH ") && text.find("\nV ") != std::string::npos);
  s.adopt(small(300));
  CHECK(!s.usage());
}

void test_line_reader() {
  int p[2];
  CHECK(pipe(p) == 0);
  const auto send = [&](const std::string& s) { CHECK(write(p[1], s.data(), s.size()) == static_cast<ssize_t>(s.size())); };
  std::atomic<int> wakes{0};
  std::vector<std::string> got;
  {
    LineReader r(p[0], [&] { ++wakes; });
    const auto collect = [&](std::size_t n) {
      for (const double t0 = now_ms(); got.size() < n && now_ms() - t0 < 5000;) {
        for (auto& l : r.take()) got.push_back(std::move(l));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    };
    const double t0 = now_ms();
    CHECK(r.take().empty());  // No input yet: returns at once.
    CHECK(now_ms() - t0 < 100);
    send("place route=1\nhe");
    collect(1);
    CHECK(got == std::vector<std::string>{"place route=1"});
    send("lp\r\n\nqor");  // Split line, CRLF, empty line, no final newline.
    collect(3);
    CHECK(!r.ended());
    close(p[1]);
    collect(4);
    CHECK((got == std::vector<std::string>{"place route=1", "help", "", "qor"}));
    CHECK(r.ended());
    CHECK(wakes >= 3);
  }
  close(p[0]);
  // Stops while it waits for input that never comes.
  CHECK(pipe(p) == 0);
  const double t0 = now_ms();
  { LineReader r(p[0], {}); }
  CHECK(now_ms() - t0 < 1000);
  close(p[0]);
  close(p[1]);
}

}  // namespace

int main() {
  log::configure("warn");
  log::console_sink()->set_level(log::Level::Off);
  struct {
    const char* name;
    void (*fn)();
  } tests[] = {
      {"layer_defaults", test_layer_defaults},
      {"snapshot_has_masters_and_rows", test_snapshot_has_masters_and_rows},
      {"scene_holds_every_cell", test_scene_holds_every_cell},
      {"scene_identical_across_threads", test_scene_identical_across_threads},
      {"detail_window", test_detail_window},
      {"pg_layer", test_pg_layer},
      {"obstruction_layer", test_obstruction_layer},
      {"layer_info", test_layer_info},
      {"via_types_report", test_via_types_report},
      {"generate_vias", test_generate_vias},
      {"via_shapes", test_via_shapes},
      {"fractional_width", test_fractional_width},
      {"pick", test_pick},
      {"ndr_wires", test_ndr_wires},
      {"guides_with_pin_shapes", test_guides_with_pin_shapes},
      {"pin_layer_names", test_pin_layer_names},
      {"worker_latest_wins", test_worker_latest_wins},
      {"session_flow_nonblocking", test_session_flow_nonblocking},
      {"session_open_hdb", test_session_open_hdb},
      {"selection_changes", test_selection_changes},
      {"selection_highlight", test_selection_highlight},
      {"selection_worker", test_selection_worker},
      {"commands", test_commands},
      {"step_commands", test_step_commands},
      {"region_commands", test_region_commands},
      {"delete", test_delete},
      {"most_layers", test_most_layers},
      {"wire_status", test_wire_status},
      {"route_standalone", test_route_standalone},
      {"overflow_view", test_overflow_view},
      {"line_reader", test_line_reader},
  };
  for (const auto& t : tests) {
    const int before = g_failures;
    t.fn();
    std::printf("%s %s\n", g_failures == before ? "ok  " : "FAIL", t.name);
  }
  std::printf("%s (%d failures)\n", g_failures ? "FAILED" : "all passed", g_failures);
  return g_failures ? 1 : 0;
}
