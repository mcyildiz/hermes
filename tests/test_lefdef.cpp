// Tests for the LEF/DEF readers, using tests/data/sample.{lef,def} plus a few
// inline snippets. Same minimal runner style as test_core.cpp.

#include <algorithm>
#include <filesystem>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iterator>
#include <set>
#include <string>
#include <vector>

#include "hermes/log/sinks.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/flow/flow.hpp"
#include "hermes/io/big_design.hpp"
#include "hermes/io/design_file.hpp"
#include "hermes/io/lefdef.hpp"
#include "hermes/route/via_generator.hpp"
#include "hermes/par/parallel.hpp"

using namespace hermes;
using namespace hermes::io;

#ifndef HERMES_TEST_DATA_DIR
#error "HERMES_TEST_DATA_DIR must be defined"
#endif

namespace {

int g_failures = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

const std::string kData = HERMES_TEST_DATA_DIR;

Id find_cell(const Design& d, const std::string& name) { return d.find_cell(name); }

Id find_net(const Design& d, const std::string& name) { return d.find_net(name); }

/// Pin `pin` of cell `cell` (or top-level pin if cell is empty).
const Pin* find_pin(const Design& d, const std::string& cell, const std::string& pin) {
  const Id cid = cell.empty() ? kInvalidId : find_cell(d, cell);
  if (!cell.empty() && cid == kInvalidId) return nullptr;
  const Id pid = d.find_pin(cid, pin);
  return pid == kInvalidId ? nullptr : &d.pin(pid);
}

LefLibrary sample_lib() {
  LefLibrary lib;
  read_lef(kData + "/sample.lef", lib);
  return lib;
}

void test_lef_library() {
  const LefLibrary lib = sample_lib();
  CHECK(lib.database_microns == 1000.0);
  CHECK(lib.num_macros() == 3);
  CHECK(lib.num_sites() == 1);
  const LefSite* site = lib.find_site("core");
  CHECK(site && site->width == 0.2 && site->height == 2.0);

  const LefMacro* inv = lib.find_macro("INV");
  CHECK(inv && !inv->is_block());
  CHECK(inv && inv->width == 0.6 && inv->height == 2.0);
  CHECK(inv && inv->pins().size() == 3);
  const LefPin* z = inv ? inv->find_pin("Z") : nullptr;
  CHECK(z && z->dir == PinDir::Output && z->use == PinUse::Signal);
  CHECK(z && std::abs(z->x - 0.45) < 1e-9 && std::abs(z->y - 1.0) < 1e-9);
  const LefPin* vdd = inv ? inv->find_pin("VDD") : nullptr;
  CHECK(vdd && vdd->use == PinUse::Power && vdd->dir == PinDir::Inout);

  const LefMacro* nand = lib.find_macro("NAND2");
  const LefPin* nz = nand ? nand->find_pin("Z") : nullptr;  // POLYGON + TRISTATE
  CHECK(nz && nz->dir == PinDir::Output && std::abs(nz->x - 0.65) < 1e-9);

  const LefMacro* ram = lib.find_macro("RAM");
  CHECK(ram && ram->is_block());
  const LefPin* d = ram ? ram->find_pin("D") : nullptr;  // ORIGIN 1 2 applied
  CHECK(d && std::abs(d->x - 0.1) < 1e-9 && std::abs(d->y - 4.2) < 1e-9);
}

void test_def_design() {
  const LefLibrary lib = sample_lib();
  DefReadReport rep;
  const Design d = read_def(kData + "/sample.def", lib, &rep);

  CHECK(d.name() == "sample");
  CHECK(rep.dbu_per_micron == 2000.0);
  CHECK(d.die() == (Rect{0, 0, 200000, 160000}));
  CHECK(d.row_height() == 4000);
  CHECK(rep.site_width == 400);
  CHECK(rep.num_rows == 3);

  CHECK(d.cells().size() == 5);
  CHECK(rep.num_components == 5 && rep.num_macros == 1 && rep.num_fixed == 2 &&
        rep.num_unplaced == 1 && rep.num_io_pins == 2);
  CHECK(count_macros(d) == 1);
  CHECK(d.nets().size() == 4 && rep.num_nets == 4);
  CHECK(d.pins().size() == 11 && rep.num_pins == 11);
  CHECK(rep.num_warnings == 0);

  // N placement: LEF microns -> DEF DBU (x2000).
  const Cell& u1 = d.cell(find_cell(d, "u1"));
  CHECK(u1.width == 1200 && u1.height == 4000 && u1.loc == (Point{1000, 4000}));
  CHECK(!u1.fixed && !u1.is_macro);
  const Pin* u1a = find_pin(d, "u1", "A");
  CHECK(u1a && u1a->offset == (Point{300, 2000}) && u1a->dir == PinDir::Input);
  CHECK(u1a && pin_location(d, static_cast<Id>(u1a - d.pins().data())) == (Point{1300, 6000}));

  // FS: y mirrored.
  const Cell& u2 = d.cell(find_cell(d, "u2"));
  CHECK(u2.orient == Orient::FS);
  const Pin* u2z = find_pin(d, "u2", "Z");
  CHECK(u2z && u2z->offset == (Point{900, 2000}) && u2z->dir == PinDir::Output);

  // E: width/height swap, fixed.
  const Cell& u4 = d.cell(find_cell(d, "u4"));
  CHECK(u4.fixed && u4.orient == Orient::E && u4.width == 4000 && u4.height == 1200);
  const Pin* u4a = find_pin(d, "u4", "A");
  CHECK(u4a && u4a->offset == (Point{2000, 900}));

  // Macro with ORIGIN, rotated W, fixed.
  const Cell& ram = d.cell(find_cell(d, "ram0"));
  CHECK(ram.is_macro && ram.fixed && ram.width == 20000 && ram.height == 40000);
  const Pin* rd = find_pin(d, "ram0", "D");
  CHECK(rd && rd->offset == (Point{11600, 200}));
  const Pin* rq = find_pin(d, "ram0", "Q");
  CHECK(rq && rq->offset == (Point{3000, 39800}));

  // Unplaced component.
  const Cell& u3 = d.cell(find_cell(d, "u3"));
  CHECK(u3.loc == (Point{0, 0}) && !u3.fixed && u3.width == 1600);

  // Top-level pins: absolute location, net-side direction.
  const Pin* in1 = find_pin(d, "", "in1");
  CHECK(in1 && in1->offset == (Point{200, 80000}) && in1->dir == PinDir::Output);
  CHECK(in1 && d.net_name(in1->net) == "n_in");
  const Pin* out1 = find_pin(d, "", "out1");
  CHECK(out1 && out1->offset == (Point{199800, 80000}) && out1->dir == PinDir::Input);

  // Net membership; routed wiring did not leak in as connections.
  const Id n1 = find_net(d, "n1");
  CHECK(n1 != kInvalidId && d.net_pins(n1).size() == 3);
  const Id nout = find_net(d, "n_out");
  CHECK(nout != kInvalidId && d.net_pins(nout).size() == 3);
}

void test_orient_offset_roundtrip() {
  // The bounding box of a transformed rectangle must stay inside the
  // transformed cell for every orientation.
  const Dbu w = 10, h = 4;
  const Point p{1, 3};
  for (Orient o : {Orient::N, Orient::S, Orient::E, Orient::W, Orient::FN, Orient::FS,
                   Orient::FE, Orient::FW}) {
    const bool rot = o == Orient::E || o == Orient::W || o == Orient::FE || o == Orient::FW;
    const Dbu W = rot ? h : w, H = rot ? w : h;
    for (Point c : {Point{0, 0}, Point{w, h}, p}) {
      const Point q = orient_offset(c, w, h, o);
      CHECK(q.x >= 0 && q.x <= W && q.y >= 0 && q.y <= H);
    }
    // Corners map to corners.
    const Point a = orient_offset({0, 0}, w, h, o);
    const Point b = orient_offset({w, h}, w, h, o);
    CHECK(std::abs(a.x - b.x) == W && std::abs(a.y - b.y) == H);
  }
  CHECK(orient_offset(p, w, h, Orient::S) == (Point{9, 1}));
  CHECK(orient_offset(p, w, h, Orient::FN) == (Point{9, 3}));
  CHECK(orient_offset(p, w, h, Orient::W) == (Point{1, 1}));
  CHECK(orient_offset(p, w, h, Orient::E) == (Point{3, 9}));
  // FE = MY90 and FW = MX90: mirror, then rotate 90 degrees counterclockwise.
  CHECK(orient_offset(p, w, h, Orient::FE) == (Point{1, 9}));
  CHECK(orient_offset(p, w, h, Orient::FW) == (Point{3, 1}));
}

std::vector<PinShapes::Box> boxes_of(const Design& d, const std::string& cell, const std::string& pin) {
  const Pin* p = find_pin(d, cell, pin);
  if (!p || !d.pin_shapes()) return {};
  const auto b = d.pin_shapes()->of(p->shape);
  std::vector<PinShapes::Box> v(b.begin(), b.end());
  std::sort(v.begin(), v.end());
  return v;
}

void test_pin_shapes() {
  using Boxes = std::vector<PinShapes::Box>;
  const LefLibrary lib = sample_lib();
  Design d = read_def(kData + "/sample.def", lib);
  // Relative to the pin's location, turned with the cell.
  CHECK(boxes_of(d, "u1", "A") == (Boxes{{-100, -400, 100, 400, 0}}));
  CHECK(boxes_of(d, "u2", "Z") == (Boxes{{-100, -800, 100, 0, 0}, {-100, 0, 100, 800, 0}}));
  CHECK(boxes_of(d, "u4", "A") == (Boxes{{-400, -100, 400, 100, 0}}));
  CHECK(boxes_of(d, "ram0", "D") == (Boxes{{-400, -200, 400, 200, 1}}));
  CHECK(boxes_of(d, "", "in1") == (Boxes{{-200, -100, 200, 100, 1}}));
  // Every pin, after a round trip through a design file and through a DEF.
  const auto same = [&](const Design& e) {
    for (Id c = -1; c < static_cast<Id>(d.num_cells()); ++c)
      for (const Id p : c < 0 ? d.io_pins() : d.cell_pins(c)) {
        const std::string cell = c < 0 ? "" : std::string(d.cell_name(c)), pin(d.pin_name(p));
        if (boxes_of(d, cell, pin).empty() || boxes_of(d, cell, pin) != boxes_of(e, cell, pin)) return false;
      }
    return true;
  };
  const auto base = std::filesystem::temp_directory_path() / "hermes_test_pins";
  save_design(d, base.string() + ".hdb");
  CHECK(same(load_design(base.string() + ".hdb")));
  write_def(d, base.string() + ".def");
  CHECK(same(read_def(base.string() + ".def", lib)));
  std::filesystem::remove(base.string() + ".hdb");
  std::filesystem::remove(base.string() + ".def");

  // Polygons, several layers and ports; an I/O pin with two ports.
  LefLibrary l2;
  read_lef_string(
      "UNITS DATABASE MICRONS 1000 ; END UNITS\n"
      "LAYER M1 TYPE ROUTING ; DIRECTION HORIZONTAL ; PITCH 0.2 ; WIDTH 0.1 ; END M1\n"
      "LAYER V1 TYPE CUT ; END V1\n"
      "LAYER M2 TYPE ROUTING ; DIRECTION VERTICAL ; PITCH 0.2 ; WIDTH 0.1 ; END M2\n"
      "MACRO X CLASS CORE ; SIZE 4 BY 4 ;\n"
      "  PIN A DIRECTION INPUT ;\n"
      "    PORT LAYER M1 ; POLYGON 1 1 3 1 3 2 2 2 2 3 1 3 ; LAYER V1 ; RECT 1.4 1.4 1.6 1.6 ; END\n"
      "    PORT LAYER M2 ; RECT 1 1 2 3 ; END\n  END A\nEND X\nEND LIBRARY\n",
      l2, "x.lef");
  const Design e = read_def_string(
      "DESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 10000 10000 ) ;\n"
      "COMPONENTS 1 ;\n- x X + PLACED ( 0 0 ) N ;\nEND COMPONENTS\n"
      "PINS 1 ;\n- p + NET n + DIRECTION INPUT\n"
      "  + PORT + LAYER M1 ( -50 0 ) ( 50 200 ) + FIXED ( 1000 0 ) N\n"
      "  + PORT + LAYER M2 ( -50 0 ) ( 50 200 ) + FIXED ( 3000 10000 ) S ;\nEND PINS\n"
      "NETS 1 ;\n- n ( PIN p ) ( x A ) ;\nEND NETS\nEND DESIGN\n",
      l2, nullptr, {}, "x.def");
  const auto absolute = [&](const std::string& cell, const std::string& pin) {
    Boxes b = boxes_of(e, cell, pin);
    const Pin* p = find_pin(e, cell, pin);
    for (auto& r : b) {  // the cell is at the origin
      r.xlo += static_cast<std::int32_t>(p->offset.x), r.xhi += static_cast<std::int32_t>(p->offset.x);
      r.ylo += static_cast<std::int32_t>(p->offset.y), r.yhi += static_cast<std::int32_t>(p->offset.y);
    }
    std::sort(b.begin(), b.end());
    return b;
  };
  CHECK(absolute("x", "A") == (Boxes{{1000, 1000, 2000, 3000, 1}, {1000, 1000, 3000, 2000, 0}, {1000, 2000, 2000, 3000, 0}}));
  CHECK(absolute("", "p") == (Boxes{{950, 0, 1050, 200, 0}, {2950, 9800, 3050, 10000, 1}}));
}

void test_errors() {
  const LefLibrary lib = sample_lib();
  bool threw = false;
  try {
    read_def_string(
        "DESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nCOMPONENTS 1 ;\n"
        "- x NOSUCH + PLACED ( 0 0 ) N ;\nEND COMPONENTS\nEND DESIGN\n",
        lib, nullptr, {}, "bad.def");
  } catch (const ParseError& e) {
    threw = std::string(e.what()).find("bad.def:4:") == 0;
  }
  CHECK(threw);

  // Same input is accepted with allow_unknown_macros, with a warning.
  DefReadOptions opts;
  opts.allow_unknown_macros = true;
  DefReadReport rep;
  const Design d = read_def_string(
      "DESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 10 10 ) ;\n"
      "COMPONENTS 1 ;\n- x NOSUCH + PLACED ( 0 0 ) N ;\nEND COMPONENTS\nEND DESIGN\n",
      lib, &rep, opts);
  CHECK(d.cells().size() == 1 && rep.num_warnings == 1);

  // Duplicate component names are rejected (names are unique keys).
  threw = false;
  try {
    read_def_string(
        "DESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nCOMPONENTS 2 ;\n"
        "- x NOSUCH ;\n- x NOSUCH ;\nEND COMPONENTS\nEND DESIGN\n",
        lib, nullptr, opts, "dup.def");
  } catch (const ParseError& e) {
    const std::string msg = e.what();
    threw = msg.find("dup.def:5:") == 0 && msg.find("duplicate component 'x'") != std::string::npos;
  }
  CHECK(threw);

  threw = false;
  try {
    LefLibrary l2;
    read_lef_string("MACRO X\n SIZE 1 BY 2 ;\n", l2, "trunc.lef");
  } catch (const ParseError& e) {
    threw = std::string(e.what()).find("trunc.lef:") == 0;
  }
  CHECK(threw);
}

// LEF 5.8 cell edge spacing: the table (in PROPERTYDEFINITIONS or as a library
// property), edge types on macros, and an .hdb round trip.
void test_cell_edge_rules() {
  const std::string table =
      "\"CELLEDGESPACINGTABLE NODEFAULT\n EDGETYPE A A 0.4\n EDGETYPE A 2 EXCEPTABUTTED 0.25\n"
      " EDGETYPE 2 2 EXACT 0 EDGETYPE DEFAULT 2 OPTIONAL 0.1 ; \" ;\n";
  const std::string macros =
      "SITE s\n SIZE 0.2 BY 2 ;\nEND s\n"
      "MACRO M\n CLASS CORE ;\n SIZE 1 BY 2 ;\n PROPERTY LEF58_EDGETYPE \"\n  EDGETYPE LEFT A ; EDGETYPE RIGHT 2;"
      " EDGETYPE TOP T RANGE 0 0.5 ; \" ;\nEND M\n"
      "MACRO P\n CLASS CORE ;\n SIZE 1 BY 2 ;\n PROPERTY other 3 ;\nEND P\nEND LIBRARY\n";
  for (const std::string& head :
       {"PROPERTYDEFINITIONS\n LAYER LEF58_X STRING ;\n LIBRARY LEF58_CELLEDGESPACINGTABLE STRING\n " + table +
            " MACRO LEF58_EDGETYPE STRING ;\nEND PROPERTYDEFINITIONS\n",
        "PROPERTYDEFINITIONS\n LIBRARY LEF58_CELLEDGESPACINGTABLE STRING ;\nEND PROPERTYDEFINITIONS\n"
        "PROPERTY LEF58_CELLEDGESPACINGTABLE " + table}) {
    LefLibrary lib;
    read_lef_string(head + macros, lib);
    CHECK(lib.edge_spacings.size() == 4);
    const Design d = read_def_string(
        "DESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 20000 20000 ) ;\n"
        "COMPONENTS 2 ;\n- u P ;\n- v M + PLACED ( 0 0 ) FN ;\nEND COMPONENTS\nEND DESIGN\n", lib);
    const std::string hdb = (std::filesystem::temp_directory_path() / "hermes_edge_rules.hdb").string();
    save_design(d, hdb);
    for (const Design& x : {d, load_design(hdb)}) {
      const CellEdgeRules& e = x.cell_edge_rules();
      CHECK(!e.empty());
      if (e.empty()) continue;
      const Id m = x.master_names().find("M"), p = x.master_names().find("P");
      const auto a = e.left_of(m, Orient::N), two = e.right_of(m, Orient::N);
      CHECK(e.left_of(m, Orient::FN) == two && e.right_of(m, Orient::S) == a && e.left_of(m, Orient::FS) == a);
      CHECK(e.left_of(p, Orient::N) == 0);
      CHECK(e.gap(a, a).min == 400 && !e.gap(a, a).abut_ok);
      CHECK(e.gap(a, two).min == 250 && e.gap(two, a).abut_ok);
      CHECK(e.gap(two, two).min == 0 && e.gap(two, two).forbidden == 0);
      CHECK(e.gap(0, two).min == 100 && e.gap(0, 0).min == 0 && e.gap(0, a).min == 0);
    }
    std::filesystem::remove(hdb);
  }
  bool threw = false;
  try {
    LefLibrary lib;
    read_lef_string("PROPERTY LEF58_CELLEDGESPACINGTABLE \"CELLEDGESPACINGTABLE EDGETYPE A B x ;\" ;\n", lib, "e.lef");
  } catch (const ParseError&) {
    threw = true;
  }
  CHECK(threw);
  CHECK(read_def(kData + "/sample.def", sample_lib()).cell_edge_rules().empty());
}

/// Placed I/O pads and ring corners are fixed even if the DEF says PLACED.
void test_pad_ring_is_fixed() {
  LefLibrary lib;
  read_lef_string(
      "MACRO IO\n CLASS PAD POWER ;\n SIZE 5 BY 20 ;\nEND IO\n"
      "MACRO CORNER\n CLASS ENDCAP BOTTOMLEFT ;\n SIZE 20 BY 20 ;\nEND CORNER\n"
      "MACRO CAP\n CLASS ENDCAP PRE ;\n SIZE 1 BY 2 ;\nEND CAP\nEND LIBRARY\n", lib);
  const Design d = read_def_string(
      "DESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 90000 90000 ) ;\n"
      "COMPONENTS 4 ;\n- a IO + PLACED ( 30000 0 ) N ;\n- b CORNER + PLACED ( 0 0 ) N ;\n"
      "- c CAP + PLACED ( 40000 40000 ) N ;\n- u IO ;\nEND COMPONENTS\nEND DESIGN\n", lib);
  CHECK(d.cell(find_cell(d, "a")).fixed && d.cell(find_cell(d, "b")).fixed);
  CHECK(!d.cell(find_cell(d, "c")).fixed && !d.cell(find_cell(d, "u")).fixed);
}

/// PG metal of SPECIALNETS: wires, shapes, vias, layer rules, .hdb round trip.
// MACRO OBS and power/ground pins: every shape, from the cell's corner.
void test_obstructions() {
  LefLibrary lib = sample_lib();
  CHECK(lib.obs_min_spacing);
  const std::string def =
      "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 100000 100000 ) ;\n"
      "COMPONENTS 3 ;\n- r RAM + FIXED ( 10000 20000 ) N ;\n- i INV + PLACED ( 0 0 ) N ;\n- n NAND2 + PLACED ( 2000 0 ) N ;\nEND COMPONENTS\nEND DESIGN\n";
  Design d = read_def_string(def, lib);
  const auto ms = d.master_shapes();
  CHECK(ms != nullptr);
  if (!ms) return;
  const auto of = [&](const MasterShapes& s, const Design& e, const char* cell) {
    return s.masters[static_cast<std::size_t>(e.cell_master_ids()[static_cast<std::size_t>(e.find_cell(cell))])];
  };
  const auto has = [&](const MasterShapes& s, const MasterShapes::Master& m, const Rect& r, int layer, Dbu rule, Dbu spacing) {
    int n = 0;
    for (std::uint32_t k = m.begin; k < m.end; ++k) {
      const auto& q = s.shapes[k];
      n += q.box.xlo == r.xlo && q.box.ylo == r.ylo && q.box.xhi == r.xhi && q.box.yhi == r.yhi && q.layer == layer && q.rule_width == rule && q.spacing == spacing;
    }
    return n;
  };
  const auto check = [&](const MasterShapes& s, const Design& e) {
    // ORIGIN 1 2 moves all shapes of the RAM.
    const auto ram = of(s, e, "r");
    CHECK(ram.obs_end == ram.end - 1 && s.shapes[ram.obs_end].rule_width == -1);  // the ground pin comes last
    CHECK(ram.has_obs && ram.width == 20000 && ram.height == 10000);
    CHECK(has(s, ram, {0, 0, 20000, 10000}, 0, 0, -1) == 1);
    CHECK(has(s, ram, {2000, 3000, 3000, 4000}, 1, 0, 300) == 1);       // SPACING
    CHECK(has(s, ram, {9000, 2800, 9200, 5200}, 1, 0, -1) == 0);
    CHECK(has(s, ram, {6800, 2800, 9200, 3200}, 1, 0, -1) == 1);        // PATH, 0.4 wide
    CHECK(has(s, ram, {8800, 2800, 9200, 5200}, 1, 0, -1) == 1);
    int grid = 0;                                                      // ITERATE 2 x 3
    for (Dbu x : {11000, 12000})
      for (Dbu y : {3000, 5000, 7000}) grid += has(s, ram, {x, y, x + 500, y + 1000}, 1, 0, -1);
    CHECK(grid == 6);
    CHECK(has(s, ram, {12950, 7950, 13050, 8050}, 0, 0, -1) == 1 && has(s, ram, {12950, 7950, 13050, 8050}, 1, 0, -1) == 1);  // VIA
    CHECK(has(s, ram, {1000, 2000, 1500, 10000}, 1, -1, -1) == 1);      // ground pin: real metal
    double area = 0.0;                                                 // POLYGON, as rectangles
    for (std::uint32_t k = ram.begin; k < ram.end; ++k)
      if (s.shapes[k].rule_width == 500) area += static_cast<double>(s.shapes[k].box.width()) * static_cast<double>(s.shapes[k].box.height());
    CHECK(area == 3e6);
    // The cut layer and the signal pins are left out.
    int metal2 = 0;
    for (std::uint32_t k = ram.begin; k < ram.end; ++k) metal2 += s.shapes[k].layer == 1 && s.shapes[k].rule_width != 500;
    CHECK(metal2 == 1 + 2 + 6 + 1 + 1);
    const auto inv = of(s, e, "i");
    CHECK(inv.has_obs && inv.end - inv.begin == 2 && has(s, inv, {250, 200, 350, 1800}, 0, 0, -1) == 1);
    const auto nand = of(s, e, "n");
    CHECK(!nand.has_obs && nand.begin == nand.end);
  };
  check(*ms, d);
  // Copies share them; a design file keeps them.
  const Design copy = d;
  CHECK(copy.master_shapes() == ms);
  const std::string path = (std::filesystem::temp_directory_path() / "hermes_test_obs.hdb").string();
  save_design(d, path);
  const Design e = load_design(path);
  std::filesystem::remove(path);
  CHECK(e.master_shapes() != nullptr);
  if (e.master_shapes()) check(*e.master_shapes(), e);
  // USEMINSPACING OBS OFF: spacing as next to metal of that size.
  lib.obs_min_spacing = false;
  const Design real = read_def_string(def, lib);
  CHECK(has(*real.master_shapes(), of(*real.master_shapes(), real, "r"), {0, 0, 20000, 10000}, 0, -1, -1) == 1);
  LefLibrary off;
  read_lef_string("VERSION 5.8 ;\nUSEMINSPACING OBS OFF ;\nUSEMINSPACING PIN ON ;\nEND LIBRARY\n", off);
  CHECK(!off.obs_min_spacing);
}

// What keeps signal wires off a layer: a special LEF type, or a DEF blockage
// over the whole die. Not one over a part, or for fill.
void test_soft_blockages() {
  const LefLibrary lib = sample_lib();
  DefReadReport rep;
  const auto read = [&](const std::string& blockages) {
    return read_def_string("VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 100000 100000 ) ;\n"
        "COMPONENTS 2 ;\n- r RAM + FIXED ( 10000 20000 ) N ;\n- q RAM + PLACED ( 50000 20000 ) N ;\nEND COMPONENTS\n"
        "BLOCKAGES 9 ;\n" + blockages + "END BLOCKAGES\nEND DESIGN\n", lib, &rep);
  };
  const Design d = read("- PLACEMENT + SOFT RECT ( 5 6 ) ( 1 2 ) RECT ( 7 7 ) ( 9 9 ) ;\n- PLACEMENT + SOFT + PUSHDOWN + COMPONENT r RECT ( 10 10 ) ( 20 20 ) ;\n");
  CHECK(rep.num_warnings == 0);
  const auto check = [](const Design& x) {
    const auto s = x.soft_blockages();
    CHECK(s.size() == 3 && s[0].xlo == 1 && s[0].ylo == 2 && s[0].xhi == 5 && s[0].yhi == 6 && s[2].xlo == 10 && s[2].yhi == 20);
  };
  check(d);
  const std::string path = (std::filesystem::temp_directory_path() / "hermes_test_soft.hdb").string();
  save_design(d, path);
  check(load_design(path));
  std::filesystem::remove(path);
  const Design h = read("- PLACEMENT RECT ( 0 0 ) ( 4 3 ) ;\n- PLACEMENT + PUSHDOWN + COMPONENT r RECT ( 10 10 ) ( 20 20 ) ;\n");
  CHECK(rep.num_warnings == 0 && h.soft_blockages().empty());
  save_design(h, path);
  const Design again = load_design(path);
  for (const Design* x : {&h, &again}) CHECK(x->hard_blockages().size() == 2 && x->hard_blockages()[0].xhi == 4 && x->hard_blockages()[1].ylo == 10);
  std::filesystem::remove(path);
  // Not used, each with a warning: partial, or of a component that can move.
  for (const char* b : {"- PLACEMENT + COMPONENT q RECT ( 0 0 ) ( 1 1 ) ;\n", "- PLACEMENT + PARTIAL 40 RECT ( 0 0 ) ( 1 1 ) ;\n",
                        "- PLACEMENT + SOFT + COMPONENT q RECT ( 0 0 ) ( 1 1 ) ;\n", "- LAYER metal1 + COMPONENT q RECT ( 0 0 ) ( 1 1 ) ;\n"}) {
    CHECK(read(b).soft_blockages().empty() && read(b).hard_blockages().empty());
    CHECK(rep.num_warnings == 1);
  }
}

// LEF keywords in any spelling: ASAP7 writes "VIA VIA12 Default".
void test_via_default() {
  for (const char* word : {"DEFAULT", "Default", ""}) {
    LefLibrary lib;
    read_lef_string(std::string("VIA v ") + word + "\n LAYER M1 ;\n RECT -0.1 -0.2 0.1 0.2 ;\n LAYER M2 ;\n RECT -0.2 -0.1 0.2 0.1 ;\nEND v\nEND LIBRARY\n", lib);
    const auto it = lib.find_via("v");
    CHECK(it && it->shapes.size() == 2 && it->is_default == (*word != 0));
    if (!it || it->shapes.size() != 2) continue;
    CHECK(it->shapes[0].layer == "M1" && it->shapes[1].layer == "M2");
  }
}

void test_reserved_layers() {
  LefLibrary lib;
  std::string lef = "PROPERTYDEFINITIONS\n LAYER LEF58_TYPE STRING ;\n LAYER LEF58_BACKSIDE STRING ;\n LAYER LEF58_RIGHTWAYONGRIDONLY STRING ;\n LAYER LEF58_RECTONLY STRING ;\nEND PROPERTYDEFINITIONS\n";
  const char* extra[] = {"", "", "", "", "PROPERTY LEF58_TYPE \"TYPE PADMETAL ;\" ;", "PROPERTY LEF58_BACKSIDE \"BACKSIDE ;\" ;"};
  extra[1] = "PROPERTY LEF58_RIGHTWAYONGRIDONLY \"RIGHTWAYONGRIDONLY ;\" ;";
  extra[2] = "PROPERTY LEF58_RECTONLY \"\n  RECTONLY ;\n\" ;";
  for (int i = 0; i < 6; ++i) {
    const std::string n = "m" + std::to_string(i + 1);
    lef += "LAYER " + n + "\n TYPE ROUTING ;\n DIRECTION " + (i % 2 ? "VERTICAL" : "HORIZONTAL") + " ;\n PITCH 0.2 ;\n WIDTH 0.1 ;\n " + extra[i] + "\nEND " + n + "\n";
  }
  read_lef_string(lef + "END LIBRARY\n", lib);
  const std::string head = "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 10000 10000 ) ;\n";
  DefReadReport rep;
  const Design d = read_def_string(head +
      "BLOCKAGES 6 ;\n- PLACEMENT + SOFT RECT ( 0 0 ) ( 10000 10000 ) ;\n- LAYER m1 + FILLS RECT ( 0 0 ) ( 10000 10000 ) ;\n"
      "- LAYER m2 RECT ( 0 0 ) ( 5000 10000 ) ;\n- LAYER m3 + SPACING 100 POLYGON ( 0 0 ) ( 0 500 ) ( 500 500 ) ;\n"
      "- LAYER m4 + EXCEPTPGNET RECT ( 1 1 ) ( 2 2 ) RECT ( -10 0 ) ( 10000 10010 ) ;\n- LAYER m9 RECT ( 0 0 ) ( 1 1 ) ;\n"
      "END BLOCKAGES\nEND DESIGN\n", lib, &rep);
  CHECK(rep.num_warnings == 1);  // FILLS and m9
  const auto check = [](const Design& x) {
    const auto L = x.routing_layers();
    CHECK(L.size() == 6 && L[0].reserved.empty() && L[1].reserved.empty() && L[2].reserved.empty());
    for (std::size_t l = 0; l < L.size(); ++l) CHECK(L[l].right_way_only == (l == 1 || l == 2));
    CHECK(L[3].reserved == "DEF blockage over the whole die" && L[4].reserved == "LEF type PADMETAL" && L[5].reserved == "LEF type BACKSIDE");
    // Those over a part are kept; a polygon that is not rectangular as its box.
    const auto b = x.routing_blockages();
    CHECK(b.size() == 2);
    if (b.size() == 2) CHECK(b[0] == (RoutingBlockage{{0, 0, 5000, 10000}, 1}) && b[1] == (RoutingBlockage{{0, 0, 500, 500}, 2, 0, 100}));
  };
  check(d);
  const std::string path = (std::filesystem::temp_directory_path() / "hermes_test_reserved.hdb").string();
  save_design(d, path);
  check(load_design(path));
  std::filesystem::remove(path);
}

// Routing blockages of components count while these are fixed, all shapes with
// the rules they ask for.
void test_routing_blockages() {
  const LefLibrary lib = sample_lib();
  DefReadReport rep;
  const Design d = read_def_string("VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 100000 100000 ) ;\n"
      "COMPONENTS 2 ;\n- r RAM + FIXED ( 10000 20000 ) N ;\n- q RAM + PLACED ( 50000 20000 ) N ;\nEND COMPONENTS\n"
      "BLOCKAGES 5 ;\n- LAYER metal2 + COMPONENT r RECT ( 30 40 ) ( 10 20 ) ;\n- LAYER metal2 + PUSHDOWN + COMPONENT q RECT ( 1 1 ) ( 2 2 ) ;\n"
      "- LAYER metal2 + EXCEPTPGNET + DESIGNRULEWIDTH 300 RECT ( 1 1 ) ( 2 2 ) RECT ( 3 3 ) ( 4 4 ) ;\n"
      "- LAYER metal1 RECT ( 5 5 ) ( 6 6 ) ;\n- LAYER metal2 POLYGON ( 0 0 ) ( 100 * ) ( * 100 ) ( 50 * ) ( * 200 ) ( 0 * ) ;\nEND BLOCKAGES\nEND DESIGN\n", lib, &rep);
  CHECK(rep.num_warnings == 1);  // q can move; metal1 has no wires anyway (MIMCAP)
  const auto b = d.routing_blockages();
  CHECK(b.size() == 5);
  if (b.size() != 5) return;
  CHECK(b[0] == (RoutingBlockage{{10, 20, 30, 40}, 1}));
  CHECK(b[1] == (RoutingBlockage{{1, 1, 2, 2}, 1, 300}) && b[2] == (RoutingBlockage{{3, 3, 4, 4}, 1, 300}));
  CHECK(b[3] == (RoutingBlockage{{0, 0, 100, 100}, 1}) && b[4] == (RoutingBlockage{{0, 100, 50, 200}, 1}));
}

// One table for the vias of the LEF and the DEF, with cuts, used or not.
void test_via_types() {
  LefLibrary lib = sample_lib();
  read_lef_string("LAYER via1 TYPE CUT ; RESISTANCE 6 ; END via1\nLAYER poly TYPE MASTERSLICE ; END poly\nLAYER top TYPE CUT ; END top\n"
      "VIA two Default RESISTANCE 2.5 ; LAYER metal1 ; RECT -0.1 -0.05 0.1 0.05 ;\n LAYER via1 ; RECT -0.09 -0.02 -0.05 0.02 ; RECT 0.05 -0.02 0.09 0.02 ;\n"
      " LAYER metal2 ; RECT -0.1 -0.05 0.1 0.05 ; END two\n"
      "Via low LAYER top ; RECT 0 0 0.1 0.1 ; END low\n", lib, "more.lef");
  DefReadReport rep;
  Design d = read_def_string(
      "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 2000 ;\nDIEAREA ( 0 0 ) ( 100000 100000 ) ;\n"
      "VIAS 3 ;\n- gen + VIARULE r + CUTSIZE 100 101 + LAYERS metal1 via1 metal2 + CUTSPACING 100 120\n"
      "  + ENCLOSURE 50 20 10 60 + ROWCOL 2 3 + ORIGIN 10 0 ;\n"
      "- via12 + RECT metal1 ( -7 -8 ) ( 7 8 ) + RECT via1 ( -5 -6 ) ( 5 6 ) + RECT metal2 ( -9 -9 ) ( 9 9 ) ;\n"
      "- holes + VIARULE r + CUTSIZE 100 100 + LAYERS metal1 via1 metal2 + CUTSPACING 100 100 + ENCLOSURE 0 0 0 0 + ROWCOL 1 2 + PATTERN 1_8 ;\nEND VIAS\n"
      "SPECIALNETS 1 ;\n- VDD + USE POWER + ROUTED metal1 0 ( 8000 9000 ) two E NEW metal1 0 ( 8000 9900 ) two ;\nEND SPECIALNETS\nEND DESIGN\n",
      lib, &rep);
  CHECK(rep.num_warnings == 1);  // PATTERN
  const auto t = d.via_types();
  CHECK(t && d.pg());
  if (!t || !d.pg()) return;
  const auto cl = t->cut_layers();
  CHECK(cl.size() == 2 && cl[0].name == "via1" && cl[0].below == 0 && cl[0].above == 1 && cl[0].resistance == 6);
  CHECK(cl.size() == 2 && cl[1].below == -1 && cl[1].above == -1);  // above poly
  // The DEF's via12 hides the LEF's; `two` again, turned.
  CHECK(t->size() == 6 && rep.num_via_types == 6);
  const ViaType& v = (*t)[t->find("via12")];
  CHECK(v.source == ViaSource::Def && v.cuts == std::vector<Rect>({{-5, -6, 5, 6}}) && v.cut_layer == 0 && v.lower() == 0 && v.upper() == 1);
  const std::int32_t two = t->find("two"), gen = t->find("gen");
  CHECK((*t)[two].is_default && (*t)[two].source == ViaSource::Lef && (*t)[two].cuts == std::vector<Rect>({{-180, -40, -100, 40}, {100, -40, 180, 40}}));
  CHECK(t->resistance(two) == 2.5 && t->resistance(gen) == 1.0);
  // Cuts keep their size where the array's corner is not on the grid.
  const ViaType& g = (*t)[gen];
  CHECK(g.rule == "r" && g.cuts.size() == 6 && g.cuts[0].xlo == -240 && g.cuts[5].xhi == 260);
  for (const Rect& r : g.cuts) CHECK(r.width() == 100 && r.height() == 101);
  CHECK(d.pg()->vias[1].type == two);
  const ViaType& e = (*t)[d.pg()->vias[0].type];
  CHECK(e.name == "two" && e.orient == Orient::E && e.cuts == std::vector<Rect>({{-40, 100, 40, 180}, {-40, -180, 40, -100}}));
  CHECK((*t)[t->find("low")].lower() == -1 && (*t)[t->find("low")].cut_layer == 1);

  // Added types come last; who holds the old table keeps it.
  const Design copy = d;
  ViaType n = v;
  n.name = "made";
  n.source = ViaSource::Generated;
  CHECK(d.add_via_types({n}) == 6 && d.via_types()->find("made") == 6 && (*d.via_types())[6].same_shape(v));
  CHECK(copy.via_types() == t && t->size() == 6);
  bool threw = false;
  try { d.set_via_types(nullptr); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
  const std::string path = (std::filesystem::temp_directory_path() / "hermes_test_vias.hdb").string();
  save_design(d, path);
  const Design back = load_design(path);
  std::filesystem::remove(path);
  CHECK(back.via_types() && std::ranges::equal(back.via_types()->all(), d.via_types()->all()) && std::ranges::equal(back.via_types()->cut_layers(), cl));
}

// Wires of NETS: every form that DEF has, and the same again after writing.
void test_signal_wires() {
  LefLibrary lib = sample_lib();
  read_lef_string("LAYER via1 TYPE CUT ; END via1\n"
      "VIA flat DEFAULT LAYER metal1 ; RECT -0.1 -0.05 0.1 0.05 ; LAYER via1 ; RECT -0.02 -0.02 0.02 0.02 ; LAYER metal2 ; RECT -0.1 -0.05 0.1 0.05 ; END flat\n"
      "NONDEFAULTRULE wide LAYER metal1 WIDTH 0.3 ; SPACING 0.3 ; END metal1 LAYER metal2 WIDTH 0.4 ; SPACING 0.3 ; END metal2 END wide\n", lib, "more.lef");
  const std::string head = "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( -500 -700 ) ( 100000 100000 ) ;\n"
      "VIAS 2 ;\n- own + RECT metal1 ( -70 -80 ) ( 70 80 ) + RECT via1 ( -50 -60 ) ( 50 60 ) + RECT metal2 ( -90 -90 ) ( 90 90 ) ;\n"
      "- unused + RECT metal1 ( -7 -8 ) ( 7 8 ) + RECT via1 ( -5 -6 ) ( 5 6 ) + RECT metal2 ( -9 -9 ) ( 9 9 ) ;\nEND VIAS\n";
  const std::string text = head + "NETS 6 ;\n"
      "- plain + USE SIGNAL + ROUTED metal1 ( 1000 2000 ) ( 5000 * ) flat ( * 9000 ) own W ( 3000 * 0 )\n  NEW metal2 ( 7000 8000 40 ) ( * 6000 0 ) + WEIGHT 3 ;\n"
      "- MUSTJOIN ( a b ) + ROUTED metal1 ( 0 0 ) ( 9 * ) ;\n"
      "- none ;\n"
      "- kept + NONDEFAULTRULE wide + FIXED metal1 TAPER ( 0 0 ) ( 100 * ) NEW metal1 ( 100 0 ) ( 300 * ) + COVER metal2 TAPERRULE wide STYLE 1 ( 5 5 ) MASK 2 ( * 905 ) MASK 12 flat\n"
      "  + NOSHIELD metal2 ( 50 60 ) RECT ( -10 -20 30 40 ) + PROPERTY p \"+ ROUTED\" ;\n"
      "- parts + SUBNET s1 ( x y ) ( PIN z ) NONDEFAULTRULE wide ROUTED metal1 ( 10 10 ) ( 20 * )\n  + ROUTED metal1 ( 0 0 ) VIRTUAL ( 70 80 ) ( 170 * ) ( 170 * ) ;\n"
      "- odd + ROUTED metal1 ( 0 0 ) ( 10 10 ) NEW nolayer ( 0 0 ) ( 50 * ) NEW metal1 ( 0 0 ) novia NEW metal1 TAPERRULE norule ( 0 0 ) ( 60 * ) ;\n"
      "END NETS\nEND DESIGN\n";
  std::shared_ptr<StoredWires> w;
  DefReadOptions o;
  o.wires = &w;
  DefReadReport rep;
  const Design d = read_def_string(text, lib, &rep, o);
  CHECK(w && d.num_nets() == 5);
  if (!w || d.num_nets() != 5) return;
  // unknown layer, via and rule; what is not kept; MUSTJOIN
  CHECK(rep.num_warnings == 5 && rep.num_routed_nets == 4 && rep.num_wires == 11 && rep.num_vias == 3 && rep.num_patches == 1);
  CHECK(w->from() == (Point{-500, -700}) && d.net(d.find_net("plain")).weight == 3.0);
  struct Row {
    std::string net;
    int layer;
    Dbu x0, y0, x1, y1;
    WireForm form;
    WireStatus status;
    bool operator==(const Row&) const = default;
  };
  const auto rows = [](const Design& x, const StoredWires& s) {
    std::vector<Row> v;
    const Point f = s.from();
    for (std::size_t i = 0; i < s.nets().size(); ++i)
      s.each(i, [&](const WireShape& q, WireStatus st, const WireForm& form) { v.push_back({std::string(x.net_name(s.nets()[i].net)), q.layer, f.x + q.x, f.y + q.y, f.x + q.x1(), f.y + q.y1(), form, st}); },
             [](const ViaStack&, WireStatus) {});
    return v;
  };
  constexpr auto D = WireStatus::Detailed, F = WireStatus::Fixed;
  constexpr std::int32_t H = WireForm::kHalfWidth;
  constexpr Id N = WireForm::kNetRule;
  const Id wide = 0;
  CHECK(d.route_rules().size() == 1 && d.route_rules()[0].name == "wide");
  const std::vector<Row> want = {
      {"plain", 0, 1000, 2000, 5000, 2000, {}, D}, {"plain", 1, 5000, 2000, 5000, 9000, {}, D}, {"plain", 0, 3000, 9000, 5000, 9000, {0, H, N}, D}, {"plain", 1, 7000, 6000, 7000, 8000, {0, 40, N}, D},
      {"kept", 0, 0, 0, 100, 0, {H, H, kInvalidId}, F}, {"kept", 0, 100, 0, 300, 0, {}, F}, {"kept", 1, 5, 5, 5, 905, {H, H, wide}, F},
      {"parts", 0, 10, 10, 20, 10, {H, H, wide}, D}, {"parts", 0, 70, 80, 170, 80, {}, D}, {"parts", 0, 170, 80, 170, 80, {}, D},
      {"odd", 0, 0, 0, 60, 0, {H, H, kInvalidId}, D}};
  CHECK(rows(d, *w) == want);
  const auto vias = [](const Design& x, const StoredWires& s, const char* net) {
    std::vector<std::pair<std::string, Point>> v;
    s.each(s.find(x.find_net(net)), [](const WireShape&, WireStatus) {},
           [&](const ViaStack& q, WireStatus) { v.push_back({(*x.via_types())[q.type()].name + " " + std::string(orient_name((*x.via_types())[q.type()].orient)), {s.from().x + q.x, s.from().y + q.y}}); });
    return v;
  };
  using Vias = std::vector<std::pair<std::string, Point>>;
  CHECK(vias(d, *w, "plain") == (Vias{{"flat N", {5000, 2000}}, {"own W", {5000, 9000}}}) && vias(d, *w, "kept") == (Vias{{"flat N", {5, 905}}}));
  const auto patch = w->patches(w->find(d.find_net("kept")));
  CHECK(patch.size() == 1 && patch[0] == (WirePatch{550, 760, -10, -20, 30, 40, 1, D}));

  // Written and read again: DEF, then .hdb.
  const std::string base = (std::filesystem::temp_directory_path() / "hermes_test_wires").string();
  DefWriteOptions wo;
  wo.wires = w.get();
  write_def(d, base + ".def", wo);
  std::shared_ptr<StoredWires> w2;
  o.wires = &w2;
  const Design e = read_def(base + ".def", lib, &rep, o);
  CHECK(rep.num_warnings == 0 && w2 && e.via_types()->find("unused") < 0);
  if (w2) CHECK(w->same_wires(*w2, match_via_types(*d.via_types(), *e.via_types())) && vias(e, *w2, "plain") == vias(d, *w, "plain"));
  SaveOptions so;
  so.wires = w.get();
  save_design(d, base + ".hdb", so);
  std::shared_ptr<StoredWires> w3;
  LoadOptions lo;
  lo.wires = &w3;
  const Design h = load_design(base + ".hdb", lo);
  CHECK(w3 && w->same_wires(*w3) && rows(h, *w3) == want && w3->patches(w3->find(d.find_net("kept"))).size() == 1);
  // Who does not ask gets none, and files without wires load.
  CHECK(load_design(base + ".hdb").num_nets() == 5);
  save_design(d, base + ".hdb");
  load_design(base + ".hdb", lo);
  CHECK(!w3);
  const Design off = read_def_string(text, lib, &rep);
  CHECK(rep.num_warnings == 1 && rep.num_routed_nets == 0 && off.num_nets() == 5);

  // A wire that is no more like the plain one it was compared with.
  StoredWires other(w->from(), w->vertical());
  for (std::size_t i = 0; i < w->nets().size(); ++i) other.add_net(*w, i, false);
  CHECK(other.same_wires(*w) && other.memory_bytes() > 0);
  other.add(WirePatch{1, 2, 3, 4, 5, 6, 0, D});
  CHECK(!other.same_wires(*w) && !w->same_wires(other));

  // Columns that do not fit together.
  const auto bad = [&](auto&& change) {
    StoredWires::Data x = w->data();
    change(x);
    try {
      StoredWires s(std::move(x), 5, 2);
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  CHECK(!bad([](auto&) {}));
  CHECK(bad([](auto& x) { x.nets[1].net = x.nets[0].net; }) && bad([](auto& x) { x.nets.back().net = 5; }) && bad([](auto& x) { x.nets[1].wire = 100; }));
  CHECK(bad([](auto& x) { x.wires[3].layer = 2; }) && bad([](auto& x) { x.vias[0].hi = 0; }) && bad([](auto& x) { x.patches[0].layer = 9; }) && bad([](auto& x) { x.wire_marks.pop_back(); }));

  // The wires of a net from many threads' parts, a wire longer than one record holds.
  std::string big = "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 60000000 60000000 ) ;\nNETS 20000 ;\n";
  for (int i = 0; i < 20000; ++i) {
    const std::string y = std::to_string(100 + i);
    big += "- n" + std::to_string(i) + (i % 3 ? " + ROUTED" : " + FIXED") + " metal1 ( 0 " + y + (i % 7 ? " )" : " 5 )") + " ( 40000000 * ) flat" + (i % 5 ? "" : " S") + " ( * 7 ) ;\n";
  }
  o.wires = &w;
  const Design many = read_def_string(big + "END NETS\nEND DESIGN\n", lib, &rep, o);
  CHECK(w && rep.num_wires == 40000 && rep.num_vias == 20000 && w->nets().size() == 20000 && w->totals().nets[2] == 6667 && rep.num_warnings == 0);
  wo.wires = w.get();
  write_def(many, base + ".def", wo);
  o.wires = &w2;
  const Design again = read_def(base + ".def", lib, &rep, o);
  CHECK(w && w2 && w->same_wires(*w2, match_via_types(*many.via_types(), *again.via_types())));
  std::filesystem::remove(base + ".def");
  std::filesystem::remove(base + ".hdb");
}

// Rules of cut layers, vias made from them and vias checked against them.
void test_via_rules() {
  LefLibrary lib;
  read_lef_string(
      "UNITS DATABASE MICRONS 1000 ; END UNITS\nMANUFACTURINGGRID 0.005 ;\n"
      "LAYER M1 TYPE ROUTING ; DIRECTION HORIZONTAL ; WIDTH 0.1 ; SPACING 0.1 ; PITCH 0.2 ; END M1\n"
      "LAYER V1 TYPE CUT ; WIDTH 0.1 ; SPACING 0.12 ; SPACING 0.2 ADJACENTCUTS 3 WITHIN 0.15 ; ENCLOSURE BELOW 0.03 0 ; ENCLOSURE ABOVE 0.02 0.01 ;\n"
      "  ENCLOSURE ABOVE 0.05 0.05 WIDTH 0.5 ; ARRAYSPACING CUTSPACING 0.2 ARRAYCUTS 3 SPACING 0.3 ; RESISTANCE 4 ; END V1\n"
      "LAYER M2 TYPE ROUTING ; DIRECTION VERTICAL ; WIDTH 0.1 ; MINWIDTH 0.08 ; MAXWIDTH 1.0 ; MINIMUMCUT 2 WIDTH 0.3 WITHIN 0.1 FROMBELOW ; SPACING 0.1 ; PITCH 0.2 ; END M2\n"
      "LAYER V2 TYPE CUT ;\n"
      "  PROPERTY LEF58_SPACINGTABLE \"SPACINGTABLE DEFAULT 0.1 CUTCLASS A B A - - 0.12 0.14 B 0.12 0.14 - 0.2 ;\" ;\n"
      "  PROPERTY LEF58_CUTCLASS \"CUTCLASS A WIDTH 0.1 ; CUTCLASS B WIDTH 0.1 LENGTH 0.2 CUTS 2 ORIENT HORIZONTAL ;\" ;\n"
      "  PROPERTY LEF58_ENCLOSURE \"ENCLOSURE CUTCLASS A EOL 0.15 0.04 0.0 ; ENCLOSURE CUTCLASS B END 0.05 SIDE 0.0 ;\" ; END V2\n"
      "LAYER M3 TYPE ROUTING ; DIRECTION HORIZONTAL ; WIDTH 0.1 ; SPACING 0.1 ; PITCH 0.2 ;\n"
      "  PROPERTY LEF58_WIDTHTABLE \"WIDTHTABLE 0.1 0.2 ;\" ; PROPERTY LEF58_RIGHTWAYONGRIDONLY \"RIGHTWAYONGRIDONLY ;\" ; END M3\n"
      "VIARULE G1 GENERATE DEFAULT LAYER M1 ; ENCLOSURE 0.03 0 ; WIDTH 0.1 TO 0.4 ; LAYER M2 ; ENCLOSURE 0.02 0.01 ; LAYER V1 ; RECT -0.05 -0.05 0.05 0.05 ; SPACING 0.22 BY 0.24 ; END G1\n"
      "VIARULE turn LAYER M1 ; DIRECTION HORIZONTAL ; WIDTH 0.1 TO 0.4 ; LAYER M2 ; DIRECTION VERTICAL ; WIDTH 0.1 TO 0.4 ; VIA own ; END turn\n"
      "VIA own DEFAULT LAYER M1 ; RECT -0.08 -0.05 0.08 0.05 ; LAYER V1 ; RECT -0.05 -0.05 0.05 0.05 ; LAYER M2 ; RECT -0.06 -0.07 0.06 0.07 ; END own\n"
      "VIA close LAYER V1 ; RECT -0.15 -0.05 -0.05 0.05 ; RECT 0.05 -0.05 0.15 0.05 ; LAYER M1 ; RECT -0.2 -0.1 0.2 0.1 ; LAYER M2 ; RECT -0.2 -0.1 0.2 0.1 ; END close\n",
      lib, "rules.lef");
  Design d = read_def_string("VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\nDIEAREA ( 0 0 ) ( 9000 9000 ) ;\nEND DESIGN\n", lib);
  CHECK(d.via_types() != nullptr);
  if (!d.via_types()) return;
  const auto cl = d.via_types()->cut_layers();
  CHECK(cl.size() == 2 && d.via_types()->grid() == 5 && d.via_types()->rules().size() == 1);
  const CutRules &v1 = cl[0].rules, &v2 = cl[1].rules;
  CHECK(v1.width == 100 && v1.spacings.size() == 2 && v1.spacings[1].adjacent == 3 && v1.spacings[1].within == 150 && v1.enclosures.size() == 3);
  CHECK(v1.enclosures[0].below && !v1.enclosures[0].above && v1.enclosures[2].min_width == 500 && v1.not_applied == std::vector<std::string>({"ARRAYSPACING"}));
  CHECK(v2.classes.size() == 2 && v2.classes[1].length == 200 && v2.classes[1].cuts == 2 && v2.not_applied.empty());
  CHECK(v2.tables.size() == 1 && v2.tables[0].apart == std::vector<Dbu>({100, 120, 120, 100}) && v2.tables[0].facing == std::vector<Dbu>({100, 140, 140, 200}));
  CHECK(v2.enclosures.size() == 2 && v2.enclosures[0].kind == CutEnclosure::Kind::LineEnd && v2.enclosures[1].kind == CutEnclosure::Kind::EndSide);
  const ViaRule g = d.via_types()->rules()[0];
  CHECK(g.name == "G1" && g.is_default && g.cut_layer == 0 && g.pitch_y == 240 && g.metal[0].a == 30 && g.metal[0].max_width == 400 && g.metal[1].layer == 1);
  const RoutingLayer m2 = d.routing_layers()[1], m3 = d.routing_layers()[2];
  CHECK(m2.min_width == 80 && m2.max_width == 1000 && m2.min_cuts == std::vector<RoutingLayer::MinCuts>({{2, 300, true, false}}));
  CHECK(m3.width_table == std::vector<Dbu>({100, 200}) && m3.right_way_only);

  // The .hdb keeps the rules.
  const std::string path = (std::filesystem::temp_directory_path() / "hermes_test_via_rules.hdb").string();
  save_design(d, path);
  const Design back = load_design(path);
  std::filesystem::remove(path);
  CHECK(back.via_types() && std::ranges::equal(back.via_types()->cut_layers(), cl) && std::ranges::equal(back.via_types()->rules(), d.via_types()->rules()) && back.via_types()->grid() == 5);
  CHECK(back.routing_layers()[1].min_cuts == m2.min_cuts && back.routing_layers()[1].max_width == 1000 && back.routing_layers()[2].width_table == m3.width_table);

  const auto pads = [&](const char* name) {
    const std::int32_t i = d.via_types()->find(name);
    return i < 0 ? std::vector<Rect>{} : std::vector<Rect>{(*d.via_types())[i].pads[0].box, (*d.via_types())[i].pads[1].box};
  };
  const ViaGenerateResult r = generate_vias(d, {});
  CHECK(r.layers.size() == 2 && r.made + r.existing + r.not_needed + r.rejected == r.layers[0].tried.size() + r.layers[1].tried.size());
  // One of the shapes is the LEF's own via; `close` breaks the spacing.
  CHECK(r.existing == 1 && d.via_types()->find("V1_1x1_HV") == -1 && pads("V1_1x1_HH") == std::vector<Rect>({{-80, -50, 80, 50}, {-70, -60, 70, 60}}));
  CHECK(r.layers[0].input_types == 2 && r.layers[0].broken.size() == 1 && r.layers[0].broken[0].check.fault == ViaFault::CutSpacing);
  const std::int32_t two = d.via_types()->find("V1_2x1_HH");
  CHECK(two >= 0 && (*d.via_types())[two].cuts == std::vector<Rect>({{-160, -50, -60, 50}, {60, -50, 160, 50}}) && d.via_types()->resistance(two) == 2.0);
  // V2: metal up on M3 only along the layer; class B lies flat and reaches 0.05 past its ends.
  CHECK(pads("V2_1x1_A_VH") == std::vector<Rect>({{-50, -90, 50, 90}, {-90, -50, 90, 50}}) && pads("V2_1x1_A_VV").empty());
  CHECK(pads("V2_1x1_B_h_HH") == std::vector<Rect>({{-150, -50, 150, 50}, {-150, -50, 150, 50}}) && d.via_types()->find("V2_1x1_B_v_VH") == -1);
  for (const ViaType& t : d.via_types()->all())
    if (t.source == ViaSource::Generated) CHECK(check_via(t, *d.via_types(), d.routing_layers(), 1000).ok());

  // Again: nothing new. Limits and unknown names.
  const std::size_t n = d.via_types()->size();
  const ViaGenerateResult again = generate_vias(d, {});
  CHECK(again.made == 0 && again.existing == r.made + r.existing && d.via_types()->size() == n);
  const ViaGenerateResult b = generate_vias(d, {"", "B", 1});
  CHECK(b.layers.size() == 1 && b.layers[0].cut_layer == 1 && b.layers[0].tried.empty() && b.layers[0].notes.size() == 1);
  CHECK(generate_vias(d, {"V1", "", 4}).made > 0);
  for (const ViaGenerateRequest& q : {ViaGenerateRequest{"V9", "", 2}, ViaGenerateRequest{"V1", "A", 2}}) {
    bool threw = false;
    try { generate_vias(d, q); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
  }

  const auto fault = [&](std::vector<Rect> cuts, Rect lo, Rect hi) {
    ViaType t;
    t.cut_layer = 0, t.cuts = std::move(cuts), t.pads = {{0, lo}, {1, hi}};
    return check_via(t, *d.via_types(), d.routing_layers(), 1000).fault;
  };
  const Rect c{-50, -50, 50, 50}, lo{-80, -50, 80, 50}, hi{-60, -70, 60, 70};
  CHECK(fault({c}, lo, hi) == ViaFault::None && fault({{-40, -50, 50, 50}}, lo, hi) == ViaFault::CutSize);
  CHECK(fault({c}, {-70, -50, 70, 50}, hi) == ViaFault::Enclosure && fault({c}, lo, {-60, -72, 60, 72}) == ViaFault::Grid);
  CHECK(fault({c}, lo, {-600, -600, 600, 600}) == ViaFault::MetalWidth && fault({c}, lo, {-160, -160, 160, 160}) == ViaFault::MinCuts);
  // Wide metal needs 0.05 all around.
  const std::vector<Rect> pair{{-160, -50, -60, 50}, {60, -50, 160, 50}};
  CHECK(fault(pair, {-190, -50, 190, 50}, {-190, -250, 190, 250}) == ViaFault::None && fault(pair, {-190, -50, 190, 50}, {-190, -260, 340, 260}) == ViaFault::Enclosure);
  // Three neighbors within 0.15: 0.12 is no longer enough.
  std::vector<Rect> cross{c};
  for (const auto& [x, y] : {std::pair<Dbu, Dbu>{220, 0}, {-220, 0}, {0, 220}}) cross.push_back({x - 50, y - 50, x + 50, y + 50});
  CHECK(fault(cross, {-300, -300, 300, 300}, {-300, -300, 300, 320}) == ViaFault::CutSpacing);
}

void test_pg_network() {
  const LefLibrary lib = sample_lib();
  const std::string def =
      "VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 2000 ;\nDIEAREA ( 0 0 ) ( 100000 100000 ) ;\n"
      "VIAS 2 ;\n- big + RECT metal1 ( -300 -200 ) ( 300 200 ) + RECT metal2 ( -200 -400 ) ( 200 400 ) ;\n"
      "- gen + VIARULE r + CUTSIZE 100 100 + LAYERS metal1 via1 metal2 + CUTSPACING 100 100\n"
      "  + ENCLOSURE 50 20 10 60 + ROWCOL 2 3 ;\nEND VIAS\n"
      "SPECIALNETS 2 ;\n"
      "- VDD ( * VDD ) + USE POWER\n"
      "  + ROUTED metal1 400 + SHAPE FOLLOWPIN ( 0 4000 ) ( 50000 * )\n"
      "    NEW metal2 1000 + SHAPE STRIPE ( 8000 0 ) ( * 60000 )\n"
      "    NEW metal1 0 + SHAPE STRIPE ( 8000 4000 ) big\n"
      "    NEW metal1 0 ( 20000 4000 ) gen\n"
      "  + RECT metal2 ( 100 200 ) ( 300 400 ) ;\n"
      "- VSS + USE GROUND + ROUTED metal1 0 ( 8000 9000 ) via12 DO 3 BY 2 STEP 1000 2000 ;\n"
      "END SPECIALNETS\nEND DESIGN\n";
  DefReadReport rep;
  Design d = read_def_string(def, lib, &rep, {}, "pg.def");
  CHECK(rep.num_warnings == 0);
  const auto pg = d.pg();
  CHECK(pg != nullptr);
  if (!pg) return;
  CHECK(pg->nets.size() == 2 && rep.num_pg_wires == 3 && rep.num_pg_vias == 8);
  const auto wire = [&](const Rect& r, int layer) {
    int n = 0;
    for (const auto& w : pg->wires) n += w.box.xlo == r.xlo && w.box.ylo == r.ylo && w.box.xhi == r.xhi && w.box.yhi == r.yhi && w.layer == layer;
    return n;
  };
  CHECK(wire({0, 3800, 50000, 4200}, 0) == 1);
  CHECK(wire({7500, 0, 8500, 60000}, 1) == 1);
  CHECK(wire({100, 200, 300, 400}, 1) == 1);
  const auto pad = [&](const char* via, int layer) {
    const std::int32_t t = d.via_types()->find(via);
    if (t >= 0)
      for (const auto& p : (*d.via_types())[t].pads)
        if (p.layer == layer) return p.box;
    return Rect{};
  };
  const auto same = [](const Rect& a, const Rect& b) { return a.xlo == b.xlo && a.ylo == b.ylo && a.xhi == b.xhi && a.yhi == b.yhi; };
  CHECK(same(pad("big", 1), {-200, -400, 200, 400}));
  CHECK(same(pad("gen", 0), {-300, -170, 300, 170}));  // 3 x 2 cuts of 100, 100 apart, enclosure 50 / 20.
  CHECK(same(pad("gen", 1), {-260, -210, 260, 210}));
  int vss = 0;
  for (const auto& v : pg->vias) vss += pg->nets[static_cast<std::size_t>(v.net)].name == "VSS" && v.at.x >= 8000 && v.at.x <= 10000 && (v.at.y == 9000 || v.at.y == 11000);
  CHECK(vss == 6);
  // Rules: the plain ENDOFLINE wins over the PARALLELEDGE one.
  const auto& L = d.routing_layers();
  CHECK(L[0].eol_spacing == 240 && L[1].eol_spacing == 260);
  CHECK(std::abs(L[0].min_area - 80000.0) < 1e-3 && L[0].min_wire_length(200) == 400);

  // Copies share it; a design file keeps it.
  const Design copy = d;
  CHECK(copy.pg() == pg);
  const std::string path = (std::filesystem::temp_directory_path() / "hermes_test_pg.hdb").string();
  save_design(d, path);
  const Design e = load_design(path);
  std::filesystem::remove(path);
  CHECK(e.pg() && e.pg()->wires.size() == 3 && e.pg()->vias.size() == 8 && e.pg()->nets.size() == 2);
  CHECK(e.pg() && same(e.pg()->wires[0].box, pg->wires[0].box));
  CHECK(e.via_types() && std::ranges::equal(e.via_types()->all(), d.via_types()->all()));
  CHECK(e.routing_layers()[1].eol_spacing == 260 && e.routing_layers()[0].min_area == L[0].min_area);

  // Missing rules are reported.
  LefLibrary bare;
  read_lef_string("UNITS DATABASE MICRONS 2000 ; END UNITS\nLAYER metal1 TYPE ROUTING ; DIRECTION HORIZONTAL ; PITCH 0.2 ; WIDTH 0.1 ; END metal1\n", bare, "bare.lef");
  read_def_string("DESIGN t ;\nUNITS DISTANCE MICRONS 2000 ;\nDIEAREA ( 0 0 ) ( 100 100 ) ;\nSPECIALNETS 1 ;\n- VDD + ROUTED metal1 400 ( 0 0 ) ( 100 * ) ;\nEND SPECIALNETS\nEND DESIGN\n", bare, &rep);
  CHECK(rep.num_warnings == 2);
}

void test_flow_on_sample() {
  const LefLibrary lib = sample_lib();
  Design d = read_def(kData + "/sample.def", lib);
  FlowOptions opts;
  opts.placer.max_iterations = 20;
  opts.router.grid_x = opts.router.grid_y = 8;
  const FlowReport r = run_flow(d, opts);
  CHECK(r.placement.iterations > 0 && r.placement.iterations <= 20);  // May stop early.
  CHECK(r.global_route.wirelength > 0);
  CHECK(d.cell(find_cell(d, "ram0")).loc == (Point{40000, 40000}));  // Fixed.
}

std::string slurp(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), {}};
}

/// Same objects under the same ids, same names, same floorplan.
bool same_design(const Design& a, const Design& b) {
  bool ok = a.name() == b.name() && a.die() == b.die() && a.row_height() == b.row_height() &&
            a.dbu_per_micron() == b.dbu_per_micron() && a.num_cells() == b.num_cells() && a.num_nets() == b.num_nets() &&
            a.num_pins() == b.num_pins() && std::ranges::equal(a.io_pins(), b.io_pins()) &&
            std::ranges::equal(a.cell_master_ids(), b.cell_master_ids()) &&
            std::ranges::equal(a.pin_name_ids(), b.pin_name_ids()) && a.rows().size() == b.rows().size() &&
            a.tracks().size() == b.tracks().size() && a.routing_layers().size() == b.routing_layers().size();
  if (!ok) return false;
  for (const auto& [x, y] : {std::pair{&a.cell_names(), &b.cell_names()}, std::pair{&a.net_names(), &b.net_names()},
                             std::pair{&a.pin_names(), &b.pin_names()}, std::pair{&a.master_names(), &b.master_names()},
                             std::pair{&a.site_names(), &b.site_names()}})
    ok &= std::ranges::equal(x->chars(), y->chars()) && std::ranges::equal(x->offsets(), y->offsets());
  for (Id c = 0; c < static_cast<Id>(a.num_cells()); ++c) {
    const Cell &x = a.cell(c), &y = b.cell(c);
    ok &= x.bbox() == y.bbox() && x.orient == y.orient && x.is_macro == y.is_macro && x.fixed == y.fixed &&
          x.placed == y.placed && x.removed == y.removed && std::ranges::equal(a.cell_pins(c), b.cell_pins(c));
  }
  for (Id n = 0; n < static_cast<Id>(a.num_nets()); ++n)
    ok &= a.net(n).weight == b.net(n).weight && a.net(n).rule == b.net(n).rule && std::ranges::equal(a.net_pins(n), b.net_pins(n));
  for (Id p = 0; p < static_cast<Id>(a.num_pins()); ++p) {
    const Pin &x = a.pin(p), &y = b.pin(p);
    ok &= x.cell == y.cell && x.net == y.net && x.offset == y.offset && x.dir == y.dir;
    ok &= a.pin_shapes() && b.pin_shapes() && x.shape >= 0 && std::ranges::equal(a.pin_shapes()->of(x.shape), b.pin_shapes()->of(y.shape));
  }
  for (std::size_t r = 0; r < a.rows().size(); ++r)
    ok &= a.rows()[r].origin == b.rows()[r].origin && a.rows()[r].num_sites == b.rows()[r].num_sites &&
          a.rows()[r].orient == b.rows()[r].orient && a.rows()[r].site == b.rows()[r].site;
  for (std::size_t t = 0; t < a.tracks().size(); ++t)
    ok &= a.tracks()[t].layer == b.tracks()[t].layer && a.tracks()[t].count == b.tracks()[t].count;
  return ok;
}

void test_big_design() {
  const auto dir = std::filesystem::temp_directory_path() / "hermes_big_design_test";
  for (const std::int64_t n : {std::int64_t{1000}, std::int64_t{7000}, std::int64_t{230000}}) {
    BigDesignOptions o;
    o.instances = n;
    o.hdb = true;
    const BigDesignStats st = write_big_design((dir / "a").string(), o);
    DefReadReport rep;
    const Design d = read_lef_def({(dir / "a/design.lef").string()}, (dir / "a/design.def").string(), &rep);
    CHECK(rep.num_warnings == 0);
    // The .hdb, written without a Design, is the same design.
    CHECK(same_design(d, load_design((dir / "a/design.hdb").string())));
    CHECK(!std::filesystem::exists(dir / "a/design.sample.def"));
    CHECK(static_cast<std::int64_t>(d.num_cells()) == n);
    CHECK(static_cast<std::int64_t>(d.num_nets()) == st.nets);
    CHECK(static_cast<std::int64_t>(d.num_pins()) == st.pins);
    CHECK(n < 200000 || st.macros > 0);
    // One driver per net, listed first; every input pin used once.
    std::set<std::pair<Id, std::string>> seen;
    bool one_driver = true, unique = true;
    for (Id i = 0; i < static_cast<Id>(d.num_nets()); ++i) {
      const auto pins = d.net_pins(i);
      one_driver &= pins.size() >= 2;
      for (std::size_t k = 0; k < pins.size(); ++k) {
        const Pin& p = d.pin(pins[k]);
        one_driver &= (p.dir == PinDir::Output) == (k == 0);
        unique &= seen.emplace(p.cell, d.pin_name(pins[k])).second;
      }
    }
    CHECK(one_driver);
    CHECK(unique);
    // No combinational loops: peel cells whose inputs all come from flops,
    // macros, ports or peeled cells.
    std::vector<int> open(d.num_cells(), 0);
    auto comb = [&](Id c) { return c != kInvalidId && !d.cell(c).is_macro && d.cell_master(c) != "DFF_X1"; };
    std::vector<Id> ready;
    for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c) {
      if (!comb(c)) continue;
      for (Id p : d.cell_pins(c))
        if (d.pin(p).dir == PinDir::Input) open[static_cast<std::size_t>(c)] += comb(d.pin(d.net_pins(d.pin(p).net)[0]).cell);
      if (!open[static_cast<std::size_t>(c)]) ready.push_back(c);
    }
    while (!ready.empty()) {
      const Id c = ready.back();
      ready.pop_back();
      for (Id p : d.cell_pins(c)) {
        if (d.pin(p).dir != PinDir::Output) continue;
        for (Id q : d.net_pins(d.pin(p).net)) {
          const Pin& s = d.pin(q);
          if (s.dir == PinDir::Input && comb(s.cell) && --open[static_cast<std::size_t>(s.cell)] == 0) ready.push_back(s.cell);
        }
      }
    }
    CHECK(std::count_if(open.begin(), open.end(), [](int v) { return v != 0; }) == 0);
    // Legal placement: on rows and sites, no overlaps.
    std::vector<Rect> boxes;
    bool on_grid = true;
    const Row& r0 = d.rows()[0];
    for (const Cell& c : d.cells()) {
      boxes.push_back(c.bbox());
      on_grid &= (c.loc.x - r0.origin.x) % r0.site_width == 0 && (c.loc.y - r0.origin.y) % r0.site_height == 0;
      on_grid &= c.loc.x >= d.die().xlo && c.loc.y >= d.die().ylo && c.bbox().xhi <= d.die().xhi && c.bbox().yhi <= d.die().yhi;
    }
    CHECK(on_grid);
    std::vector<std::pair<Point, Dbu>> spans;  // (row y, x) -> xhi, macros cut into rows
    for (const Rect& b : boxes)
      for (Dbu y = b.ylo; y < b.yhi; y += r0.site_height) spans.push_back({{y, b.xlo}, b.xhi});
    std::sort(spans.begin(), spans.end(), [](const auto& a, const auto& b) {
      return a.first.x != b.first.x ? a.first.x < b.first.x : a.first.y < b.first.y;
    });
    bool overlap = false;
    for (std::size_t i = 1; i < spans.size(); ++i)
      overlap |= spans[i].first.x == spans[i - 1].first.x && spans[i].first.y < spans[i - 1].second;
    CHECK(!overlap);
  }
  // Same bytes with any thread count; another seed differs.
  BigDesignOptions o;
  o.instances = 230000;
  {
    par::ThreadLimit one(1);
    write_big_design((dir / "b").string(), o);
  }
  CHECK(slurp((dir / "a/design.def").string()) == slurp((dir / "b/design.def").string()));
  o.seed = 2;
  write_big_design((dir / "b").string(), o);
  CHECK(slurp((dir / "a/design.def").string()) != slurp((dir / "b/design.def").string()));
  std::filesystem::remove_all(dir);
}

}  // namespace

void test_library_cells() {
  Design d = read_def(kData + "/sample.def", sample_lib());
  CHECK(d.library() != nullptr);
  if (!d.library()) return;
  const Id inv = d.master_names().find("INV"), nand = d.master_names().find("NAND2");
  CHECK(d.library()->find(inv) && d.library()->find(nand));
  CHECK(d.library()->find(d.master_names().find("RAM")) == nullptr);
  // The library agrees with what the reader gave every cell.
  for (Id c = 0; c < static_cast<Id>(d.num_cells()); ++c) {
    const Id m = d.cell_master_ids()[static_cast<std::size_t>(c)];
    const CellLibrary::Master* x = d.library()->find(m);
    const int slot = CellLibrary::slot(d.cell(c).orient);
    if (!x || slot < 0) continue;
    CHECK(x->width == d.cell(c).width && x->height == d.cell(c).height);
    CHECK(d.can_swap_master(c, m));
    for (Id p : d.cell_pins(c))
      for (const auto& q : d.library()->pins_of(*x))
        if (q.name == d.pin_name_ids()[static_cast<std::size_t>(p)]) {
          CHECK(q.at[static_cast<std::size_t>(slot)] == d.pin(p).offset);
          CHECK(q.shape[static_cast<std::size_t>(slot)] == d.pin(p).shape);
        }
  }
  d.set_tracking(true);
  d.flush();
  // An added cell, a swap and a layer range, then back.
  const std::size_t nc = d.num_cells(), np = d.num_pins();
  {
    Transaction t(d);
    const Id c = d.add_library_cell("opt_1", inv, {1000, 2000}, Orient::FS);
    CHECK(d.cell_master(c) == "INV" && d.cell(c).placed && d.cell_pins(c).size() == d.library()->pins_of(*d.library()->find(inv)).size());
    d.set_net_layers(0, 1, 1);
    CHECK(d.net(0).min_layer == 1 && d.net(0).has_layers());
    t.rollback();
  }
  CHECK(d.num_cells() == nc && d.num_pins() == np && !d.net(0).has_layers());
  d.flush();
  bool swapped = false;
  for (Id c = 0; c < static_cast<Id>(nc) && !swapped; ++c) {
    if (d.cell_master(c) != "INV" || !d.can_swap_master(c, nand)) continue;
    const Cell before = d.cell(c);
    std::vector<Pin> pins;
    for (Id p : d.cell_pins(c)) pins.push_back(d.pin(p));
    Transaction t(d);
    d.swap_master(c, nand);
    CHECK(d.cell_master(c) == "NAND2" && d.cell(c).width == d.library()->find(nand)->width);
    CHECK(d.pending().masters.test(c) && !d.pending().structure && !d.pending().floorplan);
    t.rollback();
    CHECK(d.cell_master(c) == "INV" && d.cell(c).width == before.width);
    std::size_t i = 0;
    for (Id p : d.cell_pins(c)) {
      CHECK(d.pin(p).offset == pins[i].offset && d.pin(p).shape == pins[i].shape);
      ++i;
    }
    swapped = true;
  }
  CHECK(swapped);
  // NAND2 has no way to stand in for a cell with other pins.
  for (Id c = 0; c < static_cast<Id>(nc); ++c)
    if (d.cell_master(c) == "NAND2" && d.cell_pins(c).size() == 3) CHECK(!d.can_swap_master(c, inv));
  // Saved and loaded again.
  d.set_net_layers(1, 0, 1);
  d.set_net_layers(2, 1, 1, LayersBy::Hermes);
  CHECK(d.net(1).user_layers() && d.net(2).has_layers() && !d.net(2).user_layers());
  {
    Transaction t(d);
    d.set_net_layers(1, 0, 1, LayersBy::Hermes);  // only who gave them
    d.set_net_layers(2, -1, -1, LayersBy::GivenUp);
    CHECK(!d.net(1).user_layers() && !d.net(2).has_layers() && d.net(2).layers_by == LayersBy::GivenUp);
    t.rollback();
  }
  CHECK(d.net(1).user_layers() && d.net(2).has_layers() && !d.net(2).user_layers());
  const auto file = (std::filesystem::temp_directory_path() / "hermes_library_test.hdb").string();
  save_design(d, file);
  const Design e = load_design(file);
  std::filesystem::remove(file);
  CHECK(e.net(1).user_layers() && e.net(2).has_layers() && !e.net(2).user_layers());
  CHECK(e.net(1).min_layer == 0 && e.net(1).max_layer == 1 && !e.net(0).has_layers());
  CHECK(e.library() && e.library()->masters.size() == d.library()->masters.size() && e.library()->pins.size() == d.library()->pins.size());
  if (e.library())
    for (std::size_t i = 0; i < std::min(e.library()->pins.size(), d.library()->pins.size()); ++i)
      CHECK(e.library()->pins[i].name == d.library()->pins[i].name && e.library()->pins[i].at == d.library()->pins[i].at && e.library()->pins[i].shape == d.library()->pins[i].shape);
}

int main() {
  // Engine progress goes to the log; keep test output to pass/fail lines.
  hermes::log::console_sink()->set_level(hermes::log::Level::Error);
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"lef_library", test_lef_library},
      {"def_design", test_def_design},
      {"orient_offset", test_orient_offset_roundtrip},
      {"pin_shapes", test_pin_shapes},
      {"errors", test_errors},
      {"cell_edge_rules", test_cell_edge_rules},
      {"pad_ring_is_fixed", test_pad_ring_is_fixed},
      {"reserved_layers", test_reserved_layers},
      {"routing_blockages", test_routing_blockages},
      {"soft_blockages", test_soft_blockages},
      {"via_default", test_via_default},
      {"via_types", test_via_types},
      {"via_rules", test_via_rules},
      {"signal_wires", test_signal_wires},
      {"pg_network", test_pg_network},
      {"obstructions", test_obstructions},
      {"flow_on_sample", test_flow_on_sample},
      {"big_design", test_big_design},
      {"library_cells", test_library_cells},
  };
  for (const auto& [name, fn] : tests) {
    const int before = g_failures;
    try {
      fn();
    } catch (const std::exception& e) {
      std::fprintf(stderr, "  exception: %s\n", e.what());
      ++g_failures;
    }
    std::printf("[%s] %s\n", g_failures == before ? " OK " : "FAIL", name.c_str());
  }
  std::printf("%zu tests, %d failures\n", tests.size(), g_failures);
  return g_failures == 0 ? 0 : 1;
}
