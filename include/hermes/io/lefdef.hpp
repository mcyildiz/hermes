#pragma once

// LEF/DEF readers that fill a hermes::Design.
//
// Scope: what placement needs from ISPD 2015 / ICCAD 2015 style benchmarks.
//   LEF: UNITS, routing LAYERs (direction, pitch, offset, width, spacing, RC),
//        NONDEFAULTRULE (layer widths and spacings), the cell edge spacing
//        properties (LEF58_CELLEDGESPACINGTABLE, LEF58_EDGETYPE for left and
//        right edges), SITE (size), MACRO (class, size, origin, pin direction/use and
//        pin shapes, OBS), USEMINSPACING OBS, cut LAYERs with their rules (sizes, spacing,
//        enclosure), VIA (cuts and metal) and VIARULE GENERATE:
//        Design::via_types(). Other technology sections are skipped.
//        OBS and power/ground pins become Design::master_shapes().
//   DEF: DESIGN, UNITS, DIEAREA, ROW, TRACKS, NONDEFAULTRULES (layer widths and
//        spacings), COMPONENTS, PINS, NETS (with WEIGHT,
//        NONDEFAULTRULE and, if asked for, their wires), VIAS and SPECIALNETS (power/ground wires, vias,
//        rectangles and polygons: Design::pg()). BLOCKAGES: soft and
//        hard placement ones and layers blocked over the whole die; a warning lists the
//        rest. Other sections (GCELLGRID, REGIONS, GROUPS, ...) are skipped.
//        Wires of NETS (DefReadOptions::wires, not part of the Design): all
//        that DEF 5.8 has, with status, via types, TAPER and TAPERRULE,
//        extensions, RECT and SUBNET. Not kept: STYLE and MASK numbers,
//        VIRTUAL connections, which have no metal, and diagonal wires; a
//        warning counts them.
//
// Conventions in the resulting Design:
//   * All geometry is in DEF database units (DEF `UNITS DISTANCE MICRONS`).
//     LEF microns are converted with that factor.
//   * Cell width/height and pin offsets reflect the component's DEF
//     orientation (E/W/FE/FW swap width and height).
//   * MACRO CLASS BLOCK becomes `is_macro`. FIXED/COVER components are `fixed`,
//     and so are placed I/O pads and pad-ring corners (LefMacro::is_io_ring).
//   * Top-level I/O pins have `cell == kInvalidId` and an absolute location.
//     Their direction is stored from the net's point of view: a DEF INPUT
//     port drives its net, so it is stored as PinDir::Output (and vice versa).
//   * Row height is the height of the site used by most ROWs.
//   * Only pins that appear in NETS are created (the DB has no unconnected
//     pins). Power/ground pins are therefore usually absent.
//   * Pins keep their shapes and layers (Design::pin_shapes()): LEF PORT
//     rectangles and polygons, DEF PINS layers of all ports. The library's
//     are stored once per macro pin and orientation in use.

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/io/common.hpp"
#include "hermes/route/wire_status.hpp"

namespace hermes::io {

/// Hash for string-keyed maps that accept std::string_view lookups.
struct StringHash {
  using is_transparent = void;
  std::size_t operator()(std::string_view s) const { return std::hash<std::string_view>{}(s); }
};
template <class V>
using StringMap = std::unordered_map<std::string, V, StringHash, std::equal_to<>>;

enum class PinUse : unsigned char { Signal, Clock, Power, Ground, Analog, Other };

/// Metal in a LEF MACRO: a rectangle, polygon or path (as rectangles), or a
/// via, in microns from the macro's lower-left corner.
struct LefShape {
  std::string layer;                 ///< Empty for a via.
  std::vector<double> points;        ///< x0 y0 x1 y1 ...: two corners, the corners of a polygon, or a via's place.
  std::string via;
  double spacing = -1.0;             ///< OBS LAYER ... SPACING (< 0 = not given).
  double design_rule_width = -1.0;   ///< OBS LAYER ... DESIGNRULEWIDTH (< 0 = not given).
};

struct LefPin {
  std::string name;
  PinDir dir = PinDir::Input;
  PinUse use = PinUse::Signal;
  /// Center of the bounding box of the pin's PORT shapes, in microns,
  /// relative to the macro's lower-left corner (ORIGIN already applied).
  double x = 0.0;
  double y = 0.0;
  bool has_shape = false;
  std::vector<LefShape> shapes;      ///< Power and ground pins only.
  /// The PORT rectangles (polygons and paths cut into rectangles), microns, same origin.
  struct Box {
    std::string layer;
    double xlo, ylo, xhi, yhi;
  };
  std::vector<Box> boxes;
};

struct LefMacro {
  std::string name;
  std::string cls;          ///< e.g. "CORE", "BLOCK", "PAD", "CORE TIEHIGH".
  double width = 0.0;       ///< Microns.
  double height = 0.0;
  /// Edge types of the left / right edge (PROPERTY LEF58_EDGETYPE). Usually
  /// one; a multi-height macro may give one per row or range.
  std::vector<std::string> left_edge_types, right_edge_types;
  std::vector<LefShape> obs;         ///< OBS.
  bool is_block() const { return cls.rfind("BLOCK", 0) == 0; }
  /// I/O pad or pad-ring corner: it belongs around the rows, never on them.
  bool is_io_ring() const {
    return cls.rfind("PAD", 0) == 0 || cls.rfind("ENDCAP TOP", 0) == 0 || cls.rfind("ENDCAP BOTTOM", 0) == 0;
  }

  const std::vector<LefPin>& pins() const { return pins_; }
  const LefPin* find_pin(std::string_view pin) const;
  /// Adds a pin, replacing an existing pin of the same name.
  void add_pin(LefPin p);

 private:
  std::vector<LefPin> pins_;
  StringMap<std::size_t> pin_index_;
};

struct LefSite {
  std::string name;
  double width = 0.0;       ///< Microns.
  double height = 0.0;
};

/// One statement of a LAYER, or of a LEF58 property in it, as words without
/// the ';'. The rules for vias stay like this until the DEF gives the unit.
struct LefStatement {
  std::string property;            ///< "LEF58_CUTCLASS"; empty for an ordinary statement.
  std::vector<std::string> words;
};

/// A routing layer from a technology LEF (LAYER ... TYPE ROUTING). Microns.
struct LefLayer {
  std::string name;
  bool horizontal = true;   ///< DIRECTION HORIZONTAL (else VERTICAL).
  double pitch = 0.0;       ///< PITCH in the preferred direction (of `PITCH x y`: y if horizontal, else x).
  double width = 0.0;       ///< WIDTH
  /// Minimum spacing of a default-width wire: the larger of an
  /// unconditional SPACING and the SPACINGTABLE entry for the default width at
  /// zero run length; without either the first conditional SPACING. 0 = none.
  double spacing = 0.0;
  /// SPACINGTABLE PARALLELRUNLENGTH in full (else empty): spacing of shapes
  /// wider than widths[i] with a run longer than lengths[j], by rows.
  std::vector<double> table_widths, table_lengths, table_spacing;
  /// SPACING ... ENDOFLINE that applies to a default-width wire: the largest
  /// one without further conditions, else the largest with PARALLELEDGE.
  /// Also read from LEF58_SPACING. 0 = none.
  double eol_spacing = 0.0;
  double min_area = 0.0;    ///< AREA, um^2 (0 = not given).
  std::string special;      ///< LEF58_TYPE (such as PADMETAL) or BACKSIDE; empty for ordinary metal.
  /// LEF58_RIGHTWAYONGRIDONLY or LEF58_RECTONLY: no wire against the preferred direction.
  bool right_way_only = false;
  double offset = -1.0;     ///< OFFSET in the preferred direction (< 0 = not given).
  double res_sq = -1.0;     ///< RESISTANCE RPERSQ, ohm/square (< 0 = not given).
  double cap_area = -1.0;   ///< CAPACITANCE CPERSQDIST, pF/um^2 (< 0 = not given).
  double cap_edge = -1.0;   ///< EDGECAPACITANCE, pF/um (< 0 = not given).
  std::vector<LefStatement> via_rules;  ///< MINWIDTH, MAXWIDTH, MINIMUMCUT, LEF58_WIDTHTABLE, ...
};

/// One entry of LEF58_CELLEDGESPACINGTABLE: minimum gap between a cell edge
/// of type `a` and one of type `b`, either way round.
struct LefEdgeSpacing {
  std::string a, b;               ///< "DEFAULT" = edges without a type.
  double spacing = 0.0;           ///< Microns.
  bool except_abutted = false;    ///< A gap of 0 is fine too.
  bool exact = false;             ///< Only a gap of exactly `spacing` is illegal.
};

/// LEF NONDEFAULTRULE: widths and spacings per layer. Microns, 0 = not given.
struct LefRule {
  struct Layer {
    std::string name;
    double width = 0.0, spacing = 0.0;
  };
  std::string name;
  std::vector<Layer> layers;
};

/// A cut layer from a technology LEF (LAYER ... TYPE CUT).
struct LefCutLayer {
  std::string name;
  double resistance = -1.0;  ///< RESISTANCE of one cut, ohm (< 0 = not given).
  std::vector<LefStatement> rules;  ///< WIDTH, SPACING, ENCLOSURE, LEF58_CUTCLASS, ...
};

/// VIARULE ... GENERATE. Microns.
struct LefViaRule {
  struct Layer {
    std::string name;
    double enclosure[2] = {-1, -1};   ///< < 0 = not given.
    double width[2] = {0, 0};         ///< WIDTH a TO b; 0 0 = any.
    double rect[4] = {0, 0, 0, 0};    ///< Of the cut.
    double spacing[2] = {0, 0};
    bool cut = false;                 ///< It has a RECT.
  };
  std::string name;
  bool is_default = false;
  std::vector<Layer> layers;
};

/// A via type (LEF VIA, DEF VIAS): its cuts and metal rectangles around the
/// origin, each under its layer's name. Microns in a LefLibrary, DBU while
/// reading a DEF.
struct LefVia {
  struct Shape {
    std::string layer;
    double xlo = 0, ylo = 0, xhi = 0, yhi = 0;
  };
  std::string name;
  std::vector<Shape> shapes;
  bool is_default = false;   ///< DEFAULT.
  double resistance = -1.0;  ///< RESISTANCE of the whole via, ohm (< 0 = not given).
  std::string rule;          ///< VIARULE it was generated by.
  bool has_pattern = false;  ///< PATTERN: some cuts of the array are missing. Not applied.
};

/// Cell library accumulated from one or more LEF files (e.g. tech.lef then
/// cells.lef). Later definitions of the same name replace earlier ones.
class LefLibrary {
 public:
  double database_microns = 0.0;   ///< LEF `UNITS DATABASE MICRONS` (0 if absent).
  /// USEMINSPACING OBS (default ON): obstructions need the layer's minimum
  /// spacing whatever their width; OFF: spacing as next to real metal.
  bool obs_min_spacing = true;
  /// Routing layers in LEF order (bottom to top). A later definition of the
  /// same name replaces the earlier one in place.
  std::vector<LefLayer> routing_layers;
  void add_routing_layer(LefLayer l);
  /// Non-default rules in LEF order; a later one of the same name replaces.
  std::vector<LefRule> rules;
  void add_rule(LefRule r);
  /// Cut layers in LEF order, likewise.
  std::vector<LefCutLayer> cut_layers;
  /// All layers that wires or vias can be on or end at, bottom to top.
  struct LayerRef {
    enum class Kind : unsigned char { Routing, Cut, Master } kind;  ///< Master: MASTERSLICE (poly, wells).
    std::string name;
  };
  std::vector<LayerRef> layer_order;
  void add_cut_layer(LefCutLayer l);
  void add_layer_ref(LayerRef::Kind kind, const std::string& name);
  /// Vias in LEF order; a later one of the same name replaces.
  std::vector<LefVia> vias;
  void add_via(LefVia v);
  const LefVia* find_via(std::string_view name) const;
  /// VIARULE ... GENERATE in LEF order, likewise.
  std::vector<LefViaRule> via_rules;
  void add_via_rule(LefViaRule r);
  double manufacturing_grid = 0.0;  ///< MANUFACTURINGGRID, microns (0 = not given).
  /// Cell edge spacing table (the last one read).
  std::vector<LefEdgeSpacing> edge_spacings;

  const LefMacro* find_macro(std::string_view name) const;
  const LefSite* find_site(std::string_view name) const;
  std::size_t num_macros() const { return macros_.size(); }
  std::size_t num_sites() const { return sites_.size(); }

  LefMacro& add_macro(LefMacro m);
  template <class F>
  void for_each_macro(F&& f) const {
    for (const auto& [name, m] : macros_) f(m);
  }
  LefSite& add_site(LefSite s);

 private:
  StringMap<std::size_t> via_index_;
  StringMap<LefMacro> macros_;
  StringMap<LefSite> sites_;
};

/// Parse LEF text into `lib`. `source` is used in error messages.
void read_lef_string(std::string_view text, LefLibrary& lib,
                     std::string_view source = "<lef>");
/// Parse a LEF file into `lib`.
void read_lef(const std::string& path, LefLibrary& lib);

struct DefReadReport {
  std::string design_name;
  double dbu_per_micron = 0.0;
  std::size_t num_components = 0;
  std::size_t num_macros = 0;
  std::size_t num_fixed = 0;
  std::size_t num_unplaced = 0;
  std::size_t num_io_pins = 0;
  std::size_t num_nets = 0;
  std::size_t num_ndr_nets = 0;      ///< Nets with a non-default routing rule.
  std::size_t num_pins = 0;          ///< Pins created in the Design.
  std::size_t num_rows = 0;
  std::size_t num_pg_wires = 0;      ///< Rails, straps, ... of SPECIALNETS (rectangles).
  std::size_t num_pg_vias = 0;
  std::size_t num_via_types = 0;     ///< Of the LEF and the DEF.
  std::size_t num_routed_nets = 0;   ///< Nets with wiring of their own (NETS ... + ROUTED, FIXED, COVER).
  std::size_t num_wires = 0;         ///< Of these nets.
  std::size_t num_vias = 0;
  std::size_t num_patches = 0;       ///< RECT.
  Dbu site_width = 0;                ///< Width of the majority row site.
  std::vector<std::string> warnings; ///< Capped at max_warnings.
  std::size_t num_warnings = 0;      ///< Total, including ones not stored.
};

struct DefReadOptions {
  /// If false, a component whose macro is not in the library is an error.
  /// If true, it becomes a zero-size cell and a warning is recorded.
  bool allow_unknown_macros = false;
  std::size_t max_warnings = 50;
  /// Where the wires of NETS go; null: they are skipped. Stays null inside if
  /// the DEF has none. Coordinates count from the die's lower left corner.
  /// FIXED and COVER wires are Fixed, the others Detailed.
  std::shared_ptr<StoredWires>* wires = nullptr;
};

/// Parse DEF text against `lib` and build a Design.
Design read_def_string(std::string_view text, const LefLibrary& lib,
                       DefReadReport* report = nullptr,
                       const DefReadOptions& opts = {},
                       std::string_view source = "<def>");
/// Parse a DEF file against `lib` and build a Design.
Design read_def(const std::string& path, const LefLibrary& lib,
                DefReadReport* report = nullptr, const DefReadOptions& opts = {});

/// Convenience: read every LEF in order, then the DEF.
Design read_lef_def(const std::vector<std::string>& lef_paths,
                    const std::string& def_path, DefReadReport* report = nullptr,
                    const DefReadOptions& opts = {});

struct DefWriteOptions {
  /// Master written for cells without one (e.g. read from Bookshelf):
  /// "<prefix><width>x<height>" in DBU.
  std::string missing_master_prefix = "HERMES_";
  /// Write nets (COMPONENTS and PINS only when false: a placement DEF).
  bool nets = true;
  /// The wires of nets, with status; null: none. Fixed ones are written as
  /// FIXED, detailed ones as ROUTED. Wires of the global router are left out,
  /// unless `global_wires`: they overlap, and whoever reads them takes them
  /// for detailed ones.
  const StoredWires* wires = nullptr;
  bool global_wires = false;
};

/// Writes the design as DEF 5.8: DIEAREA, ROW, COMPONENTS (PLACED / FIXED /
/// UNPLACED with orientation), PINS (top-level I/O pins, PLACED at their
/// location), NONDEFAULTRULES (rules that did not come from the LEF), NETS
/// (connectivity, + WEIGHT for weights != 1, + NONDEFAULTRULE, and the wires if
/// given), VIAS (the types these use that are not from the LEF). Removed objects
/// and unconnected pins are skipped. Formatting runs in parallel.
/// Reading the result back with the same LEF gives the same placement.
void write_def(const Design& d, const std::string& path, const DefWriteOptions& opts = {});

}  // namespace hermes::io
