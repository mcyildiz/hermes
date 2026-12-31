#pragma once

// Floorplan and routing-resource data that readers put into the Design:
// placement rows and an optional global-routing grid. Plain input data, read
// by every engine that needs it (legalizers, routers, writers); no algorithm
// state lives here.

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "hermes/core/types.hpp"

namespace hermes {

/// One placement row (DEF ROW, Bookshelf .scl CoreRow / SubrowOrigin).
/// Sites run from `origin` in +x: site k covers
/// [origin.x + k * site_step, origin.x + k * site_step + site_width).
struct Row {
  Point origin;               ///< Lower-left corner of the first site.
  Dbu site_width = 0;
  Dbu site_height = 0;        ///< Row height.
  Dbu site_step = 0;          ///< Distance between site origins (usually site_width).
  std::int32_t num_sites = 0;
  Orient orient = Orient::N;
  Id site = kInvalidId;       ///< Site name id (Design::site_name), kInvalidId if unnamed.

  Dbu xhi() const { return origin.x + (num_sites > 0 ? (num_sites - 1) * site_step + site_width : 0); }
  Rect bbox() const { return {origin.x, origin.y, xhi(), origin.y + site_height}; }
};

/// Preferred routing direction of a metal layer.
enum class LayerDir : std::uint8_t { Horizontal, Vertical };

/// One routing (metal) layer, bottom to top, as given by a technology LEF
/// (LAYER ... TYPE ROUTING: DIRECTION, PITCH, OFFSET, WIDTH, SPACING, RC).
/// Lengths in DBU. RC keeps the LEF units; negative = not given.
struct RoutingLayer {
  std::string name;
  LayerDir dir = LayerDir::Horizontal;
  Dbu pitch = 0;     ///< Track pitch in the preferred direction (0 = unknown).
  Dbu width = 0;     ///< Default wire width.
  Dbu spacing = 0;   ///< Minimum spacing of default-width wires (0 = unknown).
  Dbu offset = -1;   ///< First track from the origin, preferred direction (< 0 = not given).
  double res_sq = -1.0;    ///< Sheet resistance, ohm/square (RESISTANCE RPERSQ).
  double cap_area = -1.0;  ///< Area capacitance, pF/um^2 (CAPACITANCE CPERSQDIST).
  double cap_edge = -1.0;  ///< Fringe capacitance per edge, pF/um (EDGECAPACITANCE).
  Dbu eol_spacing = 0;     ///< Spacing at the end of a default-width wire (SPACING ... ENDOFLINE; 0 = not given).
  double min_area = 0.0;   ///< Minimum area of a shape, DBU^2 (AREA; 0 = not given).
  /// What keeps signal wires off this layer, as the LEF/DEF says it: a special
  /// type (LEF58_TYPE, LEF58_BACKSIDE), or a DEF routing blockage over the
  /// whole die. Empty: an ordinary wiring layer.
  std::string reserved;
  /// The LEF allows no wire against the layer's direction, however short
  /// (LEF58_RIGHTWAYONGRIDONLY, LEF58_RECTONLY).
  bool right_way_only = false;
  // Width rules of any metal on the layer; they decide which vias fit it.
  Dbu min_width = 0;  ///< MINWIDTH; 0 = not given: the default width counts.
  Dbu max_width = 0;  ///< MAXWIDTH; 0 = not given.
  /// The only widths allowed (LEF58_WIDTHTABLE), rising; empty = any. The
  /// second is for metal against the layer's direction (WRONGDIRECTION).
  std::vector<Dbu> width_table, wrong_way_width_table;
  /// MINIMUMCUT: metal wider than `width` needs vias of at least `cuts` cuts.
  struct MinCuts {
    std::int32_t cuts = 1;
    Dbu width = 0;
    bool from_below = true, from_above = true;  ///< Vias to the layer below, above.
    bool operator==(const MinCuts&) const = default;
  };
  std::vector<MinCuts> min_cuts;

  /// Shortest default-width wire that can be made: its minimum area over its
  /// width, and no less than its width.
  Dbu min_wire_length(Dbu wire_width) const {
    if (wire_width <= 0) return 0;
    const Dbu l = static_cast<Dbu>(min_area / static_cast<double>(wire_width) + 0.999999);
    return l > wire_width ? l : wire_width;
  }
};

/// Routing tracks of one layer (DEF TRACKS): `count` parallel lines at
/// start + k * step. Horizontal lines are at y positions, vertical at x.
struct TrackGrid {
  std::int32_t layer = 0;  ///< Index into Design::routing_layers().
  LayerDir dir = LayerDir::Horizontal;  ///< Direction the lines run in.
  Dbu start = 0, step = 0;
  std::int64_t count = 0;
  bool operator==(const TrackGrid&) const = default;
};

/// Shapes of pins (LEF PIN PORT, DEF PINS), by layer. Input data that never
/// changes while engines run, held by shared pointer like PgNetwork. Pins with
/// equal shapes share one entry (Pin::shape): one per library pin and
/// orientation, so large designs need no memory per pin. Boxes are relative to
/// the pin's location (cell corner + Pin::offset).
struct PinShapes {
  struct Box {
    std::int32_t xlo = 0, ylo = 0, xhi = 0, yhi = 0;
    std::int32_t layer = 0;  ///< Index into Design::routing_layers().
    auto operator<=>(const Box&) const = default;
  };
  std::vector<std::uint32_t> begin{0};  ///< Entry i: boxes [begin[i], begin[i + 1]).
  std::vector<Box> boxes;
  std::size_t size() const { return begin.size() - 1; }
  std::span<const Box> of(std::int32_t shape) const {
    const auto i = static_cast<std::size_t>(shape);
    if (shape < 0 || i >= size()) return {};
    return {boxes.data() + begin[i], boxes.data() + begin[i + 1]};
  }
  std::int32_t add(std::span<const Box> b) {
    boxes.insert(boxes.end(), b.begin(), b.end());
    begin.push_back(static_cast<std::uint32_t>(boxes.size()));
    return static_cast<std::int32_t>(size()) - 1;
  }
  std::size_t memory_bytes() const {
    return begin.capacity() * sizeof(std::uint32_t) + boxes.capacity() * sizeof(Box);
  }
};

/// A non-default routing rule (LEF NONDEFAULTRULE, DEF NONDEFAULTRULES):
/// wire widths and spacings that nets using it get instead of the layers'
/// defaults. Lengths in DBU, indexed like Design::routing_layers(); 0 or a
/// missing entry = the layer's default.
struct RouteRule {
  std::string name;
  std::vector<Dbu> width, spacing;
  bool from_lef = false;   ///< Defined by the technology LEF (a DEF writer need not repeat it).
};

/// Power/ground (and other special-net) metal of the input: DEF SPECIALNETS
/// rails, straps and vias. Input data that never changes while engines run,
/// so a Design holds it by shared pointer: copies of the design and the GUI
/// share one instance. Layers index Design::routing_layers(). Shapes may
/// overlap each other (a via's enclosure lies on its strap, stacked vias
/// repeat a pad); who uses them must count merged metal once.
struct PgNetwork {
  enum class Use : std::uint8_t { Other, Power, Ground };
  struct Net {
    std::string name;
    Use use = Use::Other;
  };
  /// A rail, strap or other rectangle.
  struct Wire {
    Rect box;
    std::int32_t net = 0;
    std::int32_t layer = 0;
  };
  struct Via {
    Point at;
    std::int32_t type = 0;  ///< Index into Design::via_types().
    std::int32_t net = 0;
  };
  /// Spacing to a wide shape of one layer (LEF SPACINGTABLE
  /// PARALLELRUNLENGTH): a shape wider than widths[i] and longer than
  /// lengths[j] needs spacing[i * lengths.size() + j]. Empty = the layer's
  /// default spacing.
  struct SpacingTable {
    std::vector<Dbu> widths, lengths, spacing;
    /// Spacing next to `box`; `base` without a table entry.
    Dbu at(const Rect& box, Dbu base) const {
      return at(box, box.width() < box.height() ? box.height() : box.width(), base);
    }
    /// The same for a wire that runs along `box` for `len` only.
    Dbu at(const Rect& box, Dbu len, Dbu base) const {
      const Dbu w = box.width() < box.height() ? box.width() : box.height();
      std::size_t i = widths.size(), j = 0;
      for (std::size_t k = 0; k < widths.size(); ++k)
        if (w > widths[k]) i = k;
      if (i == widths.size() || lengths.empty()) return base;
      for (std::size_t k = 0; k < lengths.size(); ++k)
        if (len > lengths[k]) j = k;
      const Dbu s = spacing[i * lengths.size() + j];
      return s > base ? s : base;
    }
  };

  std::vector<Net> nets;
  std::vector<Wire> wires;
  std::vector<Via> vias;
  std::vector<SpacingTable> spacing;  ///< Per routing layer (may be empty).

  bool empty() const { return wires.empty() && vias.empty(); }
  std::size_t memory_bytes() const {
    return wires.capacity() * sizeof(Wire) + vias.capacity() * sizeof(Via);
  }
};

/// A part of a routing layer where no signal wire may go (DEF BLOCKAGES LAYER).
struct RoutingBlockage {
  Rect box;
  std::int32_t layer = 0;  ///< Index in Design::routing_layers().
  Dbu rule_width = 0;      ///< As MasterShapes::Shape::rule_width.
  Dbu spacing = -1;        ///< As MasterShapes::Shape::spacing.
  bool operator==(const RoutingBlockage&) const = default;
};

/// Metal inside the library cells that wires must keep clear of: LEF MACRO
/// OBS and the shapes of power/ground pins, by master. Input data, shared by
/// the copies of a design like PgNetwork. Shapes are those of orientation N,
/// relative to the cell's lower-left corner; layers index
/// Design::routing_layers(). They may overlap.
struct MasterShapes {
  struct Shape {
    Rect box;
    std::int32_t layer = 0;
    /// What the spacing table is asked for: the width of the box (-1: real
    /// metal), a given width (OBS ... DESIGNRULEWIDTH), or 0 = the layer's
    /// minimum spacing whatever the size (USEMINSPACING OBS ON, the default:
    /// a large obstruction stands for many thin wires).
    Dbu rule_width = 0;
    Dbu spacing = -1;  ///< OBS ... SPACING: this spacing instead; -1 = none.
  };
  struct Master {
    std::uint32_t begin = 0, end = 0;  ///< Its shapes: obstructions [begin, obs_end), then power/ground pins.
    std::uint32_t obs_end = 0;
    Dbu width = 0, height = 0;         ///< In orientation N.
    bool has_obs = false;              ///< The library lists obstructions for it, on any layer.
  };
  std::vector<Master> masters;  ///< By master name id (Design::master_names()); missing ones have none.
  std::vector<Shape> shapes;
  std::vector<PgNetwork::SpacingTable> spacing;  ///< Per routing layer (may be empty).

  bool empty() const { return masters.empty(); }
  /// A shape's box in a cell of master m placed at `at`.
  static Rect placed(const Rect& r, const Master& m, Orient o, Point at) {
    const Dbu w = m.width, h = m.height;
    Rect q = r;
    switch (o) {
      case Orient::N: break;
      case Orient::S: q = {w - r.xhi, h - r.yhi, w - r.xlo, h - r.ylo}; break;
      case Orient::W: q = {h - r.yhi, r.xlo, h - r.ylo, r.xhi}; break;
      case Orient::E: q = {r.ylo, w - r.xhi, r.yhi, w - r.xlo}; break;
      case Orient::FN: q = {w - r.xhi, r.ylo, w - r.xlo, r.yhi}; break;
      case Orient::FS: q = {r.xlo, h - r.yhi, r.xhi, h - r.ylo}; break;
      case Orient::FW: q = {r.ylo, r.xlo, r.yhi, r.xhi}; break;
      case Orient::FE: q = {h - r.yhi, w - r.xhi, h - r.ylo, w - r.xlo}; break;
    }
    return {q.xlo + at.x, q.ylo + at.y, q.xhi + at.x, q.yhi + at.y};
  }
};

/// Library cells an optimizer may put in place of others or add: size and
/// signal pins of the ordinary standard cells of the LEF (CLASS CORE), whether
/// the design uses them or not. A Design holds it by shared pointer like
/// MasterShapes. Orientations that rows use only: N, S, FN, FS.
struct CellLibrary {
  struct MasterPin {
    Id name = kInvalidId;                         ///< In Design::pin_names().
    PinDir dir = PinDir::Input;
    std::array<Point, 4> at;                      ///< Offset, per slot().
    std::array<std::int32_t, 4> shape{-1, -1, -1, -1};  ///< In Design::pin_shapes().
  };
  struct Master {
    std::uint32_t begin = 0, end = 0;             ///< Its pins.
    Dbu width = 0, height = 0;                    ///< 0: not one of these cells.
  };
  std::vector<Master> masters;                    ///< By master name id; missing ones are none of these.
  std::vector<MasterPin> pins;

  /// Place of an orientation in the arrays, -1 for those turned by 90 degrees.
  static int slot(Orient o) {
    switch (o) {
      case Orient::N: return 0;
      case Orient::S: return 1;
      case Orient::FN: return 2;
      case Orient::FS: return 3;
      default: return -1;
    }
  }
  static constexpr std::array<Orient, 4> kOrients{Orient::N, Orient::S, Orient::FN, Orient::FS};
  const Master* find(Id master) const {
    const auto m = static_cast<std::size_t>(master);
    return master != kInvalidId && m < masters.size() && masters[m].width > 0 ? &masters[m] : nullptr;
  }
  std::span<const MasterPin> pins_of(const Master& m) const { return {pins.data() + m.begin, pins.data() + m.end}; }
};

/// Minimum gaps between the facing left/right edges of two cells in a row,
/// from the cell library (LEF 5.8 properties LEF58_EDGETYPE on macros and
/// LEF58_CELLEDGESPACINGTABLE). Edges are grouped into classes; class 0 is an
/// edge without a type. Empty for libraries without such rules.
struct CellEdgeRules {
  struct Gap {
    Dbu min = 0;             ///< Gaps below this are violations ...
    bool abut_ok = false;    ///< ... except 0 (EXCEPTABUTTED).
    Dbu forbidden = -1;      ///< This exact gap is a violation (EXACT), -1 = none.

    bool violated_by(Dbu gap) const {
      return gap == forbidden || (gap < min && !(gap == 0 && abut_ok));
    }
    /// Smallest gap from which every larger one is legal too.
    Dbu safe() const { return min > forbidden ? min : forbidden + 1; }
  };
  std::int32_t num_classes = 0;
  std::vector<Gap> gaps;              ///< num_classes x num_classes, symmetric.
  /// Class of the left / right edge in orientation N, indexed by master name
  /// id (Design::master_names()); missing entries are class 0.
  std::vector<std::int32_t> left, right;

  bool empty() const { return gaps.empty(); }
  const Gap& gap(std::int32_t a, std::int32_t b) const {
    return gaps[static_cast<std::size_t>(a) * static_cast<std::size_t>(num_classes) + static_cast<std::size_t>(b)];
  }
  /// Edge class on the left / right side of a placed cell: mirroring about y
  /// (FN) and 180 degree rotation (S) swap the sides.
  std::int32_t left_of(Id master, Orient o) const { return side(swaps(o) ? right : left, master); }
  std::int32_t right_of(Id master, Orient o) const { return side(swaps(o) ? left : right, master); }

 private:
  static bool swaps(Orient o) { return o == Orient::S || o == Orient::FN; }
  static std::int32_t side(const std::vector<std::int32_t>& v, Id m) {
    return m >= 0 && static_cast<std::size_t>(m) < v.size() ? v[static_cast<std::size_t>(m)] : 0;
  }
};

/// Global-routing grid and capacities, as given by the input (e.g. a
/// Bookshelf .route file of the ISPD 2011 / DAC 2012 routability contests).
/// Routers may use it or build their own grid; it is optional input.
struct RouteGrid {
  std::int32_t nx = 0, ny = 0;          ///< Tiles in x / y.
  std::int32_t num_layers = 0;
  Point origin;                         ///< Lower-left of tile (0, 0).
  Dbu tile_w = 0, tile_h = 0;
  /// Per layer (size num_layers): edge capacities in tracks*width units,
  /// minimum width / spacing and via spacing as given by the input.
  std::vector<double> vertical_capacity, horizontal_capacity;
  std::vector<double> min_wire_width, min_wire_spacing, via_spacing;
  double blockage_porosity = 0.0;
  /// Pins of non-image terminals: the layer their pin sits on (1-based as in
  /// the input). Parallel arrays.
  std::vector<Id> pin_layer_cell;
  std::vector<std::int32_t> pin_layer;
  /// Cells that block routing on some layers: blockage_cell[i] blocks layers
  /// blockage_layers[blockage_begin[i] .. blockage_begin[i + 1]).
  std::vector<Id> blockage_cell;
  std::vector<std::uint32_t> blockage_begin{0};
  std::vector<std::int32_t> blockage_layers;
  /// Capacity adjustments: (x, y, layer) -> (x2, y2, layer2) edge gets
  /// `capacity`. Flattened as 6 ints per edge plus one value.
  std::vector<std::int32_t> adjust_edges;
  std::vector<double> adjust_capacity;

  bool empty() const { return nx == 0 || ny == 0; }
  std::size_t num_blockages() const { return blockage_cell.size(); }
};

}  // namespace hermes
