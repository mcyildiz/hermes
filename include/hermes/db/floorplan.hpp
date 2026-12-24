#pragma once

// Floorplan and routing-resource data that readers put into the Design:
// placement rows and an optional global-routing grid. Plain input data, read
// by every engine that needs it (legalizers, routers, writers); no algorithm
// state lives here.

#include <cstdint>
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

/// A non-default routing rule (LEF NONDEFAULTRULE, DEF NONDEFAULTRULES):
/// wire widths and spacings that nets using it get instead of the layers'
/// defaults. Lengths in DBU, indexed like Design::routing_layers(); 0 or a
/// missing entry = the layer's default.
struct RouteRule {
  std::string name;
  std::vector<Dbu> width, spacing;
  bool from_lef = false;   ///< Defined by the technology LEF (a DEF writer need not repeat it).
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
