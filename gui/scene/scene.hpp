#pragma once

// GUI scene: what the viewer draws, built from an immutable DesignSnapshot
// on a worker thread (never on the UI thread, never from the Design).
//
// Level of detail, coarse to fine:
//   1. Scene::density   cell-area image of the whole die (std cells), drawn
//                       when cells are smaller than a pixel. Cheap, built
//                       first, so a 1M-cell design shows up at once.
//   2. Scene::cells     one rectangle per std cell, sorted by tile so the
//                       renderer draws only the tile rows in view.
//      Scene::macros    always drawn as rectangles (few, large).
//   3. Detail           pins, and the routes' wires and vias on the
//                       visible layers, in a window around the view, built
//                       on demand.
//
// Coordinates are floats relative to Scene::origin (the die's lower-left
// corner), in DBU. A float holds integers exactly up to 2^24 DBU (8.4 mm at
// 2000 DBU/um); beyond that positions round to 2+ DBU, invisible on screen.

#include <bit>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "hermes/db/snapshot.hpp"
#include "hermes/route/route_shapes.hpp"
#include "hermes/route/tracks.hpp"
#include "gui/scene/layers.hpp"

namespace hermes::gui {

/// One rectangle / segment / marker as the GPU gets it (20 bytes).
///  Rect:    (x0, y0) - (x1, y1).
///  Segment: from (x0, y0) to (x1, y1), drawn at its wire width (in the style)
///           but at least DrawStyle::line_px pixels wide.
///  Marker:  centered at (x0, y0), x1 = half size in pixels.
struct Instance {
  float x0, y0, x1, y1;
  std::uint32_t style;  ///< Display layer | flags | wire width (see below).
};
static_assert(sizeof(Instance) == 20);

namespace style {
/// The display layer takes the low bits, as many as LayerSet::kMaxLayers needs; the flags follow.
inline constexpr int kLayerBits = std::bit_width(static_cast<unsigned>(LayerSet::kMaxLayers - 1));
inline constexpr std::uint32_t kLayerMask = (1u << kLayerBits) - 1;
inline constexpr std::uint32_t kMarker = 1u << kLayerBits;          ///< Pixel-sized marker at (x0, y0).
inline constexpr std::uint32_t kFixed = 1u << (kLayerBits + 1);     ///< Fixed object (drawn hatched / dimmer).
inline constexpr std::uint32_t kUnplaced = 1u << (kLayerBits + 2);  ///< Location not meaningful yet.
inline constexpr std::uint32_t kNdr = 1u << (kLayerBits + 3);       ///< Wire whose width is not its layer's default.
/// Rectangles only: metal that is not a signal wire, in its layer's color but
/// filled with a pattern (wires are solid), at any size on screen.
inline constexpr std::uint32_t kPgMetal = 1u << (kLayerBits + 4);   ///< Power/ground: wide diagonal stripes.
inline constexpr std::uint32_t kObsMetal = 1u << (kLayerBits + 5);  ///< Obstruction: thin crossed lines.
/// Wires carry their width in the bits above kNdr (so an Instance stays 20 bytes):
/// in DBU, or in 1/256 DBU if the highest bit is set (an assumed width need not
/// be whole). 0 = no width (die outline, rows, grid lines). The segment shader
/// decodes it too.
inline constexpr int kWidthShift = kLayerBits + 4;
inline constexpr std::uint32_t kFineWidth = 1u << (31 - kWidthShift);
inline constexpr std::uint32_t kMaxWidth = kFineWidth - 1;
inline constexpr std::uint32_t make(int layer, std::uint32_t flags = 0) {
  return static_cast<std::uint32_t>(layer) | flags;
}
inline constexpr std::uint32_t make_wire(int layer, double width, bool ndr) {
  std::uint32_t w = width <= 0 ? 0u : width >= kMaxWidth ? kMaxWidth : static_cast<std::uint32_t>(width);
  if (width > w && width * 256.0 + 0.5 < kFineWidth) w = kFineWidth | static_cast<std::uint32_t>(width * 256.0 + 0.5);
  return static_cast<std::uint32_t>(layer) | (ndr ? kNdr : 0u) | (w << kWidthShift);
}
inline constexpr double width_of(std::uint32_t s) {
  const std::uint32_t w = s >> kWidthShift;
  return (w & kFineWidth) ? (w & kMaxWidth) / 256.0 : w;
}
inline constexpr bool is_ndr(std::uint32_t s) { return (s & kNdr) != 0; }
inline constexpr int layer_of(std::uint32_t s) { return static_cast<int>(s & kLayerMask); }
}  // namespace style

/// Static technology data the viewer needs, taken from the Design once at
/// load (it does not change while engines run).
struct TechInfo {
  LayerStack stack;             ///< Routing layers, as the router sees them.
  BinGrid grid;                 ///< The router's GCell grid.
  /// Per stack layer, what the input gives (0, or negative for offset and RC,
  /// where it gives nothing; see layer_info.hpp).
  std::vector<RoutingLayer> rules;
  std::vector<TrackLines> tracks;     ///< Preferred-direction tracks; `layer` indexes the stack.
  std::vector<bool> tracks_derived;  ///< Per layer: from the pitch, not from the input.
  Rect die;
  std::shared_ptr<const PgNetwork> pg;  ///< Power/ground metal; layers index the stack. Null if none.
  std::shared_ptr<const ViaTypes> via_types;  ///< Of pg and of the routes; their layers index the stack. Null if none.
  std::vector<Dbu> cut_size;    ///< By the lower layer: the smallest side of a cut of its via types; 0 = no cuts known.
  std::shared_ptr<const MasterShapes> obs;  ///< Obstructions by master, the same way. Null if none.
};

/// A float image over a world rectangle (row-major, y up).
struct ScalarImage {
  int w = 0, h = 0;
  Rect region;                   ///< World rectangle covered (DBU).
  std::vector<float> values;     ///< w * h
  float vmin = 0.0f, vmax = 0.0f;  ///< Range over the image.
  std::string name, unit;
  bool empty() const { return values.empty(); }
};

struct SceneOptions {
  int tiles_per_side = 128;      ///< Tile grid for view culling (clamped to cell count).
  int density_max_side = 1024;   ///< Density image resolution (long side).
  bool pin_density = false;      ///< Also build the pin-density image.
};

struct Scene {
  std::shared_ptr<const DesignSnapshot> snap;
  std::uint64_t version = 0;
  Rect die;
  Point origin;                  ///< World origin of the float coordinates.

  // Tiles: std cells sorted by tile (row-major), by cell center.
  int tiles_x = 1, tiles_y = 1;
  double tile_w = 1, tile_h = 1;  ///< DBU
  std::vector<Instance> cells;
  std::vector<Id> cell_ids;       ///< Parallel to cells.
  std::vector<std::uint32_t> tile_begin;  ///< tiles_x * tiles_y + 1 offsets into cells.
  float max_cell_w = 0, max_cell_h = 0;   ///< Largest std cell (culling margin).
  double avg_cell_w = 0, avg_cell_h = 0;

  std::vector<Instance> macros;
  std::vector<Id> macro_ids;
  std::vector<Instance> io_pins;  ///< Markers.
  std::vector<Id> io_pin_ids;
  std::vector<Instance> rows;     ///< Row outlines as segments (bottom edges).

  ScalarImage density;            ///< Std-cell area / bin area.
  ScalarImage pin_density;        ///< Pins per um^2 (if SceneOptions::pin_density).

  std::size_t num_std = 0, num_fixed_std = 0, num_macros = 0, num_unplaced = 0;
  double build_ms = 0.0;
  double density_ms = 0.0;

  /// Cells range [first, last) of tile row iy, tile columns [ix0, ix1].
  std::pair<std::uint32_t, std::uint32_t> tile_row_range(int iy, int ix0, int ix1) const {
    const std::size_t b = static_cast<std::size_t>(iy) * tiles_x;
    return {tile_begin[b + ix0], tile_begin[b + ix1 + 1]};
  }
  /// Tile index range covering a world rectangle (clamped).
  void tiles_for(const Rect& world, int& ix0, int& iy0, int& ix1, int& iy1) const;
  float fx(Dbu x) const { return static_cast<float>(x - origin.x); }
  float fy(Dbu y) const { return static_cast<float>(y - origin.y); }
};

/// Builds the scene (parallel on the hermes::par pool).
std::shared_ptr<Scene> build_scene(std::shared_ptr<const DesignSnapshot> snap, const SceneOptions& o = {});

/// Pins, wires and vias near the view.
struct DetailOptions {
  Rect window;                    ///< World rectangle (DBU).
  bool pins = true;
  bool wires = true;
  bool vias = true;
  /// Only nets with a non-default routing rule (Net::rule).
  bool only_ndr = false;
  /// Display layers whose wires are wanted (LayerSet::visible_mask()).
  LayerSet::Mask layer_mask = LayerSet::Mask().set();
  /// The router's routes; without them there are no wires or vias.
  std::shared_ptr<const RouteShapes> routes;
  /// Power/ground metal to include (layers of layer_mask only); null = none.
  std::shared_ptr<const PgNetwork> pg;
  std::shared_ptr<const ViaTypes> via_types;  ///< TechInfo::via_types; needed for the vias of pg and for via_shapes.
  /// Vias up from these layers (LayerStack index) are drawn with their cuts
  /// and metal; the others, too small to see that, as one dot per stack.
  LayerMask via_shapes;
  /// Obstructions of the cells to include (layers of layer_mask only); null = none.
  std::shared_ptr<const MasterShapes> obs;
  bool cell_obs = true;           ///< Those of std cells, too, not only of macros.
  std::size_t max_segments = 4000000;  ///< Budget (wires; vias too); Detail::truncated if exceeded.
};

struct Detail {
  std::uint64_t version = 0;
  Rect window;
  DetailOptions opts;
  std::vector<Instance> pins;     ///< Markers (Pins layer).
  std::vector<Id> pin_ids;
  std::vector<Instance> wires;    ///< Segments, sorted by display layer (draw bottom up).
  std::vector<Id> wire_nets;      ///< Parallel to wires.
  /// wires of display layer L are [layer_begin[L], layer_begin[L + 1]).
  std::vector<std::uint32_t> layer_begin;
  /// Vias of the layers in layer_mask, or all if it has no routing layer: the
  /// metal of their types (in the layers' colors, bottom up), then the cuts and
  /// dots (Vias layer). With `pg`, the cuts of its vias, too.
  std::vector<Instance> vias;
  std::vector<Id> via_nets;       ///< Parallel to vias; kInvalidId: of `pg`.
  std::size_t num_vias = 0;       ///< Of the routes, one per cut layer.
  std::vector<Instance> pg;       ///< PG rectangles as read (vias: their pads), sorted by display layer.
  std::vector<std::uint32_t> pg_begin;  ///< As layer_begin, for pg.
  std::vector<Instance> obs;      ///< Obstructions as read, sorted by display layer.
  std::vector<std::uint32_t> obs_begin;  ///< As layer_begin, for obs.
  std::size_t nets = 0;           ///< Nets with a wire or via here.
  std::size_t ndr_wires = 0;      ///< Wires with style::kNdr.
  bool truncated = false;
  double build_ms = 0.0;
};

std::shared_ptr<Detail> build_detail(const Scene& scene, const DetailOptions& o);

/// Wires of one net on all layers (for highlighting a selection), placed as
/// in Detail.
void net_wires(const RouteShapes& routes, Id net, const Scene& scene, std::vector<Instance>& wires);
/// Which wire of the net is drawn as `w`; -1: none.
int wire_index(const RouteShapes& routes, Id net, const Scene& scene, const Instance& w);

/// The pin that drives a net: an Output pin (of a cell, or an input port
/// of the design, which the readers store as Output). If there is none, an inout pin, else the first pin. kInvalidId without pins.
Id net_source(const DesignSnapshot& snap, Id net);

/// Straight lines (no layer, no width) that complete a net's picture: from
/// each pin the route does not reach (its cell moved since) to the nearest
/// wire. A net that is not routed gets fly lines: from net_source() to each
/// other pin, at most `max_lines`. Returns how many it left out.
std::size_t net_guides(const RouteShapes* routes, Id net, const Scene& scene, std::vector<Instance>& lines,
                       std::size_t max_lines = static_cast<std::size_t>(-1));

// --- Picking ---------------------------------------------------------------

struct PickResult {
  /// Pg: id is an index into PgNetwork::wires or, from wires.size() on, vias;
  /// part the pad of the via. Obs: id is the cell, part an index into
  /// MasterShapes::shapes.
  enum class Kind : std::uint8_t { None, Cell, Net, Pin, Pg, Obs } kind = Kind::None;
  Id id = kInvalidId;
  std::int32_t wire = -1;   ///< Kind::Net: index of the wire hit in Detail::wires.
  std::int32_t part = -1;   ///< Kind::Pg, Kind::Obs: see above.
};

/// The rectangle of a picked power/ground shape or obstruction, and its layer
/// (LayerStack index).
struct MetalShape {
  Rect box;
  int layer = 0;
};
/// Empty if there is no such shape (any more).
std::optional<MetalShape> metal_shape(const TechInfo& tech, const DesignSnapshot& snap, PickResult::Kind kind, Id id,
                                      std::int32_t part);

struct PickContext {
  const Scene* scene = nullptr;
  const Detail* detail = nullptr;   ///< May be null (no pins / wires to pick).
  const LayerSet* layers = nullptr;
  double world_per_px = 1.0;
  double tolerance_px = 4.0;
  const TechInfo* tech = nullptr;   ///< Needed to pick power/ground metal and obstructions.
};

/// The object under world point p, honoring layer visibility and
/// selectability. Order: pins, wires, vias (both give the net), power/ground metal,
/// obstructions (both: the top layer wins), std cells, macros (the smallest
/// object wins; make wires unselectable to click through them).
PickResult pick(const PickContext& ctx, Point p);

}  // namespace hermes::gui
