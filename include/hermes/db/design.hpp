#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/db/layer_limits.hpp"
#include "hermes/core/types.hpp"
#include "hermes/db/changes.hpp"
#include "hermes/db/floorplan.hpp"
#include "hermes/db/via_types.hpp"
#include "hermes/db/id_list_pool.hpp"
#include "hermes/db/lending.hpp"
#include "hermes/db/name_table.hpp"

namespace hermes {

// ---------------------------------------------------------------------------
// Core objects: plain data only.
//
// They hold what every engine reads and nothing an individual algorithm owns.
// Per-algorithm state (net weights from timing, inflation, density charges,
// routes, ...) lives in that algorithm's module, in arrays indexed by the same
// ids (see e.g. PlacerState). Names live in the Design's NameTables, and
// connectivity in flat id-list pools (Design::net_pins / cell_pins), so hot
// loops over these arrays touch neither names nor heap pointers.
// ---------------------------------------------------------------------------

struct Pin {
  Id cell = kInvalidId;     ///< Owning cell (kInvalidId for a top-level I/O pin).
  Id net = kInvalidId;      ///< kInvalidId while unconnected.
  Point offset;             ///< From the cell's lower-left corner; absolute for I/O.
  PinDir dir = PinDir::Input;
  std::int32_t shape = -1;  ///< Entry of Design::pin_shapes(), -1 = just a point on the lowest metal.
};
static_assert(sizeof(Pin) == 32);  // shape sits in what was padding

struct Cell {
  Point loc;                ///< Lower-left corner.
  Dbu width = 0;
  Dbu height = 0;
  Orient orient = Orient::N;
  bool is_macro = false;    ///< Mixed-size placement treats macros specially.
  bool fixed = false;       ///< Fixed cells/macros are never moved by engines.
  bool removed = false;     ///< Tombstone: id stays valid, the cell is gone.
  /// The location is meaningful: given by the input (DEF PLACED/FIXED, a
  /// placed .pl) or written by a placer. Initial placement keeps placed
  /// cells where they are and spreads the others from scratch.
  bool placed = false;

  Rect bbox() const { return {loc.x, loc.y, loc.x + width, loc.y + height}; }
  Point center() const { return {loc.x + width / 2, loc.y + height / 2}; }
  /// Live and not fixed: what placers may move.
  bool movable() const { return !fixed && !removed; }
};

/// Who gave a net its range of layers.
enum class LayersBy : std::uint8_t {
  User,     ///< The user or the input: no step changes them. Also a net without layers.
  Hermes,   ///< assign_layers. release_layers may take them back.
  GivenUp,  ///< No layers any more: hermes gave some, but the routes did not keep to them.
};

struct Net {
  double weight = 1.0;      ///< Input weight (e.g. DEF NETS + WEIGHT). Engines
                            ///< keep their own working weights (PlacerState).
  bool removed = false;     ///< Tombstone.
  /// Routing layers (indices into Design::routing_layers()) the router keeps
  /// the net's wires on, except for the way to its pins; -1 = no limit on that
  /// side. From the input or a layer assignment step.
  LayerOrNone min_layer = {}, max_layer = {};
  LayersBy layers_by = LayersBy::User;
  /// Non-default routing rule (index into Design::route_rules()), or
  /// kInvalidId for the layers' default widths. Input data, like weight.
  Id rule = kInvalidId;

  bool has_layers() const { return min_layer >= 0 || max_layer >= 0; }
  bool user_layers() const { return has_layers() && layers_by == LayersBy::User; }
};
static_assert(sizeof(Net) == 16);  // the layers sit in what was padding

class Design;
namespace detail {
struct DesignAccess;
}

/// Undo scope. Every change made to the design while a Transaction is open is
/// recorded; rollback() restores the state at construction, commit() keeps
/// it. Destroying an open transaction rolls it back (exception safety).
/// Transactions nest (inner ones must end first). With no transaction open,
/// nothing is recorded and changes cost nothing extra.
///
/// Rollback goes through change tracking like any other edit, so listeners
/// see the restored cells/nets as dirty on the next flush.
class Transaction {
 public:
  explicit Transaction(Design& design);
  ~Transaction();
  Transaction(const Transaction&) = delete;
  Transaction& operator=(const Transaction&) = delete;

  void commit();
  void rollback();
  bool active() const { return active_; }
  /// Undo records held for this transaction so far.
  std::size_t size() const;

 private:
  void end();

  Design* d_;
  std::size_t mark_;
  std::size_t depth_;
  bool active_ = true;
};

/// In-memory netlist + floorplan: the one database every reader fills and
/// every engine reads.
///
/// The Design is deliberately small. It owns flat arrays of cells, nets and
/// pins (ids are indices, stable for the design's lifetime: removal leaves a
/// tombstone) and the name tables, and offers only operations that keep them
/// consistent. Algorithms read through the const accessors and change the
/// design only through the mutators below; queries such as pin locations,
/// net bboxes or HPWL are free functions in "hermes/db/geometry.hpp".
///
/// Change tracking: every mutation records what it touched (see ChangeSet).
/// flush() hands the accumulated set to the subscribed listeners (congestion
/// maps, STA, snapshot publisher, ...) so they update only what changed, then
/// starts a new set and bumps version(). Tracking is off by default (opt in
/// with set_tracking(true)); while off,
/// mutations record nothing and the next flush reports `all`. A fresh design
/// also starts at `all`, so bulk loading never pays for tracking.
///
/// Threading: one writer at a time. The design itself is not safe to read
/// while another thread writes it; concurrent readers (e.g. a GUI) read
/// immutable snapshots instead (see "hermes/db/snapshot.hpp"). A snapshot
/// reads the design's own arrays until the design changes: the first edit of
/// an array after that copies it (see own_cells()).
class Design {
 public:
  explicit Design(std::string name = "top");
  ~Design();
  /// Copies the data (not listeners, not open transactions, not pending
  /// changes: the copy starts at `all`).
  Design(const Design& o);
  Design& operator=(const Design& o);
  Design(Design&& o) noexcept;
  Design& operator=(Design&& o) noexcept;

  const std::string& name() const { return name_; }

  // --- Floorplan -----------------------------------------------------------
  void set_die(const Rect& die);
  const Rect& die() const { return die_; }
  void set_row_height(Dbu h);
  Dbu row_height() const { return row_height_; }
  /// Database units per micron (DEF UNITS DISTANCE MICRONS). 0 = unknown.
  /// Bookshelf inputs have no physical unit: there it is the reader's scale.
  void set_dbu_per_micron(double v);
  double dbu_per_micron() const { return dbu_per_micron_; }
  /// Placement rows. Readers set them; set_rows also sets row_height to the
  /// most common row height when rows are given.
  void set_rows(std::vector<Row> rows);
  std::span<const Row> rows() const { return rows_; }
  /// Site names referenced by Row::site.
  Id intern_site_name(std::string_view name) { return site_names_.intern(name); }
  std::string_view site_name(Id id) const { return id == kInvalidId ? std::string_view() : site_names_.name(id); }
  const NameTable& site_names() const { return site_names_; }
  /// Optional input routing grid (empty() if the input had none).
  void set_route_grid(RouteGrid g);
  const RouteGrid& route_grid() const { return route_grid_; }
  /// Routing layers bottom to top (from a technology LEF; may be empty).
  void set_routing_layers(std::vector<RoutingLayer> layers);
  std::span<const RoutingLayer> routing_layers() const { return routing_layers_; }
  /// Routing tracks of the input (DEF TRACKS; may be empty).
  void set_tracks(std::vector<TrackGrid> tracks);
  std::span<const TrackGrid> tracks() const { return tracks_; }
  /// Areas that global placement keeps free and later steps (legalization)
  /// may use (DEF BLOCKAGES PLACEMENT + SOFT; may be empty).
  void set_soft_blockages(std::vector<Rect> rects);
  std::span<const Rect> soft_blockages() const { return soft_blockages_; }
  /// Areas no movable cell may overlap (DEF BLOCKAGES PLACEMENT; may be empty).
  void set_hard_blockages(std::vector<Rect> rects);
  std::span<const Rect> hard_blockages() const { return hard_blockages_; }
  /// Parts of routing layers that signal wires must keep clear of (may be
  /// empty). A layer blocked as a whole has RoutingLayer::reserved instead.
  void set_routing_blockages(std::vector<RoutingBlockage> blockages);
  std::span<const RoutingBlockage> routing_blockages() const { return routing_blockages_; }
  /// Non-default routing rules of the input; nets refer to them by index
  /// (Net::rule).
  void set_route_rules(std::vector<RouteRule> rules);
  std::span<const RouteRule> route_rules() const { return route_rules_; }

  /// Via types and cut layers, for signal and power/ground vias alike; null if
  /// the input has none (e.g. Bookshelf). Shared like pg(). Set the routing
  /// layers first. Throws std::invalid_argument for unknown layers, or if a
  /// type that pg() uses would be missing.
  void set_via_types(std::shared_ptr<const ViaTypes> types);
  const std::shared_ptr<const ViaTypes>& via_types() const { return via_types_; }
  /// Adds types behind the present ones, which keep their numbers; copies of
  /// the design and others that hold the old table are not affected. Returns
  /// the number of the first.
  std::int32_t add_via_types(std::vector<ViaType> types);

  /// Power/ground metal of the input (DEF SPECIALNETS); null if it has none.
  /// Shared, not copied, between copies of the design. Throws
  /// std::invalid_argument for shapes on unknown layers, nets or via types
  /// (set the routing layers and via types first).
  void set_pg(std::shared_ptr<const PgNetwork> pg);
  const std::shared_ptr<const PgNetwork>& pg() const { return pg_; }

  /// Obstructions and power/ground pin metal of the library cells (LEF
  /// MACRO OBS); null if the input has no library, e.g. Bookshelf. Shared
  /// like pg(). Throws std::invalid_argument for shapes on unknown layers.
  void set_master_shapes(std::shared_ptr<const MasterShapes> shapes);
  const std::shared_ptr<const MasterShapes>& master_shapes() const { return master_shapes_; }

  /// Library cells for swap_master() and add_library_cell(); null if the input
  /// has no LEF. Its pin names and shapes refer to this design.
  void set_library(std::shared_ptr<const CellLibrary> library);
  const std::shared_ptr<const CellLibrary>& library() const { return library_; }

  /// Cell edge spacing rules of the library (empty() if it has none).
  void set_cell_edge_rules(CellEdgeRules rules);
  const CellEdgeRules& cell_edge_rules() const { return cell_edge_rules_; }

  // --- Netlist construction / editing --------------------------------------
  /// Cell and net names must be unique among live objects of their kind;
  /// a duplicate throws std::invalid_argument.
  Id add_cell(std::string_view name, Dbu width, Dbu height, bool is_macro = false);
  Id add_net(std::string_view name);
  /// Adds a placed cell of the library() with all its pins, unconnected.
  /// Throws std::invalid_argument if the master is not there or cannot have
  /// that orientation.
  Id add_library_cell(std::string_view name, Id master, Point loc, Orient orient);
  /// Can swap_master() do this? Both masters must be in the library() and have
  /// the same height, and the new one needs all pins the cell has.
  bool can_swap_master(Id cell, Id master) const;
  /// Makes the cell one of another master: size, pin offsets and pin shapes
  /// change, the lower-left corner, orientation and connections stay. Not a
  /// structural change. Throws std::invalid_argument if it cannot be done.
  void swap_master(Id cell, Id master);
  /// Creates an unconnected pin on `cell` (kInvalidId for a top-level I/O
  /// pin). Pin names repeat across cells ("A", "Z"), so each distinct name is
  /// stored once.
  Id add_pin(Id cell, std::string_view pin_name, Point offset = {},
             PinDir dir = PinDir::Input);
  /// add_pin() + connect_pin(): creates a pin on `cell` attached to `net`.
  Id connect(Id cell, Id net, std::string_view pin_name, Point offset = {},
             PinDir dir = PinDir::Input);
  /// Attaches an unconnected pin to `net` (appended to the net's pin list).
  void connect_pin(Id pin, Id net);
  /// Detaches a pin from its net (no-op if unconnected). The pin stays on
  /// its cell.
  void disconnect_pin(Id pin);
  /// Moves a pin to another net (disconnect + connect).
  void reconnect_pin(Id pin, Id net) {
    disconnect_pin(pin);
    connect_pin(pin, net);
  }
  /// Disconnects all its pins and tombstones the cell; its name is free again.
  void remove_cell(Id cell);
  /// Disconnects all its pins and tombstones the net; its name is free again.
  void remove_net(Id net);

  // --- Attribute edits (hot path: inline, O(1)) ----------------------------
  // `hooks_` also covers cells a snapshot still reads: on_cell_edit() then
  // moves the array first, so take references into it only afterwards.
  void move_cell(Id cell, Point loc) {
    const std::size_t i = check_cell(cell);
    if (hooks_) on_cell_edit(cell, kMove, cells_[i].loc.x, cells_[i].loc.y);
    cells_[i].loc = loc;
  }
  /// move_cell for many cells: cells[i] goes to locs[i] (spans of equal
  /// size; ids distinct). Runs on the thread pool when nothing records
  /// edits (tracking off, no transaction), serially otherwise.
  void move_cells(std::span<const Id> cells, std::span<const Point> locs);
  void resize_cell(Id cell, Dbu width, Dbu height) {
    const std::size_t i = check_cell(cell);
    if (hooks_) on_cell_edit(cell, kResize, cells_[i].width, cells_[i].height);
    Cell& c = cells_[i];
    c.width = width;
    c.height = height;
  }
  void set_fixed(Id cell, bool fixed) {
    const std::size_t i = check_cell(cell);
    if (cells_[i].fixed == fixed) return;
    if (hooks_) on_cell_edit(cell, kFixed, cells_[i].fixed, 0);
    cells_[i].fixed = fixed;
  }
  /// Records the orientation only. Readers bake orientation into the cell's
  /// size and pin offsets; an engine that flips a cell updates those with
  /// resize_cell / set_pin_offset in the same batch.
  void set_orient(Id cell, Orient o) {
    const std::size_t i = check_cell(cell);
    if (hooks_) on_cell_edit(cell, kOrient, static_cast<Dbu>(cells_[i].orient), 0);
    cells_[i].orient = o;
  }
  void set_placed(Id cell, bool placed) {
    const std::size_t i = check_cell(cell);
    if (cells_[i].placed == placed) return;
    if (hooks_) on_cell_edit(cell, kPlaced, cells_[i].placed, 0);
    cells_[i].placed = placed;
  }
  /// Makes sure no snapshot reads the cell array itself, so that cell edits
  /// from here on happen in place. An engine that keeps a cells() span or a
  /// `const Cell&` across its own moves calls this before taking them;
  /// otherwise the first move after a SnapshotPublisher was created may put
  /// the cells elsewhere and leave the span on the old values. Costs one copy
  /// of the cells the first time after a publisher was created, else nothing.
  void own_cells() {
    if (loans_.cells.lent()) [[unlikely]] take_cells();
  }
  void set_pin_offset(Id pin, Point offset);
  /// Shapes of the design's pins; null when the input has none. Input data:
  /// set_pin_shape() is for readers and tests, and cannot be undone.
  void set_pin_shapes(std::shared_ptr<const PinShapes> shapes);
  const std::shared_ptr<const PinShapes>& pin_shapes() const { return pin_shapes_; }
  void set_pin_shape(Id pin, std::int32_t shape);
  void set_net_weight(Id net, double weight);
  /// Gives a net a non-default rule (kInvalidId = back to the default).
  void set_net_rule(Id net, Id rule);
  /// Layers the router has to use for the net (see Net::min_layer); -1 = no limit.
  void set_net_layers(Id net, int min_layer, int max_layer, LayersBy by = LayersBy::User);

  /// Library cell (LEF MACRO) a cell instantiates, "" if none (e.g. Bookshelf
  /// nodes). Cold data in a side table; writers (DEF) and timing use it.
  void set_cell_master(Id cell, std::string_view master);
  std::string_view cell_master(Id cell) const {
    const std::size_t c = check_cell(cell);
    return c < cell_master_.size() && cell_master_[c] != kInvalidId ? master_names_.name(cell_master_[c])
                                                                   : std::string_view();
  }
  /// Distinct master names, and per cell its master name id (may be shorter
  /// than num_cells(); missing entries mean "no master").
  const NameTable& master_names() const { return master_names_; }
  std::span<const Id> cell_master_ids() const { return cell_master_; }

  /// Pre-sizes arrays, pools and name tables (e.g. from DEF section counts).
  void reserve(std::size_t num_cells, std::size_t num_nets, std::size_t num_pins);
  /// Repacks the connectivity pools (removes holes left by growing lists).
  /// Readers call it once after loading. Counts as a structural change.
  void compact();

  // --- Read access ---------------------------------------------------------
  // Spans stay valid until the next structural change (add/remove/connect),
  // and once a SnapshotPublisher was created, until the first edit of that
  // array after it (see own_cells()).
  // Counts include tombstoned objects: ids are [0, size()).
  std::span<const Cell> cells() const { return cells_; }
  std::span<const Net> nets() const { return nets_; }
  std::span<const Pin> pins() const { return pins_; }
  std::size_t num_cells() const { return cells_.size(); }
  std::size_t num_nets() const { return nets_.size(); }
  std::size_t num_pins() const { return pins_.size(); }
  const Cell& cell(Id id) const { return cells_.at(static_cast<std::size_t>(id)); }
  const Net& net(Id id) const { return nets_.at(static_cast<std::size_t>(id)); }
  const Pin& pin(Id id) const { return pins_.at(static_cast<std::size_t>(id)); }

  /// Pins of a net (driver first when built that way) / of a cell.
  std::span<const Id> net_pins(Id net) const { return net_pins_.list(check_net(net)); }
  std::span<const Id> cell_pins(Id cell) const { return cell_pins_.list(check_cell(cell)); }
  /// Top-level I/O pins (cell == kInvalidId).
  std::span<const Id> io_pins() const { return io_pins_; }
  /// The connectivity pools behind net_pins / cell_pins (for bulk copies).
  const IdListPool& net_pin_pool() const { return net_pins_; }
  const IdListPool& cell_pin_pool() const { return cell_pins_; }

  // --- Names (cold data, kept out of Cell/Net/Pin) -------------------------
  std::string_view cell_name(Id id) const { return cell_names_.name(id); }
  std::string_view net_name(Id id) const { return net_names_.name(id); }
  std::string_view pin_name(Id id) const { return pin_names_.name(pin_name_ids_.at(id)); }
  /// Id lookups by name among live objects; kInvalidId if absent.
  Id find_cell(std::string_view name) const { return cell_names_.find(name); }
  Id find_net(std::string_view name) const { return net_names_.find(name); }
  /// Pin `pin_name` of `cell`, or of the top-level I/O pins when `cell` is
  /// kInvalidId. Returns the first match if a cell has two such pins.
  Id find_pin(Id cell, std::string_view pin_name) const;
  const NameTable& cell_names() const { return cell_names_; }
  const NameTable& net_names() const { return net_names_; }
  /// Distinct pin names (a dictionary, not one entry per pin).
  const NameTable& pin_names() const { return pin_names_; }
  std::span<const Id> pin_name_ids() const { return pin_name_ids_; }
  /// Heap bytes held by the name tables.
  std::size_t name_memory_bytes() const;
  /// Heap bytes held by the whole design (arrays, pools, names, tracking).
  std::size_t memory_bytes() const;

  // --- Change tracking -----------------------------------------------------
  /// Off: mutations record nothing and the next flush reports `all`. Use it
  /// for full (non-incremental) runs. Default off: incremental engines, the
  /// snapshot publisher with partial copies, etc. call set_tracking(true).
  void set_tracking(bool on);
  bool tracking() const { return tracking_; }
  /// Changes accumulated since the last flush. Nets on dirty cells/pins are
  /// added only when flushing.
  const ChangeSet& pending() const { return pending_; }
  /// Ends a batch: completes the change set, hands it to every listener, bumps
  /// version() and starts a new set. Engines call it at consistent points
  /// (end of an iteration, a legalization pass, a reroute batch).
  std::uint64_t flush();
  /// Number of flushes so far. Changes only in flush().
  std::uint64_t version() const { return version_; }
  void subscribe(DesignListener* l);
  void unsubscribe(DesignListener* l);

  /// True while a Transaction is open.
  bool in_transaction() const { return !undo_marks_.empty(); }

 private:
  friend class Transaction;
  friend class SnapshotPublisher;
  friend struct detail::DesignAccess;

  enum Op : std::uint8_t {
    kMove, kResize, kFixed, kOrient, kPlaced,  // cell attribute (a, b = old values)
    kPinOffset,                       // pin (a, b = old offset)
    kNetWeight,                       // net (a = bit pattern of old weight)
    kNetRule,                         // net (a = old rule)
    kNetLayers,                       // net (a, b = old layers, aux = layers_by)
    kMaster,                          // cell (a = old master)
    kPinShape,                        // pin (a = old shape)
    kAddCell, kAddNet, kAddPin,       // undo pops the object
    kConnect,                         // pin, aux = net; undo detaches (last in net list)
    kDisconnect,                      // pin, aux = net, a = position in net list
    kRemoveCell, kRemoveNet,          // undo clears the tombstone
    kDie,                             // a = index into undo_rects_
    kRowHeight,                       // a = old row height
  };
  struct UndoRecord {
    Op op;
    Id id;
    Id aux;
    Dbu a;
    Dbu b;
  };

  [[noreturn]] static void bad_id(const char* what, Id id);
  std::size_t check_cell(Id id) const {
    if (static_cast<std::size_t>(static_cast<std::uint32_t>(id)) >= cells_.size()) bad_id("cell", id);
    return static_cast<std::size_t>(id);
  }
  Id check_net(Id id) const {
    if (static_cast<std::size_t>(static_cast<std::uint32_t>(id)) >= nets_.size()) bad_id("net", id);
    return id;
  }
  Id check_pin(Id id) const {
    if (static_cast<std::size_t>(static_cast<std::uint32_t>(id)) >= pins_.size()) bad_id("pin", id);
    return id;
  }

  void on_cell_edit(Id cell, Op op, Dbu a, Dbu b);
  void record(Op op, Id id, Id aux = kInvalidId, Dbu a = 0, Dbu b = 0) {
    if (!undo_marks_.empty()) undo_.push_back({op, id, aux, a, b});
  }
  bool tracking_active() const { return tracking_ && !pending_.all; }
  void mark_structure();
  void update_hooks() { hooks_ = tracking_active() || !undo_marks_.empty() || loans_.cells.lent(); }

  // Write access: every edit goes through these, so memory that a snapshot
  // reads is never written. Cell attribute edits check `hooks_` instead.
  std::vector<Cell>& edit_cells() { own_cells(); return cells_; }
  std::vector<Net>& edit_nets() { loans_.nets.own(nets_); return nets_; }
  std::vector<Pin>& edit_pins() { loans_.pins.own(pins_); return pins_; }
  IdListPool& edit_net_pins() { loans_.net_pins.own(net_pins_); return net_pins_; }
  IdListPool& edit_cell_pins() { loans_.cell_pins.own(cell_pins_); return cell_pins_; }
  std::vector<Id>& edit_io_pins() { loans_.io_pins.own(io_pins_); return io_pins_; }
  NameTable& edit_cell_names() { loans_.cell_names.own(cell_names_); return cell_names_; }
  NameTable& edit_net_names() { loans_.net_names.own(net_names_); return net_names_; }
  NameTable& edit_pin_names() { loans_.pin_names.own(pin_names_); return pin_names_; }
  std::vector<Id>& edit_pin_name_ids() { loans_.pin_name_ids.own(pin_name_ids_); return pin_name_ids_; }
  NameTable& edit_master_names() { loans_.master_names.own(master_names_); return master_names_; }
  std::vector<Id>& edit_cell_master() { loans_.cell_master.own(cell_master_); return cell_master_; }
  void take_cells();  ///< own_cells() when they are lent; kept out of line, off the hot path
  void release_loans() noexcept;
  void undo_to(std::size_t mark);
  void undo_one(const UndoRecord& r);
  void detach(Id pin, Id net, std::uint32_t pos);
  void put_master(Id cell, Id master);

  std::string name_;
  Rect die_;
  Dbu row_height_ = 0;
  std::vector<Cell> cells_;
  std::vector<Net> nets_;
  std::vector<Pin> pins_;
  IdListPool net_pins_;             ///< list index == net id
  IdListPool cell_pins_;            ///< list index == cell id
  std::vector<Id> io_pins_;         ///< pins with cell == kInvalidId

  NameTable cell_names_;            ///< id == cell id
  NameTable net_names_;             ///< id == net id
  NameTable pin_names_;             ///< distinct pin names
  std::vector<Id> pin_name_ids_;    ///< pin id -> pin_names_ id

  // Floorplan / library side data (cold).
  double dbu_per_micron_ = 0.0;
  std::vector<Row> rows_;
  NameTable site_names_;
  RouteGrid route_grid_;
  std::vector<RoutingLayer> routing_layers_;
  std::vector<TrackGrid> tracks_;
  std::vector<Rect> soft_blockages_;
  std::vector<Rect> hard_blockages_;
  std::vector<RoutingBlockage> routing_blockages_;
  std::vector<RouteRule> route_rules_;
  CellEdgeRules cell_edge_rules_;
  std::shared_ptr<const ViaTypes> via_types_;
  std::shared_ptr<const PgNetwork> pg_;
  std::shared_ptr<const MasterShapes> master_shapes_;
  std::shared_ptr<const PinShapes> pin_shapes_;
  std::shared_ptr<const CellLibrary> library_;
  NameTable master_names_;
  std::vector<Id> cell_master_;     ///< cell id -> master_names_ id (may be short)

  // Session state: not copied with the design.
  bool tracking_ = false;
  bool hooks_ = false;              ///< tracking_active() || in_transaction() || cells lent
  struct Loans {                    ///< arrays that snapshots read in place
    detail::Lender<std::vector<Cell>> cells;
    detail::Lender<std::vector<Net>> nets;
    detail::Lender<std::vector<Pin>> pins;
    detail::Lender<IdListPool> net_pins, cell_pins;
    detail::Lender<std::vector<Id>> io_pins, pin_name_ids, cell_master;
    detail::Lender<NameTable> cell_names, net_names, pin_names, master_names;
  };
  Loans loans_;
  std::uint64_t version_ = 0;
  ChangeSet pending_;
  std::vector<DesignListener*> listeners_;
  std::vector<UndoRecord> undo_;
  std::vector<std::size_t> undo_marks_;  ///< undo_ size at each open transaction
  std::vector<Rect> undo_rects_;
};

}  // namespace hermes
