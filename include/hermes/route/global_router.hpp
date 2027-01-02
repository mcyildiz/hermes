#pragma once

// Global router: pattern routing, negotiated-congestion rip-up and reroute
// (A* maze), greedy layer assignment, and incremental rerouting of selected
// nets or regions.
//
//   GlobalRouter gr(opts);
//   gr.route(design, &ctl);                          // full route
//   gr.reroute(design, {.nets = {n1, n2}});          // rip up + reroute 2 nets,
//                                                    // then repair overflow near them
//   gr.reroute_region(design, rect);                 // only route edges inside rect change
//   design.move_cell(c, p); design.flush();
//   gr.update(design);                               // reroute nets whose pins changed GCell
//
// Model. A 2-D GCell graph (route_graph.hpp): one edge between each pair of
// neighbouring GCells, its capacity the sum over the layers of that
// direction of the tracks crossing it (layer_capacity(), the same numbers
// the QoR report uses). Nets are decomposed into two-pin connections by a
// rectilinear MST over their pin GCells. The initial route chooses the L
// shapes of all connections of a net together, so that those leaving a pin on
// the same side share wire; connections that share none take the cheapest L or
// Z, where wire the net already has is free. Congestion only breaks ties in
// the shared choice: rip-up and reroute resolves it. Nets go in rounds that
// read a frozen usage (deterministic, parallel). Rip-up and reroute then
// repeats, while edges overflow: raise the history cost of overflowed edges,
// rip up the connections that use them (the wire between two pins or
// branches of a net) and join the net's parts again with A*, from any point
// of one to any point of another, in a window that grows each time the net is
// tried. An edge costs 1, plus up to full_cost as it fills, plus its history,
// plus the penalty per track of overflow.
// Nets are rerouted in chunks, larger where few nets share a congested spot
// (the nets of a spot are spread over the chunks): all nets of a chunk in parallel
// against the same frozen congestion, even where their search windows
// overlap, then committed one by one in a fixed order. A route that would
// overflow an edge on which the chunk's earlier commits took tracks is
// dropped and the net retried in the next chunk. Costs are updated between
// chunks, so the result does not depend on the thread count. Then connections
// that can be shorter over free tracks are made so, and the layers of each net
// are chosen together for the fewest vias without overflow.
//
// Nets with all pins in one GCell have no edge in that graph. They get a
// Steiner tree on their real pin positions, with L shapes that share wire, on
// the lowest routing layer of each direction. With local_net_tracks, they
// take tracks from the graph's edges: all wire of such nets in a GCell, over
// the GCell's side, is the tracks the other nets lose at its borders.
//
// Real wires. The graph's routes run from GCell to GCell. The real wires of a
// net follow from its route: each straight wire goes to the track where it
// makes the net shortest inside its row or column of GCells (nearest to the
// median of the pins and wires it joins), and each pin is joined to the nearest
// wire of the net, on the pin's own layer and at a point inside its shape
// (hermes/route/pin_access.hpp). All wires are on tracks (hermes/route/tracks.hpp), but for
// a short piece at a pin that is not; different nets may overlap.
// The route itself does not change, nor does the overflow. Totals (wirelength,
// vias), shapes and usage per layer are those of the real wires.
//
// Locality. Every reroute takes a fence (default: the whole grid). Only
// route edges with both ends inside the fence are ripped up; the rest of a
// net's route is kept and its cut ends become terminals, so a region reroute
// reconnects the net inside the region and changes nothing outside it. The
// repair phase after an incremental reroute only rips up nets that use
// overflowed edges inside the window around the rerouted nets, and only
// their part inside that window. Nets outside never change.
// A rerouted net whose pins did not move keeps its old route when the new one
// would add overflow, and the repair ends in the best state it went through:
// rerouting without cell moves never raises the overflow.
//
// Status of wires (hermes/route/wire_status.hpp). The wires of a net that are
// kept (Fixed) stay on their tracks and layers and count in the usage. No
// route, reroute or repair changes them, nor does clear_routes(); on another
// GCell grid they take the tracks where they cross its borders. Their net
// gets no other wires: pins that have moved away stay unconnected
// (kept_nets()) until the status changes or the wires are removed.
//
// State. Routes, usage and history live in the router (indexed by net id),
// never in Design. The router reads Design only; it is not thread safe (run
// it from one thread, e.g. a job) but uses the par:: pool inside. With a
// RunControl it reports progress and stops at chunk boundaries when
// cancelled, leaving every net with either its old or its new route.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/par/job.hpp"
#include "hermes/par/stage_clock.hpp"
#include "hermes/place/congestion.hpp"
#include "hermes/route/kept_tracks.hpp"
#include "hermes/route/pin_density.hpp"
#include "hermes/route/route_demand.hpp"
#include "hermes/route/route_graph.hpp"
#include "hermes/route/route_shapes.hpp"
#include "hermes/route/route_usage.hpp"
#include "hermes/route/wire_status.hpp"

namespace hermes {

/// How nets with a layer range (Net::min_layer, max_layer: a layer group) get
/// the tracks of their layers.
enum class LayerGroupPriority {
  Off,       ///< Like all others; only their layers are chosen first.
  First,     ///< Routed in a pass of their own; the other nets go around them.
  Together,  ///< Routed with the others, which have to make way.
};

struct GlobalRouterOptions {
  /// GCell grid. 0 = auto: square GCells of `gcell_rows` row heights.
  /// A Bookshelf .route grid in the design takes precedence.
  int grid_x = 0;
  int grid_y = 0;
  double gcell_rows = 6.0;
  /// > 0: the automatic GCell side is this many tracks of `gcell_layer`
  /// (a layer name of the design, M2 for its second layer, or a number from
  /// 1 = bottom) instead of gcell_rows. GCells get at least this many tracks.
  double gcell_tracks = 0.0;
  std::string gcell_layer;
  /// Wires of nets inside one GCell take tracks away from the other nets.
  bool local_net_tracks = false;
  int max_grid = 1024;              ///< Auto grid cap per side.
  /// > 0: the placer's 2-D map (make_map) uses this uniform capacity per
  /// GCell in DBU of wire and `macro_blockage` (the old model). 0: the map
  /// is in tracks from the layer stack, on the same scale as the router.
  double capacity_per_gcell = 0.0;
  double macro_blockage = 0.8;
  /// Lowest and highest layer for wires, by name ("M2") or number from 1.
  /// Empty: the second and the highest wiring layer, see RouteUsageOptions.
  std::string bottom_routing_layer, top_routing_layer;
  /// Layers macros block (see RouteUsageOptions).
  int macro_blocked_layers = 4;
  /// Tracks kept free for power/ground where the design has no PG shapes
  /// (see RouteUsageOptions::pg_reserve).
  std::vector<double> pg_reserve;
  /// A gap between PG shapes along a track is usable if it is at least
  /// 2 * end-of-line spacing + pg_mar_factor * shortest legal wire (see
  /// RouteUsageOptions::pg_mar_factor).
  double pg_mar_factor = 2.0;
  bool routing_blockages = true;  ///< See RouteUsageOptions::routing_blockages.
  /// A via that passes through a layer on which its net has no wire takes part
  /// of a track there (stacked_via_demand()). Rip-up and reroute has no layers
  /// yet: it works with an estimate from the pattern routes.
  bool stacked_via_tracks = true;
  /// Two pins of a net closer than this may be joined right on the layer of the
  /// lower one if that is below the bottom routing layer.
  /// Such wires take no tracks. The limit is direct_pin_connection_gcells
  /// times the GCell side, or, if direct_pin_connection_length > 0, that
  /// length: in microns, or with direct_pin_connection_in_dbu (and where the
  /// design has no microns) in design units. Both 0: off. Not used with a
  /// contest's .route grid, which wants every pin's GCell reached.
  double direct_pin_connection_gcells = 1.0;
  double direct_pin_connection_length = 0.0;
  bool direct_pin_connection_in_dbu = false;

  // --- Routing --------------------------------------------------------------
  int initial_rounds = 8;           ///< Pattern-route rounds (each reads the usage of the previous ones).
  /// Pattern route: choose the L shapes of a net's connections together, so
  /// that connections leaving a pin on the same side share their wire; off:
  /// one by one, each sharing only with those before it.
  bool pattern_overlap = true;
  /// Weight of congestion against shared wire in that choice. 1: as much as
  /// in the other pattern costs. 0: congestion only decides between choices
  /// of equal length (rip-up and reroute resolves it later).
  double pattern_congestion = 0.0;
  /// See LayerGroupPriority. Nothing changes in a design without layer ranges.
  LayerGroupPriority layer_group_priority = LayerGroupPriority::Together;
  /// Together, with set_timing(): where a net that fails its timing is on an
  /// edge that overflows for this many iterations, nets of layer groups with
  /// more than layer_group_spare_slack ps of slack leave it. 0: never.
  int layer_group_patience = 4;
  double layer_group_spare_slack = 50.0;
  /// Together: a net of a layer group moves to other tracks of its layers when an
  /// edge overflows if it gets longer by at most this share. Less than 0: never.
  double layer_group_detour = 0.05;
  double layer_group_aside = 0.3;   ///< Share of the other nets' congestion cost that a net of a layer group sees.
  /// Timing-aware routing, with set_timing(): of the nets that fail, up to
  /// timing_share of all nets, worst first, get priority like a layer group
  /// with all layers: ways and layers as if the other nets were not there.
  /// Their slack is that of the routes before, or an estimate.
  bool timing = false;
  double timing_share = 0.15;
  /// Nets whose wires are all Detailed or Fixed and connect all their pins are
  /// not routed. false: Detailed wires are replaced like Global ones.
  bool keep_detailed = true;
  /// Timing per connection, with set_pin_timing(); with or without `timing`.
  /// Every sink gets a criticality from 0 to 1, from its slack and from the ps
  /// that a longer wire costs there. A net with critical sinks connects them
  /// first, close to the driver, and cares the less about congestion the more
  /// critical a connection is.
  bool pin_timing = true;
  /// How much wire and overflow timing may cost, 0 to 1. A connection's cost per
  /// GCell is 1 + (1 - timing_balance * criticality) * congestion. 0: the
  /// routes without timing.
  double timing_balance = 0.7;
  /// A sink is critical if this many GCells of detour would make it fail, the
  /// more the fewer it takes.
  double timing_reach = 20.0;
  /// Criticality of a sink with slack 0; those that fail get up to 1.
  double timing_at_zero = 0.8;
  /// At most this many times, rip-up and reroute asks for the slack again, on the routes
  /// as they are, and takes back detours of nets that are critical now.
  int timing_updates = 6;
  /// Nets with a sink at least this critical choose their layers before others. 0: no.
  double timing_layers = 0.8;
  /// Where the layers of a critical net with a layer range are full: a detour on
  /// them or the direct way on others, whichever is faster. Off: its layers.
  bool timing_layer_choice = true;
  int max_iterations = 100;         ///< Rip-up and reroute iterations (full route).
  int maze_margin = 8;              ///< GCells added around a connection's box for the A* search.
  /// Rip up and reroute only the connections of a net (its wire between two
  /// pins or branches) that overflow, not the whole net, within rrr_margin
  /// GCells, and margin_growth more each time the net is tried again. Falls
  /// back to the whole net where that fails.
  bool local_rrr = true;
  int rrr_margin = 8;
  double margin_growth = 1.0;
  int retry_spacing = 8;            ///< Nets tried this many times wait one more iteration before the next.
  /// Both while more than crowded_share of all GCell edges overflow: most nets
  /// there find no better way, however often and widely they are tried.
  int crowded_rrr_margin = 4;
  int crowded_retry_spacing = 3;
  double crowded_share = 0.02;
  /// In windows of up to this many GCells a side with more nets to leave than
  /// tracks (find_dense_spots()), the overflow on the border is no reason to
  /// reroute a net with a pin inside, once no track there is free. 0: off.
  int dense_spot_size = 4;
  double full_cost = 4.0;           ///< Cost of a full edge above that of an empty one (1), rising smoothly before.
  double history_increment = 5.0;   ///< Added per iteration in which an edge overflows.
  double overflow_penalty = 4.0;    ///< Initial penalty per overflowed track.
  double penalty_growth = 1.5;      ///< Penalty factor per iteration.
  double max_penalty = 8.0;
  /// Rip-up and reroute stops when the last stall_iterations iterations
  /// together lowered the best overflow by less than stall_min_gain (0 =
  /// never; short repairs use at most half their iterations).
  int stall_iterations = 10;
  double stall_min_gain = 0.03;
  /// Nets rerouted at once against the same frozen congestion. The result
  /// depends on it, but not on the thread count. Larger chunks go stale:
  /// more nets pick the same free tracks and must retry.
  int chunk_nets = 64;
  /// Rip-up and reroute takes up to max_chunk_nets at once, as long as no more
  /// than nets_per_spot of them, on average, leave the same congested spot
  /// (threads wait at the end of each chunk). 0 = chunk_nets always.
  int max_chunk_nets = 1024;
  double nets_per_spot = 0.5;
  int max_retries = 8;              ///< Conflicts after which a net's route is taken anyway.
  double bend_cost = 0.5;           ///< Pattern route: cost per bend (fewer vias).
  int big_net_pins = 64;            ///< Larger nets search from the connection's pin only, not the tree.
  double maze_bend_cost = 1.0;      ///< Rip-up and reroute: cost per bend (fewer vias).
  int shorten_passes = 1;           ///< After it: rounds that shorten wires where tracks are free (no new overflow).
  bool layer_assignment = true;
  int layer_passes = 0;             ///< Layer assignment: more rounds in which every net chooses its layers again.
  double layer_fill = 1.0;          ///< Layer assignment: cost of the last free track of a layer, in vias.
  double layer_length = 0.25;       ///< Layer assignment: cost, in vias, per layer a run is off the one for its length.

  // --- Incremental ------------------------------------------------------------
  int repair_margin = 4;            ///< GCells around rerouted nets searched for overflow to repair.
  int repair_iterations = 8;        ///< At most; a repair ends once there is no more overflow nearby than before the reroute.
  /// Overflow penalty for incremental reroutes and their repair. 0 = where
  /// the last full route's negotiation ended (the other nets have settled
  /// under it; on a congested 250k-net design this gave less overflow and
  /// wirelength than restarting at overflow_penalty).
  double incremental_penalty = 0.0;

  bool operator==(const GlobalRouterOptions&) const = default;
};

/// What the router has to know about the timing of a net, from any engine.
struct NetTiming {
  Id driver = kInvalidId;    ///< Pin.
  double load_ps = 0.0;      ///< What a um more of its wire costs all sinks, by the load of the driver.
  struct Sink {
    Id pin = kInvalidId;
    double slack = 0.0;      ///< ps
    double path_ps = 0.0;    ///< What a um more between the driver and this sink costs it besides, by the resistance.
  };
  /// For a net with a layer range: how many times as much both are on other layers.
  double load_off = 1.0, path_off = 1.0;
  std::vector<Sink> sinks;   ///< Those with a constraint.
};
/// Fills in a net, from many threads; false: no timing there.
using NetTimings = std::function<bool(Id net, NetTiming& out)>;

struct GlobalRouteResult {
  double total_overflow = 0.0;      ///< 2-D edge overflow, tracks.
  double max_utilization = 0.0;     ///< 2-D edges with capacity.
  /// In DBU, all pins connected at their real positions.
  double wirelength = 0.0;
  /// The routes from GCell center to GCell center: no pins, no nets inside one GCell.
  double gcell_wirelength = 0.0;
  std::size_t local_nets = 0;       ///< Nets with all pins in one GCell (included in nets_routed).
  double local_wirelength = 0.0;    ///< Their wire, DBU (included in wirelength).
  std::uint64_t local_vias = 0;     ///< Their vias (included in vias).
  std::size_t overflow_edges = 0;
  /// Part of total_overflow that every routing has at least, because more nets
  /// must leave some spots than there are tracks (find_dense_spots()).
  double pin_overflow = 0.0;
  std::size_t dense_spots = 0;      ///< Such windows; they overlap.
  std::uint64_t vias = 0;
  double layer_overflow = 0.0;      ///< 3-D (per layer) edge overflow after layer assignment.
  int iterations = 0;               ///< Rip-up and reroute iterations run.
  std::size_t nets_routed = 0;
  bool cancelled = false;
  std::vector<par::StageTime> stages;  ///< Time per stage of a full route, in order.
  // Steiner trees (RouteStage::Steiner, and Pattern on them):
  std::size_t steiner_points = 0;
  std::size_t steiner_moved = 0;    ///< Moved off blocked or full GCells.
  std::size_t steiner_dropped = 0;  ///< No good GCell nearby: neighbours joined directly.
  double spanning_length = 0.0;     ///< RouteStage::Steiner: spanning trees of the same nets, DBU (wirelength: the Steiner trees).
};

/// The steps of a full route, to run one at a time (run_stage()).
enum class RouteStage {
  /// Steiner trees for all nets, kept for the next Pattern. Not part of a
  /// full route, which splits nets by spanning trees. Routes stay as they are.
  Steiner,
  Pattern,       ///< New L and Z routes for all nets, on the Steiner trees if there are any.
  RipupReroute,  ///< Resolves overflow, continuing from the current routes, costs and penalty.
  LayerAssign,   ///< Puts the routes on layers.
};
const char* route_stage_name(RouteStage s);

/// An incremental request. `nets` are ripped up (inside `fence`) and
/// rerouted; then, with `repair`, the overflow they caused nearby (on edges
/// whose use grew, within repair_margin GCells of their boxes) is resolved.
/// Overflow that was there before is left alone.
struct RerouteRequest {
  std::vector<Id> nets;
  std::optional<Rect> fence;        ///< DBU. Nothing outside it changes.
  bool repair = true;
  int repair_iterations = -1;       ///< -1: options().repair_iterations.
  /// Fill the RerouteResult overflow and wirelength fields (a scan over all
  /// edges and nets: costs more than rerouting a few nets).
  bool report = false;
};

struct RerouteResult {
  std::size_t nets_rerouted = 0;
  std::size_t nets_repaired = 0;    ///< Rip-ups of other nets during repair (a net can count per iteration).
  std::size_t nets_local = 0;       ///< update(): nets rerouted inside their only GCell (nothing else changes).
  std::size_t nets_kept = 0;        ///< Asked for, but their wires are kept (wire_kept()).
  std::size_t nets_skipped = 0;     ///< Could not be connected inside the fence (kept as they were).
  int iterations = 0;
  // With RerouteRequest::report:
  double overflow_before = 0.0;     ///< 2-D overflow in the repair region.
  double overflow_after = 0.0;
  double total_overflow = 0.0;      ///< Whole design, after.
  double wirelength_delta = 0.0;    ///< DBU.
  bool cancelled = false;
  double seconds = 0.0;
};

/// Global router. Also the congestion oracle the placer queries during
/// routability-driven placement (make_map / estimate_congestion), on the same
/// GCell grid and track capacities.
class GlobalRouter {
 public:
  explicit GlobalRouter(GlobalRouterOptions opts = {});
  ~GlobalRouter();
  GlobalRouter(const GlobalRouter& o);
  GlobalRouter& operator=(const GlobalRouter& o);
  GlobalRouter(GlobalRouter&&) noexcept;
  GlobalRouter& operator=(GlobalRouter&&) noexcept;

  const GlobalRouterOptions& options() const { return opts_; }
  /// Options take effect on the next full route() (grid/capacity options) or
  /// the next call (routing options).
  void set_options(const GlobalRouterOptions& o) { opts_ = o; }

  /// The GCell grid this router uses for a design.
  /// Throws std::runtime_error if gcell_layer is not a layer of the design.
  BinGrid gcell_grid(const Design& design) const;

  // --- Placer-side estimate ---------------------------------------------------
  /// GCell map sized to the router's grid with capacities and blockages set.
  CongestionMap make_map(const Design& design) const;
  /// Fast routability estimate used inside placement (RUDY, converted to
  /// tracks when the map is in tracks). Wires that are kept (wire_kept()) count
  /// where they are, and their nets only with what they still need.
  void estimate_congestion(const Design& design, CongestionMap& map) const;
  /// A quick look at where the wires will go: the L and Z routes of the pattern
  /// stage on a grid of its own, of square GCells `gcell_rows` rows high (0, or
  /// a grid in the design: the router's own). No rip-up and reroute, no
  /// detours, no layers, no timing. The routes of this router are not touched.
  /// Of these, only wires that are kept (wire_kept()) count; `kept`: those of
  /// another router instead.
  RouteDemand pattern_demand(const Design& design, double gcell_rows = 0.0, const GlobalRouter* kept = nullptr) const;
  /// The tracks that kept wires take on this grid, and what their nets still
  /// need. Null: no net has any. Made once, as long as wires and grid stay.
  std::shared_ptr<const KeptTracks> kept_tracks(const Design& design, const BinGrid& grid) const;
  /// Spots where more nets must leave than there are tracks, with the cells
  /// where they are now, on the router's GCells and empty layers. Needs no
  /// routes and does not look at them, but for wires that are kept: they take
  /// tracks. A net whose kept wires lead out of a GCell is not counted beside
  /// them, also if it needs more. See pin_density.hpp.
  DenseSpots dense_spots(const Design& design, int max_size = 4) const { return dense_spots(design, DenseSpotOptions{.max_size = max_size}); }
  DenseSpots dense_spots(const Design& design, const DenseSpotOptions& o) const;

  /// The GCell graph with its track capacities, without routes and kept wires;
  /// `via_room`: see RouteUsageOptions::via_room.
  RouteGraph empty_graph(const Design& design, bool via_room = false) const;

  // --- Full route -------------------------------------------------------------
  /// Routes every net from scratch (clears all state and history).
  GlobalRouteResult route(const Design& design, RunControl* ctl = nullptr);
  /// route(), then fills `map` (rebuilt with make_map() if its grid differs)
  /// with the routed 2-D demand, in the map's units.
  GlobalRouteResult route(const Design& design, CongestionMap& map, RunControl* ctl = nullptr);

  /// One step of a full route. RipupReroute and LayerAssign throw
  /// std::runtime_error without routes for the design as it is now. A
  /// Steiner point never binds later steps: rip-up and reroute connects pins.
  GlobalRouteResult run_stage(const Design& design, RouteStage stage, RunControl* ctl = nullptr);
  /// Routes exist and have layers: not left halfway by run_stage() or a cancel.
  bool complete() const;
  /// The net has a route, made for its pins and layer range as they are now.
  /// Pins added elsewhere, or none at all, make it out of date.
  bool route_is_current(const Design& design, Id net) const;
  /// How well the nets with a layer range (Net::min_layer) keep to it. A wire
  /// goes outside only where the range is more than a track over its capacity.
  struct RangeStats {
    std::size_t nets = 0, nets_outside = 0;    ///< With a range; with a wire outside it.
    std::size_t edges = 0, edges_outside = 0;  ///< GCell edges of these nets.
  };
  RangeStats range_stats(const Design& design) const;
  /// Where the router learns the slack of nets, for layer_group_priority and timing:
  /// `slack` returns a function from net to slack in ps that many threads can
  /// call. Asked for when a route starts (timing) and when overflow stays. Null: no timing.
  void set_timing(std::function<std::function<double(Id)>()> slack);
  /// Where the router learns the timing of pins, for pin_timing. Asked when a
  /// route starts, for the routes there are or an estimate, and with `draft`
  /// during rip-up and reroute: net_shapes() then gives the routes as they
  /// are at that moment, whose layers mean nothing yet. Null: no timing.
  void set_pin_timing(std::function<NetTimings(bool draft)> ask);
  /// The routes match the design's pins and macros, and the options that make
  /// the grid and its capacity.
  bool routes_current(const Design& design) const;
  bool has_steiner_trees() const;

  // --- Incremental ------------------------------------------------------------
  RerouteResult reroute(const Design& design, const RerouteRequest& req, RunControl* ctl = nullptr);
  /// Reroutes, inside `area`, every net that has a pin in it or a route
  /// through it. Routes outside `area` are untouched. A net that would need
  /// new wire outside keeps its route until update(): one with a pin outside
  /// that was joined directly to a pin that has moved away, too.
  RerouteResult reroute_region(const Design& design, const Rect& area, bool repair = true,
                               RunControl* ctl = nullptr, bool report = false);
  /// Brings the routes up to date with the design: routes new nets, drops
  /// removed ones and reroutes nets whose pin GCells changed (pins that moved
  /// within their GCell cost nothing, unless all of the net's pins are in it:
  /// then its short route is made again). Attached (attach()), only the nets the
  /// design reported dirty are checked; otherwise every net is (cheap: one
  /// hash per net). A changed floorplan or grid triggers a full route().
  RerouteResult update(const Design& design, RunControl* ctl = nullptr);
  /// Subscribes to the design's flushes to collect dirty nets for update().
  /// Turn design tracking on for that to narrow anything (otherwise flushes
  /// report `all` and update() checks every net).
  void attach(Design& design);
  void detach();

  // --- Taking routes out --------------------------------------------------------
  /// Routes that were taken out, to put back. Movable; empty by default.
  class RemovedRoutes {
   public:
    RemovedRoutes();
    ~RemovedRoutes();
    RemovedRoutes(RemovedRoutes&&) noexcept;
    RemovedRoutes& operator=(RemovedRoutes&&) noexcept;
    std::size_t nets() const;

   private:
    friend class GlobalRouter;
    struct Data;
    std::unique_ptr<Data> data_;
  };
  /// Takes the routes of these nets out; their tracks are free again. The next
  /// update() routes those that are still in the design. Nets without a route
  /// are left out.
  /// Wires that are kept (wire_kept()) stay, unless `with_kept`; a net with
  /// nothing else is left out then, too.
  RemovedRoutes remove_routes(const Design& design, std::span<const Id> nets, bool with_kept = true);
  /// Takes out all routes, with the graph: routed() is false afterwards.
  /// Wires that are kept (wire_kept()) go only with `with_kept`.
  RemovedRoutes remove_all_routes(bool with_kept = false);
  /// Forgets all routes but wires that are kept: routed() is false afterwards.
  void clear_routes();
  /// Puts them back, in place of what the nets have now. Returns how many nets
  /// got their route: none if there was a full route in between, or after
  /// remove_all_routes(), any route. A net whose wires are kept now keeps those.
  std::size_t restore_routes(RemovedRoutes removed);
  /// Nets with a wire that touches `area`.
  std::vector<Id> nets_through(const Design& design, const Rect& area) const;

  // --- Status of wires ----------------------------------------------------------
  // Each wire and each via stack of a net has one, by its place in
  // net_shapes() and RouteShapes. Setting it changes no wire: the other wires
  // of a net with kept ones change when the net is routed the next time.
  bool has_wires(Id net) const;
  /// Whether any wire or via of the net is kept (wire_kept()). Cheap.
  bool has_kept(Id net) const;
  /// Whether all are.
  bool all_kept(Id net) const;
  /// Whether any net has a wire or via with status Global.
  bool has_global_wires() const;
  /// All wires that are not Global, for other threads. Null: there are none (no memory needed).
  std::shared_ptr<const StoredWires> statuses() const;
  /// Takes wires that were made elsewhere (DEF, .hdb) in place of all routes
  /// there are; null: none. There is no graph then: routed() is false, and the
  /// next route() leaves alone what is kept, and detailed wires as
  /// GlobalRouterOptions::keep_detailed says. Global ones are only for looking
  /// at. `wires` belongs to the router from now on. Throws
  /// std::invalid_argument if a net or layer is not in the design.
  struct WiresTaken {
    std::size_t nets = 0;       ///< With wires.
    std::size_t fixed = 0;      ///< Of these, with kept ones,
    std::size_t global = 0;     ///< with nothing but Global ones,
    std::size_t open = 0;       ///< and of the others, those where wires do not connect all pins.
  };
  WiresTaken set_wires(const Design& design, std::shared_ptr<StoredWires> wires);
  /// The wires for a file: all there are, or those of the nets that have others
  /// than Global ones (StoredWires::without_global() takes the Global ones out).
  /// Null: none.
  std::shared_ptr<const StoredWires> wires(const Design& design, bool with_global) const;
  /// Nets that have Detailed wires.
  std::size_t detailed_nets() const;
  /// Wires and vias of nets, by WireStatus. A stack counts as one via per cut
  /// layer, as in the results of a route and in a DEF.
  struct StatusCount {
    std::vector<std::size_t> wires, vias;
    std::size_t nets = 0;       ///< With wires.
    std::size_t nets_kept = 0;  ///< Of these, with wires that are kept.
  };
  /// Some wires and vias of a net, or all.
  struct WirePick {
    Id net = kInvalidId;
    bool all = true;
    std::vector<std::uint32_t> wires, vias;
  };
  StatusCount count_statuses(const Design& design, std::span<const Id> nets) const;
  StatusCount count_statuses(const Design& design, std::span<const WirePick> wires) const;
  /// The wires that touch `area`, and the vias inside.
  std::vector<WirePick> wires_in(const Design& design, const Rect& area) const;
  struct StatusChange {
    std::size_t nets = 0;       ///< With a change.
    std::size_t wires = 0, vias = 0;
    std::size_t same = 0;       ///< Nets where all had it already.
    std::size_t no_wires = 0;   ///< Nets without wires, or without those asked for.
    std::size_t no_layers = 0;  ///< Nets left as they were: their wires have no layers yet.
    std::size_t released = 0;   ///< Nets where wires were kept and may change now. Without routes these wires are gone.
    std::size_t outdated = 0;   ///< Of these: the next update() reroutes them.
    std::size_t lost = 0;       ///< restore_statuses(): nets with other wires by now, left as they are.
  };
  /// What set_wire_status() changed, to take it back. Movable; empty by
  /// default. Only the nets with a change: 4 bytes for one whose wires were
  /// all Global, about one byte per wire and via where just the status
  /// differs, and the wires themselves only where the router gave them up.
  class StatusUndo {
   public:
    StatusUndo();
    ~StatusUndo();
    StatusUndo(StatusUndo&&) noexcept;
    StatusUndo& operator=(StatusUndo&&) noexcept;
    std::size_t nets() const;
    std::size_t memory_bytes() const;

   private:
    friend class GlobalRouter;
    struct Data;
    std::unique_ptr<Data> data_;
  };
  StatusChange set_wire_status(const Design& design, std::span<const WirePick> wires, WireStatus to, StatusUndo* undo = nullptr);
  StatusChange set_wire_status(const Design& design, std::span<const Id> nets, WireStatus to, StatusUndo* undo = nullptr);
  struct StatusRestored {
    std::size_t nets = 0;       ///< Have their old status again.
    std::size_t outdated = 0;   ///< Of these: the next update() reroutes them, or joins them to their pins.
    std::size_t lost = 0;       ///< Have not: they have other wires by now.
    bool wires = false;         ///< Wires may have changed, not only their status.
  };
  /// Takes the newest change back. Exactly, if nothing was routed since. Else
  /// wires that were kept before come back in place of what their nets have
  /// now, and wires that are still there get their status.
  StatusRestored restore_statuses(const Design& design, StatusUndo undo);
  struct KeptNets {
    std::size_t nets = 0;       ///< With wires that are kept.
    std::size_t open = 0;       ///< Of these, not connected: a pin that no wire reaches, or wires in pieces.
    std::size_t open_pins = 0;
  };
  /// From where the wires and the pins are, for the nets whose pins moved or
  /// whose other wires are missing.
  KeptNets kept_nets(const Design& design) const;
  /// The same for any net: pins that no wire or via reaches.
  std::size_t open_pins(const Design& design, Id net) const;

  // --- Trials -----------------------------------------------------------------
  /// Records the routes of nets changed from here on, so a trial move
  /// (Transaction + reroute) can be undone: rollback_trial() restores them
  /// exactly (history is kept). Trials do not nest.
  void begin_trial();
  void commit_trial();
  void rollback_trial();
  bool in_trial() const;

  // --- Results ----------------------------------------------------------------
  bool routed() const;
  /// The routing graph (null before the first route).
  const RouteGraph* graph() const;
  /// A net's 2-D route edges (sorted graph edge ids) and their layers.
  std::span<const std::uint32_t> net_edges(Id net) const;
  std::span<const std::uint8_t> net_layers(Id net) const;
  /// Current totals (2-D overflow, wirelength, vias).
  GlobalRouteResult stats() const;
  /// Total 2-D overflow inside a DBU rectangle (edges with both ends in it).
  double overflow_in(const Rect& area) const;
  /// The real wires and vias of one net, connecting its pins where they are
  /// now. Pins that left their GCells since the net was routed are left out.
  void net_shapes(const Design& design, Id net, std::vector<WireSegment>& wires,
                  std::vector<ViaShape>* vias = nullptr) const;
  /// The same route from GCell center to GCell center, for tools that work on
  /// GCells (contest files). Nothing for a net inside one GCell.
  void net_gcell_shapes(const Design& design, Id net, std::vector<WireSegment>& wires,
                        std::vector<ViaShape>* vias = nullptr) const;
  /// An immutable copy of all routes with their layers, safe to read from
  /// any thread. Null before the first route, or when routes have no layers
  /// (cancelled full route, layer_assignment off). After clear_routes(): the
  /// wires that are kept.
  std::shared_ptr<const RouteShapes> shapes(const Design& design) const;
  /// 3-D usage of the current routes (per-layer demand/capacity in tracks,
  /// vias). Before any route, the estimate build_route_usage() on this
  /// router's grid.
  /// `clock`: nets that count in RouteUsage3D::first besides those with layers.
  RouteUsage3D route_usage(const Design& design, const std::function<bool(Id)>& clock = nullptr) const;
  /// How full the tracks of each layer are with wires, vias and what blocks
  /// them, for the timing engine. Null before a route.
  std::shared_ptr<const TrackFill> track_fill() const;

 public:
  struct State;  ///< Implementation (src/route/global_router.cpp).

 private:
  GlobalRouterOptions opts_;
  struct StatusMarks;
  StatusChange change_status(const Design& design, std::span<const Id> of_nets, std::span<const WirePick> of_wires, const StatusMarks* marks, WireStatus to, StatusUndo* undo);

  std::unique_ptr<State> st_;
};

}  // namespace hermes
