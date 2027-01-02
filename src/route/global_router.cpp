#include "hermes/route/global_router.hpp"

#include "local_route.hpp"
#include "short_wires.hpp"
#include "wire_parts.hpp"
#include "hermes/route/pin_access.hpp"
#include "net_tree.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <format>
#include <functional>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <unordered_map>

#include "hermes/config/declare.hpp"
#include "hermes/db/geometry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

namespace {
HERMES_LOG_CHANNEL(log_grt, "route.global");
HERMES_LOG_CHANNEL(log_rrr, "route.global.rrr");
HERMES_LOG_CHANNEL(log_inc, "route.global.incr");
HERMES_LOG_CHANNEL(log_la, "route.global.layer");

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

/// How far (GCells) a Steiner point may move off a blocked or full GCell.
constexpr int kSteinerRadius = 6;

template <class T>
void atomic_add(T& slot, T v) {
  std::atomic_ref<T>(slot).fetch_add(v, std::memory_order_relaxed);
}

/// Inclusive GCell box.
struct GBox {
  int x0 = 0, y0 = 0, x1 = -1, y1 = -1;
  bool empty() const { return x1 < x0 || y1 < y0; }
  void add(int x, int y) {
    if (empty()) {
      x0 = x1 = x;
      y0 = y1 = y;
      return;
    }
    x0 = std::min(x0, x);
    x1 = std::max(x1, x);
    y0 = std::min(y0, y);
    y1 = std::max(y1, y);
  }
  void add(const GBox& b) {
    if (b.empty()) return;
    add(b.x0, b.y0);
    add(b.x1, b.y1);
  }
  bool contains(int x, int y) const { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }
  bool overlaps(const GBox& b) const {
    return !empty() && !b.empty() && b.x0 <= x1 && x0 <= b.x1 && b.y0 <= y1 && y0 <= b.y1;
  }
  GBox expanded(int m, int nx, int ny) const {
    if (empty()) return *this;
    return {std::max(0, x0 - m), std::max(0, y0 - m), std::min(nx - 1, x1 + m), std::min(ny - 1, y1 + m)};
  }
  GBox intersect(const GBox& b) const {
    return {std::max(x0, b.x0), std::max(y0, b.y0), std::min(x1, b.x1), std::min(y1, b.y1)};
  }
  long long area() const { return empty() ? 0 : static_cast<long long>(x1 - x0 + 1) * (y1 - y0 + 1); }
};

/// Where a reroute may change routes: a box, optionally restricted to the
/// GCells marked in `mask` (row-major over the grid).
struct Region {
  GBox b;
  const std::vector<std::uint8_t>* mask = nullptr;
  int nx = 0;
  Region(GBox box = {}, const std::vector<std::uint8_t>* m = nullptr, int w = 0) : b(box), mask(m), nx(w) {}
  bool contains(int x, int y) const {
    return b.contains(x, y) && (!mask || (*mask)[static_cast<std::size_t>(y) * nx + x]);
  }
  bool full(int gx, int gy) const { return !mask && b.x0 == 0 && b.y0 == 0 && b.x1 == gx - 1 && b.y1 == gy - 1; }
};

/// 4-ary min-heap of (priority >= 0, node), ordered by priority, then node.
/// Both are packed into one integer: the bits of non-negative floats sort
/// like the floats.
class MinHeap {
 public:
  void clear() { v_.clear(); }
  bool empty() const { return v_.empty(); }
  void push(float f, int n) {
    const std::uint64_t k = (std::uint64_t{std::bit_cast<std::uint32_t>(f)} << 32) | static_cast<std::uint32_t>(n);
    std::size_t i = v_.size();
    v_.push_back(k);
    while (i > 0) {
      const std::size_t p = (i - 1) / 4;
      if (v_[p] <= k) break;
      v_[i] = v_[p];
      i = p;
    }
    v_[i] = k;
  }
  std::pair<float, int> pop() {
    const std::uint64_t top = v_.front(), k = v_.back();
    v_.pop_back();
    if (const std::size_t n = v_.size(); n > 0) {
      std::size_t i = 0;
      for (;;) {
        const std::size_t c = 4 * i + 1;
        if (c >= n) break;
        std::size_t m = c;
        for (std::size_t j = c + 1; j < std::min(c + 4, n); ++j) m = v_[j] < v_[m] ? j : m;
        if (v_[m] >= k) break;
        v_[i] = v_[m];
        i = m;
      }
      v_[i] = k;
    }
    return {std::bit_cast<float>(static_cast<std::uint32_t>(top >> 32)), static_cast<int>(static_cast<std::uint32_t>(top))};
  }

 private:
  std::vector<std::uint64_t> v_;
};

/// Sets of layers. Where there are many of them they are stored in as many
/// words as the design's layers need (one up to 32 layers).
constexpr std::size_t mask_words(std::size_t layers) { return (layers + 31) / 32; }
inline void set_layer(std::uint32_t* words, int layer) { words[layer / 32] |= std::uint32_t{1} << (layer % 32); }
class LayerBits {
 public:
  LayerBits() = default;
  LayerBits(const std::uint32_t* words, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) w_[i / 2] |= std::uint64_t{words[i]} << (32 * (i % 2));
  }
  static LayerBits lowest_only() {
    LayerBits b;
    b.w_[0] = 1;
    return b;
  }
  void set(std::size_t l) { w_[l / 64] |= std::uint64_t{1} << (l % 64); }
  bool has(std::size_t l) const { return (w_[l / 64] >> (l % 64) & 1) != 0; }
  bool any() const {
    std::uint64_t a = 0;
    for (std::uint64_t w : w_) a |= w;
    return a != 0;
  }
  // These two only if there is any.
  std::size_t lowest() const {
    std::size_t i = 0;
    while (w_[i] == 0) ++i;
    return 64 * i + static_cast<std::size_t>(std::countr_zero(w_[i]));
  }
  std::size_t highest() const {
    std::size_t i = kWords - 1;
    while (w_[i] == 0) --i;
    return 64 * i + 63 - static_cast<std::size_t>(std::countl_zero(w_[i]));
  }
  LayerBits& operator|=(const LayerBits& o) {
    for (std::size_t i = 0; i < kWords; ++i) w_[i] |= o.w_[i];
    return *this;
  }

 private:
  static constexpr std::size_t kWords = (kMaxRoutingLayers + 63) / 64;
  std::array<std::uint64_t, kWords> w_{};
};

/// Per-thread search scratch, sized to the largest grid seen. Stamps avoid
/// clearing arrays between searches.
struct Scratch {
  std::vector<std::uint32_t> nstamp;  // dist/prev valid
  std::vector<float> dist;
  std::vector<int> prev;
  std::vector<std::uint32_t> estamp;  // es: edge is the current net's own; es + 1: it was, before this reroute
  std::vector<std::uint32_t> near;    // es, es + 1: border of a dense spot the current net must leave (mark_near())
  std::vector<std::uint32_t> mstamp;  // node -> local id valid
  std::vector<int> local;
  std::vector<float> depth;           // way from the driver, GCells: of the nodes of a tree with NetCrit
  std::vector<std::int8_t> lmin, lmax;  // via computation
  std::vector<LayerBits> lmask;         // a net's layers per GCell
  std::uint32_t ns = 0, es = 0xffffffffu, ms = 0;
  MinHeap heap;
  std::vector<int> uf;

  void ensure(std::size_t nodes, std::size_t edges) {
    if (nstamp.size() < nodes) {
      nstamp.assign(nodes, 0);
      dist.assign(nodes, 0.0f);
      prev.assign(nodes, -1);
      mstamp.assign(nodes, 0);
      local.assign(nodes, -1);
      depth.assign(nodes, 0.0f);
      lmin.assign(nodes, 0);
      lmax.assign(nodes, 0);
      lmask.assign(nodes, {});
      ns = ms = 0;
    }
    if (estamp.size() < edges) {
      estamp.assign(edges, 0);
      near.assign(edges, 0);
      es = 0xffffffffu;  // next_net(): 1
    }
  }
  void next_net() {
    es += 2;  // odd, so es + 1 never wraps
    if (es == 1) {
      std::fill(estamp.begin(), estamp.end(), 0);
      std::fill(near.begin(), near.end(), 0);
    }
    next_marks();
  }
  void next_marks() {
    if (++ms == 0) {
      std::fill(mstamp.begin(), mstamp.end(), 0);
      ms = 1;
    }
  }
  void next_search() {
    if (++ns == 0) {
      std::fill(nstamp.begin(), nstamp.end(), 0);
      ns = 1;
    }
  }
  int find(int a) {
    while (uf[static_cast<std::size_t>(a)] != a) {
      uf[static_cast<std::size_t>(a)] = uf[static_cast<std::size_t>(uf[static_cast<std::size_t>(a)])];
      a = uf[static_cast<std::size_t>(a)];
    }
    return a;
  }
};

Scratch& scratch(const RouteGraph& g) {
  thread_local Scratch s;
  s.ensure(g.num_nodes(), g.num_edges());
  return s;
}

std::uint64_t mix(std::uint64_t h, std::uint64_t v) {
  h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
  return h;
}

/// Sorted distinct GCells of a net's pins.
void pin_nodes(const Design& d, const RouteGraph& g, Id net, std::vector<int>& out) {
  out.clear();
  for (Id p : d.net_pins(net)) {
    const auto [x, y] = g.grid().bin_of(pin_location(d, p));
    out.push_back(g.node(x, y));
  }
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
}

std::uint64_t pin_key(std::span<const int> nodes) {
  std::uint64_t h = 0x51ed2701ULL + nodes.size();
  for (int n : nodes) h = mix(h, static_cast<std::uint64_t>(n));
  return h;
}

/// The layers a net has to stay on (Net::min_layer, max_layer).
struct LayerRange {
  static constexpr int kTop = kMaxRoutingLayers - 1;  // no limit
  int lo = 0, hi = kTop;
  bool open() const { return lo == 0 && hi == kTop; }
  bool has(int l) const { return l >= lo && l <= hi; }
};
LayerRange layer_range(const Design& d, Id net) {
  const Net& n = d.nets()[static_cast<std::size_t>(net)];
  return {std::max<int>(n.min_layer, 0), n.max_layer < 0 ? LayerRange::kTop : int{n.max_layer}};
}

/// Key of a net's exact pin positions; its low 16 bits are the layers it has to stay on.
constexpr std::uint64_t kRangeBits = 0xFFFF;
std::uint64_t place_key(const Design& d, Id net) {
  std::uint64_t h = 0x6c6f63ULL;
  for (Id p : d.net_pins(net)) {
    const Point q = pin_location(d, p);
    h = mix(mix(h, static_cast<std::uint64_t>(q.x)), static_cast<std::uint64_t>(q.y));
  }
  const Net& n = d.nets()[static_cast<std::size_t>(net)];
  const auto range = static_cast<std::uint64_t>(n.min_layer + 1) << 8 | static_cast<std::uint64_t>(n.max_layer + 1);
  // The last pin's position is mostly in the low bits: up with it.
  h = (h ^ (h >> 32)) * 0x9E3779B97F4A7C15ULL;
  return (h & ~kRangeBits) | range;
}

bool net_live(const Design& d, Id n) { return static_cast<std::size_t>(n) < d.num_nets() && !d.net(n).removed; }

/// Tiers of run length (in GCells) for preferring layers: < 3 lowest, ...
int length_tier(int n) {
  int t = 0;
  for (int m = n + 1; m >= 4; m /= 4) ++t;
  return t;
}

/// The nets that have to stay on some layers (Net::min_layer), when they come
/// first there (GlobalRouterOptions::layer_group_priority). Nets with the same
/// range form a group. A group's nets see the tracks of their own layers, less
/// what nets with a claim to the same layers use; all other nets see the
/// whole edge and have to leave when it overflows. So as long as both fit, there
/// are layers for all: the groups on theirs, the others on what is left.
struct Priority {
  struct Group {
    LayerRange range;
    std::vector<std::uint32_t> inside;  // groups with a range inside this one, itself too
    std::vector<std::int32_t> use;      // its nets on each edge
    std::vector<float> hist, base;      // as RouteGraph::hist and State::base, for its layers only
  };
  LayerGroupPriority mode = LayerGroupPriority::Off;
  std::vector<Group> groups;
  std::vector<std::uint8_t> of;                       // per net: its group + 1, 0: none
  std::vector<std::vector<std::int32_t>> layer_use;  // the use of all these nets, per layer
  // Tracks that nets which fail their timing cannot get otherwise: edges with
  // asked[now & 1][e] == now. Two, one written while the other is read.
  std::array<std::vector<std::uint16_t>, 2> asked;
  std::uint16_t now = 0;  // 0: none
  std::function<double(Id)> slack;
  // With GlobalRouterOptions::timing: nets with at most this slack are a
  // group, too, with all layers for its range.
  bool timing = false;
  double critical = -std::numeric_limits<double>::infinity();

  bool any() const { return !groups.empty(); }
  /// Group of a net, -1: none.
  int group(Id net) const { return groups.empty() ? -1 : static_cast<int>(of[static_cast<std::size_t>(net)]) - 1; }
  /// Tracks of the group's layers on an edge; all if it has none in that direction.
  float cap(const RouteGraph& g, int k, std::uint32_t e) const {
    const LayerRange& q = groups[static_cast<std::size_t>(k)].range;
    float c = 0.0f;
    bool any = false;
    for (int l : g.layers_of(e))
      if (q.has(l)) c += g.layer_cap(l, e), any = true;
    return any ? c : g.cap(e);
  }
  std::int32_t use(int k, std::uint32_t e) const {
    std::int32_t u = 0;
    for (std::uint32_t j : groups[static_cast<std::size_t>(k)].inside) u += groups[j].use[e];
    return u;
  }
  /// Tracks too many (less than 0: free) with `more` more nets.
  float over(const RouteGraph& g, int k, std::uint32_t e, int more = 0) const { return static_cast<float>(use(k, e) + more) - cap(g, k, e); }
  /// Overflow beyond what was there before a repair.
  bool bad(const RouteGraph& g, int k, std::uint32_t e, bool based) const {
    const Group& q = groups[static_cast<std::size_t>(k)];
    return over(g, k, e) > (based && !q.base.empty() ? q.base[e] : 0.0f) + 1e-4f;
  }
  bool wanted(std::uint32_t e) const { return now > 0 && asked[now & 1][e] == now; }
  std::uint8_t find_or_add(const RouteGraph& g, LayerRange q) {
    for (std::size_t k = 0; k < groups.size(); ++k)
      if (groups[k].range.lo == q.lo && groups[k].range.hi == q.hi) return static_cast<std::uint8_t>(k + 1);
    if (groups.size() >= 255) return 0;
    const auto k = static_cast<std::uint32_t>(groups.size());
    Group& n = groups.emplace_back();
    n.range = q;
    n.use.assign(g.num_edges(), 0);
    n.hist.assign(g.num_edges(), 0.0f);
    for (std::uint32_t j = 0; j <= k; ++j) {
      const LayerRange& a = groups[j].range;
      if (a.lo >= q.lo && a.hi <= q.hi) n.inside.push_back(j);
      else if (q.lo >= a.lo && q.hi <= a.hi) groups[j].inside.push_back(k);
    }
    if (layer_use.empty()) layer_use.assign(static_cast<std::size_t>(g.num_layers()), std::vector<std::int32_t>(g.num_edges(), 0));
    return static_cast<std::uint8_t>(k + 1);
  }
};

/// The timing of a net for the search (GlobalRouterOptions::pin_timing). All
/// weights are shares of the cost of a GCell of wire, 0 to 1: timing_balance *
/// criticality, split into the part that all wire of the net has, because the
/// driver sees it as load, and the part of the way to one sink.
struct NetCrit {
  int driver = -1;  // GCell
  float load = 0.0f, top = 0.0f;  // `top`: the largest way
  float load_off = 1.0f, way_off = 1.0f;  // times as much on layers outside its range
  std::vector<std::pair<int, float>> way;  // per GCell with sinks, sorted

  float of(int node) const {
    const auto it = std::lower_bound(way.begin(), way.end(), std::pair(node, -1.0f));
    return it != way.end() && it->first == node ? it->second : 0.0f;
  }
  /// Share of the congestion that a connection sees.
  float mix(float w) const { return std::max(0.0f, 1.0f - load - w); }
};
/// Below this, the way to a sink is as good as any other.
constexpr float kDirect = 0.05f;
/// A way to a sink that costs this many GCells more than the straight one is worth another try.
constexpr float kDetour = 2.0f;

/// The wires of a net inside one GCell: where, and how long (DBU).
struct LocalWires {
  int node = -1;
  std::uint32_t h = 0, v = 0;
  bool operator==(const LocalWires&) const = default;
};
/// The kept wires (wire_kept()) of a net that needs other wires, too, on the graph.
struct Held {
  std::vector<std::uint32_t> edges;  // sorted: their tracks. The net's route always has them.
  std::vector<std::uint8_t> layers;  // of `edges`
  std::vector<std::pair<int, int>> links;  // GCells they join where the graph has no edge: below the routing layers
  std::vector<std::pair<int, int>> nodes;  // GCell and layer, sorted: at least one of each connected piece, and all of `links`
  bool has(std::uint32_t e) const { return std::binary_search(edges.begin(), edges.end(), e); }
};
/// State::hold of a net. 0: all its wires are Global.
enum Hold : std::uint8_t {
  kStored = 1,  // State::stored has wires of it
  kFixed = 2,   // some of them are kept
  kWhole = 4,   // and they are all its wires. Else the net was routed since: what is stored and not kept is outdated
  kAll = 8,     // nothing to route while its pins stay: all are kept, or detailed (State::keep_detailed)
};
/// With kWhole: the wires stay as they are stored until the pins move.
constexpr std::uint8_t kStays = kFixed | kAll;
struct Saved {
  Id net;
  std::vector<std::uint32_t> edges;
  std::vector<std::uint8_t> layers;
  std::uint64_t key;
  GBox box;
  std::uint32_t vias;
  std::uint64_t place, length;
  LocalWires local;
  std::vector<std::uint32_t> stacks;
  std::uint8_t group;
  std::shared_ptr<const NetCrit> crit;
  std::uint8_t hold = 0;
};

/// Per net, the places where its vias pass through a layer without a wire of
/// the net: GCell * layers + layer, sorted. One array for the nets set in bulk;
/// nets changed since then have their own.
class Stacks {
 public:
  std::span<const std::uint32_t> of(Id net) const {
    if (!changed_.empty())
      if (const auto it = changed_.find(net); it != changed_.end()) return it->second;
    const auto n = static_cast<std::size_t>(net);
    if (n + 1 >= begin_.size()) return {};
    return std::span(data_).subspan(begin_[n], begin_[n + 1] - begin_[n]);
  }
  void set(Id net, std::vector<std::uint32_t> v) { changed_[net] = std::move(v); }
  void set_all(std::vector<std::size_t> begin, std::vector<std::uint32_t> data) {
    begin_ = std::move(begin);
    data_ = std::move(data);
    changed_.clear();
  }
  void clear() { set_all({}, {}); }

 private:
  std::vector<std::size_t> begin_;
  std::vector<std::uint32_t> data_;
  std::unordered_map<Id, std::vector<std::uint32_t>> changed_;
};

}  // namespace

// ============================================================================
// State
// ============================================================================

/// Dense spots (find_dense_spots()) while rip-up and reroute works. Nets that
/// must leave one have no better way out once its border has no free track.
struct Crowds {
  static constexpr std::uint32_t kNone = 0xffffffffu;
  static constexpr float kMaxShare = 8.0f;  // more only makes the searches wider
  std::vector<DenseSpot> spots;            // largest excess first; those with an edge in of_edge
  std::size_t windows = 0;                 // all, as DenseSpots::spots
  std::vector<std::uint8_t> settled;       // per spot: no free track left on its border
  std::vector<std::uint32_t> begin, in;    // spots of each GCell (CSR)
  std::vector<std::array<std::uint32_t, 2>> of_edge;  // the largest spot an edge leaves, at its lower and upper end
  std::vector<float> share;                // per edge: the excess of its spot, spread evenly over the border, 1 to kMaxShare
  double overflow = 0.0;                   // that remains in any case
  bool any() const { return !spots.empty(); }
  void clear() { *this = {}; }
};

struct GlobalRouter::State {
  struct Listener final : DesignListener {
    State* s = nullptr;
    void on_flush(const Design& d, const ChangeSet& c) override {
      if (c.all || c.structure || c.floorplan) s->dirty_all = true;
      if (c.floorplan) s->floorplan_changed = true;
      for (Id n : c.nets.ids()) s->dirty.mark(n);
      for (Id ci : c.cells.ids())
        if (static_cast<std::size_t>(ci) < d.num_cells() && d.cell(ci).is_macro) s->macros_changed = true;
    }
  };

  RouteGraph g;
  TrackMap tracks;  // of the graph's layers: where real wires go
  ShortWires direct;  // and direct ones between pins below the routing layers
  std::vector<std::uint8_t> shape_layer;  // per PinShapes entry (pin_layers())
  /// pin_nodes() and pin_masks() of all nets, only while route() runs: each of
  /// its stages needs them, and finding them touches every pin's cell.
  struct PinCache {
    static constexpr std::size_t kBlock = 4096;
    struct Block {
      std::array<std::uint32_t, kBlock + 1> begin{};
      std::vector<int> nodes;
      std::vector<std::uint32_t> masks;  // mask_words() per node, or empty: the lowest layer for all
    };
    std::vector<Block> blocks;
  } pins;
  // The same for the nets one update() reroutes (sorted), while it runs.
  struct FewPins {
    std::vector<Id> nets;
    std::vector<std::size_t> begin;
    std::vector<int> nodes;
  } few_pins;
  bool routed = false;
  std::vector<std::vector<std::uint32_t>> edges;
  std::vector<std::vector<std::uint8_t>> layers;
  std::vector<std::uint64_t> key;
  std::vector<GBox> box;
  std::vector<std::uint32_t> vias;
  std::vector<std::uint64_t> place;   // place_key() of the pins `vias` and `length` are for
  std::vector<std::uint64_t> length;  // real wire (real_route()), DBU
  // With local_net_tracks (else empty): per net, its wires if inside one
  // GCell; per GCell, their sum as the graph's capacities have it.
  std::vector<LocalWires> local;
  std::vector<std::int64_t> local_h, local_v;
  // Vias passing through layers, as the graph's capacities have them. During
  // a full route: an estimate from the pattern routes.
  Stacks stacks;
  std::uint64_t macro_key = 0, obs_key = 0;
  float penalty = 4.0f;  // where the last full route's negotiation ended
  Crowds crowds;
  Priority prio;
  std::function<std::function<double(Id)>()> ask_slack;  // GlobalRouter::set_timing()
  std::function<NetTimings(bool)> ask_pins;              // GlobalRouter::set_pin_timing()
  // With pin_timing, per net with critical sinks; empty without any.
  std::vector<std::shared_ptr<const NetCrit>> crit;
  double worst_slack = 0.0;  // of all sinks, when crit was made
  const NetCrit* crit_of(Id net) const { return crit.empty() ? nullptr : crit[static_cast<std::size_t>(net)].get(); }
  std::vector<std::uint8_t> oflag;  // scratch: overflowed edge in the current window
  std::vector<std::uint8_t> mask;   // scratch: repair region GCells
  std::vector<float> cost;          // scratch: edge costs during a speculative reroute
  std::vector<std::int32_t> grown;  // scratch: edge use change by the current chunk's commits (0 between chunks)
  std::vector<float> base;          // scratch: edge overflow before an incremental reroute
  std::vector<std::uint8_t> retry_full;  // net failed a local reroute: next time whole

  /// The wires of nets that are not all Global. Null: there are none. Outlives the graph.
  std::shared_ptr<const StoredWires> stored;
  std::vector<std::uint8_t> hold;      // per net: Hold; empty without `stored`
  std::unordered_map<Id, Held> held;   // of the nets with kFixed and not kWhole
  bool keep_detailed = true;           // GlobalRouterOptions::keep_detailed, as `hold` has it
  bool loosened = false;               // `stored` has wires that are outdated
  /// GlobalRouter::kept_tracks() of `wires`, made when placement first asks.
  struct KeptCache {
    std::mutex lock;
    std::shared_ptr<const StoredWires> wires;
    std::vector<bool> routable;  // layers
    std::shared_ptr<const KeptTracks> tracks;
  };
  mutable KeptCache kept_cache;
  LayerStack kept_stack;  // these two only without a graph
  BinGrid kept_grid;
  std::uint8_t hold_of(Id net) const { return hold.empty() ? std::uint8_t{0} : hold[static_cast<std::size_t>(net)]; }
  /// Nothing to route: all wires are kept (or detailed), and were made for the pins as they
  /// are, or as they were before the update() to come.
  bool is_kept(Id net) const { return (hold_of(net) & kAll) != 0; }
  const Held* held_of(Id net) const {
    if (held.empty() || (hold_of(net) & (kFixed | kWhole)) != kFixed) return nullptr;
    const auto it = held.find(net);
    return it == held.end() ? nullptr : &it->second;
  }
  /// All its wires are kept, not only until its pins move or clear_routes().
  bool all_fixed(Id net) const {
    return (hold_of(net) & (kFixed | kAll)) == (kFixed | kAll) && stored->all_of(stored->find(net), wire_kept);
  }
  /// Its wires are in `stored`, as all it has, and none of them is Global.
  bool all_detailed(std::size_t i) const {
    return stored->all_of(i, [](WireStatus st) { return st != WireStatus::Global; });
  }
  const LayerStack& stack() const { return routed ? g.stack() : kept_stack; }
  const BinGrid& grid() const { return routed ? g.grid() : kept_grid; }
  void set_hold(Id net, std::uint8_t to) {
    if (hold.empty()) {
      if (to == 0) return;
      hold.assign(edges.size(), 0);
    }
    hold[static_cast<std::size_t>(net)] = to;
  }
  /// This router changes the route of the net: only what is kept stays as it is stored.
  void touch(Id net) {
    if (const std::uint8_t h = hold_of(net); (h & kWhole) != 0) {
      hold[static_cast<std::size_t>(net)] = (h & kFixed) != 0 ? kStored | kFixed : 0;
      loosened = true;
    }
  }
  /// Forgets the stored wires of a net.
  void forget(Id net) {
    if (hold_of(net) == 0) return;
    hold[static_cast<std::size_t>(net)] = 0;
    held.erase(net);
    loosened = true;
  }
  /// The stored wires without those that are outdated.
  std::shared_ptr<const StoredWires> tidied() const {
    if (!loosened) return stored;
    return StoredWires::merge(stored.get(), [&](Id n) { const std::uint8_t h = hold_of(n); return h == 0 ? 0 : (h & kWhole) != 0 ? 2 : 1; }, {});
  }
  void tidy() {
    if (!loosened || trial || undo_on) return;
    stored = tidied();
    loosened = false;
    if (!stored) hold.clear();
  }

  bool layered = false;             // every route has layers
  std::uint64_t made = 0;           // number of the start_routes() that made the graph, 0: none
  GlobalRouterOptions made_with;    // of the last start_routes()

  // Steiner trees by net, made on request (RouteStage::Steiner).
  struct Trees {
    bool on = false;
    int nx = 0, ny = 0;
    std::vector<std::uint64_t> key;  // pin_key() each tree was made for
    std::vector<NetTree> tree;
  } trees;

  Listener listener;
  Design* attached = nullptr;
  DirtySet dirty;
  bool dirty_all = true, floorplan_changed = false, macros_changed = false;

  bool trial = false;
  DirtySet trial_set;
  std::vector<Saved> saved;

  // Repair: routes of the nets changed since its best state.
  bool undo_on = false;
  DirtySet undo_set;
  std::vector<Saved> undo;

  State() { listener.s = this; }
  State(const State& o)
      : g(o.g), tracks(o.tracks), direct(o.direct), shape_layer(o.shape_layer), routed(o.routed), edges(o.edges), layers(o.layers), key(o.key), box(o.box), vias(o.vias), place(o.place), length(o.length), local(o.local), local_h(o.local_h), local_v(o.local_v), stacks(o.stacks),
        macro_key(o.macro_key), obs_key(o.obs_key), penalty(o.penalty), prio(o.prio), crit(o.crit), worst_slack(o.worst_slack),
        stored(o.stored), hold(o.hold), held(o.held), loosened(o.loosened), kept_stack(o.kept_stack), kept_grid(o.kept_grid), layered(o.layered), made(o.made), made_with(o.made_with), trees(o.trees) {
    listener.s = this;
  }
  ~State() {
    if (attached) attached->unsubscribe(&listener);
  }

  /// One net more or less on an edge, or on a layer of it.
  void count(Id net, std::uint32_t e, int by) {
    g.use_vec()[e] += by;
    if (const int k = prio.group(net); k >= 0) prio.groups[static_cast<std::size_t>(k)].use[e] += by;
  }
  void count_layer(Id net, int l, std::uint32_t e, int by) {
    g.layer_use_vec(l)[e] += by;
    if (prio.group(net) >= 0) prio.layer_use[static_cast<std::size_t>(l)][e] += by;
  }
  void clear_layer_use() {
    for (int l = 0; l < g.num_layers(); ++l) std::fill(g.layer_use_vec(l).begin(), g.layer_use_vec(l).end(), 0);
    for (auto& u : prio.layer_use) std::fill(u.begin(), u.end(), 0);
  }
  /// The layer use that a net has to look at on its own layers; null: that of all nets.
  const std::vector<std::vector<std::int32_t>>* first(Id net) const { return prio.group(net) >= 0 ? &prio.layer_use : nullptr; }

  GBox full() const { return {0, 0, g.nx() - 1, g.ny() - 1}; }
  GBox gbox(const Rect& r) const {
    const auto [x0, y0] = g.grid().bin_of({r.xlo, r.ylo});
    // A rectangle's upper edge belongs to it only if it lies past a GCell's
    // lower boundary (exclusive upper bound, so abutting regions do not share
    // GCells).
    const auto [x1, y1] = g.grid().bin_of({std::max(r.xlo, r.xhi - 1), std::max(r.ylo, r.yhi - 1)});
    return {x0, y0, x1, y1};
  }
  template <class B>
  bool edge_in(std::uint32_t e, const B& b) const {
    const auto [a, c] = g.ends(e);
    return b.contains(g.node_x(a), g.node_y(a)) && b.contains(g.node_x(c), g.node_y(c));
  }
  void resize_nets(std::size_t n) {
    if (edges.size() >= n) return;
    edges.resize(n);
    layers.resize(n);
    key.resize(n, 0);
    box.resize(n);
    vias.resize(n, 0);
    place.resize(n, 0);
    length.resize(n, 0);
    if (!local_h.empty()) local.resize(n);
    if (!prio.of.empty()) prio.of.resize(n, 0);
    if (!crit.empty()) crit.resize(n);
    if (!hold.empty()) hold.resize(n, 0);
  }
  void recompute_box(Id net, std::span<const int> pins) {
    GBox b;
    for (int p : pins) b.add(g.node_x(p), g.node_y(p));
    for (std::uint32_t e : edges[static_cast<std::size_t>(net)]) {
      const auto [a, c] = g.ends(e);
      b.add(g.node_x(a), g.node_y(a));
      b.add(g.node_x(c), g.node_y(c));
    }
    box[static_cast<std::size_t>(net)] = b;
  }
  void save(Id net) {
    const std::size_t i = static_cast<std::size_t>(net);
    if (trial && !trial_set.test(net)) {
      trial_set.mark(net);
      saved.push_back({net, edges[i], layers[i], key[i], box[i], vias[i], place[i], length[i], local.empty() ? LocalWires{} : local[i],
                       {stacks.of(net).begin(), stacks.of(net).end()}, static_cast<std::uint8_t>(prio.group(net) + 1), crit.empty() ? nullptr : crit[i], hold_of(net)});
    }
    if (undo_on && !undo_set.test(net)) {
      undo_set.mark(net);
      undo.push_back({net, edges[i], layers[i], key[i], box[i], vias[i], place[i], length[i], local.empty() ? LocalWires{} : local[i],
                       {stacks.of(net).begin(), stacks.of(net).end()}, static_cast<std::uint8_t>(prio.group(net) + 1), crit.empty() ? nullptr : crit[i], hold_of(net)});
    }
  }
};

// ============================================================================
// Edge costs, pattern route, maze route
// ============================================================================

namespace {

struct Ctx {
  const RouteGraph& g;
  Scratch& sc;
  const GlobalRouterOptions& o;
  float pen;
  const float* cost = nullptr;  ///< Optional: present_cost() of every edge the search can reach.
  bool plain = false;           ///< Wire length only (plain_cost()), for shorten_stage(); `cost` holds it.
  bool near = false;            ///< Scratch::near holds edges of dense spots: past full, they all cost the same.
  const std::vector<float>* share = nullptr;  ///< Tracks of overflow that takes as given (Crowds::share).
  const Priority* prio = nullptr;  ///< Of a net that comes first on its layers:
  int group = -1;                  ///< its group,
  float aside = 0.0f;              ///< and how much it cares about the other nets, 0 to 1 (as much as they do).
  const NetCrit* crit = nullptr;   ///< Timing of the net, if any sink is critical.
  float mix = 1.0f;                ///< Share of the congestion that the connection sees (NetCrit::mix()).
  const Held* held = nullptr;      ///< Wires of the net that stay.
};

/// How full an edge would be, 0 to 1, with `over` tracks more than it has
/// (less than 0: tracks left): 0.5 when the last track is taken.
inline float fullness(float over) {
  constexpr int kHalf = 16;
  static const auto table = [] {
    std::array<float, 2 * kHalf + 1> t{};
    for (int i = 0; i <= 2 * kHalf; ++i) t[static_cast<std::size_t>(i)] = 1.0f / (1.0f + std::exp(0.5f - static_cast<float>(i - kHalf)));
    return t;
  }();
  return table[static_cast<std::size_t>(std::clamp(over, -static_cast<float>(kHalf), static_cast<float>(kHalf)) + static_cast<float>(kHalf))];
}
/// Cost of one more track on an edge that `use` nets use. The history is
/// added, not multiplied: it tells apart edges that are equally full, and
/// stays in proportion to the wire a detour takes.
inline float present_cost(const RouteGraph& g, float pen, std::uint32_t e, std::int32_t use) {
  const float over = static_cast<float>(use) + 1.0f - g.cap(e);
  float cost = 1.0f + g.full_cost() * fullness(over) + g.hist(e);
  if (over > 0.0f) cost += pen * over;
  return cost;
}
/// Cost of one more track where only length matters: an edge without a free
/// track is closed, and fuller edges lose ties.
inline float plain_cost(const RouteGraph& g, std::uint32_t e, std::int32_t use) {
  const float over = static_cast<float>(use) + 1.0f - g.cap(e);
  return over > 1e-4f ? 1e6f : 1.0f + 1e-3f * fullness(over);
}
/// The same for a net that comes first on its layers.
float group_cost(const Ctx& c, std::uint32_t e, bool counted) {
  const float over = c.prio->over(c.g, c.group, e, counted ? 0 : 1);
  const std::int32_t others = c.g.use(e) - counted;
  if (c.plain) return over > 1e-4f ? 1e6f : plain_cost(c.g, e, others);
  float cost = 1.0f + c.g.full_cost() * fullness(over) + c.prio->groups[static_cast<std::size_t>(c.group)].hist[e];
  if (over > 0.0f) cost += c.pen * over;
  if (c.aside > 0.0f) cost += c.aside * (present_cost(c.g, c.pen, e, others) - 1.0f);
  return cost;
}
/// Cost of an edge that the net does not have yet; `own`: 1 if it is being ripped up there.
inline float new_edge_cost(const Ctx& c, std::uint32_t e, std::uint32_t own) {
  if (c.group >= 0) [[unlikely]] return group_cost(c, e, own == 1);
  if (c.near && c.sc.near[e] - c.sc.es < 2) {
    const float over = static_cast<float>(c.g.use(e) - (own == 1) + 1) - c.g.cap(e);
    return 1.0f + c.g.full_cost() * fullness(over) + (over > 0.0f ? c.pen * (*c.share)[e] : 0.0f);
  }
  if (own == 1 && c.plain) return plain_cost(c.g, e, c.g.use(e) - 1);
  if (own == 1) return present_cost(c.g, c.pen, e, c.g.use(e) - 1);      // still counted, but being ripped up
  return c.cost ? c.cost[e] : present_cost(c.g, c.pen, e, c.g.use(e));
}
inline float edge_cost(const Ctx& c, std::uint32_t e) {
  const std::uint32_t own = c.sc.estamp[e] - c.sc.es;
  if (own == 0) return 0.0f;  // already part of this net
  const float cost = new_edge_cost(c, e, own);
  return c.mix < 1.0f ? 1.0f + c.mix * (cost - 1.0f) : cost;
}

float hrun(const Ctx& c, int y, int xa, int xb) {
  if (xa > xb) std::swap(xa, xb);
  float s = 0.0f;
  for (int x = xa; x < xb; ++x) s += edge_cost(c, c.g.h_edge(x, y));
  return s;
}
float vrun(const Ctx& c, int x, int ya, int yb) {
  if (ya > yb) std::swap(ya, yb);
  float s = 0.0f;
  for (int y = ya; y < yb; ++y) s += edge_cost(c, c.g.v_edge(x, y));
  return s;
}
void emit_h(const Ctx& c, int y, int xa, int xb, std::vector<std::uint32_t>& out) {
  if (xa > xb) std::swap(xa, xb);
  for (int x = xa; x < xb; ++x) {
    const std::uint32_t e = c.g.h_edge(x, y);
    if (c.sc.estamp[e] != c.sc.es) {
      c.sc.estamp[e] = c.sc.es;
      out.push_back(e);
    }
  }
}
void emit_v(const Ctx& c, int x, int ya, int yb, std::vector<std::uint32_t>& out) {
  if (ya > yb) std::swap(ya, yb);
  for (int y = ya; y < yb; ++y) {
    const std::uint32_t e = c.g.v_edge(x, y);
    if (c.sc.estamp[e] != c.sc.es) {
      c.sc.estamp[e] = c.sc.es;
      out.push_back(e);
    }
  }
}

/// Up to k positions strictly between a and b (exclusive), evenly spread.
template <class F>
void samples(int a, int b, int k, F&& f) {
  if (a > b) std::swap(a, b);
  const int n = b - a - 1;
  if (n <= 0) return;
  if (n <= k) {
    for (int v = a + 1; v < b; ++v) f(v);
    return;
  }
  for (int i = 1; i <= k; ++i) f(a + static_cast<int>(static_cast<long long>(i) * (n + 1) / (k + 1)));
}

/// Cheapest of the two L shapes and up to 2 x 6 Z shapes from u to v.
void pattern_route(const Ctx& c, int u, int v, std::vector<std::uint32_t>& out) {
  const int ax = c.g.node_x(u), ay = c.g.node_y(u), bx = c.g.node_x(v), by = c.g.node_y(v);
  if (ax == bx) return emit_v(c, ax, ay, by, out);
  if (ay == by) return emit_h(c, ay, ax, bx, out);
  const float bend = static_cast<float>(c.o.bend_cost);
  // kind: 0 = HV (L), 1 = VH (L), 2 = HVH at x = m, 3 = VHV at y = m.
  int best_kind = 0, best_m = 0;
  float best = hrun(c, ay, ax, bx) + vrun(c, bx, ay, by) + bend;
  if (const float s = vrun(c, ax, ay, by) + hrun(c, by, ax, bx) + bend; s < best) {
    best = s;
    best_kind = 1;
  }
  samples(ax, bx, 6, [&](int m) {
    const float s = hrun(c, ay, ax, m) + vrun(c, m, ay, by) + hrun(c, by, m, bx) + 2 * bend;
    if (s < best) {
      best = s;
      best_kind = 2;
      best_m = m;
    }
  });
  samples(ay, by, 6, [&](int m) {
    const float s = vrun(c, ax, ay, m) + hrun(c, m, ax, bx) + vrun(c, bx, m, by) + 2 * bend;
    if (s < best) {
      best = s;
      best_kind = 3;
      best_m = m;
    }
  });
  switch (best_kind) {
    case 0: emit_h(c, ay, ax, bx, out); emit_v(c, bx, ay, by, out); break;
    case 1: emit_v(c, ax, ay, by, out); emit_h(c, by, ax, bx, out); break;
    case 2: emit_h(c, ay, ax, best_m, out); emit_v(c, best_m, ay, by, out); emit_h(c, by, best_m, bx, out); break;
    default: emit_v(c, ax, ay, best_m, out); emit_h(c, best_m, ax, bx, out); emit_v(c, bx, best_m, by, out); break;
  }
}

/// A* from `sources` to `target` inside window w. Appends the path's new
/// edges (marking them own) and its nodes. False if unreachable. With `way`, a
/// source costs that much per GCell between it and the driver (Scratch::depth).
bool maze_route(const Ctx& c, const GBox& w, const Region& F, std::span<const int> sources, int target,
                std::vector<std::uint32_t>& out, std::vector<int>* path_nodes, float way = 0.0f) {
  Scratch& sc = c.sc;
  const RouteGraph& g = c.g;
  sc.next_search();
  auto& heap = sc.heap;
  heap.clear();
  const int tx = g.node_x(target), ty = g.node_y(target);
  const float bend = static_cast<float>(c.o.maze_bend_cost);
  auto h = [&](int n) { return static_cast<float>(std::abs(g.node_x(n) - tx) + std::abs(g.node_y(n) - ty)); };
  for (int s : sources) {
    if (!w.contains(g.node_x(s), g.node_y(s)) || !F.contains(g.node_x(s), g.node_y(s))) continue;
    if (sc.nstamp[static_cast<std::size_t>(s)] == sc.ns) continue;
    sc.nstamp[static_cast<std::size_t>(s)] = sc.ns;
    const float at = way > 0.0f ? way * sc.depth[static_cast<std::size_t>(s)] : 0.0f;
    sc.dist[static_cast<std::size_t>(s)] = at;
    sc.prev[static_cast<std::size_t>(s)] = -1;
    heap.push(at + h(s), s);
  }
  bool found = false;
  while (!heap.empty()) {
    const auto [f, n] = heap.pop();
    const float dn = sc.dist[static_cast<std::size_t>(n)];
    const int x = g.node_x(n), y = g.node_y(n);
    const int ax = std::abs(x - tx), ay = std::abs(y - ty);
    if (f > dn + static_cast<float>(ax + ay) + 1e-4f) continue;  // stale
    if (n == target) {
      found = true;
      break;
    }
    auto relax = [&](int m, std::uint32_t e, int hm) {
      if (F.mask && !(*F.mask)[static_cast<std::size_t>(m)]) return;
      // A turn needs a via. Approximate: only the best way into n is known.
      const int p = sc.prev[static_cast<std::size_t>(n)];
      const bool turn = p >= 0 && (p == n - 1 || p == n + 1) != (m == n - 1 || m == n + 1);
      const float nd = dn + edge_cost(c, e) + (turn ? bend : 0.0f);
      const std::size_t mi = static_cast<std::size_t>(m);
      if (sc.nstamp[mi] != sc.ns || nd < sc.dist[mi]) {
        sc.nstamp[mi] = sc.ns;
        sc.dist[mi] = nd;
        sc.prev[mi] = n;
        heap.push(nd + static_cast<float>(hm), m);
      }
    };
    if (x > w.x0) relax(n - 1, g.h_edge(x - 1, y), std::abs(x - 1 - tx) + ay);
    if (x < w.x1) relax(n + 1, g.h_edge(x, y), std::abs(x + 1 - tx) + ay);
    if (y > w.y0) relax(n - g.nx(), g.v_edge(x, y - 1), ax + std::abs(y - 1 - ty));
    if (y < w.y1) relax(n + g.nx(), g.v_edge(x, y), ax + std::abs(y + 1 - ty));
  }
  if (!found) return false;
  for (int n = target; sc.prev[static_cast<std::size_t>(n)] >= 0; n = sc.prev[static_cast<std::size_t>(n)]) {
    const int p = sc.prev[static_cast<std::size_t>(n)];
    const std::uint32_t e = g.edge_between(n, p);
    if (sc.estamp[e] != sc.es) {
      sc.estamp[e] = sc.es;
      out.push_back(e);
    }
    if (path_nodes) path_nodes->push_back(p);
  }
  if (path_nodes) path_nodes->push_back(target);
  if (c.crit) {
    thread_local std::vector<int> path;
    path.clear();
    for (int n = target; n >= 0; n = sc.prev[static_cast<std::size_t>(n)]) path.push_back(n);
    for (std::size_t i = path.size() - 1; i-- > 0;) sc.depth[static_cast<std::size_t>(path[i])] = sc.depth[static_cast<std::size_t>(path[i + 1])] + 1.0f;
  }
  return true;
}

/// Way from the driver to the nodes of a net's tree (Scratch::depth), and the
/// nodes reached, in `out`.
void set_depths(const RouteGraph& g, Scratch& sc, int driver, std::span<const std::uint32_t> a, std::span<const std::uint32_t> b, std::vector<int>& out) {
  thread_local std::vector<std::pair<int, int>> next;  // node, neighbour
  next.clear();
  for (const auto es : {a, b})
    for (std::uint32_t e : es) {
      const auto [p, q] = g.ends(e);
      next.push_back({p, q});
      next.push_back({q, p});
    }
  std::sort(next.begin(), next.end());
  out.clear();
  sc.next_search();
  sc.nstamp[static_cast<std::size_t>(driver)] = sc.ns;
  sc.depth[static_cast<std::size_t>(driver)] = 0.0f;
  out.push_back(driver);
  for (std::size_t i = 0; i < out.size(); ++i) {
    const int n = out[i];
    for (auto it = std::lower_bound(next.begin(), next.end(), std::pair(n, -1)); it != next.end() && it->first == n; ++it) {
      const auto m = static_cast<std::size_t>(it->second);
      if (sc.nstamp[m] == sc.ns) continue;
      sc.nstamp[m] = sc.ns;
      sc.depth[m] = sc.depth[static_cast<std::size_t>(n)] + 1.0f;
      out.push_back(it->second);
    }
  }
}

/// What the ways to the critical sinks cost beyond the straight ones, in GCells,
/// weighted; and how much of that is the worst sink's.
float way_cost(const RouteGraph& g, Scratch& sc, const NetCrit& q, std::span<const std::uint32_t> es, float* worst = nullptr) {
  thread_local std::vector<int> reached;
  set_depths(g, sc, q.driver, es, {}, reached);
  float sum = 0.0f, most = 0.0f;
  for (const auto& [n, w] : q.way) {
    if (sc.nstamp[static_cast<std::size_t>(n)] != sc.ns) continue;
    const auto straight = static_cast<float>(std::abs(g.node_x(n) - g.node_x(q.driver)) + std::abs(g.node_y(n) - g.node_y(q.driver)));
    const float more = sc.depth[static_cast<std::size_t>(n)] - straight;
    sum += w * more;
    most = std::max(most, (w + q.load) * more);
  }
  if (worst) *worst = most;
  return sum;
}

enum class Mode { Pattern, Maze };

/// Connects a net inside fence F. `kept` are the net's route edges that stay
/// (not inside F); `pins` its pin GCells. Appends the new edges (all inside
/// F, sorted, distinct) to `added`. Returns false if some part of the net
/// cannot be reached from inside F (then `added` is meaningless).
bool connect_net(const Ctx& c, std::span<const int> pins, std::span<const std::uint32_t> kept, const Region& F,
                 Mode mode, std::vector<std::uint32_t>& added) {
  const RouteGraph& g = c.g;
  Scratch& sc = c.sc;
  added.clear();
  // Local ids for terminals: pins, then kept-edge endpoints.
  std::vector<int> nodes;
  auto local = [&](int n) {
    const std::size_t ni = static_cast<std::size_t>(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.local[ni] = static_cast<int>(nodes.size());
      nodes.push_back(n);
      sc.uf.push_back(static_cast<int>(sc.uf.size()));
    }
    return sc.local[ni];
  };
  sc.uf.clear();
  for (int p : pins) local(p);
  for (std::uint32_t e : kept) {
    sc.estamp[e] = sc.es;
    const auto [a, b] = g.ends(e);
    const int la = local(a), lb = local(b);
    const int ra = sc.find(la), rb = sc.find(lb);
    if (ra != rb) sc.uf[static_cast<std::size_t>(std::max(ra, rb))] = std::min(ra, rb);
  }
  if (c.held)
    for (const auto& [a, b] : c.held->links) {
      const int ra = sc.find(local(a)), rb = sc.find(local(b));
      if (ra != rb) sc.uf[static_cast<std::size_t>(std::max(ra, rb))] = std::min(ra, rb);
    }
  // Terminals inside F; every component needs one.
  std::vector<int> term;  // local ids
  std::size_t ncomp = 0;
  {
    std::vector<std::uint8_t> has_in(nodes.size(), 0), is_root(nodes.size(), 0);
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      const int r = sc.find(static_cast<int>(i));
      if (!is_root[static_cast<std::size_t>(r)]) {
        is_root[static_cast<std::size_t>(r)] = 1;
        ++ncomp;
      }
      if (F.contains(g.node_x(nodes[i]), g.node_y(nodes[i]))) {
        has_in[static_cast<std::size_t>(r)] = 1;
        term.push_back(static_cast<int>(i));
      }
    }
    if (ncomp <= 1) return true;
    for (std::size_t i = 0; i < nodes.size(); ++i)
      if (is_root[i] && !has_in[i]) return false;
  }
  // Prim over the terminals (distance 0 within a component); route each
  // tree edge that joins two components.
  const std::size_t T = term.size();
  std::vector<int> best(T, std::numeric_limits<int>::max()), parent(T, -1);
  std::vector<std::uint8_t> in(T, 0);
  auto dist = [&](std::size_t i, std::size_t j) {
    if (sc.find(term[i]) == sc.find(term[j])) return 0;
    const int a = nodes[static_cast<std::size_t>(term[i])], b = nodes[static_cast<std::size_t>(term[j])];
    return std::abs(g.node_x(a) - g.node_x(b)) + std::abs(g.node_y(a) - g.node_y(b));
  };
  std::vector<int> tree;  // nodes of the connected tree (maze sources)
  const bool use_tree = pins.size() <= static_cast<std::size_t>(c.o.big_net_pins);
  // With critical sinks: from the driver, those first, each where its way
  // from the driver costs least; then the others where it takes least wire.
  std::size_t first = 0;
  std::vector<float> way;  // weight of the way to each terminal
  Ctx cc = c;
  std::vector<float> depth;  // as Scratch::depth, per terminal
  if (c.crit) {
    way.resize(T);
    depth.assign(T, 0.0f);
    for (std::size_t j = 0; j < T; ++j) {
      const int n = nodes[static_cast<std::size_t>(term[j])];
      way[j] = c.crit->of(n);
      if (n == c.crit->driver) first = j;
    }
    sc.depth[static_cast<std::size_t>(nodes[static_cast<std::size_t>(term[first])])] = 0.0f;
  }
  std::vector<float> key;  // of the best parent: distance and way, if there is a way to count
  if (c.crit) key.assign(T, std::numeric_limits<float>::max());
  in[first] = 1;
  tree.push_back(nodes[static_cast<std::size_t>(term[first])]);
  for (std::size_t j = 0; j < T; ++j) {
    if (j == first) continue;
    best[j] = dist(first, j);
    parent[j] = static_cast<int>(first);
    if (c.crit) key[j] = static_cast<float>(best[j]);
  }
  std::vector<int> srcs;
  for (std::size_t step = 1; step < T; ++step) {
    std::size_t v = T;
    for (std::size_t j = 0; j < T; ++j)
      if (!in[j] && (v == T || (c.crit && std::max(way[j], kDirect) != std::max(way[v], kDirect) ? way[j] > way[v] : best[j] < best[v]))) v = j;
    in[v] = 1;
    const std::size_t u = static_cast<std::size_t>(parent[v]);
    const int un = nodes[static_cast<std::size_t>(term[u])], vn = nodes[static_cast<std::size_t>(term[v])];
    const int ru = sc.find(term[u]), rv = sc.find(term[v]);
    if (ru != rv) {
      const std::size_t before = added.size();
      bool ok = false;
      if (mode == Mode::Maze) {
        GBox w;
        w.add(g.node_x(un), g.node_y(un));
        w.add(g.node_x(vn), g.node_y(vn));
        w = w.expanded(c.o.maze_margin, g.nx(), g.ny()).intersect(F.b);
        srcs.clear();
        srcs.push_back(un);
        if (use_tree)
          for (int t : tree)
            if (w.contains(g.node_x(t), g.node_y(t))) srcs.push_back(t);
        if (c.crit) cc.mix = c.crit->mix(way[v]);
        ok = maze_route(cc, w, F, srcs, vn, added, use_tree ? &tree : nullptr, c.crit && way[v] > kDirect ? way[v] : 0.0f);
      }
      if (!ok && F.mask) return false;  // no path inside the region
      if (!ok) {
        if (c.crit) sc.depth[static_cast<std::size_t>(vn)] = sc.depth[static_cast<std::size_t>(un)] + static_cast<float>(std::abs(g.node_x(un) - g.node_x(vn)) + std::abs(g.node_y(un) - g.node_y(vn)));
        pattern_route(cc, un, vn, added);
        if (use_tree)
          for (std::size_t k = before; k < added.size(); ++k) {
            const auto [a, b] = g.ends(added[k]);
            tree.push_back(a);
            tree.push_back(b);
            if (c.crit)
              for (int q : {a, b}) sc.depth[static_cast<std::size_t>(q)] = sc.depth[static_cast<std::size_t>(un)] + static_cast<float>(std::abs(g.node_x(un) - g.node_x(q)) + std::abs(g.node_y(un) - g.node_y(q)));
          }
      }
      sc.uf[static_cast<std::size_t>(std::max(ru, rv))] = std::min(ru, rv);
    }
    if (c.crit) {
      if (ru == rv) sc.depth[static_cast<std::size_t>(vn)] = sc.depth[static_cast<std::size_t>(un)] + static_cast<float>(std::abs(g.node_x(un) - g.node_x(vn)) + std::abs(g.node_y(un) - g.node_y(vn)));
      depth[v] = sc.depth[static_cast<std::size_t>(vn)];
    }
    if (use_tree) tree.push_back(vn);
    for (std::size_t j = 0; j < T; ++j)
      if (!in[j]) {
        const int dj = dist(v, j);
        if (c.crit) {
          const float k = static_cast<float>(dj) + (way[j] > kDirect ? way[j] * depth[v] : 0.0f);
          if (k >= key[j]) continue;
          key[j] = k;
          best[j] = dj;
          parent[j] = static_cast<int>(v);
        } else if (dj < best[j]) {
          best[j] = dj;
          parent[j] = static_cast<int>(v);
        }
      }
  }
  std::sort(added.begin(), added.end());
  added.erase(std::unique(added.begin(), added.end()), added.end());
  return true;
}

/// Splits a net's edges E: `old`, those on connections (runs of wire between
/// pins and branches) that hold an overflowed edge, and what hangs loose
/// without them; `kept`, the rest. bad(e): overflowed; free(e): may
/// be ripped. box: of the GCells the ripped connections touch.
template <class Bad, class Free>
void pick_connections(const RouteGraph& g, Scratch& sc, std::span<const int> pins, std::span<const std::uint32_t> E, Bad&& bad,
                   Free&& free, std::vector<std::uint32_t>& old, std::vector<std::uint32_t>& kept, GBox& box) {
  thread_local std::vector<std::array<int, 4>> adj;   // edge indices per node
  thread_local std::vector<int> deg, pinned, stack;
  thread_local std::vector<std::pair<int, int>> ends;
  thread_local std::vector<std::uint8_t> out;
  sc.next_marks();
  adj.clear();
  deg.clear();
  pinned.clear();
  ends.clear();
  stack.clear();
  auto at = [](int i) { return static_cast<std::size_t>(i); };
  auto id = [&](int n) {
    const std::size_t ni = static_cast<std::size_t>(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.local[ni] = static_cast<int>(deg.size());
      deg.push_back(0);
      pinned.push_back(0);
      adj.push_back({-1, -1, -1, -1});
    }
    return sc.local[ni];
  };
  for (int p : pins) pinned[static_cast<std::size_t>(id(p))] = 1;
  for (std::size_t i = 0; i < E.size(); ++i) {
    const auto [a, b] = g.ends(E[i]);
    const int la = id(a), lb = id(b);
    ends.push_back({la, lb});
    for (int n : {la, lb}) adj[at(n)][at(deg[at(n)]++)] = static_cast<int>(i);
  }
  out.assign(E.size(), 0);
  for (std::size_t i = 0; i < E.size(); ++i)
    if (free(E[i]) && bad(E[i])) {
      out[i] = 1;
      stack.push_back(static_cast<int>(i));
    }
  // From a ripped edge on over nodes that no longer need a wire.
  thread_local std::vector<int> left;
  left.assign(deg.begin(), deg.end());
  auto take = [&](int i) {
    --left[at(ends[at(i)].first)];
    --left[at(ends[at(i)].second)];
  };
  for (int i : stack) take(i);
  while (!stack.empty()) {
    const auto [a, b] = ends[at(stack.back())];
    stack.pop_back();
    for (int n : {a, b}) {
      if (pinned[at(n)] || left[at(n)] != 1) continue;
      for (int k = 0; k < deg[at(n)]; ++k) {
        const int j = adj[at(n)][at(k)];
        if (out[at(j)] || !free(E[at(j)])) continue;
        out[at(j)] = 1;
        take(j);
        stack.push_back(j);
      }
    }
  }
  box = {};
  for (std::size_t i = 0; i < E.size(); ++i) {
    if (!out[i]) {
      kept.push_back(E[i]);
      continue;
    }
    old.push_back(E[i]);
    const auto [a, b] = g.ends(E[i]);
    box.add(g.node_x(a), g.node_y(a));
    box.add(g.node_x(b), g.node_y(b));
  }
}

/// Joins the parts of a net (kept edges and pins) inside F again, the
/// smallest part first, each to the part it reaches at the lowest cost. False
/// if that is not possible for less than `limit` per connection.
bool connect_parts(const Ctx& c, std::span<const int> pins, std::span<const std::uint32_t> kept, const Region& F,
                   std::vector<std::uint32_t>& added, float limit = std::numeric_limits<float>::max()) {
  const RouteGraph& g = c.g;
  Scratch& sc = c.sc;
  added.clear();
  thread_local std::vector<int> nodes, comp, size, dt, reached;
  Ctx cc = c;
  nodes.clear();
  sc.uf.clear();
  sc.next_marks();
  auto local = [&](int n) {
    const std::size_t ni = static_cast<std::size_t>(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.local[ni] = static_cast<int>(nodes.size());
      nodes.push_back(n);
      sc.uf.push_back(static_cast<int>(sc.uf.size()));
    }
    return sc.local[ni];
  };
  auto join = [&](int a, int b) {
    const int ra = sc.find(a), rb = sc.find(b);
    if (ra != rb) sc.uf[static_cast<std::size_t>(std::max(ra, rb))] = std::min(ra, rb);
  };
  for (int p : pins) local(p);
  for (std::uint32_t e : kept) {
    const auto [a, b] = g.ends(e);
    const int la = local(a), lb = local(b);
    join(la, lb);
  }
  if (c.held)
    for (const auto& [a, b] : c.held->links) {
      const int la = local(a), lb = local(b);
      join(la, lb);
    }
  const GBox w = F.b;
  const int W = w.x1 - w.x0 + 1, H = w.y1 - w.y0 + 1, nx = g.nx();
  constexpr int kFar = 1 << 28;
  for (;;) {
    size.assign(nodes.size(), 0);
    for (std::size_t i = 0; i < nodes.size(); ++i) ++size[static_cast<std::size_t>(sc.find(static_cast<int>(i)))];
    int src = -1, parts = 0;
    for (std::size_t i = 0; i < nodes.size(); ++i)
      if (size[i] > 0) {
        ++parts;
        if (src < 0 || size[i] < size[static_cast<std::size_t>(src)]) src = static_cast<int>(i);
      }
    if (parts <= 1) break;
    // With critical sinks: from the driver's part, whose GCells cost their way
    // from the driver, to the nearest other part.
    float way = 0.0f;
    if (c.crit) {
      const auto d = static_cast<std::size_t>(c.crit->driver);
      if (sc.mstamp[d] == sc.ms) {
        const int part = sc.find(sc.local[d]);
        bool inside = false;
        for (std::size_t i = 0; i < nodes.size() && !inside; ++i) inside = sc.find(static_cast<int>(i)) == part && F.contains(g.node_x(nodes[i]), g.node_y(nodes[i]));
        if (inside) {
          for (const auto& [n, w] : c.crit->way)
            if (sc.mstamp[static_cast<std::size_t>(n)] == sc.ms && sc.find(sc.local[static_cast<std::size_t>(n)]) != part) way = std::max(way, w);
          cc.mix = c.crit->mix(way);
          if (way > kDirect) {
            src = part;
            set_depths(g, sc, c.crit->driver, kept, added, reached);
          } else {
            way = 0.0f;
          }
        }
      }
    }
    // Distance to the nearest GCell of another part.
    dt.assign(static_cast<std::size_t>(W) * H, kFar);
    bool any = false;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      const int x = g.node_x(nodes[i]), y = g.node_y(nodes[i]);
      if (!F.contains(x, y) || sc.find(static_cast<int>(i)) == src) continue;
      dt[static_cast<std::size_t>(y - w.y0) * W + (x - w.x0)] = 0;
      any = true;
    }
    if (!any) return false;
    for (int y = 0; y < H; ++y) {
      int* r = dt.data() + static_cast<std::ptrdiff_t>(y) * W;
      if (y > 0)
        for (int x = 0; x < W; ++x) r[x] = std::min(r[x], r[x - W] + 1);
      for (int x = 1; x < W; ++x) r[x] = std::min(r[x], r[x - 1] + 1);
      for (int x = W - 2; x >= 0; --x) r[x] = std::min(r[x], r[x + 1] + 1);
    }
    for (int y = H - 2; y >= 0; --y) {
      int* r = dt.data() + static_cast<std::ptrdiff_t>(y) * W;
      for (int x = 0; x < W; ++x) r[x] = std::min(r[x], r[x + W] + 1);
    }
    auto h = [&](int x, int y) { return static_cast<float>(dt[static_cast<std::size_t>(y - w.y0) * W + (x - w.x0)]); };
    sc.next_search();
    std::uint32_t* const stamp = sc.nstamp.data();
    float* const dist = sc.dist.data();
    int* const prev = sc.prev.data();
    const std::uint32_t ns = sc.ns;
    auto& heap = sc.heap;
    heap.clear();
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      if (sc.find(static_cast<int>(i)) != src) continue;
      const int n = nodes[i], x = g.node_x(n), y = g.node_y(n);
      if (!F.contains(x, y)) continue;
      stamp[n] = ns;
      dist[n] = way > 0.0f ? way * sc.depth[static_cast<std::size_t>(n)] : 0.0f;
      prev[n] = -1;
      if (dist[n] + h(x, y) < limit) heap.push(dist[n] + h(x, y), n);
    }
    int goal = -1;
    const float bend = static_cast<float>(c.o.maze_bend_cost);
    const std::uint8_t* mask = F.mask ? F.mask->data() : nullptr;
    while (!heap.empty()) {
      const auto [f, n] = heap.pop();
      const int y = n / nx, x = n - y * nx;
      const float dn = dist[n], hn = h(x, y);
      if (f > (dn + hn) * 1.00001f) continue;  // stale
      if (f >= limit) break;
      if (hn == 0.0f) {
        goal = n;
        break;
      }
      auto relax = [&](int m, std::uint32_t e, int mx, int my) {
        if (mask && !mask[m]) return;
        if (stamp[m] == ns && dist[m] <= dn) return;
        const int p = prev[n];  // a turn needs a via, as in maze_route()
        const bool turn = p >= 0 && (p == n - 1 || p == n + 1) != (m == n - 1 || m == n + 1);
        const float d = dn + edge_cost(cc, e) + (turn ? bend : 0.0f);
        if (stamp[m] != ns || d < dist[m]) {
          stamp[m] = ns;
          dist[m] = d;
          prev[m] = n;
          heap.push(d + h(mx, my), m);
        }
      };
      if (x > w.x0) relax(n - 1, g.h_edge(x - 1, y), x - 1, y);
      if (x < w.x1) relax(n + 1, g.h_edge(x, y), x + 1, y);
      if (y > w.y0) relax(n - nx, g.v_edge(x, y - 1), x, y - 1);
      if (y < w.y1) relax(n + nx, g.v_edge(x, y), x, y + 1);
    }
    if (goal < 0) return false;
    int ln = local(goal);
    for (int n = goal; prev[n] >= 0; n = prev[n]) {
      const int p = prev[n];
      added.push_back(g.edge_between(n, p));
      const int lp = local(p);
      join(ln, lp);
      ln = lp;
    }
  }
  std::sort(added.begin(), added.end());
  return true;
}

/// Drops the edges a net does not need: `es` becomes a spanning tree of its
/// GCells without branches that end away from a pin. L and Z shapes chosen
/// for different connections can cross and close loops.
void prune_loops(const RouteGraph& g, Scratch& sc, std::span<const int> pins, std::vector<std::uint32_t>& es) {
  // Local graph over the nodes the edges touch.
  thread_local std::vector<int> deg, uf;
  thread_local std::vector<std::pair<int, int>> ends;
  thread_local std::vector<std::vector<int>> inc;
  sc.next_marks();
  deg.clear();
  uf.clear();
  ends.clear();
  auto id = [&](int n) {
    const std::size_t ni = static_cast<std::size_t>(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.local[ni] = static_cast<int>(deg.size());
      uf.push_back(static_cast<int>(deg.size()));
      deg.push_back(0);
    }
    return sc.local[ni];
  };
  auto find = [&](int a) {
    while (uf[static_cast<std::size_t>(a)] != a) a = uf[static_cast<std::size_t>(a)] = uf[static_cast<std::size_t>(uf[static_cast<std::size_t>(a)])];
    return a;
  };
  std::size_t w = 0;
  for (std::uint32_t e : es) {
    const auto [a, b] = g.ends(e);
    const int la = id(a), lb = id(b), ra = find(la), rb = find(lb);
    if (ra == rb) continue;  // closes a loop
    uf[static_cast<std::size_t>(ra)] = rb;
    ++deg[static_cast<std::size_t>(la)];
    ++deg[static_cast<std::size_t>(lb)];
    ends.push_back({la, lb});
    es[w++] = e;
  }
  if (w == es.size()) return;  // no loop, and the shapes end at pins or Steiner points
  es.resize(w);
  for (int p : pins) deg[static_cast<std::size_t>(id(p))] += 1 << 20;  // pins stay
  if (inc.size() < deg.size()) inc.resize(deg.size());
  for (std::size_t i = 0; i < deg.size(); ++i) inc[i].clear();
  for (std::size_t i = 0; i < w; ++i) {
    inc[static_cast<std::size_t>(ends[i].first)].push_back(static_cast<int>(i));
    inc[static_cast<std::size_t>(ends[i].second)].push_back(static_cast<int>(i));
  }
  std::vector<char> gone(w, 0);
  for (std::size_t i = 0; i < deg.size(); ++i)
    for (int n = static_cast<int>(i); deg[static_cast<std::size_t>(n)] == 1;) {
      int next = n;
      for (int k : inc[static_cast<std::size_t>(n)])
        if (!gone[static_cast<std::size_t>(k)]) {
          gone[static_cast<std::size_t>(k)] = 1;
          const auto [a, b] = ends[static_cast<std::size_t>(k)];
          next = a == n ? b : a;
        }
      --deg[static_cast<std::size_t>(n)];
      --deg[static_cast<std::size_t>(next)];
      n = next;
    }
  std::size_t k = 0;
  for (std::size_t i = 0; i < w; ++i)
    if (!gone[i]) es[k++] = es[i];
  es.resize(k);
}

/// Pattern route of a whole tree. The L shapes of all its edges are chosen
/// together so that edges leaving a point share wire where they can; edges
/// that share nothing then take the cheapest L or Z next to that wire.
/// Appends the edges (sorted, distinct, no loops).
void pattern_route_tree(const Ctx& c, std::span<const int> pins, const NetTree& t, std::vector<std::uint32_t>& out) {
  const RouteGraph& g = c.g;
  out.clear();
  auto node = [&](int i) { return g.node(t.pts[static_cast<std::size_t>(i)].x, t.pts[static_cast<std::size_t>(i)].y); };
  if (!c.o.pattern_overlap) {
    for (const auto& [a, b] : t.edges) pattern_route(c, node(a), node(b), out);
  } else {
    // What congestion adds to the length; a small weight only breaks ties.
    const double w = std::max(c.o.pattern_congestion, 1e-4);
    thread_local std::vector<char> vf;
    choose_l_shapes(
        t,
        [&](std::size_t i, bool vertical) {
          const TreePoint a = t.pts[static_cast<std::size_t>(t.edges[i].first)], b = t.pts[static_cast<std::size_t>(t.edges[i].second)];
          const float s = vertical ? vrun(c, a.x, a.y, b.y) + hrun(c, b.y, a.x, b.x) : hrun(c, a.y, a.x, b.x) + vrun(c, b.x, a.y, b.y);
          return w * (static_cast<double>(s) - tree_dist(a, b));
        },
        vf);
    // Directions taken at each point: an edge that shares one keeps its L.
    thread_local std::vector<std::array<int, 4>> taken;
    taken.assign(t.pts.size(), {});
    auto dirs = [&](std::size_t i) {
      const auto [a, b] = t.edges[i];
      const TreePoint pa = t.pts[static_cast<std::size_t>(a)], pb = t.pts[static_cast<std::size_t>(b)];
      return std::pair<int&, int&>{
          taken[static_cast<std::size_t>(a)][static_cast<std::size_t>(detail::first_leg(pa, pb, vf[i] != 0).first)],
          taken[static_cast<std::size_t>(b)][static_cast<std::size_t>(detail::first_leg(pb, pa, vf[i] == 0).first)]};
    };
    for (std::size_t i = 0; i < t.edges.size(); ++i) {
      auto [p, q] = dirs(i);
      ++p, ++q;
    }
    for (int shared = 1; shared >= 0; --shared)
      for (std::size_t i = 0; i < t.edges.size(); ++i) {
        const auto [p, q] = dirs(i);
        if ((p > 1 || q > 1) != (shared == 1)) continue;
        const TreePoint a = t.pts[static_cast<std::size_t>(t.edges[i].first)], b = t.pts[static_cast<std::size_t>(t.edges[i].second)];
        if (!shared) {
          pattern_route(c, g.node(a.x, a.y), g.node(b.x, b.y), out);
        } else if (vf[i]) {
          emit_v(c, a.x, a.y, b.y, out);
          emit_h(c, b.y, a.x, b.x, out);
        } else {
          emit_h(c, a.y, a.x, b.x, out);
          emit_v(c, b.x, a.y, b.y, out);
        }
      }
  }
  std::sort(out.begin(), out.end());
  if (c.o.pattern_overlap) prune_loops(g, c.sc, pins, out);
}

/// A Steiner point can lie on a GCell if at least as many of its sides as the
/// point has connections (up to 4) have a free track.
struct SteinerSpot {
  const RouteGraph& g;
  bool with_usage;
  bool operator()(TreePoint p, int degree) const {
    if (p.x < 0 || p.y < 0 || p.x >= g.nx() || p.y >= g.ny()) return false;
    int n = 0;
    auto side = [&](std::uint32_t e) { n += static_cast<float>(with_usage ? g.use(e) : 0) + 1.0f <= g.cap(e) + 1e-4f; };
    if (p.x > 0) side(g.h_edge(p.x - 1, p.y));
    if (p.x + 1 < g.nx()) side(g.h_edge(p.x, p.y));
    if (p.y > 0) side(g.v_edge(p.x, p.y - 1));
    if (p.y + 1 < g.ny()) side(g.v_edge(p.x, p.y));
    return n >= std::min(degree, 4);
  }
};

std::vector<TreePoint> tree_points(const RouteGraph& g, std::span<const int> nodes) {
  std::vector<TreePoint> p;
  p.reserve(nodes.size());
  for (int n : nodes) p.push_back({g.node_x(n), g.node_y(n)});
  return p;
}

/// spanning_tree() from the driver: critical sinks first, each where wire and
/// way from the driver together cost least, then the others where it takes least wire.
NetTree timing_tree(const RouteGraph& g, std::span<const int> nodes, const NetCrit& q) {
  NetTree t;
  t.pts = tree_points(g, nodes);
  t.pins = static_cast<int>(nodes.size());
  const std::size_t n = nodes.size();
  std::vector<float> way(n), key(n, std::numeric_limits<float>::max()), depth(n, 0.0f);
  std::vector<int> parent(n, 0), dist(n, std::numeric_limits<int>::max());
  std::vector<char> in(n, 0);
  std::size_t v = 0;
  for (std::size_t i = 0; i < n; ++i) {
    way[i] = std::max(q.of(nodes[i]), kDirect);
    if (nodes[i] == q.driver) v = i;
  }
  for (std::size_t step = 1; step < n; ++step) {
    in[v] = 1;
    std::size_t next = n;
    for (std::size_t j = 0; j < n; ++j) {
      if (in[j]) continue;
      const int d = tree_dist(t.pts[v], t.pts[j]);
      const float k = static_cast<float>(d) + (way[j] > kDirect ? way[j] * depth[v] : 0.0f);
      if (k < key[j]) key[j] = k, dist[j] = d, parent[j] = static_cast<int>(v);
      if (next == n || way[j] > way[next] || (way[j] == way[next] && dist[j] < dist[next])) next = j;
    }
    v = next;
    depth[v] = depth[static_cast<std::size_t>(parent[v])] + static_cast<float>(dist[v]);
    t.edges.push_back({parent[v], static_cast<int>(v)});
  }
  return t;
}

/// The layers of the pins in a net's pin GCell i (pin_masks()), of `layers`.
inline LayerBits mask_of(std::span<const std::uint32_t> masks, std::size_t i, std::size_t layers) {
  return masks.empty() ? LayerBits::lowest_only() : LayerBits(masks.data() + i * mask_words(layers), mask_words(layers));
}

/// Layers for the edges of one net, chosen together: dynamic programming over
/// the net's tree, from the leaves to a root pin. At each GCell a net needs
/// vias from its lowest to its highest layer there (`masks`: pin_masks()), so
/// the cost of a layer for one wire depends on the layers next to it.
///   edge cost = kOver * overflow + layer_fill * fullness^4
///               + layer_length * |rank - rank for the run's length| / run length
///               + kOutside outside the layers the net has to stay on
///   via cost  = 1 per layer, plus kOver * overflow it causes on a layer it
///               passes through (stacked_via_demand())
/// `now`: the layers the edges have and are counted on (kNoLayer: none).
/// `bound`: per edge, whether it has to stay there; empty: none has to. Only
/// reads the graph; the result goes to `out`. `stacks`: the net's own as the graph has them (Stacks).
/// `first`: for a net that comes first on its layers, the use it looks at there
/// (State::first()); the nets it leaves out have to go elsewhere.
void choose_layers(const RouteGraph& g, Scratch& sc, const GlobalRouterOptions& o, LayerRange range, std::span<const int> pins,
                   std::span<const std::uint32_t> masks,
                   std::span<const std::uint32_t> edges, std::span<const std::uint8_t> now, std::span<const std::uint8_t> bound,
                   std::span<const std::uint32_t> stacks, const std::vector<std::vector<std::int32_t>>* first, std::vector<std::uint8_t>& out) {
  constexpr float kFar = 1e18f;
  constexpr float kOver = 100.0f;
  // More than one track too many: other nets make room (spread_layers()).
  constexpr float kOutside = 1.5f * kOver;
  const std::size_t E = edges.size();
  const std::size_t L = static_cast<std::size_t>(g.num_layers());
  auto at = [](int i) { return static_cast<std::size_t>(i); };
  out.assign(E, kNoLayer);
  const auto on_layer = [&](std::size_t i) { return now[i] == kNoLayer ? -1 : int{now[i]}; };  // counted there
  const auto stays = [&](std::size_t i) { return !bound.empty() && bound[i] != 0; };
  if (E == 0) return;
  if (g.h_layers().empty() || g.v_layers().empty()) {
    // Nothing to choose between; no layer at all for one direction.
    for (std::size_t i = 0; i < E; ++i)
      out[i] = stays(i)                        ? now[i]
               : g.layers_of(edges[i]).empty() ? kNoLayer
                                               : static_cast<std::uint8_t>(g.layers_of(edges[i]).front());
    return;
  }

  // The net as a graph on local node ids.
  thread_local std::vector<std::array<int, 4>> adj;  // edge indices per node
  thread_local std::vector<std::pair<int, int>> ends;
  thread_local std::vector<int> deg, order, up, run, run_len, where;
  thread_local std::vector<std::uint8_t> tree;
  thread_local std::vector<LayerBits> pin;  // layers of the pins there
  sc.next_marks();
  where.clear();
  adj.clear();
  deg.clear();
  ends.clear();
  auto id = [&](int n) {
    const std::size_t ni = at(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.local[ni] = static_cast<int>(deg.size());
      where.push_back(n);
      deg.push_back(0);
      adj.push_back({-1, -1, -1, -1});
    }
    return sc.local[ni];
  };
  for (std::size_t i = 0; i < E; ++i) {
    const auto [a, b] = g.ends(edges[i]);
    const int la = id(a), lb = id(b);
    ends.push_back({la, lb});
    for (int n : {la, lb}) adj[at(n)][at(deg[at(n)]++)] = static_cast<int>(i);
  }
  const std::size_t N = deg.size();
  pin.assign(N, {});
  for (std::size_t i = 0; i < pins.size(); ++i)
    if (sc.mstamp[at(pins[i])] == sc.ms) pin[at(sc.local[at(pins[i])])] = mask_of(masks, i, L);

  // Breadth first from a pin: `up` is the edge to the parent (-1: a root).
  // An edge that closes a loop is not in the tree and gets its layer last.
  // Straight runs: an edge continues its parent's run, or that of the edge
  // across the node.
  up.assign(N, -2);
  tree.assign(E, 0);
  run.assign(E, -1);
  run_len.clear();
  order.clear();
  auto grow = [&](int root) {
    std::size_t q = order.size();
    up[at(root)] = -1;
    order.push_back(root);
    for (; q < order.size(); ++q) {
      const int v = order[q], pe = up[at(v)];
      int hr = -1, vr = -1;  // runs through v
      if (pe >= 0) (g.is_h(edges[at(pe)]) ? hr : vr) = run[at(pe)];
      for (int k = 0; k < deg[at(v)]; ++k) {
        const int i = adj[at(v)][at(k)];
        if (i == pe || tree[at(i)]) continue;
        const int w = ends[at(i)].first == v ? ends[at(i)].second : ends[at(i)].first;
        if (up[at(w)] != -2) continue;
        up[at(w)] = i;
        tree[at(i)] = 1;
        int& r = g.is_h(edges[at(i)]) ? hr : vr;
        if (r < 0) {
          r = static_cast<int>(run_len.size());
          run_len.push_back(0);
        }
        run[at(i)] = r;
        ++run_len[at(r)];
        order.push_back(w);
      }
    }
  };
  for (std::size_t v = 0; v < N; ++v)
    if (pin[v].any() && up[v] == -2) grow(static_cast<int>(v));
  for (std::size_t v = 0; v < N; ++v)
    if (up[v] == -2) grow(static_cast<int>(v));

  const float fill = static_cast<float>(o.layer_fill), by_length = static_cast<float>(o.layer_length);
  auto cost = [&](std::size_t i, std::size_t rank, int l, int len) {
    const std::uint32_t e = edges[i];
    if (stays(i)) return now[i] == l ? 0.0f : kFar;
    const float cap = g.layer_cap(l, e), u = static_cast<float>((first && range.has(l) ? (*first)[at(l)][e] : g.layer_use(l, e)) + (on_layer(i) == l ? 0 : 1));
    float c = 0.0f;
    if (u > cap + 1e-4f) c = kOver * (u - cap) + fill;
    else {
      const float f = u / cap;
      c = fill * f * f * f * f;
    }
    if (!range.has(l)) c += kOutside;
    if (by_length > 0.0f) {
      const int R = static_cast<int>(g.layers_of(e).size());
      c += by_length * static_cast<float>(std::abs(static_cast<int>(rank) - std::min(length_tier(len), R - 1))) / static_cast<float>(len);
    }
    return c;
  };

  // pass[l]: overflow that a via through layer l at node v would cause, where
  // the net has no wire on l. False if there is none on any layer.
  std::array<float, kMaxRoutingLayers> pass, upto;  // set below L by passes(). upto[l]: sum of pass below l
  auto passes = [&](int v) {
    const int n = where[at(v)];
    float sum = 0.0f;
    for (std::size_t l = 0; l < L; ++l) {
      upto[l] = sum;
      pass[l] = 0.0f;
      const int layer = static_cast<int>(l);
      if (g.stack_tracks(layer) <= 0.0f || pin[at(v)].has(l)) continue;  // a pin's metal is there anyway
      const int own = std::binary_search(stacks.begin(), stacks.end(), static_cast<std::uint32_t>(n) * static_cast<std::uint32_t>(L) + static_cast<std::uint32_t>(l));
      g.for_each_edge_at(layer, n, [&](std::uint32_t e) {
        std::int32_t use = g.layer_use(layer, e);
        for (int k = 0; k < deg[at(v)]; ++k)
          if (const int i = adj[at(v)][at(k)]; edges[at(i)] == e && on_layer(at(i)) == layer) --use;
        const float u = static_cast<float>(use);
        if (u + 1.0f <= g.layer_cap(layer, e)) return;  // a track is left, and one via takes one at most
        pass[l] += kOver * (std::max(0.0f, u - g.cap_with_stacks(layer, e, n, 1 - own)) - std::max(0.0f, u - g.cap_with_stacks(layer, e, n, -own)));
      });
      sum += pass[l];
    }
    return sum > 0.0f;
  };

  // below[v][l]: cost of everything under node v, with the edge to its parent
  // on layer l, that edge included. lo/hi: the vias at v for that choice.
  thread_local std::vector<float> below;
  thread_local std::vector<std::uint8_t> lo_at, hi_at;
  below.assign(N * L, kFar);
  lo_at.assign(N * L, 0);
  hi_at.assign(N * L, 0);
  thread_local std::vector<std::pair<std::uint8_t, std::uint8_t>> roots;  // per root, in order
  roots.clear();
  for (std::size_t q = order.size(); q-- > 0;) {
    const int v = order[q], pe = up[at(v)];
    std::array<const float*, 4> kid{};
    std::size_t kids = 0;
    for (int k = 0; k < deg[at(v)]; ++k) {
      const int i = adj[at(v)][at(k)];
      if (i == pe || !tree[at(i)]) continue;
      const int w = ends[at(i)].first == v ? ends[at(i)].second : ends[at(i)].first;
      kid[kids++] = below.data() + at(w) * L;
    }
    float* const mine = below.data() + at(v) * L;
    std::uint8_t* const ml = lo_at.data() + at(v) * L;
    std::uint8_t* const mh = hi_at.data() + at(v) * L;
    // All ranges of layers [lo, hi] that reach every child.
    float root_best = std::numeric_limits<float>::max();
    std::pair<std::uint8_t, std::uint8_t> root_range{0, 0};
    const std::vector<int>* const own = pe >= 0 ? &g.layers_of(edges[at(pe)]) : nullptr;
    if (own)
      for (int l : *own) mine[l] = std::numeric_limits<float>::max();
    const bool passing = passes(v);
    if (own && kids == 1 && !pin[at(v)].any()) {
      // A wire passing through or turning: the child's cheapest layer, plus
      // the vias from there. Sweeps up, then down.
      const float* const m = kid[0];
      thread_local std::vector<float> best;
      thread_local std::vector<std::uint8_t> from;
      best.assign(m, m + L);
      from.resize(L);
      for (std::size_t l = 0; l < L; ++l) from[l] = static_cast<std::uint8_t>(l);
      // `c`: the cheapest way to layer l from below (above), from layer f. Going
      // on through l costs what a via takes there, unless it starts there.
      const auto sweep = [&](std::size_t first, int dir) {
        float c = kFar;
        std::uint8_t f = 0;
        for (std::size_t q = 0, l = first; q < L; ++q, l = static_cast<std::size_t>(static_cast<int>(l) + dir)) {
          const float here = m[l], through = c + pass[l];
          if (c < best[l]) best[l] = c, from[l] = f;
          if (here <= through) c = here + 1.0f, f = static_cast<std::uint8_t>(l);
          else c = through + 1.0f;
        }
      };
      sweep(0, 1);
      sweep(L - 1, -1);
      for (int l : *own) {
        mine[l] = best[at(l)];
        ml[l] = std::min(from[at(l)], static_cast<std::uint8_t>(l));
        mh[l] = std::max(from[at(l)], static_cast<std::uint8_t>(l));
      }
      const int len = run_len[at(run[at(pe)])];
      for (std::size_t r = 0; r < own->size(); ++r) mine[(*own)[r]] += cost(at(pe), r, (*own)[r], len);
      continue;
    }
    // Down to the lowest pin and up to the highest.
    const std::size_t first_max = pin[at(v)].any() ? pin[at(v)].lowest() + 1 : L;
    const std::size_t top = pin[at(v)].any() ? pin[at(v)].highest() : 0;
    for (std::size_t lo = 0; lo < first_max; ++lo) {
      std::array<float, 4> m{kFar, kFar, kFar, kFar};
      std::array<std::size_t, 4> on{L, L, L, L};  // the layer of m
      for (std::size_t hi = lo; hi < L; ++hi) {
        float sum = static_cast<float>(hi - lo);
        for (std::size_t k = 0; k < kids; ++k) {
          if (kid[k][hi] < m[k]) m[k] = kid[k][hi], on[k] = hi;
          sum += m[k];
        }
        if (hi < top) continue;
        // The layers in between that no wire is on.
        const auto inner = [&](std::size_t l) { return l > lo && l < hi; };
        const auto wired = [&](std::size_t l, std::size_t n) {  // by one of the first n
          for (std::size_t k = 0; k < n; ++k)
            if (on[k] == l) return true;
          return false;
        };
        if (passing && hi > lo + 1) {
          sum += upto[hi] - upto[lo + 1];
          for (std::size_t k = 0; k < kids; ++k)
            if (inner(on[k]) && !wired(on[k], k)) sum -= pass[on[k]];
        }
        if (own) {
          for (int l : *own) {
            if (static_cast<std::size_t>(l) < lo || static_cast<std::size_t>(l) > hi) continue;
            const float c = passing && inner(at(l)) && !wired(at(l), kids) ? sum - pass[at(l)] : sum;
            if (c < mine[l]) {
              mine[l] = c;
              ml[l] = static_cast<std::uint8_t>(lo);
              mh[l] = static_cast<std::uint8_t>(hi);
            }
          }
        } else if (sum < root_best) {
          root_best = sum;
          root_range = {static_cast<std::uint8_t>(lo), static_cast<std::uint8_t>(hi)};
        }
      }
    }
    if (own) {
      const int len = run_len[at(run[at(pe)])];
      for (std::size_t r = 0; r < own->size(); ++r) mine[(*own)[r]] += cost(at(pe), r, (*own)[r], len);
    } else {
      roots.push_back(root_range);
    }
  }
  // Back from the roots: each child takes its best layer in its parent's range.
  std::size_t next_root = roots.size();
  for (int v : order) {
    const int pe = up[at(v)];
    std::pair<std::uint8_t, std::uint8_t> range;
    if (pe < 0) {
      range = roots[--next_root];
    } else {
      const std::size_t l = out[at(pe)];
      range = {lo_at[at(v) * L + l], hi_at[at(v) * L + l]};
    }
    for (int k = 0; k < deg[at(v)]; ++k) {
      const int i = adj[at(v)][at(k)];
      if (i == pe || !tree[at(i)]) continue;
      const int w = ends[at(i)].first == v ? ends[at(i)].second : ends[at(i)].first;
      const float* b = below.data() + at(w) * L;
      const auto& ls = g.layers_of(edges[at(i)]);
      int best = ls.front();
      float c = std::numeric_limits<float>::max();
      for (int l : ls)
        if (l >= range.first && l <= range.second && b[l] < c) {
          c = b[l];
          best = l;
        }
      out[at(i)] = static_cast<std::uint8_t>(best);
    }
  }
  for (std::size_t i = 0; i < E; ++i) {
    if (tree[i]) continue;
    const auto& ls = g.layers_of(edges[i]);
    if (stays(i)) {
      out[i] = now[i];
      continue;
    }
    std::size_t r = 0;
    for (std::size_t q = 1; q < ls.size(); ++q)
      if (cost(i, q, ls[q], 1) < cost(i, r, ls[r], 1)) r = q;
    out[i] = static_cast<std::uint8_t>(ls[r]);
  }
}

/// Per edge of a net, whether it is that of a kept wire. Empty: none is.
/// Valid until the thread's next call.
std::span<const std::uint8_t> bound_edges(const GlobalRouter::State& s, Id net, std::span<const std::uint32_t> edges) {
  const Held* const h = s.held_of(net);
  if (!h) return {};
  thread_local std::vector<std::uint8_t> b;
  b.clear();
  for (std::uint32_t e : edges) b.push_back(h->has(e));
  return b;
}
/// Takes the layers off a net's edges, but for kept wires. Not counted.
void unlayer(GlobalRouter::State& s, Id net) {
  auto& L = s.layers[static_cast<std::size_t>(net)];
  const Held* const h = s.held_of(net);
  if (!h) return std::fill(L.begin(), L.end(), kNoLayer), void();
  const auto& E = s.edges[static_cast<std::size_t>(net)];
  for (std::size_t k = 0, q = 0; k < E.size(); ++k) {
    while (q < h->edges.size() && h->edges[q] < E[k]) ++q;
    L[k] = q < h->edges.size() && h->edges[q] == E[k] ? h->layers[q] : kNoLayer;
  }
}

/// Puts a net's edges without a layer on layers.
void assign_layers(GlobalRouter::State& s, Id net, const GlobalRouterOptions& o, LayerRange range, std::span<const int> pins, std::span<const std::uint32_t> masks, std::span<const std::uint32_t> edges,
                   std::span<std::uint8_t> layers, std::span<const std::uint32_t> stacks) {
  if (std::find(layers.begin(), layers.end(), kNoLayer) == layers.end()) return;
  thread_local std::vector<std::uint8_t> out;
  const RouteGraph& g = s.g;
  thread_local std::vector<std::uint8_t> bound;
  bound.clear();
  for (std::uint8_t l : layers) bound.push_back(l != kNoLayer);
  choose_layers(g, scratch(g), o, range, pins, masks, edges, layers, bound, stacks, s.first(net), out);
  for (std::size_t i = 0; i < edges.size(); ++i)
    if (layers[i] == kNoLayer && out[i] != kNoLayer) {
      layers[i] = out[i];
      s.count_layer(net, out[i], edges[i], 1);
    }
}

/// The layer a pin is joined on (pin_spot()).
int pin_layer(const GlobalRouter::State& s, const Design& d, Id p) {
  const std::int32_t q = d.pin(p).shape;
  return q >= 0 && static_cast<std::size_t>(q) < s.shape_layer.size() ? static_cast<int>(s.shape_layer[static_cast<std::size_t>(q)]) : 0;
}
/// pin_masks() of a net with kept wires: those count like pins, on their layer.
std::span<const std::uint32_t> held_masks(const GlobalRouter::State& s, const Design& d, Id net, const Held& h, std::span<const int> pins) {
  thread_local std::vector<std::uint32_t> mask;
  const std::size_t words = mask_words(static_cast<std::size_t>(s.g.num_layers()));
  mask.assign(pins.size() * words, 0);
  const auto set = [&](int node, int layer) {
    const auto it = std::lower_bound(pins.begin(), pins.end(), node);
    if (it != pins.end() && *it == node) set_layer(mask.data() + static_cast<std::size_t>(it - pins.begin()) * words, layer);
  };
  for (Id p : d.net_pins(net)) {
    const auto [x, y] = s.g.grid().bin_of(pin_location(d, p));
    set(s.g.node(x, y), pin_layer(s, d, p));
  }
  for (const auto& [n, l] : h.nodes) set(n, l);
  return mask;
}

/// The layers (as bits) of a net's pins in each of its pin GCells `pins`.
/// Empty: all on layer 0. Valid until the thread's next call.
std::span<const std::uint32_t> pin_masks(const GlobalRouter::State& s, const Design& d, Id net, std::span<const int> pins) {
  if (const Held* const h = s.held_of(net)) return held_masks(s, d, net, *h, pins);
  if (s.shape_layer.empty()) return {};
  constexpr std::size_t kB = GlobalRouter::State::PinCache::kBlock;
  if (const std::size_t n = static_cast<std::size_t>(net); n / kB < s.pins.blocks.size()) {
    const auto& b = s.pins.blocks[n / kB];
    if (b.masks.empty()) return {};
    const std::size_t words = mask_words(static_cast<std::size_t>(s.g.num_layers()));
    return {b.masks.data() + b.begin[n % kB] * words, b.masks.data() + b.begin[n % kB + 1] * words};
  }
  const auto layer = [&](Id p) { return pin_layer(s, d, p); };
  bool high = false;
  for (Id p : d.net_pins(net)) high = high || layer(p) > 0;
  if (!high) return {};
  thread_local std::vector<std::uint32_t> mask;
  const std::size_t words = mask_words(static_cast<std::size_t>(s.g.num_layers()));
  mask.assign(pins.size() * words, 0);
  for (Id p : d.net_pins(net)) {
    const auto [x, y] = s.g.grid().bin_of(pin_location(d, p));
    const auto it = std::lower_bound(pins.begin(), pins.end(), s.g.node(x, y));
    if (it != pins.end() && *it == s.g.node(x, y)) set_layer(mask.data() + static_cast<std::size_t>(it - pins.begin()) * words, layer(p));
  }
  return mask;
}

/// pin_nodes(), from the cache if there is one. With the GCells where kept
/// wires have to be joined.
void pin_nodes(const GlobalRouter::State& s, const Design& d, Id net, std::vector<int>& out) {
  if (const Held* const h = s.held_of(net)) {
    pin_nodes(d, s.g, net, out);
    for (const auto& [n, l] : h->nodes) out.push_back(n);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return;
  }
  constexpr std::size_t kB = GlobalRouter::State::PinCache::kBlock;
  const std::size_t n = static_cast<std::size_t>(net);
  if (n / kB >= s.pins.blocks.size()) {
    const auto& f = s.few_pins;
    if (const auto it = std::lower_bound(f.nets.begin(), f.nets.end(), net); it != f.nets.end() && *it == net) {
      const std::size_t k = static_cast<std::size_t>(it - f.nets.begin());
      out.assign(f.nodes.begin() + static_cast<std::ptrdiff_t>(f.begin[k]), f.nodes.begin() + static_cast<std::ptrdiff_t>(f.begin[k + 1]));
      return;
    }
    pin_nodes(d, s.g, net, out);
    s.direct.drop(d, s.g.grid(), net, out);
    return;
  }
  const auto& b = s.pins.blocks[n / kB];
  out.assign(b.nodes.begin() + b.begin[n % kB], b.nodes.begin() + b.begin[n % kB + 1]);
}
/// Fills the cache for nets [0, nn). Not for designs where it would take a
/// large part of the memory.
void cache_pins(GlobalRouter::State& s, const Design& d, std::size_t nn) {
  using Cache = GlobalRouter::State::PinCache;
  s.pins.blocks.clear();
  if (d.num_pins() > (std::size_t{1} << 26)) return;
  std::vector<Cache::Block> blocks((nn + Cache::kBlock - 1) / Cache::kBlock);
  par::parallel_for_each(0, blocks.size(), [&](std::size_t k) {
    Cache::Block& b = blocks[k];
    std::vector<int> pins;
    const std::size_t words = mask_words(static_cast<std::size_t>(s.g.num_layers()));
    const auto fill = [&] {  // those without any so far: the lowest layer
      for (std::size_t k = b.masks.size(); k < b.nodes.size() * words; ++k) b.masks.push_back(k % words == 0);
    };
    bool high = false;
    for (std::size_t i = 0; i < Cache::kBlock; ++i) {
      const std::size_t n = k * Cache::kBlock + i;
      if (n < nn && !d.net(static_cast<Id>(n)).removed) {
        pin_nodes(s, d, static_cast<Id>(n), pins);
        const auto m = pin_masks(s, d, static_cast<Id>(n), pins);
        if (!m.empty() && !high) {
          high = true;
          fill();
        }
        b.nodes.insert(b.nodes.end(), pins.begin(), pins.end());
        if (high) {
          if (m.empty()) fill();
          else b.masks.insert(b.masks.end(), m.begin(), m.end());
        }
      }
      b.begin[i + 1] = static_cast<std::uint32_t>(b.nodes.size());
    }
  });
  s.pins.blocks = std::move(blocks);
}
struct PinCacheScope {
  GlobalRouter::State& s;
  PinCacheScope(GlobalRouter::State& st, const Design& d) : s(st) { cache_pins(s, d, d.num_nets()); }
  ~PinCacheScope() { s.pins.blocks = {}; }
  PinCacheScope(const PinCacheScope&) = delete;
  PinCacheScope& operator=(const PinCacheScope&) = delete;
};

/// Vias of one net: at each GCell, from its lowest to its highest layer
/// (`masks`: pin_masks()). `f(node, lo, hi)` per GCell with hi > lo.
template <class F>
std::uint32_t net_vias(const RouteGraph& g, Scratch& sc, std::span<const int> pins, std::span<const std::uint32_t> masks,
                       std::span<const std::uint32_t> edges, std::span<const std::uint8_t> layers, F&& f) {
  sc.next_net();
  std::vector<int> touched;
  auto touch = [&](int n, int l) {
    const std::size_t ni = static_cast<std::size_t>(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.lmin[ni] = sc.lmax[ni] = static_cast<std::int8_t>(l);
      touched.push_back(n);
    } else {
      sc.lmin[ni] = std::min<std::int8_t>(sc.lmin[ni], static_cast<std::int8_t>(l));
      sc.lmax[ni] = std::max<std::int8_t>(sc.lmax[ni], static_cast<std::int8_t>(l));
    }
  };
  for (std::size_t i = 0; i < edges.size(); ++i) {
    const int l = layers[i] == kNoLayer ? g.layers_of(edges[i]).front() : layers[i];
    const auto [a, b] = g.ends(edges[i]);
    touch(a, l);
    touch(b, l);
  }
  if (!edges.empty())
    for (std::size_t i = 0; i < pins.size(); ++i) {
      const LayerBits m = mask_of(masks, i, static_cast<std::size_t>(g.num_layers()));
      touch(pins[i], static_cast<int>(m.lowest()));
      touch(pins[i], static_cast<int>(m.highest()));
    }
  std::uint32_t v = 0;
  for (int n : touched) {
    const int lo = sc.lmin[static_cast<std::size_t>(n)], hi = sc.lmax[static_cast<std::size_t>(n)];
    if (hi > lo) {
      v += static_cast<std::uint32_t>(hi - lo);
      f(n, lo, hi);
    }
  }
  return v;
}

/// Where a net's vias pass through a layer it has no wire on (Stacks): at
/// each GCell, between its lowest and highest layer (`masks`: pin_masks()).
void net_stacks(const RouteGraph& g, Scratch& sc, std::span<const int> pins, std::span<const std::uint32_t> masks, std::span<const std::uint32_t> edges,
                std::span<const std::uint8_t> layers, std::vector<std::uint32_t>& out) {
  out.clear();
  if (edges.empty()) return;
  thread_local std::vector<int> touched;
  touched.clear();
  sc.next_marks();
  auto touch = [&](int n, int l) {
    const std::size_t ni = static_cast<std::size_t>(n);
    if (sc.mstamp[ni] != sc.ms) {
      sc.mstamp[ni] = sc.ms;
      sc.lmask[ni] = {};
      touched.push_back(n);
    }
    sc.lmask[ni].set(static_cast<std::size_t>(l));
  };
  for (std::size_t i = 0; i < edges.size(); ++i) {
    const int l = layers[i] == kNoLayer ? g.layers_of(edges[i]).front() : layers[i];
    const auto [a, b] = g.ends(edges[i]);
    touch(a, l);
    touch(b, l);
  }
  for (std::size_t i = 0; i < pins.size(); ++i) {
    const LayerBits m = mask_of(masks, i, static_cast<std::size_t>(g.num_layers()));
    touch(pins[i], static_cast<int>(m.lowest()));
    sc.lmask[static_cast<std::size_t>(pins[i])] |= m;
  }
  for (int n : touched) {
    const LayerBits& m = sc.lmask[static_cast<std::size_t>(n)];
    for (int l = static_cast<int>(m.lowest()) + 1, top = static_cast<int>(m.highest()); l < top; ++l)
      if (!m.has(static_cast<std::size_t>(l)) && g.stack_tracks(l) > 0.0f)
        out.push_back(static_cast<std::uint32_t>(n) * static_cast<std::uint32_t>(g.num_layers()) + static_cast<std::uint32_t>(l));
  }
  std::sort(out.begin(), out.end());
}

/// Sets a net's stacks and the capacities around them. `changed(edge, before)`
/// for each edge whose capacity was `before`.
template <class F>
void set_stacks(GlobalRouter::State& s, Id net, std::vector<std::uint32_t> now, F&& changed) {
  const std::span<const std::uint32_t> old = s.stacks.of(net);
  if (std::equal(old.begin(), old.end(), now.begin(), now.end())) return;
  RouteGraph& g = s.g;
  const auto L = static_cast<std::uint32_t>(g.num_layers());
  auto step = [&](std::uint32_t v, int by) {
    const int l = static_cast<int>(v % L), n = static_cast<int>(v / L);
    g.stacks_vec(l)[static_cast<std::size_t>(n)] += by;
    g.for_each_edge_at(l, n, [&](std::uint32_t e) {
      const float before = g.cap(e);
      if (g.refresh_layer(l, e)) changed(e, before);
    });
  };
  std::size_t a = 0, b = 0;
  while (a < old.size() || b < now.size()) {
    if (b == now.size() || (a < old.size() && old[a] < now[b])) step(old[a++], -1);
    else if (a == old.size() || now[b] < old[a]) step(now[b++], 1);
    else ++a, ++b;
  }
  s.stacks.set(net, std::move(now));
}
void set_stacks(GlobalRouter::State& s, Id net, std::vector<std::uint32_t> now) {
  set_stacks(s, net, std::move(now), [](std::uint32_t, float) {});
}

/// The stacks of all nets from their layers, and the capacities they leave.
void take_all_stacks(GlobalRouter::State& s, const Design& d) {
  RouteGraph& g = s.g;
  const std::size_t nn = std::min(s.edges.size(), d.num_nets());
  constexpr std::size_t kBlock = 4096;
  std::vector<std::vector<std::uint32_t>> parts((nn + kBlock - 1) / kBlock);
  std::vector<std::size_t> begin(nn + 1, 0);
  const auto L = static_cast<std::uint32_t>(g.num_layers());
  for (int l = 0; l < g.num_layers(); ++l)
    if (g.stack_tracks(l) > 0.0f) std::fill(g.stacks_vec(l).begin(), g.stacks_vec(l).end(), 0);
  par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
    std::vector<int> pins;
    std::vector<std::uint32_t> v;
    for (std::size_t n = b * kBlock; n < std::min(nn, (b + 1) * kBlock); ++n) {
      if (s.edges[n].empty()) continue;
      pin_nodes(s, d, static_cast<Id>(n), pins);
      net_stacks(g, scratch(g), pins, pin_masks(s, d, static_cast<Id>(n), pins), s.edges[n], s.layers[n], v);
      begin[n + 1] = v.size();
      parts[b].insert(parts[b].end(), v.begin(), v.end());
      for (std::uint32_t q : v) atomic_add(g.stacks_vec(static_cast<int>(q % L))[q / L], 1);
    }
  });
  for (std::size_t n = 0; n < nn; ++n) begin[n + 1] += begin[n];
  std::vector<std::uint32_t> data(begin[nn]);
  par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
    std::copy(parts[b].begin(), parts[b].end(), data.begin() + static_cast<std::ptrdiff_t>(begin[b * kBlock]));
  });
  s.stacks.set_all(std::move(begin), std::move(data));
  par::parallel_for(0, g.num_edges(), 1 << 14, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t e = lo; e < hi; ++e) g.refresh_capacity(static_cast<std::uint32_t>(e));
  });
}
bool counts_stacks(const RouteGraph& g) {
  for (int l = 0; l < g.num_layers(); ++l)
    if (g.stack_tracks(l) > 0.0f) return true;
  return false;
}

/// Removes edges of a net (`out`, sorted) from its route and the usage.
void rip(GlobalRouter::State& s, Id net, std::span<const std::uint32_t> out) {
  s.save(net);
  if (!out.empty()) s.touch(net);
  const std::size_t i = static_cast<std::size_t>(net);
  auto& E = s.edges[i];
  auto& Lv = s.layers[i];
  std::size_t w = 0, q = 0;
  for (std::size_t k = 0; k < E.size(); ++k) {
    const std::uint32_t e = E[k];
    while (q < out.size() && out[q] < e) ++q;
    if (q < out.size() && out[q] == e) {
      s.count(net, e, -1);
      if (Lv[k] != kNoLayer) s.count_layer(net, Lv[k], e, -1);
    } else {
      E[w] = e;
      Lv[w++] = Lv[k];
    }
  }
  E.resize(w);
  Lv.resize(w);
}
/// Removes the whole route.
void rip(GlobalRouter::State& s, Id net) {
  const std::vector<std::uint32_t> all = s.edges[static_cast<std::size_t>(net)];
  rip(s, net, all);
}

/// Adds `added` (sorted, inside F, disjoint from the net's edges) to the net
/// and the usage, on `add_layers` or without layers.
void add(GlobalRouter::State& s, Id net, std::span<const std::uint32_t> added, const std::uint8_t* add_layers = nullptr) {
  if (!added.empty()) s.touch(net);
  const std::size_t i = static_cast<std::size_t>(net);
  auto& E = s.edges[i];
  auto& Lv = s.layers[i];
  std::vector<std::uint32_t> ne;
  std::vector<std::uint8_t> nl;
  ne.reserve(E.size() + added.size());
  nl.reserve(E.size() + added.size());
  std::size_t a = 0, b = 0;
  while (a < E.size() || b < added.size()) {
    if (b == added.size() || (a < E.size() && E[a] < added[b])) {
      ne.push_back(E[a]);
      nl.push_back(Lv[a]);
      ++a;
    } else {
      const std::uint32_t e = added[b];
      s.count(net, e, 1);
      ne.push_back(e);
      std::uint8_t l = add_layers ? add_layers[b] : kNoLayer;
      if (l != kNoLayer) s.count_layer(net, l, e, 1);
      nl.push_back(l);
      ++b;
    }
  }
  E.swap(ne);
  Lv.swap(nl);
}

/// Straight runs of a net on one layer: f(first node, last node, layer).
/// `vs` is scratch space.
template <class F>
void for_each_run(const RouteGraph& g, const std::vector<std::uint32_t>& E, const std::vector<std::uint8_t>& Lv,
                  std::vector<std::size_t>& hs, std::vector<std::size_t>& vs, F&& f) {
  auto layer_of = [&](std::size_t k) { return Lv[k] == kNoLayer ? g.layers_of(E[k]).front() : int{Lv[k]}; };
  // Merge consecutive edges on the same layer: horizontal edges are
  // consecutive ids in a row; vertical ones differ by nx.
  hs.clear();
  vs.clear();
  for (std::size_t k = 0; k < E.size(); ++k) (g.is_h(E[k]) ? hs : vs).push_back(k);
  auto vkey = [&](std::size_t k) {
    const int n = static_cast<int>(E[k] - g.num_h_edges());
    return static_cast<long long>(g.node_x(n)) * g.ny() + g.node_y(n);
  };
  std::sort(vs.begin(), vs.end(), [&](std::size_t a, std::size_t b) { return vkey(a) < vkey(b); });
  const std::uint32_t rowlen = static_cast<std::uint32_t>(std::max(1, g.nx() - 1));
  auto emit = [&](const std::vector<std::size_t>& ks, std::uint32_t step, bool h) {
    for (std::size_t a = 0; a < ks.size();) {
      std::size_t b = a + 1;
      while (b < ks.size() && E[ks[b]] == E[ks[b - 1]] + step && layer_of(ks[b]) == layer_of(ks[a]) &&
             (!h || E[ks[b]] % rowlen != 0))
        ++b;
      f(g.ends(E[ks[a]]).first, g.ends(E[ks[b - 1]]).second, layer_of(ks[a]));
      a = b;
    }
  };
  emit(hs, 1, true);
  emit(vs, static_cast<std::uint32_t>(g.nx()), false);
}
/// A net's route from GCell center to GCell center. `pins`: its pin GCells.
/// Wires without a layer get the lowest of their direction.
void gcell_route(const Design& d, const GlobalRouter::State& s, Id net, std::span<const int> pins,
                 std::vector<WireSegment>& wires, std::vector<ViaShape>* vias) {
  const std::size_t i = static_cast<std::size_t>(net);
  const RouteGraph& g = s.g;
  auto center = [&](int n) { return g.grid().bin_rect(g.node_x(n), g.node_y(n)).center(); };
  const Id rule = d.net(net).rule;
  thread_local std::vector<std::size_t> hs, vs;
  for_each_run(g, s.edges[i], s.layers[i], hs, vs, [&](int a, int b, int l) {
    if (l == kNoLayer) l = (g.node_y(a) == g.node_y(b) ? g.h_layers() : g.v_layers()).front();
    wires.push_back({center(a), center(b), l, static_cast<std::int32_t>(g.stack().wire_width(l, rule))});
  });
  if (vias)
    net_vias(g, scratch(g), pins, pin_masks(s, d, net, pins), s.edges[i], s.layers[i],
             [&](int n, int lo, int hi) { vias->push_back({center(n), lo, hi}); });
}

/// The stored wires of a net; only those that are kept.
void stored_route(const GlobalRouter::State& s, Id net, bool only_kept, LocalRoute& r) {
  const StoredWires& t = *s.stored;
  const std::size_t i = t.find(net);
  if (i == StoredWires::kNone) return;
  const Point o = t.from();
  t.each(
      i,
      [&](const WireShape& w, WireStatus st, const WireForm& f) {
        if (only_kept && !wire_kept(st)) return;
        // Only wires with a rule of their own have a width here: net_shapes() has the others'.
        r.wires.push_back({{o.x + w.x, o.y + w.y}, {o.x + w.x1(), o.y + w.y1()}, w.layer, w.own_rule ? static_cast<std::int32_t>(s.stack().wire_width(w.layer, f.rule)) : 0});
      },
      [&](const ViaStack& v, WireStatus st) {
        if (!only_kept || wire_kept(st)) r.vias.push_back({{o.x + v.x, o.y + v.y}, static_cast<int>(v.lo), static_cast<int>(v.hi), v.type()});
      });
}
/// f(area, layer): where the center line of a wire, or a via, is connected to a
/// pin: the metal touches it. This router's own wires end well inside the pin
/// (pin_contact()), those of a detailed router often at its edge. A pin without
/// shapes is a point on the lowest metal.
template <class F>
void each_contact(const Design& d, const GlobalRouter::State& s, Id pin, F&& f) {
  const Point at = pin_location(d, pin);
  const PinShapes* const shapes = s.stack().source == "lef" ? d.pin_shapes().get() : nullptr;
  const std::int32_t q = shapes ? d.pin(pin).shape : -1;
  if (q < 0) return f(Rect{at.x, at.y, at.x, at.y}, 0), void();
  for (const PinShapes::Box& b : shapes->of(q)) {
    const Dbu half = s.tracks.width[static_cast<std::size_t>(b.layer)] / 2;
    f(Rect{at.x + b.xlo - half, at.y + b.ylo - half, at.x + b.xhi + half, at.y + b.yhi + half}, b.layer);
  }
}
/// How many of a net's pins these wires do not reach, and in how many pieces
/// the net is: 1 if it is connected. From where wires and pins are.
struct Opens {
  std::size_t pins = 0;
  int pieces = 0;
};
Opens find_opens(const Design& d, const GlobalRouter::State& s, Id net, const LocalRoute& r) {
  const WireParts parts(r.wires, r.vias);
  Opens o;
  o.pieces = parts.count();
  std::vector<int> up(static_cast<std::size_t>(parts.count()));
  std::iota(up.begin(), up.end(), 0);
  const auto find = [&](int a) {
    while (up[static_cast<std::size_t>(a)] != a) a = up[static_cast<std::size_t>(a)];
    return a;
  };
  for (Id p : d.net_pins(net)) {
    int first = -1;
    each_contact(d, s, p, [&](const Rect& a, int l) {
      parts.in(a, l, [&](int q) {
        q = find(q);
        if (first < 0) first = q;
        else if (find(first) != q) up[static_cast<std::size_t>(q)] = find(first), --o.pieces;
      });
    });
    if (first < 0) ++o.pins, ++o.pieces;
  }
  return o;
}
bool all_joined(const Design& d, const GlobalRouter::State& s, Id net) {
  LocalRoute r;
  stored_route(s, net, false, r);
  return d.net_pins(net).size() < 2 || find_opens(d, s, net, r).pieces <= 1;
}

/// The kept wires of a net on the graph; `all`: with the others stored.
Held make_held(const GlobalRouter::State& s, Id net, bool all = false) {
  Held h;
  const RouteGraph& g = s.g;
  LocalRoute r;
  stored_route(s, net, !all, r);
  const WireParts parts(r.wires, r.vias);
  std::vector<std::pair<std::uint32_t, std::uint8_t>> es;
  struct Touch {
    int part, layer, node;
  };
  std::vector<Touch> touch;  // the GCells of the ends of wires, and of vias
  for (std::size_t i = 0; i < r.wires.size(); ++i) {
    const WireSegment& w = r.wires[i];
    const auto [x0, y0] = g.grid().bin_of(w.a);
    const auto [x1, y1] = g.grid().bin_of(w.b);
    touch.push_back({parts.of_wire(i), w.layer, g.node(x0, y0)});
    if (x0 != x1 || y0 != y1) touch.push_back({parts.of_wire(i), w.layer, g.node(x1, y1)});
    const auto& of = w.a.x == w.b.x ? g.v_layers() : g.h_layers();
    if (std::find(of.begin(), of.end(), w.layer) == of.end()) continue;  // no tracks of the graph there
    for (int x = x0; x < x1; ++x) es.push_back({g.h_edge(x, y0), static_cast<std::uint8_t>(w.layer)});
    for (int y = y0; y < y1; ++y) es.push_back({g.v_edge(x0, y), static_cast<std::uint8_t>(w.layer)});
  }
  for (std::size_t i = 0; i < r.vias.size(); ++i) {
    const auto [x, y] = g.grid().bin_of(r.vias[i].at);
    touch.push_back({parts.of_via(i), r.vias[i].to, g.node(x, y)});
  }
  std::sort(es.begin(), es.end());
  es.erase(std::unique(es.begin(), es.end(), [](const auto& a, const auto& b) { return a.first == b.first; }), es.end());
  for (const auto& [e, l] : es) {
    h.edges.push_back(e);
    h.layers.push_back(l);
  }
  // What the edges join, and what is missing of the pieces.
  std::unordered_map<int, int> up;
  const auto find = [&](int n) {
    up.try_emplace(n, n);
    while (up[n] != n) n = up[n];
    return n;
  };
  for (std::uint32_t e : h.edges) {
    const auto [a, b] = g.ends(e);
    up[find(a)] = find(b);
  }
  // Per piece the place on its highest layer first.
  std::sort(touch.begin(), touch.end(), [](const Touch& a, const Touch& b) { return a.part != b.part ? a.part < b.part : a.layer != b.layer ? a.layer > b.layer : a.node < b.node; });
  const Touch* first = nullptr;
  for (const Touch& t : touch) {
    if (!first || first->part != t.part) {
      first = &t;
      h.nodes.push_back({t.node, t.layer});
    } else if (const int a = find(first->node), b = find(t.node); a != b) {
      up[a] = b;
      h.links.push_back({first->node, t.node});
      h.nodes.push_back({t.node, t.layer});
    }
  }
  std::sort(h.nodes.begin(), h.nodes.end());
  h.nodes.erase(std::unique(h.nodes.begin(), h.nodes.end()), h.nodes.end());
  return h;
}

/// The other wires of a net with kept ones (`r`, already there), added to it:
/// its route without their tracks, joined to them and to the pins that they do
/// not reach. All in one GCell that the route leaves in pieces is joined there.
void join_stored(const Design& d, const GlobalRouter::State& s, Id net, LocalRoute& r) {
  const std::size_t i = static_cast<std::size_t>(net);
  const RouteGraph& g = s.g;
  const Held* const held = s.held_of(net);
  if (!held || d.net_pins(net).size() < 2) return;
  const std::size_t nw = r.wires.size(), nv = r.vias.size();
  const WireParts parts(r.wires, r.vias);
  // The pieces: kept wires, then the free edges by GCell, then free pins.
  std::vector<int> up(static_cast<std::size_t>(parts.count()));
  std::iota(up.begin(), up.end(), 0);
  const auto find = [&](int a) {
    while (up[static_cast<std::size_t>(a)] != a) a = up[static_cast<std::size_t>(a)] = up[static_cast<std::size_t>(up[static_cast<std::size_t>(a)])];
    return a;
  };
  const auto join = [&](int a, int b) { up[static_cast<std::size_t>(find(a))] = find(b); };
  const auto fresh = [&] {
    up.push_back(static_cast<int>(up.size()));
    return up.back();
  };
  // By GCell: what is there.
  struct Cell {
    int tree = -1;                          // piece of the free edges
    int sides = 0;                          // bits: free edges to the left, right, bottom, top
    std::vector<std::pair<int, RoutePin>> pins;  // piece, place
  };
  std::map<int, Cell> cells;
  std::vector<std::uint32_t> E;
  std::vector<std::uint8_t> L;
  for (std::size_t k = 0; k < s.edges[i].size(); ++k) {
    const std::uint32_t e = s.edges[i][k];
    if (held->has(e)) continue;
    E.push_back(e);
    L.push_back(s.layers[i][k]);
    const auto [a, b] = g.ends(e);
    for (int n : {a, b})
      if (Cell& c = cells[n]; c.tree < 0) c.tree = fresh();
    join(cells[a].tree, cells[b].tree);
    cells[a].sides |= g.is_h(e) ? 2 : 8;
    cells[b].sides |= g.is_h(e) ? 1 : 4;
  }
  thread_local std::vector<RoutePin> pts;
  route_pins_of(d, g.grid(), s.tracks, g.stack().source == "lef", net, pts);
  const auto pins = d.net_pins(net);
  for (std::size_t k = 0; k < pins.size(); ++k) {
    int on = -1;
    each_contact(d, s, pins[k], [&](const Rect& a, int l) {
      parts.in(a, l, [&](int q) {
        if (on >= 0) join(on, q);
        on = q;
      });
    });
    if (on < 0) cells[g.node(pts[k].gx, pts[k].gy)].pins.push_back({fresh(), pts[k]});
  }
  // The kept wires in each GCell where something may have to be joined.
  std::map<int, std::vector<std::pair<int, int>>> there;  // GCell: part, wire (or nw + via)
  const auto put = [&](int x, int y, int part, std::size_t k) { there[g.node(x, y)].push_back({part, static_cast<int>(k)}); };
  for (std::size_t k = 0; k < nw; ++k) {
    const auto [x0, y0] = g.grid().bin_of(r.wires[k].a);
    const auto [x1, y1] = g.grid().bin_of(r.wires[k].b);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) put(x, y, parts.of_wire(k), k);
  }
  for (std::size_t k = 0; k < nv; ++k) {
    const auto [x, y] = g.grid().bin_of(r.vias[k].at);
    put(x, y, parts.of_via(k), nw + k);
  }
  for (const auto& [n, v] : there)
    if (std::any_of(v.begin(), v.end(), [&](const auto& q) { return q.first != v[0].first; })) cells[n];

  // The place on a piece in GCell n that is nearest to `to`, on a track of
  // the next layer across if there is one: a via fits there.
  const auto place_on = [&](int n, int part, Point to) {
    const int x = g.node_x(n), y = g.node_y(n);
    const Rect c = g.grid().bin_rect(x, y);
    RoutePin best{to, 0, x, y};
    Dbu best_d = std::numeric_limits<Dbu>::max();
    const auto offer = [&](Point p, int l, Dbu more) {
      const Dbu q = std::abs(p.x - to.x) + std::abs(p.y - to.y) + more;
      if (q < best_d || (q == best_d && l > best.layer)) best_d = q, best.at = p, best.layer = l;
    };
    const Dbu low = g.grid().bin_width();  // rather not on short wires below the routing layers
    for (const auto& [q, k] : there[n]) {
      if (find(q) != find(part)) continue;
      if (static_cast<std::size_t>(k) >= nw) {
        const ViaShape& v = r.vias[static_cast<std::size_t>(k) - nw];
        offer(v.at, v.to, v.to < s.tracks.jog ? low : 0);
        continue;
      }
      const WireSegment& w = r.wires[static_cast<std::size_t>(k)];
      const bool h = w.a.y == w.b.y;
      const Dbu a = h ? std::max(w.a.x, c.xlo) : std::max(w.a.y, c.ylo), b = h ? std::min(w.b.x, c.xhi - 1) : std::min(w.b.y, c.yhi - 1);
      if (a > b) continue;
      Dbu at = std::clamp(h ? to.x : to.y, a, b);
      const TrackMap::Crossing cross = s.tracks.crossing_layers(w.layer);
      if (const Dbu t = s.tracks.axis(!h, h ? cross.x : cross.y).nearest_in(at, a, b); t >= a && t <= b) at = t;
      offer(h ? Point{at, w.a.y} : Point{w.a.x, at}, w.layer, w.layer < s.tracks.jog ? low : 0);
    }
    return best;
  };

  thread_local LocalRoute part;
  std::vector<RoutePin> ends, local;
  const auto take = [&] {
    r.wires.insert(r.wires.end(), part.wires.begin(), part.wires.end());
    r.vias.insert(r.vias.end(), part.vias.begin(), part.vias.end());
  };
  // First where free edges are: they end at pins and at kept wires.
  std::vector<int> all;
  for (const bool trees : {true, false})
    for (auto& [n, c] : cells) {
      if ((c.tree >= 0) != trees) continue;
      const Rect box = g.grid().bin_rect(g.node_x(n), g.node_y(n));
      Point to = box.center();
      if (!c.pins.empty()) {
        to = c.pins[0].second.at;
      } else if (trees) {  // toward the side the route comes from
        if ((c.sides & 3) == 1) to.x = box.xlo;
        if ((c.sides & 3) == 2) to.x = box.xhi - 1;
        if ((c.sides & 12) == 4) to.y = box.ylo;
        if ((c.sides & 12) == 8) to.y = box.yhi - 1;
      }
      all.clear();
      if (const auto it = there.find(n); it != there.end())
        for (const auto& [q, k] : it->second)
          if (std::find(all.begin(), all.end(), q) == all.end()) all.push_back(q);
      local.clear();
      int with = c.tree;
      for (const auto& [id, p] : c.pins) {
        local.push_back(p);
        if (with < 0) with = id;
        else join(with, id);
      }
      for (int q : all) {
        if (with >= 0 && find(q) == find(with)) continue;
        const RoutePin p = place_on(n, q, local.empty() || trees ? to : local[0].at);
        local.push_back(p);
        if (with < 0) with = q;
        else join(with, q);
      }
      if (trees) {
        ends.insert(ends.end(), local.begin(), local.end());
      } else if (local.size() > 1) {
        route_local(s.tracks, s.direct, local, part);
        take();
      }
    }
  if (E.empty()) return;
  std::vector<GcellRun> runs;
  std::vector<std::size_t> hs, vs;
  for_each_run(g, E, L, hs, vs, [&](int a, int b, int l) {
    const bool h = g.node_y(a) == g.node_y(b);
    if (l == kNoLayer) l = h ? s.tracks.hl : s.tracks.vl;
    if (h) runs.push_back({true, g.node_y(a), g.node_x(a), g.node_x(b), l});
    else runs.push_back({false, g.node_x(a), g.node_y(a), g.node_y(b), l});
  });
  route_pins(g.grid(), s.tracks, runs, ends, s.direct, static_cast<std::uint32_t>(net), part);
  take();
}

/// The real wires and vias of a net: its route with every wire on a track
/// inside its GCells and all pins connected; inside one GCell, a tree on the
/// pins. If pins left their GCells since it was routed: the same route, with
/// only the pins it still reaches. Wires without a layer get the lowest of
/// their direction.
/// The reference is valid until the thread's next call.
const LocalRoute& real_route(const Design& d, const GlobalRouter::State& s, Id net) {
  thread_local LocalRoute r;
  thread_local std::vector<RoutePin> pts;
  thread_local std::vector<int> nodes;
  thread_local std::vector<GcellRun> runs;
  thread_local std::vector<std::size_t> hs, vs;
  const std::size_t i = static_cast<std::size_t>(net);
  const RouteGraph& g = s.g;
  r.wires.clear();
  r.vias.clear();
  if (!net_live(d, net)) return r;
  if (const std::uint8_t h = s.hold_of(net); h != 0) {
    stored_route(s, net, (h & kWhole) == 0, r);
    if ((h & kWhole) == 0 && s.routed && s.key[i] != 0) join_stored(d, s, net, r);
    return r;
  }
  if (d.net_pins(net).size() < 2) return r;
  const int hl = s.tracks.hl, vl = s.tracks.vl;
  pin_nodes(s, d, net, nodes);
  if (s.edges[i].empty() && (nodes.size() != 1 || pin_key(nodes) != s.key[i])) return r;
  route_pins_of(d, g.grid(), s.tracks, g.stack().source == "lef", net, pts);
  if (s.edges[i].empty()) {
    route_local(s.tracks, s.direct, pts, r);
    return r;
  }
  runs.clear();
  for_each_run(g, s.edges[i], s.layers[i], hs, vs, [&](int a, int b, int l) {
    const bool h = g.node_y(a) == g.node_y(b);
    if (l == kNoLayer) l = h ? hl : vl;
    if (h) runs.push_back({true, g.node_y(a), g.node_x(a), g.node_x(b), l});
    else runs.push_back({false, g.node_x(a), g.node_y(a), g.node_y(b), l});
  });
  route_pins(g.grid(), s.tracks, runs, pts, s.direct, static_cast<std::uint32_t>(net), r);
  return r;
}

/// A wire or via with coordinates from `o`.
WireShape shape_of(const WireSegment& w, Point o) {
  const bool vertical = w.a.x == w.b.x;
  return {static_cast<std::int32_t>(w.a.x - o.x), static_cast<std::int32_t>(w.a.y - o.y),
          static_cast<std::int32_t>(vertical ? w.b.y - w.a.y : w.b.x - w.a.x), static_cast<std::uint8_t>(w.layer), vertical};
}
ViaStack shape_of(const ViaShape& v, Point o) {
  return {static_cast<std::int32_t>(v.at.x - o.x), static_cast<std::int32_t>(v.at.y - o.y), v.from, v.to, v.type};
}
LayerDirections directions(const LayerStack& stack) {
  LayerDirections v;
  for (std::size_t l = 0; l < stack.layers.size(); ++l) v[l] = stack.layers[l].dir == LayerDir::Vertical;
  return v;
}

/// Sets what a net inside one GCell takes from the capacities there.
void add_local(GlobalRouter::State& s, const LocalWires& w, int sign) {
  if (w.node < 0) return;
  s.local_h[static_cast<std::size_t>(w.node)] += sign * static_cast<std::int64_t>(w.h);
  s.local_v[static_cast<std::size_t>(w.node)] += sign * static_cast<std::int64_t>(w.v);
}
void take_local(GlobalRouter::State& s, int node) {
  const RouteGraph& g = s.g;
  const auto n = static_cast<std::size_t>(node);
  if (!g.h_layers().empty()) s.g.set_taken(g.h_layers().front(), node, static_cast<float>(static_cast<double>(s.local_h[n]) / static_cast<double>(g.grid().bin_width())));
  if (!g.v_layers().empty()) s.g.set_taken(g.v_layers().front(), node, static_cast<float>(static_cast<double>(s.local_v[n]) / static_cast<double>(g.grid().bin_height())));
}
void set_local(GlobalRouter::State& s, Id net, const LocalWires& w) {
  if (s.local_h.empty()) return;
  LocalWires& old = s.local[static_cast<std::size_t>(net)];
  if (old == w) return;
  add_local(s, old, -1);
  add_local(s, w, 1);
  RouteGraph& g = s.g;
  for (int n : {old.node, w.node}) {
    if (n < 0) continue;
    take_local(s, n);
    const int x = g.node_x(n), y = g.node_y(n);
    if (x > 0) g.refresh_capacity(g.h_edge(x - 1, y));
    if (x + 1 < g.nx()) g.refresh_capacity(g.h_edge(x, y));
    if (y > 0) g.refresh_capacity(g.v_edge(x, y - 1));
    if (y + 1 < g.ny()) g.refresh_capacity(g.v_edge(x, y));
  }
  old = w;
}

/// The wires of a net inside GCell `node`, from its real_route(). (A track
/// may lie just outside the GCell.)
LocalWires local_wires(const GlobalRouter::State& s, const LocalRoute& r, Id net, int node) {
  LocalWires w;
  if (!s.edges[static_cast<std::size_t>(net)].empty() || r.wires.empty()) return w;
  w.node = node;
  const int lowest = std::min(s.tracks.hl, s.tracks.vl);
  for (const WireSegment& q : r.wires) {
    if (q.layer < lowest) continue;  // direct pin connections are not counted
    w.h += static_cast<std::uint32_t>(q.b.x - q.a.x);
    w.v += static_cast<std::uint32_t>(q.b.y - q.a.y);
  }
  return w;
}

/// The same for a net whose wires are kept: its pins may be elsewhere now.
LocalWires kept_local_wires(const GlobalRouter::State& s, const LocalRoute& r, Id net) {
  if (s.local_h.empty() || r.wires.empty()) return {};
  const auto [x, y] = s.g.grid().bin_of(r.wires.front().a);
  return local_wires(s, r, net, s.g.node(x, y));
}

/// Wirelength and vias of nets as they are now (no vias without layers).
LocalWires measure_net(GlobalRouter::State& s, const Design& d, Id net) {
  const std::size_t i = static_cast<std::size_t>(net);
  const LocalRoute& r = real_route(d, s, net);
  s.length[i] = static_cast<std::uint64_t>(r.length());
  const auto& L = s.layers[i];
  s.vias[i] = std::find(L.begin(), L.end(), kNoLayer) == L.end() ? r.via_count() : 0;
  // 0, a key no positions have, if the route is for other GCells: update()
  // must still see that.
  thread_local std::vector<int> nodes;
  if ((s.hold_of(net) & kWhole) != 0) return kept_local_wires(s, r, net);  // s.place: what they were made for
  s.place[i] = 0;
  if (!net_live(d, net)) return {};
  pin_nodes(s, d, net, nodes);
  const LocalWires w = s.local_h.empty() || nodes.size() != 1 ? LocalWires{} : local_wires(s, r, net, nodes[0]);
  if (pin_key(nodes) == s.key[i]) s.place[i] = place_key(d, net);
  return w;
}
void measure_nets(GlobalRouter::State& s, const Design& d, std::span<const Id> nets) {
  std::vector<LocalWires> local(s.local_h.empty() ? 0 : nets.size());
  par::parallel_for(0, nets.size(), 64, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t k = lo; k < hi; ++k) {
      const LocalWires w = measure_net(s, d, nets[k]);
      if (!local.empty()) local[k] = w;
    }
  });
  for (std::size_t k = 0; k < local.size(); ++k) set_local(s, nets[k], local[k]);
}
/// Takes the tracks of all nets inside one GCell off the capacities.
void take_all_local(GlobalRouter::State& s, const Design& d) {
  s.local.assign(s.edges.size(), {});
  s.local_h.assign(s.g.num_nodes(), 0);
  s.local_v.assign(s.g.num_nodes(), 0);
  par::parallel_for(0, std::min(s.edges.size(), d.num_nets()), 256, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t n = lo; n < hi; ++n) {
      if (!net_live(d, static_cast<Id>(n))) continue;
      if (s.is_kept(static_cast<Id>(n))) {
        s.local[n] = kept_local_wires(s, real_route(d, s, static_cast<Id>(n)), static_cast<Id>(n));
        continue;
      }
      pin_nodes(s, d, static_cast<Id>(n), pins);
      if (pins.size() == 1) s.local[n] = local_wires(s, real_route(d, s, static_cast<Id>(n)), static_cast<Id>(n), pins[0]);
    }
  });
  for (const LocalWires& w : s.local) add_local(s, w, 1);
  for (std::size_t n = 0; n < s.g.num_nodes(); ++n) take_local(s, static_cast<int>(n));
  par::parallel_for(0, s.g.num_edges(), 1 << 14, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t e = lo; e < hi; ++e) s.g.refresh_capacity(static_cast<std::uint32_t>(e));
  });
}
void measure_all(GlobalRouter::State& s, const Design& d) {
  par::parallel_for(0, std::min(s.edges.size(), d.num_nets()), 256, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t n = lo; n < hi; ++n) measure_net(s, d, static_cast<Id>(n));
  });
}

/// Have the pins of a net moved or changed since its stored wires were made?
bool pins_moved(const Design& d, const GlobalRouter::State& s, Id net) {
  return ((place_key(d, net) ^ s.place[static_cast<std::size_t>(net)]) & ~kRangeBits) != 0;
}

/// Before the route of a net with kept wires changes: from its stored wires to
/// a route on the graph that has the tracks of the kept ones, and what fits to
/// them of the route it had. Nothing to do for other nets.
void free_rest(GlobalRouter::State& s, const Design& d, Id net) {
  if ((s.hold_of(net) & kWhole) == 0 || (s.hold_of(net) & kStays) == 0) return;
  const auto n = static_cast<std::size_t>(net);
  const RouteGraph& g = s.g;
  s.save(net);
  std::vector<int> pins;
  pin_nodes(s, d, net, pins);
  if ((s.hold_of(net) & kFixed) == 0) {
    // Detailed wires: their edges need not be a route from pin to pin.
    rip(s, net);
    s.touch(net);
    s.key[n] = 0;
    s.recompute_box(net, pins);
    if (counts_stacks(g)) set_stacks(s, net, {});
    return;
  }
  const bool current = s.key[n] != 0 && pin_key(pins) == s.key[n];
  const std::vector<std::uint32_t> E = s.edges[n];
  const std::vector<std::uint8_t> L = s.layers[n];
  rip(s, net);
  s.touch(net);
  Held& h = s.held[net] = make_held(s, net);
  pin_nodes(s, d, net, pins);
  // The kept edges and the others without loops, then without loose ends.
  std::unordered_map<int, int> up, deg;
  const auto find = [&](int a) {
    up.try_emplace(a, a);
    while (up[a] != a) a = up[a];
    return a;
  };
  const auto unite = [&](int a, int b) {
    const int x = find(a), y = find(b);
    if (x != y) up[x] = y;
    return x != y;
  };
  for (std::uint32_t e : h.edges) unite(g.ends(e).first, g.ends(e).second), deg[g.ends(e).first] += 2, deg[g.ends(e).second] += 2;
  for (const auto& [a, b] : h.links) unite(a, b);
  for (int p : pins) deg[p] += 2;
  std::vector<std::size_t> left;
  for (std::size_t k = 0; k < E.size(); ++k)
    if (!h.has(E[k]) && unite(g.ends(E[k]).first, g.ends(E[k]).second)) left.push_back(k), ++deg[g.ends(E[k]).first], ++deg[g.ends(E[k]).second];
  for (bool again = true; again;) {
    again = std::erase_if(left, [&](std::size_t k) {
              const auto [a, b] = g.ends(E[k]);
              if (deg[a] > 1 && deg[b] > 1) return false;
              --deg[a], --deg[b];
              return true;
            }) > 0;
  }
  std::vector<std::uint32_t> es;
  std::vector<std::uint8_t> ls;
  for (std::size_t a = 0, b = 0; a < h.edges.size() || b < left.size();) {
    if (b == left.size() || (a < h.edges.size() && h.edges[a] < E[left[b]])) es.push_back(h.edges[a]), ls.push_back(h.layers[a++]);
    else es.push_back(E[left[b]]), ls.push_back(L[left[b++]]);
  }
  add(s, net, es, ls.data());
  const bool joined = std::all_of(pins.begin(), pins.end(), [&](int p) { return find(p) == find(pins[0]); });
  s.key[n] = current && joined ? pin_key(pins) : 0;
  s.recompute_box(net, pins);
  if (counts_stacks(g)) {
    std::vector<std::uint32_t> v;
    if (std::find(ls.begin(), ls.end(), kNoLayer) == ls.end()) net_stacks(g, scratch(g), pins, pin_masks(s, d, net, pins), es, ls, v);
    set_stacks(s, net, std::move(v));
  }
}

/// Counts the kept wires on their layers, after State::clear_layer_use().
void count_kept_layers(GlobalRouter::State& s) {
  if (!s.stored) return;
  for (const StoredWires::Net& q : s.stored->nets()) {
    const auto n = static_cast<std::size_t>(q.net);
    if (s.is_kept(q.net))
      for (std::size_t i = 0; i < s.edges[n].size(); ++i) s.count_layer(q.net, s.layers[n][i], s.edges[n][i], 1);
    else if (const Held* const h = s.held_of(q.net))
      for (std::size_t i = 0; i < h->edges.size(); ++i) s.count_layer(q.net, h->layers[i], h->edges[i], 1);
  }
}

/// GCell routes of nets with nothing but kept wires, while the graph is made again.
struct KeptRoutes {
  BinGrid grid;
  std::vector<int> h, v;  // layers
  struct Route {
    std::vector<std::uint32_t> edges;
    std::vector<std::uint8_t> layers;
    std::uint64_t key = 0;
  };
  std::unordered_map<Id, Route> of;
};
KeptRoutes take_kept(GlobalRouter::State& s) {
  KeptRoutes r;
  if (!s.routed || !s.stored) return r;
  r.grid = s.g.grid();
  r.h = s.g.h_layers();
  r.v = s.g.v_layers();
  for (const StoredWires::Net& k : s.stored->nets()) {
    const auto n = static_cast<std::size_t>(k.net);
    if (s.is_kept(k.net)) r.of.emplace(k.net, KeptRoutes::Route{std::move(s.edges[n]), std::move(s.layers[n]), s.key[n]});
  }
  return r;
}

/// On a new graph: the kept wires, with the tracks they take. Each takes one of
/// its layer at every GCell border it crosses; nets with nothing but kept
/// wires that still reach their pins have the route of `old` if the GCells are
/// the same. Of all other wires nothing is stored any more.
void place_kept(GlobalRouter::State& s, const Design& d, KeptRoutes old, bool quick) {
  const std::size_t nn = s.edges.size();
  s.held.clear();
  if (!s.stored) {
    s.hold.clear();
    return;
  }
  s.hold.resize(nn, 0);
  std::vector<Id> nets;
  for (const StoredWires::Net& q : s.stored->nets())
    if (net_live(d, q.net) && (s.hold_of(q.net) & kStays) != 0) nets.push_back(q.net);
  std::vector<std::uint8_t> hold(nn, 0);
  const RouteGraph& g = s.g;
  const bool same = !old.of.empty() && old.grid.nx() == g.nx() && old.grid.ny() == g.ny() && old.grid.region() == g.grid().region() &&
                    old.h == g.h_layers() && old.v == g.v_layers();
  std::vector<Held> held(nets.size());
  par::parallel_for(0, nets.size(), 256, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t k = lo; k < hi; ++k) {
      const Id net = nets[k];
      const auto n = static_cast<std::size_t>(net);
      s.place[n] = s.stored->nets()[s.stored->find(net)].place;
      const bool moved = pins_moved(d, s, net), whole = s.is_kept(net) && (!moved || all_joined(d, s, net));
      const std::uint8_t fixed = s.hold_of(net) & kFixed;
      hold[n] = whole ? kStored | fixed | kWhole | kAll : fixed != 0 ? kStored | kFixed : 0;
      if (hold[n] == 0) {  // detailed wires that do not reach its pins any more
        s.place[n] = 0;
        continue;
      }
      if (whole && moved) s.place[n] = place_key(d, net);
      const auto was = whole && same ? old.of.find(net) : old.of.end();
      if (was != old.of.end()) {
        s.edges[n] = std::move(was->second.edges);
        s.layers[n] = std::move(was->second.layers);
        s.key[n] = moved ? 0 : was->second.key;
      } else {
        held[k] = make_held(s, net, whole);
        s.edges[n] = held[k].edges;
        s.layers[n] = held[k].layers;
      }
      if (!whole) {
        s.place[n] = 0;
        continue;  // its key and box: with those of the nets without kept wires
      }
      pin_nodes(s, d, net, pins);
      // These edges need not join its pins: once it is free it gets a new route.
      if (was == old.of.end()) s.key[n] = !s.edges[n].empty() || pins.size() != 1 || moved ? 0 : pin_key(pins);
      s.recompute_box(net, pins);
    }
  });
  s.loosened = s.loosened || hold != s.hold;
  s.hold = std::move(hold);
  if (!quick) s.tidy();  // `quick`: gone soon, not worth a copy
  for (std::size_t k = 0; k < nets.size(); ++k)
    if ((s.hold_of(nets[k]) & (kFixed | kWhole)) == kFixed) s.held.emplace(nets[k], std::move(held[k]));
  std::erase_if(nets, [&](Id n) { return s.hold_of(n) == 0; });
  if (nets.empty()) return;
  std::vector<int> pins;
  std::vector<std::uint32_t> v;
  const bool stacked = counts_stacks(g);
  for (Id net : nets) {
    const auto n = static_cast<std::size_t>(net);
    for (std::size_t i = 0; i < s.edges[n].size(); ++i) {
      s.count(net, s.edges[n][i], 1);
      s.count_layer(net, s.layers[n][i], s.edges[n][i], 1);
    }
    if (!stacked) continue;
    pin_nodes(s, d, net, pins);
    net_stacks(g, scratch(g), pins, pin_masks(s, d, net, pins), s.edges[n], s.layers[n], v);
    set_stacks(s, net, v);
  }
  measure_nets(s, d, nets);
}

/// Before a route or an update: whether detailed wires stay, as the option says now.
void settle_detailed(GlobalRouter::State& s, bool keep) {
  if (s.keep_detailed == keep) return;
  s.keep_detailed = keep;
  if (!s.stored) return;
  const auto all = s.stored->nets();
  par::parallel_for(0, all.size(), 1024, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t i = lo; i < hi; ++i) {
      std::uint8_t& h = s.hold[static_cast<std::size_t>(all[i].net)];
      if ((h & kWhole) == 0 || all[i].place == 0) continue;
      const bool stays = keep ? s.all_detailed(i) : s.stored->all_of(i, wire_kept);
      h = static_cast<std::uint8_t>(stays ? h | kAll : h & ~kAll);
    }
  });
}

/// Which nets come first on their layers, and what they use. From scratch.
void set_groups(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const std::function<double(Id)>& slack) {
  Priority& p = s.prio;
  p = {};
  p.mode = o.layer_group_priority;
  p.timing = o.timing;
  const std::size_t nn = std::min(s.edges.size(), d.num_nets());
  std::vector<float> late;  // slack of nets that fail and leave their GCell; else 0
  if (o.timing && slack) {
    late.assign(nn, 0.0f);
    par::parallel_for(0, nn, 1024, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t n = lo; n < hi; ++n) {
        if (d.nets()[n].removed || d.net_pins(static_cast<Id>(n)).size() < 2) continue;
        GBox b;
        for (Id q : d.net_pins(static_cast<Id>(n))) {
          const auto [x, y] = s.g.grid().bin_of(pin_location(d, q));
          b.add(x, y);
        }
        if (b.area() > 1) late[n] = static_cast<float>(std::min(0.0, slack(static_cast<Id>(n))));
      }
    });
    std::vector<float> all;
    for (float x : late)
      if (x < 0.0f) all.push_back(x);
    const auto most = static_cast<std::size_t>(o.timing_share * static_cast<double>(nn));
    if (!all.empty() && most > 0) {
      if (all.size() > most) std::nth_element(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(most - 1), all.end());
      p.critical = all.size() > most ? all[most - 1] : *std::max_element(all.begin(), all.end());
    }
  }
  for (std::size_t n = 0; n < nn; ++n) {
    const Net& x = d.nets()[n];
    const bool ranged = x.has_layers() && p.mode != LayerGroupPriority::Off;
    if (x.removed || (!ranged && (late.empty() || x.has_layers() || late[n] >= 0.0f || late[n] > p.critical))) continue;
    if (p.of.empty()) p.of.assign(s.edges.size(), 0);
    p.of[n] = p.find_or_add(s.g, layer_range(d, static_cast<Id>(n)));
    if (p.of[n] == 0) continue;
    for (std::size_t k = 0; k < s.edges[n].size(); ++k) {
      ++p.groups[p.of[n] - 1u].use[s.edges[n][k]];
      if (s.layers[n][k] != kNoLayer) ++p.layer_use[s.layers[n][k]][s.edges[n][k]];
    }
  }
}
/// The same for a net whose range may have changed.
void set_group(GlobalRouter::State& s, const Design& d, Id net, const std::function<double(Id)>& slack) {
  Priority& p = s.prio;
  if (p.mode == LayerGroupPriority::Off && !p.timing) return;
  const auto n = static_cast<std::size_t>(net);
  const bool ranged = d.nets()[n].has_layers();
  const bool has = net_live(d, net) && (ranged ? p.mode != LayerGroupPriority::Off : slack && slack(net) <= p.critical);
  if (!has && p.group(net) < 0) return;
  if (p.of.empty()) p.of.assign(s.edges.size(), 0);
  const std::uint8_t k = has ? p.find_or_add(s.g, layer_range(d, net)) : std::uint8_t{0};
  if (k == p.of[n]) return;
  s.save(net);
  const auto all = [&](int by) {
    if (p.of[n] == 0) return;
    for (std::size_t i = 0; i < s.edges[n].size(); ++i) {
      p.groups[p.of[n] - 1u].use[s.edges[n][i]] += by;
      if (s.layers[n][i] != kNoLayer) p.layer_use[s.layers[n][i]][s.edges[n][i]] += by;
    }
  };
  all(-1);
  p.of[n] = k;
  all(1);
}

/// What a sink with this slack is worth, 0 to 1. `per_um`: ps that a um more costs it.
double criticality(const GlobalRouterOptions& o, double slack, double per_um, double um_per_gcell, double worst) {
  const double at0 = o.timing_at_zero;
  if (slack >= 0.0) return at0 * std::max(0.0, 1.0 - slack / std::max(1e-9, per_um * um_per_gcell * o.timing_reach));
  return at0 + (1.0 - at0) * std::min(1.0, worst < 0.0 ? slack / worst : 0.0);
}
/// NetCrit of a net, null if no sink is critical.
std::shared_ptr<const NetCrit> make_crit(const GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, Id net, const NetTiming& t) {
  if (t.driver == kInvalidId || t.sinks.empty()) return nullptr;
  const auto node = [&](Id p) {
    const auto [x, y] = s.g.grid().bin_of(pin_location(d, p));
    return s.g.node(x, y);
  };
  const double um = static_cast<double>(s.g.grid().bin_width() + s.g.grid().bin_height()) / 2.0 / std::max(1.0, d.dbu_per_micron());
  NetCrit q;
  q.driver = node(t.driver);
  bool leaves = false;
  double most = 0.0;
  for (const auto& x : t.sinks) {
    const double per_um = t.load_ps + x.path_ps;
    if (!(x.slack < std::numeric_limits<double>::infinity()) || per_um <= 0.0) continue;
    const double c = o.timing_balance * criticality(o, x.slack, per_um, um, s.worst_slack);
    if (c < 0.01) continue;
    const int n = node(x.pin);
    leaves = leaves || n != q.driver;
    most = std::max(most, c * t.load_ps / per_um);
    q.way.push_back({n, static_cast<float>(c * x.path_ps / per_um)});
  }
  if (q.way.empty() || (!leaves && s.g.num_nodes() > 0 && d.net_pins(net).size() < 3)) return nullptr;
  std::sort(q.way.begin(), q.way.end());
  std::size_t w = 0;
  for (std::size_t i = 0; i < q.way.size(); ++i) {  // the largest of each GCell
    if (i + 1 < q.way.size() && q.way[i + 1].first == q.way[i].first) continue;
    q.way[w++] = q.way[i];
    q.top = std::max(q.top, q.way[i].second);
  }
  q.way.resize(w);
  q.load = static_cast<float>(most);
  q.load_off = static_cast<float>(t.load_off);
  q.way_off = static_cast<float>(t.path_off);
  return std::make_shared<const NetCrit>(std::move(q));
}
/// The criticality of all nets.
void set_crit(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const NetTimings& timing) {
  s.crit.clear();
  s.worst_slack = 0.0;
  if (!timing) return;
  const std::size_t nn = std::min(s.edges.size(), d.num_nets());
  std::vector<double> worst(par::block_count(nn, 1024), 0.0);
  const std::size_t bs = worst.empty() ? 0 : (nn + worst.size() - 1) / worst.size();
  std::vector<NetTiming> all(nn);
  std::vector<std::uint8_t> has(nn, 0);
  par::parallel_for_each(0, worst.size(), [&](std::size_t b) {
    for (std::size_t n = b * bs; n < std::min(nn, (b + 1) * bs); ++n) {
      if (!net_live(d, static_cast<Id>(n)) || d.net_pins(static_cast<Id>(n)).size() < 2 || !timing(static_cast<Id>(n), all[n])) continue;
      has[n] = 1;
      for (const auto& x : all[n].sinks) worst[b] = std::min(worst[b], x.slack);
    }
  });
  for (double x : worst) s.worst_slack = std::min(s.worst_slack, x);
  s.crit.resize(s.edges.size());
  par::parallel_for(0, nn, 1024, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t n = lo; n < hi; ++n)
      if (has[n]) s.crit[n] = make_crit(s, d, o, static_cast<Id>(n), all[n]);
  });
}

/// The net is one like the others from now on.
void leave_group(GlobalRouter::State& s, Id net) {
  const auto n = static_cast<std::size_t>(net);
  const int k = s.prio.group(net);
  if (k < 0) return;
  for (std::size_t i = 0; i < s.edges[n].size(); ++i) {
    --s.prio.groups[static_cast<std::size_t>(k)].use[s.edges[n][i]];
    if (s.layers[n][i] != kNoLayer) --s.prio.layer_use[s.layers[n][i]][s.edges[n][i]];
  }
  s.prio.of[n] = 0;
}

/// Puts saved routes back.
void restore(GlobalRouter::State& s, const std::vector<Saved>& saved) {
  for (auto it = saved.rbegin(); it != saved.rend(); ++it) {
    rip(s, it->net);
    if (!s.prio.of.empty()) s.prio.of[static_cast<std::size_t>(it->net)] = it->group;
    if (!s.crit.empty()) s.crit[static_cast<std::size_t>(it->net)] = it->crit;
    add(s, it->net, it->edges, it->layers.data());
    const std::size_t i = static_cast<std::size_t>(it->net);
    s.key[i] = it->key;
    s.box[i] = it->box;
    s.vias[i] = it->vias;
    s.place[i] = it->place;
    s.length[i] = it->length;
    set_local(s, it->net, it->local);
    set_stacks(s, it->net, it->stacks);
    s.set_hold(it->net, it->hold);
  }
}

}  // namespace

// ============================================================================
// GlobalRouter
// ============================================================================

GlobalRouter::GlobalRouter(GlobalRouterOptions opts) : opts_(opts), st_(std::make_unique<State>()) {}
GlobalRouter::~GlobalRouter() = default;
GlobalRouter::GlobalRouter(const GlobalRouter& o) : opts_(o.opts_), st_(std::make_unique<State>(*o.st_)) {}
GlobalRouter& GlobalRouter::operator=(const GlobalRouter& o) {
  if (this != &o) {
    opts_ = o.opts_;
    st_ = std::make_unique<State>(*o.st_);
  }
  return *this;
}
GlobalRouter::GlobalRouter(GlobalRouter&&) noexcept = default;
GlobalRouter& GlobalRouter::operator=(GlobalRouter&&) noexcept = default;

namespace {
RouteUsageOptions usage_options(const GlobalRouterOptions& o, const BinGrid& g) {
  RouteUsageOptions u;
  u.grid_x = g.nx();
  u.grid_y = g.ny();
  u.bottom_routing_layer = o.bottom_routing_layer;
  u.top_routing_layer = o.top_routing_layer;
  u.macro_blocked_layers = o.macro_blocked_layers;
  u.pg_reserve = o.pg_reserve;
  u.pg_mar_factor = o.pg_mar_factor;
  u.routing_blockages = o.routing_blockages;
  u.stacked_via_tracks = o.stacked_via_tracks;
  return u;
}

/// How far apart directly joined pins may be, in DBU; 0 = no such wires.
double direct_reach(const Design& d, const GlobalRouterOptions& o, const BinGrid& g) {
  if (!d.route_grid().empty()) return 0.0;
  if (o.direct_pin_connection_length > 0) return o.direct_pin_connection_length * (o.direct_pin_connection_in_dbu || d.dbu_per_micron() <= 0 ? 1.0 : d.dbu_per_micron());
  return o.direct_pin_connection_gcells * static_cast<double>(std::min(g.bin_width(), g.bin_height()));
}

/// Says which setting makes the GCell grid if several are given.
void warn_grid_options(const Design& d, const GlobalRouterOptions& o, const BinGrid& g) {
  if (o.gcell_tracks <= 0.0) return;
  const bool both = o.grid_x > 0 && o.grid_y > 0;
  if (!d.route_grid().empty())
    HLOG_WARN(log_grt, "gr.user.gcell_tracks is ignored: the design's route file has its own GCell grid");
  else if (o.grid_x > 0 || o.grid_y > 0)
    HLOG_WARN(log_grt, "gr.user.gcell_tracks is ignored{}: gr.user.grid_x and grid_y set the GCell grid", both ? "" : " in one direction");
  else if (o.gcell_rows != GlobalRouterOptions{}.gcell_rows)
    HLOG_WARN(log_grt, "both gr.user.gcell_tracks and gr.user.gcell_rows are set: the GCells are {:.6g} tracks of {}, gcell_rows is ignored",
              o.gcell_tracks, o.gcell_layer);
  if (d.route_grid().empty() && !both && std::max(g.nx(), g.ny()) >= o.max_grid)
    HLOG_WARN(log_grt, "the GCells are larger than {:.6g} tracks of {}: gr.debug.max_grid allows {} per side", o.gcell_tracks, o.gcell_layer, o.max_grid);
}
}  // namespace

BinGrid GlobalRouter::gcell_grid(const Design& design) const {
  if (!design.route_grid().empty()) return route_gcell_grid(design, {});
  const Rect& die = design.die();
  if (opts_.grid_x > 0 && opts_.grid_y > 0) return BinGrid(die, opts_.grid_x, opts_.grid_y);
  const double w = static_cast<double>(std::max<Dbu>(1, die.width()));
  const double h = static_cast<double>(std::max<Dbu>(1, die.height()));
  double side = design.row_height() > 0 ? opts_.gcell_rows * static_cast<double>(design.row_height())
                                        : std::max(w, h) / 64.0;
  if (opts_.gcell_tracks > 0.0) {
    // Rounded up, and as many GCells as fit: none has fewer tracks.
    const LayerStack st = layer_stack_for(design, usage_options(opts_, {}));
    const int l = layer_index(st, opts_.gcell_layer);
    if (l < 0) {
      std::string names;
      for (const LayerInfo& i : st.layers) names += (names.empty() ? "" : ", ") + i.name;
      throw std::runtime_error("gr.user.gcell_tracks: no routing layer '" + opts_.gcell_layer + "' in this design (" + names + ")");
    }
    side = std::max(1.0, std::ceil(opts_.gcell_tracks * st.layers[static_cast<std::size_t>(l)].pitch - 1e-6));
    auto fit = [&](double len) { return static_cast<int>(std::clamp<double>(std::floor(len / side), 1, std::max(1, opts_.max_grid))); };
    return BinGrid(die, opts_.grid_x > 0 ? opts_.grid_x : fit(w), opts_.grid_y > 0 ? opts_.grid_y : fit(h));
  }
  side = std::max(side, 1.0);
  // At least 16 GCells per side on small dies (but none below one row).
  const double row = design.row_height() > 0 ? static_cast<double>(design.row_height()) : 1.0;
  auto n = [&](double len) {
    const double lo = std::min(16.0, std::max(1.0, std::floor(len / row)));
    return static_cast<int>(std::clamp<double>(std::round(len / side), lo, std::max(1, opts_.max_grid)));
  };
  return BinGrid(die, opts_.grid_x > 0 ? opts_.grid_x : n(w), opts_.grid_y > 0 ? opts_.grid_y : n(h));
}

namespace {
std::uint64_t macro_key(const Design& d) {
  std::uint64_t h = 0x6d61;
  for (const Cell& c : d.cells())
    if (c.is_macro && !c.removed) {
      const Rect b = c.bbox();
      h = mix(mix(mix(mix(h, static_cast<std::uint64_t>(b.xlo)), static_cast<std::uint64_t>(b.ylo)),
                  static_cast<std::uint64_t>(b.xhi)),
              static_cast<std::uint64_t>(b.yhi));
      h = mix(h, static_cast<std::uint64_t>(c.orient));
    }
  return h;
}

/// Key of where the other cells are that have metal on routing layers: pads,
/// and standard cells with more than the pin layer. 0 if there are none.
std::uint64_t obs_key(const Design& d, const LayerStack& st) {
  const MasterShapes* const ms = st.source == "lef" ? d.master_shapes().get() : nullptr;
  if (!ms) return 0;
  std::vector<std::uint8_t> blocks(ms->masters.size(), 0);
  bool any = false;
  for (std::size_t m = 0; m < blocks.size(); ++m)
    for (std::uint32_t k = ms->masters[m].begin; k < ms->masters[m].end; ++k)
      if (st.layers[static_cast<std::size_t>(ms->shapes[k].layer)].routable) blocks[m] = 1, any = true;
  if (!any) return 0;
  const auto master = d.cell_master_ids();
  return par::parallel_reduce(
      0, std::min(master.size(), d.num_cells()), 1 << 14, std::uint64_t{0},
      [&](std::size_t lo, std::size_t hi) {
        std::uint64_t sum = 0;
        for (std::size_t i = lo; i < hi; ++i) {
          const Cell& c = d.cells()[i];
          if (c.is_macro || c.removed || master[i] < 0 || static_cast<std::size_t>(master[i]) >= blocks.size() || !blocks[static_cast<std::size_t>(master[i])]) continue;
          const Rect b = c.bbox();
          sum += mix(mix(mix(mix(0x6f6273, i), static_cast<std::uint64_t>(b.xlo)), static_cast<std::uint64_t>(b.ylo)), static_cast<std::uint64_t>(c.orient));
        }
        return sum;
      },
      [](std::uint64_t a, std::uint64_t b) { return a + b; });
}
}  // namespace

CongestionMap GlobalRouter::make_map(const Design& design) const {
  const BinGrid g = gcell_grid(design);
  if (opts_.capacity_per_gcell > 0.0) {
    CongestionMap map(g.region(), g.nx(), g.ny(), opts_.capacity_per_gcell);
    apply_macro_blockages(design, map, opts_.macro_blockage);
    return map;
  }
  // Tracks: the sum over all routable layers of the GCell's capacity.
  const RouteUsageOptions uo = usage_options(opts_, g);
  const LayerStack st = layer_stack_for(design, uo);
  const auto cap = layer_capacity(design, st, g, uo);
  CongestionMap map(g.region(), g.nx(), g.ny(), 0.0);
  for (int iy = 0; iy < g.ny(); ++iy)
    for (int ix = 0; ix < g.nx(); ++ix) {
      double c = 0.0;
      for (const auto& l : cap) c += l.empty() ? 0.0 : l[g.index(ix, iy)];
      map.set_capacity(ix, iy, c);
    }
  return map;
}

std::shared_ptr<const KeptTracks> GlobalRouter::kept_tracks(const Design& design, const BinGrid& grid) const {
  const std::shared_ptr<const StoredWires> wires = st_->tidied();
  if (!wires) return nullptr;
  const LayerStack stack = layer_stack_for(design, usage_options(opts_, grid));
  std::vector<bool> routable;
  for (const LayerInfo& l : stack.layers) routable.push_back(l.routable);
  State::KeptCache& c = st_->kept_cache;
  const std::lock_guard g(c.lock);
  if (!c.tracks || c.wires != wires || c.routable != routable || c.tracks->grid().nx() != grid.nx() || c.tracks->grid().ny() != grid.ny() || c.tracks->grid().region() != grid.region()) {
    const auto t0 = Clock::now();
    c.tracks = nullptr;
    c.tracks = std::make_shared<const KeptTracks>(design, *wires, stack, grid);
    c.wires = wires;
    c.routable = routable;
    HLOG_VERBOSE(log_grt, "tracks of fixed wires: {:.1f} MB, {:.3f} s", static_cast<double>(c.tracks->memory_bytes()) / 1e6, since(t0));
  }
  return c.tracks->empty() ? nullptr : c.tracks;
}

void GlobalRouter::estimate_congestion(const Design& design, CongestionMap& map) const {
  const auto kept = kept_tracks(design, map.grid());
  if (kept) {
    const RudyNets other = kept->still_needed(design);
    estimate_rudy(design, map, &other);
  } else {
    estimate_rudy(design, map);
  }
  if (opts_.capacity_per_gcell > 0.0) {
    if (kept) kept->add_to(map, false);
    return;
  }
  // RUDY deposits wire length; a GCell's tracks are used by length / GCell
  // side (half the wire taken as horizontal, half vertical).
  const double bw = static_cast<double>(map.grid().bin_width()), bh = static_cast<double>(map.grid().bin_height());
  map.scale_demand(0.5 * (1.0 / bw + 1.0 / bh));
  if (kept) kept->add_to(map, true);
}

RouteGraph GlobalRouter::empty_graph(const Design& design, bool via_room) const {
  const BinGrid grid = gcell_grid(design);
  RouteUsageOptions u = usage_options(opts_, grid);
  u.via_room = via_room;
  return RouteGraph(design, grid, u);
}

DenseSpots GlobalRouter::dense_spots(const Design& design, const DenseSpotOptions& o) const {
  RouteGraph g = empty_graph(design, o.vias);
  const BinGrid& grid = g.grid();
  const auto kept = kept_tracks(design, grid);
  if (kept) kept->take_from(g);
  const ShortWires direct(design, g.stack(), TrackMap(design, g.stack(), g.h_layers(), g.v_layers()), direct_reach(design, opts_, grid));
  if (o.drop || (!direct.on() && !kept)) return find_dense_spots(design, g, o);
  DenseSpotOptions with = o;
  with.drop = [&](Id net, std::vector<int>& nodes) {
    if (kept && kept->has(net)) {
      if (kept->crosses(net)) return nodes.clear();
      nodes.push_back(kept->nodes(net).front());  // all its kept wires are in this one
      std::sort(nodes.begin(), nodes.end());
      nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());
      return;
    }
    if (direct.on()) direct.drop(design, grid, net, nodes);
  };
  return find_dense_spots(design, g, with);
}

// ---------------------------------------------------------------------------
// Rip-up and reroute
// ---------------------------------------------------------------------------

namespace {

struct Scope {
  Region window;        // overflow counted on edges inside
  Region fence;         // nets change only inside
  bool all_nets = true; // else nets whose box overlaps the window's box
  bool la = false;      // assign layers inline
  enum { All, GroupsOnly, OthersOnly } who = All;  // nets that may change: with priority on their layers, or not
  bool measure = false; // keep real lengths and vias current (else the caller does)
  int iterations = 0;
  /// With a baseline, only edges that overflow more than it count (the repair
  /// after an incremental reroute fixes the overflow the reroute caused and
  /// leaves older overflow alone).
  const std::vector<float>* base = nullptr;
  /// A repair ends after its first iteration that leaves no more overflow
  /// than this in the window; -1: goes on while there is growth.
  double enough = -1.0;
};

struct NegotiateStats {
  float final_penalty = 0.0f;
  int iterations = 0;
  std::size_t ripped = 0;
  std::size_t given = 0;  // of these, nets of layer groups that made way
  bool cancelled = false;
};

/// The dense spots for the routes and capacities as they are now.
void find_crowds(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o) {
  Crowds& c = s.crowds;
  c.clear();
  if (o.dense_spot_size <= 0) return;
  const RouteGraph& g = s.g;
  DenseSpots f = find_dense_spots(
      g, std::min(s.edges.size(), d.num_nets()),
      [&](Id n, std::vector<int>& out) {
        if (d.net(n).removed) return out.clear();
        pin_nodes(s, d, n, out);
      },
      {.max_size = o.dense_spot_size, .routed = true});
  if (f.spots.empty()) return;
  c.spots = std::move(f.spots);
  c.overflow = f.overflow;
  c.windows = c.spots.size();
  c.begin.assign(g.num_nodes() + 1, 0);
  c.of_edge.assign(g.num_edges(), {Crowds::kNone, Crowds::kNone});
  c.share.assign(g.num_edges(), 0.0f);
  // Most spots lie among larger ones and are the largest at no edge: dropped.
  const std::size_t all = c.spots.size();
  std::vector<std::uint32_t> kept(all, Crowds::kNone);
  for (std::uint32_t i = 0; i < all; ++i) {
    const DenseSpot& w = c.spots[i];
    for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t e, int inner) {
      auto& of = c.of_edge[e][g.ends(e).first == inner ? 0 : 1];
      if (of == Crowds::kNone) {
        of = i;
        kept[i] = 0;
      }
      c.share[e] = std::max(c.share[e], std::clamp(static_cast<float>(w.excess() / (4 * w.size)), 1.0f, Crowds::kMaxShare));
    });
  }
  std::uint32_t m = 0;
  for (std::uint32_t i = 0; i < all; ++i)
    if (kept[i] == 0) {
      c.spots[m] = c.spots[i];
      kept[i] = m++;
    }
  c.spots.resize(m);
  for (auto& of : c.of_edge)
    for (std::uint32_t& k : of)
      if (k != Crowds::kNone) k = kept[k];
  c.settled.assign(m, 0);
  const auto each_node = [&](const DenseSpot& w, auto&& fn) {
    for (int y = w.y; y < w.y + w.size; ++y)
      for (int x = w.x; x < w.x + w.size; ++x) fn(static_cast<std::size_t>(g.node(x, y)));
  };
  for (const DenseSpot& w : c.spots) each_node(w, [&](std::size_t n) { ++c.begin[n + 1]; });
  for (std::size_t n = 0; n < g.num_nodes(); ++n) c.begin[n + 1] += c.begin[n];
  c.in.resize(c.begin.back());
  std::vector<std::uint32_t> pos(c.begin.begin(), c.begin.end() - 1);
  for (std::uint32_t i = 0; i < m; ++i) each_node(c.spots[i], [&](std::size_t n) { c.in[pos[n]++] = i; });
}

/// Which spots have no free track on their border now.
void settle_crowds(GlobalRouter::State& s) {
  Crowds& c = s.crowds;
  const RouteGraph& g = s.g;
  par::parallel_for(0, c.spots.size(), 256, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t i = lo; i < hi; ++i) {
      const DenseSpot& w = c.spots[i];
      double cap = 0.0, free = 0.0;
      for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t e, int) {
        cap += g.cap(e);
        free += std::max(0.0f, g.cap(e) - static_cast<float>(g.use(e)));
      });
      c.settled[i] = w.nets > cap && free <= 1.0;
    }
  });
}

/// Calls f(edge, done) for the border edges of the dense spots that a net with
/// these pin GCells must leave. done: the spot is settled, and the net's route
/// `E` (sorted) crosses its border no more than the once it has to.
template <class F>
void for_each_near(const RouteGraph& g, const Crowds& c, std::span<const int> pins, std::span<const std::uint32_t> E, F&& f) {
  if (pins.size() < 2) return;
  thread_local std::vector<std::uint32_t> ws;
  ws.clear();
  for (int p : pins) ws.insert(ws.end(), c.in.begin() + c.begin[static_cast<std::size_t>(p)], c.in.begin() + c.begin[static_cast<std::size_t>(p) + 1]);
  std::sort(ws.begin(), ws.end());
  for (std::size_t i = 0, j; i < ws.size(); i = j) {
    for (j = i + 1; j < ws.size() && ws[j] == ws[i];) ++j;
    if (j - i == pins.size()) continue;  // all pins inside
    const std::uint32_t k = ws[i];
    const DenseSpot& w = c.spots[k];
    int crossings = 0;
    for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t e, int) { crossings += std::binary_search(E.begin(), E.end(), e); });
    for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t e, int inner) {
      if (c.of_edge[e][g.ends(e).first == inner ? 0 : 1] == k) f(e, c.settled[k] && crossings <= 1);
    });
  }
}

/// Marks them in sc.near (after sc.next_net()): es if done, else es + 1.
/// False if there are none.
bool mark_near(const RouteGraph& g, Scratch& sc, const Crowds& c, std::span<const int> pins, std::span<const std::uint32_t> E) {
  bool any = false;
  for_each_near(g, c, pins, E, [&](std::uint32_t e, bool done) {
    any = true;
    if (done) sc.near[e] = sc.es;
    else if (sc.near[e] != sc.es) sc.near[e] = sc.es + 1;
  });
  return any;
}

/// Does edge e of a net's route `E` (sorted) only do what it must: leave a
/// settled spot with a pin of the net inside, once?
bool must_cross(const RouteGraph& g, const Crowds& c, std::span<const int> pins, std::span<const std::uint32_t> E, std::uint32_t e) {
  for (std::uint32_t k : c.of_edge[e]) {
    if (k == Crowds::kNone || !c.settled[k]) continue;
    const DenseSpot& w = c.spots[k];
    const auto in = std::count_if(pins.begin(), pins.end(), [&](int p) {
      const int x = g.node_x(p) - w.x, y = g.node_y(p) - w.y;
      return x >= 0 && x < w.size && y >= 0 && y < w.size;
    });
    if (in == 0 || in == static_cast<std::ptrdiff_t>(pins.size())) continue;
    int crossings = 0;
    for_each_border_edge(g, w.x, w.y, w.size, [&](std::uint32_t q, int) { crossings += std::binary_search(E.begin(), E.end(), q); });
    if (crossings <= 1) return true;
  }
  return false;
}

/// Is an edge on the border of a settled spot?
bool settled_edge(const Crowds& c, std::uint32_t e) {
  for (std::uint32_t k : c.of_edge[e])
    if (k != Crowds::kNone && c.settled[k]) return true;
  return false;
}

/// Overflow in a region; marks overflowed edges in s.oflag (and returns the
/// marked list) and, with hist_inc > 0, raises their history. With `base`,
/// only edges with more overflow than base[e] count.
double scan_overflow(GlobalRouter::State& s, const Region& w, double hist_inc, std::vector<std::uint32_t>* marked,
                     const std::vector<float>* base = nullptr) {
  RouteGraph& g = s.g;
  if (w.b.empty()) {
    if (marked) marked->clear();
    return 0.0;
  }
  if (s.oflag.size() < g.num_edges()) s.oflag.assign(g.num_edges(), 0);
  auto& hist = g.hist_vec();
  const std::size_t rows = static_cast<std::size_t>(w.b.y1 - w.b.y0 + 1);
  std::vector<std::vector<std::uint32_t>> parts(marked ? rows : 0);
  const double total = par::parallel_sum(0, rows, 4, [&](std::size_t lo, std::size_t hi) {
    double sum = 0.0;
    for (std::size_t r = lo; r < hi; ++r) {
      const int y = w.b.y0 + static_cast<int>(r);
      auto visit = [&](std::uint32_t e) {
        const float o = g.overflow(e);
        if (o <= 0.0f) return;
        if (base && o <= (*base)[e]) return;
        if (w.mask && !s.edge_in(e, w)) return;
        sum += o;
        if (hist_inc > 0) hist[e] += static_cast<float>(hist_inc * std::min(o, 1.0f));
        if (marked) {
          s.oflag[e] = 1;
          parts[r].push_back(e);
        }
      };
      for (int x = w.b.x0; x < w.b.x1; ++x) visit(g.h_edge(x, y));
      if (y < w.b.y1)
        for (int x = w.b.x0; x <= w.b.x1; ++x) visit(g.v_edge(x, y));
    }
    return sum;
  });
  if (marked) {
    marked->clear();
    for (auto& p : parts) marked->insert(marked->end(), p.begin(), p.end());
  }
  return total;
}

/// Overflow of the layer groups on their own layers in a region: which edges, and
/// history, as in scan_overflow(). `based`: only beyond Group::base.
double scan_groups(GlobalRouter::State& s, const Region& w, double hist_inc, std::vector<std::uint32_t>* marked, bool based) {
  if (marked) marked->clear();
  if (!s.prio.any() || w.b.empty()) return 0.0;
  const RouteGraph& g = s.g;
  const std::size_t rows = static_cast<std::size_t>(w.b.y1 - w.b.y0 + 1);
  double total = 0.0;
  for (std::size_t k = 0; k < s.prio.groups.size(); ++k) {
    Priority::Group& q = s.prio.groups[k];
    std::vector<std::vector<std::uint32_t>> parts(marked ? rows : 0);
    total += par::parallel_sum(0, rows, 4, [&](std::size_t lo, std::size_t hi) {
      double sum = 0.0;
      for (std::size_t r = lo; r < hi; ++r) {
        const int y = w.b.y0 + static_cast<int>(r);
        auto visit = [&](std::uint32_t e) {
          if (q.use[e] == 0) return;
          const float o = s.prio.over(g, static_cast<int>(k), e);
          if (o <= 1e-4f || (based && !q.base.empty() && o <= q.base[e])) return;
          if (w.mask && !s.edge_in(e, w)) return;
          sum += o;
          if (hist_inc > 0) q.hist[e] += static_cast<float>(hist_inc * std::min(o, 1.0f));
          if (marked) parts[r].push_back(e);
        };
        for (int x = w.b.x0; x < w.b.x1; ++x) visit(g.h_edge(x, y));
        if (y < w.b.y1)
          for (int x = w.b.x0; x <= w.b.x1; ++x) visit(g.v_edge(x, y));
      }
      return sum;
    });
    if (marked)
      for (auto& p : parts) marked->insert(marked->end(), p.begin(), p.end());
  }
  return total;
}

/// Remembers the overflow of all edges as the baseline of a repair.
void keep_overflow(GlobalRouter::State& s) {
  s.base.resize(s.g.num_edges());
  par::parallel_for(0, s.base.size(), 1 << 14, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t e = lo; e < hi; ++e) s.base[e] = s.g.overflow(static_cast<std::uint32_t>(e));
  });
  for (std::size_t k = 0; k < s.prio.groups.size(); ++k) {
    Priority::Group& q = s.prio.groups[k];
    q.base.resize(s.g.num_edges());
    par::parallel_for(0, q.base.size(), 1 << 14, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t e = lo; e < hi; ++e) q.base[e] = std::max(0.0f, s.prio.over(s.g, static_cast<int>(k), static_cast<std::uint32_t>(e)));
    });
  }
}

struct SpecStats {
  std::size_t skipped = 0, conflicts = 0, resolved = 0, chunks = 0;
  double commit_s = 0.0;
  bool cancelled = false;
};

struct SpecNet {
  std::uint32_t k = 0;
  int tries = 0;
  bool valid = false;  // the old route connects the current pins
  bool leaves = false;  // its layer group: on other layers it is faster
  enum { Failed, Resolved, Routed } state = Failed;
  GBox box;
  std::vector<std::uint32_t> added, old;
  std::vector<std::uint32_t> near;     // of both: on the border of a dense spot the net must leave
  std::vector<std::uint8_t> layers;    // of `added`, if they could be chosen with the route
  std::vector<std::uint32_t> through;  // the net's stacks with them
};

/// Bulk-synchronous speculative rip-up and reroute of `nets` (net k inside
/// region(k)). Nets are taken in order in chunks. The nets of a chunk are
/// rerouted in parallel, all against the usage left by the chunk before
/// (nothing is written meanwhile, so windows may overlap); then the new
/// routes are committed one by one in order. A route that would overflow an
/// edge on which this chunk's earlier commits took tracks was found with
/// outdated costs: the net keeps its old route for now and leads the next
/// chunk. The first net of a chunk always commits, so this ends. Chunks have
/// chunk_nets nets, or as repair->ends says. They do
/// not depend on the thread count, so neither does the result.
/// With `repair`, only the connections of a net that overflow are ripped up
/// (with a margin of -1: its route inside region(k)), and a net that no longer
/// overflows (earlier nets moved away) keeps its route. Without it, a net whose old
/// route is still valid (pins in the same GCells) keeps it when the new one
/// would add overflow, itself or with its vias: A* weighs overflow against history and length, and its
/// route may be found with outdated costs. `reach`: box around all
/// regions. With `measure`, brings the real lengths and vias of the nets up
/// to date at the end. done(k, ok) is called once per rerouted net, serially; ok is
/// false if it cannot be connected inside its region (it keeps its route).
/// How run_speculative() reroutes nets on overflowed edges.
struct Repair {
  Region fence;                                   // change only edges inside
  std::span<const int> margin;                    // per net: GCells searched around the ripped connections; -1: whole region
  const std::vector<float>* base = nullptr;       // as Scope::base
  enum : std::uint8_t { Stays, StepsAside, Gives, Again };  // Again: any net, whole, overflow or not
  std::span<const std::uint8_t> giving;           // per net of a layer group, whether it leaves tracks to others: no, by a way hardly longer, or by any way (Priority::asked). Empty: none
  std::span<const std::uint32_t> ends;            // where each chunk ends in the nets (spread_spots()); empty: chunk_nets each
};
template <class RegionOf, class Done>
SpecStats run_speculative(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, float pen,
                          std::span<const Id> nets, const GBox& reach, const Repair* repair, bool la, bool measure,
                          RunControl* ctl, RegionOf&& region, Done&& done) {
  SpecStats st;
  if (nets.empty()) return st;
  const bool only_overflowed = repair != nullptr;
  RouteGraph& g = s.g;
  const bool stacked = la && counts_stacks(g);
  auto& use = g.use_vec();
  // Edge costs, kept current by the commits.
  const bool cached = nets.size() >= 64;
  if (cached) {
    if (s.cost.size() < g.num_edges()) s.cost.resize(g.num_edges());
    par::parallel_for(static_cast<std::size_t>(reach.y0), static_cast<std::size_t>(reach.y1) + 1, 8,
                      [&](std::size_t lo, std::size_t hi) {
                        for (int y = static_cast<int>(lo); y < static_cast<int>(hi); ++y) {
                          for (int x = reach.x0; x < reach.x1; ++x) {
                            const std::uint32_t e = g.h_edge(x, y);
                            s.cost[e] = present_cost(g, pen, e, use[e]);
                          }
                          if (y < reach.y1)
                            for (int x = reach.x0; x <= reach.x1; ++x) {
                              const std::uint32_t e = g.v_edge(x, y);
                              s.cost[e] = present_cost(g, pen, e, use[e]);
                            }
                        }
                      });
  }
  const float* cost = cached ? s.cost.data() : nullptr;
  if (s.grown.size() < g.num_edges()) s.grown.assign(g.num_edges(), 0);
  const std::size_t chunk = static_cast<std::size_t>(std::max(1, o.chunk_nets));
  std::vector<SpecNet> work(chunk);
  std::size_t group = 0;  // in repair->ends
  std::vector<std::pair<std::uint32_t, int>> retry, again;
  std::vector<std::uint32_t> touched, had_edges, had_stacks;
  std::vector<std::uint8_t> had_layers;
  std::uint8_t had_hold = 0;
  auto bad = [&](std::uint32_t e) {
    return g.overflow(e) > (repair && repair->base ? (*repair->base)[e] : 0.0f);
  };
  const bool crowds = repair && s.crowds.any();
  const bool based = repair && repair->base;
  const auto gives = [&](std::uint32_t k) { return repair && !repair->giving.empty() ? repair->giving[k] : std::uint8_t{Repair::Stays}; };
  // Reason to rip up a net: overflow, for a net with priority only among its like.
  const auto leave = [&](int group, std::uint8_t giving, std::uint32_t e) {
    if (giving == Repair::Again) return true;
    if (group < 0) return bad(e);
    return s.prio.bad(g, group, e, based) || (giving && bad(e) && (giving == Repair::StepsAside || s.prio.wanted(e)));
  };
  // Change of the total overflow if w.added replaces w.old (both sorted).
  auto added_overflow = [&](const SpecNet& w) {
    auto over = [&](std::uint32_t e, std::int32_t u) {
      return std::max(0.0, static_cast<double>(u) - static_cast<double>(g.cap(e)));
    };
    double sum = 0.0;
    std::size_t a = 0, b = 0;
    while (a < w.old.size() || b < w.added.size()) {
      if (b == w.added.size() || (a < w.old.size() && w.old[a] < w.added[b])) {
        const std::uint32_t e = w.old[a++];
        sum -= over(e, use[e]) - over(e, use[e] - 1);
      } else if (a == w.old.size() || w.added[b] < w.old[a]) {
        const std::uint32_t e = w.added[b++];
        sum += over(e, use[e] + 1) - over(e, use[e]);
      } else {
        ++a, ++b;
      }
    }
    return sum;
  };
  // The layers of a new route, next to the usage left by the chunk before.
  const auto choose_added = [&](SpecNet& w, Id net, std::span<const int> pins, std::span<const std::uint32_t> kept) {
    thread_local std::vector<std::uint32_t> es;
    thread_local std::vector<std::uint8_t> now, bound, out;
    es.clear();
    now.clear();
    bound.clear();
    const auto& E = s.edges[static_cast<std::size_t>(net)];
    const auto& Lv = s.layers[static_cast<std::size_t>(net)];
    std::size_t q = 0;
    for (std::size_t a = 0, b = 0; a < kept.size() || b < w.added.size();) {
      if (b == w.added.size() || (a < kept.size() && kept[a] < w.added[b])) {
        while (E[q] != kept[a]) ++q;
        if (Lv[q] == kNoLayer) return;
        es.push_back(kept[a++]);
        now.push_back(Lv[q]);
        bound.push_back(1);
      } else {
        // Still counted if it is one of the old edges, too.
        const std::uint32_t e = w.added[b++];
        const auto it = std::lower_bound(E.begin(), E.end(), e);
        const std::uint8_t was = it != E.end() && *it == e ? Lv[static_cast<std::size_t>(it - E.begin())] : kNoLayer;
        es.push_back(e);
        now.push_back(was);
        bound.push_back(0);
      }
    }
    const auto masks = pin_masks(s, d, net, pins);
    choose_layers(g, scratch(g), o, layer_range(d, net), pins, masks, es, now, bound, s.stacks.of(net), s.first(net), out);
    if (stacked) net_stacks(g, scratch(g), pins, masks, es, out, w.through);
    for (std::size_t i = 0; i < es.size(); ++i)
      if (!bound[i]) w.layers.push_back(out[i]);
  };
  for (std::size_t next = 0; next < nets.size() || !retry.empty();) {
    if (ctl && ctl->cancelled()) {
      st.cancelled = true;
      break;
    }
    std::size_t m = 0, last = std::min(nets.size(), next + chunk - std::min(chunk, retry.size()));
    if (repair && !repair->ends.empty()) {
      last = group < repair->ends.size() ? repair->ends[group++] : nets.size();
      if (work.size() < retry.size() + last - next) work.resize(retry.size() + last - next);
    }
    for (; m < retry.size(); ++m) {
      work[m].k = retry[m].first;
      work[m].tries = retry[m].second;
    }
    for (; next < last; ++m, ++next) {
      work[m].k = static_cast<std::uint32_t>(next);
      work[m].tries = 0;
    }
    ++st.chunks;
    par::parallel_for_each(0, m, [&](std::size_t i) {
      SpecNet& w = work[i];
      const Id net = nets[w.k];
      const auto& E = s.edges[static_cast<std::size_t>(net)];
      const Region F = region(w.k);
      thread_local std::vector<int> pins;
      thread_local std::vector<std::uint32_t> kept;
      kept.clear();
      w.old.clear();
      const int margin = repair ? repair->margin[w.k] : -1;
      GBox box;
      pin_nodes(s, d, net, pins);
      Scratch& sc = scratch(g);
      sc.next_net();
      const int group = s.prio.group(net);
      const std::uint8_t giving = gives(w.k);
      const bool near = crowds && group < 0 && mark_near(g, sc, s.crowds, pins, E);
      const Held* const held = s.held_of(net);
      const auto must_fix = [&](std::uint32_t e) { return leave(group, giving, e) && (giving == Repair::Again || !(near && sc.near[e] == sc.es)); };
      w.near.clear();
      if (margin >= 0) {
        pick_connections(
            g, sc, pins, E, must_fix, [&](std::uint32_t e) { return s.edge_in(e, repair->fence) && !(held && held->has(e)); }, w.old, kept, box);
      } else {
        for (std::uint32_t e : E) (s.edge_in(e, F) && !(held && held->has(e)) ? w.old : kept).push_back(e);
      }
      if (only_overflowed && std::none_of(w.old.begin(), w.old.end(), must_fix)) {
        w.state = SpecNet::Resolved;
        return;
      }
      w.valid = !only_overflowed && s.key[static_cast<std::size_t>(net)] == pin_key(pins);
      sc.next_marks();
      for (std::uint32_t e : w.old) sc.estamp[e] = sc.es + 1;
      const Ctx c{g, sc, o, pen, cost, false, near, &s.crowds.share, &s.prio, group, giving == Repair::StepsAside || giving == Repair::Gives ? 1.0f : static_cast<float>(o.layer_group_aside), s.crit_of(net), 1.0f, held};
      bool ok = false;
      if (margin >= 0) {
        const GBox around = box.expanded(margin, g.nx(), g.ny()).intersect(repair->fence.b);
        ok = connect_parts(c, pins, kept, Region(around, repair->fence.mask, g.nx()), w.added);
      } else {
        ok = connect_net(c, pins, kept, F, Mode::Maze, w.added);
      }
      w.leaves = false;
      if (ok && o.timing_layer_choice && c.crit && group >= 0 && margin >= 0 && !based && !layer_range(d, net).open() &&
          (w.added.size() > w.old.size() || std::any_of(w.added.begin(), w.added.end(), [&](std::uint32_t e) { return s.prio.over(g, group, e, sc.estamp[e] == sc.es + 1 ? 0 : 1) > 1e-4f; }))) {
        // The tracks of its layers are taken: a detour there, or the straight way
        // on other layers, whichever is faster for its most critical sink.
        thread_local std::vector<std::uint32_t> other;
        thread_local std::vector<int> reached;
        const auto delay = [&](const std::vector<std::uint32_t>& es, float load, float way) {
          set_depths(g, sc, c.crit->driver, kept, es, reached);
          float most = 0.0f;
          for (const auto& [n, x] : c.crit->way)
            if (sc.nstamp[static_cast<std::size_t>(n)] == sc.ns) most = std::max(most, x * sc.depth[static_cast<std::size_t>(n)]);
          return load * c.crit->load * static_cast<float>(kept.size() + es.size()) + way * most;
        };
        sc.next_net();
        for (std::uint32_t e : w.old) sc.estamp[e] = sc.es + 1;
        const Ctx c2{g, sc, o, pen, cost, false, false, nullptr, &s.prio, -1, 0.0f, c.crit, 1.0f, held};
        const GBox around = box.expanded(margin, g.nx(), g.ny()).intersect(repair->fence.b);
        if (connect_parts(c2, pins, kept, Region(around, repair->fence.mask, g.nx()), other) &&
            std::none_of(other.begin(), other.end(), [&](std::uint32_t e) { return static_cast<float>(use[e] + (sc.estamp[e] == sc.es + 1 ? 0 : 1)) > g.cap(e) + 1e-4f; }) &&
            delay(other, c.crit->load_off, c.crit->way_off) < delay(w.added, 1.0f, 1.0f)) {
          w.added = other;
          w.leaves = true;
        }
      }
      w.state = ok ? SpecNet::Routed : SpecNet::Failed;
      if (w.state == SpecNet::Failed) return;
      if (giving == Repair::StepsAside && !w.leaves && static_cast<double>(w.added.size()) > static_cast<double>(w.old.size()) + o.layer_group_detour * static_cast<double>(E.size()) &&
          std::none_of(w.old.begin(), w.old.end(), [&](std::uint32_t e) { return s.prio.bad(g, group, e, based); })) {
        w.state = SpecNet::Resolved;  // too long: the others have to go
        return;
      }
      if (near) {
        for (const auto& es : {std::cref(w.old), std::cref(w.added)})
          for (std::uint32_t e : es.get())
            if (sc.near[e] == sc.es) w.near.push_back(e);
        std::sort(w.near.begin(), w.near.end());
      }
      w.box = {};
      for (int p : pins) w.box.add(g.node_x(p), g.node_y(p));
      auto cover = [&](std::uint32_t e) {
        const auto [a, b] = g.ends(e);
        w.box.add(g.node_x(a), g.node_y(a));
        w.box.add(g.node_x(b), g.node_y(b));
      };
      for (std::uint32_t e : kept) cover(e);
      for (std::uint32_t e : w.added) cover(e);
      w.layers.clear();
      if (la) choose_added(w, net, pins, kept);
    });
    const auto tc = Clock::now();
    again.clear();
    for (std::size_t i = 0; i < m; ++i) {
      SpecNet& w = work[i];
      const Id net = nets[w.k];
      const int group = s.prio.group(net);
      const auto near = [&](std::uint32_t e) { return !w.near.empty() && std::binary_search(w.near.begin(), w.near.end(), e); };
      if (w.state == SpecNet::Routed && only_overflowed &&
          std::none_of(w.old.begin(), w.old.end(), [&](std::uint32_t e) { return leave(group, gives(w.k), e) && (gives(w.k) == Repair::Again || !near(e)); }))
        w.state = SpecNet::Resolved;
      if (w.state == SpecNet::Resolved) {
        ++st.resolved;
        continue;
      }
      if (w.state == SpecNet::Failed) {
        ++st.skipped;
        done(w.k, false);
        continue;
      }
      // `added` and `old` are sorted: edges in both do not change.
      bool conflict = false;
      if (w.tries < o.max_retries) {
        std::size_t q = 0;
        for (std::uint32_t e : w.added) {
          while (q < w.old.size() && w.old[q] < e) ++q;
          if (q < w.old.size() && w.old[q] == e) continue;
          if (s.grown[e] <= 0) continue;
          if (group >= 0 && !w.leaves ? s.prio.over(g, group, e, 1) > 1e-4f || ((gives(w.k) == Repair::StepsAside || gives(w.k) == Repair::Gives) && static_cast<float>(use[e]) + 1.0f - g.cap(e) > 1e-4f)
                         : static_cast<float>(use[e]) + 1.0f - g.cap(e) > 1e-4f && !near(e)) {
            conflict = true;
            break;
          }
        }
      }
      if (conflict) {
        ++st.conflicts;
        again.push_back({w.k, w.tries + 1});
        continue;
      }
      if (w.valid && group >= 0) {
        // A net that is not on its layers yet goes there: the others make way
        // in the repair, or its like. Else it is a net like the others.
        const auto& Lv = s.layers[static_cast<std::size_t>(net)];
        const LayerRange range = s.prio.groups[static_cast<std::size_t>(group)].range;
        w.valid = std::none_of(Lv.begin(), Lv.end(), [&](std::uint8_t l) { return l != kNoLayer && !range.has(l); });
      }
      double more = w.valid ? added_overflow(w) : 0.0;
      const auto keep_old = [&] {
        ++st.resolved;
        done(w.k, true);
      };
      if (more > 1e-4) {
        keep_old();
        continue;
      }
      const std::size_t at = static_cast<std::size_t>(net);
      if (w.valid && stacked) {
        had_edges = s.edges[at];
        had_layers = s.layers[at];
        had_hold = s.hold_of(net);
        had_stacks.assign(s.stacks.of(net).begin(), s.stacks.of(net).end());
      }
      if (w.leaves) leave_group(s, net);
      rip(s, net, w.old);
      // Earlier nets of the chunk may have filled a layer.
      bool layered = la && w.layers.size() == w.added.size();
      for (std::size_t k = 0; k < w.added.size() && layered; ++k) {
        const int l = w.layers[k];
        const std::uint32_t e = w.added[k];
        layered = l != kNoLayer && (s.grown[e] <= 0 || static_cast<float>((group >= 0 && s.prio.groups[static_cast<std::size_t>(group)].range.has(l) ? s.prio.layer_use[static_cast<std::size_t>(l)][e] : g.layer_use(l, e)) + 1) <= g.layer_cap(l, e) + 1e-4f);
      }
      add(s, net, w.added, layered ? w.layers.data() : nullptr);
      const auto grown = [&](std::uint32_t e, float before) {
        // A track less is like a track taken: the routes of the chunk did not see it.
        if (g.cap(e) < before) ++s.grown[e];
        touched.push_back(e);
        const float u = static_cast<float>(use[e]);
        more += static_cast<double>(std::max(0.0f, u - g.cap(e)) - std::max(0.0f, u - before));
      };
      if (layered) {
        if (stacked) set_stacks(s, net, std::move(w.through), grown);
      } else if (la) {
        thread_local std::vector<int> pins;
        pin_nodes(s, d, net, pins);
        assign_layers(s, net, o, layer_range(d, net), pins, pin_masks(s, d, net, pins), s.edges[static_cast<std::size_t>(net)], s.layers[static_cast<std::size_t>(net)], s.stacks.of(net));
        if (stacked) {
          std::vector<std::uint32_t> v;
          net_stacks(g, scratch(g), pins, pin_masks(s, d, net, pins), s.edges[static_cast<std::size_t>(net)], s.layers[static_cast<std::size_t>(net)], v);
          set_stacks(s, net, std::move(v), grown);
        }
      }
      if (w.valid && stacked && more > 1e-4) {
        // The vias of the new route take tracks that others are on.
        rip(s, net);
        s.edges[at] = had_edges;
        s.layers[at] = had_layers;
        for (std::size_t k = 0; k < had_edges.size(); ++k) {
          s.count(net, had_edges[k], 1);
          if (had_layers[k] != kNoLayer) s.count_layer(net, had_layers[k], had_edges[k], 1);
        }
        set_stacks(s, net, had_stacks, grown);
        s.set_hold(net, had_hold);
        keep_old();
        continue;
      }
      s.box[at] = w.box;
      for (std::uint32_t e : w.old) --s.grown[e];
      for (std::uint32_t e : w.added) ++s.grown[e];
      touched.insert(touched.end(), w.old.begin(), w.old.end());
      touched.insert(touched.end(), w.added.begin(), w.added.end());
      done(w.k, true);
    }
    for (std::uint32_t e : touched) {
      s.grown[e] = 0;
      if (cached) s.cost[e] = present_cost(g, pen, e, use[e]);
    }
    touched.clear();
    retry.swap(again);
    st.commit_s += since(tc);
  }
  if (measure) {
    for (Id n : nets) s.save(n);
    measure_nets(s, d, nets);
  }
  return st;
}

/// Groups the nets to reroute, given in order with the boxes around their
/// overflowed edges, for run_speculative(). Threads wait for each other at the
/// end of each group, so large groups are faster; but nets that leave the same
/// congested spot (tile of side x side GCells) in one group do not see each
/// other's new routes and must retry. So the nets of each spot are spread
/// evenly over the groups, and there are as many groups as leave
/// nets_per_spot nets of a spot in each, on average over the nets, within
/// chunk_nets to max_chunk_nets nets per group. Depends on the nets only, not
/// on the thread count. Returns where each group ends in `order`; empty: keep
/// the nets as they are, in chunks of chunk_nets.
std::vector<std::uint32_t> spread_spots(const GlobalRouterOptions& o, std::span<const GBox> hot, int side, int tx, int ty,
                                        std::vector<std::uint32_t>& order) {
  const std::size_t n = hot.size();
  if (o.nets_per_spot <= 0.0 || n <= static_cast<std::size_t>(o.chunk_nets)) return {};
  std::vector<std::uint32_t> count(static_cast<std::size_t>(tx) * static_cast<std::size_t>(ty), 0);
  const auto tiles = [&](const GBox& b, auto&& f) {
    for (int y = b.y0 / side; y <= b.y1 / side; ++y)
      for (int x = b.x0 / side; x <= b.x1 / side; ++x) f(static_cast<std::size_t>(y) * static_cast<std::size_t>(tx) + static_cast<std::size_t>(x));
  };
  for (const GBox& b : hot) tiles(b, [&](std::size_t t) { ++count[t]; });
  // The fullest spot of each net, and how many nets share it.
  std::vector<std::uint32_t> spot(n), total(count.size(), 0);
  double shared = 0.0;
  for (std::size_t k = 0; k < n; ++k) {
    std::uint32_t most = 0;
    tiles(hot[k], [&](std::size_t t) {
      if (count[t] > most) most = count[t], spot[k] = static_cast<std::uint32_t>(t);
    });
    shared += most;
    ++total[spot[k]];
  }
  shared /= static_cast<double>(n);
  const double nets = static_cast<double>(n), fewest = nets / std::max(o.chunk_nets, o.max_chunk_nets);
  const auto groups = static_cast<std::size_t>(std::ceil(std::clamp(shared / o.nets_per_spot, fewest, nets / o.chunk_nets)));
  std::vector<std::uint32_t> rank(count.size(), 0), group(n), ends(groups + 1, 0);
  for (std::size_t k = 0; k < n; ++k) {
    // Net i of the m in its spot goes to (i + a) / m of the way, with another
    // 0 < a < 1 for each spot: spots with few nets do not all meet in one group.
    const std::uint32_t t = spot[k];
    const double a = 0.001 + 0.998 * static_cast<double>((t * 2654435761u) >> 16) / 65536.0;
    const double at = (rank[t]++ + a) / total[t];
    group[k] = static_cast<std::uint32_t>(std::min(groups - 1, static_cast<std::size_t>(at * static_cast<double>(groups))));
    ++ends[group[k] + 1];
  }
  for (std::size_t q = 1; q <= groups; ++q) ends[q] += ends[q - 1];
  order.resize(n);
  for (std::size_t k = 0; k < n; ++k) order[ends[group[k]]++] = static_cast<std::uint32_t>(k);
  ends.pop_back();  // each entry has moved on to where its group ends
  HLOG_DEBUG_ID(log_rrr, "GRT-0015", "{} nets to reroute, {:.1f} share a congested spot on average: {} groups", n, shared, groups);
  return ends;
}

/// Repeats: raise the history of overflowed edges, reroute the nets on them.
/// A repair (sc.base) ends in its best state, the one with the least overflow
/// in the window: negotiation goes through worse states on its way, and a
/// repair is too short to always come out of them.
NegotiateStats negotiate(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const Scope& sc,
                         RunControl* ctl, double prog_lo, double prog_hi, double pen0) {
  NegotiateStats st;
  float pen = static_cast<float>(pen0);
  std::vector<std::uint32_t> marked;
  const std::size_t nn = std::min(s.edges.size(), d.num_nets());
  // best[i]: lowest overflow seen up to iteration i.
  std::vector<double> best;
  const std::size_t patience =
      o.stall_iterations <= 0 ? 0 : static_cast<std::size_t>(std::min(o.stall_iterations, std::max(2, sc.iterations / 2)));
  const bool keep_best = sc.base != nullptr && sc.iterations > 0;
  std::vector<std::uint32_t> group_marked;
  if (sc.base && scan_overflow(s, sc.window, 0.0, nullptr, sc.base) <= 0.0 && scan_groups(s, sc.window, 0.0, nullptr, true) <= 0.0) {
    st.final_penalty = pen;  // nothing to repair: the dense spots take longer to find than a few nets to reroute
    return st;
  }
  // Per net: how often it was rerouted here, and the next iteration it may be.
  std::vector<std::uint16_t> tries(nn, 0);
  std::vector<int> next(nn, 0);
  double least = 0.0;
  auto check_best = [&](bool first) {
    const double all = scan_overflow(s, sc.window, 0.0, nullptr) + scan_groups(s, sc.window, 0.0, nullptr, false);
    if (!first && all >= least) return false;
    least = all;
    s.undo_set.clear();
    s.undo.clear();
    return true;
  };
  s.undo_on = keep_best;
  // Overflow at pins that no route avoids is no reason to reroute.
  find_crowds(s, d, o);
  struct Clear {
    Crowds& c;
    ~Clear() { c.clear(); }
  } clear{s.crowds};
  const bool crowds = s.crowds.any();
  const double least_possible = crowds && !sc.base && !sc.la && !sc.window.mask && sc.window.b.area() == s.full().area() ? s.crowds.overflow : 0.0;
  if (crowds)
    HLOG_DEBUG_ID(log_rrr, "GRT-0014", "{} dense spots: overflow of at least {:.4g} stays whatever the routes are", s.crowds.windows, s.crowds.overflow);
  // Where a net that fails its timing is still on an overflowed edge after
  // some iterations, nets of layer groups that have slack to spare leave, too.
  const bool together = s.prio.any() && s.prio.mode != LayerGroupPriority::First;
  const bool may_ask = together && s.ask_slack && o.layer_group_patience > 0;
  // The slack changes with the routes, and all nets of a path share it: look
  // again after 2, 5, 11, 23 ... iterations of a full route.
  const bool look = o.pin_timing && s.ask_pins && !sc.base && !sc.la;
  int looks = 0, next_look = 2;
  std::vector<std::uint8_t> age(may_ask ? s.g.num_edges() : 0, 0);
  struct Forget {
    Priority& p;
    ~Forget() {
      p.now = 0;
      p.asked = {};
      p.slack = nullptr;
    }
  } forget{s.prio};
  for (int it = 0; it < sc.iterations; ++it) {
    if (ctl && ctl->cancelled()) {
      st.cancelled = true;
      break;
    }
    const auto t0 = Clock::now();
    if (keep_best) check_best(it == 0);
    if (it > 0 && least <= sc.enough) break;
    if (crowds) settle_crowds(s);
    const double all_of = scan_overflow(s, sc.window, o.history_increment, &marked, sc.base);
    const double of_groups = scan_groups(s, sc.window, o.history_increment, &group_marked, sc.base != nullptr);
    const double of = std::max(0.0, all_of - least_possible) + of_groups;
    bool asking = false;
    if (may_ask) {
      for (std::uint32_t e : marked) {
        age[e] = static_cast<std::uint8_t>(std::min(age[e] + 1, 255));
        asking = asking || age[e] >= o.layer_group_patience;
      }
      if (asking && !s.prio.slack) {
        s.prio.slack = s.ask_slack();
        for (auto& a : s.prio.asked) a.assign(s.g.num_edges(), 0);
      }
      asking = asking && s.prio.slack;
      s.prio.now = asking ? static_cast<std::uint16_t>(it + 1) : std::uint16_t{0};
    }
    if (of <= 0.0) {
      for (std::uint32_t e : marked) s.oflag[e] = 0;
      break;
    }
    best.push_back(best.empty() ? of : std::min(best.back(), of));
    if (patience > 0 && best.size() > patience &&
        best.back() > best[best.size() - 1 - patience] * (1.0 - o.stall_min_gain)) {
      for (std::uint32_t e : marked) s.oflag[e] = 0;
      HLOG_DEBUG_ID(log_rrr, "GRT-0011",
                    "rrr stopped after {} iterations: overflow {:.4g}, the last {} iterations lowered the best from "
                    "{:.4g} to {:.4g} only",
                    it, of, patience, best[best.size() - 1 - patience], best.back());
      break;
    }
    const bool looked = look && looks < o.timing_updates && it >= next_look;
    if (looked) {
      ++looks;
      next_look = 2 * it + 1;
      set_crit(s, d, o, s.ask_pins(true));
    }
    // Nets that use an overflowed edge. With local_rrr, each of their
    // connections that overflows is rerouted, within a margin that grows with
    // the times the net was tried: a net must be able to leave a full area,
    // but most find a way nearby. Nets tried often in vain are tried less
    // often: one net leaving an edge is enough, and dozens may use it. A net
    // that could not be reconnected that way gets its whole box next time.
    struct Cand {
      Id net;
      GBox w;
      int margin;
      GBox hot;  // around its overflowed edges
      std::uint8_t giving = Repair::Stays;
    };
    if (s.retry_full.size() < nn) s.retry_full.resize(nn, 0);
    // Summed-area table of overflowed edges per 4x4-GCell tile: a net whose
    // box holds none is skipped without walking its edges.
    constexpr int kT = 4;
    const int tx = (s.g.nx() + kT - 1) / kT, ty = (s.g.ny() + kT - 1) / kT;
    std::vector<std::uint32_t> sat(static_cast<std::size_t>(tx + 1) * (ty + 1), 0);
    for (const auto* list : {&marked, &group_marked})
      for (std::uint32_t e : *list) {
        const int a = s.g.ends(e).first;
        ++sat[static_cast<std::size_t>(s.g.node_y(a) / kT + 1) * (tx + 1) + s.g.node_x(a) / kT + 1];
      }
    for (int y = 1; y <= ty; ++y)
      for (int x = 1; x <= tx; ++x) {
        const std::size_t i = static_cast<std::size_t>(y) * (tx + 1) + x;
        sat[i] += sat[i - 1] + sat[i - static_cast<std::size_t>(tx + 1)] - sat[i - static_cast<std::size_t>(tx + 1) - 1];
      }
    auto any_marked = [&](const GBox& b) {
      // An edge's lower end lies in [x0-1, x1] x [y0-1, y1] if the edge touches b.
      const int x0 = std::max(0, b.x0 - 1) / kT, y0 = std::max(0, b.y0 - 1) / kT;
      const int x1 = b.x1 / kT + 1, y1 = b.y1 / kT + 1;
      auto at = [&](int x, int y) { return sat[static_cast<std::size_t>(y) * (tx + 1) + x]; };
      return at(x1, y1) - at(x0, y1) - at(x1, y0) + at(x0, y0) > 0;
    };
    // Where much overflows, most tries are in vain.
    std::size_t open = marked.size();
    if (crowds) open -= static_cast<std::size_t>(std::count_if(marked.begin(), marked.end(), [&](std::uint32_t e) { return settled_edge(s.crowds, e); }));
    const bool crowded = static_cast<double>(open) > o.crowded_share * static_cast<double>(s.g.num_edges());
    const int spacing = crowded ? o.crowded_retry_spacing : o.retry_spacing;
    std::vector<std::vector<Cand>> parts(par::block_count(nn, 4096));
    const std::size_t bs = parts.empty() ? 0 : (nn + parts.size() - 1) / parts.size();
    std::atomic<bool> waiting = false;
    par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
      std::vector<int> pins;
      for (std::size_t n = b * bs; n < std::min(nn, (b + 1) * bs); ++n) {
        if (s.edges[n].empty() || s.is_kept(static_cast<Id>(n))) continue;
        if (looked && sc.who == Scope::All)
          if (const NetCrit* const q = s.crit_of(static_cast<Id>(n))) {
            float worst = 0.0f;
            way_cost(s.g, scratch(s.g), *q, s.edges[n], &worst);
            if (worst > kDetour) {
              // A detour that is not worth it any more: the whole net again.
              parts[b].push_back({static_cast<Id>(n), s.box[n].expanded(o.maze_margin, s.g.nx(), s.g.ny()).intersect(sc.fence.b), -1, s.box[n], Repair::Again});
              continue;
            }
          }
        if (!any_marked(s.box[n])) continue;
        bool have_pins = false;
        const auto left_alone = [&](std::uint32_t e) {
          if (!crowds || !settled_edge(s.crowds, e)) return false;
          if (!have_pins) pin_nodes(s, d, static_cast<Id>(n), pins);
          have_pins = true;
          return must_cross(s.g, s.crowds, pins, s.edges[n], e);
        };
        const int group = s.prio.group(static_cast<Id>(n));
        if (sc.who != Scope::All && (sc.who == Scope::GroupsOnly) != (group >= 0)) continue;
        std::uint8_t giving = Repair::Stays;
        if (asking && group < 0 && s.prio.slack(static_cast<Id>(n)) < 0.0)
          for (std::uint32_t e : s.edges[n])
            if (s.oflag[e] && age[e] >= o.layer_group_patience)
              std::atomic_ref(s.prio.asked[(s.prio.now + 1) & 1][e]).store(static_cast<std::uint16_t>(s.prio.now + 1), std::memory_order_relaxed);
        if (together && group >= 0 && it > 0 && o.layer_group_detour >= 0) giving = Repair::StepsAside;
        if (asking && group >= 0 && std::any_of(s.edges[n].begin(), s.edges[n].end(), [&](std::uint32_t e) { return s.oflag[e] && s.prio.wanted(e); }) &&
            s.prio.slack(static_cast<Id>(n)) > o.layer_group_spare_slack)
          giving = Repair::Gives;
        const Held* const held = s.held_of(static_cast<Id>(n));
        const auto leave = [&](std::uint32_t e) {
          if (held && held->has(e)) return false;
          return group < 0 ? s.oflag[e] && !left_alone(e) : s.prio.bad(s.g, group, e, sc.base != nullptr) || (giving && s.oflag[e] && (giving == Repair::StepsAside || s.prio.wanted(e)));
        };
        GBox ob;
        for (std::uint32_t e : s.edges[n])
          if (leave(e)) {
            const auto [x, y] = s.g.ends(e);
            ob.add(s.g.node_x(x), s.g.node_y(x));
            ob.add(s.g.node_x(y), s.g.node_y(y));
            if (!o.local_rrr) break;
          }
        if (ob.empty()) continue;
        if (it < next[n]) {
          waiting = true;
          continue;
        }
        const int t = tries[n];
        tries[n] = static_cast<std::uint16_t>(std::min(t + 1, 0xffff));
        next[n] = it + 1 + (spacing > 0 ? (t + 1) / spacing : 0);
        const bool whole = !o.local_rrr || s.retry_full[n];
        const int margin = (crowded ? o.crowded_rrr_margin : o.rrr_margin) + static_cast<int>(std::min(o.margin_growth * t, 1e6));
        const GBox w = whole ? s.box[n].expanded(o.maze_margin, s.g.nx(), s.g.ny()) : ob.expanded(margin, s.g.nx(), s.g.ny());
        parts[b].push_back({static_cast<Id>(n), w.intersect(sc.fence.b), whole ? -1 : margin, ob, giving});
      }
    });
    for (std::uint32_t e : marked) s.oflag[e] = 0;
    const bool timed = !s.crit.empty();
    if (!waiting && std::all_of(parts.begin(), parts.end(), [](const auto& p) { return p.empty(); })) break;  // only at pins
    std::vector<Cand> cs;
    for (auto& p : parts) cs.insert(cs.end(), p.begin(), p.end());
    std::stable_sort(cs.begin(), cs.end(), [](const Cand& a, const Cand& b) { return a.w.area() > b.w.area(); });
    std::vector<GBox> hot(cs.size());
    for (std::size_t k = 0; k < cs.size(); ++k) hot[k] = cs[k].hot;
    std::vector<std::uint32_t> order;
    const std::vector<std::uint32_t> ends = spread_spots(o, hot, kT, tx, ty, order);
    if (!ends.empty()) {
      std::vector<Cand> spread(cs.size());
      for (std::size_t k = 0; k < cs.size(); ++k) spread[k] = cs[order[k]];
      cs.swap(spread);
    }
    std::vector<Id> cand(cs.size());
    std::vector<GBox> wins(cs.size());
    std::vector<int> margins(cs.size());
    std::vector<std::uint8_t> giving(together || timed ? cs.size() : 0);
    for (std::size_t k = 0; k < cs.size(); ++k) {
      cand[k] = cs[k].net;
      wins[k] = cs[k].w;
      margins[k] = cs[k].margin;
      if (!giving.empty()) giving[k] = cs[k].giving;
    }
    const Repair repair{sc.fence, margins, sc.base, giving, ends};
    st.given += static_cast<std::size_t>(std::count(giving.begin(), giving.end(), Repair::Gives));
    const SpecStats sp = run_speculative(
        s, d, o, pen, cand, sc.fence.b, &repair, sc.la, sc.measure, ctl,
        [&](std::uint32_t k) { return Region(wins[k], sc.fence.mask, s.g.nx()); },
        [&](std::uint32_t k, bool ok) { s.retry_full[static_cast<std::size_t>(cand[k])] = !ok; });
    const bool done = !sp.cancelled;
    st.ripped += cand.size();
    ++st.iterations;
    HLOG_DEBUG_ID(log_rrr, "GRT-0010",
                  "rrr iteration {}: overflow {:.4g} on {} edges, {} nets in {} chunks ({} kept, {} already resolved, {} "
                  "retries), penalty {:.3g}, {:.3f} s ({:.3f} s committing)",
                  it + 1, all_of, marked.size(), cand.size(), sp.chunks, sp.skipped, sp.resolved, sp.conflicts, pen,
                  since(t0), sp.commit_s);
    if (ctl) ctl->stage_progress(prog_lo + (prog_hi - prog_lo) * (it + 1) / std::max(1, sc.iterations),
                                 std::format("rip-up and reroute {}: overflow {:.4g}", it + 1, all_of));
    if (!done) {
      st.cancelled = true;
      break;
    }
    pen = std::min(static_cast<float>(o.max_penalty), pen * static_cast<float>(o.penalty_growth));
  }
  if (keep_best) {
    const bool restored = st.iterations > 0 && !check_best(false) && !s.undo.empty();
    s.undo_on = false;
    if (restored) {
      HLOG_DEBUG_ID(log_rrr, "GRT-0012", "repair: back to its best state, overflow {:.4g} ({} nets restored)", least,
                    s.undo.size());
      restore(s, s.undo);
    }
    s.undo_set.clear();
    s.undo.clear();
  }
  st.final_penalty = pen;
  return st;
}

}  // namespace

namespace {

std::unique_ptr<GlobalRouter::State> only_kept(const GlobalRouter::State& s);

/// Empty routes on a new graph for the design as it is now.
void start_routes(GlobalRouter::State& s, const Design& design, const GlobalRouterOptions& o, const BinGrid& grid, bool quick = false) {
  const auto t0 = Clock::now();
  // Before the routes there are go: their timing is better than an estimate.
  std::function<double(Id)> slack;
  if (!quick && o.timing && s.ask_slack) slack = s.ask_slack();
  NetTimings timing;
  if (!quick && o.pin_timing && s.ask_pins) timing = s.ask_pins(false);
  if (!quick) warn_grid_options(design, o, grid);
  s.kept_cache.tracks = nullptr;
  s.kept_cache.wires = nullptr;
  KeptRoutes kept = take_kept(s);
  s.g = RouteGraph(design, grid, usage_options(o, grid));
  s.g.set_full_cost(static_cast<float>(o.full_cost));
  s.tracks = TrackMap(design, s.g.stack(), s.g.h_layers(), s.g.v_layers());
  s.direct = ShortWires(design, s.g.stack(), s.tracks, direct_reach(design, o, grid));
  s.shape_layer = pin_layers(s.tracks, s.g.stack().source == "lef" ? design.pin_shapes().get() : nullptr);
  const std::size_t nn = design.num_nets();
  s.edges.assign(nn, {});
  s.layers.assign(nn, {});
  s.key.assign(nn, 0);
  s.box.assign(nn, {});
  s.vias.assign(nn, 0);
  s.place.assign(nn, 0);
  s.length.assign(nn, 0);
  s.local.clear();
  s.local_h.clear();
  s.local_v.clear();
  s.stacks.clear();
  if (quick) s.prio = {};
  else set_groups(s, design, o, slack);
  set_crit(s, design, o, timing);
  place_kept(s, design, std::move(kept), quick);
  s.macro_key = macro_key(design);
  s.obs_key = obs_key(design, s.g.stack());
  s.trial = false;
  s.saved.clear();
  s.trial_set.clear();
  s.dirty.clear();
  s.dirty_all = s.floorplan_changed = s.macros_changed = false;
  static std::atomic<std::uint64_t> count{0};
  s.made = ++count;
  s.routed = true;
  s.layered = false;
  s.made_with = o;
  s.penalty = static_cast<float>(o.overflow_penalty);
  if (quick) return;
  std::string reserved, no_tracks;
  for (int l = 0; l < s.g.num_layers(); ++l) {
    const LayerInfo& i = s.g.stack().layers[static_cast<std::size_t>(l)];
    if (i.reserved && !i.routable) reserved += std::format("{}{} ({})", reserved.empty() ? "" : ", ", i.name, design.routing_layers()[static_cast<std::size_t>(l)].reserved);
    if (i.routable && !design.tracks().empty() && s.g.stack().source == "lef" &&
        std::none_of(design.tracks().begin(), design.tracks().end(), [l](const TrackGrid& t) { return t.layer == l; }))
      no_tracks += (no_tracks.empty() ? "" : ", ") + i.name;
  }
  if (!s.g.h_layers().empty() && s.g.h_layers() == s.g.v_layers())
    HLOG_WARN(log_grt, "the routing layers all run the same way: wires go both ways on them; see gr.user.bottom_routing_layer and top_routing_layer");
  if (!reserved.empty()) HLOG_INFO(log_grt, "reserved, no wires there: {}", reserved);
  if (!no_tracks.empty())
    HLOG_WARN(log_grt, "the DEF has no tracks on {}: routed with tracks from the LEF pitch; gr.user.top_routing_layer keeps wires off", no_tracks);
  if (std::any_of(s.tracks.rule.begin(), s.tracks.rule.end(), [](const TrackMap::Rule& r) { return r.right_way_only; })) {
    const PinShapes* shapes = s.g.stack().source == "lef" ? design.pin_shapes().get() : nullptr;
    std::atomic<std::size_t> lost{0};
    par::parallel_for(0, design.num_nets(), 1024, [&](std::size_t lo, std::size_t hi) {
      std::size_t k = 0;
      for (std::size_t n = lo; n < hi; ++n) {
        if (!net_live(design, static_cast<Id>(n)) || design.net_pins(static_cast<Id>(n)).size() < 2) continue;
        for (Id p : design.net_pins(static_cast<Id>(n))) {
          const std::int32_t q = shapes ? design.pin(p).shape : -1;
          const PinSpot at = q < 0 ? PinSpot{pin_location(design, p)} : pin_spot(s.tracks, pin_location(design, p), shapes->of(q));
          k += pin_reach(s.tracks, at.at, at.layer) == PinReach::None;
        }
      }
      lost += k;
    });
    if (lost > 0)
      HLOG_WARN_ID(log_grt, "GRT-0031", "{} pin(s) are on no track, and the LEF forbids the short wire beside the tracks that would reach them; it is drawn anyway", lost.load());
  }
  HLOG_DEBUG_ID(log_grt, "GRT-0001", "graph: {}x{} GCells ({}x{} DBU), {} layers ({}), {} edges, {:.3f} s",
                s.g.nx(), s.g.ny(), grid.bin_width(), grid.bin_height(), s.g.num_layers(), s.g.stack().source,
                s.g.num_edges(), since(t0));
}

/// Nets with pins in more than one GCell, by pin box half-perimeter, but for
/// those whose wires are kept. With `init`, also sets every net's pin key and box.
std::vector<Id> net_order(GlobalRouter::State& s, const Design& design, bool init) {
  const std::size_t nn = design.num_nets();
  std::vector<std::uint32_t> hp(nn, 0);
  par::parallel_for(0, nn, 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t n = lo; n < hi; ++n) {
      if (design.net(static_cast<Id>(n)).removed || s.is_kept(static_cast<Id>(n))) continue;
      pin_nodes(s, design, static_cast<Id>(n), pins);
      if (init) {
        s.key[n] = pin_key(pins);
        s.recompute_box(static_cast<Id>(n), pins);
      }
      GBox b;
      for (int p : pins) b.add(s.g.node_x(p), s.g.node_y(p));
      hp[n] = pins.size() < 2 ? 0 : static_cast<std::uint32_t>(b.x1 - b.x0 + b.y1 - b.y0);
    }
  });
  if (init && s.made_with.local_net_tracks) take_all_local(s, design);
  std::vector<Id> order;
  order.reserve(nn);
  for (std::size_t n = 0; n < nn; ++n)
    if (hp[n] > 0) order.push_back(static_cast<Id>(n));
  std::stable_sort(order.begin(), order.end(), [&](Id a, Id b) { return hp[a] < hp[b]; });
  return order;
}

/// First route of a net with kept wires: joins them and the pins the shortest way.
void join_held(const Ctx& c, const Held& h, std::span<const int> pins, const GBox& box, std::vector<std::uint32_t>& E, std::vector<std::uint8_t>& L) {
  const RouteGraph& g = c.g;
  thread_local std::vector<std::uint32_t> added;
  Ctx with = c;
  with.held = &h;
  for (std::uint32_t e : h.edges) c.sc.estamp[e] = c.sc.es;
  if (!connect_parts(with, pins, h.edges, Region(box.expanded(c.o.maze_margin, g.nx(), g.ny())), added)) added.clear();
  E.clear();
  L.clear();
  for (std::size_t a = 0, b = 0; a < h.edges.size() || b < added.size();) {
    if (b == added.size() || (a < h.edges.size() && h.edges[a] < added[b])) {
      E.push_back(h.edges[a]);
      L.push_back(h.layers[a++]);
    } else {
      E.push_back(added[b++]);
      L.push_back(kNoLayer);
    }
  }
}

/// Initial pattern route in rounds: a round reads the usage committed by the
/// rounds before it (deterministic), then commits. On spanning trees, or on
/// the Steiner trees in s.trees when those are on.
void pattern_stage(GlobalRouter::State& s, const Design& design, const GlobalRouterOptions& o,
                   const std::vector<Id>& order, RunControl* ctl, GlobalRouteResult& res) {
  if (ctl) ctl->stage_progress(0.0, "pattern route");
  const int rounds = std::max(1, o.initial_rounds);
  const float pen0 = static_cast<float>(o.overflow_penalty);
  const bool steiner = s.trees.on, known = steiner && s.trees.nx == s.g.nx() && s.trees.ny == s.g.ny();
  std::atomic<std::size_t> points{0}, moved{0}, dropped{0};
  for (int r = 0; r < rounds; ++r) {
    if (ctl && ctl->cancelled()) break;
    const std::size_t lo = order.size() * static_cast<std::size_t>(r) / rounds;
    const std::size_t hi = order.size() * static_cast<std::size_t>(r + 1) / rounds;
    par::parallel_for(lo, hi, 256, [&](std::size_t a, std::size_t b) {
      Scratch& sc = scratch(s.g);
      std::vector<int> pins;
      SteinerFix fix;
      std::size_t np = 0;
      for (std::size_t k = a; k < b; ++k) {
        const std::size_t n = static_cast<std::size_t>(order[k]);
        pin_nodes(s, design, order[k], pins);
        sc.next_net();
        const NetCrit* const crit = s.crit_of(order[k]);
        const Ctx c{s.g, sc, o, pen0, nullptr, false, false, nullptr, &s.prio, s.prio.group(order[k]), 1.0f, crit, crit ? crit->mix(crit->top) : 1.0f};
        auto& E = s.edges[n];
        if (const Held* const h = s.held_of(order[k])) {
          join_held(c, *h, pins, s.box[n], E, s.layers[n]);
          continue;
        }
        if (steiner) {
          NetTree t = known && n < s.trees.key.size() && s.trees.key[n] == s.key[n]
                          ? s.trees.tree[n]
                          : steiner_tree(tree_points(s.g, pins));
          const SteinerFix f = fix_steiner_points(t, kSteinerRadius, SteinerSpot{s.g, true});
          fix.moved += f.moved;
          fix.dropped += f.dropped;
          np += static_cast<std::size_t>(t.steiner_points());
          pattern_route_tree(c, pins, t, E);
        } else if (o.pattern_overlap) {
          pattern_route_tree(c, pins, crit && crit->top > kDirect ? timing_tree(s.g, pins, *crit) : spanning_tree(tree_points(s.g, pins)), E);
        } else {
          connect_net(c, pins, {}, Region(s.full()), Mode::Pattern, E);
        }
        s.layers[n].assign(E.size(), kNoLayer);
      }
      points += np;
      moved += static_cast<std::size_t>(fix.moved);
      dropped += static_cast<std::size_t>(fix.dropped);
    });
    auto& use = s.g.use_vec();
    par::parallel_for(lo, hi, 1024, [&](std::size_t a, std::size_t b) {
      for (std::size_t k = a; k < b; ++k) {
        const std::size_t n = static_cast<std::size_t>(order[k]);
        const int group = s.prio.group(order[k]);
        const Held* const h = s.held_of(order[k]);
        for (std::uint32_t e : s.edges[n]) {
          if (h && h->has(e)) continue;  // counted already
          atomic_add(use[e], 1);
          if (group >= 0) atomic_add(s.prio.groups[static_cast<std::size_t>(group)].use[e], 1);
          if (!steiner && !h) continue;  // else inside the pins' box
          const auto [p, q] = s.g.ends(e);
          s.box[n].add(s.g.node_x(p), s.g.node_y(p));
          s.box[n].add(s.g.node_x(q), s.g.node_y(q));
        }
      }
    });
  }
  res.steiner_points = points;
  res.steiner_moved = moved;
  res.steiner_dropped = dropped;
}

/// Shortens wires where there are free tracks. Rip-up and reroute leaves
/// detours around edges that have room again since, and connects pins, not
/// the nearest wire. Each connection of a net (its wire between two pins or
/// branches) is taken out and the two parts are joined again by the shortest
/// way over free tracks, from any point to any point, if that is shorter. So
/// overflow never rises. Only nets longer than the half-perimeter of their
/// pins are tried. Chunks as in layer_stage(): the result does not depend on
/// the thread count. Returns the GCell edges saved.
std::size_t shorten_stage(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const std::vector<Id>& order,
                          RunControl* ctl) {
  RouteGraph& g = s.g;
  auto& use = g.use_vec();
  const bool la = s.layered, stacked = la && counts_stacks(g);
  s.cost.resize(g.num_edges());
  par::parallel_for(0, g.num_edges(), 1 << 14, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t e = lo; e < hi; ++e) s.cost[e] = plain_cost(g, static_cast<std::uint32_t>(e), use[e]);
  });
  constexpr std::size_t kChunk = 256;
  struct Work {
    std::vector<std::uint32_t> old, added;
  };
  std::vector<Work> work(kChunk);
  std::size_t saved = 0;
  std::vector<Id> nets;
  for (int pass = 0; pass < o.shorten_passes; ++pass) {
    std::vector<std::uint8_t> longer(order.size(), 0);
    par::parallel_for(0, order.size(), 1024, [&](std::size_t lo, std::size_t hi) {
      std::vector<int> pins;
      for (std::size_t k = lo; k < hi; ++k) {
        pin_nodes(s, d, order[k], pins);
        GBox b;
        for (int p : pins) b.add(g.node_x(p), g.node_y(p));
        longer[k] = s.edges[static_cast<std::size_t>(order[k])].size() > static_cast<std::size_t>(b.x1 - b.x0 + b.y1 - b.y0);
      }
    });
    nets.clear();
    for (std::size_t k = 0; k < order.size(); ++k)
      if (longer[k]) nets.push_back(order[k]);
    const std::size_t before = saved;
    for (std::size_t lo = 0; lo < nets.size(); lo += kChunk) {
      if (ctl && ctl->cancelled()) return saved;
      const std::size_t m = std::min(kChunk, nets.size() - lo);
      par::parallel_for_each(0, m, [&](std::size_t i) {
        thread_local std::vector<int> pins;
        thread_local std::vector<std::uint32_t> route, conn, kept, added, tried;
        thread_local std::uint32_t round = 0;  // tried[e] == round: e's connection is as short as it gets
        const std::size_t n = static_cast<std::size_t>(nets[lo + i]);
        Work& w = work[i];
        w.old.clear();
        w.added.clear();
        pin_nodes(s, d, nets[lo + i], pins);
        Scratch& sc = scratch(g);
        route = s.edges[n];
        // An edge of the net's route now is es + 1 in estamp: counted in the usage.
        sc.next_net();
        for (std::uint32_t e : route) sc.estamp[e] = sc.es + 1;
        const int group = s.prio.group(nets[lo + i]);
        const Held* const held = s.held_of(nets[lo + i]);
        const Ctx c{g, sc, o, 0.0f, s.cost.data(), true, false, nullptr, &s.prio, group, 0.0f, nullptr, 1.0f, held};
        const auto free = [&](std::uint32_t e) { return !(held && held->has(e)); };
        if (tried.size() < g.num_edges()) tried.assign(g.num_edges(), 0);
        if (++round == 0) std::fill(tried.begin(), tried.end(), 0), round = 1;
        bool changed = false;
        for (std::size_t k = 0; k < route.size(); ++k) {
          const std::uint32_t seed = route[k];
          if (tried[seed] == round || !free(seed)) continue;
          conn.clear();
          kept.clear();
          GBox box;
          pick_connections(
              g, sc, pins, route, [&](std::uint32_t e) { return e == seed; }, free, conn, kept, box);
          for (std::uint32_t e : conn) tried[e] = round;
          if (conn.size() < 2) continue;
          const int margin = std::min(o.maze_margin, static_cast<int>(conn.size()) / 2);
          const Region F(box.expanded(margin, g.nx(), g.ny()), nullptr, g.nx());
          if (!connect_parts(c, pins, kept, F, added, static_cast<float>(conn.size()) - 0.5f) || added.size() >= conn.size()) continue;
          route.swap(kept);
          route.insert(route.end(), added.begin(), added.end());
          std::sort(route.begin(), route.end());
          changed = true;
          k = static_cast<std::size_t>(-1);  // from the start: the connections are others now
        }
        if (!changed) return;
        const auto& E = s.edges[n];
        // Less wire, but not for longer ways to critical sinks.
        if (const NetCrit* const q = s.crit_of(nets[lo + i]);
            q && q->top > kDirect && way_cost(g, sc, *q, route) - way_cost(g, sc, *q, E) > static_cast<float>(E.size() - route.size()))
          return;
        std::set_difference(E.begin(), E.end(), route.begin(), route.end(), std::back_inserter(w.old));
        std::set_difference(route.begin(), route.end(), E.begin(), E.end(), std::back_inserter(w.added));
      });
      for (std::size_t i = 0; i < m; ++i) {
        Work& w = work[i];
        if (w.old.size() <= w.added.size()) continue;
        const Id net = nets[lo + i];
        const int group = s.prio.group(net);
        // An earlier net of the chunk took a track: this one stays as it is.
        if (std::any_of(w.added.begin(), w.added.end(), [&](std::uint32_t e) {
              return static_cast<float>(use[e] + 1) > g.cap(e) + 1e-4f || (group >= 0 && s.prio.over(g, group, e, 1) > 1e-4f);
            }))
          continue;
        saved += w.old.size() - w.added.size();
        rip(s, net, w.old);
        add(s, net, w.added);
        thread_local std::vector<int> pins;
        pin_nodes(s, d, net, pins);
        if (la) assign_layers(s, net, o, layer_range(d, net), pins, pin_masks(s, d, net, pins), s.edges[static_cast<std::size_t>(net)], s.layers[static_cast<std::size_t>(net)], s.stacks.of(net));
        if (stacked) {
          std::vector<std::uint32_t> v;
          net_stacks(g, scratch(g), pins, pin_masks(s, d, net, pins), s.edges[static_cast<std::size_t>(net)], s.layers[static_cast<std::size_t>(net)], v);
          set_stacks(s, net, std::move(v), [&](std::uint32_t e, float) { s.cost[e] = plain_cost(g, e, use[e]); });
        }
        s.recompute_box(net, pins);
        for (std::uint32_t e : w.old) s.cost[e] = plain_cost(g, e, use[e]);
        for (std::uint32_t e : w.added) s.cost[e] = plain_cost(g, e, use[e]);
      }
    }
    HLOG_DEBUG_ID(log_rrr, "GRT-0013", "shorten wires, round {}: {} nets tried, {} GCell edges saved", pass + 1, nets.size(), saved - before);
    if (saved - before < order.size() / 1000) break;
  }
  return saved;
}

/// Critical nets choose their layers before the others that may go anywhere (GlobalRouterOptions::timing_layers).
void layers_by_crit(const GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, std::vector<Id>& order) {
  if (s.crit.empty() || o.timing_layers <= 0.0) return;
  std::stable_partition(order.begin(), order.end(), [&](Id a) {
    const NetCrit* const q = s.crit_of(a);
    return !layer_range(d, a).open() || s.prio.group(a) >= 0 || (q && q->load + q->top >= o.timing_layers * o.timing_balance);
  });
}

/// Puts all routes on layers. Nets that gain most from the low layers, with
/// many pins for little wire, choose first. Then layer_passes more rounds, in
/// which each net chooses again next to all others. Nets go in chunks: those
/// of a chunk choose in parallel, against the usage the chunk before left, and
/// are committed in order; one that would now overflow a layer chooses again.
/// After each round the vias that pass through layers are counted again.
/// The result does not depend on the thread count.
void layer_stage(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, int passes, std::vector<Id> order) {
  RouteGraph& g = s.g;
  s.clear_layer_use();
  count_kept_layers(s);
  constexpr std::size_t kChunk = 1024;
  std::vector<float> score(s.edges.size(), 0.0f);
  par::parallel_for(0, order.size(), 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t k = lo; k < hi; ++k) {
      const std::size_t n = static_cast<std::size_t>(order[k]);
      pin_nodes(s, d, order[k], pins);
      score[n] = static_cast<float>(s.edges[n].size()) / static_cast<float>(pins.size());
      unlayer(s, order[k]);
    }
  });
  std::stable_sort(order.begin(), order.end(), [&](Id a, Id b) { return score[static_cast<std::size_t>(a)] < score[static_cast<std::size_t>(b)]; });
  // Those that have to stay on some layers go before all others.
  std::stable_partition(order.begin(), order.end(), [&](Id a) { return !layer_range(d, a).open() || s.prio.group(a) >= 0; });
  layers_by_crit(s, d, o, order);
  std::vector<std::vector<std::uint8_t>> out(kChunk);
  std::vector<std::vector<std::uint32_t>> through(kChunk);  // the net's stacks with those layers
  const bool stacked = counts_stacks(g);
  const auto nl = static_cast<std::uint32_t>(g.num_layers());
  // A via through layer l of GCell n takes a track that a wire is on.
  const auto full = [&](std::uint32_t q) {
    const int l = static_cast<int>(q % nl), n = static_cast<int>(q / nl);
    bool hit = false;
    g.for_each_edge_at(l, n, [&](std::uint32_t e) {
      const float u = static_cast<float>(g.layer_use(l, e));
      hit = hit || (u + 1.0f > g.layer_cap(l, e) && u > g.cap_with_stacks(l, e, n, 1) + 1e-4f && g.cap_with_stacks(l, e, n, 1) < g.layer_cap(l, e));
    });
    return hit;
  };
  std::size_t again = 0;
  for (int pass = 0; pass <= passes; ++pass) {
    for (std::size_t lo = 0; lo < order.size(); lo += kChunk) {
      const std::size_t m = std::min(kChunk, order.size() - lo);
      auto choose = [&](std::size_t i) {
        thread_local std::vector<int> pins;
        const std::size_t n = static_cast<std::size_t>(order[lo + i]);
        pin_nodes(s, d, order[lo + i], pins);
        const auto masks = pin_masks(s, d, order[lo + i], pins);
        choose_layers(g, scratch(g), o, layer_range(d, order[lo + i]), pins, masks, s.edges[n], s.layers[n], bound_edges(s, order[lo + i], s.edges[n]), s.stacks.of(order[lo + i]), s.first(order[lo + i]), out[i]);
        if (stacked) net_stacks(g, scratch(g), pins, masks, s.edges[n], out[i], through[i]);
      };
      par::parallel_for(0, m, 16, [&](std::size_t a, std::size_t b) {
        for (std::size_t i = a; i < b; ++i) choose(i);
      });
      for (std::size_t i = 0; i < m; ++i) {
        const std::size_t n = static_cast<std::size_t>(order[lo + i]);
        const auto& E = s.edges[n];
        auto& now = s.layers[n];
        bool conflict = false;
        for (std::size_t k = 0; k < E.size() && !conflict; ++k)
          conflict = out[i][k] != now[k] && static_cast<float>(g.layer_use(out[i][k], E[k]) + 1) > g.layer_cap(out[i][k], E[k]) + 1e-4f;
        if (stacked && !conflict) {
          const auto old = s.stacks.of(order[lo + i]);
          for (std::uint32_t q : through[i]) conflict = conflict || (!std::binary_search(old.begin(), old.end(), q) && full(q));
        }
        if (conflict) {
          choose(i);
          ++again;
        }
        for (std::size_t k = 0; k < E.size(); ++k) {
          if (out[i][k] == now[k]) continue;
          if (now[k] != kNoLayer) s.count_layer(order[lo + i], now[k], E[k], -1);
          s.count_layer(order[lo + i], out[i][k], E[k], 1);
          now[k] = out[i][k];
        }
        if (stacked) set_stacks(s, order[lo + i], through[i]);
      }
    }
    if (stacked) take_all_stacks(s, d);  // the same, stored compactly
  }
  HLOG_DEBUG_ID(log_la, "GRT-0030", "layer assignment: {} nets, {} rounds, {} nets chose again after a conflict", order.size(),
                passes + 1, again);
  s.layered = true;
}

/// Rip-up and reroute works in 2-D, but the vias that will pass through layers
/// take tracks from it. Estimates them: puts the pattern routes on layers once,
/// counts, and takes the routes off the layers again.
void estimate_stacks(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const std::vector<Id>& order, RunControl* ctl) {
  if (!o.layer_assignment || !counts_stacks(s.g)) return;
  if (scan_overflow(s, Region(s.full(), nullptr, s.g.nx()), 0.0, nullptr) <= 0.0) return;  // little to reroute, whatever the vias take
  if (ctl) ctl->stage_progress(0.08, "via estimate");
  layer_stage(s, d, o, 0, order);
  s.clear_layer_use();
  count_kept_layers(s);
  par::parallel_for(0, s.layers.size(), 1024, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t n = lo; n < hi; ++n)
      if (!s.is_kept(static_cast<Id>(n))) unlayer(s, static_cast<Id>(n));
  });
  s.layered = false;
}

/// Nets of layer groups with wire on other layers, although theirs have room
/// again (nets that had it have moved since): they choose once more, one by
/// one. Only nets inside `fence`. The nets changed.
std::vector<Id> return_to_layers(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const GBox& fence) {
  std::vector<Id> changed;
  if (!s.prio.any()) return changed;
  const RouteGraph& g = s.g;
  std::vector<int> pins;
  std::vector<std::uint8_t> out;
  std::vector<std::uint32_t> v;
  for (std::size_t n = 0; n < std::min({s.prio.of.size(), s.edges.size(), d.num_nets()}); ++n) {
    if (s.prio.of[n] == 0 || s.edges[n].empty() || s.is_kept(static_cast<Id>(n))) continue;
    const LayerRange range = s.prio.groups[s.prio.of[n] - 1u].range;
    const auto outside = [&](const std::vector<std::uint8_t>& ls) { return std::count_if(ls.begin(), ls.end(), [&](std::uint8_t l) { return l != kNoLayer && !range.has(l); }); };
    auto& now = s.layers[n];
    if (outside(now) == 0 || !fence.contains(s.box[n].x0, s.box[n].y0) || !fence.contains(s.box[n].x1, s.box[n].y1)) continue;
    const Id net = static_cast<Id>(n);
    const auto& E = s.edges[n];
    pin_nodes(s, d, net, pins);
    const auto masks = pin_masks(s, d, net, pins);
    choose_layers(g, scratch(g), o, range, pins, masks, E, now, bound_edges(s, net, E), s.stacks.of(net), s.first(net), out);
    if (outside(out) >= outside(now)) continue;
    s.save(net);
    s.touch(net);
    for (std::size_t k = 0; k < E.size(); ++k) {
      if (out[k] == now[k]) continue;
      if (now[k] != kNoLayer) s.count_layer(net, now[k], E[k], -1);
      s.count_layer(net, out[k], E[k], 1);
    }
    now = out;
    if (counts_stacks(g)) {
      net_stacks(g, scratch(g), pins, masks, E, now, v);
      set_stacks(s, net, v);
    }
    changed.push_back(net);
  }
  return changed;
}

/// Layers that overflow on edges with room on another one: vias counted after
/// the wires were placed can do that. The nets there choose their layers again,
/// one by one. Only nets inside `fence`. The nets changed.
std::vector<Id> spread_layers(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const GBox& fence) {
  RouteGraph& g = s.g;
  std::vector<Id> changed;
  if (s.oflag.size() < g.num_edges()) s.oflag.assign(g.num_edges(), 0);
  const auto over = [&](int l, std::uint32_t e) { return static_cast<float>(g.layer_use(l, e)) > g.layer_cap(l, e) + 1e-4f; };
  const std::size_t nn = std::min(s.edges.size(), d.num_nets());
  for (int round = 0; round < 3; ++round) {
    std::vector<std::vector<std::uint32_t>> parts(par::block_count(g.num_edges(), 1 << 14));
    const std::size_t eb = parts.empty() ? 0 : (g.num_edges() + parts.size() - 1) / parts.size();
    par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
      for (std::size_t k = b * eb; k < std::min<std::size_t>(g.num_edges(), (b + 1) * eb); ++k) {
        const auto e = static_cast<std::uint32_t>(k);
        if (g.overflow(e) > 0.0f) continue;
        for (int l : g.layers_of(e))
          if (over(l, e)) {
            s.oflag[e] = 1;
            parts[b].push_back(e);
            break;
          }
      }
    });
    std::vector<std::uint32_t> marked;
    GBox box;
    for (const auto& p : parts)
      for (std::uint32_t e : p) {
        marked.push_back(e);
        const auto [a, b] = g.ends(e);
        box.add(g.node_x(a), g.node_y(a));
        box.add(g.node_x(b), g.node_y(b));
      }
    if (marked.empty()) break;
    std::vector<std::vector<Id>> nets(par::block_count(nn, 4096));
    const std::size_t nb = nets.empty() ? 0 : (nn + nets.size() - 1) / nets.size();
    par::parallel_for_each(0, nets.size(), [&](std::size_t b) {
      for (std::size_t n = b * nb; n < std::min(nn, (b + 1) * nb); ++n) {
        const auto& E = s.edges[n];
        if (E.empty() || s.is_kept(static_cast<Id>(n)) || !s.box[n].overlaps(box) || !fence.contains(s.box[n].x0, s.box[n].y0) || !fence.contains(s.box[n].x1, s.box[n].y1)) continue;
        for (std::size_t k = 0; k < E.size(); ++k)
          if (s.oflag[E[k]] && s.layers[n][k] != kNoLayer && over(s.layers[n][k], E[k])) {
            nets[b].push_back(static_cast<Id>(n));
            break;
          }
      }
    });
    for (std::uint32_t e : marked) s.oflag[e] = 0;
    // Most of these nets have no better layers: all choose at once. After the
    // first one that changes, the others choose again, one by one.
    std::vector<Id> todo;
    for (const auto& part : nets) todo.insert(todo.end(), part.begin(), part.end());
    // Nets that may go anywhere make room for those that may not.
    std::stable_partition(todo.begin(), todo.end(), [&](Id n) { return layer_range(d, n).open() && s.prio.group(n) < 0; });
    std::vector<std::vector<std::uint8_t>> choice(todo.size());
    const auto choose = [&](std::size_t i) {
      thread_local std::vector<int> pins;
      const Id net = todo[i];
      const auto n = static_cast<std::size_t>(net);
      const auto& E = s.edges[n];
      const auto& now = s.layers[n];
      choice[i].clear();  // empty: keeps its layers
      bool bad = false;
      for (std::size_t k = 0; k < E.size() && !bad; ++k) bad = over(now[k], E[k]);
      if (!bad) return;
      pin_nodes(s, d, net, pins);
      choose_layers(g, scratch(g), o, layer_range(d, net), pins, pin_masks(s, d, net, pins), E, now, bound_edges(s, net, E), s.stacks.of(net), s.first(net), choice[i]);
      // Only for less overflow: a net must not go back and forth between
      // layers that are equally full, with a scan of all nets each time.
      std::size_t was = 0, is = 0;
      for (std::size_t k = 0; k < E.size(); ++k) {
        was += over(now[k], E[k]);
        is += static_cast<float>(g.layer_use(choice[i][k], E[k]) + (choice[i][k] != now[k])) > g.layer_cap(choice[i][k], E[k]) + 1e-4f;
      }
      if (is >= was) choice[i].clear();
    };
    par::parallel_for_each(0, todo.size(), choose);
    std::vector<int> pins;
    std::vector<std::uint32_t> v;
    const std::size_t before = changed.size();
    for (std::size_t i = 0; i < todo.size(); ++i) {
      if (changed.size() > before) choose(i);
      const auto& out = choice[i];
      if (out.empty()) continue;
      const Id net = todo[i];
      const auto& E = s.edges[static_cast<std::size_t>(net)];
      auto& now = s.layers[static_cast<std::size_t>(net)];
      s.save(net);
      s.touch(net);
      for (std::size_t k = 0; k < E.size(); ++k) {
        if (out[k] == now[k]) continue;
        if (now[k] != kNoLayer) s.count_layer(net, now[k], E[k], -1);
        s.count_layer(net, out[k], E[k], 1);
      }
      now = out;
      pin_nodes(s, d, net, pins);
      net_stacks(g, scratch(g), pins, pin_masks(s, d, net, pins), E, now, v);
      set_stacks(s, net, v);
      changed.push_back(net);
    }
    if (changed.size() == before) break;
  }
  std::sort(changed.begin(), changed.end());
  changed.erase(std::unique(changed.begin(), changed.end()), changed.end());
  return changed;
}

/// The layers of all routes. The vias are then not quite where the estimate had
/// them: repairs the overflow that is new. True if cancelled.
bool final_layers(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const std::vector<Id>& order, par::StageClock& clock,
                  RunControl* ctl) {
  if (ctl) ctl->stage_progress(0.9, "layer assignment");
  const bool stacked = counts_stacks(s.g);
  if (stacked) keep_overflow(s);
  layer_stage(s, d, o, o.layer_passes, order);
  return_to_layers(s, d, o, s.full());
  Scope sc;
  sc.window = sc.fence = Region(s.full(), nullptr, s.g.nx());
  if (!stacked) return ctl && ctl->cancelled();
  if (scan_overflow(s, sc.window, 0.0, nullptr, &s.base) <= 0.0 && scan_groups(s, sc.window, 0.0, nullptr, true) <= 0.0) {
    spread_layers(s, d, o, s.full());
    return ctl && ctl->cancelled();
  }
  clock.stage("via repair");
  sc.iterations = o.repair_iterations;
  sc.la = true;
  sc.base = &s.base;
  if (s.prio.any() && s.prio.mode == LayerGroupPriority::First) sc.who = Scope::OthersOnly;
  const bool cancelled = negotiate(s, d, o, sc, ctl, 0.92, 0.98, s.penalty).cancelled;
  if (!cancelled) spread_layers(s, d, o, s.full());
  return cancelled;
}

/// The part of the overflow that no route avoids, for the result and the log.
void report_crowds(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, GlobalRouteResult& res) {
  if (o.dense_spot_size <= 0 || res.total_overflow <= 0.0) return;
  find_crowds(s, d, o);
  if (s.crowds.any()) {
    res.pin_overflow = s.crowds.overflow;
    res.dense_spots = s.crowds.windows;
    const DenseSpot& w = s.crowds.spots.front();
    const double um = d.dbu_per_micron() > 0 ? d.dbu_per_micron() : 1.0;
    HLOG_INFO_ID(log_grt, "GRT-0006",
                 "pin density: at least {:.4g} of the overflow stays whatever the routes are, only moving cells helps; "
                 "worst at ({:.6g}, {:.6g}) - ({:.6g}, {:.6g}){}: {} nets must leave {}x{} GCells with {:.4g} tracks around them",
                 res.pin_overflow, static_cast<double>(w.area.xlo) / um, static_cast<double>(w.area.ylo) / um,
                 static_cast<double>(w.area.xhi) / um, static_cast<double>(w.area.yhi) / um, d.dbu_per_micron() > 0 ? " um" : "", w.nets,
                 w.size, w.size, w.tracks);
  }
  s.crowds.clear();
}

/// Pattern routes of all nets. With LayerGroupPriority::First, the nets with a
/// layer range before that, with rip-up and reroute among themselves: the
/// others find them in place.
void first_routes(GlobalRouter::State& s, const Design& d, const GlobalRouterOptions& o, const std::vector<Id>& order, RunControl* ctl,
                  par::StageClock& clock, GlobalRouteResult& res) {
  if (!s.prio.any() || s.prio.mode != LayerGroupPriority::First) return pattern_stage(s, d, o, order, ctl, res);
  std::vector<Id> rest = order;
  const auto mid = std::stable_partition(rest.begin(), rest.end(), [&](Id n) { return s.prio.group(n) >= 0; });
  const std::vector<Id> before(rest.begin(), mid);
  rest.erase(rest.begin(), mid);
  clock.stage("layer groups");
  pattern_stage(s, d, o, before, ctl, res);
  const GlobalRouteResult trees = res;
  Scope sc;
  sc.window = sc.fence = Region(s.full(), nullptr, s.g.nx());
  sc.iterations = o.max_iterations;
  sc.who = Scope::GroupsOnly;
  res.iterations += negotiate(s, d, o, sc, ctl, 0.0, 0.05, o.overflow_penalty).iterations;
  std::fill(s.g.hist_vec().begin(), s.g.hist_vec().end(), 0.0f);
  clock.stage("pattern route");
  pattern_stage(s, d, o, rest, ctl, res);
  res.steiner_points += trees.steiner_points;
  res.steiner_moved += trees.steiner_moved;
  res.steiner_dropped += trees.steiner_dropped;
}

/// What the nets with a layer range got.
void report_groups(const GlobalRouter::RangeStats& r, std::size_t given) {
  if (r.nets == 0) return;
  HLOG_INFO_ID(log_grt, "GRT-0007", "layer groups: {} nets, {} of them with wire on other layers ({} of {} GCell edges), {} made way for nets that fail their timing",
               r.nets, r.nets_outside, r.edges_outside, r.edges, given);
}

void set_totals(GlobalRouteResult& res, const GlobalRouteResult& t) {
  res.total_overflow = t.total_overflow;
  res.max_utilization = t.max_utilization;
  res.wirelength = t.wirelength;
  res.gcell_wirelength = t.gcell_wirelength;
  res.overflow_edges = t.overflow_edges;
  res.vias = t.vias;
  res.layer_overflow = t.layer_overflow;
  res.nets_routed = t.nets_routed;
  res.local_nets = t.local_nets;
  res.local_wirelength = t.local_wirelength;
  res.local_vias = t.local_vias;
}

}  // namespace

GlobalRouteResult GlobalRouter::route(const Design& design, RunControl* ctl) {
  State& s = *st_;
  par::StageClock clock("graph");
  const auto t_all = Clock::now();
  GlobalRouteResult res;
  s.trees = {};  // a full route uses spanning trees
  settle_detailed(s, opts_.keep_detailed);
  start_routes(s, design, opts_, gcell_grid(design));

  clock.stage("pattern route");
  auto t0 = Clock::now();
  const PinCacheScope cache(s, design);
  const std::vector<Id> order = net_order(s, design, true);
  res.nets_routed = order.size();
  first_routes(s, design, opts_, order, ctl, clock, res);
  if (!(ctl && ctl->cancelled())) {
    clock.stage("via estimate");
    estimate_stacks(s, design, opts_, order, ctl);
  }
  if (HLOG_ENABLED(log_grt, Debug)) {
    const GlobalRouteResult p = stats();
    HLOG_DEBUG_ID(log_grt, "GRT-0002", "pattern route: {} nets, wirelength {:.6g}, overflow {:.4g} on {} edges, {:.3f} s",
                  order.size(), p.gcell_wirelength, p.total_overflow, p.overflow_edges, since(t0));
  }

  // Negotiated rip-up and reroute.
  clock.stage("rip-up and reroute");
  Scope sc;
  sc.window = sc.fence = Region(s.full(), nullptr, s.g.nx());
  sc.iterations = opts_.max_iterations;
  if (s.prio.any() && s.prio.mode == LayerGroupPriority::First) sc.who = Scope::OthersOnly;
  const NegotiateStats ns = negotiate(s, design, opts_, sc, ctl, 0.1, 0.9, opts_.overflow_penalty);
  res.iterations += ns.iterations;
  s.penalty = std::max(static_cast<float>(opts_.overflow_penalty), ns.final_penalty);
  res.cancelled = ns.cancelled || (ctl && ctl->cancelled());

  if (opts_.shorten_passes > 0 && !res.cancelled) {
    clock.stage("shorten wires");
    shorten_stage(s, design, opts_, order, ctl);
    res.cancelled = ctl && ctl->cancelled();
  }

  if (opts_.layer_assignment && !res.cancelled) {
    clock.stage("layer assignment");
    res.cancelled = final_layers(s, design, opts_, order, clock, ctl);
  }
  clock.stage("pin connections");
  s.tidy();
  measure_all(s, design);
  clock.stage("final evaluation");
  set_totals(res, stats());
  if (!res.cancelled) report_crowds(s, design, opts_, res);
  if (!res.cancelled) report_groups(range_stats(design), ns.given);
  res.stages = clock.finish();
  HLOG_INFO_ID(log_grt, "GRT-0003",
               "global route: {} nets on {}x{} GCells, wirelength {:.6g}, vias {}, overflow {:.4g} on {} edges "
               "(3-D {:.4g}), {} rrr iterations, {:.3f} s{}",
               res.nets_routed, s.g.nx(), s.g.ny(), res.wirelength, res.vias, res.total_overflow, res.overflow_edges,
               res.layer_overflow, res.iterations, since(t_all), res.cancelled ? " (cancelled)" : "");
  return res;
}

RouteDemand GlobalRouter::pattern_demand(const Design& design, double gcell_rows, const GlobalRouter* kept) const {
  const auto t0 = Clock::now();
  GlobalRouterOptions o = opts_;
  if (gcell_rows > 0.0) {
    o.gcell_rows = gcell_rows;
    o.gcell_tracks = 0.0;
    o.grid_x = o.grid_y = 0;
  }
  GlobalRouter own(o);
  if (const State& from = kept ? *kept->st_ : *st_; from.stored) own.st_ = only_kept(from);
  State& s = *own.st_;
  start_routes(s, design, o, own.gcell_grid(design), true);
  const std::vector<Id> order = net_order(s, design, true);
  GlobalRouteResult res;
  pattern_stage(s, design, o, order, nullptr, res);
  estimate_stacks(s, design, o, order, nullptr);  // vias take tracks too

  const RouteGraph& g = s.g;
  RouteDemand d;
  d.grid = g.grid();
  for (auto* v : {&d.h_use, &d.h_cap, &d.v_use, &d.v_cap}) v->assign(g.num_nodes(), 0.0f);
  // Edges join GCell centers: a GCell gets the fuller one of its two.
  const auto take = [&](std::vector<float>& use, std::vector<float>& cap, int node, std::uint32_t e, bool first) {
    const auto k = static_cast<std::size_t>(node);
    const float u = static_cast<float>(g.use(e)), c = g.cap(e);
    if (first || u - c > use[k] - cap[k]) {
      use[k] = u;
      cap[k] = c;
    }
  };
  for (int y = 0; y < g.ny(); ++y)
    for (int x = 0; x < g.nx(); ++x) {
      const int k = g.node(x, y);
      if (x > 0) take(d.h_use, d.h_cap, k, g.h_edge(x - 1, y), true);
      if (x + 1 < g.nx()) take(d.h_use, d.h_cap, k, g.h_edge(x, y), x == 0);
      if (y > 0) take(d.v_use, d.v_cap, k, g.v_edge(x, y - 1), true);
      if (y + 1 < g.ny()) take(d.v_use, d.v_cap, k, g.v_edge(x, y), y == 0);
    }
  HLOG_VERBOSE(log_grt, "quick look at congestion: {} nets, {}x{} GCells, {:.3f} s", order.size(), g.nx(), g.ny(), since(t0));
  return d;
}

GlobalRouteResult GlobalRouter::run_stage(const Design& design, RouteStage stage, RunControl* ctl) {
  State& s = *st_;
  par::StageClock clock(stage == RouteStage::Steiner || stage == RouteStage::Pattern ? "graph" : "check");
  const auto t_all = Clock::now();
  GlobalRouteResult res;

  if (stage == RouteStage::Steiner) {
    // On a graph of its own: routes that exist stay as they are.
    const BinGrid grid = gcell_grid(design);
    const RouteGraph g(design, grid, usage_options(opts_, grid));
    clock.stage("Steiner trees");
    if (ctl) ctl->stage_progress(0.0, "Steiner trees");
    const std::size_t nn = design.num_nets();
    s.trees = {};
    s.trees.nx = g.nx();
    s.trees.ny = g.ny();
    s.trees.key.assign(nn, 0);
    s.trees.tree.resize(nn);
    struct Part {
      std::size_t nets = 0, points = 0, moved = 0, dropped = 0;
      double length = 0.0, spanning = 0.0;
    };
    const double w = static_cast<double>(grid.bin_width()), h = static_cast<double>(grid.bin_height());
    auto dbu = [&](const NetTree& t) {
      double sum = 0.0;
      for (const auto& [a, b] : t.edges) {
        const TreePoint p = t.pts[static_cast<std::size_t>(a)], q = t.pts[static_cast<std::size_t>(b)];
        sum += w * std::abs(p.x - q.x) + h * std::abs(p.y - q.y);
      }
      return sum;
    };
    const Part all = par::parallel_reduce(
        0, nn, 256, Part{},
        [&](std::size_t lo, std::size_t hi) {
          Part r;
          std::vector<int> pins;
          for (std::size_t n = lo; n < hi && !(ctl && ctl->cancelled()); ++n) {
            if (design.net(static_cast<Id>(n)).removed) continue;
            pin_nodes(s, design, static_cast<Id>(n), pins);
            s.trees.key[n] = pin_key(pins);
            if (pins.size() < 2) continue;
            const auto pts = tree_points(g, pins);
            NetTree& t = s.trees.tree[n];
            t = steiner_tree(pts);
            const SteinerFix f = fix_steiner_points(t, kSteinerRadius, SteinerSpot{g, false});
            ++r.nets;
            r.points += static_cast<std::size_t>(t.steiner_points());
            r.moved += static_cast<std::size_t>(f.moved);
            r.dropped += static_cast<std::size_t>(f.dropped);
            r.length += dbu(t);
            r.spanning += pins.size() == 2 ? dbu(t) : dbu(spanning_tree(pts));
          }
          return r;
        },
        [](Part a, const Part& b) {
          a.nets += b.nets;
          a.points += b.points;
          a.moved += b.moved;
          a.dropped += b.dropped;
          a.length += b.length;
          a.spanning += b.spanning;
          return a;
        });
    res.cancelled = ctl && ctl->cancelled();
    if (res.cancelled) s.trees = {};
    s.trees.on = !res.cancelled;
    res.nets_routed = all.nets;
    res.steiner_points = all.points;
    res.steiner_moved = all.moved;
    res.steiner_dropped = all.dropped;
    res.wirelength = all.length;
    res.spanning_length = all.spanning;
    res.stages = clock.finish();
    HLOG_INFO_ID(log_grt, "GRT-0004",
                 "Steiner trees: {} nets, length {:.6g} (spanning trees {:.6g}), {} Steiner points, {} moved off "
                 "blocked GCells, {} dropped, {:.3f} s{}",
                 all.nets, all.length, all.spanning, all.points, all.moved, all.dropped, since(t_all),
                 res.cancelled ? " (cancelled)" : "");
    return res;
  }

  if (stage == RouteStage::Pattern) {
    start_routes(s, design, opts_, gcell_grid(design));
    clock.stage("pattern route");
    const std::vector<Id> order = net_order(s, design, true);
    res.nets_routed = order.size();
    first_routes(s, design, opts_, order, ctl, clock, res);
  if (!(ctl && ctl->cancelled())) {
    clock.stage("via estimate");
    estimate_stacks(s, design, opts_, order, ctl);
  }
    res.cancelled = ctl && ctl->cancelled();
    if (res.cancelled) {  // some nets have no route
      s.kept_stack = s.g.stack();
      s.kept_grid = s.g.grid();
      s.routed = false;
    }
  } else {
    if (!s.routed) throw std::runtime_error("no routes yet: run 'global_route pattern' first");
    if (!routes_current(design))
      throw std::runtime_error("the design or its routing grid changed since it was routed: run 'global_route' or 'global_route pattern' first");
    if (s.prio.mode != opts_.layer_group_priority || s.prio.timing != opts_.timing) set_groups(s, design, opts_, opts_.timing && s.ask_slack ? s.ask_slack() : nullptr);
    const std::vector<Id> order = net_order(s, design, false);
    res.nets_routed = order.size();
    if (stage == RouteStage::RipupReroute) {
      clock.stage("rip-up and reroute");
      Scope sc;
      sc.window = sc.fence = Region(s.full(), nullptr, s.g.nx());
      sc.iterations = opts_.max_iterations;
      sc.la = s.layered;
      if (s.prio.any() && s.prio.mode == LayerGroupPriority::First) sc.who = Scope::OthersOnly;
      const NegotiateStats ns = negotiate(s, design, opts_, sc, ctl, 0.0, 1.0, s.penalty);
      res.iterations = ns.iterations;
      s.penalty = std::max(static_cast<float>(opts_.overflow_penalty), ns.final_penalty);
      res.cancelled = ns.cancelled;
      if (opts_.shorten_passes > 0 && !res.cancelled) {
        clock.stage("shorten wires");
        shorten_stage(s, design, opts_, order, ctl);
        res.cancelled = ctl && ctl->cancelled();
      }
    } else {
      clock.stage("layer assignment");
      res.cancelled = final_layers(s, design, opts_, order, clock, ctl);
    }
  }
  clock.stage("pin connections");
  s.tidy();
  measure_all(s, design);
  clock.stage("final evaluation");
  set_totals(res, stats());
  if (!res.cancelled) report_crowds(s, design, opts_, res);
  res.stages = clock.finish();
  HLOG_INFO_ID(log_grt, "GRT-0005", "{}: {} nets, wirelength {:.6g}, overflow {:.4g} on {} edges, {} rrr iterations, {:.3f} s{}",
               route_stage_name(stage), res.nets_routed, res.wirelength, res.total_overflow, res.overflow_edges, res.iterations,
               since(t_all), res.cancelled ? " (cancelled)" : "");
  return res;
}

const char* route_stage_name(RouteStage s) {
  switch (s) {
    case RouteStage::Steiner: return "steiner";
    case RouteStage::Pattern: return "pattern";
    case RouteStage::RipupReroute: return "ripup_reroute";
    default: return "layer_assign";
  }
}

bool GlobalRouter::complete() const { return st_->routed && (st_->layered || !opts_.layer_assignment); }
bool GlobalRouter::has_steiner_trees() const { return st_->trees.on; }

bool GlobalRouter::routes_current(const Design& design) const {
  const State& s = *st_;
  if (!s.routed || s.edges.size() != design.num_nets() || macro_key(design) != s.macro_key || obs_key(design, s.g.stack()) != s.obs_key) return false;
  const GlobalRouterOptions& m = s.made_with;
  if (m.bottom_routing_layer != opts_.bottom_routing_layer || m.top_routing_layer != opts_.top_routing_layer ||
      m.macro_blocked_layers != opts_.macro_blocked_layers ||
      m.local_net_tracks != opts_.local_net_tracks || m.pg_reserve != opts_.pg_reserve || m.pg_mar_factor != opts_.pg_mar_factor || m.routing_blockages != opts_.routing_blockages ||
      m.stacked_via_tracks != opts_.stacked_via_tracks || m.direct_pin_connection_gcells != opts_.direct_pin_connection_gcells || m.direct_pin_connection_length != opts_.direct_pin_connection_length ||
      m.direct_pin_connection_in_dbu != opts_.direct_pin_connection_in_dbu)
    return false;
  const BinGrid g = gcell_grid(design);
  if (g.nx() != s.g.nx() || g.ny() != s.g.ny() || g.region() != s.g.grid().region()) return false;
  std::atomic<bool> same{true};
  par::parallel_for(0, design.num_nets(), 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t n = lo; n < hi && same.load(std::memory_order_relaxed); ++n) {
      if (design.net(static_cast<Id>(n)).removed) {
        if (!s.edges[n].empty()) same = false;
        continue;
      }
      if ((s.hold_of(static_cast<Id>(n)) & kWhole) != 0 && (s.hold_of(static_cast<Id>(n)) & kStays) != 0) {
        if (pins_moved(design, s, static_cast<Id>(n))) same = false;
        continue;
      }
      pin_nodes(s, design, static_cast<Id>(n), pins);
      if (pin_key(pins) != s.key[n]) same = false;
    }
  });
  return same;
}

GlobalRouteResult GlobalRouter::route(const Design& design, CongestionMap& map, RunControl* ctl) {
  GlobalRouteResult r = route(design, ctl);
  const RouteGraph& g = st_->g;
  if (map.nx() != g.nx() || map.ny() != g.ny() || map.region() != g.grid().region()) map = make_map(design);
  map.clear_demand();
  const bool tracks = opts_.capacity_per_gcell <= 0.0;
  for (int y = 0; y < g.ny(); ++y)
    for (int x = 0; x < g.nx(); ++x) {
      double dsum = 0.0;
      auto inc = [&](std::uint32_t e) { dsum += 0.5 * g.use(e) * (tracks ? 1.0 : g.edge_length(e)); };
      if (x > 0) inc(g.h_edge(x - 1, y));
      if (x + 1 < g.nx()) inc(g.h_edge(x, y));
      if (y > 0) inc(g.v_edge(x, y - 1));
      if (y + 1 < g.ny()) inc(g.v_edge(x, y));
      if (tracks)
        for (int l = 0; l < g.num_layers(); ++l) dsum += static_cast<double>(g.stack_tracks(l)) * g.stacks(l, g.node(x, y));
      if (dsum != 0.0) map.add_demand(x, y, dsum);
    }
  return r;
}

// ---------------------------------------------------------------------------
// Incremental
// ---------------------------------------------------------------------------

RerouteResult GlobalRouter::reroute(const Design& design, const RerouteRequest& req, RunControl* ctl) {
  State& s = *st_;
  RerouteResult res;
  const auto t0 = Clock::now();
  if (!s.routed) {
    const GlobalRouteResult r = route(design, ctl);
    res.nets_rerouted = r.nets_routed;
    res.total_overflow = r.total_overflow;
    res.cancelled = r.cancelled;
    res.seconds = since(t0);
    return res;
  }
  s.resize_nets(design.num_nets());
  settle_detailed(s, opts_.keep_detailed);
  const GBox F = req.fence ? s.gbox(*req.fence).intersect(s.full()) : s.full();
  double wl_before = 0.0;

  // Selected live nets; removed nets are just ripped up.
  std::vector<Id> nets;
  nets.reserve(req.nets.size());
  {
    DirtySet seen;
    for (Id n : req.nets) {
      if (static_cast<std::size_t>(n) >= s.edges.size() || seen.test(n)) continue;
      seen.mark(n);
      if (!net_live(design, n)) {
        s.forget(n);
        rip(s, n);
        s.box[static_cast<std::size_t>(n)] = {};
        s.key[static_cast<std::size_t>(n)] = 0;
        s.vias[static_cast<std::size_t>(n)] = 0;
        s.place[static_cast<std::size_t>(n)] = s.length[static_cast<std::size_t>(n)] = 0;
        set_local(s, n, {});
        set_stacks(s, n, {});
        continue;
      }
      if (s.is_kept(n) && !pins_moved(design, s, n)) {
        ++res.nets_kept;
        continue;
      }
      free_rest(s, design, n);
      nets.push_back(n);
    }
  }
  const std::function<double(Id)> slack = opts_.timing && s.ask_slack && !nets.empty() ? s.ask_slack() : nullptr;
  if (s.prio.mode != opts_.layer_group_priority || s.prio.timing != opts_.timing) set_groups(s, design, opts_, slack);
  // Boxes from the current pins too (pins may have moved).
  par::parallel_for(0, nets.size(), 256, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t k = lo; k < hi; ++k) {
      const Id n = nets[k];
      pin_nodes(s, design, n, pins);
      GBox b = s.box[static_cast<std::size_t>(n)];
      for (int p : pins) b.add(s.g.node_x(p), s.g.node_y(p));
      s.box[static_cast<std::size_t>(n)] = b;
    }
  });
  // Repair region: the union of each net's box plus the repair margin, inside
  // the fence (a mask, not one bounding box: nets far apart must not make
  // the whole die the repair window). The bounding box alone is used when
  // the boxes cover most of it anyway.
  GBox wb;
  long long area_sum = 0;
  for (Id n : nets) {
    const GBox b = s.box[static_cast<std::size_t>(n)].expanded(opts_.repair_margin, s.g.nx(), s.g.ny()).intersect(F);
    wb.add(b);
    area_sum += b.area();
  }
  Region win(wb, nullptr, s.g.nx());
  if (!wb.empty() && area_sum < wb.area() / 2) {
    s.mask.assign(s.g.num_nodes(), 0);
    for (Id n : nets) {
      const GBox b = s.box[static_cast<std::size_t>(n)].expanded(opts_.repair_margin, s.g.nx(), s.g.ny()).intersect(F);
      for (int y = b.y0; y <= b.y1; ++y)
        std::fill_n(s.mask.begin() + static_cast<std::ptrdiff_t>(y) * s.g.nx() + b.x0, b.x1 - b.x0 + 1, 1);
    }
    win.mask = &s.mask;
  }
  const bool repair = req.repair && !wb.empty();
  if (repair) keep_overflow(s);  // the repair fixes only growth
  const double overflow_before = repair || req.report ? scan_overflow(s, win, 0.0, nullptr) : 0.0;
  const double groups_before = repair ? scan_groups(s, win, 0.0, nullptr, false) : 0.0;
  if (req.report) {
    res.overflow_before = overflow_before;
    wl_before = stats().wirelength;
  }

  // Only now, for a net that joins a group: the overflow kept above is that of the group without it.
  for (Id n : nets) set_group(s, design, n, slack);
  if (!opts_.pin_timing || !s.ask_pins) s.crit.clear();
  else if (!nets.empty()) {
    const NetTimings timing = s.ask_pins(false);
    if (!timing) s.crit.clear();
    else if (s.crit.empty()) set_crit(s, design, opts_, timing);
    else
      par::parallel_for(0, nets.size(), 256, [&](std::size_t lo, std::size_t hi) {
        for (std::size_t k = lo; k < hi; ++k) {
          NetTiming t;
          s.crit[static_cast<std::size_t>(nets[k])] = timing(nets[k], t) ? make_crit(s, design, opts_, nets[k], t) : nullptr;
        }
      });
  }
  if (s.prio.any()) std::stable_partition(nets.begin(), nets.end(), [&](Id n) { return s.prio.group(n) >= 0; });

  // Reroute the selected nets (maze, layers inline).
  if (ctl) ctl->stage_progress(0.0, std::format("reroute {} nets", nets.size()));
  std::size_t skipped = 0;
  const float pen = opts_.incremental_penalty > 0 ? static_cast<float>(opts_.incremental_penalty) : s.penalty;
  const Region Fr(F, nullptr, s.g.nx());
  std::vector<std::uint8_t> rerouted(nets.size(), 0);
  std::vector<Id> done_nets;
  bool ok = !run_speculative(
                 s, design, opts_, pen, nets, F, nullptr, opts_.layer_assignment, false, ctl,
                 [&](std::uint32_t) { return Fr; },
                 [&](std::uint32_t k, bool routed) {
                   skipped += !routed;
                   if (routed) rerouted[k] = 1;
                 })
                 .cancelled;
  // Pin keys of the nets now routed to their current pins. The others keep
  // their key: update() still sees that their pins moved.
  par::parallel_for(0, nets.size(), 256, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t k = lo; k < hi; ++k) {
      if (!rerouted[k]) continue;
      pin_nodes(s, design, nets[k], pins);
      s.key[static_cast<std::size_t>(nets[k])] = pin_key(pins);
    }
  });
  for (std::size_t k = 0; k < nets.size(); ++k)
    if (rerouted[k]) done_nets.push_back(nets[k]);
  measure_nets(s, design, done_nets);
  res.nets_rerouted = nets.size() - skipped;
  res.nets_skipped = skipped;
  const double t_reroute = since(t0);

  // Repair the overflow the reroute caused in the region: only nets with
  // routes there, only their part inside it.
  if (ok && repair) {
    if (opts_.layer_assignment && s.layered) measure_nets(s, design, return_to_layers(s, design, opts_, F));
    Scope sc;
    sc.window = sc.fence = win;
    sc.all_nets = false;
    sc.la = opts_.layer_assignment;
    sc.measure = true;
    sc.base = &s.base;
    sc.enough = overflow_before + groups_before;  // growth here may be made up for there: more iterations move many nets for little
    sc.iterations = req.repair_iterations >= 0 ? req.repair_iterations : opts_.repair_iterations;
    if (s.prio.any() && s.prio.mode == LayerGroupPriority::First) {
      sc.who = Scope::GroupsOnly;
      const NegotiateStats ns = negotiate(s, design, opts_, sc, ctl, 0.1, 0.2, pen);
      res.iterations = ns.iterations;
      res.nets_repaired = ns.ripped;
      ok = !ns.cancelled;
      sc.who = Scope::OthersOnly;
    }
    if (ok) {
      const NegotiateStats ns = negotiate(s, design, opts_, sc, ctl, 0.2, 1.0, pen);
      res.iterations += ns.iterations;
      res.nets_repaired += ns.ripped;
      ok = !ns.cancelled;
    }
  }
  if (ok && opts_.layer_assignment && s.layered && (counts_stacks(s.g) || s.prio.any())) measure_nets(s, design, spread_layers(s, design, opts_, F));
  if (req.report) {
    res.overflow_after = scan_overflow(s, win, 0.0, nullptr);
    const GlobalRouteResult t = stats();
    res.total_overflow = t.total_overflow;
    res.wirelength_delta = t.wirelength - wl_before;
  }
  s.tidy();
  res.cancelled = !ok;
  res.seconds = since(t0);
  HLOG_DEBUG_ID(log_inc, "GRT-0020",
                "reroute: {} nets ({} kept: not connectable inside the fence) in {:.4f} s; repair region {}x{} GCells "
                "({}), {} iterations, {} rip-ups, {:.4f} s total",
                res.nets_rerouted, res.nets_skipped, t_reroute, wb.empty() ? 0 : wb.x1 - wb.x0 + 1,
                wb.empty() ? 0 : wb.y1 - wb.y0 + 1, win.mask ? "masked" : "box", res.iterations, res.nets_repaired,
                res.seconds);
  return res;
}

RerouteResult GlobalRouter::reroute_region(const Design& design, const Rect& area, bool repair, RunControl* ctl,
                                           bool report) {
  State& s = *st_;
  if (!s.routed) return reroute(design, {}, ctl);
  s.resize_nets(design.num_nets());
  const GBox F = s.gbox(area).intersect(s.full());
  RerouteRequest req;
  req.fence = area;
  req.repair = repair;
  req.report = report;
  const std::size_t nn = design.num_nets();
  std::vector<std::uint8_t> pick(nn, 0);
  // The boxes leave out directly joined pins: those are this close.
  const int direct = s.direct.on() ? 2 + static_cast<int>(s.direct.length() / std::max<Dbu>(1, std::min(s.g.grid().bin_width(), s.g.grid().bin_height()))) : 0;
  par::parallel_for(0, nn, 2048, [&](std::size_t lo, std::size_t hi) {
    std::vector<int> pins;
    for (std::size_t n = lo; n < hi; ++n) {
      if (design.net(static_cast<Id>(n)).removed || !s.box[n].expanded(direct, s.g.nx(), s.g.ny()).overlaps(F)) continue;
      bool hit = false;
      for (std::uint32_t e : s.edges[n])
        if (s.edge_in(e, F)) {
          hit = true;
          break;
        }
      if (!hit) {
        pin_nodes(s, design, static_cast<Id>(n), pins);
        const bool moved = place_key(design, static_cast<Id>(n)) != s.place[n];
        if (pins.size() >= 2 || moved)
          for (int p : pins) hit = hit || F.contains(s.g.node_x(p), s.g.node_y(p));
        if (!hit && moved && direct > 0)
          for (Id p : design.net_pins(static_cast<Id>(n))) {
            const auto [x, y] = s.g.grid().bin_of(pin_location(design, p));
            hit = hit || F.contains(x, y);
          }
      }
      pick[n] = hit;
    }
  });
  for (std::size_t n = 0; n < nn; ++n)
    if (pick[n]) req.nets.push_back(static_cast<Id>(n));
  HLOG_DEBUG_ID(log_inc, "GRT-0021", "region reroute: {} nets in GCells [{},{}]-[{},{}]", req.nets.size(), F.x0, F.y0,
                F.x1, F.y1);
  return reroute(design, req, ctl);
}

void GlobalRouter::set_timing(std::function<std::function<double(Id)>()> slack) { st_->ask_slack = std::move(slack); }
void GlobalRouter::set_pin_timing(std::function<NetTimings(bool)> ask) { st_->ask_pins = std::move(ask); }

bool GlobalRouter::route_is_current(const Design& design, Id net) const {
  const State& s = *st_;
  const auto i = static_cast<std::size_t>(net);
  return s.routed && i < s.place.size() && net_live(design, net) && s.place[i] != 0 && place_key(design, net) == s.place[i];
}

GlobalRouter::RangeStats GlobalRouter::range_stats(const Design& design) const {
  const State& s = *st_;
  RangeStats r;
  for (std::size_t n = 0; n < std::min(s.edges.size(), design.num_nets()); ++n) {
    const Net& net = design.nets()[n];
    if (net.removed || !net.has_layers()) continue;
    const LayerRange range = layer_range(design, static_cast<Id>(n));
    ++r.nets;
    std::size_t out = 0;
    for (std::uint8_t l : s.layers[n]) out += l != kNoLayer && !range.has(l);
    r.edges += s.layers[n].size();
    r.edges_outside += out;
    r.nets_outside += out > 0;
  }
  return r;
}

RerouteResult GlobalRouter::update(const Design& design, RunControl* ctl) {
  State& s = *st_;
  const auto t0 = Clock::now();
  const BinGrid grid = gcell_grid(design);
  const bool grid_changed = !s.routed || grid.nx() != s.g.nx() || grid.ny() != s.g.ny() ||
                            grid.region() != s.g.grid().region() || s.floorplan_changed;
  bool macros = s.macros_changed;
  if (!macros && !grid_changed && (!s.attached || s.dirty_all)) macros = macro_key(design) != s.macro_key;
  if (grid_changed || macros) {
    HLOG_DEBUG_ID(log_inc, "GRT-0022", "update: {} changed: full route",
                  grid_changed ? "GCell grid or floorplan" : "macro placement (capacities)");
    RerouteResult res;
    const GlobalRouteResult r = route(design, ctl);
    res.nets_rerouted = r.nets_routed;
    res.total_overflow = r.total_overflow;
    res.cancelled = r.cancelled;
    res.seconds = since(t0);
    return res;
  }
  s.resize_nets(design.num_nets());
  settle_detailed(s, opts_.keep_detailed);
  if (const std::uint64_t k = obs_key(design, s.g.stack()); k != s.obs_key) {
    HLOG_DEBUG_ID(log_inc, "GRT-0025", "update: cells with metal on routing layers moved: capacities read again");
    s.g.update_blocked(design, usage_options(s.made_with, s.g.grid()));
    s.obs_key = k;
  }
  // Candidates: dirty nets (attached, tracking) or all, plus new nets.
  std::vector<Id> cand;
  const std::size_t nn = s.edges.size();
  const bool all = !s.attached || s.dirty_all;
  std::vector<std::uint8_t> changed(all ? nn : 0, 0);
  // 0: up to date. 3: pins moved, but its wires are all kept and reach them. 1: reroute. 2: pins moved, but stay in their GCells: the
  // route stays, only its wires inside those GCells change.
  auto check = [&](Id n, std::vector<int>& pins) -> std::uint8_t {
    const std::size_t i = static_cast<std::size_t>(n);
    if (!net_live(design, n)) return !s.edges[i].empty() || s.length[i] > 0;
    const std::uint64_t at = place_key(design, n);
    if (const std::uint8_t h = s.hold_of(n); (h & kWhole) != 0 && (h & kStays) != 0) {
      if ((h & kAll) != 0 ? ((at ^ s.place[i]) & ~kRangeBits) == 0 : at == s.place[i]) return 0;
      if ((h & kAll) != 0 && all_joined(design, s, n)) return 3;
      pin_nodes(s, design, n, pins);
      return 1;
    }
    if (at == s.place[i]) return 0;
    pin_nodes(s, design, n, pins);  // for the reroute, too
    if (((at ^ s.place[i]) & kRangeBits) != 0) return 1;
    return pin_key(pins) == s.key[i] ? 2 : 1;
  };
  std::vector<Id> inside, reached;
  if (all) {
    par::parallel_for(0, nn, 2048, [&](std::size_t lo, std::size_t hi) {
      std::vector<int> pins;
      for (std::size_t n = lo; n < hi; ++n) changed[n] = check(static_cast<Id>(n), pins);
    });
    for (std::size_t n = 0; n < nn; ++n)
      if (changed[n] == 3) reached.push_back(static_cast<Id>(n));
      else if (changed[n]) (changed[n] == 1 ? cand : inside).push_back(static_cast<Id>(n));
  } else {
    std::vector<Id> ids(s.dirty.ids().begin(), s.dirty.ids().end());
    std::sort(ids.begin(), ids.end());
    constexpr std::size_t kNets = 64;
    struct Part {
      std::vector<Id> cand, inside, reached;
      std::vector<std::size_t> sizes;
      std::vector<int> nodes;
    };
    std::vector<Part> parts((ids.size() + kNets - 1) / kNets);
    par::parallel_for_each(0, parts.size(), [&](std::size_t k) {
      Part& q = parts[k];
      std::vector<int> pins;
      for (std::size_t i = k * kNets; i < std::min(ids.size(), (k + 1) * kNets); ++i) {
        pins.clear();
        const std::uint8_t c = static_cast<std::size_t>(ids[i]) < nn ? check(ids[i], pins) : 0;
        if (c == 2) q.inside.push_back(ids[i]);
        if (c == 3) q.reached.push_back(ids[i]);
        if (c != 1) continue;
        q.cand.push_back(ids[i]);
        q.sizes.push_back(pins.size());
        q.nodes.insert(q.nodes.end(), pins.begin(), pins.end());
      }
    });
    auto& f = s.few_pins;
    f.begin.assign(1, 0);
    for (const Part& q : parts) {
      cand.insert(cand.end(), q.cand.begin(), q.cand.end());
      inside.insert(inside.end(), q.inside.begin(), q.inside.end());
      reached.insert(reached.end(), q.reached.begin(), q.reached.end());
      for (std::size_t z : q.sizes) f.begin.push_back(f.begin.back() + z);
      f.nodes.insert(f.nodes.end(), q.nodes.begin(), q.nodes.end());
    }
    f.nets = cand;
  }
  struct DropPins {
    State& s;
    ~DropPins() { s.few_pins = {}; }
  } drop_pins{s};
  const std::size_t checked = all ? nn : s.dirty.size();
  s.dirty.clear();
  s.dirty_all = false;
  for (Id n : reached) {
    s.save(n);
    s.place[static_cast<std::size_t>(n)] = place_key(design, n);
    s.key[static_cast<std::size_t>(n)] = 0;  // free again, it gets a new route
  }
  // First these: with local_net_tracks they change the capacities.
  for (Id n : inside) {
    s.save(n);
    s.touch(n);
  }
  measure_nets(s, design, inside);
  s.tidy();
  RerouteResult res;
  if (!cand.empty()) {
    RerouteRequest req;
    req.nets = std::move(cand);
    res = reroute(design, req, ctl);
  }
  res.nets_local = inside.size();
  res.seconds = since(t0);
  HLOG_DEBUG_ID(log_inc, "GRT-0023", "update: checked {} nets, {} changed GCells, {:.4f} s", checked,
                res.nets_rerouted + res.nets_skipped, res.seconds);
  return res;
}

void GlobalRouter::attach(Design& design) {
  State& s = *st_;
  if (s.attached == &design) return;
  detach();
  design.subscribe(&s.listener);
  s.attached = &design;
  s.dirty_all = true;  // changes before attaching are unknown
}

void GlobalRouter::detach() {
  State& s = *st_;
  if (!s.attached) return;
  s.attached->unsubscribe(&s.listener);
  s.attached = nullptr;
}

void GlobalRouter::begin_trial() {
  State& s = *st_;
  s.trial = true;
  s.trial_set.clear();
  s.saved.clear();
}
void GlobalRouter::commit_trial() {
  State& s = *st_;
  s.trial = false;
  s.trial_set.clear();
  s.saved.clear();
  s.tidy();
}
void GlobalRouter::rollback_trial() {
  State& s = *st_;
  s.trial = false;
  restore(s, s.saved);
  HLOG_DEBUG_ID(log_inc, "GRT-0024", "trial rolled back: {} nets restored", s.saved.size());
  s.trial_set.clear();
  s.saved.clear();
  s.tidy();
}
bool GlobalRouter::in_trial() const { return st_->trial; }

// ---------------------------------------------------------------------------
// Taking routes out
// ---------------------------------------------------------------------------

namespace {
bool has_route(const GlobalRouter::State& s, std::size_t n) { return !s.edges[n].empty() || s.length[n] > 0; }
}  // namespace

struct GlobalRouter::RemovedRoutes::Data {
  std::shared_ptr<const StoredWires> stored;  // of `saved`
  std::uint64_t made = 0;         // State::made they belong to
  std::vector<Saved> saved;
  std::unique_ptr<State> whole;   // remove_all_routes()
  std::size_t nets = 0;
};
GlobalRouter::RemovedRoutes::RemovedRoutes() = default;
GlobalRouter::RemovedRoutes::~RemovedRoutes() = default;
GlobalRouter::RemovedRoutes::RemovedRoutes(RemovedRoutes&&) noexcept = default;
GlobalRouter::RemovedRoutes& GlobalRouter::RemovedRoutes::operator=(RemovedRoutes&&) noexcept = default;
std::size_t GlobalRouter::RemovedRoutes::nets() const { return data_ ? data_->nets : 0; }

namespace {
/// Gives a net without a route its kept wires, as they are stored, with their
/// tracks. `whole`: they are all it needs, else the next update() adds the rest.
void lay_kept(GlobalRouter::State& s, const Design& design, Id n, bool whole) {
  const auto i = static_cast<std::size_t>(n);
  Held h = make_held(s, n, whole);
  add(s, n, h.edges, h.layers.data());
  if (!whole) s.held[n] = std::move(h);
  std::vector<int> pins;
  pin_nodes(s, design, n, pins);
  s.recompute_box(n, pins);
  if (counts_stacks(s.g)) {
    std::vector<std::uint32_t> st;
    net_stacks(s.g, scratch(s.g), pins, pin_masks(s, design, n, pins), s.edges[i], s.layers[i], st);
    set_stacks(s, n, std::move(st));
  }
  measure_nets(s, design, std::span(&n, 1));
}
}  // namespace

GlobalRouter::RemovedRoutes GlobalRouter::remove_routes(const Design& design, std::span<const Id> nets, bool with_kept) {
  State& s = *st_;
  RemovedRoutes out;
  if (!s.routed && !s.stored) return out;
  s.tidy();
  out.data_ = std::make_unique<RemovedRoutes::Data>();
  out.data_->made = s.made;
  out.data_->stored = s.stored;
  for (Id n : nets) {
    const auto i = static_cast<std::size_t>(n);
    if (n < 0 || !has_wires(n)) continue;
    const std::uint8_t hold = s.hold_of(n);
    const bool rest = (hold & kFixed) != 0 && !with_kept;  // something stays
    if (rest && (s.all_fixed(n) || ((hold & kWhole) == 0 && (!s.routed || s.key[i] == 0)))) continue;  // nothing goes
    Saved v{};
    v.net = n;
    v.hold = hold;
    if (s.routed) {
      s.save(n);
      const auto st = s.stacks.of(n);
      v.stacks.assign(st.begin(), st.end());
      v.key = s.key[i];
      v.box = s.box[i];
      v.vias = s.vias[i];
      v.place = s.place[i];
      v.length = s.length[i];
      if (!s.local.empty()) v.local = s.local[i];
      for (std::size_t k = 0; k < s.edges[i].size(); ++k) {
        s.count(n, s.edges[i][k], -1);
        if (s.layers[i][k] != kNoLayer) s.count_layer(n, s.layers[i][k], s.edges[i][k], -1);
      }
      v.edges = std::exchange(s.edges[i], {});  // as they are: free_rest() may change them
      v.layers = std::exchange(s.layers[i], {});
      s.box[i] = {};
      s.key[i] = s.place[i] = s.length[i] = 0;
      s.vias[i] = 0;
      set_local(s, n, {});
      set_stacks(s, n, {});
      s.dirty.mark(n);
    }
    if (rest) {
      s.set_hold(n, kStored | kFixed);
      s.loosened = true;
      if (s.routed) lay_kept(s, design, n, false);
    } else {
      s.forget(n);
    }
    out.data_->saved.push_back(std::move(v));
  }
  out.data_->nets = out.data_->saved.size();
  s.tidy();
  return out;
}

namespace {
/// A state without routes, but with the kept wires of `s`.
std::unique_ptr<GlobalRouter::State> only_kept(const GlobalRouter::State& s) {
  auto out = std::make_unique<GlobalRouter::State>();
  if (!s.stored) return out;
  out->hold = s.hold;
  bool fewer = s.loosened;
  for (std::size_t n = 0; n < out->hold.size(); ++n)
    if (std::uint8_t& h = out->hold[n]; h != 0 && !s.all_fixed(static_cast<Id>(n))) {
      const std::uint8_t now = (h & kFixed) != 0 ? kStored | kFixed : 0;
      fewer = fewer || now != h;
      h = now;
    }
  out->keep_detailed = s.keep_detailed;
  out->stored = s.stored;
  out->loosened = fewer;  // else the two share them
  out->tidy();
  if (!out->stored) return out;
  out->kept_stack = s.stack();
  out->tracks = s.tracks;
  out->kept_grid = s.grid();
  return out;
}
}  // namespace

void GlobalRouter::clear_routes() { st_ = only_kept(*st_); }

GlobalRouter::RemovedRoutes GlobalRouter::remove_all_routes(bool with_kept) {
  RemovedRoutes out;
  const State& s = *st_;
  if (!s.routed && (!s.stored || !with_kept)) return out;
  out.data_ = std::make_unique<RemovedRoutes::Data>();
  if (s.routed)
    for (std::size_t n = 0; n < s.edges.size(); ++n) out.data_->nets += has_route(s, n) && (with_kept || !s.all_fixed(static_cast<Id>(n)));
  else out.data_->nets = s.stored->nets().size();
  auto left = with_kept ? std::make_unique<State>() : only_kept(s);
  out.data_->whole = std::exchange(st_, std::move(left));
  return out;
}

std::size_t GlobalRouter::restore_routes(RemovedRoutes removed) {
  if (!removed.data_) return 0;
  RemovedRoutes::Data& r = *removed.data_;
  if (r.whole) {
    if (st_->routed) return 0;
    st_ = std::move(r.whole);
    return r.nets;
  }
  State& s = *st_;
  if (s.made != r.made) return 0;
  std::size_t back = 0;
  std::vector<Id> nets;
  for (Saved& v : r.saved) {
    const auto i = static_cast<std::size_t>(v.net);
    if ((s.hold_of(v.net) & (kFixed | kWhole)) == (kFixed | kWhole)) continue;  // new wires that are kept, too
    if (s.routed) {
      // Layers were assigned to all routes since: one without them does not fit in.
      if (s.layered && std::find(v.layers.begin(), v.layers.end(), kNoLayer) != v.layers.end()) continue;
      rip(s, v.net);
      add(s, v.net, v.edges, v.layers.data());
      s.key[i] = v.key;
      s.box[i] = v.box;
      s.vias[i] = v.vias;
      s.place[i] = v.place;
      s.length[i] = v.length;
      set_local(s, v.net, v.local);
      set_stacks(s, v.net, std::move(v.stacks));
      s.dirty.mark(v.net);
    }
    s.set_hold(v.net, v.hold);
    s.held.erase(v.net);
    nets.push_back(v.net);
    ++back;
  }
  std::sort(nets.begin(), nets.end());
  std::vector<StoredWires> old;
  if (r.stored) {
    old.emplace_back(r.stored->from(), r.stored->vertical());
    for (Id n : nets)
      if (const std::size_t k = r.stored->find(n); k != StoredWires::kNone) old[0].add_net(*r.stored, k, false);
  }
  s.stored = StoredWires::merge(s.stored.get(), [&](Id n) { return std::binary_search(nets.begin(), nets.end(), n) ? 0 : 2; }, old);
  if (!s.stored) s.hold.clear();
  if (s.routed)
    for (Id n : nets)
      if ((s.hold_of(n) & (kFixed | kWhole)) == kFixed) s.held[n] = make_held(s, n);
  return back;
}

// ---------------------------------------------------------------------------
// Status of wires
// ---------------------------------------------------------------------------

bool GlobalRouter::has_wires(Id net) const {
  const State& s = *st_;
  const auto i = static_cast<std::size_t>(net);
  if (net < 0 || i >= std::max(s.edges.size(), s.hold.size())) return false;
  return s.hold_of(net) != 0 || (s.routed && has_route(s, i));
}
bool GlobalRouter::has_kept(Id net) const {
  return net >= 0 && static_cast<std::size_t>(net) < st_->hold.size() && (st_->hold_of(net) & kFixed) != 0;
}
bool GlobalRouter::all_kept(Id net) const { return has_kept(net) && st_->all_fixed(net); }

std::shared_ptr<const StoredWires> GlobalRouter::statuses() const { return st_->tidied(); }

namespace {
/// What a caller picked: all of some nets (nothing stored per net), or WirePicks.
struct Picks {
  std::span<const Id> nets;
  std::span<const GlobalRouter::WirePick> picks;
  std::size_t size() const { return picks.empty() ? nets.size() : picks.size(); }
  Id net(std::size_t i) const { return picks.empty() ? nets[i] : picks[i].net; }
  /// f(index) for those of `n` wires (or vias).
  template <class F>
  void each(std::size_t i, bool via, std::size_t n, F&& f) const {
    if (picks.empty() || picks[i].all) {
      for (std::size_t k = 0; k < n; ++k) f(k);
    } else {
      for (std::uint32_t k : via ? picks[i].vias : picks[i].wires)
        if (k < n) f(k);
    }
  }
};
/// The status of each wire and via of real_route(): the stored
/// ones come first, the others are Global.
void statuses_of(const GlobalRouter::State& s, Id net, const LocalRoute& r, std::vector<WireStatus>& wires, std::vector<WireStatus>& vias) {
  wires.clear();
  vias.clear();
  if (const std::uint8_t h = s.hold_of(net); h != 0) {
    const auto want = [&](WireStatus st) { return (h & kWhole) != 0 || wire_kept(st); };
    s.stored->each(
        s.stored->find(net),
        [&](const WireShape&, WireStatus st) {
          if (want(st)) wires.push_back(st);
        },
        [&](const ViaStack&, WireStatus st) {
          if (want(st)) vias.push_back(st);
        });
  }
  wires.resize(r.wires.size(), WireStatus::Global);
  vias.resize(r.vias.size(), WireStatus::Global);
}

/// How the stored ones of these wires differ from plain ones.
void forms_of(const GlobalRouter::State& s, Id net, std::vector<WireForm>& forms) {
  forms.clear();
  const std::uint8_t h = s.hold_of(net);
  if (h == 0) return;
  s.stored->each(
      s.stored->find(net),
      [&](const WireShape&, WireStatus st, const WireForm& f) {
        if ((h & kWhole) != 0 || wire_kept(st)) forms.push_back(f);
      },
      [](const ViaStack&, WireStatus) {});
}
/// A patch goes with the wire or via at its point: the status of that now.
WireStatus patch_status(const WirePatch& p, Point from, const LocalRoute& r, std::span<const WireStatus> wires, std::span<const WireStatus> vias) {
  const Point at{from.x + p.x, from.y + p.y};
  for (std::size_t i = 0; i < r.wires.size(); ++i)
    if (const WireSegment& w = r.wires[i]; w.layer == p.layer && at.x >= w.a.x && at.x <= w.b.x && at.y >= w.a.y && at.y <= w.b.y) return wires[i];
  for (std::size_t i = 0; i < r.vias.size(); ++i)
    if (const ViaShape& v = r.vias[i]; v.at == at && v.from <= p.layer && p.layer <= v.to) return vias[i];
  return p.status;
}

GlobalRouter::StatusCount count_picked(const GlobalRouter& router, const GlobalRouter::State& s, const Design& design, const Picks& t) {
  using StatusCount = GlobalRouter::StatusCount;
  StatusCount zero;
  zero.wires.assign(wire_statuses().size(), 0);
  zero.vias = zero.wires;
  return par::parallel_reduce(
      0, t.size(), 256, zero,
      [&](std::size_t lo, std::size_t hi) {
        StatusCount c = zero;
        std::vector<WireStatus> w, v;
        for (std::size_t k = lo; k < hi; ++k) {
          const Id net = t.net(k);
          if (!router.has_wires(net) || !net_live(design, net)) continue;
          ++c.nets;
          c.nets_kept += router.has_kept(net);
          const LocalRoute& r = real_route(design, s, net);
          statuses_of(s, net, r, w, v);
          t.each(k, false, w.size(), [&](std::size_t i) { ++c.wires[static_cast<std::size_t>(w[i])]; });
          t.each(k, true, v.size(), [&](std::size_t i) { c.vias[static_cast<std::size_t>(v[i])] += r.vias[i].count(); });
        }
        return c;
      },
      [](StatusCount a, const StatusCount& b) {
        for (std::size_t i = 0; i < a.wires.size(); ++i) a.wires[i] += b.wires[i], a.vias[i] += b.vias[i];
        a.nets += b.nets;
        a.nets_kept += b.nets_kept;
        return a;
      });
}

}  // namespace

bool GlobalRouter::has_global_wires() const {
  const State& s = *st_;
  const Id nn = static_cast<Id>(s.routed ? s.edges.size() : s.hold.size());
  for (Id n = 0; n < nn; ++n) {
    if (!has_wires(n)) continue;
    // Stored wires that are not all of a net's: the others are global.
    if ((s.hold_of(n) & kWhole) == 0 || s.stored->has(s.stored->find(n), WireStatus::Global)) return true;
  }
  return false;
}

GlobalRouter::WiresTaken GlobalRouter::set_wires(const Design& design, std::shared_ptr<StoredWires> wires) {
  auto next = std::make_unique<State>();
  State& s = *next;
  s.ask_slack = st_->ask_slack;
  s.ask_pins = st_->ask_pins;
  s.keep_detailed = opts_.keep_detailed;
  WiresTaken r;
  if (wires && !wires->empty()) {
    s.kept_grid = gcell_grid(design);
    s.kept_stack = layer_stack_for(design, usage_options(opts_, s.kept_grid));
    std::vector<int> h, v;
    for (int l = 0; l < s.kept_stack.num_layers(); ++l)
      if (const LayerInfo& i = s.kept_stack.layers[static_cast<std::size_t>(l)]; i.routable) (i.dir == LayerDir::Horizontal ? h : v).push_back(l);
    if (h.empty()) h = v;
    if (v.empty()) v = h;
    if (h.empty()) throw std::invalid_argument("the design has no routing layers for its wires");
    s.tracks = TrackMap(design, s.kept_stack, h, v);
    const std::size_t nl = static_cast<std::size_t>(s.kept_stack.num_layers());
    const auto all = wires->nets();
    if (static_cast<std::size_t>(all.back().net) >= design.num_nets()) throw std::invalid_argument("wires of a net that the design does not have");
    s.hold.assign(design.num_nets(), 0);
    s.stored = wires;
    r = par::parallel_reduce(
        0, all.size(), 256, WiresTaken{},
        [&](std::size_t lo, std::size_t hi) {
          WiresTaken c;
          for (std::size_t i = lo; i < hi; ++i) {
            const Id net = all[i].net;
            const auto low = [&](std::size_t l) { if (l >= nl) throw std::invalid_argument("wires on a layer that the design does not have"); };
            wires->each(i, [&](const WireShape& w, WireStatus) { low(w.layer); }, [&](const ViaStack& q, WireStatus) { low(q.hi); });
            for (const WirePatch& q : wires->patches(i)) low(q.layer);
            if (!net_live(design, net)) continue;
            ++c.nets;
            std::uint8_t& hold = s.hold[static_cast<std::size_t>(net)];
            hold = kStored | kWhole;  // before all_joined()
            const bool fixed = wires->has(i, WireStatus::Fixed), only_global = wires->all_of(i, [](WireStatus st) { return st == WireStatus::Global; });
            if (only_global) {
              ++c.global;
              wires->set_place(i, place_key(design, net));
              continue;
            }
            c.fixed += fixed;
            const bool joined = all_joined(design, s, net);
            // Place 0: not made for the pins there are.
            wires->set_place(i, joined ? place_key(design, net) : 0);
            const bool stays = opts_.keep_detailed ? s.all_detailed(i) : wires->all_of(i, wire_kept);
            c.open += !joined;
            hold = static_cast<std::uint8_t>(kStored | kWhole | (fixed ? kFixed : 0) | (joined && stays ? kAll : 0));
          }
          return c;
        },
        [](WiresTaken a, const WiresTaken& b) { return WiresTaken{a.nets + b.nets, a.fixed + b.fixed, a.global + b.global, a.open + b.open}; });
    s.loosened = r.nets < all.size();
    s.tidy();
  }
  if (Design* const d = st_->attached) detach(), st_ = std::move(next), attach(*d);
  else st_ = std::move(next);
  return r;
}

std::shared_ptr<const StoredWires> GlobalRouter::wires(const Design& design, bool with_global) const {
  const State& s = *st_;
  if (!with_global || !s.routed || !s.layered) return s.tidied();
  constexpr std::size_t kBlock = 4096;
  const std::size_t nn = std::min(s.edges.size(), design.num_nets());
  const Point from = s.stored ? s.stored->from() : Point{s.grid().region().xlo, s.grid().region().ylo};
  const LayerDirections vertical = s.stored ? s.stored->vertical() : directions(s.stack());
  std::vector<StoredWires> parts((nn + kBlock - 1) / kBlock, StoredWires(from, vertical));
  par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
    StoredWires& out = parts[b];
    std::vector<WireStatus> w, v;
    std::vector<WireForm> forms;
    for (std::size_t n = b * kBlock; n < std::min(nn, (b + 1) * kBlock); ++n) {
      const Id net = static_cast<Id>(n);
      if (!has_wires(net) || !net_live(design, net)) continue;
      const std::uint8_t h = s.hold_of(net);
      if ((h & kWhole) != 0) {
        out.add_net(*s.stored, s.stored->find(net), false);
        continue;
      }
      const LocalRoute& r = real_route(design, s, net);
      statuses_of(s, net, r, w, v);
      forms_of(s, net, forms);
      forms.resize(w.size());
      out.begin_net(net, s.place[n]);
      for (std::size_t i = 0; i < w.size(); ++i) out.add(shape_of(r.wires[i], from), w[i], forms[i]);
      for (std::size_t i = 0; i < v.size(); ++i) out.add(shape_of(r.vias[i], from), v[i]);
      if (h != 0)
        for (const WirePatch& q : s.stored->patches(s.stored->find(net)))
          if (wire_kept(q.status)) out.add(q);
      if (out.net_empty()) out.drop_net();
    }
  });
  const std::vector<Id> zero(parts.size(), 0);
  auto all = std::make_shared<StoredWires>(StoredWires::join(parts, zero));
  return all->empty() ? nullptr : all;
}

std::size_t GlobalRouter::detailed_nets() const {
  const State& s = *st_;
  if (!s.stored) return 0;
  const auto all = s.stored->nets();
  return par::parallel_reduce(
      0, all.size(), 1024, std::size_t{0},
      [&](std::size_t lo, std::size_t hi) {
        std::size_t n = 0;
        for (std::size_t i = lo; i < hi; ++i) n += (s.hold_of(all[i].net) & kWhole) != 0 && s.stored->has(i, WireStatus::Detailed);
        return n;
      },
      [](std::size_t a, std::size_t b) { return a + b; });
}

GlobalRouter::StatusCount GlobalRouter::count_statuses(const Design& design, std::span<const Id> nets) const { return count_picked(*this, *st_, design, {nets, {}}); }
GlobalRouter::StatusCount GlobalRouter::count_statuses(const Design& design, std::span<const WirePick> wires) const { return count_picked(*this, *st_, design, {{}, wires}); }

GlobalRouter::KeptNets GlobalRouter::kept_nets(const Design& design) const {
  const State& s = *st_;
  if (!s.stored) return {};
  const auto all = s.stored->nets();
  return par::parallel_reduce(
      0, all.size(), 256, KeptNets{},
      [&](std::size_t lo, std::size_t hi) {
        KeptNets r;
        for (std::size_t k = lo; k < hi; ++k) {
          const Id n = all[k].net;
          if (!net_live(design, n) || (s.hold_of(n) & kFixed) == 0) continue;
          ++r.nets;
          const std::uint64_t made = s.routed ? s.place[static_cast<std::size_t>(n)] : (s.hold_of(n) & kWhole) != 0 ? all[k].place : 0;
          if (made != 0 && ((place_key(design, n) ^ made) & ~kRangeBits) == 0) continue;
          if (design.net_pins(n).size() < 2) continue;
          const Opens o = find_opens(design, s, n, real_route(design, s, n));
          r.open += o.pieces > 1;
          r.open_pins += o.pins;
        }
        return r;
      },
      [](KeptNets a, KeptNets b) { return KeptNets{a.nets + b.nets, a.open + b.open, a.open_pins + b.open_pins}; });
}

std::size_t GlobalRouter::open_pins(const Design& design, Id net) const {
  return has_wires(net) && net_live(design, net) ? find_opens(design, *st_, net, real_route(design, *st_, net)).pins : design.net_pins(net).size();
}

GlobalRouter::StatusChange GlobalRouter::set_wire_status(const Design& design, std::span<const Id> nets, WireStatus to, StatusUndo* undo) { return change_status(design, nets, {}, nullptr, to, undo); }
GlobalRouter::StatusChange GlobalRouter::set_wire_status(const Design& design, std::span<const WirePick> wires, WireStatus to, StatusUndo* undo) { return change_status(design, {}, wires, nullptr, to, undo); }

/// A status for each wire and each via of some nets, and which wires those are.
struct GlobalRouter::StatusMarks {
  std::vector<Id> nets;
  std::vector<std::uint64_t> wires;  // wires_hash()
  std::vector<std::size_t> begin;    // of each net, in `marks`, and the end
  std::vector<WireStatus> marks;     // the net's wires, then its vias
};
struct GlobalRouter::StatusUndo::Data {
  /// A net that gave up wires: its route on the graph, and what is not in `stored`.
  struct Given {
    Id net;
    std::uint8_t hold, hold_then;  // before and after the change
    std::uint64_t key, place, edges;
  };
  std::vector<Id> global;  // all their wires were Global
  StatusMarks marked;      // the same wires with another status
  std::vector<Given> given;
  std::shared_ptr<const StoredWires> stored;  // the wires of `given`
  std::uint64_t made = 0;  // State::made; 0: without a graph
};
GlobalRouter::StatusUndo::StatusUndo() = default;
GlobalRouter::StatusUndo::~StatusUndo() = default;
GlobalRouter::StatusUndo::StatusUndo(StatusUndo&&) noexcept = default;
GlobalRouter::StatusUndo& GlobalRouter::StatusUndo::operator=(StatusUndo&&) noexcept = default;
std::size_t GlobalRouter::StatusUndo::nets() const { return data_ ? data_->global.size() + data_->marked.nets.size() + data_->given.size() : 0; }
std::size_t GlobalRouter::StatusUndo::memory_bytes() const {
  if (!data_) return 0;
  const auto of = [](const auto& v) { return v.capacity() * sizeof(v[0]); };
  const StatusMarks& m = data_->marked;
  return sizeof(Data) + of(data_->global) + of(m.nets) + of(m.wires) + of(m.begin) + of(m.marks) + of(data_->given) + (data_->stored ? data_->stored->memory_bytes() : 0);
}

namespace {
std::uint64_t edges_hash(const GlobalRouter::State& s, Id net) {
  std::uint64_t h = 0x65;
  const auto n = static_cast<std::size_t>(net);
  for (std::size_t k = 0; k < s.edges[n].size(); ++k) h = mix(h, static_cast<std::uint64_t>(s.edges[n][k]) << 8 | s.layers[n][k]);
  return h;
}
std::uint64_t wires_hash(const LocalRoute& r) {
  std::uint64_t h = mix(r.wires.size(), r.vias.size());
  for (const WireSegment& w : r.wires) h = mix(mix(mix(h, static_cast<std::uint64_t>(w.a.x)), static_cast<std::uint64_t>(w.a.y)), static_cast<std::uint64_t>(w.b.x - w.a.x + w.b.y - w.a.y) << 8 | static_cast<std::uint64_t>(w.layer));
  for (const ViaShape& v : r.vias) h = mix(mix(h, static_cast<std::uint64_t>(v.at.x)), static_cast<std::uint64_t>(v.at.y) << 8 | static_cast<std::uint64_t>(v.from));
  return h;
}
}  // namespace

GlobalRouter::StatusChange GlobalRouter::change_status(const Design& design, std::span<const Id> of_nets, std::span<const WirePick> of_wires, const StatusMarks* marks, WireStatus to, StatusUndo* undo) {
  State& s = *st_;
  const Picks picks{marks ? std::span<const Id>(marks->nets) : of_nets, of_wires};
  StatusChange total;
  s.tidy();
  std::vector<std::uint32_t> order;
  for (std::size_t k = 0; k < picks.size(); ++k)
    if (picks.net(k) >= 0) order.push_back(static_cast<std::uint32_t>(k));
  std::stable_sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) { return picks.net(a) < picks.net(b); });
  std::vector<std::uint32_t> begin;  // of the picks of each net
  for (std::size_t k = 0; k < order.size(); ++k)
    if (k == 0 || picks.net(order[k]) != picks.net(order[k - 1])) begin.push_back(static_cast<std::uint32_t>(k));
  begin.push_back(static_cast<std::uint32_t>(order.size()));
  const std::size_t nn = begin.size() - 1;
  if (nn == 0) return total;
  const Point from = s.stored ? s.stored->from() : Point{s.grid().region().xlo, s.grid().region().ylo};
  if (!s.stored && (s.grid().region().width() > INT32_MAX / 2 || s.grid().region().height() > INT32_MAX / 2)) throw std::runtime_error("the die is too large to store wires");
  const LayerDirections vertical = s.stored ? s.stored->vertical() : directions(s.stack());
  // The new wires of all these nets, in blocks.
  constexpr std::size_t kBlock = 4096;
  struct Part {
    StatusChange c;
    std::vector<std::pair<Id, std::uint8_t>> hold;  // what changes
    std::vector<Id> released;                        // all Global now
    StatusUndo::Data was;                            // with `undo`
  };
  std::vector<Part> parts((nn + kBlock - 1) / kBlock);
  std::vector<StoredWires> stores(parts.size(), StoredWires(from, vertical));
  par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
    Part& p = parts[b];
    std::vector<WireStatus> w, v;
    std::vector<WireForm> forms;
    for (std::size_t k = b * kBlock; k < std::min(nn, (b + 1) * kBlock); ++k) {
      const Id net = picks.net(order[begin[k]]);
      if (!has_wires(net) || !net_live(design, net)) {
        ++p.c.no_wires;
        continue;
      }
      const auto n = static_cast<std::size_t>(net);
      const LocalRoute& r = real_route(design, s, net);
      statuses_of(s, net, r, w, v);
      std::size_t asked = 0, wires = 0, vias = 0;
      bool freed = false, to_global = false;
      const WireStatus* mark = nullptr;  // of its wires, then its vias
      if (marks) {
        const std::size_t m = order[begin[k]];
        if (marks->begin[m + 1] - marks->begin[m] != w.size() + v.size() || marks->wires[m] != wires_hash(r)) {
          ++p.c.lost;
          continue;
        }
        mark = &marks->marks[marks->begin[m]];
      }
      const std::size_t old = p.was.marked.marks.size();
      if (undo) {
        p.was.marked.marks.insert(p.was.marked.marks.end(), w.begin(), w.end());
        p.was.marked.marks.insert(p.was.marked.marks.end(), v.begin(), v.end());
      }
      const auto set = [&](std::vector<WireStatus>& of, std::size_t i, std::size_t& changed, std::size_t count) {
        ++asked;
        const WireStatus now = !mark ? to : mark[&of == &v ? w.size() + i : i];
        if (of[i] == now) return;
        freed = freed || (wire_kept(of[i]) && !wire_kept(now));
        to_global = to_global || now == WireStatus::Global;
        of[i] = now;
        changed += count;
      };
      for (std::size_t q = begin[k]; q < begin[k + 1]; ++q) {
        picks.each(order[q], false, w.size(), [&](std::size_t i) { set(w, i, wires, 1); });
        picks.each(order[q], true, v.size(), [&](std::size_t i) { set(v, i, vias, r.vias[i].count()); });
      }
      if (asked == 0 || wires + vias == 0) {
        ++(asked == 0 ? p.c.no_wires : p.c.same);
        p.was.marked.marks.resize(old);
        continue;
      }
      if (s.routed && s.hold_of(net) == 0 && std::find(s.layers[n].begin(), s.layers[n].end(), kNoLayer) != s.layers[n].end()) {
        ++p.c.no_layers;
        p.was.marked.marks.resize(old);
        continue;
      }
      ++p.c.nets;
      p.c.wires += wires;
      p.c.vias += vias;
      const auto count = [&](auto&& f) { return std::count_if(w.begin(), w.end(), f) + std::count_if(v.begin(), v.end(), f); };
      const auto shapes = static_cast<std::ptrdiff_t>(w.size() + v.size()), kept = count(wire_kept), global = count([](WireStatus q) { return q == WireStatus::Global; });
      // Without a graph there is no way to make wires that are not kept.
      const bool whole = s.routed || ((s.hold_of(net) & kWhole) != 0 && (!freed || !to_global));
      const std::uint64_t place = s.routed ? s.place[n] : s.stored->nets()[s.stored->find(net)].place;
      // Wires that were read may not reach the pins (place 0): there is more to route.
      const bool all = whole && (kept == shapes || (opts_.keep_detailed && global == 0)) && (place != 0 || s.is_kept(net));
      p.c.released += freed && !all;
      const bool none = global == shapes || (!whole && kept == 0);  // left to store
      if (undo) {
        const std::uint8_t h = s.hold_of(net);
        if (h != 0 && (h & kWhole) != 0 && whole && !none) {
          p.was.marked.nets.push_back(net);
          p.was.marked.wires.push_back(wires_hash(r));
          p.was.marked.begin.push_back(old);
        } else {
          p.was.marked.marks.resize(old);
          if (h == 0) p.was.global.push_back(net);
          else p.was.given.push_back({net, h, 0, s.routed ? s.key[n] : 0, place, s.routed ? edges_hash(s, net) : 0});
        }
      }
      if (none) {
        p.hold.push_back({net, 0});
        if (s.routed) p.released.push_back(net);
        continue;
      }
      p.hold.push_back({net, static_cast<std::uint8_t>(kStored | (kept > 0 ? kFixed : 0) | (whole ? kWhole : 0) | (all ? kAll : 0))});
      stores[b].begin_net(net, place);
      forms_of(s, net, forms);
      forms.resize(w.size());
      for (std::size_t i = 0; i < w.size(); ++i)
        if (whole || wire_kept(w[i])) stores[b].add(shape_of(r.wires[i], from), w[i], forms[i]);
      for (std::size_t i = 0; i < v.size(); ++i)
        if (whole || wire_kept(v[i])) stores[b].add(shape_of(r.vias[i], from), v[i]);
      if (s.hold_of(net) != 0)
        for (WirePatch q : s.stored->patches(s.stored->find(net))) {
          if ((s.hold_of(net) & kWhole) == 0 && !wire_kept(q.status)) continue;  // outdated
          q.status = patch_status(q, from, r, w, v);
          if (whole || wire_kept(q.status)) stores[b].add(q);
        }
    }
  });
  if (undo && std::any_of(parts.begin(), parts.end(), [](const Part& p) { return p.c.nets > 0; })) {
    undo->data_ = std::make_unique<StatusUndo::Data>();
    StatusUndo::Data& u = *undo->data_;
    u.made = s.routed ? s.made : 0;
    std::size_t global = 0, marked = 0, all = 0, given = 0;
    for (const Part& p : parts) global += p.was.global.size(), marked += p.was.marked.nets.size(), all += p.was.marked.marks.size(), given += p.was.given.size();
    u.global.reserve(global);
    u.marked.nets.reserve(marked);
    u.marked.wires.reserve(marked);
    u.marked.begin.reserve(marked + 1);
    u.marked.marks.reserve(all);
    u.given.reserve(given);
    const auto take = [](auto& from_, auto& out) {
      out.insert(out.end(), from_.begin(), from_.end());
      from_ = {};
    };
    for (Part& p : parts) {
      for (std::size_t b : p.was.marked.begin) u.marked.begin.push_back(u.marked.marks.size() + b);
      take(p.was.global, u.global);
      take(p.was.marked.nets, u.marked.nets);
      take(p.was.marked.wires, u.marked.wires);
      take(p.was.marked.marks, u.marked.marks);
      take(p.was.given, u.given);
    }
    u.marked.begin.push_back(u.marked.marks.size());
    if (given > 0 && given == s.stored->nets().size()) u.stored = s.stored;
    else if (given > 0) {
      std::vector<Id> ids;
      for (const StatusUndo::Data::Given& g : u.given) ids.push_back(g.net);
      u.stored = StoredWires::merge(s.stored.get(), [&](Id n) { return std::binary_search(ids.begin(), ids.end(), n) ? 2 : 0; }, {});
    }
  }
  std::vector<Id> released;
  bool any = false;
  for (const Part& p : parts) {
    total.lost += p.c.lost;
    total.nets += p.c.nets, total.wires += p.c.wires, total.vias += p.c.vias;
    total.same += p.c.same, total.no_wires += p.c.no_wires, total.no_layers += p.c.no_layers, total.released += p.c.released;
    for (const auto& [n, h] : p.hold) {
      const auto i = static_cast<std::size_t>(n);
      any = true;
      // Joined to kept wires until now, and those need no wire any more: a new route.
      if (h == 0 && s.held.count(n) > 0) s.key[i] = 0;
      s.held.erase(n);
      if (s.hold.empty()) s.hold.assign(std::max(s.edges.size(), s.hold.size()), 0);
      s.hold[i] = h;
    }
    released.insert(released.end(), p.released.begin(), p.released.end());
  }
  if (!any) return total;
  s.stored = StoredWires::merge(s.stored.get(), [&](Id n) { return s.hold_of(n) == 0 ? 0 : 2; }, stores);
  if (!s.stored) s.hold.clear();
  if (!released.empty()) {
    // Their wires follow the pins again; update() reroutes them if those are in other GCells.
    std::vector<std::uint64_t> place(released.size());
    for (std::size_t k = 0; k < released.size(); ++k) place[k] = s.place[static_cast<std::size_t>(released[k])];
    measure_nets(s, design, released);
    for (std::size_t k = 0; k < released.size(); ++k) {
      std::uint64_t& at = s.place[static_cast<std::size_t>(released[k])];
      if (((at ^ place[k]) & kRangeBits) != 0) at = place[k];
    }
  }
  for (const Part& p : parts)
    for (const auto& [n, h] : p.hold) {
      if (!s.routed) continue;
      s.dirty.mark(n);
      total.outdated += (h & kAll) == 0 && !route_is_current(design, n);
    }
  if (undo && undo->data_)
    for (StatusUndo::Data::Given& g : undo->data_->given) g.hold_then = s.hold_of(g.net);
  return total;
}

GlobalRouter::StatusRestored GlobalRouter::restore_statuses(const Design& design, StatusUndo undo) {
  StatusRestored r;
  if (!undo.data_) return r;
  State& s = *st_;
  StatusUndo::Data& u = *undo.data_;
  s.tidy();
  const auto take = [&](const StatusChange& c) {
    r.nets += c.nets;
    r.outdated += c.outdated;
    r.lost += c.lost;
    r.wires = r.wires || c.released > 0;
  };
  if (!u.global.empty()) take(change_status(design, u.global, {}, nullptr, WireStatus::Global, nullptr));
  if (!u.marked.nets.empty()) take(change_status(design, {}, {}, &u.marked, WireStatus::Global, nullptr));
  if (u.given.empty()) return r;

  // Nets that gave up wires: these come back.
  r.wires = true;
  s.hold.resize(std::max(s.hold.size(), s.routed ? s.edges.size() : design.num_nets()), 0);
  std::vector<Id> same, laid;
  std::vector<std::uint64_t> place;  // of `laid`
  std::vector<StoredWires> old;
  old.emplace_back(u.stored->from(), u.stored->vertical());
  for (const StatusUndo::Data::Given& g : u.given) {
    const Id n = g.net;
    const auto i = static_cast<std::size_t>(n);
    const std::size_t at = u.stored->find(n);
    if (i >= s.hold.size() || at == StoredWires::kNone || !net_live(design, n)) {
      ++r.lost;
      continue;
    }
    if ((s.routed ? s.made : 0) == u.made && s.hold[i] == g.hold_then && (!s.routed || edges_hash(s, n) == g.edges)) {
      old[0].add_net(*u.stored, at, false);
      s.hold[i] = g.hold;
      if (s.routed) s.key[i] = g.key, s.place[i] = g.place;
      same.push_back(n);
      continue;
    }
    if ((g.hold & kFixed) == 0) {  // detailed wires that were replaced
      ++r.lost;
      continue;
    }
    old[0].add_net(*u.stored, at, true);
    const bool all = (g.hold & kAll) != 0 && u.stored->all_of(at, wire_kept);
    s.hold[i] = static_cast<std::uint8_t>(kStored | kFixed | (all ? kWhole | kAll : 0));
    laid.push_back(n);
    place.push_back(all ? g.place : 0);
  }
  r.nets += same.size() + laid.size();
  const auto in = [](const std::vector<Id>& v, Id n) { return std::binary_search(v.begin(), v.end(), n); };
  s.stored = StoredWires::merge(s.stored.get(), [&](Id n) { return s.hold_of(n) == 0 || in(same, n) || in(laid, n) ? 0 : 2; }, old);
  if (!s.stored) s.hold.clear();
  for (Id n : same) s.held.erase(n);
  for (Id n : laid) s.held.erase(n);
  if (!s.routed) return r;
  for (Id n : same) {
    if ((s.hold_of(n) & (kFixed | kWhole)) == kFixed) s.held[n] = make_held(s, n);
    s.dirty.mark(n);
  }
  measure_nets(s, design, same);
  for (std::size_t k = 0; k < laid.size(); ++k) {
    const Id n = laid[k];
    const auto i = static_cast<std::size_t>(n);
    rip(s, n);
    set_local(s, n, {});
    set_stacks(s, n, {});
    s.key[i] = 0;
    s.place[i] = place[k];
    bool whole = (s.hold_of(n) & kWhole) != 0;
    if (whole && pins_moved(design, s, n)) {
      if (all_joined(design, s, n)) {
        s.place[i] = place_key(design, n);
      } else {
        whole = false;
        s.hold[i] = kStored | kFixed;
        s.place[i] = 0;
      }
    }
    lay_kept(s, design, n, whole);
    s.dirty.mark(n);
    r.outdated += !whole;
  }
  return r;
}

namespace {
/// Which wires of a net touch `area`, and which vias are inside: f(is a via,
/// index) until it returns false.
template <class F>
void each_in(const Design& d, const GlobalRouter::State& s, Id net, const Rect& area, F&& f) {
  const Id rule = d.net(net).rule;
  const LocalRoute& r = real_route(d, s, net);
  for (std::size_t i = 0; i < r.wires.size(); ++i) {
    const WireSegment& w = r.wires[i];
    const Dbu h = static_cast<Dbu>(w.width > 0 ? w.width : s.stack().wire_width(w.layer, rule)) / 2;
    const bool vertical = w.a.x == w.b.x;
    const Dbu dx = vertical ? h : 0, dy = vertical ? 0 : h;
    if (w.a.x - dx <= area.xhi && w.b.x + dx >= area.xlo && w.a.y - dy <= area.yhi && w.b.y + dy >= area.ylo && !f(false, static_cast<std::uint32_t>(i))) return;
  }
  for (std::size_t i = 0; i < r.vias.size(); ++i)
    if (const Point p = r.vias[i].at; p.x >= area.xlo && p.x <= area.xhi && p.y >= area.ylo && p.y <= area.yhi && !f(true, static_cast<std::uint32_t>(i))) return;
}
/// f(net) for all nets that may have wires in `area`, in parallel.
template <class F>
void each_net_near(const Design& d, const GlobalRouter::State& s, const Rect& area, F&& f) {
  if (!s.routed) {
    if (!s.stored) return;
    const auto all = s.stored->nets();
    par::parallel_for(0, all.size(), 256, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t k = lo; k < hi; ++k)
        if (net_live(d, all[k].net)) f(all[k].net);
    });
    return;
  }
  const GBox F_ = s.gbox(area).intersect(s.full());
  // The boxes leave out directly joined pins: those are this close.
  const int margin = 1 + (s.direct.on() ? 2 + static_cast<int>(s.direct.length() / std::max<Dbu>(1, std::min(s.g.grid().bin_width(), s.g.grid().bin_height()))) : 0);
  par::parallel_for(0, std::min(s.edges.size(), d.num_nets()), 1024, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t n = lo; n < hi; ++n)
      if (has_route(s, n) && net_live(d, static_cast<Id>(n)) && s.box[n].expanded(margin, s.g.nx(), s.g.ny()).overlaps(F_)) f(static_cast<Id>(n));
  });
}
}  // namespace

std::vector<Id> GlobalRouter::nets_through(const Design& design, const Rect& area) const {
  std::vector<std::uint8_t> hit(design.num_nets(), 0);
  each_net_near(design, *st_, area, [&](Id n) {
    each_in(design, *st_, n, area, [&](bool via, std::uint32_t) {
      if (!via) hit[static_cast<std::size_t>(n)] = 1;
      return via;
    });
  });
  std::vector<Id> out;
  for (std::size_t n = 0; n < hit.size(); ++n)
    if (hit[n]) out.push_back(static_cast<Id>(n));
  return out;
}

std::vector<GlobalRouter::WirePick> GlobalRouter::wires_in(const Design& design, const Rect& area) const {
  std::vector<WirePick> out;
  std::mutex lock;
  each_net_near(design, *st_, area, [&](Id n) {
    WirePick p{n, false, {}, {}};
    each_in(design, *st_, n, area, [&](bool via, std::uint32_t i) {
      (via ? p.vias : p.wires).push_back(i);
      return true;
    });
    if (p.wires.empty() && p.vias.empty()) return;
    const std::lock_guard g(lock);
    out.push_back(std::move(p));
  });
  std::sort(out.begin(), out.end(), [](const WirePick& a, const WirePick& b) { return a.net < b.net; });
  return out;
}

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

bool GlobalRouter::routed() const { return st_->routed; }
const RouteGraph* GlobalRouter::graph() const { return st_->routed ? &st_->g : nullptr; }
std::span<const std::uint32_t> GlobalRouter::net_edges(Id net) const {
  const auto i = static_cast<std::size_t>(net);
  return i < st_->edges.size() ? std::span<const std::uint32_t>(st_->edges[i]) : std::span<const std::uint32_t>{};
}
std::span<const std::uint8_t> GlobalRouter::net_layers(Id net) const {
  const auto i = static_cast<std::size_t>(net);
  return i < st_->layers.size() ? std::span<const std::uint8_t>(st_->layers[i]) : std::span<const std::uint8_t>{};
}

GlobalRouteResult GlobalRouter::stats() const {
  const State& s = *st_;
  GlobalRouteResult r;
  if (!s.routed) return r;
  const RouteGraph& g = s.g;
  struct Acc {
    double of = 0, wl = 0, mu = 0, lof = 0;
    std::size_t oe = 0;
  };
  const Acc a = par::parallel_reduce(
      0, g.num_edges(), 1 << 14, Acc{},
      [&](std::size_t lo, std::size_t hi) {
        Acc x;
        for (std::size_t k = lo; k < hi; ++k) {
          const auto e = static_cast<std::uint32_t>(k);
          const float o = g.overflow(e);
          x.of += o;
          x.oe += o > 0.0f;
          if (g.use(e) > 0) x.wl += g.use(e) * g.edge_length(e);
          if (g.cap(e) > 0) x.mu = std::max(x.mu, g.use(e) / static_cast<double>(g.cap(e)));
          for (int l : g.layers_of(e)) {
            const double lo2 = g.layer_use(l, e) - g.layer_cap(l, e);
            if (lo2 > 1e-4) x.lof += lo2;
          }
        }
        return x;
      },
      [](Acc p, Acc q) {
        p.of += q.of;
        p.wl += q.wl;
        p.lof += q.lof;
        p.oe += q.oe;
        p.mu = std::max(p.mu, q.mu);
        return p;
      });
  r.total_overflow = a.of;
  r.overflow_edges = a.oe;
  r.gcell_wirelength = a.wl;
  r.max_utilization = a.mu;
  r.layer_overflow = a.lof;
  for (std::size_t n = 0; n < s.edges.size(); ++n) {
    r.vias += s.vias[n];
    r.wirelength += static_cast<double>(s.length[n]);
    r.nets_routed += !s.edges[n].empty() || s.length[n] > 0;
    if (!s.edges[n].empty() || s.length[n] == 0) continue;
    ++r.local_nets;
    r.local_wirelength += static_cast<double>(s.length[n]);
    r.local_vias += s.vias[n];
  }
  return r;
}

double GlobalRouter::overflow_in(const Rect& area) const {
  State& s = *st_;
  if (!s.routed) return 0.0;
  const GBox b = s.gbox(area).intersect(s.full());
  return b.empty() ? 0.0 : scan_overflow(s, Region(b), 0.0, nullptr);
}

void GlobalRouter::net_shapes(const Design& design, Id net, std::vector<WireSegment>& wires,
                              std::vector<ViaShape>* vias) const {
  const State& s = *st_;
  if (net < 0 || (s.hold_of(net) == 0 && (!s.routed || static_cast<std::size_t>(net) >= s.edges.size()))) return;
  const LocalRoute& r = real_route(design, s, net);
  const Id rule = design.net(net).rule;
  for (WireSegment w : r.wires) {
    if (w.width == 0) w.width = static_cast<std::int32_t>(s.stack().wire_width(w.layer, rule));
    wires.push_back(w);
  }
  if (vias) vias->insert(vias->end(), r.vias.begin(), r.vias.end());
}

void GlobalRouter::net_gcell_shapes(const Design& design, Id net, std::vector<WireSegment>& wires,
                                    std::vector<ViaShape>* vias) const {
  const State& s = *st_;
  const auto i = static_cast<std::size_t>(net);
  if (!s.routed || i >= s.edges.size()) return;
  if (s.edges[i].empty()) return;
  thread_local std::vector<int> pins;
  pin_nodes(s, design, net, pins);
  gcell_route(design, s, net, pins, wires, vias);
}

std::shared_ptr<const RouteShapes> GlobalRouter::shapes(const Design& design) const {
  const State& s = *st_;
  if (!s.routed && !s.stored) return nullptr;
  const LayerStack& stack = s.stack();
  const BinGrid& grid = s.grid();
  // Coordinates are 32 bits wide.
  if (grid.region().width() > INT32_MAX / 2 || grid.region().height() > INT32_MAX / 2) return nullptr;
  const std::size_t nn = s.routed ? s.edges.size() : s.hold.size();
  // Blocks of nets in parallel, joined in order.
  constexpr std::size_t kBlock = 4096;
  struct Part {
    std::vector<PackedWire> wires;
    std::vector<ViaStack> vias;
    std::vector<std::size_t> per_layer;
    std::vector<std::pair<std::uint32_t, std::int32_t>> widths;  // by place in `wires`
    std::vector<RouteShapes::Patch> patches;
    bool unassigned = false;
  };
  const std::size_t nb = (nn + kBlock - 1) / kBlock;
  std::vector<Part> parts(nb);
  auto out = std::make_shared<RouteShapes>();
  out->stack_ = stack;
  out->grid_ = grid;
  out->vertical_ = directions(stack);
  out->wire_begin_.assign(nn + 1, 0);
  out->via_begin_.assign(nn + 1, 0);
  const Point o{grid.region().xlo, grid.region().ylo};
  par::parallel_for_each(0, nb, [&](std::size_t b) {
    Part& p = parts[b];
    p.per_layer.assign(static_cast<std::size_t>(stack.num_layers()), 0);
    for (std::size_t n = b * kBlock; n < std::min(nn, (b + 1) * kBlock); ++n) {
      if (!s.routed && s.hold_of(static_cast<Id>(n)) == 0) continue;
      const std::size_t w0 = p.wires.size(), v0 = p.vias.size();
      if (s.routed) p.unassigned |= std::find(s.layers[n].begin(), s.layers[n].end(), kNoLayer) != s.layers[n].end();
      const LocalRoute& r = real_route(design, s, static_cast<Id>(n));
      for (const WireSegment& w : r.wires) {
        if (w.width > 0) p.widths.push_back({static_cast<std::uint32_t>(p.wires.size()), w.width});
        pack_wire(shape_of(w, o), out->vertical_, [&](const PackedWire& q) { p.wires.push_back(q); });
        ++p.per_layer[static_cast<std::size_t>(w.layer)];
      }
      for (const ViaShape& v : r.vias) p.vias.push_back(shape_of(v, o));
      if (const std::uint8_t h = s.hold_of(static_cast<Id>(n)); h != 0 && s.stored->has_patches())
        for (const WirePatch& q : s.stored->patches(s.stored->find(static_cast<Id>(n)))) {
          if ((h & kWhole) == 0 && !wire_kept(q.status)) continue;
          const Point at{s.stored->from().x + q.x - o.x, s.stored->from().y + q.y - o.y};
          const auto c = [](Dbu a, std::int32_t d) { return static_cast<std::int32_t>(a + d); };
          p.patches.push_back({static_cast<Id>(n), q.layer, c(at.x, q.xlo), c(at.y, q.ylo), c(at.x, q.xhi), c(at.y, q.yhi)});
        }
      out->wire_begin_[n + 1] = static_cast<std::uint32_t>(p.wires.size() - w0);
      out->via_begin_[n + 1] = static_cast<std::uint32_t>(p.vias.size() - v0);
    }
  });
  out->per_layer_.assign(static_cast<std::size_t>(stack.num_layers()), 0);
  for (const Part& p : parts) {
    if (p.unassigned) return nullptr;
    for (std::size_t l = 0; l < p.per_layer.size(); ++l) out->per_layer_[l] += p.per_layer[l];
  }
  for (std::size_t q : out->per_layer_) out->num_wires_ += q;
  for (std::size_t n = 0; n < nn; ++n) {
    out->wire_begin_[n + 1] += out->wire_begin_[n];
    out->via_begin_[n + 1] += out->via_begin_[n];
  }
  for (std::size_t b = 0; b < nb; ++b) {
    for (const auto& [i, w] : parts[b].widths) out->widths_.push_back({out->wire_begin_[b * kBlock] + i, w});
    out->patches_.insert(out->patches_.end(), parts[b].patches.begin(), parts[b].patches.end());
  }
  // One after the other, each part freed: the shapes are not in memory twice.
  out->wires_.reserve(out->wire_begin_[nn]);
  out->vias_.reserve(out->via_begin_[nn]);
  for (Part& p : parts) {
    out->wires_.insert(out->wires_.end(), p.wires.begin(), p.wires.end());
    out->vias_.insert(out->vias_.end(), p.vias.begin(), p.vias.end());
    p = Part{};
  }
  return out;
}

namespace {
/// RouteUsage3D::first, in tracks. Where a net has layers its wires count on
/// them, also those the router has not moved there yet. Nets without a
/// route that fits their pins: on a Steiner tree.
std::vector<std::vector<float>> first_usage(const Design& d, const GlobalRouter::State& s, const std::function<bool(Id)>& clock) {
  const RouteGraph& g = s.g;
  std::vector<std::vector<float>> use(static_cast<std::size_t>(g.num_layers()));
  const auto add = [&](int l, std::uint32_t e, float tracks) {
    auto& u = use[static_cast<std::size_t>(l)];
    if (u.empty()) u.assign(g.num_nodes(), 0.0f);
    const auto [a, b] = g.ends(e);
    u[static_cast<std::size_t>(a)] += 0.5f * tracks;
    u[static_cast<std::size_t>(b)] += 0.5f * tracks;
  };
  // On all layers of the range, by their tracks.
  const auto spread = [&](std::uint32_t e, const LayerRange& range, int other) {
    float all = 0.0f;
    int n = 0;
    for (int l : g.layers_of(e))
      if (range.has(l)) all += g.layer_cap(l, e), ++n;
    if (n == 0) return add(other, e, 1.0f);
    for (int l : g.layers_of(e))
      if (range.has(l) && (all <= 0.0f || g.layer_cap(l, e) > 0.0f)) add(l, e, all > 0.0f ? g.layer_cap(l, e) / all : 1.0f / static_cast<float>(n));
  };
  std::vector<int> pins;
  std::vector<TreePoint> pts;
  for (std::size_t n = 0; n < d.num_nets(); ++n) {
    const Id net = static_cast<Id>(n);
    if (!net_live(d, net) || !(d.nets()[n].has_layers() || (clock && clock(net)))) continue;
    const LayerRange range = layer_range(d, net);
    bool routed = n < s.edges.size();
    if (routed && !s.is_kept(net)) {
      pin_nodes(d, g, net, pins);
      s.direct.drop(d, g.grid(), net, pins);
      routed = pin_key(pins) == s.key[n];
    }
    if (routed) {
      for (std::size_t k = 0; k < s.edges[n].size(); ++k) {
        const std::uint32_t e = s.edges[n][k];
        if (const int l = s.layers[n][k]; l != kNoLayer && range.has(l)) add(l, e, 1.0f);
        else spread(e, range, l != kNoLayer ? l : g.layers_of(e).front());
      }
      continue;
    }
    pin_nodes(d, g, net, pins);
    pts.clear();
    for (int v : pins) pts.push_back({g.node_x(v), g.node_y(v)});
    if (pts.size() < 2) continue;
    const NetTree t = pts.size() <= 64 ? steiner_tree(pts) : spanning_tree(pts);
    for (const auto& [i, j] : t.edges) {
      const TreePoint a = t.pts[static_cast<std::size_t>(i)], b = t.pts[static_cast<std::size_t>(j)];
      for (int x = std::min(a.x, b.x); x < std::max(a.x, b.x); ++x)
        if (const auto e = g.h_edge(x, a.y); !g.layers_of(e).empty()) spread(e, range, g.layers_of(e).front());
      for (int y = std::min(a.y, b.y); y < std::max(a.y, b.y); ++y)
        if (const auto e = g.v_edge(b.x, y); !g.layers_of(e).empty()) spread(e, range, g.layers_of(e).front());
    }
  }
  return use;
}

}  // namespace

namespace {
bool has_unassigned(const GlobalRouter::State& s) {
  return std::any_of(s.layers.begin(), s.layers.end(), [](const auto& v) { return std::find(v.begin(), v.end(), kNoLayer) != v.end(); });
}

/// Tracks that the routes take on each layer and GCell, from the state of the
/// router alone. Layers without wires are left empty.
std::vector<std::vector<float>> gcell_demand(const GlobalRouter::State& s) {
  const RouteGraph& g = s.g;
  const int L = g.num_layers(), nx = g.nx(), ny = g.ny();
  // Layer use of each edge. Edges without a layer (layer assignment off)
  // count on their direction's lowest layer.
  const bool any_unassigned = has_unassigned(s);
  std::vector<std::vector<std::int32_t>> extra;
  if (any_unassigned) {
    extra.assign(static_cast<std::size_t>(L), std::vector<std::int32_t>(g.num_edges(), 0));
    for (std::size_t n = 0; n < s.edges.size(); ++n)
      for (std::size_t k = 0; k < s.edges[n].size(); ++k) {
        const std::uint32_t e = s.edges[n][k];
        const int l = s.layers[n][k] == kNoLayer ? g.layers_of(e).front() : s.layers[n][k];
        ++extra[static_cast<std::size_t>(l)][e];
      }
  }
  auto use_l = [&](int l, std::uint32_t e) -> double {
    return any_unassigned ? extra[static_cast<std::size_t>(l)][e] : g.layer_use(l, e);
  };
  std::vector<std::vector<float>> demand(static_cast<std::size_t>(L));
  par::parallel_for_each(0, static_cast<std::size_t>(L), [&](std::size_t li) {
    const int l = static_cast<int>(li);
    const LayerInfo& inf = g.stack().layers[li];
    if (!inf.routable) return;
    const bool in_h = std::find(g.h_layers().begin(), g.h_layers().end(), l) != g.h_layers().end();
    const bool in_v = std::find(g.v_layers().begin(), g.v_layers().end(), l) != g.v_layers().end();
    auto& dem = demand[li];
    dem.assign(g.num_nodes(), 0.0f);
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x) {
        double d = 0.0;
        if (in_h) {
          if (x > 0) d += use_l(l, g.h_edge(x - 1, y));
          if (x + 1 < nx) d += use_l(l, g.h_edge(x, y));
        }
        if (in_v) {
          if (y > 0) d += use_l(l, g.v_edge(x, y - 1));
          if (y + 1 < ny) d += use_l(l, g.v_edge(x, y));
        }
        d *= 0.5;
        if (!s.local_h.empty()) {
          const auto n = static_cast<std::size_t>(g.node(x, y));
          if (in_h && l == g.h_layers().front()) d += static_cast<double>(s.local_h[n]) / static_cast<double>(g.grid().bin_width());
          if (in_v && l == g.v_layers().front()) d += static_cast<double>(s.local_v[n]) / static_cast<double>(g.grid().bin_height());
        }
        d += static_cast<double>(g.stack_tracks(l)) * g.stacks(l, g.node(x, y));
        dem[g.node(x, y)] = static_cast<float>(d);
      }
  });
  return demand;
}
}  // namespace

std::shared_ptr<const TrackFill> GlobalRouter::track_fill() const {
  const State& s = *st_;
  if (!s.routed) return nullptr;
  const RouteGraph& g = s.g;
  auto out = std::make_shared<TrackFill>();
  out->grid = g.grid();
  const std::vector<std::vector<float>> demand = gcell_demand(s);
  out->share.resize(demand.size());
  out->wires.resize(demand.size());
  out->tracks.resize(demand.size());
  par::parallel_for_each(0, demand.size(), [&](std::size_t l) {
    if (demand[l].empty()) return;
    const LayerInfo& li = g.stack().layers[l];
    const double all = static_cast<double>(li.dir == LayerDir::Horizontal ? g.grid().bin_height() : g.grid().bin_width()) / li.pitch;
    out->tracks[l] = all;
    auto &share = out->share[l], &wires = out->wires[l];
    share.resize(demand[l].size());
    wires.resize(demand[l].size());
    const auto part = [&](double tracks) { return static_cast<std::uint8_t>(std::lround(255.0 * std::clamp(tracks / all, 0.0, 1.0))); };
    for (std::size_t i = 0; i < share.size(); ++i) {
      const double blocked = std::max(0.0, all - static_cast<double>(g.gcell_capacity()[l][i]));
      wires[i] = part(static_cast<double>(demand[l][i]));
      share[i] = part(blocked + static_cast<double>(demand[l][i]));
    }
  });
  return out;
}

RouteUsage3D GlobalRouter::route_usage(const Design& design, const std::function<bool(Id)>& clock) const {
  const State& s = *st_;
  if (!s.routed) {
    const BinGrid g = gcell_grid(design);
    return build_route_usage(design, usage_options(opts_, g));
  }
  const RouteGraph& g = s.g;
  RouteUsage3D u;
  u.grid = g.grid();
  u.stack = g.stack();
  u.capacity = g.gcell_capacity();
  const int L = g.num_layers();
  const std::size_t ng = g.num_nodes();
  u.demand.assign(static_cast<std::size_t>(L), std::vector<float>(ng, 0.0f));
  u.first = first_usage(design, s, clock);
  u.wirelength.assign(static_cast<std::size_t>(L), 0.0);
  std::vector<std::vector<float>> demand = gcell_demand(s);
  for (std::size_t l = 0; l < demand.size(); ++l)
    if (!demand[l].empty()) u.demand[l] = std::move(demand[l]);
  // Vias per cut and GCell.
  const int ncut = std::max(0, L - 1);
  u.vias.assign(static_cast<std::size_t>(ncut), std::vector<std::uint32_t>(ng, 0));
  std::vector<std::uint64_t> vc(static_cast<std::size_t>(ncut), 0);
  std::vector<long long> layer_wl(static_cast<std::size_t>(L), 0);
  std::atomic<std::size_t> nedges{0};
  par::parallel_for(0, s.edges.size(), 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<std::uint64_t> lvc(static_cast<std::size_t>(ncut), 0);
    std::vector<long long> lwl(static_cast<std::size_t>(L), 0);
    std::size_t ne = 0;
    for (std::size_t n = lo; n < hi; ++n) {
      ne += s.edges[n].size();
      const LocalRoute& r = real_route(design, s, static_cast<Id>(n));
      for (const WireSegment& w : r.wires) lwl[static_cast<std::size_t>(w.layer)] += (w.b.x - w.a.x) + (w.b.y - w.a.y);
      for (const ViaShape& v : r.vias) {
        const auto [x, y] = g.grid().bin_of(v.at);
        for (int c = v.from; c < v.to && c < ncut; ++c) {
          atomic_add(u.vias[static_cast<std::size_t>(c)][static_cast<std::size_t>(g.node(x, y))], 1u);
          ++lvc[static_cast<std::size_t>(c)];
        }
      }
    }
    for (int c = 0; c < ncut; ++c) atomic_add(vc[static_cast<std::size_t>(c)], lvc[static_cast<std::size_t>(c)]);
    for (std::size_t l = 0; l < lwl.size(); ++l) atomic_add(layer_wl[l], lwl[l]);
    nedges.fetch_add(ne, std::memory_order_relaxed);
  });
  for (std::size_t l = 0; l < layer_wl.size(); ++l) u.wirelength[l] += static_cast<double>(layer_wl[l]);
  u.via_count = std::move(vc);
  u.num_segments = nedges.load();
  u.source = "hermes global router (pattern + negotiated A* rip-up and reroute, greedy layer assignment)";
  u.layers_estimated = has_unassigned(s);
  return u;
}

// --- Options -------------------------------------------------------------------

namespace {
/// "15:M2", "15 M2" or "15 tracks of M2"; "0" for none.
void parse_gcell_tracks(const std::string& text, GlobalRouterOptions& r) {
  std::vector<std::string> w(1);
  for (char c : text) {
    if (c == ':' || c == ' ' || c == '\t') {
      if (!w.back().empty()) w.emplace_back();
    } else {
      w.back() += c;
    }
  }
  if (w.back().empty()) w.pop_back();
  if (w.size() == 4 && w[1] == "tracks" && w[2] == "of") w.erase(w.begin() + 1, w.begin() + 3);
  if (w.size() == 1 && OptionValue::number(w[0]) == 0.0) {
    r.gcell_tracks = 0.0;
    r.gcell_layer.clear();
    return;
  }
  if (w.size() != 2) throw ConfigError("expected tracks and a layer, such as 15:M2, got '" + text + "'");
  const double n = OptionValue::number(w[0]);
  at_least(1).check(n, w[0]);
  r.gcell_tracks = n;
  r.gcell_layer = w[1];
}

/// "1x" (GCell sides), "1.5um", "300dbu", or 0.
void parse_direct_pin_connection_length(const std::string& text, GlobalRouterOptions& r) {
  std::string t;
  for (char c : text)
    if (!std::isspace(static_cast<unsigned char>(c))) t += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  std::size_t n = t.size();
  while (n > 0 && std::isalpha(static_cast<unsigned char>(t[n - 1]))) --n;
  const std::string unit = t.substr(n);
  const double v = n > 0 ? OptionValue::number(t.substr(0, n)) : -1.0;
  if (n == 0 || !(v >= 0) || (unit != "x" && unit != "um" && unit != "dbu" && !(unit.empty() && v == 0)))
    throw ConfigError("expected a multiple of the GCell side such as 1x, or a length such as 1.5um or 300dbu, or 0, got '" + text + "'");
  r.direct_pin_connection_gcells = unit == "x" ? v : 0.0;
  r.direct_pin_connection_length = unit == "x" ? 0.0 : v;
  r.direct_pin_connection_in_dbu = unit == "dbu";
}

const OptionArea<GlobalRouterOptions> kRouterOptions("gr", "Global router", 20, [](auto& o) {
  using R = GlobalRouterOptions;
  o.user("grid_x", &R::grid_x, "GCells across; 0 = automatic", at_least(0)).shorts({"grid"});
  o.user("grid_y", &R::grid_y, "GCells up; 0 = automatic", at_least(0)).shorts({"grid"});
  o.user("gcell_rows", &R::gcell_rows, "Automatic grid: GCell side in row heights", above(0)).shorts({"gcell_rows"});
  o.custom(OptionLevel::User, "gcell_tracks", "TRACKS:LAYER",
           [](R& r, const OptionValue& v) { parse_gcell_tracks(v.as_text(), r); },
           [](const R& r) { return r.gcell_tracks > 0 ? std::format("{:.6g}:{}", r.gcell_tracks, r.gcell_layer) : std::string("0"); },
           "Automatic grid: GCell side in tracks of a layer, such as 15:M2, instead of gcell_rows; 0 = off")
      .shorts({"gcell_tracks"});
  o.user("local_net_tracks", &R::local_net_tracks, "Nets inside one GCell use up tracks").shorts({"local_net_tracks"});
  const auto layer = [&](const char* name, std::string R::*field, const char* help) {
    o.custom(OptionLevel::User, name, "LAYER",
             [field](R& r, const OptionValue& v) { r.*field = v.as_text() == "auto" ? std::string() : v.as_text(); },
             [field](const R& r) { return (r.*field).empty() ? std::string("auto") : r.*field; }, help)
        .shorts({name});
  };
  layer("bottom_routing_layer", &R::bottom_routing_layer, "Lowest layer for wires: a name such as M1, or its number from 1; auto = the second wiring layer");
  layer("top_routing_layer", &R::top_routing_layer, "Highest layer for wires, given the same way; auto = the highest wiring layer the LEF/DEF does not reserve");
  o.custom(OptionLevel::User, "direct_pin_connection_length", "LENGTH",
           [](R& r, const OptionValue& v) { parse_direct_pin_connection_length(v.as_text(), r); },
           [](const R& r) {
             if (r.direct_pin_connection_length > 0) return std::format("{:.6g}{}", r.direct_pin_connection_length, r.direct_pin_connection_in_dbu ? "dbu" : "um");
             return r.direct_pin_connection_gcells > 0 ? std::format("{:.6g}x", r.direct_pin_connection_gcells) : std::string("0");
           },
           "Join pins closer than this right on the layer of the lower one if that is below the bottom routing layer, without counting tracks: 1x = one GCell side, or a length such as 1.5um or 300dbu; 0 = off")
      .shorts({"direct_pin_connection_length"});
  o.custom(OptionLevel::User, "layer_group_priority", "off|first|together",
           [](R& r, const OptionValue& v) {
             const std::string t = v.as_text();
             if (t != "off" && t != "first" && t != "together") throw ConfigError("expected off, first or together, got '" + t + "'");
             r.layer_group_priority = t == "off" ? LayerGroupPriority::Off : t == "first" ? LayerGroupPriority::First : LayerGroupPriority::Together;
           },
           [](const R& r) {
             return std::string(r.layer_group_priority == LayerGroupPriority::Off ? "off" : r.layer_group_priority == LayerGroupPriority::First ? "first" : "together");
           },
           "Nets with a layer range (a layer group) get the tracks of their layers before other nets: together = all nets are routed at once, the others make way; first = in a pass of their own before the others; off = no priority")
      .shorts({"layer_group_priority"});
  o.user("timing", &R::timing, "Timing-aware routing, if a timing engine is on: the nets that fail their timing most come first, on short ways and with the first choice of layers").shorts({"timing_routes"});
  o.user("keep_detailed", &R::keep_detailed,
         "Global routing leaves nets alone whose detailed wires connect all their pins; false = it replaces detailed wires. Fixed wires always stay");
  o.user("pin_timing", &R::pin_timing, "Timing-aware routing per connection, if a timing engine is on (alone or with gr.user.timing): critical sinks are connected first and close to the driver, and critical connections avoid detours").shorts({"timing_pins"});
  o.user("timing_balance", &R::timing_balance, "With pin_timing: how much wire and overflow timing may cost; 0 = none, 1 = critical connections do not look at congestion", OptionRange{0, 1});
  o.debug("timing_reach", &R::timing_reach, "With pin_timing: a sink is critical if a detour of this many GCells would make it fail", OptionRange{0.1, 1e6});
  o.debug("timing_at_zero", &R::timing_at_zero, "With pin_timing: criticality of a sink with slack 0; those that fail get up to 1", OptionRange{0, 1});
  o.user("timing_layer_choice", &R::timing_layer_choice, "With pin_timing: where the layers of a critical net with a layer range are full, it takes other layers if that is faster than a detour");
  o.debug("timing_layers", &R::timing_layers, "With pin_timing: nets with a sink at least this critical choose their layers before others; 0 = no", OptionRange{0, 1});
  o.debug("timing_updates", &R::timing_updates, "With pin_timing: how often rip-up and reroute asks for the slack again, at most", at_least(0));
  o.debug("timing_share", &R::timing_share, "Timing-aware routing: at most this share of all nets comes first, worst slack first", OptionRange{0, 1});
  o.debug("layer_group_patience", &R::layer_group_patience, "With a timing engine: iterations a net that fails its timing stays on an overflowed edge before nets of layer groups with spare slack leave it; 0 = never", at_least(0));
  o.debug("layer_group_spare_slack", &R::layer_group_spare_slack, "Slack from which on such a net may leave, ps", at_least(0));
  o.priv("layer_group_detour", &R::layer_group_detour, "A net of a layer group leaves tracks to others if that makes it longer by at most this share; less than 0: never", OptionRange{-1, 10});
  o.priv("layer_group_aside", &R::layer_group_aside, "How much nets of layer groups mind the overflow of other nets when they are rerouted, 0 to 1", OptionRange{0, 1});
  o.user("max_iterations", &R::max_iterations, "Most rip-up and reroute iterations of a full route", at_least(0)).shorts({"rrr_iters"});
  o.user("stall_iterations", &R::stall_iterations, "Stop when this many iterations gain too little; 0 = never", at_least(0));
  o.user("stall_min_gain", &R::stall_min_gain, "The overflow reduction those iterations must reach (0.03 = 3%)", at_least(0));
  o.user("repair_iterations", &R::repair_iterations, "Most repair iterations after an incremental route", at_least(0));
  o.debug("layer_assignment", &R::layer_assignment, "Put wires on layers; false = no layers, no wires in the GUI").shorts({"layer_assignment"});
  o.user("layer_passes", &R::layer_passes, "Layer assignment: rounds in which every net chooses its layers again; fewer vias, more time", at_least(0));
  o.priv("layer_fill", &R::layer_fill, "Layer assignment: cost of a full track, in vias; higher spreads wires over the layers", at_least(0));
  o.priv("layer_length", &R::layer_length, "Layer assignment: cost, in vias, of a long run one layer too low or a short one too high", at_least(0));
  o.user("shorten_passes", &R::shorten_passes, "After rip-up and reroute: rounds that shorten wires over free tracks; 0 = off", at_least(0));
  o.priv("maze_bend_cost", &R::maze_bend_cost, "Rip-up and reroute: cost per bend", at_least(0));
  o.debug("local_rrr", &R::local_rrr, "Reroute only the connections of a net that overflow, not the whole net");
  o.debug("max_grid", &R::max_grid, "Automatic grid: most GCells per side", at_least(1));
  o.priv("initial_rounds", &R::initial_rounds, "Pattern routing rounds", at_least(1));
  o.debug("pattern_overlap", &R::pattern_overlap, "Pattern routing: pick the L shapes of a net together, so that they share wire");
  o.priv("pattern_congestion", &R::pattern_congestion,
         "Weight of congestion against shared wire in that choice; 0 = only between equal lengths", at_least(0));
  o.priv("maze_margin", &R::maze_margin, "GCells searched around a connection", at_least(0));
  o.priv("rrr_margin", &R::rrr_margin, "GCells searched around a connection that overflows (local_rrr)", at_least(0));
  o.priv("margin_growth", &R::margin_growth, "GCells added to rrr_margin each time a net is rerouted", at_least(0));
  o.priv("retry_spacing", &R::retry_spacing, "A net rerouted this many times waits one more iteration before the next; 0 = never", at_least(0));
  o.priv("crowded_rrr_margin", &R::crowded_rrr_margin, "rrr_margin while more than crowded_share of all GCell edges overflow", at_least(0));
  o.priv("crowded_retry_spacing", &R::crowded_retry_spacing, "retry_spacing while more than crowded_share of all GCell edges overflow", at_least(0));
  o.priv("dense_spot_size", &R::dense_spot_size, "Largest window, in GCells a side, tested for more nets that must leave it than tracks; their pins' overflow is not rerouted. 0 = off", at_least(0));
  o.priv("crowded_share", &R::crowded_share, "Share of overflowed GCell edges above which crowded_retry_spacing applies", at_least(0));
  o.priv("full_cost", &R::full_cost, "Cost of a full edge above an empty one, rising smoothly before", at_least(0));
  o.priv("history_increment", &R::history_increment, "History cost per iteration in which an edge overflows", at_least(0));
  o.priv("overflow_penalty", &R::overflow_penalty, "First penalty per overflowed track", at_least(0));
  o.priv("penalty_growth", &R::penalty_growth, "Penalty factor per iteration", above(0));
  o.priv("max_penalty", &R::max_penalty, "Largest penalty", at_least(0));
  o.priv("incremental_penalty", &R::incremental_penalty, "Penalty for incremental routes; 0 = that of the last full route", at_least(0));
  o.priv("chunk_nets", &R::chunk_nets, "Nets rerouted at once where many share a congested spot; changes the result and the run time", at_least(1));
  o.priv("max_chunk_nets", &R::max_chunk_nets, "Most nets rerouted at once where few of them share a congested spot", at_least(1));
  o.priv("nets_per_spot", &R::nets_per_spot, "Nets from one congested spot rerouted at once, on average; 0 = always chunk_nets nets", at_least(0));
  o.priv("max_retries", &R::max_retries, "Conflicts after which a net's route is taken anyway", at_least(0));
  o.priv("bend_cost", &R::bend_cost, "Pattern routing cost per bend", at_least(0));
  o.priv("big_net_pins", &R::big_net_pins, "Nets with more pins search from one pin only", at_least(0));
  o.priv("repair_margin", &R::repair_margin, "GCells around rerouted nets checked for overflow", at_least(0));
});

// How the design is turned into routing capacity.
const OptionArea<GlobalRouterOptions> kModelOptions("db.model", "Design modeling", 30, [](auto& o) {
  using R = GlobalRouterOptions;
  o.user("macro_blocked_layers", &R::macro_blocked_layers, "Routing layers that macros without obstructions in the library block, from the bottom", at_least(0));
  o.user("pg_mar_factor", &R::pg_mar_factor,
         "Gap between PG shapes used only from 2 x end-of-line spacing + this x the shortest legal wire", at_least(0))
      .shorts({"pg_mar_factor"});
  o.user("routing_blockages", &R::routing_blockages, "No wires on the routing blockages of the DEF (BLOCKAGES LAYER)").shorts({"routing_blockages"});
  o.user("stacked_via_tracks", &R::stacked_via_tracks, "Vias use up tracks on the layers they pass through").shorts({"stacked_via_tracks"});
  o.custom(OptionLevel::User, "pg_reserve", "list",
           [](R& r, const OptionValue& v) {
             std::vector<double> shares;
             for (const std::string& t : v.as_items()) {
               const double x = OptionValue::number(t);
               OptionRange{0, 100}.check(x, t);
               shares.push_back(x / 100.0);
             }
             r.pg_reserve = std::move(shares);
           },
           [](const R& r) {
             std::string s;
             for (double x : r.pg_reserve) s += std::format("{}{:.6g}", s.empty() ? "" : ", ", x * 100.0);
             return "[" + s + "]";
           },
           "Percent of tracks kept free for power/ground without PG shapes: one number, or one per layer from the bottom")
      .shorts({"pg_reserve"});
  o.priv("capacity_per_gcell", &R::capacity_per_gcell, "Placer's congestion map: one capacity for all GCells (DBU of wire); 0 = from the layers", at_least(0));
  o.priv("macro_blockage", &R::macro_blockage, "Share of that capacity macros block", OptionRange{0, 1});
});
}  // namespace

}  // namespace hermes
