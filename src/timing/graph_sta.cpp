#include "hermes/timing/graph_sta.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <format>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <unordered_map>

#include "hermes/db/geometry.hpp"
#include "hermes/io/common.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/timing/timing_model.hpp"
#include "timing/net_delay.hpp"

namespace hermes {

namespace {

HERMES_LOG_CHANNEL(log_sta, "sta.graph");

constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNoSlew = -1.0f;  // no signal

std::size_t idx(Id i) { return static_cast<std::size_t>(i); }
template <class T>
std::size_t bytes(const std::vector<T>& v) {
  return v.capacity() * sizeof(T);
}

/// What the graph needs of a library cell besides the cell itself.
struct CellInfo {
  std::vector<std::uint32_t> arcs_to;    ///< Per pin: first arc that ends there (one more at the end).
  std::vector<std::uint32_t> from_begin; ///< Per pin: range of from_arcs.
  std::vector<std::uint32_t> from_arcs;  ///< Arcs by the pin they start at, without clocked ones.
  std::vector<std::uint32_t> checks_of;  ///< Per pin: first check on it.
};

/// A clock at a pin.
struct ClockTag {
  int clock = 0;
  bool inverted = false;
  auto operator<=>(const ClockTag&) const = default;
};

/// Paths that start alike / end alike as far as constraints can tell.
struct PathEnd {
  int clock = -1;
  bool fall = false;                 ///< Clock edge.
  std::vector<int> exceptions;       ///< Matched by pin or cell, sorted.
  auto operator<=>(const PathEnd&) const = default;
};

/// Where a path starts: a class, and the time added to its edge.
struct Start {
  int cls = 0;
  float delay[2] = {0.0f, 0.0f};     ///< [late, early], beyond the clock edge.
};

/// Constraint at an endpoint for one capturing edge.
struct Capture {
  int cls = 0;
  int check = -1;                    ///< Check of the library cell, or -1: `margin` counts.
  bool hold = false;
  bool data[2] = {true, true};       ///< For falling, rising data.
  float clock_slew = 0.0f;
  float margin[2] = {0.0f, 0.0f};    ///< Falling, rising data.
};

/// Results for late (setup) or early (hold) signals. Arrays: [pin * 2 * groups + group * 2 + edge].
struct Side {
  bool on = false;
  int groups = 0;
  std::vector<int> group;            ///< Per start class, -1: nothing constrains it.
  std::vector<float> offset;         ///< Per start class: launch latency in the frame of its group.
  std::vector<float> required;       ///< [group * end classes + end class], infinite: no constraint.
  std::vector<DriverLoad> load;      ///< Per net.
  std::vector<float> elmore;         ///< [pin * 2 + edge], time constant of the wire to a sink.
  std::vector<float> slew;           ///< [pin * 2 + edge]
  std::vector<float> arrival, need;
  std::vector<float> arc_delay;      ///< By State::arc_base.
  std::vector<float> slack;          ///< Per endpoint.
  std::size_t memory() const { return bytes(load) + bytes(elmore) + bytes(slew) + bytes(arrival) + bytes(need) + bytes(arc_delay) + bytes(slack); }
};

}  // namespace

struct GraphSta::State : DesignListener {
  using Buffer = TimingModel::Buffer;
  using WireClass = TimingModel::WireClass;
  using Wires = TimingModel::Wires;
  using Changed = TimingModel::Changed;

  // --- Settings and inputs ---
  TimingOptions o;
  std::shared_ptr<const TimingLibrary> lib;
  std::vector<CellInfo> info;
  std::string sdc_text;
  bool sdc_is_text = false;
  Sdc sdc;
  WireRc rc;
  WireRc file_rc;                    ///< As the files have it; rc follows cap_map.
  double um = 0.001;
  const WireSource* wires = nullptr;
  std::vector<int> wire_layer;

  // --- Changes ---
  Design* attached = nullptr;
  const Design* seen = nullptr;
  std::uint64_t signature = 0;
  bool everything = true;            ///< All slews and slacks have to be computed again.
  WireCapTables cap_tables;          ///< Of o.extraction_rules, once they are needed.
  std::optional<WireCapMap> cap_map; ///< Around the wires of `wires`.
  bool fresh_map = false;
  bool all_wires = true;             ///< So do the delays of all wires.
  bool maybe_structure = true;
  std::vector<Id> dirty;             ///< Nets, may repeat.
  std::vector<Id> wired;             ///< Per net: its driver when its wires were computed, or -1.
  std::vector<Id> swapped;           ///< Cells that got another master, may repeat.

  // --- Library cells, by master ---
  std::vector<int> master_lib;                                         ///< Library cell or -1.
  std::vector<std::vector<Id>> families;                               ///< Cells that can stand in for each other.
  std::vector<std::int32_t> family_of;                                 ///< Per master, or -1.
  std::vector<float> strength;                                         ///< Per master: its drive resistance.
  std::vector<Buffer> buffer_list;

  // --- Graph ---
  std::vector<std::int32_t> cell_lib;      ///< Per cell: library cell or -1.
  std::vector<std::uint32_t> pin_base;     ///< Per cell: its pins in pin_of.
  std::vector<std::uint32_t> arc_base;     ///< Per cell: its arcs in Side::arc_delay.
  std::vector<Id> pin_of;                  ///< Design pin of a library pin, or -1.
  std::vector<std::uint16_t> lib_pin;      ///< Per pin; 0xffff: not in the library.
  /// Per pin. Sink with a constraint: its endpoint. Pin on a clock net:
  /// -2 - its clock template. Top-level input: its entry in inputs. Output on
  /// no net that other outputs of the cell depend on: a net id of its own,
  /// from num_nets() on. Else -1.
  std::vector<std::int32_t> role;
  std::vector<std::uint8_t> fixed_net;     ///< Per net: 0, or 1 + its fixed value.
  std::vector<std::vector<std::uint8_t>> off;  ///< Per arc of a library cell: switched off by fixed inputs.
  std::vector<std::int32_t> cell_off;      ///< Per cell: entry of off or -1; empty if there is none.
  std::vector<Id> driver;                  ///< Per net, or -1.
  std::vector<std::int32_t> level;         ///< Per net, -1: not in the graph (clock, no driver).
  std::vector<Id> order;                   ///< Nets by level.
  std::vector<std::uint32_t> level_begin;
  std::unordered_map<Id, float> ext_cap;   ///< Load outside a port, fF.

  // --- Constraints ---
  std::vector<std::vector<Start>> clock_starts;  ///< [clock template * 2 + edge at the pin]
  std::vector<float> template_slew;
  std::vector<std::vector<ClockTag>> tag_sets;
  std::vector<std::int32_t> net_tags;            ///< Per net: tag set or -1.
  struct Input {
    std::vector<std::pair<Start, std::array<bool, 2>>> starts;  ///< With the data edges it holds for.
    float slew = 0.0f;
  };
  std::vector<Input> inputs;
  std::vector<std::vector<Capture>> captures;    ///< Endpoint templates.
  struct Endpoint {
    Id pin;
    std::int32_t captures;
  };
  std::vector<Endpoint> endpoints;
  std::map<PathEnd, int> start_id, end_id;
  std::vector<PathEnd> starts, ends;

  Side side[2];                                  ///< [late, early]
  TimingSummary sum[2];
  UpdateStats stats;

  // --- Scratch of incremental updates ---
  std::vector<std::uint8_t> mark;

  // ------------------------------------------------------------------------------

  void on_flush(const Design&, const ChangeSet& c) override {
    if (c.all) {
      everything = all_wires = maybe_structure = true;
      dirty.clear();
      return;
    }
    if (c.structure) maybe_structure = true;
    swapped.insert(swapped.end(), c.masters.ids().begin(), c.masters.ids().end());
    if (all_wires) return;
    dirty.insert(dirty.end(), c.nets.ids().begin(), c.nets.ids().end());
    if (dirty.size() > level.size()) {
      unique_dirty();
      if (dirty.size() * 2 > level.size()) all_wires = true, dirty.clear();  // as good as all
    }
  }
  void unique_dirty() {
    std::sort(dirty.begin(), dirty.end());
    dirty.erase(std::unique(dirty.begin(), dirty.end()), dirty.end());
  }

  void prepare_library() {
    info.resize(lib->cells.size());
    for (std::size_t c = 0; c < info.size(); ++c) {
      const TimingCell& t = lib->cells[c];
      CellInfo& f = info[c];
      const std::size_t n = t.pins.size();
      f.arcs_to.assign(n + 1, 0);
      f.from_begin.assign(n + 1, 0);
      f.checks_of.assign(n + 1, 0);
      for (const TimingArc& a : t.arcs) {
        ++f.arcs_to[a.to + 1u];
        if (!a.clocked) ++f.from_begin[a.from + 1u];
      }
      for (const TimingCheck& k : t.checks) ++f.checks_of[k.data + 1u];
      std::partial_sum(f.arcs_to.begin(), f.arcs_to.end(), f.arcs_to.begin());
      std::partial_sum(f.from_begin.begin(), f.from_begin.end(), f.from_begin.begin());
      std::partial_sum(f.checks_of.begin(), f.checks_of.end(), f.checks_of.begin());
      f.from_arcs.resize(f.from_begin[n]);
      auto at = f.from_begin;
      for (std::size_t a = 0; a < t.arcs.size(); ++a)
        if (!t.arcs[a].clocked) f.from_arcs[at[t.arcs[a].from]++] = static_cast<std::uint32_t>(a);
    }
  }

  static std::uint64_t mix(std::uint64_t h) {
    h ^= h >> 30;
    h *= 0xbf58476d1ce4e5b9ull;
    h ^= h >> 27;
    h *= 0x94d049bb133111ebull;
    return h ^ (h >> 31);
  }
  /// Of the connectivity: which pin is on which net and cell, and what the cells are.
  static std::uint64_t signature_of(const Design& d) {
    const auto pins = d.pins();
    const auto names = d.pin_name_ids();
    const auto masters = d.cell_master_ids();
    std::uint64_t h = par::parallel_reduce(
        std::size_t{0}, pins.size(), std::size_t{16384}, std::uint64_t{0},
        [&](std::size_t lo, std::size_t hi) {
          std::uint64_t s = 0;
          for (std::size_t i = lo; i < hi; ++i) {
            const std::uint64_t a = static_cast<std::uint32_t>(pins[i].net) | static_cast<std::uint64_t>(static_cast<std::uint32_t>(pins[i].cell)) << 32;
            const std::uint64_t b = static_cast<std::uint32_t>(names[i]) | static_cast<std::uint64_t>(i) << 32;
            s += mix(mix(a + 0x9e3779b97f4a7c15ull) ^ b);
          }
          return s;
        },
        [](std::uint64_t a, std::uint64_t b) { return a + b; });
    h += par::parallel_reduce(
        std::size_t{0}, masters.size(), std::size_t{16384}, std::uint64_t{0},
        [&](std::size_t lo, std::size_t hi) {
          std::uint64_t s = 0;
          for (std::size_t i = lo; i < hi; ++i) s += mix((static_cast<std::uint64_t>(i) << 32 | static_cast<std::uint32_t>(masters[i])) + 0x632be59bd9b4e019ull);
          return s;
        },
        [](std::uint64_t a, std::uint64_t b) { return a + b; });
    return mix(h ^ d.num_nets()) + d.num_cells();
  }

  // --- Building the graph ---------------------------------------------------------

  void rebuild(const Design& d) {
    const std::size_t np = d.num_pins(), nc = d.num_cells(), nn = d.num_nets();
    um = d.dbu_per_micron() > 0 ? 1.0 / d.dbu_per_micron() : 0.001;
    file_rc = read_wire_rc(o, d, *lib);
    sdc = sdc_is_text ? read_sdc_text(sdc_text, "sdc", d, *lib) : read_sdc(o.sdc, d, *lib);

    // Library cells, and which pin is which.
    const auto& names = d.pin_names();
    const auto masters = d.cell_master_ids();
    master_lib.assign(d.master_names().size(), -1);
    std::vector<std::unordered_map<Id, std::uint16_t>> master_pins(master_lib.size());
    for (std::size_t m = 0; m < master_lib.size(); ++m) {
      const int c = master_lib[m] = lib->find(d.master_names().name(static_cast<Id>(m)));
      if (c < 0) continue;
      const auto& pins = lib->cells[static_cast<std::size_t>(c)].pins;
      for (std::size_t p = 0; p < pins.size(); ++p)
        if (const Id id = names.find(pins[p].name); id != kInvalidId) master_pins[m].emplace(id, static_cast<std::uint16_t>(p));
    }
    find_families(d);
    cell_lib.assign(nc, -1);
    pin_base.assign(nc + 1, 0);
    arc_base.assign(nc + 1, 0);
    std::size_t unknown = 0, known = 0;
    std::uint64_t base = 0, arcs = 0;
    std::string first_unknown;
    for (std::size_t c = 0; c < nc; ++c) {
      const Id m = c < masters.size() ? masters[c] : kInvalidId;
      if (m != kInvalidId && !d.cells()[c].removed) {
        cell_lib[c] = master_lib[idx(m)];
        if (cell_lib[c] >= 0) {
          ++known;
        } else if (!d.cell_pins(static_cast<Id>(c)).empty()) {
          if (unknown++ == 0) first_unknown = d.master_names().name(m);
        }
      }
      pin_base[c] = static_cast<std::uint32_t>(base);
      arc_base[c] = static_cast<std::uint32_t>(arcs);
      if (cell_lib[c] >= 0) {
        base += lib->cells[static_cast<std::size_t>(cell_lib[c])].pins.size();
        arcs += lib->cells[static_cast<std::size_t>(cell_lib[c])].arcs.size();
      }
    }
    if (base > UINT32_MAX || arcs > UINT32_MAX) throw std::runtime_error("timing: the design is too large");
    pin_base[nc] = static_cast<std::uint32_t>(base);
    arc_base[nc] = static_cast<std::uint32_t>(arcs);
    if (known == 0) throw std::runtime_error("timing: none of the cells is in the Liberty files (sta.user.liberty)");
    if (unknown > 0)
      HLOG_WARN_ID(log_sta, "STA-0020", "{} cells have no timing in the Liberty files, first: {}", unknown, first_unknown);
    pin_of.assign(base, kInvalidId);
    lib_pin.assign(np, 0xffff);
    par::parallel_for(0, nc, 4096, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t c = lo; c < hi; ++c) {
        if (cell_lib[c] < 0) continue;
        const auto& map = master_pins[idx(masters[c])];
        for (Id p : d.cell_pins(static_cast<Id>(c)))
          if (const auto it = map.find(d.pin_name_ids()[idx(p)]); it != map.end()) {
            lib_pin[idx(p)] = it->second;
            pin_of[pin_base[c] + it->second] = p;
          }
      }
    });
    ext_cap.clear();
    for (const auto& [pin, cap] : sdc.port_load) ext_cap[pin] = static_cast<float>(cap);

    role.assign(np, -1);
    const std::size_t own = add_inner_nets(d);
    driver.assign(nn + own, kInvalidId);
    for (std::size_t p = 0; own > 0 && p < np; ++p)
      if (role[p] >= 0) driver[idx(role[p])] = static_cast<Id>(p);
    std::atomic<std::size_t> many{0};
    par::parallel_for(0, nn, 4096, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t n = lo; n < hi; ++n)
        for (Id p : d.net_pins(static_cast<Id>(n))) {
          if (!drives(d, p)) continue;
          if (driver[n] == kInvalidId) driver[n] = p;
          else ++many;
        }
    });
    if (many > 0) HLOG_WARN_ID(log_sta, "STA-0021", "{} drivers ignored: their nets have another one", many.load());

    find_constants(d);
    trace_clocks(d);
    levelize(d);
    find_ends(d);
    relate();

    mark.assign(nn + own, 0);
    wired.resize(nn + own);
    std::fill(wired.begin() + static_cast<std::ptrdiff_t>(nn), wired.end(), kInvalidId);  // inner nets have other ids now
    for (Side* s : {&side[0], &side[1]}) {
      s->on = s == &side[0] || o.hold;
      if (!s->on) continue;
      const auto k = static_cast<std::size_t>(s->groups) * 2;
      s->load.resize(nn + own);  // of nets that did not change they stay
      s->elmore.resize(np * 2, 0.0f);
      s->slew.assign(np * 2, kNoSlew);
      const float none = s == &side[0] ? -kInf : kInf;
      s->arrival.assign(np * k, none);
      s->need.assign(np * k, -none);
      s->arc_delay.assign(arcs, 0.0f);
      s->slack.assign(endpoints.size(), kInf);
    }
    if (wires) name_layers(d);
    use_means();
  }

  /// Some cells (adders) have arcs from one output to another. Where the first
  /// one is on no net it gets an id like one. Returns how many there are.
  std::size_t add_inner_nets(const Design& d) {
    std::vector<std::uint8_t> has(info.size(), 0);
    const auto inner = [&](std::size_t l, std::size_t q) { return lib->cells[l].pins[q].output && info[l].from_begin[q] < info[l].from_begin[q + 1]; };
    for (std::size_t l = 0; l < info.size(); ++l)
      for (std::size_t q = 0; q < lib->cells[l].pins.size(); ++q) has[l] |= inner(l, q);
    std::size_t n = 0;
    for (std::size_t c = 0; c < cell_lib.size(); ++c) {
      if (cell_lib[c] < 0 || !has[static_cast<std::size_t>(cell_lib[c])]) continue;
      for (std::size_t q = 0; q < pin_base[c + 1] - pin_base[c]; ++q)
        if (const Id p = pin_of[pin_base[c] + q]; p != kInvalidId && d.pins()[idx(p)].net == kInvalidId && inner(static_cast<std::size_t>(cell_lib[c]), q))
          role[idx(p)] = static_cast<std::int32_t>(d.num_nets() + n++);
    }
    return n;
  }
  /// Net of a pin, also of outputs with an id of their own.
  Id net_of(const Design& d, Id p) const {
    const Id n = d.pins()[idx(p)].net;
    return n != kInvalidId ? n : role[idx(p)] >= 0 ? role[idx(p)] : kInvalidId;
  }
  static std::span<const Id> pins_of(const Design& d, Id net) {
    return idx(net) < d.num_nets() ? d.net_pins(net) : std::span<const Id>();
  }
  /// The driver, then the other pins.
  template <class F>
  void for_pins(const Design& d, Id net, F&& f) const {
    const Id drv = driver[idx(net)];
    f(drv);
    for (Id p : pins_of(d, net))
      if (p != drv) f(p);
  }

  bool drives(const Design& d, Id p) const {
    const Pin& pin = d.pins()[idx(p)];
    if (pin.cell == kInvalidId) return pin.dir == PinDir::Output;
    const std::uint16_t q = lib_pin[idx(p)];
    return q != 0xffff && lib->cells[static_cast<std::size_t>(cell_lib[idx(pin.cell)])].pins[q].output;
  }

  /// Follows fixed values (tie cells, set_case_analysis) through the logic.
  /// Nets with a fixed value leave the graph; in cells behind them the arcs
  /// that no other input can use any more are switched off.
  void find_constants(const Design& d) {
    constexpr std::uint8_t kZero = 1, kOne = 2;
    fixed_net.assign(driver.size(), 0);
    off.clear();
    cell_off.clear();
    std::vector<std::uint8_t> tie(lib->cells.size(), 0);
    for (std::size_t l = 0; l < tie.size(); ++l)
      for (const TimingCellPin& p : lib->cells[l].pins) tie[l] |= p.output && !p.function.empty() && p.function_of.empty();
    std::vector<Id> todo;
    std::vector<Id> behind;
    std::unordered_map<Id, std::uint8_t> pins;  // set at a pin, not on its whole net
    const auto fix = [&](Id net, bool one) {
      if (net == kInvalidId || fixed_net[idx(net)]) return;
      fixed_net[idx(net)] = one ? kOne : kZero;
      todo.push_back(net);
    };
    const auto value = [&](std::size_t c, std::uint16_t q) {
      const Id p = pin_of[pin_base[c] + q];
      if (p == kInvalidId) return -1;
      if (!pins.empty())
        if (const auto it = pins.find(p); it != pins.end()) return it->second - 1;
      const Id n = net_of(d, p);
      return n == kInvalidId ? -1 : fixed_net[idx(n)] - 1;
    };
    const auto evaluate = [&](std::size_t c) {
      const TimingCell& t = lib->cells[static_cast<std::size_t>(cell_lib[c])];
      for (std::size_t q = 0; q < t.pins.size(); ++q) {
        const Id p = pin_of[pin_base[c] + q];
        if (p == kInvalidId || !t.pins[q].output || t.pins[q].function.empty()) continue;
        bool zero, one;
        t.pins[q].possible([&](std::uint16_t k) { return value(c, k); }, zero, one);
        if (zero != one) fix(net_of(d, p), one);
      }
    };
    for (const auto& [p, one] : sdc.constants) {
      if (drives(d, p)) {
        fix(d.pins()[idx(p)].net, one);
      } else if (lib_pin[idx(p)] != 0xffff) {
        pins[p] = one ? kOne : kZero;
        behind.push_back(d.pins()[idx(p)].cell);
      }
    }
    for (Id c : behind) evaluate(idx(c));
    for (std::size_t c = 0; c < cell_lib.size(); ++c)
      if (cell_lib[c] >= 0 && tie[static_cast<std::size_t>(cell_lib[c])]) evaluate(c);
    while (!todo.empty()) {
      const Id net = todo.back();
      todo.pop_back();
      for (Id p : pins_of(d, net))
        if (lib_pin[idx(p)] != 0xffff && p != driver[idx(net)]) {
          const Id c = d.pins()[idx(p)].cell;
          behind.push_back(c);
          evaluate(idx(c));
        }
    }
    std::sort(behind.begin(), behind.end());
    behind.erase(std::unique(behind.begin(), behind.end()), behind.end());
    std::map<std::vector<std::uint8_t>, std::int32_t> variants;
    for (Id cell : behind) {
      const std::size_t c = idx(cell);
      const TimingCell& t = lib->cells[static_cast<std::size_t>(cell_lib[c])];
      std::vector<std::uint8_t> v(t.arcs.size(), 0);
      bool any = false;
      for (std::size_t i = 0; i < v.size(); ++i) {
        const TimingArc& a = t.arcs[i];
        const TimingCellPin& to = t.pins[a.to];
        if (value(c, a.from) >= 0) {
          v[i] = 1;
        } else if (!a.clocked && std::find(to.function_of.begin(), to.function_of.end(), a.from) != to.function_of.end()) {
          // Is there a state in which this edge at the input gives this edge at the output?
          v[i] = !passes(to, a, [&](std::uint16_t k) { return value(c, k); });
        }
        any = any || v[i];
      }
      if (!any) continue;
      if (cell_off.empty()) cell_off.assign(cell_lib.size(), -1);
      const auto [it, fresh] = variants.emplace(v, static_cast<std::int32_t>(off.size()));
      if (fresh) off.push_back(std::move(v));
      cell_off[c] = it->second;
    }
  }
  template <class Value>
  static bool passes(const TimingCellPin& to, const TimingArc& a, Value&& value) {
    std::uint32_t known = 0, bits = 0, self = 0;
    for (std::size_t k = 0; k < to.function_of.size(); ++k) {
      if (to.function_of[k] == a.from) {
        self = 1u << k;
      } else if (const int v = value(to.function_of[k]); v >= 0) {
        known |= 1u << k;
        bits |= static_cast<std::uint32_t>(v) << k;
      }
    }
    const auto f = [&](std::uint32_t i) { return (to.function[i >> 6] >> (i & 63) & 1) != 0; };
    for (std::uint32_t i = 0; i < 1u << to.function_of.size(); ++i)
      if (!(i & self) && (i & known) == bits && f(i) != f(i | self) && f(a.in_rise ? i | self : i) == a.out_rise) return true;
    return false;
  }
  bool is_off(std::size_t cell, std::size_t arc) const { return !cell_off.empty() && cell_off[cell] >= 0 && off[idx(cell_off[cell])][arc]; }

  int add_tags(std::vector<ClockTag> t) {
    for (std::size_t i = 0; i < tag_sets.size(); ++i)
      if (tag_sets[i] == t) return static_cast<int>(i);
    tag_sets.push_back(std::move(t));
    return static_cast<int>(tag_sets.size()) - 1;
  }

  /// Follows every clock from its sources through the cells in its way.
  void trace_clocks(const Design& d) {
    tag_sets.clear();
    net_tags.assign(driver.size(), -1);
    std::unordered_map<Id, std::vector<int>> source;
    for (std::size_t c = 0; c < sdc.clocks.size(); ++c)
      for (Id p : sdc.clocks[c].sources) source[p].push_back(static_cast<int>(c));
    std::vector<std::pair<Id, ClockTag>> todo;
    std::map<Id, std::vector<ClockTag>> on;
    const auto reach = [&](Id net, ClockTag t) {
      if (net == kInvalidId) return;
      auto& v = on[net];
      if (std::find(v.begin(), v.end(), t) != v.end()) return;
      v.push_back(t);
      todo.push_back({net, t});
    };
    for (const auto& [p, clocks] : source)
      for (int c : clocks) reach(d.pins()[idx(p)].net, {c, false});
    while (!todo.empty()) {
      const auto [net, t] = todo.back();
      todo.pop_back();
      for (Id p : d.net_pins(net)) {
        const std::uint16_t q = lib_pin[idx(p)];
        if (q == 0xffff || p == driver[idx(net)]) continue;
        const std::size_t c = idx(d.pins()[idx(p)].cell);
        const auto l = static_cast<std::size_t>(cell_lib[c]);
        for (std::uint32_t i = info[l].from_begin[q]; i < info[l].from_begin[q + 1u]; ++i) {
          const TimingArc& a = lib->cells[l].arcs[info[l].from_arcs[i]];
          const Id out = pin_of[pin_base[c] + a.to];
          if (out == kInvalidId || source.contains(out)) continue;
          if (lib->cells[l].sequential && !lib->cells[l].pins[q].clock) continue;
          reach(d.pins()[idx(out)].net, {t.clock, t.inverted != (a.in_rise != a.out_rise)});
        }
      }
    }
    for (auto& [net, tags] : on) {
      std::sort(tags.begin(), tags.end());
      net_tags[idx(net)] = add_tags(std::move(tags));
    }
  }

  /// The arc counts: it starts at a pin of an earlier level.
  bool live(const Design& d, Id from, std::int32_t to_level) const {
    if (from == kInvalidId) return false;
    const Id net = net_of(d, from);
    return net != kInvalidId && level[idx(net)] >= 0 && level[idx(net)] < to_level;
  }

  template <class F>
  void for_fanout(const Design& d, Id net, F&& f) const {
    for_pins(d, net, [&](Id p) {
      const std::uint16_t q = lib_pin[idx(p)];
      if (q == 0xffff) return;
      const std::size_t c = idx(d.pins()[idx(p)].cell);
      const auto l = static_cast<std::size_t>(cell_lib[c]);
      std::uint16_t last = 0xffff;
      for (std::uint32_t i = info[l].from_begin[q]; i < info[l].from_begin[q + 1u]; ++i) {
        const std::uint16_t to = lib->cells[l].arcs[info[l].from_arcs[i]].to;
        if (to == last) continue;
        last = to;
        const Id out = pin_of[pin_base[c] + to];
        if (out == kInvalidId) continue;
        const Id n = net_of(d, out);
        if (n != kInvalidId && driver[idx(n)] == out && net_tags[idx(n)] < 0 && !fixed_net[idx(n)]) f(n);
      }
    });
  }
  template <class F>
  void for_fanin(const Design& d, Id net, F&& f) const {
    const Id p = driver[idx(net)];
    const Id cell = d.pins()[idx(p)].cell;
    if (cell == kInvalidId) return;
    const auto l = static_cast<std::size_t>(cell_lib[idx(cell)]);
    const std::uint16_t q = lib_pin[idx(p)];
    std::uint16_t last = 0xffff;
    for (std::uint32_t i = info[l].arcs_to[q]; i < info[l].arcs_to[q + 1u]; ++i) {
      const TimingArc& a = lib->cells[l].arcs[i];
      if (a.clocked || a.from == last) continue;
      last = a.from;
      const Id from = pin_of[pin_base[idx(cell)] + a.from];
      if (live(d, from, level[idx(net)])) f(net_of(d, from));
    }
  }

  void levelize(const Design& d) {
    const std::size_t nn = driver.size();
    level.assign(nn, -1);
    std::vector<std::int32_t> open(nn, 0);
    std::vector<std::int32_t> at(nn, 0);
    const auto in_graph = [&](std::size_t n) { return driver[n] != kInvalidId && net_tags[n] < 0 && !fixed_net[n]; };
    for (std::size_t n = 0; n < nn; ++n)
      if (in_graph(n)) for_fanout(d, static_cast<Id>(n), [&](Id m) { ++open[idx(m)]; });
    order.clear();
    std::size_t total = 0;
    for (std::size_t n = 0; n < nn; ++n)
      if (in_graph(n)) {
        ++total;
        if (open[n] == 0) level[n] = 0, order.push_back(static_cast<Id>(n));
      }
    std::size_t loops = 0, next = 0, tried = 0;
    std::vector<Id> reached;  // some of their inputs are done
    for (std::size_t k = 0;; ++k) {
      if (k == order.size()) {
        // Nets left are on or behind a loop: cut it where a signal enters.
        if (order.size() == total) break;
        while (tried < reached.size() && level[idx(reached[tried])] >= 0) ++tried;
        std::size_t cut;
        if (tried < reached.size()) {
          cut = idx(reached[tried]);
        } else {
          while (!(in_graph(next) && level[next] < 0)) ++next;
          cut = next;
        }
        level[cut] = at[cut];
        order.push_back(static_cast<Id>(cut));
        ++loops;
      }
      const Id n = order[k];
      for_fanout(d, n, [&](Id m) {
        if (level[idx(m)] >= 0) return;
        at[idx(m)] = std::max(at[idx(m)], level[idx(n)] + 1);
        if (--open[idx(m)] <= 0) level[idx(m)] = at[idx(m)], order.push_back(m);
        else if (reached.empty() || reached.back() != m) reached.push_back(m);
      });
    }
    if (loops > 0) HLOG_WARN_ID(log_sta, "STA-0022", "{} combinational loops cut", loops);
    const std::int32_t top = order.empty() ? -1 : *std::max_element(level.begin(), level.end());
    level_begin.assign(static_cast<std::size_t>(top) + 2, 0);
    for (Id n : order) ++level_begin[idx(level[idx(n)]) + 1];
    std::partial_sum(level_begin.begin(), level_begin.end(), level_begin.begin());
    auto pos = level_begin;
    for (std::size_t n = 0; n < nn; ++n)
      if (level[n] >= 0) order[pos[idx(level[n])]++] = static_cast<Id>(n);
  }

  // --- Start and end points ---------------------------------------------------------

  struct Matcher {
    std::unordered_map<Id, std::vector<int>> pins, cells;
    std::vector<int> of(std::initializer_list<Id> ps, Id cell) const {
      std::vector<int> v;
      const auto add = [&](const auto& m, Id i) {
        if (const auto it = m.find(i); it != m.end()) v.insert(v.end(), it->second.begin(), it->second.end());
      };
      if (!pins.empty())
        for (Id p : ps) add(pins, p);
      if (!cells.empty() && cell != kInvalidId) add(cells, cell);
      std::sort(v.begin(), v.end());
      v.erase(std::unique(v.begin(), v.end()), v.end());
      return v;
    }
  };

  static int class_of(std::map<PathEnd, int>& ids, std::vector<PathEnd>& all, PathEnd e) {
    const auto [it, fresh] = ids.emplace(e, static_cast<int>(all.size()));
    if (fresh) all.push_back(std::move(e));
    return it->second;
  }

  void find_ends(const Design& d) {
    start_id.clear();
    end_id.clear();
    starts.clear();
    ends.clear();
    clock_starts.clear();
    template_slew.clear();
    inputs.clear();
    captures.clear();
    endpoints.clear();
    Matcher from, to;
    for (std::size_t i = 0; i < sdc.exceptions.size(); ++i) {
      const auto add = [&](Matcher& m, const SdcPoints& p) {
        for (Id x : p.pins) m.pins[x].push_back(static_cast<int>(i));
        for (Id x : p.cells) m.cells[x].push_back(static_cast<int>(i));
      };
      add(from, sdc.exceptions[i].from);
      add(to, sdc.exceptions[i].to);
    }

    // Clock pins. A template per clocks at the pin and exceptions of its cell.
    std::map<std::pair<int, std::vector<int>>, int> templates;
    // Endpoint templates: library cell and pin, clock template inputs, exceptions.
    std::map<std::tuple<int, int, std::vector<int>, std::vector<int>>, int> cap_templates;
    const auto cells = d.cells();
    for (std::size_t c = 0; c < cells.size(); ++c) {
      if (cell_lib[c] < 0) continue;
      const auto l = static_cast<std::size_t>(cell_lib[c]);
      const TimingCell& t = lib->cells[l];
      bool any = !t.checks.empty();
      for (const TimingArc& a : t.arcs) any = any || a.clocked;
      if (!any) continue;
      std::vector<int> tags(t.pins.size(), -1);  // per library pin
      for (std::size_t q = 0; q < t.pins.size(); ++q) {
        const Id p = pin_of[pin_base[c] + q];
        if (p == kInvalidId || t.pins[q].output) continue;
        const Id net = d.pins()[idx(p)].net;
        if (net == kInvalidId || net_tags[idx(net)] < 0) continue;
        tags[q] = net_tags[idx(net)];
        // Paths may be named by the clock pin or by the outputs.
        std::vector<int> ex = from.of({p}, static_cast<Id>(c));
        if (!from.pins.empty())
          for (std::size_t z = 0; z < t.pins.size(); ++z)
            if (const Id out = pin_of[pin_base[c] + z]; out != kInvalidId && t.pins[z].output) {
              const auto more = from.of({out}, kInvalidId);
              ex.insert(ex.end(), more.begin(), more.end());
            }
        std::sort(ex.begin(), ex.end());
        ex.erase(std::unique(ex.begin(), ex.end()), ex.end());
        const auto [it, fresh] = templates.emplace(std::pair(tags[q], ex), static_cast<int>(templates.size()));
        if (fresh) {
          float slew = 0.0f;
          for (bool rise : {false, true}) {
            std::vector<Start> v;
            for (const ClockTag& g : tag_sets[static_cast<std::size_t>(tags[q])]) {
              v.push_back({class_of(start_id, starts, {g.clock, rise == g.inverted, ex}), {0.0f, 0.0f}});
              slew = std::max(slew, static_cast<float>(sdc.clocks[static_cast<std::size_t>(g.clock)].transition));
            }
            clock_starts.push_back(std::move(v));
          }
          template_slew.push_back(slew);
        }
        role[idx(p)] = -2 - it->second;
      }
      for (std::size_t q = 0; q < t.pins.size(); ++q) {
        const std::uint32_t b = info[l].checks_of[q], e = info[l].checks_of[q + 1];
        const Id p = pin_of[pin_base[c] + q];
        if (b == e || p == kInvalidId || tags[q] >= 0) continue;
        const Id net = d.pins()[idx(p)].net;
        if (net == kInvalidId || level[idx(net)] < 0) continue;
        const std::vector<int> ex = to.of({p}, static_cast<Id>(c));
        const auto [it, fresh] = cap_templates.emplace(std::tuple(static_cast<int>(l), static_cast<int>(q), tags, ex), static_cast<int>(captures.size()));
        if (fresh) {
          std::vector<Capture> v;
          for (std::uint32_t k = b; k < e; ++k) {
            const TimingCheck& chk = t.checks[k];
            if (tags[chk.clock] < 0 || (chk.hold && !o.hold)) continue;
            for (const ClockTag& g : tag_sets[static_cast<std::size_t>(tags[chk.clock])]) {
              Capture x;
              x.cls = class_of(end_id, ends, {g.clock, chk.clock_rise == g.inverted, ex});
              x.check = static_cast<int>(k);
              x.hold = chk.hold;
              if (t.latch && !chk.hold) {  // no borrowing: there when the latch opens
                x.cls = class_of(end_id, ends, {g.clock, chk.clock_rise != g.inverted, ex});
                x.check = -1;
              }
              x.data[0] = !chk.data_rise;
              x.data[1] = chk.data_rise;
              x.clock_slew = static_cast<float>(sdc.clocks[static_cast<std::size_t>(g.clock)].transition);
              v.push_back(x);
            }
          }
          captures.push_back(std::move(v));
        }
        if (captures[static_cast<std::size_t>(it->second)].empty()) continue;
        role[idx(p)] = static_cast<std::int32_t>(endpoints.size());
        endpoints.push_back({p, it->second});
      }
    }

    // Ports.
    std::map<Id, std::vector<const SdcIoDelay*>> in, out;
    for (const SdcIoDelay& x : sdc.input_delays) in[x.pin].push_back(&x);
    for (const SdcIoDelay& x : sdc.output_delays) out[x.pin].push_back(&x);
    std::unordered_map<Id, float> in_slew;
    for (const auto& [p, s] : sdc.input_transition) in_slew[p] = static_cast<float>(s);
    for (Id p : d.io_pins()) {
      const Id net = d.pins()[idx(p)].net;
      if (net == kInvalidId || level[idx(net)] < 0) continue;
      if (driver[idx(net)] == p) {
        Input v;
        if (const auto it = in_slew.find(p); it != in_slew.end()) v.slew = it->second;
        const std::vector<int> ex = from.of({p}, kInvalidId);
        if (const auto it = in.find(p); it != in.end()) {
          for (const SdcIoDelay* x : it->second)
            for (int r = 0; r < 2; ++r) {
              if (!x->given[0][r] && !x->given[1][r]) continue;
              Start s{class_of(start_id, starts, {x->clock, x->clock_fall, ex}), {0.0f, 0.0f}};
              for (int m = 0; m < 2; ++m) s.delay[m] = static_cast<float>(x->given[m][r] ? x->value[m][r] : x->value[1 - m][r]);
              v.starts.push_back({s, {r == 0, r == 1}});
            }
        } else {
          v.starts.push_back({{class_of(start_id, starts, {-1, false, ex}), {0.0f, 0.0f}}, {true, true}});
        }
        role[idx(p)] = static_cast<std::int32_t>(inputs.size());
        inputs.push_back(std::move(v));
      } else if (!drives(d, p)) {
        const std::vector<int> ex = to.of({p}, kInvalidId);
        std::vector<Capture> v;
        if (const auto it = out.find(p); it != out.end()) {
          for (const SdcIoDelay* x : it->second)
            for (bool hold : {false, true}) {
              const int m = hold ? 1 : 0;
              if (hold && !o.hold) continue;
              Capture k;
              k.cls = class_of(end_id, ends, {x->clock, x->clock_fall, ex});
              k.hold = hold;
              for (int r = 0; r < 2; ++r) {
                k.data[r] = x->given[m][r];
                k.margin[r] = static_cast<float>(hold ? -x->value[m][r] : x->value[m][r]);
              }
              if (k.data[0] || k.data[1]) v.push_back(k);
            }
        }
        if (v.empty()) {
          for (bool hold : {false, true}) {
            if (hold && !o.hold) continue;
            Capture k;
            k.cls = class_of(end_id, ends, {-1, false, ex});
            k.hold = hold;
            v.push_back(k);
          }
        }
        role[idx(p)] = static_cast<std::int32_t>(endpoints.size());
        endpoints.push_back({p, static_cast<std::int32_t>(captures.size())});
        captures.push_back(std::move(v));
      }
    }
  }

  // --- Which start is checked against which end -----------------------------------------

  /// Time from a launching to the capturing edge, without latencies. Setup:
  /// the smallest one > 0; hold: the largest one <= 0.
  std::pair<double, double> edge_distance(const PathEnd& s, const PathEnd& e) const {
    const SdcClock &a = sdc.clocks[idx(s.clock)], &b = sdc.clocks[idx(e.clock)];
    const double ta = s.fall ? a.fall : a.rise, tb = e.fall ? b.fall : b.rise;
    const double pa = a.period, pb = b.period, eps = 1e-3;
    double setup = std::numeric_limits<double>::infinity(), hold = -setup;
    if (pa <= 0 || pb <= 0) return {setup, hold};
    for (int i = 0; i < 1000; ++i) {
      const double t = ta + i * pa;
      const double next = tb + (std::floor((t - tb) / pb + eps / pb) + 1) * pb;
      setup = std::min(setup, next - t);
      hold = std::max(hold, next - pb - t);
      const double turns = (i + 1) * pa / pb;
      if (std::abs(turns - std::round(turns)) < 1e-6) break;
    }
    return {setup, std::min(hold, 0.0)};
  }

  static bool among(const std::vector<int>& v, int i) { return std::binary_search(v.begin(), v.end(), i); }

  /// Latest (setup) or earliest (hold) arrival allowed for a start and an end,
  /// in a frame where arrivals contain the launch latency. Infinite: any.
  double required(const PathEnd& s, const PathEnd& e, bool hold) const {
    const double any = hold ? -std::numeric_limits<double>::infinity() : std::numeric_limits<double>::infinity();
    const int m = hold ? 1 : 0;
    const double launch = s.clock >= 0 ? sdc.clocks[idx(s.clock)].latency[m] : 0.0;
    const double capture = e.clock >= 0 ? sdc.clocks[idx(e.clock)].latency[1 - m] : 0.0;
    const SdcException *delay = nullptr, *cycle = nullptr, *hold_cycle = nullptr;
    int best_delay = -1, best_cycle = -1, best_hold = -1;
    for (std::size_t i = 0; i < sdc.exceptions.size(); ++i) {
      const SdcException& x = sdc.exceptions[i];
      const auto clocks = [](const SdcPoints& p, int c) { return c >= 0 && std::find(p.clocks.begin(), p.clocks.end(), c) != p.clocks.end(); };
      const bool f = among(s.exceptions, static_cast<int>(i)), t = among(e.exceptions, static_cast<int>(i));
      if (x.from.given && !f && !clocks(x.from, s.clock)) continue;
      if (x.to.given && !t && !clocks(x.to, e.clock)) continue;
      const int rank = (f ? 8 : 0) + (t ? 4 : 0) + (x.from.given ? 2 : 0) + (x.to.given ? 1 : 0);
      switch (x.kind) {
        case SdcException::Kind::FalsePath:
          if (hold ? x.hold : x.setup) return any;
          break;
        case SdcException::Kind::MaxDelay:
          if (!hold && (rank > best_delay || (rank == best_delay && x.value < delay->value))) best_delay = rank, delay = &x;
          break;
        case SdcException::Kind::MinDelay:
          if (hold && (rank > best_delay || (rank == best_delay && x.value > delay->value))) best_delay = rank, delay = &x;
          break;
        case SdcException::Kind::Multicycle:
          if (x.setup && rank >= best_cycle) best_cycle = rank, cycle = &x;
          if (x.hold && !x.setup && rank >= best_hold) best_hold = rank, hold_cycle = &x;
          break;
      }
    }
    if (delay) return delay->value + (delay->ignore_clock_latency ? launch : capture);
    if (s.clock < 0 || e.clock < 0) return any;
    for (const auto& [a, b] : sdc.unrelated)
      if ((a == s.clock && b == e.clock) || (b == s.clock && a == e.clock)) return any;
    const auto [setup_time, hold_time] = edge_distance(s, e);
    double t = hold ? hold_time : setup_time;
    const auto period = [&](const SdcException& x) { return sdc.clocks[idx(x.start_clock ? s.clock : e.clock)].period; };
    if (cycle) t += (cycle->value - 1) * period(*cycle);
    if (hold && hold_cycle) t -= hold_cycle->value * period(*hold_cycle);
    const double u = sdc.clocks[idx(e.clock)].uncertainty[m];
    return t + capture + (hold ? u : -u);
  }

  void relate() {
    for (int m = 0; m < 2; ++m) {
      Side& s = side[m];
      s.groups = 0;
      s.group.assign(starts.size(), -1);
      s.offset.assign(starts.size(), 0.0f);
      s.required.clear();
      if (m == 1 && !o.hold) continue;
      std::vector<std::vector<double>> rows;  // of the groups
      std::vector<double> row(ends.size());
      // Rising edges first: the first class of a group sets the zero of its times.
      std::vector<std::size_t> by(starts.size());
      std::iota(by.begin(), by.end(), std::size_t{0});
      std::stable_partition(by.begin(), by.end(), [&](std::size_t i) { return !starts[i].fall; });
      for (std::size_t i : by) {
        std::size_t first = ends.size();
        for (std::size_t e = 0; e < ends.size(); ++e) {
          row[e] = required(starts[i], ends[e], m == 1);
          if (first == ends.size() && std::isfinite(row[e])) first = e;
        }
        if (first == ends.size()) continue;
        const double launch = starts[i].clock >= 0 ? sdc.clocks[idx(starts[i].clock)].latency[m] : 0.0;
        for (std::size_t g = 0; g < rows.size() && s.group[i] < 0; ++g) {
          if (!std::isfinite(rows[g][first])) continue;
          const double shift = rows[g][first] - row[first];
          bool same = true;
          for (std::size_t e = 0; e < ends.size() && same; ++e)
            same = std::isfinite(row[e]) ? std::abs(rows[g][e] - row[e] - shift) < 1e-6 : row[e] == rows[g][e];
          if (same) {
            s.group[i] = static_cast<int>(g);
            s.offset[i] = static_cast<float>(launch + shift);
          }
        }
        if (s.group[i] < 0) {
          s.group[i] = static_cast<int>(rows.size());
          s.offset[i] = static_cast<float>(launch);
          rows.push_back(row);
        }
      }
      s.groups = static_cast<int>(rows.size());
      for (const auto& r : rows) s.required.insert(s.required.end(), r.begin(), r.end());
    }
  }

  // --- Wires --------------------------------------------------------------------------

  void name_layers(const Design& d) {
    wire_layer.clear();
    const auto layers = d.routing_layers();
    for (int i = 0; i < 64; ++i) {
      const std::string_view n = wires->layer_name(i);
      if (n.empty()) break;
      int k = -1;
      for (std::size_t j = 0; j < layers.size(); ++j)
        if (layers[j].name == n) k = static_cast<int>(j);
      wire_layer.push_back(k);
    }
  }

  /// What is around the wires, from their source. Between two set_wires() it
  /// stays the same, so an update of some nets gives what one of all would.
  void look_around(const Design& d) {
    fresh_map = true;
    cap_map.reset();
    rc = file_rc;
    if (!wires || !o.routed_wires || !o.coupling || o.extraction_rules.empty()) return;
    const auto fill = wires->track_fill();
    if (!fill) return;
    if (cap_tables.empty()) cap_tables = WireCapTables(io::InputFile(o.extraction_rules).text(), o.extraction_rules, d);
    cap_map.emplace(cap_tables, *fill, wire_layer);
    use_means();
  }
  const WireCapMap* near() const { return cap_map ? &*cap_map : nullptr; }
  /// Wires that are not routed yet: as those that are.
  void use_means() {
    rc = file_rc;
    if (!cap_map) return;
    for (std::size_t l = 0; l < wire_layer.size(); ++l)
      if (const double c = cap_map->mean(static_cast<int>(l)); c > 0 && wire_layer[l] >= 0) rc.layer_cap[static_cast<std::size_t>(wire_layer[l])] = c;
    if (cap_map->mean() > 0 && o.wire_cap_ff_per_um <= 0) rc.cap = cap_map->mean();
  }

  void net_rc(const Design& d, Id net) {
    thread_local NetScratch s;
    thread_local std::vector<float> tau;
    const Id drv = driver[idx(net)];
    const auto pins = pins_of(d, net);
    s.pins.clear();
    s.pins.push_back({pin_location(d, drv), {0.0f, 0.0f}});
    for (Id p : pins)
      if (p != drv) s.pins.push_back({pin_location(d, p), {0.0f, 0.0f}});
    bool routed = false;
    if (wires && o.routed_wires) {
      s.wires.clear();
      s.vias.clear();
      routed = wires->net_wires(d, net, s.wires, s.vias);
    }
    WireClass est{rc.res, rc.cap, rc.pin_res};
    if (idx(net) < d.num_nets() && d.nets()[idx(net)].has_layers()) est = hermes::wire_class(rc, d, d.nets()[idx(net)].min_layer, d.nets()[idx(net)].max_layer);
    for (Side& side : this->side) {
      if (!side.on) continue;
      std::size_t i = 0;
      for (Id p : pins) {
        if (p == drv) continue;
        float* cap = s.pins[++i].cap;
        if (const Id c = d.pins()[idx(p)].cell; c == kInvalidId) {
          const auto it = ext_cap.find(p);
          cap[0] = cap[1] = it != ext_cap.end() ? it->second : 0.0f;
        } else if (lib_pin[idx(p)] != 0xffff) {
          const TimingCellPin& t = lib->cells[static_cast<std::size_t>(cell_lib[idx(c)])].pins[lib_pin[idx(p)]];
          const float* v = &side == &this->side[0] ? t.cap : t.min_cap;
          cap[0] = v[0];
          cap[1] = v[1];
        }
      }
      DriverLoad& l = side.load[idx(net)];
      if (!routed || !routed_net(s, rc, wire_layer, near(), um, l, tau)) estimated_net(s, est, near(), um, l, tau);
      i = 0;
      for (Id p : pins) {
        if (p == drv) continue;
        side.elmore[idx(p) * 2] = tau[i++];
        side.elmore[idx(p) * 2 + 1] = tau[i++];
      }
    }
  }

  // --- Forward: slews and arrivals ----------------------------------------------------------

  template <bool Early>
  static float worse(float a, float b) {
    return Early ? std::min(a, b) : std::max(a, b);
  }

  /// Delay and output slew of an arc into this load; `out_total`: slew at the total capacitance.
  template <bool Early>
  void arc_values(const TimingArc& a, float slew, const DriverLoad& l, float& delay, float& out, float& out_total) const {
    const int e = a.out_rise;
    const auto value = [&](const TableRange& r, float c) { return Early ? lib->best(r, slew, c) : lib->worst(r, slew, c); };
    constexpr int m = Early ? 1 : 0;
    float c = l.total(e);
    out = out_total = std::max(value(a.slew[m], c), 0.0f);
    if (l.resistive(e, out))
      for (int i = 0; i < 2; ++i) {
        c = l.effective(e, out);
        out = std::max(value(a.slew[m], c), 0.0f);
      }
    delay = value(a.delay[m], c);
  }

  /// The signal at the driver of a net: from the inputs of its cell, or a
  /// top-level input. `lib_cell`: the library cell it has or would have.
  /// input(pin): the slews and arrivals there. on_arc(arc, delay) is called for the arcs in use.
  template <bool Early, class Input_, class OnArc>
  void drive_net(const Design& d, Id net, Id drv, std::int32_t lib_cell, const DriverLoad& ld, Input_&& input, OnArc&& on_arc, float* arr, float* slew) const {
    const Side& s = side[Early ? 1 : 0];
    constexpr float none = Early ? kInf : -kInf;
    std::fill(arr, arr + s.groups * 2, none);
    slew[0] = slew[1] = kNoSlew;
    float slew_total[2] = {kNoSlew, kNoSlew};
    const auto take = [](float& x, float v) { x = x < 0 ? v : worse<Early>(x, v); };
    const auto launch = [&](const Start& st, int e, float delay) {
      if (const int g = s.group[idx(st.cls)]; g >= 0) {
        float& x = arr[g * 2 + e];
        x = worse<Early>(x, s.offset[idx(st.cls)] + st.delay[Early ? 1 : 0] + delay);
      }
    };
    const Id cell = d.pins()[idx(drv)].cell;
    if (cell == kInvalidId) {
      if (role[idx(drv)] >= 0) {
        const Input& in = inputs[idx(role[idx(drv)])];
        slew[0] = slew[1] = in.slew;
        for (const auto& [st, edges] : in.starts)
          for (int e = 0; e < 2; ++e)
            if (edges[static_cast<std::size_t>(e)]) launch(st, e, 0.0f);
      }
      return;
    }
    const auto l = static_cast<std::size_t>(lib_cell);
    const std::uint16_t q = lib_pin[idx(drv)];
    for (std::uint32_t i = info[l].arcs_to[q]; i < info[l].arcs_to[q + 1u]; ++i) {
      const TimingArc& a = lib->cells[l].arcs[i];
      const Id from = pin_of[pin_base[idx(cell)] + a.from];
      if (from == kInvalidId || is_off(idx(cell), i)) continue;
      const int in = a.in_rise, out = a.out_rise;
      float delay, os, ot;
      if (a.clocked) {
        const std::int32_t r = role[idx(from)];
        if (r > -2) continue;  // no clock there
        const auto t = static_cast<std::size_t>(-2 - r);
        arc_values<Early>(a, template_slew[t], ld, delay, os, ot);
        for (const Start& st : clock_starts[t * 2 + static_cast<std::size_t>(in)]) launch(st, out, delay);
      } else {
        if (!live(d, from, level[idx(net)])) continue;
        const std::pair<const float*, const float*> f = input(from);
        const float is = f.first[in];
        if (is < 0) continue;
        arc_values<Early>(a, is, ld, delay, os, ot);
        for (int g = 0; g < s.groups; ++g) {
          float& x = arr[g * 2 + out];
          x = worse<Early>(x, f.second[g * 2 + in] + delay);
        }
      }
      on_arc(i, delay);
      take(slew[out], os);
      take(slew_total[out], ot);
    }
    for (int e = 0; e < 2; ++e)
      if (slew[e] > 0 && ld.resistive(e, slew[e])) slew[e] = ld.driver_slew(e, slew[e], slew_total[e]);
  }

  /// Computes a net from the inputs of its driver to its sinks. True if
  /// something changed that later nets read.
  template <bool Early>
  bool forward(const Design& d, Id net) {
    Side& s = side[Early ? 1 : 0];
    const std::size_t k = static_cast<std::size_t>(s.groups) * 2;
    thread_local std::vector<float> arr, sink;
    arr.resize(k);
    sink.resize(k);
    float slew[2];
    const Id drv = driver[idx(net)];
    const Id cell = d.pins()[idx(drv)].cell;
    drive_net<Early>(
        d, net, drv, cell == kInvalidId ? -1 : cell_lib[idx(cell)], s.load[idx(net)],
        [&](Id from) { return std::pair<const float*, const float*>(&s.slew[idx(from) * 2], s.arrival.data() + idx(from) * k); },
        [&](std::uint32_t i, float delay) { s.arc_delay[arc_base[idx(cell)] + i] = delay; }, arr.data(), slew);
    bool changed = false;
    const auto store = [&](Id p, const float* sl, const float* ar) {
      float* os = &s.slew[idx(p) * 2];
      float* oa = s.arrival.data() + idx(p) * k;
      if (os[0] != sl[0] || os[1] != sl[1] || !std::equal(oa, oa + k, ar)) changed = true;
      std::copy(sl, sl + 2, os);
      std::copy(ar, ar + k, oa);
    };
    store(drv, slew, arr.data());
    for (Id p : pins_of(d, net)) {
      if (p == drv) continue;
      float sl[2];
      for (std::size_t e = 0; e < 2; ++e) {
        StageDelay w{0.0f, kNoSlew};
        if (slew[e] >= 0) w = stage_delay(s.elmore[idx(p) * 2 + e], slew[e]);
        sl[e] = w.slew;
        for (std::size_t g = e; g < k; g += 2) sink[g] = arr[g] + w.delay;
      }
      store(p, sl, sink.data());
    }
    return changed;
  }

  // --- Backward: required times ------------------------------------------------------------

  /// Tightens `need` (one entry per group and edge) by the constraints at an endpoint; returns the slack.
  template <bool Early>
  float constrain(const Design& d, std::int32_t end, float* need) const {
    const Side& s = side[Early ? 1 : 0];
    const Endpoint& ep = endpoints[idx(end)];
    const std::size_t k = static_cast<std::size_t>(s.groups) * 2;
    const float* sl = &s.slew[idx(ep.pin) * 2];
    const float* ar = s.arrival.data() + idx(ep.pin) * k;
    const TimingCell* cell = nullptr;
    if (const Id c = d.pins()[idx(ep.pin)].cell; c != kInvalidId) cell = &lib->cells[static_cast<std::size_t>(cell_lib[idx(c)])];
    float slack = kInf;
    for (const Capture& x : captures[idx(ep.captures)]) {
      if (x.hold != Early) continue;
      for (int e = 0; e < 2; ++e) {
        if (!x.data[e] || sl[e] < 0) continue;
        const float margin = x.check >= 0 ? lib->worst(cell->checks[idx(x.check)].margin, sl[e], x.clock_slew) : x.margin[e];
        for (int g = 0; g < s.groups; ++g) {
          const float r = s.required[static_cast<std::size_t>(g) * ends.size() + idx(x.cls)];
          if (!std::isfinite(r)) continue;
          const float t = Early ? r + margin : r - margin;
          float& n = need[g * 2 + e];
          n = Early ? std::max(n, t) : std::min(n, t);
          const float a = ar[g * 2 + e];
          if (std::isfinite(a)) slack = std::min(slack, Early ? a - t : t - a);
        }
      }
    }
    return slack;
  }

  /// Required times of a net from those behind its sinks. True if that of the driver changed.
  template <bool Early>
  bool backward(const Design& d, Id net) {
    Side& s = side[Early ? 1 : 0];
    const std::size_t k = static_cast<std::size_t>(s.groups) * 2;
    constexpr float none = Early ? -kInf : kInf;
    const auto tighter = [](float a, float b) { return Early ? std::max(a, b) : std::min(a, b); };
    thread_local std::vector<float> at_driver;
    at_driver.assign(k, none);
    const Id drv = driver[idx(net)];
    const float* ds = &s.slew[idx(drv) * 2];
    const auto behind = [&](Id p, float* need) {  // the cell of the pin
      const std::uint16_t q = lib_pin[idx(p)];
      if (q == 0xffff) return;
      const std::size_t c = idx(d.pins()[idx(p)].cell);
      const auto l = static_cast<std::size_t>(cell_lib[c]);
      for (std::uint32_t i = info[l].from_begin[q]; i < info[l].from_begin[q + 1u]; ++i) {
        const std::uint32_t ai = info[l].from_arcs[i];
        const TimingArc& a = lib->cells[l].arcs[ai];
        const Id out = pin_of[pin_base[c] + a.to];
        if (out == kInvalidId || s.slew[idx(p) * 2 + a.in_rise] < 0 || is_off(c, ai)) continue;
        const Id n = net_of(d, out);
        if (n == kInvalidId || driver[idx(n)] != out || level[idx(n)] <= level[idx(net)]) continue;
        const float delay = s.arc_delay[arc_base[c] + ai];
        const float* on = s.need.data() + idx(out) * k;
        for (int g = 0; g < s.groups; ++g) {
          float& x = need[g * 2 + a.in_rise];
          x = tighter(x, on[g * 2 + a.out_rise] - delay);
        }
      }
    };
    behind(drv, at_driver.data());
    for (Id p : pins_of(d, net)) {
      if (p == drv) continue;
      float* need = s.need.data() + idx(p) * k;
      std::fill(need, need + k, none);
      if (const std::int32_t r = role[idx(p)]; r >= 0) s.slack[idx(r)] = constrain<Early>(d, r, need);
      behind(p, need);
      for (std::size_t e = 0; e < 2; ++e) {
        if (ds[e] < 0) continue;
        const float w = stage_delay(s.elmore[idx(p) * 2 + e], ds[e]).delay;
        for (std::size_t g = e; g < k; g += 2) at_driver[g] = tighter(at_driver[g], need[g] - w);
      }
    }
    float* old = s.need.data() + idx(drv) * k;
    if (std::equal(old, old + k, at_driver.data())) return false;
    std::copy(at_driver.begin(), at_driver.end(), old);
    return true;
  }

  // --- Swapped cells -------------------------------------------------------------------------

  /// Same pins, arcs and checks in the same order, same function: only numbers differ.
  static bool alike(const TimingCell& a, const TimingCell& b) {
    const auto pin = [](const TimingCellPin& x, const TimingCellPin& y) {
      return x.name == y.name && x.input == y.input && x.output == y.output && x.clock == y.clock && x.function_of == y.function_of && x.function == y.function;
    };
    const auto arc = [](const TimingArc& x, const TimingArc& y) {
      return x.from == y.from && x.to == y.to && x.in_rise == y.in_rise && x.out_rise == y.out_rise && x.clocked == y.clocked;
    };
    const auto check = [](const TimingCheck& x, const TimingCheck& y) {
      return x.data == y.data && x.clock == y.clock && x.data_rise == y.data_rise && x.clock_rise == y.clock_rise && x.hold == y.hold;
    };
    return a.sequential == b.sequential && a.latch == b.latch && a.behavior == b.behavior && std::equal(a.pins.begin(), a.pins.end(), b.pins.begin(), b.pins.end(), pin) &&
           std::equal(a.arcs.begin(), a.arcs.end(), b.arcs.begin(), b.arcs.end(), arc) &&
           std::equal(a.checks.begin(), a.checks.end(), b.checks.begin(), b.checks.end(), check);
  }
  /// Is it known what the cell does? Only then may another one take its place.
  static bool known(const TimingCell& c) {
    if (c.sequential) return !c.behavior.empty();
    bool any = false;
    for (const TimingCellPin& p : c.pins) {
      if (p.output && p.function.empty()) return false;
      any = any || p.output;
    }
    return any;
  }

  void find_families(const Design& d) {
    const std::size_t n = master_lib.size();
    families.clear();
    family_of.assign(n, -1);
    strength.assign(n, 0.0f);
    buffer_list.clear();
    std::unordered_map<std::string, std::vector<std::int32_t>> by_key;
    for (std::size_t m = 0; m < n; ++m) {
      if (master_lib[m] < 0) continue;
      const TimingCell& c = lib->cells[idx(master_lib[m])];
      strength[m] = resistance_of(c);
      if (!known(c)) continue;
      std::string key = std::to_string(c.arcs.size()) + ',' + std::to_string(c.checks.size()) + c.behavior;
      for (const TimingCellPin& p : c.pins) key += ' ' + p.name;
      auto& at = by_key[key];
      for (std::int32_t f : at)
        if (alike(lib->cells[idx(master_lib[idx(families[idx(f)][0])])], c)) family_of[m] = f;
      if (family_of[m] < 0) {
        family_of[m] = static_cast<std::int32_t>(families.size());
        at.push_back(family_of[m]);
        families.emplace_back();
      }
      families[idx(family_of[m])].push_back(static_cast<Id>(m));
    }
    const auto weaker = [&](Id a, Id b) { return std::pair(-strength[idx(a)], a) < std::pair(-strength[idx(b)], b); };
    for (auto& f : families) std::sort(f.begin(), f.end(), weaker);
    std::vector<Id> buf;
    for (std::size_t m = 0; m < n; ++m) {
      if (family_of[m] < 0) continue;
      const TimingCell& c = lib->cells[idx(master_lib[m])];
      if (c.sequential || c.pins.size() != 2) continue;
      const std::size_t o = c.pins[0].output ? 0 : 1;
      const TimingCellPin& p = c.pins[o];
      if (p.output && !p.input && !c.pins[1 - o].output && p.function_of.size() == 1 && (p.function[0] & 3u) == 2u) buf.push_back(static_cast<Id>(m));
    }
    std::sort(buf.begin(), buf.end(), weaker);
    for (Id m : buf) {
      const TimingCell& c = lib->cells[idx(master_lib[idx(m)])];
      const std::size_t o = c.pins[0].output ? 0 : 1;
      const Id in = d.pin_names().find(c.pins[1 - o].name), out = d.pin_names().find(c.pins[o].name);
      if (in == kInvalidId || out == kInvalidId) continue;
      buffer_list.push_back({m, in, out, {c.pins[1 - o].cap[0], c.pins[1 - o].cap[1]}, strength[idx(m)]});
    }
  }
  /// How fast delay grows with load, on average over the arcs, at a middling slew.
  float resistance_of(const TimingCell& c) const {
    double sum = 0.0;
    int n = 0;
    for (const TimingArc& a : c.arcs) {
      const TimingTable& t = lib->tables[a.delay[0].first];
      if (t.ny < 2) continue;
      const float* y = lib->numbers.data() + t.y;
      const float x = lib->numbers[t.x + t.nx / 2u], y0 = y[t.ny / 3], y1 = y[t.ny - 1 - t.ny / 4];
      if (!(y1 > y0)) continue;
      sum += (lib->worst(a.delay[0], x, y1) - lib->worst(a.delay[0], x, y0)) / (y1 - y0);
      ++n;
    }
    return n > 0 ? static_cast<float>(sum / n) : 0.0f;
  }

  /// Takes over another master of a cell without building the graph again. False: that is needed.
  bool swap(const Design& d, Id cell) {
    if (idx(cell) >= cell_lib.size() || seen != &d) return false;
    const auto masters = d.cell_master_ids();
    const Id m = idx(cell) < masters.size() ? masters[idx(cell)] : kInvalidId;
    if (m == kInvalidId || idx(m) >= master_lib.size()) return false;
    const int now = cell_lib[idx(cell)], next = master_lib[idx(m)];
    if (now == next) return true;
    if (now < 0 || next < 0 || !alike(lib->cells[idx(now)], lib->cells[idx(next)])) return false;
    cell_lib[idx(cell)] = next;
    return true;
  }

  // --- TimingModel ------------------------------------------------------------------------------

  std::span<const Id> alternatives(Id master) const {
    if (master < 0 || idx(master) >= family_of.size() || family_of[idx(master)] < 0) return {};
    return families[idx(family_of[idx(master)])];
  }
  const TimingCell* cell_of(Id master) const { return master >= 0 && idx(master) < master_lib.size() && master_lib[idx(master)] >= 0 ? &lib->cells[idx(master_lib[idx(master)])] : nullptr; }
  bool dont_use(Id master) const {
    const TimingCell* c = cell_of(master);
    return !c || c->dont_use;
  }
  float max_load(Id master) const {
    float m = kInf;
    if (const TimingCell* c = cell_of(master))
      for (const TimingCellPin& p : c->pins)
        if (p.output) m = std::min(m, p.max_cap);
    return m;
  }
  float drive_resistance(Id master) const { return master >= 0 && idx(master) < strength.size() ? strength[idx(master)] : 0.0f; }
  std::span<const Buffer> buffers() const { return buffer_list; }
  // For late signals, or early ones.
  template <bool Early>
  const Side& of() const { return side[Early ? 1 : 0]; }
  template <bool Early>
  std::size_t timing_values() const { return static_cast<std::size_t>(of<Early>().groups) * 2; }
  Id driver_of(Id net) const { return net >= 0 && idx(net) < level.size() && level[idx(net)] >= 0 ? driver[idx(net)] : kInvalidId; }
  template <bool Early>
  std::array<float, 2> pin_cap(Id pin, Id master) const {
    const Id c = seen->pins()[idx(pin)].cell;
    if (c == kInvalidId) {
      const auto it = ext_cap.find(pin);
      const float v = it != ext_cap.end() ? it->second : 0.0f;
      return {v, v};
    }
    if (lib_pin[idx(pin)] == 0xffff) return {0.0f, 0.0f};
    const int l = master == kInvalidId ? cell_lib[idx(c)] : master_lib[idx(master)];
    const TimingCellPin& p = lib->cells[idx(l)].pins[lib_pin[idx(pin)]];
    return Early ? std::array{p.min_cap[0], p.min_cap[1]} : std::array{p.cap[0], p.cap[1]};
  }
  template <bool Early>
  Signal signal(Id pin) const {
    const Side& s = of<Early>();
    const std::size_t k = timing_values<Early>();
    const auto a = s.arrival.begin() + static_cast<std::ptrdiff_t>(idx(pin) * k);
    return {{s.slew[idx(pin) * 2], s.slew[idx(pin) * 2 + 1]}, {a, a + static_cast<std::ptrdiff_t>(k)}};
  }
  WireClass wire_class(int min_layer, int max_layer) const { return hermes::wire_class(rc, *seen, min_layer, max_layer); }
  void wires_of(std::span<const TimingModel::NetPin> pins, const WireClass& w, Wires& out) const {
    thread_local NetScratch s;
    s.pins.clear();
    for (const auto& p : pins) s.pins.push_back({p.at, {p.cap[0], p.cap[1]}});
    out.length = estimated_net(s, w, near(), um, out.load, out.tau);
  }
  template <bool Early>
  bool drive(Id drv, Id master, std::span<const Changed> changed, const DriverLoad& load, Signal& out) const {
    const Side& s = of<Early>();
    const Design& d = *seen;
    const std::size_t k = timing_values<Early>();
    out.arrival.resize(k);
    const Id cell = d.pins()[idx(drv)].cell;
    const std::int32_t l = cell == kInvalidId ? -1 : master == kInvalidId ? cell_lib[idx(cell)] : master_lib[idx(master)];
    drive_net<Early>(
        d, net_of(d, drv), drv, l, load,
        [&](Id from) {
          for (const Changed& c : changed)
            if (c.pin == from) return std::pair<const float*, const float*>(c.signal->slew.data(), c.signal->arrival.data());
          return std::pair<const float*, const float*>(&s.slew[idx(from) * 2], s.arrival.data() + idx(from) * k);
        },
        [](std::uint32_t, float) {}, out.arrival.data(), out.slew.data());
    return out.slew[0] >= 0 || out.slew[1] >= 0;
  }
  template <bool Early>
  bool drive(const Buffer& b, const Signal& in, const DriverLoad& load, Signal& out) const {
    const TimingCell& c = lib->cells[idx(master_lib[idx(b.master)])];
    out.slew = {kNoSlew, kNoSlew};
    out.arrival.assign(in.arrival.size(), Early ? kInf : -kInf);
    float total[2] = {kNoSlew, kNoSlew};
    for (const TimingArc& a : c.arcs) {
      const std::size_t i = a.in_rise, o = a.out_rise;
      if (in.slew[i] < 0) continue;
      float delay, os, ot;
      arc_values<Early>(a, in.slew[i], load, delay, os, ot);
      for (std::size_t g = 0; g < in.arrival.size(); g += 2) out.arrival[g + o] = worse<Early>(out.arrival[g + o], in.arrival[g + i] + delay);
      out.slew[o] = out.slew[o] < 0 ? os : worse<Early>(out.slew[o], os);
      total[o] = total[o] < 0 ? ot : worse<Early>(total[o], ot);
    }
    for (int e = 0; e < 2; ++e) {
      float& x = out.slew[static_cast<std::size_t>(e)];
      if (x > 0 && load.resistive(e, x)) x = load.driver_slew(e, x, total[e]);
    }
    return out.slew[0] >= 0 || out.slew[1] >= 0;
  }
  void at_sink(const Signal& drv, const float* tau, Signal& out) const {
    out.arrival.resize(drv.arrival.size());
    for (std::size_t e = 0; e < 2; ++e) {
      StageDelay w{0.0f, kNoSlew};
      if (drv.slew[e] >= 0) w = stage_delay(tau[e], drv.slew[e]);
      out.slew[e] = w.slew;
      for (std::size_t g = e; g < drv.arrival.size(); g += 2) out.arrival[g] = drv.arrival[g] + w.delay;
    }
  }
  template <bool Early>
  float slack(Id sink, const Signal& x, Id master) const {
    const Side& s = of<Early>();
    const Design& d = *seen;
    const std::size_t k = timing_values<Early>();
    float extra[2] = {0.0f, 0.0f};  // what the slew adds behind the pin: to the delay, or to a check (hold: takes off)
    const std::uint16_t q = lib_pin[idx(sink)];
    if (q != 0xffff) {
      const std::size_t c = idx(d.pins()[idx(sink)].cell);
      const auto l = static_cast<std::size_t>(cell_lib[c]);
      const TimingCell& t = lib->cells[l];
      const float* old = &s.slew[idx(sink) * 2];
      bool seen_arc[2] = {false, false};
      const auto take = [&](int e, float v) {
        extra[e] = seen_arc[e] ? worse<Early>(extra[e], v) : v;
        seen_arc[e] = true;
      };
      for (std::uint32_t i = info[l].from_begin[q]; i < info[l].from_begin[q + 1u]; ++i) {
        const TimingArc& a = t.arcs[info[l].from_arcs[i]];
        const std::size_t e = a.in_rise;
        const Id out = pin_of[pin_base[c] + a.to];
        if (out == kInvalidId || x.slew[e] < 0 || old[e] < 0 || is_off(c, info[l].from_arcs[i])) continue;
        const Id n = net_of(d, out);
        if (n == kInvalidId || driver[idx(n)] != out || level[idx(n)] < 0) continue;
        const float load = s.load[idx(n)].total(a.out_rise);
        const auto delay = [&](float slew) { return Early ? lib->best(a.delay[1], slew, load) : lib->worst(a.delay[0], slew, load); };
        take(a.in_rise, delay(x.slew[e]) - delay(old[e]));
      }
      const TimingCell& next = master == kInvalidId ? t : lib->cells[idx(master_lib[idx(master)])];
      if (role[idx(sink)] >= 0)
        for (const Capture& y : captures[idx(endpoints[idx(role[idx(sink)])].captures)])
          if (y.hold == Early && y.check >= 0)
            for (int e = 0; e < 2; ++e)
              if (y.data[e] && x.slew[idx(e)] >= 0 && old[e] >= 0)
                take(e, (Early ? -1.0f : 1.0f) * (lib->worst(next.checks[idx(y.check)].margin, x.slew[idx(e)], y.clock_slew) - lib->worst(t.checks[idx(y.check)].margin, old[e], y.clock_slew)));
    }
    float w = kInf;
    const float* need = s.need.data() + idx(sink) * k;
    for (std::size_t i = 0; i < k; ++i)
      if (std::isfinite(x.arrival[i]) && std::isfinite(need[i])) w = std::min(w, Early ? x.arrival[i] + extra[i & 1] - need[i] : need[i] - x.arrival[i] - extra[i & 1]);
    return w;
  }

  float harm(Id sink, const Signal& x, double target) const {
    // Part of a change of slew that the next stage turns into delay.
    constexpr float kPart = 0.25f;
    const std::uint16_t q = lib_pin[idx(sink)];
    if (q == 0xffff) return 0.0f;
    const Side& s = side[0];
    const Design& d = *seen;
    const std::size_t k = timing_values<false>(), c = idx(d.pins()[idx(sink)].cell), l = static_cast<std::size_t>(cell_lib[c]);
    float sum = 0.0f;
    for (std::uint32_t i = info[l].from_begin[q]; i < info[l].from_begin[q + 1u]; ++i) {
      const TimingArc& a = lib->cells[l].arcs[info[l].from_arcs[i]];
      const float in = x.slew[a.in_rise];
      const Id out = pin_of[pin_base[c] + a.to];
      if (out == kInvalidId || in < 0 || in <= s.slew[idx(sink) * 2 + a.in_rise] || is_off(c, info[l].from_arcs[i])) continue;
      const Id n = net_of(d, out);
      if (n == kInvalidId || driver[idx(n)] != out || level[idx(n)] < 0) continue;
      const float now = s.slew[idx(out) * 2 + a.out_rise];
      const float more = now < 0 ? 0.0f : kPart * (lib->worst(a.slew[0], in, s.load[idx(n)].total(a.out_rise)) - now);
      if (more <= 0) continue;
      float left = kInf;
      for (std::size_t g = a.out_rise; g < k; g += 2)
        if (const float r = s.need[idx(out) * k + g], t = s.arrival[idx(out) * k + g]; std::isfinite(r) && std::isfinite(t)) left = std::min(left, r - t);
      sum += std::clamp(static_cast<float>(target) - (left - more), 0.0f, more);
    }
    return sum;
  }

  template <bool Early>
  void endpoints_behind(double below, std::vector<float>& weight) const {
    const Side& s = of<Early>();
    const Design& d = *seen;
    const std::size_t k = timing_values<Early>();
    const auto limit = static_cast<float>(below);
    weight.assign(d.num_pins(), 0.0f);
    const auto fails = [&](std::size_t from, std::size_t out, int in, int o, float delay) {
      const float *a = s.arrival.data() + from * k, *n = s.need.data() + out * k;
      for (std::size_t g = 0; g < k; g += 2) {
        const float x = a[g + idx(in)] + delay, r = n[g + idx(o)];
        if (std::isfinite(x) && std::isfinite(r) && (Early ? x - r : r - x) < limit) return true;
      }
      return false;
    };
    std::vector<float> share(driver.size(), 0.0f);  // per net: what is behind it, for each of the inputs of its driver that fail
    /// What is behind the cell of a pin on this level.
    const auto through = [&](Id p, std::int32_t at) {
      float w = 0.0f;
      const std::uint16_t q = lib_pin[idx(p)];
      if (q == 0xffff) return w;
      const std::size_t c = idx(d.pins()[idx(p)].cell);
      const auto l = static_cast<std::size_t>(cell_lib[c]);
      Id done = kInvalidId;  // arcs to the same output follow each other
      for (std::uint32_t i = info[l].from_begin[q]; i < info[l].from_begin[q + 1u]; ++i) {
        const std::uint32_t ai = info[l].from_arcs[i];
        const TimingArc& a = lib->cells[l].arcs[ai];
        const Id out = pin_of[pin_base[c] + a.to];
        if (out == kInvalidId || out == done || s.slew[idx(p) * 2 + a.in_rise] < 0 || is_off(c, ai)) continue;
        const Id n = net_of(d, out);
        if (n == kInvalidId || driver[idx(n)] != out || level[idx(n)] <= at || !(share[idx(n)] > 0)) continue;
        if (fails(idx(p), idx(out), a.in_rise, a.out_rise, s.arc_delay[arc_base[c] + ai])) w += share[idx(n)], done = out;
      }
      return w;
    };
    const auto do_net = [&](Id net) {
      const Id drv = driver[idx(net)];
      float sum = through(drv, level[idx(net)]);  // of adders: one output can start another
      for (Id p : pins_of(d, net)) {
        if (p == drv) continue;
        float w = through(p, level[idx(net)]);
        if (const std::int32_t r = role[idx(p)]; r >= 0 && s.slack[idx(r)] < limit) w += 1.0f;
        weight[idx(p)] = w;
        sum += w;
      }
      const Id cell = d.pins()[idx(drv)].cell;
      weight[idx(drv)] = sum;
      if (!(sum > 0) || cell == kInvalidId) return;
      const std::size_t c = idx(cell);
      const auto l = static_cast<std::size_t>(cell_lib[c]);
      const std::uint16_t q = lib_pin[idx(drv)];
      int inputs_failing = 0;
      Id last = kInvalidId;
      for (std::uint32_t i = info[l].arcs_to[q]; i < info[l].arcs_to[q + 1u]; ++i) {
        const TimingArc& a = lib->cells[l].arcs[i];
        const Id from = pin_of[pin_base[c] + a.from];
        if (from == kInvalidId || from == last || a.clocked || is_off(c, i) || !live(d, from, level[idx(net)]) || s.slew[idx(from) * 2 + a.in_rise] < 0) continue;
        if (fails(idx(from), idx(drv), a.in_rise, a.out_rise, s.arc_delay[arc_base[c] + i])) ++inputs_failing, last = from;
      }
      share[idx(net)] = inputs_failing > 0 ? sum / static_cast<float>(inputs_failing) : 0.0f;
    };
    for (std::size_t l = levels(); l-- > 0;) run(level_nets(l), [&](std::size_t, Id n) { do_net(n); });
  }

  template <bool Early>
  struct Model final : TimingModel {
    const State& s;
    explicit Model(const State& state) : s(state) {}
    const TimingModel* hold() const override { return s.side[1].on ? &s.hold_answers : nullptr; }
    void next_nets(Id net, std::vector<Id>& out) const override {
      if (net >= 0 && idx(net) < s.level.size() && s.level[idx(net)] >= 0) s.for_fanout(*s.seen, net, [&](Id n) { if (s.level[idx(n)] > s.level[idx(net)]) out.push_back(n); });
    }
    void previous_nets(Id net, std::vector<Id>& out) const override {
      if (net >= 0 && idx(net) < s.level.size() && s.level[idx(net)] >= 0) s.for_fanin(*s.seen, net, [&](Id n) { out.push_back(n); });
    }
    void endpoints_behind(double below, std::vector<float>& weight) const override { s.template endpoints_behind<Early>(below, weight); }
    std::span<const Id> alternatives(Id master) const override { return s.alternatives(master); }
    bool dont_use(Id master) const override { return s.dont_use(master); }
    float max_load(Id master) const override { return s.max_load(master); }
    float drive_resistance(Id master) const override { return s.drive_resistance(master); }
    std::span<const Buffer> buffers() const override { return s.buffers(); }
    std::size_t timing_values() const override { return s.template timing_values<Early>(); }
    Id driver(Id net) const override { return s.driver_of(net); }
    bool on_clock(Id net) const override { return net >= 0 && idx(net) < s.net_tags.size() && s.net_tags[idx(net)] >= 0; }
    std::array<float, 2> pin_cap(Id pin, Id master) const override { return s.template pin_cap<Early>(pin, master); }
    Signal signal(Id pin) const override { return s.template signal<Early>(pin); }
    WireClass wire_class(int min_layer, int max_layer) const override { return s.wire_class(min_layer, max_layer); }
    void wires(std::span<const NetPin> pins, const WireClass& w, Wires& out) const override { s.wires_of(pins, w, out); }
    bool drive(Id drv, Id master, std::span<const Changed> changed, const DriverLoad& load, Signal& out) const override { return s.template drive<Early>(drv, master, changed, load, out); }
    bool drive(const Buffer& b, const Signal& in, const DriverLoad& load, Signal& out) const override { return s.template drive<Early>(b, in, load, out); }
    void at_sink(const Signal& drv, const float* tau, Signal& out) const override { s.at_sink(drv, tau, out); }
    float slack(Id sink, const Signal& x, Id master) const override { return s.template slack<Early>(sink, x, master); }
    float harm(Id sink, const Signal& x, double target) const override { return Early ? 0.0f : s.harm(sink, x, target); }
    double shortest_period() const override {
      double p = 0.0;
      for (const SdcClock& c : s.sdc.clocks)
        if (c.period > 0 && (p == 0.0 || c.period < p)) p = c.period;
      return p;
    }
  };
  Model<false> answers{*this};
  Model<true> hold_answers{*this};

  // --- Updates -----------------------------------------------------------------------------

  template <class F>
  static void run_blocks(std::span<const Id> nets, F&& f) {
    // Waking a thread costs as much as a few dozen nets.
    const par::ThreadLimit few(static_cast<int>(std::min<std::size_t>(nets.size() / 64 + 1, 1024)));
    par::parallel_for(0, nets.size(), 32, f);
  }
  template <class F>
  static void run(std::span<const Id> nets, F&& f) {
    run_blocks(nets, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t i = lo; i < hi; ++i) f(i, nets[i]);
    });
  }
  std::span<const Id> level_nets(std::size_t l) const {
    return std::span(order).subspan(level_begin[l], level_begin[l + 1] - level_begin[l]);
  }
  std::size_t levels() const { return level_begin.size() - 1; }

  template <bool Early>
  void full_side(const Design& d) {
    for (std::size_t l = 0; l < levels(); ++l) run(level_nets(l), [&](std::size_t, Id n) { forward<Early>(d, n); });
    for (std::size_t l = levels(); l-- > 0;) run(level_nets(l), [&](std::size_t, Id n) { backward<Early>(d, n); });
    summarize(Early ? 1 : 0);
  }

  /// Nets waiting to be computed, by level.
  struct Queue {
    std::vector<std::vector<Id>> at;
    std::vector<std::uint8_t>& mark;
    const std::vector<std::int32_t>& level;
    Queue(std::size_t levels, std::vector<std::uint8_t>& m, const std::vector<std::int32_t>& l) : at(levels), mark(m), level(l) {}
    void push(Id n) {
      if (std::atomic_ref(mark[idx(n)]).exchange(1, std::memory_order_relaxed) == 0) at[idx(level[idx(n)])].push_back(n);
    }
    std::vector<Id> take(std::size_t l) {
      std::vector<Id> v = std::move(at[l]);
      for (Id n : v) mark[idx(n)] = 0;
      return v;
    }
    /// each(net, found) for all of them in parallel; found(net) adds one. The
    /// order in a level depends on the threads, but no result depends on that.
    template <class F>
    void grow(std::span<const Id> nets, F&& each) {
      std::mutex one;
      run_blocks(nets, [&](std::size_t lo, std::size_t hi) {
        thread_local std::vector<Id> mine;
        mine.clear();
        for (std::size_t i = lo; i < hi; ++i)
          each(nets[i], [&](Id n) {
            auto m = std::atomic_ref(mark[idx(n)]);
            if (m.load(std::memory_order_relaxed) == 0 && m.exchange(1, std::memory_order_relaxed) == 0) mine.push_back(n);
          });
        if (mine.empty()) return;
        const std::lock_guard lock(one);
        for (Id n : mine) at[idx(level[idx(n)])].push_back(n);
      });
    }
  };

  template <bool Early>
  std::size_t partial_side(const Design& d, std::span<const Id> nets) {
    std::vector<Id> done;
    {
      Queue q(levels(), mark, level);
      for (Id n : nets) q.push(n);
      for (std::size_t l = 0; l < levels(); ++l) {
        const std::vector<Id> now = q.take(l);
        q.grow(now, [&](Id n, auto&& found) {
          if (forward<Early>(d, n))
            for_fanout(d, n, [&](Id m) {
              if (level[idx(m)] > level[idx(n)]) found(m);
            });
        });
        done.insert(done.end(), now.begin(), now.end());
      }
    }
    Queue q(levels(), mark, level);
    for (Id n : done) q.push(n);
    q.grow(done, [&](Id n, auto&& found) { for_fanin(d, n, found); });  // delays of the driver's arcs
    for (std::size_t l = levels(); l-- > 0;)
      q.grow(q.take(l), [&](Id n, auto&& found) {
        if (backward<Early>(d, n)) for_fanin(d, n, found);
      });
    summarize(Early ? 1 : 0);
    return done.size();
  }

  void summarize(int m) {
    const std::vector<float>& v = side[m].slack;
    TimingSummary s = par::parallel_reduce(
        std::size_t{0}, v.size(), std::size_t{4096}, TimingSummary{},
        [&](std::size_t lo, std::size_t hi) {
          TimingSummary a;
          for (std::size_t i = lo; i < hi; ++i) {
            if (!std::isfinite(v[i])) continue;
            const double x = v[i];
            ++a.endpoints;
            a.worst_slack = std::min(a.worst_slack, x);
            if (x < 0) ++a.violations, a.tns += x;
          }
          return a;
        },
        [](TimingSummary a, const TimingSummary& b) {
          a.endpoints += b.endpoints;
          a.violations += b.violations;
          a.tns += b.tns;
          a.worst_slack = std::min(a.worst_slack, b.worst_slack);
          return a;
        });
    s.wns = s.violations > 0 ? s.worst_slack : 0.0;
    sum[m] = s;
  }

  void update(const Design& d) {
    if (attached != &d) {  // nobody says what changed
      everything = all_wires = maybe_structure = true;
      dirty.clear();
      swapped.clear();
    }
    stats = {};
    for (Id c : swapped)
      if (!maybe_structure) maybe_structure = !swap(d, c);
    swapped.clear();
    if (maybe_structure) {
      const std::uint64_t now = signature_of(d);
      if (seen != &d || now != signature) {
        seen = nullptr;
        rebuild(d);
        seen = &d;
        signature = now;
        everything = true;
        stats.rebuilt = true;
      }
      maybe_structure = false;
    }
    if (!fresh_map) look_around(d);
    // Wires: those of changed nets, and of nets that were not in the graph with this driver.
    std::vector<Id> nets;
    if (all_wires) {
      wired.assign(driver.size(), kInvalidId);
    } else {
      unique_dirty();
      for (Id n : dirty) wired[idx(n)] = kInvalidId;
    }
    if (all_wires || stats.rebuilt) {
      for (Id n : order)
        if (wired[idx(n)] != driver[idx(n)]) nets.push_back(n);
    } else {
      for (Id n : dirty)
        if (level[idx(n)] >= 0) nets.push_back(n);
    }
    dirty.clear();
    everything = everything || all_wires || static_cast<double>(nets.size()) > o.incremental_share * static_cast<double>(order.size());
    stats.full = everything;
    stats.levels = levels();
    stats.groups = static_cast<std::size_t>(side[0].groups + side[1].groups);
    run(nets, [&](std::size_t, Id n) {
      net_rc(d, n);
      wired[idx(n)] = driver[idx(n)];
    });
    all_wires = false;
    if (everything) {
      full_side<false>(d);
      if (side[1].on) full_side<true>(d);
      stats.nets = order.size();
    } else {
      stats.nets = partial_side<false>(d, nets);
      if (side[1].on) partial_side<true>(d, nets);
    }
    everything = false;
  }

  float slack_at(const Side& s, Id pin, bool early) const {
    const auto k = static_cast<std::size_t>(s.groups) * 2;
    float w = kInf;
    for (std::size_t i = 0; i < k; ++i) {
      const float a = s.arrival[idx(pin) * k + i], n = s.need[idx(pin) * k + i];
      if (std::isfinite(a) && std::isfinite(n)) w = std::min(w, early ? a - n : n - a);
    }
    return w;
  }

  TimingPath path_to(const Design& d, std::int32_t end) const {
    const Side& s = side[0];
    const std::size_t k = static_cast<std::size_t>(s.groups) * 2;
    const Id pin = endpoints[idx(end)].pin;
    std::vector<float> need(k, kInf);
    constrain<false>(d, end, need.data());
    std::size_t at = 0;
    float slack = kInf;
    const float* ar = s.arrival.data() + idx(pin) * k;
    for (std::size_t i = 0; i < k; ++i)
      if (std::isfinite(ar[i]) && need[i] - ar[i] < slack) slack = need[i] - ar[i], at = i;
    TimingPath path;
    double shift = 0.0;  // from the times of the group to those of the clock edge that starts the path
    const auto from_edge = [&](const std::vector<Start>& v, float when) {
      for (const Start& x : v)
        if (s.group[idx(x.cls)] == static_cast<int>(at / 2) && std::abs(s.offset[idx(x.cls)] + x.delay[0] - when) < 0.01f) {
          const int c = starts[idx(x.cls)].clock;
          return static_cast<double>(s.offset[idx(x.cls)]) - (c >= 0 ? sdc.clocks[idx(c)].latency[0] : 0.0);
        }
      return 0.0;
    };
    path.slack = slack;
    path.required = need[at];
    const std::size_t g = at / 2;
    std::size_t e = at % 2;
    Id p = pin;
    const auto add = [&](Id q) {
      path.points.push_back({q, e == 1, static_cast<double>(s.arrival[idx(q) * k + g * 2 + e]), static_cast<double>(s.slew[idx(q) * 2 + e])});
    };
    for (std::size_t steps = 0; steps <= levels(); ++steps) {
      add(p);
      const Id net = net_of(d, p), drv = driver[idx(net)];
      if (drv != p) add(drv);
      const Id cell = d.pins()[idx(drv)].cell;
      if (cell == kInvalidId) {
        std::vector<Start> v;
        if (role[idx(drv)] >= 0)
          for (const auto& [x, edges] : inputs[idx(role[idx(drv)])].starts)
            if (edges[e]) v.push_back(x);
        shift = from_edge(v, s.arrival[idx(drv) * k + g * 2 + e]);
        break;
      }
      const auto l = static_cast<std::size_t>(cell_lib[idx(cell)]);
      const std::uint16_t q = lib_pin[idx(drv)];
      const float want = s.arrival[idx(drv) * k + g * 2 + e];
      Id next = kInvalidId, clock = kInvalidId;
      std::size_t next_e = 0;
      for (std::uint32_t i = info[l].arcs_to[q]; i < info[l].arcs_to[q + 1u] && next == kInvalidId; ++i) {
        const TimingArc& a = lib->cells[l].arcs[i];
        const Id from = pin_of[pin_base[idx(cell)] + a.from];
        if (from == kInvalidId || a.out_rise != (e == 1) || is_off(idx(cell), i)) continue;
        if (a.clocked) {
          if (role[idx(from)] <= -2) clock = from;
        } else if (live(d, from, level[idx(net)]) && s.slew[idx(from) * 2 + a.in_rise] >= 0 &&
                   s.arrival[idx(from) * k + g * 2 + a.in_rise] + s.arc_delay[arc_base[idx(cell)] + i] == want) {
          next = from;
          next_e = a.in_rise;
        }
      }
      if (next == kInvalidId) {
        if (clock != kInvalidId) {
          // The clock edge itself: at the latency.
          const auto t = static_cast<std::size_t>(-2 - role[idx(clock)]);
          double when = -kInf;
          for (std::uint32_t i = info[l].arcs_to[q]; i < info[l].arcs_to[q + 1u]; ++i) {
            const TimingArc& a = lib->cells[l].arcs[i];
            if (a.clocked && a.out_rise == (e == 1) && pin_of[pin_base[idx(cell)] + a.from] == clock) {
              when = static_cast<double>(want) - static_cast<double>(s.arc_delay[arc_base[idx(cell)] + i]);
              e = a.in_rise;
              break;
            }
          }
          path.points.push_back({clock, e == 1, when, static_cast<double>(template_slew[t])});
          shift = from_edge(clock_starts[t * 2 + e], static_cast<float>(when));
        }
        break;
      }
      p = next;
      e = next_e;
    }
    for (auto& x : path.points) x.arrival -= shift;
    path.required -= shift;
    std::reverse(path.points.begin(), path.points.end());
    return path;
  }
};

// ----------------------------------------------------------------------------------

GraphSta::GraphSta(const TimingOptions& o) : st_(std::make_unique<State>()) {
  if (o.liberty.empty()) throw std::runtime_error("timing engine graph: no Liberty files, set sta.user.liberty");
  if (o.sdc.empty()) throw std::runtime_error("timing engine graph: no constraints, set sta.user.sdc");
  st_->o = o;
  st_->lib = read_liberty_files(o.liberty);
  st_->prepare_library();
}

GraphSta::GraphSta(const TimingOptions& o, std::shared_ptr<const TimingLibrary> lib, std::string sdc_text) : st_(std::make_unique<State>()) {
  st_->o = o;
  st_->lib = std::move(lib);
  st_->sdc_text = std::move(sdc_text);
  st_->sdc_is_text = true;
  st_->prepare_library();
}

GraphSta::~GraphSta() { detach(); }

void GraphSta::update(const Design& design) { st_->update(design); }

const TimingModel* GraphSta::model() const { return st_->seen && !st_->everything ? &st_->answers : nullptr; }

double GraphSta::net_slack(Id net, bool hold) const {
  if (net < 0 || idx(net) >= st_->level.size() || st_->level[idx(net)] < 0) return std::numeric_limits<double>::infinity();
  return st_->slack_at(st_->side[hold ? 1 : 0], st_->driver[idx(net)], hold);
}

double GraphSta::net_criticality(Id net) const {
  const double worst = st_->sum[0].wns;
  if (worst >= 0.0) return 0.0;
  const double s = net_slack(net);
  return s < 0.0 ? std::min(s / worst, 1.0) : 0.0;
}

TimingSummary GraphSta::summary(bool hold) const { return st_->sum[hold ? 1 : 0]; }

double GraphSta::pin_slack(Id pin, bool hold) const {
  const Side& s = st_->side[hold ? 1 : 0];
  if (pin < 0 || idx(pin) * 2 >= s.slew.size()) return std::numeric_limits<double>::infinity();
  return st_->slack_at(s, pin, hold);
}

std::vector<TimingPath> GraphSta::worst_paths(const Design& design, std::size_t count) const {
  const std::vector<float>& v = st_->side[0].slack;
  std::vector<std::int32_t> ends;
  for (std::size_t i = 0; i < v.size(); ++i)
    if (std::isfinite(v[i])) ends.push_back(static_cast<std::int32_t>(i));
  count = std::min(count, ends.size());
  std::partial_sort(ends.begin(), ends.begin() + static_cast<std::ptrdiff_t>(count), ends.end(),
                    [&](std::int32_t a, std::int32_t b) { return std::pair(v[idx(a)], a) < std::pair(v[idx(b)], b); });
  std::vector<TimingPath> out;
  for (std::size_t i = 0; i < count; ++i) out.push_back(st_->path_to(design, ends[i]));
  return out;
}

void GraphSta::set_wires(const WireSource* wires) {
  if (!wires && !st_->wires) return;
  st_->wires = wires;
  st_->fresh_map = false;
  st_->everything = st_->all_wires = true;
  st_->dirty.clear();
  if (wires && st_->seen) st_->name_layers(*st_->seen);
}

void GraphSta::attach(Design& design) {
  detach();
  st_->attached = &design;
  st_->everything = st_->all_wires = st_->maybe_structure = true;
  st_->dirty.clear();
  design.subscribe(st_.get());
}

void GraphSta::detach() {
  if (st_->attached) st_->attached->unsubscribe(st_.get());
  st_->attached = nullptr;
}

std::string GraphSta::description() const {
  std::string clocks;
  for (const SdcClock& c : st_->sdc.clocks)
    if (!c.sources.empty()) clocks += std::format("{}{} {:g} ps", clocks.empty() ? "" : ", ", c.name, c.period);
  return std::format("clock {}; Liberty cells, {} wires{}, ideal clocks", clocks.empty() ? "none" : clocks,
                     st_->wires && st_->o.routed_wires ? "routed" : "estimated", st_->cap_map ? " with coupling by congestion" : "");
}

std::size_t GraphSta::memory_bytes() const {
  const State& s = *st_;
  return bytes(s.cell_lib) + bytes(s.pin_base) + bytes(s.arc_base) + bytes(s.pin_of) + bytes(s.lib_pin) + bytes(s.role) + bytes(s.driver) +
         bytes(s.level) + bytes(s.order) + bytes(s.net_tags) + bytes(s.fixed_net) + bytes(s.cell_off) + bytes(s.endpoints) + bytes(s.mark) +
         s.side[0].memory() + s.side[1].memory() + s.lib->memory_bytes() + (s.cap_map ? s.cap_map->memory_bytes() : 0);
}

double GraphSta::pin_slew(Id pin, bool rise) const {
  const auto& v = st_->side[0].slew;
  const std::size_t i = idx(pin) * 2 + rise;
  return i < v.size() && v[i] >= 0 ? v[i] : std::numeric_limits<double>::quiet_NaN();
}

double GraphSta::pin_arrival(Id pin, bool rise) const {
  const Side& s = st_->side[0];
  const auto k = static_cast<std::size_t>(s.groups) * 2;
  float a = -kInf;
  for (std::size_t g = rise; g < k && (idx(pin) + 1) * k <= s.arrival.size(); g += 2) a = std::max(a, s.arrival[idx(pin) * k + g]);
  return std::isfinite(a) ? a : std::numeric_limits<double>::quiet_NaN();
}

const Sdc& GraphSta::constraints() const { return st_->sdc; }
GraphSta::UpdateStats GraphSta::last_update() const { return st_->stats; }

}  // namespace hermes
