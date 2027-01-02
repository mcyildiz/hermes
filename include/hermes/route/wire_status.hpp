#pragma once

// The status of wires: which step made them, and whether later steps may
// change them.
//
// Every wire and every via stack has its own status. What a router makes gets
// the router's status (Global from the global router). A wire with a status
// that is kept (wire_kept()) stays exactly where it is: no router changes it,
// all count the tracks it takes, steps that drop the routes (placement, a full
// route) leave it, and deleting it takes an explicit option. The router joins
// the rest of the net to it. If a cell moves, such wires do not follow; the
// router leads new ones from them to the pin.
//
// StoredWires holds the wires of the nets that have any other status than
// Global, for all these nets in one place. All other nets need no memory. It
// is also what the readers and writers of DEF and .hdb files give and take:
// there it may have Global wires of any net, too.
//
// A new status: a value, and a line in wire_statuses(). Everything else asks
// wire_kept() or goes through that table.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "hermes/core/types.hpp"
#include "hermes/route/packed_wire.hpp"

namespace hermes {

enum class WireStatus : std::uint8_t {
  Global,    ///< By the global router.
  Detailed,  ///< By a detailed router.
  Fixed,     ///< Stays as it is.
};

struct WireStatusInfo {
  WireStatus status;
  std::string_view name, help;
  bool kept;  ///< No step changes these wires.
};
/// All, in the order of the values.
std::span<const WireStatusInfo> wire_statuses();
inline const WireStatusInfo& wire_status_info(WireStatus s) { return wire_statuses()[static_cast<std::size_t>(s)]; }
inline std::string_view wire_status_name(WireStatus s) { return wire_status_info(s).name; }
inline bool wire_kept(WireStatus s) { return wire_status_info(s).kept; }
std::optional<WireStatus> parse_wire_status(std::string_view name);

/// How a wire differs from a plain one of its net. Few wires do.
struct WireForm {
  static constexpr std::int32_t kHalfWidth = -1;
  static constexpr Id kNetRule = -2;
  /// Metal beyond its lower (left) and upper (right) end, DBU. kHalfWidth: half its width, as usual.
  std::int32_t beyond_lo = kHalfWidth, beyond_hi = kHalfWidth;
  /// Its width is that of this rule (Design::route_rules()), of none at all
  /// (kInvalidId), or as usual that of the net's rule.
  Id rule = kNetRule;
  bool operator==(const WireForm&) const = default;
};

/// A rectangle of metal at a point of a net's wires (DEF RECT), such as what
/// makes the metal of a short wire as large as the rules want it.
struct WirePatch {
  std::int32_t x = 0, y = 0;                      ///< The point, counted as wires are.
  std::int32_t xlo = 0, ylo = 0, xhi = 0, yhi = 0;  ///< From the point.
  std::uint8_t layer = 0;
  WireStatus status = WireStatus::Global;
  bool operator==(const WirePatch&) const = default;
};
static_assert(sizeof(WirePatch) == 28);

/// The wires of nets with their status, 12 + 1 bytes each and 24 bytes per
/// net. Never changes once it is made, so any thread can read it.
class StoredWires {
 public:
  struct Net {
    std::uint64_t place = 0;  ///< For its owner: the pins that the wires were made for.
    std::uint32_t wire = 0, via = 0, patch = 0;  ///< Its first ones; they end where those of the next net begin.
    Id net = kInvalidId;
  };
  static_assert(sizeof(Net) == 24);
  /// The form of a wire that does not fit into its mark.
  struct Odd {
    std::uint32_t wire;  ///< Its (first) place in Data::wires.
    WireForm form;
  };
  static_assert(sizeof(Odd) == 16);
  /// Status, and how far the metal goes beyond each end: half the width,
  /// not at all, or see Data::odd.
  struct Mark {
    enum End : std::uint8_t { Half, Flush, Other };
    std::uint8_t status : 4 = 0;
    std::uint8_t lo : 2 = Half;
    std::uint8_t hi : 2 = Half;
    WireStatus get() const { return static_cast<WireStatus>(status); }
  };
  static_assert(sizeof(Mark) == 1);
  /// Its columns, as files have them.
  struct Data {
    Point from;                 ///< What the coordinates count from.
    LayerDirections vertical;
    std::vector<Net> nets;      ///< Ascending.
    std::vector<PackedWire> wires;
    std::vector<Mark> wire_marks;
    std::vector<ViaStack> vias;
    std::vector<WireStatus> via_status;
    std::vector<WirePatch> patches;
    std::vector<Odd> odd;       ///< Ascending.
  };

  /// `from`: what the coordinates count from.
  StoredWires(Point from, const LayerDirections& vertical) { d_.from = from, d_.vertical = vertical; }
  /// Throws std::invalid_argument if the columns do not fit together, or a net
  /// or layer is not one of so many.
  StoredWires(Data d, std::size_t num_nets, std::size_t num_layers);
  const Data& data() const { return d_; }

  // --- Making one: nets in ascending order --------------------------------------
  void begin_net(Id net, std::uint64_t place) {
    d_.nets.push_back({place, static_cast<std::uint32_t>(d_.wires.size()), static_cast<std::uint32_t>(d_.vias.size()), static_cast<std::uint32_t>(d_.patches.size()), net});
  }
  void add(WireShape w, WireStatus s, const WireForm& f = {}) {
    const auto end = [](std::int32_t e) { return e == WireForm::kHalfWidth ? Mark::Half : e == 0 ? Mark::Flush : Mark::Other; };
    Mark m;
    m.status = static_cast<std::uint8_t>(s) & 15u;
    m.lo = end(f.beyond_lo);
    m.hi = end(f.beyond_hi);
    w.own_rule = f.rule != WireForm::kNetRule;
    if (is_odd(m, w.own_rule)) d_.odd.push_back({static_cast<std::uint32_t>(d_.wires.size()), f});
    pack_wire(w, d_.vertical, [&](const PackedWire& p) {
      d_.wires.push_back(p);
      d_.wire_marks.push_back(m);
    });
  }
  void add(const ViaStack& v, WireStatus s) {
    d_.vias.push_back(v);
    d_.via_status.push_back(s);
  }
  void add(const WirePatch& p) { d_.patches.push_back(p); }
  /// Of the net begun last: is there anything?
  bool net_empty() const {
    const Net& n = d_.nets.back();
    return n.wire == d_.wires.size() && n.via == d_.vias.size() && n.patch == d_.patches.size();
  }
  void drop_net() { d_.nets.pop_back(); }
  void set_via_type(std::size_t via, std::int32_t type) {
    ViaStack& v = d_.vias[via];
    v = ViaStack(v.x, v.y, static_cast<int>(v.lo), static_cast<int>(v.hi), type);
  }
  /// Position i of nets().
  void set_place(std::size_t i, std::uint64_t place) { d_.nets[i].place = place; }
  void set_net(std::size_t i, Id net) { d_.nets[i].net = net; }
  /// Net i of another one; `only_kept`: without the wires that are not kept.
  void add_net(const StoredWires& o, std::size_t i, bool only_kept) { add_net(o, i, only_kept ? wire_kept : nullptr); }
  /// Only those whose status `want` takes; null: all.
  void add_net(const StoredWires& o, std::size_t i, bool (*want)(WireStatus));
  /// Those that are not Global.
  StoredWires without_global() const;
  /// Those of `old` that `take` wants (0: no, 1: only what is kept, 2: all),
  /// and all of `parts`, whose nets replace those of `old`. `parts`: in
  /// ascending order, one after the other; each is emptied once it is copied.
  /// Null if nothing is left.
  static std::shared_ptr<const StoredWires> merge(const StoredWires* old, const std::function<int(Id)>& take, std::span<StoredWires> parts);
  /// All of `parts`, one after the other, in parallel; `first_net` is added to
  /// the nets of each. Each is emptied once it is copied.
  static StoredWires join(std::span<StoredWires> parts, std::span<const Id> first_net);

  // --- Reading --------------------------------------------------------------------
  Point from() const { return d_.from; }
  const LayerDirections& vertical() const { return d_.vertical; }
  std::span<const Net> nets() const { return d_.nets; }
  bool empty() const { return d_.nets.empty(); }
  static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
  /// Position in nets(); kNone: not here.
  std::size_t find(Id net) const {
    const auto it = std::lower_bound(d_.nets.begin(), d_.nets.end(), net, [](const Net& a, Id b) { return a.net < b; });
    return it != d_.nets.end() && it->net == net ? static_cast<std::size_t>(it - d_.nets.begin()) : kNone;
  }
  /// f(wire, status) or f(wire, status, form), and g(vias, status), of the net at position i.
  template <class F, class G>
  void each(std::size_t i, F&& f, G&& g) const {
    const auto [w0, w1] = span(i, &Net::wire, d_.wires.size());
    const WireRange r{std::span(d_.wires).subspan(w0, w1 - w0), d_.vertical};
    for (auto it = r.begin(); it != r.end(); ++it) {
      const auto k = static_cast<std::size_t>(it.piece() - d_.wires.data());
      if constexpr (std::is_invocable_v<F&, const WireShape&, WireStatus, const WireForm&>) f(*it, d_.wire_marks[k].get(), form(k));
      else f(*it, d_.wire_marks[k].get());
    }
    const auto [v0, v1] = span(i, &Net::via, d_.vias.size());
    for (std::size_t v = v0; v < v1; ++v) g(d_.vias[v], d_.via_status[v]);
  }
  bool has_patches() const { return !d_.patches.empty(); }
  std::span<const WirePatch> patches(std::size_t i) const {
    const auto [p0, p1] = span(i, &Net::patch, d_.patches.size());
    return std::span(d_.patches).subspan(p0, p1 - p0);
  }
  /// f(status) is true for each wire, via and patch of the net at position i.
  template <class F>
  bool all_of(std::size_t i, F&& f) const {
    const auto [w0, w1] = span(i, &Net::wire, d_.wires.size());
    for (std::size_t k = w0; k < w1; ++k)
      if (!f(d_.wire_marks[k].get())) return false;
    const auto [v0, v1] = span(i, &Net::via, d_.vias.size());
    for (std::size_t k = v0; k < v1; ++k)
      if (!f(d_.via_status[k])) return false;
    for (const WirePatch& p : patches(i))
      if (!f(p.status)) return false;
    return true;
  }
  bool has(std::size_t i, WireStatus s) const {
    return !all_of(i, [s](WireStatus q) { return q != s; });
  }
  /// Status of wire k (via k) of a net, counted as RouteShapes counts them.
  WireStatus of_wire(Id net, std::size_t k) const;
  WireStatus of_via(Id net, std::size_t k) const;
  /// How many shapes of a net have each status, of those that are here.
  std::vector<std::size_t> count(Id net) const;
  /// Of all nets: wires, vias and patches by status, and nets with any of it.
  /// By status; vias: one per cut layer.
  struct Totals {
    std::vector<std::size_t> wires, vias, patches, nets;
  };
  Totals totals() const;
  /// The same nets with the same wires, vias and patches, in any order within
  /// a net. `type_here`: the via type here that is type t of `o`, if they have
  /// different tables (match_via_types()).
  bool same_wires(const StoredWires& o, std::span<const std::int32_t> type_here = {}) const;
  std::size_t memory_bytes() const;

 private:
  static bool is_odd(Mark m, bool own_rule) { return own_rule || m.lo == Mark::Other || m.hi == Mark::Other; }
  /// Of the wire whose first piece is at k.
  WireForm form(std::size_t k) const {
    const Mark m = d_.wire_marks[k];
    if (is_odd(m, d_.wires[k].own_rule != 0))
      if (const auto it = std::lower_bound(d_.odd.begin(), d_.odd.end(), k, [](const Odd& o, std::size_t w) { return o.wire < w; }); it != d_.odd.end() && it->wire == k) return it->form;
    return {m.lo == Mark::Half ? WireForm::kHalfWidth : 0, m.hi == Mark::Half ? WireForm::kHalfWidth : 0, WireForm::kNetRule};
  }
  std::pair<std::size_t, std::size_t> span(std::size_t i, std::uint32_t Net::*first, std::size_t end) const {
    return {d_.nets[i].*first, i + 1 < d_.nets.size() ? d_.nets[i + 1].*first : end};
  }
  void shrink();

  Data d_;
};

}  // namespace hermes
