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
// Global, for all these nets in one place. All other nets need no memory.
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

/// The wires of nets with their status, 12 + 1 bytes each and 24 bytes per
/// net. Never changes once it is made, so any thread can read it.
class StoredWires {
 public:
  struct Net {
    std::uint64_t place = 0;  ///< For its owner: the pins that the wires were made for.
    std::uint32_t wire = 0, via = 0;  ///< Its first ones; they end where those of the next net begin.
    Id net = kInvalidId;
  };
  static_assert(sizeof(Net) == 24);

  /// `from`: what the coordinates count from.
  StoredWires(Point from, const LayerDirections& vertical) : from_(from), vertical_(vertical) {}

  // --- Making one: nets in ascending order --------------------------------------
  void begin_net(Id net, std::uint64_t place) { nets_.push_back({place, static_cast<std::uint32_t>(wires_.size()), static_cast<std::uint32_t>(vias_.size()), net}); }
  void add(const WireShape& w, WireStatus s) {
    pack_wire(w, vertical_, [&](const PackedWire& p) {
      wires_.push_back(p);
      wire_status_.push_back(s);
    });
  }
  void add(const ViaStack& v, WireStatus s) {
    vias_.push_back(v);
    via_status_.push_back(s);
  }
  /// Net i of another one; `only_kept`: without the wires that are not kept.
  void add_net(const StoredWires& o, std::size_t i, bool only_kept);
  /// Those of `old` that `take` wants (0: no, 1: only what is kept, 2: all),
  /// and all of `parts`, whose nets replace those of `old`. `parts`: in
  /// ascending order, one after the other; each is emptied once it is copied.
  /// Null if nothing is left.
  static std::shared_ptr<const StoredWires> merge(const StoredWires* old, const std::function<int(Id)>& take, std::span<StoredWires> parts);

  // --- Reading --------------------------------------------------------------------
  Point from() const { return from_; }
  const LayerDirections& vertical() const { return vertical_; }
  std::span<const Net> nets() const { return nets_; }
  bool empty() const { return nets_.empty(); }
  static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
  /// Position in nets(); kNone: not here.
  std::size_t find(Id net) const {
    const auto it = std::lower_bound(nets_.begin(), nets_.end(), net, [](const Net& a, Id b) { return a.net < b; });
    return it != nets_.end() && it->net == net ? static_cast<std::size_t>(it - nets_.begin()) : kNone;
  }
  /// f(wire, status) and g(vias, status) of the net at position i.
  template <class F, class G>
  void each(std::size_t i, F&& f, G&& g) const {
    const auto [w0, w1] = wire_span(i);
    const WireRange r(std::span(wires_).subspan(w0, w1 - w0), vertical_);
    for (auto it = r.begin(); it != r.end(); ++it) f(*it, wire_status_[static_cast<std::size_t>(it.piece() - wires_.data())]);
    const auto [v0, v1] = via_span(i);
    for (std::size_t v = v0; v < v1; ++v) g(vias_[v], via_status_[v]);
  }
  /// Status of wire k (via k) of a net, counted as RouteShapes counts them.
  WireStatus of_wire(Id net, std::size_t k) const;
  WireStatus of_via(Id net, std::size_t k) const;
  /// How many shapes of a net have each status, of those that are here.
  std::vector<std::size_t> count(Id net) const;
  std::size_t memory_bytes() const {
    return nets_.capacity() * sizeof(Net) + wires_.capacity() * (sizeof(PackedWire) + 1) + vias_.capacity() * (sizeof(ViaStack) + 1);
  }

 private:
  std::pair<std::size_t, std::size_t> wire_span(std::size_t i) const { return {nets_[i].wire, i + 1 < nets_.size() ? nets_[i + 1].wire : wires_.size()}; }
  std::pair<std::size_t, std::size_t> via_span(std::size_t i) const { return {nets_[i].via, i + 1 < nets_.size() ? nets_[i + 1].via : vias_.size()}; }

  Point from_;
  LayerDirections vertical_;
  std::vector<Net> nets_;
  std::vector<PackedWire> wires_;
  std::vector<ViaStack> vias_;
  std::vector<WireStatus> wire_status_, via_status_;  // only the low bits are used
};

}  // namespace hermes
