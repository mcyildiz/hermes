#pragma once

// The status of wires: which step made them, and whether later steps may
// change them.
//
// The wires and vias of a net have one status together. Wires that a router
// makes or changes get its own status (Global from the global router). Wires
// with a status that is kept (wire_kept()) stay exactly where they are: no
// router changes them, all count the tracks they take, steps that drop the
// routes (placement, a full route) leave them, and deleting them takes an
// explicit option. If a cell with a pin of such a net moves, its wires do not
// follow.
//
// A new status: a value, and a line in wire_statuses(). Everything else asks
// wire_kept() or goes through that table.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "hermes/core/types.hpp"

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

/// Status by net, as a copy that any thread can read (GlobalRouter::statuses()).
/// For nets with wires: it does not know which have some.
class WireStatuses {
 public:
  explicit WireStatuses(std::vector<WireStatus> of) : of_(std::move(of)) {}
  WireStatus of(Id net) const {
    const auto i = static_cast<std::size_t>(net);
    return i < of_.size() ? of_[i] : WireStatus::Global;
  }

 private:
  std::vector<WireStatus> of_;
};

}  // namespace hermes
