#include "hermes/route/wire_status.hpp"

#include <array>

namespace hermes {

namespace {
constexpr std::array<WireStatusInfo, 3> kStatuses{{
    {WireStatus::Global, "global", "made by the global router, which may change them", false},
    {WireStatus::Detailed, "detailed", "made by a detailed router; the global router may replace them", false},
    {WireStatus::Fixed, "fixed", "stay as they are", true},
}};
constexpr bool in_order() {
  for (std::size_t i = 0; i < kStatuses.size(); ++i)
    if (static_cast<std::size_t>(kStatuses[i].status) != i) return false;
  return true;
}
static_assert(in_order());
}  // namespace

std::span<const WireStatusInfo> wire_statuses() { return kStatuses; }

std::optional<WireStatus> parse_wire_status(std::string_view name) {
  for (const WireStatusInfo& s : kStatuses)
    if (s.name == name) return s.status;
  return std::nullopt;
}

}  // namespace hermes
