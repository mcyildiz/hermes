#include "hermes/route/wire_status.hpp"

#include <array>
#include <limits>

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

void StoredWires::add_net(const StoredWires& o, std::size_t i, bool only_kept) {
  begin_net(o.nets_[i].net, o.nets_[i].place);
  const auto copy = [&](const auto& from, const auto& status, std::pair<std::size_t, std::size_t> r, auto& to, auto& to_status) {
    for (std::size_t k = r.first; k < r.second; ++k)
      if (!only_kept || wire_kept(status[k])) to.push_back(from[k]), to_status.push_back(status[k]);
  };
  copy(o.wires_, o.wire_status_, o.wire_span(i), wires_, wire_status_);
  copy(o.vias_, o.via_status_, o.via_span(i), vias_, via_status_);
}

std::shared_ptr<const StoredWires> StoredWires::merge(const StoredWires* old, const std::function<int(Id)>& take, std::span<StoredWires> parts) {
  std::size_t nets = old ? old->nets_.size() : 0, wires = old ? old->wires_.size() : 0, vias = old ? old->vias_.size() : 0;
  for (const StoredWires& p : parts) {
    nets += p.nets_.size(), wires += p.wires_.size(), vias += p.vias_.size();
  }
  if (nets == 0) return nullptr;
  auto out = std::make_shared<StoredWires>(old ? old->from_ : parts[0].from_, old ? old->vertical_ : parts[0].vertical_);
  out->nets_.reserve(nets);
  out->wires_.reserve(wires), out->wire_status_.reserve(wires);
  out->vias_.reserve(vias), out->via_status_.reserve(vias);
  std::size_t a = 0;
  const auto older = [&](Id before) {
    for (; old && a < old->nets_.size() && old->nets_[a].net < before; ++a)
      if (const int t = take(old->nets_[a].net)) out->add_net(*old, a, t == 1);
  };
  for (StoredWires& p : parts) {
    for (std::size_t i = 0; i < p.nets_.size(); ++i) {
      older(p.nets_[i].net);
      if (old && a < old->nets_.size() && old->nets_[a].net == p.nets_[i].net) ++a;
      out->add_net(p, i, false);
    }
    p = StoredWires(p.from_, p.vertical_);  // gives its memory back: there are never two copies of all
  }
  older(std::numeric_limits<Id>::max());
  if (out->nets_.empty()) return nullptr;
  if (out->wires_.size() < wires / 2) {  // most of it is gone
    out->nets_.shrink_to_fit();
    out->wires_.shrink_to_fit(), out->wire_status_.shrink_to_fit();
    out->vias_.shrink_to_fit(), out->via_status_.shrink_to_fit();
  }
  return out;
}

WireStatus StoredWires::of_wire(Id net, std::size_t k) const {
  const std::size_t i = find(net);
  if (i == kNone) return WireStatus::Global;
  for (auto [w, end] = wire_span(i); w < end; ++w) {
    if (k == 0) return wire_status_[w];
    k -= wires_[w].length != PackedWire::kMaxLength;
  }
  return WireStatus::Global;
}

WireStatus StoredWires::of_via(Id net, std::size_t k) const {
  const std::size_t i = find(net);
  if (i == kNone) return WireStatus::Global;
  const auto [v, end] = via_span(i);
  return v + k < end ? via_status_[v + k] : WireStatus::Global;
}

std::vector<std::size_t> StoredWires::count(Id net) const {
  std::vector<std::size_t> n(kStatuses.size(), 0);
  if (const std::size_t i = find(net); i != kNone)
    each(i, [&](const WireShape&, WireStatus s) { ++n[static_cast<std::size_t>(s)]; }, [&](const ViaStack&, WireStatus s) { ++n[static_cast<std::size_t>(s)]; });
  return n;
}

}  // namespace hermes
