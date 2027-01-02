#include "hermes/route/wire_status.hpp"

#include <array>
#include <limits>
#include <stdexcept>
#include <string>

#include "hermes/par/parallel.hpp"

namespace hermes {

namespace {
constexpr std::array<WireStatusInfo, 3> kStatuses{{
    {WireStatus::Global, "global", "made by the global router, which may change them", false},
    {WireStatus::Detailed, "detailed", "made by a detailed router; global routing leaves them while they connect their net (gr.user.keep_detailed), placement drops them", false},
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

void StoredWires::add_net(const StoredWires& o, std::size_t i, bool (*want)(WireStatus)) {
  begin_net(o.d_.nets[i].net, o.d_.nets[i].place);
  const auto [w0, w1] = o.span(i, &Net::wire, o.d_.wires.size());
  for (std::size_t k = w0; k < w1; ++k) {
    const Mark m = o.d_.wire_marks[k];
    if (want && !want(m.get())) continue;
    // Only the first piece of a wire is in the list.
    if (is_odd(m, o.d_.wires[k].own_rule != 0) && (k == w0 || o.d_.wires[k - 1].length != PackedWire::kMaxLength)) d_.odd.push_back({static_cast<std::uint32_t>(d_.wires.size()), o.form(k)});
    d_.wires.push_back(o.d_.wires[k]);
    d_.wire_marks.push_back(m);
  }
  const auto [v0, v1] = o.span(i, &Net::via, o.d_.vias.size());
  for (std::size_t k = v0; k < v1; ++k)
    if (!want || want(o.d_.via_status[k])) add(o.d_.vias[k], o.d_.via_status[k]);
  for (const WirePatch& p : o.patches(i))
    if (!want || want(p.status)) d_.patches.push_back(p);
}

StoredWires StoredWires::without_global() const {
  StoredWires out(from(), vertical());
  for (std::size_t i = 0; i < d_.nets.size(); ++i) {
    out.add_net(*this, i, [](WireStatus s) { return s != WireStatus::Global; });
    if (out.net_empty()) out.drop_net();
  }
  return out;
}

void StoredWires::shrink() {
  d_.nets.shrink_to_fit();
  d_.wires.shrink_to_fit(), d_.wire_marks.shrink_to_fit();
  d_.vias.shrink_to_fit(), d_.via_status.shrink_to_fit();
  d_.patches.shrink_to_fit(), d_.odd.shrink_to_fit();
}

std::shared_ptr<const StoredWires> StoredWires::merge(const StoredWires* old, const std::function<int(Id)>& take, std::span<StoredWires> parts) {
  std::size_t nets = 0, wires = 0, vias = 0, patches = 0;
  const auto count = [&](const StoredWires& p) { nets += p.d_.nets.size(), wires += p.d_.wires.size(), vias += p.d_.vias.size(), patches += p.d_.patches.size(); };
  if (old) count(*old);
  for (const StoredWires& p : parts) count(p);
  if (nets == 0) return nullptr;
  auto out = std::make_shared<StoredWires>(old ? old->from() : parts[0].from(), old ? old->vertical() : parts[0].vertical());
  out->d_.nets.reserve(nets);
  out->d_.wires.reserve(wires), out->d_.wire_marks.reserve(wires);
  out->d_.vias.reserve(vias), out->d_.via_status.reserve(vias);
  out->d_.patches.reserve(patches);
  std::size_t a = 0;
  const auto older = [&](Id before) {
    for (; old && a < old->d_.nets.size() && old->d_.nets[a].net < before; ++a)
      if (const int t = take(old->d_.nets[a].net)) out->add_net(*old, a, t == 1);
  };
  for (StoredWires& p : parts) {
    for (std::size_t i = 0; i < p.d_.nets.size(); ++i) {
      older(p.d_.nets[i].net);
      if (old && a < old->d_.nets.size() && old->d_.nets[a].net == p.d_.nets[i].net) ++a;
      out->add_net(p, i, false);
    }
    p = StoredWires(p.from(), p.vertical());  // gives its memory back: there are never two copies of all
  }
  older(std::numeric_limits<Id>::max());
  if (out->d_.nets.empty()) return nullptr;
  if (out->d_.wires.size() < wires / 2) out->shrink();  // most of it is gone
  return out;
}

StoredWires StoredWires::join(std::span<StoredWires> parts, std::span<const Id> first_net) {
  if (parts.empty()) return StoredWires({}, {});
  StoredWires out(parts[0].from(), parts[0].vertical());
  struct At {
    std::size_t net = 0, wire = 0, via = 0, patch = 0, odd = 0;
  };
  std::vector<At> at(parts.size() + 1);
  for (std::size_t k = 0; k < parts.size(); ++k) {
    const Data& p = parts[k].d_;
    at[k + 1] = {at[k].net + p.nets.size(), at[k].wire + p.wires.size(), at[k].via + p.vias.size(), at[k].patch + p.patches.size(), at[k].odd + p.odd.size()};
  }
  const At& all = at.back();
  if (std::max({all.wire, all.via, all.patch}) > std::numeric_limits<std::uint32_t>::max()) throw std::length_error("too many wires or vias for one design");
  out.d_.nets.resize(all.net);
  out.d_.wires.resize(all.wire), out.d_.wire_marks.resize(all.wire);
  out.d_.vias.resize(all.via), out.d_.via_status.resize(all.via);
  out.d_.patches.resize(all.patch), out.d_.odd.resize(all.odd);
  par::parallel_for_each(0, parts.size(), [&](std::size_t k) {
    Data& p = parts[k].d_;
    const At& a = at[k];
    const auto put = [](const auto& from, auto& to, std::size_t first) { std::copy(from.begin(), from.end(), to.begin() + static_cast<std::ptrdiff_t>(first)); };
    for (Net& n : p.nets) {
      n.net += first_net[k];
      n.wire += static_cast<std::uint32_t>(a.wire), n.via += static_cast<std::uint32_t>(a.via), n.patch += static_cast<std::uint32_t>(a.patch);
    }
    for (Odd& o : p.odd) o.wire += static_cast<std::uint32_t>(a.wire);
    put(p.nets, out.d_.nets, a.net);
    put(p.wires, out.d_.wires, a.wire), put(p.wire_marks, out.d_.wire_marks, a.wire);
    put(p.vias, out.d_.vias, a.via), put(p.via_status, out.d_.via_status, a.via);
    put(p.patches, out.d_.patches, a.patch), put(p.odd, out.d_.odd, a.odd);
    p = {};
  });
  return out;
}

StoredWires::StoredWires(Data d, std::size_t num_nets, std::size_t num_layers) : d_(std::move(d)) {
  const auto bad = [](const char* what) { throw std::invalid_argument(std::string("stored wires: ") + what); };
  if (d_.wires.size() != d_.wire_marks.size() || d_.vias.size() != d_.via_status.size()) bad("columns of different length");
  const auto known = [](std::size_t s) { return s < kStatuses.size(); };
  const bool nets_fit = par::parallel_reduce(
      0, d_.nets.size(), 1 << 14, true,
      [&](std::size_t lo, std::size_t hi) {
        for (std::size_t i = lo; i < hi; ++i) {
          const Net& n = d_.nets[i];
          if (n.net < 0 || static_cast<std::size_t>(n.net) >= num_nets || (i > 0 && d_.nets[i - 1].net >= n.net)) return false;
          const auto [w0, w1] = span(i, &Net::wire, d_.wires.size());
          const auto [v0, v1] = span(i, &Net::via, d_.vias.size());
          const auto [p0, p1] = span(i, &Net::patch, d_.patches.size());
          if (w0 > w1 || w1 > d_.wires.size() || v0 > v1 || v1 > d_.vias.size() || p0 > p1 || p1 > d_.patches.size()) return false;
          if (w1 > w0 && d_.wires[w1 - 1].length == PackedWire::kMaxLength) return false;  // goes on in the next net
        }
        return true;
      },
      [](bool a, bool b) { return a && b; });
  if (!nets_fit || (d_.nets.empty() ? !d_.wires.empty() || !d_.vias.empty() || !d_.patches.empty() : d_.nets[0].wire + d_.nets[0].via + d_.nets[0].patch != 0)) bad("net out of range or order");
  const auto all = [&](std::size_t n, auto&& ok) {
    return par::parallel_reduce(
        0, n, 1 << 16, true,
        [&](std::size_t lo, std::size_t hi) {
          for (std::size_t i = lo; i < hi; ++i)
            if (!ok(i)) return false;
          return true;
        },
        [](bool a, bool b) { return a && b; });
  };
  if (!all(d_.wires.size(), [&](std::size_t i) { return d_.wires[i].layer < num_layers && known(d_.wire_marks[i].status); })) bad("wire with an unknown layer or status");
  if (!all(d_.vias.size(), [&](std::size_t i) { return d_.vias[i].lo < d_.vias[i].hi && d_.vias[i].hi < num_layers && known(static_cast<std::size_t>(d_.via_status[i])); })) bad("via with an unknown layer or status");
  if (!all(d_.patches.size(), [&](std::size_t i) { return d_.patches[i].layer < num_layers && known(static_cast<std::size_t>(d_.patches[i].status)); })) bad("patch with an unknown layer or status");
  for (std::size_t i = 0; i < d_.odd.size(); ++i)
    if (d_.odd[i].wire >= d_.wires.size() || (i > 0 && d_.odd[i - 1].wire >= d_.odd[i].wire)) bad("wire forms out of order");
}

WireStatus StoredWires::of_wire(Id net, std::size_t k) const {
  const std::size_t i = find(net);
  if (i == kNone) return WireStatus::Global;
  for (auto [w, end] = span(i, &Net::wire, d_.wires.size()); w < end; ++w) {
    if (k == 0) return d_.wire_marks[w].get();
    k -= d_.wires[w].length != PackedWire::kMaxLength;
  }
  return WireStatus::Global;
}

WireStatus StoredWires::of_via(Id net, std::size_t k) const {
  const std::size_t i = find(net);
  if (i == kNone) return WireStatus::Global;
  const auto [v, end] = span(i, &Net::via, d_.vias.size());
  return v + k < end ? d_.via_status[v + k] : WireStatus::Global;
}

std::vector<std::size_t> StoredWires::count(Id net) const {
  std::vector<std::size_t> n(kStatuses.size(), 0);
  if (const std::size_t i = find(net); i != kNone)
    each(i, [&](const WireShape&, WireStatus s) { ++n[static_cast<std::size_t>(s)]; }, [&](const ViaStack&, WireStatus s) { ++n[static_cast<std::size_t>(s)]; });
  return n;
}

StoredWires::Totals StoredWires::totals() const {
  Totals zero;
  zero.wires.assign(kStatuses.size(), 0);
  zero.vias = zero.patches = zero.nets = zero.wires;
  return par::parallel_reduce(
      0, d_.nets.size(), 1024, zero,
      [&](std::size_t lo, std::size_t hi) {
        Totals t = zero;
        for (std::size_t i = lo; i < hi; ++i) {
          std::array<bool, kStatuses.size()> any{};
          const auto put = [&](std::vector<std::size_t>& to, WireStatus s, std::size_t k = 1) { to[static_cast<std::size_t>(s)] += k, any[static_cast<std::size_t>(s)] = true; };
          each(i, [&](const WireShape&, WireStatus s) { put(t.wires, s); }, [&](const ViaStack& q, WireStatus s) { put(t.vias, s, q.count()); });
          for (const WirePatch& p : patches(i)) put(t.patches, p.status);
          for (std::size_t s = 0; s < any.size(); ++s) t.nets[s] += any[s];
        }
        return t;
      },
      [](Totals a, const Totals& b) {
        for (std::size_t s = 0; s < a.wires.size(); ++s) a.wires[s] += b.wires[s], a.vias[s] += b.vias[s], a.patches[s] += b.patches[s], a.nets[s] += b.nets[s];
        return a;
      });
}

bool StoredWires::same_wires(const StoredWires& o, std::span<const std::int32_t> type_here) const {
  if (d_.nets.size() != o.d_.nets.size()) return false;
  // Everything about each shape of a net, sorted.
  using Row = std::array<std::int64_t, 11>;
  const auto rows = [&](const StoredWires& s, std::size_t i) {
    const auto type = [&](std::int32_t k) { return k < 0 || &s == this || static_cast<std::size_t>(k) >= type_here.size() ? k : type_here[static_cast<std::size_t>(k)]; };
    std::vector<Row> v;
    const std::int64_t x = s.d_.from.x, y = s.d_.from.y;
    s.each(
        i, [&](const WireShape& w, WireStatus st, const WireForm& f) { v.push_back({0, static_cast<std::int64_t>(st), w.layer, x + w.x, y + w.y, x + w.x1(), y + w.y1(), f.beyond_lo, f.beyond_hi, f.rule, 0}); },
        [&](const ViaStack& q, WireStatus st) { v.push_back({1, static_cast<std::int64_t>(st), q.lo, q.hi, x + q.x, y + q.y, type(q.type()), 0, 0, 0, 0}); });
    for (const WirePatch& p : s.patches(i)) v.push_back({2, static_cast<std::int64_t>(p.status), p.layer, x + p.x, y + p.y, p.xlo, p.ylo, p.xhi, p.yhi, 0, 0});
    std::sort(v.begin(), v.end());
    return v;
  };
  return par::parallel_reduce(
      0, d_.nets.size(), 256, true,
      [&](std::size_t lo, std::size_t hi) {
        for (std::size_t i = lo; i < hi; ++i)
          if (d_.nets[i].net != o.d_.nets[i].net || rows(*this, i) != rows(o, i)) return false;
        return true;
      },
      [](bool a, bool b) { return a && b; });
}

std::size_t StoredWires::memory_bytes() const {
  const auto of = [](const auto& v) { return v.capacity() * sizeof(v[0]); };
  return of(d_.nets) + of(d_.wires) + of(d_.wire_marks) + of(d_.vias) + of(d_.via_status) + of(d_.patches) + of(d_.odd);
}

}  // namespace hermes
