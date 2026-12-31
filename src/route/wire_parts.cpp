#include "wire_parts.hpp"

#include <algorithm>
#include <numeric>
#include <tuple>

namespace hermes {

WireParts::WireParts(std::span<const WireSegment> wires, std::span<const ViaShape> vias) : wires_(wires), vias_(vias) {
  lines_.reserve(wires.size());
  for (std::size_t i = 0; i < wires.size(); ++i) {
    const WireSegment& w = wires[i];
    const bool v = w.a.x == w.b.x;
    lines_.push_back({w.layer, v, v ? w.a.x : w.a.y, v ? w.a.y : w.a.x, v ? w.b.y : w.b.x, static_cast<int>(i), 0});
  }
  std::sort(lines_.begin(), lines_.end(), [](const Line& a, const Line& b) { return std::tie(a.layer, a.vertical, a.at, a.lo, a.hi) < std::tie(b.layer, b.vertical, b.at, b.lo, b.hi); });
  for (std::size_t i = 0; i < lines_.size(); ++i) {
    Line& l = lines_[i];
    const bool same = i > 0 && lines_[i - 1].layer == l.layer && lines_[i - 1].vertical == l.vertical && lines_[i - 1].at == l.at;
    l.reach = same ? std::max(lines_[i - 1].reach, l.hi) : l.hi;
  }
  order_.resize(vias.size());
  std::iota(order_.begin(), order_.end(), 0);
  std::sort(order_.begin(), order_.end(), [&](int a, int b) {
    const ViaShape &p = vias[static_cast<std::size_t>(a)], &q = vias[static_cast<std::size_t>(b)];
    return std::tuple(p.at.y, p.at.x, p.from) < std::tuple(q.at.y, q.at.x, q.from);
  });
  std::vector<int> up(wires.size() + vias.size());
  std::iota(up.begin(), up.end(), 0);
  const auto find = [&](int a) {
    while (up[static_cast<std::size_t>(a)] != a) a = up[static_cast<std::size_t>(a)] = up[static_cast<std::size_t>(up[static_cast<std::size_t>(a)])];
    return a;
  };
  const auto join = [&](int a, int b) { up[static_cast<std::size_t>(find(a))] = find(b); };
  for (std::size_t i = 0; i < wires.size(); ++i)
    for (const Point p : {wires[i].a, wires[i].b}) each_wire({p.x, p.y, p.x, p.y}, wires[i].layer, [&](int k) { join(static_cast<int>(i), k); });
  const int nw = static_cast<int>(wires.size());
  for (std::size_t k = 0; k < order_.size(); ++k) {
    const ViaShape& v = vias[static_cast<std::size_t>(order_[k])];
    for (int l = v.from; l <= v.to; ++l) each_wire({v.at.x, v.at.y, v.at.x, v.at.y}, l, [&](int i) { join(nw + order_[k], i); });
    int top = v.to;
    for (std::size_t q = k + 1; q < order_.size(); ++q) {  // others there that begin inside it
      const ViaShape& o = vias[static_cast<std::size_t>(order_[q])];
      if (o.at != v.at || o.from > top) break;
      top = std::max(top, o.to);
      join(nw + order_[k], nw + order_[q]);
    }
  }
  // Roots first: a wire may come before the root of its part.
  part_.assign(up.size(), -1);
  for (std::size_t i = 0; i < up.size(); ++i)
    if (find(static_cast<int>(i)) == static_cast<int>(i)) part_[i] = count_++;
  for (std::size_t i = 0; i < up.size(); ++i) part_[i] = part_[static_cast<std::size_t>(find(static_cast<int>(i)))];
}

}  // namespace hermes
