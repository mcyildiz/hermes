#pragma once

// Net topologies for the pattern router: spanning trees, Steiner trees and
// the choice of L shapes for a whole tree at once. Coordinates are GCells.

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace hermes {

struct TreePoint {
  int x = 0, y = 0;
  friend bool operator==(const TreePoint&, const TreePoint&) = default;
};

inline int tree_dist(TreePoint a, TreePoint b) {
  return (a.x > b.x ? a.x - b.x : b.x - a.x) + (a.y > b.y ? a.y - b.y : b.y - a.y);
}

/// Points and the edges between them. The first `pins` points are the net's
/// pins (distinct GCells); the others are Steiner points.
struct NetTree {
  std::vector<TreePoint> pts;
  std::vector<std::pair<int, int>> edges;
  int pins = 0;
  long long length() const;
  int steiner_points() const { return static_cast<int>(pts.size()) - pins; }
};

/// Rectilinear minimum spanning tree (Prim, O(n^2)).
NetTree spanning_tree(std::span<const TreePoint> pins);

/// Rectilinear Steiner tree, never longer than the spanning tree. Up to
/// kExactishPins pins: iterated 1-Steiner on the Hanan grid (optimal up to 4
/// pins, close to it above). Larger nets: edge substitution from the spanning
/// tree (Borah, Owens, Irwin), O(n^2) per pass. Every Steiner point joins at
/// least three edges.
inline constexpr int kExactishPins = 9;
NetTree steiner_tree(std::span<const TreePoint> pins);

struct SteinerFix {
  int moved = 0;    ///< Points moved to another GCell.
  int dropped = 0;  ///< Points removed, their neighbours joined by a spanning tree.
};

/// Repairs Steiner points on bad GCells. ok(p, degree) says whether a point
/// that joins `degree` edges may lie on p. A bad point moves to the good
/// GCell with the shortest connections within `radius` (first those that cost
/// no length), as long as that is shorter than doing without the point;
/// otherwise it is removed and its neighbours are joined directly.
template <class Ok>
SteinerFix fix_steiner_points(NetTree& t, int radius, Ok&& ok);

/// Per tree edge: false = the L that leaves edges[i].first horizontally,
/// true = the one that leaves it vertically.
/// Minimizes, over all edges together, sum of cost(i, vertical_first) minus
/// the wire shared by edges that leave a common point in the same direction
/// (dynamic programming over the tree). Points with more than kMaxFan
/// neighbours choose their edges one by one instead.
inline constexpr int kMaxFan = 8;
template <class Cost>
void choose_l_shapes(const NetTree& t, Cost&& cost, std::vector<char>& vertical_first);

// ----------------------------------------------------------------------------

namespace detail {
void remove_steiner_point(NetTree& t, int s);
void drop_marked_points(NetTree& t, const std::vector<char>& gone);
std::vector<std::vector<int>> incident_edges(const NetTree& t);

/// Length of the first leg of the L that leaves a for b, and its direction:
/// 0 east, 1 west, 2 north, 3 south.
inline std::pair<int, int> first_leg(TreePoint a, TreePoint b, bool vertical) {
  const int dx = b.x - a.x, dy = b.y - a.y;
  if (dx == 0) vertical = true;
  if (dy == 0) vertical = false;
  if (vertical) return {dy > 0 ? 2 : 3, dy > 0 ? dy : -dy};
  return {dx > 0 ? 0 : 1, dx > 0 ? dx : -dx};
}
}  // namespace detail

template <class Ok>
SteinerFix fix_steiner_points(NetTree& t, int radius, Ok&& ok) {
  SteinerFix r;
  std::vector<char> gone(t.pts.size(), 0);
  for (int s = t.pins; s < static_cast<int>(t.pts.size()); ++s) {
    std::vector<TreePoint> nb;
    for (const auto& [a, b] : t.edges)
      if (a == s || b == s) nb.push_back(t.pts[static_cast<std::size_t>(a == s ? b : a)]);
    const int degree = static_cast<int>(nb.size());
    TreePoint& p = t.pts[static_cast<std::size_t>(s)];
    if (ok(p, degree)) continue;
    // Shorter than this, or the point is not worth keeping.
    long long best = spanning_tree(nb).length();
    int best_step = 0;
    TreePoint to = p;
    bool found = false;
    for (int dy = -radius; dy <= radius; ++dy)
      for (int dx = -radius; dx <= radius; ++dx) {
        const TreePoint q{p.x + dx, p.y + dy};
        long long len = 0;
        for (TreePoint n : nb) len += tree_dist(q, n);
        const int step = tree_dist(p, q);
        if (len > best || (len == best && (!found || step >= best_step))) continue;
        if (!ok(q, degree)) continue;
        best = len;
        best_step = step;
        to = q;
        found = true;
      }
    if (found) {
      p = to;
      ++r.moved;
    } else {
      detail::remove_steiner_point(t, s);
      gone[static_cast<std::size_t>(s)] = 1;
      ++r.dropped;
    }
  }
  if (r.dropped) detail::drop_marked_points(t, gone);
  return r;
}

template <class Cost>
void choose_l_shapes(const NetTree& t, Cost&& cost, std::vector<char>& vf) {
  const std::size_t ne = t.edges.size(), np = t.pts.size();
  vf.assign(ne, 0);
  if (ne == 0) return;
  const auto inc = detail::incident_edges(t);
  // own[i][s]: cost of edge i with shape s. A shape is named by whether the
  // edge leaves edges[i].first vertically; seen from the other end the same L
  // leaves in the other direction.
  std::vector<std::array<double, 2>> own(ne);
  for (std::size_t i = 0; i < ne; ++i) own[i] = {cost(i, false), cost(i, true)};
  auto pt = [&](int v) { return t.pts[static_cast<std::size_t>(v)]; };
  auto leg = [&](int v, int i, int s) {
    const auto [a, b] = t.edges[static_cast<std::size_t>(i)];
    return a == v ? detail::first_leg(pt(a), pt(b), s != 0) : detail::first_leg(pt(b), pt(a), s == 0);
  };
  // Order the points root first; up[v] is the edge to the parent.
  std::vector<int> order{0}, up(np, -1);
  std::vector<char> seen(np, 0);
  seen[0] = 1;
  for (std::size_t k = 0; k < order.size(); ++k)
    for (int i : inc[static_cast<std::size_t>(order[k])]) {
      const auto [a, b] = t.edges[static_cast<std::size_t>(i)];
      const int c = a == order[k] ? b : a;
      if (seen[static_cast<std::size_t>(c)]) continue;
      seen[static_cast<std::size_t>(c)] = 1;
      up[static_cast<std::size_t>(c)] = i;
      order.push_back(c);
    }
  // best[v][s]: least cost of everything below v, given shape s of its edge to
  // the parent (that edge's own cost is counted at the parent); pick[v][s]:
  // the shapes of its child edges, one bit each.
  std::vector<std::array<double, 2>> best(np, {0.0, 0.0});
  std::vector<std::array<std::uint32_t, 2>> pick(np, {0u, 0u});
  std::vector<int> child;
  auto children = [&](int v) {
    child.clear();
    for (int i : inc[static_cast<std::size_t>(v)])
      if (i != up[static_cast<std::size_t>(v)]) child.push_back(i);
  };
  auto below = [&](int v, int i, int s) {
    const auto [a, b] = t.edges[static_cast<std::size_t>(i)];
    return own[static_cast<std::size_t>(i)][static_cast<std::size_t>(s)] +
           best[static_cast<std::size_t>(a == v ? b : a)][static_cast<std::size_t>(s)];
  };
  for (std::size_t k = order.size(); k-- > 0;) {
    const int v = order[k], u = up[static_cast<std::size_t>(v)];
    children(v);
    const std::size_t n = std::min<std::size_t>(child.size(), 31);
    for (int s = 0; s < (u < 0 ? 1 : 2); ++s) {
      auto& b = best[static_cast<std::size_t>(v)][static_cast<std::size_t>(s)];
      auto& pk = pick[static_cast<std::size_t>(v)][static_cast<std::size_t>(s)];
      std::array<int, 4> reach0{};
      if (u >= 0) {
        const auto [d, l] = leg(v, u, s);
        reach0[static_cast<std::size_t>(d)] = l;
      }
      auto join = [&](std::array<int, 4>& reach, int i, int c) {  // wire shared with the legs so far
        const auto [d, l] = leg(v, i, c);
        int& r = reach[static_cast<std::size_t>(d)];
        const int shared = std::min(r, l);
        r = std::max(r, l);
        return static_cast<double>(shared);
      };
      if (n <= static_cast<std::size_t>(kMaxFan)) {
        bool first = true;
        for (std::uint32_t m = 0; m < (1u << n); ++m) {
          std::array<int, 4> reach = reach0;
          double c = 0.0;
          for (std::size_t j = 0; j < n; ++j) {
            const int cs = static_cast<int>(m >> j & 1u);
            c += below(v, child[j], cs) - join(reach, child[j], cs);
          }
          if (first || c < b) {
            b = c;
            pk = m;
            first = false;
          }
        }
      } else {
        std::array<int, 4> reach = reach0;
        b = 0.0;
        for (std::size_t j = 0; j < n; ++j) {
          std::array<int, 4> r0 = reach, r1 = reach;
          const double c0 = below(v, child[j], 0) - join(r0, child[j], 0);
          const double c1 = below(v, child[j], 1) - join(r1, child[j], 1);
          reach = c1 < c0 ? r1 : r0;
          b += std::min(c0, c1);
          if (c1 < c0) pk |= 1u << j;
        }
      }
    }
  }
  for (int v : order) {
    const int u = up[static_cast<std::size_t>(v)];
    const std::uint32_t m = pick[static_cast<std::size_t>(v)][u < 0 ? 0 : static_cast<std::size_t>(vf[static_cast<std::size_t>(u)])];
    children(v);
    for (std::size_t j = 0; j < std::min<std::size_t>(child.size(), 31); ++j)
      vf[static_cast<std::size_t>(child[j])] = static_cast<char>(m >> j & 1u);
  }
}

}  // namespace hermes
