#include "net_tree.hpp"

#include <limits>

namespace hermes {

long long NetTree::length() const {
  long long s = 0;
  for (const auto& [a, b] : edges) s += tree_dist(pts[static_cast<std::size_t>(a)], pts[static_cast<std::size_t>(b)]);
  return s;
}

namespace {

/// Prim from point 0. Ties go to the lowest index, so the result only depends
/// on the points.
void prim(std::span<const TreePoint> p, std::vector<std::pair<int, int>>& edges) {
  edges.clear();
  const std::size_t n = p.size();
  if (n < 2) return;
  thread_local std::vector<int> best, parent;
  thread_local std::vector<char> in;
  best.resize(n);
  parent.assign(n, 0);
  in.assign(n, 0);
  in[0] = 1;
  for (std::size_t j = 1; j < n; ++j) best[j] = tree_dist(p[0], p[j]);
  for (std::size_t step = 1; step < n; ++step) {
    std::size_t v = n;
    for (std::size_t j = 0; j < n; ++j)
      if (!in[j] && (v == n || best[j] < best[v])) v = j;
    in[v] = 1;
    edges.push_back({parent[v], static_cast<int>(v)});
    for (std::size_t j = 0; j < n; ++j)
      if (!in[j])
        if (const int d = tree_dist(p[v], p[j]); d < best[j]) {
          best[j] = d;
          parent[j] = static_cast<int>(v);
        }
  }
}

/// Removes Steiner points with fewer than three edges (and joins the two
/// neighbours of those with two) until none is left.
void tidy(NetTree& t) {
  for (bool again = true; again;) {
    again = false;
    std::vector<int> deg(t.pts.size(), 0);
    for (const auto& [a, b] : t.edges) {
      ++deg[static_cast<std::size_t>(a)];
      ++deg[static_cast<std::size_t>(b)];
    }
    std::vector<char> gone(t.pts.size(), 0);
    for (int s = t.pins; s < static_cast<int>(t.pts.size()); ++s)
      if (deg[static_cast<std::size_t>(s)] < 3) {
        detail::remove_steiner_point(t, s);
        gone[static_cast<std::size_t>(s)] = 1;
        again = true;
        break;  // degrees changed
      }
    if (again) detail::drop_marked_points(t, gone);
  }
}

NetTree iterated_one_steiner(std::span<const TreePoint> pins) {
  NetTree t = spanning_tree(pins);
  std::vector<int> xs, ys;
  for (TreePoint p : pins) {
    xs.push_back(p.x);
    ys.push_back(p.y);
  }
  for (auto* v : {&xs, &ys}) {
    std::sort(v->begin(), v->end());
    v->erase(std::unique(v->begin(), v->end()), v->end());
  }
  std::vector<TreePoint> trial;
  std::vector<std::pair<int, int>> edges;
  auto length = [&](const std::vector<TreePoint>& p) {
    prim(p, edges);
    long long s = 0;
    for (const auto& [a, b] : edges) s += tree_dist(p[static_cast<std::size_t>(a)], p[static_cast<std::size_t>(b)]);
    return s;
  };
  long long len = t.length();
  const long long least = xs.back() - xs.front() + ys.back() - ys.front();
  while (len > least && t.steiner_points() < t.pins - 2) {
    if (t.pins == 3) {  // the point between them
      t.pts.push_back({std::max(std::min(pins[0].x, pins[1].x), std::min(std::max(pins[0].x, pins[1].x), pins[2].x)),
                       std::max(std::min(pins[0].y, pins[1].y), std::min(std::max(pins[0].y, pins[1].y), pins[2].y))});
      prim(t.pts, t.edges);
      break;
    }
    long long best = len;
    TreePoint at{};
    trial = t.pts;
    trial.emplace_back();
    for (int y : ys)
      for (int x : xs) {
        trial.back() = {x, y};
        if (std::find(t.pts.begin(), t.pts.end(), trial.back()) != t.pts.end()) continue;
        if (const long long l = length(trial); l < best) {
          best = l;
          at = trial.back();
        }
      }
    if (best == len) break;
    t.pts.push_back(at);
    prim(t.pts, t.edges);
    tidy(t);  // earlier points the new one made useless
    len = t.length();
  }
  // Four pins need at most two points; adding them one by one can miss the
  // best pair. No tree is shorter than the pins' half-perimeter.
  if (pins.size() == 4 && len > least) {
    const std::size_t nx = xs.size(), n = nx * ys.size();
    long long best = len;
    std::pair<TreePoint, TreePoint> at;
    trial.assign(pins.begin(), pins.end());
    trial.resize(6);
    for (std::size_t i = 0; i < n; ++i)
      for (std::size_t j = i + 1; j < n; ++j) {
        trial[4] = {xs[i % nx], ys[i / nx]};
        trial[5] = {xs[j % nx], ys[j / nx]};
        if (const long long l = length(trial); l < best) {
          best = l;
          at = {trial[4], trial[5]};
        }
      }
    if (best < len) {
      trial[4] = at.first;
      trial[5] = at.second;
      t.pts = trial;
      prim(t.pts, t.edges);
      tidy(t);
    }
  }
  return t;
}

NetTree edge_substitution(std::span<const TreePoint> pins) {
  NetTree t = spanning_tree(pins);
  struct Swap {
    int gain, point, edge, cut;
    TreePoint at;
  };
  std::vector<Swap> swaps;
  std::vector<std::pair<int, int>> stack;
  for (int pass = 0; pass < 4; ++pass) {
    swaps.clear();
    const auto inc = detail::incident_edges(t);
    std::vector<int> longest(t.pts.size());  // longest edge on the path from the current point
    auto len = [&](int e) {
      const auto [a, b] = t.edges[static_cast<std::size_t>(e)];
      return tree_dist(t.pts[static_cast<std::size_t>(a)], t.pts[static_cast<std::size_t>(b)]);
    };
    std::vector<Swap> of_edge(t.edges.size(), Swap{0, -1, -1, -1, {}});
    for (int v = 0; v < static_cast<int>(t.pts.size()); ++v) {
      const TreePoint p = t.pts[static_cast<std::size_t>(v)];
      stack.assign(1, {v, -1});
      longest[static_cast<std::size_t>(v)] = -1;
      while (!stack.empty()) {
        const auto [u, from] = stack.back();
        stack.pop_back();
        const int lu = longest[static_cast<std::size_t>(u)];
        for (int e : inc[static_cast<std::size_t>(u)]) {
          if (e == from) continue;
          const auto [a, b] = t.edges[static_cast<std::size_t>(e)];
          const int w = a == u ? b : a;
          // Join v to the nearest point q of edge e's box: the cycle this
          // closes runs from v to u, whose longest edge can go.
          if (lu >= 0) {
            const TreePoint pu = t.pts[static_cast<std::size_t>(u)], pw = t.pts[static_cast<std::size_t>(w)];
            const TreePoint q{std::clamp(p.x, std::min(pu.x, pw.x), std::max(pu.x, pw.x)),
                              std::clamp(p.y, std::min(pu.y, pw.y), std::max(pu.y, pw.y))};
            const int gain = len(lu) - tree_dist(p, q);
            if (gain > of_edge[static_cast<std::size_t>(e)].gain) of_edge[static_cast<std::size_t>(e)] = {gain, v, e, lu, q};
          }
          longest[static_cast<std::size_t>(w)] = lu < 0 || len(e) > len(lu) ? e : lu;
          stack.push_back({w, e});
        }
      }
    }
    for (const Swap& s : of_edge)
      if (s.point >= 0) swaps.push_back(s);
    if (swaps.empty()) break;
    std::stable_sort(swaps.begin(), swaps.end(), [](const Swap& a, const Swap& b) { return a.gain > b.gain; });
    // Largest gain first; a swap needs both its edges untouched by earlier
    // ones, and still has to remove an edge of the cycle it closes.
    const long long before = t.length();
    std::vector<char> used(t.edges.size(), 0);
    for (const Swap& s : swaps) {
      if (used[static_cast<std::size_t>(s.edge)] || used[static_cast<std::size_t>(s.cut)]) continue;
      NetTree n = t;
      const auto [a, b] = n.edges[static_cast<std::size_t>(s.edge)];
      const int q = static_cast<int>(n.pts.size());
      n.pts.push_back(s.at);
      n.edges[static_cast<std::size_t>(s.edge)] = {a, q};
      n.edges[static_cast<std::size_t>(s.cut)] = {s.point, q};
      n.edges.push_back({q, b});
      // Still a tree? Then every point is reached from point 0.
      const auto adj = detail::incident_edges(n);
      std::vector<char> seen(n.pts.size(), 0);
      std::vector<int> todo{0};
      seen[0] = 1;
      std::size_t count = 1;
      while (!todo.empty()) {
        const int u = todo.back();
        todo.pop_back();
        for (int e : adj[static_cast<std::size_t>(u)]) {
          const auto [c, d] = n.edges[static_cast<std::size_t>(e)];
          const int w = c == u ? d : c;
          if (!seen[static_cast<std::size_t>(w)]) {
            seen[static_cast<std::size_t>(w)] = 1;
            ++count;
            todo.push_back(w);
          }
        }
      }
      if (count != n.pts.size()) continue;
      used[static_cast<std::size_t>(s.edge)] = used[static_cast<std::size_t>(s.cut)] = 1;
      used.push_back(1);
      t = std::move(n);
    }
    // Points on top of another point, or with two edges, are not needed.
    for (std::size_t i = 0; i < t.edges.size(); ++i) {
      auto [a, b] = t.edges[i];
      if (t.pts[static_cast<std::size_t>(a)] != t.pts[static_cast<std::size_t>(b)]) continue;
      if (a < b) std::swap(a, b);  // keep b, the older one
      if (a < t.pins) continue;
      t.edges.erase(t.edges.begin() + static_cast<std::ptrdiff_t>(i));
      for (auto& [c, d] : t.edges) {
        if (c == a) c = b;
        if (d == a) d = b;
      }
      std::vector<char> gone(t.pts.size(), 0);
      gone[static_cast<std::size_t>(a)] = 1;
      detail::drop_marked_points(t, gone);
      i = static_cast<std::size_t>(-1);
    }
    tidy(t);
    if (t.length() >= before) break;
  }
  return t;
}

}  // namespace

namespace detail {

std::vector<std::vector<int>> incident_edges(const NetTree& t) {
  std::vector<std::vector<int>> inc(t.pts.size());
  for (std::size_t i = 0; i < t.edges.size(); ++i) {
    inc[static_cast<std::size_t>(t.edges[i].first)].push_back(static_cast<int>(i));
    inc[static_cast<std::size_t>(t.edges[i].second)].push_back(static_cast<int>(i));
  }
  return inc;
}

void remove_steiner_point(NetTree& t, int s) {
  std::vector<int> nb;
  std::erase_if(t.edges, [&](const std::pair<int, int>& e) {
    if (e.first != s && e.second != s) return false;
    nb.push_back(e.first == s ? e.second : e.first);
    return true;
  });
  std::vector<TreePoint> p;
  for (int n : nb) p.push_back(t.pts[static_cast<std::size_t>(n)]);
  std::vector<std::pair<int, int>> join;
  prim(p, join);
  for (const auto& [a, b] : join) t.edges.push_back({nb[static_cast<std::size_t>(a)], nb[static_cast<std::size_t>(b)]});
}

void drop_marked_points(NetTree& t, const std::vector<char>& gone) {
  std::vector<int> id(t.pts.size(), -1);
  std::size_t w = 0;
  for (std::size_t i = 0; i < t.pts.size(); ++i)
    if (!gone[i]) {
      id[i] = static_cast<int>(w);
      t.pts[w++] = t.pts[i];
    }
  t.pts.resize(w);
  for (auto& [a, b] : t.edges) {
    a = id[static_cast<std::size_t>(a)];
    b = id[static_cast<std::size_t>(b)];
  }
}

}  // namespace detail

NetTree spanning_tree(std::span<const TreePoint> pins) {
  NetTree t;
  t.pts.assign(pins.begin(), pins.end());
  t.pins = static_cast<int>(pins.size());
  prim(t.pts, t.edges);
  return t;
}

NetTree steiner_tree(std::span<const TreePoint> pins) {
  if (pins.size() < 3) return spanning_tree(pins);
  if (pins.size() <= static_cast<std::size_t>(kExactishPins)) return iterated_one_steiner(pins);
  NetTree a = edge_substitution(pins);
  return a;
}

}  // namespace hermes
