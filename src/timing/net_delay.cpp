#include "timing/net_delay.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <tuple>

#include "hermes/io/common.hpp"
#include "route/net_tree.hpp"
#include "timing/tcl.hpp"

namespace hermes {

// --- Wire RC --------------------------------------------------------------------

namespace {

struct RcFile {
  std::vector<std::pair<std::string, std::pair<double, double>>> layers;
  std::vector<double> vias;
  double res = 0.0, cap = 0.0;
};

RcFile read_rc_file(const std::string& path, const TimingLibrary& lib) {
  RcFile f;
  const auto command = [&](const Tcl::Words& w) -> std::string {
    if (w[0] != "set_layer_rc" && w[0] != "set_wire_rc") return {};
    std::string layer, via;
    double r = -1, c = -1;
    bool clock = false;
    for (std::size_t i = 1; i < w.size(); ++i) {
      if (w[i] == "-signal") continue;
      if (w[i] == "-clock") {
        clock = true;
        continue;
      }
      if (i + 1 >= w.size()) throw std::runtime_error(w[0] + ": " + w[i] + " needs a value");
      const std::string& v = w[++i];
      if (w[i - 1] == "-layer") layer = v;
      else if (w[i - 1] == "-via") via = v;
      else if (w[i - 1] == "-resistance" || w[i - 1] == "-capacitance") {
        double x = 0;
        if (!io::parse_double(v, x)) throw std::runtime_error("expected a number, got '" + v + "'");
        if (w[i - 1] == "-resistance") r = x * lib.res_unit_kohm;
        else c = x * lib.cap_unit_ff;
      }
    }
    if (w[0] == "set_wire_rc") {
      if (clock) return {};
      for (const auto& [name, rc] : f.layers)
        if (name == layer) std::tie(r, c) = rc;
      f.res = std::max(r, 0.0);
      f.cap = std::max(c, 0.0);
    } else if (!via.empty()) {
      f.vias.push_back(std::max(r, 0.0));
    } else {
      f.layers.push_back({layer, {r, c}});
    }
    return {};
  };
  const io::InputFile in(path);
  Tcl(path, command).run(in.text());
  return f;
}

}  // namespace

WireRc read_wire_rc(const TimingOptions& o, const Design& design, const TimingLibrary& lib) {
  WireRc rc;
  const auto layers = design.routing_layers();
  rc.layer_res.assign(layers.size(), -1.0);
  rc.layer_cap.assign(layers.size(), -1.0);
  const double um = design.dbu_per_micron() > 0 ? 1.0 / design.dbu_per_micron() : 0.001;
  for (std::size_t i = 0; i < layers.size(); ++i) {
    const RoutingLayer& l = layers[i];
    const double w = static_cast<double>(l.width) * um;
    if (l.res_sq >= 0 && w > 0) rc.layer_res[i] = l.res_sq / w * 1e-3;
    if (l.cap_area >= 0) rc.layer_cap[i] = (l.cap_area * w + 2 * std::max(l.cap_edge, 0.0)) * 1e3;
  }
  rc.source = "LEF";
  if (!o.wire_rc.empty()) {
    const RcFile f = read_rc_file(o.wire_rc, lib);
    for (const auto& [name, v] : f.layers)
      for (std::size_t i = 0; i < layers.size(); ++i)
        if (layers[i].name == name) std::tie(rc.layer_res[i], rc.layer_cap[i]) = v;
    rc.via_res = f.vias;
    rc.res = f.res;
    rc.cap = f.cap;
    rc.source = o.wire_rc;
  }
  const auto mean = [&](const std::vector<double>& v) {  // without the lowest layer: hardly any wire is there
    double sum = 0;
    int n = 0;
    for (std::size_t i = v.size() > 1 ? 1 : 0; i < v.size(); ++i)
      if (v[i] > 0 && layers[i].reserved.empty()) sum += v[i], ++n;
    return n > 0 ? sum / n : 0.0;
  };
  if (rc.res <= 0) rc.res = mean(rc.layer_res);
  if (rc.cap <= 0) rc.cap = mean(rc.layer_cap);
  if (o.wire_res_kohm_per_um > 0) rc.res = o.wire_res_kohm_per_um;
  if (o.wire_cap_ff_per_um > 0) rc.cap = o.wire_cap_ff_per_um;
  if (!rc.via_res.empty()) {
    const auto n = std::min<std::size_t>(rc.via_res.size(), 4);
    rc.pin_res = std::accumulate(rc.via_res.begin(), rc.via_res.begin() + static_cast<std::ptrdiff_t>(n), 0.0) / static_cast<double>(n);
  }
  if (rc.cap <= 0)
    throw std::runtime_error("timing: no wire capacitance: the LEF has none, so give sta.user.wire_rc or sta.user.wire_cap_ff_per_um");
  return rc;
}

TimingModel::WireClass wire_class(const WireRc& rc, const Design& design, int min_layer, int max_layer) {
  if (min_layer < 0 && max_layer < 0) return {rc.res, rc.cap, rc.pin_res};
  const auto layers = design.routing_layers();
  const int n = static_cast<int>(std::min(layers.size(), rc.layer_res.size()));
  const int lo = std::max(min_layer, n > 1 ? 1 : 0), hi = max_layer < 0 ? n - 1 : std::min(max_layer, n - 1);
  // Half the wire in each direction: the mean of the layers of a direction, then of both.
  double res = 0.0, cap = 0.0;
  int dirs = 0;
  for (const LayerDir dir : {LayerDir::Horizontal, LayerDir::Vertical}) {
    double r = 0.0, c = 0.0;
    int k = 0;
    for (int i = lo; i <= hi; ++i) {
      const auto l = static_cast<std::size_t>(i);
      if (layers[l].dir != dir || !layers[l].reserved.empty()) continue;
      r += rc.layer_res[l] >= 0 ? rc.layer_res[l] : rc.res;
      c += rc.layer_cap[l] >= 0 ? rc.layer_cap[l] : rc.cap;
      ++k;
    }
    if (k == 0) continue;
    res += r / k;
    cap += c / k;
    ++dirs;
  }
  if (dirs == 0) return {rc.res, rc.cap, rc.pin_res};
  double up = 0.0;
  for (int i = 0; i <= lo; ++i) {  // to the lowest layer, and half of the wire is one above
    const auto v = static_cast<std::size_t>(i);
    up += (i < lo ? 1.0 : 0.5) * (v < rc.via_res.size() ? rc.via_res[v] : rc.pin_res);
  }
  return {res / dirs, cap / dirs, up};
}

// --- RC stages --------------------------------------------------------------------

namespace {

/// Delay and slew in units of tau against T / tau, where T is the time of a
/// linear edge from 0 to 100%.
class StageTable {
 public:
  StageTable() {
    for (int i = 0; i <= kSteps; ++i) {
      const double x = std::exp2(kLow + static_cast<double>(i) / kPerOctave);
      delay_[i] = static_cast<float>(cross(0.5, x) - x / 2);
      slew_[i] = static_cast<float>(cross(0.9, x) - cross(0.1, x));
    }
  }
  StageDelay at(float x) const {
    const float q = (std::log2(std::max(x, 1e-9f)) - kLow) * kPerOctave;
    if (q <= 0) return {0.6931472f, 2.1972246f};
    if (q >= kSteps) return {1.0f, 0.8f * x};
    const int i = static_cast<int>(q);
    const float w = q - static_cast<float>(i);
    return {(1 - w) * delay_[i] + w * delay_[i + 1], (1 - w) * slew_[i] + w * slew_[i + 1]};
  }

 private:
  static constexpr int kLow = -6, kPerOctave = 16, kSteps = 16 * kPerOctave;
  /// Time at which the output reaches v for an input edge that takes x (tau = 1).
  static double cross(double v, double x) {
    double lo = 0, hi = x + 50;
    for (int i = 0; i < 80; ++i) {
      const double t = (lo + hi) / 2;
      const double y = t < x ? (t - 1 + std::exp(-t)) / x : 1 - (std::exp(x - t) - std::exp(-t)) / x;
      (y < v ? lo : hi) = t;
    }
    return lo;
  }
  float delay_[kSteps + 1], slew_[kSteps + 1];
};

}  // namespace

StageDelay stage_delay(float tau, float slew) {
  static const StageTable table;
  if (tau <= 1e-6f) return {0.0f, slew};
  const StageDelay u = table.at(slew / (0.8f * tau));
  return {u.delay * tau, std::max(u.slew * tau, slew)};
}

float DriverLoad::effective(int e, float slew) const {
  const float tau = r[e] * c_far[e];
  if (tau <= 1e-4f * slew) return total(e);
  const float t = slew / 1.6f;  // half the edge
  if (t <= 1e-6f * tau) return c_near[e];
  const float x = t / tau;
  return c_near[e] + c_far[e] * (1.0f + std::expm1(-x) / x);
}

float DriverLoad::driver_slew(int e, float at_effective, float at_total) const {
  const double c = effective(e, at_effective), all = total(e);
  if (at_total <= at_effective || all <= c) return at_effective;
  // The cell as a resistance behind a linear edge: the resistance from how
  // the slew grows with the load, the edge so that it gives at_effective.
  constexpr double kRc = 2.1972246;  // 10% to 90% of an RC step response
  const double rd = std::min((at_total - at_effective) / (all - c), at_effective / c) / kRc;
  const double own = kRc * rd * c;
  const double edge = std::sqrt(std::max(static_cast<double>(at_effective) * at_effective - own * own, 0.0)) / 0.8;
  // Two poles: rd - c_near - r - c_far.
  const double t2 = static_cast<double>(r[e]) * c_far[e];
  const double b = rd * all + t2, a = rd * c_near[e] * t2;
  double p1 = 1.0 / b, p2 = 0.0, k1 = 1.0, k2 = 0.0;
  if (a > 1e-6 * b * b) {
    const double q = std::sqrt(std::max(b * b - 4 * a, 0.0));
    p1 = 2.0 / (b + q);
    p2 = (b + q) / (2 * a);
    if (p2 > p1 * (1 + 1e-6)) {
      // 1 - k1 exp(-p1 t) - k2 exp(-p2 t); starts at 0 with slope 1 / (rd c_near).
      k1 = (p2 - p1 * p2 * t2) / (p2 - p1);
      k2 = 1 - k1;
    } else {
      p2 = 0;
    }
  } else {
    k1 = rd > 0 ? rd / (rd + r[e]) : 1.0;  // nothing at the driver: jumps to where the resistances divide
  }
  struct Decay {  // what is left of a step after t, and its integral from 0
    double now, sum;
  };
  const auto decay = [&](double t) {
    const double x = k1 * std::exp(-p1 * t);
    Decay d{x, (k1 - x) / p1};
    if (p2 > 0) {
      const double y = k2 * std::exp(-p2 * t);
      d.now += y;
      d.sum += (k2 - y) / p2;
    }
    return d;
  };
  const double ramp = std::max(edge, 1e-3 * b);
  const auto cross = [&](double v, double t) {  // Newton's method, within bounds
    double lo = 0, hi = ramp + 6 * b;
    for (int i = 0; i < 20; ++i) {
      const Decay d = decay(t);
      double y, slope;
      if (t < ramp) {
        y = (t - d.sum) / ramp;
        slope = (1 - d.now) / ramp;
      } else {
        const Decay o = decay(t - ramp);
        y = 1 - (d.sum - o.sum) / ramp;
        slope = (o.now - d.now) / ramp;
      }
      (y < v ? lo : hi) = t;
      double next = slope > 0 ? t - (y - v) / slope : lo;
      if (!(next > lo && next < hi)) next = (lo + hi) / 2;
      const bool done = std::abs(next - t) < 1e-3 * (ramp + b);
      t = next;
      if (done) break;
    }
    return t;
  };
  const double t9 = cross(0.9, 0.9 * ramp + b);
  return std::max(static_cast<float>(t9 - cross(0.1, 0.1 * ramp + 0.2 * b)), at_effective);
}

// --- Trees ------------------------------------------------------------------------

bool RcTree::solve(float root_res, DriverLoad& load) {
  const auto n = node_c_.size();
  begin_.assign(n + 1, 0);
  for (const Edge& e : adj_) {
    ++begin_[static_cast<std::size_t>(e.a) + 1];
    ++begin_[static_cast<std::size_t>(e.b) + 1];
  }
  std::partial_sum(begin_.begin(), begin_.end(), begin_.begin());
  list_.resize(adj_.size() * 2);
  order_.assign(begin_.begin(), begin_.end() - 1);  // fill positions
  for (std::size_t i = 0; i < adj_.size(); ++i) {
    list_[static_cast<std::size_t>(order_[static_cast<std::size_t>(adj_[i].a)]++)] = static_cast<int>(i);
    list_[static_cast<std::size_t>(order_[static_cast<std::size_t>(adj_[i].b)]++)] = static_cast<int>(i);
  }
  parent_.assign(n, -1);
  up_r_.assign(n, 0.0f);
  order_.clear();
  order_.push_back(0);
  parent_[0] = 0;
  for (std::size_t k = 0; k < order_.size(); ++k) {
    const int v = order_[k];
    for (int i = begin_[static_cast<std::size_t>(v)]; i < begin_[static_cast<std::size_t>(v) + 1]; ++i) {
      const Edge& e = adj_[static_cast<std::size_t>(list_[static_cast<std::size_t>(i)])];
      const int u = e.a == v ? e.b : e.a;
      if (parent_[static_cast<std::size_t>(u)] >= 0) continue;
      parent_[static_cast<std::size_t>(u)] = v;
      up_r_[static_cast<std::size_t>(u)] = e.r;
      order_.push_back(u);
    }
  }
  if (order_.size() != n) return false;
  // Capacitance below each node, and the first three moments of the admittance.
  down_ = node_c_;
  thread_local std::vector<std::array<double, 4>> m;  // y2, y3 per edge
  m.assign(n, {0.0, 0.0, 0.0, 0.0});
  const auto through = [](double r, double y1, double& y2, double& y3) {
    y3 = y3 - 2 * r * y1 * y2 + r * r * y1 * y1 * y1;
    y2 = y2 - r * y1 * y1;
  };
  for (std::size_t k = n; k-- > 1;) {
    const auto v = static_cast<std::size_t>(order_[k]), p = static_cast<std::size_t>(parent_[v]);
    for (std::size_t e = 0; e < 2; ++e) {
      double y2 = m[v][e], y3 = m[v][2 + e];
      through(up_r_[v], down_[v][e], y2, y3);
      m[p][e] += y2;
      m[p][2 + e] += y3;
      down_[p][e] += down_[v][e];
    }
  }
  elmore_.resize(n);
  for (std::size_t e = 0; e < 2; ++e) {
    const double y1 = down_[0][e];
    double y2 = m[0][e], y3 = m[0][2 + e];
    through(root_res, y1, y2, y3);
    if (y2 < -1e-9 && y3 > 1e-15) {
      const double far = std::min(y2 * y2 / y3, y1);
      load.c_far[e] = static_cast<float>(far);
      load.c_near[e] = static_cast<float>(y1 - far);
      load.r[e] = static_cast<float>(-y2 / (far * far));
    } else {
      load.c_near[e] = static_cast<float>(y1);
      load.c_far[e] = load.r[e] = 0.0f;
    }
    elmore_[0][e] = root_res * down_[0][e];
  }
  for (std::size_t k = 1; k < n; ++k) {
    const auto v = static_cast<std::size_t>(order_[k]), p = static_cast<std::size_t>(parent_[v]);
    for (std::size_t e = 0; e < 2; ++e) elmore_[v][e] = elmore_[p][e] + up_r_[v] * down_[v][e];
  }
  return true;
}

namespace {

/// Above this many places, a trunk with branches instead of a Steiner tree.
constexpr std::size_t kMaxTreePins = 128;

/// One vertical trunk at the median, a branch to every point.
void trunk_tree(const std::vector<TreePoint>& pts, NetTree& t) {
  std::vector<int> x;
  for (TreePoint p : pts) x.push_back(p.x);
  std::nth_element(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(x.size() / 2), x.end());
  const int mid = x[x.size() / 2];
  t.pts = pts;
  t.pins = static_cast<int>(pts.size());
  t.edges.clear();
  std::vector<int> order(pts.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    const TreePoint p = pts[static_cast<std::size_t>(a)], q = pts[static_cast<std::size_t>(b)];
    return std::tie(p.y, a) < std::tie(q.y, b);
  });
  int last = -1;
  for (int i : order) {
    const TreePoint p = pts[static_cast<std::size_t>(i)];
    int on = i;
    if (p.x != mid) {
      on = static_cast<int>(t.pts.size());
      t.pts.push_back({mid, p.y});
      t.edges.emplace_back(on, i);
    }
    if (last >= 0) t.edges.emplace_back(last, on);
    last = on;
  }
}

void finish(NetScratch& s, const TimingModel::WireClass& rc, std::vector<float>& elmore) {
  const auto pin_res = static_cast<float>(rc.pin_res);
  elmore.resize((s.pins.size() - 1) * 2);
  for (std::size_t i = 1; i < s.pins.size(); ++i)
    for (int e = 0; e < 2; ++e)
      elmore[(i - 1) * 2 + static_cast<std::size_t>(e)] = s.tree.elmore(s.node[i], e) + pin_res * s.pins[i].cap[e];
}

}  // namespace

double estimated_net(NetScratch& s, const TimingModel::WireClass& rc, const WireCapMap* near, double um, DriverLoad& load, std::vector<float>& elmore) {
  // Tree coordinates are 32 bits wide, from the driver.
  const Point o = s.pins[0].at;
  thread_local std::vector<TreePoint> pts;
  thread_local std::vector<int> by;
  pts.clear();
  s.node.assign(s.pins.size(), 0);
  const auto place = [&](std::size_t i) { return TreePoint{static_cast<int>(s.pins[i].at.x - o.x), static_cast<int>(s.pins[i].at.y - o.y)}; };
  if (s.pins.size() <= 16) {
    for (std::size_t i = 0; i < s.pins.size(); ++i) {
      const TreePoint p = place(i);
      std::size_t j = 0;
      while (j < pts.size() && !(pts[j] == p)) ++j;
      if (j == pts.size()) pts.push_back(p);
      s.node[i] = static_cast<int>(j);
    }
  } else {
    by.resize(s.pins.size() - 1);
    std::iota(by.begin(), by.end(), 1);
    std::sort(by.begin(), by.end(), [&](int a, int b) {
      const TreePoint p = place(static_cast<std::size_t>(a)), q = place(static_cast<std::size_t>(b));
      return std::tie(p.x, p.y, a) < std::tie(q.x, q.y, b);
    });
    pts.push_back({0, 0});
    for (int i : by) {
      const TreePoint p = place(static_cast<std::size_t>(i));
      if (p == pts[0]) continue;
      if (!(pts.back() == p) || pts.size() == 1) pts.push_back(p);
      s.node[static_cast<std::size_t>(i)] = static_cast<int>(pts.size()) - 1;
    }
  }
  s.tree.clear();
  const auto cap = [&](double l, TreePoint a, TreePoint b) {
    const double c = l * rc.cap;
    return static_cast<float>(near ? c * near->factor({o.x + a.x, o.y + a.y}, {o.x + b.x, o.y + b.y}) : c);
  };
  double length = 0.0;
  if (pts.size() == 1) {
    s.tree.add_node();
  } else if (pts.size() == 2) {
    s.tree.add_node();
    s.tree.add_node();
    const double l = length = tree_dist(pts[0], pts[1]) * um;
    s.tree.add_wire(0, 1, static_cast<float>(l * rc.res), cap(l, pts[0], pts[1]));
  } else {
    // An optimizer asks for the same few nets again and again with other pins'
    // capacitances: each thread keeps its last trees.
    struct Kept {
      std::vector<TreePoint> pts;
      NetTree tree;
    };
    constexpr std::size_t kKept = 64;
    thread_local std::vector<Kept> kept(kKept);
    std::uint64_t h = pts.size();
    for (const TreePoint& p : pts) h = (h ^ (static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.x)) << 32 | static_cast<std::uint32_t>(p.y))) * 0x9E3779B97F4A7C15ULL;
    Kept& k = kept[h >> 58];
    if (k.pts != pts) {
      if (pts.size() <= kMaxTreePins) {
        k.tree = steiner_tree(pts);
      } else {
        k.tree = {};
        trunk_tree(pts, k.tree);
      }
      k.pts = pts;
    }
    const NetTree& t = k.tree;
    for (std::size_t i = 0; i < t.pts.size(); ++i) s.tree.add_node();
    for (const auto& [a, b] : t.edges) {
      const TreePoint p = t.pts[static_cast<std::size_t>(a)], q = t.pts[static_cast<std::size_t>(b)];
      const double l = tree_dist(p, q) * um;
      length += l;
      s.tree.add_wire(a, b, static_cast<float>(l * rc.res), cap(l, p, q));
    }
  }
  for (std::size_t i = 1; i < s.pins.size(); ++i) s.tree.add_cap(s.node[i], s.pins[i].cap[0], s.pins[i].cap[1]);
  s.tree.solve(static_cast<float>(rc.pin_res), load);
  finish(s, rc, elmore);
  return length;
}

bool routed_net(NetScratch& s, const WireRc& rc, std::span<const int> layer, const WireCapMap* near, double um, DriverLoad& load, std::vector<float>& elmore) {
  // Nodes: ends of wires and vias. A wire is cut at every node that lies on it.
  struct Node {
    int layer;
    Dbu x, y;
    auto operator<=>(const Node&) const = default;
  };
  thread_local std::vector<Node> nodes;
  thread_local std::vector<int> by_y;
  nodes.clear();
  for (const WireSegment& w : s.wires) {
    nodes.push_back({w.layer, w.a.x, w.a.y});
    nodes.push_back({w.layer, w.b.x, w.b.y});
  }
  for (const ViaShape& v : s.vias)
    for (int l = v.from; l <= v.to; ++l) nodes.push_back({l, v.at.x, v.at.y});
  if (nodes.empty()) return false;
  std::sort(nodes.begin(), nodes.end());
  nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());
  const auto n = nodes.size();
  const auto key_y = [&](int i) {
    const Node& a = nodes[static_cast<std::size_t>(i)];
    return std::tuple(a.layer, a.y, a.x);
  };
  by_y.resize(n);
  std::iota(by_y.begin(), by_y.end(), 0);
  std::sort(by_y.begin(), by_y.end(), [&](int a, int b) { return key_y(a) < key_y(b); });
  const auto find = [&](const Node& k) { return static_cast<int>(std::lower_bound(nodes.begin(), nodes.end(), k) - nodes.begin()); };

  // The driver's node must be 0: number the others behind it.
  const auto nearest = [&](Point p) {
    // Nodes come sorted by layer, then x: enough to look near p.x in each layer.
    int best = -1;
    Dbu best_d = 0;
    for (std::size_t b = 0; b < n;) {
      const int l = nodes[b].layer;
      const auto e = static_cast<std::size_t>(find({l + 1, INT64_MIN, INT64_MIN}));
      const auto at = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(find({l, p.x, p.y}), static_cast<std::ptrdiff_t>(b), static_cast<std::ptrdiff_t>(e)));
      const auto look = [&](std::size_t i) {
        const Dbu dx = std::abs(nodes[i].x - p.x);
        if (best >= 0 && dx > best_d) return false;
        const Dbu d = dx + std::abs(nodes[i].y - p.y);
        if (best < 0 || d < best_d) best = static_cast<int>(i), best_d = d;
        return true;
      };
      for (std::size_t i = at; i < e && look(i); ++i) {}
      for (std::size_t i = at; i-- > b && look(i);) {}
      b = e;
    }
    return best;
  };
  s.node.resize(s.pins.size());
  for (std::size_t i = 0; i < s.pins.size(); ++i) s.node[i] = nearest(s.pins[i].at);
  const int root = s.node[0];
  const auto id = [&](int i) { return i == root ? 0 : i == 0 ? root : i; };
  for (int& i : s.node) i = id(i);

  s.tree.clear();
  for (std::size_t i = 0; i < n; ++i) s.tree.add_node();
  const auto wire_rc = [&](int l) {
    const int k = l >= 0 && static_cast<std::size_t>(l) < layer.size() ? layer[static_cast<std::size_t>(l)] : -1;
    const auto pick = [&](const std::vector<double>& v, double other) {
      return k >= 0 && static_cast<std::size_t>(k) < v.size() && v[static_cast<std::size_t>(k)] >= 0 ? v[static_cast<std::size_t>(k)] : other;
    };
    return std::pair(pick(rc.layer_res, rc.res) * um, pick(rc.layer_cap, rc.cap) * um);
  };
  for (const WireSegment& w : s.wires) {
    const auto [r, c] = wire_rc(w.layer);
    const bool horizontal = w.a.y == w.b.y;
    const auto join = [&](int a, int b) {
      const Node &p = nodes[static_cast<std::size_t>(a)], &q = nodes[static_cast<std::size_t>(b)];
      const auto l = static_cast<double>(std::abs(p.x - q.x) + std::abs(p.y - q.y));
      const double known = near ? near->wire(w.layer, {p.x, p.y}, {q.x, q.y}, um) : -1.0;
      s.tree.add_wire(id(a), id(b), static_cast<float>(l * r), static_cast<float>(known >= 0.0 ? known : l * c));
    };
    if (horizontal) {
      const Dbu lo = std::min(w.a.x, w.b.x), hi = std::max(w.a.x, w.b.x);
      auto it = std::lower_bound(by_y.begin(), by_y.end(), std::tuple(w.layer, w.a.y, lo), [&](int i, const auto& k) { return key_y(i) < k; });
      for (; it + 1 != by_y.end() && key_y(*(it + 1)) <= std::tuple(w.layer, w.a.y, hi); ++it) join(*it, *(it + 1));
    } else {
      const Dbu hi = std::max(w.a.y, w.b.y);
      for (auto i = static_cast<std::size_t>(find({w.layer, w.a.x, std::min(w.a.y, w.b.y)})); i + 1 < n && nodes[i + 1] <= Node{w.layer, w.a.x, hi}; ++i)
        join(static_cast<int>(i), static_cast<int>(i) + 1);
    }
  }
  for (const ViaShape& v : s.vias)
    for (int l = v.from; l < v.to; ++l) {
      const auto k = static_cast<std::size_t>(l);
      s.tree.add_wire(id(find({l, v.at.x, v.at.y})), id(find({l + 1, v.at.x, v.at.y})),
                      static_cast<float>(k < rc.via_res.size() ? rc.via_res[k] : rc.pin_res), 0.0f);
    }
  for (std::size_t i = 1; i < s.pins.size(); ++i) s.tree.add_cap(s.node[i], s.pins[i].cap[0], s.pins[i].cap[1]);
  if (!s.tree.solve(0.0f, load)) return false;
  elmore.resize((s.pins.size() - 1) * 2);
  for (std::size_t i = 1; i < s.pins.size(); ++i)
    for (int e = 0; e < 2; ++e) elmore[(i - 1) * 2 + static_cast<std::size_t>(e)] = s.tree.elmore(s.node[i], e);
  return true;
}

}  // namespace hermes
