#include "hermes/timing/layer_adherence.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <map>
#include <numeric>
#include <queue>
#include <tuple>

#include "hermes/db/geometry.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/timing/timing_model.hpp"

namespace hermes {

namespace {
constexpr double kLn2 = 0.69;
constexpr double kEps = 1e-6;

struct Node {
  int layer;
  Dbu x, y;
  auto operator<=>(const Node&) const = default;
};
/// A piece of wire between two nodes, or a via (length 0).
struct Edge {
  int a, b;
  int layer;          // Design::routing_layers() of a wire, -1 - cut of a via
  double length = 0;  // um
  bool on = false;    // on the layers of the net
  bool away = false;  // lost, but for what is close to a pin
  double lost = 0;
};
}  // namespace

LayerAdherence::LayerAdherence(const Design& design, const WireSource& wires, const StaEngine* sta, double climb) : design_(design), wires_(wires), sta_(sta), climb_(std::max(0.0, climb)) {
  const auto layers = design.routing_layers();
  for (int i = 0;; ++i) {
    const std::string_view name = wires.layer_name(i);
    if (name.empty()) break;
    const auto it = std::find_if(layers.begin(), layers.end(), [&](const RoutingLayer& l) { return l.name == name; });
    layer_.push_back(it == layers.end() ? i : static_cast<int>(it - layers.begin()));
  }
}

bool LayerAdherence::measure(Id net, NetAdherence& out) const {
  out = {};
  const Design& d = design_;
  if (net < 0 || static_cast<std::size_t>(net) >= d.num_nets()) return false;
  const Net& x = d.nets()[static_cast<std::size_t>(net)];
  if (x.removed || !x.has_layers()) return false;
  const TimingModel* const model = sta_ ? sta_->model() : nullptr;
  Id driver = model ? model->driver(net) : kInvalidId;
  if (driver == kInvalidId)
    for (Id p : d.net_pins(net))
      if (d.pin(p).dir == PinDir::Output) {
        driver = p;
        break;
      }
  if (driver == kInvalidId) return false;
  thread_local std::vector<WireSegment> wires;
  thread_local std::vector<ViaShape> vias;
  wires.clear();
  vias.clear();
  if (!wires_.net_wires(d, net, wires, vias)) return false;

  out.net = net;
  out.lo = x.min_layer;
  out.hi = x.max_layer;
  out.user = x.user_layers();
  if (sta_) out.slack = sta_->net_slack(net);
  const double um = d.dbu_per_micron() > 0 ? 1.0 / d.dbu_per_micron() : 0.001;
  const auto layers = d.routing_layers();
  const int hi = x.max_layer < 0 ? static_cast<int>(layers.size()) - 1 : int{x.max_layer};
  const auto layer = [&](int l) { return static_cast<std::size_t>(l) < layer_.size() ? layer_[static_cast<std::size_t>(l)] : l; };
  std::vector<int> mine[2];  // layers of the range: horizontal, vertical
  for (int l = std::max<int>(0, x.min_layer); l <= std::min(hi, static_cast<int>(layers.size()) - 1); ++l) mine[layers[static_cast<std::size_t>(l)].dir == LayerDir::Vertical].push_back(l);

  // Nodes: ends of wires and vias. A wire is cut at every node that lies on it.
  std::vector<Node> nodes;
  for (const WireSegment& w : wires) nodes.push_back({w.layer, w.a.x, w.a.y}), nodes.push_back({w.layer, w.b.x, w.b.y});
  for (const ViaShape& v : vias)
    for (int l = v.from; l <= v.to; ++l) nodes.push_back({l, v.at.x, v.at.y});
  std::sort(nodes.begin(), nodes.end());
  nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());
  const auto at = [](auto i) { return static_cast<std::size_t>(i); };
  const auto find = [&](const Node& k) { return static_cast<int>(std::lower_bound(nodes.begin(), nodes.end(), k) - nodes.begin()); };
  std::vector<int> by_y(nodes.size()), by_x(nodes.size());
  std::iota(by_y.begin(), by_y.end(), 0);
  by_x = by_y;
  const auto row = [&](int i) { return std::tuple(nodes[at(i)].layer, nodes[at(i)].y, nodes[at(i)].x); };
  std::sort(by_y.begin(), by_y.end(), [&](int a, int b) { return row(a) < row(b); });
  std::sort(by_x.begin(), by_x.end(), [&](int a, int b) { return std::pair(nodes[at(a)].x, a) < std::pair(nodes[at(b)].x, b); });
  std::vector<Edge> edges;
  for (const WireSegment& w : wires) {
    const bool vertical = w.a.x == w.b.x;
    const int l = layer(w.layer);
    const auto join = [&](int a, int b) {
      Edge& e = edges.emplace_back(Edge{a, b, l});
      e.length = static_cast<double>(std::abs(nodes[at(a)].x - nodes[at(b)].x) + std::abs(nodes[at(a)].y - nodes[at(b)].y)) * um;
      e.on = l >= x.min_layer && l <= hi;
      e.away = !e.on && !mine[vertical].empty();
    };
    if (vertical) {
      const int end = find({w.layer, w.a.x, std::max(w.a.y, w.b.y)});
      for (int i = find({w.layer, w.a.x, std::min(w.a.y, w.b.y)}); i < end; ++i) join(i, i + 1);
    } else {
      auto it = std::lower_bound(by_y.begin(), by_y.end(), std::tuple(w.layer, w.a.y, std::min(w.a.x, w.b.x)), [&](int i, const auto& k) { return row(i) < k; });
      const auto end = std::tuple(w.layer, w.a.y, std::max(w.a.x, w.b.x));
      for (; row(*it) < end; ++it) join(*it, *(it + 1));
    }
  }
  for (const ViaShape& v : vias)
    for (int l = v.from; l < v.to; ++l) edges.push_back({find({l, v.at.x, v.at.y}), find({l + 1, v.at.x, v.at.y}), -1 - l});

  // The pins: at the nearest node.
  const auto nearest = [&](Point p) {
    const auto it = std::lower_bound(by_x.begin(), by_x.end(), p.x, [&](int i, Dbu v) { return nodes[at(i)].x < v; });
    int best = by_x.front();
    Dbu least = std::numeric_limits<Dbu>::max();
    const auto look = [&](int i) {
      const Dbu dx = std::abs(nodes[at(i)].x - p.x), all = dx + std::abs(nodes[at(i)].y - p.y);
      if (dx > least) return false;
      if (all < least || (all == least && i < best)) best = i, least = all;
      return true;
    };
    for (auto j = it; j != by_x.end() && look(*j); ++j) {}
    for (auto j = it; j != by_x.begin() && look(*(j - 1)); --j) {}
    return best;
  };
  std::vector<Id> sinks;
  for (Id p : d.net_pins(net))
    if (p != driver) sinks.push_back(p);
  std::sort(sinks.begin(), sinks.end());
  std::vector<int> of(sinks.size());
  for (std::size_t i = 0; i < sinks.size(); ++i) of[i] = nearest(pin_location(d, sinks[i]));
  const int root = nearest(pin_location(d, driver));

  // The tree, from the driver.
  std::vector<std::size_t> begin(nodes.size() + 1, 0);
  for (const Edge& e : edges) ++begin[at(e.a) + 1], ++begin[at(e.b) + 1];
  std::partial_sum(begin.begin(), begin.end(), begin.begin());
  std::vector<int> touch(edges.size() * 2);
  {
    std::vector<std::size_t> to(begin.begin(), begin.end() - 1);
    for (std::size_t i = 0; i < edges.size(); ++i) touch[to[at(edges[i].a)]++] = static_cast<int>(i), touch[to[at(edges[i].b)]++] = static_cast<int>(i);
  }
  std::vector<int> up(nodes.size(), -2), order{root};  // edge to the driver
  up[at(root)] = -1;
  const auto other = [&](int e, int v) { return edges[at(e)].a == v ? edges[at(e)].b : edges[at(e)].a; };
  for (std::size_t q = 0; q < order.size(); ++q)
    for (std::size_t k = begin[at(order[q])]; k < begin[at(order[q]) + 1]; ++k)
      if (const int w = other(touch[k], order[q]); up[at(w)] == -2) up[at(w)] = touch[k], order.push_back(w);

  // Access: closer than the climb to a pin, along the wire.
  std::vector<double> near(nodes.size(), NetAdherence::kNever);
  {
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> todo;
    const auto reach = [&](int v, double r) {
      if (r < near[at(v)] && r <= climb_) near[at(v)] = r, todo.push({r, v});
    };
    reach(root, 0.0);
    for (int v : of) reach(v, 0.0);
    while (!todo.empty()) {
      const auto [r, v] = todo.top();
      todo.pop();
      if (r > near[at(v)]) continue;
      for (std::size_t k = begin[at(v)]; k < begin[at(v) + 1]; ++k)
        reach(other(touch[k], v), r + edges[at(touch[k])].length);
    }
  }
  const auto covered = [&](int v) { return std::max(0.0, climb_ - near[at(v)]); };  // 0 where no pin is near
  for (Edge& e : edges)
    if (e.away) e.lost = std::max(0.0, e.length - covered(e.a) - covered(e.b));

  // Down the tree.
  struct Way {
    double length = 0, kept = 0, lost = 0, first = NetAdherence::kNever;
  };
  std::vector<Way> way(nodes.size());
  for (std::size_t q = 1; q < order.size(); ++q) {
    const int v = order[q], u = other(up[at(v)], v);
    const Edge& e = edges[at(up[at(v)])];
    Way w = way[at(u)];
    if (e.lost > kEps && w.first == NetAdherence::kNever) w.first = w.length + std::min(e.length, covered(u));
    w.length += e.length;
    w.kept += e.on ? e.length : 0.0;
    w.lost += e.lost;
    way[at(v)] = w;
    out.length += e.length;
    out.kept += e.on ? e.length : 0.0;
    out.lost += e.lost;
    if (e.on && w.first == NetAdherence::kNever) out.from_driver += e.length;
    out.first_loss = std::min(out.first_loss, w.first);
  }
  out.paths.resize(sinks.size());
  for (std::size_t i = 0; i < sinks.size(); ++i) {
    NetAdherence::Path& p = out.paths[i];
    const Way& w = way[at(of[i])];
    const Point a = pin_location(d, driver), b = pin_location(d, sinks[i]);
    p = {sinks[i], w.length, static_cast<double>(std::abs(a.x - b.x) + std::abs(a.y - b.y)) * um, w.kept, w.lost, w.first};
    if (sta_) p.slack = sta_->pin_slack(sinks[i]);
  }

  // Elmore delay as it is, less the same with what is lost on the layers.
  // Both with the same vias.
  if (model && model->driver(net) == driver) {
    out.timed = true;
    std::vector<TimingModel::WireClass> rc(layers.size());
    for (std::size_t l = 0; l < layers.size(); ++l) rc[l] = model->wire_class(static_cast<int>(l), static_cast<int>(l));
    const Id cell = d.pin(driver).cell;
    const auto masters = d.cell_master_ids();
    const double drive = cell != kInvalidId && at(cell) < masters.size() && masters[at(cell)] != kInvalidId ? model->drive_resistance(masters[at(cell)]) : 0.0;
    std::vector<double> delay[2];
    if (out.lost > kEps)
      for (int ideal = 0; ideal < 2; ++ideal) {
        const auto values = [&](const Edge& e) {
          if (e.layer < 0 || at(e.layer) >= rc.size()) return std::pair(0.0, 0.0);
          double r = rc[at(e.layer)].res, c = rc[at(e.layer)].cap;
          const double part = ideal && e.length > 0 ? e.lost / e.length : 0.0;
          if (part > 0) {
            const auto& to = mine[layers[at(e.layer)].dir == LayerDir::Vertical];
            double rr = 0, cc = 0;
            for (int l : to) rr += rc[at(l)].res, cc += rc[at(l)].cap;
            r += part * (rr / static_cast<double>(to.size()) - r);
            c += part * (cc / static_cast<double>(to.size()) - c);
          }
          return std::pair(r * e.length, c * e.length);
        };
        std::vector<double> load(nodes.size(), 0.0);
        for (std::size_t i = 0; i < sinks.size(); ++i) {
          const auto c = model->pin_cap(sinks[i]);
          load[at(of[i])] += 0.5 * (c[0] + c[1]);
        }
        for (std::size_t q = order.size(); q-- > 1;) {
          const int v = order[q];
          load[at(other(up[at(v)], v))] += load[at(v)] + values(edges[at(up[at(v)])]).second;
        }
        auto& t = delay[ideal];
        t.assign(nodes.size(), 0.0);
        t[at(root)] = drive * load[at(root)];
        // Vias: from pin_res, the way up to a layer.
        const auto cut = [&](int c) { return c + 1 < static_cast<int>(rc.size()) && c >= 1 ? std::max(0.0, rc[at(c + 1)].pin_res - rc[at(c)].pin_res) : 0.0; };
        for (std::size_t q = 1; q < order.size(); ++q) {
          const int v = order[q];
          const Edge& e = edges[at(up[at(v)])];
          const auto [r, c] = values(e);
          t[at(v)] = t[at(other(up[at(v)], v))] + (e.layer < 0 ? cut(layer(-1 - e.layer)) : r) * (load[at(v)] + 0.5 * c);
        }
      }
    if (!delay[0].empty())
      for (std::size_t i = 0; i < sinks.size(); ++i) out.paths[i].delay_lost = kLn2 * (delay[0][at(of[i])] - delay[1][at(of[i])]);
  }
  for (std::size_t i = 0; i < out.paths.size(); ++i) {
    const auto much = [&](std::size_t k) { return std::pair(out.paths[k].delay_lost, out.paths[k].lost); };
    if (out.worst < 0 || much(i) > much(at(out.worst))) out.worst = static_cast<int>(i);
  }
  return true;
}

LayerAdherenceReport layer_adherence(const Design& design, const LayerAdherence& meter) {
  LayerAdherenceReport r;
  r.climb = meter.climb();
  std::vector<Id> nets;
  for (std::size_t n = 0; n < design.num_nets(); ++n)
    if (const Net& x = design.nets()[n]; !x.removed && x.has_layers() && design.net_pins(static_cast<Id>(n)).size() > 1) nets.push_back(static_cast<Id>(n));
  std::vector<NetAdherence> all(nets.size());
  par::parallel_for(0, nets.size(), 16, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t i = lo; i < hi; ++i) meter.measure(nets[i], all[i]);
  });
  std::map<std::tuple<bool, int, int>, LayerAdherenceReport::Group> groups;
  for (std::size_t i = 0; i < nets.size(); ++i) {
    const Net& x = design.nets()[static_cast<std::size_t>(nets[i])];
    auto& g = groups[{x.user_layers(), x.min_layer, x.max_layer}];
    g.lo = x.min_layer, g.hi = x.max_layer, g.user = x.user_layers();
    ++g.nets;
    NetAdherence& a = all[i];
    if (a.net == kInvalidId) {
      ++g.not_routed;
      continue;
    }
    g.kept += a.kept, g.lost += a.lost, g.access += a.access(), g.from_driver += a.from_driver;
    g.below_90 += a.share() < 0.9;
    g.below_50 += a.share() < 0.5;
    r.timed = r.timed || a.timed;
    r.nets.push_back(std::move(a));
  }
  for (auto& [k, g] : groups) r.groups.push_back(g);
  std::sort(r.nets.begin(), r.nets.end(), [](const NetAdherence& a, const NetAdherence& b) {
    return std::tuple(-a.delay_lost(), -a.lost, a.net) < std::tuple(-b.delay_lost(), -b.lost, b.net);
  });
  return r;
}

namespace {
std::string range_name(const Design& d, int lo, int hi) {
  const auto layers = d.routing_layers();
  const auto name = [&](int l) { return static_cast<std::size_t>(l) < layers.size() ? layers[static_cast<std::size_t>(l)].name : std::to_string(l); };
  return (lo < 0 ? std::string("lowest") : name(lo)) + "-" + (hi < 0 ? std::string("highest") : name(hi));
}
std::string number(double v, int digits = 1) { return std::isfinite(v) ? std::format("{:.{}f}", v, digits) : "-"; }
std::string pin_text(const Design& d, Id p) {
  const Id c = d.pin(p).cell;
  return (c == kInvalidId ? std::string() : std::string(d.cell_name(c)) + "/") + std::string(d.pin_name(p));
}
}  // namespace

std::string layer_adherence_text(const Design& d, const LayerAdherenceReport& r, std::size_t count) {
  if (r.groups.empty()) return "layer adherence: no net has a range of layers";
  std::string t = std::format("layer adherence (wire closer than {:.2f} um to a pin is access, not a loss)\n", r.climb);
  t += std::format("{:<14}{:>8}{:>8}{:>11}{:>9}{:>9}{:>13}{:>11}{:>11}{:>11}{:>11}\n", "layers", "from", "nets", "not routed", "kept", "lost um", "from driver", "access um", "kept <90%", "kept <50%", "wire um");
  for (const auto& g : r.groups)
    t += std::format("{:<14}{:>8}{:>8}{:>11}{:>8.1f}%{:>9.1f}{:>12.1f}%{:>11.1f}{:>11}{:>11}{:>11.1f}\n", range_name(d, g.lo, g.hi), g.user ? "user" : "hermes", g.nets, g.not_routed, 100 * g.share(), g.lost,
                     100 * g.driver_share(), g.access, g.below_90, g.below_50, g.kept + g.lost + g.access);
  std::size_t shown = 0;
  for (const NetAdherence& n : r.nets) {
    if (shown == count) break;
    if (!(n.lost > kEps) || n.worst < 0) continue;
    if (shown++ == 0) t += std::format("worst nets by {} lost\n{:>9}{:>9}{:>8}{:>13}{:>12}{:>10}{:>10}  {}\n", n.timed ? "delay" : "wire", "delay ps", "slack ps", "kept", "from driver", "1st loss um", "lost um", "wire um", "net, sink");
    const auto& p = n.paths[static_cast<std::size_t>(n.worst)];
    t += std::format("{:>9}{:>9}{:>7.1f}%{:>12.1f}%{:>12}{:>10.1f}{:>10.1f}  {}{}, {}\n", n.timed ? number(p.delay_lost, 2) : "-", number(p.slack), 100 * n.share(), 100 * n.driver_share(), number(n.first_loss), n.lost,
                     n.length, d.net_name(n.net), n.user ? " (user)" : "", pin_text(d, p.sink));
  }
  if (shown == 0) t += "no wire lost\n";
  t.pop_back();
  return t;
}

std::string layer_adherence_text(const Design& d, const NetAdherence& n) {
  if (n.net == kInvalidId) return "no layers, or no routes that fit";
  std::string t = std::format("net {}, layers {} from {}: {:.1f}% kept, {:.1f}% from the driver on; {:.1f} um wire, {:.1f} lost, {:.1f} access; first loss at {} um; slack {} ps\n", d.net_name(n.net),
                              range_name(d, n.lo, n.hi), n.user ? "the user" : "hermes", 100 * n.share(), 100 * n.driver_share(), n.length, n.lost, n.access(), number(n.first_loss), number(n.slack));
  t += std::format("{:>9}{:>9}{:>8}{:>12}{:>10}{:>10}{:>11}  {}\n", "delay ps", "slack ps", "kept", "1st loss um", "lost um", "path um", "direct um", "sink");
  std::vector<const NetAdherence::Path*> v;
  for (const auto& p : n.paths) v.push_back(&p);
  std::stable_sort(v.begin(), v.end(), [](const auto* a, const auto* b) { return std::pair(-a->delay_lost, -a->lost) < std::pair(-b->delay_lost, -b->lost); });
  for (const auto* p : v)
    t += std::format("{:>9}{:>9}{:>7.1f}%{:>12}{:>10.1f}{:>10.1f}{:>11.1f}  {}\n", n.timed ? number(p->delay_lost, 2) : "-", number(p->slack), 100 * p->share(), number(p->first_loss), p->lost, p->length, p->direct, pin_text(d, p->sink));
  t.pop_back();
  return t;
}

}  // namespace hermes
