// buffer: van Ginneken's dynamic programming over the net's Steiner tree with
// linear delays gives a few good trees of buffers for each net, and buffers in
// front of the sinks that can wait give some more; the best one by the real
// tables wins. remove_buffers: a buffer out, its sinks back on the net in front.

#include <array>
#include <cmath>
#include <format>

#include "opt/what_if.hpp"
#include "route/net_tree.hpp"

namespace hermes::opt {

namespace {

constexpr double kLn2 = 0.69;

double latest(const Signal& s) {
  double a = -std::numeric_limits<double>::infinity();
  for (float v : s.arrival)
    if (std::isfinite(v)) a = std::max(a, static_cast<double>(v));
  return a;
}

/// Net tree in steps short enough to put buffers between, root first.
struct Tree {
  struct Node {
    Point at;
    int parent = -1;
    double um = 0.0;   ///< To the parent.
  };
  std::vector<Node> nodes;
  std::vector<int> of_pin;

  void build(const OptContext& c, const NetPins& net, double step_um) {
    nodes.clear();
    const Point o = net.at[0].at;
    std::vector<TreePoint> pts;
    std::vector<int> point(net.pins.size(), 0);
    for (std::size_t i = 0; i < net.pins.size(); ++i) {
      const TreePoint p{static_cast<int>(net.at[i].at.x - o.x), static_cast<int>(net.at[i].at.y - o.y)};
      const auto it = std::find(pts.begin(), pts.end(), p);
      point[i] = static_cast<int>(it - pts.begin());
      if (it == pts.end()) pts.push_back(p);
    }
    const NetTree t = steiner_tree(pts);
    std::vector<std::vector<int>> next(t.pts.size());
    for (const auto& [a, b] : t.edges) {
      next[static_cast<std::size_t>(a)].push_back(b);
      next[static_cast<std::size_t>(b)].push_back(a);
    }
    std::vector<int> node(t.pts.size(), -1), todo{0};
    nodes.push_back({o});
    node[0] = 0;
    for (std::size_t k = 0; k < todo.size(); ++k) {
      const auto v = static_cast<std::size_t>(todo[k]);
      for (int w : next[v]) {
        const auto u = static_cast<std::size_t>(w);
        if (node[u] >= 0) continue;
        const TreePoint a = t.pts[v], b = t.pts[u];
        const long long dx = b.x - a.x, dy = b.y - a.y, len = std::llabs(dx) + std::llabs(dy);
        const int parts = std::max(1, static_cast<int>(std::ceil(static_cast<double>(len) * c.um / step_um)));
        int up = node[v];
        for (int q = 1; q <= parts; ++q) {
          const long long s = len * q / parts, h = std::min(s, std::llabs(dx)), vert = s - h;
          Node n;
          n.at = {o.x + a.x + (dx < 0 ? -h : h), o.y + a.y + (dy < 0 ? -vert : vert)};
          n.parent = up;
          n.um = static_cast<double>(len) * c.um / parts;
          up = static_cast<int>(nodes.size());
          nodes.push_back(n);
        }
        node[u] = up;
        todo.push_back(w);
      }
    }
    of_pin.resize(net.pins.size());
    for (std::size_t i = 0; i < net.pins.size(); ++i) of_pin[i] = node[static_cast<std::size_t>(point[i])];
  }
};

/// The net with these buffers in it, by the tables. False: a buffer has too much load.
bool with_buffers(const OptContext& c, const NetPins& net, const TimingModel::WireClass& cls, const std::vector<NewBuffer>& bufs, double target, Slacks& out, double& length) {
  const TimingModel& m = *c.model;
  // Who drives each sink: index into bufs + 1.
  std::vector<int> by(net.pins.size(), 0);
  std::vector<std::pair<Id, int>> moved;
  for (std::size_t b = 0; b < bufs.size(); ++b)
    for (Id p : bufs[b].sinks) moved.push_back({p, static_cast<int>(b) + 1});
  std::sort(moved.begin(), moved.end());
  for (std::size_t i = 1; i < net.pins.size(); ++i) {
    const auto it = std::lower_bound(moved.begin(), moved.end(), std::pair{net.pins[i], 0});
    if (it != moved.end() && it->first == net.pins[i]) by[i] = it->second;
  }
  std::vector<Signal> in(bufs.size());
  std::vector<TimingModel::NetPin> at;
  std::vector<int> what;  // sink index, or -1 - buffer
  TimingModel::Wires w;
  Signal drv, s;
  out = {};
  length = 0.0;
  for (std::size_t k = 0; k <= bufs.size(); ++k) {
    const TimingModel::Buffer* cell = nullptr;
    at.clear();
    what.clear();
    if (k == 0) {
      at.push_back(net.at[0]);
    } else {
      for (const auto& b : c.buffers)
        if (b.cell.master == bufs[k - 1].master) cell = &b.cell;
      if (!cell) return false;
      at.push_back({bufs[k - 1].at, {}});
    }
    for (std::size_t i = 1; i < net.pins.size(); ++i)
      if (by[i] == static_cast<int>(k)) at.push_back(net.at[i]), what.push_back(static_cast<int>(i));
    for (std::size_t b = k; b < bufs.size(); ++b)
      if (bufs[b].parent + 1 == static_cast<int>(k)) {
        for (const auto& x : c.buffers)
          if (x.cell.master == bufs[b].master) at.push_back({bufs[b].at, x.cell.cap});
        what.push_back(-1 - static_cast<int>(b));
      }
    if (what.empty()) return false;
    m.wires(at, cls, w);
    length += w.length;
    if (cell && std::max(w.load.total(0), w.load.total(1)) > m.max_load(cell->master)) return false;
    if (!(cell ? m.drive(*cell, in[k - 1], w.load, drv) : m.drive(net.pins[0], kInvalidId, {}, w.load, drv))) return false;
    for (std::size_t i = 0; i < what.size(); ++i) {
      m.at_sink(drv, &w.tau[i * 2], s);
      if (what[i] >= 0) out.add(m, net.pins[static_cast<std::size_t>(what[i])], s, target);
      else in[static_cast<std::size_t>(-1 - what[i])] = s;
    }
  }
  return true;
}

class Buffering : public OptOperation {
 public:
  bool for_timing() const override { return true; }
  bool targets_nets() const override { return true; }

  std::vector<Id> targets(const OptContext& c) const override {
    std::vector<Id> out;
    if (c.buffers.empty()) return out;
    for (std::size_t n = 0; n < c.design.num_nets(); ++n) {
      const Net& x = c.design.nets()[n];
      if (x.removed || c.model->driver(static_cast<Id>(n)) == kInvalidId) continue;
      const std::size_t pins = c.design.net_pins(static_cast<Id>(n)).size();
      if (pins >= 2 && pins <= 1000 && c.sta->net_slack(static_cast<Id>(n)) < c.options.target_slack) out.push_back(static_cast<Id>(n));
    }
    return out;
  }

  bool evaluate(const OptContext& c, Id id, OptChange& best) const override {
    NetPins net;
    if (!net.read(c, id)) return false;
    const TimingModel& m = *c.model;
    const TimingModel::WireClass cls = wires_of(c, id);
    TimingModel::Wires w;
    Signal drv, s;
    Slacks was;
    if (!as_it_is(c, net, cls, w, drv, was)) return false;
    double real = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < net.pins.size(); ++i) real = std::min(real, c.sta->pin_slack(net.pins[i]));
    const double target = target_for(c, was.worst, real);
    if (target > c.options.target_slack) was = sinks_of(m, net, w, drv, target);
    if (was.negative >= 0) return false;
    std::vector<double> slack(net.pins.size(), 0.0);
    double length = 0.0;
    for (std::size_t i = 1; i < net.pins.size(); ++i) {
      m.at_sink(drv, &w.tau[(i - 1) * 2], s);
      slack[i] = m.slack(net.pins[i], s);
      length = std::max(length, static_cast<double>(std::abs(net.at[i].at.x - net.at[0].at.x) + std::abs(net.at[i].at.y - net.at[0].at.y)) * c.um);
    }

    best.score = 0.0;
    std::vector<NewBuffer> bufs;
    const auto consider = [&] {
      if (bufs.empty()) return;
      double area = 0.0;
      for (NewBuffer& b : bufs) {
        b.at = c.free_spot(b.at);
        area += c.area_of(b.master);
      }
      Slacks is;
      double wire;
      if (!with_buffers(c, net, cls, bufs, target, is, wire)) return;
      wire -= w.length;
      if (is.worst < was.worst - 0.05f && is.worst < target) return;
      const double score = is.negative - was.negative - c.options.area_price * area - c.options.wire_price * wire - c.options.buffer_price * static_cast<double>(bufs.size());
      if (score <= best.score) return;
      best.score = score;
      best.area = area;
      best.wire = wire;
      best.buffers = bufs;
    };
    isolate(c, net, slack, target, bufs, consider);
    if (net.sinks() <= static_cast<std::size_t>(std::max(1, c.options.max_fanout))) trees(c, net, cls, w, slack, drv, length, bufs, consider);
    if (best.score <= 0) return false;
    best.nets = {id};
    return true;
  }

  void apply(OptContext& c, const OptChange& x) override {
    Design& d = c.design;
    const Net old = d.nets()[idx(x.target)];
    if (old.layers_by == LayersBy::GivenUp) d.set_net_layers(x.target, -1, -1);  // it is another net now
    std::vector<Id> nets;
    for (const NewBuffer& b : x.buffers) {
      const TimingModel::Buffer* cell = nullptr;
      for (const auto& q : c.buffers)
        if (q.cell.master == b.master) cell = &q.cell;
      std::string name, out;
      do {
        name = std::format("opt_buf_{}", c.fresh);
        out = std::format("opt_net_{}", c.fresh++);
      } while (d.find_cell(name) != kInvalidId || d.find_net(out) != kInvalidId);
      const auto* m = d.library()->find(b.master);
      const Id i = d.add_library_cell(name, b.master, {b.at.x - m->width / 2, b.at.y - m->height / 2}, Orient::N);
      const Id n = d.add_net(out);
      if (old.has_layers()) d.set_net_layers(n, old.min_layer, old.max_layer, old.layers_by);
      nets.push_back(n);
      const std::vector<Id> pins(d.cell_pins(i).begin(), d.cell_pins(i).end());
      for (Id p : pins) {
        const Id pin = d.pin_name_ids()[idx(p)];
        if (pin == cell->in) d.connect_pin(p, b.parent < 0 ? x.target : nets[static_cast<std::size_t>(b.parent)]);
        else if (pin == cell->out) d.connect_pin(p, n);
      }
      for (Id p : b.sinks) d.reconnect_pin(p, n);
    }
  }

 private:
  /// One buffer in front of the sinks with the most slack.
  template <class Fn>
  static void isolate(const OptContext& c, const NetPins& net, const std::vector<double>& slack, double target, std::vector<NewBuffer>& bufs, Fn&& consider) {
    const std::size_t n = net.sinks();
    if (n < 2) return;
    std::vector<std::size_t> order(n);
    for (std::size_t i = 0; i < n; ++i) order[i] = i + 1;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return slack[a] != slack[b] ? slack[a] < slack[b] : a < b; });
    std::size_t fails = 0;
    while (fails < n && slack[order[fails]] < target) ++fails;
    std::array<std::size_t, 5> cut{1, fails, n / 4, n / 2, 3 * n / 4};
    std::sort(cut.begin(), cut.end());
    for (std::size_t k = 0; k < cut.size(); ++k) {
      if (cut[k] == 0 || cut[k] >= n || (k > 0 && cut[k] == cut[k - 1])) continue;
      Rect box{net.at[order[cut[k]]].at.x, net.at[order[cut[k]]].at.y, net.at[order[cut[k]]].at.x, net.at[order[cut[k]]].at.y};
      std::vector<Id> pins;
      for (std::size_t i = cut[k]; i < n; ++i) {
        const Point p = net.at[order[i]].at;
        box = {std::min(box.xlo, p.x), std::min(box.ylo, p.y), std::max(box.xhi, p.x), std::max(box.yhi, p.y)};
        pins.push_back(net.pins[order[i]]);
      }
      const Point o = net.at[0].at, near{std::clamp(o.x, box.xlo, box.xhi), std::clamp(o.y, box.ylo, box.yhi)};
      for (const auto& b : c.buffers)
        for (const Point at : {near, Point{(near.x + o.x) / 2, (near.y + o.y) / 2}}) {
          bufs.assign(1, {b.cell.master, at, -1, pins});
          consider();
          if (near.x == o.x && near.y == o.y) break;
        }
    }
  }

  struct Way {
    float cap = 0.0f, time = 0.0f;  ///< Load, and time left at the best driver there.
    int a = -1, b = -1;             ///< What it is made of.
    short buffer = -1, count = 0;
    int node = 0;
  };

  template <class Fn>
  static void trees(const OptContext& c, const NetPins& net, const TimingModel::WireClass& cls, const TimingModel::Wires& w, const std::vector<double>& slack,
                    const Signal& now, double length, std::vector<NewBuffer>& bufs, Fn&& consider) {
    const TimingModel& m = *c.model;
    // The driver as a resistance.
    DriverLoad half = w.load;
    for (int e = 0; e < 2; ++e) half.c_near[e] *= 0.5f, half.c_far[e] *= 0.5f;
    Signal s;
    if (!m.drive(net.pins[0], kInvalidId, {}, half, s)) return;
    const double less = 0.25 * (w.load.total(0) + w.load.total(1));
    const double drive = less > 0 ? std::max(0.0, latest(now) - latest(s)) / less : 0.0;
    if (!std::isfinite(drive)) return;

    Tree t;
    t.build(c, net, std::max({length / 16.0, 1.0}));
    const std::size_t N = t.nodes.size();
    std::vector<std::vector<int>> pins(N);
    for (std::size_t i = 1; i < net.pins.size(); ++i) pins[static_cast<std::size_t>(t.of_pin[i])].push_back(static_cast<int>(i));
    std::vector<Way> all;
    std::vector<std::vector<int>> at(N);
    const auto prune = [&](std::vector<int>& v) {
      std::sort(v.begin(), v.end(), [&](int x, int y) {
        const Way &a = all[static_cast<std::size_t>(x)], &b = all[static_cast<std::size_t>(y)];
        return a.cap != b.cap ? a.cap < b.cap : a.time != b.time ? a.time > b.time : x < y;
      });
      std::size_t k = 0;
      float top = -std::numeric_limits<float>::infinity();
      for (int x : v)
        if (all[static_cast<std::size_t>(x)].time > top) top = all[static_cast<std::size_t>(x)].time, v[k++] = x;
      v.resize(k);
      constexpr std::size_t kMost = 24;
      if (k > kMost) {
        for (std::size_t i = 0; i < kMost; ++i) v[i] = v[i * (k - 1) / (kMost - 1)];
        v.resize(kMost);
      }
    };
    const auto join = [&](std::vector<int>& into, const std::vector<int>& more, std::size_t node) {
      if (into.empty()) {
        into = more;
        return;
      }
      std::vector<int> both;
      for (int x : into)
        for (int y : more) {
          const Way a = all[static_cast<std::size_t>(x)], b = all[static_cast<std::size_t>(y)];
          both.push_back(static_cast<int>(all.size()));
          all.push_back({a.cap + b.cap, std::min(a.time, b.time), x, y, -1, static_cast<short>(a.count + b.count), static_cast<int>(node)});
        }
      into = std::move(both);
      prune(into);
    };
    for (std::size_t v = N; v-- > 0;) {  // children come after their parent
      std::vector<int>& here = at[v];
      for (int i : pins[v]) {
        const auto k = static_cast<std::size_t>(i);
        Way x;
        x.cap = std::max(net.at[k].cap[0], net.at[k].cap[1]);
        // With the delay of the wire as it is, which the tree adds again.
        x.time = static_cast<float>(slack[k] + kLn2 * std::max(w.tau[(k - 1) * 2], w.tau[(k - 1) * 2 + 1]));
        x.node = -1 - i;
        const int id = static_cast<int>(all.size());
        all.push_back(x);
        join(here, {id}, v);
      }
      if (here.empty()) continue;  // only a root without sinks
      if (v == 0) break;
      const std::size_t n = here.size();
      for (std::size_t b = 0; b < c.buffers.size(); ++b) {
        const auto& q = c.buffers[b];
        int from = -1;
        double top = -std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < n; ++k) {
          const Way& x = all[static_cast<std::size_t>(here[k])];
          const double time = x.time - q.fixed - q.per_load * x.cap - 0.2;  // a little against buffers for nothing
          if (x.cap <= q.max_load && time > top) top = time, from = here[k];
        }
        if (from < 0) continue;
        const auto count = static_cast<short>(all[static_cast<std::size_t>(from)].count + 1);
        here.push_back(static_cast<int>(all.size()));
        all.push_back({static_cast<float>(q.cap), static_cast<float>(top), from, -1, static_cast<short>(b), count, static_cast<int>(v)});
      }
      prune(here);
      const double res = t.nodes[v].um * cls.res, cap = t.nodes[v].um * cls.cap;
      std::vector<int> up;
      for (int x : here) {
        Way y = all[static_cast<std::size_t>(x)];
        y.time -= static_cast<float>(kLn2 * res * (0.5 * cap + y.cap));
        y.cap += static_cast<float>(cap);
        y.a = x;
        y.b = y.buffer = -1;
        up.push_back(static_cast<int>(all.size()));
        all.push_back(y);
      }
      join(at[static_cast<std::size_t>(t.nodes[v].parent)], up, static_cast<std::size_t>(t.nodes[v].parent));
      here.clear();
      here.shrink_to_fit();
    }
    std::vector<int> ways = at[0];
    const auto value = [&](int x) { return all[static_cast<std::size_t>(x)].time - drive * all[static_cast<std::size_t>(x)].cap; };
    std::sort(ways.begin(), ways.end(), [&](int a, int b) { return value(a) != value(b) ? value(a) > value(b) : a < b; });
    if (ways.size() > 8) ways.resize(8);
    std::vector<std::pair<int, int>> todo;
    for (int root : ways) {
      if (all[static_cast<std::size_t>(root)].count == 0) continue;
      bufs.clear();
      todo.assign(1, {root, -1});
      while (!todo.empty()) {
        auto [k, under] = todo.back();
        todo.pop_back();
        const Way& x = all[static_cast<std::size_t>(k)];
        if (x.buffer >= 0) {
          bufs.push_back({c.buffers[static_cast<std::size_t>(x.buffer)].cell.master, t.nodes[static_cast<std::size_t>(x.node)].at, under, {}});
          under = static_cast<int>(bufs.size()) - 1;
        }
        if (x.a < 0 && x.b < 0) {
          if (under >= 0) bufs[static_cast<std::size_t>(under)].sinks.push_back(net.pins[static_cast<std::size_t>(-1 - x.node)]);
          continue;
        }
        if (x.a >= 0) todo.push_back({x.a, under});
        if (x.b >= 0) todo.push_back({x.b, under});
      }
      consider();
    }
  }
};

class Unbuffering : public OptOperation {
 public:
  bool for_timing() const override { return false; }
  bool targets_nets() const override { return false; }

  std::vector<Id> targets(const OptContext& c) const override {
    const Design& d = c.design;
    std::vector<std::uint8_t> is(d.master_names().size(), 0);
    for (const auto& b : c.model->buffers()) is[idx(b.master)] = 1;
    std::vector<Id> out;
    const auto masters = d.cell_master_ids();
    for (std::size_t i = 0; i < std::min(d.num_cells(), masters.size()); ++i)
      if (const Cell& x = d.cells()[i]; !x.removed && !x.fixed && masters[i] != kInvalidId && is[idx(masters[i])]) out.push_back(static_cast<Id>(i));
    return out;
  }

  static bool nets_of(const OptContext& c, Id cell, Id& from, Id& to, Id& in) {
    from = to = in = kInvalidId;
    for (Id p : c.design.cell_pins(cell)) {
      const Id n = c.design.pin(p).net;
      if (n == kInvalidId) continue;
      if (c.model->driver(n) == p) to = n;
      else if (c.model->driver(n) != kInvalidId) from = n, in = p;
    }
    return from != kInvalidId && to != kInvalidId && from != to;
  }

  bool evaluate(const OptContext& c, Id cell, OptChange& best) const override {
    const Design& d = c.design;
    const TimingModel& m = *c.model;
    Id from, to, in;
    if (!nets_of(c, cell, from, to, in)) return false;
    if (c.fixed_wires && (c.fixed_wires(from) || c.fixed_wires(to))) return false;
    // The net behind goes: not if the user gave it layers that the one in front does not have.
    if (const Net &x = d.nets()[idx(from)], &y = d.nets()[idx(to)]; y.user_layers() && !(x.user_layers() && x.min_layer == y.min_layer && x.max_layer == y.max_layer)) return false;
    // A net on a pin of the design keeps its name.
    for (Id p : d.net_pins(to))
      if (d.pin(p).cell == kInvalidId) return false;
    NetPins a, b;
    if (!a.read(c, from) || !b.read(c, to) || a.sinks() + b.sinks() > 1000) return false;
    const auto cls = wires_of(c, from);
    TimingModel::Wires w;
    Signal drv, s;
    Slacks was;
    m.wires(a.at, cls, w);
    double wire = -w.length;
    if (!m.drive(a.pins[0], kInvalidId, {}, w.load, drv)) return false;
    Signal at_in;
    for (std::size_t i = 1; i < a.pins.size(); ++i) {
      m.at_sink(drv, &w.tau[(i - 1) * 2], s);
      if (a.pins[i] == in) at_in = s;
      else was.add(m, a.pins[i], s, c.options.target_slack);
    }
    m.wires(b.at, wires_of(c, to), w);
    wire -= w.length;
    const TimingModel::Changed changed{in, &at_in};
    if (!m.drive(b.pins[0], kInvalidId, {&changed, 1}, w.load, drv)) return false;
    const Slacks behind = sinks_of(m, b, w, drv, c.options.target_slack);
    was.negative += behind.negative;
    was.worst = std::min(was.worst, behind.worst);
    // Without it.
    NetPins all;
    for (std::size_t i = 0; i < a.pins.size(); ++i)
      if (a.pins[i] != in) all.pins.push_back(a.pins[i]), all.at.push_back(a.at[i]);
    all.pins.insert(all.pins.end(), b.pins.begin() + 1, b.pins.end());
    all.at.insert(all.at.end(), b.at.begin() + 1, b.at.end());
    m.wires(all.at, cls, w);
    wire += w.length;
    if (const Id x = d.pin(all.pins[0]).cell; x != kInvalidId)
      if (const Id master = d.cell_master_ids()[idx(x)]; master != kInvalidId && std::max(w.load.total(0), w.load.total(1)) > m.max_load(master)) return false;
    if (!m.drive(all.pins[0], kInvalidId, {}, w.load, drv)) return false;
    const Slacks is = sinks_of(m, all, w, drv, c.options.target_slack);
    if (!affordable(c.options, was, is)) return false;
    const Cell& x = d.cells()[idx(cell)];
    const double area = static_cast<double>(x.width) * static_cast<double>(x.height) * c.um * c.um;
    best.area = -area;
    best.wire = wire;
    // In um^2: the area saved less what the wire is worth.
    best.score = area + is.negative - was.negative - (c.options.area_price > 0 ? c.options.wire_price / c.options.area_price * wire : 0.0);
    best.nets = {from, to};
    return best.score > 0;
  }

  void apply(OptContext& c, const OptChange& x) override {
    Design& d = c.design;
    const std::vector<Id> pins(d.net_pins(x.nets[1]).begin(), d.net_pins(x.nets[1]).end());
    for (Id p : pins)
      if (d.pin(p).cell != x.target) d.reconnect_pin(p, x.nets[0]);
    d.remove_cell(x.target);
    d.remove_net(x.nets[1]);
  }
};

}  // namespace

void register_buffering() {
  register_opt_operation("buffer", "buffers in slow nets and in front of sinks that can wait", [] { return std::make_unique<Buffering>(); });
  register_opt_operation("remove_buffers", "buffers out where the timing allows it", [] { return std::make_unique<Unbuffering>(); });
}

}  // namespace hermes::opt
