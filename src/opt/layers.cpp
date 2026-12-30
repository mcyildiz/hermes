// assign_layers: a range of fast routing layers (Net::min_layer, max_layer)
// for nets that need it, where the congestion map has room for them.
// release_layers: those nets back to any layer, if they do not need them or
// if their routes do not keep to them; ranges from the user stay. And how fast each pair of layers is.

#include <cmath>
#include <format>

#include "opt/what_if.hpp"
#include "route/net_tree.hpp"

namespace hermes::opt {

namespace {

constexpr double kLn2 = 0.69;

class AssignLayers : public OptOperation {
 public:
  bool for_timing() const override { return true; }
  bool targets_nets() const override { return true; }
  bool needs_usage() const override { return true; }

  std::vector<Id> targets(const OptContext& c) const override {
    std::vector<Id> out;
    if (!c.usage || c.groups.empty()) return out;
    for (std::size_t n = 0; n < c.design.num_nets(); ++n) {
      const Net& x = c.design.nets()[n];
      if (!x.removed && !x.has_layers() && x.layers_by != LayersBy::GivenUp && c.model->driver(static_cast<Id>(n)) != kInvalidId && c.sta->net_slack(static_cast<Id>(n)) < c.options.target_slack &&
          c.design.net_pins(static_cast<Id>(n)).size() <= 1000)
        out.push_back(static_cast<Id>(n));
    }
    return out;
  }

  bool evaluate(const OptContext& c, Id id, OptChange& best) const override {
    thread_local NetPins net;
    if (!net.read(c, id) || net.sinks() == 0) return false;
    Rect box{net.at[0].at.x, net.at[0].at.y, net.at[0].at.x, net.at[0].at.y};
    for (const auto& p : net.at) box = {std::min(box.xlo, p.at.x), std::min(box.ylo, p.at.y), std::max(box.xhi, p.at.x), std::max(box.yhi, p.at.y)};
    // Within a GCell the router has no say.
    const BinGrid& g = c.usage->grid;
    if (g.bin_of({box.xlo, box.ylo}) == g.bin_of({box.xhi, box.yhi})) return false;
    TimingModel::Wires w;
    Signal drv;
    Slacks was;
    if (!as_it_is(c, net, wires_of(c, id), w, drv, was) || was.negative >= 0) return false;
    // Its route may do better or worse than the estimate: the range must beat both.
    Slacks real;
    for (std::size_t i = 1; i < net.pins.size(); ++i) real.add(static_cast<float>(c.sta->pin_slack(net.pins[i])), c.options.target_slack);
    if (real.negative >= 0) return false;
    was.negative = std::max(was.negative, real.negative);
    was.worst = std::max(was.worst, real.worst);
    best.score = 0.0;
    const double price = c.options.layer_price * static_cast<double>(box.width() + box.height()) * c.um;
    for (std::size_t k = 0; k < std::min(c.groups.size(), static_cast<std::size_t>(c.options.layer_groups)); ++k) {
      Slacks is;
      const LayerGroup& q = c.groups[k];
      if (!as_it_is(c, net, c.model->wire_class(q.lo, q.hi), w, drv, is)) continue;
      const double score = is.negative - was.negative - price;
      if (score <= best.score || is.worst < was.worst) continue;
      best.score = score;
      best.lo = q.lo;
      best.hi = q.hi;
    }
    best.nets = {id};
    return best.score > 0;
  }

  void begin_batch(OptContext& c) override {
    // Until there is a new map the nets of earlier batches count on top of it.
    if (c.usage != map_) {
      map_ = c.usage;
      more_.assign(map_->demand.size(), {});
    }
  }

  /// Room in the GCells the net would go through, on the layers of the group?
  bool reserve(OptContext& c, const OptChange& x) override {
    const RouteUsage3D& u = *c.usage;
    std::vector<TreePoint> pts;
    for (Id p : c.design.net_pins(x.target)) {
      const auto [ix, iy] = u.grid.bin_of(pin_location(c.design, p));
      if (const TreePoint q{ix, iy}; std::find(pts.begin(), pts.end(), q) == pts.end()) pts.push_back(q);
    }
    const NetTree t = pts.size() <= 64 ? steiner_tree(pts) : spanning_tree(pts);
    const auto free = [&](LayerDir dir, std::size_t bin) {
      double cap = 0.0, use = 0.0;
      for (int l = x.lo; l <= x.hi; ++l) {
        const auto k = static_cast<std::size_t>(l);
        if (u.stack.layers[k].dir != dir) continue;
        cap += u.capacity[k][bin];
        use += taken(u, k, bin) + (more_[k].empty() ? 0.0f : more_[k][bin]);
      }
      return use + 1.0 <= c.options.layer_room * cap;
    };
    std::vector<std::pair<LayerDir, std::size_t>> way, other;
    std::size_t full = 0, all = 0;
    for (const auto& [i, j] : t.edges) {
      const TreePoint a = t.pts[static_cast<std::size_t>(i)], b = t.pts[static_cast<std::size_t>(j)];
      std::size_t least = std::numeric_limits<std::size_t>::max(), length = 0;
      std::vector<std::pair<LayerDir, std::size_t>> kept;
      for (const TreePoint bend : {TreePoint{b.x, a.y}, TreePoint{a.x, b.y}}) {
        other.clear();
        const int row = bend.y, col = bend.x;
        for (int k = std::min(a.x, b.x); a.x != b.x && k <= std::max(a.x, b.x); ++k) other.push_back({LayerDir::Horizontal, u.grid.index(k, row)});
        for (int k = std::min(a.y, b.y); a.y != b.y && k <= std::max(a.y, b.y); ++k) other.push_back({LayerDir::Vertical, u.grid.index(col, k)});
        const auto n = static_cast<std::size_t>(std::count_if(other.begin(), other.end(), [&](const auto& p) { return !free(p.first, p.second); }));
        if (n < least) least = n, kept = other, length = other.size();
      }
      full += least;
      all += length;
      way.insert(way.end(), kept.begin(), kept.end());
    }
    if (full * 20 > all) {  // the router finds a way around a few
      ++no_room_;
      return false;
    }
    for (const auto& [dir, bin] : way) {
      // On the layer of the group with the most room.
      std::size_t best = 0;
      double most = -std::numeric_limits<double>::infinity();
      for (int l = x.lo; l <= x.hi; ++l) {
        const auto k = static_cast<std::size_t>(l);
        if (u.stack.layers[k].dir != dir) continue;
        const double room = u.capacity[k][bin] - taken(u, k, bin) - (more_[k].empty() ? 0.0f : more_[k][bin]);
        if (room > most) most = room, best = k;
      }
      if (more_[best].empty()) more_[best].assign(u.grid.size(), 0.0f);
      more_[best][bin] += 1.0f;
    }
    return true;
  }

  void apply(OptContext& c, const OptChange& x) override { c.design.set_net_layers(x.target, x.lo, x.hi, LayersBy::Hermes); }
  std::string note() const override { return no_room_ ? std::format("{} nets left for buffering, no room on the layers", no_room_) : std::string(); }

 private:
  /// Tracks that clocks and nets with layers take. All others make way.
  static double taken(const RouteUsage3D& u, std::size_t layer, std::size_t bin) {
    return layer >= u.first.size() || u.first[layer].empty() ? 0.0 : u.first[layer][bin];
  }

  std::shared_ptr<const RouteUsage3D> map_;
  std::vector<std::vector<float>> more_;
  std::size_t no_room_ = 0;
};

class ReleaseLayers : public OptOperation {
 public:
  bool for_timing() const override { return false; }
  bool targets_nets() const override { return true; }

  std::vector<Id> targets(const OptContext& c) const override {
    std::vector<Id> out;
    for (std::size_t n = 0; n < c.design.num_nets(); ++n)
      if (const Net& x = c.design.nets()[n]; !x.removed && x.has_layers() && !x.user_layers() && c.model->driver(static_cast<Id>(n)) != kInvalidId) out.push_back(static_cast<Id>(n));
    return out;
  }

  bool evaluate(const OptContext& c, Id id, OptChange& best) const override {
    thread_local NetPins net;
    if (!net.read(c, id)) return false;
    TimingModel::Wires w;
    Signal drv;
    Slacks was, is;
    // A net that no constraint is on, or that goes nowhere, needs no layers.
    if (net.sinks() > 0 && as_it_is(c, net, wires_of(c, id), w, drv, was) && was.worst < std::numeric_limits<float>::infinity() &&
        (!as_it_is(c, net, c.model->wire_class(), w, drv, is) || !affordable(c.options, was, is))) {
      if (!lost(c, net, id, is)) return false;
      best.given_up = true;
    }
    // The tracks it gives back.
    best.score = 1.0;
    for (const auto& p : net.at) best.score = std::max(best.score, static_cast<double>(std::abs(p.at.x - net.at[0].at.x) + std::abs(p.at.y - net.at[0].at.y)) * c.um);
    best.nets = {id};
    return true;
  }

  void apply(OptContext& c, const OptChange& x) override { c.design.set_net_layers(x.target, -1, -1, x.given_up ? LayersBy::GivenUp : LayersBy::User); }

 private:
  /// Fails, and the router did not keep the net on its layers: with the wire it
  /// has it is no faster than any net (`free`) can be. Better a buffer.
  static bool lost(const OptContext& c, const NetPins& net, Id id, const Slacks& free) {
    if (!c.adherence || !(c.options.keep_adherence > 0)) return false;
    thread_local NetAdherence a;
    if (!c.adherence->measure(id, a) || a.share() >= c.options.keep_adherence) return false;
    Slacks real;
    for (std::size_t i = 1; i < net.pins.size(); ++i) real.add(static_cast<float>(c.sta->pin_slack(net.pins[i])), c.options.target_slack);
    return real.negative < 0 && free.negative >= real.negative && free.worst >= real.worst;
  }
};

}  // namespace

void register_layers() {
  register_opt_operation("assign_layers", "fast routing layers for nets that need them", [] { return std::make_unique<AssignLayers>(); });
  register_opt_operation("release_layers", "nets back to any layer where the timing allows it", [] { return std::make_unique<ReleaseLayers>(); });
}

}  // namespace hermes::opt

namespace hermes {

std::vector<LayerGroup> layer_groups(const Design& design, const TimingModel& model, std::span<const OptContext::Buffer> buffers, int lo, int hi) {
  std::vector<LayerGroup> out;
  const auto layers = design.routing_layers();
  for (int l = lo; l < hi; ++l) {
    if (layers[static_cast<std::size_t>(l)].dir == layers[static_cast<std::size_t>(l) + 1].dir) continue;
    const TimingModel::WireClass w = model.wire_class(l, l + 1);
    LayerGroup g{l, l + 1};
    // A buffer every x um: (fixed + per_load * in + pins) / x + x * r c / 2 + what does not depend on x.
    for (const OptContext::Buffer& b : buffers) {
      const double at_buffer = b.fixed + b.per_load * b.cap + 2 * opt::kLn2 * w.pin_res * b.cap, wire = 0.5 * opt::kLn2 * w.res * w.cap;
      if (wire <= 0) continue;
      double x = std::sqrt(at_buffer / wire);
      x = std::min(x, b.max_load > 0 && w.cap > 0 ? b.max_load / w.cap : x);
      const double per_um = at_buffer / x + wire * x + b.per_load * w.cap + opt::kLn2 * (w.res * b.cap + w.pin_res * w.cap);
      if (g.ps_per_um == 0.0 || per_um < g.ps_per_um) g.ps_per_um = per_um, g.buffer_um = x;
    }
    out.push_back(g);
  }
  std::stable_sort(out.begin(), out.end(), [](const LayerGroup& a, const LayerGroup& b) { return a.ps_per_um < b.ps_per_um; });
  return out;
}

}  // namespace hermes
