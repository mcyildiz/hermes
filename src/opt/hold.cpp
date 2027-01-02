// fix_hold: delays (weak buffers) in front of the sinks that signals reach too
// early. Each net where that is so gets many proposals, one or more delay
// cells in a row in front of some of its sinks, computed with early times for
// what they bring and with late times for the setup slack they take. What they
// bring counts once for each failing endpoint behind, so that one delay that
// helps many goes before one for each. Its counterpart is release_hold
// (buffering.cpp).

#include <array>
#include <cmath>

#include "opt/what_if.hpp"

namespace hermes::opt {

namespace {

class HoldFixing : public OptOperation {
 public:
  bool for_timing() const override { return true; }
  bool for_hold() const override { return true; }
  bool targets_nets() const override { return true; }

  void begin_round(OptContext& c) override { c.hold->endpoints_behind(c.options.hold_slack, weight_); }

  std::vector<Id> targets(const OptContext& c) const override {
    std::vector<Id> out;
    if (c.delays.empty()) return out;
    for (std::size_t n = 0; n < c.design.num_nets(); ++n) {
      const Id net = static_cast<Id>(n);
      if (c.design.nets()[n].removed || c.model->driver(net) == kInvalidId) continue;
      if (c.design.net_pins(net).size() <= 1000 && too_early(c, net)) out.push_back(net);
    }
    return out;
  }

  bool evaluate(const OptContext& c, Id id, OptChange& best) const override {
    const TimingModel &late = *c.model, &early = *c.hold;
    thread_local NetPins net, first;  // with the capacitances for late and for early signals
    if (!net.read(c, id) || !first.read(c, id, true)) return false;
    const std::size_t n = net.pins.size();
    const auto cls = wires_of(c, id);
    // As it is.
    thread_local TimingModel::Wires w;
    thread_local Signal drv, s;
    thread_local std::vector<double> setup, hold;
    setup.assign(n, 0.0);
    hold.assign(n, 0.0);
    double setup_off = 0.0, hold_off = 0.0, length = 0.0;  // what the estimates are better than the routed wires
    for (const bool h : {false, true}) {
      const TimingModel& m = h ? early : late;
      m.wires(h ? first.at : net.at, cls, w);
      length = w.length;
      if (!m.drive(net.pins[0], kInvalidId, {}, w.load, drv)) return false;
      for (std::size_t i = 1; i < n; ++i) {
        m.at_sink(drv, &w.tau[(i - 1) * 2], s);
        const double x = (h ? hold : setup)[i] = m.slack(net.pins[i], s), off = x - c.sta->pin_slack(net.pins[i], h);
        if (std::isfinite(off) && off > 0.05) (h ? hold_off : setup_off) = std::max(h ? hold_off : setup_off, off);
      }
    }
    const double want = c.options.hold_slack + hold_off, keep = c.options.target_slack + setup_off;
    thread_local std::vector<std::size_t> needy;
    needy.clear();
    for (std::size_t i = 1; i < n; ++i)
      if (hold[i] < want && weight(net.pins[i]) > 0) needy.push_back(i);
    if (needy.empty()) return false;
    std::sort(needy.begin(), needy.end(), [&](std::size_t a, std::size_t b) { return hold[a] != hold[b] ? hold[a] < hold[b] : a < b; });

    best.score = 0.0;
    std::vector<NewBuffer> bufs;
    std::vector<Id> sinks;
    for (const OptContext::Delay& q : c.delays)
      for (int count = 1; count <= c.options.max_delays; ++count) {
        // Sinks with room for it, the worst ones first: all of them, half, one.
        sinks.clear();
        std::size_t far = 0;
        Rect box{};
        std::array<std::size_t, 3> cut{};
        {
          std::size_t k = 0;
          for (std::size_t i : needy) k += setup[i] - 0.7 * q.late * count >= keep;
          cut = {k, k / 2, 1};
          far = k;
        }
        if (far == 0) break;
        for (std::size_t z = 0; z < cut.size(); ++z) {
          if (cut[z] == 0 || (z > 0 && cut[z] >= cut[z - 1])) continue;
          sinks.clear();
          for (std::size_t i : needy) {
            if (sinks.size() == cut[z]) break;
            if (setup[i] - 0.7 * q.late * count < keep) continue;
            const Point p = net.at[i].at;
            box = sinks.empty() ? Rect{p.x, p.y, p.x, p.y} : Rect{std::min(box.xlo, p.x), std::min(box.ylo, p.y), std::max(box.xhi, p.x), std::max(box.yhi, p.y)};
            sinks.push_back(net.pins[i]);
          }
          const Point o = net.at[0].at, at = c.free_spot({std::clamp(o.x, box.xlo, box.xhi), std::clamp(o.y, box.ylo, box.yhi)});
          bufs.clear();
          for (int k = 0; k < count; ++k) bufs.push_back({q.cell.master, at, k - 1, {}});
          bufs.back().sinks = sinks;
          double gain = 0.0, wire = 0.0;
          bool fits = true;
          if (!buffered_net(early, first, cls, bufs, wire, [&](std::size_t i, const Signal& x) {
                const double now = early.slack(net.pins[i], x);
                const double more = std::min(now, want) - std::min(hold[i], want);
                if (std::isfinite(more)) gain += more * (more < 0 ? std::max(1.0, weight(net.pins[i])) : weight(net.pins[i]));
              }))
            continue;
          const double area = q.area * count;
          wire -= length;
          const double score = gain - c.options.area_price * area - c.options.wire_price * wire - c.options.buffer_price * count;
          if (score <= best.score) continue;
          double unused;
          if (!buffered_net(late, net, cls, bufs, unused, [&](std::size_t i, const Signal& x) {
                fits = fits && late.slack(net.pins[i], x) >= std::min(setup[i], keep) - 0.01 && late.harm(net.pins[i], x, keep) < 0.05f;
              }) ||
              !fits)
            continue;
          best.score = score;
          best.area = area;
          best.wire = wire;
          best.buffers = bufs;
        }
        if (hold[needy.front()] + q.early * count > want + q.early) break;  // enough for the worst one
      }
    if (best.score <= 0) return false;
    best.nets = {id};
    return true;
  }

  // Two delays on one path would do the work twice: the nets that fail before
  // and behind a change wait for the next batch.
  void begin_batch(OptContext& c) override { before_.assign(c.design.num_nets(), 0), behind_ = before_; }
  bool must_wait(const OptContext&, const OptChange& x) const override { return before_[idx(x.target)] || behind_[idx(x.target)]; }
  bool reserve(OptContext& c, const OptChange& x) override {
    spread(c, x.target, behind_, [&](Id n, std::vector<Id>& out) { c.hold->next_nets(n, out); });
    spread(c, x.target, before_, [&](Id n, std::vector<Id>& out) { c.hold->previous_nets(n, out); });
    return true;
  }

  void apply(OptContext& c, const OptChange& x) override { insert_buffers(c, x.target, x.buffers, kHoldCell); }

 private:
  static bool too_early(const OptContext& c, Id net) { return c.sta->net_slack(net, true) < c.options.hold_slack; }
  double weight(Id pin) const { return idx(pin) < weight_.size() ? static_cast<double>(weight_[idx(pin)]) : weight_.empty() ? 1.0 : 0.0; }

  /// Marks all nets that fail on the way. Where there is a mark it has been before, so a batch takes linear time.
  template <class Fn>
  void spread(const OptContext& c, Id from, std::vector<std::uint8_t>& mark, Fn&& next) {
    todo_.assign(1, from);
    while (!todo_.empty()) {
      const Id n = todo_.back();
      todo_.pop_back();
      if (idx(n) >= mark.size()) continue;
      if (mark[idx(n)]) continue;
      mark[idx(n)] = 1;
      near_.clear();
      next(n, near_);
      for (Id m : near_)
        if (idx(m) < mark.size() && !mark[idx(m)] && too_early(c, m)) todo_.push_back(m);
    }
  }

  std::vector<float> weight_;  ///< Per pin: TimingModel::endpoints_behind().
  std::vector<std::uint8_t> before_, behind_;  ///< Per net, of this batch.
  std::vector<Id> todo_, near_;
};

}  // namespace

void register_hold() {
  register_opt_operation("fix_hold", "delays where signals come too early", [] { return std::make_unique<HoldFixing>(); });
}

}  // namespace hermes::opt
