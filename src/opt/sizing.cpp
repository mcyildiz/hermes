// size_up and size_down: another cell of the same function in place of one.

#include <array>

#include "opt/what_if.hpp"

namespace hermes::opt {

namespace {

/// A cell and the nets around it, with what does not depend on its size.
struct Surroundings {
  struct Net {
    NetPins net;
    TimingModel::WireClass cls;
    bool out = false;               ///< Driven by the cell.
    std::vector<std::uint8_t> own;  ///< Per pin: it is one of the cell.
  };
  std::vector<Net> pool;            ///< Its memory is used again.
  std::span<Net> nets;
  std::vector<Id> ids;
  double target = 0.0;              ///< ps, see target_for().

  bool read(const OptContext& c, Id cell) {
    const Design& d = c.design;
    ids.clear();
    std::size_t used = 0;
    for (Id p : d.cell_pins(cell)) {
      const Id n = d.pin(p).net;
      if (n == kInvalidId || c.model->driver(n) == kInvalidId || std::find(ids.begin(), ids.end(), n) != ids.end()) continue;
      if (used == pool.size()) pool.emplace_back();
      Net& x = pool[used];
      if (!x.net.read(c, n)) continue;
      x.out = d.pin(x.net.pins[0]).cell == cell;
      // One input more or less on a net like that changes little.
      if (!x.out && x.net.sinks() > 200) continue;
      x.cls = wires_of(c, n);
      x.own.clear();
      for (Id q : x.net.pins) x.own.push_back(d.pin(q).cell == cell);
      ids.push_back(n);
      ++used;
    }
    nets = {pool.data(), used};
    std::stable_partition(nets.begin(), nets.end(), [](const Net& n) { return !n.out; });  // inputs first
    return std::any_of(nets.begin(), nets.end(), [](const Net& n) { return n.out; });
  }

  /// Worst slack of the pins whose slacks with() adds up, as they are.
  double real(const OptContext& c, bool registers, bool hold = false) const {
    double w = std::numeric_limits<double>::infinity();
    for (const Net& n : nets)
      for (std::size_t i = 1; i < n.net.pins.size(); ++i)
        if (!n.own[i] || registers) w = std::min(w, c.sta->pin_slack(n.net.pins[i], hold));
    return w;
  }

  /// Slacks around the cell if it were `master`. False: it cannot drive its load.
  /// `as_is`: it is that already, whatever its load.
  bool with(const TimingModel& m, Id master, bool registers, double target, Slacks& out, bool as_is = false) {
    thread_local TimingModel::Wires w;
    thread_local Signal drv, at;
    thread_local std::vector<Signal> kept;
    thread_local std::vector<TimingModel::Changed> changed;
    changed.clear();
    std::size_t own = 0;
    for (const Net& n : nets) own += static_cast<std::size_t>(std::count(n.own.begin(), n.own.end(), 1));
    if (kept.size() < own) kept.resize(own);
    std::size_t used = 0;
    out = {};
    for (Net& n : nets) {
      for (std::size_t i = 1; i < n.net.pins.size(); ++i)
        if (n.own[i]) n.net.at[i].cap = m.pin_cap(n.net.pins[i], master);
      m.wires(n.net.at, n.cls, w);
      if (!as_is && n.out && std::max(w.load.total(0), w.load.total(1)) > m.max_load(master)) return false;
      if (!(n.out ? m.drive(n.net.pins[0], master, changed, w.load, drv) : m.drive(n.net.pins[0], kInvalidId, {}, w.load, drv))) continue;
      for (std::size_t i = 1; i < n.net.pins.size(); ++i) {
        m.at_sink(drv, &w.tau[(i - 1) * 2], at);
        const Id p = n.net.pins[i];
        if (!n.own[i]) {
          out.add(m, p, at, target);
          continue;
        }
        if (registers) out.add(m, p, at, target, master);  // its own checks
        if (n.out) continue;
        kept[used] = at;
        changed.push_back({p, &kept[used++]});
      }
    }
    return true;
  }
};

class Sizing : public OptOperation {
 public:
  explicit Sizing(bool up) : up_(up) {}
  bool for_timing() const override { return up_; }
  bool targets_nets() const override { return false; }

  std::vector<Id> targets(const OptContext& c) const override {
    const Design& d = c.design;
    std::vector<Id> out;
    const auto masters = d.cell_master_ids();
    for (std::size_t i = 0; i < std::min(d.num_cells(), masters.size()); ++i) {
      const Cell& x = d.cells()[i];
      if (x.removed || x.fixed || x.is_macro || masters[i] == kInvalidId || c.model->alternatives(masters[i]).size() < 2) continue;
      double worst = std::numeric_limits<double>::infinity();
      for (Id p : d.cell_pins(static_cast<Id>(i)))
        if (const Id n = d.pins()[idx(p)].net; n != kInvalidId && c.model->driver(n) == p) worst = std::min(worst, c.sta->net_slack(n));
      if (up_ ? worst < c.options.target_slack : worst < std::numeric_limits<double>::infinity()) out.push_back(static_cast<Id>(i));
    }
    return out;
  }

  bool evaluate(const OptContext& c, Id cell, OptChange& best) const override {
    const Design& d = c.design;
    const Id now = d.cell_master_ids()[idx(cell)];
    const auto family = c.model->alternatives(now);
    const auto at = static_cast<std::size_t>(std::find(family.begin(), family.end(), now) - family.begin());
    if (at >= family.size()) return false;
    thread_local Surroundings s;
    bool ready = false;
    Slacks was;
    const bool registers = std::any_of(d.cell_pins(cell).begin(), d.cell_pins(cell).end(), [&](Id p) {
      const Id n = d.pin(p).net;
      return n != kInvalidId && c.model->driver(n) == kInvalidId;  // a clock
    });
    const double area = c.area_of(now);
    best.score = 0.0;
    for (std::size_t k = 0; k < family.size(); ++k) {
      if (k == at || (up_ ? k < at : k > at)) continue;
      const Id m = family[k];
      const double grow = c.area_of(m) - area;
      if (!c.usable(m) || (!up_ && grow >= 0) || !d.can_swap_master(cell, m)) continue;
      if (!ready) {
        if (!s.read(c, cell)) return false;
        s.target = c.options.target_slack;
        s.with(*c.model, now, registers, s.target, was, true);
        if (up_)
          if (const double t = target_for(c, was.worst, s.real(c, registers)); t > s.target) s.target = t, s.with(*c.model, now, registers, t, was, true);
        if (up_ && was.negative >= 0) return false;
        ready = true;
      }
      Slacks is;
      if (!s.with(*c.model, m, registers, s.target, is)) continue;
      double score;
      if (up_) {
        score = is.negative - was.negative - c.options.area_price * std::max(grow, 0.0);
        if (is.worst < was.worst - 0.05f && is.worst < s.target) continue;
      } else {
        if (!affordable(c.options, was, is)) continue;
        score = -grow;
        if (score <= best.score) continue;
        if (c.hold && !hold_allows(c, s.real(c, registers, true), [&](double target) {
              std::pair<Slacks, Slacks> h;
              s.with(*c.hold, now, registers, target, h.first, true);
              if (!s.with(*c.hold, m, registers, target, h.second)) h.second.negative = -std::numeric_limits<double>::infinity();
              return h;
            }))
          continue;
      }
      if (score <= best.score) continue;
      best.score = score;
      best.master = m;
      best.area = grow;
    }
    if (best.score <= 0) return false;
    best.nets = s.ids;
    return true;
  }

  void apply(OptContext& c, const OptChange& x) override { c.design.swap_master(x.target, x.master); }

 private:
  bool up_;
};

}  // namespace

void register_sizing() {
  register_opt_operation("size_up", "stronger gates where that helps timing", [] { return std::make_unique<Sizing>(true); });
  register_opt_operation("size_down", "smaller gates where the timing allows it", [] { return std::make_unique<Sizing>(false); });
}

}  // namespace hermes::opt
