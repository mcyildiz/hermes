#include "hermes/opt/optimizer.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <format>
#include <map>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "hermes/config/declare.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "opt/what_if.hpp"

namespace hermes {

using opt::idx;

namespace {

HERMES_LOG_CHANNEL(log_opt, "opt");

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

struct Registered {
  OptOperationInfo info;
  OptOperationFactory make;
};
std::vector<Registered>& registry() {
  static std::vector<Registered> r;
  return r;
}
void built_in() {
  static std::once_flag once;
  std::call_once(once, [] {
    opt::register_sizing();
    opt::register_buffering();
    opt::register_layers();
    opt::register_hold();
  });
}

bool matches(std::string_view p, std::string_view s) {
  std::size_t i = 0, j = 0, star = std::string_view::npos, back = 0;
  while (j < s.size()) {
    if (i < p.size() && (p[i] == '?' || p[i] == s[j])) ++i, ++j;
    else if (i < p.size() && p[i] == '*') star = i++, back = j;
    else if (star != std::string_view::npos) i = star + 1, j = ++back;
    else return false;
  }
  while (i < p.size() && p[i] == '*') ++i;
  return i == p.size();
}

const OptionArea<OptOptions> kOptOptions("opt", "Timing optimization", 45, [](auto& o) {
  using T = OptOptions;
  o.user("steps", &T::steps, "Operations in this order: size_up, size_down, buffer, remove_buffers, assign_layers, release_layers, fix_hold, release_hold, and place, route, timing").shorts({"steps"});
  o.user("place", &T::place, "Find legal places for changed cells: never (only where steps says so), step (after each operation) or batch (after each batch of changes)");
  o.user("route", &T::route, "Route changed nets: never (only where steps says so), step or batch");
  o.user("dont_use", &T::dont_use, "Library cells not to pick (* and ? allowed), besides those the library says");
  o.user("target_slack", &T::target_slack, "Slack to reach, ps");
  o.user("hold_slack", &T::hold_slack, "Hold slack to reach with fix_hold, ps; it needs sta.user.hold = true");
  o.user("keep_slack", &T::keep_slack, "Slack that size_down, remove_buffers and release_layers leave, ps", at_least(0));
  o.user("max_growth", &T::max_growth, "Most that the std cells may grow together, as a share of their area", at_least(0));
  o.user("layer_group", &T::layer_group, "Lowest and highest layer for assign_layers; empty: the fastest pair of layers");
  o.user("layer_room", &T::layer_room, "assign_layers: fill these layers up to this share of their tracks", at_least(0));
  o.user("keep_adherence", &T::keep_adherence, "release_layers: a net that fails and has a smaller share of its wire than this on the layers loses them if it would do as well without; 0: never", OptionRange{0, 1});
  o.debug("spend_slack", &T::spend_slack, "Share of the slack that one change of size_down, remove_buffers or release_layers may use", OptionRange{0, 1});
  o.debug("layer_groups", &T::layer_groups, "How many pairs of layers assign_layers may use, fastest first", at_least(1));
  o.debug("rounds", &T::rounds, "Most batches of one operation", at_least(1));
  o.debug("max_fanout", &T::max_fanout, "Nets with more sinks get no buffer tree", at_least(1));
  o.debug("max_delays", &T::max_delays, "fix_hold: most delay cells in a row", at_least(1));
  o.debug("buffer_sizes", &T::buffer_sizes, "Different buffers to try", at_least(1));
  o.priv("area_price", &T::area_price, "Slack that 1 um^2 must bring, ps summed over the nets around", at_least(0));
  o.priv("layer_price", &T::layer_price, "Slack that 1 um of a net on fast layers must bring, ps", at_least(0));
  o.priv("wire_price", &T::wire_price, "Slack that 1 um of added wire must bring, ps", at_least(0));
  o.priv("buffer_price", &T::buffer_price, "Slack that a buffer must bring besides its area, ps", at_least(0));
  o.priv("min_gain", &T::min_gain, "An operation ends when a batch improves TNS by less than this share", at_least(0));
});

/// Is `a` better than `b` in a way worth keeping?
bool improved(const TimingSummary& a, const TimingSummary& b) {
  const double wns = a.worst_slack - b.worst_slack, tns = a.tns - b.tns;
  if (tns > 0.01) return wns > -0.01 * std::abs(b.wns) - 0.05;
  return wns > 0.05 && tns >= -0.0005 * std::abs(b.tns);
}
/// Not worse, but for noise.
bool as_good(const TimingSummary& a, const TimingSummary& b, double target) {
  const double floor = std::min(b.worst_slack, target);
  return a.tns >= b.tns - 0.01 - 1e-4 * std::abs(b.tns) && a.worst_slack >= floor - 0.01;
}

class Runner {
 public:
  Runner(Design& d, const OptOptions& o, const OptHooks& h, RunControl* ctl) : hooks_(h), c_{.design = d, .options = o} { c_.ctl = ctl; }

  OptResult run() {
    OptResult r;
    const auto t0 = Clock::now();
    built_in();
    std::vector<std::unique_ptr<OptOperation>> ops;
    for (const std::string& s : c_.options.steps) {
      ops.push_back(nullptr);
      if (s == "place" || s == "route" || s == "timing") continue;
      const auto it = std::find_if(registry().begin(), registry().end(), [&](const Registered& x) { return x.info.name == s; });
      if (it == registry().end()) {
        std::string all;
        for (const Registered& x : registry()) all += x.info.name + ", ";
        throw std::invalid_argument("optimize: no step '" + s + "'; there are " + all + "place, route and timing");
      }
      ops.back() = it->make();
      needs_usage_ = needs_usage_ || ops.back()->needs_usage();
    }
    Design& d = c_.design;
    if (!d.library()) {
      r.why_not = "the design has no LEF library";
      return r;
    }
    d.set_tracking(true);
    d.flush();
    if (!update()) {
      r.why_not = c_.sta ? "the timing engine cannot say what a change would do (use sta.user.engine = graph)" : "timing is off (sta.user.engine)";
      return r;
    }
    r.ran = true;
    prepare();
    r.before = c_.sta->summary();
    r.hold_before = hold();
    r.cell_area = area_;
    const std::size_t cells = d.num_cells();
    const double left = c_.area_left;
    for (std::size_t i = 0; i < ops.size() && !cancelled(); ++i) {
      if (c_.ctl) c_.ctl->stage_progress(static_cast<double>(i) / static_cast<double>(ops.size()), c_.options.steps[i]);
      if (!ops[i]) {
        other(c_.options.steps[i], r);
        continue;
      }
      if (ops[i]->needs_usage() && usage_at_ != c_.design.version()) usage();
      adherence();
      operate(*ops[i], c_.options.steps[i], r);
      if (cancelled()) break;
      if (c_.options.place == "step") other("place", r);
      if (c_.options.route == "step") other("route", r);
    }
    r.cancelled = cancelled();
    r.after = c_.sta->summary();
    r.hold_after = hold();
    r.area = left - c_.area_left;
    for (std::size_t i = cells; i < d.num_cells(); ++i) r.buffers_added += !d.cells()[i].removed;
    for (std::size_t i = 0; i < cells; ++i) {
      if (d.cells()[i].removed) r.buffers_removed += !gone_[i];
      else r.cells_resized += i < masters_.size() && masters_[i] != d.cell_master_ids()[i];
    }
    for (const Net& n : d.nets()) r.nets_on_layers += !n.removed && n.has_layers();
    r.seconds = since(t0);
    return r;
  }

 private:
  bool cancelled() const { return c_.ctl && c_.ctl->cancelled(); }

  TimingSummary hold() const { return c_.hold ? c_.sta->summary(true) : TimingSummary{}; }

  /// Timing of the design as it is. False: there is no model.
  bool update() {
    const auto t = Clock::now();
    c_.design.flush();
    StaEngine* sta = hooks_.timing();
    c_.sta = sta;
    if (!sta) return false;
    sta->update(c_.design);
    c_.model = sta->model();
    c_.hold = c_.model ? c_.model->hold() : nullptr;
    timing_seconds_ += since(t);
    return c_.model != nullptr;
  }

  void prepare() {
    c_.fixed_wires = hooks_.fixed_wires;
    const Design& d = c_.design;
    const OptOptions& o = c_.options;
    c_.um = d.dbu_per_micron() > 0 ? 1.0 / d.dbu_per_micron() : 0.001;
    const NameTable& names = d.master_names();
    c_.allowed.assign(names.size(), 0);
    for (std::size_t m = 0; m < names.size(); ++m) {
      const Id id = static_cast<Id>(m);
      c_.allowed[m] = d.library()->find(id) && !c_.model->dont_use(id) &&
                      std::none_of(o.dont_use.begin(), o.dont_use.end(), [&](const std::string& p) { return matches(p, names.name(id)); });
    }
    const auto masters = d.cell_master_ids();
    masters_.assign(masters.begin(), masters.end());
    for (std::size_t i = 0; i < d.num_cells(); ++i) {
      const Cell& x = d.cells()[i];
      gone_.push_back(x.removed);
      if (x.removed) continue;
      if (x.is_macro || (x.fixed && x.height > 2 * d.row_height())) c_.obstacles.push_back(x.bbox());
      else area_ += static_cast<double>(x.width) * static_cast<double>(x.height) * c_.um * c_.um;
    }
    c_.obstacles.insert(c_.obstacles.end(), d.hard_blockages().begin(), d.hard_blockages().end());
    c_.area_left = o.max_growth * area_;
    // Buffers: from the weakest to the strongest, evenly spread by resistance.
    std::vector<TimingModel::Buffer> all;
    for (const auto& b : c_.model->buffers())
      if (c_.usable(b.master) && b.resistance > 0) all.push_back(b);
    const auto n = static_cast<std::size_t>(std::max(1, o.buffer_sizes));
    std::vector<TimingModel::Buffer> some;
    if (all.size() <= n) {
      some = all;
    } else if (n == 1) {
      some = {all[all.size() / 2]};
    } else {
      const double hi = std::log(all.front().resistance), lo = std::log(all.back().resistance);
      for (std::size_t k = 0; k < n; ++k) {
        const double want = hi + (lo - hi) * static_cast<double>(k) / static_cast<double>(n - 1);
        const auto it = std::min_element(all.begin(), all.end(), [&](const auto& a, const auto& b) { return std::abs(std::log(a.resistance) - want) < std::abs(std::log(b.resistance) - want); });
        if (some.empty() || some.back().master != it->master) some.push_back(*it);
      }
    }
    Signal in;
    in.slew = {30.0f, 30.0f};
    in.arrival.assign(c_.model->timing_values(), 0.0f);
    for (const TimingModel::Buffer& b : some) {
      OptContext::Buffer x{b};
      x.cap = std::max(b.cap[0], b.cap[1]);
      x.area = c_.area_of(b.master);
      x.max_load = c_.model->max_load(b.master);
      std::array<double, 2> at{};
      const std::array<float, 2> load{static_cast<float>(4 * x.cap), static_cast<float>(12 * x.cap)};
      for (std::size_t k = 0; k < 2; ++k) {
        DriverLoad l;
        l.c_near[0] = l.c_near[1] = load[k];
        Signal out;
        if (!c_.model->drive(b, in, l, out)) continue;
        for (float v : out.arrival)
          if (std::isfinite(v)) at[k] = std::max(at[k], static_cast<double>(v));
      }
      x.per_load = std::max(1e-6, (at[1] - at[0]) / (load[1] - load[0]));
      x.fixed = std::max(0.0, at[0] - x.per_load * load[0]);
      c_.buffers.push_back(x);
    }
    if (c_.hold) find_delays();
    if (needs_usage_) {
      usage();
      find_groups();
      update();  // there may be routes now
    }
    std::string text;
    for (const auto& b : c_.buffers) text += std::format("{}{}", text.empty() ? "" : ", ", names.name(b.cell.master));
    HLOG_INFO(log_opt, "std cells {:.1f} um^2, may grow by {:.1f}; buffers: {}", area_, c_.area_left, text.empty() ? "none" : text);
  }

  /// Buffers as delays: those with the most delay for their area, and the quickest one for small gaps.
  void find_delays() {
    Signal early, late;
    early.slew = late.slew = {20.0f, 20.0f};
    early.arrival.assign(c_.hold->timing_values(), 0.0f);
    late.arrival.assign(c_.model->timing_values(), 0.0f);
    std::vector<OptContext::Delay> all;
    for (const TimingModel::Buffer& b : c_.model->buffers()) {
      if (!c_.usable(b.master)) continue;
      DriverLoad l;
      l.c_near[0] = l.c_near[1] = 2.0f * std::max(b.cap[0], b.cap[1]);
      OptContext::Delay x{b};
      Signal out;
      const auto time = [&](const TimingModel& m, const Signal& in, bool first) {
        double t = first ? std::numeric_limits<double>::infinity() : 0.0;
        if (m.drive(b, in, l, out))
          for (float v : out.arrival)
            if (std::isfinite(v)) t = first ? std::min(t, static_cast<double>(v)) : std::max(t, static_cast<double>(v));
        return t;
      };
      x.early = time(*c_.hold, early, true);
      x.late = time(*c_.model, late, false);
      x.area = c_.area_of(b.master);
      if (std::isfinite(x.early) && x.early > 0) all.push_back(x);
    }
    std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.area != b.area ? a.area < b.area : a.early != b.early ? a.early > b.early : a.cell.master < b.cell.master; });
    const auto quick = std::min_element(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.late < b.late; });
    double most = 0.0;
    std::string text;
    for (auto it = all.begin(); it != all.end(); ++it) {
      if (it->early <= most && it != quick) continue;
      most = std::max(most, it->early);
      c_.delays.push_back(*it);
      text += std::format("{}{} ({:.0f} ps)", text.empty() ? "" : ", ", c_.design.master_names().name(it->cell.master), it->early);
    }
    HLOG_INFO(log_opt, "delays for hold: {}", text.empty() ? "none" : text);
  }

  void adherence() {
    c_.adherence = hooks_.adherence ? hooks_.adherence() : nullptr;
  }

  void usage() {
    if (!needs_usage_ || !hooks_.usage) return;
    c_.usage = hooks_.usage();
    usage_at_ = c_.design.version();
  }

  void find_groups() {
    const Design& d = c_.design;
    const auto layers = d.routing_layers();
    int lo = -1, hi = -1;
    if (!c_.usage) return;
    const auto& stack = c_.usage->stack.layers;
    if (c_.options.layer_group.size() >= 2) {
      LayerGroup g{layer_index(c_.usage->stack, c_.options.layer_group.front()), layer_index(c_.usage->stack, c_.options.layer_group.back())};
      if (g.lo < 0 || g.hi < g.lo) throw std::invalid_argument("opt.user.layer_group: no such layers");
      auto found = layer_groups(d, *c_.model, c_.buffers, g.lo, g.hi);
      if (!found.empty()) g.ps_per_um = found.front().ps_per_um, g.buffer_um = found.front().buffer_um;
      c_.groups = {g};
      return;
    }
    for (std::size_t l = 0; l < std::min(stack.size(), layers.size()); ++l) {
      if (!stack[l].routable || stack[l].reserved) continue;
      if (lo < 0) lo = static_cast<int>(l);
      hi = static_cast<int>(l);
    }
    if (lo < 0) return;
    c_.groups = layer_groups(d, *c_.model, c_.buffers, lo, hi);
    for (const LayerGroup& g : c_.groups)
      HLOG_INFO(log_opt, "layers {} - {}: {:.3f} ps per um with a buffer every {:.0f} um{}", layers[static_cast<std::size_t>(g.lo)].name,
                layers[static_cast<std::size_t>(g.hi)].name, g.ps_per_um, g.buffer_um,
                c_.model->shortest_period() > 0 && g.ps_per_um > 0 ? std::format(", {:.0f} um in a clock cycle", c_.model->shortest_period() / g.ps_per_um) : "");
  }

  /// place, route, timing.
  void other(const std::string& name, OptResult& r) {
    OptStepReport s;
    s.name = name;
    s.before = c_.sta->summary();
    s.hold_before = hold();
    const auto t = Clock::now();
    timing_seconds_ = 0.0;
    if (name == "place" && hooks_.place) hooks_.place();
    if (name == "route" && hooks_.route) hooks_.route();
    c_.design.flush();
    update();
    if (name != "timing") usage();
    s.after = c_.sta->summary();
    s.hold_after = hold();
    s.timing_seconds = timing_seconds_;
    s.seconds = since(t);
    finish(std::move(s), r);
  }

  void finish(OptStepReport s, OptResult& r) {
    if (s.hold_after.endpoints > 0)
      s.note += std::format("{}hold: worst slack {:.2f} -> {:.2f} ps, TNS {:.1f} -> {:.1f} ps, {} -> {} fail", s.note.empty() ? "" : "; ", s.hold_before.worst_slack,
                            s.hold_after.worst_slack, s.hold_before.tns, s.hold_after.tns, s.hold_before.violations, s.hold_after.violations);
    HLOG_INFO(log_opt, "{:<14} {} changes in {} batches ({} undone, {} targets): worst slack {:.2f} -> {:.2f} ps, TNS {:.1f} -> {:.1f} ps, {} -> {} fail, area {:+.2f} um^2, wire {:+.0f} um, {:.3f} s ({:.3f} trying, {:.3f} timing){}{}",
              s.name, s.changes, s.batches, s.undone, s.targets, s.before.worst_slack, s.after.worst_slack, s.before.tns, s.after.tns, s.before.violations,
              s.after.violations, s.area, s.wire, s.seconds, s.evaluate_seconds, s.timing_seconds, s.note.empty() ? "" : "; ", s.note);
    r.steps.push_back(std::move(s));
    if (hooks_.on_step) hooks_.on_step(r.steps.back());
  }

  /// The sinks of the nets of a change with their slacks, to see how it did.
  using Sinks = std::vector<std::pair<Id, double>>;
  double miss(Id pin) const {
    const double setup = std::min(0.0, c_.sta->pin_slack(pin) - c_.options.target_slack);
    return for_hold_ ? setup + std::min(0.0, c_.sta->pin_slack(pin, true) - c_.options.hold_slack) : setup;
  }
  Sinks sinks(const OptChange& x) const {
    Sinks s;
    for (Id n : x.nets) {
      const Id drv = c_.model->driver(n);
      for (Id p : c_.design.net_pins(n))
        if (p != drv) s.push_back({p, miss(p)});
    }
    return s;
  }
  /// Of those that are still there.
  double gain(const Sinks& before) const {
    double g = 0.0;
    for (const auto& [p, s] : before)
      if (c_.design.pin(p).net != kInvalidId) g += miss(p) - s;
    return g;
  }

  void operate(OptOperation& op, const std::string& name, OptResult& r) {
    Design& d = c_.design;
    const OptOptions& o = c_.options;
    OptStepReport s;
    s.name = name;
    s.before = s.after = c_.sta->summary();
    s.hold_before = s.hold_after = hold();
    if (op.needs_hold() && !c_.hold) {
      s.note = "no hold checks: they need sta.user.hold = true";
      finish(std::move(s), r);
      return;
    }
    for_hold_ = op.for_hold();
    const double target = for_hold_ ? o.hold_slack : o.target_slack;
    const auto t0 = Clock::now();
    const double left = c_.area_left;
    timing_seconds_ = 0.0;
    std::unordered_set<Id> blocked;
    TimingSummary now = s.before, now_hold = s.hold_before;
    bool no_area = false;
    std::vector<std::uint8_t> taken;
    // Targets without a good change: left out until something next to them changes.
    std::unordered_set<Id> nothing;
    // Good changes that did not make it into the batch, with the slacks of
    // their nets. They still count while those are about the same.
    struct Known {
      OptChange change;
      std::vector<double> slack;
    };
    std::unordered_map<Id, Known> known;
    const auto near_change = [&](Id t) { nothing.erase(t), known.erase(t); };
    constexpr int kTries = 16;
    for (int round = 0; round < o.rounds && !cancelled(); ++round) {
      // Try everything.
      const auto t1 = Clock::now();
      op.begin_round(c_);
      std::vector<Id> targets = op.targets(c_);
      if (op.targets_nets() && c_.fixed_wires) std::erase_if(targets, [&](Id n) { return c_.fixed_wires(n); });
      std::erase_if(targets, [&](Id t) { return blocked.contains(t) || nothing.contains(t); });
      if (round == 0) s.targets = targets.size();
      std::vector<OptChange> found(targets.size());
      std::vector<std::vector<double>> slacks(targets.size());
      par::parallel_for(0, targets.size(), 8, [&](std::size_t lo, std::size_t hi) {
        for (std::size_t i = lo; i < hi; ++i) {
          if (const auto it = known.find(targets[i]); it != known.end()) {
            const Known& k = it->second;
            bool same = true;
            for (std::size_t j = 0; j < k.slack.size() && same; ++j) {
              const double s = c_.sta->net_slack(k.change.nets[j]);
              same = s == k.slack[j] || std::abs(s - k.slack[j]) < 0.25;
            }
            if (same) {
              found[i] = k.change;
              slacks[i] = k.slack;
              continue;
            }
          }
          found[i].target = targets[i];
          if (!op.evaluate(c_, targets[i], found[i])) found[i].score = 0.0;
          else for (Id n : found[i].nets) slacks[i].push_back(c_.sta->net_slack(n));
        }
      });
      known.clear();
      for (std::size_t i = 0; i < found.size() && !for_hold_; ++i)  // the value of a delay depends on more than its net
        if (found[i].score > 0.0) known.emplace(found[i].target, Known{found[i], std::move(slacks[i])});
      for (const OptChange& x : found)
        if (!(x.score > 0.0)) nothing.insert(x.target);
      std::erase_if(found, [](const OptChange& x) { return !(x.score > 0.0); });
      std::sort(found.begin(), found.end(), [](const OptChange& a, const OptChange& b) { return a.score != b.score ? a.score > b.score : a.target < b.target; });
      // Those that do not touch each other.
      op.begin_batch(c_);
      taken.assign(d.num_nets(), 0);
      std::vector<OptChange> batch;
      double grow = 0.0;
      for (OptChange& x : found) {
        if (std::any_of(x.nets.begin(), x.nets.end(), [&](Id n) { return taken[idx(n)] != 0; })) continue;
        if (x.area > 0 && grow + x.area > c_.area_left) {
          no_area = true;
          continue;
        }
        if (op.must_wait(c_, x)) continue;
        if (!op.reserve(c_, x)) {
          blocked.insert(x.target);
          continue;
        }
        for (Id n : x.nets) taken[idx(n)] = 1;
        grow += x.area;
        batch.push_back(std::move(x));
      }
      s.evaluate_seconds += since(t1);
      if (batch.empty()) break;
      ++s.batches;

      // Apply them and look at the timing. If that is no better, take them back
      // and try the two halves, those first that did well where they are; a bad
      // change is soon alone.
      const TimingSummary start = for_hold_ ? now_hold : now;
      std::vector<OptChange> done;
      std::vector<std::vector<OptChange>> todo;
      todo.push_back(std::move(batch));
      for (int tries = 0; !todo.empty() && !cancelled(); ++tries) {
        std::vector<OptChange> part = std::move(todo.back());
        todo.pop_back();
        if (tries >= kTries) {  // the rest has had its chance
          for (const OptChange& x : part) blocked.insert(x.target);
          s.undone += part.size();
          continue;
        }
        std::vector<Sinks> before;
        for (const OptChange& x : part) before.push_back(sinks(x));
        const TimingSummary was = now, was_hold = now_hold;
        Transaction undo(d);
        for (const OptChange& x : part) op.apply(c_, x);
        if (o.place == "batch" && hooks_.place) hooks_.place();
        update();
        now = c_.sta->summary();
        now_hold = hold();
        // Delays are made to leave target_slack for setup. Where two of them add up on a path it
        // can be a little less: no reason to take thousands back, as long as half of it is there.
        const bool good_enough = for_hold_         ? improved(now_hold, was_hold) && as_good(now, was, 0.5 * o.target_slack)
                                 : op.for_timing() ? improved(now, was)
                                                   : as_good(now, was, o.target_slack) && (!c_.hold || as_good(now_hold, was_hold, o.hold_slack));
        if (good_enough) {
          undo.commit();
          std::move(part.begin(), part.end(), std::back_inserter(done));
          continue;
        }
        HLOG_DEBUG_ID(log_opt, "OPT-0001", "{}: {} changes undone: worst slack {:.3f} -> {:.3f} ps, TNS {:.2f} -> {:.2f} ps; hold: {:.3f} -> {:.3f}, {:.2f} -> {:.2f}", name,
                      part.size(), was.worst_slack, now.worst_slack, was.tns, now.tns, was_hold.worst_slack, now_hold.worst_slack, was_hold.tns, now_hold.tns);
        std::vector<std::pair<double, std::size_t>> gains;
        for (std::size_t i = 0; i < part.size(); ++i) gains.push_back({gain(before[i]), i});
        undo.rollback();
        update();
        now = c_.sta->summary();
        now_hold = hold();
        if (part.size() == 1) {
          blocked.insert(part[0].target);
          ++s.undone;
          continue;
        }
        std::sort(gains.begin(), gains.end(), [](const auto& a, const auto& b) { return a.first != b.first ? a.first > b.first : a.second < b.second; });
        std::vector<OptChange> good, bad;
        for (std::size_t k = 0; k < gains.size(); ++k) (2 * k < gains.size() ? good : bad).push_back(std::move(part[gains[k].second]));
        todo.push_back(std::move(bad));
        todo.push_back(std::move(good));
      }
      batch = std::move(done);
      if (batch.empty()) continue;
      s.changes += batch.size();
      for (const OptChange& x : batch) {
        c_.area_left -= x.area;
        s.wire += x.wire;
        for (Id n : x.nets) {
          if (op.targets_nets()) near_change(n);
          if (d.nets()[idx(n)].removed) continue;
          for (Id p : d.net_pins(n)) {
            const Id cell = d.pin(p).cell;
            if (cell == kInvalidId) continue;
            if (!op.targets_nets()) near_change(cell);
            else if (d.net_pins(n).size() <= 50)
              for (Id q : d.cell_pins(cell)) near_change(d.pin(q).net);
          }
        }
      }
      if (o.route == "batch" && hooks_.route) {
        hooks_.route();
        usage();
        update();
        now = c_.sta->summary();
        now_hold = hold();
      }
      if (op.for_timing()) {
        const TimingSummary& x = for_hold_ ? now_hold : now;
        if (x.violations == 0 && x.worst_slack >= target) break;
        if (x.tns - start.tns < o.min_gain * std::abs(start.tns) && x.worst_slack - start.worst_slack < o.min_gain * std::abs(start.worst_slack)) break;
      } else if (batch.size() * 200 < s.changes) {
        break;
      }
    }
    s.after = now;
    s.hold_after = now_hold;
    s.area = left - c_.area_left;
    s.timing_seconds = timing_seconds_;
    s.seconds = since(t0);
    s.note = op.note();
    if (for_hold_ && now_hold.violations > 0) s.note = no_area ? "opt.user.max_growth leaves no area for more delays" : "no more delays that leave enough setup slack";
    for_hold_ = false;
    finish(std::move(s), r);
  }

  const OptHooks& hooks_;
  OptContext c_;
  double area_ = 0.0;
  double timing_seconds_ = 0.0;
  bool needs_usage_ = false;
  bool for_hold_ = false;       // the operation at work
  std::uint64_t usage_at_ = 0;  // Design::version() of the map
  std::vector<Id> masters_;
  std::vector<std::uint8_t> gone_;
};

}  // namespace

// ----------------------------------------------------------------------------

bool OptContext::usable(Id master) const { return master >= 0 && idx(master) < allowed.size() && allowed[idx(master)]; }

double OptContext::area_of(Id master) const {
  const CellLibrary::Master* m = design.library()->find(master);
  return m ? static_cast<double>(m->width) * static_cast<double>(m->height) * um * um : 0.0;
}

Point OptContext::free_spot(Point p) const {
  const Rect& die = design.die();
  p = {std::clamp(p.x, die.xlo, die.xhi), std::clamp(p.y, die.ylo, die.yhi)};
  for (int k = 0; k < 8; ++k) {  // out of one obstacle can be into the next
    const Rect* in = nullptr;
    for (const Rect& r : obstacles)
      if (p.x > r.xlo && p.x < r.xhi && p.y > r.ylo && p.y < r.yhi) {
        in = &r;
        break;
      }
    if (!in) return p;
    const std::array<std::pair<Dbu, Point>, 4> out{{{p.x - in->xlo, {in->xlo, p.y}}, {in->xhi - p.x, {in->xhi, p.y}}, {p.y - in->ylo, {p.x, in->ylo}}, {in->yhi - p.y, {p.x, in->yhi}}}};
    const auto* best = &out[0];
    for (const auto& q : out) {
      const Point& t = q.second;
      const bool on_die = t.x > die.xlo && t.x < die.xhi && t.y > die.ylo && t.y < die.yhi;
      const Point& b = best->second;
      const bool best_on = b.x > die.xlo && b.x < die.xhi && b.y > die.ylo && b.y < die.yhi;
      if (on_die && (!best_on || q.first < best->first)) best = &q;
    }
    p = best->second;
  }
  return p;
}

void register_opt_operation(std::string name, std::string help, OptOperationFactory make) {
  for (Registered& r : registry())
    if (r.info.name == name) {
      r = {{std::move(name), std::move(help)}, std::move(make)};
      return;
    }
  registry().push_back({{std::move(name), std::move(help)}, std::move(make)});
}

std::vector<OptOperationInfo> opt_operations() {
  built_in();
  std::vector<OptOperationInfo> v;
  for (const Registered& r : registry()) v.push_back(r.info);
  return v;
}

OptResult optimize(Design& design, const OptOptions& options, const OptHooks& hooks, RunControl* ctl) {
  for (const std::string& when : {options.place, options.route})
    if (when != "never" && when != "step" && when != "batch") throw std::invalid_argument("optimize: place and route are never, step or batch, not '" + when + "'");
  if (!hooks.timing) throw std::invalid_argument("optimize: no timing engine");
  return Runner(design, options, hooks, ctl).run();
}

}  // namespace hermes
