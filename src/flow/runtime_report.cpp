#include "hermes/flow/runtime_report.hpp"

#include <algorithm>
#include <format>
#include <utility>

#include "hermes/compute/backend.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

namespace {
HERMES_LOG_CHANNEL(log_rt, "flow.runtime");

double ratio(double a, double b) { return b > 0.0 ? a / b : 0.0; }
}  // namespace

par::StageTime RuntimeReport::total() const {
  par::StageTime t{.name = "total"};
  for (const par::StageTime& s : stages) {
    t.wall_s += s.wall_s;
    t.cpu_s += s.cpu_s;
    t.gpu_s += s.gpu_s;
    t.threads = std::max(t.threads, s.threads);
  }
  return t;
}

double RuntimeReport::wall_s_per_million() const { return ratio(1e6 * total().wall_s, static_cast<double>(items)); }
double RuntimeReport::cpu_s_per_million() const { return ratio(1e6 * total().cpu_s, static_cast<double>(items)); }
double RuntimeReport::cores_busy() const {
  const par::StageTime t = total();
  return ratio(t.cpu_s, t.wall_s);
}

std::string RuntimeReport::text() const {
  const par::StageTime sum = total();
  std::string out = std::format("{} runtime{}: {} {}{}", step, cancelled ? " (cancelled)" : "", items, item,
                                items == 1 ? "" : "s");
  if (stages.empty()) return out + ", nothing measured";
  if (items > 0)
    out += std::format("; per 1M {}s: {:.2f} s wall, {:.2f} s CPU (scaled from this run's {}, not a measured 1M run)", item,
                       wall_s_per_million(), cpu_s_per_million(), items);
  out += std::format("\n  CPU threads: {} used of {} allowed ({} cores); CPU time {:.3f} s / wall time {:.3f} s = {:.2f} cores busy ({:.0f}%)",
                     sum.threads, threads_available, cores, sum.cpu_s, sum.wall_s, cores_busy(),
                     100.0 * ratio(cores_busy(), threads_available));
  if (!gpu.empty())
    out += std::format("\n  GPU ({}): {} threads; busy {:.3f} s = {:.0f}% of wall time", gpu, gpu_threads, sum.gpu_s,
                       100.0 * ratio(sum.gpu_s, sum.wall_s));
  out += std::format("\n  {:<22}{:>10}{:>10}{:>14}{:>14}{:>9}{:>10}", "step", "wall s", "CPU s", "wall s/1M",
                     "CPU s/1M", "threads", "CPU/wall");
  if (!gpu.empty()) out += std::format("{:>10}", "GPU s");
  auto row = [&](const par::StageTime& s) {
    const double n = static_cast<double>(items);
    out += std::format("\n  {:<22}{:>10.3f}{:>10.3f}{:>14.3f}{:>14.3f}{:>9}{:>10.2f}", s.name, s.wall_s, s.cpu_s,
                       ratio(1e6 * s.wall_s, n), ratio(1e6 * s.cpu_s, n), s.threads, ratio(s.cpu_s, s.wall_s));
    if (!gpu.empty()) out += std::format("{:>10.3f}", s.gpu_s);
  };
  for (const par::StageTime& s : stages) row(s);
  if (stages.size() > 1) row(sum);
  return out;
}

RuntimeReport make_runtime_report(std::string step, std::string item, std::size_t items,
                                  std::vector<par::StageTime> stages, bool cancelled, bool uses_backend) {
  RuntimeReport r;
  r.step = std::move(step);
  r.item = std::move(item);
  r.items = items;
  r.threads_available = par::num_threads();
  r.cores = par::hardware_threads();
  r.stages = std::move(stages);
  r.cancelled = cancelled;
  if (const compute::Backend& be = compute::backend(); uses_backend && be.is_gpu()) {
    r.gpu = be.name();
    r.gpu_threads = be.device_usage().threads;
  }
  return r;
}

void log_runtime(const RuntimeReport& r) { HLOG_INFO(log_rt, "{}", r.text()); }

}  // namespace hermes
