#include "hermes/par/stage_clock.hpp"

#include <algorithm>
#include <bit>
#include <thread>
#include <utility>

#include "hermes/compute/backend.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes::par {

StageClock::StageClock(std::string_view first_stage) {
  outer_ = detail::exchange_meter(&meter_);
  running_ = true;
  open(first_stage);
}

StageClock::~StageClock() { finish(); }

void StageClock::open(std::string_view name) {
  const auto it = std::find_if(stages_.begin(), stages_.end(), [&](const StageTime& s) { return s.name == name; });
  cur_ = static_cast<std::size_t>(it - stages_.begin());
  if (it == stages_.end()) {
    stages_.push_back({.name = std::string(name)});
    workers_.push_back({});
  }
  gpu0_ = compute::backend().device_usage().busy_s;
  cpu0_ = detail::thread_cpu_ns();
  wall0_ = std::chrono::steady_clock::now();
}

void StageClock::close() {
  StageTime& s = stages_[cur_];
  s.wall_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count();
  std::uint64_t ns = detail::thread_cpu_ns() - cpu0_;
  // The stage's loops are done, but a worker may still be between its last
  // block and its report.
  while (meter_.outstanding.load(std::memory_order_acquire) != 0) std::this_thread::yield();
  const std::uint64_t helpers = meter_.helper_ns.exchange(0, std::memory_order_relaxed);
  if (outer_) outer_->helper_ns.fetch_add(helpers, std::memory_order_relaxed);
  ns += helpers;
  s.cpu_s += static_cast<double>(ns) * 1e-9;
  int n = 1;  // this thread
  for (std::size_t w = 0; w < detail::LoopMeter::kWords; ++w) {
    const std::uint64_t bits = meter_.seen[w].exchange(0, std::memory_order_relaxed);
    if (outer_ && bits) outer_->mark(w, bits);
    workers_[cur_][w] |= bits;
    n += std::popcount(workers_[cur_][w]);
  }
  // Under a ThreadLimit different workers may serve different loops, but no
  // loop has more than num_threads() threads.
  s.threads = std::min(n, num_threads());
  s.gpu_s += compute::backend().device_usage().busy_s - gpu0_;
}

void StageClock::stage(std::string_view name) {
  if (!running_ || stages_[cur_].name == name) return;
  close();
  open(name);
}

std::vector<StageTime> StageClock::finish() {
  if (running_) {
    close();
    running_ = false;
    detail::exchange_meter(outer_);
  }
  return std::exchange(stages_, {});
}

}  // namespace hermes::par
