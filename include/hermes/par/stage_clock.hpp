#pragma once

// Wall time, CPU time and threads per stage of an engine run.
//
//   par::StageClock clock("global placement");
//   ...                                        // any par:: loops
//   clock.stage("cell legalization");          // ends the stage before it
//   ...
//   result.stages = clock.finish();
//
// CPU time is the CPU time of the thread that owns the clock plus the CPU
// time pool workers spend on blocks of the loops it starts (nested loops
// included). Idle workers waiting for the next loop are not counted, and
// neither is anything else in the process (GUI, other jobs), so
// cpu_s / wall_s is the average number of cores this work kept busy.
//
// Cost: two thread-CPU-clock reads per worker per loop, nothing per block.
// Loops started without a clock are not measured and pay one null check.
//
// Naming a stage again adds to it. A clock belongs to the thread that made
// it; an inner clock's time also counts in the clock around it.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace hermes::par {

struct StageTime {
  std::string name;
  double wall_s = 0.0;
  double cpu_s = 0.0;   ///< Summed over all threads.
  double gpu_s = 0.0;   ///< Device busy time (GPU compute backends only).
  int threads = 0;      ///< CPU threads that shared the work (1 = serial).
};

namespace detail {
/// Collects what pool workers did for the loops of one thread.
struct LoopMeter {
  static constexpr int kWords = 16;  // 1024 workers, the pool's maximum
  std::atomic<std::uint64_t> helper_ns{0};
  std::atomic<int> outstanding{0};   // workers that have yet to report
  std::array<std::atomic<std::uint64_t>, kWords> seen{};  // bit per worker

  void add(std::uint64_t ns, int worker) {
    helper_ns.fetch_add(ns, std::memory_order_relaxed);
    mark(static_cast<std::size_t>(worker) / 64 % kWords, std::uint64_t{1} << (worker % 64));
  }
  void mark(std::size_t word, std::uint64_t bits) {
    if ((seen[word].load(std::memory_order_relaxed) & bits) != bits)
      seen[word].fetch_or(bits, std::memory_order_relaxed);
  }
};
/// CPU time of the calling thread, ns.
std::uint64_t thread_cpu_ns();
/// Installs `m` as the calling thread's meter; returns the previous one.
LoopMeter* exchange_meter(LoopMeter* m);
}  // namespace detail

class StageClock {
 public:
  explicit StageClock(std::string_view first_stage);
  ~StageClock();
  StageClock(const StageClock&) = delete;
  StageClock& operator=(const StageClock&) = delete;

  /// Ends the current stage and starts (or resumes) `name`.
  void stage(std::string_view name);
  /// Ends the last stage and stops measuring. Stages are in first-use order.
  std::vector<StageTime> finish();

 private:
  void close();
  void open(std::string_view name);

  detail::LoopMeter meter_;
  detail::LoopMeter* outer_ = nullptr;
  std::vector<StageTime> stages_;
  std::vector<std::array<std::uint64_t, detail::LoopMeter::kWords>> workers_;  // per stage
  std::size_t cur_ = 0;
  bool running_ = false;
  std::chrono::steady_clock::time_point wall0_;
  std::uint64_t cpu0_ = 0;
  double gpu0_ = 0.0;
};

}  // namespace hermes::par
