#pragma once

// Runtime of one flow step: seconds per 1 million instances (placement) or
// nets (routing), scaled linearly from this run, for each stage, threads used, and CPU time against wall time.
// The steps (flow/steps.hpp) fill one, log it on channel "flow.runtime"
// when they end, and return it with their result.

#include <cstddef>
#include <string>
#include <vector>

#include "hermes/par/stage_clock.hpp"

namespace hermes {

struct RuntimeReport {
  std::string step;                    ///< "placement", "global route", ...
  std::string item;                    ///< "instance" or "net".
  std::size_t items = 0;               ///< Every stage is divided by this, so the rows add up.
  int threads_available = 0;           ///< CPU threads the step was allowed to use.
  int cores = 0;                       ///< Hardware threads of the machine.
  std::vector<par::StageTime> stages;  ///< Empty: the step did not run.
  bool cancelled = false;
  /// GPU compute backend the step used ("" = CPU only) and its hardware threads.
  std::string gpu;
  int gpu_threads = 0;

  /// Sum over the stages; threads = most used by any stage.
  par::StageTime total() const;
  /// Seconds per 1 million items: this run's time / items * 1e6. A rate, not
  /// a prediction for a design with 1M items.
  double wall_s_per_million() const;
  double cpu_s_per_million() const;
  /// CPU time / wall time: the average number of cores kept busy.
  double cores_busy() const;
  /// The table that is logged.
  std::string text() const;
};

/// Report of a step that just ran on this thread with the current compute
/// backend. `uses_backend`: the step runs kernels on it (placement does,
/// routing does not).
RuntimeReport make_runtime_report(std::string step, std::string item, std::size_t items,
                                  std::vector<par::StageTime> stages, bool cancelled, bool uses_backend);

/// Logs text() at Info on channel "flow.runtime".
void log_runtime(const RuntimeReport& r);

}  // namespace hermes
