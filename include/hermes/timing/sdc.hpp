#pragma once

// SDC timing constraints of a design, resolved to its pins and cells.
//
// Read: create_clock, create_generated_clock, set_clock_latency,
// set_clock_uncertainty, set_clock_transition, set_clock_groups,
// set_input_delay, set_output_delay, set_input_transition, set_load,
// set_case_analysis,
// set_false_path, set_multicycle_path, set_max_delay, set_min_delay (all by
// -from and -to), set_units, and the Tcl around them: set, expr, list, concat,
// foreach, if, get_ports, get_pins, get_cells, get_clocks, all_inputs, ...
// Design rules and path groups are skipped. Anything else is skipped with a
// warning that names the commands. Exceptions with -through are left out with
// a warning: the paths then keep the normal, tighter constraint.

#include <string>
#include <utility>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/timing/liberty.hpp"

namespace hermes {

struct SdcClock {
  std::string name;
  double period = 0.0;             ///< ps, as all times here.
  double rise = 0.0, fall = 0.0;   ///< Edges within the period.
  std::vector<Id> sources;         ///< Pins; empty: a virtual clock.
  double latency[2] = {0.0, 0.0};  ///< Source and network latency, [0] late, [1] early.
  double uncertainty[2] = {0.0, 0.0};  ///< [0] setup, [1] hold.
  double transition = 0.0;         ///< Slew at the registers.
};

/// set_input_delay / set_output_delay of one port for one clock edge.
struct SdcIoDelay {
  Id pin = kInvalidId;
  int clock = -1;                  ///< -1: no clock.
  bool clock_fall = false;
  double value[2][2] = {};         ///< [0 max, 1 min][falling, rising data]
  bool given[2][2] = {};
};

struct SdcPoints {
  bool given = false;              ///< Else every point.
  std::vector<int> clocks;
  std::vector<Id> pins, cells;     ///< Sorted.
};

struct SdcException {
  enum class Kind { FalsePath, Multicycle, MaxDelay, MinDelay } kind = Kind::FalsePath;
  SdcPoints from, to;
  bool setup = true, hold = true;
  double value = 0.0;              ///< Cycles or ps.
  bool ignore_clock_latency = false;
  bool start_clock = false;        ///< Multicycle: counts cycles of the launching clock.
};

struct Sdc {
  std::vector<SdcClock> clocks;
  std::vector<SdcIoDelay> input_delays, output_delays;
  std::vector<SdcException> exceptions;
  std::vector<std::pair<int, int>> unrelated;            ///< Clock pairs without timing between them.
  std::vector<std::pair<Id, double>> port_load;          ///< fF
  std::vector<std::pair<Id, double>> input_transition;   ///< ps
  std::vector<std::pair<Id, bool>> constants;            ///< Pins with a fixed value (set_case_analysis).
  std::vector<std::string> warnings;
};

/// Throws io::ParseError ("file:line: ...").
Sdc read_sdc(const std::string& path, const Design& design, const TimingLibrary& lib);
Sdc read_sdc_text(std::string_view text, const std::string& name, const Design& design, const TimingLibrary& lib);

/// A DEF or Verilog name without its backslashes.
std::string plain_name(std::string_view name);

}  // namespace hermes
