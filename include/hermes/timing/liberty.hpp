#pragma once

// Liberty (.lib, .lib.gz) cell timing: NLDM delay, slew and constraint tables
// in the compact form the timing engine reads. Power, waveforms, CCS currents
// and noise are skipped.
//
// Units are the same for every library: ps, fF, and slews between 10% and 90%
// of the supply. Tables of libraries with other units or slew thresholds are
// converted when they are read.
//
// An arc of the file becomes up to four TimingArcs, one per edge at the input
// and edge at the output. Where a file has several tables for the same edges
// (one per state of the other inputs, `when`), the worst one counts; tables
// that are nowhere the worst are dropped.

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace hermes {

/// A lookup table over (x, y): input slew and load for delays, slew of the
/// data and of the clock for checks. One entry along an axis: no dependence.
struct TimingTable {
  std::uint32_t x = 0, y = 0, v = 0;  ///< Offsets into TimingLibrary::numbers; v[ix * ny + iy].
  std::uint16_t nx = 1, ny = 1;
};

/// A range of tables; the largest (late) or smallest (early) value counts.
struct TableRange {
  std::uint32_t first = 0;
  std::uint32_t count = 0;
};

struct TimingArc {
  std::uint16_t from = 0, to = 0;   ///< Pins of the cell.
  bool in_rise = false, out_rise = false;
  bool clocked = false;             ///< Clock edge to output: a path starts here.
  TableRange delay[2], slew[2];     ///< [0] late, [1] early.
};

struct TimingCheck {
  std::uint16_t data = 0, clock = 0;
  bool data_rise = false, clock_rise = false;
  bool hold = false;                ///< Hold or removal, else setup or recovery.
  TableRange margin;                ///< The largest value counts.
};

struct TimingCellPin {
  std::string name;
  bool input = true, output = false;
  bool clock = false;
  float cap[2] = {0.0f, 0.0f};      ///< fF, for a falling and a rising edge.
  float min_cap[2] = {0.0f, 0.0f};  ///< Its smallest value, for early signals.
  float max_cap = std::numeric_limits<float>::infinity();  ///< Largest load of an output, fF.
  /// Logic function of an output as a truth table: bit i is the value where
  /// input k of function_of is bit k of i. Empty: not known (sequential, or
  /// too many inputs).
  std::vector<std::uint16_t> function_of;
  std::vector<std::uint64_t> function;
  /// Can the function be 0 / be 1 where the inputs have these values (-1: any)?
  template <class Value>
  void possible(Value&& value, bool& zero, bool& one) const;
};

struct TimingCell {
  std::string name;
  std::vector<TimingCellPin> pins;
  std::vector<TimingArc> arcs;      ///< Sorted by `to`.
  std::vector<TimingCheck> checks;  ///< Sorted by `data`.
  bool sequential = false;          ///< Has a flip-flop, latch or clocked output (all_registers).
  bool latch = false;
  bool dont_use = false;            ///< The library asks tools not to pick it.
  std::string behavior;             ///< Registers: how they work, as text. Same text, same function.
  int find_pin(std::string_view pin) const;
};

class TimingLibrary {
 public:
  std::vector<TimingCell> cells;
  std::vector<TimingTable> tables;
  std::vector<float> numbers;
  double time_unit_ps = 1.0;        ///< Of the first file read: the unit of an SDC without set_units.
  double cap_unit_ff = 1.0;
  double res_unit_kohm = 1.0;
  std::vector<std::string> files;

  int find(std::string_view cell) const;
  /// Value of a table, extrapolated along its last segment outside its range.
  float lookup(const TimingTable& t, float x, float y) const;
  float worst(const TableRange& r, float x, float y) const;  ///< Largest of the tables.
  float best(const TableRange& r, float x, float y) const;   ///< Smallest.
  std::size_t memory_bytes() const;

  /// Adds the cells of another library; a cell that is there already stays.
  void merge(TimingLibrary&& o);

 private:
  std::unordered_map<std::string, int> index_;
};

/// Reads one file. Throws io::ParseError ("file:line: ...").
TimingLibrary read_liberty(const std::string& path);
TimingLibrary read_liberty_text(std::string_view text, const std::string& name);
/// Reads several files (in parallel), wildcards allowed. The first one gives the units.
std::shared_ptr<const TimingLibrary> read_liberty_files(const std::vector<std::string>& paths);

// ----------------------------------------------------------------------------

template <class Value>
void TimingCellPin::possible(Value&& value, bool& zero, bool& one) const {
  std::uint32_t known = 0, bits = 0;
  for (std::size_t k = 0; k < function_of.size(); ++k)
    if (const int v = value(function_of[k]); v >= 0) {
      known |= 1u << k;
      bits |= static_cast<std::uint32_t>(v) << k;
    }
  zero = one = false;
  for (std::uint32_t i = 0; i < 1u << function_of.size(); ++i)
    if ((i & known) == bits) ((function[i >> 6] >> (i & 63) & 1) ? one : zero) = true;
}

inline float TimingLibrary::lookup(const TimingTable& t, float x, float y) const {
  const float* n = numbers.data();
  const auto segment = [](const float* a, int k, float q, float& w) {
    int i = 0;
    while (i + 2 < k && q >= a[i + 1]) ++i;
    w = (q - a[i]) / (a[i + 1] - a[i]);
    return i;
  };
  const float* v = n + t.v;
  if (t.nx > 1 && t.ny > 1) {
    float wx, wy;
    const int i = segment(n + t.x, t.nx, x, wx), j = segment(n + t.y, t.ny, y, wy);
    const float* a = v + i * t.ny + j;
    const float* b = a + t.ny;
    return (1 - wx) * ((1 - wy) * a[0] + wy * a[1]) + wx * ((1 - wy) * b[0] + wy * b[1]);
  }
  if (t.nx > 1 || t.ny > 1) {
    float w;
    const int i = t.nx > 1 ? segment(n + t.x, t.nx, x, w) : segment(n + t.y, t.ny, y, w);
    return (1 - w) * v[i] + w * v[i + 1];
  }
  return v[0];
}

inline float TimingLibrary::worst(const TableRange& r, float x, float y) const {
  float a = lookup(tables[r.first], x, y);
  for (std::uint32_t i = 1; i < r.count; ++i) a = std::max(a, lookup(tables[r.first + i], x, y));
  return a;
}
inline float TimingLibrary::best(const TableRange& r, float x, float y) const {
  float a = lookup(tables[r.first], x, y);
  for (std::uint32_t i = 1; i < r.count; ++i) a = std::min(a, lookup(tables[r.first + i], x, y));
  return a;
}

}  // namespace hermes
