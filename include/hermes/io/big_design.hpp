#pragma once

// Very large synthetic LEF/DEF designs (tens of millions of instances),
// written straight to disk without building a Design.
//
// Unlike make_synthetic_design() (db/synthetic.hpp) the netlist is a legal
// one: every input pin has exactly one driver, combinational logic has no
// loops (at most 11 levels between flops), flops are clocked through a buffer
// tree, and macros and I/O ports are wired in. Connection lengths follow a
// power law (mostly local, a few across the die).
//
// The components are PLACED in a legal reference placement that the netlist
// was drawn around, so the file can be routed as is; `place keep_placed=0`
// ignores it and places from scratch.
//
// The output depends only on the options, not on the number of threads.
// Memory: about 32 bytes per instance (1.6 GB for 50M).

#include <cstdint>
#include <string>

namespace hermes::io {

struct BigDesignOptions {
  std::int64_t instances = 1'000'000;  ///< Std cells + macros, exactly.
  std::uint64_t seed = 1;
  double utilization = 0.70;           ///< Std-cell area / row area outside macro columns.
  bool macros = true;
  bool def = true;                     ///< Write design.def.
  bool hdb = false;                    ///< Write design.hdb: what reading the LEF/DEF pair and saving it gives.
  std::string name;                    ///< DEF DESIGN name ("" = big<instances>).
};

struct BigDesignStats {
  std::int64_t cells = 0, flops = 0, macros = 0;
  std::int64_t nets = 0, pins = 0, ports = 0;
  std::int64_t fanout_1 = 0, fanout_2_4 = 0, fanout_5_16 = 0, fanout_over_16 = 0, max_fanout = 0;
  std::int64_t rows = 0;
  double die_w_um = 0, die_h_um = 0;
  double utilization = 0;              ///< Std-cell area / (die - macro area).
  std::uint64_t lef_bytes = 0, def_bytes = 0, hdb_bytes = 0;
};

/// Writes <dir>/design.lef, <dir>/design.def (and design.hdb) and a
/// hermes.inputs manifest for the LEF/DEF pair (the directory is created). Throws std::invalid_argument for bad options,
/// std::runtime_error on I/O errors.
BigDesignStats write_big_design(const std::string& dir, const BigDesignOptions& o);

}  // namespace hermes::io
