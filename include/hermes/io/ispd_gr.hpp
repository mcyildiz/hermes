#pragma once

// Global-routing benchmarks of the ISPD 2007 / 2008 contests.
//
//   .gr      grid, capacity per layer, wire width and spacing, tiles, nets
//            with pin positions, capacity of single tile edges
//   routes   per net "name id" and lines "(x,y,layer)-(x,y,layer)", ended by
//            "!": what the contest's eval2008.pl scores
//
// A .gr file has no cells: its pins become top-level pins at fixed places,
// and the grid with all its capacities becomes the design's RouteGrid, which
// the global router then uses as it is.

#include <string>

#include "hermes/db/design.hpp"
#include "hermes/io/common.hpp"
#include "hermes/route/global_router.hpp"

namespace hermes::io {

struct GrReport {
  std::size_t num_nets = 0;
  std::size_t num_pins = 0;
  std::size_t num_adjustments = 0;
  std::size_t num_big_nets = 0;     ///< Nets over gr.max_net_pins, read without pins (not routed).
  std::size_t num_warnings = 0;
};

/// Options: gr.max_net_pins (default 1000, the contest's rule: larger nets
/// need no route; 0 = no limit). Throws ParseError.
Design read_ispd_gr(const std::string& path, const Options& opts = {}, GrReport* report = nullptr);

/// Writes the routes in the contest's format. The router must have routed
/// `d` with layer assignment. Net ids are hermes' net ids; the contest's
/// script goes by name.
void write_ispd_routes(const Design& d, const GlobalRouter& router, const std::string& path);

}  // namespace hermes::io
