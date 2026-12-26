#pragma once

// Density screen: how many cells each part of the die may hold so that their
// nets can still get out, from the routing tracks available.
//
// A window of GCells with N cells is left by about c * N^p nets (Rent's rule).
// c and p are fitted to the design's own cells where they are now. With T
// tracks across the window's border, the window can hold (usable * T / c)^(1/p)
// cells. Where cells already fill a good part of that, c is the window's own
// instead: some logic has far more nets than the average. A GCell gets the lowest cell density of all windows it is in. So
// areas between macros, with few tracks inside and leading out, get a low
// limit.
//
// Only windows that are hard to leave count: those whose border has at most
// `closed` of the tracks it would have without macros, obstructions and power
// in the way (the tracks of the design's most open GCell borders). In open
// areas no limit is set, however dense they are.

#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/route/global_router.hpp"
#include "row_area.hpp"

namespace hermes {

struct DensityScreen {
  BinGrid grid;
  std::vector<float> cells_per_area;  ///< Most std cells per DBU^2 of free row area, per GCell (infinity: no limit, not in a hard window).
  std::vector<float> macro_share;     ///< Share of each GCell under movable macros.
  double rent_c = 0.0, rent_p = 0.0;  ///< The fit; 0: too little data, no limits.
  bool empty() const { return rent_p <= 0.0; }
};

/// `router`: for the GCells, their tracks and the nets that need them. Windows up to
/// max_size GCells a side; `usable`: share of the border's tracks counted.
DensityScreen density_screen(const Design& d, const GlobalRouter& router, const RowArea& rows, int max_size, double usable, double closed);

}  // namespace hermes
