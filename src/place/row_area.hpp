#pragma once

#include <algorithm>
#include <vector>

#include "hermes/db/design.hpp"

namespace hermes {

/// The part of the die that has placement rows, which is all a legalizer can
/// use. DEF dies are often larger than that (I/O rings, corners kept free).
struct RowArea {
  /// Bounding box of the rows, clipped to the die; the die if there are no rows.
  Rect core;
  /// Disjoint rectangles that cover exactly the rows (overlapping rows count
  /// once), sorted by ylo, then xlo. Stacked rows of equal extent are merged.
  /// Rectangles with the same ylo have the same yhi. Just `core` without rows.
  std::vector<Rect> rects;

  /// Calls f(part) for each part of `r` that lies on rows.
  template <class F>
  void for_each_part(const Rect& r, F&& f) const;
};

/// With `hard_blockages`, without what those cover: a row that one touches is
/// lost over the blockage's whole width, as in the legalizer.
RowArea row_area(const Design& design, bool hard_blockages);

/// The same for the part of the design inside `area`. As in the legalizer,
/// only rows whose full height is inside count. `rects` is empty (and `core`
/// is `area`) if the design has rows, but none there.
RowArea row_area(const Design& design, const Rect& area, bool hard_blockages);

template <class F>
void RowArea::for_each_part(const Rect& r, F&& f) const {
  // Bands are disjoint in y, so yhi is sorted too.
  auto lo = rects.begin(), hi = rects.end();
  while (lo < hi) {
    const auto mid = lo + (hi - lo) / 2;
    if (mid->yhi <= r.ylo) lo = mid + 1;
    else hi = mid;
  }
  for (; lo != rects.end() && lo->ylo < r.yhi; ++lo) {
    const Rect p{std::max(r.xlo, lo->xlo), std::max(r.ylo, lo->ylo), std::min(r.xhi, lo->xhi),
                 std::min(r.yhi, lo->yhi)};
    if (p.xlo < p.xhi && p.ylo < p.yhi) f(p);
  }
}

}  // namespace hermes
