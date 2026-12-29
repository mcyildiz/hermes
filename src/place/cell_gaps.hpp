#pragma once

// Helpers shared by the steps that put cells into rows (legalizer.cpp,
// wirelength.cpp). Internal to src/place.

#include <algorithm>
#include <vector>

#include "hermes/db/design.hpp"

namespace hermes {

/// Rounds `y` down/up onto the row grid anchored at `y0`.
inline Dbu row_floor(Dbu y, Dbu y0, Dbu rh) {
  const Dbu d = y - y0;
  Dbu q = d / rh;
  if (d < 0 && d % rh != 0) --q;
  return y0 + q * rh;
}
inline Dbu row_ceil(Dbu y, Dbu y0, Dbu rh) {
  const Dbu f = row_floor(y, y0, rh);
  return f == y ? f : f + rh;
}

/// The hard blockages that overlap `area`, by xlo.
inline std::vector<Rect> sorted_blockages(const Design& design, const Rect& area) {
  std::vector<Rect> out;
  for (const Rect& b : design.hard_blockages())
    if (b.overlaps(area)) out.push_back(b);
  std::sort(out.begin(), out.end(), [](const Rect& a, const Rect& b) { return a.xlo < b.xlo; });
  return out;
}
/// Calls f(part) for the parts of row piece `r` beside the blockages
/// (sorted_blockages()).
template <class F>
void beside(const Rect& r, const std::vector<Rect>& blockages, F&& f) {
  Dbu x = r.xlo;
  for (const Rect& b : blockages) {
    if (b.xlo >= r.xhi) break;
    if (b.xhi <= x || b.ylo >= r.yhi || b.yhi <= r.ylo) continue;
    if (b.xlo > x) f(Rect{x, r.ylo, b.xlo, r.yhi});
    x = b.xhi;
  }
  if (x < r.xhi) f(Rect{x, r.ylo, r.xhi, r.yhi});
}

/// Gap that must stay free between two neighbors in a row, without padding.
class EdgeGaps {
 public:
  explicit EdgeGaps(const Design& d) : d_(d), rules_(d.cell_edge_rules()), any_(!rules_.empty()) {
    if (any_)
      for (const auto& g : rules_.gaps) max_ = std::max(max_, g.safe());
  }
  bool any() const { return any_; }
  Dbu max() const { return max_; }
  Dbu operator()(Id left, Id right) const { return any_ ? rule(left, right).safe() : 0; }
  const CellEdgeRules::Gap& rule(Id left, Id right) const {
    return rules_.gap(rules_.right_of(master(left), d_.cells()[static_cast<std::size_t>(left)].orient),
                      rules_.left_of(master(right), d_.cells()[static_cast<std::size_t>(right)].orient));
  }

 private:
  Id master(Id c) const {
    const auto m = d_.cell_master_ids();
    return static_cast<std::size_t>(c) < m.size() ? m[static_cast<std::size_t>(c)] : kInvalidId;
  }
  const Design& d_;
  const CellEdgeRules& rules_;
  bool any_;
  Dbu max_ = 0;
};

}  // namespace hermes
