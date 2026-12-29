#pragma once

// What a net's wire costs where it lies: its length, plus a surcharge for the
// part in GCells that are nearly full. Internal to src/place.

#include <algorithm>
#include <cmath>
#include <vector>

#include "hermes/route/route_demand.hpp"

namespace hermes {

class CongestionCost {
 public:
  /// `weight`: surcharge of a wire where the last track is taken, as a share of
  /// its length; it starts at `start` of the tracks and grows with the excess.
  CongestionCost() = default;
  CongestionCost(RouteDemand d, double weight, double start) : d_(std::move(d)), weight_(weight), start_(start) {
    nx_ = d_.grid.nx();
    ny_ = d_.grid.ny();
    if (d_.h_use.empty()) return;
    const Rect& r = d_.grid.region();
    x0_ = static_cast<double>(r.xlo);
    y0_ = static_cast<double>(r.ylo);
    fx_ = 1.0 / static_cast<double>(d_.grid.bin_width());
    fy_ = 1.0 / static_cast<double>(d_.grid.bin_height());
    const std::size_t n = static_cast<std::size_t>(nx_ + 1) * static_cast<std::size_t>(ny_ + 1);
    sum_.assign(n, {});
    diff_.assign(n, {});
    refresh();
  }

  /// Is any wire anywhere charged more than its length?
  bool any() const { return any_; }

  Dbu width() const { return d_.grid.bin_width(); }
  Dbu height() const { return d_.grid.bin_height(); }

  struct Box {
    int x0, y0, x1, y1;
    bool operator==(const Box&) const = default;
  };
  Box box(Dbu xlo, Dbu xhi, Dbu ylo, Dbu yhi) const { return {at(xlo, x0_, fx_, nx_), at(ylo, y0_, fy_, ny_), at(xhi, x0_, fx_, nx_), at(yhi, y0_, fy_, ny_)}; }

  /// Surcharge of a net with this pin box: any L or Z route in it is as likely
  /// as another, so its wires pay the average of the box.
  double surcharge(Dbu xlo, Dbu xhi, Dbu ylo, Dbu yhi) const {
    const Box b = box(xlo, xhi, ylo, yhi);
    const Sum &p = sum(b.x1 + 1, b.y1 + 1), &q = sum(b.x0, b.y1 + 1), &r = sum(b.x1 + 1, b.y0), &s = sum(b.x0, b.y0);
    const double n = static_cast<double>(b.x1 - b.x0 + 1) * static_cast<double>(b.y1 - b.y0 + 1);
    return (static_cast<double>(xhi - xlo) * (p.h - q.h - r.h + s.h) + static_cast<double>(yhi - ylo) * (p.v - q.v - r.v + s.v)) / n;
  }

  /// A net with this box comes (+1) or goes (-1). Counts from the next refresh() on.
  void add(const Box& b, double sign) {
    const double w = b.x1 - b.x0 + 1, h = b.y1 - b.y0 + 1;
    const Sum s{w > 1 ? sign / h : 0.0, h > 1 ? sign / w : 0.0};
    if (s.h == 0.0 && s.v == 0.0) return;
    const auto put = [&](int x, int y, double f) {
      Sum& d = diff_[index(x, y)];
      d.h += f * s.h;
      d.v += f * s.v;
    };
    put(b.x0, b.y0, 1);
    put(b.x1 + 1, b.y0, -1);
    put(b.x0, b.y1 + 1, -1);
    put(b.x1 + 1, b.y1 + 1, 1);
    dirty_ = true;
  }

  /// Prices for the demand as it is now.
  void refresh() {
    if (sum_.empty() || (!dirty_ && ready_)) return;
    any_ = false;
    std::vector<Sum> above(static_cast<std::size_t>(nx_) + 1);
    for (int y = 0; y < ny_; ++y) {
      Sum row{}, line{};
      for (int x = 0; x < nx_; ++x) {
        const std::size_t k = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx_) + static_cast<std::size_t>(x);
        row.h += diff_[index(x, y)].h;
        row.v += diff_[index(x, y)].v;
        Sum& a = above[static_cast<std::size_t>(x)];
        a.h += row.h;
        a.v += row.v;
        const double h = price(d_.h_use[k] + a.h, d_.h_cap[k]), v = price(d_.v_use[k] + a.v, d_.v_cap[k]);
        any_ = any_ || h > 0.0 || v > 0.0;
        line.h += h;
        line.v += v;
        const Sum& below = sum(x + 1, y);
        sum_[index(x + 1, y + 1)] = {below.h + line.h, below.v + line.v};
      }
    }
    dirty_ = false;
    ready_ = true;
  }

 private:
  struct Sum {
    double h = 0.0, v = 0.0;
  };
  static int at(Dbu v, double origin, double scale, int n) { return std::clamp(static_cast<int>((static_cast<double>(v) - origin) * scale), 0, n - 1); }
  std::size_t index(int x, int y) const { return static_cast<std::size_t>(y) * static_cast<std::size_t>(nx_ + 1) + static_cast<std::size_t>(x); }
  const Sum& sum(int x, int y) const { return sum_[index(x, y)]; }
  double price(double use, double cap) const {
    // One more wire. A closed GCell without wires is as bad as a full one.
    constexpr double kMost = 3.0;
    const double full = (use + 1.0) / std::max(cap, 1.0);
    return full <= start_ ? 0.0 : weight_ * std::min(kMost, (full - start_) / (1.0 - start_));
  }

  RouteDemand d_;
  double weight_ = 0.0, start_ = 1.0;
  int nx_ = 0, ny_ = 0;
  double x0_ = 0, y0_ = 0, fx_ = 1, fy_ = 1;
  std::vector<Sum> sum_;   ///< [y][x]: prices of the GCells left of x and below y.
  std::vector<Sum> diff_;  ///< Demand added since the start, as differences in x and y.
  bool any_ = false, dirty_ = false, ready_ = false;
};

}  // namespace hermes
