#include "hermes/place/timing_price.hpp"

#include <algorithm>
#include <cmath>

#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

HERMES_LOG_CHANNEL(log_tp, "place.timing");

std::vector<double> net_timing_price(Design& design, StaEngine& sta, const TimingPriceOptions& opts) {
  design.flush();
  sta.update(design);
  const double worst = sta.wns();
  HLOG_VERBOSE(log_tp, "net prices: WNS {:.2f} ps, TNS {:.2f} ps", worst, sta.tns());
  std::vector<double> price;
  if (worst >= 0.0 || opts.weight <= 0.0) return price;
  price.resize(design.num_nets());
  par::parallel_for(0, price.size(), 8192, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t n = lo; n < hi; ++n)
      price[n] = opts.weight * std::pow(std::clamp(sta.net_criticality(static_cast<Id>(n)), 0.0, 1.0), opts.exponent);
  });
  return price;
}

}  // namespace hermes
