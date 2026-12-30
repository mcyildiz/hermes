#pragma once

#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/timing/sta.hpp"

namespace hermes {

/// How slack becomes the price of a net's wire.
struct TimingPriceOptions {
  double weight = 8.0;    ///< Extra price of a wire on the worst path, as a share of its length.
  double exponent = 2.0;  ///< The price goes with criticality ^ this.
};

/// Extra price per net id: weight * criticality ^ exponent. Brings the engine
/// up to date first (flushes the design, so that an attached engine sees the
/// moves). Empty if no endpoint has negative slack.
std::vector<double> net_timing_price(Design& design, StaEngine& sta, const TimingPriceOptions& opts);

}  // namespace hermes
