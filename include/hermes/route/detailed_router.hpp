#pragma once

#include "hermes/db/design.hpp"
#include "hermes/route/global_router.hpp"

namespace hermes {

struct DetailedRouteResult {
  bool completed = false;
  int drc_violations = -1;  ///< -1 = not computed.
  std::size_t nets_routed = 0;
  std::vector<par::StageTime> stages;  ///< Time per stage (par::StageClock); empty = nothing ran.
};

/// Track-level router that follows the global-route guides.
class DetailedRouter {
 public:
  /// TODO(hermes): track assignment, pin access, search-and-repair DRC fixing.
  DetailedRouteResult route(const Design& design, const GlobalRouteResult& guides);
};

}  // namespace hermes
