#pragma once

// LEF rules about vias, from the words of their statements to the design's
// rules (hermes/db/cut_rules.hpp, RoutingLayer). Private to the LEF/DEF reader.

#include "hermes/db/cut_rules.hpp"
#include "hermes/db/floorplan.hpp"
#include "hermes/io/lefdef.hpp"

namespace hermes::io {

/// A statement that hermes does not know, or knows in part only, is named in
/// CutRules::not_applied; it is never applied in part.
CutRules read_cut_rules(const LefCutLayer& l, double dbu);

/// MINWIDTH, MAXWIDTH, LEF58_WIDTHTABLE and MINIMUMCUT.
void read_metal_rules(const LefLayer& l, double dbu, RoutingLayer& out);

}  // namespace hermes::io
