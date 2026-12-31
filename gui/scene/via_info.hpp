#pragma once

// Text about via types: the 'via_types' command and the inspector.

#include <string>
#include <string_view>

#include "gui/scene/scene.hpp"

namespace hermes::gui {

/// "12 cuts of 0.07 x 0.07 um on Via6"; empty if the cuts are not known.
std::string via_cuts_text(const ViaTypes& types, std::int32_t type, double dbu_per_um);

/// Table of the design's via types: cuts, enclosures, resistance and source.
/// `only`: a cut layer (its types), or the name of a type (all its shapes);
/// an unknown name gives an empty string.
std::string via_type_report(const TechInfo& t, double dbu_per_um, std::string_view only = {});

}  // namespace hermes::gui
