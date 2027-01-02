#pragma once

// Routing layer rules and tracks for the viewer: the 'layer_info' report and
// the track lines of a view. Values that the input does not give are derived
// or left out, and always marked as such.

#include <string>
#include <string_view>
#include <vector>

#include "gui/scene/scene.hpp"

namespace hermes::gui {

/// Fills TechInfo's rules, tracks and die (stack must be set).
void add_layer_rules(TechInfo& t, const Design& d);
/// Only its via types and cut sizes: after new types were made.
void set_via_types(TechInfo& t, const Design& d);

/// DetailOptions::via_shapes for a zoom: the cuts are at least 2 pixels.
LayerMask visible_cuts(const TechInfo& t, double px_per_dbu);

/// Table of each layer's default width, spacing, pitch, RC and tracks.
/// `only`: one layer name ("" = all; an unknown name gives an empty string).
std::string layer_report(const TechInfo& t, double dbu_per_um, std::string_view only = {});

/// Names of the layers the pin has shapes on, bottom to top ("M1", "M1, M2").
/// A pin without shapes is a point the router takes to be on the lowest layer:
/// that layer, with `*assumed` set. Empty if no layer is known.
std::string pin_layer_names(const DesignSnapshot& s, const LayerStack* stack, Id pin, bool* assumed = nullptr);

/// Appends the preferred-direction tracks of routing layer `metal` inside
/// `view` (world DBU, clipped to the die), one line each, with the metal's
/// display layer as style. Nothing is added when they would be closer than
/// `min_px`; returns false then.
bool visible_tracks(const TechInfo& t, int metal, const Rect& view, Point origin, double px_per_dbu, double min_px,
                    std::vector<Instance>& out);

}  // namespace hermes::gui
