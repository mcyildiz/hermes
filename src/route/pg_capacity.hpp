#pragma once

// Tracks that power/ground metal takes from the global router.
//
// Per track (of the layer's direction) the model asks where along it a
// default-rule wire can lie without a spacing violation to PG metal:
//
//  * Routing is on grid, so every track is tested by itself: a shape blocks
//    it where the shape is closer to the track than half a wire plus the
//    spacing (wide shapes need more, PgNetwork::SpacingTable). There is no
//    separate check of the gaps across the wire. Layers without DEF TRACKS
//    have one track per pitch, spread evenly.
//  * Along the wire, a shape blocks its own length plus the end-of-line
//    spacing on both sides. What is left of a gap is closed too when it is
//    shorter than mar_factor times the shortest wire that can be made (its
//    minimum area / width):
//    gap < 2 * end-of-line spacing + mar_factor * minimum length.
//    The factor is there because a gap that just fits is hard to hit. A row of via enclosures
//    on a layer without rails so blocks like one strap.
//  * Shapes are merged per track first, so overlapping metal (an enclosure
//    on its strap, stacked pads, crossing straps) counts once, and an
//    enclosure that sticks out adds only what sticks out. PG metal under a
//    blockage (macros) is not counted a second time.
//
// A GCell loses the blocked length of its tracks over its own length, the
// unit in which the router counts demand and blockages. Gaps are closed
// across GCell borders too.
//
// Rules the input does not give: end-of-line spacing falls back to the
// default spacing, the minimum length to the wire width. Nothing here changes
// the PG shapes: they stay as read, for a detailed router and for drawing.

#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/db/design.hpp"
#include "hermes/route/route_usage.hpp"

namespace hermes {

/// Share (0 .. 1) of each GCell's tracks on `layer` lost to PG metal, on top
/// of what the rectangles `blockages` (e.g. macros) take. Empty if the layer
/// has no PG metal.
std::vector<float> pg_blocked_share(const Design& d, const PgNetwork& pg, const LayerInfo& li, int layer,
                                    const BinGrid& g, const std::vector<Rect>& blockages,
                                    double mar_factor);

}  // namespace hermes
