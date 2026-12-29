#pragma once

// Tracks that metal already in place takes from the global router: power and
// ground shapes, the obstructions and power/ground pins of the cells (LEF OBS,
// shape by shape), the routing blockages of the DEF, and whole macros where
// the input lists no obstructions.
//
// Per track (of the layer's direction) the model asks where along it a
// default-rule wire can lie without a spacing violation to that metal:
//
//  * Routing is on grid, so every track is tested by itself: a shape blocks
//    it where the shape is closer to the track than half a wire plus the
//    spacing (wide shapes need more, PgNetwork::SpacingTable; obstructions
//    need what their LEF says, MasterShapes::Shape). There is no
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
//    on its strap, stacked pads, crossing straps, straps over a macro) counts
//    once, and an enclosure that sticks out adds only what sticks out.
//
// No wire passes a blocked spot on its track, however short it is, but one can
// end before it. The router's wires run from GCell center to GCell center, so
// a track loses every half of a GCell in which it is blocked: half a track per
// half. A via enclosure in the left half of a GCell closes the track to the
// left neighbour and leaves it to the right one. On the ISPD19 designs this is
// within about 1.5% of the tracks that are free from center to center; the
// blocked length alone overrates them by up to 8%, whole GCells take up to 9%
// too many. Gaps are closed across GCell borders too. The metal of a macro leaves
// the part of a GCell before it open where it covers the GCell's center: no
// wire passes there, but the cells beside the macro can be reached.
//
// `edge` is exact where `share` is an average: the tracks lost from one GCell's
// center to the next one's. The smaller share of the two GCells would be
// wrong next to a macro, whose GCell is half free up to the macro's edge.
//
// Rules the input does not give: end-of-line spacing falls back to the
// default spacing, the minimum length to the wire width. Nothing here changes
// the shapes: they stay as read, for a detailed router and for drawing.

#include <vector>

#include "hermes/db/bin_grid.hpp"
#include "hermes/db/design.hpp"
#include "hermes/route/route_usage.hpp"

namespace hermes {

/// Shares (0 .. 1) of the tracks on a layer; empty if nothing blocks it.
struct BlockedShare {
  std::vector<float> share;  ///< Per GCell: mean of its two halves.
  std::vector<float> edge;   ///< Per GCell: from its center to the center of the next GCell along the layer.
  std::vector<float> metal;  ///< Per GCell: the length covered or too close, only if asked for.
};

/// What blocks `layer`: `boxes` (whole macros), and with `lef_layers` (the
/// stack is the design's own, Design::routing_layers()) the shapes of its
/// power/ground network and of its cells, and with `blockages` also
/// Design::routing_blockages().
BlockedShare blocked_tracks(const Design& d, const LayerInfo& li, int layer, bool lef_layers, const BinGrid& g,
                            const std::vector<Rect>& boxes, double mar_factor, bool metal = false, bool blockages = true);

}  // namespace hermes
