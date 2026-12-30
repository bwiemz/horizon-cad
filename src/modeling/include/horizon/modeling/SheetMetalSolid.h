#pragma once

#include <memory>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/SheetMetal.h"

namespace hz::model {

/// What a folded strip of sheet metal (Phase 62's strip of flat segments joined by bends) is made
/// from: the side of it, which extruded by the part's width along the bends' axis is the part, and
/// the blank it is cut from flat.
class SheetMetalSolid {
public:
    /// The closed outline of the strip folded, seen from the side: the bottom boundary walked
    /// forward, a line across the far end, the top boundary (the material's thickness off it)
    /// walked back and a line across the near end. Each flat is a draft::DraftLine running the way
    /// its boundary is walked, each bend a draft::DraftArc (counter-clockwise, as every arc is),
    /// the inside one of the bend radius and the outside one of the radius and the thickness, both
    /// about the bend's axis. The first flat runs from the origin along x, its material above it.
    ///
    /// Bend angles are signed: positive bends fold toward the material's top side, negative away;
    /// |angle| must stay below pi. Segment lengths are measured between the bends' tangent lines,
    /// as the flat pattern has them. A joint of no angle is no bend: its flats are two lines in
    /// line. Empty on invalid input.
    static std::vector<std::shared_ptr<draft::DraftEntity>> profile(const SheetMetalStrip& strip,
                                                                    const SheetMetalParams& params);

    /// Flat-pattern outline of the same body: a developedLength() x width
    /// rectangle (counter-clockwise, origin corner first). Empty on
    /// invalid input.
    static std::vector<math::Vec2> flatPattern(const SheetMetalStrip& strip,
                                               const SheetMetalParams& params, double width);
};

}  // namespace hz::model
