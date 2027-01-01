#pragma once

// The sides of a loft that follows guides.

#include <cstddef>
#include <memory>
#include <vector>

#include "Pace.h"
#include "Through.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// The places on each of some sections where a side starts, and where it ends.
struct Column {
    std::vector<double> from, to;
};

/// The sides between some sections as guides steer them.
struct SteeredSides {
    /// Whether the guides run where the sides go without them, which is all that there is to say
    /// then.
    bool isIdle = false;
    std::shared_ptr<const Through> through;  ///< how they all go up, from 0 to 1
    std::vector<std::shared_ptr<const geo::Surface>> sides;
    /// The control points of the edge that each side starts with.
    std::vector<std::vector<Weighted>> edges;
};

/// The @p sides that go round @p span, each between its places on every section, @p corners being
/// where the sections have the first of those, a place for each section.
///
/// At each height there is an outline between the sections, as a loft without guides has it, on a
/// plane that turns with theirs (Pace). It is moved to where the guides go through that plane: by
/// one guide as it is; by two turned and made larger or smaller too; by three or more stretched as
/// well, each way as suits them best. Guides so near to one another that what is far from them
/// would go much farther than they do move it so in part, or not at all. What is left between it
/// and them then is shared out along it, all of it at each guide and evenly from one to the next,
/// so that a line between two corners stays one.
///
/// Where the span starts or ends at a point, the outline there is that of the section next to it,
/// as large, and it is the guides that bring it to nothing. They all go through the point, so what
/// is told by two or by three does, and what is left to share out is nothing there. What isn't told
/// so, as where there is one guide, is made larger or smaller about the middle of the outline, by
/// as much as suits them best.
///
/// The sides hold the sections, and stand off what that is between them by a fraction of
/// @p tolerance at most. Each guide is to be where a side starts, or run along one evenly
/// (strayFrom()).
///
/// Refuses guides that turn back between two sections, or that turn or shrink them away, and sides
/// that would have a crease along them that the sections do not.
SteeredSides steeredThrough(const Span& span, const std::vector<Column>& sides,
                            const std::vector<std::vector<math::Vec3>>& corners,
                            const math::ModelTolerance& tolerance);

/// Which of the guides of @p span go along one of @p sides, between its ends, but not evenly with
/// it: at another place of it on one of the sections than on the first. The sides are to be divided
/// along these.
std::vector<std::size_t> strayFrom(const Span& span, const std::vector<Column>& sides,
                                   const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
