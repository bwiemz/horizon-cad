#pragma once

// What leaves a surface's pole or apex where another surface passes through it (exact kernel,
// stage 4). Close to an apex a surface is a cone of lines, and the other its tangent plane, or
// where it has an apex there too a cone of lines of its own: the branches out of the apex run
// along the lines the two have in common, and how far those stand apart does not depend on the
// scale.

#include <vector>

#include "Side.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A direction in which both surfaces leave the pole.
struct CommonLine {
    math::Vec3 out;
    math::Vec2 on, other;  ///< the parameters each surface leaves by
};

struct CommonLines {
    std::vector<CommonLine> lines;
    /// Within this of an apex the branches along the lines are all there is, whether or not the
    /// surfaces come within the tolerance of one another between them. 0 where that is not known.
    double clear = 0.0;
};

/// The lines @p s leaves its pole @p p by that @p other, at @p on there, leaves by too. Not one
/// the two touch along, nor two that do not come apart by the tolerance before the box ends: the
/// surfaces touch along those.
CommonLines commonLines(const Side& s, const Pole& p, const Side& other, const Spot& on);

/// The apex of @p s at @p point; null where it has none there.
const Pole* apexAt(const Side& s, const math::Vec3& point);

}  // namespace hz::geo::intersect::detail
