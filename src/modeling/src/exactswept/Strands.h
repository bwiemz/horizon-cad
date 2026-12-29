#pragma once

// A sweep's profile as it is seen along the path: what each of its curves is across it.

#include <memory>
#include <string>
#include <vector>

#include "../ExactProfile.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// Where a path is at some place, and the ways from there: along it, to its left, and up from its
/// plane. All of length 1, and square to one another.
struct Station {
    math::Vec3 at, along, left, up;
};

/// A curve of the profile, as seen along the path: each place of it is (to the left, up). A line, a
/// B-spline, or an arc of an ellipse, as an arc of a circle is where the profile is not square to
/// the path.
struct Strand {
    std::string source;
    math::Vec2 from, to;
    /// Of an arc: `middle + x cos a + y sin a`, a from @c first to @c last, which is below it where
    /// the arc runs clockwise.
    bool isRound = false;
    math::Vec2 middle, x, y;
    /// Of a B-spline: itself, with z = 0, where its parameter goes from @c first to @c last.
    std::shared_ptr<const geo::NurbsCurve> spline;
    double first = 0.0, last = 0.0;

    bool isStraight() const { return !isRound && !spline; }
    math::Vec2 at(double along) const;
    /// The way out of the profile at that place, square to the strand, as long as it is.
    math::Vec2 out(double along) const;
    /// The least that `way . p` is over its places p.
    double leastAlong(const math::Vec2& way) const;
    /// The parts of it, from 0 to 1, at which `way . p` is 0, in order; or where it comes nearest
    /// to that, once, where that is within @p near.
    std::vector<double> zerosOf(const math::Vec2& way, double near) const;
};

/// A closed outline of strands, each from corner i to corner i + 1, what is inside on the left as
/// seen from where the path goes.
struct StrandLoop {
    /// What its faces' names have after the feature's: nothing for the first region, whose faces
    /// have its name, `~region<r>` for another, and `~hole<k>` for a hole, counted through them
    /// all.
    std::string suffix;
    std::vector<Strand> strands;
    std::vector<double> gaps;  ///< how far the curves that meet at corner i miss it

    /// Whether it is one curve all round, with no corner.
    bool isWhole() const { return strands.size() == 1; }
};

struct Strands {
    std::vector<std::vector<StrandLoop>> regions;  ///< each one's outer loop, and its holes
    /// How much farther along the path the profile is, for each step to the left and up.
    math::Vec2 lean;

    double leastAlong(const math::Vec2& way) const;
    double mostAlong(const math::Vec2& way) const { return -leastAlong(way * -1.0); }
};

/// @p regions, drawn on @p plane, as they are seen at @p station, which is on it. The plane is not
/// to run along the path.
Strands strandsOf(std::vector<Region> regions, const draft::SketchPlane& plane,
                  const Station& station);

}  // namespace hz::model::exact
