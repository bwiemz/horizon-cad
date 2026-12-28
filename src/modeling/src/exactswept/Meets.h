#pragma once

// Where the places of a profile stop inside a corner that a sweep's path turns at a curve.

#include <functional>
#include <memory>
#include <optional>

#include "Path.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// Where a path is, how fast it goes on there from 0 to 1, and how much it bends to its left for
/// each length that it goes.
struct Going {
    math::Vec2 at, way;
    double speed = 0.0, bend = 0.0;

    /// The same for a place that is @p left of the path all along.
    math::Vec2 beside(double left) const;
    math::Vec2 goes(double left) const { return way * (speed * (1.0 - bend * left)); }
};
Going goingAt(const PathCurve& curve, double along);

/// Where a place of a profile stops, and how much of the leg before the corner it has not run
/// through there, and of the leg after it that is left out: each a part of the whole leg.
struct Halt {
    math::Vec2 at;
    double before = 0.0, after = 0.0;
};

/// The inside of a corner between two legs, where a place that is so far left of both stops as its
/// two ways cross; or of a slanted end of one, where it stops as its way comes through the plane
/// there.
class InsideOf {
public:
    /// Between two legs; or at the start of @p after, or the end of @p before, whose plane is
    /// @p lean . p along the path where the place is. A place whose ways cross no farther than
    /// about @p near past the end of either is taken to be on the inside too.
    InsideOf(const PathCurve* before, const PathCurve* after, const math::Vec2& lean, double near);

    /// Where @p p, which is (to the left, up), stops. Refused (Refusal, Places.h) where its ways do
    /// not cross before one of the legs is at an end, or is too bent for it.
    Halt stopOf(const math::Vec2& p) const;

    /// The curve that the places @p p of a stretch of the profile stop on, in the path's (x, y) and
    /// up from it, to within @p close; null where that has too many bends.
    std::shared_ptr<const geo::NurbsCurve> curveOf(const std::function<math::Vec2(double)>& p,
                                                   double from, double to, double close) const;

private:
    [[noreturn]] void refuse() const;
    /// Newton's method for @p stop of the place @p p, from what it is; whether it found it.
    bool find(const math::Vec2& p, Halt& stop) const;

    const PathCurve* m_before;
    const PathCurve* m_after;
    math::Vec2 m_lean;
    double m_near;
    Going m_corner;  ///< the end of a slanted one
};

}  // namespace hz::model::exact
