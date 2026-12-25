#pragma once

#include <optional>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// The one nappe of a cone that a patch of it is on. The two nappes of a cone near a plane are
/// nearer each other than the tolerance far out from the apex: measured from the whole cone, as
/// signedDistance() does, a curve that goes through one of them there and through the other a hair
/// on is at both in one place, and that place may be on the one the patch is not on.
class Nappe {
public:
    /// The nappe of @p s that @p box is on, up to the apex at the most; none where @p s is not a
    /// cone or the box has some of both.
    static std::optional<Nappe> of(const Surface& s, const UvBox& box);

    /// How far @p p is from the nappe, signed as signedDistance() signs it: away from the axis, and
    /// past the apex, on one side.
    double distance(const math::Vec3& p) const;
    /// The unit way in which distance() grows at @p p: past the apex, too, where the cone has no
    /// normal; the zero vector at the apex itself.
    math::Vec3 gradient(const math::Vec3& p) const;
    /// The parameters of the nappe's point nearest @p p.
    math::Vec2 foot(const math::Vec3& p) const;

    math::Vec3 apex() const { return frame_.origin + frame_.z * (tip_ * axialScale_); }
    /// How far from the apex a point within @p tolerance of both nappes can be, at the most.
    double reach(double tolerance) const;
    /// @p v without what is past the apex; empty (its end before its start) where all of it is.
    Interval within(const Interval& v) const;

private:
    Nappe(const Cone& cone, double side);

    struct Place {
        double radial;  ///< from the axis
        double out;     ///< the nappe's own radius at the point's height, below zero past the apex
        double along;   ///< from the apex along the nearest generator, below zero past the apex
    };
    Place placeOf(const math::Vec3& p) const;

    Frame frame_;
    double radius_;
    double slope_;  ///< the half-angle's tangent
    double secant_;
    double axialScale_;
    double side_;  ///< +1 where the signed radius r + s v tan a is above zero on the nappe, or -1
    double sign_;  ///< of the way du x dv points, off the axis
    double tip_;   ///< v at the apex
};

}  // namespace hz::geo::intersect::detail
