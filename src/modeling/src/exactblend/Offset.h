#pragma once

// A surface moved along its normals, as a wall's inner side is.

#include <memory>
#include <string>

#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// What offsetOf() gives.
struct Offset {
    /// With the parameters of the one it was made from: its point at (u, v) is that one's, moved.
    /// Null where there is none.
    std::shared_ptr<const geo::Surface> surface;
    /// There is none because it is round towards that side, and no larger than it is moved by.
    bool isGone = false;
    std::string problem;  ///< why there is none otherwise
};

/// @p surface moved by @p by along its normal du x dv. A plane, cylinder, cone, ball or ring stays
/// one. A B-spline is fitted, well within @p tolerance, over @p box, or all round where it closes:
/// past its ends it goes on as it does up to them.
Offset offsetOf(const std::shared_ptr<const geo::Surface>& surface, double by,
                const geo::intersect::UvBox& box, const math::ModelTolerance& tolerance);

/// Whether nothing is left of @p surface, a part of which is in @p box, when it is moved so.
bool isGone(const geo::Surface& surface, double by, const geo::intersect::UvBox& box,
            const math::ModelTolerance& tolerance);

/// Where a point stands to a surface.
struct Standing {
    double off = 0.0;  ///< how far it is off, more than 0 on the side of the normal du x dv
    math::Vec3 way;    ///< the unit vector in which that grows fastest
};

/// Where @p at stands to @p surface, all of it that there can be: to a cone, the side of its tip
/// that @p near is on. For a B-spline the nearest place is looked for from @p near, a (u, v) that
/// is on the same part of it; it is where that is, in any case, afterwards. On an axis or a centre
/// there is no @c way.
Standing standingOf(const geo::Surface& surface, const math::Vec3& at, math::Vec2& near);

/// Where @p at stands to @p surface moved by @p by along its normal, as offsetOf() moves it: to
/// that itself, and not what is fitted to it, and past its ends to what it goes on as there.
Standing standingOffset(const geo::NurbsSurface& surface, double by, const math::Vec3& at,
                        math::Vec2& near);

/// The plane, sphere, cylinder, cone or torus that @p spline runs along all over, to well within
/// @p tolerance; or null.
std::unique_ptr<geo::Surface> kindOf(const geo::NurbsSurface& spline,
                                     const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
