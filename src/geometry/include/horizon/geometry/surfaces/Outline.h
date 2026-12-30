#pragma once

// Where a surface turns from someone who looks at it: the outlines a drawing shows of a round face.

#include <memory>
#include <string>
#include <vector>

#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

/// A curve of a surface along which it turns from the viewer: on one side of it the surface faces
/// them, on the other it faces away, and along it they see it edge on.
struct Outline {
    /// A line or a circle where it is one: a cylinder's, a cone's, a ball's, and a ring's seen
    /// along its axis or square to it. A B-spline otherwise, fitted within a twentieth of the
    /// tolerance.
    std::shared_ptr<const Curve3> curve;
    double t0 = 0.0, t1 = 0.0;  ///< t0 < t1
    bool closed = false;        ///< whether it ends where it starts
    /// Where a B-spline surface's runs in (u, v), at the curve's own parameter: null for a surface
    /// of any other kind, which gives that itself (Surface::invert). It goes on past the end of a
    /// surface that closes on itself.
    std::shared_ptr<const Curve2D> course;

    /// Its place on @p surface at @p t.
    math::Vec2 at(const Surface& surface, double t) const;
};

/// The outlines of a surface.
struct Outlines {
    std::vector<Outline> curves;
    /// Whether all of it is seen edge on, as a cylinder is along its axis: it covers a strip that
    /// is narrower than the tolerance, and has no outlines.
    bool edgeOn = false;
    std::string problem;  ///< what could not be followed; what was found is in curves all the same
};

/// The outlines of @p surface over @p box, looked at from far off in the direction @p toViewer (a
/// unit vector, from the surface to the viewer).
///
/// A typed surface's are found in closed form. A cylinder's and a cone's are cut to the box along
/// the axis; those of a ball and a ring are whole, whatever the box round their axes, but that a
/// ring that reaches its axis ends there. A ring's four circles, where it is seen square to its
/// axis, are cut where they cross.
///
/// A B-spline surface's are where a polynomial of its two parameters is 0: g, the area that a step
/// of each spans in the view. It is known by its coefficients on each span, which say where it has
/// no root, and where it has just one across. So none is missed, however small, but those round a
/// strip narrower than a thousandth of the tolerance. Where the surface has a sharp bend inside
/// (a knot repeated as often as its degree) or a part that is flat and seen edge on, the line where
/// the facing changes is an outline too. One that has a corner (at a knot where second derivatives
/// jump) ends there if it is seen to turn back.
Outlines outlinesOf(const Surface& surface, const intersect::UvBox& box, const math::Vec3& toViewer,
                    const math::ModelTolerance& tolerance);

}  // namespace hz::geo
