#pragma once

// A curve in space as a view shows it: seen from far off, straight onto the plane it is drawn on.
// A line stays a line, a circle becomes an ellipse and a B-spline a B-spline, each exactly.

#include <memory>
#include <utility>
#include <vector>

#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingProjection.h"

namespace hz::model::exact {

/// The plane a view is drawn on.
struct ViewPlane {
    math::Vec3 origin;
    math::Vec3 right, up, toViewer;  ///< unit, and square to one another

    explicit ViewPlane(const ViewProjection& view);
    /// A sketch's, seen from the side its normal points to.
    static ViewPlane ofSketch(const draft::SketchPlane& sketch);

    /// Where the view shows @p p, as a point with z = 0.
    math::Vec3 flat(const math::Vec3& p) const { return flatWay(p - origin); }
    /// What the view shows of the direction @p d.
    math::Vec3 flatWay(const math::Vec3& d) const { return {d.dot(right), d.dot(up), 0.0}; }
    /// How far @p p is from the plane, toward the viewer.
    double height(const math::Vec3& p) const { return (p - origin).dot(toViewer); }
    /// The point that the view shows at @p at, which is @p height from the plane.
    math::Vec3 place(const math::Vec3& at, double height) const {
        return origin + right * at.x + up * at.y + toViewer * height;
    }

private:
    ViewPlane() = default;
};

/// A stretch of a curve in space, as the view shows it.
struct FlatPiece {
    /// In the view's own coordinates, z = 0: a line, a circle, an ellipse or a B-spline, from
    /// @c lo to @c hi of its parameter, lo < hi.
    std::shared_ptr<const geo::Curve3> curve;
    double lo = 0.0, hi = 0.0;
    /// The curve in space, and its parameter at lo and at hi.
    std::shared_ptr<const geo::Curve3> space;
    double from = 0.0, to = 0.0;
    /// Whether the curve in space bends, but not in the view: a circle seen edge on, say. Then
    /// @c curve is a line that this stretch runs along one way.
    bool folded = false;
    math::Vec3 along;  ///< the line's direction in space, where it is folded

    /// The parameter in space of what is seen at @p s, and back.
    double timeAt(double s) const;
    double partAt(double t) const;
    /// The place in space of what is seen at @p s.
    math::Vec3 placeAt(double s) const { return space->evaluate(timeAt(s)); }
};

/// The stretch of @p curve from @p t0 to @p t1 (t0 < t1) as @p plane shows it: pieces in the order
/// of the curve's parameter, one of them wherever one will do.
///
/// There are more where the curve is seen edge on (each runs one way along its line) and where an
/// ellipse is narrow or a B-spline turns by more than a right angle, so that no piece crosses
/// itself or comes back beside itself; those share one @c curve. What is seen as a point, being no
/// longer than @p tolerance, is left out.
std::vector<FlatPiece> flattened(const std::shared_ptr<const geo::Curve3>& curve, double t0,
                                 double t1, const ViewPlane& plane, double tolerance);

}  // namespace hz::model::exact
