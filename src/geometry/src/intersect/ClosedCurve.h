#pragma once

// Internal to the geometry library: a NURBS curve whose ends meet, taken as the closed curve it
// is by the intersection library (curve/surface and curve/curve alike), so that a tangency at its
// seam is one touching, as it is for a circle (Ruling 27).

#include <memory>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A NURBS (or an intersection curve) whose domain's two ends are one point, as the periodic curve
/// it is: its parameter wraps round its domain, so that a run across its seam is one run (the
/// touching rule's closed turn) and the nearest point of a point near the seam is found on either
/// side of it. Its range() is the domain, its period the domain's width; a range within the domain
/// is a window of it, the whole domain a closed turn. NurbsCurve::periodic() is false (its
/// parametrisation does not wrap), so curve/surface and curve/curve intersection both wrap such a
/// curve here, decided by closes(), before either path sees it.
///
/// Its kind() is the wrapped curve's: code that casts by kind must cast unwrapped(c), never the
/// wrapper (a dynamic_cast of the wrapper to NurbsCurve fails, as for an IntersectionCurve).
class ClosedCurve final : public Curve3 {
public:
    explicit ClosedCurve(const Curve3& inner);
    CurveKind kind() const override;
    math::Vec3 evaluate(double t) const override;
    CurveDerivatives derivatives(double t) const override;
    Interval range() const override;
    bool periodic() const override;
    double closestParameter(const math::Vec3& point) const override;
    std::unique_ptr<Curve3> transformed(const math::Mat4& m) const override;
    std::shared_ptr<NurbsCurve> toNurbs(double t0, double t1) const override;
    const Curve3& inner() const { return inner_; }

private:
    double wrap(double t) const;
    const Curve3& inner_;
    Interval domain_;
};

/// Whether @p c is a NURBS or an intersection curve whose domain's ends are one point (to a few
/// units in the last place of their coordinates): the one decision both intersections take.
bool closes(const Curve3& c);

/// The curve a ClosedCurve wraps, or @p c itself.
const Curve3& unwrapped(const Curve3& c);

}  // namespace hz::geo::intersect::detail
