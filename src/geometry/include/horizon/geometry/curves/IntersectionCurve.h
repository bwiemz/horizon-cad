#pragma once

#include <memory>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

/// A curve where two surfaces meet, found by fitting rather than by a closed form: a NURBS fit
/// that keeps the two surfaces it came from and its course on each.
///
/// As a Curve3 it is its fit: evaluate(), derivatives(), range() and toNurbs() are the fit's
/// (kind() is CurveKind::Intersection, not Nurbs, so code that treats NURBS curves as the kernel's
/// own B-splines does not mistake it for one). closestParameter() is searched for from the fit's
/// knots, which lie closer together where the curve bends more: the fit's own search looks at 21
/// places however long the curve is, and missed the nearer of two turns of one that comes back
/// beside itself. What it adds is the surfaces, and refined(): the exact point of both surfaces
/// that the fit approximates.
///
/// The two pcurves are parametrised by the fit's own parameter t: pcurveA()->evaluate(t) is the
/// (u, v) on surfaceA() of the fit's point at t.
class IntersectionCurve : public Curve3 {
public:
    /// @p tolerance is the farthest the fit stands from either surface (measured by the maker).
    /// @throws std::invalid_argument for a null surface, fit or pcurve.
    IntersectionCurve(std::shared_ptr<const Surface> a, std::shared_ptr<const Surface> b,
                      std::shared_ptr<const NurbsCurve> fit, std::shared_ptr<const Curve2D> onA,
                      std::shared_ptr<const Curve2D> onB, double tolerance);

    const std::shared_ptr<const Surface>& surfaceA() const { return a_; }
    const std::shared_ptr<const Surface>& surfaceB() const { return b_; }
    const std::shared_ptr<const NurbsCurve>& fit() const { return fit_; }
    const std::shared_ptr<const Curve2D>& pcurveA() const { return onA_; }
    const std::shared_ptr<const Curve2D>& pcurveB() const { return onB_; }
    /// The farthest the fit stands from either surface.
    double tolerance() const { return tolerance_; }

    /// The point on both surfaces nearest the fit's point at @p t (held to range()): Newton's
    /// method for the (u, v) on each surface that coincide, in the plane through the fit's point
    /// square to the fit's direction, from the pcurves' (u, v) at @p t. It converges to rounding
    /// where the surfaces cross. Where they are tangent, or Newton's method cannot go on (a
    /// singular step, or a non-finite value), it returns the best point reached, which may be the
    /// fit's own: check against tolerance() where that matters.
    math::Vec3 refined(double t) const;

    CurveKind kind() const override;
    math::Vec3 evaluate(double t) const override;
    CurveDerivatives derivatives(double t) const override;
    Interval range() const override;
    bool periodic() const override;
    double closestParameter(const math::Vec3& point) const override;
    /// Both surfaces and the fit moved by @p m, keeping every parameter, so the pcurves stay
    /// as they are. The tolerance is a length, so it is scaled by @p m's scale.
    std::unique_ptr<Curve3> transformed(const math::Mat4& m) const override;
    std::shared_ptr<NurbsCurve> toNurbs(double t0, double t1) const override;
    /// This curve with @p a for its first surface and @p b for its second, which are the same as
    /// those to the last bit: so that a copy of a solid shares them with its faces.
    std::shared_ptr<const IntersectionCurve> onSurfaces(std::shared_ptr<const Surface> a,
                                                        std::shared_ptr<const Surface> b) const;
    /// This curve moved by @p m, any affine matrix, which stretches no length by more than
    /// @p most: transformed() for one that is no similarity. A surface that is no B-spline becomes
    /// the B-spline it is over the curve's course, and its pcurve is found again on it; the fit
    /// keeps every parameter. Null where a surface has no such form, or the course on it cannot be
    /// followed to within the tolerance.
    std::shared_ptr<const IntersectionCurve> stretched(const math::Mat4& m, double most) const;

private:
    /// The parameter in [@p lo, @p hi] of the fit's point nearest @p point, from @p t.
    double nearestBetween(const math::Vec3& point, double lo, double t, double hi) const;

    std::shared_ptr<const Surface> a_;
    std::shared_ptr<const Surface> b_;
    std::shared_ptr<const NurbsCurve> fit_;
    std::shared_ptr<const Curve2D> onA_;
    std::shared_ptr<const Curve2D> onB_;
    double tolerance_;
    /// The fit at its knots, in order: where closestParameter() starts.
    std::vector<std::pair<double, math::Vec3>> knots_;
};

/// A stretch of a curve, between two of its parameters in either order.
struct IntersectionStretch {
    const IntersectionCurve* curve = nullptr;
    double from = 0.0;
    double to = 0.0;
};

/// @p first and then @p second as one curve of the same two surfaces, with @p first's parameters
/// (each one's negative, where that runs against its curve) and @p second's following on from
/// them; its courses run on past the end of a surface that closes. One whose ends come within
/// @p tolerance of each other is closed: they are one point. For a curve that was found in
/// parts, as one over a face's seam is, or twice, by two Booleans; and for one that closes and is
/// wanted from another place than it starts at (both are then stretches of it).
///
/// Null where the two are not of the same surfaces (in either order), where @p second does not
/// start within @p tolerance of @p first's end, and where the curve turns there (by more than a fit
/// may: the two are then branches that meet, not one).
std::shared_ptr<const IntersectionCurve> joined(const IntersectionStretch& first,
                                                const IntersectionStretch& second,
                                                double tolerance);

}  // namespace hz::geo
