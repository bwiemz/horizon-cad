#pragma once

#include <memory>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"

namespace hz::geo {

/// The iso-parametric curve of @p s at the fixed parameter @p fixed, exactly and at the surface's
/// own parameter: with @p alongV, C(t) = S(fixed, t); otherwise C(t) = S(t, fixed).
///
/// A Plane gives a LineCurve, a Cylinder's generator a LineCurve and its parallel a CircleCurve,
/// a Cone's generator a LineCurve and its parallel a CircleCurve, a Sphere's meridian and
/// parallel CircleCurves, a Torus's two circles likewise; the plane's scale and the cylinder's and
/// cone's axial scale are honoured. A NurbsSurface gives the exact rational NurbsCurve: its control
/// points blended in homogeneous form by the fixed parameter's basis functions, over the other
/// parameter's knots. (NurbsSurface::isoCurveU/V is a sampled polyline and stays as it is.) In a
/// direction where the surface closes the fixed parameter is taken round the seam, as evaluate()
/// takes it; otherwise it is held to the domain.
///
/// Where the parallel of a sphere (at a pole, v = +-pi/2) or of a cone (at its apex) has no
/// radius, the curve is a single point, and it is a CircleCurve of radius exactly 0: it evaluates
/// to that point at every t (derivatives zero), and closestParameter is 0. A radius within
/// 1e-14 of the surface's size of zero (what rounding leaves of cos(pi/2)) is taken as 0. Code
/// that treats the result as a circle (writing it out, taking its normal) must check the radius.
///
/// Null for a @p fixed that is not finite, a surface whose kind() names a type it is not (a
/// SurfaceKind::Nurbs that is no NurbsSurface), or a NURBS surface whose weights blend to zero.
std::shared_ptr<const Curve3> isoCurve(const Surface& s, bool alongV, double fixed);

}  // namespace hz::geo
