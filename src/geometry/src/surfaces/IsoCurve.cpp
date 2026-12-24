#include "horizon/geometry/surfaces/IsoCurve.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "../NurbsKnots.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::geo {

namespace {

/// A parallel whose radius is within this fraction of the size it was computed from (cos(pi/2)
/// is 6e-17, not 0; a cone's radius at its apex a few ulps) is a point: rounding, not geometry,
/// left the radius.
constexpr double kPointRadius = 1e-14;

using Curve = std::shared_ptr<const Curve3>;

Curve line(const math::Vec3& origin, const math::Vec3& direction, double scale) {
    return std::make_shared<LineCurve>(origin, direction, scale);
}

/// The circle of radius @p radius about @p centre in the plane spanned by @p x and @p y, whose
/// parameter runs from @p x towards @p y.
Curve circle(const math::Vec3& centre, const math::Vec3& x, const math::Vec3& y, double radius) {
    Frame f;
    f.origin = centre;
    f.x = x;
    f.y = y;
    f.z = x.cross(y);
    return std::make_shared<CircleCurve>(f, radius);
}

math::Vec3 radialOf(const Frame& f, double u) {
    return f.x * std::cos(u) + f.y * std::sin(u);
}

/// @p radius, or exactly 0 where it is rounding's leftover of @p size.
double snapped(double radius, double size) {
    return std::abs(radius) <= kPointRadius * size ? 0.0 : radius;
}

Curve planeIso(const Plane& s, bool alongV, double fixed) {
    const Frame& f = s.frame();
    if (alongV) return line(s.evaluate(fixed, 0.0), f.y, s.scale());
    return line(s.evaluate(0.0, fixed), f.x, s.scale());
}

Curve cylinderIso(const Cylinder& s, bool alongV, double fixed) {
    const Frame& f = s.frame();
    if (alongV) return line(s.evaluate(fixed, 0.0), f.z, s.axialScale());
    return circle(f.origin + f.z * (fixed * s.axialScale()), f.x, f.y, s.radius());
}

Curve coneIso(const Cone& s, bool alongV, double fixed) {
    const Frame& f = s.frame();
    const double slope = s.axialScale() * std::tan(s.halfAngle());
    if (alongV) {
        const math::Vec3 dv = radialOf(f, fixed) * slope + f.z * s.axialScale();
        return line(s.evaluate(fixed, 0.0), dv, dv.length());
    }
    const double term = fixed * slope;
    const double rho = snapped(s.radius() + term, std::max(std::abs(s.radius()), std::abs(term)));
    // Past the apex the parallel at u is half a turn round.
    const double side = rho < 0.0 ? -1.0 : 1.0;
    return circle(f.origin + f.z * (fixed * s.axialScale()), f.x * side, f.y * side, std::abs(rho));
}

Curve sphereIso(const Sphere& s, bool alongV, double fixed) {
    const Frame& f = s.frame();
    if (alongV) return circle(f.origin, radialOf(f, fixed), f.z, s.radius());
    const double rho = snapped(s.radius() * std::cos(fixed), s.radius());
    return circle(f.origin + f.z * (s.radius() * std::sin(fixed)), f.x, f.y, rho);
}

Curve torusIso(const Torus& s, bool alongV, double fixed) {
    const Frame& f = s.frame();
    if (alongV) {
        return circle(f.origin + radialOf(f, fixed) * s.majorRadius(), radialOf(f, fixed), f.z,
                      s.minorRadius());
    }
    const double rho = s.majorRadius() + s.minorRadius() * std::cos(fixed);
    return circle(f.origin + f.z * (s.minorRadius() * std::sin(fixed)), f.x, f.y,
                  s.reachesAxis() ? snapped(rho, s.minorRadius()) : rho);
}

/// @p t taken into [lo, hi]: round the seam where the direction closes, held to it otherwise.
double inDomain(double t, double lo, double hi, bool closes) {
    if (t >= lo && t <= hi) return t;
    if (closes && hi > lo) {
        const double period = hi - lo;
        const double wrapped = lo + std::fmod(std::fmod(t - lo, period) + period, period);
        return wrapped;
    }
    return std::clamp(t, lo, hi);
}

/// The basis functions of degree @p p that are non-zero at @p t, for the span they lie in
/// (The NURBS Book, A2.2): out[j] is that of control point span - p + j. @p count control points.
int basisAt(const std::vector<double>& knots, int count, int p, double t,
            std::vector<double>& out) {
    const int span = detail::knotSpan(knots.data(), count, p, t);
    out.assign(static_cast<std::size_t>(p) + 1, 0.0);
    std::vector<double> left(static_cast<std::size_t>(p) + 1, 0.0);
    std::vector<double> right(static_cast<std::size_t>(p) + 1, 0.0);
    out[0] = 1.0;
    for (int j = 1; j <= p; ++j) {
        left[static_cast<std::size_t>(j)] = t - knots[static_cast<std::size_t>(span + 1 - j)];
        right[static_cast<std::size_t>(j)] = knots[static_cast<std::size_t>(span + j)] - t;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            const double denom =
                right[static_cast<std::size_t>(r + 1)] + left[static_cast<std::size_t>(j - r)];
            const double temp = denom != 0.0 ? out[static_cast<std::size_t>(r)] / denom : 0.0;
            out[static_cast<std::size_t>(r)] =
                saved + right[static_cast<std::size_t>(r + 1)] * temp;
            saved = left[static_cast<std::size_t>(j - r)] * temp;
        }
        out[static_cast<std::size_t>(j)] = saved;
    }
    return span;
}

Curve nurbsIso(const NurbsSurface& s, bool alongV, double fixed) {
    const auto& pts = s.controlPoints();
    const auto& wts = s.weights();
    const int countU = s.controlPointCountU();
    const int countV = s.controlPointCountV();
    // The blended direction's basis at the fixed parameter; the other direction is the curve's.
    const int blendCount = alongV ? countU : countV;
    const int blendDegree = alongV ? s.degreeU() : s.degreeV();
    const std::vector<double>& blendKnots = alongV ? s.knotsU() : s.knotsV();
    const double t = alongV ? inDomain(fixed, s.uMin(), s.uMax(), s.closedU())
                            : inDomain(fixed, s.vMin(), s.vMax(), s.closedV());
    std::vector<double> basis;
    const int span = basisAt(blendKnots, blendCount, blendDegree, t, basis);

    const int curveCount = alongV ? countV : countU;
    std::vector<math::Vec3> points(static_cast<std::size_t>(curveCount));
    std::vector<double> weights(static_cast<std::size_t>(curveCount));
    for (int k = 0; k < curveCount; ++k) {
        math::Vec3 sum;  // sum of N w P
        double w = 0.0;
        for (int j = 0; j <= blendDegree; ++j) {
            const int b = span - blendDegree + j;
            const std::size_t i = static_cast<std::size_t>(alongV ? b : k);
            const std::size_t c = static_cast<std::size_t>(alongV ? k : b);
            const double nw = basis[static_cast<std::size_t>(j)] * wts[i][c];
            sum += pts[i][c] * nw;
            w += nw;
        }
        if (!(w > 0.0) || !std::isfinite(w)) return nullptr;
        points[static_cast<std::size_t>(k)] = sum / w;
        weights[static_cast<std::size_t>(k)] = w;
    }
    return std::make_shared<NurbsCurve>(std::move(points), std::move(weights),
                                        alongV ? s.knotsV() : s.knotsU(),
                                        alongV ? s.degreeV() : s.degreeU());
}

}  // namespace

std::shared_ptr<const Curve3> isoCurve(const Surface& s, bool alongV, double fixed) {
    if (!std::isfinite(fixed)) return nullptr;
    switch (s.kind()) {
        case SurfaceKind::Plane:
            return planeIso(static_cast<const Plane&>(s), alongV, fixed);
        case SurfaceKind::Cylinder:
            return cylinderIso(static_cast<const Cylinder&>(s), alongV, fixed);
        case SurfaceKind::Cone:
            return coneIso(static_cast<const Cone&>(s), alongV, fixed);
        case SurfaceKind::Sphere:
            return sphereIso(static_cast<const Sphere&>(s), alongV, fixed);
        case SurfaceKind::Torus:
            return torusIso(static_cast<const Torus&>(s), alongV, fixed);
        case SurfaceKind::Nurbs:
            if (const auto* n = dynamic_cast<const NurbsSurface*>(&s)) {
                return nurbsIso(*n, alongV, fixed);
            }
            return nullptr;
    }
    return nullptr;
}

}  // namespace hz::geo
