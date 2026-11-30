#include "Implicit.h"

#include <algorithm>
#include <cmath>

#include "horizon/geometry/surfaces/AnalyticSurfaces.h"

namespace hz::geo::intersect::detail {

namespace {

/// A coefficient this small, relative to the terms it is the sum of, is the rounding of those
/// terms: a few dozen units in the last place of them, with room for the dozens of operations a
/// degree-8 substitution makes. A true cancellation (a curve lying on its surface) is far below it
/// (1e-16); a curve that merely comes near is well above it (within 1e-7 of the surface's size,
/// 1e-9 of its square), and is told apart by the signed distance, not by this.
constexpr double kRoundoffRelative = 1e-12;

}  // namespace

Poly constantPoly(double value) {
    return {{value}, {std::abs(value)}};
}

Poly operator+(const Poly& a, const Poly& b) {
    Poly r;
    const std::size_t n = std::max(a.c.size(), b.c.size());
    r.c.assign(n, 0.0);
    r.m.assign(n, 0.0);
    for (std::size_t i = 0; i < a.c.size(); ++i) {
        r.c[i] += a.c[i];
        r.m[i] += a.m[i];
    }
    for (std::size_t i = 0; i < b.c.size(); ++i) {
        r.c[i] += b.c[i];
        r.m[i] += b.m[i];
    }
    return r;
}

Poly operator-(const Poly& a, const Poly& b) {
    return a + scaled(b, -1.0);
}

Poly operator*(const Poly& a, const Poly& b) {
    Poly r;
    r.c.assign(a.c.size() + b.c.size() - 1, 0.0);
    r.m.assign(r.c.size(), 0.0);
    for (std::size_t i = 0; i < a.c.size(); ++i) {
        for (std::size_t j = 0; j < b.c.size(); ++j) {
            r.c[i + j] += a.c[i] * b.c[j];
            r.m[i + j] += a.m[i] * b.m[j];
        }
    }
    return r;
}

Poly scaled(const Poly& a, double k) {
    Poly r = a;
    for (std::size_t i = 0; i < r.c.size(); ++i) {
        r.c[i] *= k;
        r.m[i] *= std::abs(k);
    }
    return r;
}

void clean(Poly& p) {
    for (std::size_t i = 0; i < p.c.size(); ++i) {
        if (std::abs(p.c[i]) <= kRoundoffRelative * p.m[i]) p.c[i] = 0.0;
    }
}

bool isRoundingZero(const Poly& p) {
    for (std::size_t i = 0; i < p.c.size(); ++i) {
        if (std::abs(p.c[i]) > kRoundoffRelative * p.m[i]) return false;
    }
    return true;
}

const Frame* frameOf(const Surface& s) {
    switch (s.kind()) {
        case SurfaceKind::Plane:
            return &static_cast<const Plane&>(s).frame();
        case SurfaceKind::Cylinder:
            return &static_cast<const Cylinder&>(s).frame();
        case SurfaceKind::Cone:
            return &static_cast<const Cone&>(s).frame();
        case SurfaceKind::Sphere:
            return &static_cast<const Sphere&>(s).frame();
        case SurfaceKind::Torus:
            return &static_cast<const Torus&>(s).frame();
        case SurfaceKind::Nurbs:
            return nullptr;
    }
    return nullptr;
}

bool implicitEquation(const Surface& s, const RationalCurve& curve, Poly& out) {
    const Poly& x = curve.x;
    const Poly& y = curve.y;
    const Poly& z = curve.z;
    const Poly& d = curve.d;
    switch (s.kind()) {
        case SurfaceKind::Plane:
            // The plane is z = 0 in its frame, whatever its scale.
            out = z;
            return true;
        case SurfaceKind::Cylinder: {
            const double r = static_cast<const Cylinder&>(s).radius();
            out = x * x + y * y - scaled(d * d, r * r);
            return true;
        }
        case SurfaceKind::Cone: {
            // The radius at height z is r + z tan a: v s tan a with z = v s.
            const auto& cone = static_cast<const Cone&>(s);
            const Poly rho = scaled(d, cone.radius()) + scaled(z, std::tan(cone.halfAngle()));
            out = x * x + y * y - rho * rho;
            return true;
        }
        case SurfaceKind::Sphere: {
            const double r = static_cast<const Sphere&>(s).radius();
            out = x * x + y * y + z * z - scaled(d * d, r * r);
            return true;
        }
        case SurfaceKind::Torus: {
            // (x^2 + y^2 + z^2 + R^2 - r^2)^2 = 4 R^2 (x^2 + y^2)
            const auto& torus = static_cast<const Torus&>(s);
            const double big = torus.majorRadius();
            const double small = torus.minorRadius();
            const Poly rho2 = x * x + y * y;
            const Poly q = rho2 + z * z + scaled(d * d, big * big - small * small);
            out = q * q - scaled(rho2 * d * d, 4.0 * big * big);
            return true;
        }
        case SurfaceKind::Nurbs:
            return false;
    }
    return false;
}

}  // namespace hz::geo::intersect::detail
