#include "Implicit.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "TouchingRule.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/PolynomialRoots.h"

namespace hz::geo::intersect::detail {

namespace {

/// A coefficient this small, relative to the terms it is the sum of, is the rounding of those
/// terms: a few dozen units in the last place of them, with room for the dozens of operations a
/// degree-8 substitution makes. A true cancellation (a curve lying on its surface) is far below it
/// (1e-16); a curve that merely comes near is well above it (within 1e-7 of the surface's size,
/// 1e-9 of its square), and is told apart by the signed distance, not by this.
constexpr double kRoundoffRelative = 1e-12;

constexpr double kPi = std::numbers::pi;

/// What counts as zero for a polynomial's value against the size of its terms, as rootsIn takes
/// it: a double root of exact coefficients leaves 1e-30, of rounded ones 1e-16; a pair this close
/// is far inside the model tolerance and is merged by the signed distance anyway.
constexpr double kRootRelative = 1e-12;
/// How far past its own ends (in its polynomial's variable, where the whole is [-1, 1]) a chunk
/// looks for critical points, so that one at a join is found.
constexpr double kJoinOverlap = 1e-6;
/// The most chunks a conic is cut into: width <= one period, in pieces of half a turn, plus
/// the two the ends of an unaligned range can need.
constexpr int kMaxChunks = 4;

bool finite(const math::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

math::Vec3 local(const Frame& f, const math::Vec3& v) {
    return {v.dot(f.x), v.dot(f.y), v.dot(f.z)};
}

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

Poly derivative(const Poly& p) {
    Poly d;
    if (p.c.size() < 2) return constantPoly(0.0);
    d.c.resize(p.c.size() - 1);
    d.m.resize(p.c.size() - 1);
    for (std::size_t i = 1; i < p.c.size(); ++i) {
        d.c[i - 1] = static_cast<double>(i) * p.c[i];
        d.m[i - 1] = static_cast<double>(i) * p.m[i];
    }
    return d;
}

std::string curveFormOf(const Curve3& c, double t0, double t1, CurveForm& form) {
    form = CurveForm{};
    switch (c.kind()) {
        case CurveKind::Line: {
            const auto& line = static_cast<const LineCurve&>(c);
            if (!finite(line.origin()) || !finite(line.direction()) ||
                !std::isfinite(line.scale()) || line.scale() == 0.0) {
                return "the line is not finite or has no scale";
            }
            const double h = 0.5 * (t1 - t0);
            const double mid = 0.5 * (t0 + t1);
            form.line = true;
            form.a = line.origin() + line.direction() * (line.scale() * mid);
            form.b = line.direction() * (line.scale() * h);
            form.mid = mid;
            form.half = h;
            return {};
        }
        case CurveKind::Circle: {
            const auto& circle = static_cast<const CircleCurve&>(c);
            const Frame& f = circle.frame();
            if (!finite(f.origin) || !finite(f.x) || !finite(f.y) || !(circle.radius() > 0.0) ||
                !std::isfinite(circle.radius())) {
                return "the circle is not finite or has no radius";
            }
            form.a = f.origin;
            form.b = f.x * circle.radius();
            form.e = f.y * circle.radius();
            return {};
        }
        case CurveKind::Ellipse: {
            const auto& ellipse = static_cast<const EllipseCurve&>(c);
            const Frame& f = ellipse.frame();
            if (!finite(f.origin) || !finite(f.x) || !finite(f.y) ||
                !(ellipse.majorRadius() > 0.0) || !(ellipse.minorRadius() > 0.0) ||
                !std::isfinite(ellipse.majorRadius()) || !std::isfinite(ellipse.minorRadius())) {
                return "the ellipse is not finite or has no radius";
            }
            form.a = f.origin;
            form.b = f.x * ellipse.majorRadius();
            form.e = f.y * ellipse.minorRadius();
            return {};
        }
        default:
            return "no closed form";
    }
}

bool chunksOf(const CurveForm& form, double t0, double t1, std::vector<Chunk>& out) {
    out.clear();
    if (!(t1 > t0)) return true;  // a single parameter: nothing to substitute
    if (form.line) {
        Chunk ch;
        ch.a = t0;
        ch.b = t1;
        ch.lo = -1.0;
        ch.hi = 1.0;
        out.push_back(std::move(ch));
        return true;
    }
    const long first = static_cast<long>(std::floor((t0 + kPi / 2) / kPi));
    const long last = static_cast<long>(std::ceil((t1 - kPi / 2) / kPi));
    if (last - first + 1 > kMaxChunks) return false;
    for (long k = first; k <= last; ++k) {
        Chunk ch;
        ch.turn = static_cast<int>(k);
        ch.a = std::max(t0, static_cast<double>(k) * kPi - kPi / 2);
        ch.b = std::min(t1, static_cast<double>(k) * kPi + kPi / 2);
        if (!(ch.b > ch.a)) continue;
        // Within a half turn of the centre, tan(s / 2) stays in [-1, 1].
        ch.lo = std::clamp(std::tan((ch.a - static_cast<double>(k) * kPi) / 2), -1.0, 1.0);
        ch.hi = std::clamp(std::tan((ch.b - static_cast<double>(k) * kPi) / 2), -1.0, 1.0);
        out.push_back(std::move(ch));
    }
    return true;
}

RationalCurve rationalIn(const CurveForm& form, const Chunk& ch, const Frame& f) {
    const math::Vec3 a = local(f, form.a - f.origin);
    const math::Vec3 b = local(f, form.b);
    const math::Vec3 e = local(f, form.e);
    const double sign = (ch.turn % 2 == 0) ? 1.0 : -1.0;
    RationalCurve rc;
    const auto coordinate = [&](double ac, double bc, double ec) {
        if (form.line) return Poly{{ac, bc}, {std::abs(ac), std::abs(bc)}};
        // a (1 + w^2) + b (1 - w^2) + 2 e w, the half turn's cos s = (1 - w^2)/(1 + w^2) and
        // sin s = 2 w/(1 + w^2), signed for a half turn that runs against the first.
        const double bs = sign * bc;
        const double es = sign * ec;
        const double side = std::abs(ac) + std::abs(bs);
        return Poly{{ac + bs, 2.0 * es, ac - bs}, {side, 2.0 * std::abs(es), side}};
    };
    rc.x = coordinate(a.x, b.x, e.x);
    rc.y = coordinate(a.y, b.y, e.y);
    rc.z = coordinate(a.z, b.z, e.z);
    rc.d = form.line ? constantPoly(1.0) : Poly{{1.0, 0.0, 1.0}, {1.0, 0.0, 1.0}};
    return rc;
}

bool setPolynomial(Chunk& ch, Poly f) {
    for (const double v : f.c) {
        if (!std::isfinite(v)) return false;
    }
    clean(f);
    ch.zero = isRoundingZero(f);
    ch.f = std::move(f);
    return true;
}

std::vector<double> chunkNodes(const CurveForm& form, const std::vector<Chunk>& chunks, double t0,
                               double t1, bool ofDerivative) {
    std::vector<double> nodes{t0};
    std::vector<double> found;
    for (const Chunk& ch : chunks) {
        // The polynomial of each chunk is its own chart, monotone between its own critical
        // points only: a join is a node too, where the distance is measured.
        found.push_back(ch.b);
        if (ch.f.c.size() < 2) continue;
        const std::vector<double> p = ofDerivative ? derivative(ch.f).c : ch.f.c;
        // A root exactly at the join of two chunks may lie a rounding outside both: each looks a
        // little past its own end, and what falls outside the range is dropped.
        const double lo = ch.lo - kJoinOverlap;
        const double hi = ch.hi + kJoinOverlap;
        for (const math::PolynomialRoot& r : math::rootsIn(p, lo, hi, kRootRelative)) {
            found.push_back(form.line ? form.mid + form.half * r.x
                                      : ch.turn * kPi + 2.0 * std::atan(r.x));
        }
    }
    std::sort(found.begin(), found.end());
    const auto same = [](double a, double b) {
        return std::abs(a - b) <= kNodeMerge * (1.0 + std::abs(a));
    };
    for (const double t : found) {
        if (same(t, nodes.back()) || same(t, t1) || t <= nodes.back() || t >= t1) continue;
        nodes.push_back(t);
    }
    if (t1 > t0) nodes.push_back(t1);
    return nodes;
}

}  // namespace hz::geo::intersect::detail
