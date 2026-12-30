// A curve against a curve (exact kernel, stage 4): lines, circles and ellipses against each other
// in closed form, any pair by the general path, and pcurves in a surface's parameters (2D).

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "../PortableRandom.h"
#include "../TimeLimits.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Arc2D.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::Arc2D;
using hz::geo::Circle2D;
using hz::geo::CircleCurve;
using hz::geo::Curve2D;
using hz::geo::Curve3;
using hz::geo::EllipseCurve;
using hz::geo::Frame;
using hz::geo::Interval;
using hz::geo::Line2D;
using hz::geo::LineCurve;
using hz::geo::Nurbs2D;
using hz::geo::NurbsCurve;
using hz::geo::intersect::Contact;
using hz::geo::intersect::CurveCurveIntersection;
using hz::geo::intersect::intersect;
using hz::geo::intersect::intersect2d;
using hz::geo::intersect::Options;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

Options generalOnly() {
    Options o;
    o.closedForms = false;
    return o;
}

/// A frame in general position: tilted off the world's axes, its origin away from 0.
Frame tilted() {
    return Frame::fromAxis({1.0, -2.0, 3.0}, Vec3{1.0, 2.0, 2.0} * (1.0 / 3.0), {0.3, 1.0, 0.2});
}

/// A frame with its axis drawn at random.
Frame randomFrame(std::mt19937& rng) {
    const hz::test::Uniform u(-1.0, 1.0);
    const hz::test::Uniform o(-4.0, 4.0);
    Vec3 axis{u(rng), u(rng), u(rng)};
    while (axis.length() < 0.2) axis = {u(rng), u(rng), u(rng)};
    return Frame::fromAxis({o(rng), o(rng), o(rng)}, axis, {u(rng), u(rng), u(rng)});
}

/// The point of a frame's plane at (x, y).
Vec3 at(const Frame& f, const Vec2& p) {
    return f.origin + f.x * p.x + f.y * p.y;
}
Vec3 along(const Frame& f, const Vec2& d) {
    return f.x * d.x + f.y * d.y;
}

/// A circle or ellipse of a frame's plane, centred at @p c, its major axis at @p psi.
Frame conicFrame(const Frame& f, const Vec2& c, double psi) {
    Frame g;
    g.origin = at(f, c);
    g.x = f.x * std::cos(psi) + f.y * std::sin(psi);
    g.y = f.x * -std::sin(psi) + f.y * std::cos(psi);
    g.z = f.z;
    return g;
}

/// Every point lies on both curves within @p within, in increasing (tA, tB), inside both ranges,
/// its tolerance its distance from each.
void expectOnBoth(const CurveCurveIntersection& r, const Curve3& a, Interval ra, const Curve3& b,
                  Interval rb, double within, const std::string& what) {
    for (std::size_t k = 0; k < r.points.size(); ++k) {
        const auto& p = r.points[k];
        EXPECT_LE((p.point - a.evaluate(p.tA)).length(), within) << what << " point " << k;
        EXPECT_LE((p.point - b.evaluate(p.tB)).length(), within) << what << " point " << k;
        EXPECT_GE(p.tA, ra.min) << what;
        EXPECT_LE(p.tA, ra.max) << what;
        EXPECT_GE(p.tB, rb.min) << what;
        EXPECT_LE(p.tB, rb.max) << what;
        EXPECT_GE(p.tolerance + 1e-15, (p.point - a.evaluate(p.tA)).length()) << what;
        if (k > 0) {
            const auto& q = r.points[k - 1];
            EXPECT_TRUE(q.tA < p.tA || (q.tA == p.tA && q.tB < p.tB)) << what << " (ordered)";
        }
    }
}

/// Two results agree: the same points (in order, each within the tolerance of the other's, with
/// the same contact) and the same overlaps (their ends' points within the tolerance).
struct Tally {
    int compared = 0;
    int points = 0;
    int touching = 0;
    int overlaps = 0;
};

void expectAgreement(const CurveCurveIntersection& want, const CurveCurveIntersection& got,
                     const Curve3& a, const Curve3& b, const Curve3& ga, const Curve3& gb,
                     double tol, const std::string& what, Tally& tally) {
    ++tally.compared;
    ASSERT_TRUE(want.problem.empty()) << what << ": the reference: " << want.problem;
    EXPECT_TRUE(got.problem.empty()) << what << ": " << got.problem;
    ASSERT_EQ(got.points.size(), want.points.size()) << what;
    for (std::size_t k = 0; k < want.points.size(); ++k) {
        const auto& g = got.points[k];
        const auto& w = want.points[k];
        EXPECT_LE((g.point - w.point).length(), tol)
            << what << " point " << k << ": tA " << g.tA << " against " << w.tA;
        EXPECT_EQ(g.contact, w.contact) << what << " point " << k << " at tA " << w.tA;
        EXPECT_LE(g.tolerance, tol) << what << " point " << k;
        ++tally.points;
        if (w.contact == Contact::Touching) ++tally.touching;
    }
    ASSERT_EQ(got.overlaps.size(), want.overlaps.size()) << what;
    for (std::size_t k = 0; k < want.overlaps.size(); ++k) {
        const auto& g = got.overlaps[k];
        const auto& w = want.overlaps[k];
        EXPECT_LE((ga.evaluate(g.onA.min) - a.evaluate(w.onA.min)).length(), 2.0 * tol) << what;
        EXPECT_LE((ga.evaluate(g.onA.max) - a.evaluate(w.onA.max)).length(), 2.0 * tol) << what;
        EXPECT_LE((gb.evaluate(g.onB.min) - b.evaluate(w.onB.min)).length(), 2.0 * tol) << what;
        EXPECT_LE((gb.evaluate(g.onB.max) - b.evaluate(w.onB.max)).length(), 2.0 * tol) << what;
        EXPECT_EQ(g.sameDirection, w.sameDirection) << what;
        EXPECT_LE(g.tolerance, tol) << what;
        ++tally.overlaps;
    }
}

// ---- Random pairs that meet ----------------------------------------------------------------

/// A pair of curves, their ranges, and what they are known to give.
struct Pair {
    std::string name;
    std::shared_ptr<const Curve3> a, b;
    Interval ra, rb;
    int points = 0;        ///< how many meetings
    std::vector<Vec3> at;  ///< where, where known exactly (else empty)
    bool skip = false;     ///< ambiguous: a meeting within 1e-4 of a range's end or of a tangency
};

std::shared_ptr<const Curve3> lineThrough(const Vec3& p, const Vec3& d) {
    return std::make_shared<LineCurve>(p, d);
}

/// The roots in [-range, range] of a s^2 + b s + c, by the stable quadratic formula; ambiguous
/// where the discriminant is nearly zero or a root nearly at the range's end.
std::vector<double> quadratic(double a, double b, double c, double range, bool& ambiguous) {
    std::vector<double> roots;
    const double disc = b * b - 4.0 * a * c;
    if (std::abs(disc) < 1e-6 * (b * b + std::abs(4.0 * a * c))) {
        ambiguous = true;
        return roots;
    }
    if (disc > 0.0) {
        const double s = std::sqrt(disc);
        const double q = -0.5 * (b + (b >= 0.0 ? s : -s));
        std::vector<double> r = {q / a, c / q};
        std::sort(r.begin(), r.end());
        for (const double t : r) {
            if (std::abs(std::abs(t) - range) < 1e-4) ambiguous = true;
            if (std::abs(t) <= range) roots.push_back(t);
        }
    }
    return roots;
}

/// How many times the curve's points over its range cross the zero set of @p f, by a fine
/// sampling; ambiguous where two crossings, or a crossing and the range's end, come within a few
/// samples, or |f| dips near zero without crossing (a near tangency).
int signChanges(const Curve3& c, Interval r, const std::function<double(const Vec3&)>& f,
                bool& ambiguous) {
    constexpr int kSamples = 4000;
    int count = 0;
    double prev = f(c.evaluate(r.min));
    int last = -100;
    double scale = 0.0;
    std::vector<double> values(kSamples + 1);
    for (int i = 0; i <= kSamples; ++i) {
        values[static_cast<std::size_t>(i)] = f(c.evaluate(r.min + (r.max - r.min) * i / kSamples));
        scale = std::max(scale, std::abs(values[static_cast<std::size_t>(i)]));
    }
    for (int i = 1; i <= kSamples; ++i) {
        const double cur = values[static_cast<std::size_t>(i)];
        if ((prev < 0.0) != (cur < 0.0)) {
            if (i - last < 8 || i < 4 || i > kSamples - 4) ambiguous = true;
            last = i;
            ++count;
        }
        // A local extremum of |f| that is small: a near tangency.
        if (i < kSamples) {
            const double next = values[static_cast<std::size_t>(i + 1)];
            if (std::abs(cur) <= std::abs(prev) && std::abs(cur) <= std::abs(next) &&
                std::abs(cur) < 1e-3 * scale) {
                ambiguous = true;
            }
        }
        prev = cur;
    }
    return count;
}

/// Seeded random pairs of every closed-form kind, coplanar and not, each known to meet as many
/// times as its geometry says.
std::vector<Pair> randomPairs(int perKind) {
    std::vector<Pair> out;
    std::mt19937 rng(20261130u);
    const hz::test::Uniform u(-1.0, 1.0);
    const hz::test::Uniform unit(0.0, 1.0);
    const auto randomDir = [&]() {
        Vec3 d{u(rng), u(rng), u(rng)};
        while (d.length() < 0.2) d = {u(rng), u(rng), u(rng)};
        return d * (1.0 / d.length());
    };
    for (int i = 0; i < perKind; ++i) {
        // Two lines through one point.
        {
            Pair p;
            p.name = "line/line " + std::to_string(i);
            const Vec3 at = Vec3{u(rng), u(rng), u(rng)} * 4.0;
            Vec3 da = randomDir();
            Vec3 db = randomDir();
            while (da.cross(db).length() < 0.2) db = randomDir();
            const double sa = 8.0 * u(rng);
            const double sb = 8.0 * u(rng);
            p.a = lineThrough(at - da * sa, da);
            p.b = lineThrough(at - db * sb, db);
            p.ra = {-6.0, 6.0};
            p.rb = {-7.0, 7.0};
            p.skip = std::abs(std::abs(sa) - 6.0) < 1e-3 || std::abs(std::abs(sb) - 7.0) < 1e-3;
            if (std::abs(sa) <= 6.0 && std::abs(sb) <= 7.0) {
                p.points = 1;
                p.at.push_back(at);
            }
            out.push_back(p);
        }
        // Two lines that pass far apart.
        {
            Pair p;
            p.name = "skew lines " + std::to_string(i);
            const Vec3 o = Vec3{u(rng), u(rng), u(rng)} * 4.0;
            const Vec3 da = randomDir();
            Vec3 db = randomDir();
            while (da.cross(db).length() < 0.2) db = randomDir();
            const Vec3 n = da.cross(db) * (1.0 / da.cross(db).length());
            p.a = lineThrough(o, da);
            p.b = lineThrough(o + n * (0.01 + unit(rng)), db);
            p.ra = {-6.0, 6.0};
            p.rb = {-6.0, 6.0};
            out.push_back(p);
        }
        // A line and a circle in one plane.
        {
            Pair p;
            p.name = "line/circle " + std::to_string(i);
            const Frame f = randomFrame(rng);
            const double r = 0.5 + 2.5 * unit(rng);
            const double phi = kPi * u(rng);
            const Vec2 dir{std::cos(phi), std::sin(phi)};
            double h = 1.8 * r * u(rng);
            const double s0 = u(rng);
            p.b = std::make_shared<CircleCurve>(f, r);
            const Vec2 origin = Vec2{-dir.y, dir.x} * h + dir * s0;
            p.a = std::make_shared<LineCurve>(at(f, origin), along(f, dir));
            p.ra = {-10.0, 10.0};
            p.rb = {0.0, kTwoPi};
            if (std::abs(std::abs(h) - r) < 1e-3 * r) p.skip = true;
            if (std::abs(h) < r) {
                const double half = std::sqrt(r * r - h * h);
                p.points = 2;
                p.at.push_back(at(f, Vec2{-dir.y, dir.x} * h - dir * half));
                p.at.push_back(at(f, Vec2{-dir.y, dir.x} * h + dir * half));
            }
            out.push_back(p);
        }
        // A line through a circle's point, out of its plane.
        {
            Pair p;
            p.name = "line/circle in space " + std::to_string(i);
            const Frame f = randomFrame(rng);
            const double r = 0.5 + 2.5 * unit(rng);
            const auto circle = std::make_shared<CircleCurve>(f, r);
            const double theta = kTwoPi * unit(rng);
            const Vec3 q = circle->evaluate(theta);
            Vec3 d = randomDir();
            while (std::abs(d.dot(f.z)) < 0.2) d = randomDir();
            p.a = lineThrough(q - d * 2.0, d);
            p.b = circle;
            p.ra = {-5.0, 5.0};
            p.rb = {0.0, kTwoPi};
            p.points = 1;
            p.at.push_back(q);
            if (theta < 1e-3 || theta > kTwoPi - 1e-3) p.skip = true;
            out.push_back(p);
        }
        // Two circles in one plane.
        {
            Pair p;
            p.name = "circle/circle " + std::to_string(i);
            const Frame f = randomFrame(rng);
            const double r1 = 0.5 + 2.0 * unit(rng);
            const double r2 = 0.5 + 2.0 * unit(rng);
            const double d = 0.2 + 4.0 * unit(rng);
            const double phi = kTwoPi * unit(rng);
            const Vec2 c2{d * std::cos(phi), d * std::sin(phi)};
            p.a = std::make_shared<CircleCurve>(f, r1);
            p.b = std::make_shared<CircleCurve>(conicFrame(f, c2, 0.7 * phi), r2);
            p.ra = {0.0, kTwoPi};
            p.rb = {0.0, kTwoPi};
            const double gap = std::min(std::abs(d - (r1 + r2)), std::abs(d - std::abs(r1 - r2)));
            if (gap < 1e-3) p.skip = true;
            if (d < r1 + r2 && d > std::abs(r1 - r2)) {
                // Where they cross: along the line of centres at x, either side by y.
                const double x = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
                const double y = std::sqrt(std::max(0.0, r1 * r1 - x * x));
                const Vec2 e{std::cos(phi), std::sin(phi)};
                const Vec2 n{-e.y, e.x};
                p.points = 2;
                p.at.push_back(at(f, e * x + n * y));
                p.at.push_back(at(f, e * x - n * y));
            }
            out.push_back(p);
        }
        // Two circles through one point, in two planes.
        {
            Pair p;
            p.name = "circle/circle in space " + std::to_string(i);
            const Frame fa = randomFrame(rng);
            const double ra = 0.5 + 2.0 * unit(rng);
            const auto ca = std::make_shared<CircleCurve>(fa, ra);
            const double theta = kTwoPi * unit(rng);
            const Vec3 q = ca->evaluate(theta);
            Vec3 nb = randomDir();
            while (std::abs(nb.dot(fa.z)) > 0.9) nb = randomDir();
            const Frame fb0 = Frame::fromAxis(q, nb, randomDir());
            const double rb = 0.5 + 2.0 * unit(rng);
            Frame fb = fb0;
            fb.origin = q - fb0.x * rb;  // B(0) = q
            const auto cb = std::make_shared<CircleCurve>(fb, rb);
            // B's other meeting with A's plane, which must not be on A by chance.
            const double alpha = fb.x.dot(fa.z);
            const double beta = fb.y.dot(fa.z);
            const Vec3 other = cb->evaluate(2.0 * std::atan2(beta, alpha));
            if (std::abs((other - fa.origin).length() - ra) < 1e-3) p.skip = true;
            if (theta < 1e-3 || theta > kTwoPi - 1e-3) p.skip = true;
            p.a = ca;
            p.b = cb;
            p.ra = {0.0, kTwoPi};
            p.rb = {-1.0, -1.0 + kTwoPi};
            p.points = 1;
            p.at.push_back(q);
            out.push_back(p);
        }
        // A line and an ellipse in one plane.
        {
            Pair p;
            p.name = "line/ellipse " + std::to_string(i);
            const Frame f = randomFrame(rng);
            const double a = 1.0 + 2.0 * unit(rng);
            const double b = a * (0.3 + 0.6 * unit(rng));
            const double psi = kPi * u(rng);
            const Frame fe = conicFrame(f, {0.3, -0.2}, psi);
            p.b = std::make_shared<EllipseCurve>(fe, a, b);
            const double phi = kPi * u(rng);
            const Vec2 dir{std::cos(phi), std::sin(phi)};
            const Vec2 origin = Vec2{u(rng), u(rng)} * (1.2 * a);
            p.a = std::make_shared<LineCurve>(at(f, origin), along(f, dir));
            p.ra = {-12.0, 12.0};
            p.rb = {0.0, kTwoPi};
            // In the ellipse's frame: (o + s d) on x^2/a^2 + y^2/b^2 = 1.
            const Vec3 o3 = at(f, origin) - fe.origin;
            const Vec2 o{o3.dot(fe.x), o3.dot(fe.y)};
            const Vec2 d{along(f, dir).dot(fe.x), along(f, dir).dot(fe.y)};
            bool ambiguous = false;
            const std::vector<double> s =
                quadratic(d.x * d.x / (a * a) + d.y * d.y / (b * b),
                          2.0 * (o.x * d.x / (a * a) + o.y * d.y / (b * b)),
                          o.x * o.x / (a * a) + o.y * o.y / (b * b) - 1.0, 12.0, ambiguous);
            p.skip = ambiguous;
            p.points = static_cast<int>(s.size());
            for (const double t : s) p.at.push_back(p.a->evaluate(t));
            out.push_back(p);
        }
        // A circle, or an ellipse, and an ellipse in one plane.
        for (int kind = 0; kind < 2; ++kind) {
            Pair p;
            p.name =
                std::string(kind == 0 ? "circle/ellipse " : "ellipse/ellipse ") + std::to_string(i);
            const Frame f = randomFrame(rng);
            const double a = 1.0 + 2.0 * unit(rng);
            const double b = a * (0.3 + 0.6 * unit(rng));
            const Frame fe = conicFrame(f, {0.0, 0.0}, kPi * u(rng));
            const auto e = std::make_shared<EllipseCurve>(fe, a, b);
            const Vec2 c{1.5 * a * u(rng), 1.5 * a * u(rng)};
            const double r = 0.4 + 2.0 * unit(rng);
            if (kind == 0) {
                p.a = std::make_shared<CircleCurve>(conicFrame(f, c, kPi * u(rng)), r);
            } else {
                p.a = std::make_shared<EllipseCurve>(conicFrame(f, c, kPi * u(rng)), r,
                                                     r * (0.3 + 0.6 * unit(rng)));
            }
            p.b = e;
            p.ra = {0.0, kTwoPi};
            p.rb = {0.0, kTwoPi};
            bool ambiguous = false;
            p.points = signChanges(
                *p.a, p.ra,
                [&](const Vec3& q) {
                    const Vec3 l = q - fe.origin;
                    const double x = l.dot(fe.x) / a;
                    const double y = l.dot(fe.y) / b;
                    return x * x + y * y - 1.0;
                },
                ambiguous);
            p.skip = ambiguous;
            out.push_back(p);
        }
        // An ellipse through a circle's point, a circle through an ellipse's, and an ellipse
        // through a line's, in other planes.
        for (int kind = 0; kind < 3; ++kind) {
            Pair p;
            const Frame fa = randomFrame(rng);
            const double ra = 0.6 + 2.0 * unit(rng);
            std::shared_ptr<const Curve3> first;
            if (kind == 0) {
                first = std::make_shared<CircleCurve>(fa, ra);
            } else if (kind == 1) {
                first = std::make_shared<EllipseCurve>(fa, ra, ra * (0.3 + 0.6 * unit(rng)));
            } else {
                first = std::make_shared<LineCurve>(fa.origin, fa.x);
            }
            const double theta = kind == 2 ? 3.0 * u(rng) : kTwoPi * unit(rng);
            const Vec3 q = first->evaluate(theta);
            Vec3 nb = randomDir();
            while (std::abs(nb.dot(fa.z)) > 0.9 || std::abs(nb.dot(fa.x)) > 0.9) nb = randomDir();
            const Frame fb0 = Frame::fromAxis(q, nb, randomDir());
            const double a2 = 0.6 + 2.0 * unit(rng);
            const double b2 = a2 * (0.3 + 0.6 * unit(rng));
            Frame fb = fb0;
            fb.origin = q - fb0.x * a2;  // the second's point at 0 is q
            std::shared_ptr<const Curve3> second;
            if (kind == 1) {
                second = std::make_shared<CircleCurve>(fb, a2);
            } else {
                second = std::make_shared<EllipseCurve>(fb, a2, b2);
            }
            p.name = std::string(kind == 0   ? "circle/ellipse in space "
                                 : kind == 1 ? "ellipse/circle in space "
                                             : "line/ellipse in space ") +
                     std::to_string(i);
            p.a = first;
            p.b = second;
            p.ra = kind == 2 ? Interval{-4.0, 4.0} : Interval{0.0, kTwoPi};
            p.rb = {-2.0, -2.0 + kTwoPi};
            // The second's other meeting with the first's plane (or line) must not be on it.
            p.points = 1;
            p.at.push_back(q);
            if (kind != 2 && (theta < 1e-3 || theta > kTwoPi - 1e-3)) p.skip = true;
            bool ambiguous = false;
            const int crossings = signChanges(
                *second, p.rb, [&](const Vec3& x) { return (x - fa.origin).dot(fa.z); }, ambiguous);
            (void)crossings;
            // A second meeting near the first's plane, on it, would make the count ambiguous:
            // check the second's points' distances to the first at a fine sampling.
            for (int k = 0; k <= 2000 && !p.skip; ++k) {
                const double s = p.rb.min + (p.rb.max - p.rb.min) * k / 2000.0;
                const Vec3 x = second->evaluate(s);
                const double dist = (x - first->evaluate(first->closestParameter(x))).length();
                if (dist < 1e-3 && (x - q).length() > 1e-2) p.skip = true;
            }
            out.push_back(p);
        }
    }
    return out;
}

constexpr double kSize = 10.0;

}  // namespace

TEST(CurveCurve, LinesCirclesAndEllipses) {
    const ModelTolerance tol;
    int tested = 0;
    int hits = 0;
    for (const Pair& p : randomPairs(30)) {
        if (p.skip) continue;
        ++tested;
        const CurveCurveIntersection r = intersect(*p.a, p.ra, *p.b, p.rb, tol);
        ASSERT_TRUE(r.problem.empty()) << p.name << ": " << r.problem;
        EXPECT_TRUE(r.overlaps.empty()) << p.name;
        ASSERT_EQ(static_cast<int>(r.points.size()), p.points) << p.name;
        expectOnBoth(r, *p.a, p.ra, *p.b, p.rb, 1e-12 * kSize, p.name);
        for (const auto& pt : r.points) {
            EXPECT_EQ(pt.contact, Contact::Crossing) << p.name;
            if (!p.at.empty()) {
                double nearest = std::numeric_limits<double>::infinity();
                for (const Vec3& q : p.at) nearest = std::min(nearest, (pt.point - q).length());
                EXPECT_LE(nearest, 1e-11 * kSize) << p.name;
            }
        }
        hits += static_cast<int>(r.points.size());
    }
    EXPECT_GT(tested, 300);
    EXPECT_GT(hits, 250);
}

TEST(CurveCurve, AHalfOfAThinEllipseIsCrossedWhereItIs) {
    // A circle seen all but edge on. Its other half is no farther off than the tolerance, but is
    // not asked for: the crossing is on the half that is.
    const ModelTolerance tol = ModelTolerance::forExtent(kSize);
    const Frame f = tilted();
    const auto in = [&](double x, double y) { return f.origin + f.x * x + f.y * y; };
    std::mt19937 rng(5);
    const hz::test::Uniform part(0.15, 0.85), lean(0.4, 2.7), size(0.5, 3.0);
    for (const double thin : {1e-3, 0.1, 0.3, 0.9, 1.2, 2.0, 3.0, 4.5, 10.0, 1000.0}) {
        const EllipseCurve ellipse(f, 4.0, thin * tol.linear);
        for (int k = 0; k < 40; ++k) {
            const double lo = (k % 2) * std::numbers::pi;
            const Interval half{lo, lo + std::numbers::pi};
            const double t = lo + part(rng) * std::numbers::pi;
            const Vec3 at = ellipse.evaluate(t);
            const double turn = lean(rng);
            const Vec3 way = in(std::cos(turn), std::sin(turn)) - f.origin;
            const Vec3 side = in(-std::sin(turn), std::cos(turn)) - f.origin;
            const double radius = size(rng);
            const Frame round = Frame::fromAxis(at + side * radius, f.z, side * -1.0);
            const LineCurve line(at - way * 1.3, way);
            const CircleCurve circle(round, radius);
            const EllipseCurve oval(round, radius, 0.7 * radius);
            const auto spline = oval.toNurbs(-0.9, 0.8);
            struct Other {
                const char* name;
                const Curve3* curve;
                Interval range;
            };
            const std::vector<Other> others = {{"line", &line, {0.0, 3.0}},
                                               {"circle", &circle, {-0.9, 0.8}},
                                               {"oval", &oval, {-0.9, 0.8}},
                                               {"spline", spline.get(), spline->range()}};
            for (const Other& other : others) {
                for (const Options& how : {Options{}, generalOnly()}) {
                    for (const bool first : {true, false}) {
                        const CurveCurveIntersection met =
                            first ? intersect(ellipse, half, *other.curve, other.range, tol, how)
                                  : intersect(*other.curve, other.range, ellipse, half, tol, how);
                        const std::string what = std::string(other.name) + " and " +
                                                 std::to_string(thin) + ", " + std::to_string(k);
                        EXPECT_EQ(met.problem, "") << what;
                        EXPECT_FALSE(met.points.empty() && met.overlaps.empty()) << what;
                        double least = met.overlaps.empty() ? 1e9 : 0.0;
                        for (const auto& point : met.points) {
                            const double on = first ? point.tA : point.tB;
                            EXPECT_GE(on, half.min - 1e-9) << what;
                            EXPECT_LE(on, half.max + 1e-9) << what;
                            least = std::min(least, (point.point - at).length());
                        }
                        EXPECT_LE(least, 4.0 * tol.linear) << what;
                    }
                }
            }
        }
    }
}

TEST(CurveCurve, LinesPassingWithinTheToleranceInSpaceMeetOnce) {
    // Skew lines 0.5 tol apart (not in one plane: their offset is past a thousandth of the
    // tolerance) meet once, at their nearest approach; 1.5 tol apart, not at all.
    const ModelTolerance tol;
    const Frame f = tilted();
    for (const double k : {0.5, 0.9, -0.5, 1.1, 1.5}) {
        const LineCurve a(f.origin, f.x);
        const LineCurve b(f.origin + f.z * (k * tol.linear) + f.y * 0.3, f.x + f.y * 0.4);
        for (const Options& o : {Options{}, generalOnly()}) {
            const CurveCurveIntersection r = intersect(a, {-3.0, 3.0}, b, {-3.0, 3.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << r.problem;
            if (std::abs(k) < 1.0) {
                ASSERT_EQ(r.points.size(), 1u) << k;
                EXPECT_EQ(r.points[0].contact, Contact::Crossing) << k;
                EXPECT_NEAR(r.points[0].tolerance, 0.5 * std::abs(k) * tol.linear, 1e-12);
                EXPECT_NEAR(r.points[0].tA, -0.75, 1e-9);
            } else {
                EXPECT_TRUE(r.points.empty()) << k;
            }
        }
    }
}

// ---- The touching rule ------------------------------------------------------------------------

namespace {

/// The shapes a tangency is built from, in a plane: a line, a circle, or an ellipse.
enum class Shape { Line, Circle, Ellipse };

const char* shapeName(Shape s) {
    return s == Shape::Line ? "line" : (s == Shape::Circle ? "circle" : "ellipse");
}

/// Two curves in a plane in general position, tangent at a point and moved @c gap apart along
/// their common normal there (a negative gap pushes one into the other), with the point.
struct Tangency {
    std::string name;
    std::shared_ptr<const Curve3> a, b;
    Interval ra, rb;
    Vec3 contact;  ///< the point of tangency on b
    Vec3 normal;   ///< b's normal there, towards a
};

/// b is @p bs; a is @p as, touching b at b's parameter @p theta from outside (or, @p inside,
/// from inside a closed b), @p gap apart. The plane is @p f.
Tangency tangency(Shape as, Shape bs, bool inside, double theta, double gap, const Frame& f) {
    Tangency t;
    t.name = std::string(shapeName(as)) + (inside ? " inside " : " on ") + shapeName(bs);
    // b, in the plane's coordinates, with its point, tangent and outward normal at theta.
    Vec2 p;
    Vec2 tangent;
    Vec2 normal;
    double curvatureRadius = 1e9;
    if (bs == Shape::Line) {
        const Vec2 o{0.4, -0.3};
        const Vec2 d{std::cos(0.7), std::sin(0.7)};
        t.b = std::make_shared<LineCurve>(at(f, o), along(f, d));
        t.rb = {-6.0, 6.0};
        p = o + d * theta;
        tangent = d;
        normal = {-d.y, d.x};
    } else if (bs == Shape::Circle) {
        const double r = 1.3;
        const Vec2 c{0.2, 0.1};
        t.b = std::make_shared<CircleCurve>(conicFrame(f, c, 0.4), r);
        t.rb = {0.0, kTwoPi};
        const double angle = theta + 0.4;
        normal = {std::cos(angle), std::sin(angle)};
        p = c + normal * r;
        tangent = {-normal.y, normal.x};
        curvatureRadius = r;
    } else {
        const double a = 2.0;
        const double b = 0.9;
        const double psi = 0.6;
        const Vec2 c{-0.3, 0.2};
        t.b = std::make_shared<EllipseCurve>(conicFrame(f, c, psi), a, b);
        t.rb = {0.0, kTwoPi};
        const Vec2 ex{std::cos(psi), std::sin(psi)};
        const Vec2 ey{-std::sin(psi), std::cos(psi)};
        p = c + ex * (a * std::cos(theta)) + ey * (b * std::sin(theta));
        const Vec2 n = ex * (b * std::cos(theta)) + ey * (a * std::sin(theta));
        normal = n * (1.0 / n.length());
        tangent = {-normal.y, normal.x};
        curvatureRadius = b * b / a;  // the least: a circle inside smaller than it stays inside
    }
    const Vec2 sideOf = inside ? normal * -1.0 : normal;
    const Vec2 near = p + sideOf * gap;  // a's point nearest b
    if (as == Shape::Line) {
        t.a = std::make_shared<LineCurve>(at(f, near), along(f, tangent));
        t.ra = {-3.0, 3.0};
    } else if (as == Shape::Circle) {
        const double r = inside ? 0.4 * curvatureRadius : 0.8;
        const Vec2 c = near + sideOf * r;
        t.a = std::make_shared<CircleCurve>(conicFrame(f, c, 1.1), r);
        t.ra = {0.0, kTwoPi};
    } else {
        // An ellipse touching from outside at its parameter 2.2, its outward normal there -side.
        const double a = 1.1;
        const double b = 0.6;
        const double s = 2.2;
        const Vec2 local{a * std::cos(s), b * std::sin(s)};
        const Vec2 localNormal{b * std::cos(s), a * std::sin(s)};
        const double want = std::atan2(-sideOf.y, -sideOf.x);
        const double psi = want - std::atan2(localNormal.y, localNormal.x);
        const Vec2 ex{std::cos(psi), std::sin(psi)};
        const Vec2 ey{-std::sin(psi), std::cos(psi)};
        const Vec2 c = near - (ex * local.x + ey * local.y);
        t.a = std::make_shared<EllipseCurve>(conicFrame(f, c, psi), a, b);
        t.ra = {0.0, kTwoPi};
    }
    t.contact = at(f, p);
    t.normal = along(f, sideOf);
    return t;
}

/// Every tangency kind the closed forms cover, b's shape and a's, from outside and from inside.
struct Kind {
    Shape a, b;
    bool inside;
};
const std::vector<Kind>& tangencyKinds() {
    static const std::vector<Kind> kinds = {
        {Shape::Line, Shape::Circle, false},     {Shape::Circle, Shape::Circle, false},
        {Shape::Circle, Shape::Circle, true},    {Shape::Line, Shape::Ellipse, false},
        {Shape::Circle, Shape::Ellipse, false},  {Shape::Circle, Shape::Ellipse, true},
        {Shape::Ellipse, Shape::Ellipse, false}, {Shape::Circle, Shape::Line, false},
        {Shape::Ellipse, Shape::Line, false},    {Shape::Ellipse, Shape::Circle, false}};
    return kinds;
}

const std::vector<double>& gaps() {
    static const std::vector<double> ks = {0.5, -0.5, 0.9, -0.9, 1.1, -1.1,
                                           1.5, -1.5, 2.0, -2.0, 5.0, -5.0};
    return ks;
}

/// What a tangency @p gap tolerances apart gives: within the tolerance, one touching at the point
/// of tangency; pushed in by more, two crossings; apart by more, nothing.
void expectTheRule(const CurveCurveIntersection& r, const Tangency& t, bool swapped, double k,
                   const ModelTolerance& tol, const std::string& what) {
    ASSERT_TRUE(r.problem.empty()) << what << ": " << r.problem;
    EXPECT_TRUE(r.overlaps.empty()) << what;
    const Curve3& a = swapped ? *t.b : *t.a;
    const Curve3& b = swapped ? *t.a : *t.b;
    const Interval ra = swapped ? t.rb : t.ra;
    const Interval rb = swapped ? t.ra : t.rb;
    if (std::abs(k) < 1.0) {
        ASSERT_EQ(r.points.size(), 1u) << what;
        EXPECT_EQ(r.points[0].contact, Contact::Touching) << what;
        EXPECT_LE((r.points[0].point - t.contact).length(), tol.linear) << what;
        EXPECT_LE(r.points[0].tolerance, tol.linear) << what;
        expectOnBoth(r, a, ra, b, rb, tol.linear, what);
    } else if (k > 0.0) {
        EXPECT_TRUE(r.points.empty()) << what;
    } else {
        ASSERT_EQ(r.points.size(), 2u) << what;
        for (const auto& p : r.points) EXPECT_EQ(p.contact, Contact::Crossing) << what;
        expectOnBoth(r, a, ra, b, rb, 1e-12 * kSize, what);
    }
}

/// The tangencies in general position: each kind, each gap, at @p azimuths places along b.
template <class Fn>
void eachTangency(int azimuths, Fn&& fn) {
    const Frame f = tilted();
    for (const Kind& kind : tangencyKinds()) {
        for (const double k : gaps()) {
            for (int z = 0; z < azimuths; ++z) {
                const double theta = kind.b == Shape::Line ? -0.7 + 0.9 * z : 0.3 + 2.1 * z;
                const ModelTolerance tol;
                const Tangency t = tangency(kind.a, kind.b, kind.inside, theta, k * tol.linear, f);
                fn(t, k, t.name + " k " + std::to_string(k) + " at " + std::to_string(theta));
            }
        }
    }
}

}  // namespace

TEST(CurveCurve, TouchingFollowsTheRule) {
    const ModelTolerance tol;
    const Frame f = tilted();
    // The brief's: a line at r +- 0.5 tol from a circle's centre, in its plane; two coplanar
    // circles at r1 + r2 +- 0.5 tol.
    for (const double k : {0.5, -0.5}) {
        const CircleCurve circle(f, 2.0);
        const LineCurve line(f.origin + f.y * (2.0 + k * tol.linear), f.x);
        const CurveCurveIntersection r = intersect(line, {-5.0, 5.0}, circle, {0.0, kTwoPi}, tol);
        ASSERT_TRUE(r.problem.empty()) << r.problem;
        ASSERT_EQ(r.points.size(), 1u) << k;
        EXPECT_EQ(r.points[0].contact, Contact::Touching);
        EXPECT_NEAR(r.points[0].tA, 0.0, 1e-9);
        EXPECT_NEAR(r.points[0].tB, kPi / 2, 1e-9);

        Frame g = f;
        g.origin = f.origin + f.x * (2.0 + 1.5 + k * tol.linear);
        const CircleCurve other(g, 1.5);
        const CurveCurveIntersection c =
            intersect(circle, {0.0, kTwoPi}, other, {0.0, kTwoPi}, tol);
        ASSERT_TRUE(c.problem.empty()) << c.problem;
        ASSERT_EQ(c.points.size(), 1u) << k;
        EXPECT_EQ(c.points[0].contact, Contact::Touching);
        EXPECT_NEAR(c.points[0].tB, kPi, 1e-9);
    }
    // In general position: every kind of pair, tilted, at several places, both ways round.
    int touching = 0;
    eachTangency(3, [&](const Tangency& t, double k, const std::string& what) {
        const CurveCurveIntersection r = intersect(*t.a, t.ra, *t.b, t.rb, tol);
        expectTheRule(r, t, false, k, tol, what);
        const CurveCurveIntersection s = intersect(*t.b, t.rb, *t.a, t.ra, tol);
        expectTheRule(s, t, true, k, tol, what + " (swapped)");
        if (r.points.size() == 1u) ++touching;
    });
    EXPECT_EQ(touching, static_cast<int>(tangencyKinds().size()) * 4 * 3);
}

namespace {

/// Two circles in two planes touching at a point (both tangent to one line there), b moved in
/// space by @p gap along @p dir (0: along the difference of their curvatures, so a negative gap
/// makes them cross twice with a dip of |gap| between; 1: square to it and the tangent, so any gap
/// is a near miss); and a line along that tangent lifted out of the unmoved b's plane by @p gap,
/// a near miss of it by |gap|.
struct SpaceTangency {
    std::shared_ptr<const Curve3> a, b, still, line;
    Vec3 contact;
};

SpaceTangency spaceTangency(double gap, int dir) {
    const Frame f = tilted();
    // Local: the tangent is x; a in the xy plane, centred on +y; b in the xz plane, on +z.
    const double ra = 1.2;
    const double rb = 0.7;
    const Vec3 kappa = f.y * (1.0 / ra) - f.z * (1.0 / rb);  // a's curvature less b's
    const Vec3 k = kappa * (1.0 / kappa.length());
    const Vec3 move = dir == 0 ? k * -gap : f.x.cross(k) * gap;
    SpaceTangency s;
    Frame fa;
    fa.origin = f.origin + f.y * ra;
    fa.x = f.y * -1.0;
    fa.y = f.x;
    fa.z = fa.x.cross(fa.y);
    s.a = std::make_shared<CircleCurve>(fa, ra);  // a(0) = f.origin, a'(0) along +x
    Frame fb;
    fb.origin = f.origin + f.z * rb;
    fb.x = f.z * -1.0;
    fb.y = f.x;
    fb.z = fb.x.cross(fb.y);
    s.still = std::make_shared<CircleCurve>(fb, rb);  // b(0) = f.origin, b'(0) along +x
    fb.origin = fb.origin + move;
    s.b = std::make_shared<CircleCurve>(fb, rb);
    s.line = std::make_shared<LineCurve>(f.origin + f.y * gap, f.x);
    s.contact = f.origin;
    return s;
}

}  // namespace

TEST(CurveCurve, CurvesTouchingInSpaceFollowTheRule) {
    // Not in one plane, the separation is a distance without a side: a meeting within the
    // tolerance is one point, a touching where the curves are tangent. Two circles pushed together
    // along the difference of their curvatures cross twice (so far that the dip between passes the
    // tolerance) or touch once; moved apart, or square to it, they touch within the tolerance.
    const ModelTolerance tol;
    for (const double k : gaps()) {
        for (const int dir : {0, 1}) {
            const SpaceTangency s = spaceTangency(k * tol.linear, dir);
            const std::string what = "k " + std::to_string(k) + " dir " + std::to_string(dir);
            for (const Options& o : {Options{}, generalOnly()}) {
                const std::string how = what + (o.closedForms ? "" : " (general)");
                const CurveCurveIntersection r =
                    intersect(*s.a, {-kPi, kPi}, *s.b, {-kPi, kPi}, tol, o);
                ASSERT_TRUE(r.problem.empty()) << how << ": " << r.problem;
                if (std::abs(k) < 1.0) {
                    ASSERT_EQ(r.points.size(), 1u) << how;
                    EXPECT_EQ(r.points[0].contact, Contact::Touching) << how;
                    EXPECT_LE((r.points[0].point - s.contact).length(), tol.linear) << how;
                } else if (k > 0.0 || dir == 1) {
                    EXPECT_TRUE(r.points.empty()) << how;
                } else {
                    ASSERT_EQ(r.points.size(), 2u) << how;
                    for (const auto& p : r.points) {
                        EXPECT_EQ(p.contact, Contact::Crossing) << how;
                        EXPECT_LE(p.tolerance, 1e-12 * kSize) << how;
                    }
                }
                // A line along the tangent, lifted out of b's plane: a near miss of b by |gap|.
                if (dir == 1) continue;
                const CurveCurveIntersection l =
                    intersect(*s.line, {-2.0, 2.0}, *s.still, {-kPi, kPi}, tol, o);
                ASSERT_TRUE(l.problem.empty()) << how << ": " << l.problem;
                if (std::abs(k) < 1.0) {
                    ASSERT_EQ(l.points.size(), 1u) << how << " (line)";
                    EXPECT_EQ(l.points[0].contact, Contact::Touching) << how << " (line)";
                } else {
                    EXPECT_TRUE(l.points.empty()) << how << " (line)";
                }
            }
        }
    }
}

// ---- Overlaps ---------------------------------------------------------------------------------

TEST(CurveCurve, OverlapsAreRanges) {
    const ModelTolerance tol;
    const Frame f = tilted();
    for (const Options& o : {Options{}, generalOnly()}) {
        const std::string how = o.closedForms ? "" : " (general)";
        // Collinear segments, the same way and the other.
        {
            const LineCurve a(f.origin, f.x);
            const LineCurve b(f.origin + f.x * 1.5, f.x * 2.0, 0.5);  // b(t) = a(1.5 + t/2)
            const CurveCurveIntersection r = intersect(a, {0.0, 3.0}, b, {-1.0, 4.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            EXPECT_TRUE(r.points.empty()) << how;
            ASSERT_EQ(r.overlaps.size(), 1u) << how;
            EXPECT_NEAR(r.overlaps[0].onA.min, 1.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onA.max, 3.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onB.min, -1.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onB.max, 3.0, 1e-9) << how;
            EXPECT_TRUE(r.overlaps[0].sameDirection) << how;
            EXPECT_LE(r.overlaps[0].tolerance, tol.linear) << how;

            const LineCurve back(f.origin + f.x * 2.0, f.x * -1.0);  // back(t) = a(2 - t)
            const CurveCurveIntersection s = intersect(a, {0.0, 3.0}, back, {-0.5, 1.5}, tol, o);
            ASSERT_TRUE(s.problem.empty()) << how << s.problem;
            ASSERT_EQ(s.overlaps.size(), 1u) << how;
            EXPECT_NEAR(s.overlaps[0].onA.min, 0.5, 1e-9) << how;
            EXPECT_NEAR(s.overlaps[0].onA.max, 2.5, 1e-9) << how;
            EXPECT_NEAR(s.overlaps[0].onB.min, -0.5, 1e-9) << how;
            EXPECT_NEAR(s.overlaps[0].onB.max, 1.5, 1e-9) << how;
            EXPECT_FALSE(s.overlaps[0].sameDirection) << how;
        }
        // Two arcs of one circle; the other way round; a whole turn against an arc across its
        // seam, in an unwrapped window.
        {
            const CircleCurve a(f, 1.7);
            const CurveCurveIntersection r = intersect(a, {0.0, 2.0}, a, {1.0, 3.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            EXPECT_TRUE(r.points.empty()) << how;
            ASSERT_EQ(r.overlaps.size(), 1u) << how;
            EXPECT_NEAR(r.overlaps[0].onA.min, 1.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onA.max, 2.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onB.min, 1.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onB.max, 2.0, 1e-9) << how;
            EXPECT_TRUE(r.overlaps[0].sameDirection) << how;

            Frame flipped = f;
            flipped.y = f.y * -1.0;
            flipped.z = f.z * -1.0;
            const CircleCurve b(flipped, 1.7);  // b(t) = a(-t)
            const CurveCurveIntersection s =
                intersect(a, {0.0, 2.0}, b, {kTwoPi - 1.5, kTwoPi - 0.5}, tol, o);
            ASSERT_TRUE(s.problem.empty()) << how << s.problem;
            ASSERT_EQ(s.overlaps.size(), 1u) << how;
            EXPECT_NEAR(s.overlaps[0].onA.min, 0.5, 1e-9) << how;
            EXPECT_NEAR(s.overlaps[0].onA.max, 1.5, 1e-9) << how;
            EXPECT_NEAR(s.overlaps[0].onB.min, kTwoPi - 1.5, 1e-9) << how;
            EXPECT_NEAR(s.overlaps[0].onB.max, kTwoPi - 0.5, 1e-9) << how;
            EXPECT_FALSE(s.overlaps[0].sameDirection) << how;

            // A whole turn [0, 2 pi] against the arc [5, 7]: the arc passes the turn's seam, so
            // the turn's window holds it in two pieces.
            const CurveCurveIntersection w = intersect(a, {0.0, kTwoPi}, a, {5.0, 7.0}, tol, o);
            ASSERT_TRUE(w.problem.empty()) << how << w.problem;
            ASSERT_EQ(w.overlaps.size(), 2u) << how;
            EXPECT_NEAR(w.overlaps[0].onA.min, 0.0, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[0].onA.max, 7.0 - kTwoPi, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[0].onB.min, kTwoPi, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[0].onB.max, 7.0, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[1].onA.min, 5.0, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[1].onA.max, kTwoPi, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[1].onB.min, 5.0, 1e-9) << how;
            EXPECT_NEAR(w.overlaps[1].onB.max, kTwoPi, 1e-9) << how;
        }
        // An ellipse against an arc of itself.
        {
            const EllipseCurve e(f, 2.0, 0.7);
            const CurveCurveIntersection r = intersect(e, {0.5, 4.0}, e, {3.0, 5.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            ASSERT_EQ(r.overlaps.size(), 1u) << how;
            EXPECT_NEAR(r.overlaps[0].onA.min, 3.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onA.max, 4.0, 1e-9) << how;
        }
        // Arcs of one circle that share only an end, and collinear segments half a tolerance
        // apart end to end: a point, not an overlap.
        {
            const CircleCurve a(f, 1.7);
            const CurveCurveIntersection r = intersect(a, {0.0, 1.0}, a, {1.0, 2.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            EXPECT_TRUE(r.overlaps.empty()) << how;
            ASSERT_EQ(r.points.size(), 1u) << how;
            EXPECT_EQ(r.points[0].contact, Contact::Crossing) << how;
            EXPECT_NEAR(r.points[0].tA, 1.0, 1e-9) << how;
            EXPECT_NEAR(r.points[0].tB, 1.0, 1e-9) << how;

            const LineCurve l(f.origin, f.x);
            const LineCurve m(f.origin + f.x * (1.0 + 0.5 * tol.linear), f.x);
            const CurveCurveIntersection s = intersect(l, {0.0, 1.0}, m, {0.0, 1.0}, tol, o);
            ASSERT_TRUE(s.problem.empty()) << how << s.problem;
            EXPECT_TRUE(s.overlaps.empty()) << how;
            ASSERT_EQ(s.points.size(), 1u) << how;
            EXPECT_EQ(s.points[0].contact, Contact::Crossing) << how;
            EXPECT_NEAR(s.points[0].tA, 1.0, 1e-9) << how;
            EXPECT_NEAR(s.points[0].tB, 0.0, 1e-9) << how;
        }
    }
}

namespace {

/// A cubic NURBS curve, in a plane (@p planar) or twisting through space, its weights not all one.
std::shared_ptr<NurbsCurve> wavyCurve(bool planar) {
    const Frame f = tilted();
    std::vector<Vec3> pts;
    const std::vector<double> xs = {0.0, 0.7, 1.5, 2.1, 3.0, 3.8, 4.5};
    const std::vector<double> ys = {0.0, 0.9, -0.4, 0.6, -0.8, 0.3, 0.1};
    const std::vector<double> zs = {0.0, 0.5, 0.9, -0.3, 0.4, -0.6, 0.2};
    for (std::size_t i = 0; i < xs.size(); ++i) {
        pts.push_back(f.origin + f.x * xs[i] + f.y * ys[i] + f.z * (planar ? 0.0 : zs[i]));
    }
    return std::make_shared<NurbsCurve>(
        pts, std::vector<double>{1.0, 1.3, 0.8, 1.1, 0.9, 1.2, 1.0},
        std::vector<double>{0, 0, 0, 0, 0.3, 0.55, 0.75, 1, 1, 1, 1}, 3);
}

}  // namespace

TEST(CurveCurve, ANurbsAgainstAPartOfItselfIsAnOverlap) {
    const ModelTolerance tol;
    for (const bool planar : {true, false}) {
        const auto whole = wavyCurve(planar);
        const NurbsCurve part = whole->segment(0.2, 0.7);
        const std::string what = planar ? "planar" : "in space";
        for (const bool swapped : {false, true}) {
            const CurveCurveIntersection r =
                swapped ? intersect(part, {0.2, 0.7}, *whole, {0.0, 1.0}, tol)
                        : intersect(*whole, {0.0, 1.0}, part, {0.2, 0.7}, tol);
            ASSERT_TRUE(r.problem.empty()) << what << ": " << r.problem;
            EXPECT_TRUE(r.points.empty()) << what;
            ASSERT_EQ(r.overlaps.size(), 1u) << what;
            const auto& ov = r.overlaps[0];
            EXPECT_NEAR(ov.onA.min, 0.2, 1e-7) << what << swapped;
            EXPECT_NEAR(ov.onA.max, 0.7, 1e-7) << what << swapped;
            EXPECT_NEAR(ov.onB.min, 0.2, 1e-7) << what << swapped;
            EXPECT_NEAR(ov.onB.max, 0.7, 1e-7) << what << swapped;
            EXPECT_TRUE(ov.sameDirection) << what;
            EXPECT_LE(ov.tolerance, tol.linear) << what;
        }
    }
}

// ---- The general path against the closed forms --------------------------------------------------

TEST(CurveCurve, TheGeneralPathMatchesTheClosedForms) {
    const ModelTolerance tol;
    Tally tally;
    for (const Pair& p : randomPairs(12)) {
        if (p.skip) continue;
        const CurveCurveIntersection closed = intersect(*p.a, p.ra, *p.b, p.rb, tol);
        const CurveCurveIntersection general =
            intersect(*p.a, p.ra, *p.b, p.rb, tol, generalOnly());
        expectAgreement(closed, general, *p.a, *p.b, *p.a, *p.b, tol.linear, p.name, tally);
        expectOnBoth(general, *p.a, p.ra, *p.b, p.rb, 1e-12 * kSize, p.name + " (general)");
    }
    eachTangency(2, [&](const Tangency& t, double kk, const std::string& what) {
        (void)kk;
        const CurveCurveIntersection closed = intersect(*t.a, t.ra, *t.b, t.rb, tol);
        const CurveCurveIntersection general =
            intersect(*t.a, t.ra, *t.b, t.rb, tol, generalOnly());
        expectAgreement(closed, general, *t.a, *t.b, *t.a, *t.b, tol.linear, what, tally);
    });
    EXPECT_GT(tally.points, 300);
    EXPECT_GE(tally.touching, 80);
}

TEST(CurveCurve, NurbsFormsMatchTheClosedForms) {
    // Each typed curve replaced by its own toNurbs form (a different parameter) must meet the
    // other as the typed closed form says: an oracle for the general path that shares no code
    // with the closed forms' polynomials.
    const ModelTolerance tol;
    Tally tally;
    const auto nurbsOf = [](const Curve3& c, Interval r) {
        return std::shared_ptr<const Curve3>(c.toNurbs(r.min, r.max));
    };
    // The NURBS form's parameter where the typed curve's is t (both run from the range's start).
    eachTangency(1, [&](const Tangency& t, double k, const std::string& what) {
        (void)k;
        const CurveCurveIntersection closed = intersect(*t.a, t.ra, *t.b, t.rb, tol);
        const auto na = nurbsOf(*t.a, t.ra);
        const auto nb = nurbsOf(*t.b, t.rb);
        const Interval rna{t.ra.min, t.ra.max};
        const Interval rnb{t.rb.min, t.rb.max};
        expectAgreement(closed, intersect(*na, rna, *t.b, t.rb, tol), *t.a, *t.b, *na, *t.b,
                        tol.linear, what + " (a NURBS)", tally);
        expectAgreement(closed, intersect(*t.a, t.ra, *nb, rnb, tol), *t.a, *t.b, *t.a, *nb,
                        tol.linear, what + " (b NURBS)", tally);
    });
    for (const Pair& p : randomPairs(4)) {
        if (p.skip) continue;
        const CurveCurveIntersection closed = intersect(*p.a, p.ra, *p.b, p.rb, tol);
        const auto na = nurbsOf(*p.a, p.ra);
        const auto nb = nurbsOf(*p.b, p.rb);
        expectAgreement(closed, intersect(*na, p.ra, *nb, p.rb, tol), *p.a, *p.b, *na, *nb,
                        tol.linear, p.name + " (both NURBS)", tally);
    }
    EXPECT_GT(tally.touching, 30);
}

// ---- Ranges' ends and a closed curve's seam ---------------------------------------------------

TEST(CurveCurve, ATouchingAtARangesEndIsACrossingThere) {
    // A line touching a circle half a tolerance off (Ruling 11 and 23): a range running past the
    // tangency keeps the touching; one ending exactly at it, or short of it within the tolerance,
    // meets the other at its end, a crossing; one ending farther short, nothing. On A's range (the
    // line's) and on B's (the circle's), both paths.
    const ModelTolerance tol;
    const Frame f = tilted();
    const double r = 1.3;
    const CircleCurve circle(f, r);
    for (const double k : {0.5, -0.5}) {
        // The line touches the circle at angle pi / 2, its parameter 0 there.
        const LineCurve line(f.origin + f.y * (r + k * tol.linear), f.x);
        struct End {
            double past;  ///< how far the range runs past the tangency (negative: short of it)
            int points;
            bool touching;
        };
        // Pushed in (k < 0), a range that ends between the dip's bottom and its second crossing
        // ends nearer the circle than the bottom: the meeting is at its end (TouchingRule's
        // endRun, and B's range alike).
        const bool in = k < 0.0;
        for (const End& e : {End{1e-3, 1, true}, End{1e-6, 1, !in}, End{0.0, 1, false},
                             End{-1e-6, 1, false}, End{-1e-2, 0, false}}) {
            for (const Options& o : {Options{}, generalOnly()}) {
                const std::string what = "k " + std::to_string(k) + " past " +
                                         std::to_string(e.past) +
                                         (o.closedForms ? "" : " (general)");
                // The line's range ends there (as A).
                const CurveCurveIntersection a =
                    intersect(line, {-2.0, e.past}, circle, {0.0, kTwoPi}, tol, o);
                ASSERT_TRUE(a.problem.empty()) << what << ": " << a.problem;
                ASSERT_EQ(static_cast<int>(a.points.size()), e.points) << what << " (A's end)";
                if (e.points == 1) {
                    EXPECT_EQ(a.points[0].contact == Contact::Touching, e.touching) << what;
                    if (!e.touching) {
                        EXPECT_DOUBLE_EQ(a.points[0].tA, e.past) << what;
                    }
                    EXPECT_LE(a.points[0].tolerance, tol.linear) << what;
                }
                // The circle's range ends there (as B): angle pi / 2 is the tangency, the arc
                // runs from 0 to pi / 2 + past / r (the same distance along it).
                const double end = kPi / 2 + e.past / r;
                const CurveCurveIntersection b =
                    intersect(line, {-2.0, 2.0}, circle, {0.0, end}, tol, o);
                ASSERT_TRUE(b.problem.empty()) << what << ": " << b.problem;
                ASSERT_EQ(static_cast<int>(b.points.size()), e.points) << what << " (B's end)";
                if (e.points == 1) {
                    EXPECT_EQ(b.points[0].contact == Contact::Touching, e.touching) << what;
                    if (!e.touching) {
                        EXPECT_DOUBLE_EQ(b.points[0].tB, end) << what;
                    }
                    EXPECT_LE(b.points[0].tolerance, tol.linear) << what;
                }
            }
        }
    }
}

// A line that stops on a circle, aimed at any place inside it: its extension leaves by the far
// side, and that crossing, past the line's end, is not the line's. Aimed at the centre, the far
// crossing is the place on the circle farthest from the end, from where no step along the circle
// leads nearer to it.
TEST(CurveCurve, ALineThatStopsOnACircleMeetsItOnlyThere) {
    const ModelTolerance tol;
    const Frame f = tilted();
    const double r = 2.0;
    const CircleCurve circle(f, r);
    const EllipseCurve ellipse(f, r, r);
    const std::shared_ptr<const Curve3> net = circle.toNurbs(0.0, kTwoPi);
    for (int i = 0; i < 24; ++i) {
        const double angle = kTwoPi * i / 24.0;
        for (const double off : {0.0, 1e-9, -1e-4, 0.3, -0.9}) {
            // From outside to the circle at @p angle, along the radius turned by off.
            const Vec3 end = circle.evaluate(angle);
            const double way = angle + off;
            const Vec3 out = f.x * std::cos(way) + f.y * std::sin(way);
            const LineCurve line(end + out * 3.0, out * -1.0);
            for (const Curve3* c : {static_cast<const Curve3*>(&circle),
                                    static_cast<const Curve3*>(&ellipse), net.get()}) {
                for (const Options& o : {Options{}, generalOnly()}) {
                    SCOPED_TRACE("angle " + std::to_string(angle) + ", off " + std::to_string(off) +
                                 ", kind " + std::to_string(static_cast<int>(c->kind())) +
                                 (o.closedForms ? "" : ", general"));
                    const Interval turn = c->range();
                    const auto one = intersect(*c, turn, line, {0.0, 3.0}, tol, o);
                    ASSERT_EQ(one.problem, "");
                    ASSERT_EQ(one.points.size(), 1u);
                    EXPECT_LE((one.points[0].point - end).length(), 1e-9);
                    EXPECT_LE((c->evaluate(one.points[0].tA) - end).length(), 1e-9);
                    EXPECT_NEAR(one.points[0].tB, 3.0, 1e-9);
                    const auto two = intersect(line, {0.0, 3.0}, *c, turn, tol, o);
                    ASSERT_EQ(two.problem, "");
                    ASSERT_EQ(two.points.size(), 1u);
                    EXPECT_NEAR(two.points[0].tA, 3.0, 1e-9);
                    if (i == 0) {
                        // At the seam, which is the turn's start.
                        EXPECT_NEAR(one.points[0].tA, turn.min, 1e-9);
                        EXPECT_NEAR(two.points[0].tB, turn.min, 1e-9);
                    }
                }
            }
        }
    }
}

// Two lines whose ends are each within the tolerance of the other's line past its end, and that far
// again along it: they meet where the ends are within the tolerance of one another.
TEST(CurveCurve, EndsPastOneAnotherMeetWithinTheToleranceOnly) {
    const ModelTolerance tol;
    const Frame f = tilted();
    const LineCurve a(f.origin, f.x);
    for (const double off : {0.0, 0.5, 0.7, 0.72, 0.8, 0.99}) {
        const double d = off * tol.linear;
        const bool within = std::hypot(d, d) <= tol.linear;
        for (const Vec3& way : {f.y, (f.x + f.y).normalized(), (f.y + f.z).normalized()}) {
            for (const Options& o : {Options{}, generalOnly()}) {
                SCOPED_TRACE("off " + std::to_string(off) + (o.closedForms ? "" : ", general"));
                const LineCurve b(f.origin + f.x * (10.0 + d) + f.y * d, way);
                const auto one = intersect(a, {0.0, 10.0}, b, {0.0, 5.0}, tol, o);
                EXPECT_EQ(one.problem, "");
                EXPECT_EQ(one.points.size(), within ? 1u : 0u);
                const auto two = intersect(b, {0.0, 5.0}, a, {0.0, 10.0}, tol, o);
                EXPECT_EQ(two.problem, "");
                EXPECT_EQ(two.points.size(), within ? 1u : 0u);
            }
        }
    }
}

TEST(CurveCurve, ATangencyNearACircleSeamIsOnePoint) {
    // A whole circle touched by a line within 1e-12 to 1e-3 of its seam, either side: one point
    // in its range, the same on both paths; crossed there, two.
    const ModelTolerance tol;
    const Frame f = tilted();
    const double r = 0.9;
    const CircleCurve circle(f, r);
    for (const double offset : {0.0, 1e-12, -1e-12, 1e-9, -1e-9, 1e-6, -1e-6, 1e-3, -1e-3}) {
        const Vec3 n = f.x * std::cos(offset) + f.y * std::sin(offset);
        const Vec3 tangent = f.y * std::cos(offset) - f.x * std::sin(offset);
        for (const double k : {0.5, -0.5, -3.0}) {
            const LineCurve line(f.origin + n * (r + k * tol.linear), tangent);
            for (const bool swapped : {false, true}) {
                CurveCurveIntersection got[2];
                for (int path = 0; path < 2; ++path) {
                    const Options o = path == 0 ? Options{} : generalOnly();
                    got[path] = swapped
                                    ? intersect(line, {-1.0, 1.0}, circle, {0.0, kTwoPi}, tol, o)
                                    : intersect(circle, {0.0, kTwoPi}, line, {-1.0, 1.0}, tol, o);
                }
                const std::string what = "offset " + std::to_string(offset) + " k " +
                                         std::to_string(k) + (swapped ? " (line first)" : "");
                for (const auto& g : got) {
                    ASSERT_TRUE(g.problem.empty()) << what << ": " << g.problem;
                    ASSERT_EQ(g.points.size(), k > -1.0 ? 1u : 2u) << what;
                    for (const auto& p : g.points) {
                        const double tc = swapped ? p.tB : p.tA;
                        EXPECT_GE(tc, 0.0) << what;
                        EXPECT_LT(tc, kTwoPi) << what;
                        EXPECT_EQ(p.contact, k > -1.0 ? Contact::Touching : Contact::Crossing)
                            << what;
                    }
                }
                for (std::size_t i = 0; i < got[0].points.size() && i < got[1].points.size(); ++i) {
                    EXPECT_LE((got[0].points[i].point - got[1].points[i].point).length(),
                              tol.linear)
                        << what;
                    EXPECT_NEAR(got[0].points[i].tA, got[1].points[i].tA, 1e-6) << what;
                }
            }
        }
    }
}

// ---- Swapping the curves (Ruling 27) ----------------------------------------------------------

namespace {

/// intersect(a, b) and intersect(b, a) give the same points (count, contact, position within the
/// tolerance, tA and tB swapped) and the same overlaps (onA and onB swapped).
void expectSwappedAlike(const CurveCurveIntersection& r, const CurveCurveIntersection& s,
                        double tol, const std::string& what, int& compared) {
    ++compared;
    EXPECT_EQ(r.problem.empty(), s.problem.empty())
        << what << ": " << r.problem << " | " << s.problem;
    ASSERT_EQ(r.points.size(), s.points.size()) << what;
    // s is in increasing tB of r's order: put it in r's.
    std::vector<hz::geo::intersect::CurveCurvePoint> back = s.points;
    std::stable_sort(back.begin(), back.end(), [](const auto& l, const auto& m) {
        return l.tB < m.tB || (l.tB == m.tB && l.tA < m.tA);
    });
    for (std::size_t k = 0; k < r.points.size(); ++k) {
        EXPECT_EQ(r.points[k].contact, back[k].contact) << what << " point " << k;
        EXPECT_LE((r.points[k].point - back[k].point).length(), tol) << what << " point " << k;
        EXPECT_NEAR(r.points[k].tA, back[k].tB, 1e-9) << what << " point " << k;
        EXPECT_NEAR(r.points[k].tB, back[k].tA, 1e-9) << what << " point " << k;
    }
    ASSERT_EQ(r.overlaps.size(), s.overlaps.size()) << what;
    std::vector<hz::geo::intersect::CurveCurveOverlap> ov = s.overlaps;
    std::stable_sort(ov.begin(), ov.end(),
                     [](const auto& l, const auto& m) { return l.onB.min < m.onB.min; });
    for (std::size_t k = 0; k < r.overlaps.size(); ++k) {
        EXPECT_NEAR(r.overlaps[k].onA.min, ov[k].onB.min, 1e-9) << what;
        EXPECT_NEAR(r.overlaps[k].onA.max, ov[k].onB.max, 1e-9) << what;
        EXPECT_NEAR(r.overlaps[k].onB.min, ov[k].onA.min, 1e-9) << what;
        EXPECT_NEAR(r.overlaps[k].onB.max, ov[k].onA.max, 1e-9) << what;
        EXPECT_EQ(r.overlaps[k].sameDirection, ov[k].sameDirection) << what;
    }
}

}  // namespace

TEST(CurveCurve, SwappingTheCurvesNeverChangesTheResult) {
    // Ruling 27: a range's end is decided by the one rule whichever curve's range it is. The
    // tangencies in general position (seeded shapes, as the range-end probe drew them), each
    // curve's range cut at the point of tangency, or 1e-9, 1e-6 or 1e-3 inside or past it, on
    // either side; then two circles touching in space, cut alike.
    const ModelTolerance tol;
    std::mt19937 rng(3u);
    const hz::test::Uniform u(-1.0, 1.0);
    const hz::test::Uniform unit(0.0, 1.0);
    int compared = 0;
    const std::vector<double> pasts = {0.0, 1e-9, -1e-9, 1e-6, -1e-6, 1e-3, -1e-3};
    for (const Kind& kind : tangencyKinds()) {
        for (const double k : {0.5, -0.5, 0.9}) {
            Vec3 axis{u(rng), u(rng), u(rng)};
            while (axis.length() < 0.2) axis = {u(rng), u(rng), u(rng)};
            const Frame f =
                Frame::fromAxis(Vec3{u(rng), u(rng), u(rng)} * 3.0, axis, {u(rng), u(rng), u(rng)});
            const double theta = kind.b == Shape::Line ? 2.0 * u(rng) : kPi * (1.0 + 0.8 * u(rng));
            const Tangency t = tangency(kind.a, kind.b, kind.inside, theta, k * tol.linear, f);
            for (int which = 0; which < 2; ++which) {
                const Curve3& cut = which == 0 ? *t.a : *t.b;
                const Interval whole = which == 0 ? t.ra : t.rb;
                double tc = cut.closestParameter(t.contact);
                if (cut.periodic()) {
                    while (tc < whole.min) tc += kTwoPi;
                    while (tc > whole.max) tc -= kTwoPi;
                }
                const double speed = cut.derivatives(tc).d1.length();
                for (const double past : pasts) {
                    for (int side = 0; side < 2; ++side) {
                        Interval r = whole;
                        if (side == 0) {
                            r.max = tc + past / speed;
                            r.min = cut.periodic() ? r.max - 3.0 : whole.min;
                        } else {
                            r.min = tc - past / speed;
                            r.max = cut.periodic() ? r.min + 3.0 : whole.max;
                        }
                        const Interval ra = which == 0 ? r : t.ra;
                        const Interval rb = which == 0 ? t.rb : r;
                        const std::string what = t.name + " k " + std::to_string(k) + " cut " +
                                                 (which == 0 ? "a" : "b") + " side " +
                                                 std::to_string(side) + " past " +
                                                 std::to_string(past);
                        expectSwappedAlike(intersect(*t.a, ra, *t.b, rb, tol),
                                           intersect(*t.b, rb, *t.a, ra, tol), tol.linear, what,
                                           compared);
                        if (past == 0.0 || std::abs(past) == 1e-9) {
                            expectSwappedAlike(intersect(*t.a, ra, *t.b, rb, tol, generalOnly()),
                                               intersect(*t.b, rb, *t.a, ra, tol, generalOnly()),
                                               tol.linear, what + " (general)", compared);
                        }
                    }
                }
            }
        }
    }
    // In space: two circles touching, each cut at the contact (parameter 0) or past it.
    for (const double k : {0.5, -0.5}) {
        const SpaceTangency s = spaceTangency(k * tol.linear, 0);
        for (const double past : pasts) {
            for (const Interval& r : {Interval{-2.0, past}, Interval{-past, 2.0}}) {
                const std::string what =
                    "in space k " + std::to_string(k) + " past " + std::to_string(past);
                expectSwappedAlike(intersect(*s.a, r, *s.b, {-kPi, kPi}, tol),
                                   intersect(*s.b, {-kPi, kPi}, *s.a, r, tol), tol.linear, what,
                                   compared);
                expectSwappedAlike(intersect(*s.a, {-kPi, kPi}, *s.b, r, tol),
                                   intersect(*s.b, r, *s.a, {-kPi, kPi}, tol), tol.linear, what,
                                   compared);
            }
        }
    }
    // In 2D: a circle and an arc touching a box edge, and a pcurve's lowest point on one, the edge
    // ending at the point of tangency, or 1e-9, 1e-6 or 1e-3 short of it or past it.
    const double tol2 = 1e-9;
    const Circle2D circle({1.2, 0.7}, 0.8);
    const Arc2D arc({1.2, 0.7}, 0.8, 0.3, 2.9);  // over its top at parameter (pi/2 - 0.3)/2.6
    const Nurbs2D bump({{0.5, 2.0}, {1.5, 0.0}, {2.5, 2.0}}, {1.0, 1.4, 1.0}, {0, 0, 0, 1, 1, 1},
                       2);  // its lowest point (1.5, 1 + ...) at 0.5
    for (const double k : {0.5, -0.5}) {
        const double top = 0.7 + 0.8 + k * tol2;  // the circle's top, k tolerances above
        const double low = bump.evaluate(0.5).y - k * tol2;
        for (const double past : pasts) {
            for (int side = 0; side < 2; ++side) {
                // The edge y = level from x = -1 to x = 4, cut at x = 1.2 (+ past).
                const auto edgeAt = [&](double level, double x) {
                    return side == 0 ? Line2D({-1.0, level}, {x + past, level})
                                     : Line2D({4.0, level}, {x - past, level});
                };
                const std::string what = "2D k " + std::to_string(k) + " side " +
                                         std::to_string(side) + " past " + std::to_string(past);
                const Line2D e1 = edgeAt(top, 1.2);
                expectSwappedAlike(intersect2d(circle, {0.0, kTwoPi}, e1, {0.0, 1.0}, tol2),
                                   intersect2d(e1, {0.0, 1.0}, circle, {0.0, kTwoPi}, tol2), tol2,
                                   what + " circle", compared);
                expectSwappedAlike(intersect2d(arc, {0.0, 1.0}, e1, {0.0, 1.0}, tol2),
                                   intersect2d(e1, {0.0, 1.0}, arc, {0.0, 1.0}, tol2), tol2,
                                   what + " arc", compared);
                const Line2D e2 = edgeAt(low, bump.evaluate(0.5).x);
                expectSwappedAlike(intersect2d(bump, {0.0, 1.0}, e2, {0.0, 1.0}, tol2),
                                   intersect2d(e2, {0.0, 1.0}, bump, {0.0, 1.0}, tol2), tol2,
                                   what + " pcurve", compared);
            }
        }
    }
    EXPECT_GT(compared, 1000);
}

// ---- Review round 1
// ------------------------------------------------------------------------------

namespace {

/// Two circles in planes @p angleDeg apart, tangent at a point; B moved by @p k tolerances along
/// u = cos(phi) dk + sin(phi) w, dk their relative curvature's direction and w square to it and
/// the tangent. With phi > 0 the two nearest approaches stand k sin(phi) apart and the distance
/// between them, at the point of tangency, is k: past the tolerance (k > 1) they are two runs.
struct SpaceDip {
    std::shared_ptr<const Curve3> a, b;
    Vec3 contact;
};

SpaceDip spaceDip(double angleDeg, double phiDeg, double k, double tol, bool ellipses = false,
                  double circleB = 1.7) {
    const Vec3 p{0.3, -0.2, 0.5};
    const Vec3 t = Vec3{1.0, 0.4, -0.3} * (1.0 / Vec3{1.0, 0.4, -0.3}.length());
    const auto perp = [&](Vec3 v) {
        v = v - t * v.dot(t);
        return v * (1.0 / v.length());
    };
    const Vec3 na = perp({0.0, 0.0, 1.0});
    const Vec3 w = t.cross(na);
    const double ang = angleDeg * kPi / 180.0;
    const Vec3 nb = na * std::cos(ang) + w * std::sin(ang);
    // A circle (radius r) or an ellipse (semi-axes a, b, met at its major vertex: curvature a/b^2),
    // its centre r (or a) along its normal from the point of tangency.
    const double ra = ellipses ? 1.2 : 1.0;
    const double rb = ellipses ? 2.0 : circleB;
    const double ka = ellipses ? 1.2 / (0.8 * 0.8) : 1.0 / ra;
    const double kb = ellipses ? 2.0 / (1.4 * 1.4) : 1.0 / rb;
    const Vec3 dk = na * ka - nb * kb;
    const Vec3 dkh = dk * (1.0 / dk.length());
    const Vec3 side = t.cross(dkh);
    const double phi = phiDeg * kPi / 180.0;
    const Vec3 u = dkh * std::cos(phi) + side * std::sin(phi);
    SpaceDip d;
    Frame fa;
    fa.origin = p + na * ra;
    fa.x = na * -1.0;
    fa.y = t;
    fa.z = fa.x.cross(fa.y);
    d.a = ellipses ? std::shared_ptr<const Curve3>(std::make_shared<EllipseCurve>(fa, ra, 0.8))
                   : std::make_shared<CircleCurve>(fa, ra);
    Frame fb;
    fb.origin = p + nb * rb + u * (k * tol);
    fb.x = nb * -1.0;
    fb.y = t;
    fb.z = fb.x.cross(fb.y);
    d.b = ellipses ? std::shared_ptr<const Curve3>(std::make_shared<EllipseCurve>(fb, rb, 1.4))
                   : std::make_shared<CircleCurve>(fb, rb);
    d.contact = p;
    return d;
}

}  // namespace

TEST(CurveCurve, ADipJustPastTheToleranceInSpaceIsTwoCrossings) {
    // Review round 1, I1 (pdip): the contact of a meeting in space is decided at its nearest
    // approach. Two nearest approaches k sin(phi) apart, the distance k between them: k <= 0.9 is
    // one run, one Touching; k >= 1.05 two runs, each a Crossing (the coplanar dip just past the
    // tolerance gives two Crossings too). Typed on both paths, and each circle as a NURBS.
    const ModelTolerance tol;
    for (const double angle : {30.0, 90.0}) {
        for (const double phi : {2.0, 10.0, 30.0}) {
            for (const double k : {0.5, 0.9, 1.05, 1.2}) {
                const SpaceDip d = spaceDip(angle, phi, k, tol.linear);
                const Interval ra{-1.0, 1.0};
                const Interval rb{-1.3, 2.9};
                const auto an = std::shared_ptr<const Curve3>(d.a->toNurbs(ra.min, ra.max));
                const auto bn = std::shared_ptr<const Curve3>(d.b->toNurbs(rb.min, rb.max));
                const std::string what = "angle " + std::to_string(angle) + " phi " +
                                         std::to_string(phi) + " k " + std::to_string(k);
                const CurveCurveIntersection results[] = {
                    intersect(*d.a, ra, *d.b, rb, tol),
                    intersect(*d.a, ra, *d.b, rb, tol, generalOnly()),
                    intersect(*an, ra, *d.b, rb, tol), intersect(*d.a, ra, *bn, rb, tol)};
                for (const auto& r : results) {
                    ASSERT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                    if (k < 1.0) {
                        ASSERT_EQ(r.points.size(), 1u) << what;
                        EXPECT_EQ(r.points[0].contact, Contact::Touching) << what;
                    } else {
                        ASSERT_EQ(r.points.size(), 2u) << what;
                        for (const auto& p : r.points)
                            EXPECT_EQ(p.contact, Contact::Crossing) << what;
                    }
                    for (const auto& p : r.points) EXPECT_LE(p.tolerance, tol.linear) << what;
                }
                for (std::size_t i = 1; i < 4; ++i) {
                    ASSERT_EQ(results[i].points.size(), results[0].points.size()) << what;
                    for (std::size_t j = 0; j < results[0].points.size(); ++j) {
                        EXPECT_LE(
                            (results[i].points[j].point - results[0].points[j].point).length(),
                            tol.linear)
                            << what << " path " << i;
                    }
                }
            }
        }
    }
}

TEST(CurveCurve, ADipLiftedOutOfItsPlaneKeepsItsContact) {
    // Review round 1, I1 (plift): a line cutting a circle k tolerances deep, then lifted out of the
    // circle's plane by h tolerances (past a thousandth of the tolerance it is in no common plane
    // with it, and the distance has no side). The geometry moves by h tolerances, so the answer
    // follows the runs: 1.1 deep, two runs at every lift (two Crossings); 0.5 deep, one run (one
    // Touching) while the distance at the dip's bottom, sqrt(0.25 + h^2), is within the tolerance,
    // two runs (two Crossings) once it is not (h = 0.9).
    const ModelTolerance tol;
    const Frame f = tilted();
    const double r = 1.3;
    const CircleCurve circle(f, r);
    struct Case {
        double k, h;
        int points;
        Contact contact;
    };
    for (const Case& c :
         {Case{1.1, 0.0, 2, Contact::Crossing}, Case{1.1, 5e-4, 2, Contact::Crossing},
          Case{1.1, 2e-3, 2, Contact::Crossing}, Case{1.1, 0.01, 2, Contact::Crossing},
          Case{1.1, 0.1, 2, Contact::Crossing}, Case{1.1, 0.3, 2, Contact::Crossing},
          Case{1.1, 0.6, 2, Contact::Crossing}, Case{0.5, 0.0, 1, Contact::Touching},
          Case{0.5, 2e-3, 1, Contact::Touching}, Case{0.5, 0.1, 1, Contact::Touching},
          Case{0.5, 0.6, 1, Contact::Touching}, Case{0.5, 0.9, 2, Contact::Crossing}}) {
        const LineCurve line(f.origin + f.y * (r - c.k * tol.linear) + f.z * (c.h * tol.linear),
                             f.x);
        const std::string what = "k " + std::to_string(c.k) + " h " + std::to_string(c.h);
        for (const Options& o : {Options{}, generalOnly()}) {
            const CurveCurveIntersection res =
                intersect(line, {-2.0, 2.0}, circle, {0.0, kTwoPi}, tol, o);
            ASSERT_TRUE(res.problem.empty()) << what << ": " << res.problem;
            ASSERT_EQ(static_cast<int>(res.points.size()), c.points) << what;
            for (const auto& p : res.points) {
                EXPECT_EQ(p.contact, c.contact) << what;
                EXPECT_LE(p.tolerance, tol.linear) << what;
            }
        }
    }
}

TEST(CurveCurve, ATouchingInSpaceIsTheSamePointHoweverACurveIsParametrised) {
    // Review round 1, I2 (ps family 1): where a touching's extremum cannot be placed, it is met at
    // the centre of its stretch in the band in space (the middle of the band's edge points), not at
    // the middle of the walker's parameters there: each circle replaced by its NURBS form (another
    // parameter over the same points) meets the other at the same point, within the tolerance.
    const ModelTolerance tol;
    // Circles, ellipses, and two circles of nearly one curvature in nearly parallel planes (radii 1
    // and 1.05, 3 degrees apart: a long band, 3.4e-3 at half a tolerance, where the parameters'
    // middle and the middle in space part by many tolerances).
    for (const int shapes : {0, 1, 2}) {
        for (const double angle : shapes == 2 ? std::vector<double>{3.0}
                                              : std::vector<double>{30.0, 60.0, 90.0, 120.0}) {
            for (const double phi : {10.0, 30.0, 60.0}) {
                for (const double k : {0.5, 0.9}) {
                    const bool ellipses = shapes == 1;
                    const SpaceDip d =
                        spaceDip(angle, phi, k, tol.linear, ellipses, shapes == 2 ? 1.05 : 1.7);
                    const Interval ra{-1.3, 2.9};
                    const Interval rb{-2.1, 1.7};
                    const auto an = std::shared_ptr<const Curve3>(d.a->toNurbs(ra.min, ra.max));
                    const auto bn = std::shared_ptr<const Curve3>(d.b->toNurbs(rb.min, rb.max));
                    const std::string what = "angle " + std::to_string(angle) + " phi " +
                                             std::to_string(phi) + " k " + std::to_string(k);
                    const CurveCurveIntersection typed = intersect(*d.a, ra, *d.b, rb, tol);
                    ASSERT_EQ(typed.points.size(), 1u) << what;
                    EXPECT_EQ(typed.points[0].contact, Contact::Touching) << what;
                    for (const CurveCurveIntersection& r :
                         {intersect(*an, ra, *d.b, rb, tol), intersect(*d.a, ra, *bn, rb, tol),
                          intersect(*an, ra, *bn, rb, tol)}) {
                        ASSERT_EQ(r.points.size(), 1u) << what;
                        EXPECT_EQ(r.points[0].contact, Contact::Touching) << what;
                        EXPECT_LE((r.points[0].point - typed.points[0].point).length(), tol.linear)
                            << what
                            << (shapes == 1 ? " (ellipses)" : (shapes == 2 ? " (near)" : ""));
                    }
                }
            }
        }
    }
}

namespace {

/// A cubic NURBS of @p n control points evenly along x, their heights (and depths, out of a
/// plane) seeded.
std::shared_ptr<NurbsCurve> wigglyCurve(std::mt19937& rng, int n, bool planar) {
    const hz::test::Uniform u(-1.0, 1.0);
    std::vector<Vec3> pts;
    std::vector<double> weights;
    for (int i = 0; i < n; ++i) {
        const double y = u(rng);
        const double z = u(rng);
        pts.push_back({4.0 * i / (n - 1), y, planar ? 0.0 : z});
        weights.push_back(1.0);
    }
    std::vector<double> knots(4, 0.0);
    for (int i = 1; i < n - 3; ++i) knots.push_back(static_cast<double>(i) / (n - 3));
    knots.insert(knots.end(), 4, 1.0);
    return std::make_shared<NurbsCurve>(pts, weights, knots, 3);
}

}  // namespace

TEST(CurveCurve, ANurbsAgainstANearlyCoincidentCopyIsOneOverlap) {
    // Review round 1, I3 (pdup): a wiggly NURBS of 20 or 50 control points against its own copy
    // moved half a tolerance: within the tolerance all along, one overlap of the whole of both, on
    // every path. (A node measured from a far nearest point once read 0.7 apart and split it.)
    const ModelTolerance tol;
    std::mt19937 rng(5u);
    for (const int n : {20, 50}) {
        for (const bool planar : {true, false}) {
            const auto a = wigglyCurve(rng, n, planar);
            for (const Vec3& dir :
                 {Vec3{0.0, 1.0, 0.0}, Vec3{0.6, 0.8, 0.0}, Vec3{0.0, 0.6, 0.8}}) {
                if (planar && dir.z != 0.0) continue;
                std::vector<Vec3> pts = a->controlPoints();
                for (Vec3& q : pts) q = q + dir * (0.5 * tol.linear);
                const NurbsCurve b(pts, a->weights(), a->knots(), a->degree());
                const std::string what = "n " + std::to_string(n) +
                                         (planar ? " planar" : " space") + " dir " +
                                         std::to_string(dir.x) + "," + std::to_string(dir.y) + "," +
                                         std::to_string(dir.z);
                const CurveCurveIntersection r = intersect(*a, {0.0, 1.0}, b, {0.0, 1.0}, tol);
                EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                EXPECT_TRUE(r.points.empty()) << what << ": " << r.points.size() << " points";
                ASSERT_EQ(r.overlaps.size(), 1u) << what;
                EXPECT_NEAR(r.overlaps[0].onA.min, 0.0, 1e-6) << what;
                EXPECT_NEAR(r.overlaps[0].onA.max, 1.0, 1e-6) << what;
                EXPECT_NEAR(r.overlaps[0].onB.min, 0.0, 1e-6) << what;
                EXPECT_NEAR(r.overlaps[0].onB.max, 1.0, 1e-6) << what;
                EXPECT_TRUE(r.overlaps[0].sameDirection) << what;
                EXPECT_LE(r.overlaps[0].tolerance, tol.linear) << what;
            }
        }
    }
}

TEST(CurveCurve, CoaxialCirclesWithinTheToleranceAreOneOverlap) {
    // Review round 1, I4 (pcoax): two circles about one axis, in parallel planes a little apart,
    // their radii equal or 0.3 tol apart: within the tolerance all along, one overlap and no
    // problem (the closed form once refined everywhere and reached its ceiling).
    const ModelTolerance tol;
    const Frame f = Frame::fromAxis({0.3, 0.1, -0.2}, Vec3{0.1, 0.2, 1.0}, {1.0, 0.0, 0.0});
    for (const double radius : {1.0, 10.0}) {
        for (const double lift : {2e-3, 0.5, 0.9}) {
            for (const double dr : {0.0, 0.3}) {
                for (const double window : {kTwoPi, 1.0}) {
                    const CircleCurve a(f, radius);
                    Frame g = f;
                    g.origin = f.origin + f.z * (lift * tol.linear);
                    const CircleCurve b(g, radius + dr * tol.linear);
                    const std::string what = "radius " + std::to_string(radius) + " lift " +
                                             std::to_string(lift) + " dr " + std::to_string(dr) +
                                             " window " + std::to_string(window);
                    for (const Options& o : {Options{}, generalOnly()}) {
                        const CurveCurveIntersection r =
                            intersect(a, {0.0, window}, b, {0.0, kTwoPi}, tol, o);
                        EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                        EXPECT_TRUE(r.points.empty()) << what;
                        ASSERT_EQ(r.overlaps.size(), 1u) << what;
                        EXPECT_NEAR(r.overlaps[0].onA.min, 0.0, 1e-9) << what;
                        EXPECT_NEAR(r.overlaps[0].onA.max, window, 1e-9) << what;
                        EXPECT_LE(r.overlaps[0].tolerance, tol.linear) << what;
                    }
                }
            }
        }
    }
}

TEST(CurveCurve, CirclesThatStandClearOfOneAnotherDoNotMeet) {
    // Two rims about one axis are told apart before the closed form is worked out, as any two are
    // that stand clear by more than the tolerance: apart by a little more, they do not meet; by a
    // little less, they do. The general path, which does not look first, says the same.
    const ModelTolerance tol;
    const Frame f = Frame::fromAxis({3.0, -1.0, 20.0}, Vec3{0.1, 0.2, 1.0}, {1.0, 0.0, 0.0});
    const auto moved = [&](double x, double z) {
        Frame g = f;
        g.origin = f.origin + f.x * x + f.z * z;
        return g;
    };
    for (const double apart : {0.5, 0.9, 1.1, 2.0}) {
        const double gap = apart * tol.linear;
        const Frame leaning = Frame::fromAxis(f.origin + f.z * (3.0 * std::sin(0.4) + gap),
                                              f.z * std::cos(0.4) + f.x * std::sin(0.4), f.y);
        const std::vector<std::pair<std::string, CircleCurve>> others = {
            {"above", CircleCurve(moved(0, gap), 5)},
            {"within, about one centre", CircleCurve(f, 5 - gap)},
            {"round it, about one centre", CircleCurve(f, 5 + gap)},
            {"within, beside", CircleCurve(moved(1.5, 0), 3.5 - gap)},
            {"beside", CircleCurve(moved(7 + gap, 0), 2)},
        };
        const CircleCurve one(f, 5);
        for (const auto& [what, other] : others) {
            for (const Options& o : {Options{}, generalOnly()}) {
                for (const bool swapped : {false, true}) {
                    const CurveCurveIntersection r =
                        swapped ? intersect(other, {0.0, kTwoPi}, one, {0.0, kTwoPi}, tol, o)
                                : intersect(one, {0.0, kTwoPi}, other, {0.0, kTwoPi}, tol, o);
                    if (o.closedForms) {
                        EXPECT_EQ(r.problem, "") << what << " " << apart;
                    } else if (!r.problem.empty()) {
                        continue;  // rims that run on side by side can be too much for it
                    }
                    EXPECT_EQ(r.points.empty() && r.overlaps.empty(), apart > 1.0)
                        << what << " " << apart;
                }
            }
        }
        // Leaning, its lowest place by the other's plane but well within it.
        const CurveCurveIntersection r =
            intersect(one, {0.0, kTwoPi}, CircleCurve(leaning, 3), {0.0, kTwoPi}, tol);
        EXPECT_TRUE(r.problem.empty() && r.points.empty() && r.overlaps.empty()) << apart;
    }
}

TEST(CurveCurve, ACurveWithNoLengthIsAProblem) {
    // Review round 1, M1 (pov): a NURBS whose control points are one point has no length over its
    // range; it is a problem in 3D as in 2D, whichever argument it is, never a silent empty result.
    const ModelTolerance tol;
    const Vec3 at{0.4, 0.4, 0.4};
    const NurbsCurve point({at, at, at, at}, {1, 1, 1, 1}, {0, 0, 0, 0, 1, 1, 1, 1}, 3);
    const LineCurve through({0.0, 0.0, 0.0}, Vec3{1.0, 1.0, 1.0});
    for (const Options& o : {Options{}, generalOnly()}) {
        EXPECT_FALSE(intersect(point, {0.0, 1.0}, through, {0.0, 3.0}, tol, o).problem.empty());
        EXPECT_FALSE(intersect(through, {0.0, 3.0}, point, {0.0, 1.0}, tol, o).problem.empty());
        EXPECT_FALSE(intersect(point, {0.0, 1.0}, point, {0.0, 1.0}, tol, o).problem.empty());
    }
    // A single parameter of a curve with length is a point, not a problem: it is met or not.
    const CurveCurveIntersection one =
        intersect(through, {1.0, 1.0}, LineCurve(at, {1.0, 0.0, 0.0}), {-1.0, 1.0}, tol);
    EXPECT_TRUE(one.problem.empty()) << one.problem;
}

namespace {

/// A closed cubic loop of @p n control points about the origin, their radii (and heights, out of a
/// plane) from sines, every point moved by @p moved; its seam a corner (C0: the last point is the
/// first) or tangent-continuous (G1: the loop starts and ends at the middle of its last and first
/// points).
std::shared_ptr<NurbsCurve> seamLoop(int n, bool planar, bool g1, int rep, const Vec3& moved) {
    std::vector<Vec3> pts;
    for (int i = 0; i < n; ++i) {
        const double a = kTwoPi * i / n;
        const double r = 2.0 + 0.6 * std::sin(1.7 * i + 2.9 * rep + 0.3 * n);
        pts.push_back(
            {r * std::cos(a), r * std::sin(a), planar ? 0.0 : 0.4 * std::sin(2.3 * i + 1.1 * rep)});
    }
    if (g1) {
        const Vec3 mid = (pts.back() + pts.front()) * 0.5;
        pts.insert(pts.begin(), mid);
        pts.push_back(mid);
    } else {
        pts.push_back(pts.front());
    }
    for (Vec3& q : pts) q = q + moved;
    const int m = static_cast<int>(pts.size());
    std::vector<double> knots(4, 0.0);
    for (int i = 1; i < m - 3; ++i) knots.push_back(static_cast<double>(i) / (m - 3));
    knots.insert(knots.end(), 4, 1.0);
    return std::make_shared<NurbsCurve>(pts, std::vector<double>(pts.size(), 1.0), knots, 3);
}

/// The length of @p c over @p range, along 8 chords.
double lengthOf(const Curve3& c, Interval range) {
    double length = 0.0;
    for (int k = 0; k < 8; ++k) {
        length += (c.evaluate(range.min + (range.max - range.min) * (k + 1) / 8.0) -
                   c.evaluate(range.min + (range.max - range.min) * k / 8.0))
                      .length();
    }
    return length;
}

}  // namespace

TEST(CurveCurve, AClosedNurbsAgainstAMovedCopyOverlapsAllOfIt) {
    // Review round 2, I3 and the seam rider (pdupc2): a closed cubic loop, its seam a corner or
    // tangent-continuous, in a plane or in space, against its copy moved half a tolerance: within
    // the tolerance all along, an overlap of the whole of both, no point and no problem, in
    // either order: one overlap, or two that B's seam cuts it into (each with more than the
    // tolerance's length; a shorter piece joins the other). (A nearest point projected from a
    // node's across the seam came out on the far side of the corner, or at the corner, 1.2
    // tolerances to 0.11 away, and split the overlap or made it a touching; and the overlap cut
    // at B's seam left a sliver of 1e-9 that was a crossing.)
    const ModelTolerance tol;
    for (const bool g1 : {false, true}) {
        for (const int n : {12, 24, 48}) {
            for (const bool planar : {true, false}) {
                for (int rep = 0; rep < 4; ++rep) {
                    const Vec3 dir = planar ? Vec3{0.3, 1.0, 0.0} : Vec3{0.3, 1.0, 0.5};
                    const auto a = seamLoop(n, planar, g1, rep, {0.0, 0.0, 0.0});
                    const auto b =
                        seamLoop(n, planar, g1, rep, dir * (0.5 * tol.linear / dir.length()));
                    for (const bool swap : {false, true}) {
                        const std::string what = std::string(g1 ? "G1" : "C0") + " n " +
                                                 std::to_string(n) +
                                                 (planar ? " planar" : " space") + " rep " +
                                                 std::to_string(rep) + (swap ? " swapped" : "");
                        const NurbsCurve& first = swap ? *b : *a;
                        const NurbsCurve& second = swap ? *a : *b;
                        const CurveCurveIntersection r =
                            intersect(first, {0.0, 1.0}, second, {0.0, 1.0}, tol);
                        EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                        EXPECT_TRUE(r.points.empty())
                            << what << ": " << r.points.size() << " points, the first at tA "
                            << (r.points.empty() ? 0.0 : r.points[0].tA);
                        ASSERT_GE(r.overlaps.size(), 1u) << what;
                        ASSERT_LE(r.overlaps.size(), 2u) << what;
                        double onA = 0.0;
                        double onB = 0.0;
                        for (const auto& o : r.overlaps) {
                            onA += o.onA.max - o.onA.min;
                            onB += o.onB.max - o.onB.min;
                            EXPECT_TRUE(o.sameDirection) << what;
                            EXPECT_LE(o.tolerance, tol.linear) << what;
                            // Longer than the tolerance (on the curve that walks it).
                            EXPECT_GT(std::max(lengthOf(first, o.onA), lengthOf(second, o.onB)),
                                      tol.linear)
                                << what;
                        }
                        EXPECT_NEAR(onA, 1.0, 1e-6) << what;
                        EXPECT_NEAR(onB, 1.0, 1e-6) << what;
                        EXPECT_NEAR(r.overlaps.front().onA.min, 0.0, 1e-6) << what;
                        EXPECT_NEAR(r.overlaps.back().onA.max, 1.0, 1e-6) << what;
                        if (r.overlaps.size() == 2) {
                            // Cut at B's seam: the first runs to B's end, the second from its
                            // start, and they meet on A.
                            EXPECT_NEAR(r.overlaps[0].onA.max, r.overlaps[1].onA.min, 1e-9) << what;
                            EXPECT_NEAR(r.overlaps[0].onB.max, 1.0, 1e-12) << what;
                            EXPECT_NEAR(r.overlaps[1].onB.min, 0.0, 1e-12) << what;
                        }
                    }
                }
            }
        }
    }
}

namespace {

/// A closed loop of @p n control points about the origin, drawn from @p seed (radii, heights out
/// of a plane, and a direction to move a copy along): its seam a corner (kind 0), tangent-
/// continuous (kind 1), a cubic with corners inside it too (kind 2: every third interior knot
/// tripled), or a polygon (kind 3: degree 1, a corner at every knot).
struct SeededLoop {
    std::shared_ptr<NurbsCurve> curve;
    Vec3 dir;
};

SeededLoop seededLoop(int kind, int n, bool planar, unsigned seed, double moved) {
    std::mt19937 rng(seed);
    const hz::test::Uniform u(-1.0, 1.0);
    std::vector<Vec3> pts;
    for (int i = 0; i < n; ++i) {
        const double a = kTwoPi * i / n;
        const double r = 2.0 + 0.6 * u(rng);
        const double z = planar ? 0.0 : 0.4 * u(rng);
        pts.push_back({r * std::cos(a), r * std::sin(a), z});
    }
    if (kind == 1) {
        const Vec3 mid = (pts.back() + pts.front()) * 0.5;
        pts.insert(pts.begin(), mid);
        pts.push_back(mid);
    } else {
        pts.push_back(pts.front());
    }
    const int degree = kind == 3 ? 1 : 3;
    const int m = static_cast<int>(pts.size());
    std::vector<double> knots(static_cast<std::size_t>(degree) + 1, 0.0);
    if (kind == 2) {
        std::vector<double> inner;
        for (int i = 1; i <= m - degree - 1; ++i)
            inner.push_back(static_cast<double>(i) / (m - degree));
        for (std::size_t i = 0; i + 2 < inner.size(); i += 3)
            inner[i + 1] = inner[i + 2] = inner[i];
        knots.insert(knots.end(), inner.begin(), inner.end());
    } else {
        for (int i = 1; i < m - degree; ++i) knots.push_back(static_cast<double>(i) / (m - degree));
    }
    knots.insert(knots.end(), static_cast<std::size_t>(degree) + 1, 1.0);
    const double dx = u(rng);
    const double dy = u(rng);
    const double dz = planar ? 0.0 : u(rng);
    const Vec3 dir = Vec3{dx, dy, dz} * (1.0 / Vec3{dx, dy, dz}.length());
    for (Vec3& q : pts) q = q + dir * moved;
    return {std::make_shared<NurbsCurve>(pts, std::vector<double>(pts.size(), 1.0), knots, degree),
            dir};
}

/// The loop's cases: kind, n, planar, seed.
struct LoopCase {
    int kind;
    int n;
    bool planar;
    unsigned seed;
    double f;
};

}  // namespace

TEST(CurveCurve, AClosedNurbsWithCornersAgainstAMovedCopyOverlapsAllOfIt) {
    // Review round 3, I3 (ploop3c): loops with corners inside them (triple knots of a cubic, a
    // polygon's vertices) against a copy moved 0.9 tol, in both orders: an overlap of the whole of
    // both, no point, no problem. Every foot, the subdivision's stored ones too, is made sure of
    // at B's corners: a node's stored foot on the far arm of B's corner read 1.08 tol where it
    // stood 0.9 off, and the loop came out a single touching.
    const ModelTolerance tol;
    for (const LoopCase& c :
         {LoopCase{2, 24, true, 2246u, 0.9}, LoopCase{3, 96, true, 3967u, 0.9},
          LoopCase{2, 24, false, 2241u, 0.9}, LoopCase{3, 24, false, 3241u, 0.9}}) {
        const SeededLoop a = seededLoop(c.kind, c.n, c.planar, c.seed, 0.0);
        const SeededLoop b = seededLoop(c.kind, c.n, c.planar, c.seed, c.f * tol.linear);
        for (const bool swap : {false, true}) {
            const std::string what = "kind " + std::to_string(c.kind) + " n " +
                                     std::to_string(c.n) + " seed " + std::to_string(c.seed) +
                                     (swap ? " swapped" : "");
            const NurbsCurve& first = swap ? *b.curve : *a.curve;
            const NurbsCurve& second = swap ? *a.curve : *b.curve;
            const CurveCurveIntersection r = intersect(first, {0.0, 1.0}, second, {0.0, 1.0}, tol);
            EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
            EXPECT_TRUE(r.points.empty()) << what << ": " << r.points.size() << " points";
            ASSERT_GE(r.overlaps.size(), 1u) << what;
            ASSERT_LE(r.overlaps.size(), 2u) << what;
            double onA = 0.0;
            for (const auto& o : r.overlaps) {
                onA += o.onA.max - o.onA.min;
                EXPECT_LE(o.tolerance, tol.linear) << what;
            }
            EXPECT_NEAR(onA, 1.0, 1e-6) << what;
        }
    }
}

TEST(CurveCurve, AClosedNurbsAgainstAWindowOfItsCopyAtItsSeamIsAnOverlap) {
    // Review round 3, the seam rider at A's seam (ploop3a): a closed loop's whole turn against its
    // copy moved 0.3 or 0.9 tol, the copy's range a window [0.5, 1] ending at its seam or [0, 0.5]
    // starting at it: an overlap over half of each, no point, no problem, its tolerance within the
    // tolerance. (A piece cut off at A's seam came out a crossing on the overlap's own end; where
    // the window's end is B's corner, A's nearest point past it lies on the corner's other arm,
    // outside the window, and the overlap's end there stood 1.1 to 3.3 tol off B's range.)
    const ModelTolerance tol;
    for (const LoopCase& c : {LoopCase{0, 8, false, 81u, 0.9}, LoopCase{0, 24, false, 243u, 0.9},
                              LoopCase{1, 8, true, 1087u, 0.3}, LoopCase{2, 96, true, 2967u, 0.9},
                              LoopCase{3, 96, true, 3967u, 0.3}, LoopCase{3, 96, true, 3967u, 0.9},
                              LoopCase{3, 96, false, 3961u, 0.9}}) {
        const SeededLoop a = seededLoop(c.kind, c.n, c.planar, c.seed, 0.0);
        const SeededLoop b = seededLoop(c.kind, c.n, c.planar, c.seed, c.f * tol.linear);
        for (const Interval window : {Interval{0.5, 1.0}, Interval{0.0, 0.5}}) {
            const std::string what =
                "kind " + std::to_string(c.kind) + " n " + std::to_string(c.n) + " seed " +
                std::to_string(c.seed) + " f " + std::to_string(c.f) + " B [" +
                std::to_string(window.min) + ", " + std::to_string(window.max) + "]";
            const CurveCurveIntersection r = intersect(*a.curve, {0.0, 1.0}, *b.curve, window, tol);
            EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
            EXPECT_TRUE(r.points.empty())
                << what << ": " << r.points.size() << " points, the first at tA "
                << (r.points.empty() ? 0.0 : r.points[0].tA);
            ASSERT_GE(r.overlaps.size(), 1u) << what;
            ASSERT_LE(r.overlaps.size(), 2u) << what;
            double onB = 0.0;
            for (const auto& o : r.overlaps) {
                onB += o.onB.max - o.onB.min;
                EXPECT_LE(o.tolerance, tol.linear) << what;
            }
            EXPECT_NEAR(onB, 0.5, 1e-6) << what;
        }
    }
}

/// A B-spline that closes: to the last digit, or as one that was fitted does, to a part of the
/// tolerance. A part of it that has nothing where the whole closes is not met there, though what
/// runs along it there goes from its one end to its other; and a part that starts or ends there
/// is, whichever end of it that is.
TEST(CurveCurve, APartOfAClosedNurbsIsNotMetWhereTheWholeCloses) {
    const Frame f = tilted();
    const CircleCurve circle(f, 3.0);
    const std::shared_ptr<NurbsCurve> turnOf = circle.toNurbs(0.0, kTwoPi);
    const std::shared_ptr<NurbsCurve> over = circle.toNurbs(-0.5, 0.5);
    const LineCurve through(at(f, {3.0, 0.0}), (along(f, {1.0, 0.3})).normalized());
    const ModelTolerance tol;
    const auto angleOf = [&](const Vec3& p) {
        return std::atan2((p - f.origin).dot(f.y), (p - f.origin).dot(f.x));
    };
    struct Part {
        double from;
        double to;
        bool isThere;
    };
    for (const double gap : {0.0, 0.01, 0.3}) {
        std::vector<Vec3> points = turnOf->controlPoints();
        points.back() = points.back() + f.z * (gap * tol.linear);
        const NurbsCurve whole(points, turnOf->weights(), turnOf->knots(), turnOf->degree());
        const Interval all = whole.range();
        const double turn = all.max - all.min;
        for (const Part& part : {Part{0.3, 0.5, false}, Part{0.7, 0.8, false}, Part{0.0, 0.2, true},
                                 Part{0.7, 1.0, true}, Part{0.0, 1.0, true}}) {
            const Interval on{all.min + part.from * turn, all.min + part.to * turn};
            for (const bool swapped : {false, true}) {
                SCOPED_TRACE(::testing::Message() << "gap " << gap << ", " << part.from << " to "
                                                  << part.to << (swapped ? " swapped" : ""));
                const auto met = [&](const Curve3& a, Interval ra) {
                    return swapped ? intersect(whole, on, a, ra, tol)
                                   : intersect(a, ra, whole, on, tol);
                };
                const CurveCurveIntersection along = met(*over, over->range());
                EXPECT_EQ(along.problem, "");
                EXPECT_TRUE(along.points.empty());
                EXPECT_EQ(along.overlaps.empty(), !part.isThere);
                double common = 0.0;  // of the turn, in radians
                for (const auto& o : along.overlaps) {
                    const Interval& own = swapped ? o.onB : o.onA;
                    common += angleOf(over->evaluate(own.max)) - angleOf(over->evaluate(own.min));
                }
                const bool isWhole = part.from == 0.0 && part.to == 1.0;
                EXPECT_NEAR(common, !part.isThere ? 0.0 : isWhole ? 1.0 : 0.5, 1e-6);

                const CurveCurveIntersection across = met(through, {-1.0, 1.0});
                EXPECT_EQ(across.problem, "");
                // One that closes to the last digit has one seam there, one with a gap its two
                // ends.
                const std::size_t ends = isWhole && gap > 0.0 ? 2 : 1;
                EXPECT_EQ(across.points.size(), part.isThere ? ends : 0u);
                for (const auto& p : across.points) {
                    EXPECT_NEAR(swapped ? p.tB : p.tA, 0.0, 1e-6);
                    const double onWhole = swapped ? p.tA : p.tB;
                    EXPECT_LE((whole.evaluate(onWhole) - whole.evaluate(all.min)).length(), 1e-6);
                }
            }
        }

        // One that starts, or ends, where what runs over the closure does: that place, no more.
        const double before = whole.closestParameter(over->evaluate(over->range().min));
        const double after = whole.closestParameter(over->evaluate(over->range().max));
        for (const Interval& on :
             {Interval{after, after + 0.2 * turn}, Interval{before - 0.2 * turn, before}}) {
            for (const bool swapped : {false, true}) {
                SCOPED_TRACE(::testing::Message() << "gap " << gap << ", " << on.min << " to "
                                                  << on.max << (swapped ? " swapped" : ""));
                const CurveCurveIntersection met =
                    swapped ? intersect(whole, on, *over, over->range(), tol)
                            : intersect(*over, over->range(), whole, on, tol);
                EXPECT_EQ(met.problem, "");
                EXPECT_TRUE(met.overlaps.empty());
                ASSERT_EQ(met.points.size(), 1u);
                const double end = on.min == after ? on.min : on.max;
                EXPECT_LE((met.points.front().point - whole.evaluate(end)).length(), 1e-6);
            }
        }
    }
}

TEST(CurveCurve, AnOverlapCutAtAClosedCurvesSeamLeavesNoPoint) {
    // Review round 3, the seam rider at A's seam with B bounded: a circle's toNurbs (a whole turn,
    // its seam at angle 0) against an open NURBS arc of a copy moved 0.3 or 0.9 tol, the arc's
    // range ending eps past A's seam or starting eps before it. The touching rule cuts the run
    // across A's seam in two; the piece of either in B's range no longer than the tolerance joins
    // the other: one overlap (or two), no point, no problem, in either order.
    const ModelTolerance tol;
    const Frame f = Frame::fromAxis({0.3, -0.2, 0.1}, Vec3{0.2, 0.3, 1.0}, {1.0, 0.0, 0.0});
    const CircleCurve circle(f, 1.3);
    const auto a = circle.toNurbs(0.0, kTwoPi);
    for (const double moved : {0.3, 0.9}) {
        for (const double eps : {1e-10, 1e-9, 1e-8, 3e-8, -1e-10, -1e-9, -1e-8, -3e-8}) {
            for (const Vec3& dir : {f.x, f.y, (f.x + f.z) * (1.0 / std::sqrt(2.0))}) {
                Frame g = f;
                g.origin = f.origin + dir * (moved * tol.linear);
                const CircleCurve copy(g, 1.3);
                const auto b = eps > 0.0 ? copy.toNurbs(-1.0, eps) : copy.toNurbs(eps, 1.0);
                for (const bool swap : {false, true}) {
                    const std::string what =
                        "moved " + std::to_string(moved) + " eps " + std::to_string(eps) +
                        " dir (" + std::to_string(dir.x) + ", " + std::to_string(dir.y) + ", " +
                        std::to_string(dir.z) + ")" + (swap ? " swapped" : "");
                    const CurveCurveIntersection r =
                        swap ? intersect(*b, b->range(), *a, a->range(), tol)
                             : intersect(*a, a->range(), *b, b->range(), tol);
                    EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                    EXPECT_TRUE(r.points.empty())
                        << what << ": " << r.points.size() << " points, the first at tA "
                        << (r.points.empty() ? 0.0 : r.points[0].tA);
                    EXPECT_GE(r.overlaps.size(), 1u) << what;
                    EXPECT_LE(r.overlaps.size(), 2u) << what;
                }
            }
        }
    }
}

namespace {

/// The same NURBS curve with its weights multiplied by c^i: a rational reparametrisation of it.
std::shared_ptr<NurbsCurve> reweighted(const NurbsCurve& n, double c) {
    std::vector<double> w = n.weights();
    for (std::size_t i = 0; i < w.size(); ++i) w[i] *= std::pow(c, static_cast<double>(i));
    return std::make_shared<NurbsCurve>(n.controlPoints(), w, n.knots(), n.degree());
}

/// y = x^4 + k tol over x in [-1, 1] in a frame's plane, a quartic Bezier (x = 2t - 1: its
/// Bernstein coefficients 1, -1, 1, -1, 1), touching the frame's x axis at t = 1/2 with contact of
/// the fourth order.
NurbsCurve quartic(const Frame& f, double lift) {
    const double ys[5] = {1.0, -1.0, 1.0, -1.0, 1.0};
    std::vector<Vec3> cp;
    for (int i = 0; i < 5; ++i) cp.push_back(at(f, {-1.0 + 0.5 * i, ys[i] + lift}));
    return {cp, std::vector<double>(5, 1.0), {0, 0, 0, 0, 0, 1, 1, 1, 1, 1}, 4};
}

}  // namespace

TEST(CurveCurve, AFlatTouchingIsTheSamePointHoweverACurveIsParametrised) {
    // Review round 2, Ruling 30 (pflat2): a touching too flat to place at its extremum is met at
    // the centre of its stretch in the band in space (bandCentre), for the signed rule as for the
    // rule in space, never at the middle of the walker's parameters there. An ellipse and its
    // osculating circle at its major vertex (contact of the fourth order), the circle moved k
    // tolerances, typed on both paths and each as a NURBS over a range asymmetric about the
    // vertex (another parameter over the same points); a quartic NURBS against a line, and the
    // same curve reweighted (weights c^i: the same points, another parameter). One Touching each,
    // all at one point within the tolerance.
    const ModelTolerance tol;
    for (const double rot : {0.0, 0.7, 2.1}) {
        const Frame base = Frame::fromAxis({0.3, -0.2, 0.4}, Vec3{0.2, -0.3, 1.0},
                                           {std::cos(rot), std::sin(rot), 0.0});
        for (const double k : {0.0, 0.5, -0.5, 0.9}) {
            const EllipseCurve e(base, 2.0, 1.0);
            Frame fc = base;
            fc.origin = base.origin + base.x * (1.5 + k * tol.linear);
            const CircleCurve c(fc, 0.5);
            const Interval re{-0.9, 0.4};
            const Interval rc{-1.3, 0.6};
            const auto en = e.toNurbs(re.min, re.max);
            const auto cn = c.toNurbs(rc.min, rc.max);
            const std::string what =
                "ellipse rot " + std::to_string(rot) + " k " + std::to_string(k);
            const CurveCurveIntersection typed = intersect(e, re, c, rc, tol);
            ASSERT_TRUE(typed.problem.empty()) << what << ": " << typed.problem;
            ASSERT_EQ(typed.points.size(), 1u) << what;
            EXPECT_EQ(typed.points[0].contact, Contact::Touching) << what;
            int form = 0;
            for (const CurveCurveIntersection& r :
                 {intersect(e, re, c, rc, tol, generalOnly()),
                  intersect(*en, en->range(), c, rc, tol), intersect(e, re, *cn, cn->range(), tol),
                  intersect(*en, en->range(), *cn, cn->range(), tol)}) {
                ++form;
                EXPECT_TRUE(r.problem.empty()) << what << " form " << form << ": " << r.problem;
                ASSERT_EQ(r.points.size(), 1u) << what << " form " << form;
                EXPECT_EQ(r.points[0].contact, Contact::Touching) << what << " form " << form;
                EXPECT_LE((r.points[0].point - typed.points[0].point).length(), tol.linear)
                    << what << " form " << form;
            }
        }
        for (const double k : {0.0, 0.5, -0.5}) {
            const NurbsCurve q = quartic(base, k * tol.linear);
            const LineCurve axis(base.origin - base.x * 2.0, base.x);
            const std::string what =
                "quartic rot " + std::to_string(rot) + " k " + std::to_string(k);
            const CurveCurveIntersection first = intersect(q, {0.0, 1.0}, axis, {0.0, 4.0}, tol);
            ASSERT_TRUE(first.problem.empty()) << what << ": " << first.problem;
            ASSERT_EQ(first.points.size(), 1u) << what;
            EXPECT_EQ(first.points[0].contact, Contact::Touching) << what;
            for (const double cw : {2.0, 0.6}) {
                const auto qw = reweighted(q, cw);
                const CurveCurveIntersection r = intersect(*qw, {0.0, 1.0}, axis, {0.0, 4.0}, tol);
                EXPECT_TRUE(r.problem.empty()) << what << " c " << cw << ": " << r.problem;
                ASSERT_EQ(r.points.size(), 1u) << what << " c " << cw;
                EXPECT_EQ(r.points[0].contact, Contact::Touching) << what << " c " << cw;
                EXPECT_LE((r.points[0].point - first.points[0].point).length(), tol.linear)
                    << what << " c " << cw;
            }
        }
    }
}

TEST(CurveCurve2d, AFlatTouchingIsTheSamePointHoweverACurveIsParametrised) {
    // Review round 2, Ruling 30, in 2D: the band's centre in the plane's own coordinates. The
    // quartic y = x^4 + k tol against the x axis, and the same curve reweighted.
    const double tol = 1e-7;
    const Line2D axis({-2.0, 0.0}, {2.0, 0.0});
    for (const double k : {0.0, 0.5, -0.5}) {
        const double ys[5] = {1.0, -1.0, 1.0, -1.0, 1.0};
        const auto quartic2d = [&](double c) {
            std::vector<Vec2> cp;
            std::vector<double> w;
            for (int i = 0; i < 5; ++i) {
                cp.push_back({-1.0 + 0.5 * i, ys[i] + k * tol});
                w.push_back(std::pow(c, static_cast<double>(i)));
            }
            return Nurbs2D(cp, w, {0, 0, 0, 0, 0, 1, 1, 1, 1, 1}, 4);
        };
        const Nurbs2D q = quartic2d(1.0);
        const std::string what = "k " + std::to_string(k);
        const CurveCurveIntersection first = intersect2d(q, {0.0, 1.0}, axis, {0.0, 1.0}, tol);
        ASSERT_TRUE(first.problem.empty()) << what << ": " << first.problem;
        ASSERT_EQ(first.points.size(), 1u) << what;
        EXPECT_EQ(first.points[0].contact, Contact::Touching) << what;
        for (const double cw : {2.0, 0.6}) {
            const Nurbs2D qw = quartic2d(cw);
            const CurveCurveIntersection r = intersect2d(qw, {0.0, 1.0}, axis, {0.0, 1.0}, tol);
            EXPECT_TRUE(r.problem.empty()) << what << " c " << cw << ": " << r.problem;
            ASSERT_EQ(r.points.size(), 1u) << what << " c " << cw;
            EXPECT_EQ(r.points[0].contact, Contact::Touching) << what << " c " << cw;
            EXPECT_LE(std::hypot(r.points[0].point.x - first.points[0].point.x,
                                 r.points[0].point.y - first.points[0].point.y),
                      tol)
                << what << " c " << cw;
        }
    }
}

namespace {

/// Two circles through one point with one tangent there, in planes @p alpha apart about it, B's
/// radius @p rb; B moved k tolerances along u = cos(phi) dk + sin(phi) w (dk from B's centre
/// towards A's, w square to it and the tangent). With phi = 0 and k < 0 they meet exactly, at
/// alpha (1 - cos t) = -k tol: two meetings in one run for -1 < k < 0, one in each of two runs for
/// k < -1.
std::pair<CircleCurve, CircleCurve> nearlyParallelCircles(double alpha, double rb, double phiDeg,
                                                          double k, double tol) {
    const Vec3 p{0.3, -0.2, 0.5};
    const Vec3 t = Vec3{1.0, 0.4, -0.3} * (1.0 / Vec3{1.0, 0.4, -0.3}.length());
    Vec3 na = Vec3{0.0, 0.0, 1.0} - t * t.z;
    na = na * (1.0 / na.length());
    const Vec3 w = t.cross(na);
    const Vec3 nb = na * std::cos(alpha) + w * std::sin(alpha);
    Frame fa;
    fa.origin = p + na;
    fa.x = na * -1.0;
    fa.y = t;
    fa.z = fa.x.cross(fa.y);
    const Vec3 dk = na - nb * (1.0 / rb);
    const Vec3 dkh = dk * (1.0 / dk.length());
    const double phi = phiDeg * kPi / 180.0;
    const Vec3 u = dkh * std::cos(phi) + t.cross(dkh) * std::sin(phi);
    Frame fb;
    fb.origin = p + nb * rb + u * (-k * tol);
    fb.x = nb * -1.0;
    fb.y = t;
    fb.z = fb.x.cross(fb.y);
    return {CircleCurve(fa, 1.0), CircleCurve(fb, rb)};
}

}  // namespace

TEST(CurveCurve, MeetingsInARunInSpaceArePlacedAlikeOnEveryPath) {
    // Review round 2, the space-ties rider (pnear): two circles in planes 1e-3 to 1e-8 rad apart
    // about a common tangent, of one radius or radii 1e-4 apart, B moved k tolerances. Where they
    // meet exactly, at an angle of alpha t, every place within kMeeting of the tolerance reads as a
    // meeting along a stretch of many tolerances: each run's meetings are found by one search of
    // its band on both paths, a run with one met where the curves meet (to the rounding), and one
    // with two (a dip through and back) at the middle in space of the two. Typed on both paths and
    // B as a NURBS: the same points within the tolerance.
    const ModelTolerance tol;
    for (const double alpha : {1e-3, 1e-5, 1e-6, 1e-8}) {
        for (const double rb : {1.0, 1.0001}) {
            for (const double phi : {0.0, 30.0}) {
                for (const double k : {0.5, -0.5, -1.5, 1.5}) {
                    const auto [a, b] = nearlyParallelCircles(alpha, rb, phi, k, tol.linear);
                    const Interval ra{-1.0, 1.0};
                    const Interval rb2{-kPi, kPi};
                    const auto bn = b.toNurbs(rb2.min, rb2.max);
                    const std::string what = "alpha " + std::to_string(alpha) + " rb " +
                                             std::to_string(rb) + " phi " + std::to_string(phi) +
                                             " k " + std::to_string(k);
                    const CurveCurveIntersection typed = intersect(a, ra, b, rb2, tol);
                    ASSERT_TRUE(typed.problem.empty()) << what << ": " << typed.problem;
                    // Where they meet exactly, once in a run, the point is where they meet.
                    if (phi == 0.0 && k < -1.0 && typed.overlaps.empty()) {
                        for (const auto& p : typed.points) {
                            EXPECT_LE(p.tolerance, 1e-3 * tol.linear) << what << " at " << p.tA;
                        }
                    }
                    int form = 0;
                    for (const CurveCurveIntersection& r :
                         {intersect(a, ra, b, rb2, tol, generalOnly()),
                          intersect(a, ra, *bn, bn->range(), tol)}) {
                        ++form;
                        EXPECT_TRUE(r.problem.empty())
                            << what << " form " << form << ": " << r.problem;
                        ASSERT_EQ(r.points.size(), typed.points.size()) << what << " form " << form;
                        EXPECT_EQ(r.overlaps.size(), typed.overlaps.size())
                            << what << " form " << form;
                        for (std::size_t i = 0; i < r.points.size(); ++i) {
                            EXPECT_EQ(r.points[i].contact, typed.points[i].contact)
                                << what << " form " << form << " point " << i;
                            EXPECT_LE((r.points[i].point - typed.points[i].point).length(),
                                      tol.linear)
                                << what << " form " << form << " point " << i << ": tA "
                                << r.points[i].tA << " against " << typed.points[i].tA;
                        }
                    }
                }
            }
        }
    }
}

// ---- What it cannot do, and hostile inputs
// -------------------------------------------------------

TEST(CurveCurve, HostileInputsEndWithAProblemOrAResultNeverAnException) {
    const ModelTolerance tol;
    const Frame f = tilted();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const CircleCurve circle(f, 1.0);
    const LineCurve line(f.origin, f.x);
    const auto whole = wavyCurve(false);
    std::vector<std::shared_ptr<const Curve3>> curves = {
        std::make_shared<CircleCurve>(f, 1.0),
        std::make_shared<LineCurve>(f.origin, f.x),
        std::make_shared<EllipseCurve>(f, 2.0, 1.0),
        whole,
        std::make_shared<CircleCurve>(f, nan),
        std::make_shared<CircleCurve>(f, 0.0),
        std::make_shared<LineCurve>(Vec3{nan, 0.0, 0.0}, f.x),
        std::make_shared<LineCurve>(f.origin, f.x, 0.0),
        std::make_shared<EllipseCurve>(f, 1.0, -1.0),
        std::make_shared<NurbsCurve>(std::vector<Vec3>{f.origin, f.origin, f.origin},
                                     std::vector<double>{1, 1, 1},
                                     std::vector<double>{0, 0, 0, 1, 1, 1}, 2),
        std::make_shared<NurbsCurve>(std::vector<Vec3>{f.origin, Vec3{1e300, -1e300, 1e300}},
                                     std::vector<double>{1, 1}, std::vector<double>{0, 0, 1, 1},
                                     1)};
    const std::vector<Interval> ranges = {{0.0, 1.0}, {nan, 1.0},      {0.0, inf},  {1.0, 0.0},
                                          {0.5, 0.5}, {-1e300, 1e300}, {0.0, 100.0}};
    int problems = 0;
    for (const auto& a : curves) {
        for (const auto& b : curves) {
            for (const Interval& ra : ranges) {
                for (const Interval& rb :
                     {Interval{0.0, 1.0}, ranges[static_cast<std::size_t>((problems % 6) + 1)]}) {
                    for (const Options& o : {Options{}, generalOnly()}) {
                        CurveCurveIntersection r;
                        EXPECT_NO_THROW(r = intersect(*a, ra, *b, rb, tol, o));
                        if (!r.problem.empty()) ++problems;
                    }
                }
            }
        }
    }
    EXPECT_GT(problems, 100);
    // A tolerance that is not a tolerance.
    ModelTolerance bad;
    bad.linear = nan;
    EXPECT_FALSE(intersect(line, {0.0, 1.0}, circle, {0.0, 1.0}, bad).problem.empty());
    bad.linear = -1.0;
    EXPECT_FALSE(intersect(line, {0.0, 1.0}, circle, {0.0, 1.0}, bad).problem.empty());
}

TEST(CurveCurve, AHostileCurveEndsInTime) {
    // A degree-9 curve of 2000 control points zig-zagging across a line, every pair it gives
    // bounded: it ends, keeps what it found, and says so if a ceiling stops it.
    HZ_SKIP_WITHOUT_TIME_LIMITS();
    const ModelTolerance tol;
    std::vector<Vec3> pts;
    std::vector<double> weights;
    for (int i = 0; i < 2000; ++i) {
        pts.push_back({0.01 * i, (i % 2 == 0) ? 1.0 : -1.0, 0.0});
        weights.push_back(1.0);
    }
    std::vector<double> knots(10, 0.0);
    for (int i = 1; i < 2000 - 9; ++i) knots.push_back(static_cast<double>(i));
    for (int i = 0; i < 10; ++i) knots.push_back(static_cast<double>(2000 - 9));
    const NurbsCurve zigzag(pts, weights, knots, 9);
    const LineCurve axis({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
    const auto start = std::chrono::steady_clock::now();
    const CurveCurveIntersection r = intersect(zigzag, zigzag.range(), axis, {-1.0, 30.0}, tol);
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    EXPECT_GT(r.points.size(), 100u) << r.problem;
    for (const auto& p : r.points) EXPECT_LE(p.tolerance, tol.linear);
#ifdef NDEBUG
    EXPECT_LT(seconds, 2.0);
#else
    EXPECT_LT(seconds, 8.0 * HZ_UNOPTIMIZED_SLOWDOWN);
#endif
}

// An arc and a line that end at one point, all but along one another there: the nearest place of
// the two lies a hair short of the line's end and, with it, past the arc's. The end is a meeting.
TEST(CurveCurve, CurvesThatEndAtOnePointMeetThere) {
    const ModelTolerance tol;
    const Frame frame = Frame::fromAxis({0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.6, 0.8, 0.0});
    for (const double radius : {0.5, 1.0, 2.5, 10.0}) {
        for (const double ratio : {1.0, 0.4, 0.2}) {
            const std::shared_ptr<Curve3> arc =
                ratio == 1.0 ? std::shared_ptr<Curve3>(std::make_shared<CircleCurve>(frame, radius))
                             : std::make_shared<EllipseCurve>(frame, radius, ratio * radius);
            for (const double at : {-0.25 * kPi, 0.0, 0.3, 1.0, 2.0}) {
                for (const double off : {0.0, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-2}) {
                    for (const double side : {1.0, -1.0}) {
                        for (const bool starts : {true, false}) {
                            SCOPED_TRACE("radius " + std::to_string(radius) + ", ratio " +
                                         std::to_string(ratio) + ", at " + std::to_string(at) +
                                         ", off by " + std::to_string(1e8 * side * off) + "e-8" +
                                         (starts ? "" : ", its end"));
                            const auto d = arc->derivatives(at);
                            const Vec3 along = d.d1.normalized();
                            const Vec3 across = Vec3{0.0, 0.0, 1.0}.cross(along);
                            const LineCurve line(
                                d.point, along * std::cos(off) + across * (side * std::sin(off)));
                            // The one ends where the other begins.
                            const Interval onArc =
                                starts ? Interval{at, at + 2.7} : Interval{at - 2.7, at};
                            const Interval onLine =
                                starts ? Interval{-0.75, 0.0} : Interval{0.0, 0.75};
                            for (const bool swapped : {false, true}) {
                                const CurveCurveIntersection met =
                                    swapped ? intersect(line, onLine, *arc, onArc, tol)
                                            : intersect(*arc, onArc, line, onLine, tol);
                                EXPECT_EQ(met.problem, "");
                                ASSERT_EQ(met.points.size() + met.overlaps.size(), 1U);
                                if (met.points.empty()) continue;
                                // Within the tolerance of both all the way from their ends to it.
                                EXPECT_LT((met.points[0].point - d.point).length(),
                                          4.0 * std::sqrt(2.0 * radius * tol.linear));
                            }
                        }
                    }
                }
            }
        }
    }
}

// Two arcs of one circle may meet at both ends of the one, and may run together along a part and
// meet again where their other ends are.
TEST(CurveCurve, ArcsOfOneCircleMeetAtEveryEndTheyShare) {
    const ModelTolerance tol;
    const CircleCurve circle(tilted(), 1.5);
    struct Pair {
        Interval a, b;
        std::vector<double> points;  // where they meet, on the circle
        std::size_t overlaps;
    };
    const std::vector<Pair> pairs = {
        {{0.0, kPi}, {kPi, kTwoPi}, {0.0, kPi}, 0},
        {{0.0, 1.0}, {1.0, kTwoPi}, {0.0, 1.0}, 0},
        {{0.5, 5.0}, {5.0, kTwoPi + 0.5}, {0.5, 5.0}, 0},
        {{0.0, 2.0}, {1.0, kTwoPi}, {0.0}, 1},
        {{1.0, 4.0}, {0.0, 1.0}, {1.0}, 0},
        {{0.0, 5.0}, {1.0, 2.0}, {}, 1},
        {{0.0, 4.0}, {3.0, kTwoPi + 1.0}, {}, 2},
    };
    for (std::size_t k = 0; k < pairs.size(); ++k) {
        const Pair& pair = pairs[k];
        for (int way = 0; way < 6; ++way) {
            SCOPED_TRACE("pair " + std::to_string(k) + ", way " + std::to_string(way));
            // Either first; as they are, by the general path, and the one a B-spline.
            const Interval a = way % 2 == 0 ? pair.a : pair.b;
            const Interval b = way % 2 == 0 ? pair.b : pair.a;
            const std::shared_ptr<NurbsCurve> spline = circle.toNurbs(a.min, a.max);
            const CurveCurveIntersection met =
                way < 4 ? intersect(circle, a, circle, b, tol, way < 2 ? Options{} : generalOnly())
                        : intersect(*spline, spline->range(), circle, b, tol);
            EXPECT_EQ(met.problem, "");
            EXPECT_EQ(met.overlaps.size(), pair.overlaps);
            ASSERT_EQ(met.points.size(), pair.points.size());
            for (const double at : pair.points) {
                EXPECT_TRUE(std::any_of(met.points.begin(), met.points.end(), [&](const auto& p) {
                    return (p.point - circle.evaluate(at)).length() <= tol.linear;
                })) << at;
            }
        }
    }
}

// ---- In a surface's parameters ------------------------------------------------------------------

namespace {

/// A cubic pcurve wandering across the box [0, 4] x [0, 3].
std::shared_ptr<Nurbs2D> pcurve() {
    return std::make_shared<Nurbs2D>(
        std::vector<Vec2>{{-0.5, 0.4}, {0.8, 2.6}, {1.6, -0.6}, {2.4, 3.4}, {3.2, 0.9}, {4.6, 1.8}},
        std::vector<double>{1.0, 1.2, 0.9, 1.1, 1.0, 1.0},
        std::vector<double>{0, 0, 0, 0, 0.4, 0.6, 1, 1, 1, 1}, 3);
}

/// Where the 2D curve meets the line y = c (or x = c), by bisection between sign changes of a
/// fine sampling.
std::vector<double> crossingsOf(const Curve2D& c, Interval r, bool alongX, double level) {
    std::vector<double> out;
    constexpr int kSamples = 2000;
    const auto g = [&](double t) {
        const Vec2 p = c.evaluate(t);
        return (alongX ? p.y : p.x) - level;
    };
    double prev = g(r.min);
    for (int i = 1; i <= kSamples; ++i) {
        const double t = r.min + (r.max - r.min) * i / kSamples;
        const double cur = g(t);
        if ((prev < 0.0) != (cur < 0.0)) {
            double lo = t - (r.max - r.min) / kSamples;
            double hi = t;
            for (int k = 0; k < 200; ++k) {
                const double mid = 0.5 * (lo + hi);
                if (mid <= lo || mid >= hi) break;
                if ((g(mid) < 0.0) == (g(lo) < 0.0)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            out.push_back(0.5 * (lo + hi));
        }
        prev = cur;
    }
    return out;
}

}  // namespace

TEST(CurveCurve2d, APcurveCrossesABoxEdge) {
    const double tol = 1e-9;  // in the parameters' own units
    const auto pc = pcurve();
    const Interval rp{0.0, 1.0};
    for (const Options& o : {Options{}, generalOnly()}) {
        const std::string how = o.closedForms ? "" : " (general)";
        // Each edge of the box [0, 4] x [0, 3], as Line2D from corner to corner.
        struct Edge {
            Vec2 a, b;
            bool alongX;
            double level;
        };
        for (const Edge& e :
             {Edge{{0.0, 0.0}, {4.0, 0.0}, true, 0.0}, Edge{{4.0, 3.0}, {0.0, 3.0}, true, 3.0},
              Edge{{0.0, 3.0}, {0.0, 0.0}, false, 0.0}, Edge{{4.0, 0.0}, {4.0, 3.0}, false, 4.0}}) {
            const Line2D edge(e.a, e.b);
            const CurveCurveIntersection r = intersect2d(*pc, rp, edge, {0.0, 1.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            EXPECT_TRUE(r.overlaps.empty()) << how;
            // Where the pcurve crosses the edge's line, inside the edge.
            std::vector<double> want;
            for (const double t : crossingsOf(*pc, rp, e.alongX, e.level)) {
                const Vec2 p = pc->evaluate(t);
                const double s =
                    e.alongX ? (p.x - e.a.x) / (e.b.x - e.a.x) : (p.y - e.a.y) / (e.b.y - e.a.y);
                if (s >= 0.0 && s <= 1.0) want.push_back(t);
            }
            ASSERT_EQ(r.points.size(), want.size()) << how << " edge at " << e.level;
            for (std::size_t k = 0; k < want.size(); ++k) {
                const auto& p = r.points[k];
                EXPECT_EQ(p.contact, Contact::Crossing) << how;
                EXPECT_NEAR(p.tA, want[k], 1e-12) << how;
                EXPECT_EQ(p.point.z, 0.0) << how;
                const Vec2 onA = pc->evaluate(p.tA);
                const Vec2 onB = edge.evaluate(p.tB);
                EXPECT_LE(std::hypot(onA.x - p.point.x, onA.y - p.point.y), 1e-12) << how;
                EXPECT_LE(std::hypot(onB.x - p.point.x, onB.y - p.point.y), 1e-12) << how;
                EXPECT_GE(p.tB, 0.0);
                EXPECT_LE(p.tB, 1.0);
            }
        }
        // Against a circle.
        {
            const Circle2D circle({2.0, 1.5}, 1.2);
            const CurveCurveIntersection r = intersect2d(*pc, rp, circle, {0.0, kTwoPi}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            EXPECT_GE(r.points.size(), 2u) << how;
            for (const auto& p : r.points) {
                EXPECT_EQ(p.contact, Contact::Crossing) << how;
                const Vec2 onA = pc->evaluate(p.tA);
                const Vec2 onB = circle.evaluate(p.tB);
                EXPECT_LE(std::hypot(onA.x - p.point.x, onA.y - p.point.y), 1e-12) << how;
                EXPECT_LE(std::hypot(onB.x - p.point.x, onB.y - p.point.y), 1e-12) << how;
                EXPECT_NEAR(std::hypot(onA.x - 2.0, onA.y - 1.5), 1.2, 1e-12) << how;
            }
        }
        // A pcurve touching an edge (tangent to it within the tolerance), and one running along
        // it: one touching point, and an overlap.
        for (const double k : {0.5, -0.5, 2.0}) {
            const double y = 1.0 + k * tol;
            const Nurbs2D bump({{0.5, 2.0}, {1.5, y - (2.0 - y)}, {2.5, 2.0}}, {1.0, 1.0, 1.0},
                               {0, 0, 0, 1, 1, 1}, 2);  // its lowest point (1.5, y) at 0.5
            const Line2D edge({0.0, 1.0}, {4.0, 1.0});
            const CurveCurveIntersection r =
                intersect2d(bump, {0.0, 1.0}, edge, {0.0, 1.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            if (k > 1.0) {
                EXPECT_TRUE(r.points.empty()) << how;
                continue;
            }
            ASSERT_EQ(r.points.size(), 1u) << how << k;
            EXPECT_EQ(r.points[0].contact, Contact::Touching) << how;
            EXPECT_NEAR(r.points[0].tA, 0.5, 1e-6) << how;
            EXPECT_NEAR(r.points[0].tB, 1.5 / 4.0, 1e-6) << how;
        }
        {
            const Nurbs2D runs({{0.5, 2.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}, {3.5, 2.0}},
                               {1.0, 1.0, 1.0, 1.0, 1.0}, {0, 0, 0, 0.3, 0.7, 1, 1, 1}, 2);
            // Between its knots 0.3 and 0.7 it runs along y = 0 (its control points there are
            // on it): along the edge.
            // Its ends are where it leaves the band of the tolerance about y = 0, the curve rising
            // quadratically from its knots: found here by bisection on its height.
            const auto leaves = [&](double inside, double outside) {
                for (int i = 0; i < 200; ++i) {
                    const double mid = 0.5 * (inside + outside);
                    if (mid <= std::min(inside, outside) || mid >= std::max(inside, outside)) break;
                    if (std::abs(runs.evaluate(mid).y) <= tol) {
                        inside = mid;
                    } else {
                        outside = mid;
                    }
                }
                return inside;
            };
            const double u0 = leaves(0.3, 0.0);
            const double u1 = leaves(0.7, 1.0);
            const Line2D edge({0.0, 0.0}, {4.0, 0.0});
            const CurveCurveIntersection r =
                intersect2d(runs, {0.0, 1.0}, edge, {0.0, 1.0}, tol, o);
            ASSERT_TRUE(r.problem.empty()) << how << r.problem;
            EXPECT_TRUE(r.points.empty()) << how;
            ASSERT_EQ(r.overlaps.size(), 1u) << how;
            EXPECT_NEAR(r.overlaps[0].onA.min, u0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onA.max, u1, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onB.min, runs.evaluate(u0).x / 4.0, 1e-9) << how;
            EXPECT_NEAR(r.overlaps[0].onB.max, runs.evaluate(u1).x / 4.0, 1e-9) << how;
            EXPECT_TRUE(r.overlaps[0].sameDirection) << how;
        }
    }
}

TEST(CurveCurve2d, ArcsCirclesAndLinesInClosedForm) {
    const double tol = 1e-9;
    // An arc running clockwise (its angles decreasing) against a line, and against a circle; a
    // segment along a box edge, and an arc along a circle.
    const Arc2D arc({1.0, 1.0}, 2.0, kPi, 0.0);   // from (-1, 1) over the top to (3, 1)
    const Line2D level({-2.0, 2.0}, {4.0, 2.0});  // y = 2
    for (const Options& o : {Options{}, generalOnly()}) {
        const std::string how = o.closedForms ? "" : " (general)";
        const CurveCurveIntersection r = intersect2d(arc, {0.0, 1.0}, level, {0.0, 1.0}, tol, o);
        ASSERT_TRUE(r.problem.empty()) << how << r.problem;
        ASSERT_EQ(r.points.size(), 2u) << how;
        // At angles 5 pi / 6 and pi / 6: arc parameters 1/6 and 5/6.
        EXPECT_NEAR(r.points[0].tA, 1.0 / 6.0, 1e-12) << how;
        EXPECT_NEAR(r.points[1].tA, 5.0 / 6.0, 1e-12) << how;
        for (const auto& p : r.points) {
            const Vec2 onA = arc.evaluate(p.tA);
            const Vec2 onB = level.evaluate(p.tB);
            EXPECT_LE(std::hypot(onA.x - p.point.x, onA.y - p.point.y), 1e-12) << how;
            EXPECT_LE(std::hypot(onB.x - p.point.x, onB.y - p.point.y), 1e-12) << how;
        }
        // The arc touching y = 3 (its top) half a tolerance off.
        const Line2D top({-2.0, 3.0 + 0.5 * tol}, {4.0, 3.0 + 0.5 * tol});
        const CurveCurveIntersection t = intersect2d(arc, {0.0, 1.0}, top, {0.0, 1.0}, tol, o);
        ASSERT_TRUE(t.problem.empty()) << how << t.problem;
        ASSERT_EQ(t.points.size(), 1u) << how;
        EXPECT_EQ(t.points[0].contact, Contact::Touching) << how;
        EXPECT_NEAR(t.points[0].tA, 0.5, 1e-6) << how;

        const Circle2D whole({1.0, 1.0}, 2.0);
        const CurveCurveIntersection c =
            intersect2d(arc, {0.25, 0.75}, whole, {0.0, kTwoPi}, tol, o);
        ASSERT_TRUE(c.problem.empty()) << how << c.problem;
        ASSERT_EQ(c.overlaps.size(), 1u) << how;
        EXPECT_NEAR(c.overlaps[0].onA.min, 0.25, 1e-9) << how;
        EXPECT_NEAR(c.overlaps[0].onA.max, 0.75, 1e-9) << how;
        EXPECT_NEAR(c.overlaps[0].onB.min, kPi / 4, 1e-9) << how;
        EXPECT_NEAR(c.overlaps[0].onB.max, 3 * kPi / 4, 1e-9) << how;
        EXPECT_FALSE(c.overlaps[0].sameDirection) << how;

        const Line2D edge({0.0, 0.0}, {4.0, 0.0});
        const Line2D along({1.0, 0.0}, {6.0, 0.0});
        const CurveCurveIntersection l = intersect2d(edge, {0.0, 1.0}, along, {0.0, 1.0}, tol, o);
        ASSERT_TRUE(l.problem.empty()) << how << l.problem;
        ASSERT_EQ(l.overlaps.size(), 1u) << how;
        EXPECT_NEAR(l.overlaps[0].onA.min, 0.25, 1e-12) << how;
        EXPECT_NEAR(l.overlaps[0].onA.max, 1.0, 1e-12) << how;
        EXPECT_NEAR(l.overlaps[0].onB.min, 0.0, 1e-12) << how;
        EXPECT_NEAR(l.overlaps[0].onB.max, 0.6, 1e-12) << how;
    }
    // What it cannot do.
    const Line2D point({1.0, 1.0}, {1.0, 1.0});
    EXPECT_FALSE(intersect2d(point, {0.0, 1.0}, level, {0.0, 1.0}, tol).problem.empty());
    EXPECT_FALSE(intersect2d(arc, {0.0, 1.0}, level, {0.0, 1.0}, -1.0).problem.empty());
}

TEST(CurveCurve2d, TouchingFollowsTheRuleInGeneralPosition) {
    // 2D near-tangencies off the axes at k tolerances, closed form and general path, typed and as
    // NURBS: a circle on a box edge, an arc on a circle, a circle on a tilted segment.
    const double tol = 1e-9;
    int touching = 0;
    for (const double k : gaps()) {
        for (int z = 0; z < 3; ++z) {
            const double phi = 0.4 + 1.9 * z;
            const Vec2 n{std::cos(phi), std::sin(phi)};
            const Vec2 c{1.2, 0.7};
            const double r = 0.8;
            const Circle2D circle(c, r);
            const Vec2 p = c + n * (r + k * tol);
            const Vec2 t{-n.y, n.x};
            const Line2D segment(p - t * 1.5, p + t * 2.0);
            const Arc2D arc(c + n * (r + 0.5 + k * tol), 0.5, phi + kPi + 1.0, phi + kPi - 1.0);
            const std::shared_ptr<NurbsCurve> circleNurbs =
                CircleCurve(conicFrame(Frame{}, c, 0.0), r).toNurbs(0.0, kTwoPi);
            const Nurbs2D asNurbs(
                [&] {
                    std::vector<Vec2> v;
                    for (const Vec3& q : circleNurbs->controlPoints()) v.push_back({q.x, q.y});
                    return v;
                }(),
                circleNurbs->weights(), circleNurbs->knots(), circleNurbs->degree());
            for (const Options& o : {Options{}, generalOnly()}) {
                const std::string what = "k " + std::to_string(k) + " phi " + std::to_string(phi) +
                                         (o.closedForms ? "" : " (general)");
                const CurveCurveIntersection results[] = {
                    intersect2d(circle, {0.0, kTwoPi}, segment, {0.0, 1.0}, tol, o),
                    intersect2d(segment, {0.0, 1.0}, circle, {0.0, kTwoPi}, tol, o),
                    intersect2d(arc, {0.0, 1.0}, circle, {0.0, kTwoPi}, tol, o),
                    intersect2d(asNurbs, {0.0, kTwoPi}, segment, {0.0, 1.0}, tol, o),
                    intersect2d(arc, {0.0, 1.0}, asNurbs, {0.0, kTwoPi}, tol, o)};
                for (const auto& res : results) {
                    ASSERT_TRUE(res.problem.empty()) << what << ": " << res.problem;
                    if (std::abs(k) < 1.0) {
                        ASSERT_EQ(res.points.size(), 1u) << what;
                        EXPECT_EQ(res.points[0].contact, Contact::Touching) << what;
                        EXPECT_LE(
                            std::hypot(res.points[0].point.x - p.x, res.points[0].point.y - p.y),
                            tol)
                            << what;
                        ++touching;
                    } else if (k > 0.0) {
                        EXPECT_TRUE(res.points.empty()) << what;
                    } else {
                        ASSERT_EQ(res.points.size(), 2u) << what;
                        for (const auto& q : res.points) EXPECT_EQ(q.contact, Contact::Crossing);
                    }
                }
            }
        }
    }
    EXPECT_EQ(touching, 4 * 3 * 2 * 5);
}
