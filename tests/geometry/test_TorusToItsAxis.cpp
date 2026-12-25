// A torus whose tube reaches its axis (exact kernel, stage 6): the part of the tube's circle on one
// side of the axis, from pole to pole. Its parameters, its nearest points, its distance and what it
// meets, against sampling and against its B-spline form.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "IntersectCases.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/IsoCurve.h"
#include "horizon/geometry/surfaces/SignedDistance.h"

namespace {

using namespace hz::test;
using hz::geo::CircleCurve;
using hz::geo::CurveKind;
using hz::geo::LineCurve;
using hz::geo::signedDistance;
using hz::geo::intersect::CurvePoint;
using hz::geo::intersect::CurveSurfaceIntersection;
using hz::math::Mat4;
using hz::math::Vec2;

/// The major radii the tests take, of a tube of radius 2: apples, a ball, lemons.
const std::vector<double> kMajors = {1.998, 1.0, 0.2, 0.0, -0.6, -1.9};
constexpr double kMinor = 2.0;

Frame leaning() {
    return Frame::fromAxis({1.0, -2.0, 0.5}, {0.3, -0.5, 1.0}, {1.0, 0.2, 0.0});
}

Face whole(const Frame& f, double major, double minor = kMinor) {
    const auto s = std::make_shared<Torus>(f, major, minor);
    return {s, {{0.0, kTwoPi}, s->vRange()}};
}

/// The place @p at along the axis of @p f and @p off across it, turned by @p tilt from the axis.
Frame beside(const Frame& f, double at, double off, double tilt) {
    const Vec3 o = f.origin + f.z * at + f.x * off;
    return Frame::fromAxis(o, f.z * std::cos(tilt) + f.y * std::sin(tilt), f.x);
}

/// The total length of the branches of one contact.
double lengths(const SurfaceIntersection& r, Contact contact) {
    double sum = 0.0;
    for (const Branch& b : r.branches) {
        if (b.contact == contact) sum += lengthOf(b);
    }
    return sum;
}

}  // namespace

// ---- The surface --------------------------------------------------------------------------------

TEST(TorusToItsAxis, RunsFromPoleToPole) {
    for (const double major : kMajors) {
        SCOPED_TRACE(major);
        const Frame f = leaning();
        const Torus t(f, major, kMinor);
        EXPECT_TRUE(t.reachesAxis());
        EXPECT_TRUE(t.periodicU());
        EXPECT_FALSE(t.periodicV());
        const double pole = std::sqrt(kMinor * kMinor - major * major);
        EXPECT_NEAR(t.vRange().min, -t.vRange().max, 0.0);
        for (const double u : {0.0, 1.0, 4.0}) {
            EXPECT_LE((t.evaluate(u, t.vRange().max) - (f.origin + f.z * pole)).length(), 1e-14);
            EXPECT_LE((t.evaluate(u, t.vRange().min) - (f.origin - f.z * pole)).length(), 1e-14);
        }
        // Every parallel between them is on u's own side of the axis.
        for (int i = 1; i < 40; ++i) {
            const double v = t.vRange().min + (t.vRange().max - t.vRange().min) * i / 40.0;
            const Vec3 p = t.evaluate(0.7, v) - f.origin;
            EXPECT_GT(p.dot(f.x * std::cos(0.7) + f.y * std::sin(0.7)), 0.0);
        }
    }
    // A ring is as it was.
    const Torus ring(leaning(), 2.002, kMinor);
    EXPECT_FALSE(ring.reachesAxis());
    EXPECT_TRUE(ring.periodicV());
    EXPECT_EQ(ring.vRange().max, kTwoPi);
    // A horn's poles are one point.
    const Torus horn(leaning(), kMinor, kMinor);
    EXPECT_TRUE(horn.reachesAxis());
    EXPECT_NEAR(horn.vRange().max, kPi, 1e-15);
    EXPECT_LE((horn.evaluate(1.0, kPi) - horn.evaluate(1.0, -kPi)).length(), 1e-15);
}

TEST(TorusToItsAxis, InvertGivesEveryPointOfItBack) {
    for (const double major : {1.998, 1.0, 0.2, 0.0, -0.6, -1.9, 2.0}) {
        SCOPED_TRACE(major);
        const Torus t(leaning(), major, kMinor);
        const Interval v = t.vRange();
        for (int i = 0; i <= 40; ++i) {
            for (const double u : {0.0, 0.3, 2.5, 3.9, 5.5}) {
                const double at = v.min + (v.max - v.min) * i / 40.0;
                const Vec3 p = t.evaluate(u, at);
                const Vec2 uv = t.invert(p);
                EXPECT_LE((t.evaluate(uv.x, uv.y) - p).length(), 1e-14 * 8.0);
                EXPECT_GE(uv.y, v.min);
                EXPECT_LE(uv.y, v.max);
                if (i == 0 || i == 40) continue;  // at a pole u means nothing
                EXPECT_NEAR(uv.y, at, 1e-12);
                EXPECT_NEAR(std::remainder(uv.x - u, kTwoPi), 0.0, 1e-10);
            }
        }
    }
}

TEST(TorusToItsAxis, ItsDistanceIsThatToItsNearestPoint) {
    for (const double major : {1.998, 1.0, 0.2, 0.0, -0.6, -1.9, 2.0}) {
        for (const bool mirrored : {false, true}) {
            SCOPED_TRACE(major);
            Frame f = leaning();
            if (mirrored) f.x = f.x * -1.0;
            const Torus t(f, major, kMinor);
            const Interval v = t.vRange();
            for (int i = 0; i <= 24; ++i) {
                for (int j = 0; j <= 24; ++j) {
                    const double rho = 5.0 * i / 24.0;
                    const double z = -4.0 + 8.0 * j / 24.0;
                    const Vec3 p = f.origin + f.x * rho + f.z * z;
                    // The nearest of the meridian on p's side of the axis, sampled, then narrowed.
                    const auto from = [&](double at) {
                        return std::hypot(major + kMinor * std::cos(at) - rho,
                                          kMinor * std::sin(at) - z);
                    };
                    double least = 1e300;
                    double where = 0.0;
                    for (int k = 0; k <= 2000; ++k) {
                        const double at = v.min + (v.max - v.min) * k / 2000.0;
                        if (from(at) < least) {
                            least = from(at);
                            where = at;
                        }
                    }
                    double step = (v.max - v.min) / 2000.0;
                    for (int k = 0; k < 60; ++k) {
                        for (const double at : {where - step, where + step}) {
                            const double held = std::clamp(at, v.min, v.max);
                            if (from(held) < least) {
                                least = from(held);
                                where = held;
                            }
                        }
                        step *= 0.6;
                    }
                    const auto d = signedDistance(t, p);
                    ASSERT_TRUE(d.has_value());
                    EXPECT_NEAR(std::abs(*d), least, 1e-7);
                    const Vec2 uv = t.invert(p);
                    EXPECT_NEAR((t.evaluate(uv.x, uv.y) - p).length(), least, 1e-7);
                    if (least < 1e-6) continue;
                    // Within the tube's circle, on this side of the axis, is within the surface.
                    const bool inside = std::hypot(rho - major, z) < kMinor;
                    const double side = mirrored ? -1.0 : 1.0;
                    EXPECT_EQ(*d * side < 0.0, inside) << rho << " " << z;
                }
            }
        }
    }
}

TEST(TorusToItsAxis, ItsNormalIsAwayFromTheTubesCentre) {
    for (const double major : kMajors) {
        SCOPED_TRACE(major);
        const Torus t(leaning(), major, kMinor);
        const auto turned = t.transformed(Mat4::scale({-1.0, 1.0, 1.0}));
        const Interval v = t.vRange();
        for (const double f : {0.0, 0.01, 0.3, 0.5, 0.8, 1.0}) {
            const double at = v.min + (v.max - v.min) * f;
            const double inward = v.min + (v.max - v.min) * std::clamp(f, 1e-7, 1.0 - 1e-7);
            for (const double u : {0.4, 3.0}) {
                const auto d = t.derivatives(u, inward);
                const Vec3 n = d.du.cross(d.dv);
                EXPECT_LE((t.normal(u, at) - n / n.length()).length(), 1e-6);
                const auto e = turned->derivatives(u, inward);
                const Vec3 m = e.du.cross(e.dv);
                EXPECT_LE((turned->normal(u, at) - m / m.length()).length(), 1e-6);
            }
        }
    }
}

TEST(TorusToItsAxis, ItsBSplineIsIt) {
    for (const double major : {1.998, 1.0, 0.0, -0.6, 2.0}) {
        SCOPED_TRACE(major);
        const Face t = whole(leaning(), major);
        const Face n = asNurbs(t);
        for (int i = 0; i <= 20; ++i) {
            for (int j = 0; j <= 20; ++j) {
                const Vec3 p = n.s->evaluate(kTwoPi * i / 20.0,
                                             t.box.v.min + (t.box.v.max - t.box.v.min) * j / 20.0);
                EXPECT_LE(std::abs(*signedDistance(*t.s, p)), 1e-13);
            }
        }
        // Its parallels are circles that close up at the poles.
        for (const double v : {t.box.v.min, t.box.v.max}) {
            const auto iso = hz::geo::isoCurve(*t.s, false, v);
            ASSERT_NE(iso, nullptr);
            ASSERT_EQ(iso->kind(), CurveKind::Circle);
            EXPECT_EQ(static_cast<const CircleCurve&>(*iso).radius(), 0.0);
        }
    }
}

// ---- Curves through it --------------------------------------------------------------------------

TEST(TorusToItsAxis, ACurveMeetsThePartItHasAndNoOther) {
    const hz::math::ModelTolerance tol;
    for (const double major : kMajors) {
        SCOPED_TRACE(major);
        const Frame f = leaning();
        const Face t = whole(f, major);
        const double pole = std::sqrt(kMinor * kMinor - major * major);
        const auto run = [&](const hz::geo::Curve3& c, Interval range) {
            CurveSurfaceIntersection closed =
                hz::geo::intersect::intersect(c, range, t.s, t.box, tol);
            EXPECT_TRUE(closed.problem.empty()) << closed.problem;
            const CurveSurfaceIntersection other =
                hz::geo::intersect::intersect(c, range, t.s, t.box, tol, general());
            EXPECT_TRUE(other.problem.empty()) << other.problem;
            EXPECT_EQ(closed.points.size(), other.points.size());
            for (std::size_t i = 0; i < std::min(closed.points.size(), other.points.size()); ++i) {
                EXPECT_NEAR(closed.points[i].t, other.points[i].t, 1e-5);
            }
            EXPECT_EQ(closed.overlaps.size(), other.overlaps.size());
            return closed;
        };
        // Along the axis: the two poles.
        const auto axis = run(LineCurve(f.origin, f.z), {-6.0, 6.0});
        ASSERT_EQ(axis.points.size(), 2u);
        EXPECT_NEAR(axis.points[0].t, -pole, 1e-9);
        EXPECT_NEAR(axis.points[1].t, pole, 1e-9);
        // Square to the axis, through it: the two far sides of the tube, not the near ones.
        for (const double z : {0.0, 0.5 * pole}) {
            const auto across = run(LineCurve(f.origin + f.z * z, f.x), {-6.0, 6.0});
            ASSERT_EQ(across.points.size(), 2u);
            EXPECT_NEAR(across.points[1].t, major + std::sqrt(kMinor * kMinor - z * z), 1e-9);
        }
        // Beside the axis, along it: once in and once out, a little within the poles.
        const auto near = run(LineCurve(f.origin + f.x * 0.01, f.z), {-6.0, 6.0});
        EXPECT_EQ(near.points.size(), 2u);
        // The tube's own circle, all of it: on the part the torus has, and off it.
        Frame g = f;
        g.origin = f.origin + f.x * major;
        g.y = f.z;
        g.z = g.x.cross(g.y);
        const auto tube = run(CircleCurve(g, kMinor), {0.0, kTwoPi});
        double lying = 0.0;
        for (const auto& o : tube.overlaps) lying += o.t1 - o.t0;
        const double v = static_cast<const Torus&>(*t.s).poleAngle();
        const double slack = 2.0 * tol.linear / std::sin(v) + 1e-6;
        EXPECT_NEAR(lying, major == 0.0 ? kTwoPi : 2.0 * v, 2.0 * slack);
    }
}

// Any stretch of the tube's circle lies on the part the torus has as far as the poles, wherever the
// two of them round to: that stretch was one point where the last sample of it fell past its end.
TEST(TorusToItsAxis, EveryStretchOfItsCircleLiesOnIt) {
    const hz::math::ModelTolerance tol;
    for (const double major : {1.0, -1.0, 0.2}) {
        const Face t = whole(Frame{}, major);
        const double pole = static_cast<const Torus&>(*t.s).poleAngle();
        Frame g;
        g.origin = {major, 0, 0};
        g.y = {0, 0, 1};
        g.z = {0, -1, 0};
        const CircleCurve tube(g, kMinor);
        for (double from = -3.0; from < 3.2; from += 0.25) {
            for (const double length : {0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, kTwoPi}) {
                SCOPED_TRACE(testing::Message() << major << ": " << length << " from " << from);
                double want = 0.0;
                for (const double turn : {-kTwoPi, 0.0, kTwoPi}) {
                    const double last = std::min(from + length, turn + pole);
                    want += std::max(0.0, last - std::max(from, turn - pole));
                }
                const auto met =
                    hz::geo::intersect::intersect(tube, {from, from + length}, t.s, t.box, tol);
                EXPECT_EQ(met.problem, "");
                double lying = 0.0;
                for (const auto& o : met.overlaps) lying += o.t1 - o.t0;
                EXPECT_NEAR(lying, want, 1e-5);
            }
        }
    }
}

// A line that passes by a pole: whether it comes within the tolerance is for the distance to say,
// all along beside it, and not for the equation, which is of the whole tube.
TEST(TorusToItsAxis, ALineBesideAPole) {
    const hz::math::ModelTolerance tol;
    Placing place(3);
    int touching = 0;
    int clear = 0;
    for (int turn = 0; turn < 4000; ++turn) {
        const double wide = 0.95 * place.unit();
        const Face t = whole(place.frame(1.0), wide, 1.0);
        const Vec3 pole = t.s->evaluate(0.0, t.box.v.max);
        const Frame way = place.frame(0.0);
        const double off = tol.linear * std::pow(10.0, place.unit());
        const LineCurve line(pole + way.x * off, way.z);
        // How near it comes, and whether it goes through: what is farther off than a few hundred
        // times that is no matter of the pole's.
        double least = std::numeric_limits<double>::infinity();
        bool in = false;
        bool out = false;
        const double reach = 200.0 * tol.linear;
        for (int i = -4000; i <= 4000; ++i) {
            const auto d = signedDistance(*t.s, line.evaluate(reach * i / 4000.0));
            ASSERT_TRUE(d.has_value());
            least = std::min(least, std::abs(*d));
            (*d < 0.0 ? in : out) = true;
        }
        if (in && out) continue;
        SCOPED_TRACE(testing::Message() << turn << ": " << least / tol.linear);
        const auto met = hz::geo::intersect::intersect(line, {-reach, reach}, t.s, t.box, tol);
        EXPECT_EQ(met.problem, "");
        if (least < 0.99 * tol.linear) {
            ++touching;
            EXPECT_EQ(met.points.size() + met.overlaps.size(), 1u);
        } else if (least > 1.01 * tol.linear) {
            ++clear;
            EXPECT_TRUE(met.points.empty());
        }
    }
    EXPECT_GT(touching, 100);
    EXPECT_GT(clear, 100);
}

// ---- Surfaces against it ------------------------------------------------------------------------

namespace {

struct Pair {
    std::string name;
    Face other;
};

/// What a torus about @p f of major radius @p major is met with.
std::vector<Pair> others(const Frame& f, double major) {
    const double wide = major + kMinor;
    std::vector<Pair> out;
    out.push_back({"plane square to the axis", plane(beside(f, 0.4, 0.0, 0.0), 6.0)});
    out.push_back({"plane square to it, high", plane(beside(f, 0.9 * kMinor, 0.0, 0.0), 6.0)});
    out.push_back({"leaning plane", plane(beside(f, 0.3, 0.2, 0.7), 6.0)});
    out.push_back({"plane along the axis", plane(beside(f, 0.0, 0.0, kPi / 2.0), 6.0)});
    Frame off = beside(f, 0.0, 0.0, kPi / 2.0);
    off.origin = off.origin + off.z * (0.4 * wide);
    out.push_back({"plane beside the axis", plane(off, 6.0)});
    out.push_back({"coaxial cylinder", cylinder(beside(f, 0.1, 0.0, 0.0), 0.6 * wide)});
    out.push_back({"cylinder beside it", cylinder(beside(f, 0.1, 0.5 * wide, 0.0), 0.3 * wide)});
    out.push_back({"cylinder across it", cylinder(beside(f, 0.1, 0.1, 1.3), 0.25 * wide)});
    out.push_back({"coaxial cone", cone(beside(f, 0.0, 0.0, 0.0), 0.5 * wide, 0.3, -3.0, 3.0)});
    out.push_back(
        {"coaxial cone, its apex within", cone(beside(f, 0.0, 0.0, 0.0), 0.2, 0.5, -3.0, 3.0)});
    out.push_back({"leaning cone", cone(beside(f, 0.0, 0.2, 0.6), 0.5 * wide, 0.2, -2.0, 3.0)});
    out.push_back({"coaxial ball", sphere(beside(f, 0.7, 0.0, 0.0), 0.8 * wide)});
    out.push_back({"ball beside it", sphere(beside(f, 0.3, 0.8 * wide, 0.4), 0.5 * wide)});
    out.push_back({"coaxial ring", torus(beside(f, 0.3, 0.0, 0.0), 0.8 * wide, 0.3 * wide)});
    out.push_back({"ring beside it", torus(beside(f, 0.2, 0.6 * wide, 0.5), 1.0, 0.4)});
    out.push_back({"another such", whole(beside(f, 0.6, 0.5, 0.4), 0.4, 1.3)});
    return out;
}

/// A torus whose tube reaches its axis, somewhere, and one of each other kind near it, as chance
/// (@p place) puts them.
std::pair<Face, Face> chance(Placing& place, int kind) {
    const auto between = [&](double lo, double hi) {
        return 0.5 * (lo + hi) + 0.5 * (hi - lo) * place.unit();
    };
    const double minor = between(1.0, 2.0);
    const Face t = whole(place.frame(1.0), minor * between(-0.9, 0.99), minor);
    const Frame f = place.frame(2.0);
    switch (kind) {
        case 0:
            return {t, plane(f, 10.0)};
        case 1:
            return {t, cylinder(f, between(0.3, 1.5))};
        case 2:
            return {t, cone(f, 1.0, between(0.1, 0.5))};
        case 3:
            return {t, sphere(f, between(0.6, 2.0))};
        case 4:
            return {t, torus(f, 2.0, between(0.3, 0.9))};
        default:
            return {t, whole(f, between(-0.5, 0.9), 1.0)};
    }
}

/// The same two, the other moved so that a place on it, chance's too, is at a pole of the torus.
std::pair<Face, Face> chanceAtAPole(Placing& place, int kind) {
    auto [t, other] = chance(place, kind);
    const auto within = [&](const Interval& r) {
        return 0.5 * (r.min + r.max) + 0.4 * (r.max - r.min) * place.unit();
    };
    const Vec3 on = other.s->evaluate(within(other.box.u), within(other.box.v));
    const Vec3 pole = t.s->evaluate(0.0, place.unit() < 0.0 ? t.box.v.min : t.box.v.max);
    other.s = other.s->transformed(Mat4::translation(pole - on));
    return {t, other};
}

/// The pair met both ways, by the closed forms where there is one and by the general path: each
/// sound, and as much of each contact.
void expectBothWays(const Face& a, const Face& b) {
    const hz::math::ModelTolerance tol;
    const SurfaceIntersection closed = hz::geo::intersect::intersect(a.s, a.box, b.s, b.box, tol);
    expectSound(closed, *a.s, a.box, *b.s, b.box, tol.linear);
    const SurfaceIntersection other = run(b, a);
    EXPECT_NEAR(lengths(closed, Contact::Crossing), lengths(other, Contact::Crossing), 1e-4);
    EXPECT_NEAR(lengths(closed, Contact::Touching), lengths(other, Contact::Touching), 1e-4);
    EXPECT_EQ(closed.points.size(), other.points.size());
}

}  // namespace

TEST(TorusToItsAxis, EachKindAgainstItAndAgainstItsBSpline) {
    for (const double major : kMajors) {
        const Frame f = leaning();
        const Face t = whole(f, major);
        const Face n = asNurbs(t);
        for (const Pair& p : others(f, major)) {
            SCOPED_TRACE(p.name + " and a major radius of " + std::to_string(major));
            const hz::math::ModelTolerance tol;
            const SurfaceIntersection closed =
                hz::geo::intersect::intersect(t.s, t.box, p.other.s, p.other.box, tol);
            expectSound(closed, *t.s, t.box, *p.other.s, p.other.box, tol.linear);
            const SurfaceIntersection turned =
                hz::geo::intersect::intersect(p.other.s, p.other.box, t.s, t.box, tol);
            expectSound(turned, *p.other.s, p.other.box, *t.s, t.box, tol.linear);
            EXPECT_EQ(closed.branches.size(), turned.branches.size());
            const SurfaceIntersection spline =
                hz::geo::intersect::intersect(n.s, n.box, p.other.s, p.other.box, tol);
            EXPECT_TRUE(spline.problem.empty()) << spline.problem;
            EXPECT_NEAR(lengths(closed, Contact::Crossing), lengths(spline, Contact::Crossing),
                        1e-4);
            EXPECT_EQ(closed.overlaps.size(), spline.overlaps.size());
        }
    }
}

TEST(TorusToItsAxis, APlaneAtItsPole) {
    // Square to the axis: past a lemon's tip nothing, at it a point, within it a circle. An apple's
    // pole is at the bottom of a dimple, which the plane is outside of already.
    const double tol = hz::math::ModelTolerance{}.linear;
    for (const double major : {1.0, 0.2, -0.6, -1.0}) {
        SCOPED_TRACE(major);
        const Frame f = leaning();
        const Face t = whole(f, major);
        const double pole = std::sqrt(kMinor * kMinor - major * major);
        const std::size_t side = major > 0.0 ? 1 : 0;
        for (const double k : {-100.0, -0.5, 0.0, 0.5, 100.0}) {
            SCOPED_TRACE(k);
            const Face p = plane(beside(f, pole + k * tol, 0.0, 0.0), 6.0);
            const SurfaceIntersection r = hz::geo::intersect::intersect(t.s, t.box, p.s, p.box, {});
            expectOnBoth(r, *t.s, t.box, *p.s, p.box, tol);
            const bool through = major > 0.0 ? k > 1.0 : k < -1.0;
            EXPECT_EQ(r.points.size(), std::abs(k) < 1.0 ? 1u : 0u);
            EXPECT_EQ(r.branches.size(), side + (through ? 1 : 0));
        }
        // Leaning, through the pole itself: a point of the two, and what the plane cuts.
        const Face p = plane(beside(f, pole, 0.0, 0.4), 6.0);
        const SurfaceIntersection r = hz::geo::intersect::intersect(t.s, t.box, p.s, p.box, {});
        expectSound(r, *t.s, t.box, *p.s, p.box, tol);
        EXPECT_EQ(r.points.size(), 1u);
    }
}

TEST(TorusToItsAxis, OthersThroughItsPolesAboutItsAxis) {
    const double tol = hz::math::ModelTolerance{}.linear;
    for (const double major : {1.0, 0.2, -0.6, -1.0}) {
        SCOPED_TRACE(major);
        const Frame f = leaning();
        const Face t = whole(f, major);
        const double pole = std::sqrt(kMinor * kMinor - major * major);
        struct With {
            std::string name;
            Face other;
            std::size_t points, curves;
        };
        const double a = 0.2;
        const std::vector<With> all = {
            {"a ball with both its poles there", sphere(beside(f, 0.0, 0.0, 0.0), pole), 2, 0},
            {"a cone with its apex there",
             cone(beside(f, pole - 1.0 / std::tan(a), 0.0, 0.0), 1.0, -a, -1.0, 5.2), 1, 1},
            {"the rest of its tube", whole(f, -major), 2, 0},
            {"another on top of it", whole(beside(f, 2.0 * pole, 0.0, 0.0), major), 1,
             major > 0.0 ? 1u : 0u},
        };
        for (const With& w : all) {
            SCOPED_TRACE(w.name);
            const SurfaceIntersection r =
                hz::geo::intersect::intersect(t.s, t.box, w.other.s, w.other.box, {});
            expectSound(r, *t.s, t.box, *w.other.s, w.other.box, tol);
            EXPECT_EQ(r.points.size(), w.points);
            EXPECT_TRUE(r.overlaps.empty());
            // Circles whole, however the seams cut them.
            std::vector<double> heights;
            for (const Branch& b : r.branches) {
                ASSERT_EQ(b.curve->kind(), CurveKind::Circle);
                const Vec3 c = static_cast<const CircleCurve&>(*b.curve).frame().origin;
                const double z = (c - f.origin).dot(f.z);
                if (std::none_of(heights.begin(), heights.end(),
                                 [&](double h) { return std::abs(h - z) < 1e-9; })) {
                    heights.push_back(z);
                }
            }
            EXPECT_EQ(heights.size(), w.curves);
        }
        // Itself again, turned and upside down.
        Frame g = f;
        g.x = f.y;
        g.y = f.x;
        g.z = f.z * -1.0;
        const Face same = whole(g, major);
        const SurfaceIntersection r =
            hz::geo::intersect::intersect(t.s, t.box, same.s, same.box, {});
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        EXPECT_EQ(r.overlaps.size(), 1u);
        EXPECT_TRUE(r.branches.empty());
        EXPECT_TRUE(r.points.empty());
    }
}

TEST(TorusToItsAxis, WhereverItIsPut) {
    Placing place(61);
    for (int i = 0; i < 8; ++i) {
        for (int kind = 0; kind < 6; ++kind) {
            SCOPED_TRACE("kind " + std::to_string(kind) + ", " + std::to_string(i));
            const auto [t, other] = chance(place, kind);
            expectBothWays(t, other);
            const auto [u, through] = chanceAtAPole(place, kind);
            expectBothWays(u, through);
        }
    }
}
