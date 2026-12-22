// Any two surfaces by subdivision and marching (exact kernel, stage 4): against the closed forms,
// and by witnesses found without the library.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "../TimeLimits.h"
#include "IntersectOracle.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::Cone;
using hz::geo::CurveKind;
using hz::geo::Cylinder;
using hz::geo::Frame;
using hz::geo::NurbsSurface;
using hz::geo::Plane;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::geo::intersect::Branch;
using hz::geo::intersect::intersect;
using hz::geo::intersect::Options;
using hz::geo::intersect::SurfaceIntersection;
using hz::geo::intersect::UvBox;
using hz::math::ModelTolerance;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

struct Face {
    std::shared_ptr<const Surface> s;
    UvBox box;
};

struct Case {
    std::string name;
    Face a, b;
};

Options general() {
    Options o;
    o.closedForms = false;
    return o;
}

Vec3 perpendicularTo(const Vec3& z) {
    const Vec3 other = std::abs(z.x) < 0.8 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
    const Vec3 x = z.cross(other);
    return x / x.length();
}

Frame at(const Vec3& origin, const Vec3& axis) {
    return Frame::fromAxis(origin, axis, perpendicularTo(axis / axis.length()));
}

Face plane(const Frame& f, double half = 10.0) {
    return {std::make_shared<Plane>(f), {{-half, half}, {-half, half}}};
}
Face cylinder(const Frame& f, double r, double h = 5.0) {
    return {std::make_shared<Cylinder>(f, r), {{0.0, kTwoPi}, {-h, h}}};
}
Face cone(const Frame& f, double r, double a, double v0 = -2.0, double v1 = 5.0) {
    return {std::make_shared<Cone>(f, r, a), {{0.0, kTwoPi}, {v0, v1}}};
}
Face sphere(const Frame& f, double r) {
    return {std::make_shared<Sphere>(f, r), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}};
}
Face torus(const Frame& f, double major, double minor) {
    return {std::make_shared<Torus>(f, major, minor), {{0.0, kTwoPi}, {0.0, kTwoPi}}};
}
Face asNurbs(const Face& f) {
    return {f.s->toNurbs(f.box.u.min, f.box.u.max, f.box.v.min, f.box.v.max), f.box};
}

SurfaceIntersection run(const Face& a, const Face& b, const ModelTolerance& tol = {}) {
    SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, tol, general());
    hz::test::expectSound(r, *a.s, a.box, *b.s, b.box, tol.linear);
    return r;
}

/// The crossing cases of the closed forms: every pair, in a general frame.
std::vector<Case> crossingCases() {
    const Frame f = Frame::fromAxis({1.0, -2.0, 3.0}, {1.0, 2.0, 2.0}, {0.0, 0.3, 1.0});
    const auto local = [&](double x, double y, double z) {
        return f.origin + f.x * x + f.y * y + f.z * z;
    };
    const auto dir = [&](double x, double y, double z) { return f.x * x + f.y * y + f.z * z; };
    const auto coaxial = [&](double z, double turn) {
        return Frame::fromAxis(local(0, 0, z), f.z, f.x * std::cos(turn) + f.y * std::sin(turn));
    };
    std::vector<Case> out;
    const auto add = [&](const std::string& name, const Face& a, const Face& b) {
        out.push_back({name, a, b});
    };
    add("plane, plane", plane(f), plane(at(local(1, 2, 0.5), dir(1, 0.3, 0.4))));
    add("plane square to a cylinder", plane(at(local(0, 0, 1), f.z)), cylinder(f, 2.0));
    add("plane across a cylinder", plane(at(local(0, 0, 0.5), dir(0.5, 0.1, 0.8))),
        cylinder(f, 2.0));
    add("plane along a cylinder", plane(at(local(0.7, 0, 0), dir(1, 0.2, 0))), cylinder(f, 2.0));
    add("plane square to a cone", plane(at(local(0, 0, 1), f.z)), cone(f, 2.0, 0.4));
    add("plane across a cone", plane(at(local(0, 0, 1), dir(0.3, 0.1, 0.8))), cone(f, 2.0, 0.4));
    add("a hyperbola", plane(at(local(1, 0, 0), dir(1, 0.1, 0.05))), cone(f, 2.0, 0.4));
    add("plane, sphere", plane(at(local(0.5, 1, 0), dir(0.3, 0.7, 0.8))), sphere(f, 3.0));
    add("plane square to a torus", plane(at(local(0, 0, 0.4), f.z)), torus(f, 5.0, 1.0));
    add("plane through a torus's axis", plane(at(f.origin, dir(0.6, 0.8, 0))), torus(f, 5.0, 1.0));
    add("cylinder, cone", cylinder(coaxial(0, 1.0), 2.5), cone(f, 2.0, 0.4));
    add("cylinder, sphere", cylinder(coaxial(0, 1.0), 2.0), sphere(f, 3.0));
    add("cylinder, torus", cylinder(coaxial(0, 1.0), 5.3), torus(f, 5.0, 1.0));
    add("cone, sphere", cone(coaxial(0, 1.0), 1.0, 0.3), sphere(f, 3.0));
    add("cone, torus", cone(coaxial(0, 1.0), 4.8, 0.3), torus(f, 5.0, 1.0));
    add("sphere, torus", sphere(coaxial(0.2, 1.0), 5.2), torus(f, 5.0, 1.0));
    add("torus, torus", torus(coaxial(0.8, 1.0), 5.5, 1.2), torus(f, 5.0, 1.0));
    add("sphere, sphere", sphere(at(local(1.4, 0.7, 1), dir(1, 2, 3)), 2.0), sphere(f, 3.0));
    add("parallel cylinders", cylinder(at(local(1.5, 0.4, 0), f.z), 1.2, 3.0), cylinder(f, 2.0));
    return out;
}

/// The two results name the same branches: as many, each within @p tol of its match, closed as it
/// is and running the same way.
void expectSame(const SurfaceIntersection& r, const SurfaceIntersection& want, double tol) {
    ASSERT_EQ(r.branches.size(), want.branches.size());
    std::vector<char> used(r.branches.size(), 0);
    for (const Branch& w : want.branches) {
        double best = 1e300;
        std::size_t which = 0;
        for (std::size_t i = 0; i < r.branches.size(); ++i) {
            if (used[i] != 0) continue;
            const double d = hz::test::hausdorff(r.branches[i], w);
            if (d < best) {
                best = d;
                which = i;
            }
        }
        used[which] = 1;
        const Branch& got = r.branches[which];
        EXPECT_LE(best, tol);
        EXPECT_EQ(got.closed, w.closed);
        EXPECT_NEAR(hz::test::lengthOf(got), hz::test::lengthOf(w), 1e-3);
        // The same way: at a third of its length the other's tangent agrees.
        const auto here = got.curve->derivatives(got.t0 + (got.t1 - got.t0) / 3.0);
        double least = 1e300;
        Vec3 along;
        for (int i = 0; i <= 2000; ++i) {
            const auto d = w.curve->derivatives(w.t0 + (w.t1 - w.t0) * i / 2000.0);
            const double off = (d.point - here.point).length();
            if (off < least) {
                least = off;
                along = d.d1;
            }
        }
        EXPECT_GT(along.dot(here.d1) / (along.length() * here.d1.length()), 0.99);
    }
}

/// A bicubic patch over the unit square scaled to @p side, its heights random.
Face bumps(std::mt19937& random, int n, double side, double height, double lift) {
    std::uniform_real_distribution<double> h(-height, height);
    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (int i = 0; i < n; ++i) {
        points.emplace_back();
        weights.emplace_back(static_cast<std::size_t>(n), 1.0);
        for (int j = 0; j < n; ++j) {
            points.back().push_back({side * i / (n - 1), side * j / (n - 1), lift + h(random)});
        }
    }
    std::vector<double> knots(4, 0.0);
    for (int i = 1; i < n - 3; ++i) knots.push_back(static_cast<double>(i) / (n - 3));
    knots.insert(knots.end(), 4, 1.0);
    return {std::make_shared<NurbsSurface>(points, weights, knots, knots, 3, 3),
            {{0.0, 1.0}, {0.0, 1.0}}};
}

}  // namespace

TEST(IntersectGeneral, MatchesEveryClosedForm) {
    const ModelTolerance tol;
    for (const Case& c : crossingCases()) {
        SCOPED_TRACE(c.name);
        const SurfaceIntersection want = intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol);
        ASSERT_TRUE(want.problem.empty()) << want.problem;
        ASSERT_FALSE(want.branches.empty());
        const SurfaceIntersection got = run(c.a, c.b);
        for (const Branch& b : got.branches) {
            EXPECT_EQ(b.curve->kind(), CurveKind::Intersection);
        }
        expectSame(got, want, tol.linear);
    }
}

TEST(IntersectGeneral, NurbsFormsMatchTheClosedForms) {
    const ModelTolerance tol;
    for (const Case& c : crossingCases()) {
        SCOPED_TRACE(c.name);
        const SurfaceIntersection want = intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol);
        expectSame(run(asNurbs(c.a), asNurbs(c.b)), want, tol.linear);
    }
}

TEST(IntersectGeneral, PerpendicularPipes) {
    // Axes at right angles, 0.5 apart: the thinner passes through the other, in two closed loops
    // (each cut where it passes a seam: the boxes start their turns off the loops).
    const Face a = {
        std::make_shared<Cylinder>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 3.0),
        {{0.5 * kPi, 2.5 * kPi}, {-5, 5}}};
    const Face b = cylinder(at({0.0, 0.5, 0.0}, {1, 0, 0}), 2.0);
    const SurfaceIntersection r = run(a, b);
    // Each loop goes once round B, so once through its seam: one closed branch.
    ASSERT_EQ(r.branches.size(), 2u);
    for (const Branch& x : r.branches) EXPECT_TRUE(x.closed);
}

TEST(IntersectGeneral, ThroughPolesAndApexes) {
    // A branch through a sphere's pole goes on from the other side of it; one through a cone's
    // apex ends there, at a listed point. Along the axes, where the branches leave along the
    // seams, and in a general frame.
    const ModelTolerance tol;
    const Frame straight = Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0});
    const Frame general = Frame::fromAxis({1.0, -2.0, 3.0}, {1.0, 2.0, 2.0}, {0.0, 0.3, 1.0});
    const double apex = -2.0 / std::tan(0.4);
    for (const Frame& f : {straight, general}) {
        const auto local = [&](double x, double y, double z) {
            return f.origin + f.x * x + f.y * y + f.z * z;
        };
        const auto dir = [&](double x, double y, double z) { return f.x * x + f.y * y + f.z * z; };
        const Face ball = sphere(f, 3.0);
        const Face horn = cone(f, 2.0, 0.4, -8.0, 5.0);
        const std::vector<Case> cases = {
            {"plane through both poles", plane(at(f.origin, dir(0.6, 0.8, 0))), ball},
            {"plane through one pole", plane(at(local(0, 0, 3), dir(0.6, 0.2, 0.7))), ball},
            {"plane along the apex", plane(at(local(0, 0, apex), dir(1, 0.2, 0.1))), horn},
            {"plane at the apex", plane(at(local(0, 0, apex), dir(0.1, 0.1, 1))), horn},
        };
        for (const Case& c : cases) {
            SCOPED_TRACE(c.name);
            const SurfaceIntersection want = intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol);
            const SurfaceIntersection got = run(c.a, c.b);
            expectSame(got, want, tol.linear);
            ASSERT_EQ(got.points.size(), want.points.size());
            for (std::size_t i = 0; i < got.points.size(); ++i) {
                EXPECT_LE((got.points[i].point - want.points[i].point).length(), tol.linear);
                EXPECT_EQ(got.points[i].contact, want.points[i].contact);
            }
        }
        // A cylinder through both poles of a sphere, tangent to neither.
        EXPECT_GE(run(cylinder(at(local(1, 0, 0), f.z), 1.0), ball).branches.size(), 4u);
        // A sphere through a cone's apex: a loop out of it and back on each nappe.
        const SurfaceIntersection loops =
            run(sphere(at(local(0, 1.5, apex), dir(0, 0.1, 1)), 1.5), horn);
        ASSERT_EQ(loops.branches.size(), 2u);
        ASSERT_EQ(loops.points.size(), 1u);
        for (const Branch& b : loops.branches) {
            EXPECT_EQ(b.startPoint, 0);
            EXPECT_EQ(b.endPoint, 0);
        }
    }
}

TEST(IntersectGeneral, ATorusCutObliquely) {
    const Face t = torus(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5.0, 1.0);
    for (const double degrees : {5.0, 30.0, 80.0}) {
        SCOPED_TRACE(degrees);
        const double a = degrees * kPi / 180.0;
        const Face p = plane(at({0, 0, 0}, {0, std::sin(a), std::cos(a)}));
        EXPECT_GE(run(t, p).branches.size(), 2u);
        EXPECT_GE(run(asNurbs(t), p).branches.size(), 2u);
    }
}

TEST(IntersectGeneral, TwoBicubicBumps) {
    for (const unsigned seed : {1u, 2u, 3u, 4u, 5u, 6u}) {
        SCOPED_TRACE(seed);
        std::mt19937 random(seed);
        const Face a = bumps(random, 8, 10.0, 1.5, 0.0);
        const Face b = bumps(random, 8, 10.0, 1.5, 0.2);
        EXPECT_FALSE(run(a, b).branches.empty());
    }
}

TEST(IntersectGeneral, APeriodicWindowPastTheSeam) {
    // Review Focus 3: boxes that start anywhere and run past 2 pi.
    const Face ring = asNurbs(torus(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5.0, 1.0));
    const Face pipe =
        cylinder(Frame::fromAxis({5.0, 0.0, 0.0}, {0.2, 0.1, 1}, {1, 0, 0}), 0.6, 3.0);
    Face past = ring;
    past.box.u = {5.0, 8.0};
    past.box.v = {-1.0, 4.0};
    Face turned = pipe;
    turned.box.u = {5.0, 5.0 + kTwoPi};
    const SurfaceIntersection r = run(past, turned);
    EXPECT_FALSE(r.branches.empty());
    const auto inside = [](const hz::geo::Pcurve& p, const UvBox& box) {
        hz::math::Vec2 last;
        for (int i = 0; i <= 200; ++i) {
            const auto uv = p.curve->evaluate(p.start + (p.end - p.start) * i / 200.0);
            EXPECT_GE(uv.x, box.u.min - 1e-6);
            EXPECT_LE(uv.x, box.u.max + 1e-6);
            EXPECT_GE(uv.y, box.v.min - 1e-6);
            EXPECT_LE(uv.y, box.v.max + 1e-6);
            if (i > 0) {
                EXPECT_LT((uv - last).length(), 0.2);
            }
            last = uv;
        }
    };
    for (const Branch& b : r.branches) {
        inside(b.onA, past.box);
        inside(b.onB, turned.box);
    }
}

/// Places primitives at random.
class Placing {
public:
    explicit Placing(unsigned seed) : random_(seed) {}
    std::mt19937& engine() { return random_; }
    double unit() { return unit_(random_); }
    Frame frame(double far) {
        const double x = far * unit();
        const double y = far * unit();
        const double z = far * unit();
        Vec3 d;
        do {
            d.x = unit();
            d.y = unit();
            d.z = unit();
        } while (d.length() < 0.2 || d.length() > 1.0);
        return at({x, y, z}, d);
    }

private:
    std::mt19937 random_;
    std::uniform_real_distribution<double> unit_{-1.0, 1.0};
};

TEST(IntersectGeneral, RandomCylinders) {
    Placing place(7);
    std::size_t crossed = 0;
    for (int i = 0; i < 200; ++i) {
        SCOPED_TRACE(i);
        const Face a = cylinder(place.frame(1.0), 1.0 + 0.5 * place.unit());
        crossed += run(a, cylinder(place.frame(1.0), 1.0 + 0.5 * place.unit())).branches.size();
        const Face c = cylinder(place.frame(1.0), 1.0 + 0.5 * place.unit());
        crossed += run(c, sphere(place.frame(1.0), 1.5 + 0.5 * place.unit())).branches.size();
    }
    EXPECT_GT(crossed, 600u);
}

TEST(IntersectGeneral, RandomConesAndTori) {
    Placing place(8);
    std::size_t crossed = 0;
    for (int i = 0; i < 200; ++i) {
        SCOPED_TRACE(i);
        const Face a = cone(place.frame(1.0), 1.0, 0.3 + 0.2 * place.unit());
        crossed += run(a, torus(place.frame(1.0), 2.5, 0.7 + 0.3 * place.unit())).branches.size();
    }
    EXPECT_GT(crossed, 400u);
}

TEST(IntersectGeneral, RandomBumpsAndPlanes) {
    Placing place(9);
    std::size_t crossed = 0;
    for (int i = 0; i < 200; ++i) {
        SCOPED_TRACE(i);
        const Face a = bumps(place.engine(), 6, 6.0, 1.0, 0.0);
        const Vec3 through{3.0, 3.0, 0.3 * place.unit()};
        const Vec3 normal{0.3 * place.unit(), 0.3 * place.unit(), 1.0};
        const Face b = plane(at(through, normal), 6.0);
        const ModelTolerance tol;
        const SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, tol, general());
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        hz::test::expectOnBoth(r, *a.s, a.box, *b.s, b.box, tol.linear);
        hz::test::expectComplete(r, *a.s, a.box, *b.s, b.box, tol.linear, true);
        crossed += r.branches.size();
    }
    EXPECT_GT(crossed, 200u);
}

TEST(IntersectGeneral, TwoPrimitivesInTime) {
    HZ_SKIP_WITHOUT_TIME_LIMITS();
    const Face a = cylinder(at({0, 0, 0}, {0, 0, 1}), 3.0);
    const Face b = cylinder(at({0.0, 0.5, 0.0}, {1, 0, 0}), 2.0);
    const ModelTolerance tol;
    double best = 1e300;
    for (int i = 0; i < 5; ++i) {
        const auto start = std::chrono::steady_clock::now();
        const SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, tol, general());
        const std::chrono::duration<double, std::milli> took =
            std::chrono::steady_clock::now() - start;
        EXPECT_FALSE(r.branches.empty());
        best = std::min(best, took.count());
    }
#ifdef NDEBUG
    EXPECT_LT(best, 25.0);
#else
    EXPECT_LT(best, 250.0 * HZ_UNOPTIMIZED_SLOWDOWN);
#endif
}
