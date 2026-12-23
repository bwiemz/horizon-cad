#pragma once

// The operands the surface/surface tests are made of, placed anywhere, and what every one of them
// is run through (exact kernel, stage 4).

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "../PortableRandom.h"
#include "IntersectOracle.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::test {

using geo::Cone;
using geo::Cylinder;
using geo::Frame;
using geo::Interval;
using geo::NurbsSurface;
using geo::Plane;
using geo::Sphere;
using geo::Surface;
using geo::Torus;
using geo::intersect::Branch;
using geo::intersect::Contact;
using geo::intersect::Options;
using geo::intersect::SurfaceIntersection;
using geo::intersect::UvBox;
using math::ModelTolerance;
using math::Vec3;

inline constexpr double kPi = std::numbers::pi;
inline constexpr double kTwoPi = 2.0 * std::numbers::pi;

struct Face {
    std::shared_ptr<const Surface> s;
    UvBox box;
};

struct Case {
    std::string name;
    Face a, b;
};

inline Options general() {
    Options o;
    o.closedForms = false;
    return o;
}

inline Vec3 perpendicularTo(const Vec3& z) {
    const Vec3 other = std::abs(z.x) < 0.8 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
    const Vec3 x = z.cross(other);
    return x / x.length();
}

inline Frame at(const Vec3& origin, const Vec3& axis) {
    return Frame::fromAxis(origin, axis, perpendicularTo(axis / axis.length()));
}

inline Face plane(const Frame& f, double half = 10.0) {
    return {std::make_shared<Plane>(f), {{-half, half}, {-half, half}}};
}
inline Face cylinder(const Frame& f, double r, double h = 5.0) {
    return {std::make_shared<Cylinder>(f, r), {{0.0, kTwoPi}, {-h, h}}};
}
inline Face cone(const Frame& f, double r, double a, double v0 = -2.0, double v1 = 5.0) {
    return {std::make_shared<Cone>(f, r, a), {{0.0, kTwoPi}, {v0, v1}}};
}
inline Face sphere(const Frame& f, double r) {
    return {std::make_shared<Sphere>(f, r), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}};
}
inline Face torus(const Frame& f, double major, double minor) {
    return {std::make_shared<Torus>(f, major, minor), {{0.0, kTwoPi}, {0.0, kTwoPi}}};
}
inline Face asNurbs(const Face& f) {
    return {f.s->toNurbs(f.box.u.min, f.box.u.max, f.box.v.min, f.box.v.max), f.box};
}

inline SurfaceIntersection run(const Face& a, const Face& b, const ModelTolerance& tol = {}) {
    SurfaceIntersection r = geo::intersect::intersect(a.s, a.box, b.s, b.box, tol, general());
    expectSound(r, *a.s, a.box, *b.s, b.box, tol.linear);
    return r;
}

/// The two results name the same branches: as many, each within @p tol of its match, closed as it
/// is and running the same way.
inline void expectSame(const SurfaceIntersection& r, const SurfaceIntersection& want, double tol) {
    ASSERT_EQ(r.branches.size(), want.branches.size());
    std::vector<char> used(r.branches.size(), 0);
    for (const Branch& w : want.branches) {
        double best = 1e300;
        std::size_t which = 0;
        for (std::size_t i = 0; i < r.branches.size(); ++i) {
            if (used[i] != 0) continue;
            const double d = hausdorff(r.branches[i], w);
            if (d < best) {
                best = d;
                which = i;
            }
        }
        used[which] = 1;
        const Branch& got = r.branches[which];
        EXPECT_LE(best, tol);
        EXPECT_EQ(got.closed, w.closed);
        EXPECT_NEAR(lengthOf(got), lengthOf(w), 1e-3);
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

/// The bicubic patch z = @p f(x, y), which is to be of no higher degree, over @p x by @p y.
template <class F>
Face graph(const F& f, const Interval& x, const Interval& y) {
    // The Bezier heights from those at thirds, along the one way and then the other.
    const auto bezier = [](const std::array<double, 4>& h) {
        return std::array<double, 4>{
            h[0], (-5.0 * h[0] + 18.0 * h[1] - 9.0 * h[2] + 2.0 * h[3]) / 6.0,
            (2.0 * h[0] - 9.0 * h[1] + 18.0 * h[2] - 5.0 * h[3]) / 6.0, h[3]};
    };
    const auto third = [](const Interval& r, int i) { return r.min + (r.max - r.min) * i / 3.0; };
    std::array<std::array<double, 4>, 4> h{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            h[static_cast<std::size_t>(j)][static_cast<std::size_t>(i)] =
                f(third(x, i), third(y, j));
        }
    }
    for (auto& row : h) row = bezier(row);
    std::vector<std::vector<Vec3>> points(4);
    for (int i = 0; i < 4; ++i) {
        const auto n = static_cast<std::size_t>(i);
        const std::array<double, 4> column = bezier({h[0][n], h[1][n], h[2][n], h[3][n]});
        for (int j = 0; j < 4; ++j) {
            points[n].push_back({third(x, i), third(y, j), column[static_cast<std::size_t>(j)]});
        }
    }
    const std::vector<double> knots{0, 0, 0, 0, 1, 1, 1, 1};
    return {std::make_shared<NurbsSurface>(points, std::vector(4, std::vector<double>(4, 1.0)),
                                           knots, knots, 3, 3),
            {{0.0, 1.0}, {0.0, 1.0}}};
}

/// A bicubic patch over the unit square scaled to @p side, its heights random.
inline Face bumps(std::mt19937& random, int n, double side, double height, double lift) {
    const Uniform h(-height, height);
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
    Uniform unit_{-1.0, 1.0};
};

}  // namespace hz::test
