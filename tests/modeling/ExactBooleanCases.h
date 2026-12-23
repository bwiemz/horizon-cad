#pragma once

// Solids and random placings shared by the exact Boolean's tests.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "exactboolean/Imprint.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Section.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::boolean_cases {

inline constexpr double kPi = std::numbers::pi;

using SolidPtr = std::unique_ptr<topo::Solid>;

/// A number in [@p lo, @p hi), the same in every standard library (whose distributions differ).
inline double uniform(std::mt19937& rng, double lo, double hi) {
    return lo + (hi - lo) * (static_cast<double>(rng()) / 4294967296.0);
}

inline math::Vec3 randomDirection(std::mt19937& rng) {
    const double z = uniform(rng, -1.0, 1.0);
    const double turn = uniform(rng, 0.0, 2.0 * kPi);
    const double rho = std::sqrt(1.0 - z * z);
    return {rho * std::cos(turn), rho * std::sin(turn), z};
}

/// A frame turned any way, its origin within @p reach along each axis.
inline geo::Frame randomFrame(std::mt19937& rng, double reach) {
    // One at a time: the order a call's arguments are worked out in is the compiler's.
    const double x = uniform(rng, -reach, reach);
    const double y = uniform(rng, -reach, reach);
    const double z = uniform(rng, -reach, reach);
    const math::Vec3 axis = randomDirection(rng);
    const math::Vec3 hint = randomDirection(rng);
    return geo::Frame::fromAxis({x, y, z}, axis, hint);
}

/// @p f with the last digits of its numbers moved a little: what another machine's rounding makes
/// of it. What is built in it must come out the same.
inline geo::Frame nudged(geo::Frame f, std::mt19937& rng) {
    for (math::Vec3* v : {&f.origin, &f.x, &f.y, &f.z}) {
        for (double* x : {&v->x, &v->y, &v->z}) {
            const int steps = static_cast<int>(rng() % 9U) - 4;
            for (int i = 0; i < std::abs(steps); ++i) *x = std::nextafter(*x, steps * 1e9);
        }
    }
    return f;
}

/// The frame at @p origin, its axes the world's.
inline geo::Frame frameAt(const math::Vec3& origin) {
    geo::Frame f;
    f.origin = origin;
    return f;
}

inline SolidPtr block(const math::Vec3& lo, const math::Vec3& hi) {
    return model::exact::makeBlock(lo, hi);
}

/// An upright cylinder, its foot's centre at @p foot and its seam toward @p seam.
inline SolidPtr pin(const math::Vec3& foot, double radius, double height,
                    const math::Vec3& seam = {1, 0, 0}) {
    return model::exact::makeCylinder(geo::Frame::fromAxis(foot, {0, 0, 1}, seam), radius, height);
}

/// A cylinder from @p from to @p to, its seam toward @p seam.
inline SolidPtr rod(const math::Vec3& from, const math::Vec3& to, double radius,
                    const math::Vec3& seam) {
    return model::exact::makeCylinder(geo::Frame::fromAxis(from, to - from, seam), radius,
                                      (to - from).length());
}

/// A primitive of kind @p kind (0 to 6: box, cylinder, cone, frustum, sphere, torus, sphere
/// sector) of about @p size, placed at random within @p reach.
inline SolidPtr randomPrimitive(std::mt19937& rng, unsigned kind, double size, double reach) {
    const geo::Frame f = randomFrame(rng, reach);
    const double a = uniform(rng, 0.3, 1.0) * size;
    const double b = uniform(rng, 0.3, 1.0) * size;
    const double c = uniform(rng, 0.3, 1.0) * size;
    switch (kind % 7) {
        case 0:
            return model::exact::makeBox(f, a, b, c);
        case 1:
            return model::exact::makeCylinder(f, 0.5 * a, b);
        case 2:
            return model::exact::makeCone(f, 0.6 * a, 0.0, b);
        case 3:
            return model::exact::makeCone(f, 0.5 * a, 0.25 * a, b);
        case 4:
            return model::exact::makeSphere(f, 0.6 * a);
        case 5:
            return model::exact::makeTorus(f, 0.5 * a, 0.15 * b);
        default:
            return model::exact::makeSphereSector(f, 0.7 * a, uniform(rng, 0.5, 5.5));
    }
}

inline const char* primitiveName(unsigned kind) {
    static const char* const names[] = {"box",    "cylinder", "cone",         "frustum",
                                        "sphere", "torus",    "sphere sector"};
    return names[kind % 7];
}

/// A whole number from @p lo to @p hi.
inline int whole(std::mt19937& rng, int lo, int hi) {
    return lo + static_cast<int>(rng() % static_cast<unsigned long>(hi - lo + 1));
}

/// A place on a grid, up to 4 of @p unit along each axis of @p f, moved by @p by.
inline math::Vec3 gridPlace(std::mt19937& rng, const geo::Frame& f, double unit,
                            const math::Vec3& by) {
    const int x = whole(rng, 0, 4);
    const int y = whole(rng, 0, 4);
    const int z = whole(rng, 0, 4);
    return f.origin + f.x * (unit * x) + f.y * (unit * y) + f.z * (unit * z) + by;
}

/// A frame at @p origin along any of the axes of @p f, up or down, its x along another.
inline geo::Frame gridFrame(std::mt19937& rng, const geo::Frame& f, const math::Vec3& origin) {
    const std::array<math::Vec3, 3> axes = {f.x, f.y, f.z};
    const std::size_t up = rng() % 3;
    const std::size_t seam = (up + 1 + rng() % 2) % 3;
    const double way = rng() % 2 == 0 ? 1.0 : -1.0;
    const double turn = rng() % 2 == 0 ? 1.0 : -1.0;
    return geo::Frame::fromAxis(origin, axes[up] * way, axes[seam] * turn);
}

/// A box or a pin on a grid: every size and place a whole number of @p unit in the frame @p f, the
/// whole of it moved by @p by.
inline SolidPtr gridSolid(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                          const math::Vec3& by = {}) {
    const math::Vec3 foot = gridPlace(rng, f, unit, by);
    const double a = unit * whole(rng, 1, 4);
    const double b = unit * whole(rng, 1, 4);
    const double c = unit * whole(rng, 1, 4);
    if (rng() % 2 == 0) {
        geo::Frame placed = f;
        placed.origin = foot;
        return model::exact::makeBox(placed, a, b, c);
    }
    return model::exact::makeCylinder(gridFrame(rng, f, foot), a, c);
}

/// A cone, a frustum, a ball or a ring on the grid gridSolid() uses.
inline SolidPtr gridRound(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                          const math::Vec3& by = {}) {
    const math::Vec3 foot = gridPlace(rng, f, unit, by);
    const geo::Frame placed = gridFrame(rng, f, foot);
    const int a = whole(rng, 1, 4);
    const int b = whole(rng, 1, 4);
    switch (rng() % 4) {
        case 0:
            return model::exact::makeCone(placed, unit * a, 0.0, unit * b);
        case 1:
            return model::exact::makeCone(placed, unit * (a + 1), unit * a, unit * b);
        case 2:
            return model::exact::makeSphere(placed, unit * a);
        default:
            return model::exact::makeTorus(placed, unit * (a + 1), unit * std::min(a, b));
    }
}

/// The model tolerance of two solids together.
inline math::ModelTolerance toleranceOf(const topo::Solid& a, const topo::Solid& b) {
    return math::ModelTolerance::forExtent(topo::exactExtent({&a, &b}));
}

using Profile = std::vector<std::shared_ptr<draft::DraftEntity>>;

inline void addLoop(Profile& profile, const std::vector<math::Vec2>& corners) {
    for (std::size_t i = 0; i < corners.size(); ++i) {
        profile.push_back(
            std::make_shared<draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
}

/// @p corners swept @p height up from @p z.
inline SolidPtr prism(const std::vector<math::Vec2>& corners, double z, double height,
                      const std::string& name = "x") {
    Profile profile;
    addLoop(profile, corners);
    const draft::SketchPlane plane({0, 0, z}, {0, 0, 1}, {1, 0, 0});
    std::string why;
    return model::Extrude::exact(profile, plane, {0, 0, 1}, height, name, &why);
}

/// Two solids with their sections.
struct Sectioned {
    SolidPtr a, b;
    math::ModelTolerance tolerance;
    model::exact::Operand first, second;
    model::exact::Imprint imprint;
    model::exact::Sections sections;

    Sectioned(SolidPtr one, SolidPtr two)
        : a(std::move(one)), b(std::move(two)), tolerance(toleranceOf(*a, *b)) {
        first = model::exact::prepare(*a, tolerance);
        second = model::exact::prepare(*b, tolerance);
        EXPECT_EQ(first.problem, "");
        EXPECT_EQ(second.problem, "");
        imprint = model::exact::imprint(first, second, tolerance);
        EXPECT_EQ(imprint.problem, "");
        if (imprint.problem.empty()) {
            sections = model::exact::sections(first, second, imprint, tolerance);
        }
    }
    const model::exact::Operand& solid(int s) const {
        return s == model::exact::kFirst ? first : second;
    }
    std::string nameA(const model::exact::Section& s) const {
        return model::exact::nameOf(*first.faces[s.faceA].face);
    }
    const model::exact::SharedVertex& vertex(int v) const {
        return imprint.vertices[static_cast<std::size_t>(v)];
    }
};

}  // namespace hz::boolean_cases
