#pragma once

// Solids and random placings shared by the exact Boolean's tests.

#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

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

}  // namespace hz::boolean_cases
