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

#include "ExactShapes.h"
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
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::boolean_cases {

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

/// randomShape(), gridShape() and gridRoundShape() made.
inline SolidPtr randomPrimitive(std::mt19937& rng, unsigned kind, double size, double reach) {
    return randomShape(rng, kind, size, reach).made();
}
inline SolidPtr gridSolid(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                          const math::Vec3& by = {}) {
    return gridShape(rng, f, unit, by).made();
}
inline SolidPtr gridRound(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                          const math::Vec3& by = {}) {
    return gridRoundShape(rng, f, unit, by).made();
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
    return model::exact::extrude(profile, plane, {0, 0, 1}, height, name, &why);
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
