// The smallest box around a part, by which its size is told (ExactBounds.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactShapes.h"
#include "ExactSweptParts.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactBounds.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/SolidTessellator.h"

namespace {

using hz::boolean_cases::named;
using hz::boolean_cases::renamed;
using hz::boolean_cases::SolidPtr;
using hz::math::BoundingBox;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::exact::smallestBoxOf;
namespace exact = hz::model::exact;

using Entities = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

void expectNear(const Vec3& got, const Vec3& wanted, double within, const std::string& what) {
    EXPECT_NEAR(got.x, wanted.x, within) << what;
    EXPECT_NEAR(got.y, wanted.y, within) << what;
    EXPECT_NEAR(got.z, wanted.z, within) << what;
}

/// The box of @p solid's triangles, whose corners are on its true faces.
BoundingBox meshBoxOf(const hz::topo::Solid& solid, double tolerance) {
    const auto mesh = hz::model::SolidTessellator::tessellate(solid, tolerance);
    BoundingBox box;
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        box.expand(Vec3(mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2]));
    }
    return box;
}

/// Checks the box of @p solid against its triangles: none of them is outside it, and none of its
/// sides is farther from them than they stand off the part. Those are told in single precision.
void expectAround(const hz::topo::Solid& solid, const std::string& what) {
    const BoundingBox box = smallestBoxOf(solid);
    ASSERT_TRUE(box.isValid()) << what;
    const double size = box.diagonal();
    const double chord = 1e-3 * size;
    const BoundingBox mesh = meshBoxOf(solid, chord);
    ASSERT_TRUE(mesh.isValid()) << what;
    const Vec3 low = mesh.min() - box.min();
    const Vec3 high = box.max() - mesh.max();
    for (const double off : {low.x, low.y, low.z, high.x, high.y, high.z}) {
        EXPECT_GE(off, -1e-6 * size) << what;
        EXPECT_LE(off, chord) << what;
    }
}

SolidPtr cut(const SolidPtr& part, const SolidPtr& tool) {
    auto made = exact::combine(*part, *tool, hz::model::BooleanType::Subtract);
    EXPECT_EQ(made.outcome, exact::BooleanOutcome::Made) << made.reason;
    return exact::gather(made.bodies);
}

TEST(ExactBounds, AnExtrudedEllipseIsAsWideAsItIs) {
    // Along x it reaches sqrt(12^2 cos^2 + 5^2 sin^2) from its middle. Its control points had made
    // it 26 by 18.6.
    const double c = std::cos(0.4);
    const double s = std::sin(0.4);
    const SolidPtr part = named(hz::model::exact::extrude(
        {std::make_shared<hz::draft::DraftEllipse>(Vec2(3, 4), 12.0, 5.0, 0.4)}, {}, Vec3(0, 0, 1),
        20.0, "ellipse"));
    ASSERT_NE(part, nullptr);
    const Vec3 half(std::hypot(12 * c, 5 * s), std::hypot(12 * s, 5 * c), 10);
    const BoundingBox box = smallestBoxOf(*part);
    ASSERT_TRUE(box.isValid());
    expectNear(box.min(), Vec3(3, 4, 10) - half, 1e-7, "least");
    expectNear(box.max(), Vec3(3, 4, 10) + half, 1e-7, "most");
}

// Where a cut takes the farthest place of a ball or a ring away, it is the rest that is measured.
TEST(ExactBounds, WhatIsLeftOfABallAndOfARing) {
    using hz::boolean_cases::block;
    using hz::boolean_cases::frameAt;
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({1, 2, 3}), 5.0), "ball");
    const BoundingBox whole = smallestBoxOf(*ball);
    expectNear(whole.min(), {-4, -3, -2}, 1e-9, "the ball");
    expectNear(whole.max(), {6, 7, 8}, 1e-9, "the ball");
    // Its cap over z = 6 is a disc of radius 4 below.
    const BoundingBox cap =
        smallestBoxOf(*cut(ball, renamed(SolidPtr(block({-9, -9, -9}, {9, 9, 6})), "cut")));
    expectNear(cap.min(), {-3, -2, 6}, 1e-7, "its cap");
    expectNear(cap.max(), {5, 6, 8}, 1e-7, "its cap");

    const SolidPtr ring = renamed(exact::makeTorus(frameAt({0, 0, 0}), 10.0, 3.0), "ring");
    const BoundingBox half =
        smallestBoxOf(*cut(ring, renamed(SolidPtr(block({-20, -20, -9}, {8, 20, 9})), "cut")));
    // At x = 8 the ring's outside is at sqrt(13^2 - 8^2) along y.
    const double y = std::sqrt(169.0 - 64.0);
    expectNear(half.min(), {8, -y, -3}, 1e-7, "a piece of the ring");
    expectNear(half.max(), {13, y, 3}, 1e-7, "a piece of the ring");
}

// The tip of a cone, and the bulge of a body turned from a spline.
TEST(ExactBounds, AConeAndABodyTurnedFromASpline) {
    const auto cone =
        named(exact::makeCone(hz::geo::Frame::fromAxis({0, 0, 0}, Vec3(1, 0, 0)), 4.0, 0.0, 9.0));
    const BoundingBox tip = smallestBoxOf(*cone);
    expectNear(tip.min(), {0, -4, -4}, 1e-9, "a cone");
    expectNear(tip.max(), {9, 4, 4}, 1e-9, "a cone");

    // The parabola x = 10 + 8 t (1 - t), y = 10 t turned about y: 12 wide at t = 1/2.
    const Entities vase = {
        hz::draft::DraftSpline::onKnots({{10, 0}, {14, 5}, {10, 10}}, {}, 2, {0, 0, 0, 1, 1, 1}),
        std::make_shared<hz::draft::DraftLine>(Vec2(10, 10), Vec2(5, 10)),
        std::make_shared<hz::draft::DraftLine>(Vec2(5, 10), Vec2(5, 0)),
        std::make_shared<hz::draft::DraftLine>(Vec2(5, 0), Vec2(10, 0))};
    const auto turned = named(hz::model::exact::revolve(vase, {}, {0, 0, 0}, {0, 1, 0},
                                                        2.0 * hz::boolean_cases::kPi, "vase"));
    ASSERT_NE(turned, nullptr);
    const BoundingBox box = smallestBoxOf(*turned);
    expectNear(box.min(), {-12, 0, -12}, 1e-7, "a vase");
    expectNear(box.max(), {12, 10, 12}, 1e-7, "a vase");
}

TEST(ExactBounds, HoldsWhatIsDrawnOfRandomParts) {
    std::mt19937 rng(20261229);
    for (int i = 0; i < 40; ++i) {
        const auto shape = hz::boolean_cases::randomShape(rng, static_cast<unsigned>(i), 1.0, 0.5);
        const auto other =
            hz::boolean_cases::randomShape(rng, static_cast<unsigned>(i / 5), 1.0, 0.5);
        const SolidPtr a = renamed(shape.made(), "a");
        const SolidPtr b = renamed(other.made(), "b");
        expectAround(*a, "shape " + std::to_string(i));
        const auto made = exact::combine(*a, *b, hz::model::BooleanType::Subtract);
        for (const auto& body : made.bodies) expectAround(*body, "cut " + std::to_string(i));
    }
    for (const auto& part : hz::swept_cases::allParts(1.0)) {
        std::string why;
        const auto solid = part.made(why);
        ASSERT_NE(solid, nullptr) << part.name << ": " << why;
        expectAround(*solid, part.name);
    }
}

}  // namespace
