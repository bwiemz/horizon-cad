#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/BlockDefinition.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftHatch.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRadialDimension.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/modeling/ProfileValidator.h"

using namespace hz::model;
using namespace hz::draft;
using hz::math::Vec2;

// ---------------------------------------------------------------------------
// Rectangle (4 lines) is closed
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, RectangleIsClosed) {
    std::vector<std::shared_ptr<DraftEntity>> profile;
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 0), Vec2(2, 0)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(2, 0), Vec2(2, 3)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(2, 3), Vec2(0, 3)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 3), Vec2(0, 0)));

    auto result = ProfileValidator::validate(profile);
    EXPECT_TRUE(result.isClosed) << result.errorMessage;
    EXPECT_EQ(result.orderedEdges.size(), 4u);
    EXPECT_TRUE(result.errorMessage.empty());
}

// ---------------------------------------------------------------------------
// Single circle is closed
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, SingleCircleIsClosed) {
    std::vector<std::shared_ptr<DraftEntity>> profile;
    profile.push_back(std::make_shared<DraftCircle>(Vec2(5, 5), 3.0));

    auto result = ProfileValidator::validate(profile);
    EXPECT_TRUE(result.isClosed);
    EXPECT_EQ(result.orderedEdges.size(), 1u);
}

// ---------------------------------------------------------------------------
// Open chain (2 lines) is not closed
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, OpenChainIsNotClosed) {
    std::vector<std::shared_ptr<DraftEntity>> profile;
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 0), Vec2(1, 0)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(1, 0), Vec2(1, 1)));

    auto result = ProfileValidator::validate(profile);
    EXPECT_FALSE(result.isClosed);
    EXPECT_FALSE(result.errorMessage.empty());
}

// ---------------------------------------------------------------------------
// Empty profile is not closed
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, EmptyProfileIsNotClosed) {
    std::vector<std::shared_ptr<DraftEntity>> profile;

    auto result = ProfileValidator::validate(profile);
    EXPECT_FALSE(result.isClosed);
    EXPECT_FALSE(result.errorMessage.empty());
}

// ---------------------------------------------------------------------------
// Unordered rectangle (shuffled lines) still chains correctly
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, UnorderedRectangleChains) {
    std::vector<std::shared_ptr<DraftEntity>> profile;
    // Deliberately out of order and some reversed.
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 0), Vec2(2, 0)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 3), Vec2(2, 3)));  // reversed
    profile.push_back(std::make_shared<DraftLine>(Vec2(2, 0), Vec2(2, 3)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 3), Vec2(0, 0)));

    auto result = ProfileValidator::validate(profile);
    EXPECT_TRUE(result.isClosed) << result.errorMessage;
    EXPECT_EQ(result.orderedEdges.size(), 4u);
}

// ---------------------------------------------------------------------------
// Triangle (3 lines) is closed
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, TriangleIsClosed) {
    std::vector<std::shared_ptr<DraftEntity>> profile;
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 0), Vec2(3, 0)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(3, 0), Vec2(1.5, 2.6)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(1.5, 2.6), Vec2(0, 0)));

    auto result = ProfileValidator::validate(profile);
    EXPECT_TRUE(result.isClosed) << result.errorMessage;
    EXPECT_EQ(result.orderedEdges.size(), 3u);
}

// ---------------------------------------------------------------------------
// Shapes drawn with the Rectangle and Polyline tools are profiles too
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, ARectangleIsAClosedProfileOfFourLines) {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile{
        std::make_shared<hz::draft::DraftRectangle>(hz::math::Vec2(0, 0), hz::math::Vec2(4, 3))};
    auto result = ProfileValidator::validate(profile);
    ASSERT_TRUE(result.isClosed) << result.errorMessage;
    EXPECT_EQ(result.orderedEdges.size(), 4u);
}

TEST(ProfileValidatorTest, AClosedPolylineIsAProfileAndAnOpenOneSaysWhere) {
    std::vector<hz::math::Vec2> pts{{0, 0}, {5, 0}, {5, 5}, {0, 5}};
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> closed{
        std::make_shared<hz::draft::DraftPolyline>(pts, true)};
    auto ok = ProfileValidator::validate(closed);
    ASSERT_TRUE(ok.isClosed) << ok.errorMessage;
    EXPECT_EQ(ok.orderedEdges.size(), 4u);

    std::vector<std::shared_ptr<hz::draft::DraftEntity>> open{
        std::make_shared<hz::draft::DraftPolyline>(pts, false)};
    auto bad = ProfileValidator::validate(open);
    EXPECT_FALSE(bad.isClosed);
    EXPECT_NE(bad.errorMessage.find("(0, 0)"), std::string::npos) << bad.errorMessage;
    EXPECT_NE(bad.errorMessage.find("(0, 5)"), std::string::npos) << bad.errorMessage;
}

TEST(ProfileValidatorTest, UnsupportedEntitiesAreNamed) {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> block{
        std::make_shared<DraftBlockRef>(std::make_shared<BlockDefinition>(), hz::math::Vec2(0, 0))};
    auto result = ProfileValidator::validate(block);
    EXPECT_FALSE(result.isClosed);
    EXPECT_NE(result.errorMessage.find("a block reference (explode it first) cannot be used in a"),
              std::string::npos)
        << result.errorMessage;

    std::vector<std::shared_ptr<hz::draft::DraftEntity>> circleAndLine{
        std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(0, 0), hz::math::Vec2(1, 0)),
        std::make_shared<hz::draft::DraftCircle>(hz::math::Vec2(5, 5), 1.0)};
    auto mixed = ProfileValidator::validate(circleAndLine);
    EXPECT_NE(mixed.errorMessage.find("a circle cannot be joined"), std::string::npos)
        << mixed.errorMessage;
}

// ---------------------------------------------------------------------------
// Ellipses and splines
// ---------------------------------------------------------------------------

namespace {

using Curves = std::vector<std::shared_ptr<DraftEntity>>;

std::shared_ptr<DraftEntity> named(std::shared_ptr<DraftEntity> entity, std::uint64_t id) {
    entity->setId(id);
    return entity;
}

std::string refusalOf(const Curves& curves) {
    const auto result = ProfileValidator::validate(curves);
    EXPECT_FALSE(result.isClosed);
    const auto regions = ProfileValidator::regions(curves);
    EXPECT_FALSE(regions.ok());
    return result.errorMessage;
}

}  // namespace

TEST(ProfileValidatorTest, AnEllipseIsALoopAndAPartOfOneIsNot) {
    auto ellipse = std::make_shared<DraftEllipse>(Vec2(2, 1), 5.0, 3.0, 0.3);
    const auto whole = ProfileValidator::validate({ellipse});
    ASSERT_TRUE(whole.isClosed) << whole.errorMessage;
    EXPECT_EQ(whole.orderedEdges.size(), 1u);

    auto part = std::make_shared<DraftEllipse>(Vec2(2, 1), 5.0, 3.0, 0.3);
    part->setPart(1.0, 2.0);
    EXPECT_NE(refusalOf({part}).find("the profile is open"), std::string::npos);
    const auto closed = ProfileValidator::validate(
        {part, std::make_shared<DraftLine>(part->startPoint(), part->endPoint())});
    ASSERT_TRUE(closed.isClosed) << closed.errorMessage;
    EXPECT_EQ(closed.orderedEdges.size(), 2u);

    EXPECT_EQ(refusalOf({std::make_shared<DraftEllipse>(Vec2(2, 1), 5.0, 0.0)}),
              "an ellipse of the profile at (2, 1) has no width");
}

TEST(ProfileValidatorTest, ASplineIsDividedAtItsCornersAndNowhereElse) {
    const std::vector<Vec2> round = {{10, 0}, {8, 7}, {0, 5}, {-7, 8}, {-10, -1}, {6, -7}};
    const auto smooth =
        ProfileValidator::validate({named(std::make_shared<DraftSpline>(round, true), 7)});
    ASSERT_TRUE(smooth.isClosed) << smooth.errorMessage;
    EXPECT_EQ(smooth.edgeSources, std::vector<std::string>{"e7"});

    // On knots of its own: smooth at 1, where its two halves meet as one line, and not at 2.
    const auto own = DraftSpline::onKnots({{0, 0}, {4, 0}, {6, 2}, {8, 4}, {8, 8}, {4, 8}, {0, 8}},
                                          {}, 2, {0, 0, 0, 1, 1, 2, 2, 3, 3, 3});
    ASSERT_TRUE(own);
    const Curves curves = {named(own, 7),
                           named(std::make_shared<DraftLine>(Vec2(0, 8), Vec2(0, 0)), 8)};
    const auto cornered = ProfileValidator::validate(curves);
    ASSERT_TRUE(cornered.isClosed) << cornered.errorMessage;
    EXPECT_EQ(cornered.edgeSources, (std::vector<std::string>{"e7.0", "e7.1", "e8"}));

    // One that ends where it starts and goes another way there is two, so that no face of it meets
    // itself in an edge.
    const auto drop =
        DraftSpline::onKnots({{0, 0}, {10, 0}, {0, 10}, {0, 0}}, {}, 3, {0, 0, 0, 0, 1, 1, 1, 1});
    ASSERT_TRUE(drop);
    const auto halved = ProfileValidator::validate({named(drop, 7)});
    ASSERT_TRUE(halved.isClosed) << halved.errorMessage;
    EXPECT_EQ(halved.edgeSources, (std::vector<std::string>{"e7.0", "e7.1"}));

    // Of too few points it is the lines between them.
    const auto lines = ProfileValidator::validate(
        {named(std::make_shared<DraftSpline>(std::vector<Vec2>{{0, 0}, {5, 0}, {0, 5}}), 7),
         named(std::make_shared<DraftLine>(Vec2(0, 5), Vec2(0, 0)), 8)});
    ASSERT_TRUE(lines.isClosed) << lines.errorMessage;
    EXPECT_EQ(lines.edgeSources, (std::vector<std::string>{"e7.0", "e7.1", "e8"}));
}

TEST(ProfileValidatorTest, WhatASplineCannotSweepIsSaid) {
    // It turns about on the spot: a cusp, at a place that is no knot of it.
    const auto cusp =
        DraftSpline::onKnots({{0, 0}, {10, 10}, {0, 10}, {10, 0}}, {}, 3, {0, 0, 0, 0, 1, 1, 1, 1});
    ASSERT_TRUE(cusp);
    EXPECT_EQ(refusalOf({cusp, std::make_shared<DraftLine>(Vec2(10, 0), Vec2(0, 0))}),
              "a spline of the profile comes to a stop at (5, 7.5)");
    const std::vector<Vec2> round = {{10, 0}, {8, 7}, {0, 5}, {-7, 8}, {-10, -1}, {6, -7}};
    auto weighted = std::make_shared<DraftSpline>(round, true);
    weighted->setWeights({1, 1, -1, 1, 1, 1});
    EXPECT_EQ(refusalOf({weighted}),
              "a spline of the profile has a point with a weight that is not above zero");
    std::vector<Vec2> nowhere = round;
    nowhere[2].x = std::nan("");
    EXPECT_EQ(refusalOf({std::make_shared<DraftSpline>(nowhere, true)}),
              "a spline of the profile has a point that is not a finite number");
    // An eight.
    EXPECT_NE(
        refusalOf(
            {std::make_shared<DraftSpline>(
                std::vector<Vec2>{{0, 0}, {10, 0}, {10, 10}, {0, 0}, {-10, -10}, {-10, 0}}, true)})
            .find("crosses"),
        std::string::npos);
}

// ---------------------------------------------------------------------------
// Notes on the sketch are not its shape. The Dimension and Text tools draw
// into the sketch being edited, so a swept or lofted profile carries them:
// a dimensioned circle was "a circle joined to other curves", and a note
// "text that cannot be used in a profile".
// ---------------------------------------------------------------------------

TEST(ProfileValidatorTest, DimensionsTextAndHatchesAreNotPartOfTheProfile) {
    std::vector<std::shared_ptr<DraftEntity>> dimensioned{
        std::make_shared<DraftCircle>(Vec2(0, 0), 3.0),
        std::make_shared<DraftRadialDimension>(Vec2(0, 0), 3.0, Vec2(5, 5), false)};
    const auto circle = ProfileValidator::validate(dimensioned);
    EXPECT_TRUE(circle.isClosed) << circle.errorMessage;
    EXPECT_EQ(circle.orderedEdges.size(), 1u);

    std::vector<std::shared_ptr<DraftEntity>> noted{
        std::make_shared<DraftText>(Vec2(1, 1), "note"),
        std::make_shared<DraftRectangle>(Vec2(0, 0), Vec2(4, 3)),
        std::make_shared<DraftHatch>(std::vector<Vec2>{{0, 0}, {4, 0}, {4, 3}, {0, 3}})};
    const auto rectangle = ProfileValidator::validate(noted);
    EXPECT_TRUE(rectangle.isClosed) << rectangle.errorMessage;
    EXPECT_EQ(rectangle.orderedEdges.size(), 4u);

    // Notes alone are no profile.
    std::vector<std::shared_ptr<DraftEntity>> onlyText{
        std::make_shared<DraftText>(Vec2(1, 1), "note")};
    EXPECT_EQ(ProfileValidator::validate(onlyText).errorMessage, "the profile is empty");
}

// ---------------------------------------------------------------------------
// A profile that crosses itself bounds no single region (Phase 105)
// ---------------------------------------------------------------------------

namespace {

std::vector<std::shared_ptr<DraftEntity>> loop(const std::vector<Vec2>& points) {
    std::vector<std::shared_ptr<DraftEntity>> profile;
    for (size_t i = 0; i < points.size(); ++i) {
        profile.push_back(std::make_shared<DraftLine>(points[i], points[(i + 1) % points.size()]));
    }
    return profile;
}

}  // namespace

TEST(ProfileValidatorTest, ABowTieCrossesItself) {
    auto result = ProfileValidator::validate(loop({{0, 0}, {10, 10}, {10, 0}, {0, 10}}));
    EXPECT_FALSE(result.isClosed);
    EXPECT_EQ(result.errorMessage, "the profile crosses itself at (5, 5)");
}

TEST(ProfileValidatorTest, ALoopThatTouchesItselfIsRefused) {
    // Two squares meeting at the corner (1, 1), drawn as one loop through it.
    auto result = ProfileValidator::validate(
        loop({{0, 0}, {1, 0}, {1, 1}, {2, 1}, {2, 2}, {1, 2}, {1, 1}, {0, 1}}));
    EXPECT_FALSE(result.isClosed);
    EXPECT_NE(result.errorMessage.find("crosses itself at (1, 1)"), std::string::npos)
        << result.errorMessage;
}

TEST(ProfileValidatorTest, ConcaveShapesAndArcsAreNotCrossings) {
    // An L: concave, but simple.
    EXPECT_TRUE(ProfileValidator::validate(loop({{0, 0}, {4, 0}, {4, 1}, {1, 1}, {1, 3}, {0, 3}}))
                    .isClosed);

    // A slot: two lines joined by half-circles, listed out of order.
    const double pi = std::acos(-1.0);
    std::vector<std::shared_ptr<DraftEntity>> slot;
    slot.push_back(std::make_shared<DraftLine>(Vec2(0, 0), Vec2(10, 0)));
    slot.push_back(std::make_shared<DraftLine>(Vec2(10, 2), Vec2(0, 2)));
    slot.push_back(std::make_shared<DraftArc>(Vec2(10, 1), 1.0, -pi / 2, pi / 2));
    slot.push_back(std::make_shared<DraftArc>(Vec2(0, 1), 1.0, pi / 2, 3 * pi / 2));
    const auto result = ProfileValidator::validate(slot);
    EXPECT_TRUE(result.isClosed) << result.errorMessage;
}

TEST(ProfileValidatorTest, AnArcThatCutsAcrossTheProfileIsACrossing) {
    // A square whose top is an arc bulging down through its bottom edge.
    const double pi = std::acos(-1.0);
    std::vector<std::shared_ptr<DraftEntity>> profile;
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 0), Vec2(4, 0)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(4, 0), Vec2(4, 1)));
    profile.push_back(std::make_shared<DraftLine>(Vec2(0, 1), Vec2(0, 0)));
    // From (4, 1) round below to (0, 1): centre (2, 1), radius 2, through (2, -1).
    profile.push_back(std::make_shared<DraftArc>(Vec2(2, 1), 2.0, pi, 2 * pi));
    const auto result = ProfileValidator::validate(profile);
    EXPECT_FALSE(result.isClosed);
    EXPECT_NE(result.errorMessage.find("crosses itself"), std::string::npos) << result.errorMessage;
}
