#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/ProfileValidator.h"
#include "horizon/modeling/SheetMetalSolid.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"

using hz::math::Vec2;
using hz::model::MassPropertiesCalculator;
using hz::model::SheetMetalParams;
using hz::model::SheetMetalSolid;
using hz::model::SheetMetalStrip;

namespace {

constexpr double kPi = hz::math::kPi;

SheetMetalParams params() {
    SheetMetalParams p;
    p.thickness = 1.0;
    p.bendRadius = 2.0;
    p.kFactor = 0.44;
    return p;
}

using Profile = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

/// @p profile runs round @p corners in order, one entity from each to the next: an arc (its ends
/// either way round, as an arc runs counter-clockwise) where @p arcs has its place, else a line.
void expectOutline(const Profile& profile, const std::vector<Vec2>& corners,
                   const std::set<std::size_t>& arcs) {
    ASSERT_EQ(profile.size(), corners.size());
    for (std::size_t k = 0; k < profile.size(); ++k) {
        SCOPED_TRACE(k);
        const Vec2 from = corners[k];
        const Vec2 to = corners[(k + 1) % corners.size()];
        if (arcs.count(k) == 0) {
            const auto* line = dynamic_cast<const hz::draft::DraftLine*>(profile[k].get());
            ASSERT_NE(line, nullptr);
            EXPECT_LT((line->start() - from).length(), 1e-12);
            EXPECT_LT((line->end() - to).length(), 1e-12);
            continue;
        }
        const auto* arc = dynamic_cast<const hz::draft::DraftArc*>(profile[k].get());
        ASSERT_NE(arc, nullptr);
        const double asRun =
            std::max((arc->startPoint() - from).length(), (arc->endPoint() - to).length());
        const double back =
            std::max((arc->startPoint() - to).length(), (arc->endPoint() - from).length());
        EXPECT_LT(std::min(asRun, back), 1e-12);
    }
}

/// How long @p profile's entities [begin, end) are together.
double lengthOf(const Profile& profile, std::size_t begin, std::size_t end) {
    double length = 0.0;
    for (std::size_t k = begin; k < end; ++k) {
        if (const auto* arc = dynamic_cast<const hz::draft::DraftArc*>(profile[k].get())) {
            length += arc->radius() * arc->sweepAngle();
        } else if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(profile[k].get())) {
            length += (line->end() - line->start()).length();
        }
    }
    return length;
}

/// @p profile is one closed loop (ProfileValidator), and extruded exactly by @p width it is a
/// valid exact solid of @p area times @p width, its bends' faces cylinders of @p radii.
void expectExtrudesExactly(const Profile& profile, double area, double width,
                           std::vector<double> radii) {
    const auto loop = hz::model::ProfileValidator::validate(profile);
    EXPECT_TRUE(loop.isClosed) << loop.errorMessage;
    EXPECT_EQ(loop.orderedEdges.size(), profile.size());
    const hz::draft::SketchPlane plane;
    std::string why;
    const auto solid =
        hz::model::exact::extrude(profile, plane, plane.normal(), width, "flange", &why);
    ASSERT_NE(solid, nullptr) << why;
    EXPECT_TRUE(solid->isValid()) << solid->validationReport();
    const auto issues = hz::topo::validateExact(*solid, hz::topo::exactTolerance(*solid));
    EXPECT_TRUE(issues.empty()) << issues.size() << " issues, the first: "
                                << (issues.empty() ? "" : issues.front().detail);
    std::vector<double> found;
    for (const auto& face : solid->faces()) {
        if (const auto* c = dynamic_cast<const hz::geo::Cylinder*>(face.exactSurface.get())) {
            found.push_back(c->radius());
        }
    }
    std::sort(found.begin(), found.end());
    std::sort(radii.begin(), radii.end());
    ASSERT_EQ(found.size(), radii.size());
    for (std::size_t k = 0; k < radii.size(); ++k) EXPECT_NEAR(found[k], radii[k], 1e-12);
    const auto props = MassPropertiesCalculator::compute(*solid);
    ASSERT_TRUE(props.valid) << props.problem;
    EXPECT_NEAR(props.volume, area * width, 1e-9 * area * width);
}

}  // namespace

TEST(SheetMetalSolidTest, AFlatStripIsARectangle) {
    SheetMetalStrip strip;
    strip.segments = {25.0};
    const auto profile = SheetMetalSolid::profile(strip, params());
    // Counter-clockwise: bottom forward, top back.
    expectOutline(profile, {{0, 0}, {25, 0}, {25, 1}, {0, 1}}, {});
    expectExtrudesExactly(profile, 25.0, 4.0, {});
}

TEST(SheetMetalSolidTest, TheNeutralAxisLiesBetweenTheBoundariesLengths) {
    SheetMetalStrip strip;
    strip.segments = {30.0, 20.0};
    strip.bendAngles = {kPi / 2.0};
    const SheetMetalParams p = params();

    const auto profile = SheetMetalSolid::profile(strip, p);
    ASSERT_EQ(profile.size(), 8u);
    const double bottom = lengthOf(profile, 0, 3);
    const double top = lengthOf(profile, 4, 7);

    // Folded up a quarter turn, the bottom is the bend's outside.
    EXPECT_NEAR(bottom, 50.0 + 3.0 * kPi / 2.0, 1e-12);
    EXPECT_NEAR(top, 50.0 + 2.0 * kPi / 2.0, 1e-12);
    const double developed = hz::model::developedLength(strip, p);
    EXPECT_GT(bottom, developed);
    EXPECT_LT(top, developed);

    // And the flat pattern is exactly developedLength x width.
    const auto flat = SheetMetalSolid::flatPattern(strip, p, 10.0);
    ASSERT_EQ(flat.size(), 4u);
    EXPECT_NEAR(flat[1].x, developed, 1e-12);
    EXPECT_NEAR(flat[2].y, 10.0, 1e-12);
}

TEST(SheetMetalSolidTest, AUChannelIsMadeExactly) {
    SheetMetalStrip strip;
    strip.segments = {20.0, 30.0, 20.0};
    strip.bendAngles = {kPi / 2.0, kPi / 2.0};
    const double area = 1.0 * 70.0 + 2.0 * (kPi / 2.0) * 1.0 * 2.5;
    expectExtrudesExactly(SheetMetalSolid::profile(strip, params()), area, 8.0,
                          {2.0, 2.0, 3.0, 3.0});
}

TEST(SheetMetalSolidTest, InvalidInputsAreRejected) {
    SheetMetalStrip strip;
    strip.segments = {30.0, 20.0};
    strip.bendAngles = {kPi / 2.0};
    const SheetMetalParams good = params();

    SheetMetalParams bad = good;
    bad.thickness = 0.0;
    EXPECT_TRUE(SheetMetalSolid::profile(strip, bad).empty());

    SheetMetalStrip mismatched = strip;
    mismatched.bendAngles.push_back(0.3);
    EXPECT_TRUE(SheetMetalSolid::profile(mismatched, good).empty());

    SheetMetalStrip overfold = strip;
    overfold.bendAngles = {kPi};  // 180-degree hems need their own feature
    EXPECT_TRUE(SheetMetalSolid::profile(overfold, good).empty());

    // A bend with zero inside radius has no arc inside: refused for the fold.
    SheetMetalParams sharp = good;
    sharp.bendRadius = 0.0;
    EXPECT_TRUE(SheetMetalSolid::profile(strip, sharp).empty());
    // But a zero-radius *flat* strip (no bends) is still fine.
    SheetMetalStrip flat;
    flat.segments = {20.0};
    EXPECT_EQ(SheetMetalSolid::profile(flat, sharp).size(), 4u);

    SheetMetalStrip zeroSegment = strip;
    zeroSegment.segments = {30.0, 0.0};
    EXPECT_TRUE(SheetMetalSolid::profile(zeroSegment, good).empty());

    EXPECT_TRUE(SheetMetalSolid::flatPattern(strip, good, -1.0).empty());
}

TEST(SheetMetalSolidTest, FlatPatternCountsNegativeBendAllowance) {
    // A downward bend develops the same flat length as an upward one of equal
    // magnitude; the blank must not come out short by dropping its allowance.
    SheetMetalStrip up;
    up.segments = {30.0, 20.0};
    up.bendAngles = {kPi / 2.0};
    SheetMetalStrip down;
    down.segments = {30.0, 20.0};
    down.bendAngles = {-kPi / 2.0};
    const SheetMetalParams p = params();

    const auto upFlat = SheetMetalSolid::flatPattern(up, p, 10.0);
    const auto downFlat = SheetMetalSolid::flatPattern(down, p, 10.0);
    ASSERT_EQ(upFlat.size(), 4u);
    ASSERT_EQ(downFlat.size(), 4u);
    EXPECT_NEAR(downFlat[1].x, upFlat[1].x, 1e-12);
    // And strictly longer than the bare flats (allowance actually included).
    EXPECT_GT(downFlat[1].x, 50.0);
}

// Each bend is one arc on each boundary, the inside one of the bend radius, the outside one of the
// radius and the thickness, about one centre; round the outline in order: the bottom walked
// forward, the far end, the top walked back and the near end.
TEST(SheetMetalSolidTest, ProfileIsTheFlatsAndEachBendsTwoArcs) {
    SheetMetalStrip strip;
    strip.segments = {30.0, 20.0};
    strip.bendAngles = {kPi / 2.0};
    const SheetMetalParams p = params();  // r = 2, t = 1

    const auto profile = SheetMetalSolid::profile(strip, p);
    expectOutline(profile, {{0, 0}, {30, 0}, {33, 3}, {33, 23}, {32, 23}, {32, 3}, {30, 1}, {0, 1}},
                  {1, 5});
    ASSERT_EQ(profile.size(), 8u);
    const auto* outside = dynamic_cast<const hz::draft::DraftArc*>(profile[1].get());
    const auto* inside = dynamic_cast<const hz::draft::DraftArc*>(profile[5].get());
    ASSERT_NE(outside, nullptr);
    ASSERT_NE(inside, nullptr);
    // Bent up, toward the top: the bottom is its outside.
    EXPECT_NEAR(outside->radius(), 3.0, 1e-12);
    EXPECT_NEAR(inside->radius(), 2.0, 1e-12);
    EXPECT_LT((outside->center() - Vec2(30.0, 3.0)).length(), 1e-12);
    EXPECT_LT((inside->center() - Vec2(30.0, 3.0)).length(), 1e-12);
    EXPECT_NEAR(outside->sweepAngle(), kPi / 2.0, 1e-12);
    EXPECT_NEAR(inside->sweepAngle(), kPi / 2.0, 1e-12);
    // The flats and the ring between the arcs, exactly.
    expectExtrudesExactly(profile, 50.0 + (kPi / 4.0) * (9.0 - 4.0), 10.0, {2.0, 3.0});
}

// Bent down, the bottom is the bend's inside; a joint of no angle is no bend, its two flats two
// lines in line; and bends both ways in one strip, a Z.
TEST(SheetMetalSolidTest, ProfileBentDownAndNotBent) {
    const SheetMetalParams p = params();  // r = 2, t = 1
    {
        SCOPED_TRACE("bent down");
        SheetMetalStrip strip;
        strip.segments = {30.0, 20.0};
        strip.bendAngles = {-kPi / 2.0};
        const auto profile = SheetMetalSolid::profile(strip, p);
        expectOutline(profile,
                      {{0, 0}, {30, 0}, {32, -2}, {32, -22}, {33, -22}, {33, -2}, {30, 1}, {0, 1}},
                      {1, 5});
        ASSERT_EQ(profile.size(), 8u);
        const auto* bottom = dynamic_cast<const hz::draft::DraftArc*>(profile[1].get());
        const auto* top = dynamic_cast<const hz::draft::DraftArc*>(profile[5].get());
        ASSERT_NE(bottom, nullptr);
        ASSERT_NE(top, nullptr);
        EXPECT_NEAR(bottom->radius(), 2.0, 1e-12);
        EXPECT_NEAR(top->radius(), 3.0, 1e-12);
        EXPECT_LT((bottom->center() - Vec2(30.0, -2.0)).length(), 1e-12);
        expectExtrudesExactly(profile, 50.0 + (kPi / 4.0) * (9.0 - 4.0), 10.0, {2.0, 3.0});
    }
    {
        SCOPED_TRACE("not bent");
        SheetMetalStrip strip;
        strip.segments = {10.0, 15.0};
        strip.bendAngles = {0.0};
        const auto profile = SheetMetalSolid::profile(strip, p);
        expectOutline(profile, {{0, 0}, {10, 0}, {25, 0}, {25, 1}, {10, 1}, {0, 1}}, {});
        expectExtrudesExactly(profile, 25.0, 5.0, {});
    }
    {
        SCOPED_TRACE("a Z, at 60 degrees each way");
        SheetMetalStrip strip;
        strip.segments = {20.0, 15.0, 25.0};
        strip.bendAngles = {kPi / 3.0, -kPi / 3.0};
        const auto profile = SheetMetalSolid::profile(strip, p);
        // The bottom runs up the slope from its first bend, whose outside it is, to its second,
        // whose inside it is; the top is the thickness off it, square to the way it runs.
        const Vec2 along(0.5, std::sqrt(3.0) / 2.0);
        const Vec2 across(-along.y, along.x);
        const Vec2 up(0, 1);
        const Vec2 a = Vec2(20, 3) - across * 3.0;
        const Vec2 b = a + along * 15.0;
        const Vec2 c = b - across * 2.0 + up * 2.0;
        const Vec2 d = c + Vec2(25, 0);
        expectOutline(
            profile,
            {{0, 0}, {20, 0}, a, b, c, d, d + up, c + up, b + across, a + across, {20, 1}, {0, 1}},
            {1, 3, 7, 9});
        expectExtrudesExactly(profile, 60.0 + 2.0 * (kPi / 6.0) * (9.0 - 4.0), 10.0,
                              {2.0, 2.0, 3.0, 3.0});
    }
}

// What cannot be folded has no profile.
TEST(SheetMetalSolidTest, ProfileOfWhatCannotBeFoldedIsEmpty) {
    SheetMetalStrip strip;
    strip.segments = {30.0, 20.0};
    strip.bendAngles = {kPi / 2.0};
    SheetMetalParams sharp = params();
    sharp.bendRadius = 0.0;
    EXPECT_TRUE(SheetMetalSolid::profile(strip, sharp).empty());
    SheetMetalStrip overfold = strip;
    overfold.bendAngles = {kPi};
    EXPECT_TRUE(SheetMetalSolid::profile(overfold, params()).empty());
    SheetMetalStrip mismatched = strip;
    mismatched.bendAngles.push_back(0.3);
    EXPECT_TRUE(SheetMetalSolid::profile(mismatched, params()).empty());
}
