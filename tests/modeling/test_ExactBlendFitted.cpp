// Fillets and chamfers along edges there is no closed form for (stage 6): rods that cross at every
// angle against a quadrature of the test's own, edges that end at a face and that go on into
// others, and parts whose faces are B-splines against the same parts without.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendRandom.h"
#include "ExactBlendResults.h"
#include "ExactBlendWalls.h"
#include "ExactBooleanResults.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Quaternion.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/Pattern.h"

namespace {

using namespace hz::blend_cases;
using hz::boolean_cases::measure;
using hz::math::Mat4;

const Vec3 kUp(0, 0, 1);

/// How much @p blend of @p size takes off along @p edge, or adds.
double sliverRound(const EdgeRoundRod& edge, Blend blend, double size) {
    return blend == Blend::Fillet ? edge.rounded(size) : edge.bevelled(size);
}

BlendResult blended(const hz::topo::Solid& part, const Vec3& on, Blend blend, double size) {
    return blend == Blend::Fillet ? rounded(part, {{on, size}}) : bevelled(part, {on}, size, size);
}

/// A rod out of another, or drilled into it: from a place on its axis at @p tilt radians to it.
struct Crossing {
    double tall = 8, rod = 5, tilt = kPi / 2;
    bool joined = true;

    Vec3 way() const { return {std::sin(tilt), 0, std::cos(tilt)}; }

    SolidPtr part() const {
        const double far = 4 * tall / std::sin(tilt);
        return one(upright("tall", circle({0, 0}, tall), -far, 2 * far),
                   rodAlong("rod", {}, way(), rod, far),
                   joined ? BooleanType::Union : BooleanType::Subtract);
    }
    EdgeRoundRod edge() const {
        return {Wall::rod({}, way(), rod),
                Wall::rod({}, kUp, tall),
                {1, joined ? 1.0 : -1.0},
                tall / std::sin(tilt),
                rod > 0.9 * tall ? 512 : 128};
    }
};

// ---- Rods that cross

class ExactBlendCrossingOf : public ::testing::TestWithParam<int> {};

/// Of every proportion, size and place in space. One that is not made says why.
TEST_P(ExactBlendCrossingOf, IsTheSectionAllAlong) {
    Random random(static_cast<unsigned>(GetParam()) + 1);
    int made = 0;
    for (int i = 0; i < 6; ++i) {
        SCOPED_TRACE(i);
        Crossing across;
        across.rod = across.tall * random.between(0.1, 0.97);
        across.tilt = random.between(35, 90) * kPi / 180;
        across.joined = i % 2 == 0;
        const Blend blend = i % 3 == 0 ? Blend::Chamfer : Blend::Fillet;
        const double size = across.rod * std::pow(10.0, random.between(-2, -0.4));
        const SolidPtr part = across.part();

        const double scale = std::pow(10.0, random.between(-2, 2));
        const Vec3 to = random.way();
        const double away = random.between(0, 50) * scale;
        const Vec3 axis = random.way();
        const double by = random.between(0, 6);
        const Mat4 placed = Mat4::translation(to * away) *
                            Mat4::rotation(hz::math::Quaternion::fromAxisAngle(axis, by)) *
                            Mat4::scale(scale);
        std::string why;
        const SolidPtr there = hz::model::Pattern::transformed(*part, placed, &why);
        ASSERT_NE(there, nullptr) << why;
        ASSERT_EQ(why, "");
        // A fitted edge is off by more where the part is larger, so it is chosen by its name.
        const auto edge = edgeAt(*part, across.edge().even(10, 0)).topoId;
        BlendResult result =
            blend == Blend::Fillet
                ? hz::model::exact::fillet(*there, {{edge, size * scale}}, "round")
                : hz::model::exact::chamfer(*there, {edge}, size * scale, size * scale, "bevel");
        if (result.outcome != BooleanOutcome::Made) {
            EXPECT_GT(mostOf(result.reason), 0.0) << result.reason;
            continue;
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        ++made;
        EXPECT_EQ(after->faceCount(), part->faceCount() + 1);
        const double sliver = sliverRound(across.edge(), blend, size) * (across.joined ? 1 : -1);
        const double before = measure(*part).volume;
        EXPECT_NEAR(measure(*after).volume / (scale * scale * scale), before + sliver,
                    1e-9 * before);
    }
    EXPECT_GE(made, 5);
}

INSTANTIATE_TEST_SUITE_P(Random, ExactBlendCrossingOf, ::testing::Range(0, 4),
                         [](const auto& given) { return std::to_string(given.param); });

/// Rods as wide as one another: their edges run to the two places where the faces touch, and no
/// ball rolls through those.
TEST(ExactBlendCrossing, OfEqualRodsIsRefused) {
    for (const double tilt : {90.0, 60.0}) {
        for (const bool joined : {true, false}) {
            SCOPED_TRACE(testing::Message() << tilt << ' ' << joined);
            const Crossing across{5, 5, tilt * kPi / 180, joined};
            const SolidPtr part = across.part();
            for (const hz::topo::Edge& edge : part->edges()) {
                if (!edge.alive || edge.exactCurve->kind() != hz::geo::CurveKind::Ellipse) continue;
                const std::string round =
                    expectRefused(hz::model::exact::fillet(*part, {{edge.topoId, 0.5}}, "round"));
                EXPECT_NE(round.find("its faces meet smoothly at a place of it"), std::string::npos)
                    << round;
                const std::string bevel = expectRefused(
                    hz::model::exact::chamfer(*part, {edge.topoId}, 0.5, 0.5, "bevel"));
                EXPECT_NE(bevel.find("its faces meet smoothly at a place of it"), std::string::npos)
                    << bevel;
            }
        }
    }
}

/// What it can be at most is made, and a little more is not.
TEST(ExactBlendCrossing, SaysWhatItCanBeAtMost) {
    const Crossing across{8, 5, kPi / 2, false};
    const SolidPtr part = across.part();
    const Vec3 on = across.edge().even(10, 0);
    for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
        const std::string why = expectRefused(blended(*part, on, blend, 7));
        const double most = mostOf(why);
        ASSERT_GT(most, 1.0) << why;
        const SolidPtr after = expectOne(blended(*part, on, blend, most));
        ASSERT_NE(after, nullptr);
        EXPECT_NEAR(measure(*part).volume - measure(*after).volume,
                    sliverRound(across.edge(), blend, most), 1e-9 * measure(*part).volume);
        expectRefused(blended(*part, on, blend, 1.01 * most));
    }
}

// ---- Where one ends, and goes on

/// Half of such a part, cut in the middle: the blend ends on the cut, and is half as much.
TEST(ExactBlendFitted, EndsOnAFace) {
    for (const bool joined : {true, false}) {
        const Crossing across{8, 5, kPi / 3, joined};
        const SolidPtr half =
            one(across.part(), upright("knife", rectangle({-99, 0}, {99, 99}), -99, 198),
                BooleanType::Subtract);
        const EdgeRoundRod edge = across.edge();
        Vec3 on = edge.even(10, 0);
        if (on.y > 0) on.y = -on.y;
        for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
            SCOPED_TRACE(testing::Message() << joined << ' ' << static_cast<int>(blend));
            const SolidPtr after = expectOne(blended(*half, on, blend, 0.75));
            ASSERT_NE(after, nullptr);
            EXPECT_EQ(after->faceCount(), half->faceCount() + 1);
            const double before = measure(*half).volume;
            EXPECT_NEAR(measure(*after).volume - before,
                        0.5 * sliverRound(edge, blend, 0.75) * (joined ? 1 : -1), 1e-9 * before);
        }
    }
}

/// A hole drilled where a slot's flat side goes over into its round end: half its rim is a circle
/// on the flat, the other half goes on from that round the end, in one piece or parted where the
/// hole's seam comes to it.
TEST(ExactBlendFitted, GoesOnFromOneThatIsNot) {
    const EdgeRoundRod round{
        Wall::rod({12, 0, 3}, Vec3::UnitY, 1.5), Wall::rod({12, 0, 0}, kUp, 4), {1, -1}, 4};
    for (const double turn : {-kPi / 2, 0.0, 1.0}) {
        std::string why;
        const SolidPtr drill =
            madeOr(hz::model::Extrude::exact(
                       circle({0, 0}, 1.5),
                       {{12, 0, 3}, Vec3::UnitY, Vec3(std::cos(turn), 0, std::sin(turn))},
                       Vec3::UnitY, 9, "drill", &why),
                   "drill", why);
        const SolidPtr part = one(hz::blend_cases::detail::slot(), drill, BooleanType::Subtract);
        const std::size_t rim = turn < 0 ? 2 : 3;  // its edges
        const double before = measure(*part).volume;
        for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
            for (const double size : {0.1, 0.5}) {
                SCOPED_TRACE(testing::Message()
                             << turn << ' ' << static_cast<int>(blend) << ' ' << size);
                const Vec3 on(12 - 1.5 * std::cos(0.3), 4, 3 + 1.5 * std::sin(0.3));
                BlendResult result = blended(*part, on, blend, size);
                EXPECT_EQ(result.followed.size(), rim - 1);
                const SolidPtr after = expectOne(std::move(result));
                ASSERT_NE(after, nullptr);
                EXPECT_EQ(after->faceCount(), part->faceCount() + rim);
                const Sliver flat = sliverOf(blend, size);
                const double taken =
                    kPi * (1.5 * flat.area + flat.moment) + 0.5 * sliverRound(round, blend, size);
                EXPECT_NEAR(before - measure(*after).volume, taken, 1e-9 * before);
            }
        }
    }
}

// ---- With nothing but B-splines for faces

class ExactBlendOfSplines : public ::testing::TestWithParam<std::string> {};

/// Each as it is made of the part whose faces are planes, cylinders, cones and balls.
TEST_P(ExactBlendOfSplines, AreAsOfTheFacesTheyAre) {
    const BlendCase flat = named(GetParam());
    const SolidPtr part = asSplines(flat.part());
    for (const hz::topo::Face& face : part->faces()) {
        ASSERT_EQ(face.exactSurface->kind(), hz::geo::SurfaceKind::Nurbs);
    }
    const SolidPtr after = expectOne(flat.made(*part));
    ASSERT_NE(after, nullptr);
    EXPECT_NEAR(measure(*after).volume, flat.after, 2e-9 * flat.after);
    EXPECT_EQ(after->faceCount(), flat.faces);
}

INSTANTIATE_TEST_SUITE_P(Catalogue, ExactBlendOfSplines,
                         ::testing::Values("PyramidEdgeFillet", "PyramidEdgeChamfer",
                                           "PyramidTipFillet", "NotchThreeInsideFillet",
                                           "EllInsideChamfer", "FrustumRimFillet",
                                           "ShaftShoulderChamfer", "HoleFloorFillet",
                                           "CutBallRimChamfer", "TwoBallsNeckFillet",
                                           "FlatRodEdgeFillet", "TwoRodsBetweenChamfer",
                                           "EdgeIntoPostFillet", "EllCornerFillet",
                                           "RimOverAFilletFillet", "BothEdgesOfAChamferFillet",
                                           "HoleThroughAFilletChamfer", "StepThroughAFilletFillet"),
                         [](const auto& given) { return given.param; });

}  // namespace
