// Fillets and chamfers along edges there is no closed form for (stage 6): rods that cross at every
// angle against a quadrature of the test's own, edges that end at a face and that go on into
// others, and parts whose faces are B-splines against the same parts without.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendRandom.h"
#include "ExactBlendResults.h"
#include "ExactBlendWalls.h"
#include "ExactBooleanResults.h"
#include "SplineSolids.h"
#include "exactboolean/Work.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Quaternion.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Naming.h"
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
            EXPECT_GT(fittingOf(result.reason), 0.0) << result.reason;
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

/// Blended first and moved after, by so much that a place there has fewer digits than the round is
/// closed to: it is as closed there, and back again.
TEST(ExactBlendCrossing, IsAsSoundWhereItIsMoved) {
    for (const double rod : {0.6, 1.4, 2.2, 3.0, 5.0, 7.0}) {
        for (const double tilt : {90.0, 71.0, 50.0}) {
            SCOPED_TRACE(rod);
            SCOPED_TRACE(tilt);
            Crossing across;
            across.rod = rod;
            across.tilt = tilt * kPi / 180;
            const SolidPtr made = expectOne(
                blended(*across.part(), across.edge().even(10, 0), Blend::Fillet, 0.1 * rod));
            ASSERT_NE(made, nullptr);
            const double volume = measure(*made).volume;
            const Vec3 away = Vec3(0.61, -0.43, 0.27) * 1e5;
            std::string why;
            const SolidPtr there =
                hz::model::Pattern::transformed(*made, Mat4::translation(away), &why);
            ASSERT_NE(there, nullptr) << why;
            const SolidPtr back =
                hz::model::Pattern::transformed(*there, Mat4::translation(away * -1.0), &why);
            ASSERT_NE(back, nullptr) << why;
            for (const auto* moved : {there.get(), back.get()}) {
                for (const auto& issue :
                     hz::topo::validateExact(*moved, hz::topo::exactTolerance(*moved))) {
                    ADD_FAILURE() << issue.detail;
                }
                EXPECT_NEAR(measure(*moved).volume, volume, 1e-7 * volume);
            }
        }
    }
}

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

/// What would fit is made, and a little more is not.
TEST(ExactBlendCrossing, SaysWhatWouldFit) {
    const Crossing across{8, 5, kPi / 2, false};
    const SolidPtr part = across.part();
    const Vec3 on = across.edge().even(10, 0);
    for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
        const std::string why = expectRefused(blended(*part, on, blend, 7));
        const double most = fittingOf(why);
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
            madeOr(hz::model::exact::extrude(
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

// ---- Walls that wave

/// A wall as a B-spline, and the rim of the flat top over it.
struct Waved {
    SolidPtr part;
    double length = 0.0;  ///< of the rim
    double turns = 0.0;   ///< how far it turns to the left, seen from above, in all
    Vec3 on;              ///< a place of it

    /// What a blend takes off along it: its section, all along where the middle of that runs.
    double taken(Blend blend, double size) const {
        const Sliver sliver = sliverOf(blend, size);
        return sliver.area * length - sliver.moment * turns;
    }
};

Waved waved(std::unique_ptr<hz::topo::Solid> part, const hz::geo::NurbsCurve& base, double height,
            double turns) {
    hz::model::nameEdgesLogically(*part);
    const double middle = 0.5 * (base.tMin() + base.tMax());
    Waved out{std::move(part), 0.0, turns, base.evaluate(middle) + Vec3(0, 0, height)};
    const int steps = 40000;  // Simpson's rule
    const double step = (base.tMax() - base.tMin()) / steps;
    for (int i = 0; i <= steps; ++i) {
        const double weight = i == 0 || i == steps ? 1.0 : i % 2 == 1 ? 4.0 : 2.0;
        out.length += weight * step / 3 * base.derivatives(base.tMin() + i * step).d1.length();
    }
    return out;
}

/// A box @p length long but for one side, which is straight at both its ends and has @p control
/// points, each off by @p off(k).
template <typename Off>
Waved wavedBox(double length, int control, const Off& off) {
    std::vector<Vec2> points;
    points.reserve(static_cast<std::size_t>(control));
    const double spans = control - 3;
    for (int k = 0; k < control; ++k) {
        // The mean of three knots, so that a line is run along evenly.
        double mean = 0.0;
        for (const int i : {k - 2, k - 1, k}) mean += std::clamp(double(i), 0.0, spans) / 3;
        points.emplace_back(length * mean / spans, off(k));
    }
    const auto side = hz::spline_solids::openCubic(points, 0);
    const auto line = [](const Vec3& from, const Vec3& to) {
        return hz::spline_solids::Side{
            std::make_shared<hz::geo::LineCurve>(from, (to - from).normalized()), 0.0,
            from.distanceTo(to)};
    };
    const Vec3 a(0, 0, 0);
    const Vec3 b(length, 0, 0);
    const Vec3 c(length, 20, 0);
    const Vec3 d(0, 20, 0);
    auto part = hz::spline_solids::prismOver(
        {{side, side->tMin(), side->tMax()}, line(b, c), line(c, d), line(d, a)}, 10, "wall");
    return waved(std::move(part), *side, 10, 0);
}

void expectTaken(const Waved& wall, Blend blend, double size) {
    const SolidPtr after = expectOne(blended(*wall.part, wall.on, blend, size));
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(after->faceCount(), wall.part->faceCount() + 1);
    const double before = measure(*wall.part).volume;
    EXPECT_NEAR(before - measure(*after).volume, wall.taken(blend, size), 1e-9 * before);
}

/// A ball that goes all round within, its centre nearer the middle than where the edge bends about:
/// the planes square to the edge go back there as they go on along it.
TEST(ExactBlendFitted, ABallPastWhereItsEdgeBendsAbout) {
    for (const double lean : {15.0, 45.0, 60.0}) {
        const Vec3 way(std::sin(lean * kPi / 180), 0, std::cos(lean * kPi / 180));
        const SolidPtr part = one(upright("rod", circle({0, 0}, 5), -30, 60),
                                  rodAlong("knife", {}, way, 80, 120), BooleanType::Subtract);
        const EdgeRoundRod edge{Wall::rod({}, kUp, 5), Wall::plane({}, way), {-1, -1}, 0, 512};
        const double before = measure(*part).volume;
        for (const double radius : {2.5, 4.0, 4.9}) {
            SCOPED_TRACE(testing::Message() << lean << ' ' << radius);
            const SolidPtr after = expectOne(rounded(*part, {{Vec3(0, 5, 0), radius}}));
            ASSERT_NE(after, nullptr);
            EXPECT_NEAR(before - measure(*after).volume, edge.rounded(radius), 2e-9 * before);
        }
    }
}

/// A knob of 20 with lobes round it: where a step along it is too long to say what is between, it
/// is halved.
TEST(ExactBlendFitted, RoundAKnobOfManyLobes) {
    for (const int lobes : {5, 13, 19, 22}) {
        std::vector<Vec2> control;
        for (int i = 0; i < 6 * lobes; ++i) {
            const double at = 2 * kPi * i / (6 * lobes);
            const double far = 20 + std::cos(2 * kPi * i / 6);
            control.emplace_back(far * std::cos(at), far * std::sin(at));
        }
        const auto ring = hz::spline_solids::closedCubic(control, 0);
        const Waved knob =
            waved(hz::spline_solids::smoothPrism(control, 0, 10, "knob"), *ring, 10, 2 * kPi);
        for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
            SCOPED_TRACE(testing::Message() << lobes << ' ' << static_cast<int>(blend));
            expectTaken(knob, blend, 0.25);
        }
    }
}

/// A bump on a wall that is flat else, between any few places of it that are looked at.
TEST(ExactBlendFitted, ABumpOnAFlatWall) {
    for (const double high : {0.05, -0.05, 1e-3, -1e-3}) {
        for (const int at : {27, 41, 64}) {
            const Waved wall = wavedBox(40, 100, [&](int k) { return k == at ? -high : 0.0; });
            for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
                SCOPED_TRACE(testing::Message()
                             << high << ' ' << at << ' ' << static_cast<int>(blend));
                expectTaken(wall, blend, 0.5);
            }
        }
    }
}

/// Sixty-four waves: where the blend and the wall meet is found without looking all over both.
TEST(ExactBlendFitted, AWallOfManyWaves) {
    const Waved wall = wavedBox(40, 8 * 64 + 1, [](int k) {
        return k < 8 || k > 8 * 63 ? 0.0 : 0.02 * std::sin(kPi * k / 4);
    });
    for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
        SCOPED_TRACE(static_cast<int>(blend));
        expectTaken(wall, blend, 0.1);
    }
    // One that is too large where it waves names one that is not.
    EXPECT_GT(fittingOf(expectRefused(blended(*wall.part, wall.on, Blend::Fillet, 3))), 0.1);
}

/// The first size that is looked for, before the whole blend is tried again, counts too: along
/// twice as many waves that alone took twice the work that a refusal is worth, and more with each
/// wave.
TEST(ExactBlendFitted, ARefusalOnAWallOfManyMoreWaves) {
    using hz::model::exact::workSoFar;
    const Waved wall = wavedBox(40, 8 * 128 + 1, [](int k) {
        return k < 8 || k > 8 * 127 ? 0.0 : 0.02 * std::sin(kPi * k / 4);
    });
    const std::size_t before = workSoFar();
    EXPECT_FALSE(expectRefused(blended(*wall.part, wall.on, Blend::Fillet, 3)).empty());
    EXPECT_LT(workSoFar() - before, 45'000'000u);
}

/// As small as a part can be, with its walls as B-splines.
TEST(ExactBlendFitted, OfSmallParts) {
    for (const char* name : {"OvalRimFillet", "OvalFootChamfer", "RodsAt90Chamfer"}) {
        const BlendCase large = named(name);
        const SolidPtr part = large.part();
        const auto edge = large.edges(*part).front();
        for (const double scale : {1e-3, 3e-5}) {
            SCOPED_TRACE(testing::Message() << name << ' ' << scale);
            std::string why;
            const SolidPtr small = hz::model::Pattern::transformed(*part, Mat4::scale(scale), &why);
            ASSERT_NE(small, nullptr) << why;
            const double size = large.size * scale;
            const SolidPtr after =
                expectOne(large.blend == Blend::Fillet
                              ? hz::model::exact::fillet(*small, {{edge, size}}, "round")
                              : hz::model::exact::chamfer(*small, {edge}, size, size, "bevel"));
            ASSERT_NE(after, nullptr);
            EXPECT_NEAR(measure(*after).volume / (scale * scale * scale), large.after,
                        2e-9 * large.after);
        }
    }
}

// ---- With nothing but B-splines for faces

/// A face that is narrower than half of what lies on it: it goes on past its ends as far as that.
TEST(ExactBlendFitted, WiderThanAFaceThatIsASpline) {
    const SolidPtr bar = alongY("bar", {{0, 0}, {10, 0}, {8.268, 1}, {0, 1}}, 5);
    const Vec3 tip(9.134, 0, 0.5);
    const double before = measure(*bar).volume;
    const double taken = before - measure(*expectOne(rounded(*bar, {{tip, 0.9}}))).volume;
    const SolidPtr after = expectOne(rounded(*asSplines(bar), {{tip, 0.9}}));
    ASSERT_NE(after, nullptr);
    EXPECT_NEAR(before - measure(*after).volume, taken, 1e-9 * before);
}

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
