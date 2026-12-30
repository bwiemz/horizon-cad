#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "../Solids.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Quaternion.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/InterferenceChecker.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using namespace hz::model;
using hz::math::Mat4;
using hz::math::Vec3;

namespace {

/// An exact cylinder of radius 2 and height 4 about +z whose side the read point cannot mesh (a
/// half-edge of it has no pcurve to lay it out by), and that side's name in @p side.
std::unique_ptr<hz::topo::Solid> unmeshableCylinder(std::string& side) {
    auto cylinder =
        hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0, 4.0);
    for (auto& face : cylinder->faces()) {
        if (face.topoId.tag().find("side") == std::string::npos) continue;
        face.outerLoop->halfEdge->pcurve = nullptr;
        side = face.topoId.tag();
    }
    return cylinder;
}

}  // namespace

// ---------------------------------------------------------------------------
// Pairwise interference
// ---------------------------------------------------------------------------

TEST(InterferenceCheckerTest, OverlappingBoxesInterfere) {
    auto a = hz::test::makeBox(4, 4, 4);  // [0,4]^3
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(2, 2, 2));  // [2,6]^3 — overlaps a in [2,4]^3
    EXPECT_TRUE(InterferenceChecker::solidsInterfere(*a, *b));
}

TEST(InterferenceCheckerTest, SeparatedBoxesDoNotInterfere) {
    auto a = hz::test::makeBox(4, 4, 4);  // [0,4]^3
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(10, 0, 0));  // [10,14] in x — no overlap
    EXPECT_FALSE(InterferenceChecker::solidsInterfere(*a, *b));
}

TEST(InterferenceCheckerTest, PerpendicularBarsLiftedApartDoNotInterfere) {
    // Two thin bars that would cross when viewed down Z, but one is lifted above
    // the other so the geometry never touches.
    auto a = hz::test::makeBox(10, 1, 1);     // long in X, z in [0,1]
    auto b = hz::test::makeBox(1, 10, 1);     // long in Y
    b = hz::test::moved(*b, Vec3(4, -4, 5));  // lifted to z in [5,6]
    EXPECT_FALSE(InterferenceChecker::solidsInterfere(*a, *b));
}

TEST(InterferenceCheckerTest, InterlockingBarsInterfere) {
    // Same two bars, now sharing the same Z slab and crossing in XY: an edge of
    // each pierces a face of the other — a true interference with no vertex of
    // one inside the other.
    auto a = hz::test::makeBox(10, 1, 1);     // [0,10]x[0,1]x[0,1]
    auto b = hz::test::makeBox(1, 10, 1);     // [0,1]x[0,10]x[0,1]
    b = hz::test::moved(*b, Vec3(4, -4, 0));  // crosses a around x~4, same z
    EXPECT_TRUE(InterferenceChecker::solidsInterfere(*a, *b));
}

TEST(InterferenceCheckerTest, ContainedBoxInterferes) {
    auto big = hz::test::makeBox(10, 10, 10);  // [0,10]^3
    auto small = hz::test::makeBox(2, 2, 2);
    small = hz::test::moved(*small, Vec3(4, 4, 4));  // [4,6]^3 fully inside big
    EXPECT_TRUE(InterferenceChecker::solidsInterfere(*big, *small));
    EXPECT_TRUE(InterferenceChecker::solidsInterfere(*small, *big));  // symmetric
}

// ---------------------------------------------------------------------------
// Multi-body broad + narrow phase
// ---------------------------------------------------------------------------

TEST(InterferenceCheckerTest, CheckFindsOnlyRealPairs) {
    auto a = hz::test::makeBox(4, 4, 4);  // [0,4]^3
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(2, 2, 2));  // overlaps a
    auto c = hz::test::makeBox(4, 4, 4);
    c = hz::test::moved(*c, Vec3(100, 100, 100));  // far away

    std::vector<const hz::topo::Solid*> solids = {a.get(), b.get(), c.get()};
    auto pairs = InterferenceChecker::check(solids);

    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_EQ(pairs[0].indexA, 0u);
    EXPECT_EQ(pairs[0].indexB, 1u);
    EXPECT_TRUE(pairs[0].overlapBounds.isValid());
    // Overlap region is [2,4]^3.
    EXPECT_NEAR(pairs[0].overlapBounds.min().x, 2.0, 1e-6);
    EXPECT_NEAR(pairs[0].overlapBounds.max().x, 4.0, 1e-6);
}

// Cancelling an interference check stops it before the next pair. The check
// on a worker ran to its end whatever Cancel said.
TEST(InterferenceCheckerTest, ACancelledCheckStopsBeforeTheNextPair) {
    auto a = hz::test::makeBox(4, 4, 4);
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(2, 2, 2));
    const std::vector<const hz::topo::Solid*> solids = {a.get(), b.get()};
    std::atomic<bool> cancelled{true};
    EXPECT_TRUE(InterferenceChecker::check(solids, &cancelled).empty());
    cancelled = false;
    EXPECT_EQ(InterferenceChecker::check(solids, &cancelled).size(), 1u);
}

TEST(InterferenceCheckerTest, EmptyAndSingleInputs) {
    EXPECT_TRUE(InterferenceChecker::check({}).empty());
    auto a = hz::test::makeBox(1, 1, 1);
    std::vector<const hz::topo::Solid*> one = {a.get()};
    EXPECT_TRUE(InterferenceChecker::check(one).empty());
}

TEST(InterferenceCheckerTest, NullSolidsIgnored) {
    auto a = hz::test::makeBox(4, 4, 4);
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(2, 2, 2));
    std::vector<const hz::topo::Solid*> solids = {a.get(), nullptr, b.get()};
    auto pairs = InterferenceChecker::check(solids);
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_EQ(pairs[0].indexA, 0u);
    EXPECT_EQ(pairs[0].indexB, 2u);
}

TEST(InterferenceCheckerTest, SolidBoundsFitBox) {
    auto box = hz::test::makeBox(3, 5, 7);
    auto b = InterferenceChecker::solidBounds(*box);
    ASSERT_TRUE(b.isValid());
    EXPECT_NEAR(b.min().x, 0.0, 1e-9);
    EXPECT_NEAR(b.max().x, 3.0, 1e-9);
    EXPECT_NEAR(b.max().y, 5.0, 1e-9);
    EXPECT_NEAR(b.max().z, 7.0, 1e-9);
}

// ---------------------------------------------------------------------------
// Interference volume (Phase 96): how much two solids share, not just whether.
// ---------------------------------------------------------------------------

TEST(InterferenceCheckerTest, ReportsTheSharedVolume) {
    auto a = hz::test::makeBox(4, 4, 4);
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(2, 2, 2));  // shares [2,4]^3
    auto pairs = InterferenceChecker::check({a.get(), b.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_TRUE(pairs[0].volumeResolved);
    EXPECT_NEAR(pairs[0].volume, 8.0, 1e-9);
}

TEST(InterferenceCheckerTest, ContainedSolidSharesAllOfItself) {
    auto big = hz::test::makeBox(10, 10, 10);
    auto small = hz::test::makeBox(2, 3, 4);
    small = hz::test::moved(*small, Vec3(1, 1, 1));
    auto pairs = InterferenceChecker::check({big.get(), small.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_NEAR(pairs[0].volume, 24.0, 1e-9);
}

TEST(InterferenceCheckerTest, PinThroughAPlateSharesItsCrossSection) {
    auto plate = hz::test::makeBox(20, 20, 2);
    auto pin = hz::test::makeCylinder(1.5, 10);
    pin = hz::test::moved(*pin, Vec3(10, 10, -4));
    auto pairs = InterferenceChecker::check({plate.get(), pin.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_NEAR(pairs[0].volume, std::numbers::pi * 1.5 * 1.5 * 2.0, 1e-9);
}

TEST(InterferenceCheckerTest, FaceContactIsNotInterference) {
    auto a = hz::test::makeBox(4, 4, 4);
    auto b = hz::test::makeBox(4, 4, 4);
    b = hz::test::moved(*b, Vec3(4, 0, 0));
    EXPECT_TRUE(InterferenceChecker::check({a.get(), b.get()}).empty());
}

// Interference in parts of any size and anywhere (Phase 142 review): the
// check took its tolerances as absolute, where Booleans take them from the
// parts, and called an overlap under 1e-9 touching, which is all of an
// overlap in parts a ten-thousandth of these. Touching is still not
// interfering, small, far out, or both.
TEST(InterferenceCheckerTest, InterferenceIsFoundAtAnyScaleAndPlace) {
    const auto box = hz::test::makeBox(4, 4, 4);
    for (const double by : {1e-4, 1.0}) {
        for (const Vec3& at : {Vec3(0, 0, 0), Vec3(1e6, -2e6, 1.5e6)}) {
            const auto put = [&](const Vec3& corner) {
                return Pattern::transformed(
                    *box, Mat4::translation(at) * Mat4::scale(by) * Mat4::translation(corner));
            };
            const auto a = put({0, 0, 0});
            const auto overlapping = put({2, 2, 2});
            const auto touching = put({4, 0, 0});
            EXPECT_TRUE(InterferenceChecker::solidsInterfere(*a, *overlapping))
                << "scale " << by << ", at x " << at.x;
            EXPECT_FALSE(InterferenceChecker::solidsInterfere(*a, *touching))
                << "scale " << by << ", at x " << at.x;
        }
    }
}

// -- Exact operands whose faces cannot be meshed (stage 2) --------------------

// A Boolean of an operand with a half-edge that has no course on its face fails with why, naming
// the face; it does not throw.
TEST(InterferenceCheckerTest, ABooleanOfABrokenOperandFailsWithWhy) {
    std::string side;
    const auto cylinder = unmeshableCylinder(side);
    ASSERT_FALSE(side.empty());
    const auto box = hz::test::makeBox(2, 2, 2);
    std::string reason;
    std::unique_ptr<hz::topo::Solid> result;
    EXPECT_NO_THROW(result = hz::test::combined(*cylinder, *box, BooleanType::Subtract, &reason));
    EXPECT_EQ(result, nullptr);
    EXPECT_EQ(reason.rfind("face " + side + ": ", 0), 0u) << reason;
}

// An interference check of such an operand does not throw: the pair is reported, to be looked
// at, not passed as clear, with why it could not be worked out.
TEST(InterferenceCheckerTest, AnExactFaceThatCannotBeMeshedIsReportedWithWhy) {
    std::string side;
    const auto cylinder = unmeshableCylinder(side);
    // The broad phase boxes a solid by its vertices: the cylinder's two lie on its seam, x = 2,
    // y = 0, at z = 0 and 4. The box straddles that line.
    auto box = hz::test::makeBox(2, 2, 2);
    box = hz::test::moved(*box, Vec3(1, -1, 1));
    const std::vector<const hz::topo::Solid*> solids = {cylinder.get(), box.get()};
    std::vector<InterferencePair> pairs;
    EXPECT_NO_THROW(pairs = InterferenceChecker::check(solids));
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_FALSE(pairs[0].volumeResolved);
    EXPECT_EQ(pairs[0].problem.rfind("face " + side + ": ", 0), 0u) << pairs[0].problem;
    std::string why;
    EXPECT_TRUE(InterferenceChecker::solidsInterfere(*cylinder, *box, &why));
    EXPECT_EQ(why, pairs[0].problem);
}

// -- Exact solids (stage 5): on their true faces ------------------------------

namespace {

constexpr double kPi = std::numbers::pi;

std::unique_ptr<hz::topo::Solid> rod(const Vec3& base, const Vec3& along, double radius,
                                     double height) {
    return exact::makeCylinder(hz::geo::Frame::fromAxis(base, along), radius, height);
}

/// A plate 20 x 20 x 2 with a hole of radius 3 through its middle.
std::unique_ptr<hz::topo::Solid> drilledPlate() {
    const auto plate = exact::makeBlock({-10, -10, 0}, {10, 10, 2});
    const auto drill = rod({0, 0, -1}, {0, 0, 1}, 3.0, 4.0);
    auto cut = exact::combine(*plate, *drill, BooleanType::Subtract);
    return cut.bodies.size() == 1 ? std::move(cut.bodies.front()) : nullptr;
}

}  // namespace

// Two rods of radii 3 and 5 that cross at right angles share what the closed form says, to 1e-9
// (their facets shared 1.3% less).
TEST(InterferenceCheckerTest, SharedVolumeIsExact) {
    const auto a = rod({-10, 0, 0}, {1, 0, 0}, 3.0, 20.0);
    const auto b = rod({0, 0, -10}, {0, 0, 1}, 5.0, 20.0);
    const auto pairs = InterferenceChecker::check({a.get(), b.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_TRUE(pairs[0].volumeResolved);
    EXPECT_EQ(pairs[0].problem, "");
    EXPECT_NEAR(pairs[0].volume, 269.370327528061, 1e-9 * 269.370327528061);
    // Around what they share: the thinner rod, as far as the thicker one goes.
    EXPECT_NEAR(pairs[0].overlapBounds.max().x, 5.0, 1e-6);
    EXPECT_NEAR(pairs[0].overlapBounds.max().y, 3.0, 1e-6);
    EXPECT_NEAR(pairs[0].overlapBounds.min().z, -3.0, 1e-6);
}

// A pin as large as its hole, turned any way in it, only touches it. One a thousandth of a
// millimetre larger shares the ring it is larger by; one as much smaller is clear.
TEST(InterferenceCheckerTest, APinInItsHoleDoesNotInterfere) {
    const auto plate = drilledPlate();
    ASSERT_NE(plate, nullptr);
    for (const double turn : {0.0, 0.3, 1.234}) {
        SCOPED_TRACE(turn);
        const auto turned = [turn](double radius) {
            return Pattern::transformed(
                *rod({0, 0, -4}, {0, 0, 1}, radius, 10.0),
                Mat4::rotation(hz::math::Quaternion::fromAxisAngle({0, 0, 1}, turn)));
        };
        const auto same = turned(3.0);
        EXPECT_TRUE(InterferenceChecker::check({plate.get(), same.get()}).empty());
        std::string why;
        EXPECT_FALSE(InterferenceChecker::solidsInterfere(*plate, *same, &why)) << why;
        const auto smaller = turned(3.0 - 1e-3);
        EXPECT_TRUE(InterferenceChecker::check({plate.get(), smaller.get()}).empty());

        const auto larger = turned(3.0 + 1e-3);
        const auto pairs = InterferenceChecker::check({plate.get(), larger.get()});
        ASSERT_EQ(pairs.size(), 1u);
        const double ring = kPi * (3.001 * 3.001 - 9.0) * 2.0;
        EXPECT_NEAR(pairs[0].volume, ring, 1e-7 * ring);
    }
}

// The bulge of a curved face is in a solid's box, which its few vertices leave out: a ball beside
// a rod's round side, away from its seam, was passed as clear unlooked at.
TEST(InterferenceCheckerTest, ARoundSideAwayFromItsSeamIsNotPassedOver) {
    const auto tall = rod({0, 0, 0}, {0, 0, 1}, 5.0, 20.0);
    const auto box = InterferenceChecker::solidBounds(*tall);
    EXPECT_NEAR(box.min().x, -5.0, 1e-9);
    EXPECT_NEAR(box.max().y, 5.0, 1e-9);
    const auto ball = exact::makeSphere(hz::geo::Frame::fromAxis({-5.5, 0, 10}, {0, 0, 1}), 1.0);
    const auto pairs = InterferenceChecker::check({tall.get(), ball.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_TRUE(pairs[0].volumeResolved) << pairs[0].problem;
    EXPECT_GT(pairs[0].volume, 0.0);
}

// A part of several bodies that touch one another (a new body flush with the last) is checked body
// by body; and two parts of one owner are not checked against each other.
TEST(InterferenceCheckerTest, BodiesThatTouchAndPartsOfOneOwner) {
    const auto left = exact::makeBlock({0, 0, 0}, {4, 4, 4});
    const auto right = exact::makeBlock({4, 0, 0}, {8, 4, 4});
    const auto both = exact::gather(std::vector<const hz::topo::Solid*>{left.get(), right.get()});
    const auto bar = exact::makeBlock({2, 1, 1}, {6, 2, 2});
    const auto pairs = InterferenceChecker::check({both.get(), bar.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_TRUE(pairs[0].volumeResolved) << pairs[0].problem;
    EXPECT_NEAR(pairs[0].volume, 4.0, 1e-9);

    const std::vector<const hz::topo::Solid*> solids = {left.get(), right.get(), bar.get()};
    EXPECT_EQ(InterferenceChecker::check(solids).size(), 2u);
    EXPECT_EQ(InterferenceChecker::check(solids, {1, 1, 2}).size(), 2u);
    const auto ofOne = InterferenceChecker::check(solids, {1, 2, 1});
    ASSERT_EQ(ofOne.size(), 1u);
    EXPECT_EQ(ofOne[0].indexA, 1u);
    EXPECT_EQ(ofOne[0].indexB, 2u);
}

// What the exact Boolean refuses is reported with its reason, not passed as clear; and a cancelled
// check says nothing of it.
TEST(InterferenceCheckerTest, ARefusedPairIsReportedWithWhy) {
    std::string side;
    const auto cylinder = unmeshableCylinder(side);
    ASSERT_FALSE(side.empty());
    const auto block = exact::makeBlock({1, -1, 1}, {3, 1, 3});
    const auto pairs = InterferenceChecker::check({cylinder.get(), block.get()});
    ASSERT_EQ(pairs.size(), 1u);
    EXPECT_FALSE(pairs[0].volumeResolved);
    EXPECT_EQ(pairs[0].volume, 0.0);
    EXPECT_NE(pairs[0].problem.find(side), std::string::npos) << pairs[0].problem;
}

// A part in facets against exact ones is taken for the flat-faced part that it is, and they for
// what they are: what they share is what the closed form says.
TEST(InterferenceCheckerTest, APartInFacetsIsCheckedAsItsFlatFacesAre) {
    const auto plate = hz::test::makeBox(60, 60, 10);
    ASSERT_NE(plate, nullptr);
    const auto ball = exact::makeSphere(hz::geo::Frame::fromAxis(Vec3(30, 30, 14), {0, 0, 1}), 6.0);
    const auto ring =
        exact::makeTorus(hz::geo::Frame::fromAxis(Vec3(30, 30, 11), {0, 0, 1}), 20.0, 3.0);
    // What of each is below the plate's top: a cap 2 deep; of the tube, its part 2 deep.
    const double cap = kPi * 4.0 * (6.0 - 2.0 / 3.0);
    const double chord = 9.0 * std::acos(1.0 / 3.0) - std::sqrt(8.0);
    const auto pairs = InterferenceChecker::check({plate.get(), ball.get(), ring.get()});
    ASSERT_EQ(pairs.size(), 2u);
    for (const auto& pair : pairs) {
        EXPECT_EQ(pair.problem, "");
        EXPECT_TRUE(pair.volumeResolved);
        const double want = pair.indexB == 1u ? cap : chord * 2.0 * kPi * 20.0;
        EXPECT_NEAR(pair.volume, want, 1e-9 * want) << pair.indexB;
    }
}
