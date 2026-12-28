// Exact sweeps: the catalogue (ExactSweepCases.h), where the path starts, what the faces are
// called, what is refused, and what comes after one.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactSweepCases.h"
#include "ExactSweepRandom.h"
#include "exactblend/Folds.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/Pattern.h"

using namespace hz::swept_cases;
using hz::boolean_cases::measure;
using hz::boolean_cases::namesOf;
using hz::model::SweepPath;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
namespace topo = hz::topo;
namespace geo = hz::geo;

namespace {

using SolidPtr = std::unique_ptr<topo::Solid>;

SolidPtr swept(const Entities& profile, const hz::draft::SketchPlane& plane,
               const SweepPath& path) {
    std::string why;
    SolidPtr made = hz::model::exact::sweep(profile, plane, path, "sweep", &why);
    EXPECT_TRUE(made) << why;
    EXPECT_EQ(why, "");
    return made;
}

/// Expects @p solid to be sound: exact all over, each name once.
void expectSound(SolidPtr solid) {
    BooleanResult result;
    result.outcome = BooleanOutcome::Made;
    result.bodies.push_back(std::move(solid));
    hz::boolean_cases::expectSound(result, 1);
}

/// The kinds of the faces of @p solid but its ends.
Faces sidesOf(const topo::Solid& solid) {
    Faces found;
    for (const topo::Face& face : solid.faces()) {
        if (face.topoId.tag().find("/cap_") != std::string::npos) continue;
        switch (face.exactSurface->kind()) {
            case geo::SurfaceKind::Plane:
                ++found.flat;
                break;
            case geo::SurfaceKind::Cylinder:
                ++found.cylinders;
                break;
            case geo::SurfaceKind::Cone:
                ++found.cones;
                break;
            case geo::SurfaceKind::Torus:
                ++found.rings;
                break;
            default:
                ++found.splines;
        }
    }
    return found;
}

/// How far @p point is from the nearest face of @p solid, its ends aside.
double fromSides(const topo::Solid& solid, const Vec3& point) {
    double least = 1e300;
    for (const topo::Face& face : solid.faces()) {
        if (face.topoId.tag().find("/cap_") != std::string::npos) continue;
        const auto uv = face.exactSurface->invert(point);
        least = std::min(least, face.exactSurface->evaluate(uv.x, uv.y).distanceTo(point));
    }
    return least;
}

/// Expects @p one to be made, and to be what the formulas say; its faces are not looked at, nor
/// its area where @p hasCurvedEnds.
void expectSwept(const SweepCase& one, double size, bool hasCurvedEnds = false) {
    SCOPED_TRACE(one.name);
    SolidPtr made = swept(one.profile(), one.plane, one.path());
    if (!made) return;
    const auto measured = measure(*made);
    EXPECT_NEAR(measured.volume / one.volume(), 1.0, 1e-9);
    if (!hasCurvedEnds) {
        EXPECT_NEAR(measured.area / one.area(), 1.0, 1e-9);
    }
    // Each place of the profile is where it is carried to.
    const Walk::Pose start = one.walk.start();
    const Vec3 at = one.walk.world(start, {0, 0});
    const Vec3 left = one.walk.world(start, {1, 0}) - at;
    for (const auto& entity : one.profile()) {
        Vec2 on;
        if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(entity.get())) {
            on = line->start() * 0.4 + line->end() * 0.6;
        } else if (const auto* arc = dynamic_cast<const hz::draft::DraftArc*>(entity.get())) {
            const double middle = arc->startAngle() + 0.5 * arc->sweepAngle();
            on = arc->center() + Vec2(std::cos(middle), std::sin(middle)) * arc->radius();
        } else if (const auto* c = dynamic_cast<const hz::draft::DraftCircle*>(entity.get())) {
            on = c->center() + Vec2(0.6, -0.8) * c->radius();
        }
        const Vec3 to = one.plane.localToWorld(on) - at;
        const Vec2 seen(to.dot(left), to.dot(one.walk.plane.normal()));
        Walk::Pose pose = start;
        for (const Step& step : one.walk.steps) {
            for (const double part : {0.3, 0.5, 0.7}) {
                if (step.isSpot()) continue;
                const Vec3 place = one.walk.world(Walk::after(pose, step, part), seen);
                EXPECT_LT(fromSides(*made, place), 1e-9 * 40 * size);
            }
            pose = Walk::after(pose, step);
        }
    }
    expectSound(std::move(made));
}

class ExactSweepAt : public testing::TestWithParam<double> {};

TEST_P(ExactSweepAt, IsWhatItsPathAndProfileSay) {
    const double size = GetParam();
    for (const SweepCase& one : directSweeps(size)) {
        expectSwept(one, size);
        const SolidPtr made = swept(one.profile(), one.plane, one.path());
        if (made) {
            EXPECT_EQ(sidesOf(*made), one.faces) << one.name;
        }
    }
}

TEST_P(ExactSweepAt, TurnsACornerAtACurve) {
    const double size = GetParam();
    for (const SweepCase& one : bentSweeps(size)) {
        const bool isSlanted =
            std::abs(one.plane.normal().dot(one.walk.along(one.walk.start()))) < 1.0 - 1e-12;
        expectSwept(one, size, isSlanted);
    }
}

INSTANTIATE_TEST_SUITE_P(Sizes, ExactSweepAt, testing::Values(1.0, 1e-3, 1e5));

// ---- Where it starts, and how it is drawn

/// A path of the curves of @p walk, each drawn as it is.
SweepPath pathOf(const Walk& walk) {
    return {walk.drawn(), walk.plane};
}

std::string refusalOf(const Entities& profile, const hz::draft::SketchPlane& plane,
                      const SweepPath& path) {
    std::string why;
    EXPECT_FALSE(hz::model::exact::sweep(profile, plane, path, "sweep", &why));
    return why;
}

const std::vector<Vec2> kBar{{-3, -2}, {3, -2}, {3, 2}, {-3, 2}};

TEST(ExactSweepTest, TheOrderAndTheWayThePathIsDrawnDoNotMatter) {
    const Walk walk = onFloor({go(20), bend(15, 1.0), go(10), corner(-0.7), go(12)});
    const SolidPtr one = swept(outline(kBar), across(), pathOf(walk));
    ASSERT_TRUE(one);
    SweepPath other = pathOf(walk);
    std::rotate(other.curves.begin(), other.curves.begin() + 2, other.curves.end());
    for (auto& curve : other.curves) {
        if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(curve.get())) {
            const auto id = line->id();
            curve = std::make_shared<hz::draft::DraftLine>(line->end(), line->start());
            curve->setId(id);
        }
    }
    const SolidPtr same = swept(outline(kBar), across(), other);
    ASSERT_TRUE(same);
    EXPECT_NEAR(measure(*same).volume, measure(*one).volume, 1e-9 * measure(*one).volume);
    EXPECT_EQ(namesOf(*same).faces, namesOf(*one).faces);
}

TEST(ExactSweepTest, WhatIsSweptStartsAtTheProfile) {
    const SweepCase whole{"whole", {outline(kBar)}, false, across(), onFloor({go(30)}), {}};
    // One that starts 4 short of the profile's plane goes back to it.
    Walk late = onFloor({go(26)});
    late.from = {4, 0};
    // One that starts 9 before it is followed from there on: so also by an arc.
    Walk early = onFloor({go(39)});
    early.from = {-9, 0};
    for (const Walk& walk : {late, early}) {
        const SolidPtr made = swept(outline(kBar), across(), pathOf(walk));
        ASSERT_TRUE(made);
        EXPECT_NEAR(measure(*made).volume, whole.volume(), 1e-9 * whole.volume());
        EXPECT_EQ(sidesOf(*made).flat, 4U);
    }
    Walk round = onFloor({bend(30, 1.5)});
    round.from = {30 * std::sin(-0.5), 30 - 30 * std::cos(-0.5)};
    round.heading = -0.5;
    const SweepCase rest{"rest", {outline(kBar)}, false, across(), onFloor({bend(30, 1.0)}), {}};
    const SolidPtr made = swept(outline(kBar), across(), pathOf(round));
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume, rest.volume(), 1e-9 * rest.volume());
    // The end that is nearer to the profile is the start, however it is drawn.
    SweepPath turned = pathOf(late);
    turned.curves = {std::make_shared<hz::draft::DraftLine>(Vec2(30, 0), Vec2(4, 0))};
    const SolidPtr same = swept(outline(kBar), across(), turned);
    ASSERT_TRUE(same);
    EXPECT_NEAR(measure(*same).volume, whole.volume(), 1e-9 * whole.volume());
}

TEST(ExactSweepTest, AProfileInTheMiddleOfAFrameGoesAllTheWayRound) {
    // The path is closed, and its first corner is 7 behind the profile.
    Walk walk = onFloor({go(30), corner(kPi / 2), go(20), corner(kPi / 2), go(30), corner(kPi / 2),
                         go(20), corner(kPi / 2)},
                        true);
    walk.from = {-7, 0};
    SolidPtr made = swept(outline(kBar), across(), pathOf(walk));
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume, 100.0 * 24.0, 1e-7);
    EXPECT_EQ(made->faceCount(), 10U);
    expectSound(std::move(made));
}

TEST(ExactSweepTest, FarFromTheOriginItIsTheSame) {
    const Vec3 far{3e5, -2e5, 1e5};
    std::vector<SweepCase> all = directSweeps();
    for (SweepCase& each : bentSweeps()) all.push_back(std::move(each));
    for (const SweepCase& each : all) {
        SCOPED_TRACE(each.name);
        const auto moved = [&](const hz::draft::SketchPlane& plane) {
            return hz::draft::SketchPlane(plane.origin() + far, plane.normal(), plane.xAxis());
        };
        SweepPath path = each.path();
        path.plane = moved(path.plane);
        SolidPtr made = swept(each.profile(), moved(each.plane), path);
        if (!made) continue;
        EXPECT_NEAR(measure(*made).volume / each.volume(), 1.0, 1e-8);
        expectSound(std::move(made));
    }
}

/// Corners at a curve that are nearly smooth, and slanted ends that are nearly square, by so many
/// powers of ten: from what rounding makes, over what is still straight to the curve's own bend, to
/// a plain corner.
class ExactSweepNearly : public testing::TestWithParam<double> {};

TEST_P(ExactSweepNearly, ASmoothCornerIsClosed) {
    const std::vector<std::pair<std::string, Entities>> profiles{
        {"a bar", outline(kBar)},
        {"a rod", circle({0, 0}, 3)},
        {"a rod beside it", circle({4, 0}, 2)},
        {"a rounded bar", rounded(6, 4, 1)},
        // One with corners a few tolerances to either side of the path.
        {"a kite", outline({{-3, -2}, {2e-3, -2}, {3, 1}, {2e-5, 2}, {-1e-4, 2.3}})}};
    for (const double power : {-9.0, -6.25, -5.5, -4.75, -3.25, -2.75, -1.5}) {
        for (const auto& [what, profile] : profiles) {
            for (const double sign : {1.0, -1.0}) {
                const double turn = sign * std::pow(10.0, power);
                std::vector<SweepCase> cases;
                const auto add = [&](std::vector<Step> steps, double slant) {
                    cases.push_back({what + " by 1e" + std::to_string(power),
                                     {profile},
                                     false,
                                     across(slant),
                                     onFloor(std::move(steps)),
                                     {}});
                };
                add({go(20), corner(turn), bend(30, GetParam())}, 0.0);
                add({bend(30, 0.7), corner(turn), bend(25, 0.8 * GetParam())}, 0.0);
                add({bend(30, 0.7 * GetParam())}, turn);
                for (const SweepCase& one : cases) {
                    SCOPED_TRACE(one.name + ", " + std::to_string(one.walk.steps.size()));
                    SolidPtr made = swept(one.profile(), one.plane, one.path());
                    if (!made) continue;
                    EXPECT_NEAR(measure(*made).volume / one.volume(), 1.0, 1e-7);
                    expectSound(std::move(made));
                }
            }
        }
    }
}

INSTANTIATE_TEST_SUITE_P(BothWays, ExactSweepNearly, testing::Values(1.0, -1.0));

// ---- What its faces are called

std::vector<std::string> facesOf(const topo::Solid& solid) {
    return hz::boolean_cases::sorted(namesOf(solid).faces);
}

TEST(ExactSweepTest, ASideIsNamedForTheTwoCurvesItIsMadeBy) {
    // The bar's upper and lower sides stay in their planes; the others are one face to a leg.
    const SolidPtr made = swept(outline(kBar), across(), pathOf(onFloor({go(20), bend(15, 1.0)})));
    ASSERT_TRUE(made);
    EXPECT_EQ(facesOf(*made),
              (std::vector<std::string>{"sweep/cap_bottom", "sweep/cap_top",
                                        "sweep/swept:e1/along:e101", "sweep/swept:e2/along:e101",
                                        "sweep/swept:e2/along:e102", "sweep/swept:e3/along:e101",
                                        "sweep/swept:e4/along:e101", "sweep/swept:e4/along:e102"}));
}

TEST(ExactSweepTest, WhatGoesOnStraightPastACornerHasItsOwnFace) {
    const SolidPtr made =
        swept(outline(kBar), across(), pathOf(onFloor({go(20), corner(0.6), bend(30, -1.0)})));
    ASSERT_TRUE(made);
    const auto names = facesOf(*made);
    // The side outside the corner, to the right of the path, goes on along the arc's own way.
    const auto isAfter = [](const std::string& name) {
        return name.find("/along:e102/before") != std::string::npos;
    };
    EXPECT_EQ(std::count_if(names.begin(), names.end(), isAfter), 1) << names.size();
    EXPECT_EQ(names.size(), 9U);
}

TEST(ExactSweepTest, HolesAndOtherOutlinesAreNamedAsAnExtrusionsAre) {
    Entities profile = outline(kBar);
    for (const auto& each : circle({0, 0}, 1, 11)) profile.push_back(each);
    for (const auto& each : circle({9, 0}, 1, 21)) profile.push_back(each);
    const SolidPtr made = swept(profile, across(), pathOf(onFloor({go(20)})));
    ASSERT_TRUE(made);
    const auto names = facesOf(*made);
    const auto has = [&](const std::string& name) {
        return std::count(names.begin(), names.end(), name) == 1;
    };
    EXPECT_TRUE(has("sweep~hole0/swept:e11/along:e101"));
    EXPECT_TRUE(has("sweep~region1/swept:e21/along:e101"));
    EXPECT_TRUE(has("sweep~region1/cap_top"));
    EXPECT_EQ(names.size(), 10U);
}

// ---- What is refused

TEST(ExactSweepTest, ATurnThatIsTooTightSaysHowFarTheProfileReaches) {
    EXPECT_EQ(refusalOf(outline(kBar), across(), pathOf(onFloor({go(10), bend(2.5, 1.0)}))),
              "the path turns too tightly at (11.1986, 0.306044): its radius there is 2.5, and the "
              "profile reaches 3 to the inside of the turn");
    // One that is as tight but bends the other way goes round what is left of the profile.
    const Entities beside = outline({{0.5, -2}, {6, -2}, {6, 2}, {0.5, 2}});
    EXPECT_FALSE(refusalOf(beside, across(), pathOf(onFloor({go(10), bend(4, -1.0)}))).empty());
    EXPECT_TRUE(swept(beside, across(), pathOf(onFloor({go(10), bend(4, 1.0)}))));
}

TEST(ExactSweepTest, SaysWhatIsWrongWithThePath) {
    const auto why = [](std::vector<Step> steps) {
        return refusalOf(outline(kBar), across(), pathOf(onFloor(std::move(steps))));
    };
    EXPECT_EQ(why({go(20), corner(1.5), go(3), corner(1.5), go(20)}),
              "the sweep folds over itself: the path's line from (20, 0) to (20.2122, 2.99248) is "
              "too short for the profile to turn at its ends");
    EXPECT_EQ(why({go(20), corner(kPi), go(10)}).rfind("the path doubles back on itself at ", 0),
              0U)
        << why({go(20), corner(kPi), go(10)});
    EXPECT_EQ(why({corner(kPi / 2), go(20)}),
              "the path starts along the profile's plane, so it sweeps no volume");
    const std::string sharp = why({bend(20, 0.05), corner(1.2), go(20)});
    EXPECT_EQ(sharp.rfind("the path turns too sharply at ", 0), 0U) << sharp;
    EXPECT_EQ(refusalOf(outline(kBar), across(), {{}, onFloor({}).plane}),
              "the path has no length");
}

TEST(ExactSweepTest, OneThatRunsIntoItselfIsRefused) {
    // Three sides of a square and back through the first.
    const std::string why =
        refusalOf(outline(kBar), across(),
                  pathOf(onFloor({go(40), corner(kPi / 2), go(20), corner(kPi / 2), go(20),
                                  corner(kPi / 2), go(40)})));
    EXPECT_EQ(why.rfind("the sweep runs into itself: ", 0), 0U) << why;
    EXPECT_NE(why.find("/along:e101"), std::string::npos) << why;
}

TEST(ExactSweepTest, AProfileThatIsNotClosedIsRefused) {
    Entities open = outline(kBar);
    open.pop_back();
    EXPECT_FALSE(refusalOf(open, across(), pathOf(onFloor({go(20)}))).empty());
}

// ---- What comes after one

/// Each of the catalogue with a corner taken off, or with a hole across it.
class ExactSweepCut : public testing::TestWithParam<const char*> {};

TEST_P(ExactSweepCut, AddsUp) {
    const SolidPtr tool =
        GetParam() == std::string("ACorner")
            ? hz::boolean_cases::block({7.31, 0.37, -7.3}, {12.7, 9.1, 1.3})
            : hz::boolean_cases::rod({9.3, -30, 0.3}, {10.1, 30, -0.2}, 0.7, {0, 0, 1});
    std::map<std::string, int> refused;
    int made = 0, asked = 0;
    std::vector<SweepCase> all = directSweeps();
    for (SweepCase& each : bentSweeps()) all.push_back(std::move(each));
    for (const SweepCase& each : all) {
        SCOPED_TRACE(each.name);
        const SolidPtr part = swept(each.profile(), each.plane, each.path());
        if (!part) continue;
        asked += 3;
        made += hz::boolean_cases::expectAddsUp(*part, *tool, refused);
    }
    // It has nothing in common with one or two of them.
    EXPECT_GE(made, asked - 2);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " times: " << why;
}

INSTANTIATE_TEST_SUITE_P(Tools, ExactSweepCut, testing::Values("ACorner", "AHole"),
                         [](const auto& tool) { return std::string(tool.param); });

TEST(ExactSweepTest, CopiesAndMirrorImagesAreAsLarge) {
    std::vector<SweepCase> all = directSweeps();
    for (SweepCase& each : bentSweeps()) all.push_back(std::move(each));
    for (const SweepCase& each : all) {
        SCOPED_TRACE(each.name);
        const SolidPtr part = swept(each.profile(), each.plane, each.path());
        if (!part) continue;
        for (const hz::math::Mat4& by :
             {hz::math::Mat4::reflection({1, 2, 3}, {0.36, 0.48, 0.8}),
              hz::math::Mat4::translation({50, -20, 7}) * hz::math::Mat4::rotationZ(0.7)}) {
            std::string why;
            SolidPtr copy = hz::model::Pattern::transformed(*part, by, &why);
            ASSERT_TRUE(copy) << why;
            EXPECT_NEAR(measure(*copy).volume / each.volume(), 1.0, 1e-9);
            expectSound(std::move(copy));
        }
    }
}

// ---- At random

class ExactSweepAtRandom : public testing::TestWithParam<unsigned> {};

TEST_P(ExactSweepAtRandom, IsRefusedOrRight) {
    constexpr unsigned kSeeds = 50;
    int refused = 0;
    for (unsigned seed = GetParam() * kSeeds; seed < (GetParam() + 1) * kSeeds; ++seed) {
        const SweepCase one = randomSweep(seed);
        SCOPED_TRACE(one.name);
        std::string why;
        SolidPtr made =
            hz::model::exact::sweep(one.profile(), one.plane, one.path(), "sweep", &why);
        if (!made) {
            ++refused;
            EXPECT_TRUE(why.find("the sweep runs into itself: ") == 0 ||
                        why.find("the sweep folds over itself: ") == 0 ||
                        why.find("the path turns too ") == 0)
                << why;
            continue;
        }
        // The edges inside a corner are fitted: of a thin and long sweep, that shows.
        EXPECT_NEAR(measure(*made).volume / one.volume(), 1.0, 1e-8);
        // Nor is any of its faces thought to fold over.
        for (const topo::Face& face : made->faces()) {
            const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
            if (on == nullptr) continue;
            EXPECT_TRUE(hz::model::exact::isClearOfItself(*on, 1e-5)) << face.topoId.tag();
        }
        expectSound(std::move(made));
    }
    EXPECT_LE(refused, 5);
}

INSTANTIATE_TEST_SUITE_P(Fifty, ExactSweepAtRandom, testing::Values(0U, 11U, 13U));

}  // namespace
