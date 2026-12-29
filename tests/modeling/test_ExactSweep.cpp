// Exact sweeps: the catalogue (ExactSweepCases.h), where the path starts, what the faces are
// called, what is refused, and what comes after one.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactSweepCases.h"
#include "ExactSweepRandom.h"
#include "exactblend/Crossing.h"
#include "exactblend/Folds.h"
#include "exactboolean/Operand.h"
#include "exactswept/Border.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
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

/// Whether the profile of @p one is on a plane that is not square to its path.
bool isSlanted(const SweepCase& one) {
    return std::abs(one.plane.normal().dot(one.walk.along(one.walk.start()))) < 1.0 - 1e-12;
}

/// How near to its formula what is made is: its volume and its area for each part of them, and a
/// place of it for the size that the shape is drawn at.
struct Near {
    double measure = 1e-9, place = 4e-8;
};
/// What goes along a spline is fitted, to a twentieth of the tolerance.
constexpr Near kFitted{1e-8, 1e-6};

/// Expects @p one to be made, and to be what the formulas say; its faces are not looked at, nor
/// its area where @p hasCurvedEnds.
void expectSwept(const SweepCase& one, double size, bool hasCurvedEnds = false, Near near = {}) {
    SCOPED_TRACE(one.name);
    SolidPtr made = swept(one.profile(), one.plane, one.path());
    if (!made) return;
    const auto measured = measure(*made);
    EXPECT_NEAR(measured.volume / one.volume(), 1.0, near.measure);
    if (!hasCurvedEnds) {
        EXPECT_NEAR(measured.area / one.area(), 1.0, near.measure);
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
                EXPECT_LT(fromSides(*made, place), near.place * size);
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
        expectSwept(one, size, isSlanted(one));
    }
}

TEST_P(ExactSweepAt, FollowsASpline) {
    const double size = GetParam();
    for (const SweepCase& one : splineSweeps(size)) {
        expectSwept(one, size, isSlanted(one), kFitted);
        if (one.faces == Faces{}) continue;
        const SolidPtr made = swept(one.profile(), one.plane, one.path());
        if (made) {
            EXPECT_EQ(sidesOf(*made), one.faces) << one.name;
        }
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

TEST(ExactSweepTest, APathThatStartsShortOfTheProfileGoesBackToIt) {
    const SweepCase whole{"whole", {outline(kBar)}, false, across(), onFloor({go(30)}), {}};
    Walk late = onFloor({go(26)});
    late.from = {4, 0};
    const SolidPtr made = swept(outline(kBar), across(), pathOf(late));
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume, whole.volume(), 1e-9 * whole.volume());
    EXPECT_EQ(sidesOf(*made).flat, 4U);
    // The end that is nearer to the profile is the start, however it is drawn.
    SweepPath turned = pathOf(late);
    turned.curves = {std::make_shared<hz::draft::DraftLine>(Vec2(30, 0), Vec2(4, 0))};
    const SolidPtr same = swept(outline(kBar), across(), turned);
    ASSERT_TRUE(same);
    EXPECT_NEAR(measure(*same).volume, whole.volume(), 1e-9 * whole.volume());
}

// A path that goes through the profile's plane between its ends is followed from the profile both
// ways: no part of it is left out, whichever end is nearer and whichever way it is drawn. The
// profile may be on a line, an arc, at a corner or off the path, and at a slant to it.
TEST(ExactSweepTest, AProfileInTheMiddleOfItsPathIsSweptBothWays) {
    struct Case {
        const char* name;
        std::vector<Step> steps;
        double before;  // how far behind the profile the path starts, along its first step
    };
    const std::vector<Case> cases{
        {"a line", {go(39)}, 9.0},
        {"a line, most of it behind", {go(39)}, 35.0},
        {"a corner in front", {go(25), corner(0.8), go(20)}, 5.0},
        {"a long way behind, and a corner close in front", {go(45), corner(0.8), go(20)}, 40.0},
        {"a bend and a line in front", {go(20), bend(15, 1.2), go(9)}, 12.0},
    };
    const auto leaning = hz::draft::SketchPlane(Vec3(), Vec3(std::cos(0.3), std::sin(0.3), 0.0),
                                                Vec3(-std::sin(0.3), std::cos(0.3), 0.0));
    for (const Case& one : cases) {
        for (const auto& plane : {across(), leaning}) {
            SCOPED_TRACE(one.name);
            Walk walk = onFloor(one.steps);
            walk.from = {-one.before, 0};
            double length = 0.0;
            const SweepPath path = pathOf(walk);
            const auto run = hz::model::exact::sweepRun(outline(kBar), plane, path);
            ASSERT_TRUE(run);
            EXPECT_NEAR(run->at.x, 0.0, 1e-12);
            EXPECT_NEAR(std::min(run->from.x, run->to.x), -one.before, 1e-12);
            // The profile's middle is on the path, so a corner costs nothing, nor does a slant.
            for (const auto& curve : path.curves) {
                if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(curve.get())) {
                    length += line->start().distanceTo(line->end());
                } else if (const auto* arc =
                               dynamic_cast<const hz::draft::DraftArc*>(curve.get())) {
                    length += arc->radius() * arc->sweepAngle();
                }
            }
            const double area = 24.0 * std::abs(plane.normal().x);
            SweepPath back = path;
            std::reverse(back.curves.begin(), back.curves.end());
            for (const SweepPath& drawn : {path, back}) {
                SolidPtr made = swept(outline(kBar), plane, drawn);
                ASSERT_TRUE(made);
                EXPECT_NEAR(measure(*made).volume, area * length, 1e-9 * area * length);
                expectSound(std::move(made));
            }
        }
    }
    // On an arc: both ways round it.
    Walk round = onFloor({bend(30, 1.5)});
    round.from = {30 * std::sin(-0.5), 30 - 30 * std::cos(-0.5)};
    round.heading = -0.5;
    SolidPtr made = swept(outline(kBar), across(), pathOf(round));
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume, 24.0 * 45.0, 1e-9 * 24.0 * 45.0);
    expectSound(std::move(made));
}

/// A closed path of straight lines through @p corners.
SweepPath ringOf(const std::vector<Vec2>& corners) {
    SweepPath path{outline(corners), onFloor({}).plane};
    for (auto& entity : path.curves) entity->setId(entity->id() + 100);
    return path;
}

// Where the profile is at a corner of its path, or where a line runs smoothly into an arc, which of
// the two it is on is rounding's to say: it is swept all the way whatever that says, and however
// the drawing is turned.
TEST(ExactSweepTest, AProfileAtACornerIsNotLeftToRounding) {
    const Entities bar = outline({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}});
    const double side = 20.0, wide = side * std::sqrt(0.75);
    const std::vector<Vec2> hexagon{
        {0, 0}, {side, 0}, {1.5 * side, wide}, {side, 2 * wide}, {0, 2 * wide}, {-0.5 * side, wide},
    };
    Walk slot = onFloor({go(40), bend(10, kPi), go(40), bend(10, kPi)}, true);
    for (int turn = 0; turn < 12; ++turn) {
        const double by = 0.37 * turn, c = std::cos(by), s = std::sin(by);
        const Vec2 at(12.3 + turn, -45.6);
        std::vector<Vec2> turned;
        for (const Vec2& p : hexagon) {
            turned.push_back(at + Vec2(p.x * c - p.y * s, p.x * s + p.y * c));
        }
        slot.from = at;
        slot.heading = by;
        for (const double off : {0.0, 1e-15, 1e-12, 1e-9, 1e-7}) {
            for (const double way : {1.0, -1.0}) {
                SCOPED_TRACE(testing::Message() << "turned by " << by << ", off by " << way * off);
                const Vec3 to(c, s, 0.0);
                const hz::draft::SketchPlane plane(Vec3(at.x, at.y, 0.0) + to * (way * off), to,
                                                   Vec3(s, -c, 0.0));
                const SolidPtr round = swept(bar, plane, ringOf(turned));
                ASSERT_TRUE(round);
                EXPECT_NEAR(measure(*round).volume, 24.0 * side, 1e-5);
                const SolidPtr smooth = swept(bar, plane, pathOf(slot));
                ASSERT_TRUE(smooth);
                EXPECT_NEAR(measure(*smooth).volume, 4.0 * (80.0 + 20.0 * kPi), 1e-5);
            }
        }
    }
}

// A path that starts a little short of the profile, and comes back through its plane farther on:
// the profile is at the near place however little that is.
TEST(ExactSweepTest, APathThatComesBackThroughThePlaneStartsAtTheNearPlace) {
    const Entities bar = outline({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}});
    for (const double off : {0.0, 9e-7, 1.1e-6, 1e-3, 1.0}) {
        SCOPED_TRACE(off);
        Walk there = onFloor({go(30 - off), bend(10, kPi), go(80)});
        there.from = {off, 0};
        SolidPtr made = swept(bar, across(), pathOf(there));
        ASSERT_TRUE(made);
        EXPECT_NEAR(measure(*made).volume, 4.0 * (110.0 + 10.0 * kPi), 1e-5);
        expectSound(std::move(made));
    }
}

/// How long @p spline is as it is drawn.
double lengthOf(const hz::draft::DraftSpline& spline) {
    const auto by = [&](int segments) {
        const std::vector<Vec2> on = spline.evaluate(segments);
        double sum = 0.0;
        for (std::size_t i = 1; i < on.size(); ++i) sum += on[i].distanceTo(on[i - 1]);
        return sum;
    };
    return (4.0 * by(400) - by(200)) / 3.0;  // each is off by as much as four times the finer one
}

/// The plane square to @p spline where it starts.
hz::draft::SketchPlane startOf(const hz::draft::DraftSpline& spline) {
    const std::vector<Vec2> on = spline.evaluate(1000);
    const Vec2 way = (on[1] - on[0]) * 2.0 - (on[2] - on[0]) * 0.5;
    const auto square = across(std::atan2(way.y, way.x));
    return {Vec3(on[0].x, on[0].y, 0.0), square.normal(), square.xAxis()};
}

SweepPath pathAlong(std::shared_ptr<hz::draft::DraftSpline> spline) {
    spline->setId(101);
    return {{std::move(spline)}, onFloor({}).plane};
}

// A spline is drawn to an end by giving that point three times: it starts there evenly.
TEST(ExactSweepTest, ASplineGoesToAnEndThatIsGivenThreeTimes) {
    const Vec2 first(0, 0), last(40, 3);
    const std::vector<Vec2> between{{10, 0}, {20, 6}, {30, 6}};
    for (const auto& [before, after] : {std::pair(3, 1), std::pair(1, 3), std::pair(3, 3)}) {
        SCOPED_TRACE(testing::Message() << before << " and " << after);
        std::vector<Vec2> points(static_cast<std::size_t>(before), first);
        points.insert(points.end(), between.begin(), between.end());
        points.insert(points.end(), static_cast<std::size_t>(after), last);
        std::vector<double> weights(points.size(), 1.0);
        for (const bool isWeighted : {false, true}) {
            auto spline = std::make_shared<hz::draft::DraftSpline>(points);
            if (isWeighted) {
                weights[static_cast<std::size_t>(before)] = 2.0;
                spline->setWeights(weights);
            }
            const double want = 4.0 * lengthOf(*spline);
            SolidPtr made = swept(outline({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}), startOf(*spline),
                                  pathAlong(spline));
            ASSERT_TRUE(made);
            EXPECT_NEAR(measure(*made).volume / want, 1.0, 1e-5);
            expectSound(std::move(made));
        }
    }
}

// A line between two corners may be shorter than the inside of either takes from it, where the
// other corner turns back.
TEST(ExactSweepTest, AShortJogBesideACurveIsSwept) {
    for (const double jog : {1.0, 1.4, 2.0}) {
        for (const std::vector<Step>& steps :
             {std::vector<Step>{go(20), corner(0.9), go(jog), corner(-0.9), go(20)},
              std::vector<Step>{go(20), corner(0.9), go(jog), corner(-0.9), bend(30, 0.5)},
              std::vector<Step>{bend(30, -0.5), corner(0.9), go(jog), corner(-0.9),
                                bend(30, 0.5)}}) {
            expectSwept({"a jog of " + std::to_string(jog),
                         {outline(kBar)},
                         false,
                         across(),
                         onFloor(steps),
                         {}},
                        1.0);
        }
    }
}

// The curves of a profile may miss each other by as much as a sketch's do, though that is more than
// a small part is exact to.
TEST(ExactSweepTest, ASmallProfileMayHaveHairGaps) {
    for (const double size : {1.0, 0.1, 0.01}) {
        for (const double off : {1e-7, 4e-7, 9e-7}) {
            SCOPED_TRACE(testing::Message() << size << ", off by " << off);
            Entities profile = rounded(6 * size, 4 * size, size);
            auto& arc = static_cast<hz::draft::DraftArc&>(*profile[1]);
            arc.setCenter(arc.center() + Vec2(0, -off));
            for (const Walk& walk : {onFloor({go(20 * size)}), onFloor({bend(20 * size, 1.0)})}) {
                SolidPtr made = swept(profile, across(), pathOf(walk));
                ASSERT_TRUE(made);
                const double want = (20.0 + kPi) * 20.0 * size * size * size;
                EXPECT_NEAR(measure(*made).volume / want, 1.0, 2.0 * off / size);
                expectSound(std::move(made));
            }
        }
    }
}

// A path may wind about for as long as it likes: that it stays clear of itself is told, not given
// up, and which side of its outline is inside.
TEST(ExactSweepTest, ALongSplineIsFollowedToItsEnd) {
    std::vector<Vec2> coil;
    for (int i = 0; i < 12; ++i) {
        const double x = 8.0 * i, up = i % 2 == 0 ? 1.0 : -1.0;
        for (const Vec2& p :
             {Vec2(0, -15), Vec2(0, 0), Vec2(0, 15), Vec2(0.5, 21), Vec2(7.5, 21)}) {
            coil.push_back({x + p.x, 15.0 + up * p.y});
        }
    }
    std::vector<Vec2> spiral;
    for (int i = 0; i <= 80; ++i) {
        const double a = 0.25 * kPi * i;
        spiral.push_back(Vec2(std::cos(a), std::sin(a)) * (10.0 + 0.5 * i));
    }
    for (const auto& points : {coil, spiral}) {
        const auto spline = std::make_shared<hz::draft::DraftSpline>(points);
        const double length = lengthOf(*spline);
        for (const Entities& profile :
             {circle({0, 0}, 1.0), outline({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}})}) {
            SolidPtr made = swept(profile, startOf(*spline), pathAlong(spline));
            ASSERT_TRUE(made);
            const double area = profile.size() == 1 ? kPi : 4.0;
            EXPECT_NEAR(measure(*made).volume / (area * length), 1.0, 1e-5);
            expectSound(std::move(made));
        }
    }
}

// Where a circle has its angle of 0, and which way up the path's sketch is, are the drawing's: the
// faces that a slanted start and a corner make of it are the same ones.
TEST(ExactSweepTest, TurningACirclesSketchDoesNotRenameItsFaces) {
    const Walk walk = onFloor({bend(20, 1.0), corner(0.7), go(20), corner(-0.5), bend(15, 0.8)});
    const SweepPath path = pathOf(walk);
    for (const auto& plane : {across(), across(0.3, 0.4), across(0.4, 0.3), across(0.3)}) {
        hz::boolean_cases::Names first;
        for (int i = 0; i < 9; ++i) {
            const double by = 0.7 * i, c = std::cos(by), s = std::sin(by);
            const Vec3 x = plane.xAxis() * c + plane.yAxis() * s;
            const hz::draft::SketchPlane turned(plane.origin(),
                                                plane.normal() * (i % 2 == 0 ? 1.0 : -1.0), x);
            const SolidPtr made = swept(circle({0, 0}, 2.0), turned, path);
            ASSERT_TRUE(made);
            const auto names = namesOf(*made);
            if (i == 0) first = names;
            EXPECT_EQ(names.faces, first.faces) << "turned by " << by;
            EXPECT_EQ(names.edges, first.edges) << "turned by " << by;
        }
    }
}

// How it goes, without building it: from the end that is on the profile's plane, or which is nearer
// to it; and why it cannot, where it cannot.
TEST(ExactSweepTest, SaysHowItGoesAlongItsPath) {
    const auto runOf = [](const Walk& walk, bool turned, std::string* why = nullptr) {
        SweepPath path = pathOf(walk);
        if (turned) {
            const auto* line = dynamic_cast<const hz::draft::DraftLine*>(path.curves[0].get());
            path.curves[0] = std::make_shared<hz::draft::DraftLine>(line->end(), line->start());
        }
        return hz::model::exact::sweepRun(outline(kBar), across(), path, why);
    };
    for (const bool turned : {false, true}) {
        const auto run = runOf(onFloor({go(30)}), turned);
        ASSERT_TRUE(run);
        EXPECT_NEAR(run->from.x, 0.0, 1e-12);
        EXPECT_NEAR(run->at.x, 0.0, 1e-12);
        EXPECT_NEAR(run->to.x, 30.0, 1e-12);
        EXPECT_FALSE(run->isClosed);
    }
    Walk frame = onFloor({go(30), corner(kPi / 2), go(20), corner(kPi / 2), go(30), corner(kPi / 2),
                          go(20), corner(kPi / 2)},
                         true);
    frame.from = {-7, 0};
    const auto round = runOf(frame, false);
    ASSERT_TRUE(round);
    EXPECT_TRUE(round->isClosed);
    EXPECT_NEAR(round->at.x, 0.0, 1e-12);
    std::string why;
    EXPECT_FALSE(hz::model::exact::sweepRun(outline(kBar), across(), {{}, {}}, &why));
    EXPECT_FALSE(why.empty());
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

TEST(ExactSweepTest, AnEllipseAsWideAsItIsLongIsACircle) {
    const Walk round = onFloor({bend(20, 2 * kPi)}, true);
    const SweepCase ring{"ring", {circle({0, 0}, 3)}, false, across(), round, {}};
    const auto on = std::make_shared<hz::draft::DraftEllipse>(Vec2(0, 20), 20.0, 20.0, -kPi / 2);
    on->setId(101);
    SolidPtr made = swept(ring.profile(), across(), {{on}, round.plane});
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume / ring.volume(), 1.0, 1e-8);
    expectSound(std::move(made));
    // Of one that is not, the volume is what is swept by the profile times its middle's way.
    const auto oval = std::make_shared<hz::draft::DraftEllipse>(Vec2(0, 12), 20.0, 12.0);
    oval->setId(101);
    SolidPtr other = swept(ring.profile(), across(), {{oval}, round.plane});
    ASSERT_TRUE(other);
    // Its way round, by the integral of the ellipse's own speed.
    double way = 0.0;
    constexpr int kParts = 200;
    for (int i = 0; i < kParts; ++i) {
        const double a = 2 * kPi * i / kParts;
        way += std::hypot(20 * std::sin(a), 12 * std::cos(a)) * 2 * kPi / kParts;
    }
    EXPECT_NEAR(measure(*other).volume / (way * 9 * kPi), 1.0, 1e-8);
    expectSound(std::move(other));
}

TEST(ExactSweepTest, LegsMayPassEachOtherAtDifferentHeights) {
    // Seen from above the last leg's upper flange is over the first one's lower flange.
    const Entities profile =
        outline({{-3.5, -3}, {1, -3}, {1, 1}, {3.5, 1}, {3.5, 3}, {-1, 3}, {-1, -1}, {-3.5, -1}});
    const auto around = [&](Entities outline) {
        return SweepCase{"round and past",
                         {std::move(outline)},
                         false,
                         across(),
                         onFloor({go(20), bend(8, kPi), go(20), bend(10.5, kPi), go(20)}),
                         {}};
    };
    expectSwept(around(profile), 1.0);
    // As high all over, they cross.
    const SweepCase wide = around(outline({{-3.5, -3}, {3.5, -3}, {3.5, 3}, {-3.5, 3}}));
    std::string why;
    EXPECT_FALSE(hz::model::exact::sweep(wide.profile(), wide.plane, wide.path(), "sweep", &why));
    EXPECT_EQ(why.rfind("the sweep runs into itself: ", 0), 0U) << why;
}

/// The whole catalogue.
std::vector<SweepCase> allSweeps() {
    std::vector<SweepCase> all = directSweeps();
    for (SweepCase& each : bentSweeps()) all.push_back(std::move(each));
    for (SweepCase& each : splineSweeps()) all.push_back(std::move(each));
    return all;
}

TEST(ExactSweepTest, FarFromTheOriginItIsTheSame) {
    const Vec3 far{3e5, -2e5, 1e5};
    for (const SweepCase& each : allSweeps()) {
        SCOPED_TRACE(each.name);
        const auto moved = [&](const hz::draft::SketchPlane& plane) {
            return hz::draft::SketchPlane(plane.origin() + far, plane.normal(), plane.xAxis());
        };
        SweepPath path = each.path();
        path.plane = moved(path.plane);
        SolidPtr made = swept(each.profile(), moved(each.plane), path);
        if (!made) continue;
        // The tolerance grows with how far away it is.
        EXPECT_NEAR(measure(*made).volume / each.volume(), 1.0, 2e-5);
        expectSound(std::move(made));
    }
}

/// A spline that bends more and more to the left.
Step hook() {
    return wave({{-15, 0}, {0, 0}, {15, 5}, {30, 20}, {25, 40}, {10, 50}});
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
        for (const auto& named : profiles) {
            const std::string& what = named.first;
            const Entities& profile = named.second;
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
                if (what == "a rod beside it" || what == "a kite") {
                    add({hook(), corner(turn), bend(25, 0.8 * GetParam())}, 0.0);
                    add({go(20), corner(turn), hook()}, 0.0);
                    add({hook()}, turn);
                }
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

TEST(ExactSweepTest, ASplineThatTurnsTooTightlySaysWhere) {
    // It bends round at (20, 0), more tightly than the bar has room for on its left alone.
    const auto along = [](std::vector<Vec2> points) {
        return SweepPath{{std::make_shared<hz::draft::DraftSpline>(std::move(points))},
                         onFloor({}).plane};
    };
    const SweepPath tight = along(
        {{-10, 0}, {0, 0}, {10, 0}, {20, 0}, {21.5, 2.5}, {20, 5}, {10, 5}, {0, 5}, {-10, 5}});
    const std::string why = refusalOf(outline(kBar), across(), tight);
    EXPECT_EQ(why.rfind("the path turns too tightly at (20.", 0), 0U) << why;
    EXPECT_NE(why.find("the profile reaches 3 to the inside of the turn"), std::string::npos)
        << why;
    // What is thin enough goes round.
    EXPECT_TRUE(swept(outline({{-0.5, -2}, {0.5, -2}, {0.5, 2}, {-0.5, 2}}), across(), tight));
    // Three of its points in one place are a corner, which no surface goes on smoothly over.
    const std::string sharp = refusalOf(
        outline(kBar), across(),
        along(
            {{-20, 0}, {0, 0}, {20, 0}, {40, 0}, {40, 0}, {40, 0}, {40, 20}, {40, 40}, {40, 60}}));
    EXPECT_EQ(sharp,
              "the path's spline has a corner or a stop at (40, 0): draw it as two curves there");
}

TEST(ExactSweepTest, ASplineThatCrossesItselfIsRefused) {
    const Step loop =
        wave({{-20, 0}, {0, 0}, {30, 0}, {50, 20}, {30, 40}, {10, 20}, {30, -20}, {40, -40}});
    const std::string why = refusalOf(outline(kBar), across(), pathOf(onFloor({loop})));
    EXPECT_EQ(why.rfind("the sweep runs into itself: ", 0), 0U) << why;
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
    // One arc goes over the end of the other, though not all round.
    const auto arc = [](double from, double to) {
        return std::make_shared<hz::draft::DraftArc>(Vec2(0, 40), 40.0, from, to);
    };
    const std::string over = refusalOf(
        outline(kBar), across(), {{arc(-kPi / 2, kPi), arc(kPi, 2.5 * kPi)}, onFloor({}).plane});
    EXPECT_EQ(over.rfind("the sweep runs into itself: ", 0), 0U) << over;
    for (const double bad :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        for (const std::size_t at : {0U, 3U, 7U}) {
            std::vector<Vec2> points;
            for (int i = 0; i < 8; ++i) points.push_back({10.0 * i, 0});
            points[at].y = bad;
            EXPECT_EQ(refusalOf(outline(kBar), across(),
                                pathAlong(std::make_shared<hz::draft::DraftSpline>(points))),
                      "a curve of the path has a place that is not a finite number");
        }
    }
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
    for (const SweepCase& each : allSweeps()) {
        SCOPED_TRACE(each.name);
        const SolidPtr part = swept(each.profile(), each.plane, each.path());
        if (!part) continue;
        asked += 3;
        made += hz::boolean_cases::expectAddsUp(*part, *tool, refused);
    }
    // It has nothing in common with a few of them.
    EXPECT_GE(made, asked - 3);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " times: " << why;
}

INSTANTIATE_TEST_SUITE_P(Tools, ExactSweepCut, testing::Values("ACorner", "AHole"),
                         [](const auto& tool) { return std::string(tool.param); });

TEST(ExactSweepTest, CopiesAndMirrorImagesAreAsLarge) {
    for (const SweepCase& each : allSweeps()) {
        SCOPED_TRACE(each.name);
        const SolidPtr part = swept(each.profile(), each.plane, each.path());
        if (!part) continue;
        for (const hz::math::Mat4& by :
             {hz::math::Mat4::reflection({1, 2, 3}, {0.36, 0.48, 0.8}),
              hz::math::Mat4::translation({50, -20, 7}) * hz::math::Mat4::rotationZ(0.7)}) {
            std::string why;
            SolidPtr copy = hz::model::Pattern::transformed(*part, by, &why);
            ASSERT_TRUE(copy) << why;
            EXPECT_NEAR(measure(*copy).volume / measure(*part).volume, 1.0, 1e-8);
            expectSound(std::move(copy));
        }
    }
}

// ---- At random

/// Fifty seeds from fifty times the first, and how often a curve of theirs is a spline.
class ExactSweepAtRandom : public testing::TestWithParam<std::pair<unsigned, double>> {};

TEST_P(ExactSweepAtRandom, IsRefusedOrRight) {
    constexpr unsigned kSeeds = 50;
    int refused = 0;
    const auto [block, splines] = GetParam();
    for (unsigned seed = block * kSeeds; seed < (block + 1) * kSeeds; ++seed) {
        const SweepCase one = randomSweep(seed, 0.25, splines);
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
        // The edges inside a corner are fitted: of a thin and long sweep, that shows. So is all
        // that goes along a spline.
        EXPECT_NEAR(measure(*made).volume / one.volume(), 1.0, splines > 0.0 ? 1e-7 : 1e-8);
        // Nor is any of its faces thought to fold over.
        for (const topo::Face& face : made->faces()) {
            const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
            if (on == nullptr) continue;
            EXPECT_TRUE(hz::model::exact::isClearOfItself(*on, 1e-5)) << face.topoId.tag();
        }
        // That it is clear of itself is told by the border of its strip; so it is face by face.
        if (seed % 5 == 0) {
            const auto near = hz::math::ModelTolerance::forExtent(100.0);
            EXPECT_EQ(hz::model::exact::crossingIn(hz::model::exact::prepare(*made, near), near),
                      "");
        }
        expectSound(std::move(made));
    }
    EXPECT_LE(refused, 5);
}

INSTANTIATE_TEST_SUITE_P(Fifty, ExactSweepAtRandom,
                         testing::Values(std::pair(0U, 0.0), std::pair(11U, 0.0),
                                         std::pair(13U, 0.0), std::pair(1U, 0.6),
                                         std::pair(5U, 0.8)),
                         [](const auto& of) {
                             return "From" + std::to_string(of.param.first * 50) +
                                    (of.param.second > 0.0 ? "WithSplines" : "");
                         });

// ---- The border of a strip

/// The closed line through @p corners.
std::vector<hz::model::exact::Stretch> lineThrough(const std::vector<Vec3>& corners) {
    std::vector<hz::model::exact::Stretch> line;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec3 by = corners[(i + 1) % corners.size()] - corners[i];
        line.push_back(
            {std::make_shared<geo::LineCurve>(corners[i], by), 0.0, by.length(), 0.0, nullptr});
    }
    return line;
}

std::vector<hz::model::exact::Stretch> circleOf(double radius, const Vec3& middle = {}) {
    geo::Frame frame;
    frame.origin = middle;
    return {{std::make_shared<geo::CircleCurve>(frame, radius), 0.0, 2 * kPi, 0.0, nullptr}};
}

TEST(ExactSweepBorder, IsClearWhereNoTwoPlacesOfItAreOne) {
    using hz::model::exact::isBorderClear;
    constexpr double kMargin = 1e-5;
    EXPECT_TRUE(
        isBorderClear({lineThrough({{0, 0, 0}, {9, 0, 0}, {9, 5, 0}, {0, 5, 0}})}, kMargin));
    EXPECT_TRUE(isBorderClear({circleOf(5)}, kMargin));
    EXPECT_TRUE(isBorderClear({circleOf(5), circleOf(3)}, kMargin));
    EXPECT_TRUE(isBorderClear({circleOf(5), circleOf(3, {1.99, 0, 0})}, kMargin));
    // One circle touches the other inside, or outside; two lines cross, or one ends on another.
    EXPECT_FALSE(isBorderClear({circleOf(5), circleOf(3, {2, 0, 0})}, kMargin));
    EXPECT_FALSE(isBorderClear({circleOf(5), circleOf(3, {0, 8, 0})}, kMargin));
    EXPECT_FALSE(isBorderClear({circleOf(5), circleOf(3, {2 - 1e-6, 0, 0})}, kMargin));
    EXPECT_FALSE(
        isBorderClear({lineThrough({{0, 0, 0}, {9, 5, 0}, {9, 0, 0}, {0, 5, 0}})}, kMargin));
    EXPECT_FALSE(isBorderClear(
        {lineThrough({{0, 0, 0}, {9, 0, 0}, {9, 5, 0}, {4, 0, 0}, {0, 5, 0}})}, kMargin));
    // A curve that comes back over itself.
    const auto eight = std::make_shared<geo::NurbsCurve>(
        std::vector<Vec3>{{0, 0, 0}, {9, 0, 0}, {9, 9, 0}, {0, 9, 0}, {4, -9, 0}},
        std::vector<double>(5, 1.0), std::vector<double>{0, 0, 0, 0, 1, 2, 2, 2, 2}, 3);
    const Vec3 end = eight->evaluate(2.0), start = eight->evaluate(0.0);
    std::vector<hz::model::exact::Stretch> back =
        lineThrough({end, {-9, -9, 0}, {-9, 0, 0}, start});
    back.pop_back();
    std::vector<hz::model::exact::Stretch> loop{{eight, 0.0, 2.0, 0.0, nullptr}};
    loop.insert(loop.end(), back.begin(), back.end());
    EXPECT_FALSE(isBorderClear({loop}, kMargin));
}

}  // namespace
