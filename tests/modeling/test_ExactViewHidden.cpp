// Which lines of a view are seen and which are hidden (exactview/Hidden.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../PortableRandom.h"
#include "../TimeLimits.h"
#include "ExactBooleanCases.h"
#include "ExactDrilledShaft.h"
#include "ExactShapes.h"
#include "ExactSweptParts.h"
#include "ExactViewCases.h"
#include "ExactViewPicture.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactview/Close.h"
#include "exactview/Flat.h"
#include "exactview/Hidden.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/Pattern.h"

namespace {

using hz::boolean_cases::block;
using hz::boolean_cases::kPi;
using hz::boolean_cases::named;
using hz::boolean_cases::pin;
using hz::boolean_cases::Shape;
using hz::boolean_cases::SolidPtr;
using hz::geo::CurveKind;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;
using hz::model::DrawingProjection;
using hz::model::ProjectedEdge;
using hz::model::StandardView;
using hz::model::ViewProjection;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::closeStretches;
using hz::model::exact::FlatPiece;
using hz::model::exact::linesOf;
using hz::model::exact::Operand;
using hz::model::exact::ViewLine;
using hz::model::exact::ViewLines;
using hz::model::exact::ViewPlane;
using hz::topo::Solid;
using hz::view_cases::plate;
using hz::view_picture::compare;
using hz::view_picture::Compared;
using hz::view_picture::Picture;
using Kind = ProjectedEdge::Kind;

/// Parts made ready, and the lines of a view of them.
struct Shown {
    double size = 0.0;
    ModelTolerance tolerance;
    std::vector<Operand> bodies;
    ViewPlane plane;
    ViewLines view;

    Shown(const std::vector<const Solid*>& solids, const ViewProjection& from) : plane(from) {
        hz::math::BoundingBox all;
        for (const Solid* solid : solids) {
            all.expand(hz::model::exact::prepare(*solid, {}).bounds);
        }
        size = all.diagonal();
        tolerance = ModelTolerance::forExtent(size);
        for (const Solid* solid : solids) {
            bodies.push_back(hz::model::exact::prepare(*solid, tolerance));
            EXPECT_EQ(bodies.back().problem, "");
        }
        view = linesOf(bodies, plane, tolerance);
        EXPECT_EQ(view.problem, "");
    }
    Shown(const SolidPtr& solid, StandardView from)
        : Shown({solid.get()}, DrawingProjection::standardView(from)) {}

    /// Those that are drawn, seen or hidden.
    std::vector<ViewLine> drawn(bool visible) const {
        std::vector<ViewLine> some;
        for (const ViewLine& line : view.lines) {
            if (line.visible == visible && !line.covered) some.push_back(line);
        }
        return some;
    }
    Compared againstPicture(const std::string& what, double finer = 1e-3) const {
        const Picture picture(bodies, plane, finer * size);
        hz::view_picture::checkCovered(view, tolerance.linear, what);
        return compare(view, plane, picture, size, what);
    }
};

/// Whether one of @p lines passes within @p near of @p at in the view.
bool passes(const std::vector<ViewLine>& lines, const Vec3& at, double near) {
    return std::any_of(lines.begin(), lines.end(), [&](const ViewLine& line) {
        // It may come near more than once: from place to place along it, then closer in from the
        // nearest of them.
        const FlatPiece& piece = line.piece;
        const auto off = [&](double t) { return (piece.curve->evaluate(t) - at).length(); };
        constexpr int kPlaces = 400;
        double step = (piece.hi - piece.lo) / kPlaces;
        double nearest = piece.lo;
        for (int k = 1; k <= kPlaces; ++k) {
            const double t = piece.lo + step * k;
            if (off(t) < off(nearest)) nearest = t;
        }
        for (; std::abs(step) > 1e-12 * (std::abs(nearest) + 1.0); step *= 0.5) {
            for (const double t : {nearest - step, nearest + step}) {
                if (t >= piece.lo && t <= piece.hi && off(t) < off(nearest)) nearest = t;
            }
        }
        return off(nearest) <= near;
    });
}

SolidPtr combined(const SolidPtr& a, const SolidPtr& b, BooleanType how) {
    auto made = hz::model::exact::combine(*a, *b, how);
    EXPECT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
    return hz::model::exact::gather(made.bodies);
}

/// The lines of @p some that lie on y = @p y in the view, by where they start.
std::vector<std::array<double, 2>> levelAt(const std::vector<ViewLine>& some, double y) {
    std::vector<std::array<double, 2>> level;
    for (const ViewLine& line : some) {
        const Vec3 a = line.piece.curve->evaluate(line.piece.lo);
        const Vec3 b = line.piece.curve->evaluate(line.piece.hi);
        if (std::abs(a.y - y) > 1e-9 || std::abs(b.y - y) > 1e-9) continue;
        level.push_back({std::min(a.x, b.x), std::max(a.x, b.x)});
    }
    std::sort(level.begin(), level.end());
    return level;
}

/// Seen from above the front at 45 degrees: x to the right, and up what is higher or farther.
ViewProjection fromAbove() {
    return ViewProjection{{0, 0, 0}, Vec3(0, 1, -1), Vec3(0, 0, 1)};
}

// Where two curves come close (exactview/Close.h).

/// @p curve from @p lo to @p hi, as a picture of itself.
FlatPiece flat(std::shared_ptr<const hz::geo::Curve3> curve, double lo, double hi) {
    FlatPiece piece;
    piece.curve = std::move(curve);
    piece.lo = lo;
    piece.hi = hi;
    piece.space = piece.curve;
    piece.from = lo;
    piece.to = hi;
    return piece;
}

FlatPiece arc(double x, double radius, double lo, double hi) {
    return flat(std::make_shared<hz::geo::CircleCurve>(
                    hz::geo::Frame::fromAxis({x, 0, 0}, {0, 0, 1}, {1, 0, 0}), radius),
                lo, hi);
}

TEST(ExactViewClose, ArcsOfNearlyOneCircleRunTogether) {
    // The one runs on for 2 of the other's 3 radians, a ten-thousandth beside it.
    const auto found = closeStretches(arc(0, 5, 0, 3), arc(0, 5.0001, 1, 4), 0.001);
    ASSERT_FALSE(found.empty());
    double from = 10, to = -10;
    for (const auto& one : found) {
        EXPECT_TRUE(one.together) << one.from << " to " << one.to;
        EXPECT_NEAR(one.from, one.otherFrom, 1e-3);
        EXPECT_NEAR(one.to, one.otherTo, 1e-3);
        from = std::min(from, one.from);
        to = std::max(to, one.to);
    }
    EXPECT_NEAR(from, 1, 1e-3);
    EXPECT_NEAR(to, 3, 1e-3);
}

TEST(ExactViewClose, ArcsSideBySideAreToldApartAtOnce) {
    // One a little farther off than is asked for, all the way: near enough to be one with the
    // other, or not. Halved until nothing but points are left, the first would take a million
    // steps.
    const double near = 1e-6;
    const auto one = closeStretches(arc(0, 5, 0, 1), arc(0, 5 + 1.5 * near, 0, 1), near);
    ASSERT_EQ(one.size(), 1U);
    EXPECT_TRUE(one[0].together);
    EXPECT_NEAR(one[0].to - one[0].from, 1.0, 1e-6);
    EXPECT_TRUE(closeStretches(arc(0, 5, 0, 1), arc(0, 5 + 2.5 * near, 0, 1), near).empty());
}

TEST(ExactViewClose, ArcsThatCrossAreCloseAtTheCrossing) {
    // Two circles of radius 5, 6 apart, cross at (3, 4) and at (3, -4).
    const auto found = closeStretches(arc(0, 5, 0, 2 * kPi), arc(6, 5, 0, 2 * kPi), 1e-6);
    ASSERT_EQ(found.size(), 2U);
    const double angle = std::acos(0.6);
    EXPECT_NEAR(found[0].from, angle, 1e-5);
    EXPECT_NEAR(found[0].otherFrom, kPi - angle, 1e-5);
    EXPECT_NEAR(found[1].to, 2 * kPi - angle, 1e-5);
    EXPECT_NEAR(found[1].otherTo, kPi + angle, 1e-5);
    for (const auto& one : found) {
        EXPECT_FALSE(one.together);
        EXPECT_LT(one.to - one.from, 1e-5);
    }
}

TEST(ExactViewClose, ArcsThatTouchOrPassEachOther) {
    // They touch at (5, 0): close for some way to both sides, but neither ends there.
    const auto touching = closeStretches(arc(0, 5, -1, 1), arc(10, 5, 2, 4), 1e-6);
    ASSERT_EQ(touching.size(), 1U);
    EXPECT_FALSE(touching[0].together);
    EXPECT_LT(touching[0].from, 0);
    EXPECT_GT(touching[0].to, 0);
    EXPECT_LT(touching[0].to - touching[0].from, 0.01);
    EXPECT_TRUE(closeStretches(arc(0, 5, -1, 1), arc(10.01, 5, 2, 4), 1e-6).empty());
}

}  // namespace

TEST(ExactViewHidden, ABoxHasNineEdgesInFrontAndThreeBehind) {
    const SolidPtr box = named(block({0, 0, 0}, {30, 20, 10}));
    const Shown corner(box, StandardView::Isometric);
    EXPECT_EQ(corner.view.lines.size(), 12u);
    EXPECT_EQ(corner.drawn(true).size(), 9u);
    EXPECT_EQ(corner.drawn(false).size(), 3u);
    corner.againstPicture("a box from a corner");

    // From the front its four front edges lie over its four back ones.
    const Shown front(box, StandardView::Front);
    EXPECT_EQ(front.view.lines.size(), 8u);
    EXPECT_EQ(front.drawn(true).size(), 4u);
    EXPECT_EQ(front.drawn(false).size(), 0u);
    front.againstPicture("a box from the front");
}

TEST(ExactViewHidden, ABossHidesAsMuchOfTheEdgeBehindItAsItIsWide) {
    // A block 100 by 50 by 10 with a pin of radius 10 and height 40 on it, at (50, 25).
    const SolidPtr part = combined(named(block({0, 0, 0}, {100, 50, 10})),
                                   named(pin({50, 25, 5}, 10.0, 45.0)), BooleanType::Union);
    const Shown shown({part.get()}, fromAbove());
    // The edge along y = 50, z = 10 is behind the pin from x = 40 to x = 60.
    const double y = 60.0 / std::sqrt(2.0);
    const auto seen = levelAt(shown.drawn(true), y);
    const auto hidden = levelAt(shown.drawn(false), y);
    ASSERT_EQ(seen.size(), 2u);
    ASSERT_EQ(hidden.size(), 1u);
    EXPECT_NEAR(seen[0][0], 0.0, 1e-9);
    EXPECT_NEAR(seen[0][1], 40.0, 1e-9);
    EXPECT_NEAR(hidden[0][0], 40.0, 1e-9);
    EXPECT_NEAR(hidden[0][1], 60.0, 1e-9);
    EXPECT_NEAR(seen[1][0], 60.0, 1e-9);
    EXPECT_NEAR(seen[1][1], 100.0, 1e-9);
    shown.againstPicture("a boss");
}

TEST(ExactViewHidden, ABallInFrontOfAnEdgeHidesAChordOfIt) {
    const SolidPtr box = named(block({0, 0, 0}, {40, 10, 20}));
    const SolidPtr ball =
        named(hz::model::exact::makeSphere(hz::boolean_cases::frameAt({17.0, -20.0, 23.0}), 6.0));
    const Shown shown({box.get(), ball.get()},
                      DrawingProjection::standardView(StandardView::Front));
    // Its middle is 3 above the box's upper edge.
    const double half = std::sqrt(36.0 - 9.0);
    const auto seen = levelAt(shown.drawn(true), 20.0);
    ASSERT_EQ(seen.size(), 2u);
    EXPECT_NEAR(seen[0][1], 17.0 - half, 1e-9);
    EXPECT_NEAR(seen[1][0], 17.0 + half, 1e-9);
    const auto hidden = levelAt(shown.drawn(false), 20.0);
    ASSERT_EQ(hidden.size(), 1u);
    EXPECT_NEAR(hidden[0][0], 17.0 - half, 1e-9);
    EXPECT_NEAR(hidden[0][1], 17.0 + half, 1e-9);
    // The ball is seen all round, in one piece.
    int round = 0;
    for (const ViewLine& line : shown.view.lines) {
        if (line.body != 1) continue;
        ++round;
        EXPECT_TRUE(line.visible);
        EXPECT_EQ(line.piece.curve->kind(), CurveKind::Circle);
        EXPECT_NEAR(line.piece.hi - line.piece.lo, 2.0 * kPi, 1e-9);
    }
    EXPECT_EQ(round, 1);
    shown.againstPicture("a ball before a box");
}

TEST(ExactViewHidden, ThroughAHoleItsFarRimIsSeenAsFarAsTheNearOneLetsIt) {
    // Holes of radius 4 through 2: seen from a corner the far rim is moved by (2, 2) against the
    // near one, and what is seen of it is the arc within that.
    const SolidPtr part = plate(2.0);
    const Shown shown(part, StandardView::Isometric);
    const double apart = 2.0 * std::sqrt(2.0);
    const double arc = 2.0 * std::acos(apart / 8.0);
    int far = 0;
    for (const ViewLine& line : shown.view.lines) {
        if (line.edge == nullptr || line.piece.space->kind() != CurveKind::Circle) continue;
        const Vec3 at = line.piece.placeAt(line.piece.lo);
        if (at.z > 1.0) {
            EXPECT_TRUE(line.visible);
            continue;
        }
        if (!line.visible) continue;
        ++far;
        EXPECT_NEAR(line.piece.to - line.piece.from, arc, 1e-9);
    }
    EXPECT_EQ(far, 40);
    EXPECT_EQ(shown.view.unclear, 0);
}

TEST(ExactViewHidden, ThePlateIsItsOutlineAndFortyCirclesFromAbove) {
    const SolidPtr part = plate(10.0);
    const Shown shown(part, StandardView::Top);
    const auto drawn = shown.drawn(true);
    EXPECT_EQ(drawn.size(), 44u);
    EXPECT_EQ(std::count_if(drawn.begin(), drawn.end(),
                            [](const ViewLine& line) {
                                return line.piece.curve->kind() == CurveKind::Circle &&
                                       std::abs(line.piece.hi - line.piece.lo - 2.0 * kPi) < 1e-9;
                            }),
              40);
    EXPECT_EQ(shown.drawn(false).size(), 0u);
    shown.againstPicture("the plate from above");

    // From the front only the holes' sides are hidden: two for each of the 40, seven pairs of
    // which are in line.
    const Shown front(part, StandardView::Front);
    EXPECT_EQ(front.drawn(true).size(), 4u);
    EXPECT_EQ(front.drawn(false).size(), 73u);
    front.againstPicture("the plate from the front");
    const Shown corner(part, StandardView::Isometric);
    corner.againstPicture("the plate from a corner");
}

TEST(ExactViewHidden, ABarThroughABlockIsHiddenInsideIt) {
    // Two bodies that are not joined: along x through a block from x = 10 to x = 30.
    const SolidPtr wall = named(block({10, -10, -10}, {30, 10, 10}));
    const SolidPtr bar = named(block({0, -2, -2}, {40, 2, 2}));
    const Shown shown({bar.get(), wall.get()}, fromAbove());
    // The bar's upper front edge, y = -2 and z = 2, goes into the block at x = 10. On its way there
    // nothing is before it, and past x = 30 nothing either.
    const auto seen = levelAt(shown.drawn(true), 0.0);
    const auto hidden = levelAt(shown.drawn(false), 0.0);
    ASSERT_EQ(seen.size(), 3u);  // the block's own edge, y = -10 and z = 10, between the two
    EXPECT_NEAR(seen[0][1], 10.0, 1e-9);
    EXPECT_NEAR(seen[2][0], 30.0, 1e-9);
    EXPECT_EQ(hidden.size(), 0u);  // for it lies over what is hidden of the bar's
    shown.againstPicture("a bar through a block");
}

TEST(ExactViewHidden, TwoBodiesFlushWithOneAnotherAreBothSeen) {
    const SolidPtr one = named(block({0, 0, 0}, {10, 10, 10}));
    const SolidPtr two = named(block({10, 0, 0}, {25, 10, 10}));
    const SolidPtr below = named(block({0, 0, -5}, {25, 10, 0}));
    for (const StandardView from : {StandardView::Isometric, StandardView::Front}) {
        const Shown shown({one.get(), two.get(), below.get()},
                          DrawingProjection::standardView(from));
        shown.againstPicture("three blocks");
        if (from != StandardView::Front) continue;
        for (const ViewLine& line : shown.view.lines) {
            // What is on the front of any of them is seen.
            const Vec3 at = line.piece.placeAt(0.5 * (line.piece.lo + line.piece.hi));
            if (std::abs(at.y) < 1e-9) {
                EXPECT_TRUE(line.visible) << line.source.tag();
            }
        }
    }
}

TEST(ExactViewHidden, ASideThatIsFlatForAPlaceHasItsOutline) {
    // Three control points in a row: the side of this rod does not bend where it turns from the
    // viewer, and does farther off.
    const std::vector<Vec2> round = {{-30, -20}, {0, -20}, {30, -20}, {40, 0},
                                     {30, 20},   {0, 20},  {-30, 20}, {-40, 0}};
    hz::model::SweepPath up;
    up.curves = {std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(0, 10))};
    up.plane = hz::draft::SketchPlane({0, 0, 0}, {0, -1, 0}, {1, 0, 0});
    std::string why;
    const SolidPtr rod =
        hz::model::exact::sweep({std::make_shared<hz::draft::DraftSpline>(round, true)},
                                hz::draft::SketchPlane(), up, "rod", &why);
    ASSERT_NE(rod, nullptr) << why;
    for (const double way : {1.0, -1.0}) {
        const Shown shown({rod.get()}, ViewProjection{{0, 0, 0}, {way, 0, 0}, {0, 0, 1}});
        for (const double x : {-20.0, 20.0}) {
            EXPECT_TRUE(passes(shown.drawn(true), {x, 5, 0}, 1e-6)) << way << ", " << x;
        }
    }
}

TEST(ExactViewHidden, AStretchedRingsBorderIsSeenAllRound) {
    // A B-spline surface, seen level: its outlines cross one another, and past that each is a
    // border no more, or is one.
    const double ring = 14.0, tube = 4.0, stretch = 1.4;
    const SolidPtr round = named(hz::model::exact::makeTorus(
        hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), ring, tube));
    std::string why;
    const SolidPtr part =
        hz::model::Pattern::transformed(*round, hz::math::Mat4::scale({1, stretch, 1}), &why);
    ASSERT_NE(part, nullptr) << why;
    for (const Vec3& way : {Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(-1, 1, 0), Vec3(1, 1, 0)}) {
        const Shown shown({part.get()}, ViewProjection{{0, 0, 0}, way, {0, 0, 1}});
        // How far a circle of radius 1 round the axis, stretched, reaches to the right.
        const double reach = std::hypot(way.y, stretch * way.x) / way.length();
        for (int k = 1; k < 24; ++k) {
            const double y = tube * (k / 12.0 - 1.0);
            const double x = (ring + std::sqrt(tube * tube - y * y)) * reach;
            for (const double side : {-1.0, 1.0}) {
                EXPECT_TRUE(passes(shown.drawn(true), {side * x, y, 0}, 1e-3))
                    << way.x << " " << way.y << ": " << side * x << ", " << y;
            }
        }
        // Nor is anything seen there that is behind it: the inside of the tube's ends.
        const double inside = (ring + 0.5 * tube) * reach;
        for (const double side : {-1.0, 1.0}) {
            EXPECT_FALSE(passes(shown.drawn(true), {side * inside, 0, 0}, 0.1));
        }
    }
}

TEST(ExactViewHidden, AWallHidesWhatIsBehindItHoweverLittleTheViewIsTilted) {
    // A plate 1 thick, and behind it on one base a block, whose own top is all but edge on: it is
    // far in front of that for all that it is little above it.
    SolidPtr part = named(block({0, 0, 0}, {1, 20, 12}));
    part = combined(part, hz::boolean_cases::renamed(block({0.5, 0, 0}, {20, 20, 1}), "base"),
                    BooleanType::Union);
    part = combined(part, hz::boolean_cases::renamed(block({2, 5, 0.5}, {18, 15, 8}), "lump"),
                    BooleanType::Union);
    std::mt19937 rng(5);
    const hz::test::Uniform power(-7.0, -3.5);
    for (int k = 0; k < 400; ++k) {
        const Vec3 tilt = hz::boolean_cases::randomDirection(rng) * std::pow(10.0, power(rng));
        const Shown shown({part.get()}, ViewProjection{{0, 0, 0}, Vec3(1, 0, 0) + tilt, {0, 0, 1}});
        for (const ViewLine& line : shown.drawn(true)) {
            const Vec3 at = line.piece.curve->evaluate(0.5 * (line.piece.lo + line.piece.hi));
            const bool isOnTheWall = at.x < -0.5 && at.x > -19.5 && at.y > 0.5 && at.y < 11.5;
            EXPECT_FALSE(isOnTheWall)
                << tilt.x << " " << tilt.y << " " << tilt.z << ": " << line.source.tag();
        }
    }
}

TEST(ExactViewHidden, AnEdgeRightUnderASeamIsHidden) {
    // A cone cut out of the end of a cylinder: seen from the front, its base is all but edge on and
    // its side turns away, so that neither tells whether the edge between them is seen; and in
    // front of it is the cylinder's seam.
    const SolidPtr post = named(hz::model::exact::makeCylinder(
        hz::geo::Frame::fromAxis({4, 2, 1}, {0, 0, 1}, {0, -1, 0}), 3.0, 2.0));
    const SolidPtr cone = hz::boolean_cases::renamed(
        hz::model::exact::makeCone(hz::geo::Frame::fromAxis({4, 2, 0}, {1, 0, 0}, {0, 0, 1}), 3.0,
                                   1.0, 6.0),
        "cone");
    const SolidPtr part = combined(post, cone, BooleanType::Subtract);
    for (const Vec3& way : {Vec3(-2.51418972722e-07, 1.0, 9.67524718028e-07), Vec3(0, 1, 0)}) {
        const Shown shown({part.get()}, ViewProjection{{0, 0, 0}, way, {0, 0, 1}});
        for (const double z : {1.3, 2.0, 2.6}) {
            EXPECT_FALSE(passes(shown.drawn(true), {4, z, 0}, 1e-3)) << way.x << ", " << z;
            EXPECT_TRUE(passes(shown.drawn(false), {4, z, 0}, 1e-3)) << way.x << ", " << z;
        }
    }
}

TEST(ExactViewHidden, AnEdgeThatAllButTouchesABorderIsHidden) {
    // Two balls grown together. Where the edge between them comes nearest to the front one's border
    // it is some thousandths behind it, which in the view is a few tolerances inside: it is hidden
    // all round, and a line of sight right beside that place would miss the ball.
    const double lean = 0.5, apart = 7.0;
    const auto ball = [](const Vec3& at, double radius, const std::string& name) {
        return hz::boolean_cases::renamed(
            hz::model::exact::makeSphere(hz::geo::Frame::fromAxis(at, {0, 0, 1}, {1, 0, 0}),
                                         radius),
            name);
    };
    const SolidPtr front = ball({0, 0, 0}, 5.0, "front");
    for (int k = 0; k < 48; ++k) {
        // The other ball anywhere round it as it is seen, so that place is anywhere along the edge.
        const double turned = 2.0 * kPi * k / 48.0;
        const double wide =
            lean - std::array{0.0005, 0.0016, 0.003}[static_cast<std::size_t>(k % 3)];
        const Vec3 out(0.0, std::sin(turned), std::cos(turned));
        const Vec3 way = Vec3(-std::sin(lean), 0, 0) + out * std::cos(lean);
        const SolidPtr part =
            combined(front, ball(way * apart, std::sqrt(74.0 - 70.0 * std::cos(wide)), "back"),
                     BooleanType::Union);
        const Shown shown({part.get()}, ViewProjection{{0, 0, 0}, {-1, 0, 0}, {0, 0, 1}});
        const Vec3 middle = way * (5.0 * std::cos(wide));
        const Vec3 near = Vec3(std::cos(lean), 0, 0) + out * std::sin(lean);
        const Vec3 aside(0.0, std::cos(turned), -std::sin(turned));
        for (const double turn : {-2.8, -2.0, -1.2, -0.4, 0.4, 1.2, 2.0, 2.8}) {
            const Vec3 at =
                middle + (near * std::cos(turn) + aside * std::sin(turn)) * (5.0 * std::sin(wide));
            const Vec3 flat = shown.plane.flat(at);
            EXPECT_FALSE(passes(shown.drawn(true), flat, 1e-3)) << k << ": " << turn;
            EXPECT_TRUE(passes(shown.drawn(false), flat, 1e-3)) << k << ": " << turn;
        }
    }
}

TEST(ExactViewHidden, AnEdgeRightUnderACornerIsHiddenPastIt) {
    // The far edge of a pocket's floor, looked at so that it lies a few tolerances under the edge
    // over the pocket's near side, and past the end of that under the top.
    const SolidPtr whole = named(hz::model::exact::makeCone(
        hz::geo::Frame::fromAxis({3, 0, 3}, {0, 0, 1}, {1, 0, 0}), 5.0, 4.0, 1.0));
    const SolidPtr pocket = hz::boolean_cases::renamed(block({0, 3, 2}, {2, 4, 5}), "pocket");
    const SolidPtr part = combined(whole, pocket, BooleanType::Subtract);
    const Shown shown(
        {part.get()},
        ViewProjection{
            {0, 0, 0}, {-0.99997646254586237, 1.0000192239850292, -1.0000087422338289}, {0, 0, 1}});
    for (const double x : {1.2, 1.5, 1.8}) {
        const Vec3 at = shown.plane.flat({x, 4, 3});
        EXPECT_FALSE(passes(shown.drawn(true), at, 1e-3)) << x;
        EXPECT_TRUE(passes(shown.drawn(false), at, 1e-3)) << x;
    }
}

TEST(ExactViewHidden, TheFaceThatIsAllButEdgeOnDoesNotHideItsNearEdge) {
    // The wide end of a cone looks to the right, all but edge on, and a second body stands out of
    // it farther back. What of the end is ten tolerances beside its near edge in the view is behind
    // that body.
    const SolidPtr end = named(hz::model::exact::makeCone(
        hz::geo::Frame::fromAxis({1, 0, 3}, {1, 0, 0}, {0, 0, 1}), 2.0, 3.0, 1.0));
    const SolidPtr back = hz::boolean_cases::renamed(
        hz::model::exact::makeCone(hz::geo::Frame::fromAxis({4, 0, 4}, {0, 1, 0}, {1, 0, 0}), 3.0,
                                   0.0, 3.0),
        "back");
    const SolidPtr part = combined(end, back, BooleanType::Union);
    const Shown shown(
        {part.get()},
        ViewProjection{
            {0, 0, 0}, {-2.50942257449e-06, 0.999996275353, 8.93475268036e-06}, {0, 0, 1}});
    int near = 0;
    for (const ViewLine& line : shown.view.lines) {
        const Vec3 at = line.piece.placeAt(0.5 * (line.piece.lo + line.piece.hi));
        if (line.kind != Kind::Edge || std::abs(at.x - 2.0) > 1e-6 || at.y > -1.0) continue;
        EXPECT_TRUE(line.visible) << line.source.tag();
        ++near;
    }
    EXPECT_EQ(near, 1);
}

TEST(ExactViewHidden, WhereARoundingTurnsUnderTheShaftItIsHidden) {
    // The outline of a rounded rim, seen from the front, goes under the shaft at a cusp of the
    // shaft's own.
    const SolidPtr part = hz::view_cases::drilledShaft(12.0, 10.0, 3.0, {6.0}, 1.0);
    ASSERT_NE(part, nullptr);
    const Shown shown({part.get()}, ViewProjection{{0, 0, 0}, {0, 1, 0}, {0, 0, 1}});
    const Vec3 under(9.52284, 9.87882, 0.0);
    EXPECT_FALSE(passes(shown.drawn(true), under, 1e-3));  // the shaft's own is 0.003 off
    EXPECT_TRUE(passes(shown.drawn(false), under, 1e-3));
}

TEST(ExactViewHidden, ACutRingsEndsAreSeenHoweverLittleTheViewIsTilted) {
    // Half a ring, seen all but square to the cut: where the tube turns from the viewer is so near
    // the ends' edges that it is one with them for a part of the way, and farther off for the rest.
    const double ring = 14.0, tube = 9.0;
    const SolidPtr whole = named(hz::model::exact::makeTorus(
        hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), ring, tube));
    const SolidPtr part =
        combined(whole, named(block({0, -100, -100}, {100, 100, 100})), BooleanType::Subtract);
    std::vector<Vec3> tilts = {
        {0, -2.85e-8, 3.72e-8}, {0, 1.1e-7, -1.3e-7}, {0, 0, -1.3e-7}, {0, 1.1e-7, 0}};
    std::mt19937 rng(3);
    const hz::test::Uniform power(-8.0, -5.5);
    const hz::test::Uniform angle(0.0, 2.0 * kPi);
    for (int k = 0; k < 30; ++k) {
        const double tilt = std::pow(10.0, power(rng));
        const double a = angle(rng);
        tilts.push_back({0, tilt * std::cos(a), tilt * std::sin(a)});
    }
    for (const Vec3& tilt : tilts) {
        const Shown shown({part.get()}, ViewProjection{{0, 0, 0}, Vec3(1, 0, 0) + tilt, {0, 0, 1}});
        for (int k = 0; k < 12; ++k) {
            const double a = -1.5 + 3.0 * k / 11.0;
            for (const double side : {-1.0, 1.0}) {
                const Vec3 at(side * (ring + tube * std::cos(a)), tube * std::sin(a), 0.0);
                EXPECT_TRUE(passes(shown.drawn(true), at, 1e-4))
                    << tilt.y << " " << tilt.z << ": " << at.x << ", " << at.y;
            }
        }
    }
}

TEST(ExactViewHidden, LoftsAndSweepsAgainstAPicture) {
#ifdef NDEBUG
    constexpr std::size_t kViews = 2;
#else
    constexpr std::size_t kViews = 1;  // the other one by turns
#endif
    Compared all;
    int unclear = 0;
    int views = 0;
    std::size_t turn = 0;
    for (const auto& part : hz::swept_cases::allParts(10.0)) {
        std::string why;
        const SolidPtr solid = part.made(why);
        if (solid == nullptr) continue;  // a case that is refused
        for (std::size_t v = 0; v < kViews; ++v) {
            const Vec3 way = turn++ % 2 == 0 ? Vec3(0, 1, 0) : Vec3(-3, 2, -1);
            const Shown shown({solid.get()}, ViewProjection{{0, 0, 0}, way, {0, 0, 1}});
            const Compared one = shown.againstPicture(part.name);
            all.seen += one.seen;
            all.hidden += one.hidden;
            all.untold += one.untold;
            unclear += shown.view.unclear;
            ++views;
        }
    }
    EXPECT_GT(all.seen, 20 * views);
    EXPECT_GT(all.hidden, 20 * views);
    EXPECT_LT(unclear, views / 10);
}

/// Two shapes drawn by a seed, and a way to look at them: every fourth stay two bodies that go
/// through one another, and the others are joined, cut or intersected.
struct RandomPart {
    RandomPart(std::mt19937& rng, int k) : k_(k) {
        const Shape a = hz::boolean_cases::randomShape(rng, static_cast<unsigned>(k), 10.0, 2.0);
        const Shape b =
            hz::boolean_cases::randomShape(rng, static_cast<unsigned>(rng() % 7), 10.0, 6.0);
        one_ = named(a.made());
        two_ = named(b.made());
        view_.dir = hz::boolean_cases::randomDirection(rng);
        view_.up = hz::boolean_cases::randomDirection(rng);
    }

    /// Its lines; none where the two cannot be joined.
    std::unique_ptr<Shown> shown() {
        if (k_ % 4 == 3) {
            return std::make_unique<Shown>(std::vector<const Solid*>{one_.get(), two_.get()},
                                           view_);
        }
        const auto how = std::array{BooleanType::Union, BooleanType::Subtract,
                                    BooleanType::Intersect}[static_cast<std::size_t>(k_ % 4)];
        auto made = hz::model::exact::combine(*one_, *two_, how);
        if (made.outcome != BooleanOutcome::Made) return nullptr;
        joined_ = hz::model::exact::gather(made.bodies);
        return std::make_unique<Shown>(std::vector<const Solid*>{joined_.get()}, view_);
    }

private:
    int k_;
    SolidPtr one_, two_, joined_;
    ViewProjection view_;
};

/// Two shapes on a grid, which touch and are in line all over, joined, cut or intersected; null
/// where they cannot be.
SolidPtr gridPart(std::mt19937& rng) {
    const auto pair = hz::boolean_cases::pairOnGrid(rng);
    const auto how =
        std::array{BooleanType::Union, BooleanType::Subtract, BooleanType::Intersect}[rng() % 3];
    auto made = hz::model::exact::combine(*named(pair.a.made()), *named(pair.b.made()), how);
    if (made.outcome != BooleanOutcome::Made) return nullptr;
    return hz::model::exact::gather(made.bodies);
}

TEST(ExactViewHidden, PartsInLineWithTheViewAgainstAPicture) {
    // Along a round face's axis all of its edges lie on one circle, and many run back along it. No
    // pair of them is left untold, and each stretch of the circle is one line.
#ifdef NDEBUG
    constexpr int kParts = 300;
#else
    constexpr int kParts = 40;
#endif
    std::mt19937 rng(9);
    Compared all;
    int checked = 0;
    for (int k = 0; k < kParts; ++k) {
        const SolidPtr part = gridPart(rng);
        const auto from = std::array{StandardView::Front, StandardView::Top,
                                     StandardView::Right}[static_cast<std::size_t>(k % 3)];
        if (part == nullptr) continue;
        const Shown shown(part, from);
        const Compared one = shown.againstPicture("part " + std::to_string(k));
        all.seen += one.seen;
        all.hidden += one.hidden;
        ++checked;
    }
    EXPECT_GT(checked, kParts / 2);
    EXPECT_GT(all.seen, 10 * checked);
    EXPECT_GT(all.hidden, 3 * checked);
}

TEST(ExactViewHidden, PartsWhoseEdgesStartWhereTheirFacesTurnAway) {
    // In each a face turns from the viewer right where one of its edges begins. A line of sight
    // beside the edge may touch the face there, or miss it and meet the same face farther up.
    for (const auto& [seed, which] : {std::pair{1u, 189}, {4u, 101}, {23u, 341}}) {
        std::mt19937 rng(seed);
        for (int k = 0; k <= which; ++k) {
            RandomPart part(rng, k);
            if (k != which) continue;
            const auto shown = part.shown();
            ASSERT_NE(shown, nullptr);
            shown->againstPicture("seed " + std::to_string(seed) + ", part " + std::to_string(k));
        }
    }
}

TEST(ExactViewHidden, RandomPartsAgainstAPicture) {
#ifdef NDEBUG
    constexpr int kParts = 500;
#else
    constexpr int kParts = 60;
#endif
    std::mt19937 rng(23);
    Compared all;
    int checked = 0;
    int unclear = 0;
    for (int k = 0; k < kParts; ++k) {
        RandomPart random(rng, k);
        const auto shown = random.shown();
        if (shown == nullptr) continue;
        const Compared part = shown->againstPicture("part " + std::to_string(k));
        all.seen += part.seen;
        all.hidden += part.hidden;
        all.untold += part.untold;
        unclear += shown->view.unclear;
        ++checked;
    }
    EXPECT_GT(checked, kParts / 2);
    // Many places are outlines that are seen, beside which there is nothing on one side: of those
    // the picture tells only by the lines that its own edges want.
    EXPECT_LT(all.untold, 2 * (all.seen + all.hidden));
    EXPECT_LT(unclear, checked / 20);
}
