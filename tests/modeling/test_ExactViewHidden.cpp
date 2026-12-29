// Which lines of a view are seen and which are hidden (exactview/Hidden.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../TimeLimits.h"
#include "ExactBooleanCases.h"
#include "ExactShapes.h"
#include "ExactSweptParts.h"
#include "ExactViewCases.h"
#include "ExactViewPicture.h"
#include "exactboolean/Operand.h"
#include "exactview/Close.h"
#include "exactview/Flat.h"
#include "exactview/Hidden.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"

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
