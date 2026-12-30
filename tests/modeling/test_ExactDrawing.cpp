// What a drawing shows of exact solids: views as curves, and sections (ExactDrawing.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../InFacets.h"
#include "../TimeLimits.h"
#include "ExactBooleanCases.h"
#include "ExactDrilledShaft.h"
#include "ExactShapes.h"
#include "ExactSweptParts.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactDrawing.h"
#include "horizon/modeling/ExactPrimitives.h"

namespace {

using hz::boolean_cases::block;
using hz::boolean_cases::kPi;
using hz::boolean_cases::named;
using hz::boolean_cases::Shape;
using hz::boolean_cases::SolidPtr;
using hz::geo::CircleCurve;
using hz::geo::CurveKind;
using hz::geo::EllipseCurve;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;
using hz::model::DrawingProjection;
using hz::model::ProjectedEdge;
using hz::model::StandardView;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::drawn;
using hz::model::exact::drawnCut;
using hz::model::exact::SectionDrawing;
using hz::topo::Solid;

hz::geo::Frame at(const Vec3& origin, const Vec3& z = {0, 0, 1}, const Vec3& x = {1, 0, 0}) {
    return hz::geo::Frame::fromAxis(origin, z, x);
}

SolidPtr combined(const SolidPtr& a, const SolidPtr& b, BooleanType how) {
    auto made = hz::model::exact::combine(*a, *b, how);
    EXPECT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
    return hz::model::exact::gather(made.bodies);
}

/// The place of @p line at @p t of its curve, or that part of the way from a to b.
Vec2 placeOf(const ProjectedEdge& line, double part) {
    if (line.curve == nullptr) return line.a + (line.b - line.a) * part;
    const Vec3 p = line.curve->evaluate(line.t0 + (line.t1 - line.t0) * part);
    return {p.x, p.y};
}

/// The area that lines @p spacing apart cover.
double areaOf(const SectionDrawing& section, double spacing) {
    double length = 0.0;
    for (const auto& [a, b] : section.hatch) length += (b - a).length();
    return length * spacing;
}

std::vector<ProjectedEdge> roundCut(const SectionDrawing& section) {
    std::vector<ProjectedEdge> lines;
    std::copy_if(section.edges.begin(), section.edges.end(), std::back_inserter(lines),
                 [](const ProjectedEdge& line) { return line.onCut; });
    return lines;
}

TEST(ExactDrawing, ALineIsWhatItIsInTheView) {
    // A cylinder 5 round and 20 high, from the front and from above.
    const SolidPtr part = named(hz::model::exact::makeCylinder(at({1, 2, 3}), 5.0, 20.0));
    const auto above = drawn({part.get()}, DrawingProjection::standardView(StandardView::Top));
    EXPECT_EQ(above.problem, "");
    ASSERT_EQ(above.edges.size(), 2u);  // the upper rim, over the lower one
    for (const ProjectedEdge& rim : above.edges) {
        ASSERT_NE(rim.curve, nullptr);
        ASSERT_EQ(rim.curve->kind(), CurveKind::Circle);
        const auto& circle = static_cast<const CircleCurve&>(*rim.curve);
        EXPECT_NEAR(circle.radius(), 5.0, 1e-12);
        EXPECT_NEAR(rim.t1 - rim.t0, 2.0 * kPi, 1e-12);
        EXPECT_NEAR((rim.a - rim.b).length(), 0.0, 1e-12);
        EXPECT_NEAR((placeOf(rim, 0.5) - rim.a).length(), 10.0, 1e-12);
    }
    EXPECT_NE(above.edges[0].covered, above.edges[1].covered);

    const auto front = drawn({part.get()}, DrawingProjection::standardView(StandardView::Front));
    EXPECT_EQ(front.problem, "");
    // Two rims edge on, the far half of each under the near one, and two outlines.
    ASSERT_EQ(front.edges.size(), 6u);
    for (const ProjectedEdge& line : front.edges) {
        if (line.covered) continue;
        EXPECT_EQ(line.curve, nullptr);
        EXPECT_EQ(line.visibility, ProjectedEdge::Visibility::Visible);
        const bool isOutline = line.kind == ProjectedEdge::Kind::Silhouette;
        EXPECT_NEAR((line.b - line.a).length(), isOutline ? 20.0 : 10.0, 1e-12);
        EXPECT_EQ(line.sourceEdge.tag().find("/outline:") != std::string::npos, isOutline);
    }
}

TEST(ExactDrawing, OnlyExactBodiesAreDrawn) {
    const SolidPtr faceted =
        hz::test::inFacets(*hz::boolean_cases::rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}));
    const SolidPtr exact = named(block({0, 0, 0}, {1, 1, 1}));
    const auto from = DrawingProjection::standardView(StandardView::Front);
    for (const Solid* other : {static_cast<const Solid*>(faceted.get()), (const Solid*)nullptr}) {
        const auto view = drawn({exact.get(), other}, from);
        EXPECT_NE(view.problem, "");
        EXPECT_TRUE(view.edges.empty());
        const auto section = drawnCut({exact.get(), other}, {0, 0, 0.5}, {0, 0, 1}, 0.1);
        EXPECT_NE(section.problem, "");
        EXPECT_TRUE(section.edges.empty());
    }
    EXPECT_NE(drawnCut({exact.get()}, {0, 0, 0.5}, {0, 0, 0}, 0.1).problem, "");
    EXPECT_TRUE(drawn({}, from).edges.empty());
}

TEST(ExactDrawing, ABoxIsCutToARectangle) {
    const SolidPtr part = named(block({0, 0, 0}, {30, 20, 10}));
    const SectionDrawing section = drawnCut({part.get()}, {15, 10, 5}, {1, 0, 0}, 0.5);
    EXPECT_EQ(section.problem, "");
    EXPECT_TRUE(section.cuts);
    // The far face, 20 by 10, lies right behind the cut's outline.
    const auto outline = roundCut(section);
    ASSERT_EQ(outline.size(), 4u);
    double around = 0.0;
    for (const ProjectedEdge& line : outline) {
        around += (line.b - line.a).length();
        EXPECT_NE(line.sourceEdge.tag().find("section/plane"), std::string::npos)
            << line.sourceEdge.tag();
        EXPECT_FALSE(line.covered);
    }
    EXPECT_NEAR(around, 60.0, 1e-9);
    EXPECT_NEAR(areaOf(section, 0.5), 200.0, 5.0);
    for (const auto& [a, b] : section.hatch) {
        EXPECT_NEAR(b.y - a.y, b.x - a.x, 1e-9);  // rising to the right
        EXPECT_GT(b.x, a.x);
        for (const Vec2& end : {a, b}) {
            // Each ends on the outline: 10 either way of the middle, and 5.
            EXPECT_NEAR(std::min(std::abs(std::abs(end.x) - 10.0), std::abs(std::abs(end.y) - 5.0)),
                        0.0, 1e-9);
        }
    }
}

TEST(ExactDrawing, ACylinderIsCutToACircleAnEllipseAndARectangle) {
    const SolidPtr part = named(hz::model::exact::makeCylinder(at({0, 0, 0}), 5.0, 40.0));
    // Square to the axis.
    const SectionDrawing across = drawnCut({part.get()}, {0, 0, 10}, {0, 0, 1}, 0.25);
    ASSERT_EQ(roundCut(across).size(), 1u);
    const ProjectedEdge circle = roundCut(across)[0];
    ASSERT_NE(circle.curve, nullptr);
    ASSERT_EQ(circle.curve->kind(), CurveKind::Circle);
    EXPECT_NEAR(static_cast<const CircleCurve&>(*circle.curve).radius(), 5.0, 1e-9);
    EXPECT_NEAR(areaOf(across, 0.25), 25.0 * kPi, 0.5);
    for (const auto& [a, b] : across.hatch) {
        EXPECT_NEAR(a.length(), 5.0, 1e-9);
        EXPECT_NEAR(b.length(), 5.0, 1e-9);
    }
    // At 60 degrees to the axis's own plane: twice as long as it is wide.
    const Vec3 slant(std::sin(kPi / 3.0), 0.0, std::cos(kPi / 3.0));
    const SectionDrawing slanted = drawnCut({part.get()}, {0, 0, 20}, slant, 0.25);
    ASSERT_EQ(roundCut(slanted).size(), 1u);
    const ProjectedEdge ellipse = roundCut(slanted)[0];
    ASSERT_NE(ellipse.curve, nullptr);
    ASSERT_EQ(ellipse.curve->kind(), CurveKind::Ellipse);
    const auto& round = static_cast<const EllipseCurve&>(*ellipse.curve);
    EXPECT_NEAR(std::max(round.majorRadius(), round.minorRadius()), 10.0, 1e-9);
    EXPECT_NEAR(std::min(round.majorRadius(), round.minorRadius()), 5.0, 1e-9);
    // Along the axis, 3 from it: 8 wide.
    const SectionDrawing along = drawnCut({part.get()}, {0, 3, 0}, {0, -1, 0}, 0.25);
    double around = 0.0;
    for (const ProjectedEdge& line : roundCut(along)) {
        EXPECT_EQ(line.curve, nullptr);
        around += (line.b - line.a).length();
    }
    EXPECT_NEAR(around, 96.0, 1e-9);
    EXPECT_NEAR(areaOf(along, 0.25), 320.0, 5.0);
}

TEST(ExactDrawing, AHoleIsNotHatched) {
    const SolidPtr whole = named(block({-20, -20, 0}, {20, 20, 10}));
    const SolidPtr drill = named(hz::model::exact::makeCylinder(at({0, 0, -5}), 8.0, 20.0));
    const SolidPtr part = combined(whole, drill, BooleanType::Subtract);
    const SectionDrawing section = drawnCut({part.get()}, {0, 0, 5}, {0, 0, 1}, 0.25);
    EXPECT_EQ(roundCut(section).size(), 5u);
    EXPECT_NEAR(areaOf(section, 0.25), 1600.0 - 64.0 * kPi, 10.0);
    for (const auto& [a, b] : section.hatch) {
        const Vec2 along = (b - a) / (b - a).length();
        const double past = std::clamp(-(a.x * along.x + a.y * along.y), 0.0, (b - a).length());
        EXPECT_GT((a + along * past).length(), 8.0 - 1e-9);  // its nearest place to the axis
    }
}

TEST(ExactDrawing, WhatIsHiddenBehindTheCutIsLeftOut) {
    // A block with a hole drilled into its far side, which the cut does not reach.
    const SolidPtr whole = named(block({0, 0, 0}, {40, 40, 40}));
    const SolidPtr drill = named(hz::model::exact::makeCylinder(at({20, 20, -5}), 5.0, 15.0));
    const SolidPtr part = combined(whole, drill, BooleanType::Subtract);
    const SectionDrawing section = drawnCut({part.get()}, {0, 0, 25}, {0, 0, 1}, 1.0);
    EXPECT_EQ(section.problem, "");
    for (const ProjectedEdge& line : section.edges) {
        EXPECT_EQ(line.visibility, ProjectedEdge::Visibility::Visible);
        EXPECT_EQ(line.curve, nullptr) << line.sourceEdge.tag();
    }
    // Cut lower, through the hole, its bottom is seen no more than the rest behind.
    EXPECT_EQ(roundCut(drawnCut({part.get()}, {0, 0, 5}, {0, 0, 1}, 1.0)).size(), 5u);
}

TEST(ExactDrawing, AStepInThePlaneIsNotCut) {
    // A slab 10 high, 0 to 40, with a block on it from 10 to 20, and the plane on top of the slab.
    // The slab's top lies in it and is cut only under the block.
    const SolidPtr slab = named(block({0, 0, 0}, {40, 40, 10}));
    const SolidPtr boss = named(block({10, 10, 5}, {20, 20, 25}));
    const SolidPtr part = combined(slab, boss, BooleanType::Union);
    const SectionDrawing section = drawnCut({part.get()}, {0, 0, 10}, {0, 0, 1}, 0.5);
    EXPECT_EQ(section.problem, "");
    EXPECT_TRUE(section.cuts);
    EXPECT_NEAR(areaOf(section, 0.5), 100.0, 4.0);
    const auto outline = roundCut(section);
    ASSERT_EQ(outline.size(), 4u);
    for (const ProjectedEdge& line : outline) {
        EXPECT_NEAR((line.b - line.a).length(), 10.0, 1e-9);
        for (const Vec2& end : {line.a, line.b}) {
            EXPECT_NEAR(std::abs(end.x - 15.0), 5.0, 1e-9);
            EXPECT_NEAR(std::abs(end.y - 15.0), 5.0, 1e-9);
        }
    }
    // The slab's own top edges are there, but are no part of the cut's outline.
    EXPECT_EQ(section.edges.size(), 8u);

    // The other way up: the block hangs from the slab, whose underside lies in the plane. Looked
    // at from below, the slab is taken away but for nothing, and the block is cut.
    const SectionDrawing under = drawnCut({part.get()}, {0, 0, 10}, {0, 0, -1}, 0.5);
    EXPECT_EQ(under.problem, "");
    EXPECT_NEAR(areaOf(under, 0.5), 100.0, 4.0);
    EXPECT_EQ(roundCut(under).size(), 4u);
    EXPECT_EQ(under.edges.size(), 4u);  // the block's far end lies right behind them
}

TEST(ExactDrawing, APartTooNarrowForALineHasOne) {
    // The two legs of a channel, 1 wide and 3 apart: lines 3 apart pass between them.
    const SolidPtr whole = named(block({0, 0, 0}, {5, 1, 4}));
    const SolidPtr slot = hz::boolean_cases::renamed(block({1, -1, 1}, {4, 2, 5}), "slot");
    const SolidPtr channel = combined(whole, slot, BooleanType::Subtract);
    const SectionDrawing legs = drawnCut({channel.get()}, {2.5, 0.5, 2}, {0, 0, 1}, 3.0);
    EXPECT_EQ(legs.problem, "");
    EXPECT_TRUE(legs.cuts);
    ASSERT_EQ(legs.hatch.size(), 2u);
    for (const auto& [a, b] : legs.hatch) {
        EXPECT_NEAR((b - a).length(), std::sqrt(2.0), 1e-9) << "from corner to corner of one leg";
    }
    EXPECT_GT(std::abs(legs.hatch[0].first.x - legs.hatch[1].first.x), 3.0) << "one in each";

    // A post on a slab, the plane on top of the slab: what is cut is a small part of a face.
    const SolidPtr slab = named(block({0, 0, 0}, {40, 40, 10}));
    const SolidPtr post = hz::boolean_cases::renamed(block({30, 4, 5}, {31, 5, 25}), "post");
    const SolidPtr part = combined(slab, post, BooleanType::Union);
    const SectionDrawing foot = drawnCut({part.get()}, {0, 0, 10}, {0, 0, 1}, 200.0);
    EXPECT_EQ(foot.problem, "");
    EXPECT_TRUE(foot.cuts);
    ASSERT_EQ(foot.hatch.size(), 1u);
    EXPECT_NEAR((foot.hatch[0].second - foot.hatch[0].first).length(), std::sqrt(2.0), 1e-9);
}

TEST(ExactDrawing, AShaftIsCutThroughARoundedHoleAcrossIt) {
    // The outline of the rounding runs along the rounding's own rim for a while.
    const double radius = 15.0, bore = 8.0, round = 2.0;
    const SolidPtr part = hz::view_cases::drilledShaft(40.0, radius, bore, {20.0}, round);
    ASSERT_NE(part, nullptr);
    // Two parts of a disc, beside the hole, each with two corners rounded: a corner is what the
    // hole's wall and the disc's rim make with the lines to the middle of the rounding, more by
    // what of the disc is past a straight line and less by what the rounding leaves.
    const double wide = std::acos(bore / radius);
    const double sides = 2.0 * (radius * radius * wide - bore * radius * std::sin(wide));
    const Vec2 middle(bore + round,
                      std::sqrt(std::pow(radius - round, 2) - std::pow(bore + round, 2)));
    const std::array<Vec2, 4> corner = {Vec2(bore, radius * std::sin(wide)), Vec2(bore, middle.y),
                                        middle, middle * (radius / (radius - round))};
    double cutOff = 0.0;
    for (std::size_t k = 0; k < 4; ++k) cutOff += 0.5 * corner[k].cross(corner[(k + 1) % 4]);
    const double toRim = std::atan2(middle.y, middle.x);
    cutOff += 0.5 * radius * radius * ((wide - toRim) - std::sin(wide - toRim));
    cutOff -= 0.5 * round * round * (kPi - toRim);
    for (const double way : {1.0, -1.0}) {
        const SectionDrawing section = drawnCut({part.get()}, {20, 0, 0}, {way, 0, 0}, 0.25);
        EXPECT_EQ(section.problem, "");
        EXPECT_TRUE(section.cuts);
        EXPECT_NEAR(areaOf(section, 0.25), sides - 4.0 * cutOff, 0.1);
    }
}

TEST(ExactDrawing, APlaneBesideTheBodyCutsNothing) {
    const SolidPtr part = named(block({0, 0, 0}, {10, 10, 10}));
    for (const double z : {10.0, 12.0}) {  // on its top, and above it: all of it is behind
        const SectionDrawing above = drawnCut({part.get()}, {0, 0, z}, {0, 0, 1}, 1.0);
        EXPECT_EQ(above.problem, "");
        EXPECT_FALSE(above.cuts);
        EXPECT_TRUE(above.hatch.empty());
        EXPECT_TRUE(roundCut(above).empty());
        EXPECT_FALSE(above.edges.empty());
    }
    for (const double z : {0.0, -2.0}) {
        const SectionDrawing below = drawnCut({part.get()}, {0, 0, z}, {0, 0, 1}, 1.0);
        EXPECT_EQ(below.problem, "");
        EXPECT_FALSE(below.cuts);
        EXPECT_TRUE(below.edges.empty());
    }
}

TEST(ExactDrawing, SeveralBodiesAreCutEachForItself) {
    const SolidPtr one = named(block({0, 0, 0}, {10, 10, 10}));
    const SolidPtr two = named(block({20, 0, 0}, {30, 10, 10}));
    const SolidPtr low = named(block({40, 0, 0}, {50, 10, 3}));  // all of it behind the plane
    const SolidPtr high = named(block({60, 0, 7}, {70, 10, 10}));
    const SectionDrawing section =
        drawnCut({one.get(), two.get(), low.get(), high.get()}, {0, 0, 5}, {0, 0, 1}, 0.5);
    EXPECT_EQ(section.problem, "");
    EXPECT_NEAR(areaOf(section, 0.5), 200.0, 6.0);
    std::array<int, 4> lines{}, onCut{};
    for (const ProjectedEdge& line : section.edges) {
        ASSERT_LT(line.body, 4u);
        ++lines[line.body];
        onCut[line.body] += line.onCut ? 1 : 0;
    }
    EXPECT_EQ(onCut, (std::array<int, 4>{4, 4, 0, 0}));
    EXPECT_EQ(lines, (std::array<int, 4>{4, 4, 4, 0}));
}

/// Checks each line across the cut against the solid itself: inside between its ends, and at them
/// on the skin; and each line of the outline to be on it too.
void checkCut(const Solid& solid, const SectionDrawing& section, const std::string& what) {
    using namespace hz::model::exact;
    const auto tolerance = hz::math::ModelTolerance::forExtent(boundsOf(solid).diagonal());
    const Operand body = prepare(solid, tolerance);
    const auto [right, up] = DrawingProjection::axes(section.view);
    // A corner where the plane grazes a face may stand off by a few tolerances, its own.
    auto atCorners = tolerance;
    atCorners.linear *= 10.0;
    const auto whereIs = [&, r = right, u = up](const Vec2& p, bool isCorner = false) {
        const Probed probed = pointInSolid(body, section.view.origin + r * p.x + u * p.y,
                                           isCorner ? atCorners : tolerance);
        EXPECT_EQ(probed.problem, "") << what;
        return probed.where;
    };
    for (const auto& [a, b] : section.hatch) {
        EXPECT_EQ(whereIs(a), Where::On) << what;
        EXPECT_EQ(whereIs(b), Where::On) << what;
        for (const double part : {0.21, 0.5, 0.83}) {
            EXPECT_EQ(whereIs(a + (b - a) * part), Where::Inside) << what;
        }
    }
    for (const ProjectedEdge& line : roundCut(section)) {
        for (const double part : {0.0, 0.3, 0.7, 1.0}) {
            EXPECT_EQ(whereIs(placeOf(line, part), part == 0.0 || part == 1.0), Where::On)
                << what << line.sourceEdge.tag();
        }
    }
}

TEST(ExactDrawing, RandomPartsAreCutWhereTheyAre) {
#ifdef NDEBUG
    constexpr int kParts = 200;
#else
    constexpr int kParts = 30;
#endif
    std::mt19937 rng(5);
    int cut = 0;
    int refused = 0;
    for (int k = 0; k < kParts; ++k) {
        const Shape a = hz::boolean_cases::randomShape(rng, static_cast<unsigned>(k), 10.0, 2.0);
        const Shape b =
            hz::boolean_cases::randomShape(rng, static_cast<unsigned>(rng() % 7), 10.0, 6.0);
        const Vec3 normal = hz::boolean_cases::randomDirection(rng);
        const Vec3 from = hz::boolean_cases::randomDirection(rng) * 2.0;
        auto made =
            hz::model::exact::combine(*named(a.made()), *named(b.made()),
                                      k % 2 == 0 ? BooleanType::Union : BooleanType::Subtract);
        if (made.outcome != BooleanOutcome::Made) continue;
        const SolidPtr part = hz::model::exact::gather(made.bodies);
        const SectionDrawing section = drawnCut({part.get()}, from, normal, 0.7);
        const std::string what = "part " + std::to_string(k) + ": ";
        if (section.edges.empty() && !section.problem.empty()) {
            ++refused;
            continue;
        }
        EXPECT_EQ(section.problem, "") << what;
        if (!section.cuts) continue;
        ++cut;
        checkCut(*part, section, what);
    }
    EXPECT_GT(cut, kParts / 2);
    EXPECT_LE(refused, kParts / 50);
}

TEST(ExactDrawing, PartsOnAGridAreCutThroughWhatLiesInThePlane) {
    // Planes through axes, seams, corners and faces, as one cuts a part in the middle.
#ifdef NDEBUG
    constexpr int kParts = 400;
#else
    constexpr int kParts = 60;
#endif
    std::mt19937 rng(1);
    int cut = 0;
    for (int k = 0; k < kParts; ++k) {
        const auto pair = hz::boolean_cases::pairOnGrid(rng);
        const auto how = std::array{BooleanType::Union, BooleanType::Subtract,
                                    BooleanType::Intersect}[rng() % 3];
        const auto axis = rng() % 3;
        const double level = 0.5 * static_cast<double>(rng() % 9) - 2.0;
        const double way = rng() % 2 == 0 ? 1.0 : -1.0;
        auto made = hz::model::exact::combine(*named(pair.a.made()), *named(pair.b.made()), how);
        if (made.outcome != BooleanOutcome::Made) continue;
        const SolidPtr part = hz::model::exact::gather(made.bodies);
        const Vec3 normal = Vec3(axis == 0 ? way : 0.0, axis == 1 ? way : 0.0, axis == 2 ? way : 0);
        const SectionDrawing section = drawnCut({part.get()}, normal * level, normal, 0.13);
        EXPECT_EQ(section.problem, "") << "part " << k;
        if (!section.cuts) continue;
        ++cut;
        checkCut(*part, section, "part " + std::to_string(k) + ": ");
    }
    EXPECT_GT(cut, kParts / 4);
}

TEST(ExactDrawing, LoftsAndSweepsAreCutWhereTheyAre) {
#ifdef NDEBUG
    constexpr std::size_t kEach = 1;
#else
    constexpr std::size_t kEach = 3;  // every third: a debug build is slow
#endif
    std::size_t cut = 0;
    const auto parts = hz::swept_cases::allParts(10.0);
    for (std::size_t i = 0; i < parts.size(); i += kEach) {
        const auto& part = parts[i];
        std::string why;
        const SolidPtr solid = part.made(why);
        if (solid == nullptr) continue;  // a case that is refused
        const auto box = hz::model::exact::boundsOf(*solid);
        const Vec3 off = box.center() + Vec3(0.013, 0.007, 0.011) * box.diagonal();
        const SectionDrawing section =
            drawnCut({solid.get()}, off, {0.3, -0.8, 0.52}, 0.04 * box.diagonal());
        EXPECT_EQ(section.problem, "") << part.name;
        if (!section.cuts) continue;
        ++cut;
        checkCut(*solid, section, part.name);
    }
    EXPECT_GT(cut, 50 / kEach);
}

}  // namespace
