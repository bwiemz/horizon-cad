// Blends of several edges at once that must keep each other apart: edges of two bodies in one
// place, corners made in one step after another, sizes that differ; and the same blends far from
// the origin, small and large.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendDraft.h"
#include "ExactBlendOracle.h"
#include "ExactBlendResults.h"
#include "ExactBooleanResults.h"
#include "ExactShapes.h"
#include "SplineSolids.h"
#include "exactboolean/Work.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace {

using namespace hz::blend_cases;
using namespace hz::blend_cases::detail;
using hz::boolean_cases::block;
using hz::boolean_cases::measure;
using hz::boolean_cases::pin;
using hz::boolean_cases::renamed;
using hz::math::Mat4;
using hz::model::BooleanType;
using hz::model::exact::BlendEdge;

const double kSquare = 1.0 - kPi / 4.0;  // what a round of radius 1 takes of a square corner

double volumeOf(const BlendResult& result) {
    double all = 0.0;
    for (const auto& body : result.bodies) all += measure(*body).volume;
    return all;
}

/// The edge of @p part that a feature @p of has made and whose middle is at @p at.
hz::topo::TopologyID ofFeature(const hz::topo::Solid& part, std::string_view of, const Vec3& at) {
    for (const hz::topo::Edge& edge : part.edges()) {
        if (!edge.alive || edge.topoId.tag().rfind(of, 0) != 0) continue;
        const double middle = 0.5 * (edge.curveStart + edge.curveEnd);
        if (edge.exactCurve->evaluate(middle).distanceTo(at) < 1e-6) return edge.topoId;
    }
    ADD_FAILURE() << "no edge of " << of << " there";
    return {};
}

/// Expects what @p asked makes of @p part to be sound and in its place, and @p change more than it.
void expectChange(const hz::topo::Solid& part, const Asked& asked, double change) {
    const BlendResult result = asked.of(part);
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    for (const auto& body : result.bodies) EXPECT_TRUE(body->isValid()) << body->validationReport();
    const double before = measure(part).volume;
    EXPECT_NEAR(volumeOf(result) - before, change, 1e-9 * before);
    std::mt19937 rng(7);
    EXPECT_EQ(wrongWith(part, asked, result, rng, 500), "");
}

/// A step 4 high and 4 deep, 8 long: its inner edge is at (10, y, 6).
SolidPtr step() {
    return alongY("l", {{0, 0}, {14, 0}, {14, 6}, {10, 6}, {10, 10}, {0, 10}}, 8);
}

Asked rounds(const hz::topo::Solid& part, const std::vector<Rounded>& edges) {
    Asked asked;
    for (const Rounded& each : edges) {
        asked.edges.push_back({edgeAt(part, each.on).topoId, each.radius});
    }
    return asked;
}

// ---- Edges in one place

// Two bodies that touch along an edge of the one. In the second of the steps a blend with an inner
// corner takes, the edges are looked for again: the other body's lies there too.
TEST(ExactBlendMany, OfABodyWhoseEdgeAnotherTouches) {
    const SolidPtr one = step();
    const SolidPtr two = upright("b", rectangle({-6, -2}, {0, 10}), 10, 6);
    for (const bool swapped : {false, true}) {
        SCOPED_TRACE(swapped);
        const auto joined = hz::model::exact::combine(swapped ? *two : *one, swapped ? *one : *two,
                                                      BooleanType::Union);
        ASSERT_EQ(joined.bodies.size(), 2u) << joined.reason;
        const SolidPtr part = hz::model::exact::gather(joined.bodies);
        const BlendEdge touched{ofFeature(*part, "l/", {0, 4, 10}), 1.0};
        Asked asked;
        asked.edges = {touched};
        expectChange(*part, asked, -8 * kSquare);

        // The inner corner of the step at y = 8, all by one ball but the inner edge.
        Asked corner;
        corner.edges = {{ofFeature(*part, "l/", {10, 8, 8}), 0.5},
                        {ofFeature(*part, "l/", {12, 8, 6}), 0.5},
                        {ofFeature(*part, "l/", {10, 4, 6}), 1.0}};
        const BlendResult alone = corner.of(*part);
        ASSERT_EQ(alone.outcome, BooleanOutcome::Made) << alone.reason;
        const double change = volumeOf(alone) - measure(*part).volume;
        EXPECT_GT(change, 1.0);
        corner.edges.push_back(touched);
        expectChange(*part, corner, change - 8 * kSquare);
        for (const auto& body : corner.of(*part).bodies) {
            const double volume = measure(*body).volume;
            if (volume < 500) {
                EXPECT_NEAR(volume, 12 * 6 * 6, 1e-9);  // the other body, as it was
            }
        }
    }
}

// Two posts on a plate that touch along an upright edge, the one 4 higher.
TEST(ExactBlendMany, OfTwoPostsThatTouchAlongAnEdge) {
    const SolidPtr plate = upright("plate", rectangle({0, 0}, {30, 20}), 0, 5);
    const SolidPtr low = upright("u", rectangle({2, 2}, {10, 10}), 5, 10);
    const SolidPtr high = upright("v", rectangle({10, 10}, {18, 18}), 5, 14);
    for (const bool swapped : {false, true}) {
        SCOPED_TRACE(swapped);
        const SolidPtr with = one(plate, swapped ? high : low, BooleanType::Union);
        const SolidPtr part = one(with, swapped ? low : high, BooleanType::Union);
        const std::vector<Rounded> corner = {{{10, 6, 5}, 1}, {{6, 2, 5}, 1}, {{10, 2, 10}, 2}};
        const Asked alone = rounds(*part, corner);
        const BlendResult made = alone.of(*part);
        ASSERT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
        const double change = volumeOf(made) - measure(*part).volume;
        std::mt19937 rng(7);
        EXPECT_EQ(wrongWith(*part, alone, made, rng, 500), "");
        // The high one's edge is cut in two where the low one ends: each half carries on to the
        // other.
        for (const double z : {10.0, 17.0}) {
            Asked asked;
            asked.edges = {{ofFeature(*part, "v/", {10, 10, z}), 1.0}};
            expectChange(*part, asked, -14 * kSquare);
            asked.edges.insert(asked.edges.end(), alone.edges.begin(), alone.edges.end());
            expectChange(*part, asked, change - 14 * kSquare);
        }
        Asked asked;
        asked.edges = {{ofFeature(*part, "u/", {10, 10, 10}), 1.0}};
        expectChange(*part, asked, -10 * kSquare);
    }
}

// Two posts whose top corners are in one place, each with all three of its edges there rounded.
TEST(ExactBlendMany, OfTwoCornersInOnePlace) {
    const SolidPtr one = upright("u", rectangle({2, 2}, {10, 10}), 5, 10);
    const SolidPtr two = upright("v", rectangle({10, 10}, {18, 18}), 5, 10);
    const auto joined = hz::model::exact::combine(*one, *two, BooleanType::Union);
    ASSERT_EQ(joined.outcome, BooleanOutcome::Made) << joined.reason;
    const SolidPtr part = hz::model::exact::gather(joined.bodies);
    Asked asked;
    asked.edges = {{ofFeature(*part, "u/", {10, 10, 10}), 1.0},
                   {ofFeature(*part, "u/", {6, 10, 15}), 1.0},
                   {ofFeature(*part, "u/", {10, 6, 15}), 1.0}};
    // Each edge up to a ball's radius from the corner, and there what an eighth of a ball leaves.
    const double each = -((9 + 7 + 7) * kSquare + 1 - kPi / 6);
    expectChange(*part, asked, each);
    asked.edges.push_back({ofFeature(*part, "v/", {10, 10, 10}), 1.0});
    asked.edges.push_back({ofFeature(*part, "v/", {14, 10, 15}), 1.0});
    asked.edges.push_back({ofFeature(*part, "v/", {10, 14, 15}), 1.0});
    expectChange(*part, asked, 2 * each);
    std::vector<std::string> corners;
    for (const auto& body : asked.of(*part).bodies) {
        for (const hz::topo::Face& face : body->faces()) {
            const std::string name = face.topoId.tag();
            if (face.alive && name.rfind("f/blend/corner:", 0) == 0) corners.push_back(name);
        }
    }
    ASSERT_EQ(corners.size(), 2u);
    EXPECT_NE(corners[0], corners[1]);
}

// ---- Corners where one edge turns in

// The rounds of the two that stick out go on over the inner one's, however much larger that is, at
// either end of the step: at once as one after the other.
TEST(ExactBlendMany, RoundAnInnerCornerAtEitherEnd) {
    const SolidPtr part = step();
    for (const double outer : {0.1, 0.3, 1.0}) {
        for (const double inner : {0.05, 1.9, 2.0, 2.5, 3.0, 3.4, 3.6, 3.8}) {
            if (outer + inner > 3.95) continue;
            for (const double y : {0.0, 8.0}) {
                SCOPED_TRACE(testing::Message() << outer << ", inner " << inner << " at " << y);
                const Asked asked =
                    rounds(*part, {{{10, y, 8}, outer}, {{12, y, 6}, outer}, {{10, 4, 6}, inner}});
                const BlendResult result = asked.of(*part);
                ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
                std::mt19937 rng(7);
                EXPECT_EQ(wrongWith(*part, asked, result, rng, 300), "");
                if (inner < 2.0 * outer) continue;  // a ball that large does not go over it
                const SolidPtr first = expectOne(rounded(*part, {{{10, 4, 6}, inner}}));
                ASSERT_NE(first, nullptr);
                const double high = 0.5 * (6.0 + inner + 10.0);
                const SolidPtr then = expectOne(rounded(*first, {{{10, y, high}, outer}}));
                ASSERT_NE(then, nullptr);
                EXPECT_NEAR(volumeOf(result), measure(*then).volume, 1e-8);
            }
        }
    }
}

// ---- Sizes that are said to fit

// What is said to fit is made: of blends in several steps, three at a corner, and sizes past all
// reason.
TEST(ExactBlendMany, ASizeThatIsSaidIsMade) {
    const SolidPtr part = step();
    int refused = 0;
    const auto check = [&](const Asked& asked) {
        const BlendResult result = asked.of(*part);
        if (result.outcome == BooleanOutcome::Made) return;
        ++refused;
        const double size = asked.round ? asked.edges.front().radius : asked.onLeft;
        const double fits = fittingOf(expectRefused(result));
        ASSERT_GT(fits, 0.0) << result.reason;
        ASSERT_LT(fits, size) << result.reason;
        const BlendResult less = scaled(asked, fits / size).of(*part);
        EXPECT_EQ(less.outcome, BooleanOutcome::Made) << result.reason << "\n" << less.reason;
    };
    for (const double radius : {1.0, 1.95, 2.2, 2.5, 3.0, 3.4, 1e3}) {
        SCOPED_TRACE(radius);
        check(rounds(*part, {{{10, 4, 6}, radius},
                             {{10, 0, 8}, radius},
                             {{12, 0, 6}, radius},
                             {{10, 4, 10}, radius},
                             {{5, 0, 10}, radius}}));
        for (const bool round : {false, true}) {
            Asked three = rounds(
                *part,
                {{{14, 4, 0}, 2 * radius}, {{14, 0, 3}, 2 * radius}, {{7, 0, 0}, 2 * radius}});
            three.round = round;
            if (!round) three.onLeft = three.onRight = 2 * radius;
            check(three);
        }
    }
    for (const double radius : {1e9, 1e12, 1e18}) {
        SCOPED_TRACE(radius);
        check(rounds(*part, {{{14, 4, 0}, radius}}));
    }
    EXPECT_GT(refused, 10);
}

// What two rings have in common, a slip with a sharp edge all round and a neck in the middle, whole
// and with a piece off either end, so that the edge has ends: a ball that does not go through the
// neck turns back there, and on along the other side of it. That is not all of the edge. (All that
// is beyond the neck was once cut off, and nothing said.)
class ExactBlendNeck : public ::testing::TestWithParam<int> {
protected:
    void SetUp() override {
        using hz::geo::Frame;
        using hz::model::exact::makeTorus;
        const Frame thin =
            Frame::fromAxis({0.34109, -2.9616, -3.919}, Vec3(0.9503, 0.05689, -0.3061));
        const Frame thick =
            Frame::fromAxis({0.26242, -3.7684, -0.070516}, Vec3(0.4918, 0.6856, 0.5367));
        part_ = one(renamed(makeTorus(thin, 3.559, 0.73148), "a"),
                    renamed(makeTorus(thick, 3.1114, 1.4473), "b"), BooleanType::Intersect);
        ASSERT_NE(part_, nullptr);
        if (GetParam() != 0) {
            const double from = GetParam() == 1 ? -25.4617 : -0.547;
            const Frame at = Frame::fromAxis({-10, from, -10}, Vec3(0, 0, 1));
            part_ = one(part_, renamed(hz::model::exact::makeBox(at, 20, 20, 20), "c"),
                        BooleanType::Subtract);
            ASSERT_NE(part_, nullptr);
        }
        for (const hz::topo::Edge& edge : part_->edges()) {
            if (!edge.alive || isSmooth(edge)) continue;
            if (edge.topoId.tag().find("a/patch|b/patch") != std::string::npos) edge_ = &edge;
        }
        ASSERT_NE(edge_, nullptr);
    }

    Asked round(double radius) const {
        Asked asked;
        asked.edges.push_back({edge_->topoId, radius});
        asked.onLeft = asked.onRight = radius;
        return asked;
    }

    void expectMade(double radius) const {
        const Asked asked = round(radius);
        const BlendResult made = asked.of(*part_);
        ASSERT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
        EXPECT_GT(volumeOf(made), 0.99 * measure(*part_).volume);
        std::mt19937 rng(7);
        EXPECT_EQ(wrongWith(*part_, asked, made, rng, 300), "");
    }

    SolidPtr part_;
    const hz::topo::Edge* edge_ = nullptr;
};

TEST_P(ExactBlendNeck, IsNotTakenForAnEndOfTheEdge) {
    expectMade(0.02);
    for (const double radius : {0.04, 0.144}) {
        SCOPED_TRACE(radius);
        EXPECT_NEAR(fittingOf(expectRefused(round(radius).of(*part_))), 0.0225, 1e-3);
    }
    expectMade(0.0224);
}

// What measures these blends is to know, all along the edge, what a ball takes and what not, for
// one too large for the neck as well: where it does not, all is taken to be well.
TEST_P(ExactBlendNeck, IsKnownOnBothItsSides) {
    const auto tolerance = hz::topo::exactTolerance(*part_);
    const double near = 20.0 * tolerance.linear;
    const hz::model::exact::Operand laid = hz::model::exact::prepare(*part_, tolerance);
    for (const double radius : {0.02, 0.04}) {
        SCOPED_TRACE(radius);
        std::optional<Blended> blend = Blended::of(*edge_, true, radius, radius);
        ASSERT_TRUE(blend.has_value());
        blend->part = &laid;
        blend->tolerance = tolerance;
        constexpr int kPlaces = 40;
        int known = 0;
        for (int i = 2; i <= kPlaces - 2; ++i) {
            SCOPED_TRACE(i);
            const double t =
                edge_->curveStart + (edge_->curveEnd - edge_->curveStart) * i / kPlaces;
            const Vec3 on = edge_->exactCurve->evaluate(t);
            for (const Blended::Section& section : blend->through(on)) {
                if (section.on.distanceTo(on) > near) continue;
                const Vec3 centre = section.at;
                const Vec3 way = (on - centre).normalized();
                const Vec3 between = (on + centre + way * radius) * 0.5;  // the edge and the ball
                const Blended::Holds held = blend->holds(between, near);
                if (radius < 0.0225) {
                    EXPECT_EQ(held, Blended::Holds::Yes);
                } else {  // by the neck another ball may be there
                    EXPECT_NE(held, Blended::Holds::Unsure);
                }
                EXPECT_EQ(blend->holds(centre, near), Blended::Holds::No);
                ++known;
                break;
            }
        }
        EXPECT_GE(known, radius < 0.0225 ? kPlaces - 3 : kPlaces / 2);
    }
}

INSTANTIATE_TEST_SUITE_P(Slips, ExactBlendNeck, ::testing::Range(0, 3));

/// A slot 6 high, 12 long and 8 wide whose round ends set out from its straight sides @p off, in
/// radians, off their way: out over them where that is more than 0.
SolidPtr slotOff(double off) {
    using hz::draft::DraftArc;
    using hz::draft::DraftLine;
    const double out = 4 * std::tan(off);
    const double radius = std::hypot(4, out);
    const double turn = std::atan2(4, -out);
    const Profile outline = {
        std::make_shared<DraftLine>(Vec2(0, -4), Vec2(12, -4)),
        std::make_shared<DraftArc>(Vec2(12 + out, 0), radius, -turn, turn),
        std::make_shared<DraftLine>(Vec2(12, 4), Vec2(0, 4)),
        std::make_shared<DraftArc>(Vec2(-out, 0), radius, kPi - turn, kPi + turn)};
    return upright("slot", outline, 0, 6);
}

// An edge that is all but smoothly followed by the next ends there, as at any corner, and two such
// meet at a mitre, though their blends are one to within the tolerance for much farther than that
// is long.
TEST(ExactBlendMany, AnEdgeThatIsAllButSmoothlyFollowed) {
    for (const double off : {1e-5, 1e-4, 1e-3, 1e-2, -1e-5, -1e-3}) {
        const SolidPtr part = slotOff(off);
        for (const bool isRound : {true, false}) {
            for (const bool isAll : {false, true}) {
                SCOPED_TRACE(std::to_string(off * 1e5) + "e-5" + (isRound ? ", round" : ", bevel") +
                             (isAll ? ", all" : ", one"));
                hz::blend_cases::Asked asked;
                asked.round = isRound;
                asked.onLeft = asked.onRight = 1.0;
                for (const hz::topo::Edge& edge : part->edges()) {
                    const Vec3 middle =
                        edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
                    if (std::abs(middle.z - 6) > 1e-6) continue;
                    if (!isAll && middle.distanceTo({6, -4, 6}) > 1e-3) continue;
                    asked.edges.push_back({edge.topoId, 1.0});
                }
                ASSERT_EQ(asked.edges.size(), isAll ? 4U : 1U);
                BlendResult result = asked.of(*part);
                ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
                std::mt19937 rng(1);
                EXPECT_EQ(hz::blend_cases::wrongWith(*part, asked, result, rng, 20), "");
                EXPECT_TRUE(measure(*expectOne(std::move(result))).volume > 0);
            }
        }
    }
}

// One that cannot be told from a smooth one, nor known to be it, is not gone on over, nor ended at:
// what is said is that, and no size.
TEST(ExactBlendMany, AnEdgeThatMayBeSmoothlyFollowed) {
    for (const double off : {1e-6, -1e-6}) {
        SCOPED_TRACE(off * 1e6);
        const SolidPtr part = slotOff(off);
        const std::string why = expectRefused(rounded(*part, {{{6, -4, 6}, 1}}));
        EXPECT_NE(why.find("smooth"), std::string::npos) << why;
        EXPECT_EQ(fittingOf(why), 0.0) << why;
    }
}

// Each size that is tried for what would fit is a blend of its own, and one of a ring and a rod
// that all but touch along their edge can take a second. The search ends once they have cost so
// much, by what is counted and not by the clock: what is said is the same everywhere.
TEST(ExactBlendMany, ASizeThatFitsIsSoughtInSoMuchWork) {
    using hz::geo::Frame;
    using hz::model::exact::workSoFar;
    const Frame ring =
        Frame::fromAxis({-2.4855, -0.0048755, 0.80763}, Vec3(-0.8564, 0.01069, -0.5163));
    const Frame rod = Frame::fromAxis({1.425, 1.0819, -2.6941}, Vec3(0.3041, -0.34, -0.8899));
    const SolidPtr part = one(renamed(hz::model::exact::makeTorus(ring, 2.8928, 1.1582), "a"),
                              renamed(hz::model::exact::makeCylinder(rod, 2.8898, 3.4903), "b"),
                              BooleanType::Intersect);
    std::size_t most = 0;
    int refused = 0;
    for (const hz::topo::Edge& edge : part->edges()) {
        if (!edge.alive || isSmooth(edge)) continue;
        const std::size_t before = workSoFar();
        expectRefused(hz::model::exact::fillet(*part, {{edge.topoId, 0.0836142, {}}}, "round"));
        most = std::max(most, workSoFar() - before);
        ++refused;
    }
    EXPECT_EQ(refused, 3);
    EXPECT_GT(most, 5'000'000u) << "none of them is a costly one";
    EXPECT_LT(most, 30'000'000u);
}

// Pairs of faces that are looked at and found apart are soon done, and are not to use up what the
// search may take: of a plate with 49 holes no rim was told what would fit, after a tenth of a
// second. Places on B-splines are what takes the time: the rims of a bore through a waved wall took
// 5 to 10 s to be refused.
TEST(ExactBlendMany, TheSearchTakesAsLongWhateverThePartIsMadeOf) {
    using hz::model::exact::workSoFar;
    constexpr int kRow = 7;
    SolidPtr plate = renamed(block({0, 0, 0}, {20.0 * kRow, 20.0 * kRow, 10}), "plate");
    for (int i = 0; i < kRow * kRow; ++i) {
        const Vec3 at(10 + 20 * (i % kRow), 10 + 20 * (i / kRow), -1);
        const SolidPtr hole = renamed(pin(at, 5, 12), "hole" + std::to_string(i));
        plate = one(plate, hole, BooleanType::Subtract);
    }
    std::vector<hz::model::exact::BlendEdge> rims;
    for (const hz::topo::Edge& edge : plate->edges()) {
        const bool isRound = edge.exactCurve->kind() == hz::geo::CurveKind::Circle;
        if (isRound && edge.halfEdge->origin->point.z > 5) rims.push_back({edge.topoId, 5.5, {}});
    }
    ASSERT_EQ(rims.size(), static_cast<std::size_t>(kRow * kRow));
    EXPECT_NEAR(fittingOf(expectRefused(hz::model::exact::fillet(*plate, rims, "round"))), 5.0,
                0.05);

    std::vector<Vec2> ring;
    for (int i = 0; i < 16; ++i) {
        const double out = i % 2 == 0 ? 24 : 30;
        ring.push_back({out * std::cos(kPi * i / 8), out * std::sin(kPi * i / 8)});
    }
    SolidPtr waved = hz::spline_solids::smoothPrism(ring, 0, 20, "waved");
    hz::model::nameEdgesLogically(*waved);
    const auto along = hz::geo::Frame::fromAxis(Vec3(0, -50, 10), Vec3(0.1, 1, 0.05));
    const SolidPtr bore = renamed(hz::model::exact::makeCylinder(along, 6, 100), "bore");
    waved = one(waved, bore, BooleanType::Subtract);
    rims.clear();
    for (const hz::topo::Edge& edge : waved->edges()) {
        if (edge.exactCurve->kind() == hz::geo::CurveKind::Intersection) {
            rims.push_back({edge.topoId, 3.0, {}});
        }
    }
    ASSERT_EQ(rims.size(), 2u);
    const std::size_t before = workSoFar();
    expectRefused(hz::model::exact::fillet(*waved, rims, "round"));
    EXPECT_LT(workSoFar() - before, 30'000'000u);
}

/// The outline of a polygon of @p n sides, its corners @p out from its middle and rounded by
/// @p round.
Profile roundedPolygon(int n, double out, double round) {
    const double half = kPi / n;
    const auto corner = [&](int k) {
        return Vec2(out * std::cos(2 * half * k), out * std::sin(2 * half * k));
    };
    Profile outline;
    for (int k = 0; k < n; ++k) {
        const Vec2 from = corner(k);
        const Vec2 to = corner(k + 1);
        const Vec2 cut = (to - from) * (round * std::tan(half) / (to - from).length());
        outline.push_back(std::make_shared<hz::draft::DraftLine>(from + cut, to - cut));
        const double middle = 2 * half * (k + 1);
        outline.push_back(std::make_shared<hz::draft::DraftArc>(
            to * (1 - round / std::cos(half) / out), round, middle - half, middle + half));
    }
    return outline;
}

// A rim over many spline faces, each going over smoothly into the next: the round of one only just
// touches the wall of the next where they meet, and to find that as if they might cross failed for
// some shapes ("a branch cannot be followed past").
TEST(ExactBlendMany, ARimOverManySplineFaces) {
    const int sides = 20;
    const double out = 40;
    const double round = 2;
    const double radius = 0.25;
    const double half = kPi / sides;
    const SolidPtr many = asSplines(upright("plate", roundedPolygon(sides, out, round), 0, 6));
    const Vec3 middle(out / 2 * (1 + std::cos(2 * half)), out / 2 * std::sin(2 * half), 6);
    const SolidPtr after = expectOne(rounded(*many, {{middle, radius}}));
    const double straight = 2 * sides * (out * std::sin(half) - round * std::tan(half));
    const Sliver s = sliverOf(Blend::Fillet, radius);
    const double off = straight * s.area + 2 * kPi * (round * s.area - s.moment);
    EXPECT_NEAR(measure(*many).volume - measure(*after).volume, off, 1e-6 * off);
    // As large as the round corners it goes over, and no more.
    const SolidPtr part = asSplines(upright("plate", roundedPolygon(4, 10, 2), 0, 6));
    const Vec3 on(5, 5, 6);
    EXPECT_NEAR(fittingOf(expectRefused(rounded(*part, {{on, 2.5}}))), 2.0, 0.01);
}

// ---- Balls that would run into a bore

// A hole's rim whose round breaks into a bore across beside it, and that bore's own rims: refused,
// whatever surfaces were thrown away and made again in between. (What two of them had been found to
// do where they touch was once remembered by where they were kept.)
TEST(ExactBlendMany, ARimBesideABoreIsRefusedEachTime) {
    for (const bool mirrored : {false, true}) {
        const double x = mirrored ? -12.3 : 12.3;
        const double turn = mirrored ? 3 * kPi / 4 : kPi / 4;
        const Vec2 centre(x, -2.3);
        const Profile halves = {
            std::make_shared<hz::draft::DraftArc>(centre, 1.5, turn, turn + kPi),
            std::make_shared<hz::draft::DraftArc>(centre, 1.5, turn + kPi, turn + 2 * kPi)};
        std::string why;
        const SolidPtr bore =
            renamed(hz::model::exact::extrude(
                        halves, hz::draft::SketchPlane({0, -35, 0}, {0, -1, 0}, {1, 0, 0}),
                        {0, 1, 0}, 70, "x", &why),
                    "bore");
        ASSERT_NE(bore, nullptr) << why;
        const SolidPtr block =
            renamed(hz::model::exact::makeBlock({-30, -30, -20}, {30, 30, 0}), "block");
        const SolidPtr part =
            one(one(block, bore, BooleanType::Subtract),
                upright("hole", circle({0, 0}, 10), -25, 30), BooleanType::Subtract);
        const auto onBore = [&](double y) {
            return Vec3(x + 1.5 * std::cos(turn + 1), y, -2.3 + 1.5 * std::sin(turn + 1));
        };
        const Vec3 top(10 * std::cos(2.0), 10 * std::sin(2.0), 0);
        for (const double rim : {0.3, 0.2, 0.15}) {
            for (int more = 0; more < 4; ++more) {
                SCOPED_TRACE(testing::Message() << mirrored << ' ' << rim << ' ' << more);
                std::vector<Rounded> edges = {{onBore(30), rim}, {onBore(-30), rim}, {top, 5}};
                const Vec3 upright[] = {{-30, -30, -10}, {30, 30, -10}, {30, -30, -10}};
                for (int k = 0; k < more; ++k) edges.push_back({upright[k], 0.5 + 0.1 * k});
                expectRefused(rounds(*part, edges).of(*part));
            }
        }
    }
}

// ---- Far from the origin, small and large

// A box whose sides lean, blended all round its top, over the slanted rounds of its uprights: what
// is made of it is the same wherever it stands and however large it is.
TEST(ExactBlendMany, OfABoxAnywhereAndOfAnySize) {
    for (const double lean : {0.05, 0.2, 1.0}) {
        const DraftedBox box{40.0, 10.0, lean, 2.0};
        const SolidPtr part = drafted(box);
        ASSERT_NE(part, nullptr);
        const Vec3 on(20, lean * 10, 10);
        for (const bool round : {true, false}) {
            Asked asked = rounds(*part, {{on, 0.5}});
            asked.round = round;
            if (!round) asked.onLeft = asked.onRight = 0.5;
            const double change = round ? box.rounded(0.5, true) : box.bevelled(0.5, true);
            const auto check = [&](const Mat4& to, double size) {
                std::string why;
                const auto there = hz::model::Pattern::transformed(*part, to, &why);
                ASSERT_NE(there, nullptr) << why;
                const BlendResult made = scaled(asked, size).of(*there);
                ASSERT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
                const double taken = measure(*there).volume - volumeOf(made);
                EXPECT_NEAR(taken / (size * size * size), change, 1e-4 * change);
            };
            for (const double far : {0.0, 1e3, 1e4, 1e5}) {
                SCOPED_TRACE(testing::Message() << lean << ", " << round << ", " << far << " off");
                check(Mat4::translation({0.5 * far, -0.3 * far, 0.8 * far}), 1.0);
            }
            for (const double size : {1e-3, 1e-2, 1e2, 1e4}) {
                SCOPED_TRACE(testing::Message() << lean << ", " << round << ", by " << size);
                check(Mat4::scale({size, size, size}), size);
            }
        }
    }
}

}  // namespace
