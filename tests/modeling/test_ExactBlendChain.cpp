// Exact fillets and chamfers along edges that carry on smoothly from one another (stage 6): one
// blend all along them, over arcs and lines, closed or from wall to wall.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendRandom.h"
#include "ExactBlendResults.h"
#include "ExactBooleanResults.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using hz::boolean_cases::measure;

std::set<std::string> facesOf(const hz::topo::Solid& part) {
    std::set<std::string> names;
    for (const auto& face : part.faces()) names.insert(face.topoId.tag());
    return names;
}

// ---- Of every shape

/// Of which kind chained() makes it, and how it is blended.
using Along = std::tuple<int, Blend>;
class ExactBlendAlongOf : public ::testing::TestWithParam<Along> {};

/// How far a bevel is from the edge on the level face and on the wall: whichever is on the left of
/// the edge at @p on.
BlendResult bevelledRim(const hz::topo::Solid& part, const Vec3& on, double level, double wall) {
    const hz::topo::Face& left = *edgeAt(part, on).halfEdge->face;
    const Vec2 uv = left.exactSurface->invert(on);
    const bool levelOnLeft = std::abs(left.exactSurface->normal(uv.x, uv.y).z) > 0.5;
    return bevelled(part, {on}, levelOnLeft ? level : wall, levelOnLeft ? wall : level);
}

/// Rims and feet of posts and pockets with random outlines, of arcs and lines, some in two pieces:
/// from any one edge the blend goes along all that carry on from it, with one face for each that
/// lies on a surface of its own, and takes off or adds what its section sweeps. One too large is
/// refused, and says what fits: and that does.
TEST_P(ExactBlendAlongOf, IsTheSectionAllAlong) {
    const auto [kind, blend] = GetParam();
    const bool round = blend == Blend::Fillet;
    Random random(14);
    int made = 0, closed = 0, open = 0, back = 0;
    for (int i = 0; i < 16; ++i) {
        SCOPED_TRACE(i);
        const Chained chain = chained(random, kind);
        const double most = std::min(chain.least, 2.5);
        double level = random.oneIn(5) ? most : most * random.between(0.05, 1.1);
        double wall = round || random.oneIn(2) ? level : most * random.between(0.05, 1.1);
        const auto which = static_cast<std::size_t>(
            random.between(0, static_cast<double>(chain.on.size()) - 1e-6));
        const auto blended = [&] {
            return round ? rounded(*chain.part, {{chain.on[which], level}})
                         : bevelledRim(*chain.part, chain.on[which], level, wall);
        };
        BlendResult result = blended();
        if (result.outcome != BooleanOutcome::Made) {
            const std::string why = expectRefused(result);
            // Two are said left first. In the same proportion, so that the less of them does.
            double left = fittingOf(why);
            ASSERT_GT(left, 0.0) << why;
            if (level != wall) {
                const std::size_t second = why.rfind(" and ");
                left = std::min(left, std::stod(why.substr(second + 5)));
            }
            const double less = left / std::min(level, wall);
            EXPECT_LT(less, 1.0);
            level *= less;
            wall *= less;
            result = blended();
        }
        EXPECT_EQ(result.followed.size() + 1, chain.on.size());
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        ++made;
        ++(chain.closes ? closed : chain.meetsItself ? back : open);
        EXPECT_EQ(after->faceCount(), chain.part->faceCount() + chain.bands);
        const Sliver ball = sliverOf(Blend::Fillet, level);
        const double area = round ? ball.area : level * wall / 2;
        const double moment = round ? ball.moment : area * level / 3;
        const double before = measure(*chain.part).volume;
        EXPECT_NEAR(measure(*after).volume,
                    before + (chain.convex ? -1 : 1) * chain.volume(area, moment), 1e-10 * before);
    }
    EXPECT_GE(made, 6);
    EXPECT_GE(closed, 2);
    EXPECT_GE(open, 2);
    EXPECT_GE(back, 2);
}

std::string nameOf(const ::testing::TestParamInfo<Along>& given) {
    const std::vector<std::string> kinds = {"ARim", "APocketsRim", "AFoot", "APocketsFloor"};
    const auto [kind, blend] = given.param;
    return kinds.at(static_cast<std::size_t>(kind)) +
           (blend == Blend::Fillet ? "Rounded" : "Bevelled");
}

INSTANTIATE_TEST_SUITE_P(Random, ExactBlendAlongOf,
                         ::testing::Combine(::testing::Values(0, 1, 2, 3),
                                            ::testing::Values(Blend::Fillet, Blend::Chamfer)),
                         nameOf);

// ---- One edge of several

/// Any one of a slot's four edges, or all of them in any order, is one part to the last name.
TEST(ExactBlendAlong, AnyEdgeOfASlotIsAllOfThem) {
    const SolidPtr part = named("SlotRimFillet").part();
    std::vector<Vec3> rim = {{6, -4, 6}, {16, 0, 6}, {6, 4, 6}, {-4, 0, 6}};
    const SolidPtr all =
        expectOne(rounded(*part, {{rim[0], 1}, {rim[1], 1}, {rim[2], 1}, {rim[3], 1}}));
    ASSERT_NE(all, nullptr);
    std::set<std::string> names = facesOf(*part);
    for (const Vec3& on : rim) names.insert("round/fillet/" + edgeAt(*part, on).topoId.tag());
    EXPECT_EQ(facesOf(*all), names);
    const double volume = measure(*all).volume;
    for (int turn = 0; turn < 4; ++turn) {
        SCOPED_TRACE(turn);
        BlendResult result = rounded(*part, {{rim[0], 1}});
        EXPECT_EQ(result.followed.size(), 3u);
        const SolidPtr one = expectOne(std::move(result));
        ASSERT_NE(one, nullptr);
        EXPECT_EQ(facesOf(*one), names);
        EXPECT_EQ(measure(*one).volume, volume);
        const SolidPtr turned =
            expectOne(rounded(*part, {{rim[3], 1}, {rim[1], 1}, {rim[0], 1}, {rim[2], 1}}));
        ASSERT_NE(turned, nullptr);
        EXPECT_EQ(facesOf(*turned), names);
        EXPECT_EQ(measure(*turned).volume, volume);
        std::rotate(rim.begin(), rim.begin() + 1, rim.end());
    }
}

// ---- Over rounded corners

/// A plate 40 wide and 5 high whose corners are rounded by 4.
SolidPtr softPlate() {
    const SolidPtr sharp = upright("plate", rectangle({-20, -20}, {20, 20}), 0, 5);
    return expectOne(rounded(
        *sharp, {{{20, 20, 2}, 4}, {{-20, 20, 2}, 4}, {{-20, -20, 2}, 4}, {{20, -20, 2}, 4}}));
}

/// What a ball of @p radius takes off round the rim of that.
double offSoftRim(double radius) {
    const Sliver s = sliverOf(Blend::Fillet, radius);
    return 4 * 32 * s.area + 2 * kPi * (4 * s.area - s.moment);
}

/// The rim of a plate whose corners are rounded: a smaller ball leaves a ring's quarter at each,
/// one of the same size a ball's eighth, and a larger one does not fit in them.
TEST(ExactBlendAlong, OfARimOverRoundedCorners) {
    const SolidPtr part = softPlate();
    ASSERT_NE(part, nullptr);
    const Vec3 on(0, 20, 5);
    for (const double radius : {1.0, 3.999, 4.0}) {
        SCOPED_TRACE(radius);
        const SolidPtr after = expectOne(rounded(*part, {{on, radius}}));
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->faceCount(), part->faceCount() + 8);
        EXPECT_NEAR(measure(*part).volume - measure(*after).volume, offSoftRim(radius), 1e-8);
        using hz::geo::SurfaceKind;
        std::size_t balls = 0, rings = 0;
        for (const auto& face : after->faces()) {
            const SurfaceKind kind = face.exactSurface->kind();
            balls += kind == SurfaceKind::Sphere ? 1 : 0;
            rings += kind == SurfaceKind::Torus ? 1 : 0;
        }
        EXPECT_EQ(balls, radius == 4.0 ? 4u : 0u);
        EXPECT_EQ(rings, radius == 4.0 ? 0u : 4u);
    }
    for (const Vec3& chosen : {on, Vec3(20, 0, 5)}) {
        const std::string why = expectRefused(rounded(*part, {{chosen, 5}}));
        EXPECT_EQ(fittingOf(why), 4.0) << why;
        EXPECT_NE(why.find("which carries on from one that is chosen"), std::string::npos) << why;
    }
}

/// A rim that comes from a wall and goes back to it, and the foot of that wall on the outside.
TEST(ExactBlendAlong, FromAWallAndBackToIt) {
    const Profile outline = {
        std::make_shared<hz::draft::DraftLine>(Vec2(0, -4), Vec2(12, -4)),
        std::make_shared<hz::draft::DraftArc>(Vec2(12, 0), 4, -kPi / 2, kPi / 2),
        std::make_shared<hz::draft::DraftLine>(Vec2(12, 4), Vec2(0, 4)),
        std::make_shared<hz::draft::DraftLine>(Vec2(0, 4), Vec2(0, -4))};
    const SolidPtr part =
        one(upright("tongue", outline, 0, 6),
            upright("wall", rectangle({-5, -10}, {0, 10}), -5, 20), BooleanType::Union);
    const Sliver s = sliverOf(Blend::Fillet, 1.5);
    for (const double z : {0.0, 6.0}) {
        BlendResult result = rounded(*part, {{{16, 0, z}, 1.5}});
        EXPECT_EQ(result.followed.size(), 2u);
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->faceCount(), part->faceCount() + 3);
        EXPECT_NEAR(measure(*part).volume - measure(*after).volume,
                    24 * s.area + kPi * (4 * s.area - s.moment), 1e-9);
    }
}

// ---- Over corners that lean

/// The top and the foot of a box whose sides lean in by so much of its height, with its uprights
/// rounded: the round of an upright goes over into a side along a line that leans over the blend. A
/// ball goes over where it comes to that; a chamfer has a piece between, measured on the face that
/// it is over. All of one has a volume by an integral over its sections, and what is refused says
/// what fits.
class ExactBlendLeaning : public ::testing::TestWithParam<double> {};

TEST_P(ExactBlendLeaning, GoesOverEachCorner) {
    DraftedBox box;
    box.lean = GetParam();
    const SolidPtr part = drafted(box);
    EXPECT_NEAR(measure(*part).volume, box.volume(), 1e-10 * box.volume());
    int fitted = 0;
    for (const bool top : {true, false}) {
        const Vec3 on(10, top ? 10 * box.lean : 0, top ? 10 : 0);
        for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
            const bool round = blend == Blend::Fillet;
            for (double size : {0.05, 0.3, 1.99}) {
                SCOPED_TRACE(::testing::Message()
                             << (top ? "top " : "foot ") << (round ? "round " : "bevel ") << size);
                const auto blended = [&] {
                    return round ? rounded(*part, {{on, size}}) : bevelled(*part, {on}, size, size);
                };
                BlendResult result = blended();
                if (result.outcome != BooleanOutcome::Made) {
                    const std::string why = expectRefused(result);
                    const double most = fittingOf(why);
                    ASSERT_GT(most, 0.3) << why;
                    EXPECT_LT(most, size) << why;
                    size = most;
                    result = blended();
                    ++fitted;
                }
                EXPECT_EQ(result.followed.size(), 7u);
                const SolidPtr after = expectOne(std::move(result));
                ASSERT_NE(after, nullptr);
                const bool between = !round && box.lean > 0;
                EXPECT_EQ(after->faceCount(), 10u + 8u + (between ? 8u : 0u));
                const std::set<std::string> names = facesOf(*after);
                const auto over =
                    std::count_if(names.begin(), names.end(), [](const std::string& name) {
                        return name.find("/over:") != std::string::npos;
                    });
                EXPECT_EQ(over, between ? 8 : 0);
                EXPECT_NEAR(box.volume() - measure(*after).volume,
                            round ? box.rounded(size, top) : box.bevelled(size, top),
                            1e-9 * box.volume());
            }
        }
    }
    if (box.lean >= 0.1) {
        EXPECT_GE(fitted, 1);
    }
}

INSTANTIATE_TEST_SUITE_P(Leans, ExactBlendLeaning,
                         ::testing::Values(0.0, 0.003, 0.03, 0.1, 0.4, 0.8));

// ---- What does not fit

/// An outline of two round ends joined by a neck: the blend of its rim runs into itself where the
/// neck is narrower than twice as wide, and says so with what fits.
TEST(ExactBlendAlong, DoesNotRunIntoItself) {
    // Ends 5 round about (-12, 0) and (12, 0), and a neck 4 wide that arcs 3 round lead into.
    const double turn = std::asin((2.0 + 3.0) / (5.0 + 3.0));  // where the arcs touch
    const double in = 8.0 * std::cos(turn);
    const auto arc = [](const Vec2& centre, double radius, double from, double to) {
        return std::make_shared<hz::draft::DraftArc>(centre, radius, from, to);
    };
    const Profile outline = {
        arc({-12, 0}, 5, turn, 2 * kPi - turn),
        arc({-12 + in, -5}, 3, kPi / 2, kPi - turn),
        std::make_shared<hz::draft::DraftLine>(Vec2(-12 + in, -2), Vec2(12 - in, -2)),
        arc({12 - in, -5}, 3, turn, kPi / 2),
        arc({12, 0}, 5, -kPi + turn, kPi - turn),
        arc({12 - in, 5}, 3, -kPi / 2, -turn),
        std::make_shared<hz::draft::DraftLine>(Vec2(12 - in, 2), Vec2(-12 + in, 2)),
        arc({-12 + in, 5}, 3, kPi + turn, 1.5 * kPi)};
    const SolidPtr part = upright("bone", outline, 0, 6);
    const std::string why = expectRefused(rounded(*part, {{{0, 2, 6}, 3}}));
    EXPECT_NE(why.find("it would run into itself on bone/cap_top"), std::string::npos) << why;
    EXPECT_EQ(fittingOf(why), 1.999) << why;
    const SolidPtr after = expectOne(rounded(*part, {{{0, 2, 6}, 1.999}}));
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(after->faceCount(), part->faceCount() + 8);
}

/// Nor back on itself, where the ball is just as wide as what it goes round.
TEST(ExactBlendAlong, DoesNotFoldOntoItself) {
    const SolidPtr part = named("SlotRimFillet").part();
    for (const Vec3& on : {Vec3(6, -4, 6), Vec3(16, 0, 6)}) {
        const std::string why = expectRefused(rounded(*part, {{on, 4}}));
        EXPECT_NE(why.find("it would run into itself on slot/cap_top"), std::string::npos) << why;
        EXPECT_EQ(fittingOf(why), 3.999) << why;
        const SolidPtr after = expectOne(rounded(*part, {{on, 3.999}}));
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->faceCount(), part->faceCount() + 4);
    }
}

/// The blend of a sharp edge and that of an inside corner on the two sides of one face: they may
/// come to one another, but where they are wider together than it is, neither is what it is alone.
TEST(ExactBlendAlong, OfASharpEdgeDoesNotRunIntoThatOfAnInsideOne) {
    // A step 2 high and 20 long: its nose at (10, 5), and the corner under it at (10, 3).
    const SolidPtr part =
        upright("step", polygon({{0, 0}, {20, 0}, {20, 3}, {10, 3}, {10, 5}, {0, 5}}), 0, 20);
    const Vec3 nose(10, 5, 10), under(10, 3, 10);
    const double area = sliverOf(Blend::Fillet, 1).area;
    for (const auto& [sharp, inside] : {std::pair{0.8, 1.1}, {1.0, 1.0}, {0.5, 1.5}}) {
        SCOPED_TRACE(sharp);
        const SolidPtr after = expectOne(rounded(*part, {{nose, sharp}, {under, inside}}));
        ASSERT_NE(after, nullptr);
        EXPECT_NEAR(measure(*after).volume - measure(*part).volume,
                    20 * area * (inside * inside - sharp * sharp), 1e-9);
    }
    for (const auto& [sharp, inside] : {std::pair{1.0, 1.01}, {1.5, 1.5}, {0.5, 1.9}}) {
        SCOPED_TRACE(sharp);
        const std::string why = expectRefused(rounded(*part, {{nose, sharp}, {under, inside}}));
        EXPECT_NE(why.find("would run into the blend of another edge"), std::string::npos) << why;
    }
    for (const double size : {1.2, 1.9}) {
        const std::string why = expectRefused(bevelled(*part, {nose, under}, size, size));
        EXPECT_NE(why.find("would run into the blend of another edge"), std::string::npos) << why;
    }
}

// ---- Back to where it starts

/// Edges that go round to where they start and meet there at a corner are cut there.
TEST(ExactBlendAlong, ComesBackToACorner) {
    // A drop: a half round and two lines that meet at (-10, 0).
    const Vec2 tip(-10, 0);
    const double angle = std::acos(5.0 / 10.0);  // of where the lines touch the round, from -x
    const Vec2 upper(-5 * std::cos(angle), 5 * std::sin(angle));
    const Vec2 lower(upper.x, -upper.y);
    const Profile outline = {
        std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5, -kPi + angle, kPi - angle),
        std::make_shared<hz::draft::DraftLine>(upper, tip),
        std::make_shared<hz::draft::DraftLine>(tip, lower)};
    const SolidPtr part = upright("drop", outline, 0, 6);
    const double turn = 2 * (kPi - angle);
    const double length = 5 * turn + 2 * std::sqrt(75.0);
    for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
        SCOPED_TRACE(blend == Blend::Fillet ? "round" : "bevel");
        BlendResult result = blend == Blend::Fillet ? rounded(*part, {{{5, 0, 6}, 1}})
                                                    : bevelled(*part, {{5, 0, 6}}, 1, 1);
        EXPECT_EQ(result.followed.size(), 2u);
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->faceCount(), part->faceCount() + 3);
        const Sliver s = sliverOf(blend, 1);
        EXPECT_NEAR(measure(*part).volume - measure(*after).volume,
                    length * s.area - s.moment * (turn + 2 * std::tan((2 * kPi - turn) / 2)),
                    1e-10);
    }
}

}  // namespace
