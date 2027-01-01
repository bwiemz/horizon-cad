// Lofts that start or end at a point: the catalogue (ExactPointCases.h), lofts drawn at random, how
// a dome goes on from what is under it, what the faces are called, what guides do to the point,
// what is refused, and what comes after one.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactGuideCases.h"
#include "ExactPointCases.h"
#include "ExactPointRandom.h"
#include "ExactSweptCases.h"
#include "ExactSweptFuzz.h"
#include "ExactSweptLooks.h"
#include "ExactSweptRandom.h"
#include "exactblend/DomeWall.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/topology/Solid.h"

using namespace hz::swept_cases;
using hz::boolean_cases::measure;
using hz::boolean_cases::namesOf;
using hz::draft::SketchPlane;
using hz::model::exact::Between;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
namespace topo = hz::topo;
namespace geo = hz::geo;

namespace {

using SolidPtr = std::unique_ptr<topo::Solid>;
using Sections = std::vector<LoftSection>;
using Guides = std::vector<LoftGuide>;

SolidPtr pointed(const Sections& sections, const LoftEnds& ends,
                 Between between = Between::Straight, const Guides& guides = {}) {
    std::string why;
    SolidPtr made = hz::model::exact::loft(sections, ends, guides, between, "loft", &why);
    EXPECT_TRUE(made) << why;
    EXPECT_EQ(why, "");
    return made;
}

std::string refusalOf(const Sections& sections, const LoftEnds& ends,
                      Between between = Between::Straight, const Guides& guides = {}) {
    std::string why;
    EXPECT_FALSE(hz::model::exact::loft(sections, ends, guides, between, "loft", &why));
    return why;
}

/// Expects @p solid to be sound: exact all over, each name once.
void expectSound(SolidPtr solid) {
    BooleanResult result;
    result.outcome = BooleanOutcome::Made;
    result.bodies.push_back(std::move(solid));
    hz::boolean_cases::expectSound(result, 1);
}

std::set<std::string> faceNames(const topo::Solid& solid) {
    const auto names = namesOf(solid).faces;
    return {names.begin(), names.end()};
}

bool isNamed(const topo::Face& face, const std::string& part) {
    return face.topoId.tag().find(part) != std::string::npos;
}

LoftSection disc(double radius, double height) {
    return {circle({0, 0}, radius), level(height)};
}

LoftPoint sharp(double height, Vec2 aside = {0, 0}) {
    return {height, aside, false};
}

LoftPoint rounded(double height, Vec2 aside = {0, 0}) {
    return {height, aside, true};
}

const std::vector<Vec2> kSquare = {{-6, -6}, {6, -6}, {6, 6}, {-6, 6}};

/// Whether @p solid has a corner at @p point.
bool hasCorner(const topo::Solid& solid, const Vec3& point) {
    return std::any_of(solid.vertices().begin(), solid.vertices().end(),
                       [&](const topo::Vertex& v) { return v.point.distanceTo(point) < 1e-9; });
}

/// What of @p face's normal out of the solid is across that of @p other, at @p point on both.
double creaseAt(const topo::Face& face, const topo::Face& other, const Vec3& point) {
    std::vector<Vec3> normals;
    for (const topo::Face* each : {&face, &other}) {
        const Vec2 uv = each->exactSurface->invert(point);
        EXPECT_LT(each->exactSurface->evaluate(uv.x, uv.y).distanceTo(point), 1e-6);
        const Vec3 normal = each->exactSurface->normal(uv.x, uv.y);
        normals.push_back(each->reversed ? normal * -1.0 : normal);
    }
    return normals[0].dot(normals[1]) > 0.0 ? normals[0].cross(normals[1]).length() : 2.0;
}

}  // namespace

/// Every case of the catalogue, at a thousandth of its size, at its size, and 100,000 times that.
class ExactPointedLofts : public ::testing::TestWithParam<double> {};

TEST_P(ExactPointedLofts, HoldWhatTheirFormulaSays) {
    for (const PointedCase& each : pointedLofts(GetParam())) {
        SCOPED_TRACE(each.name);
        SolidPtr made = pointed(each.sections, each.ends, each.between, each.guides);
        if (!made) continue;
        // Along an arc the sides are fitted to it.
        const double near = each.guides.empty() ? 1e-10 : 1e-7;
        EXPECT_NEAR(measure(*made).volume, each.volume, near * each.volume);
        EXPECT_EQ(sidesOf(*made), each.faces);
        expectSound(std::move(made));
    }
}

INSTANTIATE_TEST_SUITE_P(Sizes, ExactPointedLofts, ::testing::Values(1.0, 1e-3, 1e5));

TEST(ExactLoftPoints, ThePointIsWhereItIsAskedForAboveTheMiddleOfTheOutline) {
    // The middle of an outline is that of its line: of this one, (7, 7) but for its sides' lengths.
    const std::vector<Vec2> corner = {{0, 0}, {20, 0}, {20, 4}, {4, 4}, {4, 20}, {0, 20}};
    const double x = (20 * 10 + 4 * 20 + 16 * 12 + 16 * 4 + 4 * 2 + 0) / 80.0;
    const SketchPlane leaning({1, 2, 3}, {0.6, 0, 0.8}, {0.8, 0, -0.6});
    for (const bool isRounded : {false, true}) {
        const LoftPoint point{15, {1, -2}, isRounded};
        const Vec3 tip = leaning.localToWorld({x + 1, x - 2}) + leaning.normal() * 15;
        const Sections one = {{outline(corner), leaning}};
        EXPECT_TRUE(hasCorner(*pointed(one, {{}, point}), tip));
        // Of one section, a start is under it.
        const Vec3 under = leaning.localToWorld({x + 1, x - 2}) - leaning.normal() * 15;
        EXPECT_TRUE(hasCorner(*pointed(one, {point, {}}), under));
        // Of more, past the last the way that the loft goes, whichever way that one looks.
        const SketchPlane down({0, 0, 40}, {0, 0, -1}, {1, 0, 0});
        const SolidPtr past = pointed({disc(3, 0), {circle({0, 0}, 5), down}}, {{}, point});
        EXPECT_TRUE(hasCorner(*past, {1, 2, 55}));
    }
}

TEST(ExactLoftPoints, HowAnOutlineIsDrawnDoesNotMatter) {
    std::vector<Vec2> back = kSquare;
    std::reverse(back.begin(), back.end());
    for (const bool isRounded : {false, true}) {
        const LoftEnds ends{{}, LoftPoint{20, {2, 1}, isRounded}};
        const double volume = 144 * 20 / 3.0 * (isRounded ? 2 : 1);
        for (const auto& corners : {kSquare, back}) {
            for (const double height : {20.0, -20.0}) {
                LoftEnds each = ends;
                each.end->height = height;
                SolidPtr made = pointed({{outline(corners), level(0)}}, each);
                EXPECT_NEAR(measure(*made).volume, volume, 1e-9 * volume);
                expectSound(std::move(made));
            }
        }
    }
}

// ---- Drawn at random

/// Fifty random lofts from the seed after so many.
class ExactPointedLoftsAtRandom : public ::testing::TestWithParam<unsigned> {};

TEST_P(ExactPointedLoftsAtRandom, AreRightOrRunIntoThemselves) {
    int made = 0, crossed = 0;
    for (unsigned seed = GetParam() + 1; seed <= GetParam() + 50; ++seed) {
        std::mt19937 rng(seed);
        const PointedLoft one = randomPointed(rng, hz::boolean_cases::real(rng, 0, 1));
        SCOPED_TRACE("seed " + std::to_string(seed) + ", " + one.name);
        std::string why;
        SolidPtr solid =
            hz::model::exact::loft(one.sections, one.ends, {}, one.between, "loft", &why);
        const auto crossings = [&](int across) {
            return crossingsOf(meshOf({{}, one.stretches}, across, across));
        };
        if (!solid) {
            EXPECT_TRUE(why.find("runs into itself") != std::string::npos ||
                        why.find("go through smoothly") != std::string::npos)
                << why;
            crossed += one.volume && crossings(12) > 0 ? 1 : 0;
            continue;
        }
        ++made;
        for (const auto& tip : {one.start, one.end}) EXPECT_TRUE(!tip || hasCorner(*solid, *tip));
        if (one.volume) {
            EXPECT_NEAR(measure(*solid).volume, *one.volume, 1e-9 * *one.volume);
            // A mesh is off its sides by its chords, so that two that lie close may cross in it.
            int count = 1;
            for (int across = 8; count > 0 && across <= 128; across *= 4) count = crossings(across);
            EXPECT_EQ(count, 0);
        }
        expectSound(std::move(solid));
    }
    EXPECT_GT(made, 25);
    EXPECT_GT(crossed, 1);
}

INSTANTIATE_TEST_SUITE_P(Seeds, ExactPointedLoftsAtRandom, ::testing::Values(0U, 50U, 100U));

// ---- A dome on what is under it

TEST(ExactLoftPoints, ASmoothLoftGoesOverIntoItsDomeWithNoCrease) {
    const Sections sections = {{outline(kSquare), level(0)},
                               {outline(regular(4, 11, kPi / 4 + 0.1)), level(15, {2, 0})},
                               {outline(regular(4, 7, kPi / 4)), level(25, {3, 1})}};
    const LoftEnds ends{rounded(5), rounded(12, {1, 0})};
    const SolidPtr made = pointed(sections, ends, Between::Smooth);
    ASSERT_TRUE(made);
    int feet = 0;
    for (const topo::Edge& edge : made->edges()) {
        const topo::Face &one = *edge.halfEdge->face, &other = *edge.halfEdge->twin->face;
        if (isNamed(one, "/level:") == isNamed(other, "/level:")) continue;
        ++feet;
        for (const double part : {0.1, 0.5, 0.8}) {
            const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) * part;
            EXPECT_LT(creaseAt(one, other, edge.exactCurve->evaluate(t)), 1e-9);
        }
    }
    EXPECT_EQ(feet, 8);
    // Under its domes it is what it is without them.
    const SolidPtr without = pointed(sections, {}, Between::Smooth);
    for (const topo::Face& face : without->faces()) {
        if (isNamed(face, "/cap_")) continue;
        const auto same =
            std::find_if(made->faces().begin(), made->faces().end(),
                         [&](const topo::Face& f) { return f.topoId == face.topoId; });
        ASSERT_NE(same, made->faces().end()) << face.topoId.tag();
        const geo::Interval u = face.exactSurface->uRange(), v = face.exactSurface->vRange();
        for (const double s : {0.0, 0.3, 1.0}) {
            for (const double t : {0.0, 0.6, 1.0}) {
                const double x = u.min + (u.max - u.min) * s, y = v.min + (v.max - v.min) * t;
                EXPECT_LT(face.exactSurface->evaluate(x, y).distanceTo(
                              same->exactSurface->evaluate(x, y)),
                          1e-12);
            }
        }
    }
    expectSound(pointed(sections, ends, Between::Smooth));
}

TEST(ExactLoftPoints, ADomeComesFlatToItsTip) {
    for (const Between between : {Between::Straight, Between::Smooth}) {
        const SolidPtr made =
            pointed({{outline(kSquare), level(0)}, {outline(regular(4, 7, 0.9)), level(10)}},
                    {{}, rounded(8, {1, 1})}, between);
        ASSERT_TRUE(made);
        int domes = 0;
        for (const topo::Face& face : made->faces()) {
            if (!isNamed(face, "/level:end")) continue;
            ++domes;
            const geo::Interval u = face.exactSurface->uRange(), v = face.exactSurface->vRange();
            const Vec3 normal =
                face.exactSurface->normal(0.5 * (u.min + u.max), v.max - 1e-7 * (v.max - v.min));
            EXPECT_GT(std::abs(normal.z), 1 - 1e-9);
        }
        EXPECT_EQ(domes, 4);
    }
}

TEST(ExactLoftPoints, ADomeIsToldByTheWallUnderIt) {
    const std::vector<Vec2> corner = {{0, 0}, {20, 0}, {20, 4}, {4, 4}, {4, 20}, {0, 20}};
    const SolidPtr made = pointed({{outline(corner), level(0)}}, {{}, rounded(15)});
    ASSERT_TRUE(made);
    std::vector<hz::model::exact::DomeWall> walls;
    for (const topo::Face& face : made->faces()) {
        const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
        if (on == nullptr) continue;
        const auto wall = hz::model::exact::DomeWall::under(*on);
        ASSERT_TRUE(wall);
        // Straight up from the outline to the height of the tip.
        const geo::NurbsSurface& of = wall->wall();
        const double u = 0.3 * of.uMin() + 0.7 * of.uMax();
        const Vec3 foot = of.evaluate(u, 0), top = of.evaluate(u, 1);
        EXPECT_LT((top - foot - Vec3(0, 0, 15)).length(), 1e-12);
        walls.push_back(*wall);
    }
    ASSERT_EQ(walls.size(), 6U);
    EXPECT_TRUE(hz::model::exact::DomeWall::areLevel({&walls[0], &walls[3]}, 1e-9));
    // One that goes up higher is of another dome.
    const SolidPtr higher = pointed({{outline(corner), level(0)}}, {{}, rounded(16)});
    for (const topo::Face& face : higher->faces()) {
        const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
        if (on == nullptr) continue;
        const auto other = hz::model::exact::DomeWall::under(*on);
        ASSERT_TRUE(other);
        EXPECT_FALSE(hz::model::exact::DomeWall::areLevel({&walls[0], &*other}, 1e-9));
    }
    // What does not come to a point is none, nor what goes there straight.
    for (const LoftEnds& ends : {LoftEnds{}, LoftEnds{{}, sharp(15, {1, 0})}}) {
        const SolidPtr none =
            pointed({{circle({0, 0}, 5), level(0)}, {circle({1, 0}, 7), level(9)}}, ends);
        for (const topo::Face& face : none->faces()) {
            const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
            EXPECT_FALSE(on != nullptr && hz::model::exact::DomeWall::under(*on));
        }
    }
}

// A loft that goes back into itself, as a cup does: its sides are seen from the other side there.
TEST(ExactLoftPoints, ACupIsALoftThatGoesBack) {
    // Up the outside to the rim, and down the inside.
    const Sections cup = {disc(10, 0), disc(12, 20), disc(9, 19), disc(8, 4)};
    const auto cone = [](double r, double s, double h) {
        return kPi * h * (r * r + r * s + s * s) / 3;
    };
    const double volume = cone(10, 12, 20) - cone(12, 9, 1) - cone(9, 8, 15);
    SolidPtr made = pointed(cup, {});
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume, volume, 1e-9 * volume);
    expectSound(std::move(made));
    // One whose inside comes to a point.
    const double with = cone(10, 12, 20) - cone(12, 9, 1) - cone(9, 0, 15);
    SolidPtr funnel = pointed({disc(10, 0), disc(12, 20), disc(9, 19)}, {{}, sharp(15)});
    ASSERT_TRUE(funnel);
    EXPECT_NEAR(measure(*funnel).volume, with, 1e-9 * with);
    expectSound(std::move(funnel));
}

// ---- What the faces are called

TEST(ExactLoftPoints, FacesKeepTheirNamesWithAPoint) {
    const auto circleOf = [](double radius, double height) {
        return LoftSection{circle({0, 0}, radius, 7), level(height)};
    };
    const auto named = [&](const Sections& sections, const LoftEnds& ends, Between between) {
        return faceNames(*pointed(sections, ends, between));
    };
    using Names = std::set<std::string>;
    const Sections one = {circleOf(10, 0)}, two = {circleOf(10, 0), circleOf(8, 20)};
    const Sections three = {circleOf(10, 0), circleOf(8, 20), circleOf(9, 40)};
    const std::string side = "loft/lofted:e7";
    const std::string start = side + "/level:start", end = side + "/level:end";
    for (const LoftPoint& tip : {sharp(9), rounded(9)}) {
        const LoftEnds last{{}, tip}, both{tip, tip};
        EXPECT_EQ(named(one, last, Between::Straight), (Names{"loft/cap_bottom", end}));
        EXPECT_EQ(named(one, {tip, {}}, Between::Straight), (Names{"loft/cap_top", start}));
        EXPECT_EQ(named(one, both, Between::Straight), (Names{start, end}));
        EXPECT_EQ(named(two, both, Between::Straight), (Names{side, start, end}));
        // Of more than two, each level is what it is without the point.
        Names all = named(three, {}, Between::Straight);
        EXPECT_EQ(all.erase("loft/cap_top"), 1U);
        all.insert(end);
        EXPECT_EQ(named(three, last, Between::Straight), all);
    }
    // A smooth one goes through a sharp point as it does through a section.
    EXPECT_EQ(named(three, {sharp(9), sharp(9)}, Between::Smooth), (Names{side}));
    EXPECT_EQ(named(three, {rounded(9), sharp(9)}, Between::Smooth), (Names{start, side}));
}

// ---- Guides

TEST(ExactLoftPoints, GuidesSayHowItComesToThePoint) {
    const LoftGuide side{{bow({10, 0}, {0, 30}, 2)}, upright(0)};
    const LoftGuide other{{bow({10, 0}, {0, 30}, 2)}, upright(kPi)};
    // Rounded or not is theirs to say.
    const double volume =
        measure(*pointed({disc(10, 0)}, {{}, sharp(30)}, Between::Straight, {side, other})).volume;
    EXPECT_NEAR(
        measure(*pointed({disc(10, 0)}, {{}, rounded(30)}, Between::Straight, {side, other}))
            .volume,
        volume, 1e-9 * volume);
    // Those that run as the loft does without them change nothing.
    const auto line = [](double angle) {
        return LoftGuide{{straight({10, 0}, {0, 30})}, upright(angle)};
    };
    for (const Guides& guides : {Guides{line(0)}, Guides{line(1), line(3)}}) {
        const SolidPtr cone = pointed({disc(10, 0)}, {{}, sharp(30)}, Between::Straight, guides);
        EXPECT_EQ(sidesOf(*cone), (Faces{.cones = 1}));
    }
}

TEST(ExactLoftPoints, SaysWhereAGuideMissesThePoint) {
    const LoftGuide over{{std::make_shared<hz::draft::DraftArc>(Vec2{0, 0}, 10, 0.0, kPi)},
                         upright(0)};
    EXPECT_EQ(refusalOf({disc(10, 0)}, {{}, sharp(12)}, Between::Straight, {over}),
              "guide 1 misses the point it ends at, (0, 0, 12), by 2, at (0, 0, 10); a guide goes "
              "through it");
}

// ---- What is refused

TEST(ExactLoftPoints, SaysWhatIsWrongWithAPoint) {
    const LoftSection square{outline(kSquare), level(0)};
    EXPECT_EQ(refusalOf({}, {sharp(5), sharp(5)}),
              "a loft needs at least two sections, or one and a point");
    EXPECT_EQ(refusalOf({square}, {}), "a loft needs at least two sections, or one and a point");
    EXPECT_EQ(refusalOf({square}, {{}, sharp(0)}),
              "the point it ends at is in the plane of section 1; it is to be above or below that");
    EXPECT_EQ(
        refusalOf({square}, {sharp(0), {}}),
        "the point it starts at is in the plane of section 1; it is to be above or below that");
    EXPECT_EQ(refusalOf({square}, {sharp(-5), sharp(5)}),
              "the point it ends at is the one that it starts at");
    // A hollow deeper than what it is in.
    const std::string why = refusalOf({square, {outline(kSquare, 9), level(10)}}, {{}, sharp(-12)});
    EXPECT_NE(why.find("runs into itself"), std::string::npos) << why;
    for (const double none : {std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::infinity(), 1e300}) {
        EXPECT_NE(refusalOf({square}, {{}, sharp(none)}), "");
        EXPECT_NE(refusalOf({square}, {{}, rounded(5, {none, 0})}), "");
    }
}

// ---- Hollowed

namespace {

/// What @p part is with its faces named `cap_bottom` or `cap_top` open and the others @p thick.
BooleanResult hollowed(const topo::Solid& part, double thick) {
    std::vector<topo::TopologyID> open;
    for (const topo::Face& face : part.faces()) {
        if (isNamed(face, "/cap_")) open.push_back(face.topoId);
    }
    auto made = hz::model::exact::shell(part, thick, open, "s");
    EXPECT_EQ(made.reason, "");
    BooleanResult result;
    result.outcome = made.outcome;
    result.bodies = std::move(made.bodies);
    return result;
}

/// The volume within the wall @p thick of a dome over what is @p across from its middle, a quarter
/// of an ellipse of @p high: a round one's, over @p round, or a square one's, over 4.
double within(double across, double high, double thick, double round) {
    double sum = 0.0;
    constexpr int kParts = 20000;
    const auto at = [&](double turn) {
        const Vec2 on(across * std::cos(turn), high * std::sin(turn));
        const Vec2 out(high * std::cos(turn), across * std::sin(turn));
        return on - out * (thick / out.length());
    };
    // By trapezoids, each taken for the middle of it: to within a part in 10^8.
    for (int i = 0; i < kParts; ++i) {
        const double step = 0.5 * kPi / kParts;
        const Vec2 from = at(i * step), to = at((i + 1) * step);
        sum += (from.x * from.x + from.x * to.x + to.x * to.x) / 3.0 * (to.y - from.y);
    }
    return round * sum;
}

}  // namespace

TEST(ExactLoftPoints, DomesAreHollowed) {
    const LoftSection square{outline(kSquare), level(0)};
    const Sections tower = {disc(10, 0), disc(10, 20)};
    struct Hollow {
        std::string name;
        Sections sections;
        LoftEnds ends;
        Between between;
        double left;
    };
    const std::vector<Hollow> hollows = {
        {"round",
         {disc(10, 0)},
         {{}, rounded(25)},
         Between::Straight,
         kPi * 100 * 25 * 2 / 3.0 - within(10, 25, 0.5, kPi)},
        {"round, below",
         {disc(10, 0)},
         {rounded(25), {}},
         Between::Straight,
         kPi * 100 * 25 * 2 / 3.0 - within(10, 25, 0.5, kPi)},
        {"over a pin",
         tower,
         {{}, rounded(25)},
         Between::Smooth,
         kPi * (100 * 20 - 9.5 * 9.5 * 20 + 100 * 25 * 2 / 3.0) - within(10, 25, 0.5, kPi)},
        {"over a square",
         {square},
         {{}, rounded(9)},
         Between::Straight,
         144 * 6 - within(6, 9, 0.5, 4)},
    };
    for (const Hollow& each : hollows) {
        SCOPED_TRACE(each.name);
        BooleanResult made = hollowed(*pointed(each.sections, each.ends, each.between), 0.5);
        ASSERT_EQ(made.bodies.size(), 1U);
        EXPECT_NEAR(measure(*made.bodies[0]).volume, each.left, 1e-6 * each.left);
        hz::boolean_cases::expectSound(made, 1);
    }
}

TEST(ExactLoftPoints, AWallIsAsThickAllOverADomeThatLeans) {
    for (const Vec2& aside : {Vec2{4, 0}, Vec2{4, 3}, Vec2{-1, -7}}) {
        SCOPED_TRACE(std::to_string(aside.x));
        const SolidPtr egg = pointed({disc(10, 0)}, {{}, rounded(25, aside)});
        BooleanResult made = hollowed(*egg, 0.5);
        ASSERT_EQ(made.bodies.size(), 1U);
        const topo::Face *outer = nullptr, *inner = nullptr;
        for (const topo::Face& face : made.bodies[0]->faces()) {
            if (isNamed(face, "lofted")) (isNamed(face, "inner:") ? inner : outer) = &face;
        }
        ASSERT_TRUE(outer && inner);
        const geo::Interval u = inner->exactSurface->uRange(), v = inner->exactSurface->vRange();
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                const Vec3 at = inner->exactSurface->evaluate(u.min + (u.max - u.min) * i / 8.0,
                                                              v.max * (j + 0.5) / 8.0);
                const Vec2 uv = outer->exactSurface->invert(at);
                EXPECT_NEAR(outer->exactSurface->evaluate(uv.x, uv.y).distanceTo(at), 0.5, 1e-6);
            }
        }
        hz::boolean_cases::expectSound(made, 1);
    }
}

TEST(ExactLoftPoints, SaysWhatOfAPointCannotBeHollowed) {
    // The wall of a cone that leans has no even inner side by its tip.
    const SolidPtr cone = pointed({disc(10, 0)}, {{}, sharp(30, {5, 0})});
    const std::string name = "loft/cap_bottom";
    std::vector<topo::TopologyID> open;
    for (const topo::Face& face : cone->faces()) {
        if (face.topoId.tag() == name) open.push_back(face.topoId);
    }
    EXPECT_EQ(hz::model::exact::shell(*cone, 0.5, open, "s").reason,
              "the inner side of loft/lofted:e1/level:end cannot be made: it comes to a sharp "
              "point");
}

// ---- What comes after one

/// What is cut out of one, rounded and hollowed is right as well. The random check of them has done
/// so for thousands; these are a few of them.
class ExactPointedLoftsAfter : public ::testing::TestWithParam<unsigned> {};

TEST_P(ExactPointedLoftsAfter, AreRightAfterEveryStep) {
    const AfterSwept after = SweptFuzz(GetParam(), SweptKind::ToAPoint).run();
    EXPECT_EQ(after.wrong, "");
    EXPECT_EQ(after.steps.at("drawn"), "");
}

INSTANTIATE_TEST_SUITE_P(AFew, ExactPointedLoftsAfter, ::testing::Values(0U, 1U, 2U, 3U, 4U, 5U));
