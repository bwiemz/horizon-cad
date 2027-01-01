// Lofts that follow guides: the catalogue (ExactGuideCases.h), what lies on them and how far they
// move the rest, what they join, what their faces are called, and what is refused.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactGuideCases.h"
#include "ExactGuideRandom.h"
#include "ExactShellOracle.h"
#include "ExactSweptCases.h"
#include "ExactSweptFuzz.h"
#include "ExactSweptLooks.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

using namespace hz::swept_cases;
using hz::boolean_cases::measure;
using hz::boolean_cases::namesOf;
using hz::draft::DraftArc;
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

SolidPtr guided(const Sections& sections, const Guides& guides,
                Between between = Between::Straight) {
    std::string why;
    SolidPtr made = hz::model::exact::loft(sections, guides, between, "loft", &why);
    EXPECT_TRUE(made) << why;
    return made;
}

std::string refusalOf(const Sections& sections, const Guides& guides,
                      Between between = Between::Straight) {
    std::string why;
    EXPECT_FALSE(hz::model::exact::loft(sections, guides, between, "loft", &why));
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

LoftSection disc(double radius, double height) {
    return {circle({0, 0}, radius), level(height)};
}

const std::vector<Vec2> kSquare = {{-6, -6}, {6, -6}, {6, 6}, {-6, 6}};

/// An arc in the plane through the z axis at @p angle, between two places of it.
LoftGuide side(double angle, Vec2 from, Vec2 to, double bulge) {
    return {{bow(from, to, bulge)}, upright(angle)};
}

/// An arc that leaves the line from @p from to @p to by @p bulge halfway, towards @p out.
LoftGuide across(const Vec3& from, const Vec3& to, double bulge, const Vec3& out) {
    const double size = (to - from).length();
    const Vec3 along = (to - from) / size;
    const Vec3 normal = along.cross(out);
    return {{bow({0, 0}, {size, 0}, -bulge)}, {from, normal / normal.length(), along}};
}

/// The same away from the z axis.
LoftGuide across(const Vec3& from, const Vec3& to, double bulge) {
    return across(from, to, bulge, {(from + to).x, (from + to).y, 0.0});
}

/// A place 10 from the z axis.
Vec3 on(double angle, double z) {
    return {10 * std::cos(angle), 10 * std::sin(angle), z};
}

}  // namespace

/// Every case of the catalogue, at a thousandth of its size, at its size, and 100,000 times that.
class ExactGuidedLofts : public ::testing::TestWithParam<double> {};

TEST_P(ExactGuidedLofts, HoldWhatTheirFormulaSays) {
    for (const GuidedCase& each : guidedLofts(GetParam())) {
        SCOPED_TRACE(each.name);
        SolidPtr made = guided(each.sections, each.guides, each.between);
        if (!made) continue;
        EXPECT_NEAR(measure(*made).volume, each.volume, 1e-7 * each.volume);
        EXPECT_EQ(sidesOf(*made), each.faces);
        expectSound(std::move(made));
    }
}

INSTANTIATE_TEST_SUITE_P(Sizes, ExactGuidedLofts, ::testing::Values(1.0, 1e-3, 1e5));

/// How far the sides are from what is drawn on a plane, at the most.
double offOf(const topo::Solid& solid, const Entities& drawn, const SketchPlane& plane,
             int parts = 8) {
    double most = 0.0;
    for (const auto& entity : drawn) {
        for (const Vec2& at : alongOf(*entity, parts)) {
            most = std::max(most, fromSides(solid, plane.localToWorld(at)));
        }
    }
    return most;
}

/// Drawn at random: what they were drawn with lies on them, and each is sound.
class ExactGuidedLoftsAtRandom : public ::testing::TestWithParam<double> {};

TEST_P(ExactGuidedLoftsAtRandom, HoldTheirSectionsAndTheirGuides) {
    constexpr int kLofts = 12;
    const double size = GetParam();
    int made = 0;
    for (int seed = 0; seed < kLofts; ++seed) {
        std::mt19937 rng(static_cast<unsigned>(seed));
        const double wild = hz::boolean_cases::real(rng, 0.0, 0.8);
        const GuidedCase one = randomGuided(rng, wild, size);
        SCOPED_TRACE(std::to_string(seed) + ": " + one.name);
        std::string why;
        SolidPtr solid =
            hz::model::exact::loft(one.sections, one.guides, one.between, "loft", &why);
        if (!solid) {
            EXPECT_NE(why.find("runs into itself"), std::string::npos) << why;
            continue;
        }
        ++made;
        const double near = 0.5 * topo::exactTolerance(*solid).linear;
        for (const LoftSection& section : one.sections) {
            EXPECT_LT(offOf(*solid, section.profile, section.plane), near);
        }
        for (const LoftGuide& guide : one.guides) {
            EXPECT_LT(offOf(*solid, guide.path, guide.plane), near);
        }
        expectSound(std::move(solid));
    }
    EXPECT_GE(made, kLofts - 1);
}

INSTANTIATE_TEST_SUITE_P(Sizes, ExactGuidedLoftsAtRandom, ::testing::Values(1.0, 1e-2, 1e4));

// The sides are fitted to the guides piece by piece. Beside a much shorter piece they leave a guide
// the most near that end, and not in the middle: two that were off by twice the tolerance there.
TEST(ExactLoftGuides, TheSidesHoldAGuideAllAlong) {
    const std::vector<std::pair<unsigned, double>> cases = {{6, 0.3}, {1048, 0.8}};
    for (const auto& [seed, wild] : cases) {
        std::mt19937 rng(seed);
        const GuidedCase one = randomGuided(rng, wild);
        SCOPED_TRACE(one.name);
        const SolidPtr solid = guided(one.sections, one.guides, one.between);
        ASSERT_TRUE(solid);
        EXPECT_LT(offOf(*solid, one.guides[0].path, one.guides[0].plane, 60),
                  0.5 * topo::exactTolerance(*solid).linear);
    }
}

/// What is cut out of one, rounded and hollowed is right as well. The random check of them has done
/// so for thousands; these are a few of them.
class ExactGuidedLoftsAfter : public ::testing::TestWithParam<unsigned> {};

TEST_P(ExactGuidedLoftsAfter, AreRightAfterEveryStep) {
    const AfterSwept after = SweptFuzz(GetParam(), SweptKind::AlongGuides).run();
    EXPECT_EQ(after.wrong, "");
    EXPECT_EQ(after.steps.at("drawn"), "");
    EXPECT_EQ(after.steps.at("cut"), "");
}

INSTANTIATE_TEST_SUITE_P(AFew, ExactGuidedLoftsAfter, ::testing::Values(0U, 4U, 10U, 17U));

// ---- What guides do to what is between them

TEST(ExactLoftGuides, WhatIsBetweenThemIsMovedHardlyMoreThanTheyAre) {
    double most = 0.0;
    for (unsigned seed = 0; seed < 60; ++seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        const int count = hz::boolean_cases::evenly(rng, 1, 5);
        std::vector<double> angles;
        while (angles.size() < static_cast<std::size_t>(count)) {
            const double angle = hz::boolean_cases::real(rng, 0.0, 2 * kPi);
            const bool isClear = std::all_of(angles.begin(), angles.end(), [&](double other) {
                return std::abs(std::remainder(angle - other, 2 * kPi)) > 0.2;
            });
            if (isClear) angles.push_back(angle);
        }
        Guides guides;
        double by = 0.0;
        for (const double angle : angles) {
            const double bulge = hz::boolean_cases::real(rng, -3.0, 3.0);
            by = std::max(by, std::abs(bulge));
            guides.push_back(side(angle, {10, 0}, {10, 30}, bulge));
        }
        const SolidPtr made = guided({disc(10, 0), disc(10, 30)}, guides);
        ASSERT_TRUE(made);
        double off = 0.0;
        for (const topo::Face& face : made->faces()) {
            if (face.topoId.tag().find("/cap_") != std::string::npos) continue;
            const geo::Surface& on = *face.exactSurface;
            const geo::Interval u = on.uRange(), v = on.vRange();
            for (int i = 0; i <= 60; ++i) {
                for (int j = 1; j < 10; ++j) {
                    const Vec3 at = on.evaluate(u.min + (u.max - u.min) * i / 60,
                                                v.min + (v.max - v.min) * j / 10);
                    off = std::max(off, std::abs(std::hypot(at.x, at.y) - 10.0));
                }
            }
        }
        EXPECT_GT(off, 0.95 * by);
        most = std::max(most, off / by);
    }
    EXPECT_LT(most, 2.0);
}

TEST(ExactLoftGuides, AGuideBesideAnotherDoesNotSpinTheRest) {
    // Two a twentieth of the way round from one another: the other side stays about where it is.
    const Guides guides = {side(0.0, {10, 0}, {10, 30}, 2), side(0.3, {10, 0}, {10, 30}, -2)};
    const SolidPtr made = guided({disc(10, 0), disc(10, 30)}, guides);
    ASSERT_TRUE(made);
    EXPECT_LT(fromSides(*made, {-10, 0, 15}), 2.5);
    expectSound(guided({disc(10, 0), disc(10, 30)}, guides));
}

TEST(ExactLoftGuides, TwoFacesThatAGuideGoesOverSmoothlyMeetSmoothly) {
    // Straight between its sections, but along arcs that go on through the middle one.
    const double middle = bowAt(10, 40, 5, 12);
    const SolidPtr made = guided({disc(10, 0), disc(middle, 12), disc(10, 40)},
                                 {side(0, {10, 0}, {10, 40}, 5), side(kPi, {10, 0}, {10, 40}, 5)});
    ASSERT_TRUE(made);
    std::vector<const topo::Face*> sides;
    for (const topo::Face& face : made->faces()) {
        if (face.topoId.tag().find("/lofted:") != std::string::npos) sides.push_back(&face);
    }
    ASSERT_EQ(sides.size(), 2U);
    for (int i = 0; i < 16; ++i) {
        const double angle = 2 * kPi * i / 16;
        const Vec3 at(middle * std::cos(angle), middle * std::sin(angle), 12);
        std::vector<Vec3> normals;
        for (const topo::Face* face : sides) {
            const Vec2 uv = face->exactSurface->invert(at);
            EXPECT_LT(face->exactSurface->evaluate(uv.x, uv.y).distanceTo(at), 1e-6);
            normals.push_back(face->exactSurface->normal(uv.x, uv.y));
        }
        EXPECT_LT(normals[0].cross(normals[1]).length(), 1e-8);
    }
}

// ---- How a guide may be drawn

TEST(ExactLoftGuides, HowAGuideIsDrawnDoesNotMatter) {
    const Sections sections = {disc(10, 0), disc(10, 40)};
    const double half = bowAt(10, 40, 5, 20);
    const auto whole = std::dynamic_pointer_cast<DraftArc>(bow({10, 0}, {10, 40}, 5));
    const double turned = std::atan2(half - 10, 20.0);
    const auto arc = [&](double from, double to) {
        return std::make_shared<DraftArc>(whole->center(), whole->radius(), from, to);
    };
    const LoftGuide other = side(kPi, {10, 0}, {10, 40}, 5);
    const double volume = measure(*guided(sections, {{{whole}, upright(0)}, other})).volume;
    const double start = whole->startAngle(), end = start + whole->sweepAngle();
    const Entities longer = {arc(start - 0.2 * turned, end + 0.3 * turned)};
    const Entities parts = {arc(0.3 * start, end), arc(start, 0.3 * start)};
    const Entities among = {bow({10, 0}, {10, 40}, 5), bow({-10, 40}, {-10, 0}, 5)};
    // Seen from the other side, it goes down.
    const SketchPlane behind({0, 0, 40}, {0, 1, 0}, {1, 0, 0});
    const Entities down = {bow({10, 40}, {10, 0}, -5)};
    EXPECT_NEAR(measure(*guided(sections, {{longer, upright(0)}, other})).volume, volume, 1e-4);
    EXPECT_NEAR(measure(*guided(sections, {{parts, upright(0)}, other})).volume, volume, 1e-4);
    EXPECT_NEAR(measure(*guided(sections, {{among, upright(0)}})).volume, volume, 1e-4);
    EXPECT_NEAR(measure(*guided(sections, {other, {down, behind}})).volume, volume, 1e-4);
    // What is drawn beside it for itself alone does not count.
    Entities noted = {whole, straight({0, 0}, {0, 40})};
    noted.back()->setConstruction(true);
    EXPECT_NEAR(measure(*guided(sections, {{noted, upright(0)}, other})).volume, volume, 1e-9);
}

TEST(ExactLoftGuides, AGuideMayTurnACornerWhereTheLoftDoes) {
    const Sections sections = {disc(10, 0), disc(14, 20), disc(10, 40)};
    // Along the cones that it is without them, there is nothing to do.
    const Entities peak = {straight({10, 0}, {14, 20}), straight({14, 20}, {10, 40})};
    const SolidPtr cones = guided(sections, {{peak, upright(0)}});
    ASSERT_TRUE(cones);
    EXPECT_EQ(sidesOf(*cones), (Faces{.cones = 2}));
    const auto bowed = [](double angle) {
        return LoftGuide{{bow({10, 0}, {14, 20}, 2), bow({14, 20}, {10, 40}, 2)}, upright(angle)};
    };
    SolidPtr vase = guided(sections, {bowed(0), bowed(kPi)});
    ASSERT_TRUE(vase);
    EXPECT_EQ(sidesOf(*vase), (Faces{.splines = 2}));
    expectSound(std::move(vase));
    EXPECT_EQ(refusalOf(sections, {bowed(0), bowed(kPi)}, Between::Smooth),
              "guide 1 has a corner at (14, 0, 20); a guide goes on smoothly from one of its "
              "curves to the next; it can be made straight between its sections");
}

// ---- What goes with what

TEST(ExactLoftGuides, WhatAGuideTouchesGoesTogether) {
    const Sections sections = {{outline(kSquare), level(0)}, {outline(kSquare, 11), level(20)}};
    // From a corner to the next one round: a quarter of a turn, which else it would not make.
    const Vec3 from(6, -6, 0), to(6, 6, 20);
    const SolidPtr turned = guided(sections, {across(from, to, 0.5)});
    ASSERT_TRUE(turned);
    const auto edges = namesOf(*turned).edges;
    EXPECT_EQ(sidesOf(*turned), (Faces{.splines = 4}));
    EXPECT_LT(fromSides(*turned, (Vec3(-6, 6, 0) + Vec3(-6, -6, 20)) * 0.5), 1.0);
    // A straight line does the same, with nothing to follow: each side is then ruled.
    const double size = (to - from).length();
    const Vec3 along = (to - from) / size;
    const Vec3 normal = along.cross({1, 0, 0});
    const LoftGuide line{{straight({0, 0}, {size, 0})}, {from, normal / normal.length(), along}};
    SolidPtr ruled = guided(sections, {line});
    ASSERT_TRUE(ruled);
    EXPECT_LT(fromSides(*ruled, (Vec3(-6, 6, 0) + Vec3(-6, -6, 20)) * 0.5), 1e-9);
    // Its middle is a square half as large, turned by an eighth: 2/3 of a prism is left.
    EXPECT_NEAR(measure(*ruled).volume, 144.0 * 20 * 2 / 3, 1e-6);
    expectSound(std::move(ruled));
}

TEST(ExactLoftGuides, FacesKeepTheirNamesWithAGuide) {
    const LoftSection foot{outline(kSquare), level(0)};
    const Guides at_corner = {side(kPi / 4, {std::hypot(6, 6), 0}, {5, 30}, 2)};
    const Guides at_side = {side(0, {6, 0}, {5, 30}, 2)};
    for (const Sections& sections :
         {Sections{foot, {circle({0, 0}, 5, 11), level(30)}},
          Sections{{circle({0, 0}, 6), level(0)}, {circle({0, 0}, 5, 11), level(30)}}}) {
        const SolidPtr plain = guided(sections, {});
        const SolidPtr steered = guided(sections, at_side);
        ASSERT_TRUE(plain && steered);
        EXPECT_EQ(faceNames(*steered), faceNames(*plain));
    }
    const SolidPtr cornered = guided({foot, {circle({0, 0}, 5, 11), level(30)}}, at_corner);
    ASSERT_TRUE(cornered);
    EXPECT_EQ(faceNames(*cornered),
              (std::set<std::string>{"loft/cap_bottom", "loft/cap_top", "loft/lofted:e1",
                                     "loft/lofted:e2", "loft/lofted:e3", "loft/lofted:e4"}));
}

TEST(ExactLoftGuides, GuidesThatGoRoundUnevenlyDivideTheSides) {
    const Guides guides = {across(on(0, 0), on(0.5, 40), 3),
                           across(on(kPi, 0), on(kPi - 0.4, 40), 3)};
    SolidPtr made = guided({disc(10, 0), disc(10, 40)}, guides);
    ASSERT_TRUE(made);
    EXPECT_EQ(sidesOf(*made), (Faces{.splines = 2}));
    EXPECT_EQ(faceNames(*made),
              (std::set<std::string>{"loft/cap_bottom", "loft/cap_top", "loft/lofted:e1/part:0",
                                     "loft/lofted:e1/part:1"}));
    expectSound(std::move(made));
}

// Between guides that are not as far apart and do not move the outline alike, how much a side bends
// changes at once where it goes over one: its hollow has a slight bend there of its own.
TEST(ExactLoftGuides, ASideThatBendsAtOnceIsHollowed) {
    using Bulges = std::array<double, 4>;
    constexpr std::array<double, 4> kAngles{0.0, 1.0, 3.0, 4.5};
    for (const Bulges& bulges : {Bulges{5, 2, 4, 1}, Bulges{5, -2, 4, 1}, Bulges{6, 1, 1, 1}}) {
        Guides guides;
        for (std::size_t i = 0; i < bulges.size(); ++i) {
            guides.push_back({{bow({10, 0}, {10, 40}, bulges[i])}, upright(kAngles[i])});
        }
        const auto part =
            guided({{circle({0, 0}, 10), level(0)}, {circle({0, 0}, 10), level(40)}}, guides);
        ASSERT_TRUE(part);
        const hz::blend_cases::AskedShell asked{1.0, {topo::TopologyID::fromTag("loft/cap_top")}};
        const auto hollow = asked.of(*part);
        ASSERT_EQ(hollow.outcome, BooleanOutcome::Made) << hollow.reason;
        const hz::blend_cases::Walls walls(*part, asked);
        std::mt19937 rng(1);
        EXPECT_EQ(walls.wrongWith(hollow, rng, 40), "");
        EXPECT_EQ(walls.wrongBySides(hollow, rng, 60), "");
    }
}

// ---- What is refused

TEST(ExactLoftGuides, SaysWhatIsWrongWithAGuide) {
    const Sections sections = {disc(10, 0), disc(10, 40)};
    const auto why = [&](const Entities& drawn) {
        return refusalOf(sections, {{drawn, upright(0)}});
    };
    const std::string touches = "; a guide touches the outline of every section";
    EXPECT_EQ(why({bow({10, 0}, {9, 40}, 3)}),
              "guide 1 misses section 2 by 1, at (9, 0, 40)" + touches);
    EXPECT_EQ(why({bow({10, 0}, {10, 30}, 3)}),
              "guide 1 does not come to the plane of section 2" + touches);
    EXPECT_EQ(why({straight({10, 0}, {14, 20}), straight({14, 20}, {10, 40})}),
              "guide 1 has a corner at (14, 0, 20); a guide goes on smoothly from one of its "
              "curves to the next");
    EXPECT_EQ(why(circle({10, 20}, 20)),
              "guide 1 is closed; a guide runs from the first section to the last");
    // It dips under the first section on its way.
    const auto dips = cubic({10, 0}, {14, -10}, {14, 30}, {10, 40});
    EXPECT_EQ(why({dips}).rfind("guide 1 turns back, or runs along the sections, at (", 0), 0U)
        << why({dips});
    EXPECT_NE(why({}), "");
    // Which one it is, where there are several, and which curve of it.
    EXPECT_EQ(refusalOf(sections,
                        {side(kPi, {10, 0}, {10, 40}, 3),
                         {{bow({10, 0}, {10, 40}, 3), bow({-10, 40}, {-10, 2}, 3)}, upright(0.5)}}),
              "guide 2 (curve 2) does not come to the plane of section 1" + touches);
    EXPECT_EQ(refusalOf(sections, {side(0, {10, 0}, {10, 40}, 3), side(0, {10, 0}, {10, 40}, 2)}),
              "guide 1 and guide 2 meet at section 1; guides stay apart");
}

TEST(ExactLoftGuides, SaysWhereGuidesDoNotGoTogether) {
    const Sections sections = {disc(10, 0), disc(10, 40)};
    EXPECT_EQ(refusalOf(sections, {across(on(0, 0), on(2, 40), 3), across(on(1, 0), on(1, 40), 3),
                                   across(on(4, 0), on(4, 40), 3)}),
              "the guides go round section 2 in another order than round section 1; guides do not "
              "cross");
    // Half a turn between two sections: halfway it is nothing.
    EXPECT_EQ(refusalOf(sections, {across(on(0, 0), on(kPi, 40), 3, {0, 1, 0}),
                                   across(on(kPi, 0), on(0, 40), 3, {0, -1, 0})}),
              "its guides turn the sections too far, or bring them to nothing, from one to the "
              "next; it needs another between them");
    // One that takes the sections through one another.
    const std::string folds =
        refusalOf(sections, {side(0, {10, 0}, {10, 40}, -12), side(kPi, {10, 0}, {10, 40}, -12)});
    EXPECT_EQ(folds, "the loft runs into itself: loft/lofted:e1 folds over or crosses itself");
}
