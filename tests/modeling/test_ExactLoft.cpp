// Exact lofts, straight and smooth: the catalogue (ExactSweptCases.h), what goes with what, what
// the faces are called, what is refused, and what comes after one.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactSweptCases.h"
#include "ExactSweptRandom.h"
#include "exactblend/Folds.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/Pattern.h"

using namespace hz::swept_cases;
using hz::boolean_cases::block;
using hz::boolean_cases::measure;
using hz::boolean_cases::namesOf;
using hz::model::exact::Between;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
namespace topo = hz::topo;
namespace geo = hz::geo;

namespace {

using SolidPtr = std::unique_ptr<topo::Solid>;
using Sections = std::vector<LoftSection>;

SolidPtr lofted(const Sections& sections, Between between = Between::Straight) {
    std::string why;
    SolidPtr made = hz::model::exact::loft(sections, between, "loft", &why);
    EXPECT_TRUE(made) << why;
    EXPECT_EQ(why, "");
    return made;
}

std::string refusalOf(const Sections& sections, Between between = Between::Straight) {
    std::string why;
    EXPECT_FALSE(hz::model::exact::loft(sections, between, "loft", &why));
    return why;
}

BooleanResult asResult(SolidPtr solid) {
    BooleanResult result;
    result.outcome = BooleanOutcome::Made;
    result.bodies.push_back(std::move(solid));
    return result;
}

/// Expects @p solid to be sound: exact all over, each name once.
void expectSound(SolidPtr solid) {
    hz::boolean_cases::expectSound(asResult(std::move(solid)), 1);
}

/// The kinds of the faces of @p solid but its two ends.
Faces sidesOf(const topo::Solid& solid) {
    Faces found;
    for (const topo::Face& face : solid.faces()) {
        const std::string& name = face.topoId.tag();
        if (name == "loft/cap_bottom" || name == "loft/cap_top") continue;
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

/// Places along an entity of a section, its ends among them.
std::vector<Vec2> alongOf(const hz::draft::DraftEntity& entity) {
    std::vector<Vec2> at;
    constexpr int kPlaces = 8;
    for (int i = 0; i <= kPlaces; ++i) {
        const double f = static_cast<double>(i) / kPlaces;
        const auto on = [&](Vec2 middle, double radius, double angle) {
            return middle + Vec2(std::cos(angle), std::sin(angle)) * radius;
        };
        if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(&entity)) {
            at.push_back(line->start() + (line->end() - line->start()) * f);
        } else if (const auto* arc = dynamic_cast<const hz::draft::DraftArc*>(&entity)) {
            at.push_back(
                on(arc->center(), arc->radius(), arc->startAngle() + arc->sweepAngle() * f));
        } else if (const auto* round = dynamic_cast<const hz::draft::DraftCircle*>(&entity)) {
            at.push_back(on(round->center(), round->radius(), 2 * kPi * f));
        }
    }
    return at;
}

std::vector<LoftCase> catalogue(double size) {
    std::vector<LoftCase> all = straightLofts(size);
    for (LoftCase& each : smoothLofts(size)) all.push_back(std::move(each));
    return all;
}

std::set<std::string> faceNames(const topo::Solid& solid) {
    const auto names = namesOf(solid).faces;
    return {names.begin(), names.end()};
}

const std::vector<Vec2> kSquare = {{-6, -6}, {6, -6}, {6, 6}, {-6, 6}};

}  // namespace

/// Every case of the catalogue, at a thousandth of its size, at its size, and 100,000 times that.
class ExactLoftCatalogue : public ::testing::TestWithParam<double> {};

TEST_P(ExactLoftCatalogue, HoldsWhatItsFormulaSays) {
    for (const LoftCase& each : catalogue(GetParam())) {
        SCOPED_TRACE(each.name);
        SolidPtr made = lofted(each.sections, each.between);
        if (!made) continue;
        EXPECT_NEAR(measure(*made).volume, each.volume, 1e-9 * each.volume);
        EXPECT_EQ(sidesOf(*made), each.faces);
        expectSound(std::move(made));
    }
}

INSTANTIATE_TEST_SUITE_P(Sizes, ExactLoftCatalogue, ::testing::Values(1.0, 1e-3, 1e5));

TEST(ExactLoftTest, EverySectionLiesOnIt) {
    for (const LoftCase& each : catalogue(1.0)) {
        SCOPED_TRACE(each.name);
        const SolidPtr made = lofted(each.sections, each.between);
        if (!made) continue;
        double most = 0.0;
        for (const LoftSection& section : each.sections) {
            for (const auto& entity : section.profile) {
                for (const Vec2& at : alongOf(*entity)) {
                    most = std::max(most, fromSides(*made, section.plane.localToWorld(at)));
                }
            }
        }
        EXPECT_LT(most, 1e-9);
    }
}

TEST(ExactLoftTest, ASmoothSideHasNoCrease) {
    int splines = 0;
    for (const LoftCase& each : smoothLofts()) {
        SCOPED_TRACE(each.name);
        const SolidPtr made = lofted(each.sections, each.between);
        if (!made) continue;
        for (const topo::Face& face : made->faces()) {
            const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
            if (on == nullptr) continue;
            ++splines;
            // It faces the same way just before and just after each of its knots.
            const geo::Interval us = on->uRange(), vs = on->vRange();
            const auto turnsAt = [&](double u, double v, bool isAlongU) {
                const double by = 1e-7;
                const Vec3 before = isAlongU ? on->normal(u - by, v) : on->normal(u, v - by);
                const Vec3 after = isAlongU ? on->normal(u + by, v) : on->normal(u, v + by);
                return before.cross(after).length();
            };
            double most = 0.0;
            for (const double f : {0.13, 0.5, 0.77}) {
                for (const double u : on->knotsU()) {
                    if (u <= us.min || u >= us.max) continue;
                    most = std::max(most, turnsAt(u, vs.min + (vs.max - vs.min) * f, true));
                }
                for (const double v : on->knotsV()) {
                    if (v <= vs.min || v >= vs.max) continue;
                    most = std::max(most, turnsAt(us.min + (us.max - us.min) * f, v, false));
                }
            }
            EXPECT_LT(most, 1e-5) << face.topoId.tag();
        }
    }
    EXPECT_GT(splines, 30);
}

// ---- What goes with what

TEST(ExactLoftTest, WhereASectionStartsAndWhichWayItGoesDoesNotMatter) {
    const std::vector<Vec2> foot = {{-7, -5}, {8, -4}, {5, 6}, {-3, 7}, {-8, 2}};
    const std::vector<Vec2> top = {{-4, -4}, {5, -5}, {4, 3}, {0, 6}, {-5, 1}};
    const double volume =
        measure(*lofted({{outline(foot), level(0)}, {outline(top, 11), level(9)}})).volume;
    for (std::size_t first = 0; first < top.size(); ++first) {
        for (const bool isTurned : {false, true}) {
            std::vector<Vec2> drawn = top;
            std::rotate(drawn.begin(), drawn.begin() + static_cast<std::ptrdiff_t>(first),
                        drawn.end());
            if (isTurned) std::reverse(drawn.begin(), drawn.end());
            for (const bool isPlaneTurned : {false, true}) {
                // The same places on a plane that faces the other way.
                hz::draft::SketchPlane plane = level(9);
                std::vector<Vec2> on = drawn;
                if (isPlaneTurned) {
                    plane = {{0, 0, 9}, {0, 0, -1}, {1, 0, 0}};
                    for (Vec2& corner : on) corner.y = -corner.y;
                }
                const SolidPtr made = lofted({{outline(foot), level(0)}, {outline(on, 11), plane}});
                ASSERT_TRUE(made);
                EXPECT_NEAR(measure(*made).volume, volume, 1e-12 * volume);
                expectSound(lofted({{outline(on, 11), plane}, {outline(foot), level(0)}}));
            }
        }
    }
}

TEST(ExactLoftTest, ArcsDoNotTurnItPastTheNearestCorners) {
    // Six corners over six, one side of each round, but not the one over the other: joined to the
    // corner over it each goes straight up.
    const auto sides = [](std::size_t round, std::uint64_t id) {
        const auto corners = regular(6, 5, 0);
        Entities all;
        for (std::size_t i = 0; i < 6; ++i) {
            const Vec2 a = corners[i], b = corners[(i + 1) % 6];
            if (i == round) {
                const double from = 2 * kPi * static_cast<double>(i) / 6;
                all.push_back(
                    std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, from, from + kPi / 3));
            } else {
                all.push_back(std::make_shared<hz::draft::DraftLine>(a, b));
            }
            all.back()->setId(id + i);
        }
        return all;
    };
    const SolidPtr made = lofted({{sides(0, 1), level(0)}, {sides(2, 11), level(10)}});
    ASSERT_TRUE(made);
    EXPECT_EQ(sidesOf(*made), (Faces{.flat = 4, .splines = 2}));
    const double segment = 25.0 / 2 * (kPi / 3 - std::sin(kPi / 3));
    const double hexagon = 25.0 * 1.5 * std::sqrt(3.0);
    // An arc that goes over into its chord: a third of what is between them for one that shrank to
    // a point, and as much again and a half as it goes evenly, each halfway up half as high.
    EXPECT_GT(measure(*made).volume, 10 * hexagon + 10 * segment * 0.9);
    EXPECT_LT(measure(*made).volume, 10 * hexagon + 10 * segment * 1.1);
}

TEST(ExactLoftTest, ACornerGoesToTheMiddleOfWhatRoundsIt) {
    const std::vector<Vec2> box = {{-7, -5}, {7, -5}, {7, 5}, {-7, 5}};
    for (const double radius : {4.9, 2.0, 0.1, 1e-3}) {
        const SolidPtr made = lofted(
            {{outline(box), level(0)}, {rounded(14, 10, radius, 21), level(10)}}, Between::Smooth);
        ASSERT_TRUE(made);
        EXPECT_EQ(faceNames(*made),
                  (std::set<std::string>{
                      "loft/cap_bottom", "loft/cap_top", "loft/lofted:e1/to:e28",
                      "loft/lofted:e1/to:e21", "loft/lofted:e1/to:e22", "loft/lofted:e2/to:e22",
                      "loft/lofted:e2/to:e23", "loft/lofted:e2/to:e24", "loft/lofted:e3/to:e24",
                      "loft/lofted:e3/to:e25", "loft/lofted:e3/to:e26", "loft/lofted:e4/to:e26",
                      "loft/lofted:e4/to:e27", "loft/lofted:e4/to:e28"}))
            << radius;
    }
}

TEST(ExactLoftTest, WhereACircleIsDividedIsNoCorner) {
    // From a circle on to one as large, and from there to corners: the seam of the first is
    // wherever its sketch has it, and turns nothing.
    const auto at = [](double height, double turned) {
        return hz::draft::SketchPlane({0, 0, height}, {0, 0, 1},
                                      {std::cos(turned), std::sin(turned), 0});
    };
    const double pipe = 250 * kPi;
    for (const int corners : {3, 4, 6}) {
        const LoftSection top = {outline(regular(corners, 8, 0.2), 21), level(20)};
        const Sections last = {{circle({0, 0}, 5, 11), level(10)}, top};
        const double one = measure(*lofted(last)).volume;
        double smooth = 0.0;
        for (const double turned : {0.0, 0.3, kPi / 4, 1.0, 2.5}) {
            Sections all = last;
            all.insert(all.begin(), {circle({0, 0}, 5), at(0, turned)});
            const SolidPtr made = lofted(all);
            ASSERT_TRUE(made);
            EXPECT_NEAR(measure(*made).volume, pipe + one, 1e-9 * pipe) << corners << ' ' << turned;
            EXPECT_EQ(made->faceCount(), static_cast<std::size_t>(corners) + 3);
            expectSound(lofted(all));
            const double round = measure(*lofted(all, Between::Smooth)).volume;
            if (turned == 0.0) smooth = round;
            EXPECT_NEAR(round, smooth, 1e-9 * smooth) << corners << ' ' << turned;
        }
        // Between two such, through circles only: as large as its parts.
        Sections both = {{outline(regular(corners, 8, 0.2), 1), level(-10)}};
        for (int k = 0; k < 3; ++k) {
            both.push_back({circle({0, 0}, 5, 100 + static_cast<std::uint64_t>(k)),
                            at(10.0 * k, 0.4 * k + 0.1)});
        }
        both.push_back({outline(regular(corners, 8, 0.2), 21), level(30)});
        EXPECT_NEAR(measure(*lofted(both)).volume, 2 * pipe + 2 * one, 1e-9 * pipe) << corners;
        expectSound(lofted(both));
    }
}

TEST(ExactLoftTest, OfTwoWaysAsNearItTurnsCounterClockwise) {
    // A square over one turned by an eighth, and a triangle upside down over one: whichever corner
    // it is drawn from.
    for (const int corners : {3, 4, 5}) {
        const double half = kPi / corners;
        std::vector<Vec2> top = regular(corners, 5, half);
        for (int first = 0; first < corners; ++first) {
            std::rotate(top.begin(), top.begin() + 1, top.end());
            for (const bool isTurned : {false, true}) {
                std::vector<Vec2> drawn = top;
                if (isTurned) std::reverse(drawn.begin(), drawn.end());
                const SolidPtr made = lofted(
                    {{outline(regular(corners, 5, 0)), level(0)}, {outline(drawn, 11), level(10)}});
                ASSERT_TRUE(made);
                int found = 0;
                for (const topo::Edge& edge : made->edges()) {
                    Vec3 a = edge.halfEdge->origin->point, b = edge.halfEdge->twin->origin->point;
                    if (a.z > b.z) std::swap(a, b);
                    if (a.z > 1 || b.z < 9 || a.distanceTo(Vec3(5, 0, 0)) > 1e-9) continue;
                    ++found;
                    EXPECT_LT(b.distanceTo(Vec3(5 * std::cos(half), 5 * std::sin(half), 10)), 1e-9)
                        << corners << ' ' << first << ' ' << isTurned;
                }
                EXPECT_EQ(found, 1);
            }
        }
    }
}

TEST(ExactLoftTest, ANarrowSideThatBendsIsClearOfItself) {
    // A duct with a corner cut off by next to nothing, through four sections that lean this way and
    // that. The side there is a ribbon, which bends and winds but does not come back to itself.
    struct At {
        Vec3 origin, normal, x;
        double half;
    };
    const std::vector<At> places = {
        {{-5, 6, 0}, {-0.09952422, -0.2150851, 0.97151085}, {0.89548716, 0.40631409, 0.181691}, 6},
        {{5, -4, 12},
         {-0.22964493, 0.16188747, 0.95971644},
         {0.97315209, 0.05382975, 0.22377972},
         6.5},
        {{-3, 4, 24},
         {0.07435814, 0.03184978, 0.99672286},
         {0.91857913, 0.38687088, -0.08089068},
         4.5},
        {{3, 5, 36},
         {0.24706554, 0.28375062, 0.92652264},
         {0.87987343, 0.33486281, -0.33717895},
         8}};
    double before = 0.0;
    for (const double cut : {1.0, 0.2, 0.02, 0.002}) {
        Sections sections;
        for (const At& at : places) {
            const double x = at.half;
            const Vec3 along = (at.x - at.normal * at.normal.dot(at.x)).normalized();
            sections.push_back({outline({{-x, -5}, {x, -5}, {x, 5 - cut}, {x - cut, 5}, {-x, 5}},
                                        10 * sections.size() + 1),
                                {at.origin, at.normal.normalized(), along}});
        }
        const SolidPtr made = lofted(sections, Between::Smooth);
        ASSERT_TRUE(made) << cut;
        const double volume = measure(*made).volume;
        EXPECT_GT(volume, before) << cut;
        before = volume;
        expectSound(lofted(sections, Between::Smooth));
    }
    EXPECT_NEAR(before, 4281.185, 0.01);
}

// ---- Names

TEST(ExactLoftTest, ASideIsNamedForWhereItStarts) {
    const auto small = regular(4, 5, kPi / 4);
    const Sections three = {{outline(kSquare), level(0)},
                            {outline(small, 11), level(6)},
                            {outline(kSquare, 21), level(12)}};
    const SolidPtr straight = lofted(three);
    EXPECT_EQ(
        faceNames(*straight),
        (std::set<std::string>{
            "loft/cap_bottom", "loft/cap_top", "loft/lofted:e1/level:0", "loft/lofted:e2/level:0",
            "loft/lofted:e3/level:0", "loft/lofted:e4/level:0", "loft/lofted:e1/level:1",
            "loft/lofted:e2/level:1", "loft/lofted:e3/level:1", "loft/lofted:e4/level:1"}));
    const std::set<std::string> one = {"loft/cap_bottom", "loft/cap_top",   "loft/lofted:e1",
                                       "loft/lofted:e2",  "loft/lofted:e3", "loft/lofted:e4"};
    EXPECT_EQ(faceNames(*lofted(three, Between::Smooth)), one);
    EXPECT_EQ(faceNames(*lofted({three[0], three[1]})), one);
    EXPECT_EQ(faceNames(*lofted({three[0], three[1]}, Between::Smooth)), one);
    const auto edges = namesOf(*straight).edges;
    EXPECT_EQ(edges.count("loft/edge:lofted:e1/level:0|lofted:e1/level:1"), 1U);
    EXPECT_EQ(edges.count("loft/edge:cap_bottom|lofted:e3/level:0"), 1U);
}

TEST(ExactLoftTest, SidesThatShareACurveAreToldByWhatTheyGoTo) {
    const Sections up = {{outline(kSquare), level(0)}, {circle({0, 0}, 5, 11), level(10)}};
    EXPECT_EQ(faceNames(*lofted(up)),
              (std::set<std::string>{"loft/cap_bottom", "loft/cap_top", "loft/lofted:e1",
                                     "loft/lofted:e2", "loft/lofted:e3", "loft/lofted:e4"}));
    EXPECT_EQ(faceNames(*lofted({up[1], up[0]})),
              (std::set<std::string>{"loft/cap_bottom", "loft/cap_top", "loft/lofted:e11/to:e1",
                                     "loft/lofted:e11/to:e2", "loft/lofted:e11/to:e3",
                                     "loft/lofted:e11/to:e4"}));
}

// ---- What is refused

TEST(ExactLoftTest, SaysWhichSectionItCannotUse) {
    const LoftSection square{outline(kSquare), level(0)};
    const LoftSection above{outline(kSquare, 11), level(10)};
    EXPECT_EQ(refusalOf({}), "a loft needs at least two sections");
    EXPECT_EQ(refusalOf({square}), "a loft needs at least two sections");
    {
        Entities open = outline(kSquare, 11);
        open.pop_back();
        EXPECT_EQ(refusalOf({square, {open, level(10)}}).rfind("section 2: ", 0), 0U);
        EXPECT_EQ(refusalOf({square, {{}, level(10)}}).rfind("section 2: ", 0), 0U);
    }
    {
        Entities holed = outline(kSquare, 11);
        holed.push_back(circle({0, 0}, 2, 21).front());
        EXPECT_EQ(refusalOf({square, {holed, level(10)}}),
                  "section 2 has a hole in it; a loft joins one closed outline to the next");
        Entities two = circle({-3, 0}, 2, 21);
        two.push_back(circle({3, 0}, 2, 22).front());
        EXPECT_EQ(
            refusalOf({{two, level(0)}, above}),
            "section 1 has more than one outline; a loft joins one closed outline to the next");
    }
    const std::string inPlane =
        "section 2 is in the plane of section 1; a loft joins sections that are apart";
    EXPECT_EQ(refusalOf({square, square}), inPlane);
    EXPECT_EQ(refusalOf({square, {outline(kSquare, 11), level(0, {30, 0})}, above}), inPlane);
    EXPECT_EQ(refusalOf({square, above, square}),
              "the last section is centred where the first is; a loft runs from one to the other");
    // Straight along the plane of one of two that stand square to one another.
    EXPECT_EQ(refusalOf({square, {outline(kSquare, 11), {{20, 0, 0}, {1, 0, 0}, {0, 1, 0}}}}),
              "the loft goes from section 1 to section 2 along the plane of one of them, not "
              "through it");
}

TEST(ExactLoftTest, OneThatRunsIntoItselfIsRefused) {
    const LoftSection foot{outline(kSquare), level(0)};
    const double lean = 1.2;
    const hz::draft::SketchPlane through({0, 0, 3}, {std::sin(lean), 0, std::cos(lean)},
                                         {std::cos(lean), 0, -std::sin(lean)});
    // The second goes through the first one's plane: a side is a bow tie.
    EXPECT_EQ(refusalOf({foot, {outline(kSquare, 11), through}}),
              "the loft runs into itself: loft/lofted:e1 crosses itself");
    // Up, and down again through its own wall.
    const Sections back = {{outline(kSquare), level(0)},
                           {outline(regular(4, 5, kPi / 4), 11), level(10)},
                           {outline(regular(4, 8, kPi / 4), 21), level(5)}};
    const std::string why = refusalOf(back);
    EXPECT_EQ(why.rfind("the loft runs into itself: loft/", 0), 0U) << why;
    EXPECT_EQ(why.substr(why.size() - 6), " cross") << why;
    // Which it does not where the last is inside.
    Sections cup = back;
    cup.back().profile = outline(regular(4, 5.5, kPi / 4), 21);
    expectSound(lofted(cup));
    // Between which two, where there are several.
    const std::string level2 =
        refusalOf({foot,
                   {outline(kSquare, 11), level(10)},
                   {outline(kSquare, 21), {{0, 0, 13}, through.normal(), through.xAxis()}}});
    EXPECT_EQ(level2,
              "the loft runs into itself between section 2 and section 3: loft/lofted:e1/level:1 "
              "crosses itself");
}

TEST(ExactLoftTest, SaysWhyItsSidesDoNotJoin) {
    // Two that touch: along a side of both, and where two circles have one place.
    const auto leaning = [](Vec3 at) {
        return hz::draft::SketchPlane(at, {std::sqrt(0.5), 0, std::sqrt(0.5)},
                                      {std::sqrt(0.5), 0, -std::sqrt(0.5)});
    };
    const std::vector<Vec2> beside = {{0, -2}, {4, -2}, {4, 2}, {0, 2}};
    EXPECT_EQ(refusalOf({{outline(beside), level(0)}, {outline(beside, 11), leaning({0, 0, 0})}}),
              "section 1 and section 2 meet; a loft joins sections that are apart");
    EXPECT_EQ(
        refusalOf({{circle({2, 0}, 2), level(0)}, {circle({2, 0}, 2, 11), leaning({0, 0, 0})}}),
        "section 1 and section 2 meet; a loft joins sections that are apart");
    // A side that has no width at a section, as two corners of the next are one there.
    const std::vector<Vec2> cut = {{-6, -6}, {6, -6}, {6, 6 - 1e-5}, {6 - 1e-5, 6}, {-6, 6}};
    const std::vector<Vec2> small = {{-0.3, -0.3}, {0.3, -0.3}, {0.3, 0.3}, {-0.3, 0.3}};
    for (const Between between : {Between::Straight, Between::Smooth}) {
        const std::string why = refusalOf({{outline(small), level(0)},
                                           {outline(cut, 11), level(5)},
                                           {outline(small, 21), level(10)}},
                                          between);
        EXPECT_EQ(why.find("a side of it would be too narrow at section"), 0U) << why;
    }
}

TEST(ExactLoftTest, ManySectionsAndNarrowSidesAreSoonDone) {
    // Sections of all kinds, one over the other, with sides next to nothing wide between them; and
    // a duct with a tiny rounding through sections turned this way and that. Each was looked at for
    // seconds, side against side.
    Sections all;
    for (int i = 0; i < 12; ++i) {
        const auto id = static_cast<std::uint64_t>(100 * i + 1);
        const hz::draft::SketchPlane at =
            level(8.0 * i, {3 * std::sin(0.7 * i), 3 * std::cos(0.7 * i)});
        if (i % 4 == 0) {
            all.push_back({circle({0, 0}, 5, id), at});
        } else if (i % 4 == 2) {
            all.push_back({rounded(10, 8, 1.5, id), at});
        } else {
            all.push_back(
                {outline(i % 4 == 1 ? regular(4, 6, kPi / 4) : regular(6, 5.5, 0), id), at});
        }
    }
    const SolidPtr made = lofted(all, Between::Smooth);
    ASSERT_TRUE(made);
    EXPECT_NEAR(measure(*made).volume, 6743.673969, 1e-4);
    EXPECT_NEAR(measure(*lofted(all)).volume, 6771.333346, 1e-4);

    Sections duct;
    for (int k = 0; k < 5; ++k) {
        const double a = k * kPi / 8, turned = (k % 2) * 0.3;
        const hz::draft::SketchPlane plane({30 * (1 - std::cos(a)), 0, 30 * std::sin(a)},
                                           {std::sin(a), 0, std::cos(a)},
                                           {std::cos(a), 0, -std::sin(a)});
        duct.push_back(
            {rounded(12 - (k % 2) * 3, 10 + k, 1e-3, static_cast<std::uint64_t>(10 * k + 1)),
             {plane.origin(), plane.normal(),
              plane.xAxis() * std::cos(turned) + plane.yAxis() * std::sin(turned)}});
    }
    const SolidPtr round = lofted(duct, Between::Smooth);
    ASSERT_TRUE(round);
    EXPECT_NEAR(measure(*round).volume, 5657.500402, 1e-4);
}

TEST(ExactLoftTest, ASmoothOneSaysWhereAStraightOneWouldDo) {
    // A waist that a curve through all three narrows further, to less than nothing.
    const std::vector<Vec2> waist = regular(4, 0.7, kPi / 4);
    const Sections bend = {{outline(kSquare), level(0)},
                           {outline(waist, 11), level(4)},
                           {outline(kSquare, 21), level(40)}};
    const std::string suggests = "; straight between its sections it does not";
    const std::string why = refusalOf(bend, Between::Smooth);
    EXPECT_EQ(why.rfind("the loft runs into itself", 0), 0U) << why;
    ASSERT_GT(why.size(), suggests.size());
    EXPECT_EQ(why.substr(why.size() - suggests.size()), suggests) << why;
    expectSound(lofted(bend));
}

/// Fifty random lofts from the seed after so many.
class ExactLoftAtRandom : public ::testing::TestWithParam<unsigned> {};

TEST_P(ExactLoftAtRandom, IsRightOrRunsIntoItself) {
    int made = 0, crossed = 0;
    for (unsigned seed = GetParam() + 1; seed <= GetParam() + 50; ++seed) {
        std::mt19937 rng(seed);
        const RandomLoft one = randomLoft(rng, std::uniform_real_distribution<double>(0, 1)(rng));
        SCOPED_TRACE("seed " + std::to_string(seed) + ", " + one.drawn.name);
        std::string why;
        SolidPtr solid =
            hz::model::exact::loft(one.drawn.sections, one.drawn.between, "loft", &why);
        if (solid) {
            ++made;
            EXPECT_NEAR(measure(*solid).volume, one.drawn.volume, 1e-9 * one.drawn.volume);
            expectSound(std::move(solid));
            // A mesh is off its sides by its chords, so that two that lie close may cross in it.
            // They do not in one that is fine enough. (Seed 75's do up to 96 across. What a seed
            // draws is not the same with every standard library.)
            int crossings = 1;
            for (int across = 8; crossings > 0 && across <= 128; across *= 4) {
                crossings = crossingsOf(meshOf(one, across, across));
            }
            EXPECT_EQ(crossings, 0);
            continue;
        }
        EXPECT_EQ(why.rfind("the loft runs into itself", 0), 0U) << why;
        crossed += crossingsOf(meshOf(one, 12, 12)) > 0 ? 1 : 0;
    }
    EXPECT_GT(made, 35);
    EXPECT_GT(crossed, 1);
}

INSTANTIATE_TEST_SUITE_P(Seeds, ExactLoftAtRandom, ::testing::Values(0U, 50U, 100U));

// ---- What comes after one

/// Each of the catalogue with a corner taken off, or with a hole across it, off its middle.
class ExactLoftCut : public ::testing::TestWithParam<const char*> {};

TEST_P(ExactLoftCut, AddsUp) {
    const SolidPtr tool =
        GetParam() == std::string("ACorner")
            ? block({0.31, 0.17, -3.1}, {20, 21, 4.3})
            : hz::boolean_cases::rod({-30, 0.4, 3.3}, {30, -0.7, 4.1}, 0.9, {0, 0, 1});
    std::map<std::string, int> refused;
    int made = 0, asked = 0;
    for (const LoftCase& each : catalogue(1.0)) {
        SCOPED_TRACE(each.name);
        const SolidPtr part = lofted(each.sections, each.between);
        if (!part) continue;
        asked += 3;
        made += hz::boolean_cases::expectAddsUp(*part, *tool, refused);
    }
    EXPECT_EQ(made, asked);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " times: " << why;
}

INSTANTIATE_TEST_SUITE_P(Tools, ExactLoftCut, ::testing::Values("ACorner", "AHole"),
                         [](const auto& tool) { return std::string(tool.param); });

TEST(ExactLoftTest, CopiesAndMirrorImagesAreAsLarge) {
    for (const LoftCase& each : catalogue(1.0)) {
        SCOPED_TRACE(each.name);
        const SolidPtr part = lofted(each.sections, each.between);
        if (!part) continue;
        for (const hz::math::Mat4& by :
             {hz::math::Mat4::reflection({1, 2, 3}, {0.36, 0.48, 0.8}),
              hz::math::Mat4::translation({50, -20, 7}) * hz::math::Mat4::rotationZ(0.7)}) {
            std::string why;
            SolidPtr copy = hz::model::Pattern::transformed(*part, by, &why);
            ASSERT_TRUE(copy) << why;
            EXPECT_NEAR(measure(*copy).volume, each.volume, 1e-9 * each.volume);
            expectSound(std::move(copy));
        }
    }
}

// ---- Where and how it is drawn

TEST(ExactLoftTest, FarFromTheOriginItIsTheSame) {
    const Vec3 far{3e5, -2e5, 1e5};
    for (LoftCase each : catalogue(1.0)) {
        SCOPED_TRACE(each.name);
        for (LoftSection& section : each.sections) {
            section.plane = {section.plane.origin() + far, section.plane.normal(),
                             section.plane.xAxis()};
        }
        SolidPtr made = lofted(each.sections, each.between);
        if (!made) continue;
        EXPECT_NEAR(measure(*made).volume, each.volume, 1e-8 * each.volume);
        EXPECT_EQ(sidesOf(*made), each.faces);
        expectSound(std::move(made));
    }
}

TEST(ExactLoftTest, ASketchsOwnGapsAreClosed) {
    // Corners that miss by most of what a sketch may.
    const auto gapped = [](std::vector<Vec2> corners, std::uint64_t id) {
        Entities lines;
        const double gap = 7e-7;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const Vec2 a = corners[i], b = corners[(i + 1) % corners.size()];
            const Vec2 aside = Vec2(-(b - a).y, (b - a).x) / (b - a).length();
            lines.push_back(std::make_shared<hz::draft::DraftLine>(a + aside * (gap / 2),
                                                                   b + aside * (gap / 2)));
            lines.back()->setId(id + i);
        }
        return lines;
    };
    for (const Between between : {Between::Straight, Between::Smooth}) {
        const auto small = regular(4, 5, kPi / 4 + 0.1);
        const double volume = measure(*lofted({{outline(kSquare), level(0)},
                                               {outline(small, 11), level(6)},
                                               {outline(kSquare, 21), level(12)}},
                                              between))
                                  .volume;
        SolidPtr made = lofted({{gapped(kSquare, 1), level(0)},
                                {gapped(small, 11), level(6)},
                                {gapped(kSquare, 21), level(12)}},
                               between);
        ASSERT_TRUE(made);
        EXPECT_NEAR(measure(*made).volume, volume, 1e-3);
        expectSound(std::move(made));
    }
}

// ---- Whether something runs into itself, told by planes between its parts

namespace {

using hz::model::exact::goTogether;
using hz::model::exact::isClearOfItself;
using hz::model::exact::isPlaneBetween;

}  // namespace

TEST(ExactApartTest, SomeWayGoesWithAllOfThemWhereTheyAreInHalfOfTheBall) {
    EXPECT_FALSE(goTogether({}));
    EXPECT_TRUE(goTogether({{0, 0, 1}}));
    EXPECT_FALSE(goTogether({{0, 0, 1}, {0, 0, -1}}));
    // A cone of ways that opens to just short of flat, and just past it.
    for (const double off : {1.0, 0.1, 1e-3, 1e-5}) {
        for (const double sign : {1.0, -1.0}) {
            std::vector<Vec3> ways;
            for (int i = 0; i < 40; ++i) {
                const double angle = 2 * kPi * i / 40;
                ways.push_back(Vec3(std::cos(angle), std::sin(angle), off).normalized());
            }
            ways.push_back(Vec3(0, 0, sign));
            EXPECT_EQ(goTogether(ways), sign > 0.0) << off;
        }
    }
}

TEST(ExactApartTest, ThereIsAPlaneBetweenTwoHullsThatDoNotMeet) {
    std::mt19937 rng(5);
    const auto real = [&](double lo, double hi) {
        return std::uniform_real_distribution<double>(lo, hi)(rng);
    };
    int apart = 0;
    for (int k = 0; k < 2000; ++k) {
        // Points on either side of a plane, by a gap or over it.
        const Vec3 normal = Vec3(real(-1, 1), real(-1, 1), real(-1, 1)).normalized();
        const double gap = real(-0.02, 0.02);
        std::vector<Vec3> a, b;
        for (int i = 0; i < 12; ++i) {
            for (auto* side : {&a, &b}) {
                Vec3 at(real(-5, 5), real(-5, 5), real(-5, 5));
                const double sign = side == &a ? -1.0 : 1.0;
                at = at + normal * (sign * (std::abs(at.dot(normal)) + gap / 2) - at.dot(normal));
                side->push_back(at);
            }
        }
        const bool found = isPlaneBetween(a, b, {}, 0.0);
        if (gap > 1e-9) {
            EXPECT_TRUE(found) << k << ' ' << gap;
            ++apart;
        }
        // Never where a point of one is in the hull of the other.
        a.push_back((b[0] + b[1] + b[2] + b[3]) / 4.0);
        EXPECT_FALSE(isPlaneBetween(a, b, {}, 0.0)) << k;
    }
    EXPECT_GT(apart, 800);
}

TEST(ExactApartTest, ASheetThatComesBackThroughItselfIsFound) {
    // A strip along x that goes round in a loop as its second parameter goes on: as wide as it
    // comes back over its start, or short of it.
    const auto strip = [](const std::vector<Vec2>& way) {
        std::vector<std::vector<Vec3>> points;
        std::vector<std::vector<double>> weights;
        for (const double x : {0.0, 2.0}) {
            auto& row = points.emplace_back();
            for (const Vec2& at : way) row.emplace_back(x, at.x, at.y);
            weights.emplace_back(way.size(), 1.0);
        }
        return geo::NurbsSurface(points, weights, {0, 0, 1, 1}, {0, 0, 0, 0, 1, 1, 1, 1}, 1, 3);
    };
    EXPECT_FALSE(isClearOfItself(strip({{0, 0}, {10, 6}, {-6, 6}, {4, 0}}), 1e-6));
    EXPECT_TRUE(isClearOfItself(strip({{0, 0}, {3, 6}, {1, 6}, {4, 0}}), 1e-6));
    EXPECT_TRUE(isClearOfItself(strip({{0, 0}, {-6, 6}, {10, 6}, {4, 0}}), 1e-6));
    // One that folds back over itself along a line.
    EXPECT_FALSE(isClearOfItself(strip({{0, 0}, {8, 0}, {-4, 0}, {4, 0}}), 1e-6));
}
