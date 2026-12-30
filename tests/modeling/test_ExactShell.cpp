// Exact shells: parts hollowed to walls of one thickness (ExactShellCases.h), what the faces are
// called, and what is refused.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactShellCases.h"
#include "ExactShellOracle.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/Pattern.h"

using namespace hz::blend_cases;
using hz::boolean_cases::block;
using hz::boolean_cases::measure;
using hz::boolean_cases::namesOf;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
using hz::model::exact::RefaceResult;
namespace topo = hz::topo;

namespace {

const Vec3 kTop{10, 10, 10};

std::vector<topo::TopologyID> facesAt(const topo::Solid& part, const std::vector<Vec3>& on) {
    std::vector<topo::TopologyID> all;
    for (const Vec3& at : on) all.push_back(faceAt(part, at).topoId);
    return all;
}

RefaceResult shelled(const SolidPtr& part, double thickness, const std::vector<Vec3>& open) {
    return hz::model::exact::shell(*part, thickness, facesAt(*part, open), "shell");
}

/// Expects @p result, a shell of @p part, to be @p count sound bodies of @p volume, and right
/// wherever it is looked at, @p looks times.
void expectShell(RefaceResult result, const topo::Solid& part, const AskedShell& asked,
                 std::size_t count, double volume, double within, int looks = 300) {
    if (result.outcome == BooleanOutcome::Made) {
        std::mt19937 rng(1);
        EXPECT_EQ(Walls(part, asked).wrongWith(result, rng, looks), "");
    }
    BooleanResult as;
    as.outcome = result.outcome;
    as.reason = std::move(result.reason);
    as.bodies = std::move(result.bodies);
    hz::boolean_cases::expectSound(as, count);
    EXPECT_NEAR(measure(as).volume, volume, within);
}

std::string refusalOf(const SolidPtr& part, double thickness, const std::vector<Vec3>& open) {
    const RefaceResult result = shelled(part, thickness, open);
    EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
    EXPECT_TRUE(result.bodies.empty());
    EXPECT_NE(result.reason, "");
    return result.reason;
}

const std::string kTooThick = "the wall is too thick for this part: ";

}  // namespace

class ExactShellCatalogue : public ::testing::TestWithParam<ShellCase> {};

TEST_P(ExactShellCatalogue, HoldsWhatItsFormulaSays) {
    const ShellCase& each = GetParam();
    const SolidPtr part = each.part();
    EXPECT_NEAR(measure(*part).volume, each.before, 1e-9 * each.before);
    expectShell(each.made(*part), *part, {each.thickness, each.ids(*part)}, each.bodies, each.after,
                1e-9 * each.before);
}

INSTANTIATE_TEST_SUITE_P(Cases, ExactShellCatalogue, ::testing::ValuesIn(shellCatalogue()),
                         [](const auto& info) { return info.param.name; });

TEST(ExactShellTest, AnEndIsSquareWhereTheWallLeansOutOverARound) {
    // A cone that leans in by 45 degrees, its foot rounded: the inner side of the cone would come
    // up in the round, between where that ends on the foot and where it ends on the cone.
    const SolidPtr cone = turned("cone", {{0, 0}, {5, 0}, {0, 5}});
    const SolidPtr part = shells::rounded(cone, {shells::around(5, 0)}, 0.2);
    const double wall = 0.3;
    const double from = 5.0 - 0.2 * (1.0 + shells::kSqrt2);  // where the round ends on the foot
    const double inner = 5.0 - wall * shells::kSqrt2;        // the inner cone's radius there
    ASSERT_GT(inner, from);
    const double hollow = kPi * from * from * (inner - from) + kPi * from * from * from / 3.0;
    const AskedShell asked{wall, facesAt(*part, {{1, 1, 0}})};
    expectShell(asked.of(*part), *part, asked, 1, measure(*part).volume - hollow, 1e-7);
}

TEST(ExactShellTest, ANarrowBevelGoesWithoutTheFaceBesideItsEnds) {
    // Not quite half a ball, between a level face and one that leans up from it by a tenth of a
    // radian, whose rim is bevelled by less than the wall. The bevel and the level face have the
    // same two edges between them, at the bevel's ends: inside, the bevel alone has no place
    // left, and opened alone it has none for the hollow to come out by.
    const double lean = 0.1;
    const auto leaning = [&](double x) { return -x * std::tan(lean); };  // to the left of x = 0
    const SolidPtr whole =
        one(ball({0, 0, 0}, 5),
            shells::underBoth({{0, 0}, {9, 0}, {9, 9}, {-9, 9}, {-9, leaning(-9)}},
                              {{-9, -1}, {9, -1}, {9, 9}, {-9, 9}}),
            BooleanType::Intersect);
    const Vec3 rim(-4 * std::cos(lean), 3, 4 * std::sin(lean));
    const SolidPtr part = shells::bevelled(whole, {rim}, 0.1);
    std::vector<topo::TopologyID> bevel;
    for (const topo::Face& face : part->faces()) {
        if (face.topoId.tag().rfind("bevel/chamfer/", 0) == 0) bevel.push_back(face.topoId);
    }
    ASSERT_EQ(bevel.size(), 1U);

    const double wall = 0.2;
    const double radius = 5 - wall;
    const auto isOpen = [&](int which, int face) { return which == face; };
    const RefaceResult shut = AskedShell{wall, bevel}.of(*part);
    EXPECT_EQ(shut.outcome, BooleanOutcome::Refused);
    EXPECT_NE(shut.reason.find("there is no room to open bevel/chamfer/"), std::string::npos)
        << shut.reason;
    for (const int open : {1, 2}) {  // the level face or the other too
        AskedShell asked{wall, bevel};
        if (isOpen(open, 1)) asked.open.push_back(faceAt(*part, {3, 0, 0}).topoId);
        if (isOpen(open, 2)) asked.open.push_back(faceAt(*part, {-3, 0, leaning(-3)}).topoId);
        const double level = isOpen(open, 1) ? 0 : wall;
        const double off = isOpen(open, 2) ? 0 : wall;
        // The inside, cut across x: what is over the higher of the two faces in a round.
        const auto slice = [&](double x) {
            const double round = std::sqrt(std::max(0.0, radius * radius - x * x));
            const double low = std::max(level, leaning(x) + off / std::cos(lean));
            if (low >= round) return 0.0;
            return round * round * std::acos(low / round) -
                   low * std::sqrt(round * round - low * low);
        };
        const auto between = [&](double from, double to) {  // as even at the ends as between
            return shells::integral(
                       [&](double u) {
                           return slice(from + (to - from) * 0.5 * (1 - std::cos(u))) * std::sin(u);
                       },
                       0, kPi) *
                   0.5 * (to - from);
        };
        const double ridge = (off / std::cos(lean) - level) / std::tan(lean);
        const double left =
            off * std::sin(lean) - std::sqrt(radius * radius - off * off) * std::cos(lean);
        const double right = std::sqrt(radius * radius - level * level);
        const double hollow = between(left, ridge) + between(ridge, right);
        expectShell(asked.of(*part), *part, asked, 1, measure(*part).volume - hollow, 1e-7);
    }
}

TEST(ExactShellTest, ARoundBevelMayEndSoonerInside) {
    // A box of 3, open at the top, its lower left edge rounded by 0.4 and then the rim round its
    // front bevelled by 0.3, which goes round that as a part of a cone. Inside, the cone comes to
    // its tip before the far end of what the bevel's flat parts and it go over into one another in.
    const double side = 3.0;
    const double round = 0.4;
    const double leg = 0.3;
    const SolidPtr box = hz::boolean_cases::renamed(block({0, 0, 0}, {side, side, side}), "box");
    const SolidPtr part =
        shells::bevelled(shells::rounded(box, {{0, 1.5, 0}}, round), {{1.5, 0, 0}}, leg);
    // What there is at a depth from the front, or in it, is a square with one corner rounded.
    const auto square = [&](double from, double in, double far) {
        const double left = std::max(0.0, round - in);
        return (far - in) * (from - in) - (1 - kPi / 4) * left * left;
    };
    const double whole =
        shells::integral([&](double y) { return square(side, leg - y, side); }, 0, leg) +
        (side - leg) * square(side, 0, side);
    for (const double wall : {0.1, 0.142, 0.15, 0.2, 0.24}) {
        SCOPED_TRACE(wall);
        // The bevel's plane goes in by the wall, and so do the sides.
        const double bevel = leg + wall * shells::kSqrt2;
        const double tip = std::max(wall, bevel - round);
        const auto inside = [&](double y) {
            return square(side - wall, std::max(wall, bevel - y), side);
        };
        const double hollow = shells::integral(inside, wall, tip) +
                              shells::integral(inside, tip, bevel - wall) +
                              (side - bevel) * inside(bevel);
        const AskedShell asked{wall, facesAt(*part, {{1.5, 1.5, side}})};
        expectShell(asked.of(*part), *part, asked, 1, whole - hollow, 1e-9);
    }
}

TEST(ExactShellTest, AFaceMayShrinkToNothingInside) {
    // A round between the side and the end of a piece of a rod, cut off by a ring: where the wall
    // is thicker than the round is large, the rod's side has no inner face left.
    const SolidPtr whole = randomPart(1157, false);
    ASSERT_NE(whole, nullptr);
    const auto edge = std::find_if(whole->edges().begin(), whole->edges().end(), [](const auto& e) {
        return e.topoId.tag() == "b/edge:bottom|side";
    });
    ASSERT_NE(edge, whole->edges().end());
    const auto rounded = hz::model::exact::fillet(*whole, {{edge->topoId, 0.253752}}, "round");
    ASSERT_EQ(rounded.bodies.size(), 1U) << rounded.reason;
    const topo::Solid& part = *rounded.bodies.front();
    const auto patch = std::find_if(part.faces().begin(), part.faces().end(), [](const auto& face) {
        return face.topoId.tag() == "a/patch";
    });
    ASSERT_NE(patch, part.faces().end());
    const AskedShell asked{0.8, {patch->topoId}};
    const RefaceResult result = asked.of(part);
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    std::mt19937 rng(1);
    EXPECT_EQ(Walls(part, asked).wrongWith(result, rng, 300), "");
    EXPECT_EQ(result.bodies.front()->faces().size(), part.faces().size() + 2);
}

TEST(ExactShellTest, FarFromTheOrigin) {
    const SolidPtr near = shells::boxRounded(4);
    const Vec3 far(30000, -50000, 80000);
    std::string why;
    const SolidPtr part =
        hz::model::Pattern::transformed(*near, hz::math::Mat4::translation(far), &why);
    ASSERT_NE(part, nullptr) << why;
    const AskedShell asked{1, facesAt(*part, {far + kTop})};
    expectShell(asked.of(*part), *part, asked, 1,
                (400 - shells::sliver(4)) * 10 - (18 * 18 - shells::sliver(3)) * 9, 1e-4);
}

TEST(ExactShellTest, FacesKeepTheirNamesAndTheNewAreNamedAfterThem) {
    const SolidPtr part = shells::box();
    const auto before = namesOf(*part).faces;
    const std::string open = faceAt(*part, kTop).topoId.tag();
    const RefaceResult result = shelled(part, 1, {kTop});
    ASSERT_EQ(result.bodies.size(), 1U) << result.reason;
    const auto after = namesOf(*result.bodies[0]).faces;
    EXPECT_EQ(after.size(), 11U);
    for (const std::string& name : before) {
        EXPECT_EQ(after.count(name), 1U) << name;  // the open one is the rim that is left of it
        EXPECT_EQ(after.count("shell/inner:" + name), name == open ? 0U : 1U) << name;
    }
}

TEST(ExactShellTest, ASquareEndIsNamedAfterItsWall) {
    const RefaceResult made = shelled(shells::rodRounded(), 1, {{1, 1, 10}});
    ASSERT_EQ(made.bodies.size(), 1U) << made.reason;
    int ends = 0;
    for (const topo::Face& face : made.bodies[0]->faces()) {
        ends += face.topoId.tag().rfind("shell/end:round/fillet/", 0) == 0 ? 1 : 0;
    }
    EXPECT_EQ(ends, 1);
}

TEST(ExactShellTest, OnlyTheBodyThatIsOpenedIsHollowed) {
    const auto two = hz::model::exact::combine(
        *block({0, 0, 0}, {10, 10, 10}),
        *hz::boolean_cases::renamed(block({20, 0, 0}, {30, 10, 10}), "far"), BooleanType::Union);
    const SolidPtr part = hz::model::exact::gather(two.bodies);
    ASSERT_NE(part, nullptr);
    const RefaceResult result = shelled(part, 1, {{5, 5, 10}});
    double volume = 0.0;
    for (const auto& body : result.bodies) volume += measure(*body).volume;
    EXPECT_NEAR(volume, 2000 - 8 * 8 * 9, 1e-6) << result.reason;
    EXPECT_EQ(refusalOf(part, 1, {{5, 5, 10}, {25, 5, 10}}),
              "the faces to open are of several bodies");
}

TEST(ExactShellTest, WhatCannotBeAskedIsRefused) {
    const SolidPtr part = shells::box();
    const auto why = [&](double thickness, const std::vector<topo::TopologyID>& open) {
        const RefaceResult result = hz::model::exact::shell(*part, thickness, open, "shell");
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        return result.reason;
    };
    const auto top = facesAt(*part, {kTop});
    EXPECT_EQ(why(1, {}), "a shell needs a face to open");
    const auto none = topo::TopologyID::make("no", "such");
    EXPECT_EQ(why(1, {none}), "the part has no face no/such");
    EXPECT_EQ(why(1, {top.front(), none}), "the part has no face no/such") << "beside one it has";
    for (const double each : {0.0, -1.0}) {
        EXPECT_EQ(why(each, top), "the wall's thickness must be more than 0");
    }
    for (const double each :
         {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        EXPECT_EQ(why(each, top), "the wall's thickness must be a number");
    }
    for (const double each : {1e-300, 1e-9}) {
        EXPECT_EQ(why(each, top), "the wall is too thin for a part of this size");
    }
    EXPECT_EQ(refusalOf(shells::rod(), 1, {{1, 1, 0}, {1, 1, 10}, {-5, 0, 5}}),
              "every face is open: there is no wall left");
}

TEST(ExactShellTest, TooThickAWallIsRefused) {
    for (const double thickness : {10.0, 11.0, 1000.0}) {
        EXPECT_EQ(refusalOf(shells::box(), thickness, {kTop}).rfind(kTooThick, 0), 0U);
    }
    for (const double thickness : {30.0, 1e9, 1e300}) {
        EXPECT_EQ(refusalOf(shells::box(), thickness, {kTop}), kTooThick + "it is all wall");
    }
    for (const double thickness : {5.0, 7.0}) {
        EXPECT_EQ(refusalOf(shells::rod(), thickness, {{1, 1, 10}}).rfind(kTooThick, 0), 0U);
    }
    // A groove whose floor is one and a half over the foot: no room for two walls of one.
    const SolidPtr grooved =
        one(shells::box(), block({-1, 8, 1.5}, {21, 12, 11}), BooleanType::Subtract);
    const std::string why = refusalOf(grooved, 1, {{20, 1, 1}});
    EXPECT_EQ(why.rfind(kTooThick, 0), 0U) << why;
}

// What the inner sides leave has walls all of the thickness asked for, or there is no shell. Each
// of these was made with one too thin, or with part of its hollow filled up.
TEST(ExactShellTest, NoWallIsThinnerThanAsked) {
    using Corners = std::vector<hz::math::Vec2>;
    struct Case {
        const char* what;
        Corners corners;
        double thickness;
    };
    // Outlines whose corners that turn in come near another side.
    for (const Case& c : std::vector<Case>{
             {"by a corner that turns in",
              {{8, 3}, {-5, 3}, {-2, -2}, {4, -7}, {4, -1}, {6, -1}, {3, 0}},
              1.5},
             {"by a slanted one", {{2, 5}, {2, 7}, {-8, 4}, {3, -5}, {3, -6}, {7, -4}}, 2.0},
             {"by one at an end", {{5, 3}, {-2, 1}, {-3, 0}, {-3, -4}, {-4, -6}, {-1, -4}}, 1.0}}) {
        SCOPED_TRACE(c.what);
        const SolidPtr part = hz::boolean_cases::prism(c.corners, 0.0, 10.0);
        ASSERT_NE(part, nullptr);
        std::vector<topo::TopologyID> top;
        for (const topo::Face& face : part->faces()) {
            if (hz::model::exact::boundsOf(face).min().z > 9.0) top.push_back(face.topoId);
        }
        const AskedShell asked{c.thickness, top};
        const RefaceResult result = asked.of(*part);
        if (result.outcome == BooleanOutcome::Refused) {
            EXPECT_EQ(result.reason.rfind(kTooThick, 0), 0U) << result.reason;
            continue;
        }
        std::mt19937 rng(1);
        EXPECT_EQ(Walls(*part, asked).wrongWith(result, rng, 3000), "");
    }
    // A lip lower than the wall is thick, beside an open top: its top would stay shut with less
    // than a wall under it.
    for (const double lip : {0.05, 0.5, 1.0, 1.25}) {
        SCOPED_TRACE(lip);
        const double wall = 1.25;
        const SolidPtr part = one(block({0, 0, 0}, {20, 40, 40}),
                                  block({0, 38, 39}, {20, 40, 40 + lip}), BooleanType::Union);
        if (lip < wall) {
            const std::string why = refusalOf(part, wall, {{10, 1, 40}});
            EXPECT_EQ(why.rfind(kTooThick + "the wall would be too thin by ", 0), 0U) << why;
            continue;
        }
        const AskedShell asked{wall, facesAt(*part, {{10, 1, 40}})};
        const double hollow = 17.5 * 37.5 * 38.75;
        expectShell(asked.of(*part), *part, asked, 1, 32000 + 40 * lip - hollow, 1e-6);
    }
}

// Through an opening too narrow for its walls the hollow would not come out: a void nobody sees.
TEST(ExactShellTest, AnOpeningTooNarrowForItsWallsIsRefused) {
    const SolidPtr spout = one(shells::box(), block({9, 9, 9}, {11, 11, 15}), BooleanType::Union);
    const std::string square = refusalOf(spout, 1, {{10, 10, 15}});
    EXPECT_EQ(square.rfind(kTooThick, 0), 0U) << square;
    for (const double top : {0.5, 1.0}) {
        const SolidPtr frustum = turned("cone", {{0, 0}, {6, 0}, {top, 8}, {0, 8}});
        const std::string round = refusalOf(frustum, 1, {{0.1, 0.1, 8}});
        EXPECT_EQ(round.rfind(kTooThick, 0), 0U) << round;
    }
}

// A flat face held as a spline is a plane, and its shell what the plane's is.
TEST(ExactShellTest, FlatSplinesAreHollowedAsPlanes) {
    std::size_t count = 0;
    for (const ShellCase& each : shellCatalogue()) {
        const SolidPtr flat = each.part();
        const bool isFlat =
            std::all_of(flat->faces().begin(), flat->faces().end(), [](const topo::Face& face) {
                return face.exactSurface->kind() == hz::geo::SurfaceKind::Plane;
            });
        if (!isFlat) continue;
        SCOPED_TRACE(each.name);
        ++count;
        const SolidPtr part = asSplines(flat);
        expectShell(each.made(*part), *part, {each.thickness, each.ids(*part)}, each.bodies,
                    each.after, 1e-6, /*looks=*/20);
    }
    EXPECT_GE(count, 6U);
}

TEST(ExactShellTest, ACopyOfAnOpenFaceStaysShut) {
    SolidPtr part = block({0, 0, 0}, {40, 10, 10});
    const SolidPtr post =
        hz::boolean_cases::prism({{2, 2}, {8, 2}, {8, 8}, {2, 8}}, 9.0, 7.0, "post");
    for (int k = 0; k < 3; ++k) {
        auto copy = std::make_unique<topo::Solid>();
        hz::model::Pattern::append(*copy, *post, hz::math::Mat4::translation(Vec3(12.0 * k, 0, 0)));
        const auto rename = [k](auto& item) {
            if (k > 0) item.topoId = item.topoId.child("row", k);
        };
        std::for_each(copy->faces().begin(), copy->faces().end(), rename);
        std::for_each(copy->edges().begin(), copy->edges().end(), rename);
        part = one(part, copy, BooleanType::Union);
    }
    const double lid = 4 * 4 * 1.0;
    const double shut = measure(*part).volume - 38 * 8 * 8 - 3 * 4 * 4 * 6;
    const auto of = [&](const std::vector<int>& open) {
        std::vector<topo::TopologyID> ids;
        for (const int k : open) {
            const auto top = faceAt(*part, {5.0 + 12 * k, 5, 16}).topoId;
            ids.push_back(top);
        }
        return AskedShell{1.0, ids};
    };
    for (const std::vector<int>& open : std::vector<std::vector<int>>{{0}, {2}, {0, 1, 2}}) {
        const AskedShell asked = of(open);
        expectShell(asked.of(*part), *part, asked, 1, shut - lid * static_cast<double>(open.size()),
                    1e-6);
    }
}

TEST(ExactShellTest, ACancelledShellSaysSo) {
    const SolidPtr part = shells::box();
    const auto ids = facesAt(*part, {kTop});
    const std::atomic<bool> cancelled{true};
    const hz::model::BooleanCancellation scope(&cancelled);
    const RefaceResult result = hz::model::exact::shell(*part, 1, ids, "shell");
    EXPECT_EQ(result.outcome, BooleanOutcome::Cancelled);
    EXPECT_TRUE(result.bodies.empty());
}
