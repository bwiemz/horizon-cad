// The ball rolled along an edge (stage 6): where its centre goes, where it touches the two faces
// and what it leaves, on parts of every size turned every way; and the edges that are taken with
// one that is chosen.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendRandom.h"
#include "ExactBlendResults.h"
#include "ExactBooleanResults.h"
#include "exactblend/Chain.h"
#include "exactblend/Roll.h"
#include "exactboolean/Operand.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/topology/ExactTolerance.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using hz::boolean_cases::measure;
using hz::geo::SurfaceKind;
using hz::math::ModelTolerance;
using hz::topo::TopologyID;

// ---- What a rolled ball must be

/// Outward from the part.
double outOf(const hz::topo::Face& face, const Vec3& p) {
    const auto off = hz::geo::signedDistance(*face.exactSurface, p);
    return off.value_or(1e300) * (face.reversed ? -1.0 : 1.0);
}

/// Which way @p face faces nearest @p p.
Vec3 outwardAt(const hz::topo::Face& face, const Vec3& p) {
    const Vec2 uv = face.exactSurface->invert(p);
    return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
}

Vec3 pointOn(const exact::Line& line, double part) {
    return line.curve ? line.curve->evaluate(line.from + (line.to - line.from) * part) : line.point;
}

/// The ball stands @p radius from both faces, on the side a blend's ball is; its lines lie on them;
/// and what it leaves has their normals there. All of it to @p off.
void expectRolls(const exact::Band& rolled, const hz::topo::Edge& edge, double radius, double off) {
    const std::array<const hz::topo::Face*, 2> faces = {edge.halfEdge->face,
                                                        edge.halfEdge->twin->face};
    const double sign = rolled.convex ? -1.0 : 1.0;
    ASSERT_NE(rolled.surface, nullptr);
    for (const double part : {0.0, 0.17, 0.5, 0.83, 1.0}) {
        const Vec3 centre = pointOn(rolled.path, part);
        const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) * part;
        const Vec3 way = edge.exactCurve->derivatives(t).d1.normalized() *
                         (edge.curveEnd < edge.curveStart ? -1.0 : 1.0);
        // Square to the edge, all along it.
        EXPECT_NEAR((centre - edge.exactCurve->evaluate(t)).dot(way), 0.0, off);
        for (const std::size_t i : {0u, 1u}) {
            const Vec3 touch = pointOn(rolled.touches[i], part);
            const Vec3 normal = outwardAt(*faces[i], touch);
            // A cone's other half may be nearer.
            if (faces[i]->exactSurface->kind() != SurfaceKind::Cone) {
                EXPECT_NEAR(outOf(*faces[i], centre), sign * radius, off);
            }
            EXPECT_NEAR(outOf(*faces[i], touch), 0.0, off);
            EXPECT_LT((touch + normal * (sign * radius) - centre).length(), off);
            // The band's normal on the edge's side of it points out of the ball, and the face's the
            // same way where the ball is in the material.
            const Vec2 uv = rolled.surface->invert(touch);
            EXPECT_LT((rolled.surface->evaluate(uv.x, uv.y) - touch).length(), off);
            const Vec3 out = rolled.surface->normal(uv.x, uv.y) * (rolled.facesEdge ? 1.0 : -1.0);
            EXPECT_LT((out + normal * sign).length(), std::max(1e-9, off / radius));
        }
    }
    // It lies on the edge's side of the ball: the line between the two it touches along, moved
    // toward the edge, comes to it.
    const Vec3 on = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
    const Vec3 centre = pointOn(rolled.path, 0.5);
    const Vec3 between = (pointOn(rolled.touches[0], 0.5) + pointOn(rolled.touches[1], 0.5)) * 0.5;
    EXPECT_GT((on - centre).dot(between - centre), 0.0);
    EXPECT_GT((on - centre).length(), radius);
}

/// The largest size up to @p size that @p fits, to a billionth of @p size; 0 where none does. What
/// fits at one size is taken to fit at every smaller one.
double largestThat(const std::function<bool(double)>& fits, double size) {
    double least = 0.0;
    double most = size;
    for (int i = 0; i < 30; ++i) {
        const double middle = 0.5 * (least + most);
        (fits(middle) ? least : most) = middle;
    }
    return least;
}

/// Four balls on each of 250 parts of @p kind: each rolls as it must, or a smaller one does.
void rollThousand(unsigned seed, const std::function<Sample(Random&)>& kind, int mostTooLarge) {
    Random random(seed);
    int tooLarge = 0;
    int convex = 0;
    for (int i = 0; i < 1000 && !testing::Test::HasFailure(); i += 4) {
        const Sample sample = kind(random);
        const hz::topo::Edge& edge = edgeAt(*sample.part, sample.on);
        const ModelTolerance tolerance = hz::topo::exactTolerance(*sample.part);
        const double off = 0.06 * tolerance.linear;
        for (int k = 0; k < 4; ++k) {
            SCOPED_TRACE(i + k);
            double radius = sample.size * std::pow(10.0, random.between(-3, -0.3));
            exact::Band rolled = exact::roll(*edge.halfEdge, radius, tolerance);
            if (!rolled.problem.empty()) {
                ++tooLarge;
                EXPECT_EQ(rolled.problem, "no ball that large rolls along it on both its faces");
                EXPECT_TRUE(rolled.tooLarge);
                radius = largestThat(
                    [&](double r) {
                        return exact::roll(*edge.halfEdge, r, tolerance).problem.empty();
                    },
                    radius);
                ASSERT_GT(radius, 0.0);
                rolled = exact::roll(*edge.halfEdge, radius, tolerance);
                ASSERT_TRUE(rolled.problem.empty()) << rolled.problem;
            }
            convex += rolled.convex ? 1 : 0;
            expectRolls(rolled, edge, radius, off);
        }
    }
    EXPECT_LE(tooLarge, mostTooLarge);
    EXPECT_GT(convex, 200);
    EXPECT_LT(convex, 800);
}

TEST(ExactBlendRoll, BetweenTwoPlanes) {
    rollThousand(
        1, [](Random& r) { return swept(r, Sides::TwoLines); }, 0);
}

TEST(ExactBlendRoll, BetweenAPlaneAndARoundFaceSquareToIt) {
    rollThousand(
        2, [](Random& r) { return turned(r, Sides::Square); }, 0);
}

TEST(ExactBlendRoll, BetweenConesAndRingsAboutOneAxis) {
    rollThousand(
        3, [](Random& r) { return turned(r, Sides::TwoLines); }, 100);
    rollThousand(
        4, [](Random& r) { return turned(r, Sides::LineAndArc); }, 200);
    rollThousand(
        5, [](Random& r) { return turned(r, Sides::TwoArcs); }, 200);
}

TEST(ExactBlendRoll, BetweenABallAndAPlaneOrABall) {
    rollThousand(6, balls, 200);
}

TEST(ExactBlendRoll, BetweenAPlaneAndACylinderOrTwoAlongThem) {
    rollThousand(
        7, [](Random& r) { return swept(r, Sides::LineAndArc); }, 100);
    rollThousand(
        8, [](Random& r) { return swept(r, Sides::TwoArcs); }, 100);
}

// ---- What does not fit

/// The faces of @p edge, laid out.
std::array<exact::FaceDomain, 2> facesOf(const hz::topo::Edge& edge,
                                         const ModelTolerance& tolerance) {
    std::string problem;
    std::array<exact::FaceDomain, 2> laid = {
        exact::layOut(*edge.halfEdge->face, tolerance, problem),
        exact::layOut(*edge.halfEdge->twin->face, tolerance, problem)};
    EXPECT_EQ(problem, "");
    return laid;
}

/// Whether both lines a ball of @p radius touches along stay on their faces.
bool staysOnBoth(const hz::topo::Edge& edge, double radius, const ModelTolerance& tolerance) {
    const exact::Band rolled = exact::roll(*edge.halfEdge, radius, tolerance);
    const auto faces = facesOf(edge, tolerance);
    return rolled.problem.empty() && exact::staysOn(faces[0], rolled.touches[0], tolerance) &&
           exact::staysOn(faces[1], rolled.touches[1], tolerance);
}

TEST(ExactBlendRoll, ABallWiderThanAFaceTouchesBesideIt) {
    // The box is 10 high, so a ball of 10 touches along its other edge, and one of more beyond it.
    const SolidPtr part = named("BoxEdgeFillet").part();
    const Vec3 on(20, 10, 10);
    const hz::topo::Edge& edge = edgeAt(*part, on);
    const ModelTolerance tolerance = hz::topo::exactTolerance(*part);
    EXPECT_TRUE(staysOnBoth(edge, 2, tolerance));
    EXPECT_TRUE(staysOnBoth(edge, 10, tolerance));
    EXPECT_FALSE(staysOnBoth(edge, 10.001, tolerance));
    EXPECT_TRUE(exact::roll(*edge.halfEdge, 12, tolerance).problem.empty());
    const double largest =
        largestThat([&](double r) { return staysOnBoth(edge, r, tolerance); }, 12);
    EXPECT_NEAR(largest, 10, 2e-5);
}

TEST(ExactBlendRoll, ABallOverAHoleBesideTheEdge) {
    // The hole comes to 3 from the edge.
    const SolidPtr part = one(named("BoxEdgeFillet").part(),
                              upright("drill", circle({14, 10}, 3), -1, 12), BooleanType::Subtract);
    const Vec3 on(20, 10, 10);
    const hz::topo::Edge& edge = edgeAt(*part, on);
    const ModelTolerance tolerance = hz::topo::exactTolerance(*part);
    EXPECT_TRUE(staysOnBoth(edge, 2.9, tolerance));
    EXPECT_FALSE(staysOnBoth(edge, 3.1, tolerance));
}

TEST(ExactBlendRoll, ABallRounderThanWhatItRollsIn) {
    const auto largestAt = [](const std::string& name, const Vec3& on, double radius) {
        const SolidPtr part = named(name).part();
        const ModelTolerance tolerance = hz::topo::exactTolerance(*part);
        const hz::topo::HalfEdge& along = *edgeAt(*part, on).halfEdge;
        const exact::Band rolled = exact::roll(along, radius, tolerance);
        EXPECT_EQ(rolled.problem, "no ball that large rolls along it on both its faces");
        EXPECT_TRUE(rolled.tooLarge);
        return largestThat(
            [&](double r) { return exact::roll(along, r, tolerance).problem.empty(); }, radius);
    };
    // A rod's rim and a blind hole's floor, 5 round: a ball of 5 has its centre on the axis.
    EXPECT_NEAR(largestAt("RodDomeFillet", {-5, 0, 10}, 5.5), 5, 1e-5);
    EXPECT_NEAR(largestAt("HoleFloorFillet", {-5, 0, -3}, 100), 5, 2e-4);
    // A slot's end, 4 round.
    EXPECT_NEAR(largestAt("SlotRimFillet", {16, 0, 6}, 5), 4, 1e-5);
}

TEST(ExactBlendRoll, AsLargeAsTheRodItLeavesABall) {
    const SolidPtr part = named("RodDomeFillet").part();
    const Vec3 on(-5, 0, 10);
    const hz::topo::Edge& edge = edgeAt(*part, on);
    const ModelTolerance tolerance = hz::topo::exactTolerance(*part);
    const exact::Band rolled = exact::roll(*edge.halfEdge, 5, tolerance);
    ASSERT_EQ(rolled.problem, "");
    EXPECT_EQ(rolled.surface->kind(), SurfaceKind::Sphere);
    EXPECT_EQ(rolled.path.curve, nullptr);
    EXPECT_LT((rolled.path.point - Vec3(0, 0, 5)).length(), 1e-12);
    // It touches the top in one place, and the side all round.
    const std::size_t top = edge.halfEdge->face->exactSurface->kind() == SurfaceKind::Plane ? 0 : 1;
    EXPECT_EQ(rolled.touches[top].curve, nullptr);
    EXPECT_NE(rolled.touches[1 - top].curve, nullptr);
}

TEST(ExactBlendRoll, WhereNoClosedFormIsItIsFitted) {
    // Two rods that cross: along the edge the ball touches a new place of each all the way.
    std::string why;
    const SolidPtr across =
        madeOr(hz::model::exact::extrude(circle({0, 0}, 3), {{-10, 0, 5}, Vec3::UnitX, Vec3::UnitY},
                                         Vec3::UnitX, 20, "across", &why),
               "across", why);
    const SolidPtr part = one(upright("rod", circle({0, 0}, 5), 0, 10), across, BooleanType::Union);
    const Vec3 on(4, 3, 5);
    const hz::topo::Edge& edge = edgeAt(*part, on);
    const ModelTolerance tolerance = hz::topo::exactTolerance(*part);
    for (const double radius : {0.01, 0.1, 1.0}) {
        SCOPED_TRACE(radius);
        const exact::Band rolled = exact::roll(*edge.halfEdge, radius, tolerance);
        ASSERT_EQ(rolled.problem, "");
        EXPECT_FALSE(rolled.convex);
        EXPECT_EQ(rolled.surface->kind(), SurfaceKind::Nurbs);
        // Its middle is where the middle of the edge is only as nearly as the two run alike.
        for (const std::size_t i : {0u, 1u}) {
            const hz::topo::HalfEdge* side = i == 0 ? edge.halfEdge : edge.halfEdge->twin;
            const hz::topo::Face& face = *side->face;
            for (int k = 0; k <= 200; ++k) {
                const Vec3 centre = pointOn(rolled.path, k / 200.0);
                const Vec3 touch = pointOn(rolled.touches[i], k / 200.0);
                EXPECT_NEAR(outOf(face, touch), 0.0, 0.1 * tolerance.linear);
                EXPECT_NEAR(outOf(face, centre), radius, 0.1 * tolerance.linear);
                EXPECT_NEAR((touch - centre).length(), radius, 0.1 * tolerance.linear);
            }
        }
    }
}

/// A wedge of a ball, or all of it but a wedge, whose straight edge runs from the ball's one pole
/// to the other: it ends where the ball's own angle is any.
TEST(ExactBlendRoll, FromPoleToPoleOfABall) {
    static constexpr double kBall = 6.0;
    const auto wedge = [](double angle) {
        const Profile half = {
            std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), kBall, -kPi / 2, kPi / 2),
            std::make_shared<hz::draft::DraftLine>(Vec2(0, kBall), Vec2(0, -kBall))};
        std::string why;
        SolidPtr made = hz::model::exact::revolve(half, {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX},
                                                  Vec3(), Vec3::UnitZ, angle, "w", &why);
        return madeOr(std::move(made), "wedge", why);
    };
    // What lies between the edge and the blend, over the angle from the middle of the two walls: a
    // sector of it as wide as nothing and @p far from the edge is of all the ball's height there.
    const auto within = [](double far) {
        return 2.0 / 3.0 * (std::pow(kBall, 3) - std::pow(kBall * kBall - far * far, 1.5));
    };
    for (const double angle : {0.57, 1.5, 3.0, 4.0, 5.6}) {
        const SolidPtr part = wedge(angle);
        const double before = 2.0 / 3.0 * angle * std::pow(kBall, 3);
        const double half = angle < kPi ? angle / 2 : kPi - angle / 2;  // between the walls
        for (const double size : {0.05, 0.6}) {
            SCOPED_TRACE(::testing::Message() << angle << " wide, " << size);
            // By how far round the ball's section is from where it is nearest to the edge.
            const double away = size / std::sin(half);
            const double left =
                2 * integral(
                        [&](double round) {
                            const double at = std::asin(size * std::sin(round) / away);
                            const double far = away * std::cos(at) - size * std::cos(round);
                            return within(far) * size * std::cos(round) / (away * std::cos(at));
                        },
                        0, kPi / 2);
            const SolidPtr round = expectOne(rounded(*part, {{Vec3(), size}}));
            ASSERT_NE(round, nullptr);
            EXPECT_EQ(round->faceCount(), 4u);
            EXPECT_NEAR(measure(*round).volume, before + (angle < kPi ? -left : left),
                        1e-10 * before);

            const double cut =
                2 *
                integral([&](double at) { return within(size * std::cos(half) / std::cos(at)); }, 0,
                         half);
            const SolidPtr flat = expectOne(bevelled(*part, {Vec3()}, size, size));
            ASSERT_NE(flat, nullptr);
            EXPECT_EQ(flat->faceCount(), 4u);
            EXPECT_NEAR(measure(*flat).volume, before + (angle < kPi ? -cut : cut), 1e-10 * before);
        }
    }
}

TEST(ExactBlendRoll, AnEdgeThatIsSmoothHasNoBall) {
    const SolidPtr part = named("SlotRimFillet").part();
    const exact::Band rolled =
        exact::roll(*edgeAt(*part, {12, 4, 3}).halfEdge, 1, hz::topo::exactTolerance(*part));
    EXPECT_EQ(rolled.problem, "its faces already meet smoothly there");
}

// ---- The edges taken

/// The edges of @p part through @p at, each with @p radius, gathered.
exact::Gathered gathered(const hz::topo::Solid& part, const std::vector<Vec3>& at,
                         double radius = 1) {
    std::vector<exact::Chosen> chosen;
    for (const Vec3& on : at) chosen.push_back({edgeAt(part, on).topoId, {radius, radius}});
    return exact::gather(part, chosen);
}

/// How many edges each group has, and how many of them all were not chosen.
std::vector<std::size_t> sizesOf(const exact::Gathered& all) {
    std::vector<std::size_t> sizes;
    for (const exact::Group& group : all.groups) sizes.push_back(group.edges.size());
    return sizes;
}

std::size_t followedIn(const exact::Gathered& all) {
    std::size_t count = 0;
    for (const exact::Group& group : all.groups) {
        for (const exact::Taken& one : group.edges) count += one.followed ? 1 : 0;
    }
    return count;
}

TEST(ExactBlendChain, ASlotsRimIsTakenWhole) {
    const SolidPtr part = named("SlotRimFillet").part();
    const std::vector<Vec3> rim = {{6, -4, 6}, {16, 0, 6}, {6, 4, 6}, {-4, 0, 6}};
    for (const Vec3& chosen : rim) {
        const exact::Gathered all = gathered(*part, {chosen});
        EXPECT_EQ(all.problem, "");
        ASSERT_EQ(sizesOf(all), std::vector<std::size_t>{4});
        EXPECT_EQ(followedIn(all), 3u);
        // They all run round one way: the top is on the same side of each.
        const auto onTop = [](const exact::Taken& one) {
            return one.along->face->exactSurface->kind() == SurfaceKind::Plane &&
                   std::abs(outwardAt(*one.along->face, {}).z) > 0.5;
        };
        for (const exact::Taken& one : all.groups[0].edges) {
            EXPECT_EQ(onTop(one), onTop(all.groups[0].edges[0]));
        }
    }
    const exact::Gathered all = gathered(*part, rim);
    EXPECT_EQ(sizesOf(all), std::vector<std::size_t>{4});
    EXPECT_EQ(followedIn(all), 0u);
}

TEST(ExactBlendChain, TwoSizesAlongOneChainAreRefused) {
    const SolidPtr part = named("SlotRimFillet").part();
    const Vec3 onStraight(6, -4, 6);
    const Vec3 onOther(6, 4, 6);
    const hz::topo::Edge& straight = edgeAt(*part, onStraight);
    const hz::topo::Edge& other = edgeAt(*part, onOther);
    const auto gathered = [&](const exact::Sizes& one, const exact::Sizes& two, bool twice) {
        return exact::gather(*part,
                             {{straight.topoId, one}, {(twice ? straight : other).topoId, two}});
    };
    for (const bool twice : {false, true}) {
        const std::string why = gathered({1, 1}, {2, 2}, twice).problem;
        EXPECT_NE(why.find("two sizes"), std::string::npos) << why;
        EXPECT_EQ(gathered({1, 1}, {1, 1}, twice).problem, "");
    }
    // Two sizes, each by the sides of its own edge: the same where they are on the same faces.
    const auto topOnLeft = [](const hz::topo::Edge& edge) {
        return edge.halfEdge->face->exactSurface->kind() == SurfaceKind::Plane &&
               std::abs(outwardAt(*edge.halfEdge->face, {}).z) > 0.5;
    };
    const exact::Sizes same =
        topOnLeft(straight) == topOnLeft(other) ? exact::Sizes{1, 2} : exact::Sizes{2, 1};
    EXPECT_EQ(gathered({1, 2}, same, false).problem, "");
    EXPECT_NE(gathered({1, 2}, {same[1], same[0]}, false).problem, "");
}

TEST(ExactBlendChain, ACornerIsNotCarriedOnRound) {
    const SolidPtr part = named("BoxEdgeFillet").part();
    EXPECT_EQ(sizesOf(gathered(*part, {{20, 10, 10}})), std::vector<std::size_t>{1});
    // Three at one corner, one across from them, and one apart from all.
    const std::vector<Vec3> chosen = {{10, 20, 10}, {0, 10, 0}, {20, 10, 10}, {20, 20, 5}};
    EXPECT_EQ(sizesOf(gathered(*part, chosen)), (std::vector<std::size_t>{3, 1}));
    EXPECT_EQ(followedIn(gathered(*part, chosen)), 0u);
}

TEST(ExactBlendChain, StraightOnUnderAnotherWallIsNoSmoothChain) {
    // A block 10 wide, and one behind it that is as wide on top but whose wall leans in below: the
    // edge along their tops runs straight on from the one to the other.
    std::string why;
    const auto block = [&why](const std::vector<Vec2>& corners, double from) {
        return madeOr(hz::model::exact::extrude(
                          polygon(corners), {{0, from, 0}, Vec3::UnitY * -1.0, Vec3::UnitX},
                          Vec3::UnitY, 10, from > 0 ? "behind" : "front", &why),
                      "block", why);
    };
    const SolidPtr part = one(block({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, 0),
                              block({{0, 0}, {5, 0}, {10, 10}, {0, 10}}, 10), BooleanType::Union);
    EXPECT_EQ(sizesOf(gathered(*part, {{10, 5, 10}})), std::vector<std::size_t>{1});
    // On the other side the two walls are one.
    EXPECT_EQ(&edgeAt(*part, {0, 5, 10}), &edgeAt(*part, {0, 15, 10}));
}

TEST(ExactBlendChain, AChainEndsAtAWall) {
    // Half a slot's outline standing on a wall that goes on past it: two lines and an arc.
    std::string why;
    const Profile outline = {
        std::make_shared<hz::draft::DraftLine>(Vec2(0, -4), Vec2(12, -4)),
        std::make_shared<hz::draft::DraftArc>(Vec2(12, 0), 4, -kPi / 2, kPi / 2),
        std::make_shared<hz::draft::DraftLine>(Vec2(12, 4), Vec2(0, 4)),
        std::make_shared<hz::draft::DraftLine>(Vec2(0, 4), Vec2(0, -4))};
    const SolidPtr part =
        one(upright("tongue", outline, 0, 6),
            upright("wall", rectangle({-5, -10}, {0, 10}), -5, 20), BooleanType::Union);
    for (const Vec3& chosen : {Vec3(6, -4, 6), Vec3(16, 0, 6)}) {
        const exact::Gathered all = gathered(*part, {chosen});
        EXPECT_EQ(sizesOf(all), std::vector<std::size_t>{3});
        EXPECT_EQ(followedIn(all), 2u);
    }
}

}  // namespace
