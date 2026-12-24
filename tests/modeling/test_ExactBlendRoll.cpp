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
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "ExactBlendCases.h"
#include "exactblend/Chain.h"
#include "exactblend/Roll.h"
#include "exactboolean/Operand.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/topology/ExactTolerance.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using hz::geo::SurfaceKind;
using hz::math::ModelTolerance;
using hz::topo::TopologyID;

// ---- Random parts
// --------------------------------------------------------------------------------

/// A part with the edge that is to be rounded, by a point on it, and how large it is round there.
struct Sample {
    SolidPtr part;
    Vec3 on;
    double size = 0.0;
};

class Random {
public:
    explicit Random(unsigned seed) : m_engine(seed) {}
    double between(double a, double b) {
        return std::uniform_real_distribution<double>(a, b)(m_engine);
    }
    bool oneIn(int n) { return std::uniform_int_distribution<int>(1, n)(m_engine) == 1; }
    Vec3 way() {
        for (;;) {
            const Vec3 v(between(-1, 1), between(-1, 1), between(-1, 1));
            if (v.length() > 0.1 && v.length() < 1.0) return v.normalized();
        }
    }
    hz::geo::Frame frame(double size) {
        return hz::geo::Frame::fromAxis(way() * between(0, 10 * size), way(), way());
    }

private:
    std::mt19937 m_engine;
};

/// Straight from @p a to @p b, or by an arc that leaves the straight line by up to 20 degrees.
void side(Profile& profile, const Vec2& a, const Vec2& b, double lean) {
    if (lean == 0.0) {
        profile.push_back(std::make_shared<hz::draft::DraftLine>(a, b));
        return;
    }
    const Vec2 middle = (a + b) * 0.5;
    const Vec2 half = (b - a) * 0.5;
    const Vec2 centre = middle + half.perpendicular() / std::tan(lean);
    const Vec2 from = (lean > 0.0 ? a : b) - centre;
    const Vec2 to = (lean > 0.0 ? b : a) - centre;
    profile.push_back(std::make_shared<hz::draft::DraftArc>(
        centre, from.length(), std::atan2(from.y, from.x), std::atan2(to.y, to.x)));
}

/// What the two sides at the corner of a section are.
enum class Sides { TwoLines, Square, LineAndArc, TwoArcs };

/// A closed profile with a corner at @p at whose two sides, about @p size long, have the material
/// between them.
Profile cornered(Random& random, const Vec2& at, double size, Sides sides) {
    // How far the material turns round the corner: neither flat nor folded, whichever way an arc
    // leaves it.
    const double least = sides == Sides::LineAndArc || sides == Sides::TwoArcs ? 0.95 : 0.35;
    double turn = random.between(least, kPi - least);
    if (random.oneIn(2)) turn = 2 * kPi - turn;
    double from = random.between(0, 2 * kPi);
    if (sides == Sides::Square) {
        turn = random.oneIn(2) ? kPi / 2 : 3 * kPi / 2;
        from = kPi / 2 * std::round(from / (kPi / 2));
    }
    const auto out = [&](double angle, double far) {
        return at + Vec2(std::cos(angle), std::sin(angle)) * far;
    };
    const Vec2 first = out(from, size * random.between(0.7, 1.0));
    const Vec2 last = out(from + turn, size * random.between(0.7, 1.0));
    const auto lean = [&](bool arc) {
        return arc ? random.between(0.05, 0.3) * (random.oneIn(2) ? 1 : -1) : 0.0;
    };
    Profile profile;
    side(profile, at, first, lean(sides == Sides::TwoArcs));
    Vec2 before = first;
    if (turn > kPi) {
        for (int i = 1; i <= 4; ++i) {
            const Vec2 next = out(from + turn * i / 5, 2 * size);
            side(profile, before, next, 0);
            before = next;
        }
    }
    side(profile, before, last, 0);
    side(profile, last, at, lean(sides == Sides::TwoArcs || sides == Sides::LineAndArc));
    return profile;
}

double sizeOf(Random& random) {
    return std::pow(10.0, random.between(-1, 4));
}

/// E1 and E5: a section swept along.
Sample swept(Random& random, Sides sides) {
    const double size = sizeOf(random);
    const hz::geo::Frame f = random.frame(size);
    const Vec2 at(random.between(-size, size), random.between(-size, size));
    const double length = size * random.between(0.5, 3);
    std::string why;
    Sample made;
    made.size = size;
    made.on = f.origin + f.x * at.x + f.y * at.y + f.z * (length * 0.3);
    made.part = madeOr(hz::model::Extrude::exact(cornered(random, at, size, sides),
                                                 {f.origin, f.z, f.x}, f.z, length, "swept", &why),
                       "swept", why);
    return made;
}

/// The profile's x is the distance from the axis, @p f's z, and its y the height.
Sample turnedRound(Random& random, const hz::geo::Frame& f, const Profile& profile, const Vec2& at,
                   double size) {
    std::string why;
    Sample made;
    made.size = size;
    const double angle = random.between(0.1, 6.1);
    made.on = f.origin + (f.x * std::cos(angle) + f.y * std::sin(angle)) * at.x + f.z * at.y;
    made.part = madeOr(hz::model::Revolve::exact(profile, {f.origin, f.y * -1.0, f.x}, f.origin,
                                                 f.z, 2 * kPi, "turned", &why),
                       "turned", why);
    return made;
}

/// E2 and E3: a section turned.
Sample turned(Random& random, Sides sides) {
    const double size = sizeOf(random);
    const Vec2 at(size * random.between(2.3, 5), random.between(-size, size));
    return turnedRound(random, random.frame(size), cornered(random, at, size, sides), at, size);
}

/// E4: a ball cut flat, or two that cross, joined or what they share. The balls' centres are on the
/// axis.
Sample balls(Random& random) {
    const double size = sizeOf(random);
    const double r = size * random.between(1, 3);
    const double angle = random.between(-1, 1);  // of the rim, up from level
    const Vec2 at(r * std::cos(angle), r * std::sin(angle));
    Profile profile;
    const bool up = random.oneIn(2);  // the first ball's part above the rim, or that below it
    const auto arc = [&](const Vec2& centre, bool above) {
        const Vec2 out = at - centre;
        const double rim = std::atan2(out.y, out.x);
        profile.push_back(std::make_shared<hz::draft::DraftArc>(
            centre, out.length(), above ? rim : -kPi / 2, above ? kPi / 2 : rim));
        return Vec2(0, centre.y + (above ? 1 : -1) * out.length());
    };
    const Vec2 one = arc({0, 0}, up);
    Vec2 other(0, at.y);
    if (random.oneIn(3)) {
        side(profile, at, other, 0);
    } else {
        // Clear of the first ball's own centre, and of where the two would be one.
        const Vec2 centre(0, (up ? -1 : 1) * size * random.between(-0.8, 2.5));
        if (std::abs(centre.y) < 0.3 * size) return balls(random);
        other = arc(centre, !up);
    }
    side(profile, one, other, 0);
    return turnedRound(random, random.frame(size), profile, at, size);
}

BlendCase named(const std::string& name) {
    for (BlendCase& each : catalogue()) {
        if (each.name == name) return each;
    }
    throw std::runtime_error("no case " + name);
}

// ---- What a rolled ball must be
// ------------------------------------------------------------------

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
void expectRolls(const exact::Rolled& rolled, const hz::topo::Edge& edge, double radius,
                 double off) {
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
            // The surface's own normal points out of the ball, and the face's the same way where
            // the ball is in the material.
            const Vec2 uv = rolled.surface->invert(touch);
            EXPECT_LT((rolled.surface->evaluate(uv.x, uv.y) - touch).length(), off);
            EXPECT_LT((rolled.surface->normal(uv.x, uv.y) + normal * sign).length(), 1e-9);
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

/// Four balls on each of 250 parts of @p kind: each rolls as it must, or names a smaller one that
/// does and is the largest.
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
            exact::Rolled rolled = exact::roll(edge, radius, tolerance);
            if (!rolled.problem.empty()) {
                ++tooLarge;
                ASSERT_FALSE(rolled.otherKind) << rolled.problem;
                EXPECT_EQ(rolled.problem, "no ball that large rolls along it on both its faces");
                ASSERT_GT(rolled.largest, 0.0);
                ASSERT_LT(rolled.largest, radius);
                const double more = rolled.largest + 2e-6 * radius;
                EXPECT_FALSE(exact::roll(edge, more, tolerance).problem.empty());
                radius = rolled.largest;
                rolled = exact::roll(edge, radius, tolerance);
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
// ---------------------------------------------------------------------------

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
    const exact::Rolled rolled = exact::roll(edge, radius, tolerance);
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
    EXPECT_TRUE(exact::roll(edge, 12, tolerance).problem.empty());
    const double largest =
        exact::largestThat([&](double r) { return staysOnBoth(edge, r, tolerance); }, 12);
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
        const exact::Rolled rolled =
            exact::roll(edgeAt(*part, on), radius, hz::topo::exactTolerance(*part));
        EXPECT_EQ(rolled.problem, "no ball that large rolls along it on both its faces");
        return rolled.largest;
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
    const exact::Rolled rolled = exact::roll(edge, 5, tolerance);
    ASSERT_EQ(rolled.problem, "");
    EXPECT_EQ(rolled.surface->kind(), SurfaceKind::Sphere);
    EXPECT_EQ(rolled.path.curve, nullptr);
    EXPECT_LT((rolled.path.point - Vec3(0, 0, 5)).length(), 1e-12);
    // It touches the top in one place, and the side all round.
    const std::size_t top = edge.halfEdge->face->exactSurface->kind() == SurfaceKind::Plane ? 0 : 1;
    EXPECT_EQ(rolled.touches[top].curve, nullptr);
    EXPECT_NE(rolled.touches[1 - top].curve, nullptr);
}

TEST(ExactBlendRoll, WhatHasNoClosedFormSaysSo) {
    // Two rods that cross.
    std::string why;
    const SolidPtr across =
        madeOr(hz::model::Extrude::exact(circle({0, 0}, 3), {{-10, 0, 5}, Vec3::UnitX, Vec3::UnitY},
                                         Vec3::UnitX, 20, "across", &why),
               "across", why);
    const SolidPtr part = one(upright("rod", circle({0, 0}, 5), 0, 10), across, BooleanType::Union);
    const exact::Rolled rolled =
        exact::roll(edgeAt(*part, {4, 3, 5}), 1, hz::topo::exactTolerance(*part));
    EXPECT_TRUE(rolled.otherKind);
    EXPECT_EQ(rolled.problem, "its faces have no common axis or direction");
}

TEST(ExactBlendRoll, AnEdgeThatIsSmoothHasNoBall) {
    const SolidPtr part = named("SlotRimFillet").part();
    const exact::Rolled rolled =
        exact::roll(edgeAt(*part, {12, 4, 3}), 1, hz::topo::exactTolerance(*part));
    EXPECT_FALSE(rolled.otherKind);
    EXPECT_EQ(rolled.problem, "its faces already meet smoothly there");
}

// ---- The edges taken
// -----------------------------------------------------------------------------

/// The edges of @p part through @p at, each with @p radius, gathered.
exact::Gathered gathered(const hz::topo::Solid& part, const std::vector<Vec3>& at,
                         double radius = 1) {
    std::vector<exact::BlendEdge> chosen;
    for (const Vec3& on : at) chosen.push_back({edgeAt(part, on).topoId, radius});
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

TEST(ExactBlendChain, TwoRadiiAlongOneChainAreRefused) {
    const SolidPtr part = named("SlotRimFillet").part();
    const TopologyID straight = edgeAt(*part, {6, -4, 6}).topoId;
    const TopologyID other = edgeAt(*part, {6, 4, 6}).topoId;
    for (const auto& chosen : {std::vector<exact::BlendEdge>{{straight, 1}, {other, 2}},
                               {{straight, 1}, {straight, 2}}}) {
        const std::string why = exact::gather(*part, chosen).problem;
        EXPECT_NE(why.find("two radii"), std::string::npos) << why;
    }
    EXPECT_EQ(exact::gather(*part, {{straight, 1}, {straight, 1}, {other, 1}}).problem, "");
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
        return madeOr(hz::model::Extrude::exact(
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
