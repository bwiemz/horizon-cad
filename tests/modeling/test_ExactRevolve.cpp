// The exact revolve (stage 3): a profile of lines, arcs and circles turned about an axis in its
// plane, built from whole faces carrying exact geometry. A line square to the axis sweeps a plane
// (a disc, a ring, or a sector of one), one along it a cylinder, one on it nothing, any other a
// cone to the point where it meets the axis. An arc centred on the axis sweeps a sphere, one off it
// a torus, or the part of one on its side of the axis where its circle reaches it. A partial turn
// is capped by the profile at each end; a hole in the profile is an inner loop of those caps, or,
// through a whole turn, a cavity of its own. Where the profile meets the axis there is no edge: a
// face comes to a pole or an apex there, its loop jumping along it in (u, v).
// Faces have the Stable logical names, edges are named after them: the names below were recorded
// from the faceted revolve the exact one took the place of; "{k}" in a recorded name is the k-th
// entity of the profile ("e<id>" in the tag).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../DrawnMesh.h"
#include "../FaceMeshes.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using hz::draft::DraftArc;
using hz::draft::DraftCircle;
using hz::draft::DraftEntity;
using hz::draft::DraftLine;
using hz::draft::SketchPlane;
using hz::geo::SurfaceKind;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;
using Profile = std::vector<std::shared_ptr<DraftEntity>>;

namespace {

constexpr double kTwoPi = 2.0 * kPi;

std::shared_ptr<DraftEntity> line(Vec2 a, Vec2 b) {
    return std::make_shared<DraftLine>(a, b);
}

std::shared_ptr<DraftEntity> arc(Vec2 c, double r, double a0, double a1) {
    return std::make_shared<DraftArc>(c, r, a0, a1);
}

std::shared_ptr<DraftEntity> circle(Vec2 c, double r) {
    return std::make_shared<DraftCircle>(c, r);
}

// Every profile is drawn on the sketch's x >= 0 side of its y axis, the axis it turns about.

/// A rectangle 3 wide and 5 high against the axis: a cylinder of radius 3 and height 5.
Profile rectangle() {
    return {line({0, 0}, {3, 0}), line({3, 0}, {3, 5}), line({3, 5}, {0, 5}), line({0, 5}, {0, 0})};
}

/// A right triangle against the axis, 3 wide and 4 high: a cone to its apex at (0, 4).
Profile triangle() {
    return {line({0, 0}, {3, 0}), line({3, 0}, {0, 4}), line({0, 4}, {0, 0})};
}

/// A half disc of radius 2 against the axis: a ball.
Profile semicircle() {
    return {arc({0, 0}, 2, -kPi / 2, kPi / 2), line({0, 2}, {0, -2})};
}

/// A disc of radius 1 five from the axis: a ring torus.
Profile offAxisCircle() {
    return {circle({5, 0}, 1)};
}

/// The part of a circle of radius 2 about (-1, 0) on the axis's far side, between the axis and
/// the arc: a lemon, whose arc's circle crosses the axis (its "major radius" 1 below its minor 2).
Profile lemon() {
    auto bulge = std::make_shared<DraftArc>(Vec2(-1, 0), 2, -kPi / 3, kPi / 3);
    const Vec2 from = bulge->startPoint();
    const Vec2 to = bulge->endPoint();
    return {bulge, line(to, from)};
}
const double kLemonVolume = kPi * (6.0 * std::sqrt(3.0) - 8.0 * kPi / 3.0);

/// A quarter circle of radius 3 about the origin from the axis at (0, -3) to (3, 0), then a line
/// up to the axis at (0, 4): a hemisphere with its pole on the axis, under a cone with its apex
/// on it, 18 pi + 12 pi in a whole turn.
Profile poleAndApex() {
    return {arc({0, 0}, 3, -kPi / 2, 0), line({3, 0}, {0, 4}), line({0, 4}, {0, -3})};
}
const double kPoleAndApexVolume = 30.0 * kPi;

/// The part of a circle of radius 2 about (1, 0) on the axis's near side, from where it meets the
/// axis below round to where it meets it above, and the axis between: an apple, its circle reaching
/// past the axis (its "major radius" 1 below its minor 2).
Profile apple() {
    auto round = std::make_shared<DraftArc>(Vec2(1, 0), 2, -2.0 * kPi / 3.0, 2.0 * kPi / 3.0);
    const Vec2 from = round->startPoint();
    const Vec2 to = round->endPoint();
    return {round, line(to, from)};
}

/// A tangent ogive, 4 high on a base of radius 2: an arc of radius 5 about (-3, 0), across the
/// axis, from the base's rim to the tip on the axis, part of a torus with one pole.
Profile ogive() {
    auto nose = std::make_shared<DraftArc>(Vec2(-3, 0), 5, 0.0, std::atan2(4.0, 3.0));
    const Vec2 tip = nose->endPoint();
    return {nose, line(tip, {0, 0}), line({0, 0}, {2, 0})};
}

/// A 2 x 3 rectangle from 2 to 4 off the axis: a washer.
Profile washer() {
    return {line({2, 0}, {4, 0}), line({4, 0}, {4, 3}), line({4, 3}, {2, 3}), line({2, 3}, {2, 0})};
}

/// A 4 x 4 square from 1 to 5 off the axis with a round hole of radius 1 at its middle (3, 2).
Profile holed() {
    return {line({1, 0}, {5, 0}), line({5, 0}, {5, 4}), line({5, 4}, {1, 4}), line({1, 4}, {1, 0}),
            circle({3, 2}, 1)};
}
/// Its area times the length of the turn of its centroid, 3 from the axis, per radian.
const double kHoledVolumePerRadian = 3.0 * (16.0 - kPi);

/// A sketch plane tilted 30 degrees about x, then turned 20 degrees about z, at (3, -2, 5).
SketchPlane inclined() {
    const double a = 30.0 * kPi / 180.0;
    const double b = 20.0 * kPi / 180.0;
    const auto turn = [a, b](Vec3 p) {
        const Vec3 q(p.x, p.y * std::cos(a) - p.z * std::sin(a),
                     p.y * std::sin(a) + p.z * std::cos(a));
        return Vec3(q.x * std::cos(b) - q.y * std::sin(b), q.x * std::sin(b) + q.y * std::cos(b),
                    q.z);
    };
    return SketchPlane(Vec3(3, -2, 5), turn(Vec3(0, 0, 1)), turn(Vec3(1, 0, 0)));
}

/// @p profile turned by @p angle about @p plane's y axis through its origin, exactly, "x"; it
/// must build.
std::unique_ptr<hz::topo::Solid> revolved(const Profile& profile, double angle,
                                          const SketchPlane& plane = SketchPlane()) {
    std::string why;
    auto solid =
        hz::model::exact::revolve(profile, plane, plane.origin(), plane.yAxis(), angle, "x", &why);
    EXPECT_NE(solid, nullptr) << why;
    return solid;
}

/// A recorded name, "{k}" standing for the k-th entity of @p profile, as its tag has it, and an
/// edge's two faces `<src>/edge:<a>|<b>` in sorted order (nameEdgesLogically sorts them as they
/// are named, and entity ids sort otherwise in another run: "e9" after "e10").
std::string named(std::string recorded, const Profile& profile) {
    for (size_t k = 0; k < profile.size(); ++k) {
        const std::string mark = "{" + std::to_string(k) + "}";
        const std::string id = "e" + std::to_string(profile[k]->id());
        for (size_t at = recorded.find(mark); at != std::string::npos; at = recorded.find(mark)) {
            recorded.replace(at, mark.size(), id);
        }
    }
    const size_t edge = recorded.find("edge:");
    if (edge == std::string::npos) return recorded;
    const size_t a = edge + 5;
    const size_t bar = recorded.find('|', a);
    if (bar == std::string::npos) return recorded;
    const size_t end = std::min(recorded.find('/', bar), recorded.size());
    std::string first = recorded.substr(a, bar - a);
    std::string second = recorded.substr(bar + 1, end - bar - 1);
    if (second < first) std::swap(first, second);
    return recorded.substr(0, a) + first + "|" + second + recorded.substr(end);
}

std::set<std::string> named(const std::set<std::string>& recorded, const Profile& profile) {
    std::set<std::string> out;
    for (const auto& name : recorded) out.insert(named(name, profile));
    return out;
}

std::set<std::string> faceNames(const hz::topo::Solid& solid) {
    std::set<std::string> names;
    for (const auto& face : solid.faces()) {
        if (face.alive) names.insert(face.topoId.tag());
    }
    return names;
}

/// The logical edges of @p solid's edges that part two logical faces (model::logicalEdge), each
/// as named() writes it.
std::set<std::string> logicalEdges(const hz::topo::Solid& solid) {
    std::set<std::string> names;
    for (const auto& edge : solid.edges()) {
        const hz::topo::HalfEdge* he = edge.halfEdge;
        if (!edge.alive || he == nullptr || he->twin == nullptr) continue;
        if (hz::model::logicalFace(he->face->topoId.tag()) ==
            hz::model::logicalFace(he->twin->face->topoId.tag())) {
            continue;
        }
        names.insert(named(hz::model::logicalEdge(edge.topoId.tag()), {}));
    }
    return names;
}

/// How many of @p solid's faces lie on each kind of surface.
std::map<SurfaceKind, int> surfaceKinds(const hz::topo::Solid& solid) {
    std::map<SurfaceKind, int> kinds;
    for (const auto& face : solid.faces()) {
        if (face.exactSurface) ++kinds[face.exactSurface->kind()];
    }
    return kinds;
}

/// @p solid is combinatorially valid, its exact geometry agrees with its topology at its own
/// tolerance, every face is exact (and has no NURBS carrier), and it measures @p volume to 1e-9.
void expectValidAndExact(const hz::topo::Solid& solid, double volume) {
    EXPECT_TRUE(solid.isValid()) << solid.validationReport();
    const auto issues = hz::topo::validateExact(solid, hz::topo::exactTolerance(solid));
    EXPECT_TRUE(issues.empty()) << issues.size() << " issues, the first: "
                                << (issues.empty() ? "" : issues.front().detail);
    for (const auto& face : solid.faces()) {
        EXPECT_NE(face.exactSurface, nullptr) << face.topoId.tag();
        EXPECT_EQ(face.surface, nullptr) << "a constructed face has no NURBS carrier";
    }
    const auto props = hz::model::MassPropertiesCalculator::compute(solid);
    ASSERT_TRUE(props.valid) << props.problem;
    EXPECT_NEAR(props.volume, volume, 1e-9 * volume);
}

/// expectValidAndExact, and @p solid meshes with no problem.
void expectValidMeshedAndExact(const hz::topo::Solid& solid, double volume) {
    expectValidAndExact(solid, volume);
    const hz::test::FaceMeshes mesh = hz::test::meshed(solid);
    EXPECT_EQ(mesh.problem, "");
    EXPECT_GT(mesh.triangles(), 0u);
}

}  // namespace

// A rectangle against the axis is a cylinder and two discs: three faces, two vertices (one on
// each rim) and three edges (the rims and the seam), pi r^2 h.
TEST(ExactRevolve, ARectangleAgainstTheAxisIsACylinderWithDiscs) {
    const auto solid = revolved(rectangle(), kTwoPi);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 3u);
    EXPECT_EQ(solid->edges().size(), 3u);
    EXPECT_EQ(solid->vertices().size(), 2u);
    EXPECT_EQ(surfaceKinds(*solid),
              (std::map<SurfaceKind, int>{{SurfaceKind::Plane, 2}, {SurfaceKind::Cylinder, 1}}));
    expectValidMeshedAndExact(*solid, kPi * 9.0 * 5.0);
}

// A triangle against the axis is a disc and a cone to its apex, where its seam ends: pi r^2 h / 3.
TEST(ExactRevolve, ATriangleAgainstTheAxisIsAnApexCone) {
    const auto solid = revolved(triangle(), kTwoPi);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 2u);
    EXPECT_EQ(solid->edges().size(), 2u) << "the rim and the seam";
    EXPECT_EQ(solid->vertices().size(), 2u) << "on the rim, and the apex";
    EXPECT_EQ(surfaceKinds(*solid),
              (std::map<SurfaceKind, int>{{SurfaceKind::Plane, 1}, {SurfaceKind::Cone, 1}}));
    expectValidMeshedAndExact(*solid, kPi * 9.0 * 4.0 / 3.0);
}

// A half disc against the axis is a sphere: one face, its seam from pole to pole, 4/3 pi r^3.
TEST(ExactRevolve, ASemicircleIsASphere) {
    const auto solid = revolved(semicircle(), kTwoPi);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 1u);
    EXPECT_EQ(solid->edges().size(), 1u);
    EXPECT_EQ(solid->vertices().size(), 2u) << "the poles";
    EXPECT_EQ(surfaceKinds(*solid), (std::map<SurfaceKind, int>{{SurfaceKind::Sphere, 1}}));
    expectValidMeshedAndExact(*solid, 4.0 / 3.0 * kPi * 8.0);
}

// A disc off the axis is a ring torus: one face bounded by two seams (the rim its corner traces
// and the circle itself), 2 pi^2 R r^2.
TEST(ExactRevolve, AnOffAxisCircleIsATorus) {
    const auto solid = revolved(offAxisCircle(), kTwoPi);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 1u);
    EXPECT_EQ(solid->edges().size(), 2u);
    EXPECT_EQ(solid->vertices().size(), 1u);
    EXPECT_EQ(surfaceKinds(*solid), (std::map<SurfaceKind, int>{{SurfaceKind::Torus, 1}}));
    expectValidMeshedAndExact(*solid, 2.0 * kPi * kPi * 5.0 * 1.0);
}

// An arc off the axis whose circle reaches the axis (r >= R) makes the part of a torus's tube on
// its side of the axis, from pole to pole. The lemon between such an arc and the axis measures
// what Pappus gives it: 2 pi times its area's moment about the axis, pi (6 sqrt 3 - 8 pi / 3).
TEST(ExactRevolve, AnArcWhoseCircleReachesTheAxisIsPartOfATorus) {
    const auto solid = revolved(lemon(), kTwoPi);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 1u);
    EXPECT_EQ(surfaceKinds(*solid), (std::map<SurfaceKind, int>{{SurfaceKind::Torus, 1}}));
    expectValidMeshedAndExact(*solid, kLemonVolume);
    const auto* torus =
        dynamic_cast<const hz::geo::Torus*>(solid->faces().front().exactSurface.get());
    ASSERT_NE(torus, nullptr);
    EXPECT_NEAR(torus->majorRadius(), -1.0, 1e-12);
    EXPECT_NEAR(torus->minorRadius(), 2.0, 1e-12);

    // The solid on the tube's outer side: a post whose side flares out as it rises, between where
    // the circle of radius 2 about (3/2, 0) is at 130 and at 100 degrees.
    const auto on = [](double degrees) {
        const double phi = degrees * kPi / 180.0;
        return Vec2(1.5 + 2.0 * std::cos(phi), 2.0 * std::sin(phi));
    };
    const Vec2 low = on(130.0);
    const Vec2 high = on(100.0);
    const Profile post = {arc({1.5, 0}, 2.0, 100.0 * kPi / 180.0, 130.0 * kPi / 180.0),
                          line(low, {0, low.y}), line({0, low.y}, {0, high.y}),
                          line({0, high.y}, high)};
    const auto flared = revolved(post, kTwoPi);
    ASSERT_NE(flared, nullptr);
    EXPECT_EQ(surfaceKinds(*flared),
              (std::map<SurfaceKind, int>{{SurfaceKind::Plane, 2}, {SurfaceKind::Torus, 1}}));
    // pi times the integral of (3/2 - sqrt(4 - z^2))^2.
    const auto under = [](double z) {
        return 6.25 * z - z * z * z / 3.0 -
               1.5 * (z * std::sqrt(4.0 - z * z) + 4.0 * std::asin(z / 2.0));
    };
    expectValidMeshedAndExact(*flared, kPi * (under(high.y) - under(low.y)));

    // An apple, and an ogive, which comes to one pole only.
    for (const Profile& whole : {apple(), ogive()}) {
        const auto turned = revolved(whole, kTwoPi);
        ASSERT_NE(turned, nullptr);
        EXPECT_EQ(surfaceKinds(*turned).at(SurfaceKind::Torus), 1);
        const auto issues = hz::topo::validateExact(*turned, hz::topo::exactTolerance(*turned));
        EXPECT_TRUE(issues.empty()) << issues.front().detail;
    }
}

// Whether a circle touches the axis is for rounding to say, and what is made does not hang on it.
// The outer half of a disc of radius 1 whose centre lies R = 1 +- 1e-12 from the axis (a horn torus
// to the model's resolution) lies on a torus, as it does at R = 2. Each measures what Pappus gives
// the half disc, pi^2 R + 4 pi / 3, its flat side a cylinder.
TEST(ExactRevolve, AnArcWhoseCircleTouchesTheAxisToRounding) {
    for (const double R : {1.0 + 1e-12, 1.0, 1.0 - 1e-12, 2.0}) {
        SCOPED_TRACE(R);
        const Profile half = {arc({R, 0}, 1.0, -kPi / 2, kPi / 2), line({R, 1}, {R, -1})};
        const auto solid = revolved(half, kTwoPi);
        ASSERT_NE(solid, nullptr);
        EXPECT_EQ(surfaceKinds(*solid), (std::map<SurfaceKind, int>{{SurfaceKind::Torus, 1},
                                                                    {SurfaceKind::Cylinder, 1}}));
        expectValidMeshedAndExact(*solid, kPi * kPi * R + 4.0 * kPi / 3.0);
    }
}

// The upper outer quarter of such a disc comes down to the axis along it: at the place the circle
// touches it, the torus's one pole, or as near the axis but a good way up it, which no pole is, and
// the face is then a B-spline surface.
TEST(ExactRevolve, AnArcThatComesToTheAxisAlongIt) {
    for (const double short_ : {0.0, 1e-12, 5e-4}) {
        SCOPED_TRACE(short_);
        auto round = std::make_shared<DraftArc>(Vec2(1, 0), 1, 0.0, kPi - short_);
        const Vec2 low = round->endPoint();
        const Profile profile = {round, line(low, {low.x, -1}), line({low.x, -1}, {2, -1}),
                                 line({2, -1}, {2, 0})};
        const auto solid = revolved(profile, kTwoPi);
        ASSERT_NE(solid, nullptr);
        const SurfaceKind kind = short_ < 1e-6 ? SurfaceKind::Torus : SurfaceKind::Nurbs;
        EXPECT_EQ(surfaceKinds(*solid).count(kind), 1U);
        const auto issues = hz::topo::validateExact(*solid, hz::topo::exactTolerance(*solid));
        EXPECT_TRUE(issues.empty()) << issues.front().detail;
        const auto mass = hz::model::MassPropertiesCalculator::compute(*solid);
        ASSERT_TRUE(mass.valid) << mass.problem;
        // The disc's upper half's moment about the axis, and the cylinder's under it.
        EXPECT_NEAR(mass.volume, kPi * kPi + 4.0 * kPi, 1e-5);
    }
}

// A profile with one corner on the axis, which its sides leave aslant: two cones tip to tip, and
// the solid touches itself where they meet. Each has a corner of its own there, or it is no solid
// that anything could be cut from.
TEST(ExactRevolve, AProfileThatTouchesTheAxisAtACorner) {
    const Profile wedge = {line({0, 0}, {2, 1}), line({2, 1}, {2, -1}), line({2, -1}, {0, 0})};
    for (const double angle : {kTwoPi, 3.0}) {
        SCOPED_TRACE(angle);
        const auto solid = revolved(wedge, angle);
        ASSERT_NE(solid, nullptr);
        EXPECT_EQ(solid->vertexCount(), angle == kTwoPi ? 4u : 5u);
        const double volume = angle * 8.0 / 3.0;  // the triangle's area, 2, its middle 4/3 out
        expectValidMeshedAndExact(*solid, volume);
        const auto box = hz::model::exact::makeBox(
            hz::geo::Frame::fromAxis({-3, 0.0, -3}, {0, 1, 0}, {0, 0, 1}), 6, 6, 2);
        const auto cut = hz::model::exact::combine(*solid, *box, hz::model::BooleanType::Subtract);
        ASSERT_EQ(cut.outcome, hz::model::exact::BooleanOutcome::Made) << cut.reason;
        ASSERT_EQ(cut.bodies.size(), 1u);
        expectValidMeshedAndExact(*cut.bodies.front(), volume / 2);
    }
}

// A circle that starts where it is nearest the axis, and clears it by about as much as the model
// resolves: it touches it, and is a ring whose hole is one point, or it does not.
TEST(ExactRevolve, ACircleThatAllButTouchesTheAxisWhereItStarts) {
    for (const double angle : {kTwoPi, 3.0}) {
        for (const double clear :
             {0.0, 1e-9, 1e-8, 1e-7, 2.4e-7, 3e-7, 3.6e-7, 4e-7, 4.4e-7, 5e-7, 1e-6}) {
            SCOPED_TRACE(testing::Message() << angle << ' ' << clear);
            const double off = 1.0 + clear;
            const auto solid = revolved({circle({-off, 0}, 1.0)}, angle);
            ASSERT_NE(solid, nullptr);
            const auto issues = hz::topo::validateExact(*solid, hz::topo::exactTolerance(*solid));
            EXPECT_TRUE(issues.empty()) << issues.size() << ": " << issues.front().detail;
            const auto mass = hz::model::MassPropertiesCalculator::compute(*solid);
            ASSERT_TRUE(mass.valid) << mass.problem;
            // Where it ends is moved onto the axis: by no more than it is off it.
            EXPECT_NEAR(mass.volume, angle * off * kPi, angle * clear + 1e-9);
            // Not yet cut: a ring whose hole is too narrow, and one that ends where it touches
            // itself.
            if (clear > 4.5e-7 || angle < kTwoPi) continue;
            const auto box = hz::model::exact::makeBox(
                hz::geo::Frame::fromAxis({-3, 0.25, -3}, {0, 1, 0}, {0, 0, 1}), 6, 6, 2);
            const auto cut =
                hz::model::exact::combine(*solid, *box, hz::model::BooleanType::Subtract);
            ASSERT_EQ(cut.outcome, hz::model::exact::BooleanOutcome::Made) << cut.reason;
            ASSERT_EQ(cut.bodies.size(), 1u);
            // The disc under a line a quarter up: its area, and its middle on the axis's side.
            const double under = kPi / 2 + std::asin(0.25) + 0.25 * std::sqrt(1 - 0.0625);
            EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*cut.bodies.front()).volume,
                        angle * off * under, angle * clear + 1e-9);
        }
    }
}

// A partial turn is capped at both ends by the profile: the rectangle a quarter turn is two
// sectors of a disc, a quarter cylinder and two caps, five faces, pi r^2 h / 4. Where the profile
// met the axis the caps meet along it.
TEST(ExactRevolve, AQuarterTurnHasCaps) {
    const auto solid = revolved(rectangle(), kPi / 2.0);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 5u);
    EXPECT_EQ(solid->vertices().size(), 6u);
    EXPECT_EQ(solid->edges().size(), 9u);
    EXPECT_TRUE(solid->checkEulerFormula());
    EXPECT_EQ(surfaceKinds(*solid),
              (std::map<SurfaceKind, int>{{SurfaceKind::Plane, 4}, {SurfaceKind::Cylinder, 1}}));
    EXPECT_EQ(faceNames(*solid).count("x/cap_start"), 1u);
    EXPECT_EQ(faceNames(*solid).count("x/cap_end"), 1u);
    expectValidMeshedAndExact(*solid, kPi * 9.0 * 5.0 / 4.0);
}

// Review Focus 3: a profile with a sloped edge meeting the axis (an apex) and an arc meeting it (a
// pole), turned a whole turn, a quarter and 359.9 degrees, on the sketch's own plane and on one
// tilted and turned. Each validates, meshes and measures its share of 30 pi exactly.
TEST(ExactRevolve, APoleAndAnApexAtAnyAngle) {
    for (const SketchPlane& plane : {SketchPlane(), inclined()}) {
        for (const double angle : {kTwoPi, kPi / 2.0, 359.9 * kPi / 180.0}) {
            SCOPED_TRACE(angle);
            const auto solid = revolved(poleAndApex(), angle, plane);
            ASSERT_NE(solid, nullptr);
            const bool whole = angle == kTwoPi;
            EXPECT_EQ(solid->faceCount(), whole ? 2u : 4u);
            EXPECT_EQ(surfaceKinds(*solid).at(SurfaceKind::Sphere), 1);
            EXPECT_EQ(surfaceKinds(*solid).at(SurfaceKind::Cone), 1);
            EXPECT_TRUE(solid->checkEulerFormula());
            expectValidMeshedAndExact(*solid, kPoleAndApexVolume * angle / kTwoPi);
        }
    }
}

// The other shapes a partial turn makes: a lune of a ball, a sector of a torus and a slice of a
// lemon, each capped. (A lemon's slice of a hundredth of a radian validates and measures exactly,
// but the read point refines its NURBS face into some 200,000 triangles, 23 s in Debug: not
// meshed here.)
TEST(ExactRevolve, PartialTurnsOfASphereATorusAndALemon) {
    for (const double angle : {kPi / 2.0, 359.9 * kPi / 180.0, 0.01}) {
        SCOPED_TRACE(angle);
        const auto lune = revolved(semicircle(), angle);
        ASSERT_NE(lune, nullptr);
        EXPECT_EQ(lune->faceCount(), 3u);
        expectValidMeshedAndExact(*lune, 2.0 / 3.0 * angle * 8.0);
        const auto ring = revolved(offAxisCircle(), angle);
        ASSERT_NE(ring, nullptr);
        EXPECT_EQ(ring->faceCount(), 3u);
        expectValidMeshedAndExact(*ring, angle * 5.0 * kPi);
        if (angle < 0.1) continue;
        const auto slice = revolved(lemon(), angle);
        ASSERT_NE(slice, nullptr);
        EXPECT_EQ(slice->faceCount(), 3u);
        expectValidMeshedAndExact(*slice, kLemonVolume * angle / kTwoPi);
    }
}

// A washer: its flat ends are rings (an outer loop and an inner one), its sides two cylinders,
// the inner one facing the axis.
TEST(ExactRevolve, AWasherHasRingsAndAnInnerWall) {
    const auto solid = revolved(washer(), kTwoPi);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faceCount(), 4u);
    EXPECT_EQ(surfaceKinds(*solid),
              (std::map<SurfaceKind, int>{{SurfaceKind::Plane, 2}, {SurfaceKind::Cylinder, 2}}));
    int rings = 0;
    int reversed = 0;
    for (const auto& face : solid->faces()) {
        if (face.innerLoops.size() == 1) ++rings;
        if (face.reversed) ++reversed;
    }
    EXPECT_EQ(rings, 2);
    EXPECT_EQ(reversed, 1) << "the inner wall's cylinder faces the axis";
    expectValidMeshedAndExact(*solid, kPi * (16.0 - 4.0) * 3.0);
    const auto quarter = revolved(washer(), kPi / 2.0);
    ASSERT_NE(quarter, nullptr);
    EXPECT_EQ(quarter->faceCount(), 6u);
    expectValidMeshedAndExact(*quarter, kPi * (16.0 - 4.0) * 3.0 / 4.0);
}

// A hole in the profile is no Boolean. Through a whole turn it sweeps a cavity, a shell of its
// own facing in; through part of one it is a tunnel, an inner loop of each cap.
TEST(ExactRevolve, AHoleInTheProfileIsACavityOrInnerLoops) {
    for (const SketchPlane& plane : {SketchPlane(), inclined()}) {
        const Profile p = holed();
        const auto whole = revolved(p, kTwoPi, plane);
        ASSERT_NE(whole, nullptr);
        EXPECT_EQ(whole->shellCount(), 2u);
        EXPECT_EQ(whole->faceCount(), 5u);
        EXPECT_EQ(faceNames(*whole).count(named("x~hole0/revolved:{4}", p)), 1u);
        expectValidMeshedAndExact(*whole, kTwoPi * kHoledVolumePerRadian);

        const auto quarter = revolved(p, kPi / 2.0, plane);
        ASSERT_NE(quarter, nullptr);
        EXPECT_EQ(quarter->shellCount(), 1u);
        EXPECT_EQ(quarter->faceCount(), 7u);
        for (const auto& face : quarter->faces()) {
            const bool cap = face.topoId.tag() == "x/cap_start" || face.topoId.tag() == "x/cap_end";
            EXPECT_EQ(face.innerLoops.size(), cap ? 1u : 0u) << face.topoId.tag();
        }
        EXPECT_EQ(faceNames(*quarter).count(named("x~hole0/revolved:{4}", p)), 1u);
        expectValidMeshedAndExact(*quarter, kPi / 2.0 * kHoledVolumePerRadian);
    }
}

// The profile's material lies to the left of its loops in the half-plane it turns in whichever
// way round it is drawn, whichever side of the axis it lies on and whichever way the axis points:
// each such revolve is the same solid, every face facing out.
TEST(ExactRevolve, EitherSideEitherWayRoundAndEitherWayUp) {
    const auto mirrored = [](const Profile& profile) {
        Profile out;
        for (const auto& e : profile) {
            if (const auto* l = dynamic_cast<const DraftLine*>(e.get())) {
                out.push_back(line({-l->start().x, l->start().y}, {-l->end().x, l->end().y}));
            } else if (const auto* a = dynamic_cast<const DraftArc*>(e.get())) {
                out.push_back(arc({-a->center().x, a->center().y}, a->radius(), kPi - a->endAngle(),
                                  kPi - a->startAngle()));
            }
        }
        return out;
    };
    const auto clockwise = [](const Profile& profile) {
        Profile out;
        for (auto it = profile.rbegin(); it != profile.rend(); ++it) {
            if (const auto* l = dynamic_cast<const DraftLine*>(it->get())) {
                out.push_back(line(l->end(), l->start()));
            } else {
                out.push_back(*it);
            }
        }
        return out;
    };
    for (const double angle : {kTwoPi, kPi / 2.0}) {
        SCOPED_TRACE(angle);
        const double volume = kPoleAndApexVolume * angle / kTwoPi;
        for (const Profile& profile : {poleAndApex(), clockwise(poleAndApex())}) {
            for (const Vec3& axis : {Vec3(0, 1, 0), Vec3(0, -1, 0)}) {
                std::string why;
                auto solid = hz::model::exact::revolve(profile, SketchPlane(), Vec3(), axis, angle,
                                                       "x", &why);
                ASSERT_NE(solid, nullptr) << why;
                expectValidAndExact(*solid, volume);
                solid = hz::model::exact::revolve(mirrored(profile), SketchPlane(), Vec3(), axis,
                                                  angle, "x", &why);
                ASSERT_NE(solid, nullptr) << why;
                expectValidAndExact(*solid, volume);
            }
        }
    }
}

// Regions on the two sides of the axis turn half a turn apart, and what they make is joined where
// it meets: nothing of it inside, no edge where two faces come out flush. Two squares of 3, one 5
// from the axis and one 6 on the other side.
TEST(ExactRevolve, RegionsOnBothSidesOfTheAxisAreJoined) {
    const auto square = [](double x, double y) {
        return Profile{line({x, y}, {x + 3, y}), line({x + 3, y}, {x + 3, y + 3}),
                       line({x + 3, y + 3}, {x, y + 3}), line({x, y + 3}, {x, y})};
    };
    const auto both = [](Profile one, const Profile& two) {
        one.insert(one.end(), two.begin(), two.end());
        return one;
    };
    const Profile uneven = both(square(5, 0), square(-9, 0));
    struct Case {
        const char* what;
        Profile profile;
        double angle;
        std::size_t shells, faces;
        double volume;
    };
    // A turn of 5 to 8 is 39 pi of area, of 6 to 9 it is 45 pi, and of what both have 28 pi.
    const Profile rings = both(square(5, 0), square(-8, 1));
    for (const Case& c : {
             Case{"one ring from 5 to 9", uneven, kTwoPi, 1, 4, 3.0 * 56.0 * kPi},
             // Four walls, a top and a bottom, and the steps where the one ends beside the other.
             Case{"two halves end to end", uneven, kPi, 1, 10, 3.0 * 42.0 * kPi},
             Case{"two quarters apart", uneven, kPi / 2, 2, 12, 3.0 * 21.0 * kPi},
             Case{"more than half a turn each", uneven, 1.5 * kPi, 1, 10, 3.0 * 49.0 * kPi},
             Case{"mirror images", both(square(5, 0), square(-8, 0)), kTwoPi, 1, 4,
                  3.0 * 39.0 * kPi},
             Case{"mirror images, half a turn each", both(square(5, 0), square(-8, 0)), kPi, 1, 4,
                  3.0 * 39.0 * kPi},
             Case{"one above the other", rings, kTwoPi, 1, 4, 4.0 * 39.0 * kPi},
         }) {
        SCOPED_TRACE(c.what);
        for (const SketchPlane& plane : {SketchPlane(), inclined()}) {
            for (const double up : {1.0, -1.0}) {
                std::string why;
                const auto solid = hz::model::exact::revolve(
                    c.profile, plane, plane.origin(), plane.yAxis() * up, c.angle, "x", &why);
                ASSERT_NE(solid, nullptr) << why;
                EXPECT_EQ(solid->shellCount(), c.shells);
                EXPECT_EQ(solid->faceCount(), c.faces);
                expectValidMeshedAndExact(*solid, c.volume);
            }
        }
    }
}

// A ball of 3, half of it drawn, and on the other side of the axis a ring that runs round it, half
// sunk in; and a hollow ring, which the other side's turn fills.
TEST(ExactRevolve, RoundRegionsOnBothSidesOfTheAxisAreJoined) {
    Profile belted = {arc({0, 0}, 3, -kPi / 2, kPi / 2), line({0, 3}, {0, -3})};
    belted.push_back(circle({-3.5, 0}, 1));
    std::string why;
    auto solid =
        hz::model::exact::revolve(belted, SketchPlane(), Vec3(), Vec3(0, 1, 0), kTwoPi, "x", &why);
    ASSERT_NE(solid, nullptr) << why;
    // What the two share is turned from the lens of the two circles, which meet h from the axis.
    // Its moment about the axis: the ball's part gives 2/3 c^3, c half the chord, and the ring's
    // 3.5 times its area less as much.
    const double h = (3.5 * 3.5 + 9.0 - 1.0) / 7.0;
    const double away = 3.5 - h;  // of the chord from the ring's own centre
    const double moment = 3.5 * (std::acos(away) - away * std::sqrt(9.0 - h * h));
    EXPECT_EQ(solid->shellCount(), 1u);
    EXPECT_EQ(solid->faceCount(), 3u) << "the ball above and below, and the ring outside it";
    expectValidMeshedAndExact(*solid, 36.0 * kPi + kTwoPi * 3.5 * kPi - kTwoPi * moment);

    Profile ring = {circle({6, 0}, 2), circle({6, 0}, 1)};
    ring.push_back(circle({-6, 0}, 1.5));
    solid =
        hz::model::exact::revolve(ring, SketchPlane(), Vec3(), Vec3(0, 1, 0), kTwoPi, "x", &why);
    ASSERT_NE(solid, nullptr) << why;
    EXPECT_EQ(solid->shellCount(), 1u) << "the hole is filled";
    EXPECT_EQ(solid->faceCount(), 1u);
    expectValidMeshedAndExact(*solid, kTwoPi * 6.0 * kPi * 4.0);
}

// A sketch whose ends meet within the profile's join tolerance but miss by more than the model's
// resolution: on a part a millimetre across, a cone's line misses the arc after it by 0.9 nm.
// The corner where the arc's own end misses its vertex has the gap as its vertices' tolerance
// and its rim's (topo::ToleranceGrowth), and the solid validates; nothing else grows.
TEST(ExactRevolve, ASketchsLooseEndsAreItsCornersTolerances) {
    const double gap = 9e-7;
    const Profile loose = {line({0, 0.3}, {0.25, gap}), arc({0, 0}, 0.25, -kPi / 2, 0),
                           line({0, -0.25}, {0, 0.3})};
    for (const double angle : {kTwoPi, kPi / 2.0}) {
        SCOPED_TRACE(angle);
        const auto solid = revolved(loose, angle);
        ASSERT_NE(solid, nullptr);
        const hz::math::ModelTolerance tolerance = hz::topo::exactTolerance(*solid);
        ASSERT_GT(gap, tolerance.linear) << "a gap the resolution does not cover";
        const auto issues = hz::topo::validateExact(*solid, tolerance);
        EXPECT_TRUE(issues.empty())
            << issues.size()
            << " issues, the first: " << (issues.empty() ? "" : issues.front().detail);
        int looseCorners = 0;
        for (const auto& v : solid->vertices()) {
            if (v.tolerance > 0.0) {
                ++looseCorners;
                EXPECT_NEAR(v.tolerance, gap, 1e-3 * tolerance.linear + 1e-12);
            }
        }
        EXPECT_EQ(looseCorners, angle == kTwoPi ? 1 : 2) << "the corner, at 0 and at the angle";
        int grown = 0;
        for (const auto& e : solid->edges()) {
            if (e.tolerance > 0.0) ++grown;
        }
        EXPECT_EQ(grown, 1) << "the corner's rim";
    }
}

// Each exact face is named with the logical name the faceted revolve gave its facets, and the edges
// between them likewise. A profile with a hole was a Boolean of those, whose pieces of each cap
// (`/piece:<k>`) are one face here (Ruling 23).
TEST(ExactRevolve, NamesAreTheRecordedLogicalNames) {
    struct Case {
        const char* what;
        Profile profile;
        double angle;
        std::set<std::string> faces;
        std::set<std::string> edges;
    };
    const std::set<std::string> capped{"x/cap_end", "x/cap_start"};
    const auto with = [](std::set<std::string> a, const std::set<std::string>& b) {
        a.insert(b.begin(), b.end());
        return a;
    };
    std::vector<Case> cases;
    cases.push_back({"a rectangle",
                     rectangle(),
                     kTwoPi,
                     {"x/revolved:{0}", "x/revolved:{1}", "x/revolved:{2}"},
                     {"x/edge:revolved:{0}|revolved:{1}", "x/edge:revolved:{1}|revolved:{2}"}});
    cases.push_back(
        {"a rectangle, a quarter turn",
         rectangle(),
         kPi / 2.0,
         with(capped, {"x/revolved:{0}", "x/revolved:{1}", "x/revolved:{2}"}),
         {"x/edge:cap_end|cap_start", "x/edge:cap_end|revolved:{0}", "x/edge:cap_end|revolved:{1}",
          "x/edge:cap_end|revolved:{2}", "x/edge:cap_start|revolved:{0}",
          "x/edge:cap_start|revolved:{1}", "x/edge:cap_start|revolved:{2}",
          "x/edge:revolved:{0}|revolved:{1}", "x/edge:revolved:{1}|revolved:{2}"}});
    cases.push_back({"a triangle",
                     triangle(),
                     kTwoPi,
                     {"x/revolved:{0}", "x/revolved:{1}"},
                     {"x/edge:revolved:{1}|revolved:{0}"}});
    cases.push_back({"a half disc", semicircle(), kTwoPi, {"x/revolved:{0}"}, {}});
    cases.push_back({"a half disc, a quarter turn",
                     semicircle(),
                     kPi / 2.0,
                     with(capped, {"x/revolved:{0}"}),
                     {"x/edge:cap_end|cap_start", "x/edge:cap_end|revolved:{0}",
                      "x/edge:cap_start|revolved:{0}"}});
    cases.push_back({"a torus", offAxisCircle(), kTwoPi, {"x/revolved:{0}"}, {}});
    cases.push_back({"a torus, a quarter turn",
                     offAxisCircle(),
                     kPi / 2.0,
                     with(capped, {"x/revolved:{0}"}),
                     {"x/edge:cap_end|revolved:{0}", "x/edge:cap_start|revolved:{0}"}});
    cases.push_back({"a lemon", lemon(), kTwoPi, {"x/revolved:{0}"}, {}});
    cases.push_back({"a pole and an apex",
                     poleAndApex(),
                     kTwoPi,
                     {"x/revolved:{0}", "x/revolved:{1}"},
                     {"x/edge:revolved:{0}|revolved:{1}"}});
    for (const double angle : {kPi / 2.0, 359.9 * kPi / 180.0}) {
        cases.push_back({"a pole and an apex, a partial turn",
                         poleAndApex(),
                         angle,
                         with(capped, {"x/revolved:{0}", "x/revolved:{1}"}),
                         {"x/edge:cap_end|cap_start", "x/edge:cap_end|revolved:{0}",
                          "x/edge:cap_end|revolved:{1}", "x/edge:cap_start|revolved:{0}",
                          "x/edge:cap_start|revolved:{1}", "x/edge:revolved:{0}|revolved:{1}"}});
    }
    const std::set<std::string> washerFaces{"x/revolved:{0}", "x/revolved:{1}", "x/revolved:{2}",
                                            "x/revolved:{3}"};
    const std::set<std::string> washerEdges{
        "x/edge:revolved:{0}|revolved:{1}", "x/edge:revolved:{0}|revolved:{3}",
        "x/edge:revolved:{1}|revolved:{2}", "x/edge:revolved:{2}|revolved:{3}"};
    cases.push_back({"a washer", washer(), kTwoPi, washerFaces, washerEdges});
    cases.push_back(
        {"a washer, a quarter turn", washer(), kPi / 2.0, with(capped, washerFaces),
         with(washerEdges, {"x/edge:cap_end|revolved:{0}", "x/edge:cap_end|revolved:{1}",
                            "x/edge:cap_end|revolved:{2}", "x/edge:cap_end|revolved:{3}",
                            "x/edge:cap_start|revolved:{0}", "x/edge:cap_start|revolved:{1}",
                            "x/edge:cap_start|revolved:{2}", "x/edge:cap_start|revolved:{3}"})});
    cases.push_back({"a square with a hole", holed(), kTwoPi,
                     with(washerFaces, {"x~hole0/revolved:{4}"}), washerEdges});
    cases.push_back(
        {"a square with a hole, a quarter turn", holed(), kPi / 2.0,
         with(capped, with(washerFaces, {"x~hole0/revolved:{4}"})),
         with(washerEdges,
              {"edge:x/cap_end|x~hole0/revolved:{4}", "edge:x/cap_start|x~hole0/revolved:{4}",
               "x/edge:cap_end|revolved:{0}", "x/edge:cap_end|revolved:{1}",
               "x/edge:cap_end|revolved:{2}", "x/edge:cap_end|revolved:{3}",
               "x/edge:cap_start|revolved:{0}", "x/edge:cap_start|revolved:{1}",
               "x/edge:cap_start|revolved:{2}", "x/edge:cap_start|revolved:{3}"})});
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto solid = revolved(c.profile, c.angle);
        ASSERT_NE(solid, nullptr);
        EXPECT_EQ(faceNames(*solid), named(c.faces, c.profile));
        EXPECT_EQ(logicalEdges(*solid), named(c.edges, c.profile));
    }
}

// What it cannot make it refuses, saying why: a profile across the axis, an axis out of the
// profile's plane, an angle of nothing or of more than a turn.
TEST(ExactRevolve, WhatItCannotMakeIsRefused) {
    const auto refusal = [](const Profile& profile, const Vec3& axisPoint, const Vec3& axisDir,
                            double angle) {
        std::string why;
        EXPECT_EQ(
            hz::model::exact::revolve(profile, SketchPlane(), axisPoint, axisDir, angle, "x", &why),
            nullptr);
        return why;
    };
    const Vec3 y(0, 1, 0);
    const std::string oneSide =
        "the profile must lie on one side of the axis, in a plane the axis passes through";
    const Profile across = {line({-1, 0}, {3, 0}), line({3, 0}, {3, 5}), line({3, 5}, {-1, 5}),
                            line({-1, 5}, {-1, 0})};
    EXPECT_EQ(refusal(across, Vec3(), y, kTwoPi), oneSide);
    EXPECT_EQ(refusal(rectangle(), Vec3(0, 0, 1), y, kTwoPi), oneSide);  // off the profile's plane
    EXPECT_EQ(refusal(rectangle(), Vec3(), Vec3(0, 0, 1), kTwoPi), oneSide);  // square to it
    const std::string angles = "the revolve angle must be more than 0 and at most 360 degrees";
    EXPECT_EQ(refusal(rectangle(), Vec3(), y, 0.0), angles);
    EXPECT_EQ(refusal(rectangle(), Vec3(), y, 7.0), angles);
    EXPECT_EQ(refusal(rectangle(), Vec3(), Vec3(), kTwoPi), "the revolve axis has no direction");
    EXPECT_FALSE(refusal({}, Vec3(), y, kTwoPi).empty());
    EXPECT_EQ(refusal({line({0, 0}, {1, 0})}, Vec3(), y, kTwoPi),
              "the profile is open: its ends at (0, 0) and (1, 0) do not meet");
    // An arc that touches the axis, and ends a hair past that, still on it to the resolution.
    const double end = kPi + 1e-4;
    const Profile beside = {arc({1, 0}, 1, kPi / 2, end),
                            line({1 + std::cos(end), std::sin(end)}, {1, 1})};
    EXPECT_EQ(refusal(beside, Vec3(), y, kTwoPi),
              "an arc of the profile about (1, 0) reaches the axis beside its end on it");
}

// A curve of the profile that touches the axis between its ends comes to a cusp there on both
// sides of the place. A circle sweeps one face from cusp to cusp, its seam the circle from there
// round, as makeTorus makes a horn; an arc sweeps two, named for it in the order it runs,
// whichever side of the axis it is drawn. Through part of a turn the two cusps are one vertex, on
// the caps' outlines. A circle that misses the axis by less than the model resolves, or crosses it
// by what rounding does, touches it.
TEST(ExactRevolve, ACurveThatTouchesTheAxisComesToACuspThere) {
    const auto entity = [](const Profile& profile, std::size_t i) {
        return "x/revolved:e" + std::to_string(profile[i]->id());
    };
    const auto expectBuilt = [](const hz::topo::Solid& solid, double volume, bool meshed) {
        if (meshed) {
            expectValidMeshedAndExact(solid, volume);
        } else {
            expectValidAndExact(solid, volume);
        }
    };
    for (const double off : {0.0, 1e-12, 1e-10, 1e-9, -1e-12, -1e-9}) {
        for (const double side : {1.0, -1.0}) {
            const bool meshed = side > 0 && (off == 0.0 || off == 1e-9);  // some 100 ms each
            SCOPED_TRACE(std::to_string(side) + " off by " + std::to_string(off * 1e9) + "e-9");
            const double R = 1.0 + off;
            const Profile disc = {circle({side * R, 0}, 1)};
            const auto horn = revolved(disc, kTwoPi);
            ASSERT_NE(horn, nullptr);
            EXPECT_EQ(faceNames(*horn), (std::set<std::string>{entity(disc, 0)}));
            EXPECT_EQ(horn->edgeCount(), 1u);
            EXPECT_EQ(horn->vertexCount(), 2u);
            for (const auto& v : horn->vertices()) EXPECT_NEAR(v.point.length(), 0.0, 1e-7);
            expectBuilt(*horn, kTwoPi * R * kPi, meshed);

            const auto wedge = revolved(disc, kPi / 2);
            ASSERT_NE(wedge, nullptr);
            EXPECT_EQ(wedge->faceCount(), 3u);
            EXPECT_EQ(wedge->edgeCount(), 2u);
            EXPECT_EQ(wedge->vertexCount(), 1u);
            expectBuilt(*wedge, kPi / 2 * R * kPi, meshed);

            // The half disc on the axis's side, its round side touching it.
            const double from = side > 0 ? kPi / 2 : -kPi / 2;
            const Profile round = {arc({side * R, 0}, 1, from, from + kPi),
                                   line({side * R, -1}, {side * R, 1})};
            for (const double angle : {kTwoPi, 1.5 * kPi}) {
                const auto solid = revolved(round, angle);
                ASSERT_NE(solid, nullptr);
                const auto names = faceNames(*solid);
                EXPECT_EQ(names.size(), angle < kTwoPi ? 5u : 3u);
                for (const char* piece : {"/piece:0", "/piece:1"}) {
                    EXPECT_EQ(names.count(entity(round, 0) + piece), 1u) << piece;
                }
                // The first is the half the arc starts on: above, drawn to the right of the axis,
                // and below, drawn to its left.
                for (const auto& f : solid->faces()) {
                    if (f.topoId.tag() != entity(round, 0) + "/piece:0") continue;
                    const auto* he = f.outerLoop->halfEdge;
                    do {
                        EXPECT_GT(side * he->origin->point.y, -1e-7);
                        he = he->next;
                    } while (he != f.outerLoop->halfEdge);
                }
                expectBuilt(*solid, angle * (R - 4 / (3 * kPi)) * 0.5 * kPi, meshed);
            }
        }
    }
}

// However small it is, a horn is drawn whole down to its cusp.
TEST(ExactRevolve, ATinyHornIsDrawnWhole) {
    for (const double r : {1.0, 0.002, 0.001, 0.0002}) {
        SCOPED_TRACE(r);
        const auto solid = revolved({circle({r, 0}, r)}, kTwoPi);
        ASSERT_NE(solid, nullptr);
        const double volume = kTwoPi * kPi * r * r * r;
        expectValidMeshedAndExact(*solid, volume);
        // Chords that turn by an angle leave this much of what is in a circle, and there are two of
        // those: the round's own, and the one it goes in.
        const double turn = hz::model::SolidTessellator::kDisplayMaxAngle;
        const double left = std::sin(turn) / turn;
        const auto drawn = hz::model::SolidTessellator::tessellate(*solid);
        const double there = hz::drawn::volume(drawn);
        EXPECT_LT(there, volume);
        EXPECT_GT(there, left * left * volume);
    }
}

// How far a profile reaches from its axis: to the farthest of it.
TEST(ExactRevolve, AProfileReachesToTheFarthestOfItFromTheAxis) {
    std::vector<std::shared_ptr<DraftEntity>> square = {
        line({5, 0}, {10, 0}), line({10, 0}, {10, 5}), line({10, 5}, {5, 5}), line({5, 5}, {5, 0})};
    using hz::model::exact::reachFrom;
    EXPECT_NEAR(reachFrom(square, SketchPlane(), Vec3(), Vec3(0, 1, 0)), 10.0, 1e-12);
    EXPECT_NEAR(reachFrom(square, SketchPlane(), Vec3(2, 0, 0), Vec3(0, 1, 0)), 8.0, 1e-12);
    square.pop_back();
    EXPECT_EQ(reachFrom(square, SketchPlane(), Vec3(), Vec3(0, 1, 0)), 0.0)
        << "an open one has none";
}
