// The exact Boolean's first step (stage 5, Task 1): a solid's faces laid out ready to be cut, the
// boxes around them, and whether a point is inside. Each answer is held to the shape's closed
// form, in random places and at three sizes.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "exactboolean/Extents.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::math::BoundingBox;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;

double uniform(std::mt19937& rng, double lo, double hi) {
    // Not std::uniform_real_distribution, whose values differ between libraries.
    return lo + (hi - lo) * (static_cast<double>(rng()) / 4294967296.0);
}

Vec3 randomDirection(std::mt19937& rng) {
    const double z = uniform(rng, -1.0, 1.0);
    const double turn = uniform(rng, 0.0, 2.0 * kPi);
    const double rho = std::sqrt(1.0 - z * z);
    return {rho * std::cos(turn), rho * std::sin(turn), z};
}

geo::Frame randomFrame(std::mt19937& rng, double reach) {
    const Vec3 origin(uniform(rng, -reach, reach), uniform(rng, -reach, reach),
                      uniform(rng, -reach, reach));
    return geo::Frame::fromAxis(origin, randomDirection(rng), randomDirection(rng));
}

/// @p p in @p frame's coordinates.
Vec3 local(const geo::Frame& frame, const Vec3& p) {
    const Vec3 d = p - frame.origin;
    return {d.dot(frame.x), d.dot(frame.y), d.dot(frame.z)};
}

/// How far (rho, z) lies from the turned profile @p corners (its sides on the axis left out),
/// negative inside it.
double turnedDistance(const std::vector<Vec2>& corners, const Vec2& p) {
    double nearest = 1e300;
    bool inside = false;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2 a = corners[i];
        const Vec2 b = corners[(i + 1) % corners.size()];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)) {
            inside = !inside;
        }
        if (a.x == 0.0 && b.x == 0.0) continue;
        const Vec2 along = b - a;
        const double t = std::clamp((p - a).dot(along) / along.dot(along), 0.0, 1.0);
        nearest = std::min(nearest, (p - (a + along * t)).length());
    }
    return inside ? -nearest : nearest;
}

/// A solid, and how far a point lies from its skin: negative inside, never more than the truth in
/// size.
struct Shape {
    std::string name;
    std::unique_ptr<topo::Solid> solid;
    std::function<double(const Vec3&)> distance;
};

/// One of each primitive, of about @p size, each in a frame of its own.
std::vector<Shape> primitives(std::mt19937& rng, double size) {
    std::vector<Shape> shapes;
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        const Vec3 half(0.5 * size, 0.35 * size, 0.2 * size);
        shapes.push_back({"box", exact::makeBox(f, 2 * half.x, 2 * half.y, 2 * half.z),
                          [f, half](const Vec3& p) {
                              const Vec3 q = local(f, p) - half;
                              return std::max({std::abs(q.x) - half.x, std::abs(q.y) - half.y,
                                               std::abs(q.z) - half.z});
                          }});
    }
    const auto turned = [&](const std::string& name, const geo::Frame& f,
                            std::unique_ptr<topo::Solid> solid, std::vector<Vec2> corners) {
        shapes.push_back({name, std::move(solid), [f, corners](const Vec3& p) {
                              const Vec3 q = local(f, p);
                              return turnedDistance(corners, {std::hypot(q.x, q.y), q.z});
                          }});
    };
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        const double r = 0.3 * size;
        turned("cylinder", f, exact::makeCylinder(f, r, size),
               {{0, 0}, {r, 0}, {r, size}, {0, size}});
    }
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        const double r = 0.4 * size;
        turned("cone", f, exact::makeCone(f, r, 0.0, size), {{0, 0}, {r, 0}, {0, size}});
    }
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        turned("frustum", f, exact::makeCone(f, 0.2 * size, 0.45 * size, 0.7 * size),
               {{0, 0}, {0.2 * size, 0}, {0.45 * size, 0.7 * size}, {0, 0.7 * size}});
    }
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        const double r = 0.5 * size;
        shapes.push_back({"sphere", exact::makeSphere(f, r),
                          [f, r](const Vec3& p) { return (p - f.origin).length() - r; }});
    }
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        const double major = 0.4 * size;
        const double minor = 0.15 * size;
        shapes.push_back(
            {"torus", exact::makeTorus(f, major, minor), [f, major, minor](const Vec3& p) {
                 const Vec3 q = local(f, p);
                 return std::hypot(std::hypot(q.x, q.y) - major, q.z) - minor;
             }});
    }
    {
        const geo::Frame f = randomFrame(rng, 3.0 * size);
        const double r = 0.5 * size;
        const double angle = 2.1;
        shapes.push_back(
            {"sphere sector", exact::makeSphereSector(f, r, angle), [f, r, angle](const Vec3& p) {
                 const Vec3 q = local(f, p);
                 double turn = std::atan2(q.y, q.x);
                 if (turn < 0.0) turn += 2.0 * kPi;
                 const double off =
                     std::min({std::abs(q.length() - r), std::abs(q.y),
                               std::abs(std::sin(angle) * q.x - std::cos(angle) * q.y)});
                 return q.length() < r && turn < angle ? -off : off;
             }});
    }
    return shapes;
}

ModelTolerance toleranceOf(const topo::Solid& solid) {
    return topo::exactTolerance(solid);
}

/// @p count points about @p shape, each told as its closed form tells it.
void expectKnowsItsInside(const Shape& shape, std::mt19937& rng, int count) {
    SCOPED_TRACE(shape.name);
    ASSERT_NE(shape.solid, nullptr);
    const ModelTolerance tolerance = toleranceOf(*shape.solid);
    const exact::Operand operand = exact::prepare(*shape.solid, tolerance);
    ASSERT_EQ(operand.problem, "");
    const Vec3 lo = operand.bounds.min() - operand.bounds.size() * 0.1;
    const Vec3 hi = operand.bounds.max() + operand.bounds.size() * 0.1;
    int inside = 0;
    int wrong = 0;
    for (int i = 0; i < count; ++i) {
        const Vec3 p(uniform(rng, lo.x, hi.x), uniform(rng, lo.y, hi.y), uniform(rng, lo.z, hi.z));
        const double d = shape.distance(p);
        if (std::abs(d) <= 2.0 * tolerance.linear) continue;
        const exact::Probed got = exact::pointInSolid(operand, p, tolerance);
        const exact::Where want = d < 0.0 ? exact::Where::Inside : exact::Where::Outside;
        inside += d < 0.0 ? 1 : 0;
        if (got.problem.empty() && got.where == want) continue;
        if (++wrong <= 3) {
            ADD_FAILURE() << "(" << p.x << ", " << p.y << ", " << p.z << "), " << d
                          << " from the skin, was told " << static_cast<int>(got.where) << " "
                          << got.problem;
        }
    }
    EXPECT_EQ(wrong, 0);
    EXPECT_GT(inside, count / 20) << "too few points were inside to say anything";
}

using Profile = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

void addLoop(Profile& profile, const std::vector<Vec2>& corners) {
    for (std::size_t i = 0; i < corners.size(); ++i) {
        profile.push_back(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
}

/// The half-extents of a cylinder's box along each axis from its middle, its axis along @p z.
Vec3 cylinderReach(const Vec3& z, double radius, double height) {
    const auto along = [&](double c) {
        return 0.5 * height * std::abs(c) + radius * std::sqrt(std::max(0.0, 1.0 - c * c));
    };
    return {along(z.x), along(z.y), along(z.z)};
}

void expectBox(const BoundingBox& box, const Vec3& lo, const Vec3& hi, double within) {
    ASSERT_TRUE(box.isValid());
    EXPECT_NEAR(box.min().x, lo.x, within);
    EXPECT_NEAR(box.min().y, lo.y, within);
    EXPECT_NEAR(box.min().z, lo.z, within);
    EXPECT_NEAR(box.max().x, hi.x, within);
    EXPECT_NEAR(box.max().y, hi.y, within);
    EXPECT_NEAR(box.max().z, hi.z, within);
}

}  // namespace

TEST(ExactBooleanProbe, APrimitiveKnowsItsInside) {
    std::mt19937 rng(20261223);
    for (const Shape& shape : primitives(rng, 10.0)) expectKnowsItsInside(shape, rng, 2000);
}

TEST(ExactBooleanProbe, ScalesFromAMillimetreToAHundredMetres) {
    std::mt19937 rng(5);
    for (const double size : {1e-3, 1e5}) {
        SCOPED_TRACE(size);
        for (const Shape& shape : primitives(rng, size)) expectKnowsItsInside(shape, rng, 2000);
    }
}

// B-spline faces take the intersection library's general path: a disc swept aslant, and a torus
// whose tube crosses its axis (an apple, a surface of revolution with two poles).
TEST(ExactBooleanProbe, SplineFacesKnowTheirInside) {
    std::mt19937 rng(77);
    {
        const Profile disc{std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 3.0)};
        const Vec3 along = Vec3(0.6, 0.0, 0.8);
        Shape leaning;
        leaning.name = "leaning disc";
        leaning.solid = hz::model::Extrude::exact(disc, hz::draft::SketchPlane(), along, 10.0, "x");
        leaning.distance = [along](const Vec3& p) {
            const double t = p.z / along.z;
            const double rho = std::hypot(p.x - t * along.x, p.y) - 3.0;
            // The wall leans, so a point is nearer it than its distance in the level plane.
            return std::max(rho * along.z, std::max(-p.z, p.z - 8.0));
        };
        ASSERT_NE(leaning.solid, nullptr);
        ASSERT_EQ(leaning.solid->faces().front().exactSurface != nullptr, true);
        expectKnowsItsInside(leaning, rng, 1000);
    }
    {
        const geo::Frame f = randomFrame(rng, 20.0);
        const Shape apple{"apple", exact::makeTorus(f, 2.0, 4.0), [f](const Vec3& p) {
                              const Vec3 q = local(f, p);
                              return std::hypot(std::hypot(q.x, q.y) - 2.0, q.z) - 4.0;
                          }};
        expectKnowsItsInside(apple, rng, 1000);
    }
}

TEST(ExactBooleanProbe, APointOnAFaceIsOn) {
    std::mt19937 rng(9);
    for (const double size : {1e-3, 10.0, 1e5}) {
        for (const Shape& shape : primitives(rng, size)) {
            SCOPED_TRACE(shape.name + " of " + std::to_string(size));
            const ModelTolerance tolerance = toleranceOf(*shape.solid);
            const exact::Operand operand = exact::prepare(*shape.solid, tolerance);
            ASSERT_EQ(operand.problem, "");
            for (const exact::FaceDomain& face : operand.faces) {
                const geo::Surface& surface = *face.face->exactSurface;
                int placed = 0;
                int wrong = 0;
                for (int tries = 0; tries < 20000 && placed < 200; ++tries) {
                    const Vec2 uv(uniform(rng, face.box.u.min, face.box.u.max),
                                  uniform(rng, face.box.v.min, face.box.v.max));
                    // Well inside the face, so that it is on this one alone.
                    if (exact::pointInFace(face, uv, 20.0 * tolerance.linear) !=
                        exact::Where::Inside) {
                        continue;
                    }
                    ++placed;
                    const Vec3 at = surface.evaluate(uv.x, uv.y);
                    const Vec3 normal = surface.normal(uv.x, uv.y);
                    for (const double off : {0.0, 0.5, -0.5, 3.0, -3.0}) {
                        const Vec3 p = at + normal * (off * tolerance.linear);
                        const exact::Probed got = exact::pointInSolid(operand, p, tolerance);
                        const bool on = got.where == exact::Where::On && got.on == face.face;
                        const bool right =
                            got.problem.empty() &&
                            (std::abs(off) < 1.0 ? on : got.where != exact::Where::On);
                        if (!right && ++wrong <= 3) {
                            ADD_FAILURE() << exact::nameOf(*face.face) << " at (" << uv.x << ", "
                                          << uv.y << "), " << off << " tolerances off, was told "
                                          << static_cast<int>(got.where) << " " << got.problem;
                        }
                    }
                }
                EXPECT_EQ(placed, 200) << exact::nameOf(*face.face);
            }
        }
    }
}

// A ring's hole and a hollow ball's cavity are outside: a revolved profile with a hole in it, and
// a part of two bodies, one inside the other's cavity.
TEST(ExactBooleanProbe, ACavityIsOutside) {
    Profile profile;
    addLoop(profile, {{4, -3}, {10, -3}, {10, 3}, {4, 3}});
    addLoop(profile, {{6, -1}, {8, -1}, {8, 1}, {6, 1}});
    std::string why;
    const hz::draft::SketchPlane plane;
    Shape ring;
    ring.name = "ring with a channel inside it";
    ring.solid = hz::model::Revolve::exact(profile, plane, Vec3(0, 0, 0), Vec3(0, 1, 0), 2.0 * kPi,
                                           "r", &why);
    ASSERT_NE(ring.solid, nullptr) << why;
    ring.distance = [](const Vec3& p) {
        const Vec2 q(std::hypot(p.x, p.z), p.y);
        const double body = turnedDistance({{4, -3}, {10, -3}, {10, 3}, {4, 3}}, q);
        const double channel = turnedDistance({{6, -1}, {8, -1}, {8, 1}, {6, 1}}, q);
        return std::max(body, -channel);
    };
    std::mt19937 rng(3);
    expectKnowsItsInside(ring, rng, 4000);
}

// Lines through an edge, a corner or a seam say nothing, and are cast again another way. Each of
// the fixed directions in turn is made to run through one of a box's corners, the middle of one
// of its edges, a cylinder's seam and its rim, and a ball's pole.
TEST(ExactBooleanProbe, LinesThroughEdgesAreCastAgain) {
    const auto& directions = exact::probeDirections();
    for (std::size_t k = 0; k < directions.size(); ++k) {
        EXPECT_NEAR(directions[k].length(), 1.0, 1e-15);
        for (std::size_t j = 0; j < k; ++j) {
            EXPECT_LT(std::abs(directions[k].dot(directions[j])), 0.99) << k << " and " << j;
        }
    }
    const auto expectCastAgain = [](const topo::Solid& solid, const Vec3& p, const char* what) {
        SCOPED_TRACE(what);
        const ModelTolerance tolerance = toleranceOf(solid);
        const exact::Operand operand = exact::prepare(solid, tolerance);
        ASSERT_EQ(operand.problem, "");
        const exact::Probed got = exact::pointInSolid(operand, p, tolerance);
        EXPECT_EQ(got.problem, "");
        EXPECT_EQ(got.where, exact::Where::Inside);
        EXPECT_GT(got.lines, 1);
    };
    // Only the first can be tried first: turn everything so that direction 0 meets the feature.
    const Vec3 d = directions[0];
    const Vec3 middle(3.0, -2.0, 7.0);
    // The box whose half-diagonal lies along d, axes along the world's.
    const Vec3 half(std::abs(d.x) * 5.0, std::abs(d.y) * 5.0, std::abs(d.z) * 5.0);
    expectCastAgain(*exact::makeBlock(middle - half, middle + half), middle, "a corner");
    // One axis square to d, the other two at 45 degrees to it: d meets the middle of an upright
    // edge of a square block.
    const geo::Frame turned = geo::Frame::fromAxis(middle, d.cross(Vec3(0, 0, 1)), d);
    const double c = std::sqrt(0.5);
    const Vec3 x = (turned.x - turned.y) * c;
    const Vec3 y = (turned.x + turned.y) * c;
    expectCastAgain(
        *exact::makeBox(geo::Frame{middle - (x + y) * 2.0 - turned.z * 3.0, x, y, turned.z}, 4.0,
                        4.0, 6.0),
        middle, "an edge's middle");
    // A cylinder's seam runs along its frame's x: from the middle of its axis, d meets it.
    expectCastAgain(
        *exact::makeCylinder(geo::Frame{middle - turned.z * 3.0, turned.x, turned.y, turned.z}, 2.0,
                             6.0),
        middle, "a seam");
    // Its rim, at 45 degrees off the axis, away from the seam.
    const geo::Frame leaning = geo::Frame::fromAxis(middle, turned.x + turned.z, turned.y);
    expectCastAgain(
        *exact::makeCylinder(geo::Frame{middle - leaning.z * 2.0, leaning.x, leaning.y, leaning.z},
                             2.0, 4.0),
        middle, "a rim");
    expectCastAgain(*exact::makeSphere(geo::Frame::fromAxis(middle, d), 4.0), middle, "a pole");
    // A ball's equator is no edge: the first line does.
    const auto ball = exact::makeSphere(geo::Frame::fromAxis(middle, turned.z, -turned.x), 4.0);
    const ModelTolerance tolerance = toleranceOf(*ball);
    EXPECT_EQ(exact::pointInSolid(exact::prepare(*ball, tolerance), middle, tolerance).lines, 1);
}

TEST(ExactBooleanProbe, BoundsHoldTheBulge) {
    const auto upright = exact::makeCylinder(geo::Frame{}, 5.0, 10.0);
    expectBox(exact::boundsOf(*upright), {-5, -5, 0}, {5, 5, 10}, 1e-9);

    std::mt19937 rng(41);
    for (int i = 0; i < 50; ++i) {
        const geo::Frame f = randomFrame(rng, 30.0);
        const Vec3 middle = f.origin + f.z * 5.0;
        const Vec3 reach = cylinderReach(f.z, 5.0, 10.0);
        expectBox(exact::boundsOf(*exact::makeCylinder(f, 5.0, 10.0)), middle - reach,
                  middle + reach, 1e-9);
        const Vec3 ball(4.0, 4.0, 4.0);
        expectBox(exact::boundsOf(*exact::makeSphere(f, 4.0)), f.origin - ball, f.origin + ball,
                  1e-9);
        // A torus reaches as a circle of its major radius does, and its tube beyond that.
        const Vec3 tube(1.5, 1.5, 1.5);
        const Vec3 ring = cylinderReach(f.z, 6.0, 0.0) + tube;
        expectBox(exact::boundsOf(*exact::makeTorus(f, 6.0, 1.5)), f.origin - ring, f.origin + ring,
                  1e-9);
    }
    // A torus whose axis is an axis: the highest points are a whole circle.
    expectBox(exact::boundsOf(*exact::makeTorus(geo::Frame{}, 6.0, 1.5)), {-7.5, -7.5, -1.5},
              {7.5, 7.5, 1.5}, 1e-9);
    // A quarter of a ball reaches only as far as it goes.
    expectBox(exact::boundsOf(*exact::makeSphereSector(geo::Frame{}, 4.0, 0.5 * kPi)), {0, 0, -4},
              {4, 4, 4}, 1e-9);

    for (const double size : {1e-3, 10.0, 1e5}) {
        for (const Shape& shape : primitives(rng, size)) {
            SCOPED_TRACE(shape.name);
            const exact::Operand operand = exact::prepare(*shape.solid, toleranceOf(*shape.solid));
            ASSERT_EQ(operand.problem, "");
            // Beyond the box only by the rounding of a point's own place.
            const BoundingBox whole = exact::grown(exact::boundsOf(*shape.solid), 1e-14 * size);
            int inFaces = 0;
            for (int i = 0; i < 10000; ++i) {
                const exact::FaceDomain& face = operand.faces[rng() % operand.faces.size()];
                const Vec2 uv(uniform(rng, face.box.u.min, face.box.u.max),
                              uniform(rng, face.box.v.min, face.box.v.max));
                if (exact::pointInFace(face, uv, 0.0) == exact::Where::Outside) continue;
                ++inFaces;
                const Vec3 p = face.face->exactSurface->evaluate(uv.x, uv.y);
                EXPECT_TRUE(whole.contains(p));
                EXPECT_TRUE(exact::grown(face.bounds, 1e-14 * size).contains(p));
            }
            EXPECT_GT(inFaces, 5000);
        }
    }
}

// What has no exact form, or one the Boolean cannot cut, is refused by name.
TEST(ExactBooleanProbe, WhatCannotBeCutIsSaid) {
    const auto problem = [](const topo::Solid& solid) {
        return exact::prepare(solid, ModelTolerance::forExtent(10.0)).problem;
    };
    EXPECT_NE(problem(*hz::model::PrimitiveFactory::makeBox(1, 2, 3)).find("no exact surface"),
              std::string::npos);

    auto box = exact::makeBox(geo::Frame{}, 1, 2, 3);
    box->faces()[2].outerLoop->halfEdge->pcurve = nullptr;
    EXPECT_NE(problem(*box), "");
    box = exact::makeBox(geo::Frame{}, 1, 2, 3);
    box->edges()[4].exactCurve = nullptr;
    EXPECT_NE(problem(*box), "");

    // A ring whose tube clears its axis by a nanometre, all round: what is beside the axis on the
    // one side is within the tolerance of what is on the other.
    auto torus = exact::makeTorus(geo::Frame{}, 4.0, 1.0);
    torus->faces().front().exactSurface =
        std::make_shared<geo::Torus>(geo::Frame{}, 1.0 + 1e-9, 1.0);
    EXPECT_NE(problem(*torus).find("too narrow"), std::string::npos) << problem(*torus);
    // One that touches it is pinched to a point there, which no solid is yet.
    EXPECT_NE(problem(*exact::makeTorus(geo::Frame{}, 1.0, 1.0)).find("do not close up"),
              std::string::npos);

    box = exact::makeBox(geo::Frame{}, 1, 2, 3);
    box->vertices().front().point.x = std::nan("");
    EXPECT_NE(problem(*box), "");
    EXPECT_NE(problem(topo::Solid{}), "");
}

TEST(ExactBooleanProbe, ACourseIsBoxedAsCloselyAlongEachAxis) {
    // An angle along u and a length along v: what is little of the one is many times the other.
    const std::vector<double> knots = {0, 0, 0, 0, 0.5, 1, 1, 1, 1};
    const std::vector<double> weights(5, 1.0);
    for (const double height : {1.0, 1e3, 1e6}) {
        SCOPED_TRACE(height);
        const std::vector<Vec2> control = {{1.0, 0.0},
                                           {3.0, 0.4 * height},
                                           {-1.0, 0.2 * height},
                                           {2.0, 0.9 * height},
                                           {1.5, height}};
        const geo::Nurbs2D course(control, weights, knots, 3);
        for (const double slack : {exact::UvPiece::kRoughly, exact::UvPiece::kClosely}) {
            exact::ParameterBox box;
            box.add(course.evaluate(0.1));
            box.add(course.evaluate(0.7));
            exact::ParameterBox seen = box;
            exact::addStretch(box, course, 0.1, 0.7, {}, slack);
            for (int i = 0; i <= 10000; ++i) seen.add(course.evaluate(0.1 + 0.6 * i / 10000.0));
            EXPECT_LE(box.min.x, seen.min.x);
            EXPECT_LE(box.min.y, seen.min.y);
            EXPECT_GE(box.max.x, seen.max.x);
            EXPECT_GE(box.max.y, seen.max.y);
            // Once for how far its control points may stand out of it, and once to be sure; and
            // what the places looked at may miss.
            const double most = 2.0 * slack + 1e-7;
            EXPECT_LE(seen.min.x - box.min.x, most * 4.0);
            EXPECT_LE(box.max.x - seen.max.x, most * 4.0);
            EXPECT_LE(seen.min.y - box.min.y, most * height);
            EXPECT_LE(box.max.y - seen.max.y, most * height);
        }
    }
}
