// The exact Boolean's third step (stage 5, Task 3): the curves in which the faces of two solids
// cross, cut at the shared vertices.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "exactboolean/Imprint.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactboolean/Section.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
using hz::geo::CurveKind;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;

double lengthOf(const exact::Section& s) {
    double length = 0.0;
    constexpr int kChords = 256;
    const auto at = [&](int k) { return s.curve->evaluate(s.t0 + (s.t1 - s.t0) * k / kChords); };
    for (int i = 0; i < kChords; ++i) length += (at(i + 1) - at(i)).length();
    return length;
}

/// What holds of all sections: each ends at its vertices, runs inside both of its faces and within
/// its tolerance of them, and its courses follow it.
void expectSound(const Sectioned& got) {
    ASSERT_EQ(got.sections.problem, "");
    // No stretch of a curve is there twice.
    for (std::size_t i = 0; i < got.sections.all.size(); ++i) {
        for (std::size_t k = 0; k < i; ++k) {
            const exact::Section& s = got.sections.all[i];
            const exact::Section& o = got.sections.all[k];
            if (s.faceA != o.faceA || s.faceB != o.faceB) continue;
            // At two places: two curves may touch at one.
            double off = 0.0;
            for (const double part : {0.4, 0.5}) {
                const Vec3 p = s.curve->evaluate(s.t0 + part * (s.t1 - s.t0));
                off = std::max(off, exact::nearestOn(*o.curve, o.t0, o.t1, p).distance);
            }
            EXPECT_GT(off, exact::reachOf(got.tolerance, s.tolerance, o.tolerance))
                << "sections " << k << " and " << i;
        }
    }
    for (const exact::Section& s : got.sections.all) {
        ASSERT_LT(s.t0, s.t1);
        ASSERT_GE(s.start, 0);
        ASSERT_GE(s.end, 0);
        const double reach = exact::reachOf(got.tolerance, s.tolerance) * (1.0 + 1e-9);
        for (const auto& [v, t] : {std::pair{s.start, s.t0}, std::pair{s.end, s.t1}}) {
            EXPECT_LE((got.vertex(v).point - s.curve->evaluate(t)).length(),
                      exact::reachOf(got.tolerance, s.tolerance, got.vertex(v).tolerance));
        }
        for (const int side : {exact::kFirst, exact::kSecond}) {
            const std::size_t f = side == exact::kFirst ? s.faceA : s.faceB;
            const exact::FaceDomain& face = got.solid(side).faces[f];
            const hz::geo::Surface& surface = *face.face->exactSurface;
            const hz::geo::Pcurve& course = side == exact::kFirst ? s.onA : s.onB;
            for (const double part : {0.0, 0.13, 0.37, 0.5, 0.81, 1.0}) {
                const Vec3 p = s.curve->evaluate(s.t0 + part * (s.t1 - s.t0));
                const Vec2 uv = surface.invert(p);
                EXPECT_LE((surface.evaluate(uv.x, uv.y) - p).length(), reach);
                EXPECT_NE(exact::pointInFace(face, uv, reach), exact::Where::Outside);
                const Vec2 on =
                    course.curve->evaluate(course.start + part * (course.end - course.start));
                const exact::Nearest near =
                    exact::nearestOn(*s.curve, s.t0, s.t1, surface.evaluate(on.x, on.y));
                EXPECT_LE(near.distance, reach);
            }
            for (const int v : {s.start, s.end}) {
                const auto& on = got.imprint.onEdgesOf[static_cast<std::size_t>(side)][f];
                const auto& in = got.imprint.insideOf[static_cast<std::size_t>(side)][f];
                EXPECT_TRUE(std::binary_search(on.begin(), on.end(), v) ||
                            std::binary_search(in.begin(), in.end(), v));
            }
        }
    }
}

/// That nothing the two make is so short that its ends could not be told apart. (For solids that
/// are not a few tolerances off one another to begin with.)
void expectNothingShort(const Sectioned& got) {
    const double least = 10.0 * got.tolerance.linear;
    for (const exact::EdgePiece& p : got.imprint.pieces) {
        if (p.start == p.end) continue;
        EXPECT_GT((got.vertex(p.start).point - got.vertex(p.end).point).length(), least);
    }
    for (const exact::Section& s : got.sections.all) {
        if (s.start == s.end) {
            EXPECT_GT(lengthOf(s), least);
        } else {
            EXPECT_GT((got.vertex(s.start).point - got.vertex(s.end).point).length(), least);
        }
    }
}

/// How far @p p is from the nearest section or edge piece.
double toAnyEdge(const Sectioned& got, const Vec3& p) {
    double least = std::numeric_limits<double>::infinity();
    for (const exact::Section& s : got.sections.all) {
        // A stretch that runs past the end of a closed curve's range is looked at as two.
        const double end = s.curve->periodic() ? std::min(s.t1, s.curve->range().max) : s.t1;
        least = std::min(least, exact::nearestOn(*s.curve, s.t0, s.t1, p).distance);
        if (end < s.t1) {
            const double period = s.curve->range().max - s.curve->range().min;
            least = std::min(
                least, exact::nearestOn(*s.curve, s.curve->range().min, s.t1 - period, p).distance);
        }
    }
    for (const exact::EdgePiece& e : got.imprint.pieces) {
        least = std::min(least, exact::nearestOn(*e.curve, e.t0, e.t1, p).distance);
    }
    return least;
}

/// That no crossing was missed: on the way from one place on a face to another, straight in the
/// face's (u, v), the skin does not pass from inside the other solid to outside it but at a section
/// or an edge. Counts in @p crossings the ways that did.
void expectComplete(const Sectioned& got, std::mt19937& rng, int ways, int& crossings) {
    constexpr int kSteps = 24;
    for (const int side : {exact::kFirst, exact::kSecond}) {
        const exact::Operand& own = got.solid(side);
        const exact::Operand& other = got.solid(1 - side);
        for (const exact::FaceDomain& face : own.faces) {
            const hz::geo::Surface& surface = *face.face->exactSurface;
            const auto anywhere = [&] {
                const double u = uniform(rng, face.box.u.min, face.box.u.max);
                return Vec2(u, uniform(rng, face.box.v.min, face.box.v.max));
            };
            for (int way = 0; way < ways; ++way) {
                const Vec2 from = anywhere();
                const Vec2 to = anywhere();
                const auto at = [&](double part) {
                    const Vec2 uv = from + (to - from) * part;
                    return surface.evaluate(uv.x, uv.y);
                };
                bool within = true;
                for (int i = 0; i <= kSteps && within; ++i) {
                    within = exact::pointInFace(face, from + (to - from) * (i / double{kSteps}),
                                                got.tolerance.linear) == exact::Where::Inside;
                }
                if (!within) continue;
                const auto where = [&](double part) {
                    return exact::pointInSolid(other, at(part), got.tolerance).where;
                };
                const exact::Where start = where(0.0);
                const exact::Where end = where(1.0);
                if (start == end || start == exact::Where::On || end == exact::Where::On) continue;
                ++crossings;
                // The last place on the start's side, and the first on the other: between them the
                // way is on the other's skin.
                double lo = 0.0;
                double hi = 1.0;
                for (int i = 0; i < 60; ++i) {
                    const double mid = 0.5 * (lo + hi);
                    (where(mid) == start ? lo : hi) = mid;
                }
                double beyond = 1.0;
                double skin = hi;
                for (int i = 0; i < 60; ++i) {
                    const double mid = 0.5 * (skin + beyond);
                    (where(mid) == exact::Where::On ? skin : beyond) = mid;
                }
                double least = std::numeric_limits<double>::infinity();
                for (int i = 0; i <= 40; ++i) {
                    least = std::min(least, toAnyEdge(got, at(lo + (beyond - lo) * i / 40.0)));
                }
                EXPECT_LE(least, 2.0 * got.tolerance.linear)
                    << "on " << exact::nameOf(*face.face) << " of solid " << side << " near "
                    << exact::placeOf(at(0.5 * (lo + beyond)));
            }
        }
    }
}

}  // namespace

TEST(ExactBooleanSection, APinThroughAPlate) {
    const Sectioned got(block({0, 0, 0}, {20, 20, 10}), pin({10, 10, -5}, 4, 20));
    expectSound(got);
    ASSERT_EQ(got.sections.all.size(), 2u);
    for (const exact::Section& s : got.sections.all) {
        ASSERT_EQ(s.curve->kind(), CurveKind::Circle);
        EXPECT_NEAR(static_cast<const hz::geo::CircleCurve&>(*s.curve).radius(), 4.0, 1e-12);
        EXPECT_NEAR(s.t1 - s.t0, 2.0 * kPi, 1e-12);
        EXPECT_EQ(s.start, s.end);
        // Where the pin's seam goes through the plate.
        const Vec3 p = got.vertex(s.start).point;
        EXPECT_NEAR(p.x, 14.0, 1e-12);
        EXPECT_NEAR(p.y, 10.0, 1e-12);
        EXPECT_EQ(got.nameA(s), p.z < 5 ? "box/bottom" : "box/top");
    }
    EXPECT_NE(got.nameA(got.sections.all[0]), got.nameA(got.sections.all[1]));
}

TEST(ExactBooleanSection, APinThroughAPlatesEdge) {
    // The pin's axis is on the plate's side y = 0: half of each circle is in the plate's face.
    const Sectioned got(block({0, 0, 0}, {20, 20, 10}), pin({10, 0, -5}, 4, 20, {0, 1, 0}));
    const std::size_t vertices = got.imprint.vertices.size();
    expectSound(got);
    int arcs = 0;
    int lines = 0;
    for (const exact::Section& s : got.sections.all) {
        if (s.curve->kind() == CurveKind::Line) {
            // Up the plate's side, where the pin goes in: 10 long.
            ++lines;
            EXPECT_NEAR(lengthOf(s), 10.0, 1e-9);
            continue;
        }
        ASSERT_EQ(s.curve->kind(), CurveKind::Circle);
        ++arcs;
        EXPECT_NEAR(static_cast<const hz::geo::CircleCurve&>(*s.curve).radius(), 4.0, 1e-12);
        // From the vertex on the plate's edge, or where the seam cuts it, to the next one.
        for (const int v : {s.start, s.end}) {
            const Vec3 p = got.vertex(v).point;
            const bool onEdge = std::abs(p.y) < 1e-12 && std::abs(std::abs(p.x - 10) - 4) < 1e-12;
            const bool onSeam = std::abs(p.y - 4) < 1e-12 && std::abs(p.x - 10) < 1e-12;
            EXPECT_TRUE(onEdge || onSeam) << p.x << " " << p.y;
        }
    }
    EXPECT_EQ(lines, 2);
    EXPECT_EQ(arcs, 4) << "two quarters on each of the plate's faces, cut where the seam is";
    // The sections used what the imprint had found: the plate's 8 corners, the pin's 2, and the 6
    // places its circles meet the plate's edges and its seam.
    EXPECT_EQ(vertices, 16u);
}

TEST(ExactBooleanSection, EqualRodsCrossing) {
    // Steinmetz: two equal rods that cross square, in two ellipses that meet twice.
    const Sectioned got(rod({0, 0, -10}, {0, 0, 10}, 3, {1, 1, 0}),
                        rod({-10, 0, 0}, {10, 0, 0}, 3, {0, 1, 1}));
    expectSound(got);
    std::vector<int> ends;
    double length = 0.0;
    for (const exact::Section& s : got.sections.all) {
        ends.push_back(s.start);
        ends.push_back(s.end);
        length += lengthOf(s);
    }
    std::vector<int> meetings;
    for (const Vec3& p : {Vec3(0, 3, 0), Vec3(0, -3, 0)}) {
        int found = -1;
        for (std::size_t v = 0; v < got.imprint.vertices.size(); ++v) {
            if ((got.imprint.vertices[v].point - p).length() < got.tolerance.linear) {
                EXPECT_EQ(found, -1);
                found = static_cast<int>(v);
            }
        }
        ASSERT_GE(found, 0);
        EXPECT_EQ(std::count(ends.begin(), ends.end(), found), 4) << "at y = " << p.y;
        meetings.push_back(found);
    }
    // Two ellipses of semi-axes 3 and 3 sqrt(2).
    EXPECT_NEAR(length, 2.0 * 22.9183, 2e-2);
}

TEST(ExactBooleanSection, ABranchAcrossASeamIsOneSection) {
    // A thin rod through the side of a thick one, over the thick one's seam at x > 0 and away from
    // it at x < 0. The rod's own seam is on top.
    const Sectioned got(pin({0, 0, -10}, 5, 20), rod({-10, 0, 0}, {10, 0, 0}, 3, {0, 0, 1}));
    expectSound(got);
    // At x > 0 the seam cuts the loop at z = 3 and z = -3, and the rod's seam at z = 3 again.
    int right = 0;
    int left = 0;
    for (const exact::Section& s : got.sections.all) {
        const Vec3 middle = s.curve->evaluate(0.5 * (s.t0 + s.t1));
        (middle.x > 0 ? right : left) += 1;
    }
    EXPECT_EQ(right, 2);
    // One loop, cut at the rod's seam, and once more only if the curve begins elsewhere.
    EXPECT_GE(left, 1);
    EXPECT_LE(left, 2);
}

TEST(ExactBooleanSection, ACircleThroughABallsPoleIsOneSection) {
    // Two balls cross in a circle through the small one's pole, which is a vertex: the circle is
    // cut there, once, wherever on it its own parameter starts.
    const auto ball = [](const Vec3& centre, const Vec3& axis, const Vec3& seam, double radius) {
        return hz::model::exact::makeSphere(hz::geo::Frame::fromAxis(centre, axis, seam), radius);
    };
    for (const Vec3& seam : {Vec3{0, -1, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{0, 0.6, -0.8}}) {
        const Sectioned got(ball({0, 2, 2}, {0, 0, -1}, {-1, 0, 0}, 3),
                            ball({3, 1, 4}, {-1, 0, 0}, seam, 1));
        expectSound(got);
        // The pole, and where a seam crosses the circle elsewhere.
        const Vec3 pole{2, 1, 4};
        int ends = 0;
        double length = 0.0;
        for (const exact::Section& s : got.sections.all) {
            length += lengthOf(s);
            for (const int v : {s.start, s.end}) {
                if (v < 0) continue;
                const Vec3& at = got.imprint.vertices[static_cast<std::size_t>(v)].point;
                ends += (at - pole).length() <= 1e-6 ? 1 : 0;
            }
        }
        EXPECT_EQ(ends, 2);
        EXPECT_NEAR(length, 2.0 * kPi * std::sqrt(9.0 - 121.0 / 14.0), 1e-3);
    }
}

TEST(ExactBooleanSection, ATouchMakesNoSection) {
    {
        SCOPED_TRACE("a bore tangent to a plate's side");
        const Sectioned got(block({0, 0, 0}, {20, 20, 10}), pin({10, 4, -5}, 4, 20));
        expectSound(got);
        // Its two circles, each cut where it touches the plate's edge, and nothing up the side.
        double length = 0.0;
        for (const exact::Section& s : got.sections.all) {
            EXPECT_EQ(s.curve->kind(), CurveKind::Circle);
            length += lengthOf(s);
        }
        EXPECT_NEAR(length, 2.0 * 8.0 * kPi, 1e-2);
    }
    {
        SCOPED_TRACE("a ball resting on a plate");
        const Sectioned got(block({0, 0, 0}, {20, 20, 10}),
                            exact::makeSphere(frameAt({10, 10, 14}), 4));
        expectSound(got);
        EXPECT_TRUE(got.sections.all.empty());
    }
    {
        SCOPED_TRACE("two cylinders side by side");
        const Sectioned got(pin({0, 0, 0}, 5, 10), pin({8, 0, 2}, 3, 5));
        expectSound(got);
        EXPECT_TRUE(got.sections.all.empty());
    }
}

TEST(ExactBooleanSection, AlongAnEdgeNothingIsNew) {
    // The second's side x = 10 passes exactly through the first's upright edge at (10, 10), at 45
    // degrees to the first's sides.
    const Sectioned got(block({0, 0, 0}, {10, 10, 10}),
                        prism({{5, 15}, {15, 5}, {20, 10}, {10, 20}}, -5, 20));
    expectSound(got);
    EXPECT_TRUE(got.sections.all.empty());
    // One that goes through two of the first's upright edges, corner to corner: its top and bottom
    // are cut from one of those edges to the other, and nothing runs along them.
    const Sectioned half(block({0, 0, 0}, {10, 10, 10}),
                         prism({{-5, 15}, {15, -5}, {25, 5}, {5, 25}}, -5, 20));
    expectSound(half);
    ASSERT_EQ(half.sections.all.size(), 2u);
    for (const exact::Section& s : half.sections.all) {
        EXPECT_NEAR(lengthOf(s), std::sqrt(200.0), 1e-9);
        EXPECT_LT(half.vertex(s.start).tolerance, 1e-9);
    }
}

// Where the curve in which two faces cross touches an edge, it is found to come to the edge a
// little way from where the edge itself met the face. The two are one meeting, or the edge between
// them runs along the face.
TEST(ExactBooleanSection, ACurveThatTouchesAnEdgeEndsOnIt) {
    const auto framed = [](const Vec3& origin, const Vec3& x, const Vec3& z) {
        return hz::geo::Frame::fromAxis(origin, z, x);
    };
    {
        SCOPED_TRACE("a ball whose seam touches a cone where the curve touches the seam");
        const Sectioned got(exact::makeSphere(framed({0, 2, 1}, {0, 0, 1}, {0, -1, 0}), 1),
                            exact::makeCone(framed({2, 2, 0}, {1, 0, 0}, {0, 0, 1}), 4, 0, 4));
        expectSound(got);
        // One curve round the ball, from the place on the seam and back to it, and cut once more
        // only if the library's curve begins elsewhere.
        const std::vector<exact::Section>& all = got.sections.all;
        ASSERT_GE(all.size(), 1u);
        ASSERT_LE(all.size(), 2u);
        EXPECT_EQ(all.front().start, all.back().end);
        EXPECT_EQ(all.front().end, all.back().start);
        EXPECT_EQ(got.imprint.vertices.size(), 4u + all.size())
            << "the ball's poles, the cone's two, and where it is cut";
        expectNothingShort(got);
    }
    {
        SCOPED_TRACE("two rings whose seams cross where one's side is level with the other's tube");
        const Sectioned got(exact::makeTorus(framed({3, 4, 0}, {0, 0, 1}, {0, 1, 0}), 4, 3),
                            exact::makeTorus(framed({0, 0, 1}, {1, 0, 0}, {0, 0, 1}), 3, 2));
        expectSound(got);
        expectNothingShort(got);
    }
    {
        SCOPED_TRACE("a rod and a ball whose seams touch, at the rod's end");
        const Sectioned got(rod({2, 0, 1}, {4, 0, 1}, 2, {0, 1, 0}),
                            exact::makeSphere(framed({4, 2, 2}, {0, 0, -1}, {1, 0, 0}), 1));
        expectSound(got);
        // Up the ball's side from the seams to the rod's end, and half round the end.
        EXPECT_EQ(got.sections.all.size(), 2u);
    }
    {
        SCOPED_TRACE("a pin whose top touches a ring where its seam does");
        const Sectioned got(pin({0, 1, 1}, 1, 3, {0, -1, 0}),
                            exact::makeTorus(framed({3, 2, 4}, {0, 0, -1}, {0, 1, 0}), 3, 2));
        expectSound(got);
    }
}

// A vertex a little over a tolerance from where four curves end, and nearer than that to one of
// them, is where all four end; none has a stub left between the two places.
TEST(ExactBooleanSection, CurvesEndAtAVertexBesideTheirEnd) {
    const SolidPtr a = rod({0, 0, -10}, {0, 0, 10}, 3, {1, 1, 0});
    const SolidPtr b = rod({-10, 0, 0}, {10, 0, 0}, 3, {0, 1, 1});
    const ModelTolerance tolerance = toleranceOf(*a, *b);
    const exact::Operand first = exact::prepare(*a, tolerance);
    const exact::Operand second = exact::prepare(*b, tolerance);
    const double along = 0.9 * tolerance.linear / std::sqrt(2.0);
    // Beside each of the four in turn: whichever is looked at first.
    for (const auto& [x, z] : {std::pair{1, 1}, {1, -1}, {-1, 1}, {-1, -1}}) {
        SCOPED_TRACE("toward " + std::to_string(x) + ", " + std::to_string(z));
        const Vec3 beside(x * along, 3.0 + 0.8 * tolerance.linear, z * along);
        exact::Imprint imprint = exact::imprint(first, second, tolerance, {beside});
        ASSERT_EQ(imprint.problem, "");
        const exact::Sections got = exact::sections(first, second, imprint, tolerance);
        ASSERT_EQ(got.problem, "");
        int ends = 0;
        for (const exact::Section& s : got.all) {
            EXPECT_GT(lengthOf(s), 1.0);
            for (const int v : {s.start, s.end}) {
                const exact::SharedVertex& vertex = imprint.vertices[static_cast<std::size_t>(v)];
                if ((vertex.point - beside).length() > 100.0 * tolerance.linear) continue;
                ++ends;
                EXPECT_EQ((vertex.point - beside).length(), 0.0);
                EXPECT_GT(vertex.tolerance, tolerance.linear);
            }
        }
        EXPECT_EQ(ends, 4);
    }
}

// Two seams that keep together from where the curve comes to them to where they touch are one edge
// there, and an edge that keeps to a face lies along it.
TEST(ExactBooleanSection, AnEdgeCutWhereACurveComesToItKeepsToWhatItTouches) {
    const SolidPtr a = rod({2, 0, 1}, {4, 0, 1}, 2, {0, 1, 0});
    const SolidPtr b =
        exact::makeSphere(hz::geo::Frame::fromAxis({4, 2, 2}, {1, 0, 0}, {0, 0, -1}), 1);
    const ModelTolerance tolerance = toleranceOf(*a, *b);
    const exact::Operand first = exact::prepare(*a, tolerance);
    const exact::Operand second = exact::prepare(*b, tolerance);
    // The two seams touch at (4, 2, 1), at the rod's end; 200 tolerances along they are a hundredth
    // of one apart.
    const Vec3 place(4.0 - 200.0 * tolerance.linear, 2.0, 1.0);
    const auto shared = [&](const exact::Imprint& imprint) {
        return std::count_if(
            imprint.pieces.begin(), imprint.pieces.end(),
            [](const exact::EdgePiece& p) { return !p.of[0].empty() && !p.of[1].empty(); });
    };
    const exact::Imprint alone = exact::imprint(first, second, tolerance);
    const exact::Imprint told = exact::imprint(first, second, tolerance, {place});
    ASSERT_EQ(alone.problem, "");
    ASSERT_EQ(told.problem, "");
    EXPECT_EQ(shared(alone), 0);
    EXPECT_EQ(shared(told), 1);
    EXPECT_EQ(told.vertices.size(), alone.vertices.size() + 1);

    // The ball's seam turned away: the rod's touches its bare side.
    const SolidPtr c =
        exact::makeSphere(hz::geo::Frame::fromAxis({4, 2, 2}, {1, 0, 0}, {0, 0, 1}), 1);
    const exact::Operand bare = exact::prepare(*c, tolerance);
    const exact::Imprint along = exact::imprint(first, bare, tolerance, {place});
    ASSERT_EQ(along.problem, "");
    EXPECT_EQ(shared(along), 0);
    EXPECT_EQ(std::count_if(along.pieces.begin(), along.pieces.end(),
                            [](const exact::EdgePiece& p) { return !p.lyingOn.empty(); }),
              1);
}

namespace {

/// @p imprint without vertex @p lost on any face.
exact::Imprint without(exact::Imprint imprint, int lost) {
    for (auto* lists : {&imprint.onEdgesOf, &imprint.insideOf}) {
        for (auto& faces : *lists) {
            for (std::vector<int>& of : faces) {
                of.erase(std::remove(of.begin(), of.end(), lost), of.end());
            }
        }
    }
    return imprint;
}

}  // namespace

// A place on an edge that the edges did not give is asked for, and the edge cut there.
TEST(ExactBooleanSection, APlaceTheEdgesMissedIsFound) {
    const SolidPtr a = block({0, 0, 0}, {10, 10, 10});
    const SolidPtr b = block({5, 5, 5}, {15, 15, 15});
    const ModelTolerance tolerance = toleranceOf(*a, *b);
    const exact::Operand first = exact::prepare(*a, tolerance);
    const exact::Operand second = exact::prepare(*b, tolerance);
    const exact::Imprint whole = exact::imprint(first, second, tolerance);
    ASSERT_EQ(whole.problem, "");
    ASSERT_EQ(whole.vertices.size(), 22u);
    for (int lost = 16; lost < 22; ++lost) {
        exact::Imprint less = without(whole, lost);
        const exact::Sections got = exact::sections(first, second, less, tolerance);
        EXPECT_EQ(got.problem, "");
        EXPECT_EQ(got.all.size(), 6u);
        EXPECT_EQ(less.vertices.size(), 22u);
        EXPECT_EQ(less.pieces.size(), whole.pieces.size());
    }
}

// What cannot be put right that way is refused, with the faces and the place named.
TEST(ExactBooleanSection, ALostBranchIsSaid) {
    const auto expectSaid = [](const std::string& problem, const std::string& what) {
        EXPECT_NE(problem.find("face box/"), std::string::npos) << problem;
        EXPECT_NE(problem.find("near ("), std::string::npos) << problem;
        EXPECT_NE(problem.find(what), std::string::npos) << problem;
    };
    {
        SCOPED_TRACE("a face looked for over half its width: the curve stops inside it");
        const SolidPtr a = block({0, 0, 0}, {10, 10, 10});
        const SolidPtr b = block({5, 5, 5}, {15, 15, 15});
        const ModelTolerance tolerance = toleranceOf(*a, *b);
        exact::Operand first = exact::prepare(*a, tolerance);
        const exact::Operand second = exact::prepare(*b, tolerance);
        exact::Imprint imprint = exact::imprint(first, second, tolerance);
        for (exact::FaceDomain& face : first.faces) {
            if (exact::nameOf(*face.face) != "box/top") continue;
            face.box.u.max -= 0.25 * (face.box.u.max - face.box.u.min);
            face.box.u.min += 0.25 * (face.box.u.max - face.box.u.min);
        }
        expectSaid(exact::sections(first, second, imprint, tolerance).problem, "ends inside both");
    }
    {
        SCOPED_TRACE("a slanted border crossed where no vertex is");
        const SolidPtr a = block({0, 0, 0}, {10, 10, 10});
        const SolidPtr b = prism({{2, -5}, {8, -5}, {5, 5}}, 5, 20);
        const ModelTolerance tolerance = toleranceOf(*a, *b);
        const exact::Operand first = exact::prepare(*a, tolerance);
        const exact::Operand second = exact::prepare(*b, tolerance);
        const exact::Imprint whole = exact::imprint(first, second, tolerance);
        int slanted = 0;
        for (std::size_t v = 0; v < whole.vertices.size(); ++v) {
            // Where the prism's foot goes into the block's front.
            const Vec3 p = whole.vertices[v].point;
            if (std::abs(p.y) > 1e-9 || std::abs(p.z - 5) > 1e-9) continue;
            ++slanted;
            exact::Imprint less = without(whole, static_cast<int>(v));
            expectSaid(exact::sections(first, second, less, tolerance).problem,
                       "leaves one of them at no place that was found");
        }
        EXPECT_EQ(slanted, 2);
    }
}

TEST(ExactBooleanSection, EveryCrossingHasASection) {
    std::mt19937 rng(20261226);
    int crossings = 0;
    for (int i = 0; i < 1000; ++i) {
        const auto ka = static_cast<unsigned>(rng() % 7);
        const auto kb = static_cast<unsigned>(rng() % 7);
        SCOPED_TRACE("pair " + std::to_string(i) + ": " + primitiveName(ka) + " and " +
                     primitiveName(kb));
        SolidPtr a = randomPrimitive(rng, ka, 10.0, 2.0);
        SolidPtr b = randomPrimitive(rng, kb, 10.0, 4.0);
        const Sectioned got(std::move(a), std::move(b));
        expectSound(got);
        if (got.sections.problem.empty()) expectComplete(got, rng, 3, crossings);
        if (HasFailure()) return;
    }
    EXPECT_GT(crossings, 1000);
}

namespace {

/// Pairs on a grid, @p round of whose two solids are cones, balls and rings: they touch, share
/// borders and meet corner to corner more often than not.
void expectGridPairs(unsigned seed, int pairs, int round, double unit, double most) {
    std::mt19937 rng(seed);
    int crossings = 0;
    int refused = 0;
    for (int i = 0; i < pairs; ++i) {
        SCOPED_TRACE("unit " + std::to_string(unit) + ", pair " + std::to_string(i));
        const hz::geo::Frame f = unit == 1.0 ? hz::geo::Frame{} : randomFrame(rng, 3.0 * unit);
        SolidPtr a = round == 2 ? gridRound(rng, f, unit) : gridSolid(rng, f, unit);
        SolidPtr b = round > 0 ? gridRound(rng, f, unit) : gridSolid(rng, f, unit);
        const Sectioned got(std::move(a), std::move(b));
        // What the intersection library refuses is refused, by name.
        if (got.sections.problem.find("meet could not be found") != std::string::npos) {
            ++refused;
            continue;
        }
        expectSound(got);
        expectNothingShort(got);
        if (got.sections.problem.empty()) expectComplete(got, rng, 3, crossings);
        if (testing::Test::HasFailure()) return;
    }
    EXPECT_GT(crossings, pairs / 4);
    EXPECT_LE(refused, static_cast<int>(most * pairs));
}

}  // namespace

TEST(ExactBooleanSection, PlainSolidsOnAGrid) {
    expectGridPairs(20261227, 1500, 0, 1.0, 0.001);
    for (const double unit : {1e-3, 1e4}) expectGridPairs(20261228, 250, 0, unit, 0.0);
}

TEST(ExactBooleanSection, RoundSolidsOnAGrid) {
    expectGridPairs(20261229, 1000, 1, 1.0, 0.001);
    expectGridPairs(20261230, 500, 2, 1.0, 0.002);
    for (const double unit : {1e-3, 1e4}) expectGridPairs(20261231, 150, 1, unit, 0.0);
}

TEST(ExactBooleanSection, TheLastDigitDecidesNothing) {
    // Pairs whose curves graze an edge, at a seam or from outside: found or refused by rounding
    // alone (on one machine and not on another), before the intersection library told these places
    // apart by more than that.
    for (const auto& [round, seed] : {std::make_pair(1, 90U), std::make_pair(2, 99U),
                                      std::make_pair(2, 107U), std::make_pair(2, 128U)}) {
        std::mt19937 nudges(seed);
        for (int k = 0; k < 100; ++k) {
            SCOPED_TRACE("seed " + std::to_string(seed) + ", nudge " + std::to_string(k));
            std::mt19937 rng(seed);
            hz::geo::Frame f = randomFrame(rng, 5.0);
            if (k > 0) f = nudged(f, nudges);
            SolidPtr a = round == 2 ? gridRound(rng, f) : gridSolid(rng, f);
            SolidPtr b = gridRound(rng, f);
            const Sectioned got(std::move(a), std::move(b));
            ASSERT_EQ(got.sections.problem, "");
        }
    }
}
