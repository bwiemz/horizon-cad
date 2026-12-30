// A face's loops in (u, v), laid out in one piece: where a loop comes to a pole or an apex more
// than once, whichever windows its courses are written in.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"

namespace {

namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::math::Vec2;

constexpr double kTurn = 2.0 * std::numbers::pi;

/// A loop of straight courses, each written in the window @p shifts says.
struct Laid {
    std::vector<std::unique_ptr<topo::HalfEdge>> edges;
    std::vector<const topo::HalfEdge*> ring;

    void add(const Vec2& from, const Vec2& to, int window) {
        auto h = std::make_unique<topo::HalfEdge>();
        const Vec2 by{kTurn * window, 0.0};
        h->pcurve = std::make_shared<geo::Line2D>(from + by, to + by);
        h->pcurveStart = h->pcurve->tMin();
        h->pcurveEnd = h->pcurve->tMax();
        ring.push_back(h.get());
        edges.push_back(std::move(h));
    }
};

/// The span of @p loop along u.
double wide(const topo::LoopPolygon& loop) {
    double lo = loop.front().a.x;
    double hi = lo;
    for (const topo::LoopSegment& s : loop) {
        lo = std::min({lo, s.a.x, s.b.x});
        hi = std::max({hi, s.a.x, s.b.x});
    }
    return hi - lo;
}

// A cone's side seamed to its apex, with one or two holes that touch it there: its loop comes to
// the apex by the seam and by each hole, and which way round the apex it goes between them is only
// its face's sense's to say. The region is the same whatever windows the courses are written in,
// whichever of them comes first and whichever way round the loop runs.
TEST(LoopUnwrap, ALoopThatComesToAnApexMoreThanOnce) {
    const geo::Cone cone(geo::Frame{}, 1.0, std::atan(0.5));
    const std::optional<double> apex = topo::pointBeyond(cone, true, false, {0.0, 0.0}, 0.0);
    ASSERT_TRUE(apex.has_value());
    const double tip = apex.value_or(0.0);
    const double foot = 0.5 * tip;
    const std::vector<std::pair<double, double>> places = {{0.4, 1.5}, {2.0, 4.6}};
    for (const std::size_t holes : {1U, 2U}) {
        double area = kTurn * std::fabs(tip);
        std::vector<std::pair<Vec2, Vec2>> courses = {{{kTurn, 0.0}, {0.0, 0.0}},
                                                      {{0.0, 0.0}, {0.0, tip}}};
        for (std::size_t k = 0; k < holes; ++k) {
            const auto [from, to] = places[k];
            area -= (to - from) * std::fabs(tip - foot);
            courses.push_back({{from, tip}, {from, foot}});
            courses.push_back({{from, foot}, {to, foot}});
            courses.push_back({{to, foot}, {to, tip}});
        }
        courses.push_back({{kTurn, tip}, {kTurn, 0.0}});
        const auto windows = static_cast<int>(std::pow(3, holes + 1));
        for (int w = 0; w < windows; ++w) {
            for (std::size_t first = 0; first < courses.size(); ++first) {
                for (const bool backwards : {false, true}) {
                    SCOPED_TRACE(std::to_string(holes) + " holes, windows " + std::to_string(w) +
                                 ", from " + std::to_string(first) +
                                 (backwards ? ", backwards" : ""));
                    std::vector<std::pair<Vec2, Vec2>> walk = courses;
                    std::vector<int> window(walk.size(), w % 3 - 1);  // the rim's and the seams'
                    int rest = w / 3;
                    for (std::size_t k = 0; k < holes; ++k, rest /= 3) {
                        for (std::size_t i = 0; i < 3; ++i) window[2 + 3 * k + i] = rest % 3 - 1;
                    }
                    const auto by = static_cast<std::ptrdiff_t>(first);
                    std::rotate(walk.begin(), walk.begin() + by, walk.end());
                    std::rotate(window.begin(), window.begin() + by, window.end());
                    if (backwards) {
                        std::reverse(walk.begin(), walk.end());
                        std::reverse(window.begin(), window.end());
                        for (auto& [from, to] : walk) std::swap(from, to);
                    }
                    Laid loop;
                    for (std::size_t k = 0; k < walk.size(); ++k) {
                        loop.add(walk[k].first, walk[k].second, window[k]);
                    }
                    const std::vector<double> allowances(walk.size(), 1e-7);
                    topo::LoopPolygon chain;
                    ASSERT_TRUE(topo::unwrapLoop(loop.ring, topo::kLoopSamples, cone,
                                                 topo::uPeriod(cone), topo::vPeriod(cone),
                                                 allowances, chain,
                                                 backwards ? topo::LoopSense::Clockwise
                                                           : topo::LoopSense::CounterClockwise));
                    EXPECT_NEAR(topo::signedArea(chain), backwards ? -area : area, 1e-9);
                    EXPECT_NEAR(wide(chain), kTurn, 1e-9);
                    EXPECT_FALSE(topo::spansPastPeriod(chain, cone, 1e-7, topo::uPeriod(cone),
                                                       topo::vPeriod(cone)));
                }
            }
        }
    }
}

// A ball in one face: up a seam to the one pole and down it to the other. The seam's two sides are
// one edge, so the face goes all round either pole, though they are written at one longitude, or
// all but, or either of them at the far one.
TEST(LoopUnwrap, ASeamsTwoSidesAreATurnApart) {
    const geo::Sphere ball(geo::Frame{}, 1.0);
    const double pole = 0.5 * std::numbers::pi;
    for (const double off : {0.0, 1e-15, 1e-12, 1e-8, 1e-5}) {
        for (const double sign : {1.0, -1.0}) {
            for (const auto& [up, down] : {std::pair{0, 0}, std::pair{0, 1}, std::pair{1, 0}}) {
                for (const topo::LoopSense sense :
                     {topo::LoopSense::CounterClockwise, topo::LoopSense::Clockwise}) {
                    SCOPED_TRACE(std::to_string(sign * off) + ", " + std::to_string(up) + ", " +
                                 std::to_string(down));
                    topo::Edge seam;
                    Laid loop;
                    loop.add({0.0, -pole}, {0.0, pole}, up);
                    loop.add({sign * off, pole}, {sign * off, -pole}, down);
                    for (const auto& h : loop.edges) h->edge = &seam;
                    topo::LoopPolygon chain;
                    ASSERT_TRUE(topo::unwrapLoop(loop.ring, topo::kLoopSamples, ball, kTurn, 0.0,
                                                 {1e-7, 1e-7}, chain, sense));
                    const double way = sense == topo::LoopSense::Clockwise ? -1.0 : 1.0;
                    EXPECT_NEAR(topo::signedArea(chain), way * kTurn * 2.0 * pole,
                                1.0001 * off * 2.0 * pole + 1e-12);
                }
            }
        }
    }
}

// The face between two edges from pole to pole is what is between them, one way round or the
// other; but where they are no more than a billionth of a turn apart it is all round, for the rest
// is no face. Whichever windows they are written in, and to a tolerance finer than that.
TEST(LoopUnwrap, TwoEdgesAtOneLongitudeAreATurnApart) {
    const geo::Sphere ball(geo::Frame{}, 1.0);
    const double pole = 0.5 * std::numbers::pi;
    for (const double turns : {0.0, 0.9e-9, -0.9e-9, 1.1e-9, -1.1e-9, 0.25, -0.25}) {
        for (const auto& [up, down] : {std::pair{0, 0}, std::pair{0, 1}, std::pair{1, 0}}) {
            SCOPED_TRACE(std::to_string(turns * 1e9) + "e-9, " + std::to_string(up) + ", " +
                         std::to_string(down));
            topo::Edge one;
            topo::Edge other;
            Laid loop;
            loop.add({0.0, -pole}, {0.0, pole}, up);
            loop.add({turns * kTurn, pole}, {turns * kTurn, -pole}, down);
            loop.edges[0]->edge = &one;
            loop.edges[1]->edge = &other;
            topo::LoopPolygon chain;
            ASSERT_TRUE(topo::unwrapLoop(loop.ring, topo::kLoopSamples, ball, kTurn, 0.0,
                                         {1e-12, 1e-12}, chain, topo::LoopSense::CounterClockwise));
            // Counter-clockwise, what is up the first is its right side: the face is to its left.
            double wanted = 1.0;
            if (std::fabs(turns) > 1e-9) wanted = turns > 0.0 ? 1.0 - turns : -turns;
            EXPECT_NEAR(topo::signedArea(chain) / (kTurn * 2.0 * pole), wanted, 1e-9);
        }
    }
}

// A loop spans more than a period when its extent passes one by more than the allowance, as a
// distance where it is.
TEST(LoopUnwrap, ALoopThatSpansPastAPeriod) {
    const geo::Cylinder cylinder(geo::Frame{}, 2.0);
    for (const auto& [past, spans] :
         {std::pair{-1.0, false}, std::pair{0.0, false}, std::pair{0.4e-3, false},
          std::pair{0.6e-3, true}, std::pair{1.0, true}}) {
        SCOPED_TRACE(past);
        Laid loop;
        const double end = kTurn + past;
        loop.add({0.0, 0.0}, {end, 0.0}, 0);
        loop.add({end, 0.0}, {end, 1.0}, 0);
        loop.add({end, 1.0}, {0.0, 0.0}, 0);
        topo::LoopPolygon chain;
        ASSERT_TRUE(topo::unwrapLoop(loop.ring, topo::kLoopSamples, cylinder, kTurn, 0.0,
                                     {1e-7, 1e-7, 1e-7}, chain));
        EXPECT_EQ(topo::spansPastPeriod(chain, cylinder, 1e-3, kTurn, 0.0), spans);
    }
    EXPECT_FALSE(topo::spansPastPeriod({}, cylinder, 1e-3, kTurn, 0.0));
}

// A point at an apex is there whatever its u, and says nothing of how far a loop spans.
TEST(LoopUnwrap, APointAtAnApexSpansNothing) {
    const geo::Cone cone(geo::Frame{}, 1.0, std::atan(0.5));
    const double tip = topo::pointBeyond(cone, true, false, {0.0, 0.0}, 0.0).value_or(0.0);
    ASSERT_NE(tip, 0.0);
    const auto loopTo = [&](double foot, double past) {
        const std::vector<Vec2> corners = {
            {0.0, 0.0}, {kTurn, 0.0}, {kTurn + past, foot}, {-past, foot}};
        topo::LoopPolygon loop;
        for (std::size_t k = 0; k < corners.size(); ++k) {
            topo::LoopSegment& side = loop.emplace_back();
            side.a = corners[k];
            side.b = corners[(k + 1) % corners.size()];
        }
        return loop;
    };
    EXPECT_FALSE(topo::spansPastPeriod(loopTo(tip, 0.5), cone, 1e-7, kTurn, 0.0));
    EXPECT_TRUE(topo::spansPastPeriod(loopTo(0.99 * tip, 0.5), cone, 1e-7, kTurn, 0.0));
}

/// The chords through @p corners and back to the first.
topo::LoopPolygon through(const std::vector<Vec2>& corners) {
    topo::LoopPolygon loop;
    for (std::size_t k = 0; k < corners.size(); ++k) {
        topo::LoopSegment& side = loop.emplace_back();
        side.a = corners[k];
        side.b = corners[(k + 1) % corners.size()];
    }
    return loop;
}

// A loop of straight courses on a plane is its own chords, so fewer of them say all of it. Not on
// a round surface, where a chord is not the course's own in space, nor for one that has a curve.
TEST(LoopUnwrap, AStraightLoopOnAPlaneTakesFewerChords) {
    const geo::Plane plane(geo::Frame{});
    const geo::Cylinder cylinder(geo::Frame{}, 2.0);
    const std::vector<Vec2> corners = {{0.0, 0.0}, {3.0, 0.5}, {2.5, 2.0}, {1.0, 1.0}, {0.2, 2.5}};
    double twice = 0.0;
    Laid loop;
    for (std::size_t k = 0; k < corners.size(); ++k) {
        const Vec2& to = corners[(k + 1) % corners.size()];
        loop.add(corners[k], to, 0);
        twice += corners[k].cross(to);
    }
    EXPECT_EQ(topo::loopSamplesFor(loop.ring, cylinder), topo::kLoopSamples);
    const int few = topo::loopSamplesFor(loop.ring, plane);
    EXPECT_GE(few, 3);
    EXPECT_LT(few, topo::kLoopSamples);
    const std::vector<double> allowances(loop.ring.size(), 1e-7);
    for (const int samples : {few, topo::kLoopSamples}) {
        topo::LoopPolygon chain;
        ASSERT_TRUE(topo::unwrapLoop(loop.ring, samples, plane, 0.0, 0.0, allowances, chain));
        EXPECT_EQ(chain.size(), loop.ring.size() * static_cast<std::size_t>(samples - 1));
        EXPECT_NEAR(topo::signedArea(chain), 0.5 * twice, 1e-12);
        EXPECT_EQ(topo::loopTurn(chain, 0.0, 0.0), 1);
    }
    loop.edges.front()->pcurve = std::make_shared<geo::Nurbs2D>(
        std::vector<Vec2>{corners[0], {1.5, -1.0}, corners[1]}, std::vector<double>{1.0, 1.0, 1.0},
        std::vector<double>{0.0, 0.0, 0.0, 1.0, 1.0, 1.0}, 2);
    EXPECT_EQ(topo::loopSamplesFor(loop.ring, plane), topo::kLoopSamples);
}

// Which way a loop runs is its area's sign, and that of a sliver, rounding's, says nothing: a
// ball's seam up and back by one line, its ends beside the poles, or a loop with a number in it
// that is none. A face as thin as its surface's rounding lets it be, or as small, still runs.
TEST(LoopUnwrap, ALoopOfNoAreaRunsNeitherWay) {
    const double pole = 0.5 * std::numbers::pi;
    const std::vector<Vec2> square{{1.0, 0.0}, {2.0, 0.0}, {2.0, 1.0}, {1.0, 1.0}};
    EXPECT_EQ(topo::loopTurn(through(square), kTurn, 0.0), 1);
    EXPECT_EQ(topo::loopTurn(through({square.rbegin(), square.rend()}), kTurn, 0.0), -1);

    EXPECT_EQ(topo::loopTurn(through({{0.0, -pole}, {0.0, pole}}), kTurn, 0.0), 0);
    for (const double wide : {1e-16, -1e-16, 1e-10, -1e-10}) {
        EXPECT_EQ(topo::loopTurn(through({{0.0, -pole}, {wide, pole}, {0.0, pole}}), kTurn, 0.0), 0)
            << wide;
    }
    EXPECT_EQ(
        topo::loopTurn(through({{0.0, 0.0}, {1e-6, 0.0}, {1e-6, 1.0}, {0.0, 1.0}}), kTurn, 0.0), 1);
    EXPECT_EQ(topo::loopTurn(through({{0.0, 0.0}, {1e-7, 0.0}, {1e-7, 1e-7}}), 0.0, 0.0), 1);
    EXPECT_EQ(topo::loopTurn(through({{0.0, 0.0}, {std::nan(""), 0.0}, {1.0, 1.0}}), kTurn, 0.0),
              0);
    EXPECT_EQ(topo::loopTurn({}, kTurn, 0.0), 0);
}

// A ball's v ends at its poles, and a loop that goes past one is over the ball twice; its u, which
// closes, has no end to pass.
TEST(LoopUnwrap, ALoopPastAPoleLeavesItsSurface) {
    const geo::Sphere ball(geo::Frame{}, 2.0);
    const double pole = 0.5 * std::numbers::pi;
    const auto upTo = [](double v) {
        return through({{0.0, 0.0}, {kTurn + 1.0, 0.0}, {kTurn + 1.0, v}, {0.0, v}});
    };
    EXPECT_FALSE(topo::leavesRange(upTo(pole), ball, 1e-6));
    EXPECT_FALSE(topo::leavesRange(upTo(pole + 0.4e-6), ball, 1e-6));
    EXPECT_TRUE(topo::leavesRange(upTo(pole + 0.6e-6), ball, 1e-6));
    EXPECT_TRUE(topo::leavesRange(upTo(-pole - 0.1), ball, 1e-6));
}

// A cone's side less a cut that comes to within a hair of its apex, its seam from where the cut
// ends there: the seam's two sides are each a whole turn from the cut's courses as they may be
// written, and neither goes round the apex. The cut's own run beside the apex does, in part.
TEST(LoopUnwrap, ASeamThatStartsAHairOffAnApex) {
    const geo::Cone cone(geo::Frame{}, 1.0, std::atan(0.5));
    const double tip = topo::pointBeyond(cone, true, false, {0.0, 0.0}, 0.0).value_or(0.0);
    ASSERT_LT(tip, 0.0);
    const double near = tip + 1e-8;
    const double seam = 4.45;
    std::vector<Vec2> corners = {{seam - kTurn, 0.0}, {seam, 0.0},      {seam, near},
                                 {2.9, 0.5 * tip},    {0.5, 0.5 * tip}, {0.0, tip + 0.01},
                                 {0.0, tip},          {-1.57, near},    {seam - kTurn, near}};
    std::reverse(corners.begin(), corners.end());
    const double area = topo::signedArea(through(corners));
    ASSERT_GT(area, 0.0);
    for (const bool backwards : {false, true}) {
        // Every course but the jump at the apex, which has none.
        std::vector<std::pair<Vec2, Vec2>> walk;
        for (std::size_t k = 0; k < corners.size(); ++k) {
            if (k != 1) walk.emplace_back(corners[k], corners[(k + 1) % corners.size()]);
        }
        if (backwards) {
            std::reverse(walk.begin(), walk.end());
            for (auto& [from, to] : walk) std::swap(from, to);
        }
        for (int windows = 0; windows < 6561; windows += 7) {
            SCOPED_TRACE(std::to_string(windows) + (backwards ? " backwards" : ""));
            Laid loop;
            int rest = windows;
            for (const auto& [from, to] : walk) {
                loop.add(from, to, rest % 3 - 1);
                rest /= 3;
            }
            const std::vector<double> allowances(walk.size(), 1e-7);
            topo::LoopPolygon chain;
            ASSERT_TRUE(topo::unwrapLoop(
                loop.ring, topo::kLoopSamples, cone, topo::uPeriod(cone), topo::vPeriod(cone),
                allowances, chain,
                backwards ? topo::LoopSense::Clockwise : topo::LoopSense::CounterClockwise));
            EXPECT_NEAR(topo::signedArea(chain), backwards ? -area : area, 1e-6);
            EXPECT_FALSE(topo::spansPastPeriod(chain, cone, 1e-7, topo::uPeriod(cone), 0.0));
        }
    }
}

// Two courses that end and start at one place join, whole turns apart too, and at a pole at any
// two longitudes; a step apart they do not.
TEST(LoopUnwrap, CoursesThatMeetAtAPlaceJoin) {
    const geo::Sphere ball(geo::Frame{}, 2.0);
    const double pole = 0.5 * std::numbers::pi;
    EXPECT_TRUE(topo::joins(ball, {1.0, 0.3}, {1.0 + kTurn, 0.3}, 1e-6));
    EXPECT_TRUE(topo::joins(ball, {1.0, 0.3}, {1.0 + 0.4e-6, 0.3}, 1e-6));
    EXPECT_FALSE(topo::joins(ball, {1.0, 0.3}, {1.0 + 0.6e-6, 0.3}, 1e-6));
    EXPECT_FALSE(topo::joins(ball, {1.0, 0.3}, {2.0, 0.3}, 1e-6));
    EXPECT_TRUE(topo::joins(ball, {1.0, pole}, {2.5, pole}, 1e-6));
}

// A loop is walked however long it is, and one that never comes back to its start is told, wherever
// it goes round instead.
TEST(LoopUnwrap, ALoopIsWalkedToItsEnd) {
    topo::Face face;
    topo::Face other;
    topo::Wire wire;
    std::vector<const topo::HalfEdge*> ring;
    for (const std::size_t count : {1U, 2U, 3U, 7U, 100'000U}) {
        std::vector<topo::HalfEdge> loop(count);
        for (std::size_t k = 0; k < count; ++k) {
            loop[k].face = &face;
            loop[k].next = &loop[(k + 1) % count];
        }
        wire.halfEdge = &loop.front();
        ASSERT_TRUE(topo::loopHalfEdges(face, wire, ring)) << count;
        ASSERT_EQ(ring.size(), count);
        for (std::size_t k = 0; k < count; ++k) ASSERT_EQ(ring[k], &loop[k]);

        for (const std::size_t back : {std::size_t{1}, count / 2, count - 1}) {
            if (back == 0 || back >= count) continue;
            loop.back().next = &loop[back];
            EXPECT_FALSE(topo::loopHalfEdges(face, wire, ring)) << count << ", back to " << back;
            EXPECT_LE(ring.size(), 4 * count);
        }
        loop.back().next = nullptr;
        EXPECT_FALSE(topo::loopHalfEdges(face, wire, ring));
        loop.back().next = &loop.front();
        loop[count / 2].face = &other;
        EXPECT_FALSE(topo::loopHalfEdges(face, wire, ring)) << "it leaves the face";
    }
}

}  // namespace
