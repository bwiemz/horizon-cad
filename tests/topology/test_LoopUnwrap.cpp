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

}  // namespace
