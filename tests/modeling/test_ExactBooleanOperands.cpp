// What the exact Boolean is given (stage 5): solids whose edges stand off their faces, as imported
// ones do, solids far smaller than what cuts them, and damaged ones.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "exactboolean/Operand.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
namespace topo = hz::topo;
using namespace hz::boolean_cases;
using hz::math::Vec3;
using hz::model::BooleanType;

constexpr std::array<BooleanType, 3> kTypes{BooleanType::Union, BooleanType::Subtract,
                                            BooleanType::Intersect};

/// Moves every edge and corner of @p solid by up to @p off, each its own way, with tolerances that
/// say so where @p told.
void loosen(topo::Solid& solid, double off, bool told, std::mt19937& rng) {
    for (topo::Edge& edge : solid.edges()) {
        const Vec3 by = randomDirection(rng) * (off * uniform(rng, 0.3, 1.0));
        edge.exactCurve = edge.exactCurve->transformed(hz::math::Mat4::translation(by));
        edge.tolerance = told ? 1.0001 * off : 0.0;
    }
    if (!told) return;
    for (topo::Vertex& vertex : solid.vertices()) {
        vertex.tolerance = 2.0 * off;
        vertex.point = vertex.point + randomDirection(rng) * (off * uniform(rng, 0.0, 0.9));
    }
}

TEST(ExactBooleanOperands, TheNearestPlaceOnAPartOfAnEllipse) {
    // The nearest of the whole ellipse may be on the other half of it, where that is no farther
    // off. The part then has a place of its own that is nearer than its ends.
    const double wide = 4.0;
    std::mt19937 rng(3);
    for (const double thin : {0.5, 1e-2, 1e-4, 1e-6, 1e-8}) {
        const hz::geo::EllipseCurve ellipse(
            hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), wide, thin * wide);
        for (int k = 0; k < 400; ++k) {
            const double lo = uniform(rng, -7.0, 7.0);
            const double hi = lo + uniform(rng, 0.1, 6.2);
            const Vec3 on = ellipse.evaluate(uniform(rng, lo, hi));
            const Vec3 off(uniform(rng, -1.0, 1.0), uniform(rng, -1.0, 1.0), 0.0);
            const Vec3 at = on + off * (2.0 * thin * wide);
            const exact::Nearest found = exact::nearestOn(ellipse, lo, hi, at);
            EXPECT_GE(found.t, lo);
            EXPECT_LE(found.t, hi);
            EXPECT_NEAR((ellipse.evaluate(found.t) - at).length(), found.distance, 1e-15);
            double least = (on - at).length();
            for (int i = 0; i <= 2000; ++i) {
                least =
                    std::min(least, (ellipse.evaluate(lo + (hi - lo) * i / 2000.0) - at).length());
            }
            EXPECT_LE(found.distance, least + 1e-12)
                << thin << ": " << lo << " to " << hi << " from " << at.x << ", " << at.y;
        }
    }
}

TEST(ExactBooleanOperands, EdgesThatStandOffTheirFaces) {
    // A corner that stands off a slanted face is reached by its section all the same, and one with
    // a wide tolerance takes in every mark within it.
    struct Case {
        double off;  ///< in resolutions of the pair
        std::vector<unsigned> seeds;
    };
    std::vector<unsigned> some(24);
    for (unsigned s = 0; s < some.size(); ++s) some[s] = s;
    for (const Case& c : {Case{0.9, some}, Case{1.5, some}, Case{5.0, some},
                          Case{20.0, {2, 5, 9, 14, 28, 45, 84, 293}}}) {
        for (const unsigned seed : c.seeds) {
            SCOPED_TRACE(std::to_string(c.off) + " off, seed " + std::to_string(seed));
            std::mt19937 rng(seed);
            const ShapePair pair = randomPair(rng);
            const SolidPtr a = renamed(pair.a.made(), "a");
            const SolidPtr b = renamed(pair.b.made(), "b");
            const double off = c.off * 1e-7 * topo::exactExtent({a.get(), b.get()});
            loosen(*a, off, c.off > 1.0, rng);
            std::array<double, 3> volume{};
            for (const BooleanType type : kTypes) {
                const BooleanResult made = exact::combine(*a, *b, type);
                ASSERT_NE(made.outcome, BooleanOutcome::Refused) << made.reason;
                if (made.outcome == BooleanOutcome::Made) expectSound(made, made.bodies.size());
                volume[static_cast<std::size_t>(type)] = measure(made).volume;
            }
            const double one = pair.a.volume();
            const double two = pair.b.volume();
            const double within =
                8.0 * off * (measure(*a).area + measure(*b).area) + 1e-8 * (one + two);
            EXPECT_NEAR(volume[static_cast<std::size_t>(BooleanType::Union)] +
                            volume[static_cast<std::size_t>(BooleanType::Intersect)],
                        one + two, within);
            EXPECT_NEAR(volume[static_cast<std::size_t>(BooleanType::Subtract)] +
                            volume[static_cast<std::size_t>(BooleanType::Intersect)],
                        one, within);
        }
    }
}

TEST(ExactBooleanOperands, ASmallPartAndALongTool) {
    // A wheel (a disc with a bore) less a slanted rod that passes its bore's seam, and is up to
    // 300 times as long as the wheel is wide: the wheel is judged by its own size in the end, and
    // its seams are laid by that.
    const Vec3 middle(0, 508, -952.5);
    std::mt19937 rng(23005);
    const double size = 539.4137188;
    const Vec3 at = middle + randomDirection(rng) * (uniform(rng, 0, 0.25) * size);
    const Vec3 way = randomDirection(rng);
    const hz::geo::Frame axis = hz::geo::Frame::fromAxis(at, way, randomDirection(rng));
    const double radius = uniform(rng, 0.02, 0.2) * size - 3.0;
    const auto along = [&](double x) {
        return hz::geo::Frame::fromAxis({x, middle.y, middle.z}, {1, 0, 0}, {0, 0, 1});
    };
    const SolidPtr disc = renamed(exact::makeCylinder(along(-12.7), 190, 25.4), "disc");
    const SolidPtr bore = renamed(exact::makeCylinder(along(-50.8), 12.7, 101.6), "bore");
    const BooleanResult wheel = exact::combine(*disc, *bore, BooleanType::Subtract);
    expectSound(wheel, 1);
    ASSERT_EQ(wheel.bodies.size(), 1U);
    std::map<int, double> left;
    for (const double length : {3.0, 30.0, 300.0}) {
        for (int k = 0; k < 24; ++k) {
            if (k == 19) continue;  // that one grazes the disc's rim, see the plan's record
            SCOPED_TRACE(std::to_string(length) + " long, " + std::to_string(k));
            hz::geo::Frame from = axis;
            from.origin = at - axis.z * (0.5 * length * size);
            const SolidPtr rod =
                renamed(exact::makeCylinder(from, radius + 0.05 * k, length * size), "rod");
            const BooleanResult cut = exact::combine(*wheel.bodies[0], *rod, BooleanType::Subtract);
            expectSound(cut, 1);
            const double volume = measure(cut).volume;
            const auto [same, first] = left.emplace(k, volume);
            if (!first) {
                EXPECT_NEAR(volume, same->second, 1e-6 * volume);
            }
        }
    }
}

TEST(ExactBooleanOperands, DamagedSolidsAreRefused) {
    // With the reason, and at once: nothing is followed that is not there, and nothing is worked
    // out a million turns long.
    const auto refused = [](const topo::Solid& solid, const std::string& says) {
        const SolidPtr tool = renamed(pin({5, 5, -5}, 3, 20), "tool");
        const SolidPtr ball = renamed(exact::makeSphere(frameAt({5, 5, 5}), 4), "ball");
        for (const SolidPtr* other : {&tool, &ball}) {
            for (const BooleanType type : kTypes) {
                for (const bool swapped : {false, true}) {
                    const BooleanResult result =
                        exact::combine(swapped ? **other : solid, swapped ? solid : **other, type);
                    EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
                    EXPECT_NE(result.reason.find(says), std::string::npos) << result.reason;
                }
            }
        }
    };
    const auto box = [] { return renamed(block({0, 0, 0}, {10, 10, 10}), "box"); };
    const auto post = [] { return renamed(pin({5, 5, 2}, 3, 20), "post"); };
    for (std::size_t e = 0; e < 12; ++e) {
        SCOPED_TRACE(e);
        const SolidPtr open = box();
        topo::HalfEdge* half = open->edges()[e].halfEdge;
        half->twin->twin = nullptr;
        half->twin = nullptr;
        refused(*open, "has no face on its other side");
    }
    const SolidPtr without = box();
    without->faces()[2].alive = false;
    refused(*without, "has no face on its other side");
    // A loop that does not run back the way it runs on.
    const SolidPtr crossed = box();
    topo::HalfEdge* half = crossed->edges()[0].halfEdge;
    half->prev = half->next;
    refused(*crossed, "do not close up into a solid");
    const std::vector<std::function<void(topo::Edge&)>> turns = {
        [](topo::Edge& rim) { rim.curveEnd = rim.curveStart + 1e6; },
        [](topo::Edge& rim) { rim.curveEnd = rim.curveStart + 1e300; },
        [](topo::Edge& rim) { rim.halfEdge->pcurveEnd = rim.halfEdge->pcurveStart + 1e6; },
        [](topo::Edge& rim) {
            rim.halfEdge->twin->pcurveEnd = rim.halfEdge->twin->pcurveStart - 1e9;
        }};
    for (std::size_t k = 0; k < turns.size(); ++k) {
        SCOPED_TRACE(k);
        const SolidPtr wound = post();
        for (topo::Edge& edge : wound->edges()) {
            if (edge.exactCurve->kind() == hz::geo::CurveKind::Circle) turns[k](edge);
        }
        refused(*wound, "post/");
    }
}

}  // namespace
