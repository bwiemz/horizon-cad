// How long exact lofts and sweeps take (exact kernel, stage 7). Disabled, so ctest passes over
// them: a time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_modeling_tests --gtest_also_run_disabled_tests --gtest_filter='ExactSweptBench*'
//
// Each prints the median beside the plan's budget and fails past it. The numbers are in
// docs/superpowers/plans/2026-12-28-exact-kernel-stage7-one-kernel.md, and those of lofts along
// guides and to points in docs/superpowers/specs/2026-11-24-exact-kernel-design.md.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "BenchTimes.h"
#include "ExactGuideCases.h"
#include "ExactPointCases.h"
#include "ExactSweepCases.h"
#include "ExactSweptCases.h"
#include "ExactSweptParts.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

using namespace hz::swept_cases;
using hz::bench::expectWithin;
using hz::bench::milliseconds;

TEST(ExactSweptBench, DISABLED_ALoftOfUpToTwentyFaces) {
    std::vector<LoftCase> all = straightLofts();
    for (LoftCase& each : smoothLofts()) all.push_back(std::move(each));
    for (const LoftCase& each : all) {
        std::size_t faces = 0;
        const double took = milliseconds(
            [&] {
                const auto made = hz::model::exact::loft(each.sections, each.between, "loft");
                ASSERT_TRUE(made);
                faces = made->faces().size();
            },
            31);
        // Each more section is another span of every side.
        if (faces <= 20) expectWithin(each.name, took, each.sections.size() > 3 ? 15 : 5);
    }
}

// A guide that is a spline has places of its own where it bends otherwise, and the sides are fitted
// between them.
TEST(ExactSweptBench, DISABLED_ALoftAlongGuides) {
    std::vector<GuidedCase> all = guidedLofts();
    // In and out four times on the way up.
    const auto wave = [](double by) {
        std::vector<Vec2> points{{10, 0}, {10, 0}, {10, 0}};
        for (int i = 1; i < 8; ++i) points.emplace_back(10 + (i % 2 == 0 ? -by : by), 5.0 * i);
        points.insert(points.end(), 3, {10, 40});
        return std::make_shared<hz::draft::DraftSpline>(points, false);
    };
    for (std::size_t guides = 1; guides <= 4; guides *= 2) {
        GuidedCase one = all.front();
        one.name = "a tube along " + std::to_string(guides) + " splines";
        one.guides.clear();
        for (std::size_t i = 0; i < guides; ++i) {
            const double angle = 2 * kPi * static_cast<double>(i) / static_cast<double>(guides);
            one.guides.push_back({{wave(1.0 + 0.2 * static_cast<double>(i))}, upright(angle)});
        }
        all.push_back(std::move(one));
    }
    for (const GuidedCase& each : all) {
        const double took = milliseconds(
            [&] {
                ASSERT_TRUE(
                    hz::model::exact::loft(each.sections, each.guides, each.between, "loft"));
            },
            31);
        const bool isSpline = each.name.find("splines") != std::string::npos;
        expectWithin(each.name, took, isSpline ? 60 : 15);
    }
}

TEST(ExactSweptBench, DISABLED_ALoftToAPoint) {
    for (const PointedCase& each : pointedLofts()) {
        const double took = milliseconds(
            [&] {
                ASSERT_TRUE(hz::model::exact::loft(each.sections, each.ends, each.guides,
                                                   each.between, "loft"));
            },
            31);
        expectWithin(each.name, took, 20);
    }
}

namespace {

void time(const SweepCase& each, double budget) {
    std::size_t faces = 0;
    const double took = milliseconds(
        [&] {
            const auto made =
                hz::model::exact::sweep(each.profile(), each.plane, each.path(), "sweep");
            ASSERT_TRUE(made);
            faces = made->faceCount();
        },
        31);
    if (faces <= 20) expectWithin(each.name, took, budget);
}

}  // namespace

TEST(ExactSweptBench, DISABLED_ASweepAlongASpline) {
    // Of one with a hollow all round, which shell is inside the other is worked out too.
    for (const SweepCase& each : splineSweeps()) {
        time(each, each.isHoled && each.walk.isClosed ? 40 : 30);
    }
}

TEST(ExactSweptBench, DISABLED_ASweepAlongLinesAndArcs) {
    // Two holes in one another, or round things that meet at an angle, take a closer look.
    for (const SweepCase& each : directSweeps()) time(each, 10);
    // The edges on the inside of a corner at a curve are fitted.
    for (const SweepCase& each : bentSweeps()) time(each, 40);
}

namespace {

std::unique_ptr<hz::topo::Solid> named(const std::string& name) {
    const std::vector<SweptPart> parts = allParts(1.0);
    const auto part = std::find_if(parts.begin(), parts.end(),
                                   [&](const SweptPart& one) { return one.name == name; });
    std::string why;
    return part == parts.end() ? nullptr : part->made(why);
}

/// Hollows it, both ends open.
void timeShell(const std::string& name, double wall, double budget) {
    const auto part = named(name);
    ASSERT_NE(part, nullptr);
    std::vector<hz::topo::TopologyID> open;
    for (const hz::topo::Face& face : part->faces()) {
        if (face.topoId.tag().find("/cap_") != std::string::npos) open.push_back(face.topoId);
    }
    const double took = milliseconds([&] {
        const auto made = hz::model::exact::shell(*part, wall, open, "shell");
        ASSERT_EQ(made.outcome, hz::model::exact::BooleanOutcome::Made) << made.reason;
    });
    expectWithin(name + ", hollowed", took, budget);
}

}  // namespace

TEST(ExactSweptBench, DISABLED_AShellOfOne) {
    timeShell("a pipe round a bend", 0.5, 10);
    timeShell("square to one turned a little", 0.5, 400);
}

TEST(ExactSweptBench, DISABLED_ATwistedLoftsRim) {
    const auto part = named("square to one turned a little");
    ASSERT_NE(part, nullptr);
    std::vector<hz::model::exact::BlendEdge> rim;
    for (const hz::topo::Edge& edge : part->edges()) {
        const auto isTop = [](const hz::topo::HalfEdge* h) {
            return h->face->topoId.tag().find("cap_top") != std::string::npos;
        };
        if (isTop(edge.halfEdge) || isTop(edge.halfEdge->twin)) rim.push_back({edge.topoId, 0.2});
    }
    ASSERT_EQ(rim.size(), 4U);
    const double took = milliseconds([&] {
        const auto made = hz::model::exact::fillet(*part, rim, "round");
        ASSERT_EQ(made.outcome, hz::model::exact::BooleanOutcome::Made) << made.reason;
    });
    expectWithin("a twisted loft's rim, rounded", took, 500);
}
