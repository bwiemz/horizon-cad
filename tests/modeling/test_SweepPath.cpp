// A sweep's path read from a sketch: every curve of it, in order, or a refusal that says where.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "exactboolean/Places.h"
#include "exactswept/Path.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"

using hz::draft::DraftArc;
using hz::draft::DraftCircle;
using hz::draft::DraftEllipse;
using hz::draft::DraftLine;
using hz::draft::DraftPolyline;
using hz::draft::DraftRectangle;
using hz::draft::DraftSpline;
using hz::draft::DraftText;
using hz::math::Vec2;
using hz::model::exact::Path;
using hz::model::exact::PathCurve;
using hz::model::exact::readPath;
using hz::model::exact::Refusal;

namespace {

constexpr double kPi = std::numbers::pi;
using Entities = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

/// @p entities with the ids 1, 2 and so on.
Entities numbered(Entities entities) {
    for (std::size_t i = 0; i < entities.size(); ++i) entities[i]->setId(i + 1);
    return entities;
}

template <typename Entity, typename... Args>
std::shared_ptr<hz::draft::DraftEntity> an(Args&&... args) {
    return std::make_shared<Entity>(std::forward<Args>(args)...);
}

std::string refusalOf(const Entities& entities) {
    try {
        (void)readPath(entities);
    } catch (const Refusal& refusal) {
        return refusal.why;
    }
    ADD_FAILURE() << "it is read";
    return {};
}

std::vector<std::string> sourcesOf(const Path& path) {
    std::vector<std::string> sources;
    for (const PathCurve& curve : path.curves) sources.push_back(curve.source);
    return sources;
}

double lengthOf(const Path& path) {
    double sum = 0.0;
    for (const PathCurve& curve : path.curves) sum += curve.length();
    return sum;
}

/// Expects each curve to start where the one before it ends, and to run from its start to its end.
void expectChained(const Path& path) {
    const std::size_t n = path.curves.size();
    for (std::size_t i = 0; i < n; ++i) {
        const PathCurve& curve = path.curves[i];
        EXPECT_LT(curve.at(0.0).distanceTo(curve.from), 1e-12) << i;
        EXPECT_LT(curve.at(1.0).distanceTo(curve.to), 1e-12) << i;
        for (const double along : {0.0, 0.3, 1.0}) {
            const double by = along < 1.0 ? 1e-6 : -1e-6;
            const Vec2 step = (curve.at(along + by) - curve.at(along)) / by;
            EXPECT_LT((step / step.length() - curve.way(along)).length(), 1e-4) << i;
        }
        if (i + 1 < n || path.isClosed) {
            EXPECT_EQ(curve.to.distanceTo(path.curves[(i + 1) % n].from), 0.0) << i;
        }
    }
}

/// A hook of a line, an arc, a line and a spline, each run on from the one before it.
Entities hook() {
    return numbered({an<DraftLine>(Vec2(0, 0), Vec2(10, 0)),
                     an<DraftArc>(Vec2(10, 5), 5.0, -kPi / 2, 0.0),
                     an<DraftLine>(Vec2(15, 5), Vec2(15, 12)),
                     an<DraftSpline>(std::vector<Vec2>{{15, 9}, {15, 12}, {15, 15}, {18, 20}})});
}

}  // namespace

TEST(SweepPathTest, IsReadInWhateverOrderAndDirectionItIsDrawn) {
    Entities drawn = hook();
    const Path path = readPath(drawn);
    EXPECT_FALSE(path.isClosed);
    EXPECT_EQ(sourcesOf(path), (std::vector<std::string>{"e1", "e2", "e3", "e4"}));
    EXPECT_EQ(path.curves[1].kind, PathCurve::Kind::Arc);
    EXPECT_NEAR(path.curves[1].turn, kPi / 2, 1e-15);
    EXPECT_EQ(path.curves[3].kind, PathCurve::Kind::Spline);
    expectChained(path);
    const double length = lengthOf(path);

    std::mt19937 rng(7);
    for (int k = 0; k < 40; ++k) {
        Entities shuffled = drawn;
        std::shuffle(shuffled.begin(), shuffled.end(), rng);
        for (auto& entity : shuffled) {
            if (rng() % 2 == 0) continue;
            const std::uint64_t id = entity->id();
            if (const auto* line = dynamic_cast<const DraftLine*>(entity.get())) {
                entity = an<DraftLine>(line->end(), line->start());
            } else if (const auto* spline = dynamic_cast<const DraftSpline*>(entity.get())) {
                std::vector<Vec2> points = spline->controlPoints();
                std::reverse(points.begin(), points.end());
                entity = an<DraftSpline>(points);
            }
            entity->setId(id);
        }
        const Path same = readPath(shuffled);
        std::vector<std::string> sources = sourcesOf(same);
        if (sources.front() != "e1") std::reverse(sources.begin(), sources.end());
        EXPECT_EQ(sources, (std::vector<std::string>{"e1", "e2", "e3", "e4"}));
        EXPECT_NEAR(lengthOf(same), length, 1e-12);
        expectChained(same);
    }
}

TEST(SweepPathTest, RunsAlongASplineAsItIsDrawn) {
    const std::vector<Vec2> points = {{0, 0}, {4, 9}, {11, -3}, {15, 8}, {21, 2}, {30, 5}};
    for (const bool isClosed : {false, true}) {
        for (const bool isWeighted : {false, true}) {
            DraftSpline drawn(points, isClosed);
            if (isWeighted) drawn.setWeights({1, 3, 0.5, 2, 1, 1.5});
            const Path path = readPath({drawn.clone()});
            ASSERT_EQ(path.curves.size(), 1U);
            EXPECT_EQ(path.isClosed, isClosed);
            expectChained(path);
            const std::vector<Vec2> along = drawn.evaluate(16);
            double drawnLength = 0.0;
            for (std::size_t i = 0; i < along.size(); ++i) {
                const double f = static_cast<double>(i) / static_cast<double>(along.size() - 1);
                EXPECT_LT(path.curves[0].at(f).distanceTo(along[i]), 1e-12);
                EXPECT_LT(path.curves[0].back().at(1 - f).distanceTo(along[i]), 1e-12);
                if (i > 0) drawnLength += along[i].distanceTo(along[i - 1]);
            }
            EXPECT_NEAR(lengthOf(path), drawnLength, 5e-3 * drawnLength);
            EXPECT_GT(lengthOf(path), drawnLength);
        }
    }
    // One of too few points for a curve is drawn as the lines between them.
    const Path lines =
        readPath(numbered({an<DraftSpline>(std::vector<Vec2>{{0, 0}, {5, 0}, {5, 5}})}));
    EXPECT_EQ(sourcesOf(lines), (std::vector<std::string>{"e1.0", "e1.1"}));
    EXPECT_NEAR(lengthOf(lines), 10.0, 1e-15);
}

TEST(SweepPathTest, ClosesWhereItIsDrawnClosed) {
    const Path frame = readPath(numbered({an<DraftRectangle>(Vec2(0, 0), Vec2(30, 20))}));
    EXPECT_TRUE(frame.isClosed);
    EXPECT_EQ(sourcesOf(frame), (std::vector<std::string>{"e1.0", "e1.1", "e1.2", "e1.3"}));
    EXPECT_NEAR(lengthOf(frame), 100.0, 1e-12);
    expectChained(frame);

    const Path ring = readPath({an<DraftCircle>(Vec2(3, 4), 5.0)});
    EXPECT_TRUE(ring.isClosed);
    EXPECT_NEAR(lengthOf(ring), 10 * kPi, 1e-12);
    expectChained(ring);

    const Path oval = readPath({an<DraftEllipse>(Vec2(3, 4), 5.0, 3.0, 0.4)});
    EXPECT_TRUE(oval.isClosed);
    EXPECT_NEAR(lengthOf(oval), 25.526998863398131, 1e-3);
    expectChained(oval);
    for (int i = 0; i < 100; ++i) {
        const Vec2 p = oval.curves[0].at(i / 100.0) - Vec2(3, 4);
        const Vec2 own(p.x * std::cos(0.4) + p.y * std::sin(0.4),
                       p.y * std::cos(0.4) - p.x * std::sin(0.4));
        EXPECT_NEAR(own.x * own.x / 25 + own.y * own.y / 9, 1.0, 1e-14);
    }

    // A part of one, of more than half a turn.
    DraftEllipse part(Vec2(3, 4), 5.0, 3.0, 0.4);
    part.setPart(0.5, 4.0);
    const Path open = readPath({an<DraftEllipse>(part)});
    EXPECT_FALSE(open.isClosed);
    ASSERT_EQ(open.curves.size(), 1U);
    EXPECT_LE(open.curves[0].from.distanceTo(part.startPoint()), 1e-12);
    EXPECT_LE(open.curves[0].to.distanceTo(part.endPoint()), 1e-12);
    for (int i = 0; i <= 100; ++i) {
        const Vec2 p = open.curves[0].at(i / 100.0);
        EXPECT_LE(part.distanceTo(p), 1e-7) << i;
        const double t = 1e-6;
        if (i == 0 || i == 100) continue;
        const Vec2 before = p - open.curves[0].at(i / 100.0 - t);
        const Vec2 after = open.curves[0].at(i / 100.0 + t) - p;
        EXPECT_LE((after - before).length(), 1e-3 * after.length()) << "goes on evenly, " << i;
    }

    // An arc all but once round, whose ends are one place.
    const Path arc = readPath({an<DraftArc>(Vec2(0, 0), 5.0, 1.0, 1.0 - 1e-8)});
    EXPECT_TRUE(arc.isClosed);
    EXPECT_EQ(arc.curves[0].turn, 2 * kPi);
}

// A spline on knots of its own turns where they let it: it is followed in the parts between.
TEST(SweepPathTest, RunsAlongASplineOnItsOwnKnots) {
    const auto drawn =
        DraftSpline::onKnots({{0, 0}, {5, 0}, {10, 2}, {10, 6}, {10, 10}, {14, 10}, {20, 14}},
                             {1, 1, 2, 1, 1, 1, 1}, 3, {0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2});
    ASSERT_TRUE(drawn);
    drawn->setId(4);
    const Path path = readPath({drawn});
    ASSERT_EQ(path.curves.size(), 2U);
    EXPECT_EQ(sourcesOf(path), (std::vector<std::string>{"e4.0", "e4.1"}));
    const auto whole = drawn->curve();
    for (int i = 0; i <= 200; ++i) {
        const hz::math::Vec3 at = whole->evaluate(i / 100.0);
        double least = 1e9;
        for (const PathCurve& curve : path.curves) {
            for (int k = 0; k <= 100; ++k) {
                least = std::min(least, curve.at(k / 100.0).distanceTo(Vec2(at.x, at.y)));
            }
        }
        EXPECT_LE(least, 1e-9) << i;
    }
    const Path zigzag =
        readPath({DraftSpline::onKnots({{0, 0}, {5, 0}, {5, 5}}, {}, 1, {0, 0, 1, 2, 2})});
    ASSERT_EQ(zigzag.curves.size(), 2U);
    EXPECT_EQ(zigzag.curves[0].kind, PathCurve::Kind::Line);
}

TEST(SweepPathTest, PassesOverNotesAndConstruction) {
    Entities drawn = hook();
    drawn.push_back(an<DraftText>(Vec2(3, 3), "path", 2.5));
    drawn.push_back(an<DraftLine>(Vec2(10, 0), Vec2(40, 0)));
    drawn.back()->setConstruction(true);
    // Points of a polyline that are on one another, and a line that is no longer than a place.
    drawn.push_back(an<DraftPolyline>(std::vector<Vec2>{{0, 0}, {0, 0}, {-5, 0}, {-5, 0}}));
    drawn.back()->setId(9);
    drawn.push_back(an<DraftLine>(Vec2(-5, 0), Vec2(-5, 1e-7)));
    const Path path = readPath(drawn);
    std::vector<std::string> sources = sourcesOf(path);
    if (sources.front() == "e4") std::reverse(sources.begin(), sources.end());
    EXPECT_EQ(sources, (std::vector<std::string>{"e9.1", "e1", "e2", "e3", "e4"}));
}

TEST(SweepPathTest, EndsThatMissBySketchPrecisionMeetInTheMiddle) {
    const double off = 8e-7;
    const Path path = readPath(
        {an<DraftLine>(Vec2(0, 0), Vec2(10, off)), an<DraftArc>(Vec2(10, 5), 5.0, -kPi / 2, 0.0),
         an<DraftArc>(Vec2(20 - off, 5), 5.0, kPi / 2, kPi),
         an<DraftSpline>(std::vector<Vec2>{{17, 10}, {20, 10}, {23, 10}, {26, 13}})});
    ASSERT_EQ(path.curves.size(), 4U);
    expectChained(path);
    EXPECT_LT(path.curves[0].to.distanceTo(Vec2(10, off / 2)), 1e-9);
    for (const PathCurve& curve : path.curves) {
        if (curve.kind == PathCurve::Kind::Arc) {
            EXPECT_NEAR(curve.radius, 5.0, 2e-6);
        }
    }
    // Round, with a gap where it closes.
    const Path round = readPath(
        {an<DraftArc>(Vec2(0, 0), 5.0, 0.0, kPi), an<DraftArc>(Vec2(off, 0), 5.0, kPi, 2 * kPi)});
    EXPECT_TRUE(round.isClosed);
    expectChained(round);
}

TEST(SweepPathTest, SaysWhereItCannotBeFollowed) {
    const auto line = [](Vec2 a, Vec2 b) { return an<DraftLine>(a, b); };
    EXPECT_EQ(refusalOf({}), "the path has no length");
    EXPECT_EQ(refusalOf({line({1, 1}, {1, 1})}), "the path has no length");
    EXPECT_EQ(refusalOf({line({0, 0}, {10, 0}), line({10.25, 0}, {20, 0})}),
              "the path is not in one piece: there is a gap of 0.25 from (10, 0) to (10.25, 0)");
    // Past the limit by a hair; and within it.
    EXPECT_EQ(refusalOf({line({0, 0}, {10, 0}), line({10, 1.1e-6}, {20, 5})})
                  .rfind("the path is not in one piece: there is a gap of 1.1e-06 from", 0),
              0U);
    EXPECT_EQ(readPath({line({0, 0}, {10, 0}), line({10, 0.9e-6}, {20, 5})}).curves.size(), 2U);
    EXPECT_EQ(refusalOf({line({0, 0}, {10, 0}), line({10, 0}, {20, 0}), line({10, 0}, {10, 5})}),
              "the path branches at (10, 0), where 3 ends of its curves meet");
    EXPECT_EQ(refusalOf({line({0, 0}, {10, 0}), an<DraftCircle>(Vec2(20, 0), 5.0)}),
              "the path has a second outline beside it, at (25, 0)");
    EXPECT_EQ(refusalOf({line({0, 0}, {10, 0}),
                         an<hz::draft::DraftBlockRef>(
                             std::make_shared<hz::draft::BlockDefinition>(), Vec2(0, 0))}),
              "the path has a block reference (explode it first) in it; a sweep follows lines, "
              "arcs, polylines and splines");
    EXPECT_EQ(refusalOf({line({0, 0}, {std::numeric_limits<double>::infinity(), 0})}),
              "a curve of the path has a place that is not a finite number");
}
