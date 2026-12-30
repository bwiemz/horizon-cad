// What is looked at again of a part that an operation changed (stage 7): only what it changed, and
// what lies beside that, to the verdict the whole check gives.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "../TimeLimits.h"
#include "ExactBlendCases.h"
#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
namespace geo = hz::geo;
namespace topo = hz::topo;
using namespace hz::boolean_cases;
using hz::math::Mat4;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;

/// A pcurve moved.
class MovedPcurve : public geo::Curve2D {
public:
    MovedPcurve(std::shared_ptr<const geo::Curve2D> of, const Vec2& by)
        : of_(std::move(of)), by_(by) {}
    Vec2 evaluate(double t) const override { return of_->evaluate(t) + by_; }
    Vec2 derivative(double t, int order) const override { return of_->derivative(t, order); }
    double tMin() const override { return of_->tMin(); }
    double tMax() const override { return of_->tMax(); }
    bool isClosed() const override { return of_->isClosed(); }

private:
    std::shared_ptr<const geo::Curve2D> of_;
    Vec2 by_;
};

/// What is wrong, and with what, in no order.
using Found =
    std::multiset<std::tuple<int, const topo::Face*, const topo::Edge*, const topo::HalfEdge*>>;

Found found(const std::vector<topo::ExactIssue>& issues) {
    Found all;
    for (const topo::ExactIssue& issue : issues) {
        all.emplace(static_cast<int>(issue.kind), issue.face, issue.edge, issue.halfEdge);
    }
    return all;
}

/// A resolution that @p body and what it is made of are all sound by.
hz::math::ModelTolerance resolutionOf(const topo::Solid& body,
                                      const std::vector<const topo::Solid*>& of) {
    double size = topo::exactExtent(body);
    for (const topo::Solid* one : of) size = std::max(size, topo::exactExtent(*one));
    return hz::math::ModelTolerance::forExtent(size);
}

/// What a test puts wrong with one place of @p body, by @p by; what puts it right again is given
/// back, and nothing where there is no such place.
using Fault = std::function<std::function<void()>(topo::Solid& body, std::mt19937& rng, double by)>;

/// One of @p all that lives.
template <typename T>
T& anyOf(std::deque<T>& all, std::mt19937& rng) {
    for (;;) {
        T& one = all[rng() % all.size()];
        if (one.alive) return one;
    }
}

const std::map<std::string, Fault>& faults() {
    static const std::map<std::string, Fault> all = {
        {"a corner moved",
         [](topo::Solid& body, std::mt19937& rng, double by) {
             topo::Vertex& v = anyOf(body.vertices(), rng);
             const Vec3 was = v.point;
             v.point = v.point + randomDirection(rng) * by;
             return std::function<void()>([&v, was] { v.point = was; });
         }},
        {"an edge moved",
         [](topo::Solid& body, std::mt19937& rng, double by) {
             topo::Edge& e = anyOf(body.edges(), rng);
             const auto was = e.exactCurve;
             e.exactCurve = was->transformed(Mat4::translation(randomDirection(rng) * by));
             return std::function<void()>([&e, was] { e.exactCurve = was; });
         }},
        {"an edge's range off",
         [](topo::Solid& body, std::mt19937& rng, double by) {
             topo::Edge& e = anyOf(body.edges(), rng);
             const double was = e.curveEnd;
             e.curveEnd += (e.curveEnd - e.curveStart) * by;
             return std::function<void()>([&e, was] { e.curveEnd = was; });
         }},
        {"a pcurve moved",
         [](topo::Solid& body, std::mt19937& rng, double by) {
             topo::HalfEdge& h = *anyOf(body.edges(), rng).halfEdge;
             const auto was = h.pcurve;
             h.pcurve = std::make_shared<MovedPcurve>(was, Vec2(by, -0.7 * by));
             return std::function<void()>([&h, was] { h.pcurve = was; });
         }},
        {"a face turned round",
         [](topo::Solid& body, std::mt19937& rng, double) {
             topo::Face& f = anyOf(body.faces(), rng);
             f.reversed = !f.reversed;
             return std::function<void()>([&f] { f.reversed = !f.reversed; });
         }},
        {"a surface moved",
         [](topo::Solid& body, std::mt19937& rng, double by) {
             topo::Face& f = anyOf(body.faces(), rng);
             const auto was = f.exactSurface;
             f.exactSurface = was->transformed(Mat4::translation(randomDirection(rng) * by));
             return std::function<void()>([&f, was] { f.exactSurface = was; });
         }},
    };
    return all;
}

TEST(ExactChanged, WhatABooleanMakesIsCheckedAsTheWholeIs) {
    std::mt19937 rng(716);
    int seen = 0;
    for (int k = 0; k < 40; ++k) {
        const ShapePair pair = randomPair(rng);
        const SolidPtr a = renamed(pair.a.made(), "a");
        const SolidPtr b = renamed(pair.b.made(), "b");
        for (const BooleanType type :
             {BooleanType::Union, BooleanType::Subtract, BooleanType::Intersect}) {
            const BooleanResult made = exact::combine(*a, *b, type);
            for (const auto& body : made.bodies) {
                const auto resolution = resolutionOf(*body, {a.get(), b.get()});
                const topo::CheckedBefore before({a.get(), b.get()});
                ASSERT_TRUE(topo::validateExact(*body, resolution).empty()) << k;
                EXPECT_TRUE(topo::validateChanged(*body, before, resolution).empty()) << k;
                for (const auto& [name, fault] : faults()) {
                    for (const double by : {1e-2, 1e-5}) {
                        const auto mend = fault(*body, rng, by);
                        const auto whole = found(topo::validateExact(*body, resolution));
                        EXPECT_EQ(found(topo::validateChanged(*body, before, resolution)), whole)
                            << name << " by " << by << ", pair " << k;
                        seen += whole.empty() ? 0 : 1;
                        mend();
                    }
                }
            }
        }
    }
    EXPECT_GT(seen, 500);
}

TEST(ExactChanged, ALoopIsHeldToTheOnesItCameAmong) {
    // A plate with nine holes, one of which is moved about on its two faces: onto another, into
    // the plate's edge, and off it. The others have not changed, nor how they lie with each other.
    const SolidPtr plate = renamed(block({0, 0, 0}, {12, 12, 2}), "plate");
    const SolidPtr pins = pinsAcross(3, 1.0, -1.0, 4.0);
    const BooleanResult made = exact::combine(*plate, *pins, BooleanType::Subtract);
    ASSERT_EQ(made.bodies.size(), 1U) << made.reason;
    topo::Solid& body = *made.bodies.front();
    const auto resolution = topo::exactTolerance(body);
    const topo::CheckedBefore before({&body});
    std::mt19937 rng(9);
    std::map<int, int> kinds;
    for (int k = 0; k < 300; ++k) {
        const SolidPtr part = hz::model::exact::gather(std::vector<const topo::Solid*>{&body});
        ASSERT_TRUE(topo::validateChanged(*part, before, resolution).empty());
        const Vec2 by(uniform(rng, -11.0, 11.0), uniform(rng, -11.0, 11.0));
        int moved = 0;
        for (topo::Face& face : part->faces()) {
            if (face.innerLoops.empty()) continue;
            topo::Wire* hole = face.innerLoops[rng() % face.innerLoops.size()];
            topo::HalfEdge* h = hole->halfEdge;
            do {
                h->pcurve = std::make_shared<MovedPcurve>(h->pcurve, by);
                h = h->next;
            } while (h != hole->halfEdge);
            ++moved;
        }
        ASSERT_EQ(moved, 2);
        const auto whole = topo::validateExact(*part, resolution);
        EXPECT_EQ(found(topo::validateChanged(*part, before, resolution)), found(whole)) << k;
        for (const topo::ExactIssue& issue : whole) ++kinds[static_cast<int>(issue.kind)];
    }
    for (const auto kind :
         {topo::ExactIssueKind::LoopsCross, topo::ExactIssueKind::HoleOutsideOuterLoop}) {
        EXPECT_GT(kinds[static_cast<int>(kind)], 20);
    }
}

TEST(ExactChanged, AHoleWithinAnotherIsFoundWhicheverIsNew) {
    // Two holes of one face, one inside the other: found where either is as it was.
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 2}), "plate");
    const SolidPtr big = renamed(pin(Vec3(6, 6, -1), 4.0, 4.0), "big");
    const SolidPtr little = renamed(pin(Vec3(15, 15, -1), 1.0, 4.0), "little");
    const BooleanResult one = exact::combine(*plate, *big, BooleanType::Subtract);
    ASSERT_EQ(one.bodies.size(), 1U);
    const BooleanResult two = exact::combine(*one.bodies.front(), *little, BooleanType::Subtract);
    ASSERT_EQ(two.bodies.size(), 1U);
    const topo::Solid& body = *two.bodies.front();
    const auto resolution = topo::exactTolerance(body);
    const topo::CheckedBefore before({&body});
    for (const std::size_t which : {0U, 1U}) {
        const SolidPtr part = hz::model::exact::gather(std::vector<const topo::Solid*>{&body});
        for (topo::Face& face : part->faces()) {
            if (face.innerLoops.size() != 2) continue;
            // By what takes the one's middle to the other's, near enough.
            const auto middle = [](const topo::Wire& wire) {
                const topo::HalfEdge& h = *wire.halfEdge;
                return h.pcurve->evaluate(h.pcurveStart);
            };
            topo::Wire& mover = *face.innerLoops[which];
            const Vec2 by = middle(*face.innerLoops[1 - which]) - middle(mover);
            const double shorter = std::max(0.0, 1.0 - 2.5 / by.length());
            topo::HalfEdge* h = mover.halfEdge;
            do {
                h->pcurve = std::make_shared<MovedPcurve>(h->pcurve, by * shorter);
                h = h->next;
            } while (h != mover.halfEdge);
        }
        const auto whole = topo::validateExact(*part, resolution);
        EXPECT_FALSE(whole.empty());
        EXPECT_EQ(found(topo::validateChanged(*part, before, resolution)), found(whole)) << which;
    }
}

TEST(ExactChanged, ASolidKnowsWhatItIsSoundTo) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 2}), "plate");
    EXPECT_EQ(plate->soundTo(), 0.0);
    const SolidPtr tool = renamed(pin(Vec3(6, 6, -1), 4.0, 4.0), "tool");
    const BooleanResult made = exact::combine(*plate, *tool, BooleanType::Subtract);
    ASSERT_EQ(made.bodies.size(), 1U);
    topo::Solid& body = *made.bodies.front();
    const double resolution = topo::exactTolerance(body).linear;
    EXPECT_NEAR(body.soundTo(), resolution, 1e-9 * resolution);
    // Names say nothing of it; whatever may change its geometry leaves nothing known.
    exact::nameApart({&body, plate.get()});
    EXPECT_GT(body.soundTo(), 0.0);
    EXPECT_EQ(plate->soundTo(), 0.0);
    const std::array<std::function<void()>, 5> changes{
        [&] { (void)body.vertices(); }, [&] { (void)body.edges(); }, [&] { (void)body.faces(); },
        [&] { (void)body.shells(); }, [&] { (void)std::as_const(body).faces(); }};
    const std::array<bool, 5> forgets{true, true, true, false, false};
    for (std::size_t k = 0; k < changes.size(); ++k) {
        body.noteSound(resolution);
        changes[k]();
        EXPECT_EQ(body.soundTo(), forgets[k] ? 0.0 : resolution) << k;
    }
    body.noteSound(resolution);
    body.allocVertex()->alive = false;
    EXPECT_EQ(body.soundTo(), 0.0);
}

/// A comb of @p teeth teeth 2 wide and 2 high, on a back 3 high and 4 deep.
SolidPtr comb(int teeth) {
    std::vector<Vec2> outline{{0, 0}, {4.0 * teeth, 0}};
    for (int k = teeth; k-- > 0;) {
        const double at = 4.0 * k;
        if (k + 1 == teeth) outline.emplace_back(at + 4, 3);
        for (const Vec2& p : {Vec2(3, 3), Vec2(3, 5), Vec2(1, 5), Vec2(1, 3)}) {
            outline.emplace_back(at + p.x, p.y);
        }
    }
    outline.emplace_back(0, 3);
    std::string why;
    auto made = exact::extrude({std::make_shared<hz::draft::DraftPolyline>(outline, true)},
                               hz::draft::SketchPlane(), Vec3(0, 0, 1), 4.0, "comb", &why);
    EXPECT_NE(made, nullptr) << why;
    return made;
}

/// The upright edges of @p part above @p height: two to a tooth, on each side.
std::vector<exact::BlendEdge> tips(const topo::Solid& part, double height, double radius) {
    std::vector<exact::BlendEdge> edges;
    for (const topo::Edge& e : part.edges()) {
        const Vec3 a = e.halfEdge->origin->point;
        const Vec3 b = e.halfEdge->twin->origin->point;
        if (std::abs(a.z - b.z) > 1.0 && a.y > height) edges.push_back({e.topoId, radius});
    }
    return edges;
}

TEST(ExactChanged, AnOutlineOfAThousandTeethIsWorkedOnInItsStride) {
    // An outline of 4,000 sides was gone through from end to end for every point asked of it.
    const int teeth = HZ_TIME_LIMITS ? 1000 : 60;
    const SolidPtr part = comb(teeth);
    ASSERT_NE(part, nullptr);
    ASSERT_EQ(part->faces().size(), static_cast<std::size_t>(4 * teeth + 6));
    const auto took = [](const std::function<void()>& work) {
        const auto start = std::chrono::steady_clock::now();
        work();
        const std::chrono::duration<double> one = std::chrono::steady_clock::now() - start;
        return one.count();
    };
    std::vector<topo::ExactIssue> issues;
    const double checked =
        took([&] { issues = topo::validateExact(*part, topo::exactTolerance(*part)); });
    EXPECT_TRUE(issues.empty());
    const auto all = tips(*part, 4.0, 0.2);
    ASSERT_EQ(all.size(), static_cast<std::size_t>(2 * teeth));
    exact::BlendResult one;
    exact::BlendResult every;
    const double oneTook = took([&] { one = exact::fillet(*part, {all.front()}, "one"); });
    const double everyTook = took([&] { every = exact::fillet(*part, all, "every"); });
    ASSERT_EQ(one.outcome, BooleanOutcome::Made) << one.reason;
    ASSERT_EQ(every.outcome, BooleanOutcome::Made) << every.reason;
    // Each takes a corner less a quarter round off, all the way through.
    const double corner = (1.0 - std::numbers::pi / 4) * 0.2 * 0.2 * 4.0;
    const double whole = measure(*part).volume;
    EXPECT_NEAR(measure(*one.bodies.front()).volume, whole - corner, 1e-9 * whole);
    EXPECT_NEAR(measure(*every.bodies.front()).volume, whole - 2 * teeth * corner, 1e-9 * whole);
    if (!HZ_TIME_LIMITS) return;
#ifdef NDEBUG
    constexpr double kSlower = 1.0;
#else
    constexpr double kSlower = 40.0 * HZ_UNOPTIMIZED_SLOWDOWN;  // and checks each result twice
#endif
    EXPECT_LT(checked, 3.0 * kSlower);
    EXPECT_LT(oneTook, 5.0 * kSlower);
    EXPECT_LT(everyTook, 25.0 * kSlower);
}

}  // namespace
