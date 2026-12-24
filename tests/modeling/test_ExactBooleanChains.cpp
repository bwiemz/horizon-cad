// Exact Booleans of Booleans' results (stage 5, Task 8): edges on fitted curves and faces already
// cut are operands like any other, however many came before.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "SplineSolids.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/BoundaryMesh.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace {

using namespace hz::boolean_cases;  // NOLINT(google-build-using-namespace)
namespace exact = hz::model::exact;
namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::math::Mat4;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;

constexpr BooleanType kUnion = BooleanType::Union;
constexpr BooleanType kCut = BooleanType::Subtract;
constexpr BooleanType kCommon = BooleanType::Intersect;

/// How many of @p solid's edges run on a fitted curve.
int fittedEdges(const topo::Solid& solid) {
    int count = 0;
    for (const topo::Edge& edge : solid.edges()) {
        if (dynamic_cast<const geo::IntersectionCurve*>(edge.exactCurve.get()) != nullptr) ++count;
    }
    return count;
}

/// The one body @p type makes of @p a and @p b; null, and a failure, where it makes another number.
SolidPtr one(const topo::Solid& a, const topo::Solid& b, BooleanType type) {
    BooleanResult made = exact::combine(a, b, type);
    expectSound(made, 1);
    return made.bodies.size() == 1U ? std::move(made.bodies[0]) : nullptr;
}

/// expectAddsUp, and none refused.
void expectAllAddUp(const topo::Solid& a, const topo::Solid& b, bool flush = false) {
    std::map<std::string, int> refused;
    expectAddsUp(a, b, refused, flush);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " refused: " << why;
}

/// @p solid through @p way, which may be any affine matrix; null, and a failure, where the copy
/// is not exact.
SolidPtr stretched(const topo::Solid& solid, const Mat4& way) {
    std::string problem;
    SolidPtr copy = hz::model::Pattern::transformed(solid, way, &problem);
    EXPECT_EQ(problem, "");
    return problem.empty() ? std::move(copy) : nullptr;
}

/// The area of the disc of radius @p r about @p centre within the polygon of @p corners.
double areaWithin(const std::vector<Vec2>& corners, const Vec2& centre, double r) {
    // The disc's part of the triangle from its centre to each side, by its sign.
    double area = 0.0;
    for (std::size_t k = 0; k < corners.size(); ++k) {
        const Vec2 a = corners[k] - centre;
        const Vec2 b = corners[(k + 1) % corners.size()] - centre;
        const Vec2 way = b - a;
        const double middle = -a.dot(way) / way.dot(way);
        const double off = a.cross(way) / way.length();
        std::vector<double> at = {0.0};
        if (std::abs(off) < r) {
            const double half = std::sqrt(r * r - off * off) / way.length();
            for (const double t : {middle - half, middle + half}) {
                if (t > 0.0 && t < 1.0) at.push_back(t);
            }
        }
        at.push_back(1.0);
        for (std::size_t j = 0; j + 1 < at.size(); ++j) {
            const Vec2 from = a + way * at[j];
            const Vec2 to = a + way * at[j + 1];
            const Vec2 between = a + way * (0.5 * (at[j] + at[j + 1]));
            area += between.length() < r ? 0.5 * from.cross(to)
                                         : 0.5 * r * r * std::atan2(from.cross(to), from.dot(to));
        }
    }
    return area;
}

TEST(ExactBooleanChains, AHoleThroughAHolesEdge) {
    // A rod with a crossing bore, then bores through the first one's rim, whose edge is fitted:
    // it is cut where the second bore meets it.
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const SolidPtr first = renamed(rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}), "one");
    std::vector<std::pair<std::string, SolidPtr>> seconds;
    seconds.emplace_back("along the first", rod({-20, 0, 3}, {20, 0, 3}, 1.5, {0, 0, 1}));
    seconds.emplace_back("askew", rod({-20, 1, -4}, {20, 2, 9}, 1.5, {0, 0, 1}));
    seconds.emplace_back("square to both", rod({3.8, -20, 2.4}, {3.8, 20, 2.4}, 1.0, {0, 0, 1}));
    seconds.emplace_back("down the rod", rod({4.0, 1, -30}, {4.0, 1, 30}, 1.4, {1, 0, 0}));
    const SolidPtr bored = one(*bar, *first, kCut);
    ASSERT_NE(bored, nullptr);
    EXPECT_GE(fittedEdges(*bored), 2);
    for (auto& [name, tool] : seconds) {
        SCOPED_TRACE(name);
        const SolidPtr second = renamed(std::move(tool), "two");
        expectAllAddUp(*bored, *second);
        // The other way about it is the same part. (An edge cut twice is a piece of a piece, so the
        // names of its edges tell of the order.)
        const SolidPtr after = one(*bored, *second, kCut);
        const SolidPtr before = one(*bar, *second, kCut);
        ASSERT_NE(before, nullptr);
        const SolidPtr swapped = one(*before, *first, kCut);
        ASSERT_NE(after, nullptr);
        ASSERT_NE(swapped, nullptr);
        EXPECT_EQ(namesOf(*after).faces, namesOf(*swapped).faces);
        EXPECT_EQ(after->edgeCount(), swapped->edgeCount());
        const double volume = measure(*after).volume;
        EXPECT_NEAR(measure(*swapped).volume, volume, kFitted * volume);
    }
}

TEST(ExactBooleanChains, ABallWithOnlyAHoleInIt) {
    // A ball cut off the pole has no outer edge but its seam. Cut again beside that hole, across
    // its rim and round it, the rest of the ball is all that is past them, whichever side of the
    // ball is the part's.
    const SolidPtr whole = renamed(exact::makeSphere(geo::Frame{}, 10.0), "ball");
    const SolidPtr around = renamed(block({-15, -15, -15}, {15, 15, 15}), "box");
    const SolidPtr flat = renamed(block({6, -12, -12}, {20, 12, 12}), "flat");
    std::vector<std::pair<std::string, SolidPtr>> tools;
    tools.emplace_back("beside it", block({-20, -12, -12}, {-7, 12, 12}));
    tools.emplace_back("across its rim", rod({7, 7.5, -20}, {7, 7.5, 20}, 2.5, {0, 0, 1}));
    tools.emplace_back("round it", block({5, -13, -13}, {21, 13, 13}));
    tools.emplace_back("within it", rod({-20, 1, 2}, {20, 1, 2}, 3.0, {0, 0, 1}));
    const SolidPtr cut = one(*whole, *flat, kCut);
    const SolidPtr hollow = one(*around, *cut, kCut);
    ASSERT_NE(cut, nullptr);
    ASSERT_NE(hollow, nullptr);
    for (auto& [name, tool] : tools) {
        SCOPED_TRACE(name);
        const SolidPtr next = renamed(std::move(tool), "next");
        expectAllAddUp(*cut, *next);
        expectAllAddUp(*hollow, *next);
    }
}

TEST(ExactBooleanChains, ASplineRingPiercedAllRound) {
    // A ring drilled down and across in turn, so that no straight line runs round it, or round its
    // tube, clear of the holes: its seams run from hole to hole. Stretched, its skin is a B-spline
    // that closes both ways, and a seam may cross where it does.
    const Mat4 way = Mat4::rotationX(0.3) * Mat4::scale({1.3, 0.8, 1.1});
    const SolidPtr ring = renamed(exact::makeTorus(geo::Frame{}, 20.0, 4.0), "ring");
    std::vector<SolidPtr> rods;
    for (int k = 0; k < 20; ++k) {
        const double u = kPi * k / 10.0;
        const Vec3 out(std::cos(u), std::sin(u), 0.0);
        rods.push_back(renamed(k % 2 == 0 ? pin({20.0 * out.x, 20.0 * out.y, -6.0}, 3.2, 12.0)
                                          : rod(out * 13.0, out * 27.0, 2.7, {0, 0, 1}),
                               "rod" + std::to_string(k)));
    }
    const SolidPtr all = exact::gather(rods);
    const SolidPtr pierced = one(*ring, *all, kCut);
    ASSERT_NE(pierced, nullptr);
    const double volume = measure(*pierced).volume * way.determinant3();

    const SolidPtr splineRing = stretched(*ring, way);
    const SolidPtr splineRods = stretched(*all, way);
    ASSERT_NE(splineRing, nullptr);
    ASSERT_NE(splineRods, nullptr);
    const SolidPtr found = one(*splineRing, *splineRods, kCut);
    ASSERT_NE(found, nullptr);
    EXPECT_EQ(found->faceCount(), pierced->faceCount());
    EXPECT_NEAR(measure(*found).volume, volume, 2.0 * kFitted * volume);
    // And cut again, through holes, seams and all.
    expectAllAddUp(*found, *renamed(block({-40, 1, -30}, {40, 40, 30}), "half"));
    expectAllAddUp(*found, *renamed(rod({-30, 3, 1}, {30, -3, 2}, 2.0, {0, 0, 1}), "bore"));
}

TEST(ExactBooleanChains, ASplineSidedExtrusionDrilled) {
    // A smooth prism drilled down through, clear of its side and across it, against what facets
    // give: a polygon less a disc, which comes nearer sixteen times for four times the facets.
    const std::vector<Vec2> control = {{12, 0}, {8, 9}, {-2, 7}, {-11, 9}, {-9, -4}, {1, -11}};
    const double height = 8.0;
    const SolidPtr part =
        renamed(hz::spline_solids::smoothPrism(control, 0.0, height, "part"), "part");
    const auto side = hz::spline_solids::closedCubic(control, 0.0);
    const std::pair<Vec2, double> holes[] = {{{0, 1}, 3.0}, {{8, 4}, 2.5}, {{-9, 2}, 3.5}};
    for (const auto& [centre, r] : holes) {
        SCOPED_TRACE(centre.x);
        const SolidPtr drill = renamed(pin({centre.x, centre.y, -1.0}, r, height + 2.0), "drill");
        const SolidPtr drilled = one(*part, *drill, kCut);
        ASSERT_NE(drilled, nullptr);
        const double volume = measure(*drilled).volume;
        std::vector<double> off;
        for (const int facets : {128, 512, 2048}) {
            std::vector<Vec2> corners;
            corners.reserve(static_cast<std::size_t>(facets));
            for (int k = 0; k < facets; ++k) {
                const Vec3 p =
                    side->evaluate(side->tMin() + (side->tMax() - side->tMin()) * k / facets);
                corners.emplace_back(p.x, p.y);
            }
            double area = 0.0;
            for (std::size_t k = 0; k < corners.size(); ++k) {
                area += 0.5 * corners[k].cross(corners[(k + 1) % corners.size()]);
            }
            const double faceted = height * (area - areaWithin(corners, centre, r));
            off.push_back(std::abs(faceted - volume) / volume);
        }
        EXPECT_LT(off[0], 1e-3);
        EXPECT_NEAR(off[0] / off[1], 16.0, 1.0);
        EXPECT_NEAR(off[1] / off[2], 16.0, 2.0);
        expectAllAddUp(*part, *drill);
    }
}

TEST(ExactBooleanChains, SplineFacesAreAnyOther) {
    // Smooth prisms, and primitives stretched until every face of theirs is a B-spline, with
    // primitives and with one another.
    for (unsigned seed = 0; seed < 28; ++seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        const auto stretch = [&] {
            const double x = uniform(rng, 0.6, 1.5);
            const double y = uniform(rng, 0.6, 1.5);
            return Mat4::scale({x, y, uniform(rng, 0.6, 1.5)});
        };
        SolidPtr a;
        if (seed % 4 == 0) {
            std::vector<Vec2> control;
            const int n = whole(rng, 5, 8);
            for (int k = 0; k < n; ++k) {
                const double out = uniform(rng, 5.0, 12.0);
                control.emplace_back(out * std::cos(2.0 * kPi * k / n),
                                     out * std::sin(2.0 * kPi * k / n));
            }
            a = seed % 8 == 0 ? hz::spline_solids::smoothPrism(control, -6.0, 12.0, "a")
                              : hz::spline_solids::bowPrism(control, -6.0, 12.0, "a");
        } else {
            a = stretched(*randomPrimitive(rng, seed, 9.0, 3.0), stretch());
        }
        SolidPtr b = randomPrimitive(rng, seed / 7 + seed, 9.0, 8.0);
        if (seed % 2 == 1) b = stretched(*b, stretch());
        ASSERT_NE(a, nullptr);
        ASSERT_NE(b, nullptr);
        expectAllAddUp(*renamed(std::move(a), "a"), *renamed(std::move(b), "b"));
    }
}

TEST(ExactBooleanChains, AStretchedResultIsCutAgain) {
    // A rod with a crossing bore, stretched: its fitted edges keep both their surfaces, now
    // B-splines, and it is cut as it would have been before.
    const Mat4 way = Mat4::rotationZ(0.4) * Mat4::scale({1.4, 0.7, 1.2});
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const SolidPtr first = renamed(rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}), "one");
    const SolidPtr second = renamed(rod({-20, 1, -4}, {20, 2, 9}, 1.5, {0, 0, 1}), "two");
    const SolidPtr bored = one(*bar, *first, kCut);
    ASSERT_NE(bored, nullptr);
    const SolidPtr part = stretched(*bored, way);
    const SolidPtr tool = stretched(*second, way);
    ASSERT_NE(part, nullptr);
    ASSERT_NE(tool, nullptr);
    EXPECT_EQ(fittedEdges(*part), fittedEdges(*bored));
    const SolidPtr after = one(*part, *tool, kCut);
    const SolidPtr before = one(*bored, *second, kCut);
    ASSERT_NE(after, nullptr);
    ASSERT_NE(before, nullptr);
    EXPECT_EQ(after->faceCount(), before->faceCount());
    EXPECT_EQ(after->edgeCount(), before->edgeCount());
    const double volume = measure(*before).volume * way.determinant3();
    EXPECT_NEAR(measure(*after).volume, volume, 2.0 * kFitted * volume);
    // Filled in again, it is what it was before the second bore.
    const SolidPtr taken = one(*part, *tool, kCommon);
    ASSERT_NE(taken, nullptr);
    const SolidPtr back = one(*after, *renamed(one(*taken, *tool, kCommon), "back"), kUnion);
    ASSERT_NE(back, nullptr);
    EXPECT_EQ(back->faceCount(), part->faceCount());
    EXPECT_EQ(back->edgeCount(), part->edgeCount());
}

TEST(ExactBooleanChains, ACopyIsMadeOfTheSameThings) {
    // A rod with a crossing bore, and a slot across one end of that: a fitted curve that two edges
    // are parts of is one in a copy too, and is on the surfaces of the copy's faces.
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const SolidPtr first = renamed(rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}), "one");
    const SolidPtr slot = renamed(block({4, -1, -9}, {9, 1, 9}), "slot");
    const SolidPtr bored = one(*bar, *first, kCut);
    ASSERT_NE(bored, nullptr);
    const SolidPtr part = one(*bored, *slot, kCut);
    ASSERT_NE(part, nullptr);
    const auto curvesOf = [](const topo::Solid& solid) {
        std::set<const geo::Curve3*> curves;
        for (const topo::Edge& e : solid.edges()) {
            if (e.exactCurve->kind() == geo::CurveKind::Intersection) {
                curves.insert(e.exactCurve.get());
            }
        }
        return curves.size();
    };
    ASSERT_GT(static_cast<std::size_t>(fittedEdges(*part)), curvesOf(*part));
    const SolidPtr turned =
        hz::model::Pattern::transformed(*part, Mat4::translation({3, 1, 2}) * Mat4::rotationX(0.7));
    ASSERT_NE(turned, nullptr);
    EXPECT_EQ(curvesOf(*turned), curvesOf(*part));
    const SolidPtr wide = stretched(*part, Mat4::scale({1.2, 0.9, 1.1}));
    ASSERT_NE(wide, nullptr);
    EXPECT_EQ(curvesOf(*wide), curvesOf(*part));
    for (const topo::Edge& e : turned->edges()) {
        const auto* fitted = dynamic_cast<const geo::IntersectionCurve*>(e.exactCurve.get());
        if (fitted == nullptr) continue;
        const std::set<const geo::Surface*> own = {fitted->surfaceA().get(),
                                                   fitted->surfaceB().get()};
        EXPECT_EQ(own, (std::set<const geo::Surface*>{e.halfEdge->face->exactSurface.get(),
                                                      e.halfEdge->twin->face->exactSurface.get()}));
    }
}

TEST(ExactBooleanChains, OrderDoesNotMatter) {
    // Five holes that stand clear of one another, cut in each of their 120 orders.
    const SolidPtr plate = renamed(block({0, 0, 0}, {60, 40, 10}), "plate");
    std::array<SolidPtr, 5> tools;
    tools[0] = pin({10, 10, -5}, 4.0, 20.0);
    tools[1] = rod({30, -5, 5}, {30, 45, 5}, 2.0, {0, 0, 1});
    tools[2] = block({45, 5, -1}, {55, 15, 11});
    tools[3] = exact::makeSphere(frameAt({12, 30, 10}), 5.0);
    tools[4] = exact::makeCone(frameAt({48, 30, 0}), 5.0, 0.0, 12.0);
    for (std::size_t k = 0; k < tools.size(); ++k) {
        tools[k] = renamed(std::move(tools[k]), "tool" + std::to_string(k));
    }
    std::array<std::size_t, 5> order = {0, 1, 2, 3, 4};
    Names names;
    double volume = 0.0;
    do {
        SCOPED_TRACE(std::to_string(order[0]) + std::to_string(order[1]) +
                     std::to_string(order[2]) + std::to_string(order[3]) +
                     std::to_string(order[4]));
        SolidPtr part;
        for (const std::size_t k : order) {
            part = one(part != nullptr ? *part : *plate, *tools[k], kCut);
            ASSERT_NE(part, nullptr);
        }
        const Names found = namesOf(*part);
        const double left = measure(*part).volume;
        if (volume == 0.0) {
            names = found;
            volume = left;
        }
        EXPECT_EQ(found.faces, names.faces);
        EXPECT_EQ(found.edges, names.edges);
        EXPECT_NEAR(left, volume, 1e-12 * volume);
    } while (std::next_permutation(order.begin(), order.end()));
}

TEST(ExactBooleanChains, CutAndPutBack) {
    // What was cut from a rod, put back: the rod again, its side in one piece with one seam.
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const double whole = kPi * 25.0 * 40.0;
    std::vector<std::pair<std::string, SolidPtr>> tools;
    tools.emplace_back("a bore across", rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}));
    tools.emplace_back("a bore askew", rod({-20, 1, -4}, {20, 2, 9}, 2.0, {0, 0, 1}));
    tools.emplace_back("a slot", block({-9, -2, 3}, {9, 9, 8}));
    tools.emplace_back("a ball", exact::makeSphere(frameAt({4, 2, 1}), 3.0));
    for (auto& [name, tool] : tools) {
        SCOPED_TRACE(name);
        const SolidPtr cutter = renamed(std::move(tool), "cut");
        const SolidPtr left = one(*bar, *cutter, kCut);
        const SolidPtr taken = one(*bar, *cutter, kCommon);
        ASSERT_NE(left, nullptr);
        ASSERT_NE(taken, nullptr);
        const SolidPtr back = one(*left, *renamed(one(*taken, *cutter, kCommon), "back"), kUnion);
        ASSERT_NE(back, nullptr);
        EXPECT_EQ(back->faceCount(), 3U);
        EXPECT_NEAR(measure(*back).volume, whole, kFitted * whole);
    }
}

/// Solids at random: one of kind @p base about 14 across, cut by @p cuts smaller ones in turn; what
/// each took, and what was left after each.
struct CutUp {
    std::vector<SolidPtr> taken;
    std::vector<SolidPtr> left;  ///< the first is the solid before any cut
};

unsigned kindOf(std::mt19937& rng) {
    return static_cast<unsigned>(rng() % 7);
}

/// The tools' sizes and how far from the middle they are go down as @p sizes and by @p reach.
CutUp cutUp(unsigned seed, unsigned base, const std::vector<double>& sizes, double reach) {
    std::mt19937 rng(seed);
    CutUp up;
    up.left.push_back(renamed(randomPrimitive(rng, base, 14.0, 1.0), "a"));
    for (std::size_t k = 0; k < sizes.size(); ++k) {
        const unsigned kind = kindOf(rng);
        const SolidPtr tool = renamed(randomPrimitive(rng, kind, sizes[k], reach),
                                      std::string(1, static_cast<char>('t' + k)));
        const topo::Solid& part = *up.left.back();
        BooleanResult taken = exact::combine(part, *tool, kCommon);
        EXPECT_NE(taken.outcome, BooleanOutcome::Refused) << taken.reason;
        if (taken.outcome != BooleanOutcome::Made) continue;
        BooleanResult left = exact::combine(part, *tool, kCut);
        EXPECT_NE(left.outcome, BooleanOutcome::Refused) << left.reason;
        if (left.outcome != BooleanOutcome::Made) break;
        up.taken.push_back(exact::gather(taken.bodies));
        up.left.push_back(exact::gather(left.bodies));
    }
    return up;
}

/// Expects each name of @p solid to be there once, and none to be a piece of another.
void expectNamesApart(const topo::Solid& solid) {
    const Names names = namesOf(solid);
    for (const auto* all : {&names.faces, &names.edges}) {
        for (const std::string& name : *all) {
            EXPECT_EQ(all->count(name), 1U) << name;
            const std::string piece = name + "/piece:";
            const auto under = all->lower_bound(piece);
            EXPECT_FALSE(under != all->end() && under->compare(0, piece.size(), piece) == 0)
                << *under << " is a piece of one that is there whole";
        }
    }
}

TEST(ExactBooleanChains, WhatWasCutOutIsPutBack) {
    // What the second of two cuts took is put back: the edges it went through are whole again. Of
    // these, the first three had an edge that three pieces make up, the second of which was given
    // an end a last digit off where the third starts; the next five a rim whose pieces are parted
    // by more than the last digit, but by less than the tolerance; and the last five two edges of
    // one name, as the pieces there were kept theirs and the new ones were counted from the first.
    for (const unsigned seed :
         {119U, 329U, 462U, 255U, 344U, 414U, 443U, 515U, 257U, 299U, 510U, 532U, 651U}) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        const SolidPtr whole = renamed(randomPrimitive(rng, seed, 14.0, 1.0), "a");
        unsigned kind = kindOf(rng);
        const SolidPtr first = renamed(randomPrimitive(rng, kind, 9.0, 6.0), "t");
        kind = kindOf(rng);
        const SolidPtr second = renamed(randomPrimitive(rng, kind, 8.0, 6.0), "u");
        const SolidPtr part = one(*whole, *first, kCut);
        ASSERT_NE(part, nullptr);
        BooleanResult left = exact::combine(*part, *second, kCut);
        BooleanResult taken = exact::combine(*part, *second, kCommon);
        ASSERT_EQ(left.outcome, BooleanOutcome::Made) << left.reason;
        ASSERT_EQ(taken.outcome, BooleanOutcome::Made) << taken.reason;
        const SolidPtr back =
            one(*exact::gather(left.bodies), *exact::gather(taken.bodies), kUnion);
        ASSERT_NE(back, nullptr);
        EXPECT_EQ(back->faceCount(), part->faceCount());
        EXPECT_EQ(back->edgeCount(), part->edgeCount());
        expectNamesApart(*back);
        const double volume = measure(*part).volume;
        EXPECT_NEAR(measure(*back).volume, volume, kFitted * volume);
    }
}

TEST(ExactBooleanChains, ThreeCutsArePutBackInAnotherOrder) {
    struct Case {
        unsigned seed;
        unsigned base;
    };
    for (const auto& [seed, base] : {
             Case{6, 6}, Case{131, 5},  // an edge anew where pieces of the one there was are left
             Case{896, 0},              // one number is free itself, and has pieces of its own
             Case{1951, 4},  // a rim of two Booleans' fits that closes to the tolerance alone
             Case{401, 4},   // an edge that comes back past itself where a seam crosses it
             Case{727, 6},   // a cone's seam that starts a rounding past its tip
         }) {
        SCOPED_TRACE(seed);
        CutUp up = cutUp(seed, base, {9.0, 9.0, 9.0}, 6.0);
        ASSERT_FALSE(up.taken.empty());
        std::swap(up.taken.front(), up.taken.back());
        SolidPtr part = std::move(up.left.back());
        for (const SolidPtr& taken : up.taken) {
            expectNamesApart(*part);
            BooleanResult more = exact::combine(*part, *taken, kUnion);
            ASSERT_EQ(more.outcome, BooleanOutcome::Made) << more.reason;
            part = exact::gather(more.bodies);
        }
        expectNamesApart(*part);
        const double volume = measure(*up.left.front()).volume;
        EXPECT_NEAR(measure(*part).volume, volume, kFitted * volume);
    }
}

TEST(ExactBooleanChains, AFaceWithASeamCutAcrossHasTwoNames) {
    // A bore through a ball, its side cut up by two combs and a cross until what is left of it
    // goes round it more than once: it has a seam, and is cut across too, along the same way.
    const std::vector<Vec2> comb = {{-4, 0}, {4, 0},  {4, 2},  {-2, 2}, {-2, 4}, {4, 4},
                                    {4, 6},  {-2, 6}, {-2, 8}, {4, 8},  {4, 10}, {-4, 10}};
    const std::vector<Vec2> cross = {{-6, -1}, {6, -1}, {6, 1},  {1, 1},
                                     {1, 6},   {-1, 6}, {-1, 1}, {-6, 1}};
    const Vec3 up(0, 0, 1);
    const Vec3 down(std::cos(kPi / 6.0), -std::sin(kPi / 6.0), 0.0);
    const Vec3 along(std::cos(kPi / 3.0), std::sin(kPi / 3.0), 0.0);
    const auto swept = [&](const Vec3& from, const Vec3& way, const std::vector<Vec2>& corners) {
        return Shape{
            Shape::Kind::Prism, geo::Frame::fromAxis(from, way, up), 1.0, 1.0, 50.0, corners};
    };
    const std::vector<Shape> tools = {
        {Shape::Kind::Cylinder,
         geo::Frame::fromAxis({25, -1, -4}, {-1, 0, 0}, up),
         4.0,
         0.0,
         50.0,
         {}},
        swept({-23.150635094610958, 9.9019237886466946, -6}, down, comb),
        swept({-15.964101615137757, -19.650635094610966, -8}, along, comb),
        swept({2, -25, 4}, {0, 1, 0}, cross)};
    SolidPtr part = renamed(exact::makeSphere(geo::Frame(), 18.0), "ball");
    for (std::size_t k = 0; k < tools.size(); ++k) {
        SCOPED_TRACE(k);
        const SolidPtr tool = renamed(tools[k].made(), "tool" + std::to_string(k));
        BooleanResult left = exact::combine(*part, *tool, kCut);
        ASSERT_EQ(left.outcome, BooleanOutcome::Made) << left.reason;
        part = exact::gather(left.bodies);
        expectNamesApart(*part);
    }
}

TEST(ExactBooleanChains, ABoreAcrossTheRimIsFilledInAgain) {
    // The rim of a first bore, cut in two by a second and made whole when that is filled in: from
    // what the second Boolean left of the first one's curves, and what the third found of them.
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const SolidPtr first = renamed(rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}), "one");
    const SolidPtr second = renamed(rod({-20, 1, -4}, {20, 2, 9}, 1.5, {0, 0, 1}), "two");
    const SolidPtr bored = one(*bar, *first, kCut);
    ASSERT_NE(bored, nullptr);
    const Mat4 still = Mat4::identity();
    for (const bool copied : {false, true}) {
        SCOPED_TRACE(copied ? "copied" : "as made");
        SolidPtr left = one(*bored, *second, kCut);
        SolidPtr taken = one(*bored, *second, kCommon);
        ASSERT_NE(left, nullptr);
        ASSERT_NE(taken, nullptr);
        // Parts that are copies share no curve and no surface with one another.
        if (copied) {
            left = hz::model::Pattern::transformed(*left, still);
            taken = hz::model::Pattern::transformed(*taken, still);
        }
        taken = renamed(one(*taken, *second, kCommon), "back");
        const SolidPtr back = one(*left, *taken, kUnion);
        ASSERT_NE(back, nullptr);
        EXPECT_EQ(back->faceCount(), bored->faceCount());
        const double volume = measure(*bored).volume;
        EXPECT_NEAR(measure(*back).volume, volume, kFitted * volume);
        if (!copied) {
            EXPECT_EQ(back->edgeCount(), bored->edgeCount());
        }
    }
}

/// Why @p solid's exact faces do not mesh as they are drawn, or "".
std::string meshProblem(const topo::Solid& solid) {
    std::string problem;
    using hz::model::BoundaryMesh;
    BoundaryMesh::extractFacePolygons(solid, BoundaryMesh::defaultChordTolerance(solid), &problem);
    return problem;
}

TEST(ExactBooleanChains, OneBodyStandingOnAnotherIsHalved) {
    // Read as one part from a file, as it can hold them: the floor of one lies on the top of the
    // other, and the cut through both leaves them as they were.
    const SolidPtr foot = renamed(block({0, 0, 0}, {20, 20, 10}), "foot");
    std::vector<std::pair<std::string, SolidPtr>> standing;
    standing.emplace_back("a block", renamed(block({5, 5, 10}, {15, 15, 20}), "top"));
    standing.emplace_back("a pin", renamed(pin({10, 10, 10}, 4.0, 10.0), "top"));
    const SolidPtr half = renamed(block({-1, 10, -1}, {21, 21, 21}), "half");
    for (const auto& [what, top] : standing) {
        SCOPED_TRACE(what);
        const SolidPtr part = exact::gather(std::vector<const topo::Solid*>{foot.get(), top.get()});
        const double volume = measure(*part).volume;
        for (const BooleanType type : {kCut, kCommon}) {
            const BooleanResult result = exact::combine(*part, *half, type);
            ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
            EXPECT_EQ(result.bodies.size(), 2U);
            EXPECT_NEAR(measure(result).volume, 0.5 * volume, 1e-9 * volume);
        }
    }
}

TEST(ExactBooleanChains, ABlockThatTouchesItselfAlongAnEdge) {
    // Two notches in a block's top, corner to corner: two of its edges lie together there, and it
    // is one body still. What is joined to it or cut from it there meets both.
    const SolidPtr whole = renamed(block({0, 0, 0}, {20, 20, 20}), "block");
    const SolidPtr half = one(*whole, *renamed(block({-1, -1, 10}, {10, 10, 21}), "left"), kCut);
    ASSERT_NE(half, nullptr);
    const SolidPtr part = one(*half, *renamed(block({10, 10, 10}, {21, 21, 21}), "right"), kCut);
    ASSERT_NE(part, nullptr);
    EXPECT_NEAR(measure(*part).volume, 6000.0, 1e-9 * 6000.0);
    std::vector<std::pair<std::string, SolidPtr>> others;
    others.emplace_back("half of the one notch", block({0, 0, 10}, {10, 10, 15}));
    others.emplace_back("a block in both", block({5, 5, 10}, {15, 15, 15}));
    others.emplace_back("a block across", block({5, 8, 12}, {15, 12, 25}));
    others.emplace_back("a slab over all", block({-5, -5, 15}, {25, 25, 18}));
    others.emplace_back("a pin about the edges", pin({10, 10, 5}, 3.0, 10.0));
    others.emplace_back("a pin that passes them", pin({12, 10, 5}, 2.0, 10.0));
    others.emplace_back("a rod through them", rod({0, 0, 15}, {20, 20, 15}, 2.0, {0, 0, 1}));
    for (auto& [name, tool] : others) {
        SCOPED_TRACE(name);
        const SolidPtr other = renamed(std::move(tool), "other");
        expectAllAddUp(*part, *other, true);
    }
}

TEST(ExactBooleanChains, ARodWhoseHolesNoStraightSeamPasses) {
    // Through a rod, tunnels of a comb's shape, one over another and turned until they are all
    // round it: every line along the rod meets the holes many times over. Its side is laid out from
    // seams that go between them, whole or in parts.
    const SolidPtr bar = renamed(pin({0, 0, 0}, 10.0, 100.0), "bar");
    const auto comb = [](double z, double angle, int teeth) {
        std::vector<Vec2> outline{{-4.0, 0.0}};
        for (int k = 0; k < teeth; ++k) {
            const double low = 4.0 * k;
            outline.insert(outline.end(), {{4.0, low}, {4.0, low + 2.0}});
            if (k + 1 < teeth)
                outline.insert(outline.end(), {{-2.0, low + 2.0}, {-2.0, low + 4.0}});
        }
        outline.emplace_back(-4.0, 4.0 * teeth - 2.0);
        Profile profile;
        addLoop(profile, outline);
        const Vec3 across{std::cos(angle), std::sin(angle), 0.0};
        const Vec3 along{std::sin(angle), -std::cos(angle), 0.0};
        const hz::draft::SketchPlane plane(Vec3{0, 0, z} - along * 15.0, along, across);
        std::string why;
        SolidPtr made = hz::model::Extrude::exact(profile, plane, along, 30.0, "comb", &why);
        EXPECT_NE(made, nullptr) << why;
        return made;
    };
    SolidPtr part = renamed(pin({0, 0, 0}, 10.0, 100.0), "bar");
    double cut = 0.0;
    for (int k = 0; k < 5; ++k) {
        SCOPED_TRACE(k);
        const SolidPtr tool =
            renamed(comb(4.0 + 18.0 * k, 0.2 * kPi * k, 4), "comb" + std::to_string(k));
        const BooleanResult common = exact::combine(*bar, *tool, kCommon);
        expectSound(common, 1);
        cut += measure(common).volume;
        part = one(*part, *tool, kCut);
        ASSERT_NE(part, nullptr);
        EXPECT_EQ(meshProblem(*part), "");
        EXPECT_NEAR(measure(*part).volume, kPi * 1e4 - cut, kFitted * kPi * 1e4);
    }
}

TEST(ExactBooleanChains, HalfABallSunkBesideAWall) {
    // A ball centred on a block's top, near enough a wall to come through it: the pocket's face
    // is the ball's lower half less a cap, and a seam from its pole ran along the wall's curve
    // where it left the corner, too near it to be meshed.
    const SolidPtr base = renamed(block({0, 0, 0}, {40, 55, 14}), "block");
    constexpr double kRadius = 2.0;
    for (const double from : {0.0, 0.02, 0.2, 0.37, 1.0, 1.5, 1.9, 1.98}) {
        SCOPED_TRACE(from);
        const SolidPtr ball =
            renamed(exact::makeSphere(frameAt({40.0 - from, 51.0, 14.0}), kRadius), "ball");
        const SolidPtr part = one(*base, *ball, kCut);
        ASSERT_NE(part, nullptr);
        EXPECT_EQ(meshProblem(*part), "");
        const double beyond = kRadius - from;
        const double cap = kPi * beyond * beyond * (3.0 * kRadius - beyond) / 3.0;
        const double sunk = 0.5 * (4.0 / 3.0 * kPi * kRadius * kRadius * kRadius - cap);
        EXPECT_NEAR(measure(*part).volume, 40.0 * 55.0 * 14.0 - sunk, 1e-9 * 30800.0);
    }
}

TEST(ExactBooleanChains, ThirtyInARow) {
    // Boxes, pins and balls joined and cut in turn, each on what the ones before left.
    std::map<std::string, int> refused;
    for (unsigned seed = 0; seed < 4; ++seed) {
        std::mt19937 rng(seed);
        SolidPtr part = renamed(block({-10, -10, -10}, {10, 10, 10}), "base");
        for (int step = 0; step < 30; ++step) {
            SCOPED_TRACE("seed " + std::to_string(seed) + ", step " + std::to_string(step));
            const unsigned kinds[] = {0, 1, 4};
            const SolidPtr tool = renamed(randomPrimitive(rng, kinds[step % 3], 6.0, 11.0),
                                          "s" + std::to_string(step));
            std::map<std::string, int> why;
            expectAddsUp(*part, *tool, why);
            for (const auto& [reason, times] : why) {
                ADD_FAILURE() << times << " refused: " << reason;
            }
            BooleanResult next = exact::combine(*part, *tool, step % 2 == 0 ? kCut : kUnion);
            if (next.outcome != BooleanOutcome::Made) continue;
            part =
                next.bodies.size() == 1U ? std::move(next.bodies[0]) : exact::gather(next.bodies);
        }
        double worst = 0.0;
        for (const topo::Edge& edge : part->edges()) worst = std::max(worst, edge.tolerance);
        for (const topo::Vertex& v : part->vertices()) worst = std::max(worst, v.tolerance);
        // A tenth of the most a tolerance may grow to.
        EXPECT_LT(worst, 0.1 * topo::ToleranceGrowth(topo::exactExtent(*part)).limit)
            << "seed " << seed;
    }
}

}  // namespace
