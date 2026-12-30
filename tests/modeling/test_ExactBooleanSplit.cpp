// The exact Boolean's fourth step (stage 5, Task 4): faces divided into regions along the sections.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "exactboolean/Imprint.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactboolean/Section.h"
#include "exactboolean/Split.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
using hz::geo::SurfaceKind;
using hz::math::Vec2;
using hz::math::Vec3;

/// The largest latitude of a sphere, and a cone's v at its apex.
double poleOf(const hz::geo::Surface& surface, bool top) {
    if (const auto* cone = dynamic_cast<const hz::geo::Cone*>(&surface)) {
        return -cone->radius() / (std::tan(cone->halfAngle()) * cone->axialScale());
    }
    return top ? kPi / 2.0 : -kPi / 2.0;
}

/// The area of @p surface for each unit of u up to @p v, from v = 0.
double areaUpTo(const hz::geo::Surface& surface, double v) {
    if (const auto* cylinder = dynamic_cast<const hz::geo::Cylinder*>(&surface)) {
        return cylinder->derivatives(0.0, 0.0).du.length() *
               cylinder->derivatives(0.0, 0.0).dv.length() * v;
    }
    if (const auto* cone = dynamic_cast<const hz::geo::Cone*>(&surface)) {
        const double rise = std::tan(cone->halfAngle());
        const double s = cone->axialScale();
        return std::abs(s) * std::sqrt(1.0 + rise * rise) *
               (cone->radius() * v + 0.5 * s * rise * v * v);
    }
    if (const auto* sphere = dynamic_cast<const hz::geo::Sphere*>(&surface)) {
        return sphere->radius() * sphere->radius() * std::sin(v);
    }
    if (const auto* torus = dynamic_cast<const hz::geo::Torus*>(&surface)) {
        const double r = torus->minorRadius();
        return r * (torus->majorRadius() * v + r * std::sin(v));
    }
    const auto d = surface.derivatives(0.0, 0.0);
    return d.du.cross(d.dv).length() * v;
}

/// The integral of -F(v) du along a course, F being areaUpTo: a closed one's is the area on its
/// left. By ten-point Gauss-Legendre between its knots, or over parts of it.
double areaAlong(const hz::geo::Surface& surface, const hz::geo::Curve2D& curve, double from,
                 double to, const Vec2& shift) {
    static constexpr std::array<double, 5> kNodes = {0.1488743389816312, 0.4333953941292472,
                                                     0.6794095682990244, 0.8650633666889845,
                                                     0.9739065285171717};
    static constexpr std::array<double, 5> kWeights = {0.2955242247147529, 0.2692667193099963,
                                                       0.2190863625159820, 0.1494513491505806,
                                                       0.0666713443086881};
    std::vector<double> breaks;
    const double lo = std::min(from, to);
    const double hi = std::max(from, to);
    constexpr int kParts = 16;
    for (int i = 0; i <= kParts; ++i) breaks.push_back(lo + (hi - lo) * i / kParts);
    if (const auto* spline = dynamic_cast<const hz::geo::Nurbs2D*>(&curve)) {
        for (const double knot : spline->curve().knots()) {
            if (knot > lo && knot < hi) breaks.push_back(knot);
        }
        std::sort(breaks.begin(), breaks.end());
    }
    double sum = 0.0;
    for (std::size_t i = 0; i + 1 < breaks.size(); ++i) {
        const double middle = 0.5 * (breaks[i] + breaks[i + 1]);
        const double half = 0.5 * (breaks[i + 1] - breaks[i]);
        for (std::size_t k = 0; k < kNodes.size(); ++k) {
            for (const double t : {middle - half * kNodes[k], middle + half * kNodes[k]}) {
                sum -= half * kWeights[k] * areaUpTo(surface, curve.evaluate(t).y + shift.y) *
                       curve.derivative(t, 1).x;
            }
        }
    }
    return to >= from ? sum : -sum;
}

double areaStraight(const hz::geo::Surface& surface, const Vec2& a, const Vec2& b) {
    const hz::geo::Line2D line(a, b);
    return a.x == b.x ? 0.0 : areaAlong(surface, line, 0.0, 1.0, {});
}

Vec2 startOf(const exact::LoopSide& side) {
    return side.course->evaluate(side.from) + side.shift;
}
Vec2 endOf(const exact::LoopSide& side) {
    return side.course->evaluate(side.to) + side.shift;
}

/// The area of @p region, from its loops alone.
double areaOf(const exact::FaceRegion& region) {
    const hz::geo::Surface& surface = *region.source->exactSurface;
    const double periodU = hz::topo::uPeriod(surface);
    const double periodV = hz::topo::vPeriod(surface);
    double area = 0.0;
    for (const exact::RegionLoop& loop : region.loops) {
        for (std::size_t k = 0; k < loop.sides.size(); ++k) {
            const exact::LoopSide& side = loop.sides[k];
            area += areaAlong(surface, *side.course, side.from, side.to, side.shift);
            // Along a pole; elsewhere nothing but a rounding.
            Vec2 next = startOf(loop.sides[(k + 1) % loop.sides.size()]);
            if (k + 1 == loop.sides.size()) {
                next += Vec2(loop.windingU * periodU, loop.windingV * periodV);
            }
            area += areaStraight(surface, endOf(side), next);
        }
    }
    const bool band =
        !region.loops.empty() && (region.loops[0].windingU != 0 || region.loops[0].windingV != 0);
    if (band) {
        const exact::RegionLoop& first = region.loops[0];
        const Vec2 winding(first.windingU * periodU, first.windingV * periodV);
        const Vec2 from = startOf(first.sides.front()) + winding;
        const bool two = region.loops.size() > 1 && region.loops[1].windingU == -first.windingU &&
                         region.loops[1].windingV == -first.windingV;
        const Vec2 to = two ? startOf(region.loops[1].sides.front())
                            : Vec2(from.x, poleOf(surface, first.windingU > 0));
        area +=
            areaStraight(surface, from, to) + areaStraight(surface, to - winding, from - winding);
        if (!two) area += areaStraight(surface, to, to - winding);
    }
    const bool everywhere = std::none_of(region.loops.begin(), region.loops.end(),
                                         [&](const exact::RegionLoop& loop) {
                                             return loop.windingU != 0 || loop.windingV != 0;
                                         }) &&
                            area <= 0.0;
    if (everywhere) {
        const auto v = surface.vRange();
        area += periodU * (areaUpTo(surface, v.max) - areaUpTo(surface, v.min));
    }
    return area;
}

/// The area of @p face as it was before anything divided it.
double areaOf(const exact::FaceDomain& face) {
    const hz::geo::Surface& surface = *face.face->exactSurface;
    double area = 0.0;
    for (const auto& loop : face.loops) {
        for (std::size_t i = 0; i < loop.size(); ++i) {
            area += areaAlong(surface, *loop[i].curve, loop[i].t0, loop[i].t1, loop[i].shift);
            area += areaStraight(surface, loop[i].b, loop[(i + 1) % loop.size()].a);
        }
    }
    return face.face->reversed ? -area : area;
}

/// Two solids with their faces divided.
struct Divided : Sectioned {
    exact::Split one, two;

    Divided(SolidPtr first_, SolidPtr second_) : Sectioned(std::move(first_), std::move(second_)) {
        EXPECT_EQ(sections.problem, "");
        one = exact::split(first, exact::kFirst, imprint, sections, tolerance);
        two = exact::split(second, exact::kSecond, imprint, sections, tolerance);
    }
    const exact::Split& of(int s) const { return s == exact::kFirst ? one : two; }
    /// The regions of the face of solid @p s whose name ends with @p name.
    const exact::FaceSplit& face(int s, const std::string& name) const {
        const exact::Operand& o = solid(s);
        for (std::size_t f = 0; f < o.faces.size(); ++f) {
            const std::string own = exact::nameOf(*o.faces[f].face);
            if (own.size() >= name.size() &&
                own.compare(own.size() - name.size(), name.size(), name) == 0) {
                return of(s).faces[f];
            }
        }
        ADD_FAILURE() << "no face " << name;
        static const exact::FaceSplit none;
        return none;
    }
};

/// The areas of @p face's regions, in order of size.
std::vector<double> areasOf(const exact::FaceSplit& face) {
    std::vector<double> areas;
    for (const auto* regions : {&face.regions, &face.thin}) {
        for (const exact::FaceRegion& region : *regions) areas.push_back(areaOf(region));
    }
    std::sort(areas.begin(), areas.end());
    return areas;
}

void expectAreas(const exact::FaceSplit& face, std::vector<double> expected, double within = 1e-9) {
    std::sort(expected.begin(), expected.end());
    const std::vector<double> areas = areasOf(face);
    ASSERT_EQ(areas.size(), expected.size());
    for (std::size_t i = 0; i < areas.size(); ++i) {
        EXPECT_NEAR(areas[i], expected[i], within * std::max(1.0, expected[i]));
    }
}

/// How far @p p is from the edges of @p region of a division.
double fromEdges(const Sectioned& got, const exact::FaceRegion& region, const Vec3& p) {
    double least = std::numeric_limits<double>::infinity();
    const auto from = [&](const auto& edge) {
        least = std::min(least, exact::nearestOn(*edge.curve, edge.t0, edge.t1, p).distance);
    };
    for (const exact::RegionLoop& loop : region.loops) {
        for (const exact::LoopSide& side : loop.sides) {
            const auto at = static_cast<std::size_t>(side.place);
            if (side.section) {
                from(got.sections.all[at]);
            } else {
                from(got.imprint.pieces[at]);
            }
        }
    }
    return least;
}

/// What holds of every division: the regions of a face are all of it, each piece of the face's
/// edges bounds one of them and each section two, each loop runs on from side to side, a point
/// of the face is in one region, and all of a region is on one side of the other solid.
void expectSound(const Divided& got, std::mt19937& rng, int points) {
    for (const int s : {exact::kFirst, exact::kSecond}) {
        const exact::Split& split = got.of(s);
        ASSERT_EQ(split.problem, "");
        const exact::Operand& own = got.solid(s);
        const exact::Operand& other = got.solid(1 - s);
        ASSERT_EQ(split.faces.size(), own.faces.size());
        std::map<int, int> usesOfSection;
        for (std::size_t f = 0; f < own.faces.size(); ++f) {
            const exact::FaceDomain& face = own.faces[f];
            const hz::geo::Surface& surface = *face.face->exactSurface;
            const std::string name = exact::nameOf(*face.face);
            const exact::FaceSplit& parts = split.faces[f];
            std::vector<const exact::FaceRegion*> all;
            for (const exact::FaceRegion& r : parts.regions) all.push_back(&r);
            for (const exact::FaceRegion& r : parts.thin) all.push_back(&r);
            ASSERT_FALSE(all.empty()) << name;
            // The face's own edges bound it once, its seams and the other solid's edges on it twice
            // or not at all.
            std::map<int, int> uses;
            double area = 0.0;
            for (const exact::FaceRegion* r : all) {
                EXPECT_GT(areaOf(*r), 0.0) << name;
                area += areaOf(*r);
                std::set<std::pair<bool, int>> sides;
                for (const exact::RegionLoop& loop : r->loops) {
                    ASSERT_FALSE(loop.sides.empty());
                    for (std::size_t k = 0; k < loop.sides.size(); ++k) {
                        const exact::LoopSide& side = loop.sides[k];
                        const exact::LoopSide& next = loop.sides[(k + 1) % loop.sides.size()];
                        const auto endsOf = [&](const exact::LoopSide& l) {
                            const auto at = static_cast<std::size_t>(l.place);
                            const int a = l.section ? got.sections.all[at].start
                                                    : got.imprint.pieces[at].start;
                            const int b =
                                l.section ? got.sections.all[at].end : got.imprint.pieces[at].end;
                            return l.forward ? std::make_pair(a, b) : std::make_pair(b, a);
                        };
                        EXPECT_EQ(endsOf(side).second, endsOf(next).first) << name;
                        ++(side.section ? usesOfSection : uses)[side.place];
                        // Its course runs between them too.
                        const auto standsAt = [&](const Vec2& uv, int vertex) {
                            const auto& v = got.imprint.vertices[static_cast<std::size_t>(vertex)];
                            EXPECT_LE((surface.evaluate(uv.x, uv.y) - v.point).length(),
                                      2.0 * std::max(v.tolerance, got.tolerance.linear))
                                << name;
                        };
                        standsAt(startOf(side), endsOf(side).first);
                        standsAt(endOf(side), endsOf(side).second);
                        // What it has on both its sides does not divide it.
                        EXPECT_TRUE(r->undivided || sides.insert({side.section, side.place}).second)
                            << name;
                    }
                }
            }
            std::set<int> border;
            for (const auto& ring : face.rings) {
                for (const hz::topo::HalfEdge* h : ring) {
                    if (h->twin->face == h->face) continue;
                    for (const int e : own.edgesOf[f]) {
                        if (own.edges[static_cast<std::size_t>(e)].edge != h->edge) continue;
                        const auto& pieces =
                            got.imprint
                                .piecesOf[static_cast<std::size_t>(s)][static_cast<std::size_t>(e)];
                        border.insert(pieces.begin(), pieces.end());
                    }
                }
            }
            for (const int p : border) EXPECT_EQ(uses[p], 1) << name << ", piece " << p;
            for (const auto& [p, n] : uses) {
                if (!border.contains(p)) {
                    EXPECT_EQ(n, 2) << name << ", piece " << p;
                }
            }
            const double whole = areaOf(face);
            EXPECT_NEAR(area, whole, 1e-9 * whole) << name;
            // What winding numbers are taken of closes, to the last bit.
            for (const exact::FaceRegion* r : all) {
                std::vector<std::pair<double, double>> from;
                std::vector<std::pair<double, double>> to;
                const auto way = [&](const Vec2& a, const Vec2& b) {
                    from.emplace_back(a.x, a.y);
                    to.emplace_back(b.x, b.y);
                };
                for (const exact::UvPiece& piece : r->outline) way(piece.a, piece.b);
                for (const exact::FaceRegion::Joint& joint : r->joints) {
                    way(joint.from, joint.to);
                    way(joint.backFrom, joint.backTo);
                }
                std::sort(from.begin(), from.end());
                std::sort(to.begin(), to.end());
                EXPECT_EQ(from, to) << name;
            }
            for (const exact::FaceRegion& r : parts.regions) {
                // It may be on the face's seam, which is no edge of a region.
                EXPECT_NE(exact::pointInFace(face, r.uv, got.tolerance.linear),
                          exact::Where::Outside)
                    << name;
                EXPECT_LE((surface.evaluate(r.uv.x, r.uv.y) - r.inside).length(),
                          got.tolerance.linear);
                EXPECT_GT(r.clear, 4.0 * got.tolerance.linear);
                const double clear = fromEdges(got, r, r.inside);
                if (!r.loops.empty()) {
                    EXPECT_EQ(r.clear, clear) << name;
                }
            }
            // Places anywhere on it, and on the ways across its bands, which are no edges.
            std::vector<Vec2> places;
            for (const exact::FaceRegion* r : all) {
                for (const exact::FaceRegion::Joint& joint : r->joints) {
                    for (const double part : {0.1, 0.35, 0.5, 0.8}) {
                        places.push_back(joint.from + (joint.to - joint.from) * part);
                        places.push_back(joint.backFrom + (joint.backTo - joint.backFrom) * part);
                    }
                }
            }
            for (int i = 0; i < points; ++i) {
                const double u = uniform(rng, face.box.u.min, face.box.u.max);
                places.emplace_back(u, uniform(rng, face.box.v.min, face.box.v.max));
            }
            for (const Vec2& uv : places) {
                const exact::Where where = exact::pointInFace(face, uv, got.tolerance.linear);
                if (where == exact::Where::On) continue;
                // On an edge between two regions it may be in either, or both, or neither.
                const Vec3 p = surface.evaluate(uv.x, uv.y);
                if (std::any_of(all.begin(), all.end(), [&](const exact::FaceRegion* r) {
                        return fromEdges(got, *r, p) <= 4.0 * got.tolerance.linear;
                    })) {
                    continue;
                }
                std::vector<const exact::FaceRegion*> in;
                for (const exact::FaceRegion* r : all) {
                    if (exact::holds(*r, surface, uv)) in.push_back(r);
                }
                ASSERT_EQ(in.size(), where == exact::Where::Inside ? 1u : 0u)
                    << name << " at " << uv.x << ", " << uv.y;
                if (in.empty() || in.front()->clear == 0.0) continue;
                const exact::Probed here = exact::pointInSolid(other, p, got.tolerance);
                const exact::Probed there =
                    exact::pointInSolid(other, in.front()->inside, got.tolerance);
                if (here.where == exact::Where::On || there.where == exact::Where::On) continue;
                EXPECT_EQ(here.where, there.where) << name << " at " << uv.x << ", " << uv.y;
            }
        }
        for (std::size_t k = 0; k < got.sections.all.size(); ++k) {
            EXPECT_EQ(usesOfSection[static_cast<int>(k)], 2) << "section " << k;
        }
    }
}

void expectSound(const Divided& got) {
    std::mt19937 rng(7);
    expectSound(got, rng, 60);
}

TEST(ExactBooleanSplit, AHoleInAFace) {
    // A plate 20 x 20 x 10 with a pin of radius 4 through it, 5 proud at each end.
    const Divided got(block({-10, -10, 0}, {10, 10, 10}), pin({0, 0, -5}, 4.0, 20.0));
    expectSound(got);
    int divided = 0;
    for (const exact::FaceSplit& face : got.one.faces) {
        if (face.regions.size() == 1) {
            EXPECT_TRUE(face.regions[0].undivided);
            continue;
        }
        ++divided;
        expectAreas(face, {16.0 * kPi, 400.0 - 16.0 * kPi});
        for (const exact::FaceRegion& r : face.regions) {
            const bool hole = areaOf(r) > 100.0;
            EXPECT_EQ(r.loops.size(), hole ? 2u : 1u);
            EXPECT_FALSE(r.undivided);
        }
    }
    EXPECT_EQ(divided, 2);
    expectAreas(got.face(exact::kSecond, "side"), {40.0 * kPi, 80.0 * kPi, 40.0 * kPi});
}

TEST(ExactBooleanSplit, AFaceInTwo) {
    // The second block takes the corner x > 12 of the first, and stands proud of it all round.
    const Divided got(block({0, 0, 0}, {20, 10, 5}), block({12, -1, -1}, {30, 11, 6}));
    expectSound(got);
    std::vector<std::size_t> counts;
    for (const exact::FaceSplit& face : got.one.faces) counts.push_back(face.regions.size());
    std::sort(counts.begin(), counts.end());
    EXPECT_EQ(counts, (std::vector<std::size_t>{1, 1, 2, 2, 2, 2}));
}

/// The part of a cylinder of radius @p big within a cylinder of radius @p small that crosses its
/// axis squarely, on one side.
double patchArea(double big, double small) {
    double sum = 0.0;
    constexpr int kSteps = 20000;
    for (int i = 0; i < kSteps; ++i) {
        const double turn = -0.5 * kPi + kPi * (i + 0.5) / kSteps;
        const double y = small * std::sin(turn);
        sum += 2.0 * small * std::cos(turn) * big / std::sqrt(big * big - y * y) * small *
               std::cos(turn) * kPi / kSteps;
    }
    return sum;
}

/// A rod of radius 5 crossed by one of radius 3, the first one's seam @p degrees from the other's
/// axis.
void expectCrossedRod(double degrees) {
    SCOPED_TRACE(degrees);
    const double turn = degrees * kPi / 180.0;
    const Divided got(pin({0, 0, -10}, 5.0, 20.0, {std::cos(turn), std::sin(turn), 0.0}),
                      rod({-10, 0, 0}, {10, 0, 0}, 3.0, {0, 0.6, 0.8}));
    expectSound(got);
    const exact::FaceSplit& side = got.face(exact::kFirst, "side");
    const double patch = patchArea(5.0, 3.0);
    // The curves are fitted to within the tolerance, and an area moves by that over their length.
    expectAreas(side, {patch, patch, 200.0 * kPi - 2.0 * patch}, 1e-8);
    ASSERT_EQ(side.regions.size(), 3u);
    for (const exact::FaceRegion& r : side.regions) {
        const bool band = areaOf(r) > 100.0;
        ASSERT_EQ(r.loops.size(), band ? 4u : 1u);
        for (std::size_t l = 0; l < r.loops.size(); ++l) {
            EXPECT_EQ(r.loops[l].windingU,
                      band && l < 2 ? (l == 0 ? r.loops[0].windingU : -r.loops[0].windingU) : 0);
            for (const exact::LoopSide& s : r.loops[l].sides) {
                if (s.section) continue;
                // A rim, not the seam: both its ends are at one height.
                const exact::EdgePiece& piece =
                    got.imprint.pieces[static_cast<std::size_t>(s.place)];
                EXPECT_EQ(got.vertex(piece.start).point.z, got.vertex(piece.end).point.z);
            }
        }
        EXPECT_EQ(std::abs(r.loops[0].windingU), band ? 1 : 0);
    }
}

TEST(ExactBooleanSplit, AHoleAcrossASeam) {
    expectCrossedRod(0.0);
}

TEST(ExactBooleanSplit, AHoleTangentToASeam) {
    // The seam's line touches the hole at one point: 3 off the crossing rod's axis.
    expectCrossedRod(std::asin(0.6) * 180.0 / kPi);
}

TEST(ExactBooleanSplit, AHoleAwayFromTheSeam) {
    expectCrossedRod(90.0);
}

TEST(ExactBooleanSplit, ABandCutAcross) {
    // Squarely.
    const Divided square(pin({0, 0, 0}, 5.0, 20.0), block({-10, -10, 7}, {10, 10, 30}));
    expectSound(square);
    expectAreas(square.face(exact::kFirst, "side"), {70.0 * kPi, 130.0 * kPi});
    // At 30 degrees through the middle of its axis: half each way.
    const hz::geo::Frame slant =
        hz::geo::Frame::fromAxis({0, 0, 10}, {std::sin(kPi / 6.0), 0, std::cos(kPi / 6.0)},
                                 {std::cos(kPi / 6.0), 0, -std::sin(kPi / 6.0)});
    hz::geo::Frame corner = slant;
    corner.origin = slant.origin - slant.x * 20.0 - slant.y * 20.0;
    const Divided slanted(pin({0, 0, 0}, 5.0, 20.0), exact::makeBox(corner, 40.0, 40.0, 40.0));
    expectSound(slanted);
    expectAreas(slanted.face(exact::kFirst, "side"), {100.0 * kPi, 100.0 * kPi});
    // Along its axis, 3 off it.
    const Divided along(pin({0, 0, 0}, 5.0, 20.0), block({3, -10, -5}, {10, 10, 30}));
    expectSound(along);
    const double turn = 2.0 * std::acos(0.6);
    expectAreas(along.face(exact::kFirst, "side"), {100.0 * turn, 100.0 * (2.0 * kPi - turn)});
}

TEST(ExactBooleanSplit, ACutAlongTheSeam) {
    // A plane through the axis and the seam: the seam's line divides the side though it is an edge
    // of it, so it is kept, and once.
    const Divided got(pin({0, 0, 0}, 5.0, 20.0), block({-10, 0, -5}, {10, 10, 30}));
    expectSound(got);
    const exact::FaceSplit& side = got.face(exact::kFirst, "side");
    expectAreas(side, {100.0 * kPi, 100.0 * kPi});
    ASSERT_EQ(side.regions.size(), 2u);
    for (const exact::FaceRegion& r : side.regions) {
        ASSERT_EQ(r.loops.size(), 1u);
        EXPECT_EQ(r.loops[0].sides.size(), 4u);
        EXPECT_EQ(r.loops[0].windingU, 0);
    }
}

TEST(ExactBooleanSplit, ATouchAlongTheSeamDividesNothing) {
    // The plane touches the rod along its seam: the line is an edge of the rod's side, and lies on
    // the block's face, and divides neither.
    const Divided got(pin({0, 0, 0}, 5.0, 20.0), block({5, -10, -5}, {20, 10, 30}));
    expectSound(got);
    for (const int s : {exact::kFirst, exact::kSecond}) {
        for (const exact::FaceSplit& face : got.of(s).faces) {
            ASSERT_EQ(face.regions.size(), 1u);
            EXPECT_TRUE(face.regions[0].undivided);
        }
    }
}

TEST(ExactBooleanSplit, ARingCutFourWays) {
    const auto ring = [] { return exact::makeTorus(frameAt({0, 0, 0}), 10.0, 3.0); };
    const double all = 4.0 * kPi * kPi * 30.0;
    // By its equator: the outer and inner circles of it.
    const Divided equator(ring(), block({-20, -20, 0}, {20, 20, 10}));
    expectSound(equator);
    expectAreas(equator.one.faces[0], {0.5 * all, 0.5 * all});
    // By a plane through its axis.
    const Divided through(ring(), block({-20, 0, -10}, {20, 20, 10}));
    expectSound(through);
    expectAreas(through.one.faces[0], {0.5 * all, 0.5 * all});
    // By one 9 off its axis, which passes through one side of the tube: one closed curve.
    const Divided offset(ring(), block({9, -20, -10}, {20, 20, 10}));
    expectSound(offset);
    EXPECT_EQ(offset.one.faces[0].regions.size(), 2u);
    // By a bore of radius 1 down through the tube: two small holes.
    const Divided bored(ring(), pin({10, 0, -10}, 1.0, 20.0));
    expectSound(bored);
    const exact::FaceSplit& skin = bored.one.faces[0];
    ASSERT_EQ(skin.regions.size(), 3u);
    int everywhere = 0;
    for (const exact::FaceRegion& r : skin.regions) {
        everywhere += r.everywhere ? 1 : 0;
        EXPECT_EQ(r.loops.size(), r.everywhere ? 2u : 1u);
    }
    EXPECT_EQ(everywhere, 1);
}

TEST(ExactBooleanSplit, ARingTouchedAllRound) {
    // A drum standing on a ring, whose rim lies along the circle of the ring's crown: the ring's
    // face has it on one side all round, and it divides nothing. And one with a rim for its foot
    // that lies along the ring's equator, which it cuts by its base.
    const auto ring = [] { return exact::makeTorus(frameAt({0, 0, 0}), 10.0, 3.0); };
    const Divided stood(ring(), pin({0, 0, 3}, 10.0, 5.0));
    expectSound(stood);
    ASSERT_EQ(stood.one.faces[0].regions.size(), 1u);
    EXPECT_TRUE(stood.one.faces[0].regions[0].undivided);
    bool lies = false;
    for (const exact::EdgePiece& piece : stood.imprint.pieces) {
        for (const auto& on : piece.lyingOn) lies = lies || on.solid == exact::kFirst;
    }
    EXPECT_TRUE(lies);
    const Divided around(ring(), pin({0, 0, 0}, 13.0, 5.0));
    expectSound(around);
}

TEST(ExactBooleanSplit, ABallCutByABore) {
    // Viviani's: the curve crosses itself where the bore touches the ball, so two parts of the
    // ball meet at a point. The ball has 4 (pi/2 - 1) r^2 within the bore, the bore 4 r^2 within
    // the ball.
    const Divided got(exact::makeSphere(frameAt({0, 0, 0}), 10.0), pin({5, 0, -20}, 5.0, 40.0));
    expectSound(got);
    const double lobe = 100.0 * (kPi - 2.0);
    expectAreas(got.one.faces[0], {lobe, lobe, 400.0 * kPi - 2.0 * lobe}, 1e-7);
    const std::vector<double> bore = areasOf(got.face(exact::kSecond, "side"));
    ASSERT_GE(bore.size(), 2u);
    EXPECT_NEAR(bore.front(), 400.0, 1e-4);
}

/// A face with sections made by hand on it.
struct OnAFace {
    SolidPtr solid;
    SolidPtr far = block({100, 100, 100}, {101, 101, 101});
    hz::math::ModelTolerance tolerance = toleranceOf(*solid, *solid);
    exact::Operand first = exact::prepare(*solid, tolerance);
    exact::Operand second = exact::prepare(*far, tolerance);
    exact::Imprint imprint;
    exact::Sections sections;
    std::size_t top = 0;

    /// The face of @p solid_ that is wholly above @p level, or its only one, with its edges cut at
    /// the places @p also.
    OnAFace(SolidPtr solid_, double level, const std::vector<Vec3>& also)
        : solid(std::move(solid_)) {
        imprint = exact::imprint(first, second, tolerance, also);
        EXPECT_EQ(imprint.problem, "");
        for (std::size_t f = 0; f < first.faces.size(); ++f) {
            if (first.faces[f].bounds.min().z > level) top = f;
        }
    }
    int vertexAt(const Vec3& p) {
        for (std::size_t v = 0; v < imprint.vertices.size(); ++v) {
            if ((imprint.vertices[v].point - p).length() < 1e-9) return static_cast<int>(v);
        }
        imprint.vertices.push_back({p, 0.0});
        return static_cast<int>(imprint.vertices.size()) - 1;
    }
    void add(const std::shared_ptr<const hz::geo::Curve3>& curve, double t0, double t1) {
        exact::Section s;
        s.curve = curve;
        s.t0 = t0;
        s.t1 = t1;
        s.start = vertexAt(curve->evaluate(t0));
        s.end = vertexAt(curve->evaluate(t1));
        s.faceA = top;
        s.faceB = 0;
        s.onA = hz::geo::pcurveOn(*first.faces[top].face->exactSurface, *curve, t0, t1,
                                  tolerance.linear);
        EXPECT_EQ(s.onA.problem, "");
        sections.all.push_back(s);
    }
    /// A circle about @p centre from its place at @p turn, counter-clockwise from above or not.
    void circle(const Vec3& centre, double radius, double turn, bool ccw = true) {
        const hz::geo::Frame f = hz::geo::Frame::fromAxis(centre, {0, 0, ccw ? 1.0 : -1.0},
                                                          {std::cos(turn), std::sin(turn), 0.0});
        add(std::make_shared<hz::geo::CircleCurve>(f, radius), 0.0, 2.0 * kPi);
    }
    void line(const Vec3& from, const Vec3& to) {
        add(std::make_shared<hz::geo::LineCurve>(from, to - from), 0.0, (to - from).length());
    }
    /// The circle about @p axis through @p from, from there or on to @p to only, @p way or back.
    void arc(const Vec3& centre, const Vec3& axis, const Vec3& from, const Vec3& to, bool way) {
        const hz::geo::Frame f = hz::geo::Frame::fromAxis(centre, axis, from - centre);
        const double x = (to - centre).dot(f.x);
        const double turn = std::atan2((to - centre).dot(f.y), x);
        const double end = (to - from).length() == 0.0 ? 2.0 * kPi
                           : turn > 0.0                ? turn
                                                       : turn + 2.0 * kPi;
        const double radius = (from - centre).length();
        if (way) {
            add(std::make_shared<hz::geo::CircleCurve>(f, radius), 0.0, end);
            return;
        }
        const hz::geo::Frame back = hz::geo::Frame::fromAxis(centre, axis * -1.0, to - centre);
        add(std::make_shared<hz::geo::CircleCurve>(back, radius), 0.0, end);
    }
    exact::FaceSplit split(const std::string& problem = "") const {
        const exact::Split all = exact::split(first, exact::kFirst, imprint, sections, tolerance);
        if (problem.empty()) {
            EXPECT_EQ(all.problem, "");
        } else {
            EXPECT_NE(all.problem.find(problem), std::string::npos) << all.problem;
        }
        return all.faces[top];
    }
};

/// A plate's top.
struct OnAPlate : OnAFace {
    explicit OnAPlate(const std::vector<Vec3>& also = {})
        : OnAFace(block({-10, -10, -1}, {10, 10, 0}), -0.5, also) {}
};

/// A ball of radius 5 about the origin, whose poles are above and below that.
struct OnABall : OnAFace {
    OnABall() : OnAFace(exact::makeSphere(frameAt({0, 0, 0}), 5.0), -10.0, {}) {}
};

TEST(ExactBooleanSplit, EdgesThatLeaveTogether) {
    // A line across the plate and two circles that touch it, and each other, at one place: both on
    // one side of it, or one on each. In every order, and run every way.
    for (const bool sameSide : {true, false}) {
        std::array<int, 4> order = {0, 1, 2, 3};
        do {
            for (int ways = 0; ways < 16; ++ways) {
                OnAPlate plate({{-10, 0, 0}, {10, 0, 0}});
                for (const int what : order) {
                    const bool way = ((ways >> what) & 1) != 0;
                    if (what == 0) {
                        way ? plate.line({-10, 0, 0}, {0, 0, 0})
                            : plate.line({0, 0, 0}, {-10, 0, 0});
                    } else if (what == 1) {
                        way ? plate.line({10, 0, 0}, {0, 0, 0}) : plate.line({0, 0, 0}, {10, 0, 0});
                    } else if (what == 2) {
                        plate.circle({0, 2, 0}, 2.0, -0.5 * kPi, way);
                    } else if (sameSide) {
                        plate.circle({0, 3, 0}, 3.0, -0.5 * kPi, way);
                    } else {
                        plate.circle({0, -3, 0}, 3.0, 0.5 * kPi, way);
                    }
                }
                if (sameSide) {
                    expectAreas(plate.split(), {200.0, 4.0 * kPi, 5.0 * kPi, 200.0 - 9.0 * kPi});
                } else {
                    expectAreas(plate.split(),
                                {4.0 * kPi, 200.0 - 4.0 * kPi, 9.0 * kPi, 200.0 - 9.0 * kPi});
                }
            }
        } while (std::next_permutation(order.begin(), order.end()));
    }
}

/// The area of a ball of radius 5 within a circle of radius @p r on it.
double capArea(double r) {
    return 2.0 * kPi * 5.0 * (5.0 - std::sqrt(25.0 - r * r));
}

/// The upper half of such a ball, on its base.
struct OnADome : OnAFace {
    static SolidPtr dome() {
        Profile profile;
        profile.push_back(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(5, 0)));
        profile.push_back(std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, 0.0, 0.5 * kPi));
        profile.push_back(std::make_shared<hz::draft::DraftLine>(Vec2(0, 5), Vec2(0, 0)));
        std::string why;
        const hz::draft::SketchPlane plane({0, 0, 0}, {0, -1, 0}, {1, 0, 0});
        SolidPtr made = hz::model::exact::revolve(profile, plane, {0, 0, 0}, {0, 0, 1}, 2.0 * kPi,
                                                  "dome", &why);
        EXPECT_NE(made, nullptr) << why;
        return made;
    }
    OnADome() : OnAFace(dome(), 100.0, {}) {
        for (std::size_t f = 0; f < first.faces.size(); ++f) {
            if (first.faces[f].face->exactSurface->kind() == SurfaceKind::Sphere) top = f;
        }
    }
};

TEST(ExactBooleanSplit, WhatTouchesADomesPole) {
    // A circle through the pole of a dome, begun there; two that touch each other there, on one
    // side of it or on both.
    const Vec3 pole(0, 0, 5);
    const auto centre = [](double r) {
        const double half = std::asin(std::abs(r) / 5.0);
        return Vec3(std::copysign(std::sin(half), r), 0, std::cos(half)) * (5.0 * std::cos(half));
    };
    const double all = 50.0 * kPi;
    for (int ways = 0; ways < 8; ++ways) {
        SCOPED_TRACE(ways);
        const bool one = (ways & 1) != 0;
        const bool two = (ways & 2) != 0;
        const double other = (ways & 4) != 0 ? 1.0 : -1.0;
        OnADome single;
        single.arc(centre(2.0), centre(2.0), pole, pole, one);
        expectAreas(single.split(), {capArea(2.0), all - capArea(2.0)}, 1e-6);
        OnADome both;
        both.arc(centre(2.0), centre(2.0), pole, pole, one);
        both.arc(centre(other), centre(other), pole, pole, two);
        expectAreas(both.split(),
                    other > 0.0 ? std::vector<double>{capArea(1.0), capArea(2.0) - capArea(1.0),
                                                      all - capArea(2.0)}
                                : std::vector<double>{capArea(1.0), capArea(2.0),
                                                      all - capArea(2.0) - capArea(1.0)},
                    1e-6);
    }
}

TEST(ExactBooleanSplit, EdgesThatLeaveAPoleTogether) {
    // Circles on a ball through its pole that touch each other there: they leave it along one
    // meridian, where how far they turn round it is nothing or a whole turn.
    const Vec3 pole(0, 0, 5);
    const auto centre = [](double r) {
        // Of a circle through the pole, its plane tilted about the y axis.
        const double half = std::asin(r / 5.0);
        return Vec3(std::sin(half), 0, std::cos(half)) * (5.0 * std::cos(half));
    };
    for (int ways = 0; ways < 8; ++ways) {
        SCOPED_TRACE(ways);
        const bool one = (ways & 1) != 0;
        const bool two = (ways & 2) != 0;
        const bool swapped = (ways & 4) != 0;
        OnABall ball;
        for (const bool small : {!swapped, swapped}) {
            const Vec3 c = centre(small ? 1.0 : 2.0);
            ball.arc(c, c, pole, pole, small ? one : two);
        }
        expectAreas(ball.split(),
                    {capArea(1.0), capArea(2.0) - capArea(1.0), 100.0 * kPi - capArea(2.0)}, 1e-6);
    }
}

TEST(ExactBooleanSplit, ACuspAtAPole) {
    // Two of those circles only as far as a third that crosses both: what is between them comes to
    // a point at the pole, and what is outside goes all the way round it but for nothing.
    const Vec3 pole(0, 0, 5);
    // Each in a plane through the pole and along y there.
    const auto place = [](double tilt, double turn) {
        // On the circle in the plane through the pole that holds y and is tilted by @p tilt from
        // the level one, @p turn round it from the pole.
        const Vec3 normal(std::sin(tilt), 0, std::cos(tilt));
        const Vec3 c = normal * (5.0 * std::cos(tilt));
        const double r = 5.0 * std::sin(tilt);
        const Vec3 x = (Vec3(0, 0, 5) - c) * (1.0 / r);
        const Vec3 y = normal.cross(x);
        return std::make_pair(c, c + (x * std::cos(turn) + y * std::sin(turn)) * r);
    };
    double area = 0.0;
    // With the courses' ends at the pole turned by a hair, either way: they are at one place there
    // whatever their u, which is known no better.
    for (const double hair : {0.0, 1e-5, -1e-5}) {
        for (int ways = 0; ways < 96; ++ways) {
            SCOPED_TRACE(std::to_string(hair) + ", " + std::to_string(ways));
            const auto [c1, end1] = place(0.3, 1.2);
            const auto [c2, end2] = place(0.6, 0.6);
            // Of the plane through the ball's middle and both ends, the short way.
            const Vec3 across = end1.cross(end2);
            std::array<int, 3> order = {0, 1, 2};
            for (int k = 0; k < ways % 48 / 8; ++k) {
                std::next_permutation(order.begin(), order.end());
            }
            const bool whole = ways < 48;
            OnAFace ball = whole ? static_cast<OnAFace>(OnABall()) : OnADome();
            for (const int what : order) {
                const bool way = ((ways >> what) & 1) != 0;
                if (what == 2) {
                    ball.arc({0, 0, 0}, across, end1, end2, way);
                    continue;
                }
                const Vec3& c = what == 0 ? c1 : c2;
                ball.arc(c, c, pole, what == 0 ? end1 : end2, way);
                auto& course = ball.sections.all.back().onA.curve;
                const auto& fitted = dynamic_cast<const hz::geo::Nurbs2D&>(*course).curve();
                std::vector<Vec2> points;
                for (const Vec3& p : fitted.controlPoints()) points.emplace_back(p.x, p.y);
                (way ? points.front() : points.back()).x += what == 0 ? hair : -hair;
                course = std::make_shared<hz::geo::Nurbs2D>(points, fitted.weights(),
                                                            fitted.knots(), fitted.degree());
            }
            const std::vector<double> areas = areasOf(ball.split());
            ASSERT_EQ(areas.size(), 2u);
            EXPECT_NEAR(areas[0] + areas[1], (whole ? 100.0 : 50.0) * kPi, 1e-6);
            // Less than the lesser cap, and the same however it is made.
            EXPECT_GT(areas[0], 0.1);
            EXPECT_LT(areas[0], capArea(5.0 * std::sin(0.6)));
            if (area == 0.0) area = areas[0];
            EXPECT_NEAR(areas[0], area, 1e-6);
        }
    }
}

TEST(ExactBooleanSplit, ALensNeverClear) {
    // A curve that leaves a line along it, stands off it by less than what tells two apart, and
    // comes back along it; the line goes on to the border both ways.
    for (const double side : {1.0, -1.0}) {
        for (int ways = 0; ways < 8; ++ways) {
            SCOPED_TRACE(std::to_string(side) + ", " + std::to_string(ways));
            OnAPlate plate({{-10, 0, 0}, {10, 0, 0}});
            const double off = side * 4.0 * plate.tolerance.linear;  // 1.5 at the middle
            const auto lens = [&] {
                const double way = (ways & 1) != 0 ? 1.0 : -1.0;
                plate.add(std::make_shared<hz::geo::NurbsCurve>(
                              std::vector<Vec3>{{-4.0 * way, 0, 0},
                                                {-2.0 * way, 0, 0},
                                                {0, off, 0},
                                                {2.0 * way, 0, 0},
                                                {4.0 * way, 0, 0}},
                              std::vector<double>(5, 1.0),
                              std::vector<double>{0, 0, 0, 0, 0, 1, 1, 1, 1, 1}, 4),
                          0.0, 1.0);
            };
            if ((ways & 2) != 0) lens();
            plate.line({-10, 0, 0}, {-4, 0, 0});
            (ways & 4) != 0 ? plate.line({-4, 0, 0}, {4, 0, 0}) : plate.line({4, 0, 0}, {-4, 0, 0});
            plate.line({4, 0, 0}, {10, 0, 0});
            if ((ways & 2) == 0) lens();
            const exact::FaceSplit top = plate.split();
            ASSERT_EQ(top.thin.size(), 1u);
            EXPECT_EQ(top.thin[0].loops.front().sides.size(), 2u);
            EXPECT_EQ(top.regions.size(), 2u);
        }
    }
}

TEST(ExactBooleanSplit, AShortEdgeBesideALongOne) {
    // One that leaves a line at less than a tenth of a radian and ends, a few tolerances on,
    // before it is clear of it; above the line or below it.
    for (const double side : {1.0, -1.0}) {
        for (const bool shortFirst : {true, false}) {
            SCOPED_TRACE(std::to_string(side) + ", " + std::to_string(shortFirst));
            const double y = side * 10.0;
            OnAPlate plate({{-10, 0, 0}, {10, 0, 0}, {0, y, 0}});
            const double t = plate.tolerance.linear;
            const Vec3 end(6.0 * t, side * 0.4 * t, 0);
            const auto shortOne = [&] {
                plate.line({0, 0, 0}, end);
                plate.line(end, {0, y, 0});
            };
            if (shortFirst) shortOne();
            plate.line({-10, 0, 0}, {0, 0, 0});
            plate.line({0, 0, 0}, {10, 0, 0});
            if (!shortFirst) shortOne();
            expectAreas(plate.split(), {200.0, 100.0, 100.0}, 1e-4);
        }
    }
}

TEST(ExactBooleanSplit, AnEdgeWithACrookedEnd) {
    // One that sets out from a line the wrong way, by less than the tolerance, before it goes the
    // way it goes, as a fitted curve may where the surfaces it is of touch.
    for (const double side : {1.0, -1.0}) {
        for (const bool from : {true, false}) {
            SCOPED_TRACE(std::to_string(side) + ", " + std::to_string(from));
            OnAPlate plate({{-10, 0, 0}, {10, 0, 0}, {10, 5.0 * side, 0}});
            const double t = plate.tolerance.linear;
            std::vector<Vec3> points = {
                {0, 0, 0}, {-0.4 * t, -0.4 * t * side, 0}, {10, 5.0 * side, 0}};
            if (!from) std::reverse(points.begin(), points.end());
            const double kink = from ? 1e-7 : 1.0 - 1e-7;
            plate.line({-10, 0, 0}, {0, 0, 0});
            plate.line({0, 0, 0}, {10, 0, 0});
            plate.add(
                std::make_shared<hz::geo::NurbsCurve>(points, std::vector<double>(3, 1.0),
                                                      std::vector<double>{0, 0, kink, 1, 1}, 1),
                0.0, 1.0);
            expectAreas(plate.split(), {200.0, 25.0, 175.0}, 1e-6);
        }
    }
}

TEST(ExactBooleanSplit, AWheelInAFace) {
    // A circle of two arcs and a chord, whichever way it is turned: the plate round them has them
    // for a hole, and neither half of them has.
    for (int i = 0; i < 300; ++i) {
        SCOPED_TRACE(i);
        const double turn = 0.0217 * i;
        const Vec3 centre(0.013 * i, -0.007 * i, 0);
        const auto on = [&](double angle) {
            return centre + Vec3(std::cos(turn + angle), std::sin(turn + angle), 0) * 3.0;
        };
        OnAPlate plate;
        const Vec3 up(0, 0, 1);
        plate.arc(centre, up, on(0.0), on(2.0), (i & 1) != 0);
        plate.arc(centre, up, on(2.0), on(0.0), (i & 2) != 0);
        (i & 4) != 0 ? plate.line(on(0.0), on(2.0)) : plate.line(on(2.0), on(0.0));
        const double half = 4.5 * (2.0 - std::sin(2.0));
        expectAreas(plate.split(), {half, 9.0 * kPi - half, 400.0 - 9.0 * kPi});
    }
}

TEST(ExactBooleanSplit, ACrescent) {
    // Between two circles that touch at one place, and nowhere wider than a hundredth of them, or
    // far less; the outer one cut unevenly.
    for (const double width : {0.1, 0.01, 0.001, 1e-4}) {
        SCOPED_TRACE(width);
        OnAPlate plate;
        const Vec3 up(0, 0, 1);
        const auto on = [](double turn) { return Vec3(5 * std::cos(turn), 5 * std::sin(turn), 0); };
        plate.arc({0, 0, 0}, up, on(kPi), on(1.0), true);
        plate.arc({0, 0, 0}, up, on(1.0), on(1.7), true);
        plate.arc({0, 0, 0}, up, on(1.7), on(kPi), true);
        const double inner = 5.0 - 0.5 * width;
        plate.circle({-0.5 * width, 0, 0}, inner, kPi);
        const exact::FaceSplit top = plate.split();
        ASSERT_EQ(top.regions.size(), 3u);
        expectAreas(top, {400.0 - 25.0 * kPi, inner * inner * kPi, (25.0 - inner * inner) * kPi});
        int between = 0;
        for (const exact::FaceRegion& r : top.regions) {
            const double fromInner = (r.inside - Vec3(-0.5 * width, 0, 0)).length() - inner;
            const double fromOuter = 5.0 - r.inside.length();
            if (fromInner > 0.0 && fromOuter > 0.0) {
                ++between;
                EXPECT_GT(r.clear, 0.4 * width);
            }
        }
        EXPECT_EQ(between, 1);
    }
}

TEST(ExactBooleanSplit, ARoomAtTheEndOfACorridor) {
    // Too narrow all along its many sides to have a place well inside, but for a room at the end
    // of it with a few.
    OnAPlate plate;
    const double narrow = 3.0 * plate.tolerance.linear;
    std::vector<Vec3> corners;
    for (int i = 0; i < 33; ++i) corners.emplace_back(-9.0 + 14.0 * i / 33, 0, 0);
    for (const Vec3& p :
         {Vec3(5, 0, 0), Vec3(5, -2, 0), Vec3(8, -2, 0), Vec3(8, 2, 0), Vec3(5, 2, 0)}) {
        corners.push_back(p);
    }
    for (int i = 0; i < 47; ++i) {
        const double part = i / 47.0;
        corners.emplace_back(5.0 - 14.0 * part, narrow * (1.0 - part), 0);
    }
    for (std::size_t i = 0; i < corners.size(); ++i) {
        plate.line(corners[i], corners[(i + 1) % corners.size()]);
    }
    const exact::FaceSplit top = plate.split();
    EXPECT_TRUE(top.thin.empty());
    ASSERT_EQ(top.regions.size(), 2u);
    expectAreas(top, {12.0, 388.0}, 1e-5);
    EXPECT_GT(top.regions[1].inside.x, 5.0);
    EXPECT_LT(std::abs(top.regions[1].inside.y), 2.0);
}

TEST(ExactBooleanSplit, WhatCannotBeOrderedIsRefused) {
    // Two circles that cross at a corner, and again where no corner is.
    OnAPlate crossed;
    crossed.circle({0, 0, 0}, 3.0, 0.0);
    crossed.circle({3, 3, 0}, 3.0, -0.5 * kPi);
    crossed.split("cannot be told");
    // A curve that runs outside the face.
    OnAPlate outside({{10, 2, 0}, {10, -2, 0}});
    outside.arc({10, 0, 0}, {0, 0, 1}, {10, -2, 0}, {10, 2, 0}, true);
    outside.split("do not close round it");
}

TEST(ExactBooleanSplit, AFaceThatPointsIntoItsSurface) {
    // A ring with a channel inside it, whose walls and rims face against their surfaces, cut by a
    // pin, and by nothing that reaches it.
    const auto ring = [] {
        Profile profile;
        addLoop(profile, {{4, -3}, {10, -3}, {10, 3}, {4, 3}});
        addLoop(profile, {{6, -1}, {8, -1}, {8, 1}, {6, 1}});
        std::string why;
        SolidPtr made = hz::model::exact::revolve(profile, hz::draft::SketchPlane(), Vec3(0, 0, 0),
                                                  Vec3(0, 1, 0), 2.0 * kPi, "r", &why);
        EXPECT_NE(made, nullptr) << why;
        return made;
    };
    const Divided cut(ring(), rod({7, -10, 0}, {7, 10, 0}, 0.5, {1, 0, 0}));
    expectSound(cut);
    const Divided whole(ring(), block({-1, -1, -1}, {1, 1, 1}));
    expectSound(whole);
    int against = 0;
    for (const exact::FaceSplit& face : whole.one.faces) {
        ASSERT_EQ(face.regions.size(), 1u);
        EXPECT_TRUE(face.regions[0].undivided);
        against += face.regions[0].source->reversed ? 1 : 0;
    }
    EXPECT_GT(against, 0);
}

TEST(ExactBooleanSplit, ACourseAtItsOwnPace) {
    // Edges whose courses on the plate run unevenly, as a file's may: slower and slower, or the
    // other way, along the same lines.
    SolidPtr plate = block({-10, -10, -1}, {10, 10, 0});
    int turned = 0;
    for (const hz::topo::Edge& edge : plate->edges()) {
        for (hz::topo::HalfEdge* h : {edge.halfEdge, edge.halfEdge->twin}) {
            const Vec2 a = h->pcurve->evaluate(h->pcurveStart);
            const Vec2 b = h->pcurve->evaluate(h->pcurveEnd);
            const double slow = turned++ % 2 == 0 ? 0.1 : 0.9;
            h->pcurve = std::make_shared<hz::geo::Nurbs2D>(
                std::vector<Vec2>{a, a + (b - a) * slow, b}, std::vector<double>(3, 1.0),
                std::vector<double>{0, 0, 0, 1, 1, 1}, 2);
            h->pcurveStart = 0.0;
            h->pcurveEnd = 1.0;
        }
    }
    EXPECT_EQ(turned, 24);
    const Divided got(std::move(plate), block({-20, -5, -5}, {4, 7, 5}));
    expectSound(got);
    expectAreas(got.face(exact::kFirst, "top"), {14.0 * 12.0, 400.0 - 14.0 * 12.0});
}

TEST(ExactBooleanSplit, NestedHoles) {
    // Rings within rings, and two more side by side in the innermost.
    OnAPlate plate;
    plate.circle({0, 0, 0}, 9.0, 0.3);
    plate.circle({0, 0, 0}, 5.0, 1.0, false);
    plate.circle({0, 0, 0}, 7.0, 2.0);
    plate.circle({2, 0, 0}, 1.0, 2.5);
    plate.circle({-2, 0, 0}, 1.5, -1.0, false);
    const exact::FaceSplit top = plate.split();
    expectAreas(top, {400.0 - 81.0 * kPi, 32.0 * kPi, 24.0 * kPi, 21.75 * kPi, kPi, 2.25 * kPi});
    for (const exact::FaceRegion& r : top.regions) {
        const double area = areaOf(r);
        const bool innermost = std::abs(area - 21.75 * kPi) < 1e-6;
        const bool disc = area < 8.0;
        EXPECT_EQ(r.loops.size(), innermost ? 3u : (disc ? 1u : 2u)) << area;
    }
    // In the order of the boxes round them, the plate's first: what is within a ring moves it not.
    const std::vector<double> inOrder = {400.0 - 81.0 * kPi, 32.0 * kPi, 24.0 * kPi,
                                         21.75 * kPi,        2.25 * kPi, kPi};
    for (std::size_t i = 0; i < inOrder.size(); ++i) {
        EXPECT_NEAR(areaOf(top.regions.at(i)), inOrder[i], 1e-6) << i;
    }
}

TEST(ExactBooleanSplit, WhatDoesNotCloseIsRefused) {
    // A crossing goes in on one side of a curve and out on the other: a curve that ends inside the
    // face cannot be one, nor can one that joins a hole to the border.
    OnAPlate plate({{-10, 0, 0}});
    plate.line({-10, 0, 0}, {2, 0, 0});
    plate.split("does not close");
    OnAPlate joined({{-10, 0, 0}});
    joined.circle({0, 0, 0}, 2.0, kPi);
    joined.line({-10, 0, 0}, {-2, 0, 0});
    joined.split("does not close");
}

TEST(ExactBooleanSplit, APartThinnerThanTheTolerance) {
    // Two arcs over one chord, bowed 3 and 5 tolerances apart from it, and from each other.
    OnAPlate plate;
    const double t = plate.tolerance.linear;
    const auto arc = [&](double bow) {
        // Through (-4, 0) and (4, 0), bowed by @p bow at the middle.
        const double radius = (16.0 + bow * bow) / (2.0 * bow);
        const hz::geo::Frame f =
            hz::geo::Frame::fromAxis({0, bow - radius, 0}, {0, 0, 1}, {0, 1, 0});
        const double half = std::asin(4.0 / radius);
        plate.add(std::make_shared<hz::geo::CircleCurve>(f, radius), -half, half);
    };
    plate.line({-4, 0, 0}, {4, 0, 0});
    arc(3.0 * t);
    arc(1003.0 * t);
    // And something that closes it below.
    plate.add(std::make_shared<hz::geo::CircleCurve>(
                  hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {-1, 0, 0}), 4.0),
              0.0, kPi);
    const exact::FaceSplit top = plate.split();
    ASSERT_EQ(top.thin.size(), 1u);
    EXPECT_EQ(top.thin[0].loops.size(), 1u);
    EXPECT_EQ(top.regions.size(), 3u);
}

/// The seeds 1 to @p count.
std::vector<std::uint32_t> firstSeeds(std::uint32_t count) {
    std::vector<std::uint32_t> all(count);
    std::iota(all.begin(), all.end(), 1u);
    return all;
}

/// The faces of the pairs @p make makes, each from a seed of its own so that one can be made alone,
/// are divided soundly; @p leastDivided of the pairs cross one another.
void expectPairsSound(const std::vector<std::uint32_t>& seeds,
                      const std::function<std::pair<SolidPtr, SolidPtr>(std::mt19937&)>& make,
                      int leastDivided) {
    int divided = 0;
    std::size_t refused = 0;
    for (const std::uint32_t seed : seeds) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        auto [a, b] = make(rng);
        const Divided got(std::move(a), std::move(b));
        // What the steps before refuse is not this one's.
        if (!got.imprint.problem.empty() || !got.sections.problem.empty()) {
            ++refused;
            continue;
        }
        expectSound(got, rng, 12);
        divided += got.sections.all.empty() ? 0 : 1;
    }
    EXPECT_GE(divided, leastDivided);
    EXPECT_LE(refused, seeds.size() / 100);
}

TEST(ExactBooleanSplit, RandomPairsAreDividedWhole) {
    expectPairsSound(
        firstSeeds(400),
        [](std::mt19937& rng) {
            const auto kindA = static_cast<unsigned>(rng());
            SolidPtr a = randomPrimitive(rng, kindA, 10.0, 3.0);
            const auto kindB = static_cast<unsigned>(rng());
            return std::make_pair(std::move(a), randomPrimitive(rng, kindB, 10.0, 3.0));
        },
        200);
}

/// The two solids of a pair on a grid, @p round of which are cones, balls and rings.
auto gridPair(int round) {
    return [round](std::mt19937& rng) {
        const hz::geo::Frame f = randomFrame(rng, 5.0);
        SolidPtr a = round == 2 ? gridRound(rng, f) : gridSolid(rng, f);
        return std::make_pair(std::move(a), round > 0 ? gridRound(rng, f) : gridSolid(rng, f));
    };
}

TEST(ExactBooleanSplit, PairsOnAGridAreDividedWhole) {
    expectPairsSound(firstSeeds(150), gridPair(0), 30);
    expectPairsSound(firstSeeds(150), gridPair(1), 60);
    expectPairsSound(firstSeeds(150), gridPair(2), 90);
}

// Pairs of the grid's, by number, that have once been divided wrongly.
TEST(ExactBooleanSplit, PairsThatWereDividedWrongly) {
    // Curves that run through a ball's pole or a cone's tip, more than one of them, and as near to
    // each other as they please there.
    expectPairsSound({1395, 11264, 13145, 14583}, gridPair(2), 4);
    // A hole's corner level with where a band's two borders are joined.
    expectPairsSound({15210}, gridPair(2), 1);
    // A curve that touches an edge of the parameters where it was found, or another of its two
    // surfaces at a point: the library gave a stretch of it twice.
    expectPairsSound({14865}, gridPair(2), 1);
    expectPairsSound({15245, 15267}, gridPair(1), 2);
    // A ring that touches a box's side at a place on that side's edge: the two curves from there
    // run crookedly over their first ten-millionth.
    expectPairsSound({44746}, gridPair(1), 1);
}

}  // namespace
