#include "horizon/modeling/Faceting.h"

// The bridge from exact faces (stage 3): facetExact.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "FacetParts.h"
#include "RegionFacets.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/CharConv.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/SolidSewer.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

using namespace detail;

namespace {

/// How far off a side of a face's rectangle in (u, v) a pcurve's sample may be and still lie
/// along it, relative to the larger of 1 and the coordinate's size: a guard on parameter
/// arithmetic (the pcurves of a constructed face are exact lines along their sides), not a
/// geometric tolerance.
constexpr double kOnSide = 1e-9;

/// The chords a curve from @p t0 to @p t1 is cut into at equal steps of its parameter: as many
/// as keep each within 2 pi / segmentsPerTurn of turning (its whole turning shared among them),
/// and with a chord tolerance as many more as keep each sagging no more than it.
int stepsAlong(const std::function<Vec3(double)>& at, double t0, double t1,
               const FacetResolution& resolution) {
    constexpr int kDense = 512;
    std::vector<Vec3> dense(kDense + 1);
    for (int i = 0; i <= kDense; ++i) {
        dense[static_cast<std::size_t>(i)] = at(t0 + (t1 - t0) * i / kDense);
    }
    const double maxAngle =
        math::kTwoPi / static_cast<double>(std::max(resolution.segmentsPerTurn, 3));
    const double turn = turningOf(dense, roundingChord(dense));
    const int byTurning =
        std::clamp(static_cast<int>(std::ceil(turn / maxAngle - 1e-9)), 1, kMostSteps);
    return piecesWithin(at, t0, t1, byTurning, resolution.chordTolerance);
}

/// Whether @p circle turns about @p resolution's axis (FacetResolution::aroundAxis): centred on it
/// within @p within, in a plane square to it.
bool aboutTheAxis(const geo::CircleCurve& circle, const FacetResolution& resolution,
                  double within) {
    if (!resolution.turnsAboutAnAxis()) return false;
    const Vec3 axis = resolution.axisDirection.normalized();
    const geo::Frame& f = circle.frame();
    const Vec3 rel = f.origin - resolution.axisPoint;
    const Vec3 off = rel - axis * rel.dot(axis);
    return f.z.normalized().cross(axis).length() <= 1e-9 && off.length() <= within;
}

/// The angle a curved face turns through about @p resolution's axis from its rectangle's u0 to
/// its u1, about the axis's direction, where it is a surface turned about that axis whose u runs
/// round it (Ruling 24): each point of its iso-curves across u, sampled at three heights, as far
/// from the axis and as high along it as the first (within @p within). Its size is u1 - u0 where
/// that is the angle (an analytic surface's u, and a NURBS surface of revolution's from its start
/// to its end), else as sampled. Nullopt where it is no such surface.
std::optional<double> turnAbout(const geo::Surface& s, double u0, double u1, double v0, double v1,
                                const FacetResolution& resolution, double within) {
    if (!resolution.turnsAboutAnAxis()) return std::nullopt;
    const Vec3 axis = resolution.axisDirection.normalized();
    const Vec3& origin = resolution.axisPoint;
    const auto radialOf = [&](const Vec3& p) {
        const Vec3 rel = p - origin;
        return rel - axis * rel.dot(axis);
    };
    constexpr int kSamples = 16;  // each step of a whole turn well under half of one
    // The angles below are summed from points this finds on the circle only to @p within, the
    // linear resolution, 1e-7 of the part's size (math::ModelTolerance::forExtent): at a radius
    // a tenth of the size that is 1e-6 of a radian, so two heights' sweeps agree, and one is the
    // face's u span, to kSameAngle. A sweep under kNoAngle (a thousandth of that) turns nothing.
    // math::ModelTolerance::angular, 1e-10, is finer than such sums can tell, and would refuse a
    // true surface of revolution whose points are within the linear resolution but not exact (the
    // final review's K M9: stated, not changed).
    constexpr double kSameAngle = 1e-6;
    constexpr double kNoAngle = 1e-9;
    std::optional<double> sweep;
    for (const double f : {0.5, 0.25, 0.75}) {
        const double v = v0 + (v1 - v0) * f;
        const Vec3 first = s.evaluate(u0, v);
        Vec3 previous = radialOf(first);
        const double radius = previous.length();
        const double height = (first - origin).dot(axis);
        if (!(radius > within)) continue;  // on the axis: a pole's height
        double turned = 0.0;
        for (int k = 1; k <= kSamples; ++k) {
            const double u =
                u0 + (u1 - u0) * static_cast<double>(k) / static_cast<double>(kSamples);
            const Vec3 p = s.evaluate(u, v);
            const Vec3 radial = radialOf(p);
            if (!(std::abs(radial.length() - radius) <= within) ||
                !(std::abs((p - origin).dot(axis) - height) <= within)) {
                return std::nullopt;
            }
            turned += std::atan2(previous.cross(radial).dot(axis), previous.dot(radial));
            previous = radial;
        }
        if (sweep && !(std::abs(turned - *sweep) <= kSameAngle)) return std::nullopt;
        if (!sweep) sweep = turned;
    }
    if (!sweep || !(std::abs(*sweep) > kNoAngle)) return std::nullopt;
    const double span = std::abs(u1 - u0);
    const double size = std::abs(std::abs(*sweep) - span) <= kSameAngle ? span : std::abs(*sweep);
    return std::copysign(size, *sweep);
}

/// @p p turned by @p angle about the axis through @p origin along the unit @p axis (Rodrigues),
/// as master's revolve turned its profile.
Vec3 turnedAbout(const Vec3& p, const Vec3& origin, const Vec3& axis, double angle) {
    const Vec3 rel = p - origin;
    const double c = std::cos(angle);
    const double sn = std::sin(angle);
    return origin + rel * c + axis.cross(rel) * sn + axis * (axis.dot(rel) * (1.0 - c));
}

/// The chords @p e is cut into by its exact curve alone: a circle or an arc by stepsFor at equal
/// angles (by stepsAround where it turns about the resolution's axis, within @p within of it), a
/// line in one, an ellipse, a NURBS curve or an intersection curve (as its fit) by stepsAlong. With
/// no exact curve it is one chord, straight.
int edgeSteps(const Edge& e, const FacetResolution& resolution, double within) {
    if (!e.exactCurve) return 1;
    const double sweep = std::abs(e.curveEnd - e.curveStart);
    switch (e.exactCurve->kind()) {
        case geo::CurveKind::Line:
            return 1;
        case geo::CurveKind::Circle:
            if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(e.exactCurve.get())) {
                if (aboutTheAxis(*circle, resolution, within)) {
                    return std::min(kMostSteps, resolution.stepsAround(sweep));
                }
                return std::min(kMostSteps, resolution.stepsFor(circle->radius(), sweep));
            }
            break;
        case geo::CurveKind::Ellipse:
        case geo::CurveKind::Nurbs:
        case geo::CurveKind::Intersection:  // chorded as its fit, which it evaluates as
            break;
    }
    const geo::Curve3& curve = *e.exactCurve;
    return stepsAlong([&curve](double t) { return curve.evaluate(t); }, e.curveStart, e.curveEnd,
                      resolution);
}

/// The chords across @p surface's own iso-curves along u (@p dir 0) or v (1) over the box
/// [u0, u1] x [v0, v1], where no edge runs that way (a sphere's u, between its poles): its
/// widest circle's stepsFor on a surface turned about an axis, a straight generator's one; the
/// most of stepsAlong over iso-curves across it otherwise.
int ownSteps(const geo::Surface& surface, int dir, double u0, double u1, double v0, double v1,
             const FacetResolution& resolution) {
    const double sweep = dir == 0 ? u1 - u0 : v1 - v0;
    // The most cos(v) is over [v0, v1]: 1 where a whole turn's multiple is within it.
    const auto widestCos = [v0, v1] {
        const double k = std::ceil(v0 / math::kTwoPi);
        if (k * math::kTwoPi <= v1) return 1.0;
        return std::max(std::cos(v0), std::cos(v1));
    };
    switch (surface.kind()) {
        case geo::SurfaceKind::Cylinder:
            if (const auto* s = dynamic_cast<const geo::Cylinder*>(&surface)) {
                return dir == 0 ? resolution.stepsFor(s->radius(), sweep) : 1;
            }
            break;
        case geo::SurfaceKind::Cone:
            if (const auto* s = dynamic_cast<const geo::Cone*>(&surface)) {
                if (dir == 1) return 1;
                const auto radius = [s](double v) {
                    return std::abs(s->radius() + s->axialScale() * v * std::tan(s->halfAngle()));
                };
                return resolution.stepsFor(std::max(radius(v0), radius(v1)), sweep);
            }
            break;
        case geo::SurfaceKind::Sphere:
            if (const auto* s = dynamic_cast<const geo::Sphere*>(&surface)) {
                return resolution.stepsFor(dir == 0 ? s->radius() * widestCos() : s->radius(),
                                           sweep);
            }
            break;
        case geo::SurfaceKind::Torus:
            if (const auto* s = dynamic_cast<const geo::Torus*>(&surface)) {
                return resolution.stepsFor(
                    dir == 0 ? s->majorRadius() + s->minorRadius() * widestCos() : s->minorRadius(),
                    sweep);
            }
            break;
        default:
            break;
    }
    constexpr int kAcross = 5;
    int most = 1;
    for (int i = 0; i < kAcross; ++i) {
        const double f = static_cast<double>(i) / (kAcross - 1);
        const double other = dir == 0 ? v0 + (v1 - v0) * f : u0 + (u1 - u0) * f;
        const auto at = [&surface, dir, other](double t) {
            return dir == 0 ? surface.evaluate(t, other) : surface.evaluate(other, t);
        };
        most = std::max(most, dir == 0 ? stepsAlong(at, u0, u1, resolution)
                                       : stepsAlong(at, v0, v1, resolution));
    }
    return most;
}

/// How far @p surface's normal turns along its lines along u (@p dir 0) or v (1) over the box
/// [u0, u1] x [v0, v1]: the most of five of them.
double facingTurn(const geo::Surface& surface, std::size_t dir, double u0, double u1, double v0,
                  double v1) {
    constexpr int kAcross = 5;
    constexpr int kAlong = 32;
    double most = 0.0;
    for (int i = 0; i < kAcross; ++i) {
        // Off the box's sides, where a surface may come to a point and have no normal.
        const double f = (static_cast<double>(i) + 0.5) / kAcross;
        double turn = 0.0;
        Vec3 last;
        for (int k = 0; k <= kAlong; ++k) {
            const double g = (static_cast<double>(k) + 0.01) / (kAlong + 0.02);
            const Vec3 n = dir == 0 ? surface.normal(u0 + (u1 - u0) * g, v0 + (v1 - v0) * f)
                                    : surface.normal(u0 + (u1 - u0) * f, v0 + (v1 - v0) * g);
            if (k > 0) turn += std::atan2(last.cross(n).length(), last.dot(n));
            last = n;
        }
        most = std::max(most, turn);
    }
    return most;
}

/// Whether @p surface is straight along u, and along v, over the box [u0, u1] x [v0, v1], and faces
/// one way all along each such line (RegionGrid::straight).
std::array<bool, 2> straightWays(const geo::Surface& surface, double u0, double u1, double v0,
                                 double v1) {
    switch (surface.kind()) {
        case geo::SurfaceKind::Cylinder:
        case geo::SurfaceKind::Cone:
            return {false, true};
        case geo::SurfaceKind::Sphere:
        case geo::SurfaceKind::Torus:
            return {false, false};
        default:
            break;
    }
    constexpr double kNoTurn = 1e-6;
    FacetResolution coarse;
    coarse.segmentsPerTurn = 1 << 20;
    std::array<bool, 2> out{};
    for (std::size_t dir = 0; dir < 2; ++dir) {
        out[dir] = facingTurn(surface, dir, u0, u1, v0, v1) <= kNoTurn &&
                   ownSteps(surface, static_cast<int>(dir), u0, u1, v0, v1, coarse) == 1;
    }
    // A flat one has no strips to keep.
    if (out[0] && out[1]) out = {false, false};
    return out;
}

/// The sides of a face's rectangle in (u, v), counter-clockwise from its corner (u0, v0).
enum Side : std::size_t { kBottom = 0, kRight = 1, kTop = 2, kLeft = 3 };

/// A curved face as a rectangle of its surface's (u, v): on each side the half-edges along it, or
/// none where the surface is one point all along it (a pole, an apex), which the loop runs along
/// from one edge to the next.
struct ExactRectangle {
    double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
    std::array<std::vector<const HalfEdge*>, 4> sides;
    std::array<bool, 4> pole{};
    std::array<Vec3, 4> polePoint;  ///< a pole's side: the vertex the loop runs along it at
    /// Each half-edge's start and end in (u, v), as its loop is unwrapped.
    std::unordered_map<const HalfEdge*, std::pair<math::Vec2, math::Vec2>> ends;
};

/// The count FacetResolution::minorSegments gives a face's v (0 where it gives none): a sphere's
/// from pole to pole, minorSegments over the half turn in proportion to its span (at least 2
/// where @p poles says it runs from pole to pole), a torus's round its tube, minorSegments a whole
/// turn in proportion (at least 3 for a whole turn, 2 from pole to pole), as master's makeSphere
/// and makeTorus cut them.
int minorSteps(const geo::Surface& surface, double v0, double v1, bool poles,
               const FacetResolution& resolution) {
    if (resolution.minorSegments <= 0) return 0;
    const double span = v1 - v0;
    const auto inProportion = [&resolution, span](double whole, int least) {
        const double steps = span / whole * static_cast<double>(resolution.minorSegments);
        return std::clamp(static_cast<int>(std::ceil(steps - 1e-9)), least, kMostSteps);
    };
    switch (surface.kind()) {
        case geo::SurfaceKind::Sphere:
            return inProportion(math::kPi, poles ? 2 : 1);
        case geo::SurfaceKind::Torus:
            if (!surface.periodicV()) return inProportion(math::kTwoPi, poles ? 2 : 1);
            return inProportion(math::kTwoPi,
                                span + kOnSide * math::kTwoPi >= topo::vPeriod(surface) ? 3 : 1);
        default:
            return 0;
    }
}

/// @p face's outer loop as a rectangle of its exact surface's (u, v), unwrapped as the exact
/// validator unwraps it (topo::unwrapLoop, with the face's sense); nullopt, with @p why, where it
/// has holes, a half-edge has no pcurve, or its outline is no such rectangle.
std::optional<ExactRectangle> rectangleOf(const Face& face, const math::ModelTolerance& tolerance,
                                          std::size_t limit, std::string& why) {
    const geo::Surface& s = *face.exactSurface;
    if (!face.innerLoops.empty()) {
        why = "it has holes, which the bridge cannot cut on a curved surface yet";
        return std::nullopt;
    }
    std::vector<const HalfEdge*> ring;
    if (face.outerLoop == nullptr || !topo::loopHalfEdges(face, *face.outerLoop, limit, ring) ||
        ring.empty()) {
        why = "its loop does not close";
        return std::nullopt;
    }
    std::vector<double> allowances;
    allowances.reserve(ring.size());
    for (const HalfEdge* h : ring) {
        if (!h->pcurve || h->edge == nullptr || h->next == nullptr || h->origin == nullptr) {
            why = "a half-edge of it has no pcurve";
            return std::nullopt;
        }
        allowances.push_back(topo::joinAllowance(*h, tolerance));
    }
    topo::LoopPolygon poly;
    if (!topo::unwrapLoop(ring, topo::kLoopSamples, s, topo::uPeriod(s), topo::vPeriod(s),
                          allowances, poly, topo::loopSense(face, true)) ||
        poly.empty()) {
        why = "its loop winds round its surface";
        return std::nullopt;
    }
    ExactRectangle r;
    r.u0 = r.v0 = std::numeric_limits<double>::infinity();
    r.u1 = r.v1 = -std::numeric_limits<double>::infinity();
    for (const auto& seg : poly) {
        for (const math::Vec2& p : {seg.a, seg.b}) {
            r.u0 = std::min(r.u0, p.x);
            r.u1 = std::max(r.u1, p.x);
            r.v0 = std::min(r.v0, p.y);
            r.v1 = std::max(r.v1, p.y);
        }
    }
    const double gu = kOnSide * std::max({1.0, std::abs(r.u0), std::abs(r.u1)});
    const double gv = kOnSide * std::max({1.0, std::abs(r.v0), std::abs(r.v1)});
    const std::string notRectangle = "its outline is not a rectangle of its surface's (u, v)";
    if (!(r.u1 - r.u0 > gu) || !(r.v1 - r.v0 > gv)) {
        why = notRectangle;
        return std::nullopt;
    }
    // The side all of a run of points lies on, or -1.
    const auto sideOf = [&r, gu, gv](const std::vector<math::Vec2>& points) {
        const auto all = [&points](const std::function<bool(const math::Vec2&)>& on) {
            return std::all_of(points.begin(), points.end(), on);
        };
        if (all([&](const math::Vec2& p) { return std::abs(p.y - r.v0) <= gv; })) return 0;
        if (all([&](const math::Vec2& p) { return std::abs(p.x - r.u1) <= gu; })) return 1;
        if (all([&](const math::Vec2& p) { return std::abs(p.y - r.v1) <= gv; })) return 2;
        if (all([&](const math::Vec2& p) { return std::abs(p.x - r.u0) <= gu; })) return 3;
        return -1;
    };
    const std::size_t per = static_cast<std::size_t>(topo::kLoopSamples - 1);
    std::array<bool, 4> covered{};
    for (std::size_t k = 0; k < ring.size(); ++k) {
        std::vector<math::Vec2> points;
        points.reserve(per + 1);
        for (std::size_t i = 0; i < per; ++i) points.push_back(poly[k * per + i].a);
        points.push_back(poly[k * per + per - 1].b);
        const int side = sideOf(points);
        if (side < 0) {
            why = notRectangle;
            return std::nullopt;
        }
        r.sides[static_cast<std::size_t>(side)].push_back(ring[k]);
        covered[static_cast<std::size_t>(side)] = true;
        r.ends[ring[k]] = {points.front(), points.back()};
        // The way on to the next half-edge: none, or along a pole or an apex.
        const math::Vec2 end = points.back();
        const math::Vec2 next = poly[((k + 1) % ring.size()) * per].a;
        if (std::abs(end.x - next.x) <= gu && std::abs(end.y - next.y) <= gv) continue;
        const int along = sideOf({end, next});
        if (along < 0 || !topo::runsAlongPoint(s, end, next, allowances[k])) {
            why = notRectangle;
            return std::nullopt;
        }
        r.pole[static_cast<std::size_t>(along)] = true;
        r.polePoint[static_cast<std::size_t>(along)] = ring[(k + 1) % ring.size()]->origin->point;
    }
    for (std::size_t side = 0; side < 4; ++side) {
        if (covered[side] == r.pole[side]) {
            why = notRectangle;
            return std::nullopt;
        }
    }
    return r;
}

/// A point of a side of a face's rectangle, and where it is in (u, v).
struct SidePoint {
    Vec3 point;
    math::Vec2 uv;
};

}  // namespace

int FacetResolution::stepsFor(double radius, double sweep) const {
    const int perTurn = chordTolerance > 0.0
                            ? PrimitiveFactory::segmentsForTolerance(radius, chordTolerance)
                            : segmentsPerTurn;
    const double steps = sweep / math::kTwoPi * static_cast<double>(std::max(perTurn, 3));
    return std::max(1, static_cast<int>(std::ceil(steps - 1e-9)));
}

int FacetResolution::stepsAround(double sweep) const {
    const double steps = sweep / math::kTwoPi * static_cast<double>(std::max(aroundAxis, 3));
    return std::max(1, static_cast<int>(std::ceil(steps - 1e-9)));
}

bool FacetResolution::turnsAboutAnAxis() const {
    const double length = axisDirection.length();
    return aroundAxis > 0 && length > 0.0 && std::isfinite(length) &&
           std::isfinite(axisPoint.length());
}

namespace {

/// Whether every live face of @p solid lies on a plane (its exact surface) and every live edge
/// runs straight (no exact curve, or a line): a polyhedron, its own bridge copy.
bool flatAndStraight(const topo::Solid& solid) {
    for (const auto& face : solid.faces()) {
        if (!face.alive) continue;
        if (!face.exactSurface || face.exactSurface->kind() != geo::SurfaceKind::Plane ||
            face.outerLoop == nullptr) {
            return false;
        }
    }
    for (const auto& edge : solid.edges()) {
        if (!edge.alive) continue;
        if (edge.halfEdge == nullptr || edge.halfEdge->twin == nullptr) return false;
        if (edge.exactCurve && edge.exactCurve->kind() != geo::CurveKind::Line) return false;
    }
    return true;
}

/// The bridge copy of @p exact, a polyhedron (flatAndStraight): each face one facet, each edge
/// one chord, as facetExact's sewing of their outlines makes them (SolidSewer::sew: the faces in
/// order, each loop from its wire's start, a vertex and an edge made where first met, an edge's
/// first half-edge its own, its name its exact edge's, a face's carrier the sewer's planar
/// patch, a shell for each set of faces joined across their edges), from its own half-edges:
/// nothing is welded or found again, which on a prism of 50,000 sides took most of its time.
std::unique_ptr<topo::Solid> flatCopy(const topo::Solid& exact) {
    // What each of the exact solid's vertices, half-edges and faces became, by its id (each
    // unique in its solid, as Solid allocates them): null where ids repeat, for the sewer to
    // make it instead.
    std::size_t ids = 0;
    for (const auto& v : exact.vertices()) ids = std::max<std::size_t>(ids, v.id);
    for (const auto& f : exact.faces()) ids = std::max<std::size_t>(ids, f.id);
    for (const auto& e : exact.edges()) {
        if (!e.alive) continue;
        ids = std::max<std::size_t>({ids, e.halfEdge->id, e.halfEdge->twin->id});
    }
    ++ids;
    const auto known = [ids](const auto* entity) { return entity->id < ids; };
    std::vector<topo::Vertex*> vertexOf(ids, nullptr);
    std::vector<HalfEdge*> halfEdgeOf(ids, nullptr);
    std::vector<std::size_t> faceOf(ids, 0);

    auto solid = std::make_unique<topo::Solid>();
    std::vector<std::pair<const Face*, Face*>> faces;
    faces.reserve(exact.faces().size());
    std::vector<Vec3> outline;
    const auto loopsOf = [](const Face& face) {
        std::vector<const Wire*> loops{face.outerLoop};
        loops.insert(loops.end(), face.innerLoops.begin(), face.innerLoops.end());
        return loops;
    };
    for (const auto& face : exact.faces()) {
        if (!face.alive) continue;
        Face* f = solid->allocFace();
        f->topoId = face.topoId;
        f->alsoNamed = face.alsoNamed;
        f->analyticSurface = face.analyticSurface;
        faceOf[face.id] = faces.size();
        faces.emplace_back(&face, f);
        outline.clear();
        bool outer = true;
        for (const Wire* loop : loopsOf(face)) {
            Wire* wire = solid->allocWire();
            if (outer) {
                f->outerLoop = wire;
            } else {
                f->innerLoops.push_back(wire);
            }
            // Made in two steps, as the sewer makes them: every half-edge, then their links.
            const HalfEdge* start = loop->halfEdge;
            std::size_t n = 0;
            for (const HalfEdge* h = start; n == 0 || h != start; h = h->next) {
                if (!known(h) || !known(h->origin) || halfEdgeOf[h->id] != nullptr) return nullptr;
                halfEdgeOf[h->id] = solid->allocHalfEdge();
                ++n;
            }
            const HalfEdge* h = start;
            for (std::size_t i = 0; i < n; ++i, h = h->next) {
                HalfEdge* he = halfEdgeOf[h->id];
                topo::Vertex*& v = vertexOf[h->origin->id];
                if (v == nullptr) {
                    v = solid->allocVertex();
                    v->point = h->origin->point;
                }
                he->origin = v;
                he->face = f;
                he->next = halfEdgeOf[h->next->id];
                he->next->prev = he;
                if (v->halfEdge == nullptr) v->halfEdge = he;
                if (outer) outline.push_back(v->point);
            }
            wire->halfEdge = halfEdgeOf[start->id];
            outer = false;
        }
        f->surface = SolidSewer::planarPatch(outline);
    }
    // Edges where first met, going round the faces in order; each pairs its half-edges.
    int index = 0;
    for (const auto& pair : faces) {
        for (const Wire* loop : loopsOf(*pair.first)) {
            const HalfEdge* start = loop->halfEdge;
            const HalfEdge* h = start;
            do {
                HalfEdge* he = halfEdgeOf[h->id];
                if (he->edge == nullptr) {
                    HalfEdge* twin = known(h->twin) ? halfEdgeOf[h->twin->id] : nullptr;
                    if (twin == nullptr) return nullptr;
                    topo::Edge* e = solid->allocEdge();
                    e->halfEdge = he;
                    e->topoId = h->edge->topoId.isValid()
                                    ? h->edge->topoId
                                    : pair.second->topoId.child("edge", index);
                    ++index;
                    e->curve = std::make_shared<geo::NurbsCurve>(
                        std::vector<Vec3>{he->origin->point, he->next->origin->point},
                        std::vector<double>{1.0, 1.0}, std::vector<double>{0.0, 0.0, 1.0, 1.0}, 1);
                    e->analyticCurve = h->edge->analyticCurve;
                    he->edge = e;
                    he->twin = twin;
                    twin->twin = he;
                    twin->edge = e;
                }
                h = h->next;
            } while (h != start);
        }
    }
    // A shell for each set of faces joined across their edges, in the order of their first face.
    std::vector<topo::Shell*> shellOf(faces.size(), nullptr);
    std::vector<std::size_t> stack;
    for (std::size_t seed = 0; seed < faces.size(); ++seed) {
        if (shellOf[seed] != nullptr) continue;
        topo::Shell* shell = solid->allocShell();
        shell->solid = solid.get();
        shellOf[seed] = shell;
        stack.assign(1, seed);
        while (!stack.empty()) {
            const std::size_t cur = stack.back();
            stack.pop_back();
            for (const Wire* loop : loopsOf(*faces[cur].first)) {
                const HalfEdge* start = loop->halfEdge;
                const HalfEdge* h = start;
                do {
                    const std::size_t next = faceOf[h->twin->face->id];
                    if (shellOf[next] == nullptr) {
                        shellOf[next] = shell;
                        stack.push_back(next);
                    }
                    h = h->next;
                } while (h != start);
            }
        }
    }
    for (std::size_t i = 0; i < faces.size(); ++i) {
        shellOf[i]->faces.push_back(faces[i].second);
        faces[i].second->shell = shellOf[i];
    }
    return solid;
}

}  // namespace

namespace {

/// How many times over the edges of a face whose chords cross are cut twice as fine before it is
/// given up: 128 times finer in all, a wall of a hundred-thousandth of a round's radius.
constexpr int kMostHalvings = 7;

/// The most facets the curved faces are cut into for some that cross, of as many as they first had,
/// and what is worth trying whatever those: a place where the part only just touches itself is not
/// mended by finer ones.
constexpr double kMostGrowth = 16.0;
constexpr double kWorthTrying = 50000.0;

/// How many times in a row faces whose facets cross are cut alike, each time where they cross then,
/// before they are cut finer (cutAlike): a pin on a ring's own circle takes two.
constexpr int kMostAlike = 4;

/// Where on the line between two places of a contact it is looked at whether it runs along it.
constexpr std::array<double, 3> kAlongLine = {0.0, 0.31, 1.0};

/// How many more times it is cut for facets that lie on one another where they meet at a thin edge:
/// the facets it has by then join up all the same, and the part has sixteen times as many.
constexpr int kMostForFolds = 2;

/// A curved face's loops as they run in its surface's (u, v), whatever their outline: unwrapped as
/// the exact validator unwraps them, the holes in the window of the outer loop.
struct FaceOutline {
    struct Run {
        const HalfEdge* h = nullptr;
        math::Vec2 shift;       ///< what its pcurve is moved by: whole periods
        math::Vec2 start, end;  ///< its ends, so moved
        bool pole = false;      ///< the loop runs along a point of the surface to the next one
    };
    std::vector<std::vector<Run>> loops;  ///< the outer one first
    double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
};

/// Of a turn: a way along a pole shorter than this is none.
constexpr double kNoStretch = 1e-6;

/// @p face's outline, or nullopt and @p why there is none.
std::optional<FaceOutline> outlineOf(const Face& face, const math::ModelTolerance& tolerance,
                                     std::size_t limit, std::string& why) {
    const geo::Surface& s = *face.exactSurface;
    const double pu = topo::uPeriod(s);
    const double pv = topo::vPeriod(s);
    FaceOutline out;
    out.u0 = out.v0 = std::numeric_limits<double>::infinity();
    out.u1 = out.v1 = -std::numeric_limits<double>::infinity();
    std::vector<const Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    topo::LoopPolygon outer;
    for (std::size_t w = 0; w < wires.size(); ++w) {
        std::vector<const HalfEdge*> ring;
        if (wires[w] == nullptr || !topo::loopHalfEdges(face, *wires[w], limit, ring) ||
            ring.empty()) {
            why = "its loop does not close";
            return std::nullopt;
        }
        std::vector<double> allowances;
        allowances.reserve(ring.size());
        for (const HalfEdge* h : ring) {
            if (!h->pcurve || h->edge == nullptr || h->next == nullptr || h->origin == nullptr) {
                why = "a half-edge of it has no pcurve";
                return std::nullopt;
            }
            allowances.push_back(topo::joinAllowance(*h, tolerance));
        }
        topo::LoopPolygon poly;
        if (!topo::unwrapLoop(ring, topo::kLoopSamples, s, pu, pv, allowances, poly,
                              topo::loopSense(face, w == 0)) ||
            poly.empty()) {
            why = "its loop winds round its surface";
            return std::nullopt;
        }
        if (w == 0) {
            outer = poly;
            for (const auto& chord : poly) {
                for (const math::Vec2& p : {chord.a, chord.b}) {
                    out.u0 = std::min(out.u0, p.x);
                    out.u1 = std::max(out.u1, p.x);
                    out.v0 = std::min(out.v0, p.y);
                    out.v1 = std::max(out.v1, p.y);
                }
            }
        } else {
            topo::alignLoop(poly, outer, pu, pv);
        }
        math::Vec2 widest{1e-300, 1e-300};
        for (const auto& chord : poly) {
            const geo::SurfaceDerivatives d = s.derivatives(chord.a.x, chord.a.y);
            widest = {std::max(widest.x, d.du.length()), std::max(widest.y, d.dv.length())};
        }
        constexpr auto kPer = static_cast<std::size_t>(topo::kLoopSamples - 1);
        std::vector<FaceOutline::Run>& runs = out.loops.emplace_back();
        runs.reserve(ring.size());
        for (std::size_t k = 0; k < ring.size(); ++k) {
            const auto& last = poly[k * kPer + kPer - 1];
            const auto& next = poly[((k + 1) % ring.size()) * kPer];
            FaceOutline::Run run;
            run.h = ring[k];
            run.shift = poly[k * kPer].shift;
            run.start = poly[k * kPer].a;
            run.end = last.b;
            // Within the join's allowance where the face is widest, not at a pole, where any way
            // round is no length; or less of a turn than two pcurves near one may differ by.
            const double gu = std::max(
                kNoStretch * pu, kOnSide * std::max({1.0, std::abs(last.b.x), std::abs(next.a.x)}));
            const double gv = std::max(
                kNoStretch * pv, kOnSide * std::max({1.0, std::abs(last.b.y), std::abs(next.a.y)}));
            const bool meets =
                std::abs(last.b.x - next.a.x) <= std::max(gu, allowances[k] / widest.x) &&
                std::abs(last.b.y - next.a.y) <= std::max(gv, allowances[k] / widest.y);
            run.pole = !meets && topo::runsAlongPoint(s, last.b, next.a, allowances[k]);
            runs.push_back(run);
        }
    }
    if (!(out.u1 > out.u0) || !(out.v1 > out.v0)) {
        why = "its outline spans no part of its surface's (u, v)";
        return std::nullopt;
    }
    return out;
}

/// Cuts one exact solid into facets (facetExact).
class ExactBridge {
public:
    /// What is done first about facets that cross where some fold over too, and for how long.
    enum class Crossing {
        FinerFirst,  ///< cut finer, for as long as fewer and fewer fold over
        AlikeFirst,  ///< cut alike (cutAlike) before that
        FinerOn      ///< cut finer, for as long as it is worth trying
    };

    ExactBridge(const topo::Solid& exact, const FacetPlan& plan,
                Crossing crossing = Crossing::FinerFirst)
        : exact_(exact),
          plan_(plan),
          crossing_(crossing),
          tolerance_(topo::exactTolerance(exact)),
          size_(topo::exactExtent(exact)),
          limit_(2 * exact.edges().size() + 1) {}

    /// By a feature's name, how many times over its budget its worst face would be, where that is
    /// to be cut coarser (FacetResolution::coarsens).
    std::map<std::string, double> overBudget() {
        std::map<std::string, double> over;
        if (std::none_of(plan_.byFeature.begin(), plan_.byFeature.end(),
                         [](const auto& feature) { return feature.second.coarsens; }) ||
            !planFaces()) {
            return over;
        }
        sampleImports();
        countChords();
        for (const FacePlan& plan : plans_) {
            if (!plan.rectangle && !plan.outline) continue;
            const FacetResolution& resolution = *plan.resolution;
            if (!resolution.coarsens || resolution.mostFacetsPerFace == 0) continue;
            const double facets =
                static_cast<double>(plan.steps[0]) * static_cast<double>(plan.steps[1]);
            const double times = facets / static_cast<double>(resolution.mostFacetsPerFace);
            if (times <= 1.0) continue;
            for (const auto& [feature, asked] : plan_.byFeature) {
                if (&asked == &resolution) over[feature] = std::max(over[feature], times);
            }
        }
        return over;
    }

    FacetedSolid run() {
        if (!planFaces()) return std::move(result_);
        sampleImports();
        FacetedSolid best;  // sewn, but folded over somewhere
        std::size_t least = 0;
        bool passes = false;  // whether the best's pass through one another too
        int refolded = 0;
        int alike = 0;  // times faces were cut alike, no finer
        // Facets, once some have been found to cross. No optional: clang-tidy's check of those
        // tries out every way through this loop, and now and then does not come to an end.
        constexpr double kAny = std::numeric_limits<double>::infinity();
        double most = kAny;
        for (int round = 0;; ++round) {
            countChords();
            if (!withinBudget()) return best.solid ? std::move(best) : std::move(result_);
            if (best.solid && aboutHowMany() > most) return best;
            sampleEdges();
            faces_.clear();
            result_ = {};
            std::vector<FacePlan*> crossed;
            if (!cutFaces(crossed)) return best.solid ? std::move(best) : std::move(result_);
            if (std::exchange(again_, false)) {
                --round;  // no finer, but with points on a seam: once for each face
                continue;
            }
            if (crossed.empty()) {
                closePinches();
                if (!sew()) return best.solid ? std::move(best) : std::move(result_);
                const std::size_t folds = foldedOver(crossed);
                const bool body = enclosesABody();
                std::vector<FacePlan*> through;
                bool touches = false;
                if (body && plan_.apart && round < kMostHalvings) through = crossing(touches);
                if (folds > 0 && touches) continue;  // no finer, but with a point where each is
                if (folds > 0 && crossing_ == Crossing::AlikeFirst && !through.empty() &&
                    alike < kMostAlike && cutAlike(*result_.solid)) {
                    ++alike;
                    --round;  // no finer either
                    continue;
                }
                if (body && folds == 0) {
                    if (through.empty()) return std::move(result_);
                    if (most == kAny) most = std::max(kMostGrowth * aboutHowMany(), kWorthTrying);
                    // Facets that fold over are better than ones that cross.
                    const topo::Solid& now = *result_.solid;
                    if (!best.solid || passes) {
                        best = std::move(result_);
                        least = std::numeric_limits<std::size_t>::max();
                        passes = true;
                    }
                    if (touches) continue;  // no finer, but with a point where each is
                    if (alike < kMostAlike && cutAlike(now)) {
                        ++alike;
                        --round;  // no finer either
                        continue;
                    }
                    alike = 0;
                    for (FacePlan& plan : plans_) plan.sides.clear();
                    std::unordered_set<const Edge*> edges;
                    for (FacePlan* plan : through) {
                        if (!cutWhereTheyMeet(*plan)) cutFiner(*plan, edges);
                    }
                    for (const Edge* edge : edges) ++halvings_[edge];
                    continue;
                }
                const bool still = !through.empty();
                if (still && most == kAny)
                    most = std::max(kMostGrowth * aboutHowMany(), kWorthTrying);
                const bool goesOn = passes && crossing_ == Crossing::FinerOn;
                if (body && best.solid && !goesOn && 2 * folds > least) return best;
                if (body &&
                    (!best.solid || (passes && !still) || (passes == still && folds < least))) {
                    best = std::move(result_);
                    least = folds;
                    passes = still;
                }
                if (best.solid && !goesOn && ++refolded > kMostForFolds) return best;
                if (round >= kMostHalvings) {
                    if (best.solid) return best;
                    result_ = {};
                    result_.error = "it is too thin to be cut into facets";
                    return std::move(result_);
                }
                if (!body) {
                    for (FacePlan& plan : plans_) {
                        if (plan.rectangle || plan.outline) crossed.push_back(&plan);
                    }
                }
            }
            if (round < kMostHalvings) {
                std::unordered_set<const Edge*> edges;
                for (FacePlan* plan : crossed) {
                    if (cutWhereTheyMeet(*plan) || cutRimFiner(*plan)) continue;
                    cutFiner(*plan, edges);
                }
                for (const Edge* edge : edges) ++halvings_[edge];
                continue;
            }
            if (best.solid) return best;
            // A flat face whose loops cross however fine they are cut touches itself: it is
            // sewn as it is, and nothing is cut finer on its account.
            for (FacePlan* plan : crossed) {
                if (plan->flat) {
                    plan->asItIs = true;
                    continue;
                }
                refuse(*plan->face, "cannot be cut into facets: " + plan->problem);
                return std::move(result_);
            }
            halvings_.clear();
            for (FacePlan& plan : plans_) plan.finer = 0;
            round = -1;
        }
    }

private:
    /// How a face is cut: flat (one facet, its holes), as an import's, as the grid of its
    /// rectangle in (u, v), or by its outline.
    struct FacePlan {
        const Face* face = nullptr;
        const FacetResolution* resolution = nullptr;  ///< its feature's
        bool imported = false;                        ///< cut as its import's bridge cuts it
        bool flat = false;
        bool seamed = false;  ///< its seams have the points its strips asked for
        bool asItIs = false;  ///< a flat face whose loops touch: not looked at again
        std::optional<ExactRectangle> rectangle;  ///< a curved face's, each side one edge or a pole
        std::optional<FaceOutline> outline;       ///< any other curved face's
        bool grid = false;                        ///< its rectangle's sides agree
        std::array<int, 2> steps{};               ///< its columns (along u) and rows (along v)
        std::array<bool, 2> straight{};           ///< RegionGrid's, of a face cut by its outline
        std::array<int, 2> own{};  ///< its surface's own: where both sides across are poles, or
                                   ///< it is cut by its outline
        /// Where FacetResolution::minorSegments sets it (a sphere's v, a torus's): its count; and
        /// its u's, where aroundAxis does.
        std::array<int, 2> fixed{};
        /// Where it turns about FacetResolution's axis round u: the angle from u0 to u1 about it.
        std::optional<double> turn;
        /// The edges that run all the way across an outline's box along u, and along v.
        std::array<std::vector<const Edge*>, 2> across;
        int finer = 0;                   ///< how many times over its own grid is cut twice as fine
        std::vector<Vec3> pins;          ///< corners of other faces that lie on it, inside it
        std::vector<const Edge*> lying;  ///< edges of other faces that do, from end to end
        /// Sides its facets are to have, between corners on it: another face's facets', laid on it
        /// where the two are nearer than those are deep (cutAlike).
        std::vector<std::array<Vec3, 2>> sides;
        std::string problem;  ///< why it could not be cut this time round
    };

    /// Where the points an edge is cut at are: along its curve, from its half-edge's origin.
    struct Samples {
        std::vector<Vec3> points;
        std::vector<double> at;  ///< their parameters on the exact curve; none for an import's
    };

    struct ChordOf {
        const Edge* edge = nullptr;
        int k = 0;
        int of = 0;
    };

    /// A face cut by its outline that an edge is on, and where the edge runs on it.
    struct OnOutline {
        const FacePlan* plan = nullptr;
        const FaceOutline::Run* run = nullptr;
    };

    void refuse(const Face& face, const std::string& why) {
        result_ = {};
        result_.error = "face " + face.topoId.tag() + " " + why;
    }

    /// The resolution of the feature that made @p face: of several flush ones, the finest.
    const FacetResolution& resolutionOf(const Face& face) const {
        if (plan_.byFeature.empty()) return plan_.standard;
        const auto named = [this](const topo::TopologyID& id) -> const FacetResolution& {
            // `extrude_1/top`, and `extrude_1~hole0/side:e5`, a part of the same feature's; and
            // `shell_1/inner:extrude_1/top`, a wall's inside, as fine as its outside.
            const std::string& tag = id.tag();
            for (std::size_t from = 0;;) {
                const std::size_t end = tag.find_first_of("/~", from);
                const auto found = plan_.byFeature.find(tag.substr(from, end - from));
                if (found != plan_.byFeature.end()) return found->second;
                std::size_t next = std::string::npos;
                for (const std::string_view within : {"/inner:", "/end:"}) {
                    if (end != std::string::npos && tag.compare(end, within.size(), within) == 0) {
                        next = end + within.size();
                    }
                }
                if (next == std::string::npos) return plan_.standard;
                from = next;
            }
        };
        const FacetResolution* finest = &named(face.topoId);
        for (const topo::TopologyID& id : face.alsoNamed) {
            const FacetResolution& other = named(id);
            if (other.stepsFor(size_, math::kTwoPi) > finest->stepsFor(size_, math::kTwoPi)) {
                finest = &other;
            }
        }
        return *finest;
    }

    static std::vector<const Wire*> wiresOf(const Face& face) {
        std::vector<const Wire*> wires{face.outerLoop};
        wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
        return wires;
    }

    static bool curved(const Edge& e) {
        return e.exactCurve && e.exactCurve->kind() != geo::CurveKind::Line;
    }

    bool planFaces() {
        plans_.reserve(exact_.faces().size());
        for (const auto& face : exact_.faces()) {
            if (!face.alive) continue;
            if (face.outerLoop == nullptr || loopOf(face.outerLoop).empty()) {
                refuse(face, "has no boundary");
                return false;
            }
            FacePlan plan;
            plan.face = &face;
            plan.resolution = &resolutionOf(face);
            if (face.surface != nullptr) {
                plan.imported = true;
            } else if (face.exactSurface && face.exactSurface->kind() != geo::SurfaceKind::Plane) {
                std::string why;
                auto rectangle = rectangleOf(face, tolerance_, limit_, why);
                if (rectangle && std::all_of(rectangle->sides.begin(), rectangle->sides.end(),
                                             [](const auto& side) { return side.size() <= 1; })) {
                    plan.rectangle = std::move(rectangle);
                } else if (!layOut(plan)) {
                    return false;
                }
            } else if (face.exactSurface || flatOutline(face, tolerance_.linear)) {
                plan.flat = true;
            } else {
                refuse(face, "has no surface to facet");
                return false;
            }
            plans_.push_back(std::move(plan));
        }
        for (const FacePlan& plan : plans_) planOf_.emplace(plan.face, &plan);
        for (FacePlan& plan : plans_) {
            if (plan.rectangle) {
                gridOfRectangle(plan);
            } else if (plan.outline) {
                gridOfOutline(plan);
            }
        }
        return true;
    }

    /// Lays @p plan's face out by its outline.
    bool layOut(FacePlan& plan) {
        std::string why;
        plan.outline = outlineOf(*plan.face, tolerance_, limit_, why);
        if (plan.outline) return true;
        refuse(*plan.face, "cannot be cut into facets: " + why);
        return false;
    }

    void gridOfRectangle(FacePlan& plan) const {
        if (!plan.rectangle) return;
        const ExactRectangle& r = *plan.rectangle;
        const geo::Surface& s = *plan.face->exactSurface;
        const FacetResolution& resolution = *plan.resolution;
        if (r.pole[kBottom] && r.pole[kTop]) {
            plan.own[0] = ownSteps(s, 0, r.u0, r.u1, r.v0, r.v1, resolution);
        }
        if (r.pole[kLeft] && r.pole[kRight]) {
            plan.own[1] = ownSteps(s, 1, r.u0, r.u1, r.v0, r.v1, resolution);
        }
        plan.fixed[1] = minorSteps(s, r.v0, r.v1, r.pole[kBottom] && r.pole[kTop], resolution);
        // Turned about a revolve's axis: round it master's count, whatever its own curves give.
        plan.turn = turnAbout(s, r.u0, r.u1, r.v0, r.v1, resolution, tolerance_.linear);
        if (const auto& turn = plan.turn) plan.fixed[0] = resolution.stepsAround(std::abs(*turn));
    }

    void gridOfOutline(FacePlan& plan) const {
        if (!plan.outline) return;
        const FaceOutline& o = *plan.outline;
        const geo::Surface& s = *plan.face->exactSurface;
        const FacetResolution& resolution = *plan.resolution;
        plan.own = {ownSteps(s, 0, o.u0, o.u1, o.v0, o.v1, resolution),
                    ownSteps(s, 1, o.u0, o.u1, o.v0, o.v1, resolution)};
        plan.straight = straightWays(s, o.u0, o.u1, o.v0, o.v1);
        for (std::size_t dir = 0; dir < 2; ++dir) {
            if (plan.straight[dir]) plan.own[dir] = 1;
            // One that is straight along its lines and yet turns (a twisted band) bends that way.
            if (s.kind() == geo::SurfaceKind::Nurbs && !plan.straight[dir]) {
                const double turn = facingTurn(s, dir, o.u0, o.u1, o.v0, o.v1);
                const double each =
                    math::kTwoPi / static_cast<double>(std::max(resolution.segmentsPerTurn, 3));
                plan.own[dir] = std::max(
                    plan.own[dir], static_cast<int>(std::min(std::ceil(turn / each - 1e-9),
                                                             static_cast<double>(kMostSteps))));
            }
        }
        const geo::Interval range = s.vRange();
        const bool poles = o.v0 <= range.min + kOnSide && o.v1 >= range.max - kOnSide;
        plan.fixed[1] = minorSteps(s, o.v0, o.v1, poles, resolution);
        plan.turn = turnAbout(s, o.u0, o.u1, o.v0, o.v1, resolution, tolerance_.linear);
        if (const auto& turn = plan.turn) plan.fixed[0] = resolution.stepsAround(std::abs(*turn));
        // What runs all the way across its box at one height: a whole rim, or a seam.
        const double gu = kOnSide * std::max({1.0, std::abs(o.u0), std::abs(o.u1)});
        const double gv = kOnSide * std::max({1.0, std::abs(o.v0), std::abs(o.v1)});
        for (const auto& loop : o.loops) {
            for (const FaceOutline::Run& run : loop) {
                bool level = true;
                bool upright = true;
                for (int i = 0; i <= 8; ++i) {
                    const math::Vec2 p =
                        run.h->pcurve->evaluate(run.h->pcurveStart +
                                                (run.h->pcurveEnd - run.h->pcurveStart) * i / 8.0) +
                        run.shift;
                    level = level && std::abs(p.y - run.start.y) <= gv;
                    upright = upright && std::abs(p.x - run.start.x) <= gu;
                }
                if (level && std::abs(run.end.x - run.start.x) >= o.u1 - o.u0 - gu) {
                    plan.across[0].push_back(run.h->edge);
                } else if (upright && std::abs(run.end.y - run.start.y) >= o.v1 - o.v0 - gv) {
                    plan.across[1].push_back(run.h->edge);
                }
            }
        }
    }

    // The edges of a face cut as an import's are sampled as its bridge samples them (sampleEdge:
    // equal lengths along their NURBS curves, within 2 pi / segmentsPerTurn of turning, two
    // chords or more in a loop of two corners or fewer) and, with a chord tolerance, sagging no
    // more than it. Whatever else they bound, they are cut so.
    static double importAngle(const FacetResolution& resolution) {
        return std::clamp(
            math::kTwoPi / static_cast<double>(std::max(resolution.segmentsPerTurn, 3)), 1e-3,
            math::kPi / 2);
    }

    void sampleImports() {
        struct Fineness {
            double angle = math::kPi;
            double tolerance = 0.0;
        };
        std::unordered_map<const Edge*, Fineness> edges;
        for (const FacePlan& plan : plans_) {
            if (!plan.imported) continue;
            for (const Wire* wire : wiresOf(*plan.face)) {
                for (const HalfEdge* he : loopOf(wire)) {
                    Fineness& f = edges[he->edge];
                    const double sag = plan.resolution->chordTolerance;
                    f.angle = std::min(f.angle, importAngle(*plan.resolution));
                    if (sag > 0.0)
                        f.tolerance = f.tolerance > 0.0 ? std::min(f.tolerance, sag) : sag;
                }
            }
        }
        if (edges.empty()) return;
        for (const auto& v : exact_.vertices()) {  // the part's size, as facetCurved measures it
            importSize_ =
                std::max(importSize_, (v.point - exact_.vertices().front().point).length());
        }
        std::unordered_set<const Edge*> twoCorners;
        for (const auto& face : exact_.faces()) {
            for (const Wire* wire : wiresOf(face)) {
                const auto loop = loopOf(wire);
                std::set<const topo::Vertex*> corners;
                for (const HalfEdge* he : loop) corners.insert(he->origin);
                if (corners.size() > 2) continue;
                for (const HalfEdge* he : loop) twoCorners.insert(he->edge);
            }
        }
        for (const auto& e : exact_.edges()) {  // in order, as facetCurved samples them
            const auto found = edges.find(&e);
            if (found == edges.end()) continue;
            importEdges_.insert(&e);
            if (e.halfEdge == nullptr || e.halfEdge->origin == nullptr ||
                e.halfEdge->next == nullptr || e.halfEdge->next->origin == nullptr) {
                continue;
            }
            imported_.emplace(
                &e, Samples{sampleEdge(e, found->second.angle, twoCorners.count(&e) != 0 ? 2 : 1,
                                       found->second.tolerance),
                            {}});
        }
    }

    /// The plans of the curved faces either side of @p e that are cut from their exact surfaces.
    std::vector<const FacePlan*> curvedSides(const Edge& e) const {
        std::vector<const FacePlan*> out;
        for (const HalfEdge* h :
             {static_cast<const HalfEdge*>(e.halfEdge),
              e.halfEdge != nullptr ? static_cast<const HalfEdge*>(e.halfEdge->twin) : nullptr}) {
            if (h == nullptr) continue;
            const auto found = planOf_.find(h->face);
            if (found == planOf_.end() || found->second->flat || found->second->imported) continue;
            if (out.empty() || out.front() != found->second) out.push_back(found->second);
        }
        return out;
    }

    /// How many chords each edge is cut into: by its own curve, at the finer of the curved faces
    /// it is between (a flat one asks for nothing), and then as many as the curved faces it is a
    /// side of need (each pair of opposite sides alike).
    void countChords() {
        for (FacePlan& plan : plans_) {
            // A grid has no place for another face's points: its outline does.
            if (!plan.rectangle || !pinned(plan)) continue;
            std::string why;
            auto outline = outlineOf(*plan.face, tolerance_, limit_, why);
            if (!outline) continue;
            plan.outline = std::move(outline);
            plan.rectangle.reset();
            plan.own = {};
            plan.fixed = {};
            gridOfOutline(plan);
        }
        steps_.clear();
        for (const auto& e : exact_.edges()) {
            if (!e.alive || e.halfEdge == nullptr || e.halfEdge->origin == nullptr) continue;
            if (importEdges_.count(&e) != 0) continue;
            int n = 1;
            const auto sides = curvedSides(e);
            for (const FacePlan* plan : sides) {
                n = std::max(n, edgeSteps(e, *plan->resolution, tolerance_.linear));
            }
            if (sides.empty()) n = edgeSteps(e, plan_.standard, tolerance_.linear);
            const HalfEdge* twin = e.halfEdge->twin;
            // A closed curve is no chord: three or more.
            if (curved(e) && twin != nullptr && twin->origin == e.halfEdge->origin) {
                n = std::max(n, 3);
            }
            steps_[&e] = n;
        }
        // A loop with two corners or fewer (a lens: two arcs between the same two corners) is no
        // polygon if its curves are a chord each, the same chord: two chords or more.
        for (const FacePlan& plan : plans_) {
            for (const Wire* wire : wiresOf(*plan.face)) {
                const auto loop = loopOf(wire);
                std::set<const topo::Vertex*> corners;
                for (const HalfEdge* he : loop) corners.insert(he->origin);
                if (corners.size() > 2) continue;
                for (const HalfEdge* he : loop) {
                    const auto found = steps_.find(he->edge);
                    if (found != steps_.end() && curved(*he->edge)) {
                        found->second = std::max(found->second, 2);
                    }
                }
            }
        }
        for (const FacePlan& plan : plans_) {
            if (!plan.rectangle) continue;
            // The edges along it cut so, whatever their own curve would give.
            for (const Side side : {kLeft, kRight, kBottom, kTop}) {
                const int count = plan.fixed[side == kLeft || side == kRight ? 1 : 0];
                const Edge* edge = sideOf(plan, side);
                if (count > 0 && edge != nullptr) steps_[edge] = count;
            }
        }
        for (const auto& [edge, times] : halvings_) {
            const auto found = steps_.find(edge);
            if (found == steps_.end()) continue;
            found->second = finer(found->second, times);
        }
        raise();
        for (FacePlan& plan : plans_) {
            if (!plan.rectangle) continue;
            plan.grid = true;
            for (const Side side : {kBottom, kRight, kTop, kLeft}) {
                const std::size_t dir = side == kBottom || side == kTop ? 0 : 1;
                const auto& on = plan.rectangle->sides[side];
                if (!on.empty() && (chordsOn(*on.front()->edge) != plan.steps[dir] ||
                                    cutForOthers(*on.front()->edge))) {
                    plan.grid = false;
                }
            }
        }
    }

    /// Whether @p plan's face is to have points that are no other face's outline's (pinsOf).
    bool pinned(const FacePlan& plan) const {
        return !plan.pins.empty() || !plan.lying.empty() || !plan.sides.empty() ||
               std::any_of(pinches_.begin(), pinches_.end(),
                           [&](const Pinch& p) {
                               return p.faces[0] == plan.face || p.faces[1] == plan.face;
                           }) ||
               std::any_of(hugging_.begin(), hugging_.end(),
                           [&](const Hugging& h) { return h.face == plan.face; });
    }

    static int finer(int steps, int times) {
        return static_cast<int>(std::min<std::int64_t>(static_cast<std::int64_t>(steps) << times,
                                                       std::max(steps, kMostSteps)));
    }

    /// The edge along @p side of @p plan's rectangle, where it is one that can be cut again.
    const Edge* sideOf(const FacePlan& plan, Side side) const {
        if (!plan.rectangle) return nullptr;
        const auto& on = plan.rectangle->sides[side];
        if (on.empty() || importEdges_.count(on.front()->edge) != 0) return nullptr;
        return on.front()->edge;
    }

    int chordsOn(const Edge& e) const {
        const auto found = steps_.find(&e);
        if (found != steps_.end()) return found->second;
        const auto sampled = imported_.find(&e);
        return sampled != imported_.end() ? static_cast<int>(sampled->second.points.size()) - 1 : 1;
    }

    /// The cells a face cut by its outline has along @p dir by its surface: one where the surface
    /// is straight that way, however fine it is cut.
    static int ownCount(const FacePlan& plan, std::size_t dir) {
        return plan.straight[dir] ? 1 : finer(std::max(plan.own[dir], 1), plan.finer);
    }

    /// Raised until nothing changes: a rectangle's opposite sides alike, and the edges that run
    /// all the way across an outline's box.
    void raise() {
        for (std::size_t pass = 0; pass <= exact_.edges().size(); ++pass) {
            bool changed = false;
            for (FacePlan& plan : plans_) {
                if (!plan.rectangle && !plan.outline) continue;
                for (std::size_t dir = 0; dir < 2; ++dir) {
                    std::vector<const Edge*> edges;
                    int n = plan.rectangle ? plan.own[dir] : ownCount(plan, dir);
                    if (plan.rectangle) {
                        for (const Side side : dir == 0 ? std::array<Side, 2>{kBottom, kTop}
                                                        : std::array<Side, 2>{kLeft, kRight}) {
                            const auto& on = plan.rectangle->sides[side];
                            if (on.empty()) continue;
                            n = std::max(n, chordsOn(*on.front()->edge));
                            if (const Edge* edge = sideOf(plan, side)) edges.push_back(edge);
                        }
                    } else if (n > 1) {
                        for (const Edge* edge : plan.across[dir]) {
                            n = std::max(n, chordsOn(*edge));
                            if (importEdges_.count(edge) == 0) edges.push_back(edge);
                        }
                    }
                    n = std::min(n, kMostSteps);
                    // A count minorSegments sets is not raised: an edge another face cuts finer
                    // leaves the sides unlike, and the face is cut by its outline.
                    if (plan.fixed[dir] > 0) n = finer(plan.fixed[dir], plan.finer);
                    plan.steps[dir] = n;
                    for (const Edge* edge : edges) {
                        int& count = steps_[edge];
                        if (count < n) {
                            count = n;
                            changed = true;
                        }
                    }
                }
            }
            if (!changed) break;
        }
    }

    /// About how many facets the curved faces are to be cut into.
    double aboutHowMany() const {
        double facets = 0.0;
        for (const FacePlan& plan : plans_) {
            if (!plan.rectangle && !plan.outline) continue;
            facets += static_cast<double>(plan.steps[0]) * static_cast<double>(plan.steps[1]);
        }
        for (const auto& [edge, steps] : steps_) facets += steps;
        return facets;
    }

    /// Whether no face is cut into more facets than its budget: refused before any is cut, since a
    /// drawing's scale can ask a torus for 4096 by 4096 (the final review's I2).
    bool withinBudget() {
        for (const FacePlan& plan : plans_) {
            if (!plan.rectangle && !plan.outline) continue;
            const double facets =
                static_cast<double>(plan.steps[0]) * static_cast<double>(plan.steps[1]);
            const FacetResolution& resolution = *plan.resolution;
            if (resolution.mostFacetsPerFace > 0 && !resolution.coarsens &&
                facets > static_cast<double>(resolution.mostFacetsPerFace)) {
                refuse(*plan.face, "would be cut into " + std::to_string(plan.steps[0]) + " by " +
                                       std::to_string(plan.steps[1]) + " facets, more than the " +
                                       std::to_string(resolution.mostFacetsPerFace) +
                                       " a face may be: a chord tolerance of " +
                                       math::toDecimalString(resolution.chordTolerance) +
                                       " is too fine for it");
                return false;
            }
        }
        return true;
    }

    /// Cuts @p plan's face twice as fine from now on: its own grid, and its curved edges, added to
    /// @p edges.
    void cutFiner(FacePlan& plan, std::unordered_set<const Edge*>& edges) const {
        ++plan.finer;
        for (const Wire* wire : wiresOf(*plan.face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                if (curved(*he->edge) && importEdges_.count(he->edge) == 0) {
                    edges.insert(he->edge);
                }
            }
        }
    }

    // Each edge's points once, so the faces either side share them, from its half-edge's origin
    // to its end; each chord's edge, by its ends.
    void sampleEdges() {
        samples_ = imported_;
        // What is cut at equal steps: the sides of a grid, and an edge all the way across.
        std::unordered_set<const Edge*> even;
        std::unordered_map<const Edge*, std::vector<OnOutline>> onOutline;
        for (FacePlan& plan : plans_) {
            if (plan.rectangle && plan.grid) {
                for (const auto& side : plan.rectangle->sides) {
                    for (const HalfEdge* h : side) even.insert(h->edge);
                }
                continue;
            }
            if (plan.rectangle && !plan.outline) {
                // Its sides cannot agree (a count minorSegments or a revolve's axis sets, against
                // another face's): by its outline.
                std::string why;
                plan.outline = outlineOf(*plan.face, tolerance_, limit_, why);
                for (const auto& side : plan.rectangle->sides) {
                    for (const HalfEdge* h : side) even.insert(h->edge);
                }
            }
            if (!plan.outline) continue;
            for (std::size_t dir = 0; dir < 2; ++dir) {
                if (plan.steps[dir] < 2) continue;
                for (const Edge* edge : plan.across[dir]) even.insert(edge);
            }
            for (const auto& loop : plan.outline->loops) {
                for (const FaceOutline::Run& run : loop) {
                    auto& on = onOutline[run.h->edge];
                    if (on.empty() || on.front().plan != &plan) on.push_back({&plan, &run});
                }
            }
        }
        for (const auto& e : exact_.edges()) {
            const auto count = steps_.find(&e);
            if (count == steps_.end()) continue;
            const HalfEdge* he = e.halfEdge;
            const topo::Vertex* end = he->twin != nullptr   ? he->twin->origin
                                      : he->next != nullptr ? he->next->origin
                                                            : nullptr;
            if (end == nullptr) continue;
            Samples s;
            const auto on = onOutline.find(&e);
            if (e.exactCurve && even.count(&e) == 0 && on != onOutline.end()) {
                s.at = alongLines(e, count->second, on->second);
            } else {
                const int n = e.exactCurve ? count->second : 1;
                for (int k = 0; k <= n; ++k) {
                    s.at.push_back(e.curveStart + (e.curveEnd - e.curveStart) *
                                                      static_cast<double>(k) /
                                                      static_cast<double>(n));
                }
            }
            addTouches(e, s.at);
            const auto touches = touches_.find(&e);
            s.points.reserve(s.at.size());
            s.points.push_back(he->origin->point);
            for (std::size_t k = 1; k + 1 < s.at.size(); ++k) {
                s.points.push_back(e.exactCurve->evaluate(s.at[k]));
                if (touches == touches_.end()) continue;
                for (const auto& [t, point] : touches->second) {
                    if (t == s.at[k]) s.points.back() = point;  // the same point of both
                }
            }
            s.points.push_back(end->point);
            samples_.emplace(&e, std::move(s));
        }
        for (const auto& arcs : together_) cutTogether(arcs);
        for (const auto& branches : beside_) cutAbreast(branches);
        chordOf_.clear();
        for (const auto& e : exact_.edges()) {
            const auto sampled = samples_.find(&e);
            if (sampled != samples_.end()) noteChords(&e, sampled->second.points);
        }
    }

    /// Of two exact edges with a chord between the same two points (two bodies touching along a
    /// rim, as a part of two cylinders stood one on the other has), the first in the solid's order
    /// names it. An edge met again keeps its last chord.
    void noteChords(const Edge* edge, const std::vector<Vec3>& points) {
        for (std::size_t k = 0; k + 1 < points.size(); ++k) {
            auto a = keyOf(points[k]);
            auto b = keyOf(points[k + 1]);
            if (b < a) std::swap(a, b);
            const ChordOf chord{edge, static_cast<int>(k), static_cast<int>(points.size()) - 1};
            const auto placed = chordOf_.emplace(std::make_pair(a, b), chord);
            if (!placed.second && placed.first->second.edge == edge) placed.first->second = chord;
        }
    }

    /// How far a chord of @p e turns, its curve's whole turning shared among them; none where it is
    /// straight.
    double turnOfChords(const Edge& e) const {
        if (!curved(e)) return 0.0;
        std::vector<Vec3> dense;
        constexpr int kDense = 64;
        for (int i = 0; i <= kDense; ++i) {
            dense.push_back(
                e.exactCurve->evaluate(e.curveStart + (e.curveEnd - e.curveStart) * i / kDense));
        }
        const auto cut = samples_.find(&e);
        const std::size_t chords = cut != samples_.end() ? cut->second.points.size() - 1 : 1;
        return turningOf(dense, roundingChord(dense)) / static_cast<double>(chords);
    }

    /// Cuts the rim of @p plan's face, a flat one with holes, finer from now on until its chords
    /// turn half as much as its holes': a hole that touches a round rim from inside is within the
    /// rim's chords there only where they turn less than its own, however fine both are. False
    /// where they do already.
    bool cutRimFiner(const FacePlan& plan) {
        if (!plan.flat || plan.face->innerLoops.empty()) return false;
        double least = std::numeric_limits<double>::infinity();
        for (const Wire* wire : plan.face->innerLoops) {
            for (const HalfEdge* he : loopOf(wire)) {
                const double turn = turnOfChords(*he->edge);
                if (turn > 0.0) least = std::min(least, turn);
            }
        }
        bool any = false;
        for (const HalfEdge* he : loopOf(plan.face->outerLoop)) {
            const double turn = turnOfChords(*he->edge);
            if (importEdges_.count(he->edge) != 0 || !(turn > 0.51 * least)) continue;
            halvings_[he->edge] += static_cast<int>(std::ceil(std::log2(turn / (0.51 * least))));
            any = true;
        }
        return any;
    }

    /// Finds where the edges of @p plan's face touch a seam of it, or one another or themselves
    /// away from their ends: nothing has put a corner there (a seam is no edge of the solid's),
    /// and between two chords of each the one is on the wrong side of the other however fine they
    /// are. Each such place is a point of both from now on. False where there is none that is not
    /// one already.
    bool findTouches(const FacePlan& plan) {
        if (!plan.outline) return false;
        std::vector<const Edge*> seams;
        std::vector<const Edge*> others;
        for (const Wire* wire : wiresOf(*plan.face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                const Edge* e = he->edge;
                if (!e->exactCurve || importEdges_.count(e) != 0) continue;
                const bool seam = he->twin != nullptr && he->twin->face == plan.face;
                auto& to = seam ? seams : others;
                if (std::find(to.begin(), to.end(), e) == to.end()) to.push_back(e);
            }
        }
        const double within = 10.0 * tolerance_.linear;
        bool any = false;
        for (const Edge* seam : seams) {
            const geo::Curve3& line = *seam->exactCurve;
            const auto nearest = [&](const Vec3& p) { return nearestOn(*seam, p); };
            for (const Edge* edge : others) {
                const geo::Curve3& curve = *edge->exactCurve;
                const double t0 = edge->curveStart;
                const double t1 = edge->curveEnd;
                const auto off = [&](double t) {
                    const Vec3 p = curve.evaluate(t);
                    return (p - line.evaluate(nearest(p))).length();
                };
                constexpr int kTries = 256;
                std::vector<double> dense;
                dense.reserve(kTries + 1);
                for (int i = 0; i <= kTries; ++i) dense.push_back(off(t0 + (t1 - t0) * i / kTries));
                for (std::size_t i = 1; i + 1 < dense.size(); ++i) {
                    if (dense[i] > dense[i - 1] || dense[i] > dense[i + 1]) continue;
                    const double from = t0 + (t1 - t0) * (static_cast<double>(i) - 1.0) / kTries;
                    const double to = t0 + (t1 - t0) * (static_cast<double>(i) + 1.0) / kTries;
                    const double t = lowest(off, from, to);
                    const Vec3 p = curve.evaluate(t);
                    const double at = nearest(p);
                    const auto atEnd = [&](const Edge& e) {
                        return (p - e.halfEdge->origin->point).length() <= within ||
                               (p - e.halfEdge->next->origin->point).length() <= within;
                    };
                    if (off(t) > within || atEnd(*edge) || atEnd(*seam) ||
                        nearCorner(*edge, (t - t0) / (t1 - t0), *seam)) {
                        continue;
                    }
                    any = noteTouch(*seam, at, *edge, t, p) || any;
                }
            }
        }
        std::vector<Tried> tried;
        tried.reserve(others.size());
        for (const Edge* edge : others) tried.emplace_back(*edge);
        for (std::size_t i = 0; i < tried.size(); ++i) {
            for (std::size_t j = i; j < tried.size(); ++j) {
                any = findTouchesOf(tried[i], tried[j]) || any;
            }
        }
        return any;
    }

    /// An edge looked at in many places, for where it comes near another.
    struct Tried {
        static constexpr int kTries = 256;

        explicit Tried(const Edge& e) : edge(&e) {
            points.reserve(kTries + 1);
            for (int i = 0; i <= kTries; ++i) {
                points.push_back(at(static_cast<double>(i) / kTries));
                box.expand(points.back());
                if (i > 0) {
                    step = std::max(step, (points.back() - points[points.size() - 2]).length());
                }
            }
        }
        Vec3 at(double share) const {
            return edge->exactCurve->evaluate(edge->curveStart +
                                              (edge->curveEnd - edge->curveStart) * share);
        }

        const Edge* edge;
        std::vector<Vec3> points;
        math::BoundingBox box;
        double step = 0.0;  ///< the longest between two of them
    };

    /// Where @p f is least between @p a and @p b, by golden section.
    template <typename F>
    static double lowest(const F& f, double a, double b) {
        constexpr double kGolden = 0.6180339887498949;
        double x = b - kGolden * (b - a);
        double y = a + kGolden * (b - a);
        double atX = f(x);
        double atY = f(y);
        for (int k = 0; k < 45; ++k) {
            if (atX <= atY) {
                b = y;
                y = x;
                atY = atX;
                x = b - kGolden * (b - a);
                atX = f(x);
            } else {
                a = x;
                x = y;
                atX = atY;
                y = a + kGolden * (b - a);
                atY = f(y);
            }
        }
        return 0.5 * (a + b);
    }

    /// Finds where @p one and @p other (which may be the same) touch away from their ends, as
    /// findTouches.
    bool findTouchesOf(const Tried& first, const Tried& second) {
        constexpr int kTries = Tried::kTries;
        constexpr int kApart = kTries / 16;  // of one edge: nearer than this is the same place
        const Edge& one = *first.edge;
        const Edge& other = *second.edge;
        const double step = std::max(first.step, second.step);
        math::BoundingBox round = first.box;
        round.expand(first.box.min() - Vec3(step, step, step));
        round.expand(first.box.max() + Vec3(step, step, step));
        if (!round.intersects(second.box)) return false;
        const double within = 10.0 * tolerance_.linear;
        const std::vector<Vec3>& a = first.points;
        const std::vector<Vec3>& b = second.points;
        // Each one's nearest of the other's, where they come nearest one another.
        std::vector<std::pair<double, int>> nearest;
        for (int i = 0; i <= kTries; ++i) {
            std::pair<double, int> best{std::numeric_limits<double>::infinity(), 0};
            for (int j = 0; j <= kTries; ++j) {
                if (&one == &other) {
                    const int apart = std::abs(i - j);
                    if (std::min(apart, kTries - apart) < kApart) continue;
                }
                const double d =
                    (a[static_cast<std::size_t>(i)] - b[static_cast<std::size_t>(j)]).length();
                best = std::min(best, {d, j});
            }
            nearest.push_back(best);
        }
        const auto atEnd = [&](const Vec3& p, const Edge& e) {
            return (p - e.halfEdge->origin->point).length() <= within ||
                   (p - e.halfEdge->next->origin->point).length() <= within;
        };
        bool any = false;
        for (std::size_t i = 1; i + 1 < nearest.size(); ++i) {
            if (nearest[i].first > step || nearest[i].first > nearest[i - 1].first ||
                nearest[i].first > nearest[i + 1].first) {
                continue;
            }
            const double middle = static_cast<double>(nearest[i].second) / kTries;
            double y = middle;
            const auto away = [&](double x) {
                const Vec3 from = first.at(x);
                const auto to = [&](double share) { return (from - second.at(share)).length(); };
                y = lowest(to, std::max(0.0, middle - 2.0 / kTries),
                           std::min(1.0, middle + 2.0 / kTries));
                return to(y);
            };
            const double x = lowest(away, static_cast<double>(i - 1) / kTries,
                                    static_cast<double>(i + 1) / kTries);
            const double off = away(x);
            const Vec3 p = first.at(x);
            if (off > within || atEnd(p, one) || atEnd(p, other) || nearCorner(one, x, other)) {
                continue;
            }
            any = noteTouch(one, one.curveStart + (one.curveEnd - one.curveStart) * x, other,
                            other.curveStart + (other.curveEnd - other.curveStart) * y, p) ||
                  any;
        }
        return any;
    }

    /// Whether @p one, from @p share along it to an end of it, runs as near @p other as if it
    /// touched it all the way: two that leave a corner the same way, there still too near to tell
    /// apart.
    bool nearCorner(const Edge& one, double share, const Edge& other) const {
        if (&one == &other) return false;
        const double within = 20.0 * tolerance_.linear;
        for (const double end : {0.0, 1.0}) {
            constexpr int kTries = 8;
            bool all = true;
            for (int i = 1; i <= kTries && all; ++i) {
                const double at = share + (end - share) * i / kTries;
                const Vec3 p =
                    one.exactCurve->evaluate(one.curveStart + (one.curveEnd - one.curveStart) * at);
                all = (other.exactCurve->evaluate(nearestOn(other, p)) - p).length() <= within;
            }
            if (all) return true;
        }
        return false;
    }

    /// Notes that @p seam, a seam or any other edge, and @p edge touch at @p p, at @p seamAt and
    /// @p edgeAt of their curves; false where that is known.
    bool noteTouch(const Edge& seam, double seamAt, const Edge& edge, double edgeAt,
                   const Vec3& p) {
        // Where three meet, or an edge touches itself on a seam, at one point.
        Vec3 at = p;
        for (const Vec3& place : places_) {
            if ((place - p).length() <= 20.0 * tolerance_.linear) at = place;
        }
        const auto [edgePlace, edgeNew] = addTouch(edge, edgeAt, at);
        const auto [seamPlace, seamNew] = addTouch(seam, seamAt, at);
        if (!edgeNew && !seamNew) return false;
        for (const bool ahead : {true, false}) {
            for (const bool other : {true, false}) {
                noteBeside({&edge, edgePlace, ahead}, {&seam, seamPlace, other});
            }
        }
        return true;
    }

    /// The parameter of @p edge's curve nearest @p p, within the edge.
    static double nearestOn(const Edge& edge, const Vec3& p) {
        const geo::Curve3& curve = *edge.exactCurve;
        const auto [lo, hi] = std::minmax(edge.curveStart, edge.curveEnd);
        double t = curve.closestParameter(p);
        if (curve.periodic()) {
            const double period = curve.range().max - curve.range().min;
            t += period * std::round((0.5 * (lo + hi) - t) / period);
        }
        return std::clamp(t, lo, hi);
    }

    /// One way along an edge from a point of it: from the parameter @p at of its curve, towards
    /// its end (its curve's `curveEnd`) or its start.
    struct Branch {
        const Edge* edge = nullptr;
        double at = 0.0;
        bool ahead = true;

        bool operator==(const Branch& other) const {
            return edge == other.edge && at == other.at && ahead == other.ahead;
        }
        /// The way it leaves by.
        Vec3 way() const {
            const bool forward = (edge->curveEnd > edge->curveStart) == ahead;
            return edge->exactCurve->derivatives(at).d1.normalized() * (forward ? 1.0 : -1.0);
        }
    };

    /// Finds where edges of @p plan's face meet without crossing, to be cut alike there from now
    /// on: pinches, edges that hug it, cusps, corners on an edge, and touches. False where none is
    /// new.
    bool cutWhereTheyMeet(const FacePlan& plan) {
        const bool pinched = findPinches(plan);
        return findHugging(plan) || pinched || findCusps(plan) || findCornersOnEdges(plan) ||
               findTouches(plan);
    }

    /// An edge of other faces that leaves a corner of a curved face along its surface, and only
    /// then rises off it: the face's facets have corners under the edge's first points, or they
    /// would run through its chords however fine both were cut.
    struct Hugging {
        const Face* face = nullptr;
        Vec3 corner;
        Branch edge;
    };

    /// Whether @p plan's surface is straight one way: a curved face's facets are strips along it,
    /// and what touches it does so all along one (cutAlikeAlong).
    static bool isStraight(const FacePlan& plan) {
        std::array<bool, 2> straight = plan.straight;
        if (const auto& r = plan.rectangle) {
            straight = straightWays(*plan.face->exactSurface, r->u0, r->u1, r->v0, r->v1);
        }
        return straight[0] || straight[1];
    }

    /// Finds the edges that hug @p plan's face; false where none is new.
    bool findHugging(const FacePlan& plan) {
        if (plan.flat || plan.imported || isStraight(plan)) return false;
        const double within = 10.0 * tolerance_.linear;
        const Corners face = cornersOf(plan);
        bool any = false;
        for (const topo::Vertex* corner : face.corners) {
            const Vec3& p = corner->point;
            const Vec3 up = facingAtPoint(*plan.face, p);
            for (const auto& edge : exact_.edges()) {
                const HalfEdge* h = edge.halfEdge;
                if (!edge.alive || h == nullptr || h->twin == nullptr || !curved(edge) ||
                    h->face == plan.face || h->twin->face == plan.face ||
                    importEdges_.count(&edge) != 0) {
                    continue;
                }
                for (const bool ahead : {true, false}) {
                    if (((ahead ? h : h->next)->origin->point - p).length() > within) continue;
                    const Branch branch{&edge, ahead ? edge.curveStart : edge.curveEnd, ahead};
                    if (std::abs(branch.way().dot(up)) > 1e-6) continue;
                    any = noteHugging({plan.face, p, branch}) || any;
                }
            }
        }
        return any;
    }

    /// False where @p hug is known.
    bool noteHugging(const Hugging& hug) {
        if (std::any_of(hugging_.begin(), hugging_.end(), [&](const Hugging& other) {
                return other.face == hug.face && other.edge == hug.edge;
            })) {
            return false;
        }
        hugging_.push_back(hug);
        return true;
    }

    /// Where two curved faces that face opposite ways touch at a corner of both, and the material
    /// between them there, bounded by the same two edges, thins out to nothing: a hole that touches
    /// a ball's skin from inside. Each has the corner's facet up to the edges' first points, and
    /// the two are one another's back.
    struct Pinch {
        std::array<const Face*, 2> faces{};
        Vec3 corner;
        std::array<Branch, 2> edges;  ///< the ways the two leave it by
    };

    /// The parts of @p plan's face round each corner of it, or several at one place: between two of
    /// its edges next to one another there, less than half a turn apart.
    std::vector<std::pair<Vec3, std::array<Branch, 2>>> wedgesOf(const FacePlan& plan) const {
        std::vector<std::pair<Vec3, std::array<Branch, 2>>> out;
        if (plan.face->exactSurface == nullptr) return out;
        const double within = 10.0 * tolerance_.linear;
        const Corners face = cornersOf(plan);
        std::vector<char> done(face.corners.size(), 0);
        for (std::size_t c = 0; c < face.corners.size(); ++c) {
            if (done[c] != 0) continue;
            const Vec3& p = face.corners[c]->point;
            std::vector<Branch> there;
            for (std::size_t d = c; d < face.corners.size(); ++d) {
                if (done[d] != 0 || (face.corners[d]->point - p).length() > within) continue;
                done[d] = 1;
                const std::vector<Branch>& more = face.at.at(face.corners[d]);
                there.insert(there.end(), more.begin(), more.end());
            }
            if (there.size() < 2) continue;
            const Vec3 out1 = there.front().way();
            const Vec3 up = facingAtPoint(*plan.face, p);
            const Vec3 across = up.cross(out1);
            if (!(across.length() > 0.5)) continue;
            const auto angleOf = [&](const Branch& branch) {
                const Vec3 way = branch.way();
                const double angle = std::atan2(way.dot(across), way.dot(out1));
                return angle < -1e-9 ? angle + math::kTwoPi : angle;
            };
            std::vector<std::pair<double, Branch>> round;
            round.reserve(there.size());
            for (const Branch& branch : there) round.emplace_back(angleOf(branch), branch);
            std::stable_sort(round.begin(), round.end(),
                             [](const auto& a, const auto& b) { return a.first < b.first; });
            for (std::size_t k = 0; k < round.size(); ++k) {
                const auto& [from, one] = round[k];
                const auto& [to, other] = round[(k + 1) % round.size()];
                double between = to - from;
                if (between <= 0.0) between += math::kTwoPi;
                if (!(between < math::kPi) || one.edge == other.edge) continue;
                // The face is on its half-edges' left, seen from outside.
                const HalfEdge* h = one.edge->halfEdge->face == plan.face
                                        ? one.edge->halfEdge
                                        : one.edge->halfEdge->twin;
                const bool outOfIt = (h == one.edge->halfEdge) == one.ahead;
                if (outOfIt) out.push_back({p, {one, other}});
            }
        }
        return out;
    }

    /// The outward normal of curved @p face at @p p on it.
    static Vec3 facingAtPoint(const Face& face, const Vec3& p) {
        const math::Vec2 uv = face.exactSurface->invert(p);
        return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
    }

    /// Finds the pinches of @p plan's face; false where none is new.
    bool findPinches(const FacePlan& plan) {
        if (plan.flat || plan.imported) return false;
        bool any = false;
        for (const auto& wedge : wedgesOf(plan)) {
            const auto& corner = wedge.first;
            const auto& edges = wedge.second;
            const auto beyond = [&](const Edge& edge) -> const Face* {
                const HalfEdge* h = edge.halfEdge;
                if (h->twin == nullptr) return nullptr;
                return h->face == plan.face ? h->twin->face : h->face;
            };
            const Face* other = beyond(*edges[0].edge);
            const auto found = planOf_.find(other);
            if (other == nullptr || other == plan.face || other != beyond(*edges[1].edge) ||
                found == planOf_.end() || found->second->flat || found->second->imported) {
                continue;
            }
            const Vec3 up = facingAtPoint(*plan.face, corner);
            if (up.dot(facingAtPoint(*other, corner)) > -1.0 + 1e-6) continue;
            const bool known = std::any_of(pinches_.begin(), pinches_.end(), [&](const Pinch& p) {
                return p.edges == edges || (p.edges[0] == edges[1] && p.edges[1] == edges[0]);
            });
            if (known) continue;
            for (const auto& [place, theirs] : wedgesOf(*found->second)) {
                if (!(theirs[0] == edges[1]) || !(theirs[1] == edges[0])) continue;
                pinches_.push_back({{plan.face, other}, corner, edges});
                any = true;
                break;
            }
        }
        return any;
    }

    /// The first points of @p pinch's two edges, away from its corner.
    std::optional<std::array<Vec3, 2>> acrossPinch(const Pinch& pinch) const {
        std::array<Vec3, 2> out;
        for (std::size_t k = 0; k < 2; ++k) {
            const Branch& branch = pinch.edges[k];
            const auto cut = samples_.find(branch.edge);
            if (cut == samples_.end() || cut->second.points.size() < 2) return std::nullopt;
            const std::vector<Vec3>& points = cut->second.points;
            out[k] = branch.ahead ? points[1] : points[points.size() - 2];
        }
        return out;
    }

    /// Takes the facets that are one another's back at a pinch out of faces_: there is nothing
    /// between them.
    void closePinches() {
        std::set<std::size_t> out;
        for (const Pinch& pinch : pinches_) {
            const auto across = acrossPinch(pinch);
            if (!across) continue;
            const std::set<Key> want{keyOf(pinch.corner), keyOf((*across)[0]), keyOf((*across)[1])};
            std::array<std::size_t, 2> found{faces_.size(), faces_.size()};
            for (std::size_t k = 0; k < faces_.size(); ++k) {
                const SolidSewer::InputFace& facet = faces_[k];
                if (facet.points.size() != 3 || !facet.holes.empty()) continue;
                for (std::size_t side = 0; side < 2; ++side) {
                    if (facet.facetOf != pinch.faces[side]) continue;
                    std::set<Key> has;
                    for (const Vec3& p : facet.points) has.insert(keyOf(p));
                    if (has == want) found[side] = k;
                }
            }
            if (std::max(found[0], found[1]) < faces_.size())
                out.insert(found.begin(), found.end());
        }
        for (auto k = out.rbegin(); k != out.rend(); ++k) {
            faces_.erase(faces_.begin() + static_cast<std::ptrdiff_t>(*k));
        }
    }

    /// The corners of @p plan's face, in its loops' order, and the ways its edges leave each by.
    struct Corners {
        std::vector<const topo::Vertex*> corners;
        std::unordered_map<const topo::Vertex*, std::vector<Branch>> at;
    };
    static Corners cornersOf(const FacePlan& plan) {
        Corners out;
        for (const Wire* wire : wiresOf(*plan.face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                const Edge& edge = *he->edge;
                if (!edge.exactCurve) continue;
                const bool ahead = he == edge.halfEdge;
                const Branch from{&edge, ahead ? edge.curveStart : edge.curveEnd, ahead};
                const Branch to{&edge, ahead ? edge.curveEnd : edge.curveStart, !ahead};
                for (const auto& [corner, branch] :
                     {std::pair{he->origin, from}, std::pair{he->next->origin, to}}) {
                    auto& there = out.at[corner];
                    if (there.empty()) out.corners.push_back(corner);
                    if (std::find(there.begin(), there.end(), branch) == there.end()) {
                        there.push_back(branch);
                    }
                }
            }
        }
        return out;
    }

    /// Finds the corners of @p plan's face that lie on an edge of it away from its ends: a hole's
    /// wall that touches the side of a part ends there, on the side's own edge. That edge's chord
    /// past the corner would leave it on the wrong side, however short. False where none is new.
    bool findCornersOnEdges(const FacePlan& plan) {
        const Corners face = cornersOf(plan);
        const double within = 10.0 * tolerance_.linear;
        std::vector<const Edge*> edges;
        for (const topo::Vertex* corner : face.corners) {
            for (const Branch& branch : face.at.at(corner)) {
                if (importEdges_.count(branch.edge) == 0 &&
                    std::find(edges.begin(), edges.end(), branch.edge) == edges.end()) {
                    edges.push_back(branch.edge);
                }
            }
        }
        bool any = false;
        for (const Edge* edge : edges) {
            const Vec3& start = edge->halfEdge->origin->point;
            const Vec3& end = edge->halfEdge->next->origin->point;
            for (const topo::Vertex* corner : face.corners) {
                const Vec3& p = corner->point;
                if ((p - start).length() <= within || (p - end).length() <= within) continue;
                const double t = nearestOn(*edge, p);
                if ((edge->exactCurve->evaluate(t) - p).length() > within) continue;
                const auto [place, added] = addTouch(*edge, t, p);
                if (!added) continue;
                any = true;
                for (const Branch& branch : face.at.at(corner)) {
                    for (const bool ahead : {true, false}) noteBeside({edge, place, ahead}, branch);
                }
            }
        }
        return any;
    }

    /// Finds the corners of @p others that lie on @p plan's curved face, and the edges of them that
    /// do from end to end: a pocket's, that just reaches a rod's skin. The skin's facets run inside
    /// it, through the pocket's wall, unless they have that corner and that edge too. False where
    /// none is new.
    bool findCornersOnFace(FacePlan& plan, const std::vector<const Face*>& others) {
        const Face& face = *plan.face;
        const geo::Surface& s = *face.exactSurface;
        const double within = 10.0 * tolerance_.linear;
        const auto on = [&](const Vec3& p) {
            const math::Vec2 uv = s.invert(p);
            return (s.evaluate(uv.x, uv.y) - p).length() <= within;
        };
        std::unordered_set<const topo::Vertex*> own;
        std::vector<const Edge*> ownEdges;
        for (const Wire* wire : wiresOf(face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                own.insert(he->origin);
                if (importEdges_.count(he->edge) == 0) ownEdges.push_back(he->edge);
            }
        }
        bool any = false;
        // One on an edge of the face's own is that edge's to have; one at a corner of it is there.
        const auto pinned = [&](const Vec3& p) {
            const auto near = [&](const Vec3& q) { return (q - p).length() <= within; };
            if (std::any_of(own.begin(), own.end(),
                            [&](const auto* v) { return near(v->point); }) ||
                std::any_of(plan.pins.begin(), plan.pins.end(), near)) {
                return;
            }
            for (const Edge* edge : ownEdges) {
                const double t = nearestOn(*edge, p);
                if (!near(edge->exactCurve->evaluate(t))) continue;
                any = addTouch(*edge, t, p).second || any;
                return;
            }
            plan.pins.push_back(p);
            any = true;
        };
        std::set<const Edge*> seen(ownEdges.begin(), ownEdges.end());
        for (const Face* other : others) {
            if (other == &face) continue;
            for (const Wire* wire : wiresOf(*other)) {
                for (const HalfEdge* he : loopOf(wire)) {
                    const Edge& edge = *he->edge;
                    const bool start = on(he->origin->point);
                    if (start) pinned(he->origin->point);
                    if (!seen.insert(&edge).second || !edge.exactCurve || !start ||
                        !on(he->next->origin->point)) {
                        continue;
                    }
                    constexpr int kPlaces = 8;
                    bool all = true;
                    for (int i = 1; i < kPlaces && all; ++i) {
                        all = on(edge.exactCurve->evaluate(
                            edge.curveStart + (edge.curveEnd - edge.curveStart) * i / kPlaces));
                    }
                    if (!all || std::find(plan.lying.begin(), plan.lying.end(), &edge) !=
                                    plan.lying.end()) {
                        continue;
                    }
                    plan.lying.push_back(&edge);
                    any = true;
                }
            }
        }
        return any;
    }

    /// Finds where edges of @p faces touch another of them that they are no edge of: a bore along
    /// the inside of a rod's skin touches every rim the rod has on the way. A chord of the rim past
    /// that point would leave the bore's side through the rim, however short. False where none is
    /// new.
    bool findEdgesOnFaces(const std::set<FacePlan*>& faces) {
        constexpr int kTries = 256;
        const double within = 10.0 * tolerance_.linear;
        bool any = false;
        for (const FacePlan& plan : plans_) {
            if (faces.count(const_cast<FacePlan*>(&plan)) == 0) continue;
            for (const Wire* wire : wiresOf(*plan.face)) {
                for (const HalfEdge* he : loopOf(wire)) {
                    const Edge& edge = *he->edge;
                    if (!curved(edge) || importEdges_.count(&edge) != 0) continue;
                    for (const FacePlan* other : faces) {
                        if (other == &plan || other->face == plan.face ||
                            (he->twin != nullptr && he->twin->face == other->face)) {
                            continue;
                        }
                        any = findTouchesOn(edge, *plan.face, *other->face, kTries, within) || any;
                    }
                }
            }
        }
        return any;
    }

    /// findEdgesOnFaces, for @p edge, one of @p touching's, and @p face, with @p tries places along
    /// the edge to start from.
    bool findTouchesOn(const Edge& edge, const Face& touching, const Face& face, int tries,
                       double within) {
        const geo::Surface& surface = *face.exactSurface;
        const auto pointAt = [&](double share) {
            return edge.exactCurve->evaluate(edge.curveStart +
                                             (edge.curveEnd - edge.curveStart) * share);
        };
        const auto off = [&](double share) {
            const Vec3 p = pointAt(share);
            const math::Vec2 uv = surface.invert(p);
            return (surface.evaluate(uv.x, uv.y) - p).length();
        };
        std::vector<double> dense;
        for (int i = 0; i <= tries; ++i) dense.push_back(off(static_cast<double>(i) / tries));
        // One that runs along the surface (another face of the edge's own cylinder) touches it
        // nowhere in particular.
        const auto near = std::count_if(dense.begin(), dense.end(),
                                        [within](double away) { return away <= within; });
        if (2 * near > tries) return false;
        const bool straight = isStraight(*planOf_.at(&face));
        bool any = false;
        for (std::size_t i = 1; i + 1 < dense.size(); ++i) {
            if (dense[i] > dense[i - 1] || dense[i] > dense[i + 1]) continue;
            const double share = lowest(off, (static_cast<double>(i) - 1.0) / tries,
                                        (static_cast<double>(i) + 1.0) / tries);
            const Vec3 p = sharedTouch(pointBeside(face, pointAt(share), within), within);
            if (off(share) > within || (p - edge.halfEdge->origin->point).length() <= within ||
                (p - edge.halfEdge->next->origin->point).length() <= within) {
                continue;
            }
            const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) * share;
            const auto [place, added] = addTouch(edge, t, p);
            any = cutAlikeAlong(edge, place, p, touching, face) || added || any;
            // One that bends both ways touches at that point alone: the edge hugs it both ways.
            if (straight) continue;
            for (const bool ahead : {true, false}) {
                any = noteHugging({&face, p, {&edge, place, ahead}}) || any;
            }
        }
        return any;
    }

    /// The point an edge of @p face is cut at @p within reach of @p p, or @p p where none is:
    /// where an edge touches a face is found by how far off it is, which tells far less along it
    /// than across.
    Vec3 pointBeside(const Face& face, const Vec3& p, double within) const {
        for (const Wire* wire : wiresOf(face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                const auto cut = samples_.find(he->edge);
                if (cut == samples_.end()) continue;
                const std::vector<Vec3>& points = cut->second.points;
                const auto found = std::find_if(points.begin(), points.end(), [&](const Vec3& q) {
                    return (q - p).length() <= within;
                });
                if (found != points.end()) return *found;
            }
        }
        return p;
    }

    /// The place an edge is known to touch something at @p within reach of @p p, or @p p where
    /// there is none: two rims that touch, each of a face the other's touches, have one point there
    /// and not one each.
    Vec3 sharedTouch(const Vec3& p, double within) const {
        const auto known = std::find_if(places_.begin(), places_.end(), [&](const Vec3& place) {
            return (place - p).length() <= within;
        });
        return known != places_.end() ? *known : p;
    }

    /// Where @p one and @p other touch along a straight line through @p p, on @p edge at @p place:
    /// the edges that leave that line the same way elsewhere on it are cut alike from now on, as
    /// those that leave one point of it are. The facets of the two then run along it in strips that
    /// are as wide at both ends, and not across one another. False where none is new.
    bool cutAlikeAlong(const Edge& edge, double place, const Vec3& p, const Face& one,
                       const Face& other) {
        const double within = 10.0 * tolerance_.linear;
        const auto on = [&](const Face& face, const Vec3& at) {
            const math::Vec2 uv = face.exactSurface->invert(at);
            return (face.exactSurface->evaluate(uv.x, uv.y) - at).length() <= within;
        };
        std::vector<Branch> along;
        for (const auto& branches : beside_) {
            const Vec3 q = branches.front().edge->exactCurve->evaluate(branches.front().at);
            const bool same = std::all_of(kAlongLine.begin(), kAlongLine.end(), [&](double share) {
                const Vec3 between = p + (q - p) * share;
                return on(one, between) && on(other, between);
            });
            if (same) along.insert(along.end(), branches.begin(), branches.end());
        }
        bool any = false;
        for (const Branch& branch : along) {
            for (const bool ahead : {true, false}) {
                any = noteBeside({&edge, place, ahead}, branch) || any;
            }
        }
        return any;
    }

    /// Finds the cusps of @p plan's face: edges of it that leave a corner the same way, whichever
    /// loops they are of. Two loops that touch at a corner of both have a vertex each there. False
    /// where it has none that is not known already.
    bool findCusps(const FacePlan& plan) {
        const Corners face = cornersOf(plan);
        const double within = 10.0 * tolerance_.linear;
        bool any = false;
        for (std::size_t c = 0; c < face.corners.size(); ++c) {
            std::vector<Branch> there = face.at.at(face.corners[c]);
            for (std::size_t d = c + 1; d < face.corners.size(); ++d) {
                if ((face.corners[d]->point - face.corners[c]->point).length() > within) continue;
                const std::vector<Branch>& more = face.at.at(face.corners[d]);
                there.insert(there.end(), more.begin(), more.end());
            }
            for (std::size_t i = 0; i < there.size(); ++i) {
                for (std::size_t j = i + 1; j < there.size(); ++j) {
                    any = noteBeside(there[i], there[j]) || any;
                }
            }
        }
        return any;
    }

    /// Notes that @p a and @p b leave one point the same way, with those either is known to; false
    /// where that is known, or they do not.
    bool noteBeside(const Branch& a, const Branch& b) {
        static const double kAlike = std::cos(5.0 * math::kPi / 180.0);
        if (a.way().dot(b.way()) < kAlike) return false;
        const auto has = [](const std::vector<Branch>& in, const Branch& branch) {
            return std::find(in.begin(), in.end(), branch) != in.end();
        };
        std::vector<Branch> together{a, b};
        std::vector<std::vector<Branch>> others;
        for (const auto& known : beside_) {
            if (!has(known, a) && !has(known, b)) {
                others.push_back(known);
                continue;
            }
            if (has(known, a) && has(known, b)) return false;
            for (const Branch& branch : known) {
                if (!has(together, branch)) together.push_back(branch);
            }
        }
        others.push_back(std::move(together));
        beside_ = std::move(others);
        return true;
    }

    /// The angle of @p p on @p arc's circle, from the start of the arc on its way to its end: from
    /// 0 to a turn.
    static double angleAlong(const Edge& arc, const Vec3& p) {
        const double way = arc.curveEnd < arc.curveStart ? -1.0 : 1.0;
        const double turned = (arc.exactCurve->closestParameter(p) - arc.curveStart) * way;
        return turned - math::kTwoPi * std::floor(turned / math::kTwoPi);
    }

    /// Whether @p a and @p b, arcs of circles, run along one another somewhere.
    bool shareAnArc(const Edge& a, const Edge& b) const {
        const auto* one = dynamic_cast<const geo::CircleCurve*>(a.exactCurve.get());
        const auto* other = dynamic_cast<const geo::CircleCurve*>(b.exactCurve.get());
        if (one == nullptr || other == nullptr) return false;
        const double within = 10.0 * tolerance_.linear;
        if (std::abs(one->radius() - other->radius()) > within ||
            (one->frame().origin - other->frame().origin).length() > within ||
            one->frame().z.cross(other->frame().z).length() * one->radius() > within) {
            return false;
        }
        const double least = 2.0 * within / one->radius();
        const auto reaches = [least](const Edge& arc, const Edge& to) {
            const double sweep = std::abs(to.curveEnd - to.curveStart);
            for (const double share : {0.0, 0.5, 1.0}) {
                const double t = arc.curveStart + (arc.curveEnd - arc.curveStart) * share;
                const double at = angleAlong(to, arc.exactCurve->evaluate(t));
                if (at > least && at < sweep - least) return true;
            }
            return false;
        };
        return reaches(a, b) || reaches(b, a);
    }

    /// Finds the edges of @p faces that run along one circle, as the two that a groove whose tip
    /// just reaches a face leaves in it do: each cut from its own start, the chords of the one
    /// would cross the other's. They are cut together from now on. False where none is new.
    bool findSharedCircles(const std::set<FacePlan*>& faces) {
        std::vector<const Edge*> arcs;
        std::unordered_set<const Edge*> seen;
        for (const FacePlan& plan : plans_) {
            if (faces.count(const_cast<FacePlan*>(&plan)) == 0) continue;
            for (const Wire* wire : wiresOf(*plan.face)) {
                for (const HalfEdge* he : loopOf(wire)) {
                    const Edge* edge = he->edge;
                    if (!edge->exactCurve || edge->exactCurve->kind() != geo::CurveKind::Circle ||
                        importEdges_.count(edge) != 0 || !seen.insert(edge).second) {
                        continue;
                    }
                    arcs.push_back(edge);
                }
            }
        }
        bool any = false;
        for (std::size_t i = 0; i < arcs.size(); ++i) {
            for (std::size_t j = i + 1; j < arcs.size(); ++j) {
                if (shareAnArc(*arcs[i], *arcs[j])) any = noteTogether(arcs[i], arcs[j]) || any;
            }
        }
        return any;
    }

    /// Notes that @p a and @p b are to be cut together, with all that either is already. False
    /// where they are.
    bool noteTogether(const Edge* a, const Edge* b) {
        const auto withIt = [this](const Edge* edge) {
            return std::find_if(together_.begin(), together_.end(), [edge](const auto& arcs) {
                return std::find(arcs.begin(), arcs.end(), edge) != arcs.end();
            });
        };
        const auto first = withIt(a);
        const auto second = withIt(b);
        if (first == together_.end() && second == together_.end()) {
            together_.push_back({a, b});
            return true;
        }
        if (first == second) return false;
        if (first == together_.end()) {
            second->push_back(a);
        } else if (second == together_.end()) {
            first->push_back(b);
        } else {
            first->insert(first->end(), second->begin(), second->end());
            together_.erase(second);
        }
        return true;
    }

    /// Cuts @p arcs, of one circle, at the same points wherever two of them run along one another:
    /// at the corners of each and where anything touches any, and in between at equal angles, as
    /// far apart as the one cut finest has them.
    void cutTogether(const std::vector<const Edge*>& arcs) {
        const double same = 20.0 * tolerance_.linear;
        std::vector<Vec3> points;
        const auto isNear = [&points](const Vec3& p, double within) {
            return std::any_of(points.begin(), points.end(),
                               [&](const Vec3& q) { return (p - q).length() <= within; });
        };
        const Edge* finest = nullptr;
        double angle = math::kTwoPi;
        for (const Edge* arc : arcs) {
            const auto cut = samples_.find(arc);
            const auto steps = steps_.find(arc);
            if (cut == samples_.end() || steps == steps_.end()) return;
            const auto touches = touches_.find(arc);
            if (touches != touches_.end()) {
                for (const auto& [t, p] : touches->second) {
                    if (!isNear(p, same)) points.push_back(p);
                }
            }
            for (const Vec3& p : {cut->second.points.front(), cut->second.points.back()}) {
                if (!isNear(p, same)) points.push_back(p);
            }
            const double own = std::abs(arc->curveEnd - arc->curveStart) / steps->second;
            if (finest != nullptr && own >= angle) continue;
            finest = arc;
            angle = own;
        }
        if (finest == nullptr) return;
        const auto* circle = dynamic_cast<const geo::CircleCurve*>(finest->exactCurve.get());
        const int around = std::max(3, static_cast<int>(std::ceil(math::kTwoPi / angle - 1e-9)));
        const double beside = 0.2 * circle->radius() * math::kTwoPi / around;
        std::vector<Vec3> between;
        for (int k = 0; k < around; ++k) {
            const Vec3 p = circle->evaluate(finest->curveStart + math::kTwoPi * k / around);
            if (!isNear(p, beside)) between.push_back(p);
        }
        points.insert(points.end(), between.begin(), between.end());
        for (const Edge* arc : arcs) {
            Samples& cut = samples_.at(arc);
            const double sweep = std::abs(arc->curveEnd - arc->curveStart);
            const double way = arc->curveEnd < arc->curveStart ? -1.0 : 1.0;
            const double least = same / circle->radius();
            std::vector<std::pair<double, Vec3>> at;
            for (const Vec3& p : points) {
                const double along = angleAlong(*arc, p);
                if (along > least && along < sweep - least) at.emplace_back(along, p);
            }
            std::sort(at.begin(), at.end(),
                      [](const auto& a, const auto& b) { return a.first < b.first; });
            const std::pair<Vec3, Vec3> ends{cut.points.front(), cut.points.back()};
            cut.at.assign(1, arc->curveStart);
            cut.points.assign(1, ends.first);
            const auto touches = touches_.find(arc);
            for (const auto& [along, p] : at) {
                double t = arc->curveStart + way * along;
                if (touches != touches_.end()) {
                    // By the place it is known by there (placeOn).
                    for (const auto& [known, touch] : touches->second) {
                        if ((touch - p).length() <= same && std::abs(known - t) < 1.0) t = known;
                    }
                }
                cut.at.push_back(t);
                cut.points.push_back(p);
            }
            cut.at.push_back(arc->curveEnd);
            cut.points.push_back(ends.second);
        }
    }

    /// Whether @p edge has points where a seam or an edge beside it needs them, not only its own.
    bool cutForOthers(const Edge& edge) const {
        return touches_.count(&edge) != 0 ||
               std::any_of(together_.begin(), together_.end(),
                           [&](const auto& arcs) {
                               return std::find(arcs.begin(), arcs.end(), &edge) != arcs.end();
                           }) ||
               std::any_of(beside_.begin(), beside_.end(), [&](const auto& branches) {
                   return std::any_of(branches.begin(), branches.end(),
                                      [&](const Branch& branch) { return branch.edge == &edge; });
               });
    }

    /// Where @p branch starts in its edge's points, if it has one there.
    std::optional<std::ptrdiff_t> placeOn(const Branch& branch) const {
        const auto cut = samples_.find(branch.edge);
        if (cut == samples_.end() || cut->second.points.size() < 2) return std::nullopt;
        const std::vector<double>& at = cut->second.at;
        const auto last = static_cast<std::ptrdiff_t>(cut->second.points.size()) - 1;
        if (branch.at == branch.edge->curveStart) return 0;
        if (branch.at == branch.edge->curveEnd) return last;
        const auto found = std::find(at.begin(), at.end(), branch.at);
        if (found == at.end()) return std::nullopt;
        return static_cast<std::ptrdiff_t>(found - at.begin());
    }

    /// Cuts the edges of @p branches, which leave a point the same way, abreast of the one of them
    /// with the shortest chord there.
    void cutAbreast(const std::vector<Branch>& branches) {
        const Branch* leader = nullptr;
        double least = std::numeric_limits<double>::infinity();
        for (const Branch& branch : branches) {
            const auto here = placeOn(branch);
            if (!here) continue;
            const Samples& cut = samples_.at(branch.edge);
            const auto place = static_cast<std::size_t>(*here);
            // An import's points are where its bridge has them.
            const double chord =
                cut.at.empty()
                    ? 0.0
                    : (cut.points[branch.ahead ? place + 1 : place - 1] - cut.points[place])
                          .length();
            if (chord < least) {
                least = chord;
                leader = &branch;
            }
        }
        if (leader == nullptr) return;
        std::vector<Vec3> points = samples_.at(leader->edge).points;
        const std::ptrdiff_t from = placeOn(*leader).value_or(0);
        // Those beside a flat face first: they may move the leader's own points into its plane.
        std::vector<Branch> others;
        for (const Branch& branch : branches) {
            if (&branch != leader) others.push_back(branch);
        }
        std::stable_partition(others.begin(), others.end(),
                              [&](const Branch& branch) { return besideFlat(*branch.edge); });
        for (const Branch& branch : others) {
            const auto here = placeOn(branch);
            if (!here) continue;
            cutBeside(branch, samples_.at(branch.edge), *here, *leader, points, from);
        }
    }

    /// Whether a flat face is beside @p edge: its facet has every point of the edge in its plane.
    bool besideFlat(const Edge& edge) const {
        const auto flat = [&](const HalfEdge* h) {
            const auto found = h != nullptr ? planOf_.find(h->face) : planOf_.end();
            return found != planOf_.end() && found->second->flat;
        };
        return flat(edge.halfEdge) || flat(edge.halfEdge->twin);
    }

    /// Cuts @p branch, its edge into @p cut so far, abreast of @p points, @p leader's, both from a
    /// point they share (@p here of the one, @p from of the other) or from two points of a line
    /// that both leave the same way (cutAlikeAlong), as far as the two run closer than their chords
    /// sag: cut each at places of its own there, a chord of the one that spans several of the
    /// other's lies beyond some of them, however short both are. For as long as they are too near
    /// to tell which is on which side they have the same points, and there is nothing between.
    void cutBeside(const Branch& branch, Samples& cut, std::ptrdiff_t here, const Branch& leader,
                   std::vector<Vec3>& points, std::ptrdiff_t from) {
        const std::ptrdiff_t step = leader.ahead ? 1 : -1;
        const Edge& edge = *branch.edge;
        if (cut.at.size() != cut.points.size()) return;
        const auto last = static_cast<std::ptrdiff_t>(points.size()) - 1;
        const auto end = static_cast<std::ptrdiff_t>(cut.points.size()) - 1;
        const double start = cut.at[static_cast<std::size_t>(here)];
        const Vec3 shared = cut.points[static_cast<std::size_t>(here)];
        const Vec3 apart = shared - points[static_cast<std::size_t>(from)];
        const Vec3 shift = apart.length() > 20.0 * tolerance_.linear ? apart : Vec3();
        std::vector<double> at;
        std::vector<Vec3> to;
        // Theirs is the point both have, but where only this one's has to be in a flat face's
        // plane.
        const bool flat = besideFlat(edge);
        const bool flatOther = besideFlat(*leader.edge);
        std::size_t together = 0;  // how many of the first ones are both's
        const double way = (edge.curveEnd > edge.curveStart) == branch.ahead ? 1.0 : -1.0;
        for (std::ptrdiff_t k = from + step; k > 0 && k < last; k += step) {
            const Vec3& theirs = points[static_cast<std::size_t>(k)];
            const Vec3 p = theirs + shift;
            const double chord = (theirs - points[static_cast<std::size_t>(k - step)]).length();
            // Along the branch from the last one: the edge may be the leader's own, further on.
            double t = at.empty() ? start : at.back();
            const double speed = edge.exactCurve->derivatives(t).d1.length();
            if (!(speed > 0.0)) break;
            t += way * chord / speed;
            const auto [lowest, highest] = std::minmax(edge.curveStart, edge.curveEnd);
            for (int i = 0; i < 8; ++i) {
                t = std::clamp(t, lowest, highest);
                const geo::CurveDerivatives d = edge.exactCurve->derivatives(t);
                const double slope = d.d1.dot(d.d1);
                if (!(slope > 0.0)) break;
                t += (p - d.point).dot(d.d1) / slope;
            }
            if (!(t > lowest && t < highest)) break;
            const Vec3 q = edge.exactCurve->evaluate(t);
            if ((p - q).length() > 0.25 * chord) break;
            const double before = at.empty() ? start : at.back();
            const Vec3& behind = to.empty() ? shared : to.back();
            if (!((t - before) * way > 0.0) || (q - behind).length() < 0.5 * chord) break;
            at.push_back(t);
            const std::size_t so = to.size();
            const bool same =
                shift.length() <= 0.0 && together == so && leader.edge != &edge &&
                (p - q).length() <= (flat && flatOther ? 0.5 * flatWithin() : tolerance_.linear);
            if (same) ++together;
            to.push_back(same && !flat ? theirs : q);
            if (same && flat) {
                points[static_cast<std::size_t>(k)] = q;
                samples_.at(leader.edge).points[static_cast<std::size_t>(k)] = q;
            }
        }
        if (at.empty()) return;
        // In place of its own up to there, and one just beyond; not past where it touches a seam.
        const std::ptrdiff_t along = branch.ahead ? 1 : -1;
        const auto touches = touches_.find(&edge);
        const auto fixed = [&](std::ptrdiff_t k) {
            return touches != touches_.end() &&
                   std::any_of(touches->second.begin(), touches->second.end(),
                               [&](const auto& touch) {
                                   return touch.first == cut.at[static_cast<std::size_t>(k)];
                               });
        };
        const double lastStep = std::abs(at.back() - (at.size() > 1 ? at[at.size() - 2] : start));
        const double reach = at.back() + 0.2 * lastStep * way;
        std::ptrdiff_t next = here + along;
        while (next > 0 && next < end && !fixed(next) &&
               (reach - cut.at[static_cast<std::size_t>(next)]) * way > 0.0) {
            next += along;
        }
        const double stop = cut.at[static_cast<std::size_t>(next)];
        while (!at.empty() && (stop - at.back()) * way <= 0.2 * lastStep) {
            at.pop_back();
            to.pop_back();
        }
        if (at.empty()) return;
        if (along < 0) {
            std::reverse(at.begin(), at.end());
            std::reverse(to.begin(), to.end());
        }
        const std::ptrdiff_t first = std::min(here, next) + 1;
        const std::ptrdiff_t past = std::max(here, next);
        cut.at.erase(cut.at.begin() + first, cut.at.begin() + past);
        cut.points.erase(cut.points.begin() + first, cut.points.begin() + past);
        cut.at.insert(cut.at.begin() + first, at.begin(), at.end());
        cut.points.insert(cut.points.begin() + first, to.begin(), to.end());
    }

    /// Makes @p p, at @p t of @p edge's curve, one of the points it is cut at, unless one as near
    /// is already: where that one is, and whether it is new.
    std::pair<double, bool> addTouch(const Edge& edge, double t, const Vec3& p) {
        auto& at = touches_[&edge];
        const double apart = std::abs(edge.curveEnd - edge.curveStart) / 32.0;
        for (const auto& [other, point] : at) {
            // An edge that touches itself is there twice.
            if ((point - p).length() <= 20.0 * tolerance_.linear && std::abs(other - t) < apart) {
                return {other, false};
            }
        }
        at.emplace_back(t, p);
        places_.push_back(p);
        return {t, true};
    }

    /// Puts the places @p edge touches a seam at into @p at, each in place of any nearer it than a
    /// fifth of a chord.
    void addTouches(const Edge& edge, std::vector<double>& at) const {
        const auto touches = touches_.find(&edge);
        if (touches == touches_.end()) return;
        const double way = edge.curveEnd < edge.curveStart ? -1.0 : 1.0;
        for (const auto& [t, point] : touches->second) {
            const auto next = std::find_if(at.begin() + 1, at.end() - 1,
                                           [t = t, way](double x) { return (x - t) * way > 0.0; });
            const double chord = std::abs(*next - *(next - 1));
            auto from = next;
            auto to = next;
            if (next != at.end() - 1 && std::abs(*next - t) < 0.2 * chord) ++to;
            if (next - 1 != at.begin() && std::abs(*(next - 1) - t) < 0.2 * chord) --from;
            const auto place = at.erase(from, to);
            at.insert(place, t);
        }
    }

    static RegionGrid gridOf(const FacePlan& plan) {
        RegionGrid grid;
        if (!plan.outline) return grid;
        const FaceOutline& o = *plan.outline;
        grid.cells = plan.steps;
        grid.straight = plan.straight;
        grid.origin = {o.u0, o.v0};
        grid.step = {(o.u1 - o.u0) / static_cast<double>(plan.steps[0]),
                     (o.v1 - o.v0) / static_cast<double>(plan.steps[1])};
        return grid;
    }

    /// Where @p point is in (u, v) on the face @p run is on, being @p share of the way along
    /// @p run's half-edge: on its pcurve, where the two keep step; where the surface has it, in
    /// the pcurve's window, where they do not.
    math::Vec2 placeOf(const geo::Surface& s, const FaceOutline::Run& run, double share,
                       const Vec3& point) const {
        const HalfEdge& h = *run.h;
        const auto onCurve = [&](double f) {
            return h.pcurve->evaluate(h.pcurveStart + (h.pcurveEnd - h.pcurveStart) * f) +
                   run.shift;
        };
        math::Vec2 near = onCurve(share);
        double off = (s.evaluate(near.x, near.y) - point).length();
        const double within = std::max(tolerance_.linear, 2.0 * h.edge->tolerance);
        if (off > within) {
            // The nearest of these; of ones as near, the one nearest its share: an edge that comes
            // round on itself ends where it starts, a turn further on.
            constexpr int kTries = 64;
            const auto shareAt = [](int i) { return static_cast<double>(i) / kTries; };
            std::array<double, kTries + 1> offAt{};
            for (int i = 0; i <= kTries; ++i) {
                const math::Vec2 q = onCurve(shareAt(i));
                offAt[static_cast<std::size_t>(i)] = (s.evaluate(q.x, q.y) - point).length();
                off = std::min(off, offAt[static_cast<std::size_t>(i)]);
            }
            int nearest = -1;
            for (int i = 0; i <= kTries; ++i) {
                if (offAt[static_cast<std::size_t>(i)] > off + within) continue;
                if (nearest < 0 ||
                    std::abs(shareAt(i) - share) < std::abs(shareAt(nearest) - share)) {
                    nearest = i;
                }
            }
            if (nearest >= 0) {
                near = onCurve(shareAt(nearest));
                off = offAt[static_cast<std::size_t>(nearest)];
            }
        }
        // A cylinder's and a cone's strips are flat where their corners are on one line exactly.
        const bool straight = s.kind() == geo::SurfaceKind::Cylinder ||
                              (s.kind() == geo::SurfaceKind::Cone && !atApex(s, near));
        if (off <= within && !straight) return near;
        math::Vec2 found = s.invert(point);
        const double pu = topo::uPeriod(s);
        const double pv = topo::vPeriod(s);
        if (pu > 0.0) found.x += pu * std::round((near.x - found.x) / pu);
        if (pv > 0.0) found.y += pv * std::round((near.y - found.y) / pv);
        return found;
    }

    /// Whether @p at is so near a cone's apex that its longitude is rounding's.
    bool atApex(const geo::Surface& s, const math::Vec2& at) const {
        const auto* cone = dynamic_cast<const geo::Cone*>(&s);
        if (cone == nullptr) return false;
        const double radius =
            cone->radius() + cone->axialScale() * at.y * std::tan(cone->halfAngle());
        return std::abs(radius) <= tolerance_.linear;
    }

    /// How far along @p h's own way @p t is on its edge's curve, from 0 to 1.
    static double shareOf(const HalfEdge& h, double t) {
        const Edge& e = *h.edge;
        const double f = (t - e.curveStart) / (e.curveEnd - e.curveStart);
        return &h == e.halfEdge ? f : 1.0 - f;
    }

    /// The parameters @p e, on the faces cut by their outlines @p sides, is cut at: where it
    /// crosses the lines of the grid of the face it crosses most of, so that the strips between
    /// them stay flat; no more than about a cell of either face between two; and @p least chords
    /// or more, no closer together than an edge of so many is cut.
    std::vector<double> alongLines(const Edge& e, int least,
                                   const std::vector<OnOutline>& sides) const {
        const double t0 = e.curveStart;
        const double t1 = e.curveEnd;
        const geo::Curve3& curve = *e.exactCurve;
        const auto halved = halvings_.find(&e);
        const int times = halved != halvings_.end() ? halved->second : 0;
        const int needed = std::max(1, least >> times);
        struct SideOn {
            const geo::Surface* surface;
            RegionGrid grid;
            const FaceOutline::Run* run;
            int finer;
            std::vector<math::Vec2> dense;
        };
        const int tries = std::clamp(4 * needed, 64, kMostSteps);
        std::vector<SideOn> on;
        const auto cellOf = [&](const SideOn& side, double t) {
            return side.grid.at(
                placeOf(*side.surface, *side.run, shareOf(*side.run->h, t), curve.evaluate(t)));
        };
        const auto tryAt = [&](int i) { return t0 + (t1 - t0) * i / tries; };
        for (const OnOutline& s : sides) {
            SideOn side{
                s.plan->face->exactSurface.get(), gridOf(*s.plan), s.run, s.plan->finer, {}};
            const bool ahead = s.run->h == e.halfEdge;
            side.dense.push_back(side.grid.at(ahead ? s.run->start : s.run->end));
            for (int i = 1; i < tries; ++i) side.dense.push_back(cellOf(side, tryAt(i)));
            side.dense.push_back(side.grid.at(ahead ? s.run->end : s.run->start));
            on.push_back(std::move(side));
        }

        std::vector<double> lines;
        int already = 0;  // how many times over the grid they are of is itself cut finer
        for (const SideOn& side : on) {
            for (const int dir : {0, 1}) {
                if (!side.grid.bends(dir)) continue;
                const auto along = [dir](const math::Vec2& p) { return dir == 0 ? p.x : p.y; };
                // On a surface that bends both ways, only an edge that runs along the grid is cut
                // at its lines: any other crosses the two families of them at odd places.
                if (side.grid.bends(1 - dir)) {
                    const auto across = [dir](const math::Vec2& p) { return dir == 0 ? p.y : p.x; };
                    const auto level = [&](const math::Vec2& p) {
                        return std::abs(across(p) - across(side.dense.front())) <= 1e-6;
                    };
                    if (!std::all_of(side.dense.begin(), side.dense.end(), level)) continue;
                }
                std::vector<double> found = crossings(
                    side.dense, along, tryAt, [&](double t) { return along(cellOf(side, t)); });
                if (found.size() > lines.size()) {
                    lines = std::move(found);
                    already = side.finer;
                }
            }
        }

        std::vector<double> at{t0};
        if (lines.empty()) {
            for (int k = 1; k < needed; ++k) at.push_back(t0 + (t1 - t0) * k / needed);
            at.push_back(t1);
        } else {
            at.insert(at.end(), lines.begin(), lines.end());
            at.push_back(t1);
            spread(curve, at, needed);
        }
        // No more than about a cell between two, and no more than the chord tolerance off.
        const int extra = std::max(0, times - already);
        std::vector<double> out{t0};
        for (std::size_t k = 0; k + 1 < at.size(); ++k) {
            const double a = at[k];
            const double b = at[k + 1];
            double cells = 0.0;
            int pieces = 1;
            for (const SideOn& side : on) {
                const math::Vec2 from = cellOf(side, a);
                const math::Vec2 to = cellOf(side, b);
                const math::Vec2 middle = cellOf(side, 0.5 * (a + b));
                const math::Vec2 way{std::abs(middle.x - from.x) + std::abs(to.x - middle.x),
                                     std::abs(middle.y - from.y) + std::abs(to.y - middle.y)};
                if (side.grid.bends(0)) cells = std::max(cells, way.x);
                if (side.grid.bends(1)) cells = std::max(cells, way.y);
            }
            pieces = std::max(pieces, static_cast<int>(std::ceil(std::min(
                                          cells / kMostCells, static_cast<double>(kMostSteps)))));
            for (const OnOutline& side : sides) {
                pieces = piecesWithin([&curve](double t) { return curve.evaluate(t); }, a, b,
                                      pieces, side.plan->resolution->chordTolerance);
            }
            pieces = std::min(finer(pieces, extra),
                              std::max(1, kMostSteps / static_cast<int>(at.size() - 1)));
            for (int i = 1; i < pieces; ++i) out.push_back(a + (b - a) * i / pieces);
            out.push_back(b);
        }
        return out;
    }

    /// The most of a cell of a face's grid between two points of an edge on it.
    static constexpr double kMostCells = 1.25;

    /// Where along an edge, tried at @p at(i) with its places in cells @p dense, @p along of them
    /// is a whole number: each found by @p exactly.
    template <typename Along, typename At, typename Exactly>
    static std::vector<double> crossings(const std::vector<math::Vec2>& dense, const Along& along,
                                         const At& at, const Exactly& exactly) {
        std::vector<double> out;
        for (std::size_t i = 0; i + 1 < dense.size(); ++i) {
            const double a = along(dense[i]);
            const double b = along(dense[i + 1]);
            const double lo = std::min(a, b);
            const double hi = std::max(a, b);
            // Nor where it runs along a line, off it by rounding.
            if (!(hi - lo < static_cast<double>(kMostSteps)) || !(hi - lo > 1e-9)) continue;
            std::vector<double> here;
            for (double line = std::floor(lo) + 1.0; line <= hi; line += 1.0) {
                double t = at(static_cast<int>(i));
                double u = at(static_cast<int>(i) + 1);
                double ft = a - line;
                double fu = b - line;
                // Regula falsi, the end that stays halved in weight (Illinois).
                double best = std::abs(ft) < std::abs(fu) ? t : u;
                double least = std::min(std::abs(ft), std::abs(fu));
                for (int k = 0; k < 60 && least > 1e-13 && ft != fu; ++k) {
                    double x = u - fu * (u - t) / (fu - ft);
                    if (!((x > t) != (x > u))) x = 0.5 * (t + u);
                    if (x == t || x == u) break;
                    const double fx = exactly(x) - line;
                    if (std::abs(fx) < least) {
                        least = std::abs(fx);
                        best = x;
                    }
                    if ((fx > 0.0) != (fu > 0.0)) {
                        t = u;
                        ft = fu;
                    } else {
                        ft *= 0.5;
                    }
                    u = x;
                    fu = fx;
                }
                here.push_back(best);
            }
            if (b < a) std::reverse(here.begin(), here.end());
            out.insert(out.end(), here.begin(), here.end());
        }
        return out;
    }

    /// Takes out of @p at the places so near the one before that a chord between them would be a
    /// small part of the others (never the ends), and puts in as many as make @p least chords,
    /// where @p curve turns the most.
    static void spread(const geo::Curve3& curve, std::vector<double>& at, int least) {
        std::vector<Vec3> points;
        points.reserve(at.size());
        for (const double t : at) points.push_back(curve.evaluate(t));
        double length = 0.0;
        for (std::size_t k = 0; k + 1 < at.size(); ++k) {
            length += (points[k + 1] - points[k]).length();
        }
        const double shortest =
            0.15 * length / static_cast<double>(std::max<std::size_t>(at.size() - 1, 1));
        std::vector<double> kept{at.front()};
        Vec3 last = points.front();
        for (std::size_t k = 1; k + 1 < at.size(); ++k) {
            if ((points[k] - last).length() < shortest ||
                (points[k] - points.back()).length() < shortest) {
                // Near the end, or the start again, only where it is so along the curve too.
                const double toEnd = std::abs(at.back() - at[k]);
                const double toLast = std::abs(at[k] - kept.back());
                const double whole = std::abs(at.back() - at.front());
                const bool nearLast =
                    (points[k] - last).length() < shortest && toLast < 0.25 * whole;
                const bool nearEnd =
                    (points[k] - points.back()).length() < shortest && toEnd < 0.25 * whole;
                if (nearLast || nearEnd) continue;
            }
            kept.push_back(at[k]);
            last = points[k];
        }
        kept.push_back(at.back());
        at = std::move(kept);
        if (static_cast<int>(at.size()) - 1 >= least) return;
        // The turning of each piece, and its share of the chords wanted.
        std::vector<double> turning;
        double whole = 0.0;
        for (std::size_t k = 0; k + 1 < at.size(); ++k) {
            std::vector<Vec3> dense;
            for (int i = 0; i <= 8; ++i) {
                dense.push_back(curve.evaluate(at[k] + (at[k + 1] - at[k]) * i / 8.0));
            }
            turning.push_back(turningOf(dense, roundingChord(dense)));
            whole += turning.back();
        }
        std::vector<double> out{at.front()};
        for (std::size_t k = 0; k + 1 < at.size(); ++k) {
            const double share =
                whole > 0.0 ? turning[k] / whole : 1.0 / static_cast<double>(turning.size());
            const int pieces = std::max(1, static_cast<int>(std::ceil(share * least - 0.25)));
            for (int i = 1; i <= pieces; ++i) {
                out.push_back(i == pieces ? at[k + 1] : at[k] + (at[k + 1] - at[k]) * i / pieces);
            }
        }
        // Rounded down one and all, the first pieces are halved until there are enough.
        for (std::size_t k = 0; static_cast<int>(out.size()) - 1 < least && k + 1 < out.size();
             k += 2) {
            out.insert(out.begin() + static_cast<std::ptrdiff_t>(k) + 1,
                       0.5 * (out[k] + out[k + 1]));
        }
        at = std::move(out);
    }

    std::vector<Vec3> along(const HalfEdge* he) const {
        const auto found = samples_.find(he->edge);
        if (found == samples_.end()) return {he->origin->point, he->next->origin->point};
        std::vector<Vec3> s = found->second.points;
        if (he != he->edge->halfEdge) std::reverse(s.begin(), s.end());
        return s;
    }

    std::vector<Vec3> polygon(const Wire* wire) const {
        std::vector<Vec3> points;
        for (const HalfEdge* he : loopOf(wire)) {
            const auto s = along(he);
            points.insert(points.end(), s.begin(), s.end() - 1);
        }
        return points;
    }

    /// Every face cut, into faces_; those whose chords cross in @p crossed. False where one cannot
    /// be cut at all.
    bool cutFaces(std::vector<FacePlan*>& crossed) {
        const std::function<std::vector<Vec3>(const HalfEdge*)> alongEach =
            [this](const HalfEdge* he) { return along(he); };
        for (FacePlan& plan : plans_) {
            const Face& face = *plan.face;
            plan.problem.clear();
            if (plan.imported) {
                if (!cutAsImported(face, alongEach, importSize_, importAngle(*plan.resolution),
                                   plan.resolution->chordTolerance, faces_, result_.outlined,
                                   result_.error)) {
                    return false;
                }
            } else if (plan.flat) {
                cutFlat(plan);
            } else if (plan.rectangle && plan.grid) {
                if (!cutGrid(plan)) return false;
            } else if (plan.outline) {
                if (!cutOutline(plan)) return false;
            } else {
                refuse(face, "cannot be cut into facets: its loop winds round its surface");
                return false;
            }
            if (!plan.problem.empty()) crossed.push_back(&plan);
        }
        return true;
    }

    void cutFlat(FacePlan& plan) {
        const Face& face = *plan.face;
        SolidSewer::InputFace f;
        f.points = polygon(face.outerLoop);
        for (const Wire* w : face.innerLoops) f.holes.push_back(polygon(w));
        f.topoId = face.topoId;
        f.alsoNamed = face.alsoNamed;
        f.facetOf = &face;
        if (!plan.asItIs) plan.problem = crossingIn(face, f);
        faces_.push_back(std::move(f));
    }

    /// Why the loops of @p facet, a flat face's, are no polygon with holes: chords that cross (a
    /// bore near a round rim, both cut coarsely). Only a curve's chords can be cut otherwise.
    static std::string crossingIn(const Face& face, const SolidSewer::InputFace& facet) {
        if (!face.exactSurface) return {};
        std::size_t curves = 0;
        std::size_t edges = 0;
        for (const Wire* wire : wiresOf(face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                ++edges;
                if (curved(*he->edge)) ++curves;
            }
        }
        if (curves == 0 || edges == 1) return {};
        std::map<Key, std::size_t> numbered;
        std::vector<std::vector<RegionCorner>> loops;
        const auto add = [&](const std::vector<Vec3>& loop) {
            std::vector<RegionCorner>& to = loops.emplace_back();
            to.reserve(loop.size());
            for (const Vec3& p : loop) {
                to.push_back({face.exactSurface->invert(p),
                              numbered.emplace(keyOf(p), numbered.size()).first->second});
            }
        };
        add(facet.points);
        for (const auto& hole : facet.holes) add(hole);
        return outlineProblem(loops);
    }

    /// The face's surface over a box of its (u, v), as NURBS: what each facet of it records. The
    /// box is held to the surface's own range, and to once round it: a face that goes all the way
    /// round has two ends a rounding error more than a period apart where each was found by itself.
    std::shared_ptr<geo::NurbsSurface> idealOf(const Face& face, double u0, double u1, double v0,
                                               double v1, bool& made) {
        const auto within = [](double& lo, double& hi, const geo::Interval& range, double period) {
            if (period > 0.0) {
                hi = std::min(hi, lo + period);
            } else {
                lo = std::max(lo, range.min);
                hi = std::min(hi, range.max);
            }
        };
        const geo::Surface& s = *face.exactSurface;
        within(u0, u1, s.uRange(), topo::uPeriod(s));
        within(v0, v1, s.vRange(), topo::vPeriod(s));
        try {
            made = true;
            return face.exactSurface->toNurbs(u0, u1, v0, v1);
        } catch (const std::exception& e) {
            made = false;
            refuse(face, std::string("has no NURBS form over its rectangle: ") + e.what());
            return nullptr;
        }
    }

    void addFacets(const Face& face, std::vector<std::vector<Vec3>> facets,
                   const std::shared_ptr<geo::NurbsSurface>& ideal) {
        for (std::size_t k = 0; k < facets.size(); ++k) {
            SolidSewer::InputFace f;
            f.points = std::move(facets[k]);
            if (face.reversed) std::reverse(f.points.begin(), f.points.end());
            if (facets.size() > 1) {
                nameFacet(f, face, k);
            } else {
                f.topoId = face.topoId;
                f.alsoNamed = face.alsoNamed;
            }
            f.analyticSurface = ideal;
            f.facetOf = &face;
            faces_.push_back(std::move(f));
        }
    }

    /// Makes @p uv of @p face's surface one of the points the seam of its through it is cut at;
    /// false where none of its seams runs there.
    bool addToSeam(const Face& face, const FaceOutline& outline, const math::Vec2& uv) {
        const Vec3 p = face.exactSurface->evaluate(uv.x, uv.y);
        for (const auto& runs : outline.loops) {
            for (const FaceOutline::Run& run : runs) {
                const Edge& edge = *run.h->edge;
                if (run.h->twin == nullptr || run.h->twin->face != &face || !edge.exactCurve ||
                    importEdges_.count(&edge) != 0) {
                    continue;
                }
                const double t = nearestOn(edge, p);
                const Vec3 on = edge.exactCurve->evaluate(t);
                const double within = 10.0 * tolerance_.linear;
                if ((on - p).length() <= within && (on - run.h->origin->point).length() > within &&
                    (on - run.h->next->origin->point).length() > within) {
                    return addTouch(edge, t, on).second;
                }
            }
        }
        return false;
    }

    /// The corners and edges of other faces that lie on @p plan's, where its outline has them in
    /// (u, v); each point's number by @p number, which puts it into @p points.
    template <typename Number>
    RegionPins pinsOf(const FacePlan& plan, const std::vector<Vec3>& points,
                      const Number& number) const {
        RegionPins pins;
        if (!pinned(plan) || !plan.outline) return pins;
        const geo::Surface& s = *plan.face->exactSurface;
        const FaceOutline& o = *plan.outline;
        const double pu = topo::uPeriod(s);
        const double pv = topo::vPeriod(s);
        std::unordered_map<std::size_t, std::size_t> placed;
        const auto pin = [&](const Vec3& p) {
            const std::size_t point = number(p);
            const auto [known, isNew] = placed.emplace(point, pins.corners.size());
            if (isNew) {
                math::Vec2 uv = s.invert(points[point]);
                if (pu > 0.0) uv.x += pu * std::ceil((o.u0 - uv.x) / pu - kOnSide);
                if (pv > 0.0) uv.y += pv * std::ceil((o.v0 - uv.y) / pv - kOnSide);
                pins.corners.push_back({uv, point});
            }
            return known->second;
        };
        for (const Vec3& p : plan.pins) pin(p);
        for (const Edge* edge : plan.lying) {
            const auto cut = samples_.find(edge);
            if (cut == samples_.end()) continue;
            std::size_t last = pin(cut->second.points.front());
            for (std::size_t k = 1; k < cut->second.points.size(); ++k) {
                const std::size_t next = pin(cut->second.points[k]);
                pins.lines.push_back({last, next});
                last = next;
            }
        }
        for (const Pinch& pinch : pinches_) {
            if (pinch.faces[0] != plan.face && pinch.faces[1] != plan.face) continue;
            const auto across = acrossPinch(pinch);
            if (!across) continue;
            const std::size_t a = pin((*across)[0]);
            const std::size_t b = pin((*across)[1]);
            pins.lines.push_back({a, b});
            pins.whole.push_back({pin(pinch.corner), a, b});
        }
        for (const auto& [from, to] : plan.sides) {
            const std::size_t a = pin(from);
            const std::size_t b = pin(to);
            if (a != b) pins.lines.push_back({a, b});
        }
        // Under a hugging edge's points until it is well clear: past a cell of the grid.
        constexpr double kCells = 1.5;
        const RegionGrid grid = gridOf(plan);
        for (const Hugging& hug : hugging_) {
            if (hug.face != plan.face) continue;
            std::size_t last = pin(hug.corner);
            const auto place = placeOn(hug.edge);
            if (!place) continue;
            const std::vector<Vec3>& along = samples_.at(hug.edge.edge).points;
            const math::Vec2 from = grid.at(pins.corners[last].uv);
            const std::ptrdiff_t way = hug.edge.ahead ? 1 : -1;
            const auto end = static_cast<std::ptrdiff_t>(along.size());
            for (std::ptrdiff_t k = *place + way; k >= 0 && k < end; k += way) {
                const Vec3& above = along[static_cast<std::size_t>(k)];
                const math::Vec2 uv = s.invert(above);
                const Vec3 under = s.evaluate(uv.x, uv.y);
                if ((above - under).length() <= tolerance_.linear) break;  // it lies on it
                if (onOwnEdge(*plan.face, under)) break;  // cut like that edge (findCusps)
                const std::size_t next = pin(under);
                pins.lines.push_back({last, next});
                last = next;
                if ((grid.at(pins.corners[next].uv) - from).length() > kCells) break;
            }
        }
        return pins;
    }

    /// Whether @p p is on an edge of @p face.
    bool onOwnEdge(const Face& face, const Vec3& p) const {
        for (const Wire* wire : wiresOf(face)) {
            for (const HalfEdge* he : loopOf(wire)) {
                const Edge& edge = *he->edge;
                if (edge.exactCurve &&
                    (edge.exactCurve->evaluate(nearestOn(edge, p)) - p).length() <=
                        10.0 * tolerance_.linear) {
                    return true;
                }
            }
        }
        return false;
    }

    /// A curved face cut by its outline.
    bool cutOutline(FacePlan& plan) {
        if (!plan.outline) return false;
        const Face& face = *plan.face;
        const geo::Surface& s = *face.exactSurface;
        const FaceOutline& outline = *plan.outline;
        const RegionGrid grid = gridOf(plan);
        std::vector<Vec3> points;
        std::vector<std::vector<RegionCorner>> loops;
        // By where they are: a seam's are on both its sides, and a body that touches itself at a
        // point has a corner there for each part.
        std::map<Key, std::size_t> numbered;
        const auto number = [&](const Vec3& p) {
            const auto placed = numbered.emplace(keyOf(p), points.size());
            if (placed.second) points.push_back(p);
            return placed.first->second;
        };
        for (const auto& runs : outline.loops) {
            std::vector<RegionCorner>& loop = loops.emplace_back();
            for (std::size_t k = 0; k < runs.size(); ++k) {
                const FaceOutline::Run& run = runs[k];
                const HalfEdge& h = *run.h;
                loop.push_back({run.start, number(h.origin->point)});
                const auto found = samples_.find(h.edge);
                const std::size_t n = found == samples_.end() ? 1 : found->second.points.size() - 1;
                const bool ahead = &h == h.edge->halfEdge;
                for (std::size_t j = 1; j < n; ++j) {
                    const Samples& cut = found->second;
                    const std::size_t i = ahead ? j : n - j;
                    const double share = cut.at.empty()
                                             ? static_cast<double>(j) / static_cast<double>(n)
                                             : shareOf(h, cut.at[i]);
                    loop.push_back({placeOf(s, run, share, cut.points[i]), number(cut.points[i])});
                }
                if (!run.pole) continue;
                // Along a pole or an apex: its one point again, at the grid's lines.
                const FaceOutline::Run& next = runs[(k + 1) % runs.size()];
                const std::size_t pole = number(next.h->origin->point);
                loop.push_back({run.end, pole});
                const math::Vec2 from = grid.at(run.end);
                const math::Vec2 to = grid.at(next.start);
                const bool alongU = std::abs(to.x - from.x) >= std::abs(to.y - from.y);
                const double a = alongU ? from.x : from.y;
                const double b = alongU ? to.x : to.y;
                if (!grid.bends(alongU ? 0 : 1)) continue;
                std::vector<double> lines;
                for (double line = std::floor(std::min(a, b) + 1e-6) + 1.0;
                     line < std::max(a, b) - 1e-6; line += 1.0) {
                    lines.push_back((line - a) / (b - a));
                }
                if (b < a) std::reverse(lines.begin(), lines.end());
                for (const double f : lines) {
                    loop.push_back({run.end + (next.start - run.end) * f, pole});
                }
            }
        }
        const RegionPins pins = pinsOf(plan, points, number);
        RegionFacets cut =
            cutRegion(s, grid, loops, points, pins, facetWithin(), tolerance_.linear);
        if (!cut.problem.empty()) {
            plan.problem = cut.problem;
            return true;
        }
        if (!plan.seamed) {
            plan.seamed = true;
            for (const math::Vec2& uv : cut.wanted) again_ = addToSeam(face, outline, uv) || again_;
        }
        const FacetResolution& resolution = *plan.resolution;
        if (resolution.mostFacetsPerFace > 0 && !resolution.coarsens &&
            cut.facets.size() > resolution.mostFacetsPerFace) {
            refuse(face, "would be cut into " + std::to_string(cut.facets.size()) +
                             " facets, more than the " +
                             std::to_string(resolution.mostFacetsPerFace) + " a face may be");
            return false;
        }
        bool made = false;
        const auto ideal = idealOf(face, outline.u0, outline.u1, outline.v0, outline.v1, made);
        if (!made) return false;
        std::vector<std::vector<Vec3>> facets;
        facets.reserve(cut.facets.size());
        for (const auto& corners : cut.facets) {
            std::vector<Vec3>& facet = facets.emplace_back();
            for (const std::size_t p : corners) {
                facet.push_back(p < points.size() ? points[p] : cut.inside[p - points.size()]);
            }
        }
        addFacets(face, std::move(facets), ideal);
        return true;
    }

    /// A curved face whose outline is a rectangle of its (u, v), its opposite sides cut alike: a
    /// grid of facets between them.
    bool cutGrid(const FacePlan& plan) {
        if (!plan.rectangle) return false;
        const Face& face = *plan.face;
        const FacetResolution& resolution = *plan.resolution;
        const ExactRectangle& r = *plan.rectangle;
        const geo::Surface& s = *face.exactSurface;
        const auto nu = static_cast<std::size_t>(plan.steps[0]);
        const auto nv = static_cast<std::size_t>(plan.steps[1]);
        // A face turned about a revolve's axis (Ruling 24) has its points inside on its first
        // meridian (its u0 side) turned to master's angles, not spread in (u, v).
        const auto& turn = plan.turn;
        const bool turned = turn.has_value() && !r.pole[kLeft];
        const Vec3 axis =
            resolution.turnsAboutAnAxis() ? resolution.axisDirection.normalized() : Vec3();
        // A side's points in order along it, each where it is in (u, v): its half-edges' points,
        // each found on the surface (its coordinate along the side; the other is the side's own),
        // a period round to lie between its half-edge's ends. Where the face is turned, nothing
        // inside reads (u, v), and each point is ordered where it lies along its half-edge.
        const auto pointsOn = [&](Side side) {
            const int running = side == kBottom || side == kTop ? 0 : 1;
            const double period = running == 0 ? topo::uPeriod(s) : topo::vPeriod(s);
            const double line = side == kBottom ? r.v0
                                : side == kTop  ? r.v1
                                : side == kLeft ? r.u0
                                                : r.u1;
            std::vector<SidePoint> out;
            for (const HalfEdge* h : r.sides[side]) {
                const auto points = along(h);
                const auto& ends = r.ends.at(h);
                const math::Vec2 start = ends.first;
                const math::Vec2 finish = ends.second;
                const std::size_t n = points.size() - 1;
                for (std::size_t k = 0; k <= n; ++k) {
                    math::Vec2 uv = k == 0 ? start : finish;
                    if (k != 0 && k != n) {
                        const double f = static_cast<double>(k) / static_cast<double>(n);
                        const math::Vec2 between = start + (finish - start) * f;
                        if (turned) {
                            out.push_back({points[k], between});
                            continue;
                        }
                        const math::Vec2 found = s.invert(points[k]);
                        double c = running == 0 ? found.x : found.y;
                        const double want = running == 0 ? between.x : between.y;
                        if (period > 0.0) c += period * std::round((want - c) / period);
                        uv = running == 0 ? math::Vec2(c, line) : math::Vec2(line, c);
                    }
                    out.push_back({points[k], uv});
                }
            }
            const auto coordinate = [running](const SidePoint& p) {
                return running == 0 ? p.uv.x : p.uv.y;
            };
            std::stable_sort(out.begin(), out.end(),
                             [&coordinate](const SidePoint& a, const SidePoint& b) {
                                 return coordinate(a) < coordinate(b);
                             });
            // Where one half-edge ends the next begins (their shared vertex): that point once.
            out.erase(std::unique(out.begin(), out.end(),
                                  [](const SidePoint& a, const SidePoint& b) {
                                      return (a.point - b.point).length() <= 0.0;
                                  }),
                      out.end());
            return out;
        };
        std::array<std::vector<SidePoint>, 4> sides;
        for (const Side side : {kBottom, kRight, kTop, kLeft}) {
            if (r.pole[side]) continue;
            sides[side] = pointsOn(side);
            const std::size_t want = side == kBottom || side == kTop ? nu : nv;
            if (sides[side].size() != want + 1) {
                refuse(face,
                       "cannot be cut into facets: a side of it does not run corner to corner");
                return false;
            }
        }
        // A pole's side: its one point, spread over its coordinate in (u, v).
        const auto poleSide = [&r](Side side, std::size_t n) {
            const bool alongU = side == kBottom || side == kTop;
            const Vec3 point = r.polePoint[side];
            std::vector<SidePoint> out;
            for (std::size_t i = 0; i <= n; ++i) {
                const double f = static_cast<double>(i) / static_cast<double>(n);
                out.push_back(
                    {point,
                     alongU ? math::Vec2(r.u0 + (r.u1 - r.u0) * f, side == kBottom ? r.v0 : r.v1)
                            : math::Vec2(side == kLeft ? r.u0 : r.u1, r.v0 + (r.v1 - r.v0) * f)});
            }
            return out;
        };
        for (const Side side : {kBottom, kRight, kTop, kLeft}) {
            if (r.pole[side]) {
                sides[side] = poleSide(side, side == kBottom || side == kTop ? nu : nv);
            }
        }
        const auto& B = sides[kBottom];
        const auto& T = sides[kTop];
        const auto& L = sides[kLeft];
        const auto& R = sides[kRight];
        // A Coons patch in (u, v) from its sides, each point inside on the surface: uniform in
        // (u, v) where its sides are; or, turned, its first meridian turned.
        std::vector<std::vector<Vec3>> grid(nu + 1, std::vector<Vec3>(nv + 1));
        for (std::size_t i = 0; i <= nu; ++i) {
            for (std::size_t j = 0; j <= nv; ++j) {
                if (j == 0) {
                    grid[i][j] = B[i].point;
                } else if (j == nv) {
                    grid[i][j] = T[i].point;
                } else if (i == 0) {
                    grid[i][j] = L[j].point;
                } else if (i == nu) {
                    grid[i][j] = R[j].point;
                } else if (turned) {
                    const double angle =
                        turn.value_or(0.0) * static_cast<double>(i) / static_cast<double>(nu);
                    grid[i][j] = turnedAbout(L[j].point, resolution.axisPoint, axis, angle);
                } else {
                    const double a = static_cast<double>(i) / static_cast<double>(nu);
                    const double b = static_cast<double>(j) / static_cast<double>(nv);
                    const math::Vec2 uv =
                        B[i].uv * (1 - b) + T[i].uv * b + L[j].uv * (1 - a) + R[j].uv * a -
                        (B[0].uv * ((1 - a) * (1 - b)) + B[nu].uv * (a * (1 - b)) +
                         T[0].uv * ((1 - a) * b) + T[nu].uv * (a * b));
                    grid[i][j] = s.evaluate(uv.x, uv.y);
                }
            }
        }
        bool made = false;
        const auto ideal = idealOf(face, r.u0, r.u1, r.v0, r.v1, made);
        if (!made) return false;
        // Row by row from (u0, v0), counter-clockwise in (u, v): about du x dv, outward unless
        // the face is reversed.
        std::vector<std::vector<Vec3>> facets;
        for (std::size_t j = 0; j < nv; ++j) {
            for (std::size_t i = 0; i < nu; ++i) {
                std::vector<Vec3> quad;
                for (const Vec3& p :
                     {grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]}) {
                    if (quad.empty() || (p - quad.back()).length() > 0.0) quad.push_back(p);
                }
                while (quad.size() > 1 && (quad.front() - quad.back()).length() <= 0.0) {
                    quad.pop_back();
                }
                if (quad.size() < 3) continue;
                if (quad.size() == 4) {
                    // Split where it is off its plane, as gridFacets splits a quad, and for the
                    // same reason.
                    const Vec3 n = (quad[1] - quad[0]).cross(quad[2] - quad[0]);
                    const double off =
                        n.length() > 0.0 ? std::abs((quad[3] - quad[0]).dot(n)) / n.length() : 0.0;
                    if (off > facetWithin()) {
                        facets.push_back({quad[0], quad[1], quad[2]});
                        facets.push_back({quad[0], quad[2], quad[3]});
                        continue;
                    }
                }
                facets.push_back(std::move(quad));
            }
        }
        addFacets(face, std::move(facets), ideal);
        return true;
    }

    /// The angle through a solid's material between two faces that meet along @p way, which the
    /// first, facing @p a, is on the left of, seen from outside, and the second, facing @p b, on
    /// the right: from 0 to a whole turn.
    static double materialBetween(const Vec3& a, const Vec3& b, const Vec3& way) {
        const Vec3 into = a.cross(way);
        const Vec3 other = way.cross(b);
        const double angle = std::atan2(-other.dot(a) * way.length(), other.dot(into));
        return angle < 0.0 ? angle + math::kTwoPi : angle;
    }

    /// The outward normal at @p t of @p h's edge of the exact face @p h bounds.
    std::optional<Vec3> facingAt(const HalfEdge& h, double t) const {
        if (h.face == nullptr || !h.face->exactSurface || !h.pcurve) return std::nullopt;
        const geo::Surface& s = *h.face->exactSurface;
        const Vec3 point = h.edge->exactCurve->evaluate(t);
        math::Vec2 at =
            h.pcurve->evaluate(h.pcurveStart + (h.pcurveEnd - h.pcurveStart) * shareOf(h, t));
        if ((s.evaluate(at.x, at.y) - point).length() >
            std::max(tolerance_.linear, 2.0 * h.edge->tolerance)) {
            at = s.invert(point);
        }
        return s.normal(at.x, at.y) * (h.face->reversed ? -1.0 : 1.0);
    }

    /// The faces either side of a sharp edge whose facets lie on one another or have gone through
    /// one another there, added to @p faces; and how many chords have. The edge of a lens, or of a
    /// thin wall between two rounds, is one where its facets, each inside its own round, are too
    /// few to keep them apart.
    std::size_t foldedOver(std::vector<FacePlan*>& faces) {
        constexpr double kSuspect = 25.0 * math::kPi / 180.0;  // a facet's angle worth a look
        constexpr double kCusp = 2.0 * math::kPi / 180.0;      // an exact one not worth keeping
        std::set<const Face*> found;
        std::size_t count = 0;
        const auto facingOf = [](const Face& face) {
            Vec3 n;
            const HalfEdge* first = face.outerLoop->halfEdge;
            for (const HalfEdge* h = first->next; h->next != first; h = h->next) {
                n = n + (h->origin->point - first->origin->point)
                            .cross(h->next->origin->point - first->origin->point);
            }
            return n;
        };
        for (const auto& e : result_.solid->edges()) {
            const HalfEdge* h = e.halfEdge;
            if (h == nullptr || h->twin == nullptr) continue;
            const Vec3& p = h->origin->point;
            const Vec3& q = h->next->origin->point;
            const double between =
                materialBetween(facingOf(*h->face), facingOf(*h->twin->face), q - p);
            if (between > kSuspect && between < math::kTwoPi - kSuspect) continue;
            const auto chord = chordOf_.find(std::minmax(keyOf(p), keyOf(q)));
            if (chord == chordOf_.end()) continue;
            const Edge& source = *chord->second.edge;
            const auto cut = samples_.find(&source);
            if (!source.exactCurve || source.halfEdge->twin == nullptr || cut == samples_.end() ||
                cut->second.at.empty()) {
                continue;
            }
            const auto k = static_cast<std::size_t>(chord->second.k);
            const double t = 0.5 * (cut->second.at[k] + cut->second.at[k + 1]);
            const auto a = facingAt(*source.halfEdge, t);
            const auto b = facingAt(*source.halfEdge->twin, t);
            if (!a || !b) continue;
            const double way = source.curveEnd < source.curveStart ? -1.0 : 1.0;
            const double exact =
                materialBetween(*a, *b, source.exactCurve->derivatives(t).d1 * way);
            // How far each is from closed, on the exact one's side: material, or room.
            const bool material = exact < math::kPi;
            const double open = material ? exact : math::kTwoPi - exact;
            double left = material ? between : math::kTwoPi - between;
            if (left > math::kPi) left = 0.0;  // past closed
            if (open < kCusp || left >= 0.2 * open) continue;
            ++count;
            found.insert(source.halfEdge->face);
            found.insert(source.halfEdge->twin->face);
        }
        for (FacePlan& plan : plans_) {
            if ((plan.rectangle || plan.outline) && found.count(plan.face) != 0) {
                faces.push_back(&plan);
            }
        }
        return faces.empty() ? 0 : count;
    }

    /// How flat a facet is, and how near two are that do not cross, as the facets are checked.
    double flatWithin() const {
        return std::max(topo::GeometryValidator::kDefaultTol, 1e-9 * size_);
    }

    /// How far off a plane through three of its corners the others of one facet may be: well within
    /// flatWithin(), since the check has a plane of its own, and the size of the facets, a little
    /// smaller.
    double facetWithin() const { return 0.25e-9 * size_; }

    /// Lays the facets of @p solid that cross on the face they cross, where the two are nearer than
    /// the facets are deep: its own are cut with those corners and those sides from now on. Two
    /// faces that leave a curve along one another are so near beside it however fine they are; cut
    /// alike, their facets are as far apart in between as at their corners, and do not cross. False
    /// where nothing new is to be laid.
    bool cutAlike(const topo::Solid& solid) {
        const std::vector<const Face*> facets =
            topo::GeometryValidator::crossingFaces(solid, flatWithin());
        std::unordered_set<std::string> crossed;
        for (const Face* facet : facets) crossed.insert(logicalFace(facet->topoId.tag()));
        if (crossed.size() < 2) return false;
        // On the one of them that is straight one way, or has the fewest steps, the others'.
        const auto rank = [](const FacePlan& plan) {
            return std::pair(plan.straight[0] || plan.straight[1], -plan.own[0] * plan.own[1]);
        };
        FacePlan* on = nullptr;
        for (FacePlan& plan : plans_) {
            if (!plan.outline || crossed.count(plan.face->topoId.tag()) == 0) continue;
            if (on == nullptr || rank(plan) > rank(*on)) on = &plan;
        }
        if (on == nullptr) return false;
        const std::string name = on->face->topoId.tag();
        const std::size_t before = on->sides.size();
        for (const Face* facet : facets) {
            if (logicalFace(facet->topoId.tag()) != name) layOn(*on, *facet);
        }
        return on->sides.size() > before;
    }

    /// Lays @p facet, another face's, on @p plan's, unless it is far from it for its size.
    void layOn(FacePlan& plan, const Face& facet) const {
        constexpr double kFar = 0.25;  // of its longest side
        const geo::Surface& s = *plan.face->exactSurface;
        std::vector<Vec3> corners;
        double longest = 0.0;
        double off = 0.0;
        const HalfEdge* h = facet.outerLoop->halfEdge;
        do {
            const Vec3& p = h->origin->point;
            const math::Vec2 uv = s.invert(p);
            const Vec3 under = s.evaluate(uv.x, uv.y);
            const double away = (under - p).length();
            // A corner the two share is itself, to the last bit.
            corners.push_back(away <= 10.0 * tolerance_.linear ? p : under);
            off = std::max(off, away);
            longest = std::max(longest, (h->next->origin->point - p).length());
            h = h->next;
        } while (h != facet.outerLoop->halfEdge);
        if (off > kFar * longest) return;
        for (std::size_t k = 0; k < corners.size(); ++k) {
            const Vec3& a = corners[k];
            const Vec3& b = corners[(k + 1) % corners.size()];
            const auto same = [&](const std::array<Vec3, 2>& side) {
                return (keyOf(side[0]) == keyOf(a) && keyOf(side[1]) == keyOf(b)) ||
                       (keyOf(side[0]) == keyOf(b) && keyOf(side[1]) == keyOf(a));
            };
            if (std::none_of(plan.sides.begin(), plan.sides.end(), same)) {
                plan.sides.push_back({a, b});
            }
        }
    }

    /// The faces to cut finer where the facets sewn pass through one another, as those either side
    /// of a wall thinner than their chords are deep can: the ones whose facets run inside the
    /// material there, as a round rim's do. The others', a bore's beside it, are on the wall's
    /// other side already, and nearer to it the finer they are. @p touches where one of their edges
    /// touches another of them: it is cut there from now on, which may be all it takes.
    std::vector<FacePlan*> crossing(bool& touches) {
        const double tol = flatWithin();
        std::unordered_map<std::string, FacePlan*> named;
        for (FacePlan& plan : plans_) {
            if (plan.rectangle || plan.outline) named.emplace(plan.face->topoId.tag(), &plan);
        }
        std::set<FacePlan*> inside;
        std::set<FacePlan*> any;
        std::unordered_set<std::string> met;
        for (const Face* facet : topo::GeometryValidator::crossingFaces(*result_.solid, tol)) {
            const std::string name = logicalFace(facet->topoId.tag());
            met.insert(name);
            const auto found = named.find(name);
            if (found == named.end()) continue;
            any.insert(found->second);
            Vec3 middle;
            double corners = 0.0;
            const HalfEdge* h = facet->outerLoop->halfEdge;
            do {
                middle = middle + h->origin->point;
                corners += 1.0;
                h = h->next;
            } while (h != facet->outerLoop->halfEdge);
            middle = middle / corners;
            const Face& face = *found->second->face;
            const math::Vec2 at = face.exactSurface->invert(middle);
            const Vec3 out = face.exactSurface->normal(at.x, at.y) * (face.reversed ? -1.0 : 1.0);
            const double depth = (face.exactSurface->evaluate(at.x, at.y) - middle).dot(out);
            if (depth > tolerance_.linear) inside.insert(found->second);
        }
        std::vector<const Face*> others;
        for (const FacePlan& plan : plans_) {
            if (met.count(plan.face->topoId.tag()) != 0) others.push_back(plan.face);
        }
        touches = findSharedCircles(any);
        touches = findEdgesOnFaces(any) || touches;
        for (FacePlan* plan : any) touches = findCornersOnFace(*plan, others) || touches;
        std::set<FacePlan*>& through = inside.empty() ? any : inside;
        // A flat face whose loops run along one another crosses nothing, and is no polygon either.
        std::unordered_set<std::string> along;
        for (const Face* facet : topo::GeometryValidator::selfCrossingFaces(*result_.solid, tol)) {
            along.insert(logicalFace(facet->topoId.tag()));
        }
        std::vector<FacePlan*> out;
        for (FacePlan& plan : plans_) {
            if (through.count(&plan) != 0 || along.count(plan.face->topoId.tag()) != 0) {
                out.push_back(&plan);
            }
        }
        return out;
    }

    /// Whether the facets sewn have anything inside: a thin body's two sides, cut coarsely, can
    /// lie on one another or change places.
    bool enclosesABody() const {
        double volume = 0.0;
        double area = 0.0;
        const Vec3 from = faces_.empty() ? Vec3() : faces_.front().points.front();
        for (const auto& face : faces_) {
            const auto add = [&](const std::vector<Vec3>& loop) {
                Vec3 n;
                for (std::size_t k = 1; k + 1 < loop.size(); ++k) {
                    n = n + (loop[k] - loop[0]).cross(loop[k + 1] - loop[0]);
                }
                return n;
            };
            Vec3 n = add(face.points);
            for (const auto& hole : face.holes) n = n + add(hole);
            volume += (face.points.front() - from).dot(n) / 6.0;
            area += 0.5 * n.length();
        }
        return volume > 1e-9 * area * size_;
    }

    /// The facets joined, each chord named for its edge. False, with why, where they do not join.
    bool sew() {
        // Facets that meet have the same points, to the last bit: nothing else is welded to them,
        // or put into a side of theirs it passes near.
        auto solid = SolidSewer::sew(faces_, std::min(SolidSewer::kDefaultWeldTol, 1e-9 * size_));
        if (solid == nullptr || !solid->checkManifold()) {
            result_.error = "the facets did not join into a closed solid";
            return false;
        }
        // Each chord named for its edge, and recording its curve, one NURBS for all of them.
        std::unordered_map<const Edge*, std::shared_ptr<geo::NurbsCurve>> ideals;
        for (auto& e : solid->edges()) {
            if (e.halfEdge == nullptr || e.halfEdge->next == nullptr) continue;
            auto a = keyOf(e.halfEdge->origin->point);
            auto b = keyOf(e.halfEdge->next->origin->point);
            if (b < a) std::swap(a, b);
            const auto found = chordOf_.find({a, b});
            if (found == chordOf_.end()) continue;
            const ChordOf& chord = found->second;
            const Edge& source = *chord.edge;
            if (source.topoId.isValid()) {
                e.topoId = chord.of == 1
                               ? source.topoId
                               : topo::TopologyID::fromTag(source.topoId.tag() +
                                                           "/chord:" + std::to_string(chord.k));
            }
            if (importEdges_.count(&source) != 0) {
                // An import's chord records its edge's NURBS curve, as its bridge's does.
                if (source.curve && source.curve->degree() > 1) e.analyticCurve = source.curve;
                continue;
            }
            if (!source.exactCurve || source.exactCurve->kind() == geo::CurveKind::Line) continue;
            auto& ideal = ideals[&source];
            if (!ideal) {
                try {
                    ideal =
                        source.exactCurve->toNurbs(std::min(source.curveStart, source.curveEnd),
                                                   std::max(source.curveStart, source.curveEnd));
                } catch (const std::exception& error) {
                    result_.error = "edge " + source.topoId.tag() +
                                    " has no NURBS form over its range: " + error.what();
                    return false;
                }
            }
            e.analyticCurve = ideal;
        }
        result_.solid = std::move(solid);
        return true;
    }

    const topo::Solid& exact_;
    const FacetPlan& plan_;
    const Crossing crossing_;
    const math::ModelTolerance tolerance_;
    const double size_;
    const std::size_t limit_;
    FacetedSolid result_;
    std::vector<FacePlan> plans_;
    std::unordered_map<const Face*, const FacePlan*> planOf_;
    double importSize_ = 0.0;  ///< the part's size, as facetCurved measures it
    std::unordered_set<const Edge*> importEdges_;
    std::unordered_map<const Edge*, Samples> imported_;  ///< an import's edges, cut once
    std::unordered_map<const Edge*, int> steps_;
    /// How many times over each edge is cut twice as fine, on account of a face it bounds.
    std::unordered_map<const Edge*, int> halvings_;
    /// Where an edge touches a seam of a face it bounds, and that seam it (findTouches).
    std::unordered_map<const Edge*, std::vector<std::pair<double, Vec3>>> touches_;
    std::vector<Vec3> places_;  ///< of all of touches_
    /// Each those that leave one point, or one line two faces touch along, the same way.
    std::vector<std::vector<Branch>> beside_;
    /// Edges of one circle that run along one another, cut together (findSharedCircles).
    std::vector<std::vector<const Edge*>> together_;
    std::vector<Pinch> pinches_;
    std::vector<Hugging> hugging_;
    bool again_ = false;  ///< a seam has points since the edges were cut
    std::unordered_map<const Edge*, Samples> samples_;
    std::map<std::pair<Key, Key>, ChordOf> chordOf_;
    std::vector<SolidSewer::InputFace> faces_;
};

}  // namespace

namespace {

/// @p asked with each resolution that coarsens made so coarse that no face is cut into many more
/// facets than its budget.
FacetPlan withinBudgets(const topo::Solid& exact, const FacetPlan& asked) {
    constexpr int kMostTimes = 12;  // a neighbour's own chords may leave it over for good
    FacetPlan plan = asked;
    for (int time = 0; time < kMostTimes; ++time) {
        const auto over = ExactBridge(exact, plan).overBudget();
        if (over.empty()) break;
        for (const auto& [feature, times] : over) {
            FacetResolution& resolution = plan.byFeature[feature];
            // The facets go down with the tolerance where a face is round both ways.
            const double by = std::max(times, 1.1);
            if (resolution.chordTolerance > 0.0) {
                resolution.chordTolerance *= by;
            } else {
                resolution.segmentsPerTurn = std::max(
                    3, static_cast<int>(std::floor(resolution.segmentsPerTurn / std::sqrt(by))));
            }
        }
    }
    return plan;
}

}  // namespace

FacetedSolid facetExact(const topo::Solid& exact, const FacetPlan& asked) {
    // A face with a NURBS carrier is an import's (Ruling 17): it is cut as the import's own
    // bridge cuts it (facetCurved), and a polyhedron with one is too.
    const bool imported =
        std::any_of(exact.faces().begin(), exact.faces().end(),
                    [](const Face& face) { return face.alive && face.surface != nullptr; });
    if (!imported && flatAndStraight(exact)) {
        // A polyhedron is its own bridge: its faces one facet each, its edges one chord.
        if (auto solid = flatCopy(exact)) {
            FacetedSolid result;
            if (!solid->checkManifold()) {
                result.error = "the facets did not join into a closed solid";
                return result;
            }
            result.solid = std::move(solid);
            result.copied = true;
            return result;
        }
    }
    const FacetPlan plan = withinBudgets(exact, asked);
    using Crossing = ExactBridge::Crossing;
    FacetedSolid cut = ExactBridge(exact, plan).run();
    const auto crosses = [&exact](const FacetedSolid& facets) {
        const double within =
            std::max(topo::GeometryValidator::kDefaultTol, 1e-9 * topo::exactExtent(exact));
        return !topo::GeometryValidator::crossingFaces(*facets.solid, within).empty();
    };
    if (!plan.apart || !cut.solid || !crosses(cut)) return cut;
    // Finer first is best beside a thin wall, and leaves the facets of two faces that leave a
    // curve along one another crossing: once more, alike first. Where neither is enough, finer
    // however slowly those that fold over get fewer: ones that cross are none of a part's.
    for (const Crossing next : {Crossing::AlikeFirst, Crossing::FinerOn}) {
        FacetedSolid again = ExactBridge(exact, plan, next).run();
        if (again.solid && !crosses(again)) return again;
    }
    return cut;
}

FacetedSolid facetExact(const topo::Solid& exact, const FacetResolution& resolution) {
    return facetExact(exact, FacetPlan{resolution, {}, false});
}

}  // namespace hz::model
