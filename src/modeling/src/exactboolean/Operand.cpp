#include "Operand.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <optional>
#include <sstream>
#include <unordered_map>
#include <utility>
#include <vector>

#include "Probe.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Naming.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec2;
using math::Vec3;

namespace {

/// How near a fitted course keeps to its curve, in tolerances: as the intersection library's do.
constexpr double kCourseFit = 0.1;

/// How far past a surface's range, or a period's width, a loop may lie by rounding, against its
/// size. (A fitted course may be off by its tolerance.)
constexpr double kParameterSlack = 1e-9;

/// A B-spline surface with fewer spans than this along a direction is boxed in that many parts of
/// it, whose control points stand nearer it than the whole's do.
constexpr int kPatches = 4;

bool finite(const Vec2& p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

/// The pieces of @p loop, whose half-edges are @p ring, added to @p domain's.
void addPieces(const topo::LoopPolygon& loop, FaceDomain& domain) {
    for (std::size_t i = 0; i < loop.size(); ++i) {
        const topo::LoopSegment& chord = loop[i];
        UvPiece piece;
        piece.curve = chord.curve;
        piece.t0 = chord.t0;
        piece.t1 = chord.t1;
        piece.shift = chord.shift;
        piece.a = chord.a;
        piece.b = chord.b;
        piece.bound(UvPiece::kClosely);
        const Vec2 next = loop[(i + 1) % loop.size()].a;
        domain.pieces.push_back(piece);
        if (next.x == chord.b.x && next.y == chord.b.y) continue;
        UvPiece jump;
        jump.a = chord.b;
        jump.b = next;
        jump.bound(UvPiece::kClosely);
        domain.pieces.push_back(jump);
    }
}

/// From how many pieces on a face's boundary is indexed.
constexpr std::size_t kManyPieces = 64;

/// The index of @p domain's sides and pieces, of a face of many.
std::shared_ptr<const SideIndex> indexOf(const FaceDomain& domain) {
    if (domain.pieces.size() < kManyPieces) return nullptr;
    auto index = std::make_shared<SideIndex>();
    std::vector<std::pair<std::size_t, BoundingBox>> sides;
    sides.reserve(domain.sides.size());
    for (std::size_t k = 0; k < domain.sides.size(); ++k) {
        const FaceSide& side = domain.sides[k];
        sides.emplace_back(k, grown(side.bounds, side.edge->tolerance));
    }
    index->sides.load(std::move(sides));
    std::vector<math::IntervalBands::Interval> along;
    along.reserve(domain.pieces.size());
    for (const UvPiece& piece : domain.pieces) along.push_back({piece.box.min.x, piece.box.max.x});
    index->alongU = math::IntervalBands(along);
    for (std::size_t k = 0; k < along.size(); ++k) {
        along[k] = {domain.pieces[k].box.min.y, domain.pieces[k].box.max.y};
    }
    index->alongV = math::IntervalBands(along);
    return index;
}

/// The extent of @p loops along u, or along v, as it is known for certain: each point is where it
/// is to within half of @p allowance, a distance on @p surface, so at a pole not at all.
geo::Interval surely(const std::vector<topo::LoopPolygon>& loops, const geo::Surface& surface,
                     bool alongU, double allowance) {
    geo::Interval sure{std::numeric_limits<double>::infinity(),
                       -std::numeric_limits<double>::infinity()};
    for (const topo::LoopPolygon& loop : loops) {
        for (const topo::LoopSegment& chord : loop) {
            const geo::SurfaceDerivatives here = surface.derivatives(chord.a.x, chord.a.y);
            const double speed = (alongU ? here.du : here.dv).length();
            if (!(speed > 0.0)) continue;
            const double x = alongU ? chord.a.x : chord.a.y;
            sure.min = std::min(sure.min, x + 0.5 * allowance / speed);
            sure.max = std::max(sure.max, x - 0.5 * allowance / speed);
        }
    }
    return sure;
}

/// The window of a face whose loops reach from @p lo to @p hi along u, or along v: held to that
/// direction's range where it does not wrap, and to one period where it does. False where they run
/// past either by more than @p allowance, a distance on @p surface.
bool window(double lo, double hi, const std::vector<topo::LoopPolygon>& loops,
            const geo::Surface& surface, bool alongU, double allowance, geo::Interval& out) {
    const geo::Interval range = alongU ? surface.uRange() : surface.vRange();
    const bool periodic = alongU ? surface.periodicU() : surface.periodicV();
    const double period = range.max - range.min;
    const auto fits = [&](const geo::Interval& extent) {
        const double slack = kParameterSlack * std::max(1.0, hi - lo);
        if (periodic) return !(extent.max - extent.min > period + slack);
        return !(extent.min < range.min - slack) && !(extent.max > range.max + slack);
    };
    if (!fits({lo, hi}) && !fits(surely(loops, surface, alongU, allowance))) return false;
    if (periodic) {
        out = {lo, std::min(hi, lo + period)};
    } else {
        out = {std::max(lo, range.min), std::min(hi, range.max)};
    }
    return true;
}

/// Grows @p box by the control points of @p surface over @p uv, in a few parts.
void addSpline(const geo::NurbsSurface& surface, const geo::intersect::UvBox& uv,
               BoundingBox& box) {
    if (!(uv.u.max > uv.u.min) || !(uv.v.max > uv.v.min)) return;
    const int spansU = surface.controlPointCountU() - surface.degreeU();
    const int spansV = surface.controlPointCountV() - surface.degreeV();
    const int partsU = spansU < kPatches ? kPatches : 1;
    const int partsV = spansV < kPatches ? kPatches : 1;
    const auto at = [](const geo::Interval& r, int i, int n) {
        return i == n ? r.max : r.min + (r.max - r.min) * i / n;
    };
    for (int i = 0; i < partsU; ++i) {
        for (int j = 0; j < partsV; ++j) {
            const auto part = surface.toNurbs(at(uv.u, i, partsU), at(uv.u, i + 1, partsU),
                                              at(uv.v, j, partsV), at(uv.v, j + 1, partsV));
            for (const auto& row : part->controlPoints()) {
                for (const Vec3& p : row) box.expand(p);
            }
        }
    }
}

/// Grows @p box by where the inside of @p domain, on a sphere or a torus, reaches furthest along
/// an axis: where the surface's normal lies along it. On a plane, a cylinder and a cone the
/// furthest points are on the edges: each point of those lies on a straight line of the surface,
/// and one of the line's two ends within the face is as far.
void addBulge(const FaceDomain& domain, BoundingBox& box) {
    const geo::Surface& surface = *domain.face->exactSurface;
    const auto reaches = [&](const Vec2& uv) {
        if (pointInFace(domain, uv, 0.0) != Where::Outside)
            box.expand(surface.evaluate(uv.x, uv.y));
    };
    const std::array<Vec3, 6> axes = {Vec3(1, 0, 0),  Vec3(-1, 0, 0), Vec3(0, 1, 0),
                                      Vec3(0, -1, 0), Vec3(0, 0, 1),  Vec3(0, 0, -1)};
    if (const auto* sphere = dynamic_cast<const geo::Sphere*>(&surface)) {
        for (const Vec3& axis : axes) {
            reaches(surface.invert(sphere->frame().origin + axis * std::abs(sphere->radius())));
        }
    } else if (const auto* torus = dynamic_cast<const geo::Torus*>(&surface)) {
        const geo::Frame& f = torus->frame();
        for (const Vec3& axis : axes) {
            const Vec3 d(axis.dot(f.x), axis.dot(f.y), axis.dot(f.z));
            const double across = std::hypot(d.x, d.y);
            // Along the torus's own axis a whole circle is as far, and an edge crosses it: a line
            // across a loop's inside leaves it by its edges.
            if (across > 0.0) reaches({std::atan2(d.y, d.x), std::atan2(d.z, across)});
        }
    }
}

/// Whether a face over @p v on @p torus runs through where its tube comes nearest its axis, or
/// from its one pole to the other, and the two sides of that are not told apart at @p tol: the
/// tube clears the axis by less, or its poles are as near one another and yet not one.
bool runsThroughANarrowThroat(const geo::Torus& torus, const geo::Interval& v, double tol) {
    const double major = torus.majorRadius();
    const double minor = torus.minorRadius();
    if (torus.reachesAxis()) {
        const double apart = 2.0 * std::sqrt(std::max(0.0, (minor - major) * (minor + major)));
        return apart > 0.0 && apart <= tol && v.max - v.min > torus.poleAngle();
    }
    if (major - minor > tol) return false;
    const double throat = math::kPi + math::kTwoPi * std::ceil((v.min - math::kPi) / math::kTwoPi);
    return throat <= v.max;
}

/// The box around @p domain's face, its loops laid out.
BoundingBox boundsOfDomain(const FaceDomain& domain) {
    BoundingBox box;
    for (const FaceSide& side : domain.sides) box.expand(side.bounds);
    if (const auto* spline =
            dynamic_cast<const geo::NurbsSurface*>(domain.face->exactSurface.get())) {
        addSpline(*spline, domain.box, box);
    } else {
        addBulge(domain, box);
    }
    return box;
}

/// The edges of @p ring, a seam once, added to @p sides with their boxes; false where one is not
/// finite.
bool addSides(const std::vector<const topo::HalfEdge*>& ring, std::vector<FaceSide>& sides) {
    for (const topo::HalfEdge* h : ring) {
        const topo::Edge* edge = h->edge;
        // A seam is walked twice, once each way.
        if (h->twin != nullptr && h->twin->face == h->face && edge->halfEdge != h) continue;
        BoundingBox bounds = curveBounds(*edge->exactCurve, edge->curveStart, edge->curveEnd);
        if (!bounds.isValid()) return false;
        double own = edge->tolerance;
        for (const topo::Vertex* end : {h->origin, h->next->origin}) {
            if (!isFinite(end->point)) return false;
            bounds.expand(end->point);
            own = std::max(own, end->tolerance);
        }
        if (!std::isfinite(own)) return false;
        sides.push_back({edge, grown(bounds, std::max(0.0, own))});
    }
    return true;
}

/// Why @p h cannot be cut; empty when it can.
std::string problemOf(const topo::HalfEdge& h) {
    if (h.edge == nullptr || h.origin == nullptr || h.next == nullptr ||
        h.next->origin == nullptr || h.next->edge == nullptr) {
        return "a loop of it is broken";
    }
    const auto its = [&h](const char* what) {
        return "its edge" + (h.edge->topoId.isValid() ? " " + nameOf(*h.edge) : std::string()) +
               what;
    };
    if (!h.edge->exactCurve) return its(" has no exact curve");
    if (!h.pcurve) return its(" has no course on it");
    if (h.edge->halfEdge == nullptr || h.edge->halfEdge->origin == nullptr ||
        h.edge->halfEdge->next == nullptr || h.edge->halfEdge->next->origin == nullptr) {
        return its(" is broken");
    }
    if (h.twin == nullptr || h.twin->face == nullptr || !h.twin->face->alive) {
        return its(" has no face on its other side");
    }
    if (!(h.edge->curveStart != h.edge->curveEnd)) return its(" has no length");
    // What is worked out along a course is worked out a turn of it at a time.
    const auto turnsPast = [](double from, double to, double turn) {
        return !(std::abs(to - from) <= 1.5 * turn);
    };
    const geo::Curve3& curve = *h.edge->exactCurve;
    if ((curve.periodic() &&
         turnsPast(h.edge->curveStart, h.edge->curveEnd, curve.range().max - curve.range().min)) ||
        (dynamic_cast<const geo::Circle2D*>(h.pcurve.get()) != nullptr &&
         turnsPast(h.pcurveStart, h.pcurveEnd, math::kTwoPi))) {
        return its(" runs round more than once");
    }
    return {};
}

/// The solid's edges and corners into @p operand, whose faces are laid out: every edge its faces
/// use has been read there.
void addEdges(Operand& operand) {
    std::unordered_map<const topo::Vertex*, int> placeOfVertex;
    for (const topo::Vertex& v : operand.solid->vertices()) {
        if (!v.alive) continue;
        placeOfVertex.emplace(&v, static_cast<int>(operand.vertices.size()));
        operand.vertices.push_back(&v);
    }
    std::unordered_map<const topo::Edge*, const BoundingBox*> boundsOfSide;
    for (const FaceDomain& face : operand.faces) {
        for (const FaceSide& side : face.sides) boundsOfSide.emplace(side.edge, &side.bounds);
    }
    std::unordered_map<const topo::Edge*, int> placeOfEdge;
    std::vector<std::pair<std::size_t, BoundingBox>> entries;
    for (const topo::Edge& e : operand.solid->edges()) {
        const auto side = boundsOfSide.find(&e);
        if (!e.alive || side == boundsOfSide.end()) continue;
        EdgeDomain domain;
        domain.edge = &e;
        domain.lo = std::min(e.curveStart, e.curveEnd);
        domain.hi = std::max(e.curveStart, e.curveEnd);
        domain.atLo = e.halfEdge->origin;
        domain.atHi = e.halfEdge->next->origin;
        if (e.curveEnd < e.curveStart) std::swap(domain.atLo, domain.atHi);
        domain.bounds = *side->second;
        placeOfEdge.emplace(&e, static_cast<int>(operand.edges.size()));
        entries.emplace_back(operand.edges.size(), domain.bounds);
        operand.edges.push_back(domain);
    }
    operand.edgeIndex.load(std::move(entries));
    std::vector<std::size_t> lastFaceOf(operand.vertices.size(), operand.faces.size());
    for (std::size_t f = 0; f < operand.faces.size(); ++f) {
        const FaceDomain& face = operand.faces[f];
        std::vector<int> edges;
        std::vector<int> vertices;
        for (const FaceSide& side : face.sides) {
            const int e = placeOfEdge.at(side.edge);
            edges.push_back(e);
            const EdgeDomain& domain = operand.edges[static_cast<std::size_t>(e)];
            for (const topo::Vertex* v : {domain.atLo, domain.atHi}) {
                const int at = placeOfVertex.at(v);
                std::size_t& last = lastFaceOf[static_cast<std::size_t>(at)];
                if (last != f) vertices.push_back(at);
                last = f;
            }
        }
        operand.edgesOf.push_back(std::move(edges));
        operand.verticesOf.push_back(std::move(vertices));
    }
}

}  // namespace

void UvPiece::bound(double slack) {
    box = {};
    box.add(a);
    box.add(b);
    if (curve != nullptr) addStretch(box, *curve, t0, t1, shift, slack);
}

Nearest nearestOn(const geo::Curve3& curve, double lo, double hi, const Vec3& point) {
    Nearest nearest{lo, (curve.evaluate(lo) - point).length()};
    const auto offer = [&](double t) {
        const double distance = (curve.evaluate(t) - point).length();
        if (distance < nearest.distance) nearest = {t, distance};
    };
    offer(hi);
    double t = curve.closestParameter(point);
    if (curve.periodic()) t = intoWindow(t, lo, curve.range().max - curve.range().min);
    if (t > lo && t < hi) {
        offer(t);
    } else if (const auto* ellipse = dynamic_cast<const geo::EllipseCurve*>(&curve)) {
        if (const auto again = ellipse->closestBetween(point, lo, hi)) offer(*again);
    }
    return nearest;
}

double reachOf(const math::ModelTolerance& tolerance, double own, double other) {
    return tolerance.linear + std::max(0.0, own - tolerance.linear) +
           std::max(0.0, other - tolerance.linear);
}

geo::Pcurve courseOn(const geo::Surface& surface, const geo::Curve3& curve, double from, double to,
                     const math::ModelTolerance& tolerance, double reach) {
    return geo::pcurveOn(surface, curve, from, to, kCourseFit * tolerance.linear, reach);
}

std::optional<geo::Pcurve> ownCourse(const geo::Surface& surface, const topo::Edge& edge,
                                     double from, double to) {
    const bool onward = from == edge.curveStart && to == edge.curveEnd;
    if (!onward && !(from == edge.curveEnd && to == edge.curveStart)) return std::nullopt;
    if (edge.halfEdge == nullptr) return std::nullopt;
    for (const bool first : {true, false}) {
        const topo::HalfEdge* h = first ? edge.halfEdge : edge.halfEdge->twin;
        if (h == nullptr || h->face == nullptr || h->face->exactSurface.get() != &surface ||
            h->pcurve == nullptr) {
            continue;
        }
        geo::Pcurve course;
        course.curve = h->pcurve;
        const bool along = first == onward;
        course.start = along ? h->pcurveStart : h->pcurveEnd;
        course.end = along ? h->pcurveEnd : h->pcurveStart;
        course.deviation = course.standOff = edge.tolerance;
        return course;
    }
    return std::nullopt;
}

double intoWindow(double x, double from, double period) {
    return period > 0.0 ? x + std::ceil((from - x) / period) * period : x;
}

std::string placeOf(const Vec3& point) {
    std::ostringstream out;
    out << "(" << point.x << ", " << point.y << ", " << point.z << ")";
    return out.str();
}

std::string nameOf(const topo::Edge& edge) {
    return edge.topoId.isValid() ? logicalEdge(edge.topoId.tag())
                                 : "number " + std::to_string(edge.id);
}

std::string nameOf(const topo::Face& face) {
    return face.topoId.isValid() ? logicalFace(face.topoId.tag())
                                 : "number " + std::to_string(face.id);
}

FaceDomain layOut(const topo::Face& face, const math::ModelTolerance& tolerance,
                  std::string& problem) {
    FaceDomain domain;
    domain.face = &face;
    const auto refuse = [&](const std::string& why) {
        problem = "face " + nameOf(face) + ": " + why;
        return domain;
    };
    if (!face.exactSurface) return refuse("it has no exact surface");
    const geo::Surface& surface = *face.exactSurface;
    const auto* torus = dynamic_cast<const geo::Torus*>(&surface);
    if (torus != nullptr && !(torus->minorRadius() > 0.0 &&
                              torus->majorRadius() + torus->minorRadius() > tolerance.linear)) {
        return refuse("it is a torus with no tube");
    }
    const double periodU = topo::uPeriod(surface);
    const double periodV = topo::vPeriod(surface);
    if (face.outerLoop == nullptr) return refuse("it has no loop");
    std::vector<const topo::Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    double allowance = 0.0;  // how far its loops may be from where they are
    for (const topo::Wire* wire : wires) {
        const bool outer = wire == face.outerLoop;
        std::vector<const topo::HalfEdge*> ring;
        if (wire == nullptr || wire->halfEdge == nullptr ||
            !topo::loopHalfEdges(face, *wire, ring)) {
            return refuse("a loop of it is broken");
        }
        std::vector<double> allowances;
        allowances.reserve(ring.size());
        for (const topo::HalfEdge* h : ring) {
            const std::string why = problemOf(*h);
            if (!why.empty()) return refuse(why);
            allowances.push_back(topo::joinAllowance(*h, tolerance));
            allowance = std::max(allowance, allowances.back());
        }
        if (!addSides(ring, domain.sides)) return refuse("an edge of it is not finite");
        topo::LoopPolygon loop;
        if (!topo::unwrapLoop(ring, topo::loopSamplesFor(ring, surface), surface, periodU, periodV,
                              allowances, loop, topo::loopSense(face, outer))) {
            return refuse("a loop of it closes only after winding round its surface");
        }
        if (!std::all_of(loop.begin(), loop.end(), [](const topo::LoopSegment& s) {
                return finite(s.a) && finite(s.b) && std::isfinite(s.t0) && std::isfinite(s.t1);
            })) {
            return refuse("an edge's course on it is not finite");
        }
        if (!outer) topo::alignLoop(loop, domain.loops.front(), periodU, periodV);
        addPieces(loop, domain);
        domain.loops.push_back(std::move(loop));
        domain.rings.push_back(std::move(ring));
    }
    ParameterBox extent;
    for (const UvPiece& piece : domain.pieces) extent.add(piece.box);
    if (!finite(extent.min) || !finite(extent.max)) {
        return refuse("an edge's course on it is not finite");
    }
    if (!window(extent.min.x, extent.max.x, domain.loops, surface, true, allowance, domain.box.u) ||
        !window(extent.min.y, extent.max.y, domain.loops, surface, false, allowance,
                domain.box.v)) {
        return refuse("a loop of it runs past the end of its surface or more than once round it");
    }
    if (torus != nullptr && runsThroughANarrowThroat(*torus, domain.box.v, tolerance.linear)) {
        return refuse("it runs through the middle of a torus too narrow there to tell its sides");
    }
    domain.index = indexOf(domain);
    domain.bounds = boundsOfDomain(domain);
    if (!isFinite(domain.bounds)) return refuse("its surface is not finite");
    return domain;
}

Operand prepare(const topo::Solid& solid, const math::ModelTolerance& tolerance) {
    Operand operand;
    operand.solid = &solid;
    operand.given = &solid;
    try {
        std::vector<std::pair<std::size_t, BoundingBox>> entries;
        for (const topo::Face& face : solid.faces()) {
            if (!face.alive) continue;
            if (BooleanCancellation::requested()) {
                operand.problem = "cancelled";
                return operand;
            }
            FaceDomain domain = layOut(face, tolerance, operand.problem);
            if (!operand.problem.empty()) return operand;
            operand.bounds.expand(domain.bounds);
            entries.emplace_back(operand.faces.size(), domain.bounds);
            operand.faces.push_back(std::move(domain));
        }
        if (operand.faces.empty()) {
            operand.problem = "it has no faces";
            return operand;
        }
        operand.index.load(std::move(entries));
        // Everything after this follows its links from one element to the next, unchecked.
        if (!solid.isValid()) {
            operand.problem = "its faces do not close up into a solid";
            return operand;
        }
        addEdges(operand);
    } catch (const std::exception& e) {
        operand.problem = std::string("it could not be read: ") + e.what();
    }
    return operand;
}

BoundingBox boundsOf(const topo::Face& face) {
    BoundingBox box;
    try {
        if (face.exactSurface) {
            std::string problem;
            // The tolerance only joins the loop's ends here: the face's own size gives it.
            std::vector<const topo::HalfEdge*> ring;
            BoundingBox rough;
            if (face.outerLoop != nullptr && topo::loopHalfEdges(face, *face.outerLoop, ring)) {
                // A flat face reaches as far as the edges round it.
                std::vector<FaceSide> sides;
                if (face.exactSurface->kind() == geo::SurfaceKind::Plane &&
                    std::all_of(ring.begin(), ring.end(),
                                [](const topo::HalfEdge* h) { return problemOf(*h).empty(); }) &&
                    addSides(ring, sides)) {
                    for (const FaceSide& side : sides) box.expand(side.bounds);
                    return box;
                }
                for (const topo::HalfEdge* h : ring) {
                    if (h->origin != nullptr) rough.expand(h->origin->point);
                    if (h->edge == nullptr || !h->edge->exactCurve) continue;
                    rough.expand(
                        curveBounds(*h->edge->exactCurve, h->edge->curveStart, h->edge->curveEnd));
                }
            }
            const FaceDomain domain =
                layOut(face, math::ModelTolerance::forExtent(rough.diagonal()), problem);
            return problem.empty() ? domain.bounds : BoundingBox();
        }
        std::vector<const topo::Wire*> wires{face.outerLoop};
        for (const topo::Wire* wire : wires) {
            std::vector<const topo::HalfEdge*> ring;
            if (wire == nullptr || wire->halfEdge == nullptr ||
                !topo::loopHalfEdges(face, *wire, ring)) {
                return {};
            }
            for (const topo::HalfEdge* h : ring) {
                if (h->origin == nullptr || !isFinite(h->origin->point)) return {};
                box.expand(h->origin->point);
            }
        }
    } catch (const std::exception&) {
        return {};
    }
    return box;
}

BoundingBox boundsOf(const topo::Solid& solid) {
    BoundingBox box;
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive) continue;
        const BoundingBox own = boundsOf(face);
        if (!own.isValid()) return {};
        box.expand(own);
    }
    return box;
}

}  // namespace hz::model::exact
