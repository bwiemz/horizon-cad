#include "horizon/modeling/PartPicks.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <utility>

#include "ExactMass.h"
#include "MassIntegrals.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBounds.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Queries.h"

namespace hz::model {

using math::Vec3;

namespace {

/// Whether @p edge is exact, and not a chord.
bool isExactEdge(const topo::Edge& edge) {
    return edge.exactCurve != nullptr && edge.analyticCurve == nullptr;
}

/// The middle of the box around all of @p faces.
Vec3 middleOf(const std::vector<const topo::Face*>& faces) {
    math::BoundingBox box;
    for (const topo::Face* face : faces) {
        if (const math::BoundingBox around = exact::smallestBoxOf(*face); around.isValid()) {
            box.expand(around);
        }
    }
    return box.isValid() ? box.center() : Vec3::Zero;
}

/// Whether each of @p edges is straight.
bool areStraight(const std::vector<const topo::Edge*>& edges) {
    // A facetted solid's straight edge is one; one name's several are a curve's chords.
    if (!isExactEdge(*edges.front())) return edges.size() == 1;
    for (const topo::Edge* edge : edges) {
        if (edge->exactCurve && edge->exactCurve->kind() == geo::CurveKind::Line) continue;
        const auto frame = MateGeometry::frameForEdges({edge});
        if (!frame || frame->kind != MateFrameKind::Line) return false;
    }
    return true;
}

/// The length of @p curve between @p from and @p to, by Gauss-Legendre's ten points over each half,
/// halved until the two halves together are what the whole was, to a hundred-billionth.
double lengthOver(const geo::Curve3& curve, double from, double to) {
    static constexpr std::array<double, 5> kAt{0.1488743389816312, 0.4333953941292472,
                                               0.6794095682990244, 0.8650633666889845,
                                               0.9739065285171717};
    static constexpr std::array<double, 5> kWeight{0.2955242247147529, 0.2692667193099963,
                                                   0.2190863625159820, 0.1494513491505806,
                                                   0.0666713443086881};
    const auto over = [&curve](double a, double b) {
        const double middle = 0.5 * (a + b), half = 0.5 * (b - a);
        double sum = 0.0;
        for (std::size_t i = 0; i < kAt.size(); ++i) {
            sum += kWeight[i] * (curve.derivatives(middle + half * kAt[i]).d1.length() +
                                 curve.derivatives(middle - half * kAt[i]).d1.length());
        }
        return sum * half;
    };
    struct Part {
        double from, to, length;
        int depth;
    };
    const double whole = over(from, to);
    std::vector<Part> parts{{from, to, whole, 0}};
    double length = 0.0;
    constexpr int kMostHalvings = 24;
    while (!parts.empty()) {
        const Part part = parts.back();
        parts.pop_back();
        const double middle = 0.5 * (part.from + part.to);
        const double one = over(part.from, middle), other = over(middle, part.to);
        if (std::abs(one + other - part.length) <= 1e-11 * whole || part.depth >= kMostHalvings) {
            length += one + other;
            continue;
        }
        parts.push_back({part.from, middle, one, part.depth + 1});
        parts.push_back({middle, part.to, other, part.depth + 1});
    }
    return length;
}

}  // namespace

bool FacePick::isExact() const {
    return faces.front()->exactSurface != nullptr && faces.front()->analyticSurface == nullptr;
}

bool EdgePick::isExact() const {
    return isExactEdge(*edges.front());
}

std::vector<FacePick> facePicks(const topo::Solid& solid) {
    std::vector<FacePick> picks;
    std::map<std::string, std::size_t> rowOf;
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive || !face.topoId.isValid() || !face.outerLoop || !face.outerLoop->halfEdge) {
            continue;
        }
        std::string name = logicalFace(face.topoId.tag());
        const auto [row, isNew] = rowOf.emplace(name, picks.size());
        if (isNew) {
            picks.emplace_back();
            picks.back().name = std::move(name);
        }
        picks[row->second].faces.push_back(&face);
    }
    for (FacePick& pick : picks) {
        pick.frame = MateGeometry::frameForFace(*pick.faces.front());
        if (pick.isFlat() && pick.faces.size() > 1) pick.frame.reset();
        const MateFrame* plane = pick.plane();
        pick.middle = plane != nullptr ? plane->origin : middleOf(pick.faces);
    }
    return picks;
}

std::vector<EdgePick> edgePicks(const topo::Solid& solid) {
    std::vector<EdgePick> picks;
    std::map<std::string, std::size_t> rowOf;
    for (const topo::Edge& edge : solid.edges()) {
        const topo::HalfEdge* he = edge.halfEdge;
        if (!edge.alive || !edge.topoId.isValid() || he == nullptr || he->origin == nullptr ||
            he->next == nullptr || he->next->origin == nullptr) {
            continue;
        }
        if (edge.topoId.tag().find("/seam:") != std::string::npos) continue;
        std::string name = logicalEdge(edge.topoId.tag());
        const auto [row, isNew] = rowOf.emplace(name, picks.size());
        if (isNew) {
            picks.emplace_back();
            picks.back().name = std::move(name);
        }
        picks[row->second].edges.push_back(&edge);
    }
    for (EdgePick& pick : picks) {
        pick.frame = MateGeometry::frameForEdges(pick.edges);
        pick.isStraight = areStraight(pick.edges);
        pick.from = pick.edges.front()->halfEdge->origin->point;
        pick.to = pick.edges.back()->halfEdge->next->origin->point;
        pick.middle = middleOf(*pick.edges[pick.edges.size() / 2]);
    }
    return picks;
}

std::vector<MatePick> matePicks(const topo::Solid& solid, bool withEdges) {
    std::vector<MatePick> picks;
    std::map<std::string, std::size_t> seen;
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive || !face.topoId.isValid()) continue;
        std::string name = logicalFace(face.topoId.tag());
        if (!seen.emplace(name, 0).second) continue;
        if (auto frame = MateGeometry::frameForFace(face)) {
            picks.push_back({false, std::move(name), *frame});
        }
    }
    if (!withEdges) return picks;
    // The pieces of an edge together, as a mate finds them (MateGeometry::frameForEdge).
    std::vector<std::pair<std::string, std::vector<const topo::Edge*>>> wholes;
    seen.clear();
    for (const topo::Edge& edge : solid.edges()) {
        const topo::HalfEdge* he = edge.halfEdge;
        if (!edge.alive || !edge.topoId.isValid() || he == nullptr || he->origin == nullptr ||
            he->next == nullptr || he->next->origin == nullptr ||
            edge.topoId.tag().find("/seam:") != std::string::npos) {
            continue;
        }
        std::string whole = wholeEdgeName(edge.topoId.tag());
        const auto [row, isNew] = seen.emplace(whole, wholes.size());
        if (isNew) wholes.emplace_back(std::move(whole), std::vector<const topo::Edge*>{});
        wholes[row->second].second.push_back(&edge);
    }
    for (auto& [whole, edges] : wholes) {
        if (auto frame = MateGeometry::frameForEdges(edges)) {
            picks.push_back({true, std::move(whole), *frame});
        }
    }
    return picks;
}

double distanceTo(const topo::Edge& edge, const Vec3& point) {
    const Vec3 from = edge.halfEdge->origin->point, to = edge.halfEdge->next->origin->point;
    if (!edge.exactCurve) {
        const Vec3 way = to - from;
        const double length2 = way.dot(way);
        const double t =
            length2 > 0.0 ? std::clamp((point - from).dot(way) / length2, 0.0, 1.0) : 0.0;
        return (point - (from + way * t)).length();
    }
    const double least = std::min(edge.curveStart, edge.curveEnd);
    const double most = std::max(edge.curveStart, edge.curveEnd);
    const auto part = edge.exactCurve->toNurbs(least, most);
    if (!part) return std::min((point - from).length(), (point - to).length());
    return (part->evaluate(part->nearestParameter(point)) - point).length();
}

std::optional<double> areaOf(const topo::Face& face) {
    if (face.exactSurface) return detail::exactArea(face);
    double area = 0.0;
    for (const auto& [a, b, c] : detail::faceTriangles(face)) {
        area += 0.5 * (b - a).cross(c - a).length();
    }
    return area;
}

double lengthOf(const topo::Edge& edge) {
    if (!edge.exactCurve) {
        const topo::HalfEdge* he = edge.halfEdge;
        return (he->next->origin->point - he->origin->point).length();
    }
    const double from = edge.curveStart, to = edge.curveEnd;
    const geo::Curve3& curve = *edge.exactCurve;
    if (curve.kind() == geo::CurveKind::Line || curve.kind() == geo::CurveKind::Circle) {
        return curve.derivatives(from).d1.length() * std::abs(to - from);
    }
    // From knot to knot of a B-spline: it is smooth between them.
    const auto* spline = dynamic_cast<const geo::NurbsCurve*>(&curve);
    if (const auto* met = dynamic_cast<const geo::IntersectionCurve*>(&curve)) {
        spline = met->fit().get();
    }
    const double least = std::min(from, to), most = std::max(from, to);
    double length = 0.0;
    double at = least;
    if (spline != nullptr) {
        for (const double knot : spline->knots()) {
            if (knot <= at || knot >= most) continue;
            length += lengthOver(curve, at, knot);
            at = knot;
        }
    }
    return length + lengthOver(curve, at, most);
}

Vec3 middleOf(const topo::Edge& edge) {
    if (edge.exactCurve) {
        return edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
    }
    return (edge.halfEdge->origin->point + edge.halfEdge->next->origin->point) * 0.5;
}

Vec3 facingAt(const topo::Face& face, const Vec3& point, double outward) {
    if (!face.exactSurface) return topo::loopNormal(&face) * outward;
    const math::Vec2 at = face.exactSurface->invert(point);
    const Vec3 normal = face.exactSurface->normal(at.x, at.y);
    return face.reversed ? normal * -1.0 : normal;
}

}  // namespace hz::model
