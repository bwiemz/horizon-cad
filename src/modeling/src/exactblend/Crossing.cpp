#include "Crossing.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <set>
#include <vector>

#include "../exactboolean/Probe.h"
#include "../exactboolean/Work.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::model::exact {

namespace {

/// The corners of @p face.
std::set<const topo::Vertex*> cornersOf(const FaceDomain& face) {
    std::set<const topo::Vertex*> corners;
    for (const auto& ring : face.rings) {
        for (const topo::HalfEdge* h : ring) corners.insert(h->origin);
    }
    return corners;
}

bool isBeside(const topo::Edge& edge, const topo::Face& face) {
    return edge.halfEdge->face == &face || edge.halfEdge->twin->face == &face;
}

class Crossing {
public:
    Crossing(const Operand& body, const math::ModelTolerance& tolerance)
        : m_body(body), m_tolerance(tolerance) {}

    std::string found() const {
        for (std::size_t f = 0; f < m_body.faces.size(); ++f) {
            stopIfCancelled();
            const FaceDomain& face = m_body.faces[f];
            const std::set<const topo::Vertex*> corners = cornersOf(face);
            const math::BoundingBox near = grown(face.bounds, m_tolerance.linear);
            for (const std::size_t e : m_body.edgeIndex.query(near)) {
                const EdgeDomain& edge = m_body.edges[e];
                if (isBeside(*edge.edge, *face.face) || !comesThrough(edge, face, corners))
                    continue;
                return nameOf(*edge.edge->halfEdge->face) + " and " + nameOf(*face.face);
            }
            for (const std::size_t g : m_body.index.query(near)) {
                if (g > f && crossRound(face, m_body.faces[g])) {
                    return nameOf(*face.face) + " and " + nameOf(*m_body.faces[g].face);
                }
            }
        }
        return {};
    }

private:
    const Operand& m_body;
    const math::ModelTolerance& m_tolerance;

    /// Whether @p edge comes to @p face elsewhere than at one of its @p corners.
    bool comesThrough(const EdgeDomain& edge, const FaceDomain& face,
                      const std::set<const topo::Vertex*>& corners) const {
        const auto met = geo::intersect::intersect(*edge.edge->exactCurve, {edge.lo, edge.hi},
                                                   face.face->exactSurface, face.box, m_tolerance);
        const auto isShared = [&](const math::Vec3& p) {
            return std::any_of(corners.begin(), corners.end(), [&](const topo::Vertex* v) {
                return (v == edge.atLo || v == edge.atHi) &&
                       v->point.distanceTo(p) <= 4.0 * reachOf(m_tolerance, v->tolerance);
            });
        };
        const auto isIn = [&](const math::Vec2& uv, const math::Vec3& p) {
            const Where where = pointInFace(face, uv, m_tolerance.linear);
            return where != Where::Outside && !isShared(p);
        };
        return std::any_of(met.points.begin(), met.points.end(),
                           [&](const auto& point) { return isIn(point.uv, point.point); }) ||
               std::any_of(met.overlaps.begin(), met.overlaps.end(), [&](const auto& along) {
                   const double s = 0.5 * (along.pcurve.start + along.pcurve.end);
                   return isIn(along.pcurve.curve->evaluate(s),
                               edge.edge->exactCurve->evaluate(0.5 * (along.t0 + along.t1)));
               });
    }

    /// Whether @p a and @p b cross in a curve that is inside both all round.
    bool crossRound(const FaceDomain& a, const FaceDomain& b) const {
        const geo::Surface& one = *a.face->exactSurface;
        const geo::Surface& two = *b.face->exactSurface;
        if (one.kind() == geo::SurfaceKind::Plane && two.kind() == geo::SurfaceKind::Plane) {
            return false;
        }
        // Two that go over into one another do not cross, as a ball's round and what it rolls on.
        for (const auto& ring : a.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face == b.face && isSmooth(*h->edge)) return false;
            }
        }
        const auto met =
            surfacesMeet(a.face->exactSurface, a.box, b.face->exactSurface, b.box, m_tolerance);
        const auto isInBoth = [&](const math::Vec2& onA, const math::Vec2& onB) {
            return pointInFace(a, onA, m_tolerance.linear) == Where::Inside &&
                   pointInFace(b, onB, m_tolerance.linear) == Where::Inside;
        };
        const auto half = [](const geo::Pcurve& course) {
            return course.curve->evaluate(0.5 * (course.start + course.end));
        };
        return std::any_of(met.branches.begin(), met.branches.end(),
                           [&](const auto& branch) {
                               return branch.onA.curve && branch.onB.curve &&
                                      isInBoth(half(branch.onA), half(branch.onB));
                           }) ||
               std::any_of(met.points.begin(), met.points.end(),
                           [&](const auto& point) { return isInBoth(point.onA, point.onB); });
    }
};

}  // namespace

std::string crossingIn(const Operand& body, const math::ModelTolerance& tolerance) {
    return Crossing(body, tolerance).found();
}

}  // namespace hz::model::exact
