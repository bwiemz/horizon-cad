#include "Crossing.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <set>
#include <vector>

#include "../exactboolean/Probe.h"
#include "../exactboolean/Work.h"
#include "Apart.h"
#include "Folds.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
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
        : m_body(body),
          m_tolerance(tolerance),
          m_edgeHulls(body.edges.size()),
          m_faceHulls(body.faces.size()) {}

    std::string found() {
        for (std::size_t f = 0; f < m_body.faces.size(); ++f) {
            stopIfCancelled();
            const FaceDomain& face = m_body.faces[f];
            const std::set<const topo::Vertex*> corners = cornersOf(face);
            const math::BoundingBox near = grown(face.bounds, m_tolerance.linear);
            for (const std::size_t e : m_body.edgeIndex.query(near)) {
                const EdgeDomain& edge = m_body.edges[e];
                if (isBeside(*edge.edge, *face.face) || isClear(e, f, corners) ||
                    !comesThrough(edge, face, corners)) {
                    continue;
                }
                return nameOf(*edge.edge->halfEdge->face) + " and " + nameOf(*face.face);
            }
            for (const std::size_t g : m_body.index.query(near)) {
                if (g > f && !areClear(f, g, corners) && crossRound(face, m_body.faces[g])) {
                    return nameOf(*face.face) + " and " + nameOf(*m_body.faces[g].face);
                }
            }
        }
        return {};
    }

private:
    const Operand& m_body;
    const math::ModelTolerance& m_tolerance;
    std::vector<std::optional<std::vector<math::Vec3>>> m_edgeHulls, m_faceHulls;

    const std::vector<math::Vec3>& hullOfEdge(std::size_t e) {
        auto& hull = m_edgeHulls[e];
        if (!hull) hull = hullOf(m_body.edges[e]);
        return *hull;
    }

    const std::vector<math::Vec3>& hullOfFace(std::size_t f) {
        auto& hull = m_faceHulls[f];
        if (!hull) hull = hullOf(m_body.faces[f], m_body);
        return *hull;
    }

    /// Which side of the plane through @p at across the unit @p normal the points of @p hull are
    /// all on, but for those within the reach of one of @p shared: the least and the most that they
    /// are off it. Nothing where there are none, or they are on both sides, or all in the plane.
    std::optional<geo::Interval> oneSideOf(const math::Vec3& at, const math::Vec3& normal,
                                           const std::vector<math::Vec3>& hull,
                                           const std::vector<math::Vec3>& shared) const {
        std::optional<geo::Interval> off;
        for (const math::Vec3& p : hull) {
            if (std::any_of(shared.begin(), shared.end(), [&](const math::Vec3& corner) {
                    return corner.distanceTo(p) <= m_tolerance.linear;
                })) {
                continue;
            }
            const double by = (p - at).dot(normal);
            if (!off) off = {by, by};
            off->min = std::min(off->min, by);
            off->max = std::max(off->max, by);
        }
        const double near = kLevel * m_tolerance.linear;
        if (!off || (off->min < -near) == (off->max > near)) return std::nullopt;
        return off;
    }
    /// How far off a plane a point may be that is on it, of the tolerance.
    static constexpr double kLevel = 0.01;

    /// The same of the plane that @p face is on, where it is flat.
    std::optional<geo::Interval> oneSideOf(const FaceDomain& face,
                                           const std::vector<math::Vec3>& hull,
                                           const std::vector<math::Vec3>& shared) const {
        const auto* plane = dynamic_cast<const geo::Plane*>(face.face->exactSurface.get());
        if (plane == nullptr) return std::nullopt;
        return oneSideOf(plane->frame().origin, plane->frame().z, hull, shared);
    }

    /// Whether @p a and @p b, whose hulls these are, meet nowhere but at the one edge that is
    /// between them, or only in the plane that it bends in, which they are on either side of.
    bool meetAtTheirEdge(const FaceDomain& a, const FaceDomain& b,
                         const std::vector<math::Vec3>& hullA,
                         const std::vector<math::Vec3>& hullB) const {
        const topo::Edge* between = nullptr;
        for (const auto& ring : a.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face != b.face) continue;
                if (between != nullptr) return false;
                between = h->edge;
            }
        }
        if (between == nullptr) return false;
        if (const auto* bend = dynamic_cast<const geo::CircleCurve*>(between->exactCurve.get())) {
            const geo::Frame& frame = bend->frame();
            const auto one = oneSideOf(frame.origin, frame.z, hullA, {});
            const auto other = oneSideOf(frame.origin, frame.z, hullB, {});
            if (one && other && (one->max > -one->min) != (other->max > -other->min)) return true;
        }
        return meetOnlyAt(*between, a, b, 4.0 * m_tolerance.linear);
    }

    /// How near to one of @p edge's corners a place is at it.
    double reachAt(const topo::Edge& edge) const {
        double most = edge.tolerance;
        for (const topo::HalfEdge* h : {edge.halfEdge, edge.halfEdge->twin}) {
            most = std::max(most, h->origin->tolerance);
        }
        return 4.0 * reachOf(m_tolerance, most);
    }

    /// Whether the edge @p e plainly has nothing of the face @p f but what of its two ends are
    /// among that one's @p corners.
    bool isClear(std::size_t e, std::size_t f, const std::set<const topo::Vertex*>& corners) {
        const EdgeDomain& edge = m_body.edges[e];
        std::vector<math::Vec3> shared;
        if (corners.count(edge.atLo) != 0) shared.push_back(edge.atLo->point);
        if (edge.atHi != edge.atLo && corners.count(edge.atHi) != 0) {
            shared.push_back(edge.atHi->point);
        }
        const double margin = reachAt(*edge.edge);
        const auto off = oneSideOf(m_body.faces[f], hullOfEdge(e), shared);
        if (off && (off->min > margin || off->max < -margin)) return true;
        return isPlaneBetween(hullOfEdge(e), hullOfFace(f), shared, margin) ||
               areInPartsApart(edge, m_body.faces[f], shared, margin);
    }

    /// Whether the faces @p f, whose corners are @p corners, and @p g plainly do not cross within
    /// both.
    bool areClear(std::size_t f, std::size_t g, const std::set<const topo::Vertex*>& corners) {
        const FaceDomain &a = m_body.faces[f], &b = m_body.faces[g];
        // What is all on one side of a plane meets it, if at all, along its own border.
        const std::vector<math::Vec3>&hullA = hullOfFace(f), &hullB = hullOfFace(g);
        if (oneSideOf(a, hullB, {}) || oneSideOf(b, hullA, {})) return true;
        std::vector<math::Vec3> shared;
        for (const topo::Vertex* v : cornersOf(b)) {
            if (corners.count(v) != 0) shared.push_back(v->point);
        }
        const double margin = 4.0 * m_tolerance.linear;
        if (isPlaneBetween(hullA, hullB, shared, margin)) return true;
        for (const auto& ring : a.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face == b.face) return meetAtTheirEdge(a, b, hullA, hullB);
            }
        }
        return areInPartsApart(a, b, shared, margin);
    }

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
