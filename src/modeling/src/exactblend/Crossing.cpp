#include "Crossing.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../exactboolean/Apart.h"
#include "../exactboolean/Probe.h"
#include "../exactboolean/Work.h"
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
          m_faceHulls(body.faces.size()),
          m_edgeParts(body.edges.size()),
          m_faceParts(body.faces.size()),
          m_edgePlanes(body.edges.size()) {
        for (std::size_t f = 0; f < body.faces.size(); ++f) m_placeOf[body.faces[f].face] = f;
    }

    std::string found() {
        for (std::size_t f = 0; f < m_body.faces.size(); ++f) {
            stopIfCancelled();
            const FaceDomain& face = m_body.faces[f];
            const std::set<const topo::Vertex*> corners = cornersOf(face);
            const math::BoundingBox near = grown(face.bounds, m_tolerance.linear);
            for (const std::size_t e : m_body.edgeIndex.query(near)) {
                const EdgeDomain& edge = m_body.edges[e];
                if (isBeside(*edge.edge, *face.face) || isClear(e, f, corners) ||
                    isKeptOff(*edge.edge, f) || !comesThrough(edge, face, corners)) {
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
    std::vector<std::optional<InParts>> m_edgeParts, m_faceParts;
    /// The plane that an edge bends in, by a place on it and its unit normal.
    struct Level {
        math::Vec3 at, normal;
    };
    /// Nothing where it was not asked for yet; nothing in that where the edge is straight or in no
    /// plane.
    std::vector<std::optional<std::optional<Level>>> m_edgePlanes;
    /// What meetOnlyAtEdges() and meetOnlyInDome() have found, by the two faces; and which each
    /// face is.
    std::map<std::pair<std::size_t, std::size_t>, bool> m_atEdges, m_inDome;
    std::unordered_map<const topo::Face*, std::size_t> m_placeOf;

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

    const InParts& partsOfEdge(std::size_t e) {
        auto& parts = m_edgeParts[e];
        if (!parts) parts.emplace(m_body.edges[e]);
        return *parts;
    }

    const InParts& partsOfFace(std::size_t f) {
        auto& parts = m_faceParts[f];
        if (!parts) parts.emplace(m_body.faces[f]);
        return *parts;
    }

    bool isFlat(std::size_t f) const {
        return m_body.faces[f].face->exactSurface->kind() == geo::SurfaceKind::Plane;
    }

    const std::optional<Level>& planeOfEdge(std::size_t e) {
        auto& plane = m_edgePlanes[e];
        if (plane) return *plane;
        plane.emplace();
        const std::vector<math::Vec3>& hull = hullOfEdge(e);
        if (hull.size() < 3) return *plane;
        const auto farthest = [&](const auto& off) {
            return *std::max_element(hull.begin(), hull.end(),
                                     [&](const auto& p, const auto& q) { return off(p) < off(q); });
        };
        const math::Vec3 at = hull.front();
        const math::Vec3 to = farthest([&](const math::Vec3& p) { return p.distanceTo(at); }) - at;
        const auto across = [&](const math::Vec3& p) { return to.cross(p - at); };
        const math::Vec3 normal =
            across(farthest([&](const math::Vec3& p) { return across(p).length(); }));
        // As good as straight, it would tell nothing of which way it bends.
        if (!(normal.length() > 1e-3 * to.dot(to))) return *plane;
        const Level level{at, normal / normal.length()};
        if (std::all_of(hull.begin(), hull.end(), [&](const math::Vec3& p) {
                return std::abs((p - at).dot(level.normal)) <= kLevel * m_tolerance.linear;
            })) {
            *plane = level;
        }
        return *plane;
    }

    /// Whether the plane that the edge @p e bends in has all of one hull on one side of it, some of
    /// it more than @p margin off, and all of the other on the other, all of it so far off but for
    /// what is at a place of @p shared.
    bool isBetween(std::size_t e, const std::vector<math::Vec3>& one,
                   const std::vector<math::Vec3>& other, const std::vector<math::Vec3>& shared,
                   double margin) {
        const std::optional<Level>& plane = planeOfEdge(e);
        if (!plane) return false;
        const auto offOne = oneSideOf(plane->at, plane->normal, one, {});
        const auto offOther = oneSideOf(plane->at, plane->normal, other, shared);
        if (!offOne || !offOther) return false;
        const double near = kLevel * m_tolerance.linear;
        return (offOne->min >= -near && offOther->max < -margin) ||
               (offOne->max <= near && offOther->min > margin);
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
                         const std::vector<math::Vec3>& hullB) {
        const topo::Edge* between = nullptr;
        for (const auto& ring : a.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face != b.face) continue;
                if (between != nullptr) return false;
                between = h->edge;
            }
        }
        if (between == nullptr) return false;
        for (const int e : m_body.edgesOf[static_cast<std::size_t>(&a - m_body.faces.data())]) {
            if (m_body.edges[static_cast<std::size_t>(e)].edge != between) continue;
            const std::optional<Level>& plane = planeOfEdge(static_cast<std::size_t>(e));
            if (!plane) break;
            const auto one = oneSideOf(plane->at, plane->normal, hullA, {});
            const auto other = oneSideOf(plane->at, plane->normal, hullB, {});
            if (one && other && (one->max > -one->min) != (other->max > -other->min)) return true;
        }
        return false;
    }

    /// Whether the faces @p f and @p g are found to meet nowhere but at the edges between them.
    bool meetOnlyAtEdges(std::size_t f, std::size_t g) {
        const auto [known, isNew] = m_atEdges.try_emplace(std::minmax(f, g), false);
        if (!isNew) return known->second;
        known->second = meetOnlyAt(edgesBetween(f, g), m_body.faces[f], m_body.faces[g],
                                   4.0 * m_tolerance.linear);
        return known->second;
    }

    /// Whether they are faces of one dome, and found to meet nowhere but at those and its tip.
    bool meetOnlyInDome(std::size_t f, std::size_t g) {
        const auto [known, isNew] = m_inDome.try_emplace(std::minmax(f, g), false);
        if (!isNew) return known->second;
        known->second = meetOnlyAtTip(edgesBetween(f, g), m_body.faces[f], m_body.faces[g],
                                      4.0 * m_tolerance.linear);
        return known->second;
    }

    std::vector<const topo::Edge*> edgesBetween(std::size_t f, std::size_t g) const {
        std::vector<const topo::Edge*> between;
        for (const auto& ring : m_body.faces[f].rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face == m_body.faces[g].face) between.push_back(h->edge);
            }
        }
        return between;
    }

    /// Whether @p edge can only come to the face @p f where the border of one of its own does, as
    /// that meets it at its edges alone.
    bool isKeptOff(const topo::Edge& edge, std::size_t f) {
        for (const topo::HalfEdge* h : {edge.halfEdge, edge.halfEdge->twin}) {
            const auto own = m_placeOf.find(h->face);
            if (own != m_placeOf.end() &&
                (meetOnlyInDome(own->second, f) || meetOnlyAtEdges(own->second, f))) {
                return true;
            }
        }
        return false;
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
        if (isPlaneBetween(hullOfEdge(e), hullOfFace(f), shared, margin)) return true;
        // Where it comes to the middle of an edge that goes on both ways from there, only the plane
        // that one bends in can be between them.
        for (const int g : m_body.edgesOf[f]) {
            const auto side = static_cast<std::size_t>(g);
            const EdgeDomain& beside = m_body.edges[side];
            const bool isAtCorner = beside.atLo == edge.atLo || beside.atLo == edge.atHi ||
                                    beside.atHi == edge.atLo || beside.atHi == edge.atHi;
            if (isAtCorner && isBetween(side, hullOfFace(f), hullOfEdge(e), shared, margin)) {
                return true;
            }
        }
        return !isFlat(f) && areInPartsApart(partsOfEdge(e), partsOfFace(f), shared, margin);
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
        if (isPlaneBetween(hullA, hullB, shared, margin) || meetOnlyInDome(f, g)) return true;
        for (const auto& ring : a.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face == b.face) {
                    return meetAtTheirEdge(a, b, hullA, hullB) || meetOnlyAtEdges(f, g);
                }
            }
        }
        return !isFlat(f) && !isFlat(g) &&
               areInPartsApart(partsOfFace(f), partsOfFace(g), shared, margin);
    }

    /// Whether @p edge comes to @p face elsewhere than at one of its @p corners.
    bool comesThrough(const EdgeDomain& edge, const FaceDomain& face,
                      const std::set<const topo::Vertex*>& corners) const {
        const auto met = geo::intersect::intersect(*edge.edge->exactCurve, {edge.lo, edge.hi},
                                                   face.face->exactSurface, face.box, m_tolerance);
        const auto isShared = [&](double t) {
            const math::Vec3 p = edge.edge->exactCurve->evaluate(t);
            const std::array<std::pair<const topo::Vertex*, double>, 2> ends = {
                {{edge.atLo, edge.lo}, {edge.atHi, edge.hi}}};
            return std::any_of(ends.begin(), ends.end(), [&](const auto& end) {
                const auto [v, from] = end;
                const bool isThere =
                    v->point.distanceTo(p) <= 4.0 * reachOf(m_tolerance, v->tolerance);
                if (isThere && corners.count(v) != 0) return true;
                return runsBeside(*edge.edge->exactCurve, from, t, face) &&
                       comesFrom(*v, face, corners, 0);
            });
        };
        const auto isIn = [&](const math::Vec2& uv, double t) {
            return pointInFace(face, uv, m_tolerance.linear) != Where::Outside && !isShared(t);
        };
        return std::any_of(met.points.begin(), met.points.end(),
                           [&](const auto& point) { return isIn(point.uv, point.t); }) ||
               std::any_of(met.overlaps.begin(), met.overlaps.end(), [&](const auto& along) {
                   const double s = 0.5 * (along.pcurve.start + along.pcurve.end);
                   return isIn(along.pcurve.curve->evaluate(s), 0.5 * (along.t0 + along.t1));
               });
    }

    /// Whether @p v is one of the @p corners of @p face, or is come to from one along edges that
    /// run beside it. A corner of faces that go over into one another may be several, and what is
    /// between those is as near to all of them as they are to one another.
    bool comesFrom(const topo::Vertex& v, const FaceDomain& face,
                   const std::set<const topo::Vertex*>& corners, int depth) const {
        constexpr int kMostBetween = 3;
        if (corners.count(&v) != 0) return true;
        if (depth == kMostBetween || v.halfEdge == nullptr) return false;
        const topo::HalfEdge* h = v.halfEdge;
        do {
            const topo::Edge& next = *h->edge;
            if (runsBeside(*next.exactCurve, next.curveStart, next.curveEnd, face) &&
                comesFrom(*h->twin->origin, face, corners, depth + 1)) {
                return true;
            }
            h = h->twin->next;
        } while (h != v.halfEdge);
        return false;
    }

    /// Whether @p curve is as near to the surface of @p face as at a corner all the way from @p
    /// from to @p to: one that goes on smoothly past a corner of the face leaves it no sooner.
    bool runsBeside(const geo::Curve3& curve, double from, double to,
                    const FaceDomain& face) const {
        const geo::Surface& surface = *face.face->exactSurface;
        constexpr int kPlaces = 8;
        for (int i = 0; i <= kPlaces; ++i) {
            const math::Vec3 p = curve.evaluate(from + (to - from) * i / kPlaces);
            const math::Vec2 uv = surface.invert(p);
            if (!(surface.evaluate(uv.x, uv.y).distanceTo(p) <= 4.0 * m_tolerance.linear)) {
                return false;
            }
        }
        return true;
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
