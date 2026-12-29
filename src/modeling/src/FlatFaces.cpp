#include "horizon/modeling/FlatFaces.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/EulerOps.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

std::vector<topo::HalfEdge*> ringOf(const topo::Wire* wire) {
    std::vector<topo::HalfEdge*> ring;
    if (wire == nullptr || wire->halfEdge == nullptr) return ring;
    for (topo::HalfEdge* he = wire->halfEdge;;) {
        ring.push_back(he);
        he = he->next;
        if (he == nullptr || he == wire->halfEdge) break;
    }
    return ring;
}

/// A direction square to @p v, which has a length.
Vec3 squareTo(const Vec3& v) {
    const Vec3 reference = std::abs(v.x) < 0.9 * v.length() ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
    return v.cross(reference).normalized();
}

/// The plane through the corners of @p face: its middle, and the way its loop goes round. A face
/// with no width has one of those along its length.
geo::Frame planeOf(const std::vector<topo::HalfEdge*>& ring, const topo::Face& face) {
    geo::Frame frame;
    Vec3 middle(0, 0, 0);
    for (const topo::HalfEdge* he : ring) middle = middle + he->origin->point;
    middle = middle / static_cast<double>(ring.size());
    Vec3 longest(0, 0, 0);
    for (const topo::HalfEdge* he : ring) {
        const Vec3 way = he->next->origin->point - he->origin->point;
        if (way.length() > longest.length()) longest = way;
    }
    const double length = longest.length();
    longest = length > 0.0 ? longest / length : Vec3(1, 0, 0);
    Vec3 normal = topo::loopNormal(&face);
    if (!(normal.length() > 0.5)) normal = squareTo(longest);
    frame.origin = middle;
    frame.z = normal;
    frame.x = longest - normal * longest.dot(normal);
    frame.x = frame.x.length() > 1e-3 ? frame.x / frame.x.length() : squareTo(normal);
    frame.y = frame.z.cross(frame.x);
    return frame;
}

double farthestFrom(const geo::Frame& plane, const std::vector<topo::HalfEdge*>& ring) {
    double far = 0.0;
    for (const topo::HalfEdge* he : ring) {
        far = std::max(far, std::abs((he->origin->point - plane.origin).dot(plane.z)));
    }
    return far;
}

/// Twice the area of a triangle, positive where it turns to the left.
double turn(const Vec2& a, const Vec2& b, const Vec2& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

/// A facet that is not flat, cut into triangles one corner at a time.
class Divider {
public:
    explicit Divider(topo::Solid& solid) : solid_(solid) {
        for (const topo::Edge& edge : solid.edges()) names_.insert(edge.topoId.tag());
    }

    /// Divides @p face, whose corners @p plane shows in order; the triangles, @p face the last.
    std::vector<topo::Face*> divide(topo::Face& face, const geo::Frame& plane) {
        const std::string whole = face.topoId.tag();
        const std::string logical = logicalFace(whole);
        std::vector<topo::Face*> made;
        std::vector<topo::HalfEdge*> ring = ringOf(face.outerLoop);
        while (ring.size() > 3) {
            const std::size_t at = earOf(ring, plane);
            const std::size_t count = ring.size();
            // The new face has what is from the first to the second: the triangle.
            const topo::MEFResult cut = topo::euler::makeEdgeFace(
                solid_, ring[(at + count - 1) % count], ring[(at + 1) % count]);
            cut.edge->topoId = topo::TopologyID::fromTag(freshSeam(logical));
            made.push_back(cut.newFace);
            ring = ringOf(face.outerLoop);
        }
        made.push_back(&face);
        const std::string part = logical == whole ? "/facet:" : "/piece:";
        for (std::size_t k = 0; k < made.size(); ++k) {
            made[k]->topoId = topo::TopologyID::fromTag(whole + part + std::to_string(k));
        }
        return made;
    }

private:
    /// A corner that turns to the left with no other in its triangle: the widest there is.
    static std::size_t earOf(const std::vector<topo::HalfEdge*>& ring, const geo::Frame& plane) {
        std::vector<Vec2> at;
        at.reserve(ring.size());
        for (const topo::HalfEdge* he : ring) {
            const Vec3 off = he->origin->point - plane.origin;
            at.emplace_back(off.dot(plane.x), off.dot(plane.y));
        }
        const std::size_t count = ring.size();
        std::size_t best = 0;
        double widest = -1.0;
        for (std::size_t i = 0; i < count; ++i) {
            const Vec2& a = at[(i + count - 1) % count];
            const Vec2& b = at[i];
            const Vec2& c = at[(i + 1) % count];
            const double area = turn(a, b, c);
            const double around = std::max({(b - a).length(), (c - b).length(), (a - c).length()});
            const double width = around > 0.0 ? area / (around * around) : 0.0;
            if (!(width > widest)) continue;
            bool isClear = true;
            for (std::size_t k = 0; isClear && k < count; ++k) {
                if (k == i || k == (i + 1) % count || k == (i + count - 1) % count) continue;
                isClear = !(turn(a, b, at[k]) > 0.0 && turn(b, c, at[k]) > 0.0 &&
                            turn(c, a, at[k]) > 0.0);
            }
            if (!isClear) continue;
            best = i;
            widest = width;
        }
        return best;
    }

    std::string freshSeam(const std::string& face) {
        int& next = next_[face];
        std::string name = face + "/seam:" + std::to_string(next++);
        while (!names_.insert(name).second) name = face + "/seam:" + std::to_string(next++);
        return name;
    }

    topo::Solid& solid_;
    std::unordered_set<std::string> names_;
    std::unordered_map<std::string, int> next_;
};

void makePlane(topo::Face& face, const geo::Frame& frame) {
    face.exactSurface = std::make_shared<geo::Plane>(frame);
    face.reversed = false;
    std::vector<const topo::Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    for (const topo::Wire* wire : wires) {
        for (topo::HalfEdge* he : ringOf(wire)) {
            he->pcurve =
                std::make_shared<geo::Line2D>(face.exactSurface->invert(he->origin->point),
                                              face.exactSurface->invert(he->next->origin->point));
            he->pcurveStart = 0.0;
            he->pcurveEnd = 1.0;
        }
    }
}

std::unique_ptr<topo::Solid> flattenedCopy(const topo::Solid& facets, std::string& problem) {
    // Facing out, whichever way its loops go round.
    auto copy = std::make_unique<topo::Solid>();
    Pattern::append(*copy, facets, math::Mat4::identity());
    math::BoundingBox box;
    for (const topo::Vertex& vertex : copy->vertices()) {
        if (vertex.alive) box.expand(vertex.point);
    }
    const double linear =
        math::ModelTolerance::forExtent(box.isValid() ? box.diagonal() : 1.0).linear;
    std::vector<topo::Face*> faces;
    for (topo::Face& face : copy->faces()) {
        if (face.alive) faces.push_back(&face);
    }
    Divider divider(*copy);
    for (topo::Face* face : faces) {
        const std::vector<topo::HalfEdge*> ring = ringOf(face->outerLoop);
        const auto name = [&] { return "face " + logicalFace(face->topoId.tag()) + ": "; };
        if (ring.size() < 2) {
            problem = name() + "it has no corners";
            return nullptr;
        }
        const geo::Frame plane = planeOf(ring, *face);
        double off = farthestFrom(plane, ring);
        for (const topo::Wire* hole : face->innerLoops) {
            off = std::max(off, farthestFrom(plane, ringOf(hole)));
        }
        if (off <= linear) {
            makePlane(*face, plane);
            continue;
        }
        if (!face->innerLoops.empty()) {
            problem = name() + "it is not flat, and has a hole in it";
            return nullptr;
        }
        for (topo::Face* part : divider.divide(*face, plane)) {
            makePlane(*part, planeOf(ringOf(part->outerLoop), *part));
        }
    }
    for (topo::Edge& edge : copy->edges()) {
        if (!edge.alive || edge.halfEdge == nullptr || edge.halfEdge->twin == nullptr) continue;
        const Vec3 from = edge.halfEdge->origin->point;
        const Vec3 way = edge.halfEdge->twin->origin->point - from;
        const double length = way.length();
        if (!(length > 0.0)) {
            problem = "an edge of it has no length";
            return nullptr;
        }
        edge.exactCurve = std::make_shared<geo::LineCurve>(from, way);
        edge.curveStart = 0.0;
        edge.curveEnd = length;
        edge.tolerance = 0.0;
    }
    return copy;
}

}  // namespace

bool hasExactForm(const topo::Solid& solid) {
    return std::all_of(solid.faces().begin(), solid.faces().end(),
                       [](const topo::Face& f) { return !f.alive || f.exactSurface != nullptr; }) &&
           std::all_of(solid.edges().begin(), solid.edges().end(),
                       [](const topo::Edge& e) { return !e.alive || e.exactCurve != nullptr; });
}

std::unique_ptr<topo::Solid> flatFaced(const topo::Solid& facets, std::string* problem) {
    std::string why;
    std::unique_ptr<topo::Solid> flat;
    try {
        flat = flattenedCopy(facets, why);
    } catch (const std::exception& e) {
        why = e.what();
    }
    if (problem != nullptr) *problem = flat ? std::string() : why;
    return flat;
}

}  // namespace hz::model::exact
