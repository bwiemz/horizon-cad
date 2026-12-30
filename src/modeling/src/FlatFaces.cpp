#include "horizon/modeling/FlatFaces.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "horizon/geometry/Triangulate2D.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/HoleCallout.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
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

/// A face that is not flat, cut into triangles between its corners.
class Divider {
public:
    explicit Divider(topo::Solid& solid) : solid_(solid) {
        for (const topo::Edge& edge : solid.edges()) names_.insert(edge.topoId.tag());
    }

    /// Divides @p face, whose loops @p plane shows, with what holes it has. The triangles, @p face
    /// the first of them; none, and why in @p problem, where its loops cross as the plane shows
    /// them, and it is as it was.
    std::vector<topo::Face*> divide(topo::Face& face, const geo::Frame& plane,
                                    std::string& problem) {
        const std::vector<std::array<std::size_t, 3>> triangles = trianglesOf(face, plane, problem);
        if (triangles.empty()) return {};
        const std::string whole = face.topoId.tag();
        const std::string logical = logicalFace(whole);
        const std::string part = logical == whole ? "/facet:" : "/piece:";
        std::unordered_map<std::uint64_t, topo::HalfEdge*> along;
        const auto key = [](const topo::Vertex* from, const topo::Vertex* to) {
            return (static_cast<std::uint64_t>(from->id) << 32U) | to->id;
        };
        for (topo::HalfEdge* he : corners_) along[key(he->origin, he->next->origin)] = he;
        const auto between = [&](topo::Vertex* from, topo::Vertex* to) {
            const auto found = along.find(key(from, to));
            if (found != along.end()) return found->second;
            topo::Edge* edge = solid_.allocEdge();
            topo::HalfEdge* on = solid_.allocHalfEdge();
            topo::HalfEdge* back = solid_.allocHalfEdge();
            on->origin = from;
            back->origin = to;
            on->twin = back;
            back->twin = on;
            on->edge = back->edge = edge;
            edge->halfEdge = on;
            edge->topoId = topo::TopologyID::fromTag(freshSeam(logical));
            along[key(from, to)] = on;
            along[key(to, from)] = back;
            return on;
        };
        std::vector<topo::Face*> made;
        made.reserve(triangles.size());
        face.innerLoops.clear();
        for (const std::array<std::size_t, 3>& triangle : triangles) {
            topo::Face* one = &face;
            if (!made.empty()) {
                one = solid_.allocFace();
                one->outerLoop = solid_.allocWire();
                one->alsoNamed = face.alsoNamed;
                one->surface = face.surface;
                one->analyticSurface = face.analyticSurface;
                one->shell = face.shell;
                if (one->shell != nullptr) one->shell->faces.push_back(one);
            }
            one->topoId = topo::TopologyID::fromTag(whole + part + std::to_string(made.size()));
            std::array<topo::HalfEdge*, 3> ring{};
            for (std::size_t k = 0; k < 3; ++k) {
                ring[k] =
                    between(corners_[triangle[k]]->origin, corners_[triangle[(k + 1) % 3]]->origin);
            }
            one->outerLoop->halfEdge = ring[0];
            for (std::size_t k = 0; k < 3; ++k) {
                ring[k]->next = ring[(k + 1) % 3];
                ring[k]->prev = ring[(k + 2) % 3];
                ring[k]->face = one;
            }
            made.push_back(one);
        }
        return made;
    }

private:
    /// The triangles between the corners of @p face, by their places in corners_, which are set
    /// here: each from its first corner, in the order of those.
    std::vector<std::array<std::size_t, 3>> trianglesOf(const topo::Face& face,
                                                        const geo::Frame& plane,
                                                        std::string& problem) {
        corners_ = ringOf(face.outerLoop);
        const auto shown = [&plane](const std::vector<topo::HalfEdge*>& ring) {
            std::vector<Vec2> at;
            at.reserve(ring.size());
            for (const topo::HalfEdge* he : ring) {
                const Vec3 off = he->origin->point - plane.origin;
                at.emplace_back(off.dot(plane.x), off.dot(plane.y));
            }
            return at;
        };
        const std::vector<Vec2> outer = shown(corners_);
        if (corners_.size() == 4 && face.innerLoops.empty()) {
            const int from = shorterAcross(outer);
            if (from == 0) return {{0, 1, 2}, {0, 2, 3}};
            if (from == 1) return {{0, 1, 3}, {1, 2, 3}};
        }
        std::vector<std::vector<Vec2>> holes;
        for (const topo::Wire* wire : face.innerLoops) {
            const std::vector<topo::HalfEdge*> ring = ringOf(wire);
            holes.push_back(shown(ring));
            corners_.insert(corners_.end(), ring.begin(), ring.end());
        }
        const geo::Triangulation2D cut = geo::triangulateRegion(outer, holes);
        problem = cut.problem;
        for (std::size_t k = 0; k < corners_.size() && problem.empty(); ++k) {
            if (corners_[cut.boundaryVertex[k]]->origin != corners_[k]->origin) {
                problem = "two of its corners are at one place";
            }
        }
        if (!problem.empty()) return {};
        std::vector<std::array<std::size_t, 3>> triangles;
        triangles.reserve(cut.triangles.size());
        for (const auto& triangle : cut.triangles) {
            const auto first = static_cast<std::size_t>(
                std::min_element(triangle.begin(), triangle.end()) - triangle.begin());
            triangles.push_back(
                {triangle[first], triangle[(first + 1) % 3], triangle[(first + 2) % 3]});
        }
        std::sort(triangles.begin(), triangles.end());
        if (triangles.empty()) problem = "it has no width";
        return triangles;
    }

    /// Which of the two lines across a face of four corners is inside it, and the shorter where
    /// both are: the one from its first corner (0), or from its second (1); -1 for neither. Two of
    /// one length, as across a square, are told by that alone and not by how they were rounded.
    static int shorterAcross(const std::vector<Vec2>& at) {
        const auto turn = [&at](std::size_t a, std::size_t b, std::size_t c) {
            return (at[b].x - at[a].x) * (at[c].y - at[a].y) -
                   (at[b].y - at[a].y) * (at[c].x - at[a].x);
        };
        const double first = (at[2] - at[0]).length();
        const double second = (at[3] - at[1]).length();
        const double least = 1e-9 * std::max(first, second) * std::max(first, second);
        const bool isFirst = turn(0, 1, 2) > least && turn(0, 2, 3) > least;
        const bool isSecond = turn(0, 1, 3) > least && turn(1, 2, 3) > least;
        if (isFirst && isSecond) return first <= second * (1.0 + 1e-9) ? 0 : 1;
        if (isFirst) return 0;
        return isSecond ? 1 : -1;
    }

    std::string freshSeam(const std::string& face) {
        int& next = next_[face];
        std::string name = face + "/seam:" + std::to_string(next++);
        while (!names_.insert(name).second) name = face + "/seam:" + std::to_string(next++);
        return name;
    }

    topo::Solid& solid_;
    std::vector<topo::HalfEdge*> corners_;  ///< those of the face that is divided, loop by loop
    std::unordered_set<std::string> names_;
    std::unordered_map<std::string, int> next_;
};

void makePlane(topo::Face& face, const geo::Frame& frame) {
    face.exactSurface = std::make_shared<geo::Plane>(frame);
    face.reversed = false;
    face.surface = nullptr;  // its plane is all it lies on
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
        std::string why;
        const std::vector<topo::Face*> parts = divider.divide(*face, plane, why);
        if (parts.empty()) {
            problem = name() + "it is not flat, and cannot be divided: " + why;
            return nullptr;
        }
        for (topo::Face* part : parts) makePlane(*part, planeOf(ringOf(part->outerLoop), *part));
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
        edge.curve = nullptr;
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

void keepRounds(topo::Solid& made, const std::vector<const topo::Solid*>& from) {
    std::unordered_map<std::string, std::shared_ptr<geo::NurbsSurface>> surfaces;
    std::unordered_map<std::string, std::shared_ptr<geo::NurbsCurve>> curves;
    for (const topo::Solid* solid : from) {
        for (const topo::Face& face : solid->faces()) {
            if (face.alive && face.analyticSurface != nullptr) {
                surfaces.emplace(face.topoId.tag(), face.analyticSurface);
            }
        }
        for (const topo::Edge& edge : solid->edges()) {
            if (edge.alive && edge.analyticCurve != nullptr) {
                curves.emplace(edge.topoId.tag(), edge.analyticCurve);
            }
        }
    }
    const auto keep = [](const auto& known, const topo::TopologyID& id, auto& stands) {
        if (known.empty() || !id.isValid()) return;
        auto found = known.find(id.tag());
        if (found == known.end()) found = known.find(withoutPiece(id.tag()));
        if (found != known.end()) stands = found->second;
    };
    if (surfaces.empty() && curves.empty()) return;
    for (topo::Face& face : made.faces()) {
        if (face.alive && face.exactSurface != nullptr &&
            face.exactSurface->kind() == geo::SurfaceKind::Plane) {
            keep(surfaces, face.topoId, face.analyticSurface);
        }
    }
    for (topo::Edge& edge : made.edges()) {
        if (edge.alive && edge.exactCurve != nullptr &&
            edge.exactCurve->kind() == geo::CurveKind::Line) {
            keep(curves, edge.topoId, edge.analyticCurve);
        }
    }
}

namespace {

/// How far off its face's surface, of a solid's size, an edge may lie and its solid still come in
/// in flat faces: ten times what an exact one may (topo::ToleranceGrowth), and four times as far as
/// the flats of a round solid stand off it. Past it the file's faces and its edges describe two
/// things.
constexpr double kOffInFlatFaces = 1e-2;

}  // namespace

FlatForm flatForm(const topo::Solid& read, const std::function<void(topo::Solid&)>& nameEdges) {
    FlatForm made;
    try {
        const FacetedSolid facets = facetCurved(read, math::kTwoPi / 32.0, kOffInFlatFaces);
        made.outlined = facets.outlined.size();
        if (facets.solid == nullptr) {
            made.problem = facets.error;
            return made;
        }
        made.turned = topo::signedVolume(*facets.solid) < 0.0;
        nameEdges(*facets.solid);
        std::unique_ptr<topo::Solid> flat = flatFaced(*facets.solid, &made.problem);
        if (flat == nullptr) return made;
        const auto issues = checkExact(*flat, topo::exactTolerance(*flat));
        if (!issues.empty()) {
            const topo::ExactIssue& first = issues.front();
            made.problem =
                (first.face != nullptr ? "face " + first.face->topoId.tag() + ": " : "") +
                first.detail;
            return made;
        }
        made.solid = std::move(flat);
    } catch (const std::exception& e) {
        made.problem = e.what();
    }
    return made;
}

}  // namespace hz::model::exact
