#include "horizon/modeling/FlatFaces.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "horizon/geometry/Triangulate2D.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/HoleCallout.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/GeometryValidator.h"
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
        std::vector<Vec2> at = outer;
        for (const std::vector<Vec2>& hole : holes) at.insert(at.end(), hole.begin(), hole.end());
        std::vector<double> off;
        off.reserve(corners_.size());
        for (const topo::HalfEdge* he : corners_) {
            off.push_back((he->origin->point - plane.origin).dot(plane.z));
        }
        std::vector<std::array<std::size_t, 3>> triangles;
        triangles.reserve(cut.triangles.size());
        for (const auto& triangle : nearestToThePlane(cut.triangles, at, off)) {
            const auto first = static_cast<std::size_t>(
                std::min_element(triangle.begin(), triangle.end()) - triangle.begin());
            triangles.push_back(
                {triangle[first], triangle[(first + 1) % 3], triangle[(first + 2) % 3]});
        }
        std::sort(triangles.begin(), triangles.end());
        if (triangles.empty()) problem = "it has no width";
        return triangles;
    }

    /// @p triangles, which cover a region with corners @p at, turned about the lines between two of
    /// them until they enclose as little as they can with the plane that the corners are @p off: a
    /// corner that is off where the others are gets the least of the triangles, not half the face.
    static std::vector<std::array<std::size_t, 3>> nearestToThePlane(
        const std::vector<std::array<std::uint32_t, 3>>& triangles, const std::vector<Vec2>& at,
        const std::vector<double>& off) {
        const auto turn = [&at](std::size_t a, std::size_t b, std::size_t c) {
            return (at[b] - at[a]).cross(at[c] - at[a]);
        };
        const auto under = [&](std::size_t a, std::size_t b, std::size_t c) {
            return turn(a, b, c) * std::abs(off[a] + off[b] + off[c]);
        };
        std::vector<std::array<std::size_t, 3>> out;
        out.reserve(triangles.size());
        for (const auto& [a, b, c] : triangles) out.push_back({a, b, c});
        const auto key = [](std::size_t a, std::size_t b) {
            return (static_cast<std::uint64_t>(a) << 32U) | static_cast<std::uint64_t>(b);
        };
        std::unordered_map<std::uint64_t, std::size_t> on;  // the triangle left of a line
        double all = 0.0;
        for (std::size_t t = 0; t < out.size(); ++t) {
            for (std::size_t k = 0; k < 3; ++k) on[key(out[t][k], out[t][(k + 1) % 3])] = t;
            all += under(out[t][0], out[t][1], out[t][2]);
        }
        const double least = 1e-9 * all;
        // Each turn takes from what they enclose; a few times round is as good as settled.
        constexpr int kTimes = 16;
        for (int time = 0, turned = 1; time < kTimes && turned > 0; ++time) {
            turned = 0;
            for (std::size_t t = 0; t < out.size(); ++t) {
                for (std::size_t k = 0; k < 3; ++k) {
                    const std::size_t a = out[t][k], b = out[t][(k + 1) % 3];
                    const std::size_t c = out[t][(k + 2) % 3];
                    const auto beside = on.find(key(b, a));
                    if (beside == on.end() || on.at(key(a, b)) != t) continue;
                    const std::size_t s = beside->second;
                    std::size_t d = c;
                    for (const std::size_t corner : out[s]) {
                        if (corner != a && corner != b) d = corner;
                    }
                    // The other line across the two is inside them.
                    const double wide = 1e-9 * (at[b] - at[a]).dot(at[b] - at[a]);
                    if (d == c || turn(c, a, d) <= wide || turn(d, b, c) <= wide) continue;
                    if (under(c, a, d) + under(d, b, c) >=
                        under(a, b, c) + under(b, a, d) - least) {
                        continue;
                    }
                    on.erase(key(a, b));
                    on.erase(key(b, a));
                    out[t] = {c, a, d};
                    out[s] = {d, b, c};
                    for (const std::size_t one : {t, s}) {
                        for (std::size_t j = 0; j < 3; ++j) {
                            on[key(out[one][j], out[one][(j + 1) % 3])] = one;
                        }
                    }
                    ++turned;
                    break;
                }
            }
        }
        return out;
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
        if (BooleanCancellation::requested()) {
            problem = "cancelled";
            return nullptr;
        }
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

/// How far, of a solid's size, an edge may lie off its face's surface, or a corner off its edge's
/// curve, and the solid still come in in flat faces: ten times what an exact one may
/// (topo::ToleranceGrowth), and four times as far as the flats of a round solid stand off it. Past
/// it the file's faces, its edges and its corners describe two things.
constexpr double kOffInFlatFaces = 1e-2;

/// How finely round faces are cut, in steps a turn: as every import's, and more finely where walls
/// thinner than their flats stand off them go through one another.
constexpr std::array<int, 3> kStepsATurn{32, 64, 128};

std::string threeFigures(double x) {
    std::ostringstream out;
    out << std::setprecision(3) << x;
    return out.str();
}

/// What of @p read is farther from what it belongs to than kOffInFlatFaces lets it be: the ends of
/// an edge's curve from its corners, or an edge from the plane of a flat face. Empty where nothing
/// is. (Round faces are model::facetCurved's to hold to it.)
std::string whatIsFarOff(const topo::Solid& read) {
    constexpr int kAlong = 8;
    math::BoundingBox box;
    std::unordered_map<const topo::Edge*, std::vector<Vec3>> along;
    double ends = 0.0;
    for (const topo::Edge& edge : read.edges()) {
        if (!edge.alive || edge.halfEdge == nullptr || edge.halfEdge->twin == nullptr) continue;
        const Vec3& from = edge.halfEdge->origin->point;
        const Vec3& to = edge.halfEdge->twin->origin->point;
        std::vector<Vec3>& points = along[&edge];
        points = {from, to};
        if (edge.curve != nullptr) {
            const geo::NurbsCurve& curve = *edge.curve;
            const Vec3 first = curve.evaluate(curve.tMin());
            const Vec3 last = curve.evaluate(curve.tMax());
            const double asItRuns = std::max(first.distanceTo(from), last.distanceTo(to));
            const double turned = std::max(first.distanceTo(to), last.distanceTo(from));
            ends = std::max(ends, std::min(asItRuns, turned));
            points = {first, last};
            for (int k = 1; k < kAlong && curve.degree() > 1; ++k) {
                points.push_back(
                    curve.evaluate(curve.tMin() + (curve.tMax() - curve.tMin()) * k / kAlong));
            }
        }
        for (const Vec3& point : points) box.expand(point);
    }
    const double limit = box.isValid() ? kOffInFlatFaces * box.diagonal() : 0.0;
    const auto beyond = [limit] {
        return ", beyond the limit of " + threeFigures(limit) + " (a hundredth of its size)";
    };
    if (ends > limit)
        return "an edge of it ends " + threeFigures(ends) + " from its corner" + beyond();
    for (const topo::Face& face : read.faces()) {
        Vec3 origin(0, 0, 0);
        Vec3 normal(0, 0, 0);
        if (!face.alive || face.surface == nullptr ||
            !topo::GeometryValidator::facePlane(face, origin, normal)) {
            continue;
        }
        double off = 0.0;
        std::vector<const topo::Wire*> wires{face.outerLoop};
        wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
        for (const topo::Wire* wire : wires) {
            for (const topo::HalfEdge* he : ringOf(wire)) {
                off = std::max(off, std::abs((he->origin->point - origin).dot(normal)));
                for (const Vec3& point : along[he->edge]) {
                    off = std::max(off, std::abs((point - origin).dot(normal)));
                }
            }
        }
        if (off > limit) {
            return "face " + face.topoId.tag() + ": its edges are " + threeFigures(off) +
                   " off its plane" + beyond();
        }
    }
    return {};
}

/// Whether @p issue is of outlines that cross, as those of two rims do that are nearer to each
/// other than their flats stand off them.
bool isOfACrossing(const topo::ExactIssue& issue) {
    return issue.kind == topo::ExactIssueKind::LoopSelfIntersects ||
           issue.kind == topo::ExactIssueKind::LoopsCross ||
           issue.kind == topo::ExactIssueKind::HoleOutsideOuterLoop ||
           issue.kind == topo::ExactIssueKind::HoleInsideHole;
}

std::string whereIn(const topo::Face* face) {
    return face != nullptr ? "face " + face->topoId.tag() + ": " : std::string();
}

/// Whether what @p shell encloses is thicker than @p least; true where not all of its faces are
/// flat and its edges straight, whose corners alone do not measure it.
bool enclosesAnything(const topo::Shell& shell, double least) {
    double area = 0.0;
    for (const topo::Face* face : shell.faces) {
        if (face == nullptr) continue;
        if (face->exactSurface == nullptr ||
            face->exactSurface->kind() != geo::SurfaceKind::Plane) {
            return true;
        }
        Vec3 twice;
        std::vector<const topo::Wire*> wires{face->outerLoop};
        wires.insert(wires.end(), face->innerLoops.begin(), face->innerLoops.end());
        for (const topo::Wire* wire : wires) {
            const std::vector<topo::HalfEdge*> ring = ringOf(wire);
            for (const topo::HalfEdge* he : ring) {
                if (he->edge == nullptr || he->edge->exactCurve == nullptr ||
                    he->edge->exactCurve->kind() != geo::CurveKind::Line) {
                    return true;
                }
                const Vec3 from = he->origin->point - ring.front()->origin->point;
                twice += from.cross(he->next->origin->point - ring.front()->origin->point);
            }
        }
        area += 0.5 * twice.length();
    }
    // Half its area is one of its two sides.
    return std::abs(topo::signedVolume(shell)) > least * 0.5 * area;
}

}  // namespace

bool enclosesNothing(const topo::Solid& solid, double least) {
    return std::any_of(solid.shells().begin(), solid.shells().end(), [&](const topo::Shell& shell) {
        return !shell.faces.empty() && !enclosesAnything(shell, least);
    });
}

namespace {

/// @p read in flat faces at @p steps a turn. @p crossing says that what is wrong with them is that
/// two of them cross.
FlatForm flatFormAt(const topo::Solid& read, int steps,
                    const std::function<void(topo::Solid&)>& nameEdges, bool& crossing) {
    crossing = false;
    FlatForm made;
    const FacetedSolid facets = facetCurved(read, math::kTwoPi / steps, kOffInFlatFaces);
    made.outlined = facets.outlined.size();
    if (facets.solid == nullptr) {
        made.problem = facets.error;
        return made;
    }
    made.turned = topo::signedVolume(*facets.solid) < 0.0;
    nameEdges(*facets.solid);
    std::unique_ptr<topo::Solid> flat = flatFaced(*facets.solid, &made.problem);
    if (flat == nullptr) return made;
    const math::ModelTolerance tolerance = topo::exactTolerance(*flat);
    // Facets of a face that goes nowhere, up a line and back down it, are folded onto one another:
    // each is sound, and no two go through each other.
    if (enclosesNothing(*flat, tolerance.linear)) {
        made.problem = kEnclosesNothing;
        return made;
    }
    const auto issues = checkExact(*flat, tolerance, BooleanCancellation::flag());
    if (!issues.empty()) {
        made.problem = whereIn(issues.front().face) + issues.front().detail;
        crossing = std::any_of(issues.begin(), issues.end(), isOfACrossing);
        for (const topo::ExactIssue& issue : issues) {
            if (issue.kind != topo::ExactIssueKind::InsideOut || issue.face == nullptr) continue;
            made.insideOut.push_back(logicalFace(issue.face->topoId.tag()));
        }
        return made;
    }
    const std::vector<const topo::Face*> through = topo::GeometryValidator::crossingFaces(
        *flat, std::max(topo::GeometryValidator::kDefaultTol, tolerance.linear),
        topo::GeometryValidator::Between::VoidsToo);
    if (!through.empty()) {
        made.problem = whereIn(through.front()) + "another face of it goes through it";
        crossing = true;
        return made;
    }
    made.solid = std::move(flat);
    return made;
}

}  // namespace

FlatForm flatForm(const topo::Solid& read, const std::function<void(topo::Solid&)>& nameEdges) {
    FlatForm made;
    try {
        made.problem = whatIsFarOff(read);
        if (!made.problem.empty()) return made;
        for (const int steps : kStepsATurn) {
            bool crossing = false;
            FlatForm finer = flatFormAt(read, steps, nameEdges, crossing);
            if (BooleanCancellation::requested()) {
                made.problem = "cancelled";
                return made;
            }
            // What is wrong with the coarsest is said where none is right.
            if (steps == kStepsATurn.front() || finer.solid != nullptr) made = std::move(finer);
            if (!crossing) break;
        }
    } catch (const std::exception& e) {
        made.solid = nullptr;
        made.problem = e.what();
    }
    return made;
}

}  // namespace hz::model::exact
