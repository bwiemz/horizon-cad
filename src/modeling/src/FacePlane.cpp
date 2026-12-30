#include "horizon/modeling/FacePlane.h"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model {

using math::Vec3;

namespace {

/// Whether @p surface is a plane: its normal the same across it, sampled on
/// a 3 x 3 grid (a degenerate sample, as at an apex, left out).
bool flatSurface(const geo::NurbsSurface& surface) {
    const double u0 = surface.uMin();
    const double u1 = surface.uMax();
    const double v0 = surface.vMin();
    const double v1 = surface.vMax();
    std::optional<Vec3> first;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const Vec3 n = surface.normal(u0 + (u1 - u0) * 0.5 * i, v0 + (v1 - v0) * 0.5 * j);
            if (n.length() < 1e-12) continue;
            if (!first) {
                first = n.normalized();
            } else if (n.normalized().dot(*first) < 1.0 - 1e-9) {
                return false;
            }
        }
    }
    return first.has_value();
}

/// The points of @p face's outline: its corners, and along its curved edges between them (a round
/// face has one corner, or two).
std::vector<Vec3> outlineOf(const topo::Face& face) {
    std::vector<Vec3> points;
    const topo::HalfEdge* start = face.outerLoop->halfEdge;
    const topo::HalfEdge* he = start;
    do {
        if (he->origin == nullptr) break;
        points.push_back(he->origin->point);
        const topo::Edge* edge = he->edge;
        if (edge != nullptr && edge->exactCurve &&
            edge->exactCurve->kind() != geo::CurveKind::Line) {
            constexpr int kBetween = 7;
            for (int k = 1; k <= kBetween; ++k) {
                const double f = static_cast<double>(k) / (kBetween + 1);
                points.push_back(edge->exactCurve->evaluate(
                    edge->curveStart + f * (edge->curveEnd - edge->curveStart)));
            }
        }
        he = he->next;
    } while (he != nullptr && he != start);
    return points;
}

}  // namespace

std::optional<FacePlane> planeOf(const topo::Face& face) {
    if (face.analyticSurface != nullptr && !flatSurface(*face.analyticSurface)) return std::nullopt;
    if (!face.outerLoop || !face.outerLoop->halfEdge) return std::nullopt;
    Vec3 point;
    Vec3 normal;
    if (const auto* plane = dynamic_cast<const geo::Plane*>(face.exactSurface.get())) {
        point = plane->frame().origin;
        normal = plane->normal(0.0, 0.0).normalized();  // a mirrored frame's z is opposite to it
    } else if (const auto* spline = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
               spline != nullptr && flatSurface(*spline)) {
        const double u = 0.5 * (spline->uMin() + spline->uMax());
        const double v = 0.5 * (spline->vMin() + spline->vMax());
        point = spline->evaluate(u, v);
        normal = spline->normal(u, v).normalized();
    } else {
        return std::nullopt;
    }
    Vec3 centre;
    const std::vector<Vec3> outline = outlineOf(face);
    if (outline.empty()) return std::nullopt;
    for (const Vec3& p : outline) centre = centre + p;
    centre = centre / static_cast<double>(outline.size());
    return FacePlane{centre - normal * (centre - point).dot(normal),
                     face.reversed ? normal * -1.0 : normal};
}

std::string wholeFaceName(const std::string& tag) {
    static constexpr std::string_view kPiece = "/piece:";
    std::string out;
    size_t from = 0;
    while (from < tag.size()) {
        const size_t at = tag.find(kPiece, from);
        if (at == std::string::npos) {
            out.append(tag, from, std::string::npos);
            break;
        }
        out.append(tag, from, at - from);
        // What follows the piece's number: more of the face's name, or, in an edge's name, the
        // other of its faces.
        from = tag.find_first_of("/|", at + 1);
        if (from == std::string::npos) break;
    }
    return out;
}

std::optional<FacePlane> planeOfFace(const topo::Solid& solid, const std::string& name,
                                     std::string* why) {
    return planeOfFace(std::vector<const topo::Solid*>{&solid}, name, why);
}

std::optional<FacePlane> planeOfFace(const std::vector<const topo::Solid*>& solids,
                                     const std::string& name, std::string* why) {
    // Its pieces; or, where no face goes by the name, the faces that took one of that name in.
    std::vector<std::pair<const topo::Face*, const topo::Solid*>> pieces;
    std::vector<std::pair<const topo::Face*, const topo::Solid*>> flush;
    for (const topo::Solid* solid : solids) {
        for (const topo::Face& face : solid->faces()) {
            if (!face.alive) continue;
            if (face.topoId.isValid() && wholeFaceName(face.topoId.tag()) == name) {
                pieces.emplace_back(&face, solid);
            } else if (std::any_of(face.alsoNamed.begin(), face.alsoNamed.end(),
                                   [&](const topo::TopologyID& id) {
                                       return id.isValid() && wholeFaceName(id.tag()) == name;
                                   })) {
                flush.emplace_back(&face, solid);
            }
        }
    }
    if (pieces.empty()) pieces = std::move(flush);
    if (pieces.empty()) {
        // One facet of a face, by a name from before a part had none: the face itself is there.
        const std::size_t facet = name.rfind("/facet:");
        if (facet != std::string::npos && facet > 0 &&
            name.find('/', facet + 1) == std::string::npos) {
            const std::string whole = name.substr(0, facet);
            for (const topo::Solid* solid : solids) {
                for (const topo::Face& face : solid->faces()) {
                    if (!face.alive || wholeFaceName(face.topoId.tag()) != whole) continue;
                    if (!planeOf(face)) {
                        if (why != nullptr) *why = "was one flat of a side that is curved now";
                        return std::nullopt;
                    }
                    pieces.emplace_back(&face, solid);
                }
            }
        }
    }
    std::optional<FacePlane> plane;
    double size = 1.0;  // how far apart its pieces are, for the tolerance
    for (const auto& [face, solid] : pieces) {
        const std::optional<FacePlane> piece = planeOf(*face);
        if (!piece) {
            if (why != nullptr) *why = "is no longer flat";
            return std::nullopt;
        }
        if (!plane) {
            plane = piece;
            continue;
        }
        // Each piece in the plane of the first, facing the same way.
        const Vec3 apart = piece->origin - plane->origin;
        size = std::max(size, apart.length());
        if (piece->normal.dot(plane->normal) < 1.0 - 1e-9 ||
            std::abs(apart.dot(plane->normal)) > 1e-7 * size) {
            if (why != nullptr) *why = "is no longer flat";
            return std::nullopt;
        }
    }
    if (!plane && why != nullptr) *why = "is not there";
    return plane;
}

}  // namespace hz::model
