#pragma once

// Solids for the tests that need one to work on: the exact kernel's, each face named
// `<shape>/<face>` and each edge after its two.

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::test {

using SolidPtr = std::unique_ptr<topo::Solid>;

/// @p solid with its edges named after their faces.
inline SolidPtr withEdgesNamed(SolidPtr solid) {
    if (solid) model::nameEdgesLogically(*solid);
    return solid;
}

/// From the origin, @p x by @p y by @p z.
inline SolidPtr makeBox(double x, double y, double z) {
    return withEdgesNamed(model::exact::makeBox(geo::Frame{}, x, y, z));
}

/// About z, from the origin up.
inline SolidPtr makeCylinder(double radius, double height) {
    return withEdgesNamed(model::exact::makeCylinder(geo::Frame{}, radius, height));
}

/// About z, from the origin up; to a tip where a radius is 0.
inline SolidPtr makeCone(double bottomRadius, double topRadius, double height) {
    return withEdgesNamed(model::exact::makeCone(geo::Frame{}, bottomRadius, topRadius, height));
}

/// About the origin.
inline SolidPtr makeSphere(double radius) {
    return withEdgesNamed(model::exact::makeSphere(geo::Frame{}, radius));
}

/// About z through the origin, its tube's middle @p majorRadius out.
inline SolidPtr makeTorus(double majorRadius, double minorRadius) {
    return withEdgesNamed(model::exact::makeTorus(geo::Frame{}, majorRadius, minorRadius));
}

/// @p solid somewhere else.
inline SolidPtr moved(const topo::Solid& solid, const math::Vec3& by) {
    return model::Pattern::transformed(solid, math::Mat4::translation(by));
}

/// @p count of @p solid in one, each @p step on from the last, the @c k -th after the first named
/// `<name>/pattern:<k>`. They are not joined where they meet.
inline SolidPtr inRow(const topo::Solid& solid, const math::Vec3& step, int count) {
    auto row = std::make_unique<topo::Solid>();
    for (int k = 0; k < count; ++k) {
        const SolidPtr copy = moved(solid, step * k);
        if (k > 0) {
            for (topo::Face& face : copy->faces()) face.topoId = face.topoId.child("pattern", k);
            for (topo::Edge& edge : copy->edges()) edge.topoId = edge.topoId.child("pattern", k);
        }
        model::Pattern::append(*row, *copy, math::Mat4::identity());
    }
    return row;
}

/// @p solid with every face facing into it, as a file may have one: each loop goes round the other
/// way.
inline SolidPtr turnedInsideOut(const topo::Solid& solid) {
    SolidPtr turned = moved(solid, {});
    for (topo::Vertex& vertex : turned->vertices()) vertex.halfEdge = vertex.halfEdge->prev;
    std::vector<std::pair<topo::HalfEdge*, topo::Vertex*>> sides;  // and where each ends
    for (const topo::Edge& edge : turned->edges()) {
        for (topo::HalfEdge* side : {edge.halfEdge, edge.halfEdge->twin}) {
            sides.emplace_back(side, side->next->origin);
        }
    }
    for (const auto& [side, end] : sides) {
        side->origin = end;
        std::swap(side->next, side->prev);
        std::swap(side->pcurveStart, side->pcurveEnd);
    }
    // An edge's curve runs from the origin of its half-edge.
    for (topo::Edge& edge : turned->edges()) edge.halfEdge = edge.halfEdge->twin;
    for (topo::Face& face : turned->faces()) face.reversed = !face.reversed;
    return turned;
}

/// All the bodies of @p result in one solid, null where it has none; and in @p why its reason.
template <typename Result>
SolidPtr gathered(Result result, std::string* why) {
    if (why != nullptr) *why = result.reason;
    if (result.bodies.size() == 1) return std::move(result.bodies.front());
    return result.bodies.empty() ? nullptr : model::exact::gather(result.bodies);
}

/// What is left of the two by @p type, all its bodies in one solid; null where there is nothing, or
/// it was refused, and @p why says which.
inline SolidPtr combined(const topo::Solid& a, const topo::Solid& b, model::BooleanType type,
                         std::string* why = nullptr) {
    return gathered(model::exact::combine(a, b, type), why);
}

/// @p solid with a round of @p radius along each of @p edges; null where it was refused, and
/// @p why says so. So with the next two.
inline SolidPtr rounded(const topo::Solid& solid, const std::vector<topo::TopologyID>& edges,
                        double radius, std::string* why = nullptr) {
    std::vector<model::exact::BlendEdge> each;
    for (const topo::TopologyID& edge : edges) each.push_back({edge, radius});
    return gathered(model::exact::fillet(solid, each, "round"), why);
}

/// @p solid with each of @p edges bevelled, @p onLeft in from it on its left and @p onRight on its
/// right (model::exact::chamfer).
inline SolidPtr bevelled(const topo::Solid& solid, const std::vector<topo::TopologyID>& edges,
                         double onLeft, double onRight, std::string* why = nullptr) {
    return gathered(model::exact::chamfer(solid, edges, onLeft, onRight, "bevel"), why);
}

/// @p solid hollowed to a wall of @p thickness, with the faces @p open left out.
inline SolidPtr hollowed(const topo::Solid& solid, double thickness,
                         const std::vector<topo::TopologyID>& open, std::string* why = nullptr) {
    return gathered(model::exact::shell(solid, thickness, open, "shell"), why);
}

/// What is wrong with @p solid, a line to each: its topology, how its exact geometry meets that,
/// and which way it faces. Empty where nothing is.
inline std::string faultsOf(const topo::Solid& solid) {
    if (!solid.isValid()) return solid.validationReport();
    std::string faults;
    for (const auto& issue : model::checkExact(solid, topo::exactTolerance(solid))) {
        faults += issue.detail + "\n";
    }
    return faults;
}

}  // namespace hz::test
