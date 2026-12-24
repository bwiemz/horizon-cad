#include "horizon/modeling/ExactBlend.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

namespace {

BlendResult refused(std::string why) {
    BlendResult result;
    result.reason = std::move(why);
    return result;
}

/// Why none of @p edges can be blended by any means; empty where that is not so.
std::string problemOf(const topo::Solid& part, const std::vector<topo::TopologyID>& edges) {
    if (edges.empty()) return "no edge is chosen";
    for (const topo::TopologyID& id : edges) {
        const auto found =
            std::find_if(part.edges().begin(), part.edges().end(),
                         [&id](const topo::Edge& e) { return e.alive && e.topoId == id; });
        if (!id.isValid() || found == part.edges().end()) {
            return "the part has no edge " +
                   (id.isValid() ? id.tag() : std::string("with no name"));
        }
        if (!found->exactCurve) return "the edge " + id.tag() + " has no exact curve";
    }
    return {};
}

bool isLength(double size) {
    return std::isfinite(size) && size > 0.0;
}

}  // namespace

BlendResult fillet(const topo::Solid& part, const std::vector<BlendEdge>& edges,
                   const std::string& /*feature*/) {
    std::vector<topo::TopologyID> ids;
    ids.reserve(edges.size());
    for (const BlendEdge& each : edges) ids.push_back(each.edge);
    if (std::string why = problemOf(part, ids); !why.empty()) return refused(std::move(why));
    for (const BlendEdge& each : edges) {
        if (!isLength(each.radius)) return refused("the fillet's radius must be more than 0");
    }
    return refused("a fillet between these faces is not supported yet");
}

BlendResult chamfer(const topo::Solid& part, const std::vector<topo::TopologyID>& edges,
                    double onLeft, double onRight, const std::string& /*feature*/) {
    if (std::string why = problemOf(part, edges); !why.empty()) return refused(std::move(why));
    if (!isLength(onLeft) || !isLength(onRight)) {
        return refused("the chamfer's distances must be more than 0");
    }
    return refused("a chamfer between these faces is not supported yet");
}

}  // namespace hz::model::exact
