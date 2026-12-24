#include "horizon/modeling/ExactBlend.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iterator>
#include <memory>
#include <utility>

#include "ExactMass.h"
#include "exactblend/Chain.h"
#include "exactblend/Tool.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Work.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/ExactTolerance.h"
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

/// How many edges @p face has, and its corners.
struct Outline {
    std::size_t edges = 0;
    std::vector<math::Vec3> corners;
};

Outline outlineOf(const topo::Face& face) {
    Outline outline;
    const auto walk = [&](const topo::Wire* wire) {
        if (wire == nullptr) return;
        const topo::HalfEdge* h = wire->halfEdge;
        do {
            ++outline.edges;
            outline.corners.push_back(h->origin->point);
            h = h->next;
        } while (h != wire->halfEdge);
    };
    walk(face.outerLoop);
    for (const topo::Wire* wire : face.innerLoops) walk(wire);
    return outline;
}

/// Whether @p made, a face of the part, is all of @p given, a tool's: its edges as many and its
/// corners the same.
bool isWhole(const topo::Face& made, const topo::Face& given, double close) {
    const Outline is = outlineOf(made);
    const Outline was = outlineOf(given);
    if (is.edges != was.edges) return false;
    return std::all_of(was.corners.begin(), was.corners.end(), [&](const math::Vec3& corner) {
        return std::any_of(is.corners.begin(), is.corners.end(), [&](const math::Vec3& other) {
            return corner.distanceTo(other) <= close;
        });
    });
}

const topo::Face* faceNamed(const topo::Solid& solid, const std::string& name) {
    for (const topo::Face& face : solid.faces()) {
        if (face.alive && face.topoId.tag() == name) return &face;
    }
    return nullptr;
}

/// Why @p bodies are not @p part with every one of @p tools taken off it or put on it whole; empty
/// where they are.
std::string faultIn(const std::vector<std::unique_ptr<topo::Solid>>& bodies,
                    const topo::Solid& part, const std::vector<Tool>& tools,
                    const math::ModelTolerance& tolerance) {
    for (const Tool& tool : tools) {
        for (const std::string& name : tool.blends) {
            bool whole = false;
            for (const auto& body : bodies) {
                const topo::Face* made = faceNamed(*body, name);
                whole = whole || (made != nullptr && isWhole(*made, *faceNamed(*tool.body, name),
                                                             4.0 * tolerance.linear));
                for (const topo::Face& face : body->faces()) {
                    if (face.alive && face.topoId.tag().rfind(name + kOnPart, 0) == 0) {
                        return name + " would not lie on the part's faces all along";
                    }
                }
            }
            if (!whole) return name + " would run into something else of the part";
        }
    }
    // What the part has more or less is what the tools hold.
    double off = 0.0;
    double allowed = 0.0;
    const auto count = [&](const topo::Solid& solid, double sign, double skin = 0.0) {
        const detail::ExactMeasure measured = detail::measureExact(solid, nullptr, nullptr);
        off += sign * measured.properties.volume;
        allowed += (measured.estimatedError + 1e-12) * measured.properties.volume +
                   skin * measured.properties.surfaceArea;
        return measured.properties.valid;
    };
    bool valid = count(part, 1.0);
    for (const Tool& tool : tools) {
        // Its sides may stand off the part's faces by as much as the model's resolution.
        valid = valid && count(*tool.body, tool.convex ? -1.0 : 1.0, tolerance.linear);
    }
    for (const auto& body : bodies) valid = valid && count(*body, -1.0);
    if (!valid) return "what it holds could not be measured";
    if (std::abs(off) > allowed) return "it would take in more of the part than its edges";
    return {};
}

/// @p part with @p edges, all of which it has, blended.
BlendResult blended(const topo::Solid& part, const std::vector<Chosen>& edges, BlendKind kind,
                    const std::string& feature) {
    const math::ModelTolerance tolerance = topo::exactTolerance(part);
    const Operand laid = prepare(part, tolerance);
    if (!laid.problem.empty()) return refused(laid.problem);
    const Gathered gathered = gather(part, edges);
    if (!gathered.problem.empty()) return refused(gathered.problem);

    BlendResult result;
    std::vector<Tool> tools;
    for (const Group& group : gathered.groups) {
        stopIfCancelled();
        Tools made = toolsOf(laid, group, kind, feature, tolerance);
        if (!made.problem.empty()) return refused(made.problem);
        std::move(made.all.begin(), made.all.end(), std::back_inserter(tools));
        for (const Taken& one : group.edges) {
            if (one.followed) result.followed.push_back(one.edge().topoId);
        }
    }

    // All that are to be joined, and then all that are to be cut: together where they are clear of
    // one another.
    std::unique_ptr<topo::Solid> made;
    for (const bool convex : {false, true}) {
        std::vector<const Tool*> left;
        for (const Tool& tool : tools) {
            if (tool.convex == convex) left.push_back(&tool);
        }
        while (!left.empty()) {
            std::vector<const topo::Solid*> now;
            std::vector<math::BoundingBox> taken;
            std::vector<const Tool*> later;
            for (const Tool* tool : left) {
                const math::BoundingBox box = boundsOf(*tool->body);
                const bool clear = std::none_of(taken.begin(), taken.end(), [&](const auto& other) {
                    return other.intersects(box);
                });
                if (clear) {
                    now.push_back(tool->body.get());
                    taken.push_back(box);
                } else {
                    later.push_back(tool);
                }
            }
            const auto all = gather(now);
            BooleanResult next = combine(made ? *made : part, *all,
                                         convex ? BooleanType::Subtract : BooleanType::Union);
            if (next.outcome != BooleanOutcome::Made) return refused(next.reason);
            result.bodies = std::move(next.bodies);
            made = gather(result.bodies);
            left = std::move(later);
        }
    }
    if (std::string fault = faultIn(result.bodies, part, tools, tolerance); !fault.empty()) {
        return refused(std::move(fault));
    }
    result.outcome = BooleanOutcome::Made;
    return result;
}

BlendResult run(const topo::Solid& part, const std::vector<Chosen>& edges, BlendKind kind,
                const std::string& feature) {
    BlendResult result;
    try {
        result = blended(part, edges, kind, feature);
    } catch (const std::exception& e) {
        result = refused(std::string("the edges could not be blended: ") + e.what());
    }
    if (!BooleanCancellation::requested()) return result;
    BlendResult cancelled = refused("cancelled");
    cancelled.outcome = BooleanOutcome::Cancelled;
    return cancelled;
}

}  // namespace

BlendResult fillet(const topo::Solid& part, const std::vector<BlendEdge>& edges,
                   const std::string& feature) {
    std::vector<topo::TopologyID> ids;
    std::vector<Chosen> chosen;
    for (const BlendEdge& each : edges) {
        ids.push_back(each.edge);
        chosen.push_back({each.edge, {each.radius, each.radius}});
    }
    if (std::string why = problemOf(part, ids); !why.empty()) return refused(std::move(why));
    for (const BlendEdge& each : edges) {
        if (!isLength(each.radius)) return refused("the fillet's radius must be more than 0");
    }
    return run(part, chosen, BlendKind::Fillet, feature);
}

BlendResult chamfer(const topo::Solid& part, const std::vector<topo::TopologyID>& edges,
                    double onLeft, double onRight, const std::string& feature) {
    if (std::string why = problemOf(part, edges); !why.empty()) return refused(std::move(why));
    if (!isLength(onLeft) || !isLength(onRight)) {
        return refused("the chamfer's distances must be more than 0");
    }
    std::vector<Chosen> chosen;
    chosen.reserve(edges.size());
    for (const topo::TopologyID& edge : edges) chosen.push_back({edge, {onLeft, onRight}});
    return run(part, chosen, BlendKind::Chamfer, feature);
}

}  // namespace hz::model::exact
