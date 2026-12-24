#include "VertexFans.h"

#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "horizon/topology/HalfEdge.h"

namespace hz::model {

using topo::HalfEdge;
using topo::Vertex;

void splitVertexFans(topo::Solid& solid) {
    // In the order the faces come, so the copies are made, and numbered, the same way every time.
    std::vector<Vertex*> order;
    std::unordered_map<const Vertex*, std::vector<HalfEdge*>> leaving;
    std::vector<HalfEdge*> all;
    const auto take = [&](const topo::Wire* wire) {
        if (wire == nullptr || wire->halfEdge == nullptr) return;
        HalfEdge* he = wire->halfEdge;
        do {
            all.push_back(he);
            std::vector<HalfEdge*>& out = leaving[he->origin];
            if (out.empty()) order.push_back(he->origin);
            out.push_back(he);
            he = he->next;
        } while (he != nullptr && he != wire->halfEdge);
    };
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive) continue;
        take(face.outerLoop);
        for (const topo::Wire* inner : face.innerLoops) take(inner);
    }
    std::unordered_set<const HalfEdge*> seen;
    for (Vertex* vertex : order) {
        const std::vector<HalfEdge*>& outgoing = leaving[vertex];
        if (outgoing.size() < 2) continue;
        bool kept = false;
        for (HalfEdge* first : outgoing) {
            if (seen.count(first) != 0) continue;
            // This fan: from one outgoing half-edge to the next, across the face before it (into
            // the vertex by its twin, out again by the twin's next).
            std::vector<HalfEdge*> fan;
            for (HalfEdge* he = first; he != nullptr && seen.insert(he).second;) {
                fan.push_back(he);
                he = he->twin != nullptr ? he->twin->next : nullptr;
            }
            // And the other way, should the fan be open.
            for (HalfEdge* he = first->prev != nullptr ? first->prev->twin : nullptr;
                 he != nullptr && seen.insert(he).second;
                 he = he->prev != nullptr ? he->prev->twin : nullptr) {
                fan.push_back(he);
            }
            if (!kept) {
                kept = true;  // the first fan keeps the vertex
                continue;
            }
            Vertex* copy = solid.allocVertex();
            copy->point = vertex->point;
            for (HalfEdge* he : fan) he->origin = copy;
        }
    }
    // Each vertex's outgoing half-edge is one that starts at it.
    for (auto& v : solid.vertices()) v.halfEdge = nullptr;
    for (HalfEdge* he : all) {
        if (he->origin->halfEdge == nullptr) he->origin->halfEdge = he;
    }
}

}  // namespace hz::model
