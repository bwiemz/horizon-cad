#include "Unchanged.h"

#include <algorithm>
#include <functional>
#include <utility>

#include "horizon/topology/LoopUnwrap.h"

namespace hz::topo::detail {

namespace {

bool isSame(const math::Vec3& a, const math::Vec3& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

/// The half-edges by the curve and the course they have: few have one another's.
struct ByGeometry {
    using Key = std::pair<const geo::Curve3*, const geo::Curve2D*>;
    static Key of(const HalfEdge& h) { return {h.edge->exactCurve.get(), h.pcurve.get()}; }
    static bool less(const Key& a, const Key& b) {
        if (a.first != b.first) return std::less<>()(a.first, b.first);
        return std::less<>()(a.second, b.second);
    }
};

/// The stretch of its edge's curve that @p h runs along, the way it does.
std::pair<double, double> stretchOf(const HalfEdge& h) {
    const Edge& e = *h.edge;
    return e.halfEdge == &h ? std::make_pair(e.curveStart, e.curveEnd)
                            : std::make_pair(e.curveEnd, e.curveStart);
}

/// Whether @p v is where @p before is, and may stray as far.
bool isAs(const Vertex& v, const Vertex& before) {
    return isSame(v.point, before.point) && v.tolerance >= before.tolerance;
}

bool isAs(const HalfEdge& h, const HalfEdge& before) {
    return h.pcurveStart == before.pcurveStart && h.pcurveEnd == before.pcurveEnd &&
           stretchOf(h) == stretchOf(before) && h.edge->tolerance >= before.edge->tolerance &&
           h.face->exactSurface == before.face->exactSurface &&
           h.face->reversed == before.face->reversed && isAs(*h.origin, *before.origin) &&
           isAs(*h.next->origin, *before.next->origin);
}

}  // namespace

Unchanged::Unchanged(const std::vector<const Solid*>& before) {
    for (const Solid* solid : before) {
        for (const Face& face : solid->faces()) {
            if (!face.alive || !face.exactSurface || face.outerLoop == nullptr) continue;
            const auto add = [&](const Wire& wire, bool outer) {
                std::vector<const HalfEdge*> ring;
                if (wire.halfEdge == nullptr || !loopHalfEdges(face, wire, ring)) return;
                for (const HalfEdge* h : ring) {
                    if (h->pcurve && h->edge->exactCurve) entries_.push_back({h, loops_.size()});
                }
                loops_.push_back({&face, outer, ring.size()});
            };
            add(*face.outerLoop, true);
            for (const Wire* wire : face.innerLoops) add(*wire, false);
        }
    }
    // Those alike stay in their solids' order.
    std::stable_sort(entries_.begin(), entries_.end(), [](const Entry& a, const Entry& b) {
        return ByGeometry::less(ByGeometry::of(*a.halfEdge), ByGeometry::of(*b.halfEdge));
    });
}

const Unchanged::Entry* Unchanged::of(const HalfEdge& h) const {
    if (!h.pcurve || h.edge == nullptr || !h.edge->exactCurve || h.face == nullptr) return nullptr;
    const ByGeometry::Key key = ByGeometry::of(h);
    auto at = std::lower_bound(entries_.begin(), entries_.end(), key,
                               [](const Entry& entry, const ByGeometry::Key& wanted) {
                                   return ByGeometry::less(ByGeometry::of(*entry.halfEdge), wanted);
                               });
    for (; at != entries_.end() && ByGeometry::of(*at->halfEdge) == key; ++at) {
        if (isAs(h, *at->halfEdge)) return &*at;
    }
    return nullptr;
}

bool Unchanged::isAsBefore(const Edge& edge) const {
    const Entry* one = of(*edge.halfEdge);
    if (one == nullptr) return false;
    const Entry* two = of(*edge.halfEdge->twin);
    return two != nullptr && one->halfEdge->twin == two->halfEdge;
}

const Face* Unchanged::faceOf(const std::vector<const HalfEdge*>& ring, bool outer) const {
    const Entry* first = ring.empty() ? nullptr : of(*ring.front());
    if (first == nullptr) return nullptr;
    const Loop& loop = loops_[first->loop];
    if (loop.outer != outer || loop.size != ring.size()) return nullptr;
    const HalfEdge* before = first->halfEdge;
    for (std::size_t k = 1; k < ring.size(); ++k) {
        before = before->next;
        const Entry* here = of(*ring[k]);
        if (here == nullptr || here->halfEdge != before) return nullptr;
    }
    return loop.face;
}

}  // namespace hz::topo::detail
