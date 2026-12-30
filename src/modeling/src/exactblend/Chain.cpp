#include "Chain.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>

#include "../exactboolean/Operand.h"
#include "Across.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Which way the face of @p h faces where that starts, or where it ends.
Vec3 facing(const topo::HalfEdge& h, bool atEnd) {
    const Vec2 uv = h.pcurve->evaluate(atEnd ? h.pcurveEnd : h.pcurveStart);
    return h.face->exactSurface->normal(uv.x, uv.y) * (h.face->reversed ? -1.0 : 1.0);
}

/// Which way @p h runs where it starts, or where it ends. Where its curve is fitted, square to its
/// two faces, which is nearer: a fit keeps its places, and its ends' ways only as far as those do.
Vec3 wayOf(const topo::HalfEdge& h, bool atEnd) {
    constexpr double kLeastSine = 0.1;
    const topo::Edge& edge = *h.edge;
    const bool own = edge.halfEdge == &h;  // it runs the way the edge does
    const double t = own == atEnd ? edge.curveEnd : edge.curveStart;
    const double onward = own == (edge.curveEnd >= edge.curveStart) ? 1.0 : -1.0;
    const Vec3 way = edge.exactCurve->derivatives(t).d1.normalized() * onward;
    if (edge.exactCurve->kind() != geo::CurveKind::Intersection) return way;
    const Vec3 both = facing(h, atEnd).cross(facing(*h.twin, !atEnd));
    if (both.length() < kLeastSine) return way;
    return both.normalized() * (both.dot(way) < 0.0 ? -1.0 : 1.0);
}

bool sameWay(const Vec3& a, const Vec3& b) {
    return a.dot(b) > 0.0 && a.cross(b).length() <= kSmooth;
}

bool isExact(const topo::HalfEdge& h) {
    const auto ready = [](const topo::HalfEdge& one) {
        return one.pcurve != nullptr && one.face != nullptr && one.face->exactSurface != nullptr;
    };
    return h.edge != nullptr && h.edge->exactCurve != nullptr && ready(h) && ready(*h.twin);
}

/// Two sizes nearer than this part of themselves are one.
constexpr double kSame = 1e-12;

bool same(const Sizes& a, const Sizes& b) {
    return std::abs(a[0] - b[0]) <= kSame * std::max(a[0], b[0]) &&
           std::abs(a[1] - b[1]) <= kSame * std::max(a[1], b[1]);
}

/// Sets that grow together.
class Joined {
public:
    explicit Joined(std::size_t count) : m_parent(count) {
        std::iota(m_parent.begin(), m_parent.end(), std::size_t{0});
    }
    /// The least of the set @p i is in.
    std::size_t firstOf(std::size_t i) {
        while (m_parent[i] != i) i = m_parent[i] = m_parent[m_parent[i]];
        return i;
    }
    void join(std::size_t i, std::size_t j) {
        i = firstOf(i);
        j = firstOf(j);
        m_parent[std::max(i, j)] = std::min(i, j);
    }

private:
    std::vector<std::size_t> m_parent;
};

}  // namespace

Sizes Taken::sizeAt(const topo::HalfEdge& way, bool atEnd) const {
    const bool own = &way == along;
    const double share = stops.empty() ? 1.0 : (own == atEnd ? stops.back() : stops.front()).share;
    return {share * size[own ? 0 : 1], share * size[own ? 1 : 0]};
}

const topo::HalfEdge* carriesOn(const topo::HalfEdge& along) {
    if (!isExact(along) || along.origin == along.twin->origin) return nullptr;
    const Vec3 way = wayOf(along, true);
    const Vec3 left = facing(along, true);
    const Vec3 right = facing(*along.twin, false);
    const topo::HalfEdge* found = nullptr;
    for (const topo::HalfEdge* h = along.next; h != along.twin; h = h->twin->next) {
        if (!isExact(*h) || !sameWay(way, wayOf(*h, false)) || !sameWay(left, facing(*h, false)) ||
            !sameWay(right, facing(*h->twin, true))) {
            continue;
        }
        if (found != nullptr) return nullptr;
        found = h;
    }
    return found;
}

std::string nearlySmooth(const topo::Solid& part, const std::vector<Chosen>& edges) {
    // The angles at which two bands that meet are neither one nor cross well enough to be found.
    constexpr double kNearly = 0.02;
    constexpr double kDegrees = 57.29577951308232;
    std::set<std::string> chosen;
    for (const Chosen& each : edges) chosen.insert(each.edge.tag());
    for (const topo::Edge& edge : part.edges()) {
        if (!edge.alive || chosen.count(edge.topoId.tag()) == 0) continue;
        for (const topo::HalfEdge* along : {edge.halfEdge, edge.halfEdge->twin}) {
            if (!isExact(*along) || along->origin == along->twin->origin) continue;
            const auto angle = [](const Vec3& a, const Vec3& b) {
                return a.dot(b) > 0.0 ? a.cross(b).length() : 1.0;
            };
            const Vec3 way = wayOf(*along, true);
            const Vec3 left = facing(*along, true);
            const Vec3 right = facing(*along->twin, false);
            for (const topo::HalfEdge* h = along->next; h != along->twin; h = h->twin->next) {
                if (!isExact(*h)) continue;
                const double off =
                    std::max({angle(way, wayOf(*h, false)), angle(left, facing(*h, false)),
                              angle(right, facing(*h->twin, true))});
                if (off <= kSmooth || off > kNearly) continue;
                std::ostringstream said;
                said.precision(2);
                said << "the edge " << nameOf(*h->edge) << " carries on from " << nameOf(edge)
                     << " but for " << off * kDegrees
                     << " degrees, which is neither smooth nor a corner: draw them to carry on"
                        " smoothly";
                return said.str();
            }
        }
    }
    return {};
}

Gathered gather(const topo::Solid& part, const std::vector<Chosen>& edges) {
    Gathered gathered;
    std::map<std::size_t, Taken> taken;  // by the edge's place in the part
    std::unordered_map<const topo::Edge*, std::size_t> placeOfEdge;
    std::unordered_map<std::string, const topo::Edge*> byName;
    std::size_t count = 0;
    for (const topo::Edge& edge : part.edges()) {
        if (!edge.alive) continue;
        placeOfEdge[&edge] = count++;
        byName.emplace(edge.topoId.tag(), &edge);
    }

    std::vector<Taken> open;
    const auto refuseTwo = [&](const topo::Edge& edge) {
        if (!gathered.problem.empty()) return;
        gathered.problem = "the edge " + nameOf(edge);
        gathered.problem += edges.size() == 1
                                ? " carries on round to where the chosen one starts, and the"
                                  " radius there is not the one at its end"
                                : " is given two sizes, or carries on from one with others: choose"
                                  " only one of the edges that carry on from one another";
    };
    // Puts it with those taken; or gives the one that is there already.
    const auto take = [&](Taken one) -> const Taken* {
        one.place = placeOfEdge.at(&one.edge());
        if (one.name.empty()) one.name = one.edge().topoId.tag();
        const auto [at, fresh] = taken.emplace(one.place, one);
        if (!fresh) return &at->second;
        open.push_back(one);
        return nullptr;
    };
    // The one that carries on from @p from at its end, or back from its start: as it runs.
    const auto follow = [&](const Taken& from, bool atEnd) {
        const topo::HalfEdge* on = carriesOn(atEnd ? *from.along : *from.along->twin);
        if (on == nullptr) return;
        if (!atEnd) on = on->twin;
        const Sizes size = from.sizeAt(*from.along, atEnd);
        const Taken* there = take({on, size, {}, true, 0, {}});
        if (there != nullptr && !same(there->sizeAt(*on, !atEnd), size)) refuseTwo(*on->edge);
    };
    std::vector<Taken> chosen;
    chosen.reserve(edges.size());
    for (const Chosen& each : edges) {
        chosen.push_back({byName.at(each.edge.tag())->halfEdge, each.size, each.stops,
                          each.followed, 0, each.name, each.fromItsEnd});
    }
    std::sort(chosen.begin(), chosen.end(), [&](const Taken& a, const Taken& b) {
        return placeOfEdge.at(&a.edge()) < placeOfEdge.at(&b.edge());
    });
    for (const Taken& one : chosen) {
        const Taken* there = take(one);
        if (there != nullptr && !(same(there->size, one.size) && there->stops == one.stops)) {
            refuseTwo(one.edge());
        }
        const bool ring = one.along->origin == one.along->twin->origin;
        if (ring && !same(one.sizeAt(*one.along, false), one.sizeAt(*one.along, true)) &&
            gathered.problem.empty()) {
            gathered.problem = "the edge " + nameOf(one.edge()) +
                               " closes, and its radius at its end is not the one at its start";
        }
    }
    while (!open.empty() && gathered.problem.empty()) {
        const Taken from = open.back();
        open.pop_back();
        follow(from, true);
        follow(from, false);
    }
    if (!gathered.problem.empty()) return gathered;

    std::vector<Taken> all;
    all.reserve(taken.size());
    for (const auto& [place, one] : taken) all.push_back(one);
    Joined joined(all.size());
    std::unordered_map<const topo::Vertex*, std::size_t> at;
    for (std::size_t i = 0; i < all.size(); ++i) {
        for (const topo::Vertex* corner : {all[i].along->origin, all[i].along->twin->origin}) {
            joined.join(i, at.emplace(corner, i).first->second);
        }
    }
    std::map<std::size_t, Group> groups;
    for (std::size_t i = 0; i < all.size(); ++i) groups[joined.firstOf(i)].edges.push_back(all[i]);
    gathered.groups.reserve(groups.size());
    for (auto& [first, group] : groups) gathered.groups.push_back(std::move(group));
    return gathered;
}

std::vector<Chain> chainsOf(const Group& group) {
    std::unordered_map<const topo::Edge*, const Taken*> left;
    for (const Taken& one : group.edges) left.emplace(&one.edge(), &one);
    // Where each carries on from the other, and from no other as well.
    const auto next = [&](const topo::HalfEdge& along) -> const topo::HalfEdge* {
        const topo::HalfEdge* on = carriesOn(along);
        if (on == nullptr || left.count(on->edge) == 0) return nullptr;
        return carriesOn(*on->twin) == along.twin ? on : nullptr;
    };
    std::vector<Chain> chains;
    for (const Taken& first : group.edges) {
        if (left.count(&first.edge()) == 0) continue;
        Chain chain;
        const topo::HalfEdge* start = first.along;
        chain.closes = start->origin == start->twin->origin;
        while (!chain.closes) {
            const topo::HalfEdge* before = next(*start->twin);
            if (before == nullptr) break;
            start = before->twin;
            chain.closes = start == first.along;
        }
        for (const topo::HalfEdge* h = start; h != nullptr;) {
            Taken one = *left.at(h->edge);
            if (h != one.along) {
                one.size = {one.size[1], one.size[0]};
                one.stops = turned(one.stops);
                one.along = h;
            }
            chain.edges.push_back(std::move(one));
            left.erase(h->edge);
            h = next(*h);
        }
        Sizes largest = chain.edges.front().size;
        for (const Taken& one : chain.edges) {
            if (one.size[0] > largest[0] && !same(one.size, largest)) largest = one.size;
        }
        for (Taken& one : chain.edges) {
            const double share = one.size[0] / largest[0];
            if (!same(one.size, largest)) {
                if (one.stops.empty()) one.stops = {{0.0, 1.0}, {1.0, 1.0}};
                for (Stop& stop : one.stops) stop.share *= share;
            }
            one.size = largest;
        }
        chains.push_back(std::move(chain));
    }
    return chains;
}

bool sticksOut(const topo::HalfEdge& along) {
    const topo::Edge& edge = *along.edge;
    const double middle = 0.5 * (edge.curveStart + edge.curveEnd);
    const Vec3 at = edge.exactCurve->evaluate(middle);
    const bool onward = (edge.halfEdge == &along) == (edge.curveEnd > edge.curveStart);
    const Vec3 way = edge.exactCurve->derivatives(middle).d1 * (onward ? 1.0 : -1.0);
    const auto out = [&at](const topo::Face& face) {
        const Vec2 uv = face.exactSurface->invert(at);
        return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
    };
    return out(*along.face).cross(out(*along.twin->face)).dot(way) > 0.0;
}

}  // namespace hz::model::exact
