#include "Order.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "../exactboolean/Split.h"
#include "Corner.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// A place in order is told from the next by more than this part of the whole (Place).
constexpr double kCells = 1e6;

/// One of some chains and one of its ends.
struct ChainEnd {
    std::size_t chain = 0;
    const Taken* one = nullptr;  ///< the edge there
    Arrival arrival;
};

std::map<const topo::Vertex*, std::vector<ChainEnd>> endsOf(const std::vector<Chain>& chains) {
    std::map<const topo::Vertex*, std::vector<ChainEnd>> ends;
    for (std::size_t c = 0; c < chains.size(); ++c) {
        if (chains[c].closes) continue;
        const Taken& first = chains[c].edges.front();
        const Taken& last = chains[c].edges.back();
        ends[chains[c].start()].push_back({c, &first, {first.along, true, nullptr}});
        ends[chains[c].end()].push_back({c, &last, {last.along, false, nullptr}});
    }
    return ends;
}

/// The one of the three @p ends of a corner with no more edges than those that sticks out where the
/// other two do not, or the other way about; as many as there are where there is none.
std::size_t oddOf(const std::vector<ChainEnd>& ends) {
    if (ends.size() != 3) return ends.size();
    for (std::size_t k = 0; k < 3; ++k) {
        const Arrival& odd = ends[k].arrival;
        const Arrival& one = ends[(k + 1) % 3].arrival;
        const Arrival& two = ends[(k + 2) % 3].arrival;
        if (sticksOut(*one.along) != sticksOut(*two.along) ||
            sticksOut(*odd.along) == sticksOut(*one.along)) {
            continue;
        }
        const topo::HalfEdge* between = canMitre(one, two) ? edgeBetween(one, two) : nullptr;
        if (between != nullptr && between->edge == odd.along->edge) return k;
    }
    return ends.size();
}

}  // namespace

Passes passesOf(const std::vector<Group>& groups, bool round) {
    Passes passes;
    std::map<std::size_t, std::vector<Taken>> byLevel;
    for (const Group& group : groups) {
        const std::vector<Chain> chains = chainsOf(group);
        // Those that meet in one go have one level, more than that of any they go round.
        std::vector<std::size_t> level(chains.size(), 0);
        const auto ends = endsOf(chains);
        bool settled = false;
        for (std::size_t tries = 0; !settled && tries <= chains.size(); ++tries) {
            settled = true;
            for (const auto& [corner, at] : ends) {
                const std::size_t odd = round ? oddOf(at) : at.size();
                std::size_t least = 0;
                for (std::size_t k = 0; k < at.size(); ++k) {
                    least = std::max(least, level[at[k].chain] + (k == odd ? 1 : 0));
                }
                for (std::size_t k = 0; k < at.size(); ++k) {
                    if (k == odd || level[at[k].chain] == least) continue;
                    level[at[k].chain] = least;
                    settled = false;
                }
            }
        }
        if (!settled) {
            passes.problem = "the edge " + nameOf(group.edges.front().edge()) +
                             " and those it meets go round one another in a ring: none can be"
                             " rounded first. Round them in several goes";
            return passes;
        }
        for (std::size_t c = 0; c < chains.size(); ++c) {
            for (const Taken& one : chains[c].edges) byLevel[level[c]].push_back(one);
        }
    }
    for (auto& [level, edges] : byLevel) {
        std::sort(edges.begin(), edges.end(),
                  [](const Taken& a, const Taken& b) { return a.place < b.place; });
        passes.all.push_back(std::move(edges));
    }
    if (passes.all.size() < 2) return passes;
    for (const std::vector<Taken>& pass : passes.all) {
        for (const Taken& one : pass) {
            if (one.stops.empty()) continue;
            passes.problem = "the edge " + nameOf(one.edge()) +
                             ", whose radius changes, is rounded along with some that go round one"
                             " another at a corner, which is not supported yet: round it first, or"
                             " last";
            return passes;
        }
    }
    return passes;
}

std::vector<Chosen> chosenOf(const std::vector<Taken>& edges) {
    std::vector<Chosen> chosen;
    chosen.reserve(edges.size());
    for (const Taken& one : edges) {
        const bool own = one.along == one.edge().halfEdge;
        chosen.push_back({one.edge().topoId, own ? one.size : Sizes{one.size[1], one.size[0]},
                          own ? one.stops : turned(one.stops), one.name, one.followed,
                          one.fromItsEnd});
    }
    return chosen;
}

Again chosenAgain(const std::vector<Taken>& edges, const topo::Solid& after) {
    Again again;
    std::map<std::string, const topo::Edge*> byName;
    for (const topo::Edge& edge : after.edges()) {
        if (edge.alive && edge.exactCurve != nullptr) byName.emplace(edge.topoId.tag(), &edge);
    }
    again.edges = chosenOf(edges);
    for (std::size_t k = 0; k < edges.size(); ++k) {
        const topo::Edge& was = edges[k].edge();
        const std::string& name = was.topoId.tag();
        const std::string piece = name + "/piece:";
        const auto pieces = byName.lower_bound(piece);
        const bool inPieces = pieces != byName.end() && pieces->first.rfind(piece, 0) == 0;
        const auto found = byName.find(name);
        if (inPieces || found == byName.end()) {
            again.problem = "the edge " + nameOf(was) + (inPieces ? " is in pieces" : " is gone") +
                            " once those it goes round are rounded";
            return again;
        }
        const topo::Edge& is = *found->second;
        const double middle = 0.5 * (is.curveStart + is.curveEnd);
        const Vec3 now =
            is.exactCurve->derivatives(middle).d1 * (is.curveEnd < is.curveStart ? -1.0 : 1.0);
        const double there = was.exactCurve->closestParameter(is.exactCurve->evaluate(middle));
        const Vec3 then =
            was.exactCurve->derivatives(there).d1 * (was.curveEnd < was.curveStart ? -1.0 : 1.0);
        if (now.dot(then) < 0.0) std::swap(again.edges[k].size[0], again.edges[k].size[1]);
    }
    return again;
}

std::vector<Cornered> cornersInOrder(const std::vector<Group>& groups,
                                     const math::BoundingBox& bounds) {
    std::vector<Cornered> corners;
    for (const Group& group : groups) {
        const std::vector<Chain> chains = chainsOf(group);
        for (const auto& [corner, ends] : endsOf(chains)) {
            if (ends.size() < 3) continue;
            Cornered& one = corners.emplace_back();
            one.at = corner->point;
            for (const ChainEnd& end : ends) one.edges.insert(end.one->name);
        }
    }
    // Two in one place come in the order of their edges, for the others are by where they lie.
    std::sort(corners.begin(), corners.end(),
              [](const Cornered& a, const Cornered& b) { return a.edges < b.edges; });
    const Vec3 size = bounds.max() - bounds.min();
    std::vector<Place> places;
    places.reserve(corners.size());
    for (const Cornered& corner : corners) {
        const Vec3 at = corner.at - bounds.min();
        const auto cells = [](double x, double width) {
            return width > 0.0 ? x / width * kCells : 0.0;
        };
        places.push_back({cells(at.x, size.x), cells(at.y, size.y), cells(at.z, size.z)});
    }
    std::vector<Cornered> ordered;
    ordered.reserve(corners.size());
    for (const std::size_t k : inOrder(places)) ordered.push_back(std::move(corners[k]));
    return ordered;
}

std::map<const topo::Vertex*, std::size_t> numbered(const std::vector<Group>& groups,
                                                    const std::vector<Cornered>& corners,
                                                    const math::ModelTolerance& tolerance) {
    std::map<const topo::Vertex*, std::size_t> numbers;
    if (corners.empty()) return numbers;
    for (const Group& group : groups) {
        const std::vector<Chain> chains = chainsOf(group);
        for (const auto& [corner, ends] : endsOf(chains)) {
            for (std::size_t k = 0; k < corners.size(); ++k) {
                if (corner->point.distanceTo(corners[k].at) <= tolerance.linear &&
                    corners[k].edges.count(ends.front().one->name) != 0) {
                    numbers[corner] = k;
                }
            }
        }
    }
    return numbers;
}

}  // namespace hz::model::exact
