#include "Order.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "../exactboolean/Split.h"
#include "Corner.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// Where along an edge what is left of it is looked for, from its middle out.
constexpr std::array<double, 7> kLookAt = {0.5, 0.375, 0.625, 0.25, 0.75, 0.125, 0.875};
/// A place in order is told from the next by more than this part of the whole (Place).
constexpr double kCells = 1e6;

/// One of some chains and one of its ends.
struct ChainEnd {
    std::size_t chain = 0;
    Arrival arrival;
};

std::map<const topo::Vertex*, std::vector<ChainEnd>> endsOf(const std::vector<Chain>& chains) {
    std::map<const topo::Vertex*, std::vector<ChainEnd>> ends;
    for (std::size_t c = 0; c < chains.size(); ++c) {
        if (chains[c].closes) continue;
        ends[chains[c].start()].push_back({c, {chains[c].edges.front().along, true, nullptr}});
        ends[chains[c].end()].push_back({c, {chains[c].edges.back().along, false, nullptr}});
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

Again chosenAgain(const std::vector<Taken>& edges, const topo::Solid& after,
                  const math::ModelTolerance& tolerance) {
    Again again;
    for (const Taken& one : edges) {
        const topo::Edge& was = one.edge();
        const auto at = [&](double part) {
            return was.curveStart + part * (was.curveEnd - was.curveStart);
        };
        const topo::Edge* is = nullptr;
        double where = 0.0;
        for (const double part : kLookAt) {
            const Vec3 place = was.exactCurve->evaluate(at(part));
            for (const topo::Edge& edge : after.edges()) {
                if (is != nullptr) break;
                if (!edge.alive || edge.exactCurve == nullptr) continue;
                const geo::Curve3& curve = *edge.exactCurve;
                const double from = std::min(edge.curveStart, edge.curveEnd);
                const double to = std::max(edge.curveStart, edge.curveEnd);
                double t = curve.closestParameter(place);
                if (curve.periodic()) {
                    t = intoWindow(t, from, curve.range().max - curve.range().min);
                }
                if (t < from || t > to ||
                    curve.evaluate(t).distanceTo(place) >
                        reachOf(tolerance, edge.tolerance, was.tolerance)) {
                    continue;
                }
                is = &edge;
                where = t;
            }
            if (is == nullptr) continue;
            const Vec3 now = is->exactCurve->derivatives(where).d1 *
                             (is->curveEnd < is->curveStart ? -1.0 : 1.0);
            const Vec3 then = was.exactCurve->derivatives(at(part)).d1 *
                              (was.curveEnd < was.curveStart ? -1.0 : 1.0);
            const bool ownWay = one.along == was.halfEdge;
            const bool turned = (now.dot(then) < 0.0) == ownWay;
            again.edges.push_back({is->topoId,
                                   turned ? Sizes{one.size[1], one.size[0]} : one.size,
                                   {},
                                   one.name,
                                   one.followed});
            break;
        }
        if (is == nullptr) {
            again.problem =
                "the edge " + nameOf(was) + " is gone once those it goes round are rounded";
            return again;
        }
    }
    return again;
}

std::vector<Vec3> cornersInOrder(const std::vector<Group>& groups,
                                 const math::BoundingBox& bounds) {
    std::vector<Vec3> corners;
    for (const Group& group : groups) {
        for (const auto& [corner, ends] : endsOf(chainsOf(group))) {
            if (ends.size() > 2) corners.push_back(corner->point);
        }
    }
    const Vec3 size = bounds.max() - bounds.min();
    std::vector<Place> places;
    places.reserve(corners.size());
    for (const Vec3& corner : corners) {
        const Vec3 at = corner - bounds.min();
        const auto cells = [](double x, double width) {
            return width > 0.0 ? x / width * kCells : 0.0;
        };
        places.push_back({cells(at.x, size.x), cells(at.y, size.y), cells(at.z, size.z)});
    }
    std::vector<Vec3> ordered;
    ordered.reserve(corners.size());
    for (const std::size_t k : inOrder(places)) ordered.push_back(corners[k]);
    return ordered;
}

std::map<const topo::Vertex*, std::size_t> numbered(const topo::Solid& part,
                                                    const std::vector<Vec3>& corners,
                                                    const math::ModelTolerance& tolerance) {
    std::map<const topo::Vertex*, std::size_t> numbers;
    for (const topo::Vertex& vertex : part.vertices()) {
        if (!vertex.alive) continue;
        for (std::size_t k = 0; k < corners.size(); ++k) {
            if (vertex.point.distanceTo(corners[k]) <= tolerance.linear) numbers[&vertex] = k;
        }
    }
    return numbers;
}

}  // namespace hz::model::exact
