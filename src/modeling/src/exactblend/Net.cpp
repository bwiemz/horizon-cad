#include "Net.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

#include "../exactboolean/Operand.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How many places of an edge are kept: of a straight one, of one that turns, and of one with no
/// closed form.
constexpr int kStraight = 2;
constexpr int kRound = 8;
constexpr int kFitted = 16;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

bool isSeam(const topo::HalfEdge& h) {
    return h.twin->face == h.face;
}

/// The half-edge that follows @p h round its face when that has no seams.
const topo::HalfEdge* after(const topo::HalfEdge& h) {
    const topo::HalfEdge* next = h.next;
    while (isSeam(*next)) next = next->twin->next;
    return next;
}

int stepsOf(const geo::Curve3& curve) {
    switch (curve.kind()) {
        case geo::CurveKind::Line:
            return kStraight;
        case geo::CurveKind::Circle:
        case geo::CurveKind::Ellipse:
            return kRound;
        case geo::CurveKind::Nurbs:
        case geo::CurveKind::Intersection:
            break;
    }
    return kFitted;
}

/// Where @p part of the way along @p h it is on its face, about: a course goes at its own pace.
Vec2 onFace(const topo::HalfEdge& h, double part) {
    if (!h.pcurve) return {};
    return h.pcurve->evaluate(h.pcurveStart + part * (h.pcurveEnd - h.pcurveStart));
}

std::vector<Net::Place> placesOf(const topo::HalfEdge& h) {
    const topo::Edge& edge = *h.edge;
    const bool own = edge.halfEdge == &h;
    const double from = own ? edge.curveStart : edge.curveEnd;
    const double to = own ? edge.curveEnd : edge.curveStart;
    const int steps = stepsOf(*edge.exactCurve);
    std::vector<Net::Place> places;
    for (int i = 0; i <= steps; ++i) {
        const double part = static_cast<double>(i) / steps;
        places.push_back({edge.exactCurve->evaluate(from + part * (to - from)),
                          {onFace(h, part), onFace(*h.twin, 1.0 - part)}});
    }
    return places;
}

/// @p edge as it is the other way round.
Net::Edge back(Net::Edge edge) {
    std::swap(edge.from, edge.to);
    std::swap(edge.faces[0], edge.faces[1]);
    std::reverse(edge.was.begin(), edge.was.end());
    for (const topo::HalfEdge*& h : edge.was) h = h->twin;
    std::reverse(edge.places.begin(), edge.places.end());
    for (Net::Place& place : edge.places) std::swap(place.on[0], place.on[1]);
    return edge;
}

/// Whether @p a and @p b are stretches of one curve.
bool isOneCurve(const topo::Edge& a, const topo::Edge& b) {
    if (a.exactCurve == b.exactCurve) return true;
    const geo::Curve3& one = *a.exactCurve;
    const geo::Curve3& two = *b.exactCurve;
    if (one.kind() != two.kind()) return false;
    const double close = 1e-9;
    if (one.kind() == geo::CurveKind::Line) return true;  // they are in one plane and meet
    if (one.kind() == geo::CurveKind::Circle) {
        const auto& first = static_cast<const geo::CircleCurve&>(one);
        const auto& second = static_cast<const geo::CircleCurve&>(two);
        const double size = first.radius();
        return std::abs(first.radius() - second.radius()) <= close * size &&
               first.frame().origin.distanceTo(second.frame().origin) <= close * size &&
               std::abs(first.frame().z.dot(second.frame().z)) >= 1.0 - close;
    }
    // Two parts of where one surface crosses another.
    return one.kind() == geo::CurveKind::Intersection;
}

}  // namespace

std::vector<int> Net::ends() const {
    std::vector<int> count(corners.size(), 0);
    for (const Edge& edge : edges) {
        if (!edge.alive) continue;
        ++count[at(edge.from)];
        ++count[at(edge.to)];
    }
    return count;
}

std::pair<const std::vector<Net::Way>*, std::size_t> Net::find(const Way& way) const {
    for (const std::vector<Way>& loop : face(faceOf(way)).loops) {
        for (std::size_t i = 0; i < loop.size(); ++i) {
            if (loop[i].edge == way.edge && loop[i].forward == way.forward) return {&loop, i};
        }
    }
    return {nullptr, 0};
}

std::pair<std::vector<Net::Way>*, std::size_t> Net::find(const Way& way) {
    const auto [loop, i] = std::as_const(*this).find(way);
    return {const_cast<std::vector<Way>*>(loop), i};
}

void Net::replace(std::vector<Way>& loop, std::size_t first, std::size_t count,
                  const std::vector<Way>& with) {
    std::rotate(loop.begin(), loop.begin() + static_cast<std::ptrdiff_t>(first), loop.end());
    loop.erase(loop.begin(), loop.begin() + static_cast<std::ptrdiff_t>(count));
    loop.insert(loop.begin(), with.begin(), with.end());
}

void Net::unite(int kept, int gone) {
    if (kept == gone) return;
    for (Edge& edge : edges) {
        if (edge.from == gone) edge.from = kept;
        if (edge.to == gone) edge.to = kept;
    }
    Corner& to = corners[at(kept)];
    Corner& from = corners[at(gone)];
    to.on.insert(from.on.begin(), from.on.end());
    to.was = (to.was + from.was) * 0.5;
    if (to.instead < 0) to.instead = from.instead;
    from.alive = false;
}

void Net::collapse(int edge) {
    Edge& gone = edges[at(edge)];
    if (!gone.alive) return;
    for (const bool forward : {true, false}) {
        const auto [loop, i] = find({edge, forward});
        if (loop != nullptr) loop->erase(loop->begin() + static_cast<std::ptrdiff_t>(i));
    }
    gone.alive = false;
    unite(gone.from, gone.to);
}

std::string Net::close(int number) {
    Face& gone = face(number);
    std::vector<std::vector<Way>> loops = gone.loops;
    loops.erase(std::remove_if(loops.begin(), loops.end(),
                               [](const std::vector<Way>& loop) { return loop.empty(); }),
                loops.end());
    gone.alive = false;
    gone.loops.clear();
    if (loops.empty()) return {};
    // Its two sides, each a run of edges with one face beyond.
    std::array<std::vector<Way>, 2> sides;
    if (loops.size() == 2) {
        sides = {loops[0], loops[1]};
    } else if (loops.size() == 1) {
        std::vector<Way>& loop = loops.front();
        const auto isTurn = [&](std::size_t i) {
            return beyond(loop[i]) != beyond(loop[(i + loop.size() - 1) % loop.size()]);
        };
        std::vector<std::size_t> turns;
        for (std::size_t i = 0; i < loop.size(); ++i) {
            if (isTurn(i)) turns.push_back(i);
        }
        if (turns.size() != 2) return "more than two faces lie beside it";
        for (std::size_t i = turns[0]; i < turns[1]; ++i) sides[0].push_back(loop[i]);
        for (std::size_t i = turns[1]; i < turns[0] + loop.size(); ++i) {
            sides[1].push_back(loop[i % loop.size()]);
        }
    } else {
        return "it has a hole";
    }
    for (const std::vector<Way>& side : sides) {
        if (std::any_of(side.begin(), side.end(),
                        [&](const Way& way) { return beyond(way) != beyond(side.front()); })) {
            return "more than two faces lie beside it";
        }
    }
    const std::array<int, 2> beside = {beyond(sides[0].front()), beyond(sides[1].front())};
    if (beside[0] == beside[1]) return "one face lies on both sides of it";

    // The one edge in their place, the way the first side's face goes along it.
    Edge made;
    made.faces = beside;
    made.instead = number;
    made.from = end(sides[0].back());
    made.to = start(sides[0].front());
    if (loops.size() == 2) made.to = made.from;
    std::array<std::vector<Place>, 2> places;
    for (const std::size_t side : {0U, 1U}) {
        for (const Way& way : sides[side]) {
            const Edge& each = edge(way);
            const Edge along = way.forward ? back(each) : each;  // as its own face goes along it
            places[side].insert(places[side].begin(), along.places.begin(), along.places.end());
        }
    }
    for (const Place& place : places[0]) {
        const auto nearest = std::min_element(
            places[1].begin(), places[1].end(), [&](const Place& a, const Place& b) {
                return a.at.distanceTo(place.at) < b.at.distanceTo(place.at);
            });
        made.places.push_back({(place.at + nearest->at) * 0.5, {place.on[0], nearest->on[0]}});
    }
    const int number2 = static_cast<int>(edges.size());
    edges.push_back(std::move(made));
    for (const std::size_t side : {0U, 1U}) {
        const std::vector<Way>& ways = sides[side];
        const auto [loop, i] = find(ways.back().back());
        if (loop == nullptr) return "its border is not whole";
        replace(*loop, i, ways.size(), {{number2, side == 0}});
        for (const Way& way : ways) edges[at(way.edge)].alive = false;
    }
    // What was between two of a side's edges is a corner no more.
    const std::vector<int> left = ends();
    for (std::size_t i = 0; i < corners.size(); ++i) corners[i].alive = left[i] > 0;
    return {};
}

bool Net::closeToPoint(int number) {
    Face& gone = face(number);
    std::vector<Way> loop;
    for (const std::vector<Way>& each : gone.loops) {
        if (each.empty()) continue;
        if (!loop.empty()) return false;
        loop = each;
    }
    if (loop.empty() || std::any_of(loop.begin(), loop.end(), [&](const Way& way) {
            return beyond(way) != beyond(loop.front());
        })) {
        return false;
    }
    for (const Way& way : loop) collapse(way.edge);
    corners[at(end(loop.front()))].instead = number;
    gone.alive = false;
    gone.loops.clear();
    return true;
}

int Net::open(int number, int side) {
    const auto keeper = static_cast<std::size_t>(side);
    const auto other = 1U - keeper;
    const int made = static_cast<int>(faces.size());
    faces.emplace_back();
    const Edge was = edges[at(number)];
    const int inner = static_cast<int>(edges.size());
    edges.push_back(was);
    edges[at(number)].faces[other] = made;
    edges[at(number)].smooth = false;
    edges[at(inner)].faces[keeper] = made;
    edges[at(inner)].smooth = false;
    // The other face's border goes along the new edge, and the new face's along both.
    const Way old{number, other == 0};
    for (std::vector<Way>& loop : face(was.faces[other]).loops) {
        for (Way& way : loop) {
            if (way.edge == old.edge && way.forward == old.forward) way.edge = inner;
        }
    }
    const Way outside{number, other == 0};
    const Way inside{inner, keeper == 0};
    if (was.closes() && ends()[at(was.from)] == 4) {  // it is a ring, and is there twice
        corners.push_back(corners[at(was.from)]);
        edges[at(inner)].from = edges[at(inner)].to = static_cast<int>(corners.size()) - 1;
        face(made).loops = {{outside}, {inside}};
        return made;
    }
    // At each end the corner is two, one on either side of the new face, with an edge between
    // those: the new face's with the one that is on the far side of the keeper's next edge there.
    std::array<int, 2> across = {};
    for (const bool atEnd : {false, true}) {
        const Way keepers{number, keeper == 0};
        const auto [loop, i] = find(keepers);
        const std::size_t count = loop->size();
        const bool next = keepers.forward == atEnd;  // the keeper's border goes on from there
        const Way beside = (*loop)[next ? (i + 1) % count : (i + count - 1) % count];
        const int corner = atEnd ? was.to : was.from;
        const int apart = static_cast<int>(corners.size());
        corners.push_back(corners[at(corner)]);
        for (std::size_t e = 0; e < edges.size(); ++e) {
            const int each = static_cast<int>(e);
            if (!edges[e].alive || each == number || each == beside.edge) continue;
            if (each == inner) {
                (atEnd ? edges[e].to : edges[e].from) = apart;
                continue;
            }
            if (edges[e].from == corner) edges[e].from = apart;
            if (edges[e].to == corner) edges[e].to = apart;
        }
        // Between the new face and the one beyond the keeper's next edge.
        const int far = beyond(beside);
        Edge link;
        link.from = corner;
        link.to = apart;
        // The new face's border runs along `outside`, against the keeper's, then in from where
        // that starts, along `inside`, and out again.
        const bool goesIn = !next;
        link.faces = goesIn ? std::array<int, 2>{made, far} : std::array<int, 2>{far, made};
        const Vec3 here = corners[at(corner)].was;
        link.places.assign(2, {here, {Vec2(), Vec2()}});
        link.isLink = true;
        const int number3 = static_cast<int>(edges.size());
        edges.push_back(std::move(link));
        across[goesIn ? 0 : 1] = number3;
        // In that face's border it is between the keeper's next edge and what came after.
        const auto [round, j] = find(beside.back());
        const Way farther{number3, !goesIn};
        const std::size_t place = next ? j + 1 : j;
        round->insert(round->begin() + static_cast<std::ptrdiff_t>(place), farther);
    }
    face(made).loops = {{outside, {across[0], true}, inside, {across[1], false}}};
    return made;
}

std::vector<Net::Way> Net::star(int corner) const {
    std::vector<Way> all;
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (!edges[e].alive) continue;
        if (edges[e].from == corner) all.push_back({static_cast<int>(e), true});
        if (edges[e].to == corner) all.push_back({static_cast<int>(e), false});
    }
    std::vector<Way> round;
    if (all.empty()) return round;
    Way way = all.front();
    do {
        round.push_back(way);
        const auto [loop, i] = find(way.back());
        if (loop == nullptr) return {};
        way = (*loop)[(i + 1) % loop->size()];
    } while (round.size() < all.size() &&
             (way.edge != all.front().edge || way.forward != all.front().forward));
    if (round.size() != all.size()) round.clear();
    return round;
}

void Net::split(int corner, const std::vector<Way>& ways,
                const std::vector<std::array<int, 3>>& triangles) {
    const int count = static_cast<int>(ways.size());
    std::vector<int> around;  // the face whose border each way is in
    around.reserve(ways.size());
    for (const Way& way : ways) around.push_back(faceOf(way));
    std::vector<int> made;
    for (std::size_t i = 0; i < triangles.size(); ++i) {
        made.push_back(static_cast<int>(corners.size()));
        corners.push_back(corners[at(corner)]);
    }
    corners[at(corner)].alive = false;
    // The corner of the triangle with the side from a to b, its third one between them or not.
    const auto cornerBy = [&](int a, int b, bool between) {
        for (std::size_t i = 0; i < triangles.size(); ++i) {
            const auto& t = triangles[i];
            if (std::count(t.begin(), t.end(), a) == 0 || std::count(t.begin(), t.end(), b) == 0) {
                continue;
            }
            const int third = t[0] + t[1] + t[2] - a - b;
            if ((third > a && third < b) == between) return made[i];
        }
        return -1;
    };
    // Each way starts at that of its face and the next one.
    for (int i = 0; i < count; ++i) {
        const Way& way = ways[at(i)];
        const int from = i + 1 < count ? cornerBy(i, i + 1, false) : cornerBy(0, i, true);
        (way.forward ? edges[at(way.edge)].from : edges[at(way.edge)].to) = from;
    }
    const Vec3 here = corners[at(corner)].was;
    std::map<std::pair<int, int>, int> links;
    for (const auto& t : triangles) {
        for (const auto& [a, b] : {std::pair(t[0], t[1]), {t[1], t[2]}, {t[0], t[2]}}) {
            if (b == a + 1 || (a == 0 && b == count - 1)) continue;
            const auto [found, isNew] =
                links.emplace(std::pair(a, b), static_cast<int>(edges.size()));
            if (!isNew) continue;
            Edge link;
            link.from = cornerBy(a, b, false);
            link.to = cornerBy(a, b, true);
            link.faces = {around[at(a)], around[at(b)]};
            link.places.assign(2, {here, {Vec2(), Vec2()}});
            link.isLink = true;
            link.instead = corners[at(corner)].instead;
            edges.push_back(std::move(link));
        }
    }
    for (const int c : made) corners[at(c)].instead = -1;
    // In a face's border its links come between the way in and the way out, in the order of the
    // triangles round it, from the one on the side of the face before it.
    for (int i = 0; i < count; ++i) {
        std::vector<Way> own;
        for (int k = 1; k < count; ++k) {
            const int j = (i - k + count) % count;
            const auto found = links.find({std::min(i, j), std::max(i, j)});
            if (found != links.end()) own.push_back({found->second, i < j});
        }
        const auto [loop, before] = find(ways[at((i - 1 + count) % count)].back());
        loop->insert(loop->begin() + static_cast<std::ptrdiff_t>(before) + 1, own.begin(),
                     own.end());
    }
}

void Net::join() {
    const std::vector<int> count = ends();
    for (std::size_t c = 0; c < corners.size(); ++c) {
        if (!corners[c].alive || count[c] != 2) continue;
        const int corner = static_cast<int>(c);
        std::vector<int> there;
        for (std::size_t e = 0; e < edges.size(); ++e) {
            if (edges[e].alive && (edges[e].from == corner || edges[e].to == corner)) {
                there.push_back(static_cast<int>(e));
            }
        }
        if (there.size() != 2) continue;  // one that closes
        Edge& first = edges[at(there[0])];
        const Edge& other = edges[at(there[1])];
        const bool runsOn = first.to == corner;
        // As it goes on from the first, or into it.
        const Edge second = (runsOn ? other.from : other.to) == corner ? other : back(other);
        if (second.faces != first.faces || second.smooth != first.smooth || first.was.empty() ||
            second.was.empty() ||
            !isOneCurve(*first.was.front()->edge, *second.was.front()->edge)) {
            continue;
        }
        for (const bool forward : {true, false}) {
            for (std::vector<Way>& loop : face(first.faces[forward ? 0 : 1]).loops) {
                loop.erase(std::remove_if(loop.begin(), loop.end(),
                                          [&](const Way& way) { return way.edge == there[1]; }),
                           loop.end());
            }
        }
        edges[at(there[1])].alive = false;
        corners[c].alive = false;
        Edge joined = runsOn ? first : second;
        const Edge& rest = runsOn ? second : first;
        joined.to = rest.to;
        joined.was.insert(joined.was.end(), rest.was.begin(), rest.was.end());
        joined.places.insert(joined.places.end(), rest.places.begin() + 1, rest.places.end());
        first = std::move(joined);
    }
}

Net netOf(const std::vector<const topo::Face*>& faces) {
    Net net;
    std::map<const topo::Face*, int> number;
    for (const topo::Face* face : faces) {
        number[face] = static_cast<int>(net.faces.size());
        net.faces.push_back({face, {}, true});
    }
    std::map<const topo::Vertex*, int> corners;
    const auto cornerOf = [&](const topo::Vertex* v) {
        const auto [found, isNew] = corners.emplace(v, static_cast<int>(net.corners.size()));
        if (isNew) net.corners.push_back({v->point, {}, true});
        return found->second;
    };
    std::map<const topo::Edge*, int> edges;
    for (const topo::Face* face : faces) {
        std::set<const topo::HalfEdge*> walked;
        const auto walk = [&](const topo::Wire* wire) {
            if (wire == nullptr) return;
            const topo::HalfEdge* h = wire->halfEdge;
            do {
                if (!isSeam(*h) && walked.count(h) == 0) {
                    std::vector<Net::Way> loop;
                    for (const topo::HalfEdge* g = h; walked.insert(g).second; g = after(*g)) {
                        const auto [found, isNew] =
                            edges.emplace(g->edge, static_cast<int>(net.edges.size()));
                        if (isNew) {
                            net.edges.push_back({cornerOf(g->origin),
                                                 cornerOf(g->twin->origin),
                                                 {number.at(face), number.at(g->twin->face)},
                                                 {g},
                                                 placesOf(*g),
                                                 isSmooth(*g->edge),
                                                 true});
                        }
                        loop.push_back({found->second, isNew});
                        net.corners[at(cornerOf(g->origin))].on.emplace(number.at(face),
                                                                        onFace(*g, 0.0));
                    }
                    net.faces[at(number.at(face))].loops.push_back(std::move(loop));
                }
                h = h->next;
            } while (h != wire->halfEdge);
        };
        walk(face->outerLoop);
        for (const topo::Wire* wire : face->innerLoops) walk(wire);
    }
    net.join();
    return net;
}

}  // namespace hz::model::exact
