#include "Imprint.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <numeric>
#include <optional>
#include <utility>

#include "Probe.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec2;
using math::Vec3;

namespace {

/// A shared vertex on an edge, and where along the edge's curve.
struct Mark {
    double t = 0.0;
    int vertex = -1;
};

/// Two edges running together: the first solid's edge @c a over @c onA, the second's @c b.
struct Together {
    int a = 0, b = 0;
    geo::Interval onA, onB;
};

/// An edge lying on a surface over a stretch of its curve.
struct Along {
    int solid = kFirst;  ///< whose edge it is; the face is the other's
    int edge = 0;
    std::size_t face = 0;
    geo::Interval on;
};

/// How many places along a stretch are looked at to tell whether it keeps close to something.
constexpr int kStretchSamples = 7;

/// Thrown out of the search with what stopped it; imprint() catches it.
struct Refusal {
    std::string why;
};

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

class Imprinter {
public:
    Imprinter(const Operand& a, const Operand& b, const math::ModelTolerance& tolerance,
              Imprint& out)
        : operand_{&a, &b},
          tolerance_(tolerance),
          growth_(topo::exactExtent(std::vector<const topo::Solid*>{a.solid, b.solid})),
          out_(out) {}

    void run() {
        joinCorners();
        cornersOnEdges();
        edgesWithEdges();
        cornersInFaces();
        edgesWithFaces();
        cutEdges();
        shareEdges();
        layAlongFaces();
        gather();
    }

private:
    const Operand& solid(int s) const { return *operand_[at(s)]; }
    const EdgeDomain& edge(int s, int e) const { return solid(s).edges[at(e)]; }
    const FaceDomain& face(int s, std::size_t f) const { return solid(s).faces[f]; }
    static const geo::Curve3& curve(const EdgeDomain& e) { return *e.edge->exactCurve; }

    std::string edgeName(int s, int e) const { return "edge " + nameOf(*edge(s, e).edge); }
    std::string faceName(int s, std::size_t f) const { return "face " + nameOf(*face(s, f).face); }

    // --- Vertices -------------------------------------------------------------------------

    int addVertex(const Vec3& point, double tolerance) {
        if (!isFinite(point)) throw Refusal{"a place where they meet is not finite"};
        const int made = static_cast<int>(out_.vertices.size());
        out_.vertices.push_back({point, tolerance});
        BoundingBox box;
        box.expand(point);
        near_.insert(made, box);
        widest_ = std::max(widest_, tolerance);
        return made;
    }

    /// Grows vertex @p v to reach @p distance.
    void grow(int v, double distance) {
        SharedVertex& vertex = out_.vertices[at(v)];
        if (distance <= vertex.tolerance) return;
        if (distance > tolerance_.linear && distance > growth_.limit) {
            throw Refusal{"what meets near " + placeOf(vertex.point) +
                          " stands too far apart to be one corner"};
        }
        vertex.tolerance = distance;
        widest_ = std::max(widest_, distance);
    }

    /// The shared vertex nearest @p point within reach of it and @p own; -1 where there is none.
    int vertexNear(const Vec3& point, double own) const {
        BoundingBox box;
        box.expand(point);
        int nearest = -1;
        double least = 0.0;
        for (const int v : near_.query(grown(box, reachOf(tolerance_, own, widest_)))) {
            const SharedVertex& vertex = out_.vertices[at(v)];
            const double distance = (vertex.point - point).length();
            if (distance > reachOf(tolerance_, own, vertex.tolerance)) continue;
            if (nearest < 0 || distance < least || (distance == least && v < nearest)) {
                nearest = v;
                least = distance;
            }
        }
        return nearest;
    }

    /// Every corner of both solids as a shared vertex, those in one place as one.
    void joinCorners() {
        std::vector<const topo::Vertex*> corners;
        for (const Operand* o : operand_) {
            corners.insert(corners.end(), o->vertices.begin(), o->vertices.end());
        }
        std::vector<int> root(corners.size());
        std::iota(root.begin(), root.end(), 0);
        const auto find = [&](int i) {
            while (root[at(i)] != i) i = root[at(i)] = root[at(root[at(i)])];
            return i;
        };
        std::vector<std::pair<int, BoundingBox>> entries;
        double widest = 0.0;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            BoundingBox box;
            box.expand(corners[i]->point);
            entries.emplace_back(static_cast<int>(i), box);
            widest = std::max(widest, corners[i]->tolerance);
        }
        math::RTree<int> index;
        index.load(entries);
        for (const auto& [i, box] : entries) {
            const topo::Vertex& v = *corners[at(i)];
            for (const int j : index.query(grown(box, reachOf(tolerance_, v.tolerance, widest)))) {
                const topo::Vertex& w = *corners[at(j)];
                if (j <= i ||
                    (v.point - w.point).length() > reachOf(tolerance_, v.tolerance, w.tolerance)) {
                    continue;
                }
                // The lowest number stands for them all, so that the order they are met in does
                // not matter.
                const int p = find(i);
                const int q = find(j);
                root[at(std::max(p, q))] = std::min(p, q);
            }
        }
        std::vector<int> made(corners.size(), -1);
        std::size_t next = 0;
        for (const int s : {kFirst, kSecond}) {
            for (std::size_t k = 0; k < solid(s).vertices.size(); ++k, ++next) {
                const topo::Vertex& v = *corners[next];
                const std::size_t first = at(find(static_cast<int>(next)));
                if (made[first] < 0) made[first] = addVertex(v.point, v.tolerance);
                const int shared = made[first];
                if (first != next) {
                    const double apart = (v.point - out_.vertices[at(shared)].point).length();
                    grow(shared, apart + (v.tolerance > tolerance_.linear ? v.tolerance : 0.0));
                }
                out_.vertexOf[at(s)].push_back(shared);
            }
        }
        for (const int s : {kFirst, kSecond}) {
            const Operand& o = solid(s);
            marks_[at(s)].resize(o.edges.size());
            insideOf_[at(s)].resize(o.faces.size());
            std::vector<std::pair<const topo::Vertex*, int>> shared;
            for (std::size_t k = 0; k < o.vertices.size(); ++k) {
                shared.emplace_back(o.vertices[k], out_.vertexOf[at(s)][k]);
            }
            std::sort(shared.begin(), shared.end());
            const auto sharedOf = [&](const topo::Vertex* v) {
                return std::lower_bound(shared.begin(), shared.end(), std::make_pair(v, -1))
                    ->second;
            };
            for (std::size_t e = 0; e < o.edges.size(); ++e) {
                const EdgeDomain& domain = o.edges[e];
                const int lo = sharedOf(domain.atLo);
                const int hi = sharedOf(domain.atHi);
                const int number = static_cast<int>(e);
                if (domain.atLo != domain.atHi && lo == hi) {
                    throw Refusal{"the two corners of " + edgeName(s, number) +
                                  " are in one place, near " +
                                  placeOf(out_.vertices[at(lo)].point)};
                }
                marks_[at(s)][e] = {{domain.lo, lo}, {domain.hi, hi}};
                grow(lo, distanceAt(domain, domain.lo, lo));
                grow(hi, distanceAt(domain, domain.hi, hi));
            }
        }
    }

    double distanceAt(const EdgeDomain& e, double t, int v) const {
        return (curve(e).evaluate(t) - out_.vertices[at(v)].point).length();
    }

    // --- Marks ----------------------------------------------------------------------------

    /// Whether @p e between @p t0 and @p t1 keeps within @p reach of what @p distance measures
    /// to.
    template <typename Distance>
    static bool keepsNear(const EdgeDomain& e, double t0, double t1, double reach,
                          const Distance& distance) {
        for (int i = 1; i <= kStretchSamples; ++i) {
            const double t = t0 + (t1 - t0) * i / (kStretchSamples + 1);
            if (!(distance(curve(e).evaluate(t)) <= reach)) return false;
        }
        return true;
    }

    /// Whether vertex @p v is on edge @p e of solid @p s already, at a mark next to @p t: the
    /// whole stretch between the two is within the vertex's reach.
    bool markedNear(int s, int e, double t, int v) const {
        const EdgeDomain& domain = edge(s, e);
        const SharedVertex& vertex = out_.vertices[at(v)];
        const double reach = reachOf(tolerance_, domain.edge->tolerance, vertex.tolerance);
        for (const Mark& m : marks_[at(s)][at(e)]) {
            if (m.vertex != v) continue;
            if (m.t == t || keepsNear(domain, m.t, t, reach,
                                      [&](const Vec3& p) { return (p - vertex.point).length(); })) {
                return true;
            }
        }
        return false;
    }

    /// Puts vertex @p v on edge @p e of solid @p s at @p t, where it is not there already.
    void mark(int s, int e, double t, int v) {
        if (markedNear(s, e, t, v)) return;
        grow(v, distanceAt(edge(s, e), t, v));
        marks_[at(s)][at(e)].push_back({t, v});
    }

    void putInside(int s, std::size_t f, int v) {
        std::vector<int>& inside = insideOf_[at(s)][f];
        if (std::find(inside.begin(), inside.end(), v) == inside.end()) inside.push_back(v);
    }

    /// Each vertex that a corner of solid @p s is, once where several are.
    template <typename F>
    void eachCornerOf(int s, const F& f) const {
        std::vector<int> own = out_.vertexOf[at(s)];
        std::sort(own.begin(), own.end());
        own.erase(std::unique(own.begin(), own.end()), own.end());
        for (const int v : own) f(v);
    }

    // --- The five kinds of meeting --------------------------------------------------------

    void cornersOnEdges() {
        for (const int s : {kFirst, kSecond}) {
            const int other = 1 - s;
            eachCornerOf(s, [&](int v) {
                BoundingBox box;
                box.expand(out_.vertices[at(v)].point);
                for (const std::size_t e : nearEdges(other, box, out_.vertices[at(v)].tolerance)) {
                    const EdgeDomain& domain = solid(other).edges[e];
                    const Nearest nearest =
                        nearestOn(curve(domain), domain.lo, domain.hi, out_.vertices[at(v)].point);
                    if (nearest.distance <= reachOf(tolerance_, domain.edge->tolerance,
                                                    out_.vertices[at(v)].tolerance)) {
                        mark(other, static_cast<int>(e), nearest.t, v);
                    }
                }
            });
        }
    }

    std::vector<std::size_t> nearEdges(int s, const BoundingBox& box, double own) const {
        std::vector<std::size_t> found =
            solid(s).edgeIndex.query(grown(box, reachOf(tolerance_, own)));
        std::sort(found.begin(), found.end());
        return found;
    }
    std::vector<std::size_t> nearFaces(int s, const BoundingBox& box, double own) const {
        std::vector<std::size_t> found = solid(s).index.query(grown(box, reachOf(tolerance_, own)));
        std::sort(found.begin(), found.end());
        return found;
    }

    math::ModelTolerance within(double reach) const {
        math::ModelTolerance t = tolerance_;
        t.linear = reach;
        return t;
    }

    void edgesWithEdges() {
        const Operand& a = solid(kFirst);
        for (std::size_t i = 0; i < a.edges.size(); ++i) {
            const EdgeDomain& ea = a.edges[i];
            for (const std::size_t j : nearEdges(kSecond, ea.bounds, 0.0)) {
                const EdgeDomain& eb = solid(kSecond).edges[j];
                const double reach = reachOf(tolerance_, ea.edge->tolerance, eb.edge->tolerance);
                const auto met = geo::intersect::intersect(curve(ea), {ea.lo, ea.hi}, curve(eb),
                                                           {eb.lo, eb.hi}, within(reach));
                const int na = static_cast<int>(i);
                const int nb = static_cast<int>(j);
                if (!met.problem.empty()) {
                    throw Refusal{"where " + edgeName(kFirst, na) + " meets " +
                                  edgeName(kSecond, nb) + " could not be found: " + met.problem};
                }
                for (const auto& p : met.points) meet(na, p.tA, nb, p.tB, p.point, reach);
                for (const auto& o : met.overlaps) {
                    const bool same = o.sameDirection;
                    meet(na, o.onA.min, nb, same ? o.onB.min : o.onB.max,
                         curve(ea).evaluate(o.onA.min), reach);
                    meet(na, o.onA.max, nb, same ? o.onB.max : o.onB.min,
                         curve(ea).evaluate(o.onA.max), reach);
                    together_.push_back({na, nb, o.onA, o.onB});
                }
            }
        }
    }

    /// The edges @p a of the first solid and @p b of the second meet at @p point: one vertex on
    /// both.
    void meet(int a, double ta, int b, double tb, const Vec3& point, double reach) {
        const EdgeDomain& ea = edge(kFirst, a);
        const EdgeDomain& eb = edge(kSecond, b);
        // A vertex on both already, with the first edge within reach of the second all the way
        // from there: the same meeting.
        for (const Mark& m : marks_[at(kFirst)][at(a)]) {
            const auto& onB = marks_[at(kSecond)][at(b)];
            const auto twin = std::find_if(onB.begin(), onB.end(),
                                           [&](const Mark& n) { return n.vertex == m.vertex; });
            if (twin == onB.end()) continue;
            const double span = (point - out_.vertices[at(m.vertex)].point).length();
            if (span <= reachOf(tolerance_, reach, out_.vertices[at(m.vertex)].tolerance) ||
                keepsNear(ea, m.t, ta, reach, [&](const Vec3& p) {
                    return nearestOn(curve(eb), eb.lo, eb.hi, p).distance;
                })) {
                return;
            }
        }
        const double own = std::max(ea.edge->tolerance, eb.edge->tolerance);
        int v = vertexNear(point, own);
        if (v < 0) v = addVertex(point, 0.0);
        mark(kFirst, a, ta, v);
        mark(kSecond, b, tb, v);
    }

    /// The surface's point nearest @p point: its distance, and its (u, v) in @p uv.
    static double offSurface(const FaceDomain& f, const Vec3& point, Vec2& uv) {
        const geo::Surface& surface = *f.face->exactSurface;
        uv = surface.invert(point);
        return (surface.evaluate(uv.x, uv.y) - point).length();
    }

    /// The edge of face @p f of solid @p s that @p point is on, and where; none where it is on
    /// none of them.
    std::optional<std::pair<int, Nearest>> edgeAt(int s, std::size_t f, const Vec3& point,
                                                  double own) const {
        std::optional<std::pair<int, Nearest>> found;
        for (const int e : solid(s).edgesOf[f]) {
            const EdgeDomain& domain = edge(s, e);
            const double reach = reachOf(tolerance_, domain.edge->tolerance, own);
            if (!grown(domain.bounds, reach).contains(point)) continue;
            const Nearest nearest = nearestOn(curve(domain), domain.lo, domain.hi, point);
            if (nearest.distance > reach) continue;
            if (!found || nearest.distance < found->second.distance) found = {e, nearest};
        }
        return found;
    }

    void cornersInFaces() {
        for (const int s : {kFirst, kSecond}) {
            const int other = 1 - s;
            eachCornerOf(s, [&](int v) {
                const Vec3 point = out_.vertices[at(v)].point;
                BoundingBox box;
                box.expand(point);
                for (const std::size_t f : nearFaces(other, box, out_.vertices[at(v)].tolerance)) {
                    if (isOnEdgeOf(other, f, v)) continue;
                    Vec2 uv;
                    const double off = offSurface(face(other, f), point, uv);
                    const double own = out_.vertices[at(v)].tolerance;
                    if (off > reachOf(tolerance_, own)) continue;
                    settle(other, f, v, uv, off);
                }
            });
        }
    }

    /// Whether vertex @p v is on an edge of face @p f of solid @p s.
    bool isOnEdgeOf(int s, std::size_t f, int v) const {
        const std::vector<int>& edges = solid(s).edgesOf[f];
        return std::any_of(edges.begin(), edges.end(), [&](int e) {
            const auto& marks = marks_[at(s)][at(e)];
            return std::any_of(marks.begin(), marks.end(),
                               [&](const Mark& m) { return m.vertex == v; });
        });
    }

    /// Vertex @p v, @p off the surface of face @p f of solid @p s at @p uv, put inside the face or
    /// on the edge of it that it is at; false where it is outside the face.
    bool settle(int s, std::size_t f, int v, const Vec2& uv, double off) {
        const double own = out_.vertices[at(v)].tolerance;
        switch (pointInFace(face(s, f), uv, reachOf(tolerance_, own))) {
            case Where::Outside:
                return false;
            case Where::Inside:
                putInside(s, f, v);
                grow(v, off);
                return true;
            case Where::On:
                break;
        }
        if (const auto e = edgeAt(s, f, out_.vertices[at(v)].point, own)) {
            mark(s, e->first, e->second.t, v);
        } else {
            // At the edge as the surface has it, not as the edge's own curve does.
            putInside(s, f, v);
            grow(v, off);
        }
        return true;
    }

    void edgesWithFaces() {
        for (const int s : {kFirst, kSecond}) {
            const int other = 1 - s;
            for (std::size_t i = 0; i < solid(s).edges.size(); ++i) {
                const EdgeDomain& domain = solid(s).edges[i];
                const int number = static_cast<int>(i);
                for (const std::size_t f : nearFaces(other, domain.bounds, 0.0)) {
                    edgeWithFace(s, number, other, f);
                }
            }
        }
    }

    void edgeWithFace(int s, int e, int other, std::size_t f) {
        const EdgeDomain& domain = edge(s, e);
        const FaceDomain& on = face(other, f);
        const double reach = reachOf(tolerance_, domain.edge->tolerance);
        const auto met = geo::intersect::intersect(curve(domain), {domain.lo, domain.hi},
                                                   on.face->exactSurface, on.box, within(reach));
        if (!met.problem.empty()) {
            throw Refusal{"where " + edgeName(s, e) + " meets " + faceName(other, f) +
                          " could not be found: " + met.problem};
        }
        for (const auto& p : met.points) pass(s, e, other, f, p.t, p.point, p.uv, reach);
        for (const auto& o : met.overlaps) {
            along_.push_back({s, e, f, {o.t0, o.t1}});
            // Where the edge leaves the surface inside the face. Its own ends are corners already,
            // and at the border it met the border's edge.
            for (const double t : {o.t0, o.t1}) {
                if (t == domain.lo || t == domain.hi) continue;
                const Vec3 point = curve(domain).evaluate(t);
                Vec2 uv;
                offSurface(on, point, uv);
                if (pointInFace(on, uv, reach) != Where::Inside) continue;
                putThrough(s, e, other, f, t, point);
            }
        }
    }

    /// Edge @p e of solid @p s meets face @p f of solid @p other's surface at @p point: a vertex
    /// on both, where that is in the face.
    void pass(int s, int e, int other, std::size_t f, double t, const Vec3& point, const Vec2& uv,
              double reach) {
        const EdgeDomain& domain = edge(s, e);
        const FaceDomain& on = face(other, f);
        const Where where = pointInFace(on, uv, reach);
        if (where == Where::Outside) return;
        // A vertex on both already, with the edge within reach of the surface all the way from
        // there: the same meeting.
        for (const Mark& m : marks_[at(s)][at(e)]) {
            const std::vector<int>& inside = insideOf_[at(other)][f];
            if (std::find(inside.begin(), inside.end(), m.vertex) == inside.end() &&
                !isOnEdgeOf(other, f, m.vertex)) {
                continue;
            }
            const double span = (point - out_.vertices[at(m.vertex)].point).length();
            if (span <= reachOf(tolerance_, reach, out_.vertices[at(m.vertex)].tolerance) ||
                keepsNear(domain, m.t, t, reach, [&](const Vec3& p) {
                    Vec2 unused;
                    return offSurface(on, p, unused);
                })) {
                return;
            }
        }
        putThrough(s, e, other, f, t, point);
    }

    /// One vertex at @p point, on edge @p e of solid @p s at @p t and in face @p f of @p other.
    void putThrough(int s, int e, int other, std::size_t f, double t, const Vec3& point) {
        const FaceDomain& on = face(other, f);
        int v = vertexNear(point, edge(s, e).edge->tolerance);
        if (v < 0) v = addVertex(point, 0.0);
        mark(s, e, t, v);
        Vec2 own;
        const double off = offSurface(on, out_.vertices[at(v)].point, own);
        if (!settle(other, f, v, own, off)) {
            // The vertex it was joined to is outside the face by a hair.
            putInside(other, f, v);
            grow(v, off);
        }
    }

    // --- Pieces ---------------------------------------------------------------------------

    void cutEdges() {
        for (const int s : {kFirst, kSecond}) {
            const Operand& o = solid(s);
            for (std::size_t e = 0; e < o.edges.size(); ++e) {
                const EdgeDomain& domain = o.edges[e];
                std::vector<Mark>& marks = marks_[at(s)][e];
                std::stable_sort(marks.begin(), marks.end(),
                                 [](const Mark& x, const Mark& y) { return x.t < y.t; });
                std::vector<int> pieces;
                for (std::size_t k = 0; k + 1 < marks.size(); ++k) {
                    if (!(marks[k + 1].t > marks[k].t)) {
                        throw Refusal{"two places on " + edgeName(s, static_cast<int>(e)) +
                                      " cannot be told apart, near " +
                                      placeOf(out_.vertices[at(marks[k].vertex)].point)};
                    }
                    EdgePiece piece;
                    piece.curve = domain.edge->exactCurve;
                    piece.t0 = marks[k].t;
                    piece.t1 = marks[k + 1].t;
                    piece.start = marks[k].vertex;
                    piece.end = marks[k + 1].vertex;
                    piece.tolerance = domain.edge->tolerance;
                    piece.of[at(s)].push_back(static_cast<int>(e));
                    pieces.push_back(static_cast<int>(out_.pieces.size()));
                    out_.pieces.push_back(std::move(piece));
                }
                out_.piecesOf[at(s)].push_back(std::move(pieces));
            }
        }
    }

    Vec3 middleOf(const EdgePiece& p) const { return p.curve->evaluate(0.5 * (p.t0 + p.t1)); }

    /// The pieces of edges that run together made one.
    void shareEdges() {
        std::vector<int> into(out_.pieces.size());
        std::iota(into.begin(), into.end(), 0);
        const auto find = [&](int i) {
            while (into[at(i)] != i) i = into[at(i)] = into[at(into[at(i)])];
            return i;
        };
        for (const Together& t : together_) {
            for (const int p : out_.piecesOf[at(kFirst)][at(t.a)]) {
                const EdgePiece& one = out_.pieces[at(p)];
                const double middle = 0.5 * (one.t0 + one.t1);
                if (middle < t.onA.min || middle > t.onA.max) continue;
                const int q = partnerOf(one, t.b);
                if (q < 0) {
                    throw Refusal{edgeName(kFirst, t.a) + " and " + edgeName(kSecond, t.b) +
                                  " run together near " + placeOf(middleOf(one)) +
                                  " but not from corner to corner"};
                }
                const int x = find(p);
                const int y = find(q);
                into[at(std::max(x, y))] = std::min(x, y);
            }
        }
        std::vector<EdgePiece> kept;
        std::vector<int> renumbered(out_.pieces.size(), -1);
        for (std::size_t p = 0; p < out_.pieces.size(); ++p) {
            const std::size_t first = at(find(static_cast<int>(p)));
            if (first == p) {
                renumbered[p] = static_cast<int>(kept.size());
                kept.push_back(std::move(out_.pieces[p]));
                continue;
            }
            EdgePiece& one = kept[at(renumbered[first])];
            const EdgePiece& same = out_.pieces[p];
            renumbered[p] = renumbered[first];
            for (const int s : {kFirst, kSecond}) {
                one.of[at(s)].insert(one.of[at(s)].end(), same.of[at(s)].begin(),
                                     same.of[at(s)].end());
            }
            one.tolerance = std::max({one.tolerance, same.tolerance, apart(one, same)});
        }
        out_.pieces = std::move(kept);
        for (const int s : {kFirst, kSecond}) {
            for (auto& pieces : out_.piecesOf[at(s)]) {
                for (int& p : pieces) p = renumbered[at(p)];
            }
        }
    }

    /// The piece of edge @p g of the second solid that runs with @p one; -1 where there is none.
    int partnerOf(const EdgePiece& one, int g) const {
        const Vec3 middle = middleOf(one);
        const EdgeDomain& other = edge(kSecond, g);
        int partner = -1;
        double least = 0.0;
        for (const int q : out_.piecesOf[at(kSecond)][at(g)]) {
            const EdgePiece& two = out_.pieces[at(q)];
            const bool sameEnds = (two.start == one.start && two.end == one.end) ||
                                  (two.start == one.end && two.end == one.start);
            if (!sameEnds) continue;
            const double distance = nearestOn(*two.curve, two.t0, two.t1, middle).distance;
            if (distance > reachOf(tolerance_, one.tolerance, other.edge->tolerance)) continue;
            if (partner < 0 || distance < least) {
                partner = q;
                least = distance;
            }
        }
        return partner;
    }

    /// The farthest @p same stands from @p one, at places along it.
    static double apart(const EdgePiece& one, const EdgePiece& same) {
        double farthest = 0.0;
        for (int i = 1; i <= kStretchSamples; ++i) {
            const double t = same.t0 + (same.t1 - same.t0) * i / (kStretchSamples + 1);
            farthest = std::max(
                farthest, nearestOn(*one.curve, one.t0, one.t1, same.curve->evaluate(t)).distance);
        }
        return farthest;
    }

    /// Where @p piece, which keeps to the surface of @p on, runs: inside the face where any place
    /// along it is, for it is cut wherever it crosses the border.
    static Where whereAlong(const EdgePiece& piece, const FaceDomain& on, double reach) {
        Where where = Where::On;
        for (int i = 1; i <= kStretchSamples; ++i) {
            const double t = piece.t0 + (piece.t1 - piece.t0) * i / (kStretchSamples + 1);
            Vec2 uv;
            offSurface(on, piece.curve->evaluate(t), uv);
            const Where here = pointInFace(on, uv, reach);
            if (here == Where::Inside) return here;
            if (here == Where::Outside) where = here;
        }
        return where;
    }

    /// Whether @p piece is one of an edge of face @p f of solid @p s.
    bool isOnBorderOf(const EdgePiece& piece, int s, std::size_t f) const {
        const std::vector<int>& border = solid(s).edgesOf[f];
        const std::vector<int>& edges = piece.of[at(s)];
        return std::any_of(edges.begin(), edges.end(), [&](int e) {
            return std::find(border.begin(), border.end(), e) != border.end();
        });
    }

    /// Each piece that runs inside a face of the other solid given its course there.
    void layAlongFaces() {
        for (const Along& a : along_) {
            const int other = 1 - a.solid;
            const FaceDomain& on = face(other, a.face);
            const geo::Surface& surface = *on.face->exactSurface;
            for (const int p : out_.piecesOf[at(a.solid)][at(a.edge)]) {
                EdgePiece& piece = out_.pieces[at(p)];
                const EdgeDomain& domain = edge(a.solid, a.edge);
                // The piece may have the curve of an edge it is shared with: its middle is asked
                // for by place, not by parameter.
                const Vec3 middle = middleOf(piece);
                const double t = nearestOn(curve(domain), domain.lo, domain.hi, middle).t;
                if (t < a.on.min || t > a.on.max) continue;
                const double reach = reachOf(tolerance_, piece.tolerance);
                const Where where = whereAlong(piece, on, reach);
                if (where == Where::Outside) continue;
                if (where == Where::On) {
                    if (isOnBorderOf(piece, other, a.face)) continue;
                    // Within reach of the face and of its border both, yet farther than that from
                    // the border's edge: neither on it nor clear of it.
                    throw Refusal{edgeName(a.solid, a.edge) + " runs too close to the border of " +
                                  faceName(other, a.face) + " to tell it from that, near " +
                                  placeOf(middle)};
                }
                if (std::any_of(piece.lyingOn.begin(), piece.lyingOn.end(), [&](const LyingOn& l) {
                        return l.solid == other && l.face == a.face;
                    })) {
                    continue;
                }
                LyingOn lying;
                lying.solid = other;
                lying.face = a.face;
                lying.course = geo::pcurveOn(surface, *piece.curve, piece.t0, piece.t1, reach);
                if (!lying.course.problem.empty()) {
                    throw Refusal{edgeName(a.solid, a.edge) + " has no course on " +
                                  faceName(other, a.face) + ": " + lying.course.problem};
                }
                piece.tolerance = std::max(piece.tolerance, lying.course.deviation);
                piece.lyingOn.push_back(std::move(lying));
            }
        }
    }

    /// Each face's vertices.
    void gather() {
        for (const int s : {kFirst, kSecond}) {
            const Operand& o = solid(s);
            for (std::size_t f = 0; f < o.faces.size(); ++f) {
                std::vector<int> on;
                for (const int e : o.edgesOf[f]) {
                    for (const Mark& m : marks_[at(s)][at(e)]) on.push_back(m.vertex);
                }
                std::sort(on.begin(), on.end());
                on.erase(std::unique(on.begin(), on.end()), on.end());
                std::vector<int>& inside = insideOf_[at(s)][f];
                std::sort(inside.begin(), inside.end());
                // A place found inside first, and on an edge as a later pair met there.
                inside.erase(std::remove_if(inside.begin(), inside.end(),
                                            [&](int v) {
                                                return std::binary_search(on.begin(), on.end(), v);
                                            }),
                             inside.end());
                out_.onEdgesOf[at(s)].push_back(std::move(on));
                out_.insideOf[at(s)].push_back(std::move(inside));
            }
        }
    }

    std::array<const Operand*, 2> operand_;
    math::ModelTolerance tolerance_;
    topo::ToleranceGrowth growth_;
    Imprint& out_;
    math::RTree<int> near_;                                  ///< the shared vertices
    double widest_ = 0.0;                                    ///< the largest of their tolerances
    std::array<std::vector<std::vector<Mark>>, 2> marks_;    ///< of each edge
    std::array<std::vector<std::vector<int>>, 2> insideOf_;  ///< each face's
    std::vector<Together> together_;
    std::vector<Along> along_;
};

}  // namespace

Imprint imprint(const Operand& a, const Operand& b, const math::ModelTolerance& tolerance) {
    Imprint out;
    try {
        Imprinter(a, b, tolerance, out).run();
    } catch (const Refusal& refusal) {
        out.problem = refusal.why;
    } catch (const std::exception& e) {
        out.problem = std::string("their edges could not be compared: ") + e.what();
    }
    return out;
}

}  // namespace hz::model::exact
