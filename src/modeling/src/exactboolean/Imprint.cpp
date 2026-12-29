#include "Imprint.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>
#include <utility>

#include "Apart.h"
#include "Places.h"
#include "Probe.h"
#include "Work.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec2;
using math::Vec3;

namespace {

/// Two edges running together: @c a over @c onA, and @c b, the first solid's and the second's, or
/// both of one that touches itself along them.
struct Together {
    std::array<int, 2> of{kFirst, kSecond};  ///< whose each is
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

/// Rounds of the search for where three surfaces meet, and the step, in resolutions, it has
/// settled at.
constexpr int kMeetingRounds = 12;
constexpr double kSettled = 1e-3;
/// The least volume their three normals may span for that to be a place.
constexpr double kLeastDeterminant = 1e-5;
/// Two places this near one another, in resolutions, are as good as one.
constexpr double kOnePlace = 0.1;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

class Imprinter {
public:
    Imprinter(const Operand& a, const Operand& b, const math::ModelTolerance& tolerance,
              const std::vector<Vec3>& also, Imprint& out)
        : operand_{&a, &b},
          tolerance_(tolerance),
          also_(also),
          out_(out),
          places_(out.vertices, a, b, tolerance),
          gaps_(a, b) {}

    void run() {
        charge(0);  // what the solids alone come to may be too much
        joinCorners();
        cornersOnEdges();
        givenPlaces();
        edgesWithEdges();
        cornersInFaces();
        edgesWithFaces();
        aroundGivenPlaces();
        ownEdgesTogether();
        carryMarks();
        cutEdges();
        shareEdges();
        layAlongFaces();
        gather();
        out_.marksOf = std::move(marks_);
    }

private:
    const Operand& solid(int s) const { return *operand_[at(s)]; }
    const EdgeDomain& edge(int s, int e) const { return solid(s).edges[at(e)]; }
    const FaceDomain& face(int s, std::size_t f) const { return solid(s).faces[f]; }
    static const geo::Curve3& curve(const EdgeDomain& e) { return *e.edge->exactCurve; }

    std::string edgeName(int s, int e) const { return "edge " + nameOf(*edge(s, e).edge); }
    std::string faceName(int s, std::size_t f) const { return "face " + nameOf(*face(s, f).face); }

    // --- Vertices -------------------------------------------------------------------------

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
                if (made[first] < 0) made[first] = places_.add(v.point, v.tolerance);
                const int shared = made[first];
                if (first != next) {
                    const double apart = (v.point - out_.vertices[at(shared)].point).length();
                    places_.grow(shared,
                                 apart + (v.tolerance > tolerance_.linear ? v.tolerance : 0.0));
                }
                out_.vertexOf[at(s)].push_back(shared);
            }
        }
        for (const int s : {kFirst, kSecond}) {
            const Operand& o = solid(s);
            marks_[at(s)].resize(o.edges.size());
            beside_[at(s)].resize(o.edges.size());
            for (std::size_t f = 0; f < o.faces.size(); ++f) {
                for (const int e : o.edgesOf[f]) {
                    Beside& beside = beside_[at(s)][at(e)];
                    if (o.edges[at(e)].edge->halfEdge->face == o.faces[f].face) beside[0] = f;
                    if (o.edges[at(e)].edge->halfEdge->twin->face == o.faces[f].face) beside[1] = f;
                }
            }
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
                // One whose two corners are at the same point is closed, as one with one corner is.
                const Vec3& from = domain.atLo->point;
                const Vec3& to = domain.atHi->point;
                if (domain.atLo != domain.atHi && lo == hi && (to - from).lengthSquared() > 0.0) {
                    throw Refusal{"the two corners of " + edgeName(s, number) +
                                  " are in one place, near " +
                                  placeOf(out_.vertices[at(lo)].point)};
                }
                marks_[at(s)][e] = {{domain.lo, lo}, {domain.hi, hi}};
                places_.grow(lo, distanceAt(domain, domain.lo, lo));
                places_.grow(hi, distanceAt(domain, domain.hi, hi));
                reachFaces(domain, lo);
                reachFaces(domain, hi);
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
        for (const EdgeMark& m : marks_[at(s)][at(e)]) {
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
        places_.grow(v, distanceAt(edge(s, e), t, v));
        reachFaces(edge(s, e), v);
        marks_[at(s)][at(e)].push_back({t, v});
    }

    /// Vertex @p v, on edge @p e, reaches the faces on both its sides. An edge from another system
    /// may stand off them by far more than the resolution, and says so; what crosses those faces
    /// ends at the edge there, not on its curve.
    void reachFaces(const EdgeDomain& e, int v) {
        if (!(e.edge->tolerance > tolerance_.linear)) return;
        for (const topo::HalfEdge* h : {e.edge->halfEdge, e.edge->halfEdge->twin}) {
            if (h == nullptr || h->face == nullptr) continue;
            const geo::Surface& surface = *h->face->exactSurface;
            const Vec3& point = out_.vertices[at(v)].point;
            const Vec2 uv = surface.invert(point);
            places_.grow(v, (surface.evaluate(uv.x, uv.y) - point).length());
        }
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
            eachCornerOf(s, [&](int v) { putOnEdges(1 - s, v); });
        }
    }

    /// Vertex @p v on every edge of solid @p s it is at.
    void putOnEdges(int s, int v) {
        BoundingBox box;
        box.expand(out_.vertices[at(v)].point);
        for (const std::size_t e : nearEdges(s, box, out_.vertices[at(v)].tolerance)) {
            const EdgeDomain& domain = solid(s).edges[e];
            const Nearest nearest =
                nearestOn(curve(domain), domain.lo, domain.hi, out_.vertices[at(v)].point);
            if (nearest.distance <=
                reachOf(tolerance_, domain.edge->tolerance, out_.vertices[at(v)].tolerance)) {
                mark(s, static_cast<int>(e), nearest.t, v);
            }
        }
    }

    /// Vertex @p v in every face of solid @p s it is at, where it is on no edge of that.
    void putInFaces(int s, int v) {
        const Vec3 point = out_.vertices[at(v)].point;
        BoundingBox box;
        box.expand(point);
        for (const std::size_t f : nearFaces(s, box, out_.vertices[at(v)].tolerance)) {
            if (isOnEdgeOf(s, f, v)) continue;
            Vec2 uv;
            const double off = offSurface(face(s, f), point, uv);
            const double own = out_.vertices[at(v)].tolerance;
            if (off > reachOf(tolerance_, own)) continue;
            settle(s, f, v, uv, off);
        }
    }

    /// The places the caller knows of, before any that the edges would make beside them.
    void givenPlaces() {
        for (const Vec3& point : also_) {
            int v = places_.near(point, 0.0);
            if (v < 0) v = places_.add(point, 0.0);
            for (const int s : {kFirst, kSecond}) {
                putOnEdges(s, v);
                putInFaces(s, v);
            }
            given_.push_back(v);
        }
    }

    /// An edge that keeps to a face of the other solid, or to an edge of it, from a given place to
    /// the next vertex the two share runs along it there. The two alone say only that they touch,
    /// at one place.
    void aroundGivenPlaces() {
        if (given_.empty()) return;
        for (const int s : {kFirst, kSecond}) {
            for (std::size_t e = 0; e < solid(s).edges.size(); ++e) {
                const std::vector<EdgeMark> marks = inOrder(s, e);
                for (std::size_t k = 0; k + 1 < marks.size(); ++k) {
                    if (!isGiven(marks[k].vertex) && !isGiven(marks[k + 1].vertex)) continue;
                    if (s == kFirst) runsWithEdges(static_cast<int>(e), marks[k], marks[k + 1]);
                    runsAlongFaces(s, static_cast<int>(e), marks[k], marks[k + 1]);
                }
            }
        }
    }

    std::vector<EdgeMark> inOrder(int s, std::size_t e) const {
        std::vector<EdgeMark> marks = marks_[at(s)][e];
        std::stable_sort(marks.begin(), marks.end(),
                         [](const EdgeMark& x, const EdgeMark& y) { return x.t < y.t; });
        return marks;
    }

    /// Edge @p a of the first solid between two of its marks, against the second's edges.
    void runsWithEdges(int a, const EdgeMark& from, const EdgeMark& to) {
        const EdgeDomain& ea = edge(kFirst, a);
        for (const std::size_t b : nearEdges(kSecond, ea.bounds, 0.0)) {
            const EdgeDomain& eb = solid(kSecond).edges[b];
            const std::vector<EdgeMark> marks = inOrder(kSecond, b);
            for (std::size_t k = 0; k + 1 < marks.size(); ++k) {
                const int lo = marks[k].vertex;
                const int hi = marks[k + 1].vertex;
                if (!(lo == from.vertex && hi == to.vertex) &&
                    !(lo == to.vertex && hi == from.vertex)) {
                    continue;
                }
                const geo::Interval onB{marks[k].t, marks[k + 1].t};
                if (keepsNear(ea, from.t, to.t,
                              reachOf(tolerance_, ea.edge->tolerance, eb.edge->tolerance),
                              [&](const Vec3& p) {
                                  return nearestOn(curve(eb), onB.min, onB.max, p).distance;
                              })) {
                    together_.push_back(
                        {{kFirst, kSecond}, a, static_cast<int>(b), {from.t, to.t}, onB});
                }
            }
        }
    }

    /// Edge @p e of solid @p s between two of its marks, against the other's faces.
    void runsAlongFaces(int s, int e, const EdgeMark& from, const EdgeMark& to) {
        const int other = 1 - s;
        const EdgeDomain& domain = edge(s, e);
        for (const std::size_t f : nearFaces(other, domain.bounds, 0.0)) {
            if (isIn(other, f, from.vertex) && isIn(other, f, to.vertex) &&
                keepsNear(domain, from.t, to.t, reachOf(tolerance_, domain.edge->tolerance),
                          [&](const Vec3& p) {
                              Vec2 unused;
                              return offSurface(face(other, f), p, unused);
                          })) {
                along_.push_back({s, e, f, {from.t, to.t}});
            }
        }
    }

    bool isGiven(int v) const { return std::find(given_.begin(), given_.end(), v) != given_.end(); }

    /// Whether vertex @p v is in face @p f of solid @p s, or on an edge of it.
    bool isIn(int s, std::size_t f, int v) const {
        const std::vector<int>& inside = insideOf_[at(s)][f];
        return std::find(inside.begin(), inside.end(), v) != inside.end() || isOnEdgeOf(s, f, v);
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
            stopIfCancelled();
            for (const std::size_t j : nearEdges(kSecond, a.edges[i].bounds, 0.0)) {
                edgeWithEdge({kFirst, kSecond}, static_cast<int>(i), static_cast<int>(j));
            }
        }
    }

    /// Where edge @p a of solid @p of[0] and @p b of @p of[1] meet, and where they run together.
    void edgeWithEdge(const std::array<int, 2>& of, int a, int b) {
        charge(kWorkPerPair);
        const EdgeDomain& ea = edge(of[0], a);
        const EdgeDomain& eb = edge(of[1], b);
        const double reach = reachOf(tolerance_, ea.edge->tolerance, eb.edge->tolerance);
        if (&curve(ea) == &curve(eb) && ea.lo == eb.lo && ea.hi == eb.hi) {  // one and the same
            const geo::Interval all{ea.lo, ea.hi};
            for (const double t : {ea.lo, ea.hi}) {
                meet(of, a, t, b, t, curve(ea).evaluate(t), reach);
            }
            together_.push_back({of, a, b, all, all});
            return;
        }
        const auto met = geo::intersect::intersect(curve(ea), {ea.lo, ea.hi}, curve(eb),
                                                   {eb.lo, eb.hi}, within(reach));
        if (!met.problem.empty()) {
            throw Refusal{"where " + edgeName(of[0], a) + " meets " + edgeName(of[1], b) +
                          " could not be found: " + met.problem};
        }
        for (const auto& p : met.points) meet(of, a, p.tA, b, p.tB, p.point, reach);
        for (const auto& o : met.overlaps) {
            const bool same = o.sameDirection;
            meet(of, a, o.onA.min, b, same ? o.onB.min : o.onB.max, curve(ea).evaluate(o.onA.min),
                 reach);
            meet(of, a, o.onA.max, b, same ? o.onB.max : o.onB.min, curve(ea).evaluate(o.onA.max),
                 reach);
            together_.push_back({of, a, b, o.onA, o.onB});
        }
    }

    /// Two edges of one solid may run together, where it touches itself along them, or meet with
    /// no corner there: nothing to it, but on a face or an edge of the other they are to be told
    /// apart, or be one. Those that run along the same one are compared.
    void ownEdgesTogether() {
        // By whose they are, and the face or the edge of the other that they run along.
        std::map<std::tuple<int, bool, std::size_t>, std::vector<int>> beside;
        for (const Along& a : along_) beside[{a.solid, true, a.face}].push_back(a.edge);
        for (const Together& t : together_) {
            beside[{kFirst, false, at(t.b)}].push_back(t.a);
            beside[{kSecond, false, at(t.a)}].push_back(t.b);
        }
        std::set<std::tuple<int, int, int>> pairs;
        for (auto& [where, edges] : beside) {
            const int s = std::get<0>(where);
            std::sort(edges.begin(), edges.end());
            edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
            for (std::size_t i = 0; i < edges.size(); ++i) {
                stopIfCancelled();
                const BoundingBox box = grown(edge(s, edges[i]).bounds, reachOf(tolerance_, 0.0));
                for (std::size_t j = i + 1; j < edges.size(); ++j) {
                    if (box.intersects(edge(s, edges[j]).bounds)) {
                        pairs.emplace(s, edges[i], edges[j]);
                    }
                }
            }
        }
        for (const auto& [s, a, b] : pairs) edgeWithEdge({s, s}, a, b);
    }

    /// What is on one of two edges that run together is on the other: a corner of a solid that
    /// touches its own edge there is known to the other solid's edge along it, and not to that one.
    void carryMarks() {
        for (bool changed = true; std::exchange(changed, false);) {
            stopIfCancelled();
            for (const Together& t : together_) {
                changed = carry(t.of[0], t.a, t.onA, t.of[1], t.b, t.onB) || changed;
                changed = carry(t.of[1], t.b, t.onB, t.of[0], t.a, t.onA) || changed;
            }
        }
    }

    /// Puts each vertex on edge @p a of solid @p sa on its stretch @p onA on edge @p b of
    /// @p sb, which runs with it over @p onB; whether any was not there.
    bool carry(int sa, int a, const geo::Interval& onA, int sb, int b, const geo::Interval& onB) {
        const EdgeDomain& eb = edge(sb, b);
        bool any = false;
        const std::vector<EdgeMark> marks = marks_[at(sa)][at(a)];
        for (const EdgeMark& m : marks) {
            if (m.t < onA.min || m.t > onA.max) continue;
            const auto& there = marks_[at(sb)][at(b)];
            if (std::any_of(there.begin(), there.end(),
                            [&](const EdgeMark& n) { return n.vertex == m.vertex; })) {
                continue;
            }
            const SharedVertex& vertex = out_.vertices[at(m.vertex)];
            const Nearest nearest = nearestOn(curve(eb), onB.min, onB.max, vertex.point);
            if (nearest.distance > reachOf(tolerance_, eb.edge->tolerance, vertex.tolerance)) {
                continue;
            }
            mark(sb, b, nearest.t, m.vertex);
            any = true;
        }
        return any;
    }

    /// The edges @p a of solid @p of[0] and @p b of @p of[1] meet at @p point: one vertex on both.
    void meet(const std::array<int, 2>& of, int a, double ta, int b, double tb, const Vec3& point,
              double reach) {
        const EdgeDomain& ea = edge(of[0], a);
        const EdgeDomain& eb = edge(of[1], b);
        // A vertex on both already, with the first edge within reach of the second all the way
        // from there: the same meeting.
        for (const EdgeMark& m : marks_[at(of[0])][at(a)]) {
            const auto& onB = marks_[at(of[1])][at(b)];
            const auto twin = std::find_if(onB.begin(), onB.end(),
                                           [&](const EdgeMark& n) { return n.vertex == m.vertex; });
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
        int v = places_.near(point, own);
        if (v < 0) v = places_.add(point, 0.0);
        mark(of[0], a, ta, v);
        mark(of[1], b, tb, v);
        if (of[0] == of[1]) putInFaces(1 - of[0], v);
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
            eachCornerOf(s, [&](int v) { putInFaces(1 - s, v); });
        }
    }

    /// Whether vertex @p v is on an edge of face @p f of solid @p s.
    bool isOnEdgeOf(int s, std::size_t f, int v) const {
        const std::vector<int>& edges = solid(s).edgesOf[f];
        return std::any_of(edges.begin(), edges.end(), [&](int e) {
            const auto& marks = marks_[at(s)][at(e)];
            return std::any_of(marks.begin(), marks.end(),
                               [&](const EdgeMark& m) { return m.vertex == v; });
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
                places_.grow(v, off);
                return true;
            case Where::On:
                break;
        }
        if (const auto e = edgeAt(s, f, out_.vertices[at(v)].point, own)) {
            mark(s, e->first, e->second.t, v);
        } else {
            // At the edge as the surface has it, not as the edge's own curve does.
            putInside(s, f, v);
            places_.grow(v, off);
        }
        return true;
    }

    void edgesWithFaces() {
        for (const int s : {kFirst, kSecond}) {
            const int other = 1 - s;
            for (std::size_t i = 0; i < solid(s).edges.size(); ++i) {
                stopIfCancelled();
                const EdgeDomain& domain = solid(s).edges[i];
                const int number = static_cast<int>(i);
                for (const std::size_t f : nearFaces(other, domain.bounds, 0.0)) {
                    charge(kWorkPerPair);
                    edgeWithFace(s, number, other, f);
                }
            }
        }
    }

    /// The places in the operand's faces of those beside each edge of solid @p s.
    using Beside = std::array<std::size_t, 2>;

    /// Whether edge @p e of solid @p s is one of a face on the very surface that @p on has: the
    /// two solids share it where one was made from the other, as a blend's tool is.
    bool isOnItsSurface(int s, int e, const FaceDomain& on) const {
        const auto same = [&](std::size_t f) {
            return face(s, f).face->exactSurface == on.face->exactSurface;
        };
        const Beside& beside = beside_[at(s)][at(e)];
        return same(beside[0]) || same(beside[1]);
    }

    /// Whether edge @p e of solid @p s can meet @p on only in a corner of its own, or where it
    /// meets an edge of that: it is on a surface that @p on has but an edge in common with, or of a
    /// face that has but another edge in common with that of @p on.
    bool isKnownToMiss(int s, int e, const FaceDomain& on) const {
        const auto touches = [](const FaceDomain& one, const FaceDomain& other) {
            const geo::Surface* surface = other.face->exactSurface.get();
            return std::find(one.touches.begin(), one.touches.end(), surface) != one.touches.end();
        };
        const Beside& beside = beside_[at(s)][at(e)];
        return std::any_of(beside.begin(), beside.end(), [&](std::size_t f) {
            return touches(on, face(s, f)) || touches(face(s, f), on);
        });
    }

    void edgeWithFace(int s, int e, int other, std::size_t f) {
        const EdgeDomain& domain = edge(s, e);
        const FaceDomain& on = face(other, f);
        // Nothing to look for. Which pieces of it are in the face is seen once it is cut.
        if (isOnItsSurface(s, e, on)) {
            along_.push_back({s, e, f, {domain.lo, domain.hi}});
            return;
        }
        if (isKnownToMiss(s, e, on)) return;
        const double reach = reachOf(tolerance_, domain.edge->tolerance);
        if (gaps_.isEdgeApart(at(s), at(e), f, 4.0 * reach)) return;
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
        for (const EdgeMark& m : marks_[at(s)][at(e)]) {
            if (!isIn(other, f, m.vertex)) continue;
            const double span = (point - out_.vertices[at(m.vertex)].point).length();
            if (span <= reachOf(tolerance_, reach, out_.vertices[at(m.vertex)].tolerance) ||
                keepsNear(domain, m.t, t, reach, [&](const Vec3& p) {
                    Vec2 unused;
                    return offSurface(on, p, unused);
                })) {
                return;
            }
        }
        const std::optional<Meeting> all = whereAllMeet(domain, on, t, point, reach);
        putThrough(s, e, other, f, all ? all->t : t, all ? all->point : point);
    }

    /// A place on an edge, and where along it.
    struct Meeting {
        double t = 0.0;
        Vec3 point;
    };

    /// Where the faces on both sides of @p domain meet the surface of @p on, near where its curve
    /// does (@p point, at @p t): the curve stands off those faces by a fraction of the resolution,
    /// and where it runs through the surface at a slant that is many times as far along it, past
    /// what the curves the other two pairs of the three cross in come within. None where the two
    /// are as good as one place.
    std::optional<Meeting> whereAllMeet(const EdgeDomain& domain, const FaceDomain& on, double t,
                                        const Vec3& point, double reach) const {
        const topo::HalfEdge* h = domain.edge->halfEdge;
        if (h == nullptr || h->twin == nullptr || !h->face || !h->twin->face) return std::nullopt;
        const std::array<const geo::Surface*, 3> surfaces{h->face->exactSurface.get(),
                                                          h->twin->face->exactSurface.get(),
                                                          on.face->exactSurface.get()};
        Vec3 p = point;
        for (int i = 0;; ++i) {
            // Newton's step to where the three tangent planes meet.
            std::array<Vec3, 3> n;
            std::array<double, 3> off;
            for (std::size_t k = 0; k < 3; ++k) {
                const Vec2 uv = surfaces[k]->invert(p);
                n[k] = surfaces[k]->normal(uv.x, uv.y);
                off[k] = (surfaces[k]->evaluate(uv.x, uv.y) - p).dot(n[k]);
            }
            const double det = n[0].dot(n[1].cross(n[2]));
            if (!(std::abs(det) > kLeastDeterminant)) return std::nullopt;
            const Vec3 step = (n[1].cross(n[2]) * off[0] + n[2].cross(n[0]) * off[1] +
                               n[0].cross(n[1]) * off[2]) /
                              det;
            p = p + step;
            if (step.length() <= kSettled * tolerance_.linear) break;
            if (i == kMeetingRounds) return std::nullopt;
        }
        if (!((p - point).length() > kOnePlace * tolerance_.linear)) return std::nullopt;
        // It is on the edge, which keeps to the surface from the one place to the other, and as
        // much in the face as that.
        const Nearest nearest = nearestOn(curve(domain), domain.lo, domain.hi, p);
        Vec2 uv;
        if (nearest.distance > reach || offSurface(on, p, uv) > reach ||
            pointInFace(on, uv, reach) == Where::Outside ||
            !keepsNear(domain, t, nearest.t, reach, [&](const Vec3& q) {
                Vec2 unused;
                return offSurface(on, q, unused);
            })) {
            return std::nullopt;
        }
        return Meeting{nearest.t, p};
    }

    /// One vertex at @p point, on edge @p e of solid @p s at @p t and in face @p f of @p other.
    void putThrough(int s, int e, int other, std::size_t f, double t, const Vec3& point) {
        const FaceDomain& on = face(other, f);
        int v = places_.near(point, edge(s, e).edge->tolerance);
        if (v < 0) v = places_.add(point, 0.0);
        mark(s, e, t, v);
        Vec2 own;
        const double off = offSurface(on, out_.vertices[at(v)].point, own);
        if (!settle(other, f, v, own, off)) {
            // The vertex it was joined to is outside the face by a hair.
            putInside(other, f, v);
            places_.grow(v, off);
        }
    }

    // --- Pieces ---------------------------------------------------------------------------

    void cutEdges() {
        for (const int s : {kFirst, kSecond}) {
            const Operand& o = solid(s);
            for (std::size_t e = 0; e < o.edges.size(); ++e) {
                stopIfCancelled();
                const EdgeDomain& domain = o.edges[e];
                std::vector<EdgeMark>& marks = marks_[at(s)][e];
                std::stable_sort(marks.begin(), marks.end(),
                                 [](const EdgeMark& x, const EdgeMark& y) { return x.t < y.t; });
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
            for (const int p : out_.piecesOf[at(t.of[0])][at(t.a)]) {
                const EdgePiece& one = out_.pieces[at(p)];
                const double middle = 0.5 * (one.t0 + one.t1);
                if (middle < t.onA.min || middle > t.onA.max) continue;
                const int q = partnerOf(one, t.of[1], t.b);
                if (q < 0) {
                    throw Refusal{edgeName(t.of[0], t.a) + " and " + edgeName(t.of[1], t.b) +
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

    /// The piece of edge @p g of solid @p s that runs with @p one; -1 where there is none.
    int partnerOf(const EdgePiece& one, int s, int g) const {
        const Vec3 middle = middleOf(one);
        const EdgeDomain& other = edge(s, g);
        int partner = -1;
        double least = 0.0;
        for (const int q : out_.piecesOf[at(s)][at(g)]) {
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
    /// along it is, for it is cut wherever it crosses the border. One that leaves the border as a
    /// tangent of it is the farthest from it at its end.
    Where whereAlong(const EdgePiece& piece, const FaceDomain& on, double reach) const {
        Where where = Where::On;
        for (int i = 1; i <= kStretchSamples; ++i) {
            const double t = piece.t0 + (piece.t1 - piece.t0) * i / (kStretchSamples + 1);
            Vec2 uv;
            offSurface(on, piece.curve->evaluate(t), uv);
            const Where here = pointInFace(on, uv, reach);
            if (here == Where::Inside) return here;
            if (here == Where::Outside) where = here;
        }
        for (const int end : {piece.start, piece.end}) {
            if (where != Where::On) break;
            const SharedVertex& vertex = out_.vertices[at(end)];
            Vec2 uv;
            offSurface(on, vertex.point, uv);
            where = pointInFace(on, uv, std::max(reach, reachOf(tolerance_, vertex.tolerance)));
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
        struct Beside {
            int piece = -1, solid = 0;
            std::size_t face = 0;
            std::string why;
        };
        std::vector<Beside> beside;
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
                    beside.push_back({p, other, a.face,
                                      edgeName(a.solid, a.edge) +
                                          " runs too close to the border of " +
                                          faceName(other, a.face) + " to tell it from that, near " +
                                          placeOf(middle)});
                    continue;
                }
                if (std::any_of(piece.lyingOn.begin(), piece.lyingOn.end(), [&](const LyingOn& l) {
                        return l.solid == other && l.face == a.face;
                    })) {
                    continue;
                }
                LyingOn lying;
                lying.solid = other;
                lying.face = a.face;
                std::optional<geo::Pcurve> own;
                if (piece.curve == domain.edge->exactCurve) {
                    own = ownCourse(surface, *domain.edge, piece.t0, piece.t1);
                }
                lying.course =
                    own ? *std::move(own)
                        : courseOn(surface, *piece.curve, piece.t0, piece.t1, tolerance_, reach);
                if (!lying.course.problem.empty()) {
                    throw Refusal{edgeName(a.solid, a.edge) + " has no course on " +
                                  faceName(other, a.face) + ": " + lying.course.problem};
                }
                piece.tolerance = std::max(piece.tolerance, lying.course.deviation);
                piece.lyingOn.push_back(std::move(lying));
            }
        }
        // Within reach of a face and of its border both, yet farther than that from the border's
        // edge: neither on it nor clear of it. Where the edge runs inside the next face past that
        // border, as beside a sharp corner, it is there that it lies.
        for (const Beside& b : beside) {
            const std::vector<LyingOn>& lying = out_.pieces[at(b.piece)].lyingOn;
            if (std::none_of(lying.begin(), lying.end(), [&](const LyingOn& l) {
                    return l.solid == b.solid && isNextTo(b.solid, l.face, b.face);
                })) {
                throw Refusal{b.why};
            }
        }
    }

    /// Whether faces @p f and @p g of solid @p s have an edge between them.
    bool isNextTo(int s, std::size_t f, std::size_t g) const {
        const std::vector<int>& one = solid(s).edgesOf[f];
        const std::vector<int>& two = solid(s).edgesOf[g];
        return std::any_of(one.begin(), one.end(), [&](int e) {
            return std::find(two.begin(), two.end(), e) != two.end();
        });
    }

    /// Each face's vertices.
    void gather() {
        for (const int s : {kFirst, kSecond}) {
            const Operand& o = solid(s);
            for (std::size_t f = 0; f < o.faces.size(); ++f) {
                std::vector<int> on;
                for (const int e : o.edgesOf[f]) {
                    for (const EdgeMark& m : marks_[at(s)][at(e)]) on.push_back(m.vertex);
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
    const std::vector<Vec3>& also_;
    Imprint& out_;
    Places places_;
    Gaps gaps_;
    std::array<std::vector<std::vector<EdgeMark>>, 2> marks_;  ///< of each edge
    std::array<std::vector<Beside>, 2> beside_;
    std::array<std::vector<std::vector<int>>, 2> insideOf_;  ///< each face's
    std::vector<Together> together_;
    std::vector<Along> along_;
    std::vector<int> given_;  ///< the vertices of also_
};

}  // namespace

Imprint imprint(const Operand& a, const Operand& b, const math::ModelTolerance& tolerance,
                const std::vector<Vec3>& also) {
    Imprint out;
    try {
        Imprinter(a, b, tolerance, also, out).run();
    } catch (const Refusal& refusal) {
        out.problem = refusal.why;
    } catch (const std::exception& e) {
        out.problem = std::string("their edges could not be compared: ") + e.what();
    }
    return out;
}

}  // namespace hz::model::exact
