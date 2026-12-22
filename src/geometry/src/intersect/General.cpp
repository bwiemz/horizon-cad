// Surface against surface, the general path (exact kernel, stage 4): any two surfaces, typed or
// NURBS.
//
// A branch that ends in the boxes ends at an edge of one of them, a pole, an apex or a singular
// point; one that does not closes on itself. So the places branches are traced from are:
// - the places where the four edges of each box meet the other surface (curve/surface
//   intersection), and the middles of the stretches where an edge lies on it;
// - the poles and the apexes the other surface passes through, and the points where the two are
//   tangent and branches cross (hubs, March.h);
// - a place on each arc through a loop-free pair of cells of the two surfaces (Subdivide.h),
//   which holds one on every branch that closes.
// Where the surfaces touch along a curve or coincide the subdivision finds that too (Touching.h).
// Each branch is traced once, on the true surfaces, both ways (March.h), and becomes a spline
// through exact points and tangents with its two pcurves on one parameter (Fit.h).

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "Clip.h"
#include "CurveSurface.h"
#include "March.h"
#include "Side.h"
#include "Singular.h"
#include "Subdivide.h"
#include "TouchingRule.h"
#include "horizon/geometry/surfaces/IsoCurve.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// The cosine by which a direction found by bisection leaves the other surface's tangent plane,
/// at most.
constexpr double kInPlane = 1e-6;
/// The pairs of a segment and a patch looked at for the edges of both boxes together, at most. One
/// edge along a torus's top, a tilt of 1e-8 from touching it, takes 11 000, the most seen; one that
/// runs along a crease or beside a point of no size takes what it is given.
constexpr long kMostEdgePairs = 40000;
/// The sine of the angle at a pole under which the other surface touches it there.
constexpr double kTangent = 1e-6;
/// Two directions this near are one.
constexpr double kOneRay = 1e-9;

/// Round an apex that is cut cleanly nothing is looked for within this many tolerances: cells of a
/// few of them do not tell two lines that leave it at a small angle.
constexpr double kRoundTip = 256.0;
/// A cone's lines and the other's plane bend by no more than this over that region, and cross at no
/// less than this angle.
constexpr double kStraight = 0.01;
constexpr double kCleanly = 0.05;

/// A unit vector square to the unit vector @p n.
Vec3 perpendicular(const Vec3& n) {
    const Vec3 v = n.cross(std::abs(n.x) < 0.7 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    return v / v.length();
}

class General {
public:
    General(const Operands& ops, SurfaceIntersection& out)
        : ops_(ops),
          out_(out),
          a_(ops.a, ops.boxA, ops.tol.linear),
          b_(ops.b, ops.boxB, ops.tol.linear),
          tracer_(a_, b_, out) {}

    void run() {
        // The apexes first: one that is also a pole of the other surface is a point of the two.
        for (const bool smooth : {false, true}) {
            poles(a_, b_, false, smooth);
            poles(b_, a_, true, smooth);
        }
        for (const Hub& h : tracer_.hubs()) {
            const bool clean = std::find(tips_.begin(), tips_.end(), h.point) != tips_.end();
            known_.push_back({h.p, h.p, (clean ? kRoundTip : kBeside) * ops_.tol.linear});
        }
        bool partly = false;
        const Found found = subdivide(
            a_, b_, tracer_, known_,
            [&] {
                SurfaceIntersection shared;
                partly = !addOverlaps(ops_, shared);
                out_.overlaps = shared.overlaps;
                return partly;
            },
            out_.problem);
        if (partly || !std::all_of(found.shared.begin(), found.shared.end(),
                                   [&](const Critical& c) { return overlaps(c.a.uv, c.b.uv); })) {
            // Its region is found, and its boundary is not: what else there is ends at that.
            out_ = SurfaceIntersection{};
            out_.problem = "the surfaces coincide over part of the boxes, bounded by a curve";
            return;
        }
        std::vector<int> listed;
        listed.reserve(found.points.size());
        for (const Critical& c : found.points) listed.push_back(singular(c));
        for (Trace t : found.touching) {
            for (int* end : {&t.startPoint, &t.endPoint}) {
                if (*end >= 0) *end = listed[static_cast<std::size_t>(*end)];
            }
            tracer_.add(std::move(t));
        }
        tracer_.fromHubs();
        edges(a_, b_, false, found.one);
        edges(b_, a_, true, found.one);
        for (const Found::Seed& s : found.seeds) {
            // One found before the point beside it was.
            if (!beside(known_, s.a.d.point)) tracer_.from(s.a, s.b);
        }
        tracer_.finish();
    }

private:
    /// Whether a place of both surfaces is in one of the regions they coincide in.
    bool overlaps(const Vec2& onA, const Vec2& onB) const {
        return std::any_of(out_.overlaps.begin(), out_.overlaps.end(), [&](const Overlap& o) {
            return in(a_, o.onA, onA) && in(b_, o.onB, onB);
        });
    }
    static bool in(const Side& s, const UvBox& box, const Vec2& uv) {
        const Vec2 margin = s.placer().margins(uv);
        return uv.x >= box.u.min - margin.x && uv.x <= box.u.max + margin.x &&
               uv.y >= box.v.min - margin.y && uv.y <= box.v.max + margin.y;
    }

    /// Lists a point where the surfaces touch or branches cross, and makes a hub of the latter.
    /// Its index in the result's points; -1 where it is not in both boxes.
    int singular(const Critical& c) {
        SurfacePoint sp;
        if (!a_.placer().placeUv(c.a.uv, sp.onA) || !b_.placer().placeUv(c.b.uv, sp.onB)) {
            return -1;
        }
        sp.point = c.p;
        // Midway between them, and to the rounding of where the surfaces are found.
        sp.tolerance = std::max({0.5 * std::abs(c.separation), (a_.point(sp.onA) - c.p).length(),
                                 (b_.point(sp.onB) - c.p).length()});
        const bool crossing = c.kind == Critical::Kind::Crossing;
        sp.contact = crossing ? Contact::Crossing : Contact::Touching;
        const int index = static_cast<int>(out_.points.size());
        out_.points.push_back(sp);
        if (!crossing) return index;
        Hub hub;
        hub.p = c.p;
        hub.a = a_.at(sp.onA);
        hub.b = b_.at(sp.onB);
        hub.point = index;
        hub.slack = c.reach;
        for (const Vec3& out : c.out) {
            Hub::Ray ray;
            ray.out = out;
            ray.used = c.ends;
            // Not one that leaves the box as soon as it leaves the point.
            if (leaving(a_, hub.a, out, ray.a) && leaving(b_, hub.b, out, ray.b)) {
                hub.rays.push_back(ray);
            }
        }
        tracer_.hubs().push_back(std::move(hub));
        return index;
    }

    /// Makes a hub of each pole of @p s (the @p smooth ones, or the apexes) the other surface
    /// passes through, unless one is there already: a pole of both. With the directions the
    /// common branches leave it by: those of the surface's lines that run into the pole which lie
    /// in the other's tangent plane.
    void poles(const Side& s, const Side& other, bool swapped, bool smooth) {
        for (const Pole& p : s.poles()) {
            if (p.smooth != smooth) continue;
            // The other surface's place there.
            const Vec2 start{0.5 * (other.box().u.min + other.box().u.max),
                             0.5 * (other.box().v.min + other.box().v.max)};
            Vec2 there = other.surface().invert(p.point);
            there = other.bring(there, start);
            Vec2 placed;
            if (!other.placer().placeUv(there, placed)) continue;
            const Spot on = other.at(placed);
            const double off = (on.d.point - p.point).length();
            if (off > kPoleReach * other.tolerance()) continue;
            const std::vector<Hub>& hubs = tracer_.hubs();
            if (smooth && std::any_of(hubs.begin(), hubs.end(), [&](const Hub& h) {
                    return (h.p - p.point).length() <= kPoleReach * other.tolerance();
                })) {
                continue;
            }
            // Tangent there, it is a singular point of the two and not of the one.
            if (p.smooth) {
                Vec2 any;
                outward(s, p, 0.0, any);
                if (s.at(any).n.cross(on.n).length() <= kTangent) continue;
            }
            Hub hub;
            hub.p = p.point;
            hub.slack = kPoleReach * other.tolerance();
            Spot here;
            Vec2 uv;
            outward(s, p, 0.0, uv);
            here = s.at(uv);
            if (!p.smooth) here.n = Vec3{};
            (swapped ? hub.b : hub.a) = here;
            (swapped ? hub.a : hub.b) = on;
            // Which way the pole's lines run away from it, inside the box.
            const Interval& across = p.alongV ? s.box().u : s.box().v;
            const auto leaves = [&](double sign, double f, Vec3& d) {
                d = outward(s, p, f, uv) * sign;
                return d.dot(on.n);
            };
            const double slackV = 1e-9 * (across.max - across.min);
            for (const double sign : {1.0, -1.0}) {
                if (sign > 0.0 ? !(across.max > p.value + slackV)
                               : !(across.min < p.value - slackV)) {
                    continue;
                }
                Vec3 d;
                roundPole([&](double f) { return leaves(sign, f, d); },
                          [&](double f) {
                              Hub::Ray ray;
                              const double off = leaves(sign, f, ray.out);
                              // One along the seam is met at both ends of the turn.
                              const bool known = std::any_of(
                                  hub.rays.begin(), hub.rays.end(), [&](const Hub::Ray& r) {
                                      return (r.out - ray.out).length() <= kOneRay;
                                  });
                              if (known || std::abs(off) > kInPlane) return;
                              (swapped ? ray.b : ray.a) = uv;
                              // The place may be a pole of the other's too.
                              if (!leaving(other, on, ray.out, swapped ? ray.a : ray.b)) return;
                              hub.rays.push_back(ray);
                          });
            }
            if (!p.smooth) {
                // An apex is a singular point: the surfaces meet there whatever leaves it.
                SurfacePoint sp;
                sp.point = p.point;
                sp.onA = hub.a.uv;
                sp.onB = hub.b.uv;
                sp.contact = hub.rays.empty() ? Contact::Touching : Contact::Crossing;
                sp.tolerance = off;
                hub.point = static_cast<int>(out_.points.size());
                out_.points.push_back(sp);
                if (cleanTip(s, p, other, on)) tips_.push_back(hub.point);
            }
            tracer_.hubs().push_back(std::move(hub));
        }
    }

    /// Whether nothing but the branches that leave the apex @p p of @p s is near it: over the
    /// region round it the surface is a cone and @p other, there at @p on, a plane that cuts it
    /// cleanly.
    static bool cleanTip(const Side& s, const Pole& p, const Side& other, const Spot& on) {
        const double region = kRoundTip * s.tolerance();
        const Vec3 x = perpendicular(on.n);
        const Vec3 y = on.n.cross(x);
        const double bend =
            std::max({std::abs(other.bend(on, x, x)), std::abs(other.bend(on, x, y)),
                      std::abs(other.bend(on, y, y))});
        if (!(bend * region <= kStraight)) return false;
        const Interval& across = p.alongV ? s.box().u : s.box().v;
        for (const double sign : {1.0, -1.0}) {
            if (sign > 0.0 ? !(across.max > p.value) : !(across.min < p.value)) continue;
            for (int i = 0; i < kRoundPole; ++i) {
                Vec2 uv;
                const Vec3 d = outward(s, p, (i + 0.5) / kRoundPole, uv) * sign;
                const Spot at = s.at(uv);
                const double speed = (p.alongV ? at.d.du : at.d.dv).length();
                double& run = p.alongV ? uv.x : uv.y;
                run += sign * std::min(region / speed, across.max - across.min);
                const Spot off = s.at(uv);
                const Vec3 way = off.d.point - p.point;
                if (!((way / way.length() - d).length() <= kStraight)) return false;
                // Beside a line the other holds, the surfaces cross at more than a small angle.
                if (std::abs(d.dot(on.n)) < kCleanly && off.n.cross(on.n).length() < kCleanly) {
                    return false;
                }
            }
        }
        return true;
    }

    /// A stretch of a box's edge, and how far past the edge's own parameter it runs.
    struct Stretch {
        Interval on;
        double shift = 0.0;
    };
    /// The edge over @p run in the pieces its curve has: a NURBS that closes has its domain only,
    /// and a box past its seam is met a turn at a time.
    static std::vector<Stretch> stretches(const Side& s, const Interval& run, bool alongV) {
        const Placer& on = s.placer();
        if (s.surface().kind() != SurfaceKind::Nurbs ||
            !(alongV ? on.periodicV() : on.periodicU())) {
            return {{run, 0.0}};
        }
        const Interval domain = alongV ? s.surface().vRange() : s.surface().uRange();
        const double period = domain.max - domain.min;
        std::vector<Stretch> out;
        double turn = std::floor((run.min - domain.min) / period);
        for (; domain.min + turn * period < run.max; turn += 1.0) {
            const double shift = turn * period;
            const Interval piece{std::max(run.min, domain.min + shift),
                                 std::min(run.max, domain.max + shift)};
            // Rounding's sliver of a turn holds nothing the next does not.
            if (piece.max - piece.min > 1e-12 * period) out.push_back({piece, shift});
        }
        return out;
    }

    /// Traces the branches that meet the edges of the box of @p s, not those within a pair of cells
    /// that are @p one surface.
    void edges(const Side& s, const Side& other, bool swapped,
               const std::vector<std::pair<UvBox, UvBox>>& one) {
        for (const Edge& e : s.edges()) {
            // A seam's branches go on past it, and are found inside.
            if (e.kind != Edge::Kind::Box) continue;
            const bool pole = std::any_of(s.poles().begin(), s.poles().end(), [&](const Pole& p) {
                return p.alongV == e.alongV &&
                       std::abs(p.value - e.value) <= 1e-9 * (1.0 + std::abs(e.value));
            });
            if (pole) continue;
            const std::shared_ptr<const Curve3> line = isoCurve(s.surface(), e.alongV, e.value);
            const Interval& run = e.alongV ? s.box().v : s.box().u;
            const auto seed = [&](double t, const Vec2& there) {
                const Spot here = s.at(e.alongV ? Vec2{e.value, t} : Vec2{t, e.value});
                if (beside(known_, here.d.point)) return;
                const Spot on = other.at(there);
                const Spot& a = swapped ? on : here;
                const Spot& b = swapped ? here : on;
                if (overlaps(a.uv, b.uv)) return;
                // Side by side on one surface, their boxes share an edge and no region.
                if (std::any_of(one.begin(), one.end(), [&](const auto& cells) {
                        return in(a_, cells.first, a.uv) && in(b_, cells.second, b.uv);
                    })) {
                    return;
                }
                tracer_.from(a, b);
            };
            for (const Stretch& x : stretches(s, run, e.alongV)) {
                const Interval own{x.on.min - x.shift, x.on.max - x.shift};
                const CurveSurfaceIntersection met = intersectWithin(
                    *line, own, other.shared(), other.box(), ops_.tol, Options{}, &edgePairsLeft_);
                if (!met.problem.empty()) {
                    addProblem(out_.problem, "a box's edge: " + met.problem);
                }
                if (edgePairsLeft_ < 0) return;  // the rest would find nothing more
                for (const CurvePoint& p : met.points) seed(p.t + x.shift, p.uv);
                for (const CurveOnSurface& o : met.overlaps) {
                    const double t = 0.5 * (o.t0 + o.t1) + x.shift;
                    seed(t, o.pcurve.curve->evaluate(0.5 * (o.pcurve.start + o.pcurve.end)));
                }
            }
        }
    }

    const Operands& ops_;
    SurfaceIntersection& out_;
    Side a_, b_;
    long edgePairsLeft_ = kMostEdgePairs;
    Tracer tracer_;
    std::vector<Known> known_;
    std::vector<int> tips_;  ///< the points that are apexes only branches from them are near
};

}  // namespace

void intersectGeneral(const Operands& ops, SurfaceIntersection& out) {
    General(ops, out).run();
}

}  // namespace hz::geo::intersect::detail
