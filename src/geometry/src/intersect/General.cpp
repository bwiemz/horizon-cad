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

#include "Apex.h"
#include "Clip.h"
#include "CurveSurface.h"
#include "March.h"
#include "Roots.h"
#include "Side.h"
#include "Singular.h"
#include "Subdivide.h"
#include "TouchingRule.h"
#include "horizon/geometry/surfaces/IsoCurve.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// The pairs of a segment and a patch looked at for the edges of both boxes together, at most. One
/// edge along a torus's top, a tilt of 1e-8 from touching it, takes 11 000, the most seen; one that
/// runs along a crease or beside a point of no size takes what it is given.
constexpr long kMostEdgePairs = 40000;
/// The places a stretch of an edge that keeps to the other surface is looked at in.
constexpr int kAlongEdge = 32;
/// The rounding of a place's distance from a surface, relative to its coordinates.
constexpr double kOffRounding = 4e-14;
/// A branch at less than this to a box's edge (as a sine) may run to either side of it.
constexpr double kAlongBox = 0.02;
/// The sine of the angle at a pole under which the other surface touches it there.
constexpr double kTangent = 1e-6;

class General {
public:
    General(const Operands& ops, SurfaceIntersection& out)
        : ops_(ops),
          out_(out),
          a_(ops.a, ops.boxA, ops.tol.linear),
          b_(ops.b, ops.boxB, ops.tol.linear),
          tracer_(a_, b_, out, ops.cancelled) {}

    void run() {
        // The apexes first: one that is also a pole of the other surface is a point of the two.
        for (const bool smooth : {false, true}) {
            poles(a_, b_, false, smooth);
            poles(b_, a_, true, smooth);
        }
        for (std::size_t i = 0; i < clear_.size(); ++i) {
            const Vec3& p = tracer_.hubs()[i].p;
            known_.push_back({p, p, std::max(clear_[i], kBeside * ops_.tol.linear)});
        }
        bool partly = false;
        const Found found = subdivide(
            a_, b_, tracer_, known_,
            [&] {
                SurfaceIntersection shared;
                partly = !addOverlaps(ops_, shared);
                out_.overlaps = shared.overlaps;
                out_.steps += shared.steps;
                return partly;
            },
            out_.problem);
        if (partly || !std::all_of(found.shared.begin(), found.shared.end(),
                                   [&](const Critical& c) { return overlaps(c.a.uv, c.b.uv); })) {
            // Its region is found, and its boundary is not: what else there is ends at that.
            const std::size_t steps = out_.steps;
            out_ = SurfaceIntersection{};
            out_.steps = steps;
            out_.problem = kSharedByCurve;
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
        edges(a_, b_, false, found);
        edges(b_, a_, true, found);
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
        // Where it is, though that be past the box's edge by less than the tolerance: held to the
        // edge the branches would start as far from the point.
        hub.a = a_.at(a_.bring(c.a.uv, sp.onA));
        hub.b = b_.at(b_.bring(c.b.uv, sp.onB));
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
        if (c.together) {
            hub.fewest = hub.most = 0;
            for (const Hub::Ray& ray : hub.rays) {
                const double out = std::max(outOf(a_, hub.a, ray.out), outOf(b_, hub.b, ray.out));
                if (out < kAlongBox) ++hub.most;
                if (out < -kAlongBox) ++hub.fewest;
            }
        }
        tracer_.hubs().push_back(std::move(hub));
        return index;
    }

    /// How a way out of the place @p at runs to the edges of the box of @p s that are there: the
    /// cosine of its angle to the way straight out of the box, the largest; -1 where there is none.
    static double outOf(const Side& s, const Spot& at, const Vec3& out) {
        const Vec2 rate = s.rates(at, out);
        double most = -1.0;
        for (const Edge& e : s.edges()) {
            if (e.kind != Edge::Kind::Box) continue;
            const double speed = (e.alongV ? at.d.du : at.d.dv).length();
            const double off = ((e.alongV ? at.uv.x : at.uv.y) - e.value) * speed;
            if (std::abs(off) > s.tolerance()) continue;
            most = std::max(most, e.out * (e.alongV ? rate.x : rate.y) * speed);
        }
        return most;
    }

    /// Makes a hub of each pole of @p s (the @p smooth ones, or the apexes) the other surface
    /// passes through, unless one is there already: a pole of both, or an apex of both. With the
    /// lines the common branches leave it along (Apex.h).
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
            if (swapped && !smooth && apexAt(other, p.point) != nullptr) continue;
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
            const CommonLines common = commonLines(s, p, other, on);
            for (const CommonLine& l : common.lines) {
                Hub::Ray ray;
                ray.out = l.out;
                ray.a = swapped ? l.other : l.on;
                ray.b = swapped ? l.on : l.other;
                hub.rays.push_back(ray);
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
            }
            tracer_.hubs().push_back(std::move(hub));
            clear_.push_back(common.clear);
        }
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
    /// that are one surface, nor those between two branches where there is none.
    void edges(const Side& s, const Side& other, bool swapped, const Found& found) {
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
                if (beside(known_, here.d.point) || beside(found.between, here.d.point)) return;
                // Nearly tangent, where the edge meets the other may be well past the box of that.
                Vec2 placed;
                if (!other.placer().placeUv(there, placed)) return;
                const Spot on = other.at(there);
                const Spot& a = swapped ? on : here;
                const Spot& b = swapped ? here : on;
                if (overlaps(a.uv, b.uv)) return;
                // Side by side on one surface, their boxes share an edge and no region.
                if (std::any_of(found.one.begin(), found.one.end(), [&](const auto& cells) {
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
                for (const CurvePoint& p : met.points) {
                    crossings(s, other, e, run, {p.t + x.shift, p.t + x.shift}, p.uv, seed);
                }
                for (const CurveOnSurface& o : met.overlaps) {
                    const Vec2 there =
                        o.pcurve.curve->evaluate(0.5 * (o.pcurve.start + o.pcurve.end));
                    crossings(s, other, e, run, {o.t0 + x.shift, o.t1 + x.shift}, there, seed);
                }
            }
        }
    }

    /// Calls @p seed for the branches at the place, or the stretch, @p on of the edge @p e of @p s,
    /// that meets @p other or keeps to it, its middle at @p near there: at the middle where a
    /// branch is there, or runs along the edge. Otherwise the surfaces are nearly tangent, and the
    /// middle is only where the edge is nearest the other: it passes through that beside there,
    /// twice as a rule or not at all.
    template <typename Seed>
    static void crossings(const Side& s, const Side& other, const Edge& e, const Interval& run,
                          const Interval& on, const Vec2& near, const Seed& seed) {
        const auto place = [&](double t) { return e.alongV ? Vec2{e.value, t} : Vec2{t, e.value}; };
        const auto foot = [&](double t) { return other.foot(s.point(place(t)), near); };
        const auto off = [&](double t) {
            const Spot there = other.at(foot(t));
            return (s.point(place(t)) - there.d.point).dot(there.n);
        };
        const double tol = s.tolerance();
        const double middle = 0.5 * (on.min + on.max);
        const Vec2 there = foot(middle);
        const Spot here = s.at(place(middle));
        // The branch is as far from it as the surfaces are apart, over the sine they cross at.
        const double sine = here.n.cross(other.at(there).n).length();
        if (std::abs(off(middle)) <= tol * sine) {
            seed(middle, there);
            return;
        }
        // As far as the edge keeps to the other, and past that.
        const double speed = (e.alongV ? here.d.dv : here.d.du).length();
        const auto past = [&](double t, double sign) {
            for (double step = tol / speed; std::isfinite(step); step *= 2.0) {
                const double end = t + sign * step;
                if (end <= run.min || end >= run.max) break;
                if (std::abs(off(end)) > tol) return end;
            }
            return sign < 0.0 ? run.min : run.max;
        };
        const double lo = past(on.min, -1.0);
        const double hi = past(on.max, 1.0);
        std::vector<double> at;
        for (int i = 0; i <= kAlongEdge; ++i) at.push_back(off(lo + (hi - lo) * i / kAlongEdge));
        const double none = kOffRounding * (1.0 + largest(here.d.point));
        const auto noise =
            std::count_if(at.begin(), at.end(), [&](double g) { return std::abs(g) <= none; });
        if (noise > kAlongEdge / 4) return;  // they touch along it
        everyRoot(at, lo, hi, false, none, off, [&](double t) { seed(t, foot(t)); });
    }
    static double largest(const Vec3& p) {
        return std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    }

    const Operands& ops_;
    SurfaceIntersection& out_;
    Side a_, b_;
    long edgePairsLeft_ = kMostEdgePairs;
    Tracer tracer_;
    std::vector<Known> known_;
    /// How far round each hub that is a pole nothing but the branches from it is.
    std::vector<double> clear_;
};

}  // namespace

void intersectGeneral(const Operands& ops, SurfaceIntersection& out) {
    General(ops, out).run();
}

}  // namespace hz::geo::intersect::detail
