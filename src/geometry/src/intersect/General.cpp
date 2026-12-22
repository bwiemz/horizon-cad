// Surface against surface, the general path (exact kernel, stage 4): any two surfaces, typed or
// NURBS.
//
// A branch that ends in the boxes ends at an edge of one of them, a pole, an apex or a singular
// point; one that does not closes on itself. So the places branches are traced from are:
// - the places where the four edges of each box meet the other surface (curve/surface
//   intersection), and the middles of the stretches where an edge lies on it;
// - the poles and the apexes the other surface passes through, and the points where the surfaces
// are
//   tangent and branches cross (hubs, March.h);
// - a place on each arc through a loop-free pair of cells of the two surfaces (Subdivide.h),
//   which holds one on every branch that closes.
// Each branch is traced once, on the true surfaces, both ways (March.h), and becomes a spline
// through exact points and tangents with its two pcurves on one parameter (Fit.h).

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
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

/// The places round a pole looked at for the directions the other surface leaves it by.
constexpr int kRound = 72;
/// The cosine by which a direction found by bisection leaves the other surface's tangent plane,
/// at most.
constexpr double kInPlane = 1e-6;
/// One that leaves it by no more than this lies in it as it is.
constexpr double kAtRoot = 1e-13;
/// The sine of the angle at a pole under which the other surface touches it there.
constexpr double kTangent = 1e-6;
/// Two directions this near are one.
constexpr double kOneRay = 1e-9;

class General {
public:
    General(const Operands& ops, SurfaceIntersection& out)
        : ops_(ops),
          out_(out),
          a_(ops.a, ops.boxA, ops.tol.linear),
          b_(ops.b, ops.boxB, ops.tol.linear),
          tracer_(a_, b_, out) {}

    void run() {
        poles(a_, b_, false);
        poles(b_, a_, true);
        for (const Hub& h : tracer_.hubs()) known_.push_back({h.p, kBeside * ops_.tol.linear});
        const Found found = subdivide(a_, b_, tracer_.size(), known_, out_.problem);
        for (const Critical& c : found.points) singular(c);
        tracer_.fromHubs();
        edges(a_, b_, false);
        edges(b_, a_, true);
        for (const Found::Seed& s : found.seeds) tracer_.from(s.a, s.b);
        tracer_.finish();
    }

private:
    /// Lists a point where the surfaces touch or branches cross, and makes a hub of the latter.
    void singular(const Critical& c) {
        SurfacePoint sp;
        if (!a_.placer().placeUv(c.a.uv, sp.onA) || !b_.placer().placeUv(c.b.uv, sp.onB)) return;
        sp.point = c.p;
        sp.tolerance = 0.5 * std::abs(c.separation);
        const bool crossing = c.kind == Critical::Kind::Crossing;
        sp.contact = crossing ? Contact::Crossing : Contact::Touching;
        const int index = static_cast<int>(out_.points.size());
        out_.points.push_back(sp);
        if (!crossing) return;
        Hub hub;
        hub.p = c.p;
        hub.a = a_.at(sp.onA);
        hub.b = b_.at(sp.onB);
        hub.point = index;
        for (const Vec3& out : c.out) {
            hub.rays.push_back({out, leaving(a_, hub.a, out), leaving(b_, hub.b, out), false});
        }
        tracer_.hubs().push_back(std::move(hub));
    }

    /// The parameters a branch leaves the place @p at by along @p out: those of the place, but at a
    /// pole the u of the line it leaves along.
    static Vec2 leaving(const Side& s, const Spot& at, const Vec3& out) {
        for (const Pole& p : s.poles()) {
            if ((p.point - at.d.point).length() > kPoleReach * s.tolerance()) continue;
            const Interval& across = p.alongV ? s.box().u : s.box().v;
            const double sign = p.value < 0.5 * (across.min + across.max) ? 1.0 : -1.0;
            Vec2 best = at.uv;
            double most = 0.0;
            Vec2 uv;
            const auto aside = [&](double f) {
                return (outward(s, p, f, uv) * sign).cross(out).dot(at.n);
            };
            roundPole(aside, [&](double f) {
                const double along = (outward(s, p, f, uv) * sign).dot(out);
                if (along > most) {
                    most = along;
                    best = uv;
                }
            });
            return best;
        }
        return at.uv;
    }

    /// Calls @p found at every root of @p value round a pole.
    template <typename Value, typename FoundAt>
    static void roundPole(const Value& value, const FoundAt& found) {
        double f0 = 0.0;
        double g0 = value(f0);
        if (std::abs(g0) <= kAtRoot) found(f0);
        for (int i = 1; i <= kRound; ++i) {
            const double f1 = static_cast<double>(i) / kRound;
            const double g1 = value(f1);
            if (std::abs(g1) <= kAtRoot) {
                found(f1);
            } else if (std::abs(g0) > kAtRoot && (g0 < 0.0) != (g1 < 0.0)) {
                double lo = f0;
                double hi = f1;
                const bool below = g0 < 0.0;
                for (int k = 0; k < 60; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    if (mid <= lo || mid >= hi) break;
                    ((value(mid) < 0.0) == below ? lo : hi) = mid;
                }
                found(0.5 * (lo + hi));
            }
            f0 = f1;
            g0 = g1;
        }
    }

    /// The direction the surface leaves its pole by at the place @p f round it.
    static Vec3 outward(const Side& s, const Pole& p, double f, Vec2& uv) {
        const Interval& run = p.alongV ? s.box().v : s.box().u;
        const double t = run.min + (run.max - run.min) * f;
        uv = p.alongV ? Vec2{p.value, t} : Vec2{t, p.value};
        const Spot at = s.at(uv);
        const Vec3 d = p.alongV ? at.d.du : at.d.dv;
        const double len = d.length();
        return len > 0.0 ? d / len : Vec3{};
    }

    /// Makes a hub of each pole of @p s the other surface passes through, with the directions the
    /// common branches leave it by: those of the surface's lines that run into the pole which lie
    /// in the other's tangent plane.
    void poles(const Side& s, const Side& other, bool swapped) {
        for (const Pole& p : s.poles()) {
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
                              (swapped ? ray.a : ray.b) = placed;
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
            }
            tracer_.hubs().push_back(std::move(hub));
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

    /// Traces the branches that meet the edges of the box of @p s.
    void edges(const Side& s, const Side& other, bool swapped) {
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
                tracer_.from(swapped ? on : here, swapped ? here : on);
            };
            for (const Stretch& x : stretches(s, run, e.alongV)) {
                const Interval own{x.on.min - x.shift, x.on.max - x.shift};
                const CurveSurfaceIntersection met =
                    intersect(*line, own, other.shared(), other.box(), ops_.tol);
                if (!met.problem.empty()) {
                    addProblem(out_.problem, "a box's edge: " + met.problem);
                }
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
    Tracer tracer_;
    std::vector<Known> known_;
};

}  // namespace

void intersectGeneral(const Operands& ops, SurfaceIntersection& out) {
    General(ops, out).run();
}

}  // namespace hz::geo::intersect::detail
