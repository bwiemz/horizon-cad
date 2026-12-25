// A branch followed on the true surfaces. See March.h.
//
// The corrector. Each surface near a place is its tangent plane there, to first order; the place
// both surfaces and a third plane share is found by meeting the three planes, moving each spot to
// the point found (exactly, on a typed surface) and repeating: Newton's method, with an error that
// squares at each step, over the sine of the angle the surfaces cross at.
//
// Where a branch stops. A box's edge is a line of one parameter, met by a leg where the cubic of
// that parameter passes its value; the exact place is then met on both surfaces with that
// parameter held. A branch that runs beside an edge within its margin is in the box; one that goes
// farther out is cut back to where it last crossed the edge.

#include "March.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "Clip.h"
#include "TouchingRule.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/math/BoundingBox.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// A leg's cubic strays from the surfaces by at most this fraction of the tolerance: the rest is
/// left to what stage 5 does with the curve.
constexpr double kFitShare = 0.1;
/// Newton's method for a place on both surfaces: its steps at most, and the fraction of the target
/// it settles to.
constexpr int kMeetSteps = 16;
constexpr double kSettled = 1e-4;
/// A place that near both surfaces is as much farther from where they meet as the sine of their
/// angle is small: under one over this it settles nearer in proportion.
constexpr double kSettledSine = 2e3;
/// Two unit normals and a plane whose determinant is under this meet nowhere in particular.
constexpr double kNoMeeting = 1e-13;
/// Where the surfaces cross at a smaller sine than this, which way the branch runs is rounding's.
constexpr double kNoDirection = 1e-6;
/// Two boxes' edges run along one line, and the branches there across it, where their angle to one
/// another is under this part of the branches' to them.
constexpr double kAlongLine = 1e-3;
/// The cosine of the most a branch turns in one leg (half a radian).
constexpr double kMostTurn = 0.8775825618903728;
/// How far a leg bulges from its chord at most, over its length: an eighth of that turn.
constexpr double kMostBulge = 0.0625;
/// Two places of both surfaces this fraction of the tolerance apart are one.
constexpr double kSamePlace = 0.25;
/// Two places of a branch nearer than this part of the tolerance are one: its cubic between them
/// would have rounding's derivatives.
constexpr double kLeastSpan = 0.01;
/// A leg's cubic may stray in proportion to the sine of the surfaces' angle, down to this: a
/// curve that far from both stands the sine's part of it farther from where they meet.
constexpr double kLeastSine = 0.1;
/// The cubic's error is of the fourth order: a step is grown or cut by the fourth root of the
/// error's quotient, held to these.
constexpr double kSafety = 0.9;
constexpr double kMostGrowth = 2.5;
constexpr double kLeastCut = 0.2;
/// The shortest step, in tolerances.
constexpr double kLeastStep = 1e-4;
/// The legs of one branch and the steps of one intersection, at most: some eight times what the
/// hardest known to come out takes (2,500). Surfaces that all but coincide take any number, and
/// would take many seconds to come to a higher one.
constexpr std::size_t kMostLegs = 10000;
constexpr std::size_t kMostSteps = 20000;
/// A singular point no farther from a seam than this part of the period may be on it.
constexpr double kMostBesideSeam = 1e-6;
/// A hub ahead within this many steps is stepped to directly.
constexpr double kHubAhead = 2.0;
/// A knot looked for where a step fails is no farther ahead than this many steps.
constexpr double kKnotAhead = 1.5;
/// A parameter this near an edge's value (relative to it) is on it.
constexpr double kOnEdge = 1e-12;
/// The turn of a branch at a knot of a surface that is a corner of it.
constexpr double kCorner = 1e-7;
/// A spine's first step, and how far its cubic may stand from it: it lies in a region the surfaces
/// are within the tolerance of one another in, wider than that by far.
constexpr double kSpineStep = 0.05;
constexpr double kOffSpine = 0.25;
/// A spine runs through a pole where that takes it no farther from the surfaces than this part of
/// the tolerance.
constexpr double kPoleShare = 0.9;
/// Rounds of a search for where a spine passes a line of a parameter, or leaves the tolerance.
constexpr int kSpineRounds = 40;
/// A finished leg is measured at these places.
constexpr std::array<double, 5> kMeasureAt = {0.15, 0.3, 0.5, 0.7, 0.85};

double largest(const Vec3& p) {
    return std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
}

/// The vector with these components along three directions of determinant @p det.
Vec3 fromPlanes(const Vec3& n1, double r1, const Vec3& n2, double r2, const Vec3& n3, double r3,
                double det) {
    return (n2.cross(n3) * r1 + n3.cross(n1) * r2 + n1.cross(n2) * r3) / det;
}

std::string describePoint(const Vec3& p) {
    return "(" + std::to_string(p.x) + ", " + std::to_string(p.y) + ", " + std::to_string(p.z) +
           ")";
}

double componentOf(const Vec2& uv, bool alongV) {
    return alongV ? uv.x : uv.y;  // the parameter an edge along v fixes is u
}

/// The surface's place next to @p to, a little way from @p from. @p closely: beneath it, and not
/// only where the parameters' own rates lead. Where the surfaces are nearly tangent two places a
/// little apart may have the one normal, and there is no common point to be found from them.
Spot beneath(const Side& s, const Spot& from, const Vec3& to, bool closely) {
    const Spot at = s.at(s.follow(from, to));
    return closely ? s.at(s.follow(at, to)) : at;
}

/// Meets both surfaces and a third plane, given by @p plane from the spots at each step.
template <class Plane>
bool solve(const Side& sideA, const Side& sideB, Spot& a, Spot& b, Vec3& p, const Plane& plane,
           double settled) {
    p = (a.d.point + b.d.point) * 0.5;
    double last = std::numeric_limits<double>::infinity();
    const double reach = std::max(largest(a.d.point), largest(b.d.point));
    const double rounding = 8.0 * std::numeric_limits<double>::epsilon() * (1.0 + reach);
    for (int i = 0; i < kMeetSteps; ++i) {
        Vec3 o;
        Vec3 m;
        plane(a, b, o, m);
        const double det = m.dot(a.n.cross(b.n));
        if (!(std::abs(det) > kNoMeeting)) return false;
        const Vec3 step = fromPlanes(a.n, a.n.dot(a.d.point - p), b.n, b.n.dot(b.d.point - p), m,
                                     m.dot(o - p), det);
        const double length = step.length();
        if (!std::isfinite(length)) return false;
        p = p + step;
        a = sideA.at(sideA.follow(a, p));
        b = sideB.at(sideB.follow(b, p));
        const double gap = std::max((a.d.point - p).length(), (b.d.point - p).length());
        const double near = settled * std::min(1.0, kSettledSine * std::abs(det));
        if (gap <= std::max(near, rounding)) {
            p = (a.d.point + b.d.point) * 0.5;
            return true;
        }
        // Newton's steps shrink; where they no longer do it is not coming to a meeting.
        if (i >= 4 && length > 0.9 * last && gap > 1e3 * std::max(settled, rounding)) return false;
        last = length;
    }
    return false;
}

/// The most of @p off over (0, 1): of what it is at kMeasureAt, and where the parabola through the
/// largest of those and its neighbours has its peak.
template <class Off>
double peakOf(const Off& off) {
    std::array<double, kMeasureAt.size()> at{};
    for (std::size_t i = 0; i < at.size(); ++i) at[i] = off(kMeasureAt[i]);
    const std::size_t top =
        static_cast<std::size_t>(std::max_element(at.begin(), at.end()) - at.begin());
    const std::size_t mid = std::clamp<std::size_t>(top, 1, at.size() - 2);
    const double before = kMeasureAt[mid] - kMeasureAt[mid - 1];
    const double after = kMeasureAt[mid + 1] - kMeasureAt[mid];
    const double fall = (at[mid] - at[mid - 1]) / before;
    const double rise = (at[mid + 1] - at[mid]) / after;
    // Its slopes midway to either neighbour are these; between them it passes zero.
    const double turn = kMeasureAt[mid] + 0.5 * (fall * after + rise * before) / (fall - rise);
    if (!(fall > rise) || !(turn > 0.0 && turn < 1.0)) return at[top];
    return std::max(at[top], off(turn));
}

/// Whether two stations at one place, on either side of a knot, are those of a corner there.
bool differ(const Station& x, const Station& y) {
    const auto apart = [](const Vec2& a, const Vec2& b) {
        return (a - b).length() > kCorner * std::max(a.length(), b.length());
    };
    return (x.t - y.t).length() > kCorner || apart(x.ra, y.ra) || apart(x.rb, y.rb);
}

/// The first place in (0, 1] where the cubic from @p g0 (slope @p s0) to @p g1 (slope @p s1), the
/// slopes over the whole step, passes from not above zero to above it, where it goes on to exceed
/// @p margin; 2 where it does not. A start above zero gives 0.
double firstPast(double g0, double s0, double g1, double s1, double margin, double onEdge) {
    const auto value = [&](double f) {
        const double r = 1.0 - f;
        return g0 * (r * r * (1.0 + 2.0 * f)) + s0 * (f * r * r) + g1 * (f * f * (3.0 - 2.0 * f)) -
               s1 * (f * f * r);
    };
    // Its turning places: the roots of its derivative.
    const double a = 3.0 * (2.0 * (g0 - g1) + s0 + s1);
    const double b = 3.0 * (g1 - g0) - 2.0 * s0 - s1;
    std::array<double, 4> stops = {0.0, 1.0, 1.0, 1.0};
    std::size_t count = 1;
    const double disc = b * b - a * s0;
    if (disc > 0.0) {
        const double q = -(b + (b >= 0.0 ? std::sqrt(disc) : -std::sqrt(disc)));
        std::array<double, 2> roots = {a != 0.0 ? q / a : 2.0, q != 0.0 ? s0 / q : 2.0};
        if (roots[1] < roots[0]) std::swap(roots[0], roots[1]);
        for (const double r : roots) {
            if (r > 0.0 && r < 1.0) stops[count++] = r;
        }
    }
    ++count;  // the end
    stops[count - 1] = 1.0;
    double crossed = g0 > onEdge ? 0.0 : 2.0;
    for (std::size_t i = 1; i < count; ++i) {
        double lo = stops[i - 1];
        double hi = stops[i];
        const double top = value(hi);
        if (top <= 0.0) {
            crossed = 2.0;
            continue;
        }
        if (crossed > 1.0) {
            if (value(lo) >= 0.0) {
                crossed = lo;
            } else {
                for (int k = 0; k < 60 && lo < hi; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    if (mid <= lo || mid >= hi) break;
                    (value(mid) <= 0.0 ? lo : hi) = mid;
                }
                crossed = 0.5 * (lo + hi);
            }
        }
        if (top > margin) return crossed;
    }
    return 2.0;
}

}  // namespace

bool meet(const Side& sideA, const Side& sideB, const Vec3& o, const Vec3& m, Spot& a, Spot& b,
          Vec3& p) {
    return solve(
        sideA, sideB, a, b, p,
        [&](const Spot&, const Spot&, Vec3& at, Vec3& along) {
            at = o;
            along = m;
        },
        kSettled * kFitShare * sideA.tolerance());
}

bool meetNearest(const Side& sideA, const Side& sideB, Spot& a, Spot& b, Vec3& p) {
    const Vec3 from = (a.d.point + b.d.point) * 0.5;
    return solve(
        sideA, sideB, a, b, p,
        [&](const Spot& at, const Spot& bt, Vec3& o, Vec3& along) {
            o = from;
            along = at.n.cross(bt.n);
            const double len = along.length();
            if (len > 0.0) along = along / len;
        },
        kSettled * kFitShare * sideA.tolerance());
}

Station stationAt(const Side& sideA, const Side& sideB, const Vec3& p, const Spot& a,
                  const Spot& b) {
    Station s;
    s.p = p;
    s.a = a;
    s.b = b;
    const Vec3 along = a.n.cross(b.n);
    s.sine = along.length();
    if (s.sine > kNoMeeting) {
        s.t = along / s.sine;
    } else {
        s.sine = 0.0;
    }
    s.ra = sideA.rates(a, s.t);
    s.rb = sideB.rates(b, s.t);
    return s;
}

Tracer::Tracer(const Side& a, const Side& b, SurfaceIntersection& out,
               const std::atomic<bool>* cancelled)
    : a_(a),
      b_(b),
      out_(out),
      tol_(a.tolerance()),
      target_(kFitShare * a.tolerance()),
      contacts_(a, b, 0.0),
      cancelled_(cancelled) {
    const auto extent = [&](const Side& s) {
        math::BoundingBox box;
        for (const double f : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            for (const double g : {0.0, 0.25, 0.5, 0.75, 1.0}) {
                const UvBox& r = s.box();
                box.expand(s.surface().evaluate(r.u.min + (r.u.max - r.u.min) * f,
                                                r.v.min + (r.v.max - r.v.min) * g));
            }
        }
        return box;
    };
    const math::BoundingBox ba = extent(a);
    const math::BoundingBox bb = extent(b);
    reach_ = std::min((ba.max() - ba.min()).length(), (bb.max() - bb.min()).length());
    size_ = std::max({largest(ba.min()), largest(ba.max()), largest(bb.min()), largest(bb.max())});
    const double rounding = std::numeric_limits<double>::epsilon() * (1.0 + size_);
    target_ = std::max(target_, 16.0 * rounding);
    least_ = std::max(kLeastStep * tol_, 64.0 * rounding);
    contacts_ = Contacts(a, b, size_);
}

Station Tracer::stationOf(const Side& a, const Side& b, const Ridge& r, const Vec3& t) {
    Station s;
    const double sign = r.along.dot(t) < 0.0 ? -1.0 : 1.0;
    s.p = r.p;
    s.t = r.along * sign;
    s.a = r.a;
    s.b = r.b;
    s.ra = a.rates(s.a, s.t);
    s.rb = b.rates(s.b, s.t);
    s.sine = 1.0;
    s.h = r.h;
    s.slope = r.slope * sign;
    s.most = r.most;
    s.least = r.least;
    return s;
}

bool Tracer::spineAt(const Station& near, const Vec3& through, Station& out) const {
    const Spot a = a_.at(a_.follow(near.a, through));
    const Spot b = b_.at(b_.follow(near.b, through));
    Ridge r;
    if (!contacts_.ridge(a, b, through, near.t, r)) return false;
    out = stationOf(a_, b_, r, near.t);
    return true;
}

double Tracer::offSpine(const Station& from, const Station& to, int d, double length) const {
    const Vec3 on =
        hermite(Knot<Vec3>{0.0, from.p, from.t * d}, Knot<Vec3>{length, to.p, to.t * d}, 0.5);
    Station mid;
    if (!spineAt(from, on, mid) || !contacts_.within(mid.h)) {
        return std::numeric_limits<double>::infinity();
    }
    return (mid.p - on).length() * target_ / (kOffSpine * tol_);
}

bool Tracer::cutShort(const Station& from, int d, double h, Station& to, double& length) const {
    double in = 0.0;
    double out = h;
    for (int i = 0; i < kSpineRounds && out - in > least_; ++i) {
        const double mid = 0.5 * (in + out);
        Station at;
        double run = 0.0;
        if (step(from, d, mid, at, run) && contacts_.within(at.h)) {
            in = mid;
            to = at;
            length = run;
        } else {
            out = mid;
        }
    }
    return in > 0.0;
}

double Tracer::stray(const Station& from, const Station& to, int d, double length, double f) const {
    const Knot<Vec3> p0{0.0, from.p, from.t * d};
    const Knot<Vec3> p1{length, to.p, to.t * d};
    const Vec3 on = hermite(p0, p1, f);
    const auto off = [&](const Side& s, const Spot& x, const Vec2& rx, const Spot& y,
                         const Vec2& ry) {
        Knot<Vec2> k0{0.0, x.uv, rx * d};
        Knot<Vec2> k1{length, y.uv, ry * d};
        settlePole(k0, k1);
        return (s.point(hermite(k0, k1, f)) - on).length();
    };
    return std::max(off(a_, from.a, from.ra, to.a, to.ra), off(b_, from.b, from.rb, to.b, to.rb));
}

std::vector<double> Tracer::betweenKnots(const Station& from, const Station& to) const {
    std::vector<double> at;
    for (const bool onB : {false, true}) {
        const Vec2& x = (onB ? from.b : from.a).uv;
        const Vec2& y = (onB ? to.b : to.a).uv;
        for (const Edge& k : (onB ? b_ : a_).edges()) {
            if (k.kind != Edge::Kind::Knot) continue;
            const double x0 = componentOf(x, k.alongV);
            const double f = (k.value - x0) / (componentOf(y, k.alongV) - x0);
            if (f > 0.0 && f < 1.0) at.push_back(f);
        }
    }
    std::sort(at.begin(), at.end());
    for (std::size_t i = 0; i + 1 < at.size(); ++i) at[i] = 0.5 * (at[i] + at[i + 1]);
    if (!at.empty()) at.pop_back();
    return at;
}

double Tracer::firstStep(const Station& s) const {
    if (spine_) return kSpineStep * reach_;
    // The branch's curvature: n_A . C'' and n_B . C'' are the surfaces' own.
    const double ka = a_.bend(s.a, s.t, s.t);
    const double kb = b_.bend(s.b, s.t, s.t);
    const double cosine = s.a.n.dot(s.b.n);
    const double k =
        s.sine > 0.0 ? std::sqrt(std::max(0.0, ka * ka + kb * kb - 2.0 * ka * kb * cosine)) / s.sine
                     : 0.0;
    const double most = 0.25 * reach_;
    if (!(k * most > 1e-6) || !std::isfinite(k)) return most;
    // A circle's cubic over an arc strays r (h / r)^4 / 384.
    const double r = 1.0 / k;
    return std::min(most, kSafety * r * std::min(0.4, std::pow(384.0 * target_ / r, 0.25)));
}

bool Tracer::step(const Station& from, int d, double h, Station& to, double& length) const {
    const Vec3 t = from.t * d;
    if (spine_) {
        if (!spineAt(from, from.p + t * h, to) || !(to.t.dot(from.t) > kMostTurn)) return false;
        const double chord = (to.p - from.p).length();
        length = chord * (1.0 + std::max(0.0, 1.0 - to.t.dot(from.t)) / 12.0);
        return chord > 0.5 * h && chord < 2.0 * h;
    }
    // Along the tangent and its curvature.
    Vec3 guess = from.p + t * h;
    if (from.sine > 0.0) {
        const double det = t.dot(from.a.n.cross(from.b.n));
        const Vec3 k = fromPlanes(from.a.n, a_.bend(from.a, t, t), from.b.n, b_.bend(from.b, t, t),
                                  t, 0.0, det);
        if (std::isfinite(k.length()) && k.length() * h < 1.0) guess = guess + k * (0.5 * h * h);
    }
    Spot a = beneath(a_, from.a, guess, from.sine == 0.0);
    Spot b = beneath(b_, from.b, guess, from.sine == 0.0);
    Vec3 p;
    if (!meet(a_, b_, from.p + t * h, t, a, b, p)) return false;
    to = stationAt(a_, b_, p, a, b);
    if (to.sine == 0.0) return false;
    const double turn = to.t.dot(from.t);
    if (!(turn > kMostTurn)) return false;
    const double chord = (p - from.p).length();
    // The length of an arc over its chord: half its turn over the sine of that.
    length = chord * (1.0 + std::max(0.0, 1.0 - turn) / 12.0);
    return chord > 0.5 * h && chord < 2.0 * h;
}

bool Tracer::landing(const Station& from, int d, std::size_t hub, Station& to, double& length,
                     int& ray) const {
    const Hub& h = hubs_[hub];
    const Vec3 way = h.p - from.p;
    const double dist = way.length();
    if (!(dist > 0.0)) return false;
    ray = -1;
    // An arc comes to the end of its chord at the angle it leaves its start, on the other side:
    // that tells two branches apart whose ways out of the point are nearly one.
    const Vec3 chord = way / dist;
    const Vec3 onward = from.t * static_cast<double>(d);
    const Vec3 in = chord * (2.0 * chord.dot(onward)) - onward;
    double best = -1.0;
    for (std::size_t i = 0; i < h.rays.size(); ++i) {
        const double with = -h.rays[i].out.dot(in);
        if (-h.rays[i].out.dot(chord) > kMostTurn && with > best) {
            best = with;
            ray = static_cast<int>(i);
        }
    }
    if (ray < 0 || from.t.dot(way) * d < kMostTurn * dist) return false;
    const Hub::Ray& r = h.rays[static_cast<std::size_t>(ray)];
    if (spine_) to = stationOf(a_, b_, h.ridge, r.out * static_cast<double>(-d));
    to.p = h.p;
    to.t = r.out * static_cast<double>(-d);
    to.a = h.a;
    to.b = h.b;
    to.a.uv = a_.bring(r.a, from.a.uv);
    to.b.uv = b_.bring(r.b, from.b.uv);
    to.a.d = a_.at(to.a.uv).d;
    to.b.d = b_.at(to.b.uv).d;
    to.ra = a_.rates(to.a, to.t);
    to.rb = b_.rates(to.b, to.t);
    if (!spine_) to.sine = 0.0;
    const double turn = std::clamp(to.t.dot(from.t), -1.0, 1.0);
    if (!(turn > kMostTurn)) return false;
    length = dist * (1.0 + (1.0 - turn) / 12.0);
    // A spine stands midway between the surfaces, half their separation from each.
    const double midway = spine_ ? 0.5 * std::max(std::abs(from.h), std::abs(to.h)) : 0.0;
    for (const double f : {0.5, 0.25, 0.75}) {
        if (!(stray(from, to, d, length, f) <= target_ + h.slack + midway)) return false;
    }
    return true;
}

bool Tracer::passes(const Station& from, const Station& to, int d, double length, const Station& s,
                    double& f) const {
    // Far from the leg: no.
    const double bulge = kMostBulge * length;
    const Vec3 chord = to.p - from.p;
    const double run = chord.length();
    if (!(run > 0.0)) return false;
    const Vec3 off = s.p - from.p;
    const double ahead = off.dot(chord) / run;
    if (ahead < -tol_ || ahead > run + tol_) return false;
    if ((off - chord * (ahead / run)).length() > 2.0 * bulge + tol_) return false;
    // The leg's place in the plane through the point square to it.
    const Knot<Vec3> p0{0.0, from.p, from.t * d};
    const Knot<Vec3> p1{length, to.p, to.t * d};
    f = std::clamp(ahead / run, 0.0, 1.0);
    for (int i = 0; i < 4; ++i) {
        const Vec3 at = hermite(p0, p1, f);
        f = std::clamp(f + (s.p - at).dot(chord) / chord.lengthSquared(), 0.0, 1.0);
    }
    const auto placed = [&](const Spot& x, const Vec2& rx, const Spot& y, const Vec2& ry) {
        Knot<Vec2> k0{0.0, x.uv, rx * d};
        Knot<Vec2> k1{length, y.uv, ry * d};
        settlePole(k0, k1);
        return hermite(k0, k1, f);
    };
    const Vec2 ua = placed(from.a, from.ra, to.a, to.ra);
    const Vec2 ub = placed(from.b, from.rb, to.b, to.rb);
    // At a seam's two ends a point is two places.
    const auto near = [](const Side& side, const Vec2& uv, const Vec2& at) {
        const Placer& on = side.placer();
        return (!on.periodicU() || std::abs(uv.x - at.x) < 0.5 * on.periodOfU()) &&
               (!on.periodicV() || std::abs(uv.y - at.y) < 0.5 * on.periodOfV());
    };
    if (!near(a_, ua, s.a.uv) || !near(b_, ub, s.b.uv)) return false;
    // A leg ends at every knot it comes to, and one past it, round a corner of the surface perhaps,
    // is another: the search below could go round it.
    const auto pastKnot = [&](const Side& side, const Spot& x, const Spot& y, const Spot& at) {
        return std::any_of(side.edges().begin(), side.edges().end(), [&](const Edge& k) {
            if (k.kind != Edge::Kind::Knot) return false;
            const double leg = 0.5 * (componentOf(x.uv, k.alongV) + componentOf(y.uv, k.alongV));
            const double past = componentOf(at.uv, k.alongV) - k.value;
            return past * (leg - k.value) < 0.0 &&
                   std::abs(past) * (k.alongV ? at.d.du : at.d.dv).length() > kSamePlace * tol_;
        });
    };
    if (!spine_ && (pastKnot(a_, from.a, to.a, s.a) || pastKnot(b_, from.b, to.b, s.b))) {
        return false;
    }
    // The cubic keeps to the surfaces, but where they cross at a small angle it stands farther than
    // that from where they meet: the branch itself is met there, and is this one or another.
    const Vec3 on = hermite(p0, p1, f);
    if ((on - s.p).length() <= kSamePlace * tol_) return true;
    if (spine_) {
        Station at;
        return spineAt(f < 0.5 ? from : to, s.p, at) && (at.p - s.p).length() <= kSamePlace * tol_;
    }
    Spot a = a_.at(ua);
    Spot b = b_.at(ub);
    Vec3 p;
    const Vec3 along = s.sine > 0.0 ? s.t : chord / run;
    return meet(a_, b_, s.p, along, a, b, p) && (p - s.p).length() <= kSamePlace * tol_;
}

bool Tracer::farPast(const Side& side, const Knot<Vec2>& k0, const Knot<Vec2>& k1, const Edge& e,
                     double f) const {
    for (const double part : kMeasureAt) {
        const Vec2 uv = hermite(k0, k1, f + (1.0 - f) * part);
        const SurfaceDerivatives d = side.at(uv).d;
        const double past = e.out * (componentOf(uv, e.alongV) - e.value);
        if (past * (e.alongV ? d.du : d.dv).length() > tol_) return true;
    }
    return false;
}

Tracer::Event Tracer::firstEvent(const Station& from, const Station& to, int d, double length,
                                 const Station* home) const {
    Event first;
    const auto offer = [&](const Event& e) {
        if (e.f < first.f) first = e;
    };
    for (const bool onB : {false, true}) {
        const Side& side = onB ? b_ : a_;
        const Spot& x = onB ? from.b : from.a;
        const Spot& y = onB ? to.b : to.a;
        Knot<Vec2> k0{0.0, x.uv, (onB ? from.rb : from.ra) * d};
        Knot<Vec2> k1{length, y.uv, (onB ? to.rb : to.ra) * d};
        settlePole(k0, k1);
        for (const Edge& e : side.edges()) {
            const double g0 = componentOf(k0.value, e.alongV) - e.value;
            const double g1 = componentOf(k1.value, e.alongV) - e.value;
            const double s0 = componentOf(k0.slope, e.alongV) * length;
            const double s1 = componentOf(k1.slope, e.alongV) * length;
            const double on = kOnEdge * (1.0 + std::abs(e.value));
            Event found;
            found.kind = Event::Kind::Edge;
            found.onB = onB;
            found.edge = e;
            if (e.out != 0) {
                const double margin = side.margin(y, !e.alongV);
                found.f = firstPast(e.out * g0, e.out * s0, e.out * g1, e.out * s1, margin, on);
                const Interval& across = e.alongV ? side.box().u : side.box().v;
                if (found.f > 1.0 && margin >= across.max - across.min) {
                    // It ends at a pole, where the parameter means nothing and every margin is
                    // wide: it has passed the edge if it was farther past it on the way than the
                    // tolerance.
                    const double f =
                        firstPast(e.out * g0, e.out * s0, e.out * g1, e.out * s1, 0.0, on);
                    if (f <= 1.0 && farPast(side, k0, k1, e, f)) found.f = f;
                }
            } else {
                // A spine's kink at a knot is stepped up to.
                if (spine_) continue;
                // A knot is passed where the parameter goes from one side of it to the other.
                if (std::abs(g0) <= on || std::abs(g1) <= on || (g0 < 0.0) == (g1 < 0.0)) continue;
                const double sign = g0 < 0.0 ? 1.0 : -1.0;
                found.f = firstPast(sign * g0, sign * s0, sign * g1, sign * s1, 0.0, on);
            }
            offer(found);
        }
    }
    const Knot<Vec3> p0{0.0, from.p, from.t * d};
    const Knot<Vec3> p1{length, to.p, to.t * d};
    // Where the leg passes nearest a point.
    const auto nearest = [&](const Vec3& q, double& f) {
        const Vec3 chord = to.p - from.p;
        f = std::clamp((q - from.p).dot(chord) / chord.lengthSquared(), 0.0, 1.0);
        for (int i = 0; i < 4; ++i) {
            const Vec3 at = hermite(p0, p1, f);
            f = std::clamp(f + (q - at).dot(chord) / chord.lengthSquared(), 0.0, 1.0);
        }
        return (hermite(p0, p1, f) - q).length();
    };
    if (home != nullptr) {
        double f = 0.0;
        if (passes(from, to, d, length, *home, f) && f > 0.0) {
            Event e;
            e.kind = Event::Kind::Closed;
            e.f = f;
            offer(e);
        }
    }
    for (std::size_t i = 0; i < hubs_.size(); ++i) {
        if ((hubs_[i].p - to.p).length() > 2.0 * length) continue;
        double f = 0.0;
        const double off = nearest(hubs_[i].p, f);
        if (f > 0.0 && f < 1.0 && off <= std::max(hubs_[i].slack, target_)) {
            Event e;
            e.kind = Event::Kind::Hub;
            e.f = f;
            e.hub = static_cast<int>(i);
            offer(e);
        }
    }
    return first;
}

bool Tracer::stopAt(const Station& from, const Station& to, int d, double length, const Event& e,
                    Station& at) const {
    const Knot<Vec3> p0{0.0, from.p, from.t * d};
    const Knot<Vec3> p1{length, to.p, to.t * d};
    const Vec3 guess = hermite(p0, p1, e.f);
    const Side& held = e.onB ? b_ : a_;
    if (spine_) {
        // The spine's place where its parameter is the edge's, by its rate.
        const Station& near = e.f < 0.5 ? from : to;
        Vec3 through = guess;
        for (int i = 0; i < kSpineRounds; ++i) {
            if (!spineAt(near, through, at)) return false;
            const double off = e.edge.value - componentOf((e.onB ? at.b : at.a).uv, e.edge.alongV);
            const double rate = componentOf(e.onB ? at.rb : at.ra, e.edge.alongV);
            const double move = off / rate;
            if (!std::isfinite(move) || std::abs(move) > length) return false;
            if (std::abs(move) <= least_) {
                Spot& s = e.onB ? at.b : at.a;
                (e.edge.alongV ? s.uv.x : s.uv.y) = e.edge.value;
                s = held.at(s.uv);
                at.p = (at.a.d.point + at.b.d.point) * 0.5;
                return true;
            }
            through = at.p + at.t * move;
        }
        return false;
    }
    Spot a = a_.at(a_.follow(e.f < 0.5 ? from.a : to.a, guess));
    Spot b = b_.at(b_.follow(e.f < 0.5 ? from.b : to.b, guess));
    const auto hold = [&](Spot& s) {
        (e.edge.alongV ? s.uv.x : s.uv.y) = e.edge.value;
        s = held.at(s.uv);
    };
    // Newton's method with the edge's parameter held: the plane that holds the edge and the
    // surface's normal.
    Vec3 p;
    const auto plane = [&](Spot& sa, Spot& sb, Vec3& o, Vec3& m) {
        Spot& s = e.onB ? sb : sa;
        hold(s);
        const Vec3 along = e.edge.alongV ? s.d.dv : s.d.du;
        const double len = along.length();
        o = s.d.point;
        m = len > 0.0 ? s.n.cross(along) / len : Vec3{};
    };
    if (!solve(a_, b_, a, b, p, plane, kSettled * target_)) return false;
    hold(e.onB ? b : a);
    p = (a.d.point + b.d.point) * 0.5;
    if ((p - guess).length() > 0.5 * length + tol_) return false;
    // An edge that runs beside the branch, nearly along it, may meet it behind the leg or past it:
    // it is passed on the leg all the same, and that place is within the margin of it.
    const Vec3 chord = to.p - from.p;
    const double run = chord.length();
    const double along = (p - from.p).dot(chord) / run;
    at = stationAt(a_, b_, p, a, b);
    if (!(at.sine > 0.0)) return false;
    // So it is where the surfaces are tangent at the edge: the branch has no direction there but
    // the leg's.
    if (along < -kSamePlace * tol_ || along > run + kSamePlace * tol_ ||
        (at.sine < kNoDirection && at.t.dot(from.t) < kMostTurn)) {
        at = onLeg(from, to, d, length, e);
    }
    return true;
}

Station Tracer::besideKnot(const Station& at, const Event& e, double sign) const {
    const Side& side = e.onB ? b_ : a_;
    const Vec2 towards = e.edge.alongV ? Vec2{sign, 0.0} : Vec2{0.0, sign};
    Vec2 uv = (e.onB ? at.b : at.a).uv;
    // A few roundings short of the knot is on it: the sides are the knot's own.
    double& x = e.edge.alongV ? uv.x : uv.y;
    if (std::abs(x - e.edge.value) <= kOnEdge * (1.0 + std::abs(e.edge.value))) x = e.edge.value;
    const Spot s = side.at(uv, towards);
    return stationAt(a_, b_, at.p, e.onB ? at.a : s, e.onB ? s : at.b);
}

Station Tracer::bentAt(const Station& at, const Event& e, double sign) const {
    const Station s = besideKnot(at, e, sign);
    return s.sine > 0.0 && differ(s, at) ? s : at;
}

bool Tracer::toKnot(const Station& from, int d, double h, Station& to, double& length,
                    Event& e) const {
    double nearest = kKnotAhead * h;
    double sign = 0.0;
    for (const bool onB : {false, true}) {
        const Vec2& uv = (onB ? from.b : from.a).uv;
        const Vec2 rates = (onB ? from.rb : from.ra) * d;
        for (const Edge& k : (onB ? b_ : a_).edges()) {
            const double off = k.value - componentOf(uv, k.alongV);
            const double rate = componentOf(rates, k.alongV);
            if (k.out != 0 && !(rate * k.out > 0.0)) continue;
            if (std::abs(off) <= kOnEdge * (1.0 + std::abs(k.value))) continue;
            const double away = off / rate;
            if (!(away > 0.0) || !(away < nearest)) continue;
            nearest = away;
            sign = rate > 0.0 ? 1.0 : -1.0;
            e.kind = Event::Kind::Edge;
            e.f = 1.0;
            e.onB = onB;
            e.edge = k;
        }
    }
    if (sign == 0.0) return false;
    Station there = from;
    there.p = from.p + from.t * (d * nearest);
    if (!stopAt(from, there, d, nearest, e, to)) return false;
    to = besideKnot(to, e, -sign);
    const double turn = to.t.dot(from.t);
    if (to.sine == 0.0 || !(turn > kMostTurn)) return false;
    const double chord = (to.p - from.p).length();
    length = chord * (1.0 + std::max(0.0, 1.0 - turn) / 12.0);
    return chord > 0.0;
}

Station Tracer::onLeg(const Station& from, const Station& to, int d, double length,
                      const Event& e) const {
    Station at = e.f < 0.5 ? from : to;
    at.t = from.t * (1.0 - e.f) + to.t * e.f;
    at.t = at.t / at.t.length();
    for (const bool onB : {false, true}) {
        const Side& side = onB ? b_ : a_;
        Knot<Vec2> k0{0.0, (onB ? from.b : from.a).uv, (onB ? from.rb : from.ra) * d};
        Knot<Vec2> k1{length, (onB ? to.b : to.a).uv, (onB ? to.rb : to.ra) * d};
        settlePole(k0, k1);
        Vec2 uv = hermite(k0, k1, e.f);
        if (e.kind == Event::Kind::Edge && onB == e.onB) {
            (e.edge.alongV ? uv.x : uv.y) = e.edge.value;
        }
        Spot& s = onB ? at.b : at.a;
        s = side.at(uv);
        (onB ? at.rb : at.ra) = side.rates(s, at.t);
    }
    at.p = (at.a.d.point + at.b.d.point) * 0.5;
    return at;
}

void Tracer::cutBack(const Station& start, bool onB, const Edge& e, int d,
                     std::vector<Leg>& legs) const {
    // The last station still inside the edge itself, then where the leg from it passes the edge.
    const auto past = [&](const Station& s) {
        const double g = componentOf((onB ? s.b : s.a).uv, e.alongV) - e.value;
        return e.out * g > kOnEdge * (1.0 + std::abs(e.value));
    };
    while (!legs.empty() && past(legs.back().to)) {
        const Leg last = legs.back();
        legs.pop_back();
        const Station& from = legs.empty() ? start : legs.back().to;
        if (past(from)) continue;
        const Event found = [&] {
            Event ev;
            ev.kind = Event::Kind::Edge;
            ev.onB = onB;
            ev.edge = e;
            const Spot& x = onB ? from.b : from.a;
            const Spot& y = onB ? last.to.b : last.to.a;
            const double g0 = e.out * (componentOf(x.uv, e.alongV) - e.value);
            const double g1 = e.out * (componentOf(y.uv, e.alongV) - e.value);
            const double s0 =
                e.out * d * componentOf(onB ? from.rb : from.ra, e.alongV) * last.length;
            const double s1 =
                e.out * d * componentOf(onB ? last.to.rb : last.to.ra, e.alongV) * last.length;
            ev.f = firstPast(g0, s0, g1, s1, 0.0, kOnEdge * (1.0 + std::abs(e.value)));
            return ev;
        }();
        Station at;
        if (found.f > 0.0 && found.f <= 1.0) {
            // Where the edge is not to be stopped at (a touching curve's edge through a place it
            // changes sides at), the leg's own place there: it kept to the surfaces.
            if (!stopAt(from, last.to, d, last.length, found, at)) {
                at = onLeg(from, last.to, d, last.length, found);
            }
            const double turn = std::clamp(at.t.dot(from.t), -1.0, 1.0);
            legs.push_back({at, (at.p - from.p).length() * (1.0 + (1.0 - turn) / 12.0)});
        }
        return;
    }
}

Station Tracer::shifted(Station s, const Event& e) const {
    const Side& side = e.onB ? b_ : a_;
    Spot& spot = e.onB ? s.b : s.a;
    const double period = e.edge.alongV ? side.placer().periodOfU() : side.placer().periodOfV();
    const Edge& there = *std::find_if(side.edges().begin(), side.edges().end(), [&](const Edge& o) {
        return o.alongV == e.edge.alongV && o.out == -e.edge.out;
    });
    double& x = e.edge.alongV ? spot.uv.x : spot.uv.y;
    if (period > 0.0) {
        // On the seam it is on it at the other end; a start just past it stays where it is.
        x -= e.edge.out * period;
        if (std::abs(x - there.value) <= kOnEdge * (1.0 + std::abs(there.value))) {
            x = there.value;
        }
    }
    if (spine_ || e.edge.kind != Edge::Kind::Seam) return s;
    Event other = e;
    other.edge = there;
    return bentAt(s, other, e.edge.out);
}

bool Tracer::leaves(const Station& s, int d, Event& e) const {
    for (const bool onB : {false, true}) {
        const Vec2& uv = (onB ? s.b : s.a).uv;
        const Vec2 rates = (onB ? s.rb : s.ra) * d;
        for (const Edge& k : (onB ? b_ : a_).edges()) {
            if (k.out == 0 || !(componentOf(rates, k.alongV) * k.out > 0.0)) continue;
            if (std::abs(componentOf(uv, k.alongV) - k.value) >
                kOnEdge * (1.0 + std::abs(k.value))) {
                continue;
            }
            e.kind = Event::Kind::Edge;
            e.f = 0.0;
            e.onB = onB;
            e.edge = k;
            return true;
        }
    }
    return false;
}

bool Tracer::betweenEdges(const Station& s) const {
    if (spine_ || !(s.a.n.cross(s.b.n).length() <= kNoDirection)) return false;
    /// The unit way out of the box over its edge, and how far inside that the place is.
    struct Border {
        Vec3 out;
        double inside = 0.0;
    };
    const auto bordersOf = [&](const Side& on, const Spot& at) {
        std::vector<Border> all;
        for (const Edge& e : on.edges()) {
            if (e.kind != Edge::Kind::Box) continue;
            const Vec3 along = (e.alongV ? at.d.dv : at.d.du).normalized();
            const Vec3 off = (e.alongV ? at.d.du : at.d.dv) * static_cast<double>(e.out);
            const Vec3 out = off - along * off.dot(along);
            const double inside = e.out * (e.value - componentOf(at.uv, e.alongV)) * out.length();
            if (std::abs(inside) <= tol_) all.push_back({out.normalized(), inside});
        }
        return all;
    };
    const std::vector<Border> ofB = bordersOf(b_, s.b);
    for (const Border& x : bordersOf(a_, s.a)) {
        for (const Border& y : ofB) {
            if (x.out.dot(y.out) > 0.0) continue;
            // The branches run where the surfaces' curvatures are the same, at an angle to the
            // edge whose tangent is this.
            const Vec3 line = s.a.n.cross(x.out);
            const double same = s.a.n.dot(s.b.n) < 0.0 ? -1.0 : 1.0;
            const double most = b_.bend(s.b, x.out, x.out) * same - a_.bend(s.a, x.out, x.out);
            const double least = b_.bend(s.b, line, line) * same - a_.bend(s.a, line, line);
            const double steep = std::sqrt(std::abs(least / most));
            const double sine = std::isfinite(steep) ? steep / std::hypot(1.0, steep) : 1.0;
            if (x.out.cross(y.out).length() <= kAlongLine * sine &&
                x.inside + y.inside <= tol_ * sine) {
                return true;
            }
        }
    }
    return false;
}

Station Tracer::withinBoxes(Station s) const {
    for (const bool onB : {false, true}) {
        for (const Edge& k : (onB ? b_ : a_).edges()) {
            const double off = componentOf((onB ? s.b : s.a).uv, k.alongV) - k.value;
            if (k.kind != Edge::Kind::Box || std::abs(off) > kOnEdge * (1.0 + std::abs(k.value))) {
                continue;
            }
            Event e;
            e.kind = Event::Kind::Edge;
            e.onB = onB;
            e.edge = k;
            s = bentAt(s, e, -k.out);
        }
    }
    return s;
}

bool Tracer::atBend(const Station& s, Start& before, Start& after) const {
    for (const bool onB : {false, true}) {
        const Vec2& uv = (onB ? s.b : s.a).uv;
        for (const Edge& k : (onB ? b_ : a_).edges()) {
            if (k.kind == Edge::Kind::Box ||
                std::abs(componentOf(uv, k.alongV) - k.value) > kOnEdge * (1.0 + std::abs(k.value)))
                continue;
            Event e;
            e.kind = Event::Kind::Edge;
            e.onB = onB;
            e.edge = k;
            const double sign = k.out != 0 ? k.out : 1.0;
            before.s = besideKnot(s, e, -sign);
            after.s = k.out != 0 ? shifted(before.s, e) : besideKnot(s, e, sign);
            if (!differ(before.s, after.s)) continue;
            // Each leaves the knot on its own side, however the branch runs there.
            const auto away = [&](const Station& at, double way) {
                return way * componentOf(onB ? at.rb : at.ra, k.alongV) > 0.0 ? 1 : -1;
            };
            before.d = away(before.s, -sign);
            after.d = away(after.s, sign);
            return true;
        }
    }
    return false;
}

Tracer::End Tracer::march(const Station& start, int d, const Station* home, double slack,
                          std::vector<Leg>& legs) {
    End end;
    Station at = start;
    double h = firstStep(start);
    if (start.sine == 0.0) h = std::min(h, 0.02 * reach_);  // out of a hub, its curvature not known
    Event last;  // the edge it was last to stop at, and did not
    // It ends at an edge that it started a leg on, or past.
    const auto leave = [&](const Event& e) {
        cutBack(start, e.onB, e.edge, d, legs);
        end.kind = e.edge.kind == Edge::Kind::Seam ? End::Kind::Seam : End::Kind::Box;
        end.next = shifted(legs.empty() ? start : legs.back().to, e);
        end.onB = e.onB;
        end.edge = e.edge;
        return end;
    };
    while (true) {
        stopIfCancelled();
        if (++steps_ > kMostSteps || legs.size() > kMostLegs) {
            addProblem(out_.problem, "a branch takes more steps than are allowed");
            return end;
        }
        if (!(h > least_)) {
            // A spine beside a box's edge all along, within its margin, comes to the edge nowhere:
            // the box holds the place it was found at and no more of it.
            if (spine_ && legs.empty() && last.kind == Event::Kind::Edge &&
                last.edge.kind == Edge::Kind::Box) {
                return leave(last);
            }
            addProblem(out_.problem, "a branch cannot be followed past " + describePoint(at.p));
            return end;
        }
        Station to;
        double length = 0.0;
        int hub = -1;
        int ray = -1;
        // The nearest first: two points may be close together, and one step lead to either.
        std::vector<std::pair<double, std::size_t>> near;
        for (std::size_t i = 0; i < hubs_.size(); ++i) {
            const Vec3 way = hubs_[i].p - at.p;
            const double dist = way.length();
            if (dist > kHubAhead * h || !(way.dot(at.t) * d > 0.5 * dist)) continue;
            near.emplace_back(dist, i);
        }
        std::sort(near.begin(), near.end());
        for (const auto& [dist, i] : near) {
            if (dist > kHubAhead * h) break;
            if (landing(at, d, i, to, length, ray)) {
                hub = static_cast<int>(i);
                break;
            }
            // Beside it, or not near enough yet: no step goes past it.
            h = std::max(std::min(h, 0.5 * dist), 1.01 * least_);
        }
        double grown = 1.0;
        Event bend;
        if (hub < 0) {
            const auto allowedTo = [&](const Station& s) {
                return target_ * std::clamp(std::min(at.sine, s.sine), kLeastSine, 1.0) +
                       (legs.empty() ? slack : 0.0);
            };
            // Where the way ahead cannot be stepped along, a surface may be bent at a knot: up to
            // that it can.
            const auto toBend = [&] {
                if (spine_ || !toKnot(at, d, h, to, length, bend) ||
                    stray(at, to, d, length, 0.5) > allowedTo(to)) {
                    bend = {};
                    return false;
                }
                return true;
            };
            if (!step(at, d, h, to, length) && !toBend()) {
                Event out;
                if (!spine_ && leaves(at, d, out)) return leave(out);
                h *= 0.5;
                continue;
            }
            const double allowed = allowedTo(to);
            if (spine_ && !contacts_.within(to.h)) {
                const bool apart = (to.h > 0.0) == (to.most > 0.0);
                end.kind = apart ? End::Kind::Parted : End::Kind::Crossed;
                end.next = to;
                end.last = at;
                if (!cutShort(at, d, h, to, length)) return end;
            }
            double off = stray(at, to, d, length, 0.5);
            // A spine stands midway between the surfaces, half their separation from each.
            // Its leg may pass a knot, where its pcurves bend on either side of the middle, and
            // more than one, between which there may be anything.
            if (spine_) {
                for (const double f : {0.2, 0.8}) off = std::max(off, stray(at, to, d, length, f));
                for (const double f : betweenKnots(at, to)) {
                    if (off > allowed) break;
                    off = std::max(off, stray(at, to, d, length, f));
                }
                off -= 0.5 * std::max(std::abs(at.h), std::abs(to.h));
                off = std::max(off, offSpine(at, to, d, length));
            }
            grown = off > 0.0 ? kSafety * std::pow(allowed / off, 0.25) : kMostGrowth;
            if (!(off <= allowed) && !toBend()) {
                end.kind = End::Kind::Stuck;
                h *= std::isfinite(grown) ? std::clamp(grown, kLeastCut, kSafety) : kLeastCut;
                continue;
            }
        }
        Event e =
            firstEvent(at, to, d, length, home != nullptr && legs.size() >= 2 ? home : nullptr);
        // An edge that runs through the hub is met at the hub, whichever side of it the last of the
        // leg is by rounding.
        if (hub >= 0 && (1.0 - e.f) * length <= kSamePlace * tol_) e.kind = Event::Kind::None;
        const bool bent = bend.kind != Event::Kind::None && e.kind == Event::Kind::None;
        if (bent) e = bend;
        if (e.kind == Event::Kind::None) {
            legs.push_back({to, length});
            if (hub >= 0) {
                end.kind = End::Kind::Hub;
                end.hub = hub;
                end.ray = ray;
                return end;
            }
            if (end.kind != End::Kind::Stuck) {
                end.last = to;  // a spine left the tolerance
                return end;
            }
            at = to;
            h *= std::clamp(grown, kLeastCut, kMostGrowth);
            continue;
        }
        if (e.kind == Event::Kind::Closed) {
            const double turn = std::clamp(home->t.dot(at.t), -1.0, 1.0);
            legs.push_back({*home, (home->p - at.p).length() * (1.0 + (1.0 - turn) / 12.0)});
            end.kind = End::Kind::Closed;
            return end;
        }
        if (e.kind == Event::Kind::Hub) {
            // It passes within the hub's reach without having been stepped to: nearer it, it is.
            h = 0.5 * std::min(h, (hubs_[static_cast<std::size_t>(e.hub)].p - at.p).length());
            continue;
        }
        if (e.edge.kind != Edge::Kind::Knot && !(e.f > 0.0)) {
            // It started this leg on the edge or past it.
            return leave(e);
        }
        Station stop = to;
        if (!bent && !stopAt(at, to, d, length, e, stop)) {
            // Past the edge already, by less than its margin: that is behind, on a leg taken.
            const double past = componentOf((e.onB ? at.b : at.a).uv, e.edge.alongV) - e.edge.value;
            if (e.edge.out * past > kOnEdge * (1.0 + std::abs(e.edge.value))) return leave(e);
            last = e;
            h *= 0.5;
            continue;
        }
        const bool knot = e.edge.kind == Edge::Kind::Knot;
        if (!spine_ && !knot) stop = bentAt(stop, e, -e.edge.out);
        const double turn = std::clamp(stop.t.dot(at.t), -1.0, 1.0);
        const double part = (stop.p - at.p).length() * (1.0 + (1.0 - turn) / 12.0);
        if (part > 0.0) legs.push_back({stop, part});
        if (!knot) {
            end.kind = e.edge.kind == Edge::Kind::Seam ? End::Kind::Seam : End::Kind::Box;
            end.next = shifted(stop, e);
            end.onB = e.onB;
            end.edge = e.edge;
            return end;
        }
        // At a knot the branch goes on by the surface's derivatives on its other side.
        const double way =
            componentOf((e.onB ? at.b : at.a).uv, e.edge.alongV) < e.edge.value ? 1.0 : -1.0;
        const Station in = besideKnot(stop, e, -way);
        const Station onto = besideKnot(stop, e, way);
        if (differ(in, onto)) {
            if (!legs.empty()) legs.back().to = in;
            end.kind = End::Kind::Crease;
            end.next = onto;
            return end;
        }
        at = onto;
        h = std::max(h - part, 0.25 * h);
    }
}

bool Tracer::onAny(const Traces& traces, const Station& s) const {
    // A place on a seam has two places in the parameters, a period apart, and a branch that runs
    // along the seam is traced at one of them.
    std::vector<Station> places{s};
    for (const bool onB : {false, true}) {
        const Side& side = onB ? b_ : a_;
        for (const Edge& e : side.edges()) {
            if (e.kind != Edge::Kind::Seam) continue;
            const Spot& at = onB ? s.b : s.a;
            const double speed = (e.alongV ? at.d.du : at.d.dv).length();
            if (std::abs(componentOf(at.uv, e.alongV) - e.value) * speed > kSamePlace * tol_) {
                continue;
            }
            const std::size_t known = places.size();
            for (std::size_t i = 0; i < known; ++i) {
                Station other = places[i];
                Vec2& uv = onB ? other.b.uv : other.a.uv;
                const Placer& on = side.placer();
                (e.alongV ? uv.x : uv.y) -= e.out * (e.alongV ? on.periodOfU() : on.periodOfV());
                places.push_back(other);
            }
        }
    }
    for (const Trace& t : traces) {
        const Vec3& lo = t.bounds.min();
        const Vec3& hi = t.bounds.max();
        if (s.p.x < lo.x - tol_ || s.p.x > hi.x + tol_ || s.p.y < lo.y - tol_ ||
            s.p.y > hi.y + tol_ || s.p.z < lo.z - tol_ || s.p.z > hi.z + tol_) {
            continue;
        }
        for (std::size_t i = 0; i + 1 < t.stations.size(); ++i) {
            const Station& x = t.stations[i];
            const Station& y = t.stations[i + 1];
            const double length = t.at[i + 1] - t.at[i];
            double f = 0.0;
            if (std::any_of(places.begin(), places.end(), [&](const Station& place) {
                    return passes(x, y, 1, length, place, f);
                })) {
                return true;
            }
        }
    }
    return false;
}

void Tracer::thin(Trace& t) const {
    // A march that starts a hair from a box's edge goes to it in a step of rounding's length, and a
    // cubic over that has no direction at the branch's end. The two ends stay as they are.
    std::size_t kept = 1;
    const std::size_t n = t.stations.size();
    for (std::size_t i = 1; i < n; ++i) {
        if (t.at[i] - t.at[kept - 1] <= kLeastSpan * tol_) {
            if (i + 1 < n) continue;
            if (kept > 1) --kept;
        }
        t.at[kept] = t.at[i];
        t.stations[kept] = t.stations[i];
        ++kept;
    }
    t.at.resize(kept);
    t.stations.resize(kept);
}

bool Tracer::keep(Trace t) {
    if (t.stations.size() < 2) return false;
    thin(t);
    double far = 0.0;
    double longest = 0.0;
    for (std::size_t i = 0; i < t.stations.size(); ++i) {
        const Vec3& p = t.stations[i].p;
        t.bounds.expand(p);
        far = std::max(far, (p - t.stations.front().p).length());
        if (i > 0) longest = std::max(longest, t.at[i] - t.at[i - 1]);
    }
    // Between two stations the branch bulges out by at most its length times an eighth of its turn.
    const double bulge = kMostBulge * longest;
    t.bounds = {t.bounds.min() - Vec3{bulge, bulge, bulge},
                t.bounds.max() + Vec3{bulge, bulge, bulge}};
    // One no longer than the tolerance is a corner the branch grazes.
    if (far <= tol_) return false;
    traces_.push_back(std::move(t));
    return true;
}

void Tracer::onward(const End& e, int d, int hub) {
    if (e.kind == End::Kind::Seam || e.kind == End::Kind::Crease) {
        pending_.push_back({e.next, d, hub});
        if (hub >= 0) pending_.back().s.p = hubs_[static_cast<std::size_t>(hub)].p;
    }
    if (e.kind == End::Kind::Hub) {
        hubs_[static_cast<std::size_t>(e.hub)].rays[static_cast<std::size_t>(e.ray)].used = true;
    }
    if (e.kind == End::Kind::Box) found_.boxes = true;
    if (e.kind == End::Kind::Parted) found_.parted.push_back({e.last, e.next});
    if (e.kind == End::Kind::Crossed) found_.crossed.push_back({e.last, e.next});
}

bool Tracer::onlyBeside(const End& end, const End& begin, const std::vector<Leg>& ahead,
                        const std::vector<Leg>& behind) const {
    if (begin.kind != End::Kind::Seam || begin.onB != end.onB ||
        begin.edge.alongV != end.edge.alongV || begin.edge.value != end.edge.value) {
        return false;
    }
    const Side& side = end.onB ? b_ : a_;
    const auto beside = [&](const Leg& l) {
        const Spot& at = end.onB ? l.to.b : l.to.a;
        return std::abs(componentOf(at.uv, end.edge.alongV) - end.edge.value) <=
               side.margin(at, !end.edge.alongV);
    };
    return std::all_of(ahead.begin(), ahead.end(), beside) &&
           std::all_of(behind.begin(), behind.end(), beside);
}

void Tracer::trace(const Station& s, bool again) {
    std::vector<Leg> ahead;
    const End end = march(s, 1, &s, 0.0, ahead);
    std::vector<Leg> behind;
    End begin;
    if (end.kind != End::Kind::Closed) begin = march(s, -1, nullptr, 0.0, behind);
    if (!again && end.kind == End::Kind::Seam && onlyBeside(end, begin, ahead, behind)) {
        // Found on a seam that it touches from the other end: what there is of it here is
        // rounding's, and from there it passes the seam by.
        trace(end.next, true);
        return;
    }
    Trace t;
    // The legs behind lead back from the station: each one's far end first.
    double at = 0.0;
    for (std::size_t i = behind.size(); i-- > 0;) {
        t.stations.push_back(behind[i].to);
        t.at.push_back(at);
        at += behind[i].length;
    }
    t.stations.push_back(s);
    t.at.push_back(at);
    for (const Leg& l : ahead) {
        at += l.length;
        t.stations.push_back(l.to);
        t.at.push_back(at);
    }
    const auto pointOf = [&](const End& e) {
        return e.kind == End::Kind::Hub ? hubs_[static_cast<std::size_t>(e.hub)].point : -1;
    };
    t.startPoint = pointOf(begin);
    t.endPoint = pointOf(end);
    t.closed = end.kind == End::Kind::Closed;
    keep(std::move(t));
    onward(end, 1);
    if (end.kind != End::Kind::Closed) onward(begin, -1);
}

void Tracer::from(const Station& found) {
    // A place just past a seam is just inside its other end; one followed across a pole may be more
    // than a turn past it.
    Station s = found;
    const auto inside = [](const Side& on, Spot& at) {
        for (const Edge& e : on.edges()) {
            double& x = e.alongV ? at.uv.x : at.uv.y;
            const double past = e.out * (x - e.value);
            if (e.kind != Edge::Kind::Seam || !(past > 0.0)) continue;
            const double period = e.alongV ? on.placer().periodOfU() : on.placer().periodOfV();
            x -= e.out * period * std::ceil(past / period);
        }
    };
    inside(a_, s.a);
    inside(b_, s.b);
    if (s.sine == 0.0 || betweenEdges(s)) return;
    if (!spine_) s = withinBoxes(s);
    pending_.clear();
    Start before;
    Start after;
    if (atBend(s, before, after)) {
        // One traced already that ends here says nothing of the other side: onwards() looks at
        // each.
        pending_ = {before, after};
    } else {
        if (traced(s)) return;
        trace(s);
    }
    onwards();
}

Station Tracer::midwayOf(const Station& start, int d, const std::vector<Leg>& legs) const {
    Station midway = legs[(legs.size() - 1) / 2].to;
    if (legs.size() > 1) return midway;
    Event half;
    half.f = 0.5;
    const Station on = onLeg(start, midway, d, legs[0].length, half);
    if (spine_) return spineAt(on, on.p, midway) ? midway : on;
    Spot a = on.a;
    Spot b = on.b;
    Vec3 p;
    return meetNearest(a_, b_, a, b, p) ? stationAt(a_, b_, p, a, b) : midway;
}

void Tracer::onwards() {
    // Past a seam or a corner of a surface a branch goes on.
    for (std::size_t i = 0; i < pending_.size() && i < kMostLegs; ++i) {
        const Start next = pending_[i];
        const Hub* const hub = next.hub >= 0 ? &hubs_[static_cast<std::size_t>(next.hub)] : nullptr;
        // Whether the way on has been traced: a leg along it.
        std::vector<Leg> legs;
        // One that comes round to where it started is closed: it only touched the seam.
        const End end = march(next.s, next.d, &next.s, hub != nullptr ? hub->slack : 0.0, legs);
        if (!legs.empty() && traced(midwayOf(next.s, next.d, legs))) continue;
        Trace t;
        const auto add = [&](const Station& x, double at) {
            t.stations.push_back(x);
            t.at.push_back(at);
        };
        double at = 0.0;
        if (next.d > 0) {
            add(next.s, 0.0);
            for (const Leg& l : legs) {
                at += l.length;
                add(l.to, at);
            }
        } else {
            for (std::size_t k = legs.size(); k-- > 0;) {
                add(legs[k].to, at);
                at += legs[k].length;
            }
            add(next.s, at);
        }
        if (end.kind == End::Kind::Hub) {
            (next.d > 0 ? t.endPoint : t.startPoint) =
                hubs_[static_cast<std::size_t>(end.hub)].point;
        }
        if (hub != nullptr) (next.d > 0 ? t.startPoint : t.endPoint) = hub->point;
        t.closed = end.kind == End::Kind::Closed;
        const bool kept = keep(std::move(t));
        onward(end, next.d, kept ? -1 : next.hub);
    }
}

bool Tracer::from(Spot a, Spot b) {
    // One on both surfaces stays where it was found: at a box's edge, and beside a point where they
    // are tangent the nearest place of both may be well past it.
    Vec3 p = (a.d.point + b.d.point) * 0.5;
    if ((a.d.point - b.d.point).length() > target_ && !meetNearest(a_, b_, a, b, p)) return false;
    from(stationAt(a_, b_, p, a, b));
    return true;
}

void Tracer::fromHubs() {
    for (std::size_t i = 0; i < hubs_.size(); ++i) {
        for (std::size_t k = 0; k < hubs_[i].rays.size(); ++k) {
            if (hubs_[i].rays[k].used) continue;
            hubs_[i].rays[k].used = true;
            const Hub& hub = hubs_[i];
            const Hub::Ray& ray = hub.rays[k];
            Station s;
            s.p = hub.p;
            s.a = a_.at(ray.a);
            s.b = b_.at(ray.b);
            s.a.n = hub.a.n;
            s.b.n = hub.b.n;
            if (betweenEdges(s)) continue;
            // Which way n_A x n_B runs along it: a little way out. Along a seam that is also which
            // of its two ends the branch bends in from.
            // The point is known to within the tolerance's fraction, and may be just short of it.
            const auto side = [&](const Side& on, const Vec2& there, Spot& at) {
                for (const Edge& e : on.edges()) {
                    if (e.kind != Edge::Kind::Seam) continue;
                    const double past = e.out * (componentOf(there, e.alongV) - e.value);
                    double& x = e.alongV ? at.uv.x : at.uv.y;
                    const double period =
                        e.alongV ? on.placer().periodOfU() : on.placer().periodOfV();
                    const double speed = (e.alongV ? at.d.du : at.d.dv).length();
                    const double beside =
                        std::min(kSamePlace * tol_ / speed, kMostBesideSeam * period);
                    if (past > 0.0 &&
                        std::abs(x - e.value) <= std::max(beside, kOnEdge * (1.0 + std::abs(x)))) {
                        x -= e.out * period;
                        break;
                    }
                }
            };
            s.t = ray.out;
            int d = 0;
            for (double probe = 1e-3 * reach_; probe > least_ && d == 0; probe *= 0.1) {
                Spot a = beneath(a_, s.a, hub.p + ray.out * probe, true);
                Spot b = beneath(b_, s.b, hub.p + ray.out * probe, true);
                Vec3 p;
                if (!meet(a_, b_, hub.p + ray.out * probe, ray.out, a, b, p)) continue;
                const Station out = stationAt(a_, b_, p, a, b);
                const double with = out.t.dot(ray.out);
                if (!(std::abs(with) > kMostTurn)) continue;
                d = with > 0.0 ? 1 : -1;
                side(a_, a.uv, s.a);
                side(b_, b.uv, s.b);
            }
            if (d == 0) {
                addProblem(out_.problem,
                           "a branch cannot be followed out of " + describePoint(hub.p));
                continue;
            }
            s.t = ray.out * static_cast<double>(d);
            s.ra = a_.rates(s.a, s.t);
            s.rb = b_.rates(s.b, s.t);
            leave(i, s, d);
        }
    }
}

void Tracer::leave(std::size_t from, const Station& s, int d) {
    pending_.clear();
    std::vector<Leg> legs;
    const End end = march(s, d, nullptr, hubs_[from].slack, legs);
    Trace t;
    double at = 0.0;
    if (d > 0) {
        t.stations.push_back(s);
        t.at.push_back(0.0);
        for (const Leg& l : legs) {
            at += l.length;
            t.stations.push_back(l.to);
            t.at.push_back(at);
        }
    } else {
        for (std::size_t j = legs.size(); j-- > 0;) {
            t.stations.push_back(legs[j].to);
            t.at.push_back(at);
            at += legs[j].length;
        }
        t.stations.push_back(s);
        t.at.push_back(at);
    }
    const int far =
        end.kind == End::Kind::Hub ? hubs_[static_cast<std::size_t>(end.hub)].point : -1;
    (d > 0 ? t.startPoint : t.endPoint) = hubs_[from].point;
    (d > 0 ? t.endPoint : t.startPoint) = far;
    const bool kept = keep(std::move(t));
    onward(end, d, kept ? -1 : static_cast<int>(from));
    onwards();
}

void Tracer::polesOnSpines() {
    for (const bool onB : {false, true}) {
        const Side& side = onB ? b_ : a_;
        const Side& other = onB ? a_ : b_;
        for (const Pole& p : side.poles()) {
            Vec2 there;
            if (!p.smooth || !other.placer().place(p.point, there)) continue;
            const Spot on = other.at(there);
            if ((on.d.point - p.point).length() > tol_ + kSamePlace * tol_) continue;
            Vec2 uv;
            outward(side, p, 0.5, uv);
            const Spot here = side.at(uv);
            Ridge r;
            if (!contacts_.ridgeNear(onB ? on : here, onB ? here : on, r) ||
                !contacts_.within(r.h)) {
                continue;
            }
            const double off = ((onB ? r.b : r.a).d.point - p.point).length();
            if (off > kPoleReach * tol_ || off + 0.5 * std::abs(r.h) > kPoleShare * tol_) continue;
            Hub hub;
            hub.a = onB ? r.a : here;
            hub.b = onB ? here : r.b;
            hub.p = (hub.a.d.point + hub.b.d.point) * 0.5;
            hub.slack = off;
            hub.ridge = r;
            for (const double sign : {1.0, -1.0}) {
                const Vec3 out = r.along * sign;
                Hub::Ray ray;
                ray.out = out;
                const bool insideA = leaving(a_, hub.a, out, ray.a);
                const bool insideB = leaving(b_, hub.b, out, ray.b);
                ray.outside = !insideA || !insideB;
                hub.rays.push_back(ray);
            }
            hubs_.push_back(std::move(hub));
        }
    }
}

Spine Tracer::spine(const Ridge& r) {
    // The spine is traced as a branch is, among none.
    std::vector<Trace> traces;
    std::vector<Hub> hubs;
    std::swap(traces, traces_);
    std::swap(hubs, hubs_);
    spine_ = true;
    found_ = Spine{};
    polesOnSpines();
    const auto beside = [&](const Hub& h) { return (h.p - r.p).length() <= kSamePlace * tol_; };
    if (std::none_of(hubs_.begin(), hubs_.end(), beside)) {
        from(stationOf(a_, b_, r, r.along));
    } else {
        for (Hub& h : hubs_) h.rays[0].used = beside(h);
    }
    // On from every pole it has come to.
    for (bool more = true; more;) {
        more = false;
        for (std::size_t i = 0; i < hubs_.size(); ++i) {
            for (const std::size_t k : {std::size_t{0}, std::size_t{1}}) {
                if (hubs_[i].rays[k].used || !hubs_[i].rays[1 - k].used) continue;
                hubs_[i].rays[k].used = true;
                // One it started at is left both ways.
                if (beside(hubs_[i]) && k == 1) hubs_[i].rays[0].used = false;
                more = true;
                if (hubs_[i].rays[k].outside) {
                    found_.boxes = true;
                    continue;
                }
                const Hub& hub = hubs_[i];
                const Hub::Ray& ray = hub.rays[k];
                Station s = stationOf(a_, b_, hub.ridge, ray.out);
                s.p = hub.p;
                s.t = ray.out;
                s.a = a_.at(ray.a);
                s.b = b_.at(ray.b);
                s.a.n = hub.a.n;
                s.b.n = hub.b.n;
                s.ra = a_.rates(s.a, s.t);
                s.rb = b_.rates(s.b, s.t);
                leave(i, s, 1);
            }
        }
    }
    for (Trace& t : traces_) t.contact = Contact::Touching;
    found_.pieces = std::move(traces_);
    traces_ = std::move(traces);
    hubs_ = std::move(hubs);
    spine_ = false;
    return std::move(found_);
}

bool Tracer::on(const std::vector<Trace>& traces, const Ridge& r) {
    spine_ = true;
    const bool is = onAny(traces, stationOf(a_, b_, r, r.along));
    spine_ = false;
    return is;
}

Tracer::Knots Tracer::knotsOf(const Trace& t) {
    return knotsOf(t, 0, t.stations.size());
}

Tracer::Knots Tracer::knotsOf(const Trace& t, std::size_t first, std::size_t last) {
    Knots k;
    k.p.reserve(last - first);
    k.a.reserve(last - first);
    k.b.reserve(last - first);
    for (std::size_t i = first; i < last; ++i) {
        const Station& s = t.stations[i];
        k.p.push_back({t.at[i], s.p, s.t});
        k.a.push_back({t.at[i], s.a.uv, s.ra});
        k.b.push_back({t.at[i], s.b.uv, s.rb});
    }
    for (std::size_t i = 0; i + 1 < k.p.size(); ++i) {
        settlePole(k.a[i], k.a[i + 1]);
        settlePole(k.b[i], k.b[i + 1]);
    }
    return k;
}

Station Tracer::stationAlong(const Trace& t, double at) const {
    const auto next = std::upper_bound(t.at.begin() + 1, t.at.end() - 1, at);
    const auto i = static_cast<std::size_t>(next - t.at.begin()) - 1;
    const double f = std::clamp((at - t.at[i]) / (t.at[i + 1] - t.at[i]), 0.0, 1.0);
    // The knots at its two ends, as the whole trace's are: what settles one at a pole is the
    // segment on either side of it. All of them here would make a trace looked at all along take
    // the square of its length.
    const std::size_t first = i < 2 ? 0 : i - 2;
    const Knots k = knotsOf(t, first, std::min(t.stations.size(), i + 4));
    const std::size_t j = i - first;
    // Its slopes are the cubics' own: a knot put in here leaves them as they are.
    Station s = t.stations[f < 0.5 ? i : i + 1];
    s.p = hermite(k.p[j], k.p[j + 1], f);
    s.t = hermiteSlope(k.p[j], k.p[j + 1], f);
    s.a = a_.at(hermite(k.a[j], k.a[j + 1], f));
    s.b = b_.at(hermite(k.b[j], k.b[j + 1], f));
    s.ra = hermiteSlope(k.a[j], k.a[j + 1], f);
    s.rb = hermiteSlope(k.b[j], k.b[j + 1], f);
    return s;
}

std::vector<Trace> Tracer::cut(Trace t, const std::vector<Cut>& cuts) const {
    std::vector<int> points(t.stations.size(), -1);  // the one at each station
    // It meets the point exactly. At a pole its (u, v) are the way it comes in by.
    const auto put = [&](Station& s, const Vec3& p) {
        if ((p - s.p).length() == 0.0) return;
        s.p = p;
        if (std::isfinite(s.ra.x + s.ra.y)) s.a = a_.at(a_.follow(s.a, p));
        if (std::isfinite(s.rb.x + s.rb.y)) s.b = b_.at(b_.follow(s.b, p));
    };
    const auto end = [&](Station& s, int& point, const Cut& c) {
        if (point >= 0 || (c.p - s.p).length() > tol_) return;
        point = c.point;
        put(s, c.p);
    };
    for (const Cut& c : cuts) {
        end(t.stations.front(), t.startPoint, c);
        end(t.stations.back(), t.endPoint, c);
        if (c.at - t.at.front() <= tol_ || t.at.back() - c.at <= tol_) continue;
        const auto next = std::lower_bound(t.at.begin(), t.at.end(), c.at);
        const auto i = next - t.at.begin();
        if (*next != c.at) {
            const Station s = stationAlong(t, c.at);
            t.stations.insert(t.stations.begin() + i, s);
            t.at.insert(next, c.at);
            points.insert(points.begin() + i, -1);
        }
        put(t.stations[static_cast<std::size_t>(i)], c.p);
        points[static_cast<std::size_t>(i)] = c.point;
    }
    const auto first =
        std::find_if(points.begin(), points.end(), [](int p) { return p >= 0; }) - points.begin();
    if (first == static_cast<std::ptrdiff_t>(points.size())) return {std::move(t)};
    if (t.closed && t.startPoint < 0) {
        // Once round from the first of them, and not from where it was begun.
        std::vector<double> at{0.0};
        const auto n = t.at.size();
        for (auto i = static_cast<std::size_t>(first); at.size() < n; i = (i + 1) % (n - 1)) {
            at.push_back(at.back() + t.at[i + 1] - t.at[i]);
        }
        const auto round = [&](auto& of) {
            of.pop_back();
            std::rotate(of.begin(), of.begin() + first, of.end());
            of.push_back(of.front());
        };
        round(t.stations);
        round(points);
        t.at = std::move(at);
        t.startPoint = t.endPoint = points.front();
    }
    t.closed = false;
    points.back() = t.endPoint;
    std::vector<Trace> pieces;
    int start = t.startPoint;
    std::ptrdiff_t from = 0;
    for (std::ptrdiff_t to = 1; to < static_cast<std::ptrdiff_t>(points.size()); ++to) {
        const int end = points[static_cast<std::size_t>(to)];
        if (end < 0 && to + 1 < static_cast<std::ptrdiff_t>(points.size())) continue;
        Trace piece;
        piece.stations.assign(t.stations.begin() + from, t.stations.begin() + to + 1);
        piece.at.assign(t.at.begin() + from, t.at.begin() + to + 1);
        piece.startPoint = start;
        piece.endPoint = end;
        piece.contact = t.contact;
        pieces.push_back(std::move(piece));
        from = to;
        start = end;
    }
    return pieces;
}

void Tracer::dropCovered() {
    // A march may stop short: at an edge that the branch runs along or only touches where it was
    // found, and within an edge's margin a little sooner or later. And two branches that leave a
    // point the one way are followed as the one of them. Where the rest is found from another place
    // it is found whole, and the first part is in it.
    const auto covered = [&](const Trace& t) {
        if (t.contact != Contact::Crossing) return false;
        // The place between tells it from one that shares its ends.
        const Station between = midwayOf(t.stations[0], 1, {{t.stations[1], t.at[1] - t.at[0]}});
        return std::any_of(traces_.begin(), traces_.end(), [&](const Trace& other) {
            if (&other == &t || other.contact != t.contact) return false;
            const Traces one(&other, 1);
            return onAny(one, between) &&
                   std::all_of(t.stations.begin(), t.stations.end(),
                               [&](const Station& s) { return onAny(one, s); });
        });
    };
    // One at a time: of two that cover each other one stays.
    for (std::size_t i = 0; i < traces_.size();) {
        if (covered(traces_[i])) {
            traces_.erase(traces_.begin() + static_cast<std::ptrdiff_t>(i));
        } else {
            ++i;
        }
    }
}

void Tracer::countAtHubs() {
    for (const Hub& h : hubs_) {
        int count = 0;
        for (const Trace& t : traces_) {
            count += h.point >= 0 && t.startPoint == h.point ? 1 : 0;
            count += h.point >= 0 && t.endPoint == h.point ? 1 : 0;
        }
        if (count < h.fewest || count > h.most) {
            addProblem(out_.problem,
                       "the branches that meet at " + describePoint(h.p) + " cannot be told apart");
        }
    }
}

void Tracer::finish() {
    dropCovered();
    countAtHubs();
    for (const Trace& t : traces_) {
        stopIfCancelled();
        const Knots knots = knotsOf(t);
        const std::vector<Knot<Vec3>>& ps = knots.p;
        const std::vector<Knot<Vec2>>& as = knots.a;
        const std::vector<Knot<Vec2>>& bs = knots.b;
        const auto measured = [&](const Side& side, const std::vector<Knot<Vec2>>& ks) {
            const auto gap = [&](const Vec2& uv, const Vec3& p) {
                const double off = (side.point(uv) - p).length();
                // A box's margin may leave a place past the end of a B-spline surface: there is
                // none of it there.
                return side.pastEnd(uv)
                           ? std::max(off, (side.surface().evaluate(uv.x, uv.y) - p).length())
                           : off;
            };
            double most = gap(ks.back().value, ps.back().value);
            for (std::size_t i = 0; i + 1 < ks.size(); ++i) {
                const auto off = [&](double f) {
                    return gap(hermite(ks[i], ks[i + 1], f), hermite(ps[i], ps[i + 1], f));
                };
                most = std::max({most, gap(ks[i].value, ps[i].value), peakOf(off)});
            }
            return most;
        };
        const double offA = measured(a_, as);
        const double offB = measured(b_, bs);
        Branch br;
        br.t0 = t.at.front();
        br.t1 = t.at.back();
        br.onA.curve = splineOf(as);
        br.onB.curve = splineOf(bs);
        br.onA.start = br.onB.start = br.t0;
        br.onA.end = br.onB.end = br.t1;
        // The curve stands no farther from a surface than from its pcurve's place on it.
        br.onA.deviation = br.onA.standOff = offA;
        br.onB.deviation = br.onB.standOff = offB;
        br.tolerance = std::max(offA, offB);
        if (!withinTolerance(br.tolerance, math::ModelTolerance{tol_}, size_)) {
            addProblem(out_.problem,
                       "a branch strays " + std::to_string(br.tolerance) + " from a surface");
        }
        br.curve = std::make_shared<IntersectionCurve>(a_.shared(), b_.shared(), splineOf(ps),
                                                       br.onA.curve, br.onB.curve, br.tolerance);
        // It closes where it ends where it starts.
        br.closed = t.closed || (t.stations.back().p - t.stations.front().p).length() <= tol_;
        br.contact = t.contact;
        br.startPoint = t.startPoint;
        br.endPoint = t.endPoint;
        out_.branches.push_back(std::move(br));
    }
}

}  // namespace hz::geo::intersect::detail
