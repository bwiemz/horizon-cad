// One of the two surfaces of a surface/surface intersection. See Side.h.

#include "Side.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "Clip.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// A box within this fraction of a period of a whole one is one: its two ends are one line.
constexpr double kWholePeriod = 1e-9;
/// The lines into a pole its tangent plane is taken from, by the fraction round it.
constexpr std::array<double, 4> kLinesAt = {0.05, 0.15, 0.3, 0.45};
/// Two normals this near are a smooth surface's one.
constexpr double kOneNormal = 1e-4;
/// How far off a pole its curvature is taken, in the domain. Rounding's part of a curvature grows
/// as the square of the nearness, and the curvature's own change as the distance.
constexpr double kOffPole = 1e-4;
/// The place is so near a pole where one parameter over its whole range moves the point by no more
/// than this part of what the other does.
constexpr double kBesidePole = 1e-4;
/// A line of a box's edge this near a direction (its sine) leaves a pole along it.
constexpr double kAlongEdge = 1e-6;
/// du x dv under this fraction of |du| |dv|, or du under this fraction of dv (each over its range),
/// is none.
constexpr double kNoNormal = 1e-12;
/// One step of a NURBS's parameters is held to this fraction of its domain.
constexpr double kMostStep = 0.25;
/// Points along an edge that show it to be one point.
constexpr int kEdgeSamples = 8;
/// A place beside a knot is this far from it (relative to 1 + |t|), on a surface that closes.
constexpr double kBesideKnot = 1e-14;
/// Two knots no farther apart than this (relative to 1 + |t|) are one.
constexpr double kSameKnot = 1e-12;
/// A surface is bent at a knot where its normals on either side are this far apart, as a sine.
constexpr double kBent = 1e-6;

double width(const Interval& r) {
    return r.max - r.min;
}

/// The unit vector of a curve's direction round a surface of revolution at the point @p p.
Vec3 radial(const Frame& f, double u) {
    return f.x * std::cos(u) + f.y * std::sin(u);
}

}  // namespace

Side::Side(std::shared_ptr<const Surface> s, const UvBox& box, double tol)
    : s_(std::move(s)),
      box_(box),
      tol_(tol),
      placer_(*s_, box, tol),
      nurbs_(s_->kind() == SurfaceKind::Nurbs),
      domainU_(s_->uRange()),
      domainV_(s_->vRange()) {
    findEdges();
    findPoles();
    findBends();
}

Spot Side::at(const Vec2& uv, const Vec2& towards) const {
    Spot out;
    out.uv = uv;
    if (!nurbs_) {
        out.d = s_->derivatives(uv.x, uv.y);
        out.n = s_->normal(uv.x, uv.y);
        return out;
    }
    double u = uv.x;
    double v = uv.y;
    if (!placer_.periodicU()) u = std::clamp(u, domainU_.min, domainU_.max);
    if (!placer_.periodicV()) v = std::clamp(v, domainV_.min, domainV_.max);
    const double du = uv.x - u;
    const double dv = uv.y - v;
    // Turns from the domain a knot's own value has rounding in it, and the seam is one too.
    const auto side = [](double t, double sign, bool periodic) {
        if (periodic) return t + sign * kBesideKnot * (1.0 + std::abs(t));
        return sign < 0.0 ? std::nextafter(t, t - 1.0) : t;
    };
    if (towards.x != 0.0) u = side(u, towards.x, placer_.periodicU());
    if (towards.y != 0.0) v = side(v, towards.y, placer_.periodicV());
    SurfaceDerivatives d;
    std::optional<SurfaceDerivatives> past;
    if (du != 0.0 || dv != 0.0) past = static_cast<const NurbsSurface&>(*s_).continued(uv.x, uv.y);
    if (past) {
        d = *past;
    } else {
        d = s_->derivatives(u, v);
        d.point = d.point + d.du * du + d.dv * dv + d.duu * (0.5 * du * du) + d.duv * (du * dv) +
                  d.dvv * (0.5 * dv * dv);
        d.du = d.du + d.duu * du + d.duv * dv;
        d.dv = d.dv + d.duv * du + d.dvv * dv;
    }
    out.d = d;
    const Vec3 n = d.du.cross(d.dv);
    const double len = n.length();
    const double alongU = d.du.length() * width(domainU_);
    const double alongV = d.dv.length() * width(domainV_);
    const bool regular = std::min(alongU, alongV) > kNoNormal * std::max(alongU, alongV) &&
                         len > kNoNormal * d.du.length() * d.dv.length();
    out.n = regular ? n / len : normalAtPole(u, v, alongU < alongV);
    return out;
}

Vec3 Side::normalAtPole(double u, double v, bool collapsedU) const {
    // The surface's own is that of a step into it. Where the surface is smooth the lines that run
    // into the pole lie in its tangent plane there, and two of them give it exactly.
    const Vec3 near = s_->normal(u, v);
    const Interval& round = collapsedU ? domainU_ : domainV_;
    const auto line = [&](double f) {
        const double t = round.min + f * width(round);
        return collapsedU ? s_->derivatives(t, v).dv : s_->derivatives(u, t).du;
    };
    Vec3 best;
    const Vec3 first = line(kLinesAt.front());
    for (const double f : kLinesAt) {
        const Vec3 l = line(f);
        const Vec3 n = first.cross(l);
        if (n.length() > best.length()) best = n;
    }
    const double len = best.length();
    if (!(len > 0.0)) return near;
    const Vec3 n = best / (best.dot(near) < 0.0 ? -len : len);
    return (n - near).length() <= kOneNormal ? n : near;
}

Vec3 Side::point(const Vec2& uv) const {
    return pastEnd(uv) ? at(uv).d.point : s_->evaluate(uv.x, uv.y);
}

bool Side::pastEnd(const Vec2& uv) const {
    return nurbs_ && ((!placer_.periodicU() && (uv.x < domainU_.min || uv.x > domainU_.max)) ||
                      (!placer_.periodicV() && (uv.y < domainV_.min || uv.y > domainV_.max)));
}

Vec2 Side::bring(Vec2 uv, const Vec2& near) const {
    if (placer_.periodicU()) {
        uv.x += placer_.periodOfU() * std::round((near.x - uv.x) / placer_.periodOfU());
    }
    if (placer_.periodicV()) {
        uv.y += placer_.periodOfV() * std::round((near.y - uv.y) / placer_.periodOfV());
    }
    return uv;
}

Vec2 Side::follow(const Spot& from, const Vec3& to) const {
    if (!nurbs_) return bring(s_->invert(to), from.uv);
    Vec2 step = rates(from, to - from.d.point);
    if (!std::isfinite(step.x)) step.x = 0.0;
    if (!std::isfinite(step.y)) step.y = 0.0;
    const double most =
        std::max(std::abs(step.x) / width(domainU_), std::abs(step.y) / width(domainV_));
    if (most > kMostStep) step = step * (kMostStep / most);
    return from.uv + step;
}

Vec2 Side::foot(const Vec3& p, const Vec2& near) const {
    if (!nurbs_) return bring(s_->invert(p), near);
    const auto& n = static_cast<const NurbsSurface&>(*s_);
    const std::pair<double, double> uv = n.project(p, near.x, near.y);
    return bring({uv.first, uv.second}, near);
}

Vec2 Side::rates(const Spot& at, const Vec3& t) const {
    const double uu = at.d.du.dot(at.d.du);
    const double vv = at.d.dv.dot(at.d.dv);
    const double uv = at.d.du.dot(at.d.dv);
    const double tu = t.dot(at.d.du);
    const double tv = t.dot(at.d.dv);
    // Over its whole range u must move the point by something for its rate to mean anything.
    const double spanU = std::sqrt(uu) * width(box_.u);
    const double spanV = std::sqrt(vv) * width(box_.v);
    if (!(spanU > kNoNormal * spanV)) {
        return {std::numeric_limits<double>::quiet_NaN(), vv > 0.0 ? tv / vv : 0.0};
    }
    if (!(spanV > kNoNormal * spanU)) {
        return {tu / uu, std::numeric_limits<double>::quiet_NaN()};
    }
    const double det = uu * vv - uv * uv;
    if (!(det > kNoNormal * uu * vv)) return {tu / uu, 0.0};  // one direction only
    return {(tu * vv - tv * uv) / det, (tv * uu - tu * uv) / det};
}

double Side::bend(const Spot& at, const Vec3& s, const Vec3& t) const {
    switch (s_->kind()) {
        case SurfaceKind::Plane:
            return 0.0;
        case SurfaceKind::Cylinder: {
            const auto& c = static_cast<const Cylinder&>(*s_);
            const Vec3 r = radial(c.frame(), at.uv.x);
            const Vec3 e = c.frame().z.cross(r);
            return -at.n.dot(r) / c.radius() * s.dot(e) * t.dot(e);
        }
        case SurfaceKind::Cone: {
            const auto& c = static_cast<const Cone&>(*s_);
            const Vec3 r = radial(c.frame(), at.uv.x);
            const Vec3 e = c.frame().z.cross(r);
            const double radius = c.radius() + at.uv.y * c.axialScale() * std::tan(c.halfAngle());
            return -at.n.dot(r) / radius * s.dot(e) * t.dot(e);
        }
        case SurfaceKind::Sphere: {
            const auto& c = static_cast<const Sphere&>(*s_);
            const Vec3 out = at.d.point - c.frame().origin;
            const double r = c.radius();
            const Vec3 a = s - at.n * s.dot(at.n);
            return -at.n.dot(out) / (r * r) * a.dot(t);
        }
        case SurfaceKind::Torus: {
            const auto& c = static_cast<const Torus&>(*s_);
            const Vec3 r = radial(c.frame(), at.uv.x);
            const Vec3 e = c.frame().z.cross(r);
            const double cv = std::cos(at.uv.y);
            const double sv = std::sin(at.uv.y);
            const Vec3 tube = c.frame().z * cv - r * sv;
            const double sense = at.n.dot(r * cv + c.frame().z * sv) < 0.0 ? -1.0 : 1.0;
            return -sense * (cv / (c.majorRadius() + c.minorRadius() * cv) * s.dot(e) * t.dot(e) +
                             s.dot(tube) * t.dot(tube) / c.minorRadius());
        }
        case SurfaceKind::Nurbs:
            break;
    }
    const double spanU = at.d.du.length() * width(domainU_);
    const double spanV = at.d.dv.length() * width(domainV_);
    if (!(std::min(spanU, spanV) > kBesidePole * std::max(spanU, spanV))) {
        // At a pole, and right beside it, the parameters say nothing of it: a little way off it
        // they do.
        const Vec2 in{at.uv.x + kOffPole * (0.5 * (domainU_.min + domainU_.max) - at.uv.x),
                      at.uv.y + kOffPole * (0.5 * (domainV_.min + domainV_.max) - at.uv.y)};
        return bendOf(this->at(in), s, t);
    }
    return bendOf(at, s, t);
}

double Side::bendOf(const Spot& at, const Vec3& s, const Vec3& t) const {
    const Vec2 a = rates(at, s);
    const Vec2 b = rates(at, t);
    if (!std::isfinite(a.x + a.y + b.x + b.y)) return std::numeric_limits<double>::quiet_NaN();
    return at.n.dot(at.d.duu) * a.x * b.x + at.n.dot(at.d.duv) * (a.x * b.y + a.y * b.x) +
           at.n.dot(at.d.dvv) * a.y * b.y;
}

double Side::margin(const Spot& at, bool alongV) const {
    const double speed = (alongV ? at.d.dv : at.d.du).length();
    const double whole = width(alongV ? box_.v : box_.u);
    return speed * whole > tol_ ? tol_ / speed : whole;
}

bool Side::inside(const Spot& at) const {
    const double mu = margin(at, false);
    const double mv = margin(at, true);
    return at.uv.x >= box_.u.min - mu && at.uv.x <= box_.u.max + mu && at.uv.y >= box_.v.min - mv &&
           at.uv.y <= box_.v.max + mv;
}

void Side::findEdges() {
    const auto add = [&](bool alongV, const Interval& r, bool periodic, double period) {
        const bool whole = periodic && width(r) >= period * (1.0 - kWholePeriod);
        const Edge::Kind kind = whole ? Edge::Kind::Seam : Edge::Kind::Box;
        edges_.push_back({alongV, r.min, -1, kind});
        edges_.push_back({alongV, r.max, 1, kind});
    };
    add(true, box_.u, placer_.periodicU(), placer_.periodOfU());
    add(false, box_.v, placer_.periodicV(), placer_.periodOfV());
    if (!nurbs_) return;
    // Every interior knot, in each period the box reaches.
    const auto& n = static_cast<const NurbsSurface&>(*s_);
    const auto knots = [&](bool alongV, const std::vector<double>& ks, const Interval& domain,
                           const Interval& r, bool periodic) {
        double last = std::numeric_limits<double>::quiet_NaN();
        for (const double k : ks) {
            if (k == last || k < domain.min || k > domain.max) continue;
            last = k;
            // The end of a domain that closes is its start a period on.
            if (periodic && k == domain.max) continue;
            const double period = width(domain);
            double at = k;
            if (periodic) at += period * std::floor((r.min - k) / period);
            for (; at < r.max; at += period) {
                if (at > r.min) edges_.push_back({alongV, at, 0, Edge::Kind::Knot});
                if (!periodic) break;
            }
        }
    };
    knots(true, n.knotsU(), domainU_, box_.u, placer_.periodicU());
    knots(false, n.knotsV(), domainV_, box_.v, placer_.periodicV());
}

void Side::findBends() {
    if (!nurbs_) return;
    const auto& n = static_cast<const NurbsSurface&>(*s_);
    // A knot as often as the degree is may be a corner, or as smooth as any: a cylinder's quarters.
    // Its normals on either side tell, in each span along it.
    const auto bent = [&](const Edge& e) {
        const std::vector<double>& along = e.alongV ? n.knotsV() : n.knotsU();
        const Vec2 before = e.alongV ? Vec2{-1.0, 0.0} : Vec2{0.0, -1.0};
        for (std::size_t i = 0; i + 1 < along.size(); ++i) {
            if (!(along[i] < along[i + 1])) continue;
            for (const double f : {0.1, 0.5, 0.9}) {
                const double x = along[i] + (along[i + 1] - along[i]) * f;
                const Vec2 uv = e.alongV ? Vec2{e.value, x} : Vec2{x, e.value};
                if (at(uv, before).n.cross(at(uv, before * -1.0).n).length() > kBent) return true;
            }
        }
        return false;
    };
    for (const Edge& e : edges_) {
        if (e.kind == Edge::Kind::Box) continue;
        const std::vector<double>& ks = e.alongV ? n.knotsU() : n.knotsV();
        const Interval& domain = e.alongV ? domainU_ : domainV_;
        const bool periodic = e.alongV ? placer_.periodicU() : placer_.periodicV();
        double k = e.value;
        if (periodic) k -= width(domain) * std::floor((k - domain.min) / width(domain));
        const double close = kSameKnot * (1.0 + std::abs(e.value));
        // The end of a domain that closes is a knot more than the degree, and its start.
        const auto often = std::count_if(ks.begin(), ks.end(), [&](double x) {
            return std::abs(x - k) <= close ||
                   (periodic && std::abs(x - k - width(domain)) <= close);
        });
        if (often >= (e.alongV ? n.degreeU() : n.degreeV()) && bent(e)) bends_.push_back(e);
    }
}

bool Side::bentAlong(bool alongV, double value) const {
    return std::any_of(bends_.begin(), bends_.end(), [&](const Edge& e) {
        return e.alongV == alongV &&
               std::abs(e.value - value) <= kSameKnot * (1.0 + std::abs(value));
    });
}

bool Side::bentBetween(const UvBox& box, const Vec2& uv) const {
    return std::any_of(bends_.begin(), bends_.end(), [&](const Edge& e) {
        const Interval& r = e.alongV ? box.u : box.v;
        const double x = e.alongV ? uv.x : uv.y;
        const double close = kSameKnot * (1.0 + std::abs(e.value));
        return (e.value >= r.max - close && x > e.value + close) ||
               (e.value <= r.min + close && x < e.value - close);
    });
}

void Side::findPoles() {
    const auto reaches = [&](double v) {
        return v >= box_.v.min - 1e-12 * (1.0 + std::abs(v)) &&
               v <= box_.v.max + 1e-12 * (1.0 + std::abs(v));
    };
    if (s_->kind() == SurfaceKind::Sphere) {
        for (const double v : {domainV_.min, domainV_.max}) {
            if (reaches(v)) poles_.push_back({s_->evaluate(box_.u.min, v), false, v, true});
        }
        return;
    }
    if (s_->kind() == SurfaceKind::Cone) {
        const auto& c = static_cast<const Cone&>(*s_);
        const double t = std::tan(c.halfAngle());
        if (t == 0.0) return;
        const double v = -c.radius() / (t * c.axialScale());
        if (reaches(v)) {
            poles_.push_back({c.frame().origin - c.frame().z * (c.radius() / t), false, v, false});
        }
        return;
    }
    if (s_->kind() == SurfaceKind::Torus) {
        // Where the tube comes to the axis, and turns sharply there.
        if (placer_.periodicV()) return;
        for (const double v : {domainV_.min, domainV_.max}) {
            if (reaches(v)) poles_.push_back({s_->evaluate(box_.u.min, v), false, v, false});
        }
        return;
    }
    if (!nurbs_) return;
    // An edge of the domain that is one point.
    for (const bool alongV : {false, true}) {
        const Interval& fixed = alongV ? domainU_ : domainV_;
        const Interval& run = alongV ? box_.v : box_.u;
        const Interval& in = alongV ? box_.u : box_.v;
        for (const double value : {fixed.min, fixed.max}) {
            if (value < in.min || value > in.max) continue;
            const auto on = [&](double f) {
                const double t = run.min + (run.max - run.min) * f;
                return alongV ? s_->evaluate(value, t) : s_->evaluate(t, value);
            };
            const Vec3 p = on(0.0);
            double spread = 0.0;
            for (int i = 1; i <= kEdgeSamples; ++i) {
                spread = std::max(spread, (on(static_cast<double>(i) / kEdgeSamples) - p).length());
            }
            if (spread > 1e-3 * tol_) continue;
            // Smooth where the normal is one all along it.
            double turn = 0.0;
            const auto normalAt = [&](double f) {
                const double t = run.min + (run.max - run.min) * f;
                const double inward = value == fixed.min ? 1e-6 : -1e-6;
                const double beside = value + inward * (fixed.max - fixed.min);
                return alongV ? s_->normal(beside, t) : s_->normal(t, beside);
            };
            const Vec3 n0 = normalAt(0.0);
            for (int i = 1; i <= kEdgeSamples; ++i) {
                turn =
                    std::max(turn, (normalAt(static_cast<double>(i) / kEdgeSamples) - n0).length());
            }
            poles_.push_back({p, alongV, value, turn < 1e-4});
        }
    }
}

Vec3 outward(const Side& s, const Pole& p, double f, Vec2& uv) {
    const Interval& run = p.alongV ? s.box().v : s.box().u;
    const double t = run.min + (run.max - run.min) * f;
    uv = p.alongV ? Vec2{p.value, t} : Vec2{t, p.value};
    const Spot at = s.at(uv);
    const Vec3 d = p.alongV ? at.d.du : at.d.dv;
    const double len = d.length();
    return len > 0.0 ? d / len : Vec3{};
}

bool leaving(const Side& s, const Spot& at, const Vec3& out, Vec2& from) {
    from = at.uv;
    for (const Pole& p : s.poles()) {
        if ((p.point - at.d.point).length() > kPoleReach * s.tolerance()) continue;
        const Interval& across = p.alongV ? s.box().u : s.box().v;
        const double sign = p.value < 0.5 * (across.min + across.max) ? 1.0 : -1.0;
        double most = 0.0;
        Vec2 uv;
        const auto aside = [&](double f) {
            return (outward(s, p, f, uv) * sign).cross(out).dot(at.n);
        };
        const auto along = [&](double f) {
            const double with = (outward(s, p, f, uv) * sign).dot(out);
            if (with > most) {
                most = with;
                from = uv;
            }
        };
        roundPole(aside, along);
        // One along the box's edge may be just outside it by rounding.
        for (const double f : {0.0, 1.0}) {
            if (!(most > 0.0) && std::abs(aside(f)) <= kAlongEdge) along(f);
        }
        return most > 0.0;
    }
    return true;
}

}  // namespace hz::geo::intersect::detail
