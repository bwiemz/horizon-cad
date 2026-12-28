// A line, circle or ellipse against an analytic surface, in closed form (exact kernel, stage 4),
// and what the closed forms share with the general path (CurveSurfaceGeneral.cpp).
//
// The curve's coordinates in the surface's frame are rational in one parameter: linear for a
// line, and for a conic, quadratic over 1 + w^2 in w = tan(s / 2) (s the angle from the centre of
// the half of the conic taken). The surface's implicit equation, made homogeneous, then gives a
// polynomial in that parameter of degree <= 4 (<= 8 for a torus) whose real roots are the
// meetings. What those roots are (a crossing, a touching, or one of two that the tolerance
// merges) is decided by the true signed distance along the curve at the polynomial's critical
// points, so the library's one touching rule holds here as it does on the general path: both
// hand their nodes to the touching rule (TouchingRule::classify). The chunks of the curve and the
// nodes their polynomials give are Implicit.h's, which curve/curve intersection shares.

#include "CurveSurface.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "Clip.h"
#include "ClosedCurve.h"
#include "Implicit.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Arc2D.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SignedDistance.h"

namespace hz::geo::intersect {

namespace detail {

namespace {

using math::Vec2;
using math::Vec3;

constexpr double kPi = std::numbers::pi;

/// The relative rounding allowed a parameter that is cut at the box's edge.
constexpr double kParameterRounding = 1e-11;
/// A NURBS surface's speed in one direction below this part of the other's is a pole's.
constexpr double kPoleSpeed = 1e-3;
/// How many cuts one step between two samples may need (a pole and an edge at once).
constexpr int kMaxCutsPerStep = 4;
/// Between two samples u jumps by more than a period over this when the curve passes a pole.
constexpr double kPoleJumpDivisor = 4.0;
/// Where a finished pcurve is tested against the box, besides its ends.
constexpr int kPcurveChecks = 64;
/// A surface speed below this is zero: a pole or an apex, where the parameter means nothing, so
/// any parameter there is within the box's margin.
constexpr double kDegenerateSpeed = 1e-12;
/// How finely an overlap is sampled for where it enters and leaves the box, besides the places
/// where it meets the box's edges (edgeMeetings). Those are not looked for on a NURBS surface,
/// whose edges lie in no plane: a stretch inside its box narrower than a 512th of the range,
/// between two samples that both miss it, is not seen.
constexpr int kClipSamples = 512;
/// How finely a curve is sampled for how far it reaches from a plane's origin, and how many times
/// that far the plane it is met with extends.
constexpr int kReachSamples = 64;
constexpr double kReachSlack = 4.0;
/// Rounds of bisection for a stretch's end at the box's edge: the bracket is cut to the rounding of
/// t.
constexpr int kClipRounds = 100;
/// A stretch of an overlap shorter than this (relative to 1 + |t|) is a point where the curve
/// grazes the box, not a stretch.
constexpr double kMinStretch = 1e-12;
/// What a curve runs on past a tip the surface ends at, within the tolerance of the surface yet, is
/// no longer than this many tolerances where the surface turns by an angle there and not a sliver.
constexpr double kPastATip = 64.0;
/// How far over the tolerance a stretch's end may measure by rounding, in tolerances.
constexpr double kAtTheTolerance = 1e-6;

}  // namespace

const char* curveName(CurveKind k) {
    switch (k) {
        case CurveKind::Line:
            return "line";
        case CurveKind::Circle:
            return "circle";
        case CurveKind::Ellipse:
            return "ellipse";
        case CurveKind::Nurbs:
            return "NURBS curve";
        case CurveKind::Intersection:
            return "intersection curve";
    }
    return "curve";
}

const char* surfaceName(SurfaceKind k) {
    switch (k) {
        case SurfaceKind::Plane:
            return "plane";
        case SurfaceKind::Cylinder:
            return "cylinder";
        case SurfaceKind::Cone:
            return "cone";
        case SurfaceKind::Sphere:
            return "sphere";
        case SurfaceKind::Torus:
            return "torus";
        case SurfaceKind::Nurbs:
            return "NURBS surface";
    }
    return "surface";
}

namespace {

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

}  // namespace

// --- Placer ------------------------------------------------------------------------------------

Placer::Placer(const Surface& s, const UvBox& box, double tol)
    : s_(s), nurbs_(dynamic_cast<const NurbsSurface*>(&s)), box_(box), tol_(tol) {
    periodU_ = s.periodicU();
    periodV_ = s.periodicV();
    periodOfU_ = s.uRange().max - s.uRange().min;
    periodOfV_ = s.vRange().max - s.vRange().min;
}

bool Placer::place(const Vec3& p, Vec2& out) const {
    return placeUv(s_.invert(p), out);
}

bool Placer::placeUv(const Vec2& uv, Vec2& out) const {
    if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
    const SurfaceDerivatives d = s_.derivatives(uv.x, uv.y);
    return fit(uv.x, box_.u, periodU_, periodOfU_, margin(d.du.length()), out.x) &&
           fit(uv.y, box_.v, periodV_, periodOfV_, margin(d.dv.length()), out.y);
}

Vec2 Placer::foot(const Vec3& p, const Vec2* near) const {
    if (nurbs_ != nullptr && near != nullptr && std::isfinite(near->x) && std::isfinite(near->y)) {
        const auto uv = nurbs_->project(p, near->x, near->y);
        const SurfaceDerivatives d = s_.derivatives(uv.first, uv.second);
        // At a pole the search cannot turn, and may have stopped short.
        const double du = d.du.length();
        const double dv = d.dv.length();
        if ((d.point - p).length() <= tol_ && std::min(du, dv) > kPoleSpeed * std::max(du, dv)) {
            return {uv.first, uv.second};
        }
        if (std::isfinite(uv.first) && std::isfinite(uv.second)) {
            int halvings = NurbsSurface::kMostHalvings;
            const auto best = nurbs_->locate(p, uv, &halvings);
            halvings_ += 1 + halvings;
            return {best.first, best.second};
        }
    }
    if (nurbs_ != nullptr) halvings_ += kALook;
    return s_.invert(p);
}

Vec2 Placer::footBeside(const Vec3& p, const Vec2& near) const {
    if (nurbs_ == nullptr || !std::isfinite(near.x) || !std::isfinite(near.y)) {
        return foot(p, &near);
    }
    const auto uv = nurbs_->project(p, near.x, near.y);
    const SurfaceDerivatives d = s_.derivatives(uv.first, uv.second);
    const double du = d.du.length();
    const double dv = d.dv.length();
    // At a pole the search cannot turn, and may have stopped short.
    if (!(std::min(du, dv) > kPoleSpeed * std::max(du, dv))) return foot(p, &near);
    return {uv.first, uv.second};
}

bool Placer::placeExactly(const Vec3& p, Vec2& out, const Vec2* near) const {
    return placeExactly(p, foot(p, near), out);
}

bool Placer::placeExactly(const Vec3& p, const Vec2& uv, Vec2& out) const {
    if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
    if (!fit(uv.x, box_.u, periodU_, periodOfU_, rounding(box_.u), out.x) ||
        !fit(uv.y, box_.v, periodV_, periodOfV_, rounding(box_.v), out.y)) {
        return false;
    }
    // A NURBS surface ends at its domain's edge where it does not close: a point past the edge
    // has its nearest point on the edge, off to the side rather than under it, and is not on the
    // face, however near.
    if (s_.kind() == SurfaceKind::Nurbs && besideEdge(p, uv)) return false;
    return true;
}

bool Placer::besideEdge(const Vec3& p, const Vec2& uv) const {
    const Interval ur = s_.uRange();
    const Interval vr = s_.vRange();
    const bool onEdge =
        (!periodU_ && (uv.x <= ur.min + rounding(ur) || uv.x >= ur.max - rounding(ur))) ||
        (!periodV_ && (uv.y <= vr.min + rounding(vr) || uv.y >= vr.max - rounding(vr)));
    if (!onEdge) return false;
    const SurfaceDerivatives d = s_.derivatives(uv.x, uv.y);
    const Vec3 n = d.du.cross(d.dv);
    const double nl = n.length();
    if (!(nl > 0.0)) return false;
    const Vec3 off = p - d.point;
    const Vec3 sideways = off - n * (off.dot(n) / (nl * nl));
    const double scale = 1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    return sideways.length() > kParameterRounding * scale;
}

double Placer::speedU(const Vec2& uv) const {
    return s_.derivatives(uv.x, uv.y).du.length();
}

double Placer::rounding(const Interval& box) {
    return kParameterRounding * (1.0 + std::max(std::abs(box.min), std::abs(box.max)));
}

Vec2 Placer::margins(const Vec2& uv) const {
    const SurfaceDerivatives d = s_.derivatives(uv.x, uv.y);
    return {margin(d.du.length()), margin(d.dv.length())};
}

double Placer::shift(double x, double want, const Interval& box, bool periodic, double period,
                     double slack) const {
    if (!periodic) return 0.0;
    if (x >= box.min - slack && x <= box.max + slack) return 0.0;
    return period * std::round((want - x) / period);
}

double Placer::margin(double speed) const {
    return speed > kDegenerateSpeed ? tol_ / speed : std::numeric_limits<double>::infinity();
}

bool Placer::fit(double x, const Interval& box, bool periodic, double period, double slack,
                 double& out) {
    if (periodic) {
        const double first =
            x - period * std::floor((x - box.min) / period);  // [min, min + period)
        if (first <= box.max + slack) {
            out = std::clamp(first, box.min, box.max);
            return true;
        }
        if (first - period >= box.min - slack) {
            out = std::clamp(first - period, box.min, box.max);
            return true;
        }
        return false;
    }
    if (x < box.min - slack || x > box.max + slack) return false;
    out = std::clamp(x, box.min, box.max);
    return true;
}

// --- Classifier: validation ----------------------------------------------------------------------

Classifier::Classifier(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
                       const math::ModelTolerance& tol, CurveSurfaceIntersection& out)
    : TouchingRule(c, range, tol, out.problem),
      s_(s),
      box_(box),
      out_(out),
      placer_(s, box, tol.linear),
      nappe_(Nappe::of(s, box)) {}

double Classifier::sd(double t) const {
    if (nappe_) return nappe_->distance(c_.evaluate(t));
    const auto d = signedDistance(s_, c_.evaluate(t));
    return d ? *d : std::numeric_limits<double>::quiet_NaN();
}

std::string surfaceProblem(const Surface& s) {
    if (s.kind() == SurfaceKind::Nurbs) return {};  // the general path checks its net
    const Frame* f = frameOf(s);
    if (f == nullptr || !finite(f->origin) || !finite(f->x) || !finite(f->y) || !finite(f->z)) {
        return "the surface's frame is not finite";
    }
    const auto bad = [](double v) { return !std::isfinite(v) || v == 0.0; };
    switch (s.kind()) {
        case SurfaceKind::Plane:
            if (bad(static_cast<const Plane&>(s).scale())) return "a plane with no scale";
            break;
        case SurfaceKind::Cylinder: {
            const auto& cyl = static_cast<const Cylinder&>(s);
            // (Of a radius below zero a point's nearest parameters are not to be found: invert()
            // takes the radius for a distance.)
            if (bad(cyl.radius()) || cyl.radius() < 0.0 || bad(cyl.axialScale())) {
                return "a degenerate cylinder";
            }
            break;
        }
        case SurfaceKind::Cone: {
            const auto& cone = static_cast<const Cone&>(s);
            const double t = std::tan(cone.halfAngle());
            if (!std::isfinite(cone.radius()) || !std::isfinite(t) || bad(cone.axialScale()) ||
                (cone.radius() == 0.0 && t == 0.0) || std::abs(cone.halfAngle()) >= kPi / 2) {
                return "a degenerate cone";
            }
            break;
        }
        case SurfaceKind::Sphere: {
            const double r = static_cast<const Sphere&>(s).radius();
            if (bad(r) || r < 0.0) return "a degenerate sphere";
            break;
        }
        case SurfaceKind::Torus: {
            const auto& torus = static_cast<const Torus&>(s);
            if (!(torus.minorRadius() > 0.0) || !(torus.majorRadius() > -torus.minorRadius()) ||
                !std::isfinite(torus.majorRadius()) || !std::isfinite(torus.minorRadius())) {
                return "a degenerate torus";
            }
            break;
        }
        case SurfaceKind::Nurbs:
            break;
    }
    return {};
}

std::string boxProblem(const Surface& s, const UvBox& box) {
    const auto check = [](const Interval& b, bool periodic, const Interval& natural,
                          const char* name) -> std::string {
        if (!std::isfinite(b.min) || !std::isfinite(b.max)) {
            return std::string("the box's ") + name + " is not finite";
        }
        if (b.max < b.min) return std::string("the box's ") + name + " is empty";
        if (periodic) {
            const double period = natural.max - natural.min;
            if (b.max - b.min > period * (1.0 + kPeriodSlack)) {
                return std::string("the box's ") + name + " is wider than its period";
            }
        }
        return {};
    };
    std::string why = check(box.u, s.periodicU(), s.uRange(), "u");
    if (why.empty()) why = check(box.v, s.periodicV(), s.vRange(), "v");
    return why;
}

bool Classifier::validateSurface() {
    const std::string why = surfaceProblem(s_);
    return why.empty() || fail(why);
}

bool Classifier::validateBox() {
    const std::string why = boxProblem(s_, box_);
    return why.empty() || fail(why);
}

double Classifier::slope(double t) const {
    // The separation's derivative along the curve: the unit tangent on the unit normal at the
    // nearest point (the distance's gradient).
    const CurveDerivatives d = c_.derivatives(t);
    Vec3 n;
    if (nappe_) {
        n = nappe_->gradient(d.point);
    } else {
        const Vec2 uv = footOf(t);
        n = s_.normal(uv.x, uv.y);
    }
    const double speed = d.d1.length();
    if (!(speed > 0.0) || !(n.length() > 0.0)) return std::numeric_limits<double>::quiet_NaN();
    return d.d1.dot(n) / (speed * n.length());
}

Vec2 Classifier::footOf(double t) const {
    if (nappe_) return nappe_->foot(c_.evaluate(t));
    return s_.invert(c_.evaluate(t));
}

void Classifier::addPoint(const Raw& r) {
    const Vec3 p = c_.evaluate(r.t);
    Vec2 uv;
    if (!placer_.placeUv(footOf(r.t), uv)) return;  // outside the box
    const double size = std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    const double apart = std::abs(sd(r.t));
    const double off = std::max((p - s_.evaluate(uv.x, uv.y)).length(), apart);
    // Within the tolerance of the surface, and of the box's edge along it, but not of the place on
    // the edge: past the edge after all.
    if (!withinTolerance(off, tol_, size) && withinTolerance(apart, tol_, size)) return;
    CurvePoint cp;
    cp.point = p;
    cp.t = r.t;
    cp.uv = uv;
    cp.contact = r.contact;
    cp.tolerance = off;
    if (!withinTolerance(off, tol_, size)) {
        addProblem(out_.problem, "a point at t = " + std::to_string(r.t) + " stands " +
                                     std::to_string(off) + " from the surface");
    }
    out_.points.push_back(cp);
}

// --- Classifier: an overlap --------------------------------------------------------------------

bool Classifier::inBox(double t, Vec2& at) const {
    // The next place is looked for from this one's foot, in the box or not.
    const Vec3 p = c_.evaluate(t);
    at = placer_.foot(p, &at);
    Vec2 uv;
    return placer_.placeExactly(p, at, uv);
}

double Classifier::edge(double outside, double inside) const {
    Vec2 near = noFoot();
    for (int i = 0; i < kClipRounds; ++i) {
        const double mid = 0.5 * (outside + inside);
        if (mid <= std::min(outside, inside) || mid >= std::max(outside, inside)) break;
        if (inBox(mid, near)) {
            inside = mid;
        } else {
            outside = mid;
        }
    }
    return inside;
}

std::vector<double> Classifier::edgeMeetings(double a, double b) const {
    std::vector<EdgePlane> planes;
    edgePlanes(s_, box_, planes);
    std::vector<double> meetings;
    for (const EdgePlane& p : planes) {
        double reach = tol_.linear;
        for (int i = 0; i <= kReachSamples; ++i) {
            const Vec3 at = c_.evaluate(a + (b - a) * i / kReachSamples);
            reach = std::max(reach, (at - p.o).length());
        }
        reach *= kReachSlack;
        const Vec3 hint = std::abs(p.n.z) < 0.5 ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
        const auto plane = std::make_shared<Plane>(Frame::fromAxis(p.o, p.n, hint));
        const CurveSurfaceIntersection met = intersectWithin(
            c_, {a, b}, plane, {{-reach, reach}, {-reach, reach}}, tol_, Options{}, nullptr);
        if (!met.problem.empty()) {
            addProblem(out_.problem, "where the overlap from t = " + std::to_string(a) + " to " +
                                         std::to_string(b) +
                                         " meets the box's edge: " + met.problem);
        }
        for (const CurvePoint& m : met.points) meetings.push_back(m.t);
        for (const CurveOnSurface& o : met.overlaps) {
            meetings.push_back(o.t0);
            meetings.push_back(o.t1);
        }
    }
    std::sort(meetings.begin(), meetings.end());
    return meetings;
}

std::vector<double> Classifier::clipPlaces(double a, double b,
                                           const std::vector<double>& meetings) {
    std::vector<double> places;
    places.reserve(kClipSamples + 2 * meetings.size() + 2);
    for (int i = 0; i <= kClipSamples; ++i) {
        places.push_back(i == kClipSamples ? b : a + (b - a) * i / kClipSamples);
    }
    // Between two meetings that follow one another the curve is over the box or off it all the way:
    // its middle tells which.
    double before = a;
    for (const double m : meetings) {
        if (!(m > a && m < b)) continue;
        places.push_back(0.5 * (before + m));
        places.push_back(m);
        before = m;
    }
    if (before > a) places.push_back(0.5 * (before + b));
    std::sort(places.begin(), places.end());
    places.erase(std::unique(places.begin(), places.end()), places.end());
    return places;
}

void Classifier::overlap(double a, double b, double tolerance) {
    // The stretches of [a, b] inside the box.
    std::vector<std::pair<double, double>> stretches;
    if (!(b > a)) return;
    const std::vector<double> meetings = edgeMeetings(a, b);
    const std::vector<double> at = clipPlaces(a, b, meetings);
    std::vector<char> in(at.size());
    Vec2 near = noFoot();
    for (std::size_t i = 0; i < at.size(); ++i) in[i] = inBox(at[i], near) ? 1 : 0;
    double begin = 0.0;
    for (std::size_t i = 0; i < at.size(); ++i) {
        if (in[i] != 0 && (i == 0 || in[i - 1] == 0)) {
            begin = i == 0 ? a : edge(at[i - 1], at[i]);
        }
        if (in[i] != 0 && (i + 1 == at.size() || in[i + 1] == 0)) {
            const double end = i + 1 == at.size() ? b : edge(at[i + 1], at[i]);
            if (end - begin > kMinStretch * (1.0 + std::abs(begin)))
                stretches.emplace_back(begin, end);
        }
    }
    for (const auto& st : stretches) {
        for (const auto& part : cutAtTips(st.first, st.second)) {
            splitStretch(part.first, part.second, meetings, tolerance);
        }
    }
}

std::vector<std::pair<double, double>> Classifier::cutAtTips(double a, double b) const {
    std::vector<std::pair<double, double>> parts;
    std::vector<double> at{a};
    if (s_.kind() == SurfaceKind::Torus && !s_.periodicV()) {
        const double most = static_cast<const Torus&>(s_).poleAngle();
        for (const double v : {-most, most}) {
            const Vec3 tip = s_.evaluate(0.0, v);
            const double t = inRange(c_.closestParameter(tip));
            if (t > a && t < b && (c_.evaluate(t) - tip).length() <= tol_.linear) at.push_back(t);
        }
        std::sort(at.begin(), at.end());
    }
    at.push_back(b);
    // The surface turns back at a tip, or goes on at an angle on the axis's other side: a curve
    // that runs straight on is within the tolerance of it for a little longer.
    const auto isPast = [&](double from, double to) {
        const double most = kPastATip * tol_.linear;
        const Vec3 p = c_.evaluate(from);
        return (c_.evaluate(0.5 * (from + to)) - p).length() <= most &&
               (c_.evaluate(to) - p).length() <= most;
    };
    for (std::size_t i = 0; i + 1 < at.size(); ++i) {
        if (at.size() > 2 && isPast(at[i], at[i + 1])) continue;
        parts.emplace_back(at[i], at[i + 1]);
    }
    if (parts.empty()) parts.emplace_back(a, b);
    return parts;
}

double Classifier::inRange(double t) const {
    if (!c_.periodic()) return t;
    const double period = c_.range().max - c_.range().min;
    return t + period * std::ceil((t0_ - t) / period);
}

bool Classifier::continuousAt(double t, const Vec2& ref, Vec2& out) const {
    out = placer_.foot(c_.evaluate(t), &ref);
    if (!std::isfinite(out.x) || !std::isfinite(out.y)) return false;
    if (placer_.periodicU()) {
        out.x += placer_.periodOfU() * std::round((ref.x - out.x) / placer_.periodOfU());
    }
    if (placer_.periodicV()) {
        out.y += placer_.periodOfV() * std::round((ref.y - out.y) / placer_.periodOfV());
    }
    return true;
}

int Classifier::leftU(const Vec2& uv) const {
    if (!placer_.periodicU()) return 0;
    const double r = Placer::rounding(box_.u);
    return uv.x < box_.u.min - r ? -1 : (uv.x > box_.u.max + r ? 1 : 0);
}

int Classifier::leftV(const Vec2& uv) const {
    if (!placer_.periodicV()) return 0;
    const double r = Placer::rounding(box_.v);
    return uv.y < box_.v.min - r ? -1 : (uv.y > box_.v.max + r ? 1 : 0);
}

void Classifier::splitStretch(double a, double b, const std::vector<double>& meetings,
                              double tolerance) {
    // Cuts a stretch (inside the box once reduced by the period) where its continuous u or v
    // passes the box's edge, and where it passes through a pole or an apex: a pcurve is
    // continuous and must not leave the box, and the reduced point does not tell where it would.
    Vec2 ref;
    // Along the box's edge it may be out of it by the tolerance.
    if (!placer_.placeExactly(c_.evaluate(a), ref) && !placer_.place(c_.evaluate(a), ref)) {
        addStretch(a, b, tolerance);
        return;
    }
    std::vector<std::pair<double, double>> pieces;
    double begin = a;
    double prevT = a;
    Vec2 prev = ref;
    // Where the curve's parameters on the surface could not be followed, if they could not: the
    // pieces before it are kept, the rest of the stretch is the problem's.
    double lostAt = std::numeric_limits<double>::quiet_NaN();
    const std::vector<double> places = clipPlaces(a, b, meetings);
    for (std::size_t i = 1; i < places.size() && std::isnan(lostAt); ++i) {
        const double t = places[i];
        for (int guard = 0; guard < kMaxCutsPerStep; ++guard) {
            Vec2 cur;
            if (!continuousAt(t, prev, cur)) break;
            // At a pole itself u means nothing: the one before it, until the curve is past it.
            if (placer_.periodicU() && placer_.speedU(cur) <= tol_.linear) cur.x = prev.x;
            // Through a pole: u jumps by half a turn or so between two samples, and the
            // speed in u is zero between them.
            if (placer_.periodicU() &&
                std::abs(cur.x - prev.x) > placer_.periodOfU() / kPoleJumpDivisor) {
                const double tp = leastSpeedU(prevT, t);
                if (placer_.speedU(placer_.raw(c_.evaluate(tp))) <= tol_.linear) {
                    pieces.emplace_back(begin, tp);
                    begin = tp;
                    prevT = t;
                    if (!placer_.placeExactly(c_.evaluate(t), prev)) lostAt = t;
                    break;
                }
            }
            const int lu = leftU(cur);
            const int lv = leftV(cur);
            if (lu == 0 && lv == 0) {
                prev = cur;
                prevT = t;
                break;
            }
            // The edge between the last sample and this one, and on from there a period over.
            double inside = prevT;
            double outside = t;
            for (int k = 0; k < kClipRounds; ++k) {
                const double mid = 0.5 * (inside + outside);
                if (mid <= inside || mid >= outside) break;
                Vec2 m;
                if (continuousAt(mid, prev, m) && leftU(m) == 0 && leftV(m) == 0) {
                    inside = mid;
                } else {
                    outside = mid;
                }
            }
            pieces.emplace_back(begin, inside);
            begin = inside;
            Vec2 edgeAt;
            if (!continuousAt(inside, prev, edgeAt)) {
                lostAt = inside;
                break;
            }
            if (lu != 0) edgeAt.x -= lu * placer_.periodOfU();
            if (lv != 0) edgeAt.y -= lv * placer_.periodOfV();
            prev = edgeAt;
            prevT = inside;
        }
    }
    if (std::isnan(lostAt)) {
        pieces.emplace_back(begin, b);
    } else {
        addProblem(out_.problem,
                   "the overlap from t = " + std::to_string(a) + " to " + std::to_string(b) +
                       " could not be followed on the surface past t = " + std::to_string(lostAt) +
                       "; only the pieces before it are kept");
    }
    // A curve that starts or ends a rounding past a pole has all of a piece within the tolerance of
    // it: that is the pole again and no stretch, and nothing on the surface follows it.
    const auto isThePole = [&](const std::pair<double, double>& piece) {
        const auto atPole = [&](double t) {
            return placer_.speedU(placer_.raw(c_.evaluate(t))) <= tol_.linear;
        };
        if (!placer_.periodicU() || !atPole(piece.first) || !atPole(piece.second)) return false;
        const Vec3 from = c_.evaluate(piece.first);
        for (int i = 1; i <= kReachSamples; ++i) {
            const double t = piece.first + (piece.second - piece.first) * i / kReachSamples;
            if ((c_.evaluate(t) - from).length() > tol_.linear) return false;
        }
        return true;
    };
    if (!std::all_of(pieces.begin(), pieces.end(), isThePole)) {
        pieces.erase(std::remove_if(pieces.begin(), pieces.end(), isThePole), pieces.end());
    }
    for (const auto& piece : pieces) {
        if (piece.second - piece.first > kMinStretch * (1.0 + std::abs(piece.first))) {
            addStretch(piece.first, piece.second, tolerance);
        }
    }
}

double Classifier::leastSpeedU(double a, double b) const {
    // The parameter in [a, b] where the surface moves least with u (golden section).
    const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
    const auto speedAt = [&](double t) { return placer_.speedU(placer_.raw(c_.evaluate(t))); };
    double lo = a;
    double hi = b;
    double x1 = hi - golden * (hi - lo);
    double x2 = lo + golden * (hi - lo);
    double f1 = speedAt(x1);
    double f2 = speedAt(x2);
    for (int i = 0; i < kBisectionRounds && hi - lo > 0.0; ++i) {
        if (f1 < f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - golden * (hi - lo);
            f1 = speedAt(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + golden * (hi - lo);
            f2 = speedAt(x2);
        }
        if (x1 == x2) break;
    }
    return 0.5 * (lo + hi);
}

bool pcurveInBox(const Pcurve& pc, const Placer& placer, const UvBox& box) {
    // The pcurve lies in the box: at its ends and 64 places between, to the margin of the box's
    // edges (tol over the surface's speed) and the rounding of a parameter.
    const double ru = Placer::rounding(box.u);
    const double rv = Placer::rounding(box.v);
    for (int i = 0; i <= kPcurveChecks; ++i) {
        const double s = pc.start + (pc.end - pc.start) * i / kPcurveChecks;
        const Vec2 uv = pc.curve->evaluate(s);
        const auto in = [&](const Vec2& m) {
            return uv.x >= box.u.min - m.x - ru && uv.x <= box.u.max + m.x + ru &&
                   uv.y >= box.v.min - m.y - rv && uv.y <= box.v.max + m.y + rv;
        };
        // The margin, a surface's evaluation, only for a place past an edge.
        if (!in({0.0, 0.0}) && !in(placer.margins(uv))) return false;
    }
    return true;
}

bool bringIntoBox(Pcurve& pc, const Placer& placer, const UvBox& box) {
    if (pcurveInBox(pc, placer, box)) return true;
    const double u = placer.periodicU() ? placer.periodOfU() : 0.0;
    const double v = placer.periodicV() ? placer.periodOfV() : 0.0;
    for (const Vec2& by : {Vec2{u, 0.0}, Vec2{-u, 0.0}, Vec2{0.0, v}, Vec2{0.0, -v}, Vec2{u, v},
                           Vec2{u, -v}, Vec2{-u, v}, Vec2{-u, -v}}) {
        if (by.x == 0.0 && by.y == 0.0) continue;
        Pcurve there = pc;
        there.curve = shiftedPcurve(*pc.curve, by);
        if (!there.curve || !pcurveInBox(there, placer, box)) continue;
        pc = std::move(there);
        return true;
    }
    return false;
}

Pcurve intoWindow(Pcurve pc, const Placer& placer, const UvBox& box, const Curve3& c, double a,
                  double b, const std::string& where, std::string& problem) {
    // The pcurve's own window may be a period off the box's: bring it in.
    const double sMid = 0.5 * (pc.start + pc.end);
    const Vec2 pm = pc.curve->evaluate(sMid);
    Vec2 want;
    Vec2 by{0.0, 0.0};
    if (placer.place(c.evaluate(0.5 * (a + b)), want)) {
        const Vec2 m = placer.margins(want);
        by.x = placer.shift(pm.x, want.x, box.u, placer.periodicU(), placer.periodOfU(),
                            std::min(m.x, 1.0));
        by.y = placer.shift(pm.y, want.y, box.v, placer.periodicV(), placer.periodOfV(),
                            std::min(m.y, 1.0));
    }
    if (by.x != 0.0 || by.y != 0.0) {
        const std::shared_ptr<const Curve2D> shifted = shiftedPcurve(*pc.curve, by);
        if (!shifted) {
            addProblem(problem, where + ": its pcurve cannot be moved into the box's window");
        } else {
            pc.curve = shifted;
        }
    }
    if (!bringIntoBox(pc, placer, box)) addProblem(problem, where + ": its pcurve leaves the box");
    return pc;
}

void Classifier::addStretch(double a, double b, double tolerance) {
    const std::string where =
        "the overlap from t = " + std::to_string(a) + " to " + std::to_string(b);
    // A closed NURBS's own form (its stretch lies in its domain): pcurveOn recognises a NURBS's
    // exact pcurve by its type, which the ClosedCurve wrapping it is not.
    // A stretch ends where the curve leaves the tolerance, and stands there at the tolerance
    // itself: rounding must not count as more.
    const double most = tol_.linear * (1.0 + kAtTheTolerance);
    Pcurve pc = pcurveOn(s_, unwrapped(c_), a, b, most);
    if (!pc.curve) {
        addProblem(out_.problem, where + " has no pcurve: " + pc.problem);
        return;
    }
    if (!pc.problem.empty()) addProblem(out_.problem, where + ": " + pc.problem);
    pc = intoWindow(std::move(pc), placer_, box_, c_, a, b, where, out_.problem);
    CurveOnSurface co;
    co.t0 = a;
    co.t1 = b;
    // The stretch's own measure (pcurveOn's: samples and the peaks of the gap between them), not
    // the whole run's, which a stretch the box or a surface's edge cuts may stand nearer than.
    co.tolerance = std::isfinite(pc.deviation) ? std::max(pc.deviation, pc.standOff) : tolerance;
    co.pcurve = std::move(pc);
    out_.overlaps.push_back(std::move(co));
}

}  // namespace detail

namespace {

using detail::addProblem;
using detail::Chunk;
using detail::CurveForm;
using detail::Node;
using detail::Poly;

/// How near a cone's apex a curve comes, in times as far as its two nappes are within the tolerance
/// of one another, for the place where it is nearest to the one that counts to be looked for; and
/// the rounds of cutting a third off the bracket about it.
constexpr double kBesideApex = 4.0;
constexpr int kNearestRounds = 90;
/// The least a torus's tube leans at a pole, as a sine, that counts in how near one a curve comes.
constexpr double kLeastSharp = 1e-3;

class Solver : public detail::Classifier {
public:
    using Classifier::Classifier;

    void run() {
        if (!validate()) return;
        if (runsOffIt()) {
            detail::intersectGeneral(c_, {t0_, t1_}, s_, box_, tol_, out_);
            return;
        }
        if (!buildChunks()) return;
        // A curve that lies on its surface comes out as a polynomial of rounding.
        bool allZero = !chunks_.empty();
        bool anyZero = false;
        for (const Chunk& ch : chunks_) {
            allZero = allZero && ch.zero;
            anyZero = anyZero || ch.zero;
        }
        if (anyZero && !allZero) {
            addProblem(out_.problem,
                       "the curve lies on the surface over part of its range only: rounding in "
                       "the closed form");
        }
        if (allZero) {
            nappe_.reset();  // it lies on the whole cone, and what is on the box's nappe is cut out
            confirmLying("the closed form of the curve and the surface is lost to rounding");
            return;
        }
        findPoints();
    }

private:
    // --- validation ------------------------------------------------------------------------

    bool validate() {
        if (!validateRange() || !validateSurface() || !validateBox()) return false;
        const std::string why = detail::curveFormOf(c_, t0_, t1_, form_);
        return why.empty() || fail(why);
    }

    // --- the polynomials -------------------------------------------------------------------

    /// The curve's coordinates in the surface's frame for one chunk, then the implicit equation.
    bool substitute(Chunk& ch) {
        Poly f;
        if (!detail::implicitEquation(s_, detail::rationalIn(form_, ch, *detail::frameOf(s_)), f)) {
            return false;
        }
        return detail::setPolynomial(ch, std::move(f));
    }

    bool buildChunks() {
        if (!detail::chunksOf(form_, t0_, t1_, chunks_))
            return fail("the curve's range is too wide");
        for (Chunk& ch : chunks_) {
            if (!substitute(ch)) return fail("the closed form could not be built");
        }
        return true;
    }

    /// The surface as a torus whose tube reaches its axis, or null: its equation holds on the part
    /// of the tube's circle across the axis too, which is no part of it.
    const Torus* turnedPart() const {
        if (s_.kind() != SurfaceKind::Torus || s_.periodicV()) return nullptr;
        return &static_cast<const Torus&>(s_);
    }

    /// Whether the curve lies on the surface's equation all along, and not on the surface: past a
    /// pole it runs on, round the rest of the tube's circle.
    bool runsOffIt() const {
        const Torus* torus = turnedPart();
        if (torus == nullptr) return false;
        const Frame& f = torus->frame();
        bool off = false;
        const int n = detail::kReachSamples;
        for (int i = 0; i <= n; ++i) {
            const double t = t0_ + (t1_ - t0_) * i / n;
            const math::Vec3 p = c_.evaluate(t) - f.origin;
            const double rho = std::hypot(p.dot(f.x), p.dot(f.y));
            const auto fromTube = [&](double x) {
                return std::abs(std::hypot(x - torus->majorRadius(), p.dot(f.z)) -
                                torus->minorRadius());
            };
            if (std::min(fromTube(rho), fromTube(-rho)) > tol_.linear) return false;
            off = off || std::abs(sd(t)) > tol_.linear;
        }
        return off;
    }

    // --- the points ------------------------------------------------------------------------

    /// Adds to @p nodes where the curve is nearest each pole of a torus whose tube reaches its
    /// axis, and beside it where it is nearest the torus. The distance to it may be least there,
    /// and the equation, which knows no pole, does not say.
    void addPoles(std::vector<double>& nodes) const {
        const Torus* torus = turnedPart();
        if (torus == nullptr) return;
        for (const double v : {-torus->poleAngle(), torus->poleAngle()}) {
            const math::Vec3 pole = torus->evaluate(0.0, v);
            const double t = inRange(c_.closestParameter(pole));
            if (!(t > t0_) || !(t < t1_)) continue;
            // It comes to its pole as a cone does to its apex, as sharply as its tube leans there.
            const double sharp = std::min(std::abs(std::sin(v)), std::abs(std::cos(v)));
            const double reach = kBesideApex * tol_.linear / std::max(sharp, kLeastSharp);
            if ((c_.evaluate(t) - pole).length() <= reach) {
                addNearest(t, reach, nodes);
            } else {
                addNode(t, nodes);
            }
        }
    }

    std::vector<Node> measuredAt(const std::vector<double>& nodes) const {
        std::vector<Node> measured(nodes.size());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            measured[i].t = nodes[i];
            measured[i].value = sd(nodes[i]);
        }
        return measured;
    }

    /// Whether the curve keeps within the tolerance of the whole surface, both of a cone's nappes.
    bool keepsToIt(const std::vector<double>& nodes) const {
        return std::all_of(nodes.begin(), nodes.end(), [&](double t) {
            const auto d = signedDistance(s_, c_.evaluate(t));
            return d && std::abs(*d) <= tol_.linear;
        });
    }

    /// Adds to @p nodes where the curve is nearest @p nappe, the one that counts, beside its apex:
    /// the equation is of both, and does not say.
    void addApex(const detail::Nappe& nappe, std::vector<double>& nodes) const {
        const double t = inRange(c_.closestParameter(nappe.apex()));
        if (!(t > t0_) || !(t < t1_)) return;
        const double reach = kBesideApex * nappe.reach(tol_.linear);
        if ((c_.evaluate(t) - nappe.apex()).length() <= reach) addNearest(t, reach, nodes);
    }

    /// Adds @p t to @p nodes, where it is no other one.
    static void addNode(double t, std::vector<double>& nodes) {
        const auto after = std::lower_bound(nodes.begin(), nodes.end(), t);
        const double close = detail::kNodeMerge * (1.0 + std::abs(t));
        if (*after - t > close && t - *(after - 1) > close) nodes.insert(after, t);
    }

    /// Adds @p t to @p nodes, where the curve is nearest an apex or a pole within its range, and
    /// where it is nearest the surface about there, some times as far off as @p reach at the most.
    void addNearest(double t, double reach, std::vector<double>& nodes) const {
        const double wide = kBesideApex * reach / c_.derivatives(t).d1.length();
        double lo = std::max(t0_, t - wide);
        double hi = std::min(t1_, t + wide);
        const auto off = [&](double at) { return std::abs(sd(at)); };
        // The nappe and what is within it are convex: a line's distance from outside has one least
        // place, and a circle's so near the apex too.
        for (int i = 0; i < kNearestRounds; ++i) {
            const double a = lo + (hi - lo) / 3.0;
            const double b = hi - (hi - lo) / 3.0;
            if (off(a) < off(b)) {
                hi = b;
            } else {
                lo = a;
            }
        }
        addNode(t, nodes);
        addNode(0.5 * (lo + hi), nodes);
    }

    void findPoints() {
        // The nodes: the ends of the range and the polynomial's critical points in it.
        std::vector<double> nodes = detail::chunkNodes(form_, chunks_, t0_, t1_, true);
        addPoles(nodes);
        if (nappe_) {
            if (keepsToIt(nodes)) {
                nappe_.reset();
            } else {
                addApex(*nappe_, nodes);
            }
        }
        std::vector<Node> measured = measuredAt(nodes);
        addPeaks(measured);
        classify(measured, false);
    }

    CurveForm form_;
    std::vector<Chunk> chunks_;
};

}  // namespace

CurveSurfaceIntersection detail::intersectWithin(const Curve3& c, Interval range,
                                                 std::shared_ptr<const Surface> s, const UvBox& box,
                                                 const math::ModelTolerance& tol,
                                                 const Options& options, long* pairsLeft) {
    CurveSurfaceIntersection result;
    try {
        if (!s) {
            result.problem = "no surface";
            return result;
        }
        // A NURBS whose ends meet is the closed curve it is (Ruling 27: one decision, curve/curve's
        // too): a tangency at its seam is one touching, as a circle's is.
        if (detail::closes(c)) {
            const detail::ClosedCurve closed(c);
            return intersectWithin(closed, range, std::move(s), box, tol, options, pairsLeft);
        }
        const bool typedCurve = c.kind() == CurveKind::Line || c.kind() == CurveKind::Circle ||
                                c.kind() == CurveKind::Ellipse;
        if (options.closedForms && typedCurve && s->kind() != SurfaceKind::Nurbs) {
            Solver(c, range, *s, box, tol, result).run();
        } else {
            intersectGeneral(c, range, *s, box, tol, result, pairsLeft);
        }
    } catch (const std::exception& e) {
        addProblem(result.problem, std::string("the intersection failed: ") + e.what());
    } catch (...) {
        addProblem(result.problem, "the intersection failed");
    }
    return result;
}

CurveSurfaceIntersection intersect(const Curve3& c, Interval range,
                                   std::shared_ptr<const Surface> s, const UvBox& box,
                                   const math::ModelTolerance& tol, const Options& options) {
    return detail::intersectWithin(c, range, std::move(s), box, tol, options, nullptr);
}

}  // namespace hz::geo::intersect
