// A curve against a curve, in 3D and in a surface's parameters (exact kernel, stage 4): the closed
// forms, what both paths share (CurveCurve.h's Pair), and the entry points.
//
// The meeting is decided along the first curve A, by its separation from the second, B, as far as
// B extends, and what is found is then cut to B's range: the scheme of curve/surface
// intersection, B in the surface's place. Where the two lie in one plane the separation has a side
// (the plane's normal x B's tangent) and the library's touching rule (TouchingRule.h) decides
// crossings and touchings as it does for a curve against a surface; where they do not, it is a
// distance, and a run within the tolerance is one meeting whose contact curvesTangent decides.
//
// The closed forms: A (a line, a circle or an ellipse) is rational in one parameter per chunk
// (Implicit.h's, as curve/surface's closed forms take it), and substituted in B's frame into
// - in their plane, B's own equation (a line's y = 0, a circle's x^2 + y^2 = r^2, an ellipse's
//   x^2/a^2 + y^2/b^2 = 1): its critical points are the nodes, as in curve/surface, between which
//   it is monotone, so that the separation's sign changes at most once between two;
// - in space, the condition for a critical point of the squared distance from B: for a line (z
//   along it), G = x^2 + y^2, and G' d - 2 G d' = 0; for a circle (in its frame), with
//   N = |X|^2 + r^2 d^2 and R = x^2 + y^2 (D^2 = N / d^2 - 2 r sqrt(R) / d), the condition
//   U sqrt(R) = r V d squared, U^2 R = r^2 V^2 d^2, U = N' d - 2 N d', V = R' d - 2 R d'. Its
//   roots are the distance's critical points (and those of the distance to the circle's far side,
//   which are nodes too and harmless): the distance is monotone between them.
// An ellipse B out of A's plane has no such closed form here; that pair takes the general path.

#include "CurveCurve.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "Implicit.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Arc2D.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/BoundingBox.h"

namespace hz::geo::intersect {

namespace detail {

namespace {

using math::Vec3;

/// The highest degree of a NURBS taken (as curve/surface's general path takes): a NURBS's work per
/// evaluation grows as its degree squared, and past this an input is hostile rather than a part's.
constexpr int kMaxDegree = 32;
/// How far past a NURBS's domain (relative to its width) a range may run: the rounding of bounds
/// computed from it.
constexpr double kDomainSlack = 1e-9;
/// The most Newton iterations of a local nearest-point search on a curve; a step that does not
/// bring the point nearer is halved, at most kHalvings times.
constexpr int kProjectIterations = 40;
constexpr int kHalvings = 60;
/// A Newton step this small (relative to 1 + |t|) is rounding: settled.
constexpr double kStepRounding = 4.0 * std::numeric_limits<double>::epsilon();
/// The rounding of a point's coordinates, in units of its largest: a few in the last place.
constexpr double kPointRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// The relative curvature in curvesTangent: Delta_ext = theta^2 / (2 kappa).
constexpr double kTangencyFactor = 2.0;
/// Samples along an overlap's stretch that follow B's parameter along it (round a periodic B),
/// and that measure its tolerance (with the peaks between them).
constexpr int kOverlapSamples = 64;
constexpr int kOverlapMeasures = 33;
/// Places between a meeting's point on B and an end of B's range at which B must stay within the
/// tolerance of A for the end to lie in the meeting's run (Pair::runReaches).
constexpr int kEndChecks = 8;
/// The first step (in tolerances, over B's speed) from a run reaching B's range's end towards
/// the run's other side, doubled until it is past the band (EndOfRange::decide): at most
/// kDeepSteps doublings, past which no deep node is found and the end is not decided.
constexpr double kDeepFirstStep = 4.0;
constexpr int kDeepSteps = 80;
bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

double largest(const Vec3& v) {
    return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}

/// The NURBS a NURBS or an intersection curve is evaluated as (through a ClosedCurve); null for a
/// typed curve.
const NurbsCurve* nurbsOf(const Curve3& c) {
    if (const auto* closed = dynamic_cast<const ClosedCurve*>(&c)) return nurbsOf(closed->inner());
    if (c.kind() == CurveKind::Nurbs) return dynamic_cast<const NurbsCurve*>(&c);
    if (c.kind() == CurveKind::Intersection) {
        const auto* ic = dynamic_cast<const IntersectionCurve*>(&c);
        return ic != nullptr ? ic->fit().get() : nullptr;
    }
    return nullptr;
}

/// Whether the curve's control net over [r.min, r.max] is one point, to a few units in the last
/// place of its coordinates: a curve collapsed to a point there.
bool collapsed(const Curve3& c, Interval r) {
    try {
        const std::shared_ptr<NurbsCurve> net = c.toNurbs(r.min, r.max);
        if (!net) return false;
        math::BoundingBox box;
        for (const Vec3& p : net->controlPoints()) box.expand(p);
        return box.diagonal() <= kPointRounding * (1.0 + largest(box.min()) + largest(box.max()));
    } catch (const std::exception&) {
        return false;  // a range toNurbs refuses: the paths say so
    }
}

/// The parameter of @p c nearest @p p by Newton's method on (C - p) . C' from @p hint, each step
/// that does not bring the point nearer halved; held to [lo, hi] where @p hold.
double nearestOn(const Curve3& c, const Vec3& p, double hint, double lo, double hi, bool hold) {
    double t = hold ? std::clamp(hint, lo, hi) : hint;
    if (!std::isfinite(t)) return t;
    const auto dist2 = [&](double x) { return (c.evaluate(x) - p).lengthSquared(); };
    double best = dist2(t);
    for (int k = 0; k < kProjectIterations; ++k) {
        const CurveDerivatives d = c.derivatives(t);
        const Vec3 off = d.point - p;
        const double f = off.dot(d.d1);
        const double speed2 = d.d1.lengthSquared();
        double df = speed2 + off.dot(d.d2);
        // Near a farthest point Newton's method would climb: descend instead.
        if (!(df > 0.0)) df = speed2;
        if (!(df > 0.0) || !std::isfinite(f)) break;
        double step = -f / df;
        double next = hold ? std::clamp(t + step, lo, hi) : t + step;
        double there = dist2(next);
        for (int h = 0; h < kHalvings && !(there <= best); ++h) {
            step *= 0.5;
            next = hold ? std::clamp(t + step, lo, hi) : t + step;
            there = dist2(next);
        }
        if (!(there <= best)) break;
        const bool done = std::abs(next - t) <= kStepRounding * (1.0 + std::abs(t));
        t = next;
        best = there;
        if (done) break;
    }
    return t;
}

// --- Which plane --------------------------------------------------------------------------------

/// How flat a curve is over its range: a point, straight (along @c dir), in a plane (normal
/// @c dir), or neither.
struct Flat {
    int dim = 3;
    Vec3 point;
    Vec3 dir;
};

/// The control points of the curve over its range: a typed conic's or line's are not needed (its
/// flatness is known); a NURBS's from its own toNurbs over the range.
Flat flatOf(const Curve3& c, Interval r, double eps) {
    Flat f;
    switch (c.kind()) {
        case CurveKind::Line: {
            const auto& line = static_cast<const LineCurve&>(c);
            f.dim = 1;
            f.point = line.origin();
            f.dir = line.direction();
            return f;
        }
        case CurveKind::Circle:
            f.dim = 2;
            f.point = static_cast<const CircleCurve&>(c).frame().origin;
            f.dir = static_cast<const CircleCurve&>(c).frame().z;
            return f;
        case CurveKind::Ellipse:
            f.dim = 2;
            f.point = static_cast<const EllipseCurve&>(c).frame().origin;
            f.dir = static_cast<const EllipseCurve&>(c).frame().z;
            return f;
        case CurveKind::Nurbs:
        case CurveKind::Intersection:
            break;
    }
    std::vector<Vec3> pts;
    if (!(r.max > r.min)) {
        pts.push_back(c.evaluate(r.min));
    } else {
        try {
            const std::shared_ptr<NurbsCurve> net = c.toNurbs(r.min, r.max);
            if (net) pts = net->controlPoints();
        } catch (const std::exception&) {
            return f;  // not finite, or a range it refuses: not flat
        }
    }
    if (pts.empty()) return f;
    for (const Vec3& p : pts) {
        if (!finite(p)) return f;
    }
    // The point farthest from the first, then the one farthest from the line through the two.
    const Vec3 p0 = pts.front();
    Vec3 far = p0;
    for (const Vec3& p : pts) {
        if ((p - p0).lengthSquared() > (far - p0).lengthSquared()) far = p;
    }
    f.point = p0;
    if (!((far - p0).length() > eps)) {
        f.dim = 0;
        return f;
    }
    const Vec3 d = (far - p0) * (1.0 / (far - p0).length());
    Vec3 off = p0;
    double offBy = 0.0;
    for (const Vec3& p : pts) {
        const Vec3 v = (p - p0) - d * (p - p0).dot(d);
        if (v.length() > offBy) {
            offBy = v.length();
            off = p;
        }
    }
    if (!(offBy > eps)) {
        f.dim = 1;
        f.dir = d;
        return f;
    }
    Vec3 n = d.cross(off - p0);
    n = n * (1.0 / n.length());
    for (const Vec3& p : pts) {
        if (!(std::abs((p - p0).dot(n)) <= eps)) return f;  // twists through space
    }
    f.dim = 2;
    f.dir = n;
    return f;
}

/// How far the curve over its range strays from the plane through @p p square to @p n.
double offPlane(const Curve3& c, Interval r, const Vec3& p, const Vec3& n) {
    switch (c.kind()) {
        case CurveKind::Line:
            return std::max(std::abs((c.evaluate(r.min) - p).dot(n)),
                            std::abs((c.evaluate(r.max) - p).dot(n)));
        case CurveKind::Circle: {
            const auto& circle = static_cast<const CircleCurve&>(c);
            const Frame& f = circle.frame();
            return std::abs((f.origin - p).dot(n)) +
                   circle.radius() * std::hypot(f.x.dot(n), f.y.dot(n));
        }
        case CurveKind::Ellipse: {
            const auto& e = static_cast<const EllipseCurve&>(c);
            const Frame& f = e.frame();
            return std::abs((f.origin - p).dot(n)) +
                   std::hypot(e.majorRadius() * f.x.dot(n), e.minorRadius() * f.y.dot(n));
        }
        case CurveKind::Nurbs:
        case CurveKind::Intersection:
            break;
    }
    double worst = 0.0;
    if (!(r.max > r.min)) return std::abs((c.evaluate(r.min) - p).dot(n));
    try {
        const std::shared_ptr<NurbsCurve> net = c.toNurbs(r.min, r.max);
        if (!net) return std::numeric_limits<double>::infinity();
        for (const Vec3& q : net->controlPoints())
            worst = std::max(worst, std::abs((q - p).dot(n)));
    } catch (const std::exception&) {
        return std::numeric_limits<double>::infinity();
    }
    return worst;
}

/// Any unit vector square to @p d.
Vec3 squareTo(const Vec3& d) {
    const Vec3 w =
        std::abs(d.x) <= std::abs(d.y) && std::abs(d.x) <= std::abs(d.z)
            ? Vec3{1.0, 0.0, 0.0}
            : (std::abs(d.y) <= std::abs(d.z) ? Vec3{0.0, 1.0, 0.0} : Vec3{0.0, 0.0, 1.0});
    const Vec3 n = d.cross(w);
    return n * (1.0 / n.length());
}

}  // namespace

CommonPlane commonPlane(const Curve3& a, Interval ra, const Curve3& b, Interval rb, double tol) {
    CommonPlane plane;
    const double eps = kCoplanar * tol;
    if (!(eps > 0.0) || !std::isfinite(eps)) return plane;
    const Flat fa = flatOf(a, ra, eps);
    const Flat fb = flatOf(b, rb, eps);
    if (fa.dim > 2 || fb.dim > 2 || !finite(fa.point) || !finite(fb.point)) return plane;
    Vec3 n;
    Vec3 p;
    if (fb.dim == 2) {
        n = fb.dir;
        p = fb.point;
    } else if (fa.dim == 2) {
        n = fa.dir;
        p = fa.point;
    } else {
        // Two straight curves (or points): the plane of the two directions, else of one direction
        // and the offset between them, else any plane through the line.
        p = fa.point;
        const Vec3 da = fa.dim == 1 ? fa.dir : (fb.dim == 1 ? fb.dir : Vec3{0.0, 0.0, 0.0});
        const Vec3 db = fb.dim == 1 ? fb.dir : Vec3{0.0, 0.0, 0.0};
        Vec3 cross = da.cross(db);
        if (!(cross.length() > 1e-12)) cross = da.cross(fb.point - fa.point);
        if (!(cross.length() > eps)) {
            cross = da.length() > 0.0 ? squareTo(da) : Vec3{0.0, 0.0, 1.0};
        }
        n = cross * (1.0 / cross.length());
    }
    if (!finite(n) || !(std::abs(n.length() - 1.0) < 1e-9)) return plane;
    if (!(offPlane(a, ra, p, n) <= eps) || !(offPlane(b, rb, p, n) <= eps)) return plane;
    plane.coplanar = true;
    plane.normal = n;
    return plane;
}

bool curvesTangent(double angle, double curvature, double distance, double tol) {
    const double room = std::sqrt(std::max(0.0, tol * tol - distance * distance));
    return angle * angle <= kTangencyFactor * curvature * room;
}

std::string number(double x) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%g", x);
    return buffer;
}

// --- Pair: the operands -----------------------------------------------------------------------

Pair::Pair(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
           const math::ModelTolerance& tol, const CommonPlane& plane, CurveCurveIntersection& out)
    : TouchingRule(a, ra, tol, out.problem), b_(b), rb_(rb), plane_(plane), out_(out) {
    bPeriodic_ = b.periodic();
    bDomain_ = b.range();
    bBounded_ = !bPeriodic_ && std::isfinite(bDomain_.min) && std::isfinite(bDomain_.max);
    bPeriod_ = bPeriodic_ ? bDomain_.max - bDomain_.min : 0.0;
    bLap_ = bPeriod_;
    if (bBounded_ && bDomain_.max > bDomain_.min) {
        const Vec3 start = b.evaluate(bDomain_.min);
        const Vec3 middle = b.evaluate(0.5 * (bDomain_.min + bDomain_.max));
        if ((b.evaluate(bDomain_.max) - start).length() <= tol.linear &&
            (middle - start).length() > tol.linear) {
            bLap_ = bDomain_.max - bDomain_.min;
        }
    }
    // Near a part of an ellipse that is no thicker than this, the other side is as near, and where
    // the two are met within the tolerance the foot is on either.
    constexpr double kThin = 4.0;
    const auto* ellipse = dynamic_cast<const EllipseCurve*>(&b);
    if (ellipse != nullptr && rb.max - rb.min < bPeriod_ * (1.0 - kPeriodSlack) &&
        std::min(ellipse->majorRadius(), ellipse->minorRadius()) <= kThin * tol.linear) {
        thinB_ = ellipse;
    }
}

bool Pair::validateOperands() {
    if (!std::isfinite(rb_.min) || !std::isfinite(rb_.max)) {
        return fail("the " + secondName() + " curve's range is not finite");
    }
    if (rb_.max < rb_.min) return fail("the " + secondName() + " curve's range is empty");
    if (bPeriodic_ && rb_.max - rb_.min > bPeriod_ * (1.0 + kPeriodSlack)) {
        return fail("the " + secondName() + " curve's range is wider than its period");
    }
    const auto check = [&](const Curve3& c, Interval r, const char* which) {
        const std::string name = std::string("the ") + which + " curve";
        switch (c.kind()) {
            case CurveKind::Line: {
                const auto& line = static_cast<const LineCurve&>(c);
                if (!finite(line.origin()) || !finite(line.direction()) ||
                    !std::isfinite(line.scale()) || line.scale() == 0.0) {
                    return fail(name + ", a line, is not finite or has no scale");
                }
                return true;
            }
            case CurveKind::Circle: {
                const auto& circle = static_cast<const CircleCurve&>(c);
                const Frame& f = circle.frame();
                if (!finite(f.origin) || !finite(f.x) || !finite(f.y) || !finite(f.z) ||
                    !(circle.radius() > 0.0) || !std::isfinite(circle.radius())) {
                    return fail(name + ", a circle, is not finite or has no radius");
                }
                return true;
            }
            case CurveKind::Ellipse: {
                const auto& e = static_cast<const EllipseCurve&>(c);
                const Frame& f = e.frame();
                if (!finite(f.origin) || !finite(f.x) || !finite(f.y) || !finite(f.z) ||
                    !(e.majorRadius() > 0.0) || !(e.minorRadius() > 0.0) ||
                    !std::isfinite(e.majorRadius()) || !std::isfinite(e.minorRadius())) {
                    return fail(name + ", an ellipse, is not finite or has no radius");
                }
                return true;
            }
            case CurveKind::Nurbs:
            case CurveKind::Intersection: {
                const NurbsCurve* fit = nurbsOf(c);
                if (fit == nullptr) return fail(name + "'s kind names a type it is not");
                if (fit->degree() > kMaxDegree) {
                    return fail(name + "'s degree " + std::to_string(fit->degree()) +
                                " is past the ceiling of " + std::to_string(kMaxDegree));
                }
                const Interval d = c.range();
                const double slack = kDomainSlack * (d.max - d.min);
                if (!(r.min >= d.min - slack) || !(r.max <= d.max + slack)) {
                    return fail(name + "'s range runs past its domain");
                }
                // A NURBS whose control points over its range are one point has no length there:
                // a problem, as a 2D curve with none is (M1), never a silent empty result. (A
                // single parameter of a curve with length is a point query, and is answered.)
                if (r.max > r.min && collapsed(c, r)) {
                    return fail(name + " has no length over its range");
                }
                return true;
            }
        }
        return fail(name + " is of a kind not known");
    };
    return check(c_, {t0_, t1_}, firstName().c_str()) && check(b_, rb_, secondName().c_str());
}

// --- Pair: the separation ---------------------------------------------------------------------

double Pair::footOf(double t) const {
    const Vec3 p = c_.evaluate(t);
    if (thinB_ != nullptr) {
        if (const auto s = thinB_->closestBetween(p, rb_.min, rb_.max)) return *s;
    }
    return b_.closestParameter(p);
}

double Pair::projectOnB(const Vec3& p, double hint) const {
    return nearestOn(b_, p, hint, bDomain_.min, bDomain_.max, bBounded_);
}

bool Pair::atDomainEnd(double s) const {
    if (!bBounded_) return false;
    const double r = kNodeMerge * (1.0 + std::max(std::abs(bDomain_.min), std::abs(bDomain_.max)));
    return s <= bDomain_.min + r || s >= bDomain_.max - r;
}

double Pair::separationAt(double t, double s) const {
    const Vec3 p = c_.evaluate(t);
    if (!finite(p) || !std::isfinite(s)) return std::numeric_limits<double>::quiet_NaN();
    const CurveDerivatives d = b_.derivatives(s);
    const Vec3 off = p - d.point;
    if (!plane_.coplanar) return off.length();
    const Vec3 m = plane_.normal.cross(d.d1);
    const double ml = m.length();
    if (!(ml > 0.0) || !std::isfinite(ml)) return std::numeric_limits<double>::quiet_NaN();
    // The distance in the plane to B's point, on the side of B it is on: at a nearest point square
    // to B the offset across B, and where the point is not (past a NURBS's end, or a search held at
    // a closed NURBS's seam far off) still the true distance to it, so that what reads within the
    // tolerance is.
    const Vec3 inPlane = off - plane_.normal * off.dot(plane_.normal);
    return off.dot(m) < 0.0 ? -inPlane.length() : inPlane.length();
}

double Pair::sd(double t) const {
    return separationAt(t, footOf(t));
}

double Pair::slope(double t) const {
    return slopeAt(t, footOf(t));
}

double Pair::slopeAt(double t, double s) const {
    const CurveDerivatives da = c_.derivatives(t);
    const CurveDerivatives db = b_.derivatives(s);
    const double speed = da.d1.length();
    const Vec3 off = da.point - db.point;
    Vec3 g;  // the separation's gradient in space
    if (!plane_.coplanar) {
        g = off;
    } else if (atDomainEnd(s)) {
        const Vec3 inPlane = off - plane_.normal * off.dot(plane_.normal);
        const Vec3 m = plane_.normal.cross(db.d1);
        g = off.dot(m) < 0.0 ? inPlane * -1.0 : inPlane;
    } else {
        g = plane_.normal.cross(db.d1);
    }
    const double gl = g.length();
    if (!(speed > 0.0) || !(gl > 0.0)) return std::numeric_limits<double>::quiet_NaN();
    return da.d1.dot(g) / (speed * gl);
}

bool Pair::pastEdge(double t) const {
    if (!bBounded_) return false;
    const double s = footOf(t);
    if (!atDomainEnd(s)) return false;
    const CurveDerivatives d = b_.derivatives(s);
    const Vec3 off = c_.evaluate(t) - d.point;
    const double dist = off.length();
    const double speed = d.d1.length();
    if (!(dist > tol_.linear) || !(speed > 0.0)) return false;
    // Beside the end: the offset runs on past it, along the end's tangent outwards.
    const double outward = s <= 0.5 * (bDomain_.min + bDomain_.max) ? -1.0 : 1.0;
    return outward * off.dot(d.d1) / speed > kPointRounding * (1.0 + largest(d.point));
}

double Pair::relativeCurvature(double t) const {
    const double s = footOf(t);
    const CurveDerivatives da = c_.derivatives(t);
    const CurveDerivatives db = b_.derivatives(s);
    const double la = da.d1.length();
    const double lb = db.d1.length();
    if (!(la > 0.0) || !(lb > 0.0)) return 0.0;
    const Vec3 ta = da.d1 * (1.0 / la);
    const Vec3 tb = db.d1 * (1.0 / lb);
    // The curvature vectors, and their difference square to A's tangent.
    const Vec3 ka = (da.d2 - ta * da.d2.dot(ta)) * (1.0 / (la * la));
    const Vec3 kb = (db.d2 - tb * db.d2.dot(tb)) * (1.0 / (lb * lb));
    Vec3 k = ka - kb;
    k = k - ta * k.dot(ta);
    const double l = k.length();
    return std::isfinite(l) ? l : 0.0;
}

Contact Pair::unsignedContact(double t) const {
    const double s = footOf(t);
    const CurveDerivatives da = c_.derivatives(t);
    const CurveDerivatives db = b_.derivatives(s);
    const double la = da.d1.length();
    const double lb = db.d1.length();
    if (!(la > 0.0) || !(lb > 0.0)) return Contact::Crossing;
    const Vec3 ta = da.d1 * (1.0 / la);
    const Vec3 tb = db.d1 * (1.0 / lb);
    const double angle = std::atan2(ta.cross(tb).length(), std::abs(ta.dot(tb)));
    const double distance = (da.point - db.point).length();
    return curvesTangent(angle, relativeCurvature(t), distance, tol_.linear) ? Contact::Touching
                                                                             : Contact::Crossing;
}

double Pair::slopeNoise(double t) const {
    if (plane_.coplanar) return 0.0;  // along B's normal, a unit vector
    const double d = std::abs(sd(t));
    const double rounding = separationRounding(t);
    return rounding / std::max(d, rounding);
}

// --- Pair: placing a point on B's range ---------------------------------------------------------

bool Pair::bClosedTurn() const {
    return bPeriodic_ && rb_.max - rb_.min >= bPeriod_ * (1.0 - kPeriodSlack);
}

Pair::Place Pair::place(double s, double& into) const {
    const double rMin = kNodeMerge * (1.0 + std::abs(rb_.min));
    const double rMax = kNodeMerge * (1.0 + std::abs(rb_.max));
    if (bPeriodic_ && bPeriod_ > 0.0) {
        // Into the range's window [min, min + period).
        double first = s - bPeriod_ * std::floor((s - rb_.min) / bPeriod_);
        if (bClosedTurn()) {
            // A whole turn: every parameter is in it, the seam at the range's start.
            if (first >= rb_.max - rMax || first <= rb_.min + rMin) first = rb_.min;
            into = std::clamp(first, rb_.min, rb_.max);
            return Place::Inside;
        }
        if (first > rb_.min + bPeriod_ - rMin) first -= bPeriod_;  // just below the start, round
        if (first <= rb_.max + rMax) {
            if (std::abs(first - rb_.min) <= rMin) {
                into = rb_.min;
                return Place::AtMin;
            }
            if (std::abs(first - rb_.max) <= rMax) {
                into = rb_.max;
                return Place::AtMax;
            }
            into = first;
            return Place::Inside;
        }
        // Outside: past the end it is nearer, round the period.
        return first - rb_.max <= rb_.min + bPeriod_ - first ? Place::PastMax : Place::PastMin;
    }
    // Where a B that does not run on closes, its other end is as near.
    if (bLap_ > 0.0 && atDomainEnd(s)) {
        const bool low = s <= 0.5 * (bDomain_.min + bDomain_.max);
        if (low && s < rb_.min - rMin && atDomainEnd(rb_.max)) s = rb_.max;
        if (!low && s > rb_.max + rMax && atDomainEnd(rb_.min)) s = rb_.min;
    }
    if (s < rb_.min - rMin) return Place::PastMin;
    if (s > rb_.max + rMax) return Place::PastMax;
    if (std::abs(s - rb_.min) <= rMin) {
        into = rb_.min;
        return Place::AtMin;
    }
    if (std::abs(s - rb_.max) <= rMax) {
        into = rb_.max;
        return Place::AtMax;
    }
    into = s;
    return Place::Inside;
}

double Pair::along(double t) const {
    const double s = footOf(t);
    if (!atDomainEnd(s)) return s;
    const CurveDerivatives d = b_.derivatives(s);
    const double speed2 = d.d1.lengthSquared();
    if (!(speed2 > 0.0)) return s;
    return s + (c_.evaluate(t) - d.point).dot(d.d1) / speed2;
}

double Pair::alongNear(double t, double near) const {
    double s = along(t);
    if (bLap_ > 0.0 && std::isfinite(s)) {
        s += bLap_ * std::round((near - s) / bLap_);
    }
    return s;
}

double Pair::projectOnA(const Vec3& p, double hint) const {
    return nearestOn(c_, p, hint, t0_, t1_, true);
}

double Pair::placeOnA(const Vec3& p, double hint) const {
    const double near = projectOnA(p, hint);
    const double apart = (c_.evaluate(near) - p).length();
    if (apart <= tol_.linear + separationRounding(near)) return near;
    // The steps from the hint did not lead to it: they began at the place farthest from it, where
    // they have no direction, or were held at a closed curve's seam. Then the nearest of all A.
    double nearest = c_.closestParameter(p);
    if (c_.periodic()) {
        const Interval turn = c_.range();
        const double period = turn.max - turn.min;
        if (period > 0.0) nearest += period * std::ceil((t0_ - nearest) / period);
    }
    nearest = projectOnA(p, nearest);
    return (c_.evaluate(nearest) - p).length() < apart ? nearest : near;
}

void Pair::emit(double tA, double tB, Contact contact) {
    // A whole turn's seam is at its start, on A as on B (place).
    if (closedTurn() && tA >= t1_ - kNodeMerge * (1.0 + std::abs(t1_))) tA = t0_;
    const Vec3 pa = c_.evaluate(tA);
    const Vec3 pb = b_.evaluate(tB);
    CurveCurvePoint p;
    p.point = (pa + pb) * 0.5;
    p.tA = tA;
    p.tB = tB;
    p.contact = contact;
    p.tolerance = std::max((p.point - pa).length(), (p.point - pb).length());
    const double apart = (pa - pb).length();
    if (!(apart <= tol_.linear + separationRounding(tA))) {
        addProblem(problem_, "a point at tA = " + number(tA) + ", tB = " + number(tB) + " stands " +
                                 number(apart) + " from the second curve");
    }
    out_.points.push_back(p);
}

void Pair::meetAtEnd(double hint, bool atMax) {
    const double e = atMax ? rb_.max : rb_.min;
    const Vec3 q = b_.evaluate(e);
    const double tA = projectOnA(q, hint);
    if (!std::isfinite(tA)) return;
    const double d = (c_.evaluate(tA) - q).length();
    if (d <= tol_.linear + separationRounding(tA)) emit(tA, e, Contact::Crossing);
}

bool Pair::runReaches(double tA, double s, double e) const {
    const Vec3 q = b_.evaluate(e);
    double ta = projectOnA(q, tA);
    if (!((c_.evaluate(ta) - q).length() <= tol_.linear)) return false;
    // B stays within the tolerance of A all the way from s to the end.
    for (int k = 1; k < kEndChecks; ++k) {
        const Vec3 bs = b_.evaluate(s + (e - s) * k / kEndChecks);
        ta = projectOnA(bs, ta);
        if (!((c_.evaluate(ta) - bs).length() <= tol_.linear)) return false;
    }
    return true;
}

namespace {

/// The second curve B walking the first, A, near an end of B's range: the run another walker
/// found that reaches that end, decided by B's own range end, TouchingRule::endOfRun, as a walker
/// B decides it (Ruling 27: one rule for a range's end, whichever curve's range it is).
class EndOfRange final : public Pair {
public:
    EndOfRange(const Curve3& b, Interval rb, const Curve3& a, Interval ra,
               const math::ModelTolerance& tol, const CommonPlane& plane,
               CurveCurveIntersection& scratch, double hintOnA)
        : Pair(b, rb, a, ra, tol, plane, scratch),
          targetNurbs_(nurbsOf(a) != nullptr),
          hint_(hintOnA) {}

    /// How the run reaching an end of B's range came out.
    enum class Outcome {
        Decided,   ///< by B's own range end
        EndApart,  ///< the end stands past the tolerance: the run does not reach it
        Whole,     ///< the run reaches B's other end as well: B lies within the tolerance of A
        Failed     ///< no deep node, or a separation not finite: the end could not be decided
    };

    /// What the run reaching the end at B's range's max (@p atMax) or min gives, the meeting's
    /// foot @p inside (NaN for none: the meeting lies at or past the end) among its nodes.
    Outcome decide(double inside, bool atMax, Raw& out) {
        const double e = atMax ? t1_ : t0_;
        const double other = atMax ? t0_ : t1_;
        const double ve = sd(e);
        if (!std::isfinite(ve)) return Outcome::Failed;
        if (!(std::abs(ve) <= tol_.linear + separationRounding(e))) return Outcome::EndApart;
        // The deep node: from the run's inner side, steps doubling away from the end, the first
        // place past the tolerance.
        const bool hasInside = std::isfinite(inside) && (atMax ? inside < e : inside > e);
        const double from = hasInside ? inside : e;
        const double speed = c_.derivatives(e).d1.length();
        double step =
            std::max(std::abs(from - e), speed > 0.0 ? kDeepFirstStep * tol_.linear / speed : 0.0);
        if (!(step > 0.0) || !std::isfinite(step)) step = kDeepFirstStep * (t1_ - t0_);
        double deep = std::numeric_limits<double>::quiet_NaN();
        for (int k = 0; k < kDeepSteps; ++k) {
            double x = atMax ? from - step : from + step;
            const bool last = atMax ? x <= other : x >= other;
            if (last) x = other;
            if (!(std::abs(sd(x)) <= tol_.linear + separationRounding(x))) {
                deep = x;
                break;
            }
            if (last) return Outcome::Whole;
            step *= 2.0;
        }
        if (!std::isfinite(deep)) return Outcome::Failed;
        std::vector<Node> nodes;
        const auto add = [&](double t) {
            Node node;
            node.t = t;
            node.value = sd(t);
            nodes.push_back(node);
        };
        const bool keepInside = hasInside &&
                                std::abs(inside - e) > kNodeMerge * (1.0 + std::abs(e)) &&
                                std::abs(inside - deep) > kNodeMerge * (1.0 + std::abs(deep));
        if (atMax) {
            add(deep);
            if (keepInside) add(inside);
            add(e);
        } else {
            add(e);
            if (keepInside) add(inside);
            add(deep);
        }
        for (const Node& node : nodes) {
            if (!std::isfinite(node.value)) return Outcome::Failed;
        }
        out = endOfRun(nodes, !atMax);
        return Outcome::Decided;
    }

    /// B lies within the tolerance of A over its whole range: an overlap, as a walker B finds it
    /// with all its nodes in the band.
    void lies() { overlap(t0_, t1_, tol_.linear); }

protected:
    double footOf(double t) const override {
        if (!targetNurbs_) return Pair::footOf(t);
        hint_ = projectOnB(c_.evaluate(t), hint_);  // from the last: along the run
        return hint_;
    }

private:
    bool targetNurbs_;
    mutable double hint_;
};

}  // namespace

void Pair::handOff(double tA, double inside, bool atMax, Contact contact) {
    CurveCurveIntersection scratch;
    EndOfRange end(b_, rb_, c_, {t0_, t1_}, tol_, plane_, scratch, tA);
    Raw r{};
    switch (end.decide(inside, atMax, r)) {
        case EndOfRange::Outcome::Decided: {
            const double tB = std::clamp(r.t, rb_.min, rb_.max);
            const Vec3 place = b_.evaluate(tB);
            const double there = placeOnA(place, tA);
            if ((c_.evaluate(there) - place).length() <= tol_.linear + separationRounding(there)) {
                emit(there, tB, r.contact);
                return;
            }
            // The end is that near A's curve past the end of A's range, not A over its range. But
            // A's own end, where that stopped, may be a point of B's range: two curves that end at
            // one place, B coming nearest to A's curve a little short of it.
            if (there == t0_ || there == t1_) {
                const Vec3 end = c_.evaluate(there);
                const double onB = nearestOn(b_, end, tB, rb_.min, rb_.max, true);
                if ((b_.evaluate(onB) - end).length() <= tol_.linear + separationRounding(there)) {
                    emit(there, onB, Contact::Crossing);
                    return;
                }
            }
            [[fallthrough]];
        }
        case EndOfRange::Outcome::EndApart:
            // The run does not reach the end after all: a meeting inside B's range stands as it
            // was found; one at or past the end is none (B's range ends short of it).
            if (std::isfinite(inside)) emit(tA, inside, contact);
            return;
        case EndOfRange::Outcome::Whole:
            // As a walker B meets it: B's whole range along A, its points and overlaps swapped
            // back.
            end.lies();
            for (const CurveCurvePoint& p : scratch.points) emit(p.tB, p.tA, p.contact);
            for (const CurveCurveOverlap& o : scratch.overlaps) {
                CurveCurveOverlap ov = o;
                ov.onA = o.onB;
                ov.onB = o.onA;
                out_.overlaps.push_back(ov);
            }
            if (!scratch.problem.empty()) addProblem(problem_, scratch.problem);
            return;
        case EndOfRange::Outcome::Failed:
            // Never dropped silently (M3): kept as found where it lies in B's range, and said.
            addProblem(problem_,
                       "the meeting at " +
                           at(tA, std::isfinite(inside) ? inside : (atMax ? rb_.max : rb_.min)) +
                           " could not be decided at the " + secondName() + " curve's range's end");
            if (std::isfinite(inside)) emit(tA, inside, contact);
            return;
    }
}

void Pair::addPoint(const Raw& r) {
    const double s = along(r.t);
    if (!std::isfinite(s)) {
        addProblem(problem_, "the " + secondName() + " curve's nearest point to the " +
                                 firstName() + "'s at " + at(r.t, s) + " could not be found");
        return;
    }
    double tB = 0.0;
    const Place where = place(s, tB);
    if (bClosedTurn()) {
        emit(r.t, tB, r.contact);  // a whole turn of B has no ends
        return;
    }
    switch (where) {
        case Place::Inside: {
            // Where the run reaches an end of B's range, the end decides (B's endRun, as for
            // A's own range); the nearer end first.
            const bool maxFirst = rb_.max - tB <= tB - rb_.min;
            for (const bool atMax : {maxFirst, !maxFirst}) {
                if (runReaches(r.t, tB, atMax ? rb_.max : rb_.min)) {
                    handOff(r.t, tB, atMax, r.contact);
                    return;
                }
            }
            emit(r.t, tB, r.contact);
            return;
        }
        case Place::AtMin:
        case Place::PastMin:
            handOff(r.t, std::numeric_limits<double>::quiet_NaN(), false, r.contact);
            return;
        case Place::AtMax:
        case Place::PastMax:
            handOff(r.t, std::numeric_limits<double>::quiet_NaN(), true, r.contact);
            return;
    }
}

// --- Pair: an overlap -------------------------------------------------------------------------

bool Pair::piecesOf(double a, double b, std::vector<Piece>& pieces) {
    if (!(b >= a)) return true;
    // B's parameter along the stretch, continuous round a B that closes: monotone, the two curves
    // running together.
    std::vector<double> ts(kOverlapSamples + 1);
    std::vector<double> ss(kOverlapSamples + 1);
    for (int i = 0; i <= kOverlapSamples; ++i) {
        const auto k = static_cast<std::size_t>(i);
        ts[k] = i == kOverlapSamples ? b : a + (b - a) * i / kOverlapSamples;
        ss[k] = i == 0 ? along(ts[k]) : alongNear(ts[k], ss[k - 1]);
        if (!std::isfinite(ss[k])) {
            addProblem(problem_, "the overlap from " + tAName() + " = " + number(a) + " to " +
                                     number(b) + " could not be followed on the " + secondName() +
                                     " curve");
            return false;
        }
    }
    const bool forward = ss.back() >= ss.front();
    const double lo = *std::min_element(ss.begin(), ss.end());
    const double hi = *std::max_element(ss.begin(), ss.end());
    // A's parameter where B's reaches v, by bisection on the samples' bracket.
    const auto where = [&](double v) {
        std::size_t i = 0;
        while (i + 1 < ss.size() &&
               !((ss[i] <= v && v <= ss[i + 1]) || (ss[i + 1] <= v && v <= ss[i]))) {
            ++i;
        }
        if (i + 1 >= ss.size()) return forward == (v > ss.front()) ? b : a;
        double tl = ts[i];
        double th = ts[i + 1];
        double sl = ss[i];
        for (int k = 0; k < kBisectionRounds; ++k) {
            const double tm = 0.5 * (tl + th);
            if (tm <= tl || tm >= th) break;
            const double sm = alongNear(tm, sl);
            if ((sm < v) == (sl < v)) {
                tl = tm;
                sl = sm;
            } else {
                th = tm;
            }
        }
        return std::abs(alongNear(tl, sl) - v) <= std::abs(alongNear(th, sl) - v) ? tl : th;
    };
    // The windows of B's range the stretch passes through: one, or round a B that closes several.
    long kFrom = 0;
    long kTo = 0;
    if (bLap_ > 0.0) {
        kFrom = static_cast<long>(std::floor((lo - rb_.max) / bLap_));
        kTo = static_cast<long>(std::ceil((hi - rb_.min) / bLap_));
    }
    const double rounding = kNodeMerge * (1.0 + std::max(std::abs(lo), std::abs(hi)));
    std::vector<Piece> found;
    for (long k = kFrom; k <= kTo; ++k) {
        const double shift = bLap_ * static_cast<double>(k);
        const double w0 = std::max(lo, rb_.min + shift);
        const double w1 = std::min(hi, rb_.max + shift);
        if (!(w1 - w0 > rounding)) continue;
        double ta = w0 == lo ? (forward ? a : b) : where(w0);
        double tb = w1 == hi ? (forward ? b : a) : where(w1);
        bool cutA = w0 != lo;
        bool cutB = w1 != hi;
        if (ta > tb) {
            std::swap(ta, tb);
            std::swap(cutA, cutB);
        }
        Piece piece;
        piece.ta = ta;
        piece.tb = tb;
        piece.cutA = cutA;
        piece.cutB = cutB;
        piece.w0 = w0;
        piece.w1 = w1;
        piece.shift = shift;
        const double sa = std::clamp(w0 - shift, rb_.min, rb_.max);
        const double sb = std::clamp(w1 - shift, rb_.min, rb_.max);
        piece.sa = std::min(sa, sb);
        piece.sb = std::max(sa, sb);
        piece.forward = forward;
        piece.shortPiece = !(lengthOf(ta, tb) > tol_.linear);
        found.push_back(piece);
    }
    if (found.empty()) {
        // The stretch lies along B beyond its range: it meets B at the end it comes nearest.
        if (!(bLap_ > 0.0)) {
            if (hi <= rb_.min + rounding) meetAtEnd(forward ? b : a, false);
            if (lo >= rb_.max - rounding) meetAtEnd(forward ? a : b, true);
            return true;
        }
        // Round a B that closes it may lie from the one end to the other, and meet both: twice,
        // unless B's ends are one place.
        const double centre = 0.5 * (lo + hi);
        const double c = centre - bLap_ * std::floor((centre - rb_.min) / bLap_);
        const bool nearMax = c - rb_.max <= rb_.min + bLap_ - c;
        meetAtEnd(nearMax == forward ? a : b, nearMax);
        const Vec3 ends = b_.evaluate(rb_.max) - b_.evaluate(rb_.min);
        if (ends.length() > tol_.linear) meetAtEnd(nearMax == forward ? b : a, !nearMax);
        return true;
    }
    if (bLap_ > 0.0 && !bClosedTurn() && !closedTurn()) {
        // An end of B's range that an end of the stretch comes round to and does not pass: two arcs
        // of one circle that run together along a part and meet again where the others' ends are.
        for (const bool atMax : {false, true}) {
            const double tA = atMax == forward ? a : b;
            const Vec3 end = c_.evaluate(tA);
            const auto isThere = [&](const Vec3& p) { return (p - end).length() <= tol_.linear; };
            const bool held = std::any_of(found.begin(), found.end(), [&](const Piece& p) {
                return (p.ta <= tA && tA <= p.tb) || isThere(c_.evaluate(p.ta)) ||
                       isThere(c_.evaluate(p.tb));
            });
            if (!held && isThere(b_.evaluate(atMax ? rb_.max : rb_.min))) meetAtEnd(tA, atMax);
        }
    }
    // In order along A; on a whole turn of B the pieces run on into each other at its seam.
    std::sort(found.begin(), found.end(),
              [](const Piece& l, const Piece& r) { return l.ta < r.ta; });
    for (std::size_t i = 0; i + 1 < found.size(); ++i) found[i].joinsNext = bClosedTurn();
    pieces.insert(pieces.end(), found.begin(), found.end());
    return true;
}

double Pair::lengthOf(double ta, double tb) const {
    double length = 0.0;
    Vec3 prev = c_.evaluate(ta);
    for (int i = 1; i <= kEndChecks; ++i) {
        const Vec3 q = c_.evaluate(ta + (tb - ta) * i / kEndChecks);
        length += (q - prev).length();
        prev = q;
    }
    return length;
}

void Pair::overlap(double a, double b, double /*tolerance*/) {
    std::vector<Piece> pieces;
    if (!piecesOf(a, b, pieces) || pieces.empty()) return;
    // A whole turn of A: its first piece and its last run on into each other through A's seam.
    const bool aTurn = closedTurn() && a <= t0_ && b >= t1_;
    emitPieces(pieces, aTurn ? pieces.size() : 0);
}

void Pair::overlapAcrossSeam(double from, double to, double /*tolerance*/) {
    std::vector<Piece> pieces;
    if (!piecesOf(from, t1_, pieces)) return;
    const std::size_t seam = pieces.size();
    if (!piecesOf(t0_, to, pieces) || pieces.empty()) return;
    emitPieces(pieces, seam);
}

void Pair::emitPieces(std::vector<Piece>& pieces, std::size_t seam) {
    // A seam is no end: a piece a seam cuts off no longer than the tolerance joins the piece
    // beside it across the seam, never a point, whichever curve's seam it is. B's, on a whole turn
    // of B: the pieces along a stretch run on into each other there (joinsNext), and the short
    // one's stretch of A goes to the one it joins. A's, on a closed turn of A: the piece before
    // @p seam (the last, ending at t1) and the one after it (the first, from t0; with a seam of
    // pieces.size(), the first and the last) run on into each other through it, and the short
    // one's stretch of A, a point with the other's end, is left. Its stretch of B goes to the
    // other where the two run on into each other in B's range.
    const double rounding = kNodeMerge;
    const auto joinB = [&](Piece& into, const Piece& piece) {
        const double r = rounding * (1.0 + std::abs(into.sa) + std::abs(into.sb));
        if (piece.sa <= into.sb + r && into.sa <= piece.sb + r) {
            into.sa = std::min(into.sa, piece.sa);
            into.sb = std::max(into.sb, piece.sb);
        }
    };
    for (std::size_t i = 0; i < pieces.size(); ++i) pieces[i].keep = true;
    // B's seam, along each stretch.
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        Piece& piece = pieces[i];
        if (!piece.shortPiece) continue;
        Piece* into = nullptr;
        if (i > 0 && pieces[i - 1].joinsNext && pieces[i - 1].keep && !pieces[i - 1].shortPiece) {
            into = &pieces[i - 1];
        } else if (piece.joinsNext && i + 1 < pieces.size() && !pieces[i + 1].shortPiece) {
            into = &pieces[i + 1];
        }
        if (into == nullptr) continue;
        into->ta = std::min(into->ta, piece.ta);
        into->tb = std::max(into->tb, piece.tb);
        joinB(*into, piece);
        piece.keep = false;
    }
    // A's seam.
    if (closedTurn() && seam > 0 && pieces.size() > 1) {
        const std::size_t before = seam - 1;
        const std::size_t after = seam < pieces.size() ? seam : 0;
        // The kept piece that ends at t1 last, and the kept piece that starts at t0 first.
        std::size_t last = before;
        while (last > 0 && !pieces[last].keep) --last;
        std::size_t first = after;
        while (first + 1 < pieces.size() && !pieces[first].keep) ++first;
        Piece& l = pieces[last];
        Piece& f = pieces[first];
        const double slack = kNodeMerge * (1.0 + std::abs(t0_) + std::abs(t1_));
        if (last != first && l.keep && f.keep && l.tb >= t1_ - slack && f.ta <= t0_ + slack &&
            l.shortPiece != f.shortPiece) {
            Piece& shortOne = l.shortPiece ? l : f;
            Piece& longOne = l.shortPiece ? f : l;
            joinB(longOne, shortOne);
            shortOne.keep = false;
        }
    }
    for (Piece& piece : pieces) {
        if (piece.keep) emitPiece(piece);
    }
}

void Pair::emitPiece(Piece& piece) {
    const double w0 = piece.w0;
    const double w1 = piece.w1;
    const double shift = piece.shift;
    if (piece.shortPiece) {
        const double mid = 0.5 * (piece.ta + piece.tb);
        emit(mid, std::clamp(alongNear(mid, 0.5 * (w0 + w1)) - shift, rb_.min, rb_.max),
             Contact::Crossing);
        return;
    }
    // The gap between the two along it (B's point round a whole turn wherever it falls, a piece
    // joined across the seam's too; else in B's range).
    const bool wholeTurn = bClosedTurn();
    const auto gapAt = [&](double t) {
        const double along = alongNear(t, 0.5 * (w0 + w1)) - shift;
        const double s = wholeTurn ? along : std::clamp(along, rb_.min, rb_.max);
        return (c_.evaluate(t) - b_.evaluate(s)).length();
    };
    // Its ends where B's range cuts the stretch are where A stays within the tolerance of B's
    // range: where that end of B's range is a corner of B (a closed B's seam), A's nearest point
    // of B just past the cut lies on the corner's other arm, outside the range, and B's range
    // stands farther off there (3.3 tolerances); the end moves in, by bisection, to where the gap
    // is the tolerance. (The stretch's own ends are the band's: an overlap whose gap passes the
    // tolerance there still says so.)
    const auto inward = [&](double end, double other) {
        if (!(gapAt(end) > tol_.linear)) return end;
        double out = end;
        double in = other;
        for (int i = 1; i <= kEndChecks; ++i) {
            const double t = end + (other - end) * i / kEndChecks;
            if (gapAt(t) <= tol_.linear) {
                in = t;
                break;
            }
            out = t;
        }
        if (!(gapAt(in) <= tol_.linear)) return end;
        for (int k = 0; k < kBisectionRounds; ++k) {
            const double m = 0.5 * (out + in);
            if (m == out || m == in) break;
            (gapAt(m) <= tol_.linear ? in : out) = m;
        }
        return in;
    };
    if (!wholeTurn) {
        if (piece.cutA) piece.ta = inward(piece.ta, piece.tb);
        if (piece.cutB) piece.tb = inward(piece.tb, piece.ta);
    }
    const double ta = piece.ta;
    const double tb = piece.tb;
    const double mid = 0.5 * (ta + tb);
    if (!(lengthOf(ta, tb) > tol_.linear)) {
        emit(mid, std::clamp(alongNear(mid, 0.5 * (w0 + w1)) - shift, rb_.min, rb_.max),
             Contact::Crossing);
        return;
    }
    // Its tolerance: the gap at samples and the peaks between.
    std::vector<double> at(kOverlapMeasures);
    std::vector<double> gaps(kOverlapMeasures);
    double worst = 0.0;
    for (int i = 0; i < kOverlapMeasures; ++i) {
        const auto j = static_cast<std::size_t>(i);
        at[j] = ta + (tb - ta) * i / (kOverlapMeasures - 1);
        gaps[j] = gapAt(at[j]);
        worst = std::max(worst, gaps[j]);
    }
    const double peak = peakOfGap(at, gaps, gapAt, separationRounding(mid), tol_.linear);
    CurveCurveOverlap ov;
    ov.onA = {ta, tb};
    ov.onB = {piece.sa, piece.sb};
    ov.sameDirection = piece.forward;
    ov.tolerance = std::max(worst, std::isfinite(peak) ? peak : 0.0);
    if (!(ov.tolerance <= tol_.linear + separationRounding(mid))) {
        addProblem(problem_, "the overlap from " + tAName() + " = " + number(ta) + " to " +
                                 number(tb) + " stands " + number(ov.tolerance) +
                                 " between the curves");
    }
    out_.overlaps.push_back(ov);
}

void Pair::finish() {
    auto& pts = out_.points;
    std::stable_sort(pts.begin(), pts.end(),
                     [](const CurveCurvePoint& l, const CurveCurvePoint& r) {
                         return l.tA < r.tA || (l.tA == r.tA && l.tB < r.tB);
                     });
    std::vector<CurveCurvePoint> kept;
    for (const CurveCurvePoint& p : pts) {
        if (!kept.empty() &&
            std::abs(p.tA - kept.back().tA) <= kNodeMerge * (1.0 + std::abs(p.tA)) &&
            std::abs(p.tB - kept.back().tB) <= kNodeMerge * (1.0 + std::abs(p.tB))) {
            continue;
        }
        kept.push_back(p);
    }
    pts = std::move(kept);
    std::stable_sort(out_.overlaps.begin(), out_.overlaps.end(),
                     [](const CurveCurveOverlap& l, const CurveCurveOverlap& r) {
                         return l.onA.min < r.onA.min ||
                                (l.onA.min == r.onA.min && l.onB.min < r.onB.min);
                     });
}

}  // namespace detail

namespace {

using detail::addProblem;
using detail::Chunk;
using detail::CommonPlane;
using detail::CurveForm;
using detail::Node;
using detail::Poly;
using detail::RationalCurve;
using math::Vec3;

/// Even places in each chunk, with the polynomial's roots, between which the slope of the distance
/// of curves in no common plane is followed for its sign changes (ClosedForm::skewNodes). A chunk
/// whose polynomial came out as rounding (A at a constant distance from B: a circle coaxial with
/// a circle in a parallel plane) is measured at them.
constexpr int kSkewSamples = 16;
/// The finest a closed form in space refines where the curves can come within the tolerance:
/// this fraction of a near tangency's scale sqrt(tol / kappa).
constexpr double kClusterDivisions = 32.0;
/// A relative curvature below this fraction of the curves' own is none: the two keep their
/// distance there (coaxial circles in parallel planes), and no tangency's scale is to be resolved.
constexpr double kParallelCurvature = 1e-6;
/// The most pieces that refinement looks at (about 30 a tangency takes per its 13 levels); past
/// it, what was found is kept and the problem says so.
constexpr long kMaxRefinements = 200000;

/// The largest curvature of a line, circle or ellipse (an ellipse's at its major vertices,
/// a / b^2).
double curvatureBound(const Curve3& c) {
    if (c.kind() == CurveKind::Circle) return 1.0 / static_cast<const CircleCurve&>(c).radius();
    if (c.kind() == CurveKind::Ellipse) {
        const auto& e = static_cast<const EllipseCurve&>(c);
        return std::max(e.majorRadius(), e.minorRadius()) /
               (std::min(e.majorRadius(), e.minorRadius()) *
                std::min(e.majorRadius(), e.minorRadius()));
    }
    return 0.0;
}

/// The largest speed |C'(t)| of a line, circle or ellipse.
double speedBound(const Curve3& c) {
    if (c.kind() == CurveKind::Line) return std::abs(static_cast<const LineCurve&>(c).scale());
    if (c.kind() == CurveKind::Circle) return static_cast<const CircleCurve&>(c).radius();
    if (c.kind() == CurveKind::Ellipse) {
        const auto& e = static_cast<const EllipseCurve&>(c);
        return std::max(e.majorRadius(), e.minorRadius());
    }
    return 0.0;
}

/// A line, circle or ellipse against a line, circle or ellipse, in their plane, or (B a line or a
/// circle) in space.
class ClosedForm : public detail::Pair {
public:
    using Pair::Pair;

    void run() {
        if (!validateRange() || !validateOperands()) return;
        const std::string why = detail::curveFormOf(c_, t0_, t1_, form_);
        if (!why.empty()) {
            fail(why);
            return;
        }
        if (!detail::chunksOf(form_, t0_, t1_, chunks_)) {
            fail("the " + firstName() + " curve's range is too wide");
            return;
        }
        if (chunks_.empty()) {
            // A single parameter: the point is on the other curve or it is not.
            Node only;
            only.t = t0_;
            only.value = sd(t0_);
            classify({only}, false);
            return;
        }
        const Frame frame = frameOfB();
        for (Chunk& ch : chunks_) {
            Poly f;
            if (!equation(detail::rationalIn(form_, ch, frame), f) ||
                !detail::setPolynomial(ch, std::move(f))) {
                fail("the closed form could not be built");
                return;
            }
        }
        std::vector<double> nodes;
        if (plane_.coplanar) {
            // A curve on the other comes out as a polynomial of rounding (as in curve/surface).
            bool allZero = true;
            bool anyZero = false;
            for (const Chunk& ch : chunks_) {
                allZero = allZero && ch.zero;
                anyZero = anyZero || ch.zero;
            }
            if (anyZero && !allZero) {
                addProblem(problem_,
                           "one curve lies on the other over part of its range only: "
                           "rounding in the closed form");
            }
            if (allZero) {
                confirmLying("the closed form of the two curves is lost to rounding");
                return;
            }
            nodes = detail::chunkNodes(form_, chunks_, t0_, t1_, true);
        } else {
            nodes = skewNodes();
        }
        std::vector<Node> measured(nodes.size());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            measured[i].t = nodes[i];
            measured[i].value = sd(nodes[i]);
        }
        classify(measured, false);
    }

private:
    /// The nodes of a pair in no common plane: the distance's critical points along A, between
    /// which it is monotone. The roots of the polynomial (and of its derivative: at a tangency
    /// both of its factors vanish, a double root whose value is only rounding) partition the
    /// range, kSkewSamples even places in each chunk with them, and the distance's own critical
    /// points are where its slope changes sign between two of them, found by bisection on the
    /// closed-form distance. A near miss square to the curves' relative curvature is quartic-flat
    /// (D^2 = delta^2 + kappa^2 s^4 / 4), its critical point a near-triple root of the polynomial
    /// that root finding cannot isolate; the slope still changes sign across it.
    std::vector<double> skewNodes() const {
        std::vector<double> grid = detail::chunkNodes(form_, chunks_, t0_, t1_, false);
        const std::vector<double> more = detail::chunkNodes(form_, chunks_, t0_, t1_, true);
        grid.insert(grid.end(), more.begin(), more.end());
        for (const Chunk& ch : chunks_) {
            for (int i = 1; i < kSkewSamples; ++i) {
                grid.push_back(ch.a + (ch.b - ch.a) * i / kSkewSamples);
            }
        }
        const auto merge = [&](std::vector<double>& ts) {
            std::sort(ts.begin(), ts.end());
            std::vector<double> out;
            for (const double t : ts) {
                if (t < t0_ || t > t1_) continue;
                if (!out.empty() && t - out.back() <= detail::kNodeMerge * (1.0 + std::abs(t))) {
                    if (t == t1_) out.back() = t1_;  // the range's end is kept exactly
                    continue;
                }
                out.push_back(t);
            }
            ts = std::move(out);
        };
        merge(grid);
        // Where the two can come within the tolerance, finer, down to a near tangency's own scale
        // (sqrt(tol / kappa), kappa the curves' relative curvature there: the spacing of the
        // nearest approaches and the far point between them that a dip through and back makes):
        // |D'| <= |A'| <= speed, so between t0 and t1 the distance is at least
        // (D(t0) + D(t1) - speed (t1 - t0)) / 2, and an interval where that is past the tolerance
        // holds no point of the band. Not where every node is in the band already: the touching
        // rule takes such a range as an overlap first (a circle beside a coaxial one; I4), and two
        // curves that keep their distance have no tangency to resolve (kappa about 0 there).
        std::vector<double> dist(grid.size());
        bool allIn = true;
        for (std::size_t i = 0; i < grid.size(); ++i) {
            dist[i] = std::abs(sd(grid[i]));
            allIn = allIn && dist[i] <= tol_.linear + separationRounding(grid[i]);
        }
        const double kappa = curvatureBound(c_) + curvatureBound(b_);
        const double speed = speedBound(c_);
        if (!allIn && kappa > 0.0 && speed > 0.0 && std::isfinite(kappa) && std::isfinite(speed)) {
            // The finest a piece about t is cut: by the relative curvature there, at most the
            // curves' own (a parallel pair, kappa near 0, is not cut).
            const auto finestAt = [&](double t) {
                const double local = std::min(relativeCurvature(t), kappa);
                if (!(local > kParallelCurvature * kappa))
                    return std::numeric_limits<double>::infinity();
                return std::sqrt(tol_.linear / local) / (kClusterDivisions * speed);
            };
            std::vector<std::pair<double, double>> stack;
            for (std::size_t i = 0; i + 1 < grid.size(); ++i) {
                if (std::isfinite(dist[i]) && std::isfinite(dist[i + 1]) &&
                    0.5 * (dist[i] + dist[i + 1] - speed * (grid[i + 1] - grid[i])) <=
                        tol_.linear) {
                    stack.emplace_back(grid[i], grid[i + 1]);
                }
            }
            long pieces = 0;
            while (!stack.empty() && pieces < kMaxRefinements) {
                const std::pair<double, double> piece = stack.back();
                stack.pop_back();
                ++pieces;
                const double mid = 0.5 * (piece.first + piece.second);
                if (!(piece.second - piece.first > finestAt(mid)) || mid <= piece.first ||
                    mid >= piece.second) {
                    continue;
                }
                grid.push_back(mid);
                const double dm = std::abs(sd(mid));
                const double da = std::abs(sd(piece.first));
                const double db = std::abs(sd(piece.second));
                const double half = 0.5 * (piece.second - piece.first);
                if (0.5 * (da + dm - speed * half) <= tol_.linear)
                    stack.emplace_back(piece.first, mid);
                if (0.5 * (dm + db - speed * half) <= tol_.linear)
                    stack.emplace_back(mid, piece.second);
            }
            if (pieces >= kMaxRefinements) {
                addProblem(problem_, "the closed form's search near the " + secondName() +
                                         " curve reached its ceiling of " +
                                         std::to_string(kMaxRefinements) + " pieces");
            }
            merge(grid);
        }
        std::vector<double> nodes = grid;
        std::vector<double> slopes(grid.size());
        for (std::size_t i = 0; i < grid.size(); ++i) slopes[i] = slope(grid[i]);
        for (std::size_t i = 0; i + 1 < grid.size(); ++i) {
            if (!std::isfinite(slopes[i]) || !std::isfinite(slopes[i + 1]) ||
                (slopes[i] < 0.0) == (slopes[i + 1] < 0.0)) {
                continue;
            }
            double a = grid[i];
            double b = grid[i + 1];
            const bool lowNegative = slopes[i] < 0.0;
            for (int k = 0; k < detail::kBisectionRounds; ++k) {
                const double mid = 0.5 * (a + b);
                if (mid <= a || mid >= b) break;
                const double fm = slope(mid);
                if (!std::isfinite(fm)) break;
                if ((fm < 0.0) == lowNegative) {
                    a = mid;
                } else {
                    b = mid;
                }
            }
            nodes.push_back(0.5 * (a + b));
        }
        merge(nodes);
        return nodes;
    }

    /// B's frame: a conic's own; a line's with x along it and z the plane's normal (so that y is
    /// the side the separation is signed by), or in space with z along it.
    Frame frameOfB() const {
        if (b_.kind() == CurveKind::Circle) return static_cast<const CircleCurve&>(b_).frame();
        if (b_.kind() == CurveKind::Ellipse) return static_cast<const EllipseCurve&>(b_).frame();
        const auto& line = static_cast<const LineCurve&>(b_);
        if (!plane_.coplanar) return Frame::fromAxis(line.origin(), line.direction());
        Frame f;
        f.origin = line.origin();
        f.x = line.direction();
        f.z = plane_.normal;
        f.y = f.z.cross(f.x);
        return f;
    }

    /// B's equation with A's chunk substituted (the file's header says which).
    bool equation(const RationalCurve& rc, Poly& out) const {
        const Poly& x = rc.x;
        const Poly& y = rc.y;
        const Poly& z = rc.z;
        const Poly& d = rc.d;
        if (plane_.coplanar) {
            switch (b_.kind()) {
                case CurveKind::Line:
                    out = y;
                    return true;
                case CurveKind::Circle: {
                    const double r = static_cast<const CircleCurve&>(b_).radius();
                    out = x * x + y * y - detail::scaled(d * d, r * r);
                    return true;
                }
                case CurveKind::Ellipse: {
                    const auto& e = static_cast<const EllipseCurve&>(b_);
                    const double a2 = e.majorRadius() * e.majorRadius();
                    const double b2 = e.minorRadius() * e.minorRadius();
                    out = detail::scaled(x * x, b2) + detail::scaled(y * y, a2) -
                          detail::scaled(d * d, a2 * b2);
                    return true;
                }
                default:
                    return false;
            }
        }
        const Poly dd = detail::derivative(d);
        if (b_.kind() == CurveKind::Line) {
            const Poly g = x * x + y * y;
            out = detail::derivative(g) * d - detail::scaled(g * dd, 2.0);
            return true;
        }
        if (b_.kind() == CurveKind::Circle) {
            const double r = static_cast<const CircleCurve&>(b_).radius();
            const Poly rr = x * x + y * y;
            const Poly n = rr + z * z + detail::scaled(d * d, r * r);
            const Poly u = detail::derivative(n) * d - detail::scaled(n * dd, 2.0);
            const Poly v = detail::derivative(rr) * d - detail::scaled(rr * dd, 2.0);
            out = u * u * rr - detail::scaled(v * v * d * d, r * r);
            return true;
        }
        return false;
    }

    CurveForm form_;
    std::vector<Chunk> chunks_;
};

bool typedCurve(const Curve3& c) {
    return c.kind() == CurveKind::Line || c.kind() == CurveKind::Circle ||
           c.kind() == CurveKind::Ellipse;
}

/// Which kind walks: the higher, so that the other's separation is the simplest to measure (a
/// line's, then a circle's, then an ellipse's in closed form; a NURBS's by projection).
int rankOf(const Curve3& c) {
    switch (c.kind()) {
        case CurveKind::Line:
            return 0;
        case CurveKind::Circle:
            return 1;
        case CurveKind::Ellipse:
            return 2;
        case CurveKind::Nurbs:
        case CurveKind::Intersection:
            return 3;
    }
    return 3;
}

/// The numbers that define the curve over its range, in a fixed order: what tells two curves of
/// one kind apart (walksFirst).
std::vector<double> keyOf(const Curve3& curve, Interval r) {
    const Curve3& c = detail::unwrapped(curve);
    std::vector<double> key;
    const auto vec = [&](const Vec3& v) { key.insert(key.end(), {v.x, v.y, v.z}); };
    const auto frame = [&](const Frame& f) {
        vec(f.origin);
        vec(f.x);
        vec(f.y);
        vec(f.z);
    };
    switch (c.kind()) {
        case CurveKind::Line: {
            const auto& line = static_cast<const LineCurve&>(c);
            vec(line.origin());
            vec(line.direction());
            key.push_back(line.scale());
            break;
        }
        case CurveKind::Circle:
            frame(static_cast<const CircleCurve&>(c).frame());
            key.push_back(static_cast<const CircleCurve&>(c).radius());
            break;
        case CurveKind::Ellipse: {
            const auto& e = static_cast<const EllipseCurve&>(c);
            frame(e.frame());
            key.insert(key.end(), {e.majorRadius(), e.minorRadius()});
            break;
        }
        case CurveKind::Nurbs:
        case CurveKind::Intersection:
            const NurbsCurve* n = dynamic_cast<const NurbsCurve*>(&c);
            if (const auto* ic = dynamic_cast<const IntersectionCurve*>(&c)) n = ic->fit().get();
            if (n != nullptr) {
                key.push_back(static_cast<double>(n->degree()));
                for (const Vec3& p : n->controlPoints()) vec(p);
                key.insert(key.end(), n->weights().begin(), n->weights().end());
                key.insert(key.end(), n->knots().begin(), n->knots().end());
            }
            break;
    }
    key.insert(key.end(), {r.min, r.max});
    return key;
}

/// Whether @p a walks rather than @p b: one choice for the unordered pair, so that the caller's
/// order of the two never changes what is computed (Ruling 27). The higher kind (rankOf); between
/// two of one kind the greater key (keyOf, in a total order of doubles, NaN above all).
bool walksFirst(const Curve3& a, Interval ra, const Curve3& b, Interval rb) {
    const int rankA = rankOf(a);
    const int rankB = rankOf(b);
    if (rankA != rankB) return rankA > rankB;
    const std::vector<double> ka = keyOf(a, ra);
    const std::vector<double> kb = keyOf(b, rb);
    const auto order = [](double x, double y) {
        if (std::isnan(x) || std::isnan(y)) return std::isnan(x) ? (std::isnan(y) ? 0 : 1) : -1;
        return x < y ? -1 : (x > y ? 1 : 0);
    };
    for (std::size_t i = 0; i < std::min(ka.size(), kb.size()); ++i) {
        const int c = order(ka[i], kb[i]);
        if (c != 0) return c > 0;
    }
    return ka.size() >= kb.size();
}

/// The pair in its walking order: the closed form where it has one, else the general path; the
/// plane @p forced (2D) or the curves' own.
void solveOrdered(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
                  const math::ModelTolerance& tol, const CommonPlane* forced,
                  const Options& options, bool swapped, CurveCurveIntersection& out) {
    const CommonPlane plane =
        forced != nullptr ? *forced : detail::commonPlane(a, ra, b, rb, tol.linear);
    if (options.closedForms && typedCurve(a) && typedCurve(b) &&
        (plane.coplanar || b.kind() != CurveKind::Ellipse)) {
        ClosedForm closed(a, ra, b, rb, tol, plane, out);
        closed.setSwapped(swapped);
        closed.run();
        closed.finish();
    } else {
        detail::intersectCurvesGeneral(a, ra, b, rb, tol, plane, swapped, out);
    }
}

/// Whether two circles stand clear of one another all round, by more than the tolerance and what
/// rounding there is: apart along the one's axis, or the one all inside or all outside the
/// cylinder on the other. Two rims about one axis are, wherever they are not one, and nothing else
/// need be worked out for them.
bool circlesAreClear(const Curve3& a, const Curve3& b, double tolerance) {
    const auto* one = dynamic_cast<const CircleCurve*>(&a);
    const auto* two = dynamic_cast<const CircleCurve*>(&b);
    if (one == nullptr || two == nullptr) return false;
    const Vec3 axis = two->frame().z;
    const Vec3 between = one->frame().origin - two->frame().origin;
    const double up = between.dot(axis);
    const double out = (between - axis * up).length();
    const double lean = one->frame().z.cross(axis).length();
    const double r = one->radius();
    const double size = two->frame().origin.length() + between.length() + r + two->radius();
    const double most = tolerance + 1e-12 * size;
    const double inner = r * std::sqrt(std::max(0.0, 1.0 - lean * lean)) - out;
    return std::abs(up) - r * lean > most || inner - two->radius() > most ||
           two->radius() - (out + r) > most;
}

/// The pair as the caller gave it: a NURBS that closes on itself (detail::closes) as the periodic
/// curve it is (detail::ClosedCurve); the ranges and operands checked in the caller's order; then
/// solved with the walker walksFirst chooses, and the result put back in the caller's order.
void solve(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
           const math::ModelTolerance& tol, const CommonPlane* forced, const Options& options,
           CurveCurveIntersection& out) {
    if (detail::closes(a)) {
        const detail::ClosedCurve closed(a);
        solve(closed, ra, b, rb, tol, forced, options, out);
        return;
    }
    if (detail::closes(b)) {
        const detail::ClosedCurve closed(b);
        solve(a, ra, closed, rb, tol, forced, options, out);
        return;
    }
    {
        detail::Pair check(a, ra, b, rb, tol, CommonPlane{}, out);
        if (!check.validate()) return;
    }
    if (options.closedForms && circlesAreClear(a, b, tol.linear)) return;
    if (walksFirst(a, ra, b, rb)) {
        solveOrdered(a, ra, b, rb, tol, forced, options, false, out);
        return;
    }
    CurveCurveIntersection other;
    solveOrdered(b, rb, a, ra, tol, forced, options, true, other);
    for (CurveCurvePoint& p : other.points) std::swap(p.tA, p.tB);
    std::stable_sort(other.points.begin(), other.points.end(),
                     [](const CurveCurvePoint& l, const CurveCurvePoint& r) {
                         return l.tA < r.tA || (l.tA == r.tA && l.tB < r.tB);
                     });
    for (CurveCurveOverlap& o : other.overlaps) std::swap(o.onA, o.onB);
    std::stable_sort(other.overlaps.begin(), other.overlaps.end(),
                     [](const CurveCurveOverlap& l, const CurveCurveOverlap& r) {
                         return l.onA.min < r.onA.min ||
                                (l.onA.min == r.onA.min && l.onB.min < r.onB.min);
                     });
    out.points = std::move(other.points);
    out.overlaps = std::move(other.overlaps);
    if (!other.problem.empty()) addProblem(out.problem, other.problem);
}

/// A 2D curve as a 3D one in the plane z = 0, and the affine map from its own parameter to the
/// 3D curve's: t3 = offset + scale t (scale > 0).
struct Lifted {
    std::unique_ptr<Curve3> owned;
    const Curve3* curve = nullptr;
    double offset = 0.0;
    double scale = 1.0;
};

/// The 3D curve of @p c; empty with the problem's text in @p why where there is none.
bool lift(const Curve2D& c, Lifted& out, std::string& why) {
    const auto finite2 = [](const math::Vec2& v) {
        return std::isfinite(v.x) && std::isfinite(v.y);
    };
    if (const auto* line = dynamic_cast<const Line2D*>(&c)) {
        const math::Vec2 d = line->end() - line->start();
        const double length = std::hypot(d.x, d.y);
        if (!finite2(line->start()) || !finite2(line->end()) || !std::isfinite(length)) {
            why = "a 2D line that is not finite";
            return false;
        }
        if (!(length > 0.0)) {
            why = "a 2D line whose ends are one point";
            return false;
        }
        out.owned = std::make_unique<LineCurve>(Vec3{line->start().x, line->start().y, 0.0},
                                                Vec3{d.x, d.y, 0.0}, length);
    } else if (const auto* circle = dynamic_cast<const Circle2D*>(&c)) {
        if (!finite2(circle->center()) || !(circle->radius() > 0.0) ||
            !std::isfinite(circle->radius())) {
            why = "a 2D circle that is not finite or has no radius";
            return false;
        }
        Frame f;
        f.origin = {circle->center().x, circle->center().y, 0.0};
        out.owned = std::make_unique<CircleCurve>(f, circle->radius());
    } else if (const auto* arc = dynamic_cast<const Arc2D*>(&c)) {
        const double sweep = arc->endAngle() - arc->startAngle();
        if (!finite2(arc->center()) || !(arc->radius() > 0.0) || !std::isfinite(arc->radius()) ||
            !std::isfinite(sweep) || !std::isfinite(arc->startAngle())) {
            why = "a 2D arc that is not finite or has no radius";
            return false;
        }
        if (sweep == 0.0) {
            why = "a 2D arc with no sweep";
            return false;
        }
        // Its angle start + sweep t: a circle turning the arc's way, its parameter the angle (or
        // minus it, for an arc that turns clockwise).
        Frame f;
        f.origin = {arc->center().x, arc->center().y, 0.0};
        if (sweep < 0.0) {
            f.y = {0.0, -1.0, 0.0};
            f.z = {0.0, 0.0, -1.0};
        }
        out.owned = std::make_unique<CircleCurve>(f, arc->radius());
        out.offset = sweep > 0.0 ? arc->startAngle() : -arc->startAngle();
        out.scale = std::abs(sweep);
    } else if (const auto* nurbs = dynamic_cast<const Nurbs2D*>(&c)) {
        out.curve = &nurbs->curve();
        return true;
    } else {
        why = "a 2D curve of a kind not known here";
        return false;
    }
    out.curve = out.owned.get();
    return true;
}

}  // namespace

CurveCurveIntersection intersect(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
                                 const math::ModelTolerance& tol, const Options& options) {
    CurveCurveIntersection result;
    try {
        solve(a, ra, b, rb, tol, nullptr, options, result);
    } catch (const std::exception& e) {
        addProblem(result.problem, std::string("the intersection failed: ") + e.what());
    } catch (...) {
        addProblem(result.problem, "the intersection failed");
    }
    return result;
}

CurveCurveIntersection intersect2d(const Curve2D& a, Interval ra, const Curve2D& b, Interval rb,
                                   double tolerance, const Options& options) {
    CurveCurveIntersection result;
    try {
        Lifted la;
        Lifted lb;
        std::string why;
        if (!lift(a, la, why) || !lift(b, lb, why)) {
            result.problem = why;
            return result;
        }
        const auto to3 = [](const Lifted& l, Interval r) {
            return Interval{l.offset + l.scale * r.min, l.offset + l.scale * r.max};
        };
        math::ModelTolerance tol;
        tol.linear = tolerance;
        CommonPlane plane;
        plane.coplanar = true;
        plane.normal = {0.0, 0.0, 1.0};
        solve(*la.curve, to3(la, ra), *lb.curve, to3(lb, rb), tol, &plane, options, result);
        // Back to each curve's own parameter, held to its range against the map's rounding.
        const auto back = [](const Lifted& l, double t, Interval r) {
            return std::clamp((t - l.offset) / l.scale, r.min, r.max);
        };
        for (CurveCurvePoint& p : result.points) {
            p.tA = back(la, p.tA, ra);
            p.tB = back(lb, p.tB, rb);
            p.point.z = 0.0;
        }
        for (CurveCurveOverlap& o : result.overlaps) {
            o.onA = {back(la, o.onA.min, ra), back(la, o.onA.max, ra)};
            o.onB = {back(lb, o.onB.min, rb), back(lb, o.onB.max, rb)};
        }
    } catch (const std::exception& e) {
        addProblem(result.problem, std::string("the intersection failed: ") + e.what());
    } catch (...) {
        addProblem(result.problem, "the intersection failed");
    }
    return result;
}

}  // namespace hz::geo::intersect
