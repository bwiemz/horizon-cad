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
// hand their nodes to Classifier::classify.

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

#include "Implicit.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Arc2D.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/PolynomialRoots.h"

namespace hz::geo::intersect {

namespace detail {

namespace {

using math::Vec2;
using math::Vec3;

constexpr double kPi = std::numbers::pi;

/// The relative rounding allowed a parameter that is cut at the box's edge.
constexpr double kParameterRounding = 1e-11;
/// How many cuts one step between two samples may need (a pole and an edge at once).
constexpr int kMaxCutsPerStep = 4;
/// Between two samples u jumps by more than a period over this when the curve passes a pole.
constexpr double kPoleJumpDivisor = 4.0;
/// Where a finished pcurve is tested against the box, besides its ends.
constexpr int kPcurveChecks = 64;
/// A surface speed below this is zero: a pole or an apex, where the parameter means nothing, so
/// any parameter there is within the box's margin.
constexpr double kDegenerateSpeed = 1e-12;
/// Bisections end when the bracket cannot be halved; this only bounds a hostile input.
constexpr int kBisectionRounds = 200;
/// How finely an overlap is sampled for where it enters and leaves the box. A stretch inside the
/// box narrower than a 512th of the range, between two samples that both miss it, is not seen.
constexpr int kClipSamples = 512;
/// Rounds of bisection for a stretch's end at the box's edge: the bracket is cut to the rounding of
/// t.
constexpr int kClipRounds = 100;
/// A stretch of an overlap shorter than this (relative to 1 + |t|) is a point where the curve
/// grazes the box, not a stretch.
constexpr double kMinStretch = 1e-12;
/// The general path's runs that lie along the surface (Ruling 20). A run of shallow nodes is a
/// touching (or a crossing) when the separation dips into the band of the tolerance and leaves it
/// again, and an overlap when the curve follows the surface. Over the stretch where the curve is
/// in the band, with side * separation running from its least up to the tolerance at the band's
/// edges (its depth the difference):
/// - The plateau: where side * separation is within a 64th of the depth of its least. A dip of
///   the second order (a tangency) spends an eighth of the stretch there, one of the fourth order
///   about 0.35 of it (64^(-1/4)); a curve that lies on the surface, nearly all of it. More than
///   0.55 of it is an overlap.
constexpr double kPlateauDepth = 1.0 / 64.0;
/// The share is 64^(-1/m) for a contact of order m: 1/8 for order 2, 0.35 for 4, exactly 0.5 for
/// 6 and about 0.59 for 8. A contact of finite order is a point, so the bound lies strictly
/// between orders 6 and 8 (Ruling 22): 0.5 itself would flip order 6 with the offset.
constexpr double kPlateauShare = 0.55;
/// - The wiggles: a dip turns once (down to its extremum and up again), a crossing not at all; a
///   curve that follows the surface within the tolerance turns as often as it wiggles. Three turns
///   or more, each beyond the rounding of the separation, is an overlap.
constexpr int kWiggleTurns = 3;
/// A run that comes no deeper into the band than this fraction of the tolerance is a touching at
/// the band's edge for the plateau: its depth is too small to tell a plateau by.
constexpr double kFlatHeadroom = 1.0 / 16.0;
/// Samples of the separation over a run's stretch in the band, for its plateau and its wiggles.
constexpr int kRunSamples = 129;
/// The closed forms' touching point is a critical point of the implicit equation's polynomial,
/// F = g * separation for a smooth positive g, which is not quite one of the separation where its
/// second derivative is small (a line along a torus's top tilted by 1e-6 puts them 5e-7 apart;
/// for a plane, a sphere and a cylinder the two coincide). It is polished to the separation's
/// own by a secant on the separation's slope along the curve, where that slope (a unit tangent on
/// a unit normal) is above this rounding there.
constexpr double kSlopeRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// The secant's second point, relative to 1 + |t|, and its most rounds.
constexpr double kSecantStart = 1e-7;
constexpr int kPolishRounds = 20;
/// Whether a touching's extremum can be placed (Ruling 21: one decision, both paths'). The root
/// of the separation's slope is uncertain by the slope's rounding over its derivative (the
/// separation's second derivative): placed where that, in space, is within this fraction of the
/// tolerance. At a contact of the fourth order or more the second derivative vanishes and the
/// separation is level to rounding over a stretch (a line along a torus's top tilted by 1e-8 has
/// it at 0.027 of the tolerance): no point of it is the extremum, and the touching is met at the
/// centre of its stretch in the band.
constexpr double kExtremumResolution = 1e-2;
/// The second derivative is a central difference of the slope this far either side (relative to
/// 1 + |t|).
constexpr double kCurvatureStep = 1e-6;
/// The rounding of a separation, in units of the larger coordinate of the point it is measured
/// at: a few units in the last place of each of the sums it is made of. Critical points whose
/// separations are within it of each other cannot be told apart.
constexpr double kSeparationRounding = 64.0 * std::numeric_limits<double>::epsilon();

}  // namespace

void addProblem(std::string& problem, const std::string& what) {
    if (!problem.empty()) problem += "; ";
    problem += what;
}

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

/// A copy of a pcurve moved by @p by in (u, v), of the same type, or null for a type not known.
std::shared_ptr<const Curve2D> moved(const Curve2D& c, const Vec2& by) {
    if (const auto* line = dynamic_cast<const Line2D*>(&c)) {
        return std::make_shared<Line2D>(line->start() + by, line->end() + by);
    }
    if (const auto* circle = dynamic_cast<const Circle2D*>(&c)) {
        return std::make_shared<Circle2D>(circle->center() + by, circle->radius());
    }
    if (const auto* arc = dynamic_cast<const Arc2D*>(&c)) {
        return std::make_shared<Arc2D>(arc->center() + by, arc->radius(), arc->startAngle(),
                                       arc->endAngle());
    }
    if (const auto* nurbs = dynamic_cast<const Nurbs2D*>(&c)) {
        std::vector<Vec2> points;
        for (const Vec3& p : nurbs->curve().controlPoints())
            points.push_back({p.x + by.x, p.y + by.y});
        return std::make_shared<Nurbs2D>(std::move(points), nurbs->curve().weights(),
                                         nurbs->curve().knots(), nurbs->curve().degree());
    }
    return nullptr;
}

}  // namespace

// --- Placer ------------------------------------------------------------------------------------

Placer::Placer(const Surface& s, const UvBox& box, double tol) : s_(s), box_(box), tol_(tol) {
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

bool Placer::placeExactly(const Vec3& p, Vec2& out) const {
    const Vec2 uv = s_.invert(p);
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
    : c_(c),
      t0_(range.min),
      t1_(range.max),
      s_(s),
      box_(box),
      tol_(tol),
      out_(out),
      placer_(s, box, tol.linear) {}

double Classifier::sd(double t) const {
    const auto d = signedDistance(s_, c_.evaluate(t));
    return d ? *d : std::numeric_limits<double>::quiet_NaN();
}

bool Classifier::fail(const std::string& why) {
    addProblem(out_.problem, why);
    return false;
}

bool Classifier::validateRange() {
    if (!(tol_.linear > 0.0) || !std::isfinite(tol_.linear)) {
        return fail("the tolerance is not positive and finite");
    }
    if (!std::isfinite(t0_) || !std::isfinite(t1_)) return fail("the curve's range is not finite");
    if (t1_ < t0_) return fail("the curve's range is empty");
    if (c_.periodic()) {
        const Interval natural = c_.range();
        if (t1_ - t0_ > (natural.max - natural.min) * (1.0 + kPeriodSlack)) {
            return fail("the curve's range is wider than its period");
        }
    }
    return true;
}

bool Classifier::validateSurface() {
    if (s_.kind() == SurfaceKind::Nurbs) return true;  // the general path checks its net
    const Frame* f = frameOf(s_);
    if (f == nullptr || !finite(f->origin) || !finite(f->x) || !finite(f->y) || !finite(f->z)) {
        return fail("the surface's frame is not finite");
    }
    const auto bad = [](double v) { return !std::isfinite(v) || v == 0.0; };
    switch (s_.kind()) {
        case SurfaceKind::Plane:
            if (bad(static_cast<const Plane&>(s_).scale())) return fail("a plane with no scale");
            break;
        case SurfaceKind::Cylinder: {
            const auto& cyl = static_cast<const Cylinder&>(s_);
            if (bad(cyl.radius()) || bad(cyl.axialScale())) return fail("a degenerate cylinder");
            break;
        }
        case SurfaceKind::Cone: {
            const auto& cone = static_cast<const Cone&>(s_);
            const double t = std::tan(cone.halfAngle());
            if (!std::isfinite(cone.radius()) || !std::isfinite(t) || bad(cone.axialScale()) ||
                (cone.radius() == 0.0 && t == 0.0) || std::abs(cone.halfAngle()) >= kPi / 2) {
                return fail("a degenerate cone");
            }
            break;
        }
        case SurfaceKind::Sphere:
            if (bad(static_cast<const Sphere&>(s_).radius())) return fail("a degenerate sphere");
            break;
        case SurfaceKind::Torus: {
            const auto& torus = static_cast<const Torus&>(s_);
            if (!(torus.minorRadius() > 0.0) || !(torus.majorRadius() > torus.minorRadius()) ||
                !std::isfinite(torus.majorRadius())) {
                return fail("a torus whose tube reaches its axis is not supported before stage 6");
            }
            break;
        }
        case SurfaceKind::Nurbs:
            break;
    }
    return true;
}

bool Classifier::validateBox() {
    const auto check = [&](const Interval& b, bool periodic, const Interval& natural,
                           const char* name) {
        if (!std::isfinite(b.min) || !std::isfinite(b.max)) {
            return fail(std::string("the box's ") + name + " is not finite");
        }
        if (b.max < b.min) return fail(std::string("the box's ") + name + " is empty");
        if (periodic) {
            const double period = natural.max - natural.min;
            if (b.max - b.min > period * (1.0 + kPeriodSlack)) {
                return fail(std::string("the box's ") + name + " is wider than its period");
            }
        }
        return true;
    };
    return check(box_.u, s_.periodicU(), s_.uRange(), "u") &&
           check(box_.v, s_.periodicV(), s_.vRange(), "v");
}

// --- Classifier: the touching rule -----------------------------------------------------------

double Classifier::crossing(double a, double b, double va) const {
    double lo = a;
    double hi = b;
    const bool lowNegative = va < 0.0;
    for (int i = 0; i < kBisectionRounds; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (mid <= lo || mid >= hi) break;
        const double v = sd(mid);
        if (v == 0.0) return mid;
        if ((v < 0.0) == lowNegative) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return std::abs(sd(lo)) <= std::abs(sd(hi)) ? lo : hi;
}

double Classifier::bandEdge(double deep, double shallow, double* outside) const {
    // |separation| <= tol at `shallow`, above it at `deep`: the last place inside the band.
    for (int i = 0; i < kBisectionRounds; ++i) {
        const double mid = 0.5 * (deep + shallow);
        if (mid <= std::min(deep, shallow) || mid >= std::max(deep, shallow)) break;
        if (std::abs(sd(mid)) <= tol_.linear) {
            shallow = mid;
        } else {
            deep = mid;
        }
    }
    if (outside != nullptr) *outside = deep;
    return shallow;
}

bool Classifier::flatStretch(double before, double first, double last, double after, double& a,
                             double& b, double& worst) const {
    // The band's edges about the run: where the curve enters it (or the range's start, for a run
    // the range starts in) and where it leaves it; the side it is on outside, where it leaves.
    double outA = before;
    double outB = after;
    a = before < first ? bandEdge(before, first, &outA) : first;
    b = after > last ? bandEdge(after, last, &outB) : last;
    if (!(b > a)) return false;
    double side = 1.0;
    if (before < first) {
        side = sd(outA) < 0.0 ? -1.0 : 1.0;
    } else if (after > last) {
        side = sd(outB) < 0.0 ? -1.0 : 1.0;
    }
    std::vector<double> along(kRunSamples);
    double least = std::numeric_limits<double>::infinity();
    double scale = 1.0;
    worst = 0.0;
    for (int i = 0; i < kRunSamples; ++i) {
        const double t = a + (b - a) * i / (kRunSamples - 1);
        const double v = sd(t);
        if (!std::isfinite(v)) return false;
        along[static_cast<std::size_t>(i)] = side * v;
        least = std::min(least, side * v);
        worst = std::max(worst, std::abs(v));
        const Vec3 p = c_.evaluate(t);
        scale = std::max({scale, 1.0 + std::abs(p.x), 1.0 + std::abs(p.y), 1.0 + std::abs(p.z)});
    }
    if (worst > tol_.linear) return false;
    // The plateau.
    const double depth = tol_.linear - least;
    if (depth >= kFlatHeadroom * tol_.linear) {
        int level = 0;
        for (const double x : along) {
            if (x <= least + kPlateauDepth * depth) ++level;
        }
        if (level > kPlateauShare * kRunSamples) return true;
    }
    // The wiggles: turns of the sampled separation, each by more than its rounding.
    const double rounding = kSeparationRounding * scale;
    int turns = 0;
    int heading = 0;  // +1 rising, -1 falling, 0 not yet moved
    double extreme = along.front();
    for (std::size_t i = 1; i < along.size(); ++i) {
        const double x = along[i];
        if (heading == 0) {
            if (x > extreme + rounding) heading = 1;
            if (x < extreme - rounding) heading = -1;
            if (heading != 0) extreme = x;
        } else if (heading > 0) {
            if (x > extreme) {
                extreme = x;
            } else if (x < extreme - rounding) {
                ++turns;
                heading = -1;
                extreme = x;
            }
        } else {
            if (x < extreme) {
                extreme = x;
            } else if (x > extreme + rounding) {
                ++turns;
                heading = 1;
                extreme = x;
            }
        }
    }
    return turns >= kWiggleTurns;
}

void Classifier::classify(const std::vector<Node>& nodes, bool general) {
    const std::size_t n = nodes.size();
    for (const Node& node : nodes) {
        if (!std::isfinite(node.value)) {
            addProblem(out_.problem, "a distance is not finite");
            return;
        }
    }
    // The curve stays within the tolerance of the surface all along: it lies on it.
    const std::vector<char> band = inBand(nodes);
    bool allShallow = true;
    double worst = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        allShallow = allShallow && band[i] != 0;
        worst = std::max(worst, std::abs(nodes[i].value));
    }
    if (allShallow && n > 1) {
        overlap(t0_, t1_, worst);
        return;
    }
    std::vector<Raw> found;
    if (general) {
        generalRuns(nodes, band, found);
    } else {
        closedRuns(nodes, band, found);
    }
    std::stable_sort(found.begin(), found.end(),
                     [](const Raw& l, const Raw& r) { return l.t < r.t; });
    for (const Raw& r : found) addPoint(r);
}

double Classifier::extremumOf(const std::vector<Node>& nodes, std::size_t from, std::size_t to,
                              double side, Among among) const {
    // The least side * separation, and the nodes within the rounding of it.
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t k = from; k < to; ++k) {
        if (!counted(nodes[k], among)) continue;
        least = std::min(least, side * nodes[k].value);
    }
    double first = std::numeric_limits<double>::infinity();
    double last = -first;
    for (std::size_t k = from; k < to; ++k) {
        if (!counted(nodes[k], among)) continue;
        if (side * nodes[k].value <= least + separationRounding(nodes[k].t)) {
            first = std::min(first, nodes[k].t);
            last = std::max(last, nodes[k].t);
        }
    }
    return 0.5 * (first + last);
}

double Classifier::slope(double t) const {
    // The separation's derivative along the curve: the unit tangent on the unit normal at the
    // nearest point (the distance's gradient).
    const CurveDerivatives d = c_.derivatives(t);
    const Vec2 uv = footOf(t);
    const Vec3 n = s_.normal(uv.x, uv.y);
    const double speed = d.d1.length();
    if (!(speed > 0.0) || !(n.length() > 0.0)) return std::numeric_limits<double>::quiet_NaN();
    return d.d1.dot(n) / (speed * n.length());
}

bool Classifier::placeable(double t) const {
    const double h = kCurvatureStep * (1.0 + std::abs(t));
    const double second = (slope(t + h) - slope(t - h)) / (2.0 * h);
    const double speed = c_.derivatives(t).d1.length();
    if (!std::isfinite(second) || !(std::abs(second) > 0.0) || !std::isfinite(speed)) return false;
    return kSlopeRounding / std::abs(second) * speed <= kExtremumResolution * tol_.linear;
}

double Classifier::touchingAt(const std::vector<Node>& nodes, std::size_t a, std::size_t b,
                              double side, Among among, double inA, double inB) const {
    const double t = polished(extremumOf(nodes, a + 1, b, side, among), nodes[a].t, nodes[b].t);
    return placeable(t) ? t : 0.5 * (inA + inB);
}

double Classifier::polished(double t, double lo, double hi) const {
    // A secant on the slope from t, held to [lo, hi]; taken only where the slope at t is above its
    // rounding and the secant at least halves it.
    const double f0 = slope(t);
    if (!std::isfinite(f0) || std::abs(f0) <= kSlopeRounding) return t;
    double a = t;
    double fa = f0;
    double b = t + kSecantStart * (1.0 + std::abs(t)) * (f0 > 0.0 ? -1.0 : 1.0);
    double fb = slope(b);
    for (int i = 0; i < kPolishRounds && std::isfinite(fb) && fb != fa; ++i) {
        const double next = std::clamp(b - fb * (b - a) / (fb - fa), lo, hi);
        a = b;
        fa = fb;
        b = next;
        fb = slope(b);
        if (!std::isfinite(fb) || std::abs(fb) <= kSlopeRounding || b == a) break;
    }
    return std::isfinite(fb) && std::abs(fb) <= 0.5 * std::abs(f0) && b > lo && b < hi ? b : t;
}

void Classifier::closedRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                            std::vector<Raw>& found) {
    const std::size_t n = nodes.size();
    const auto value = [&](std::size_t i) { return nodes[i].value; };
    const auto shallow = [&](std::size_t i) { return band[i] != 0; };
    const auto sign = [](double v) { return v < 0.0 ? -1.0 : 1.0; };
    // The point of the inner run of `ns` between its deep nodes a and b, if it has one.
    const auto inner = [&](const std::vector<Node>& ns, std::size_t a, std::size_t b, Raw& r) {
        if ((ns[a].value < 0.0) != (ns[b].value < 0.0)) {
            r = {crossing(ns[a].t, ns[b].t, ns[a].value), Contact::Crossing, false};
            return true;
        }
        if (b == a + 1) return false;
        // Dips into the tolerance and returns: one touching point, at the run's extremum where it
        // can be placed, else at the centre of its stretch in the band (touchingAt, the general
        // path's own).
        const double inA = bandEdge(ns[a].t, ns[a + 1].t);
        const double inB = bandEdge(ns[b].t, ns[b - 1].t);
        r = {touchingAt(ns, a, b, sign(ns[a].value), Among::All, inA, inB), Contact::Touching,
             false};
        return true;
    };

    std::size_t firstDeep = 0;
    while (firstDeep < n && shallow(firstDeep)) ++firstDeep;
    std::size_t lastDeep = n;
    while (lastDeep > 0 && shallow(lastDeep - 1)) --lastDeep;
    // A closed range's two ends are one point and the curve goes on through it: the shallow run
    // at the end and the one at the start are one run, the inner run it would be without the seam.
    const bool joinedRun = closedTurn() && firstDeep > 0 && firstDeep < n && lastDeep < n;
    if (firstDeep < n) {
        if (firstDeep > 0 && !joinedRun) {
            // The curve starts on the surface.
            const std::size_t b = firstDeep;
            found.push_back(endRun(nodes, 0, b, 0, sign(value(b)), Among::All, t0_, nodes[b].t, t0_,
                                   bandEdge(nodes[b].t, nodes[b - 1].t)));
        }
        std::size_t a = firstDeep;
        while (true) {
            std::size_t b = a + 1;
            while (b < n && shallow(b)) ++b;
            if (b >= n) {
                if (a + 1 < n && !joinedRun) {
                    // And ends on it.
                    found.push_back(endRun(nodes, a + 1, n, n - 1, sign(value(a)), Among::All,
                                           nodes[a].t, t1_, bandEdge(nodes[a].t, nodes[a + 1].t),
                                           t1_));
                }
                break;
            }
            Raw r{};
            if (inner(nodes, a, b, r)) found.push_back(r);
            a = b;
        }
        if (joinedRun) {
            const std::vector<Node> seam = acrossTheSeam(nodes, firstDeep, lastDeep);
            Raw r{};
            if (inner(seam, 0, seam.size() - 1, r)) {
                r.t = intoRange(r.t);
                found.push_back(r);
            }
        }
    } else if (n == 1) {
        found.push_back({nodes[0].t, Contact::Crossing, true});  // a single parameter, on it
    }
}

void Classifier::generalRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                             std::vector<Raw>& found) {
    const std::size_t n = nodes.size();
    const auto value = [&](std::size_t i) { return nodes[i].value; };
    const auto shallow = [&](std::size_t i) { return band[i] != 0; };
    // A run's side towards the deep node `deep` of `ns`, from its node `edge`: the sign of the
    // separation just outside where the run leaves the band, near the surface.
    struct Side {
        double in = 0.0;   ///< the last place inside the band
        double out = 0.0;  ///< the first outside it
        double sign = 1.0;
    };
    const auto sideOf = [&](const std::vector<Node>& ns, std::size_t deep, std::size_t edge) {
        Side side;
        side.in = bandEdge(ns[deep].t, ns[edge].t, &side.out);
        side.sign = sd(side.out) < 0.0 ? -1.0 : 1.0;
        return side;
    };
    // A run (from, to) is an overlap stretch, not a point, where the curve lies along the surface
    // there: where the run is bounded on each side (that is not the range's end) by the surface's
    // own edge, the curve going on past a NURBS surface that ends (it does not rise away from the
    // surface anywhere, so it lies on it wherever it is over it), or else where its separation is
    // flat. Only a run where the subdivision found the curve lying along the surface can be one.
    struct Stretch {
        double a = 0.0, b = 0.0, worst = 0.0;
    };
    const auto flatRun = [&](std::size_t from, std::size_t to, Stretch& st) {
        bool lies = false;
        for (std::size_t k = from; k < to; ++k) lies = lies || nodes[k].lying;
        if (!lies) return false;
        if (from > 0 || to < n) {
            bool edged = true;
            st.a = t0_;
            st.b = t1_;
            if (from > 0) {
                const Side side = sideOf(nodes, from - 1, from);
                edged = pastEdge(side.out);
                st.a = side.in;
            }
            if (edged && to < n) {
                const Side side = sideOf(nodes, to, to - 1);
                edged = pastEdge(side.out);
                st.b = side.in;
            }
            if (edged) {
                st.worst = 0.0;
                for (std::size_t k = from; k < to; ++k) {
                    st.worst = std::max(st.worst, std::abs(value(k)));
                }
                return true;
            }
        }
        const double before = from > 0 ? nodes[from - 1].t : nodes[from].t;
        const double after = to < n ? nodes[to].t : nodes[to - 1].t;
        return flatStretch(before, nodes[from].t, nodes[to - 1].t, after, st.a, st.b, st.worst);
    };
    // A run the range starts or ends in: an overlap stretch if it lies flat along the surface,
    // else its point by the closed forms' own endRun, its side read near the surface.
    const auto endRunOf = [&](std::size_t from, std::size_t to) {
        Stretch st;
        if (flatRun(from, to, st)) {
            overlap(st.a, st.b, st.worst);
            return;
        }
        if (from == 0) {
            const Side after = sideOf(nodes, to, to - 1);
            found.push_back(endRun(nodes, from, to, 0, after.sign, Among::Critical, t0_,
                                   nodes[to].t, t0_, after.in));
        } else {
            const Side before = sideOf(nodes, from - 1, from);
            found.push_back(endRun(nodes, from, to, n - 1, before.sign, Among::Critical,
                                   nodes[from - 1].t, t1_, before.in, t1_));
        }
    };
    // The point of the run of `ns` between its deep nodes a and b, if it has one.
    const auto innerPoint = [&](const std::vector<Node>& ns, std::size_t a, std::size_t b, Raw& r) {
        const Side before = sideOf(ns, a, a + 1);
        const Side after = sideOf(ns, b, b - 1);
        std::size_t roots = 0;
        std::size_t transversal = 0;
        std::size_t critical = 0;
        bool lies = false;
        std::size_t root = a;
        for (std::size_t k = a + 1; k < b; ++k) {
            if (ns[k].crossing) {
                ++roots;
                root = k;
            }
            if (ns[k].crossing && ns[k].transversal) ++transversal;
            if (ns[k].critical) ++critical;
            lies = lies || ns[k].lying;
        }
        // A run whose one feature is a root certified transversal: the curve passes through.
        const bool through = roots == 1 && transversal == 1 && critical == 0 && !lies;
        if (through || before.sign != after.sign) {
            const double t = roots == 1 ? ns[root].t : crossing(before.out, after.out, before.sign);
            r = {t, Contact::Crossing, false};
            return std::abs(sd(t)) <= tol_.linear;
        }
        // At the run's extremum, by the closed forms' own touchingAt: among its critical nodes
        // where it can be placed, else at the centre of the band's stretch; where Newton's method
        // found no extremum, at its roots (a corner of the curve touching the surface, met
        // exactly), or else at the centre.
        const double t =
            critical > 0 ? touchingAt(ns, a, b, before.sign, Among::Critical, before.in, after.in)
            : roots > 0  ? extremumOf(ns, a + 1, b, before.sign, Among::Roots)
                         : 0.5 * (before.in + after.in);
        r = {t, Contact::Touching, false};
        return true;
    };
    // A run between the deep nodes a and b.
    const auto innerRun = [&](std::size_t a, std::size_t b) {
        Stretch st;
        if (flatRun(a + 1, b, st)) {
            overlap(st.a, st.b, st.worst);  // lies along the surface between
            return;
        }
        Raw r{};
        if (innerPoint(nodes, a, b, r)) found.push_back(r);
    };

    std::size_t firstDeep = 0;
    while (firstDeep < n && shallow(firstDeep)) ++firstDeep;
    std::size_t lastDeep = n;
    while (lastDeep > 0 && shallow(lastDeep - 1)) --lastDeep;
    // A closed range's two ends are one point, as in closedRuns; a joined run that is flat at both
    // ends is the two stretches of an overlap the range's ends cut.
    const bool joinedRun = closedTurn() && firstDeep > 0 && firstDeep < n && lastDeep < n;
    Stretch head;
    Stretch tail;
    const bool joinedFlat = joinedRun && flatRun(0, firstDeep, head) && flatRun(lastDeep, n, tail);
    if (firstDeep < n) {
        if (joinedFlat) {
            overlap(head.a, head.b, head.worst);
        } else if (firstDeep > 0 && !joinedRun) {
            endRunOf(0, firstDeep);  // the curve starts on the surface
        }
        std::size_t a = firstDeep;
        while (true) {
            std::size_t b = a + 1;
            while (b < n && shallow(b)) ++b;
            if (b >= n) {
                if (a + 1 < n && !joinedRun) endRunOf(a + 1, n);  // and ends on it
                break;
            }
            if (b > a + 1) {
                innerRun(a, b);
            } else if ((value(a) < 0.0) != (value(b) < 0.0)) {
                // Two deep nodes of opposite signs with nothing found between: a crossing the
                // subdivision did not see, or a sign that is not a meeting (a NURBS surface's
                // nearest point jumping, far off it), which is no point.
                const double t = crossing(nodes[a].t, nodes[b].t, value(a));
                if (std::abs(sd(t)) <= tol_.linear) found.push_back({t, Contact::Crossing, false});
            }
            a = b;
        }
        if (joinedFlat) {
            overlap(tail.a, tail.b, tail.worst);
        } else if (joinedRun) {
            const std::vector<Node> seam = acrossTheSeam(nodes, firstDeep, lastDeep);
            Raw r{};
            if (innerPoint(seam, 0, seam.size() - 1, r)) {
                r.t = intoRange(r.t);
                found.push_back(r);
            }
        }
    } else if (n == 1) {
        found.push_back({nodes[0].t, Contact::Crossing, true});  // a single parameter, on it
    }
}

bool Classifier::counted(const Node& node, Among among) {
    return among == Among::All || (among == Among::Critical && node.critical) ||
           (among == Among::Roots && node.crossing);
}

Classifier::Raw Classifier::endRun(const std::vector<Node>& nodes, std::size_t from, std::size_t to,
                                   std::size_t end, double side, Among among, double lo, double hi,
                                   double inA, double inB) const {
    const double tEnd = nodes[end].t;
    const Raw atEnd{tEnd, Contact::Crossing, true};
    // Whether the run has an extremum inside the range: the separation, signed towards the run's
    // deep side, rising into the range's end (falling from its start) by more than the slope's
    // rounding. Else the run only falls to the end, or the end is its extremum (a tangent line
    // that ends where it touches): the curve ends on the surface. The slope is one function both
    // paths evaluate alike, where the nodes they have about the end are not (the closed forms'
    // critical point of the implicit equation stands beside the separation's own, and the
    // general path merges an extremum within a node's rounding of the end into the end).
    const bool atStart = end == 0;
    const double inward = atStart ? -1.0 : 1.0;
    if (!(side * inward * slope(tEnd) > kSlopeRounding)) return atEnd;
    // The extremum, as an inner run's: polished from the closed forms' critical point of the
    // implicit equation to the separation's own. Where the run has none (that critical point may
    // lie past the range's end while the separation's own lies inside it, or Newton's method may
    // not have settled on it), polished from the range's end.
    const std::size_t a = atStart ? from + 1 : from;
    const std::size_t b = atStart ? to : to - 1;
    bool any = false;
    for (std::size_t k = a; k < b; ++k) any = any || counted(nodes[k], among);
    const double t = polished(any ? extremumOf(nodes, a, b, side, among) : tEnd, lo, hi);
    // Too flat to polish from the end: the extremum cannot be placed.
    if (t == tEnd) return {0.5 * (inA + inB), Contact::Touching, false};
    // The end is the nearer only past the rounding (a dip through the surface that the range ends
    // in before it comes back).
    const double there = std::abs(sd(t));
    if (!std::isfinite(there) || std::abs(nodes[end].value) < there - separationRounding(t)) {
        return atEnd;
    }
    return {placeable(t) ? t : 0.5 * (inA + inB), Contact::Touching, false};
}

std::vector<Node> Classifier::acrossTheSeam(const std::vector<Node>& nodes, std::size_t firstDeep,
                                            std::size_t lastDeep) const {
    const double p = period();
    std::vector<Node> seam;
    // The deep node before the run and the run's nodes up to (not with) t1, a period back. One
    // within the slack of a period of t1 is the seam itself, which t0 is.
    for (std::size_t k = lastDeep - 1; k + 1 < nodes.size(); ++k) {
        Node node = nodes[k];
        node.t -= p;
        if (k > lastDeep - 1 && node.t >= t0_) break;
        seam.push_back(node);
    }
    for (std::size_t k = 0; k <= firstDeep; ++k) seam.push_back(nodes[k]);
    return seam;
}

double Classifier::intoRange(double t) const {
    if (std::abs(t - t0_) <= kNodeMerge * (1.0 + std::abs(t0_))) return t0_;
    return t < t0_ ? std::min(t + period(), t1_) : t;
}

std::vector<char> Classifier::inBand(const std::vector<Node>& nodes) const {
    const std::size_t n = nodes.size();
    std::vector<char> within(n, 0);
    std::vector<char> beyond(n, 0);
    std::vector<char> near(n, 0);  // within the separation's rounding of the tolerance, either side
    for (std::size_t k = 0; k < n; ++k) {
        const double v = std::abs(nodes[k].value);
        within[k] = v <= tol_.linear ? 1 : 0;
        beyond[k] = beyondBand(nodes[k].t, nodes[k].value) ? 1 : 0;
        near[k] = beyond[k] == 0 && v >= tol_.linear - separationRounding(nodes[k].t) ? 1 : 0;
    }
    // A node past the tolerance by no more than its rounding, with the nodes nearest it on each
    // side that are not such nodes both within the tolerance, may be in the band.
    std::vector<char> between(n, 0);
    for (std::size_t i = 0; i < n;) {
        if (within[i] != 0 || beyond[i] != 0) {
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j < n && within[j] == 0 && beyond[j] == 0) ++j;
        if (i > 0 && within[i - 1] != 0 && j < n && within[j] != 0) {
            for (std::size_t k = i; k < j; ++k) between[k] = 1;
        }
        i = j;
    }
    // It is, but at a dip's bottom (Ruling 24). The nodes that read within the rounding of the
    // tolerance, above or below it, make stretches. One that ends on a side at a node past the
    // tolerance by more than its rounding, or at the range's end, is at the run's edge, where the
    // separation passes the tolerance once and its reading flickers about it: its nodes past the
    // tolerance are in the band. (A line along a NURBS torus's top, tilted by 4.62e-8 and 0.9
    // tolerances above it: about the band's edge the separation changes by 1.5e-6 per unit of t,
    // and two nodes 1.2e-10 apart read 1e-7 - 3.5e-18 and 1e-7 + 2.2e-17, with nodes past the
    // tolerance by 8.7e-14 and more beyond them; the rounding allowed there, 64 units in the last
    // place of the point's 3.4, is 6.3e-14.) One that ends at nodes deeper in the band on both
    // sides is a dip's bottom past the tolerance (or a bump between two touchings): the curve
    // leaves the band there, at its node past the tolerance farthest (the earliest of equals),
    // as the closed forms' lone critical node at the bottom says, however many samples flank it
    // on the general path; its other nodes past the tolerance flicker about the bottom's edges.
    std::vector<char> in = within;
    for (std::size_t i = 0; i < n;) {
        if (near[i] == 0) {
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j < n && near[j] != 0) ++j;
        const bool edge = i == 0 || beyond[i - 1] != 0 || j == n || beyond[j] != 0;
        std::size_t bottom = n;
        if (!edge) {
            for (std::size_t k = i; k < j; ++k) {
                if (within[k] != 0) continue;
                if (bottom == n || std::abs(nodes[k].value) > std::abs(nodes[bottom].value)) {
                    bottom = k;
                }
            }
        }
        for (std::size_t k = i; k < j; ++k) {
            if (between[k] != 0 && k != bottom) in[k] = 1;
        }
        i = j;
    }
    return in;
}

double Classifier::separationRounding(double t) const {
    const Vec3 p = c_.evaluate(t);
    return kSeparationRounding * (1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}));
}

bool Classifier::beyondBand(double t, double value) const {
    return !(std::abs(value) <= tol_.linear + separationRounding(t));
}

bool Classifier::closedTurn() const {
    return c_.periodic() && t1_ - t0_ >= period() * (1.0 - kPeriodSlack);
}

double Classifier::period() const {
    return c_.range().max - c_.range().min;
}

Vec2 Classifier::footOf(double t) const {
    return s_.invert(c_.evaluate(t));
}

bool Classifier::pastEdge(double /*t*/) const {
    return false;  // a typed surface has no edge: it runs on without end, or closes
}

void Classifier::addPoint(const Raw& r) {
    const Vec3 p = c_.evaluate(r.t);
    Vec2 uv;
    if (!placer_.placeUv(footOf(r.t), uv)) return;  // outside the box
    const double off = std::max((p - s_.evaluate(uv.x, uv.y)).length(), std::abs(sd(r.t)));
    CurvePoint cp;
    cp.point = p;
    cp.t = r.t;
    cp.uv = uv;
    cp.contact = r.contact;
    cp.tolerance = off;
    if (!(off <= tol_.linear)) {
        addProblem(out_.problem, "a point at t = " + std::to_string(r.t) + " stands " +
                                     std::to_string(off) + " from the surface");
    }
    out_.points.push_back(cp);
}

// --- Classifier: an overlap --------------------------------------------------------------------

bool Classifier::inBox(double t) const {
    Vec2 uv;
    return placer_.placeExactly(c_.evaluate(t), uv);
}

double Classifier::edge(double outside, double inside) const {
    for (int i = 0; i < kClipRounds; ++i) {
        const double mid = 0.5 * (outside + inside);
        if (mid <= std::min(outside, inside) || mid >= std::max(outside, inside)) break;
        if (inBox(mid)) {
            inside = mid;
        } else {
            outside = mid;
        }
    }
    return inside;
}

void Classifier::overlap(double a, double b, double tolerance) {
    // The stretches of [a, b] inside the box.
    std::vector<std::pair<double, double>> stretches;
    if (!(b > a)) return;
    std::vector<char> in(kClipSamples + 1);
    const auto at = [&](int i) { return a + (b - a) * i / kClipSamples; };
    for (int i = 0; i <= kClipSamples; ++i) in[i] = inBox(at(i)) ? 1 : 0;
    double begin = 0.0;
    for (int i = 0; i <= kClipSamples; ++i) {
        if (in[i] != 0 && (i == 0 || in[i - 1] == 0)) {
            begin = i == 0 ? a : edge(at(i - 1), at(i));
        }
        if (in[i] != 0 && (i == kClipSamples || in[i + 1] == 0)) {
            const double end = i == kClipSamples ? b : edge(at(i + 1), at(i));
            if (end - begin > kMinStretch * (1.0 + std::abs(begin)))
                stretches.emplace_back(begin, end);
        }
    }
    for (const auto& st : stretches) splitStretch(st.first, st.second, tolerance);
}

bool Classifier::continuousAt(double t, const Vec2& ref, Vec2& out) const {
    out = placer_.raw(c_.evaluate(t));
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

void Classifier::splitStretch(double a, double b, double tolerance) {
    // Cuts a stretch (inside the box once reduced by the period) where its continuous u or v
    // passes the box's edge, and where it passes through a pole or an apex: a pcurve is
    // continuous and must not leave the box, and the reduced point does not tell where it would.
    Vec2 ref;
    if (!placer_.placeExactly(c_.evaluate(a), ref)) {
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
    for (int i = 1; i <= kClipSamples && std::isnan(lostAt); ++i) {
        const double t = i == kClipSamples ? b : a + (b - a) * i / kClipSamples;
        for (int guard = 0; guard < kMaxCutsPerStep; ++guard) {
            Vec2 cur;
            if (!continuousAt(t, prev, cur)) break;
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

bool Classifier::pcurveInBox(const Pcurve& pc) const {
    // The pcurve lies in the box: at its ends and 64 places between, to the margin of the box's
    // edges (tol over the surface's speed) and the rounding of a parameter.
    for (int i = 0; i <= kPcurveChecks; ++i) {
        const double s = pc.start + (pc.end - pc.start) * i / kPcurveChecks;
        const Vec2 uv = pc.curve->evaluate(s);
        const Vec2 m = placer_.margins(uv);
        const double ru = Placer::rounding(box_.u);
        const double rv = Placer::rounding(box_.v);
        if (!(uv.x >= box_.u.min - m.x - ru && uv.x <= box_.u.max + m.x + ru &&
              uv.y >= box_.v.min - m.y - rv && uv.y <= box_.v.max + m.y + rv)) {
            return false;
        }
    }
    return true;
}

void Classifier::addStretch(double a, double b, double tolerance) {
    Pcurve pc = pcurveOn(s_, c_, a, b, tol_.linear);
    const std::string where =
        "the overlap from t = " + std::to_string(a) + " to " + std::to_string(b);
    if (!pc.curve) {
        addProblem(out_.problem, where + " has no pcurve: " + pc.problem);
        return;
    }
    if (!pc.problem.empty()) addProblem(out_.problem, where + ": " + pc.problem);

    // The pcurve's own window may be a period off the box's: bring it in.
    const double sMid = 0.5 * (pc.start + pc.end);
    const Vec2 pm = pc.curve->evaluate(sMid);
    Vec2 want;
    Vec2 by{0.0, 0.0};
    if (placer_.place(c_.evaluate(0.5 * (a + b)), want)) {
        const Vec2 m = placer_.margins(want);
        by.x = placer_.shift(pm.x, want.x, box_.u, placer_.periodicU(), placer_.periodOfU(),
                             std::min(m.x, 1.0));
        by.y = placer_.shift(pm.y, want.y, box_.v, placer_.periodicV(), placer_.periodOfV(),
                             std::min(m.y, 1.0));
    }
    if (by.x != 0.0 || by.y != 0.0) {
        const std::shared_ptr<const Curve2D> shifted = moved(*pc.curve, by);
        if (!shifted) {
            addProblem(out_.problem, where + ": its pcurve cannot be moved into the box's window");
        } else {
            pc.curve = shifted;
        }
    }
    if (!pcurveInBox(pc)) {
        addProblem(out_.problem, where + ": its pcurve leaves the box");
    }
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
using detail::Node;
using detail::Poly;
using detail::RationalCurve;
using math::Vec3;

constexpr double kPi = std::numbers::pi;

/// What counts as zero for a polynomial's value against the size of its terms, as rootsIn takes
/// it: a double root of exact coefficients leaves 1e-30, of rounded ones 1e-16; a pair this close
/// is far inside the model tolerance and is merged by the signed distance anyway.
constexpr double kRootRelative = 1e-12;
/// How far past its own ends (in its polynomial's variable, where the whole is [-1, 1]) a chunk
/// looks for critical points, so that one at a join is found.
constexpr double kJoinOverlap = 1e-6;
/// Samples that confirm a polynomial that came out as rounding really is a curve on its surface.
constexpr int kConfirmSamples = 33;
/// The most chunks a conic is cut into: width <= one period, in pieces of half a turn, plus
/// the two the ends of an unaligned range can need.
constexpr int kMaxChunks = 4;

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

Vec3 local(const Frame& f, const Vec3& v) {
    return {v.dot(f.x), v.dot(f.y), v.dot(f.z)};
}

/// The curve as origin + b cos + e sin (a conic) or a + b t (a line, in the parameter tau of the
/// range's own middle).
struct CurveForm {
    bool line = false;
    Vec3 a, b, e;
    double mid = 0.0;   ///< a line's t at tau = 0
    double half = 0.0;  ///< a line's t per unit tau
};

/// One piece of the curve with its own rational form: a line (one piece), or a half-turn of a
/// conic about a multiple of pi.
struct Chunk {
    double a = 0.0, b = 0.0;    ///< its range in t
    double lo = 0.0, hi = 0.0;  ///< its range in its polynomial's variable
    int turn = 0;               ///< a conic's centre is turn * pi
    Poly f;                     ///< the implicit equation substituted, cleaned
    bool zero = false;          ///< it came out as rounding: the curve lies on the surface
};

class Solver : public detail::Classifier {
public:
    using Classifier::Classifier;

    void run() {
        if (!validate()) return;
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
            double worst = 0.0;
            for (int i = 0; i < kConfirmSamples; ++i) {
                const double t = t0_ + (t1_ - t0_) * i / (kConfirmSamples - 1);
                const double v = sd(t);
                if (!std::isfinite(v)) {
                    addProblem(out_.problem, "a distance is not finite");
                    return;
                }
                worst = std::max(worst, std::abs(v));
            }
            if (worst > tol_.linear) {
                addProblem(out_.problem,
                           "the closed form of the curve and the surface is lost to rounding");
                return;
            }
            overlap(t0_, t1_, worst);
            return;
        }
        findPoints();
    }

private:
    // --- validation ------------------------------------------------------------------------

    bool validate() {
        if (!validateRange() || !validateSurface() || !validateBox()) return false;
        switch (c_.kind()) {
            case CurveKind::Line: {
                const auto& line = static_cast<const LineCurve&>(c_);
                if (!finite(line.origin()) || !finite(line.direction()) ||
                    !std::isfinite(line.scale()) || line.scale() == 0.0) {
                    return fail("the line is not finite or has no scale");
                }
                const double h = 0.5 * (t1_ - t0_);
                const double mid = 0.5 * (t0_ + t1_);
                form_.line = true;
                form_.a = line.origin() + line.direction() * (line.scale() * mid);
                form_.b = line.direction() * (line.scale() * h);
                form_.mid = mid;
                form_.half = h;
                break;
            }
            case CurveKind::Circle: {
                const auto& circle = static_cast<const CircleCurve&>(c_);
                const Frame& f = circle.frame();
                if (!finite(f.origin) || !finite(f.x) || !finite(f.y) || !(circle.radius() > 0.0) ||
                    !std::isfinite(circle.radius())) {
                    return fail("the circle is not finite or has no radius");
                }
                form_.a = f.origin;
                form_.b = f.x * circle.radius();
                form_.e = f.y * circle.radius();
                break;
            }
            case CurveKind::Ellipse: {
                const auto& ellipse = static_cast<const EllipseCurve&>(c_);
                const Frame& f = ellipse.frame();
                if (!finite(f.origin) || !finite(f.x) || !finite(f.y) ||
                    !(ellipse.majorRadius() > 0.0) || !(ellipse.minorRadius() > 0.0) ||
                    !std::isfinite(ellipse.majorRadius()) ||
                    !std::isfinite(ellipse.minorRadius())) {
                    return fail("the ellipse is not finite or has no radius");
                }
                form_.a = f.origin;
                form_.b = f.x * ellipse.majorRadius();
                form_.e = f.y * ellipse.minorRadius();
                break;
            }
            default:
                return fail("no closed form");
        }
        return true;
    }

    // --- the polynomials -------------------------------------------------------------------

    /// The curve's coordinates in the surface's frame for one chunk, then the implicit equation.
    bool substitute(Chunk& ch) {
        const Frame& f = *detail::frameOf(s_);
        const Vec3 a = local(f, form_.a - f.origin);
        const Vec3 b = local(f, form_.b);
        const Vec3 e = local(f, form_.e);
        const double sign = (ch.turn % 2 == 0) ? 1.0 : -1.0;
        RationalCurve rc;
        const auto coordinate = [&](double ac, double bc, double ec) {
            if (form_.line) return Poly{{ac, bc}, {std::abs(ac), std::abs(bc)}};
            // a (1 + w^2) + b (1 - w^2) + 2 e w, the half turn's cos s = (1 - w^2)/(1 + w^2) and
            // sin s = 2 w/(1 + w^2), signed for a half turn that runs against the first.
            const double bs = sign * bc;
            const double es = sign * ec;
            const double side = std::abs(ac) + std::abs(bs);
            return Poly{{ac + bs, 2.0 * es, ac - bs}, {side, 2.0 * std::abs(es), side}};
        };
        rc.x = coordinate(a.x, b.x, e.x);
        rc.y = coordinate(a.y, b.y, e.y);
        rc.z = coordinate(a.z, b.z, e.z);
        rc.d = form_.line ? detail::constantPoly(1.0) : Poly{{1.0, 0.0, 1.0}, {1.0, 0.0, 1.0}};
        if (!detail::implicitEquation(s_, rc, ch.f)) return false;
        for (const double v : ch.f.c) {
            if (!std::isfinite(v)) return false;
        }
        detail::clean(ch.f);
        ch.zero = detail::isRoundingZero(ch.f);
        return true;
    }

    bool buildChunks() {
        if (!(t1_ > t0_)) return true;  // a single parameter: nothing to substitute
        if (form_.line) {
            Chunk ch;
            ch.a = t0_;
            ch.b = t1_;
            ch.lo = -1.0;
            ch.hi = 1.0;
            if (!substitute(ch)) return fail("the closed form could not be built");
            chunks_.push_back(std::move(ch));
            return true;
        }
        const long first = static_cast<long>(std::floor((t0_ + kPi / 2) / kPi));
        const long last = static_cast<long>(std::ceil((t1_ - kPi / 2) / kPi));
        if (last - first + 1 > kMaxChunks) return fail("the curve's range is too wide");
        for (long k = first; k <= last; ++k) {
            Chunk ch;
            ch.turn = static_cast<int>(k);
            ch.a = std::max(t0_, static_cast<double>(k) * kPi - kPi / 2);
            ch.b = std::min(t1_, static_cast<double>(k) * kPi + kPi / 2);
            if (!(ch.b > ch.a)) continue;
            // Within a half turn of the centre, tan(s / 2) stays in [-1, 1].
            ch.lo = std::clamp(std::tan((ch.a - static_cast<double>(k) * kPi) / 2), -1.0, 1.0);
            ch.hi = std::clamp(std::tan((ch.b - static_cast<double>(k) * kPi) / 2), -1.0, 1.0);
            if (!substitute(ch)) return fail("the closed form could not be built");
            chunks_.push_back(std::move(ch));
        }
        return true;
    }

    // --- the points ------------------------------------------------------------------------

    void findPoints() {
        // The nodes: the ends of the range and the polynomial's critical points in it.
        std::vector<double> nodes{t0_};
        std::vector<double> critical;
        for (const Chunk& ch : chunks_) {
            // The polynomial of each chunk is its own chart, monotone between its own critical
            // points only: a join is a node too, where the distance is measured.
            critical.push_back(ch.b);
            if (ch.f.c.size() < 2) continue;
            std::vector<double> dp(ch.f.c.size() - 1);
            for (std::size_t i = 1; i < ch.f.c.size(); ++i)
                dp[i - 1] = static_cast<double>(i) * ch.f.c[i];
            // A critical point exactly at the join of two chunks may lie a rounding outside both:
            // each looks a little past its own end, and what falls outside the range is dropped.
            const double lo = ch.lo - kJoinOverlap;
            const double hi = ch.hi + kJoinOverlap;
            for (const math::PolynomialRoot& r : math::rootsIn(dp, lo, hi, kRootRelative)) {
                critical.push_back(form_.line ? form_.mid + form_.half * r.x
                                              : ch.turn * kPi + 2.0 * std::atan(r.x));
            }
        }
        std::sort(critical.begin(), critical.end());
        const auto same = [](double a, double b) {
            return std::abs(a - b) <= detail::kNodeMerge * (1.0 + std::abs(a));
        };
        for (const double t : critical) {
            if (same(t, nodes.back()) || same(t, t1_) || t <= nodes.back() || t >= t1_) continue;
            nodes.push_back(t);
        }
        if (t1_ > t0_) nodes.push_back(t1_);

        std::vector<Node> measured(nodes.size());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            measured[i].t = nodes[i];
            measured[i].value = sd(nodes[i]);
        }
        classify(measured, false);
    }

    CurveForm form_;
    std::vector<Chunk> chunks_;
};

}  // namespace

CurveSurfaceIntersection intersect(const Curve3& c, Interval range,
                                   std::shared_ptr<const Surface> s, const UvBox& box,
                                   const math::ModelTolerance& tol, const Options& options) {
    CurveSurfaceIntersection result;
    try {
        if (!s) {
            result.problem = "no surface";
            return result;
        }
        const bool typedCurve = c.kind() == CurveKind::Line || c.kind() == CurveKind::Circle ||
                                c.kind() == CurveKind::Ellipse;
        if (options.closedForms && typedCurve && s->kind() != SurfaceKind::Nurbs) {
            Solver(c, range, *s, box, tol, result).run();
        } else {
            detail::intersectGeneral(c, range, *s, box, tol, result);
        }
    } catch (const std::exception& e) {
        addProblem(result.problem, std::string("the intersection failed: ") + e.what());
    } catch (...) {
        addProblem(result.problem, "the intersection failed");
    }
    return result;
}

}  // namespace hz::geo::intersect
