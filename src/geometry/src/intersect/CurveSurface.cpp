// A line, circle or ellipse against an analytic surface, in closed form (exact kernel, stage 4).
//
// The curve's coordinates in the surface's frame are rational in one parameter: linear for a
// line, and for a conic, quadratic over 1 + w^2 in w = tan(s / 2) (s the angle from the centre of
// the half of the conic taken). The surface's implicit equation, made homogeneous, then gives a
// polynomial in that parameter of degree <= 4 (<= 8 for a torus) whose real roots are the
// meetings. What those roots are (a crossing, a touching, or one of two that the tolerance
// merges) is decided by the true signed distance along the curve at the polynomial's critical
// points, so the library's one touching rule holds here as it does on the general path.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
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

namespace {

using detail::Poly;
using detail::RationalCurve;
using math::Vec2;
using math::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

/// What counts as zero for a polynomial's value against the size of its terms, as rootsIn takes
/// it: a double root of exact coefficients leaves 1e-30, of rounded ones 1e-16; a pair this close
/// is far inside the model tolerance and is merged by the signed distance anyway.
constexpr double kRootRelative = 1e-12;
/// A curve parameter this close to another (relative to 1 + |t|) is the same node: a critical
/// point found in two neighbouring halves of a conic, or at the end of the range.
constexpr double kNodeMerge = 1e-10;
/// A periodic curve's or surface's range may exceed its period by this fraction (rounding in the
/// ends of a range that was computed as 2 pi), and a closed range's two ends are one point within
/// it.
constexpr double kPeriodSlack = 1e-9;
/// How far past its own ends (in its polynomial's variable, where the whole is [-1, 1]) a chunk
/// looks for critical points, so that one at a join is found.
constexpr double kJoinOverlap = 1e-6;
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
/// Samples that confirm a polynomial that came out as rounding really is a curve on its surface.
constexpr int kConfirmSamples = 33;
/// A stretch of an overlap shorter than this (relative to 1 + |t|) is a point where the curve
/// grazes the box, not a stretch.
constexpr double kMinStretch = 1e-12;
/// The most chunks a conic is cut into: width <= one period, in pieces of half a turn, plus
/// the two the ends of an unaligned range can need.
constexpr int kMaxChunks = 4;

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

/// How a surface's box is met: the (u, v) of a point in the box's own window, or not at all.
class Placer {
public:
    Placer(const Surface& s, const UvBox& box, double tol) : s_(s), box_(box), tol_(tol) {
        periodU_ = s.periodicU();
        periodV_ = s.periodicV();
        periodOfU_ = s.uRange().max - s.uRange().min;
        periodOfV_ = s.vRange().max - s.vRange().min;
    }

    /// The point's parameters in the box's window, a point within the margin of an edge put on it.
    bool place(const Vec3& p, Vec2& out) const {
        const Vec2 uv = s_.invert(p);
        if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
        const SurfaceDerivatives d = s_.derivatives(uv.x, uv.y);
        return fit(uv.x, box_.u, periodU_, periodOfU_, margin(d.du.length()), out.x) &&
               fit(uv.y, box_.v, periodV_, periodOfV_, margin(d.dv.length()), out.y);
    }

    /// As place(), but with only the rounding of the parameters as margin: where a stretch of a
    /// curve enters or leaves the box, the stretch is cut at the edge itself.
    bool placeExactly(const Vec3& p, Vec2& out) const {
        const Vec2 uv = s_.invert(p);
        if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
        return fit(uv.x, box_.u, periodU_, periodOfU_, rounding(box_.u), out.x) &&
               fit(uv.y, box_.v, periodV_, periodOfV_, rounding(box_.v), out.y);
    }

    /// The surface's own parameters of the nearest point (in the surface's window, not the box's).
    Vec2 raw(const Vec3& p) const { return s_.invert(p); }

    /// How fast the surface moves with u at (u, v): zero at a pole or an apex.
    double speedU(const Vec2& uv) const { return s_.derivatives(uv.x, uv.y).du.length(); }

    /// The rounding in a parameter near the box's edge: what invert() leaves of a value computed
    /// from the point (a few units in the last place, scaled by the size of the bounds).
    static double rounding(const Interval& box) {
        return kParameterRounding * (1.0 + std::max(std::abs(box.min), std::abs(box.max)));
    }

    /// The margin in each direction at a place: tol / speed.
    Vec2 margins(const Vec2& uv) const {
        const SurfaceDerivatives d = s_.derivatives(uv.x, uv.y);
        return {margin(d.du.length()), margin(d.dv.length())};
    }

    /// The whole periods to add to a parameter @p x (a pcurve's, in the surface's own window) so
    /// that it is in the box's window, given the value @p want the curve has there in the window.
    double shift(double x, double want, const Interval& box, bool periodic, double period,
                 double slack) const {
        if (!periodic) return 0.0;
        if (x >= box.min - slack && x <= box.max + slack) return 0.0;
        return period * std::round((want - x) / period);
    }

    bool periodicU() const { return periodU_; }
    bool periodicV() const { return periodV_; }
    double periodOfU() const { return periodOfU_; }
    double periodOfV() const { return periodOfV_; }

private:
    double margin(double speed) const {
        return speed > kDegenerateSpeed ? tol_ / speed : std::numeric_limits<double>::infinity();
    }

    static bool fit(double x, const Interval& box, bool periodic, double period, double slack,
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

    const Surface& s_;
    UvBox box_;
    double tol_;
    bool periodU_ = false, periodV_ = false;
    double periodOfU_ = 0.0, periodOfV_ = 0.0;
};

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

void addProblem(std::string& problem, const std::string& what) {
    if (!problem.empty()) problem += "; ";
    problem += what;
}

class Solver {
public:
    Solver(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
           const math::ModelTolerance& tol, CurveSurfaceIntersection& out)
        : c_(c),
          t0_(range.min),
          t1_(range.max),
          s_(s),
          box_(box),
          tol_(tol),
          out_(out),
          placer_(s, box, tol.linear) {}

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
            overlap(worst);
            return;
        }
        findPoints();
    }

private:
    // --- validation ------------------------------------------------------------------------

    bool fail(const std::string& why) {
        addProblem(out_.problem, why);
        return false;
    }

    bool validateSurface() {
        if (!(tol_.linear > 0.0) || !std::isfinite(tol_.linear)) {
            return fail("the tolerance is not positive and finite");
        }
        const Frame* f = detail::frameOf(s_);
        if (f == nullptr || !finite(f->origin) || !finite(f->x) || !finite(f->y) || !finite(f->z)) {
            return fail("the surface's frame is not finite");
        }
        const auto bad = [](double v) { return !std::isfinite(v) || v == 0.0; };
        switch (s_.kind()) {
            case SurfaceKind::Plane:
                if (bad(static_cast<const Plane&>(s_).scale()))
                    return fail("a plane with no scale");
                break;
            case SurfaceKind::Cylinder: {
                const auto& cyl = static_cast<const Cylinder&>(s_);
                if (bad(cyl.radius()) || bad(cyl.axialScale()))
                    return fail("a degenerate cylinder");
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
                if (bad(static_cast<const Sphere&>(s_).radius()))
                    return fail("a degenerate sphere");
                break;
            case SurfaceKind::Torus: {
                const auto& torus = static_cast<const Torus&>(s_);
                if (!(torus.minorRadius() > 0.0) || !(torus.majorRadius() > torus.minorRadius()) ||
                    !std::isfinite(torus.majorRadius())) {
                    return fail(
                        "a torus whose tube reaches its axis is not supported before stage 6");
                }
                break;
            }
            case SurfaceKind::Nurbs:
                return fail("no closed form");
        }
        return true;
    }

    bool validateBox() {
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

    bool validate() {
        if (!std::isfinite(t0_) || !std::isfinite(t1_))
            return fail("the curve's range is not finite");
        if (t1_ < t0_) return fail("the curve's range is empty");
        if (!validateSurface() || !validateBox()) return false;
        if (c_.periodic()) {
            const Interval natural = c_.range();
            if (t1_ - t0_ > (natural.max - natural.min) * (1.0 + kPeriodSlack)) {
                return fail("the curve's range is wider than its period");
            }
        }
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

    // --- distances -------------------------------------------------------------------------

    double sd(double t) const {
        const auto d = signedDistance(s_, c_.evaluate(t));
        return d ? *d : std::numeric_limits<double>::quiet_NaN();
    }

    /// The parameter in [a, b] where the signed distance changes sign (it has opposite signs at
    /// the two ends), to the rounding of t, and the end that is nearer the surface if it ends
    /// there.
    double crossing(double a, double b, double va) const {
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

    // --- the points ------------------------------------------------------------------------

    struct Raw {
        double t;
        Contact contact;
        bool atEnd;
    };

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
            return std::abs(a - b) <= kNodeMerge * (1.0 + std::abs(a));
        };
        for (const double t : critical) {
            if (same(t, nodes.back()) || same(t, t1_) || t <= nodes.back() || t >= t1_) continue;
            nodes.push_back(t);
        }
        if (t1_ > t0_) nodes.push_back(t1_);

        std::vector<double> value(nodes.size());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            value[i] = sd(nodes[i]);
            if (!std::isfinite(value[i])) {
                addProblem(out_.problem, "a distance is not finite");
                return;
            }
        }
        const auto shallow = [&](std::size_t i) { return std::abs(value[i]) <= tol_.linear; };

        bool allShallow = true;
        double worst = 0.0;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            allShallow = allShallow && shallow(i);
            worst = std::max(worst, std::abs(value[i]));
        }
        if (allShallow && nodes.size() > 1) {
            // The curve stays within the tolerance of the surface all along: it lies on it.
            overlap(worst);
            return;
        }

        std::vector<Raw> found;
        const std::size_t n = nodes.size();
        // The node of smallest |distance| among [from, to), the earliest on a tie.
        const auto nearest = [&](std::size_t from, std::size_t to) {
            std::size_t best = from;
            for (std::size_t i = from + 1; i < to; ++i) {
                if (std::abs(value[i]) < std::abs(value[best])) best = i;
            }
            return best;
        };
        const auto addRun = [&](std::size_t from, std::size_t to) {
            const std::size_t i = nearest(from, to);
            const bool atEnd = i == 0 || i == n - 1;
            found.push_back({nodes[i], atEnd ? Contact::Crossing : Contact::Touching, atEnd});
        };

        std::size_t firstDeep = 0;
        while (firstDeep < n && shallow(firstDeep)) ++firstDeep;
        std::size_t lastDeep = n;
        while (lastDeep > 0 && shallow(lastDeep - 1)) --lastDeep;
        // A closed range's two ends are one point and the curve goes on through it: the shallow
        // run at the end and the one at the start are one run, with one nearest node, and the
        // curve crosses the surface there if the distance has opposite signs either side of the
        // run, and touches it otherwise.
        const bool closedTurn =
            c_.periodic() && t1_ - t0_ >= (c_.range().max - c_.range().min) * (1.0 - kPeriodSlack);
        const bool joinedRun = closedTurn && firstDeep > 0 && firstDeep < n && lastDeep < n;
        if (firstDeep < n) {
            if (firstDeep > 0 && !joinedRun)
                addRun(0, firstDeep);  // the curve starts on the surface
            std::size_t a = firstDeep;
            while (true) {
                std::size_t b = a + 1;
                while (b < n && shallow(b)) ++b;
                if (b >= n) {
                    if (a + 1 < n && !joinedRun) addRun(a + 1, n);  // and ends on it
                    break;
                }
                const bool opposite = (value[a] < 0.0) != (value[b] < 0.0);
                if (opposite) {
                    found.push_back(
                        {crossing(nodes[a], nodes[b], value[a]), Contact::Crossing, false});
                } else if (b > a + 1) {
                    addRun(a + 1, b);  // dips into the tolerance and returns: one touching point
                    found.back().contact = Contact::Touching;
                }
                a = b;
            }
            if (joinedRun) {
                // The nearest node of the joined run, the end of the range first on a tie.
                const std::size_t head = nearest(0, firstDeep);
                const std::size_t tail = nearest(lastDeep, n);
                const std::size_t pick =
                    std::abs(value[tail]) < std::abs(value[head]) ? tail : head;
                const bool sameSide = (value[firstDeep] < 0.0) == (value[lastDeep - 1] < 0.0);
                found.push_back(
                    {nodes[pick], sameSide ? Contact::Touching : Contact::Crossing, false});
                std::stable_sort(found.begin(), found.end(),
                                 [](const Raw& l, const Raw& r) { return l.t < r.t; });
            }
        } else if (n == 1) {
            addRun(0, 1);  // a single parameter, on the surface
        }

        for (const Raw& r : found) addPoint(r);
    }

    void addPoint(const Raw& r) {
        const Vec3 p = c_.evaluate(r.t);
        Vec2 uv;
        if (!placer_.place(p, uv)) return;  // outside the box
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

    // --- an overlap ------------------------------------------------------------------------

    bool inBox(double t) const {
        Vec2 uv;
        return placer_.placeExactly(c_.evaluate(t), uv);
    }

    /// The edge of the box between @p outside and @p inside (a parameter of each), on the inside.
    double edge(double outside, double inside) const {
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

    void overlap(double tolerance) {
        // The stretches of the range inside the box.
        std::vector<std::pair<double, double>> stretches;
        if (!(t1_ > t0_)) return;
        std::vector<char> in(kClipSamples + 1);
        const auto at = [&](int i) { return t0_ + (t1_ - t0_) * i / kClipSamples; };
        for (int i = 0; i <= kClipSamples; ++i) in[i] = inBox(at(i)) ? 1 : 0;
        double begin = 0.0;
        for (int i = 0; i <= kClipSamples; ++i) {
            if (in[i] != 0 && (i == 0 || in[i - 1] == 0)) {
                begin = i == 0 ? t0_ : edge(at(i - 1), at(i));
            }
            if (in[i] != 0 && (i == kClipSamples || in[i + 1] == 0)) {
                const double end = i == kClipSamples ? t1_ : edge(at(i + 1), at(i));
                if (end - begin > kMinStretch * (1.0 + std::abs(begin)))
                    stretches.emplace_back(begin, end);
            }
        }
        for (const auto& st : stretches) splitStretch(st.first, st.second, tolerance);
    }

    /// The parameters of the curve at t, continuous with @p ref: in a periodic direction the
    /// value nearest to it, not reduced into the window.
    bool continuousAt(double t, const Vec2& ref, Vec2& out) const {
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

    /// Which way a continuous parameter has left the box in a periodic direction: -1 below, +1
    /// above, 0 not at all (a direction that does not close is cut by the box test instead).
    int leftU(const Vec2& uv) const {
        if (!placer_.periodicU()) return 0;
        const double r = Placer::rounding(box_.u);
        return uv.x < box_.u.min - r ? -1 : (uv.x > box_.u.max + r ? 1 : 0);
    }
    int leftV(const Vec2& uv) const {
        if (!placer_.periodicV()) return 0;
        const double r = Placer::rounding(box_.v);
        return uv.y < box_.v.min - r ? -1 : (uv.y > box_.v.max + r ? 1 : 0);
    }

    /// Cuts a stretch (inside the box once reduced by the period) where its continuous u or v
    /// passes the box's edge, and where it passes through a pole or an apex: a pcurve is
    /// continuous and must not leave the box, and the reduced point does not tell where it would.
    void splitStretch(double a, double b, double tolerance) {
        Vec2 ref;
        if (!placer_.placeExactly(c_.evaluate(a), ref)) {
            addStretch(a, b, tolerance);
            return;
        }
        std::vector<std::pair<double, double>> pieces;
        double begin = a;
        double prevT = a;
        Vec2 prev = ref;
        for (int i = 1; i <= kClipSamples; ++i) {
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
                        if (!placer_.placeExactly(c_.evaluate(t), prev)) return;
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
                if (!continuousAt(inside, prev, edgeAt)) return;
                if (lu != 0) edgeAt.x -= lu * placer_.periodOfU();
                if (lv != 0) edgeAt.y -= lv * placer_.periodOfV();
                prev = edgeAt;
                prevT = inside;
            }
        }
        pieces.emplace_back(begin, b);
        for (const auto& piece : pieces) {
            if (piece.second - piece.first > kMinStretch * (1.0 + std::abs(piece.first))) {
                addStretch(piece.first, piece.second, tolerance);
            }
        }
    }

    /// The parameter in [a, b] where the surface moves least with u (golden section).
    double leastSpeedU(double a, double b) const {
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

    /// The pcurve lies in the box: at its ends and 64 places between, to the margin of the box's
    /// edges (tol over the surface's speed) and the rounding of a parameter.
    bool pcurveInBox(const Pcurve& pc) const {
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

    void addStretch(double a, double b, double tolerance) {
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
                addProblem(out_.problem,
                           where + ": its pcurve cannot be moved into the box's window");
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
        co.tolerance = std::max(tolerance, std::isfinite(pc.deviation) ? pc.deviation : tolerance);
        co.pcurve = std::move(pc);
        out_.overlaps.push_back(std::move(co));
    }

    const Curve3& c_;
    double t0_, t1_;
    const Surface& s_;
    UvBox box_;
    math::ModelTolerance tol_;
    CurveSurfaceIntersection& out_;
    Placer placer_;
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
        if (!options.closedForms || !typedCurve || s->kind() == SurfaceKind::Nurbs) {
            result.problem = std::string("no closed form for ") + curveName(c.kind()) + " and " +
                             surfaceName(s->kind());
            return result;
        }
        Solver(c, range, *s, box, tol, result).run();
    } catch (const std::exception& e) {
        addProblem(result.problem, std::string("the intersection failed: ") + e.what());
    } catch (...) {
        addProblem(result.problem, "the intersection failed");
    }
    return result;
}

}  // namespace hz::geo::intersect
