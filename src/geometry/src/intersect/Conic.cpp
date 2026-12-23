// The section of a cylinder or a cone by a plane (exact kernel, stage 4). See Conic.h.
//
// In coordinates about the axis (e towards which the plane's normal N = across e + along z leans),
// the section is symmetric in the plane of e and z, and its vertices are where that plane's trace
// of the cutting plane meets the two generators x = +-(radius + slope z) there:
//
//     offset + x across + z along = 0,   z = -(offset +- radius across) / (along +- slope across).
//
// The two denominators are the plane's leanings from the two generators, and their product is
// 1 - e^2, e the conic's eccentricity (the plane's angle to the axis over the generator's): how
// near the conic is to a parabola is known without cancellation, from how near the plane is to
// being parallel to a generator.
//
// An open conic is taken from its vertex, not its centre, which is far off for a slim hyperbola
// and at infinity for a parabola: y^2 = 2 p x - k x^2, k = 1 - e^2, y its parameter, so
//
//     g = sqrt(p^2 - k y^2),   x = y^2 / (p + g),
//
// exact to the rounding of x and y on every arm however long (g has no cancellation where k <= 0,
// and none that matters on the near half of a long ellipse). With q = x / y = y / (p + g) it is
//
//     x = 2 p q^2 / W,   y = 2 p q / W,   W = 1 + k q^2 = 2 p / (p + g),
//
// quadratics over a quadratic in q, so over [q0, q1] its control points are their blossoms:
// (2 p q0 q1, p (q0 + q1)) / W01, W01 = 1 + k q0 q1, between the two ends, with the middle weight
// W01 / sqrt(W0 W1) when the end weights are 1.

#include "Conic.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/NurbsCurve.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec3;

/// The most one arc turns, as a circular or hyperbolic angle: its middle weight then lies between
/// cos and cosh of half of it (0.70 and 1.38), so its parameter runs at an even pace.
constexpr double kMostTurn = 1.6;
/// The most arcs a piece is built of: a hyperbola's arm 1e12 times as long as its vertex is wide
/// turns by about 28.
constexpr int kMaxArcs = 64;

/// Newton steps that settle a root of a carrier's meeting with a plane from a quadratic's.
constexpr int kSettleSteps = 4;
/// A quadratic's discriminant this far below zero (relative to its terms) is zero with rounding.
constexpr double kDoubleRoot = 1e-13;
/// A place farther than this from the plane (relative to the sizes in the equation) is no root.
constexpr double kOffPlane = 1e-12;

/// The real roots of a t^2 + 2 b t + c = 0, without cancellation; a double root once.
std::vector<double> quadratic(double a, double b, double c) {
    std::vector<double> out;
    if (a == 0.0) {
        if (b != 0.0) out.push_back(-c / (2.0 * b));
        return out;
    }
    double disc = b * b - a * c;
    if (disc < 0.0) {
        if (disc < -kDoubleRoot * (b * b + std::abs(a * c))) return out;
        disc = 0.0;
    }
    const double t = -(b + (b >= 0.0 ? std::sqrt(disc) : -std::sqrt(disc)));
    if (std::isfinite(t / a)) out.push_back(t / a);
    if (t != 0.0 && disc > 0.0) out.push_back(c / t);
    return out;
}

class ConicCarrier final : public Carrier {
public:
    ConicCarrier(const Vec3& vertex, const Vec3& inward, const Vec3& y, double p, double shape)
        : o_(vertex), x_(inward), y_(y), p_(p), k_(shape) {
        reach_ = shape > 0.0 ? p / std::sqrt(shape) : std::numeric_limits<double>::infinity();
    }

    Vec3 evaluate(double s) const override { return o_ + x_ * depth(s) + y_ * s; }

    Vec3 direction(double s) const override {
        // dx/dy = y / g.
        const double g = root(s);
        return g > 0.0 ? x_ * (s / g) + y_ : x_;
    }

    void meetPlane(const Vec3& o, const Vec3& n, std::vector<double>& out) const override {
        // f(y) = c + a x(y) + b y = 0. Its roots come from two quadratics, each exact where the
        // other loses its digits, and each root is then settled on f itself by Newton's method (one
        // found twice is one cut).
        const double a = x_.dot(n);
        const double b = y_.dot(n);
        const double c = (o_ - o).dot(n);
        const double size = std::max(o_.length(), o.length()) * n.length();
        // x(y) bows one way all along, so f turns at one place at most. Where it is zero there to
        // rounding, the plane touches the conic: that is one root, and f has no slope to settle it
        // by. Where it turns short of zero, there is none.
        const double turns = a * a + k_ * b * b;
        if (a != 0.0 && turns > 0.0) {
            const double y = -std::copysign(p_ / std::sqrt(turns), a) * b;
            const double least = c + a * depth(y) + b * y;
            if (std::abs(least) <= kTouchRounding * (size + std::abs(b * y))) {
                out.push_back(y);
                return;
            }
            if (least * a > 0.0) return;
        }
        const auto settle = [&](double y) {
            for (int i = 0; i < kSettleSteps; ++i) {
                if (!(std::abs(y) < reach_) || !std::isfinite(y)) return;
                const double g = root(y);
                const double slope = b + (g > 0.0 ? a * y / g : 0.0);
                if (slope == 0.0) break;
                y -= (c + a * depth(y) + b * y) / slope;
            }
            if (!(std::abs(y) < reach_) || !std::isfinite(y)) return;
            const double terms = std::abs(c) + std::abs(a * depth(y)) + std::abs(b * y);
            if (std::abs(c + a * depth(y) + b * y) <= kOffPlane * (size + terms)) out.push_back(y);
        };
        // In q = x / y: 2 p a q^2 + 2 p b q + c (1 + k q^2) = 0. Good near the vertex and for a
        // conic near a parabola; far along an arm q crowds against 1 / sqrt(-k).
        for (const double q : quadratic(2.0 * p_ * a + c * k_, p_ * b, c)) {
            const double w = 1.0 + k_ * q * q;
            if (w > 0.0) settle(2.0 * p_ * q / w);
        }
        // In E = exp of the hyperbolic angle: (A + B) E^2 + 2 (c - A) E + (A - B) = 0 with
        // A = a p / -k and B = b p / sqrt(-k). Good on the arms; near a parabola A is huge.
        if (k_ < 0.0) {
            const double half = p_ / std::sqrt(-k_);
            const double ha = a * (p_ / -k_);
            const double hb = b * half;
            for (const double e : quadratic(ha + hb, c - ha, ha - hb)) {
                if (e > 0.0) settle(0.5 * half * (e - 1.0 / e));
            }
        }
    }

    double nearest(const Vec3& /*p*/) const override {
        return 0.0;  // only an apex is asked for, and the vertex is the nearest point to it
    }

    double period() const override { return 0.0; }

    Built build(double s0, double s1, bool reversed) const override {
        const double from = angle(s0);
        const double to = angle(s1);
        const int arcs =
            std::clamp(static_cast<int>(std::ceil((to - from) / kMostTurn - 1e-9)), 1, kMaxArcs);
        std::vector<Vec3> points{evaluate(s0)};
        std::vector<double> weights{1.0};
        std::vector<double> knots(3, 0.0);
        double y0 = s0;
        for (int i = 1; i <= arcs; ++i) {
            const double y1 = i == arcs ? s1 : atAngle(from + (to - from) * i / arcs);
            const double w0 = weight(y0);
            const double w1 = weight(y1);
            const double q0 = slopeAt(y0);
            const double q1 = slopeAt(y1);
            const double w01 = q0 * q1 > 0.0 ? w0 + k_ * q0 * step(y0, y1) : 1.0 + k_ * q0 * q1;
            const Vec3 end = evaluate(y1);
            const double chord = (end - points.back()).length();
            points.push_back(o_ + x_ * (2.0 * p_ * q0 * q1 / w01) + y_ * (p_ * (q0 + q1) / w01));
            weights.push_back(w01 / std::sqrt(w0 * w1));
            points.push_back(end);
            weights.push_back(1.0);
            const double knot = knots.back() + std::max(chord, 1e-12 * (1.0 + knots.back()));
            knots.push_back(knot);
            knots.push_back(knot);
            y0 = y1;
        }
        knots.push_back(knots.back());
        const double t1 = knots.back();
        if (reversed) {
            std::reverse(points.begin(), points.end());
            std::reverse(weights.begin(), weights.end());
            std::reverse(knots.begin(), knots.end());
            for (double& k : knots) k = t1 - k;
        }
        return {std::make_shared<NurbsCurve>(std::move(points), std::move(weights),
                                             std::move(knots), 2),
                0.0, t1};
    }

private:
    /// g at the parameter @p y.
    double root(double y) const { return std::sqrt(std::max(0.0, p_ * p_ - k_ * y * y)); }
    /// x at the parameter @p y.
    double depth(double y) const { return y == 0.0 ? 0.0 : y * y / (p_ + root(y)); }
    /// q = x / y.
    double slopeAt(double y) const { return y / (p_ + root(y)); }
    /// W = 1 + k q^2.
    double weight(double y) const { return 2.0 * p_ / (p_ + root(y)); }
    /// q(y1) - q(y0) for y0 and y1 of one sign, without cancellation: y1 g0 - y0 g1 =
    /// p^2 (y1^2 - y0^2) / (y1 g0 + y0 g1).
    double step(double y0, double y1) const {
        const double g0 = root(y0);
        const double g1 = root(y1);
        const double d = y1 - y0;
        return (p_ * d + p_ * p_ * d * (y1 + y0) / (y1 * g0 + y0 * g1)) / ((p_ + g0) * (p_ + g1));
    }
    /// The circular or hyperbolic angle at @p y (0 at the vertex); a parabola's is as even as y.
    double angle(double y) const {
        if (k_ < 0.0) return std::asinh(y * std::sqrt(-k_) / p_);
        if (k_ > 0.0) return std::asin(std::clamp(y / reach_, -1.0, 1.0));
        return 0.0;
    }
    double atAngle(double a) const {
        return k_ < 0.0 ? std::sinh(a) * p_ / std::sqrt(-k_) : std::sin(a) * reach_;
    }

    Vec3 o_, x_, y_;
    double p_, k_;
    double reach_;
};

}  // namespace

ConicSection ConicSection::of(const Vec3& origin, const Vec3& axis, double radius, double slope,
                              const Vec3& planePoint, const Vec3& planeNormal) {
    ConicSection s;
    s.origin = origin;
    s.axis = axis;
    s.radius = radius;
    s.slope = slope;
    s.planePoint = planePoint;
    s.planeNormal = planeNormal;
    s.along = planeNormal.dot(axis);
    Vec3 lean = planeNormal - axis * s.along;
    s.across = lean.length();
    if (!(s.across > 1e-15)) {
        s.across = 0.0;
        const double ax = std::abs(axis.x);
        const double ay = std::abs(axis.y);
        const double az = std::abs(axis.z);
        lean = ax <= ay && ax <= az ? Vec3{1.0, 0.0, 0.0}
                                    : (ay <= az ? Vec3{0.0, 1.0, 0.0} : Vec3{0.0, 0.0, 1.0});
        lean = lean - axis * lean.dot(axis);
    }
    s.e = lean / lean.length();
    s.e = s.e - axis * s.e.dot(axis);
    s.e = s.e / s.e.length();
    s.y = axis.cross(s.e);
    s.offset = (origin - planePoint).dot(planeNormal);
    return s;
}

std::shared_ptr<const Carrier> conicCarrier(const Vec3& vertex, const Vec3& inward, const Vec3& y,
                                            double p, double shape) {
    return std::make_shared<ConicCarrier>(vertex, inward, y, p, shape);
}

}  // namespace hz::geo::intersect::detail
