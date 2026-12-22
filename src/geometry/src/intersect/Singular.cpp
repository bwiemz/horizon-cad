// The critical point of two nearly parallel pieces' separation. See Singular.h.
//
// At a place p of A with the unit normal n, B is the graph z(x) over A's tangent plane there. With
// c = n_B . n, z's gradient is g_i = -(n_B . e_i) / c, its tangents are T_i = e_i + g_i n, and
// n_B . S_ij = z_ij c gives z_ij = II_B(T_i, T_j) / c. A's own graph has no gradient there and the
// Hessian II_A(e_i, e_j).

#include "Singular.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "Clip.h"
#include "horizon/math/ModelTolerance.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// The Hessian varies over a piece by no more than this part of its smaller eigenvalue where the
/// piece's critical point is the only one near it (a gradient whose Jacobian stays within a ball
/// that holds no singular matrix is one to one).
constexpr double kMostVariation = 0.5;
/// How far past its piece the critical point is looked for, in the piece's size: neighbouring
/// pieces that share it on their border all find it.
constexpr double kReach = 1.0;
/// The branches around a critical point are looked for this far from it, in the piece's size: what
/// is farther passes the piece by, the separation's varying Hessian allowed for.
constexpr double kBranchReach = 2.5;
/// Two branches whose neck is narrower than this part of the tolerance cross.
constexpr double kNeck = 0.5;
/// What rounding leaves of a separation, in units of the last place of the coordinates.
constexpr double kSeparationRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// Newton's steps, at most; it is quadratic from within the piece.
constexpr int kNewton = 12;
/// Steps along a NURBS surface to below a point, at most, and how near, in tolerances, is there.
constexpr int kLandings = 3;
constexpr double kLanded = 1e-4;
/// How far, in tolerances, B's place may stand from A's normal at a critical point.
constexpr double kOnNormal = 1e-2;
/// The cosine under which two normals are not near one direction.
constexpr double kNearNormal = 0.5;

struct Eigen {
    double most = 0.0;   ///< the eigenvalue of the larger size
    double least = 0.0;  ///< the other
    Vec2 x, y;           ///< their unit eigenvectors
};

/// Of the symmetric [xx xy; xy yy].
Eigen eigen(double xx, double xy, double yy) {
    const double mean = 0.5 * (xx + yy);
    const double half = 0.5 * (xx - yy);
    const double r = std::hypot(half, xy);
    Eigen e;
    e.most = mean >= 0.0 ? mean + r : mean - r;
    e.least = mean >= 0.0 ? mean - r : mean + r;
    // The eigenvector of mean + r is at half the angle of (half, xy).
    const double angle = r > 0.0 ? 0.5 * std::atan2(xy, half) : 0.0;
    const Vec2 up{std::cos(angle), std::sin(angle)};
    const Vec2 down{-up.y, up.x};
    e.x = mean >= 0.0 ? up : down;
    e.y = mean >= 0.0 ? down : up;
    return e;
}

double sizeOf(double xx, double xy, double yy) {
    return std::sqrt(xx * xx + 2.0 * xy * xy + yy * yy);
}

}  // namespace

Spot Contacts::land(const Side& s, Spot from, const Vec3& p) {
    if (s.surface().kind() != SurfaceKind::Nurbs) return s.at(s.follow(from, p));
    // On a NURBS each step's error is of the second order in its length. Round a pole, where the
    // parameters turn faster than the surface does, they do not come to it.
    const auto beside = [&](const Spot& at) {
        const Vec3 off = p - at.d.point;
        return (off - at.n * off.dot(at.n)).length();
    };
    for (int i = 0; i < kLandings; ++i) {
        from = s.at(s.follow(from, p));
        if (beside(from) <= kLanded * s.tolerance()) return from;
    }
    const Spot foot = s.at(s.foot(p, from.uv));
    return beside(foot) < beside(from) ? foot : from;
}

Contacts::Height Contacts::heightAt(const Spot& a, const Spot& near, const Vec3& ex) const {
    Height out;
    out.a = a;
    out.b = near;
    const Vec3& n = a.n;
    const Vec3 e = ex - n * ex.dot(n);
    if (!(n.lengthSquared() > 0.0) || !(e.length() > 0.0)) return out;
    out.e[0] = e / e.length();
    out.e[1] = n.cross(out.e[0]);
    // The place of B on A's normal: the foot of the point at its height, again.
    double off = std::numeric_limits<double>::infinity();
    for (int i = 0; i < kNewton; ++i) {
        out.h = (out.b.d.point - a.d.point).dot(n);
        const double now = (out.b.d.point - a.d.point - n * out.h).length();
        const bool nearer = now < 0.7 * off;
        off = std::min(off, now);
        if (now <= kSeparationRounding * size_ || !nearer) break;
        out.b = land(b_, out.b, a.d.point + n * out.h);
    }
    out.off = off;
    const double c = out.b.n.dot(n);
    if (!(std::abs(c) > kNearNormal)) return out;
    out.g = {-out.b.n.dot(out.e[0]) / c, -out.b.n.dot(out.e[1]) / c};
    const Vec3 t0 = out.e[0] + n * out.g.x;
    const Vec3 t1 = out.e[1] + n * out.g.y;
    out.xx = b_.bend(out.b, t0, t0) / c - a_.bend(a, out.e[0], out.e[0]);
    out.xy = b_.bend(out.b, t0, t1) / c - a_.bend(a, out.e[0], out.e[1]);
    out.yy = b_.bend(out.b, t1, t1) / c - a_.bend(a, out.e[1], out.e[1]);
    out.good = std::isfinite(out.h) && std::isfinite(sizeOf(out.xx, out.xy, out.yy));
    return out;
}

Critical Contacts::find(const Piece& a, const Piece& b) const {
    Critical out;
    const bool overA = a.size <= b.size;
    const Piece& piece = overA ? a : b;
    const Side& on = overA ? a_ : b_;
    const double reach = piece.size * kReach;
    if (!(reach > 0.0)) return out;
    // At a pole either tangent may be nothing.
    const Vec3 ex = piece.middle.d.du.length() > piece.middle.d.dv.length() ? piece.middle.d.du
                                                                            : piece.middle.d.dv;
    // The separation over a place of the smaller piece.
    const auto over = [&](const Spot& s) {
        return overA ? heightAt(s, b.middle, ex) : heightAt(land(a_, a.middle, s.d.point), s, ex);
    };
    const Height c = over(piece.middle);
    if (!c.good) return out;
    const Eigen at = eigen(c.xx, c.xy, c.yy);
    const double allowed = kMostVariation * std::abs(at.least);
    // Over the piece and as much again round it, the Hessian.
    const auto within = [](double x, const Interval& r) { return std::clamp(x, r.min, r.max); };
    const Interval ur = on.surface().uRange();
    const Interval vr = on.surface().vRange();
    const double du = piece.box.u.max - piece.box.u.min;
    const double dv = piece.box.v.max - piece.box.v.min;
    for (const double fu : {-1.0, 0.0, 1.0}) {
        for (const double fv : {-1.0, 0.0, 1.0}) {
            if (fu == 0.0 && fv == 0.0) continue;
            Vec2 uv{piece.middle.uv.x + fu * du, piece.middle.uv.y + fv * dv};
            if (!on.placer().periodicU()) uv.x = within(uv.x, ur);
            if (!on.placer().periodicV()) uv.y = within(uv.y, vr);
            const Height s = over(on.at(uv));
            if (!s.good || !(sizeOf(s.xx - c.xx, s.xy - c.xy, s.yy - c.yy) <= allowed)) return out;
        }
    }
    // Newton's method, held near the piece.
    Height x = c;
    double last = std::numeric_limits<double>::infinity();
    for (int i = 0;; ++i) {
        const double det = x.xx * x.yy - x.xy * x.xy;
        const Vec2 step{-(x.yy * x.g.x - x.xy * x.g.y) / det, -(x.xx * x.g.y - x.xy * x.g.x) / det};
        const double length = step.length();
        if (!std::isfinite(length)) return out;
        // The gradient grows by at least half the smaller eigenvalue a unit: too much of it is
        // farther than the reach.
        if ((x.a.d.point - c.a.d.point).length() + length > 4.0 * reach) {
            out.kind = Critical::Kind::None;
            return out;
        }
        if (length <= kSeparationRounding * size_ || (i > 3 && !(length < 0.5 * last))) break;
        if (i == kNewton) return out;
        last = length;
        x = heightAt(land(a_, x.a, x.a.d.point + x.e[0] * step.x + x.e[1] * step.y), x.b, ex);
        if (!x.good) return out;
    }
    if (!(x.off <= kOnNormal * a_.tolerance())) return out;
    if ((x.a.d.point - c.a.d.point).length() > 1.5 * reach) {
        out.kind = Critical::Kind::None;
        return out;
    }
    const Eigen e = eigen(x.xx, x.xy, x.yy);
    out.a = x.a;
    out.b = x.b;
    out.p = (x.a.d.point + x.b.d.point) * 0.5;
    out.separation = x.h;
    out.least = std::abs(e.least);
    const auto way = [&](const Vec2& v) { return x.e[0] * v.x + x.e[1] * v.y; };
    const double tol = a_.tolerance();
    const bool definite = (e.most > 0.0) == (e.least > 0.0);
    if (definite) {
        if (withinTolerance(x.h, math::ModelTolerance{tol}, size_)) {
            out.kind = Critical::Kind::Touching;
            return out;
        }
        if ((x.h > 0.0) == (e.most > 0.0)) {
            out.kind = Critical::Kind::Apart;
            return out;
        }
    } else {
        const double narrow = 0.125 * std::abs(e.least) * kNeck * kNeck * tol * tol;
        if (std::abs(x.h) <= std::max(narrow, kSeparationRounding * (1.0 + size_))) {
            // most cos^2 + least sin^2 = 0 along the branches.
            out.kind = Critical::Kind::Crossing;
            const double angle = std::atan(std::sqrt(-e.most / e.least));
            for (const double s : {1.0, -1.0}) {
                const Vec3 d = way(e.x) * std::cos(angle) + way(e.y) * (s * std::sin(angle));
                out.out.push_back(d);
                out.out.push_back(d * -1.0);
                out.at.insert(out.at.end(), 2, 0.0);
            }
            return out;
        }
    }
    out.kind = Critical::Kind::Beside;
    for (const bool first : {true, false}) {
        const double k = first ? e.most : e.least;
        if ((k > 0.0) == (x.h > 0.0)) continue;
        const double r = std::sqrt(2.0 * std::abs(x.h / k));
        if (r > kBranchReach * reach) continue;
        for (const double s : {1.0, -1.0}) {
            out.out.push_back(way(first ? e.x : e.y) * s);
            out.at.push_back(r);
        }
    }
    return out;
}

}  // namespace hz::geo::intersect::detail
