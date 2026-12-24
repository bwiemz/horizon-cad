// The critical point of two nearly parallel pieces' separation. See Singular.h.
//
// Over the place x of A, with the unit normal n there, B is at x + h n. With c = n_B . n the
// gradient of h is g_i = -(n_B . e_i) / c, to the second order in h's own size, and that place of B
// moves by T_i = (1 - h S) e_i + g_i n, S being A's shape operator (n_i = -S e_i). The second
// derivatives along n, where n . n_ij = -III_A, the square of S, give at a critical point
//     h_ij = II_B(T_i, T_j) / c - II_A(e_i, e_j) + h III_A(e_i, e_j),
// zero for a surface and its offset. Away from one it is that to the order of g.

#include "Singular.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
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
/// Two branches that cross at an angle under twice this (as its tangent) leave the point nearly as
/// one: what tells them apart beside it is how they bend.
constexpr double kOneWay = 1e-2;
/// What rounding leaves of a separation, in units of the last place of the coordinates.
constexpr double kSeparationRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// Newton's steps, at most; it is quadratic from within the piece.
constexpr int kNewton = 12;
/// Steps along a NURBS surface to below a point, at most, and how near, in tolerances, is there.
constexpr int kLandings = 3;
constexpr double kLanded = 1e-4;
/// A search from across a pole stops within this many times the point's distance from the pole.
constexpr double kPastPole = 2.0;
/// The lines out of the pole one is chosen from.
constexpr int kPoleLines = 8;
/// How far, in tolerances, B's place may stand from A's normal at a critical point.
constexpr double kOnNormal = 1e-2;
/// A critical point is found where Newton's last step is under this part of the tolerance.
constexpr double kSettledAt = 0.25;
/// Within this much of the piece's size from its middle lies all of it.
constexpr double kOfPiece = 0.6;
/// The gradient is clear of zero where it is this many times what the Hessian takes from it.
constexpr double kClearOf = 1.25;
/// A critical point is a point where the separation leaves the tolerance within its piece: its
/// smaller eigenvalue times the piece's size squared is at least this many tolerances.
constexpr double kResolved = 8.0;
/// Of a valley the separation's smaller eigenvalue is under this part of the larger one. Where the
/// two are nearer one size, the smaller pieces of the pair resolve a critical point.
constexpr double kValley = 0.25;
/// Two pieces are one surface to be looked at place by place where the larger eigenvalue times the
/// size squared is under this many tolerances: between the places looked at (kPlaces a side) the
/// separation then moves by a twentieth of it at most.
constexpr double kOneSurface = 3.2;
/// Pieces no larger than this many tolerances say nothing by it: any two that cross at a small
/// angle, as beside an apex, are within the tolerance over all of one.
constexpr double kLeastSurface = 32.0;
constexpr int kPlaces = 4;
/// A touching curve's surfaces part by its curvature's square law this far from it, in the boxes'
/// size, and by more than twice the tolerance (and what they stand apart at the curve) at the
/// distance that gives; farther, they are measured until they are within as much.
constexpr double kFarAside = 0.01;
constexpr double kAsideTolerances = 3.5;
constexpr int kAsideRounds = 60;
/// The cosine under which two normals are not near one direction.
constexpr double kNearNormal = 0.5;
/// A Hessian this small against the curvatures it is the difference of has no directions; those are
/// looked for this far to each side, in the radius of those curvatures.
constexpr double kNoHessian = 1e-7;
constexpr double kBesideChange = 1e-3;
/// The rounding of a unit normal.
constexpr double kNormalRounding = 64.0 * std::numeric_limits<double>::epsilon();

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
    if (beside(foot) < beside(from)) from = foot;
    if (beside(from) <= kLanded * s.tolerance()) return from;
    // From across a pole the search runs into it and stops: it starts again on one of the pole's
    // lines that leaves it towards the point.
    for (const Pole& pole : s.poles()) {
        const Vec3 out = p - pole.point;
        if ((from.d.point - pole.point).length() > kPastPole * out.length()) continue;
        const Interval& across = pole.alongV ? s.box().u : s.box().v;
        const double way = pole.value < 0.5 * (across.min + across.max) ? 1.0 : -1.0;
        Vec2 start;
        double most = 0.0;
        for (int i = 0; i < kPoleLines; ++i) {
            Vec2 uv;
            const double along = way * outward(s, pole, (i + 0.5) / kPoleLines, uv).dot(out);
            if (along > most) {
                most = along;
                start = uv;
            }
        }
        if (!(most > 0.0)) continue;
        const Spot at = s.at(start);
        const double speed = (pole.alongV ? at.d.du : at.d.dv).length();
        (pole.alongV ? start.x : start.y) += way * most / speed;
        const Spot past = s.at(s.foot(p, start));
        if (beside(past) < beside(from)) from = past;
    }
    return from;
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
        out.b = land(*b_, out.b, a.d.point + n * out.h);
    }
    out.off = off;
    const double c = out.b.n.dot(n);
    if (!(std::abs(c) > kNearNormal)) return out;
    out.g = {-out.b.n.dot(out.e[0]) / c, -out.b.n.dot(out.e[1]) / c};
    const double a00 = a_->bend(a, out.e[0], out.e[0]);
    const double a01 = a_->bend(a, out.e[0], out.e[1]);
    const double a11 = a_->bend(a, out.e[1], out.e[1]);
    const Vec3 t0 = out.e[0] - (out.e[0] * a00 + out.e[1] * a01) * out.h + n * out.g.x;
    const Vec3 t1 = out.e[1] - (out.e[0] * a01 + out.e[1] * a11) * out.h + n * out.g.y;
    out.xx = b_->bend(out.b, t0, t0) / c - a00 + out.h * (a00 * a00 + a01 * a01);
    out.xy = b_->bend(out.b, t0, t1) / c - a01 + out.h * a01 * (a00 + a11);
    out.yy = b_->bend(out.b, t1, t1) / c - a11 + out.h * (a01 * a01 + a11 * a11);
    out.bends = sizeOf(a00, a01, a11) +
                sizeOf(b_->bend(out.b, t0, t0), b_->bend(out.b, t0, t1), b_->bend(out.b, t1, t1));
    out.good = std::isfinite(out.h) && std::isfinite(sizeOf(out.xx, out.xy, out.yy));
    return out;
}

bool Contacts::within(double h) const {
    return withinTolerance(h, math::ModelTolerance{a_->tolerance()}, size_);
}

bool Contacts::coincident(const Piece& a, const Piece& b, Critical& out) const {
    bool any = false;
    for (const bool overA : {true, false}) {
        const Piece& piece = overA ? a : b;
        const Piece& other = overA ? b : a;
        const Side& on = overA ? *a_ : *b_;
        const Side& to = overA ? *b_ : *a_;
        for (int i = 0; i <= kPlaces; ++i) {
            for (int j = 0; j <= kPlaces; ++j) {
                const Interval& u = piece.box.u;
                const Interval& v = piece.box.v;
                const Spot s = on.at(
                    {u.min + (u.max - u.min) * i / kPlaces, v.min + (v.max - v.min) * j / kPlaces});
                const Spot t = land(to, other.middle, s.d.point);
                const Vec3 off = t.d.point - s.d.point;
                const double h = off.dot(t.n);
                // What lies past the other's box, or past the end of a surface that ends, has
                // nothing to coincide with.
                Vec2 placed;
                if (!to.placer().placeUv(t.uv, placed)) continue;
                if ((off - t.n * h).length() > kOnNormal * a_->tolerance()) {
                    if (to.surface().kind() == SurfaceKind::Nurbs &&
                        to.placer().besideEdge(s.d.point, t.uv)) {
                        continue;
                    }
                    return false;
                }
                if (!within(h)) return false;
                any = true;
                if (out.shared) continue;
                const auto inner = [](const Vec2& uv, const Interval& ru, const Interval& rv,
                                      const Vec2& margin) {
                    return uv.x > ru.min + margin.x && uv.x < ru.max - margin.x &&
                           uv.y > rv.min + margin.y && uv.y < rv.max - margin.y;
                };
                if (!inner(placed, to.box().u, to.box().v, to.placer().margins(placed)) ||
                    !inner(s.uv, on.box().u, on.box().v, on.placer().margins(s.uv))) {
                    continue;
                }
                out.shared = true;
                (overA ? out.a : out.b) = s;
                (overA ? out.b : out.a) = to.at(placed);
            }
        }
    }
    return any;
}

Critical Contacts::find(const Piece& a, const Piece& b) const {
    Critical out;
    const bool overA = a.size <= b.size;
    const Piece& piece = overA ? a : b;
    const Side& on = overA ? *a_ : *b_;
    const double reach = piece.size * kReach;
    if (!(reach > 0.0)) return out;
    // At a pole either tangent may be nothing.
    const Vec3 ex = piece.middle.d.du.length() > piece.middle.d.dv.length() ? piece.middle.d.du
                                                                            : piece.middle.d.dv;
    // The separation over a place of the smaller piece.
    const auto over = [&](const Spot& s) {
        return overA ? heightAt(s, b.middle, ex) : heightAt(land(*a_, a.middle, s.d.point), s, ex);
    };
    const Height c = over(piece.middle);
    if (!c.good) return out;
    const Eigen at = eigen(c.xx, c.xy, c.yy);
    // Over the piece and as much again round it, the Hessian.
    const auto kept = [](double x, const Interval& r) { return std::clamp(x, r.min, r.max); };
    const Interval ur = on.surface().uRange();
    const Interval vr = on.surface().vRange();
    double most = sizeOf(c.xx, c.xy, c.yy);
    double variation = 0.0;
    const double du = piece.box.u.max - piece.box.u.min;
    const double dv = piece.box.v.max - piece.box.v.min;
    for (const double fu : {-1.0, 0.0, 1.0}) {
        for (const double fv : {-1.0, 0.0, 1.0}) {
            if (fu == 0.0 && fv == 0.0) continue;
            Vec2 uv{piece.middle.uv.x + fu * du, piece.middle.uv.y + fv * dv};
            if (!on.placer().periodicU()) uv.x = kept(uv.x, ur);
            if (!on.placer().periodicV()) uv.y = kept(uv.y, vr);
            const Height s = over(on.at(uv));
            if (!s.good) return out;
            most = std::max(most, sizeOf(s.xx, s.xy, s.yy));
            variation = std::max(variation, sizeOf(s.xx - c.xx, s.xy - c.xy, s.yy - c.yy));
        }
    }
    const double tol = a_->tolerance();
    const double larger = std::max(a.size, b.size);
    if (within(c.h) && larger > kLeastSurface * tol &&
        most * larger * larger <= kOneSurface * tol && coincident(a, b, out)) {
        out.kind = Critical::Kind::Same;
        return out;
    }
    const double far = kOfPiece * piece.size;
    const double slope = c.g.length();
    if (std::abs(c.h) > tol + (slope + most * far) * far) {
        out.kind = Critical::Kind::Apart;
        return out;
    }
    // A slope that rises by no more over the piece than rounding leaves of a height is none.
    if (slope > kClearOf * most * far && slope * far > kSeparationRounding * size_ &&
        c.off <= kOnNormal * tol) {
        out.kind = Critical::Kind::Clear;
        out.turn = most * far / slope;
        return out;
    }
    const double square = piece.size * piece.size;
    const bool valley = !(std::abs(at.least) > kValley * std::abs(at.most));
    const double resolving = valley ? at.least : at.most;
    if (!(variation <= kMostVariation * std::abs(at.least)) ||
        !(std::abs(resolving) * square > kResolved * tol)) {
        if (valley && variation <= kMostVariation * std::abs(at.most) &&
            std::abs(at.most) * square > kResolved * tol) {
            out.kind = Critical::Kind::Valley;
            out.a = c.a;
            out.b = c.b;
            out.out = {c.e[0] * at.x.x + c.e[1] * at.x.y, c.e[0] * at.y.x + c.e[1] * at.y.y};
        }
        return out;
    }
    const auto stepFrom = [](const Height& x) {
        const double det = x.xx * x.yy - x.xy * x.xy;
        return Vec2{-(x.yy * x.g.x - x.xy * x.g.y) / det, -(x.xx * x.g.y - x.xy * x.g.x) / det};
    };
    // A B-spline's pole may be the point. From beside it no step along the parameters leads to it.
    for (const bool onB : {false, true}) {
        const Side& side = onB ? *b_ : *a_;
        const Side& other = onB ? *a_ : *b_;
        if (side.surface().kind() != SurfaceKind::Nurbs) continue;
        for (const Pole& pole : side.poles()) {
            if (!pole.smooth || (pole.point - c.a.d.point).length() > 1.5 * reach) continue;
            Vec2 uv;
            outward(side, pole, 0.5, uv);
            const Spot own = side.at(uv);
            const Spot across = land(other, onB ? c.a : c.b, pole.point);
            const Height x = heightAt(onB ? across : own, onB ? own : across, ex);
            if (x.good && x.off <= kOnNormal * tol && stepFrom(x).length() <= kPoleReach * tol) {
                return classify(x, reach);
            }
        }
    }
    // Newton's method, held near the piece.
    Height x = c;
    double last = std::numeric_limits<double>::infinity();
    double length = 0.0;
    for (int i = 0;; ++i) {
        const Vec2 step = stepFrom(x);
        length = step.length();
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
        x = heightAt(land(*a_, x.a, x.a.d.point + x.e[0] * step.x + x.e[1] * step.y), x.b, ex);
        if (!x.good) return out;
    }
    if (!(x.off <= kOnNormal * tol) || !(length <= kSettledAt * tol)) return out;
    if ((x.a.d.point - c.a.d.point).length() > 1.5 * reach) {
        out.kind = Critical::Kind::None;
        return out;
    }
    return classify(x, reach);
}

double Contacts::neck(double curvature) const {
    const double across = kNeck * a_->tolerance();
    return std::max(0.125 * std::abs(curvature) * across * across,
                    kSeparationRounding * (1.0 + size_));
}

Critical Contacts::classify(const Height& x, double reach) const {
    Critical out;
    const Eigen e = eigen(x.xx, x.xy, x.yy);
    out.a = x.a;
    out.b = x.b;
    out.p = (x.a.d.point + x.b.d.point) * 0.5;
    out.separation = x.h;
    out.least = std::abs(e.least);
    const auto way = [&](const Vec2& v) { return x.e[0] * v.x + x.e[1] * v.y; };
    const bool definite = (e.most > 0.0) == (e.least > 0.0);
    if (definite) {
        if (within(x.h)) {
            out.kind = Critical::Kind::Touching;
            return out;
        }
        if ((x.h > 0.0) == (e.most > 0.0)) {
            out.kind = Critical::Kind::Apart;
            return out;
        }
    } else {
        if (std::abs(x.h) <= neck(e.least)) {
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

bool Contacts::axesAt(const Height& x, const Vec3& along, Axes& out) const {
    // Along is the way nearer the one asked for, whichever eigenvalue is the larger there: two
    // branches that cross may do so where both are of one size.
    const auto axes = [&](const Height& at) {
        const Eigen e = eigen(at.xx, at.xy, at.yy);
        out = {e.most, e.least, at.e[0] * e.x.x + at.e[1] * e.x.y,
               at.e[0] * e.y.x + at.e[1] * e.y.y};
        if (std::abs(out.across.dot(along)) > std::abs(out.along.dot(along))) {
            std::swap(out.most, out.least);
            std::swap(out.across, out.along);
        }
        if (out.along.dot(along) < 0.0) out.along = out.along * -1.0;
    };
    axes(x);
    // Where the surfaces change sides along it there is no Hessian: its vectors are then those a
    // little to each side.
    if (sizeOf(x.xx, x.xy, x.yy) <= kNoHessian * x.bends) {
        Vec3 sum;
        for (const double off : {kBesideChange / x.bends, -kBesideChange / x.bends}) {
            const Height at = heightAt(land(*a_, x.a, x.a.d.point + along * off), x.b, along);
            if (!at.good) return false;
            axes(at);
            sum = sum + out.along;
        }
        if (!(sum.length() > 0.0)) return false;
        out.along = sum / sum.length();
        out.across = out.along.cross(x.a.n);
        const auto bend = [&](const Vec3& s) {
            const double p = s.dot(x.e[0]);
            const double q = s.dot(x.e[1]);
            return x.xx * p * p + 2.0 * x.xy * p * q + x.yy * q * q;
        };
        out.most = bend(out.across);
        out.least = bend(out.along);
    }
    return out.along.dot(along) > kNearNormal;
}

bool Contacts::ridge(const Spot& a, const Spot& b, const Vec3& through, const Vec3& along,
                     Ridge& out) const {
    Height x = heightAt(a, b, along);
    double last = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= kNewton; ++i) {
        if (!x.good) return false;
        Axes e;
        if (!axesAt(x, along, e)) return false;
        const Vec3 gradient = x.e[0] * x.g.x + x.e[1] * x.g.y;
        const double g = gradient.dot(e.across);
        // One of the normals' rounding is nothing to go by, where there is next to no curvature.
        const double s = std::abs(g) <= kNormalRounding ? 0.0 : -g / e.most;
        const double t =
            ((through - x.a.d.point).dot(along) - s * e.across.dot(along)) / e.along.dot(along);
        const double length = std::hypot(s, t);
        if (!std::isfinite(length)) return false;
        const double rounding = kSeparationRounding * (1.0 + size_);
        if (length <= rounding || (length <= kLanded * a_->tolerance() && !(length < 0.5 * last))) {
            if (!(x.off <= kOnNormal * a_->tolerance())) return false;
            out.a = x.a;
            out.b = x.b;
            out.p = (x.a.d.point + x.b.d.point) * 0.5;
            out.across = e.across;
            out.along = e.along;
            out.h = x.h;
            out.slope = gradient.dot(e.along);
            out.most = e.most;
            out.least = e.least;
            return true;
        }
        last = length;
        x = heightAt(land(*a_, x.a, x.a.d.point + e.across * s + e.along * t), x.b, along);
    }
    return false;
}

bool Contacts::ridgeNear(const Spot& a, const Spot& b, Ridge& out) const {
    const Vec3 ex = a.d.du.length() > a.d.dv.length() ? a.d.du : a.d.dv;
    const Height x = heightAt(a, b, ex);
    if (!x.good) return false;
    const Eigen e = eigen(x.xx, x.xy, x.yy);
    return ridge(x.a, x.b, x.a.d.point, x.e[0] * e.y.x + x.e[1] * e.y.y, out);
}

double Contacts::reachAside(const Ridge& r, double most) const {
    const double tol = a_->tolerance();
    double x = 2.0 * std::sqrt(tol / std::abs(r.most));
    if (x <= kFarAside * most) return x;
    // Where the touching changes sides the curvature is nothing, and the separation grows with a
    // higher power of the distance. Straight across it need not grow at all: another curve the
    // surfaces touch along may cross this one there. Between the two it does.
    x = std::min(x, most);
    constexpr double kDiagonal = 0.7071067811865476;
    const std::array<Vec3, 6> ways{r.across,
                                   r.across * -1.0,
                                   (r.across + r.along) * kDiagonal,
                                   (r.across - r.along) * kDiagonal,
                                   (r.across + r.along) * -kDiagonal,
                                   (r.along - r.across) * kDiagonal};
    const auto together = [&](const Vec3& way) {
        const Vec3 to = r.a.d.point + way * x;
        const Height at = heightAt(land(*a_, r.a, to), r.b, r.along);
        return at.good && std::abs(at.h) <= kAsideTolerances * tol;
    };
    // The way they part most is likely the same a little nearer: it is looked at first, and where
    // they have parted there the others are not looked at.
    std::size_t first = 0;
    for (int i = 0; i < kAsideRounds; ++i) {
        std::size_t looked = 0;
        while (looked < ways.size() && together(ways[(first + looked) % ways.size()])) ++looked;
        if (looked == ways.size()) break;
        first = (first + looked) % ways.size();
        x *= 0.7;
    }
    return x;
}

Critical Contacts::onSpine(const Ridge& r, double reach) const {
    Critical none;
    Ridge at = r;
    for (int i = 0; i < kNewton; ++i) {
        const double step = -at.slope / at.least;
        if (!std::isfinite(step)) return none;
        const Vec3 to = at.a.d.point + at.along * step;
        if ((to - r.a.d.point).length() > reach) return none;
        const bool there = std::abs(step) <= kLanded * a_->tolerance();
        if (!ridge(at.a, at.b, to, at.along, at)) return none;
        if (there) return classify(heightAt(at.a, at.b, at.along), reach);
    }
    return none;
}

bool Contacts::together(const Ridge& r) const {
    return std::abs(r.h) <= neck(r.most) &&
           std::abs(r.least) < kOneWay * kOneWay * std::abs(r.most);
}

Critical Contacts::crossingAt(const Ridge& r) const {
    Critical out;
    out.kind = Critical::Kind::Crossing;
    out.a = r.a;
    out.b = r.b;
    out.p = r.p;
    out.separation = r.h;
    out.least = std::abs(r.least);
    out.out = {r.along, r.along * -1.0, r.along, r.along * -1.0};
    out.at = {0.0, 0.0, 0.0, 0.0};
    out.ends = true;
    out.together = true;
    return out;
}

double Contacts::bendAcross(const Spot& a, const Spot& b, const Vec3& along) const {
    const Height x = heightAt(a, b, along);
    return x.good ? x.yy : std::numeric_limits<double>::quiet_NaN();
}

Critical Contacts::changingSides(const Spot& a, const Spot& b, const Vec3& along,
                                 double step) const {
    Critical out;
    const Height x = heightAt(a, b, along);
    if (!x.good) return out;
    // Along the touching (s) the separation and its gradient are nothing, and so is its curvature
    // across it (t) at the place: about that it is
    //     h = m s t^2 / 2 + c t^3 / 6,
    // m and c the curvature's rates along and across. That is nothing where s = -c t / (3 m).
    const auto bendAt = [&](const Vec3& way, double off) {
        return bendAcross(land(*a_, a, a.d.point + way * off), x.b, along);
    };
    const auto rate = [&](const Vec3& way) {
        return (bendAt(way, step) - bendAt(way, -step)) / (2.0 * step);
    };
    // One that comes to nothing and back changes no sides: two rings that touch along two circles
    // have it where the circles cross.
    if (!(bendAt(x.e[0], step) * bendAt(x.e[0], -step) < 0.0)) return out;
    const Vec3 way = x.e[0] * -rate(x.e[1]) + x.e[1] * (3.0 * rate(x.e[0]));
    const double length = way.length();
    if (!(length > 0.0) || !std::isfinite(length)) return out;
    out.kind = Critical::Kind::Crossing;
    out.a = x.a;
    out.b = x.b;
    out.p = (x.a.d.point + x.b.d.point) * 0.5;
    out.separation = x.h;
    out.out = {way / length, way / -length};
    out.at = {0.0, 0.0};
    return out;
}

}  // namespace hz::geo::intersect::detail
