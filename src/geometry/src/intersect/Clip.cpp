// Cutting a closed form's curves to both faces' boxes, and making branches of the pieces (exact
// kernel, stage 4). See Clip.h.

#include "Clip.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "CurveSurface.h"
#include "Fit.h"
#include "Roots.h"
#include "TouchingRule.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec2.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
/// Units in the last place of the coordinates a separation is computed from that it may carry.
constexpr double kSeparationUlps = 64.0 * std::numeric_limits<double>::epsilon();
/// A direction whose component along a plane's normal is below this runs in the plane: rounding.
constexpr double kInPlane = 1e-15;
/// A trigonometric equation whose amplitude is below this fraction of its terms is all rounding.
constexpr double kNoAmplitude = 1e-14;
/// Two cuts this close (relative to 1 + |s|) are one.
constexpr double kSameCut = 1e-12;
/// So are two whose places are no farther apart than this in the tolerance, or than rounding, of
/// those no farther apart than the other along the curve.
constexpr double kSameCutPlace = 1e-2;
constexpr double kNearCut = 1e-3;
/// A stretch whose middle and end are no farther apart than this many tolerances is a corner's.
constexpr double kShort = 2.0;
constexpr int kHalvings = 60;
/// Two meetings with an edge's plane this near along a circle: it nearly touches the plane.
constexpr double kNearlyTouching = 1e-2;
/// How far from a cut (as a fraction of the interval beside it) the parameters on either side of
/// it are compared for a jump: near enough that they have not moved far of themselves, and, where
/// that would be under kClearOfPole tolerances (a pole passed by less than one turns u half round
/// within about that), at a quarter of the interval.
constexpr double kBeside = 1e-2;
constexpr double kBesideWide = 0.25;
constexpr double kClearOfPole = 100.0;
/// A jump of more than this fraction of a period between the two sides of a cut is a seam's (a
/// whole period) or a pole's (half of one).
constexpr double kJump = 0.25;
/// Where in a piece its direction is compared with n_A x n_B: where the two normals part most.
constexpr std::array<double, 7> kDirectionSamples = {0.5, 0.25, 0.75, 0.125, 0.875, 0.05, 0.95};

double largest(const Vec3& v) {
    return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}

// --- the carriers ----------------------------------------------------------------------------

class LineCarrier final : public Carrier {
public:
    LineCarrier(const Vec3& o, const Vec3& d) : o_(o), d_(d) {}
    Vec3 evaluate(double s) const override { return o_ + d_ * s; }
    Vec3 direction(double /*s*/) const override { return d_; }
    void meetPlane(const Vec3& o, const Vec3& n, std::vector<double>& out) const override {
        const double along = d_.dot(n);
        if (std::abs(along) <= kInPlane * n.length()) return;
        const double s = (o - o_).dot(n) / along;
        if (std::isfinite(s)) out.push_back(s);
    }
    double nearest(const Vec3& p) const override { return (p - o_).dot(d_); }
    double period() const override { return 0.0; }
    Built build(double s0, double s1, bool reversed) const override {
        if (reversed) return {std::make_shared<LineCurve>(o_, d_ * -1.0), -s1, -s0};
        return {std::make_shared<LineCurve>(o_, d_), s0, s1};
    }

private:
    Vec3 o_, d_;
};

/// A circle or an ellipse: c + a cos s x + b sin s y.
class EllipseCarrier final : public Carrier {
public:
    EllipseCarrier(const Vec3& c, const Vec3& x, const Vec3& y, double a, double b, bool circle,
                   double half = kPi)
        : c_(c), x_(x), y_(y), a_(a), b_(b), circle_(circle), half_(half) {}
    bool has(double s) const override { return std::abs(std::remainder(s, kTwoPi)) <= half_; }
    Vec3 evaluate(double s) const override {
        return c_ + x_ * (a_ * std::cos(s)) + y_ * (b_ * std::sin(s));
    }
    Vec3 direction(double s) const override {
        return x_ * (-a_ * std::sin(s)) + y_ * (b_ * std::cos(s));
    }
    void meetPlane(const Vec3& o, const Vec3& n, std::vector<double>& out) const override {
        trigonometricRoots(a_ * x_.dot(n), b_ * y_.dot(n), (c_ - o).dot(n),
                           n.length() * (std::max(a_, b_) + largest(c_) + largest(o)), out);
    }
    double nearest(const Vec3& p) const override {
        if (circle_) {
            const Vec3 d = p - c_;
            const double s = std::atan2(d.dot(y_), d.dot(x_));
            return s < 0.0 ? s + kTwoPi : s;
        }
        const Built whole = build(0.0, kTwoPi, false);
        return whole.curve->closestParameter(p);
    }
    double period() const override { return kTwoPi; }
    Built build(double s0, double s1, bool reversed) const override {
        Frame f;
        f.origin = c_;
        f.x = x_;
        f.y = reversed ? y_ * -1.0 : y_;
        f.z = f.x.cross(f.y);
        double t0 = reversed ? -s1 : s0;
        double t1 = reversed ? -s0 : s1;
        const double turns = kTwoPi * std::floor(t0 / kTwoPi);  // t0 in the curve's own range
        t0 -= turns;
        t1 -= turns;
        if (circle_) return {std::make_shared<CircleCurve>(f, a_), t0, t1};
        return {std::make_shared<EllipseCurve>(f, a_, b_), t0, t1};
    }

private:
    Vec3 c_, x_, y_;
    double a_, b_;
    bool circle_;
    double half_;
};

// --- a surface's poles -------------------------------------------------------------------------

/// The points where a typed surface's u means nothing: a sphere's poles, a cone's apex, and where a
/// torus's tube comes to its axis.
void poles(const Surface& s, std::vector<Vec3>& out) {
    if (s.kind() == SurfaceKind::Sphere) {
        const auto& c = static_cast<const Sphere&>(s);
        out.push_back(c.frame().origin + c.frame().z * c.radius());
        out.push_back(c.frame().origin - c.frame().z * c.radius());
    } else if (s.kind() == SurfaceKind::Cone) {
        const auto& c = static_cast<const Cone&>(s);
        const double t = std::tan(c.halfAngle());
        if (t != 0.0) out.push_back(c.frame().origin - c.frame().z * (c.radius() / t));
    } else if (s.kind() == SurfaceKind::Torus) {
        const auto& c = static_cast<const Torus&>(s);
        if (!c.reachesAxis()) return;
        const Vec3 up = c.frame().z * (c.minorRadius() * std::sin(c.poleAngle()));
        out.push_back(c.frame().origin + up);
        out.push_back(c.frame().origin - up);
    }
}

// --- cutting -----------------------------------------------------------------------------------

struct Cut {
    double s = 0.0;
    double from = 0.0, to = 0.0;  ///< the first and the last of the places taken for this one
    int meeting = -1;             ///< the singular point here, in the result's points
    bool pole = false;            ///< a pole or an apex is here
    unsigned seams = 0;           ///< the edges here that are seams, by their bits
};

struct Piece {
    double s0 = 0.0, s1 = 0.0;
    int startPoint = -1, endPoint = -1;
    bool closed = false;
};

class Finisher {
public:
    Finisher(const Operands& ops, SurfaceIntersection& out)
        : ops_(ops),
          out_(out),
          onA_(*ops.a, ops.boxA, ops.tol.linear),
          onB_(*ops.b, ops.boxB, ops.tol.linear) {
        edgePlanes(*ops.a, ops.boxA, edges_);
        edgePlanes(*ops.b, ops.boxB, edges_);
        poles(*ops.a, poles_);
        poles(*ops.b, poles_);
    }

    void run(const ClosedForm& found) {
        for (const Vec3& m : found.meetings) {
            const int index = addPoint(m, Contact::Crossing);
            if (index >= 0) meetings_.push_back({m, index});
        }
        for (const ClosedForm::Point& p : found.points) addPoint(p.point, p.contact);
        for (const ClosedForm::Curve& c : found.curves) {
            for (const Piece& piece : cut(*c.carrier)) finish(*c.carrier, piece, c.contact);
        }
    }

private:
    struct Meeting {
        Vec3 point;
        int index = -1;
    };

    bool inside(const Vec3& p) const {
        Vec2 uv;
        return onA_.place(p, uv) && onB_.place(p, uv);
    }

    /// The point placed in both boxes and added: its index, or -1 outside them.
    int addPoint(const Vec3& p, Contact contact) {
        SurfacePoint sp;
        sp.point = p;
        if (!onA_.place(p, sp.onA) || !onB_.place(p, sp.onB)) return -1;
        sp.contact = contact;
        sp.tolerance = std::max((p - ops_.a->evaluate(sp.onA.x, sp.onA.y)).length(),
                                (p - ops_.b->evaluate(sp.onB.x, sp.onB.y)).length());
        if (!withinTolerance(sp.tolerance, ops_.tol, largest(p))) {
            addProblem(out_.problem,
                       "a point stands " + std::to_string(sp.tolerance) + " from a surface");
        }
        out_.points.push_back(sp);
        return static_cast<int>(out_.points.size()) - 1;
    }

    /// Where the curve passes the edge @p e in v itself, for the places @p at it meets the edge's
    /// plane in. Where it all but touches that plane the parameter tells what the plane cannot: a
    /// torus's circle goes on through the edge at the top of the tube, and turns back in the plane.
    void onEdge(const Carrier& c, const EdgePlane& e, std::vector<double>& at) const {
        if (e.turning == nullptr || at.empty() || at.size() > 2) return;
        double apart = at.back() - at.front();
        apart -= kTwoPi * std::round(apart / kTwoPi);
        if (std::abs(apart) > kNearlyTouching) return;
        const double middle = at.front() + 0.5 * apart;
        const auto past = [&](double s) {
            const double g = e.turning->invert(c.evaluate(s)).y - e.v;
            return g - kTwoPi * std::round(g / kTwoPi);
        };
        const double lo = middle - 2.0 * kNearlyTouching;
        const double hi = middle + 2.0 * kNearlyTouching;
        const bool below = past(lo) < 0.0;
        at.clear();
        if (below != (past(hi) < 0.0)) {
            at.push_back(bisected(past, lo, hi, below));
            return;
        }
        const double top = past(middle);
        const Vec2 uv = e.turning->invert(c.evaluate(middle));
        const double off = std::abs(top) * e.turning->derivatives(uv.x, uv.y).dv.length();
        if (below != (top < 0.0) && off > kSameCutPlace * ops_.tol.linear) {
            at.push_back(bisected(past, lo, middle, below));
            at.push_back(bisected(past, middle, hi, !below));
            return;
        }
        at.push_back(middle);
    }

    std::vector<Cut> cutsOf(const Carrier& c) const {
        std::vector<Cut> cuts;
        std::vector<double> at;
        for (std::size_t i = 0; i < edges_.size(); ++i) {
            at.clear();
            c.meetPlane(edges_[i].o, edges_[i].n, at);
            onEdge(c, edges_[i], at);
            const unsigned seam = edges_[i].seam != nullptr ? 1U << i : 0U;
            for (const double s : at) cuts.push_back({s, s, s, -1, false, seam});
        }
        for (const Vec3& p : poles_) {
            const double s = c.nearest(p);
            if ((c.evaluate(s) - p).length() <= kPoleReach * ops_.tol.linear) {
                cuts.push_back({s, s, s, -1, true, 0U});
            }
        }
        for (const Meeting& m : meetings_) {
            const double s = c.nearest(m.point);
            if ((c.evaluate(s) - m.point).length() <= ops_.tol.linear) {
                cuts.push_back({s, s, s, m.index, false, 0U});
            }
        }
        const double period = c.period();
        if (period > 0.0) {
            for (Cut& k : cuts) {
                k.s -= period * std::floor(k.s / period);
                if (k.s >= period) k.s = 0.0;
                k.from = k.to = k.s;
            }
        }
        std::stable_sort(cuts.begin(), cuts.end(),
                         [](const Cut& a, const Cut& b) { return a.s < b.s; });
        std::vector<Cut> merged;
        const auto same = [&](double a, double b) {
            const double apart = std::abs(a - b);
            if (apart <= kSameCut * (1.0 + std::abs(a))) return true;
            if (apart > kNearCut * (1.0 + std::abs(a))) return false;
            const Vec3 p = c.evaluate(a);
            return (c.evaluate(b) - p).length() <=
                   std::max(kSameCutPlace * ops_.tol.linear, kTouchRounding * largest(p));
        };
        const auto join = [](Cut& into, const Cut& k) {
            if (k.meeting >= 0) {
                into.meeting = k.meeting;
                into.s = k.s;
            } else if (k.pole && into.meeting < 0) {
                into.s = k.s;
            }
            into.to = k.to;
            into.pole = into.pole || k.pole;
            into.seams |= k.seams;
        };
        for (const Cut& k : cuts) {
            // The last of them: so no two cuts are nearer than two places that are told apart.
            if (!merged.empty() && same(merged.back().to, k.s)) {
                join(merged.back(), k);
            } else {
                merged.push_back(k);
            }
        }
        if (period > 0.0 && merged.size() > 1 &&
            same(merged.back().to - period, merged.front().from)) {
            Cut& first = merged.front();
            const double s = first.s;
            const double to = first.to;
            join(first, merged.back());
            first.s = s;
            first.from = merged.back().from - period;
            first.to = to;
            merged.pop_back();
        }
        return merged;
    }

    /// Whether the curve is parted at the cut @p k, between the stretches @p before and @p after
    /// it, as long as they are to the cuts beside it (both inside the boxes): its (u, v) on a
    /// surface jumps there, at a seam it passes or at a pole.
    bool parts(const Carrier& c, const Cut& k, double before, double after) const {
        // A seam in u is passed where the curve goes through its plane on the seam's side of the
        // axis: its side of the plane is one all along each stretch, past every place taken for the
        // cut. (The seam's own may be any of them.)
        for (std::size_t i = 0; i < edges_.size(); ++i) {
            if ((k.seams & (1U << i)) == 0U) continue;
            const EdgePlane& e = edges_[i];
            const double from = (c.evaluate(k.from - 0.5 * before) - e.o).dot(e.n);
            const double to = (c.evaluate(k.to + 0.5 * after) - e.o).dot(e.n);
            const double u = e.seam->invert(c.evaluate(k.s)).x - e.u;
            if ((from < 0.0) != (to < 0.0) &&
                std::abs(u - kTwoPi * std::round(u / kTwoPi)) < 0.5 * kPi) {
                return true;
            }
        }
        // Elsewhere the parameters on either side tell: they part at a pole (half a turn of u),
        // and at a torus's seam in v (a period).
        const Vec3 here = c.evaluate(k.s);
        const auto beside = [&](double width) {
            const double end = width < 0.0 ? k.from : k.to;
            const Vec3 near = c.evaluate(end + kBeside * width);
            if ((near - here).length() >= kClearOfPole * ops_.tol.linear) return near;
            return c.evaluate(end + kBesideWide * width);
        };
        const Vec3 p = beside(-before);
        const Vec3 q = beside(after);
        const auto jump = [&](const Placer& on, const Surface& s, const UvBox& box) {
            Vec2 a;
            Vec2 b;
            if (!on.place(p, a) || !on.place(q, b)) return false;
            if (k.pole && on.periodicU()) {
                const double du = std::abs(a.x - b.x) / on.periodOfU();
                if (std::abs(du - std::round(du)) > kJump) return true;
            }
            if (!on.periodicV() || std::abs(a.y - b.y) <= kJump * on.periodOfV()) return false;
            // A curve that runs along the seam in v does not pass it: rounding alone puts a stretch
            // of it at one end of the window or the other.
            const auto offSeam = [&](double at) {
                const Vec3 there = c.evaluate(at);
                return (s.evaluate(s.invert(there).x, box.v.min) - there).length();
            };
            return std::max(offSeam(k.from - 0.5 * before), offSeam(k.to + 0.5 * after)) >
                   ops_.tol.linear;
        };
        return jump(onA_, *ops_.a, ops_.boxA) || jump(onB_, *ops_.b, ops_.boxB);
    }

    /// Cuts the curve too where it goes farther out of the boxes than the tolerance between two of
    /// @p cuts, though it is within it midway: beside an edge it slowly leaves.
    void cutWhereItLeaves(const Carrier& c, std::vector<Cut>& cuts) const {
        const double period = c.period();
        const std::size_t n = cuts.size();
        std::vector<Cut> more;
        for (std::size_t i = 0; i + 1 < n || (period > 0.0 && i < n); ++i) {
            const double from = cuts[i].to;
            const double to = i + 1 < n ? cuts[i + 1].from : cuts[0].from + period;
            const double middle = 0.5 * (from + to);
            const Vec3 p = c.evaluate(middle);
            if (!inside(p)) continue;
            for (const double end : {from, to}) {
                const Vec3 q = c.evaluate(end);
                if (inside(q) || (q - p).length() <= kShort * ops_.tol.linear) continue;
                double in = middle;
                double out = end;
                for (int k = 0; k < kHalvings; ++k) {
                    const double mid = 0.5 * (in + out);
                    (inside(c.evaluate(mid)) ? in : out) = mid;
                }
                // Short of there by rounding's worth, and more.
                in += (middle - in) * kSameCutPlace * ops_.tol.linear / (q - p).length();
                if (period > 0.0) in -= period * std::floor(in / period);
                more.push_back({in, in, in, -1, false, 0U});
            }
        }
        if (more.empty()) return;
        cuts.insert(cuts.end(), more.begin(), more.end());
        std::stable_sort(cuts.begin(), cuts.end(),
                         [](const Cut& a, const Cut& b) { return a.s < b.s; });
    }

    std::vector<Piece> cut(const Carrier& c) const {
        std::vector<Piece> pieces;
        const double period = c.period();
        std::vector<Cut> cuts = cutsOf(c);
        cutWhereItLeaves(c, cuts);
        if (cuts.empty()) {
            // It meets no edge: a closed curve is all inside or all outside; one without end runs
            // out of any box.
            if (period > 0.0 && inside(c.evaluate(0.0)) && inside(c.evaluate(0.4 * period))) {
                pieces.push_back({0.0, period, -1, -1, true});
            }
            return pieces;
        }
        // Interval i runs from cut i to the next, round a closed curve's end.
        const std::size_t n = cuts.size();
        const std::size_t intervals = period > 0.0 ? n : n - 1;
        const auto endOf = [&](std::size_t i) {
            return i + 1 < n ? cuts[i + 1].s : cuts[0].s + period;
        };
        // The stretch between the two, clear of every place taken for either.
        const auto clearOf = [&](std::size_t i) {
            return (i + 1 < n ? cuts[i + 1].from : cuts[0].from + period) - cuts[i].to;
        };
        std::vector<char> kept(intervals, 0);
        // One of a few tolerances that goes farther out than the tolerance is past the corner that
        // a piece ends at, and no part of it.
        const auto keeps = [&](std::size_t i) {
            const double wide = clearOf(i);
            const Vec3 middle = c.evaluate(cuts[i].to + 0.5 * wide);
            if (!c.has(cuts[i].to + 0.5 * wide) || !inside(middle)) return false;
            const Vec3 p = c.evaluate(cuts[i].to);
            const Vec3 q = c.evaluate(cuts[i].to + wide);
            return std::max((p - middle).length(), (q - middle).length()) >
                       kShort * ops_.tol.linear ||
                   (inside(p) && inside(q));
        };
        for (std::size_t i = 0; i < intervals; ++i) kept[i] = keeps(i) ? 1 : 0;
        const auto before = [&](std::size_t i) -> std::ptrdiff_t {
            if (i > 0) return static_cast<std::ptrdiff_t>(i) - 1;
            return period > 0.0 ? static_cast<std::ptrdiff_t>(intervals) - 1 : -1;
        };
        // Whether a branch starts at cut i: its interval inside, and the one before outside or
        // parted from it.
        std::vector<char> starts(intervals, 0);
        for (std::size_t i = 0; i < intervals; ++i) {
            if (kept[i] == 0) continue;
            const std::ptrdiff_t b = before(i);
            if (b < 0 || kept[static_cast<std::size_t>(b)] == 0 || cuts[i].meeting >= 0) {
                starts[i] = 1;
                continue;
            }
            const auto bi = static_cast<std::size_t>(b);
            starts[i] = parts(c, cuts[i], clearOf(bi), clearOf(i)) ? 1 : 0;
        }
        const auto add = [&](std::size_t from, std::size_t count, bool closed) {
            Piece p;
            p.s0 = cuts[from].s;
            p.s1 = p.s0;
            for (std::size_t k = 0; k < count; ++k) {
                const std::size_t i = (from + k) % intervals;
                p.s1 += endOf(i) - cuts[i].s;
            }
            p.startPoint = cuts[from].meeting;
            p.endPoint = cuts[period > 0.0 ? (from + count) % n : from + count].meeting;
            p.closed = closed;
            // A piece no longer than the tolerance is a corner the curve grazes.
            const Vec3 a = c.evaluate(p.s0);
            const double reach = std::max((c.evaluate(0.5 * (p.s0 + p.s1)) - a).length(),
                                          (c.evaluate(p.s1) - a).length());
            if (reach > ops_.tol.linear) pieces.push_back(p);
        };
        const bool all = std::all_of(kept.begin(), kept.end(), [](char k) { return k != 0; });
        const auto startCount = std::count(starts.begin(), starts.end(), char{1});
        if (period > 0.0 && all && startCount == 0) {
            add(0, intervals, true);
            return pieces;
        }
        for (std::size_t i = 0; i < intervals; ++i) {
            if (starts[i] == 0) continue;
            std::size_t count = 1;
            while (count < intervals) {
                const std::size_t next = i + count;
                if (period == 0.0 && next >= intervals) break;
                const std::size_t k = next % intervals;
                if (kept[k] == 0 || starts[k] != 0) break;
                ++count;
            }
            add(i, count, period > 0.0 && count == intervals);
        }
        return pieces;
    }

    // --- finishing -------------------------------------------------------------------------

    /// Whether the piece must be run backwards to go along n_A x n_B.
    bool runsBackwards(const Carrier& c, const Piece& p) const {
        double most = 0.0;
        double sign = 1.0;
        for (const double f : kDirectionSamples) {
            const double s = p.s0 + (p.s1 - p.s0) * f;
            const Vec3 q = c.evaluate(s);
            const Vec2 a = ops_.a->invert(q);
            const Vec2 b = ops_.b->invert(q);
            const Vec3 along = ops_.a->normal(a.x, a.y).cross(ops_.b->normal(b.x, b.y));
            const Vec3 d = c.direction(s);
            const double len = d.length();
            if (!(len > 0.0)) continue;
            const double with = along.dot(d) / len;
            if (std::abs(with) > most) {
                most = std::abs(with);
                sign = with;
            }
        }
        return sign < 0.0;
    }

    void finish(const Carrier& c, const Piece& p, Contact contact) {
        const bool reversed = contact == Contact::Crossing && runsBackwards(c, p);
        const Built built = c.build(p.s0, p.s1, reversed);
        const std::string where = "a branch";
        Branch br;
        br.curve = built.curve;
        br.t0 = built.t0;
        br.t1 = built.t1;
        br.closed = p.closed;
        br.contact = contact;
        br.startPoint = reversed ? p.endPoint : p.startPoint;
        br.endPoint = reversed ? p.startPoint : p.endPoint;
        br.onA = fitPcurve(*ops_.a, onA_, ops_.boxA, *br.curve, br.t0, br.t1, ops_.tol.linear,
                           where, out_.problem);
        br.onB = fitPcurve(*ops_.b, onB_, ops_.boxB, *br.curve, br.t0, br.t1, ops_.tol.linear,
                           where, out_.problem);
        br.tolerance =
            std::max({br.onA.deviation, br.onA.standOff, br.onB.deviation, br.onB.standOff});
        out_.branches.push_back(std::move(br));
    }

    const Operands& ops_;
    SurfaceIntersection& out_;
    Placer onA_, onB_;
    std::vector<EdgePlane> edges_;
    std::vector<Vec3> poles_;
    std::vector<Meeting> meetings_;
};

}  // namespace

void edgePlanes(const Surface& s, const UvBox& box, std::vector<EdgePlane>& out) {
    const auto across = [&](const Frame& f, double height) {
        out.push_back({f.origin + f.z * height, f.z});
    };
    const bool whole = s.periodicU() && box.u.max - box.u.min >= kTwoPi * (1.0 - kPeriodSlack);
    const auto through = [&](const Frame& f, double u) {
        const bool seam = whole && u == box.u.min;
        if (whole && !seam) return;  // the same line again
        out.push_back({f.origin, f.y * std::cos(u) - f.x * std::sin(u), seam ? &s : nullptr, u});
    };
    switch (s.kind()) {
        case SurfaceKind::Plane: {
            const auto& p = static_cast<const Plane&>(s);
            const Frame& f = p.frame();
            for (const double u : {box.u.min, box.u.max}) {
                out.push_back({f.origin + f.x * (p.scale() * u), f.x});
            }
            for (const double v : {box.v.min, box.v.max}) {
                out.push_back({f.origin + f.y * (p.scale() * v), f.y});
            }
            break;
        }
        case SurfaceKind::Cylinder: {
            const auto& c = static_cast<const Cylinder&>(s);
            for (const double u : {box.u.min, box.u.max}) through(c.frame(), u);
            for (const double v : {box.v.min, box.v.max}) across(c.frame(), c.axialScale() * v);
            break;
        }
        case SurfaceKind::Cone: {
            const auto& c = static_cast<const Cone&>(s);
            for (const double u : {box.u.min, box.u.max}) through(c.frame(), u);
            for (const double v : {box.v.min, box.v.max}) across(c.frame(), c.axialScale() * v);
            break;
        }
        case SurfaceKind::Sphere: {
            const auto& c = static_cast<const Sphere&>(s);
            for (const double u : {box.u.min, box.u.max}) through(c.frame(), u);
            for (const double v : {box.v.min, box.v.max}) {
                across(c.frame(), c.radius() * std::sin(v));
                out.back().turning = &s;
                out.back().v = v;
            }
            break;
        }
        case SurfaceKind::Torus: {
            const auto& c = static_cast<const Torus&>(s);
            for (const double u : {box.u.min, box.u.max}) through(c.frame(), u);
            for (const double v : {box.v.min, box.v.max}) {
                across(c.frame(), c.minorRadius() * std::sin(v));
                out.back().turning = &s;
                out.back().v = v;
            }
            break;
        }
        case SurfaceKind::Nurbs:
            break;  // no closed form has one
    }
}

bool withinTolerance(double separation, const math::ModelTolerance& tol, double size) {
    return std::abs(separation) <= tol.linear + kSeparationUlps * size;
}

std::shared_ptr<const Carrier> lineCarrier(const Vec3& o, const Vec3& d) {
    return std::make_shared<LineCarrier>(o, d);
}

std::shared_ptr<const Carrier> circleCarrier(const Vec3& c, const Vec3& x, const Vec3& y,
                                             double radius) {
    return std::make_shared<EllipseCarrier>(c, x, y, radius, radius, true);
}

std::shared_ptr<const Carrier> arcCarrier(const Vec3& c, const Vec3& x, const Vec3& y,
                                          double radius, double half) {
    return std::make_shared<EllipseCarrier>(c, x, y, radius, radius, true, half);
}

std::shared_ptr<const Carrier> ellipseCarrier(const Vec3& c, const Vec3& x, const Vec3& y, double a,
                                              double b) {
    return std::make_shared<EllipseCarrier>(c, x, y, a, b, false);
}

void trigonometricRoots(double a, double b, double c, double size, std::vector<double>& out) {
    const double amplitude = std::hypot(a, b);
    if (!(amplitude > kNoAmplitude * size) || !std::isfinite(c)) return;
    double cosine = std::clamp(-c / amplitude, -1.0, 1.0);
    const double past = std::abs(c) - amplitude;
    const double rounding = kTouchRounding * size;
    if (past > rounding) return;
    if (past > -rounding) cosine = std::copysign(1.0, cosine);
    const double phase = std::atan2(b, a);
    const double half = std::acos(cosine);
    const auto add = [&](double s) {
        s -= kTwoPi * std::floor(s / kTwoPi);
        out.push_back(s >= kTwoPi ? 0.0 : s);
    };
    add(phase - half);
    if (half > 0.0 && half < kPi) add(phase + half);
}

void finishClosedForm(const Operands& ops, const ClosedForm& found, SurfaceIntersection& out) {
    if (!found.problem.empty()) addProblem(out.problem, found.problem);
    if (found.coincident) {
        if (!addOverlaps(ops, out)) addProblem(out.problem, kSharedByCurve);
        return;
    }
    Finisher(ops, out).run(found);
}

}  // namespace hz::geo::intersect::detail
