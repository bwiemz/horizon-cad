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
/// A cosine this far past 1 is 1 with rounding: a double root.
constexpr double kCosineRounding = 1e-12;
/// Two cuts this close (relative to 1 + |s|) are one.
constexpr double kSameCut = 1e-12;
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
/// Samples along a box's edge for the bounds of a shared region, and of a box's cells for its
/// connected parts.
constexpr int kEdgeSamples = 64;
constexpr int kCells = 24;
/// Rounds of bisection for where an edge enters the other box, and of golden section for the
/// farthest an edge reaches.
constexpr int kRounds = 80;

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
    EllipseCarrier(const Vec3& c, const Vec3& x, const Vec3& y, double a, double b, bool circle)
        : c_(c), x_(x), y_(y), a_(a), b_(b), circle_(circle) {}
    Vec3 evaluate(double s) const override {
        return c_ + x_ * (a_ * std::cos(s)) + y_ * (b_ * std::sin(s));
    }
    Vec3 direction(double s) const override {
        return x_ * (-a_ * std::sin(s)) + y_ * (b_ * std::cos(s));
    }
    void meetPlane(const Vec3& o, const Vec3& n, std::vector<double>& out) const override {
        trigonometricRoots(a_ * x_.dot(n), b_ * y_.dot(n), (c_ - o).dot(n),
                           n.length() * (std::max(a_, b_) + largest(c_ - o)), out);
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
};

// --- the edges of a box ------------------------------------------------------------------------

struct EdgePlane {
    Vec3 o, n;
    /// The surface whose seam in u this is: its window is a whole period and starts here. Null for
    /// any other edge.
    const Surface* seam = nullptr;
    double u = 0.0;  ///< the seam's
};

/// The planes that hold the edges of a typed surface's box.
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
            }
            break;
        }
        case SurfaceKind::Torus: {
            const auto& c = static_cast<const Torus&>(s);
            for (const double u : {box.u.min, box.u.max}) through(c.frame(), u);
            for (const double v : {box.v.min, box.v.max}) {
                across(c.frame(), c.minorRadius() * std::sin(v));
            }
            break;
        }
        case SurfaceKind::Nurbs:
            break;  // no closed form has one
    }
}

/// The points where a typed surface's u means nothing: a sphere's poles, a cone's apex.
void poles(const Surface& s, std::vector<Vec3>& out) {
    if (s.kind() == SurfaceKind::Sphere) {
        const auto& c = static_cast<const Sphere&>(s);
        out.push_back(c.frame().origin + c.frame().z * c.radius());
        out.push_back(c.frame().origin - c.frame().z * c.radius());
    } else if (s.kind() == SurfaceKind::Cone) {
        const auto& c = static_cast<const Cone&>(s);
        const double t = std::tan(c.halfAngle());
        if (t != 0.0) out.push_back(c.frame().origin - c.frame().z * (c.radius() / t));
    }
}

// --- cutting -----------------------------------------------------------------------------------

struct Cut {
    double s = 0.0;
    int meeting = -1;    ///< the singular point here, in the result's points
    bool pole = false;   ///< a pole or an apex is here
    unsigned seams = 0;  ///< the edges here that are seams, by their bits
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

    std::vector<Cut> cutsOf(const Carrier& c) const {
        std::vector<Cut> cuts;
        std::vector<double> at;
        for (std::size_t i = 0; i < edges_.size(); ++i) {
            at.clear();
            c.meetPlane(edges_[i].o, edges_[i].n, at);
            const unsigned seam = edges_[i].seam != nullptr ? 1U << i : 0U;
            for (const double s : at) cuts.push_back({s, -1, false, seam});
        }
        for (const Vec3& p : poles_) {
            const double s = c.nearest(p);
            if ((c.evaluate(s) - p).length() <= kPoleReach * ops_.tol.linear) {
                cuts.push_back({s, -1, true, 0U});
            }
        }
        for (const Meeting& m : meetings_) {
            const double s = c.nearest(m.point);
            if ((c.evaluate(s) - m.point).length() <= ops_.tol.linear) {
                cuts.push_back({s, m.index, false, 0U});
            }
        }
        const double period = c.period();
        if (period > 0.0) {
            for (Cut& k : cuts) {
                k.s -= period * std::floor(k.s / period);
                if (k.s >= period) k.s = 0.0;
            }
        }
        std::stable_sort(cuts.begin(), cuts.end(),
                         [](const Cut& a, const Cut& b) { return a.s < b.s; });
        std::vector<Cut> merged;
        const auto same = [](double a, double b) {
            return std::abs(a - b) <= kSameCut * (1.0 + std::abs(a));
        };
        const auto join = [](Cut& into, const Cut& k) {
            if (k.meeting >= 0) {
                into.meeting = k.meeting;
                into.s = k.s;
            }
            into.pole = into.pole || k.pole;
            into.seams |= k.seams;
        };
        for (const Cut& k : cuts) {
            if (!merged.empty() && same(merged.back().s, k.s)) {
                join(merged.back(), k);
            } else {
                merged.push_back(k);
            }
        }
        if (period > 0.0 && merged.size() > 1 && same(merged.back().s - period, merged.front().s)) {
            const double first = merged.front().s;
            join(merged.front(), merged.back());
            merged.front().s = first;
            merged.pop_back();
        }
        return merged;
    }

    /// Whether the curve is parted at the cut @p k, between the stretches @p before and @p after
    /// it (both inside the boxes): its (u, v) on a surface jumps there, at a seam it passes or at a
    /// pole.
    bool parts(const Carrier& c, const Cut& k, double before, double after) const {
        // A seam in u is passed where the curve goes through its plane on the seam's side of the
        // axis: its side of the plane is one all along each stretch.
        for (std::size_t i = 0; i < edges_.size(); ++i) {
            if ((k.seams & (1U << i)) == 0U) continue;
            const EdgePlane& e = edges_[i];
            const double from = (c.evaluate(k.s - 0.5 * before) - e.o).dot(e.n);
            const double to = (c.evaluate(k.s + 0.5 * after) - e.o).dot(e.n);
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
            const Vec3 near = c.evaluate(k.s + kBeside * width);
            if ((near - here).length() >= kClearOfPole * ops_.tol.linear) return near;
            return c.evaluate(k.s + kBesideWide * width);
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
            return std::max(offSeam(k.s - 0.5 * before), offSeam(k.s + 0.5 * after)) >
                   ops_.tol.linear;
        };
        return jump(onA_, *ops_.a, ops_.boxA) || jump(onB_, *ops_.b, ops_.boxB);
    }

    std::vector<Piece> cut(const Carrier& c) const {
        std::vector<Piece> pieces;
        const double period = c.period();
        const std::vector<Cut> cuts = cutsOf(c);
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
        std::vector<char> kept(intervals, 0);
        for (std::size_t i = 0; i < intervals; ++i) {
            kept[i] = inside(c.evaluate(0.5 * (cuts[i].s + endOf(i)))) ? 1 : 0;
        }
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
            starts[i] = parts(c, cuts[i], endOf(bi) - cuts[bi].s, endOf(i) - cuts[i].s) ? 1 : 0;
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

// --- overlaps ------------------------------------------------------------------------------------

/// The region two coincident surfaces share: on each, the box less what the other's box leaves.
class SharedRegion {
public:
    SharedRegion(const Operands& ops, SurfaceIntersection& out)
        : ops_(ops),
          out_(out),
          onA_(*ops.a, ops.boxA, ops.tol.linear),
          onB_(*ops.b, ops.boxB, ops.tol.linear) {}

    bool run() {
        const Side a{*ops_.a, ops_.boxA, *ops_.b, onB_, ops_.tol};
        const Side b{*ops_.b, ops_.boxB, *ops_.a, onA_, ops_.tol};
        const Parts partsA(a);
        const Parts partsB(b);
        if (partsA.curved() || partsB.curved()) return false;
        // The region's boundary is made of the edges of each box inside the other: its bounds are
        // reached on them.
        trace(a, false, partsA, partsB);
        trace(b, true, partsA, partsB);
        for (const Shared& s : shared_) {
            if (wide(*ops_.a, s.onA) && wide(*ops_.b, s.onB)) {
                Overlap o;
                o.onA = s.onA;
                o.onB = s.onB;
                o.sameSense = sameSense(s.onA);
                out_.overlaps.push_back(o);
            }
        }
        return true;
    }

private:
    /// One surface and its box, with how a point of it is placed on the other.
    struct Side {
        const Surface& s;
        UvBox box;
        const Surface& other;
        const Placer& onOther;
        math::ModelTolerance tol;
        /// Whether the point at @p uv is beside the other surface's box, or how it stands to it.
        enum class Stands { Beside, On, Off };
        /// @p there: on entry a foot beside it, where one is known (Placer::foot).
        Stands stands(const Vec2& uv, Vec2& there) const {
            const Vec3 p = s.evaluate(uv.x, uv.y);
            const Vec2 near = there;
            if (!onOther.placeExactly(p, there, &near)) {
                there = near;
                return Stands::Beside;
            }
            const double off = (other.evaluate(there.x, there.y) - p).length();
            const double size = std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
            return withinTolerance(off, tol, size) ? Stands::On : Stands::Off;
        }
        /// The (u, v) on the other surface of the point at @p uv; false outside its box.
        bool across(const Vec2& uv, Vec2& there) const { return stands(uv, there) == Stands::On; }
    };

    /// The connected parts of the shared region in one box, by its cells.
    class Parts {
    public:
        explicit Parts(const Side& side) : box_(side.box), label_(kCells * kCells, -1) {
            std::vector<char> in(label_.size(), 0);
            std::vector<char> off(label_.size(), 0);
            // Row by row, back and forth, so that each cell is beside the one before it.
            Vec2 there = noFoot();
            for (int i = 0; i < kCells; ++i) {
                for (int along = 0; along < kCells; ++along) {
                    const int j = i % 2 == 0 ? along : kCells - 1 - along;
                    const Side::Stands stands = side.stands(centre(i, j), there);
                    in[index(i, j)] = stands == Side::Stands::On ? 1 : 0;
                    off[index(i, j)] = stands == Side::Stands::Off ? 1 : 0;
                }
            }
            const auto parts = [&](std::size_t x, std::size_t y) {
                return (in[x] != 0 && off[y] != 0) || (in[y] != 0 && off[x] != 0);
            };
            for (int i = 0; i < kCells; ++i) {
                for (int j = 0; j < kCells; ++j) {
                    if (i + 1 < kCells) curved_ |= parts(index(i, j), index(i + 1, j));
                    if (j + 1 < kCells) curved_ |= parts(index(i, j), index(i, j + 1));
                }
            }
            int next = 0;
            for (int i = 0; i < kCells; ++i) {
                for (int j = 0; j < kCells; ++j) {
                    if (in[index(i, j)] != 0 && label_[index(i, j)] < 0) flood(in, i, j, next++);
                }
            }
            count_ = next;
        }
        /// Whether the surfaces part from one another inside both boxes.
        bool curved() const { return curved_; }
        /// The part a place on the region's boundary belongs to: its nearest cell's.
        int of(const Vec2& uv) const {
            if (count_ <= 1) return 0;
            double best = std::numeric_limits<double>::infinity();
            int which = 0;
            for (int i = 0; i < kCells; ++i) {
                for (int j = 0; j < kCells; ++j) {
                    if (label_[index(i, j)] < 0) continue;
                    const double du =
                        (centre(i, j).x - uv.x) / std::max(box_.u.max - box_.u.min, 1e-300);
                    const double dv =
                        (centre(i, j).y - uv.y) / std::max(box_.v.max - box_.v.min, 1e-300);
                    const double d = du * du + dv * dv;
                    if (d < best) {
                        best = d;
                        which = label_[index(i, j)];
                    }
                }
            }
            return which;
        }

    private:
        static std::size_t index(int i, int j) {
            return static_cast<std::size_t>(i) * kCells + static_cast<std::size_t>(j);
        }
        Vec2 centre(int i, int j) const {
            return {box_.u.min + (box_.u.max - box_.u.min) * (i + 0.5) / kCells,
                    box_.v.min + (box_.v.max - box_.v.min) * (j + 0.5) / kCells};
        }
        void flood(const std::vector<char>& in, int i, int j, int label) {
            std::vector<std::pair<int, int>> stack{{i, j}};
            label_[index(i, j)] = label;
            while (!stack.empty()) {
                const std::pair<int, int> at = stack.back();
                stack.pop_back();
                constexpr std::array<std::pair<int, int>, 4> kNext = {
                    {{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
                for (const std::pair<int, int>& step : kNext) {
                    const int a = at.first + step.first;
                    const int b = at.second + step.second;
                    if (a < 0 || b < 0 || a >= kCells || b >= kCells) continue;
                    if (in[index(a, b)] == 0 || label_[index(a, b)] >= 0) continue;
                    label_[index(a, b)] = label;
                    stack.emplace_back(a, b);
                }
            }
        }
        UvBox box_;
        std::vector<int> label_;
        int count_ = 0;
        bool curved_ = false;
    };

    struct Shared {
        int partA = 0, partB = 0;
        UvBox onA, onB;
    };

    void record(const Vec2& onA, const Vec2& onB, const Parts& partsA, const Parts& partsB) {
        const int pa = partsA.of(onA);
        const int pb = partsB.of(onB);
        for (Shared& s : shared_) {
            if (s.partA != pa || s.partB != pb) continue;
            const auto grow = [](UvBox& b, const Vec2& uv) {
                b.u.min = std::min(b.u.min, uv.x);
                b.u.max = std::max(b.u.max, uv.x);
                b.v.min = std::min(b.v.min, uv.y);
                b.v.max = std::max(b.v.max, uv.y);
            };
            grow(s.onA, onA);
            grow(s.onB, onB);
            return;
        }
        shared_.push_back(
            {pa, pb, {{onA.x, onA.x}, {onA.y, onA.y}}, {{onB.x, onB.x}, {onB.y, onB.y}}});
    }

    /// The four edges of @p side's box, where they lie in the other's.
    void trace(const Side& side, bool swapped, const Parts& partsA, const Parts& partsB) {
        const UvBox& b = side.box;
        const std::array<std::pair<Vec2, Vec2>, 4> edges = {
            {{{b.u.min, b.v.min}, {b.u.max, b.v.min}},
             {{b.u.min, b.v.max}, {b.u.max, b.v.max}},
             {{b.u.min, b.v.min}, {b.u.min, b.v.max}},
             {{b.u.max, b.v.min}, {b.u.max, b.v.max}}}};
        for (const std::pair<Vec2, Vec2>& e : edges) {
            const auto at = [&](double f) {
                // An edge's end is the box's corner to the last bit.
                return f >= 1.0 ? e.second : e.first + (e.second - e.first) * f;
            };
            const auto add = [&](double f, Vec2& there) {
                if (!side.across(at(f), there)) return false;
                if (swapped) {
                    record(there, at(f), partsA, partsB);
                } else {
                    record(at(f), there, partsA, partsB);
                }
                return true;
            };
            std::vector<char> in(kEdgeSamples + 1, 0);
            std::vector<Vec2> there(kEdgeSamples + 1);
            for (int k = 0; k <= kEdgeSamples; ++k) {
                const auto i = static_cast<std::size_t>(k);
                there[i] = k > 0 ? there[i - 1] : noFoot();
                in[i] = add(static_cast<double>(k) / kEdgeSamples, there[i]) ? 1 : 0;
            }
            for (int k = 0; k < kEdgeSamples; ++k) {
                const auto i = static_cast<std::size_t>(k);
                if (in[i] == in[i + 1]) continue;
                double inside = static_cast<double>(in[i] != 0 ? k : k + 1) / kEdgeSamples;
                double outside = static_cast<double>(in[i] != 0 ? k + 1 : k) / kEdgeSamples;
                Vec2 uv = in[i] != 0 ? there[i] : there[i + 1];
                for (int r = 0; r < kRounds; ++r) {
                    const double mid = 0.5 * (inside + outside);
                    if (mid == inside || mid == outside) break;
                    if (side.across(at(mid), uv)) {
                        inside = mid;
                    } else {
                        outside = mid;
                    }
                }
                add(inside, uv);
            }
            // The farthest the edge reaches on the other surface may lie between two samples.
            for (int k = 1; k < kEdgeSamples; ++k) {
                const auto i = static_cast<std::size_t>(k);
                if (in[i - 1] == 0 || in[i] == 0 || in[i + 1] == 0) continue;
                for (const bool alongV : {false, true}) {
                    const auto value = [&](const Vec2& uv) { return alongV ? uv.y : uv.x; };
                    const double before = value(there[i]) - value(there[i - 1]);
                    const double after = value(there[i + 1]) - value(there[i]);
                    if (!(before * after < 0.0)) continue;
                    farthest(side, at, static_cast<double>(k - 1) / kEdgeSamples,
                             static_cast<double>(k + 1) / kEdgeSamples, alongV,
                             before > 0.0 ? 1.0 : -1.0, add);
                }
            }
        }
    }

    template <class At, class Add>
    static void farthest(const Side& side, const At& at, double lo, double hi, bool alongV,
                         double sign, const Add& add) {
        const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
        Vec2 uv = noFoot();
        const auto value = [&](double f) {
            if (!side.across(at(f), uv)) return -std::numeric_limits<double>::infinity();
            return sign * (alongV ? uv.y : uv.x);
        };
        double x1 = hi - golden * (hi - lo);
        double x2 = lo + golden * (hi - lo);
        double f1 = value(x1);
        double f2 = value(x2);
        for (int r = 0; r < kRounds && x1 < x2; ++r) {
            if (f1 > f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - golden * (hi - lo);
                f1 = value(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + golden * (hi - lo);
                f2 = value(x2);
            }
        }
        add(0.5 * (lo + hi), uv);
    }

    /// Whether the region is wider than the tolerance both ways on @p s.
    bool wide(const Surface& s, const UvBox& b) const {
        double alongU = 0.0;
        double alongV = 0.0;
        for (const double f : {0.25, 0.5, 0.75}) {
            const SurfaceDerivatives d =
                s.derivatives(b.u.min + f * (b.u.max - b.u.min), b.v.min + f * (b.v.max - b.v.min));
            alongU = std::max(alongU, d.du.length() * (b.u.max - b.u.min));
            alongV = std::max(alongV, d.dv.length() * (b.v.max - b.v.min));
        }
        return alongU > ops_.tol.linear && alongV > ops_.tol.linear;
    }

    bool sameSense(const UvBox& onA) const {
        double sum = 0.0;
        for (const double f : {0.5, 0.3, 0.7}) {
            const Vec2 uv{onA.u.min + f * (onA.u.max - onA.u.min),
                          onA.v.min + f * (onA.v.max - onA.v.min)};
            const Vec2 there = ops_.b->invert(ops_.a->evaluate(uv.x, uv.y));
            sum += ops_.a->normal(uv.x, uv.y).dot(ops_.b->normal(there.x, there.y));
        }
        return sum >= 0.0;
    }

    const Operands& ops_;
    SurfaceIntersection& out_;
    Placer onA_, onB_;
    std::vector<Shared> shared_;
};

}  // namespace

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

std::shared_ptr<const Carrier> ellipseCarrier(const Vec3& c, const Vec3& x, const Vec3& y, double a,
                                              double b) {
    return std::make_shared<EllipseCarrier>(c, x, y, a, b, false);
}

void trigonometricRoots(double a, double b, double c, double size, std::vector<double>& out) {
    const double amplitude = std::hypot(a, b);
    if (!(amplitude > kNoAmplitude * size) || !std::isfinite(c)) return;
    const double cosine = -c / amplitude;
    if (std::abs(cosine) > 1.0 + kCosineRounding) return;
    const double phase = std::atan2(b, a);
    const double half = std::acos(std::clamp(cosine, -1.0, 1.0));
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
        addOverlaps(ops, out);
        return;
    }
    Finisher(ops, out).run(found);
}

bool addOverlaps(const Operands& ops, SurfaceIntersection& out) {
    return SharedRegion(ops, out).run();
}

}  // namespace hz::geo::intersect::detail
