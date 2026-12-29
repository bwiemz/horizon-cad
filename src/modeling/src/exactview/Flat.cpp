#include "Flat.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <tuple>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// What bends by less than this part of the tolerance in the view is straight there.
constexpr double kStraight = 0.1;
/// Radii that differ by less than this part of them are those of a circle.
constexpr double kRound = 1e-10;
/// An ellipse narrower than this part of its length is shown in halves.
constexpr double kNarrow = 0.05;
/// The most a B-spline turns in one piece.
constexpr double kMostTurned = 80.0 * math::kDegToRad;
/// How often a stretch of a B-spline is halved at most.
constexpr int kMostHalvings = 40;

double lengthOf(const Vec3& v) {
    return std::sqrt(v.dot(v));
}

/// A piece on @p flat, whose parameters are the curve's own but for @p shift.
FlatPiece pieceOf(const std::shared_ptr<const geo::Curve3>& curve,
                  const std::shared_ptr<const geo::Curve3>& flat, double t0, double t1,
                  double shift) {
    FlatPiece piece;
    piece.curve = flat;
    piece.lo = t0 - shift;
    piece.hi = t1 - shift;
    piece.space = curve;
    piece.from = t0;
    piece.to = t1;
    return piece;
}

/// The pieces of a curve that is seen on one straight line: from each of @p turns, its parameters
/// at the ends and wherever it turns back, to the next.
std::vector<FlatPiece> foldedAt(const std::shared_ptr<const geo::Curve3>& curve,
                                const std::vector<double>& turns, const ViewPlane& plane,
                                double tolerance) {
    std::vector<FlatPiece> pieces;
    for (std::size_t i = 0; i + 1 < turns.size(); ++i) {
        const Vec3 a = plane.flat(curve->evaluate(turns[i]));
        const Vec3 b = plane.flat(curve->evaluate(turns[i + 1]));
        const Vec3 way = b - a;
        const double length = lengthOf(way);
        if (!(length > tolerance)) continue;
        FlatPiece piece;
        piece.curve = std::make_shared<geo::LineCurve>(a, way);
        piece.lo = 0.0;
        piece.hi = length;
        piece.space = curve;
        piece.from = turns[i];
        piece.to = turns[i + 1];
        piece.folded = true;
        piece.along = (plane.right * way.x + plane.up * way.y) / length;
        pieces.push_back(std::move(piece));
    }
    return pieces;
}

/// The places between @p t0 and @p t1 where an angle is @p first or a whole number of half turns
/// from it, with both ends.
std::vector<double> halvesFrom(double first, double t0, double t1) {
    std::vector<double> at{t0};
    const double slack = 1e-12 * std::max(1.0, t1 - t0);
    for (double k = std::ceil((t0 + slack - first) / math::kPi);; k += 1.0) {
        const double t = first + k * math::kPi;
        if (t >= t1 - slack) break;
        if (t > t0 + slack) at.push_back(t);
    }
    at.push_back(t1);
    return at;
}

/// An ellipse, or a circle, about @p centre: centre + p cos t + q sin t.
std::vector<FlatPiece> ofConic(const std::shared_ptr<const geo::Curve3>& curve, const Vec3& centre,
                               const Vec3& p, const Vec3& q, double t0, double t1,
                               const ViewPlane& plane, double tolerance) {
    const Vec3 fp = plane.flatWay(p);
    const Vec3 fq = plane.flatWay(q);
    const double pp = fp.dot(fp);
    const double qq = fq.dot(fq);
    const double pq = fp.dot(fq);
    // Along its two axes, which are square to each other, it is as far on as cos and sin of what t
    // is past the angle of the first.
    const double difference = std::hypot(2.0 * pq, pp - qq);
    const double angle =
        difference > kRound * (pp + qq) ? 0.5 * std::atan2(2.0 * pq, pp - qq) : 0.0;
    const Vec3 major = fp * std::cos(angle) + fq * std::sin(angle);
    const Vec3 minor = fq * std::cos(angle) - fp * std::sin(angle);
    const double a = lengthOf(major);
    const double b = lengthOf(minor);
    if (!(2.0 * a > tolerance)) return {};
    if (!(b > kStraight * tolerance)) {
        return foldedAt(curve, halvesFrom(angle, t0, t1), plane, tolerance);
    }
    geo::Frame frame;
    frame.origin = plane.flat(centre);
    frame.x = major / a;
    frame.y = Vec3(-frame.x.y, frame.x.x, 0.0);
    if (frame.y.dot(minor) < 0.0) frame.y = -frame.y;
    frame.z = frame.x.cross(frame.y);
    std::shared_ptr<const geo::Curve3> flat;
    if (a - b <= kRound * a) {
        flat = std::make_shared<geo::CircleCurve>(frame, a);
    } else {
        flat = std::make_shared<geo::EllipseCurve>(frame, a, b);
    }
    std::vector<FlatPiece> pieces;
    const std::vector<double> cuts =
        b < kNarrow * a ? halvesFrom(angle, t0, t1) : std::vector<double>{t0, t1};
    for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
        pieces.push_back(pieceOf(curve, flat, cuts[i], cuts[i + 1], angle));
    }
    return pieces;
}

/// A stretch of a B-spline and the directions its control points go in, as one cone: about @c way
/// (unit), within the angle @c half of it. No stretch goes any other way than its control points.
struct Heading {
    double from = 0.0, to = 0.0;
    Vec3 way;
    double half = 0.0;
};

/// The least cone round @p a and @p b, whose stretches follow each other; none where that would be
/// a half turn or more.
std::optional<Heading> bothOf(const Heading& a, const Heading& b) {
    const double apart = std::atan2(a.way.cross(b.way).z, a.way.dot(b.way));
    const double lo = std::min(-a.half, apart - b.half);
    const double hi = std::max(a.half, apart + b.half);
    if (!(hi - lo < math::kPi)) return std::nullopt;
    const double turn = 0.5 * (lo + hi);
    Heading both{a.from, b.to, {}, 0.5 * (hi - lo)};
    both.way = Vec3(a.way.x * std::cos(turn) - a.way.y * std::sin(turn),
                    a.way.x * std::sin(turn) + a.way.y * std::cos(turn), 0.0);
    return both;
}

/// Adds the stretches of @p flat from @p from to @p to, each with a cone narrower than
/// kMostTurned, to @p out. One that is no longer than @p tolerance counts for a point, and has
/// none: a cusp, where the curve in space goes straight at the viewer.
void addHeadings(const geo::NurbsCurve& flat, double from, double to, double tolerance,
                 int halvings, std::vector<Heading>& out) {
    const geo::NurbsCurve part = flat.segment(from, to);
    const auto& points = part.controlPoints();
    std::optional<Heading> all;
    bool narrow = true;
    for (std::size_t i = 0; i + 1 < points.size() && narrow; ++i) {
        const Vec3 leg = points[i + 1] - points[i];
        const double length = lengthOf(leg);
        if (!(length > 0.0)) continue;
        const Heading one{from, to, leg / length, 0.0};
        all = all ? bothOf(*all, one) : one;
        narrow = all && 2.0 * all->half <= kMostTurned;
    }
    if (narrow) {
        if (!all) all = Heading{from, to, {}, -1.0};
        all->from = from;
        all->to = to;
        out.push_back(*all);
        return;
    }
    double extent = 0.0;
    for (const Vec3& p : points) extent = std::max(extent, lengthOf(p - points.front()));
    const double middle = 0.5 * (from + to);
    if (halvings == 0 || !(extent > tolerance) || !(middle > from && middle < to)) {
        out.push_back({from, to, {}, -1.0});
        return;
    }
    addHeadings(flat, from, middle, tolerance, halvings - 1, out);
    addHeadings(flat, middle, to, tolerance, halvings - 1, out);
}

/// Whether the control points of @p flat are within @p slack of one line, and which way that goes.
std::optional<Vec3> lineOf(const geo::NurbsCurve& flat, double slack) {
    const auto& points = flat.controlPoints();
    Vec3 farthest;
    double most = 0.0;
    for (const Vec3& p : points) {
        const double d = lengthOf(p - points.front());
        if (d > most) {
            most = d;
            farthest = p;
        }
    }
    if (!(most > 0.0)) return Vec3(1.0, 0.0, 0.0);
    const Vec3 way = (farthest - points.front()) / most;
    for (const Vec3& p : points) {
        if (std::abs(way.cross(p - points.front()).z) > slack) return std::nullopt;
    }
    return way;
}

/// Adds where @p flat, seen on a line along @p way, turns back between @p from and @p to.
void addTurns(const geo::NurbsCurve& flat, const Vec3& way, double from, double to, double slack,
              int halvings, int& last, std::vector<double>& turns) {
    const geo::NurbsCurve part = flat.segment(from, to);
    int sign = 0;
    bool one = true;
    double lo = 1e300;
    double hi = -1e300;
    for (std::size_t i = 0; i < part.controlPoints().size(); ++i) {
        const double at = part.controlPoints()[i].dot(way);
        lo = std::min(lo, at);
        hi = std::max(hi, at);
        if (i == 0) continue;
        const double step = at - part.controlPoints()[i - 1].dot(way);
        if (step == 0.0) continue;
        const int s = step > 0.0 ? 1 : -1;
        one = one && (sign == 0 || sign == s);
        sign = s;
    }
    if (one) {
        if (sign == 0) return;
        if (last != 0 && last != sign) turns.push_back(from);
        last = sign;
        return;
    }
    const double middle = 0.5 * (from + to);
    if (halvings == 0 || !(hi - lo > slack) || !(middle > from && middle < to)) return;
    addTurns(flat, way, from, middle, slack, halvings - 1, last, turns);
    addTurns(flat, way, middle, to, slack, halvings - 1, last, turns);
}

std::vector<FlatPiece> ofSpline(const std::shared_ptr<const geo::Curve3>& curve,
                                const geo::NurbsCurve& spline, double t0, double t1,
                                const ViewPlane& plane, double tolerance) {
    t0 = std::max(t0, spline.tMin());
    t1 = std::min(t1, spline.tMax());
    std::vector<Vec3> points;
    points.reserve(spline.controlPoints().size());
    for (const Vec3& p : spline.controlPoints()) points.push_back(plane.flat(p));
    const auto flat = std::make_shared<const geo::NurbsCurve>(std::move(points), spline.weights(),
                                                              spline.knots(), spline.degree());
    if (const auto way = lineOf(flat->segment(t0, t1), kStraight * tolerance)) {
        std::vector<double> turns{t0};
        int last = 0;
        addTurns(*flat, *way, t0, t1, kStraight * tolerance, kMostHalvings, last, turns);
        turns.push_back(t1);
        return foldedAt(curve, turns, plane, tolerance);
    }
    std::vector<Heading> headings;
    addHeadings(*flat, t0, t1, kStraight * tolerance, kMostHalvings, headings);
    std::vector<FlatPiece> pieces;
    std::optional<Heading> now;
    const auto close = [&] {
        if (now) pieces.push_back(pieceOf(curve, flat, now->from, now->to, 0.0));
        now.reset();
    };
    for (const Heading& next : headings) {
        if (next.half < 0.0) {
            // As good as a point: it goes with what is before it, and what is after starts anew.
            if (now) now->to = next.to;
            close();
            continue;
        }
        if (now) {
            const auto both = bothOf(*now, next);
            if (both && 2.0 * both->half <= kMostTurned) {
                now = both;
                continue;
            }
        }
        close();
        now = next;
        if (!pieces.empty()) now->from = pieces.back().to;
        if (pieces.empty()) now->from = t0;
    }
    close();
    if (!pieces.empty()) {
        pieces.back().to = t1;
        pieces.back().hi = t1;
    }
    return pieces;
}

}  // namespace

ViewPlane::ViewPlane(const ViewProjection& view)
    : origin(view.origin), toViewer(-view.dir.normalized()) {
    std::tie(right, up) = DrawingProjection::axes(view);
}

ViewPlane ViewPlane::ofSketch(const draft::SketchPlane& sketch) {
    ViewPlane plane;
    plane.origin = sketch.origin();
    plane.right = sketch.xAxis();
    plane.up = sketch.yAxis();
    plane.toViewer = sketch.normal();
    return plane;
}

double FlatPiece::timeAt(double s) const {
    if (s <= lo) return from;
    if (s >= hi) return to;
    if (!folded) return from + (s - lo);
    // Its place along the line only grows.
    double a = from;
    double b = to;
    while (true) {
        const double middle = 0.5 * (a + b);
        if (!(middle > a && middle < b)) return middle;
        (partAt(middle) < s ? a : b) = middle;
    }
}

double FlatPiece::partAt(double t) const {
    if (t <= from) return lo;
    if (t >= to) return hi;
    if (!folded) return lo + (t - from);
    return std::clamp(along.dot(space->evaluate(t) - space->evaluate(from)), lo, hi);
}

std::vector<FlatPiece> flattened(const std::shared_ptr<const geo::Curve3>& curve, double t0,
                                 double t1, const ViewPlane& plane, double tolerance) {
    if (curve == nullptr || !(t1 > t0)) return {};
    switch (curve->kind()) {
        case geo::CurveKind::Line: {
            const auto& line = static_cast<const geo::LineCurve&>(*curve);
            const Vec3 way = plane.flatWay(line.direction());
            const double fast = lengthOf(way) * line.scale();
            if (!(std::abs(fast) * (t1 - t0) > tolerance)) return {};
            const auto flat =
                std::make_shared<const geo::LineCurve>(plane.flat(line.origin()), way, fast);
            return {pieceOf(curve, flat, t0, t1, 0.0)};
        }
        case geo::CurveKind::Circle: {
            const auto& circle = static_cast<const geo::CircleCurve&>(*curve);
            return ofConic(curve, circle.frame().origin, circle.frame().x * circle.radius(),
                           circle.frame().y * circle.radius(), t0, t1, plane, tolerance);
        }
        case geo::CurveKind::Ellipse: {
            const auto& ellipse = static_cast<const geo::EllipseCurve&>(*curve);
            return ofConic(curve, ellipse.frame().origin, ellipse.frame().x * ellipse.majorRadius(),
                           ellipse.frame().y * ellipse.minorRadius(), t0, t1, plane, tolerance);
        }
        case geo::CurveKind::Nurbs:
            return ofSpline(curve, static_cast<const geo::NurbsCurve&>(*curve), t0, t1, plane,
                            tolerance);
        case geo::CurveKind::Intersection:
            return ofSpline(curve, *static_cast<const geo::IntersectionCurve&>(*curve).fit(), t0,
                            t1, plane, tolerance);
    }
    return {};
}

}  // namespace hz::model::exact
