#include "SketchSplines.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <optional>
#include <utility>

#include "ProfileCurves.h"
#include "exactboolean/Places.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

namespace {

using math::Vec2;
using math::Vec3;

/// How far apart two points of a spline may be that are one place.
constexpr double kSameEnd = 1e-6;
/// Of a spline's mean speed, how much it may change at a place where it goes on as it came, and
/// what is no speed at all.
constexpr double kSameSpeed = 1e-9;
constexpr double kNoSpeed = 1e-6;

Vec2 flat(const Vec3& p) {
    return {p.x, p.y};
}

/// A control point times its weight, and that.
struct Weighted {
    Vec2 at;
    double weight = 1.0;

    Weighted operator+(const Weighted& o) const { return {at + o.at, weight + o.weight}; }
    Weighted operator*(double by) const { return {at * by, weight * by}; }
};

/// A cubic B-spline.
struct Uniform {
    std::vector<Weighted> points;
    std::vector<double> knots;
};

Vec2 place(const Weighted& point) {
    return point.at / point.weight;
}

/// How far apart two of @p points may be that are one place.
double nearOf(const std::vector<Weighted>& points) {
    double length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += place(points[i]).distanceTo(place(points[i - 1]));
    }
    return std::min(kSameEnd, 1e-6 * length);
}

/// The uniform cubic B-spline of @p points. Where three of them are one place at an end, it runs
/// straight from there over its first span, but from a standstill, so that no way can be told
/// there. That span is as long a line gone along evenly here, at the speed that it ends with: a
/// third as long as the others. Its knot after is there twice.
Uniform uniformOf(std::vector<Weighted> points, bool isClosed) {
    const double near = nearOf(points);
    const auto isAt = [&](std::size_t i, std::size_t j) {
        return place(points[i]).distanceTo(place(points[j])) <= near;
    };
    const auto isThrice = [&](bool atEnd, std::size_t times) {
        const std::size_t last = points.size() - 1;
        for (std::size_t i = 1; i < times; ++i) {
            if (!(atEnd ? isAt(last, last - i) : isAt(0, i))) return false;
        }
        return true;
    };
    if (!isClosed) {  // four times is a stop of no length
        while (points.size() > 4 && isThrice(false, 4)) points.erase(points.begin());
        while (points.size() > 4 && isThrice(true, 4)) points.pop_back();
    }
    const std::size_t n = points.size();
    const bool isFirst = !isClosed && isThrice(false, 3), isLast = !isClosed && isThrice(true, 3);
    Uniform made;
    // The points of the first span, and the first of the next, as if the knots were 0, 1, 2 and on
    // from where the first span ends: for the last, the same counted back.
    const auto evenly = [](const Weighted& b, const Weighted& c, const Weighted& d) {
        const Weighted end = (b + c * 4.0 + d) * (1.0 / 6.0), way = (d + b * -1.0) * 0.5;
        return std::vector<Weighted>{end + way * (-1.0 / 3.0), end + way * (-2.0 / 9.0),
                                     end + way * (-1.0 / 9.0), c * (2.0 / 3.0) + d * (1.0 / 3.0)};
    };
    const auto knot = [](std::size_t i) { return static_cast<double>(i); };
    if (isFirst) {
        made.points = evenly(points[1], points[2], points[3]);
        made.knots = {4 - 1.0 / 3, 4 - 1.0 / 3, 4 - 1.0 / 3, 4 - 1.0 / 3, 4};
    } else {
        made.knots = {0, 1, 2, 3};
    }
    for (std::size_t i = isFirst ? 3 : 0; i + (isLast ? 3 : 0) < n; ++i) {
        made.points.push_back(points[i]);
    }
    for (std::size_t i = 4; i + 1 <= n; ++i) made.knots.push_back(knot(i));
    if (isLast) {
        std::vector<Weighted> last = evenly(points[n - 2], points[n - 3], points[n - 4]);
        made.points.insert(made.points.end(), last.rbegin(), last.rend());
        const double end = knot(n - 1) + 1.0 / 3.0;
        made.knots.insert(made.knots.end(), {knot(n - 1), end, end, end, end});
    } else {
        for (std::size_t i = n; i < n + 4; ++i) made.knots.push_back(knot(i));
    }
    return made;
}

/// The points of @p drawn, once more its first three where it is closed, each times its weight.
std::vector<Weighted> pointsOf(const draft::DraftSpline& drawn, const char* of) {
    const std::vector<Vec2>& given = drawn.controlPoints();
    if (!std::all_of(given.begin(), given.end(),
                     [](const Vec2& at) { return std::isfinite(at.x) && std::isfinite(at.y); })) {
        throw Refusal{std::string("a curve of the ") + of +
                      " has a place that is not a finite number"};
    }
    const std::size_t n = given.size();
    std::vector<Weighted> points;
    for (std::size_t i = 0; i < n + (drawn.closed() ? 3 : 0); ++i) {
        const double weight = i % n < drawn.weights().size() ? drawn.weights()[i % n] : 1.0;
        if (!(weight > 0.0 && std::isfinite(weight))) {
            throw Refusal{std::string("a spline of the ") + of +
                          " has a point with a weight that is not above zero"};
        }
        points.push_back({given[i % n] * weight, weight});
    }
    return points;
}

geo::NurbsCurve splineOf(const Uniform& uniform) {
    std::vector<Vec3> places;
    std::vector<double> weights;
    for (const Weighted& point : uniform.points) {
        const Vec2 at = place(point);
        places.emplace_back(at.x, at.y, 0.0);
        weights.push_back(point.weight);
    }
    return {std::move(places), std::move(weights), uniform.knots, 3};
}

geo::NurbsCurve lineBetween(const Vec2& from, const Vec2& to) {
    return {
        {Vec3(from.x, from.y, 0.0), Vec3(to.x, to.y, 0.0)}, {1.0, 1.0}, {0.0, 0.0, 1.0, 1.0}, 1};
}

/// The lines between the points of @p drawn; none unless it has too few for a uniform cubic.
std::vector<SplinePart> linesOf(const draft::DraftSpline& drawn, const std::string& source) {
    const std::vector<Vec2>& points = drawn.controlPoints();
    std::vector<SplinePart> lines;
    if (points.size() >= (drawn.closed() ? 3U : 4U)) return lines;
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        lines.push_back({lineBetween(points[i], points[i + 1]), source + "." + std::to_string(i)});
    }
    return lines;
}

/// The knots of @p curve inside its range where it is less than @p smooth times smooth by them.
std::vector<double> roughKnots(const geo::NurbsCurve& curve, int smooth) {
    const std::vector<double>& knots = curve.knots();
    std::vector<double> rough;
    double last = curve.tMin();
    for (const double knot : knots) {
        if (!(knot > last && knot < curve.tMax())) continue;
        last = knot;
        const auto times = std::count(knots.begin(), knots.end(), knot);
        if (curve.degree() - times < smooth) rough.push_back(knot);
    }
    return rough;
}

double meanSpeed(const geo::NurbsCurve& curve) {
    const auto& points = curve.controlPoints();
    double length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) length += points[i].distanceTo(points[i - 1]);
    return length / (curve.tMax() - curve.tMin());
}

/// Whether @p after goes on from the end of @p before as that came: that way, and as fast.
bool goesOn(const geo::NurbsCurve& before, const geo::NurbsCurve& after) {
    const Vec3 came = before.derivative(before.tMax()), goes = after.derivative(after.tMin());
    return (goes - came).length() <= kSameSpeed * std::max(meanSpeed(before), meanSpeed(after));
}

/// @p curve, clamped, in parts between its corners.
std::vector<geo::NurbsCurve> dividedAtCorners(const geo::NurbsCurve& curve) {
    const geo::NurbsCurve whole = curve.segment(curve.tMin(), curve.tMax());
    std::vector<geo::NurbsCurve> parts;
    double from = whole.tMin();
    std::vector<double> ends = roughKnots(whole, 1);
    ends.push_back(whole.tMax());
    for (std::size_t i = 0; i < ends.size(); ++i) {
        const bool isLast = i + 1 == ends.size();
        if (!isLast && whole.degree() > 1 &&
            goesOn(whole.segment(from, ends[i]), whole.segment(ends[i], ends[i + 1]))) {
            continue;
        }
        parts.push_back(whole.segment(from, ends[i]));
        from = ends[i];
    }
    return parts;
}

/// The points of @p drawn, a uniform cubic, in runs between its corners inside: where three of them
/// are one place it stops there, and goes on any way. The run before ends with the three, and the
/// run after starts with them. A closed one with such a place is open, from there round to it.
std::vector<std::vector<Weighted>> runsOf(std::vector<Weighted> points, bool& isClosed) {
    const double near = nearOf(points);
    const auto isThrice = [&](std::size_t i) {
        const Vec2 at = place(points[i]);
        return at.distanceTo(place(points[i + 1])) <= near &&
               at.distanceTo(place(points[i + 2])) <= near;
    };
    if (isClosed) {
        const std::size_t n = points.size() - 3;
        for (std::size_t i = 0; i < n; ++i) {
            if (!isThrice(i)) continue;
            points.resize(n);
            std::rotate(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(i),
                        points.end());
            for (std::size_t k = 0; k < 3; ++k) points.push_back(points[k]);
            isClosed = false;
            break;
        }
        if (isClosed) return {std::move(points)};
    }
    std::vector<std::vector<Weighted>> runs;
    std::size_t from = 0;
    for (std::size_t i = 1; i + 3 < points.size(); ++i) {
        // The first three that are one place after another one, and the last three of those.
        if (!isThrice(i) || (from == 0 && isThrice(0) && isThrice(i - 1))) continue;
        std::size_t last = i;
        while (last + 3 < points.size() && isThrice(last + 1)) ++last;
        if (last + 3 >= points.size()) break;  // where it ends
        const auto at = [&](std::size_t k) {
            return points.begin() + static_cast<std::ptrdiff_t>(k);
        };
        runs.emplace_back(at(from), at(i + 3));
        from = last;
        i = last;
    }
    runs.emplace_back(points.begin() + static_cast<std::ptrdiff_t>(from), points.end());
    return runs;
}

/// @p curve as the line that it is, where it goes straight on from its start to its end.
std::optional<geo::NurbsCurve> asLine(const geo::NurbsCurve& curve) {
    const auto& points = curve.controlPoints();
    const Vec2 from = flat(points.front()), to = flat(points.back());
    const double length = from.distanceTo(to);
    if (!(length > 0.0)) return std::nullopt;
    const Vec2 way = (to - from) / length;
    double last = 0.0;
    for (const Vec3& point : points) {
        const Vec2 by = flat(point) - from;
        const double along = way.dot(by);
        if (std::abs(way.cross(by)) > 1e-12 * length || along < last - 1e-12 * length) {
            return std::nullopt;
        }
        last = along;
    }
    return lineBetween(from, to);
}

/// Refuses @p curve where it comes to a stop.
void refuseStops(const geo::NurbsCurve& curve) {
    const double stopped = kNoSpeed * meanSpeed(curve);
    const auto speedAt = [&](double t) { return curve.derivative(t).length(); };
    std::vector<double> ends = {curve.tMin()};
    for (const double knot : curve.knots()) {
        if (knot > ends.back()) ends.push_back(knot);
    }
    constexpr int kPlaces = 16;
    std::vector<double> at;
    for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
        for (int k = 0; k < kPlaces; ++k) {
            at.push_back(ends[i] + (ends[i + 1] - ends[i]) * k / kPlaces);
        }
    }
    at.push_back(ends.back());
    std::vector<double> speeds;
    speeds.reserve(at.size());
    for (const double t : at) speeds.push_back(speedAt(t));
    for (std::size_t i = 0; i < at.size(); ++i) {
        if ((i > 0 && speeds[i - 1] < speeds[i]) ||
            (i + 1 < at.size() && speeds[i + 1] < speeds[i])) {
            continue;
        }
        // The least between its neighbours, by thirds.
        double lo = at[i > 0 ? i - 1 : 0], hi = at[std::min(i + 1, at.size() - 1)];
        for (int k = 0; k < 80 && speeds[i] > stopped; ++k) {
            const double one = lo + (hi - lo) / 3.0, other = hi - (hi - lo) / 3.0;
            (speedAt(one) < speedAt(other) ? hi : lo) = speedAt(one) < speedAt(other) ? other : one;
        }
        const double least = speeds[i] > stopped ? 0.5 * (lo + hi) : at[i];
        if (speedAt(least) > stopped) continue;
        throw Refusal{"a spline of the profile comes to a stop at " +
                      describePoint(flat(curve.evaluate(least)))};
    }
}

/// Adds where @p curve turns back along @p way between @p from and @p to.
void addTurns(const geo::NurbsCurve& curve, const Vec2& way, double from, double to, double slack,
              int halvings, int& last, std::vector<double>& turns) {
    // It goes no way along that which its control points do not.
    const geo::NurbsCurve part = curve.segment(from, to);
    const auto& points = part.controlPoints();
    int sign = 0;
    bool isOneWay = true;
    double lo = way.dot(flat(points.front())), hi = lo;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const double at = way.dot(flat(points[i]));
        const double step = at - way.dot(flat(points[i - 1]));
        lo = std::min(lo, at);
        hi = std::max(hi, at);
        if (std::abs(step) <= slack) continue;
        const int goes = step > 0.0 ? 1 : -1;
        isOneWay = isOneWay && (sign == 0 || sign == goes);
        sign = goes;
    }
    if (isOneWay) {
        if (sign == 0) return;
        if (last != 0 && last != sign) turns.push_back(from);
        last = sign;
        return;
    }
    const double middle = 0.5 * (from + to);
    // What comes after one as short as that says whether it turned back there.
    if (halvings == 0 || !(hi - lo > slack) || !(middle > from && middle < to)) return;
    addTurns(curve, way, from, middle, slack, halvings - 1, last, turns);
    addTurns(curve, way, middle, to, slack, halvings - 1, last, turns);
}

}  // namespace

std::vector<SplinePart> pathPartsOf(const draft::DraftSpline& drawn, const std::string& source) {
    std::vector<SplinePart> parts;
    if (drawn.hasKnots()) {
        const auto whole = drawn.curve();
        std::vector<double> ends = {whole->tMin()};
        for (const double knot : roughKnots(*whole, 2)) ends.push_back(knot);
        ends.push_back(whole->tMax());
        for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
            parts.push_back({whole->segment(ends[i], ends[i + 1]),
                             ends.size() == 2 ? source : source + "." + std::to_string(i)});
        }
        return parts;
    }
    parts = linesOf(drawn, source);
    if (parts.empty()) {
        parts.push_back({splineOf(uniformOf(pointsOf(drawn, "path"), drawn.closed())), source});
    }
    return parts;
}

std::vector<SplinePart> profilePartsOf(const draft::DraftSpline& drawn, const std::string& source) {
    std::vector<geo::NurbsCurve> curves;
    if (drawn.hasKnots()) {
        pointsOf(drawn, "profile");  // for their weights
        curves = dividedAtCorners(*drawn.curve());
    } else {
        std::vector<SplinePart> lines = linesOf(drawn, source);
        if (!lines.empty()) return lines;
        bool isClosed = drawn.closed();
        for (auto& run : runsOf(pointsOf(drawn, "profile"), isClosed)) {
            const geo::NurbsCurve one = splineOf(uniformOf(std::move(run), isClosed));
            curves.push_back(one.segment(one.tMin(), one.tMax()));
        }
    }
    if (curves.size() == 1) {
        const geo::NurbsCurve& one = curves.front();
        const bool comesBack =
            one.controlPoints().front().distanceTo(one.controlPoints().back()) <= kSameEnd;
        if (comesBack && !goesOn(one, one)) {
            const double middle = 0.5 * (one.tMin() + one.tMax());
            curves = {one.segment(one.tMin(), middle), one.segment(middle, one.tMax())};
        } else if (comesBack) {
            std::vector<Vec3> points = one.controlPoints();
            points.back() = points.front();
            curves = {{std::move(points), one.weights(), one.knots(), one.degree()}};
        }
    }
    std::vector<SplinePart> parts;
    for (std::size_t i = 0; i < curves.size(); ++i) {
        const std::string name = curves.size() == 1 ? source : source + "." + std::to_string(i);
        if (auto line = asLine(curves[i])) {
            parts.push_back({std::move(*line), name});
            continue;
        }
        refuseStops(curves[i]);
        parts.push_back({std::move(curves[i]), name});
    }
    return parts;
}

geo::NurbsCurve splineOf(const draft::DraftEllipse& drawn) {
    if (!drawn.isWhole()) {
        const auto pieces = static_cast<int>(std::ceil(drawn.sweep() / math::kHalfPi - 1e-9));
        const double half = drawn.sweep() / pieces / 2;
        std::vector<Vec3> points;
        std::vector<double> weights, knots = {0};
        for (int i = 0; i <= 2 * pieces; ++i) {
            // Between the ends of a parabola, the point where the ways from both of them meet.
            const Vec2 on = drawn.pointAt(drawn.start() + half * i) - drawn.center();
            const Vec2 at = drawn.center() + (i % 2 == 1 ? on / std::cos(half) : on);
            points.emplace_back(at.x, at.y, 0.0);
            weights.push_back(i % 2 == 1 ? std::cos(half) : 1.0);
            if (i % 2 == 0) {
                const int whole = i / 2;
                knots.insert(knots.end(), 2, whole);
            }
        }
        knots.push_back(pieces);
        return {std::move(points), std::move(weights), std::move(knots), 2};
    }
    const double c = std::cos(drawn.rotation()), s = std::sin(drawn.rotation());
    const Vec2 a = Vec2(c, s) * drawn.semiMajor(), b = Vec2(-s, c) * drawn.semiMinor();
    std::vector<Vec3> points;
    std::vector<double> weights;
    const std::vector<Vec2> corners = {{1, 0},   {1, 1},  {0, 1},  {-1, 1}, {-1, 0},
                                       {-1, -1}, {0, -1}, {1, -1}, {1, 0}};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2 at = drawn.center() + a * corners[i].x + b * corners[i].y;
        points.emplace_back(at.x, at.y, 0.0);
        weights.push_back(i % 2 == 1 ? std::sqrt(0.5) : 1.0);
    }
    return {std::move(points), std::move(weights), {0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4}, 2};
}

std::vector<double> turnsAlong(const geo::NurbsCurve& curve, const Vec2& way) {
    double reach = 0.0;
    for (const Vec3& point : curve.controlPoints()) {
        reach = std::max(reach, std::abs(way.dot(flat(point - curve.controlPoints().front()))));
    }
    std::vector<double> turns;
    int last = 0;
    constexpr int kMostHalvings = 48;
    addTurns(curve, way, curve.tMin(), curve.tMax(), 1e-15 * reach, kMostHalvings, last, turns);
    return turns;
}

geo::NurbsCurve roundOf(const geo::NurbsCurve& curve, double from, double to) {
    const double start = curve.tMin(), end = curve.tMax(), once = end - start;
    // What rounding leaves beside the start and the end is no part of its own: cut out, it would be
    // the whole curve again. Wider than what NurbsCurve::segment takes for a knot that is there.
    const double rounding = 4e-12 * once;
    if (from >= end - rounding) return roundOf(curve, std::max(from - once, start), to - once);
    if (from <= start + rounding) from = start;
    if (to <= end + rounding) return curve.segment(from, to >= end - rounding ? end : to);
    const geo::NurbsCurve one = curve.segment(from, end), other = curve.segment(start, to - once);
    // Clamped, each starts and ends at a point of its own; the two that meet are one.
    std::vector<Vec3> points = one.controlPoints();
    std::vector<double> weights = one.weights(), knots = one.knots();
    const double as = one.weights().back() / other.weights().front();
    for (std::size_t i = 1; i < other.controlPoints().size(); ++i) {
        points.push_back(other.controlPoints()[i]);
        weights.push_back(other.weights()[i] * as);
    }
    knots.pop_back();
    for (std::size_t i = static_cast<std::size_t>(curve.degree()) + 1; i < other.knots().size();
         ++i) {
        knots.push_back(other.knots()[i] + once);
    }
    return {std::move(points), std::move(weights), std::move(knots), curve.degree()};
}

geo::NurbsCurve fromZeroToOne(const geo::NurbsCurve& curve) {
    const double from = curve.tMin(), once = curve.tMax() - from;
    std::vector<double> knots = curve.knots();
    for (double& knot : knots) knot = (knot - from) / once;
    return {curve.controlPoints(), curve.weights(), std::move(knots), curve.degree()};
}

geo::NurbsCurve otherWay(const geo::NurbsCurve& curve) {
    const double both = curve.tMin() + curve.tMax();
    std::vector<Vec3> points(curve.controlPoints().rbegin(), curve.controlPoints().rend());
    std::vector<double> weights(curve.weights().rbegin(), curve.weights().rend());
    std::vector<double> knots(curve.knots().rbegin(), curve.knots().rend());
    for (double& knot : knots) knot = both - knot;
    return {std::move(points), std::move(weights), std::move(knots), curve.degree()};
}

geo::NurbsCurve endToEnd(const std::vector<geo::NurbsCurve>& parts) {
    int degree = 1;
    for (const geo::NurbsCurve& part : parts) degree = std::max(degree, part.degree());
    const auto order = static_cast<std::ptrdiff_t>(degree) + 1;
    std::vector<Vec3> points;
    std::vector<double> weights;
    std::vector<double> knots;
    Vec3 speed;  // at the end of the last part
    for (geo::NurbsCurve part : parts) {
        while (part.degree() < degree) part = part.elevateDegree();
        const Vec3 starts = part.derivative(part.tMin());
        const Vec3 ends = part.derivative(part.tMax());
        if (points.empty()) {
            points = part.controlPoints();
            weights = part.weights();
            knots = part.knots();
            speed = ends;
            continue;
        }
        // One that sets off the way the last one went is run through as fast.
        double stretch = 1.0;
        const double was = speed.length();
        const double now = starts.length();
        if (was > 0.0 && now > 0.0 && speed.dot(starts) > (1.0 - 1e-12) * was * now) {
            stretch = now / was;
        }
        const double weight = weights.back() / part.weights().front();
        const double from = knots.back();
        knots.pop_back();
        for (auto knot = part.knots().begin() + order; knot != part.knots().end(); ++knot) {
            knots.push_back(from + (*knot - part.tMin()) * stretch);
        }
        points.insert(points.end(), part.controlPoints().begin() + 1, part.controlPoints().end());
        weights.reserve(points.size());
        for (std::size_t i = 1; i < part.weights().size(); ++i) {
            weights.push_back(part.weights()[i] * weight);
        }
        speed = ends / stretch;
    }
    return {std::move(points), std::move(weights), std::move(knots), degree};
}

}  // namespace hz::model::exact
