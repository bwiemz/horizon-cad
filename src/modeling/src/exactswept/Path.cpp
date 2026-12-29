#include "Path.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <utility>

#include "../ProfileCurves.h"
#include "../exactboolean/Places.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

namespace {

using math::Vec2;
using math::Vec3;

Vec2 flat(const Vec3& p) {
    return {p.x, p.y};
}

bool isFinite(const Vec2& p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

std::string number(double value) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out.precision(6);
    out << value;
    return out.str();
}

/// @p v turned as the complex number @p by turns and stretches.
Vec2 times(const Vec2& v, const Vec2& by) {
    return {v.x * by.x - v.y * by.y, v.x * by.y + v.y * by.x};
}

PathCurve line(const Vec2& from, const Vec2& to, std::string source) {
    PathCurve curve;
    curve.source = std::move(source);
    curve.from = from;
    curve.to = to;
    return curve;
}

PathCurve arc(const Vec2& middle, double radius, double first, double turn, std::string source) {
    PathCurve curve;
    curve.kind = PathCurve::Kind::Arc;
    curve.source = std::move(source);
    curve.middle = middle;
    curve.radius = radius;
    curve.first = first;
    curve.turn = turn;
    curve.from = curve.at(0.0);
    curve.to = std::abs(turn) == math::kTwoPi ? curve.from : curve.at(1.0);
    return curve;
}

constexpr const char* kNotFinite = "a curve of the path has a place that is not a finite number";

PathCurve spline(std::vector<Vec3> points, std::vector<double> weights, std::vector<double> knots,
                 int degree, std::string source) {
    for (const Vec3& point : points) {
        if (!isFinite(flat(point))) throw Refusal{kNotFinite};
    }
    PathCurve curve;
    curve.kind = PathCurve::Kind::Spline;
    curve.source = std::move(source);
    curve.spline = std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights),
                                                     std::move(knots), degree);
    curve.enters = curve.spline->tMin();
    curve.leaves = curve.spline->tMax();
    curve.from = curve.at(0.0);
    curve.to = curve.at(1.0);
    return curve;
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

/// The uniform cubic B-spline of @p points. Where three of them are one place at an end, it runs
/// straight from there over its first span, but from a standstill, so that no way can be told
/// there. That span is as long a line gone along evenly here, at the speed that it ends with: a
/// third as long as the others. Its knot after is there twice.
Uniform uniformOf(std::vector<Weighted> points, bool isClosed) {
    const auto place = [](const Weighted& point) { return point.at / point.weight; };
    double length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += place(points[i]).distanceTo(place(points[i - 1]));
    }
    const double near = std::min(kSketchJoin, 1e-6 * length);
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

/// The parts of @p drawn, a B-spline on knots of its own, between the places where it is less than
/// twice smooth: it may turn there.
std::vector<PathCurve> smoothPartsOf(const draft::DraftSpline& drawn, const std::string& source) {
    const auto whole = drawn.curve();
    const std::vector<double>& knots = whole->knots();
    std::vector<double> ends = {whole->tMin()};
    for (std::size_t i = 0; i < knots.size(); ++i) {
        if (!(knots[i] > ends.back() && knots[i] < whole->tMax())) continue;
        const auto times = std::count(knots.begin(), knots.end(), knots[i]);
        if (whole->degree() - times < 2) ends.push_back(knots[i]);
    }
    ends.push_back(whole->tMax());
    std::vector<PathCurve> curves;
    for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
        const geo::NurbsCurve part = whole->segment(ends[i], ends[i + 1]);
        const std::string name = ends.size() == 2 ? source : source + "." + std::to_string(i);
        if (part.degree() == 1) {
            curves.push_back(
                line(flat(part.controlPoints().front()), flat(part.controlPoints().back()), name));
        } else {
            curves.push_back(
                spline(part.controlPoints(), part.weights(), part.knots(), part.degree(), name));
        }
    }
    return curves;
}

/// The curves of @p drawn: the B-spline that DraftSpline::evaluate() runs along, uniform and cubic,
/// or where it has too few points for one the lines between them.
std::vector<PathCurve> curvesOf(const draft::DraftSpline& drawn, const std::string& source) {
    if (drawn.hasKnots()) return smoothPartsOf(drawn, source);
    const std::vector<Vec2>& given = drawn.controlPoints();
    const std::size_t n = given.size();
    std::vector<PathCurve> curves;
    if (n < (drawn.closed() ? 3U : 4U)) {
        for (std::size_t i = 0; i + 1 < n; ++i) {
            curves.push_back(line(given[i], given[i + 1], source + "." + std::to_string(i)));
        }
        return curves;
    }
    std::vector<Weighted> points;
    for (std::size_t i = 0; i < n + (drawn.closed() ? 3 : 0); ++i) {
        const double weight = i % n < drawn.weights().size() ? drawn.weights()[i % n] : 1.0;
        if (!(weight > 0.0 && std::isfinite(weight))) {
            throw Refusal{"a spline of the path has a point with a weight that is not above zero"};
        }
        points.push_back({given[i % n] * weight, weight});
    }
    Uniform uniform = uniformOf(std::move(points), drawn.closed());
    std::vector<Vec3> places;
    std::vector<double> weights;
    for (const Weighted& point : uniform.points) {
        const Vec2 at = point.at / point.weight;
        places.emplace_back(at.x, at.y, 0.0);
        weights.push_back(point.weight);
    }
    curves.push_back(
        spline(std::move(places), std::move(weights), std::move(uniform.knots), 3, source));
    if (drawn.closed()) curves.back().to = curves.back().from;
    return curves;
}

/// What is drawn of @p drawn, a whole one from an end of its long axis on, as parabolas of a
/// quarter turn at most, all of one length: that makes it as smooth from one to the next as it is
/// along them.
PathCurve curveOf(const draft::DraftEllipse& drawn, const std::string& source) {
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
        return spline(std::move(points), std::move(weights), std::move(knots), 2, source);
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
    PathCurve curve = spline(std::move(points), std::move(weights),
                             {0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4}, 2, source);
    curve.to = curve.from;
    return curve;
}

/// The curves of @p entities that are longer than a place, as they are drawn.
std::vector<PathCurve> drawnBy(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities) {
    const Curves shape = asCurves(shapeOf(entities));
    std::vector<PathCurve> curves;
    for (std::size_t i = 0; i < shape.curves.size(); ++i) {
        const draft::DraftEntity& one = *shape.curves[i];
        const std::string& source = shape.sources[i];
        if (const auto* straight = dynamic_cast<const draft::DraftLine*>(&one)) {
            curves.push_back(line(straight->start(), straight->end(), source));
        } else if (const auto* round = dynamic_cast<const draft::DraftArc*>(&one)) {
            curves.push_back(arc(round->center(), round->radius(), round->startAngle(),
                                 round->sweepAngle(), source));
            curves.back().from = round->startPoint();
            curves.back().to = round->endPoint();
        } else if (const auto* circle = dynamic_cast<const draft::DraftCircle*>(&one)) {
            curves.push_back(arc(circle->center(), circle->radius(), 0.0, math::kTwoPi, source));
        } else if (const auto* ellipse = dynamic_cast<const draft::DraftEllipse*>(&one)) {
            curves.push_back(curveOf(*ellipse, source));
        } else if (const auto* freeform = dynamic_cast<const draft::DraftSpline*>(&one)) {
            for (PathCurve& curve : curvesOf(*freeform, source)) curves.push_back(std::move(curve));
        } else {
            throw Refusal{std::string("the path has ") + kindOf(one) +
                          " in it; a sweep follows lines, arcs, polylines and splines"};
        }
    }
    for (const PathCurve& curve : curves) {
        if (!isFinite(curve.from) || !isFinite(curve.to) || !isFinite(curve.at(0.5))) {
            throw Refusal{kNotFinite};
        }
    }
    curves.erase(
        std::remove_if(curves.begin(), curves.end(),
                       [](const PathCurve& curve) { return !(curve.length() > kSketchJoin); }),
        curves.end());
    if (curves.empty()) throw Refusal{"the path has no length"};
    return curves;
}

/// The places where the ends of some curves are, each place once.
class Ends {
public:
    explicit Ends(const std::vector<PathCurve>& curves) : m_of(2 * curves.size()) {
        std::vector<std::size_t> order(m_of.size());
        std::iota(order.begin(), order.end(), 0U);
        std::iota(m_of.begin(), m_of.end(), 0U);
        const auto at = [&](std::size_t end) {
            return end % 2 == 0 ? curves[end / 2].from : curves[end / 2].to;
        };
        std::stable_sort(order.begin(), order.end(),
                         [&](std::size_t a, std::size_t b) { return at(a).x < at(b).x; });
        for (std::size_t i = 0; i < order.size(); ++i) {
            for (std::size_t j = i + 1; j < order.size(); ++j) {
                if (at(order[j]).x - at(order[i]).x > kSketchJoin) break;
                if (at(order[i]).distanceTo(at(order[j])) <= kSketchJoin) {
                    m_of[rootOf(order[i])] = rootOf(order[j]);
                }
            }
        }
        m_ends.resize(m_of.size());
        for (std::size_t end = 0; end < m_of.size(); ++end) m_ends[rootOf(end)].push_back(end);
    }

    /// The ends at the place of @p end: of the curve i, 2 i is where it is drawn from and 2 i + 1
    /// where to.
    const std::vector<std::size_t>& with(std::size_t end) { return m_ends[rootOf(end)]; }

private:
    std::size_t rootOf(std::size_t end) {
        while (m_of[end] != end) end = m_of[end] = m_of[m_of[end]];
        return end;
    }

    std::vector<std::size_t> m_of;
    std::vector<std::vector<std::size_t>> m_ends;
};

/// @p curve turned and stretched by what little it takes to run from @p from to @p to.
PathCurve drawnTo(PathCurve curve, const Vec2& from, const Vec2& to) {
    const Vec2 was = curve.to - curve.from, is = to - from;
    const bool isSame = curve.from.distanceTo(from) == 0.0 && curve.to.distanceTo(to) == 0.0;
    if (isSame || curve.kind == PathCurve::Kind::Line) {
        curve.from = from;
        curve.to = to;
        return curve;
    }
    // One that ends where it starts is moved there.
    const bool isRound = was.length() <= kSketchJoin;
    const Vec2 by = isRound ? Vec2(1.0, 0.0) : times(is, {was.x, -was.y}) / was.lengthSquared();
    if ((by - Vec2(1.0, 0.0)).length() * curve.length() > 10.0 * kSketchJoin) {
        throw Refusal{"the path misses itself by " + number((curve.from - from).length()) + " at " +
                      describePoint(from) +
                      ", next to a curve whose ends are too near one another to be drawn there"};
    }
    const auto moved = [&](const Vec2& at) { return from + times(at - curve.from, by); };
    if (curve.kind == PathCurve::Kind::Arc) {
        curve.middle = moved(curve.middle);
        curve.radius *= by.length();
        curve.first += std::atan2(by.y, by.x);
        if (isRound) curve.turn = std::copysign(math::kTwoPi, curve.turn);
    } else {
        std::vector<Vec3> points;
        for (const Vec3& at : curve.spline->controlPoints()) {
            const Vec2 there = moved(flat(at));
            points.emplace_back(there.x, there.y, 0.0);
        }
        curve.spline =
            std::make_shared<geo::NurbsCurve>(std::move(points), curve.spline->weights(),
                                              curve.spline->knots(), curve.spline->degree());
    }
    curve.from = from;
    curve.to = to;
    return curve;
}

}  // namespace

Vec2 PathCurve::at(double along) const {
    switch (kind) {
        case Kind::Line:
            return from + (to - from) * along;
        case Kind::Arc: {
            const double angle = first + turn * along;
            return middle + Vec2(std::cos(angle), std::sin(angle)) * radius;
        }
        case Kind::Spline:
            break;
    }
    return flat(spline->evaluate(enters + (leaves - enters) * along));
}

Vec2 PathCurve::way(double along) const {
    Vec2 way;
    switch (kind) {
        case Kind::Line:
            way = to - from;
            break;
        case Kind::Arc: {
            const double angle = first + turn * along;
            way = Vec2(-std::sin(angle), std::cos(angle)) * (turn < 0.0 ? -1.0 : 1.0);
            break;
        }
        case Kind::Spline:
            way = flat(spline->derivative(enters + (leaves - enters) * along)) * (leaves - enters);
            break;
    }
    const double length = way.length();
    return length > 0.0 ? way / length : Vec2();
}

double PathCurve::length() const {
    if (kind == Kind::Line) return from.distanceTo(to);
    if (kind == Kind::Arc) return radius * std::abs(turn);
    // Gauss's rule of five points over each span of the spline.
    constexpr double kAt[] = {0.0, 0.5384693101056831, 0.9061798459386640};
    constexpr double kWeight[] = {0.5688888888888889, 0.4786286704993665, 0.2369268850561891};
    const double lo = std::min(enters, leaves), hi = std::max(enters, leaves);
    double sum = 0.0, before = lo;
    const auto speed = [&](double t) { return spline->derivative(t).length(); };
    const auto add = [&](double from, double to) {
        const double mid = 0.5 * (from + to), half = 0.5 * (to - from);
        sum += half * kWeight[0] * speed(mid);
        for (int i = 1; i < 3; ++i) {
            sum += half * kWeight[i] * (speed(mid - half * kAt[i]) + speed(mid + half * kAt[i]));
        }
    };
    for (const double knot : spline->knots()) {
        const double next = std::min(knot, hi);
        if (next > before) add(before, next);
        before = std::max(before, next);
    }
    if (hi > before) add(before, hi);
    return sum;
}

PathCurve PathCurve::back() const {
    PathCurve other = *this;
    std::swap(other.from, other.to);
    std::swap(other.enters, other.leaves);
    other.first = first + turn;
    other.turn = -turn;
    return other;
}

Path readPath(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities) {
    const std::vector<PathCurve> drawn = drawnBy(entities);
    const std::size_t n = drawn.size();
    Ends ends(drawn);
    const auto at = [&](std::size_t end) {
        return end % 2 == 0 ? drawn[end / 2].from : drawn[end / 2].to;
    };
    for (std::size_t end = 0; end < 2 * n; ++end) {
        if (ends.with(end).size() > 2) {
            throw Refusal{"the path branches at " + describePoint(at(end)) + ", where " +
                          std::to_string(ends.with(end).size()) + " ends of its curves meet"};
        }
    }

    // From an end that is alone, if there is one, and on to the last.
    std::vector<bool> isIn(n, false);
    const auto from = [&](std::size_t start) {
        std::vector<std::size_t> chain;  // the end that each curve is entered by
        for (std::size_t end = start; !isIn[end / 2];) {
            isIn[end / 2] = true;
            chain.push_back(end);
            const std::vector<std::size_t>& next = ends.with(end ^ 1U);
            if (next.size() == 2) end = next[0] == (end ^ 1U) ? next[1] : next[0];
        }
        return chain;
    };
    std::vector<std::vector<std::size_t>> chains;
    for (std::size_t end = 0; end < 2 * n; ++end) {
        if (ends.with(end).size() == 1 && !isIn[end / 2]) chains.push_back(from(end));
    }
    const std::size_t open = chains.size();
    for (std::size_t curve = 0; curve < n; ++curve) {
        if (!isIn[curve]) chains.push_back(from(2 * curve));
    }
    if (chains.size() > 1 && open < 2) {
        throw Refusal{"the path has a second outline beside it, at " +
                      describePoint(at(chains[1].front()))};
    }
    if (chains.size() > 1) {
        double least = std::numeric_limits<double>::infinity();
        Vec2 a, b;
        for (std::size_t i = 0; i < open; ++i) {
            for (std::size_t j = i + 1; j < open; ++j) {
                for (const std::size_t one : {chains[i].front(), chains[i].back() ^ 1U}) {
                    for (const std::size_t other : {chains[j].front(), chains[j].back() ^ 1U}) {
                        const double gap = at(one).distanceTo(at(other));
                        if (gap >= least) continue;
                        least = gap;
                        a = at(one);
                        b = at(other);
                    }
                }
            }
        }
        const std::string start = describePoint(a), end = describePoint(b);
        throw Refusal{"the path is not in one piece: there is a gap of " + number(least) +
                      (start == end ? " at " + start : " from " + start + " to " + end)};
    }

    Path path;
    path.isClosed = open == 0;
    for (const std::size_t end : chains.front()) {
        path.curves.push_back(end % 2 == 0 ? drawn[end / 2] : drawn[end / 2].back());
    }
    // Two ends that are one place are drawn to the middle between them.
    std::vector<Vec2> places;
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& starts = path.curves[i].from;
        if (i == 0 && !path.isClosed) {
            places.push_back(starts);
            continue;
        }
        const Vec2& ended = path.curves[(i + n - 1) % n].to;
        places.push_back(starts.distanceTo(ended) == 0.0 ? starts : (starts + ended) * 0.5);
    }
    places.push_back(path.isClosed ? places.front() : path.curves.back().to);
    for (std::size_t i = 0; i < n; ++i) {
        path.curves[i] = drawnTo(std::move(path.curves[i]), places[i], places[i + 1]);
    }
    return path;
}

}  // namespace hz::model::exact
