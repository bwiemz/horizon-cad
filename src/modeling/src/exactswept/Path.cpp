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
#include "../SketchSplines.h"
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

/// Thrown where a curve has a place that is not a finite number.
struct NotFinite {};

PathCurve spline(std::vector<Vec3> points, std::vector<double> weights, std::vector<double> knots,
                 int degree, std::string source) {
    for (const Vec3& point : points) {
        if (!isFinite(flat(point))) throw NotFinite{};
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

/// @p part of a spline.
PathCurve curveOf(const SplinePart& part) {
    const std::vector<Vec3>& points = part.curve.controlPoints();
    if (part.curve.degree() == 1) {
        return line(flat(points.front()), flat(points.back()), part.source);
    }
    return spline(points, part.curve.weights(), part.curve.knots(), part.curve.degree(),
                  part.source);
}

/// The curves of @p drawn.
std::vector<PathCurve> curvesOf(const draft::DraftSpline& drawn, const std::string& source) {
    std::vector<PathCurve> curves;
    for (const SplinePart& part : pathPartsOf(drawn, source)) curves.push_back(curveOf(part));
    if (drawn.closed() && curves.back().kind == PathCurve::Kind::Spline) {
        curves.back().to = curves.back().from;
    }
    return curves;
}

/// What is drawn of @p drawn, a whole one from an end of its long axis on.
PathCurve curveOf(const draft::DraftEllipse& drawn, const std::string& source) {
    PathCurve curve = curveOf(SplinePart{splineOf(drawn), source});
    if (drawn.isWhole()) curve.to = curve.from;
    return curve;
}

/// The curves of @p entities that are longer than a place, as they are drawn.
std::vector<PathCurve> drawnBy(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities,
                               const PathWords& words) {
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
            throw Refusal{words.path + " has " + kindOf(one) + " in it; " + words.follows +
                          " lines, arcs, polylines and splines"};
        }
    }
    for (const PathCurve& curve : curves) {
        if (!isFinite(curve.from) || !isFinite(curve.to) || !isFinite(curve.at(0.5))) {
            throw NotFinite{};
        }
    }
    curves.erase(
        std::remove_if(curves.begin(), curves.end(),
                       [](const PathCurve& curve) { return !(curve.length() > kSketchJoin); }),
        curves.end());
    if (curves.empty()) throw Refusal{words.path + " has no length"};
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
PathCurve drawnTo(PathCurve curve, const Vec2& from, const Vec2& to, const PathWords& words) {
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
        throw Refusal{words.path + " misses itself by " + number((curve.from - from).length()) +
                      " at " + describePoint(from) +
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

namespace {

/// The chains that some curves are in: first those that are open, each from an end of it that is
/// alone, and then the closed ones.
class Chains {
public:
    Chains(std::vector<PathCurve> drawn, const PathWords& words)
        : m_drawn(std::move(drawn)), m_words(words), m_isIn(m_drawn.size(), false) {
        Ends ends(m_drawn);
        for (std::size_t end = 0; end < 2 * m_drawn.size(); ++end) {
            if (ends.with(end).size() > 2) {
                throw Refusal{m_words.path + " branches at " + describePoint(at(end)) + ", where " +
                              std::to_string(ends.with(end).size()) + " ends of its curves meet"};
            }
        }
        for (std::size_t end = 0; end < 2 * m_drawn.size(); ++end) {
            if (ends.with(end).size() == 1 && !m_isIn[end / 2]) follow(end, ends);
        }
        m_open = m_chains.size();
        for (std::size_t curve = 0; curve < m_drawn.size(); ++curve) {
            if (!m_isIn[curve]) follow(2 * curve, ends);
        }
    }

    std::size_t count() const { return m_chains.size(); }
    std::size_t open() const { return m_open; }
    /// Where the chain @p which starts, and where it ends.
    Vec2 startOf(std::size_t which) const { return at(m_chains[which].front()); }
    Vec2 endOf(std::size_t which) const { return at(m_chains[which].back() ^ 1U); }

    Path pathOf(std::size_t which) const {
        const std::vector<std::size_t>& chain = m_chains[which];
        const std::size_t n = chain.size();
        Path path;
        path.isClosed = which >= m_open;
        for (const std::size_t end : chain) {
            path.curves.push_back(end % 2 == 0 ? m_drawn[end / 2] : m_drawn[end / 2].back());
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
            path.curves[i] = drawnTo(std::move(path.curves[i]), places[i], places[i + 1], m_words);
        }
        return path;
    }

private:
    Vec2 at(std::size_t end) const {
        return end % 2 == 0 ? m_drawn[end / 2].from : m_drawn[end / 2].to;
    }

    /// The chain from the end @p start on, as the end that each curve is entered by.
    void follow(std::size_t start, Ends& ends) {
        std::vector<std::size_t>& chain = m_chains.emplace_back();
        for (std::size_t end = start; !m_isIn[end / 2];) {
            m_isIn[end / 2] = true;
            chain.push_back(end);
            const std::vector<std::size_t>& next = ends.with(end ^ 1U);
            if (next.size() == 2) end = next[0] == (end ^ 1U) ? next[1] : next[0];
        }
    }

    std::vector<PathCurve> m_drawn;
    const PathWords& m_words;
    std::vector<bool> m_isIn;
    std::vector<std::vector<std::size_t>> m_chains;
    std::size_t m_open = 0;
};

Chains chainsOf(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities,
                const PathWords& words) {
    try {
        return {drawnBy(entities, words), words};
    } catch (const NotFinite&) {
        throw Refusal{"a curve of " + words.path + " has a place that is not a finite number"};
    }
}

}  // namespace

Path readPath(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities) {
    static const PathWords kWords{"the path", "a sweep follows"};
    const Chains chains = chainsOf(entities, kWords);
    if (chains.count() > 1 && chains.open() < 2) {
        throw Refusal{"the path has a second outline beside it, at " +
                      describePoint(chains.startOf(1))};
    }
    if (chains.count() > 1) {
        double least = std::numeric_limits<double>::infinity();
        Vec2 a, b;
        for (std::size_t i = 0; i < chains.open(); ++i) {
            for (std::size_t j = i + 1; j < chains.open(); ++j) {
                for (const Vec2& one : {chains.startOf(i), chains.endOf(i)}) {
                    for (const Vec2& other : {chains.startOf(j), chains.endOf(j)}) {
                        const double gap = one.distanceTo(other);
                        if (gap >= least) continue;
                        least = gap;
                        a = one;
                        b = other;
                    }
                }
            }
        }
        const std::string start = describePoint(a), end = describePoint(b);
        throw Refusal{"the path is not in one piece: there is a gap of " + number(least) +
                      (start == end ? " at " + start : " from " + start + " to " + end)};
    }
    return chains.pathOf(0);
}

std::vector<Path> readPaths(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities,
                            const PathWords& words) {
    const Chains chains = chainsOf(entities, words);
    std::vector<Path> paths;
    for (std::size_t i = 0; i < chains.count(); ++i) paths.push_back(chains.pathOf(i));
    return paths;
}

}  // namespace hz::model::exact
