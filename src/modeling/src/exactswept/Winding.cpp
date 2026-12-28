#include "Winding.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <utility>

#include "../ProfileCurves.h"
#include "../exactboolean/Places.h"
#include "../exactboolean/Work.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

constexpr int kDegree = 5;
/// The most spans of a fit, and how often one between two of the spline's knots is halved.
constexpr std::size_t kMostSpans = 4096;
constexpr int kMostHalvings = 12;
/// Of a spline's mean speed, what is no speed at all: it stops there, or turns on the spot.
constexpr double kStopped = 1e-6;

Vec2 leftOf(const Vec2& way) {
    return {-way.y, way.x};
}

Vec2 flat(const Vec3& v) {
    return {v.x, v.y};
}

/// The stretch of a path's spline between two of its knots, over which it is one polynomial, or
/// one over another.
class Smooth {
public:
    Smooth(const PathCurve& curve, double from, double to)
        : m_from(from),
          m_to(to),
          m_enters(curve.enters),
          m_by(curve.leaves - curve.enters),
          m_curve(curve.spline->segment(paramAt(from), paramAt(to))) {}

    double from() const { return m_from; }
    double to() const { return m_to; }

    Jet at(double along) const {
        const double held = std::clamp(along, m_from, m_to);
        const double t = std::clamp(paramAt(held), m_curve.tMin(), m_curve.tMax());
        Jet jet;
        jet.at = flat(m_curve.evaluate(t));
        jet.d1 = flat(m_curve.derivative(t, 1)) * m_by;
        jet.d2 = flat(m_curve.derivative(t, 2)) * (m_by * m_by);
        jet.d3 = flat(m_curve.derivative(t, 3)) * (m_by * m_by * m_by);
        return along == held ? jet : jet.on(along - held);
    }

private:
    double paramAt(double along) const { return m_enters + m_by * along; }

    double m_from, m_to;
    double m_enters, m_by;
    geo::NurbsCurve m_curve;
};

/// @p curve between each two of its knots, in the path's order.
std::vector<Smooth> smoothsOf(const PathCurve& curve) {
    const double by = curve.leaves - curve.enters;
    std::vector<double> ends = {0.0, 1.0};
    constexpr double kSame = 1e-9;  // a stretch that short is of its neighbour
    for (const double knot : curve.spline->knots()) {
        const double along = (knot - curve.enters) / by;
        if (along > kSame && along < 1.0 - kSame) ends.push_back(along);
    }
    std::sort(ends.begin(), ends.end());
    ends.erase(std::unique(ends.begin(), ends.end()), ends.end());
    std::vector<Smooth> all;
    all.reserve(ends.size() - 1);
    for (std::size_t i = 0; i + 1 < ends.size(); ++i) all.emplace_back(curve, ends[i], ends[i + 1]);
    return all;
}

/// A place on a path and the way to its left there, with two derivatives of each.
struct Beside {
    std::array<Vec2, 3> at, left;
};

/// Nothing where the path does not go on there.
std::optional<Beside> besideOf(const Jet& jet, double stopped) {
    const double speed = jet.d1.length();
    if (!(speed > stopped)) return std::nullopt;
    const double square = speed * speed;
    const Vec2 way = jet.d1 / speed, left = leftOf(way);
    // How fast it turns, and how that goes.
    const double turns = jet.d1.cross(jet.d2) / square;
    const double more = (jet.d1.cross(jet.d3) - 2.0 * turns * jet.d1.dot(jet.d2)) / square;
    return Beside{{jet.at, jet.d1, jet.d2},
                  {left, way * -turns, way * -more - left * (turns * turns)}};
}

/// A knot of a fit, and what is right before it and right after it.
struct Tie {
    double at = 0.0;
    int times = 0;
    Beside before, after;
};

/// The value at the part @p part of the way from @p from to @p to, @p length on, of the polynomial
/// of degree 5 that has both their derivatives.
Vec2 between(const std::array<Vec2, 3>& from, const std::array<Vec2, 3>& to, double length,
             double part) {
    const double square = length * length;
    const std::array<Vec2, 6> points = {
        from[0],
        from[0] + from[1] * (length / 5.0),
        from[0] + from[1] * (2.0 * length / 5.0) + from[2] * (square / 20.0),
        to[0] - to[1] * (2.0 * length / 5.0) + to[2] * (square / 20.0),
        to[0] - to[1] * (length / 5.0),
        to[0]};
    constexpr std::array<double, 6> kTimes = {1, 5, 10, 10, 5, 1};
    Vec2 sum;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto k = static_cast<int>(i);
        sum = sum + points[i] * (kTimes[i] * std::pow(part, k) * std::pow(1.0 - part, 5 - k));
    }
    return sum;
}

/// The control point of a B-spline of degree 5 whose knots @p knots are those inside its function:
/// at least three of them are @p tie, whose @p values say how it goes there, before and after.
Vec2 controlPoint(const double* knots, double tie, const std::array<Vec2, 3>& before,
                  const std::array<Vec2, 3>& after) {
    // The polar form at those knots, from the derivatives at the tie.
    std::array<double, 2> off{};
    std::size_t count = 0;
    for (int i = 0; i < kDegree; ++i) {
        if (knots[i] != tie && count < off.size()) off[count++] = knots[i] - tie;
    }
    const std::array<Vec2, 3>& value = off[0] < 0.0 ? before : after;
    return value[0] + value[1] * ((off[0] + off[1]) / 5.0) + value[2] * (off[0] * off[1] / 20.0);
}

bool isSame(const Vec2& a, const Vec2& b, double size) {
    return a.distanceTo(b) <= 1e-9 * size;
}

}  // namespace

Jet Jet::on(double by) const {
    Jet there;
    there.at = at + d1 * by + d2 * (by * by / 2.0) + d3 * (by * by * by / 6.0);
    there.d1 = d1 + d2 * by + d3 * (by * by / 2.0);
    there.d2 = d2 + d3 * by;
    there.d3 = d3;
    return there;
}

Jet jetAt(const PathCurve& curve, double along) {
    const double held = std::clamp(along, 0.0, 1.0), by = curve.leaves - curve.enters;
    const double t = held == 1.0 ? curve.leaves : curve.enters + by * held;
    Jet jet;
    jet.at = flat(curve.spline->evaluate(t));
    jet.d1 = flat(curve.spline->derivative(t, 1)) * by;
    jet.d2 = flat(curve.spline->derivative(t, 2)) * (by * by);
    if (along == held) return jet;
    jet.d3 = flat(curve.spline->derivative(t, 3)) * (by * by * by);
    return jet.on(along - held);
}

double bendBeside(const Jet& jet, double left) {
    const auto beside = besideOf(jet, 0.0);
    if (!beside) return std::numeric_limits<double>::infinity();
    const double speed = (beside->at[1] + beside->left[1] * left).length();
    return (beside->at[2] + beside->left[2] * left).length() / (speed * speed);
}

std::optional<Tightest> tooTight(const PathCurve& curve, double least, double most, double near) {
    // How far the profile goes to the middle of the turn, of all the way: no room at 1.
    const auto bendAt = [](const Jet& jet) {
        const double speed = jet.d1.length();
        return speed > 0.0 ? jet.d1.cross(jet.d2) / (speed * speed * speed) : 0.0;
    };
    const auto fullAt = [&](const Jet& jet) {
        const double bend = bendAt(jet);
        return std::max({bend * (most + near), bend * (least - near), 0.0});
    };
    constexpr int kSteps = 24;
    double worst = 1.0;
    std::optional<Jet> found;
    for (const Smooth& smooth : smoothsOf(curve)) {
        stopIfCancelled();
        const double step = (smooth.to() - smooth.from()) / kSteps;
        std::array<double, kSteps + 1> full{};
        for (int i = 0; i <= kSteps; ++i) {
            full[static_cast<std::size_t>(i)] = fullAt(smooth.at(smooth.from() + step * i));
        }
        for (int i = 0; i <= kSteps; ++i) {
            const auto k = static_cast<std::size_t>(i);
            // Only where it may come to that between two of them.
            if (full[k] < 0.5 || (i > 0 && full[k - 1] > full[k]) ||
                (i < kSteps && full[k + 1] > full[k])) {
                continue;
            }
            double from = smooth.from() + step * std::max(i - 1, 0);
            double to = smooth.from() + step * std::min(i + 1, kSteps);
            for (int round = 0; round < 60; ++round) {
                const double third = (to - from) / 3.0;
                const bool isLater =
                    fullAt(smooth.at(from + third)) < fullAt(smooth.at(to - third));
                (isLater ? from : to) = isLater ? from + third : to - third;
            }
            const Jet at = smooth.at(0.5 * (from + to));
            if (fullAt(at) < worst) continue;
            worst = fullAt(at);
            found = at;
        }
    }
    if (!found) return std::nullopt;
    const double bend = bendAt(*found);
    return Tightest{found->at, 1.0 / std::abs(bend), bend > 0.0 ? most : -least};
}

Winding::Winding(const PathCurve& curve, const draft::SketchPlane& plane, double before,
                 double after, double reach, double close)
    : m_plane(plane) {
    const std::vector<Smooth> smooths = smoothsOf(curve);
    const double stopped = kStopped * curve.length();
    const auto besideAt = [&](const Smooth& smooth, double along) {
        const Jet jet = smooth.at(along);
        const auto beside = besideOf(jet, stopped);
        if (!beside) {
            throw Refusal{"the path's spline has a corner or a stop at " + describePoint(jet.at) +
                          ": draw it as two curves there"};
        }
        return *beside;
    };
    std::vector<Tie> ties;
    const std::function<void(const Smooth&, double, const Beside&, double, const Beside&, int)>
        fit = [&](const Smooth& smooth, double from, const Beside& first, double to,
                  const Beside& last, int halvings) {
            const double length = to - from;
            bool isClose = true;
            for (const double part : {0.2, 0.5, 0.8}) {
                const Beside there = besideAt(smooth, from + part * length);
                const double off =
                    between(first.at, last.at, length, part).distanceTo(there.at[0]) +
                    between(first.left, last.left, length, part).distanceTo(there.left[0]) * reach;
                isClose = isClose && off <= close;
            }
            if (isClose) return;
            stopIfCancelled();
            const double middle = 0.5 * (from + to);
            const Beside there = besideAt(smooth, middle);
            if (halvings == 0 || ties.size() > kMostSpans) {
                throw Refusal{"the path turns too sharply at " + describePoint(there.at[0]) +
                              " for a surface along it"};
            }
            fit(smooth, from, first, middle, there, halvings - 1);
            ties.push_back({middle, 3, there, there});
            fit(smooth, middle, there, to, last, halvings - 1);
        };
    for (std::size_t i = 0; i < smooths.size(); ++i) {
        const Smooth& smooth = smooths[i];
        const double from = i == 0 ? 0.0 - before : smooth.from();
        const double to = i + 1 == smooths.size() ? 1.0 + after : smooth.to();
        const Beside first = besideAt(smooth, from), last = besideAt(smooth, to);
        if (i == 0) {
            ties.push_back({from, kDegree + 1, first, first});
        } else {
            Tie& tie = ties.back();
            tie.after = first;
            const double speed = first.at[1].length();
            const auto isOn = [&](std::size_t k) {
                return isSame(tie.before.at[k], first.at[k], speed) &&
                       isSame(tie.before.left[k], first.left[k], std::max(1.0, speed / reach));
            };
            tie.times = !isOn(1) ? kDegree : !isOn(2) ? 4 : 3;
        }
        fit(smooth, from, first, to, last, kMostHalvings);
        ties.push_back({to, kDegree + 1, last, last});
    }

    std::vector<std::size_t> of;  // each knot's tie
    for (std::size_t i = 0; i < ties.size(); ++i) {
        m_knots.insert(m_knots.end(), static_cast<std::size_t>(ties[i].times), ties[i].at);
        of.insert(of.end(), static_cast<std::size_t>(ties[i].times), i);
    }
    const std::size_t points = m_knots.size() - kDegree - 1;
    m_at.reserve(points);
    m_left.reserve(points);
    for (std::size_t i = 0; i < points; ++i) {
        // Of five in a row the third is there three times, each being there that often at least.
        const double* inside = &m_knots[i + 1];
        const Tie& tie = ties[of[i + 3]];
        m_at.push_back(controlPoint(inside, tie.at, tie.before.at, tie.after.at));
        m_left.push_back(controlPoint(inside, tie.at, tie.before.left, tie.after.left));
    }
}

Vec3 Winding::placeOf(std::size_t i, const Vec3& p) const {
    return m_plane.localToWorld(m_at[i] + m_left[i] * p.x) + m_plane.normal() * p.y;
}

std::shared_ptr<const geo::NurbsCurve> Winding::beside(const Vec2& p) const {
    std::vector<Vec3> points;
    points.reserve(m_at.size());
    for (std::size_t i = 0; i < m_at.size(); ++i) points.push_back(placeOf(i, {p.x, p.y, 0.0}));
    std::vector<double> weights(points.size(), 1.0);
    return std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights), m_knots,
                                             kDegree);
}

geo::NurbsSurface Winding::strip(double least, double most) const {
    return sweptBy(geo::NurbsCurve({{least, 0.0, 0.0}, {most, 0.0, 0.0}}, {1.0, 1.0},
                                   {0.0, 0.0, 1.0, 1.0}, 1));
}

geo::NurbsSurface Winding::sweptBy(const geo::NurbsCurve& across) const {
    const std::vector<Vec3>& row = across.controlPoints();
    std::vector<std::vector<Vec3>> points(row.size());
    std::vector<std::vector<double>> weights;
    weights.reserve(row.size());
    for (std::size_t u = 0; u < row.size(); ++u) {
        points[u].reserve(m_at.size());
        for (std::size_t i = 0; i < m_at.size(); ++i) points[u].push_back(placeOf(i, row[u]));
        weights.emplace_back(m_at.size(), across.weights()[u]);
    }
    return {std::move(points), std::move(weights), across.knots(),
            m_knots,           across.degree(),    kDegree};
}

}  // namespace hz::model::exact
