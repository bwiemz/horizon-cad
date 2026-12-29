#include "Route.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

#include "../exactboolean/Places.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

namespace {

using math::Vec2;
using math::Vec3;

/// How far a plane is from each place of a path's own.
struct Off {
    double at0 = 0.0;
    Vec2 by;

    double at(const Vec2& p) const { return at0 + by.dot(p); }
};

/// The parts of @p curve, from 0 to 1, at which it goes through the plane that it is @p off.
std::vector<double> crossingsOf(const PathCurve& curve, const Off& off) {
    std::vector<double> found;
    const auto add = [&](double along) {
        if (along >= 0.0 && along <= 1.0) found.push_back(along);
    };
    switch (curve.kind) {
        case PathCurve::Kind::Line: {
            const double a = off.at(curve.from), b = off.at(curve.to);
            if (a != b) add(a / (a - b));
            break;
        }
        case PathCurve::Kind::Arc: {
            const double most = off.by.length() * curve.radius, middle = off.at(curve.middle);
            if (!(std::abs(middle) <= most) || most == 0.0) break;
            const double toward = std::atan2(off.by.y, off.by.x), by = std::acos(-middle / most);
            for (const double angle : {toward - by, toward + by}) {
                double goes = std::remainder(angle - curve.first, math::kTwoPi);
                if (goes * curve.turn < 0.0) goes += std::copysign(math::kTwoPi, curve.turn);
                add(goes / curve.turn);
            }
            break;
        }
        case PathCurve::Kind::Spline: {
            // By steps, fine enough for a cubic to go through it once at most in most of them.
            const std::size_t steps = 16 * curve.spline->knots().size();
            const auto at = [&](double along) { return off.at(curve.at(along)); };
            double from = 0.0, before = at(0.0);
            for (std::size_t i = 1; i <= steps; ++i) {
                double to = static_cast<double>(i) / static_cast<double>(steps);
                const double next = to, after = at(to);
                if ((before < 0.0) != (after < 0.0)) {
                    while (to - from > 1e-15) {
                        const double half = 0.5 * (from + to);
                        if (half <= from || half >= to) break;
                        ((at(half) < 0.0) == (before < 0.0) ? from : to) = half;
                    }
                    add(0.5 * (from + to));
                }
                from = next;
                before = after;
            }
            break;
        }
    }
    return found;
}

/// A place on a route.
struct Spot {
    std::size_t leg = 0;
    double along = 0.0;
};

class Starting {
public:
    Starting(Route& route, const draft::SketchPlane& profile, const Vec3& middle)
        : m_route(route), m_normal(profile.normal()), m_middle(middle) {
        const Vec3 origin = route.plane.localToWorld({0.0, 0.0});
        m_off.at0 = (origin - profile.origin()).dot(m_normal);
        m_off.by = {route.plane.xAxis().dot(m_normal), route.plane.yAxis().dot(m_normal)};
        m_near = std::max(kSketchJoin, 1e-9 * route.length());
    }

    void run() {
        const std::optional<Spot> spot = nearestCrossing();
        if (m_route.isClosed) {
            const Spot at = spot.value_or(nearestPlace());
            setStart(at.leg, at.along);
            return;
        }
        // An end that stops short of the plane is where a line on from it comes to that, unless
        // the path goes through it nearer to the profile.
        const Vec2 &from = m_route.legs.front().from, &to = m_route.legs.back().to;
        const bool isLast = distanceTo(to) < distanceTo(from);
        const auto before = beforeEnd(isLast);
        if (before && (!spot || distanceTo(*before) < farTo(*spot) - m_near)) {
            startAtEnd(isLast);
        } else if (!spot) {
            throw Refusal{"the path does not come to the profile's plane"};
        } else if (isEnd(*spot)) {
            startAtEnd(spot->along == 1.0);
        } else {
            setStart(spot->leg, spot->along);
        }
    }

private:
    double distanceTo(const Vec2& at) const {
        return m_route.plane.localToWorld(at).distanceTo(m_middle);
    }

    double farTo(const Spot& spot) const {
        return distanceTo(m_route.legs[spot.leg].at(spot.along));
    }

    double throughAt(const Spot& spot) const {
        return std::abs(m_route.stationOn(spot.leg, spot.along).along.dot(m_normal));
    }

    bool isOn(const Vec2& at) const { return std::abs(m_off.at(at)) <= m_near; }

    /// Whether @p spot is where an open path ends.
    bool isEnd(const Spot& spot) const {
        return !m_route.isClosed && ((spot.leg == 0 && spot.along == 0.0) ||
                                     (spot.leg + 1 == m_route.legs.size() && spot.along == 1.0));
    }

    void setStart(std::size_t leg, double along) {
        m_route.start = m_route.stationOn(leg, along);
        if (!(throughAt({leg, along}) > 1e-9)) {
            throw Refusal{"the path starts along the profile's plane, so it sweeps no volume"};
        }
    }

    void startAtEnd(bool isLast) {
        if (isLast) {
            std::reverse(m_route.legs.begin(), m_route.legs.end());
            for (PathCurve& leg : m_route.legs) leg = leg.back();
        }
        reachPlane();
        setStart(0, 0.0);
    }

    /// Where the path goes through the profile's plane. A leg's end that is on it but for a hair is
    /// one such place, whichever side of it rounding or the drawing has put it on, and so is all of
    /// the leg from there that is as near.
    std::vector<Spot> crossings() const {
        std::vector<Spot> found;
        for (std::size_t leg = 0; leg < m_route.legs.size(); ++leg) {
            const PathCurve& curve = m_route.legs[leg];
            const bool isFrom = isOn(curve.from), isTo = isOn(curve.to);
            const auto isOnUpTo = [&](double along, double end) {
                constexpr int kSteps = 8;
                for (int i = 1; i < kSteps; ++i) {
                    if (!isOn(curve.at(along + (end - along) * i / kSteps))) return false;
                }
                return true;
            };
            if (isFrom) found.push_back({leg, 0.0});
            for (const double along : crossingsOf(curve, m_off)) {
                if ((isFrom && isOnUpTo(along, 0.0)) || (isTo && isOnUpTo(along, 1.0))) continue;
                found.push_back({leg, along});
            }
            if (isTo) found.push_back({leg, 1.0});
        }
        return found;
    }

    /// The one of them that is nearest to the profile's middle: of two that are one place, at a
    /// corner, the one at which the path goes through more squarely, and of two that are as far, an
    /// end before one that is none.
    std::optional<Spot> nearestCrossing() const {
        std::optional<Spot> best;
        double least = std::numeric_limits<double>::infinity();
        for (const Spot& spot : crossings()) {
            const double far = farTo(spot);
            bool isNearer = !best || far < least - m_near;
            if (best && std::abs(far - least) <= m_near) {
                const Vec2 there = m_route.legs[best->leg].at(best->along);
                const bool isSame =
                    m_route.legs[spot.leg].at(spot.along).distanceTo(there) <= m_near;
                isNearer = isSame ? throughAt(spot) > throughAt(*best) + 1e-9
                                  : isEnd(spot) && !isEnd(*best);
            }
            if (!isNearer) continue;
            best = spot;
            least = far;
        }
        return best;
    }

    Spot nearestPlace() const {
        Spot best;
        double least = std::numeric_limits<double>::infinity();
        constexpr int kSteps = 256;
        for (std::size_t leg = 0; leg < m_route.legs.size(); ++leg) {
            for (int i = 0; i <= kSteps; ++i) {
                const double along = static_cast<double>(i) / kSteps;
                const double far = distanceTo(m_route.legs[leg].at(along));
                if (far >= least) continue;
                best = {leg, along};
                least = far;
            }
        }
        return best;
    }

    /// Where a line on from the path's first end, or its last, comes to the plane that it stops
    /// short of.
    std::optional<Vec2> beforeEnd(bool isLast) const {
        const PathCurve& leg = isLast ? m_route.legs.back() : m_route.legs.front();
        const Vec2 end = isLast ? leg.to : leg.from;
        const Vec2 way = isLast ? leg.way(1.0) * -1.0 : leg.way(0.0);
        const double back = m_off.at(end) / m_off.by.dot(way);
        if (isOn(end) || !(back > 0.0 && std::isfinite(back))) return std::nullopt;
        return end - way * back;
    }

    /// Has the path start on the plane, that its first end is on or stops short of.
    void reachPlane() {
        std::vector<PathCurve>& legs = m_route.legs;
        const bool isLine = legs.front().kind == PathCurve::Kind::Line;
        if (const auto before = beforeEnd(false)) {
            if (isLine) {
                legs.front().from = *before;
                return;
            }
            PathCurve straight;
            straight.source = legs.front().source + "/before";
            straight.from = *before;
            straight.to = legs.front().from;
            legs.insert(legs.begin(), std::move(straight));
        } else if (isLine) {
            // It is put on it even from as near as that, for its end face to be on it.
            const Vec2 way = legs.front().way(0.0);
            const double comes = m_off.by.dot(way);
            const double back = comes == 0.0 ? 0.0 : m_off.at(legs.front().from) / comes;
            if (std::abs(back) < 0.5 * legs.front().length()) {
                legs.front().from = legs.front().from - way * back;
            }
        }
    }

    Route& m_route;
    Vec3 m_normal, m_middle;
    Off m_off;
    double m_near = 0.0;
};

/// Whether @p b runs on in the line or round the circle that @p a does; and makes that of @p a
/// which runs along both.
bool runsOn(PathCurve& a, const PathCurve& b, double reach, double near) {
    if (a.kind != b.kind || a.kind == PathCurve::Kind::Spline) return false;
    if (a.kind == PathCurve::Kind::Line) {
        const Vec2 whole = b.to - a.from, first = a.to - a.from, second = b.to - b.from;
        const double length = whole.length();
        if (!(first.dot(second) > 0.0) || !(length > 0.0)) return false;
        const double turn = std::abs(first.cross(second)) / (first.length() * second.length());
        if (turn * reach > near || std::abs(whole.cross(first)) / length > near) return false;
        a.to = b.to;
        return true;
    }
    if ((a.turn < 0.0) != (b.turn < 0.0) || a.middle.distanceTo(b.middle) > near ||
        std::abs(a.radius - b.radius) > near) {
        return false;
    }
    // Round it more than once is into itself.
    if ((std::abs(a.turn + b.turn) - math::kTwoPi) * a.radius > near) return false;
    a.turn += b.turn;
    a.to = b.to;
    return true;
}

}  // namespace

Station Route::stationAt(const Vec2& at, const Vec2& way) const {
    Station station;
    station.at = plane.localToWorld(at);
    station.along = plane.xAxis() * way.x + plane.yAxis() * way.y;
    station.up = plane.normal();
    station.left = station.up.cross(station.along);
    return station;
}

Station Route::stationOn(std::size_t leg, double along) const {
    const PathCurve& on = legs[leg];
    const Vec2 at = along == 0.0 ? on.from : along == 1.0 ? on.to : on.at(along);
    return stationAt(at, on.way(along));
}

double Route::turnAt(std::size_t joint) const {
    if (!isClosed && (joint == 0 || joint == legs.size())) return 0.0;
    const std::size_t after = joint % legs.size(), before = (joint + legs.size() - 1) % legs.size();
    const Vec2 a = legs[before].way(1.0), b = legs[after].way(0.0);
    return std::atan2(a.cross(b), a.dot(b));
}

double Route::length() const {
    double sum = 0.0;
    for (const PathCurve& leg : legs) sum += leg.length();
    return sum;
}

Route routeOf(Path path, const draft::SketchPlane& plane, const draft::SketchPlane& profile,
              const Vec3& middle) {
    Route route;
    route.legs = std::move(path.curves);
    route.isClosed = path.isClosed;
    route.plane = plane;
    Starting(route, profile, middle).run();
    return route;
}

void joinLegs(Route& route, double reach, double near) {
    std::vector<PathCurve> legs;
    for (PathCurve& leg : route.legs) {
        if (legs.empty() || !runsOn(legs.back(), leg, reach, near)) legs.push_back(std::move(leg));
    }
    // A closed one's last runs on in its first, which it is called after.
    if (route.isClosed && legs.size() > 1) {
        const std::string source = legs.front().source;
        if (runsOn(legs.back(), legs.front(), reach, near)) {
            legs.front() = std::move(legs.back());
            legs.front().source = source;
            legs.pop_back();
        }
    }
    if (route.isClosed && legs.size() == 1 && legs.front().kind == PathCurve::Kind::Arc) {
        legs.front().turn = std::copysign(math::kTwoPi, legs.front().turn);
        legs.front().to = legs.front().from;
    }
    route.legs = std::move(legs);
}

}  // namespace hz::model::exact
