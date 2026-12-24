#pragma once

// What a fillet or a chamfer takes off, or adds, along an edge all round a rod whose other face is
// flat, round, conical or a ball's: by the divergence theorem over the three surfaces that bound
// it, from curves that are solved for one place at a time. With nothing of the kernel's, for the
// cases of the plan's catalogue there is no closed form for (E6).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "horizon/math/Vec3.h"

namespace hz::blend_cases {

using math::Vec3;

/// The integral of @p f from @p a to @p b by Gauss's rule of 24 places.
template <typename F>
double gauss(const F& f, double a, double b) {
    static const std::vector<std::array<double, 2>> kRule = [] {
        constexpr int n = 24;
        std::vector<std::array<double, 2>> rule;
        for (int i = 1; i <= n; ++i) {
            double x = std::cos(std::numbers::pi * (i - 0.25) / (n + 0.5));
            double slope = 0.0;
            for (int k = 0; k < 50; ++k) {
                double p = 1.0;
                double before = 0.0;
                for (int j = 1; j <= n; ++j) {
                    const double next = ((2 * j - 1) * x * p - (j - 1) * before) / j;
                    before = p;
                    p = next;
                }
                slope = n * (x * p - before) / (x * x - 1.0);
                x -= p / slope;
            }
            rule.push_back({x, 2.0 / ((1.0 - x * x) * slope * slope)});
        }
        return rule;
    }();
    double sum = 0.0;
    for (const auto& [x, weight] : kRule) {
        sum += weight * f(0.5 * (a + b) + 0.5 * (b - a) * x);
    }
    return 0.5 * (b - a) * sum;
}

/// The integral of @p f(x, y) over the disc of @p radius round nothing.
template <typename F>
double overDisc(double radius, const F& f) {
    constexpr int kTurns = 128;
    double sum = 0.0;
    for (int i = 0; i < kTurns; ++i) {
        const double angle = 2.0 * std::numbers::pi * i / kTurns;
        const double x = std::cos(angle);
        const double y = std::sin(angle);
        sum += gauss([&](double r) { return f(r * x, r * y) * r; }, 0.0, radius);
    }
    return sum * 2.0 * std::numbers::pi / kTurns;
}

/// A wall without end.
struct Wall {
    enum class Kind { Flat, Rod, Cone, Ball };

    Kind kind = Kind::Flat;
    Vec3 at;              ///< a place of the flat or of the axis, a cone's tip, or the centre
    Vec3 way;             ///< the flat's normal, or the axis's way, a cone's from its tip on
    double radius = 0.0;  ///< a rod's or a ball's; the sine of a cone's half-angle

    static Wall plane(const Vec3& at, const Vec3& normal) {
        return {Kind::Flat, at, normal.normalized()};
    }
    static Wall rod(const Vec3& at, const Vec3& way, double radius) {
        return {Kind::Rod, at, way.normalized(), radius};
    }
    static Wall cone(const Vec3& tip, const Vec3& way, double halfAngle) {
        return {Kind::Cone, tip, way.normalized(), std::sin(halfAngle)};
    }
    static Wall ball(const Vec3& centre, double radius) {
        return {Kind::Ball, centre, Vec3::UnitZ, radius};
    }

    /// From the axis square to it, or from the centre, to @p p.
    Vec3 arm(const Vec3& p) const {
        const Vec3 from = p - at;
        return kind == Kind::Ball ? from : from - way * way.dot(from);
    }

    /// The way out at the place of the wall nearest @p p: along the flat's normal, or away from the
    /// axis or the centre.
    Vec3 out(const Vec3& p) const {
        if (kind == Kind::Flat) return way;
        const Vec3 round = arm(p).normalized();
        if (kind != Kind::Cone) return round;
        return round * std::sqrt(1.0 - radius * radius) - way * radius;
    }

    /// How far @p p is from it, that way.
    double off(const Vec3& p) const {
        if (kind == Kind::Flat || kind == Kind::Cone) return out(p).dot(p - at);
        return arm(p).length() - radius;
    }

    /// What of the flux of p - at goes out through as much of it as lies between two curves that
    /// go round on it once, or do not: of the one with @p places and its change with a turn, @p by,
    /// less that of the other.
    double flux(const std::vector<Vec3>& places, const std::vector<Vec3>& by) const {
        if (kind == Kind::Flat || kind == Kind::Cone) return 0.0;
        double sum = 0.0;
        for (std::size_t i = 0; i < places.size(); ++i) {
            const Vec3 round = arm(places[i]);
            const Vec3 flat = round - way * way.dot(round);
            const double turn = way.cross(flat).dot(by[i]) / flat.lengthSquared();
            const double high = way.dot(places[i] - at);
            sum +=
                high * radius * radius * turn;  // a ball's zone is as large as the rod's round it
        }
        return sum * 2.0 * std::numbers::pi / static_cast<double>(places.size());
    }
};

/// An edge all round @p rod where it meets @p other. The blend is on @p sides of the two: 1 where
/// it is out of the wall, -1 where it is within it.
struct EdgeRoundRod {
    Wall rod, other;
    std::array<double, 2> sides = {1.0, 1.0};
    double start = 0.0;  ///< a place on the axis, from the rod's own: of its edges the nearest one
    int places = 128;    ///< looked at round it, an even number: more where it is nearly cut in two

    /// What a ball of @p radius that rolls along it leaves between itself and the two walls.
    double rounded(double radius) const {
        std::vector<Vec3> on, centre, one, two;
        for (int i = 0; i < places; ++i) {
            on.push_back(even(i, 0.0));
            centre.push_back(even(i, radius));
            one.push_back(centre.back() - rod.out(centre.back()) * (radius * sides[0]));
            two.push_back(centre.back() - other.out(centre.back()) * (radius * sides[1]));
        }
        const std::vector<Vec3> by = change(centre);
        const std::vector<Vec3> bends = change(by);
        double through = walls(on, one, two);
        for (std::size_t i = 0; i < centre.size(); ++i) {
            const double speed = by[i].length();
            const Vec3 along = by[i] / speed;
            const Vec3 bend = (bends[i] - along * along.dot(bends[i])) / (speed * speed);
            const Vec3 a = (one[i] - centre[i]) / radius;
            const Vec3 b = (two[i] - centre[i]) / radius;
            const double all = std::acos(std::clamp(a.dot(b), -1.0, 1.0));
            const Vec3 side = (b - a * a.dot(b)).normalized();
            through -= gauss(
                           [&](double s) {
                               const Vec3 d = a * std::cos(s) + side * std::sin(s);
                               return (centre[i] + d * radius - other.at).dot(d) * radius * speed *
                                      (1.0 - radius * bend.dot(d));
                           },
                           0.0, all) *
                       turn();
        }
        return through / 3.0;
    }

    /// The same for a flat from a line @p size from the edge on the one wall to one on the other,
    /// straight, in the plane square to the edge.
    double bevelled(double size) const {
        std::vector<Vec3> on;
        for (int i = 0; i < places; ++i) on.push_back(even(i, 0.0));
        const std::vector<Vec3> along = change(on);
        std::array<std::vector<Vec3>, 2> line;
        for (std::size_t i = 0; i < on.size(); ++i) {
            for (const std::size_t w : {0u, 1u}) {
                const Wall& wall = w == 0 ? rod : other;
                const Vec3 out = wall.out(on[i]) * sides[w];
                const Vec3 past = (w == 0 ? other : rod).out(on[i]) * sides[1 - w];
                Vec3 into = out.cross(along[i]).normalized();
                if (into.dot(past) < 0.0) into = into * -1.0;
                const auto place = [&](double by) {
                    return on[i] + (into * std::cos(by) + out * std::sin(by)) * size;
                };
                // Of the two places a round wall has so far off, the one on the way along it.
                line[w].push_back(place(nearest([&](double by) { return wall.off(place(by)); },
                                                std::numbers::pi / 512, 256)));
            }
        }
        const std::array<std::vector<Vec3>, 2> by = {change(line[0]), change(line[1])};
        double through = walls(on, line[0], line[1]);
        for (std::size_t i = 0; i < on.size(); ++i) {
            const Vec3 across = line[1][i] - line[0][i];
            const auto element = [&](double s) {
                return (by[0][i] * (1.0 - s) + by[1][i] * s).cross(across);
            };
            const double sense = element(0.5).dot(line[0][i] + across * 0.5 - on[i]) > 0 ? 1 : -1;
            through += gauss(
                           [&](double s) {
                               return (line[0][i] + across * s - other.at).dot(element(s)) * sense;
                           },
                           0.0, 1.0) *
                       turn();
        }
        return through / 3.0;
    }

    /// The place @p by from both at the @p i th of the angles round the rod.
    Vec3 even(int i, double by) const {
        const Vec3 x = std::abs(rod.way.x) < 0.7 ? rod.way.cross(Vec3::UnitX).normalized()
                                                 : rod.way.cross(Vec3::UnitY).normalized();
        const Vec3 y = rod.way.cross(x);
        const double angle = i * turn();
        const Vec3 foot =
            rod.at + rod.way * start +
            (x * std::cos(angle) + y * std::sin(angle)) * (rod.radius + sides[0] * by);
        const auto at = [&](double far) { return foot + rod.way * far; };
        const auto off = [&](double far) { return other.off(at(far)) - sides[1] * by; };
        return at(nearest(off, rod.radius / 64.0, 4096));
    }

private:
    double turn() const { return 2.0 * std::numbers::pi / places; }

    /// Where @p f is nothing nearest nothing, looked for in @p most steps of @p step either way.
    static double nearest(const std::function<double(double)>& f, double step, int most) {
        for (int k = 0; k < most; ++k) {
            for (const double way : {step, -step}) {
                if ((f(way * k) < 0.0) != (f(way * (k + 1)) < 0.0)) {
                    return root(f, way * k, way * (k + 1));
                }
            }
        }
        throw std::runtime_error("the edge does not go all round the rod, or its flat");
    }

    static double root(const std::function<double(double)>& f, double a, double b) {
        const bool below = f(a) < 0.0;
        for (int i = 0; i < 100; ++i) {
            const double middle = 0.5 * (a + b);
            if (middle == a || middle == b) break;
            ((f(middle) < 0.0) == below ? a : b) = middle;
        }
        return 0.5 * (a + b);
    }

    /// How a closed curve through @p places changes with the angle there: the derivative of the one
    /// sum of sines through all of them.
    std::vector<Vec3> change(const std::vector<Vec3>& through) const {
        const auto n = static_cast<std::size_t>(places);
        std::vector<double> part(n, 0.0);
        for (std::size_t k = 1; k < n; ++k) {
            part[k] = (k % 2 == 0 ? 0.5 : -0.5) / std::tan(0.5 * static_cast<double>(k) * turn());
        }
        std::vector<Vec3> by(n);
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t k = 1; k < n; ++k) by[i] += through[(i + n - k) % n] * part[k];
        }
        return by;
    }

    /// The flux of p - other.at out through the two walls, each from the edge to its line.
    double walls(const std::vector<Vec3>& on, const std::vector<Vec3>& one,
                 const std::vector<Vec3>& two) const {
        const std::vector<Vec3> onBy = change(on);
        const std::vector<Vec3> oneBy = change(one);
        const auto alongRod = [&](const std::vector<Vec3>& line, const std::vector<Vec3>& by) {
            double sum = 0.0;
            for (std::size_t i = 0; i < line.size(); ++i) {
                const Vec3 round = rod.arm(line[i]);
                const double turned = rod.way.cross(round).dot(by[i]) / round.lengthSquared();
                const double high = (rod.at + round - other.at).dot(round.normalized());
                sum += rod.way.dot(line[i] - rod.at) * high * rod.radius * turned;
            }
            return sum * turn();
        };
        // Which way along the rod its line is from the edge.
        const double up = rod.way.dot(one.front() - on.front()) > 0.0 ? 1.0 : -1.0;
        return -sides[0] * up * (alongRod(one, oneBy) - alongRod(on, onBy)) -
               sides[1] * std::abs(other.flux(two, change(two)) - other.flux(on, onBy));
    }
};

}  // namespace hz::blend_cases
