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

/// Gauss's rule of @p n places from -1 to 1: each with its weight.
inline std::vector<std::array<double, 2>> gaussRule(int n) {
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
}

/// The integral of @p f from @p a to @p b by Gauss's rule of 24 places.
template <typename F>
double gauss(const F& f, double a, double b) {
    static const std::vector<std::array<double, 2>> kRule = gaussRule(24);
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

/// Angles once round: how what is known at them adds up, and how it changes with the angle.
struct Turn {
    std::vector<double> angle, weight;
    std::vector<std::vector<double>> part;  ///< of each in the change at each

    /// @p n angles evenly round, for what is smooth all round: the change is the derivative of the
    /// one sum of sines through all of them.
    static Turn even(int n) {
        Turn turn;
        const double step = 2.0 * std::numbers::pi / n;
        for (int i = 0; i < n; ++i) {
            turn.angle.push_back(i * step);
            turn.weight.push_back(step);
            std::vector<double>& part = turn.part.emplace_back(n, 0.0);
            for (int k = 1; k < n; ++k) {
                part[(i + n - k) % n] = (k % 2 == 0 ? 0.5 : -0.5) / std::tan(0.5 * k * step);
            }
        }
        return turn;
    }

    /// 24 angles from each of @p ends to the next, for what is smooth between those: the change is
    /// the derivative of the one polynomial through the 24.
    static Turn between(const std::vector<double>& ends) {
        static const std::vector<std::array<double, 2>> kRule = gaussRule(24);
        const std::size_t n = kRule.size();
        // How each is apart from all others, as a part of what the first is.
        std::vector<double> apart(n, 1.0);
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                if (j != i) apart[i] *= 2.0 * (kRule[i][0] - kRule[j][0]);
            }
        }
        Turn turn;
        for (std::size_t e = 1; e < ends.size(); ++e) {
            const double half = 0.5 * (ends[e] - ends[e - 1]);
            const std::size_t first = turn.angle.size();
            for (std::size_t i = 0; i < n; ++i) {
                turn.angle.push_back(ends[e - 1] + half * (1.0 + kRule[i][0]));
                turn.weight.push_back(half * kRule[i][1]);
                std::vector<double>& part = turn.part.emplace_back((ends.size() - 1) * n, 0.0);
                for (std::size_t j = 0; j < n; ++j) {
                    if (j == i) continue;
                    part[first + j] = apart[i] / (apart[j] * (kRule[i][0] - kRule[j][0]) * half);
                    part[first + i] -= part[first + j];
                }
            }
        }
        return turn;
    }

    std::vector<Vec3> change(const std::vector<Vec3>& through) const {
        std::vector<Vec3> by(angle.size());
        for (std::size_t i = 0; i < angle.size(); ++i) {
            for (std::size_t k = 0; k < angle.size(); ++k) {
                if (part[i][k] != 0.0) by[i] += through[k] * part[i][k];
            }
        }
        return by;
    }
};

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
    /// go round on it once, or do not: of the one with @p places at the angles of @p round, less
    /// that of the other.
    double flux(const Turn& round, const std::vector<Vec3>& places) const {
        if (kind == Kind::Flat || kind == Kind::Cone) return 0.0;
        const std::vector<Vec3> by = round.change(places);
        double sum = 0.0;
        for (std::size_t i = 0; i < places.size(); ++i) {
            const Vec3 out = arm(places[i]);
            const Vec3 flat = out - way * way.dot(out);
            const double turn = way.cross(flat).dot(by[i]) / flat.lengthSquared();
            const double high = way.dot(places[i] - at);
            // A ball's zone is as large as the rod's round it.
            sum += high * radius * radius * turn * round.weight[i];
        }
        return sum;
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
        const Turn round = Turn::even(places);
        std::vector<Vec3> centre;
        for (int i = 0; i < places; ++i) centre.push_back(even(i, radius));
        return rounded(round, centre, std::vector<double>(centre.size(), radius));
    }

    /// The same of one that changes, evenly with the edge's length: from @p first at the angle
    /// @p from to @p middle half of the edge on, and back. At each place of the edge it is the ball
    /// square to the edge there.
    double rounded(double first, double middle, double from) const {
        const double all = 2.0 * std::numbers::pi;
        // In parts, each short enough to be smooth.
        const auto length = [&](double a, double b) {
            const int parts = 1 + static_cast<int>(16.0 * std::abs(b - a) / all);
            const double step = (b - a) / parts;
            double sum = 0.0;
            for (int k = 0; k < parts; ++k) {
                sum += gauss([&](double angle) { return onto(angle).speed; }, a + k * step,
                             a + (k + 1) * step);
            }
            return sum;
        };
        const double whole = length(from, from + all);
        double half = from + 0.5 * all;
        for (int i = 0; i < 20; ++i) {
            const double off = length(from, half) - 0.5 * whole;
            half -= off / onto(half).speed;
            if (std::abs(off) < 1e-14 * whole) break;
        }
        // Smooth in each half, and in parts of those near enough one polynomial.
        std::vector<double> ends;
        for (int k = 0; k < 8; ++k) ends.push_back(from + (half - from) * k / 8);
        for (int k = 0; k <= 8; ++k) ends.push_back(half + (from + all - half) * k / 8);
        const Turn round = Turn::between(ends);
        std::vector<Vec3> centre;
        std::vector<double> radius;
        double run = 0.0;
        for (std::size_t k = 0; k < round.angle.size(); ++k) {
            const double angle = round.angle[k];
            run += length(k == 0 ? from : round.angle[k - 1], angle);
            const double gone = 2.0 * run / whole;
            radius.push_back(first + (middle - first) * (gone < 1.0 ? gone : 2.0 - gone));
            const On on = onto(angle);
            Vec3 at = on.at;
            for (int i = 0; i < 100; ++i) {
                const Vec3 one = rod.out(at);
                const Vec3 two = other.out(at);
                const double a = sides[0] * radius.back() - rod.off(at);
                const double b = sides[1] * radius.back() - other.off(at);
                const Vec3 step = (two.cross(on.along) * a + on.along.cross(one) * b +
                                   one.cross(two) * on.along.dot(on.at - at)) *
                                  (1.0 / one.dot(two.cross(on.along)));
                at += step;
                if (step.length() < 1e-14 * at.length()) break;
            }
            centre.push_back(at);
        }
        return rounded(round, centre, radius);
    }

    /// The same for a flat from a line @p size from the edge on the one wall to one on the other,
    /// straight, in the plane square to the edge.
    double bevelled(double size) const {
        const Turn round = Turn::even(places);
        std::vector<Vec3> on;
        for (int i = 0; i < places; ++i) on.push_back(even(i, 0.0));
        const std::vector<Vec3> along = round.change(on);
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
        const std::array<std::vector<Vec3>, 2> by = {round.change(line[0]), round.change(line[1])};
        double through = walls(round, on, line[0], line[1]);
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
                       round.weight[i];
        }
        return through / 3.0;
    }

    /// The place @p by from both at the @p i th of the angles round the rod.
    Vec3 even(int i, double by) const { return evenAt(i * 2.0 * std::numbers::pi / places, by); }

    /// The place @p by from both at @p angle round the rod.
    Vec3 evenAt(double angle, double by) const {
        const Vec3 x = std::abs(rod.way.x) < 0.7 ? rod.way.cross(Vec3::UnitX).normalized()
                                                 : rod.way.cross(Vec3::UnitY).normalized();
        const Vec3 y = rod.way.cross(x);
        const Vec3 foot =
            rod.at + rod.way * start +
            (x * std::cos(angle) + y * std::sin(angle)) * (rod.radius + sides[0] * by);
        const auto at = [&](double far) { return foot + rod.way * far; };
        const auto off = [&](double far) { return other.off(at(far)) - sides[1] * by; };
        return at(nearest(off, rod.radius / 64.0, 4096));
    }

private:
    /// The edge at an angle: how it runs, and how much of it for each unit of the angle.
    struct On {
        Vec3 at, along;
        double speed;
    };

    On onto(double angle) const {
        const Vec3 at = evenAt(angle, 0.0);
        const Vec3 along = rod.out(at).cross(other.out(at)).normalized();
        return {at, along, rod.radius / std::abs(rod.way.cross(rod.out(at)).dot(along))};
    }

    /// What balls round @p centre, of @p radius each, leave, at the angles of @p round: at each the
    /// round from where the ball touches the one wall to where it touches the other.
    double rounded(const Turn& round, const std::vector<Vec3>& centre,
                   const std::vector<double>& radius) const {
        const std::size_t n = centre.size();
        std::vector<Vec3> on, one, two;
        for (std::size_t i = 0; i < n; ++i) {
            on.push_back(evenAt(round.angle[i], 0.0));
            one.push_back(centre[i] - rod.out(centre[i]) * (radius[i] * sides[0]));
            two.push_back(centre[i] - other.out(centre[i]) * (radius[i] * sides[1]));
        }
        double through = walls(round, on, one, two);
        static const std::vector<std::array<double, 2>> kRule = gaussRule(24);
        for (const auto& [x, weight] : kRule) {
            const double f = 0.5 * (1.0 + x);  // of each round
            std::vector<Vec3> place, arm, across;
            for (std::size_t i = 0; i < n; ++i) {
                const Vec3 a = (one[i] - centre[i]) / radius[i];
                const Vec3 b = (two[i] - centre[i]) / radius[i];
                const double all = std::acos(std::clamp(a.dot(b), -1.0, 1.0));
                const Vec3 side = (b - a * a.dot(b)).normalized();
                arm.push_back(a * std::cos(f * all) + side * std::sin(f * all));
                across.push_back((side * std::cos(f * all) - a * std::sin(f * all)) *
                                 (all * radius[i]));
                place.push_back(centre[i] + arm[i] * radius[i]);
            }
            const std::vector<Vec3> by = round.change(place);
            for (std::size_t i = 0; i < n; ++i) {
                const Vec3 element = by[i].cross(across[i]);
                const double sense = element.dot(arm[i]) > 0.0 ? 1.0 : -1.0;
                through -=
                    (place[i] - other.at).dot(element) * sense * 0.5 * weight * round.weight[i];
            }
        }
        return through / 3.0;
    }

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

    /// The flux of p - other.at out through the two walls, each from the edge to its line.
    double walls(const Turn& round, const std::vector<Vec3>& on, const std::vector<Vec3>& one,
                 const std::vector<Vec3>& two) const {
        const auto alongRod = [&](const std::vector<Vec3>& line) {
            const std::vector<Vec3> by = round.change(line);
            double sum = 0.0;
            for (std::size_t i = 0; i < line.size(); ++i) {
                const Vec3 arm = rod.arm(line[i]);
                const double turned = rod.way.cross(arm).dot(by[i]) / arm.lengthSquared();
                const double high = (rod.at + arm - other.at).dot(arm.normalized());
                sum += rod.way.dot(line[i] - rod.at) * high * rod.radius * turned * round.weight[i];
            }
            return sum;
        };
        // Which way along the rod its line is from the edge.
        const double up = rod.way.dot(one.front() - on.front()) > 0.0 ? 1.0 : -1.0;
        return -sides[0] * up * (alongRod(one) - alongRod(on)) -
               sides[1] * std::abs(other.flux(round, two) - other.flux(round, on));
    }
};

}  // namespace hz::blend_cases
