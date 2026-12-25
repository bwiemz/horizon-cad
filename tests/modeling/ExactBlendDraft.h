#pragma once

// What a fillet or a chamfer takes off all round the top or the foot of a box whose sides lean in
// and whose uprights are rounded: where the round of an upright goes over into a side leans too, so
// it is no plane across the blend. By the areas of its sections square to where the ball rolls, or
// to the edge, with nothing of the kernel's.

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include "ExactBlendWalls.h"
#include "ExactShapes.h"
#include "horizon/math/Vec3.h"

namespace hz::blend_cases {

using boolean_cases::kPi;

/// A box on a square foot of @p side, each of its sides @p lean nearer its middle for each unit up,
/// its four uprights rounded by @p radius.
struct DraftedBox {
    double side = 20.0;
    double height = 10.0;
    double lean = 0.1;
    double radius = 2.0;

    double volume() const {
        const double top = side - 2.0 * lean * height;
        const double turn = 2.0 * half();  // of the round of an upright
        const double corner =
            radius * radius * (std::tan(turn / 2.0) - turn / 2.0) * std::sqrt(1 + 2 * lean * lean);
        return height * ((side * side + side * top + top * top) / 3.0 - 4.0 * corner);
    }

    /// What a ball of @p size leaves all round the top, or the foot.
    double rounded(double size, bool top) const { return taken(size, top, true); }
    /// What a flat takes there from @p size on the one face to @p size on the other, straight,
    /// square to the edge.
    double bevelled(double size, bool top) const { return taken(size, top, false); }

private:
    // One corner of the foot is the origin: its sides are x = lean z and y = lean z. An angle round
    // an upright's axis is 0 where that is nearest the corner, and -half() where the round goes
    // over into the side x = lean z.

    double half() const {
        return std::acos((1 + 2 * lean * lean) /
                         std::sqrt((1 + lean * lean) * (2 + 4 * lean * lean)));
    }
    Vec3 slant() const { return {lean, lean, 1}; }  // the axis's way
    Vec3 axis(double z) const {
        const double foot = radius * std::sqrt(1 + lean * lean);
        return Vec3(foot, foot, 0) + slant() * z;
    }
    Vec3 near() const { return Vec3(-1, -1, 2 * lean).normalized(); }
    static Vec3 across() { return Vec3(1, -1, 0).normalized(); }
    Vec3 out(double angle) const { return near() * std::cos(angle) + across() * std::sin(angle); }

    /// Where a line out from @p from, level at @p z, comes out of the box, and whether that is on
    /// the round of the upright.
    struct Wall {
        double at = 0.0;
        bool isRound = false;
    };
    Wall wall(const Vec3& from, const Vec3& way, double z) const {
        const Vec3 start(from.x, from.y, z);
        const Vec3 u = slant().normalized();
        const auto square = [&](const Vec3& v) { return v - u * v.dot(u); };
        const Vec3 p = square(start - axis(z));
        const Vec3 w = square(way);
        const double b = p.dot(w) / w.dot(w);
        const double left = b * b - (p.dot(p) - radius * radius) / w.dot(w);
        if (left > 0.0) {
            const double at = -b + std::sqrt(left);
            const Vec3 on = p + w * at;
            if (std::abs(std::atan2(on.dot(across()), on.dot(near()))) <= half()) return {at, true};
        }
        double at = std::numeric_limits<double>::infinity();
        if (way.x < 0.0) at = std::min(at, (lean * z - start.x) / way.x);
        if (way.y < 0.0) at = std::min(at, (lean * z - start.y) / way.y);
        return {at, false};
    }

    /// The integral of @p f from @p a to @p b, where it is smooth but where @p which changes, once
    /// at most.
    template <typename F>
    static double inParts(const F& f, const std::function<bool(double)>& which, double a,
                          double b) {
        if (which(a) == which(b)) return gauss(f, a, b);
        double lo = a;
        double hi = b;
        for (int i = 0; i < 100; ++i) {
            const double middle = 0.5 * (lo + hi);
            (which(middle) == which(a) ? lo : hi) = middle;
        }
        return gauss(f, a, lo) + gauss(f, lo, b);
    }

    /// A section: the plane through @p at, upright and along @p out, which is level. The next is
    /// @p along on from it, turned by @p turns.
    struct Section {
        Vec3 at, out;
        double along = 1.0;
        double turns = 0.0;
        double deep = 0.0;  ///< how far up or down from the edge's face the blend ends on the wall
    };

    double areaOf(const Section& section, double size, double edge, bool ball) const {
        const double sense = edge > 0.0 ? -1.0 : 1.0;
        const double end = edge + sense * section.deep;
        const auto strip = [&](double z, double from) {
            const double to = wall(section.at, section.out, z).at;
            return (to - from) * section.along + 0.5 * (to * to - from * from) * section.turns;
        };
        const auto isRound = [&](double z) { return wall(section.at, section.out, z).isRound; };
        if (ball) {  // by the angle round it, up or down from level
            const double level = section.at.z;
            const auto height = [&](double turn) { return level + size * std::sin(turn); };
            return std::abs(inParts(
                [&](double turn) {
                    return strip(height(turn), size * std::cos(turn)) * size * std::cos(turn);
                },
                [&](double turn) { return isRound(height(turn)); }, -sense * kPi / 2,
                std::asin(std::clamp((end - level) / size, -1.0, 1.0))));
        }
        const double wide = wall(section.at, section.out, end).at;
        return std::abs(inParts(
            [&](double z) {
                return strip(z, -size + (wide + size) * std::abs(z - edge) / section.deep);
            },
            isRound, edge, end));
    }

    double taken(double size, bool top, bool ball) const {
        const double edge = top ? height : 0.0;
        const double level = ball ? edge + (top ? -size : size) : edge;
        const double arm = ball ? radius - size : radius;
        const double into = top ? -1 : 1;
        // How deep a flat comes down the wall.
        const auto depth = [&](const Vec3& at, const Vec3& way) {
            double lo = 0.0;
            double hi = size;
            for (int i = 0; i < 100; ++i) {
                const double middle = 0.5 * (lo + hi);
                const double u = wall(at, way, edge + into * middle).at;
                (std::hypot(u, middle) < size ? lo : hi) = middle;
            }
            return lo;
        };
        const auto finished = [&](Section section, const Vec3& touches) {
            section.deep =
                ball ? into * (level + size * touches.z - edge) : depth(section.at, section.out);
            return section;
        };
        const auto round = [&](double angle) {
            const Vec3 m = out(angle);
            const Vec3 by = near() * -std::sin(angle) + across() * std::cos(angle);
            const Vec3 first = (by - slant() * by.z) * arm;
            const Vec3 second = (slant() * m.z - m) * arm;
            Section section;
            section.at = axis(level - arm * m.z) + m * arm;
            section.along = first.length();
            section.turns = std::abs(first.cross(second).z) / first.dot(first);
            section.out = Vec3(first.y, -first.x, 0).normalized();
            if (section.out.dot(m) < 0.0) section.out = section.out * -1.0;
            return finished(section, m);
        };
        const Vec3 last = round(-half()).at;
        const auto straight = [&](double y) {
            Section section;
            section.at = {last.x, y, level};
            section.out = {-1, 0, 0};
            return finished(section, out(-half()));
        };
        const auto sum = [&](const std::function<Section(double)>& of, double a, double b) {
            const auto area = [&](double s) { return areaOf(of(s), size, edge, ball); };
            const auto isRoundAt = [&](double s) {  // where it ends that no edge of the box does
                const Section section = of(s);
                const double z = ball ? edge : edge + into * section.deep;
                return wall(section.at, section.out, z).isRound;
            };
            // In two parts beside, for the slope of what is integrated is steep near the upright.
            const double middle = a + (b - a) / 8.0;
            return inParts(area, isRoundAt, a, middle) + inParts(area, isRoundAt, middle, b);
        };
        return 8.0 * (sum(straight, last.y, side / 2.0) + sum(round, -half(), 0.0));
    }
};

}  // namespace hz::blend_cases
