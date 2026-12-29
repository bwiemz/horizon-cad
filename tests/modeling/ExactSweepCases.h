#pragma once

// The sweeps of stage 7's catalogue (S1 to S8 of
// docs/superpowers/plans/2026-12-28-exact-kernel-stage7-one-kernel.md): a path is told as one walks
// it, and from that come both what is drawn and what the solid is, worked out here with nothing of
// the kernel's. For the tests and the comparison with OpenCASCADE: no GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactSweptCases.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactSweep.h"

namespace hz::swept_cases {

// ---- A path as one walks it

/// The integral of @p f from 0 to 1 by Gauss's rule with 8 points.
template <typename F>
double byGauss(const F& f) {
    constexpr std::array<double, 4> kAt = {0.1834346424956498, 0.5255324099163290,
                                           0.7966664774136267, 0.9602898564975363};
    constexpr std::array<double, 4> kCounts = {0.3626837833783620, 0.3137066458778873,
                                               0.2223810344533745, 0.1012285362903763};
    double sum = 0.0;
    for (std::size_t k = 0; k < kAt.size(); ++k) {
        sum += 0.5 * kCounts[k] * (f(0.5 - 0.5 * kAt[k]) + f(0.5 + 0.5 * kAt[k]));
    }
    return sum;
}

/// What a spline of these control points draws, uniform and cubic, moved to start at the origin and
/// to head along x there. A closed one goes on from its last points to its first.
class Wave {
public:
    explicit Wave(std::vector<Vec2> points, bool isClosed = false)
        : m_points(std::move(points)), m_isClosed(isClosed) {
        const Vec2 start = at(0.0), ahead = way(0.0) / way(0.0).length();
        for (Vec2& point : m_points) {
            const Vec2 by = point - start;
            point = {ahead.dot(by), ahead.cross(by)};
        }
        constexpr int kParts = 16;
        const int parts = kParts * static_cast<int>(spans());
        for (int i = 0; i < parts; ++i) {
            const double from = static_cast<double>(i) / parts, to = (i + 1.0) / parts;
            const Vec2 a = way(from), b = way(to);
            m_turn += std::atan2(a.cross(b), a.dot(b));
            m_length += lengthOf(from, to, 0.0);
        }
    }

    const std::vector<Vec2>& points() const { return m_points; }
    bool isClosed() const { return m_isClosed; }
    Wave times(double by) const {
        std::vector<Vec2> points = m_points;
        for (Vec2& point : points) point = point * by;
        return Wave(std::move(points), m_isClosed);
    }

    /// From 0 to 1: where it is, and that by derivatives.
    Vec2 at(double t) const {
        return sum(t, [](double u) -> std::array<double, 4> {
            const double v = 1.0 - u;
            return {v * v * v / 6, (3 * u * u * u - 6 * u * u + 4) / 6,
                    (3 * v * v * v - 6 * v * v + 4) / 6, u * u * u / 6};
        });
    }
    Vec2 way(double t) const {
        return sum(t,
                   [](double u) -> std::array<double, 4> {
                       const double v = 1.0 - u;
                       return {-v * v / 2, (3 * u * u - 4 * u) / 2, (4 * v - 3 * v * v) / 2,
                               u * u / 2};
                   }) *
               count();
    }
    Vec2 bends(double t) const {
        return sum(t,
                   [](double u) -> std::array<double, 4> {
                       return {1 - u, 3 * u - 2, 1 - 3 * u, u};
                   }) *
               (count() * count());
    }

    /// What is @p left of it there, and how that goes.
    std::array<Vec2, 2> beside(double t, double left) const {
        const Vec2 d = way(t), ahead = d / d.length();
        return {at(t) + Vec2(-ahead.y, ahead.x) * left, d - ahead * (left * turning(t))};
    }

    double turn() const { return m_turn; }
    double length() const { return m_length; }
    /// How long what is @p left of it is between two places.
    double lengthOf(double from, double to, double left) const {
        double sum = 0.0;
        for (double at = from; at < to;) {
            const double knot = (std::floor(at * count() + 1e-9) + 1.0) / count();
            const double next = std::min(to, knot);
            sum += (next - at) * byGauss([&](double u) {
                       const double t = at + (next - at) * u;
                       return way(t).length() - left * turning(t);
                   });
            at = next;
        }
        return sum;
    }

private:
    std::vector<Vec2> m_points;
    bool m_isClosed = false;
    double m_turn = 0.0, m_length = 0.0;

    std::size_t spans() const { return m_isClosed ? m_points.size() : m_points.size() - 3; }
    double count() const { return static_cast<double>(spans()); }
    double turning(double t) const {
        const Vec2 d = way(t);
        return d.cross(bends(t)) / d.dot(d);
    }
    template <typename F>
    Vec2 sum(double t, const F& counts) const {
        const auto span =
            static_cast<std::size_t>(std::clamp(std::floor(t * count()), 0.0, count() - 1.0));
        const std::array<double, 4> each = counts(t * count() - static_cast<double>(span));
        Vec2 all;
        for (std::size_t i = 0; i < 4; ++i) {
            all = all + m_points[(span + i) % m_points.size()] * each[i];
        }
        return all;
    }
};

/// Straight on for @c length, round a bend of @c radius by @c turn, or on the spot by @c turn;
/// a turn is to the left above 0. Or along a spline, which turns by @c turn in all.
struct Step {
    double length = 0.0, radius = 0.0, turn = 0.0;
    std::shared_ptr<const Wave> wave;

    bool isSpot() const { return length == 0.0 && radius == 0.0 && !wave; }
    Step times(double by) const {
        return {length * by, radius * by, turn,
                wave ? std::make_shared<const Wave>(wave->times(by)) : nullptr};
    }
};
inline Step go(double length) {
    return {length, 0.0, 0.0, nullptr};
}
inline Step bend(double radius, double turn) {
    return {0.0, radius, turn, nullptr};
}
inline Step corner(double turn) {
    return {0.0, 0.0, turn, nullptr};
}
inline Step wave(std::vector<Vec2> points, bool isClosed = false) {
    const auto drawn = std::make_shared<const Wave>(std::move(points), isClosed);
    return {0.0, 0.0, drawn->turn(), drawn};
}

struct Walk {
    Vec2 from;
    double heading = 0.0;
    std::vector<Step> steps;
    draft::SketchPlane plane;
    bool isClosed = false;

    /// Where one is on it, and the ways there: along it, to the left, and up from its plane.
    struct Pose {
        Vec2 at;
        double heading = 0.0;

        Vec2 way() const { return {std::cos(heading), std::sin(heading)}; }
        Vec2 left() const { return {-std::sin(heading), std::cos(heading)}; }
    };
    static Pose after(Pose pose, const Step& step, double part = 1.0) {
        if (step.wave) {
            const Vec2 by = step.wave->at(part), way = step.wave->way(part);
            pose.at = pose.at + pose.way() * by.x + pose.left() * by.y;
            pose.heading += std::atan2(way.y, way.x);
            return pose;
        }
        pose.at = pose.at + pose.way() * (step.length * part);
        if (step.radius > 0.0) {
            const double side = step.turn > 0.0 ? 1.0 : -1.0;
            const Vec2 middle = pose.at + pose.left() * (side * step.radius);
            pose.heading += step.turn * part;
            pose.at = middle - pose.left() * (side * step.radius);
        } else {
            pose.heading += step.turn * part;
        }
        return pose;
    }
    Pose start() const { return {from, heading}; }

    Vec3 world(const Pose& pose, const Vec2& across) const {
        return plane.localToWorld(pose.at + pose.left() * across.x) + plane.normal() * across.y;
    }
    Vec3 along(const Pose& pose) const {
        return plane.localToWorld(pose.at + pose.way()) - plane.localToWorld(pose.at);
    }

    /// What is drawn: a line or an arc for each step that goes anywhere, numbered from @p id.
    Entities drawn(std::uint64_t id = 101) const {
        Entities all;
        Pose pose = start();
        for (const Step& step : steps) {
            const Pose next = after(pose, step);
            if (step.wave) {
                std::vector<Vec2> points;
                for (const Vec2& p : step.wave->points()) {
                    points.push_back(pose.at + pose.way() * p.x + pose.left() * p.y);
                }
                all.push_back(
                    std::make_shared<draft::DraftSpline>(std::move(points), step.wave->isClosed()));
            } else if (step.length > 0.0) {
                all.push_back(std::make_shared<draft::DraftLine>(pose.at, next.at));
            } else if (step.radius > 0.0) {
                const double side = step.turn > 0.0 ? 1.0 : -1.0;
                const Vec2 middle = pose.at + pose.left() * (side * step.radius);
                if (std::abs(step.turn) > 2 * kPi - 1e-9) {
                    all.push_back(std::make_shared<draft::DraftCircle>(middle, step.radius));
                } else {
                    const Vec2 a = (step.turn > 0.0 ? pose.at : next.at) - middle;
                    const Vec2 b = (step.turn > 0.0 ? next.at : pose.at) - middle;
                    all.push_back(std::make_shared<draft::DraftArc>(
                        middle, step.radius, std::atan2(a.y, a.x), std::atan2(b.y, b.x)));
                }
            }
            pose = next;
        }
        for (std::size_t i = 0; i < all.size(); ++i) all[i]->setId(id + i);
        return all;
    }

    /// How far a place @p p of the profile (to the left, up) goes along it, from one end's plane,
    /// where the profile is @p lean . p farther along, to the other's.
    double lengthAt(const Vec2& p, const Vec2& lean) const {
        double sum = 0.0;
        for (std::size_t i = 0; i < steps.size(); ++i) {
            const Step& step = steps[i];
            const double side = step.turn > 0.0 ? 1.0 : -1.0;
            if (step.wave) {
                sum += step.wave->length() - p.x * step.turn;
                continue;
            }
            if (!step.isSpot()) {
                sum += step.length + (step.radius - side * p.x) * std::abs(step.turn);
                continue;
            }
            const Step& before = steps[(i + steps.size() - 1) % steps.size()];
            const Step& after = steps[(i + 1) % steps.size()];
            const double mitre = std::tan(0.5 * step.turn) * p.x;
            sum -= mitre > 0.0 ? lostTo(before, step.turn, after, p.x) : 2.0 * mitre;
        }
        if (isClosed) return sum;
        return sum - lost(steps.front(), false, lean, p) - lost(steps.back(), true, lean * -1.0, p);
    }

private:
    /// Where what is @p b left of @p step is, @p by from one end of it, and how that goes: ahead
    /// of that end, or back from it where @p isBack, and to the left there. That is as long as it
    /// is itself, or of a spline a part of it.
    static std::array<Vec2, 2> along(const Step& step, bool isBack, double b, double by) {
        if (step.wave) {
            const auto [at, goes] = step.wave->beside(isBack ? 1.0 - by : by, b);
            if (!isBack) return {at, goes};
            const Vec2 end = step.wave->way(1.0), ahead = end / end.length();
            const Vec2 off = at - step.wave->at(1.0);
            return {Vec2(-ahead.dot(off), ahead.cross(off)),
                    Vec2(ahead.dot(goes), -ahead.cross(goes))};
        }
        if (step.radius == 0.0) return {Vec2(by, b), Vec2(1, 0)};
        const double side = step.turn > 0.0 ? 1.0 : -1.0, r = step.radius - side * b;
        return {Vec2(r * std::sin(by / r), b + side * r * (1 - std::cos(by / r))),
                Vec2(std::cos(by / r), side * std::sin(by / r))};
    }
    static double lengthOf(const Step& step, bool isBack, double b, double by) {
        if (!step.wave) return by;
        return isBack ? step.wave->lengthOf(1.0 - by, 1.0, b) : step.wave->lengthOf(0.0, by, b);
    }

    /// How far a place @p left of a corner of @p turn, on the inside of it, is from there along
    /// both steps beside it, in all, where its ways along them cross.
    static double lostTo(const Step& before, double turn, const Step& after, double left) {
        const Vec2 ahead(std::cos(turn), std::sin(turn)), aside(-std::sin(turn), std::cos(turn));
        double one = 0.0, other = 0.0;
        constexpr int kSteps = 8;
        for (int i = 1; i <= kSteps; ++i) {
            const double b = left * i / kSteps;
            for (int k = 0; k < 20; ++k) {
                const auto a = along(before, true, b, one), c = along(after, false, b, other);
                const Vec2 off = Vec2(-a[0].x, a[0].y) - ahead * c[0].x - aside * c[0].y;
                const Vec2 goA(-a[1].x, a[1].y), goC = (ahead * c[1].x + aside * c[1].y) * -1.0;
                const double area = goA.cross(goC);
                const double byOne = off.cross(goC) / area, byOther = goA.cross(off) / area;
                one -= byOne;
                other -= byOther;
                if (std::abs(byOne) + std::abs(byOther) < 1e-15 * (std::abs(b) + 1e-300)) break;
            }
        }
        return lengthOf(before, true, left, one) + lengthOf(after, false, left, other);
    }
    /// How much of its way along @p step a place @p p of the profile loses to a plane that is
    /// @p lean . p into it at one end: on a curve, where its own way comes through that.
    static double lost(const Step& step, bool isBack, const Vec2& lean, const Vec2& p) {
        const double straight = lean.dot(p);
        if ((step.radius == 0.0 && !step.wave) || straight <= 0.0) return straight;
        double at = 0.0;
        for (int i = 0; i < 50; ++i) {
            const auto [place, goes] = along(step, isBack, p.x, at);
            const double by =
                (place.x - lean.x * place.y - lean.y * p.y) / (goes.x - lean.x * goes.y);
            at -= by;
            if (std::abs(by) < 1e-16) break;
        }
        return lengthOf(step, isBack, p.x, at);
    }
};

// ---- What it sweeps, by formula

/// The volume, the area of the sides, and that of one end of what an outline sweeps.
struct SweptSizes {
    double volume = 0.0, sides = 0.0, end = 0.0;
};

/// The integral of @p f between each two of @p places, which it is smooth between.
template <typename F>
double overStretches(const F& f, const std::vector<double>& places) {
    double sum = 0.0;
    for (std::size_t i = 0; i + 1 < places.size(); ++i) {
        const double from = places[i], length = places[i + 1] - from;
        if (length <= 0.0) continue;
        sum += length * overUnit([&](double t) { return f(from + length * t); }, 1);
    }
    return sum;
}

/// Of @p outline, drawn in order and counter-clockwise on @p plane, swept along @p walk, whose
/// start is on that plane.
inline SweptSizes sizesOf(const Entities& outline, const draft::SketchPlane& plane,
                          const Walk& walk) {
    const Walk::Pose pose = walk.start();
    const Vec3 at = walk.world(pose, {0, 0}), up = walk.plane.normal();
    const Vec3 left = walk.world(pose, {1, 0}) - at;
    const Vec3 normal = plane.normal();
    const Vec2 lean = Vec2(normal.dot(left), normal.dot(up)) * (-1 / normal.dot(walk.along(pose)));
    const Vec3 origin = plane.localToWorld({0, 0});
    const auto across = [&](const Vec3& to) { return Vec2(to.dot(left), to.dot(up)); };
    SweptSizes sizes;
    const auto add = [&](const std::function<Vec2(double)>& on,
                         const std::function<Vec2(double)>& goes) {
        const auto seen = [&](double u) { return across(plane.localToWorld(on(u)) - at); };
        const auto seenWay = [&](double u) { return across(plane.localToWorld(goes(u)) - origin); };
        // Between the places where it goes over the path, or through the slanted plane's foot.
        std::vector<double> places{0.0, 0.5, 1.0};
        for (const Vec2& way : {Vec2(1, 0), lean}) {
            const auto side = [&](double u) { return way.dot(seen(u)); };
            constexpr int kParts = 64;
            for (int i = 0; i < kParts; ++i) {
                double from = static_cast<double>(i) / kParts, to = from + 1.0 / kParts;
                const double first = side(from);
                if (first * side(to) >= 0.0) continue;
                for (int k = 0; k < 60; ++k) {
                    const double half = 0.5 * (from + to);
                    (side(half) * first > 0.0 ? from : to) = half;
                }
                places.push_back(from);
            }
        }
        std::sort(places.begin(), places.end());
        sizes.end += overStretches(
            [&](double u) {
                const Vec2 p = on(u), d = goes(u);
                return 0.5 * (p.x * d.y - p.y * d.x);
            },
            places);
        sizes.sides += overStretches(
            [&](double u) { return walk.lengthAt(seen(u), lean) * seenWay(u).length(); }, places);
        // Green's theorem: round the outline, how far all the places left of the path as far as it
        // go, those the plane at an end takes from apart from those it adds to.
        sizes.volume += overStretches(
            [&](double u) {
                const Vec2 p = seen(u);
                double foot = lean.x == 0.0 ? 0.0 : -lean.y * p.y / lean.x;
                foot = p.x > 0.0 ? std::clamp(foot, 0.0, p.x) : std::clamp(foot, p.x, 0.0);
                const auto between = [&](double a, double b) {
                    if (a == b) return 0.0;
                    return (b - a) * byGauss([&](double v) {
                               return walk.lengthAt({a + (b - a) * v, p.y}, lean);
                           });
                };
                return (between(0.0, foot) + between(foot, p.x)) * seenWay(u).y;
            },
            places);
    };
    for (const auto& entity : outline) {
        if (const auto* line = dynamic_cast<const draft::DraftLine*>(entity.get())) {
            const Vec2 a = line->start(), by = line->end() - line->start();
            add([=](double u) { return a + by * u; }, [=](double) { return by; });
            continue;
        }
        Vec2 middle;
        double radius = 0.0, first = 0.0, turn = 2 * kPi;
        if (const auto* arc = dynamic_cast<const draft::DraftArc*>(entity.get())) {
            middle = arc->center();
            radius = arc->radius();
            first = arc->startAngle();
            turn = arc->sweepAngle();
        } else if (const auto* round = dynamic_cast<const draft::DraftCircle*>(entity.get())) {
            middle = round->center();
            radius = round->radius();
        } else {
            throw std::logic_error("no line, arc or circle");
        }
        add(
            [=](double u) {
                const double angle = first + turn * u;
                return middle + Vec2(std::cos(angle), std::sin(angle)) * radius;
            },
            [=](double u) {
                const double angle = first + turn * u;
                return Vec2(-std::sin(angle), std::cos(angle)) * (radius * turn);
            });
    }
    sizes.volume = std::abs(sizes.volume);
    return sizes;
}

// ---- The catalogue

struct SweepCase {
    std::string name;
    /// The outlines, each counter-clockwise and in order; those after the first are holes in it, or
    /// others beside it.
    std::vector<Entities> outlines;
    bool isHoled = false;
    draft::SketchPlane plane;
    Walk walk;
    Faces faces;

    Entities profile() const {
        Entities all;
        for (const Entities& outline : outlines) {
            all.insert(all.end(), outline.begin(), outline.end());
        }
        return all;
    }
    model::SweepPath path() const { return {walk.drawn(), walk.plane}; }

    double volume() const {
        double sum = 0.0;
        for (std::size_t i = 0; i < outlines.size(); ++i) {
            sum += (i > 0 && isHoled ? -1.0 : 1.0) * sizesOf(outlines[i], plane, walk).volume;
        }
        return sum;
    }
    double area() const {
        double sum = 0.0;
        for (std::size_t i = 0; i < outlines.size(); ++i) {
            const SweptSizes sizes = sizesOf(outlines[i], plane, walk);
            sum += sizes.sides;
            if (!walk.isClosed) sum += (i > 0 && isHoled ? -2.0 : 2.0) * sizes.end;
        }
        return sum;
    }
};

/// A path on the floor that starts at the origin and heads along x, and the plane across its start,
/// whose x axis is to the path's right and whose y axis is up; or as if it were turned by @p turned
/// to the left, and leaning forward by @p leaning.
inline Walk onFloor(std::vector<Step> steps, bool isClosed = false) {
    return {{0, 0},
            0.0,
            std::move(steps),
            draft::SketchPlane({0, 0, 0}, {0, 0, 1}, {1, 0, 0}),
            isClosed};
}
inline draft::SketchPlane across(double turned = 0.0, double leaning = 0.0) {
    const Vec3 right{std::sin(turned), -std::cos(turned), 0};
    const Vec3 ahead{std::cos(turned), std::sin(turned), 0};
    return {{0, 0, 0}, ahead * std::cos(leaning) - Vec3{0, 0, 1} * std::sin(leaning), right};
}

/// Sweeps along lines and arcs that run on smoothly or meet in mitres. Every length is @p size
/// times what it says.
inline std::vector<SweepCase> directSweeps(double size = 1.0) {
    std::vector<SweepCase> cases;
    const double s = size;
    const auto box = [s](double w, double h, Vec2 middle = {0, 0}, std::uint64_t id = 1) {
        const double x = 0.5 * w;
        const double y = 0.5 * h;
        std::vector<Vec2> corners{{-x, -y}, {x, -y}, {x, y}, {-x, y}};
        for (Vec2& corner : corners) corner = (corner + middle) * s;
        return outline(corners, id);
    };
    const auto disc = [s](double radius, Vec2 middle = {0, 0}, std::uint64_t id = 1) {
        return circle(middle * s, radius * s, id);
    };
    const auto kite = [s](double radius) {
        auto corners = regular(4, radius * s, 0.0);
        return outline(corners);
    };
    const auto pill = rounded(6 * s, 4 * s, 1 * s);
    const auto add = [&](std::string name, std::vector<Entities> outlines, Walk walk, Faces faces,
                         bool isHoled = false, draft::SketchPlane plane = across()) {
        for (Step& step : walk.steps) step = step.times(s);
        walk.from = walk.from * s;
        cases.push_back(
            {std::move(name), std::move(outlines), isHoled, plane, std::move(walk), faces});
    };
    const double quarter = kPi / 2;

    // S1: along a line.
    add("a bar", {box(6, 4)}, onFloor({go(20)}), {.flat = 4});
    add("a rod", {disc(3)}, onFloor({go(20)}), {.cylinders = 1});
    add("a rounded bar beside its path", {rounded(6 * s, 4 * s, 1 * s, 1, Vec2(9, 2) * s)},
        onFloor({go(20)}), {.flat = 4, .cylinders = 4});

    // S2: lines that meet at a corner.
    add("a bar round a corner", {box(6, 4)}, onFloor({go(20), corner(quarter), go(15)}),
        {.flat = 6});
    add("a rod round a corner", {disc(3)}, onFloor({go(20), corner(-0.7), go(15)}),
        {.cylinders = 2});
    add("a rounded bar round corners both ways", {pill},
        onFloor({go(20), corner(1.1), go(15), corner(-0.8), go(12)}),
        {.flat = 2 + 2 * 3, .cylinders = 4 * 3});
    add("a bar round a sharp corner", {box(2, 4)}, onFloor({go(20), corner(2.6), go(25)}),
        {.flat = 6});
    add("a bar on edge round a corner", {kite(3)}, onFloor({go(20), corner(quarter), go(15)}),
        {.flat = 8});

    // S3: arcs that run on smoothly.
    add("a bar round a bend", {box(6, 4)}, onFloor({go(20), bend(10, quarter), go(15)}),
        {.flat = 2 + 4, .cylinders = 2});
    add("a pipe round a bend", {disc(3)}, onFloor({go(20), bend(10, -quarter), go(15)}),
        {.cylinders = 2, .rings = 1});
    add("a bar on edge round a bend", {kite(3)}, onFloor({go(5), bend(10, 2.0), go(5)}),
        {.flat = 8, .cones = 4});
    add("a rounded bar round an S", {pill}, onFloor({bend(12, 1.3), bend(9, -2.1)}),
        {.flat = 2, .cylinders = 4, .rings = 8});
    add("a pipe most of the way round", {disc(3)}, onFloor({bend(10, 5.5)}), {.rings = 1});
    add("a half disc whose bend's axis goes through its circle", {[&] {
            // The far side of a circle about a place past the axis: the bend's axis is 6 to the
            // left, which is x = -6 here.
            Entities half{std::make_shared<draft::DraftArc>(Vec2(-7, 0) * s, 5 * s, -0.9, 0.9)};
            const Vec2 foot = Vec2(-7, 0) * s + Vec2(std::cos(0.9), -std::sin(0.9)) * (5 * s);
            half.push_back(std::make_shared<draft::DraftLine>(Vec2(foot.x, -foot.y), foot));
            half[0]->setId(1);
            half[1]->setId(2);
            return half;
        }()},
        onFloor({bend(6, 2.0)}), {.cylinders = 1, .rings = 1});

    // S5, along lines: a profile that is not square to the path.
    add("a rod cut at a slant", {disc(3)}, onFloor({go(20)}), {.splines = 1}, false, across(0.5));
    add("a bar cut at a slant both ways", {box(6, 4)}, onFloor({go(20), corner(quarter), go(15)}),
        {.flat = 6}, false, across(0.4, 0.3));
    add("a rounded bar cut at a slant", {pill}, onFloor({go(20), corner(-0.6), go(15)}),
        {.flat = 2 + 2 * 2, .splines = 4 * 2}, false, across(-0.4));
    add("a bar cut at a slant, a bend further on", {box(6, 4)},
        onFloor({go(20), bend(10, quarter), go(15)}), {.flat = 2 + 4, .cylinders = 2}, false,
        across(0.5));
    add("a rod cut at a slant, a bend further on", {disc(3)},
        onFloor({go(20), bend(10, quarter), go(15)}), {.splines = 3}, false, across(0.5));

    // S6: holes, and several outlines.
    add("a square tube round a bend and a corner", {box(6, 4), box(5, 3, {0, 0}, 11)},
        onFloor({go(20), bend(10, quarter), go(15), corner(-quarter), go(9)}),
        {.flat = 4 + 2 * 6, .cylinders = 4}, true);
    add("a pipe with a bore", {disc(3), disc(2, {0, 0}, 11)},
        onFloor({go(20), bend(10, quarter), go(15)}), {.cylinders = 4, .rings = 2}, true);
    add("two bars side by side", {box(3, 4, {-4, 0}), box(3, 4, {4, 0}, 11)},
        onFloor({go(20), corner(0.5), go(15)}), {.flat = 2 * 6});

    // S7: closed paths.
    add("a frame", {box(2, 3)},
        onFloor({go(15), corner(quarter), go(20), corner(quarter), go(30), corner(quarter), go(20),
                 corner(quarter), go(15)},
                true),
        {.flat = 2 + 8});
    add("a frame of rods", {disc(1.5)},
        onFloor({go(15), corner(quarter), go(20), corner(quarter), go(30), corner(quarter), go(20),
                 corner(quarter), go(15)},
                true),
        {.cylinders = 4});
    add("a gasket", {box(2, 3)},
        onFloor({go(10), bend(5, quarter), go(10), bend(5, quarter), go(20), bend(5, quarter),
                 go(10), bend(5, quarter), go(10)},
                true),
        {.flat = 2 + 8, .cylinders = 8});
    add("a ring", {disc(3)}, onFloor({bend(10, 2 * kPi)}, true), {.rings = 1});
    add("a ring of square section", {box(6, 4)}, onFloor({bend(10, -2 * kPi)}, true),
        {.flat = 2, .cylinders = 2});
    add("a ring on edge", {kite(3)}, onFloor({bend(10, 2 * kPi)}, true), {.cones = 4});
    add("a hollow ring", {disc(3), disc(2, {0, 0}, 11)}, onFloor({bend(10, 2 * kPi)}, true),
        {.rings = 2}, true);
    return cases;
}

/// Sweeps with corners at a curve: an arc that meets its neighbour at an angle, or an end that is
/// slanted on one. On the inside of such a corner each place stops where its two ways cross.
inline std::vector<SweepCase> bentSweeps(double size = 1.0) {
    std::vector<SweepCase> cases;
    const double s = size, quarter = kPi / 2;
    const auto box = [s](double w, double h, Vec2 middle = {0, 0}, std::uint64_t id = 1) {
        std::vector<Vec2> corners{
            {-w / 2, -h / 2}, {w / 2, -h / 2}, {w / 2, h / 2}, {-w / 2, h / 2}};
        for (Vec2& corner : corners) corner = (corner + middle) * s;
        return outline(corners, id);
    };
    const auto disc = [s](double radius, std::uint64_t id = 1) {
        return circle({0, 0}, radius * s, id);
    };
    const auto add = [&](std::string name, std::vector<Entities> outlines, Walk walk,
                         bool isHoled = false, draft::SketchPlane plane = across()) {
        for (Step& step : walk.steps) step = step.times(s);
        cases.push_back(
            {std::move(name), std::move(outlines), isHoled, plane, std::move(walk), {}});
    };
    // S4: an arc that meets a line at an angle, bending away from the corner and into it.
    const std::vector<Step> away{go(20), corner(0.6), bend(30, -1.0)};
    const std::vector<Step> into{go(20), corner(0.6), bend(30, 1.0)};
    add("a bar into an arc that bends back", {box(6, 4)}, onFloor(away));
    add("a bar into an arc that bends on", {box(6, 4)}, onFloor(into));
    add("a rod into an arc that bends back", {disc(3)}, onFloor(away));
    add("a rod into an arc that bends on", {disc(3)}, onFloor(into));
    add("a pipe into an arc", {disc(3), disc(2, 11)}, onFloor(into), true);
    add("a bar from an arc to an arc", {box(6, 4)},
        onFloor({bend(30, 0.8), corner(-0.9), bend(25, 0.9)}));
    add("a rod from an arc to an arc", {disc(3)},
        onFloor({bend(30, 0.8), corner(-0.9), bend(25, -0.9)}));
    add("a rounded bar through two such corners", {rounded(6 * s, 4 * s, 1 * s)},
        onFloor({go(20), corner(-0.5), bend(30, 1.0), corner(-0.5), go(20)}));
    // S5: ends that are slanted on an arc.
    add("a bar cut at a slant on a bend", {box(6, 4)}, onFloor({bend(30, 1.2)}), false,
        across(0.4));
    add("a rod cut at a slant on a bend", {disc(3)}, onFloor({bend(30, -1.2), go(10)}), false,
        across(0.4));
    add("a bar cut at a slant upwards on a bend", {box(6, 4)}, onFloor({bend(30, 1.2)}), false,
        across(0.0, 0.4));
    // S7: closed paths with corners at arcs.
    add("a D", {box(4, 3)},
        onFloor({go(15), corner(quarter), bend(15, kPi), corner(quarter), go(15)}, true));
    add("a rod round a D", {disc(2)},
        onFloor({go(15), corner(quarter), bend(15, kPi), corner(quarter), go(15)}, true));
    return cases;
}

/// Sweeps along splines (S8), open and closed, alone and beside lines and arcs, which they run on
/// from smoothly or meet at an angle. The flat faces are told apart where all runs on smoothly.
inline std::vector<SweepCase> splineSweeps(double size = 1.0) {
    std::vector<SweepCase> cases;
    const double s = size;
    const auto box = [s](double w, double h, Vec2 middle = {0, 0}, std::uint64_t id = 1) {
        std::vector<Vec2> corners{
            {-w / 2, -h / 2}, {w / 2, -h / 2}, {w / 2, h / 2}, {-w / 2, h / 2}};
        for (Vec2& corner : corners) corner = (corner + middle) * s;
        return outline(corners, id);
    };
    const auto disc = [s](double radius, Vec2 middle = {0, 0}, std::uint64_t id = 1) {
        return circle(middle * s, radius * s, id);
    };
    const auto pill = rounded(6 * s, 4 * s, 1 * s);
    const auto add = [&](std::string name, std::vector<Entities> outlines, Walk walk,
                         Faces faces = {}, bool isHoled = false,
                         draft::SketchPlane plane = across()) {
        for (Step& step : walk.steps) step = step.times(s);
        cases.push_back(
            {std::move(name), std::move(outlines), isHoled, plane, std::move(walk), faces});
    };
    // One that bends both ways, and one that starts and ends straight.
    const Step snake = wave({{-20, 0}, {0, 0}, {20, 5}, {40, -5}, {60, 20}, {85, 10}, {100, 30}});
    const Step ess =
        wave({{-10, 0}, {0, 0}, {10, 0}, {25, 0}, {40, 20}, {55, 20}, {65, 20}, {75, 20}});
    const Step hook = wave({{-15, 0}, {0, 0}, {15, 5}, {30, 20}, {25, 40}, {10, 50}});
    const Step loop = wave({{0, 0}, {30, 0}, {45, 25}, {30, 50}, {0, 45}, {-20, 25}}, true);
    add("a bar along a spline", {box(6, 4)}, onFloor({snake}), {.flat = 2, .splines = 2});
    add("a rod along a spline", {disc(3)}, onFloor({snake}), {.splines = 1});
    add("a rounded bar along a spline", {pill}, onFloor({hook}), {.flat = 2, .splines = 6});
    add("a pipe along a spline, beside it", {disc(3, {5, 1}), disc(2, {5, 1}, 11)},
        onFloor({snake}), {.splines = 2}, true);
    add("a bar from a line along a spline to a line", {box(6, 4)}, onFloor({go(20), ess, go(15)}),
        {.flat = 6, .splines = 2});
    add("a rod from a line along a spline to a line", {disc(3)}, onFloor({go(20), ess, go(15)}),
        {.cylinders = 2, .splines = 1});
    add("a rod from an arc into a spline", {disc(3)}, onFloor({bend(20, 1.0), hook}),
        {.rings = 1, .splines = 1});
    add("a ring along a spline", {disc(3)}, onFloor({loop}, true), {.splines = 1});
    add("a ring along a spline, of a bar", {box(6, 4)}, onFloor({loop}, true),
        {.flat = 2, .splines = 2});
    add("a hollow ring along a spline", {pill, disc(1, {0, 0}, 21)}, onFloor({loop}, true),
        {.flat = 2, .splines = 7}, true);
    // Corners at a spline.
    add("a bar into a spline at an angle", {box(6, 4)}, onFloor({go(20), corner(0.6), hook}));
    add("a rod into a spline at an angle", {disc(3)}, onFloor({go(20), corner(-0.6), hook}));
    add("a rod out of a spline at an angle", {disc(3)}, onFloor({hook, corner(0.7), go(20)}));
    add("a rounded bar from a spline to an arc", {pill},
        onFloor({hook, corner(-0.7), bend(25, 0.9)}));
    add("a rod from a spline to a spline", {disc(3)}, onFloor({hook, corner(-1.0), snake}));
    // Ends that are slanted on one.
    add("a bar cut at a slant on a spline", {box(6, 4)}, onFloor({hook}), {}, false, across(0.4));
    add("a rod cut at a slant on a spline", {disc(3)}, onFloor({snake}), {}, false, across(-0.3));
    return cases;
}

}  // namespace hz::swept_cases
