#pragma once

// The sweeps of stage 7's catalogue (S1 to S7 of
// docs/superpowers/plans/2026-12-28-exact-kernel-stage7-one-kernel.md): a path is told as one walks
// it, and from that come both what is drawn and what the solid is, worked out here with nothing of
// the kernel's. For the tests and the comparison with OpenCASCADE: no GoogleTest.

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
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactSweep.h"

namespace hz::swept_cases {

// ---- A path as one walks it

/// Straight on for @c length, round a bend of @c radius by @c turn, or on the spot by @c turn;
/// a turn is to the left above 0.
struct Step {
    double length = 0.0, radius = 0.0, turn = 0.0;

    bool isSpot() const { return length == 0.0 && radius == 0.0; }
};
inline Step go(double length) {
    return {length, 0.0, 0.0};
}
inline Step bend(double radius, double turn) {
    return {0.0, radius, turn};
}
inline Step corner(double turn) {
    return {0.0, 0.0, turn};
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
            if (step.length > 0.0) {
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
        return sum - lost(steps.front(), lean, p) - lost(steps.back(), lean * -1.0, p);
    }

private:
    /// How far a place @p left of a corner of @p turn, on the inside of it, is from there along
    /// both steps beside it, in all, where its ways along them cross.
    static double lostTo(const Step& before, double turn, const Step& after, double left) {
        // Along each step from the corner, by an angle or a length: where that is, and how it goes.
        const auto along = [](const Step& step, double b, double by) {
            if (step.radius == 0.0) return std::array<Vec2, 2>{Vec2(by, b), Vec2(1, 0)};
            const double side = step.turn > 0.0 ? 1.0 : -1.0, r = step.radius - side * b;
            return std::array<Vec2, 2>{
                Vec2(r * std::sin(by / r), b + side * r * (1 - std::cos(by / r))),
                Vec2(std::cos(by / r), side * std::sin(by / r))};
        };
        const Vec2 ahead(std::cos(turn), std::sin(turn)), aside(-std::sin(turn), std::cos(turn));
        double one = 0.0, other = 0.0;
        constexpr int kSteps = 8;
        for (int i = 1; i <= kSteps; ++i) {
            const double b = left * i / kSteps;
            for (int k = 0; k < 20; ++k) {
                const auto a = along(before, b, one), c = along(after, b, other);
                const Vec2 off = Vec2(-a[0].x, a[0].y) - ahead * c[0].x - aside * c[0].y;
                const Vec2 goA(-a[1].x, a[1].y), goC = (ahead * c[1].x + aside * c[1].y) * -1.0;
                const double area = goA.cross(goC);
                const double byOne = off.cross(goC) / area, byOther = goA.cross(off) / area;
                one -= byOne;
                other -= byOther;
                if (std::abs(byOne) + std::abs(byOther) < 1e-15 * (std::abs(b) + 1e-300)) break;
            }
        }
        return one + other;
    }
    /// How much of its way along @p step a place @p p of the profile loses to a plane that is
    /// @p lean . p into it at one end: on an arc, where its own way comes through that.
    static double lost(const Step& step, const Vec2& lean, const Vec2& p) {
        const double straight = lean.dot(p);
        if (step.radius == 0.0 || straight <= 0.0) return straight;
        const double side = step.turn > 0.0 ? 1.0 : -1.0, r = step.radius - side * p.x;
        double angle = 0.0;
        for (int i = 0; i < 50; ++i) {
            const double off =
                r * std::sin(angle) - straight - lean.x * side * r * (1 - std::cos(angle));
            const double by = off / (r * std::cos(angle) - lean.x * side * r * std::sin(angle));
            angle -= by;
            if (std::abs(by) < 1e-16) break;
        }
        return r * angle;
    }
};

// ---- What it sweeps, by formula

/// The volume, the area of the sides, and that of one end of what an outline sweeps.
struct SweptSizes {
    double volume = 0.0, sides = 0.0, end = 0.0;
};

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
        for (Step& step : walk.steps) {
            step.length *= s;
            step.radius *= s;
        }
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
        for (Step& step : walk.steps) {
            step.length *= s;
            step.radius *= s;
        }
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

}  // namespace hz::swept_cases
