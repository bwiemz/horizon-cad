#pragma once

// Lofts that start or end at a point, with what they hold by formula and the kinds of their sides:
// nothing here is the kernel's. No GoogleTest.

#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "ExactGuideCases.h"
#include "ExactPointRandom.h"
#include "ExactSweptCases.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/modeling/ExactLoft.h"

namespace hz::swept_cases {

/// How far out an arc between (@p r, 0) and (0, @p height) that leaves the line between them by @p
/// bulge halfway, outwards, is at @p z.
inline double bowToAxis(double r, double height, double bulge, double z) {
    const double half = 0.5 * std::hypot(r, height);
    const double radius = 0.5 * (half * half + bulge * bulge) / bulge;
    const Vec2 out(0.5 * height / half, 0.5 * r / half);
    const Vec2 centre = Vec2(0.5 * r, 0.5 * height) - out * (radius - bulge);
    return centre.x + std::sqrt(radius * radius - (z - centre.y) * (z - centre.y));
}

struct PointedCase {
    std::string name;
    std::vector<LoftSection> sections;
    LoftEnds ends;
    std::vector<LoftGuide> guides;
    model::exact::Between between = model::exact::Between::Straight;
    double volume = 0.0;
    Faces faces;  ///< of its sides
};

/// Every length of them is @p size times what it says.
inline std::vector<PointedCase> pointedLofts(double size = 1.0) {
    using model::exact::Between;
    const Between direct = Between::Straight, smooth = Between::Smooth;
    const double cube = size * size * size;
    const auto disc = [&](double radius, double height) {
        return LoftSection{circle({0, 0}, radius * size), level(height * size)};
    };
    const auto at = [&](double x, double y) { return Vec2(x * size, y * size); };
    const auto poly = [&](std::vector<Vec2> corners, double height) {
        for (Vec2& corner : corners) corner = corner * size;
        return LoftSection{outline(corners), level(height * size)};
    };
    const auto sharp = [&](double height, Vec2 aside = {0, 0}) {
        return LoftPoint{height * size, aside * size, false};
    };
    const auto round = [&](double height, Vec2 aside = {0, 0}) {
        return LoftPoint{height * size, aside * size, true};
    };
    const std::vector<Vec2> square{{-6, -6}, {6, -6}, {6, 6}, {-6, 6}};
    const double disc10 = kPi * 100 * cube;  // of 1 high
    std::vector<PointedCase> all;
    // Over one section.
    all.push_back(
        {"a cone", {disc(10, 0)}, {{}, sharp(30)}, {}, direct, disc10 * 10, {.cones = 1}});
    all.push_back({"a cone hanging down",
                   {disc(10, 0)},
                   {sharp(30), {}},
                   {},
                   direct,
                   disc10 * 10,
                   {.cones = 1}});
    all.push_back({"a cone below what it ends at",
                   {disc(10, 0)},
                   {{}, sharp(-30)},
                   {},
                   direct,
                   disc10 * 10,
                   {.cones = 1}});
    all.push_back({"a cone that leans",
                   {disc(10, 0)},
                   {{}, sharp(30, {5, 3})},
                   {},
                   direct,
                   disc10 * 10,
                   {.splines = 1}});
    all.push_back({"a pyramid",
                   {poly(square, 0)},
                   {{}, sharp(20)},
                   {},
                   direct,
                   144 * 20 / 3.0 * cube,
                   {.flat = 4}});
    all.push_back({"a pyramid whose tip is not over it",
                   {poly(square, 0)},
                   {{}, sharp(20, {15, 3})},
                   {},
                   direct,
                   144 * 20 / 3.0 * cube,
                   {.flat = 4}});
    const double plate = (240 - (4 - kPi) * 9) * cube;
    const LoftSection rounder{rounded(20 * size, 12 * size, 3 * size), level(0)};
    all.push_back({"a tip over a rounded plate",
                   {rounder},
                   {{}, sharp(20, {1, 2})},
                   {},
                   direct,
                   plate * 20 / 3.0,
                   {.flat = 4, .splines = 4}});
    all.push_back({"half a ball",
                   {disc(10, 0)},
                   {{}, round(10)},
                   {},
                   direct,
                   disc10 * 20 / 3.0,
                   {.balls = 1}});
    all.push_back({"half an egg",
                   {disc(10, 0)},
                   {round(25), {}},
                   {},
                   direct,
                   disc10 * 50 / 3.0,
                   {.splines = 1}});
    all.push_back({"half an egg that leans",
                   {disc(10, 0)},
                   {{}, round(25, {4, 0})},
                   {},
                   direct,
                   disc10 * 50 / 3.0,
                   {.splines = 1}});
    all.push_back(
        {"a vault", {poly(square, 0)}, {{}, round(9)}, {}, direct, 144 * 6 * cube, {.splines = 4}});
    all.push_back({"a dome over a rounded plate",
                   {rounder},
                   {{}, round(20)},
                   {},
                   direct,
                   plate * 40 / 3.0,
                   {.splines = 8}});
    // Whose middle does not see all of it, or is not in it: the dome is over itself, seen from
    // above.
    const std::vector<Vec2> angle{{0, 0}, {20, 0}, {20, 4}, {4, 4}, {4, 20}, {0, 20}};
    all.push_back({"a dome over an angle",
                   {poly(angle, 0)},
                   {{}, round(15)},
                   {},
                   direct,
                   1440 * cube,
                   {.splines = 6}});
    const std::vector<Vec2> channel{{0, 0},  {16, 0},  {16, 4},  {4, 4},
                                    {4, 16}, {16, 16}, {16, 20}, {0, 20}};
    all.push_back({"a dome over a channel",
                   {poly(channel, 0)},
                   {{}, round(15)},
                   {},
                   direct,
                   1760 * cube,
                   {.splines = 8}});
    // Both ways from one section.
    all.push_back({"a spindle",
                   {disc(10, 0)},
                   {sharp(20), sharp(30)},
                   {},
                   direct,
                   disc10 * 50 / 3.0,
                   {.cones = 2}});
    all.push_back({"a cone with a hollow foot",
                   {disc(10, 0)},
                   {sharp(-10), sharp(30)},
                   {},
                   direct,
                   disc10 * 20 / 3.0,
                   {.cones = 2}});
    all.push_back({"a ball",
                   {disc(10, 0)},
                   {round(10), round(10)},
                   {},
                   direct,
                   disc10 * 40 / 3.0,
                   {.balls = 2}});
    all.push_back({"a ball, smooth",
                   {disc(10, 0)},
                   {round(10), round(10)},
                   {},
                   smooth,
                   disc10 * 40 / 3.0,
                   {.balls = 2}});
    all.push_back({"a smooth spindle",
                   {disc(10, 0)},
                   {sharp(10), sharp(10)},
                   {},
                   smooth,
                   disc10 * 20 * 8 / 15.0,
                   {.splines = 1}});
    // Past the last of more.
    all.push_back({"a pin with a round end",
                   {disc(10, 0), disc(10, 40)},
                   {{}, round(10)},
                   {},
                   direct,
                   disc10 * (40 + 20 / 3.0),
                   {.cylinders = 1, .balls = 1}});
    all.push_back({"a pin with a round end, smooth",
                   {disc(10, 0), disc(10, 100)},
                   {{}, round(10)},
                   {},
                   smooth,
                   disc10 * (100 + 20 / 3.0),
                   {.cylinders = 1, .balls = 1}});
    all.push_back({"a pencil",
                   {disc(10, 0), disc(10, 40)},
                   {sharp(-2), sharp(20)},
                   {},
                   direct,
                   disc10 * (40 - 2 / 3.0 + 20 / 3.0),
                   {.cylinders = 1, .cones = 2}});
    {
        // From (10, 0) by (8, 20), on round (6, 40) to (0, 40): an ellipse sheared.
        const double cap = integral(0, 0.5 * kPi, [](double t) {
            const double r = 2 + 6 * std::cos(t) - 2 * std::sin(t);
            return r * r * 20 * std::cos(t);
        });
        all.push_back({"a cone cut off that goes on round",
                       {disc(10, 0), disc(8, 20)},
                       {{}, round(20)},
                       {},
                       smooth,
                       kPi * cube * (20 * (100 + 80 + 64) / 3.0 + cap),
                       {.cones = 1, .splines = 1}});
    }
    {
        const std::vector<std::vector<Run>> rows{
            runsOfCircle({0, 0}, 10 * size, level(0)),
            runsOfCircle({0, 0}, 8 * size, level(20 * size)),
            drawnTo(runsOfCircle({0, 0}, 8 * size, level(0)), {size, 0, 40 * size})};
        all.push_back({"a smooth nose",
                       {disc(10, 0), disc(8, 20)},
                       {{}, sharp(20, {1, 0})},
                       {},
                       smooth,
                       volumeThrough(together(rows)),
                       {.splines = 1}});
    }
    // Along guides, which all go through the tip.
    const auto side = [&](double angleOf, double bulge) {
        return LoftGuide{{bow(at(10, 0), at(0, 30), bulge * size)}, upright(angleOf)};
    };
    const auto line = [&](Vec2 from, Vec2 to) {
        return straight(at(from.x, from.y), at(to.x, to.y));
    };
    all.push_back({"a cone along a line",
                   {disc(10, 0)},
                   {{}, sharp(30)},
                   {{{line({10, 0}, {0, 30})}, upright(0.4)}},
                   direct,
                   disc10 * 10,
                   {.cones = 1}});
    all.push_back({"a cone along two lines in one sketch",
                   {disc(10, 0)},
                   {{}, round(30)},
                   {{{line({10, 0}, {0, 30}), line({0, 30}, {-10, 0})}, upright(0.4)}},
                   direct,
                   disc10 * 10,
                   {.cones = 1}});
    const double ogive = kPi * cube * integral(0, 30, [](double z) {
                             const double r = bowToAxis(10, 30, 2, z);
                             return r * r;
                         });
    all.push_back({"a nose along one arc",
                   {disc(10, 0)},
                   {{}, sharp(30)},
                   {side(0, 2)},
                   direct,
                   ogive,
                   {.splines = 1}});
    all.push_back({"a nose between three arcs",
                   {disc(10, 0)},
                   {{}, sharp(30)},
                   {side(0, 2), side(2 * kPi / 3, 2), side(4 * kPi / 3, 2)},
                   direct,
                   ogive,
                   {.splines = 1}});
    // One over the top is two.
    const LoftGuide over{{std::make_shared<draft::DraftArc>(Vec2{0, 0}, 10 * size, 0.0, kPi)},
                         upright(0)};
    all.push_back({"half a ball along an arc over it",
                   {disc(10, 0)},
                   {{}, sharp(10)},
                   {over},
                   direct,
                   disc10 * 20 / 3.0,
                   {.splines = 1}});
    const std::vector<Vec2> strip{{-10, -4}, {10, -4}, {10, 4}, {-10, 4}};
    // At each height all of the strip is as much smaller as the arc is nearer to the axis.
    all.push_back({"a vault along an arc over it",
                   {poly(strip, 0)},
                   {{}, sharp(10)},
                   {over},
                   direct,
                   160 * 20 / 3.0 * cube,
                   {.splines = 4}});
    return all;
}

}  // namespace hz::swept_cases
