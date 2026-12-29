#pragma once

// Sweeps drawn at random, with what they are by formula (ExactSweepCases.h), and whether they run
// into themselves by a mesh of that: nothing here is the kernel's. For the tests, and for longer
// runs by hand.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactSweepCases.h"
#include "ExactSweptRandom.h"

namespace hz::swept_cases {

/// A path of one to five lines and arcs, some of which meet at an angle, and a profile that may
/// be beside it, or slanted to it. @p corners is how often an arc meets its neighbour so, and
/// @p splines how often a curve is a spline and no arc.
inline SweepCase randomSweep(unsigned seed, double corners = 0.25, double splines = 0.0) {
    std::mt19937 random(seed);
    // One number to a line, wherever it matters which is drawn first: a seed is to be the same
    // sweep with every compiler.
    const auto from = [&](double least, double most) {
        return boolean_cases::real(random, least, most);
    };
    const auto chance = [&](double often) { return from(0.0, 1.0) < often; };
    const auto sign = [&] { return chance(0.5) ? 1.0 : -1.0; };
    // A spline that turns this way and that: never by much at once, for it to have room inside.
    const auto winding = [&] {
        const int count = 5 + static_cast<int>(from(0.0, 5.0));
        std::vector<Vec2> points{{0, 0}};
        double heading = 0.0;
        for (int i = 1; i < count; ++i) {
            const double step = from(8, 20);
            points.push_back(points.back() + Vec2(std::cos(heading), std::sin(heading)) * step);
            heading += from(-0.8, 0.8);
        }
        return wave(std::move(points));
    };
    SweepCase one;
    one.name = "seed " + std::to_string(seed);
    std::vector<Step> steps;
    const int count = 1 + static_cast<int>(from(0.0, 5.0));
    bool wasLine = false;
    for (int i = 0; i < count; ++i) {
        const bool isLine = chance(0.5);
        if (i > 0 && ((isLine && wasLine) || chance(corners))) {
            const double way = sign();
            steps.push_back(corner(way * from(0.05, 1.8)));
        }
        if (!isLine && splines > 0.0 && chance(splines)) {
            steps.push_back(winding());
        } else if (isLine) {
            steps.push_back(go(from(5, 40)));
        } else {
            const double way = sign();
            const double turn = way * from(0.2, 2.5);
            steps.push_back(bend(from(4, 30), turn));
        }
        wasLine = isLine;
    }
    one.walk = onFloor(std::move(steps));
    Vec2 middle(0, 0);
    if (chance(0.3)) {
        middle.y = from(-3, 3);
        middle.x = from(-5, 5);
    }
    const double kind = from(0.0, 4.0);
    if (kind < 1.0) {
        one.outlines.push_back(circle(middle, from(0.5, 3)));
    } else if (kind < 2.0) {
        const double w = from(1.5, 6), h = from(1.5, 6);
        one.outlines.push_back(rounded(w, h, from(0.1, 0.45) * std::min(w, h), 1, middle));
    } else {
        const int n = 3 + static_cast<int>(from(0.0, 5.0));
        const double first = kind < 3.0 ? kPi / n : from(0, 6);
        one.outlines.push_back(outline(regular(n, from(1, 3.5), first, middle)));
    }
    one.plane = across();
    if (chance(0.4)) {
        const double second = chance(0.5) ? from(-0.5, 0.5) : 0.0;
        one.plane = across(from(-0.8, 0.8), second);
    }
    return one;
}

}  // namespace hz::swept_cases
