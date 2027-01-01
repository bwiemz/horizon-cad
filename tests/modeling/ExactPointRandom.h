#pragma once

// Lofts that start or end at a point drawn at random, with what they are by formula, and a mesh of
// them: nothing here is the kernel's. No GoogleTest.

#include <cmath>
#include <cstddef>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactShapes.h"
#include "ExactSweptCases.h"
#include "ExactSweptRandom.h"
#include "horizon/modeling/ExactLoft.h"

namespace hz::swept_cases {

using model::LoftEnds;
using model::LoftPoint;

/// A loft from or to a point, or both.
struct PointedLoft {
    std::string name;
    model::exact::Between between = model::exact::Between::Straight;
    std::vector<LoftSection> sections;
    LoftEnds ends;
    std::optional<Vec3> start, end;  ///< where the points are
    /// What it holds, and it as sheets for a mesh; none of a smooth one with a rounded point past
    /// a section that others are before, whose dome sets out as they come there.
    std::optional<double> volume;
    std::vector<std::vector<Sheet>> stretches;
};

/// The runs of the outline @p drawn, of lines and arcs, on @p plane.
inline std::vector<Run> runsOf(const Entities& drawn, const draft::SketchPlane& plane) {
    std::vector<Run> runs;
    for (const auto& entity : drawn) {
        if (const auto* line = dynamic_cast<const draft::DraftLine*>(entity.get())) {
            runs.push_back(
                lineRun(plane.localToWorld(line->start()), plane.localToWorld(line->end())));
        } else if (const auto* arc = dynamic_cast<const draft::DraftArc*>(entity.get())) {
            const Vec2 from(std::cos(arc->startAngle()), std::sin(arc->startAngle()));
            runs.push_back(arcRun(plane.localToWorld(arc->center()),
                                  plane.localToWorld(arc->center() + from * arc->radius()),
                                  plane.normal(), arc->sweepAngle()));
        }
    }
    return runs;
}

/// The middle of an outline, each part of it counting for its length, and what it encloses.
struct Outlined {
    Vec3 middle;
    double area = 0.0;
};

inline Outlined outlinedBy(const std::vector<Run>& runs, const Vec3& normal) {
    Outlined of;
    double length = 0.0;
    Vec3 sum, twice;
    const Vec3 about = runs.front().from;
    for (const Run& run : runs) {
        const Vec3 a = run.from - about, b = run.to - about;
        twice += a.cross(b);
        if (!run.isRound) {
            const double size = run.from.distanceTo(run.to);
            sum += (run.from + run.to) * (0.5 * size);
            length += size;
            continue;
        }
        const double r = run.x.length(), t = run.turns;
        sum += (run.middle * t + run.x * std::sin(t) + run.y * (1.0 - std::cos(t))) * r;
        length += r * t;
        of.area += 0.5 * r * r * (t - std::sin(t));
    }
    of.middle = sum / length;
    of.area += 0.5 * twice.dot(normal);
    return of;
}

/// @p runs at @p part of their size about @p middle, and moved by @p by.
inline std::vector<Run> shrunk(const std::vector<Run>& runs, const Vec3& middle, double part,
                               const Vec3& by) {
    std::vector<Run> made;
    const auto at = [&](const Vec3& p) { return middle + (p - middle) * part + by; };
    for (Run run : runs) {
        run.from = at(run.from);
        run.to = at(run.to);
        run.middle = at(run.middle);
        run.x = run.x * part;
        run.y = run.y * part;
        made.push_back(run);
    }
    return made;
}

/// All of @p runs at @p point: they are what they were, drawn to nothing.
inline std::vector<Run> drawnTo(const std::vector<Run>& runs, const Vec3& point) {
    return shrunk(runs, point, 0.0, {});
}

/// A random loft, or now and then its first section only, that starts or ends at a point, or does
/// both: up to twice as far from the section there as that is wide, now and then below it, and off
/// to a side the more, the more @p wild it is.
inline PointedLoft randomPointed(std::mt19937& rng, double wild) {
    const auto real = [&](double lo, double hi) { return boolean_cases::real(rng, lo, hi); };
    const auto whole = [&](int lo, int hi) { return boolean_cases::evenly(rng, lo, hi); };
    RandomLoft drawn = randomLoft(rng, wild);
    PointedLoft one;
    one.between = drawn.drawn.between;
    one.sections = std::move(drawn.drawn.sections);
    double volume = drawn.drawn.volume;
    if (whole(0, 2) == 0) {
        one.sections.resize(1);
        volume = 0.0;
        drawn.stretches.clear();
    }
    std::vector<std::vector<Run>> rows;
    for (const LoftSection& section : one.sections) {
        rows.push_back(runsOf(section.profile, section.plane));
    }
    const int which = whole(0, 2);
    const bool isSmooth = one.between == model::exact::Between::Smooth;
    std::vector<std::vector<Sheet>> before, after;
    const auto tip = [&](bool isEnd) {
        const std::size_t k = isEnd ? one.sections.size() - 1 : 0;
        const draft::SketchPlane& plane = one.sections[k].plane;
        const Outlined of = outlinedBy(rows[k], plane.normal());
        LoftPoint point;
        point.height = real(2, 20);
        if (whole(0, 5) == 0) point.height *= -0.2;
        const double x = wild * real(-5, 5);
        const double y = wild * real(-5, 5);
        point.aside = {x, y};
        point.isRounded = whole(0, 1) == 1;
        const Vec3 axis = plane.xAxis() * x + plane.yAxis() * y +
                          plane.normal() * (isEnd ? point.height : -point.height);
        volume += of.area * point.height * (point.isRounded ? 2.0 : 1.0) / 3.0;
        // A dome as so many slices of it.
        const int parts = point.isRounded ? 12 : 1;
        std::vector<Run> last = rows[k];
        for (int i = 1; i <= parts; ++i) {
            const double angle = 0.5 * kPi * i / parts;
            std::vector<Run> next =
                i == parts ? drawnTo(rows[k], of.middle + axis)
                           : shrunk(rows[k], of.middle, std::cos(angle), axis * std::sin(angle));
            if (isEnd) {
                after.push_back(together({last, next}));
            } else {
                before.insert(before.begin(), together({next, last}));
            }
            last = std::move(next);
        }
        (isEnd ? one.end : one.start) = of.middle + axis;
        (isEnd ? one.ends.end : one.ends.start) = point;
    };
    if (which != 1) tip(false);
    if (which != 0) tip(true);

    one.name = std::to_string(rows.front().size()) + " corners through " +
               std::to_string(rows.size()) + (isSmooth ? ", smooth" : ", straight");
    for (const bool isEnd : {false, true}) {
        const auto& point = isEnd ? one.ends.end : one.ends.start;
        if (!point) continue;
        one.name += std::string(isEnd ? ", to a " : ", from a ") +
                    (point->isRounded ? "rounded" : "sharp") + " point" +
                    (point->height < 0.0 ? " in a hollow" : "");
    }
    const bool hasRounded =
        (one.ends.start && one.ends.start->isRounded) || (one.ends.end && one.ends.end->isRounded);
    const std::size_t count = rows.size() + (one.start ? 1 : 0) + (one.end ? 1 : 0);
    if (isSmooth && count > 2) {
        if (hasRounded) return one;
        if (one.start) rows.insert(rows.begin(), drawnTo(rows.front(), *one.start));
        if (one.end) rows.push_back(drawnTo(rows.back(), *one.end));
        one.stretches = {together(rows)};
        one.volume = volumeThrough(one.stretches.front());
        return one;
    }
    one.stretches = std::move(before);
    for (auto* more : {&drawn.stretches, &after}) {
        for (auto& stretch : *more) one.stretches.push_back(std::move(stretch));
    }
    // Of one section with a hollow and nothing else, that is what is in the hollow.
    one.volume = std::abs(volume);
    return one;
}

}  // namespace hz::swept_cases
