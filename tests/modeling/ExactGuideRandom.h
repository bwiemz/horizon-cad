#pragma once

// Lofts along guides drawn at random. No GoogleTest.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactGuideCases.h"
#include "ExactShapes.h"
#include "ExactSweptCases.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactLoft.h"

namespace hz::swept_cases {

/// A cubic from @p from to @p to that sets out towards @p by and comes from @p beside, as the
/// spline that it is.
inline std::shared_ptr<draft::DraftEntity> cubic(const Vec2& from, const Vec2& by,
                                                 const Vec2& beside, const Vec2& to) {
    // Its ends are there three times over, so that it goes through them.
    return std::make_shared<draft::DraftSpline>(
        std::vector<Vec2>{from, from, from, by, beside, to, to, to}, false);
}

/// Where the outline @p drawn, about the origin, is when seen from there at @p angle.
inline Vec2 outAt(const Entities& drawn, double angle) {
    const Vec2 way(std::cos(angle), std::sin(angle));
    double out = 0.0;
    for (const auto& entity : drawn) {
        if (const auto* line = dynamic_cast<const draft::DraftLine*>(entity.get())) {
            const Vec2 run = line->end() - line->start();
            const double across = way.cross(run);
            const double along = line->start().cross(way) / across;
            if (along >= -1e-9 && along <= 1.0 + 1e-9) {
                out = std::max(out, line->start().cross(run) / across);
            }
        } else if (const auto* arc = dynamic_cast<const draft::DraftArc*>(entity.get())) {
            const double by = way.dot(arc->center());
            const double left =
                by * by - arc->center().dot(arc->center()) + arc->radius() * arc->radius();
            if (left < 0.0) continue;
            const Vec2 at = way * (by + std::sqrt(left)) - arc->center();
            const double turn = std::remainder(
                std::atan2(at.y, at.x) - arc->startAngle() - 0.5 * arc->sweepAngle(), 2 * kPi);
            if (std::abs(turn) <= 0.5 * arc->sweepAngle() + 1e-9) {
                out = std::max(out, by + std::sqrt(left));
            }
        } else if (const auto* round = dynamic_cast<const draft::DraftCircle*>(entity.get())) {
            out = std::max(out, round->radius());
        }
    }
    return way * out;
}

/// Two to four sections about 10 across, circles, polygons and rectangles with rounded corners,
/// and one to five guides, which go off to a side the more, the more @p wild it is, from 0 to 1.
/// Two sections may lean and be off to a side as well. Every length is @p size times that.
inline GuidedCase randomGuided(std::mt19937& rng, double wild, double size = 1.0) {
    // One number to a line, wherever it matters which is drawn first.
    const auto real = [&](double lo, double hi) { return boolean_cases::real(rng, lo, hi); };
    const auto whole = [&](int lo, int hi) { return boolean_cases::evenly(rng, lo, hi); };
    const int count = std::max(2, whole(1, 4));
    const int corners = whole(3, 7);
    const int kind = whole(0, 3);
    GuidedCase one;
    one.between =
        whole(0, 1) == 0 ? model::exact::Between::Straight : model::exact::Between::Smooth;
    std::vector<double> turns(static_cast<std::size_t>(corners));
    for (double& turn : turns) turn = wild * real(-0.3, 0.3);
    double height = 0.0;
    for (int k = 0; k < count; ++k) {
        const double radius = 10.0 + wild * real(-5, 5);
        Entities drawn;
        if (kind == 0 || (kind == 3 && k % 2 == 0)) {
            drawn = circle({0, 0}, radius * size);
        } else if (kind == 1) {
            const double other = 10.0 + wild * real(-5, 5);
            const double corner = std::min(radius, other) * real(0.2, 0.6);
            drawn = rounded(2 * radius * size, 2 * other * size, corner * size);
        } else {
            std::vector<Vec2> at;
            for (int i = 0; i < corners; ++i) {
                const double angle = 2 * kPi * (i + turns[static_cast<std::size_t>(i)]) / corners;
                const double out = radius * (1.0 + wild * real(-0.3, 0.3)) * size;
                at.push_back(Vec2(std::cos(angle), std::sin(angle)) * out);
            }
            drawn = outline(at);
        }
        draft::SketchPlane plane = level(height * size);
        if (count == 2) {
            const double tilt = wild * real(0, 0.5);
            const double about = real(0, 2 * kPi);
            const double x = wild * real(-5, 5);
            const double y = wild * real(-5, 5);
            const Vec3 normal(std::sin(tilt) * std::cos(about), std::sin(tilt) * std::sin(about),
                              std::cos(tilt));
            const Vec3 aside = normal.cross(Vec3(0, 1, 0)).cross(normal) * -1.0;
            const Vec3 along = normal.cross(aside);
            plane = {Vec3(x, y, height) * size, normal, along / along.length()};
        }
        one.sections.push_back({std::move(drawn), plane});
        height += real(12, 30);
    }
    const int guides = whole(1, 5);
    const double first = real(0, 2 * kPi);
    // Now and then from a corner to a corner, where all have as many.
    const bool isAtCorners = kind == 2 && whole(0, 1) == 0;
    for (int j = 0; j < guides; ++j) {
        double angle = first + 2 * kPi * (j + 0.3 * real(-1, 1)) / guides;
        if (isAtCorners) {
            if (j >= corners) break;
            angle = 2 * kPi * (j + turns[static_cast<std::size_t>(j)]) / corners;
        }
        if (count == 2) {
            const auto touch = [&](std::size_t k) {
                const LoftSection& section = one.sections[k];
                return section.plane.localToWorld(outAt(section.profile, angle));
            };
            const Vec3 from = touch(0), to = touch(1);
            const double long_ = (to - from).length();
            const Vec3 along = (to - from) / long_;
            const Vec3 out(std::cos(angle), std::sin(angle), 0.0);
            const Vec3 normal = along.cross(out);
            const draft::SketchPlane plane(from, normal / normal.length(), along);
            const double by = wild * real(-6, 6) * size;
            const double beside = wild * real(-6, 6) * size;
            if (whole(0, 1) == 0 && std::abs(by) > 0.01 * size) {
                one.guides.push_back({{bow({0, 0}, {long_, 0}, by)}, plane});
            } else {
                one.guides.push_back(
                    {{cubic({0, 0}, {long_ / 3, by}, {2 * long_ / 3, beside}, {long_, 0})}, plane});
            }
            continue;
        }
        // Up through all of them, one cubic after another.
        std::vector<Vec2> at;
        for (const LoftSection& section : one.sections) {
            at.emplace_back(outAt(section.profile, angle).length(), section.plane.origin().z);
        }
        std::vector<Vec2> ways;
        for (std::size_t k = 0; k < at.size(); ++k) {
            const Vec2 before = at[k == 0 ? 0 : k - 1], after = at[std::min(k + 1, at.size() - 1)];
            const Vec2 way = after - before;
            const Vec2 to = way / way.length() + Vec2(wild * real(-0.5, 0.5), 0.0);
            ways.push_back(to / to.length());
        }
        LoftGuide guide{{}, upright(angle)};
        for (std::size_t k = 1; k < at.size(); ++k) {
            const double third = at[k].distanceTo(at[k - 1]) / 3.0;
            guide.path.push_back(
                cubic(at[k - 1], at[k - 1] + ways[k - 1] * third, at[k] - ways[k] * third, at[k]));
        }
        one.guides.push_back(std::move(guide));
    }
    one.name = std::to_string(count) + " sections, " + std::to_string(one.guides.size()) +
               " guides, " + (one.between == model::exact::Between::Smooth ? "smooth" : "straight");
    return one;
}

}  // namespace hz::swept_cases
