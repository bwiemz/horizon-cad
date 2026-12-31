#pragma once

// Lofts along guides whose volume a formula says. No GoogleTest.

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ExactSweptCases.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactLoft.h"

namespace hz::swept_cases {

using model::LoftGuide;

/// The plane through the z axis whose x goes the way @p angle is from the x axis, and whose y goes
/// up.
inline draft::SketchPlane upright(double angle) {
    const Vec3 along{std::cos(angle), std::sin(angle), 0.0};
    return {{0, 0, 0}, along.cross({0, 0, 1}), along};
}

/// An arc from @p from to @p to that is @p bulge off the line between them halfway, to its right.
inline std::shared_ptr<draft::DraftEntity> bow(const Vec2& from, const Vec2& to, double bulge) {
    const Vec2 run = to - from;
    const double half = 0.5 * run.length();
    const double radius = 0.5 * (half * half + bulge * bulge) / std::abs(bulge);
    const Vec2 right = Vec2(run.y, -run.x) / run.length() * (bulge < 0.0 ? -1.0 : 1.0);
    const Vec2 middle = (from + to) * 0.5 - right * (radius - std::abs(bulge));
    const auto angle = [&](const Vec2& at) { return std::atan2(at.y - middle.y, at.x - middle.x); };
    // Counter-clockwise, as arcs are.
    return bulge > 0.0 ? std::make_shared<draft::DraftArc>(middle, radius, angle(from), angle(to))
                       : std::make_shared<draft::DraftArc>(middle, radius, angle(to), angle(from));
}

inline std::shared_ptr<draft::DraftEntity> straight(const Vec2& from, const Vec2& to) {
    return std::make_shared<draft::DraftLine>(from, to);
}

/// What @p f is from @p from to @p to, all in all, by Simpson's rule.
inline double integral(double from, double to, const std::function<double(double)>& f) {
    constexpr int kSteps = 20000;
    const double step = (to - from) / kSteps;
    double sum = f(from) + f(to);
    for (int i = 1; i < kSteps; ++i) sum += f(from + step * i) * (i % 2 == 1 ? 4.0 : 2.0);
    return sum * step / 3.0;
}

/// How far out bow({r, 0}, {r, height}, bulge) is at @p z.
inline double bowAt(double r, double height, double bulge, double z) {
    const double half = 0.5 * height;
    const double radius = 0.5 * (half * half + bulge * bulge) / std::abs(bulge);
    const double by = std::sqrt(radius * radius - (z - half) * (z - half)) - radius;
    return r + bulge + (bulge > 0.0 ? by : -by);
}

struct GuidedCase {
    std::string name;
    std::vector<LoftSection> sections;
    std::vector<LoftGuide> guides;
    model::exact::Between between = model::exact::Between::Straight;
    double volume = 0.0;
    Faces faces;  ///< of its sides
};

/// Every length of them is @p size times what it says.
inline std::vector<GuidedCase> guidedLofts(double size = 1.0) {
    using model::exact::Between;
    const double cube = size * size * size;
    const auto disc = [&](double radius, double height) {
        return LoftSection{circle({0, 0}, radius * size), level(height * size)};
    };
    const auto at = [&](double x, double y) { return Vec2(x * size, y * size); };
    const auto box = [&](double w, double h, double height) {
        return LoftSection{outline({at(-w, -h), at(w, -h), at(w, h), at(-w, h)}),
                           level(height * size)};
    };
    // Beside the z axis, out by @p radius at both ends and @p bulge more halfway.
    const auto side = [&](double angle, double radius, double height, double bulge) {
        return LoftGuide{{bow(at(radius, 0), at(radius, height), bulge * size)}, upright(angle)};
    };
    const auto round = [&](double height, const std::function<double(double)>& radius) {
        return kPi * cube * integral(0, height, [&](double z) { return radius(z) * radius(z); });
    };
    std::vector<GuidedCase> all;
    all.push_back({"a tube goes along one guide",
                   {disc(10, 0), disc(10, 40)},
                   {side(0, 10, 40, 5)},
                   Between::Straight,
                   kPi * 100 * 40 * cube,
                   {.splines = 1}});
    all.push_back({"a vase between two",
                   {disc(10, 0), disc(10, 40)},
                   {side(0, 10, 40, 5), side(kPi, 10, 40, 5)},
                   Between::Straight,
                   round(40, [](double z) { return bowAt(10, 40, 5, z); }),
                   {.splines = 1}});
    all.push_back(
        {"a waist between two in one sketch",
         {disc(10, 0), disc(10, 40)},
         {{{bow(at(10, 0), at(10, 40), -4 * size), bow(at(-10, 40), at(-10, 0), -4 * size)},
           upright(0.3)}},
         Between::Straight,
         round(40, [](double z) { return bowAt(10, 40, -4, z); }),
         {.splines = 1}});
    all.push_back(
        {"an oval between four",
         {disc(10, 0), disc(10, 40)},
         {side(0, 10, 40, 5), side(kPi / 2, 10, 40, -3), side(kPi, 10, 40, 5),
          side(3 * kPi / 2, 10, 40, -3)},
         Between::Straight,
         kPi * cube *
             integral(0, 40, [](double z) { return bowAt(10, 40, 5, z) * bowAt(10, 40, -3, z); }),
         {.splines = 1}});
    {
        // Out along the foot, and up to the rim: a dish whose side starts in the plane of its foot.
        const auto dish = [&](double angle) {
            return LoftGuide{
                {std::make_shared<draft::DraftArc>(at(10, 10), 10 * size, -kPi / 2, 0.0)},
                upright(angle)};
        };
        all.push_back({"a dish that sets out along its foot",
                       {disc(10, 0), disc(20, 10)},
                       {dish(0), dish(kPi)},
                       Between::Straight,
                       kPi * cube * (2000 - 1000.0 / 3.0 + 500 * kPi),
                       {.splines = 1}});
    }
    {
        // Straight up, and then out round an arc.
        const auto horn = [&](double angle) {
            return LoftGuide{
                {straight(at(10, 0), at(10, 20)),
                 std::make_shared<draft::DraftArc>(at(30, 20), 20 * size, kPi - kPi / 3, kPi)},
                upright(angle)};
        };
        const double top = 20 + 20 * std::sin(kPi / 3);
        all.push_back({"a horn along lines and arcs",
                       {disc(10, 0), disc(20, top)},
                       {horn(0.2), horn(0.2 + kPi)},
                       Between::Straight,
                       kPi * cube * 2000 + kPi * cube *
                                               integral(0, 20 * std::sin(kPi / 3),
                                                        [](double z) {
                                                            const double r =
                                                                30 - std::sqrt(400 - z * z);
                                                            return r * r;
                                                        }),
                       {.splines = 1}});
    }
    all.push_back(
        {"a box with a guide at each corner",
         {box(10, 10, 0), box(10, 10, 40)},
         {side(kPi / 4, std::sqrt(200.0), 40, 5), side(3 * kPi / 4, std::sqrt(200.0), 40, 5),
          side(5 * kPi / 4, std::sqrt(200.0), 40, 5), side(7 * kPi / 4, std::sqrt(200.0), 40, 5)},
         Between::Straight,
         cube * integral(0, 40,
                         [](double z) {
                             const double out = bowAt(std::sqrt(200.0), 40, 5, z);
                             return 2 * out * out;
                         }),
         {.splines = 4}});
    all.push_back({"a box between two on its sides",
                   {box(10, 6, 0), box(10, 6, 40)},
                   {side(0, 10, 40, 3), side(kPi, 10, 40, 3)},
                   Between::Straight,
                   cube * integral(0, 40,
                                   [](double z) {
                                       const double by = bowAt(10, 40, 3, z) / 10;
                                       return 240 * by * by;
                                   }),
                   {.splines = 4}});
    all.push_back({"a box widened by four on its sides",
                   {box(10, 6, 0), box(10, 6, 40)},
                   {side(0, 10, 40, 3),
                    side(kPi, 10, 40, 3),
                    {{straight(at(6, 0), at(6, 40))}, upright(kPi / 2)},
                    {{straight(at(6, 0), at(6, 40))}, upright(3 * kPi / 2)}},
                   Between::Straight,
                   cube * integral(0, 40, [](double z) { return 24 * bowAt(10, 40, 3, z); }),
                   {.flat = 2, .splines = 2}});
    {
        // A pipe round a bend, whose sections are square to it.
        const auto pipe = [&](double angle) {
            return LoftSection{circle({0, 0}, 5 * size), bent(20 * size, angle)};
        };
        const auto round90 = [&](double radius) {
            return LoftGuide{
                {std::make_shared<draft::DraftArc>(at(20, 0), radius * size, kPi / 2, kPi)},
                upright(0)};
        };
        const double volume = kPi * kPi * 20 * 25 / 2 * cube;
        all.push_back({"a pipe round a bend along one",
                       {pipe(0), pipe(kPi / 2)},
                       {round90(25)},
                       Between::Straight,
                       volume,
                       {.splines = 1}});
        all.push_back({"a pipe round a bend between two",
                       {pipe(0), pipe(kPi / 2)},
                       {round90(25), round90(15)},
                       Between::Straight,
                       volume,
                       {.splines = 1}});
    }
    for (const Between between : {Between::Smooth, Between::Straight}) {
        const bool isSmooth = between == Between::Smooth;
        const double middle = bowAt(10, 40, 5, 12);
        all.push_back({std::string("a vase through three, ") + (isSmooth ? "smooth" : "straight"),
                       {disc(10, 0), disc(middle, 12), disc(10, 40)},
                       {side(0, 10, 40, 5), side(kPi, 10, 40, 5)},
                       between,
                       round(40, [](double z) { return bowAt(10, 40, 5, z); }),
                       {.splines = isSmooth ? 1 : 2}});
    }
    {
        // A line turned past the middle: what goes with what is where it goes.
        const auto across = [&](double turned) {
            const Vec3 from = Vec3(10, 0, 0) * size;
            const Vec3 to = Vec3(10 * std::cos(turned), 10 * std::sin(turned), 40) * size;
            const Vec3 along = (to - from) / (to - from).length();
            const draft::SketchPlane plane(from, along.cross({1, 0, 0}), along);
            return LoftGuide{{straight({0, 0}, {(to - from).length(), 0})}, plane};
        };
        all.push_back({"circles turned by a line",
                       {disc(10, 0), disc(10, 40)},
                       {across(kPi / 2)},
                       Between::Straight,
                       kPi * 4000 * cube * 2 / 3,
                       {.splines = 1}});
        all.push_back({"a cone along a line where it goes",
                       {disc(10, 0), disc(4, 40)},
                       {{{straight(at(10, 0), at(4, 40))}, upright(1.0)}},
                       Between::Straight,
                       kPi * cube * 40 * (100 + 40 + 16) / 3,
                       {.cones = 1}});
    }
    return all;
}

}  // namespace hz::swept_cases
