#pragma once

// Lofts drawn at random, with what they are by formula, and whether they run into themselves by a
// mesh of that: nothing here is the kernel's. For the tests, and for longer runs by hand.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactShapes.h"
#include "ExactSweptCases.h"

namespace hz::swept_cases {

/// A loft between sections of as many corners each.
struct RandomLoft {
    LoftCase drawn;
    /// What is round it: between each two sections of a straight one, or once for a smooth one, a
    /// sheet for each side.
    std::vector<std::vector<Sheet>> stretches;
};

/// The point of @p sheet @p u along it and at @p height.
inline Vec3 pointAt(const Sheet& sheet, const Counts& counts, double u, double height) {
    if (height >= 1.0) return sheet.back().at(u)[0];
    const auto of = counts.at(height);
    Vec3 on;
    double w = 0.0;
    for (std::size_t k = 0; k < sheet.size(); ++k) {
        const double weight = of[k][0] * sheet[k].weightAt(u)[0];
        on += sheet[k].at(u)[0] * weight;
        w += weight;
    }
    return on / w;
}

/// Triangles between points, which those beside one another have in common.
struct Mesh {
    std::vector<Vec3> points;
    std::vector<std::array<std::size_t, 3>> triangles;
};

/// The loft as triangles: @p along of them along each side, and @p up up each part between two
/// sections. Its ends are fans about the middle of their corners, which they are to be seen from.
inline Mesh meshOf(const RandomLoft& loft, int along, int up) {
    Mesh mesh;
    const std::size_t round = loft.stretches.front().size() * static_cast<std::size_t>(along);
    std::size_t rows = 0;
    for (const auto& sheets : loft.stretches) {
        const std::vector<double> heights = heightsOf(sheets);
        const Counts counts(heights);
        for (std::size_t level = 0; level + 1 < heights.size(); ++level) {
            // The first row of all, and of each part all but its first.
            for (int k = rows == 0 ? 0 : 1; k <= up; ++k, ++rows) {
                const double height =
                    k == up ? heights[level + 1]
                            : heights[level] + (heights[level + 1] - heights[level]) * k / up;
                for (const Sheet& sheet : sheets) {
                    for (int i = 0; i < along; ++i) {
                        const double u = static_cast<double>(i) / along;
                        mesh.points.push_back(pointAt(sheet, counts, u, height));
                    }
                }
            }
        }
    }
    // A loft that starts or ends at a point has but one there.
    const auto isPoint = [&](std::size_t row) {
        const auto first = mesh.points.begin() + static_cast<std::ptrdiff_t>(row * round);
        return std::all_of(first, first + static_cast<std::ptrdiff_t>(round),
                           [&](const Vec3& p) { return p.distanceTo(*first) < 1e-9; });
    };
    const std::array<bool, 2> isTip{isPoint(0), isPoint(rows - 1)};
    const auto at = [&](std::size_t row, std::size_t i) {
        const bool isAlone = (row == 0 && isTip[0]) || (row + 1 == rows && isTip[1]);
        return row * round + (isAlone ? 0 : i % round);
    };
    const auto add = [&](std::size_t a, std::size_t b, std::size_t c) {
        if (a != b && b != c && c != a) mesh.triangles.push_back({a, b, c});
    };
    for (std::size_t row = 0; row + 1 < rows; ++row) {
        for (std::size_t i = 0; i < round; ++i) {
            add(at(row, i), at(row, i + 1), at(row + 1, i + 1));
            add(at(row, i), at(row + 1, i + 1), at(row + 1, i));
        }
    }
    for (const bool isTop : {false, true}) {
        if (isTip[isTop ? 1 : 0]) continue;
        Vec3 middle;
        const auto& sheets = isTop ? loft.stretches.back() : loft.stretches.front();
        for (const Sheet& sheet : sheets) middle += (isTop ? sheet.back() : sheet.front()).from;
        mesh.points.push_back(middle / static_cast<double>(sheets.size()));
        const std::size_t row = isTop ? rows - 1 : 0;
        for (std::size_t i = 0; i < round; ++i) {
            mesh.triangles.push_back({mesh.points.size() - 1, at(row, i), at(row, i + 1)});
        }
    }
    return mesh;
}

/// How many times an edge of a triangle of @p mesh goes through another. Two that have a corner in
/// common cross where the side of one across from it goes through the other, as they do at a fold;
/// two with a side in common are not looked at.
inline int crossingsOf(const Mesh& mesh) {
    struct Box {
        Vec3 lo, hi;
        std::size_t of;
    };
    std::vector<Box> boxes;
    for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
        const auto& [a, b, c] = mesh.triangles[t];
        const Vec3 &p = mesh.points[a], &q = mesh.points[b], &r = mesh.points[c];
        boxes.push_back(
            {{std::min({p.x, q.x, r.x}), std::min({p.y, q.y, r.y}), std::min({p.z, q.z, r.z})},
             {std::max({p.x, q.x, r.x}), std::max({p.y, q.y, r.y}), std::max({p.z, q.z, r.z})},
             t});
    }
    std::sort(boxes.begin(), boxes.end(),
              [](const Box& a, const Box& b) { return a.lo.x < b.lo.x; });
    using Triangle = std::array<std::size_t, 3>;
    const auto goesThrough = [&](const Vec3& from, const Vec3& to, const Triangle& t) {
        constexpr double kClear = 1e-9;  // of the lengths
        const Vec3 &a = mesh.points[t[0]], &b = mesh.points[t[1]], &c = mesh.points[t[2]];
        const Vec3 way = to - from, ab = b - a, ac = c - a;
        const Vec3 p = way.cross(ac);
        const double all = ab.dot(p);
        // Along it but for rounding: beside one another in one plane, or nearly.
        if (std::abs(all) < 1e-12 * way.length() * ab.length() * ac.length()) return false;
        const Vec3 off = from - a;
        const double u = off.dot(p) / all;
        const Vec3 q = off.cross(ab);
        const double v = way.dot(q) / all, along = ac.dot(q) / all;
        return u > kClear && v > kClear && u + v < 1 - kClear && along > kClear &&
               along < 1 - kClear;
    };
    const auto isOf = [](std::size_t point, const Triangle& t) {
        return std::find(t.begin(), t.end(), point) != t.end();
    };
    const auto sidesThrough = [&](const Triangle& one, const Triangle& other) {
        int count = 0;
        for (std::size_t k = 0; k < 3; ++k) {
            const std::size_t from = one[k], to = one[(k + 1) % 3];
            if (isOf(from, other) || isOf(to, other)) continue;
            count += goesThrough(mesh.points[from], mesh.points[to], other) ? 1 : 0;
        }
        return count;
    };
    int count = 0;
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        for (std::size_t j = i + 1; j < boxes.size() && boxes[j].lo.x <= boxes[i].hi.x; ++j) {
            const Box &a = boxes[i], &b = boxes[j];
            if (a.lo.y > b.hi.y || b.lo.y > a.hi.y || a.lo.z > b.hi.z || b.lo.z > a.hi.z) continue;
            const Triangle &one = mesh.triangles[a.of], &other = mesh.triangles[b.of];
            count += sidesThrough(one, other) + sidesThrough(other, one);
        }
    }
    return count;
}

/// Two to five sections of three to eight corners each, one over the other but off to a side and
/// leaning, the more so and the less even the more @p wild it is, from 0 to 1. Each corner is seen
/// from the middle, one side in three is an arc, or none is where it is not to be @p round, and it
/// is plain which corners go together.
inline RandomLoft randomLoft(std::mt19937& rng, double wild, bool round = true) {
    // One number to a line, wherever it matters which is drawn first: a seed is to be the same loft
    // with every compiler.
    const auto real = [&](double lo, double hi) { return boolean_cases::real(rng, lo, hi); };
    const auto whole = [&](int lo, int hi) { return boolean_cases::evenly(rng, lo, hi); };
    const int corners = whole(3, 8), count = whole(2, 5);
    const double part = 2 * kPi / corners;
    std::vector<std::vector<Run>> sections;
    RandomLoft loft;
    loft.drawn.between =
        whole(0, 1) == 0 ? model::exact::Between::Straight : model::exact::Between::Smooth;
    Vec3 middle;
    while (sections.size() < static_cast<std::size_t>(count)) {
        const double tilt = wild * real(0, 0.7), about = real(0, 2 * kPi);
        const Vec3 normal(std::sin(tilt) * std::cos(about), std::sin(tilt) * std::sin(about),
                          std::cos(tilt));
        const Vec3 aside = normal.cross(Vec3(0.3, 1, 0.2));
        const draft::SketchPlane plane(middle, normal, aside / aside.length());
        std::vector<Vec2> at;
        const double first = part * real(-0.2, 0.2);
        for (int i = 0; i < corners; ++i) {
            const double angle = first + part * (i + wild * real(-0.25, 0.25));
            const double out = 5 + wild * real(-3, 3);
            at.push_back(Vec2(std::cos(angle), std::sin(angle)) * out);
        }
        Entities entities;
        std::vector<Run> runs;
        for (std::size_t i = 0; i < at.size(); ++i) {
            const Vec2 a = at[i], b = at[(i + 1) % at.size()];
            const Vec3 from = plane.localToWorld(a);
            if (whole(0, 2) > 0 || !round) {
                entities.push_back(std::make_shared<draft::DraftLine>(a, b));
                runs.push_back(lineRun(from, plane.localToWorld(b)));
            } else {
                // Bulging out: the outline goes round counter-clockwise, with its middle to the
                // left.
                const double turns = real(0.2, corners < 5 ? 2.2 : 1.0);
                const Vec2 half = (b - a) * 0.5;
                const Vec2 centre = a + half + Vec2(-half.y, half.x) / std::tan(0.5 * turns);
                const double start = std::atan2(a.y - centre.y, a.x - centre.x);
                entities.push_back(std::make_shared<draft::DraftArc>(
                    centre, half.length() / std::sin(0.5 * turns), start, start + turns));
                runs.push_back(arcRun(plane.localToWorld(centre), from, plane.normal(), turns));
            }
            entities.back()->setId(100 * sections.size() + i + 1);
        }
        if (!sections.empty()) {
            // What corners have in common with those of the one before it, seen from the middles.
            std::vector<double> common;
            const Vec3 below = loft.drawn.sections.back().plane.origin();
            for (std::size_t turn = 0; turn < runs.size(); ++turn) {
                double sum = 0.0;
                for (std::size_t i = 0; i < runs.size(); ++i) {
                    sum += (sections.back()[i].from - below)
                               .dot(runs[(i + turn) % runs.size()].from - middle);
                }
                common.push_back(sum);
            }
            if (common.front() < 1.2 * *std::max_element(common.begin() + 1, common.end()))
                continue;
        }
        loft.drawn.sections.push_back({entities, plane});
        sections.push_back(std::move(runs));
        const double up = real(3, 10);
        const double y = wild * real(-6, 6);
        const double x = wild * real(-6, 6);
        middle += Vec3(x, y, up);
    }
    loft.drawn.name = std::to_string(corners) + " corners through " + std::to_string(count);
    if (loft.drawn.between == model::exact::Between::Smooth) {
        loft.stretches.push_back(together(sections));
    } else {
        for (std::size_t k = 0; k + 1 < sections.size(); ++k) {
            loft.stretches.push_back(together({sections[k], sections[k + 1]}));
        }
    }
    if (loft.stretches.size() == 1) {
        loft.drawn.volume = volumeThrough(loft.stretches.front());
    } else {
        std::vector<std::vector<Strip>> levels;
        for (const auto& sheets : loft.stretches) {
            auto& strips = levels.emplace_back();
            for (const Sheet& sheet : sheets) strips.push_back({sheet[0], sheet[1]});
        }
        loft.drawn.volume = volumeBetween(levels);
    }
    return loft;
}

}  // namespace hz::swept_cases
