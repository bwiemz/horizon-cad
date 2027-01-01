#pragma once

// The catalogue of stage 7's lofts and sweeps as cases
// (docs/superpowers/plans/2026-12-28-exact-kernel-stage7-one-kernel.md, "The catalogue"): what is
// drawn, and what the solid is, worked out here with nothing of the kernel's. For the tests and the
// comparison with OpenCASCADE: no GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <numbers>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactLoft.h"

namespace hz::swept_cases {

using math::Vec2;
using math::Vec3;
using model::LoftSection;

inline constexpr double kPi = std::numbers::pi;

using Entities = std::vector<std::shared_ptr<draft::DraftEntity>>;

// ---- What is drawn

/// The closed outline through @p corners, a line from each to the next; numbered from @p id.
inline Entities outline(const std::vector<Vec2>& corners, std::uint64_t id = 1) {
    Entities lines;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        lines.push_back(
            std::make_shared<draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
        lines.back()->setId(id + i);
    }
    return lines;
}

/// The corners of a regular polygon, the first at the angle @p first.
inline std::vector<Vec2> regular(int corners, double radius, double first, Vec2 middle = {0, 0}) {
    std::vector<Vec2> at;
    for (int i = 0; i < corners; ++i) {
        const double angle = first + 2.0 * kPi * i / corners;
        at.push_back(middle + Vec2(std::cos(angle), std::sin(angle)) * radius);
    }
    return at;
}

inline Entities circle(Vec2 middle, double radius, std::uint64_t id = 1) {
    Entities one{std::make_shared<draft::DraftCircle>(middle, radius)};
    one.front()->setId(id);
    return one;
}

/// A rectangle @p width by @p height about @p middle whose corners are rounded with @p radius:
/// lines and arcs in turn, the first line at the foot.
inline Entities rounded(double width, double height, double radius, std::uint64_t id = 1,
                        Vec2 middle = {0, 0}) {
    const double w = 0.5 * width, h = 0.5 * height, r = radius;
    Entities all;
    const auto line = [&](Vec2 a, Vec2 b) {
        if ((b - a).length() > 1e-9 * width) {
            all.push_back(std::make_shared<draft::DraftLine>(middle + a, middle + b));
        }
    };
    const auto arc = [&](Vec2 at, double from) {
        all.push_back(std::make_shared<draft::DraftArc>(middle + at, r, from, from + kPi / 2));
    };
    line({-w + r, -h}, {w - r, -h});
    arc({w - r, -h + r}, -kPi / 2);
    line({w, -h + r}, {w, h - r});
    arc({w - r, h - r}, 0.0);
    line({w - r, h}, {-w + r, h});
    arc({-w + r, h - r}, kPi / 2);
    line({-w, h - r}, {-w, -h + r});
    arc({-w + r, -h + r}, kPi);
    for (std::size_t i = 0; i < all.size(); ++i) all[i]->setId(id + i);
    return all;
}

/// The plane at @p height, across the z axis.
inline draft::SketchPlane level(double height, Vec2 at = {0, 0}) {
    return {{at.x, at.y, height}, {0, 0, 1}, {1, 0, 0}};
}

// ---- What a loft is, by formula

/// A stretch of a section, from 0 to 1: a line, or an arc of so many quarter turns or less, each
/// run through as a rational parabola is. A line runs as the arc does that it goes with. In one, an
/// arc turns as z^2 does, z = (1-u)^2 a + 2u(1-u) + u^2 b, where a and b are the complex numbers of
/// size 1 a quarter of its turn back and on; and a line goes evenly by the weights that has.
struct Run {
    Vec3 from, to;
    double turns = 0.0;  ///< of an arc, or of what a line goes with, in radians
    int least = 1;       ///< as many parabolas at least, where what it goes with needs them
    bool inOne = false;
    Vec3 middle;  ///< an arc's
    bool isRound = false;
    Vec3 x, y;  ///< an arc's: from the middle to its start, and a quarter turn on

    int spans() const {
        if (inOne) return 1;
        return std::max(least, static_cast<int>(std::ceil(std::abs(turns) / (kPi / 2) - 1e-9)));
    }

    /// Where it is, @p f of the way by length.
    Vec3 along(double f) const {
        if (!isRound) return from + (to - from) * f;
        return middle + x * std::cos(f * turns) + y * std::sin(f * turns);
    }

    /// Its weight at @p u, and how that goes on there.
    std::array<double, 2> weightAt(double u) const {
        if (inOne) {
            const auto [x, y] = z(u);
            return {x[0] * x[0] + y[0] * y[0], 2 * (x[0] * x[1] + y[0] * y[1])};
        }
        const int n = spans();
        const double s = u * n - std::min(static_cast<int>(u * n), n - 1);
        const double weight = std::cos(0.5 * turns / n);
        return {(1 - s) * (1 - s) + 2 * s * (1 - s) * weight + s * s,
                n * (-2 * (1 - s) + 2 * (1 - 2 * s) * weight + 2 * s)};
    }

    /// Where it is at @p u, and which way it goes there.
    std::array<Vec3, 2> at(double u) const {
        if (inOne && isRound) {
            const auto [p, q] = z(u);
            const double angle = 0.5 * turns + 2 * std::atan2(q[0], p[0]);
            const double goes = 2 * (p[0] * q[1] - q[0] * p[1]) / (p[0] * p[0] + q[0] * q[0]);
            return {middle + x * std::cos(angle) + y * std::sin(angle),
                    (y * std::cos(angle) - x * std::sin(angle)) * goes};
        }
        if (inOne) {
            // The weights as a polynomial of degree 5 in Bernstein's form, by hand.
            const double c = std::cos(0.25 * turns), d = (2 + std::cos(0.5 * turns)) / 3;
            const std::array<double, 6> of{
                1, (1 + 4 * c) / 5, (2 * c + 3 * d) / 5, (2 * c + 3 * d) / 5, (1 + 4 * c) / 5, 1};
            const std::array<double, 6> times{1, 5, 10, 10, 5, 1};
            double sum = 0.0, slope = 0.0;
            for (int i = 0; i <= 5; ++i) {
                const double w =
                    of[static_cast<std::size_t>(i)] * times[static_cast<std::size_t>(i)] * i / 5;
                sum += w * std::pow(u, i) * std::pow(1 - u, 5 - i);
                slope += w * (i > 0 ? i * std::pow(u, i - 1) * std::pow(1 - u, 5 - i) : 0.0) -
                         w * (i < 5 ? (5 - i) * std::pow(u, i) * std::pow(1 - u, 4 - i) : 0.0);
            }
            const auto weight = weightAt(u);
            const double f = sum / weight[0];
            return {from + (to - from) * f, (to - from) * ((slope - f * weight[1]) / weight[0])};
        }
        const int n = spans();
        const int span = std::min(static_cast<int>(u * n), n - 1);
        const double s = u * n - span, part = turns / n;
        const double weight = std::cos(0.5 * part);
        const auto on = [&](double k) {
            if (!isRound) return from + (to - from) * (k / n);
            return middle + x * std::cos(k * part) + y * std::sin(k * part);
        };
        const Vec3 a = on(span), b = on(span + 1);
        Vec3 m = on(span + 0.5);
        if (isRound) m = middle + (m - middle) / weight;
        const double p = (1 - s) * (1 - s), q = 2 * s * (1 - s) * weight, r = s * s;
        const double dp = -2 * (1 - s), dq = 2 * (1 - 2 * s) * weight, dr = 2 * s;
        const double sum = p + q + r, slope = dp + dq + dr;
        const Vec3 over = a * p + m * q + b * r;
        const Vec3 d = a * dp + m * dq + b * dr;
        return {over / sum, (d * sum - over * slope) * (n / (sum * sum))};
    }

private:
    /// The two parts of z at @p u, and how they go on there.
    std::array<std::array<double, 2>, 2> z(double u) const {
        const double c = std::cos(0.25 * turns), s = std::sin(0.25 * turns);
        return {{{c * ((1 - u) * (1 - u) + u * u) + 2 * u * (1 - u), (4 * u - 2) * (c - 1)},
                 {s * (2 * u - 1), 2 * s}}};
    }
};

inline Run lineRun(const Vec3& from, const Vec3& to, double with = 0.0) {
    Run run;
    run.from = from;
    run.to = to;
    run.turns = with;
    return run;
}

/// An arc about @p middle from @p from, by @p turns counter-clockwise about @p up.
inline Run arcRun(const Vec3& middle, const Vec3& from, const Vec3& up, double turns) {
    Run run;
    run.isRound = true;
    run.middle = middle;
    run.turns = turns;
    run.x = from - middle;
    run.y = up.cross(run.x);
    run.from = from;
    run.to = middle + run.x * std::cos(turns) + run.y * std::sin(turns);
    return run;
}

/// The part of @p run from @p a to @p b of the way: of an arc by its angle.
inline Run cut(const Run& run, double a, double b, double with = 0.0) {
    if (!run.isRound) {
        return lineRun(run.from + (run.to - run.from) * a, run.from + (run.to - run.from) * b,
                       with);
    }
    const Vec3 up = run.x.cross(run.y) / run.x.dot(run.x);
    const Vec3 start =
        run.middle + run.x * std::cos(run.turns * a) + run.y * std::sin(run.turns * a);
    return arcRun(run.middle, start, up, run.turns * (b - a));
}

/// Two stretches with straight lines from each place of one to that of the other.
using Strip = std::array<Run, 2>;

/// The integral of @p f from 0 to 1 through @p spans smooth stretches, each by Gauss's rule with 16
/// points in each of four parts.
template <typename F>
double overUnit(const F& f, int spans) {
    static constexpr std::array<double, 8> kAt = {
        0.0950125098376374, 0.2816035507792589, 0.4580167776572274, 0.6178762444026438,
        0.7554044083550030, 0.8656312023878318, 0.9445750230732326, 0.9894009349916499};
    static constexpr std::array<double, 8> kCounts = {
        0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767,
        0.1246289712555339, 0.0951585116824928, 0.0622535239386479, 0.0271524594117541};
    const int parts = 4 * spans;
    double sum = 0.0;
    for (int i = 0; i < parts; ++i) {
        const double mid = (i + 0.5) / parts, half = 0.5 / parts;
        for (std::size_t k = 0; k < kAt.size(); ++k) {
            sum += half * kCounts[k] * (f(mid - half * kAt[k]) + f(mid + half * kAt[k]));
        }
    }
    return sum;
}

/// Six times the volume between a flat outline of @p runs and the origin, seen as going round
/// counter-clockwise from outside: @p side is 1 for a stretch's start and 0 for its end.
inline double coneOver(const std::vector<Run>& runs) {
    // (1/3) p . n for each of its area, and twice the area is the sum of p x dp.
    double sum = 0.0;
    const Vec3 about = runs.front().from;
    Vec3 twice;
    for (const Run& run : runs) {
        for (int axis = 0; axis < 3; ++axis) {
            const auto part = [&](double u) {
                const auto at = run.at(u);
                const Vec3 turned = (at[0] - about).cross(at[1]);
                return axis == 0 ? turned.x : axis == 1 ? turned.y : turned.z;
            };
            const double all = overUnit(part, run.spans());
            (axis == 0 ? twice.x : axis == 1 ? twice.y : twice.z) += all;
        }
    }
    sum = about.dot(twice);
    return sum;
}

/// The volume of the straight loft whose sides are @p levels, each stretch's strips in order round
/// it, counter-clockwise as seen from where it goes.
inline double volumeBetween(const std::vector<std::vector<Strip>>& levels) {
    double six = 0.0;
    for (const auto& strips : levels) {
        for (const Strip& strip : strips) {
            const auto across = [&](double u) {
                const auto p = strip[0].at(u), q = strip[1].at(u);
                const auto at = [&](double v) {
                    const Vec3 on = p[0] * (1 - v) + q[0] * v;
                    const Vec3 along = p[1] * (1 - v) + q[1] * v;
                    return on.dot(along.cross(q[0] - p[0]));
                };
                return (at(0.0) + 4.0 * at(0.5) + at(1.0)) / 6.0;
            };
            six += 2.0 * overUnit(across, std::max(strip[0].spans(), strip[1].spans()));
        }
    }
    std::vector<Run> foot, top;
    for (const Strip& strip : levels.front()) foot.push_back(strip[0]);
    for (const Strip& strip : levels.back()) top.push_back(strip[1]);
    return (six + coneOver(top) - coneOver(foot)) / 6.0;
}

// ---- What a smooth loft is, by formula

/// How much each of some sections counts for along a loft that goes through all of them: a
/// parabola through three, and through more the cubic spline whose knots are the means of each
/// three heights that follow one another.
class Counts {
public:
    explicit Counts(const std::vector<double>& heights) : m_n(static_cast<int>(heights.size())) {
        m_degree = std::min(m_n - 1, 3);
        m_knots.assign(static_cast<std::size_t>(m_degree) + 1, heights.front());
        for (int j = 1; j + m_degree < m_n; ++j) {
            double sum = 0.0;
            for (int i = j; i < j + m_degree; ++i) sum += heights[static_cast<std::size_t>(i)];
            m_knots.push_back(sum / m_degree);
        }
        m_knots.insert(m_knots.end(), static_cast<std::size_t>(m_degree) + 1, heights.back());
        // The inverse of what each control point counts for at each height.
        const auto n = static_cast<std::size_t>(m_n);
        std::vector<std::vector<double>> rows(n, std::vector<double>(2 * n, 0.0));
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                rows[i][j] = i + 1 == n ? (j + 1 == n ? 1.0 : 0.0)
                                        : basis(static_cast<int>(j), m_degree, heights[i]);
            }
            rows[i][n + i] = 1.0;
        }
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t best = i;
            for (std::size_t k = i; k < n; ++k) {
                if (std::abs(rows[k][i]) > std::abs(rows[best][i])) best = k;
            }
            std::swap(rows[i], rows[best]);
            const double by = rows[i][i];
            for (double& one : rows[i]) one /= by;
            for (std::size_t k = 0; k < n; ++k) {
                if (k == i) continue;
                const double times = rows[k][i];
                for (std::size_t c = 0; c < 2 * n; ++c) rows[k][c] -= times * rows[i][c];
            }
        }
        for (auto& row : rows) m_inverse.emplace_back(row.begin() + m_n, row.end());
    }

    /// The heights between which it is one polynomial.
    std::vector<double> parts() const {
        std::vector<double> all = m_knots;
        all.erase(std::unique(all.begin(), all.end()), all.end());
        return all;
    }

    /// What each section counts for at @p height, short of the last, and how that goes on there.
    std::vector<std::array<double, 2>> at(double height) const {
        std::vector<std::array<double, 2>> counts(m_inverse.size(), {0.0, 0.0});
        for (int j = 0; j < m_n; ++j) {
            const double value = basis(j, m_degree, height);
            const double slope =
                m_degree * (over(basis(j, m_degree - 1, height), j, m_degree) -
                            over(basis(j + 1, m_degree - 1, height), j + 1, m_degree));
            for (std::size_t k = 0; k < counts.size(); ++k) {
                counts[k][0] += value * m_inverse[static_cast<std::size_t>(j)][k];
                counts[k][1] += slope * m_inverse[static_cast<std::size_t>(j)][k];
            }
        }
        return counts;
    }

private:
    int m_n, m_degree = 1;
    std::vector<double> m_knots;
    std::vector<std::vector<double>> m_inverse;

    double knot(int i) const { return m_knots[static_cast<std::size_t>(i)]; }
    double over(double part, int i, int p) const {
        const double width = knot(i + p) - knot(i);
        return width > 0.0 ? part / width : 0.0;
    }
    double basis(int i, int p, double t) const {
        if (p == 0) return knot(i) <= t && t < knot(i + 1) ? 1.0 : 0.0;
        return (t - knot(i)) * over(basis(i, p - 1, t), i, p) +
               (knot(i + p + 1) - t) * over(basis(i + 1, p - 1, t), i + 1, p);
    }
};

/// Stretches with a curve from each place of the first, by way of the others, to the last.
using Sheet = std::vector<Run>;

/// @p sheet with all of it running alike: as many parabolas to each stretch as the longest arc
/// needs, or, where there would be several in a smooth one's arcs that do not turn alike, each in
/// one; and lines as the longest arc does.
inline Sheet alike(Sheet sheet) {
    double least = 0.0, most = 0.0;
    for (const Run& run : sheet) {
        if (!run.isRound) continue;
        least = most == 0.0 ? run.turns : std::min(least, run.turns);
        most = std::max(most, run.turns);
    }
    int spans = 1;
    for (Run& run : sheet) {
        if (!run.isRound) run.turns = most;
        spans = std::max(spans, run.spans());
    }
    const bool inOne = sheet.size() > 2 && spans > 1 && most - least > 1e-9;
    for (Run& run : sheet) {
        run.least = spans;
        run.inOne = inOne;
    }
    return sheet;
}

/// The heights of the sections of a smooth loft with @p sheets round it: each as far from the one
/// before it as places of theirs that go together are, all in all.
inline std::vector<double> heightsOf(const std::vector<Sheet>& sheets) {
    std::vector<double> heights{0.0};
    for (std::size_t k = 0; k + 1 < sheets.front().size(); ++k) {
        double sum = 0.0;
        for (const Sheet& sheet : sheets) {
            for (const double f : {0.0, 0.25, 0.5, 0.75}) {
                sum += (sheet[k + 1].along(f) - sheet[k].along(f)).length();
            }
        }
        heights.push_back(heights.back() + sum);
    }
    for (double& height : heights) height /= heights.back();
    return heights;
}

/// The volume of the smooth loft with @p sheets round it, counter-clockwise as seen from where it
/// goes. Where two of a sheet's stretches have different weights, so do places between them.
inline double volumeThrough(const std::vector<Sheet>& sheets) {
    const Counts counts(heightsOf(sheets));
    const std::vector<double> parts = counts.parts();
    double six = 0.0;
    for (std::size_t p = 0; p + 1 < parts.size(); ++p) {
        const double from = parts[p], width = parts[p + 1] - parts[p];
        const auto level = [&](double t) {
            const auto of = counts.at(from + width * t);
            double sum = 0.0;
            for (const Sheet& sheet : sheets) {
                const auto across = [&](double u) {
                    Vec3 on, along, up;
                    double w = 0.0, wAlong = 0.0, wUp = 0.0;
                    for (std::size_t k = 0; k < sheet.size(); ++k) {
                        const auto at = sheet[k].at(u);
                        const auto weight = sheet[k].weightAt(u);
                        on += at[0] * (of[k][0] * weight[0]);
                        up += at[0] * (of[k][1] * weight[0]);
                        along += (at[0] * weight[1] + at[1] * weight[0]) * of[k][0];
                        w += of[k][0] * weight[0];
                        wUp += of[k][1] * weight[0];
                        wAlong += of[k][0] * weight[1];
                    }
                    on = on / w;
                    return on.dot((along - on * wAlong).cross(up - on * wUp)) / (w * w);
                };
                sum += overUnit(across, sheet.front().spans());
            }
            return sum;
        };
        six += 2.0 * width * overUnit(level, 1);
    }
    std::vector<Run> foot, top;
    for (const Sheet& sheet : sheets) {
        foot.push_back(sheet.front());
        top.push_back(sheet.back());
    }
    return (six + coneOver(top) - coneOver(foot)) / 6.0;
}

// ---- The catalogue

/// How many faces of each kind a solid has, its two ends apart.
struct Faces {
    int flat = 0, cylinders = 0, cones = 0, rings = 0, splines = 0, balls = 0;

    bool operator==(const Faces&) const = default;
};

inline std::ostream& operator<<(std::ostream& out, const Faces& faces) {
    return out << faces.flat << " flat, " << faces.cylinders << " cylinders, " << faces.cones
               << " cones, " << faces.rings << " rings, " << faces.splines << " splines, "
               << faces.balls << " balls";
}

struct LoftCase {
    std::string name;
    model::exact::Between between = model::exact::Between::Straight;
    std::vector<LoftSection> sections;
    double volume = 0.0;
    Faces faces;
};

/// @p corners on @p plane.
inline std::vector<Vec3> placed(const std::vector<Vec2>& corners, const draft::SketchPlane& plane) {
    std::vector<Vec3> at;
    for (const Vec2& corner : corners) at.push_back(plane.localToWorld(corner));
    return at;
}

/// Between two outlines of as many corners, from corner i to corner i + @p turned.
inline std::vector<Strip> cornerToCorner(const std::vector<Vec3>& a, const std::vector<Vec3>& b,
                                         std::size_t turned = 0) {
    std::vector<Strip> strips;
    const std::size_t n = a.size();
    for (std::size_t i = 0; i < n; ++i) {
        strips.push_back(
            {lineRun(a[i], a[(i + 1) % n]), lineRun(b[(i + turned) % n], b[(i + 1 + turned) % n])});
    }
    return strips;
}

/// An outline as its stretches, round the way it is drawn: of lines alone, a circle from its own
/// start, or what rounded() draws, whose arcs are each a quarter of a turn. Lines run as an arc of
/// @p with does.
inline std::vector<Run> runsOf(const std::vector<Vec2>& corners, const draft::SketchPlane& plane,
                               double with = 0.0) {
    const auto at = placed(corners, plane);
    std::vector<Run> runs;
    for (std::size_t i = 0; i < at.size(); ++i) {
        runs.push_back(lineRun(at[i], at[(i + 1) % at.size()], with));
    }
    return runs;
}
inline std::vector<Run> runsOfCircle(Vec2 middle, double radius, const draft::SketchPlane& plane,
                                     int parts = 1, double first = 0.0) {
    std::vector<Run> runs;
    for (int i = 0; i < parts; ++i) {
        const double angle = first + 2 * kPi * i / parts;
        const Vec2 start = middle + Vec2(std::cos(angle), std::sin(angle)) * radius;
        runs.push_back(arcRun(plane.localToWorld(middle), plane.localToWorld(start), plane.normal(),
                              2 * kPi / parts));
    }
    return runs;
}
inline std::vector<Run> runsOfRounded(double width, double height, double radius,
                                      const draft::SketchPlane& plane, Vec2 middle = {0, 0}) {
    const double w = 0.5 * width, h = 0.5 * height, r = radius;
    std::vector<Run> runs;
    const auto on = [&](double x, double y) { return plane.localToWorld(middle + Vec2(x, y)); };
    const auto arc = [&](const Vec3& about, const Vec3& from) {
        return arcRun(about, from, plane.normal(), kPi / 2);
    };
    return {lineRun(on(-w + r, -h), on(w - r, -h)), arc(on(w - r, -h + r), on(w - r, -h)),
            lineRun(on(w, -h + r), on(w, h - r)),   arc(on(w - r, h - r), on(w, h - r)),
            lineRun(on(w - r, h), on(-w + r, h)),   arc(on(-w + r, h - r), on(-w + r, h)),
            lineRun(on(-w, h - r), on(-w, -h + r)), arc(on(-w + r, -h + r), on(-w, -h + r))};
}

/// The stretch of each of @p sections that goes with that of the others, as sheets.
inline std::vector<Sheet> together(const std::vector<std::vector<Run>>& sections) {
    std::vector<Sheet> sheets(sections.front().size());
    for (const auto& section : sections) {
        for (std::size_t i = 0; i < sheets.size(); ++i) sheets[i].push_back(section[i]);
    }
    for (Sheet& sheet : sheets) sheet = alike(std::move(sheet));
    return sheets;
}

/// The plane across a way that starts up the z axis and bends towards x round a circle of radius
/// @p bend, after a turn of @p angle.
inline draft::SketchPlane bent(double bend, double angle) {
    return {{bend * (1 - std::cos(angle)), 0, bend * std::sin(angle)},
            {std::sin(angle), 0, std::cos(angle)},
            {std::cos(angle), 0, -std::sin(angle)}};
}

/// Every length of the lofts below is @p size times what it says.
inline std::vector<LoftCase> straightLofts(double size = 1.0) {
    std::vector<LoftCase> cases;
    const double s = size;
    const Vec3 up{0, 0, 1};
    const auto scaled = [s](std::vector<Vec2> corners) {
        for (Vec2& corner : corners) corner = corner * s;
        return corners;
    };
    const auto between = [&](const std::string& name, const std::vector<Vec2>& a,
                             const draft::SketchPlane& planeA, const std::vector<Vec2>& b,
                             const draft::SketchPlane& planeB, Faces faces,
                             std::size_t turned = 0) {
        cases.push_back(
            {name,
             model::exact::Between::Straight,
             {{outline(a), planeA}, {outline(b, 11), planeB}},
             volumeBetween({cornerToCorner(placed(a, planeA), placed(b, planeB), turned)}),
             faces});
    };

    // L1: as many corners.
    const auto square = scaled(regular(4, 8, kPi / 4));
    between("square to a smaller one", square, level(0), scaled(regular(4, 6, kPi / 4)),
            level(12 * s), {.flat = 4});
    between("square to one turned a little", square, level(0), scaled(regular(4, 6, kPi / 4 + 0.3)),
            level(12 * s), {.splines = 4});
    between("square to one turned past the next corner", square, level(0),
            scaled(regular(4, 6, kPi / 4 + 1.2)), level(12 * s), {.splines = 4}, 3);
    {
        // Drawn the other way round, and from another corner.
        auto other = scaled(regular(4, 6, kPi / 4));
        std::reverse(other.begin(), other.end());
        cases.push_back({"square to one drawn the other way round",
                         model::exact::Between::Straight,
                         {{outline(square), level(0)}, {outline(other, 11), level(12 * s)}},
                         cases.front().volume,
                         {.flat = 4}});
    }
    {
        // Going down, from planes that face up.
        LoftCase down = cases.front();
        down.name = "square to a smaller one, from the top down";
        std::reverse(down.sections.begin(), down.sections.end());
        cases.push_back(std::move(down));
    }
    const auto ell = scaled({{0, 0}, {10, 0}, {10, 4}, {4, 4}, {4, 9}, {0, 9}});
    auto grown = ell;
    for (Vec2& corner : grown) corner = corner * 1.5 + Vec2(-3, -2) * s;
    between("an L to a larger one", ell, level(0), grown, level(7 * s), {.flat = 6});
    const draft::SketchPlane leaning({2 * s, 0, 11 * s}, Vec3{std::sin(0.4), 0, std::cos(0.4)},
                                     {std::cos(0.4), 0, -std::sin(0.4)});
    between("triangle to one on a leaning plane", scaled(regular(3, 7, 0.2)), level(0),
            scaled(regular(3, 5, 0.3)), leaning, {.splines = 3});

    // L2: round about one axis, and two alike.
    const auto round = [&](const std::string& name, double r0, double r1, Vec2 off, Faces faces) {
        const Vec3 a{0, 0, 0}, b{off.x * s, off.y * s, 10 * s};
        cases.push_back({name,
                         model::exact::Between::Straight,
                         {{circle({0, 0}, r0 * s), level(0)},
                          {circle({0, 0}, r1 * s, 11), level(10 * s, off * s)}},
                         volumeBetween({{{arcRun(a, a + Vec3{r0 * s, 0, 0}, up, 2 * kPi),
                                          arcRun(b, b + Vec3{r1 * s, 0, 0}, up, 2 * kPi)}}}),
                         faces});
    };
    round("circle to a smaller one over it", 5, 3, {0, 0}, {.cones = 1});
    round("circle to a larger one over it", 3, 5, {0, 0}, {.cones = 1});
    round("circle to the same one over it", 4, 4, {0, 0}, {.cylinders = 1});
    const auto pill = [&](double w, double h, double r) { return rounded(w * s, h * s, r * s); };
    const auto pillArea = [&](double w, double h, double r) {
        return (w * h - (4 - kPi) * r * r) * s * s;
    };
    cases.push_back(
        {"a rounded block",
         model::exact::Between::Straight,
         {{pill(14, 9, 2), level(0)}, {rounded(14 * s, 9 * s, 2 * s, 11), level(6 * s)}},
         pillArea(14, 9, 2) * 6 * s,
         {.flat = 4, .cylinders = 4}});

    // L3: round, but about no one axis; arcs onto lines.
    round("circle to one off its axis", 5, 3, {4, 1}, {.splines = 1});
    round("circle to the same one off its axis", 4, 4, {3, -2}, {.splines = 1});
    {
        const Vec3 a, b = leaning.origin();
        cases.push_back({"circle to one on a leaning plane",
                         model::exact::Between::Straight,
                         {{circle({0, 0}, 5 * s), level(0)}, {circle({0, 0}, 4 * s, 11), leaning}},
                         volumeBetween({{{arcRun(a, {5 * s, 0, 0}, up, 2 * kPi),
                                          arcRun(b, b + leaning.xAxis() * (4 * s), leaning.normal(),
                                                 2 * kPi)}}}),
                         {.splines = 1}});
    }
    {
        // A slot onto a rectangle: its two arcs go to two lines.
        const double l = 6 * s, r = 4 * s, h = 9 * s;
        const Vec3 right{l, 0, 0}, left{-l, 0, 0};
        const std::vector<Vec2> box = {
            {-9 * s, -5 * s}, {9 * s, -5 * s}, {9 * s, 5 * s}, {-9 * s, 5 * s}};
        const auto on = placed(box, level(h));
        const std::vector<Strip> strips = {
            {lineRun({-l, -r, 0}, {l, -r, 0}), lineRun(on[0], on[1])},
            {arcRun(right, {l, -r, 0}, up, kPi), lineRun(on[1], on[2], kPi)},
            {lineRun({l, r, 0}, {-l, r, 0}), lineRun(on[2], on[3])},
            {arcRun(left, {-l, r, 0}, up, kPi), lineRun(on[3], on[0], kPi)}};
        Entities slot = {std::make_shared<draft::DraftLine>(Vec2(-l, -r), Vec2(l, -r)),
                         std::make_shared<draft::DraftArc>(Vec2(l, 0), r, -kPi / 2, kPi / 2),
                         std::make_shared<draft::DraftLine>(Vec2(l, r), Vec2(-l, r)),
                         std::make_shared<draft::DraftArc>(Vec2(-l, 0), r, kPi / 2, 1.5 * kPi)};
        for (std::size_t i = 0; i < slot.size(); ++i) slot[i]->setId(1 + i);
        cases.push_back({"a slot to a rectangle",
                         model::exact::Between::Straight,
                         {{slot, level(0)}, {outline(box, 11), level(h)}},
                         volumeBetween({strips}),
                         {.flat = 2, .splines = 2}});
    }

    // L4: as many corners in one as in the other they have not.
    const auto toCircle = [&](const std::vector<Vec2>& corners, double radius, double height,
                              double first) {
        // Each corner goes to the circle's place on its way out, for they are spaced evenly.
        std::vector<Strip> strips;
        const std::size_t n = corners.size();
        const auto on = placed(corners, level(0));
        const double part = 2 * kPi / static_cast<double>(n);
        for (std::size_t i = 0; i < n; ++i) {
            const double angle = first + part * static_cast<double>(i);
            const Vec3 middle{0, 0, height};
            const Vec3 start = middle + Vec3{std::cos(angle), std::sin(angle), 0} * radius;
            strips.push_back(
                {lineRun(on[i], on[(i + 1) % n], part), arcRun(middle, start, up, part)});
        }
        return strips;
    };
    cases.push_back({"square to a circle",
                     model::exact::Between::Straight,
                     {{outline(square), level(0)}, {circle({0, 0}, 5 * s, 11), level(10 * s)}},
                     volumeBetween({toCircle(square, 5 * s, 10 * s, kPi / 4)}),
                     {.splines = 4}});
    {
        LoftCase turned = cases.back();
        turned.name = "circle to a square";
        std::reverse(turned.sections.begin(), turned.sections.end());
        cases.push_back(std::move(turned));
    }
    const auto six = scaled(regular(6, 7, 0.1));
    cases.push_back({"six sides to a circle",
                     model::exact::Between::Straight,
                     {{outline(six), level(0)}, {circle({0, 0}, 5 * s, 11), level(10 * s)}},
                     volumeBetween({toCircle(six, 5 * s, 10 * s, 0.1)}),
                     {.splines = 6}});
    {
        // A triangle's point goes to the middle of the square's side over it, which its two corners
        // there divide the triangle's sides for. Its other two go to the square's others.
        const double r = 6 * s, h = 8 * s, half = 5 * s;
        const auto three = regular(3, r, kPi / 2);
        const std::vector<Vec2> four = {{half, half}, {-half, half}, {-half, -half}, {half, -half}};
        const auto a = placed(three, level(0)), b = placed(four, level(h));
        // By length, from the point: a side is a third, and half of the square's an eighth of it.
        // Its corners there are as far along the triangle's as the corners that go together have
        // it: an eighth over three eighths.
        const double f = (1.0 / 8.0) / (3.0 / 8.0);
        const Vec3 top{0, half, h};
        const std::vector<Strip> strips = {
            {cut(lineRun(a[0], a[1]), 0, f), lineRun(top, b[1])},
            {cut(lineRun(a[0], a[1]), f, 1), lineRun(b[1], b[2])},
            {lineRun(a[1], a[2]), lineRun(b[2], b[3])},
            {cut(lineRun(a[2], a[0]), 0, 1 - f), lineRun(b[3], b[0])},
            {cut(lineRun(a[2], a[0]), 1 - f, 1), lineRun(b[0], top)}};
        cases.push_back({"a triangle to a square",
                         model::exact::Between::Straight,
                         {{outline(three), level(0)}, {outline(four, 11), level(h)}},
                         volumeBetween({strips}),
                         {.flat = 1, .splines = 4}});
    }

    // L5: straight through more than two.
    const auto through = [&](const std::string& name,
                             const std::vector<std::vector<Vec2>>& outlines,
                             const std::vector<double>& heights, Faces faces) {
        LoftCase one;
        one.name = name;
        std::vector<std::vector<Strip>> levels;
        for (std::size_t k = 0; k < outlines.size(); ++k) {
            one.sections.push_back({outline(outlines[k], 1 + 10 * k), level(heights[k])});
            if (k == 0) continue;
            levels.push_back(cornerToCorner(placed(outlines[k - 1], level(heights[k - 1])),
                                            placed(outlines[k], level(heights[k]))));
        }
        one.volume = volumeBetween(levels);
        one.faces = faces;
        cases.push_back(std::move(one));
    };
    through("three squares", {square, scaled(regular(4, 5, kPi / 4)), square}, {0, 6 * s, 12 * s},
            {.flat = 8});
    through("three squares, the middle one turned",
            {square, scaled(regular(4, 5, kPi / 4 + 0.2)), square}, {0, 6 * s, 14 * s},
            {.splines = 8});
    {
        LoftCase one;
        one.name = "square to a circle to a square";
        auto below = toCircle(square, 5 * s, 10 * s, kPi / 4);
        std::vector<Strip> above;
        const auto last = placed(square, level(22 * s));
        for (std::size_t i = 0; i < below.size(); ++i) {
            above.push_back({below[i][1], lineRun(last[i], last[(i + 1) % 4], kPi / 2)});
        }
        one.sections = {{outline(square), level(0)},
                        {circle({0, 0}, 5 * s, 11), level(10 * s)},
                        {outline(square, 21), level(22 * s)}};
        one.volume = volumeBetween({below, above});
        one.faces = {.splines = 8};
        cases.push_back(std::move(one));
    }
    {
        LoftCase one;
        one.name = "three circles over one another";
        one.sections = {{circle({0, 0}, 5 * s), level(0)},
                        {circle({0, 0}, 3 * s, 11), level(4 * s)},
                        {circle({0, 0}, 3 * s, 21), level(9 * s)}};
        one.volume = (kPi * 4 / 3 * (25 + 15 + 9) + kPi * 9 * 5) * s * s * s;
        one.faces = {.cylinders = 1, .cones = 1};
        cases.push_back(std::move(one));
    }
    {
        // A rounded rectangle to a circle: the middles of its sides go to the circle's quarters,
        // and what is between by length. So an arc goes to more than a quarter turn, or to less.
        const auto below = runsOfRounded(14 * s, 10 * s, 2 * s, level(0));
        const double round = 2 * (10 + 6 + kPi * 2) * s;
        std::vector<Strip> strips;
        double angle = -kPi / 2 - 2 * kPi * (5 * s / round);
        for (const Run& run : below) {
            const double length = run.isRound ? kPi * s : (run.to - run.from).length();
            const double turns = 2 * kPi * length / round;
            const Vec3 middle{0, 0, 10 * s};
            const Vec3 start = middle + Vec3{std::cos(angle), std::sin(angle), 0} * (4 * s);
            Run foot = run;
            if (!foot.isRound) foot.turns = turns;
            strips.push_back({foot, arcRun(middle, start, up, turns)});
            angle += turns;
        }
        cases.push_back({"a rounded rectangle to a circle",
                         model::exact::Between::Straight,
                         {{rounded(14 * s, 10 * s, 2 * s), level(0)},
                          {circle({0, 0}, 4 * s, 11), level(10 * s)}},
                         volumeBetween({strips}),
                         {.splines = 8}});
    }
    {
        // A rectangle to one as large with its corners rounded: each corner goes to the middle of
        // what rounds it, so that its sides are divided there by the lengths beside them.
        const double r = 2 * s, half = kPi * r / 4;
        const auto above = runsOfRounded(14 * s, 10 * s, r, level(9 * s));
        const std::vector<Vec2> box = {
            {-7 * s, -5 * s}, {7 * s, -5 * s}, {7 * s, 5 * s}, {-7 * s, 5 * s}};
        const auto below = runsOf(box, level(0));
        std::vector<Strip> strips;
        for (std::size_t i = 0; i < 4; ++i) {
            const Run& line = above[2 * i];
            const double f = half / (2 * half + (line.to - line.from).length());
            strips.push_back({cut(below[i], 0, f, kPi / 4), cut(above[(2 * i + 7) % 8], 0.5, 1)});
            strips.push_back({cut(below[i], f, 1 - f), line});
            strips.push_back({cut(below[i], 1 - f, 1, kPi / 4), cut(above[2 * i + 1], 0, 0.5)});
        }
        cases.push_back({"a rectangle to one with rounded corners",
                         model::exact::Between::Straight,
                         {{outline(box), level(0)}, {rounded(14 * s, 10 * s, r, 11), level(9 * s)}},
                         volumeBetween({strips}),
                         {.flat = 4, .splines = 8}});
    }
    return cases;
}

/// L6: lofts that are smooth through three sections or more. Every length is @p size times what it
/// says.
inline std::vector<LoftCase> smoothLofts(double size = 1.0) {
    std::vector<LoftCase> cases;
    const double s = size;
    const auto scaled = [s](std::vector<Vec2> corners) {
        for (Vec2& corner : corners) corner = corner * s;
        return corners;
    };
    struct Drawn {
        LoftSection section;
        std::vector<Run> runs;
    };
    const auto add = [&](const std::string& name, const std::vector<Drawn>& drawn, Faces faces) {
        LoftCase one;
        one.name = name;
        one.between = model::exact::Between::Smooth;
        std::vector<std::vector<Run>> runs;
        for (const Drawn& each : drawn) {
            one.sections.push_back(each.section);
            runs.push_back(each.runs);
        }
        one.volume = volumeThrough(together(runs));
        one.faces = faces;
        cases.push_back(std::move(one));
    };
    const auto lines = [&](const std::vector<Vec2>& corners, const draft::SketchPlane& plane,
                           double with = 0.0) {
        return Drawn{{outline(scaled(corners)), plane}, runsOf(scaled(corners), plane, with)};
    };
    const auto round = [&](Vec2 middle, double radius, const draft::SketchPlane& plane,
                           int parts = 1) {
        return Drawn{
            {circle(middle * s, radius * s), plane},
            runsOfCircle(middle * s, radius * s, plane, parts, parts > 1 ? kPi / parts : 0)};
    };
    const auto pill = [&](double width, double height, double radius,
                          const draft::SketchPlane& plane) {
        return Drawn{{rounded(width * s, height * s, radius * s), plane},
                     runsOfRounded(width * s, height * s, radius * s, plane)};
    };
    const auto square = [](double radius, double turned = 0.0, Vec2 middle = {0, 0}) {
        return regular(4, radius, kPi / 4 + turned, middle);
    };
    const auto up = [s](double height) { return level(height * s); };

    add("three squares, smooth",
        {lines(square(8), up(0)), lines(square(5), up(6)), lines(square(8), up(12))},
        {.splines = 4});
    add("three squares, the middle one turned, smooth",
        {lines(square(8), up(0)), lines(square(5, 0.2), up(6)), lines(square(8), up(14))},
        {.splines = 4});
    add("the same square four times, not evenly",
        {lines(square(8), up(0)), lines(square(8), up(3)), lines(square(8), up(11)),
         lines(square(8), up(12))},
        {.flat = 4});
    add("three squares that get smaller evenly, smooth",
        {lines(square(8), up(0)), lines(square(7), up(5)), lines(square(6), up(10))}, {.flat = 4});
    add("the same circle three times, not evenly",
        {round({0, 0}, 4, up(0)), round({0, 0}, 4, up(3)), round({0, 0}, 4, up(12))},
        {.cylinders = 1});
    add("three circles that get smaller evenly, smooth",
        {round({0, 0}, 5, up(0)), round({0, 0}, 4, up(6)), round({0, 0}, 3, up(12))}, {.cones = 1});
    add("four circles, not over one another, smooth",
        {round({0, 0}, 4, up(0)), round({0, 0}, 5, up(6)), round({0, 0}, 3, up(12)),
         round({1, 0}, 3, up(20))},
        {.splines = 1});
    add("square to a circle to a square, smooth",
        {lines(square(8), up(0), kPi / 2), round({0, 0}, 5, up(6), 4),
         lines(square(8), up(12), kPi / 2)},
        {.splines = 4});
    add("circle to a square to a circle, smooth",
        {round({0, 0}, 5, up(0), 4), lines(square(8), up(6), kPi / 2), round({0, 0}, 5, up(12), 4)},
        {.splines = 4});
    {
        // A lens of two arcs of 120 degrees through a circle: its arcs go to halves of that.
        const auto lens = [&](double height) {
            const double r = 5 * s, off = r * std::cos(kPi / 3), half = r * std::sin(kPi / 3);
            const Vec2 right(half, 0), left(-half, 0);
            Entities two = {
                std::make_shared<draft::DraftArc>(Vec2(0, -off), r, kPi / 6, kPi * 5 / 6),
                std::make_shared<draft::DraftArc>(Vec2(0, off), r, kPi * 7 / 6, kPi * 11 / 6)};
            two[0]->setId(1);
            two[1]->setId(2);
            const double z = height * s;
            const Vec3 up{0, 0, 1};
            return Drawn{{two, level(z)},
                         {arcRun({0, -off, z}, {right.x, 0, z}, up, kPi * 2 / 3),
                          arcRun({0, off, z}, {left.x, 0, z}, up, kPi * 2 / 3)}};
        };
        Drawn between = round({0, 0}, 5, up(8), 2);
        between.runs = runsOfCircle({0, 0}, 5 * s, up(8), 2, 0.0);
        add("a lens to a circle to a lens, smooth", {lens(0), between, lens(16)}, {.splines = 2});
    }
    add("a duct through four rounded rectangles",
        {pill(14, 9, 2, up(0)), pill(10, 10, 3, up(7)), pill(8, 12, 1, up(13)),
         pill(14, 9, 2, up(22))},
        {.splines = 8});
    {
        std::vector<Drawn> all;
        for (int i = 0; i < 10; ++i) {
            all.push_back(
                lines(square(5 + std::sin(i), 0.1 * i, {std::sin(0.5 * i), 0}), up(3 * i)));
        }
        add("ten squares that turn, smooth", all, {.splines = 4});
    }
    {
        std::vector<Drawn> tube, duct;
        for (int i = 0; i <= 6; ++i) {
            const draft::SketchPlane plane = bent(10 * s, i * kPi / 6);
            tube.push_back(round({0, 0}, 3, plane));
            duct.push_back(pill(6, 4, 1, plane));
        }
        add("half a ring through seven circles", tube, {.splines = 1});
        // Its two sides that lie flat are flat.
        add("half a ring through seven rounded rectangles", duct, {.flat = 2, .splines = 6});
    }
    return cases;
}

}  // namespace hz::swept_cases
