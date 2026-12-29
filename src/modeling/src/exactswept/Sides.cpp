#include "Sides.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>

#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How near to a plane, a cylinder or a cone a side is that is one, of the tolerance.
constexpr double kSame = 0.01;

/// The plane that all of @p net lies in, facing as a side does whose parts are its rows' ends.
std::shared_ptr<const geo::Surface> flatThrough(const std::vector<std::vector<Weighted>>& net,
                                                double tolerance) {
    const auto farthest = [&](const auto& off) {
        Vec3 most = pointOf(net.front().front());
        for (const auto& column : net) {
            for (const Weighted& at : column) {
                if (off(pointOf(at)) > off(most)) most = pointOf(at);
            }
        }
        return most;
    };
    // Through what is farthest from its first point and what is farthest from the line there: its
    // corners may all be on one, as where it goes half round.
    const Vec3 a = pointOf(net.front().front());
    const Vec3 way = farthest([&](const Vec3& at) { return (at - a).length(); }) - a;
    const Vec3 aside = farthest([&](const Vec3& at) { return way.cross(at - a).length(); }) - a;
    Vec3 normal = way.cross(aside);
    if (!(normal.length() > tolerance * way.length())) return nullptr;
    normal = normal / normal.length();
    double area = 0.0;
    for (std::size_t i = 0; i < net.size(); ++i) {
        for (std::size_t j = 0; j < net[i].size(); ++j) {
            if (std::abs((pointOf(net[i][j]) - a).dot(normal)) > tolerance) return nullptr;
            if (i == 0 || j == 0) continue;
            const Vec3 across = pointOf(net[i][j]) - pointOf(net[i - 1][j - 1]);
            const Vec3 back = pointOf(net[i - 1][j]) - pointOf(net[i][j - 1]);
            area += across.cross(back).dot(normal);
        }
    }
    if (area < 0.0) normal = normal * -1.0;
    const Vec3 foot = pointOf(net.back().front()) - a;
    const Vec3 top = pointOf(net.back().back()) - pointOf(net.front().back());
    const Vec3 along = foot.length() > top.length() ? foot : top;
    return std::make_shared<geo::Plane>(geo::Frame::fromAxis(a, normal, along / along.length()));
}

/// The cylinder or the cone that all of @p parts, arcs, go round.
std::shared_ptr<const geo::Surface> roundThrough(const std::vector<Reach>& parts,
                                                 double tolerance) {
    const Reach& foot = parts.front();
    const Reach& top = parts.back();
    const Vec3 up = foot.x.cross(foot.y);
    const double height = (top.middle - foot.middle).dot(up);
    if (!(std::abs(height) > tolerance)) return nullptr;
    const Vec3 toFirst = (foot.from - foot.middle) / foot.radius;
    const double grows = (top.radius - foot.radius) / height;
    double before = 0.0;
    for (const Reach& part : parts) {
        const Vec3 off = part.middle - foot.middle;
        const double h = off.dot(up);
        const double r = part.radius;
        const double most = std::max(r, foot.radius);
        const bool isOn =
            (off - up * h).length() <= tolerance && std::abs(part.x.dot(up)) * r <= tolerance &&
            std::abs(part.y.dot(up)) * r <= tolerance && std::abs(part.other - r) <= tolerance &&
            std::abs(foot.radius + grows * h - r) <= tolerance &&
            ((part.from - part.middle) - toFirst * r).length() <= tolerance &&
            std::abs((part.last - part.first) - (foot.last - foot.first)) * most <= tolerance;
        // Each past the one before it, for a side that turns back is not one stretch of it.
        if (!isOn || (&part != &foot && !((h - before) * height > 0.0))) return nullptr;
        before = h;
    }
    if (std::abs(top.radius - foot.radius) <= tolerance) {
        return std::make_shared<geo::Cylinder>(
            geo::Frame::fromAxis(foot.middle, height > 0.0 ? up : up * -1.0, toFirst), foot.radius);
    }
    // A cone opens the way its axis goes.
    const bool opens = top.radius > foot.radius;
    const Reach& narrow = opens ? foot : top;
    return std::make_shared<geo::Cone>(
        geo::Frame::fromAxis(narrow.middle, opens == (height > 0.0) ? up : up * -1.0, toFirst),
        narrow.radius, std::atan(std::abs(grows)));
}

/// The control points of a row, as those of a clamped B-spline from 0 to 1.
struct Row {
    int degree = 1;
    std::vector<double> knots{0.0, 0.0, 1.0, 1.0};
    std::vector<Weighted> points;
};

/// Each of the parts as control points of one kind, a row for each.
struct Rows {
    int degree = 1;
    std::vector<double> knots;
    std::vector<std::vector<Weighted>> of;
};

/// The knots of @p spans pieces of @p degree, as long as one another, that meet and no more.
std::vector<double> knotsOf(int degree, int spans) {
    const auto times = static_cast<std::size_t>(degree);
    std::vector<double> knots(times + 1, 0.0);
    for (int k = 1; k < spans; ++k) {
        knots.insert(knots.end(), times, static_cast<double>(k) / spans);
    }
    knots.insert(knots.end(), times + 1, 1.0);
    return knots;
}

/// @p part, a line, with the weights @p weights.
std::vector<Weighted> lineWith(const Reach& part, const std::vector<double>& weights) {
    std::vector<Weighted> row;
    for (std::size_t i = 0; i < weights.size(); ++i) {
        const double f = static_cast<double>(i) / static_cast<double>(weights.size() - 1);
        const Vec3 at = i + 1 == weights.size() ? part.to : part.from + (part.to - part.from) * f;
        row.push_back(weighted(at, weights[i]));
    }
    return row;
}

/// @p part, an arc, as @p spans parabolas.
std::vector<Weighted> arcInParts(const Reach& part, int spans) {
    const double turn = part.last - part.first;
    std::vector<Weighted> row;
    for (int i = 0; i <= 2 * spans; ++i) {
        const double weight = i % 2 == 1 ? std::cos(0.5 * turn / spans) : 1.0;
        const double angle = part.first + turn * i / (2 * spans);
        row.push_back(weighted(part.middle + (part.at(angle) - part.middle) / weight, weight));
    }
    return row;
}

/// @p part, an arc up to all round, in one piece. As a complex number it is z^2 / |z|^2 with
/// z = (1-t)^2 a + 2t(1-t) + t^2 b, where a and b are a quarter of its turn to either side of 1:
/// of degree 4.
std::array<Weighted, 5> arcOfFour(const Reach& part) {
    const double turn = part.last - part.first, quarter = 0.25 * turn;
    const std::array<double, 5> weights{
        1.0, std::cos(quarter), (2.0 + std::cos(2.0 * quarter)) / 3.0, std::cos(quarter), 1.0};
    std::array<Weighted, 5> four{};
    for (std::size_t k = 0; k < four.size(); ++k) {
        const double angle = part.first + 0.25 * turn * static_cast<double>(k);
        const Vec3 at = part.middle * weights[k] + (part.at(angle) - part.middle);
        four[k] = {at.x, at.y, at.z, weights[k]};
    }
    return four;
}

/// The same of degree 5, by which its weights are above 0.
std::vector<Weighted> arcInOne(const Reach& part) {
    const std::array<Weighted, 5> four = arcOfFour(part);
    std::vector<Weighted> row{four.front()};
    for (std::size_t i = 1; i < 5; ++i) {
        const double f = static_cast<double>(i) / 5.0;
        Weighted& at = row.emplace_back();
        for (std::size_t c = 0; c < 4; ++c) at[c] = f * four[i - 1][c] + (1.0 - f) * four[i][c];
    }
    row.push_back(four.back());
    return row;
}

int parabolasFor(double turn) {
    return std::max(1, static_cast<int>(std::ceil(turn / (math::kPi / 2.0) - 1e-9)));
}

/// The blossom of the piece @p span of @p row at @p places, as many as its degree: the function
/// that is straight in each of them, the same in any order, and the row where they are all one
/// place.
Weighted blossomOf(const Row& row, std::size_t span, const std::vector<double>& places) {
    const std::size_t p = places.size();
    std::vector<Weighted> steps;
    for (std::size_t j = 0; j <= p; ++j) steps.push_back(row.points[span - p + j]);
    for (std::size_t r = 1; r <= p; ++r) {
        for (std::size_t j = p; j >= r; --j) {
            const double lo = row.knots[span - p + j], hi = row.knots[span + 1 + j - r];
            const double f = (places[r - 1] - lo) / (hi - lo);
            for (std::size_t c = 0; c < 4; ++c) {
                steps[j][c] = (1.0 - f) * steps[j - 1][c] + f * steps[j][c];
            }
        }
    }
    return steps[p];
}

/// What @p row is with @p knots, which have what it needs, and @p more degrees. Its control points
/// are its blossoms at the knots that each depends on; or, of more degrees, the mean of what
/// @p blend makes of a blossom at as many of those as the row has degrees, and the rest of them,
/// over all the ways to choose them.
template <class Blend>
Row writtenOn(const Row& row, const std::vector<double>& knots, int more, const Blend& blend) {
    const auto p = static_cast<std::size_t>(row.degree);
    const std::size_t q = p + static_cast<std::size_t>(more);
    Row out{row.degree + more, knots, {}};
    for (std::size_t i = 0; i + q + 1 < knots.size(); ++i) {
        // Any piece that it counts for tells it: one as near the middle of them as there is.
        double inside = 0.0, nearest = static_cast<double>(q) + 1.0;
        for (std::size_t k = i; k <= i + q; ++k) {
            const double off = std::abs(static_cast<double>(k - i) - 0.5 * static_cast<double>(q));
            if (!(knots[k + 1] > knots[k]) || off >= nearest) continue;
            nearest = off;
            inside = 0.5 * (knots[k] + knots[k + 1]);
        }
        const auto after = std::upper_bound(row.knots.begin(), row.knots.end(), inside);
        const auto span = static_cast<std::size_t>(after - row.knots.begin()) - 1;
        std::vector<char> isChosen(q, 0);
        std::fill_n(isChosen.begin(), p, char{1});
        Weighted sum{};
        double ways = 0.0;
        do {
            std::vector<double> places, rest;
            for (std::size_t k = 0; k < q; ++k) {
                (isChosen[k] != 0 ? places : rest).push_back(knots[i + 1 + k]);
            }
            const Weighted one = blend(blossomOf(row, span, places), rest);
            for (std::size_t c = 0; c < 4; ++c) sum[c] += one[c];
            ways += 1.0;
        } while (std::prev_permutation(isChosen.begin(), isChosen.end()));
        for (double& c : sum) c /= ways;
        out.points.push_back(sum);
    }
    return out;
}

/// The knots of @p row, each @p more times more.
std::vector<double> knotsWithMore(const Row& row, int more) {
    std::vector<double> knots;
    for (std::size_t i = 0; i < row.knots.size(); ++i) {
        const bool isNew = i == 0 || row.knots[i] != row.knots[i - 1];
        knots.insert(knots.end(), isNew ? static_cast<std::size_t>(more) + 1 : 1, row.knots[i]);
    }
    return knots;
}

/// @p row on @p knots, which have its own and more.
Row onKnots(const Row& row, const std::vector<double>& knots) {
    return writtenOn(row, knots, 0, [](const Weighted& at, const auto&) { return at; });
}

/// @p row with one more degree, as smooth as it is.
Row raised(const Row& row) {
    return writtenOn(row, knotsWithMore(row, 1), 1,
                     [](const Weighted& at, const auto&) { return at; });
}

/// @p row where each weight is @p weights times what it was, those of a curve of degree 4 in one
/// piece. It runs as it did.
Row weightedBy(const Row& row, const std::array<double, 5>& weights) {
    return writtenOn(row, knotsWithMore(row, 4), 4,
                     [&](Weighted at, const std::vector<double>& places) {
                         std::array<double, 5> steps = weights;
                         for (std::size_t r = 1; r < steps.size(); ++r) {
                             for (std::size_t j = 0; j + r < steps.size(); ++j) {
                                 steps[j] += places[r - 1] * (steps[j + 1] - steps[j]);
                             }
                         }
                         for (double& c : at) c *= steps[0];
                         return at;
                     });
}

/// How much more the weight of @p row grows after the place @p at than before it, for each time
/// itself: none where the row is smooth there as it is written.
double weightTurnsAt(const Row& row, double at) {
    const auto [first, last] = std::equal_range(row.knots.begin(), row.knots.end(), at);
    if (last - first < row.degree) return 0.0;
    const auto p = static_cast<std::size_t>(row.degree);
    const auto i = static_cast<std::size_t>(first - row.knots.begin()) - 1;
    const double here = row.points[i][3];
    const double before = (here - row.points[i - 1][3]) / (at - row.knots[i]);
    const double after = (row.points[i + 1][3] - here) / (row.knots[i + p + 1] - at);
    return row.degree * (after - before) / here;
}

/// The rows of parts of which some are B-splines, on the knots of all; none where one that is
/// smooth, but whose weights turn, would leave a crease up the side that they do not turn alike on.
///
/// Beside an arc of more than a quarter turn, what is none has the weights of the widest in a
/// smooth side: it goes evenly from one to the other then, and has weights above 0.
std::optional<Rows> rowsWithSplines(const std::vector<Reach>& parts) {
    const bool isSmooth = parts.size() > 2;
    const Reach* widest = nullptr;
    for (const Reach& part : parts) {
        if (!part.isRound || !isSmooth) continue;
        const double turns = std::abs(part.last - part.first);
        if (parabolasFor(turns) < 2) continue;
        if (widest == nullptr || turns > std::abs(widest->last - widest->first)) widest = &part;
    }
    std::array<double, 5> weights{};
    if (widest != nullptr) {
        const std::array<Weighted, 5> arc = arcOfFour(*widest);
        for (std::size_t k = 0; k < arc.size(); ++k) weights[k] = arc[k][3];
    }
    std::vector<Row> all;
    int degree = 1;
    for (const Reach& part : parts) {
        Row row;
        if (part.isRound && widest != nullptr) {
            const std::array<Weighted, 5> arc = arcOfFour(part);
            row = {4, knotsOf(4, 1), {arc.begin(), arc.end()}};
        } else if (part.isRound) {
            const int spans = parabolasFor(std::abs(part.last - part.first));
            row = {2, knotsOf(2, spans), arcInParts(part, spans)};
        } else if (part.spline) {
            row.degree = part.spline->degree();
            row.knots = part.spline->knots();
            for (std::size_t i = 0; i < part.spline->controlPoints().size(); ++i) {
                row.points.push_back(
                    weighted(part.spline->controlPoints()[i], part.spline->weights()[i]));
            }
        } else {
            row.points = lineWith(part, {1.0, 1.0});
        }
        if (!part.isRound && widest != nullptr) row = weightedBy(row, weights);
        degree = std::max(degree, row.degree);
        all.push_back(std::move(row));
    }
    // Two knots that only rounding tells apart are one.
    std::vector<double> places;
    for (const Row& row : all) places.insert(places.end(), row.knots.begin(), row.knots.end());
    std::sort(places.begin(), places.end());
    constexpr double kOne = 1e-11;
    places.erase(
        std::unique(places.begin(), places.end(), [](double a, double b) { return b - a <= kOne; }),
        places.end());
    places.back() = 1.0;
    std::vector<std::ptrdiff_t> times(places.size(), 0);
    for (Row& row : all) {
        for (double& knot : row.knots) {
            const auto at = std::lower_bound(places.begin(), places.end(), knot - kOne);
            knot = at == places.end() ? places.back() : *at;
        }
        while (row.degree < degree) row = raised(row);
        for (std::size_t k = 0; k < places.size(); ++k) {
            times[k] = std::max(times[k], static_cast<std::ptrdiff_t>(std::count(
                                              row.knots.begin(), row.knots.end(), places[k])));
        }
    }
    Rows rows;
    rows.degree = degree;
    for (std::size_t k = 0; k < places.size(); ++k) {
        rows.knots.insert(rows.knots.end(), static_cast<std::size_t>(times[k]), places[k]);
        if (!isSmooth || k == 0 || k + 1 == places.size()) continue;
        const double turns = weightTurnsAt(all.front(), places[k]);
        for (const Row& row : all) {
            if (std::abs(weightTurnsAt(row, places[k]) - turns) > 1e-7) return std::nullopt;
        }
    }
    for (const Row& row : all) rows.of.push_back(onKnots(row, rows.knots).points);
    return rows;
}

/// The rows of parts that are lines, or parabolas over a quarter turn or less each. A line beside
/// arcs has their weights, so that what goes with what is even along both.
Rows rowsOf(const std::vector<Reach>& parts) {
    const Reach* widest = nullptr;
    double least = 0.0, most = 0.0;
    for (const Reach& part : parts) {
        if (!part.isRound) continue;
        const double turns = std::abs(part.last - part.first);
        if (widest == nullptr || turns > most) most = turns;
        least = widest == nullptr ? turns : std::min(least, turns);
        if (turns == most) widest = &part;
    }
    Rows rows;
    if (widest == nullptr) {
        rows.knots = knotsOf(1, 1);
        for (const Reach& part : parts) rows.of.push_back(lineWith(part, {1.0, 1.0}));
        return rows;
    }
    // Where one parabola meets the next their weights turn back, by more the more each turns. That
    // does not show where all turn alike, nor on a side that is straight from one arc to the
    // other; a smooth one through arcs that do not would have a crease up its middle.
    const int spans = parabolasFor(most);
    const bool inOne = spans > 1 && parts.size() > 2 && most - least > 1e-9;
    rows.degree = inOne ? 5 : 2;
    rows.knots = inOne ? knotsOf(5, 1) : knotsOf(2, spans);
    const auto arc = [&](const Reach& part) {
        return inOne ? arcInOne(part) : arcInParts(part, spans);
    };
    std::vector<double> weights;
    for (const Weighted& at : arc(*widest)) weights.push_back(at[3]);
    for (const Reach& part : parts) {
        rows.of.push_back(part.isRound ? arc(part) : lineWith(part, weights));
    }
    return rows;
}

}  // namespace

Vec3 Reach::at(double angle) const {
    return middle + x * (radius * std::cos(angle)) + y * (other * std::sin(angle));
}

std::optional<SweptSide> sideThrough(const std::vector<Reach>& parts, const Through& through,
                                     const math::ModelTolerance& tolerance) {
    const auto round =
        std::count_if(parts.begin(), parts.end(), [](const Reach& part) { return part.isRound; });
    const double near = kSame * tolerance.linear;
    SweptSide side;
    if (round == static_cast<std::ptrdiff_t>(parts.size())) {
        side.surface = roundThrough(parts, near);
        side.reversed = parts.front().last < parts.front().first;
        if (side.surface) return side;
        side.reversed = false;
    }

    const bool hasSplines = std::any_of(parts.begin(), parts.end(),
                                        [](const Reach& part) { return part.spline != nullptr; });
    std::optional<Rows> laid = hasSplines ? rowsWithSplines(parts) : rowsOf(parts);
    if (!laid) return std::nullopt;
    Rows& rows = *laid;
    std::vector<std::vector<Weighted>> columns(rows.of.front().size());
    for (const auto& row : rows.of) {
        for (std::size_t i = 0; i < columns.size(); ++i) columns[i].push_back(row[i]);
    }
    for (auto& column : columns) {
        column = through.controls(std::move(column));
        for (const Weighted& at : column) {
            if (!(at[3] > 0.0)) return std::nullopt;
        }
    }
    if (round == 0 && !hasSplines) {
        side.surface = flatThrough(columns, near);
        if (side.surface) return side;
    }

    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (const auto& column : columns) {
        auto& pointsOf = points.emplace_back();
        auto& weightsOf = weights.emplace_back();
        for (const Weighted& at : column) {
            pointsOf.push_back(pointOf(at));
            weightsOf.push_back(at[3]);
        }
    }
    side.surface = std::make_shared<geo::NurbsSurface>(std::move(points), std::move(weights),
                                                       std::move(rows.knots), through.knots(),
                                                       rows.degree, through.degree());
    return side;
}

}  // namespace hz::model::exact
