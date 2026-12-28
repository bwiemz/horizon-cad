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
            std::abs(part.y.dot(up)) * r <= tolerance &&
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

/// Each of @p parts as control points of one kind, a row for each: a line, or parabolas over a
/// quarter turn or less each. A line beside arcs has their weights, so that what goes with what is
/// even along both.
struct Rows {
    int degree = 1, spans = 1;
    std::vector<std::vector<Weighted>> of;
};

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
/// of degree 4, and with weights above 0 once it is raised to 5.
std::vector<Weighted> arcInOne(const Reach& part) {
    const double turn = part.last - part.first, quarter = 0.25 * turn;
    const std::array<double, 5> weights{
        1.0, std::cos(quarter), (2.0 + std::cos(2.0 * quarter)) / 3.0, std::cos(quarter), 1.0};
    std::array<Weighted, 5> four{};
    for (std::size_t k = 0; k < four.size(); ++k) {
        const double angle = part.first + 0.25 * turn * static_cast<double>(k);
        const Vec3 at = part.middle * weights[k] + (part.at(angle) - part.middle);
        four[k] = {at.x, at.y, at.z, weights[k]};
    }
    std::vector<Weighted> row{four.front()};
    for (std::size_t i = 1; i < 5; ++i) {
        const double f = static_cast<double>(i) / 5.0;
        Weighted& at = row.emplace_back();
        for (std::size_t c = 0; c < 4; ++c) at[c] = f * four[i - 1][c] + (1.0 - f) * four[i][c];
    }
    row.push_back(four.back());
    return row;
}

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
        for (const Reach& part : parts) rows.of.push_back(lineWith(part, {1.0, 1.0}));
        return rows;
    }
    // Where one parabola meets the next their weights turn back, by more the more each turns. That
    // does not show where all turn alike, nor on a side that is straight from one arc to the
    // other; a smooth one through arcs that do not would have a crease up its middle.
    rows.spans = std::max(1, static_cast<int>(std::ceil(most / (math::kPi / 2.0) - 1e-9)));
    const bool inOne = rows.spans > 1 && parts.size() > 2 && most - least > 1e-9;
    if (inOne) rows.spans = 1;
    rows.degree = inOne ? 5 : 2;
    const auto arc = [&](const Reach& part) {
        return inOne ? arcInOne(part) : arcInParts(part, rows.spans);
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
    return middle + x * (radius * std::cos(angle)) + y * (radius * std::sin(angle));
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

    const Rows rows = rowsOf(parts);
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
    if (round == 0) {
        side.surface = flatThrough(columns, near);
        if (side.surface) return side;
    }

    const auto degree = static_cast<std::size_t>(rows.degree);
    std::vector<double> knots(degree + 1, 0.0);
    for (int k = 1; k < rows.spans; ++k) {
        knots.insert(knots.end(), degree, static_cast<double>(k) / rows.spans);
    }
    knots.insert(knots.end(), degree + 1, 1.0);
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
    side.surface =
        std::make_shared<geo::NurbsSurface>(std::move(points), std::move(weights), std::move(knots),
                                            through.knots(), rows.degree, through.degree());
    return side;
}

}  // namespace hz::model::exact
