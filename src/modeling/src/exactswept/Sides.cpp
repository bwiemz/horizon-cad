#include "Sides.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>

#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// The cylinder or the cone that all of @p parts, arcs, go round.
std::shared_ptr<const geo::Surface> roundThrough(const std::vector<Reach>& parts,
                                                 double tolerance) {
    const Reach& foot = parts.front();
    const Reach& top = parts.back();
    const Vec3 up = foot.x.cross(foot.y);
    const double height = (top.middle - foot.middle).dot(up);
    if (!(std::abs(height) > tolerance)) return nullptr;
    // One of the two may be a point, which it comes to.
    const Reach& wide = top.radius > foot.radius ? top : foot;
    const Vec3 toFirst = (wide.from - wide.middle) / wide.radius;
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

}  // namespace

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

std::shared_ptr<const geo::Surface> surfaceOn(const std::vector<std::vector<Weighted>>& net,
                                              Along round, Along up) {
    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (const auto& column : net) {
        auto& pointsOf = points.emplace_back();
        auto& weightsOf = weights.emplace_back();
        for (const Weighted& at : column) {
            if (!(at[3] > 0.0)) return nullptr;
            pointsOf.push_back(pointOf(at));
            weightsOf.push_back(at[3]);
        }
    }
    return std::make_shared<geo::NurbsSurface>(std::move(points), std::move(weights),
                                               std::move(round.knots), std::move(up.knots),
                                               round.degree, up.degree);
}

std::optional<SideNet> netThrough(const std::vector<Reach>& parts, const Through& through) {
    std::optional<Rows> rows = rowsThrough(parts, parts.size() > 2);
    if (!rows) return std::nullopt;
    SideNet net;
    net.columns.resize(rows->of.front().size());
    for (const auto& row : rows->of) {
        for (std::size_t i = 0; i < net.columns.size(); ++i) net.columns[i].push_back(row[i]);
    }
    for (auto& column : net.columns) column = through.controls(std::move(column));
    net.round = {std::move(rows->knots), rows->degree};
    return net;
}

std::optional<SweptSide> sideThrough(const std::vector<Reach>& parts, const Through& through,
                                     const math::ModelTolerance& tolerance) {
    const auto are = [&](const auto& kind) {
        return std::all_of(parts.begin(), parts.end(), kind);
    };
    const double near = kSameKind * tolerance.linear;
    SweptSide side;
    if (are([](const Reach& part) { return part.isRound; })) {
        side.surface = roundThrough(parts, near);
        // Out of it, seen from the middle, but in an arc that turns the other way, or where the
        // loft goes back on itself.
        const Reach &first = parts.front(), &last = parts.back();
        const bool goesBack = (last.middle - first.middle).dot(first.x.cross(first.y)) < 0.0;
        side.reversed = (first.last < first.first) != goesBack;
        if (side.surface) return side;
        side.reversed = false;
    }

    std::optional<SideNet> net = netThrough(parts, through);
    if (!net) return std::nullopt;
    if (are([](const Reach& part) { return part.isStraight(); })) {
        side.surface = flatThrough(net->columns, near);
        if (side.surface) return side;
    }
    side.surface =
        surfaceOn(net->columns, std::move(net->round), {through.knots(), through.degree()});
    if (!side.surface) return std::nullopt;
    return side;
}

}  // namespace hz::model::exact
