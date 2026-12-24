#include "Strike.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>

#include "Canal.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// What rises or widens by no more than this part of the tolerance is flat, or a cylinder.
constexpr double kFlat = 0.05;

/// The place @p away from @p edge, straight, on @p face, on the side of it that @p into points to;
/// nothing where it is too round to have one.
std::optional<Vec2> placeOn(const Outline& face, const Vec2& edge, const Vec2& into, double away) {
    const Vec2 from = face.nearest(edge);
    if (!face.round) return from + into * away;
    const double part = away / (2.0 * face.radius);
    if (!(part <= 1.0)) return std::nullopt;
    const Vec2 arm = from - face.on;
    const double turn = 2.0 * std::asin(part) * (arm.perpendicular().dot(into) < 0.0 ? -1.0 : 1.0);
    return face.on + arm * std::cos(turn) + arm.perpendicular() * std::sin(turn);
}

/// How far @p p stands out of the material of @p face, taken by itself.
double outOf(const Outline& face, const Vec2& p) {
    if (!face.round) return face.normal.dot(p - face.on);
    return ((p - face.on).length() - face.radius) * (face.outOfRound ? 1.0 : -1.0);
}

/// The two places in the planes across the edge; nothing where there is no such flat.
std::optional<std::array<Vec2, 2>> place(const EdgeSection& section,
                                         const std::array<double, 2>& away, double nearAxis) {
    const Vec2& edge = section.edge;
    const std::array<Vec2, 2> normal = {section.face[0].normalAt(edge),
                                        section.face[1].normalAt(edge)};
    // Into the material from an edge that sticks out, and away from it from an inner one.
    const double side = section.convex ? -1.0 : 1.0;
    std::array<Vec2, 2> at;
    for (const std::size_t i : {0u, 1u}) {
        const Vec2 way = normal[i].perpendicular();
        const Vec2 into = way.dot(normal[1 - i]) * side < 0.0 ? way * -1.0 : way;
        const std::optional<Vec2> found = placeOn(section.face[i], edge, into, away[i]);
        if (!found) return std::nullopt;
        at[i] = *found;
        if (!section.across.turns) continue;
        if (at[i].x < -nearAxis) return std::nullopt;
        if (at[i].x <= nearAxis) at[i].x = 0.0;
    }
    const Vec2 across = at[1] - at[0];
    const double wide = across.length();
    if (!(wide > 0.0) || (section.across.turns && at[0].x == 0.0 && at[1].x == 0.0)) {
        return std::nullopt;
    }
    // Each line is on the flat's side of the other's face, and the flat leaves each face to that
    // side: so it is there all the way between, whichever way a face is round.
    for (const std::size_t i : {0u, 1u}) {
        const Vec2 way = across * ((i == 0 ? 1.0 : -1.0) / wide);
        if (!(outOf(section.face[i], at[1 - i]) * side > 0.0)) return std::nullopt;
        if (!(section.face[i].normalAt(at[i]).dot(way) * side > kSmooth)) return std::nullopt;
    }
    return at;
}

/// Lays @p band's surface through @p at.
void lay(Band& band, const EdgeSection& section, const std::array<Vec2, 2>& at, double flat) {
    const Across& across = section.across;
    const Vec2 way = at[1] - at[0];
    // The way across, turned to the edge's side.
    Vec2 toEdge = way.perpendicular().normalized();
    if (toEdge.dot(section.edge - at[0]) < 0.0) toEdge = toEdge * -1.0;
    if (!across.turns) {
        const Vec2 unit = way.normalized();
        const Vec3 u = across.frame.x * unit.x + across.frame.y * unit.y;
        const Vec3 normal = u.cross(across.frame.z);  // so that v runs along the edge
        band.surface =
            std::make_shared<geo::Plane>(geo::Frame::fromAxis(across.at(at[0], 0.0), normal, u));
        band.facesEdge = across.flat(normal, 0.0).dot(toEdge) > 0.0;
        band.across = RunsAcross::U;
        return;
    }
    // From its narrower end on, so that a cone widens along its axis and its tip, where it comes to
    // one, is where it starts.
    const Vec2& narrow = way.x < 0.0 ? at[1] : at[0];
    const Vec2& wide = way.x < 0.0 ? at[0] : at[1];
    const Vec2 out = wide - narrow;
    geo::Frame round = across.frame;
    round.origin = across.at({0.0, narrow.y}, 0.0);
    if (std::abs(out.y) <= flat) {
        round.origin = across.at({0.0, 0.5 * (narrow.y + wide.y)}, 0.0);
        band.surface = std::make_shared<geo::Plane>(round);
        band.facesEdge = toEdge.y > 0.0;
        band.across = RunsAcross::Neither;
        return;
    }
    band.across = RunsAcross::V;
    band.facesEdge = toEdge.x > 0.0;
    if (out.x <= flat) {
        band.surface = std::make_shared<geo::Cylinder>(round, 0.5 * (narrow.x + wide.x));
        return;
    }
    if (out.y < 0.0) round = geo::Frame::fromAxis(round.origin, round.z * -1.0, round.x);
    band.surface = std::make_shared<geo::Cone>(round, narrow.x, std::atan2(out.x, std::abs(out.y)));
}

}  // namespace

Band strike(const topo::HalfEdge& along, const std::array<double, 2>& away,
            const math::ModelTolerance& tolerance) {
    Band band;
    const EdgeSection section = sectionOf(along, tolerance);
    if (section.otherKind) return strikeAnywhere(along, away, tolerance);
    if (!section.problem.empty()) {
        band.problem = section.problem;
        return band;
    }
    band.convex = section.convex;
    const double near = onAxis(tolerance);
    const auto at = place(section, away, near);
    if (!at) {
        band.problem = "no flat that wide goes across it from one of its faces to the other";
        band.largest = largestThat(
            [&](double left) {
                return place(section, {left, away[1] * (left / away[0])}, near).has_value();
            },
            away[0]);
        return band;
    }
    lay(band, section, *at, kFlat * tolerance.linear);
    for (const std::size_t i : {0u, 1u}) band.touches[i] = lineAt(section, (*at)[i]);
    return band;
}

}  // namespace hz::model::exact
