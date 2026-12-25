#include "Roll.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

#include "Canal.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// The ball in the planes across the edge.
struct Placed {
    Vec2 centre;
    std::array<Vec2, 2> touch;
};

/// @p face moved by @p by along its normal, a circle's radius with it.
struct Moved {
    bool round = false;
    Vec2 on, normal;
    double radius = 0.0;
};

Moved movedBy(const Outline& face, double by) {
    if (!face.round) return {false, face.on + face.normal * by, face.normal, 0.0};
    return {true, face.on, {}, face.radius + (face.outOfRound ? by : -by)};
}

/// Where a line and a circle cross, on @p edge's side of the centre's foot on the line.
std::optional<Vec2> lineAndCircle(const Moved& line, const Moved& circle, const Vec2& edge) {
    const double off = line.normal.dot(circle.on - line.on);
    const double half = (circle.radius - off) * (circle.radius + off);
    if (!(half >= 0.0)) return std::nullopt;
    const Vec2 foot = circle.on - line.normal * off;
    const Vec2 along = line.normal.perpendicular();
    return foot + along * std::copysign(std::sqrt(half), along.dot(edge - foot));
}

std::optional<Vec2> twoCircles(const Moved& one, const Moved& two, const Vec2& edge) {
    const Vec2 between = two.on - one.on;
    const double apart = between.length();
    if (!(apart > 0.0)) return std::nullopt;
    const Vec2 way = between / apart;
    const double far =
        0.5 * (apart + (one.radius - two.radius) * (one.radius + two.radius) / apart);
    const double half = (one.radius - far) * (one.radius + far);
    if (!(half >= 0.0)) return std::nullopt;
    const Vec2 along = way.perpendicular();
    return one.on + way * far + along * std::copysign(std::sqrt(half), along.dot(edge - one.on));
}

/// The ball of @p radius on both faces of @p section; nothing where there is none, or it does not
/// go round with the edge.
std::optional<Placed> place(const EdgeSection& section, double radius, double nearAxis) {
    const double by = section.convex ? -radius : radius;
    const std::array<Moved, 2> moved = {movedBy(section.face[0], by), movedBy(section.face[1], by)};
    for (const Moved& m : moved) {
        if (m.round && !(m.radius > 0.0)) return std::nullopt;
    }
    std::optional<Vec2> centre;
    if (!moved[0].round && !moved[1].round) {
        const double det = moved[0].normal.cross(moved[1].normal);
        const Vec2 gap = section.edge;
        const double a = moved[0].normal.dot(moved[0].on - gap);
        const double b = moved[1].normal.dot(moved[1].on - gap);
        centre = gap + Vec2(a * moved[1].normal.y - b * moved[0].normal.y,
                            b * moved[0].normal.x - a * moved[1].normal.x) /
                           det;
    } else if (moved[0].round && moved[1].round) {
        centre = twoCircles(moved[0], moved[1], section.edge);
    } else {
        centre = moved[0].round ? lineAndCircle(moved[1], moved[0], section.edge)
                                : lineAndCircle(moved[0], moved[1], section.edge);
    }
    if (!centre || !std::isfinite(centre->x) || !std::isfinite(centre->y)) return std::nullopt;

    Placed placed;
    const auto held = [&](Vec2 p) -> std::optional<Vec2> {
        if (!section.across.turns || p.x > nearAxis) return p;
        if (p.x < -nearAxis) return std::nullopt;
        return Vec2(0.0, p.y);
    };
    if (centre = held(*centre); !centre) return std::nullopt;
    placed.centre = *centre;
    for (const std::size_t i : {0u, 1u}) {
        const std::optional<Vec2> touch = held(section.face[i].nearest(*centre));
        if (!touch) return std::nullopt;
        placed.touch[i] = *touch;
    }
    if (section.across.turns) {
        // Between the two it faces the edge. Where it faces the axis there too it must not reach
        // it: it would run into itself on the other side.
        const Vec2 one = placed.touch[0] - placed.centre;
        const Vec2 two = placed.touch[1] - placed.centre;
        const Vec2 in(-1.0, 0.0);
        const double turn = one.cross(two);
        const bool facesAxis = one.cross(in) * turn > 0.0 && in.cross(two) * turn > 0.0;
        if (facesAxis && !(placed.centre.x - radius > nearAxis)) return std::nullopt;
    }
    return placed;
}

std::shared_ptr<const geo::Surface> surfaceOf(const EdgeSection& section, const Placed& placed,
                                              double radius) {
    const Across& across = section.across;
    if (!across.turns) {
        // Its seam on the side the edge is not.
        const Vec2 away = placed.centre - section.edge;
        return std::make_shared<geo::Cylinder>(
            geo::Frame::fromAxis(across.at(placed.centre, 0.0), across.frame.z,
                                 across.frame.x * away.x + across.frame.y * away.y),
            radius);
    }
    geo::Frame round = across.frame;
    round.origin = across.frame.origin + across.frame.z * placed.centre.y;
    if (placed.centre.x > 0.0) {
        return std::make_shared<geo::Torus>(round, placed.centre.x, radius);
    }
    return std::make_shared<geo::Sphere>(round, radius);
}

}  // namespace

Band roll(const topo::HalfEdge& along, double size, const math::ModelTolerance& tolerance,
          const Part& part) {
    Band rolled;
    EdgeSection section = sectionOf(along, tolerance);
    if (section.otherKind || (section.problem.empty() && part.changes())) {
        return rollAnywhere(along, size, tolerance, part);
    }
    if (!section.problem.empty()) {
        rolled.problem = section.problem;
        return rolled;
    }
    const double radius = size * part.share[0];
    const double all = section.to - section.from;
    section.to = section.from + all * part.at[1];
    section.from += all * part.at[0];
    rolled.convex = section.convex;
    const double near = onAxis(tolerance);
    const std::optional<Placed> placed = place(section, radius, near);
    if (!placed) {
        rolled.problem = "no ball that large rolls along it on both its faces";
        rolled.largest =
            largestThat([&](double r) { return place(section, r, near).has_value(); }, radius) /
            part.share[0];
        return rolled;
    }
    rolled.rolled = true;
    rolled.path = lineAt(section, placed->centre);
    rolled.surface = surfaceOf(section, *placed, radius);  // its normal is out of the ball
    rolled.across = section.across.turns ? RunsAcross::V : RunsAcross::U;
    for (const std::size_t i : {0u, 1u}) rolled.touches[i] = lineAt(section, placed->touch[i]);
    return rolled;
}

}  // namespace hz::model::exact
