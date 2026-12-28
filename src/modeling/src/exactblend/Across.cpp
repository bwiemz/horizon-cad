#include "Across.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <utility>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// What stands off by less than this part of the tolerance is not off at all: a blend is to keep a
/// twentieth of it from both its faces.
constexpr double kShare = 0.05;
/// Where along an edge what is said of it is measured, as parts of its length.
constexpr std::array<double, 5> kMeasureAt = {0.0, 0.25, 0.5, 0.75, 1.0};
/// Where it is looked at whether its faces go over into one another: the middle first, which tells
/// most that do not.
constexpr std::array<double, 4> kSmoothAt = {0.5, 0.85, 0.3, 0.1};

EdgeSection problem(std::string why, bool otherKind = false) {
    EdgeSection section;
    section.problem = std::move(why);
    section.otherKind = otherKind;
    return section;
}

/// The line a surface turns about; nothing for one that turns about none, or about many.
struct Axis {
    Vec3 point, way;
};

std::optional<Axis> axisOf(const geo::Surface& s) {
    switch (s.kind()) {
        case geo::SurfaceKind::Cylinder: {
            const geo::Frame& f = static_cast<const geo::Cylinder&>(s).frame();
            return Axis{f.origin, f.z};
        }
        case geo::SurfaceKind::Cone: {
            const geo::Frame& f = static_cast<const geo::Cone&>(s).frame();
            return Axis{f.origin, f.z};
        }
        case geo::SurfaceKind::Torus: {
            const geo::Frame& f = static_cast<const geo::Torus&>(s).frame();
            return Axis{f.origin, f.z};
        }
        default:
            return std::nullopt;
    }
}

bool isTyped(const geo::Surface& s) {
    return s.kind() == geo::SurfaceKind::Plane || s.kind() == geo::SurfaceKind::Sphere ||
           axisOf(s).has_value();
}

bool parallel(const Vec3& a, const Vec3& b) {
    return a.cross(b).length() <= kSmooth;
}

double fromAxis(const Axis& axis, const Vec3& p) {
    const Vec3 out = p - axis.point;
    return (out - axis.way * out.dot(axis.way)).length();
}

/// Whether two surfaces run along one direction, or turn about one axis, and which: to a rough
/// measure, for what is made of it is measured well.
struct Shared {
    bool turns = false;
    Axis axis;
};

std::optional<Shared> sharedBy(const geo::Surface& a, const geo::Surface& b, double near) {
    using Kind = geo::SurfaceKind;
    const auto* flatA = dynamic_cast<const geo::Plane*>(&a);
    const auto* flatB = dynamic_cast<const geo::Plane*>(&b);
    const auto* ballA = dynamic_cast<const geo::Sphere*>(&a);
    const auto* ballB = dynamic_cast<const geo::Sphere*>(&b);
    const std::optional<Axis> axisA = axisOf(a);
    const std::optional<Axis> axisB = axisOf(b);
    if (flatA != nullptr && flatB != nullptr) {
        return Shared{
            false, {flatA->frame().origin, flatA->frame().z.cross(flatB->frame().z).normalized()}};
    }
    if (flatA != nullptr || flatB != nullptr) {
        const geo::Plane& flat = flatA != nullptr ? *flatA : *flatB;
        const geo::Surface& other = flatA != nullptr ? b : a;
        const geo::Sphere* ball = flatA != nullptr ? ballB : ballA;
        const std::optional<Axis>& axis = flatA != nullptr ? axisB : axisA;
        if (ball != nullptr) return Shared{true, {ball->frame().origin, flat.frame().z}};
        if (!axis) return std::nullopt;
        if (parallel(axis->way, flat.frame().z)) return Shared{true, *axis};
        if (other.kind() == Kind::Cylinder && std::abs(axis->way.dot(flat.frame().z)) <= kSmooth) {
            return Shared{false, *axis};
        }
        return std::nullopt;
    }
    if (ballA != nullptr && ballB != nullptr) {
        const Vec3 between = ballB->frame().origin - ballA->frame().origin;
        if (!(between.length() > 0.0)) return std::nullopt;
        return Shared{true, {ballA->frame().origin, between.normalized()}};
    }
    if (ballA != nullptr || ballB != nullptr) {
        const Vec3& centre = (ballA != nullptr ? *ballA : *ballB).frame().origin;
        const std::optional<Axis>& axis = ballA != nullptr ? axisB : axisA;
        if (!axis || fromAxis(*axis, centre) > near) return std::nullopt;
        return Shared{true, *axis};
    }
    if (!axisA || !axisB || !parallel(axisA->way, axisB->way)) return std::nullopt;
    if (fromAxis(*axisA, axisB->point) <= near) return Shared{true, *axisA};
    if (a.kind() == Kind::Cylinder && b.kind() == Kind::Cylinder) return Shared{false, *axisA};
    return std::nullopt;
}

/// @p s in the planes across, its normal out of the material @p normal at @p place.
Outline outlineOf(const geo::Surface& s, const Across& across, const Vec2& place,
                  const Vec2& normal) {
    Outline out;
    const auto round = [&](const Vec2& centre, double radius) {
        out.round = true;
        out.on = centre;
        out.radius = radius;
        out.outOfRound = normal.dot(place - centre) > 0.0;
    };
    if (s.kind() == geo::SurfaceKind::Sphere) {
        const auto& ball = static_cast<const geo::Sphere&>(s);
        round({0.0, across.placeOf(ball.frame().origin).y}, ball.radius());
    } else if (s.kind() == geo::SurfaceKind::Torus) {
        const auto& ring = static_cast<const geo::Torus&>(s);
        round({ring.majorRadius(), across.placeOf(ring.frame().origin).y}, ring.minorRadius());
    } else if (s.kind() == geo::SurfaceKind::Cylinder && !across.turns) {
        const auto& rod = static_cast<const geo::Cylinder&>(s);
        round(across.placeOf(rod.frame().origin), rod.radius());
    } else {
        out.on = place;
        out.normal = normal.normalized();
    }
    return out;
}

}  // namespace

// ---- The planes

Vec3 Across::at(const Vec2& place, double where) const {
    if (!turns) return frame.origin + frame.x * place.x + frame.y * place.y + frame.z * where;
    return frame.origin + (frame.x * std::cos(where) + frame.y * std::sin(where)) * place.x +
           frame.z * place.y;
}

Vec2 Across::placeOf(const Vec3& point) const {
    const Vec3 p = point - frame.origin;
    if (!turns) return {p.dot(frame.x), p.dot(frame.y)};
    return {std::hypot(p.dot(frame.x), p.dot(frame.y)), p.dot(frame.z)};
}

Vec2 Across::flat(const Vec3& v, double where) const {
    if (!turns) return {v.dot(frame.x), v.dot(frame.y)};
    return {v.dot(frame.x) * std::cos(where) + v.dot(frame.y) * std::sin(where), v.dot(frame.z)};
}

double Across::whereOf(const Vec3& point, double near) const {
    const Vec3 p = point - frame.origin;
    if (!turns) return p.dot(frame.z);
    const double angle = std::atan2(p.dot(frame.y), p.dot(frame.x));
    return angle + math::kTwoPi * std::round((near - angle) / math::kTwoPi);
}

std::shared_ptr<const geo::Curve3> Across::course(const Vec2& place) const {
    if (!turns) return std::make_shared<geo::LineCurve>(at(place, 0.0), frame.z);
    if (!(place.x > 0.0)) return nullptr;
    geo::Frame round = frame;
    round.origin = frame.origin + frame.z * place.y;
    return std::make_shared<geo::CircleCurve>(round, place.x);
}

// ---- A face in them

Vec2 Outline::nearest(const Vec2& p) const {
    if (!round) return p - normal * normal.dot(p - on);
    const Vec2 out = p - on;
    const double far = out.length();
    return far > 0.0 ? on + out * (radius / far) : on + Vec2(radius, 0.0);
}

Vec2 Outline::normalAt(const Vec2& p) const {
    if (!round) return normal;
    return (p - on).normalized() * (outOfRound ? 1.0 : -1.0);
}

// ---- An edge

namespace {

/// The normals out of the material, at @p point, of the faces of @p along and of its twin.
std::array<Vec3, 2> normalsAt(const topo::HalfEdge& along, const Vec3& point) {
    std::array<Vec3, 2> normals;
    const std::array<const topo::Face*, 2> faces = {along.face, along.twin->face};
    for (const std::size_t i : {0u, 1u}) {
        const geo::Surface& s = *faces[i]->exactSurface;
        const Vec2 uv = s.invert(point);
        normals[i] = s.normal(uv.x, uv.y) * (faces[i]->reversed ? -1.0 : 1.0);
    }
    return normals;
}

}  // namespace

bool isSmooth(const topo::Edge& edge) {
    if (!edge.exactCurve || edge.halfEdge == nullptr || edge.halfEdge->twin == nullptr)
        return false;
    const topo::HalfEdge& along = *edge.halfEdge;
    if (!along.face->exactSurface || !along.twin->face->exactSurface) return false;
    // Two B-splines may touch in the middle of an edge alone.
    return std::all_of(kSmoothAt.begin(), kSmoothAt.end(), [&](double part) {
        const Vec3 at =
            edge.exactCurve->evaluate(edge.curveStart + part * (edge.curveEnd - edge.curveStart));
        const auto [left, right] = normalsAt(along, at);
        return left.cross(right).length() <= kSmooth && left.dot(right) > 0.0;
    });
}

EdgeSection sectionOf(const topo::HalfEdge& along, const math::ModelTolerance& tolerance) {
    const topo::Edge& edge = *along.edge;
    const topo::HalfEdge& left = along;
    const topo::HalfEdge& right = *left.twin;
    if (!edge.exactCurve || !left.face->exactSurface || !right.face->exactSurface) {
        return problem("it has no exact curve, or no exact face");
    }
    const std::array<const topo::Face*, 2> faces = {left.face, right.face};
    const geo::Curve3& curve = *edge.exactCurve;
    const bool own = edge.halfEdge == &along;
    const double first = own ? edge.curveStart : edge.curveEnd;
    const double run = (own ? edge.curveEnd : edge.curveStart) - first;
    const Vec3 middle = curve.evaluate(first + 0.5 * run);
    const Vec3 way =
        curve.derivatives(first + 0.5 * run).d1.normalized() * (run < 0.0 ? -1.0 : 1.0);

    const std::array<Vec3, 2> normals = normalsAt(along, middle);
    if (faces[0] == faces[1] || normals[0].cross(normals[1]).length() <= kSmooth) {
        return problem(normals[0].dot(normals[1]) > 0.0
                           ? "its faces already meet smoothly there"
                           : "its faces fold back on one another there");
    }

    const geo::Surface& a = *faces[0]->exactSurface;
    const geo::Surface& b = *faces[1]->exactSurface;
    const std::string kinds = "its faces have no common axis or direction";
    if (!isTyped(a) || !isTyped(b)) return problem(kinds, true);
    const std::optional<Shared> shared = sharedBy(a, b, 10.0 * tolerance.linear);
    if (!shared) return problem(kinds, true);

    EdgeSection section;
    section.convex = normals[1].dot(normals[0].cross(way)) < 0.0;
    section.closed = left.origin == right.origin;
    Across& across = section.across;
    across.turns = shared->turns;
    const Vec3 start = curve.evaluate(first);
    const Vec3 end = curve.evaluate(first + run);
    double where = 0.0;  // the middle is
    if (across.turns) {
        const Axis& axis = shared->axis;
        const Vec3 foot = axis.point + axis.way * (middle - axis.point).dot(axis.way);
        const Vec3 out = middle - foot;
        if (!(out.length() > tolerance.linear)) return problem(kinds, true);
        // Its middle is half a turn on from the frame's x, where the seams of what is laid round
        // the axis are; a whole circle starts there.
        const Vec3 z = out.cross(way).dot(axis.way) < 0.0 ? axis.way * -1.0 : axis.way;
        across.frame = geo::Frame::fromAxis(foot, z, out * -1.0);
        where = math::kPi;
    } else {
        const Vec3 z = shared->axis.way.dot(way) < 0.0 ? shared->axis.way * -1.0 : shared->axis.way;
        across.frame = geo::Frame::fromAxis(start, z, normals[0]);
        where = across.whereOf(middle);
    }
    section.edge = across.placeOf(middle);
    section.from = across.whereOf(start, section.closed ? 0.0 : where);
    section.to = across.whereOf(end, section.closed ? math::kTwoPi : where);
    if (!(section.from < section.to)) return problem(kinds, true);
    for (const std::size_t i : {0u, 1u}) {
        const Vec2 normal = across.flat(normals[i], where);
        if (!(normal.length() > 0.5)) return problem(kinds, true);
        section.face[i] = outlineOf(*faces[i]->exactSurface, across, section.edge, normal);
    }

    // What was found roughly is held to its measure: the edge keeps its place all along, and so
    // does each face.
    const double reach = std::max(tolerance.linear, edge.tolerance);
    for (const double f : kMeasureAt) {
        const Vec3 on = curve.evaluate(first + f * run);
        if ((across.placeOf(on) - section.edge).length() > reach) return problem(kinds, true);
        for (const std::size_t i : {0u, 1u}) {
            const Vec2 place = section.face[i].nearest(section.edge);
            const auto off = geo::signedDistance(
                *faces[i]->exactSurface,
                across.at(place, section.from + f * (section.to - section.from)));
            if (!off || !(std::abs(*off) <= kShare * tolerance.linear)) {
                return problem(kinds, true);
            }
        }
    }
    return section;
}

}  // namespace hz::model::exact
