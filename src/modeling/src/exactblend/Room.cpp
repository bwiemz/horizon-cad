#include "Room.h"

#include <algorithm>
#include <cmath>
#include <optional>

#include "../exactboolean/Probe.h"
#include "../exactboolean/Work.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How many places across a face, each way.
constexpr int kAcross = 6;
/// How much deeper than the walls, or shallower, a place has to be to say so: a part of them.
constexpr double kClear = 1e-3;

/// Places all over @p face, on its surface.
std::vector<Vec2> placesOn(const FaceDomain& face, const math::ModelTolerance& tolerance) {
    std::vector<Vec2> places;
    for (int i = 0; i < kAcross; ++i) {
        for (int j = 0; j < kAcross; ++j) {
            const Vec2 uv(face.box.u.min + (face.box.u.max - face.box.u.min) * (i + 0.5) / kAcross,
                          face.box.v.min + (face.box.v.max - face.box.v.min) * (j + 0.5) / kAcross);
            if (pointInFace(face, uv, tolerance.linear) == Where::Inside) places.push_back(uv);
        }
    }
    return places;
}

/// How far @p p is from @p face straight across, where the foot of that is inside it, not on its
/// border.
std::optional<double> across(const FaceDomain& face, const Vec3& p,
                             const math::ModelTolerance& tolerance) {
    const Vec2 uv = face.face->exactSurface->invert(p);
    if (pointInFace(face, uv, tolerance.linear) != Where::Inside) return std::nullopt;
    return face.face->exactSurface->evaluate(uv.x, uv.y).distanceTo(p);
}

}  // namespace

std::string roomLostBy(const Operand& part, const std::vector<const FaceDomain*>& faces,
                       const std::set<const topo::Face*>& open, double thickness,
                       const Operand& inside, const std::string& feature,
                       const math::ModelTolerance& tolerance) {
    std::set<std::string> left;
    for (const FaceDomain& face : inside.faces) left.insert(nameOf(*face.face));
    const auto isOpen = [&](const topo::Face* face) { return open.count(face) != 0; };
    std::vector<const FaceDomain*> walls;
    std::vector<const FaceDomain*> gone;
    for (const FaceDomain* face : faces) {
        if (!isOpen(face->face)) walls.push_back(face);
        if (left.count(feature + "/inner:" + nameOf(*face->face)) == 0) gone.push_back(face);
    }
    if (gone.empty()) return {};
    std::vector<Vec3> sides;  // places all over the inside's
    for (const FaceDomain& face : inside.faces) {
        for (const Vec2& uv : placesOn(face, tolerance)) {
            sides.push_back(face.face->exactSurface->evaluate(uv.x, uv.y));
        }
    }
    const auto isRoom = [&](const Vec3& p) {
        const double least = thickness * (1.0 + 0.5 * kClear);
        const math::BoundingBox near(p - Vec3(least, least, least), p + Vec3(least, least, least));
        for (const FaceDomain* wall : walls) {
            if (!near.intersects(wall->bounds)) continue;
            if (across(*wall, p, tolerance).value_or(2.0 * least) < least) return false;
        }
        for (const EdgeDomain& edge : part.edges) {
            const topo::Edge& own = *edge.edge;
            if (isOpen(own.halfEdge->face) && isOpen(own.halfEdge->twin->face)) continue;
            if (nearestOn(*own.exactCurve, edge.lo, edge.hi, p).distance < least) return false;
        }
        return pointInSolid(part, p, tolerance).where == Where::Inside &&
               pointInSolid(inside, p, tolerance).where != Where::Inside;
    };
    for (const FaceDomain* face : gone) {
        stopIfCancelled();
        const geo::Surface& surface = *face->face->exactSurface;
        for (const Vec2& uv : placesOn(*face, tolerance)) {
            const Vec3 in = surface.normal(uv.x, uv.y) * (face->face->reversed ? 1.0 : -1.0);
            // Where it is open there is no wall to go through first.
            const double deep = isOpen(face->face) ? kClear : 1.0 + kClear;
            const Vec3 p = surface.evaluate(uv.x, uv.y) + in * (thickness * deep);
            if (isRoom(p)) return "some of the room by " + nameOf(*face->face) + " would be lost";
        }
        if (isOpen(face->face)) continue;
        const math::BoundingBox near = grown(face->bounds, thickness);
        for (const Vec3& p : sides) {
            if (!near.contains(p)) continue;
            if (across(*face, p, tolerance).value_or(thickness) < thickness * (1.0 - kClear)) {
                return "the wall would be too thin by " + nameOf(*face->face);
            }
        }
    }
    return {};
}

}  // namespace hz::model::exact
