#include "Slant.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "../exactboolean/Probe.h"
#include "Across.h"
#include "Through.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// The most of a side's way out that is up or down the pull, and how much more an edge that lies
/// on that very slope may have by standing off it, as a ball's does that is cut halfway up.
constexpr double kSteepest = 0.5;
constexpr double kSlack = 1e-6;
constexpr double kRounding = 1e-9;
/// An axis is along the pull when it turns from it by no more than this, in radians.
constexpr double kAlong = 1e-10;
/// How far a fit stands off at most what it is of, as a part of the tolerance, and how far its
/// normal is turned, in radians: as a blend's own.
constexpr double kShare = 0.02;
constexpr double kAngle = 0.2 * kSmooth;
/// How many places along each parameter tell whether a face is too round to lean.
constexpr int kLooks = 9;
/// How far past a face its surface is made, as a part of it, and by how many times what it moves.
constexpr double kPast = 0.05;
constexpr double kMoves = 4.0;

double outOf(const geo::Frame& frame) {
    return frame.x.cross(frame.y).dot(frame.z) > 0.0 ? 1.0 : -1.0;
}

Offset refused(std::string why) {
    Offset offset;
    offset.problem = std::move(why);
    return offset;
}

template <class Made, class... Args>
Offset made(Args&&... args) {
    Offset offset;
    offset.surface = std::make_shared<Made>(std::forward<Args>(args)...);
    return offset;
}

/// A way out of a side, as the way it goes out across the pull and how much it is up that.
struct Facing {
    Vec3 across;       ///< a unit vector
    double up = 0.0;   ///< for each length across
    double far = 0.0;  ///< the length across of the way out, that being 1
};

Facing facingOf(const Vec3& out, const Vec3& pull) {
    const double up = out.dot(pull);
    const Vec3 across = out - pull * up;
    const double far = across.length();
    if (!(far > 0.0)) return {};
    return {across / far, up / far, far};
}

/// A cone about @p frame, or a cylinder where it does not lean, whose radius is @p radius at the
/// frame's origin and grows by @p rate for each length along its axis.
Offset roundOn(const geo::Frame& frame, double radius, double rate, double scale,
               const geo::Interval& v, const math::ModelTolerance& tolerance) {
    if (std::abs(rate) * scale * (v.max - v.min) <= kShare * tolerance.linear) {
        const double middle = radius + rate * scale * 0.5 * (v.min + v.max);
        return made<geo::Cylinder>(frame, std::abs(middle), scale);
    }
    return made<geo::Cone>(frame, radius, std::atan(rate), scale);
}

/// A cylinder or a cone along the pull when it leans, whose radius is @p radius at the origin of
/// @p frame and grows by @p rate for each length along its axis.
Offset roundLeaning(const geo::Frame& frame, double radius, double rate, double scale,
                    bool reversed, const geo::Interval& v, const Slant& slant,
                    const math::ModelTolerance& tolerance) {
    const auto radiusAt = [&](double at) { return radius + rate * scale * at; };
    // Which side of its tip a cone is on, and whether what is in it is the part.
    const double side = radiusAt(0.5 * (v.min + v.max)) < 0.0 ? -1.0 : 1.0;
    const double out = outOf(frame) * (reversed ? -1.0 : 1.0);
    const double turn = side * out * slant.rate;
    const double newRadius = radius + turn * slant.heightOf(frame.origin);
    const double newRate = rate + turn * frame.z.dot(slant.pull);
    for (const auto& [end, inward] : {std::pair(v.min, -1.0), {v.max, 1.0}}) {
        if (side * radiusAt(end) <= tolerance.linear) {
            // It comes to its tip there, and has to go on doing so.
            if (!(side * newRate * inward < 0.0)) return refused("its tip has no place left");
        } else if (!(side * (newRadius + newRate * scale * end) > tolerance.linear)) {
            return refused("it would come to a point");
        }
    }
    return roundOn(frame, newRadius, newRate, scale, v, tolerance);
}

/// A side's surface with each place of it moved.
class Leaned {
public:
    Leaned(const geo::Surface& surface, bool reversed, const Slant& slant)
        : m_surface(surface), m_way(reversed ? -1.0 : 1.0), m_slant(slant) {}

    struct Place {
        geo::SurfacePoint at;
        /// How much larger a piece of it is than one of the surface, less than 0 where it is
        /// folded.
        double grows = 0.0;
        bool isThere = false;
    };

    Place at(double u, double v) const {
        std::optional<geo::SurfaceDerivatives> s;
        if (m_surface.kind() == geo::SurfaceKind::Nurbs) {
            s = static_cast<const geo::NurbsSurface&>(m_surface).continued(u, v);
        } else {
            s = m_surface.derivatives(u, v);
        }
        if (!s) return {};
        const Vec3 cross = s->du.cross(s->dv);
        const double length = cross.length();
        if (!(length > 0.0)) return {};
        const Vec3 normal = cross / length;
        const Vec3 out = normal * m_way;
        const Facing facing = facingOf(out, m_slant.pull);
        if (!(facing.far > 0.0)) return {};
        const double height = m_slant.heightOf(s->point);
        const auto turnOf = [&](const Vec3& by) {
            const Vec3 turned = (by - normal * by.dot(normal)) * (m_way / length);
            const Vec3 flat = turned - m_slant.pull * turned.dot(m_slant.pull);
            return (flat - facing.across * flat.dot(facing.across)) / facing.far;
        };
        const auto along = [&](const Vec3& step, const Vec3& turn) {
            return step + (facing.across * step.dot(m_slant.pull) + turn * height) * m_slant.rate;
        };
        Place place;
        place.isThere = true;
        place.at.point = m_slant.moved(s->point, out);
        place.at.du = along(s->du, turnOf(s->duu.cross(s->dv) + s->du.cross(s->duv)));
        place.at.dv = along(s->dv, turnOf(s->duv.cross(s->dv) + s->du.cross(s->dvv)));
        const Vec3 facesNow = facing.across + m_slant.pull * (facing.up - m_slant.rate);
        place.grows = place.at.du.cross(place.at.dv).dot(facesNow) * m_way / length;
        return place;
    }

private:
    const geo::Surface& m_surface;
    double m_way;
    const Slant& m_slant;
};

/// The part of one of a surface's parameters that is needed, past the face's @p part by @p by, on a
/// surface that has it over @p range and goes on past that where @p goesOn.
geo::Interval neededOf(const geo::Interval& part, double by, const geo::Interval& range,
                       bool periodic, bool goesOn) {
    if (periodic && part.max - part.min >= (range.max - range.min) * (1.0 - kRounding)) {
        return {part.min, part.min + (range.max - range.min)};
    }
    const geo::Interval wide{part.min - by, part.max + by};
    if (periodic && wide.max - wide.min >= range.max - range.min) {
        const double middle = 0.5 * (part.min + part.max);
        const double half = 0.5 * (range.max - range.min);
        return {middle - half, middle + half};
    }
    if (periodic || goesOn) return wide;
    return {std::max(wide.min, range.min), std::min(wide.max, range.max)};
}

/// Whether there is a place of @p leaned, not folded, everywhere over @p u and @p v.
bool isWholeOver(const Leaned& leaned, const geo::Interval& u, const geo::Interval& v) {
    for (int i = 0; i < kLooks; ++i) {
        for (int j = 0; j < kLooks; ++j) {
            const Leaned::Place place = leaned.at(u.min + (u.max - u.min) * i / (kLooks - 1),
                                                  v.min + (v.max - v.min) * j / (kLooks - 1));
            if (!place.isThere || !(place.grows > kRounding)) return false;
        }
    }
    return true;
}

/// How far past a face, and what it moves by, its surface is followed: as far as it is asked for,
/// or by as much of that as there is.
constexpr std::array<double, 4> kRooms = {1.0, 0.5, 0.2, 0.0};

Offset fitted(const geo::Surface& surface, bool reversed, const geo::intersect::UvBox& box,
              const Slant& slant, double room, const math::ModelTolerance& tolerance) {
    const Leaned leaned(surface, reversed, slant);
    double most = 0.0;
    double fastU = 1e300;
    double fastV = 1e300;
    for (int i = 0; i < kLooks; ++i) {
        for (int j = 0; j < kLooks; ++j) {
            const double u = box.u.min + (box.u.max - box.u.min) * i / (kLooks - 1);
            const double v = box.v.min + (box.v.max - box.v.min) * j / (kLooks - 1);
            const Leaned::Place place = leaned.at(u, v);
            if (!place.isThere) return refused("it comes to a point");
            if (!(place.grows > kRounding)) return refused("it is too round in places");
            const geo::SurfaceDerivatives s = surface.derivatives(u, v);
            most = std::max(most, std::abs(slant.rate * slant.heightOf(s.point)));
            fastU = std::min(fastU, s.du.length());
            fastV = std::min(fastV, s.dv.length());
        }
    }
    const bool isSpline = surface.kind() == geo::SurfaceKind::Nurbs;
    Offset offset;
    for (const double share : kRooms) {
        if (share > 0.0 && room == 0.0) continue;
        const auto past = [&](const geo::Interval& part, double fast) {
            return kPast * (part.max - part.min) +
                   (fast > 0.0 ? (kMoves * most + share * room) / fast : 0.0);
        };
        const geo::Interval u =
            neededOf(box.u, past(box.u, fastU), surface.uRange(), surface.periodicU(), isSpline);
        const geo::Interval v =
            neededOf(box.v, past(box.v, fastV), surface.vRange(), surface.periodicV(), isSpline);
        if (share > 0.0 && !isWholeOver(leaned, u, v)) continue;
        const auto courseOver = [](const geo::Interval& part, bool periodic,
                                   const geo::Interval& range) {
            Course course{part.min, part.max, {}, {}};
            const double all = range.max - range.min;
            if (periodic && part.max - part.min >= all * (1.0 - kRounding)) {
                course.closes = kSmoothest;
            }
            return course;
        };
        Course alongU = courseOver(u, surface.periodicU(), surface.uRange());
        Course alongV = courseOver(v, surface.periodicV(), surface.vRange());
        if (isSpline) {
            const auto& spline = static_cast<const geo::NurbsSurface&>(surface);
            alongU = courseOff(spline, true, u);
            alongV = courseOff(spline, false, v);
        }
        offset.surface = surfaceThrough([&](double s, double t) { return leaned.at(s, t).at; },
                                        alongU, alongV, kShare * tolerance.linear, kAngle);
        if (offset.surface) return offset;
    }
    offset.problem = "it could not be followed closely enough";
    return offset;
}

}  // namespace

Vec3 Slant::moved(const Vec3& p, const Vec3& out) const {
    return p + facingOf(out, pull).across * (heightOf(p) * rate);
}

bool isSide(const FaceDomain& face, const Slant& slant, const math::ModelTolerance& tolerance) {
    const geo::Surface& surface = *face.face->exactSurface;
    const auto isSteep = [&](const Vec2& uv) {
        const Vec3 normal = surface.normal(uv.x, uv.y);
        return normal.length() < 0.5 ||  // at a tip: it is as what is round that
               std::abs(normal.dot(slant.pull)) <= kSteepest + kSlack;
    };
    for (const UvPiece& piece : face.pieces) {
        if (piece.curve == nullptr) continue;
        for (int i = 0; i <= kLooks; ++i) {
            const double t = piece.t0 + (piece.t1 - piece.t0) * i / kLooks;
            if (!isSteep(piece.curve->evaluate(t) + piece.shift)) return false;
        }
    }
    if (surface.kind() == geo::SurfaceKind::Plane) return true;
    for (const Vec3& p : placesIn(face, tolerance)) {
        if (!isSteep(surface.invert(p))) return false;
    }
    return true;
}

Offset leaning(const std::shared_ptr<const geo::Surface>& surface, bool reversed,
               const geo::intersect::UvBox& box, const Slant& slant, double room,
               const math::ModelTolerance& tolerance) {
    if (slant.rate == 0.0) return {surface, false, {}};
    const auto isAlong = [&](const geo::Frame& frame) {
        return frame.z.cross(slant.pull).length() <= kAlong;
    };
    switch (surface->kind()) {
        case geo::SurfaceKind::Plane: {
            const auto& plane = static_cast<const geo::Plane&>(*surface);
            const double way = reversed ? -1.0 : 1.0;
            const Vec3 out = plane.frame().z * (outOf(plane.frame()) * way);
            const Facing facing = facingOf(out, slant.pull);
            // About its line in the neutral plane: by the place of that nearest to the given one,
            // which is the same for all that are in one plane.
            const Vec3 to =
                slant.neutral +
                facing.across * ((plane.frame().origin - slant.neutral).dot(out) / facing.far);
            const Vec3 now = unitOf(facing.across + slant.pull * (facing.up - slant.rate));
            return made<geo::Plane>(geo::Frame::fromAxis(to, now * way, plane.frame().x),
                                    plane.scale());
        }
        case geo::SurfaceKind::Cylinder: {
            const auto& cylinder = static_cast<const geo::Cylinder&>(*surface);
            if (!isAlong(cylinder.frame())) break;
            return roundLeaning(cylinder.frame(), cylinder.radius(), 0.0, cylinder.axialScale(),
                                reversed, box.v, slant, tolerance);
        }
        case geo::SurfaceKind::Cone: {
            const auto& cone = static_cast<const geo::Cone&>(*surface);
            if (!isAlong(cone.frame())) break;
            return roundLeaning(cone.frame(), cone.radius(), std::tan(cone.halfAngle()),
                                cone.axialScale(), reversed, box.v, slant, tolerance);
        }
        case geo::SurfaceKind::Sphere:
        case geo::SurfaceKind::Torus:
        case geo::SurfaceKind::Nurbs:
            break;
    }
    return fitted(*surface, reversed, box, slant, room, tolerance);
}

}  // namespace hz::model::exact
