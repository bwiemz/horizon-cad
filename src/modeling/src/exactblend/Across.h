#pragma once

// The planes across an edge in which its two faces look the same all along it. In each of them a
// face is a straight line or a circle, and what a ball or a chamfer does to the edge is plane
// geometry.

#include <array>
#include <memory>
#include <string>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// Two directions nearer one another than this, in radians, are one: faces that meet so do so
/// smoothly, and an edge that goes on so goes on smoothly.
inline constexpr double kSmooth = 1e-6;

/// The unit vector along @p v, however short that is.
inline math::Vec3 unitOf(const math::Vec3& v) {
    return v / v.length();
}

/// The planes square to a straight line, or the half-planes that end at an axis. A place in one of
/// them is (x, y) along the frame's own x and y, or (distance from the axis, height along it), and
/// is given in all of them by where the plane is: a distance along the frame's z, or an angle about
/// it from the frame's x.
struct Across {
    bool turns = false;  ///< about the frame's z, rather than along it
    geo::Frame frame;    ///< right-handed

    math::Vec3 at(const math::Vec2& place, double where) const;
    math::Vec2 placeOf(const math::Vec3& point) const;
    /// @p v as it is in the plane at @p where, what stands out of that left off.
    math::Vec2 flat(const math::Vec3& v, double where) const;
    /// Where the plane through @p point is. Of an angle, the one nearest @p near.
    double whereOf(const math::Vec3& point, double near = 0.0) const;
    /// The line, or the circle, that @p place runs along from plane to plane, by where the plane
    /// is. Null for a place on the axis, which stays where it is.
    std::shared_ptr<const geo::Curve3> course(const math::Vec2& place) const;
};

/// A face in those planes: a straight line without end, or a circle.
struct Outline {
    bool round = false;
    math::Vec2 on;            ///< a place of the line, or the circle's centre
    math::Vec2 normal;        ///< of a line, out of the material
    double radius = 0.0;      ///< of a circle
    bool outOfRound = false;  ///< a circle's normal out of the material points from its centre

    /// The place of it nearest @p p, and its normal out of the material there.
    math::Vec2 nearest(const math::Vec2& p) const;
    math::Vec2 normalAt(const math::Vec2& p) const;
};

/// An edge between two faces that are straight along it, or turn with it about one axis.
struct EdgeSection {
    Across across;
    math::Vec2 edge;              ///< where it is in every plane
    std::array<Outline, 2> face;  ///< the one on the half-edge's left, and its twin's
    bool convex = false;          ///< it sticks out: the material round it is less than half a turn
    bool closed = false;          ///< it is a whole circle
    /// Where the half-edge starts and ends, from < to.
    double from = 0.0, to = 0.0;
    /// Why there is no such section. Empty where there is.
    std::string problem;
    /// Whether that is only because its faces are of no such kind, or not placed so.
    bool otherKind = false;
};

/// The edge of @p along in the planes across it, in the direction of that half-edge. Its faces are
/// planes, cylinders, cones, balls or tori that run along one line or turn about one axis, to
/// within a small part of @p tolerance over the length of the edge; or the problem says why not.
EdgeSection sectionOf(const topo::HalfEdge& along, const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
