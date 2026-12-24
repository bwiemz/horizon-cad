#pragma once

// Boxes around exact curves and surfaces, for finding what can meet what. Each holds what it is
// around for certain: the extremes of a conic are found where its derivative along an axis
// vanishes, and a B-spline's from its control points, cut finer where they reach furthest.

#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A box in a surface's parameters; empty (max below min) until something is added.
struct ParameterBox {
    math::Vec2 min{1e300, 1e300};
    math::Vec2 max{-1e300, -1e300};

    void add(const math::Vec2& p);
    void add(const ParameterBox& other);
    bool holds(const math::Vec2& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
};

/// The box of @p curve between @p t0 and @p t1 (either way round). Not valid where a coordinate
/// is not finite. A B-spline's may be too large by @p slack of its size: the less, the longer it
/// takes.
math::BoundingBox curveBounds(const geo::Curve3& curve, double t0, double t1, double slack = 1e-9);

/// Grows @p box, which holds the ends of the stretch of @p curve between @p t0 and @p t1 (either
/// way round) moved by @p shift, to hold all of that. A B-spline's may reach past it along each
/// axis by @p slack of how far its control points reach along it: the less, the longer it takes.
void addStretch(ParameterBox& box, const geo::Curve2D& curve, double t0, double t1,
                const math::Vec2& shift, double slack);

/// @p box grown by @p by on every side; a box that is not valid stays so.
math::BoundingBox grown(const math::BoundingBox& box, double by);

/// Whether both corners of @p box are finite and it is valid.
bool isFinite(const math::BoundingBox& box);
bool isFinite(const math::Vec3& p);

}  // namespace hz::model::exact
