#pragma once

// Internal to the geometry library: an outline that has no closed form as a curve, from its places.

#include <functional>
#include <vector>

#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Outline.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {
class NurbsSurface;
}  // namespace hz::geo

namespace hz::geo::detail {

/// A place on an outline.
struct OutlinePlace {
    math::Vec2 uv;
    math::Vec3 point;
    math::Vec3 way;    ///< the unit direction it goes in; zero where none can be told
    math::Vec2 turns;  ///< how fast (u, v) goes, by the length along it
};

/// A stretch of an outline that is known everywhere: its place at any part of the way, from 0 to 1.
struct OutlineStretch {
    std::function<OutlinePlace(double)> at;
    bool backward = false;  ///< from 1 to 0
    math::Vec2 shift;       ///< by whole periods of the surface, added to its (u, v)
};

/// @p stretches, each beginning where the last ends and going the same way there, as one curve of
/// cubics by its length, none of which is farther than @p tolerance from it. Its course on
/// @p surface is given too, where that is not null. A curve of null where they have no length.
Outline fittedOutline(const std::vector<OutlineStretch>& stretches, bool closed, double tolerance,
                      const Surface* surface);

/// The outlines of a B-spline surface (outlinesOf).
Outlines outlinesOfSpline(const NurbsSurface& surface, const intersect::UvBox& box,
                          const math::Vec3& toViewer, const math::ModelTolerance& tolerance);

/// Two unit vectors square to @p toViewer and to one another, the second a quarter turn on from
/// the first as the viewer sees them.
struct ViewAxes {
    math::Vec3 right, up;
    explicit ViewAxes(const math::Vec3& toViewer);
};

/// An outline is fitted within this fraction of the model's tolerance.
inline constexpr double kOutlineShare = 0.05;

}  // namespace hz::geo::detail
