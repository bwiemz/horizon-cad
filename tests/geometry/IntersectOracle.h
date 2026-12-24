#pragma once

// What a surface/surface intersection is checked against (exact kernel, stage 4), whatever path
// made it: its curves and points lie on both surfaces within the tolerances they carry, its
// pcurves say the same as its curves and stay in the boxes, and nothing is missing, by witnesses
// found without the library: the sign changes of one surface's distance along the other's
// iso-lines.

#include <memory>

#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"

namespace hz::test {

/// Every branch, sampled at 64 parameters, and every point lies within its own tolerance of both
/// surfaces, and that tolerance is at most @p tol; each branch's pcurves agree with its curve
/// within it, end to end, and stay in the boxes (allowing @p tol over the surface's speed); each
/// branch that names a point ends exactly at it; no stretch of a curve is there twice.
void expectOnBoth(const geo::intersect::SurfaceIntersection& r, const geo::Surface& a,
                  const geo::intersect::UvBox& boxA, const geo::Surface& b,
                  const geo::intersect::UvBox& boxB, double tol);

/// Along 64 iso-lines of each box in each direction, every place where the other surface's
/// signed distance changes sign inside its box (found by bisection) lies within 10 tol of a
/// branch, a point or an overlap, or in the region of a branch or a touching point: joined to it by
/// a stretch of the surface within the tolerance of the other. Returns how many such places there
/// were. With
/// @p onAOnly, along A's iso-lines only: a NURBS surface A against a typed B needs no projection.
int expectComplete(const geo::intersect::SurfaceIntersection& r, const geo::Surface& a,
                   const geo::intersect::UvBox& boxA, const geo::Surface& b,
                   const geo::intersect::UvBox& boxB, double tol, bool onAOnly = false);

/// Both.
void expectSound(const geo::intersect::SurfaceIntersection& r, const geo::Surface& a,
                 const geo::intersect::UvBox& boxA, const geo::Surface& b,
                 const geo::intersect::UvBox& boxB, double tol);

/// The farthest a point of either branch is from the other, sampled.
double hausdorff(const geo::intersect::Branch& a, const geo::intersect::Branch& b);

/// The distance from @p p to the branch.
double distanceTo(const geo::intersect::Branch& b, const math::Vec3& p);

/// The branch's length, sampled.
double lengthOf(const geo::intersect::Branch& b);

/// The distance from @p p to @p s: closed for a typed surface, a projection for a NURBS.
double distanceTo(const geo::Surface& s, const math::Vec3& p);

}  // namespace hz::test
