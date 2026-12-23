#pragma once

// Booleans of solids with exact geometry (exact kernel, stage 5): on their true faces, with no
// facets.

#include "horizon/math/BoundingBox.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// The box around @p face, the bulge of its surface included, which its vertices' box leaves out
/// (a cylinder's side has two vertices). It holds every point of the face, grown by its edges'
/// tolerances where those are above the model's resolution. On a plane, cylinder, cone, sphere or
/// torus bounded by lines, circles and ellipses it is the smallest such box; a B-spline surface
/// is boxed by its control points, which stand off it a little, and a B-spline edge to a
/// billionth of its size. A face with no exact surface is boxed by its vertices. Not valid for a
/// face with no loop or a coordinate that is not finite.
math::BoundingBox boundsOf(const topo::Face& face);

/// The box around @p solid: its live faces' together. Not valid when one of them has none.
math::BoundingBox boundsOf(const topo::Solid& solid);

}  // namespace hz::model::exact
