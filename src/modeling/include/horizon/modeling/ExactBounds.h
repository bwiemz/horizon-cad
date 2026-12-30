#pragma once

// The size of a part, as it is measured and told: exact::boundsOf holds a part for certain, but may
// be a good deal too large.

#include "horizon/math/BoundingBox.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// The smallest box around @p face: it reaches as far along each axis as the face's edges, or a
/// place inside it where it turns back, within a hundred-millionth of its size. Edges are taken
/// where their curves are, whatever their tolerances. A face with no exact surface is boxed by its
/// corners. Not valid where boundsOf(face) is not.
math::BoundingBox smallestBoxOf(const topo::Face& face);

/// The smallest box around @p solid: its live faces' together. Not valid when one of them has none.
math::BoundingBox smallestBoxOf(const topo::Solid& solid);

}  // namespace hz::model::exact
