#pragma once

// The faces that a ball rolled along an edge has left, told by their shape: a fillet's, whoever
// made it.

#include <optional>

#include "../exactboolean/Operand.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// The radius of the ball that @p face is a round of, that being the same all over it; more than 0
/// where the face is round about what is inside the part, as one along an edge that sticks out is.
/// Nothing for a face that is none.
std::optional<double> rolledRadius(const FaceDomain& face, const math::ModelTolerance& tolerance);

/// Whether the ball of @p radius that left the face of @p h went along @p h, on whose other side is
/// what it touched there; else it went across it, from the edge's one side on to its other, or
/// stopped there.
bool wentAlong(const topo::HalfEdge& h, double radius);

}  // namespace hz::model::exact
