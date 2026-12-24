#pragma once

// A ball rolled along an edge, touching both its faces: what it leaves there.

#include "Band.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// The ball of @p radius on both faces of the edge of @p along, in the direction of that half-edge.
/// Its path is where the two faces moved by the radius cross: away from the material where the edge
/// is an inner one, into it where it sticks out. Of the places they do so it is the one a ball
/// growing from nothing in the edge comes to.
///
/// Refused where a face is rounder than the ball that would roll in it, where no ball of that size
/// touches both, and where the edge turns about its axis more closely than the ball can follow.
Band roll(const topo::HalfEdge& along, double radius, const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
