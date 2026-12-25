#pragma once

// A ball rolled along an edge, touching both its faces: what it leaves there.

#include "Band.h"
#include "Changing.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// The ball of @p size on both faces of the edge of @p along, in the direction of that half-edge.
/// Its path is where the two faces moved by the radius cross: away from the material where the edge
/// is an inner one, into it where it sticks out. Of the places they do so it is the one a ball
/// growing from nothing in the edge comes to.
///
/// Refused where a face is rounder than the ball that would roll in it, where no ball of that size
/// touches both, and where the edge turns about its axis more closely than the ball can follow.
///
/// Along a @p part of the edge whose shares differ the ball grows, or gets smaller, evenly with the
/// edge's length. What is left is then the round of the ball at each place from where it touches
/// the one face to where it touches the other, the short way: with one ball all along the same as
/// what that leaves, and between two planes a cone, though not one round its own axis. Two such
/// parts of an edge have the same round where the one ends and the other starts.
Band roll(const topo::HalfEdge& along, double size, const math::ModelTolerance& tolerance,
          const Part& part = {});

}  // namespace hz::model::exact
