#pragma once

// The bands along edges whose faces look different from place to place along them, as B-splines:
// where rods cross, a rod is cut at a slant, or a face is a B-spline itself.

#include <array>

#include "Band.h"
#include "Changing.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// What a ball of @p radius rolled along @p part of the edge of @p along leaves, touching both its
/// faces, which may be of any kind: roll() for those no closed form is known for.
///
/// Across it is a ball's round to the last digit, and its two lines are where that touches the
/// faces; along it is fitted through places that are solved for exactly, with their derivatives, to
/// a small part of @p tolerance. It runs on past the edge's ends as far as what it ends at may
/// need.
///
/// Refused where a face, or the ball's path, is rounder than the ball that would roll in it, and
/// where the edge sticks out at one place and does not at another.
Band rollAnywhere(const topo::HalfEdge& along, double radius, const math::ModelTolerance& tolerance,
                  const Part& part = {});

/// The same for a cut straight across, from a line @p away[0] from the edge on the left face to one
/// @p away[1] from it on the right one, measured in the plane square to the edge: strike() for
/// those no closed form is known for. Along @p part of the edge; and to the @p walls instead of its
/// own faces, where there are any, as past a corner that another face comes up to.
Band strikeAnywhere(const topo::HalfEdge& along, const std::array<double, 2>& away,
                    const math::ModelTolerance& tolerance, const Part& part = {},
                    const std::array<const topo::Face*, 2>& walls = {});

}  // namespace hz::model::exact
