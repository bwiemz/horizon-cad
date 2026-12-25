#pragma once

// A cut straight across an edge, from a line on one of its faces to one on the other: a chamfer.

#include <array>

#include "Band.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// The flat that runs from a line @p away[0] from the edge of @p along on the face on its left to
/// one @p away[1] from it on the face on its right, both measured straight and square to the edge;
/// a cone, where the edge turns about an axis. An inner edge is filled up to it.
///
/// Refused where a face is too round to have a place that far away, where the way from the one line
/// to the other does not keep to one side of both faces, and where it would pass the axis the edge
/// turns about.
Band strike(const topo::HalfEdge& along, const std::array<double, 2>& away,
            const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
