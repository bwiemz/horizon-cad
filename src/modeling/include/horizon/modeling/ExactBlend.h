#pragma once

// Fillets and chamfers of solids with exact geometry (exact kernel, stage 6): on their true faces,
// with no facets.

#include <memory>
#include <string>
#include <vector>

#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

/// An edge to round, and with what.
struct BlendEdge {
    topo::TopologyID edge;  ///< by its own name
    double radius = 0.0;    ///< of the ball
};

/// What fillet() and chamfer() give.
struct BlendResult {
    /// Made, or Refused or Cancelled with @c reason. Never Empty.
    BooleanOutcome outcome = BooleanOutcome::Refused;
    /// The part's bodies, those with no edge chosen as they were.
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    std::string reason;
    /// The edges that carry on smoothly from those chosen, and so were blended with them.
    std::vector<topo::TopologyID> followed;
};

/// @p part with each of @p edges rounded by a ball that rolls along it, touching both its faces: an
/// edge that sticks out loses what the ball does not reach, and an inner one is filled up to it.
/// @p part may hold several bodies that do not meet one another. Never throws, and does nothing
/// another way where it cannot be done so: the catalogue of stage 6's plan says what can be.
///
/// Its new faces are `<feature>/fillet/<edge>`.
BlendResult fillet(const topo::Solid& part, const std::vector<BlendEdge>& edges,
                   const std::string& feature);

/// @p part with each of @p edges bevelled from a line @p onLeft away from it on its left face
/// (its half-edge's) to one @p onRight away on its right face (the twin's), both measured straight
/// and square to the edge. Otherwise as fillet(), its new faces `<feature>/chamfer/<edge>`.
BlendResult chamfer(const topo::Solid& part, const std::vector<topo::TopologyID>& edges,
                    double onLeft, double onRight, const std::string& feature);

}  // namespace hz::model::exact
