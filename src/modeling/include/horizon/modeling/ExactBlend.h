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

/// A place along an edge, as the part of its length from where it starts, and the ball's radius
/// there.
struct RadiusAt {
    double at = 0.0;
    double radius = 0.0;
};

/// An edge to round, and with what.
struct BlendEdge {
    topo::TopologyID edge;  ///< by its own name
    double radius = 0.0;    ///< of the ball
    /// Where there are any, the radius at places along the edge, the first at 0 and the last at 1,
    /// and straight between them; @c radius is not looked at then.
    std::vector<RadiusAt> radii = {};
    /// Which end @c radii start at: where the edge's own half-edge starts, or, where this is set,
    /// where that ends.
    bool fromItsEnd = false;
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

/// Whether the faces beside @p edge, one of a solid with exact geometry, carry on into one another
/// there, so that there is nothing to round or bevel: neither fillet() nor chamfer() takes it.
bool isSmooth(const topo::Edge& edge);

/// @p part with each of @p edges rounded by a ball that rolls along it, touching both its faces: an
/// edge that sticks out loses what the ball does not reach, and an inner one is filled up to it.
/// @p part may hold several bodies that do not meet one another. Never throws, and does nothing
/// another way where it cannot be done so: the catalogue of stage 6's plan says what can be.
///
/// Where the radius changes along an edge, the ball at each place of it leaves its round from where
/// it touches the one face to where it touches the other, and the edges that carry on from that one
/// have the radius it ends with. At a corner where three or more edges are rounded it does not
/// change.
///
/// Its new faces are `<feature>/fillet/<edge>`, and where an edge's radius changes one way and then
/// another, `<feature>/fillet/<edge>/<k>` for each piece of it, numbered as its radii go.
BlendResult fillet(const topo::Solid& part, const std::vector<BlendEdge>& edges,
                   const std::string& feature);

/// @p part with each of @p edges bevelled from a line @p onLeft away from it on its left face
/// (its half-edge's) to one @p onRight away on its right face (the twin's), both measured straight
/// and square to the edge. Otherwise as fillet(), its new faces `<feature>/chamfer/<edge>`, and
/// `<feature>/chamfer/<edge>/over:0` or `:1` for a piece between two edges that carry on from one
/// another over a corner that leans.
BlendResult chamfer(const topo::Solid& part, const std::vector<topo::TopologyID>& edges,
                    double onLeft, double onRight, const std::string& feature);

}  // namespace hz::model::exact
