#pragma once

// Shells of solids with exact geometry (exact kernel, stage 6): on their true faces, with no
// facets.

#include <memory>
#include <string>
#include <vector>

#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

/// What shell() gives.
struct RefaceResult {
    /// Made, or Refused or Cancelled with @c reason. Never Empty.
    BooleanOutcome outcome = BooleanOutcome::Refused;
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    std::string reason;
};

/// @p part hollowed to walls @p thickness thick, measured in from each of its faces, and open where
/// its faces @p open are. Never throws.
///
/// The part keeps its faces, but for what is open of those, and each wall gets one on the inside:
/// `<feature>/inner:<face>`. A rounding is as much smaller inside, or, in a hollow, larger; one the
/// wall is as thick as has none inside, and its neighbours meet in an edge there, and so where a
/// bevel is too narrow for one. Where the open face goes over smoothly into a wall, that ends
/// square to it, as thick as it is.
///
/// Refused where the wall is too thick for the part: where a face, an edge or a corner is left no
/// place on the inside, or two walls run into one another.
RefaceResult shell(const topo::Solid& part, double thickness,
                   const std::vector<topo::TopologyID>& open, const std::string& feature);

}  // namespace hz::model::exact
