#pragma once

// Shells and drafts of solids with exact geometry (exact kernel, stage 6): on their true faces,
// with no facets.

#include <memory>
#include <string>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

/// What shell() and draft() give.
struct RefaceResult {
    /// Made, or Refused or Cancelled with @c reason. Never Empty.
    BooleanOutcome outcome = BooleanOutcome::Refused;
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    std::string reason;
    /// Of draft(): Refused because no face of the part is a side. It would stay as it is.
    bool isWithoutSides = false;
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

/// @p part with its sides leaning by @p angle, in radians, about the plane across @p pull through
/// @p neutral: out above it where that is more than 0, and in below it. A side is a face that
/// nowhere faces more than 30 degrees up or down the pull. Never throws.
///
/// In each plane across the pull what the sides enclose there grows by one distance all round, so
/// that a hole gets narrower where the part gets wider. A flat side stays flat, a round one along
/// the pull is a cone, and sides that go over into one another smoothly do so still. The other
/// faces stay where they are, but for the rounds that sides go over into, as a fillet at the foot
/// of one: those are made again along it, with the radius they have. All faces and edges keep their
/// names; a round may then be in more or fewer pieces than it was, numbered as they are
/// ("<round>#1").
///
/// Refused where a face, an edge or a corner is left no place, a round cannot be made again along
/// the leaning sides, or a side goes over smoothly into a face that is neither.
RefaceResult draft(const topo::Solid& part, const math::Vec3& pull, const math::Vec3& neutral,
                   double angle);

}  // namespace hz::model::exact
