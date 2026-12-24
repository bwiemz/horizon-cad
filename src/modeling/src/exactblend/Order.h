#pragma once

// Which edges are blended first, and the same edges again on what that leaves.

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Chain.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

struct Passes {
    std::vector<std::vector<Taken>> all;  ///< each to be blended on what the one before it leaves
    std::string problem;
};

/// Where a corner's three edges are all rounded, and one of them is an inner edge and the other two
/// are not, or the other way about, that one comes first: the two then go on round it from the one
/// to the other. Everything else is as early as that lets it.
Passes passesOf(const std::vector<Group>& groups, bool round);

/// @p edges of @p before, as they are to be chosen on @p after, which is what is left of that:
/// each is the edge there that lies where it did. Named after what they were.
struct Again {
    std::vector<Chosen> edges;
    std::string problem;
};
Again chosenAgain(const std::vector<Taken>& edges, const topo::Solid& after,
                  const math::ModelTolerance& tolerance);

/// The corners of @p part at which three or more ends of @p groups meet, in their order: by where
/// they lie in @p bounds, along x, then y, then z.
std::vector<math::Vec3> cornersInOrder(const std::vector<Group>& groups,
                                       const math::BoundingBox& bounds);

/// The numbers of those of @p part's corners that are where one of @p corners is.
std::map<const topo::Vertex*, std::size_t> numbered(const topo::Solid& part,
                                                    const std::vector<math::Vec3>& corners,
                                                    const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
