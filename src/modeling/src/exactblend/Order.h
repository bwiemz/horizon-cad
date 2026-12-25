#pragma once

// Which edges are blended first, and the same edges again on what that leaves.

#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <vector>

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

/// @p edges as they are to be chosen on the part they are of.
std::vector<Chosen> chosenOf(const std::vector<Taken>& edges);

/// @p edges as they are to be chosen on @p after, which is what the passes before leave of the part
/// they are of: each is what is left of it there, by its name. Named after what they were.
struct Again {
    std::vector<Chosen> edges;
    std::string problem;
};
Again chosenAgain(const std::vector<Taken>& edges, const topo::Solid& after);

/// A corner at which three or more blends end, by where it is and by what they are named after: a
/// part may have two in one place.
struct Cornered {
    math::Vec3 at;
    std::set<std::string> edges;
};

/// Those of @p groups in their order: by where they lie in @p bounds, along x, then y, then z.
std::vector<Cornered> cornersInOrder(const std::vector<Group>& groups,
                                     const math::BoundingBox& bounds);

/// Which of @p corners each of those is that @p groups end at.
std::map<const topo::Vertex*, std::size_t> numbered(const std::vector<Group>& groups,
                                                    const std::vector<Cornered>& corners,
                                                    const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
