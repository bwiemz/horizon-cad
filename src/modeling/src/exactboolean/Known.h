#pragma once

// What whoever made the two solids of a Boolean knows of how they lie on one another, so that it
// need not be found again.

#include <memory>
#include <utility>
#include <vector>

#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// Pairs of surfaces: a face on the first and all of the second surface, as far as that is one a
/// face can be on, have nothing in common but an edge of that face, and lie on one side of one
/// another there. So a ball's round lies to a plane, a cylinder, a cone or a sphere it rolls on.
/// They are held, so that no other surface comes to be where one of them was.
using Touching = std::vector<
    std::pair<std::shared_ptr<const geo::Surface>, std::shared_ptr<const geo::Surface>>>;

/// combine(), where the faces of either solid are known to lie so to those of the other.
BooleanResult combine(const topo::Solid& a, const topo::Solid& b, BooleanType type,
                      const Touching& touching);

}  // namespace hz::model::exact
