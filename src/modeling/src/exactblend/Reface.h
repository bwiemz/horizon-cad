#pragma once

// A body with its faces on other surfaces: its edges and corners are where those meet.

#include <memory>
#include <string>
#include <vector>

#include "Net.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// The face a face of a net becomes.
struct NewFace {
    /// Null where there is none: its neighbours meet in its place, being smooth with it, as those
    /// of a rounding do.
    std::shared_ptr<const geo::Surface> surface;
    bool reversed = false;
    bool isMoved = true;  ///< @c surface is not the one it was on
    std::string name;
};

/// What refaced() gives.
struct Refaced {
    std::unique_ptr<topo::Solid> body;
    std::string problem;  ///< why there is none; empty where there is
};

/// The body of @p net with its faces as @p faces has them, by their numbers.
///
/// Each corner goes to where its faces' new surfaces meet, being followed from where it was as
/// those go from where they were; and each edge along the curve its two surfaces cross in, past the
/// places its own have gone to. Where two faces go over into one another smoothly they do so still:
/// their edge is the old one, each place of it moved along the normal there.
///
/// A face that is turned over by that, both its sides having crossed one another, as a bevel
/// narrower than a wall, goes: its neighbours meet in its place. So does one with no surface.
/// Anything else that is left no place is a problem, with the faces named.
Refaced refaced(Net net, std::vector<NewFace> faces, const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
