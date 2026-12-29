#pragma once

// The body that a profile sweeps along a path.

#include <memory>
#include <string>

#include "Route.h"
#include "Strands.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// How the two ends of a sweep are cut: how much farther along the path the profile is there, for
/// each step to the left and up.
struct SweptEnds {
    math::Vec2 first, last;
};

/// The solid that @p strands sweep along @p route, which starts and ends at sections that lean as
/// @p ends says: sound, and clear of itself. Its faces are called after @p feature as exact::sweep
/// says.
///
/// Two lines meet in a mitre, all in the plane that halves their corner. Where an arc or a spline
/// is on either side of a corner, or ends at a slant, the profile's places on the outside of the
/// turn go on straight from it to that plane; those on the inside stop where their two ways cross,
/// which is beside the plane. What goes on straight is a face of its own, called after the curve,
/// `.../along:<curve>/after` or `/before`.
///
/// Refuses (Refusal, Places.h) a leg that is too short for its corners, a turn that is tighter than
/// the profile reaches, a path that doubles back, and what clearOfItself does.
std::unique_ptr<topo::Solid> sweptAlong(const Route& route, const Strands& strands,
                                        const SweptEnds& ends, const std::string& feature,
                                        const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
