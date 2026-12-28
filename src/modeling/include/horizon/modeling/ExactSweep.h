#pragma once

// Sweeps with exact faces (exact kernel, stage 7): a profile carried along a path, with no facets.

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// What a sweep follows: the curves of a sketch, and its plane.
struct SweepPath {
    std::vector<std::shared_ptr<draft::DraftEntity>> curves;
    draft::SketchPlane plane;
};

namespace exact {

/// The solid that @p profile, on @p plane, sweeps along @p path. Null, with why in @p reason, where
/// there is none. Never throws.
///
/// **The path** is one chain of lines, arcs, polylines and splines, in whatever order and direction
/// they are drawn, or a closed one; it is read whole or refused, with the place. It starts at the
/// end that is on the profile's plane, or else is nearer to the profile, and what is swept starts
/// at the profile: a path that starts short of its plane goes on straight back to it, and one that
/// starts before it is followed from there on.
///
/// **The profile** may have holes, and more than one outline. It need not be on the path, nor
/// square to it. It is carried along as a stiff wire is: it turns with the path, by no more than
/// that, and at the far end it leans as it does at the start. Lines that meet at a corner are
/// mitred. So is a curve that meets its neighbour at an angle: outside the corner the profile goes
/// on straight from the curve's end to the plane that halves the corner, and inside it each place
/// stops where its way before the corner crosses its way after it.
///
/// **Its faces** are flat, or of a cylinder, a cone or a ring, wherever that is what they are, and
/// else a B-spline. They are named `<feature>/cap_bottom` and `<feature>/cap_top`, a second
/// outline's `<feature>~region1/...`, and each side after the curves that it is made by,
/// `<feature>/swept:<profile's>/along:<path's>`. What goes on straight past the end of a curve is a
/// face of its own, with `/after` behind that, or `/before` where it is before the curve's start,
/// and `/piece:0` and on where a side has more than one there. A side that stays in one plane all
/// along the path is one face, called after the first of the path's curves.
///
/// Refused where the profile is not closed, the path starts along its plane or doubles back, a turn
/// is tighter than the profile reaches to its inside, a line is too short for the corners at its
/// ends, or the sweep runs into itself.
std::unique_ptr<topo::Solid> sweep(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                                   const draft::SketchPlane& plane, const SweepPath& path,
                                   const std::string& feature, std::string* reason = nullptr);

}  // namespace exact
}  // namespace hz::model
