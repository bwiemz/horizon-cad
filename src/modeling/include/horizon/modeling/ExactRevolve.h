#pragma once

// Revolves with exact faces (exact kernel, stage 3): a profile turned about an axis in its plane.

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// The solid that @p profile, on @p plane, sweeps as it turns by @p angle, above 0 and at most a
/// whole turn, about the axis through @p axisPoint along @p axisDirection. Null, with why in
/// @p reason, where there is none. Never throws.
///
/// The profile is as an extrusion's is (extrude()), each outline to one side of the axis or on it.
/// Outlines may be on both sides of it: what those of one side make is joined to what the others
/// make (combine()). Nothing else is a Boolean.
///
/// **Its faces** are one for each curve: a line square to the axis sweeps a plane, one along it a
/// cylinder, one on it nothing, and any other a cone, to the apex where it meets the axis; an arc
/// centred on the axis a ball, and any other a ring, or the part of its tube on the arc's side of
/// the axis where that reaches it (a B-spline where the arc comes to the axis so nearly along it
/// that it is not known where); every other curve a B-spline. Where the profile meets the axis
/// there is no edge: the face comes to a pole or an apex there, its loop jumping along it in
/// (u, v). An arc that touches the axis between its ends comes to a cusp there on both sides, and
/// is two faces, `/piece:0` and `/piece:1` of its name in the order it runs; a circle that does is
/// one, from cusp to cusp.
///
/// Through a whole turn each curved face has a seam where the profile lies, at u = 0 along its side
/// of the axis; through part of one the profile caps it at each end, and the caps meet along the
/// axis where the profile runs along it. A hole is a cavity, a shell of its own, through a whole
/// turn, and an inner loop of each cap through part of one.
///
/// The faces are named `<feature>/revolved:<curve>`, `<feature>/cap_start` and `<feature>/cap_end`,
/// with a hole's and a second outline's as an extrusion's are, and the edges after them
/// (nameEdgesLogically). Where the sketch's curves miss a corner, by no more than a profile's may,
/// its vertices and the rim it sweeps have the gap as their tolerance.
///
/// Refused where the profile is not closed, or an outline crosses the axis or is not in a plane
/// with it, or the axis has no direction.
std::unique_ptr<topo::Solid> revolve(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
    const draft::SketchPlane& plane, const math::Vec3& axisPoint, const math::Vec3& axisDirection,
    double angle, const std::string& feature, std::string* reason = nullptr);

/// How far from that axis @p profile goes; 0 where it is not closed.
double reachFrom(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                 const draft::SketchPlane& plane, const math::Vec3& axisPoint,
                 const math::Vec3& axisDirection);

}  // namespace hz::model::exact
