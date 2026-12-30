#pragma once

// Extrusions with exact faces (exact kernel, stage 3): a profile carried along a straight line.

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// The solid that @p profile, on @p plane, sweeps along @p direction by @p distance (against it
/// where that is negative). Null, with why in @p reason, where there is none. Never throws.
///
/// The profile is closed outlines of any curves that a profile is made of, with holes, islands in
/// them, and as many apart as are drawn, each of which is a shell of its own. Nothing is a Boolean.
///
/// **Its faces** are one for each curve: flat for a line, a cylinder for an arc or a circle that
/// goes along the sketch's normal, and a B-spline for one that goes any other way and for every
/// other curve. They are named `<feature>/cap_bottom` (at the sketch), `<feature>/cap_top` and
/// `<feature>/side:<curve>`, a hole's sides `<feature>~hole<k>/side:<curve>`, counted through the
/// outlines, and the faces of an outline after the first `<feature>~region<r>/...`. Its edges are
/// named after them (nameEdgesLogically).
///
/// Its corners are where the sketch's curves join, one after another. Where they miss each other,
/// by no more than a profile's may, its vertices and the edge along the direction there have the
/// gap as their tolerance.
///
/// Refused where the profile is not closed, the distance is nothing, or the direction is along the
/// sketch.
std::unique_ptr<topo::Solid> extrude(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
    const draft::SketchPlane& plane, const math::Vec3& direction, double distance,
    const std::string& feature, std::string* reason = nullptr);

}  // namespace hz::model::exact
