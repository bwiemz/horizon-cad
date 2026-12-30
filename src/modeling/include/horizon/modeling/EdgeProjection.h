#pragma once

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// An edge's name as what refers to it keeps it (Phase 157): the curve, not
/// one of its chords (model::logicalEdge()), and without the `/piece:<n>` a
/// Boolean gives an edge it keeps or cuts, so it names the edge through
/// later features.
std::string wholeEdgeName(const std::string& tag);

/// How an exact edge that a sketch does not show as a line, a circle or an arc is drawn.
enum class ProjectedAs {
    /// As what it is: an ellipse, a part of one, or a spline.
    Curve,
    /// As a polyline through points of it, a turn of a circle or an ellipse in 32 and as finely
    /// round anything else: what every such edge was drawn as in a sketch of format 35 or before,
    /// which is made of its sides.
    Polyline,
};

/// The edge of @p solid named @p edge (a name as wholeEdgeName() gives it: a
/// curve's chords together) drawn straight onto @p plane (Phase 157), in
/// the plane's own 2D coordinates. An exact edge (topo::Edge::exactCurve) is
/// drawn exactly, whatever it is cut into for anything else:
/// - a line, where it is seen as one: a straight edge, a circle seen edge on;
/// - a circle or an arc, an ellipse or a part of one;
/// - otherwise a spline, one also of an edge in several pieces that follow
///   one another along different curves;
/// - or, with @p as ProjectedAs::Polyline, a polyline for what is neither a
///   line, a circle nor an arc.
/// One that is held in chords is a line, a circle or an arc where it lies
/// parallel to the plane, or a polyline through the chords' ends.
/// A new entity, with nothing else set: its caller names the edge it
/// follows. Null, and why in @p why ("is not there", "is seen end on"),
/// when there is nothing to draw.
std::shared_ptr<draft::DraftEntity> projectEdge(const topo::Solid& solid, const std::string& edge,
                                                const draft::SketchPlane& plane,
                                                std::string* why = nullptr,
                                                ProjectedAs as = ProjectedAs::Curve);

/// projectEdge() of a part in several solids, each with any of the edge's
/// pieces. Where no edge goes by the name, the edges between faces that took
/// one of that name in, flush with it (topo::Face::alsoNamed), are it.
std::shared_ptr<draft::DraftEntity> projectEdge(const std::vector<const topo::Solid*>& solids,
                                                const std::string& edge,
                                                const draft::SketchPlane& plane,
                                                std::string* why = nullptr,
                                                ProjectedAs as = ProjectedAs::Curve);

}  // namespace hz::model
