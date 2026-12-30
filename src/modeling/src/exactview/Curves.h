#pragma once

// The curves a view of a part shows, before it is known which of them can be seen: its edges, and
// where its round faces turn from the viewer.

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Flat.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

/// One curve of a view. All along it the same faces look at the viewer beside it.
struct ViewCurve {
    FlatPiece piece;
    /// The edge it is of. Null for an outline.
    const topo::Edge* edge = nullptr;
    /// The face it is an outline of, by its place in the operand.
    std::size_t outlineOf = 0;
    /// The edge's name, or `<face>/outline:<k>`.
    topo::TopologyID source;
    ProjectedEdge::Kind kind = ProjectedEdge::Kind::Edge;
    /// The face that looks at the viewer to the left of the curve in the view, the way its
    /// parameter grows, and the one to its right, by their places in the operand: none where the
    /// one there looks away, or is seen edge on.
    std::optional<std::size_t> left, right;
    /// Whether the material itself covers it all along: an outline where the face is hollow.
    bool covered = false;
    double span = 0.0;  ///< ProjectedEdge::span

    /// Whether what is behind the faces beside it comes into view as one passes over it.
    bool bounds() const { return left.has_value() != right.has_value(); }
};

/// The curves of a view.
struct ViewCurves {
    std::vector<ViewCurve> curves;  ///< the edges in the solid's order, then each face's outlines
    std::vector<char> edgeOn;       ///< of each face: whether all of it is seen edge on
    std::string problem;            ///< what could not be followed; empty when nothing is missing
};

/// The curves of @p part as @p plane shows it.
///
/// An edge is a curve of its own kind (Flat.h), in one piece unless what is beside it changes. A
/// line drawn on a face alone, as the seam of a cylinder is, is none; an edge whose faces go over
/// into one another (within a degree) is Tangent, and Silhouette where one of the two looks at the
/// viewer and the other does not: there it is the outline of both. So is a line between two facets
/// of one face (logicalFace), and elsewhere it is none.
///
/// A round face's outlines (geo::outlinesOf) are cut where they leave it. One that runs along an
/// edge is that edge. They are numbered from 1 by the way the face looks there in the view,
/// counter-clockwise from a slanted direction (so that no level or upright one is near where the
/// count begins), those that go all the way round after the others, the longest first; the parts
/// of an outline that is cut in two have one number.
ViewCurves curvesOf(const Operand& part, const ViewPlane& plane,
                    const math::ModelTolerance& tolerance);

/// The place on @p side's face, and the direction of its edge there the way @p side runs, at the
/// parameter @p t of the edge's curve (past its end, for a closed one, round again). The course a
/// half-edge has on its face need not go in step with the edge: the place is the one nearest the
/// edge's, to well within @p tolerance.
struct EdgePlace {
    math::Vec2 uv;
    math::Vec3 point;
    math::Vec3 along;  ///< unit; none where the curve stands still
};
EdgePlace placeOn(const topo::HalfEdge& side, double t, double tolerance);

}  // namespace hz::model::exact
