#pragma once

// The lines of a view: which stretches of its curves the viewer sees, and which are behind
// something.

#include <cstddef>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Curves.h"
#include "Flat.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

/// One line of a view, seen or hidden all along.
struct ViewLine {
    FlatPiece piece;
    std::size_t body = 0;              ///< by its place among the bodies
    const topo::Edge* edge = nullptr;  ///< null for an outline
    topo::TopologyID source;           ///< the edge's name, or `<face>/outline:<k>`
    ProjectedEdge::Kind kind = ProjectedEdge::Kind::Edge;
    bool visible = true;
    /// Whether another line of the view, drawn wherever this one is, lies over all of it.
    bool covered = false;
    double span = 0.0;  ///< ProjectedEdge::span
};

/// The lines of a view.
struct ViewLines {
    std::vector<ViewLine> lines;  ///< body by body: its edges, then its outlines
    std::string problem;          ///< what could not be followed; empty when nothing is missing
    int looks = 0;                ///< how many lines of sight it took
    int unclear = 0;              ///< how many stretches no line of sight beside them could tell of
};

/// The lines of @p bodies together, each prepared at @p tolerance, as @p plane shows them.
///
/// What is seen of a curve changes only where it passes behind the edge of what is in front (a
/// curve with the face in view on one side of it alone), or goes through a face of another body.
/// It is divided there, and one line of sight, just beside the middle of each stretch, on a side
/// where its own face is in view, says whether that face is the first thing on it. A curve beside
/// which no face is in view is behind its own body.
///
/// Neighbours that are alike are one line again: a circle that is seen all round is one.
ViewLines linesOf(const std::vector<Operand>& bodies, const ViewPlane& plane,
                  const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
