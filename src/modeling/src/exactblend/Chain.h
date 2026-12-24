#pragma once

// The edges a blend goes along: those chosen, those that carry on smoothly from them, and which of
// them touch.

#include <string>
#include <vector>

#include "horizon/modeling/ExactBlend.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// An edge to be blended.
struct Taken {
    /// One of its half-edges: the way it runs, and which of its faces is on the left. The edge's
    /// own first one where it was chosen, and otherwise the one that goes on from the one chosen.
    const topo::HalfEdge* along = nullptr;
    double radius = 0.0;
    bool followed = false;  ///< not chosen, but it carries on smoothly from one that was

    const topo::Edge& edge() const { return *along->edge; }
};

/// Edges that touch, each a corner of another's: what is blended in one go.
struct Group {
    std::vector<Taken> edges;  ///< in the part's order
};

struct Gathered {
    std::vector<Group> groups;  ///< in the order of their first edges
    std::string problem;        ///< why they cannot be blended; empty where they can
};

/// The half-edge that carries on smoothly from the end of @p along: it leaves the same corner the
/// way @p along comes to it, and the face on each side of it faces the way the one there did. Null
/// where there is none, or more than one, or where @p along is a ring and ends at its own start.
const topo::HalfEdge* carriesOn(const topo::HalfEdge& along);

/// @p edges of @p part, which all are edges of it, with every edge that carries on smoothly from
/// one of them, at either end and from those again, each with the radius of the one it follows.
/// What comes of it is the same in whatever order they are chosen.
Gathered gather(const topo::Solid& part, const std::vector<BlendEdge>& edges);

}  // namespace hz::model::exact
