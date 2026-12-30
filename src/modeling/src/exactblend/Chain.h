#pragma once

// The edges a blend goes along: those chosen, those that carry on smoothly from them, and which of
// them touch.

#include <array>
#include <string>
#include <vector>

#include "Changing.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

/// By how much an edge is blended, on the left of one of its half-edges and on its right: the
/// ball's radius, twice, or how far away the lines of a chamfer are.
using Sizes = std::array<double, 2>;

/// An edge chosen, its sizes by its own half-edge.
struct Chosen {
    topo::TopologyID edge;
    Sizes size = {};          ///< the largest, where they change along it
    Stops stops = {};         ///< as they change
    std::string name = {};    ///< what its blend is named after; its own name where there is none
    bool followed = false;    ///< not chosen itself (Taken::followed)
    bool fromItsEnd = false;  ///< its pieces are numbered from where its half-edge ends
};

/// An edge to be blended.
struct Taken {
    /// One of its half-edges: the way it runs, and which of its faces is on the left. The edge's
    /// own first one where it was chosen, and otherwise the one that goes on from the one chosen.
    const topo::HalfEdge* along = nullptr;
    Sizes size = {};        ///< by that half-edge, the largest where they change along it
    Stops stops = {};       ///< as they change, along that half-edge
    bool followed = false;  ///< not chosen, but it carries on smoothly from one that was
    std::size_t place = 0;  ///< the edge's among the part's
    std::string name = {};  ///< what its blend is named after
    /// Whether the pieces its blend falls into are numbered from where the edge's own half-edge
    /// ends, and not from where that starts.
    bool fromItsEnd = false;

    const topo::Edge& edge() const { return *along->edge; }
    /// Its sizes where @p along, one of its half-edges, starts or ends, by that one.
    Sizes sizeAt(const topo::HalfEdge& way, bool atEnd) const;
};

/// Edges that touch, each a corner of another's: what is blended in one go.
struct Group {
    std::vector<Taken> edges;  ///< in the part's order
};

struct Gathered {
    std::vector<Group> groups;  ///< in the order of their first edges
    std::string problem;        ///< why they cannot be blended; empty where they can
};

/// Edges that carry on smoothly from one another: each `along` starts where the one before it ends,
/// and has the size there that that one ends with. All have the largest of the chain as their size,
/// and stops where they are not of that all along.
struct Chain {
    std::vector<Taken> edges;
    bool closes = false;  ///< the first carries on from the last, or it is one ring

    const topo::Vertex* start() const { return edges.front().along->origin; }
    const topo::Vertex* end() const { return edges.back().along->twin->origin; }
};

/// The half-edge that carries on smoothly from the end of @p along: it leaves the same corner the
/// way @p along comes to it, and the face on each side of it faces the way the one there did. Null
/// where there is none, or more than one, or where @p along is a ring and ends at its own start.
const topo::HalfEdge* carriesOn(const topo::HalfEdge& along);

/// @p edges of @p part, which all are edges of it, with every edge that carries on smoothly from
/// one of them, at either end and from those again, each with the sizes the one it follows has
/// where they meet, on the same sides. What comes of it is the same in whatever order they are
/// chosen.
Gathered gather(const topo::Solid& part, const std::vector<Chosen>& edges);

/// Where one of @p edges of @p part ends at another that carries on from it but for so little that
/// it is neither smooth nor a corner, as of an outline drawn in few digits: that, in words. Empty
/// where none does.
std::string nearlySmooth(const topo::Solid& part, const std::vector<Chosen>& edges);

/// The chains @p group falls into, each running the way its first edge in the part's order does.
std::vector<Chain> chainsOf(const Group& group);

/// Whether the material round the edge of @p along is less than half a turn, half way along it.
bool sticksOut(const topo::HalfEdge& along);

}  // namespace hz::model::exact
