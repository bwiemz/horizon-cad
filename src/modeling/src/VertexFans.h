#pragma once

#include "horizon/topology/Solid.h"

namespace hz::model {

/// Gives each fan of faces round a vertex of @p solid a vertex of its own. Bodies that touch along
/// an edge or at a point were welded there into one vertex that two shells share, and a shell that
/// pinches to a point shares one with itself: a vertex no solid has, which the counts (vertex, edge
/// and face) took for a solid that is not one, or for no solid at all. The faces round a vertex are
/// walked from one to the next across their edges; each such fan after the first takes a copy of
/// the vertex, so what touches there touches without sharing anything.
///
/// Every live vertex a face is at is left with an outgoing half-edge that starts at it.
void splitVertexFans(topo::Solid& solid);

}  // namespace hz::model
