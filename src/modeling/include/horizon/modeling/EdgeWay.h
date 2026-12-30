#pragma once

#include <optional>
#include <string>
#include <vector>

#include "horizon/topology/Solid.h"

namespace hz::model {

/// What tells the two ends of an edge of a part apart, by the logical names of the faces about it.
/// Which end the edge's own half-edge starts at says nothing for long: it may be the other once
/// something before in the part is changed.
struct EdgeWay {
    /// The faces that meet the edge's own two at its start, and at its end.
    std::vector<std::string> atStart;
    std::vector<std::string> atEnd;
    /// The face on the left of the edge from its start to its end, seen from outside the part. For
    /// where those at its ends do not tell: the same is at both, or they are others now.
    std::string left;
};

/// The way that @p edge's own half-edge runs.
EdgeWay edgeWayOf(const topo::Edge& edge);

/// Whether the own half-edge of @p edge, one of @p bodies, runs @p way, and not the other way
/// round. Nullopt where nothing that @p way has tells.
std::optional<bool> runsThatWay(const std::vector<const topo::Solid*>& bodies,
                                const topo::Edge& edge, const EdgeWay& way);

}  // namespace hz::model
