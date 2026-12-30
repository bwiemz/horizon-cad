#pragma once

// Internal to the exact validator: what of a solid is as it was in one it was made from.

#include <cstddef>
#include <vector>

#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::topo::detail {

/// Tells which edges and loops of a solid are those of others it was made of, to the last bit: on
/// the same surface, the same way round, between corners in the same places, with the same curves
/// and courses over the same stretches, and with tolerances no smaller. All that validateExact
/// reads of such an edge or loop it read of the other's.
class Unchanged {
public:
    /// Of what was made of @p before, which must outlive this unchanged. Each must be
    /// combinatorially valid.
    explicit Unchanged(const std::vector<const Solid*>& before);

    /// Whether @p edge is an edge of one of them, between the same two loops' ends.
    bool isAsBefore(const Edge& edge) const;

    /// The face of one of them that has the loop of half-edges @p ring, as its outer loop where
    /// @p outer is set and else as another; null where none has.
    const Face* faceOf(const std::vector<const HalfEdge*>& ring, bool outer) const;

private:
    struct Entry {
        const HalfEdge* halfEdge = nullptr;
        std::size_t loop = 0;
    };
    struct Loop {
        const Face* face = nullptr;
        bool outer = false;
        std::size_t size = 0;
    };

    /// The one that @p h is as; null where none is.
    const Entry* of(const HalfEdge& h) const;

    std::vector<Loop> loops_;
    std::vector<Entry> entries_;  ///< by their curves and courses
};

}  // namespace hz::topo::detail
