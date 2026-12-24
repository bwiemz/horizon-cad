#pragma once

// The body that makes a blend: the sliver between the ball and the edge, cut from the part where
// the edge sticks out and joined to it where it is an inner one.

#include <memory>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Chain.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

struct Tool {
    std::unique_ptr<topo::Solid> body;
    bool convex = false;              ///< it is to be cut; else joined
    std::vector<std::string> blends;  ///< the names of its faces that are to be the part's
    std::string problem;              ///< why there is none; empty where there is
};

/// What the names of a tool's other faces end in: those that lie on the part's own, and those on
/// the surface of the face a blend ends at. None of the first is to be seen on the part.
inline constexpr const char* kOnPart = "/on:";
inline constexpr const char* kAtEnd = "/end:";

/// The tool of @p group on @p part, its blends `<feature>/fillet/<edge>`.
///
/// Its sides lie on the part's own faces, from the edge to the lines the ball touches along; the
/// blend is between those; and its ends lie on the faces it ends at (End). It is refused where a
/// side would not lie on its face all over, having an edge of that in it or running past one; the
/// problem then says what the radius can be at most, where that can be told.
Tool toolOf(const Operand& part, const Group& group, const std::string& feature,
            const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
