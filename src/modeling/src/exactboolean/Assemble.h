#pragma once

// The exact Boolean's last step (stage 5, Task 5): the regions the operation keeps, joined along
// their edges into bodies.

#include <memory>
#include <string>
#include <vector>

#include "Classify.h"
#include "Imprint.h"
#include "Operand.h"
#include "Section.h"
#include "Split.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// What assemble() gives.
struct Assembled {
    /// Each one connected body and its cavities, in the order of their faces. None where the
    /// operation leaves nothing.
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    std::vector<BooleanResult::Origin> origins;  ///< of each of bodies
    std::string problem;  ///< why the bodies cannot be made; empty when they are
};

/// The bodies the operation @p type leaves of @p a and @p b, whose faces are divided as @p one and
/// @p two and lie where @p classified has them. Nothing throws.
///
/// - **Faces.** Each region the operation keeps is a face with its source's name, surface and
///   sense; one of the second solid's that is kept inside the first in a cut is turned over. Of
///   two in one place, one is kept where the solids are on the same side of them (none in a cut),
///   and none where they are on either side (the first solid's in a cut).
/// - **Flush faces.** An edge with parts of one surface on both its sides, the same way round,
///   goes, and they are one face, by the name of the first solid's. It takes the names of the
///   others too (topo::Face::alsoNamed).
/// - **Loops** that touch themselves or one another at a point are apart there, each with a vertex
///   of its own.
/// - **Names of faces.** A face in several parts has them named `<face>/piece:<k>`, in
///   placeInOrder's order; a number that a piece from an earlier Boolean has is passed over. One
///   put together from the last pieces of a face has that face's name.
/// - **Edges.** Where more than two of the faces kept meet at an edge, each is joined to the next
///   round it through its own material. A vertex between two stretches of one curve, or of two fits
///   of one, with nothing else at it goes. Faces that share a vertex and no edge there each have
///   their own.
/// - **Seams.** A face that winds round its surface, or has nothing round it, is given a seam
///   (model::insertSeams).
/// - **Names of edges.** What is left of an edge between the two faces it was between keeps its
///   name, unless both go by the first solid's names and it is the second's; any other is named
///   after its two faces (edgeNameBetween). Several of one name are
///   `<edge>/piece:<k>`, numbered as faces are: in order along the edge they were, or, new ones, by
///   placeInOrder on the face whose name comes first.
/// - **Bodies.** Each connected set of faces is a shell. One whose faces face into it is a cavity
///   of the smallest body around it.
///
/// Refused, with the faces named: a part too thin to exist whose neighbours are left with an edge
/// of one face; faces at one edge that cannot be told apart or do not close; a face that can be
/// given no seam; and a body that is not valid all over (topo::validateExact), its tolerances
/// having grown to cover what stands off by no more than the solids' own do.
Assembled assemble(const Operand& a, const Operand& b, const Imprint& imprint,
                   const Sections& sections, const Split& one, const Split& two,
                   const Classified& classified, BooleanType type,
                   const math::ModelTolerance& tolerance);

/// Puts the loop that goes round @p face first, by its loops' courses on its surface: one that
/// winds round that, or has the face on its inner side. There is none first where each is a hole.
void orderLoops(topo::Face& face, const math::ModelTolerance& tolerance);

/// Adds a copy of every live shell of @p from to @p to, and what it is made of, in @p from's
/// order.
void append(topo::Solid& to, const topo::Solid& from);

}  // namespace hz::model::exact
