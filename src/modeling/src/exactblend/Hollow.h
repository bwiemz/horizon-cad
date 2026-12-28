#pragma once

// What a shell takes out of a part: its inside.

#include <set>
#include <string>

#include "../exactboolean/Operand.h"
#include "Reface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// The inside of the one body @p faces of a part are of, at @p thickness from each of them but from
/// those that are @p open, which it comes out at: on their own surfaces, so that what is between
/// it and the part's border there is what is left of them.
///
/// Its faces are `<feature>/inner:<face>`. Where an open face goes over smoothly into one that is
/// not, the inside of that ends square to the open one, and there is one more face,
/// `<feature>/end:<face>`, from there out to their edge, or `<feature>/end:<k>:<face>` for the
/// second and on by one face: none is a part of another. One that has no inside, for a rounding it
/// is as thick as, only does so where it @p isSquare too; else what is beyond it comes up there.
Refaced insideOf(const std::vector<const FaceDomain*>& faces, double thickness,
                 const std::set<const topo::Face*>& open, bool isSquare, const std::string& feature,
                 const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
