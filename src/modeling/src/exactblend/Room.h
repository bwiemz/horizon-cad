#pragma once

// Whether what a part is hollowed by is all there is room for, and no more.

#include <set>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// What is wrong with @p inside, the inside of @p faces of @p part at @p thickness from each but
/// those that are @p open, by the faces that have none there: those in @p faces whose name after
/// `<feature>/inner:` is no face's of it. Empty where nothing is found.
///
/// A face goes where there is no room left inside it. So from places all over such a one, a wall's
/// thickness in, or next to it where it is open, there must be another wall nearer than that, or
/// @p inside must be there too; and none of its faces may be nearer to a wall than the thickness.
std::string roomLostBy(const Operand& part, const std::vector<const FaceDomain*>& faces,
                       const std::set<const topo::Face*>& open, double thickness,
                       const Operand& inside, const std::string& feature,
                       const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
