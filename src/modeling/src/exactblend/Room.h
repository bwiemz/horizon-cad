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
/// those that are @p open, by its names, which are insideOf()'s for @p feature. Empty where nothing
/// is found.
///
/// It has to come out at each open face, or at one that goes on from that. Where a face of the part
/// has none in it, for want of room, it may be another inside than it should be, if a sound one. So
/// then no place of it may be nearer to a wall than the thickness, but where that ends by an open
/// face; and wherever three inner sides, or two and an open face, meet farther than that from every
/// wall, @p inside must be there too. What is flat is told so exactly; what is round, from places
/// all over it.
std::string roomLostBy(const Operand& part, const std::vector<const FaceDomain*>& faces,
                       const std::set<const topo::Face*>& open, double thickness,
                       const Operand& inside, const std::string& feature,
                       const math::ModelTolerance& tolerance);

/// What insideOf() calls the inner side of the face @p name, and the @p number th square end of a
/// wall by it.
std::string innerName(const std::string& feature, const std::string& name);
std::string endName(const std::string& feature, const std::string& name, int number);

}  // namespace hz::model::exact
