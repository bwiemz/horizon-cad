#pragma once

#include "Apart.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::model::exact {

/// Whether @p a and @p b, faces on B-splines with the edge @p edge between them, meet nowhere else,
/// as far as their surfaces go over their boxes. Where the edge runs along a side of both, whatever
/// is on one or the other is reached from it by going away from it into that one: they can only
/// meet again where so many steps into one, and back out of the other, make some along the edge.
/// They are looked at in parts where that cannot be told of the whole. False may only mean that it
/// was not found so.
bool meetOnlyAt(const topo::Edge& edge, const FaceDomain& a, const FaceDomain& b, double margin);

/// Whether no two places of @p surface are one, but where it closes on itself. False may only mean
/// that it was not found so: of one that folds over, or comes back to itself, or nearly.
bool isClearOfItself(const geo::NurbsSurface& surface, double margin);

}  // namespace hz::model::exact
