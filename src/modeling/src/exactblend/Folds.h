#pragma once

#include <vector>

#include "../exactboolean/Apart.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::model::exact {

/// Whether the faces @p a and @p b, one of them on a B-spline and the other on one too or flat,
/// meet nowhere but at @p edges, the one or two between them. Where an edge runs on along one of
/// the parameters of a B-spline, whatever is there is reached from it by going away from it along
/// the other: two faces can only meet again where so many steps into one, and back out of the
/// other, make some along the edge. They are looked at in parts where that cannot be told of the
/// whole. False may only mean that it was not found so.
bool meetOnlyAt(const std::vector<const topo::Edge*>& edges, const FaceDomain& a,
                const FaceDomain& b, double margin);

/// Whether the faces @p a and @p b, which are of one dome over a flat outline, meet nowhere but at
/// its tip and at @p edges, up to two of them, which are all that there are between them. False may
/// only mean that it was not found so, or that they are of no such dome.
bool meetOnlyAtTip(const std::vector<const topo::Edge*>& edges, const FaceDomain& a,
                   const FaceDomain& b, double margin);

/// Whether no two places of @p surface are one, but where it closes on itself. False may only mean
/// that it was not found so: of one that folds over, or comes back to itself, or nearly.
bool isClearOfItself(const geo::NurbsSurface& surface, double margin);

/// Whether @p strip, which is straight from side to side (u), nowhere turns back on itself as it
/// goes along (v): it may still come back over what is farther on. False may only mean that it was
/// not found so.
bool goesOnAlong(const geo::NurbsSurface& strip);

}  // namespace hz::model::exact
