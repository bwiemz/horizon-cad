#pragma once

// Whether there is a plane between two things, each told by points whose hull it lies in, as a
// B-spline does in that of its control points: then they do not cross, and nothing need be followed
// to say so.

#include <vector>

#include "../exactboolean/Operand.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// Points whose hull holds @p edge; none where it has no such form.
std::vector<math::Vec3> hullOf(const EdgeDomain& edge);

/// Points whose hull holds @p face: of a flat one, or one made of straight lines, those of its
/// edges, of another those of its surface over its box; none where it has no such form.
std::vector<math::Vec3> hullOf(const FaceDomain& face, const Operand& body);

/// Whether some way has every one of @p ways, unit vectors, going along it.
bool goTogether(const std::vector<math::Vec3>& ways);

/// Whether some plane has every point of @p a more than @p margin on one side of it and every point
/// of @p b on the other, but for what they share: up to two places, @p shared, which it goes
/// through, and what of either is between these. False may only mean that none was found.
bool isPlaneBetween(const std::vector<math::Vec3>& a, const std::vector<math::Vec3>& b,
                    const std::vector<math::Vec3>& shared, double margin);

/// The same of an edge and a face, or of two faces, that bend round one another so that no one
/// plane is between them: each cut in halves both ways, and those again, until there is one between
/// every two parts. Not of a flat face, whose hull is that of its edges.
bool areInPartsApart(const EdgeDomain& edge, const FaceDomain& face,
                     const std::vector<math::Vec3>& shared, double margin);
bool areInPartsApart(const FaceDomain& a, const FaceDomain& b,
                     const std::vector<math::Vec3>& shared, double margin);

}  // namespace hz::model::exact
