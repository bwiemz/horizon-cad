#pragma once

// The exact Boolean's fifth step (stage 5, Task 5): which side of the other solid each region of
// a face lies on.

#include <cstddef>
#include <string>
#include <vector>

#include "Imprint.h"
#include "Operand.h"
#include "Probe.h"
#include "Section.h"
#include "Split.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A region of either solid, and where it lies in the other.
struct RegionAt {
    int solid = kFirst;
    std::size_t face = 0;  ///< its face's place in its operand's faces
    const FaceRegion* region = nullptr;
    Where where = Where::Outside;
    /// Where it lies On the other solid: that one's region in the same place, into
    /// Classified::regions, and whether the two solids are on the same side of it.
    int same = -1;
    bool sameWay = false;
    bool thin = false;  ///< one of FaceSplit::thin
};

/// A side of a region along an edge the two solids' faces share.
struct EdgeUse {
    int region = -1;  ///< into Classified::regions
    std::size_t loop = 0, side = 0;
};

/// Every region of both solids, and what each edge has round it.
struct Classified {
    /// The first solid's and then the second's, by their faces, in the order Split has them. The
    /// thin ones are left out, but for those that lie on the other solid: they may be a part of
    /// something wider.
    std::vector<RegionAt> regions;
    /// The regions along each of Imprint::pieces, and along each of Sections::all.
    std::vector<std::vector<EdgeUse>> alongPieces, alongSections;
    std::string problem;  ///< why it could not be told; empty when it could
};

/// Where each region of @p one, the faces of @p a divided, lies in @p b, and each of @p two in
/// @p a. The result points into @p one and @p two. Nothing throws.
///
/// Two regions, one of each solid, on faces that lie on one another are one place where the same
/// edges bound them, the same way round: both are On.
///
/// Others that meet along an edge the other solid does not touch lie on the same side of it. Each
/// such group is asked for once, by a line from the point inside it that is farthest from its
/// edges (pointInSolid). Where regions of both solids meet along an edge, the order in which they
/// stand round it says the same thing again, and the two must agree.
///
/// Refused, with the faces named: a region that lies on the other solid's skin with nothing there
/// that is the same, one whose side cannot be told, one the two ways disagree about, and two faces
/// that cross at either edge of a part of both that is too thin to exist.
Classified classify(const Operand& a, const Operand& b, const Imprint& imprint,
                    const Sections& sections, const Split& one, const Split& two,
                    const math::ModelTolerance& tolerance);

/// A face where it leaves an edge.
struct Sheet {
    math::Vec3 way;  ///< into the face, square to the edge
    math::Vec3 out;  ///< out of the solid
};

/// @p surface, whose normal du x dv points into the solid where @p reversed, at the point @p p of
/// an edge: the part of it on the left of @p along, a unit vector, as seen against du x dv.
Sheet sheetAt(const geo::Surface& surface, bool reversed, const math::Vec3& p,
              const math::Vec3& along);

/// The angle from @p from to @p to round @p axis, a unit vector they are both square to, from 0 up
/// to a whole turn.
double turnFrom(const math::Vec3& from, const math::Vec3& to, const math::Vec3& axis);

}  // namespace hz::model::exact
