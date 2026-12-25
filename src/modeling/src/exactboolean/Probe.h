#pragma once

// Whether a point lies in a face, and whether it lies in a solid.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "Operand.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

enum class Where { Outside, Inside, On };

/// Where the point of @p face's surface at @p uv lies: On within @p tolerance (a distance in
/// space, or an edge's own tolerance where that is larger) of one of the face's edges, a seam
/// among them; else inside or outside its loops, by their winding number. @p uv may be in any
/// period.
Where pointInFace(const FaceDomain& face, const math::Vec2& uv, double tolerance);

/// Places in @p face, here and there: up to 25, none within the tolerance of an edge of it, and
/// none at all where the face is too narrow for its grid.
std::vector<math::Vec3> placesIn(const FaceDomain& face, const math::ModelTolerance& tolerance);

/// What pointInSolid found.
struct Probed {
    Where where = Where::Outside;
    const topo::Face* on = nullptr;  ///< the face the point is on, when On
    int lines = 0;                   ///< how many lines it took
    std::string problem;             ///< why it could not be told; where means nothing then
    /// Set, with a problem, where the solid is round the point but its faces face into it.
    bool facesIn = false;
};

/// Whether @p point is inside the solid of @p operand, on its skin (within the tolerance of a
/// face, or an edge's own of an edge), or outside.
///
/// A line is cast from the point through the solid along the first of probeDirections() that
/// passes no edge within the tolerance, touches no face and runs along none, and the faces it
/// leaves by are counted against those it enters by. A solid may hold several bodies, one inside
/// another's cavity or overlapping it. Where every direction fails, the problem says so.
Probed pointInSolid(const Operand& operand, const math::Vec3& point,
                    const math::ModelTolerance& tolerance);

/// Each shell of @p whole's solid alone, in the solid's order, as pointInSolid reads one: its
/// faces and the box round them, no edges.
std::vector<Operand> shellsOf(Operand whole);

/// Whether @p shell, one of shellsOf, is inside @p other, by the first place on it that says;
/// nothing where none does. Which way either faces does not matter.
std::optional<bool> isInside(const Operand& shell, const Operand& other,
                             const math::ModelTolerance& tolerance);

/// Whether the faces of @p shell, one of shellsOf, face out of what it encloses, by a line right
/// through it that goes in and out by turns; nothing where no such line is found. It takes no
/// notice of how thin the shell is, down to the tolerance.
std::optional<bool> facesOut(const Operand& shell, const math::ModelTolerance& tolerance);

/// The turns @p piece, one of a closed run of them, adds round @p p, by the ray from @p p along u:
/// +1 where it crosses the ray upward, -1 downward. @p on is set where @p p is on it.
int turnsAround(const UvPiece& piece, const math::Vec2& p, bool& on);

/// The unit directions a point's lines are tried along, in order.
const std::array<math::Vec3, 16>& probeDirections();

}  // namespace hz::model::exact
