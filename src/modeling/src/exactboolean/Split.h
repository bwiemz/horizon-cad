#pragma once

// The exact Boolean's fourth step (stage 5, Task 4): each face divided into regions along the
// sections and the other solid's edges on it. A region is kept or dropped as a whole.

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "Extents.h"
#include "Imprint.h"
#include "Operand.h"
#include "Section.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// One use of an edge piece or a section in a loop.
struct LoopSide {
    bool section = false;  ///< one of Sections::all, else of Imprint::pieces
    int place = -1;        ///< which of them
    bool forward = true;   ///< whether the loop runs it from its start to its end
    /// Its course in the face's (u, v): from its parameter @c from to @c to as the loop runs it,
    /// moved by @c shift, which is whole periods.
    std::shared_ptr<const geo::Curve2D> course;
    double from = 0.0, to = 0.0;
    math::Vec2 shift;
};

/// A closed loop of a region, with the region on its left as seen against du x dv, whichever way
/// the face itself faces.
struct RegionLoop {
    std::vector<LoopSide> sides;
    /// How often it winds round the surface along u and along v before it closes.
    int windingU = 0, windingV = 0;
};

/// A part of a face that no section and no edge of the other solid divides. (This namespace's
/// `Region` is a sketch's: ExactProfile.h.)
struct FaceRegion {
    const topo::Face* source = nullptr;
    /// The face as it was, with its own loops, its seams among them: nothing divides it. The loops
    /// of any other region leave its face's seams out.
    bool undivided = false;
    /// The outer loop and then its holes. A band has two that wind, opposite ways, before its
    /// holes; one that wind alone closes at a pole or an apex. A closed surface with nothing but
    /// holes, or nothing at all, has no outer loop.
    std::vector<RegionLoop> loops;
    math::Vec2 uv;       ///< a point well inside, in the face's window
    math::Vec3 inside;   ///< the same point in space
    double clear = 0.0;  ///< how far that is from the region's edges

    /// The loops again, as winding numbers are taken of (see holds()).
    std::vector<UvPiece> outline;
    /// The way across a band from the end of one of its loops to the start of the other, or to the
    /// pole it closes at, and the way back one winding away. No edge is there: they only close the
    /// outline.
    struct Joint {
        math::Vec2 from, to;
        math::Vec2 backFrom, backTo;
    };
    std::vector<Joint> joints;
    bool everywhere = false;  ///< the whole of a closed surface, but for its holes
    ParameterBox box;         ///< around them both
};

/// The regions of one face, in the order of the lower corners of the boxes round them in (u, v):
/// what is cut out of the inside of one leaves it where it was.
struct FaceSplit {
    std::vector<FaceRegion> regions;
    /// Those too thin to exist: no point of one is more than four tolerances from its edges. They
    /// have no point inside.
    std::vector<FaceRegion> thin;
};

/// Each face of one solid as regions.
struct Split {
    std::vector<FaceSplit> faces;  ///< by their places in the operand
    std::string problem;           ///< why the faces cannot be divided; empty when they are
};

/// Each face of @p solid, the @p which of the two (kFirst or kSecond) whose @p imprint and
/// @p sections these are, divided along the sections on it and the pieces of the other solid's
/// edges that run inside it. Nothing throws.
///
/// The edges on a face are followed by their order round each vertex, on the surface's tangent
/// plane there: turning at each to the next edge clockwise from the one it came by, a loop keeps
/// one region on its left. Two edges that leave a vertex close together are ordered by which lies
/// to the left where they first stand clear of one another, so that an edge that leaves along
/// another and curves away is on the side it curves to.
///
/// A loop that does not wind round its surface bounds a region where its area is positive, and is
/// a hole in the smallest region around it where it is negative. A loop that winds is one end of a
/// band; the other end is the nearest loop on its left that winds the other way, or a pole or an
/// apex. Loops that touch at a vertex are one loop there.
///
/// A seam is left out of a face that something divides, unless the other solid's faces or edges
/// run along it and it divides the face there; so is a piece of the other solid's edges with one
/// region on both its sides, which touches the face and divides nothing.
///
/// Refused, with the reason: a section with one region on both its sides, whose curve therefore
/// does not close (a crossing goes in on one side of it and out on the other; one in which the
/// faces only touch need not, and is left out); edges round a
/// vertex that cannot be ordered; and a loop that closes on neither side of its band.
Split split(const Operand& solid, int which, const Imprint& imprint, const Sections& sections,
            const math::ModelTolerance& tolerance);

/// Where something on a face comes among others there: by its first number, among those level in
/// that by its second, and so on. In millionths of the face, where they are of it.
using Place = std::array<double, 6>;

/// Where @p uv, a place on @p face in its window, comes among others there: by u and then by v.
/// One at a seam is where the window starts, not where it ends.
Place placeInOrder(const FaceDomain& face, const math::Vec2& uv);

/// The @p places in their order, each by its number among them. Those no farther from the next one
/// than a millionth of the face are level, so that no rounding puts one before another, wherever
/// on the face they are.
std::vector<std::size_t> inOrder(const std::vector<Place>& places);

/// Whether @p region, one of a face on @p surface, holds the point at @p uv, in any period. A
/// point on its edge may read either way.
bool holds(const FaceRegion& region, const geo::Surface& surface, const math::Vec2& uv);

}  // namespace hz::model::exact
