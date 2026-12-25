#pragma once

// Where one solid's corners and edges meet the other solid: each such place made one shared
// vertex, and every edge cut there (stage 5, Task 2).

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "Operand.h"
#include "Places.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// The two solids of a Boolean, by number.
inline constexpr int kFirst = 0;
inline constexpr int kSecond = 1;

/// A face that an edge piece runs along, inside it: of the other solid, or of its own where that
/// touches itself along the edge, and the other crosses both there or lies on that face (sections()
/// finds those).
struct LyingOn {
    int solid = kFirst;    ///< whose face it is
    std::size_t face = 0;  ///< its place in that operand's faces
    geo::Pcurve course;    ///< the piece's course on it, in its window
};

/// A stretch of an edge between two shared vertices, or one that edges of both solids share.
struct EdgePiece {
    std::shared_ptr<const geo::Curve3> curve;
    double t0 = 0.0, t1 = 0.0;  ///< t0 < t1
    int start = -1, end = -1;   ///< into Imprint::vertices; the same for a closed piece
    double tolerance = 0.0;     ///< the farthest its edges stand from its curve, or their own
    /// The edges of each solid it is a stretch of, by their places in that operand's edges. Two
    /// of one solid only where that solid touches itself along them.
    std::array<std::vector<int>, 2> of;
    std::vector<LyingOn> lyingOn;
};

/// A shared vertex on an edge, and where along the edge's curve.
struct EdgeMark {
    double t = 0.0;
    int vertex = -1;
};

/// Both solids' corners and edges, cut where they meet the other.
struct Imprint {
    /// First every corner of the first solid, then of the second (corners in one place once),
    /// then the places given, then the new ones in the order they were found.
    std::vector<SharedVertex> vertices;
    std::vector<EdgePiece> pieces;
    /// Each operand's corners as shared vertices, by their places in its vertices.
    std::array<std::vector<int>, 2> vertexOf;
    /// Each operand's edges as pieces, in order along the edge's curve.
    std::array<std::vector<std::vector<int>>, 2> piecesOf;
    /// Where each operand's edges are cut, in order along the edge's curve, both its ends among
    /// them: its pieces run from each to the next.
    std::array<std::vector<std::vector<EdgeMark>>, 2> marksOf;
    /// Each operand's faces' shared vertices: on their edges, and inside them.
    std::array<std::vector<std::vector<int>>, 2> onEdgesOf, insideOf;
    std::string problem;  ///< why the solids cannot be imprinted on one another; else empty
};

/// @p a and @p b imprinted on one another at @p tolerance, both prepared at it. Nothing throws.
///
/// Corners come first: those in one place are one vertex. Then each corner on an edge of the other
/// solid, each place where two edges meet, each corner inside a face, and each place where an edge
/// passes through a face or touches it. Each looks for the place among those already found before
/// making one, so a place several pairs find is one vertex. That is how a face's corner on another
/// face is found, which the intersection library leaves out.
///
/// Two places are one where they are within reachOf() of each other, or where the edge that leads
/// from one to the other stays that near what it meets: an edge that crosses a face at a slant
/// too slight to tell where. Edges that run together share their pieces, from one solid and the
/// other; a piece that runs along the inside of a face says so.
///
/// @p also names places the two are known to meet at that their edges do not say: where the curve
/// in which two faces cross comes to an edge which, touching the other face or all but following
/// the curve, met it a little way off. Each is a vertex on whatever is there, and where an edge met
/// a face beside one that is the same meeting.
///
/// Refused, with the reason: an edge whose two corners are in one place though it leads away and
/// back, or is shorter than the tolerance; an edge that runs within the tolerance of a face and
/// of its border, but not of the border's own edge; a place whose tolerance would grow past what a
/// solid's may (topo::ToleranceGrowth); and whatever the intersection library refuses.
Imprint imprint(const Operand& a, const Operand& b, const math::ModelTolerance& tolerance,
                const std::vector<math::Vec3>& also = {});

}  // namespace hz::model::exact
