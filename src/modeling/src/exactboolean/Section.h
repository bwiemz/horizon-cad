#pragma once

// Where the faces of one solid cross those of the other: the new edges of a Boolean, cut at the
// shared vertices (stage 5, Task 3).

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "Imprint.h"
#include "Operand.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/ModelTolerance.h"

namespace hz::model::exact {

/// A stretch of the curve in which a face of the first solid crosses one of the second, inside
/// both. It runs along n_A x n_B, n = du x dv of each surface (not the face's sense); one in which
/// they touch, either way.
struct Section {
    std::shared_ptr<const geo::Curve3> curve;
    double t0 = 0.0,
           t1 = 0.0;  ///< t0 < t1; past the end of a periodic curve's range where it runs on
    int start = -1, end = -1;          ///< into Imprint::vertices; the same for one that closes
    std::size_t faceA = 0, faceB = 0;  ///< places in the operands' faces
    geo::Pcurve onA, onB;              ///< its course on each, in any period
    double tolerance = 0.0;            ///< the farthest it and its courses stand from either
    bool touch = false;                ///< the faces touch there and do not cross

    /// A face the same stretch is in besides those two, and its course there.
    struct AlsoOn {
        int solid = kFirst;
        std::size_t face = 0;
        geo::Pcurve course;
    };
    std::vector<AlsoOn> also;  ///< where a solid touches itself along it
};

/// Two faces whose surfaces lie on one another where they are, or near it.
struct SharedOverlap {
    std::size_t faceA = 0, faceB = 0;
    bool sameSense = true;  ///< whether the surfaces' normals are one way
};

/// Faces that touch: with their solids on the same side of them, or on opposite sides.
enum class Facing { SameWay, OppositeWays };

struct Sections {
    std::vector<Section> all;
    /// Whether any touch, without crossing, along a curve that runs inside both and could divide
    /// them, by Facing.
    std::array<bool, 2> touch{};
    std::vector<SharedOverlap> overlaps;
    std::string problem;  ///< why the faces' crossings could not be found; else empty
};

/// The sections of @p a and @p b, whose edges are imprinted in @p imprint. Nothing throws.
///
/// Each curve in which two faces cross is cut at every shared vertex on it that both faces have,
/// and a stretch between two of those is a section where it is inside both faces. A stretch within
/// the tolerance of an edge of either all the way is none: that edge divides the faces there
/// already, and what is between the two is thinner than the tolerance. Faces that touch, along a
/// curve or at a point, have no section there; with @p touches, those that touch along a curve and
/// face as it says have one, Section::touch.
///
/// New vertices are added to @p imprint, inside both faces, only where a section needs one: a
/// place where several of the curves meet, the place where one ends and the next begins with no
/// edge there (a spline surface's corner line), and one place on a curve that closes and meets no
/// vertex.
///
/// Where a solid touches itself along a line, the other's face crosses both its faces there: one
/// section, in all three (Section::also). Where the line is an edge of that solid too, as a seam
/// is, there is no section but that edge's piece, which lies on them all (EdgePiece::lyingOn).
///
/// An edge of the one solid that divides a face of the other and just touches the face of its own
/// that lies on that one, as a hole's does that comes to the side of its plate, is on both.
///
/// Where a section comes to an edge at a place that edge has no vertex at (one that touches the
/// other face, and met it a little way off), @p imprint is made again with that place given, and
/// with it the sections.
///
/// An imprint that has a problem gives that problem.
///
/// Refused, with the faces named: whatever the intersection library refuses, and a section that
/// would end inside both faces, or cross a border, at no vertex, which says that a meeting was
/// missed.
Sections sections(const Operand& a, const Operand& b, Imprint& imprint,
                  const math::ModelTolerance& tolerance,
                  std::optional<Facing> touches = std::nullopt);

}  // namespace hz::model::exact
