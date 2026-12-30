#pragma once

#include <optional>
#include <string>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

// What there is to pick on a part, and what each of it is: its faces and its edges, each listed
// once by the name a feature or a mate keeps it by. A round face is one face, with the radius and
// the axis it has. The flat faces that an import has for a round face (exact::flatForm) are one
// face, and so are the chords of a curve one edge.

/// A face to pick.
struct FacePick {
    std::string name;  ///< its logical name (logicalFace)
    std::vector<const topo::Face*>
        faces;  ///< the faces that go by it: one, or the flat ones a round one is made of
    /// What it is where it is flat, facing out of the part, or round (MateGeometry::frameForFace).
    /// Nullopt of a curved one that has neither.
    std::optional<MateFrame> frame;
    /// The middle: of a flat face, of its outline; of a curved one, of the box around it.
    math::Vec3 middle;

    /// The frame of the plane that it is in, null where it is in none.
    [[nodiscard]] const MateFrame* plane() const {
        return frame.has_value() && frame->kind == MateFrameKind::Planar ? &*frame : nullptr;
    }
    [[nodiscard]] bool isFlat() const { return plane() != nullptr; }
    /// Whether it is the face itself, and not the flat faces made for a round one.
    [[nodiscard]] bool isExact() const;
};

/// An edge to pick.
struct EdgePick {
    std::string name;                      ///< its logical name (logicalEdge)
    std::vector<const topo::Edge*> edges;  ///< the edges that go by it: one, or a curve's chords,
                                           ///< or several that are between the same two faces
    /// The line or the circle that all of it is on (MateGeometry::frameForEdges).
    std::optional<MateFrame> frame;
    math::Vec3 from;          ///< where its first piece starts
    math::Vec3 to;            ///< where its last piece ends
    math::Vec3 middle;        ///< half-way along its middle piece
    bool isStraight = false;  ///< whether each of its edges is straight

    /// Whether it is the edge itself, and not the chords made for a curve.
    [[nodiscard]] bool isExact() const;
};

/// The faces of @p solid, in its order. One with no name, or no outline, is left out.
std::vector<FacePick> facePicks(const topo::Solid& solid);

/// The edges of @p solid, in its order. One with no name is left out, and so are the seams between
/// the flat faces made for a round one, which are no edge of the part.
std::vector<EdgePick> edgePicks(const topo::Solid& solid);

/// A face or an edge that a mate can take: a flat or a round face by its logical name, a straight
/// or a round edge by its whole one (wholeEdgeName), and the frame that the mate has of it.
struct MatePick {
    bool isEdge = false;
    std::string name;
    MateFrame frame;
};

/// Those of @p solid: its faces, then its edges, each in its order; only its faces where
/// @p withEdges is false.
std::vector<MatePick> matePicks(const topo::Solid& solid, bool withEdges = true);

/// The area of @p face, of its own surface within its own edges, to a billionth. Nullopt where it
/// cannot be measured.
std::optional<double> areaOf(const topo::Face& face);

/// The length of @p edge, along its curve.
double lengthOf(const topo::Edge& edge);

/// The point half-way along @p edge, by the parameter of its curve.
math::Vec3 middleOf(const topo::Edge& edge);

/// How far @p point is from @p edge, from its nearest point.
double distanceTo(const topo::Edge& edge, const math::Vec3& point);

/// The way @p face faces, out of its solid, where it comes nearest to @p point: a unit vector.
/// Zero where it has none there, as at an apex.
math::Vec3 facingAt(const topo::Face& face, const math::Vec3& point);

}  // namespace hz::model
