#pragma once

// Booleans of solids with exact geometry (exact kernel, stage 5): on their true faces, with no
// facets.

#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// Two bodies made one, the second cut from the first, or what both are in.
enum class BooleanType { Union, Subtract, Intersect };

}  // namespace hz::model

namespace hz::model::exact {

/// The box around @p face, the bulge of its surface included, which its vertices' box leaves out
/// (a cylinder's side has two vertices). It holds every point of the face, grown by its edges'
/// tolerances where those are above the model's resolution. It tells what may meet what, and may be
/// a good deal larger than the face: a surface is boxed over all of the face's range in (u, v), and
/// a B-spline one by its control points (ExactBounds.h has the size itself). A face with no exact
/// surface is boxed by its vertices. Not valid for a face with no loop or a coordinate that is not
/// finite.
math::BoundingBox boundsOf(const topo::Face& face);

/// The box around @p solid: its live faces' together. Not valid when one of them has none.
math::BoundingBox boundsOf(const topo::Solid& solid);

/// How far @p solid reaches along the unit vector @p direction: the least and the most of p . d
/// over its points p, by boundsOf of it turned that way. Nothing where that has no box.
std::optional<std::pair<double, double>> reachAlong(const topo::Solid& solid,
                                                    const math::Vec3& direction);

enum class BooleanOutcome {
    Made,      ///< there are bodies
    Empty,     ///< the operation leaves nothing, and @c reason says so
    Refused,   ///< it could not be done, and @c reason says why, and between which faces
    Cancelled  ///< BooleanCancellation asked it to stop
};

/// What combine() gives.
struct BooleanResult {
    BooleanOutcome outcome = BooleanOutcome::Refused;
    /// Each one connected body with its cavities. Bodies that touch along an edge or at a point
    /// are two, and share nothing. One of the operands' that already touches itself along a line
    /// stays one, though what is cut from it leaves nothing else to hold it together.
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    /// What a body is made of.
    struct Origin {
        /// The shells of @p a, and of @p b, whose faces it has: by their places in the solid, each
        /// once, in order.
        std::vector<std::size_t> a, b;
    };
    std::vector<Origin> origins;  ///< of each of bodies
    std::string reason;
};

/// @p a and @p b joined, @p b cut from @p a, or what they have in common, on their true faces:
/// nothing is faceted, and nothing is done another way where it cannot be done so. Either may hold
/// several bodies that do not meet one another. Never throws.
///
/// The faces of the result lie on the operands' own surfaces, with their names; the edges where
/// the two cross are new, on the curves the surfaces cross in. Faces of the two that lie on one
/// another are one place, kept once or not at all, and faces that come out flush, on one surface
/// side by side, are one face. Within the model's tolerance (math::ModelTolerance) is flush; where
/// two are no more than a few tolerances from it the operation may be refused, a part of the
/// result being thinner than can be told. Each edge is used once each way,
/// each body is valid all over (topo::validateExact) and encloses a volume, or the operation is
/// refused.
///
/// The names. A face keeps its name while it is in one piece, whatever is cut out of it; one in
/// several is `<face>/piece:<k>`, numbered by where they lie on it, u first, so that an edit
/// elsewhere does not renumber them. So with an edge, along it. A new edge is
/// `edge:<face>|<face>`, and `/piece:<k>` where the two faces meet in several. An operand's edge
/// with no name is named so too. A face that took in one flush with it has @p a's name, and is
/// found by the other's too (findFace, findEdges).
BooleanResult combine(const topo::Solid& a, const topo::Solid& b, BooleanType type);

/// One solid that holds a copy of each of @p solids, in their order; what is not there is passed
/// over. Null for none.
std::unique_ptr<topo::Solid> gather(const std::vector<std::unique_ptr<topo::Solid>>& solids);
std::unique_ptr<topo::Solid> gather(const std::vector<const topo::Solid*>& solids);

/// What the faces and edges of a body that were given other names are called now, by what they
/// were.
struct NewNames {
    std::map<std::string, std::string> faces;
    std::map<std::string, std::string> edges;
};

/// Names the faces and edges of @p bodies apart, which combine() did for each on its own: one that
/// goes by the name of another body's, or by the whole name of its pieces, becomes the next
/// `/piece:<k>` of it, in the order of the bodies. (A tool that cuts two bodies leaves a face of
/// its own in each.) What it renamed, for each of the bodies.
std::vector<NewNames> nameApart(const std::vector<topo::Solid*>& bodies);

}  // namespace hz::model::exact
