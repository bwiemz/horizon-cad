#pragma once

#include <string>
#include <vector>

#include "horizon/topology/Solid.h"

namespace hz::model {

/// How the faces and edges of a feature were named when its file was saved. Every feature names
/// them as Stable now; the two older ways are read, and what a file says of a name of theirs is
/// put in today's (fileio's Migration).
enum class NamingScheme {
    /// By position: side faces `lateral_<i>` in profile order, edges `edge<N>` in storage order.
    /// Any change in how many there are renamed the rest.
    Positional = 1,
    /// From what made them: side faces after the sketch entity they come from, edges after the two
    /// faces they part.
    FromGeometry = 2,
    /// FromGeometry, and more that lasts (Phase 139): a primitive's names are its feature's
    /// (`primitive_3/top`, where every box's was `box/top`), a fillet or chamfer leaves the names
    /// of the edges it did not touch, and Revolve, Loft and Sweep name faces after the profile
    /// element they come from.
    Stable = 3,
};

/// The logical face a face name belongs to: the name without its
/// `/facet:<k>` (a facet of a curved face is `<face>/facet:<k>`). A piece of
/// a facet a boolean split, `<face>/facet:<k>/piece:<n>`, is of the face as
/// well: a cylinder cut in two is one side. What else follows the facet is
/// kept: a pattern copy's facet, `<face>/facet:<k>/pattern:<n>`, belongs to
/// the copy's face, and a piece of it, `.../pattern:<n>/piece:<j>`, too.
///
/// Parts have no facets now, but an import made of flat faces has, and so have the names in older
/// files.
std::string logicalFace(const std::string& faceTag);

/// The logical edge an edge name belongs to: the name without its
/// `/chord:<k>` (a chord of a curve is `<edge>/chord:<k>`), what follows it
/// kept, as `logicalFace` keeps it.
std::string logicalEdge(const std::string& edgeTag);

/// The name of an edge between the faces named @p faceA and @p faceB, in either order, after the
/// logical face of each: `<src>/edge:<a'>|<b'>` or `edge:<a>|<b>`, or
/// `<face>/seam` where they are one logical face. What tells several such apart is left to add.
std::string edgeNameBetween(const std::string& faceA, const std::string& faceB);

/// Name every edge of @p solid, as a feature that makes one does: after the two logical faces it
/// parts (edgeNameBetween). An edge with one face on both sides is a seam of it, `<face>/seam:<n>`;
/// several between the same two are `<edge>/chord:<n>`, so a reference to `<edge>` takes them all.
void nameEdgesLogically(topo::Solid& solid);

/// Name every edge of @p solid as a draft does: after the two faces it parts, as they are named,
/// several between the same two told apart by `#<k>`, from the second on, in storage order. An edge
/// missing a named face keeps its name.
void nameEdgesByFaces(topo::Solid& solid);

/// Scope every face and edge name of @p solid to the feature @p featureID:
/// the source a name starts with (`box` in `box/top`) becomes @p featureID
/// (`primitive_3/top`), so two features of one kind no longer share names.
/// A name without a source is scoped whole (`primitive_3/<name>`).
void scopeToFeature(topo::Solid& solid, const std::string& featureID);

/// The name of the face, or the edge, that the one named @p tag is a piece of: @p tag without the
/// `/piece:<k>` at its end, or nothing where it has none.
std::string wholeOf(const std::string& tag);

/// Whether @p edge is between two faces of which one took in a face flush with it, and @p name is
/// that of the edge that was between the one taken in and the other: the names of both faces, and
/// of the faces they are pieces of, whichever of each make @p name (edgeNameBetween). In an
/// assembly's solid, whose names are its parts' after `c<id>/`, too.
bool isFlushEdge(const topo::Edge& edge, const std::string& name);

/// The faces of @p solid that a reference to @p name is for, on an exact solid or one in facets:
/// the one with that name; else the facets of the curved face with it (logicalFace); else those
/// that took in the one of that name, being flush with it (topo::Face::alsoNamed), or some of its
/// pieces, with the pieces that are left; else what is left of it, the faces whose names go on from
/// it (its pieces, a pattern's copies of it); else, for a piece (`<face>/piece:<k>`) of a face that
/// is in one piece now, that face. A piece that is gone from a face still in several is none of the
/// others. In the solid's order; none where there is none.
std::vector<const topo::Face*> findFaces(const topo::Solid& solid, const std::string& name);
/// The same of a part in several bodies, as of one solid: where one of them has the face itself,
/// what another has of a copy of it is not what @p name is for.
std::vector<const topo::Face*> findFaces(const std::vector<const topo::Solid*>& bodies,
                                         const std::string& name);
/// The first of findFaces(); null where there is none.
const topo::Face* findFace(const topo::Solid& solid, const std::string& name);

/// The edges of @p solid that a reference to @p name is for, as findFaces() finds faces: the one
/// with that name; else the chords of the curve with it (logicalEdge); else those between two faces
/// that each have, or took in the one of, the names it is made of (edgeNameBetween), with the
/// pieces that are left; else what is left of it; else, for a piece of an edge that is in one piece
/// now, that edge.
std::vector<const topo::Edge*> findEdges(const topo::Solid& solid, const std::string& name);
/// The same of a part in several bodies, as findFaces() has it.
std::vector<const topo::Edge*> findEdges(const std::vector<const topo::Solid*>& bodies,
                                         const std::string& name);

}  // namespace hz::model
