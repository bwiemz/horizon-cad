#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/SolidSewer.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// How a feature names the faces and edges it builds.
enum class NamingScheme {
    /// By position: side faces `lateral_<i>` in profile order, edges
    /// `edge<N>` in storage order. Any change in how many there are renames
    /// the rest. Kept for documents saved before persistent naming, so their
    /// references resolve as they always did.
    Positional = 1,
    /// From what generated them: side faces after the sketch entity they come
    /// from, edges after the two faces they separate (see `nameEdgesByFaces`).
    /// An edit elsewhere in the sketch leaves a name alone.
    FromGeometry = 2,
    /// FromGeometry, and more that lasts (Phase 139): a primitive's names
    /// are its feature's (`primitive_3/top`, where every box's was `box/top`);
    /// a fillet or chamfer leaves the names of the edges it did not touch;
    /// Revolve, Loft and Sweep name faces after the profile element they
    /// come from; and the facets of one curved surface, and the chords of one
    /// curve, are named as parts of it (`<face>/facet:<k>`, `<edge>/chord:<k>`),
    /// so a reference to the surface or curve takes them all. Documents saved
    /// with FromGeometry keep FromGeometry's names.
    Stable = 3,
};

/// Whether @p naming names from geometry (FromGeometry or Stable), not by
/// position.
inline bool namesFromGeometry(NamingScheme naming) {
    return naming != NamingScheme::Positional;
}

/// Name every edge of @p solid after the two faces it separates, so the name
/// lasts as long as theirs do — whichever operation last built the edge. With
/// the face tags a and b in sorted order: `<src>/edge:<a'>|<b'>` when both
/// start with the same `<src>/` (a' and b' are the rest), else
/// `edge:<a>|<b>`. Edges between the same two faces are told apart by `#<k>`
/// in storage order. An edge missing a named face keeps its name.
void nameEdgesByFaces(topo::Solid& solid);

/// The logical face a face name belongs to: the name without its
/// `/facet:<k>` (a facet of a curved face is `<face>/facet:<k>`). A piece of
/// a facet a boolean split, `<face>/facet:<k>/piece:<n>`, is of the face as
/// well: a cylinder cut in two is one side. What else follows the facet is
/// kept: a pattern copy's facet, `<face>/facet:<k>/pattern:<n>`, belongs to
/// the copy's face, and a piece of it, `.../pattern:<n>/piece:<j>`, too.
///
/// Older names have it too: a loft's twisted level has always been cut into
/// triangles named `<side>/facet:<k>`, in every scheme. They are facets of
/// their side's ruled patch, which each carries as its ideal, and so of that
/// side: a reference to it finds a triangle with the same ideal.
std::string logicalFace(const std::string& faceTag);

/// The logical edge an edge name belongs to: the name without its
/// `/chord:<k>` (a chord of a curve is `<edge>/chord:<k>`), what follows it
/// kept, as `logicalFace` keeps it.
std::string logicalEdge(const std::string& edgeTag);

/// The name of an edge between the faces named @p faceA and @p faceB, in either order, after the
/// logical face of each: `<src>/edge:<a'>|<b'>` or `edge:<a>|<b>` (as `nameEdgesByFaces` has them),
/// or `<face>/seam` where they are one logical face. What tells several such apart is left to add.
std::string edgeNameBetween(const std::string& faceA, const std::string& faceB);

/// Name every edge of @p solid as the Stable scheme does: after the logical
/// faces it parts (as `nameEdgesByFaces` does after the faces). An edge
/// between two facets of one face is a seam of it, `<face>/seam:<n>`;
/// several edges between the same two logical faces are the chords of one
/// curve, `<edge>/chord:<n>`, so a reference to the curve takes them all.
void nameEdgesLogically(topo::Solid& solid);

/// Name the edges of @p faceted, the bridge copy (model::facetExact) of @p exact, whose edges are
/// named (nameEdgesLogically), as a feature built exactly names them (stage 3, Ruling 18). Each
/// chord lying on an exact edge keeps the name facetExact gave it, `<edge>/chord:<k>` (or the
/// edge's own, where it is one chord), so `logicalEdge` takes it to that edge, a seam's chords
/// included. Each other edge between two facets of one face, a line of its grid, is a seam of
/// it, `<face>/seam:<n>` in storage order, as nameEdgesLogically names one, its numbers skipping
/// every name an edge of @p exact has: no line is taken for an exact edge it does not lie on.
/// What else the bridge holds keeps its name.
void nameBridgeEdges(topo::Solid& faceted, const topo::Solid& exact);

/// A faceted construction of master's as it named what it made (stage 3, Ruling 21): its points,
/// its faces (each a loop of points) with master's names for them, and its edges in the order
/// master made them, each a pair of points, which is the order nameEdgesLogically numbered them
/// in. With no edges given, the order a sewer (SolidSewer) first meets them going round the
/// faces in order (each face's outer loop, then its holes), as it makes them.
struct MastersFacets {
    std::vector<math::Vec3> points;
    std::vector<std::vector<std::size_t>> faces;
    std::vector<std::string> faceNames;
    std::vector<std::pair<std::size_t, std::size_t>> edges;
    /// Each face's holes, each a loop of points, where it has any (a ring, as a whole turn's
    /// flat face of master's revolve was): holes[f] for faces[f], as far as holes reaches.
    std::vector<std::vector<std::vector<std::size_t>>> holes;
};

/// Name @p bridge, the bridge copy (model::facetExact) of @p exact, whose names nameBridgeEdges
/// gave, as @p masters named the same places (stage 3, Ruling 21): a saved name of master's
/// facets and edges binds where it bound. Each facet whose corners are a face of master's takes
/// its name; each edge between two of master's points takes the name master's edge between them
/// had, numbered as nameEdgesLogically numbered master's (a curve's chords `<edge>/chord:<k>` and
/// the lines inside a face `<face>/seam:<k>` in the order master made them). An exact edge inside
/// one face (a seam: a cylinder's line at u = 0, a sphere's meridian) is renamed in @p exact
/// too: after master's edge where its first chord lies (from its half-edge's origin). That chord
/// keeps master's name as it is, so a reference saved to it is to it alone, as on master (Ruling
/// 51), and the chords after it are `<that name>/chord:<k>`, k from 1, so that logicalEdge still
/// takes each to the seam and no line of a grid takes its name (Ruling 18). A consumer matching by
/// exact name first (FilletOp's and ChamferOp's findEdges) so finds the first chord alone. Master's
/// names of the other chords of such a seam are no name of the bridge's. What has no place in
/// master's construction (a facet cut in two where it was not flat, its diagonal) keeps its name,
/// renumbered past every name now taken. Nothing is renamed when @p masters has no points.
void nameAsMasters(topo::Solid& bridge, topo::Solid& exact, const MastersFacets& masters);

/// Name @p exact, and @p own, master's own faceted construction of the same body as master's
/// Stable pass named it (a converted feature whose master construction was one construction,
/// Ruling 44), as the bridge copy cut from @p exact named both (nameBridgeEdges, nameAsMasters),
/// with no copy cut (Ruling 45). Each exact seam (an edge between two facets of one face: a
/// cylinder's line at u = 0, a sphere's meridian) is named after master's edge where its first
/// chord lies, from its half-edge's origin; that chord keeps master's name as it is (Ruling 51),
/// and the chords after it are `<that name>/chord:<k>`, k from 1 (Ruling 18), as nameAsMasters
/// names them; an exact edge of one chord between two faces
/// takes that chord's name where master numbered several between the same faces. Any other edge
/// of @p own named as an exact seam, or as one of its chords, is a line inside a face: it is
/// numbered past every name taken, so none masquerades as the seam. @p own's storage order,
/// loops' starts and winding stay master's, so what an operation after it numbers by the order it
/// meets them is numbered as on master.
void nameAsMastersNamed(topo::Solid& own, topo::Solid& exact);

/// Gives the edges of @p exact, and the lines of @p facets named after them (nameAsMasters,
/// nameAsMastersNamed), the names @p named has: the same body built again, its edges in the same
/// order, named after a faceted copy of another fineness. Where master numbered a seam by how many
/// facets come before it (a sphere's, a hole's in a revolve), its number would change with the
/// fineness; this gives one body one naming. A line of @p facets that had a name so taken has the
/// one it left free. Nothing is renamed where the two are not the same body. Gives what @p facets
/// called each seam and line it renamed, with what they are called now.
std::map<std::string, std::string> nameSeamsAs(topo::Solid& facets, topo::Solid& exact,
                                               const topo::Solid& named);

/// Gives the facets of the faces @p faces names, and the chords of the edges @p edges does, the
/// names of what those are called now (exact::NewNames), each with its own number, and the lines
/// inside those faces with them.
void nameFacetsAnew(topo::Solid& facets, const std::map<std::string, std::string>& faces,
                    const std::map<std::string, std::string>& edges);

/// Name @p facets, the copy of @p exact, what an exact Boolean made, cut into facets
/// (model::facetExact, nameBridgeEdges), as the faceted copies @p own of the features it was made
/// from name the same places (stage 5): each facet with the corners of a facet of the same face
/// there, each chord and each line inside a face between the points of one there, takes its name.
/// So a feature's faces that no Boolean touched are numbered as before it, and so are the facets of
/// a face it cut that it left whole. The rest of a face or an edge that a copy numbers (a facet
/// beside a hole) are numbered on from the copy's last: a name saved for a facet that is gone is no
/// other facet's. A copy's facets (a pattern's, a mirror's) are named `<face>/facet:<k>/<copy>`, as
/// the facets of the original they were moved from are, not `<face>/<copy>/facet:<k>` as facetExact
/// names those it cuts from the copy's face `<face>/<copy>`: the two are one name here.
/// A chord still has the name of the edge of @p exact it lies on, and nothing else has: a face the
/// Boolean cut has the seam it was given then, which may be named as another line of the copy was.
/// Where a facet is itself a face of @p exact (an import's in flat faces), it and its edges have
/// their names already, and keep them.
void nameAsTheirFeatures(topo::Solid& facets, const topo::Solid& exact,
                         const std::vector<const topo::Solid*>& own);

/// Name the edges of @p own, master's own faceted construction of a sheet's flange with its faces
/// named after the sketch (Ruling 28), as the bridge copy cut from @p exact named them (Ruling 45):
/// each chord of an exact edge `<edge>/chord:<k>` from the edge's half-edge's origin (its name
/// where it is one chord), and the line between a face's facets k and k + 1 `<face>/seam:<k>`.
void nameChordsAsTheBridge(topo::Solid& own, const topo::Solid& exact);

/// Name @p solid's edges as @p naming does: logically (Stable), after their
/// faces (FromGeometry). Positional names are an operation's own; they are
/// left as they are.
void nameEdges(topo::Solid& solid, NamingScheme naming);

/// Name the facets of each curved face of @p solid as parts of it: faces
/// that share one ideal surface (`analyticSurface`) become
/// `<source>/<role>/facet:<k>`, where <role> is what their names share with
/// the digits and underscores at its end trimmed (a cylinder's `side3` is
/// `side/facet:3`). A face alone on its surface keeps its name.
void nameFacetsLogically(topo::Solid& solid);

/// Name the edges of @p result, which an operation built from @p input,
/// keeping what they were: an edge between two faces that were joined by
/// exactly one edge in @p input, and are by exactly one here, keeps that
/// edge's name; every other edge is named after its faces
/// (`nameEdgesByFaces`). A fillet so leaves the names of the edges it did not
/// touch, where it renamed every edge in storage order. Used by the Stable
/// scheme, so the rest are named logically (`nameEdgesLogically`).
void keepEdgeNames(topo::Solid& result, const topo::Solid& input);

/// Name the faces a fillet or chamfer added as the Stable scheme does: one
/// face for each curve it rounds, not one for each chord and band of it.
/// They are `<prefix><edge>:<n>`, @p prefix being `<feature>/fillet/` or
/// `<feature>/chamfer/`; they become `<prefix><curve>/facet:<k>`, <curve>
/// the logical edge of <edge>, or `<prefix><curve>` when it is one face.
/// Named after their chords, the rounded rim of a cylinder was 256 faces,
/// and the names of the edges between them held the chords' `/chord:`, which
/// `logicalEdge` then took for theirs. Run before `keepEdgeNames`.
void nameBlendFaces(topo::Solid& solid, const std::string& prefix);

/// Scope every face and edge name of @p solid to the feature @p featureID:
/// the source a name starts with (`box` in `box/top`) becomes @p featureID
/// (`primitive_3/top`), so two features of one kind no longer share names.
/// A name without a source is scoped whole (`primitive_3/<name>`).
void scopeToFeature(topo::Solid& solid, const std::string& featureID);

/// Give each piece of a face that an operation split its own name,
/// `<face>/piece:<k>` in storage order; a face in one piece keeps its name. A
/// reference to the whole face resolves to its pieces as descendants.
void nameFacePieces(topo::Solid& solid);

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
