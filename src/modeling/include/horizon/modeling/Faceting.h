#pragma once

#include <memory>
#include <string>
#include <vector>

#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/FacetResolution.h"

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::model {

/// A solid with faces on curved surfaces, made the kernel's way (Phase 141).
struct FacetedSolid {
    std::unique_ptr<topo::Solid> solid;  ///< null when it could not be made
    /// The curved faces not bounded by a rectangle of their surface's (u, v):
    /// each is one facet, its outline, and only its ideal is the surface.
    std::vector<std::string> outlined;
    std::string error;  ///< why there is no solid
    /// facetExact's: the exact solid was a polyhedron, its own topology copied, each edge one
    /// chord named as its exact edge: nameBridgeEdges has nothing to name.
    bool copied = false;
};

/// @p exact, whose faces lie on curved surfaces and whose edges run along
/// curves (as a STEP file describes a part: a cylinder is a face bounded by
/// two circles and a seam), made as the kernel makes its own curved parts:
/// planar facets that record the surface they approximate
/// (topo::Face::analyticSurface), bounded by chords that record their curve
/// (topo::Edge::analyticCurve). Booleans, mass properties and the display
/// read loops of points, which a face bounded by one circle does not have.
///
/// - Each edge is cut into chords of equal length, as many as keep each
///   within @p maxAngle of turning.
/// - A flat face keeps its holes, now polygons.
/// - A curved face bounded by a rectangle of its surface's (u, v), a seam
///   and a pole or an apex allowed, is a grid of facets, `<face>/facet:<k>`:
///   the whole of a cylinder, a cone, a sphere or a torus, and a fillet.
/// - A curved face with any other outline, or with holes, is cut into
///   facets within its trim (Phase 152): its region in (u, v) triangulated,
///   its outline points the edges' own, points added inside as close as
///   the surface turns by @p maxAngle.
/// - One that cannot be (a pole on a trimmed outline, a hole across a seam)
///   is one facet, its outline, and is listed.
///
/// A face with no NURBS carrier is faceted as flat, its outline: where it is
/// not (its exact surface is curved, or with no surface its outline leaves
/// any plane) there is no solid, and the error names it: `face <tag> has no
/// surface to facet`, or for an exact surface `face <tag> has no NURBS
/// carrier to facet on` (facetExact facets it).
///
/// An edge lies on the surfaces of its faces to within what other systems leave (about 5e-5 of a
/// surface's size), or to within @p offOfSize of the size of @p exact where that is more: a round
/// face with one further off is its outline.
///
/// It stops between faces, with the error "cancelled", once what the thread runs for has been
/// (model::BooleanCancellation).
FacetedSolid facetCurved(const topo::Solid& exact, double maxAngle = math::kTwoPi / 32.0,
                         double offOfSize = 0.0);

/// The bridge (stage 3): @p exact, whose faces carry exact geometry
/// (topo::Face::exactSurface, pcurves, topo::Edge::exactCurve) and no NURBS
/// carrier, as planar facets at a feature's own @p resolution, so that a
/// part built exactly has the faces, edges and vertices master's faceted
/// construction gave it. Every face is cut from its exact fields, but a face
/// with a NURBS carrier (topo::Face::surface), which only an import has.
///
/// - A face with a NURBS carrier is an import's (Ruling 17), and is cut as
///   facetCurved cuts it, at 2π/segmentsPerTurn of turning, its edges with
///   it; at no chord tolerance, as facetCurved's facets, corner for corner.
///   With one, each of its edges is cut so that no chord sags more than it,
///   and a face cut within its trim is stepped each way of its (u, v) by
///   that way's own greatest normal curvature over it, so that a chord that
///   way sags no more than it either (Ruling 30): a cylinder's side round it
///   as finely as the tolerance asks, along it not at all. A face of an import
///   bounded by a rectangle of its (u, v) is a grid whose lines run between
///   its edges' points. A curved face of an import that
///   cannot be cut is its outline, and is listed (`outlined`), as
///   facetCurved's is. An exact part of imports and constructed bodies (a
///   drawing's copy of it) is so cut each its own way.
///
/// - Each edge is cut into chords along its exact curve: a circle or an arc
///   into `stepsFor(radius, sweep)` at equal angles, a line into one, an
///   ellipse or a NURBS curve at equal steps of its parameter into as many
///   as keep each within 2π/segmentsPerTurn of turning and, with a chord
///   tolerance, sagging no more than it. A curve in a loop of two corners or
///   fewer is two chords or more, and a closed one three or more. An edge
///   with no exact curve is one chord, straight.
/// - A plane is one face, with its holes; so is a face with no exact surface
///   whose carrier is flat, or with neither whose outline lies in a plane.
///   Its loops run as the face's do: round its outward normal.
/// - A curved face its outer loop bounds as a rectangle of its (u, v) (a side of it may be a pole
///   or an apex), without holes, is a grid uniform in it. Its columns are the most chords of the
///   edges along u, its rows of those along v, and the edges of a side alone on it are cut to match
///   (so a periodic face's columns are the largest count of its edges); a direction with no edges
///   along it (a sphere's u) is cut as its widest iso-curve is. Where
///   FacetResolution::minorSegments is set, a sphere's rows and a torus's count round its tube are
///   as many as it says, the edges along them cut alike (as master's primitives are), and are not
///   raised.
/// - Any other curved face (one with holes, or whose outline runs at a slant, over its seam or
///   round a pole), and one of the first kind whose opposite sides cannot be cut alike, keeps that
///   grid's flat facets where no edge crosses them, and is cut into flat triangles beside its
///   outline and its holes, every corner on the surface.
/// - `<face>/facet:<k>` names a curved face's facets, row by row from its first corner; a face of
///   one facet keeps its tag. Each records the face's surface as NURBS over the rectangle of its
///   (u, v) (topo::Face::analyticSurface), one shared by all of them.
/// - Each face is as fine as its feature asks (FacetPlan::byFeature), and an edge as the finer of
///   its two faces. Edges that touch without crossing, or leave a corner the same way, are cut at
///   the same places, so that their chords do not cross. Where a face cannot be cut soundly on its
///   edges' points (chords that cross, a facet that would face inward), it and its edges are cut
///   finer, as often as it takes; where facets would fold over an edge, twice at most; and with
///   FacetPlan::apart, where facets of two of its faces cross.
/// - Each chord of an edge is `<edge>/chord:<k>`, counted along the edge from
///   its half-edge's origin; an edge of one chord keeps its tag; an edge with
///   no name names no chord. A chord of a curve records it as NURBS over the
///   edge's range (topo::Edge::analyticCurve), one shared by all its chords;
///   a line is its own chord, and records nothing. The edges inside a face
///   are named as SolidSewer names them: a caller that names edges its own
///   way (model::nameEdgesLogically) does so after, as for facetCurved.
///
/// A polyhedron (every face on a plane, every edge a line) with no face of an import's is its own
/// bridge: its topology is copied as the sewing of its faces' outlines would make it (the same
/// faces, loops, vertices, edges and shells, in the same order, each face's carrier the sewer's
/// planar patch), without welding or pairing anything again, and the result says so (`copied`).
///
/// No solid, and the error says why, where a face has no boundary, a curved
/// face has no surface (`face <tag> has no surface to facet`, as for
/// facetCurved), a curved face with no carrier cannot be cut soundly at 4096 steps a turn (the
/// error names it, and what was wrong), an import's curved face cannot be cut even as its outline
/// (as for facetCurved), or the facets do not close.
FacetedSolid facetExact(const topo::Solid& exact, const FacetPlan& plan);

/// facetExact with every face at one @p resolution.
FacetedSolid facetExact(const topo::Solid& exact, const FacetResolution& resolution);

/// Whether @p solid is described by curves, as a STEP file describes one: an
/// edge runs along a curve (of degree above 1) between its vertices. Its
/// faces are then no loops of points to measure, cut or draw until
/// facetCurved makes them so. The kernel's own solids never are: their edges
/// are chords, and the curve a chord stands in for is its analyticCurve.
bool describedByCurves(const topo::Solid& solid);

/// What one shell of a solid encloses: its signed volume (negative for a
/// shell facing in, as a cavity's does) and the box round it.
struct ShellMeasure {
    double volume = 0.0;
    math::BoundingBox box;
};

/// Each shell of @p solid measured, in shell order (an empty shell measures
/// nothing). A solid described by curves is measured on its facets: its
/// faces' corners do not span them (a sphere's are one point), and a cavity
/// of curved faces measures nothing by them.
std::vector<ShellMeasure> measureShells(const topo::Solid& solid);

}  // namespace hz::model
