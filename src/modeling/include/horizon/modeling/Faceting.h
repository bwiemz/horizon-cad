#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::model {

/// A solid with faces on curved surfaces, cut into flat ones (Phase 141).
struct FacetedSolid {
    std::unique_ptr<topo::Solid> solid;  ///< null when it could not be made
    /// The curved faces not bounded by a rectangle of their surface's (u, v):
    /// each is one facet, its outline, and only what it stands for is the surface.
    std::vector<std::string> outlined;
    std::string error;  ///< why there is no solid
};

/// @p exact, a solid as a file describes it, on B-spline carriers (topo::Face::surface,
/// topo::Edge::curve), whose faces lie on curved surfaces and whose edges run along curves, cut
/// into flat facets that record the surface they stand for (topo::Face::analyticSurface), bounded
/// by chords that record their curve (topo::Edge::analyticCurve). It is what is made of an import
/// that could not be read exactly (exact::flatForm), and what tells such a one's voids from its
/// bodies.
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
/// carrier to facet on`.
///
/// An edge lies on the surfaces of its faces to within what other systems leave (about 5e-5 of a
/// surface's size), or to within @p offOfSize of the size of @p exact where that is more: a round
/// face with one further off is its outline.
///
/// It stops between faces, with the error "cancelled", once what the thread runs for has been
/// (model::BooleanCancellation).
FacetedSolid facetCurved(const topo::Solid& exact, double maxAngle = math::kTwoPi / 32.0,
                         double offOfSize = 0.0);

/// Whether an edge of @p solid runs along a carrier curve of degree above 1: its corners alone do
/// not tell then what its shells enclose, and its facets do (facetCurved).
bool describedByCurves(const topo::Solid& solid);

/// Of each shell of @p facets, which facetCurved made of @p solid, the place among @p solid's of
/// the one its faces are of; nothing for one that has none.
std::vector<std::optional<std::size_t>> shellsCut(const topo::Solid& facets,
                                                  const topo::Solid& solid);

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
