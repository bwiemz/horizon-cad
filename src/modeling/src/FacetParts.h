#pragma once

// Internal to model::facetCurved (an import's bridge, on its NURBS carriers) and model::facetExact
// (the bridge from exact faces): what the two cut alike.

#include <functional>
#include <string>
#include <tuple>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/modeling/SolidSewer.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::detail {

using math::Vec3;
using topo::Edge;
using topo::Face;
using topo::HalfEdge;
using topo::Wire;

/// A point's coordinates, to look it up by.
using Key = std::tuple<double, double, double>;

inline Key keyOf(const Vec3& p) {
    return {p.x, p.y, p.z};
}

/// The most chords one curve is cut into, as PrimitiveFactory::segmentsForTolerance stops.
inline constexpr int kMostSteps = 4096;

/// Names @p facet the @p k-th of @p face's, and by each other name the face answers to.
void nameFacet(SolidSewer::InputFace& facet, const Face& face, std::size_t k);

/// The half-edges of @p wire from its first; none where it has none, or does not close.
std::vector<const HalfEdge*> loopOf(const Wire* wire);

/// How far a polyline through @p points turns: the angles between its
/// successive chords. A point nearer the last one kept than @p shortest is
/// passed over: a chord that short has a direction of rounding alone. Sampled
/// densely across a span of a few last bits (a seam straight up a band in
/// (u, v), its ends at one u but for rounding), such chords turned hundreds
/// of radians, and the span was cut into hundreds of pieces. Where every
/// chord is at least @p shortest, every point is kept and the turn is as it
/// always was, to the last bit.
double turningOf(const std::vector<Vec3>& points, double shortest);

/// The length below which a chord between points of @p points has a direction
/// of rounding alone: a thousand times the last bit of their largest coordinate.
double roundingChord(const std::vector<Vec3>& points);

/// The fewest pieces, @p least or more, that a curve from @p t0 to @p t1 (@p at its points) is cut
/// into at equal steps of its parameter with no piece's chord sagging more than @p tolerance off
/// it, each measured at points between its ends; at most @p most, searched no further (Ruling 32:
/// an untrusted file's many edges each ask for no search past the cap). @p least itself where the
/// tolerance is not positive, @p least is @p most or more, or its pieces keep within it.
int piecesWithin(const std::function<Vec3(double)>& at, double t0, double t1, int least,
                 double tolerance, int most = kMostSteps);

/// The points of an edge from its half-edge's origin to its end: along its
/// curve, equal lengths apart, as many as keep each chord within
/// @p maxAngle of turning, and at least @p least chords of a curve that
/// turns at all; with a positive @p tolerance, as many more as keep each
/// chord sagging no more than it (Ruling 17: a drawing's copy of an import),
/// up to the grid's cap (400, Ruling 32). The ends its vertices.
std::vector<Vec3> sampleEdge(const Edge& e, double maxAngle, int least = 1, double tolerance = 0.0);

/// Points along @p e from its half-edge's origin to its end: its vertices and, along its exact
/// curve, @p samples - 2 between, at equal steps of its parameter; along its NURBS curve where it
/// has no exact one. For telling whether a face's outline lies in a plane.
std::vector<Vec3> outlinePoints(const Edge& e, int samples);

/// Whether @p face's outline, its edges along their curves, lies in one plane within
/// @p tolerance: three of its points not in a line, and every point within it of their plane.
bool flatOutline(const Face& face, double tolerance);

/// How an import's bridge (facetCurved: Phases 141 and 152) cuts @p face into @p faces, the
/// points along each half-edge of its loops given by @p along. A face on a curved NURBS carrier is
/// a grid over a rectangle of its (u, v), else cut within its trim, else a band cut along a seam
/// of its own: each facet `<face>/facet:<k>`, recording the carrier, with points inside as near as
/// keep the surface turning no more than @p maxAngle between them and, with a positive
/// @p tolerance, sagging no more than it (Ruling 17). One that cannot be cut is its outline, one
/// facet, listed in @p outlined. A flat face, or one with no carrier, is one facet, its holes
/// kept, or in triangles where its outline strays off its plane (offPlaneFacets, by the part's
/// @p size). Its edges may lie up to @p off from its surface, where that is more than other systems
/// leave; where they lie in a plane from which the surface strays no farther than from them, the
/// face is flat. False, with @p error, where it has no boundary, or a curved one's outline meets
/// itself.
bool cutAsImported(const Face& face, const std::function<std::vector<Vec3>(const HalfEdge*)>& along,
                   double size, double maxAngle, double tolerance,
                   std::vector<SolidSewer::InputFace>& faces, std::vector<std::string>& outlined,
                   std::string& error, double off = 0.0);

}  // namespace hz::model::detail
