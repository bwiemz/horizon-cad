#pragma once

// One solid of an exact Boolean, made ready: each face's loops laid out in its surface's
// parameters, with boxes to find what can meet what.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "Extents.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/IntervalBands.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// A stretch of a face's boundary in (u, v), in the face's own window: a pcurve between two of its
/// parameters, moved by whole periods, or the straight jump from one pcurve's end to the next
/// one's start (a rounding, or a run along a pole or an apex).
struct UvPiece {
    const geo::Curve2D* curve = nullptr;  ///< null for a jump
    double t0 = 0.0, t1 = 0.0;
    math::Vec2 shift;
    math::Vec2 a, b;   ///< its ends, moved
    ParameterBox box;  ///< holds the whole stretch, moved

    /// Sets the box by the rest. Where it only tells what is clear of the piece it may be kRoughly
    /// too large; where a face's extent is taken from it, not.
    void bound(double slack);
    static constexpr double kRoughly = 0.05;  ///< of a B-spline's size, along each axis
    static constexpr double kClosely = 1e-9;
};

/// One edge, ready to be cut.
struct EdgeDomain {
    const topo::Edge* edge = nullptr;
    /// Its stretch of its curve, lo < hi, whichever way its half-edges run.
    double lo = 0.0, hi = 0.0;
    /// Its corners at lo and hi: one and the same for a closed edge.
    const topo::Vertex* atLo = nullptr;
    const topo::Vertex* atHi = nullptr;
    /// Around it, grown by its own tolerance and its corners' where they have one.
    math::BoundingBox bounds;
};

/// An edge a face is bounded by, and the box around it.
struct FaceSide {
    const topo::Edge* edge = nullptr;
    math::BoundingBox bounds;
};

/// Finds what of a face of many sides is near a place in it, without a look at each.
struct SideIndex {
    math::RTree<std::size_t> sides;  ///< into its sides, by their bounds and own tolerances
    math::IntervalBands alongU;      ///< its pieces, by how far they reach along u
    math::IntervalBands alongV;
};

/// One face, ready to be cut.
struct FaceDomain {
    const topo::Face* face = nullptr;
    /// Its loops' extent in (u, v): continuous across a seam, at most one period wide, and within
    /// the surface's range where it does not wrap.
    geo::intersect::UvBox box;
    /// Around the face itself (exact::boundsOf).
    math::BoundingBox bounds;
    std::vector<topo::LoopPolygon> loops;  ///< outer first, all in one window
    /// The half-edges of each of the loops, in the order its chords follow them.
    std::vector<std::vector<const topo::HalfEdge*>> rings;
    std::vector<UvPiece> pieces;             ///< the loops again, as winding numbers are taken of
    std::vector<FaceSide> sides;             ///< each edge once, a seam too
    std::shared_ptr<const SideIndex> index;  ///< none for a face of few sides
    /// Surfaces that it is known to have nothing in common with but one of its edges (Known.h).
    std::vector<const geo::Surface*> touches;
};

/// One solid of a Boolean.
struct Operand {
    const topo::Solid* solid = nullptr;
    /// The solid as it was given, which has been checked: another only where this one is that with
    /// its balls' poles moved.
    const topo::Solid* given = nullptr;
    std::vector<FaceDomain> faces;              ///< the live ones, in the solid's order
    math::RTree<std::size_t> index;             ///< into faces, by their bounds
    std::vector<EdgeDomain> edges;              ///< the live ones, in the solid's order
    math::RTree<std::size_t> edgeIndex;         ///< into edges, by their bounds
    std::vector<const topo::Vertex*> vertices;  ///< the live ones, in the solid's order
    /// Each face's edges and corners, by their places in edges and vertices, in the order its
    /// loops meet them, each once.
    std::vector<std::vector<int>> edgesOf, verticesOf;
    math::BoundingBox bounds;  ///< around them all
    std::string problem;       ///< why the solid cannot be used; empty when it can
};

/// @p face laid out at @p tolerance; its problem in @p problem when it cannot be (a face, edge or
/// half-edge with no exact form, a torus too narrow in its middle, a loop that does not close, or
/// something that is not finite).
FaceDomain layOut(const topo::Face& face, const math::ModelTolerance& tolerance,
                  std::string& problem);

/// @p solid ready for a Boolean at @p tolerance, the two operands' together. Nothing throws.
Operand prepare(const topo::Solid& solid, const math::ModelTolerance& tolerance);

/// The nearest place to a point on a stretch of a curve.
struct Nearest {
    double t = 0.0;
    double distance = 0.0;
};

/// The place on @p curve between @p lo and @p hi nearest @p point. Where the nearest place of the
/// whole curve lies outside the stretch, that is the nearer of its two ends, or for an ellipse the
/// place where it comes near a second time; a B-spline's second one is not looked for.
Nearest nearestOn(const geo::Curve3& curve, double lo, double hi, const math::Vec3& point);

/// How close two entities must be to be in one place: the model's resolution, and as much more as
/// either's own tolerance is above it.
///
/// It is the distance the intersection library decides by, so that a corner is taken to be on an
/// edge exactly where the edges and faces round it are taken to meet there. ModelTolerance's
/// coincident() adds the resolution once for each of the two: two corners one and a half
/// resolutions apart would be one, and the faces beside them, that far apart too, would not touch.
double reachOf(const math::ModelTolerance& tolerance, double own, double other = 0.0);

/// The course of @p curve from @p from to @p to (geo::pcurveOn) on @p surface, which it stands off
/// by no more than @p reach: fitted, where it has to be, well within the resolution, so that what
/// is measured along it (an area, a volume) is not off by as much as things may stand apart.
geo::Pcurve courseOn(const geo::Surface& surface, const geo::Curve3& curve, double from, double to,
                     const math::ModelTolerance& tolerance, double reach);

/// The course that @p edge, all of it from @p from to @p to, either way, has already on a face of
/// its own that is on this very @p surface; none where it has none. It stands off no farther than
/// the edge's tolerance.
std::optional<geo::Pcurve> ownCourse(const geo::Surface& surface, const topo::Edge& edge,
                                     double from, double to);

/// @p x moved by whole periods to the first such place at or above @p from; @p x itself where
/// @p period is 0.
double intoWindow(double x, double from, double period);

/// The name of a face or an edge for a problem: its logical name, or its number where it has none.
std::string nameOf(const topo::Face& face);
std::string nameOf(const topo::Edge& edge);

/// @p point for a problem: "(x, y, z)".
std::string placeOf(const math::Vec3& point);

}  // namespace hz::model::exact
