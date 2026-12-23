#pragma once

// One solid of an exact Boolean, made ready: each face's loops laid out in its surface's
// parameters, with boxes to find what can meet what.

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "Extents.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec2.h"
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
};

/// An edge a face is bounded by, and the box around it.
struct FaceSide {
    const topo::Edge* edge = nullptr;
    math::BoundingBox bounds;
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
    std::vector<UvPiece> pieces;           ///< the loops again, as winding numbers are taken of
    std::vector<FaceSide> sides;           ///< each edge once, a seam too
};

/// One solid of a Boolean.
struct Operand {
    const topo::Solid* solid = nullptr;
    std::vector<FaceDomain> faces;   ///< the live ones, in the solid's order
    math::RTree<std::size_t> index;  ///< into faces, by their bounds
    math::BoundingBox bounds;        ///< around them all
    std::string problem;             ///< why the solid cannot be used; empty when it can
};

/// @p face laid out at @p tolerance; its problem in @p problem when it cannot be (a face, edge or
/// half-edge with no exact form, a torus whose tube reaches its axis, a loop that does not close,
/// or something that is not finite).
FaceDomain layOut(const topo::Face& face, const math::ModelTolerance& tolerance,
                  std::string& problem);

/// @p solid ready for a Boolean at @p tolerance, the two operands' together. Nothing throws.
Operand prepare(const topo::Solid& solid, const math::ModelTolerance& tolerance);

/// The face's name for a problem: its logical name, or its number where it has none.
std::string nameOf(const topo::Face& face);

}  // namespace hz::model::exact
