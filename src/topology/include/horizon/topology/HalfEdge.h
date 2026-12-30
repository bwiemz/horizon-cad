#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/topology/TopologyID.h"

namespace hz::geo {
class NurbsCurve;
class NurbsSurface;
class Surface;
class Curve3;
class Curve2D;
}  // namespace hz::geo

namespace hz::topo {

struct HalfEdge;
struct Edge;
struct Face;
struct Wire;
struct Shell;
class Solid;

/// A vertex in the B-Rep — stores a 3D position and one outgoing half-edge.
struct Vertex {
    uint32_t id = 0;
    TopologyID topoId;
    math::Vec3 point;
    HalfEdge* halfEdge = nullptr;  ///< One outgoing half-edge.
    /// False once an Euler kill has taken it: it stays in the solid's
    /// storage, so pointers into it stay good, but counts for nothing.
    bool alive = true;
    /// How far the vertex may stray from the geometry that meets at it; 0 means the model's
    /// resolution.
    double tolerance = 0.0;
};

/// A directed edge bounding one face.  The twin half-edge bounds the adjacent face.
struct HalfEdge {
    uint32_t id = 0;
    Vertex* origin = nullptr;
    HalfEdge* twin = nullptr;
    HalfEdge* next = nullptr;
    HalfEdge* prev = nullptr;
    Edge* edge = nullptr;
    Face* face = nullptr;
    /// False once an Euler kill has taken it: it stays in the solid's
    /// storage, so pointers into it stay good, but counts for nothing.
    bool alive = true;
    /// This half-edge's course in its face's (u, v) space, from `origin` at `pcurveStart` to
    /// `next->origin` at `pcurveEnd`. Null where the face has no exact surface.
    std::shared_ptr<const geo::Curve2D> pcurve;
    double pcurveStart = 0.0;
    double pcurveEnd = 0.0;
};

/// A topological edge shared by two half-edges (one in each direction).
struct Edge {
    uint32_t id = 0;
    TopologyID topoId;
    HalfEdge* halfEdge = nullptr;  ///< One of the two half-edges.
    /// False once an Euler kill has taken it: it stays in the solid's
    /// storage, so pointers into it stay good, but counts for nothing.
    bool alive = true;
    /// Its carrier, a B-spline: of an edge read from a file, beside its exact curve, and all there
    /// is of one that could not be read exactly.
    std::shared_ptr<geo::NurbsCurve> curve;

    /// The curve this edge is a chord of, where it is of an import made of flat faces
    /// (model::exact::flatForm): what a radius, an axis or a sketch's projection of it is read
    /// from. Null for any other: such an edge is its own `exactCurve`.
    std::shared_ptr<geo::NurbsCurve> analyticCurve;

    /// The edge's exact curve: from `halfEdge->origin` at `curveStart` to
    /// `halfEdge->twin->origin` at `curveEnd` (`curveEnd < curveStart` runs it backwards; a
    /// closed curve spans one full period). Null where the edge has none.
    std::shared_ptr<const geo::Curve3> exactCurve;
    double curveStart = 0.0;
    double curveEnd = 0.0;
    /// How far the edge may stray from its curve; 0 means the model's resolution.
    double tolerance = 0.0;
};

/// A closed loop of half-edges forming a face boundary.
struct Wire {
    uint32_t id = 0;
    HalfEdge* halfEdge = nullptr;  ///< Any half-edge in the loop.
};

/// A planar or curved region bounded by one outer wire and zero or more inner wires (holes).
struct Face {
    uint32_t id = 0;
    TopologyID topoId;
    /// The names of the faces that became part of this one because they were flush with it: what
    /// was called one of them is found here (model::findFace).
    std::vector<TopologyID> alsoNamed;
    Wire* outerLoop = nullptr;
    std::vector<Wire*> innerLoops;
    Shell* shell = nullptr;
    /// False once an Euler kill has taken it: it stays in the solid's
    /// storage, so pointers into it stay good, but counts for nothing.
    bool alive = true;

    /// Its carrier, a B-spline: of a face read from a file, beside its exact surface, and all there
    /// is of one that could not be read exactly.
    std::shared_ptr<geo::NurbsSurface> surface;

    /// The round surface this flat face stands for, where it is of an import made of flat faces
    /// (model::exact::flatForm): a pick on it still has the cylinder's axis and radius, which a
    /// mate or a dimension asks for. Null for any other: such a face is its own `exactSurface`.
    std::shared_ptr<geo::NurbsSurface> analyticSurface;

    /// The face's exact surface, or null. The outward normal is `du x dv` of it, negated when
    /// `reversed`.
    std::shared_ptr<const geo::Surface> exactSurface;
    bool reversed = false;
};

/// A connected set of faces forming a closed (or open) skin.
struct Shell {
    uint32_t id = 0;
    std::vector<Face*> faces;
    Solid* solid = nullptr;  ///< Owning solid.
};

}  // namespace hz::topo
