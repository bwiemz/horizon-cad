#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// How finely a face is meshed.
struct MeshFineness {
    double chordTolerance = 0.01;  // largest distance from the mesh to the surface
    double maxAngle = 0.35;        // radians between neighbouring triangle normals on a face,
                                   // at most pi
};

/// How finely @p edge is, between faces each meshed at what @p of says: at the finer of the two,
/// but that a flat face takes a round one's edge as that has it.
MeshFineness finenessOfEdge(const topo::Edge& edge,
                            const std::function<MeshFineness(const topo::Face&)>& of);

struct MeshOptions : MeshFineness {
    /// Where given, how finely each face is meshed in place of the above, and each edge by its two
    /// (finenessOfEdge).
    std::function<MeshFineness(const topo::Face&)> finenessOf;
    std::size_t maxTrianglesPerFace = 200000;
    /// Looked at between faces: once set, meshing stops, and every face says "cancelled" and has
    /// no triangles (no mesh is left partial).
    const std::atomic<bool>* cancelled = nullptr;
};

struct FaceMesh {
    const topo::Face* face = nullptr;
    std::vector<math::Vec3> points;
    /// The surface's, outward; where it has none (a cone's apex), or at a pole where it turns
    /// from theirs by more than maxAngle (a B-spline row that collapses only within tolerance),
    /// the mean of the triangles' there.
    std::vector<math::Vec3> normals;
    std::vector<std::array<std::uint32_t, 3>> triangles;  // wound outward
    /// Empty when the face is meshed. Otherwise why it could not be (no exact geometry, an edge
    /// with no twin, a loop that cannot be laid out in (u, v), a loop that jumps in (u, v) between
    /// two edges along a stretch where its surface does not come to a point, a triangulation
    /// problem, boundary points that meet in (u, v) at different positions, refinement that would
    /// go below the model's resolution, the triangle cap reached before the tolerance was met),
    /// and the face has no triangles: a mesh is never partial or out of tolerance.
    std::string problem;
};

class TrimmedFaceMesher {
public:
    /// Every exact face of @p solid meshed. Each edge is discretised once, and both its
    /// faces use those very points, so the meshes meet without gaps.
    ///
    /// One FaceMesh for each live face, in the solid's order, including those that could not be
    /// meshed (see FaceMesh::problem). The solid is expected to pass topo::validateExact: loops
    /// are laid out in (u, v) as the validator lays them out (horizon/topology/LoopUnwrap.h).
    /// A boundary vertex is the edge sample itself (a vertex's own point at an edge's ends), so
    /// on a seam the two sides' vertices have the same position and distinct (u, v). Where a
    /// loop runs along a pole or an apex (a stretch of (u, v) between two of its edges along
    /// which the surface is the one point both reach: a sphere's pole, a cone's apex, a
    /// B-spline's collapsed row), that point is one vertex of the face's mesh, every triangle
    /// there fanned to it, and the triangles that would lie along the stretch are not made. Each
    /// triangle is within chordTolerance of the surface at its centroid and at the middles of its
    /// sides (or the surface is of it, at what (u, v) has there), and faces the way the surface
    /// does under its centroid.
    /// Triangles that share an edge of a face's mesh differ in normal by at most maxAngle. The
    /// last two hold outside each pole's disc: within the tolerance the pole was found by (the
    /// larger of chordTolerance and its join's allowance) the surface is the pole, and its normal
    /// there is not judged. Nor is that of a triangle no higher than a quarter of what a chord may
    /// sag, as there are beside the throat of a ring that all but closes it: it is as near the
    /// surface as any other, and hardly to be seen.
    /// chordTolerance is absolute: scale it with the part.
    static std::vector<FaceMesh> meshSolid(const topo::Solid& solid, const MeshOptions& options);
};

}  // namespace hz::model
