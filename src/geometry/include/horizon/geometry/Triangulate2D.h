#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "horizon/math/Vec2.h"

namespace hz::geo {

struct Triangulation2D {
    /// The boundary points first: points[i], for every i below the total boundary count, is
    /// the i-th input boundary point (the outer loop, then each hole, in input order), flushed
    /// (see triangulateRegion). A boundary point merged into an earlier one stays here but no
    /// triangle uses it. The interior points that were kept follow, in input order, and then
    /// those RegionTriangulation::insert took, in the order it took them.
    std::vector<math::Vec2> points;
    /// Counter-clockwise triangles, indices into points.
    std::vector<std::array<std::uint32_t, 3>> triangles;
    /// For each boundary index i, the index its triangles use: i itself, or the lowest index
    /// of the boundary points it was merged into. Map an input boundary sample through this
    /// to find its vertex in the result.
    std::vector<std::uint32_t> boundaryVertex;
    /// Empty when every boundary segment is an edge of the result and the region is well
    /// defined: the outer loop has 3 or more distinct points, the loops do not cross, nor touch
    /// but at a point both have (merged, as any two are), every hole lies inside the outer loop
    /// and outside every other hole, and the inside and outside labelling is consistent. Otherwise
    /// it names the first fault (a segment by loop and input index, a misplaced hole, or where the
    /// labelling disagrees) and why. The triangles are then best effort: callers treat a non-empty
    /// problem as failure. An input point that is not finite gives that problem and nothing
    /// else; points spread more than 1e70 apart, or non-zero but under 1e-60 (beyond what the exact
    /// predicates hold), give it and no triangles.
    std::string problem;
    /// Where the problem is boundary segments that cross or touch: each that could not be kept
    /// (the first few hundred), with one in its way; a segment by its first point's index.
    std::vector<std::array<std::uint32_t, 2>> crossings;
};

/// The constrained Delaunay triangulation of the region inside @p outer and outside each of
/// @p holes (closed polylines, no closing duplicate, either winding), with @p interior points
/// added where they fall strictly inside it.
///
/// Every boundary segment is an edge of the result, unsplit (callers rely on it to keep a
/// mesh watertight), and the result is Delaunay except across those segments. Boundary
/// points within @p merge of an earlier one (distance 0 included, so exact duplicates always
/// merge) are one point; see Triangulation2D::points for how that shows in the indices. An
/// interior point within @p merge of another point, on a boundary segment, or not strictly
/// inside the region is dropped. Decisions use the exact predicates of math/RobustPredicates.
///
/// Every coordinate whose magnitude is nonzero and below 1e-60 is flushed to exactly +0 before
/// any predicate sees it, and points holds the flushed value (Ruling 4; a zero, -0.0 included,
/// is kept as given): below that the
/// predicates' exact arithmetic underflows and a sign can come out wrong even where the
/// differences are in range (math/RobustPredicates.h). A change of 1e-60 is below any model
/// tolerance; this is normalisation, not a fallback. The spread checks (Triangulation2D::problem)
/// look at the points as given, so a region wholly below 1e-60 is reported as spread too little,
/// not flushed to a point.
///
/// The region is the triangles an odd number of walls away from outside the convex hull (a
/// flood fill over the triangulation that flips at each wall), so no floating-point
/// classification is involved. A boundary segment is a wall unless the loops run along it an
/// even number of times (a slit, or a bridge to an inner loop, in opposite directions): that
/// stays an edge but divides nothing, as in a B-rep face with a bridge edge. Two loops may touch
/// at a point both have (a bore tangent to the edge of its face): it is one point of the result,
/// with the region on both sides of it, or in the corner between them alone. Loops that cross, or
/// touch elsewhere, are found when constraint recovery fails (a segment would have to cross
/// another or pass through a vertex), not by testing every pair of segments; a hole outside the
/// outer loop or inside another hole, and any labelling that disagrees between neighbours, are
/// reported too.
Triangulation2D triangulateRegion(const std::vector<math::Vec2>& outer,
                                  const std::vector<std::vector<math::Vec2>>& holes,
                                  const std::vector<math::Vec2>& interior = {}, double merge = 0.0);

/// A constrained Delaunay triangulation that takes more interior points after it is built:
/// built as triangulateRegion builds it (which returns its result), then refined in place, as a
/// mesher refines, without triangulating again. A RegionTriangulation that has been moved from
/// may only be destroyed or assigned to; insert and result must not be called on it.
class RegionTriangulation {
public:
    /// As triangulateRegion(outer, holes, interior, merge).
    RegionTriangulation(const std::vector<math::Vec2>& outer,
                        const std::vector<std::vector<math::Vec2>>& holes,
                        const std::vector<math::Vec2>& interior = {}, double merge = 0.0);
    ~RegionTriangulation();
    RegionTriangulation(RegionTriangulation&&) noexcept;
    RegionTriangulation& operator=(RegionTriangulation&&) noexcept;
    RegionTriangulation(const RegionTriangulation&) = delete;
    RegionTriangulation& operator=(const RegionTriangulation&) = delete;

    /// Adds a point strictly inside the region; false (and nothing changes) outside it, on a
    /// boundary segment, or within merge of a point. Constraints and the region are kept.
    ///
    /// The point is flushed as triangulateRegion flushes, and refused as an interior point
    /// would be dropped; and always while result().problem is not empty. A point on an edge
    /// that is not a boundary segment splits the triangles on both sides. The triangles that
    /// change are flipped until they are Delaunay again, never across a boundary segment, so the
    /// result is the triangulation triangulateRegion would have made with the point among the
    /// interior points, up to the choice among cocircular points and the triangles' order.
    bool insert(const math::Vec2& point);
    /// Makes the segment between points @p a and @p b of result() (each one that its triangles use,
    /// Triangulation2D::boundaryVertex) an edge, kept from then on as a boundary segment is, though
    /// it divides nothing: no later insert flips it, or takes a point on it. False, and the region
    /// is triangulated as soundly as before, where it cannot be one: it runs outside the region, or
    /// through a point, or across a boundary segment or another segment kept; and always while
    /// result().problem is not empty. Elsewhere the triangles are Delaunay but across it.
    bool join(std::uint32_t a, std::uint32_t b);
    /// Ruling 10's contract (Triangulation2D), the points taken by insert appended in order.
    /// insert rewrites triangles in place and appends new ones; it never removes one.
    const Triangulation2D& result() const;

private:
    friend Triangulation2D triangulateRegion(const std::vector<math::Vec2>& outer,
                                             const std::vector<std::vector<math::Vec2>>& holes,
                                             const std::vector<math::Vec2>& interior, double merge);

    struct State;
    std::unique_ptr<State> m_state;
};

}  // namespace hz::geo
