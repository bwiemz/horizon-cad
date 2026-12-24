#pragma once

// Internal to model::facetExact: a curved face whose outline is no rectangle of its surface's
// (u, v), or that has holes, cut into flat facets.

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::detail {

/// The grid a face's flat strips and cells lie on: @p cells of @p step each way from @p origin in
/// (u, v).
struct RegionGrid {
    math::Vec2 origin;
    math::Vec2 step{1.0, 1.0};
    std::array<int, 2> cells{1, 1};
    /// Whether the surface is straight along u, and along v (a cylinder's v), and faces one way all
    /// along it: a strip of it is flat however long.
    std::array<bool, 2> straight{};

    /// Where @p uv is, in cells from the origin.
    math::Vec2 at(const math::Vec2& uv) const {
        return {(uv.x - origin.x) / step.x, (uv.y - origin.y) / step.y};
    }
    /// The (u, v) of the grid's point @p i along u and @p j along v.
    math::Vec2 node(int i, int j) const {
        return {origin.x + step.x * static_cast<double>(i),
                origin.y + step.y * static_cast<double>(j)};
    }
    /// Whether the surface bends along @p direction (0 u, 1 v), so that the grid's lines across it
    /// bound strips or cells.
    bool bends(int direction) const { return !straight[static_cast<std::size_t>(direction)]; }
};

/// A corner of a region's outline: where it is in (u, v), as its loop is unwrapped, and which of
/// the points of space it is. A pole's stretch is several corners that are one point.
struct RegionCorner {
    math::Vec2 uv;
    std::size_t point = 0;
};

/// What a region is to have corners at though its outline is not there, on the surface each: points
/// of space, and lines between two of them that are to be facets' sides.
struct RegionPins {
    std::vector<RegionCorner> corners;
    std::vector<std::array<std::size_t, 2>> lines;  ///< between which of corners
    std::vector<std::array<std::size_t, 3>> whole;  ///< to be one facet: no grid point is inside
};

/// A region cut into facets.
struct RegionFacets {
    /// The points inside the region that facets have corners at, on the surface: numbered on from
    /// the outline's.
    std::vector<math::Vec3> inside;
    /// Each facet's corners, counter-clockwise in (u, v).
    std::vector<std::vector<std::size_t>> facets;
    /// Places on the sides of the grid's box, in (u, v), where a corner of the outline would let a
    /// strip end flat before what is beside it (cutRegion). Not a fault: the facets are sound.
    std::vector<math::Vec2> wanted;
    /// Why there are none; what an outline sampled finer may mend.
    std::string problem;
};

/// Why @p loops, a region's outer one and its holes, are no outline of one: their chords cross.
/// Empty where they are. Loops that touch at a corner they share (the same point) are sound.
std::string outlineProblem(const std::vector<std::vector<RegionCorner>>& loops);

/// The region of @p surface's (u, v) inside the first of @p loops and outside the others, cut into
/// facets with every corner on the surface: an outline's own, one of @p points, or a point of
/// @p grid inside; @p pins, those of them inside the region or on a corner of its outline, are
/// corners too, and their lines sides, where none crosses another.
///
/// - Where the surface is straight one way (a cylinder, a cone, an extruded spline), the facets
///   run all the way across from one stretch of the outline to the other, none wider than its
///   corners' neighbours are apart round it: a flat strip between two of the grid's lines wherever
///   the outline has corners on both, triangles beside a hole or a slanted edge. A hole's corners
///   stand off the strips they are in, being on the surface: those strips stay flat up to a line
///   across them before the hole, about as far from it as a strip is wide, so that what is beyond
///   (a rod's rim, past the hole across it) is as it was without the hole.
/// - Where it bends both ways, the grid's points inside are corners too, but those near the
///   outline: each cell the outline does not cross is one facet where it is flat (a ball's and a
///   ring's are, to within @p flat), and there are triangles round them.
///
/// The facets come in the grid's order: row by row along v, and along u in each. There are none,
/// and a problem, where the outline's chords cross in (u, v), or a facet higher than @p slack (what
/// the outline's corners may be off the surface) faces the other way from the surface under it.
RegionFacets cutRegion(const geo::Surface& surface, const RegionGrid& grid,
                       const std::vector<std::vector<RegionCorner>>& loops,
                       const std::vector<math::Vec3>& points, const RegionPins& pins, double flat,
                       double slack);

}  // namespace hz::model::detail
