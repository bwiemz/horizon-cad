#pragma once

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/TopologyID.h"

namespace hz::geo {
class Curve3;
}  // namespace hz::geo

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::model {

/// Orthographic camera for 2D drawing generation.
///
/// `dir` points into the screen (the view direction); `up` orients the vertical
/// axis. The projected 2D basis is right = normalize(cross(dir, up)) and
/// up' = normalize(cross(right, dir)); a world point p maps to
/// (dot(p - origin, right), dot(p - origin, up')).
struct ViewProjection {
    math::Vec3 origin{0.0, 0.0, 0.0};  ///< A point on the projection plane.
    math::Vec3 dir{0.0, -1.0, 0.0};    ///< View direction (into the screen).
    math::Vec3 up{0.0, 0.0, 1.0};      ///< Up hint (need not be exactly perpendicular).
};

/// A model edge (or edge segment) projected to the 2D view plane, tagged with
/// its visibility and the genealogy of the source edge for model association.
struct ProjectedEdge {
    enum class Visibility { Visible, Hidden };
    /// What the model edge is, seen in this view (Phase 147).
    enum class Kind {
        Edge,        ///< between two faces that meet at an angle
        Tangent,     ///< between two faces that meet smoothly (a fillet and its face)
        Silhouette,  ///< inside a curved face, where it turns from the viewer
    };

    math::Vec2 a;                 ///< 2D start (u, v).
    math::Vec2 b;                 ///< 2D end (u, v).
    topo::TopologyID sourceEdge;  ///< TopologyID of the originating model edge.
    Visibility visibility = Visibility::Visible;
    Kind kind = Kind::Edge;

    /// Where it bends (exact::drawn): a circle, an ellipse or a B-spline in the view's coordinates,
    /// z = 0, that is at @c a at @c t0 and at @c b at @c t1, t0 < t1. A whole circle has them at
    /// one point. Null for a straight one.
    std::shared_ptr<const geo::Curve3> curve;
    double t0 = 0.0, t1 = 0.0;
    std::size_t body = 0;  ///< whose it is, by its place among those the view was made of
    /// Whether another line of the view lies over all of it, so that it is not drawn.
    bool covered = false;
    bool onCut = false;  ///< whether it is of the outline of what a section cuts
};

/// Canonical orthographic views.
enum class StandardView { Front, Top, Right, Isometric };

/// Hidden-line removal for 2D drawing generation.
///
/// Projects every edge of a solid onto a view plane and classifies it as visible
/// or hidden by ray-casting toward the viewer against the solid's own
/// tessellation. Each edge is sampled into sub-segments, so a partly occluded
/// edge splits into separate visible and hidden runs; edges parallel to the view
/// direction collapse to a point and are dropped. This is the Phase 53 core; a
/// 2D R*-tree acceleration and tangent-edge classification are follow-ups.
class DrawingProjection {
public:
    /// Project and classify all edges of @p solid as seen through @p view.
    /// Returns one ProjectedEdge per maximal same-visibility run of each edge
    /// (a fully visible or fully hidden edge yields a single segment).
    static std::vector<ProjectedEdge> project(const topo::Solid& solid, const ViewProjection& view);

    /// A canonical orthographic view direction/up. `origin` is the world origin;
    /// framing and scale are the caller's concern.
    static ViewProjection standardView(StandardView view);

    /// Where the model point @p p lands in @p view's 2D coordinates, as
    /// project() maps edges: along the view's right and up.
    static math::Vec2 toView(const ViewProjection& view, const math::Vec3& p);
    /// The model directions of @p view's right and up: unit, and square to
    /// its direction and to each other.
    static std::pair<math::Vec3, math::Vec3> axes(const ViewProjection& view);
};

}  // namespace hz::model
