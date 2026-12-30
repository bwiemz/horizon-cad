#pragma once

// What a drawing shows of solids with exact geometry: their edges and outlines as curves, seen or
// hidden by their true faces, and the same of what a plane cuts them to.

#include <string>
#include <utility>
#include <vector>

#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingProjection.h"

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::model::exact {

/// The lines of a view.
struct LineDrawing {
    /// Body by body, each one's edges and then its outlines. Each is one curve, seen or hidden all
    /// along, however large it is drawn: nothing is cut in chords.
    std::vector<ProjectedEdge> edges;
    /// What is missing, and why; empty when nothing is. A body that has no exact form leaves no
    /// lines at all.
    std::string problem;
};

/// The lines of @p bodies together, each of which may hide what is behind it, from @p view.
///
/// Each line has the name of its edge, or `<face>/outline:<k>` where a round face turns from the
/// viewer. What another line lies over all along is marked (ProjectedEdge::covered). An edge that
/// is seen end on is a point, and left out. Never throws.
LineDrawing drawn(const std::vector<const topo::Solid*>& bodies, const ViewProjection& view);

/// A section: what is left of bodies behind a plane, looked at from in front of it.
struct SectionDrawing {
    ViewProjection view;  ///< onto the plane, from the side its normal points to
    /// What is seen of what is left; hidden lines are left out, as sections do. Those round the cut
    /// are marked (ProjectedEdge::onCut).
    std::vector<ProjectedEdge> edges;
    /// The lines across what is cut, rising to the right at 45 degrees, in the view's coordinates.
    std::vector<std::pair<math::Vec2, math::Vec2>> hatch;
    bool cuts = false;    ///< whether the plane goes through any of the bodies
    std::string problem;  ///< as LineDrawing's: with one from a cut there are no lines
};

/// @p bodies cut by the plane through @p point across @p normal, what is in front of it (on the
/// normal's side) taken away by an exact Boolean, with lines @p spacing apart across the cut.
///
/// What is cut is where a body goes on both before the plane and behind it: a face that lies in the
/// plane is not, though it may lie beside what is. The view's up is z, or y for a plane that is
/// nearly level. Never throws.
SectionDrawing drawnCut(const std::vector<const topo::Solid*>& bodies, const math::Vec3& point,
                        const math::Vec3& normal, double spacing);

}  // namespace hz::model::exact
