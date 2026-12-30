#pragma once

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/math/Vec2.h"
#include "horizon/modeling/DrawingBalloon.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/GeometricTolerance.h"
#include "horizon/modeling/HoleCallout.h"
#include "horizon/modeling/Sheet.h"
#include "horizon/modeling/TitleBlock.h"

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::model {

/// What a view shows (Phase 149): the part as seen, the part cut, a part of
/// another view drawn larger, or the part seen square to an edge of another
/// view (an inclined face at its true size).
enum class ViewRole { Projection, Section, Detail, Auxiliary };

/// One placed view in a 2D drawing: the projected/classified geometry, its 2D
/// bounding box in view space, and where it sits on the sheet.
///
/// A view-space point `p` renders on the sheet at `(p - boundsMin) * scale +
/// placement` (toSheet), so `placement` is the sheet position of the view's
/// lower-left corner and each view occupies `[placement, placement +
/// (boundsMax - boundsMin) * scale]`.
struct DrawingView {
    StandardView kind = StandardView::Front;  ///< label; meaningful for standard views
    ViewProjection projection;                ///< the camera this view was projected through
    /// A section looks at its cut: the plane through `projection.origin`,
    /// facing back along `projection.dir`. An auxiliary view's
    /// `projection.origin` is the middle of the edge it looks square to.
    ViewRole role = ViewRole::Projection;
    /// "A" names section A-A, detail A or view A, in the caption under the
    /// view and in its mark on its source. Empty: neither is drawn.
    std::string label;
    /// The view it was taken from (an index into the drawing's views), where
    /// its mark is drawn: a section's cut, a detail's circle, an auxiliary
    /// view's arrow. -1: none.
    int source = -1;
    /// A detail's circle, in its source's view space (model millimetres).
    math::Vec2 detailCenter{0.0, 0.0};
    double detailRadius = 0.0;
    std::vector<ProjectedEdge> edges;
    std::vector<LinearDimension> dimensions;        ///< dimensions anchored to this view's edges
    std::vector<RadialDimension> radialDimensions;  ///< R/⌀ dimensions on circular edges
    std::vector<FeatureControlFrame> tolerances;    ///< GD&T frames anchored to this view's edges
    std::vector<DatumFeature> datums;               ///< datum feature symbols anchored to edges
    std::vector<DrawingBalloon> balloons;           ///< BOM balloons anchored to this view's edges
    std::vector<HoleCallout> holeCallouts;          ///< holes' sizes, on leaders from their edges

    /// A section's lines across what it cuts, at 45°, in view space; none where
    /// it cuts nothing. The lines round what it cuts are among @c edges
    /// (ProjectedEdge::onCut).
    std::vector<std::pair<math::Vec2, math::Vec2>> sectionHatch;
    /// Centre lines (Phase 149), in view space, to the outline: a cross on
    /// each hole or boss seen end-on, an axis along each seen side-on. The
    /// export runs them a little past it.
    std::vector<std::pair<math::Vec2, math::Vec2>> centreLines;
    math::Vec2 boundsMin{0.0, 0.0};
    math::Vec2 boundsMax{0.0, 0.0};
    math::Vec2 placement{0.0, 0.0};
    /// Sheet millimetres per model millimetre: 0.5 for 1:2, 2 for 2:1.
    double scale = 1.0;
    /// Whether the view draws its hidden edges, and its tangent edges (where
    /// a fillet meets a face). A new drawing sheet leaves tangent edges out.
    bool showHidden = true;
    bool showTangentEdges = true;
    bool showCentreLines = true;
    /// What of the view could not be drawn, and why; empty when all of it is there.
    std::string problem;

    /// Where a view-space point lands on the sheet. Every renderer maps with
    /// this, so a view's scale reaches all it draws.
    math::Vec2 toSheet(const math::Vec2& p) const {
        return {(p.x - boundsMin.x) * scale + placement.x,
                (p.y - boundsMin.y) * scale + placement.y};
    }

    /// The line that a mark on the edge named @p feature points at: the longest it is drawn as, of
    /// those that are seen where any is. Null where the view does not show it.
    const ProjectedEdge* lineOf(const topo::TopologyID& feature) const;

    /// Model-space extents.
    double width() const { return boundsMax.x - boundsMin.x; }
    double height() const { return boundsMax.y - boundsMin.y; }
    /// Extents on the sheet.
    double sheetWidth() const { return width() * scale; }
    double sheetHeight() const { return height() * scale; }

    /// The sheet room under a view that its caption takes.
    static constexpr double kCaptionRoom = 8.0;
    /// The view's rectangle on the sheet (lower-left, upper-right), with the
    /// room below it for its caption when it has a label.
    std::pair<math::Vec2, math::Vec2> sheetFootprint() const;
};

/// A 2D drawing: a set of placed orthographic/isometric views of one solid.
struct Drawing {
    std::vector<DrawingView> views;
};

/// What a drawing is of: one solid, or several that may hide one another, as an
/// assembly's parts do. Each is drawn from its exact faces; one that has none
/// (it was made in facets) from its facets as flat ones (exact::flatFaced).
///
/// It keeps the views DrawingGenerator makes of it, and gives them again: a sheet's lines are the
/// same at every scale, and after a dimension is added. The solids are to stay as they are, and to
/// last, while it does.
class DrawnBodies {
public:
    // NOLINTNEXTLINE(google-explicit-constructor): a drawing of one solid is a drawing of it
    DrawnBodies(const topo::Solid& solid) : DrawnBodies(std::vector<const topo::Solid*>{&solid}) {}
    // NOLINTNEXTLINE(google-explicit-constructor)
    DrawnBodies(std::vector<const topo::Solid*> solids);

    /// Each solid's exact form, in the order given.
    const std::vector<const topo::Solid*>& solids() const { return m_solids; }
    /// Which of them could not be had, and why; empty when all could.
    const std::string& problem() const { return m_problem; }

private:
    friend class DrawingGenerator;
    struct Kept;

    std::vector<const topo::Solid*> m_solids;
    std::vector<std::shared_ptr<const topo::Solid>> m_made;
    std::string m_problem;
    std::shared_ptr<Kept> m_kept;  ///< the views made; a copy shares them
};

/// Builds the views of a drawing, each from the true curves of what it shows
/// (exact::drawn, exact::drawnCut).
class DrawingGenerator {
public:
    /// The standard @p view of @p bodies, with its bounds, not placed yet.
    static DrawingView makeView(const DrawnBodies& bodies, StandardView view);

    /// @p bodies through any camera — the basis for auxiliary views (e.g.
    /// looking square at an angled face). `kind` is left at its default;
    /// `projection` records the camera used.
    static DrawingView makeView(const DrawnBodies& bodies, const ViewProjection& projection);

    /// An auxiliary view looking straight at a face with the given outward
    /// @p faceNormal (the view direction is the negated normal, so the face
    /// faces the viewer). @p up orients the vertical axis.
    static DrawingView auxiliaryView(const DrawnBodies& bodies, const math::Vec3& faceNormal,
                                     const math::Vec3& up = math::Vec3(0.0, 0.0, 1.0));

    /// What is left of @p bodies behind the plane through @p point across
    /// @p normal, looked at from in front of it (against the normal), what it
    /// cuts hatched with lines @p hatchSpacing apart in the model. Hidden lines
    /// are left out, as sections do.
    static DrawingView sectionView(const DrawnBodies& bodies, const math::Vec3& point,
                                   const math::Vec3& normal, double hatchSpacing = 2.0);

    /// The camera of an auxiliary view taken from a view through @p from:
    /// square to the line @p a - @p b in that view's space (an inclined face
    /// seen edge-on), across the view, so what lies along the line is seen
    /// at its true size. It is folded out about the line as third-angle
    /// projection folds the top and side views out of the front: seen from
    /// the side of the line away from @p centre (the view's middle), or from
    /// the other side when @p flip, its up as it would lie beside the line
    /// there. Its origin is the line's middle, on @p from's plane. None when
    /// the line has no length.
    static std::optional<ViewProjection> auxiliaryProjection(const ViewProjection& from,
                                                             const math::Vec2& a,
                                                             const math::Vec2& b,
                                                             const math::Vec2& centre,
                                                             bool flip = false);

    /// The classic engineering layout: front (lower-left), top (above front),
    /// right (right of front), and isometric (upper-right), placed without
    /// overlap and separated by @p gap.
    static Drawing standardViews(const DrawnBodies& bodies, double gap = 10.0);

    /// The standard scales, largest first: 10:1 down to 1:100 (ISO 5455).
    static const std::vector<double>& standardScales();

    /// A sheet of the four standard views in third-angle projection: Front
    /// at the lower left, Top above it, Right to its right, Isometric above
    /// that. They are centred in the space above the title block, @p gap
    /// apart, at the largest standard scale at which they fit, or at
    /// @p fixedScale when it is positive (the user chose it; it may not fit).
    /// @p chosenScale receives the scale used. Tangent edges are left out, as
    /// drawings show them.
    static Drawing sheetLayout(const DrawnBodies& bodies, const Sheet& sheet,
                               const TitleBlock& titleBlock, double gap = 10.0,
                               double* chosenScale = nullptr, double fixedScale = 0.0);

    /// A scale as a drawing states it: "1:2", "1:1", "5:1".
    static std::string scaleName(double scale);

    /// A balloon numbered @p item on @p view, for the component whose names
    /// start with @p namePrefix (Phase 150): on the longest edge of it the
    /// view shows, its circle outside the view, away from the view's centre.
    /// None when the view shows none of it.
    static std::optional<DrawingBalloon> balloonFor(const DrawingView& view,
                                                    const std::string& namePrefix, int item);

    /// Where @p view can go on @p sheet (its placement): inside the border,
    /// clear of the title block, and @p gap from every view of @p drawing
    /// and its caption. Candidates are the sheet's corner and the sides of
    /// the views, top first. None: beside the sheet, and @p fits false.
    static math::Vec2 freePlacement(const Drawing& drawing, const DrawingView& view,
                                    const Sheet& sheet, const TitleBlock& titleBlock,
                                    double gap = 10.0, bool* fits = nullptr);

    /// A detail view: what @p source shows in the circle (@p center,
    /// @p radius), in its view space. Lines that cross the circle end on it;
    /// each keeps what it is. The view has @p source's projection and bounds of
    /// its own; how much larger it is drawn is its scale's to say.
    static DrawingView detailView(const DrawingView& source, const math::Vec2& center,
                                  double radius);
};

}  // namespace hz::model
