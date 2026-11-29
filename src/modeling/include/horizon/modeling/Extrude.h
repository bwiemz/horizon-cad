#pragma once

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBuild.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// Creates a 3D solid by extruding a closed 2D profile along a direction.
///
/// Supported profiles:
///   - Rectangle (4 DraftLine loop) → box topology (8V, 12E, 6F)
///   - Any other closed loop of lines and arcs, or a single circle → an
///     N-sided prism (2N V, 3N E, N+2 F)
///
/// Arcs and circles are faceted: each is followed along its curve at
/// `segments` chords per full turn (or at the count its own radius needs to
/// keep every chord within `chordTolerance`, when that is positive), so the
/// volume converges to the exact one from below.  Every face is planar and
/// carries the surface its loop lies on; the lateral facets of an arc record
/// the cylinder they approximate on `topo::Face::analyticSurface` (for an
/// extrusion along the sketch normal), and each chord of an arc records its
/// circle on `topo::Edge::analyticCurve`.
///
/// All faces receive TopologyIDs and NURBS surface bindings.
class Extrude {
public:
    /// Chords per full turn of an arc or circle in the profile.
    static constexpr int kDefaultSegments = 32;

    /// Extrude a 2D profile into a 3D solid.
    ///
    /// @param profile    Draft entities forming a closed loop on the sketch plane.
    /// @param plane      The 2D sketch plane (provides localToWorld transform).
    /// @param direction  Extrusion direction (unit vector, typically plane.normal()).
    /// @param distance   Extrusion distance (positive = along direction).
    /// @param featureID  Base name for TopologyID generation (e.g. "extrude_1").
    /// @param segments   Chords per full turn of profile arcs (>= 3).
    /// @param chordTolerance  When positive, overrides @p segments per arc.
    /// @param reason     When given, receives why the extrusion failed.
    /// @param naming     How the side faces and edges are named (see
    ///                   NamingScheme): by position, as before persistent
    ///                   naming, or from the sketch entities they come from.
    ///                   Under Stable naming the solid is exactAndBridge()'s
    ///                   faceted body: for one loop, master's own prism as its
    ///                   Stable path built and named it (Rulings 44 and 45);
    ///                   for several (master's Booleans), the exact faces cut
    ///                   into facets, each named for the exact face it lies on
    ///                   (`<face>/facet:<k>`), a plate's holes holes in its
    ///                   caps, not cut by a Boolean (Ruling 23). The other
    ///                   schemes build master's faceted solid as before.
    /// @return The extruded solid, or nullptr if the profile is invalid (or,
    ///         under Stable naming, its exact form cannot be built or cut into
    ///         facets: "could not be built exactly: <why>", "its exact form
    ///         could not be cut into facets: <why>").
    static std::unique_ptr<topo::Solid> execute(
        const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
        const draft::SketchPlane& plane, const math::Vec3& direction, double distance,
        const std::string& featureID, int segments = kDefaultSegments, double chordTolerance = 0.0,
        std::string* reason = nullptr, NamingScheme naming = NamingScheme::Positional);

    /// The extrusion built exactly (stage 3), from whole faces carrying exact geometry
    /// (topo::Face::exactSurface, pcurves, topo::Edge::exactCurve) and no NURBS carrier: one face
    /// for each curve of the profile, a plane for a line, and for an arc or a circle a cylinder
    /// when it is swept along the sketch's normal (within the model's angular resolution), a NURBS
    /// extrusion (NurbsSurface::makeExtrusion) along any other direction. The caps are planes, a
    /// hole's loop an inner loop of each; each region of the profile is a shell of its own, an
    /// island inside a hole among them. Nothing is a Boolean.
    ///
    /// Its faces have master's Stable logical names: `<featureID>/cap_bottom` (at the sketch),
    /// `<featureID>/cap_top` and `<featureID>/side:<entity>` (ProfileValidationResult's
    /// edgeSources), a hole's sides `<featureID>~hole<k>/side:<entity>` (k counted through the
    /// regions) and the faces of a region after the first `<featureID>~region<r>/...`. Its edges
    /// are named after them (model::nameEdgesLogically). Its vertices are where master's faceted
    /// extrude put each loop's corners; where the sketch's curves miss one (by no more than the
    /// profile's join tolerance), its vertices and the edge along the offset there carry the gap
    /// as their tolerance. A single loop's caps run from the corners master's prism's loops were
    /// read from, where those are corners: its rims start where master's did, so their chords are
    /// numbered from master's start (model::nameAsMastersNamed).
    ///
    /// Its names are not exactAndBridge().exact's (the final review's K M5): there, an exact seam
    /// (a circle's line at its start, a single loop's) is renamed after master's edge at its first
    /// chord (model::nameAsMastersNamed; Rulings 18, 45 and 51); here it keeps the name
    /// nameEdgesLogically gives it. SheetMetalFeature builds its flange from exact() and names its
    /// faces and edges its own way (Ruling 28); ExtrudeFeature and Extrude::execute use
    /// exactAndBridge(). A caller pairs a solid with names from the same one.
    ///
    /// @return nullptr, with @p reason, where master refuses the profile, the distance or the
    ///         direction (in master's words), or with "could not be built exactly: <why>" where
    ///         only the exact construction cannot build it.
    static std::unique_ptr<topo::Solid> exact(
        const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
        const draft::SketchPlane& plane, const math::Vec3& direction, double distance,
        const std::string& featureID, std::string* reason = nullptr);

    /// Master's own faceted extrusion of a profile of one loop, its prism as its Stable path built
    /// and named it (Ruling 44: the faceted body of a converted feature whose master construction
    /// was one construction). Null, with @p reason, where master refuses it, or for a profile of
    /// several loops, which master built with Booleans.
    static std::unique_ptr<topo::Solid> mastersSolid(
        const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
        const draft::SketchPlane& plane, const math::Vec3& direction, double distance,
        const std::string& featureID, int segments = kDefaultSegments, double chordTolerance = 0.0,
        std::string* reason = nullptr);

    /// exact()'s solid, its seams named after master's, and its faceted body, what
    /// Extrude::execute gives under Stable naming.
    using ExactAndBridge = model::ExactAndBridge;

    /// The extrusion built exactly and its faceted body (model::buildWithBridge).
    /// - A profile of one loop, which master's prism built: master's own prism, as its Stable
    ///   path built and named it, numbers and all, so a saved name binds where it bound and a
    ///   Boolean after it numbers as on master (Rulings 44 and 45); the exact solid's seams (a
    ///   circle's line at its start) are named after master's edge at their first chord, which
    ///   keeps master's name, the chords after it `<seam>/chord:<k>` (model::nameAsMastersNamed;
    ///   Rulings 18 and 51).
    /// - A profile of several loops, which master made with Booleans: the exact faces cut into
    ///   facets (model::facetExact at {segments, chordTolerance}, its edges named by
    ///   model::nameBridgeEdges), whose numbers are the cut's own (Ruling 23).
    /// Both null, with @p reason as exact() and execute() give it, where either cannot be made.
    static ExactAndBridge exactAndBridge(
        const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
        const draft::SketchPlane& plane, const math::Vec3& direction, double distance,
        const std::string& featureID, int segments = kDefaultSegments, double chordTolerance = 0.0,
        std::string* reason = nullptr);
};

}  // namespace hz::model
