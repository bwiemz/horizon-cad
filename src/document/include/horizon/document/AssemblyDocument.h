#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/NameAge.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Units.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/topology/TopologyID.h"

namespace hz::doc {

class Document;
class AssemblyDocument;

/// How much of a referenced part is held in memory.
enum class ComponentState {
    Lightweight,  ///< Cached tessellation + transform only.
    Resolved,     ///< Full part document (feature tree) in memory.
};

/// One placed occurrence of a part inside an assembly.
///
/// The part itself lives in its own `.hzpart` file; the instance stores the
/// reference (path relative to the assembly file, or absolute), a placement
/// transform, and per-instance display state. Depending on `state`, either
/// only a cached tessellated mesh is loaded (Lightweight) or the complete
/// part document is available for editing (Resolved).
struct ComponentInstance {
    uint64_t id = 0;
    std::string name;
    std::string partPath;
    math::Mat4 transform = math::Mat4::identity();
    bool suppressed = false;

    ComponentState state = ComponentState::Lightweight;
    /// Display mesh: shared by every instance of the part (DocumentManager).
    std::shared_ptr<const geo::MeshData> cachedMesh;
    std::shared_ptr<Document> resolvedPart;  ///< Non-null when Resolved.
    /// Non-null for a component that is an assembly (Phase 159): that
    /// assembly, read for its components alone, each resolved as this one
    /// is. Rigid here: placed by this component's transform as it was saved.
    std::shared_ptr<AssemblyDocument> resolvedAssembly;
    /// A Resolved subassembly's components gathered into one solid
    /// (AssemblyDocument::drawingSolid, "c<id>/" before each name): what its
    /// parent's mates, interference check and exports take it as.
    std::shared_ptr<const topo::Solid> assemblySolid;

    /// An instance of a component pattern (Phase 161): the pattern (0: it is
    /// none), the component it repeats, and its index there, from 1. It is
    /// placed from that seed, by AssemblyDocument::updatePatterns, never on
    /// its own: it follows the seed, and is left out of the mates' solve.
    uint64_t patternId = 0;
    uint64_t seedId = 0;
    int patternIndex = 0;
    bool isPatternInstance() const { return patternId != 0; }

    /// Its part mirrored in the part's own YZ plane (Phase 162), then placed
    /// by `transform`, which stays rigid: a mirror image of a component at
    /// T in a world plane R is the part mirrored, at R·T·S (S, the part's
    /// own mirror). A part only; a subassembly is not mirrored whole.
    bool mirrored = false;

    /// Whether its file is an assembly (Phase 159): by its extension.
    bool isAssembly() const;
    /// The solid it places: its part's (Document::exactOrFacetedSolid), or a
    /// subassembly's gathered one, mirrored if it is; null when neither is
    /// resolved.
    const topo::Solid* solid() const;
    /// Its part's solid as the part is made, not mirrored.
    const topo::Solid* ownSolid() const;
    /// One part it places: its solid as the part is made (the exact one where
    /// it has one, Document::exactOrFacetedSolid), and where that goes in
    /// the component, before the component's own transform.
    struct Placed {
        const topo::Solid* solid = nullptr;
        math::Mat4 at;
        /// What goes before its names in the component's: "", or, for a part
        /// of a subassembly, "c<id>/" for each assembly down to it.
        std::string within;
        /// The part, whose solid it is. Null for a subassembly known by its
        /// gathered solid alone.
        const Document* document = nullptr;

        /// The part in facets, where `solid` is its exact form; else null.
        const topo::Solid* facets() const;
    };
    /// Each part it places, mirrored if it is: its own part, or those of a
    /// subassembly at every depth, but the ones suppressed there. Empty when
    /// solid() is null.
    std::vector<Placed> parts() const;
    /// The mesh it is drawn with: `cachedMesh`, mirrored if it is. Null
    /// when it has none.
    std::shared_ptr<const geo::MeshData> mesh() const;

    /// The part's own mirror, S: x made -x.
    static math::Mat4 ownMirror();

private:
    // A mirrored component's mesh and solid, made from the part's the first
    // time they are asked for, and again when the part's change. Copies
    // share them. What each was made from is held, not only pointed at: a
    // source freed and another made at its address would otherwise pass
    // for it. The part's solid is known by its document and its build.
    mutable std::shared_ptr<const geo::MeshData> m_mirroredMesh;
    mutable std::shared_ptr<const geo::MeshData> m_mirroredMeshFrom;
    mutable std::shared_ptr<const topo::Solid> m_mirroredSolid;
    mutable std::shared_ptr<const void>
        m_mirroredSolidOwner;  ///< the part, or the subassembly's solid
    mutable std::uint64_t m_mirroredSolidBuild = 0;
};

/// Geometric mate constraint types between component faces (Phase 42).
/// Defined in the modeling layer next to the solver that consumes them.
using MateType = model::MateType;

/// What one side of a mate names on its component (Phase 160).
enum class ReferenceKind {
    Face,   ///< a face, by its (logical) name
    Edge,   ///< an edge, by its whole name (model::wholeEdgeName)
    Datum,  ///< a datum plane, axis or point of the part, by its feature id
};

/// One side of a mate: a face (or, Phase 160, an edge or a datum) on a
/// placed component, referenced by name so the mate survives part rebuilds
/// (genealogy resolution).
struct MateReference {
    uint64_t componentId = 0;
    topo::TopologyID faceId;  ///< the name of what it refers to, of its kind
    ReferenceKind kind = ReferenceKind::Face;
    /// When that name was given: one of an older file is read as it is called now once its
    /// component is resolved (AssemblyMates::readFormerNames). It finds nothing until then.
    NameAge named = NameAge::Now;
};

/// A mate constraint between two component faces.
struct Mate {
    uint64_t id = 0;
    MateType type = MateType::Coincident;
    MateReference a;
    MateReference b;     ///< Unused for Fixed.
    double value = 0.0;  ///< Distance (length) or Angle (radians).
    /// Limits (Phase 160), for a Distance or an Angle mate: what it measures
    /// kept between them, free within them (its value then not held).
    std::optional<double> minimum;
    std::optional<double> maximum;
};

/// Two placed components that share material.
struct ComponentInterference {
    uint64_t componentA = 0;
    uint64_t componentB = 0;
    double volume = 0.0;          ///< Shared material, in model units cubed.
    bool volumeResolved = false;  ///< False if the overlap could not be measured.
    /// Why the pair could not be worked out, when it could not, as the
    /// checker said it (model::InterferencePair::problem). Empty otherwise,
    /// and for an overlap the Boolean could not resolve.
    std::string problem;
};

/// The components, @p ids of each of @p solids (placed), that share material:
/// each two once, by all the solids of theirs, and no two solids of one. The
/// volume of two is that of each pair of their solids together. Once
/// @p cancelled is set, the pairs found by then. @p facets gives the facets of
/// one of @p solids by its place, placed as it is (model::InterferenceChecker::
/// Facets): an exact part is checked by them against one that has no other
/// form.
std::vector<ComponentInterference> interferingComponents(
    const std::vector<const topo::Solid*>& solids, const std::vector<uint64_t>& ids,
    const std::atomic<bool>* cancelled = nullptr,
    const std::function<std::unique_ptr<topo::Solid>(std::size_t)>& facets = {});

/// Result of an assembly interference check.
struct InterferenceReport {
    std::vector<ComponentInterference> pairs;
    /// Unsuppressed components that could not take part because their part
    /// is not resolved (or has no solid): the check says nothing about them.
    std::vector<uint64_t> unchecked;
};

/// One step of an exploded view (Phase 161): components moved together along
/// a direction.
struct ExplodeStep {
    std::vector<uint64_t> components;
    math::Vec3 direction = math::Vec3::UnitZ;  ///< unit
    double distance = 0.0;
};

/// A named exploded view (Phase 161): its steps, in order. Shown, each
/// component is drawn moved by every step it is in; it is never placed there:
/// its mates, its file and its drawings keep where it is.
struct ExplodedView {
    uint64_t id = 0;
    std::string name;
    std::vector<ExplodeStep> steps;
};

/// A pattern of components (Phase 161): its seeds repeated along a direction,
/// or about an axis, as a part's pattern repeats its bodies. Its instances
/// are components of their own (ComponentInstance::patternId), so a pick,
/// the interference check, the bill of materials and every export take
/// them as they take any; they are placed from their seeds, and follow them.
struct ComponentPattern {
    enum class Kind { Linear, Circular };
    uint64_t id = 0;
    std::string name;
    Kind kind = Kind::Linear;
    std::vector<uint64_t> seeds;  ///< components, none an instance itself
    /// Linear: the direction along it. Circular: the axis's. Unit.
    math::Vec3 direction = math::Vec3::UnitX;
    math::Vec3 axisPoint;  ///< Circular: a point on the axis
    /// Linear: the distance between instances. Circular: the angle, in
    /// radians.
    double spacing = 10.0;
    /// No more instances than this: a file's count is not taken on trust.
    static constexpr int kMaxCount = 1000;
    int count = 2;             ///< instances, the seeds themselves the first
    std::vector<int> skipped;  ///< instance indices left out, from 1

    /// How instance @p k is moved from where its seed is: in the world.
    math::Mat4 instanceTransform(int k) const;
    bool skips(int k) const;
    /// The positions kept, the seeds' among them.
    int kept() const;
};

/// What an edit to an assembly can change: the components placed, the mates
/// between them, its exploded views and its component patterns. Undo puts
/// one of these back.
struct AssemblyState {
    std::vector<ComponentInstance> components;
    std::vector<Mate> mates;
    std::vector<ExplodedView> views;
    std::vector<ComponentPattern> patterns;
};

/// Assembly document: component instances plus the mates that position them.
///
/// This class provides the structural container plus file-path and dirty
/// bookkeeping matching the conventions of `Document`.
class AssemblyDocument {
public:
    AssemblyDocument() = default;

    // --- Components ---

    /// Add a component instance. Assigns a unique id if none is set.
    /// Returns the instance id.
    uint64_t addComponent(ComponentInstance instance);

    /// Remove a component by id, and the mates that refer to it. Returns
    /// true if found. A pattern's instance is left out of it: its index is
    /// skipped (Phase 161). A seed leaves its patterns, its instances with it.
    bool removeComponent(uint64_t id);

    /// Find a component by id (nullptr if absent).
    ComponentInstance* component(uint64_t id);
    const ComponentInstance* component(uint64_t id) const;

    const std::vector<ComponentInstance>& components() const { return m_components; }
    std::vector<ComponentInstance>& components() { return m_components; }

    // --- Mates ---

    /// Add a mate. Assigns a unique id if none is set. Returns the mate id.
    uint64_t addMate(Mate mate);

    /// Remove a mate by id. Returns true if found.
    bool removeMate(uint64_t id);

    /// Find a mate by id (nullptr if absent).
    Mate* mate(uint64_t id);
    const Mate* mate(uint64_t id) const;

    const std::vector<Mate>& mates() const { return m_mates; }
    std::vector<Mate>& mates() { return m_mates; }

    // --- Component patterns (Phase 161) ---
    /// Add @p pattern (an id given if it has none, or one taken); returns its
    /// id. Its instances are made by updatePatterns, called after: a file's
    /// patterns are all read before any instance is made, or kept.
    uint64_t addPattern(ComponentPattern pattern);
    /// Remove pattern @p id, and its instances; its seeds stay.
    bool removePattern(uint64_t id);
    ComponentPattern* pattern(uint64_t id);
    const ComponentPattern* pattern(uint64_t id) const;
    const std::vector<ComponentPattern>& patterns() const { return m_patterns; }
    /// Make each pattern's instances what it says: each placed from its
    /// seed, its part and suppression the seed's; made for an index or a
    /// seed new to it (named after the seed), removed for one gone. A pattern
    /// with no seed left goes. Called after anything that moves a seed or
    /// changes a pattern. Whether anything changed.
    bool updatePatterns();

    // --- Exploded views (Phase 161) ---
    /// Add @p view (an id given if it has none); returns its id.
    uint64_t addExplodedView(ExplodedView view);
    /// Remove view @p id; the view shown is then none, if it was. Returns
    /// true if it was there.
    bool removeExplodedView(uint64_t id);
    ExplodedView* explodedView(uint64_t id);
    const ExplodedView* explodedView(uint64_t id) const;
    const std::vector<ExplodedView>& explodedViews() const { return m_views; }
    /// The view shown, 0 for none: how the assembly is drawn. Not an edit to
    /// undo, but kept with it.
    uint64_t shownView() const { return m_shownView; }
    /// Show view @p id (0: none, the components where they are). Returns
    /// false for an id that is no view.
    bool setShownView(uint64_t id);
    /// Where @p comp is drawn: where the pose puts it, when one is shown;
    /// else its placement, moved by each step of the shown view it is in.
    math::Mat4 displayTransform(const ComponentInstance& comp) const;

    // --- A pose (motion studies) ---
    /// Draw the components in @p placements (by id) where they say, in place
    /// of their own placements and any exploded view: a motion study's
    /// position, shown. Not an edit, not saved, and not a placement: the
    /// mates, the interference check and every export take the components
    /// where they are. Empty shows them where they are again.
    void setPose(std::map<uint64_t, math::Mat4> placements) { m_pose = std::move(placements); }
    const std::map<uint64_t, math::Mat4>& pose() const { return m_pose; }

    /// Remove all components and mates and reset bookkeeping.
    void clear();

    /// The components, mates, exploded views and patterns as they are now.
    AssemblyState snapshot() const { return {m_components, m_mates, m_views, m_patterns}; }

    /// Put back a snapshot: its components, placements and mates. A
    /// component still present keeps the geometry loaded for it now (mesh,
    /// resolved part), which may be newer than the snapshot's. Leaves the
    /// dirty flag alone: an undo stack that restores snapshots tracks
    /// modification itself.
    void restore(AssemblyState state);

    // --- Analysis ---

    /// Which placed components share material, and how much.  Each resolved,
    /// unsuppressed component's solid is placed by its transform and the set
    /// is run through model::InterferenceChecker.  Components that only touch
    /// (mated faces, tangent cylinders) do not interfere.  Components whose
    /// part is not resolved are listed in @c unchecked rather than silently
    /// passed — resolve them first for a complete answer.
    InterferenceReport findInterference() const;

    /// What an interference check measures: each part an unsuppressed,
    /// resolved component places (one, or a subassembly's several), placed.
    /// Copies — so the measuring can run on a worker thread while the
    /// assembly is edited.
    struct InterferenceInput {
        std::vector<std::unique_ptr<topo::Solid>> placed;
        /// Of each that is exact, its part in facets, placed alike, where another
        /// is not exact; else null.
        std::vector<std::unique_ptr<topo::Solid>> facets;
        std::vector<uint64_t> ids;        ///< the component of each placed solid
        std::vector<uint64_t> unchecked;  ///< components with no solid to check
        /// Faces in all the placed solids, an exact one counted as forty facets: how long the
        /// measuring will take.
        std::size_t faceCount() const;
    };
    InterferenceInput interferenceInput() const;

    /// The unsuppressed components as one solid, for a drawing (Phase 150):
    /// each part placed by its component's transform, its names prefixed
    /// with the component's ("c7/"), so two instances of one part are told
    /// apart, and the bodies gathered, not merged. @p partOf gives a
    /// component's part solid as the part is made (not mirrored: a mirrored
    /// component's is mirrored here, Phase 162); one it gives none for is
    /// left out and listed in @p missing. Null when no component has a
    /// solid.
    std::unique_ptr<topo::Solid> drawingSolid(
        const std::function<const topo::Solid*(const ComponentInstance&)>& partOf,
        std::vector<uint64_t>* missing = nullptr) const;
    /// The same of each component's parts as they are (ComponentInstance::
    /// parts: the exact one where a part has one), named alike: what an
    /// export's triangles are made from. @p only: of that component alone.
    std::unique_ptr<topo::Solid> placedParts(std::vector<uint64_t>* missing = nullptr,
                                             std::optional<uint64_t> only = std::nullopt) const;
    /// @p part placed at @p at (mirrored, faces reversed to face out, where
    /// that mirrors) into @p gathered, @p prefix before each of its names.
    static void appendNamed(topo::Solid& gathered, const topo::Solid& part, const math::Mat4& at,
                            const std::string& prefix);
    /// The prefix drawingSolid() gives the names of component @p id.
    static std::string namePrefix(uint64_t id);
    /// The unsuppressed components as one mesh (Phase 159): each one's mesh
    /// placed by its transform, its faces and edges named as drawingSolid()
    /// names them. What a parent assembly shows of this one, as one of its
    /// components. Null when no component has a mesh.
    std::shared_ptr<geo::MeshData> drawingMesh() const;
    /// Measure @p input: each two components once, by all the parts they
    /// place, and no two parts of one component. Once @p cancelled is set,
    /// measuring stops between pairs, and the report holds only the pairs
    /// measured by then.
    static InterferenceReport measureInterference(const InterferenceInput& input,
                                                  const std::atomic<bool>* cancelled = nullptr);

    // --- Dirty tracking ---

    bool isDirty() const { return m_dirty; }
    void setDirty(bool dirty) { m_dirty = dirty; }

    // --- File path ---

    const std::string& filePath() const { return m_filePath; }
    void setFilePath(const std::string& path) { m_filePath = path; }

    // --- Read in part ---

    /// What of its file was left out when it was read (components, mates,
    /// ...), each with why; empty when it was read whole. As a Document's:
    /// the window does not save it over that file.
    const std::vector<std::string>& leftOut() const { return m_leftOut; }
    void setLeftOut(std::vector<std::string> items) { m_leftOut = std::move(items); }
    bool readInPart() const { return !m_leftOut.empty(); }

    // --- Migrated (stage 3) ---

    /// Read from a file of format 34 or older, when its parts were built from facets, or their
    /// Booleans, blends, shells or drafts made on them: its mates name its parts' faces and edges
    /// as those builds named them (MateReference::named), and are read as the parts are built now
    /// when it is opened (DocumentManager::openAssembly). Not saved.
    bool migrated() const { return m_migrated; }
    void setMigrated(bool migrated) { m_migrated = migrated; }
    /// A migrated one's mates that find nothing in its parts as they are built now, each as
    /// AssemblyMates::unresolved says it (DocumentManager::openAssembly). Said when it opens, but
    /// not left out (Ruling 52, Ruling 41's treatment for sheets): it keeps those mates, and saves
    /// them as they were read, so saving over its file loses nothing. Not saved.
    const std::vector<std::string>& unresolvedMates() const { return m_unresolvedMates; }
    void setUnresolvedMates(std::vector<std::string> mates) {
        m_unresolvedMates = std::move(mates);
    }

    // --- Unit (Phase 154) ---

    /// The unit its lengths are shown and typed in, saved with it.
    math::LengthUnit lengthUnit() const { return m_lengthUnit; }
    void setLengthUnit(math::LengthUnit unit) { m_lengthUnit = unit; }

private:
    std::vector<ComponentInstance> m_components;
    std::vector<Mate> m_mates;
    uint64_t m_nextComponentId = 1;
    uint64_t m_nextMateId = 1;
    std::vector<ExplodedView> m_views;
    std::vector<ComponentPattern> m_patterns;
    uint64_t m_nextPatternId = 1;
    uint64_t m_nextViewId = 1;
    uint64_t m_shownView = 0;
    std::map<uint64_t, math::Mat4> m_pose;  ///< a motion study's position, shown
    bool m_dirty = false;
    std::string m_filePath;
    std::vector<std::string> m_leftOut;
    bool m_migrated = false;
    std::vector<std::string> m_unresolvedMates;
    math::LengthUnit m_lengthUnit = math::LengthUnit::Millimetre;
};

}  // namespace hz::doc
