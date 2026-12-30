#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "horizon/constraint/ConstraintSystem.h"
#include "horizon/document/ConfigurationTable.h"
#include "horizon/document/ExpressionEngine.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/ParameterRegistry.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftDocument.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/Layer.h"
#include "horizon/math/Units.h"

namespace hz::geo {
struct MeshData;
}  // namespace hz::geo

namespace hz::doc {

class FormerNames;

class UndoStack;

/// Kind of content a Document represents.
///
/// Drawing  — 2D drafting document (.hcad, .dxf)
/// Part     — parametric 3D part: sketches + feature tree (.hzpart)
/// Assembly — component references + mates (.hzasm); see AssemblyDocument
enum class DocumentType {
    Drawing,
    Part,
    Assembly,
};

/// Central document model for Horizon CAD.
/// Owns the DraftDocument (entity storage) and UndoStack.
class Document {
public:
    Document();
    ~Document();

    // --- Entity operations ---

    uint64_t addEntity(std::shared_ptr<draft::DraftEntity> entity);
    std::shared_ptr<draft::DraftEntity> removeEntity(uint64_t id);
    void clear();

    // --- Accessors ---

    const draft::DraftDocument& draftDocument() const { return m_draftDoc; }
    draft::DraftDocument& draftDocument() { return m_draftDoc; }

    UndoStack& undoStack();
    const UndoStack& undoStack() const;

    draft::LayerManager& layerManager() { return m_layerManager; }
    const draft::LayerManager& layerManager() const { return m_layerManager; }

    cstr::ConstraintSystem& constraintSystem() { return m_constraintSystem; }
    const cstr::ConstraintSystem& constraintSystem() const { return m_constraintSystem; }

    ParameterRegistry& parameterRegistry() { return m_parameterRegistry; }
    const ParameterRegistry& parameterRegistry() const { return m_parameterRegistry; }

    // --- Configurations (Phase 156) ---

    /// Its design table: configurations laid over its variables.
    ConfigurationTable& configurations() { return m_configurations; }
    const ConfigurationTable& configurations() const { return m_configurations; }

    /// Its variables as the part is built: its own, with the active
    /// configuration's laid over them.
    std::map<std::string, std::string> effectiveDefinitions() const;
    /// Those worked out (see ParameterRegistry::quantities).
    std::map<std::string, math::Quantity> variables(
        std::map<std::string, std::string>* errors = nullptr) const;
    /// Their values as constraints read them, in the model's units.
    std::map<std::string, double> variableValues() const;
    /// Those as the constraint solver asks for them, by name: taken now, and
    /// kept by the command that solves. NaN for a name it has not (one that
    /// is gone, or that the active configuration cannot work out), so the
    /// solver leaves that constraint's value as it is.
    std::function<double(const std::string&)> variableResolver() const;

    ExpressionEngine& expressionEngine() { return m_parameterRegistry.engine(); }
    const ExpressionEngine& expressionEngine() const { return m_parameterRegistry.engine(); }

    // --- Sketch management ---

    void addSketch(std::shared_ptr<Sketch> sketch);
    /// Take the sketch out of the document. If it was being edited, editing
    /// stops.
    std::shared_ptr<Sketch> removeSketch(uint64_t sketchId);
    const std::vector<std::shared_ptr<Sketch>>& sketches() const { return m_sketches; }
    std::vector<std::shared_ptr<Sketch>>& sketches() { return m_sketches; }
    /// The sketch with @p sketchId, or null.
    std::shared_ptr<Sketch> findSketch(uint64_t sketchId) const;

    // --- The drawing being edited ---

    /// Edit @p sketch (one of sketches()): activeDrawing() and
    /// activeConstraints() become its own. Null stops editing. Editing is a
    /// mode of the window, not a change to the document: it is not undone.
    void editSketch(std::shared_ptr<Sketch> sketch);
    /// The sketch being edited, or null.
    const std::shared_ptr<Sketch>& editedSketch() const { return m_editedSketch; }

    /// What the drawing tools draw into and edit: the sketch being edited, in
    /// its plane's coordinates, or else the top-level drawing. File formats,
    /// plotting and export use draftDocument(), the top level, whatever is
    /// being edited.
    draft::DraftDocument& activeDrawing() {
        return m_editedSketch ? m_editedSketch->drawing() : m_draftDoc;
    }
    const draft::DraftDocument& activeDrawing() const {
        return m_editedSketch ? m_editedSketch->drawing() : m_draftDoc;
    }
    /// Every drawing of the document: the top level, then each sketch's.
    /// What they share (the layers) is changed in all of them.
    std::vector<draft::DraftDocument*> drawings();

    /// The constraints of activeDrawing().
    cstr::ConstraintSystem& activeConstraints() {
        return m_editedSketch ? m_editedSketch->constraintSystem() : m_constraintSystem;
    }
    const cstr::ConstraintSystem& activeConstraints() const {
        return m_editedSketch ? m_editedSketch->constraintSystem() : m_constraintSystem;
    }

    // --- Feature tree (parametric history) ---

    FeatureTree& featureTree() { return m_featureTree; }
    const FeatureTree& featureTree() const { return m_featureTree; }

    // --- Built model (result of replaying the feature tree) ---

    /// Rebuild the solid by replaying the feature tree.
    /// Stores the result (and failure diagnostics) on the document.
    /// Returns true when no feature failed. An empty tree succeeds
    /// with a null solid. The part's exact counterpart as @p options says,
    /// the document's own reused (exactCounterpart()).
    bool rebuildModel(const BuildOptions& options = {});

    /// Each feature's parameter expressions worked out against the
    /// document's variables, and its parameters set to them (Phase 155).
    /// One that cannot be (a missing variable, a length where an angle
    /// goes) is its feature's expressionError, where the build fails.
    void applyExpressions();

    /// The part built, its expressions first worked out: what
    /// rebuildModel() applies, and a worker builds from a snapshot. With
    /// @p options naming no counterpart to reuse, the document's own
    /// (exactCounterpart()) is: a worker's copy has none, and is given its
    /// document's.
    BuildResult buildWithDiagnostics(BuildControl* control = nullptr, BuildOptions options = {});

    /// Take the result of a build made elsewhere (a worker's, from a
    /// snapshot of this document), as rebuildModel() takes its own. A
    /// cancelled build leaves the model as it was. Returns true when no
    /// feature failed.
    bool applyBuild(BuildResult result);

    /// Reads the names files of before format 33 keep of this part, a mate's or a sheet's, as it
    /// was last built (hz::doc::readFormerName).
    FormerNames formerNames() const;

    /// The solid produced by the last rebuildModel() call (may be null).
    const topo::Solid* solid() const { return m_solid.get(); }
    topo::Solid* solid() { return m_solid.get(); }

    /// The part's exact counterpart from the last build (BuildResult::exact):
    /// the part built exactly, beside solid(), its faceted copy, while every
    /// feature that has made it is exact: its imported bodies as read, what it
    /// is extruded and revolved from, and their joins, cuts and holes. Null
    /// when it has none.
    const topo::Solid* exactSolid() const;
    /// exactSolid(), shared: for a reader on another thread (a measurement on
    /// a worker), which keeps it while the part is rebuilt or closed. It is
    /// never changed once made. Null with exactSolid().
    std::shared_ptr<const topo::Solid> sharedExactSolid() const;
    /// Its mesh, made once by its build at its display tolerance
    /// (model::SolidTessellator::displayTolerance), as the display draws it:
    /// what the display draws, and anything else that shows the part, without
    /// meshing it again. Null with exactSolid().
    std::shared_ptr<const geo::MeshData> exactMesh() const;
    /// The solid the part is shown, measured and exported as: its exact
    /// counterpart where it has one (exactSolid()), else solid(), its faceted
    /// copy. Every feature, Boolean and reader of ideal labels works on
    /// solid() whatever this is. Null without a solid.
    const topo::Solid* exactOrFacetedSolid() const {
        return exactSolid() != nullptr ? exactSolid() : solid();
    }
    /// How many bodies the part has, as Combine Bodies counts them
    /// (doc::BooleanFeature): a body that a cut has left in pieces is one, and
    /// a cavity is none. 0 without a solid.
    std::size_t bodyCount() const;
    /// The mesh the part is shown with: its exact counterpart's (exactMesh()),
    /// made by its build; else solid() tessellated now at its display
    /// tolerance (model::SolidTessellator::displayTolerance). Null without a
    /// solid.
    std::shared_ptr<const geo::MeshData> exactOrFacetedMesh() const;
    /// Why the part has no exact counterpart where its bodies would give it
    /// one, or that an import in it is in flat faces, as a kind, which the
    /// window says in its own words; None otherwise.
    ExactNoteKind exactNoteKind() const;
    /// The note's detail, the technical reason (a face and why it could not
    /// be meshed, or the two volumes that disagree), for a tooltip or a log;
    /// the kind is said apart (exactNoteKind). Empty with None.
    const std::string& exactNote() const;
    /// The last counterpart a build made, shown or not (a feature that works
    /// on facets hides it, and its undo shows it again): what the
    /// next build of this document, or of a copy of it, reuses while the exact
    /// part it was made from is the part's still (BuildOptions::previous).
    const std::shared_ptr<const ExactCounterpart>& exactCounterpart() const { return m_exactKept; }
    /// Forget the exact counterpart, shown and kept: for a document read in
    /// place of what it held, whose imports' names may be the old ones'.
    void forgetExactCounterpart() {
        m_exact.reset();
        m_exactKept.reset();
    }

    /// Take ownership of the built solid (e.g. loaded from a cache): a new
    /// solid, counted as a build. It has no exact counterpart.
    void setSolid(std::unique_ptr<topo::Solid> solid) {
        m_solid = std::move(solid);
        m_exact.reset();
        m_bodies = 0;
        ++m_builds;
    }

    /// How many builds have been applied (rebuildModel or applyBuild, not
    /// cancelled): what is made from the solid, its mesh, knows it is new.
    std::uint64_t builds() const { return m_builds; }
    /// This document object, unique in the process: two reads of one file
    /// are two serials, where their build counts may be equal. With
    /// builds(), it says which solid a mesh was made from.
    std::uint64_t serial() const { return m_serial; }
    /// Failure message from the last rebuildModel() call (empty on success).
    const std::string& lastBuildMessage() const { return m_lastBuildMessage; }

    /// Index of the feature that failed in the last rebuild (-1 = none).
    int failedFeatureIndex() const { return m_failedFeatureIndex; }

    /// How many edges the fillet or chamfer named @p feature (Feature::featureID()) blended beside
    /// those it was given, in the last build: they carry on smoothly from them. 0 for any other.
    std::size_t edgesFollowed(const std::string& feature) const;

    /// Whether the model has not been built since the feature tree last
    /// changed. A build that failed counts: its partial solid and its failure
    /// stand until the tree changes, rather than being built again.
    bool needsBuild() const {
        return m_featureTree.featureCount() > 0 &&
               (!m_built || m_builtRevision != m_featureTree.revision());
    }

    // --- Document type ---

    DocumentType type() const { return m_type; }
    void setType(DocumentType type) { m_type = type; }

    // --- Dirty tracking ---

    /// True when the document differs from what was last saved (or loaded):
    /// either the undo stack has moved away from its clean state, or a change
    /// that is not an undoable command was marked with setDirty(true).
    bool isDirty() const;

    /// setDirty(false) records the current state as saved — it also marks the
    /// undo stack clean, so undoing past this point makes the document
    /// modified again. setDirty(true) marks a change made outside the undo
    /// stack; it stays set until the next setDirty(false).
    void setDirty(bool dirty);

    /// Whether a change outside the undo stack is marked (setDirty(true), or
    /// an entity added or removed directly), the undo stack's state aside.
    bool changedOutsideUndo() const { return m_dirty; }
    /// Put that mark back as it was, the undo stack's saved state untouched:
    /// around a change that leaves the document as saved (a drawing sheet
    /// drawn again from its part), which may run inside an undo or redo,
    /// where setDirty() would move the saved state.
    void restoreChangedOutsideUndo(bool changed) { m_dirty = changed; }

    /// Called whenever the modified state may have changed: after every undo
    /// stack change and every setDirty() call. Replaces the undo stack's own
    /// change callback.
    void setChangeCallback(std::function<void()> callback);

    // --- File path ---

    const std::string& filePath() const { return m_filePath; }
    void setFilePath(const std::string& path) { m_filePath = path; }

    // --- Read in part ---

    /// What of its file was left out when it was read, each item with why
    /// ("entity 7 (spline): ..."); empty when it was read whole. Written
    /// over that file, it would lose them: the window saves a document read
    /// in part only where its user chooses, and it is whole from then on.
    const std::vector<std::string>& leftOut() const { return m_leftOut; }
    void setLeftOut(std::vector<std::string> items) { m_leftOut = std::move(items); }
    bool readInPart() const { return !m_leftOut.empty(); }

    // --- Migrated (stage 3) ---

    /// Read from a part of an older format whose blends were cut from facets (of 32 or older, with
    /// its Booleans done on them; of 31 or older, built from them altogether), and migrated to
    /// today's exact build as it was read (io::migrateToExact). Its first build applied is its
    /// first wholly exact one: one that fails (a feature on a reference its migration kept, which
    /// the exact build does not have, or a blend it refuses) is left out of it (leftOut), "after
    /// the exact rebuild: <why>", once, and it is read in part; so is each reference the build
    /// could not carry over (BuildResult::notCarried). Not saved, nor copied with it: a copy, of
    /// today's format, is not migrated, and keeps which names are still from before
    /// (Feature::namesGiven).
    bool migrated() const { return m_migrated; }
    /// How the line its first exact build's failure is left out with begins (leftOut), the
    /// build's message after it.
    static constexpr const char* kFirstBuildFailed = "after the exact rebuild: ";
    /// Mark it migrated once its features are read: its next build applied is its first exact
    /// one, when it has features to build.
    void setMigrated(bool migrated) {
        m_migrated = migrated;
        m_firstBuildPending = migrated && m_featureTree.featureCount() > 0;
    }
    /// Migrated, and its first exact build not yet applied: what that build fails on is still to
    /// be said.
    bool firstBuildPending() const { return m_firstBuildPending; }

    // --- Unit (Phase 154) ---

    /// The unit its lengths are shown and typed in, saved with it. The model
    /// is in millimetres whatever it is.
    math::LengthUnit lengthUnit() const { return m_lengthUnit; }
    void setLengthUnit(math::LengthUnit unit) { m_lengthUnit = unit; }

private:
    /// Takes the names of before format 33 that a build read, and reads those of sketches no
    /// feature is made from.
    void readFormerNames(const BuildResult& result);

    draft::DraftDocument m_draftDoc;
    draft::LayerManager m_layerManager;
    cstr::ConstraintSystem m_constraintSystem;
    ParameterRegistry m_parameterRegistry;
    ConfigurationTable m_configurations;
    std::unique_ptr<UndoStack> m_undoStack;
    bool m_dirty = false;
    std::function<void()> m_onChange;
    std::string m_filePath;
    std::vector<std::string> m_leftOut;
    bool m_migrated = false;
    PartMet m_met;                     ///< BuildResult::met
    bool m_firstBuildPending = false;  ///< its first exact build not yet applied
    std::vector<std::shared_ptr<Sketch>> m_sketches;
    std::shared_ptr<Sketch> m_editedSketch;
    FeatureTree m_featureTree;
    std::unique_ptr<topo::Solid> m_solid;
    std::size_t m_bodies = 0;  ///< of an exact part, as the last build has it (BuildResult::bodies)
    std::shared_ptr<const ExactCounterpart> m_exact;      ///< shown: the last build's
    std::shared_ptr<const ExactCounterpart> m_exactKept;  ///< kept: the last one made
    std::string m_lastBuildMessage;
    int m_failedFeatureIndex = -1;
    std::map<std::string, std::vector<std::string>> m_followed;  ///< BuildResult::followed
    std::uint64_t m_builds = 0;
    std::uint64_t m_serial = 0;
    bool m_built = false;          ///< a build has been applied...
    uint64_t m_builtRevision = 0;  ///< ...for this revision of the feature tree
    DocumentType m_type = DocumentType::Drawing;
    math::LengthUnit m_lengthUnit = math::LengthUnit::Millimetre;
};

}  // namespace hz::doc
