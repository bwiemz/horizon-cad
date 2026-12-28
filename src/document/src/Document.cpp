#include "horizon/document/Document.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>

#include "ExactCounterpart.h"
#include "horizon/document/Commands.h"
#include "horizon/document/FormerNames.h"
#include "horizon/document/UndoStack.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/math/Expression.h"
#include "horizon/math/Quantity.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/SolidTessellator.h"

namespace hz::doc {

namespace {
std::atomic<std::uint64_t> g_nextSerial{1};

/// Add to @p removal each of @p constraints that names an entity @p drawing
/// does not have.
void removeOrphans(const draft::DraftDocument& drawing, cstr::ConstraintSystem& constraints,
                   CompositeCommand& removal) {
    for (const auto& constraint : constraints.constraints()) {
        for (const uint64_t id : constraint->referencedEntityIds()) {
            if (drawing.findEntity(id) == nullptr) {
                removal.addCommand(
                    std::make_unique<RemoveConstraintCommand>(constraints, constraint->id()));
                break;
            }
        }
    }
}
}  // namespace

Document::Document()
    : m_undoStack(std::make_unique<UndoStack>()),
      m_serial(g_nextSerial.fetch_add(1, std::memory_order_relaxed)) {
    // Whatever takes an entity away (Trim, Cut, Break, Fillet, Create Block
    // and the rest, as Delete does) takes its constraints with it, in the
    // same step, and undo brings them back. Left behind, they named what
    // was gone, and the next solve stopped there, part way through a Move.
    m_undoStack->setFollowUp([this]() -> std::unique_ptr<Command> {
        auto removal = std::make_unique<CompositeCommand>("Remove Constraints");
        removeOrphans(m_draftDoc, m_constraintSystem, *removal);
        for (const auto& sketch : m_sketches) {
            removeOrphans(sketch->drawing(), sketch->constraintSystem(), *removal);
        }
        if (removal->empty()) return nullptr;
        return removal;
    });
}

Document::~Document() = default;

uint64_t Document::addEntity(std::shared_ptr<draft::DraftEntity> entity) {
    if (!entity) return 0;
    uint64_t id = entity->id();
    m_draftDoc.addEntity(std::move(entity));
    m_dirty = true;
    return id;
}

std::shared_ptr<draft::DraftEntity> Document::removeEntity(uint64_t id) {
    const auto& entities = m_draftDoc.entities();
    std::shared_ptr<draft::DraftEntity> found;
    for (const auto& e : entities) {
        if (e->id() == id) {
            found = e;
            break;
        }
    }
    m_draftDoc.removeEntity(id);
    m_dirty = true;
    return found;
}

bool Document::isDirty() const {
    return m_dirty || !m_undoStack->isClean();
}

void Document::setDirty(bool dirty) {
    m_dirty = dirty;
    if (!dirty)
        m_undoStack->setClean();  // notifies through the undo stack
    else if (m_onChange)
        m_onChange();
}

void Document::setChangeCallback(std::function<void()> callback) {
    m_onChange = std::move(callback);
    if (m_onChange) {
        m_undoStack->setChangeCallback([this] { m_onChange(); });
    } else {
        m_undoStack->setChangeCallback(nullptr);
    }
}

void Document::clear() {
    m_draftDoc.clear();
    m_layerManager.clear();
    m_constraintSystem.clear();
    m_parameterRegistry.clear();
    m_configurations = {};
    m_undoStack->clear();
    m_dirty = false;
    m_filePath.clear();
    m_leftOut.clear();
    m_migrated = false;
    m_firstBuildPending = false;
    m_met = {};
    m_lengthUnit = math::LengthUnit::Millimetre;

    m_editedSketch.reset();
    m_sketches.clear();

    m_featureTree.clear();
    m_solid.reset();
    m_bodies = 0;
    m_exact.reset();
    m_exactKept.reset();
    m_lastBuildMessage.clear();
    m_failedFeatureIndex = -1;
    m_followed.clear();
    m_built = false;
}

bool Document::rebuildModel(const BuildOptions& options) {
    return applyBuild(buildWithDiagnostics(nullptr, options));
}

BuildResult Document::buildWithDiagnostics(BuildControl* control, BuildOptions options) {
    applyExpressions();
    if (!options.previous) options.previous = m_exactKept;
    return m_featureTree.buildWithDiagnostics(control, options);
}

const topo::Solid* Document::exactSolid() const {
    return m_exact ? m_exact->solid.get() : nullptr;
}

std::shared_ptr<const topo::Solid> Document::sharedExactSolid() const {
    return m_exact ? m_exact->solid : nullptr;
}

std::size_t Document::bodyCount() const {
    if (m_solid == nullptr) return 0;
    return m_bodies > 0 ? m_bodies : model::Pattern::separate(*m_solid).size();
}

std::shared_ptr<const geo::MeshData> Document::exactMesh() const {
    return m_exact ? m_exact->mesh : nullptr;
}

std::shared_ptr<const geo::MeshData> Document::exactOrFacetedMesh() const {
    if (auto mesh = exactMesh()) return mesh;
    if (m_solid == nullptr) return nullptr;
    return std::make_shared<const geo::MeshData>(model::SolidTessellator::tessellate(*m_solid));
}

ExactNoteKind Document::exactNoteKind() const {
    return m_exact ? m_exact->noteKind : ExactNoteKind::None;
}

const std::string& Document::exactNote() const {
    static const std::string kNone;
    return m_exact ? m_exact->note : kNone;
}

std::map<std::string, std::string> Document::effectiveDefinitions() const {
    return m_configurations.overlay(m_parameterRegistry.definitions(), m_configurations.active());
}

std::map<std::string, math::Quantity> Document::variables(
    std::map<std::string, std::string>* errors) const {
    if (m_configurations.active().empty()) return m_parameterRegistry.quantities(errors);
    ParameterRegistry laid;
    laid.setDefinitions(effectiveDefinitions());
    return laid.quantities(errors);
}

std::map<std::string, double> Document::variableValues() const {
    std::map<std::string, double> values;
    for (const auto& [name, quantity] : variables()) values[name] = quantity.value;
    return values;
}

std::function<double(const std::string&)> Document::variableResolver() const {
    return [values = variableValues()](const std::string& name) {
        const auto found = values.find(name);
        return found != values.end() ? found->second : std::numeric_limits<double>::quiet_NaN();
    };
}

void Document::applyExpressions() {
    std::map<std::string, math::Quantity> variables;
    bool worked = false;  // worked out once, if any feature has an expression
    for (size_t index = 0; index < m_featureTree.featureCount(); ++index) {
        Feature* feature = m_featureTree.feature(index);
        if (feature == nullptr) continue;
        if (feature->parameterExpressions().empty()) {
            feature->setExpressionError({});
            continue;
        }
        if (!worked) {
            variables = this->variables();
            worked = true;
        }
        std::string error;
        for (const auto& [name, text] : feature->parameterExpressions()) {
            std::string why;
            const auto expression = math::Expression::parse(text);
            const auto q =
                expression ? math::evaluateQuantity(*expression, variables, &why) : std::nullopt;
            if (!expression) why = "it is not an expression";
            std::optional<double> value;
            if (q) {
                switch (feature->parameterKind(name)) {
                    case Feature::ParameterKind::Length:
                        if (q->length == 1 && q->angle == 0)
                            value = q->value;
                        else
                            why = "it gives " + math::measureName(*q) + ", not a length";
                        break;
                    case Feature::ParameterKind::Angle:
                        if (q->length == 0 && q->angle == 1)
                            value = q->value;
                        else
                            why = "it gives " + math::measureName(*q) + ", not an angle";
                        break;
                    case Feature::ParameterKind::Count:
                    case Feature::ParameterKind::Choice:
                        if (q->pure())
                            value = std::round(q->value);
                        else
                            why = "it gives " + math::measureName(*q) + ", not a number";
                        break;
                    case Feature::ParameterKind::Number:
                        if (q->pure())
                            value = q->value;
                        else
                            why = "it gives " + math::measureName(*q) + ", not a number";
                        break;
                }
            }
            // An expression can make a value with no size (1 / 0, 0 / 0),
            // which no feature can be built at.
            if (value && !std::isfinite(*value)) {
                why = "it is not a finite number";
                value.reset();
            }
            if (value && !feature->setParameter(name, *value)) {
                why = "the feature cannot take " + std::to_string(*value);
                value.reset();
            }
            if (!value && error.empty()) {
                error = "its " + name + ", " + text + ", cannot be worked out: " + why;
            }
        }
        feature->setExpressionError(std::move(error));
    }
}

std::size_t Document::edgesFollowed(const std::string& feature) const {
    const auto found = m_followed.find(feature);
    return found == m_followed.end() ? 0 : found->second.size();
}

bool Document::applyBuild(BuildResult result) {
    if (result.cancelled) return m_failedFeatureIndex < 0;
    ++m_builds;
    m_solid = std::move(result.solid);
    m_bodies = result.bodies;
    m_exact = std::move(result.exact);
    if (m_exact) m_exactKept = m_exact;
    m_met = result.met;
    m_lastBuildMessage = result.failureMessage;
    m_failedFeatureIndex = result.failedFeatureIndex;
    m_followed = std::move(result.followed);
    m_built = true;
    m_builtRevision = m_featureTree.revision();
    readFormerNames(result);
    // A migrated part's first exact build that fails: what it fails on is a reference no longer
    // found, said once with what its reading left out (spec: Migration).
    if (std::exchange(m_firstBuildPending, false) && m_failedFeatureIndex >= 0) {
        m_leftOut.push_back(kFirstBuildFailed + m_lastBuildMessage);
    }
    // Each sketch where the build placed it on its face (Phase 157): for a
    // build of a copy, the copy's were placed, not these.
    for (const auto& [id, plane] : result.placements) {
        if (const auto sketch = findSketch(id)) sketch->setPlaced(plane);
    }
    // And the edges projected into it, as the build drew them again.
    for (const auto& [id, projected] : result.projections) {
        const auto sketch = findSketch(id);
        if (!sketch) continue;
        for (const auto& again : projected) {
            if (sketch->drawing().sharedEntity(again->id()) != again) {
                sketch->drawing().replaceEntity(again->id(), again);
            }
        }
    }
    return m_failedFeatureIndex < 0;
}

FormerNames Document::formerNames() const {
    std::vector<const Feature*> features;
    std::vector<const Feature*> built;
    features.reserve(m_featureTree.featureCount());
    const int last = m_featureTree.rollbackIndex();
    for (std::size_t i = 0; i < m_featureTree.featureCount(); ++i) {
        const Feature* feature = m_featureTree.feature(i);
        features.push_back(feature);
        const int at = static_cast<int>(i);
        if (!feature->isSuppressed() && (last < 0 || at <= last) &&
            (m_failedFeatureIndex < 0 || at < m_failedFeatureIndex)) {
            built.push_back(feature);
        }
    }
    return {m_met, std::move(features), m_featureTree.changedSince(built)};
}

void Document::readFormerNames(const BuildResult& result) {
    // As the build read them, which for a build of a copy were the copy's; a build of the document
    // itself has kept them already.
    for (const NamesRead& names : result.names) {
        if (names.feature.empty()) {
            const auto sketch = findSketch(names.sketch);
            if (sketch && sketch->formerNames()) names.applyTo(*sketch);
            continue;
        }
        for (std::size_t i = 0; i < m_featureTree.featureCount(); ++i) {
            Feature& feature = *m_featureTree.feature(i);
            if (feature.featureID() == names.feature && feature.formerNames()) {
                names.applyTo(feature);
            }
        }
    }
    m_leftOut.insert(m_leftOut.end(), result.notCarried.begin(), result.notCarried.end());
    // A sketch no feature is made from is placed by no build: read of the whole part, once it is
    // built whole.
    if (m_failedFeatureIndex >= 0 || m_featureTree.rollbackIndex() >= 0 || m_solid == nullptr) {
        return;
    }
    std::set<const Sketch*> used;
    for (std::size_t i = 0; i < m_featureTree.featureCount(); ++i) {
        for (const auto& sketch : m_featureTree.feature(i)->sketches()) used.insert(sketch.get());
    }
    bool told = true;
    const auto read = [this, &told](const StoredReference& kept) {
        const auto now = readFormerName(*this, kept);
        told = told && now.has_value();
        return now.value_or(FormerNames::Read{kept.name, nullptr});
    };
    for (const auto& sketch : m_sketches) {
        if (!sketch->formerNames() || used.count(sketch.get()) != 0) continue;
        std::vector<std::string> notCarried;
        told = true;
        const NamesRead now =
            readNames(*sketch, ownerName(*sketch), /*used=*/false, read, notCarried);
        if (!told) continue;  // it waits for the feature that is not there now
        now.applyTo(*sketch);
        m_leftOut.insert(m_leftOut.end(), notCarried.begin(), notCarried.end());
    }
}

void Document::addSketch(std::shared_ptr<Sketch> sketch) {
    if (sketch) m_sketches.push_back(std::move(sketch));
}

std::shared_ptr<Sketch> Document::removeSketch(uint64_t sketchId) {
    auto it = std::find_if(m_sketches.begin(), m_sketches.end(),
                           [sketchId](const auto& s) { return s->id() == sketchId; });
    if (it != m_sketches.end()) {
        auto sketch = *it;
        m_sketches.erase(it);
        if (sketch == m_editedSketch) m_editedSketch.reset();
        return sketch;
    }
    return nullptr;
}

std::shared_ptr<Sketch> Document::findSketch(uint64_t sketchId) const {
    for (const auto& sketch : m_sketches) {
        if (sketch->id() == sketchId) return sketch;
    }
    return nullptr;
}

std::vector<draft::DraftDocument*> Document::drawings() {
    std::vector<draft::DraftDocument*> all{&m_draftDoc};
    for (const auto& sketch : m_sketches) all.push_back(&sketch->drawing());
    return all;
}

void Document::editSketch(std::shared_ptr<Sketch> sketch) {
    // Only a sketch of this document: another's would outlive nothing here.
    if (sketch && std::find(m_sketches.begin(), m_sketches.end(), sketch) == m_sketches.end()) {
        sketch.reset();
    }
    m_editedSketch = std::move(sketch);
}

UndoStack& Document::undoStack() {
    return *m_undoStack;
}
const UndoStack& Document::undoStack() const {
    return *m_undoStack;
}

}  // namespace hz::doc
