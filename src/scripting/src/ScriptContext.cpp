#include "horizon/scripting/ScriptContext.h"

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/ModelCommands.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/fileio/DrawingExport.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/ExactBounds.h"
#include "horizon/simulation/HeatTransfer.h"
#include "horizon/simulation/LinearStaticSolver.h"
#include "horizon/simulation/Material.h"
#include "horizon/simulation/ModalSolver.h"
#include "horizon/simulation/SolidMesher.h"

namespace hz::script {

using hz::math::Vec2;
using hz::math::Vec3;

namespace {

/// The box around @p document's part, the bulge of its round faces included; not valid where there
/// is no part.
sim::Aabb boxOf(const doc::Document& document) {
    sim::Aabb box;
    const topo::Solid* solid = document.exactOrFacetedSolid();
    if (solid == nullptr) return box;
    const math::BoundingBox around = model::exact::smallestBoxOf(*solid);
    box.valid = around.isValid();
    if (box.valid) {
        box.min = around.min();
        box.max = around.max();
    }
    return box;
}

/// Why the finite-element analyses cannot run on @p document's part, or "" if
/// they can. They mesh the part's bounding box, so they run only on a part that
/// fills it: its volume must be the box's, to within rounding.
std::string analysisRefusal(const doc::Document& document) {
    const topo::Solid* solid = document.exactOrFacetedSolid();
    if (solid == nullptr) return "there is no solid; add a feature and rebuild";
    const sim::Aabb box = boxOf(document);
    const double boxVolume =
        (box.max.x - box.min.x) * (box.max.y - box.min.y) * (box.max.z - box.min.z);
    if (!box.valid || !(boxVolume > 0.0)) return "the solid has no volume";
    const double volume = model::MassPropertiesCalculator::compute(*solid).volume;
    if (std::abs(volume - boxVolume) > 1e-9 * boxVolume) {
        const int percent = static_cast<int>(std::lround(100.0 * volume / boxVolume));
        return "the analysis meshes the solid's bounding box, so it runs only on an axis-aligned "
               "box; this solid fills " +
               std::to_string(percent) + "% of its box";
    }
    return {};
}

/// A script's edits are undoable, and mark the document modified, like the
/// same edits made in the window.
void addFeature(doc::Document& document, std::unique_ptr<doc::Feature> feature) {
    document.undoStack().push(
        std::make_unique<doc::AddFeatureCommand>(document, std::move(feature)));
}

}  // namespace

ScriptContext::ScriptContext(doc::Document& document) : m_document(document) {}

int ScriptContext::featureCount() const {
    return static_cast<int>(m_document.featureTree().featureCount());
}

int ScriptContext::sketchCount() const {
    return static_cast<int>(m_document.sketches().size());
}

bool ScriptContext::hasSolid() const {
    return m_document.exactOrFacetedSolid() != nullptr;
}

int ScriptContext::solidFaceCount() const {
    const auto* s = m_document.exactOrFacetedSolid();
    return s ? static_cast<int>(s->faceCount()) : -1;
}

int ScriptContext::solidShellCount() const {
    const auto* s = m_document.exactOrFacetedSolid();
    return s ? static_cast<int>(s->shellCount()) : -1;
}

std::string ScriptContext::lastError() const {
    return m_document.lastBuildMessage();
}

int ScriptContext::addRectangleSketch(double w, double h) {
    auto sketch = std::make_shared<doc::Sketch>();
    sketch->addEntity(std::make_shared<draft::DraftLine>(Vec2(0, 0), Vec2(w, 0)));
    sketch->addEntity(std::make_shared<draft::DraftLine>(Vec2(w, 0), Vec2(w, h)));
    sketch->addEntity(std::make_shared<draft::DraftLine>(Vec2(w, h), Vec2(0, h)));
    sketch->addEntity(std::make_shared<draft::DraftLine>(Vec2(0, h), Vec2(0, 0)));
    m_document.undoStack().push(std::make_unique<doc::AddSketchCommand>(m_document, sketch));
    return static_cast<int>(m_document.sketches().size()) - 1;
}

void ScriptContext::addBox(double width, double height, double depth) {
    addFeature(m_document, doc::PrimitiveFeature::makeBox(width, height, depth));
}
void ScriptContext::addCylinder(double radius, double height) {
    addFeature(m_document, doc::PrimitiveFeature::makeCylinder(radius, height));
}
void ScriptContext::addSphere(double radius) {
    addFeature(m_document, doc::PrimitiveFeature::makeSphere(radius));
}
void ScriptContext::addCone(double bottomRadius, double topRadius, double height) {
    addFeature(m_document, doc::PrimitiveFeature::makeCone(bottomRadius, topRadius, height));
}
void ScriptContext::addTorus(double majorRadius, double minorRadius) {
    addFeature(m_document, doc::PrimitiveFeature::makeTorus(majorRadius, minorRadius));
}

bool ScriptContext::addExtrude(int sketchIndex, const Vec3& direction, double distance) {
    if (sketchIndex < 0 || sketchIndex >= static_cast<int>(m_document.sketches().size())) {
        return false;
    }
    auto sketch = m_document.sketches()[static_cast<size_t>(sketchIndex)];
    addFeature(m_document, std::make_unique<doc::ExtrudeFeature>(sketch, direction, distance));
    return true;
}

bool ScriptContext::addLinearPattern(const Vec3& direction, double spacing, int count) {
    if (count < 1) return false;
    addFeature(m_document, doc::PatternFeature::makeLinear(direction, spacing, count));
    return true;
}

void ScriptContext::addDatumPlane(const Vec3& origin, const Vec3& normal, const Vec3& xAxis) {
    addFeature(m_document, doc::DatumFeature::makePlane(model::DatumPlane{origin, normal, xAxis}));
}

void ScriptContext::addDatumAxis(const Vec3& origin, const Vec3& direction) {
    addFeature(m_document, doc::DatumFeature::makeAxis(model::DatumAxis{origin, direction}));
}

void ScriptContext::addDatumPoint(const Vec3& position) {
    addFeature(m_document, doc::DatumFeature::makePoint(model::DatumPoint{position}));
}

model::MassProperties ScriptContext::massProperties(double density) const {
    // As the window measures it: its exact counterpart where it has one.
    const auto* solid = m_document.exactOrFacetedSolid();
    if (!solid) return {};
    const model::Material material{"custom", density};
    return model::MassPropertiesCalculator::compute(*solid, &material);
}

ScriptContext::StaticAnalysisResult ScriptContext::staticAnalysis(double force,
                                                                  double youngsModulus,
                                                                  double poissonRatio, int axis,
                                                                  int resolution) const {
    StaticAnalysisResult out;
    out.error = analysisRefusal(m_document);
    if (!out.error.empty() || axis < 0 || axis > 2 || resolution < 1) return out;

    sim::TetMesh mesh = sim::meshOfBox(boxOf(m_document), resolution, resolution, resolution);
    if (mesh.elements.empty()) return out;

    const sim::Aabb box = boxOf(m_document);
    const double lo = axis == 0 ? box.min.x : (axis == 1 ? box.min.y : box.min.z);
    const double hi = axis == 0 ? box.max.x : (axis == 1 ? box.max.y : box.max.z);

    const auto fixed = sim::nodesOnPlane(mesh, axis, lo);
    const auto loaded = sim::nodesOnPlane(mesh, axis, hi);
    if (fixed.empty() || loaded.empty()) return out;

    sim::ElasticMaterial mat;
    mat.youngsModulus = youngsModulus;
    mat.poissonRatio = poissonRatio;
    mat.density = 1.0;
    if (!mat.isValid()) return out;

    const double per = force / static_cast<double>(loaded.size());
    const Vec3 dir(axis == 0 ? per : 0.0, axis == 1 ? per : 0.0, axis == 2 ? per : 0.0);
    std::vector<sim::NodalLoad> loads;
    for (int n : loaded) loads.push_back(sim::NodalLoad{n, dir});

    const sim::StaticResult r = sim::LinearStaticSolver::solve(mesh, mat, fixed, loads);
    out.converged = r.converged;
    out.maxDisplacement = r.maxDisplacementMagnitude;
    out.maxVonMises = r.maxVonMises;
    return out;
}

ScriptContext::ModalAnalysisResult ScriptContext::modalAnalysis(double youngsModulus,
                                                                double poissonRatio, double density,
                                                                int axis, int numModes,
                                                                int resolution) const {
    ModalAnalysisResult out;
    out.error = analysisRefusal(m_document);
    if (!out.error.empty() || axis < 0 || axis > 2 || numModes < 1 || resolution < 1) return out;

    sim::TetMesh mesh = sim::meshOfBox(boxOf(m_document), resolution, resolution, resolution);
    if (mesh.elements.empty()) return out;

    const sim::Aabb box = boxOf(m_document);
    const double lo = axis == 0 ? box.min.x : (axis == 1 ? box.min.y : box.min.z);
    const auto fixed = sim::nodesOnPlane(mesh, axis, lo);
    if (fixed.empty()) return out;

    sim::ElasticMaterial mat;
    mat.youngsModulus = youngsModulus;
    mat.poissonRatio = poissonRatio;
    mat.density = density;
    if (!mat.isValid() || density <= 0.0) return out;

    const sim::ModalResult r = sim::ModalSolver::solve(mesh, mat, fixed, numModes);
    out.converged = r.converged;
    out.naturalFrequencies = r.naturalFrequencies;
    return out;
}

ScriptContext::ThermalAnalysisResult ScriptContext::thermalAnalysis(double conductivity,
                                                                    double hotTemperature,
                                                                    double coldTemperature,
                                                                    int axis,
                                                                    int resolution) const {
    ThermalAnalysisResult out;
    out.error = analysisRefusal(m_document);
    if (!out.error.empty() || axis < 0 || axis > 2 || resolution < 1 || conductivity <= 0.0) {
        return out;
    }

    sim::TetMesh mesh = sim::meshOfBox(boxOf(m_document), resolution, resolution, resolution);
    if (mesh.elements.empty()) return out;

    const sim::Aabb box = boxOf(m_document);
    const double lo = axis == 0 ? box.min.x : (axis == 1 ? box.min.y : box.min.z);
    const double hi = axis == 0 ? box.max.x : (axis == 1 ? box.max.y : box.max.z);

    const auto coldNodes = sim::nodesOnPlane(mesh, axis, lo);
    const auto hotNodes = sim::nodesOnPlane(mesh, axis, hi);
    if (coldNodes.empty() || hotNodes.empty()) return out;

    std::vector<sim::PrescribedTemperature> fixed;
    for (int n : coldNodes) fixed.push_back(sim::PrescribedTemperature{n, coldTemperature});
    for (int n : hotNodes) fixed.push_back(sim::PrescribedTemperature{n, hotTemperature});

    const sim::ThermalResult r =
        sim::SteadyHeatSolver::solve(mesh, conductivity, fixed, /*sources=*/{});
    out.converged = r.converged;
    out.minTemperature = r.minTemperature;
    out.maxTemperature = r.maxTemperature;
    out.maxFlux = r.maxFluxMagnitude;
    return out;
}

bool ScriptContext::rebuild() {
    return m_document.rebuildModel();
}

bool ScriptContext::exportDrawingDxf(const std::string& path) const {
    const topo::Solid* solid = m_document.exactOrFacetedSolid();
    if (!solid) return false;
    return io::DrawingExport::standardViewsToDxf(path, *solid);
}

}  // namespace hz::script
