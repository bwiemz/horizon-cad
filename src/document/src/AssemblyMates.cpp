#include "horizon/document/AssemblyMates.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/FormerNames.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"

namespace hz::doc {

namespace {

/// The frame of @p ref's face in its component's part (the part's own
/// coordinates); nullopt when the component, its part or the face is not
/// there, or the face has no frame (not flat, not a cylinder).
std::optional<model::MateFrame> frameOf(const AssemblyDocument& assembly,
                                        const MateReference& ref) {
    const ComponentInstance* comp = assembly.component(ref.componentId);
    if (comp == nullptr || ref.named != NameAge::Now) return std::nullopt;
    // A datum of its part (Phase 160): a plane, an axis or a point, as the
    // part keeps it.
    if (ref.kind == ReferenceKind::Datum) {
        if (!comp->resolvedPart) return std::nullopt;
        const FeatureTree& tree = comp->resolvedPart->featureTree();
        for (size_t i = 0; i < tree.featureCount(); ++i) {
            const auto* datum = dynamic_cast<const DatumFeature*>(tree.feature(i));
            if (datum == nullptr || datum->featureID() != ref.faceId.tag()) continue;
            return datumFrame(*datum, comp->mirrored);
        }
        return std::nullopt;
    }
    // A part's solid, or a subassembly's gathered one (Phase 159), whose
    // faces are named "c<id>/..." after its own components.
    const topo::Solid* solid = comp->solid();
    if (solid == nullptr) return std::nullopt;
    if (ref.kind == ReferenceKind::Edge) {
        return model::MateGeometry::frameForEdge(*solid, ref.faceId.tag());
    }
    const topo::Face* face = model::MateGeometry::findFace(*solid, ref.faceId);
    if (face == nullptr) {
        // One facet of a round face, whose frame is the face's.
        face = model::findFace(*solid, model::logicalFace(ref.faceId.tag()));
    }
    if (face == nullptr) return std::nullopt;
    return model::MateGeometry::frameForFace(*face);
}

/// How a mate whose geometry is not found is said.
std::string unresolvedMate(uint64_t id) {
    return "mate " + std::to_string(id) + " references geometry that could not be resolved";
}

/// Turns @p mate, an Angle mate of an older file, to the way its axes point now. A round face's or
/// an edge's axis was worked out from its facets and pointed either way along itself, as they fell;
/// it points as the face's or the edge's own axis does now, and the angle to it is what is left of
/// half a turn where that is the other way. The components are where the mate held them: it is
/// measured the way that is nearer there.
void turnWithItsAxes(const AssemblyDocument& assembly, Mate& mate) {
    const auto a = frameOf(assembly, mate.a), b = frameOf(assembly, mate.b);
    if (!a || !b) return;
    const auto either = [](const model::MateFrame& frame) {
        return frame.kind == model::MateFrameKind::Cylindrical ||
               frame.kind == model::MateFrameKind::Line ||
               frame.kind == model::MateFrameKind::Circle;
    };
    if (!either(*a) && !either(*b)) return;
    const math::Vec3 one =
        a->transformed(assembly.component(mate.a.componentId)->transform).direction;
    const math::Vec3 other =
        b->transformed(assembly.component(mate.b.componentId)->transform).direction;
    const double now = std::atan2(one.cross(other).length(), one.dot(other));
    const bool isLimited = mate.minimum.has_value() || mate.maximum.has_value();
    const double least = isLimited ? mate.minimum.value_or(0.0) : mate.value;
    const double most = isLimited ? mate.maximum.value_or(math::kPi) : mate.value;
    const auto off = [&](double angle) { return std::max({0.0, least - angle, angle - most}); };
    if (off(math::kPi - now) >= off(now) - 1e-9) return;
    mate.value = math::kPi - mate.value;
    const std::optional<double> minimum = mate.minimum;
    mate.minimum.reset();
    if (mate.maximum) mate.minimum = math::kPi - *mate.maximum;
    mate.maximum.reset();
    if (minimum) mate.maximum = math::kPi - *minimum;
}

/// Whether @p mate is on a pattern's instance (gather() refuses it).
bool onPatternInstance(const AssemblyDocument& assembly, const Mate& mate) {
    for (const uint64_t side : {mate.a.componentId, mate.b.componentId}) {
        const ComponentInstance* comp = assembly.component(side);
        if (comp != nullptr && comp->isPatternInstance()) return true;
    }
    return false;
}

}  // namespace

model::MateFrame datumFrame(const DatumFeature& datum, bool mirrored) {
    model::MateFrame frame;
    switch (datum.datumKind()) {
        case DatumFeature::DatumKind::Plane:
            frame.kind = model::MateFrameKind::Planar;
            frame.origin = datum.asPlane().origin;
            frame.direction = datum.asPlane().normal;
            break;
        case DatumFeature::DatumKind::Axis:
            frame.kind = model::MateFrameKind::Line;
            frame.origin = datum.asAxis().origin;
            frame.direction = datum.asAxis().direction;
            break;
        case DatumFeature::DatumKind::Point:
            frame.kind = model::MateFrameKind::Point;
            frame.origin = datum.asPoint().position;
            break;
    }
    // A mirrored component's faces and edges are its part's mirrored
    // (Phase 162); its datums are too, or a mate on one put the other
    // component where the part's own datum is, not its image.
    if (mirrored) {
        const math::Mat4 mirror = ComponentInstance::ownMirror();
        frame.origin = mirror.transformPoint(frame.origin);
        frame.direction = mirror.transformDirection(frame.direction);
    }
    return frame;
}

std::optional<AssemblyMates> AssemblyMates::gather(const AssemblyDocument& assembly,
                                                   std::string* why) {
    AssemblyMates out;
    out.m_components.reserve(assembly.components().size());
    for (const auto& comp : assembly.components()) {
        // A pattern's instance is placed from its seed (Phase 161), not
        // solved: it follows the seed after.
        if (comp.isPatternInstance()) continue;
        model::SolverComponent sc;
        sc.id = comp.id;
        sc.transform = comp.transform;
        out.m_components.push_back(sc);
    }
    out.m_mates.reserve(assembly.mates().size());
    for (const auto& mate : assembly.mates()) {
        for (const uint64_t side : {mate.a.componentId, mate.b.componentId}) {
            const ComponentInstance* comp = assembly.component(side);
            if (comp != nullptr && comp->isPatternInstance()) {
                if (why != nullptr) {
                    *why = "mate " + std::to_string(mate.id) + " is on " + comp->name +
                           ", which its pattern places: mate its seed";
                }
                return std::nullopt;
            }
        }
        model::SolverMate sm;
        sm.type = mate.type;
        sm.componentA = mate.a.componentId;
        sm.componentB = mate.b.componentId;
        sm.value = mate.value;
        sm.minimum = mate.minimum;
        sm.maximum = mate.maximum;
        if (mate.type != MateType::Fixed) {
            const auto a = frameOf(assembly, mate.a);
            const auto b = a ? frameOf(assembly, mate.b) : std::nullopt;
            if (!a || !b) {
                if (why != nullptr) *why = unresolvedMate(mate.id);
                return std::nullopt;
            }
            sm.frameA = *a;
            sm.frameB = *b;
        }
        out.m_mates.push_back(sm);
    }
    return out;
}

std::vector<std::string> AssemblyMates::unresolved(const AssemblyDocument& assembly) {
    std::vector<std::string> lost;
    for (const auto& mate : assembly.mates()) {
        if (mate.type == MateType::Fixed || onPatternInstance(assembly, mate)) continue;
        if (!frameOf(assembly, mate.a) || !frameOf(assembly, mate.b)) {
            lost.push_back(unresolvedMate(mate.id));
        }
    }
    return lost;
}

void AssemblyMates::readFormerNames(AssemblyDocument& assembly) {
    for (Mate& mate : assembly.mates()) {
        const bool wasFormer = mate.a.named != NameAge::Now || mate.b.named != NameAge::Now;
        for (MateReference* side : {&mate.a, &mate.b}) {
            if (side->named == NameAge::Now) continue;
            const ComponentInstance* comp = assembly.component(side->componentId);
            if (comp == nullptr) continue;
            const auto kind = side->kind == ReferenceKind::Edge ? StoredReference::Kind::Edge
                                                                : StoredReference::Kind::Face;
            StoredReference kept{kind, side->faceId.tag(), {}};
            kept.anyPiece = true;  // a mate takes the frame of it: a plane, an axis, a line
            kept.given = side->named;
            const auto now = readFormerName(*comp, kept);
            if (!now || now->lost != nullptr) continue;
            side->faceId = topo::TopologyID::fromTag(
                kind == StoredReference::Kind::Face ? model::logicalFace(now->name) : now->name);
            side->named = NameAge::Now;
        }
        if (wasFormer && mate.type == MateType::Angle && mate.a.named == NameAge::Now &&
            mate.b.named == NameAge::Now) {
            turnWithItsAxes(assembly, mate);
        }
    }
}

model::AssemblySolveResult AssemblyMates::solve(const Options& options) const {
    std::vector<model::SolverComponent> components = m_components;
    if (options.hold) {
        for (auto& sc : components) {
            if (sc.id != options.hold->component) continue;
            sc.transform = options.hold->at;
            sc.grounded = true;
        }
        // What grounds the assembly without a hold grounds it still: with no
        // Fixed mate, the solver grounds the first component. Held elsewhere,
        // that would free it, and a mate the hold breaks would move it
        // instead of the component held.
        const bool fixedMate = std::any_of(m_mates.begin(), m_mates.end(), [](const auto& m) {
            return m.type == model::MateType::Fixed;
        });
        if (!fixedMate && !components.empty()) components.front().grounded = true;
    }
    model::AssemblySolver solver;
    solver.setComputeDiagnostics(options.diagnostics);
    return solver.solve(components, m_mates);
}

void AssemblyMates::place(const std::map<uint64_t, math::Mat4>& transforms) {
    for (auto& sc : m_components) {
        const auto found = transforms.find(sc.id);
        if (found != transforms.end()) sc.transform = found->second;
    }
}

void AssemblyMates::drive(std::size_t index, double value) {
    if (index >= m_mates.size()) return;
    model::SolverMate& mate = m_mates[index];
    mate.value = value;
    mate.minimum.reset();
    mate.maximum.reset();
}

MatePlacement placeByMates(AssemblyDocument& assembly, DocumentManager& documents) {
    MatePlacement out;
    if (assembly.mates().empty()) {
        out.placed = out.gathered = true;
        return out;
    }
    // A mate's frames come from its components' faces: their parts are read
    // whole. A relative part path is taken from the assembly's folder.
    const std::string dir = assembly.filePath().empty()
                                ? std::string()
                                : std::filesystem::path(assembly.filePath()).parent_path().string();
    for (auto& comp : assembly.components()) {
        if (comp.solid() == nullptr) {
            documents.resolveComponent(comp, ComponentState::Resolved, dir);
        }
    }
    AssemblyMates::readFormerNames(assembly);
    const auto mates = AssemblyMates::gather(assembly, &out.why);
    if (!mates) return out;
    out.gathered = true;
    out.result = mates->solve();
    // Only Fixed mates leave the solver nothing to solve: each component
    // stays where it is, as it is grounded. Not a failure (the Add Mate form
    // refused a first, Fixed mate, as "did not converge").
    if (out.result.status == model::AssemblySolveStatus::NoMates) {
        out.placed = true;
        return out;
    }
    if (out.result.status != model::AssemblySolveStatus::Success) {
        out.why = out.result.message.empty() ? "did not converge" : out.result.message;
        return out;
    }
    for (auto& comp : assembly.components()) {
        const auto it = out.result.transforms.find(comp.id);
        if (it != out.result.transforms.end()) comp.transform = it->second;
    }
    assembly.updatePatterns();  // their instances follow the seeds (Phase 161)
    out.placed = true;
    return out;
}

}  // namespace hz::doc
