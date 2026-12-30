#include "horizon/document/FeatureTree.h"

#include <algorithm>
#include <cassert>
#include <charconv>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <system_error>
#include <utility>

#include "BuiltPart.h"
#include "ExactCounterpart.h"
#include "FormerSwept.h"
#include "horizon/document/FormerNames.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Quaternion.h"
#include "horizon/math/RTree.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ChamferOp.h"
#include "horizon/modeling/Draft.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactBuild.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FilletOp.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/Loft.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/modeling/Shell.h"
#include "horizon/modeling/Sweep.h"

namespace hz::doc {

namespace {

/// Report `why` through a feature's optional reason out-parameter, and fail.
std::unique_ptr<topo::Solid> failWith(std::string* reason, std::string why) {
    if (reason) *reason = std::move(why);
    return nullptr;
}

/// A count parameter as an int. False for NaN, infinity or a value below
/// `min`; clamped to `max` above it. static_cast<int> of a double outside the
/// range of int is undefined behaviour, and a file can hold any double.
bool countParameter(double value, int min, int max, int& out) {
    if (!std::isfinite(value) || value < min) return false;
    out = value >= max ? max : static_cast<int>(value);
    return true;
}

}  // namespace

std::vector<const topo::Solid*> BuildContext::solids() const {
    if (!bodies.empty()) return bodies;
    return part != nullptr ? std::vector<const topo::Solid*>{part}
                           : std::vector<const topo::Solid*>{};
}

std::vector<const topo::Solid*> BuildContext::solidsWith(const std::string& name) const {
    std::vector<const topo::Solid*> all = solids();
    const bool ofFacets = name.find("/facet:") != std::string::npos ||
                          name.find("/seam:") != std::string::npos ||
                          name.find("/chord:") != std::string::npos;
    if (bodies.empty() || !ofFacets || !facets) return all;
    const bool there = std::any_of(all.begin(), all.end(), [&name](const topo::Solid* solid) {
        return !model::findFaces(*solid, name).empty() || !model::findEdges(*solid, name).empty();
    });
    const topo::Solid* faceted = there ? nullptr : facets();
    return faceted != nullptr ? std::vector<const topo::Solid*>{faceted} : all;
}

FeatureOutput FeatureOutput::make(const BuildContext& context, const Facets& exact, Facets facets,
                                  std::string* reason) {
    FeatureOutput out;
    if (context.form != BuildContext::Form::Facets) {
        out.exact = exact(reason);
        if (!out.exact) return {};
    }
    if (context.form == BuildContext::Form::Exact) {
        out.facets = std::move(facets);
        return out;
    }
    out.faceted = facets(reason);
    if (!out.faceted) return {};
    return out;
}

namespace {

/// @p context, for a caller that wants the body in facets alone.
BuildContext inFacets(BuildContext context) {
    context.form = BuildContext::Form::Facets;
    return context;
}

/// How far @p solids, a part, reach from @p from along the unit vector @p direction, back (below 0)
/// and on: the least and the most of it. Nothing where there is no part, or none of it.
std::optional<std::pair<double, double>> reachOf(const std::vector<const topo::Solid*>& solids,
                                                 const math::Vec3& from,
                                                 const math::Vec3& direction) {
    std::optional<std::pair<double, double>> reach;
    const auto add = [&reach](double lo, double hi) {
        reach = reach ? std::make_pair(std::min(reach->first, lo), std::max(reach->second, hi))
                      : std::make_pair(lo, hi);
    };
    for (const topo::Solid* solid : solids) {
        // An exact body by its surfaces: a cylinder's side has two vertices.
        const bool exact =
            !solid->faces().empty() &&
            std::all_of(solid->faces().begin(), solid->faces().end(), [](const topo::Face& face) {
                return !face.alive || face.exactSurface != nullptr;
            });
        const auto along = exact ? model::exact::reachAlong(*solid, direction) : std::nullopt;
        if (along) {
            const double origin = from.dot(direction);
            add(along->first - origin, along->second - origin);
            continue;
        }
        for (const auto& v : solid->vertices()) {
            const double at = (v.point - from).dot(direction);
            add(at, at);
        }
    }
    return reach;
}

}  // namespace

std::vector<std::string> Feature::parameterChoices(const std::string& name) const {
    if (name == "operation") return {"Union", "Subtract", "Intersect"};
    return {};
}

Feature::ParameterKind Feature::parameterKind(const std::string& name) const {
    if (name == "angle") return ParameterKind::Angle;
    // A pattern's count along its second direction is a count, not a length:
    // read as one, 2 in an inch document was 50.8 rows.
    if (name == "segments" || name == "arcSegments" || name == "count" || name == "count2") {
        return ParameterKind::Count;
    }
    if (name == "operation") return ParameterKind::Choice;
    return ParameterKind::Length;
}

namespace {

bool finite(const math::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// @p value as a unit direction, if it is one: finite and of some length.
std::optional<math::Vec3> unitDirection(const math::Vec3& value) {
    if (!finite(value) || !(value.length() > 1e-12)) return std::nullopt;
    return value.normalized();
}

}  // namespace

namespace {

// Accept a chord-sag budget: a non-negative finite distance, where 0 switches
// the feature back to its explicit facet count.
bool setChordTolerance(double& target, double value) {
    if (!(value >= 0.0) || !std::isfinite(value)) return false;
    target = value;
    return true;
}

// Keep the per-class ID counter ahead of restored IDs so future features
// never collide with loaded ones (mirrors the Sketch ID counter fix).
void bumpCounter(math::IdCounter<int>& counter, const std::string& id, const std::string& prefix) {
    if (id.rfind(prefix, 0) != 0) return;
    int n = 0;
    const char* digits = id.data() + prefix.size();
    if (std::from_chars(digits, id.data() + id.size(), n).ec == std::errc()) {
        counter.reserveThrough(n);
    }
}

/// A list of faces or edges kept by name, as storedReferences() lists it: one for each.
std::vector<StoredReference> storedList(const std::vector<topo::TopologyID>& ids,
                                        StoredReference::Kind kind, const char* what) {
    std::vector<StoredReference> references;
    references.reserve(ids.size());
    for (const auto& id : ids) {
        references.push_back({kind, id.tag(), what});
        references.back().isListed = true;
    }
    return references;
}

/// The same for the edges a blend goes round.
std::vector<StoredReference> blendedList(const std::vector<topo::TopologyID>& ids,
                                         const char* what) {
    std::vector<StoredReference> references = storedList(ids, StoredReference::Kind::Edge, what);
    for (StoredReference& reference : references) reference.allRound = true;
    return references;
}

/// setStoredReference() for such a list: entry @p index renamed, or dropped for an empty name.
void setStoredListEntry(std::vector<topo::TopologyID>& ids, std::size_t index, std::string name) {
    if (index >= ids.size()) return;
    if (name.empty()) {
        ids.erase(ids.begin() + static_cast<std::ptrdiff_t>(index));
        return;
    }
    ids[index] = topo::TopologyID::fromTag(name);
}

/// addStoredReference() for such a list.
void addStoredListEntry(std::vector<topo::TopologyID>& ids, const std::string& name) {
    topo::TopologyID id = topo::TopologyID::fromTag(name);
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(std::move(id));
}

}  // namespace

// ---------------------------------------------------------------------------
// ExtrudeFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> ExtrudeFeature::s_nextID{1};

ExtrudeFeature::ExtrudeFeature(std::shared_ptr<Sketch> sketch, const math::Vec3& direction,
                               double distance)
    : m_sketch(std::move(sketch)),
      m_direction(direction),
      m_distance(distance),
      m_featureID("extrude_" + std::to_string(s_nextID.next())) {}

std::string ExtrudeFeature::name() const {
    return "Extrude";
}

std::map<std::string, double> ExtrudeFeature::parameters() const {
    std::map<std::string, double> params = {{"distance", m_distance},
                                            {"extent", static_cast<double>(m_extent)}};
    if (hasCurvedProfile()) {
        params["segments"] = static_cast<double>(m_segments);
        params["chordTolerance"] = m_chordTolerance;
    }
    return params;
}

bool ExtrudeFeature::setParameter(const std::string& name, double value) {
    if (name == "distance" && std::isfinite(value) && value > 0.0) {
        m_distance = value;
        return true;
    }
    if (name == "extent") {
        int code = 0;
        if (!countParameter(value, 0, static_cast<int>(Extent::UpToFace), code)) return false;
        m_extent = static_cast<Extent>(code);
        return true;
    }
    // Profile arcs are faceted, so these decide how close the extrusion gets
    // to the exact solid.  A polygon profile is exact and has neither.
    if (name == "segments" && hasCurvedProfile()) {
        if (!countParameter(value, 3, kMaxFacetSegments, m_segments)) return false;
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance" && hasCurvedProfile()) {
        return setChordTolerance(m_chordTolerance, value);
    }
    return false;
}

Feature::ParameterKind ExtrudeFeature::parameterKind(const std::string& name) const {
    if (name == "extent") return ParameterKind::Choice;
    return Feature::parameterKind(name);
}

std::vector<std::string> ExtrudeFeature::parameterChoices(const std::string& name) const {
    if (name == "extent") {
        return {"To the distance", "Both ways, half each", "Through all", "Through all, both ways",
                "Up to a face"};
    }
    return Feature::parameterChoices(name);
}

bool ExtrudeFeature::setReference(const std::string& name, const std::string& value) {
    if (name != "upToFace") return false;
    m_upToFace = value;
    return true;
}

std::vector<StoredReference> ExtrudeFeature::storedReferences() const {
    // Its face to go up to while it goes up to one: kept otherwise (a file keeps it, and a change
    // of extent leaves it), it refers to nothing.
    if (m_extent != Extent::UpToFace) return {};
    return {{StoredReference::Kind::Face, m_upToFace, "the face it goes up to", /*anyPiece=*/true}};
}

void ExtrudeFeature::setStoredReference(std::size_t index, std::string name) {
    if (index == 0 && m_extent == Extent::UpToFace) m_upToFace = std::move(name);
}

std::map<std::string, math::Vec3> ExtrudeFeature::vectors() const {
    return {{"direction", m_direction}};
}

bool ExtrudeFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (name != "direction") return false;
    const auto unit = unitDirection(value);
    if (!unit) return false;
    // Along the sketch's own plane it sweeps nothing. Kept as the sketch was
    // drawn, and so checked against the plane it was drawn on.
    if (m_sketch && std::abs(unit->dot(m_sketch->drawnPlane().normal())) < 1e-9) return false;
    m_direction = *unit;
    return true;
}

model::FacetResolution ExtrudeFeature::facetResolution() const {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = m_segments;
    resolution.chordTolerance = m_chordTolerance;
    return resolution;
}

bool ExtrudeFeature::hasCurvedProfile() const {
    if (!m_sketch) return false;
    for (const auto& ent : m_sketch->entities()) {
        if (ent->construction()) continue;  // not part of the profile
        if (dynamic_cast<const draft::DraftArc*>(ent.get()) ||
            dynamic_cast<const draft::DraftCircle*>(ent.get()) ||
            dynamic_cast<const draft::DraftEllipse*>(ent.get()) ||
            dynamic_cast<const draft::DraftSpline*>(ent.get())) {
            return true;
        }
    }
    return false;
}

std::string ExtrudeFeature::featureID() const {
    return m_featureID;
}

void ExtrudeFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "extrude_");
}

std::unique_ptr<topo::Solid> ExtrudeFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                     std::string* reason) const {
    return executeIn(BuildContext{}, std::move(inputSolid), reason);
}

std::unique_ptr<topo::Solid> ExtrudeFeature::executeIn(const BuildContext& context,
                                                       std::unique_ptr<topo::Solid> inputSolid,
                                                       std::string* reason) const {
    return executeWithExact(inFacets(context), std::move(inputSolid), reason).faceted;
}

FeatureOutput ExtrudeFeature::executeWithExact(const BuildContext& context,
                                               std::unique_ptr<topo::Solid> /*inputSolid*/,
                                               std::string* reason) const {
    // The extrusion alone; the tree combines it with the part according to
    // operation() (see applyFeature), as for every body-creating feature.
    const auto fail = [reason](std::string why) {
        if (reason) *reason = std::move(why);
        return FeatureOutput{};
    };
    const draft::SketchPlane& plane = m_sketch->plane();
    // Placed on a face that has turned, the sketch takes its direction along.
    const math::Vec3 direction = m_sketch->placement().transformDirection(m_direction);
    const auto extrude = [&](const draft::SketchPlane& from, double distance) {
        FeatureOutput out;
        if (naming() != model::NamingScheme::Stable) {
            out.faceted = model::Extrude::execute(m_sketch->entities(), from, direction, distance,
                                                  m_featureID, m_segments, m_chordTolerance, reason,
                                                  naming());
            return out;
        }
        // Built exactly (stage 3); the faceted extrusion every operation not yet converted reads
        // is master's own prism for one loop (Rulings 44 and 45), for several the exact extrusion
        // cut into facets (Ruling 23).
        return FeatureOutput::make(
            context,
            [&](std::string* why) {
                return model::Extrude::exact(m_sketch->entities(), from, direction, distance,
                                             m_featureID, why);
            },
            [this, entities = m_sketch->entities(), from, direction, distance](std::string* why) {
                return model::Extrude::exactAndBridge(entities, from, direction, distance,
                                                      m_featureID, m_segments, m_chordTolerance,
                                                      why)
                    .faceted;
            },
            reason);
    };
    // Along the direction, a plane the sketch's, moved @p by.
    const auto moved = [&plane](const math::Vec3& by) {
        return draft::SketchPlane(plane.origin() + by, plane.normal(), plane.xAxis());
    };
    const math::Vec3 unit = direction.normalized();
    switch (m_extent) {
        case Extent::Blind:
            break;
        case Extent::Symmetric:
            return extrude(moved(unit * (-m_distance / 2.0)), m_distance);
        case Extent::ThroughAll:
        case Extent::ThroughAllBoth: {
            const math::Vec3 n = plane.normal();
            const auto reach = reachOf(context.solids(), plane.origin(), n);
            if (!reach) return fail("there is no part before it to go through");
            // How far the part reaches along the direction, from the
            // sketch, each way, and a little past it at each end: how far
            // the profile travels to reach each corner's height above the
            // sketch. (Measured straight along a slanted direction, a part
            // above the sketch but behind it sideways was not in front.)
            const double rise = unit.dot(n);  // height gained per length travelled
            if (std::abs(rise) < 1e-9) {
                return fail("the direction lies in the sketch plane");
            }
            const double lo = std::min(reach->first / rise, reach->second / rise);
            const double hi = std::max(reach->first / rise, reach->second / rise);
            const double margin = 0.01 * (hi - lo) + 1e-6;
            if (m_extent == Extent::ThroughAll) {
                if (hi <= 1e-9) {
                    return fail("the part is not in front of the sketch that way");
                }
                return extrude(plane, (hi + margin) / direction.length());
            }
            const double back = std::min(lo, 0.0) - margin;
            return extrude(moved(unit * back),
                           (std::max(hi, 0.0) + margin - back) / direction.length());
        }
        case Extent::UpToFace: {
            // Phase 157: as far as a flat face of the part, parallel to the
            // sketch, where the part now puts it.
            if (m_upToFace.empty()) return fail("no face is chosen to go up to");
            const std::string face = "the face it goes up to (" + m_upToFace + ")";
            const std::vector<const topo::Solid*> part = context.solids();
            if (part.empty()) {
                return fail(face + " is not there: there is no part before it");
            }
            std::string why;
            const auto to = model::planeOfFace(context.solidsWith(m_upToFace), m_upToFace, &why);
            if (!to) return fail(face + " " + why);
            if (to->normal.cross(plane.normal()).length() > 1e-9) {
                return fail(face +
                            " is at a slant to the sketch: it goes up to a face "
                            "parallel to the sketch");
            }
            // Parallel, so every point of the profile is as far from it.
            const double reach =
                (to->origin - plane.origin()).dot(to->normal) / unit.dot(to->normal);
            const double size = std::max(1.0, (to->origin - plane.origin()).length());
            if (!(reach > 1e-9 * size)) {
                return fail(face + " is not in front of the sketch that way");
            }
            return extrude(plane, reach / direction.length());
        }
    }
    return extrude(plane, m_distance);
}

// ---------------------------------------------------------------------------
// RevolveFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> RevolveFeature::s_nextID{1};

RevolveFeature::RevolveFeature(std::shared_ptr<Sketch> sketch, const math::Vec3& axisPoint,
                               const math::Vec3& axisDir, double angle)
    : m_sketch(std::move(sketch)),
      m_axisPoint(axisPoint),
      m_axisDir(axisDir),
      m_angle(angle),
      m_featureID("revolve_" + std::to_string(s_nextID.next())) {}

std::string RevolveFeature::name() const {
    return "Revolve";
}

std::map<std::string, double> RevolveFeature::parameters() const {
    return {{"angle", m_angle},
            {"segments", static_cast<double>(segments())},
            {"chordTolerance", m_chordTolerance}};
}

bool RevolveFeature::setParameter(const std::string& name, double value) {
    if (name == "angle" && std::isfinite(value) && value > 0.0) {
        m_angle = value;
        return true;
    }
    // A revolve is faceted, so the step count decides how close its volume
    // gets to the exact one.  Three steps is the fewest that bounds a volume.
    if (name == "segments") {
        if (!countParameter(value, 3, kMaxFacetSegments, m_segments)) return false;
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance") return setChordTolerance(m_chordTolerance, value);
    return false;
}

std::map<std::string, math::Vec3> RevolveFeature::vectors() const {
    return {{"axisPoint", m_axisPoint}, {"axisDirection", m_axisDir}};
}

bool RevolveFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (name == "axisPoint" && finite(value)) {
        m_axisPoint = value;
        return true;
    }
    if (name != "axisDirection") return false;
    const auto unit = unitDirection(value);
    if (!unit) return false;
    m_axisDir = *unit;
    return true;
}

int RevolveFeature::segments() const {
    if (m_chordTolerance > 0.0 && m_sketch) {
        // As drawn: the axis as it is kept, with the plane it was drawn on.
        const double radius = model::Revolve::profileRadius(
            m_sketch->entities(), m_sketch->drawnPlane(), m_axisPoint, m_axisDir);
        if (radius > 0.0) return model::Revolve::segmentsForTolerance(radius, m_chordTolerance);
    }
    return m_segments;
}

model::FacetResolution RevolveFeature::facetResolution() const {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = segments();
    resolution.chordTolerance = m_chordTolerance;
    // Round its axis, as its sketch places it, segments() for every rim (Ruling 24).
    resolution.aroundAxis = segments();
    if (m_sketch) {
        const math::Mat4 placement = m_sketch->placement();
        resolution.axisPoint = placement.transformPoint(m_axisPoint);
        resolution.axisDirection = placement.transformDirection(m_axisDir);
    }
    return resolution;
}

std::string RevolveFeature::featureID() const {
    return m_featureID;
}

void RevolveFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "revolve_");
}

std::unique_ptr<topo::Solid> RevolveFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                     std::string* reason) const {
    return executeWithExact(inFacets({}), std::move(inputSolid), reason).faceted;
}

FeatureOutput RevolveFeature::executeWithExact(const BuildContext& context,
                                               std::unique_ptr<topo::Solid> /*inputSolid*/,
                                               std::string* reason) const {
    // Placed on a face that has moved, the sketch takes its axis along.
    const math::Mat4 placement = m_sketch->placement();
    const math::Vec3 axisPoint = placement.transformPoint(m_axisPoint);
    const math::Vec3 axisDir = placement.transformDirection(m_axisDir);
    if (naming() != model::NamingScheme::Stable) {
        FeatureOutput out;
        out.faceted = model::Revolve::execute(m_sketch->entities(), m_sketch->plane(), axisPoint,
                                              axisDir, m_angle, m_featureID, segments(),
                                              m_chordTolerance, reason, naming());
        return out;
    }
    // Built exactly (stage 3); the faceted revolve every operation not yet converted reads is
    // master's own revolve for one loop (Rulings 44 and 45), for several the exact revolve cut
    // into facets, numbered as master's where it can be (Rulings 21 and 23).
    // At the default fineness the exact one has made it already.
    const bool isAtDefault =
        segments() == model::Revolve::kDefaultSegments && !(m_chordTolerance > 0.0);
    const auto copy = std::make_shared<std::unique_ptr<topo::Solid>>();
    return FeatureOutput::make(
        context,
        [&](std::string* why) {
            return model::Revolve::exact(m_sketch->entities(), m_sketch->plane(), axisPoint,
                                         axisDir, m_angle, m_featureID, why,
                                         isAtDefault ? copy.get() : nullptr);
        },
        [this, entities = m_sketch->entities(), plane = m_sketch->plane(), axisPoint, axisDir,
         copy](std::string* why) {
            if (*copy) return std::exchange(*copy, nullptr);
            return model::Revolve::exactAndBridge(entities, plane, axisPoint, axisDir, m_angle,
                                                  m_featureID, segments(), m_chordTolerance, why)
                .faceted;
        },
        reason);
}

std::map<std::string, std::string> RevolveFeature::formerSeams() const {
    if (naming() != model::NamingScheme::Stable) return {};
    const math::Mat4 placement = m_sketch->placement();
    return model::Revolve::exactAndBridge(m_sketch->entities(), m_sketch->plane(),
                                          placement.transformPoint(m_axisPoint),
                                          placement.transformDirection(m_axisDir), m_angle,
                                          m_featureID, segments(), m_chordTolerance, nullptr)
        .renamed;
}

// ---------------------------------------------------------------------------
// LoftFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> LoftFeature::s_nextID{1};

LoftFeature::LoftFeature(std::vector<std::shared_ptr<Sketch>> sections)
    : m_sections(std::move(sections)), m_featureID("loft_" + std::to_string(s_nextID.next())) {}

std::string LoftFeature::name() const {
    return "Loft";
}

std::string LoftFeature::featureID() const {
    return m_featureID;
}

void LoftFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "loft_");
}

namespace {

/// What @p context asks for of a body that is built exactly alone, by @p build: its facets are cut
/// from it, at @p resolution.
FeatureOutput cutFrom(const BuildContext& context,
                      std::function<std::unique_ptr<topo::Solid>(std::string* reason)> build,
                      const model::FacetResolution& resolution, std::string* reason) {
    const auto kept = std::make_shared<std::unique_ptr<topo::Solid>>();
    return FeatureOutput::make(
        context,
        [&](std::string* why) {
            auto exact = build(why);
            if (exact) *kept = model::Pattern::transformed(*exact, math::Mat4::identity());
            return exact;
        },
        [kept, build, resolution](std::string* why) -> std::unique_ptr<topo::Solid> {
            if (!*kept) *kept = build(why);
            if (!*kept) return nullptr;
            return cutIntoFacets(**kept, model::FacetPlan{resolution, {}, false}, {}, why);
        },
        reason);
}

}  // namespace

std::unique_ptr<topo::Solid> LoftFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                  std::string* reason) const {
    return executeWithExact(inFacets({}), std::move(inputSolid), reason).faceted;
}

FeatureOutput LoftFeature::executeWithExact(const BuildContext& context,
                                            std::unique_ptr<topo::Solid> /*inputSolid*/,
                                            std::string* reason) const {
    std::vector<model::LoftSection> sections;
    sections.reserve(m_sections.size());
    for (const auto& sk : m_sections) {
        if (!sk) {
            if (reason) *reason = "a section's sketch is missing";
            return {};
        }
        sections.push_back({sk->entities(), sk->plane()});
    }
    if (naming() != model::NamingScheme::Stable) {
        return {model::Loft::execute(sections, m_featureID, model::Loft::kDefaultTwistSegments,
                                     reason, naming()),
                nullptr,
                {}};
    }
    return cutFrom(
        context,
        [sections = std::move(sections), between = m_between, id = m_featureID](std::string* why) {
            return model::exact::loft(sections, between, id, why);
        },
        facetResolution(), reason);
}

std::vector<std::string> LoftFeature::formerSides(const std::string& side,
                                                  const std::string& facet) const {
    static constexpr std::string_view kSide = "lofted:";
    if (side.rfind(kSide, 0) != 0 || m_sections.empty() || !m_sections.front()) return {};
    if (m_between == model::exact::Between::Smooth || m_sections.size() < 3) return {""};
    const int stretch = formerStretch(*m_sections.front(), side.substr(kSide.size()), facet);
    if (stretch < 0) return {};
    return {"/level:" + std::to_string(stretch)};
}

std::map<std::string, double> LoftFeature::parameters() const {
    if (m_sections.size() < 3) return {};
    return {{"between", static_cast<double>(m_between)}};
}

bool LoftFeature::setParameter(const std::string& name, double value) {
    if (name != "between") return false;
    for (const auto between : {model::exact::Between::Straight, model::exact::Between::Smooth}) {
        if (value != static_cast<double>(between)) continue;
        m_between = between;
        return true;
    }
    return false;
}

Feature::ParameterKind LoftFeature::parameterKind(const std::string& name) const {
    if (name == "between") return ParameterKind::Choice;
    return Feature::parameterKind(name);
}

std::vector<std::string> LoftFeature::parameterChoices(const std::string& name) const {
    if (name == "between") return {"Straight between sections", "Smooth"};
    return Feature::parameterChoices(name);
}

// ---------------------------------------------------------------------------
// SweepFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> SweepFeature::s_nextID{1};

SweepFeature::SweepFeature(std::shared_ptr<Sketch> profile, std::shared_ptr<Sketch> path)
    : m_profile(std::move(profile)),
      m_path(std::move(path)),
      m_featureID("sweep_" + std::to_string(s_nextID.next())) {}

std::string SweepFeature::name() const {
    return "Sweep";
}

std::string SweepFeature::featureID() const {
    return m_featureID;
}

void SweepFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "sweep_");
}

std::map<std::string, double> SweepFeature::parameters() const {
    return {{"segments", static_cast<double>(m_segments)}, {"chordTolerance", m_chordTolerance}};
}

bool SweepFeature::setParameter(const std::string& name, double value) {
    // Three steps per turn is the fewest that still turns a full circle.
    if (name == "segments") {
        if (!countParameter(value, 3, kMaxFacetSegments, m_segments)) return false;
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance") return setChordTolerance(m_chordTolerance, value);
    return false;
}

model::FacetResolution SweepFeature::facetResolution() const {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = m_segments;
    resolution.chordTolerance = m_chordTolerance;
    return resolution;
}

std::unique_ptr<topo::Solid> SweepFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                   std::string* reason) const {
    return executeWithExact(inFacets({}), std::move(inputSolid), reason).faceted;
}

FeatureOutput SweepFeature::executeWithExact(const BuildContext& context,
                                             std::unique_ptr<topo::Solid> /*inputSolid*/,
                                             std::string* reason) const {
    if (!m_profile || !m_path) {
        if (reason) *reason = "the profile or path sketch is missing";
        return {};
    }
    if (naming() != model::NamingScheme::Stable) {
        std::vector<math::Vec3> path;
        for (const math::Vec2& at : formerPath(*m_path, m_segments, m_chordTolerance).points) {
            path.push_back(m_path->plane().localToWorld(at));
        }
        return {model::Sweep::execute(m_profile->entities(), m_profile->plane(), path, m_featureID,
                                      m_segments, m_chordTolerance, reason, naming()),
                nullptr,
                {}};
    }
    return cutFrom(
        context,
        [profile = m_profile->entities(), plane = m_profile->plane(),
         path = model::SweepPath{m_path->entities(), m_path->plane()}, id = m_featureID](
            std::string* why) { return model::exact::sweep(profile, plane, path, id, why); },
        facetResolution(), reason);
}

std::vector<std::string> SweepFeature::formerSides(const std::string& side,
                                                   const std::string& facet) const {
    if (side.rfind("swept:", 0) != 0 || !m_path) return {};
    // The last number is the path's stretch; one before it is of the profile's arc's chord.
    const std::string number = facet.substr(facet.rfind('.') + 1);
    std::size_t stretch = 0;
    const auto [end, error] =
        std::from_chars(number.data(), number.data() + number.size(), stretch);
    if (error != std::errc() || end != number.data() + number.size()) return {};
    const std::vector<FormerLeg> legs = m_formerLegs.empty()
                                            ? formerPath(*m_path, m_segments, m_chordTolerance).legs
                                            : m_formerLegs;
    std::size_t leg = 0;
    while (leg < legs.size() && stretch >= legs[leg].stretches) stretch -= legs[leg++].stretches;
    if (leg == legs.size()) return {};
    std::vector<std::string> sides = {"/along:" + legs[leg].source};
    // A side in one plane all along is called after one of them; and what runs on from the curve
    // before it is one face with that.
    const std::string source = side.substr(side.find(':') + 1);
    if (m_profile && isFlatAlong(*m_profile, source, *m_path)) {
        for (const FormerLeg& each : legs) {
            if (each.source != legs[leg].source) sides.push_back("/along:" + each.source);
        }
    } else {
        for (; leg > 0 && legs[leg].goesOn; --leg) {
            sides.push_back("/along:" + legs[leg - 1].source);
        }
    }
    return sides;
}

std::string SweepFeature::formerPathReadOtherwise() const {
    if (!m_profile || !m_path) return {};
    return formerRunOtherwise(*m_profile, *m_path, m_segments, m_chordTolerance);
}

void SweepFeature::keepFormerLegs() {
    if (!m_formerLegs.empty() || !m_path) return;
    m_formerLegs = formerPath(*m_path, m_segments, m_chordTolerance).legs;
}

// ---------------------------------------------------------------------------
// DraftFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> DraftFeature::s_nextID{1};

DraftFeature::DraftFeature(const math::Vec3& pullDir, const math::Vec3& neutralPoint, double angle)
    : m_pullDir(pullDir),
      m_neutralPoint(neutralPoint),
      m_angle(angle),
      m_featureID("draft_" + std::to_string(s_nextID.next())) {}

std::string DraftFeature::name() const {
    return "Draft";
}

std::string DraftFeature::featureID() const {
    return m_featureID;
}

void DraftFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "draft_");
}

std::map<std::string, double> DraftFeature::parameters() const {
    return {{"angle", m_angle}};
}

bool DraftFeature::setParameter(const std::string& name, double value) {
    if (name == "angle" && std::isfinite(value)) {
        m_angle = value;
        return true;
    }
    return false;
}

std::map<std::string, math::Vec3> DraftFeature::vectors() const {
    return {{"pullDirection", m_pullDir}, {"neutralPoint", m_neutralPoint}};
}

bool DraftFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (name == "neutralPoint" && finite(value)) {
        m_neutralPoint = value;
        return true;
    }
    if (name != "pullDirection") return false;
    const auto unit = unitDirection(value);
    if (!unit) return false;
    m_pullDir = *unit;
    return true;
}

std::unique_ptr<topo::Solid> DraftFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                   std::string* reason) const {
    if (!inputSolid) return failWith(reason, "there is no body to draft");
    auto solid = model::Draft::execute(std::move(inputSolid), m_pullDir, m_neutralPoint, m_angle);
    if (!solid) return failWith(reason, "the draft could not be applied");
    return solid;
}

std::optional<bool> DraftFeature::applyExactly(BuiltPart& part, const BuildContext& /*context*/,
                                               std::string* reason) const {
    return part.draft(
        [this](const topo::Solid& body, const std::vector<topo::TopologyID>& /*faces*/) {
            return model::exact::draft(body, m_pullDir, m_neutralPoint, m_angle);
        },
        reason);
}

// ---------------------------------------------------------------------------
// ShellFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> ShellFeature::s_nextID{1};

ShellFeature::ShellFeature(double thickness, std::vector<topo::TopologyID> removedFaceIds,
                           Method method)
    : m_thickness(thickness),
      m_removedFaceIds(std::move(removedFaceIds)),
      m_method(method),
      m_featureID("shell_" + std::to_string(s_nextID.next())) {}

std::string ShellFeature::name() const {
    return "Shell";
}

std::string ShellFeature::featureID() const {
    return m_featureID;
}

void ShellFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "shell_");
}

std::vector<StoredReference> ShellFeature::storedReferences() const {
    return storedList(m_removedFaceIds, StoredReference::Kind::Face, "a face it removes");
}

void ShellFeature::setStoredReference(std::size_t index, std::string name) {
    setStoredListEntry(m_removedFaceIds, index, std::move(name));
}

void ShellFeature::addStoredReference(std::string name) {
    addStoredListEntry(m_removedFaceIds, name);
}

std::map<std::string, double> ShellFeature::parameters() const {
    return {{"thickness", m_thickness}};
}

bool ShellFeature::setParameter(const std::string& name, double value) {
    if (name == "thickness" && std::isfinite(value) && value > 0.0) {
        m_thickness = value;
        return true;
    }
    return false;
}

std::unique_ptr<topo::Solid> ShellFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                   std::string* reason) const {
    if (!inputSolid) return failWith(reason, "there is no body to shell");
    if (m_method == Method::Offset) {
        // The part less its cavity: its faces and their names kept, the
        // cavity's named after them, as this shell's.
        auto offset = model::Shell::executeOffset(*inputSolid, m_thickness, m_removedFaceIds,
                                                  featureID(), naming());
        if (!offset.ok) return failWith(reason, offset.message);
        return std::move(offset.solid);
    }
    auto result = model::Shell::execute(std::move(inputSolid), m_thickness, m_removedFaceIds);
    if (!result.ok) return failWith(reason, result.message);
    if (naming() == model::NamingScheme::Stable && result.solid) {
        // This shell's names, not every shell's (`shell/rim_0`); edges after
        // their faces, not their storage order.
        model::scopeToFeature(*result.solid, featureID());
        model::nameEdgesLogically(*result.solid);
    }
    return std::move(result.solid);
}

std::optional<bool> ShellFeature::applyExactly(BuiltPart& part, const BuildContext& /*context*/,
                                               std::string* reason) const {
    return part.shell(
        m_removedFaceIds,
        [this](const topo::Solid& body, const std::vector<topo::TopologyID>& open) {
            return model::exact::shell(body, m_thickness, open, m_featureID);
        },
        reason);
}

// ---------------------------------------------------------------------------
// FilletFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> FilletFeature::s_nextID{1};

FilletFeature::FilletFeature(std::vector<topo::TopologyID> edgeIds, double radius)
    : m_edgeIds(std::move(edgeIds)),
      m_radius(radius),
      m_featureID("fillet_" + std::to_string(s_nextID.next())) {}

std::string FilletFeature::name() const {
    return "Fillet";
}

std::string FilletFeature::featureID() const {
    return m_featureID;
}

void FilletFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "fillet_");
}

std::vector<StoredReference> FilletFeature::storedReferences() const {
    return blendedList(m_edgeIds, "an edge it rounds");
}

void FilletFeature::setStoredReference(std::size_t index, std::string name) {
    setStoredListEntry(m_edgeIds, index, std::move(name));
}

void FilletFeature::addStoredReference(std::string name) {
    addStoredListEntry(m_edgeIds, name);
}

std::map<std::string, double> FilletFeature::parameters() const {
    return {{"radius", m_radius},
            {"arcSegments", static_cast<double>(arcSegments())},
            {"chordTolerance", m_chordTolerance}};
}

bool FilletFeature::setParameter(const std::string& name, double value) {
    if (name == "radius" && std::isfinite(value) && value > 0.0) {
        m_radius = value;
        return true;
    }
    // Blends are faceted across the arc; one chord is the degenerate case that
    // removes a chamfer's worth of material rather than a fillet's.
    if (name == "arcSegments") {
        if (!countParameter(value, 1, kMaxArcSegments, m_arcSegments)) return false;
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance") return setChordTolerance(m_chordTolerance, value);
    return false;
}

int FilletFeature::arcSegments() const {
    return m_chordTolerance > 0.0
               ? model::FilletOp::arcSegmentsForTolerance(m_radius, m_chordTolerance)
               : m_arcSegments;
}

std::unique_ptr<topo::Solid> FilletFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                    std::string* reason) const {
    if (!inputSolid) return failWith(reason, "there is no body to fillet");
    // With a tolerance, each blend is cut for the arc it spans, which is a
    // quarter turn only at a square edge.
    auto result = model::FilletOp::execute(*inputSolid, m_edgeIds, m_radius, m_featureID,
                                           arcSegments(), naming(), m_chordTolerance);
    if (!result.solid) {
        return failWith(reason, result.errorMessage.empty() ? "the fillet could not be built"
                                                            : result.errorMessage);
    }
    return std::move(result.solid);
}

std::optional<bool> FilletFeature::applyExactly(BuiltPart& part, const BuildContext& /*context*/,
                                                std::string* reason) const {
    return part.blend(
        *this, m_edgeIds,
        [this](const topo::Solid& body, const std::vector<topo::TopologyID>& edges) {
            std::vector<model::exact::BlendEdge> rounded;
            rounded.reserve(edges.size());
            for (const topo::TopologyID& edge : edges) rounded.push_back({edge, m_radius, {}});
            return model::exact::fillet(body, rounded, m_featureID);
        },
        reason);
}

/// What a face of a fillet is cut into at the most. On facets its fineness was across the blend
/// alone, up to 1024 there, by the 32 or so along a rim; it is along the edge as well now, and a
/// tolerance of a hundred-thousandth of a round rim's fillet would ask for over a million.
constexpr std::size_t kMostFacetsOfABlend = 32768;

model::FacetResolution FilletFeature::facetResolution() const {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = 4 * m_arcSegments;
    resolution.chordTolerance = m_chordTolerance;
    resolution.mostFacetsPerFace = kMostFacetsOfABlend;
    resolution.coarsens = true;
    return resolution;
}

// ---------------------------------------------------------------------------
// ChamferFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> ChamferFeature::s_nextID{1};

ChamferFeature::ChamferFeature(std::vector<topo::TopologyID> edgeIds, double distance)
    : m_edgeIds(std::move(edgeIds)),
      m_distance(distance),
      m_featureID("chamfer_" + std::to_string(s_nextID.next())) {}

std::string ChamferFeature::name() const {
    return "Chamfer";
}

std::string ChamferFeature::featureID() const {
    return m_featureID;
}

void ChamferFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "chamfer_");
}

std::vector<StoredReference> ChamferFeature::storedReferences() const {
    return blendedList(m_edgeIds, "an edge it bevels");
}

void ChamferFeature::setStoredReference(std::size_t index, std::string name) {
    setStoredListEntry(m_edgeIds, index, std::move(name));
}

void ChamferFeature::addStoredReference(std::string name) {
    addStoredListEntry(m_edgeIds, name);
}

std::map<std::string, double> ChamferFeature::parameters() const {
    return {{"distance", m_distance}};
}

bool ChamferFeature::setParameter(const std::string& name, double value) {
    if (name == "distance" && std::isfinite(value) && value > 0.0) {
        m_distance = value;
        return true;
    }
    return false;
}

std::unique_ptr<topo::Solid> ChamferFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                     std::string* reason) const {
    if (!inputSolid) return failWith(reason, "there is no body to chamfer");
    auto result = model::ChamferOp::executeEqual(*inputSolid, m_edgeIds, m_distance, m_featureID);
    if (!result.solid) {
        return failWith(reason, result.errorMessage.empty() ? "the chamfer could not be built"
                                                            : result.errorMessage);
    }
    // The edges it did not touch keep their names (the sewer named them all
    // afresh, in the order it met them).
    if (naming() == model::NamingScheme::Stable) {
        model::nameBlendFaces(*result.solid, m_featureID + "/chamfer/");
        model::keepEdgeNames(*result.solid, *inputSolid);
    }
    return std::move(result.solid);
}

std::optional<bool> ChamferFeature::applyExactly(BuiltPart& part, const BuildContext& /*context*/,
                                                 std::string* reason) const {
    return part.blend(
        *this, m_edgeIds,
        [this](const topo::Solid& body, const std::vector<topo::TopologyID>& edges) {
            return model::exact::chamfer(body, edges, m_distance, m_distance, m_featureID);
        },
        reason);
}

// ---------------------------------------------------------------------------
// BooleanFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> BooleanFeature::s_nextID{1};

BooleanFeature::BooleanFeature(model::BooleanType type)
    : m_type(type), m_featureID("boolean_" + std::to_string(s_nextID.next())) {}

std::string BooleanFeature::name() const {
    switch (m_type) {
        case model::BooleanType::Union:
            return "Boolean Union";
        case model::BooleanType::Subtract:
            return "Boolean Subtract";
        case model::BooleanType::Intersect:
            return "Boolean Intersect";
    }
    return "Boolean";
}

std::string BooleanFeature::featureID() const {
    return m_featureID;
}

void BooleanFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "boolean_");
}

std::map<std::string, double> BooleanFeature::parameters() const {
    return {{"operation", static_cast<double>(static_cast<int>(m_type))}};
}

bool BooleanFeature::setParameter(const std::string& name, double value) {
    if (name == "operation") {
        int v = 0;
        if (countParameter(value, 0, 2, v) && value <= 2.0) {
            m_type = static_cast<model::BooleanType>(v);
            return true;
        }
    }
    return false;
}

std::unique_ptr<topo::Solid> BooleanFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                     std::string* reason) const {
    // Which shells of a part in facets are pieces of one body is not known: each is taken for a
    // body. Fewer than two leave nothing to combine, and the part passes through.
    if (!inputSolid) return failWith(reason, "there are no bodies to combine");
    auto bodies = model::Pattern::separate(*inputSolid);
    if (bodies.size() < 2) return inputSolid;

    // Fold in body order: for Subtract the first body is the one cut from.
    auto result = std::move(bodies[0]);
    for (size_t i = 1; i < bodies.size(); ++i) {
        std::string why;
        auto combined = model::BooleanOp::execute(*result, *bodies[i], m_type, &why, naming());
        if (!combined) {
            return failWith(reason, "combining body " + std::to_string(i + 1) + " failed: " + why);
        }
        result = std::move(combined);
    }
    return result;
}

std::optional<bool> BooleanFeature::applyExactly(BuiltPart& part, const BuildContext& /*context*/,
                                                 std::string* reason) const {
    const model::BooleanSeries series;
    return part.combineBodies(m_type, reason);
}

std::vector<std::unique_ptr<topo::Solid>> BooleanFeature::executeMulti(
    std::vector<std::unique_ptr<topo::Solid>> bodies, std::string* reason) const {
    if (bodies.size() < 2) {
        return bodies;  // nothing to combine
    }

    // Fold left-to-right: the first body is the running result (for Subtract it
    // is the target), each later body is combined into it.
    auto accumulator = std::move(bodies[0]);
    for (size_t i = 1; i < bodies.size(); ++i) {
        if (!accumulator || !bodies[i]) continue;
        std::string why;
        accumulator = model::BooleanOp::execute(*accumulator, *bodies[i], m_type, &why, naming());
        if (!accumulator) {
            failWith(reason, "combining body " + std::to_string(i + 1) + " failed: " + why);
            return {};
        }
    }

    std::vector<std::unique_ptr<topo::Solid>> result;
    if (accumulator) {
        result.push_back(std::move(accumulator));
    }
    return result;
}

// ---------------------------------------------------------------------------
// PatternFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> PatternFeature::s_nextID{1};

std::unique_ptr<PatternFeature> PatternFeature::makeLinear(const math::Vec3& direction,
                                                           double spacing, int count,
                                                           std::vector<int> suppressed) {
    std::unique_ptr<PatternFeature> f(new PatternFeature());
    f->m_kind = Kind::Linear;
    f->m_vecA = direction;
    f->m_scalar = spacing;
    f->m_count = std::clamp(count, 1, kMaxPatternCount);
    f->m_suppressed = std::move(suppressed);
    f->m_featureID = "pattern_" + std::to_string(s_nextID.next());
    return f;
}

std::unique_ptr<PatternFeature> PatternFeature::makeCircular(const math::Vec3& axisPoint,
                                                             const math::Vec3& axisDir,
                                                             double angleStepRad, int count,
                                                             std::vector<int> suppressed) {
    std::unique_ptr<PatternFeature> f(new PatternFeature());
    f->m_kind = Kind::Circular;
    f->m_vecA = axisPoint;
    f->m_vecB = axisDir;
    f->m_scalar = angleStepRad;
    f->m_count = std::clamp(count, 1, kMaxPatternCount);
    f->m_suppressed = std::move(suppressed);
    f->m_featureID = "pattern_" + std::to_string(s_nextID.next());
    return f;
}

std::string PatternFeature::name() const {
    return m_kind == Kind::Linear ? "LinearPattern" : "CircularPattern";
}

std::string PatternFeature::featureID() const {
    return m_featureID;
}

void PatternFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "pattern_");
}

std::map<std::string, double> PatternFeature::parameters() const {
    if (m_kind == Kind::Circular) {
        return {{"count", static_cast<double>(m_count)}, {"spacing", m_scalar}};
    }
    return {{"count", static_cast<double>(m_count)},
            {"spacing", m_scalar},
            {"count2", static_cast<double>(m_count2)},
            {"spacing2", m_scalar2}};
}

bool PatternFeature::setParameter(const std::string& name, double value) {
    // The grid's instances together are held to the limit of one pattern.
    if (name == "count") {
        return countParameter(value, 1, std::max(1, kMaxPatternCount / m_count2), m_count);
    }
    if (name == "spacing" && std::isfinite(value)) {
        m_scalar = value;
        return true;
    }
    if (m_kind != Kind::Linear) return false;
    if (name == "count2") {
        return countParameter(value, 1, std::max(1, kMaxPatternCount / m_count), m_count2);
    }
    if (name == "spacing2" && std::isfinite(value)) {
        m_scalar2 = value;
        return true;
    }
    return false;
}

bool PatternFeature::setSecondDirection(const math::Vec3& direction, double spacing, int count) {
    if (m_kind != Kind::Linear || !std::isfinite(spacing)) return false;
    const auto unit = unitDirection(direction);
    if (!unit) return false;
    m_vecC = *unit;
    m_scalar2 = spacing;
    m_count2 = std::clamp(count, 1, std::max(1, kMaxPatternCount / m_count));
    return true;
}

Feature::ParameterKind PatternFeature::parameterKind(const std::string& name) const {
    // A circular pattern's step is the angle between copies.
    if (name == "spacing" && m_kind == Kind::Circular) return ParameterKind::Angle;
    return Feature::parameterKind(name);
}

std::map<std::string, math::Vec3> PatternFeature::vectors() const {
    if (m_kind == Kind::Circular) return {{"axisPoint", m_vecA}, {"axisDirection", m_vecB}};
    return {{"direction", m_vecA}, {"direction2", m_vecC}};
}

bool PatternFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (m_kind == Kind::Circular && name == "axisPoint" && finite(value)) {
        m_vecA = value;
        return true;
    }
    if (m_kind == Kind::Linear && name == "direction2") {
        const auto unit = unitDirection(value);
        if (!unit) return false;
        m_vecC = *unit;
        return true;
    }
    const bool direction = m_kind == Kind::Circular ? name == "axisDirection" : name == "direction";
    if (!direction) return false;
    const auto unit = unitDirection(value);
    if (!unit) return false;
    (m_kind == Kind::Circular ? m_vecB : m_vecA) = *unit;
    return true;
}

std::unique_ptr<topo::Solid> PatternFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                     std::string* reason) const {
    if (!inputSolid) return failWith(reason, "there is no body to pattern");
    // Instances that meet are joined at Stable names under Stable; older
    // documents' patterns join by position, as their references expect.
    const model::NamingScheme join = naming() == model::NamingScheme::Stable
                                         ? model::NamingScheme::Stable
                                         : model::NamingScheme::Positional;
    std::unique_ptr<topo::Solid> solid;
    std::string why;
    if (m_kind == Kind::Circular) {
        solid = model::Pattern::circular(*inputSolid, m_vecA, m_vecB, m_scalar, m_count,
                                         m_suppressed, join, m_together, &why);
    } else if (m_count2 > 1) {
        solid = model::Pattern::grid(*inputSolid, m_vecA, m_scalar, m_count, m_vecC, m_scalar2,
                                     m_count2, m_suppressed, join, m_together, &why);
    } else {
        solid = model::Pattern::linear(*inputSolid, m_vecA, m_scalar, m_count, m_suppressed, join,
                                       m_together, &why);
    }
    // Why the instances would not join, which may say what to change (too
    // many facets: a coarser chord tolerance).
    if (!solid) {
        return failWith(reason,
                        why.empty()
                            ? "overlapping instances could not be merged into one body"
                            : "overlapping instances could not be merged into one body: " + why);
    }
    return solid;
}

// ---------------------------------------------------------------------------
// PrimitiveFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> PrimitiveFeature::s_nextID{1};

namespace {

/// Why master's factory made no primitive, as master said it.
constexpr const char* kNoPrimitive =
    "these dimensions do not make a solid: they must be positive (a cone may have one zero "
    "radius, a torus's tube must be thinner than its ring)";

/// The exact box master's factory made of @p width x @p height x @p depth from @p base, a size
/// of which may be negative: the box on the other side of the base along that axis (Ruling 19).
/// It is the exact box of the sizes' extents from its least corner, each face named for where
/// master's is: `box/left` at x = 0 and `box/right` at x = width, whichever side that is (and so
/// `front` and `back` along y, `bottom` and `top` along z). Null where a size is 0 or not finite.
std::unique_ptr<topo::Solid> exactBox(const geo::Frame& base, double width, double height,
                                      double depth) {
    geo::Frame least = base;
    least.origin = base.origin + base.x * std::min(width, 0.0) + base.y * std::min(height, 0.0) +
                   base.z * std::min(depth, 0.0);
    auto box = model::exact::makeBox(least, std::abs(width), std::abs(height), std::abs(depth));
    if (!box) return nullptr;
    const auto swapNames = [&box](const char* a, const char* b) {
        for (auto& face : box->faces()) {
            const std::string tag = face.topoId.tag();
            if (tag == a) face.topoId = topo::TopologyID::fromTag(b);
            if (tag == b) face.topoId = topo::TopologyID::fromTag(a);
        }
    };
    if (width < 0.0) swapNames("box/left", "box/right");
    if (height < 0.0) swapNames("box/front", "box/back");
    if (depth < 0.0) swapNames("box/bottom", "box/top");
    return box;
}

}  // namespace

std::unique_ptr<PrimitiveFeature> PrimitiveFeature::makeBox(double width, double height,
                                                            double depth) {
    std::unique_ptr<PrimitiveFeature> f(new PrimitiveFeature());
    f->m_kind = Kind::Box;
    f->m_p0 = width;
    f->m_p1 = height;
    f->m_p2 = depth;
    f->m_featureID = "primitive_" + std::to_string(s_nextID.next());
    return f;
}
std::unique_ptr<PrimitiveFeature> PrimitiveFeature::makeCylinder(double radius, double height) {
    std::unique_ptr<PrimitiveFeature> f(new PrimitiveFeature());
    f->m_kind = Kind::Cylinder;
    f->m_p0 = radius;
    f->m_p1 = height;
    f->m_featureID = "primitive_" + std::to_string(s_nextID.next());
    return f;
}
std::unique_ptr<PrimitiveFeature> PrimitiveFeature::makeSphere(double radius) {
    std::unique_ptr<PrimitiveFeature> f(new PrimitiveFeature());
    f->m_kind = Kind::Sphere;
    f->m_p0 = radius;
    f->m_featureID = "primitive_" + std::to_string(s_nextID.next());
    return f;
}
std::unique_ptr<PrimitiveFeature> PrimitiveFeature::makeCone(double bottomRadius, double topRadius,
                                                             double height) {
    std::unique_ptr<PrimitiveFeature> f(new PrimitiveFeature());
    f->m_kind = Kind::Cone;
    f->m_p0 = bottomRadius;
    f->m_p1 = topRadius;
    f->m_p2 = height;
    f->m_featureID = "primitive_" + std::to_string(s_nextID.next());
    return f;
}
std::unique_ptr<PrimitiveFeature> PrimitiveFeature::makeTorus(double majorRadius,
                                                              double minorRadius) {
    std::unique_ptr<PrimitiveFeature> f(new PrimitiveFeature());
    f->m_kind = Kind::Torus;
    f->m_p0 = majorRadius;
    f->m_p1 = minorRadius;
    f->m_featureID = "primitive_" + std::to_string(s_nextID.next());
    return f;
}

std::string PrimitiveFeature::name() const {
    switch (m_kind) {
        case Kind::Box:
            return "Box";
        case Kind::Cylinder:
            return "Cylinder";
        case Kind::Sphere:
            return "Sphere";
        case Kind::Cone:
            return "Cone";
        case Kind::Torus:
            return "Torus";
    }
    return "Primitive";
}

std::string PrimitiveFeature::featureID() const {
    return m_featureID;
}

void PrimitiveFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "primitive_");
}

std::map<std::string, double> PrimitiveFeature::parameters() const {
    std::map<std::string, double> params;
    switch (m_kind) {
        case Kind::Box:
            params = {{"width", m_p0}, {"height", m_p1}, {"depth", m_p2}};
            break;
        case Kind::Cylinder:
            params = {{"radius", m_p0}, {"height", m_p1}};
            break;
        case Kind::Sphere:
            params = {{"radius", m_p0}};
            break;
        case Kind::Cone:
            params = {{"bottomRadius", m_p0}, {"topRadius", m_p1}, {"height", m_p2}};
            break;
        case Kind::Torus:
            params = {{"majorRadius", m_p0}, {"minorRadius", m_p1}};
            break;
    }
    // A box has no curved face; the curved kinds are cut into facets (their
    // faceted copy, stage 3; their shape under the older schemes), so the
    // facet count is a real parameter rather than a display setting. Only
    // they report it.
    if (isFaceted()) {
        params["segments"] = static_cast<double>(segments());
        params["chordTolerance"] = m_chordTolerance;
    }
    return params;
}

bool PrimitiveFeature::setParameter(const std::string& name, double value) {
    if (name == "segments") {
        if (!isFaceted() || !countParameter(value, 3, kMaxFacetSegments, m_segments)) {
            return false;
        }
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance") {
        return isFaceted() && setChordTolerance(m_chordTolerance, value);
    }
    // A size that is not a finite number makes no solid, only one whose
    // every point is undefined.
    if (!std::isfinite(value)) return false;
    switch (m_kind) {
        case Kind::Box:
            if (name == "width") return (m_p0 = value, true);
            if (name == "height") return (m_p1 = value, true);
            if (name == "depth") return (m_p2 = value, true);
            break;
        case Kind::Cylinder:
            if (name == "radius") return (m_p0 = value, true);
            if (name == "height") return (m_p1 = value, true);
            break;
        case Kind::Sphere:
            if (name == "radius") return (m_p0 = value, true);
            break;
        case Kind::Cone:
            if (name == "bottomRadius") return (m_p0 = value, true);
            if (name == "topRadius") return (m_p1 = value, true);
            if (name == "height") return (m_p2 = value, true);
            break;
        case Kind::Torus:
            if (name == "majorRadius") return (m_p0 = value, true);
            if (name == "minorRadius") return (m_p1 = value, true);
            break;
    }
    return false;
}

int PrimitiveFeature::segments() const {
    if (!(m_chordTolerance > 0.0)) return m_segments;
    // The widest circle the facets approximate carries the largest sag.
    double radius = m_p0;
    if (m_kind == Kind::Cone) radius = std::max(m_p0, m_p1);
    if (m_kind == Kind::Torus) radius = m_p0 + m_p1;
    return model::PrimitiveFactory::segmentsForTolerance(radius, m_chordTolerance);
}

model::FacetResolution PrimitiveFeature::facetResolution() const {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = segments();  // a chord tolerance's count already
    if (m_kind == Kind::Sphere) resolution.minorSegments = std::max(2, segments() / 2);
    if (m_kind == Kind::Torus) resolution.minorSegments = std::max(3, segments() / 2);
    return resolution;
}

math::Mat4 PrimitiveFeature::placement() const {
    const math::Vec3 z(0.0, 0.0, 1.0);
    const math::Vec3 to = m_axisDirection.normalized();
    const math::Vec3 turnAxis = z.cross(to);
    const double length = turnAxis.length();
    // By its own length: normalized() gives none for one a hair off z.
    const math::Quaternion turn = math::Quaternion::fromAxisAngle(
        length > 1e-12 ? turnAxis / length : math::Vec3(1.0, 0.0, 0.0),
        std::atan2(length, z.dot(to)));
    return math::Mat4::translation(m_basePoint) * math::Mat4::rotation(turn);
}

std::unique_ptr<topo::Solid> PrimitiveFeature::facetedAsMaster(int n, std::string* reason) const {
    std::unique_ptr<topo::Solid> solid;
    switch (m_kind) {
        case Kind::Box:
            solid = model::PrimitiveFactory::makeBox(m_p0, m_p1, m_p2);
            break;
        case Kind::Cylinder:
            solid = model::PrimitiveFactory::makeCylinder(m_p0, m_p1, n);
            break;
        case Kind::Sphere:
            solid = model::PrimitiveFactory::makeSphere(m_p0, n);
            break;
        case Kind::Cone:
            solid = model::PrimitiveFactory::makeCone(m_p0, m_p1, m_p2, n);
            break;
        case Kind::Torus:
            solid = model::PrimitiveFactory::makeTorus(m_p0, m_p1, n);
            break;
    }
    if (!solid) return failWith(reason, kNoPrimitive);
    if (naming() == model::NamingScheme::Stable) {
        // This feature's names, not the kind's: every box's top was
        // `box/top`, so a second box's was the first's too. Edges after the
        // faces they part, not their storage order.
        model::scopeToFeature(*solid, featureID());
        model::nameFacetsLogically(*solid);  // a cylinder's side is one face, in facets
        model::nameEdgesLogically(*solid);
    }
    if (!isPlaced()) return solid;
    return model::Pattern::transformed(*solid, placement());
}

std::unique_ptr<topo::Solid> PrimitiveFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                       std::string* reason) const {
    return executeWithExact(inFacets({}), std::move(inputSolid), reason).faceted;
}

FeatureOutput PrimitiveFeature::executeWithExact(const BuildContext& context,
                                                 std::unique_ptr<topo::Solid> /*inputSolid*/,
                                                 std::string* reason) const {
    if (naming() != model::NamingScheme::Stable) {
        FeatureOutput out;
        out.faceted = facetedAsMaster(segments(), reason);
        return out;
    }
    // A torus whose tube reaches its axis is refused as master refused it (Ruling 2): the exact
    // primitive's apple is for revolves.
    if (m_kind == Kind::Torus && m_p1 >= m_p0) {
        if (reason) *reason = kNoPrimitive;
        return {};
    }
    // Its seams have the numbers master gave them at the default fineness, whatever its own is; at
    // that one its facets are made with them.
    const auto copy = std::make_shared<std::unique_ptr<topo::Solid>>();
    return FeatureOutput::make(
        context,
        [&](std::string* why) {
            constexpr int kDefault = model::PrimitiveFactory::kDefaultSegments;
            auto built = exactAndFacets(kDefault, why);
            if (built.exact && segments() == kDefault) *copy = std::move(built.faceted);
            return std::move(built.exact);
        },
        [this, copy](std::string* why) {
            if (*copy) return std::exchange(*copy, nullptr);
            return exactAndFacets(why).faceted;
        },
        reason);
}

model::ExactAndBridge PrimitiveFeature::exactAndFacets(std::string* reason) const {
    constexpr int kDefault = model::PrimitiveFactory::kDefaultSegments;
    const int n = segments();
    auto built = exactAndFacets(n, reason);
    if (built.faceted && isFaceted() && n != kDefault) {
        if (const auto named = exactAndFacets(kDefault, nullptr).exact) {
            built.renamed = model::nameSeamsAs(*built.faceted, *built.exact, *named);
        }
    }
    return built;
}

std::map<std::string, std::string> PrimitiveFeature::formerSeams() const {
    if (naming() != model::NamingScheme::Stable || !isFaceted()) return {};
    return exactAndFacets(nullptr).renamed;
}

model::ExactAndBridge PrimitiveFeature::exactAndFacets(int n, std::string* reason) const {
    // Built in the frame master's placement moves its primitive to: the seam along that frame's
    // x, where master's ring starts, so the bridge's vertices are master's.
    const geo::Frame frame = isPlaced() ? geo::Frame{}.transformed(placement()) : geo::Frame{};
    const auto build = [&](std::string& why) {
        why =
            "these dimensions do not make a solid: they must be positive (a cone may have one "
            "zero radius)";
        std::unique_ptr<topo::Solid> exact;
        switch (m_kind) {
            case Kind::Box:
                exact = exactBox(frame, m_p0, m_p1, m_p2);
                break;
            case Kind::Cylinder:
                exact = model::exact::makeCylinder(frame, m_p0, m_p1);
                break;
            case Kind::Sphere:
                exact = model::exact::makeSphere(frame, m_p0);
                break;
            case Kind::Cone:
                exact = model::exact::makeCone(frame, m_p0, m_p1, m_p2);
                break;
            case Kind::Torus:
                exact = model::exact::makeTorus(frame, m_p0, m_p1);
                break;
        }
        if (!exact) return exact;
        // This feature's names (`<featureID>/side`), its edges after the faces they part.
        model::scopeToFeature(*exact, featureID());
        model::nameEdgesLogically(*exact);
        return exact;
    };
    // The faceted body is master's own primitive, as its Stable path built, named and placed it,
    // named as the bridge names the same places (Ruling 44).
    // No copy is cut for its names (Ruling 45), so no resolution or description of master's
    // primitive is read.
    const auto own = [this, n](std::string& why) { return facetedAsMaster(n, &why); };
    return model::buildWithBridge(build, {}, {}, reason, own);
}

bool PrimitiveFeature::isPlaced() const {
    return m_basePoint.length() > 0.0 ||
           (m_axisDirection - math::Vec3(0.0, 0.0, 1.0)).length() > 1e-12;
}

std::map<std::string, math::Vec3> PrimitiveFeature::vectors() const {
    return {{"basePoint", m_basePoint}, {"axisDirection", m_axisDirection}};
}

bool PrimitiveFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (name == "basePoint" && finite(value)) {
        m_basePoint = value;
        return true;
    }
    if (name != "axisDirection") return false;
    const auto unit = unitDirection(value);
    if (!unit) return false;
    m_axisDirection = *unit;
    return true;
}

math::IdCounter<int> DatumFeature::s_nextID{1};

std::unique_ptr<DatumFeature> DatumFeature::makePlane(const model::DatumPlane& plane) {
    std::unique_ptr<DatumFeature> f(new DatumFeature());
    f->m_kind = DatumKind::Plane;
    f->m_origin = plane.origin;
    f->m_dirA = plane.normal;
    f->m_dirB = plane.xAxis;
    f->m_featureID = "datum_" + std::to_string(s_nextID.next());
    return f;
}

std::unique_ptr<DatumFeature> DatumFeature::makeAxis(const model::DatumAxis& axis) {
    std::unique_ptr<DatumFeature> f(new DatumFeature());
    f->m_kind = DatumKind::Axis;
    f->m_origin = axis.origin;
    f->m_dirA = axis.direction;
    f->m_featureID = "datum_" + std::to_string(s_nextID.next());
    return f;
}

std::unique_ptr<DatumFeature> DatumFeature::makePoint(const model::DatumPoint& point) {
    std::unique_ptr<DatumFeature> f(new DatumFeature());
    f->m_kind = DatumKind::Point;
    f->m_origin = point.position;
    f->m_featureID = "datum_" + std::to_string(s_nextID.next());
    return f;
}

std::string DatumFeature::name() const {
    switch (m_kind) {
        case DatumKind::Plane:
            return "DatumPlane";
        case DatumKind::Axis:
            return "DatumAxis";
        case DatumKind::Point:
            return "DatumPoint";
    }
    return "Datum";
}

std::string DatumFeature::featureID() const {
    return m_featureID;
}

void DatumFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "datum_");
}

model::DatumPlane DatumFeature::asPlane() const {
    return model::DatumPlane{m_origin, m_dirA, m_dirB};
}

model::DatumAxis DatumFeature::asAxis() const {
    return model::DatumAxis{m_origin, m_dirA};
}

model::DatumPoint DatumFeature::asPoint() const {
    return model::DatumPoint{m_origin};
}

std::unique_ptr<topo::Solid> DatumFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                   std::string* /*reason*/) const {
    // Non-geometric: pass the body through unchanged. The feature tree skips
    // construction features when building, so this is only reached if called
    // directly.
    return inputSolid;
}

// ---------------------------------------------------------------------------
// ImportedBodyFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> ImportedBodyFeature::s_nextID{1};

struct ImportedBodyFeature::FlatFaces {
    std::mutex lock;
    std::shared_ptr<const FlatBody> made;
};

ImportedBodyFeature::ImportedBodyFeature(std::shared_ptr<const topo::Solid> solid,
                                         std::string source)
    : m_flat(std::make_shared<FlatFaces>()),
      m_solid(std::move(solid)),
      m_source(std::move(source)),
      m_featureID("imported_" + std::to_string(s_nextID.next())) {}

void ImportedBodyFeature::restoreFeatureID(const std::string& id) {
    m_featureID = id;
    bumpCounter(s_nextID, id, "imported_");
}

void ImportedBodyFeature::nameFaces(topo::Solid& body) const {
    int index = 0;
    for (auto& face : body.faces()) {
        face.topoId = topo::TopologyID::make(m_featureID, "face:" + std::to_string(index++));
    }
}

void ImportedBodyFeature::nameEdges(topo::Solid& body) const {
    if (naming() == model::NamingScheme::Stable) {
        model::nameEdgesLogically(body);
    } else {
        model::nameEdgesByFaces(body);
    }
}

bool ImportedBodyFeature::isReadExactly() const {
    return m_solid && !m_solid->faces().empty() &&
           std::all_of(m_solid->faces().begin(), m_solid->faces().end(),
                       [](const topo::Face& f) { return !f.alive || f.exactSurface != nullptr; });
}

bool ImportedBodyFeature::isInFlatFaces() const {
    return !isReadExactly() && m_solid && !m_solid->faces().empty() && flatBody()->solid != nullptr;
}

void ImportedBodyFeature::shareFlatFaces(std::shared_ptr<FlatFaces> others) {
    if (others != nullptr) m_flat = std::move(others);
}

std::shared_ptr<const ImportedBodyFeature::FlatBody> ImportedBodyFeature::flatBody() const {
    // Held while it is made: another build that wants it waits for it, which is sooner than its
    // own.
    const std::lock_guard<std::mutex> lock(m_flat->lock);
    const std::shared_ptr<const FlatBody>& kept = m_flat->made;
    if (kept != nullptr && kept->featureID == m_featureID && kept->naming == naming()) return kept;
    const auto body = model::Pattern::transformed(*m_solid, math::Mat4::identity());
    nameFaces(*body);
    model::exact::FlatForm flat =
        model::exact::flatForm(*body, [this](topo::Solid& facets) { nameEdges(facets); });
    auto made = std::make_shared<FlatBody>();
    made->featureID = m_featureID;
    made->naming = naming();
    made->solid = std::move(flat.solid);
    made->problem = std::move(flat.problem);
    if (!model::BooleanCancellation::requested()) m_flat->made = made;
    return made;
}

std::unique_ptr<topo::Solid> ImportedBodyFeature::exactBody(std::string* reason) const {
    if (!m_solid || m_solid->faces().empty())
        return failWith(reason, "the imported body is missing");
    if (!isReadExactly()) {
        const auto flat = flatBody();
        if (flat->solid == nullptr) return failWith(reason, flat->problem);
        return model::Pattern::transformed(*flat->solid, math::Mat4::identity());
    }
    auto body = model::Pattern::transformed(*m_solid, math::Mat4::identity());
    nameFaces(*body);
    nameEdges(*body);
    return body;
}

std::unique_ptr<topo::Solid> ImportedBodyFeature::execute(
    std::unique_ptr<topo::Solid> /*inputSolid*/, std::string* reason) const {
    if (!m_solid) return failWith(reason, "the imported body is missing");
    // One in flat faces is its own facets.
    if (!isReadExactly() && !m_solid->faces().empty()) {
        if (const auto flat = flatBody(); flat->solid != nullptr) {
            auto faceted = model::facetExact(*flat->solid, model::FacetResolution{});
            if (faceted.solid) return std::move(faceted.solid);
        }
    }
    auto body = model::Pattern::transformed(*m_solid, math::Mat4::identity());
    nameFaces(*body);
    // Its curved faces in facets, as the kernel makes its own (Phase 141): a
    // cylinder's face bounded by two circles is no loop of points to measure,
    // cut or draw. The body as read where that cannot be done; the import
    // said so.
    auto faceted = model::facetCurved(*body);
    if (faceted.solid) body = std::move(faceted.solid);
    nameEdges(*body);
    return body;
}

FeatureOutput ImportedBodyFeature::executeWithExact(const BuildContext& context,
                                                    std::unique_ptr<topo::Solid> inputSolid,
                                                    std::string* reason) const {
    FeatureOutput out;
    if (context.form != BuildContext::Form::Facets) out.exact = exactBody();
    if (out.exact && context.form == BuildContext::Form::Exact) {
        out.facets = [this](std::string* why) { return execute(nullptr, why); };
        return out;
    }
    out.faceted = executeIn(context, std::move(inputSolid), reason);
    if (!out.faceted) return {};
    return out;
}

// ---------------------------------------------------------------------------
// FeatureTree
// ---------------------------------------------------------------------------

void FeatureTree::addFeature(std::unique_ptr<Feature> feature) {
    m_features.push_back(std::move(feature));
    ++m_revision;
}

void FeatureTree::insertFeature(size_t index, std::unique_ptr<Feature> feature) {
    index = std::min(index, m_features.size());
    m_features.insert(m_features.begin() + static_cast<ptrdiff_t>(index), std::move(feature));
    if (m_rollbackIndex >= 0 && static_cast<int>(index) <= m_rollbackIndex) ++m_rollbackIndex;
    ++m_revision;
}

void FeatureTree::removeFeature(size_t index) {
    takeFeature(index);
}

std::unique_ptr<Feature> FeatureTree::takeFeature(size_t index) {
    assert(index < m_features.size());
    auto feature = std::move(m_features[index]);
    m_features.erase(m_features.begin() + static_cast<ptrdiff_t>(index));
    if (m_features.empty()) {
        m_rollbackIndex = -1;
    } else if (m_rollbackIndex >= 0 && static_cast<int>(index) <= m_rollbackIndex) {
        // The features before the removed one stay active. (When the removed
        // one was the only active feature, the one after it takes its place:
        // "nothing active" is not a state the index can express.)
        m_rollbackIndex = std::max(0, m_rollbackIndex - 1);
    }
    ++m_revision;
    return feature;
}

std::optional<size_t> FeatureTree::indexOf(const Feature* feature) const {
    for (size_t i = 0; i < m_features.size(); ++i) {
        if (m_features[i].get() == feature) return i;
    }
    return std::nullopt;
}

std::optional<size_t> FeatureTree::indexOfId(const std::string& featureId) const {
    for (size_t i = 0; i < m_features.size(); ++i) {
        if (m_features[i] && m_features[i]->featureID() == featureId) return i;
    }
    return std::nullopt;
}

void FeatureTree::setRollbackIndex(int index) {
    if (index == m_rollbackIndex) return;
    m_rollbackIndex = index;
    ++m_revision;
}

size_t FeatureTree::featureCount() const {
    return m_features.size();
}

const Feature* FeatureTree::feature(size_t index) const {
    assert(index < m_features.size());
    return m_features[index].get();
}

Feature* FeatureTree::feature(size_t index) {
    assert(index < m_features.size());
    return m_features[index].get();
}

ChangedSince FeatureTree::changedSince(const std::vector<const Feature*>& built,
                                       const Feature* keeper) const {
    ChangedSince since;
    const auto end = keeper == nullptr
                         ? m_former.end()
                         : std::find_if(m_former.begin(), m_former.end(),
                                        [id = keeper->featureID()](const FormerFeature& former) {
                                            return former.id == id;
                                        });
    auto last = built.begin();
    for (auto former = m_former.begin(); former != end; ++former) {
        const auto now = std::find_if(
            built.begin(), built.end(),
            [&former](const Feature* feature) { return feature->featureID() == former->id; });
        if (now == built.end()) {
            if (former->stood || keeper == nullptr) since.gone.push_back(former->id);
            continue;
        }
        since.moved = since.moved || now < last;
        last = std::max(last, now);
    }
    return since;
}

void FeatureTree::clear() {
    m_features.clear();
    m_former.clear();
    m_rollbackIndex = -1;
    ++m_revision;
}

namespace {

/// Run a feature, turning an exception from the kernel (the NURBS constructors
/// throw on invalid input, for one) into a failure with its reason, instead of
/// letting it unwind into the caller — ultimately the Qt event loop, which
/// cannot carry an exception and would terminate the application.
FeatureOutput executeContained(const Feature& feat, std::unique_ptr<topo::Solid> input,
                               std::string* reason, const BuildContext& context) {
    try {
        return feat.executeWithExact(context, std::move(input), reason);
    } catch (const std::exception& e) {
        if (reason) *reason = e.what();
    } catch (...) {
        if (reason) *reason = "unknown error";
    }
    return {};
}

/// executeMulti() for buildBodies(), which has no way to say why a feature
/// failed: a combine that throws leaves no bodies, as one that fails does.
std::vector<std::unique_ptr<topo::Solid>> executeMultiContained(
    const Feature& feat, std::vector<std::unique_ptr<topo::Solid>> bodies) {
    try {
        return feat.executeMulti(std::move(bodies), nullptr);
    } catch (...) {
        return {};
    }
}

/// Whether a feature takes part in the build. Reference geometry (datums) has
/// no effect on the solid, and a suppressed feature is left out.
bool takesPart(const Feature& feature) {
    return !feature.isConstruction() && !feature.isSuppressed();
}

/// The sketches made ready so far in one build (Phase 157), by id.
using Placed = std::map<uint64_t, std::shared_ptr<Sketch>>;

/// Whether @p sketch has an edge of the part projected into it.
bool projects(const Sketch& sketch) {
    return std::any_of(sketch.entities().begin(), sketch.entities().end(),
                       [](const auto& entity) { return !entity->sourceEdge().empty(); });
}

/// Each edge projected into @p sketch drawn again from @p part, where the sketch now is: the same
/// entity (its id, its style) in the edge's shape now. An edge that is gone leaves construction
/// geometry where it was; one that shapes the part fails it, false and why.
bool projectAgain(Sketch& sketch, const BuildContext& part, std::string* reason) {
    // Taken first: each is replaced in the drawing as it is drawn again.
    std::vector<std::shared_ptr<draft::DraftEntity>> projected;
    for (const auto& entity : sketch.entities()) {
        if (!entity->sourceEdge().empty()) projected.push_back(entity);
    }
    for (const auto& entity : projected) {
        const std::string& edge = entity->sourceEdge();
        // One drawn as a polyline stays one: what is made of it is made of its sides.
        const auto as = dynamic_cast<const draft::DraftPolyline*>(entity.get()) != nullptr
                            ? model::ProjectedAs::Polyline
                            : model::ProjectedAs::Curve;
        std::string why = "is not there: there is no part before it";
        auto again = !part.solids().empty()
                         ? model::projectEdge(part.solidsWith(edge), edge, sketch.plane(), &why, as)
                         : nullptr;
        if (!again) {
            if (entity->construction()) continue;  // a guide only: it stays
            if (reason) {
                *reason = "sketch '" + sketch.name() + "' has the part's edge " + edge +
                          " projected into it, and it " + why;
            }
            return false;
        }
        again->setId(entity->id());
        again->copyStyleFrom(*entity);
        again->setSourceEdge(edge);
        sketch.drawing().replaceEntity(entity->id(), std::move(again));
    }
    return true;
}

/// Each sketch @p feature is made from made ready for it, as @p part stands
/// before it: placed on the face it follows, and the edges projected into
/// it projected again. Once in a build, by the first feature made from it
/// (a pattern builds its feature again against a later part; a second
/// feature from the sketch builds on it as it was made ready). False, and
/// why, when a face is not there or not flat, or an edge that shapes the
/// part is gone.
bool prepareSketches(const Feature& feature, const BuildContext& part, Placed& placed,
                     std::string* reason) {
    for (const auto& sketch : feature.sketches()) {
        if (!sketch || placed.count(sketch->id()) != 0) continue;
        const bool follows = !sketch->face().empty();
        if (!follows && !projects(*sketch)) continue;
        if (follows) {
            const std::string on =
                "sketch '" + sketch->name() + "' is on a face (" + sketch->face() + ")";
            if (part.solids().empty()) {
                if (reason) *reason = on + ", and there is no part before it";
                return false;
            }
            std::string why;
            const auto face =
                model::planeOfFace(part.solidsWith(sketch->face()), sketch->face(), &why);
            if (!face) {
                if (reason) *reason = on + " that " + why;
                return false;
            }
            sketch->placeOn(face->origin, face->normal);
        }
        if (!projectAgain(*sketch, part, reason)) return false;
        placed[sketch->id()] = sketch;
    }
    return true;
}

/// Feature::applyExactly() on @p part, which is gone where that fails: some of what the feature
/// does may have been done to it.
std::optional<bool> appliedExactly(const Feature& feature, BuiltPart& part,
                                   const BuildContext& context, std::string* reason) {
    std::optional<bool> worked = false;
    try {
        worked = feature.applyExactly(part, context, reason);
    } catch (const std::exception& e) {
        if (reason) *reason = e.what();
    } catch (...) {
        if (reason) *reason = "unknown error";
    }
    if (worked && !*worked) part = {};
    return worked;
}

/// One step of the regeneration rule every build path shares: a creating
/// feature builds a tool body, combined with the part by its operation; any
/// other feature transforms the part: an exact one's bodies where it can
/// (Feature::applyExactly), else its facets.
///
/// Nothing escapes it. The feature itself is contained (executeContained),
/// but combining its body with the part (collecting a new body, checking the
/// result) is kernel code too, and an exception from it would unwind through
/// every build: out of a worker, or out of a trial build that has put the
/// feature into the tree and not yet taken it out.
Applied applyFeature(const Feature& feature, BuiltPart& part, std::string* reason,
                     const std::vector<const Feature*>& before, Placed& placed) {
    try {
        BuildContext context = part.context();
        context.before = before;
        if (!prepareSketches(feature, context, placed, reason)) return Applied::NoBody;
        if (feature.createsNewBody()) {
            FeatureOutput made = executeContained(feature, nullptr, reason, context);
            return part.combine(feature, std::move(made), reason);
        }
        if (part.exact()) {
            if (const auto worked = appliedExactly(feature, part, context, reason)) {
                return *worked ? Applied::Done : Applied::Failed;
            }
        }
        std::unique_ptr<topo::Solid> input;
        if (!part.empty()) {
            input = part.takeFacets(reason);
            if (!input) return Applied::NotCut;
        }
        BuildContext alone;  // the body is the feature's input
        alone.before = before;
        auto result = checked(
            executeContained(feature, std::move(input), reason, inFacets(std::move(alone))).faceted,
            reason);
        if (!result) return Applied::Failed;
        // A shell cuts its hollow out by one.
        const bool combines = feature.consumesAllBodies() || makesCopies(feature) ||
                              dynamic_cast<const ShellFeature*>(&feature) != nullptr;
        part.become(std::move(result), combines           ? BuiltPart::ByFacets::Boolean
                                       : feature.blends() ? BuiltPart::ByFacets::Blend
                                                          : BuiltPart::ByFacets::Else);
        return Applied::Done;
    } catch (const std::exception& e) {
        if (reason) *reason = e.what();
    } catch (...) {
        if (reason) *reason = "unknown error";
    }
    return Applied::Failed;
}

/// The feature named @p id for a pattern or a mirror (@p by) to repeat (@p act), of those before
/// it; null, and why in @p reason, where it is not there or adds and cuts nothing.
const Feature* targetNamed(const std::string& id, const std::vector<const Feature*>& before,
                           const char* act, const char* acted, const char* by,
                           std::string* reason) {
    const Feature* target = nullptr;
    for (const Feature* feature : before) {
        if (feature->featureID() == id) target = feature;
    }
    std::string why;
    if (target == nullptr) {
        why = std::string("the feature to ") + act + " (" + id + ") is not before the " + by +
              ", or is suppressed";
    } else if (!target->createsNewBody()) {
        why = target->name() + " cannot be " + acted +
              ": only a feature that adds or cuts material can be";
    }
    if (why.empty()) return target;
    if (reason) *reason = std::move(why);
    return nullptr;
}

/// Combines copies of what each of @p targets makes with the exact part @p part, the first of
/// them as the part stands, the next as that leaves it.
bool addCopiesOf(const std::vector<const Feature*>& targets, const std::vector<CopyAt>& copies,
                 BuiltPart& part, const BuildContext& context, const char* act,
                 std::string* reason) {
    for (const Feature* target : targets) {
        // Its body as it was built: against the part as it stands now, for one that goes through
        // all of it.
        BuildContext now = part.context();
        now.before = context.before;
        std::string why;
        FeatureOutput made = target->executeWithExact(now, nullptr, &why);
        if (!made.exact) {
            if (reason) *reason = target->name() + " to " + act + ": " + why;
            return false;
        }
        if (!part.addCopies(*target, std::move(made), copies, reason)) return false;
    }
    return true;
}

}  // namespace

void PatternFeature::setTargets(std::vector<std::string> targets) {
    m_targets.clear();
    for (auto& id : targets) {
        if (std::find(m_targets.begin(), m_targets.end(), id) == m_targets.end()) {
            m_targets.push_back(std::move(id));
        }
    }
}

math::Mat4 PatternFeature::instanceTransform(int k) const {
    const double at = static_cast<double>(k);
    if (m_kind == Kind::Linear) {
        // Column k % count of row k / count: whole rows, as an int.
        const int whole = k / m_count;
        const double column = static_cast<double>(k % m_count);
        const double row = static_cast<double>(whole);
        return math::Mat4::translation(m_vecA.normalized() * (m_scalar * column) +
                                       m_vecC.normalized() * (m_scalar2 * row));
    }
    return math::Mat4::translation(m_vecA) *
           math::Mat4::rotation(
               math::Quaternion::fromAxisAngle(m_vecB.normalized(), m_scalar * at)) *
           math::Mat4::translation(m_vecA * -1.0);
}

std::unique_ptr<topo::Solid> PatternFeature::executeIn(const BuildContext& context,
                                                       std::unique_ptr<topo::Solid> inputSolid,
                                                       std::string* reason) const {
    // The cuts or joins of all its copies share one budget: 10,000 copies,
    // each well within its own limits, took hours.
    const model::BooleanSeries series;
    if (m_targets.empty()) return execute(std::move(inputSolid), reason);
    if (!inputSolid) return failWith(reason, "there is no body to pattern");
    std::unique_ptr<topo::Solid> part = std::move(inputSolid);
    for (const std::string& id : m_targets) {
        const Feature* target =
            targetNamed(id, context.before, "repeat", "repeated", "pattern", reason);
        if (!target) return nullptr;
        // Its body as it was built: against the part as it stands now, for
        // one that goes through all of it.
        BuildContext targetContext;
        targetContext.part = part.get();
        targetContext.before = context.before;
        std::string why;
        auto tool = target->executeIn(targetContext, nullptr, &why);
        if (!tool) return failWith(reason, target->name() + " to repeat: " + why);
        std::vector<std::unique_ptr<topo::Solid>> copies;
        for (int k = 1; k < instanceCount(); ++k) {
            if (std::find(m_suppressed.begin(), m_suppressed.end(), k) != m_suppressed.end()) {
                continue;
            }
            // Heard between copies, as the whole-part pattern hears it.
            if (model::BooleanCancellation::requested()) return failWith(reason, "cancelled");
            auto copy = model::Pattern::transformed(*tool, instanceTransform(k));
            // Each copy's faces and edges named as this pattern's instance k.
            // By this pattern, not "pattern" as a whole-part pattern names
            // them: two patterns of one separate body would otherwise make
            // copies named alike, and nothing after renames them apart.
            for (auto& face : copy->faces()) {
                if (face.topoId.isValid()) face.topoId = face.topoId.child(featureID(), k);
            }
            for (auto& edge : copy->edges()) {
                if (edge.topoId.isValid()) edge.topoId = edge.topoId.child(featureID(), k);
            }
            copies.push_back(std::move(copy));
        }
        // Copies clear of one another are one tool, combined with the part
        // at once: a cut or a join of each in turn rebuilt, merged and sewed
        // all of the part for every copy, and a plate of 100 holes took 13
        // s, 400 holes minutes. Cutting their union is cutting each, and
        // joining it joining each; an intersection is not, and copies that
        // meet would be one tool of overlapping skins, which the CSG cannot
        // read. Positional names follow the order of the cuts, and a pattern
        // from an older file keeps its cuts in turn (combinesTogether()).
        const BodyOperation operation = target->operation();
        if (m_together && copies.size() > 1 && model::namesFromGeometry(naming()) &&
            (operation == BodyOperation::Cut || operation == BodyOperation::Join) &&
            apart(copies)) {
            auto together = std::make_unique<topo::Solid>();
            for (const auto& copy : copies) {
                model::Pattern::append(*together, *copy, math::Mat4::identity());
            }
            part = combineFacets(operation, std::move(part), std::move(together), reason, naming());
            if (!part) return nullptr;
            continue;
        }
        for (auto& copy : copies) {
            part = combineFacets(operation, std::move(part), std::move(copy), reason, naming());
            if (!part) return nullptr;
        }
    }
    return part;
}

std::optional<bool> PatternFeature::applyExactly(BuiltPart& part, const BuildContext& context,
                                                 std::string* reason) const {
    // All its copies share one budget, as in facets.
    const model::BooleanSeries series;
    std::vector<const Feature*> targets;
    for (const std::string& id : m_targets) {
        targets.push_back(targetNamed(id, context.before, "repeat", "repeated", "pattern", reason));
        if (targets.back() == nullptr) return false;
    }
    // A copy where another already is, or the original, adds nothing to what they make together: a
    // pattern of no spacing made thousands. (A repeat is found among the first few.)
    const std::set<int> suppressed(m_suppressed.begin(), m_suppressed.end());
    const bool original = !targets.empty() || suppressed.count(0) == 0;
    std::vector<math::Mat4> there;
    if (original) there.push_back(instanceTransform(0));
    std::vector<CopyAt> copies;
    for (int k = original ? 1 : 0; k < instanceCount(); ++k) {
        if (suppressed.count(k) != 0) continue;
        const math::Mat4 at = instanceTransform(k);
        if (std::any_of(there.begin(), there.end(), [&at](const math::Mat4& one) {
                return model::Pattern::samePlace(one, at);
            })) {
            continue;
        }
        if (there.size() < 64) there.push_back(at);
        // Those of the whole part are named as they always were; a feature's by the pattern, or
        // two patterns of one separate body would make copies named alike.
        copies.push_back({at, targets.empty() ? "pattern" : featureID(), k});
    }
    if (!targets.empty()) return addCopiesOf(targets, copies, part, context, "repeat", reason);
    if (!original && copies.empty()) {
        failWith(reason, "every instance of it is left out");
        return false;
    }
    std::string why;
    if (part.addCopiesOfPart(copies, original, &why)) return true;
    failWith(reason, "the instances could not be merged into one body: " + why);
    return false;
}

// ---------------------------------------------------------------------------
// MirrorFeature (Phase 162)
// ---------------------------------------------------------------------------

math::IdCounter<int> MirrorFeature::s_nextID{1};

std::unique_ptr<MirrorFeature> MirrorFeature::make(const math::Vec3& planePoint,
                                                   const math::Vec3& planeNormal) {
    std::unique_ptr<MirrorFeature> f(new MirrorFeature());
    f->m_point = planePoint;
    if (const auto unit = unitDirection(planeNormal)) f->m_normal = *unit;
    f->m_featureID = "mirror_" + std::to_string(s_nextID.next());
    return f;
}

void MirrorFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "mirror_");
}

std::map<std::string, math::Vec3> MirrorFeature::vectors() const {
    return {{"planePoint", m_point}, {"planeNormal", m_normal}};
}

bool MirrorFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (name == "planePoint" && finite(value)) {
        m_point = value;
        return true;
    }
    if (name != "planeNormal") return false;
    const auto unit = unitDirection(value);
    if (!unit) return false;
    m_normal = *unit;
    return true;
}

bool MirrorFeature::setReference(const std::string& name, const std::string& value) {
    if (name != "planeFace") return false;
    m_face = value;
    return true;
}

std::vector<StoredReference> MirrorFeature::storedReferences() const {
    return {{StoredReference::Kind::Face, m_face, "the face it mirrors in", /*anyPiece=*/true}};
}

void MirrorFeature::setStoredReference(std::size_t index, std::string name) {
    if (index == 0) m_face = std::move(name);
}

void MirrorFeature::setTargets(std::vector<std::string> targets) {
    m_targets.clear();
    for (auto& id : targets) {
        if (std::find(m_targets.begin(), m_targets.end(), id) == m_targets.end()) {
            m_targets.push_back(std::move(id));
        }
    }
}

std::optional<math::Mat4> MirrorFeature::mirrorIn(const std::vector<const topo::Solid*>& part,
                                                  std::string* why) const {
    if (m_face.empty()) return math::Mat4::reflection(m_point, m_normal);
    const auto plane = model::planeOfFace(part, m_face, why);
    if (!plane) return std::nullopt;
    return math::Mat4::reflection(plane->origin, plane->normal);
}

void MirrorFeature::nameImage(topo::Solid& image) const {
    for (auto& face : image.faces()) {
        if (face.topoId.isValid()) face.topoId = face.topoId.child(featureID(), 1);
    }
    for (auto& edge : image.edges()) {
        if (edge.topoId.isValid()) edge.topoId = edge.topoId.child(featureID(), 1);
    }
}

std::unique_ptr<topo::Solid> MirrorFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                    std::string* reason) const {
    return executeIn(BuildContext{}, std::move(inputSolid), reason);
}

std::unique_ptr<topo::Solid> MirrorFeature::executeIn(const BuildContext& context,
                                                      std::unique_ptr<topo::Solid> inputSolid,
                                                      std::string* reason) const {
    if (!inputSolid) return failWith(reason, "there is no body to mirror");
    std::string why;
    const auto mirror = mirrorIn({inputSolid.get()}, &why);
    if (!mirror) return failWith(reason, "the plane to mirror in: " + why);
    std::unique_ptr<topo::Solid> part = std::move(inputSolid);
    if (m_targets.empty()) {
        // The whole part and its image, one body where they meet.
        auto image = model::Pattern::transformed(*part, *mirror);
        nameImage(*image);
        return combineFacets(BodyOperation::Join, std::move(part), std::move(image), reason,
                             naming());
    }
    for (const std::string& id : m_targets) {
        const Feature* target =
            targetNamed(id, context.before, "mirror", "mirrored", "mirror", reason);
        if (!target) return nullptr;
        // Its body as it was built, against the part as it stands now, as a
        // pattern repeats it.
        BuildContext targetContext;
        targetContext.part = part.get();
        targetContext.before = context.before;
        auto tool = target->executeIn(targetContext, nullptr, &why);
        if (!tool) return failWith(reason, target->name() + " to mirror: " + why);
        auto image = model::Pattern::transformed(*tool, *mirror);
        nameImage(*image);
        part =
            combineFacets(target->operation(), std::move(part), std::move(image), reason, naming());
        if (!part) return nullptr;
    }
    return part;
}

std::optional<bool> MirrorFeature::applyExactly(BuiltPart& part, const BuildContext& context,
                                                std::string* reason) const {
    const model::BooleanSeries series;
    std::string why;
    const auto mirror = mirrorIn(context.solidsWith(m_face), &why);
    if (!mirror) {
        failWith(reason, "the plane to mirror in: " + why);
        return false;
    }
    const std::vector<CopyAt> image{{*mirror, featureID(), 1}};
    if (m_targets.empty()) return part.addCopiesOfPart(image, true, reason);
    std::vector<const Feature*> targets;
    for (const std::string& id : m_targets) {
        targets.push_back(targetNamed(id, context.before, "mirror", "mirrored", "mirror", reason));
        if (targets.back() == nullptr) return false;
    }
    return addCopiesOf(targets, image, part, context, "mirror", reason);
}

// ---------------------------------------------------------------------------
// HoleFeature (Phase 162)
// ---------------------------------------------------------------------------

math::IdCounter<int> HoleFeature::s_nextID{1};

std::unique_ptr<HoleFeature> HoleFeature::make(const std::string& face, const math::Vec3& position,
                                               double diameter, double depth) {
    std::unique_ptr<HoleFeature> f(new HoleFeature());
    f->m_face = face;
    f->m_position = position;
    if (diameter > 0.0) f->m_diameter = diameter;
    if (depth > 0.0) f->m_depth = depth;
    f->setOperation(BodyOperation::Cut);
    f->m_featureID = "hole_" + std::to_string(s_nextID.next());
    return f;
}

void HoleFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "hole_");
}

model::FacetResolution HoleFeature::facetResolution() const {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = m_segments;
    return resolution;
}

std::map<std::string, double> HoleFeature::parameters() const {
    return {{"type", static_cast<double>(m_type)},
            {"extent", static_cast<double>(m_extent)},
            {"diameter", m_diameter},
            {"depth", m_depth},
            {"boreDiameter", m_boreDiameter},
            {"boreDepth", m_boreDepth},
            {"sinkDiameter", m_sinkDiameter},
            {"sinkAngle", m_sinkAngle},
            {"pointAngle", m_pointAngle},
            {"segments", static_cast<double>(m_segments)}};
}

bool HoleFeature::setParameter(const std::string& name, double value) {
    if (name == "type") {
        int code = 0;
        if (!countParameter(value, 0, static_cast<int>(Type::Countersink), code)) return false;
        m_type = static_cast<Type>(code);
        return true;
    }
    if (name == "extent") {
        int code = 0;
        if (!countParameter(value, 0, static_cast<int>(Extent::UpToFace), code)) return false;
        m_extent = static_cast<Extent>(code);
        return true;
    }
    if (name == "segments") return countParameter(value, 3, kMaxFacetSegments, m_segments);
    // Sizes are more than nothing; a point's angle may be 0 (a flat bottom),
    // a countersink's may not; neither reaches a half turn.
    double* size = name == "diameter"       ? &m_diameter
                   : name == "depth"        ? &m_depth
                   : name == "boreDiameter" ? &m_boreDiameter
                   : name == "boreDepth"    ? &m_boreDepth
                   : name == "sinkDiameter" ? &m_sinkDiameter
                                            : nullptr;
    if (size != nullptr) {
        if (!(std::isfinite(value) && value > 0.0)) return false;
        *size = value;
        return true;
    }
    if (name == "sinkAngle" || name == "pointAngle") {
        const bool flat = name == "pointAngle" && value == 0.0;
        if (!(std::isfinite(value) && value < math::kPi && (value > 0.0 || flat))) return false;
        (name == "sinkAngle" ? m_sinkAngle : m_pointAngle) = value;
        return true;
    }
    return false;
}

Feature::ParameterKind HoleFeature::parameterKind(const std::string& name) const {
    if (name == "type" || name == "extent") return ParameterKind::Choice;
    if (name == "sinkAngle" || name == "pointAngle") return ParameterKind::Angle;
    return Feature::parameterKind(name);
}

std::vector<std::string> HoleFeature::parameterChoices(const std::string& name) const {
    if (name == "type") return {"Simple", "Counterbore", "Countersink"};
    if (name == "extent") return {"To the depth", "Through all", "Up to a face"};
    return Feature::parameterChoices(name);
}

bool HoleFeature::setVector(const std::string& name, const math::Vec3& value) {
    if (name != "positionPoint" || !finite(value)) return false;
    m_position = value;
    return true;
}

bool HoleFeature::setReference(const std::string& name, const std::string& value) {
    if (name == "face") {
        m_face = value;
        return true;
    }
    if (name == "upToFace") {
        m_upToFace = value;
        return true;
    }
    return false;
}

std::vector<StoredReference> HoleFeature::storedReferences() const {
    std::vector<StoredReference> references = {
        {StoredReference::Kind::Face, m_face, "the face it is drilled into", /*anyPiece=*/true}};
    // Its face to go up to while it goes up to one, as an extrusion's.
    if (m_extent == Extent::UpToFace) {
        references.push_back(
            {StoredReference::Kind::Face, m_upToFace, "the face it goes up to", /*anyPiece=*/true});
    }
    return references;
}

void HoleFeature::setStoredReference(std::size_t index, std::string name) {
    if (index == 0) {
        m_face = std::move(name);
    } else if (index == 1 && m_extent == Extent::UpToFace) {
        m_upToFace = std::move(name);
    }
}

std::unique_ptr<topo::Solid> HoleFeature::execute(std::unique_ptr<topo::Solid> inputSolid,
                                                  std::string* reason) const {
    BuildContext context;
    context.part = inputSolid.get();
    return executeIn(context, nullptr, reason);
}

namespace {

/// A hole's half-section's lines, by what each sweeps: fixed ids, so each
/// surface of the hole has a name of its own (and keeps it), and each is
/// renamed for what it is.
enum HoleLine : uint64_t { Top = 1, Wall, Bottom, Axis, Bore, BoreFloor, Sink };

const char* holeLineName(uint64_t id) {
    switch (id) {
        case Top:
            return "top";
        case Wall:
            return "wall";
        case Bottom:
            return "bottom";
        case Axis:
            return "axis";
        case Bore:
            return "bore";
        case BoreFloor:
            return "boreFloor";
        case Sink:
            return "sink";
        default:
            return nullptr;
    }
}

/// @p tag with each "revolved:e<id>" of a hole's line named for it.
std::string holeName(const std::string& tag) {
    static const std::string kSource = "revolved:e";
    std::string out;
    size_t from = 0;
    for (size_t at = tag.find(kSource); at != std::string::npos; at = tag.find(kSource, from)) {
        size_t end = at + kSource.size();
        while (end < tag.size() && std::isdigit(static_cast<unsigned char>(tag[end])) != 0) ++end;
        uint64_t id = 0;
        std::from_chars(tag.data() + at + kSource.size(), tag.data() + end, id);
        const char* name = holeLineName(id);
        out += tag.substr(from, at - from);
        out += name != nullptr ? std::string(name) : tag.substr(at, end - at);
        from = end;
    }
    return out + tag.substr(from);
}

}  // namespace

std::unique_ptr<topo::Solid> HoleFeature::executeIn(const BuildContext& context,
                                                    std::unique_ptr<topo::Solid> inputSolid,
                                                    std::string* reason) const {
    return executeWithExact(inFacets(context), std::move(inputSolid), reason).faceted;
}

FeatureOutput HoleFeature::executeWithExact(const BuildContext& context,
                                            std::unique_ptr<topo::Solid> /*inputSolid*/,
                                            std::string* reason) const {
    const auto fail = [reason](std::string why) {
        if (reason) *reason = std::move(why);
        return FeatureOutput{};
    };
    const std::vector<const topo::Solid*> part = context.solids();
    if (part.empty()) {
        return fail("a hole is drilled into the part: there is no part before it");
    }
    if (m_face.empty()) return fail("no face is chosen to drill into");
    std::string why;
    const auto face = model::planeOfFace(context.solidsWith(m_face), m_face, &why);
    if (!face) return fail("the face it is drilled into (" + m_face + ") " + why);
    const math::Vec3 n = face->normal.normalized();  // out of the part
    const math::Vec3 into = n * -1.0;
    // Where it is, on the face as the face now is.
    const math::Vec3 at = m_position - n * (m_position - face->origin).dot(n);
    const double r = m_diameter / 2.0;

    // How deep the wall goes, and whether it ends in a point.
    double depth = m_depth;
    bool pointed = m_pointAngle > 0.0;
    if (m_extent == Extent::ThroughAll) {
        const auto reach = reachOf(part, at, into);
        if (!reach || !(reach->second > 1e-9)) return fail("the part is not behind its face");
        depth = reach->second * 1.01 + 1e-6;  // out of the far side
        pointed = false;
    } else if (m_extent == Extent::UpToFace) {
        if (m_upToFace.empty()) return fail("no face is chosen to go up to");
        const std::string upTo = "the face it goes up to (" + m_upToFace + ")";
        const auto to = model::planeOfFace(context.solidsWith(m_upToFace), m_upToFace, &why);
        if (!to) return fail(upTo + " " + why);
        if (to->normal.cross(n).length() > 1e-9) {
            return fail(upTo + " is at a slant to the face it is drilled into");
        }
        depth = (to->origin - at).dot(to->normal) / into.dot(to->normal);
        if (!(depth > 1e-9)) return fail(upTo + " is not behind the face");
        pointed = false;
    }

    // The half-section, in a plane through the axis: x across, from the
    // axis; y down it, into the part. It starts a little above the face, so
    // the cut shares no plane with it.
    const double lead = 0.02 * std::max(m_diameter, depth) + 1e-6;
    std::vector<std::pair<math::Vec2, uint64_t>> section;  // each point, and the line from it
    section.push_back({{0.0, -lead}, Top});
    switch (m_type) {
        case Type::Simple:
            section.push_back({{r, -lead}, Wall});
            break;
        case Type::Counterbore: {
            const double rb = m_boreDiameter / 2.0;
            if (!(rb > r)) return fail("the counterbore must be wider than the hole");
            if (!(m_boreDepth < depth)) {
                return fail("the counterbore must be shallower than the hole");
            }
            section.push_back({{rb, -lead}, Bore});
            section.push_back({{rb, m_boreDepth}, BoreFloor});
            section.push_back({{r, m_boreDepth}, Wall});
            break;
        }
        case Type::Countersink: {
            const double rs = m_sinkDiameter / 2.0;
            if (!(rs > r)) return fail("the countersink must be wider than the hole");
            const double slope = std::tan(m_sinkAngle / 2.0);  // across, per depth
            const double sinkDepth = (rs - r) / slope;
            if (!(sinkDepth < depth)) {
                return fail("the countersink must be shallower than the hole");
            }
            section.push_back({{rs + lead * slope, -lead}, Sink});
            section.push_back({{r, sinkDepth}, Wall});
            break;
        }
    }
    section.push_back({{r, depth}, Bottom});
    const double tip = pointed ? r / std::tan(m_pointAngle / 2.0) : 0.0;
    section.push_back({{0.0, depth + tip}, Axis});

    std::vector<std::shared_ptr<draft::DraftEntity>> profile;
    for (size_t i = 0; i < section.size(); ++i) {
        const auto& [from, id] = section[i];
        auto line =
            std::make_shared<draft::DraftLine>(from, section[(i + 1) % section.size()].first);
        line->setId(id);
        profile.push_back(std::move(line));
    }
    // Across: any direction square to the axis; the plane's y is then down it.
    const math::Vec3 seed = std::abs(n.x) < 0.9 ? math::Vec3::UnitX : math::Vec3::UnitY;
    const math::Vec3 across = (seed - n * seed.dot(n)).normalized();
    const draft::SketchPlane plane(at, across.cross(into), across);
    // Each surface named for what it is (`top`, `wall`, `bottom`, `bore`, `boreFloor`, `sink`).
    const auto named = [](std::unique_ptr<topo::Solid> solid, const std::string& problem,
                          std::string* said) {
        if (!solid) {
            if (said) *said = "the hole could not be made: " + problem;
            return solid;
        }
        for (auto& f : solid->faces()) {
            if (f.topoId.isValid()) f.topoId = topo::TopologyID::fromTag(holeName(f.topoId.tag()));
        }
        for (auto& e : solid->edges()) {
            if (e.topoId.isValid()) e.topoId = topo::TopologyID::fromTag(holeName(e.topoId.tag()));
        }
        return solid;
    };
    if (naming() != model::NamingScheme::Stable) {
        FeatureOutput out;
        auto tool = model::Revolve::execute(profile, plane, at, into, 2.0 * math::kPi, m_featureID,
                                            m_segments, 0.0, &why, naming());
        out.faceted = named(std::move(tool), why, reason);
        return out;
    }
    // Built exactly (stage 3); its faceted copy is master's own revolve of its half-section, named
    // and numbered as master's (Rulings 44 and 45). At the default fineness the exact one has made
    // it already.
    const auto copy = std::make_shared<std::unique_ptr<topo::Solid>>();
    return FeatureOutput::make(
        context,
        [&](std::string* said) {
            auto tool = model::Revolve::exact(
                profile, plane, at, into, 2.0 * math::kPi, m_featureID, &why,
                m_segments == model::Revolve::kDefaultSegments ? copy.get() : nullptr);
            return named(std::move(tool), why, said);
        },
        [this, profile, plane, at, into, named, copy](std::string* said) {
            std::string problem;
            if (*copy) return named(std::exchange(*copy, nullptr), problem, said);
            auto tool = model::Revolve::exactAndBridge(profile, plane, at, into, 2.0 * math::kPi,
                                                       m_featureID, m_segments, 0.0, &problem)
                            .faceted;
            return named(std::move(tool), problem, said);
        },
        reason);
}

const char* bodyOperationName(BodyOperation operation) {
    switch (operation) {
        case BodyOperation::NewBody:
            return "new";
        case BodyOperation::Join:
            return "join";
        case BodyOperation::Cut:
            return "cut";
        case BodyOperation::Intersect:
            return "intersect";
    }
    return "new";
}

std::optional<BodyOperation> bodyOperationFromName(std::string_view name) {
    for (const BodyOperation op : {BodyOperation::NewBody, BodyOperation::Join, BodyOperation::Cut,
                                   BodyOperation::Intersect}) {
        if (name == bodyOperationName(op)) return op;
    }
    return std::nullopt;
}

std::unique_ptr<topo::Solid> FeatureTree::build() const {
    BuiltPart part;
    std::vector<const Feature*> before;
    Placed placed;
    for (const auto& feat : m_features) {
        if (!takesPart(*feat)) continue;
        if (applyFeature(*feat, part, nullptr, before, placed) != Applied::Done) {
            return nullptr;  // Feature failed
        }
        before.push_back(feat.get());
    }
    return part.takeFacets(nullptr);
}

std::vector<std::unique_ptr<topo::Solid>> FeatureTree::buildBodies() const {
    std::vector<BuiltPart> bodies;
    std::vector<const Feature*> before;
    Placed placed;
    // Each body in facets, but one that cannot be cut into them.
    const auto solidsOf = [](std::vector<BuiltPart>& parts) {
        std::vector<std::unique_ptr<topo::Solid>> solids;
        for (BuiltPart& part : parts) {
            if (auto solid = part.takeFacets(nullptr)) solids.push_back(std::move(solid));
        }
        return solids;
    };
    for (const auto& feat : m_features) {
        if (!takesPart(*feat)) continue;
        const bool active = !bodies.empty();
        if (feat->consumesAllBodies()) {
            // Boolean-style combine: replace the whole body list with its result.
            const BuildContext context = active ? bodies.back().context() : BuildContext{};
            if (!prepareSketches(*feat, context, placed, nullptr)) continue;
            const bool exact = bodies.size() > 1 &&
                               std::all_of(bodies.begin(), bodies.end(),
                                           [](const BuiltPart& part) { return part.exact(); });
            if (exact) {
                BuiltPart all;
                for (BuiltPart& part : bodies) all.absorb(std::move(part));
                bodies.clear();
                const BuildContext together = all.context();
                if (appliedExactly(*feat, all, together, nullptr).value_or(false)) {
                    bodies.push_back(std::move(all));
                }
            } else if (bodies.size() > 1) {
                auto combined = executeMultiContained(*feat, solidsOf(bodies));
                bodies.clear();
                for (auto& solid : combined) {
                    if (!solid) continue;
                    bodies.emplace_back().become(std::move(solid), BuiltPart::ByFacets::Boolean);
                }
            }
        } else if (feat->createsNewBody() &&
                   (feat->operation() == BodyOperation::NewBody || !active)) {
            // Start a fresh body, whatever it was asked to join; its sketches follow the active
            // one.
            BuildContext context = active ? bodies.back().context() : BuildContext{};
            if (!prepareSketches(*feat, context, placed, nullptr)) continue;
            context.before = before;
            context.form = BuildContext::Form::Exact;
            BuiltPart fresh;
            const Applied applied =
                fresh.start(*feat, executeContained(*feat, nullptr, nullptr, context), nullptr);
            if (applied == Applied::Done) bodies.push_back(std::move(fresh));
        } else {
            // Join / Cut / Intersect the active (most-recently-created) body, as the product path
            // does, or transform it. A transform with no active body has nothing to act on, so it
            // too is executed against a null input and simply fails.
            BuiltPart none;
            BuiltPart& body = active ? bodies.back() : none;
            const Applied applied = applyFeature(*feat, body, nullptr, before, placed);
            if (applied == Applied::NoBody) continue;
            // If it failed, the active body is dropped; the next create feature starts a new one.
            if (applied != Applied::Done && active) bodies.pop_back();
        }
        before.push_back(feat.get());
    }
    return solidsOf(bodies);
}

BuildResult FeatureTree::buildWithDiagnostics(BuildControl* control,
                                              const BuildOptions& options) const {
    BuildResult result;
    if (m_features.empty()) {
        return result;
    }

    const int limit = (m_rollbackIndex >= 0)
                          ? std::min(m_rollbackIndex + 1, static_cast<int>(m_features.size()))
                          : static_cast<int>(m_features.size());
    if (control) control->total = limit;

    BuiltPart part;
    std::vector<const Feature*> before;
    Placed placed;
    const auto cancelled = [control] { return control != nullptr && control->cancel; };
    const auto failedAt = [&](int i, const std::string& reason) {
        const std::string feature = "Feature '" + m_features[static_cast<size_t>(i)]->name() + "'";
        result.failedFeatureIndex = i;
        result.failureMessage =
            reason.empty() ? feature + " failed to execute" : feature + " failed: " + reason;
        result.lastSuccessfulFeature = std::min(result.lastSuccessfulFeature, i - 1);
    };
    // The part's facets, and its exact counterpart, made (or reused) for the part as it stands; a
    // cancel while either is made leaves a cancelled build, no part.
    const auto finish = [&] {
        std::string reason;
        if (!part.empty() && !cancelled() && part.facets(&reason) == nullptr && !cancelled()) {
            // A feature whose own exact body is sound, but whose facets are not: the features
            // again, looking at those of each, for the first that cannot be cut. The one it is
            // reported at is the part's last where the build itself got no further.
            const int tried = result.failedFeatureIndex >= 0 ? result.failedFeatureIndex : limit;
            std::optional<std::pair<int, std::string>> notCut;
            part = replayUpTo(tried, control, &notCut);
            if (notCut) failedAt(notCut->first, notCut->second);
        }
        result.met = part.met();
        result.bodies = part.bodyCount();
        for (const auto& [feature, edges] : part.followed()) {
            if (!edges.empty()) result.followed.emplace(feature, edges);
        }
        result.solid = part.takeFacets(nullptr);
        if (result.solid && !cancelled()) {
            bool stopped = false;
            result.exact = makeCounterpart(part, *result.solid, options.previous, control, stopped);
        }
        if (cancelled()) {
            result.cancelled = true;
            result.solid.reset();
            result.exact.reset();
        }
        // Where each sketch was placed, and the edges projected into it as they are now, for the
        // document this tree is a copy of.
        for (const auto& [id, sketch] : placed) {
            if (!sketch->face().empty()) result.placements.emplace(id, sketch->plane());
            auto& projected = result.projections[id];
            for (const auto& entity : sketch->entities()) {
                if (!entity->sourceEdge().empty()) projected.push_back(entity);
            }
            if (projected.empty()) result.projections.erase(id);
        }
    };
    // A Boolean in it stops as soon as the build is cancelled, not only the
    // build between features.
    const model::BooleanCancellation stop(control != nullptr ? &control->cancel : nullptr);
    for (int i = 0; i < limit; ++i) {
        if (cancelled()) {
            result.cancelled = true;
            return result;
        }
        if (control) control->done = i;
        const Feature& feature = *m_features[static_cast<size_t>(i)];
        if (!takesPart(feature)) {
            result.lastSuccessfulFeature = i;  // nothing to fail
            continue;
        }
        const bool read = readFormerNames(static_cast<std::size_t>(i), part, before, result);
        std::string reason = feature.expressionError();  // Phase 155
        const bool worked = reason.empty();
        const bool first = part.empty();
        if (!worked || applyFeature(feature, part, &reason, before, placed) != Applied::Done) {
            failedAt(i, reason);
            // The part as it stood before the failing feature: one that works on facets consumed
            // the solid it failed on, so build it again up to there. Only a failed build pays for
            // this; a successful one copies nothing.
            if (!first && part.empty()) part = replayUpTo(i, control);
            finish();
            return result;
        }
        // On facets a blend stopped where the edges chosen for it did.
        if (const auto more = part.followed().find(feature.featureID());
            read && more != part.followed().end() && !more->second.empty()) {
            result.notCarried.push_back(ownerName(*this, static_cast<std::size_t>(i)) +
                                        ": it takes the edges that run smoothly on from those"
                                        " chosen now, too: " +
                                        std::to_string(more->second.size()) + " more");
        }
        before.push_back(&feature);
        result.lastSuccessfulFeature = i;
    }

    if (control) control->done = limit;
    finish();
    return result;
}

bool FeatureTree::readFormerNames(std::size_t index, BuiltPart& part,
                                  const std::vector<const Feature*>& before,
                                  BuildResult& result) const {
    Feature& feature = *m_features[index];
    const std::vector<std::shared_ptr<Sketch>> sketches = feature.sketches();
    const auto former = [](const std::shared_ptr<Sketch>& sketch) {
        return sketch && sketch->formerNames();
    };
    if (!feature.formerNames() && std::none_of(sketches.begin(), sketches.end(), former)) {
        return false;
    }
    const BuildContext context = part.context();
    const FormerNames names(part.met(), before, changedSince(before, &feature));
    const auto readNow = [&](StoredReference kept) {
        kept.allRound = kept.allRound && part.exact();  // on facets it rounds the chords chosen
        FormerNames::Read now = names.read(kept, context);
        if (!kept.allRound || now.lost != nullptr) return now;
        // Between facets there was a fold to round where there is none now; an import in flat faces
        // has them yet.
        const std::vector<const topo::Edge*> edges = model::findEdges(part.bodies(), now.name);
        const bool isFold = std::any_of(edges.begin(), edges.end(), [](const topo::Edge* edge) {
            return !model::exact::isSmooth(*edge);
        });
        if (isFold) return now;
        if (now.name.find("/seam:") != std::string::npos) {
            return FormerNames::Read{{}, "it is a line on a face, and no edge"};
        }
        if (!edges.empty()) return FormerNames::Read{{}, "its faces meet smoothly"};
        return now;
    };
    const std::string owner = ownerName(*this, index);
    // Which piece of a face or an edge a name says is not to be told for good while a feature is
    // suppressed: it may be the Boolean that cut it. The name waits for that as it is, and is of
    // the whole while that is in one piece.
    const bool mayBeBack =
        std::any_of(m_features.begin(), m_features.begin() + static_cast<std::ptrdiff_t>(index),
                    [](const auto& other) { return other->isSuppressed(); });
    bool waits = false;
    const auto read = [&](const StoredReference& kept) {
        const auto ofPiece = [](const std::string& name) {
            return name.find("/piece:") != std::string::npos;
        };
        FormerNames::Read now = readNow(kept);
        if (!mayBeBack || kept.anyPiece || now.lost != nullptr || !ofPiece(kept.name)) return now;
        waits = true;
        if (!ofPiece(now.name)) now.name = now.allRound ? model::logicalEdge(kept.name) : kept.name;
        return now;
    };
    // Nor what is of a feature that is not there now: that is found again when it is.
    const auto hasOfGone = [&names](const std::vector<StoredReference>& kept) {
        return std::any_of(kept.begin(), kept.end(), [&names](const StoredReference& reference) {
            return names.isOfGone(reference.name);
        });
    };
    for (const auto& sketch : sketches) {
        if (!former(sketch)) continue;
        std::vector<StoredReference> edges;
        for (const auto& entity : sketch->entities()) {
            edges.push_back({StoredReference::Kind::Edge, entity->sourceEdge(), {}, false});
        }
        if (names.isOfGone(sketch->face()) || hasOfGone(edges)) continue;
        waits = false;
        NamesRead now = hz::doc::readNames(*sketch, owner, /*used=*/true, read, result.notCarried);
        now.waits = waits;
        now.applyTo(*sketch);
        result.names.push_back(std::move(now));
    }
    if (!feature.formerNames() || hasOfGone(feature.storedReferences())) return false;
    // Subtract took the first piece of a body for a body, and the others from it.
    if (const auto* combine = dynamic_cast<const BooleanFeature*>(&feature);
        combine != nullptr && combine->booleanType() == model::BooleanType::Subtract &&
        part.firstBodyInPieces() && part.met().wasInFacets(feature.namesGiven())) {
        result.notCarried.push_back(
            owner +
            ": the pieces a cut left of the first body are one body to it now, and stay; "
            "all but one of them were lost here before");
    }
    // A build of format 34 made a blend exactly, but on what a shell or a draft had met, and one of
    // format 35 on what a loft or a sweep had.
    const bool madeExactly = feature.namesGiven() == NameAge::BeforeShells ||
                             feature.namesGiven() == NameAge::BeforeLofts;
    const bool onFacets =
        !madeExactly || names.hasGone() || part.met().wasInFacets(feature.namesGiven());
    waits = false;
    // What an older build took with what it was given, a pattern's copies of it, is named too:
    // those of one that is suppressed, when it is back.
    const bool withCopies = tookCopies(feature, feature.namesGiven(), part.met());
    const bool copiesMayBeBack =
        withCopies &&
        std::any_of(m_features.begin(), m_features.begin() + static_cast<std::ptrdiff_t>(index),
                    [](const auto& other) { return other->isSuppressed() && makesCopies(*other); });
    NamesRead now = hz::doc::readNames(feature, owner, read, result.notCarried);
    now.waits = waits || copiesMayBeBack;
    now.applyTo(feature);
    if (withCopies) {
        const std::vector<std::string> copies = copiesTaken(feature, context);
        now.also.insert(now.also.end(), copies.begin(), copies.end());
        now.applyTo(feature);
    }
    result.names.push_back(std::move(now));
    return onFacets && !waits;
}

BuiltPart FeatureTree::replayUpTo(int limit, BuildControl* control,
                                  std::optional<std::pair<int, std::string>>* notCut) const {
    BuiltPart part;
    std::vector<const Feature*> before;
    Placed placed;
    for (int i = 0; i < limit; ++i) {
        if (control && control->cancel) return {};
        const Feature& feature = *m_features[static_cast<size_t>(i)];
        if (!takesPart(feature)) continue;
        std::string reason;
        const Applied applied = applyFeature(feature, part, &reason, before, placed);
        if (applied != Applied::Done) return {};  // built the first time; cannot fail now
        if (notCut != nullptr && part.facets(&reason) == nullptr) {
            if (control && control->cancel) return {};
            *notCut = {i, reason};
            return replayUpTo(i, control);
        }
        before.push_back(&feature);
    }
    return part;
}

void FeatureTree::moveFeature(int fromIndex, int toIndex) {
    if (fromIndex < 0 || fromIndex >= static_cast<int>(m_features.size())) return;
    if (toIndex < 0 || toIndex >= static_cast<int>(m_features.size())) return;
    if (fromIndex == toIndex) return;

    // A move is a removal and an insertion, and the rollback index follows it
    // as it follows those: the features that did not move keep their side of
    // the rollback bar, and the moved one lands on whichever side it was
    // dropped.
    auto feat = takeFeature(static_cast<size_t>(fromIndex));
    insertFeature(static_cast<size_t>(toIndex), std::move(feat));
}

}  // namespace hz::doc
