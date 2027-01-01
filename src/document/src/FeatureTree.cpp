#include "horizon/document/FeatureTree.h"

#include <algorithm>
#include <cassert>
#include <charconv>
#include <cmath>
#include <exception>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <system_error>
#include <utility>

#include "BuiltPart.h"
#include "FormerSwept.h"
#include "PartShape.h"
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
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"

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

namespace {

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
        // By its surfaces: a cylinder's side has two vertices.
        if (const auto along = model::exact::reachAlong(*solid, direction)) {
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

DrawnFineness DrawnFineness::of(int segments, double chordTolerance) {
    if (chordTolerance > 0.0) return {0, chordTolerance};
    if (segments <= model::ChordResolution::kUsual) return {};
    return {segments, 0.0};
}

std::unique_ptr<topo::Solid> Feature::body(const BuildContext& /*context*/,
                                           std::string* reason) const {
    return failWith(reason, "it makes no body");
}

namespace {

/// Whether @p part has a body to work on; or why not, as "there is no body to <do>".
bool hasBody(const BuiltPart& part, const char* toDo, std::string* reason) {
    if (!part.empty()) return true;
    failWith(reason, std::string("there is no body to ") + toDo);
    return false;
}

}  // namespace

bool Feature::applyTo(BuiltPart& /*part*/, const BuildContext& /*context*/,
                      std::string* reason) const {
    failWith(reason, "it does nothing to the part");
    return false;
}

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
// the feature back to its count of chords.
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
    // How finely the profile's arcs are drawn; a polygon has none.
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

DrawnFineness ExtrudeFeature::drawnFineness() const {
    return DrawnFineness::of(m_segments, m_chordTolerance);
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

std::unique_ptr<topo::Solid> ExtrudeFeature::body(const BuildContext& context,
                                                  std::string* reason) const {
    const auto fail = [reason](std::string why) { return failWith(reason, std::move(why)); };
    const draft::SketchPlane& plane = m_sketch->plane();
    // Placed on a face that has turned, the sketch takes its direction along.
    const math::Vec3 direction = m_sketch->placement().transformDirection(m_direction);
    const auto extrude = [&](const draft::SketchPlane& from, double distance) {
        return model::exact::extrude(m_sketch->entities(), from, direction, distance, m_featureID,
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
            const auto reach = reachOf(context.bodies, plane.origin(), n);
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
            if (context.bodies.empty()) {
                return fail(face + " is not there: there is no part before it");
            }
            std::string why;
            const auto to = model::planeOfFace(context.bodies, m_upToFace, &why);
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
        const double radius = model::exact::reachFrom(m_sketch->entities(), m_sketch->drawnPlane(),
                                                      m_axisPoint, m_axisDir);
        if (radius > 0.0) return model::ChordResolution::forTolerance(radius, m_chordTolerance);
    }
    return m_segments;
}

DrawnFineness RevolveFeature::drawnFineness() const {
    return DrawnFineness::of(m_segments, m_chordTolerance);
}

std::string RevolveFeature::featureID() const {
    return m_featureID;
}

void RevolveFeature::restoreFeatureID(const std::string& id) {
    if (id.empty()) return;
    m_featureID = id;
    bumpCounter(s_nextID, id, "revolve_");
}

std::unique_ptr<topo::Solid> RevolveFeature::body(const BuildContext& /*context*/,
                                                  std::string* reason) const {
    // Placed on a face that has moved, the sketch takes its axis along.
    const math::Mat4 placement = m_sketch->placement();
    return model::exact::revolve(
        m_sketch->entities(), m_sketch->plane(), placement.transformPoint(m_axisPoint),
        placement.transformDirection(m_axisDir), m_angle, m_featureID, reason);
}

// ---------------------------------------------------------------------------
// LoftFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> LoftFeature::s_nextID{1};

LoftFeature::LoftFeature(std::vector<std::shared_ptr<Sketch>> sections,
                         std::vector<std::shared_ptr<Sketch>> guides)
    : m_sections(std::move(sections)),
      m_guides(std::move(guides)),
      m_featureID("loft_" + std::to_string(s_nextID.next())) {}

std::vector<std::shared_ptr<Sketch>> LoftFeature::sketches() const {
    std::vector<std::shared_ptr<Sketch>> all = m_sections;
    all.insert(all.end(), m_guides.begin(), m_guides.end());
    return all;
}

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

std::unique_ptr<topo::Solid> LoftFeature::body(const BuildContext& /*context*/,
                                               std::string* reason) const {
    std::vector<model::LoftSection> sections;
    sections.reserve(m_sections.size());
    for (const auto& sk : m_sections) {
        if (!sk) return failWith(reason, "a section's sketch is missing");
        sections.push_back({sk->entities(), sk->plane()});
    }
    std::vector<model::LoftGuide> guides;
    guides.reserve(m_guides.size());
    for (const auto& sk : m_guides) {
        if (!sk) return failWith(reason, "a guide's sketch is missing");
        guides.push_back({sk->entities(), sk->plane()});
    }
    return model::exact::loft(sections, ends(), guides, m_between, m_featureID, reason);
}

model::LoftEnds LoftFeature::ends() const {
    model::LoftEnds ends;
    if (m_start.isPoint) ends.start = m_start.point;
    if (m_stop.isPoint) ends.end = m_stop.point;
    return ends;
}

void LoftFeature::setEnds(const model::LoftEnds& ends) {
    m_start.isPoint = ends.start.has_value();
    if (ends.start) m_start.point = *ends.start;
    m_stop.isPoint = ends.end.has_value();
    if (ends.end) m_stop.point = *ends.end;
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

namespace {

/// The names of a loft's two ends, as its parameters' start with them. ("stop" comes after all of
/// "start" in the order of names, which a form shows them in.)
constexpr std::string_view kLoftStart = "start";
constexpr std::string_view kLoftStop = "stop";

/// What a loft starts or stops at, as the "start" and "stop" parameters have it.
enum class LoftEndCode { Section, SharpPoint, RoundedPoint };

LoftEndCode codeOf(bool isPoint, const model::LoftPoint& point) {
    if (!isPoint) return LoftEndCode::Section;
    return point.isRounded ? LoftEndCode::RoundedPoint : LoftEndCode::SharpPoint;
}

}  // namespace

std::map<std::string, double> LoftFeature::parameters() const {
    std::map<std::string, double> params = {{"between", static_cast<double>(m_between)}};
    const auto add = [&params](std::string_view which, const End& end) {
        const std::string name(which);
        params[name] = static_cast<double>(codeOf(end.isPoint, end.point));
        params[name + "Height"] = end.point.height;
        params[name + "X"] = end.point.aside.x;
        params[name + "Y"] = end.point.aside.y;
    };
    add(kLoftStart, m_start);
    add(kLoftStop, m_stop);
    return params;
}

bool LoftFeature::setParameter(const std::string& name, double value) {
    if (!std::isfinite(value)) return false;
    if (name == "between") {
        for (const auto between :
             {model::exact::Between::Straight, model::exact::Between::Smooth}) {
            if (value != static_cast<double>(between)) continue;
            m_between = between;
            return true;
        }
        return false;
    }
    const bool isStart = name.rfind(kLoftStart, 0) == 0;
    if (!isStart && name.rfind(kLoftStop, 0) != 0) return false;
    End& end = isStart ? m_start : m_stop;
    const std::string what = name.substr(isStart ? kLoftStart.size() : kLoftStop.size());
    if (what.empty()) {
        for (const auto code :
             {LoftEndCode::Section, LoftEndCode::SharpPoint, LoftEndCode::RoundedPoint}) {
            if (value != static_cast<double>(code)) continue;
            end.isPoint = code != LoftEndCode::Section;
            end.point.isRounded = code == LoftEndCode::RoundedPoint;
            return true;
        }
        return false;
    }
    if (what == "Height" && value != 0.0) {  // in the section's plane is no point past it
        end.point.height = value;
        return true;
    }
    if (what == "X" || what == "Y") {
        (what == "X" ? end.point.aside.x : end.point.aside.y) = value;
        return true;
    }
    return false;
}

Feature::ParameterKind LoftFeature::parameterKind(const std::string& name) const {
    if (name == "between" || name == kLoftStart || name == kLoftStop) return ParameterKind::Choice;
    return Feature::parameterKind(name);
}

std::vector<std::string> LoftFeature::parameterChoices(const std::string& name) const {
    if (name == "between") return {"Straight between sections", "Smooth"};
    if (name == kLoftStart)
        return {"At the first section", "At a sharp point", "At a rounded point"};
    if (name == kLoftStop) return {"At the last section", "At a sharp point", "At a rounded point"};
    return Feature::parameterChoices(name);
}

bool LoftFeature::usesParameter(const std::string& name,
                                const std::map<std::string, double>& values) const {
    const auto isPoint = [&values](std::string_view which) {
        const auto found = values.find(std::string(which));
        return found != values.end() && found->second != static_cast<double>(LoftEndCode::Section);
    };
    if (name == "between") {
        return m_sections.size() + (isPoint(kLoftStart) ? 1 : 0) + (isPoint(kLoftStop) ? 1 : 0) > 2;
    }
    for (const std::string_view which : {kLoftStart, kLoftStop}) {
        if (name.size() > which.size() && name.rfind(which, 0) == 0) return isPoint(which);
    }
    return true;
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

DrawnFineness SweepFeature::drawnFineness() const {
    return DrawnFineness::of(m_segments, m_chordTolerance);
}

std::unique_ptr<topo::Solid> SweepFeature::body(const BuildContext& /*context*/,
                                                std::string* reason) const {
    if (!m_profile || !m_path) return failWith(reason, "the profile or path sketch is missing");
    return model::exact::sweep(m_profile->entities(), m_profile->plane(),
                               model::SweepPath{m_path->entities(), m_path->plane()}, m_featureID,
                               reason);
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

bool DraftFeature::applyTo(BuiltPart& part, const BuildContext& /*context*/,
                           std::string* reason) const {
    if (!hasBody(part, "draft", reason)) return false;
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

bool ShellFeature::applyTo(BuiltPart& part, const BuildContext& /*context*/,
                           std::string* reason) const {
    if (!hasBody(part, "shell", reason)) return false;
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

namespace {

/// Calls @p with (name, value, whether it is a place) for each parameter that the radii along
/// @p changing have, a list of a fillet's or what one keeps of it.
template <typename Changing, typename With>
void forRadiiAlong(Changing& changing, With&& with) {
    for (std::size_t k = 0; k < changing.size(); ++k) {
        auto& radii = changing[k].radii;
        if (radii.empty()) continue;  // of a file that says nothing: the build refuses it
        const std::string of = "radius" + std::to_string(k + 1);
        with(of + "Start", radii.front().radius, false);
        for (std::size_t j = 1; j + 1 < radii.size(); ++j) {
            const std::string step = of + "Step" + std::to_string(j);
            with(step, radii[j].radius, false);
            with(step + "Place", radii[j].at, true);
        }
        if (radii.size() > 1) with(of + "Stop", radii.back().radius, false);
    }
}

/// Calls @p with (name) for each face that @p way, an edge's, has the name of.
template <typename Way, typename With>
void forFacesOf(Way& way, With&& with) {
    for (auto& face : way.atStart) with(face);
    for (auto& face : way.atEnd) with(face);
    with(way.left);
}

}  // namespace

double EdgeRadii::largest() const {
    double most = 0.0;
    for (const model::exact::RadiusAt& each : radii) most = std::max(most, each.radius);
    return most;
}

std::optional<EdgeRadii> EdgeRadii::along(const topo::Solid& part, const std::string& edge,
                                          std::vector<model::exact::RadiusAt> radii) {
    const std::vector<const topo::Edge*> found = model::findEdges(part, edge);
    if (found.empty()) return std::nullopt;
    return EdgeRadii{topo::TopologyID::fromTag(edge), model::edgeWayOf(*found.front()),
                     std::move(radii)};
}

FilletFeature::FilletFeature(std::vector<topo::TopologyID> edgeIds, double radius,
                             std::vector<EdgeRadii> changing)
    : m_edgeIds(std::move(edgeIds)),
      m_radius(radius),
      m_changing(std::move(changing)),
      m_featureID("fillet_" + std::to_string(s_nextID.next())) {
    for (const EdgeRadii& each : m_changing) addStoredListEntry(m_edgeIds, each.edge.tag());
}

bool FilletFeature::hasConstant() const {
    // One that has lost all its edges keeps the radius it had.
    if (m_changing.empty()) return true;
    return std::any_of(m_edgeIds.begin(), m_edgeIds.end(), [this](const topo::TopologyID& edge) {
        return std::none_of(m_changing.begin(), m_changing.end(),
                            [&edge](const EdgeRadii& each) { return each.edge == edge; });
    });
}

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
    std::vector<StoredReference> references = blendedList(m_edgeIds, "an edge it rounds");
    for (const EdgeRadii& each : m_changing) {
        forFacesOf(each.way, [&references](const std::string& face) {
            references.push_back({StoredReference::Kind::Face, face,
                                  "a face that tells the ends of an edge it rounds apart"});
        });
    }
    return references;
}

void FilletFeature::setStoredReference(std::size_t index, std::string name) {
    if (index >= m_edgeIds.size()) {
        index -= m_edgeIds.size();
        for (EdgeRadii& each : m_changing) {
            forFacesOf(each.way, [&](std::string& face) {
                if (index-- == 0) face = name;
            });
        }
        return;
    }
    // The radii along an edge go where it goes.
    const topo::TopologyID before = m_edgeIds[index];
    if (name.empty()) {
        m_changing.erase(
            std::remove_if(m_changing.begin(), m_changing.end(),
                           [&before](const EdgeRadii& each) { return each.edge == before; }),
            m_changing.end());
    }
    for (EdgeRadii& each : m_changing) {
        if (each.edge == before) each.edge = topo::TopologyID::fromTag(name);
    }
    setStoredListEntry(m_edgeIds, index, std::move(name));
}

void FilletFeature::addStoredReference(std::string name) {
    addStoredListEntry(m_edgeIds, name);
}

std::map<std::string, double> FilletFeature::parameters() const {
    std::map<std::string, double> all = {{"arcSegments", static_cast<double>(arcSegments())},
                                         {"chordTolerance", m_chordTolerance}};
    if (hasConstant()) all["radius"] = m_radius;
    forRadiiAlong(m_changing,
                  [&all](const std::string& name, double value, bool) { all[name] = value; });
    return all;
}

Feature::ParameterKind FilletFeature::parameterKind(const std::string& name) const {
    ParameterKind kind = Feature::parameterKind(name);
    forRadiiAlong(m_changing, [&](const std::string& each, double, bool isPlace) {
        if (isPlace && each == name) kind = ParameterKind::Number;
    });
    return kind;
}

bool FilletFeature::setParameter(const std::string& name, double value) {
    if (name == "radius" && std::isfinite(value) && value > 0.0) {
        m_radius = value;
        return true;
    }
    if (name == "arcSegments") {
        if (!countParameter(value, 1, kMaxArcSegments, m_arcSegments)) return false;
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance") return setChordTolerance(m_chordTolerance, value);
    bool isSet = false;
    forRadiiAlong(m_changing, [&](const std::string& each, double& kept, bool isPlace) {
        // A place is on the way, not at an end: those have a radius of their own.
        if (each != name || !std::isfinite(value) || value <= 0.0) return;
        if (isPlace && value >= 1.0) return;
        kept = value;
        isSet = true;
    });
    return isSet;
}

int FilletFeature::arcSegments() const {
    if (!(m_chordTolerance > 0.0)) return m_arcSegments;
    double largest = hasConstant() ? m_radius : 0.0;
    for (const EdgeRadii& each : m_changing) largest = std::max(largest, each.largest());
    // Of a quarter turn, what a square edge's blend spans.
    return std::max(1, static_cast<int>(std::ceil(
                           model::ChordResolution::forTolerance(largest, m_chordTolerance) / 4.0)));
}

std::optional<FilletFeature::Rounded> FilletFeature::changingIn(const BuiltPart& part,
                                                                std::string* reason) const {
    Rounded rounded;
    if (m_changing.empty()) return rounded;
    const auto refuse = [reason](std::string why) {
        if (reason) *reason = std::move(why);
        return std::nullopt;
    };
    const std::vector<const topo::Solid*> bodies = part.bodies();
    std::map<const topo::Edge*, std::size_t> chosen;  // how many of its edges each is
    for (const topo::TopologyID& name : m_edgeIds) {
        for (const topo::Edge* edge : model::findEdges(bodies, name.tag())) ++chosen[edge];
    }
    for (const EdgeRadii& each : m_changing) {
        const auto found = model::findEdges(bodies, each.edge.tag());
        if (found.empty()) return refuse("the part has no edge " + each.edge.tag());
        if (found.size() > 1) {
            return refuse("the edge " + each.edge.tag() + " is in " + std::to_string(found.size()) +
                          " pieces, and the radii along it are those of one edge: round each piece "
                          "with radii of its own");
        }
        const topo::Edge& edge = *found.front();
        if (chosen[&edge] > 1) {
            return refuse("the edge " + edge.topoId.tag() +
                          " is chosen twice, once with a radius that changes along it");
        }
        if (rounded.count(edge.topoId.tag()) != 0) {
            return refuse("the edge " + edge.topoId.tag() + " has radii along it given twice");
        }
        const auto onward = model::runsThatWay(bodies, edge, each.way);
        if (!onward) {
            return refuse(
                "which end of the edge " + edge.topoId.tag() +
                " its radii start at cannot be told any more: none of the faces that were "
                "about it is there");
        }
        std::vector<model::exact::RadiusAt> radii = each.radii;
        for (const model::exact::RadiusAt& at : radii) {
            if (!std::isfinite(at.at)) return refuse("a place along an edge is to be a number");
        }
        std::stable_sort(radii.begin(), radii.end(),
                         [](const auto& a, const auto& b) { return a.at < b.at; });
        rounded[edge.topoId.tag()] = {edge.topoId, 0.0, std::move(radii), !*onward};
    }
    return rounded;
}

bool FilletFeature::applyTo(BuiltPart& part, const BuildContext& /*context*/,
                            std::string* reason) const {
    if (!hasBody(part, "fillet", reason)) return false;
    const std::optional<Rounded> changing = changingIn(part, reason);
    if (!changing) return false;
    return part.blend(
        *this, m_edgeIds,
        [&](const topo::Solid& body, const std::vector<topo::TopologyID>& edges) {
            std::vector<model::exact::BlendEdge> rounded;
            rounded.reserve(edges.size());
            for (const topo::TopologyID& edge : edges) {
                const auto along = changing->find(edge.tag());
                rounded.push_back(along != changing->end()
                                      ? along->second
                                      : model::exact::BlendEdge{edge, m_radius});
            }
            return model::exact::fillet(body, rounded, m_featureID);
        },
        reason);
}

DrawnFineness FilletFeature::drawnFineness() const {
    return DrawnFineness::of(4 * m_arcSegments, m_chordTolerance);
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

bool ChamferFeature::applyTo(BuiltPart& part, const BuildContext& /*context*/,
                             std::string* reason) const {
    if (!hasBody(part, "chamfer", reason)) return false;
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

bool BooleanFeature::applyTo(BuiltPart& part, const BuildContext& /*context*/,
                             std::string* reason) const {
    if (part.empty()) {
        failWith(reason, "there are no bodies to combine");
        return false;
    }
    const model::BooleanSeries series;
    return part.combineBodies(m_type, reason);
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

// ---------------------------------------------------------------------------
// PrimitiveFeature
// ---------------------------------------------------------------------------

math::IdCounter<int> PrimitiveFeature::s_nextID{1};

namespace {

/// Why there is no primitive of the sizes given.
constexpr const char* kNoPrimitive =
    "these dimensions do not make a solid: they must be positive (a cone may have one zero "
    "radius, a torus's tube must be thinner than its ring)";

/// The box of @p width x @p height x @p depth from @p base, a size of which may be negative: it is
/// on the other side of the base along that axis (Ruling 19). Its faces are named for the sizes:
/// `box/left` is at x = 0 and `box/right` at x = width, whichever side that is (and so `front` and
/// `back` along y, `bottom` and `top` along z). Null where a size is 0 or not finite.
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
    // How finely its round faces are drawn; a box has none.
    if (isRound()) {
        params["segments"] = static_cast<double>(segments());
        params["chordTolerance"] = m_chordTolerance;
    }
    return params;
}

bool PrimitiveFeature::setParameter(const std::string& name, double value) {
    if (name == "segments") {
        if (!isRound() || !countParameter(value, 3, kMaxFacetSegments, m_segments)) {
            return false;
        }
        m_chordTolerance = 0.0;
        return true;
    }
    if (name == "chordTolerance") {
        return isRound() && setChordTolerance(m_chordTolerance, value);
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
    // A chord stands farthest off the widest circle.
    double radius = m_p0;
    if (m_kind == Kind::Cone) radius = std::max(m_p0, m_p1);
    if (m_kind == Kind::Torus) radius = m_p0 + m_p1;
    return model::ChordResolution::forTolerance(radius, m_chordTolerance);
}

DrawnFineness PrimitiveFeature::drawnFineness() const {
    return isRound() ? DrawnFineness::of(m_segments, m_chordTolerance) : DrawnFineness{};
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

std::unique_ptr<topo::Solid> PrimitiveFeature::body(const BuildContext& /*context*/,
                                                    std::string* reason) const {
    // A tube that reaches the ring's axis makes an apple, which is for revolves (Ruling 2).
    if (m_kind == Kind::Torus && m_p1 >= m_p0) return failWith(reason, kNoPrimitive);
    const geo::Frame frame = isPlaced() ? geo::Frame{}.transformed(placement()) : geo::Frame{};
    std::unique_ptr<topo::Solid> made;
    switch (m_kind) {
        case Kind::Box:
            made = exactBox(frame, m_p0, m_p1, m_p2);
            break;
        case Kind::Cylinder:
            made = model::exact::makeCylinder(frame, m_p0, m_p1);
            break;
        case Kind::Sphere:
            made = model::exact::makeSphere(frame, m_p0);
            break;
        case Kind::Cone:
            made = model::exact::makeCone(frame, m_p0, m_p1, m_p2);
            break;
        case Kind::Torus:
            made = model::exact::makeTorus(frame, m_p0, m_p1);
            break;
    }
    if (!made) return failWith(reason, kNoPrimitive);
    // This feature's names, not the kind's (every box's top was `box/top`), its edges after the
    // faces they part.
    model::scopeToFeature(*made, featureID());
    model::nameEdgesLogically(*made);
    return made;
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
    if (kept != nullptr && kept->featureID == m_featureID) return kept;
    const auto body = model::Pattern::transformed(*m_solid, math::Mat4::identity());
    nameFaces(*body);
    model::exact::FlatForm flat = model::exact::flatForm(*body, model::nameEdgesLogically);
    auto made = std::make_shared<FlatBody>();
    made->featureID = m_featureID;
    made->solid = std::move(flat.solid);
    made->problem = std::move(flat.problem);
    if (!model::BooleanCancellation::requested()) m_flat->made = made;
    return made;
}

std::unique_ptr<topo::Solid> ImportedBodyFeature::body(const BuildContext& /*context*/,
                                                       std::string* reason) const {
    if (!m_solid || m_solid->faces().empty())
        return failWith(reason, "the imported body is missing");
    if (!isReadExactly()) {
        const auto flat = flatBody();
        if (flat->solid == nullptr) return failWith(reason, flat->problem);
        return model::Pattern::transformed(*flat->solid, math::Mat4::identity());
    }
    auto body = model::Pattern::transformed(*m_solid, math::Mat4::identity());
    nameFaces(*body);
    model::nameEdgesLogically(*body);
    return body;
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

/// Feature::body(), an exception from the kernel (the NURBS constructors throw on invalid input,
/// for one) made a failure with its reason, instead of letting it unwind into the caller —
/// ultimately the Qt event loop, which cannot carry an exception and would terminate the
/// application.
std::unique_ptr<topo::Solid> madeBy(const Feature& feature, const BuildContext& context,
                                    std::string* reason) {
    try {
        return feature.body(context, reason);
    } catch (const std::exception& e) {
        return failWith(reason, e.what());
    } catch (...) {
        return failWith(reason, "unknown error");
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
        auto again = !part.bodies.empty()
                         ? model::projectEdge(part.bodies, edge, sketch.plane(), &why, as)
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
            if (part.bodies.empty()) {
                if (reason) *reason = on + ", and there is no part before it";
                return false;
            }
            std::string why;
            const auto face = model::planeOfFace(part.bodies, sketch->face(), &why);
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

/// One step of the regeneration rule every build path shares: a creating feature's body is combined
/// with the part by its operation; any other feature works on the part, which is gone where that
/// fails: some of what the feature does may have been done to it.
///
/// Nothing escapes it: an exception from the kernel would unwind through every build, out of a
/// worker, or out of a trial build that has put the feature into the tree and not yet taken it out.
Applied applyFeature(const Feature& feature, BuiltPart& part, std::string* reason,
                     const std::vector<const Feature*>& before, Placed& placed) {
    try {
        BuildContext context = part.context();
        context.before = before;
        if (!prepareSketches(feature, context, placed, reason)) return Applied::NoBody;
        if (feature.createsNewBody()) {
            return part.combine(feature, madeBy(feature, context, reason), reason);
        }
        if (feature.applyTo(part, context, reason)) return Applied::Done;
    } catch (const std::exception& e) {
        if (reason) *reason = e.what();
    } catch (...) {
        if (reason) *reason = "unknown error";
    }
    if (!feature.createsNewBody()) part = {};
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

/// Combines copies of what each of @p targets makes with @p part, the first of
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
        auto made = target->body(now, &why);
        if (!made) {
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

bool PatternFeature::applyTo(BuiltPart& part, const BuildContext& context,
                             std::string* reason) const {
    if (!hasBody(part, "pattern", reason)) return false;
    // The Booleans of all its copies share one budget: 10,000 copies, each well within its own
    // limits, took hours.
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

bool MirrorFeature::applyTo(BuiltPart& part, const BuildContext& context,
                            std::string* reason) const {
    if (!hasBody(part, "mirror", reason)) return false;
    const model::BooleanSeries series;
    std::string why;
    const auto mirror = mirrorIn(context.bodies, &why);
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

DrawnFineness HoleFeature::drawnFineness() const {
    return DrawnFineness::of(m_segments, 0.0);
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

std::unique_ptr<topo::Solid> HoleFeature::body(const BuildContext& context,
                                               std::string* reason) const {
    const auto fail = [reason](std::string why) { return failWith(reason, std::move(why)); };
    if (context.bodies.empty()) {
        return fail("a hole is drilled into the part: there is no part before it");
    }
    if (m_face.empty()) return fail("no face is chosen to drill into");
    std::string why;
    const auto face = model::planeOfFace(context.bodies, m_face, &why);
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
        const auto reach = reachOf(context.bodies, at, into);
        if (!reach || !(reach->second > 1e-9)) return fail("the part is not behind its face");
        depth = reach->second * 1.01 + 1e-6;  // out of the far side
        pointed = false;
    } else if (m_extent == Extent::UpToFace) {
        if (m_upToFace.empty()) return fail("no face is chosen to go up to");
        const std::string upTo = "the face it goes up to (" + m_upToFace + ")";
        const auto to = model::planeOfFace(context.bodies, m_upToFace, &why);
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
    auto tool = model::exact::revolve(profile, plane, at, into, 2.0 * math::kPi, m_featureID, &why);
    if (!tool) return fail("the hole could not be made: " + why);
    // Each surface named for what it is (`top`, `wall`, `bottom`, `bore`, `boreFloor`, `sink`).
    for (auto& f : tool->faces()) {
        if (f.topoId.isValid()) f.topoId = topo::TopologyID::fromTag(holeName(f.topoId.tag()));
    }
    for (auto& e : tool->edges()) {
        if (e.topoId.isValid()) e.topoId = topo::TopologyID::fromTag(holeName(e.topoId.tag()));
    }
    return tool;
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
        if (applyFeature(*feat, part, nullptr, before, placed) != Applied::Done) return nullptr;
        before.push_back(feat.get());
    }
    return gather(part.takeBodies());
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
    // The part as it stands, and its picture, made (or reused); a cancel while it is made leaves a
    // cancelled build, no part.
    const auto finish = [&] {
        result.met = part.met();
        result.bodies = part.bodyCount();
        for (const auto& [feature, edges] : part.followed()) {
            if (!edges.empty()) result.followed.emplace(feature, edges);
        }
        if (!part.empty() && !cancelled()) {
            std::map<std::string, DrawnFineness> fineness;
            for (const auto& feature : m_features) {
                const DrawnFineness drawn = feature->drawnFineness();
                if (!drawn.isAsAnyOther()) fineness.emplace(feature->featureID(), drawn);
            }
            result.shape = makeShape(part, fineness, options.previous, control);
        }
        if (cancelled()) {
            result.cancelled = true;
            result.shape.reset();
        }
        result.solid = result.shape != nullptr ? result.shape->solid : nullptr;
        if (!part.empty() && result.shape == nullptr && !result.cancelled &&
            result.failedFeatureIndex < 0) {
            failedAt(limit - 1, "there is not the memory for the part it makes");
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
            // The part as it stood before the failing feature, which is gone where that worked on
            // it: build it again up to there. Only a failed build pays for this; a successful one
            // copies nothing.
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
    const auto readNow = [&](const StoredReference& kept) {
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

BuiltPart FeatureTree::replayUpTo(int limit, BuildControl* control) const {
    BuiltPart part;
    std::vector<const Feature*> before;
    Placed placed;
    for (int i = 0; i < limit; ++i) {
        if (control && control->cancel) return {};
        const Feature& feature = *m_features[static_cast<size_t>(i)];
        if (!takesPart(feature)) continue;
        // Built the first time; cannot fail now.
        if (applyFeature(feature, part, nullptr, before, placed) != Applied::Done) return {};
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
