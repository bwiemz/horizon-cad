// The rest of the part modeller for a model: loft, sweep, draft, combining
// bodies, datum geometry, and measuring what is there.

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "CadToolsCommon.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Measure.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/ReferenceGeometry.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::ai::detail {

namespace {

using math::Vec3;

const topo::Solid& solidOf(const CadContext& context) {
    const topo::Solid* solid = context.document.solid();
    if (solid == nullptr) throw ArgError("the part has no solid yet");
    return *solid;
}

doc::BodyOperation operationOf(const CadContext& context, const json& in) {
    static const std::vector<std::string> names = {"new", "join", "cut", "intersect"};
    const std::string fallback = context.document.solid() != nullptr ? "join" : "new";
    return doc::bodyOperationFromName(choice(in, "operation", names, fallback))
        .value_or(doc::BodyOperation::NewBody);
}

json operationSchema() {
    return enumSchema({"new", "join", "cut", "intersect"},
                      "how the new body combines with the part (default join if there is a "
                      "part, else new)");
}

// --- loft / sweep -------------------------------------------------------------

/// The sketches of the ids that @p in has as @p key, which says @p what they are.
std::vector<std::shared_ptr<doc::Sketch>> sketchesOf(const CadContext& context, const json& in,
                                                     const char* key, const char* what) {
    if (!has(in, key) || !in[key].is_array()) {
        throw ArgError("\"" + std::string(key) + "\" must be a list of sketch ids, " + what);
    }
    std::vector<std::shared_ptr<doc::Sketch>> sketches;
    for (const json& id : in[key]) {
        sketches.push_back(sketchOf(context.document, json{{"id", id}}, "id"));
    }
    return sketches;
}

/// Of a loft's "start_point" and "end_point", which are @p where.
json loftPointSchema(const std::string& where) {
    json schema = object(
        {{"height", numberSchema("mm from that section's plane, the way the loft goes there (with "
                                 "one section, along its plane's normal to an end point and "
                                 "against it to a start point); negative goes back into the loft, "
                                 "for a hollow end")},
         {"x", numberSchema("mm along the sketch's x axis from over the middle of its outline, "
                            "default 0")},
         {"y", numberSchema("the same along its y axis, default 0")},
         {"rounded", booleanSchema("true: round to it, as a dome; default false: sharp")}},
        {"height"});
    schema["description"] = "a point " + where + " that the loft comes to, if it is to";
    return schema;
}

/// The point that a loft starts or ends at, which @p in says as @p key, if it does.
std::optional<model::LoftPoint> loftPointOf(const json& in, const char* key) {
    if (!has(in, key)) return std::nullopt;
    const json& given = in[key];
    if (!given.is_object()) {
        throw ArgError("\"" + std::string(key) + "\" must be an object with a \"height\"");
    }
    model::LoftPoint point;
    point.height = number(given, "height");
    if (point.height == 0.0) {
        throw ArgError("the height of \"" + std::string(key) + "\" cannot be 0");
    }
    point.aside = {number(given, "x", 0.0), number(given, "y", 0.0)};
    point.isRounded = boolean(given, "rounded", false);
    return point;
}

ToolResult loft(const CadContext& context, const json& in) {
    auto sections = sketchesOf(context, in, "sketch_ids", "first to last");
    const model::LoftEnds ends{loftPointOf(in, "start_point"), loftPointOf(in, "end_point")};
    if (sections.empty() || (sections.size() < 2 && !ends.start && !ends.end)) {
        throw ArgError("a loft needs at least two sections, or one and a point");
    }
    std::vector<std::shared_ptr<doc::Sketch>> guides;
    if (has(in, "guide_sketch_ids")) {
        guides = sketchesOf(context, in, "guide_sketch_ids", "the curves it goes along");
    }
    for (const auto& guide : guides) {
        if (std::find(sections.begin(), sections.end(), guide) != sections.end()) {
            throw ArgError("sketch " + std::to_string(guide->id()) +
                           " cannot be a section and a guide too");
        }
    }
    const std::string between = choice(in, "between", {"smooth", "straight"}, "smooth");
    auto feature = std::make_unique<doc::LoftFeature>(std::move(sections), std::move(guides));
    feature->setBetween(between == "straight" ? model::exact::Between::Straight
                                              : model::exact::Between::Smooth);
    feature->setEnds(ends);
    feature->setOperation(operationOf(context, in));
    return addFeature(context, std::move(feature), "Loft");
}

ToolResult sweep(const CadContext& context, const json& in) {
    auto profile = sketchOf(context.document, in, "profile_sketch_id");
    auto path = sketchOf(context.document, in, "path_sketch_id");
    if (profile == path) throw ArgError("the profile and the path must be different sketches");
    auto feature = std::make_unique<doc::SweepFeature>(profile, path);
    feature->setOperation(operationOf(context, in));
    return addFeature(context, std::move(feature), "Sweep");
}

// --- draft / combine ----------------------------------------------------------

ToolResult draft(const CadContext& context, const json& in) {
    solidOf(context);
    const double angle = number(in, "angle");
    if (!(std::abs(angle) > 0.0) || std::abs(angle) >= 45.0) {
        throw ArgError("\"angle\" must be between -45 and 45 degrees, not 0");
    }
    const Vec3 pull = direction(in, "pull_direction", Vec3::UnitZ);
    const Vec3 neutral = vec3(in, "neutral_point", Vec3::Zero);
    return addFeature(context, std::make_unique<doc::DraftFeature>(pull, neutral, angle * kDegree),
                      "Draft");
}

ToolResult combineBodies(const CadContext& context, const json& in) {
    solidOf(context);
    if (context.document.bodyCount() < 2) {
        throw ArgError(
            "the part is one body: there is nothing to combine (make bodies with "
            "operation \"new\" first)");
    }
    const std::string operation = choice(in, "operation", {"union", "subtract", "intersect"});
    const model::BooleanType type = operation == "union"      ? model::BooleanType::Union
                                    : operation == "subtract" ? model::BooleanType::Subtract
                                                              : model::BooleanType::Intersect;
    return addFeature(context, std::make_unique<doc::BooleanFeature>(type), "Combine bodies");
}

// --- datum geometry -----------------------------------------------------------

ToolResult addDatum(const CadContext& context, const json& in) {
    const std::string kind = choice(in, "kind", {"plane", "axis", "point"});
    std::unique_ptr<doc::DatumFeature> feature;
    if (kind == "plane") {
        const Vec3 normal = direction(in, "normal");
        Vec3 xAxis = has(in, "x_axis")                         ? direction(in, "x_axis")
                     : std::abs(normal.dot(Vec3::UnitX)) < 0.9 ? Vec3::UnitX
                                                               : Vec3::UnitY;
        xAxis = xAxis - normal * xAxis.dot(normal);
        if (!(xAxis.length() > 1e-9)) throw ArgError("\"x_axis\" must not be along \"normal\"");
        feature = doc::DatumFeature::makePlane(
            model::DatumPlane{vec3(in, "origin", Vec3::Zero), normal, xAxis.normalized()});
    } else if (kind == "axis") {
        feature = doc::DatumFeature::makeAxis(
            model::DatumAxis{vec3(in, "origin", Vec3::Zero), direction(in, "direction")});
    } else {
        feature = doc::DatumFeature::makePoint(model::DatumPoint{vec3(in, "position")});
    }
    return addFeature(context, std::move(feature), "Datum " + kind);
}

// --- measure ------------------------------------------------------------------

/// What a measurement is taken from: a point, a straight edge, or a flat
/// face.
struct Target {
    enum class Kind { Point, Edge, Face } kind = Kind::Point;
    Vec3 a;       ///< the point; an edge's start; a point on the face
    Vec3 b;       ///< an edge's end
    Vec3 normal;  ///< a face's, out of the part
};

Target targetOf(const CadContext& context, const json& in, const char* key) {
    if (!has(in, key) || !in[key].is_object()) {
        throw ArgError(std::string("\"") + key +
                       "\" must be {\"point\": [x,y,z]}, {\"edge\": id} or {\"face\": id or name}");
    }
    const json& spec = in[key];
    Target target;
    if (has(spec, "point")) {
        target.a = vec3(spec, "point");
        return target;
    }
    const topo::Solid& solid = solidOf(context);
    if (has(spec, "face")) {
        const std::string name = faceNameOf(context, text(spec, "face"));
        const topo::Face* face = model::findFace(solid, name);
        if (face == nullptr) throw ArgError("there is no face \"" + name + "\"; use list_faces");
        const auto plane = model::planeOf(*face);
        if (!plane) {
            throw ArgError("face \"" + name +
                           "\" is not flat: list_faces gives a round one's radius and axis");
        }
        target.kind = Target::Kind::Face;
        target.a = plane->origin;
        target.normal = plane->normal;
        return target;
    }
    if (has(spec, "edge")) {
        const std::string name = text(spec, "edge");
        // Its pieces (a Boolean splits a straight edge; a curve is chords):
        // straight when they all lie along one line.
        std::vector<const topo::Edge*> pieces;
        for (const topo::Edge* edge : model::findEdges(solid, name)) {
            if (edge->topoId.tag().find("/seam:") != std::string::npos) continue;
            const topo::HalfEdge* he = edge->halfEdge;
            if (!he || !he->origin || !he->next || !he->next->origin) continue;
            pieces.push_back(edge);
        }
        if (pieces.empty()) throw ArgError("there is no edge \"" + name + "\"; use list_edges");
        const auto line = model::MateGeometry::frameForEdges(pieces);
        if (!line || line->kind != model::MateFrameKind::Line) {
            throw ArgError("edge \"" + name + "\" is curved: measure its points");
        }
        Vec3 lo = pieces.front()->halfEdge->origin->point;
        Vec3 hi = lo;
        for (const topo::Edge* piece : pieces) {
            for (const Vec3& point :
                 {piece->halfEdge->origin->point, piece->halfEdge->next->origin->point}) {
                if (point.dot(line->direction) < lo.dot(line->direction)) lo = point;
                if (point.dot(line->direction) > hi.dot(line->direction)) hi = point;
            }
        }
        target.kind = Target::Kind::Edge;
        target.a = lo;
        target.b = hi;
        return target;
    }
    throw ArgError(std::string("\"") + key + "\" names no point, edge or face");
}

ToolResult measure(const CadContext& context, const json& in) {
    const Target from = targetOf(context, in, "from");
    const Target to = targetOf(context, in, "to");
    using K = Target::Kind;
    json out = json::object();
    const auto planeDistance = [](const Vec3& point, const Target& face) {
        return std::abs((point - face.a).dot(face.normal));
    };
    if (from.kind == K::Point && to.kind == K::Point) {
        out["distance"] = round6(model::measure::distance(from.a, to.a));
        out["delta"] = toJson(to.a - from.a);
    } else if (from.kind == K::Face && to.kind == K::Face) {
        const double angle = model::measure::angleBetween(from.normal, to.normal) / kDegree;
        out["angle_between_normals_deg"] = round6(angle);
        if (std::abs(std::abs(from.normal.dot(to.normal)) - 1.0) < 1e-9) {
            out["distance"] = round6(planeDistance(to.a, from));  // parallel: a thickness
        }
    } else if ((from.kind == K::Point && to.kind == K::Face) ||
               (from.kind == K::Face && to.kind == K::Point)) {
        const Target& face = from.kind == K::Face ? from : to;
        const Target& point = from.kind == K::Point ? from : to;
        out["distance"] = round6(planeDistance(point.a, face));
    } else if (from.kind == K::Edge && to.kind == K::Edge) {
        out["distance"] = round6(model::measure::segmentToSegment(from.a, from.b, to.a, to.b));
        // Between lines, not directions: an edge's way round is arbitrary.
        const double raw = model::measure::angleBetween(from.b - from.a, to.b - to.a) / kDegree;
        out["angle_deg"] = round6(std::min(raw, 180.0 - raw));
    } else if (from.kind == K::Edge || to.kind == K::Edge) {
        const Target& edge = from.kind == K::Edge ? from : to;
        const Target& other = from.kind == K::Edge ? to : from;
        if (other.kind == K::Point) {
            out["distance"] = round6(model::measure::pointToSegment(other.a, edge.a, edge.b));
        } else {
            // An edge and a face: the distances of its ends, and its angle to
            // the face's plane.
            out["distance_from_start"] = round6(planeDistance(edge.a, other));
            out["distance_from_end"] = round6(planeDistance(edge.b, other));
            const double toNormal =
                model::measure::angleBetween(edge.b - edge.a, other.normal) / kDegree;
            out["angle_to_plane_deg"] = round6(std::abs(90.0 - toNormal));
        }
    }
    out["units"] = "mm, degrees";
    return ToolResult::ok(out);
}

json targetSchema(const std::string& description) {
    json schema = object({{"point", pointSchema("[x,y,z]")},
                          {"edge", stringSchema("a straight edge's id from list_edges")},
                          {"face", stringSchema("a flat face: id or name from list_faces, or top, "
                                                "bottom, front, back, left, right")}});
    schema["description"] = description;
    return schema;
}

}  // namespace

void registerAdvancedTools(ToolRegistry& registry, const Context& context) {
    const auto add = [&registry, &context](ToolSpec spec, ToolAccess access,
                                           ToolResult (*handler)(const CadContext&, const json&)) {
        registry.add(std::move(spec), access,
                     [context, handler](const json& in) { return handler(*context, in); });
    };

    add({"loft",
         "Loft a solid through two or more sketches' closed profiles, first to last (for example "
         "a rectangle on XY and a smaller one on XY with offset 20). The profiles may be of "
         "different shapes and have different numbers of corners, such as a square and a circle. "
         "It can also start or end at a point past them, sharp like a cone's or a spire's, or "
         "rounded like a dome's or a nose's; one sketch and a point are enough. "
         "Guides steer its shape between them: curves its sides go along.",
         object(
             {{"sketch_ids", arraySchema(json{{"type", "integer"}}, "the sections, in order")},
              {"start_point", loftPointSchema("before the first section")},
              {"end_point", loftPointSchema("past the last section")},
              {"guide_sketch_ids",
               arraySchema(json{{"type", "integer"}},
                           "sketches of guide curves, if any: each an open chain, such as an arc, "
                           "or arcs and lines that run smoothly into one another, that touches "
                           "the outline of every section from the first to the last, on a plane "
                           "across the sections (for sections parallel to XY, on XZ or YZ). One "
                           "sketch may hold several, such as the left and right side of a vase. "
                           "One guide moves the outline, two also turn it and change its size, "
                           "three or more stretch it. With a point at an end, every guide goes "
                           "through that too, and says how the loft comes to it")},
              {"between",
               enumSchema({"smooth", "straight"},
                          "through three or more sections: smooth (default) goes through all "
                          "of them in one curved side; straight goes flat from each to the "
                          "next, with an edge at every section")},
              {"operation", operationSchema()}},
             {"sketch_ids"})},
        ToolAccess::Modify, &loft);

    add({"sweep",
         "Sweep a sketch's closed profile, with any holes in it, along a path: another sketch's "
         "chain of lines, arcs and splines, open or closed, joined end to end and drawn in any "
         "order. Draw the profile on a plane square to the path where it starts (a path on XZ "
         "starting along +X wants its profile on YZ).",
         object({{"profile_sketch_id", integerSchema("the closed profile")},
                 {"path_sketch_id", integerSchema("the path")},
                 {"operation", operationSchema()}},
                {"profile_sketch_id", "path_sketch_id"})},
        ToolAccess::Modify, &sweep);

    add({"draft",
         "Taper the part's side faces by an angle, as for a moulded part: faces along the pull "
         "direction lean out above the plane through neutral_point, or in; a hole's lean the other "
         "way. Fillets along them keep their radius.",
         object({{"angle", numberSchema("degrees, -45 to 45 (negative leans in)")},
                 {"pull_direction", pointSchema("[x,y,z], default [0,0,1]")},
                 {"neutral_point", pointSchema("[x,y,z], default origin")}},
                {"angle"})},
        ToolAccess::Modify, &draft);

    add({"combine_bodies",
         "Combine the part's separate bodies (made with operation \"new\") into one: union, "
         "subtract (the later bodies from the first) or intersect.",
         object({{"operation", enumSchema({"union", "subtract", "intersect"}, "")}},
                {"operation"})},
        ToolAccess::Modify, &combineBodies);

    add({"add_datum",
         "Add reference geometry: a datum plane (origin, normal, x_axis) to sketch on "
         "(create_sketch "
         "datum), an axis (origin, direction), or a point (position).",
         object({{"kind", enumSchema({"plane", "axis", "point"}, "")},
                 {"origin", pointSchema("plane, axis: [x,y,z], default origin")},
                 {"normal", pointSchema("plane: [x,y,z]")},
                 {"x_axis", pointSchema("plane: its x direction [x,y,z]")},
                 {"direction", pointSchema("axis: [x,y,z]")},
                 {"position", pointSchema("point: [x,y,z]")}},
                {"kind"})},
        ToolAccess::Modify, &addDatum);

    add({"measure",
         "Measure between two things: points, straight edges (ids from list_edges) or flat faces "
         "(from list_faces). Gives the distance (a wall's thickness between parallel faces, a "
         "point's height above a face, the gap between edges) and angles. Use it to check what "
         "was made.",
         object({{"from", targetSchema("{\"point\": [x,y,z]} | {\"edge\": id} | {\"face\": id}")},
                 {"to", targetSchema("the same kinds")}},
                {"from", "to"})},
        ToolAccess::Read, &measure);
}

}  // namespace hz::ai::detail
