// The drawing sheet tools: what a sheet shows, and the Drawing menu's
// changes to it, named rather than clicked. The host (the window) makes
// each change, one undo step, as the menu's command does.

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "CadToolsCommon.h"
#include "horizon/ai/CadTools.h"
#include "horizon/modeling/GeometricTolerance.h"

namespace hz::ai {

namespace {

using detail::ArgError;
using detail::boolean;
using detail::choice;
using detail::has;
using detail::integer;
using detail::number;
using detail::object;
using detail::text;
using nlohmann::json;

/// No view number past this: a sheet has a handful.
constexpr long long kMaxView = 999;
/// No move larger than this, in sheet millimetres: an A0 sheet is 1189 long.
constexpr double kMaxMove = 5000.0;

const std::vector<std::string> kPapers = {
    "a0", "a1", "a2", "a3", "a4", "ansi_a", "ansi_b", "ansi_c", "ansi_d", "letter", "tabloid"};
const std::vector<std::string> kFields = {"title", "part_number", "revision", "drawn_by",
                                          "date",  "material",    "company",  "sheet_number"};

int viewOf(const json& in) {
    return static_cast<int>(integer(in, "view", 0, kMaxView));
}

/// A switch given as true or false: 1 or 0; -1 when not given.
int switchOf(const json& in, const char* key) {
    if (!has(in, key)) return -1;
    return boolean(in, key, false) ? 1 : 0;
}

/// A point given as [x, y] in sheet millimetres.
std::pair<double, double> pointOf(const json& in, const char* key) {
    const json& given = in[key];
    if (!given.is_array() || given.size() != 2 || !given[0].is_number() || !given[1].is_number()) {
        throw ArgError(std::string("\"") + key + "\" must be [x, y] in sheet millimetres");
    }
    const double x = given[0].get<double>();
    const double y = given[1].get<double>();
    if (!(std::abs(x) <= kMaxMove) || !(std::abs(y) <= kMaxMove)) {
        throw ArgError(std::string("\"") + key + "\" is off any sheet");
    }
    return {x, y};
}

ToolResult apply(const SheetToolHooks& hooks, const SheetChange& change, json done) {
    const SheetChanged changed = hooks.change(change);
    if (!changed.error.empty()) return ToolResult::error(changed.error);
    if (!changed.step) done["note"] = "nothing changed: the sheet was already so";
    if (!changed.note.empty()) done["warning"] = changed.note;
    return ToolResult::ok(done, changed.step);
}

ToolResult setTitleBlock(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::TitleBlock;
    for (const std::string& key : kFields) {
        if (has(in, key.c_str())) {
            change.fields.emplace_back(key, detail::titleBlockField(in, key.c_str()));
        }
    }
    if (has(in, "paper")) {
        change.paper = choice(in, "paper", kPapers, std::nullopt);
        if (change.paper == "letter") change.paper = "ansi_a";
        if (change.paper == "tabloid") change.paper = "ansi_b";
    }
    if (has(in, "orientation")) {
        change.orientation = choice(in, "orientation", {"landscape", "portrait"}, std::nullopt);
    }
    if (change.fields.empty() && change.paper.empty() && change.orientation.empty()) {
        throw ArgError("give a title block field, \"paper\" or \"orientation\" to change");
    }
    return apply(hooks, change, {{"changed", "title block"}});
}

ToolResult setScale(const SheetToolHooks& hooks, const json& in) {
    if (!has(in, "scale")) throw ArgError("\"scale\" is required");
    SheetChange change;
    change.kind = SheetChange::Kind::Scale;
    const json& given = in["scale"];
    if (given.is_string() &&
        (given.get<std::string>() == "fit" || given.get<std::string>() == "")) {
        change.scale = 0.0;
    } else {
        change.scale = detail::drawingScale(in, "scale");
    }
    return apply(hooks, change, {{"changed", "scale"}});
}

ToolResult moveView(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::MoveView;
    change.view = viewOf(in);
    if (has(in, "to") == has(in, "by")) {
        throw ArgError(
            "give \"by\" ([dx, dy], sheet mm) or \"to\" ([x, y], the view's lower-left corner)");
    }
    change.to = has(in, "to");
    const auto [x, y] = pointOf(in, change.to ? "to" : "by");
    change.x = x;
    change.y = y;
    return apply(hooks, change, {{"changed", "view " + std::to_string(change.view) + " moved"}});
}

ToolResult removeView(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::RemoveView;
    change.view = viewOf(in);
    return apply(hooks, change,
                 {{"changed", "view " + std::to_string(change.view) +
                                  " removed, with any view taken from it; the views after "
                                  "it are numbered one less"}});
}

ToolResult setViewOptions(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::ViewSwitches;
    change.view = viewOf(in);
    change.hidden = switchOf(in, "hidden_edges");
    change.tangent = switchOf(in, "tangent_edges");
    change.centreLines = switchOf(in, "centre_lines");
    if (change.hidden < 0 && change.tangent < 0 && change.centreLines < 0) {
        throw ArgError("give \"hidden_edges\", \"tangent_edges\" or \"centre_lines\"");
    }
    return apply(hooks, change, {{"changed", "view " + std::to_string(change.view) + " options"}});
}

ToolResult dimension(const SheetToolHooks& hooks, const json& in, bool add) {
    SheetChange change;
    change.kind = add ? SheetChange::Kind::AddDimension : SheetChange::Kind::RemoveDimension;
    change.view = viewOf(in);
    change.edge = text(in, "edge");
    if (change.edge.empty()) throw ArgError("\"edge\" is required (list_view_edges names them)");
    return apply(
        hooks, change,
        {{"changed",
          std::string(add ? "dimension added to " : "dimensions removed from ") + change.edge}});
}

ToolResult holeCallout(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::HoleCallout;
    change.view = viewOf(in);
    change.edge = text(in, "edge");
    if (change.edge.empty()) {
        throw ArgError("\"edge\" is required: an edge of the hole, as list_view_edges names it");
    }
    return apply(hooks, change,
                 {{"changed", "hole called out in view " + std::to_string(change.view)}});
}

/// The characteristics' names, as the tools take them.
std::vector<std::string> characteristics() {
    using model::GeometricCharacteristic;
    std::vector<std::string> keys;
    for (int c = 0; c <= static_cast<int>(GeometricCharacteristic::Profile); ++c) {
        keys.push_back(model::Gdt::key(static_cast<GeometricCharacteristic>(c)));
    }
    return keys;
}

ToolResult tolerance(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::Tolerance;
    change.view = viewOf(in);
    change.edge = text(in, "edge");
    if (change.edge.empty()) throw ArgError("\"edge\" is required (list_view_edges names them)");
    change.characteristic = choice(in, "characteristic", characteristics());
    change.tolerance = number(in, "tolerance");
    change.diameterZone = boolean(in, "diameter_zone", false);
    change.condition = choice(in, "material_condition", {"none", "mmc", "lmc"}, "none");
    // None is a list too: a form tolerance refers to no datum.
    if (has(in, "datums") && !(in["datums"].is_array() && in["datums"].empty())) {
        change.datums = detail::strings(in, "datums");
    }
    return apply(hooks, change,
                 {{"changed", change.characteristic + " frame on " + change.edge + " in view " +
                                  std::to_string(change.view)}});
}

ToolResult datum(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::Datum;
    change.view = viewOf(in);
    change.edge = text(in, "edge");
    if (change.edge.empty()) throw ArgError("\"edge\" is required (list_view_edges names them)");
    change.label = text(in, "label", "");
    const SheetChanged changed = hooks.change(change);
    if (!changed.error.empty()) return ToolResult::error(changed.error);
    json done = {{"changed", "datum " + changed.label + " on " + change.edge + " in view " +
                                 std::to_string(change.view)},
                 {"label", changed.label}};
    if (!changed.note.empty()) done["warning"] = changed.note;
    return ToolResult::ok(done, changed.step);
}

/// A view the sheet added (a section, a detail or an auxiliary view): what it
/// is, its number and its letter, as the sheet gave them.
ToolResult addedView(const SheetToolHooks& hooks, const SheetChange& change,
                     const std::string& what) {
    const SheetChanged changed = hooks.change(change);
    if (!changed.error.empty()) return ToolResult::error(changed.error);
    json done = {
        {"changed", what + " " + changed.label + " of view " + std::to_string(change.view) +
                        ", added as view " + std::to_string(changed.view)},
        {"view", changed.view},
        {"label", changed.label}};
    if (!changed.note.empty()) done["warning"] = changed.note;
    return ToolResult::ok(done, changed.step);
}

ToolResult sectionView(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::SectionView;
    change.view = viewOf(in);
    change.vertical = choice(in, "cut", {"vertical", "horizontal"}, "vertical") == "vertical";
    change.offset = number(in, "offset", 0.0);
    // A vertical cut is seen from beside it, a horizontal one from above or
    // below.
    const std::vector<std::string> sides = change.vertical
                                               ? std::vector<std::string>{"left", "right"}
                                               : std::vector<std::string>{"down", "up"};
    if (has(in, "looking")) {
        const std::string looking =
            choice(in, "looking", {"left", "right", "up", "down"}, std::nullopt);
        if (looking != sides[0] && looking != sides[1]) {
            throw ArgError(std::string("a ") + (change.vertical ? "vertical" : "horizontal") +
                           " cut is seen looking \"" + sides[0] + "\" or \"" + sides[1] + "\"");
        }
        change.towardPositive = looking == sides[1];
    }
    change.label = text(in, "label", "");
    return addedView(hooks, change, "section");
}

ToolResult detailView(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::DetailView;
    change.view = viewOf(in);
    if (!has(in, "centre")) throw ArgError("\"centre\" is required: [x, y] in sheet millimetres");
    const auto [x, y] = pointOf(in, "centre");
    change.x = x;
    change.y = y;
    change.radius = detail::positive(in, "radius");
    try {
        change.scale = detail::drawingScale(in, "scale");
    } catch (const ArgError&) {
        throw ArgError(
            "\"scale\" must be a standard drawing scale such as \"2:1\" (sheet:model), larger "
            "than the view's; leave it out for twice the view's");
    }
    change.label = text(in, "label", "");
    return addedView(hooks, change, "detail");
}

ToolResult auxiliaryView(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::AuxiliaryView;
    change.view = viewOf(in);
    change.edge = text(in, "edge");
    if (change.edge.empty()) {
        throw ArgError(
            "\"edge\" is required: an edge drawn as a straight line in the view, as "
            "list_view_edges names it");
    }
    change.flip = boolean(in, "flip", false);
    change.label = text(in, "label", "");
    return addedView(hooks, change, "auxiliary view");
}

/// No note longer than this: a sheet's general notes are a paragraph or two.
constexpr std::size_t kMaxNote = 2000;

/// How many characters @p utf8 has: its bytes but the continuing ones.
std::size_t charactersIn(const std::string& utf8) {
    std::size_t n = 0;
    for (const char c : utf8) n += (static_cast<unsigned char>(c) & 0xC0U) != 0x80U ? 1 : 0;
    return n;
}

ToolResult note(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::Note;
    // Lines break at \n alone: a \r of a \r\n would be written in each line.
    for (const char c : text(in, "text")) {
        if (c != '\r') change.text.push_back(c);
    }
    if (change.text.find_first_not_of(" \t\n") == std::string::npos) {
        throw ArgError("\"text\" is required: the note's words, lines between \\n");
    }
    if (charactersIn(change.text) > kMaxNote) {
        throw ArgError("\"text\" is longer than a note: at most " + std::to_string(kMaxNote) +
                       " characters");
    }
    if (!has(in, "at")) throw ArgError("\"at\" is required: [x, y] in sheet millimetres");
    const auto [x, y] = pointOf(in, "at");
    change.x = x;
    change.y = y;
    change.height = detail::positive(in, "height", 3.5);
    if (change.height < 1.0 || change.height > 50.0) {
        throw ArgError("\"height\" is the letters' height on the paper: 1 to 50 mm");
    }
    change.alignment = choice(in, "alignment", {"left", "center", "right"}, "left");
    const SheetChanged changed = hooks.change(change);
    if (!changed.error.empty()) return ToolResult::error(changed.error);
    json done = {{"changed", "note written"}, {"note", changed.noteId}};
    if (!changed.note.empty()) done["warning"] = changed.note;
    return ToolResult::ok(done, changed.step);
}

ToolResult removeNote(const SheetToolHooks& hooks, const json& in) {
    SheetChange change;
    change.kind = SheetChange::Kind::RemoveNote;
    change.noteId = detail::id(in, "note");  // as get_sheet_info numbers notes
    return apply(hooks, change,
                 {{"changed", "note " + std::to_string(change.noteId) + " removed"}});
}

}  // namespace

void registerSheetTools(ToolRegistry& registry, SheetToolHooks hooks) {
    if (!hooks.info || !hooks.edges || !hooks.change) return;
    const auto shared = std::make_shared<SheetToolHooks>(std::move(hooks));
    const auto add = [&registry, &shared](
                         ToolSpec spec, ToolAccess access,
                         ToolResult (*handler)(const SheetToolHooks&, const json&)) {
        registry.add(std::move(spec), access,
                     [shared, handler](const json& in) { return handler(*shared, in); });
    };
    const json viewSchema =
        detail::integerSchema("the view's number, as get_sheet_info numbers them (from 0)");

    registry.add({"get_sheet_info",
                  "What the drawing sheet shows: its paper and size in mm, its scale, its title "
                  "block, and its views, numbered from 0: each one's kind (front, top, right, "
                  "isometric; a section or a detail), label, scale, lower-left corner and size "
                  "on the sheet in mm, what it shows (hidden edges, tangent edges, centre "
                  "lines) and its dimensions; and the notes written on it, numbered for "
                  "remove_note. Sheet coordinates: mm from the lower-left corner of the paper.",
                  object(json::object())},
                 ToolAccess::Read,
                 [shared](const json&) { return ToolResult::ok(shared->info()); });

    registry.add(
        {"list_view_edges",
         "The part's edges one view shows, by name, for add_dimension: each one's name, whether "
         "it is seen or hidden, what it is (straight, circle, arc or curve), what a dimension "
         "of it would say (a length, a circle's diameter, an arc's radius, in mm) and where it "
         "is on the sheet (its midpoint).",
         object({{"view", viewSchema}}, {"view"})},
        ToolAccess::Read, [shared](const json& in) {
            std::string error;
            json edges = shared->edges(viewOf(in), &error);
            if (!error.empty()) return ToolResult::error(error);
            return ToolResult::ok(edges);
        });

    json fieldSchemas = {
        {"paper", detail::enumSchema(kPapers,
                                     "paper size; on new paper the views are laid "
                                     "out again")},
        {"orientation", detail::enumSchema({"landscape", "portrait"}, "paper orientation")}};
    for (const std::string& key : kFields) {
        fieldSchemas[key] = detail::stringSchema("the title block's " + key);
    }
    add({"set_title_block",
         "Change the sheet's title block fields (those given; the others stay), and its paper "
         "or orientation. One undo step.",
         object(std::move(fieldSchemas))},
        ToolAccess::Modify, &setTitleBlock);
    add({"set_sheet_scale",
         "Lay the sheet's views out again at a scale: \"1:2\", \"2:1\" (sheet:model), or "
         "\"fit\" for the largest standard scale that fits. Sections and details are kept. "
         "One undo step.",
         object({{"scale", detail::stringSchema("\"1:2\", \"1:1\", \"2:1\"... or \"fit\"")}},
                {"scale"})},
        ToolAccess::Modify, &setScale);
    add({"move_view",
         "Move a view on the sheet, by [dx, dy] or to [x, y] (its lower-left corner), in sheet "
         "mm. Notes drawn in it move with it. One undo step.",
         object({{"view", viewSchema},
                 {"by", detail::arraySchema(detail::numberSchema("mm"), "[dx, dy], sheet mm")},
                 {"to", detail::arraySchema(detail::numberSchema("mm"),
                                            "[x, y], the view's new lower-left corner")}},
                {"view"})},
        ToolAccess::Modify, &moveView);
    add({"remove_view",
         "Remove a view from the sheet, and any section or detail taken from it. The views "
         "after it are numbered one less. A sheet keeps at least one view. One undo step.",
         object({{"view", viewSchema}}, {"view"})},
        ToolAccess::Modify, &removeView);
    add({"set_view_options",
         "Show or leave out a view's hidden edges, tangent edges (where a fillet meets a face) "
         "and centre lines. Those not given stay as they are. One undo step.",
         object({{"view", viewSchema},
                 {"hidden_edges", detail::booleanSchema("show hidden edges (dashed)")},
                 {"tangent_edges", detail::booleanSchema("show tangent edges")},
                 {"centre_lines", detail::booleanSchema("show centre lines")}},
                {"view"})},
        ToolAccess::Modify, &setViewOptions);
    add({"add_section_view",
         "Add a section view: the part cut through a front, top or side view and seen square "
         "to the cut, its cut faces hatched, captioned \"SECTION A-A\", with the cut line and "
         "its letters marked on the view it goes through. A vertical cut runs up the view, a "
         "horizontal one across it, through the view's centre or \"offset\" mm (on the part) "
         "to its right or up. The section is placed where there is room. One undo step.",
         object({{"view", viewSchema},
                 {"cut", detail::enumSchema({"vertical", "horizontal"},
                                            "the cut's direction on the view; vertical if not "
                                            "given")},
                 {"offset", detail::numberSchema("mm on the part from the view's centre: to its "
                                                 "right for a vertical cut, up for a "
                                                 "horizontal one; 0 if not given")},
                 {"looking", detail::enumSchema({"left", "right", "up", "down"},
                                                "which way the section is seen: left or right "
                                                "for a vertical cut, up or down for a "
                                                "horizontal one; left or down if not given")},
                 {"label", detail::stringSchema("its letter, e.g. \"A\"; the next free one if "
                                                "not given")}},
                {"view"})},
        ToolAccess::Modify, &sectionView);
    add({"add_detail_view",
         "Add a detail view: a circle of a view drawn larger, captioned \"DETAIL B (2:1)\", the "
         "circle and its letter marked on the view it is of. Give the circle's centre on the "
         "sheet (list_view_edges says where each edge's midpoint is) and its radius on the "
         "part. The detail is placed where there is room. One undo step.",
         object({{"view", viewSchema},
                 {"centre", detail::arraySchema(detail::numberSchema("mm"),
                                                "[x, y] in sheet mm, on the view")},
                 {"radius", detail::numberSchema("the circle's radius on the part, in mm")},
                 {"scale", detail::stringSchema("a standard scale larger than the view's: "
                                                "\"2:1\", \"5:1\" or \"10:1\" (sheet:model) "
                                                "for a view at 1:1; twice the view's (or the "
                                                "next above) if not given")},
                 {"label", detail::stringSchema("its letter, e.g. \"B\"; the next free one if "
                                                "not given")}},
                {"view", "centre", "radius"})},
        ToolAccess::Modify, &detailView);
    add({"add_auxiliary_view",
         "Add an auxiliary view: the part seen square to an edge of a front, top or side view, "
         "so a face that view shows edge-on (as an inclined line) is drawn at its true size and "
         "shape, as no standard view draws it. Name an edge drawn as a straight line in the "
         "view (a straight edge, or a circle seen edge-on), as list_view_edges does. It is "
         "folded out about the edge as the standard views are, seen from beyond the edge, "
         "captioned \"VIEW A\", with an arrow and its letter on the view it is taken from. "
         "At that view's scale, placed where there is room. One undo step.",
         object({{"view", viewSchema},
                 {"edge", detail::stringSchema("the edge's name from list_view_edges")},
                 {"flip", detail::booleanSchema("look from the view's middle toward the edge "
                                                "instead of from beyond it")},
                 {"label", detail::stringSchema("its letter, e.g. \"A\"; the next free one if "
                                                "not given")}},
                {"view", "edge"})},
        ToolAccess::Modify, &auxiliaryView);
    add({"add_note",
         "Write a note on the sheet, as a drafter writes one by hand: general notes "
         "(\"NOTES:\\n1. ALL DIMENSIONS IN MM.\\n2. BREAK SHARP EDGES.\"), usually above the "
         "title block, or a word or two beside a view. Lines are separated by \\n. It is saved "
         "with the sheet, and one inside a view moves with the view. get_sheet_info lists the "
         "notes there. One undo step.",
         object({{"text", detail::stringSchema("the note's words; lines between \\n")},
                 {"at", detail::arraySchema(detail::numberSchema("mm"),
                                            "[x, y] in sheet mm: where its first line's "
                                            "baseline is, at its left end unless aligned "
                                            "otherwise")},
                 {"height", detail::numberSchema("the letters' height on the paper, in mm "
                                                 "(1 to 50); 3.5 if not given")},
                 {"alignment",
                  detail::enumSchema({"left", "center", "right"},
                                     "which end of each line \"at\" is; left if not given")}},
                {"text", "at"})},
        ToolAccess::Modify, &note);
    add({"remove_note",
         "Remove a note written on the sheet, by its number from get_sheet_info. The sheet's "
         "own texts (title block, view captions, dimensions) are not notes. One undo step.",
         object({{"note", detail::integerSchema("the note's number from get_sheet_info")}},
                {"note"})},
        ToolAccess::Modify, &removeNote);
    add({"add_dimension",
         "Dimension an edge in a view, measured from the part and kept up to date with it: a "
         "straight edge's length, a circle's diameter, an arc's radius. Name the edge as "
         "list_view_edges does. One undo step.",
         object({{"view", viewSchema},
                 {"edge", detail::stringSchema("the edge's name from list_view_edges")}},
                {"view", "edge"})},
        ToolAccess::Modify,
        [](const SheetToolHooks& h, const json& in) { return dimension(h, in, true); });
    add({"add_hole_callout",
         "Call out a hole in a view: its size and depth as its Hole feature says, with a "
         "counterbore's or countersink's, and how many of it the part has (\"3× ⌀6.6 THRU\"), "
         "on a leader from the hole. Name an edge of the hole as list_view_edges does (one "
         "marked with its \"hole\"); call it out in the view that looks along the hole, where "
         "it is a circle. One undo step.",
         object({{"view", viewSchema},
                 {"edge", detail::stringSchema("an edge of the hole, from list_view_edges")}},
                {"view", "edge"})},
        ToolAccess::Modify, &holeCallout);
    add({"add_geometric_tolerance",
         "Put a GD&T feature control frame (ASME Y14.5, ISO 1101) on an edge in a view: its "
         "characteristic, its tolerance in mm, a cylindrical zone (⌀, for an axis or a "
         "hole's position), MMC or LMC, and up to three datums in order (primary, secondary, "
         "tertiary), each one add_datum put on the sheet first. Flatness, straightness, "
         "circularity and cylindricity refer to no datum; orientation, position, runout, "
         "concentricity and symmetry need one. A hole's frame hangs under its callout. "
         "Name the edge as list_view_edges does. One undo step.",
         object({{"view", viewSchema},
                 {"edge", detail::stringSchema("the edge's name from list_view_edges")},
                 {"characteristic", detail::enumSchema(characteristics(), "what is toleranced")},
                 {"tolerance", detail::numberSchema("the zone's size, in mm")},
                 {"diameter_zone",
                  detail::booleanSchema("a cylindrical zone: ⌀ before the tolerance")},
                 {"material_condition",
                  detail::enumSchema({"none", "mmc", "lmc"},
                                     "the zone at maximum or least material condition; "
                                     "none: regardless of feature size")},
                 {"datums", detail::arraySchema(detail::stringSchema("a datum's letter"),
                                                "the datums referred to, primary first")}},
                {"view", "edge", "characteristic", "tolerance"})},
        ToolAccess::Modify, &tolerance);
    add({"add_datum",
         "Make an edge in a view a datum feature: a triangle on it and its letter boxed, for "
         "add_geometric_tolerance frames to refer to. Letters are A, B, C... (never I, O or "
         "Q), each once on the sheet; leave \"label\" out for the next free one. One undo "
         "step.",
         object({{"view", viewSchema},
                 {"edge", detail::stringSchema("the edge's name from list_view_edges")},
                 {"label", detail::stringSchema("the datum's letter, e.g. \"A\"")}},
                {"view", "edge"})},
        ToolAccess::Modify, &datum);
    add({"remove_dimension",
         "Remove what is on an edge in a view: its dimensions, its hole's callout, its "
         "tolerance frames and its datum. One undo step.",
         object({{"view", viewSchema},
                 {"edge", detail::stringSchema("the edge's name, as get_sheet_info lists it")}},
                {"view", "edge"})},
        ToolAccess::Modify,
        [](const SheetToolHooks& h, const json& in) { return dimension(h, in, false); });
}

}  // namespace hz::ai
