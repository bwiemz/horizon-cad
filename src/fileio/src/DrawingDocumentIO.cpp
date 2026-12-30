#include "horizon/fileio/DrawingDocumentIO.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <locale>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "SheetLines.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/AtomicFile.h"
#include "horizon/fileio/Migration.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

namespace hz::io {

using json = nlohmann::json;
namespace fs = std::filesystem;

namespace {

/// The newest format this version reads. A sheet is written as the oldest
/// format that holds all it has: 6 with an auxiliary view, 5 with geometric
/// tolerances or datums, 4 with hole callouts, else 3, so it still opens in a
/// version that reads that far.
constexpr int kVersion = 6;
constexpr int kVersionWithGdt = 5;
constexpr int kVersionWithCallouts = 4;
constexpr int kVersionWithoutCallouts = 3;
/// The key of what a view keeps by names from before, by when they were given.
constexpr std::array<std::pair<doc::NameAge, const char*>, 4> kFormerNotes{
    {{doc::NameAge::BeforeBooleans, "former"},
     {doc::NameAge::BeforeBlends, "former33"},
     {doc::NameAge::BeforeShells, "former34"},
     {doc::NameAge::BeforeLofts, "former35"}}};
constexpr double kHatchSpacing = 3.0;  ///< sheet millimetres between a section's hatch lines

// Each field read by its type, defaulted when missing or of another type: a
// field of the wrong type in a hostile file threw from json::value().
double number(const json& j, const char* key, double fallback) {
    const auto it = j.find(key);
    return it != j.end() && it->is_number() ? it->get<double>() : fallback;
}

std::string text(const json& j, const char* key, const std::string& fallback = {}) {
    const auto it = j.find(key);
    return it != j.end() && it->is_string() ? it->get<std::string>() : fallback;
}

bool flag(const json& j, const char* key, bool fallback) {
    const auto it = j.find(key);
    return it != j.end() && it->is_boolean() ? it->get<bool>() : fallback;
}

json vec3(const math::Vec3& v) {
    return json::array({v.x, v.y, v.z});
}

math::Vec3 vec3(const json& j, const char* key, const math::Vec3& fallback) {
    const auto it = j.find(key);
    if (it == j.end() || !it->is_array() || it->size() != 3) return fallback;
    for (const auto& c : *it) {
        if (!c.is_number() || !std::isfinite(c.get<double>())) return fallback;
    }
    return {(*it)[0].get<double>(), (*it)[1].get<double>(), (*it)[2].get<double>()};
}

const char* viewName(model::StandardView view) {
    switch (view) {
        case model::StandardView::Front:
            return "front";
        case model::StandardView::Top:
            return "top";
        case model::StandardView::Right:
            return "right";
        case model::StandardView::Isometric:
            return "isometric";
    }
    return "front";
}

const char* roleName(model::ViewRole role) {
    switch (role) {
        case model::ViewRole::Section:
            return "section";
        case model::ViewRole::Detail:
            return "detail";
        case model::ViewRole::Auxiliary:
            return "auxiliary";
        case model::ViewRole::Projection:
            break;
    }
    return "projection";
}

model::ViewRole roleNamed(const std::string& name) {
    if (name == "section") return model::ViewRole::Section;
    if (name == "detail") return model::ViewRole::Detail;
    if (name == "auxiliary") return model::ViewRole::Auxiliary;
    return model::ViewRole::Projection;
}

const char* dimensionKindName(DrawingDimensionSpec::Kind kind) {
    switch (kind) {
        case DrawingDimensionSpec::Kind::Radius:
            return "radius";
        case DrawingDimensionSpec::Kind::Diameter:
            return "diameter";
        case DrawingDimensionSpec::Kind::Length:
            break;
    }
    return "length";
}

std::optional<DrawingDimensionSpec::Kind> dimensionKindNamed(const std::string& name) {
    if (name == "length") return DrawingDimensionSpec::Kind::Length;
    if (name == "radius") return DrawingDimensionSpec::Kind::Radius;
    if (name == "diameter") return DrawingDimensionSpec::Kind::Diameter;
    return std::nullopt;
}

model::StandardView viewNamed(const std::string& name) {
    for (const auto view : {model::StandardView::Front, model::StandardView::Top,
                            model::StandardView::Right, model::StandardView::Isometric}) {
        if (name == viewName(view)) return view;
    }
    return model::StandardView::Front;
}

model::PaperSize paperNamed(const std::string& name, model::PaperSize fallback) {
    for (const auto size :
         {model::PaperSize::A0, model::PaperSize::A1, model::PaperSize::A2, model::PaperSize::A3,
          model::PaperSize::A4, model::PaperSize::AnsiA, model::PaperSize::AnsiB,
          model::PaperSize::AnsiC, model::PaperSize::AnsiD}) {
        if (name == model::paperSizeName(size)) return size;
    }
    return fallback;
}

/// A scale a sheet can be drawn at: positive and finite.
bool usableScale(double s) {
    return std::isfinite(s) && s > 1e-6 && s < 1e6;
}

// --- The lines of sheets from before the exact views ---------------------------------------------
//
// A sheet of an exact part was drawn from a copy of it cut into facets, as finely as its scale
// asked for, and a dimension on a round face's outline was kept by the number of a line between two
// of them. Such a copy is made again only to see where that line lay.

/// The most a chord of such a copy sagged on paper, in millimetres.
constexpr double kChordOnPaper = 0.01;
/// The most facets one curved face of it was cut into.
constexpr std::size_t kMostFacetsPerFace = 4 * 400 * 400;
/// The step of the largest scale a sheet can be drawn at (usableScale).
constexpr int kLastStep = 80;

/// Name the edges of @p copy, the copy of the exact part @p exact cut at @p step: a chord of an
/// exact edge keeps the name model::facetExact gave it, its exact edge's, as the faceted part's do,
/// so that a curve's chords share its logical name; any other line between two faces is named after
/// them (model::nameEdgesLogically); and every other line inside a face is
/// `<face>/line:<n>/of:<m>/at:<step>`, in storage order, of the face's
/// @p m such lines: a name that a copy at another step and a face cut into another number of lines
/// (a cylinder of another radius) never have.
void nameForSheet(topo::Solid& copy, const topo::Solid& exact, int step) {
    std::unordered_set<std::string> exactNames;
    for (const topo::Edge& e : exact.edges()) {
        if (e.topoId.isValid()) exactNames.insert(e.topoId.tag());
    }
    std::vector<std::string> given;  // facetExact's names, edge by edge
    given.reserve(copy.edges().size());
    for (const topo::Edge& e : copy.edges()) {
        given.push_back(e.topoId.isValid() ? e.topoId.tag() : std::string());
    }
    model::nameEdgesLogically(copy);
    // Each line inside a face, on no exact edge: its face, and how many each face has.
    std::vector<std::string> lineOf(copy.edges().size());
    std::unordered_map<std::string, int> lines;
    std::size_t i = 0;
    for (topo::Edge& e : copy.edges()) {
        const std::string& was = given[i];
        std::string& face = lineOf[i++];
        const topo::HalfEdge* he = e.halfEdge;
        if (he == nullptr || he->twin == nullptr || he->face == nullptr ||
            he->twin->face == nullptr) {
            continue;
        }
        const bool onExact = !was.empty() && (exactNames.count(was) != 0 ||
                                              (was.find("/chord:") != std::string::npos &&
                                               exactNames.count(model::logicalEdge(was)) != 0));
        if (onExact) {
            e.topoId = topo::TopologyID::fromTag(was);
            continue;
        }
        const std::string logical = model::logicalFace(he->face->topoId.tag());
        if (logical != model::logicalFace(he->twin->face->topoId.tag())) continue;  // two faces'
        face = logical;
        ++lines[face];
    }
    std::unordered_map<std::string, int> next;  // by face: its next line's number
    i = 0;
    for (topo::Edge& e : copy.edges()) {
        const std::string& face = lineOf[i++];
        if (face.empty()) continue;
        e.topoId = topo::TopologyID::fromTag(face + "/line:" + std::to_string(next[face]++) +
                                             "/of:" + std::to_string(lines.at(face)) +
                                             "/at:" + std::to_string(step));
    }
}

/// The copy of @p exact that sheets were drawn from at tolerance step @p step, a quarter octave of
/// their largest scale: cut 32 to a turn, and so finely that no chord sags more than kChordOnPaper
/// / 2^(step / 4), but no finer than the part's resolution. Null where it cannot be cut.
std::unique_ptr<topo::Solid> formerCopy(const topo::Solid& exact, int step) {
    model::FacetResolution resolution;
    resolution.segmentsPerTurn = 32;
    resolution.chordTolerance =
        std::max(kChordOnPaper * std::exp2(-static_cast<double>(step) / 4.0),
                 topo::exactTolerance(exact).linear);
    resolution.mostFacetsPerFace = kMostFacetsPerFace;
    try {
        model::FacetedSolid cut = model::facetExact(exact, resolution);
        if (cut.solid) nameForSheet(*cut.solid, exact, step);
        return std::move(cut.solid);
    } catch (const std::exception&) {
        return nullptr;
    }
}

/// Where the number of a line inside a face starts in @p edge, `<face>/line:...` or
/// `<face>/seam:<n>`; npos where it is no such name.
std::size_t lineNumberIn(const std::string& edge) {
    for (const char* number : {"/line:", "/seam:"}) {
        const std::size_t at = edge.find(number);
        if (at != std::string::npos && at != 0) return at;
    }
    return std::string::npos;
}

/// Whether @p edge names a line inside a face by its number.
bool isNumbered(const std::string& edge) {
    return lineNumberIn(edge) != std::string::npos;
}

/// The tolerance step in `<face>/line:<n>/of:<m>/at:<step>`; none where it has none that a sheet
/// was cut at.
std::optional<int> stepIn(const std::string& edge) {
    const std::size_t at = edge.rfind("/at:");
    if (at == std::string::npos || edge.find("/line:") == std::string::npos) return std::nullopt;
    const char* from = edge.data() + at + 4;
    const char* end = edge.data() + edge.size();
    int step = 0;
    const auto [last, problem] = std::from_chars(from, end, step);
    if (problem != std::errc() || last != end) return std::nullopt;
    if (step < -kLastStep || step > kLastStep) return std::nullopt;
    return step;
}

/// Where the edge of @p solid named @p edge lies, a line inside a face.
std::optional<DrawingDocumentIO::FormerLine> lineIn(const topo::Solid& solid,
                                                    const std::string& edge) {
    const auto found =
        std::find_if(solid.edges().begin(), solid.edges().end(), [&](const topo::Edge& e) {
            return e.alive && e.topoId.tag() == edge && e.halfEdge != nullptr &&
                   e.halfEdge->twin != nullptr;
        });
    if (found == solid.edges().end()) return std::nullopt;
    // A facet or two off the outline is still it.
    constexpr double kReach = 0.02;
    const std::string face = edge.substr(0, lineNumberIn(edge));
    math::BoundingBox box;
    for (const topo::Face& f : solid.faces()) {
        if (!f.alive || model::logicalFace(f.topoId.tag()) != face) continue;
        for (const topo::Vertex* corner : topo::faceVertices(&f)) box.expand(corner->point);
    }
    DrawingDocumentIO::FormerLine line;
    line.from = found->halfEdge->origin->point;
    line.to = found->halfEdge->twin->origin->point;
    line.middle = found->exactCurve != nullptr
                      ? found->exactCurve->evaluate(0.5 * (found->curveStart + found->curveEnd))
                      : (line.from + line.to) * 0.5;
    line.length = (line.to - line.from).length();
    line.reach = box.isValid() ? kReach * box.diagonal() : 0.0;
    return line;
}

}  // namespace

namespace {

json dimensionsJson(const std::vector<DrawingDimensionSpec>& dimensions) {
    json out = json::array();
    for (const DrawingDimensionSpec& d : dimensions) {
        out.push_back({{"edge", d.edge}, {"kind", dimensionKindName(d.kind)}});
    }
    return out;
}

/// Writes @p notes into a view's entry @p view, what there is none of left out but for the
/// dimensions, which every entry has.
void writeNotes(const DrawingViewNotes& notes, json& view) {
    view["dimensions"] = dimensionsJson(notes.dimensions);
    if (!notes.holeCallouts.empty()) view["holeCallouts"] = notes.holeCallouts;
    if (!notes.tolerances.empty()) {
        json frames = json::array();
        for (const DrawingToleranceSpec& t : notes.tolerances) {
            frames.push_back({{"edge", t.edge},
                              {"characteristic", model::Gdt::key(t.frame.characteristic)},
                              {"tolerance", t.frame.tolerance},
                              {"diameter", t.frame.diameterZone},
                              {"condition", model::Gdt::conditionKey(t.frame.modifier)},
                              {"datums", t.frame.datumRefs}});
        }
        view["tolerances"] = std::move(frames);
    }
    if (!notes.datums.empty()) {
        json datums = json::array();
        for (const DrawingDatumSpec& d : notes.datums) {
            datums.push_back({{"edge", d.edge}, {"label", d.label}});
        }
        view["datums"] = std::move(datums);
    }
}

/// Reads what @p v, a view's entry, says of the part's edges into @p notes, each datum letter one
/// not in @p datumLabels yet. What it cannot read is said in @p leftOut, as @p entry's; false, with
/// why in @p why, where it has more than a view keeps, said of @p at.
bool readNotes(const json& v, const std::string& entry, const std::string& at,
               DrawingViewNotes& notes, std::set<std::string>& datumLabels,
               std::vector<std::string>& leftOut, std::string& why) {
    constexpr std::size_t kMaxPerView = DrawingDocumentIO::kMaxPerView;
    const auto fail = [&why](std::string said) {
        why = std::move(said);
        return false;
    };
    // Each is measured again from the part when the sheet is
    // drawn: as many as a view has room for, no more.
    const auto dims = v.find("dimensions");
    if (dims != v.end() && dims->is_array()) {
        if (dims->size() > kMaxPerView) {
            return fail(at + " has " + std::to_string(dims->size()) + " dimensions; at most " +
                        std::to_string(kMaxPerView) + " are read");
        }
        std::size_t dimensionIndex = 0;
        for (const auto& d : *dims) {
            const std::string dimension =
                entry + ", dimension " + std::to_string(++dimensionIndex) + ": ";
            if (!d.is_object()) {
                leftOut.push_back(dimension + "it is not a dimension");
                continue;
            }
            const auto kind = dimensionKindNamed(text(d, "kind"));
            const std::string edge = text(d, "edge");
            if (!kind) {
                leftOut.push_back(dimension + "not a kind of dimension this version reads");
            } else if (edge.empty()) {
                leftOut.push_back(dimension + "it names no edge");
            } else {
                notes.dimensions.push_back({edge, *kind});
            }
        }
    }
    // Version 4: the holes called out, each by an edge of it.
    const auto callouts = v.find("holeCallouts");
    if (callouts != v.end() && callouts->is_array()) {
        if (callouts->size() > kMaxPerView) {
            return fail(at + " has " + std::to_string(callouts->size()) +
                        " hole callouts; at most " + std::to_string(kMaxPerView) + " are read");
        }
        std::size_t calloutIndex = 0;
        for (const auto& c : *callouts) {
            ++calloutIndex;
            if (!c.is_string() || c.get<std::string>().empty()) {
                leftOut.push_back(entry + ", hole callout " + std::to_string(calloutIndex) +
                                  ": it names no edge");
                continue;
            }
            notes.holeCallouts.push_back(c.get<std::string>());
        }
    }
    // Version 5: geometric tolerances and datum feature
    // symbols. One the standard does not allow is left out.
    const auto frames = v.find("tolerances");
    if (frames != v.end() && frames->is_array()) {
        if (frames->size() > kMaxPerView) {
            return fail(at + " has " + std::to_string(frames->size()) + " tolerances; at most " +
                        std::to_string(kMaxPerView) + " are read");
        }
        std::size_t frameIndex = 0;
        for (const auto& f : *frames) {
            const std::string what = entry + ", tolerance " + std::to_string(++frameIndex) + ": ";
            if (!f.is_object()) {
                leftOut.push_back(what + "it is not a tolerance");
                continue;
            }
            DrawingToleranceSpec tolerance;
            tolerance.edge = text(f, "edge");
            const auto characteristic = model::Gdt::characteristicNamed(text(f, "characteristic"));
            const auto condition = model::Gdt::conditionNamed(text(f, "condition", "none"));
            const auto datums = f.find("datums");
            const bool letters =
                datums == f.end() || (datums->is_array() && datums->size() <= 3 &&
                                      std::all_of(datums->begin(), datums->end(),
                                                  [](const json& d) { return d.is_string(); }));
            if (tolerance.edge.empty()) {
                leftOut.push_back(what + "it names no edge");
                continue;
            }
            if (!characteristic) {
                leftOut.push_back(what + "not a characteristic this version reads");
                continue;
            }
            if (!condition) {
                leftOut.push_back(what + "not a material condition this version reads");
                continue;
            }
            if (!letters) {
                leftOut.push_back(what + "its datums are not datum letters");
                continue;
            }
            tolerance.frame.characteristic = *characteristic;
            tolerance.frame.tolerance = number(f, "tolerance", 0.0);
            tolerance.frame.modifier = *condition;
            tolerance.frame.diameterZone = flag(f, "diameter", false);
            if (datums != f.end()) {
                for (const auto& d : *datums) {
                    tolerance.frame.datumRefs.push_back(d.get<std::string>());
                }
            }
            const std::string wrong = model::Gdt::check(tolerance.frame);
            if (!wrong.empty()) {
                leftOut.push_back(what + wrong);
                continue;
            }
            notes.tolerances.push_back(std::move(tolerance));
        }
    }
    const auto datums = v.find("datums");
    if (datums != v.end() && datums->is_array()) {
        if (datums->size() > kMaxPerView) {
            return fail(at + " has " + std::to_string(datums->size()) + " datums; at most " +
                        std::to_string(kMaxPerView) + " are read");
        }
        std::size_t datumIndex = 0;
        for (const auto& d : *datums) {
            const std::string what = entry + ", datum " + std::to_string(++datumIndex) + ": ";
            DrawingDatumSpec datum;
            if (d.is_object()) {
                datum.edge = text(d, "edge");
                datum.label = text(d, "label");
            }
            if (!d.is_object() || datum.edge.empty()) {
                leftOut.push_back(what + "it names no edge");
            } else if (!model::Gdt::usableDatumLabel(datum.label)) {
                leftOut.push_back(what + "its letter is not one or two capitals (not I, O, Q)");
            } else if (!datumLabels.insert(datum.label).second) {
                leftOut.push_back(what + "datum " + datum.label + " is on the sheet already");
            } else {
                notes.datums.push_back(std::move(datum));
            }
        }
    }
    return true;
}

}  // namespace

bool DrawingDocumentIO::save(const std::string& path, const DrawingDocumentSpec& spec) {
    return writeFileAtomically(pathFromUtf8(path), serialise(path, spec));
}

std::string DrawingDocumentIO::serialise(const std::string& path, const DrawingDocumentSpec& spec) {
    json root;
    root["format"] = "hzdwg";
    // Whether any view has some of what @p has looks for, by its names now or from before.
    const auto anyHas = [&spec](const auto& has) {
        return std::any_of(spec.views.begin(), spec.views.end(), [&has](const DrawingViewSpec& v) {
            return has(v) || std::any_of(v.former.begin(), v.former.end(),
                                         [&has](const auto& notes) { return has(notes.second); });
        });
    };
    const bool gdt = anyHas([](const DrawingViewNotes& notes) {
        return !notes.tolerances.empty() || !notes.datums.empty();
    });
    const bool callouts =
        anyHas([](const DrawingViewNotes& notes) { return !notes.holeCallouts.empty(); });
    const bool auxiliary = std::any_of(spec.views.begin(), spec.views.end(), [](const auto& v) {
        return v.role == model::ViewRole::Auxiliary;
    });
    root["version"] = auxiliary  ? kVersion
                      : gdt      ? kVersionWithGdt
                      : callouts ? kVersionWithCallouts
                                 : kVersionWithoutCallouts;

    // The part beside or below the drawing is written relative to it, so a
    // folder of both can move.
    std::string part = spec.partPath;
    std::error_code ec;
    const fs::path folder = fs::absolute(pathFromUtf8(path), ec).parent_path();
    if (!ec && !part.empty()) {
        const fs::path absolutePart = fs::absolute(pathFromUtf8(part), ec);
        if (!ec) {
            // Compared as a generic (narrow, '/') string: native() is a wide
            // string on Windows, and a narrow ".." does not compare with it.
            const std::string relative = absolutePart.lexically_relative(folder).generic_string();
            if (!relative.empty() && relative.rfind("..", 0) != 0) part = relative;
        }
    }
    root["part"] = part;
    root["partFormat"] = kPartFormat;
    root["gap"] = spec.gap;
    root["scale"] = spec.scale;
    root["units"] = {{"length", std::string(math::symbolOf(spec.lengthUnit))}};

    json sheet;
    sheet["paper"] = model::paperSizeName(spec.sheet.size);
    sheet["orientation"] =
        spec.sheet.orientation == model::Orientation::Landscape ? "landscape" : "portrait";
    sheet["margin"] = spec.sheet.margin;
    root["sheet"] = sheet;

    const model::TitleBlock& tb = spec.titleBlock;
    root["titleBlock"] = {{"title", tb.title},
                          {"partNumber", tb.partNumber},
                          {"revision", tb.revision},
                          {"drawnBy", tb.drawnBy},
                          {"date", tb.date},
                          {"scale", tb.scale},
                          {"sheetNumber", tb.sheetNumber},
                          {"material", tb.material},
                          {"company", tb.company},
                          {"width", tb.width},
                          {"height", tb.height}};

    json views = json::array();
    for (const DrawingViewSpec& v : spec.views) {
        views.push_back({{"kind", viewName(v.kind)},
                         {"direction", vec3(v.projection.dir)},
                         {"up", vec3(v.projection.up)},
                         {"origin", vec3(v.projection.origin)},
                         {"scale", v.scale},
                         {"placement", json::array({v.placement.x, v.placement.y})},
                         {"hidden", v.showHidden},
                         {"tangent", v.showTangentEdges},
                         {"role", roleName(v.role)},
                         {"label", v.label},
                         {"source", v.source},
                         {"detailCenter", json::array({v.detailCenter.x, v.detailCenter.y})},
                         {"detailRadius", v.detailRadius},
                         {"centreLines", v.showCentreLines}});
        writeNotes(v, views.back());
        for (const auto& [age, key] : kFormerNotes) {
            const auto former = v.former.find(age);
            if (former == v.former.end() || former->second.empty()) continue;
            writeNotes(former->second, views.back()[key]);
        }
    }
    root["views"] = views;
    if (spec.annotations) {
        // Written as the native format writes a document, so they read back
        // with everything a drawing can hold.
        root["annotations"] = json::parse(NativeFormat::documentToJson(*spec.annotations, false));
        json frames = json::array();
        for (const DrawingViewFrame& f : spec.frames) {
            frames.push_back({{"role", roleName(f.role)},
                              {"kind", viewName(f.kind)},
                              {"label", f.label},
                              {"low", json::array({f.low.x, f.low.y})},
                              {"high", json::array({f.high.x, f.high.y})}});
        }
        root["frames"] = frames;
    }

    return root.dump(2, ' ', false, json::error_handler_t::replace);
}

bool DrawingDocumentIO::readSpec(const std::string& path, DrawingDocumentSpec& outSpec,
                                 std::string* error) {
    const auto fail = [error](const std::string& why) {
        if (error != nullptr) *error = why;
        return false;
    };
    std::ifstream in(pathFromUtf8(path));
    if (!in) return fail("the file could not be opened");

    json root;
    try {
        in >> root;
    } catch (const json::exception&) {
        return fail("the file is not a drawing: it is not JSON");
    }
    if (!root.is_object()) return fail("the file is not a drawing");

    DrawingDocumentSpec spec;
    spec.partPath = text(root, "part");
    spec.gap = number(root, "gap", 10.0);
    if (!std::isfinite(spec.gap) || spec.gap < 0.0) spec.gap = 10.0;
    if (spec.partPath.empty()) return fail("the drawing names no part");
    // A relative part is the drawing folder's, not the working folder's.
    fs::path part = pathFromUtf8(spec.partPath);
    if (part.is_relative()) {
        std::error_code ec;
        part = (fs::absolute(pathFromUtf8(path), ec).parent_path() / part).lexically_normal();
        spec.partPath = part.string();
    }

    // Its unit (Phase 154): any version may name one; millimetres if not.
    if (const auto units = root.find("units"); units != root.end() && units->is_object()) {
        spec.lengthUnit =
            math::lengthUnitFrom(text(*units, "length")).value_or(math::LengthUnit::Millimetre);
    }

    // Compared as a number: a version of 1e300 cast to int was undefined.
    const double versionNumber = number(root, "version", 1.0);
    // A newer version's file is refused, as a newer part is (NativeFormat):
    // read as this version reads it, what the newer one wrote would be lost
    // without a word, and the next save would destroy it.
    if (versionNumber > kVersion) {
        std::ostringstream newer;
        newer.imbue(std::locale::classic());
        newer << versionNumber;
        return fail("it was written by a newer version of Horizon CAD (drawing format " +
                    newer.str() + "; this version reads up to " + std::to_string(kVersion) + ")");
    }
    const int version = !std::isfinite(versionNumber) || versionNumber < 2.0 ? 1
                        : versionNumber < 3.0                                ? 2
                                                                             : 3;
    if (version >= 2) {
        const double scale = number(root, "scale", 0.0);
        spec.scale = usableScale(scale) ? scale : 0.0;
        const auto sheet = root.find("sheet");
        if (sheet != root.end() && sheet->is_object()) {
            spec.sheet.size = paperNamed(text(*sheet, "paper"), spec.sheet.size);
            spec.sheet.orientation = text(*sheet, "orientation") == "portrait"
                                         ? model::Orientation::Portrait
                                         : model::Orientation::Landscape;
            const double margin = number(*sheet, "margin", spec.sheet.margin);
            if (std::isfinite(margin) && margin >= 0.0) spec.sheet.margin = margin;
        }
        const auto tb = root.find("titleBlock");
        if (tb != root.end() && tb->is_object()) {
            model::TitleBlock& t = spec.titleBlock;
            t.title = text(*tb, "title", t.title);
            t.partNumber = text(*tb, "partNumber", t.partNumber);
            t.revision = text(*tb, "revision", t.revision);
            t.drawnBy = text(*tb, "drawnBy", t.drawnBy);
            t.date = text(*tb, "date", t.date);
            t.scale = text(*tb, "scale", t.scale);
            t.sheetNumber = text(*tb, "sheetNumber", t.sheetNumber);
            t.material = text(*tb, "material", t.material);
            t.company = text(*tb, "company", t.company);
            const double w = number(*tb, "width", t.width);
            const double h = number(*tb, "height", t.height);
            if (std::isfinite(w) && w > 0.0) t.width = w;
            if (std::isfinite(h) && h > 0.0) t.height = h;
        }
        const double partFormat = number(root, "partFormat", 0.0);
        const doc::NameAge given = partFormat >= kPartFormat
                                       ? doc::NameAge::Now
                                       : nameAgeOf(static_cast<int>(std::max(partFormat, 0.0)));
        const auto views = root.find("views");
        // Each view is a projection of the whole part: a file asking for
        // thousands made its reading as long as it liked (kMaxViews).
        if (views != root.end() && views->is_array() && views->size() > kMaxViews) {
            return fail("the drawing has " + std::to_string(views->size()) + " views; at most " +
                        std::to_string(kMaxViews) + " are read");
        }
        if (views != root.end() && views->is_array()) {
            std::set<std::string> datumLabels;  // one datum a letter, on the whole sheet
            std::size_t viewIndex = 0;
            for (const auto& v : *views) {
                const std::string entry = "view " + std::to_string(++viewIndex);
                if (!v.is_object()) {
                    spec.leftOut.push_back(entry + ": it is not a view");
                    continue;
                }
                DrawingViewSpec view;
                view.kind = viewNamed(text(v, "kind"));
                const model::ViewProjection standard =
                    model::DrawingProjection::standardView(view.kind);
                view.projection.dir = vec3(v, "direction", standard.dir);
                view.projection.up = vec3(v, "up", standard.up);
                view.projection.origin = vec3(v, "origin", standard.origin);
                // A direction must have a length to normalize: none, or one so
                // large it overflows, projects every point to NaN.
                const auto usable = [](const math::Vec3& d) {
                    const double length = d.length();
                    return std::isfinite(length) && length > 1e-12;
                };
                if (!usable(view.projection.dir)) view.projection.dir = standard.dir;
                if (!usable(view.projection.up)) view.projection.up = standard.up;
                view.scale = number(v, "scale", 1.0);
                if (!usableScale(view.scale)) view.scale = 1.0;
                const auto at = v.find("placement");
                if (at != v.end() && at->is_array() && at->size() == 2 && (*at)[0].is_number() &&
                    (*at)[1].is_number() && std::isfinite((*at)[0].get<double>()) &&
                    std::isfinite((*at)[1].get<double>())) {
                    view.placement = {(*at)[0].get<double>(), (*at)[1].get<double>()};
                }
                view.showHidden = flag(v, "hidden", true);
                view.showTangentEdges = flag(v, "tangent", true);
                if (version >= 3) {
                    // A section or detail names a projection view before it:
                    // its mark is drawn there, and a detail is cut from it.
                    const std::string at = "view " + std::to_string(spec.views.size() + 1);
                    view.role = roleNamed(text(v, "role"));
                    view.label = usableLabel(text(v, "label"));
                    const double source = number(v, "source", -1.0);
                    if (source >= 0.0 && source < static_cast<double>(spec.views.size())) {
                        view.source = static_cast<int>(source);
                    }
                    const bool fromProjection =
                        view.source >= 0 &&
                        spec.views[static_cast<std::size_t>(view.source)].role ==
                            model::ViewRole::Projection;
                    if (view.role != model::ViewRole::Projection && view.source >= 0 &&
                        !fromProjection) {
                        return fail(at + " is taken from a view that is not a projection");
                    }
                    // A section with no view to mark its cut on is a caption
                    // that says nothing of where it cuts.
                    if (view.role == model::ViewRole::Section && !fromProjection) {
                        return fail(at + " is a section of no view before it");
                    }
                    // An auxiliary view's arrow, on its source, says where it looks from.
                    if (view.role == model::ViewRole::Auxiliary && !fromProjection) {
                        return fail(at + " is an auxiliary view of no view before it");
                    }
                    if (view.role == model::ViewRole::Detail) {
                        const auto centre = v.find("detailCenter");
                        view.detailRadius = number(v, "detailRadius", 0.0);
                        if (!fromProjection) {
                            return fail(at + " is a detail of no view before it");
                        }
                        if (centre == v.end() || !centre->is_array() || centre->size() != 2 ||
                            !(*centre)[0].is_number() || !(*centre)[1].is_number() ||
                            !std::isfinite((*centre)[0].get<double>()) ||
                            !std::isfinite((*centre)[1].get<double>()) ||
                            !std::isfinite(view.detailRadius) || view.detailRadius <= 0.0) {
                            return fail(at + " is a detail with no circle");
                        }
                        view.detailCenter = {(*centre)[0].get<double>(),
                                             (*centre)[1].get<double>()};
                    }
                    view.showCentreLines = flag(v, "centreLines", true);
                    // Sheets of an older part format name edges as they were then.
                    std::string why;
                    DrawingViewNotes notes;
                    if (!readNotes(v, entry, at, notes, datumLabels, spec.leftOut, why)) {
                        return fail(why);
                    }
                    if (given == doc::NameAge::Now) {
                        static_cast<DrawingViewNotes&>(view) = std::move(notes);
                    } else if (!notes.empty()) {
                        view.former[given] = std::move(notes);
                    }
                    for (const auto& [age, key] : kFormerNotes) {
                        const auto former = v.find(key);
                        // Of before the sheet that keeps it.
                        if (!doc::isOlder(age, given) || former == v.end() ||
                            !former->is_object()) {
                            continue;
                        }
                        std::set<std::string> theirs;  // a letter of theirs may be another's now
                        DrawingViewNotes older;
                        if (!readNotes(*former, entry + ", from before", at, older, theirs,
                                       spec.leftOut, why)) {
                            return fail(why);
                        }
                        if (!older.empty()) view.former[age] = std::move(older);
                    }
                }
                spec.views.push_back(view);
            }
        }
    }
    if (version >= 3) {
        const auto annotations = root.find("annotations");
        if (annotations != root.end() && !annotations->is_null()) {
            if (!annotations->is_object()) return fail("its annotations are not a drawing");
            auto notes = std::make_shared<doc::Document>();
            std::string why;
            if (!NativeFormat::documentFromJson(annotations->dump(), *notes, &why)) {
                return fail("its annotations could not be read: " + why);
            }
            for (const std::string& item : notes->leftOut()) {
                spec.leftOut.push_back("annotations, " + item);
            }
            notes->setLeftOut({});
            spec.annotations = std::move(notes);
        }
        // Where the views were then; one that cannot be read is left out,
        // and what was drawn in it stays where it was.
        constexpr std::size_t kMaxFrames = 256;  // as many as views are read
        const auto frames = root.find("frames");
        if (frames != root.end() && frames->is_array() && frames->size() <= kMaxFrames) {
            const auto point = [](const json& f, const char* key, math::Vec2& out) {
                const auto it = f.find(key);
                if (it == f.end() || !it->is_array() || it->size() != 2 || !(*it)[0].is_number() ||
                    !(*it)[1].is_number()) {
                    return false;
                }
                out = {(*it)[0].get<double>(), (*it)[1].get<double>()};
                return std::isfinite(out.x) && std::isfinite(out.y);
            };
            for (const auto& f : *frames) {
                if (!f.is_object()) continue;
                DrawingViewFrame frame;
                frame.role = roleNamed(text(f, "role"));
                frame.kind = viewNamed(text(f, "kind"));
                frame.label = usableLabel(text(f, "label"));
                if (!point(f, "low", frame.low) || !point(f, "high", frame.high)) continue;
                if (!(frame.high.x > frame.low.x) || !(frame.high.y > frame.low.y)) continue;
                spec.frames.push_back(std::move(frame));
            }
        }
    }
    spec.version = version;
    outSpec = spec;
    return true;
}

bool DrawingDocumentIO::load(const std::string& path, DrawingDocumentSpec& outSpec,
                             model::Drawing& outDrawing, std::string* error) {
    const auto fail = [error](const std::string& why) {
        if (error != nullptr) *error = why;
        return false;
    };
    DrawingDocumentSpec spec;
    if (!readSpec(path, spec, error)) return false;
    outSpec = spec;

    // Open and rebuild the referenced part, then project the drawing from it,
    // so the views show the model as it is now.
    doc::Document partDoc;
    std::string partError;
    if (!NativeFormat::load(spec.partPath, partDoc, &partError)) {
        return fail("its part \"" + spec.partPath + "\" could not be read: " + partError);
    }
    if (!partDoc.rebuildModel() || partDoc.solid() == nullptr) {
        // Why, where the build says (the final review's A M4): a part migrated to format 33 can
        // fail on any refusal of the regression list.
        const std::string& why = partDoc.lastBuildMessage();
        return fail("its part \"" + spec.partPath + "\" did not rebuild" +
                    (why.empty() ? std::string() : ": " + why));
    }
    readFormerNames(spec, [&partDoc](const doc::StoredReference& edge) {
        return doc::readFormerName(partDoc, edge);
    });
    const std::vector<HoleNote> holes = holesOf(partDoc);
    const model::DrawnBodies bodies(*partDoc.solid());
    readFormerLines(spec, bodies, formerLinesOf(*partDoc.solid(), formerCutOf(partDoc)));
    outSpec = spec;
    // A version 1 file: the four standard views, spaced by its gap, at 1:1.
    std::vector<std::string> lost;
    std::vector<std::string> reasons;
    outDrawing = spec.version >= 2 ? build(bodies, spec, &lost, &holes, &reasons)
                                   : model::DrawingGenerator::standardViews(bodies, spec.gap);
    if (spec.version < 2) addProblems(outDrawing, lost, &reasons);
    // What it finds no edge for is said, not drawn (stage 3), with why; the spec keeps it.
    outSpec.notDrawn = notDrawnOf(lost, reasons);
    return true;
}

std::vector<const topo::Edge*> DrawingDocumentIO::edgesOf(const topo::Solid& solid,
                                                          const std::string& name) {
    std::vector<const topo::Edge*> found = model::findEdges(solid, name);
    const std::string whole = model::wholeEdgeName(name);
    std::erase_if(found, [&](const topo::Edge* edge) {
        return model::wholeEdgeName(edge->topoId.tag()) != whole &&
               !model::isFlushEdge(*edge, name) && !model::isFlushEdge(*edge, whole);
    });
    return found;
}

bool DrawingDocumentIO::sameEdge(const model::DrawnBodies& bodies, const std::string& kept,
                                 const std::string& edge) {
    const std::string named = model::logicalEdge(edge);
    if (model::logicalEdge(kept) == named) return true;
    return std::any_of(
        bodies.solids().begin(), bodies.solids().end(), [&](const topo::Solid* solid) {
            const std::vector<const topo::Edge*> edges = edgesOf(*solid, kept);
            return std::any_of(edges.begin(), edges.end(), [&named](const topo::Edge* e) {
                return model::logicalEdge(e->topoId.tag()) == named;
            });
        });
}

model::FacetPlan DrawingDocumentIO::formerCutOf(const doc::Document& part) {
    model::FacetPlan plan;
    const doc::FeatureTree& tree = part.featureTree();
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        const doc::Feature* feature = tree.feature(i);
        model::FacetResolution cut;
        if (const auto* primitive = dynamic_cast<const doc::PrimitiveFeature*>(feature)) {
            const int n = primitive->segments();
            cut.segmentsPerTurn = n;
            if (primitive->kind() == doc::PrimitiveFeature::Kind::Sphere) {
                cut.minorSegments = std::max(2, n / 2);
            } else if (primitive->kind() == doc::PrimitiveFeature::Kind::Torus) {
                cut.minorSegments = std::max(3, n / 2);
            }
        } else if (const auto* extrude = dynamic_cast<const doc::ExtrudeFeature*>(feature)) {
            cut.segmentsPerTurn = extrude->segments();
            cut.chordTolerance = extrude->chordTolerance();
        } else if (const auto* revolve = dynamic_cast<const doc::RevolveFeature*>(feature)) {
            cut.segmentsPerTurn = cut.aroundAxis = revolve->segments();
            cut.chordTolerance = revolve->chordTolerance();
            if (const auto& sketch = revolve->sketch()) {
                const math::Mat4 placement = sketch->placement();
                cut.axisPoint = placement.transformPoint(revolve->axisPoint());
                cut.axisDirection = placement.transformDirection(revolve->axisDir());
            }
        } else if (const auto* sweep = dynamic_cast<const doc::SweepFeature*>(feature)) {
            cut.segmentsPerTurn = sweep->segments();
            cut.chordTolerance = sweep->chordTolerance();
        } else if (const auto* hole = dynamic_cast<const doc::HoleFeature*>(feature)) {
            cut.segmentsPerTurn = hole->segments();
        } else {
            continue;
        }
        cut.mostFacetsPerFace = kMostFacetsPerFace;
        plan.byFeature.emplace(feature->featureID(), cut);
    }
    return plan;
}

DrawingDocumentIO::FormerLineReader DrawingDocumentIO::formerLinesOf(const topo::Solid& part,
                                                                     model::FacetPlan cut) {
    // The copies made, by their step: a few, however many a file asks for.
    constexpr std::size_t kMostCopies = 4;
    struct Copies {
        std::map<int, std::unique_ptr<topo::Solid>> atStep;
        std::unique_ptr<topo::Solid> asCut;
        bool isCut = false;
    };
    auto copies = std::make_shared<Copies>();
    return [&part, cut = std::move(cut),
            copies](const std::string& edge) -> std::optional<FormerLine> {
        if (!isNumbered(edge)) return std::nullopt;
        if (const std::optional<int> step = stepIn(edge)) {
            auto copy = copies->atStep.find(*step);
            if (copy == copies->atStep.end()) {
                if (copies->atStep.size() >= kMostCopies) return std::nullopt;
                copy = copies->atStep.emplace(*step, formerCopy(part, *step)).first;
            }
            return copy->second ? lineIn(*copy->second, edge) : std::nullopt;
        }
        if (const auto line = lineIn(part, edge)) return line;
        if (!copies->isCut) {
            copies->isCut = true;
            try {
                model::FacetedSolid facets = model::facetExact(part, cut);
                if (facets.solid && !facets.copied) model::nameBridgeEdges(*facets.solid, part);
                copies->asCut = std::move(facets.solid);
            } catch (const std::exception&) {
                copies->asCut = nullptr;
            }
        }
        return copies->asCut ? lineIn(*copies->asCut, edge) : std::nullopt;
    };
}

namespace {

/// @p v's lines, as build() draws them: of a detail, those of the whole view.
model::DrawingView viewOf(const model::DrawnBodies& bodies, const DrawingViewSpec& v) {
    if (v.role != model::ViewRole::Section) {
        return model::DrawingGenerator::makeView(bodies, v.projection);
    }
    // Hatched 3 mm apart on the paper, whatever the scale.
    return model::DrawingGenerator::sectionView(
        bodies, v.projection.origin, v.projection.dir.normalized() * -1.0,
        kHatchSpacing / (usableScale(v.scale) ? v.scale : 1.0));
}

/// The outline of the face @p face, among @p view's lines, that lies where @p line did: the nearest
/// all along it. With @p isLength, only a straight one that is as long. Empty where none is that
/// near.
std::string outlineAt(const model::DrawingView& view, const std::string& face,
                      const DrawingDocumentIO::FormerLine& line, bool isLength) {
    const std::string prefix = face + "/outline:";
    std::map<std::string, std::vector<const model::ProjectedEdge*>> outlines;
    for (const model::ProjectedEdge& e : view.edges) {
        const std::string& tag = e.sourceEdge.tag();
        if (tag.compare(0, prefix.size(), prefix) == 0) outlines[tag].push_back(&e);
    }
    const auto inView = [&view](const math::Vec3& p) {
        return model::DrawingProjection::toView(view.projection, p);
    };
    const std::array<math::Vec2, 3> places{inView(line.from), inView(line.middle), inView(line.to)};
    std::string best;
    double nearest = line.reach;
    for (const auto& [name, lines] : outlines) {
        if (isLength && std::any_of(lines.begin(), lines.end(), [&line](const auto* e) {
                return !(e->span > 0.0) || std::abs(e->span - line.length) > line.reach;
            })) {
            continue;
        }
        double away = 0.0;
        for (const math::Vec2& p : places) {
            double least = std::numeric_limits<double>::max();
            for (const model::ProjectedEdge* e : lines) least = std::min(least, e->distanceTo(p));
            away = std::max(away, least);
        }
        if (away <= nearest && (best.empty() || away < nearest)) {
            nearest = away;
            best = name;
        }
    }
    return best;
}

/// Whether @p view has a line by the name @p edge, or a piece's.
bool shows(const model::DrawingView& view, const std::string& edge) {
    const std::string named = sheet::edgeKey(edge);
    return std::any_of(view.edges.begin(), view.edges.end(), [&](const model::ProjectedEdge& e) {
        return sheet::edgeKey(e.sourceEdge.tag()) == named;
    });
}

}  // namespace

void DrawingDocumentIO::readFormerLines(DrawingDocumentSpec& spec, const model::DrawnBodies& bodies,
                                        const FormerLineReader& where) {
    for (DrawingViewSpec& v : spec.views) {
        std::vector<std::pair<std::string*, bool>> named;  // and whether it is for a length
        named.reserve(v.dimensions.size() + v.holeCallouts.size() + v.tolerances.size() +
                      v.datums.size());
        for (DrawingDimensionSpec& d : v.dimensions) {
            named.emplace_back(&d.edge, d.kind == DrawingDimensionSpec::Kind::Length);
        }
        for (std::string& callout : v.holeCallouts) named.emplace_back(&callout, false);
        for (DrawingToleranceSpec& t : v.tolerances) named.emplace_back(&t.edge, false);
        for (DrawingDatumSpec& d : v.datums) named.emplace_back(&d.edge, false);
        std::erase_if(named, [](const auto& note) { return !isNumbered(*note.first); });
        if (named.empty()) continue;
        const model::DrawingView view = viewOf(bodies, v);
        for (const auto& [edge, isLength] : named) {
            if (shows(view, *edge)) continue;
            const std::optional<FormerLine> line = where(*edge);
            if (!line) continue;
            std::string now =
                outlineAt(view, edge->substr(0, lineNumberIn(*edge)), *line, isLength);
            if (!now.empty()) *edge = std::move(now);
        }
    }
}

void DrawingDocumentIO::readFormerNames(DrawingDocumentSpec& spec, const FormerNameReader& read) {
    spec.formerLost.clear();
    std::set<std::string> letters;  // the sheet's datums, each on one feature
    for (const DrawingViewSpec& v : spec.views) {
        for (const DrawingDatumSpec& d : v.datums) letters.insert(d.label);
    }
    // What @p v has of @p former, of names given at @p age, by the names they have now.
    const auto readOf = [&](DrawingViewSpec& v, DrawingViewNotes& former, doc::NameAge age,
                            const std::string& view) {
        // The name of @p edge now, for one of @p held; empty, and why said, where it has none.
        const auto nowOf = [&](const std::string& edge, const std::string& what, bool room) {
            doc::StoredReference kept{doc::StoredReference::Kind::Edge, edge, {}};
            kept.given = age;
            kept.orLine = true;
            const std::optional<doc::FormerNames::Read> now = read(kept);
            std::string why;
            if (!now) {
                why = "the part does not say what it is now";
            } else if (now->lost != nullptr) {
                why = now->lost;
            } else if (!room) {
                why = "the view has as many as it keeps";
            } else {
                return now->name;
            }
            spec.formerLost.emplace_back(
                view + what,
                "on " + edge + ", which is not carried over (" + why + "): place it again");
            return std::string();
        };
        // Each of @p from whose name can be told now, moved to @p to; the others stay.
        const auto move = [&](auto& from, auto& to, const auto& edgeOf, const auto& whatOf) {
            std::erase_if(from, [&](auto& note) {
                std::string now = nowOf(edgeOf(note), whatOf(note), to.size() < kMaxPerView);
                if (now.empty()) return false;
                to.push_back(note);
                edgeOf(to.back()) = std::move(now);
                return true;
            });
        };
        const auto edge = [](auto& note) -> std::string& { return note.edge; };
        move(former.dimensions, v.dimensions, edge, [](const DrawingDimensionSpec& d) {
            return std::string("a ") + dimensionKindName(d.kind);
        });
        move(
            former.holeCallouts, v.holeCallouts,
            [](std::string& callout) -> std::string& { return callout; },
            [](const std::string&) { return std::string("a hole callout"); });
        move(former.tolerances, v.tolerances, edge,
             [](const DrawingToleranceSpec&) { return std::string("a tolerance frame"); });
        std::erase_if(former.datums, [&](DrawingDatumSpec& d) {
            const std::string what = "datum " + d.label;
            if (letters.count(d.label) != 0) {
                spec.formerLost.emplace_back(view + what,
                                             "on " + d.edge + ": the sheet has another now");
                return false;
            }
            std::string now = nowOf(d.edge, what, v.datums.size() < kMaxPerView);
            if (now.empty()) return false;
            letters.insert(d.label);
            v.datums.push_back({std::move(now), d.label});
            return true;
        });
    };
    std::size_t index = 0;
    for (DrawingViewSpec& v : spec.views) {
        const std::string view = "view " + std::to_string(++index) + ": ";
        for (auto& [age, former] : v.former) readOf(v, former, age, view);
        std::erase_if(v.former, [](const auto& notes) { return notes.second.empty(); });
    }
}

namespace {

/// How many holes @p hole made in @p solid: one, and each copy of it a
/// pattern or a mirror made, each a wall of its own.
int instancesOf(const model::DrawnBodies& bodies, const HoleNote& hole) {
    const std::string wall = hole.feature + "/wall";
    std::set<std::string> walls;
    for (const topo::Solid* solid : bodies.solids()) {
        for (const topo::Face& face : solid->faces()) {
            const std::string name = model::logicalFace(face.topoId.tag());
            if (name.compare(0, wall.size(), wall) != 0) continue;
            if (name.size() > wall.size() && name[wall.size()] != '/') continue;
            // A wall cut into pieces is one wall.
            walls.insert(model::withoutPiece(name));
        }
    }
    return std::max(1, static_cast<int>(walls.size()));
}

}  // namespace

std::vector<HoleNote> DrawingDocumentIO::holesOf(const doc::Document& part) {
    std::vector<HoleNote> holes;
    const auto& tree = part.featureTree();
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        const auto* hole = dynamic_cast<const doc::HoleFeature*>(tree.feature(i));
        if (hole == nullptr || hole->isSuppressed()) continue;
        const auto sizes = hole->parameters();
        const auto size = [&sizes](const char* name) {
            const auto it = sizes.find(name);
            return it != sizes.end() ? it->second : 0.0;
        };
        HoleNote note;
        note.feature = hole->featureID();
        switch (hole->type()) {
            case doc::HoleFeature::Type::Simple:
                note.kind = model::HoleCallout::Kind::Simple;
                break;
            case doc::HoleFeature::Type::Counterbore:
                note.kind = model::HoleCallout::Kind::Counterbore;
                break;
            case doc::HoleFeature::Type::Countersink:
                note.kind = model::HoleCallout::Kind::Countersink;
                break;
        }
        switch (hole->extent()) {
            case doc::HoleFeature::Extent::Blind:
                note.depth = model::HoleCallout::Depth::Blind;
                break;
            case doc::HoleFeature::Extent::ThroughAll:
                note.depth = model::HoleCallout::Depth::Through;
                break;
            case doc::HoleFeature::Extent::UpToFace:
                note.depth = model::HoleCallout::Depth::UpToFace;
                break;
        }
        note.diameter = size("diameter");
        note.holeDepth = size("depth");
        note.boreDiameter = size("boreDiameter");
        note.boreDepth = size("boreDepth");
        note.sinkDiameter = size("sinkDiameter");
        note.sinkAngleDegrees = size("sinkAngle") * 180.0 / 3.14159265358979323846;
        holes.push_back(std::move(note));
    }
    return holes;
}

const HoleNote* DrawingDocumentIO::holeOfEdge(const std::vector<HoleNote>& holes,
                                              const std::string& edge) {
    for (const HoleNote& hole : holes) {
        // Its id, whole, at the start of a face's name in the edge's:
        // "edge:hole_1/wall|…", "hole_1/edge:…", "…|hole_1/…" (not hole_11).
        const std::string token = hole.feature + "/";
        for (std::size_t at = edge.find(token); at != std::string::npos;
             at = edge.find(token, at + 1)) {
            if (at == 0 || edge[at - 1] == ':' || edge[at - 1] == '|' || edge[at - 1] == '/') {
                return &hole;
            }
        }
    }
    return nullptr;
}

std::vector<std::string> DrawingDocumentIO::notDrawnOf(const std::vector<std::string>& lost,
                                                       const std::vector<std::string>& reasons) {
    std::vector<std::string> said;
    said.reserve(lost.size());
    for (std::size_t i = 0; i < lost.size(); ++i) {
        const bool own = i < reasons.size() && !reasons[i].empty();
        said.push_back(lost[i] + " " + (own ? reasons[i] : "on an edge the part no longer has"));
    }
    return said;
}

namespace {

/// An edge and the solid it is one of.
struct EdgeOf {
    const topo::Solid* solid = nullptr;
    const topo::Edge* edge = nullptr;
};

std::vector<EdgeOf> edgesIn(const model::DrawnBodies& bodies, const std::string& name) {
    std::vector<EdgeOf> edges;
    for (const topo::Solid* solid : bodies.solids()) {
        for (const topo::Edge* edge : DrawingDocumentIO::edgesOf(*solid, name)) {
            edges.push_back({solid, edge});
        }
    }
    return edges;
}

/// Why what is on @p edge is not drawn on @p view, where that is not that the part no longer has
/// the edge: the view does not show it, it is not what is measured, or its face no longer has the
/// line. Empty otherwise.
std::string whyNotDrawn(const model::DrawnBodies& bodies, const model::DrawingView& view,
                        const std::string& edge) {
    const std::size_t outline = edge.find("/outline:");
    const std::size_t at = outline != std::string::npos ? outline : lineNumberIn(edge);
    if (at == std::string::npos) {
        const std::vector<EdgeOf> edges = edgesIn(bodies, edge);
        if (edges.empty()) return {};
        const bool isShown = std::any_of(edges.begin(), edges.end(), [&view](const EdgeOf& e) {
            return shows(view, e.edge->topoId.tag());
        });
        return isShown ? "on an edge that has none now" : "on an edge the view does not show";
    }
    const std::string face = edge.substr(0, at);
    const bool isThere = std::any_of(
        bodies.solids().begin(), bodies.solids().end(), [&face](const topo::Solid* solid) {
            return std::any_of(solid->faces().begin(), solid->faces().end(),
                               [&face](const topo::Face& f) {
                                   return f.alive && model::logicalFace(f.topoId.tag()) == face;
                               });
        });
    if (!isThere) return {};
    return "on an outline of " + face + " that is not there now: place it again";
}

/// Puts the dimension @p d on @p view, measured from the part as it is, or from the outline the
/// view shows. False where it has no such edge, or one of another kind.
bool addDimension(model::DrawingView& view, const model::DrawnBodies& bodies,
                  const DrawingDimensionSpec& d) {
    using Size = DrawingDocumentIO::EdgeSize;
    const Size measured = DrawingDocumentIO::sizeOf(view, bodies, d.edge);
    if (measured.kind == Size::Kind::None || !shows(view, measured.edge.tag())) return false;
    if (d.kind == DrawingDimensionSpec::Kind::Length) {
        if (measured.kind != Size::Kind::Straight) return false;
        view.dimensions.push_back({measured.edge, measured.size});
        return true;
    }
    if (measured.kind != Size::Kind::Arc && measured.kind != Size::Kind::Circle) return false;
    view.radialDimensions.push_back(
        {measured.edge, measured.size, d.kind == DrawingDimensionSpec::Kind::Diameter});
    return true;
}

/// Whether the edge named @p name of @p solid closes on itself: every end of its chords shared.
bool isClosed(const topo::Solid& solid, const std::string& name) {
    std::map<const topo::Vertex*, int> ends;
    for (const topo::Edge& e : solid.edges()) {
        if (!e.alive || e.halfEdge == nullptr || e.halfEdge->twin == nullptr ||
            model::logicalEdge(e.topoId.tag()) != name) {
            continue;
        }
        ++ends[e.halfEdge->origin];
        ++ends[e.halfEdge->twin->origin];
    }
    return !ends.empty() && std::all_of(ends.begin(), ends.end(),
                                        [](const auto& end) { return end.second % 2 == 0; });
}

/// How large the outline is that @p lines are.
DrawingDocumentIO::EdgeSize outlineSize(const std::vector<const model::ProjectedEdge*>& lines) {
    using Kind = DrawingDocumentIO::EdgeSize::Kind;
    if (lines.empty()) return {};
    const topo::TopologyID& id = lines.front()->sourceEdge;
    // One length: a section may show parts of an outline on what are two bodies now.
    const double span = lines.front()->span;
    const auto isAsLong = [span](const auto* line) {
        return std::abs(line->span - span) <= 1e-9 * span;
    };
    if (span > 0.0 && std::all_of(lines.begin(), lines.end(), isAsLong)) {
        return {Kind::Straight, span, id};
    }
    const auto first = lines.front()->round();
    if (!first) return {Kind::Curve, 0.0, id};
    const double near = 1e-9 * first->radius;
    double round = 0.0;  // how far round its lines go
    for (const model::ProjectedEdge* line : lines) {
        const auto circle = line->round();
        if (!circle || std::abs(circle->radius - first->radius) > near ||
            (circle->centre - first->centre).length() > near) {
            return {Kind::Curve, 0.0, id};
        }
        round += line->t1 - line->t0;
    }
    return {round > math::kTwoPi * (1.0 - 1e-9) ? Kind::Circle : Kind::Arc, first->radius, id};
}

}  // namespace

DrawingDocumentIO::EdgeSize DrawingDocumentIO::sizeOf(const model::DrawingView& view,
                                                      const model::DrawnBodies& bodies,
                                                      const std::string& name) {
    if (name.find("/outline:") != std::string::npos) {
        return outlineSize(sheet::linesOf(view, sheet::edgeKey(name)));
    }
    const std::vector<EdgeOf> edges = edgesIn(bodies, name);
    if (edges.empty()) return {};
    const topo::Solid& solid = *edges.front().solid;
    const topo::TopologyID& id = edges.front().edge->topoId;
    const std::string logical = model::logicalEdge(id.tag());
    double measured = 0.0;
    // Any piece of a circle or an arc has its radius.
    if (model::DrawingDimensioner::measureRadius(solid, id, measured)) {
        return {isClosed(solid, logical) ? EdgeSize::Kind::Circle : EdgeSize::Kind::Arc, measured,
                id};
    }
    // A length only for a straight edge: a curve's ends say nothing of it. And for one: of an edge
    // in several pieces now, none is it.
    const bool isOne = std::all_of(edges.begin(), edges.end(), [&logical](const EdgeOf& e) {
        return model::logicalEdge(e.edge->topoId.tag()) == logical;
    });
    if (isOne && model::DrawingDimensioner::isStraight(solid, logical) &&
        model::DrawingDimensioner::measureEdge(solid, id, measured)) {
        return {EdgeSize::Kind::Straight, measured, id};
    }
    return {EdgeSize::Kind::Curve, 0.0, id};
}

void DrawingDocumentIO::addProblems(const model::Drawing& drawing, std::vector<std::string>& lost,
                                    std::vector<std::string>* reasons) {
    for (std::size_t i = 0; i < drawing.views.size(); ++i) {
        const std::string& problem = drawing.views[i].problem;
        if (problem.empty()) continue;
        lost.push_back("view " + std::to_string(i + 1) + ": some of its lines");
        if (reasons != nullptr) reasons->push_back("could not be drawn (" + problem + ")");
    }
}

model::Drawing DrawingDocumentIO::build(const model::DrawnBodies& bodies,
                                        const DrawingDocumentSpec& spec,
                                        std::vector<std::string>* lost,
                                        const std::vector<HoleNote>* holes,
                                        std::vector<std::string>* reasons) {
    const auto sayWhy = [lost, reasons](std::string what, std::string why) {
        if (lost == nullptr) return;
        lost->push_back(std::move(what));
        if (reasons != nullptr) reasons->push_back(std::move(why));
    };
    if (spec.views.empty()) {
        model::Drawing drawing = model::DrawingGenerator::sheetLayout(
            bodies, spec.sheet, spec.titleBlock, spec.gap, nullptr, spec.scale);
        if (lost != nullptr) addProblems(drawing, *lost, reasons);
        return drawing;
    }
    // By names of before that could not be told: not drawn, and why.
    if (lost != nullptr) {
        for (const auto& [what, why] : spec.formerLost) sayWhy(what, why);
    }
    // The names, without their pieces, of the edges one kept by @p name is for now.
    const auto namesOf = [&bodies](const std::string& name) {
        std::set<std::string> names{name};
        for (const EdgeOf& found : edgesIn(bodies, name)) {
            names.insert(sheet::edgeKey(found.edge->topoId.tag()));
        }
        return names;
    };
    model::Drawing drawing;
    for (const DrawingViewSpec& v : spec.views) {
        const bool fromProjection =
            v.source >= 0 && static_cast<std::size_t>(v.source) < drawing.views.size() &&
            drawing.views[static_cast<std::size_t>(v.source)].role == model::ViewRole::Projection;
        model::DrawingView view;
        if (v.role != model::ViewRole::Detail) {
            view = viewOf(bodies, v);
        } else {
            // Cut from its source as built, not enlarged: its scale says how
            // large it is drawn. One with no source stays empty, and keeps the
            // views after it where they are.
            if (fromProjection) {
                view = model::DrawingGenerator::detailView(
                    drawing.views[static_cast<std::size_t>(v.source)], v.detailCenter,
                    v.detailRadius);
                view.problem.clear();  // said of its source
            }
            view.detailCenter = v.detailCenter;
            view.detailRadius = v.detailRadius;
        }
        view.role = v.role;
        view.label = v.label;
        view.source = v.role == model::ViewRole::Projection || !fromProjection ? -1 : v.source;
        view.kind = v.kind;
        view.scale = v.scale;
        view.placement = v.placement;
        view.showHidden = v.showHidden;
        view.showTangentEdges = v.showTangentEdges;
        view.showCentreLines = v.showCentreLines;
        // Each thing not drawn on it, and, where the part still has its edge, why.
        const auto say = [&](std::string what, const std::string& edge) {
            if (lost != nullptr) sayWhy(std::move(what), whyNotDrawn(bodies, view, edge));
        };
        // Measured from the part as it is: an edge it no longer has is said.
        for (const DrawingDimensionSpec& d : v.dimensions) {
            if (!addDimension(view, bodies, d)) {
                say("view " + std::to_string(drawing.views.size() + 1) + ": a " +
                        dimensionKindName(d.kind),
                    d.edge);
            }
        }
        // Each hole called out, as its feature says now, on the edge it was
        // called out on: one the view no longer shows, or no hole made, is said.
        for (const std::string& callout : v.holeCallouts) {
            const std::string named = sheet::edgeKey(callout);
            const HoleNote* hole = holes != nullptr ? holeOfEdge(*holes, named) : nullptr;
            const std::set<std::string> names = namesOf(named);
            const auto shown = std::find_if(
                view.edges.begin(), view.edges.end(), [&names](const model::ProjectedEdge& e) {
                    return names.count(sheet::edgeKey(e.sourceEdge.tag())) != 0;
                });
            if (hole == nullptr || shown == view.edges.end()) {
                say("view " + std::to_string(drawing.views.size() + 1) + ": a hole callout",
                    callout);
                continue;
            }
            model::HoleCallout note;
            note.edge = sheet::edgeKey(shown->sourceEdge.tag());
            note.count = instancesOf(bodies, *hole);
            note.kind = hole->kind;
            note.depth = hole->depth;
            note.diameter = hole->diameter;
            note.holeDepth = hole->holeDepth;
            note.boreDiameter = hole->boreDiameter;
            note.boreDepth = hole->boreDepth;
            note.sinkDiameter = hole->sinkDiameter;
            note.sinkAngleDegrees = hole->sinkAngleDegrees;
            view.holeCallouts.push_back(std::move(note));
        }
        // Each frame and datum on the edge it names, wherever the view shows
        // it now: one the view no longer shows is said. One on a hole the
        // view calls out goes on the callout's edge, to hang under it.
        const auto shown = [&](const std::string& edge) -> const model::ProjectedEdge* {
            std::string named = sheet::edgeKey(edge);
            const HoleNote* hole = holes != nullptr ? holeOfEdge(*holes, named) : nullptr;
            if (hole != nullptr) {
                for (const model::HoleCallout& c : view.holeCallouts) {
                    if (holeOfEdge(*holes, c.edge) == hole) named = c.edge;
                }
            }
            const std::set<std::string> names = namesOf(named);
            for (const model::ProjectedEdge& e : view.edges) {
                if (names.count(sheet::edgeKey(e.sourceEdge.tag()))) {
                    return &e;
                }
            }
            return nullptr;
        };
        for (const DrawingToleranceSpec& t : v.tolerances) {
            const model::ProjectedEdge* edge = shown(t.edge);
            if (edge == nullptr) {
                say("view " + std::to_string(drawing.views.size() + 1) + ": a tolerance frame",
                    t.edge);
                continue;
            }
            model::FeatureControlFrame frame = t.frame;
            frame.feature = edge->sourceEdge;
            view.tolerances.push_back(std::move(frame));
        }
        for (const DrawingDatumSpec& d : v.datums) {
            const model::ProjectedEdge* edge = shown(d.edge);
            if (edge == nullptr) {
                say("view " + std::to_string(drawing.views.size() + 1) + ": datum " + d.label,
                    d.edge);
                continue;
            }
            view.datums.push_back({d.label, edge->sourceEdge});
        }
        drawing.views.push_back(std::move(view));
    }
    if (lost != nullptr) addProblems(drawing, *lost, reasons);
    return drawing;
}

std::string DrawingDocumentIO::usableLabel(std::string label) {
    std::erase_if(label, [](char c) { return c == '\n' || c == '\r'; });
    // Characters, as the label is typed, not bytes: "Détail-A" lost its last
    // letter, and a cut inside a character left bytes that are not UTF-8
    // ("断面\xE5\x9B"). A character starts at any byte but a continuation
    // byte (10xxxxxx).
    std::size_t characters = 0;
    for (std::size_t i = 0; i < label.size(); ++i) {
        if ((static_cast<unsigned char>(label[i]) & 0xC0) != 0x80 && ++characters > kMaxLabel) {
            label.resize(i);
            break;
        }
    }
    return label;
}

std::vector<DrawingViewSpec> DrawingDocumentIO::viewsOf(const model::Drawing& drawing) {
    std::vector<DrawingViewSpec> views;
    views.reserve(drawing.views.size());
    for (const model::DrawingView& v : drawing.views) {
        DrawingViewSpec spec;
        spec.kind = v.kind;
        spec.projection = v.projection;
        spec.scale = v.scale;
        spec.placement = v.placement;
        spec.showHidden = v.showHidden;
        spec.showTangentEdges = v.showTangentEdges;
        spec.role = v.role;
        spec.label = v.label;
        spec.source = v.source;
        spec.detailCenter = v.detailCenter;
        spec.detailRadius = v.detailRadius;
        spec.showCentreLines = v.showCentreLines;
        views.push_back(spec);
    }
    return views;
}

}  // namespace hz::io
