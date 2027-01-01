// Writes pairs of exact solids and what the exact Boolean makes of them, for
// tools/interop/occt_booleans.py to do the same with OpenCASCADE and compare, and parts with what
// their exact fillets and chamfers are, for tools/interop/occt_blends.py, or what is left of them
// hollowed, for tools/interop/occt_shells.py, or what they are with their sides leaning, for
// tools/interop/occt_drafts.py, and lofts and sweeps for tools/interop/occt_swept.py:
//
//   hz_boolean_cases <work dir> [pairs] [blends] [shells] [drafts] [lofts] [sweeps] [guided]
//                    [pointed]
//
// Half of the pairs are turned and placed at random, half stand on round numbers, flush, touching
// and about one axis as models are. After them come brackets as a part's features make them, each
// already the result of exact Booleans. Each is joined, cut and intersected. The solids and the
// results are STEP files in <work dir>, and cases.json says what each is and what Horizon CAD
// measures.
//
// The parts to blend are the catalogue of the tests (ExactBlendCases.h): blends.json says where the
// edges chosen are, and the volume afterwards by formula, against which OpenCASCADE's is held for
// the blends Horizon CAD does not make yet too. After them come random blends of random parts
// (ExactBlendOracle.h), half of those on round numbers, whose volume is the one Horizon CAD finds.
//
// So for the parts to hollow (ExactShellCases.h, ExactShellOracle.h) and shells.json, which says
// where the open faces are; and for those to draft (ExactDraftCases.h, ExactDraftOracle.h) and
// drafts.json. Of the lofts and sweeps (ExactSweptCases.h, ExactSweepCases.h) swept.json holds what
// is drawn, as there is no part before them, and the volume by formula of the random ones too.
//
// It judges nothing: the comparisons do.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactDraftCases.h"
#include "ExactDraftOracle.h"
#include "ExactGuideCases.h"
#include "ExactGuideRandom.h"
#include "ExactPointCases.h"
#include "ExactPointRandom.h"
#include "ExactShapes.h"
#include "ExactShellCases.h"
#include "ExactShellOracle.h"
#include "ExactSweepCases.h"
#include "ExactSweepRandom.h"
#include "ExactSweptCases.h"
#include "ExactSweptRandom.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/Solid.h"

namespace fs = std::filesystem;
namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
using hz::math::Vec3;
using hz::model::BooleanType;

namespace {

/// @p shape in words, its numbers to the last digit.
std::string wordsOf(const Shape& shape) {
    constexpr std::array<const char*, 8> kNames = {"box",   "cylinder", "cone",  "ball",
                                                   "torus", "sector",   "prism", "turned"};
    const hz::geo::Frame& f = shape.frame;
    std::array<char, 400> text{};
    std::snprintf(text.data(), text.size(),
                  "%s a=%.17g b=%.17g c=%.17g at (%.17g, %.17g, %.17g) z (%.17g, %.17g, %.17g) "
                  "x (%.17g, %.17g, %.17g)",
                  kNames.at(static_cast<std::size_t>(shape.kind)), shape.a, shape.b, shape.c,
                  f.origin.x, f.origin.y, f.origin.z, f.z.x, f.z.y, f.z.z, f.x.x, f.x.y, f.x.z);
    return text.data();
}

/// Two solids to join, cut and intersect.
struct Case {
    std::string name;
    SolidPtr a, b;
    std::string aIs, bIs;
    double aVolume = 0.0, bVolume = 0.0;  ///< by formula
};

/// A block, a corner of it and its size, as a feature called @p name makes it.
SolidPtr block(const std::string& name, const Vec3& at, double width, double depth, double height) {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> outline;
    const std::array<hz::math::Vec2, 4> corners = {
        {{0, 0}, {width, 0}, {width, depth}, {0, depth}}};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        outline.push_back(std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
    }
    return hz::model::exact::extrude(outline, {at, Vec3::UnitZ, Vec3::UnitX}, Vec3::UnitZ, height,
                                     name);
}

/// A round bar from @p at along @p axis, as a feature called @p name makes it.
SolidPtr bar(const std::string& name, const Vec3& at, const Vec3& axis, double radius,
             double length) {
    const Vec3 across = std::abs(axis.z) > 0.5 ? Vec3::UnitX : Vec3::UnitZ;
    return hz::model::exact::extrude(
        {std::make_shared<hz::draft::DraftCircle>(hz::math::Vec2(0, 0), radius)},
        {at, axis, across}, axis, length, name);
}

/// The one body of @p type done to @p a and @p b.
SolidPtr one(const SolidPtr& a, const SolidPtr& b, BooleanType type) {
    if (a == nullptr || b == nullptr) throw std::runtime_error("a bracket's solid was not made");
    auto made = exact::combine(*a, *b, type);
    if (made.bodies.size() != 1) {
        throw std::runtime_error("a bracket was not made in one body: " + made.reason);
    }
    return std::move(made.bodies.front());
}

/// Brackets: a foot 60 by 40 by 10 and an upright flush with three of its sides, joined and
/// drilled down through the foot; and what comes next to it.
std::vector<Case> brackets() {
    const double pi = std::numbers::pi;
    const auto bracket = [] {
        const SolidPtr joined = one(block("foot", {0, 0, 0}, 60, 40, 10),
                                    block("upright", {0, 0, 10}, 10, 40, 40), BooleanType::Union);
        return one(joined, bar("bore", {35, 20, -5}, Vec3::UnitZ, 4, 20), BooleanType::Subtract);
    };
    const double volume = 60.0 * 40 * 10 + 10.0 * 40 * 40 - pi * 16 * 10;
    const std::string is =
        "a bracket: foot 60 x 40 x 10, upright 10 x 40 x 40, bore r 4 at (35, 20)";
    std::vector<Case> cases;
    const auto add = [&](const std::string& name, SolidPtr b, const std::string& bIs,
                         double bVolume) {
        cases.push_back({"bracket-" + name, bracket(), std::move(b), is, bIs, volume, bVolume});
    };
    // A drill along the foot, across the bore it has.
    add("crossed", bar("drill", {35, -10, 5}, Vec3::UnitY, 3, 60), "a drill r 3 along y at (35, 5)",
        pi * 9 * 60);
    // A drill as wide as the bore, square across it, from inside the foot out of its end: the two
    // meet in ellipses that cross.
    add("equal", bar("drill", {5, 20, 5}, Vec3::UnitX, 4, 60), "a drill r 4 along x at (20, 5)",
        pi * 16 * 60);
    // A boss on the foot round its bore, itself bored as wide: flush below, one bore through both.
    add("boss",
        one(bar("boss", {35, 20, 10}, Vec3::UnitZ, 9, 6),
            bar("hole", {35, 20, 8}, Vec3::UnitZ, 4, 10), BooleanType::Subtract),
        "a boss r 9, 6 high, bored r 4, on the foot round its bore", pi * (81 - 16) * 6);
    // A pin that fits the bore, a little longer than it.
    add("pin", bar("pin", {35, 20, -2}, Vec3::UnitZ, 4, 14), "a pin r 4 in the bore, 14 long",
        pi * 16 * 14);
    return cases;
}

void write(const fs::path& file, const std::vector<const hz::topo::Solid*>& solids) {
    hz::io::StepWriteReport report;
    if (!hz::io::StepFormat::save(file.string(), solids, &report)) {
        throw std::runtime_error(file.string() + ": " + hz::io::StepFormat::lastError());
    }
    if (!report.otherwise.empty()) {
        throw std::runtime_error(file.string() + ": " + report.otherwise.front());
    }
}

/// What came of one Boolean, blend, shell or draft, its bodies written to @p file.
template <typename Result>
nlohmann::json resultOf(const Result& result, const fs::path& file) {
    using exact::BooleanOutcome;
    if (result.outcome == BooleanOutcome::Empty) return {{"outcome", "empty"}};
    if (result.outcome != BooleanOutcome::Made) {
        return {{"outcome", "refused"}, {"reason", result.reason}};
    }
    double volume = 0.0;
    double area = 0.0;
    std::size_t faces = 0;
    std::vector<const hz::topo::Solid*> solids;
    for (const auto& body : result.bodies) {
        const auto found = hz::model::MassPropertiesCalculator::compute(*body);
        if (!found.valid) throw std::runtime_error(found.problem);
        volume += found.volume;
        area += found.surfaceArea;
        faces += body->faces().size();
        solids.push_back(body.get());
    }
    write(file, solids);
    return {{"outcome", "made"}, {"file", file.filename().string()},
            {"volume", volume},  {"area", area},
            {"faces", faces},    {"solids", solids.size()}};
}

/// @p count random blends that Horizon CAD makes, added to @p all and their files written: the same
/// on both sides of each edge, by a point on it.
void addRandomBlends(const fs::path& work, std::size_t count, nlohmann::json& all) {
    using hz::blend_cases::Asked;
    std::size_t written = 0;
    for (unsigned seed = 0; written < count; ++seed) {
        for (const bool onGrid : {false, true}) {
            if (written == count) break;
            const SolidPtr part = hz::blend_cases::randomPart(seed, onGrid);
            if (part == nullptr) continue;
            const unsigned id = seed * 10 + seed % 4;
            std::optional<Asked> asked = hz::blend_cases::randomBlend(*part, id * 7919u);
            if (!asked) continue;
            asked->onRight = asked->onLeft;
            exact::BlendResult result = asked->of(*part);
            const double most = hz::blend_cases::fittingOf(result.reason);
            if (most > 0.0) {
                *asked = hz::blend_cases::scaled(*asked, 0.99 * most / asked->onLeft);
                result = asked->of(*part);
            }
            if (result.outcome != exact::BooleanOutcome::Made) continue;
            const std::string name = (onGrid ? "grid-" : "random-") + std::to_string(id);
            nlohmann::json on = nlohmann::json::array();
            for (const hz::topo::Edge& edge : part->edges()) {
                for (const exact::BlendEdge& each : asked->edges) {
                    if (each.edge != edge.topoId) continue;
                    const Vec3 at =
                        edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
                    on.push_back({at.x, at.y, at.z});
                }
            }
            const auto before = hz::model::MassPropertiesCalculator::compute(*part);
            write(work / (name + "-part.step"), {part.get()});
            nlohmann::json made = resultOf(result, work / (name + "-blend.step"));
            all.push_back({{"name", name},
                           {"random", true},
                           {"file", name + "-part.step"},
                           {"kind", asked->round ? "fillet" : "chamfer"},
                           {"size", asked->onLeft},
                           {"on", on},
                           {"before", before.volume},
                           {"after", made["volume"]},
                           {"faces", made["faces"]},
                           {"result", made}});
            ++written;
        }
    }
}

/// The catalogue of blends and @p random ones, written to blends.json and its files; how many
/// there are.
std::size_t writeBlends(const fs::path& work, std::size_t random) {
    using hz::blend_cases::Blend;
    nlohmann::json all = nlohmann::json::array();
    for (const hz::blend_cases::BlendCase& each : hz::blend_cases::catalogue()) {
        const SolidPtr part = each.part();
        write(work / (each.name + "-part.step"), {part.get()});
        nlohmann::json on = nlohmann::json::array();
        for (const Vec3& at : each.on) on.push_back({at.x, at.y, at.z});
        nlohmann::json one = {{"name", each.name},
                              {"file", each.name + "-part.step"},
                              {"kind", each.blend == Blend::Fillet ? "fillet" : "chamfer"},
                              {"size", each.size},
                              {"on", on},
                              {"before", each.before},
                              {"after", each.after},
                              {"faces", each.faces}};
        for (const exact::RadiusAt& stop : each.radii) {
            one["radii"].push_back({stop.at, stop.radius});
        }
        // One that Horizon CAD does not make yet has no result to compare.
        if (each.due()) one["result"] = resultOf(each.made(*part), work / (each.name + ".step"));
        all.push_back(std::move(one));
    }
    addRandomBlends(work, random, all);
    const std::size_t count = all.size();
    std::ofstream(work / "blends.json") << nlohmann::json{{"blends", all}}.dump(2) << "\n";
    return count;
}

/// A place on the face of @p part called @p id, well inside it, for OpenCASCADE to find it by.
Vec3 placeOn(const hz::topo::Solid& part, hz::topo::TopologyID id) {
    constexpr int kEach = 15;
    const hz::math::ModelTolerance tolerance = hz::topo::exactTolerance(part);
    const exact::Operand laid = exact::prepare(part, tolerance);
    double most = 0.0;
    Vec3 best;
    for (const exact::FaceDomain& face : laid.faces) {
        if (face.face->topoId != id) continue;
        for (int k = 0; k < kEach * kEach; ++k) {
            const auto along = [](const auto& range, int i) {
                return range.min + (range.max - range.min) * (i + 0.5) / kEach;
            };
            const hz::math::Vec2 uv(along(face.box.u, k % kEach), along(face.box.v, k / kEach));
            if (exact::pointInFace(face, uv, tolerance.linear) != exact::Where::Inside) continue;
            const Vec3 at = face.face->exactSurface->evaluate(uv.x, uv.y);
            double least = 1e300;
            for (const exact::EdgeDomain& edge : laid.edges) {
                const auto near = exact::nearestOn(*edge.edge->exactCurve, edge.lo, edge.hi, at);
                least = std::min(least, near.distance);
            }
            if (least > most) {
                most = least;
                best = at;
            }
        }
    }
    if (most <= 0.0) throw std::runtime_error("an open face too narrow to find a place on");
    return best;
}

/// @p count random shells that Horizon CAD makes, added to @p all and their files written.
void addRandomShells(const fs::path& work, std::size_t count, nlohmann::json& all) {
    std::size_t written = 0;
    for (unsigned seed = 0; written < count; ++seed) {
        for (const bool onGrid : {false, true}) {
            if (written == count) break;
            const SolidPtr part = hz::blend_cases::randomPart(seed, onGrid);
            if (part == nullptr) continue;
            const hz::blend_cases::AskedShell asked = hz::blend_cases::randomShell(*part, seed);
            const exact::RefaceResult result = asked.of(*part);
            if (result.outcome != exact::BooleanOutcome::Made) continue;
            const std::string name = (onGrid ? "grid-" : "random-") + std::to_string(seed);
            nlohmann::json open = nlohmann::json::array();
            for (const hz::topo::TopologyID& id : asked.open) {
                const Vec3 at = placeOn(*part, id);
                open.push_back({at.x, at.y, at.z});
            }
            const auto before = hz::model::MassPropertiesCalculator::compute(*part);
            write(work / (name + "-solid.step"), {part.get()});
            nlohmann::json made = resultOf(result, work / (name + "-shell.step"));
            all.push_back({{"name", name},
                           {"random", true},
                           {"file", name + "-solid.step"},
                           {"thickness", asked.thickness},
                           {"open", open},
                           {"before", before.volume},
                           {"after", made["volume"]},
                           {"solids", made["solids"]},
                           {"result", made}});
            ++written;
        }
    }
}

/// The catalogue of shells and @p random ones, written to shells.json and its files; how many
/// there are.
std::size_t writeShells(const fs::path& work, std::size_t random) {
    nlohmann::json all = nlohmann::json::array();
    for (const hz::blend_cases::ShellCase& each : hz::blend_cases::shellCatalogue()) {
        const SolidPtr part = each.part();
        write(work / (each.name + "-solid.step"), {part.get()});
        nlohmann::json open = nlohmann::json::array();
        for (const Vec3& at : each.open) open.push_back({at.x, at.y, at.z});
        all.push_back({{"name", each.name},
                       {"file", each.name + "-solid.step"},
                       {"thickness", each.thickness},
                       {"open", open},
                       {"before", each.before},
                       {"after", each.after},
                       {"solids", each.bodies},
                       {"result", resultOf(each.made(*part), work / (each.name + "-shell.step"))}});
    }
    addRandomShells(work, random, all);
    const std::size_t count = all.size();
    std::ofstream(work / "shells.json") << nlohmann::json{{"shells", all}}.dump(2) << "\n";
    return count;
}

/// What a draft of a part of the volume @p before is, for drafts.json.
nlohmann::json draftOf(const std::string& name, const Vec3& pull, const Vec3& neutral, double rate,
                       double before) {
    return {{"name", name},
            {"file", name + "-upright.step"},
            {"pull", {pull.x, pull.y, pull.z}},
            {"neutral", {neutral.x, neutral.y, neutral.z}},
            {"angle", std::atan(rate)},
            {"before", before}};
}

/// The catalogue of drafts and @p random ones of random parts that Horizon CAD makes, written to
/// drafts.json and its files; how many there are.
std::size_t writeDrafts(const fs::path& work, std::size_t random) {
    nlohmann::json all = nlohmann::json::array();
    for (const hz::blend_cases::DraftCase& each : hz::blend_cases::draftCatalogue()) {
        const SolidPtr part = each.part();
        nlohmann::json draft = draftOf(each.name, each.pull, each.neutral, each.rate, each.before);
        write(work / (each.name + "-upright.step"), {part.get()});
        draft["after"] = each.after;
        draft["solids"] = each.bodies;
        draft["result"] = resultOf(each.made(*part), work / (each.name + "-draft.step"));
        all.push_back(draft);
    }
    std::size_t written = 0;
    for (unsigned seed = 0; written < random; ++seed) {
        for (const bool onGrid : {false, true}) {
            if (written == random) break;
            const SolidPtr part = hz::blend_cases::randomPart(seed, onGrid);
            if (part == nullptr) continue;
            const hz::blend_cases::AskedDraft asked = hz::blend_cases::randomDraft(*part, seed);
            const exact::RefaceResult result = asked.of(*part);
            if (result.outcome != exact::BooleanOutcome::Made) continue;
            const std::string name = (onGrid ? "grid-" : "random-") + std::to_string(seed);
            const auto before = hz::model::MassPropertiesCalculator::compute(*part);
            nlohmann::json draft =
                draftOf(name, asked.pull, asked.neutral, asked.rate, before.volume);
            write(work / (name + "-upright.step"), {part.get()});
            draft["random"] = true;
            draft["result"] = resultOf(result, work / (name + "-draft.step"));
            draft["after"] = draft["result"]["volume"];
            draft["solids"] = draft["result"]["solids"];
            all.push_back(draft);
            ++written;
        }
    }
    const std::size_t count = all.size();
    std::ofstream(work / "drafts.json") << nlohmann::json{{"drafts", all}}.dump(2) << "\n";
    return count;
}

/// What a loft or a sweep came to: its bodies, or why there is none.
struct Swept {
    exact::BooleanOutcome outcome = exact::BooleanOutcome::Refused;
    std::string reason;
    std::vector<SolidPtr> bodies;

    Swept(const SolidPtr& made, std::string why) : reason(std::move(why)) {
        if (made == nullptr) return;
        outcome = exact::BooleanOutcome::Made;
        bodies = hz::model::Pattern::separate(*made);
    }
};

nlohmann::json asJson(const hz::math::Vec2& at) {
    return {at.x, at.y};
}
nlohmann::json asJson(const Vec3& at) {
    return {at.x, at.y, at.z};
}

/// What is drawn in @p outlines on @p plane.
nlohmann::json drawn(const std::vector<hz::swept_cases::Entities>& outlines,
                     const hz::draft::SketchPlane& plane) {
    nlohmann::json all = nlohmann::json::array();
    for (const hz::swept_cases::Entities& outline : outlines) {
        nlohmann::json one = nlohmann::json::array();
        for (const auto& entity : outline) {
            if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(entity.get())) {
                one.push_back({{"line", {asJson(line->start()), asJson(line->end())}}});
            } else if (const auto* arc = dynamic_cast<const hz::draft::DraftArc*>(entity.get())) {
                one.push_back({{"arc", asJson(arc->center())},
                               {"radius", arc->radius()},
                               {"from", arc->startAngle()},
                               {"to", arc->endAngle()}});
            } else if (const auto* circle =
                           dynamic_cast<const hz::draft::DraftCircle*>(entity.get())) {
                one.push_back({{"circle", asJson(circle->center())}, {"radius", circle->radius()}});
            } else if (const auto* spline =
                           dynamic_cast<const hz::draft::DraftSpline*>(entity.get())) {
                nlohmann::json points = nlohmann::json::array();
                for (const hz::math::Vec2& point : spline->controlPoints()) {
                    points.push_back(asJson(point));
                }
                one.push_back({{"spline", points}, {"closed", spline->closed()}});
            } else {
                throw std::runtime_error("a drawing with something else in it");
            }
        }
        all.push_back(std::move(one));
    }
    return {{"origin", asJson(plane.origin())},
            {"normal", asJson(plane.normal())},
            {"x", asJson(plane.xAxis())},
            {"outlines", all}};
}

/// @p one as swept.json has it, and what Horizon CAD makes of it, written to @p file.
nlohmann::json loftOf(const std::string& name, const hz::swept_cases::LoftCase& one,
                      const fs::path& file) {
    std::string why;
    const Swept made(exact::loft(one.sections, one.between, "loft", &why), why);
    nlohmann::json sections = nlohmann::json::array();
    for (const hz::model::LoftSection& each : one.sections) {
        sections.push_back(drawn({each.profile}, each.plane));
    }
    return {{"name", name},         {"kind", "loft"},
            {"sections", sections}, {"smooth", one.between == exact::Between::Smooth},
            {"after", one.volume},  {"result", resultOf(made, file)}};
}

/// The same of @p one, along guides. Those that are drawn no longer than it is, as all of the
/// catalogue's are, are given too; the others, @p isRandom, have no volume by formula, and are to
/// be read as Horizon CAD finds them.
nlohmann::json guidedOf(const std::string& name, const hz::swept_cases::GuidedCase& one,
                        bool isRandom, const fs::path& file) {
    std::string why;
    const Swept made(exact::loft(one.sections, one.guides, one.between, "loft", &why), why);
    nlohmann::json sections = nlohmann::json::array();
    for (const hz::model::LoftSection& each : one.sections) {
        sections.push_back(drawn({each.profile}, each.plane));
    }
    nlohmann::json guides = nlohmann::json::array();
    for (const hz::model::LoftGuide& each : one.guides) {
        if (!isRandom) guides.push_back(drawn({each.path}, each.plane));
    }
    nlohmann::json result = resultOf(made, file);
    const double volume = isRandom ? result.value("volume", 0.0) : one.volume;
    return {{"name", name},     {"kind", "guided"}, {"sections", sections},
            {"guides", guides}, {"after", volume},  {"result", std::move(result)}};
}

/// A loft that starts or ends at a point, which are where @p start and @p end are; of the
/// catalogue, or @p isRandom.
struct Pointed {
    std::vector<hz::model::LoftSection> sections;
    hz::model::LoftEnds ends;
    std::vector<hz::model::LoftGuide> guides;
    exact::Between between;
    std::optional<double> volume;
    std::optional<Vec3> start, end;
};

nlohmann::json pointedOf(const std::string& name, const Pointed& one, const fs::path& file) {
    std::string why;
    const Swept made(exact::loft(one.sections, one.ends, one.guides, one.between, "loft", &why),
                     why);
    nlohmann::json sections = nlohmann::json::array();
    for (const hz::model::LoftSection& each : one.sections) {
        sections.push_back(drawn({each.profile}, each.plane));
    }
    nlohmann::json guides = nlohmann::json::array();
    for (const hz::model::LoftGuide& each : one.guides) {
        guides.push_back(drawn({each.path}, each.plane));
    }
    nlohmann::json result = resultOf(made, file);
    const double volume = one.volume ? *one.volume : result.value("volume", 0.0);
    nlohmann::json all = {{"name", name},
                          {"kind", one.guides.empty() ? "loft" : "guided"},
                          {"sections", sections},
                          {"guides", guides},
                          {"smooth", one.between == exact::Between::Smooth},
                          {"after", volume},
                          {"result", std::move(result)}};
    const auto add = [&](const char* which, const auto& point, const auto& at) {
        if (point) all[which] = {{"at", asJson(*at)}, {"rounded", point->isRounded}};
    };
    add("start", one.ends.start, one.start);
    add("end", one.ends.end, one.end);
    return all;
}

/// Where the points of @p one are, whose sections are all parallel: over the middles of the first
/// and the last, and aside from there.
Pointed pointedFrom(const hz::swept_cases::PointedCase& one) {
    using namespace hz::swept_cases;
    Pointed all{one.sections, one.ends, one.guides, one.between, one.volume, {}, {}};
    const Vec3& normal = one.sections.front().plane.normal();
    const auto heightOf = [&](std::size_t k) { return one.sections[k].plane.origin().dot(normal); };
    const auto place = [&](const LoftPoint& point, std::size_t k, std::size_t next, double way) {
        const hz::draft::SketchPlane& plane = one.sections[k].plane;
        const bool goesDown = one.sections.size() > 1 && way * (heightOf(next) - heightOf(k)) > 0.0;
        const auto& outline = one.sections[k].profile;
        const auto* circle = dynamic_cast<const hz::draft::DraftCircle*>(outline.front().get());
        const Vec3 middle = circle != nullptr ? plane.localToWorld(circle->center())
                                              : outlinedBy(runsOf(outline, plane), normal).middle;
        return middle + plane.xAxis() * point.aside.x + plane.yAxis() * point.aside.y +
               normal * (way * (goesDown ? -1.0 : 1.0) * point.height);
    };
    const std::size_t last = one.sections.size() - 1;
    if (one.ends.start) all.start = place(*one.ends.start, 0, 1, -1.0);
    if (one.ends.end) all.end = place(*one.ends.end, last, last - 1, 1.0);
    return all;
}

nlohmann::json sweepOf(const std::string& name, const hz::swept_cases::SweepCase& one,
                       const fs::path& file) {
    std::string why;
    const Swept made(exact::sweep(one.profile(), one.plane, one.path(), "sweep", &why), why);
    // Whether its profile is drawn at a slant to the path, which OpenCASCADE carries along so.
    const Vec3 ahead = one.walk.along(one.walk.start());
    const bool isSlanted = one.plane.normal().cross(ahead).length() > 1e-9 * ahead.length();
    return {{"name", name},
            {"kind", "sweep"},
            {"sections", nlohmann::json::array({drawn(one.outlines, one.plane)})},
            {"path", drawn({one.walk.drawn()}, one.walk.plane)},
            {"holed", one.isHoled},
            {"slanted", isSlanted},
            {"after", one.volume()},
            {"result", resultOf(made, file)}};
}

/// The catalogue of lofts, along guides and to points too, and sweeps, and as many random ones as
/// are asked for that Horizon CAD makes, written to swept.json and its files; how many there are.
std::size_t writeSwept(const fs::path& work, std::size_t lofts, std::size_t sweeps,
                       std::size_t guided, std::size_t toPoints) {
    using namespace hz::swept_cases;
    nlohmann::json all = nlohmann::json::array();
    const auto file = [&] { return work / ("swept-" + std::to_string(all.size()) + ".step"); };
    for (const auto& some : {straightLofts(), smoothLofts()}) {
        for (const LoftCase& one : some) all.push_back(loftOf(one.name, one, file()));
    }
    for (const auto& some : {directSweeps(), bentSweeps(), splineSweeps()}) {
        for (const SweepCase& one : some) all.push_back(sweepOf(one.name, one, file()));
    }
    for (const GuidedCase& one : guidedLofts()) {
        all.push_back(guidedOf(one.name, one, false, file()));
    }
    for (const PointedCase& one : pointedLofts()) {
        all.push_back(pointedOf(one.name, pointedFrom(one), file()));
    }
    const auto addRandom = [&](const std::string& what, std::size_t count, const auto& makes) {
        std::size_t written = 0;
        for (unsigned seed = 1; written < count; ++seed) {
            nlohmann::json one = makes("random-" + what + "-" + std::to_string(seed), seed);
            if (one["result"]["outcome"] != "made") continue;
            one["random"] = true;
            all.push_back(std::move(one));
            ++written;
        }
    };
    addRandom("loft", lofts, [&](const std::string& name, unsigned seed) {
        std::mt19937 rng(seed);
        // Every other one of lines alone: OpenCASCADE runs an arc and a line side by side
        // otherwise.
        return loftOf(name, randomLoft(rng, real(rng, 0, 1), seed % 2 == 0).drawn, file());
    });
    addRandom("sweep", sweeps, [&](const std::string& name, unsigned seed) {
        return sweepOf(name, randomSweep(seed, 0.25, 0.25), file());
    });
    addRandom("guided", guided, [&](const std::string& name, unsigned seed) {
        std::mt19937 rng(seed);
        const double wild = real(rng, 0, 0.5);
        return guidedOf(name, randomGuided(rng, wild), true, file());
    });
    addRandom("pointed", toPoints, [&](const std::string& name, unsigned seed) {
        std::mt19937 rng(seed);
        const PointedLoft one = randomPointed(rng, real(rng, 0, 1));
        return pointedOf(name,
                         {one.sections, one.ends, {}, one.between, one.volume, one.start, one.end},
                         file());
    });
    const std::size_t count = all.size();
    std::ofstream(work / "swept.json") << nlohmann::json{{"swept", all}}.dump(2) << "\n";
    return count;
}

/// The @p at th argument as a count, or @p otherwise without one.
std::size_t countOf(int argc, char* argv[], int at, int otherwise) {
    return static_cast<std::size_t>(std::max(argc > at ? std::atoi(argv[at]) : otherwise, 0));
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 10) {
        std::fprintf(stderr,
                     "usage: hz_boolean_cases <work dir> [pairs] [blends] [shells] [drafts] "
                     "[lofts] [sweeps] [guided] [pointed]\n");
        return 2;
    }
    try {
        const fs::path work = fs::absolute(argv[1]);
        const std::size_t pairs = countOf(argc, argv, 2, 100);
        fs::create_directories(work);
        const std::array<std::pair<const char*, BooleanType>, 3> operations = {
            {{"union", BooleanType::Union},
             {"subtract", BooleanType::Subtract},
             {"intersect", BooleanType::Intersect}}};
        std::vector<Case> cases;
        for (unsigned seed = 0; seed < pairs; ++seed) {
            std::mt19937 rng(seed);
            const ShapePair pair = seed % 2 == 0 ? randomPair(rng) : pairOnGrid(rng);
            cases.push_back({(seed % 2 == 0 ? "random-" : "grid-") + std::to_string(seed),
                             pair.a.made(), pair.b.made(), wordsOf(pair.a), wordsOf(pair.b),
                             pair.a.volume(), pair.b.volume()});
        }
        for (Case& bracket : brackets()) cases.push_back(std::move(bracket));
        nlohmann::json all = nlohmann::json::array();
        for (const auto& [name, a, b, aIs, bIs, aVolume, bVolume] : cases) {
            if (a == nullptr || b == nullptr) throw std::runtime_error(name + ": not made");
            write(work / (name + "-a.step"), {a.get()});
            write(work / (name + "-b.step"), {b.get()});
            nlohmann::json results;
            for (const auto& [operation, type] : operations) {
                results[operation] = resultOf(exact::combine(*a, *b, type),
                                              work / (name + "-" + operation + ".step"));
            }
            all.push_back({{"name", name},
                           {"a", {{"file", name + "-a.step"}, {"is", aIs}, {"volume", aVolume}}},
                           {"b", {{"file", name + "-b.step"}, {"is", bIs}, {"volume", bVolume}}},
                           {"results", results}});
        }
        std::ofstream(work / "cases.json") << nlohmann::json{{"pairs", all}}.dump(2) << "\n";
        const std::size_t blends = writeBlends(work, countOf(argc, argv, 3, 500));
        const std::size_t shells = writeShells(work, countOf(argc, argv, 4, 300));
        const std::size_t drafts = writeDrafts(work, countOf(argc, argv, 5, 200));
        const std::size_t swept =
            writeSwept(work, countOf(argc, argv, 6, 150), countOf(argc, argv, 7, 150),
                       countOf(argc, argv, 8, 60), countOf(argc, argv, 9, 100));
        std::printf(
            "wrote %zu pairs, %zu blends, %zu shells, %zu drafts and %zu lofts and sweeps to %s\n",
            cases.size(), blends, shells, drafts, swept, work.string().c_str());
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "hz_boolean_cases: %s\n", e.what());
        return 1;
    }
}
