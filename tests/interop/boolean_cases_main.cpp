// Writes pairs of exact solids and what the exact Boolean makes of them, for
// tools/interop/occt_booleans.py to do the same with OpenCASCADE and compare, and parts with what
// their exact fillets and chamfers are, for tools/interop/occt_blends.py:
//
//   hz_boolean_cases <work dir> [pairs] [blends]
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
#include "ExactShapes.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/MassProperties.h"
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
    return hz::model::Extrude::exact(outline, {at, Vec3::UnitZ, Vec3::UnitX}, Vec3::UnitZ, height,
                                     name);
}

/// A round bar from @p at along @p axis, as a feature called @p name makes it.
SolidPtr bar(const std::string& name, const Vec3& at, const Vec3& axis, double radius,
             double length) {
    const Vec3 across = std::abs(axis.z) > 0.5 ? Vec3::UnitX : Vec3::UnitZ;
    return hz::model::Extrude::exact(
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
    if (!hz::io::StepFormat::save(file.string(), solids)) {
        throw std::runtime_error(file.string() + ": " + hz::io::StepFormat::lastError());
    }
}

/// What came of one Boolean or one blend, its bodies written to @p file.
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
        const auto found = hz::model::MassPropertiesCalculator::computeIdeal(*body);
        if (!found.properties.valid) throw std::runtime_error(found.properties.problem);
        volume += found.properties.volume;
        area += found.properties.surfaceArea;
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
            const auto before = hz::model::MassPropertiesCalculator::computeIdeal(*part);
            write(work / (name + "-part.step"), {part.get()});
            nlohmann::json made = resultOf(result, work / (name + "-blend.step"));
            all.push_back({{"name", name},
                           {"random", true},
                           {"file", name + "-part.step"},
                           {"kind", asked->round ? "fillet" : "chamfer"},
                           {"size", asked->onLeft},
                           {"on", on},
                           {"before", before.properties.volume},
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

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 4) {
        std::fprintf(stderr, "usage: hz_boolean_cases <work dir> [pairs] [blends]\n");
        return 2;
    }
    try {
        const fs::path work = fs::absolute(argv[1]);
        const int pairs = argc > 2 ? std::atoi(argv[2]) : 100;
        const int random = argc > 3 ? std::atoi(argv[3]) : 500;
        fs::create_directories(work);
        const std::array<std::pair<const char*, BooleanType>, 3> operations = {
            {{"union", BooleanType::Union},
             {"subtract", BooleanType::Subtract},
             {"intersect", BooleanType::Intersect}}};
        std::vector<Case> cases;
        for (int seed = 0; seed < pairs; ++seed) {
            std::mt19937 rng(static_cast<unsigned>(seed));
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
        const std::size_t blends = writeBlends(work, static_cast<std::size_t>(std::max(random, 0)));
        std::printf("wrote %zu pairs and %zu blends to %s\n", cases.size(), blends,
                    work.string().c_str());
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "hz_boolean_cases: %s\n", e.what());
        return 1;
    }
}
