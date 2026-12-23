// Writes pairs of exact solids and what the exact Boolean makes of them, for
// tools/interop/occt_booleans.py to do the same with OpenCASCADE and compare:
//
//   hz_boolean_cases <work dir> [pairs]
//
// Half of the pairs are turned and placed at random, half stand on round numbers, flush, touching
// and about one axis as models are. Each is joined, cut and intersected. The solids and the results
// are STEP files in <work dir>, and cases.json says what each is and what Horizon CAD measures. It
// judges nothing: the comparison does.

#include <array>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactShapes.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/Solid.h"

namespace fs = std::filesystem;
namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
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

void write(const fs::path& file, const std::vector<const hz::topo::Solid*>& solids) {
    if (!hz::io::StepFormat::save(file.string(), solids)) {
        throw std::runtime_error(file.string() + ": " + hz::io::StepFormat::lastError());
    }
}

/// What came of one Boolean, its bodies written to @p file.
nlohmann::json resultOf(const exact::BooleanResult& result, const fs::path& file) {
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

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 3) {
        std::fprintf(stderr, "usage: hz_boolean_cases <work dir> [pairs]\n");
        return 2;
    }
    try {
        const fs::path work = fs::absolute(argv[1]);
        const int pairs = argc > 2 ? std::atoi(argv[2]) : 100;
        fs::create_directories(work);
        const std::array<std::pair<const char*, BooleanType>, 3> operations = {
            {{"union", BooleanType::Union},
             {"subtract", BooleanType::Subtract},
             {"intersect", BooleanType::Intersect}}};
        nlohmann::json all = nlohmann::json::array();
        for (int seed = 0; seed < pairs; ++seed) {
            std::mt19937 rng(static_cast<unsigned>(seed));
            const ShapePair pair = seed % 2 == 0 ? randomPair(rng) : pairOnGrid(rng);
            const std::string name = (seed % 2 == 0 ? "random-" : "grid-") + std::to_string(seed);
            const SolidPtr a = pair.a.made();
            const SolidPtr b = pair.b.made();
            if (a == nullptr || b == nullptr) throw std::runtime_error(name + ": not made");
            write(work / (name + "-a.step"), {a.get()});
            write(work / (name + "-b.step"), {b.get()});
            nlohmann::json results;
            for (const auto& [operation, type] : operations) {
                results[operation] = resultOf(exact::combine(*a, *b, type),
                                              work / (name + "-" + operation + ".step"));
            }
            all.push_back({{"name", name},
                           {"a",
                            {{"file", name + "-a.step"},
                             {"is", wordsOf(pair.a)},
                             {"volume", pair.a.volume()}}},
                           {"b",
                            {{"file", name + "-b.step"},
                             {"is", wordsOf(pair.b)},
                             {"volume", pair.b.volume()}}},
                           {"results", results}});
        }
        std::ofstream(work / "cases.json") << nlohmann::json{{"pairs", all}}.dump(2) << "\n";
        std::printf("wrote %d pairs to %s\n", pairs, work.string().c_str());
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "hz_boolean_cases: %s\n", e.what());
        return 1;
    }
}
