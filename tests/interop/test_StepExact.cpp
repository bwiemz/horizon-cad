// Exact Booleans on bodies of other systems' making (exact kernel, stage 5): every body of the
// corpus that is read exact is drilled through its middle, and cut in half by a plane. Its edges
// stand off its faces by far more than those of a body made here, which is where an exact Boolean
// is likeliest to go wrong or to refuse.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <memory>
#include <set>
#include <string>
#include <tuple>

#include "Corpus.h"
#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "horizon/fileio/StepFormat.h"

using hz::interop::CorpusEntry;
using hz::math::Vec3;
using hz::model::BooleanType;
namespace exact = hz::model::exact;
using namespace hz::boolean_cases;

namespace {

/// The part of its volume a body of another system's may be off by beside what the integration
/// estimates: its edges may stand off its faces by all but the resolution (6e-5 of 6.5e-5 mm in the
/// moon buggy) and say nothing of it, so that where it is cut its faces close a little differently.
constexpr double kWithinResolution = 1e-8;

/// What is refused, and why: each with a part of the reason it gives.
struct Refused {
    const char* file;
    std::size_t body;  ///< from 1, as read
    const char* cut;
    const char* reason;
};
constexpr Refused kRefused[] = {
    // Four solids in the file, read as one part. One stands on the floor of another, disc on disc,
    // where the drill goes through both, and a Boolean takes bodies that do not meet one another.
    {"kicad_kicon2019_pcb.step", 1, "drilled", "two edges run together"},
};

/// The axis along which @p size is least (@p least) or greatest.
std::size_t axisOf(const Vec3& size, bool least) {
    const std::array<double, 3> along{size.x, size.y, size.z};
    const auto found = least ? std::min_element(along.begin(), along.end())
                             : std::max_element(along.begin(), along.end());
    return static_cast<std::size_t>(found - along.begin());
}

std::array<Vec3, 3> axes() {
    return {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1)};
}

/// A drill through the middle of the box from @p lo to @p hi, along its shortest side and a fifth
/// as wide as the next.
SolidPtr drillThrough(const Vec3& lo, const Vec3& hi) {
    const Vec3 size = hi - lo;
    const Vec3 middle = (lo + hi) * 0.5;
    const std::size_t along = axisOf(size, true);
    const Vec3 way = axes()[along];
    const Vec3 across = axes()[(along + 1) % 3];
    const Vec3 other = axes()[(along + 2) % 3];
    const double radius = 0.1 * std::min(size.dot(across), size.dot(other));
    const Vec3 reach = way * (0.6 * size.dot(way));
    return renamed(rod(middle - reach, middle + reach, radius, across), "drill");
}

/// A block round the lower half of that box, along its longest side.
SolidPtr lowerHalf(const Vec3& lo, const Vec3& hi) {
    const Vec3 size = hi - lo;
    const Vec3 way = axes()[axisOf(size, false)];
    const Vec3 past = size * 0.1;
    return renamed(block(lo - past, hi + past - way * way.dot(size * 0.5 + past)), "half");
}

}  // namespace

class StepExact : public ::testing::TestWithParam<CorpusEntry> {};

TEST_P(StepExact, EveryImportCanBeDrilled) {
    const CorpusEntry& entry = GetParam();
    hz::io::StepReadOptions options;
    options.unknownLengthUnit = entry.unitIfUnnamed;
    const auto bodies = hz::io::StepFormat::load((hz::interop::corpusDir() / entry.file).string(),
                                                 nullptr, nullptr, options);
    // A part placed more than once is tried where it is first.
    std::set<std::tuple<std::size_t, long long, long long>> tried;
    std::size_t number = 0;
    for (const auto& body : bodies) {
        ++number;
        const bool isExact =
            std::all_of(body->faces().begin(), body->faces().end(),
                        [](const hz::topo::Face& face) { return face.exactSurface != nullptr; });
        if (!isExact) continue;
        SCOPED_TRACE("body " + std::to_string(number));
        const Measure whole = measure(*body);
        if (!tried
                 .emplace(body->faceCount(), std::llround(whole.volume * 1e3),
                          std::llround(whole.area * 1e3))
                 .second) {
            continue;
        }
        const auto box = exact::boundsOf(*body);
        ASSERT_TRUE(box.isValid());
        for (const char* cut : {"drilled", "halved"}) {
            SCOPED_TRACE(cut);
            const SolidPtr tool = cut == std::string("drilled") ? drillThrough(box.min(), box.max())
                                                                : lowerHalf(box.min(), box.max());
            const auto less = exact::combine(*body, *tool, BooleanType::Subtract);
            const auto common = exact::combine(*body, *tool, BooleanType::Intersect);
            const auto known =
                std::find_if(std::begin(kRefused), std::end(kRefused), [&](const Refused& r) {
                    return r.file == entry.file && r.body == number && r.cut == std::string(cut);
                });
            if (known != std::end(kRefused)) {
                for (const auto* result : {&less, &common}) {
                    EXPECT_EQ(result->outcome, BooleanOutcome::Refused)
                        << "it is made now: take it off kRefused";
                    EXPECT_NE(result->reason.find(known->reason), std::string::npos)
                        << result->reason;
                }
                continue;
            }
            // What is left and what is taken are the whole of it.
            double sum = 0.0;
            double error = whole.error;
            for (const auto* result : {&less, &common}) {
                if (result->outcome == BooleanOutcome::Empty) continue;
                expectSound(*result, result->bodies.size());
                const Measure part = measure(*result);
                sum += part.volume;
                error = std::max(error, part.error);
            }
            EXPECT_NEAR(sum, whole.volume, (kWithinResolution + error) * whole.volume);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(Corpus, StepExact, ::testing::ValuesIn(hz::interop::corpus()),
                         hz::interop::testName);
