// The exact Boolean over thousands of random pairs of solids, against closed forms: what each point
// is in, how the volumes add up, that every body is sound. Then how it stands scale, distance,
// threads, a cancel and its limits, and that facets come to the same.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanOracle.h"
#include "ExactBooleanResults.h"
#include "ExactShapes.h"
#include "StepTestText.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Units.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define HZ_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
#define HZ_SANITIZED 1
#endif
#endif
#ifndef HZ_SANITIZED
#define HZ_SANITIZED 0
#endif

using namespace hz::boolean_cases;
using hz::geo::Frame;
using hz::math::Vec3;
using hz::model::BooleanType;
namespace exact = hz::model::exact;

namespace {

#ifdef NDEBUG
constexpr bool kOptimised = HZ_SANITIZED == 0;
#else
constexpr bool kOptimised = false;
#endif

constexpr std::array<BooleanType, 3> kAll = {BooleanType::Union, BooleanType::Subtract,
                                             BooleanType::Intersect};

/// @p text without its digits, and without where: refusals of one kind are one.
std::string kindOf(std::string text) {
    text = text.substr(0, text.find(", near ("));
    std::replace_if(
        text.begin(), text.end(), [](char c) { return c >= '0' && c <= '9'; }, '#');
    return text;
}

/// What came of so many operations: what was refused, and of what kind.
struct Tally {
    int operations = 0;
    int refused = 0;
    std::map<std::string, int> kinds;

    std::string text() const {
        std::ostringstream out;
        out << refused << " of " << operations << " refused";
        for (const auto& [kind, count] : kinds) out << "\n  " << count << ": " << kind;
        return out.str();
    }
};

/// The three Booleans of @p pair, each asked about @p points points about each solid against their
/// closed forms, and their volumes to add up to within @p within of the solids' and what they are
/// estimated to be off by.
void check(const ShapePair& pair, std::mt19937& rng, Tally& tally, int points,
           double within = 1e-9) {
    const SolidPtr a = renamed(pair.a.made(), "a");
    const SolidPtr b = renamed(pair.b.made(), "b");
    const auto tolerance = toleranceOf(*a, *b);
    std::array<double, 3> volume{};
    double error = 0.0;
    bool all = true;
    for (std::size_t k = 0; k < kAll.size(); ++k) {
        SCOPED_TRACE(k);
        ++tally.operations;
        const BooleanResult result = exact::combine(*a, *b, kAll[k]);
        if (result.outcome == BooleanOutcome::Refused) {
            EXPECT_NE(result.reason, "");
            ++tally.refused;
            ++tally.kinds[kindOf(result.reason)];
            all = false;
            continue;
        }
        if (result.outcome == BooleanOutcome::Made) {
            expectSound(result, result.bodies.size());
        } else {
            EXPECT_EQ(result.outcome, BooleanOutcome::Empty) << result.reason;
        }
        const Recipe recipe{pair.a, {{kAll[k], pair.b}}};
        EXPECT_EQ(disagreement(recipe, result.bodies, tolerance, rng, points), "");
        const Measure found = measure(result);
        volume[k] = found.volume;
        error = std::max(error, found.error);
    }
    if (!all) return;
    const double one = pair.a.volume();
    const double both = one + pair.b.volume();
    const double most = (within + 4.0 * error) * both;
    EXPECT_NEAR(volume[0] + volume[2], both, most);
    EXPECT_NEAR(volume[1] + volume[2], one, most);
}

/// Several blocks of pairs, for them to be run beside one another.
class ExactBooleanRobustBlocks : public ::testing::TestWithParam<int> {
protected:
    static constexpr int kBlocks = 10;
    static constexpr int kPairs = kOptimised ? 300 : HZ_SANITIZED != 0 ? 6 : 20;  ///< in each

    /// Expects no more than @p in of every 1,000 operations refused, of them all.
    static void expectFew(const Tally& tally, int in) {
        RecordProperty("refused", tally.refused);
        // One block is a tenth of the pairs: it may hold most of what they are allowed.
        EXPECT_LE(tally.refused * 1000, 5 * in * tally.operations) << tally.text();
    }
};

TEST_P(ExactBooleanRobustBlocks, TheSameVolumesEitherWay) {
    Tally tally;
    for (int seed = GetParam() * 300; seed < GetParam() * 300 + kPairs; ++seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(static_cast<unsigned>(seed));
        check(randomPair(rng), rng, tally, 50);
    }
    expectFew(tally, 1);
}

TEST_P(ExactBooleanRobustBlocks, OnRoundNumbers) {
    Tally tally;
    for (int seed = GetParam() * 300; seed < GetParam() * 300 + kPairs; ++seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(static_cast<unsigned>(seed));
        // Every other one turned, so that no round number stays one to the last bit.
        const Frame f = seed % 2 == 0 ? Frame{} : randomFrame(rng, 0.0);
        check(pairOnGrid(rng, f), rng, tally, 50);
    }
    expectFew(tally, 5);
}

INSTANTIATE_TEST_SUITE_P(Seeds, ExactBooleanRobustBlocks, ::testing::Range(0, 10));

}  // namespace

TEST(ExactBooleanRobust, NearlyFlush) {
    // The grid's pairs, one of the two moved some tolerances off it any way: every kind of face
    // nearly flush with, nearly touching or nearly round every other.
    Tally tally;
    constexpr std::array<double, 10> kOff = {0.3, 0.9,  1.5,  2.5,   4.0,
                                             7.0, 12.0, 30.0, 100.0, 1000.0};
    for (int seed = 0; seed < (kOptimised ? 600 : 40); ++seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(static_cast<unsigned>(seed));
        const Vec3 by = randomDirection(rng) * (kOff[static_cast<std::size_t>(seed) % 10] * 1e-6);
        // Within the tolerance they are flush: what is between them is no volume of the result's.
        check(pairOnGrid(rng, {}, 1.0, by), rng, tally, 20, 2e-5);
    }
    // What is thinner than can be told is refused, with the reason.
    RecordProperty("refused", tally.refused);
    EXPECT_LE(tally.refused * 100, 6 * tally.operations) << tally.text();
}

TEST(ExactBooleanRobust, ScalesAndFarFromTheOrigin) {
    const int pairs = kOptimised ? 100 : 4;
    for (const double size : {1e-3, 1e-2, 100.0, 1e5}) {
        Tally tally;
        for (int seed = 0; seed < pairs; ++seed) {
            SCOPED_TRACE(::testing::Message() << "size " << size << ", seed " << seed);
            std::mt19937 rng(static_cast<unsigned>(seed));
            check(randomPair(rng, size), rng, tally, 20);
            check(pairOnGrid(rng, {}, size), rng, tally, 20);
        }
        EXPECT_EQ(tally.refused, 0) << tally.text();
    }
    // A thousand kilometres off, in millimetres: six digits are left of the sixteen.
    Tally tally;
    for (int seed = 0; seed < pairs; ++seed) {
        SCOPED_TRACE(::testing::Message() << "far off, seed " << seed);
        std::mt19937 rng(static_cast<unsigned>(seed));
        const Vec3 from = randomDirection(rng) * 1e6;
        check(randomPair(rng, 1.0, from), rng, tally, 20);
        Frame f;
        f.origin = from;
        check(pairOnGrid(rng, f), rng, tally, 20);
    }
    EXPECT_LE(tally.refused * 100, tally.operations) << tally.text();
}

TEST(ExactBooleanRobust, WideRoundFacesDoNotCrossThemselves) {
    // Two rods square to each other, each cut out of the other's side: the side's outline comes
    // near itself, and how near was measured by one tolerance for the turn and the height, too
    // wide for one of them by the radius.
    for (const double size : {1e-3, 1.0, 100.0, 1e3, 1e4, 1e5}) {
        SCOPED_TRACE(size);
        const ShapePair pair = {{Shape::Kind::Cylinder,
                                 Frame::fromAxis(Vec3(4, 2, 0) * size, {0, 0, 1}, {1, 0, 0}),
                                 2.0 * size,
                                 0.0,
                                 4.0 * size,
                                 {}},
                                {Shape::Kind::Cylinder,
                                 Frame::fromAxis(Vec3(2, 0, 3) * size, {0, 1, 0}, {1, 0, 0}),
                                 3.0 * size,
                                 0.0,
                                 3.0 * size,
                                 {}}};
        std::mt19937 rng(1);
        Tally tally;
        check(pair, rng, tally, 50);
        EXPECT_EQ(tally.refused, 0) << tally.text();
    }
}

TEST(ExactBooleanRobust, AHoleThatTouchesTheBorderOfItsPart) {
    // A ring's patch that a rod's side goes through, in two, where the rod's end touches the
    // border between them: which of the two holds the hole was asked of the one place it shares
    // with both.
    const ShapePair pair = {
        {Shape::Kind::Cylinder,
         Frame::fromAxis({3, 1, 2}, {1, 0, 0}, {0, 0, 1}),
         2.0,
         0.0,
         3.0,
         {}},
        {Shape::Kind::Torus, Frame::fromAxis({4, 0, 1}, {0, 0, 1}, {0, -1, 0}), 2.0, 1.0, 0.0, {}}};
    std::mt19937 rng(5837);
    Tally tally;
    check(pair, rng, tally, 200);
    EXPECT_EQ(tally.refused, 0) << tally.text();
}

namespace {

/// All there is to a result, to the last digit.
std::string inFull(const BooleanResult& result) {
    std::ostringstream out;
    out << std::hexfloat << static_cast<int>(result.outcome) << ' ' << result.reason << '\n';
    for (const auto& body : result.bodies) {
        for (const auto& v : body->vertices()) {
            out << v.topoId.tag() << ' ' << v.point.x << ' ' << v.point.y << ' ' << v.point.z << ' '
                << v.tolerance << '\n';
        }
        for (const auto& e : body->edges()) {
            const Vec3 p = e.exactCurve->evaluate(0.5 * (e.curveStart + e.curveEnd));
            out << e.topoId.tag() << ' ' << e.curveStart << ' ' << e.curveEnd << ' ' << p.x << ' '
                << p.y << ' ' << p.z << ' ' << e.tolerance << '\n';
        }
        for (const auto& f : body->faces()) {
            out << f.topoId.tag() << ' ' << f.reversed << ' ' << f.innerLoops.size() << '\n';
        }
    }
    return out.str();
}

std::vector<ShapePair> somePairs(int count) {
    std::vector<ShapePair> pairs;
    for (int seed = 0; seed < count; ++seed) {
        std::mt19937 rng(static_cast<unsigned>(seed));
        pairs.push_back(seed % 2 == 0 ? randomPair(rng) : pairOnGrid(rng));
    }
    return pairs;
}

}  // namespace

TEST(ExactBooleanRobust, SameInputsSameResult) {
    for (const ShapePair& pair : somePairs(kOptimised ? 60 : 12)) {
        const SolidPtr a = renamed(pair.a.made(), "a");
        const SolidPtr b = renamed(pair.b.made(), "b");
        const SolidPtr c = renamed(pair.a.made(), "a");  // at another address
        const SolidPtr d = renamed(pair.b.made(), "b");
        for (const BooleanType type : kAll) {
            EXPECT_EQ(inFull(exact::combine(*a, *b, type)), inFull(exact::combine(*c, *d, type)));
        }
    }
}

TEST(ExactBooleanRobust, ConcurrentCallsAgree) {
    // The same solids, read by eight threads at once.
    std::vector<std::pair<SolidPtr, SolidPtr>> solids;
    std::vector<std::string> alone;
    for (const ShapePair& pair : somePairs(kOptimised ? 24 : 6)) {
        solids.emplace_back(renamed(pair.a.made(), "a"), renamed(pair.b.made(), "b"));
        for (const BooleanType type : kAll) {
            alone.push_back(
                inFull(exact::combine(*solids.back().first, *solids.back().second, type)));
        }
    }
    std::vector<std::vector<std::string>> together(8);
    std::vector<std::thread> threads;
    threads.reserve(together.size());
    for (std::vector<std::string>& found : together) {
        threads.emplace_back([&solids, &found] {
            for (const auto& [a, b] : solids) {
                for (const BooleanType type : kAll) {
                    found.push_back(inFull(exact::combine(*a, *b, type)));
                }
            }
        });
    }
    for (std::thread& thread : threads) thread.join();
    for (const std::vector<std::string>& found : together) EXPECT_EQ(found, alone);
}

namespace {

/// A plate, and @p across by as many pins through it as one tool.
std::pair<SolidPtr, SolidPtr> plateAndPins(int across) {
    std::vector<SolidPtr> pins;
    for (int i = 0; i < across; ++i) {
        for (int j = 0; j < across; ++j) {
            pins.push_back(renamed(pin(Vec3(4 * i + 2, 4 * j + 2, -1), 1.0, 4.0),
                                   "p" + std::to_string(i * across + j)));
        }
    }
    return {renamed(block({0, 0, 0}, {4.0 * across, 4.0 * across, 2}), "plate"),
            exact::gather(pins)};
}

}  // namespace

TEST(ExactBooleanRobust, StopsWhenCancelled) {
    // Cancelled at one moment after another, all through it.
    const auto [plate, pins] = plateAndPins(kOptimised ? 30 : 8);
    using Clock = std::chrono::steady_clock;
    const auto first = Clock::now();
    ASSERT_EQ(exact::combine(*plate, *pins, BooleanType::Subtract).outcome, BooleanOutcome::Made);
    // The least it has taken: on a busy machine the first can take several times as long as those
    // after it, and most moments would come when they are done.
    Clock::duration whole = Clock::now() - first;
    int stopped = 0;
    for (int moment = 0; moment < 12; ++moment) {
        SCOPED_TRACE(moment);
        double least = 1e9;
        // The best of a few: a machine with other work to do adds its own.
        for (int turn = 0; turn < 3; ++turn) {
            std::atomic<bool> cancelled{false};
            Clock::time_point at;
            std::thread user([&] {
                std::this_thread::sleep_for(whole * moment / 16);
                at = Clock::now();
                cancelled = true;
            });
            BooleanResult result;
            const Clock::time_point began = Clock::now();
            {
                const hz::model::BooleanCancellation scope(&cancelled);
                result = exact::combine(*plate, *pins, BooleanType::Subtract);
            }
            const Clock::time_point ended = Clock::now();
            user.join();
            if (result.outcome != BooleanOutcome::Cancelled) {  // it was done first
                whole = std::min(whole, ended - began);
                continue;
            }
            ++stopped;
            EXPECT_EQ(result.reason, "cancelled");
            EXPECT_TRUE(result.bodies.empty());
            least = std::min(least, std::chrono::duration<double>(ended - at).count());
        }
        if (kOptimised && least < 1e9) {
            EXPECT_LT(least, 0.05);
        }
    }
    EXPECT_GT(stopped, 12);
    // Nothing of it is left behind.
    EXPECT_EQ(exact::combine(*plate, *pins, BooleanType::Subtract).outcome, BooleanOutcome::Made);
}

TEST(ExactBooleanRobust, StopsAtItsLimits) {
    const auto [plate, pins] = plateAndPins(6);
    const auto why = [&plate = plate, &pins = pins] {
        const BooleanResult result = exact::combine(*plate, *pins, BooleanType::Subtract);
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        return result.reason;
    };
    // What it takes, by a series that has room for it.
    std::size_t work = 0;
    {
        const hz::model::BooleanSeries series;
        EXPECT_EQ(exact::combine(*plate, *pins, BooleanType::Subtract).outcome,
                  BooleanOutcome::Made);
        work = series.work();
        EXPECT_GT(work, 0U);
    }
    for (const double part : {0.001, 0.5, 0.99}) {
        SCOPED_TRACE(part);
        const hz::model::BooleanWorkLimits limits(
            static_cast<std::size_t>(part * static_cast<double>(work)), 0);
        EXPECT_EQ(why(), "combining them would take far longer than any part needs");
    }
    {
        const hz::model::BooleanWorkLimits limits(work, 0);
        EXPECT_EQ(exact::combine(*plate, *pins, BooleanType::Subtract).outcome,
                  BooleanOutcome::Made);
    }
    // Two of them in a series with room for one and a half.
    const hz::model::BooleanSeries series(work + work / 2);
    EXPECT_EQ(exact::combine(*plate, *pins, BooleanType::Subtract).outcome, BooleanOutcome::Made);
    EXPECT_EQ(why(), "combining them all would take far longer than any part needs");
}

namespace {

/// What the flat faces of @p solid enclose, whatever surfaces they stand for.
double facetedVolume(const hz::topo::Solid& solid) {
    double six = 0.0;
    for (const hz::topo::Face& face : solid.faces()) {
        const Vec3 from = face.outerLoop->halfEdge->origin->point;
        const auto add = [&](const hz::topo::Wire* loop) {
            const hz::topo::HalfEdge* h = loop->halfEdge;
            do {
                six += from.dot(h->origin->point.cross(h->next->origin->point));
                h = h->next;
            } while (h != loop->halfEdge);
        };
        add(face.outerLoop);
        for (const hz::topo::Wire* loop : face.innerLoops) add(loop);
    }
    return six / 6.0;
}

}  // namespace

TEST(ExactBooleanRobust, FacetsConvergeToIt) {
    // The faceted Boolean of the same two solids comes to the same volume as its facets are cut
    // finer: about a sixteenth as far off for four times as many round a turn.
    using Kind = Shape::Kind;
    std::mt19937 rng(5);
    const Shape box{Kind::Box, randomFrame(rng, 1.0), 6, 7, 8, {}};
    const auto over = [&](const Vec3& at, const Vec3& axis) {
        const Frame& f = box.frame;
        const auto turned = [&f](const Vec3& v) { return f.x * v.x + f.y * v.y + f.z * v.z; };
        return Frame::fromAxis(pointOf(f, at), turned(axis), turned({axis.y, axis.z, axis.x}));
    };
    // Each over an edge or a corner of the box, none through and through.
    const std::array<Shape, 4> rounds = {
        {{Kind::Cylinder, over({5, 6, -1}, {1, 1, 4}), 2.5, 0, 7, {}},
         {Kind::Cone, over({5, 6, -1}, {1, 1, 4}), 3.0, 1.0, 7, {}},
         {Kind::Sphere, over({5, 6, 7}, {1, 2, 3}), 3.0, 0, 0, {}},
         {Kind::Torus, over({5, 6, 4}, {1, 2, 3}), 3.0, 1.0, 0, {}}}};
    for (const Shape& round : rounds) {
        SCOPED_TRACE(static_cast<int>(round.kind));
        const bool twice = round.kind == Kind::Sphere || round.kind == Kind::Torus;
        const SolidPtr a = renamed(box.made(), "a");
        const SolidPtr b = renamed(round.made(), "b");
        for (const BooleanType type : kAll) {
            SCOPED_TRACE(static_cast<int>(type));
            const BooleanResult result = exact::combine(*a, *b, type);
            ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
            const double volume = measure(result).volume;
            double last = 0.0;
            const std::vector<int> counts =
                kOptimised ? std::vector<int>{32, 128, 512} : std::vector<int>{16, 64};
            for (const int segments : counts) {
                // Curved both ways, 512 round a turn are over a hundred thousand facets: the
                // faceted Boolean refuses them.
                if (segments == 512 && twice) break;
                hz::model::FacetResolution resolution;
                resolution.segmentsPerTurn = segments;
                const auto one = hz::model::facetExact(*a, resolution);
                const auto two = hz::model::facetExact(*b, resolution);
                ASSERT_NE(one.solid, nullptr) << one.error;
                ASSERT_NE(two.solid, nullptr) << two.error;
                std::string why;
                const SolidPtr faceted = hz::model::BooleanOp::execute(
                    *one.solid, *two.solid, type, &why, hz::model::NamingScheme::Stable);
                ASSERT_NE(faceted, nullptr) << why;
                const double off = std::abs(facetedVolume(*faceted) - volume);
                RecordProperty("off" + std::to_string(segments), std::to_string(off / volume));
                EXPECT_GT(off, 0.0);
                EXPECT_LT(off, 40.0 / (segments * segments) * round.volume()) << segments;
                if (last > 0.0) {
                    EXPECT_LT(off, last / 8.0) << segments;
                }
                last = off;
            }
        }
    }
}

// An edge of another system's may stand off its faces by far more than the resolution. A cut
// through it ends at the edge on every face that comes to it, and says so of its corners: here a
// band's upper rim, a tilted circle that is not quite on the cylinder.
TEST(ExactBooleanRobust, ACutThroughALooseEdgeEndsAtIt) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    for (const double tilt : {8e-4, 2e-3}) {
        SCOPED_TRACE(tilt);
        const auto read = hz::io::StepFormat::fromString(
            hz::step_text::bandWithATiltedRim(tilt, 0.27, 6.06), nullptr, nullptr, inMillimetres);
        ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
        const hz::topo::Solid& band = *read[0];
        const double resolution = hz::topo::exactTolerance(band).linear;
        double loosest = 0.0;
        for (const auto& edge : band.edges()) loosest = std::max(loosest, edge.tolerance);
        ASSERT_GT(loosest, 5.0 * resolution);
        const Measure whole = measure(band);
        constexpr int kCuts = 20;
        for (int i = 0; i < kCuts; ++i) {
            SCOPED_TRACE(i);
            const double turn = 2.0 * kPi * i / kCuts + 0.013;
            const Vec3 way(std::cos(turn), std::sin(turn), 0);
            const Vec3 across(-way.y, way.x, 0);
            const SolidPtr half = renamed(
                exact::makeBox(
                    Frame::fromAxis(way * 0.3 - across * 3.0 - Vec3(0, 0, 3), {0, 0, 1}, way), 6, 6,
                    6),
                "half");
            const auto less = exact::combine(band, *half, BooleanType::Subtract);
            const auto common = exact::combine(band, *half, BooleanType::Intersect);
            expectSound(less, 1);
            expectSound(common, 1);
            const Measure left = measure(less);
            const Measure taken = measure(common);
            const double error = std::max({whole.error, left.error, taken.error});
            EXPECT_NEAR(left.volume + taken.volume, whole.volume, (kFitted + error) * whole.volume);
        }
    }
}
