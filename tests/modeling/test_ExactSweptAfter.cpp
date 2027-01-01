// What comes after a loft or a sweep: shells of all of the catalogue's, looked at place by place,
// and of random ones that once went wrong.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <ostream>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanResults.h"
#include "ExactShapes.h"
#include "ExactShellOracle.h"
#include "ExactSweepCases.h"
#include "ExactSweepRandom.h"
#include "ExactSweptCases.h"
#include "ExactSweptParts.h"
#include "ExactSweptRandom.h"
#include "exactblend/Through.h"
#include "exactboolean/Apart.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace {

using namespace hz::swept_cases;
namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::blend_cases::AskedShell;
using hz::blend_cases::Walls;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
using hz::model::exact::Course;
using hz::model::exact::RefaceResult;
using SolidPtr = std::unique_ptr<topo::Solid>;

/// The flat ends of @p part: the top one alone, or both; the bottom one where it ends at a point.
std::vector<topo::TopologyID> endsOf(const topo::Solid& part, bool isBoth) {
    const auto named = [&](const char* name) {
        std::vector<topo::TopologyID> ends;
        for (const topo::Face& face : part.faces()) {
            if (face.topoId.tag().find(name) != std::string::npos) ends.push_back(face.topoId);
        }
        return ends;
    };
    std::vector<topo::TopologyID> ends = named(isBoth ? "/cap_" : "/cap_top");
    return ends.empty() ? named("/cap_bottom") : ends;
}

/// Hollows @p part with a wall of @p wall and the ends @p open open, and looks at it at @p looks
/// places. Open at both ends, a tube's own two walls come apart.
void expectHollowed(const topo::Solid& part, double wall, std::vector<topo::TopologyID> open,
                    int looks) {
    const AskedShell asked{wall, std::move(open)};
    RefaceResult result = asked.of(part);
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    std::mt19937 rng(1);
    EXPECT_EQ(Walls(part, asked).wrongWith(result, rng, looks), "");
    BooleanResult as;
    as.outcome = result.outcome;
    as.bodies = std::move(result.bodies);
    std::size_t count = 1;
    for (const topo::Face& face : part.faces()) {
        if (asked.open.size() > 1 && face.topoId == asked.open.front()) {
            count += face.innerLoops.size();
        }
    }
    hz::boolean_cases::expectSound(as, count);
}

// ---- The catalogue

/// A curved side to a sharp point: what is within its wall ends in an edge that crosses itself.
const std::string kSharp = "cannot be made: it comes to a sharp point";
/// A dome over an outline that turns inwards: its arms are as thin as you like by the tip.
const std::string kThin = "the wall is too thick for this part";

/// Those that cannot be hollowed, and what is said of them.
const std::map<std::string, std::string> kSolid = {
    {"two bars side by side", "of several bodies"},
    {"a cone that leans", kSharp},
    {"a tip over a rounded plate", kSharp},
    {"a smooth nose", kSharp},
    {"a nose along one arc", kSharp},
    {"a nose between three arcs", kSharp},
    {"a dome over an angle", kThin},
    {"a dome over a channel", kThin},
};

void expectPartHollowed(const SweptPart& one, double size, bool isBoth, int looks) {
    SCOPED_TRACE(one.name + ", size " + std::to_string(size));
    std::string why;
    const SolidPtr part = one.made(why);
    ASSERT_NE(part, nullptr) << why;
    std::vector<topo::TopologyID> open = endsOf(*part, isBoth);
    if (open.empty()) return;  // it goes all the way round
    const auto solid = kSolid.find(one.name);
    if (solid == kSolid.end()) {
        expectHollowed(*part, 0.2 * size, std::move(open), looks);
        return;
    }
    const RefaceResult result = AskedShell{0.2 * size, std::move(open)}.of(*part);
    EXPECT_NE(result.outcome, BooleanOutcome::Made);
    EXPECT_NE(result.reason.find(solid->second), std::string::npos) << result.reason;
}

class ExactSweptShell : public ::testing::TestWithParam<std::size_t> {};

TEST_P(ExactSweptShell, HasAWallOfOneThickness) {
    const std::vector<SweptPart> parts = allParts(1.0);
    expectPartHollowed(parts.at(GetParam()), 1.0, GetParam() % 3 == 0, 12);
}

INSTANTIATE_TEST_SUITE_P(Catalogue, ExactSweptShell,
                         ::testing::Range(std::size_t{0}, allParts(1.0).size()));

class ExactSweptShellAt : public ::testing::TestWithParam<double> {};

TEST_P(ExactSweptShellAt, IsTheSameAtEverySize) {
    for (const SweptPart& one : plainParts(GetParam())) {
        expectPartHollowed(one, GetParam(), true, 6);
    }
}

INSTANTIATE_TEST_SUITE_P(Sizes, ExactSweptShellAt, ::testing::Values(1e-3, 1e5));

/// The corners of a rounded duct lie within the flat sides' planes at its ends alone: how thick its
/// wall is does not matter, down to next to nothing.
TEST(ExactSweptShellTest, ADuctMayHaveAWallOfAnyThickness) {
    const std::vector<SweptPart> parts = allParts(1.0);
    const auto duct = std::find_if(parts.begin(), parts.end(), [](const SweptPart& one) {
        return one.name == "a duct through four rounded rectangles";
    });
    ASSERT_NE(duct, parts.end());
    std::string why;
    const SolidPtr part = duct->made(why);
    ASSERT_NE(part, nullptr) << why;
    for (const double wall : {0.01, 0.05}) {
        SCOPED_TRACE(wall);
        expectHollowed(*part, wall, endsOf(*part, false), 6);
    }
}

// ---- What an inner side is fitted by

/// How many points along u and along v the fit of @p at over [0, 1] x [0, 1] has.
std::pair<std::size_t, std::size_t> fitOf(
    const std::function<geo::SurfacePoint(double, double)>& at) {
    const Course course{0.0, 1.0, {}, {}};
    const auto fit = hz::model::exact::surfaceThrough(at, course, course, 1e-8, 2e-7);
    if (fit == nullptr) return {0, 0};
    std::mt19937 rng(1);
    for (int i = 0; i < 200; ++i) {
        const double u = hz::boolean_cases::real(rng, 0.0, 1.0);
        const double v = hz::boolean_cases::real(rng, 0.0, 1.0);
        EXPECT_LE(fit->evaluate(u, v).distanceTo(at(u, v).point), 1e-8);
    }
    return {fit->controlPoints().size(), fit->controlPoints().front().size()};
}

TEST(ExactSurfaceFit, IsCutFinerWhereItTurnsAndNotAcrossThat) {
    // A wave along u that is straight along v.
    const auto wave = [](double u, double v) {
        const double high = 1.0 + 0.3 * v;
        return geo::SurfacePoint{{u, v, high * std::sin(9.0 * u)},
                                 {1.0, 0.0, 9.0 * high * std::cos(9.0 * u)},
                                 {0.0, 1.0, 0.3 * std::sin(9.0 * u)}};
    };
    const auto [along, across] = fitOf(wave);
    EXPECT_GT(along, 20U);
    EXPECT_LT(across, 8U);
}

TEST(ExactSurfaceFit, IsCutFinerTheWayThatIsOffAndNotTheWayItLeans) {
    // A narrow strip that sways along its length: how far a fit is off along that leans it across,
    // for it is so narrow.
    constexpr double kNarrow = 0.01;
    const auto strip = [](double u, double v) {
        const double sway = std::sin(7.0 * v);
        return geo::SurfacePoint{{kNarrow * u, 5.0 * v, kNarrow * u * u * sway},
                                 {kNarrow, 0.0, 2.0 * kNarrow * u * sway},
                                 {0.0, 5.0, 7.0 * kNarrow * u * u * std::cos(7.0 * v)}};
    };
    const auto [across, along] = fitOf(strip);
    EXPECT_GT(along, 10U);
    EXPECT_GT(across, 0U);
    EXPECT_LT(across, 8U);
}

TEST(ExactCurveFit, HasNoSpanOfNoLengthWhereABendIsAHairFromAnEnd) {
    // A part of a B-spline often ends at one of its knots, but for rounding; and one knot may be
    // told twice.
    constexpr double kHair = 1e-16;
    const auto at = [](double t) { return Vec3(std::cos(t), std::sin(t), t * t); };
    const Course course{0.0, 1.0, {{kHair, 2}, {0.5, 3}, {0.5 + kHair, 2}, {1.0 - kHair, 2}}, {}};
    const auto fit = hz::model::exact::curveThrough(at, course, 1e-9);
    ASSERT_NE(fit, nullptr);
    double last = fit->knots().front();
    for (const double knot : fit->knots()) {
        EXPECT_TRUE(knot == last || knot - last > 1e-6) << last << " to " << knot;
        last = knot;
    }
    const auto along = [&](double u, double v) {
        const Vec3 p = at(u);
        return geo::SurfacePoint{
            {p.x, p.y, p.z + v}, {-std::sin(u), std::cos(u), 2.0 * u}, {0.0, 0.0, 1.0}};
    };
    const Course across{0.0, 1.0, {}, {}};
    EXPECT_NE(hz::model::exact::surfaceThrough(along, course, across, 1e-8, 2e-7), nullptr);
}

TEST(ExactApartTest, ThePartOfASurfaceOverABoxIsNoMoreThanOneTurnOfIt) {
    const geo::Cylinder cylinder(geo::Frame(), 2.0);
    // Rounding may have made it a hair wider than all round.
    const auto round = hz::model::exact::partOver(cylinder, {{0.0, 2 * kPi + 1e-12}, {0.0, 1.0}});
    ASSERT_NE(round, nullptr);
    EXPECT_LE(round->uRange().max - round->uRange().min, 2 * kPi);
    EXPECT_NE(hz::model::exact::partOver(cylinder, {{1.0, 2.0}, {0.0, 1.0}}), nullptr);
    EXPECT_EQ(hz::model::exact::partOver(cylinder, {{1.0, 1.0}, {0.0, 1.0}}), nullptr);
}

// ---- At random, those that once went wrong

struct OnceWrong {
    char kind;  // a loft, a sweep, or one along splines
    unsigned seed;
    double wall;
    bool isBoth;
    const char* what;
};

void PrintTo(const OnceWrong& one, std::ostream* out) {
    *out << one.what << " (" << one.kind << one.seed << ")";
}

class ExactSweptShellOnce : public ::testing::TestWithParam<OnceWrong> {};

TEST_P(ExactSweptShellOnce, IsMade) {
    const OnceWrong& one = GetParam();
    std::string why;
    SolidPtr part;
    if (one.kind == 'l') {
        std::mt19937 rng(one.seed);
        const double wild = hz::boolean_cases::real(rng, 0.0, 1.0);
        const LoftCase drawn = randomLoft(rng, wild).drawn;
        part = hz::model::exact::loft(drawn.sections, drawn.between, "b", &why);
    } else {
        const SweepCase drawn = randomSweep(one.seed, 0.25, one.kind == 'p' ? 0.5 : 0.0);
        part = hz::model::exact::sweep(drawn.profile(), drawn.plane, drawn.path(), "b", &why);
    }
    ASSERT_NE(part, nullptr) << why;
    expectHollowed(*part, one.wall, endsOf(*part, one.isBoth), 12);
}

TEST(ExactSweptShellTest, RoundingDoesNotDecideWhetherAnEdgeIsFound) {
    // By one corner of this one two parts of a crossing end: the edge, and what goes off the other
    // way. Which the corner is nearer to changes with the last digit of the wall.
    const SweepCase drawn = randomSweep(197);
    std::string why;
    const SolidPtr part =
        hz::model::exact::sweep(drawn.profile(), drawn.plane, drawn.path(), "b", &why);
    ASSERT_NE(part, nullptr) << why;
    const std::vector<topo::TopologyID> ends = endsOf(*part, true);
    for (int i = -3; i <= 3; ++i) {
        const auto result = hz::model::exact::shell(*part, 0.083 * (1.0 + i * 1e-14), ends, "s");
        EXPECT_EQ(result.outcome, BooleanOutcome::Made) << i << ": " << result.reason;
    }
}

INSTANTIATE_TEST_SUITE_P(
    Random, ExactSweptShellOnce,
    ::testing::Values(
        OnceWrong{'l', 9, 0.017, true, "a crease that turns from one side to the other"},
        OnceWrong{'l', 65, 0.0389, false, "a corner all but where its smooth edges are"},
        OnceWrong{'l', 281, 0.019, true, "a corner that comes apart into two close together"},
        OnceWrong{'l', 253, 0.0486, true, "a face whose fit is off beside a much longer span"},
        OnceWrong{'s', 197, 0.083, true, "a face to be cut finer one way only"},
        OnceWrong{'s', 313, 0.0271, true, "a rim that runs over its seam a hair past its start"},
        OnceWrong{'p', 210, 0.0497, false, "a corner that comes apart by less than it may be off"},
        OnceWrong{'p', 317, 0.127, false, "a corner on a straight edge, which has no end"}));

}  // namespace
