// Parts of many features, as a user models them (RandomParts.h), built a feature at a time. Two
// thousand were built with the exact Boolean and with the Boolean on facets it replaced, and
// compared; the ones that came out wrong, and what was wrong, are pinned here, with the first of
// the two thousand as a sample of the rest. Two thousand more had shells and drafts between their
// features.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "RandomParts.h"
#include "horizon/document/Document.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::doc::Document;
using hz::doc::DocumentType;
using hz::random_parts::castPartOf;
using hz::random_parts::partOf;
using hz::random_parts::Step;

/// Adds @p step to @p part, builds it, and takes it out again where it does not build: empty where
/// it built, or has nothing to work on; else why not.
std::string take(Document& part, const Step& step) {
    auto feature = step.make(part);
    if (!feature) return {};
    part.featureTree().addFeature(std::move(feature));
    if (part.rebuildModel()) return {};
    std::string why = part.lastBuildMessage();
    part.featureTree().removeFeature(part.featureTree().featureCount() - 1);
    EXPECT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    return why.empty() ? "it did not say why" : why;
}

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

/// What a step came to that once came out wrong.
struct Once {
    unsigned seed;
    std::size_t step;
    const char* words;  ///< the step's own, so that a changed generator is noticed
    double volume;      ///< the exact part's
    const char* wrong;  ///< what was wrong with it
};
void PrintTo(const Once& once, std::ostream* out) {
    *out << "seed " << once.seed << " step " << once.step << ": " << once.words;
}

class RandomPartOnceWrong : public testing::TestWithParam<Once> {};

TEST_P(RandomPartOnceWrong, IsBuilt) {
    const Once& once = GetParam();
    SCOPED_TRACE(once.wrong);
    const auto steps = partOf(once.seed);
    ASSERT_GT(steps.size(), once.step);
    ASSERT_EQ(steps[once.step].words, once.words);
    Document part;
    part.setType(DocumentType::Part);
    for (std::size_t i = 0; i < once.step; ++i) take(part, steps[i]);
    const std::size_t before = part.featureTree().featureCount();
    ASSERT_EQ(take(part, steps[once.step]), "");
    ASSERT_EQ(part.featureTree().featureCount(), before + 1) << "it had nothing to work on";
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_TRUE(hz::topo::GeometryValidator::isGeometricallyValid(*part.solid()))
        << hz::topo::GeometryValidator::report(*part.solid());
    ASSERT_NE(part.exactSolid(), nullptr) << part.exactNote();
    EXPECT_NE(part.exactMesh(), nullptr) << part.exactNote();
    EXPECT_NEAR(volumeOf(*part.exactSolid()), once.volume, 1e-6 * once.volume);
    // At 32 facets a turn a thin wall between two round faces is a few hundredths out.
    EXPECT_NEAR(volumeOf(*part.solid()), once.volume, 0.02 * once.volume);
}

INSTANTIATE_TEST_SUITE_P(
    Seeds, RandomPartOnceWrong,
    testing::Values(
        Once{839, 3, "keep shared with cone r 54 to 19, 68 high, at (40, 32.5, 5)", 140955.8121,
             "refused: a hole that touches its face's outline where that starts was read as "
             "outside it; then shown from its facets, that face having a cusp"},
        Once{395, 3, "join rod r 3, 34 long along y, from (12.5, -5, 3)", 30666.28865,
             "shown from its facets: a face that comes to a cusp"},
        Once{1782, 6, "hole d 3.43027, type 0, deep 32.9444, at (54.414, -1.70032)", 88425.02143,
             "shown from its facets: a face that comes to a cusp"},
        Once{1712, 2, "hole d 5.37712, type 2, deep 8.51211, at (34.8555, -2.64801)", 140367.9412,
             "shown from its facets: a sliver a drill's tip leaves, one line in (u, v)"},
        Once{531, 3, "hole d 10, type 2, through 19, at (25, 5)", 77272.83697,
             "refused: its facets crossed where two faces leave a curve along one another"},
        Once{1869, 3, "cut ridge r 6 to 11, 16 high, turned 6.28319 rad at (10, 40, 10)",
             45823.24612, "refused: the tip's two arcs of one circle were cut at different points"},
        Once{1051, 6, "join slot 7.5 long, r 4, 18 high, at (2.5, -0, 12)", 17023.62679,
             "refused: the tip's two arcs of one circle were cut at different points"},
        Once{1255, 2, "join rod r 4, 50 long along y, from (15, -5, 11)", 15145.66024,
             "two of its facets crossed"},
        Once{1157, 3, "cut ridge r 4 to 13, 42 high, turned 3.14159 rad at (15, 12.5, -1)",
             86398.41934, "two of its facets, which only touch, were read as crossing"},
        Once{677, 6, "cut box 15 x 5 x 12 at (12.5, 27.5, -1)", 14392.4513,
             "two of its facets crossed"},
        Once{966, 10, "join rod r 6.6968, 23.2204 high, at (110.549, 23.5931, 23.8029)",
             166556.6199, "refused: no seam for a ring cut many times"},
        Once{1326, 6,
             "cut slot 30.31 long, r 4.27409, 47.5452 high, at (50.9069, 22.2975, 16.3326)",
             93181.66636, "refused: no seam for a ring cut many times"},
        Once{884, 7, "combine bodies, joined", 271807.0057,
             "refused: no seam for a ring cut many times"},
        Once{1221, 6, "combine bodies, joined", 68573.17067, "refused: two edges run together"},
        Once{1399, 5, "the part mirrored about x = 20", 22621.15462,
             "refused: two edges run together"},
        Once{7, 7, "join slot 40 long, r 6.5, 24 high, at (-5, 2.5, 10)", 128186.9044,
             "no facets: a round face opened over more than one turn"},
        Once{662, 5, "cut rod r 8.79935, 34.1946 high, at (30.4554, 25.1935, 17.6582)", 32261.76702,
             "no facets: a round face opened over more than one turn"},
        Once{1428, 9, "cut rod r 8.10491, 24.7952 high, at (57.7687, 13.039, 17.1839)", 69065.5023,
             "no facets: a round face opened over more than one turn"},
        Once{1951, 4, "join slot 24 long, r 8.5, 14 high, at (15, 32.5, 13)", 96732.42089,
             "no facets: a round face opened over more than one turn"},
        Once{325, 9, "7 of it round the middle", 112860.0836,
             "no facets: a round face opened over more than one turn"},
        Once{1913, 6, "cut rod r 5, 52 long along x, from (-5, 30, 9)", 127190.469,
             "a facet with no area"},
        Once{733, 7, "2 by 2 of it, 7.5 apart", 64709.74137,
             "refused: rings that cross on top, their curves lost at the crossing"},
        Once{1114, 2, "4 by 2 of it, 10.8224 apart", 43176.35504,
             "refused: rings that cross on top, their curves lost at the crossing"},
        Once{1143, 6, "7 of it round the middle", 9403.624657,
             "refused: rings that cross on top, their curves lost at the crossing"},
        Once{1660, 2, "4 of it along x, 6.33712 apart", 147160.3089,
             "refused: a curve that does not close, at an edge that meets a face at a slant"},
        Once{1661, 3, "8 of it round the middle", 37473.78035,
             "refused: a curve that does not close, at an edge that meets a face at a slant"},
        Once{469, 6, "2 by 3 of it, 5 apart", 33384.62126,
             "refused: a curve that ends inside both faces, at an edge that meets a face at a "
             "slant"},
        Once{1215, 7, "cut rod r 4, 31 long along y, from (10, -5, 16)", 10644.98819,
             "never came to an end"},
        Once{401, 4, "fillet 0.5 of the rim r 5.85 at (15, -0)", 68654.1692,
             "refused: a rim that a side wall cuts, its fillet twisted at the ends"},
        Once{437, 5, "fillet 1 of the rim r 3 at (0, 32.5)", 113151.843,
             "refused: a rim that a side wall cuts, its fillet twisted at the ends"},
        Once{1002, 5, "fillet 0.372879 of the rim r 10.1614 at (0.335794, 48.1743)", 30148.2902,
             "refused: a rim that a side wall cuts, its fillet twisted at the ends"},
        Once{103, 11, "fillet 3 of the upright edge at (60, 0)", 22667.01475,
             "refused: a part that touches itself at a point, welded there by its fillet"},
        Once{661, 7, "fillet 6.5 of the upright edge at (55, 0)", 141323.668,
             "refused: a part that touches itself at a point, welded there by its fillet"},
        Once{1473, 1, "cut rod r 2.5, 100 long along x, from (-5, 37.5, 20)", 91832.85413,
             "measured, drawn and exported without its bore, which touches a side wall"},
        Once{744, 1, "cut ball r 6.92382 at (36.0731, 24.9747, 20.2008)", 30250.05787,
             "not shown exactly: half a ball by a wall, its seam along the wall's curve"},
        Once{500, 1, "cut ball r 4.15428 at (69.5775, 14.6685, 28.6648)", 47473.41006,
             "not shown exactly: half a ball by a wall, its seam along the wall's curve"},
        Once{226, 5, "it mirrored about x = 23.6207", 40381.87077,
             "not shown exactly: half a ball by a wall, its seam along the wall's curve"},
        Once{841, 2, "combine bodies, less the second", 80583.2891,
             "not shown exactly: half a ball by a wall, its seam along the wall's curve"},
        Once{103, 14, "the part mirrored about x = 30", 30155.92108,
             "refused: a hole that just touches the side the two halves share"}),
    [](const testing::TestParamInfo<Once>& once) {
        return "Seed" + std::to_string(once.param.seed) + "Step" + std::to_string(once.param.step);
    });

/// The same of a part with shells and drafts: of its steps, those that it takes.
struct CastOnce {
    unsigned seed;
    std::vector<std::size_t> steps;
    const char* words;  ///< the last one's
    double volume;
    const char* wrong;
};
void PrintTo(const CastOnce& once, std::ostream* out) {
    *out << "seed " << once.seed << ": " << once.words;
}

class CastPartOnceWrong : public testing::TestWithParam<CastOnce> {};

TEST_P(CastPartOnceWrong, IsBuilt) {
    const CastOnce& once = GetParam();
    SCOPED_TRACE(once.wrong);
    const auto steps = castPartOf(once.seed);
    ASSERT_GT(steps.size(), once.steps.back());
    ASSERT_EQ(steps[once.steps.back()].words, once.words);
    Document part;
    part.setType(DocumentType::Part);
    for (const std::size_t step : once.steps) ASSERT_EQ(take(part, steps[step]), "") << step;
    ASSERT_EQ(part.featureTree().featureCount(), once.steps.size());
    ASSERT_NE(part.exactSolid(), nullptr);
    EXPECT_NEAR(volumeOf(*part.exactSolid()), once.volume, 1e-7 * once.volume);
    EXPECT_NEAR(volumeOf(*part.solid()), once.volume, 0.01 * once.volume);
}

INSTANTIATE_TEST_SUITE_P(
    Seeds, CastPartOnceWrong,
    testing::Values(CastOnce{549,
                             {0, 1, 3, 8, 9},
                             "draft 2 degrees, pulled down, from z = 38",
                             54317.263914,
                             "no facets: a hole's rim at a slant, its end taken for its start"},
                    CastOnce{285,
                             {0, 3, 7, 12},
                             "draft 1 degrees, pulled up, from z = 13",
                             17777.773901,
                             "no facets: a hole's rim at a slant, its end taken for its start"},
                    CastOnce{206,
                             {0, 1, 2, 3, 5},
                             "draft 3.98215 degrees, pulled up, from z = 7.55469",
                             37367.145982,
                             "a facet of five corners a hair less flat than one may be"},
                    CastOnce{1674,
                             {0, 3, 4, 6, 13, 15, 17},
                             "draft 1.68239 degrees, pulled down, from z = 21.5482",
                             96368.678220,
                             "its facets crossed: cutting them finer was given up too soon"}),
    [](const testing::TestParamInfo<CastOnce>& once) {
        return "Seed" + std::to_string(once.param.seed);
    });

/// Whether @p why is one of the reasons a join, a cut, a hole or a copy is refused by design.
bool isByDesign(const std::string& why) {
    constexpr std::array<const char*, 4> kReasons{
        "the bodies do not overlap", "must be shallower than the hole",
        "cannot be repeated: only a feature that adds or cuts material can be",
        "cannot be mirrored: only a feature that adds or cuts material can be"};
    for (const char* reason : kReasons) {
        if (why.find(reason) != std::string::npos) return true;
    }
    return false;
}

class RandomPartSample : public testing::TestWithParam<std::pair<unsigned, unsigned>> {};

// Every feature builds, or says why it cannot by design, except a fillet, a chamfer or a shell,
// whose size may not fit; the facets it leaves are a sound solid that measures as its exact form
// does.
TEST_P(RandomPartSample, BuildsAFeatureAtATime) {
    const auto [first, last] = GetParam();
    for (unsigned seed = first; seed <= last; ++seed) {
        Document part;
        part.setType(DocumentType::Part);
        std::size_t at = 0;
        for (const Step& step : partOf(seed)) {
            SCOPED_TRACE("seed " + std::to_string(seed) + " step " + std::to_string(at++) + ": " +
                         step.words);
            const std::string why = take(part, step);
            if (!step.finishes) {
                EXPECT_TRUE(why.empty() || isByDesign(why)) << why;
            }
            ASSERT_NE(part.solid(), nullptr);
            EXPECT_TRUE(part.solid()->isValid());
            EXPECT_TRUE(hz::topo::GeometryValidator::isGeometricallyValid(*part.solid()))
                << hz::topo::GeometryValidator::report(*part.solid());
            if (part.exactSolid() == nullptr) continue;
            const double exact = volumeOf(*part.exactSolid());
            EXPECT_NEAR(volumeOf(*part.solid()), exact, 0.05 * exact);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(Seeds, RandomPartSample,
                         testing::Values(std::pair{1U, 13U}, std::pair{15U, 27U},
                                         std::pair{28U, 40U}, std::pair{41U, 50U}),
                         [](const testing::TestParamInfo<std::pair<unsigned, unsigned>>& seeds) {
                             return std::to_string(seeds.param.first) + "To" +
                                    std::to_string(seeds.param.second);
                         });

// With shells and drafts as well, each of which may find no place on the part it is given: it says
// so, and what is built stays exact all the way.
class CastPartSample : public testing::TestWithParam<std::pair<unsigned, unsigned>> {};

TEST_P(CastPartSample, StaysExact) {
    const auto [first, last] = GetParam();
    for (unsigned seed = first; seed <= last; ++seed) {
        Document part;
        part.setType(DocumentType::Part);
        std::size_t at = 0;
        for (const Step& step : castPartOf(seed)) {
            SCOPED_TRACE("seed " + std::to_string(seed) + " step " + std::to_string(at++) + ": " +
                         step.words);
            const std::string why = take(part, step);
            if (!step.finishes) {
                EXPECT_TRUE(why.empty() || isByDesign(why)) << why;
            }
            EXPECT_EQ(why.find("cut into facets"), std::string::npos) << why;
            EXPECT_EQ(why.find("not a valid solid"), std::string::npos) << why;
            ASSERT_NE(part.solid(), nullptr);
            EXPECT_TRUE(part.solid()->isValid());
            ASSERT_NE(part.exactSolid(), nullptr);
            const double exact = volumeOf(*part.exactSolid());
            EXPECT_NEAR(volumeOf(*part.solid()), exact, 0.05 * exact);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(Seeds, CastPartSample,
                         testing::Values(std::pair{1U, 5U}, std::pair{6U, 10U}, std::pair{21U, 25U},
                                         std::pair{26U, 30U}),
                         [](const testing::TestParamInfo<std::pair<unsigned, unsigned>>& seeds) {
                             return std::to_string(seeds.param.first) + "To" +
                                    std::to_string(seeds.param.second);
                         });

}  // namespace
