#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <numbers>
#include <vector>

#include "../Solids.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/Solid.h"

using namespace hz::model;
using hz::math::Vec3;

// ---------------------------------------------------------------------------
// Volume / area / centroid — exact for a box (planar faces)
// ---------------------------------------------------------------------------

TEST(MassPropertiesTest, BoxVolumeAndArea) {
    auto box = hz::test::makeBox(2.0, 3.0, 4.0);  // [0,2]x[0,3]x[0,4]
    auto mp = MassPropertiesCalculator::compute(*box);
    ASSERT_TRUE(mp.valid);
    EXPECT_NEAR(mp.volume, 24.0, 1e-6);                              // 2*3*4
    EXPECT_NEAR(mp.surfaceArea, 2 * (2 * 3 + 3 * 4 + 2 * 4), 1e-6);  // 52
    EXPECT_NEAR(mp.centerOfMass.x, 1.0, 1e-6);
    EXPECT_NEAR(mp.centerOfMass.y, 1.5, 1e-6);
    EXPECT_NEAR(mp.centerOfMass.z, 2.0, 1e-6);
}

TEST(MassPropertiesTest, VolumeInvariantUnderTranslation) {
    const auto box = hz::test::moved(*hz::test::makeBox(2.0, 2.0, 2.0), Vec3(100, -50, 30));
    auto mp = MassPropertiesCalculator::compute(*box);
    ASSERT_TRUE(mp.valid);
    EXPECT_NEAR(mp.volume, 8.0, 1e-6);
    EXPECT_NEAR(mp.centerOfMass.x, 101.0, 1e-6);
    EXPECT_NEAR(mp.centerOfMass.y, -49.0, 1e-6);
    EXPECT_NEAR(mp.centerOfMass.z, 31.0, 1e-6);
}

// ---------------------------------------------------------------------------
// Inertia tensor — closed form for a solid box about its center
//   Ixx = m(h²+d²)/12, etc.
// ---------------------------------------------------------------------------

TEST(MassPropertiesTest, BoxInertiaTensor) {
    const double w = 2.0, h = 4.0, d = 6.0;
    auto box = hz::test::makeBox(w, h, d);
    auto mp = MassPropertiesCalculator::compute(*box);  // unit density → mass = volume
    ASSERT_TRUE(mp.valid);
    const double m = mp.volume;  // density 1
    EXPECT_NEAR(mp.inertia.at(0, 0), m * (h * h + d * d) / 12.0, 1e-4);
    EXPECT_NEAR(mp.inertia.at(1, 1), m * (w * w + d * d) / 12.0, 1e-4);
    EXPECT_NEAR(mp.inertia.at(2, 2), m * (w * w + h * h) / 12.0, 1e-4);
    // Products of inertia vanish for a box aligned to its centroidal axes.
    EXPECT_NEAR(mp.inertia.at(0, 1), 0.0, 1e-6);
    EXPECT_NEAR(mp.inertia.at(1, 2), 0.0, 1e-6);
    EXPECT_NEAR(mp.inertia.at(0, 2), 0.0, 1e-6);
}

// ---------------------------------------------------------------------------
// Material / mass
// ---------------------------------------------------------------------------

TEST(MassPropertiesTest, MaterialScalesMass) {
    auto box = hz::test::makeBox(1.0, 1.0, 1.0);  // volume 1
    Material steel = Material::steel();
    auto mp = MassPropertiesCalculator::compute(*box, &steel);
    ASSERT_TRUE(mp.valid);
    EXPECT_NEAR(mp.density, 7850.0, 1e-9);
    EXPECT_NEAR(mp.mass, 7850.0, 1e-6);  // density * volume
    // Inertia scales with density too.
    auto unit = MassPropertiesCalculator::compute(*box);
    EXPECT_NEAR(mp.inertia.at(0, 0), 7850.0 * unit.inertia.at(0, 0), 1e-3);
}

TEST(MassPropertiesTest, PresetDensities) {
    EXPECT_NEAR(Material::steel().density, 7850.0, 1e-9);
    EXPECT_NEAR(Material::aluminum().density, 2700.0, 1e-9);
    EXPECT_NEAR(Material::titanium().density, 4500.0, 1e-9);
    EXPECT_NEAR(Material::absPlastic().density, 1050.0, 1e-9);
}

// ---------------------------------------------------------------------------
// Curved primitive: on its true faces
// ---------------------------------------------------------------------------

TEST(MassPropertiesTest, ACylinderIsRound) {
    const auto cyl = hz::test::makeCylinder(5.0, 10.0);
    ASSERT_NE(cyl, nullptr);
    const auto mp = MassPropertiesCalculator::compute(*cyl);
    ASSERT_TRUE(mp.valid) << mp.problem;
    EXPECT_NEAR((mp.centerOfMass - Vec3(0, 0, 5)).length(), 0.0, 1e-9);
    const double pi = std::numbers::pi;
    EXPECT_NEAR(mp.volume, pi * 250.0, 1e-9 * pi * 250.0);
    EXPECT_NEAR(mp.surfaceArea, pi * 150.0, 1e-9 * pi * 150.0);
    EXPECT_NEAR(mp.inertia.at(2, 2), mp.volume * 12.5, 1e-8 * mp.volume * 12.5);
    EXPECT_LE(mp.estimatedError, 1e-10);
    EXPECT_EQ(mp.note, "");
}

// The caps of a U-channel are non-convex. Fanned from their first corner,
// the fan's triangles overlap and their unsigned areas added up to more than
// the cap: the surface area came out high.
TEST(MassPropertiesTest, NonConvexFacesHaveTheirTrueArea) {
    const std::vector<hz::math::Vec2> u = {{0, 0}, {10, 0}, {10, 10}, {8, 10},
                                           {8, 2}, {2, 2},  {2, 10},  {0, 10}};
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile;
    for (size_t i = 0; i < u.size(); ++i) {
        profile.push_back(std::make_shared<hz::draft::DraftLine>(u[i], u[(i + 1) % u.size()]));
    }
    auto channel =
        hz::model::exact::extrude(profile, hz::draft::SketchPlane{}, Vec3(0, 0, 1), 3.0, "channel");
    ASSERT_NE(channel, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*channel);
    // Cap: 100 - 6 x 8 = 52; perimeter 56.
    EXPECT_NEAR(props.volume, 52.0 * 3.0, 1e-9);
    EXPECT_NEAR(props.surfaceArea, 2.0 * 52.0 + 56.0 * 3.0, 1e-9);
}
