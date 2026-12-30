// Mass properties of solids with exact faces (stage 2 of the exact kernel). Each face's share of
// the volume, its moments and the area is integrated on its own surface, over its own region in
// (u, v), by the divergence theorem and then Green's theorem along its pcurves: a solid bounded by
// closed-form surfaces measures as its closed forms, to 1e-9, and no mesh is made for it. A face
// that cannot be integrated leaves the solid's mass not valid, and says why.

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactMass.h"
#include "PoleSolids.h"
#include "StepTestText.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::io::StepFormat;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::IdealMassProperties;
using hz::model::MassProperties;
using hz::model::MassPropertiesCalculator;

constexpr double kPi = std::numbers::pi;

/// These files name no length unit, as hand-written ones often do: read in millimetres.
hz::io::StepReadOptions inMillimetres() {
    hz::io::StepReadOptions options;
    options.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    return options;
}

/// The one solid @p text holds, as the reader makes it; null (and a failure) when it holds none.
std::unique_ptr<topo::Solid> readOne(const std::string& text) {
    auto solids = StepFormat::fromString(text, nullptr, nullptr, inMillimetres());
    EXPECT_EQ(solids.size(), 1u) << StepFormat::lastError();
    if (solids.size() != 1) return nullptr;
    return std::move(solids.front());
}

void expectRelative(double actual, double expected, double relative, const std::string& what) {
    EXPECT_NEAR(actual, expected, relative * std::abs(expected)) << what;
}

/// The live face of @p solid tagged @p tag; null when there is none.
topo::Face* faceTagged(topo::Solid& solid, const std::string& tag) {
    for (auto& f : solid.faces()) {
        if (f.alive && f.topoId.tag() == tag) return &f;
    }
    return nullptr;
}

/// The solid's volume and area as computeIdeal gives them agree with compute()'s, which is
/// exact: no refinement, nothing extrapolated.
void expectIdealIsTheSame(const topo::Solid& solid, const MassProperties& props) {
    const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(solid);
    EXPECT_TRUE(ideal.properties.valid) << ideal.properties.problem;
    EXPECT_DOUBLE_EQ(ideal.properties.volume, props.volume);
    EXPECT_DOUBLE_EQ(ideal.properties.surfaceArea, props.surfaceArea);
    EXPECT_TRUE(ideal.onIdealSurfaces);
    EXPECT_TRUE(ideal.withinTolerance);
    EXPECT_LE(ideal.estimatedError, 1e-9);
    EXPECT_GT(ideal.refinement, 1) << "the mass dialog says what was estimated";
}

/// A straight pcurve from @p a to @p b that wiggles a millionth across its course 100,000 times:
/// a boundary whose integral no number of subdivisions within the budget settles.
class Wiggle : public geo::Curve2D {
public:
    Wiggle(const Vec2& a, const Vec2& b) : a_(a), b_(b) {
        const Vec2 d = b - a;
        across_ = Vec2(-d.y, d.x) * (1e-6 / d.length());
    }
    Vec2 evaluate(double t) const override {
        return a_ + (b_ - a_) * t + across_ * std::sin(kWaves * t);
    }
    Vec2 derivative(double t, int order) const override {
        if (order == 1) return (b_ - a_) + across_ * (kWaves * std::cos(kWaves * t));
        return across_ * (-kWaves * kWaves * std::sin(kWaves * t));
    }
    double tMin() const override { return 0.0; }
    double tMax() const override { return 1.0; }
    bool isClosed() const override { return false; }

private:
    static constexpr double kWaves = 2.0 * kPi * 1e5;
    Vec2 a_;
    Vec2 b_;
    Vec2 across_;
};

}  // namespace

// Volume, area, centre and inertia, on a tilted axis away from the origin, within 1e-9 of the
// closed forms.
TEST(ExactMass, ACylinderIsExact) {
    const Vec3 axis = Vec3{1, 2, 2} * (1.0 / 3.0);
    const geo::Frame frame = geo::Frame::fromAxis({3, -2, 7}, axis, {0, 0, 1});
    const double r = 5.0;
    const double h = 10.0;
    const auto cyl = hz::model::exact::makeCylinder(frame, r, h);
    ASSERT_NE(cyl, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*cyl);
    ASSERT_TRUE(props.valid) << props.problem;
    EXPECT_TRUE(props.problem.empty());

    const double volume = kPi * r * r * h;
    expectRelative(props.volume, volume, 1e-9, "its volume");
    expectRelative(props.surfaceArea, 2.0 * kPi * r * h + 2.0 * kPi * r * r, 1e-9, "its area");
    const Vec3 centre = frame.origin + axis * (h / 2.0);
    EXPECT_NEAR((props.centerOfMass - centre).length(), 0.0, 1e-9 * centre.length());

    // About its centre: m r^2 / 2 about its axis, m (3 r^2 + h^2) / 12 across it.
    const double along = volume * r * r / 2.0;
    const double across = volume * (3.0 * r * r + h * h) / 12.0;
    const double a[3] = {axis.x, axis.y, axis.z};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double expected = (i == j ? across : 0.0) + (along - across) * a[i] * a[j];
            EXPECT_NEAR(props.inertia.at(i, j), expected, 1e-9 * across) << i << ", " << j;
        }
    }
    expectIdealIsTheSame(*cyl, props);
}

TEST(ExactMass, APlateWithAHoleIsExact) {
    const auto plate = hz::model::exact::makePlateWithHole({0, 0, 0}, {40, 40, 10}, {20, 20}, 5.0);
    ASSERT_NE(plate, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*plate);
    ASSERT_TRUE(props.valid) << props.problem;
    expectRelative(props.volume, 40.0 * 40.0 * 10.0 - kPi * 25.0 * 10.0, 1e-9, "its volume");
    expectRelative(props.surfaceArea,
                   2.0 * (40.0 * 40.0 - kPi * 25.0) + 4.0 * 40.0 * 10.0 + 2.0 * kPi * 5.0 * 10.0,
                   1e-9, "its area");
    EXPECT_NEAR((props.centerOfMass - Vec3{20, 20, 5}).length(), 0.0, 1e-9 * 30.0);
    expectIdealIsTheSame(*plate, props);
}

// Its top is bounded by more edges than any face's boundary was once cut into to integrate it, and
// it had no volume.
TEST(ExactMass, APlateWithThousandsOfHolesIsExact) {
    constexpr int kAcross = 70;
    constexpr double kSide = 3.0 * kAcross;
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile;
    profile.reserve(4 + kAcross * kAcross);
    const Vec2 corners[] = {{0, 0}, {kSide, 0}, {kSide, kSide}, {0, kSide}};
    for (int k = 0; k < 4; ++k) {
        profile.push_back(std::make_shared<hz::draft::DraftLine>(corners[k], corners[(k + 1) % 4]));
    }
    for (int i = 0; i < kAcross; ++i) {
        for (int j = 0; j < kAcross; ++j) {
            profile.push_back(
                std::make_shared<hz::draft::DraftCircle>(Vec2(3 * i + 1.5, 3 * j + 1.5), 1.0));
        }
    }
    std::string why;
    const auto plate = hz::model::Extrude::exact(profile, hz::draft::SketchPlane(), Vec3(0, 0, 1),
                                                 2.0, "plate", &why);
    ASSERT_NE(plate, nullptr) << why;
    const MassProperties props = MassPropertiesCalculator::compute(*plate);
    ASSERT_TRUE(props.valid) << props.problem;
    const double top = kSide * kSide - kAcross * kAcross * kPi;
    expectRelative(props.volume, 2.0 * top, 1e-9, "its volume");
    expectRelative(props.surfaceArea,
                   2.0 * top + 2.0 * (4.0 * kSide + kAcross * kAcross * 2.0 * kPi), 1e-9,
                   "its area");
}

// As the reader makes them from a file: a sphere, its one face bounded by a seam from pole to pole
// and back; a torus, by two seams; a frustum's side, by its rims and a seam.
TEST(ExactMass, ImportedSphereTorusAndFrustumAreExact) {
    struct Case {
        const char* what;
        std::string text;
        double volume;
        double area;
    };
    const Case cases[] = {
        {"the sphere", hz::step_text::sphere(), 4.0 / 3.0 * kPi * 1.5 * 1.5 * 1.5,
         4.0 * kPi * 1.5 * 1.5},
        {"the torus", hz::step_text::torus(), 2.0 * kPi * kPi * 4.0 * 1.0 * 1.0,
         4.0 * kPi * kPi * 4.0 * 1.0},
        {"the frustum", hz::step_text::frustum(), kPi * 2.0 / 3.0 * (4.0 + 2.0 + 1.0),
         kPi * 3.0 * std::sqrt(5.0) + kPi * 4.0 + kPi},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto solid = readOne(c.text);
        ASSERT_NE(solid, nullptr);
        const MassProperties props = MassPropertiesCalculator::compute(*solid);
        ASSERT_TRUE(props.valid) << props.problem;
        expectRelative(props.volume, c.volume, 1e-9, "its volume");
        expectRelative(props.surfaceArea, c.area, 1e-9, "its area");
        expectIdealIsTheSame(*solid, props);
    }
}

// A cone's side comes to its apex, a point where its pcurves run along the line the apex is in
// (u, v): a degenerate stretch of the boundary, and integrated as one.
TEST(ExactMass, AConeToItsApexIsExact) {
    const auto cone = readOne(hz::step_text::cone());
    ASSERT_NE(cone, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*cone);
    ASSERT_TRUE(props.valid) << props.problem;
    expectRelative(props.volume, kPi * 4.0 * 3.0 / 3.0, 1e-9, "its volume");
    expectRelative(props.surfaceArea, kPi * 4.0 + kPi * 2.0 * std::sqrt(13.0), 1e-9, "its area");
    EXPECT_NEAR((props.centerOfMass - Vec3{0, 0, 0.75}).length(), 0.0, 1e-9);
}

// Faces that meet at a pole between two meridians and nothing else: a sphere's sector (a quarter
// and three quarters of a turn), the same with its sphere's seam inside the lune and its pcurves
// either side of it (once "its outer loop runs against its sense"), a ball cut in two along two
// meridians, and a cone's sector to its apex. Volume, area and centre within 1e-9 of the closed
// forms: a ball's wedge of angle a has its centre on its bisector 3 pi r sin(a / 2) / (8 a) from
// the axis; a cone's, r sin(a / 2) / a from it and three quarters of the way up from its apex.
TEST(ExactMass, FacesMeetingAtPolesBetweenMeridiansAreExact) {
    const geo::Frame frame =
        geo::Frame::fromAxis({3, -2, 7}, Vec3{1, 2, 2} * (1.0 / 3.0), {0, 0, 1});
    const double r = 3.0;
    for (const double angle : {0.5 * kPi, 1.5 * kPi}) {
        SCOPED_TRACE(angle);
        const Vec3 bisector = frame.x * std::cos(angle / 2.0) + frame.y * std::sin(angle / 2.0);
        const Vec3 centre =
            frame.origin + bisector * (3.0 * kPi * r * std::sin(angle / 2.0) / (8.0 * angle));
        for (const auto& lune : {hz::model::exact::makeSphereSector(frame, r, angle),
                                 hz::pole_solids::luneAcrossTheSeam(frame, r, angle)}) {
            ASSERT_NE(lune, nullptr);
            const MassProperties props = MassPropertiesCalculator::compute(*lune);
            ASSERT_TRUE(props.valid) << props.problem;
            expectRelative(props.volume, 2.0 / 3.0 * angle * r * r * r, 1e-9, "its volume");
            expectRelative(props.surfaceArea, 2.0 * angle * r * r + kPi * r * r, 1e-9, "its area");
            EXPECT_NEAR((props.centerOfMass - centre).length(), 0.0, 1e-9 * r);
        }
        const auto ball = hz::pole_solids::ballSplitByMeridians(frame, r, angle);
        const MassProperties whole = MassPropertiesCalculator::compute(*ball);
        ASSERT_TRUE(whole.valid) << whole.problem;
        expectRelative(whole.volume, 4.0 / 3.0 * kPi * r * r * r, 1e-9, "the ball's volume");
        expectRelative(whole.surfaceArea, 4.0 * kPi * r * r, 1e-9, "the ball's area");
        EXPECT_NEAR((whole.centerOfMass - frame.origin).length(), 0.0, 1e-9 * r);

        const double h = 4.0;
        const double cr = 2.0;
        const auto sector = hz::pole_solids::coneSector(frame, cr, h, angle);
        const MassProperties cone = MassPropertiesCalculator::compute(*sector);
        ASSERT_TRUE(cone.valid) << cone.problem;
        expectRelative(cone.volume, angle * cr * cr * h / 6.0, 1e-9, "the cone sector's volume");
        const double slant = std::hypot(cr, h);
        expectRelative(cone.surfaceArea, angle * cr * slant / 2.0 + angle * cr * cr / 2.0 + cr * h,
                       1e-9, "the cone sector's area");
        const Vec3 coneCentre =
            frame.origin + frame.z * (0.75 * h) + bisector * (cr * std::sin(angle / 2.0) / angle);
        EXPECT_NEAR((cone.centerOfMass - coneCentre).length(), 0.0, 1e-9 * h);
    }
}

// A mirror image turns every face round (Pattern::transformed reverses its loops and its faces'
// sense): it measures the same, positive, and its centre is mirrored.
TEST(ExactMass, AMirroredCylinderIsPositive) {
    const auto cyl =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({1, 2, 3}, {0, 0, 1}), 5.0, 10.0);
    ASSERT_NE(cyl, nullptr);
    const double volume = kPi * 25.0 * 10.0;
    for (const hz::math::Mat4& m :
         {hz::math::Mat4::scale({-1, 1, 1}), hz::math::Mat4::reflection({0, 0, 0}, {0, 1, 0})}) {
        const auto mirrored = hz::model::Pattern::transformed(*cyl, m);
        ASSERT_NE(mirrored, nullptr);
        const MassProperties props = MassPropertiesCalculator::compute(*mirrored);
        ASSERT_TRUE(props.valid) << props.problem;
        expectRelative(props.volume, volume, 1e-9, "its volume, positive");
        const Vec3 centre = m.transformPoint({1, 2, 8});
        EXPECT_NEAR((props.centerOfMass - centre).length(), 0.0, 1e-9 * centre.length());
        // Positive face by face, not by the solid's sign being normalised: each face's outward
        // normal (its surface's, turned where it is reversed) points out of the cylinder.
        for (const auto& f : mirrored->faces()) {
            const topo::HalfEdge* h = f.outerLoop->halfEdge;
            const Vec2 uv = h->pcurve->evaluate(0.5 * (h->pcurveStart + h->pcurveEnd));
            const auto d = f.exactSurface->derivatives(uv.x, uv.y);
            const Vec3 outward = d.du.cross(d.dv) * (f.reversed ? -1.0 : 1.0);
            EXPECT_GT(outward.normalized().dot((d.point - centre).normalized()), 0.1)
                << f.topoId.tag() << " faces into the mirror image";
        }
    }
}

// Review Focus 4: a block with a ball-shaped void (BREP_WITH_VOIDS), the void's face facing into
// it. The ball's volume subtracts, and the total is positive.
TEST(ExactMass, AVoidSubtracts) {
    const auto block = readOne(hz::step_text::blockWithABall());
    ASSERT_NE(block, nullptr);
    ASSERT_EQ(block->shells().size(), 2u);
    const MassProperties props = MassPropertiesCalculator::compute(*block);
    ASSERT_TRUE(props.valid) << props.problem;
    expectRelative(props.volume, 64.0 - 4.0 / 3.0 * kPi, 1e-9, "the block less the ball");
    expectRelative(props.surfaceArea, 96.0 + 4.0 * kPi, 1e-9, "both shells' area");
    EXPECT_NEAR((props.centerOfMass - Vec3{2, 2, 2}).length(), 0.0, 1e-9 * 4.0);
}

// A cylinder whose side is a B_SPLINE_SURFACE (a rational circle swept along z), read as that
// B-spline: integrated on it, it is the cylinder to 1e-9.
TEST(ExactMass, ARationalSplineCylinderIsExact) {
    const auto cyl = readOne(hz::step_text::splineCylinder());
    ASSERT_NE(cyl, nullptr);
    int splines = 0;
    for (const auto& f : cyl->faces()) {
        if (f.exactSurface && f.exactSurface->kind() == geo::SurfaceKind::Nurbs) ++splines;
    }
    ASSERT_EQ(splines, 1);
    const MassProperties props = MassPropertiesCalculator::compute(*cyl);
    ASSERT_TRUE(props.valid) << props.problem;
    expectRelative(props.volume, 2.0 * kPi, 1e-9, "its volume");
    expectRelative(props.surfaceArea, 6.0 * kPi, 1e-9, "its area");
    EXPECT_NEAR((props.centerOfMass - Vec3{0, 0, 1}).length(), 0.0, 1e-9);
    expectIdealIsTheSame(*cyl, props);
}

/// block(false) with its plane of number @p which (from 0) a B-spline surface over the control
/// points @p rows, of knots 0 and 1 alone; with @p weights, one a row, rational.
std::string blockWithASpline(int which, const std::vector<std::vector<Vec3>>& rows,
                             const std::vector<double>& weights = {}) {
    std::string text = hz::step_text::block(false);
    std::size_t plane = 0;
    for (int k = 0; k <= which; ++k) plane = text.find("= PLANE(", plane + 1);
    const std::size_t from = text.rfind('#', plane);
    const std::string id = text.substr(from, plane - from);
    std::string points;
    std::string net;
    std::string weighed;
    int next = 900;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        net += i == 0 ? "(" : ",(";
        weighed += i == 0 ? "(" : ",(";
        for (std::size_t j = 0; j < rows[i].size(); ++j) {
            const Vec3& p = rows[i][j];
            points += "#" + std::to_string(next) + " = CARTESIAN_POINT('',(" +
                      hz::step_text::real(p.x) + "," + hz::step_text::real(p.y) + "," +
                      hz::step_text::real(p.z) + "));\n";
            net += (j == 0 ? "#" : ",#") + std::to_string(next++);
            if (!weights.empty()) {
                weighed += (j == 0 ? "" : ",") + hz::step_text::real(weights[i]);
            }
        }
        net += ")";
        weighed += ")";
    }
    const auto degrees = std::to_string(rows.size() - 1) + "," + std::to_string(rows[0].size() - 1);
    const auto ends = "(" + std::to_string(rows.size()) + "," + std::to_string(rows.size()) +
                      "),(" + std::to_string(rows[0].size()) + "," +
                      std::to_string(rows[0].size()) + "),(0.,1.),(0.,1.),.UNSPECIFIED.)";
    const std::string surface =
        weights.empty() ? "B_SPLINE_SURFACE_WITH_KNOTS(''," + degrees + ",(" + net +
                              "),.UNSPECIFIED.,.F.,.F.,.F.," + ends
                        : "( BOUNDED_SURFACE() B_SPLINE_SURFACE(" + degrees + ",(" + net +
                              "),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS(" + ends +
                              " GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE((" +
                              weighed + ")) REPRESENTATION_ITEM('') SURFACE() )";
    return text.replace(from, text.find(";\n", plane) - from, points + id + "= " + surface);
}

// A block one of whose flat sides is a rational B-spline whose weights grow along it: the same
// points at another pace, however uneven, so the same block. Across it the integrands are
// quotients, which no rule of so many points integrates: once, weights of 1 to 10 left the volume
// out by 0.03 %, and of 1 to 100 by 14 %, with an estimate of 1e-14.
TEST(ExactMass, ARationalPatchIsExactHoweverUnevenItsWeights) {
    for (const double weight : {1.0, 2.0, 10.0, 100.0, 1e4}) {
        SCOPED_TRACE(weight);
        const auto solid = readOne(
            blockWithASpline(5, {{{4, 0, 0}, {4, 0, 4}}, {{4, 4, 0}, {4, 4, 4}}}, {1.0, weight}));
        ASSERT_NE(solid, nullptr) << StepFormat::lastError();
        const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*solid);
        ASSERT_TRUE(ideal.properties.valid) << ideal.properties.problem;
        EXPECT_TRUE(ideal.withinTolerance);
        expectRelative(ideal.properties.volume, 64.0, 1e-10, "its volume");
        expectRelative(ideal.properties.surfaceArea, 96.0, 1e-10, "its area");
        EXPECT_NEAR((ideal.properties.centerOfMass - Vec3{2, 2, 2}).length(), 0.0, 1e-9);
    }
}

// A block whose top is a dome, z = 4 + 9 h u (1 - u) v (1 - v) over x = 4 u, y = 4 v: 4 h more
// than the block, and an area that has no closed form, found here by Gauss's rule on parts of it.
TEST(ExactMass, ADomesAreaIsWithinItsEstimateHoweverSteep) {
    const double node = std::sqrt(0.6);
    for (const double h : {1.0, 5.0, 20.0, 100.0}) {
        SCOPED_TRACE(h);
        std::vector<std::vector<Vec3>> rows(4, std::vector<Vec3>(4));
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                const bool inside = i % 3 != 0 && j % 3 != 0;
                rows[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = {
                    4.0 * i / 3.0, 4.0 * j / 3.0, inside ? 4.0 + h : 4.0};
            }
        }
        const auto solid = readOne(blockWithASpline(1, rows));
        ASSERT_NE(solid, nullptr) << StepFormat::lastError();
        const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*solid);
        ASSERT_TRUE(ideal.properties.valid) << ideal.properties.problem;
        EXPECT_TRUE(ideal.withinTolerance);
        expectRelative(ideal.properties.volume, 64.0 + 4.0 * h, 1e-10, "its volume");
        constexpr int kParts = 400;
        double dome = 0.0;
        for (int i = 0; i < 3 * kParts; ++i) {
            const double u = (i / 3 + 0.5 + 0.5 * node * (i % 3 - 1)) / kParts;
            for (int j = 0; j < 3 * kParts; ++j) {
                const double v = (j / 3 + 0.5 + 0.5 * node * (j % 3 - 1)) / kParts;
                const double weight = (i % 3 == 1 ? 8.0 : 5.0) * (j % 3 == 1 ? 8.0 : 5.0) / 324.0;
                const double alongX = 2.25 * h * (1.0 - 2.0 * u) * v * (1.0 - v);
                const double alongY = 2.25 * h * (1.0 - 2.0 * v) * u * (1.0 - u);
                dome += weight * std::sqrt(1.0 + alongX * alongX + alongY * alongY);
            }
        }
        dome *= 16.0 / kParts / kParts;
        expectRelative(ideal.properties.surfaceArea, 80.0 + dome, 1e-10, "its area");
    }
}

// An hourglass, its side one face of a cone that goes through its tip, between a rim on either
// side of it: the radius turns at the tip, and the area with it.
TEST(ExactMass, AConeThroughItsTipHasTheAreaOfBothSides) {
    for (const auto& [above, below] : {std::pair{2.0, 1.0}, std::pair{3.0, 3.0}}) {
        SCOPED_TRACE(above);
        hz::step_text::Data d;
        const auto ref = hz::step_text::Data::ref;
        const auto real = hz::step_text::real;
        const Vec3 up{0, 0, 1};
        const Vec3 x{1, 0, 0};
        const int cone = d.add("CONICAL_SURFACE(''," + ref(d.placement(up, up, x)) + ",1.," +
                               real(kPi / 4) + ")");
        const int over = d.placement(up * above, up, x);
        const int under = d.placement(up * -below, up, x);
        const int top = d.point({above, 0, above});
        const int foot = d.point({-below, 0, -below});
        const int topVertex = d.add("VERTEX_POINT(''," + ref(top) + ")");
        const int footVertex = d.add("VERTEX_POINT(''," + ref(foot) + ")");
        const auto edge = [&](int from, int to, int curve) {
            return d.add("EDGE_CURVE(''," + ref(from) + "," + ref(to) + "," + ref(curve) + ",.T.)");
        };
        const int upper =
            edge(topVertex, topVertex, d.add("CIRCLE(''," + ref(over) + "," + real(above) + ")"));
        const int lower = edge(footVertex, footVertex,
                               d.add("CIRCLE(''," + ref(under) + "," + real(below) + ")"));
        const int along = d.direction(Vec3{1, 0, 1}.normalized());
        const int vector = d.add("VECTOR(''," + ref(along) + ",1.)");
        const int seam =
            edge(footVertex, topVertex, d.add("LINE(''," + ref(foot) + "," + ref(vector) + ")"));
        const int side = d.face({{lower, true}, {seam, true}, {upper, false}, {seam, false}}, cone);
        const int lid = d.face({{upper, true}}, d.add("PLANE(''," + ref(over) + ")"));
        const int base = d.face({{lower, false}}, d.add("PLANE(''," + ref(under) + ")"), false);
        const int shell =
            d.add("CLOSED_SHELL('',(" + ref(side) + "," + ref(lid) + "," + ref(base) + "))");
        d.add("MANIFOLD_SOLID_BREP('hourglass'," + ref(shell) + ")");
        const auto solid = readOne(hz::step_text::stepFile(d.text));
        ASSERT_NE(solid, nullptr) << StepFormat::lastError();
        const MassProperties props = MassPropertiesCalculator::compute(*solid);
        ASSERT_TRUE(props.valid) << props.problem;
        const double squares = above * above + below * below;
        expectRelative(props.volume, kPi / 3.0 * (above * above * above + below * below * below),
                       1e-10, "its volume");
        expectRelative(props.surfaceArea, kPi * squares * (1.0 + std::sqrt(2.0)), 1e-10,
                       "its area");
    }
}

// An exact face whose boundary has lost a pcurve cannot be integrated: the solid's mass is not
// valid and says which face and why. It is never measured some other way (a mesh, its corners).
TEST(ExactMass, AFaceItCannotIntegrateGivesWhy) {
    auto cyl =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
    ASSERT_NE(cyl, nullptr);
    topo::Face* side = faceTagged(*cyl, "cylinder/side");
    ASSERT_NE(side, nullptr);
    side->outerLoop->halfEdge->pcurve = nullptr;

    const MassProperties props = MassPropertiesCalculator::compute(*cyl);
    EXPECT_FALSE(props.valid);
    EXPECT_EQ(props.volume, 0.0);
    EXPECT_NE(props.problem.find("cylinder/side"), std::string::npos) << props.problem;
    EXPECT_NE(props.problem.find("pcurve"), std::string::npos) << props.problem;

    const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*cyl);
    EXPECT_FALSE(ideal.properties.valid);
    EXPECT_EQ(ideal.properties.problem, props.problem);
    EXPECT_FALSE(ideal.onIdealSurfaces);
    EXPECT_FALSE(ideal.withinTolerance);
}

// A face whose surface gives no finite point (a radius that is not a number) says so.
TEST(ExactMass, ASurfaceThatIsNotFiniteGivesWhy) {
    auto cyl =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
    ASSERT_NE(cyl, nullptr);
    topo::Face* side = faceTagged(*cyl, "cylinder/side");
    ASSERT_NE(side, nullptr);
    side->exactSurface =
        std::make_shared<geo::Cylinder>(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), std::nan(""));

    const MassProperties props = MassPropertiesCalculator::compute(*cyl);
    EXPECT_FALSE(props.valid);
    EXPECT_NE(props.problem.find("cylinder/side"), std::string::npos) << props.problem;
    EXPECT_NE(props.problem.find("not finite"), std::string::npos) << props.problem;
}

// A boundary that wiggles faster than any subdivision within the budget can follow is not
// integrated to a guess: the mass is not valid, and says the face's integral did not settle.
TEST(ExactMass, ABoundaryThatWillNotSettleGivesWhy) {
    auto block = hz::model::exact::makeBlock({0, 0, 0}, {2, 3, 4});
    ASSERT_NE(block, nullptr);
    topo::Face* top = faceTagged(*block, "box/top");
    ASSERT_NE(top, nullptr);
    topo::HalfEdge* h = top->outerLoop->halfEdge;
    const Vec2 a = h->pcurve->evaluate(h->pcurveStart);
    const Vec2 b = h->pcurve->evaluate(h->pcurveEnd);
    h->pcurve = std::make_shared<Wiggle>(a, b);
    h->pcurveStart = 0.0;
    h->pcurveEnd = 1.0;

    const MassProperties props = MassPropertiesCalculator::compute(*block);
    EXPECT_FALSE(props.valid);
    EXPECT_NE(props.problem.find("box/top"), std::string::npos) << props.problem;
    EXPECT_NE(props.problem.find("did not settle"), std::string::npos) << props.problem;
}

namespace {

/// makeBlock's block with its top face (z = 4, u along x from 0 to 2, v along y from 0 to 3, as
/// its plane is parametrised) on a flat B-spline patch of the same parameters, of degree 1 and
/// cut into @p spansU along u and @p spansV along v: the same face, its pcurves unchanged, with
/// that many knots.
std::unique_ptr<topo::Solid> blockWithAKnottedTop(int spansU, int spansV) {
    auto block = hz::model::exact::makeBlock({0, 0, 0}, {2, 3, 4});
    topo::Face* top = faceTagged(*block, "box/top");
    if (top == nullptr) return nullptr;
    const auto knots = [](int spans, double length) {
        std::vector<double> k{0.0};
        for (int i = 0; i <= spans; ++i) k.push_back(length * i / spans);
        k.push_back(length);
        return k;
    };
    std::vector<std::vector<Vec3>> points;
    for (int i = 0; i <= spansU; ++i) {
        points.emplace_back();
        for (int j = 0; j <= spansV; ++j) {
            points.back().push_back({2.0 * i / spansU, 3.0 * j / spansV, 4.0});
        }
    }
    const std::vector<std::vector<double>> weights(
        points.size(), std::vector<double>(static_cast<std::size_t>(spansV) + 1, 1.0));
    top->exactSurface = std::make_shared<geo::NurbsSurface>(points, weights, knots(spansU, 2.0),
                                                            knots(spansV, 3.0), 1, 1);
    return block;
}

}  // namespace

// A B-spline face with more knots than one integral may cross, or whose integral would cost more
// evaluations than a face's budget, says so: within the budget it is integrated, past it it is not
// guessed. The budget is four million evaluations of its surface for a face of up to 64 knot spans,
// and proportionally more beyond (a dense face's every integral crosses its knots: one of 12000 by
// 20 spans, past four million once, settles now); a boundary that wiggles faster than any
// subdivision can follow spends whatever it is given.
TEST(ExactMass, AFaceBeyondItsBudgetGivesWhy) {
    const auto fine = blockWithAKnottedTop(100, 10);
    ASSERT_NE(fine, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*fine);
    ASSERT_TRUE(props.valid) << props.problem;
    EXPECT_NEAR(props.volume, 24.0, 24.0 * 1e-12);

    const auto knotted = blockWithAKnottedTop(20000, 1);
    ASSERT_NE(knotted, nullptr);
    const MassProperties tooMany = MassPropertiesCalculator::compute(*knotted);
    EXPECT_FALSE(tooMany.valid);
    EXPECT_NE(tooMany.problem.find("box/top"), std::string::npos) << tooMany.problem;
    EXPECT_NE(tooMany.problem.find("16384 knots"), std::string::npos) << tooMany.problem;

    struct Case {
        int spans;  ///< either way
        const char* budget;
    };
    for (const Case c : {Case{8, "4000000 evaluations"}, Case{10, "6250000 evaluations"}}) {
        SCOPED_TRACE(c.spans);
        auto costly = blockWithAKnottedTop(c.spans, c.spans);
        ASSERT_NE(costly, nullptr);
        topo::HalfEdge* h = faceTagged(*costly, "box/top")->outerLoop->halfEdge;
        const Vec2 a = h->pcurve->evaluate(h->pcurveStart);
        const Vec2 b = h->pcurve->evaluate(h->pcurveEnd);
        h->pcurve = std::make_shared<Wiggle>(a, b);
        h->pcurveStart = 0.0;
        h->pcurveEnd = 1.0;
        const MassProperties tooDear = MassPropertiesCalculator::compute(*costly);
        EXPECT_FALSE(tooDear.valid);
        EXPECT_NE(tooDear.problem.find("box/top"), std::string::npos) << tooDear.problem;
        EXPECT_NE(tooDear.problem.find(c.budget), std::string::npos) << tooDear.problem;
    }
}

// A solid with some faces exact and others plain loops: the plain ones are summed by the polygon
// formulas, as every face was before the exact kernel, and the whole is right.
TEST(ExactMass, AMixedSolidSumsItsPlainFacesAsPolygons) {
    auto block = hz::model::exact::makeBlock({0, 0, 0}, {2, 3, 4});
    ASSERT_NE(block, nullptr);
    topo::Face* top = faceTagged(*block, "box/top");
    ASSERT_NE(top, nullptr);
    top->exactSurface = nullptr;
    topo::HalfEdge* h = top->outerLoop->halfEdge;
    do {
        h->pcurve = nullptr;
        h = h->next;
    } while (h != top->outerLoop->halfEdge);

    const MassProperties props = MassPropertiesCalculator::compute(*block);
    ASSERT_TRUE(props.valid) << props.problem;
    EXPECT_NEAR(props.volume, 24.0, 24.0 * 1e-12);
    EXPECT_NEAR(props.surfaceArea, 52.0, 52.0 * 1e-12);
    EXPECT_NEAR((props.centerOfMass - Vec3{1, 1.5, 2}).length(), 0.0, 1e-12);
    const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*block);
    EXPECT_DOUBLE_EQ(ideal.properties.volume, props.volume);
    EXPECT_FALSE(ideal.onIdealSurfaces) << "one face is measured as modelled";
}

// The kernel's box is wound facing in; written to STEP and read back, every one of its exact
// faces faces in, consistently. Each face is signed by its own sense and the solid's sign is
// normalised, as the polygon formulas normalise it: it measures as the box it bounds.
TEST(ExactMass, ASolidWhoseFacesAllFaceInMeasuresAsWhatTheyBound) {
    const auto box = hz::model::PrimitiveFactory::makeBox(10.0, 20.0, 30.0);
    ASSERT_NE(box, nullptr);
    const auto read = readOne(StepFormat::toString({box.get()}));
    ASSERT_NE(read, nullptr);
    ASSERT_TRUE(topo::hasExactFaces(*read));
    const MassProperties props = MassPropertiesCalculator::compute(*read);
    ASSERT_TRUE(props.valid) << props.problem;
    EXPECT_NEAR(props.volume, 6000.0, 6000.0 * 1e-12);
    EXPECT_NEAR(props.surfaceArea, 2.0 * (200.0 + 600.0 + 300.0), 2200.0 * 1e-12);
    const MassProperties faceted = MassPropertiesCalculator::compute(*box);
    EXPECT_NEAR((props.centerOfMass - faceted.centerOfMass).length(), 0.0, 1e-9);
}

namespace {

/// A unit sphere's cap beyond the flat x = 0.5, as the reader takes it from a file that bounds the
/// sphere's face by the flat's circle alone (the reviewer's probe): the circle is off the sphere's
/// axis, so its course on the sphere is a fitted pcurve, which strays from the circle by about
/// 1.6e-7. With @p spline, the sphere is a rational B-spline (2 x 2) instead of a
/// SPHERICAL_SURFACE.
std::string capBeyondAFlat(bool spline) {
    std::string text;
    if (spline) {
        text = hz::step_text::splineSphereSurface(1.0);
    } else {
        text +=
            "#97 = CARTESIAN_POINT('',(0.,0.,0.));\n#99 = AXIS2_PLACEMENT_3D('',#97,#2,#3);\n"
            "#5 = SPHERICAL_SURFACE('',#99,1.);\n";
    }
    text += R"(#2 = DIRECTION('',(0.,0.,1.));
#3 = DIRECTION('',(1.,0.,0.));
#6 = CARTESIAN_POINT('',(0.5,0.,0.));
#8 = AXIS2_PLACEMENT_3D('',#6,#3,#2);
#9 = CIRCLE('',#8,0.8660254037844386);
#10 = CARTESIAN_POINT('',(0.5,0.,0.8660254037844386));
#11 = VERTEX_POINT('',#10);
#12 = EDGE_CURVE('',#11,#11,#9,.T.);
#13 = ORIENTED_EDGE('',*,*,#12,.T.);
#14 = EDGE_LOOP('',(#13));
#15 = FACE_OUTER_BOUND('',#14,.T.);
#16 = ADVANCED_FACE('',(#15),#5,.T.);
#17 = PLANE('',#8);
#18 = ORIENTED_EDGE('',*,*,#12,.F.);
#19 = EDGE_LOOP('',(#18));
#20 = FACE_OUTER_BOUND('',#19,.T.);
#21 = ADVANCED_FACE('',(#20),#17,.T.);
#22 = CLOSED_SHELL('',(#16,#21));
#23 = MANIFOLD_SOLID_BREP('cap beyond a flat',#22);
)";
    return hz::step_text::stepFile(text);
}

}  // namespace

// Spec goal 6: where a face's boundary is a fitted pcurve, the face is integrated against its
// edge's exact curve, each point of which is put on the surface, so a solid bounded by closed
// forms is exact even where its pcurves are not. The cap is turned and moved off the origin, so
// no coordinate of the solid's own is zero along the flat's circle.
TEST(ExactMass, AFaceBoundedByAFittedCurveIsExact) {
    const hz::math::Mat4 place = hz::math::Mat4::translation({2, -1, 3}) *
                                 hz::math::Mat4::rotationX(0.3) * hz::math::Mat4::rotationZ(0.5);
    const double volume = kPi * 0.5 * 0.5 * (3.0 - 0.5) / 3.0;  // pi h^2 (3R - h) / 3
    const double area = 2.0 * kPi * 0.5 + kPi * 0.75;           // 2 pi R h, and the flat
    const Vec3 centre = place.transformPoint({0.675, 0, 0});    // 3 (2R - h)^2 / 4 (3R - h)
    for (const bool spline : {false, true}) {
        SCOPED_TRACE(spline ? "a rational B-spline sphere" : "a SPHERICAL_SURFACE");
        const auto read = readOne(capBeyondAFlat(spline));
        ASSERT_NE(read, nullptr);
        const auto cap = hz::model::Pattern::transformed(*read, place);
        ASSERT_NE(cap, nullptr);
        const MassProperties props = MassPropertiesCalculator::compute(*cap);
        ASSERT_TRUE(props.valid) << props.problem;
        expectRelative(props.volume, volume, 1e-9, "its volume");
        expectRelative(props.surfaceArea, area, 1e-9, "its area");
        EXPECT_NEAR((props.centerOfMass - centre).length(), 0.0, 1e-9 * centre.length());
        expectIdealIsTheSame(*cap, props);
    }
}

// An edge that stands off its surface by more than the resolution (a file's own gap, its
// tolerance grown to cover it) bounds a region known only to that tolerance: the estimate says
// so, and a tight tolerance is not reached, however exactly the rest is integrated.
TEST(ExactMass, AnEdgeStandingOffItsSurfaceKeepsItsEstimateHonest) {
    const auto band = readOne(hz::step_text::bandCylinder("1.001"));
    ASSERT_NE(band, nullptr);
    double largest = 0.0;
    for (const auto& e : band->edges()) largest = std::max(largest, e.tolerance);
    ASSERT_GT(largest, 5e-4) << "its rims stand off its side";
    const IdealMassProperties tight = MassPropertiesCalculator::computeIdeal(*band);
    ASSERT_TRUE(tight.properties.valid) << tight.properties.problem;
    EXPECT_GT(tight.estimatedError, 1e-5);
    EXPECT_FALSE(tight.withinTolerance);
    EXPECT_GT(tight.refinement, 1) << "the mass dialog says what was estimated";
    const IdealMassProperties loose = MassPropertiesCalculator::computeIdeal(*band, nullptr, 1e-1);
    EXPECT_TRUE(loose.withinTolerance) << loose.estimatedError;
}

// A thin-walled analytic part, a coin a thousandth as thick as it is wide on a tilted axis, is
// exact to rounding; its faces are far larger than its volume, yet the estimate summed over them
// still comes under the default tolerance, as it must for the mass dialog to say so.
TEST(ExactMass, AThinWalledPartIsWithinTheDefaultTolerance) {
    const auto coin =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {1, 1, 0}), 10.0, 0.01);
    ASSERT_NE(coin, nullptr);
    const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*coin);
    ASSERT_TRUE(ideal.properties.valid) << ideal.properties.problem;
    expectRelative(ideal.properties.volume, kPi * 100.0 * 0.01, 1e-9, "its volume");
    EXPECT_TRUE(ideal.withinTolerance) << ideal.estimatedError;
    EXPECT_LE(ideal.estimatedError, 1e-10);
}

namespace {

/// A cylinder of radius @p r, its foot the circle at z = 0 and its top cut by the plane
/// z = 2r + x/2 (the reviewer's probe): the top rim is an ELLIPSE whose course on the cylinder,
/// a sinusoid in (u, v), is a fitted pcurve, integrated on the ellipse itself. u is an angle and v
/// a length, so the smaller the radius the more lopsided the surface's metric.
std::string obliquelyCutCylinder(double r) {
    using hz::step_text::real;
    std::string text = R"(#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = DIRECTION('',(0.,0.,1.));
#3 = DIRECTION('',(0.,1.,0.));
#4 = AXIS2_PLACEMENT_3D('',#1,#2,#3);
#5 = CIRCLE('',#4,@R@);
#6 = CARTESIAN_POINT('',(@R@,0.,0.));
#7 = VERTEX_POINT('',#6);
#8 = CARTESIAN_POINT('',(0.,0.,@2R@));
#9 = DIRECTION('',(1.,0.,0.));
#50 = DIRECTION('',(-0.44721359549995793,0.,0.89442719099991586));
#51 = DIRECTION('',(0.89442719099991586,0.,0.44721359549995793));
#10 = AXIS2_PLACEMENT_3D('',#8,#50,#51);
#11 = ELLIPSE('',#10,@A@,@R@);
#12 = CARTESIAN_POINT('',(@R@,0.,@TOP@));
#13 = VERTEX_POINT('',#12);
#14 = EDGE_CURVE('',#7,#7,#5,.T.);
#15 = EDGE_CURVE('',#13,#13,#11,.T.);
#16 = LINE('',#6,VECTOR('',#2,1.));
#17 = SURFACE_CURVE('',#16,(),.CURVE_3D.);
#18 = EDGE_CURVE('',#7,#13,#17,.T.);
#19 = AXIS2_PLACEMENT_3D('',#1,#2,#9);
#20 = CYLINDRICAL_SURFACE('',#19,@R@);
#21 = ORIENTED_EDGE('',*,*,#14,.T.);
#22 = ORIENTED_EDGE('',*,*,#18,.T.);
#23 = ORIENTED_EDGE('',*,*,#15,.F.);
#24 = ORIENTED_EDGE('',*,*,#18,.F.);
#25 = EDGE_LOOP('',(#21,#22,#23,#24));
#26 = FACE_OUTER_BOUND('',#25,.T.);
#27 = ADVANCED_FACE('',(#26),#20,.T.);
#28 = AXIS2_PLACEMENT_3D('',#8,#50,#51);
#29 = PLANE('',#28);
#30 = ORIENTED_EDGE('',*,*,#15,.T.);
#31 = EDGE_LOOP('',(#30));
#32 = FACE_OUTER_BOUND('',#31,.T.);
#33 = ADVANCED_FACE('',(#32),#29,.T.);
#34 = AXIS2_PLACEMENT_3D('',#1,#2,$);
#35 = PLANE('',#34);
#36 = ORIENTED_EDGE('',*,*,#14,.F.);
#37 = EDGE_LOOP('',(#36));
#38 = FACE_OUTER_BOUND('',#37,.T.);
#39 = ADVANCED_FACE('',(#38),#35,.F.);
#40 = CLOSED_SHELL('',(#27,#33,#39));
#41 = MANIFOLD_SOLID_BREP('oblique',#40);
)";
    const auto put = [&text](const std::string& name, double value) {
        for (auto at = text.find(name); at != std::string::npos; at = text.find(name)) {
            text.replace(at, name.size(), real(value));
        }
    };
    put("@2R@", 2.0 * r);
    put("@A@", std::sqrt(1.25) * r);
    put("@TOP@", 2.5 * r);
    put("@R@", r);
    return hz::step_text::stepFile(text);
}

}  // namespace

// The oblique cut's rim on a cylinder of radius 1, a hundredth and a thousandth: integrated on
// the ellipse, each point's course on the cylinder resolved without regard to the metric's
// proportions, it is exact at every size.
TEST(ExactMass, AnObliqueCutIsExactOnACylinderOfAnySize) {
    for (const double r : {1.0, 0.01, 0.001}) {
        SCOPED_TRACE("radius " + std::to_string(r));
        const auto cut = readOne(obliquelyCutCylinder(r));
        ASSERT_NE(cut, nullptr);
        const MassProperties props = MassPropertiesCalculator::compute(*cut);
        ASSERT_TRUE(props.valid) << props.problem;
        expectRelative(props.volume, 2.0 * kPi * r * r * r, 1e-9, "its volume");
        expectRelative(props.surfaceArea, (5.0 * kPi + kPi * std::sqrt(1.25)) * r * r, 1e-9,
                       "its area");
        const Vec3 centre = Vec3{1.0 / 16.0, 0.0, 1.0 + 1.0 / 64.0} * r;
        EXPECT_NEAR((props.centerOfMass - centre).length(), 0.0, 1e-9 * centre.length());
        expectIdealIsTheSame(*cut, props);
    }
}

// An edge said to lie on its surface (its tolerance the resolution) whose curve does not is not
// integrated where its points land: the ellipse moved a hundredth off the cylinder is a stated
// problem, naming the edge.
TEST(ExactMass, AnEdgeThatCannotBePutOnItsSurfaceGivesWhy) {
    auto cut = readOne(obliquelyCutCylinder(1.0));
    ASSERT_NE(cut, nullptr);
    topo::Edge* rim = nullptr;
    for (auto& e : cut->edges()) {
        if (e.exactCurve && e.exactCurve->kind() == geo::CurveKind::Ellipse) rim = &e;
    }
    ASSERT_NE(rim, nullptr);
    ASSERT_EQ(rim->tolerance, 0.0);
    rim->exactCurve = rim->exactCurve->transformed(hz::math::Mat4::translation({0.01, 0, 0}));
    const MassProperties props = MassPropertiesCalculator::compute(*cut);
    EXPECT_FALSE(props.valid);
    EXPECT_NE(props.problem.find("off its surface"), std::string::npos) << props.problem;
}

// Thinner still: a coin a hundred thousandth as thick as it is wide, whose estimate no pass can
// bring under the default tolerance, is measured all the same, valid, its estimate honest; and a
// tolerance finer than the default does not make a valid result invalid either.
TEST(ExactMass, ATighterTargetNeverMakesAValidResultInvalid) {
    const auto coin =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {1, 1, 0}), 10.0, 1e-4);
    ASSERT_NE(coin, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*coin);
    ASSERT_TRUE(props.valid) << props.problem;
    expectRelative(props.volume, kPi * 100.0 * 1e-4, 1e-9, "its volume");
    const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*coin);
    ASSERT_TRUE(ideal.properties.valid) << ideal.properties.problem;
    EXPECT_EQ(ideal.withinTolerance, ideal.estimatedError <= 1e-10) << ideal.estimatedError;

    const auto thicker =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {1, 1, 0}), 10.0, 1e-2);
    ASSERT_NE(thicker, nullptr);
    const IdealMassProperties fine =
        MassPropertiesCalculator::computeIdeal(*thicker, nullptr, 1e-12);
    ASSERT_TRUE(fine.properties.valid) << fine.properties.problem;
    expectRelative(fine.properties.volume, kPi * 100.0 * 1e-2, 1e-9, "the thicker coin");
    EXPECT_EQ(fine.withinTolerance, fine.estimatedError <= 1e-12) << fine.estimatedError;
}

// A part so large that its second moments pass the largest double is not reported valid with
// infinite inertia: every sum is checked.
TEST(ExactMass, MomentsBeyondTheLargestNumberAreNotValid) {
    const auto block = hz::model::exact::makeBlock({0, 0, 0}, {1e70, 1e70, 1e70});
    ASSERT_NE(block, nullptr);
    const MassProperties props = MassPropertiesCalculator::compute(*block);
    EXPECT_FALSE(props.valid);
    EXPECT_NE(props.problem.find("not finite"), std::string::npos) << props.problem;
}

namespace {

/// A plane that throws from every evaluation: what a surface with a fault would do. @p standard
/// picks a std::exception, else a plain int.
class Throwing : public geo::Plane {
public:
    Throwing(const geo::Plane& plane, bool standard) : geo::Plane(plane), standard_(standard) {}
    Vec3 evaluate(double /*u*/, double /*v*/) const override { throwIt(); }
    geo::SurfaceDerivatives derivatives(double /*u*/, double /*v*/) const override { throwIt(); }

private:
    [[noreturn]] void throwIt() const {
        if (standard_) throw std::runtime_error("a fault");
        throw 42;
    }
    bool standard_;
};

}  // namespace

// Nothing a surface throws escapes compute(), a std::exception or not: the result is not valid.
TEST(ExactMass, WhatASurfaceThrowsIsCaught) {
    for (const bool standard : {true, false}) {
        auto block = hz::model::exact::makeBlock({0, 0, 0}, {2, 3, 4});
        ASSERT_NE(block, nullptr);
        topo::Face* top = faceTagged(*block, "box/top");
        ASSERT_NE(top, nullptr);
        const auto* plane = dynamic_cast<const geo::Plane*>(top->exactSurface.get());
        ASSERT_NE(plane, nullptr);
        top->exactSurface = std::make_shared<Throwing>(*plane, standard);
        MassProperties props;
        EXPECT_NO_THROW(props = MassPropertiesCalculator::compute(*block));
        EXPECT_FALSE(props.valid);
        EXPECT_FALSE(props.problem.empty());
        IdealMassProperties ideal;
        EXPECT_NO_THROW(ideal = MassPropertiesCalculator::computeIdeal(*block));
        EXPECT_FALSE(ideal.properties.valid);
    }
}

// A request to stop is heard: the result is not valid.
TEST(ExactMass, AStoppedRequestIsNotValid) {
    const auto cyl =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
    ASSERT_NE(cyl, nullptr);
    const std::atomic<bool> cancelled{true};
    const IdealMassProperties ideal =
        MassPropertiesCalculator::computeIdeal(*cyl, nullptr, 1e-10, &cancelled);
    EXPECT_FALSE(ideal.properties.valid);
}

// Each shell's volume, signed by which way its faces face (compute() normalises the sign away): a
// block with a ball's void is +64 and -4/3 pi, each integrated on its exact faces; the same block
// mirrored, its faces turned with its loops, measures the same; the kernel's box, wound facing in
// and measured by its polygons, is negative; a cancelled request is empty, and says so. Coarse or
// not, each volume is within its estimated error of the shell's.
TEST(ExactMass, ShellVolumesAreSignedByWhichWayTheirFacesFace) {
    const auto block = readOne(hz::step_text::blockWithABall());
    ASSERT_NE(block, nullptr);
    const auto mirrored = hz::model::Pattern::transformed(
        *block, hz::math::Mat4::reflection(Vec3{0, 0, 0}, Vec3{1, 0, 0}));
    const double ball = 4.0 / 3.0 * std::numbers::pi;
    for (const bool coarse : {true, false}) {
        SCOPED_TRACE(coarse ? "coarse" : "as compute() integrates");
        for (const topo::Solid* solid : {block.get(), mirrored.get()}) {
            std::string problem;
            const auto volumes = MassPropertiesCalculator::shellVolumes(*solid, coarse, &problem);
            ASSERT_EQ(volumes.size(), 2u) << problem;
            EXPECT_NEAR(volumes[0].volume, 64.0, std::max(volumes[0].error, 64.0 * 1e-12));
            EXPECT_NEAR(volumes[1].volume, -ball, std::max(volumes[1].error, ball * 1e-12));
            EXPECT_LT(volumes[1].error, ball * 1e-2);
        }
    }

    const auto box = hz::model::PrimitiveFactory::makeBox(10.0, 20.0, 30.0);
    std::string problem;
    const auto volumes = MassPropertiesCalculator::shellVolumes(*box, true, &problem);
    ASSERT_EQ(volumes.size(), 1u) << problem;
    EXPECT_NEAR(volumes[0].volume, -6000.0, 6000.0 * 1e-12);

    std::atomic<bool> cancelled{true};
    EXPECT_TRUE(MassPropertiesCalculator::shellVolumes(*block, true, &problem, &cancelled).empty());
    EXPECT_EQ(problem, "stopped");
}

// The coarse pass, which a reader uses to tell a shell's sign cheaply, is honest: on a cone, a
// sphere, a torus, rational B-spline sides and a B-spline ball's caps, its volume is within its
// estimated error of the volume integrated as compute() integrates it, and that estimate is a
// small part of the volume.
TEST(ExactMass, TheCoarseShellVolumeIsWithinItsEstimate) {
    const std::string texts[] = {hz::step_text::cone(),
                                 hz::step_text::sphere(),
                                 hz::step_text::torus(),
                                 hz::step_text::splineCylinder(),
                                 hz::step_text::seamedHemisphere(),
                                 hz::step_text::drillPoint()};
    for (const std::string& text : texts) {
        const auto solid = readOne(text);
        ASSERT_NE(solid, nullptr);
        std::string problem;
        const auto coarse = MassPropertiesCalculator::shellVolumes(*solid, true, &problem);
        ASSERT_EQ(coarse.size(), 1u) << problem;
        const auto exact = MassPropertiesCalculator::shellVolumes(*solid, false, &problem);
        ASSERT_EQ(exact.size(), 1u) << problem;
        EXPECT_LE(std::fabs(coarse[0].volume - exact[0].volume), coarse[0].error + exact[0].error)
            << text.substr(0, 0) << coarse[0].volume << " against " << exact[0].volume;
        EXPECT_LT(coarse[0].error, 0.05 * std::fabs(exact[0].volume));
        EXPECT_GT(coarse[0].volume, 4.0 * coarse[0].error) << "its sign beyond doubt";
    }
}

namespace {

/// makeBlock's block with its top face (z = 4, u along x from 0 to 2, v along y from 0 to 3, as
/// its plane is parametrised) on a flat rational bicubic B-spline of @p spans by @p spans knot
/// spans: a Bezier patch of those parameters, weighted 1.5 on its second row and third column (so
/// rational, and still flat, its rows and columns straight), its knots inserted. The same face, its
/// pcurves unchanged.
std::unique_ptr<topo::Solid> blockWithADenseTop(int spans) {
    auto block = hz::model::exact::makeBlock({0, 0, 0}, {2, 3, 4});
    topo::Face* top = faceTagged(*block, "box/top");
    if (top == nullptr) return nullptr;
    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (int i = 0; i <= 3; ++i) {
        points.emplace_back();
        weights.emplace_back();
        for (int j = 0; j <= 3; ++j) {
            points.back().push_back({2.0 * i / 3.0, static_cast<double>(j), 4.0});
            weights.back().push_back((i == 1 ? 1.5 : 1.0) * (j == 2 ? 1.5 : 1.0));
        }
    }
    geo::NurbsSurface patch(points, weights, {0, 0, 0, 0, 2, 2, 2, 2}, {0, 0, 0, 0, 3, 3, 3, 3}, 3,
                            3);
    for (int k = 1; k < spans; ++k) patch = patch.insertKnotU(2.0 * k / spans);
    for (int k = 1; k < spans; ++k) patch = patch.insertKnotV(3.0 * k / spans);
    top->exactSurface = std::make_shared<geo::NurbsSurface>(std::move(patch));
    return block;
}

}  // namespace

// A dense B-spline face, 150 by 150 knot spans of a rational bicubic, is given the budget its
// spans need: four million surface evaluations for 64 spans and proportionally beyond, so its
// integral, which needs more than the four million every face once had, settles, and the block
// measures exactly.
TEST(ExactMass, ADenseSplineFaceSettles) {
    const auto dense = blockWithADenseTop(150);
    ASSERT_NE(dense, nullptr);
    const IdealMassProperties ideal = MassPropertiesCalculator::computeIdeal(*dense);
    ASSERT_TRUE(ideal.properties.valid) << ideal.properties.problem;
    EXPECT_EQ(ideal.properties.problem.find("did not settle"), std::string::npos);
    expectRelative(ideal.properties.volume, 24.0, 1e-12, "its volume");
    expectRelative(ideal.properties.surfaceArea, 52.0, 1e-12, "its area");
    EXPECT_TRUE(ideal.withinTolerance) << ideal.estimatedError;
}

// The same block, drilled at a slant: the hole's rim crosses the dense face's knots both ways. What
// lies across from a point of it to the face's end is not taken afresh for every one of them, which
// would be some three times as much work.
TEST(ExactMass, ADenseFacesSpansAreTakenOnce) {
    const auto dense = blockWithADenseTop(60);
    ASSERT_NE(dense, nullptr);
    const Vec3 from(1.0, 1.5, -1.0);
    const Vec3 to(1.2, 1.4, 5.0);
    const auto rod =
        hz::boolean_cases::renamed(hz::boolean_cases::rod(from, to, 0.7, {1, 0, 0}), "drill");
    const auto drilled = hz::model::exact::combine(*dense, *rod, hz::model::BooleanType::Subtract);
    ASSERT_EQ(drilled.bodies.size(), 1u) << drilled.reason;
    const auto measured =
        hz::model::detail::measureExact(*drilled.bodies.front(), nullptr, nullptr);
    ASSERT_TRUE(measured.properties.valid) << measured.properties.problem;
    const double through = 4.0 * (to - from).length() / 6.0;  // along the slant
    expectRelative(measured.properties.volume, 24.0 - kPi * 0.49 * through, 1e-12, "its volume");
    EXPECT_LT(measured.estimatedError, 1e-11);
    EXPECT_LT(measured.evaluations, 1'200'000u);
}

// A thin part whose estimate cannot reach the tolerance asked for, even with every face taken to
// Gauss–Kronrod's floor, says where its estimate stops, rather than reading as within the request:
// a coin a hundred-thousandth as thick as it is wide, at the default tolerance, and one a hundred
// times thicker at a hundredth of it. Where the request is reached, nothing is said.
TEST(ExactMass, AThinPartSaysWhereItsEstimateStops) {
    const auto says = [](const IdealMassProperties& ideal) {
        const std::string head = "its error estimate stops at ";
        ASSERT_EQ(ideal.note.rfind(head, 0), 0u) << ideal.note;
        const double stops = std::stod(ideal.note.substr(head.size()));
        EXPECT_NEAR(stops, ideal.estimatedError, 1e-3 * ideal.estimatedError) << ideal.note;
    };
    const auto coin =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {1, 1, 0}), 10.0, 1e-4);
    ASSERT_NE(coin, nullptr);
    const IdealMassProperties thin = MassPropertiesCalculator::computeIdeal(*coin);
    ASSERT_TRUE(thin.properties.valid) << thin.properties.problem;
    expectRelative(thin.properties.volume, kPi * 100.0 * 1e-4, 1e-9, "its volume");
    EXPECT_FALSE(thin.withinTolerance);
    EXPECT_GT(thin.estimatedError, 1e-10);
    says(thin);

    const auto thicker =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {1, 1, 0}), 10.0, 1e-2);
    ASSERT_NE(thicker, nullptr);
    const IdealMassProperties within = MassPropertiesCalculator::computeIdeal(*thicker);
    EXPECT_TRUE(within.withinTolerance) << within.estimatedError;
    EXPECT_EQ(within.note, "");
    const IdealMassProperties finer =
        MassPropertiesCalculator::computeIdeal(*thicker, nullptr, 1e-12);
    EXPECT_FALSE(finer.withinTolerance) << finer.estimatedError;
    says(finer);
}

// A disc that tapers and is all but flat, turned: what its rims are rounded by is no part of its
// volume that its estimate leaves out.
TEST(ExactMass, AThinTaperedDiscsEstimateIsHonest) {
    std::mt19937 rng(7);
    for (const double top : {0.5, 0.9}) {
        for (const double high : {1e-1, 1e-3, 1e-4, 1e-5, 1e-6}) {
            for (int turn = 0; turn < 5; ++turn) {
                SCOPED_TRACE(testing::Message() << top << ' ' << high << ' ' << turn);
                const auto axis = hz::boolean_cases::randomDirection(rng);
                const auto aside = hz::boolean_cases::randomDirection(rng);
                const auto disc = hz::model::exact::makeCone(
                    geo::Frame::fromAxis({0, 0, 0}, axis, aside), 1.0, top, high);
                ASSERT_NE(disc, nullptr);
                const auto found = hz::model::detail::measureExact(*disc, nullptr, nullptr);
                ASSERT_TRUE(found.properties.valid) << found.properties.problem;
                const double volume = kPi / 3.0 * high * (1.0 + top + top * top);
                expectRelative(found.properties.volume, volume, 1e-14 + found.estimatedError,
                               "volume");
                EXPECT_LT(found.estimatedError, 1e-7);
            }
        }
    }
}

// A face's budget of evaluations is in proportion to its knot spans, under a ceiling: four million
// for up to 64 spans, six and a quarter million for 100, and never more than a hundred million,
// which bounds the work one untrusted face can ask for however many spans its file gives it (a
// face of 150 by 150 spans would be given 1.4 billion in proportion; it needs far fewer, and
// settles beneath the ceiling, as ADenseSplineFaceSettles shows).
TEST(ExactMass, AFacesBudgetIsCappedHoweverDenseItIs) {
    using hz::model::detail::faceEvaluationBudget;
    EXPECT_EQ(faceEvaluationBudget(1.0), 4'000'000u);
    EXPECT_EQ(faceEvaluationBudget(64.0), 4'000'000u);
    EXPECT_EQ(faceEvaluationBudget(100.0), 6'250'000u);
    EXPECT_EQ(faceEvaluationBudget(1600.0), 100'000'000u);
    EXPECT_EQ(faceEvaluationBudget(150.0 * 150.0), 100'000'000u);
    EXPECT_EQ(faceEvaluationBudget(16384.0 * 16384.0), 100'000'000u);
    EXPECT_EQ(faceEvaluationBudget(std::numeric_limits<double>::infinity()), 100'000'000u);
    EXPECT_EQ(faceEvaluationBudget(std::numeric_limits<double>::quiet_NaN()), 4'000'000u);
}

// A ball whose pole is a thousandth from a ring's skin: the edge where the two meet turns half
// round the pole within that. The integrator follows the edge's course from points that stand
// closest together where it turns, and never takes a point near the pole for one across it.
TEST(ExactMass, AnEdgeThatWhipsPastAPole) {
    const auto volumeOf = [](const topo::Solid& solid) {
        const auto found = MassPropertiesCalculator::computeIdeal(solid);
        EXPECT_TRUE(found.properties.valid) << found.properties.problem;
        return found.properties.volume;
    };
    const auto at = [](const Vec3& origin, const Vec3& axis) {
        return geo::Frame::fromAxis(origin, axis);
    };
    const double kBall = 36.0 * kPi;
    const double kRing = 160.0 * kPi * kPi;
    for (const Vec3& up : {Vec3{0, 0, 1}, Vec3{0, 0, -1}, Vec3{1, 0, 0}, Vec3{0, 1, 0}}) {
        const auto ball = hz::model::exact::makeSphere(at({3, 1, 0}, up), 3.0);
        for (const Vec3& round : {Vec3{0, 0, 1}, Vec3{1, 0, 0}, Vec3{0, 1, 0}}) {
            const auto ring = hz::model::exact::makeTorus(at({1, 0, 4}, round), 5.0, 4.0);
            double joined = 0.0;
            double common = 0.0;
            for (const auto& [type, sum] :
                 {std::pair{hz::model::BooleanType::Union, &joined},
                  std::pair{hz::model::BooleanType::Intersect, &common}}) {
                const auto result = hz::model::exact::combine(*ball, *ring, type);
                ASSERT_FALSE(result.bodies.empty()) << result.reason;
                for (const auto& body : result.bodies) *sum += volumeOf(*body);
            }
            EXPECT_NEAR(joined + common, kBall + kRing, 1e-9 * (kBall + kRing));
        }
    }
}

// An edge whose course on its surface runs at another pace than the edge itself, and turns half
// round a cone in a few microns: a file's edge, whose course is fitted anew when it is read.
TEST(ExactMass, AnEdgeThatIsOutOfStepWithItsCourse) {
    const auto cone = hz::model::exact::makeCone(geo::Frame{}, 5.0, 0.0, 10.0);
    for (const double past : {-1e-3, -1e-5, 1e-5, 1e-3}) {
        SCOPED_TRACE(past);
        const auto knife = hz::model::exact::makeBlock({past, -9, -9}, {20, 9, 20});
        const auto half =
            hz::model::exact::combine(*cone, *knife, hz::model::BooleanType::Subtract);
        ASSERT_EQ(half.bodies.size(), 1U) << half.reason;
        topo::Solid& solid = *half.bodies[0];
        const auto before = MassPropertiesCalculator::computeIdeal(solid);
        ASSERT_TRUE(before.properties.valid) << before.properties.problem;
        int fitted = 0;
        for (auto& e : solid.edges()) {
            for (auto* h : {e.halfEdge, e.halfEdge->twin}) {
                if (dynamic_cast<const geo::Nurbs2D*>(h->pcurve.get()) == nullptr) continue;
                if (h->face->exactSurface->kind() != geo::SurfaceKind::Cone) continue;
                const bool along = h == e.halfEdge;
                const auto again = geo::pcurveOn(*h->face->exactSurface, *e.exactCurve,
                                                 along ? e.curveStart : e.curveEnd,
                                                 along ? e.curveEnd : e.curveStart, 1e-7);
                ASSERT_EQ(again.problem, "");
                h->pcurve = again.curve;
                h->pcurveStart = again.start;
                h->pcurveEnd = again.end;
                ++fitted;
            }
        }
        EXPECT_GT(fitted, 0);
        const auto after = MassPropertiesCalculator::computeIdeal(solid);
        ASSERT_TRUE(after.properties.valid) << after.properties.problem;
        EXPECT_NEAR(after.properties.volume, before.properties.volume,
                    1e-9 * before.properties.volume);
    }
}

namespace {

/// The integral of @p f over a whole turn, where it is periodic: the trapezoidal rule then
/// converges faster than any power of its points.
template <typename F>
double overATurn(const F& f) {
    constexpr int kPoints = 400;
    double sum = 0.0;
    for (int i = 0; i < kPoints; ++i) sum += f(2.0 * kPi * i / kPoints);
    return sum * 2.0 * kPi / kPoints;
}

/// What @p result measures to, all its bodies together.
hz::model::detail::ExactMeasure measured(const hz::model::exact::BooleanResult& result) {
    EXPECT_EQ(result.outcome, hz::model::exact::BooleanOutcome::Made) << result.reason;
    if (result.bodies.empty()) return {};
    return hz::model::detail::measureExact(*hz::model::exact::gather(result.bodies), nullptr,
                                           nullptr);
}

}  // namespace

// Two rods of 5 and 3 cross at right angles. The edges where they meet are fitted to a
// ten-millionth of the part's size, which cost the volume 4e-8 of it when they were integrated
// along; the points integrated are the two rods' own.
TEST(ExactMass, UnequalRodsToNineDigits) {
    const auto thick = hz::boolean_cases::rod({0, 0, -15}, {0, 0, 15}, 5.0, {0, 1, 0});
    const auto thin = hz::boolean_cases::rod({-15, 0, 0}, {15, 0, 0}, 3.0, {0, 0, 1});
    const auto common =
        measured(hz::model::exact::combine(*thick, *thin, hz::model::BooleanType::Intersect));
    const auto square = [](double x) { return x * x; };
    // Slices square to both axes: rectangles 2 sqrt(9 - y^2) by 2 sqrt(25 - y^2), y = 3 sin s.
    const double volume =
        18.0 * overATurn([&](double s) {
            return square(std::cos(s)) * std::sqrt(25.0 - 9.0 * square(std::sin(s)));
        });
    ASSERT_NEAR(volume, 269.370327528061, 1e-11);
    // The thin rod's side, 2 sqrt(25 - y^2) long; and the thick one's two caps, with their
    // angle's sine 0.6 sin s.
    const double area =
        overATurn([&](double s) { return 6.0 * std::sqrt(25.0 - 9.0 * square(std::cos(s))); }) +
        18.0 * overATurn([&](double s) {
            return square(std::cos(s)) / std::sqrt(1.0 - 0.36 * square(std::sin(s)));
        });
    EXPECT_NEAR(common.properties.volume, volume, 1e-9);
    EXPECT_NEAR(common.properties.surfaceArea, area, 1e-9);
    EXPECT_LT(common.estimatedError, 1e-12);
}

// Two rods of 5 and all but 5 cross at right angles: at two places they all but touch, where the
// edges they meet in turn sharply between the one rod's and the other's. What they share is 8 times
// the integral over a quarter turn of (r sin t)^2 sqrt(R^2 - (r cos t)^2), r the thinner one's
// radius and R the thicker one's: here worked out to 30 digits.
TEST(ExactMass, RodsThatAllButTouch) {
    struct Case {
        double wider;
        double volume;
    };
    for (const Case& c : {Case{-1e-2, 664.6608807449783}, Case{-1e-4, 666.6466656267574},
                          Case{-1e-6, 666.6664666665166}, Case{1e-6, 666.6668666665166},
                          Case{1e-4, 666.686665626732}, Case{1e-2, 668.6608644902108}}) {
        SCOPED_TRACE(c.wider);
        const auto one = hz::boolean_cases::rod({-15, 0, 0}, {15, 0, 0}, 5.0, {0, 1, 0});
        const auto two = hz::boolean_cases::rod({0, 0, -15}, {0, 0, 15}, 5.0 + c.wider, {0, 1, 0});
        const auto common =
            measured(hz::model::exact::combine(*one, *two, hz::model::BooleanType::Intersect));
        EXPECT_NEAR(common.properties.volume, c.volume, 1e-9);
        EXPECT_NEAR(common.properties.volume, c.volume, (common.estimatedError + 1e-15) * c.volume);
        EXPECT_LT(common.estimatedError, 1e-11);
    }
}

// Viviani's solid: a ball of 10 and a bore of 5 through its middle and against its skin inside, so
// that the two touch where their edge crosses itself. With the ball's poles across the bore, and
// with its edge through both of them, where the angle round the ball jumps.
TEST(ExactMass, VivianiToNineDigits) {
    const auto bore = hz::boolean_cases::rod({5, 0, -15}, {5, 0, 15}, 5.0, {0, 1, 0});
    for (const Vec3& up : {Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, Vec3{1, 2, 3}}) {
        SCOPED_TRACE(testing::Message() << up.x << " " << up.y << " " << up.z);
        const auto ball = hz::model::exact::makeSphere(geo::Frame::fromAxis({}, up), 10.0);
        const auto common =
            measured(hz::model::exact::combine(*ball, *bore, hz::model::BooleanType::Intersect));
        const auto left =
            measured(hz::model::exact::combine(*ball, *bore, hz::model::BooleanType::Subtract));
        const double removed = 2000.0 / 3.0 * (kPi - 4.0 / 3.0);
        ASSERT_NEAR(removed, 1205.506213504307, 1e-11);
        EXPECT_NEAR(common.properties.volume, removed, 1e-9);
        EXPECT_NEAR(left.properties.volume, 4000.0 / 3.0 * kPi - removed, 1e-9);
        EXPECT_NEAR(common.properties.surfaceArea, 200.0 * kPi, 1e-9);
        EXPECT_NEAR(left.properties.surfaceArea, 200.0 * kPi + 800.0, 1e-9);
        EXPECT_LT(common.estimatedError, 1e-11);
        EXPECT_LT(left.estimatedError, 1e-11);
    }
}

// A ring's flat side against a rod's side: from where they touch their edges leave along one
// another, and the angle between the two falls with the square of the way from there, so that a
// thousandth of the rod off it where they meet is lost in rounding by a ten-millionth. No halving
// of the edge settled that.
TEST(ExactMass, ARingsFlatSideAgainstARod) {
    std::mt19937 rng(159);
    for (int k = 0; k < 6; ++k) {
        SCOPED_TRACE(k);
        const geo::Frame f = hz::boolean_cases::randomFrame(rng, 1.0);
        const auto rod = hz::model::exact::makeCylinder(f, 4.0, 3.0);
        const Vec3 middle = f.origin - f.x * 2.0 - f.y * 3.0 + f.z * 2.0;
        const auto ring =
            hz::model::exact::makeTorus(geo::Frame::fromAxis(middle, f.x * -1.0, f.y), 3.0, 2.0);
        const auto common =
            measured(hz::model::exact::combine(*rod, *ring, hz::model::BooleanType::Intersect));
        const auto less =
            measured(hz::model::exact::combine(*rod, *ring, hz::model::BooleanType::Subtract));
        ASSERT_TRUE(common.properties.valid) << common.properties.problem;
        ASSERT_TRUE(less.properties.valid) << less.properties.problem;
        const double whole = 48.0 * kPi;
        const double within = common.estimatedError * common.properties.volume +
                              less.estimatedError * less.properties.volume + 1e-14 * whole;
        EXPECT_NEAR(common.properties.volume + less.properties.volume, whole, within);
        EXPECT_LT(within, 1e-8);
    }
}

// What a cut leaves and what it takes come to the whole, within what the three say they are off.
TEST(ExactMass, ItsEstimateIsHonest) {
    const auto measure = [](const topo::Solid& solid) {
        return hz::model::detail::measureExact(solid, nullptr, nullptr);
    };
    int made = 0;
    double most = 0.0;
    const auto check = [&](unsigned seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        const auto whole = hz::boolean_cases::randomPrimitive(rng, seed % 7, 10.0, 4.0);
        const auto tool =
            hz::boolean_cases::randomPrimitive(rng, static_cast<unsigned>(rng() % 7), 10.0, 4.0);
        const auto less =
            hz::model::exact::combine(*whole, *tool, hz::model::BooleanType::Subtract);
        const auto common =
            hz::model::exact::combine(*whole, *tool, hz::model::BooleanType::Intersect);
        if (less.bodies.empty() || common.bodies.empty()) return;
        ++made;
        const auto a = measure(*whole);
        const auto b = measured(less);
        const auto c = measured(common);
        ASSERT_TRUE(a.properties.valid && b.properties.valid && c.properties.valid)
            << b.properties.problem << c.properties.problem;
        const double within = a.estimatedError * a.properties.volume +
                              b.estimatedError * b.properties.volume +
                              c.estimatedError * c.properties.volume;
        EXPECT_NEAR(b.properties.volume + c.properties.volume, a.properties.volume, within);
        most = std::max(most, within / a.properties.volume);
    };
    for (unsigned seed = 0; seed < 400; ++seed) check(seed);
    // A point of a fit whose nearest on a face was taken a rounding short of it put the course
    // along the edge off by more than the estimate said.
    for (const unsigned seed : {1727U, 2868U, 4877U}) check(seed);
    // A seam ends 1e-11 off its corner, a jump of the boundary of three ten-trillionths of the
    // face's height: left out, it cost more than the estimate said.
    check(2160);
    EXPECT_GT(made, 200);
    EXPECT_LT(most, 1e-9);
}

// A solid far from the origin measures as it does at it, and settles: there a point is rounded by a
// ten-millionth of a millimetre and more, and what it was measured to was coarser by far.
TEST(ExactMass, FarFromTheOriginItMeasuresTheSame) {
    std::mt19937 rng(2654);
    int fitted = 0;
    for (int turn = 0; turn < 40; ++turn) {
        SCOPED_TRACE(turn);
        const auto one =
            hz::boolean_cases::randomPrimitive(rng, static_cast<unsigned>(turn), 10, 4);
        const auto two =
            hz::boolean_cases::randomPrimitive(rng, static_cast<unsigned>(rng()), 10, 4);
        const auto made = hz::model::exact::combine(*one, *two, hz::model::BooleanType::Union);
        ASSERT_FALSE(made.bodies.empty()) << made.reason;
        const auto away = hz::boolean_cases::randomDirection(rng) * 1e6;
        for (const topo::Solid* solid : {one.get(), made.bodies.front().get()}) {
            const auto near = hz::model::detail::measureExact(*solid, nullptr, nullptr);
            ASSERT_TRUE(near.properties.valid) << near.properties.problem;
            const auto moved =
                hz::model::Pattern::transformed(*solid, hz::math::Mat4::translation(away));
            ASSERT_NE(moved, nullptr);
            const auto far = hz::model::detail::measureExact(*moved, nullptr, nullptr);
            ASSERT_TRUE(far.properties.valid) << far.properties.problem;
            EXPECT_EQ(far.note, "");
            // The points themselves have moved by their rounding there.
            const double within = 1e-9 + near.estimatedError + far.estimatedError;
            expectRelative(far.properties.volume, near.properties.volume, within, "volume");
            expectRelative(far.properties.surfaceArea, near.properties.surfaceArea, within, "area");
            EXPECT_LT((far.properties.centerOfMass - near.properties.centerOfMass - away).length(),
                      1e-8);
            EXPECT_LT(far.estimatedError, 1e-8);
            for (const topo::Edge& edge : solid->edges()) {
                fitted += edge.exactCurve->kind() == geo::CurveKind::Intersection ? 1 : 0;
            }
        }
    }
    EXPECT_GT(fitted, 20);
}

// What is integrated along a flat face's straight side is a polynomial of degree 4, so three points
// of it are enough: a solid of flat faces is measured to rounding, however it is turned, and for a
// quarter of the work (an import in flat faces may have twenty thousand).
TEST(ExactMass, FlatFacesWithStraightSidesTakeThreePointsASide) {
    std::mt19937 rng(118);
    for (int turn = 0; turn < 20; ++turn) {
        SCOPED_TRACE(turn);
        const geo::Frame base =
            geo::Frame::fromAxis(Vec3(3, -7, 11), hz::boolean_cases::randomDirection(rng),
                                 hz::boolean_cases::randomDirection(rng));
        // A block, and the same with a slot through it: its ends have holes in them.
        const auto block = hz::model::exact::makeBox(base, 5.0, 3.0, 2.0);
        geo::Frame inside = base;
        inside.origin = base.origin + base.x * 1.0 + base.y * 0.5 - base.z * 1.0;
        const auto tool = hz::model::exact::makeBox(inside, 2.0, 1.5, 4.0);
        const auto slotted =
            hz::model::exact::combine(*block, *tool, hz::model::BooleanType::Subtract);
        ASSERT_EQ(slotted.bodies.size(), 1u) << slotted.reason;
        const struct {
            const topo::Solid& solid;
            double volume;
            double area;
            Vec3 centre;  // along the frame's axes
            std::size_t sides;
        } cases[] = {
            {*block, 30.0, 62.0, Vec3(2.5, 1.5, 1.0), 24},
            {*slotted.bodies.front(), 24.0, 62.0 - 6.0 + 14.0,
             Vec3((30.0 * 2.5 - 6.0 * 2.0) / 24.0, (30.0 * 1.5 - 6.0 * 1.25) / 24.0, 1.0), 48}};
        for (const auto& c : cases) {
            const auto measured = hz::model::detail::measureExact(c.solid, nullptr, nullptr);
            ASSERT_TRUE(measured.properties.valid) << measured.properties.problem;
            expectRelative(measured.properties.volume, c.volume, 1e-13, "volume");
            expectRelative(measured.properties.surfaceArea, c.area, 1e-13, "area");
            const Vec3 centre =
                base.origin + base.x * c.centre.x + base.y * c.centre.y + base.z * c.centre.z;
            EXPECT_LT((measured.properties.centerOfMass - centre).length(), 1e-13 * 20.0);
            EXPECT_LT(measured.estimatedError, 1e-12);
            EXPECT_LE(measured.evaluations, 12 * c.sides);
        }
    }
}

// A solid's integrals are refined with so much work and no more, whatever its faces would take
// between them: past it the estimate is what was come to, and says so.
TEST(ExactMass, StopsAtItsCeiling) {
    const auto measure = [](const topo::Solid& solid, double target, std::size_t most) {
        return hz::model::detail::measureExact(solid, nullptr, nullptr, target, most);
    };
    std::mt19937 rng(32);
    const auto one = hz::boolean_cases::randomPrimitive(rng, 32 % 7, 10.0, 4.0);
    const auto two =
        hz::boolean_cases::randomPrimitive(rng, static_cast<unsigned>(rng() % 7), 10.0, 4.0);
    const auto made = hz::model::exact::combine(*one, *two, hz::model::BooleanType::Intersect);
    ASSERT_FALSE(made.bodies.empty()) << made.reason;
    const topo::Solid& solid = *made.bodies.front();
    const auto free = measure(solid, 1e-10, hz::model::detail::kMostSolidEvaluations);
    ASSERT_TRUE(free.properties.valid) << free.properties.problem;
    EXPECT_EQ(free.note, "");
    ASSERT_GT(free.evaluations, 3000U);

    const std::size_t third = free.evaluations / 3;
    const auto stopped = measure(solid, 1e-10, third);
    ASSERT_TRUE(stopped.properties.valid) << stopped.properties.problem;
    EXPECT_LT(stopped.evaluations, 2 * third);
    EXPECT_GT(stopped.estimatedError, 1e-6);
    EXPECT_NEAR(stopped.properties.volume, free.properties.volume,
                stopped.estimatedError * stopped.properties.volume);
    EXPECT_NE(stopped.note.find("its error estimate stops at"), std::string::npos) << stopped.note;
    EXPECT_NE(stopped.note.find("as far as " + std::to_string(third)), std::string::npos)
        << stopped.note;

    // With too little for one look at each face it is not measured.
    const auto barely = measure(solid, 1e-10, 100);
    EXPECT_FALSE(barely.properties.valid);
    EXPECT_NE(barely.properties.problem.find("the solid's integrals did not settle within 100"),
              std::string::npos)
        << barely.properties.problem;

    // A finer answer asked for than there is work for keeps the one there is.
    const auto finer = measure(solid, 1e-15, free.evaluations + 100);
    ASSERT_TRUE(finer.properties.valid) << finer.properties.problem;
    EXPECT_EQ(finer.properties.volume, free.properties.volume);
    EXPECT_NE(finer.note.find("as far as"), std::string::npos) << finer.note;
}

// ---- Several solids at once

TEST(ExactMass, WhatACutTakesIsWhatThePartHasLess) {
    using namespace hz::boolean_cases;
    using hz::model::detail::sumOfVolumes;
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 4}), "plate");
    const SolidPtr drill = renamed(pin(Vec3(10, 10, 1), 3.0, 6.0), "drill");
    for (const double away : {0.0, 1e4}) {  // where the second is, each is measured by itself
        const auto to = hz::math::Mat4::translation({away, -away, 0});
        const auto part = hz::model::Pattern::transformed(*plate, to);
        const auto tool = hz::model::Pattern::transformed(*drill, to);
        const auto less = hz::model::exact::combine(*part, *tool, hz::model::BooleanType::Subtract);
        const auto more = hz::model::exact::combine(*part, *tool, hz::model::BooleanType::Union);
        const auto both =
            hz::model::exact::combine(*part, *tool, hz::model::BooleanType::Intersect);
        for (const auto* made : {&less, &more, &both}) ASSERT_EQ(made->bodies.size(), 1U);

        const auto bored = sumOfVolumes({{part.get(), 1.0}, {less.bodies[0].get(), -1.0}});
        ASSERT_EQ(bored.problem, "");
        EXPECT_NEAR(bored.volume, 27 * std::numbers::pi, 1e-9 * 1600 + bored.error);
        EXPECT_LT(bored.error, 1e-5);
        // Together they have what the two have.
        const auto none = sumOfVolumes({{part.get(), 1.0},
                                        {tool.get(), 1.0},
                                        {more.bodies[0].get(), -1.0},
                                        {both.bodies[0].get(), -1.0}});
        ASSERT_EQ(none.problem, "");
        EXPECT_LE(std::abs(none.volume), none.error);
        EXPECT_LT(none.error, 1e-5);
        // Half as much more of the tool does not.
        const auto over = sumOfVolumes({{part.get(), 1.0},
                                        {tool.get(), 1.5},
                                        {more.bodies[0].get(), -1.0},
                                        {both.bodies[0].get(), -1.0}});
        EXPECT_NEAR(over.volume, 27 * std::numbers::pi, 1e-5);
        EXPECT_GT(std::abs(over.volume), over.error);
    }
}

// Far from the origin too: what is said to be off is no less than what is.
TEST(ExactMass, WhatPiecesMissTheirWholeByIsWithinTheirError) {
    using namespace hz::boolean_cases;
    using hz::model::BooleanType;
    using hz::model::detail::sumOfVolumes;
    std::mt19937 rng(2512);
    for (int turn = 0; turn < 60; ++turn) {
        const double away = turn % 3 == 0 ? 0.0 : turn % 3 == 1 ? 1e3 : 1e5;
        SCOPED_TRACE(testing::Message() << turn << ", " << away << " away");
        const auto to = hz::math::Mat4::translation(randomDirection(rng) * away);
        const auto kind = static_cast<unsigned>(rng());
        const SolidPtr one = renamed(randomPrimitive(rng, kind, 10, 4), "a");
        const auto other = static_cast<unsigned>(rng());
        const SolidPtr two = renamed(randomPrimitive(rng, other, 10, 4), "b");
        const auto a = hz::model::Pattern::transformed(*one, to);
        const auto b = hz::model::Pattern::transformed(*two, to);
        ASSERT_NE(a, nullptr);
        ASSERT_NE(b, nullptr);
        std::vector<hz::model::detail::Counted> solids = {{a.get(), 1.0}, {b.get(), 1.0}};
        const auto joined = hz::model::exact::combine(*a, *b, BooleanType::Union);
        const auto common = hz::model::exact::combine(*a, *b, BooleanType::Intersect);
        for (const auto* made : {&joined, &common}) {
            ASSERT_NE(made->outcome, hz::model::exact::BooleanOutcome::Refused) << made->reason;
            for (const auto& body : made->bodies) solids.push_back({body.get(), -1.0});
        }
        const auto sum = sumOfVolumes(solids);
        ASSERT_EQ(sum.problem, "");
        EXPECT_LE(std::abs(sum.volume), sum.error);
        EXPECT_LT(sum.error, 1e-4);
    }
}

TEST(ExactMass, WhatIsInTwoSolidsTheSameCostsNothing) {
    using namespace hz::boolean_cases;
    using hz::model::detail::sumOfVolumes;
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 4}), "plate");
    const auto same = hz::model::Pattern::transformed(*plate, hz::math::Mat4::identity());
    const auto none = sumOfVolumes({{plate.get(), 1.0}, {plate.get(), -1.0}});
    ASSERT_EQ(none.problem, "");
    EXPECT_EQ(none.volume, 0.0);
    EXPECT_EQ(none.error, 0.0);
    // Off by as much as its faces may be, each of which is counted.
    const auto loose = sumOfVolumes({{plate.get(), 2.0, 1e-3}});
    ASSERT_EQ(loose.problem, "");
    EXPECT_NEAR(loose.volume, 3200, 1e-8);
    EXPECT_NEAR(loose.error, 2.0 * 1e-3 * 1120, 1e-6);
    const auto thrice = sumOfVolumes({{plate.get(), 2.0}, {same.get(), 1.0}});
    EXPECT_NEAR(thrice.volume, 4800, 1e-8);
}
