// Exact solids moved by any affine matrix (exact kernel, stage 3). A similarity moves each exact
// surface and curve as it is; any other matrix (a non-uniform scale, a shear) moves the NURBS each
// one is, refits the pcurves and grows the tolerances as the STEP reader does, or, where it
// cannot, leaves the copy without exact geometry and says why. A mirror reverses every loop, and
// a loop through a cone's apex then wraps round the cone at the apex.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "StepTestText.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::math::Mat4;
using hz::math::Vec3;
using hz::model::MassProperties;
using hz::model::MassPropertiesCalculator;
using hz::model::Pattern;

constexpr double kPi = std::numbers::pi;

/// The one solid @p text holds, read in millimetres (these files name no unit).
std::unique_ptr<topo::Solid> readOne(const std::string& text) {
    hz::io::StepReadOptions options;
    options.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto solids = hz::io::StepFormat::fromString(text, nullptr, nullptr, options);
    EXPECT_EQ(solids.size(), 1u) << hz::io::StepFormat::lastError();
    if (solids.size() != 1) return nullptr;
    return std::move(solids.front());
}

/// validateExact's first issue, or empty.
std::string firstIssue(const topo::Solid& solid) {
    const auto issues = topo::validateExact(solid, topo::exactTolerance(solid));
    return issues.empty() ? std::string() : issues.front().detail;
}

/// A shear: x moves by half of y.
Mat4 shear() {
    Mat4 m = Mat4::identity();
    m.m[0][1] = 0.5;
    return m;
}

}  // namespace

// An exact cylinder stretched to twice its width along x is an elliptic cylinder: still exact,
// valid, and its volume is the cylinder's times the matrix's determinant, to 1e-9. So with a
// shear (determinant 1), and with the stretch mirrored too.
TEST(ExactTransform, ANonUniformScaleKeepsTheSolidExact) {
    const double r = 5.0;
    const double h = 10.0;
    const auto cyl =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({1, 2, 3}, {0, 0, 1}), r, h);
    ASSERT_NE(cyl, nullptr);
    const double volume = kPi * r * r * h;
    const struct {
        const char* what;
        Mat4 m;
        double det;
    } cases[] = {{"scale (2, 1, 1)", Mat4::scale({2, 1, 1}), 2.0},
                 {"a shear", shear(), 1.0},
                 {"scale (-2, 1, 1)", Mat4::scale({-2, 1, 1}), 2.0}};
    for (const auto& c : cases) {
        SCOPED_TRACE(c.what);
        std::string problem;
        const auto copy = Pattern::transformed(*cyl, c.m, &problem);
        ASSERT_NE(copy, nullptr);
        EXPECT_TRUE(problem.empty()) << problem;
        EXPECT_TRUE(topo::hasExactFaces(*copy));
        EXPECT_EQ(firstIssue(*copy), "");
        const MassProperties props = MassPropertiesCalculator::compute(*copy);
        ASSERT_TRUE(props.valid) << props.problem;
        EXPECT_NEAR(props.volume, c.det * volume, 1e-9 * c.det * volume);
        // The overload that does not ask why makes the same copy.
        const auto same = Pattern::transformed(*cyl, c.m);
        EXPECT_TRUE(topo::hasExactFaces(*same));
    }
}

// A block sheared and stretched stays exact too: its planes are parallelograms.
TEST(ExactTransform, ANonUniformScaleKeepsABlockExact) {
    const auto block = hz::model::exact::makeBlock({0, 0, 0}, {10, 20, 30});
    ASSERT_NE(block, nullptr);
    for (const Mat4& m : {Mat4::scale({2, 1, 1}), shear()}) {
        std::string problem;
        const auto copy = Pattern::transformed(*block, m, &problem);
        EXPECT_TRUE(problem.empty()) << problem;
        EXPECT_EQ(firstIssue(*copy), "");
        const MassProperties props = MassPropertiesCalculator::compute(*copy);
        ASSERT_TRUE(props.valid) << props.problem;
        EXPECT_NEAR(props.volume, 6000.0 * m.determinant3(), 1e-9 * 12000.0);
    }
}

// Stretched, as read from files: a ball (its one face bounded by a seam from pole to pole and back)
// is an ellipsoid, a ring torus an elliptic one, a cone to its apex an elliptic cone, and a block
// with a ball-shaped void keeps its void. Each copy is exact and measures as the original times
// the determinant, to 1e-9: its refitted pcurves keep the periods the original loops had, which
// only the joins at a pole or apex cannot say.
TEST(ExactTransform, StretchedPolesAndApexesStayExact) {
    const struct {
        const char* what;
        std::string text;
    } cases[] = {{"the ball", hz::step_text::sphere()},
                 {"the torus", hz::step_text::torus()},
                 {"the apex cone", hz::step_text::apexCone()},
                 {"the block with a ball-shaped void", hz::step_text::blockWithABall()}};
    for (const auto& c : cases) {
        SCOPED_TRACE(c.what);
        const auto solid = readOne(c.text);
        ASSERT_NE(solid, nullptr);
        const MassProperties original = MassPropertiesCalculator::compute(*solid);
        ASSERT_TRUE(original.valid) << original.problem;
        for (const Mat4& m :
             {Mat4::scale({2, 1, 1}), Mat4::scale({1, 1, 3}), Mat4::scale({-2, 1, 1})}) {
            SCOPED_TRACE(m.determinant3());
            std::string problem;
            const auto copy = Pattern::transformed(*solid, m, &problem);
            EXPECT_TRUE(problem.empty()) << problem;
            ASSERT_TRUE(topo::hasExactFaces(*copy));
            EXPECT_EQ(firstIssue(*copy), "");
            const MassProperties props = MassPropertiesCalculator::compute(*copy);
            ASSERT_TRUE(props.valid) << props.problem;
            const double volume = original.volume * std::abs(m.determinant3());
            EXPECT_NEAR(props.volume, volume, 1e-9 * volume);
        }
    }
}

// A shear leans the ball's poles over and takes the seam with it: the copy stays exact, and with it
// what a hole leaves of a ball, drilled through one pole and not the other.
TEST(ExactTransform, AShearedBallStaysExact) {
    const auto ball = hz::model::exact::makeSphere(hz::geo::Frame{}, 5.0);
    const auto pin =
        hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 1}, {0, 0, 1}), 1.5, 10.0);
    const auto drilled = hz::model::exact::combine(*ball, *pin, hz::model::BooleanType::Subtract);
    ASSERT_EQ(drilled.bodies.size(), 1u) << drilled.reason;
    for (const topo::Solid* solid : {ball.get(), drilled.bodies.front().get()}) {
        const MassProperties original = MassPropertiesCalculator::compute(*solid);
        ASSERT_TRUE(original.valid) << original.problem;
        for (int along = 0; along < 3; ++along) {
            for (int into = 0; into < 3; ++into) {
                if (into == along) continue;
                for (const double shear : {0.1, -0.5, 1.0, 2.0}) {
                    SCOPED_TRACE(testing::Message()
                                 << "row " << into << " += " << shear << " of column " << along);
                    Mat4 m = Mat4::scale({1.0, 0.8, -1.3});
                    m.m[into][along] = shear;
                    std::string problem;
                    const auto copy = Pattern::transformed(*solid, m, &problem);
                    EXPECT_EQ(problem, "");
                    ASSERT_TRUE(topo::hasExactFaces(*copy));
                    EXPECT_EQ(firstIssue(*copy), "");
                    const MassProperties props = MassPropertiesCalculator::compute(*copy);
                    ASSERT_TRUE(props.valid) << props.problem;
                    const double volume = original.volume * std::abs(m.determinant3());
                    EXPECT_NEAR(props.volume, volume, 1e-8 * volume);
                }
            }
        }
    }
}

// Each edge's points are found on the stretched surface one from the next, and the first where the
// pole left which way round to look, or where the surface leans, by chance: the search settled in a
// hollow of the distance far from the point, and the copy was left without its exact form. (About
// one matrix in 400 did it, to one or other of these.)
TEST(ExactTransform, AStretchThatLedTheSearchAstrayStaysExact) {
    const auto ball = hz::model::exact::makeSphere(hz::geo::Frame{}, 5.0);
    const auto pin =
        hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 1}, {0, 0, 1}), 1.5, 10.0);
    const auto drilled = hz::model::exact::combine(*ball, *pin, hz::model::BooleanType::Subtract);
    ASSERT_EQ(drilled.bodies.size(), 1u) << drilled.reason;
    const auto cone = hz::model::exact::makeCone(hz::geo::Frame{}, 3.0, 0.0, 7.0);
    const auto ring = hz::model::exact::makeTorus(hz::geo::Frame{}, 5.0, 2.0);
    struct Case {
        const char* what;
        const topo::Solid* solid;
        std::array<double, 9> rows;
    };
    for (const Case& c : {
             Case{"ball",
                  ball.get(),
                  {1.591249234931853, -0.85441433961853308, -0.095911174682956929,
                   -0.017202627446546302, 1.1328197308841599, 0.57275574832662557,
                   -0.28449996344728873, -0.5411480382021252, 1.1290530733145634}},
             Case{"ball",
                  ball.get(),
                  {1.1722422827537358, 0.43505153355880111, -0.08825191122599034,
                   -0.87041592787721644, 0.37094357185976168, -0.30948014457990475,
                   0.77432001110241333, 0.27150818174006924, 0.69454558575656744}},
             Case{"drilled ball",
                  drilled.bodies.front().get(),
                  {1.5319743344326202, -0.51099205347075738, 0.081366930497707282,
                   0.3693301408211962, 0.97164028311139894, -0.88941137216720745,
                   0.14972144723471395, -1.0905448245877565, 0.94491317261021934}},
             Case{"drilled ball",
                  drilled.bodies.front().get(),
                  {2.0562540589818217, -0.73839018339929774, 1.147569911259267, 0.06417479226550489,
                   2.1567928813044359, 1.1842586580183261, 0.68868708002589574, -0.1210472894914723,
                   0.49870799257421383}},
             Case{"cone",
                  cone.get(),
                  {0.13386708435457384, -0.64763672643040238, -0.77882213711941861,
                   -1.1483244708211253, 0.87471018591253735, 0.45215932555512617,
                   0.90204437027875572, 0.70160243412345269, 1.2852624602021192}},
             Case{"cone",
                  cone.get(),
                  {2.1483399154974951, -0.57990048599589061, -0.35981590956993581,
                   -0.92020210662256829, 0.93989597243587364, -0.96043777147494958,
                   0.023413044901365063, -1.0149573551633519, 1.7082253892212336}},
             Case{"ring",
                  ring.get(),
                  {0.57542432500547114, 0.88061874513249316, 0.78731041369106813,
                   1.1008459725717816, 2.1474800020528777, 1.1843009401559275, 0.52455756892504646,
                   -0.8216606298154413, 1.3780382562164915}},
             Case{"ring",
                  ring.get(),
                  {0.84378811245615348, -0.95627046696491191, 0.8631246161987286,
                   -0.13501483294560582, 2.1771016157974827, -0.78263750128588105,
                   1.1858755818001512, 0.7641121231136464, 0.61835967863031316}},
         }) {
        SCOPED_TRACE(c.what);
        Mat4 m = Mat4::identity();
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                m.m[row][column] = c.rows[static_cast<std::size_t>(3 * row + column)];
            }
        }
        std::string problem;
        const auto copy = Pattern::transformed(*c.solid, m, &problem);
        EXPECT_EQ(problem, "");
        ASSERT_TRUE(topo::hasExactFaces(*copy));
        EXPECT_EQ(firstIssue(*copy), "");
        const MassProperties original = MassPropertiesCalculator::compute(*c.solid);
        const MassProperties props = MassPropertiesCalculator::compute(*copy);
        ASSERT_TRUE(props.valid) << props.problem;
        const double volume = original.volume * std::abs(m.determinant3());
        EXPECT_NEAR(props.volume, volume, 1e-8 * volume);
    }
}

// A part of a ball between two meridians, of any angle, stretched: its B-spline does not close, and
// each meridian starts at a pole, whose own u says nothing of which side of the gap it goes up.
TEST(ExactTransform, StretchedSectorsOfABallStayExact) {
    const Mat4 stretch = Mat4::scale({1.2, 0.8, 1.1});
    for (int k = 1; k < 32; ++k) {
        const double angle = 0.2 * k;
        SCOPED_TRACE(angle);
        const auto sector = hz::model::exact::makeSphereSector(hz::geo::Frame{}, 5.0, angle);
        ASSERT_NE(sector, nullptr);
        std::string problem;
        const auto copy = Pattern::transformed(*sector, stretch, &problem);
        EXPECT_EQ(problem, "");
        ASSERT_TRUE(topo::hasExactFaces(*copy));
        EXPECT_EQ(firstIssue(*copy), "");
        const MassProperties props = MassPropertiesCalculator::compute(*copy);
        ASSERT_TRUE(props.valid) << props.problem;
        const double volume = 2.0 / 3.0 * angle * 125.0 * stretch.determinant3();
        EXPECT_NEAR(props.volume, volume, 1e-9 * volume);
    }
}

// Each tolerance scales by the most the matrix stretches a length (its largest singular value),
// as a similarity's scale them by its scale: a shear of a half stretches by 1.2808.
TEST(ExactTransform, TolerancesScaleByTheMostTheMatrixStretches) {
    auto block = hz::model::exact::makeBlock({0, 0, 0}, {10, 20, 30});
    ASSERT_NE(block, nullptr);
    for (auto& e : block->edges()) e.tolerance = 0.25;
    for (auto& v : block->vertices()) v.tolerance = 0.5;
    const double stretch = std::sqrt((2.25 + std::sqrt(2.25 * 2.25 - 4.0)) / 2.0);
    std::string problem;
    const auto copy = Pattern::transformed(*block, shear(), &problem);
    ASSERT_TRUE(problem.empty()) << problem;
    for (const auto& e : copy->edges()) EXPECT_NEAR(e.tolerance, 0.25 * stretch, 1e-12);
    for (const auto& v : copy->vertices()) EXPECT_NEAR(v.tolerance, 0.5 * stretch, 1e-12);
}

// A matrix that flattens the solid leaves no exact geometry on the copy, and says why.
TEST(ExactTransform, ACopyThatCannotStayExactSaysWhy) {
    const auto cyl =
        hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
    std::string problem;
    const auto flat = Pattern::transformed(*cyl, Mat4::scale({1, 1, 0}), &problem);
    ASSERT_NE(flat, nullptr);
    EXPECT_NE(problem.find("flattens"), std::string::npos) << problem;
    EXPECT_FALSE(topo::hasExactFaces(*flat));
    for (const auto& e : flat->edges()) {
        EXPECT_EQ(e.exactCurve, nullptr);
        EXPECT_EQ(e.tolerance, 0.0);
        for (const topo::HalfEdge* he : {e.halfEdge, e.halfEdge->twin}) {
            EXPECT_EQ(he->pcurve, nullptr);
        }
    }
}

// One that fails when its faces and curves have been moved already (a course missing, a curve
// missing, a corner too far from the curves that end there) is left as clean: no surface, no curve,
// no course, no tolerance and nothing turned round, and why. The solid copied keeps all of its own.
TEST(ExactTransform, ACopyThatFailsLateKeepsNoExactForm) {
    const auto rod = [] {
        auto cyl =
            hz::model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
        for (auto& e : cyl->edges()) e.tolerance = 1e-4;
        for (auto& v : cyl->vertices()) v.tolerance = 1e-4;
        return cyl;
    };
    const auto sideOf = [](topo::Solid& cyl) {
        for (auto& f : cyl.faces()) {
            if (f.exactSurface->kind() == geo::SurfaceKind::Cylinder) return &f;
        }
        return static_cast<topo::Face*>(nullptr);
    };
    std::vector<std::pair<std::string, std::unique_ptr<topo::Solid>>> broken;
    broken.emplace_back("a half-edge of a face has no pcurve", rod());
    sideOf(*broken.back().second)->outerLoop->halfEdge->pcurve = nullptr;
    broken.emplace_back("an edge of a face has no exact curve", rod());
    sideOf(*broken.back().second)->outerLoop->halfEdge->edge->exactCurve = nullptr;
    broken.emplace_back("an edge's curve ends 2, beyond the limit of ", rod());
    broken.back().second->vertices().back().point += Vec3(1, 0, 0);
    for (const auto& [why, cyl] : broken) {
        SCOPED_TRACE(why);
        std::string problem;
        const auto copy = Pattern::transformed(*cyl, Mat4::scale({2, 1, 1}), &problem);
        ASSERT_NE(copy, nullptr);
        EXPECT_EQ(problem.rfind(why, 0), 0u) << problem;
        for (const auto& f : copy->faces()) {
            EXPECT_EQ(f.exactSurface, nullptr);
            EXPECT_FALSE(f.reversed);
        }
        for (const auto& v : copy->vertices()) EXPECT_EQ(v.tolerance, 0.0);
        for (const auto& e : copy->edges()) {
            EXPECT_EQ(e.exactCurve, nullptr);
            EXPECT_EQ(e.curveStart, 0.0);
            EXPECT_EQ(e.curveEnd, 0.0);
            EXPECT_EQ(e.tolerance, 0.0);
            for (const topo::HalfEdge* he : {e.halfEdge, e.halfEdge->twin}) {
                EXPECT_EQ(he->pcurve, nullptr);
                EXPECT_EQ(he->pcurveStart, 0.0);
                EXPECT_EQ(he->pcurveEnd, 0.0);
            }
        }
        for (const auto& f : cyl->faces()) EXPECT_NE(f.exactSurface, nullptr);
        for (const auto& e : cyl->edges()) EXPECT_EQ(e.tolerance, 1e-4);
    }
}

// A cone mirrored: each loop is reversed, and a loop through the apex that wrapped round the cone
// at a rim now wraps round it at the apex. The frustum (no apex), the cone whose seam runs up to
// its apex, and Unigraphics' cone with a VERTEX_LOOP at its apex: each mirrored copy validates,
// and measures as the original.
TEST(ExactTransform, AMirroredConeIsValid) {
    const struct {
        const char* what;
        std::string text;
    } cases[] = {{"the frustum", hz::step_text::frustum()},
                 {"the cone", hz::step_text::cone()},
                 {"the apex cone", hz::step_text::apexCone()}};
    for (const auto& c : cases) {
        SCOPED_TRACE(c.what);
        const auto cone = readOne(c.text);
        ASSERT_NE(cone, nullptr);
        ASSERT_EQ(firstIssue(*cone), "");
        const auto mirrored = Pattern::transformed(*cone, Mat4::scale({-1, 1, 1}));
        ASSERT_NE(mirrored, nullptr);
        ASSERT_TRUE(topo::hasExactFaces(*mirrored));
        EXPECT_EQ(firstIssue(*mirrored), "");
        const MassProperties before = MassPropertiesCalculator::compute(*cone);
        const MassProperties after = MassPropertiesCalculator::compute(*mirrored);
        ASSERT_TRUE(before.valid) << before.problem;
        ASSERT_TRUE(after.valid) << after.problem;
        EXPECT_NEAR(after.volume, before.volume, 1e-9 * before.volume);
    }
}
