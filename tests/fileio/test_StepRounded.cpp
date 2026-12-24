// A STEP file gives its numbers to so many decimals, and a part turned some odd way has every one
// of them rounded: the ends of a ball's seam stand beside its poles, a drill's tip beside its
// cone's, a B-spline's rim beside its surface. Such a file comes in as the part it is, with its
// volume to what its decimals leave, and is as sound when it is turned and moved again.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <regex>
#include <string>
#include <utility>
#include <vector>

#include "StepTestText.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

using hz::io::StepFormat;
using hz::math::Mat4;
using hz::math::Vec3;

namespace {

namespace geo = hz::geo;
namespace model = hz::model;
namespace topo = hz::topo;
namespace text = hz::step_text;

constexpr double kPi = hz::math::kPi;

std::vector<std::unique_ptr<topo::Solid>> read(const std::string& file) {
    hz::io::StepReadOptions options;
    options.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    return StepFormat::fromString(file, nullptr, nullptr, options);
}

/// A frame anywhere, turned any way.
geo::Frame anyFrame(std::mt19937& rng) {
    std::uniform_real_distribution<double> at(-1.0, 1.0);
    const auto vector = [&] {
        Vec3 v;
        do {
            v = {at(rng), at(rng), at(rng)};
        } while (!(v.length() > 0.1 && v.length() < 1.0));
        return v;
    };
    const Vec3 z = vector().normalized();
    Vec3 x = vector();
    while (z.cross(x).length() < 0.1) x = vector();
    return geo::Frame::fromAxis(vector() * 10.0, z, x);
}

/// @p file with each of its points and directions put in @p frame and written to @p decimals.
std::string writtenIn(const std::string& file, const geo::Frame& frame, int decimals) {
    static const std::regex triple(
        R"((CARTESIAN_POINT|DIRECTION)\('[^']*',\(([^(),]+),([^(),]+),([^(),]+)\)\))");
    std::string out;
    std::size_t last = 0;
    for (std::sregex_iterator m(file.begin(), file.end(), triple), end; m != end; ++m) {
        const auto number = [&](std::size_t k) {
            return std::strtod((*m)[k].str().c_str(), nullptr);
        };
        Vec3 v = frame.x * number(2) + frame.y * number(3) + frame.z * number(4);
        const std::string kind = (*m)[1].str();
        v = kind == "DIRECTION" ? v.normalized() : v + frame.origin;
        std::array<char, 200> numbers{};
        std::snprintf(numbers.data(), numbers.size(), "('',(%.*f,%.*f,%.*f))", decimals, v.x,
                      decimals, v.y, decimals, v.z);
        const auto at = static_cast<std::size_t>(m->position());
        out += file.substr(last, at - last) + kind + numbers.data();
        last = at + static_cast<std::size_t>(m->length());
    }
    return out + file.substr(last);
}

struct Part {
    std::string name;
    std::string file;
    double volume;
};

/// Parts with a pole or a tip that an edge ends at, or an edge on a B-spline.
std::vector<Part> parts() {
    const double tip = 1.8025818570826808;
    std::vector<Part> all{
        {"a ball", text::sphere(), 0.0},
        {"a block with a ball out of it", text::blockWithABall(), 0.0},
        {"a lune", text::lune(), 9.0 * kPi},
        {"a drill's point", text::drillPoint(), kPi * 9.0 * (10.0 + tip / 3.0)},
        {"a cone", text::cone(), 4.0 * kPi},
        {"a ball's cap", text::seamedCap(3), 0.0},
        {"a B-spline ball's cap", text::seamedCap(6, "#20,#21,#22", text::splineSphereSurface(10)),
         0.0},
        {"a B-spline cylinder", text::splineCylinder(), 2.0 * kPi},
    };
    for (Part& part : all) {
        if (part.volume != 0.0) continue;
        const auto solids = read(part.file);
        EXPECT_EQ(solids.size(), 1u) << part.name << ": " << StepFormat::lastError();
        if (solids.size() == 1) {
            part.volume = model::MassPropertiesCalculator::compute(*solids.front()).volume;
        }
    }
    return all;
}

}  // namespace

// Each part turned and moved twenty ways and written to nine, six and four decimals reads, sound,
// with its volume to twenty units of its last decimal. A ball with six decimals has its seam's
// ends a millionth beside its poles, and what the seam bounds, up one line and back by it, once
// came out nothing: a void in a block was lost, the block whole, and nothing said so.
TEST(StepRounded, APartWrittenToFewDecimalsHasItsVolume) {
    std::mt19937 rng(20260105);
    for (const Part& part : parts()) {
        for (const int decimals : {9, 6, 4}) {
            for (int way = 0; way < 20; ++way) {
                SCOPED_TRACE(part.name + " to " + std::to_string(decimals) + " decimals, way " +
                             std::to_string(way));
                const auto solids = read(writtenIn(part.file, anyFrame(rng), decimals));
                ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
                const auto measured = model::MassPropertiesCalculator::computeIdeal(*solids[0]);
                ASSERT_TRUE(measured.properties.valid) << measured.properties.problem;
                EXPECT_NEAR(measured.properties.volume / part.volume, 1.0,
                            20.0 * std::pow(10.0, -decimals));
            }
        }
    }
}

// What a gap in the file grew a tolerance to covers the gap still when the part is turned and
// moved, which changes it by its rounding.
TEST(StepRounded, ItIsAsSoundTurnedAndMoved) {
    std::mt19937 rng(7);
    for (const Part& part : parts()) {
        SCOPED_TRACE(part.name);
        const auto solids = read(writtenIn(part.file, anyFrame(rng), 4));
        ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
        for (int k = 1; k <= 20; ++k) {
            const auto moved = model::Pattern::transformed(
                *solids[0], Mat4::translation({3.1 * k, -7.7, 1.3}) * Mat4::rotationZ(0.37 * k) *
                                Mat4::rotationX(0.21 * k));
            const auto issues = model::checkExact(*moved, topo::exactTolerance(*moved));
            EXPECT_TRUE(issues.empty()) << "way " << k << ": " << issues.front().detail;
        }
    }
}

// The line to a drill's tip misses the cone's by up to a ten-thousandth of the part, by less than
// the resolution and by more: its volume is the drill's to the ninth digit or to what that leaves.
TEST(StepRounded, ALineThatMissesItsConesTip) {
    const std::string drill = text::drillPoint();
    const std::string tip = "(0.,0.,-1.8025818570826808)";
    const std::string down = "(-0.85716730070211233,0.,-0.51503807491005416)";
    ASSERT_NE(drill.find(tip), std::string::npos);
    ASSERT_NE(drill.find(down), std::string::npos);
    const double volume = kPi * 9.0 * (10.0 + 1.8025818570826808 / 3.0);
    std::mt19937 rng(8);
    std::uniform_real_distribution<double> angle(0.0, 2.0 * kPi);
    for (const double miss : {1e-9, 1e-7, 1e-6, 1e-5, 1e-4}) {
        for (int way = 0; way < 20; ++way) {
            SCOPED_TRACE(std::to_string(miss) + ", way " + std::to_string(way));
            const double a = angle(rng);
            const Vec3 to{miss * std::cos(a), miss * std::sin(a), -1.8025818570826808};
            const Vec3 along = (to - Vec3{3.0, 0.0, 0.0}).normalized();
            const auto triple = [](const Vec3& v) {
                return "(" + text::real(v.x) + "," + text::real(v.y) + "," + text::real(v.z) + ")";
            };
            std::string file = drill;
            file.replace(file.find(tip), tip.size(), triple(to));
            file.replace(file.find(down), down.size(), triple(along));
            const auto solids = read(writtenIn(file, anyFrame(rng), 15));
            ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
            const auto measured = model::MassPropertiesCalculator::computeIdeal(*solids[0]);
            ASSERT_TRUE(measured.properties.valid) << measured.properties.problem;
            EXPECT_NEAR(measured.properties.volume / volume, 1.0, 1e-9 + measured.estimatedError);
        }
    }
}

// A ball whose sphere leans: its seam, drawn down the unleaned one, ends beside its poles by as
// much. By a thousandth of a turn it is the ball; by more it is none, and never one of no volume.
TEST(StepRounded, ABallThatLeans) {
    const std::string up = "#2 = DIRECTION('',(0.,0.,1.));";
    const std::string ball = text::sphere();
    ASSERT_NE(ball.find(up), std::string::npos);
    const double volume = 4.0 / 3.0 * kPi * 1.5 * 1.5 * 1.5;
    for (const double lean : {1e-9, 1e-7, 1e-5, 1e-4, 1e-3, 1e-2, 0.3, 1.0}) {
        for (const bool seamsWay : {true, false}) {
            SCOPED_TRACE(std::to_string(lean) + (seamsWay ? " along the seam" : " across it"));
            const std::string sine = text::real(std::sin(lean));
            std::string file = ball;
            file.replace(file.find(up), up.size(),
                         "#2 = DIRECTION('',(" + (seamsWay ? sine + ",0." : "0.," + sine) + "," +
                             text::real(std::cos(lean)) + "));");
            const auto solids = read(file);
            if (solids.empty()) {
                EXPECT_GT(lean, 5e-3) << StepFormat::lastError();
                continue;
            }
            const auto measured = model::MassPropertiesCalculator::computeIdeal(*solids[0]);
            ASSERT_TRUE(measured.properties.valid) << measured.properties.problem;
            EXPECT_NEAR(measured.properties.volume / volume, 1.0, 1e-6);
        }
    }
}

// A ball whose seam starts and ends at one of its poles goes past it, over the ball twice: no
// solid, and left out.
TEST(StepRounded, ABallWhoseSeamEndsTwiceAtOnePoleIsLeftOut) {
    std::string file = text::sphere();
    const std::string south = "#7 = VERTEX_POINT('',#6)";
    ASSERT_NE(file.find(south), std::string::npos);
    file.replace(file.find(south), south.size(), "#7 = VERTEX_POINT('',#8)");
    EXPECT_TRUE(read(file).empty());
    EXPECT_NE(StepFormat::lastError(), "");
}
