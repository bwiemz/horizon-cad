#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/UndoStack.h"
#include "horizon/math/Constants.h"
#include "horizon/scripting/ScriptContext.h"
#include "horizon/scripting/ScriptEngine.h"

// The embedded interpreter is never finalized (see ScriptEngine.cpp), so its
// process-lifetime allocations are reported by LeakSanitizer at exit. Disable
// *leak* detection for this binary while keeping every other AddressSanitizer
// check (use after free, buffer overflow) active; the use-after-free tests
// below depend on those. A harmless no-op outside GCC/Clang ASan builds.
#if defined(__SANITIZE_ADDRESS__)
#define HZ_ASAN_ACTIVE 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define HZ_ASAN_ACTIVE 1
#endif
#endif
#ifdef HZ_ASAN_ACTIVE
extern "C" const char* __lsan_default_options() {
    return "detect_leaks=0";
}
#endif

using hz::script::ScriptContext;
using hz::script::ScriptEngine;

// ---------------------------------------------------------------------------
// Interpreter basics
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, RunsPythonAndCapturesStdout) {
    ScriptEngine engine;
    auto res = engine.run("print(6 * 7)");
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "42\n");
    EXPECT_TRUE(res.error.empty());
}

TEST(ScriptEngineTest, SyntaxErrorReportedNotThrown) {
    ScriptEngine engine;
    auto res = engine.run("this is not python");
    EXPECT_FALSE(res.ok);
    EXPECT_FALSE(res.error.empty());
}

TEST(ScriptEngineTest, RuntimeExceptionReported) {
    ScriptEngine engine;
    auto res = engine.run("raise ValueError('boom')");
    EXPECT_FALSE(res.ok);
    EXPECT_NE(res.error.find("boom"), std::string::npos);
}

TEST(ScriptEngineTest, GlobalsPersistAcrossRuns) {
    ScriptEngine engine;
    ASSERT_TRUE(engine.run("counter = 10").ok);
    auto res = engine.run("counter += 5\nprint(counter)");
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "15\n");
}

TEST(ScriptEngineTest, EvalReturnsRepr) {
    ScriptEngine engine;
    auto res = engine.eval("2 ** 8");
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.value, "256");
}

// ---------------------------------------------------------------------------
// horizon API module — math + reference geometry
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, Vec3Binding) {
    ScriptEngine engine;
    auto res = engine.run(R"(
import horizon as hz
a = hz.Vec3(1, 2, 3)
b = hz.Vec3(4, 5, 6)
c = a + b
print(c.x, c.y, c.z)
print(round(hz.Vec3(3, 4, 0).length(), 3))
)");
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "5.0 7.0 9.0\n5.0\n");
}

TEST(ScriptEngineTest, ReferenceGeometryBinding) {
    ScriptEngine engine;
    auto res = engine.run(R"(
import horizon as hz
p = hz.plane_through_points(hz.Vec3(0, 0, 0), hz.Vec3(1, 0, 0), hz.Vec3(0, 1, 0))
print(round(p.normal.z, 3))
bad = hz.plane_through_points(hz.Vec3(0, 0, 0), hz.Vec3(1, 0, 0), hz.Vec3(2, 0, 0))
print(bad is None)
)");
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "1.0\nTrue\n");
}

// ---------------------------------------------------------------------------
// horizon API module — document authoring
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, ScriptBuildsBox) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(R"(
import horizon as hz
i = doc.add_rectangle_sketch(4.0, 3.0)
doc.add_extrude(i, hz.Vec3(0, 0, 1), 2.0)
doc.rebuild()
print(doc.solid_face_count())
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "6\n");
    EXPECT_EQ(doc.featureTree().featureCount(), 1u);
    ASSERT_NE(doc.solid(), nullptr);
    EXPECT_EQ(doc.solid()->faceCount(), 6u);
}

TEST(ScriptEngineTest, ScriptBuildsLinearPattern) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(R"(
import horizon as hz
i = doc.add_rectangle_sketch(2.0, 2.0)
doc.add_extrude(i, hz.Vec3(0, 0, 1), 2.0)
doc.add_linear_pattern(hz.Vec3(1, 0, 0), 5.0, 3)
doc.rebuild()
print(doc.solid_shell_count())
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "3\n");
    ASSERT_NE(doc.solid(), nullptr);
    EXPECT_EQ(doc.solid()->shellCount(), 3u);
}

TEST(ScriptEngineTest, ScriptBuildsPrimitive) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(R"(
doc.add_box(4.0, 4.0, 4.0)
doc.rebuild()
print(doc.solid_face_count(), round(doc.mass_properties().volume, 1))
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "6 64.0\n");  // box 4^3 = volume 64
}

TEST(ScriptEngineTest, ScriptListsEdges) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    ScriptEngine engine;
    auto res = engine.run(R"(
print(len(doc.edges()))
doc.add_box(20, 10, 5)
doc.rebuild()
edges = doc.edges()
top = [e for e in edges if e.straight and e.start.z == 5 and e.end.z == 5]
print(len(edges), len(top), sorted(round(e.length, 9) for e in top))
one = top[0]
print(one.name.count('edge:'), len(one.beside), abs(one.middle.z - 5) < 1e-12)
print(repr(one).startswith("Edge('" + one.name))
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "0\n12 4 [10.0, 10.0, 20.0, 20.0]\n1 2 True\nTrue\n");
}

// One radius for each of a list of edges, radii along them, or each its own.
TEST(ScriptEngineTest, ScriptRoundsEdges) {
    const auto lost = [](double a, double b, double length) {
        return (1.0 - hz::math::kPi / 4.0) * length * (a * a + a * b + b * b) / 3.0;
    };
    const std::vector<std::pair<std::string, double>> rounds = {
        {"doc.add_fillet([a, b], 2)", 2 * lost(2, 2, 20)},
        {"doc.add_fillet([a, b], [(0, 1), (1, 3)])", 2 * lost(1, 3, 20)},
        {"doc.add_fillet([a], radius=[(0, 1), (0.25, 3), (1, 2)])", lost(1, 3, 5) + lost(3, 2, 15)},
        {"doc.add_fillet({a: 1.5, b: [(0, 1), (1, 3)]})", lost(1.5, 1.5, 20) + lost(1, 3, 20)},
        {"doc.add_fillet({a: 1.5, b: 2})", lost(1.5, 1.5, 20) + lost(2, 2, 20)}};
    for (const auto& [round, taken] : rounds) {
        SCOPED_TRACE(round);
        hz::doc::Document doc;
        doc.setType(hz::doc::DocumentType::Part);
        ScriptContext ctx(doc);
        ScriptEngine engine;
        auto res = engine.run(
            "doc.add_box(20, 20, 10)\ndoc.rebuild()\n"
            "a, b = [e.name for e in doc.edges() if e.start.z == e.end.z == 10 and "
            "e.start.x == e.end.x]\n" +
                round + "\nassert doc.rebuild(), doc.last_error()\n",
            &ctx);
        ASSERT_TRUE(res.ok) << res.error;
        EXPECT_NEAR(ctx.massProperties().volume, 4000.0 - taken, 1e-7);
        doc.undoStack().undo();
        doc.rebuildModel();
        EXPECT_NEAR(ctx.massProperties().volume, 4000.0, 1e-7) << "one step to undo";
    }
}

// The first of the radii is where the edge starts, as edges() says.
TEST(ScriptEngineTest, AScriptsRadiiGoFromTheEdgesStart) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    ScriptEngine engine;
    auto res = engine.run(R"(
doc.add_box(20, 20, 10)
doc.rebuild()
one = next(e for e in doc.edges() if e.start.z == e.end.z == 10 and e.start.x == e.end.x)
doc.add_fillet([one.name], [(0, 1), (1, 4)])
assert doc.rebuild(), doc.last_error()
# More is gone where it is larger.
gone = doc.mass_properties().center_of_mass.y - 10
print((gone < 0) == (one.end.y > one.start.y), abs(gone) > 0.01)
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True True\n");
}

TEST(ScriptEngineTest, AFilletThatCannotBeSaysWhy) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    ScriptEngine engine;
    EXPECT_NE(engine.run("doc.add_fillet(['x'], 1)", &ctx).error.find("there is no solid"),
              std::string::npos);
    ASSERT_TRUE(engine
                    .run("doc.add_box(20, 20, 10)\ndoc.rebuild()\n"
                         "a = doc.edges()[0].name\n",
                         &ctx)
                    .ok);
    const std::vector<std::pair<std::string, std::string>> refused = {
        {"['x'], 1", "has no edge 'x'"},
        {"[], 1", "no edge is given"},
        {"{}", "no edge is given"},
        {"[a], 0", "must be more than 0"},
        {"[a], float('nan')", "must be more than 0"},
        {"[a], []", "must go from 0"},
        {"[a], [(0, 1), (0.5, 2)]", "must go from 0"},
        {"[a], [(0, 1), (0.5, -2), (1, 1)]", "must be more than 0"},
        {"[a], [(0, 1), (1.5, 2), (1, 1)]", "from 0, its start, to 1"},
        {"[a], 'wide'", "incompatible function arguments"},
        {"a, 1", "incompatible function arguments"}};
    for (const auto& [given, why] : refused) {
        const auto res = engine.run("doc.add_fillet(" + given + ")", &ctx);
        EXPECT_FALSE(res.ok) << given;
        EXPECT_NE(res.error.find(why), std::string::npos) << given << ": " << res.error;
    }
    EXPECT_EQ(ctx.featureCount(), 1);
    // One that is too large is refused by the build, as in the window.
    EXPECT_TRUE(engine.run("doc.add_fillet([a], 50)", &ctx).ok);
    EXPECT_FALSE(ctx.rebuild());
    EXPECT_NE(ctx.lastError().find("cannot be rounded by 50"), std::string::npos)
        << ctx.lastError();
}

TEST(ScriptEngineTest, ScriptQueriesMassProperties) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(R"(
import horizon as hz
i = doc.add_rectangle_sketch(2.0, 2.0)
doc.add_extrude(i, hz.Vec3(0, 0, 1), 3.0)
doc.rebuild()
mp = doc.mass_properties()          # unit density
mp2 = doc.mass_properties(2.0)      # density 2
print(round(mp.volume, 3), round(mp.mass, 3), round(mp.center_of_mass.z, 3))
print(round(mp2.mass, 3), mp.valid)
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    // Box 2x2x3: volume 12, unit mass 12, centroid z = 1.5; density 2 -> mass 24.
    EXPECT_EQ(res.output, "12.0 12.0 1.5\n24.0 True\n");
}

// A script measures a part as the window does, by its exact faces: a cylinder of radius 5 and
// height 10 to its closed form, 25 pi 10.
TEST(Scripting, MassOfAPrimitivePartIsExact) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(R"(
doc.add_cylinder(5.0, 10.0)
doc.rebuild()
mp = doc.mass_properties()
print(repr(mp.volume), mp.valid)
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    ASSERT_NE(doc.solid(), nullptr) << doc.partNote();
    std::istringstream said(res.output);
    double volume = 0.0;
    std::string valid;
    said >> volume >> valid;
    const double exact = hz::math::kPi * 25.0 * 10.0;
    EXPECT_NEAR(volume, exact, 1e-9 * exact) << res.output;
    EXPECT_EQ(valid, "True") << res.output;
}

TEST(ScriptEngineTest, ScriptAddsTransparentDatum) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(R"(
import horizon as hz
doc.add_datum_plane(hz.Vec3(0, 0, 5), hz.Vec3(0, 0, 1), hz.Vec3(1, 0, 0))
i = doc.add_rectangle_sketch(3.0, 3.0)
doc.add_extrude(i, hz.Vec3(0, 0, 1), 1.0)
doc.rebuild()
print(doc.feature_count(), doc.solid_face_count())
)",
                          &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    // 2 features (datum + extrude); the datum does not add faces.
    EXPECT_EQ(res.output, "2 6\n");
}

// A round side is one face, however finely it is drawn.
TEST(ScriptEngineTest, ACylinderHasThreeFaces) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    ScriptEngine engine;
    auto res = engine.run(
        "doc.add_cylinder(2.0, 5.0)\n"
        "doc.rebuild()\n"
        "print(doc.solid_face_count())\n",
        &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "3\n");
}

TEST(ScriptEngineTest, ScriptExportsDrawingDxf) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    // generic_string() uses forward slashes, so the path embeds safely in the
    // Python string literal on every platform.
    const std::string path =
        (std::filesystem::temp_directory_path() / "hz_test_script_drawing.dxf").generic_string();
    std::remove(path.c_str());

    ScriptEngine engine;
    const std::string script =
        "doc.add_box(6.0, 4.0, 2.0)\n"
        "doc.rebuild()\n"
        "print(doc.export_drawing_dxf('" +
        path + "'))\n";
    auto res = engine.run(script.c_str(), &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\n");
    EXPECT_TRUE(std::filesystem::exists(path));
    EXPECT_GT(std::filesystem::file_size(path), 0u);

    std::remove(path.c_str());
}

// The drawing's lines are the part's own: a cylinder's ends are circles, not chords.
TEST(ScriptEngineTest, AScriptsDrawingOfACylinderHasCircles) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    const std::string path =
        (std::filesystem::temp_directory_path() / "hz_test_script_cylinder.dxf").generic_string();
    std::remove(path.c_str());

    ScriptEngine engine;
    auto res =
        engine.run("doc.add_cylinder(3.0, 10.0)\ndoc.rebuild()\nprint(doc.export_drawing_dxf('" +
                       path + "'))\n",
                   &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\n");
    std::ifstream in(path);
    const std::string text(std::istreambuf_iterator<char>(in), {});
    const auto countOf = [&text](const std::string& entity) {
        int count = 0;
        for (std::size_t at = text.find(entity); at != std::string::npos;
             at = text.find(entity, at + 1)) {
            ++count;
        }
        return count;
    };
    EXPECT_EQ(countOf("\nCIRCLE\n"), 1) << "seen from the top";
    EXPECT_GE(countOf("\nELLIPSE\n"), 1) << "on the isometric view";
    in.close();
    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// horizon API module — sheet metal
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, SheetMetalBendAllowance) {
    ScriptEngine engine;
    // Compare against the analytical value in Python to avoid float-format
    // fragility, printing a single boolean.
    const std::string script =
        "import math\n"
        "p = horizon.SheetMetalParams(thickness=2.0, bend_radius=3.0, k_factor=0.44)\n"
        "ba = horizon.bend_allowance(math.pi / 2, p)\n"
        "expected = (math.pi / 2) * (3.0 + 0.44 * 2.0)\n"
        "print(abs(ba - expected) < 1e-9 and p.is_valid())\n";
    auto res = engine.run(script);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\n");
}

TEST(ScriptEngineTest, SheetMetalDevelopedLength) {
    ScriptEngine engine;
    const std::string script =
        "import math\n"
        "p = horizon.SheetMetalParams(1.0, 1.0, 0.5)\n"
        "strip = horizon.SheetMetalStrip(segments=[10.0, 10.0, 10.0],\n"
        "                                bend_angles=[math.pi/2, math.pi/2])\n"
        "length = horizon.developed_length(strip, p)\n"
        "expected = 30.0 + 2.0 * (math.pi / 2) * 1.5\n"
        "print(abs(length - expected) < 1e-9)\n";
    auto res = engine.run(script);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\n");
}

// ---------------------------------------------------------------------------
// horizon API — CAM (toolpaths, G-code, feeds & speeds)
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, CamToolpathsAndGcode) {
    ScriptEngine engine;
    const std::string script =
        "import math\n"
        "sq = [horizon.Vec2(0, 0), horizon.Vec2(10, 0), horizon.Vec2(10, 10), horizon.Vec2(0, "
        "10)]\n"
        "c = horizon.cam_contour(sq, cut_depth=-2.0, safe_z=5.0, feed=100.0, closed=True)\n"
        "print(abs(c.cutting_length() - 47.0) < 1e-9)\n"  // 40 perimeter + 7 plunge
        "g = horizon.cam_gcode(c, spindle_rpm=12000.0)\n"
        "print('S12000 M3' in g and g.endswith('M5\\nM30\\n'))\n"
        "pk = horizon.cam_pocket_rect(horizon.Vec2(0, 0), horizon.Vec2(100, 100),\n"
        "                             tool_radius=5.0, stepover=10.0, cut_depth=-2.0,\n"
        "                             safe_z=5.0, feed=100.0)\n"
        "print(pk.move_count() == 22)\n"
        "rpm = horizon.spindle_rpm(100.0, 10.0)\n"
        "print(abs(rpm - 1000.0 * 100.0 / (math.pi * 10.0)) < 1e-6)\n"
        "print(abs(horizon.feed_rate(rpm, 2, 0.05) - rpm * 2 * 0.05) < 1e-9)\n";
    auto res = engine.run(script);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\nTrue\nTrue\nTrue\nTrue\n");
}

// ---------------------------------------------------------------------------
// horizon API — stress-life fatigue
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, FatigueSafetyFactor) {
    ScriptEngine engine;
    // Steel S-N curve from Su = 500 MPa (Se = 250 MPa). A fully-reversed load at
    // half the endurance limit has a safety factor of 2; a tensile mean lowers it.
    const std::string script =
        "import math\n"
        "sn = horizon.SNCurve.steel(500e6)\n"
        "print(sn.is_valid())\n"
        "print(abs(horizon.fatigue_safety_factor(sn, sn.endurance_limit, 0.0) - 1.0) < 1e-9)\n"
        "print(abs(horizon.fatigue_safety_factor(sn, 0.5 * sn.endurance_limit, 0.0) - 2.0) < "
        "1e-9)\n"
        "print(math.isinf(horizon.cycles_to_failure(sn, 0.4 * 500e6)))\n";
    auto res = engine.run(script);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\nTrue\nTrue\nTrue\n");
}

// ---------------------------------------------------------------------------
// horizon API — FEA static analysis on the document's solid
// ---------------------------------------------------------------------------

TEST(ScriptEngineTest, StaticAnalysisOnSolid) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    // A steel bar (10 x 1 x 1) pulled axially: delta = FL/(A E) is recovered as
    // the peak displacement, and the stress is non-zero.
    ScriptEngine engine;
    const std::string script =
        "doc.add_box(10.0, 1.0, 1.0)\n"
        "doc.rebuild()\n"
        "E = 200e9\n"
        "F = 1.0e6\n"
        "r = doc.static_analysis(force=F, youngs_modulus=E, poisson_ratio=0.3,\n"
        "                        axis=0, resolution=6)\n"
        "expected = F * 10.0 / (1.0 * E)\n"
        "print(r.converged)\n"
        "print(abs(r.max_displacement - expected) < 0.1 * expected)\n"
        "print(r.max_von_mises > 0.0)\n";
    auto res = engine.run(script, &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\nTrue\nTrue\n");
}

TEST(ScriptEngineTest, StaticAnalysisWithoutSolidDoesNotConverge) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(
        "r = doc.static_analysis(force=1.0, youngs_modulus=200e9)\nprint(r.converged)\n", &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "False\n");
}

TEST(ScriptEngineTest, ModalAnalysisOnSolid) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    // A steel bar fixed at one end has strictly positive, ascending natural
    // frequencies. The list is returned as a plain Python list of floats.
    ScriptEngine engine;
    const std::string script =
        "doc.add_box(10.0, 1.0, 1.0)\n"
        "doc.rebuild()\n"
        "r = doc.modal_analysis(youngs_modulus=200e9, poisson_ratio=0.3, density=7850.0,\n"
        "                       axis=0, num_modes=4, resolution=4)\n"
        "f = r.natural_frequencies\n"
        "print(r.converged)\n"
        "print(len(f) == 4)\n"
        "print(f[0] > 0.0)\n"
        "print(all(f[i] >= f[i - 1] - 1e-6 for i in range(1, len(f))))\n";
    auto res = engine.run(script, &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\nTrue\nTrue\nTrue\n");
}

TEST(ScriptEngineTest, ModalAnalysisWithoutSolidDoesNotConverge) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(
        "r = doc.modal_analysis(youngs_modulus=200e9)\n"
        "print(r.converged)\nprint(len(r.natural_frequencies))\n",
        &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "False\n0\n");
}

TEST(ScriptEngineTest, ThermalAnalysisOnSolid) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    // Hold the x=0 face at 0 and the x=L face at 100; steady 1-D conduction gives
    // a linear profile, so min=0, max=100, and |q| = k*dT/L is uniform.
    ScriptEngine engine;
    const std::string script =
        "doc.add_box(10.0, 2.0, 2.0)\n"
        "doc.rebuild()\n"
        "r = doc.thermal_analysis(conductivity=50.0, hot_temperature=100.0,\n"
        "                         cold_temperature=0.0, axis=0, resolution=4)\n"
        "print(r.converged)\n"
        "print(abs(r.max_temperature - 100.0) < 1e-6)\n"
        "print(abs(r.min_temperature - 0.0) < 1e-6)\n"
        "print(abs(r.max_flux - 50.0 * 100.0 / 10.0) < 1e-3)\n";
    auto res = engine.run(script, &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True\nTrue\nTrue\nTrue\n");
}

TEST(ScriptEngineTest, ThermalAnalysisWithoutSolidDoesNotConverge) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(
        "r = doc.thermal_analysis(conductivity=50.0, hot_temperature=100.0)\n"
        "print(r.converged)\n",
        &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "False\n");
}

// ---------------------------------------------------------------------------
// `doc` lives only as long as its run (Phase 120)
// ---------------------------------------------------------------------------

// `doc` was left in the globals after a run, pointing at a context the caller
// then destroyed; the next run could use it. It is now gone when the run ends.
TEST(ScriptEngineTest, DocIsRemovedWhenTheRunEnds) {
    ScriptEngine engine;
    {
        hz::doc::Document doc;
        doc.setType(hz::doc::DocumentType::Part);
        ScriptContext ctx(doc);
        auto res = engine.run("print(doc.feature_count())", &ctx);
        ASSERT_TRUE(res.ok) << res.error;
        EXPECT_EQ(res.output, "0\n");
    }
    auto res = engine.run("print('doc' in globals())");
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "False\n");
}

// A script that keeps `doc` under another name cannot use it once its run is
// over: the call raises instead of reaching the destroyed context (which
// AddressSanitizer would report as a use after free).
TEST(ScriptEngineTest, AKeptDocIsCutOffAfterItsRun) {
    ScriptEngine engine;
    {
        hz::doc::Document doc;
        doc.setType(hz::doc::DocumentType::Part);
        ScriptContext ctx(doc);
        ASSERT_TRUE(engine.run("kept = doc\nkept_list = [doc]", &ctx).ok);
    }
    for (const char* use : {"kept.feature_count()", "kept_list[0].add_box(1.0, 1.0, 1.0)"}) {
        auto res = engine.run(use);
        EXPECT_FALSE(res.ok) << use;
        EXPECT_NE(res.error.find("no longer available"), std::string::npos) << res.error;
    }

    // A new run gets a working `doc` again, while the kept one stays cut off.
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    auto res = engine.run("doc.add_box(1.0, 2.0, 3.0)\nprint(doc.feature_count())", &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "1\n");
    EXPECT_FALSE(engine.run("kept.feature_count()", &ctx).ok);
}

// The run's scope is undone when the script fails too: its output is kept and
// `doc` is removed, from run() and eval() alike.
TEST(ScriptEngineTest, AFailedRunStillEndsItsScope) {
    ScriptEngine engine;
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);
    auto failed = engine.run("print('before')\nraise ValueError('boom')", &ctx);
    EXPECT_FALSE(failed.ok);
    EXPECT_EQ(failed.output, "before\n");
    EXPECT_EQ(engine.eval("'doc' in globals()").value, "False");

    EXPECT_FALSE(engine.eval("doc.no_such_method()", &ctx).ok);
    EXPECT_EQ(engine.eval("'doc' in globals()").value, "False");
}

// A script cannot make a document of its own: the type has no constructor.
TEST(ScriptEngineTest, ScriptsCannotConstructADocument) {
    ScriptEngine engine;
    auto res = engine.run("horizon.Document()");
    EXPECT_FALSE(res.ok);
}

// ---------------------------------------------------------------------------
// FEA runs only where its mesh is the solid (Phase 121)
// ---------------------------------------------------------------------------

// The analyses mesh the solid's bounding box. A cylinder is not its box, so
// they refuse it and say why, where they used to report the box's results.
// (Re-baselined for Task 10: what fills the box is measured as the part is,
// exactly: pi/4 of it, 79%, where its 32 facets filled 78%.)
TEST(ScriptEngineTest, AnalysesRefuseASolidThatIsNotABox) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(
        "doc.add_cylinder(1.0, 10.0)\n"
        "doc.rebuild()\n"
        "results = [doc.static_analysis(force=1000.0, youngs_modulus=200e9),\n"
        "           doc.modal_analysis(youngs_modulus=200e9),\n"
        "           doc.thermal_analysis(conductivity=50.0, hot_temperature=100.0)]\n"
        "for r in results:\n"
        "    print(r.converged, 'axis-aligned box' in r.error)\n"
        "print(results[0].error)\n",
        &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output.substr(0, 33), "False True\nFalse True\nFalse True\n") << res.output;
    // A unit-radius cylinder fills pi/4 of its box.
    EXPECT_NE(res.output.find("fills 79% of its box"), std::string::npos) << res.output;
}

TEST(ScriptEngineTest, AnalysesOfABoxRunAndSayNothingIsWrong) {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    ScriptContext ctx(doc);

    ScriptEngine engine;
    auto res = engine.run(
        "doc.add_box(10.0, 1.0, 1.0)\n"
        "doc.rebuild()\n"
        "r = doc.static_analysis(force=1000.0, youngs_modulus=200e9)\n"
        "print(r.converged, repr(r.error))\n"
        "print(repr(doc.thermal_analysis(conductivity=5.0, hot_temperature=1.0).error))\n",
        &ctx);
    ASSERT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.output, "True ''\n''\n");
}
