// Curved STEP faces read, cut into flat ones where they must be (Phase 141, what an import that
// cannot be read exactly is made of), and written: a cylinder, cone, sphere or torus as a file
// describes it, a face bounded by circles and a seam, a pole a vertex.

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "../Solids.h"
#include "StepTestText.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/ImportReport.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

namespace fs = std::filesystem;
using hz::io::StepFormat;
using hz::model::MassPropertiesCalculator;
using hz::step_text::alibreTube;
using hz::step_text::bandCylinder;
using hz::step_text::cone;
using hz::step_text::sphere;
using hz::step_text::torus;

namespace {

/// These files name no length unit, as hand-written ones often do: read in
/// millimetres, as the user reading one is asked to choose.
hz::io::StepReadOptions inMillimetres() {
    hz::io::StepReadOptions options;
    options.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    return options;
}

constexpr double kPi = std::numbers::pi;

std::string step(const std::string& data, const std::string& units = {}) {
    return "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n" + units +
           data + "ENDSEC;\nEND-ISO-10303-21;\n";
}

/// A cylinder of radius 1 and height 2, as OpenCASCADE writes one: V = 2,
/// E = 3, F = 3, each cap bounded by one circle.
std::string cylinder() {
    return step(R"(#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = DIRECTION('',(0.,0.,1.));
#3 = DIRECTION('',(0.,1.,0.));
#4 = AXIS2_PLACEMENT_3D('',#1,#2,#3);
#5 = CIRCLE('',#4,1.);
#6 = CARTESIAN_POINT('',(1.,0.,0.));
#7 = VERTEX_POINT('',#6);
#8 = CARTESIAN_POINT('',(0.,0.,2.));
#9 = DIRECTION('',(1.,0.,0.));
#10 = AXIS2_PLACEMENT_3D('',#8,#2,#9);
#11 = CIRCLE('',#10,1.);
#12 = CARTESIAN_POINT('',(1.,0.,2.));
#13 = VERTEX_POINT('',#12);
#14 = EDGE_CURVE('',#7,#7,#5,.T.);
#15 = EDGE_CURVE('',#13,#13,#11,.T.);
#16 = LINE('',#6,VECTOR('',#2,1.));
#17 = SURFACE_CURVE('',#16,(),.CURVE_3D.);
#18 = EDGE_CURVE('',#7,#13,#17,.T.);
#19 = AXIS2_PLACEMENT_3D('',#1,#2,#9);
#20 = CYLINDRICAL_SURFACE('',#19,1.);
#21 = ORIENTED_EDGE('',*,*,#14,.T.);
#22 = ORIENTED_EDGE('',*,*,#18,.T.);
#23 = ORIENTED_EDGE('',*,*,#15,.F.);
#24 = ORIENTED_EDGE('',*,*,#18,.F.);
#25 = EDGE_LOOP('',(#21,#22,#23,#24));
#26 = FACE_OUTER_BOUND('',#25,.T.);
#27 = ADVANCED_FACE('',(#26),#20,.T.);
#28 = AXIS2_PLACEMENT_3D('',#8,#2,$);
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
#41 = MANIFOLD_SOLID_BREP('cylinder',#40);
)");
}

std::string fixture(const std::string& name) {
    std::ifstream in(fs::path(HZ_STEP_FIXTURE_DIR) / "import_ok" / name, std::ios::binary);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
}

/// @p text read, its one solid measured on its exact faces, and cut into facets.
struct Measured {
    hz::model::MassProperties exact;
    double inFacets = 0.0;  ///< the volume that its facets hold
    size_t outlined = 0;    ///< its curved faces that are one facet, their outline
};

Measured measure(const std::string& text) {
    Measured m;
    const auto solids = StepFormat::fromString(text, nullptr, nullptr, inMillimetres());
    EXPECT_EQ(solids.size(), 1u) << StepFormat::lastError();
    if (solids.size() != 1) return m;
    m.exact = MassPropertiesCalculator::compute(*solids[0]);
    EXPECT_TRUE(m.exact.valid) << m.exact.problem;
    const auto faceted = hz::model::facetCurved(*solids[0]);
    EXPECT_NE(faceted.solid, nullptr) << faceted.error;
    if (!faceted.solid) return m;
    EXPECT_TRUE(faceted.solid->isValid()) << faceted.solid->validationReport();
    m.inFacets = hz::topo::signedVolume(*faceted.solid);
    m.outlined = faceted.outlined.size();
    return m;
}

void expectRelative(double actual, double expected, double relative, const char* what) {
    EXPECT_NEAR(actual, expected, relative * std::abs(expected)) << what;
}

}  // namespace

// The caps of a cylinder are bounded by one circle each. In facets they are polygons, and its
// volume the 32-gon prism's, exactly.
TEST(StepCurvedTest, AnOccStyleCylinderHasTheRightVolumeBothWays) {
    const auto m = measure(cylinder());
    const double prism = 16.0 * std::sin(2.0 * kPi / 32.0) * 2.0;  // (n/2) r^2 sin(2 pi / n) h
    EXPECT_NEAR(m.inFacets, prism, 1e-9);
    expectRelative(m.exact.volume, 2.0 * kPi, 1e-9, "the cylinder");
    expectRelative(m.exact.surfaceArea, 2.0 * kPi * 2.0 + 2.0 * kPi, 1e-9, "its area");
    EXPECT_EQ(m.outlined, 0u);
}

TEST(StepCurvedTest, AConeIsReadAndMeasured) {
    const auto m = measure(cone());
    expectRelative(m.exact.volume, kPi * 4.0 * 3.0 / 3.0, 1e-9, "the cone");
    expectRelative(m.exact.surfaceArea, kPi * 4.0 + kPi * 2.0 * std::sqrt(13.0), 1e-9, "its area");
    expectRelative(m.inFacets, kPi * 4.0, 0.01, "its facets, within 1 %");
}

TEST(StepCurvedTest, ASphereIsReadAndMeasured) {
    const auto m = measure(sphere());
    expectRelative(m.exact.volume, 4.0 / 3.0 * kPi * 3.375, 1e-9, "the sphere");
    expectRelative(m.exact.surfaceArea, 4.0 * kPi * 2.25, 1e-9, "its area");
    expectRelative(m.inFacets, 4.0 / 3.0 * kPi * 3.375, 0.02, "its facets, within 2 %");
}

TEST(StepCurvedTest, ATorusIsReadAndMeasured) {
    const auto m = measure(torus());
    expectRelative(m.exact.volume, 2.0 * kPi * kPi * 4.0, 1e-9, "the torus");
    expectRelative(m.exact.surfaceArea, 4.0 * kPi * kPi * 4.0, 1e-9, "its area");
    expectRelative(m.inFacets, 2.0 * kPi * kPi * 4.0, 0.02, "its facets, within 2 %");
}

// A semi-angle in degrees is read in degrees.
TEST(StepCurvedTest, AConeInDegreesIsTheSameCone) {
    const std::string degrees =
        "#100 = (NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n"
        "#101 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#100);\n"
        "#102 = (CONVERSION_BASED_UNIT('DEGREE',#101) NAMED_UNIT(*) PLANE_ANGLE_UNIT());\n"
        "#103 = (LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n"
        "#104 = (GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#103,#102)) "
        "REPRESENTATION_CONTEXT('',''));\n";
    const auto m = measure(cone("33.690067525979785", degrees));  // atan(2/3)
    expectRelative(m.exact.volume, kPi * 4.0, 1e-9, "the same cone");
}

// A plate with a round hole: its faces keep the hole, and the hole's wall,
// two half-cylinders, is in facets. 200 less the bore.
TEST(StepCurvedTest, APlateWithABoreHasTheRightVolumeBothWays) {
    const auto m = measure(fixture("plate_with_round_hole.step"));
    expectRelative(m.exact.volume, 200.0 - 8.0 * kPi, 1e-9, "the plate");
    expectRelative(m.inFacets, 200.0 - 8.0 * kPi, 0.001, "its facets");
}

// One whose exact faces cannot be integrated, here a face with no boundary (which cannot be cut
// into facets either), is not measured at all: not valid, and its problem names the face. A request
// to stop is heard.
TEST(StepCurvedTest, ASolidAsReadWithAFaceWithoutABoundaryIsNotMeasured) {
    auto solids = StepFormat::fromString(cylinder(), nullptr, nullptr, inMillimetres());
    ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
    hz::topo::Solid& read = *solids[0];
    const std::atomic<bool> cancelled{true};
    EXPECT_FALSE(MassPropertiesCalculator::compute(read, nullptr, 1e-10, &cancelled).valid);
    EXPECT_TRUE(MassPropertiesCalculator::compute(read).valid);

    read.faces().front().outerLoop = nullptr;  // "a face has no boundary"
    ASSERT_EQ(hz::model::facetCurved(read).solid, nullptr);
    const auto measured = MassPropertiesCalculator::compute(read);
    EXPECT_FALSE(measured.valid);
    EXPECT_NE(measured.problem.find(read.faces().front().topoId.tag()), std::string::npos)
        << "the dialog says why: " << measured.problem;
}

// An imported body is built as it was read, each of its faces named for its place in the file.
TEST(StepCurvedTest, AnImportedBodyIsBuiltAsItWasRead) {
    auto solids = StepFormat::fromString(cylinder(), nullptr, nullptr, inMillimetres());
    ASSERT_EQ(solids.size(), 1u);
    hz::doc::FeatureTree tree;
    auto feature = std::make_unique<hz::doc::ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(solids[0])), "cylinder.step");
    const std::string id = feature->featureID();
    tree.addFeature(std::move(feature));
    const auto built = tree.build();
    ASSERT_NE(built, nullptr);
    std::set<std::string> faces;
    for (const auto& face : built->faces()) faces.insert(face.topoId.tag());
    EXPECT_EQ(faces, (std::set<std::string>{id + "/face:0", id + "/face:1", id + "/face:2"}));
    expectRelative(MassPropertiesCalculator::compute(*built).volume, 2.0 * kPi, 1e-9,
                   "the cylinder");
}

// ---------------------------------------------------------------------------
// Written on their surfaces (Phase 151)
// ---------------------------------------------------------------------------

namespace {

std::size_t count(const std::string& text, const std::string& what) {
    std::size_t n = 0;
    for (std::size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) {
        ++n;
    }
    return n;
}

/// @p solid written: the file, and what of it was not written as its kind.
std::pair<std::string, std::vector<std::string>> written(const hz::topo::Solid& solid) {
    StepFormat::WriteReport report;
    const std::string text = StepFormat::toString({&solid}, &report);
    return {text, report.otherwise};
}

}  // namespace

// A cylinder goes out as three faces, its side one face on the cylinder,
// bounded by its rims' circles: other systems read a cylinder, not a
// 34-faced prism. Read back, it measures as the cylinder it is.
TEST(StepCurvedTest, ACylinderIsWrittenOnItsSurfaces) {
    const auto cyl = hz::test::makeCylinder(4.0, 12.0);
    const auto [text, otherwise] = written(*cyl);
    EXPECT_TRUE(otherwise.empty()) << otherwise.front();
    EXPECT_EQ(count(text, "ADVANCED_FACE("), 3u);
    EXPECT_EQ(count(text, "CYLINDRICAL_SURFACE("), 1u) << "the side";
    EXPECT_EQ(count(text, "CIRCLE("), 2u) << "its rims";
    const auto m = measure(text);
    expectRelative(m.exact.volume, kPi * 16.0 * 12.0, 1e-9, "the cylinder");
    expectRelative(m.exact.surfaceArea, 2.0 * kPi * 4.0 * 12.0 + 2.0 * kPi * 16.0, 1e-9,
                   "its area");
}

// A frustum goes out so too, its side one face on the cone it is part of.
TEST(StepCurvedTest, AFrustumIsWrittenOnItsSurfaces) {
    const auto cone = hz::test::makeCone(5.0, 2.0, 8.0);
    const auto [text, otherwise] = written(*cone);
    EXPECT_TRUE(otherwise.empty()) << otherwise.front();
    EXPECT_EQ(count(text, "ADVANCED_FACE("), 3u) << "bottom, top, and one side";
    const auto m = measure(text);
    const double frustum = kPi * 8.0 * (25.0 + 10.0 + 4.0) / 3.0;
    expectRelative(m.exact.volume, frustum, 1e-9, "the frustum");
    // 32 chords a turn hold (32 / 2 pi) sin(2 pi / 32), 0.64% less.
    expectRelative(m.inFacets, frustum, 1e-2, "the frustum");
    EXPECT_LT(m.inFacets, frustum) << "facets inside it";
}

// A cylinder made as a part is made (a feature, stably named), and one
// moved there, go out so too.
TEST(StepCurvedTest, APartsCylinderAndAMovedOneAreWrittenOnTheirSurfaces) {
    hz::doc::Document part;
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeCylinder(3.0, 5.0));
    ASSERT_TRUE(part.rebuildModel());
    const auto moved = hz::model::Pattern::transformed(
        *part.solid(), hz::math::Mat4::translation(hz::math::Vec3(10, -4, 2)));
    for (const hz::topo::Solid* solid :
         std::vector<const hz::topo::Solid*>{part.solid(), moved.get()}) {
        const auto [text, otherwise] = written(*solid);
        EXPECT_TRUE(otherwise.empty());
        EXPECT_EQ(count(text, "ADVANCED_FACE("), 3u);
        const auto m = measure(text);
        expectRelative(m.exact.volume, kPi * 9.0 * 5.0, 1e-9, "the cylinder");
    }
}

// A boss joined to a block: its side one face, and the whole measured
// exactly.
TEST(StepCurvedTest, ABossJoinedToABlockIsWrittenOnItsSurfaces) {
    const auto block = hz::test::makeBox(40, 40, 10);
    const auto boss = hz::model::Pattern::transformed(
        *hz::test::makeCylinder(5, 10), hz::math::Mat4::translation(hz::math::Vec3(20, 20, 10)));
    const auto joined = hz::test::combined(*block, *boss, hz::model::BooleanType::Union);
    ASSERT_NE(joined, nullptr);
    const auto [text, otherwise] = written(*joined);
    EXPECT_TRUE(otherwise.empty()) << otherwise.front();
    EXPECT_EQ(count(text, "CYLINDRICAL_SURFACE("), 1u);
    const auto m = measure(text);
    expectRelative(m.exact.volume, 40.0 * 40.0 * 10.0 + kPi * 25.0 * 10.0, 1e-9, "block and boss");
}

// A hole cut through a plate: its wall one face on the cylinder, its rims circles, and the
// plate measured exactly with the hole out of it.
TEST(StepCurvedTest, AHoleCutThroughAPlateIsWrittenOnItsSurfaces) {
    const auto plate = hz::test::makeBox(40, 40, 10);
    const auto pin = hz::model::Pattern::transformed(
        *hz::test::makeCylinder(5, 30), hz::math::Mat4::translation(hz::math::Vec3(20, 20, -10)));
    const auto holed = hz::test::combined(*plate, *pin, hz::model::BooleanType::Subtract);
    ASSERT_NE(holed, nullptr);
    const auto [text, otherwise] = written(*holed);
    EXPECT_TRUE(otherwise.empty()) << otherwise.front();
    EXPECT_EQ(count(text, "CYLINDRICAL_SURFACE("), 1u) << "the hole's wall";
    const auto m = measure(text);
    expectRelative(m.exact.volume, 40.0 * 40.0 * 10.0 - kPi * 25.0 * 10.0, 1e-9,
                   "the plate less the hole");
}

namespace {

/// The whole name of @p solid's flat face facing @p way.
std::string faceFacing(const hz::topo::Solid& solid, const hz::math::Vec3& way) {
    for (const auto& face : solid.faces()) {
        const auto plane = hz::model::planeOf(face);
        if (plane && plane->normal.dot(way) > 0.99) {
            return hz::model::wholeFaceName(face.topoId.tag());
        }
    }
    ADD_FAILURE() << "no face facing that way";
    return {};
}

}  // namespace

// Phase 162: a Hole through a plate, and a counterbored one: each wall goes out as one face on its
// cylinder, the plate measured exactly. The plate mirrored in its side, holes and all, does too: a
// mirror image's surfaces face out.
TEST(StepCurvedTest, HolesAndAMirroredPlateAreWrittenOnTheirSurfaces) {
    const auto platePart = [](int type) {
        auto part = std::make_unique<hz::doc::Document>();
        part->featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(40, 40, 10));
        EXPECT_TRUE(part->rebuildModel());
        auto hole = hz::doc::HoleFeature::make(faceFacing(*part->solid(), hz::math::Vec3(0, 0, 1)),
                                               hz::math::Vec3(20, 20, 10), 10.0, 1.0);
        EXPECT_TRUE(hole->setParameter("extent", 1));  // through all
        EXPECT_TRUE(hole->setParameter("type", type));
        EXPECT_TRUE(hole->setParameter("boreDiameter", 16.0));
        EXPECT_TRUE(hole->setParameter("boreDepth", 4.0));
        part->featureTree().addFeature(std::move(hole));
        EXPECT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
        return part;
    };
    const double hole = kPi * 25.0 * 10.0;
    {
        const auto part = platePart(0);
        const auto [text, otherwise] = written(*part->solid());
        EXPECT_TRUE(otherwise.empty()) << otherwise.front();
        EXPECT_EQ(count(text, "CYLINDRICAL_SURFACE("), 1u) << "the hole's wall";
        const auto m = measure(text);
        expectRelative(m.exact.volume, 16000.0 - hole, 1e-9, "the plate less the hole");
    }
    {
        const auto part = platePart(1);
        const auto [text, otherwise] = written(*part->solid());
        EXPECT_TRUE(otherwise.empty()) << otherwise.front();
        EXPECT_EQ(count(text, "CYLINDRICAL_SURFACE("), 2u) << "the bore and the wall";
        const auto m = measure(text);
        const double bore = kPi * (64.0 - 25.0) * 4.0;
        expectRelative(m.exact.volume, 16000.0 - hole - bore, 1e-9,
                       "the plate less the counterbored hole");
    }
    {
        auto part = platePart(0);
        auto mirror = hz::doc::MirrorFeature::make(hz::math::Vec3(), hz::math::Vec3(1, 0, 0));
        mirror->setReference("planeFace", faceFacing(*part->solid(), hz::math::Vec3(1, 0, 0)));
        part->featureTree().addFeature(std::move(mirror));
        ASSERT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
        const auto [text, otherwise] = written(*part->solid());
        EXPECT_TRUE(otherwise.empty()) << otherwise.front();
        EXPECT_EQ(count(text, "CYLINDRICAL_SURFACE("), 2u) << "a wall each";
        const auto m = measure(text);
        expectRelative(m.exact.volume, 2.0 * (16000.0 - hole), 1e-9, "the plate and its image");
    }
}

// ---------------------------------------------------------------------------
// Trimmed faces read (Phase 152)
// ---------------------------------------------------------------------------

namespace {

/// A cylinder of radius 1 standing on z = 0, cut off by the plane
/// z = 1 + x / 2: its side is a face on the cylinder whose top edge is an
/// ellipse, in (u, v) a wave, no rectangle. Its volume is pi (its height is
/// 1 on average), its side 2 pi, its top an ellipse of pi sqrt(1.25).
std::string slantedCylinder() {
    return step(R"(#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = DIRECTION('',(0.,0.,1.));
#3 = DIRECTION('',(1.,0.,0.));
#4 = AXIS2_PLACEMENT_3D('',#1,#2,#3);
#5 = CIRCLE('',#4,1.);
#6 = CARTESIAN_POINT('',(1.,0.,0.));
#7 = VERTEX_POINT('',#6);
#8 = CARTESIAN_POINT('',(1.,0.,1.5));
#9 = VERTEX_POINT('',#8);
#10 = EDGE_CURVE('',#7,#7,#5,.T.);
#11 = CARTESIAN_POINT('',(1.,0.,1.5));
#12 = CARTESIAN_POINT('',(1.,1.,1.5));
#13 = CARTESIAN_POINT('',(0.,1.,1.));
#14 = CARTESIAN_POINT('',(-1.,1.,0.5));
#15 = CARTESIAN_POINT('',(-1.,0.,0.5));
#16 = CARTESIAN_POINT('',(-1.,-1.,0.5));
#17 = CARTESIAN_POINT('',(0.,-1.,1.));
#18 = CARTESIAN_POINT('',(1.,-1.,1.5));
#19 = CARTESIAN_POINT('',(1.,0.,1.5));
#20 = (BOUNDED_CURVE() B_SPLINE_CURVE(2,(#11,#12,#13,#14,#15,#16,#17,#18,#19),.UNSPECIFIED.,.T.,.F.) B_SPLINE_CURVE_WITH_KNOTS((3,2,2,2,3),(0.,0.25,0.5,0.75,1.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,@W,1.,@W,1.,@W,1.,@W,1.)) REPRESENTATION_ITEM(''));
#21 = EDGE_CURVE('',#9,#9,#20,.T.);
#22 = LINE('',#6,VECTOR('',#2,1.));
#23 = EDGE_CURVE('',#7,#9,#22,.T.);
#24 = AXIS2_PLACEMENT_3D('',#1,#2,#3);
#25 = CYLINDRICAL_SURFACE('',#24,1.);
#26 = ORIENTED_EDGE('',*,*,#10,.T.);
#27 = ORIENTED_EDGE('',*,*,#23,.T.);
#28 = ORIENTED_EDGE('',*,*,#21,.F.);
#29 = ORIENTED_EDGE('',*,*,#23,.F.);
#30 = EDGE_LOOP('',(#26,#27,#28,#29));
#31 = FACE_OUTER_BOUND('',#30,.T.);
#32 = ADVANCED_FACE('',(#31),#25,.T.);
#33 = CARTESIAN_POINT('',(0.,0.,1.));
#34 = DIRECTION('',(-0.4472135954999579,0.,0.8944271909999159));
#35 = DIRECTION('',(0.8944271909999159,0.,0.4472135954999579));
#36 = AXIS2_PLACEMENT_3D('',#33,#34,#35);
#37 = PLANE('',#36);
#38 = ORIENTED_EDGE('',*,*,#21,.T.);
#39 = EDGE_LOOP('',(#38));
#40 = FACE_OUTER_BOUND('',#39,.T.);
#41 = ADVANCED_FACE('',(#40),#37,.T.);
#42 = PLANE('',#4);
#43 = ORIENTED_EDGE('',*,*,#10,.F.);
#44 = EDGE_LOOP('',(#43));
#45 = FACE_OUTER_BOUND('',#44,.T.);
#46 = ADVANCED_FACE('',(#45),#42,.F.);
#47 = CLOSED_SHELL('',(#32,#41,#46));
#48 = MANIFOLD_SOLID_BREP('slanted',#47);
)");
}

}  // namespace

// A curved face that is no rectangle of its surface (a cylinder's side cut
// off on a slant) is cut into facets on the cylinder within its outline,
// not left one flat facet: measured as the part it is.
TEST(StepCurvedTest, ASlantCutCylindersSideIsCutWithinItsOutline) {
    std::string text = slantedCylinder();
    // The rational weights, written out.
    for (std::size_t at = text.find("@W"); at != std::string::npos; at = text.find("@W")) {
        text.replace(at, 2, "0.70710678118654757");
    }
    const auto m = measure(text);
    EXPECT_EQ(m.outlined, 0u) << "every curved face in facets on its surface";
    expectRelative(m.inFacets, kPi, 0.01, "its facets, within 1 %");
    expectRelative(m.exact.volume, kPi, 1e-8, "the cut cylinder");
}

namespace {

/// Part-21 text built entity by entity.
class Entities {
public:
    int add(const std::string& rhs) {
        m_text += "#" + std::to_string(m_next) + " = " + rhs + ";\n";
        return m_next++;
    }
    int point(double x, double y, double z) {
        return add("CARTESIAN_POINT('',(" + num(x) + "," + num(y) + "," + num(z) + "))");
    }
    int direction(double x, double y, double z) {
        return add("DIRECTION('',(" + num(x) + "," + num(y) + "," + num(z) + "))");
    }
    int placement(int origin, int axis, int ref) {
        return add("AXIS2_PLACEMENT_3D('',#" + std::to_string(origin) + ",#" +
                   std::to_string(axis) + ",#" + std::to_string(ref) + ")");
    }
    int vertex(double x, double y, double z) {
        return add("VERTEX_POINT('',#" + std::to_string(point(x, y, z)) + ")");
    }
    int edge(int from, int to, int curve) {
        return add("EDGE_CURVE('',#" + std::to_string(from) + ",#" + std::to_string(to) + ",#" +
                   std::to_string(curve) + ",.T.)");
    }
    /// A face on @p surface bounded by loops of (edge, forward); the first
    /// its outer bound.
    int face(const std::vector<std::vector<std::pair<int, bool>>>& loops, int surface,
             bool sameSense) {
        std::string bounds;
        for (std::size_t l = 0; l < loops.size(); ++l) {
            std::string edges;
            for (const auto& [e, forward] : loops[l]) {
                const int oriented = add("ORIENTED_EDGE('',*,*,#" + std::to_string(e) + "," +
                                         (forward ? ".T." : ".F.") + ")");
                edges += (edges.empty() ? "#" : ",#") + std::to_string(oriented);
            }
            const int loop = add("EDGE_LOOP('',(" + edges + "))");
            const int bound = add(std::string(l == 0 ? "FACE_OUTER_BOUND" : "FACE_BOUND") +
                                  "('',#" + std::to_string(loop) + ",.T.)");
            bounds += (bounds.empty() ? "#" : ",#") + std::to_string(bound);
        }
        return add("ADVANCED_FACE('',(" + bounds + "),#" + std::to_string(surface) + "," +
                   (sameSense ? ".T." : ".F.") + ")");
    }
    const std::string& text() const { return m_text; }

private:
    static std::string num(double v) {
        std::ostringstream out;
        out.precision(17);
        out << v;
        std::string s = out.str();
        if (s.find_first_of(".eE") == std::string::npos) s += ".";
        return s;
    }
    std::string m_text;
    int m_next = 1;
};

/// A cylinder of radius 2 and height 4 with a pocket cut into its side:
/// 2 @p a radians wide about +x, from z = @p low to @p high, down to radius
/// 1.5. Its side is a face with a hole, the pocket's window. Its volume is
/// 16 pi less the pocket's a (4 - 2.25) (high - low): 0.525 by default.
std::string pocketedCylinder(double a = 0.3, double low = 1.5, double high = 2.5) {
    Entities e;
    const double c = std::cos(a);
    const double s = std::sin(a);
    const int origin = e.point(0, 0, 0);
    const int z = e.direction(0, 0, 1);
    const int x = e.direction(1, 0, 0);
    const auto circle = [&](double height, double radius) {
        const int placement = e.placement(e.point(0, 0, height), z, x);
        return e.add("CIRCLE('',#" + std::to_string(placement) + "," + std::to_string(radius) +
                     ")");
    };
    const auto line = [&](int from, double dx, double dy, double dz) {
        const int d = e.direction(dx, dy, dz);
        return e.add("LINE('',#" + std::to_string(from) + ",VECTOR('',#" + std::to_string(d) +
                     ",1.))");
    };
    // The whole cylinder: its seam at -x.
    const int vb = e.vertex(-2, 0, 0);
    const int vt = e.vertex(-2, 0, 4);
    const int bottom = e.edge(vb, vb, circle(0, 2));
    const int top = e.edge(vt, vt, circle(4, 2));
    const int seamFrom = e.point(-2, 0, 0);
    const int seam = e.edge(vb, vt, line(seamFrom, 0, 0, 1));
    // The pocket's corners: at radius r, angle -a or +a, height h.
    const auto corner = [&](double r, double sign, double h) {
        return e.vertex(r * c, sign * r * s, h);
    };
    const int o1 = corner(2, -1, low), o2 = corner(2, 1, low), o3 = corner(2, 1, high),
              o4 = corner(2, -1, high);
    const int i1 = corner(1.5, -1, low), i2 = corner(1.5, 1, low), i3 = corner(1.5, 1, high),
              i4 = corner(1.5, -1, high);
    // Arcs, each from -a to +a.
    const int arcOuterLow = e.edge(o1, o2, circle(low, 2));
    const int arcOuterHigh = e.edge(o4, o3, circle(high, 2));
    const int arcInnerLow = e.edge(i1, i2, circle(low, 1.5));
    const int arcInnerHigh = e.edge(i4, i3, circle(high, 1.5));
    // Up the pocket's corners.
    const int upOuterMinus = e.edge(o1, o4, line(e.point(2 * c, -2 * s, low), 0, 0, 1));
    const int upOuterPlus = e.edge(o2, o3, line(e.point(2 * c, 2 * s, low), 0, 0, 1));
    const int upInnerMinus = e.edge(i1, i4, line(e.point(1.5 * c, -1.5 * s, low), 0, 0, 1));
    const int upInnerPlus = e.edge(i2, i3, line(e.point(1.5 * c, 1.5 * s, low), 0, 0, 1));
    // In from the side, from radius 2 to 1.5.
    const int inLowMinus = e.edge(o1, i1, line(e.point(2 * c, -2 * s, low), -c, s, 0));
    const int inLowPlus = e.edge(o2, i2, line(e.point(2 * c, 2 * s, low), -c, -s, 0));
    const int inHighMinus = e.edge(o4, i4, line(e.point(2 * c, -2 * s, high), -c, s, 0));
    const int inHighPlus = e.edge(o3, i3, line(e.point(2 * c, 2 * s, high), -c, -s, 0));

    const auto cylinderSurface = [&](double radius) {
        return e.add("CYLINDRICAL_SURFACE('',#" + std::to_string(e.placement(origin, z, x)) + "," +
                     std::to_string(radius) + ")");
    };
    const auto plane = [&](int at, int normal, int ref) {
        return e.add("PLANE('',#" + std::to_string(e.placement(at, normal, ref)) + ")");
    };
    std::vector<int> faces;
    // The side: round the cylinder, and the window, clockwise in (u, v).
    faces.push_back(e.face(
        {{{bottom, true}, {seam, true}, {top, false}, {seam, false}},
         {{upOuterMinus, true}, {arcOuterHigh, true}, {upOuterPlus, false}, {arcOuterLow, false}}},
        cylinderSurface(2), true));
    // The pocket's floor, facing out.
    faces.push_back(e.face(
        {{{arcInnerLow, true}, {upInnerPlus, true}, {arcInnerHigh, false}, {upInnerMinus, false}}},
        cylinderSurface(1.5), true));
    // Its low wall, facing up; its high wall, facing down.
    faces.push_back(e.face(
        {{{arcOuterLow, true}, {inLowPlus, true}, {arcInnerLow, false}, {inLowMinus, false}}},
        plane(e.point(0, 0, low), z, x), true));
    faces.push_back(e.face(
        {{{arcOuterHigh, false}, {inHighMinus, true}, {arcInnerHigh, true}, {inHighPlus, false}}},
        plane(e.point(0, 0, high), e.direction(0, 0, -1), x), true));
    // Its sides: at +a, facing towards -a; at -a, facing towards +a.
    faces.push_back(e.face(
        {{{inLowPlus, false}, {upOuterPlus, true}, {inHighPlus, true}, {upInnerPlus, false}}},
        plane(e.point(2 * c, 2 * s, low), e.direction(s, -c, 0), e.direction(c, s, 0)), true));
    faces.push_back(e.face(
        {{{upInnerMinus, true}, {inHighMinus, false}, {upOuterMinus, false}, {inLowMinus, true}}},
        plane(e.point(2 * c, -2 * s, low), e.direction(s, c, 0), e.direction(c, -s, 0)), true));
    // The caps.
    faces.push_back(e.face({{{bottom, false}}}, plane(origin, z, x), false));
    faces.push_back(e.face({{{top, true}}}, plane(e.point(0, 0, 4), z, x), true));
    std::string list;
    for (const int f : faces) list += (list.empty() ? "#" : ",#") + std::to_string(f);
    const int shell = e.add("CLOSED_SHELL('',(" + list + "))");
    e.add("MANIFOLD_SOLID_BREP('pocketed',#" + std::to_string(shell) + ")");
    return step(e.text());
}

}  // namespace

// A curved face with a hole in it (a cylinder's side, a pocket's window cut
// into it) is cut into facets round the hole, not left one flat facet with
// the hole ignored.
TEST(StepCurvedTest, ACurvedFaceWithAHoleIsCutRoundIt) {
    const auto m = measure(pocketedCylinder());
    EXPECT_EQ(m.outlined, 0u);
    expectRelative(m.inFacets, 16.0 * kPi - 0.525, 0.01, "its facets, within 1 %");
    expectRelative(m.exact.volume, 16.0 * kPi - 0.525, 1e-8, "the pocketed cylinder");
}

// A hole over much of a curved face, cut finely: the points on the grid in
// the hole are not made (each was looked for in every triangle), and those
// between coarser ones, on their edges, cut them (each was left out).
TEST(StepCurvedTest, AWideHoleIsCutRoundFinely) {
    const auto solids =
        StepFormat::fromString(pocketedCylinder(1.4, 0.3, 3.7), nullptr, nullptr, inMillimetres());
    ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
    const double exact = 16.0 * kPi - 1.4 * 1.75 * 3.4;
    const auto coarse = hz::model::facetCurved(*solids[0]);
    const auto fine = hz::model::facetCurved(*solids[0], 0.05);
    ASSERT_NE(coarse.solid, nullptr) << coarse.error;
    ASSERT_NE(fine.solid, nullptr) << fine.error;
    EXPECT_TRUE(fine.solid->isValid()) << fine.solid->validationReport();
    EXPECT_TRUE(fine.outlined.empty());
    EXPECT_GT(fine.solid->faces().size(), 4 * coarse.solid->faces().size());
    const double coarseVolume = hz::topo::signedVolume(*coarse.solid);
    const double fineVolume = hz::topo::signedVolume(*fine.solid);
    expectRelative(fineVolume, exact, 1e-3, "its fine facets, within 0.1 %");
    EXPECT_LT(std::abs(fineVolume - exact), std::abs(coarseVolume - exact)) << "nearer when finer";
}

// ---------------------------------------------------------------------------
// As other systems write them (the external corpus, tests/interop/step)
// ---------------------------------------------------------------------------

namespace {

/// Why @p text's one solid, imported as a body, does not build; empty when
/// it does.
std::string importedBuildProblem(const std::string& text) {
    auto solids = StepFormat::fromString(text, nullptr, nullptr, inMillimetres());
    if (solids.size() != 1) return "not read: " + StepFormat::lastError();
    hz::doc::Document part;
    part.featureTree().addFeature(std::make_unique<hz::doc::ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(solids[0])), "band.step"));
    if (part.rebuildModel() && part.failedFeatureIndex() == -1 && part.solid() != nullptr) {
        return {};
    }
    return part.lastBuildMessage();
}

/// @p text's one solid imported as a body, and exported as File ▸ Export
/// writes the part: its model.
std::string exportedAsAPart(const std::string& text) {
    auto solids = StepFormat::fromString(text, nullptr, nullptr, inMillimetres());
    if (solids.size() != 1) return {};
    hz::doc::Document part;
    part.featureTree().addFeature(std::make_unique<hz::doc::ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(solids[0])), "part.step"));
    if (!part.rebuildModel() || part.solid() == nullptr) return {};
    return StepFormat::toString({part.solid()});
}

/// The seams of @p text's faces (an edge a face meets itself along) that
/// lie where the face's surface closes, and those that do not: a face cut
/// elsewhere crosses where its surface closes, and a reader that takes a
/// closed B-spline surface for open (OpenCASCADE) trims it there (#184).
std::pair<int, int> seamsWhereTheirSurfacesClose(const std::string& text) {
    std::pair<int, int> seams{0, 0};
    for (const auto& solid : StepFormat::fromString(text)) {
        for (const auto& e : solid->edges()) {
            const hz::topo::HalfEdge* he = e.halfEdge;
            if (he == nullptr || he->twin == nullptr || he->face != he->twin->face ||
                he->face->surface == nullptr) {
                continue;
            }
            const auto& s = *he->face->surface;
            const auto onJoin = [&s](const hz::math::Vec3& p) {
                const auto [u, v] = s.closestPoint(p);
                return (s.closedU() && (s.evaluate(s.uMin(), v) - p).length() < 1e-7) ||
                       (s.closedV() && (s.evaluate(u, s.vMin()) - p).length() < 1e-7);
            };
            if (onJoin(he->origin->point) && onJoin(he->twin->origin->point)) {
                ++seams.first;
            } else {
                ++seams.second;
            }
        }
    }
    return seams;
}

}  // namespace

// An imported part goes out cut where its surfaces close, along the
// file's own seam, which it keeps its line.
TEST(StepCurvedTest, AnImportedPartIsCutWhereItsSurfacesClose) {
    const std::string text = exportedAsAPart(cylinder());
    ASSERT_FALSE(text.empty()) << StepFormat::lastError();
    EXPECT_EQ(seamsWhereTheirSurfacesClose(text), std::make_pair(1, 0));
}

// A cylinder's side between its two rims, with no seam, is a band: cut
// along a seam of its own, it is cut into facets like any side. It came in
// as one facet, its outline: not flat, so the imported part failed to build,
// and 11 times too light in facets (the Solid Edge part of the corpus).
TEST(StepCurvedTest, ASideBetweenTwoRimsWithNoSeamIsCutIntoFacets) {
    const auto m = measure(bandCylinder());
    EXPECT_EQ(m.outlined, 0u);
    expectRelative(m.inFacets, 2.0 * kPi, 0.01, "its facets, within 1 %");
    expectRelative(m.exact.volume, 2.0 * kPi, 1e-8, "the cylinder");
    EXPECT_EQ(importedBuildProblem(bandCylinder()), "");
}

// Another system's edges lie a little off their surfaces: up to 4.6
// micrometres in the corpus (Onshape; SolidWorks, Shapr3D and Pro/ENGINEER
// less). Within ten micrometres, and a thousandth of the surface's size, a
// rim still bounds its face; beyond, it does not: this cylinder's thousandth
// is under 3.5 micrometres, and a rim 10 off is not on it. Re-baselined at
// Task 6 (exact exchange): that solid came in faceted, its side one outlined
// facet, and then not at all, its rims standing off beyond the solid's limit;
// and at stage 7's Task 13: it is in flat faces between its rims as they are,
// and the report says how far off they stand.
TEST(StepCurvedTest, ARimAMicrometreOffItsSurfaceStillBoundsIt) {
    const auto near = measure(bandCylinder("1.0005"));
    EXPECT_EQ(near.outlined, 0u) << "half a micrometre off";
    expectRelative(near.inFacets, 2.0 * kPi, 0.01, "its facets, within 1 %");
    EXPECT_EQ(importedBuildProblem(bandCylinder("1.0005")), "");

    hz::io::ImportReport report;
    EXPECT_EQ(
        StepFormat::fromString(bandCylinder("1.01"), &report, nullptr, inMillimetres()).size(), 1u)
        << StepFormat::lastError();
    ASSERT_EQ(report.approximated.size(), 1u) << "ten micrometres off: not on it";
    EXPECT_NE(report.approximated.front().find(
                  " flat faces, since it could not be made exact: its curve stands 0.01 off its "
                  "face's surface, beyond the limit of 0.00346"),
              std::string::npos)
        << report.approximated.front();
}

// A face whose loops are all plain FACE_BOUNDs has for its outline the one
// that encloses the others, whichever comes first. The first was taken: the
// Alibre part of the corpus (tests/interop/step), a tube whose ends list
// their inner circle first, measured 14.6 of its 44.2 mm³ in facets.
TEST(StepCurvedTest, AFaceOfPlainBoundsHasItsWidestLoopForItsOutline) {
    const auto m = measure(alibreTube());
    EXPECT_EQ(m.outlined, 0u);
    expectRelative(m.inFacets, 6.0 * kPi, 0.01, "its facets, within 1 %");
    expectRelative(m.exact.volume, 6.0 * kPi, 1e-8, "the tube");
    EXPECT_EQ(importedBuildProblem(alibreTube()), "");
}

namespace {

/// A torus of radii 4 and 1 as Unigraphics writes one: two faces on it, its
/// outer half and its inner half, each a band between the circles of radius
/// 4 round its top and its bottom, with no seam; the two the same circles,
/// each face going round them the other way.
std::string torusOfTwoBands() {
    return step(R"(#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = CARTESIAN_POINT('',(0.,0.,1.));
#3 = CARTESIAN_POINT('',(0.,0.,-1.));
#4 = DIRECTION('',(0.,0.,1.));
#5 = DIRECTION('',(1.,0.,0.));
#6 = AXIS2_PLACEMENT_3D('',#1,#4,#5);
#7 = AXIS2_PLACEMENT_3D('',#2,#4,#5);
#8 = AXIS2_PLACEMENT_3D('',#3,#4,#5);
#9 = CIRCLE('',#7,4.);
#10 = CIRCLE('',#8,4.);
#11 = CARTESIAN_POINT('',(4.,0.,1.));
#12 = CARTESIAN_POINT('',(4.,0.,-1.));
#13 = VERTEX_POINT('',#11);
#14 = VERTEX_POINT('',#12);
#15 = EDGE_CURVE('',#13,#13,#9,.T.);
#16 = EDGE_CURVE('',#14,#14,#10,.T.);
#17 = TOROIDAL_SURFACE('',#6,4.,1.);
#20 = ORIENTED_EDGE('',*,*,#15,.T.);
#21 = ORIENTED_EDGE('',*,*,#16,.F.);
#22 = ORIENTED_EDGE('',*,*,#15,.F.);
#23 = ORIENTED_EDGE('',*,*,#16,.T.);
#30 = EDGE_LOOP('',(#20));
#31 = EDGE_LOOP('',(#21));
#32 = EDGE_LOOP('',(#22));
#33 = EDGE_LOOP('',(#23));
#40 = FACE_OUTER_BOUND('',#30,.T.);
#41 = FACE_BOUND('',#31,.T.);
#42 = FACE_OUTER_BOUND('',#32,.T.);
#43 = FACE_BOUND('',#33,.T.);
#50 = ADVANCED_FACE('',(#40,#41),#17,.T.);
#51 = ADVANCED_FACE('',(#42,#43),#17,.T.);
#52 = CLOSED_SHELL('',(#50,#51));
#53 = MANIFOLD_SOLID_BREP('torus',#52);
)");
}

}  // namespace

// A torus closed both ways round: two circles round it bound two bands, the
// outer half and the inner, and each face is the one its loops keep on their
// left. Took whichever lay between the circles' angles, both faces were one
// half, and the solid did not close.
TEST(StepCurvedTest, ATorusOfTwoBandsIsBothItsHalves) {
    const auto m = measure(torusOfTwoBands());
    EXPECT_EQ(m.outlined, 0u);
    const double torus = 2.0 * kPi * kPi * 4.0 * 1.0;
    expectRelative(m.inFacets, torus, 0.02, "its facets, within 2 %");
    expectRelative(m.exact.volume, torus, 1e-6, "the torus");
    EXPECT_EQ(importedBuildProblem(torusOfTwoBands()), "");
}

namespace {

/// A cylinder of radius 1 cut on a slant: its base the circle round z = 0,
/// its top the plane through (0, 0, 2) tilted 30 degrees about y, which cuts
/// it in an ellipse of semi-axes 1/cos 30 and 1. Its side is a band between
/// the circle and the ellipse; its volume is 2 pi, the slant's wedges even.
std::string slantCutCylinder() {
    return step(R"(#1 = CARTESIAN_POINT('',(0.,0.,0.));
#2 = CARTESIAN_POINT('',(0.,0.,2.));
#3 = DIRECTION('',(0.,0.,1.));
#4 = DIRECTION('',(1.,0.,0.));
#5 = DIRECTION('',(-0.5,0.,0.8660254037844387));
#6 = DIRECTION('',(0.8660254037844387,0.,0.5));
#7 = AXIS2_PLACEMENT_3D('',#1,#3,#4);
#8 = AXIS2_PLACEMENT_3D('',#2,#5,#6);
#9 = CIRCLE('',#7,1.);
#10 = ELLIPSE('',#8,1.1547005383792515,1.);
#11 = CARTESIAN_POINT('',(1.,0.,0.));
#12 = CARTESIAN_POINT('',(1.,0.,2.5773502691896257));
#13 = VERTEX_POINT('',#11);
#14 = VERTEX_POINT('',#12);
#15 = EDGE_CURVE('',#13,#13,#9,.T.);
#16 = EDGE_CURVE('',#14,#14,#10,.T.);
#17 = CYLINDRICAL_SURFACE('',#7,1.);
#18 = PLANE('',#8);
#19 = PLANE('',#7);
#20 = ORIENTED_EDGE('',*,*,#15,.T.);
#21 = ORIENTED_EDGE('',*,*,#16,.F.);
#22 = ORIENTED_EDGE('',*,*,#16,.T.);
#23 = ORIENTED_EDGE('',*,*,#15,.F.);
#30 = EDGE_LOOP('',(#20));
#31 = EDGE_LOOP('',(#21));
#32 = EDGE_LOOP('',(#22));
#33 = EDGE_LOOP('',(#23));
#40 = FACE_OUTER_BOUND('',#30,.T.);
#41 = FACE_BOUND('',#31,.T.);
#42 = FACE_OUTER_BOUND('',#32,.T.);
#43 = FACE_OUTER_BOUND('',#33,.T.);
#50 = ADVANCED_FACE('',(#40,#41),#17,.T.);
#51 = ADVANCED_FACE('',(#42),#18,.T.);
#52 = ADVANCED_FACE('',(#43),#19,.F.);
#53 = CLOSED_SHELL('',(#50,#51,#52));
#54 = MANIFOLD_SOLID_BREP('slant',#53);
)");
}

}  // namespace

// An edge on an ELLIPSE, as Inventor writes where a hole meets a slanted
// face, is read: a part with one was not read at all.
TEST(StepCurvedTest, AnEllipseEdgeIsRead) {
    const auto m = measure(slantCutCylinder());
    EXPECT_EQ(m.outlined, 0u);
    expectRelative(m.inFacets, 2.0 * kPi, 0.01, "its facets, within 1 %");
    expectRelative(m.exact.volume, 2.0 * kPi, 1e-6, "the slant-cut cylinder");
    EXPECT_EQ(importedBuildProblem(slantCutCylinder()), "");
}

// The kernel's own solids have no carriers to be described by: a cavity is told from a body in them
// on their exact faces. A box with a ball cut out of it is one body with a cavity.
TEST(StepCurvedTest, AKernelSolidIsNotDescribedByCurves) {
    const auto cylinder = hz::test::makeCylinder(5.0, 10.0);
    ASSERT_NE(cylinder, nullptr);
    EXPECT_FALSE(hz::model::describedByCurves(*cylinder));

    const auto box = hz::test::makeBox(20, 20, 20);
    const auto ball = hz::model::Pattern::transformed(*hz::test::makeSphere(4.0),
                                                      hz::math::Mat4::translation({10, 10, 10}));
    const auto hollow = hz::test::combined(*box, *ball, hz::model::BooleanType::Subtract);
    ASSERT_NE(hollow, nullptr);
    ASSERT_EQ(hollow->shells().size(), 2u);
    EXPECT_FALSE(hz::model::describedByCurves(*hollow));
    EXPECT_EQ(hz::model::Pattern::bodyShells(*hollow).size(), 1u);
}

// A cavity with curved faces, written on its surfaces, is read as a solid
// described by curves: its shells are told apart on their facets
// (measureShells), and it is one body with its void.
TEST(StepCurvedTest, ACurvedCavityComesBackAsOneBody) {
    const auto box = hz::test::makeBox(20, 20, 20);
    const auto core = hz::model::Pattern::transformed(*hz::test::makeCylinder(3.0, 10.0),
                                                      hz::math::Mat4::translation({10, 10, 5}));
    const auto hollow = hz::test::combined(*box, *core, hz::model::BooleanType::Subtract);
    ASSERT_NE(hollow, nullptr);
    ASSERT_EQ(hollow->shells().size(), 2u);

    hz::io::StepWriteReport written;
    const std::string text = StepFormat::toString({hollow.get()}, &written);
    EXPECT_NE(text.find("BREP_WITH_VOIDS("), std::string::npos);
    EXPECT_TRUE(written.otherwise.empty()) << "the void on its cylinder, its rims circles";
    EXPECT_NE(text.find("CIRCLE("), std::string::npos);

    const auto again = StepFormat::fromString(text);
    ASSERT_EQ(again.size(), 1u) << StepFormat::lastError();
    ASSERT_TRUE(hz::model::describedByCurves(*again[0]));
    EXPECT_EQ(hz::model::Pattern::bodyShells(*again[0]).size(), 1u);
    const auto shells = hz::model::measureShells(*again[0]);
    ASSERT_EQ(shells.size(), 2u);
    EXPECT_LT(shells[0].volume * shells[1].volume, 0.0) << "the void faces into itself";
    const double exact = 20.0 * 20 * 20 - kPi * 9.0 * 10.0;
    EXPECT_NEAR(MassPropertiesCalculator::compute(*again[0]).volume, exact, 1e-9 * exact);
}

// A face bounded by two gentle curves between the same two corners (a
// blade's rim, IronCAD's): each curve turns too little to be cut into more
// than one chord, and both were the same chord, so the face had no outline
// and came in as one facet that was no polygon. A curve of such a loop is
// two chords or more. A lens, extruded, sent out on its curves and read back.
TEST(StepCurvedTest, AFaceBetweenTwoGentleCurvesHasAnOutline) {
    // Two arcs of radius 100, each turning 6 degrees, bulging apart.
    const double half = 3.0 * kPi / 180.0;
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> lens = {
        std::make_shared<hz::draft::DraftArc>(hz::math::Vec2(0, -100 * std::cos(half)), 100.0,
                                              kPi / 2 - half, kPi / 2 + half),
        std::make_shared<hz::draft::DraftArc>(hz::math::Vec2(0, 100 * std::cos(half)), 100.0,
                                              -kPi / 2 - half, -kPi / 2 + half),
    };
    std::string why;
    const auto slab = hz::model::exact::extrude(lens, hz::draft::SketchPlane(),
                                                hz::math::Vec3(0, 0, 1), 2.0, "lens", &why);
    ASSERT_NE(slab, nullptr) << why;
    const std::string text = StepFormat::toString({slab.get()});
    const auto again = StepFormat::fromString(text);
    ASSERT_EQ(again.size(), 1u) << StepFormat::lastError();
    ASSERT_TRUE(hz::model::describedByCurves(*again[0]));

    const auto faceted = hz::model::facetCurved(*again[0]);
    ASSERT_NE(faceted.solid, nullptr) << faceted.error;
    EXPECT_TRUE(faceted.outlined.empty());
    EXPECT_TRUE(faceted.solid->isValid()) << faceted.solid->validationReport();
    // A lens 2 thick: twice a circular segment of radius 100 and 6 degrees.
    const double angle = 2.0 * half;
    const double segment = 0.5 * 100.0 * 100.0 * (angle - std::sin(angle));
    EXPECT_NEAR(hz::topo::signedVolume(*faceted.solid), 2.0 * 2.0 * segment,
                0.3 * 2.0 * 2.0 * segment);
}
