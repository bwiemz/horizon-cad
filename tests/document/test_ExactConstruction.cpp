// Exact construction (stage 3): what a feature makes is exact. Each primitive, extrusion, revolve
// and hole's tool is built through the exact primitives, in the frame it stands in, its faces and
// edges named for it, and measures its closed form. One that cannot be built so fails, saying why.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "StepTestText.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Quaternion.h"
#include "horizon/math/Units.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::doc::DocumentType;
using hz::doc::PrimitiveFeature;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

constexpr double kPi = hz::math::kPi;

/// The solids @p text holds, read as File > Import > STEP reads them, in millimetres.
std::unique_ptr<hz::topo::Solid> read(const std::string& text) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto solids = hz::io::StepFormat::fromString(text, nullptr, nullptr, inMillimetres);
    EXPECT_EQ(solids.size(), 1u) << hz::io::StepFormat::lastError();
    return solids.empty() ? nullptr : std::move(solids.front());
}

std::unique_ptr<hz::doc::ImportedBodyFeature> imported(std::unique_ptr<hz::topo::Solid> body,
                                                       const std::string& source) {
    return std::make_unique<hz::doc::ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(body)), source);
}

/// A cut of the rectangle from (x0, y0) to (x1, y1) on the XY plane, @p height up.
std::unique_ptr<hz::doc::ExtrudeFeature> cut(double x0, double y0, double x1, double y1,
                                             double height) {
    auto sketch = std::make_shared<hz::doc::Sketch>();
    const auto line = [&sketch](Vec2 a, Vec2 b) {
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(a, b));
    };
    line({x0, y0}, {x1, y0});
    line({x1, y0}, {x1, y1});
    line({x1, y1}, {x0, y1});
    line({x0, y1}, {x0, y0});
    auto feature = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), height);
    feature->setOperation(BodyOperation::Cut);
    return feature;
}

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

std::set<std::string> faceNames(const hz::topo::Solid& solid) {
    std::set<std::string> names;
    for (const auto& face : solid.faces()) names.insert(face.topoId.tag());
    return names;
}

/// Each face of @p solid exact.
void expectExact(const hz::topo::Solid& solid) {
    for (const auto& face : solid.faces()) {
        EXPECT_NE(face.exactSurface, nullptr) << face.topoId.tag();
    }
}

/// The part's kept mesh covers each of its faces and encloses @p volume within the mesh's
/// own error, its area times its tolerance.
void expectMeshed(const Document& part, double volume) {
    ASSERT_NE(part.mesh(), nullptr);
    const hz::geo::MeshData& mesh = *part.mesh();
    ASSERT_TRUE(mesh.hasFaces());
    EXPECT_EQ(std::set<std::string>(mesh.faceTags.begin(), mesh.faceTags.end()),
              faceNames(*part.solid()));
    double vol6 = 0.0;
    double area = 0.0;
    const auto corner = [&mesh](std::size_t i) {
        return Vec3(mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]);
    };
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const Vec3 a = corner(mesh.indices[t]);
        const Vec3 b = corner(mesh.indices[t + 1]);
        const Vec3 c = corner(mesh.indices[t + 2]);
        vol6 += a.dot(b.cross(c));
        area += 0.5 * (b - a).cross(c - a).length();
    }
    EXPECT_NEAR(vol6 / 6.0, volume,
                area * hz::model::SolidTessellator::displayTolerance(*part.solid()));
}

/// Where the point @p own of @p feature's own frame, its base at the origin and its axis along +Z,
/// stands: turned about what is square to +Z and to its axis, the short way.
Vec3 standing(const PrimitiveFeature& feature, const Vec3& own) {
    const Vec3 z(0.0, 0.0, 1.0);
    const Vec3 to = feature.axisDirection().normalized();
    const Vec3 turnAxis = z.cross(to);
    const double angle = std::atan2(turnAxis.length(), z.dot(to));
    const hz::math::Quaternion turn =
        turnAxis.length() > 1e-12
            ? hz::math::Quaternion::fromAxisAngle(turnAxis.normalized(), angle)
            : hz::math::Quaternion::fromAxisAngle(Vec3(1.0, 0.0, 0.0), angle);
    return (hz::math::Mat4::translation(feature.basePoint()) * hz::math::Mat4::rotation(turn))
        .transformPoint(own);
}

/// A part of @p feature alone.
void buildAlone(Document& part, std::unique_ptr<hz::doc::Feature> feature) {
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(std::move(feature));
}

}  // namespace

// A cylinder of radius 5 and height 10 is three exact faces, and the mass tool measures its exact
// volume.
TEST(ExactConstruction, ACylinderPrimitiveIsThreeExactFaces) {
    Document part;
    buildAlone(part, PrimitiveFeature::makeCylinder(5.0, 10.0));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    const double volume = kPi * 25.0 * 10.0;
    const auto mass = hz::model::MassPropertiesCalculator::compute(*part.solid());
    ASSERT_TRUE(mass.valid) << mass.problem;
    EXPECT_NEAR(mass.volume, volume, volume * 1e-9);
    const std::string id = part.featureTree().feature(0)->featureID();
    EXPECT_EQ(faceNames(*part.solid()),
              (std::set<std::string>{id + "/bottom", id + "/side", id + "/top"}));
    expectExact(*part.solid());
    expectMeshed(part, volume);
}

// Two primitives made new bodies are both exact in the part, each named for its own feature.
TEST(ExactConstruction, TwoNewBodiesAreBothExact) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(PrimitiveFeature::makeCylinder(2.0, 3.0));
    auto box = PrimitiveFeature::makeBox(1.0, 2.0, 3.0);
    ASSERT_TRUE(box->setVector("basePoint", Vec3(10.0, 0.0, 0.0)));
    part.featureTree().addFeature(std::move(box));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->faceCount(), 9u);
    EXPECT_EQ(part.solid()->shellCount(), 2u);
    expectExact(*part.solid());
    std::set<std::string> features;
    for (const auto& name : faceNames(*part.solid())) {
        features.insert(name.substr(0, name.find('/')));
    }
    EXPECT_EQ(features, (std::set<std::string>{part.featureTree().feature(0)->featureID(),
                                               part.featureTree().feature(1)->featureID()}));
    const double volume = kPi * 4.0 * 3.0 + 6.0;
    EXPECT_NEAR(volumeOf(*part.solid()), volume, volume * 1e-9);
    expectMeshed(part, volume);
}

// An imported cylinder and a sphere primitive, each a new body: the part is exact, the import's
// faces with their NURBS carriers, the sphere's without. Its bodies are told apart by their exact
// volumes.
TEST(ExactConstruction, AnImportAndAPrimitiveAreBothExact) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(
        imported(read(hz::step_text::externalStyleCylinder()), "cylinder.step"));
    auto sphere = PrimitiveFeature::makeSphere(1.5);
    ASSERT_TRUE(sphere->setVector("basePoint", Vec3(5.0, 0.0, 0.5)));
    part.featureTree().addFeature(std::move(sphere));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const hz::topo::Solid* exact = part.solid();
    ASSERT_NE(exact, nullptr) << part.partNote();
    EXPECT_EQ(exact->faceCount(), 4u);
    EXPECT_EQ(exact->shellCount(), 2u);
    expectExact(*exact);
    const double volume = 2.0 * kPi + 4.5 * kPi;
    EXPECT_NEAR(volumeOf(*exact), volume, volume * 1e-9);
    expectMeshed(part, volume);

    const auto bodies = hz::model::Pattern::separate(*exact);
    ASSERT_EQ(bodies.size(), 2u);
    std::multiset<long> volumes;  // in millionths
    for (const auto& body : bodies) volumes.insert(std::lround(volumeOf(*body) * 1e6));
    EXPECT_EQ(volumes,
              (std::multiset<long>{std::lround(2.0 * kPi * 1e6), std::lround(4.5 * kPi * 1e6)}));
}

// A part mixing an import that encloses a void (a block with a ball out of it) and a primitive
// sphere: the void, one face bounded by its seam, has corners that span nothing, and is told from a
// body by its exact signed volume, so the part is two bodies, the block with its void and the
// sphere.
TEST(ExactConstruction, AMixedPartsVoidStaysWithItsBody) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(imported(read(hz::step_text::blockWithABall()), "block.step"));
    auto sphere = PrimitiveFeature::makeSphere(1.5);
    ASSERT_TRUE(sphere->setVector("basePoint", Vec3(10.0, 2.0, 2.0)));
    part.featureTree().addFeature(std::move(sphere));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const hz::topo::Solid* exact = part.solid();
    ASSERT_NE(exact, nullptr) << part.partNote();
    EXPECT_EQ(exact->shellCount(), 3u);
    const auto groups = hz::model::Pattern::bodyShells(*exact);
    ASSERT_EQ(groups.size(), 2u);
    std::multiset<std::size_t> sizes;
    for (const auto& group : groups) sizes.insert(group.size());
    EXPECT_EQ(sizes, (std::multiset<std::size_t>{1u, 2u})) << "the void with the block";
}

// A cut after a primitive and an import (two new bodies) cuts each, exactly. What it leaves of a
// face in one piece has the name it had; the sphere's two caps are two pieces of its face.
TEST(ExactConstruction, ACutOfTwoBodiesIsExact) {
    Document part;
    part.setType(DocumentType::Part);
    auto cylinder = imported(read(hz::step_text::externalStyleCylinder()), "cylinder.step");
    cylinder->restoreFeatureID("imported_1");
    part.featureTree().addFeature(std::move(cylinder));
    auto sphere = PrimitiveFeature::makeSphere(1.5);
    sphere->restoreFeatureID("primitive_1");
    ASSERT_TRUE(sphere->setVector("basePoint", Vec3(5.0, 0.0, 0.5)));
    part.featureTree().addFeature(std::move(sphere));
    auto slab = cut(0, -2, 7, 2, 1.0);
    slab->restoreFeatureID("extrude_1");
    // The wall at x = 0, the one inside the part, is named for its line, the sketch's fourth (its
    // id is the process's: e4 when this test ran alone on master).
    const std::string wall =
        "extrude_1/side:e" + std::to_string(slab->sketch()->entities()[3]->id());
    part.featureTree().addFeature(std::move(slab));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_NE(part.mesh(), nullptr);
    EXPECT_TRUE(part.partNote().empty()) << part.partNote();
    // Three quarters of the cylinder, and the sphere's caps over z = 1 and under z = 0, each 1
    // high.
    const double cap = kPi * (3.0 * 1.5 - 1.0) / 3.0;
    EXPECT_NEAR(volumeOf(*part.solid()), 1.5 * kPi + 2.0 * cap, 1e-8);
    EXPECT_EQ(part.solid()->faceCount(), 9u);
    EXPECT_EQ(part.solid()->shellCount(), 3u);
    EXPECT_EQ(faceNames(*part.solid()),
              (std::set<std::string>{"imported_1/face:0", "imported_1/face:1", "imported_1/face:2",
                                     "extrude_1/cap_bottom", "extrude_1/cap_top/piece:0",
                                     "extrude_1/cap_top/piece:1", wall, "primitive_1/band/piece:0",
                                     "primitive_1/band/piece:1"}));
}

// A primitive that cannot be built fails, saying why. A torus with no tube has no form.
TEST(ExactConstruction, AFailedExactBuildFailsTheFeature) {
    const auto torus = PrimitiveFeature::makeTorus(5.0, 0.0);
    std::string why;
    EXPECT_EQ(torus->body({}, &why), nullptr);
    EXPECT_FALSE(why.empty());

    Document part;
    buildAlone(part, PrimitiveFeature::makeTorus(5.0, 0.0));
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.failedFeatureIndex(), 0);
    EXPECT_EQ(part.lastBuildMessage(), "Feature 'Torus' failed: " + why);
    EXPECT_EQ(part.solid(), nullptr);
}

// A feature of a part saved before persistent naming, which says that it is named by its geometry
// or by position, is built and named as any other (stage 7: an older build made it of facets,
// numbered).
TEST(ExactConstruction, ThoseNamedTheOlderWaysAreBuiltAsAnyOther) {
    using hz::model::NamingScheme;
    const auto slot = [] {
        auto sketch = std::make_shared<hz::doc::Sketch>();
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(1, -5), Vec2(20, -5)));
        sketch->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(20, 0), 5, -kPi / 2, kPi / 2));
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(20, 5), Vec2(1, 5)));
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(1, 5), Vec2(1, -5)));
        return sketch;
    }();
    const auto namesOf = [](const hz::topo::Solid& solid) {
        std::set<std::string> names = faceNames(solid);
        for (const auto& edge : solid.edges()) names.insert(edge.topoId.tag());
        return names;
    };
    for (const int kind : {0, 1, 2}) {
        SCOPED_TRACE(kind);
        const auto made = [&](NamingScheme naming) -> std::unique_ptr<hz::doc::Feature> {
            if (kind == 0) {
                auto cylinder = PrimitiveFeature::makeCylinder(5.0, 10.0);
                cylinder->setNaming(naming);
                cylinder->restoreFeatureID("one");
                return cylinder;
            }
            if (kind == 1) {
                auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(slot, Vec3(0, 0, 1), 3.0);
                extrude->setNaming(naming);
                extrude->restoreFeatureID("one");
                return extrude;
            }
            auto revolve = std::make_unique<hz::doc::RevolveFeature>(slot, Vec3(0, 0, 0),
                                                                     Vec3(0, 1, 0), kPi / 2);
            revolve->setNaming(naming);
            revolve->restoreFeatureID("one");
            return revolve;
        };
        std::string why;
        const auto stable = made(NamingScheme::Stable)->body({}, &why);
        ASSERT_NE(stable, nullptr) << why;
        expectExact(*stable);
        for (const NamingScheme naming : {NamingScheme::Positional, NamingScheme::FromGeometry}) {
            Document part;
            buildAlone(part, made(naming));
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            EXPECT_TRUE(part.partNote().empty()) << part.partNote();
            EXPECT_EQ(namesOf(*part.solid()), namesOf(*stable));
            EXPECT_EQ(volumeOf(*part.solid()), volumeOf(*stable));
        }
    }
}

// Each primitive, stood anywhere, is exact, and built in the frame its placement moves +Z's to: its
// corners, where its seam starts along that frame's x, are there.
TEST(ExactConstruction, EachPrimitiveStandsWhereItIsPut) {
    struct Case {
        const char* what;
        std::unique_ptr<PrimitiveFeature> feature;
        double volume;
        Vec3 middle;                ///< of its volume, in its own frame
        std::vector<Vec3> corners;  ///< in its own frame
    };
    std::vector<Case> cases;
    cases.push_back(
        {"a box",
         PrimitiveFeature::makeBox(2.0, 3.0, 4.0),
         24.0,
         {1, 1.5, 2},
         {{0, 0, 0}, {2, 0, 0}, {2, 3, 0}, {0, 3, 0}, {0, 0, 4}, {2, 0, 4}, {2, 3, 4}, {0, 3, 4}}});
    cases.push_back({"a cylinder",
                     PrimitiveFeature::makeCylinder(2.0, 5.0),
                     kPi * 4.0 * 5.0,
                     {0, 0, 2.5},
                     {{2, 0, 0}, {2, 0, 5}}});
    cases.push_back({"a sphere",
                     PrimitiveFeature::makeSphere(3.0),
                     4.0 / 3.0 * kPi * 27.0,
                     {0, 0, 0},
                     {{0, 0, -3}, {0, 0, 3}}});
    cases.push_back({"a frustum",
                     PrimitiveFeature::makeCone(3.0, 1.0, 4.0),
                     kPi * 4.0 / 3.0 * (9.0 + 3.0 + 1.0),
                     {0, 0, (9.0 + 2.0 * 3.0 + 3.0) / 13.0},
                     {{3, 0, 0}, {1, 0, 4}}});
    cases.push_back({"a cone",
                     PrimitiveFeature::makeCone(0.0, 2.0, 3.0),
                     kPi * 4.0 * 3.0 / 3.0,
                     {0, 0, 2.25},
                     {{0, 0, 0}, {2, 0, 3}}});
    cases.push_back({"a torus",
                     PrimitiveFeature::makeTorus(5.0, 1.5),
                     2.0 * kPi * kPi * 5.0 * 2.25,
                     {0, 0, 0},
                     {{6.5, 0, 0}}});
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        ASSERT_TRUE(c.feature->setVector("basePoint", Vec3(1.0, -2.0, 3.0)));
        ASSERT_TRUE(c.feature->setVector("axisDirection", Vec3(0.3, 1.0, 0.6)));
        std::vector<Vec3> corners;
        for (const Vec3& own : c.corners) corners.push_back(standing(*c.feature, own));
        const Vec3 middle = standing(*c.feature, c.middle);
        Document part;
        buildAlone(part, std::move(c.feature));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr) << part.partNote();
        expectExact(*part.solid());
        const auto mass = hz::model::MassPropertiesCalculator::compute(*part.solid());
        ASSERT_TRUE(mass.valid) << mass.problem;
        EXPECT_NEAR(mass.volume, c.volume, c.volume * 1e-9);
        EXPECT_LT((mass.centerOfMass - middle).length(), 1e-8);
        EXPECT_EQ(part.solid()->vertices().size(), corners.size());
        for (const auto& v : part.solid()->vertices()) {
            double nearest = 1e300;
            for (const Vec3& at : corners) nearest = std::min(nearest, (v.point - at).length());
            EXPECT_LT(nearest, 1e-11) << v.point.x << " " << v.point.y << " " << v.point.z;
        }
        expectMeshed(part, c.volume);
    }
}

// Ruling 2: a torus whose tube reaches its axis (a tube as wide as its ring, or wider), which
// master's factory refused, is refused as master refused it, in master's words (recorded at
// 0fe10934). The exact primitive's apple stays for the revolves that will need it. A torus with
// no tube has no exact form, and says so (AFailedExactBuildFailsTheFeature).
TEST(ExactConstruction, ATorusWhoseTubeReachesItsAxisIsRefusedAsBefore) {
    const std::string masters =
        "Feature 'Torus' failed: these dimensions do not make a solid: they must be positive (a "
        "cone may have one zero radius, a torus's tube must be thinner than its ring)";
    for (const double tube : {5.0, 6.0}) {
        SCOPED_TRACE(tube);
        auto torus = PrimitiveFeature::makeTorus(5.0, tube);
        std::string why;
        EXPECT_EQ(torus->body({}, &why), nullptr);
        Document part;
        buildAlone(part, std::move(torus));
        EXPECT_FALSE(part.rebuildModel());
        EXPECT_EQ(part.lastBuildMessage(), masters);
        EXPECT_EQ(part.solid(), nullptr);
    }
}

// Ruling 19: a box with a negative size is built as master built it, on the other side of its base
// along that axis: the exact box of its extents, each face named as master's factory names the
// face in that place (`left` at x = 0 and `right` at x = width, whichever side that is). Its
// volume and box, and each face's name and where it is, and every edge's name, are as recorded at
// 0fe10934.
TEST(ExactConstruction, ABoxWithANegativeSizeIsBuiltAsBefore) {
    struct Case {
        const char* what;
        std::unique_ptr<PrimitiveFeature> feature;
        Vec3 min;
        Vec3 max;
        std::map<std::string, Vec3> centres;  ///< each face's corners' mean, by its role
    };
    std::vector<Case> cases;
    cases.push_back({"-2 x 3 x -4, at the origin",
                     PrimitiveFeature::makeBox(-2.0, 3.0, -4.0),
                     {-2, 0, -4},
                     {0, 3, 0},
                     {{"bottom", {-1, 1.5, 0}},
                      {"front", {-1, 0, -2}},
                      {"right", {-2, 1.5, -2}},
                      {"back", {-1, 3, -2}},
                      {"left", {0, 1.5, -2}},
                      {"top", {-1, 1.5, -4}}}});
    cases.push_back({"-2 x -3 x 4, stood at (1, 2, 3) along (0.3, 1, 0.6)",
                     PrimitiveFeature::makeBox(-2.0, -3.0, 4.0),
                     {-0.91714598003856818, 0.38090033269053247, 3},
                     {2.4108158580520391, 5.5979992606877049, 7.9827287912243978},
                     {{"bottom", {0.24856205988429569, 1.3285401996143196, 4.4948186373673185}},
                      {"front", {0.53969988910315569, 3.7989996303438529, 4.2456821978060999}},
                      {"right", {-0.21173805101254867, 3.1275398299581716, 5.7405008351734192}},
                      {"back", {0.95396998891031537, 2.1798999630343849, 6.7370465934182988}},
                      {"left", {1.7054079290260198, 2.8513597634200654, 5.2422279560509795}},
                      {"top", {1.2451078181291753, 4.6503593937639183, 6.4879101538570794}}}});
    ASSERT_TRUE(cases[1].feature->setVector("basePoint", Vec3(1.0, 2.0, 3.0)));
    ASSERT_TRUE(cases[1].feature->setVector("axisDirection", Vec3(0.3, 1.0, 0.6)));
    const char* edges[] = {"back|bottom",  "back|left",   "back|right",   "back|top",
                           "bottom|front", "bottom|left", "bottom|right", "front|left",
                           "front|right",  "front|top",   "left|top",     "right|top"};
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        const std::string id = c.feature->featureID();
        Document part;
        buildAlone(part, std::move(c.feature));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr);
        const hz::topo::Solid& solid = *part.solid();
        EXPECT_EQ(solid.faceCount(), 6u);
        EXPECT_EQ(solid.edges().size(), 12u);
        EXPECT_EQ(solid.vertices().size(), 8u);
        EXPECT_NEAR(volumeOf(solid), 24.0, 24.0 * 1e-12);
        hz::math::BoundingBox box;
        for (const auto& v : solid.vertices()) box.expand(v.point);
        EXPECT_LT((box.min() - c.min).length(), 1e-12 * 10.0);
        EXPECT_LT((box.max() - c.max).length(), 1e-12 * 10.0);
        std::set<std::string> names;
        for (const auto& face : solid.faces()) {
            const std::string& tag = face.topoId.tag();
            names.insert(tag);
            ASSERT_EQ(tag.rfind(id + "/", 0), 0u) << tag;
            const auto expected = c.centres.find(tag.substr(id.size() + 1));
            ASSERT_NE(expected, c.centres.end()) << tag;
            Vec3 centre;
            int corners = 0;
            const hz::topo::HalfEdge* he = face.outerLoop->halfEdge;
            do {
                centre = centre + he->origin->point;
                ++corners;
                he = he->next;
            } while (he != face.outerLoop->halfEdge);
            centre = centre / static_cast<double>(corners);
            EXPECT_LT((centre - expected->second).length(), 1e-12 * 10.0) << tag;
        }
        EXPECT_EQ(names.size(), 6u);
        std::set<std::string> expectedEdges;
        for (const char* e : edges) expectedEdges.insert(id + "/edge:" + e);
        std::set<std::string> edgeNames;
        for (const auto& e : solid.edges()) edgeNames.insert(e.topoId.tag());
        EXPECT_EQ(edgeNames, expectedEdges);
        expectExact(solid);
        expectMeshed(part, 24.0);
    }
}

namespace {

/// A slot of two lines of 20 and two half circles of radius 5 on @p sketch: (20 x 10 + 25 pi) in
/// area.
void drawSlot(hz::doc::Sketch& sketch) {
    sketch.addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, -5), Vec2(20, -5)));
    sketch.addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(20, 0), 5, -kPi / 2, kPi / 2));
    sketch.addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(20, 5), Vec2(0, 5)));
    sketch.addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5, kPi / 2, 3 * kPi / 2));
}

/// The names @p recorded, "{k}" standing for the k-th entity of @p sketch ("e<id>").
std::set<std::string> namedFor(const std::set<std::string>& recorded,
                               const hz::doc::Sketch& sketch) {
    std::set<std::string> out;
    for (std::string name : recorded) {
        for (size_t k = 0; k < sketch.entities().size(); ++k) {
            const std::string mark = "{" + std::to_string(k) + "}";
            const size_t at = name.find(mark);
            if (at != std::string::npos) {
                name.replace(at, mark.size(), "e" + std::to_string(sketch.entities()[k]->id()));
            }
        }
        out.insert(name);
    }
    return out;
}

}  // namespace

// Extrusions are exact (stage 3): a Symmetric one, and one up to a face of a part built before it
// as a new body, plane and distance found as before; their faces' names those recorded at 1709c556,
// before the extrude was exact.
TEST(ExactConstruction, SymmetricAndUpToFaceExtrudesAreExact) {
    {
        SCOPED_TRACE("a slot, 6 each way");
        auto sketch = std::make_shared<hz::doc::Sketch>();
        drawSlot(*sketch);
        auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 6.0);
        extrude->setExtent(hz::doc::ExtrudeFeature::Extent::Symmetric);
        extrude->restoreFeatureID("extrude_1");
        Document part;
        part.setType(DocumentType::Part);
        part.addSketch(sketch);
        part.featureTree().addFeature(std::move(extrude));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr) << part.partNote();
        EXPECT_EQ(part.solid()->faceCount(), 6u);
        const double volume = (200.0 + 25.0 * kPi) * 6.0;
        EXPECT_NEAR(volumeOf(*part.solid()), volume, volume * 1e-9);
        hz::math::BoundingBox box;
        for (const auto& v : part.solid()->vertices()) box.expand(v.point);
        EXPECT_NEAR(box.min().z, -3.0, 1e-12);
        EXPECT_NEAR(box.max().z, 3.0, 1e-12);

        EXPECT_EQ(faceNames(*part.solid()),
                  namedFor({"extrude_1/cap_bottom", "extrude_1/cap_top", "extrude_1/side:{0}",
                            "extrude_1/side:{1}", "extrude_1/side:{2}", "extrude_1/side:{3}"},
                           *sketch));
        expectExact(*part.solid());
        expectMeshed(part, volume);
    }
    {
        SCOPED_TRACE("a rod down to a box's top, a new body");
        Document part;
        part.setType(DocumentType::Part);
        auto box = PrimitiveFeature::makeBox(10, 10, 10);
        box->restoreFeatureID("primitive_1");
        part.featureTree().addFeature(std::move(box));
        auto sketch = std::make_shared<hz::doc::Sketch>(
            hz::draft::SketchPlane(Vec3(25, 5, 20), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        sketch->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 2.0));
        part.addSketch(sketch);
        auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, -1), 1.0);
        extrude->setExtent(hz::doc::ExtrudeFeature::Extent::UpToFace);
        extrude->setUpToFace("primitive_1/top");
        extrude->setOperation(BodyOperation::NewBody);
        extrude->restoreFeatureID("extrude_2");
        part.featureTree().addFeature(std::move(extrude));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        const hz::topo::Solid* exact = part.solid();
        ASSERT_NE(exact, nullptr) << part.partNote();
        EXPECT_EQ(exact->shellCount(), 2u);
        EXPECT_EQ(exact->faceCount(), 9u);
        const double volume = 1000.0 + kPi * 4.0 * 10.0;
        EXPECT_NEAR(volumeOf(*exact), volume, volume * 1e-9);
        EXPECT_EQ(faceNames(*exact),
                  namedFor({"extrude_2/cap_bottom", "extrude_2/cap_top", "extrude_2/side:{0}",
                            "primitive_1/back", "primitive_1/bottom", "primitive_1/front",
                            "primitive_1/left", "primitive_1/right", "primitive_1/top"},
                           *sketch));
        expectExact(*exact);
        expectMeshed(part, volume);
    }
}

// An extrude that cannot be built fails, saying why. A slot a third of a micrometre across whose
// top line misses its arcs by 0.9 nm (within the profile's join tolerance of 1 nm), which a prism
// of facets took, is too loose a fit for an exact part of that size: its corners may be off its
// curves by a thousandth of its size at most (topo::ToleranceGrowth).
TEST(ExactConstruction, AFailedExactExtrudeFailsTheFeature) {
    const double s = 1e-5;
    const double gap = 9e-7;
    auto sketch = std::make_shared<hz::doc::Sketch>();
    sketch->addEntity(
        std::make_shared<hz::draft::DraftLine>(Vec2(0, -5 * s), Vec2(20 * s, -5 * s)));
    sketch->addEntity(
        std::make_shared<hz::draft::DraftArc>(Vec2(20 * s, 0), 5 * s, -kPi / 2, kPi / 2));
    sketch->addEntity(
        std::make_shared<hz::draft::DraftLine>(Vec2(20 * s, 5 * s + gap), Vec2(0, 5 * s + gap)));
    sketch->addEntity(
        std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5 * s, kPi / 2, 3 * kPi / 2));
    auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 3 * s);
    std::string why;
    EXPECT_EQ(extrude->body({}, &why), nullptr);
    EXPECT_FALSE(why.empty());

    Document part;
    part.setType(DocumentType::Part);
    part.addSketch(sketch);
    part.featureTree().addFeature(std::move(extrude));
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage(), "Feature 'Extrude' failed: " + why);
    EXPECT_EQ(part.solid(), nullptr);
}

namespace {

/// A quarter circle of radius 3 about the origin from the axis at (0, -3) to (3, 0), then a line
/// up to the axis at (0, 4), on @p sketch: a hemisphere under a cone, 30 pi a whole turn.
void drawPoleAndApex(hz::doc::Sketch& sketch) {
    sketch.addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 3, -kPi / 2, 0));
    sketch.addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(3, 0), Vec2(0, 4)));
    sketch.addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 4), Vec2(0, -3)));
}

/// @p sketch turned by @p angle about its y axis, "revolve_1".
std::unique_ptr<hz::doc::RevolveFeature> revolveOf(const std::shared_ptr<hz::doc::Sketch>& sketch,
                                                   double angle) {
    auto revolve =
        std::make_unique<hz::doc::RevolveFeature>(sketch, Vec3(0, 0, 0), Vec3(0, 1, 0), angle);
    revolve->restoreFeatureID("revolve_1");
    return revolve;
}

}  // namespace

// A revolve is exact (stage 3): a hemisphere under a cone (a pole and an apex), a whole turn and a
// quarter, 30 pi and a quarter of it.
TEST(ExactConstruction, ARevolveIsExact) {
    struct Case {
        double angle;
        std::set<std::string> names;
    };
    const std::vector<Case> cases = {
        {2 * kPi, {"revolve_1/revolved:{0}", "revolve_1/revolved:{1}"}},
        {kPi / 2,
         {"revolve_1/cap_end", "revolve_1/cap_start", "revolve_1/revolved:{0}",
          "revolve_1/revolved:{1}"}}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.angle);
        auto sketch = std::make_shared<hz::doc::Sketch>();
        drawPoleAndApex(*sketch);
        Document part;
        part.setType(DocumentType::Part);
        part.addSketch(sketch);
        part.featureTree().addFeature(revolveOf(sketch, c.angle));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr) << part.partNote();
        const double volume = 15.0 * c.angle;
        EXPECT_NEAR(volumeOf(*part.solid()), volume, volume * 1e-9);
        EXPECT_EQ(faceNames(*part.solid()), namedFor(c.names, *sketch));
        expectExact(*part.solid());
        expectMeshed(part, volume);
    }
}

// A revolve that cannot be built fails, saying why. An arc that touches the axis and ends a hair
// past that, still on it to the model's resolution, turns no solid.
TEST(ExactConstruction, AFailedExactRevolveFailsTheFeature) {
    const double end = kPi + 1e-4;
    auto sketch = std::make_shared<hz::doc::Sketch>();
    sketch->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(1, 0), 1.0, kPi / 2, end));
    sketch->addEntity(
        std::make_shared<hz::draft::DraftLine>(Vec2(1 + std::cos(end), std::sin(end)), Vec2(1, 1)));
    auto revolve = revolveOf(sketch, 2 * kPi);
    std::string why;
    EXPECT_EQ(revolve->body({}, &why), nullptr);
    EXPECT_FALSE(why.empty());

    Document part;
    part.setType(DocumentType::Part);
    part.addSketch(sketch);
    part.featureTree().addFeature(std::move(revolve));
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage(), "Feature 'Revolve' failed: " + why);
    EXPECT_EQ(part.solid(), nullptr);
}

namespace {

/// A hole of @p type ("Simple", "Counterbore" or "Countersink") 5 across and 6 deep into the top
/// of a 20 x 20 x 10 box at its middle, its point 118 degrees: "hole_1". A counterbore 9 across and
/// 3 deep; a countersink 10 across at 90 degrees.
std::unique_ptr<hz::doc::HoleFeature> holeOf(int type) {
    auto hole = hz::doc::HoleFeature::make("primitive_1/top", Vec3(10, 10, 10), 5.0, 6.0);
    hole->restoreFeatureID("hole_1");
    if (type == 1) {
        EXPECT_TRUE(hole->setParameter("type", 1));
        EXPECT_TRUE(hole->setParameter("boreDiameter", 9.0));
        EXPECT_TRUE(hole->setParameter("boreDepth", 3.0));
    } else if (type == 2) {
        EXPECT_TRUE(hole->setParameter("type", 2));
        EXPECT_TRUE(hole->setParameter("sinkDiameter", 10.0));
        EXPECT_TRUE(hole->setParameter("sinkAngle", kPi / 2));
    }
    return hole;
}

std::unique_ptr<PrimitiveFeature> boxToDrill() {
    auto box = PrimitiveFeature::makeBox(20, 20, 10);
    box->restoreFeatureID("primitive_1");
    return box;
}

}  // namespace

// Holes are exact tools (stage 3): each type's half-section turned exactly, its surfaces named for
// what they are (`top`, `wall`, `bottom`, `bore`, `boreFloor`, `sink`), the tool valid and
// measuring its closed form. The drilled part is exact (stage 5).
TEST(ExactConstruction, EachHoleToolIsExact) {
    // The tool runs from a lead above the face (2% of the depth, and a micrometre) to the depth,
    // and on to its point: a cone of 118 degrees.
    const double lead = 0.02 * 6.0 + 1e-6;
    const double r = 2.5;
    const double tip = r / std::tan(118.0 * kPi / 360.0);
    const double point = kPi * r * r * tip / 3.0;
    const double sinkTop = 5.0 + lead;  // the countersink's slope is 1: 90 degrees across
    struct Case {
        const char* what;
        double toolVolume;
        std::set<std::string> faces;
        double drilled;  ///< what the hole takes out of the box, exactly
    };
    const std::vector<Case> cases = {
        {"simple",
         kPi * r * r * (6.0 + lead) + point,
         {"hole_1/bottom", "hole_1/top", "hole_1/wall"},
         kPi * r * r * 6.0 + point},
        {"counterbore",
         kPi * 4.5 * 4.5 * (3.0 + lead) + kPi * r * r * 3.0 + point,
         {"hole_1/bore", "hole_1/boreFloor", "hole_1/bottom", "hole_1/top", "hole_1/wall"},
         kPi * 4.5 * 4.5 * 3.0 + kPi * r * r * 3.0 + point},
        {"countersink",
         kPi * (2.5 + lead) * (sinkTop * sinkTop + sinkTop * r + r * r) / 3.0 + kPi * r * r * 3.5 +
             point,
         {"hole_1/bottom", "hole_1/sink", "hole_1/top", "hole_1/wall"},
         kPi * 2.5 * (5.0 * 5.0 + 5.0 * r + r * r) / 3.0 + kPi * r * r * 3.5 + point}};
    for (std::size_t type = 0; type < cases.size(); ++type) {
        const Case& c = cases[type];
        SCOPED_TRACE(c.what);
        std::string why;
        const auto box = boxToDrill()->body({}, &why);
        ASSERT_NE(box, nullptr) << why;
        hz::doc::BuildContext context;
        context.bodies = {box.get()};
        const auto hole = holeOf(static_cast<int>(type));
        const auto tool = hole->body(context, &why);
        ASSERT_NE(tool, nullptr) << why;
        EXPECT_TRUE(tool->isValid()) << tool->validationReport();
        const auto issues = hz::topo::validateExact(*tool, hz::topo::exactTolerance(*tool));
        EXPECT_TRUE(issues.empty())
            << issues.size()
            << " issues, the first: " << (issues.empty() ? "" : issues.front().detail);
        EXPECT_NEAR(volumeOf(*tool), c.toolVolume, c.toolVolume * 1e-9);
        EXPECT_EQ(faceNames(*tool), c.faces);
        expectExact(*tool);

        Document part;
        part.setType(DocumentType::Part);
        part.featureTree().addFeature(boxToDrill());
        part.featureTree().addFeature(holeOf(static_cast<int>(type)));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr) << part.partNote();
        EXPECT_NEAR(volumeOf(*part.solid()), 4000.0 - c.drilled, 4000.0 * 1e-9);
        // The box's six faces and the hole's but its mouth's.
        EXPECT_EQ(part.solid()->faceCount(), 6 + c.faces.size() - 1);
    }
}
