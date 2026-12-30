// A part as its build made it: its exact bodies gathered, and each meshed once for the display, as
// finely as its features ask, its mesh kept while the body is as it was.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../DrawnMesh.h"
#include "../TimeLimits.h"
#include "BodyInFacets.h"
#include "BuiltPart.h"
#include "PartShape.h"
#include "StepTestText.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/ModelCommands.h"
#include "horizon/document/Sketch.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Units.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::doc::DocumentType;
using hz::doc::ImportedBodyFeature;
using hz::doc::PartNoteKind;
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

std::unique_ptr<ImportedBodyFeature> imported(std::unique_ptr<hz::topo::Solid> body,
                                              const std::string& source = "part.step") {
    return std::make_unique<ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(body)), source);
}

/// @p part made a part of @p body alone, imported.
void importInto(Document& part, std::unique_ptr<hz::topo::Solid> body) {
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(imported(std::move(body)));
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

/// A feature that makes nothing of the part that it takes, and fails.
class Spoils : public hz::doc::Feature {
public:
    std::string name() const override { return "Spoils"; }
    std::string featureID() const override { return "spoils"; }
    bool applyTo(hz::doc::BuiltPart& part, const hz::doc::BuildContext& /*context*/,
                 std::string* reason) const override {
        part.takeBodies();
        if (reason) *reason = "it was told to";
        return false;
    }
};

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

std::set<std::string> faceNames(const hz::topo::Solid& solid) {
    std::set<std::string> names;
    for (const auto& face : solid.faces()) names.insert(face.topoId.tag());
    return names;
}

/// Each face of @p solid exact, and named for a feature.
void expectExact(const hz::topo::Solid& solid) {
    for (const auto& face : solid.faces()) {
        EXPECT_NE(face.exactSurface, nullptr) << face.topoId.tag();
        EXPECT_NE(face.topoId.tag().find('/'), std::string::npos) << face.topoId.tag();
    }
}

/// The part's kept mesh, as the display draws it, covers each of its faces, one entry of faceTags
/// a face, and encloses its exact volume within the mesh's own error, its area times its
/// tolerance.
void expectMeshed(const Document& part, double volume) {
    ASSERT_NE(part.mesh(), nullptr);
    const hz::geo::MeshData& mesh = *part.mesh();
    ASSERT_TRUE(mesh.hasFaces());
    EXPECT_EQ(mesh.faceTags.size(), part.solid()->faceCount());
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

/// An import that sets its build's cancel as it is read for the @p at-th time: a cancel that comes
/// at a known point of a build, in any build.
class Cancelling : public ImportedBodyFeature {
public:
    Cancelling(std::unique_ptr<hz::topo::Solid> body, hz::doc::BuildControl& control, int at)
        : ImportedBodyFeature(std::shared_ptr<const hz::topo::Solid>(std::move(body)), "part.step"),
          m_control(control),
          m_at(at) {}

    std::unique_ptr<hz::topo::Solid> body(const hz::doc::BuildContext& context,
                                          std::string* reason) const override {
        if (++m_reads == m_at) m_control.cancel = true;
        return ImportedBodyFeature::body(context, reason);
    }

    int reads() const { return m_reads; }

private:
    hz::doc::BuildControl& m_control;
    int m_at;
    mutable int m_reads = 0;
};

/// An import that counts the copies of its body as read that its builds made.
class Counting : public ImportedBodyFeature {
public:
    explicit Counting(std::unique_ptr<hz::topo::Solid> body)
        : ImportedBodyFeature(std::shared_ptr<const hz::topo::Solid>(std::move(body)),
                              "part.step") {}

    std::unique_ptr<hz::topo::Solid> body(const hz::doc::BuildContext& context,
                                          std::string* reason) const override {
        ++m_copies;
        return ImportedBodyFeature::body(context, reason);
    }

    int copies() const { return m_copies; }

private:
    mutable int m_copies = 0;
};

/// A part made of one feature's body, as a build has it when it comes to draw it.
std::unique_ptr<hz::doc::BuiltPart> ready(const hz::doc::Feature& feature) {
    std::string reason;
    auto part = std::make_unique<hz::doc::BuiltPart>();
    EXPECT_EQ(part->start(feature, feature.body({}, &reason), &reason), hz::doc::Applied::Done)
        << reason;
    return part;
}

/// The shape @p part's last build made, as its document keeps it.
const hz::doc::PartShape& shapeOf(const Document& part) {
    EXPECT_NE(part.shape(), nullptr);
    static const hz::doc::PartShape kNone;
    return part.shape() ? *part.shape() : kNone;
}

/// @p part made of an imported cylinder (radius 1, height 2, at the origin) and a primitive
/// cylinder as a new body beside it (radius 1, height 2, standing at (5, 0, 0)), which
/// @p primitive is set to.
void importBesidePrimitive(Document& part, hz::doc::PrimitiveFeature*& primitive) {
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    auto cylinder = hz::doc::PrimitiveFeature::makeCylinder(1.0, 2.0);
    cylinder->setOperation(BodyOperation::NewBody);
    EXPECT_TRUE(cylinder->setVector("basePoint", Vec3(5, 0, 0)));
    primitive = cylinder.get();
    part.featureTree().addFeature(std::move(cylinder));
}

/// Whether two meshes are one and the same, number by number.
bool sameMesh(const std::shared_ptr<const hz::geo::MeshData>& a,
              const std::shared_ptr<const hz::geo::MeshData>& b) {
    if (a == nullptr || b == nullptr) return a == b;
    return a->positions == b->positions && a->normals == b->normals && a->indices == b->indices &&
           a->triangleFaces == b->triangleFaces && a->faceTags == b->faceTags &&
           a->edges.size() == b->edges.size() &&
           std::equal(a->edges.begin(), a->edges.end(), b->edges.begin(),
                      [](const auto& one, const auto& other) {
                          return one.tag == other.tag && one.points == other.points;
                      });
}

}  // namespace

// An imported cylinder's part is the body as read: three whole faces on their surfaces.
TEST(PartShape, AnImportedBodyIsItsExactFaces) {
    Document part;
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_TRUE(part.partNote().empty()) << part.partNote();
    EXPECT_EQ(part.partNoteKind(), PartNoteKind::None);
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    expectExact(*part.solid());
    EXPECT_NEAR(volumeOf(*part.solid()), 2.0 * kPi, 2.0 * kPi * 1e-9);
    expectMeshed(part, 2.0 * kPi);

    // It is the part the plain build gives.
    const auto built = part.featureTree().build();
    ASSERT_NE(built, nullptr);
    EXPECT_EQ(part.solid()->faceCount(), built->faceCount());
    EXPECT_EQ(faceNames(*part.solid()), faceNames(*built));
    EXPECT_EQ(volumeOf(*part.solid()), volumeOf(*built));

    // A band with no seam, its top rim's vertex two radians round: the seam inserted as it is
    // read splits the top rim in two. Each is a chord of the one curve, and model::logicalEdge
    // names the curve from either.
    std::string band = hz::step_text::bandCylinder();
    const std::string top = "#12 = CARTESIAN_POINT('',(1.,0.,2.));";
    ASSERT_NE(band.find(top), std::string::npos);
    band.replace(band.find(top), top.size(),
                 "#12 = CARTESIAN_POINT('',(" + hz::step_text::real(std::cos(2.0)) + "," +
                     hz::step_text::real(std::sin(2.0)) + ",2.));");
    Document seamed;
    importInto(seamed, read(band));
    ASSERT_TRUE(seamed.rebuildModel()) << seamed.lastBuildMessage();
    ASSERT_NE(seamed.solid(), nullptr) << seamed.partNote();
    expectExact(*seamed.solid());
    std::map<std::string, std::set<std::string>> pieces;
    for (const auto& edge : seamed.solid()->edges()) {
        const std::string& name = edge.topoId.tag();
        pieces[hz::model::logicalEdge(name)].insert(name);
    }
    const auto split = std::find_if(pieces.begin(), pieces.end(),
                                    [](const auto& curve) { return curve.second.size() == 2; });
    ASSERT_NE(split, pieces.end()) << "the top rim in two";
    EXPECT_EQ(split->second,
              (std::set<std::string>{split->first + "/chord:0", split->first + "/chord:1"}));
    EXPECT_NEAR(volumeOf(*seamed.solid()), 2.0 * kPi, 2.0 * kPi * 1e-9);
}

// A part of flat faces whose corner stands off its faces' planes, by what its reader accepted as a
// gap, is drawn whole. A 4 mm block and a 4 inch one, each with a corner 1e-7 and 1e-5 (in its
// unit) high.
TEST(PartShape, AFlatPartWithAGapItsReaderAcceptedIsDrawnWhole) {
    const std::string corner = "CARTESIAN_POINT('',(4.,4.,4.))";
    for (const auto unit : {hz::math::LengthUnit::Millimetre, hz::math::LengthUnit::Inch}) {
        for (const std::string raised : {"4.0000001", "4.00001"}) {
            std::string text = hz::step_text::block(false);
            ASSERT_NE(text.find(corner), std::string::npos);
            text.replace(text.find(corner), corner.size(),
                         "CARTESIAN_POINT('',(4.,4.," + raised + "))");
            hz::io::StepReadOptions options;
            options.unknownLengthUnit = unit;
            auto solids = hz::io::StepFormat::fromString(text, nullptr, nullptr, options);
            ASSERT_EQ(solids.size(), 1u) << hz::io::StepFormat::lastError();
            Document part;
            importInto(part, std::move(solids.front()));
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            ASSERT_NE(part.mesh(), nullptr);
            EXPECT_EQ(part.mesh()->indices.size(), 36u);
            EXPECT_TRUE(part.partNote().empty())
                << raised << " " << hz::math::symbolOf(unit) << ": " << part.partNote();
        }
    }
}

// A cut after the import, and an import joined to the part, are Booleans on the exact bodies: a
// face the cut leaves whole has the name it had. A datum changes nothing.
TEST(PartShape, ABooleanAfterAnImportIsOnItsExactFaces) {
    Document part;
    part.setType(DocumentType::Part);
    auto cylinder = imported(read(hz::step_text::externalStyleCylinder()), "cylinder.step");
    cylinder->restoreFeatureID("imported_1");
    part.featureTree().addFeature(std::move(cylinder));
    auto rectangle = cut(0, -2, 2, 2, 1.0);
    rectangle->restoreFeatureID("extrude_1");
    part.featureTree().addFeature(std::move(rectangle));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_TRUE(part.partNote().empty()) << part.partNote();
    EXPECT_EQ(part.partNoteKind(), PartNoteKind::None);
    EXPECT_EQ(part.solid()->faceCount(), 5u) << "its own three, the cut's floor and wall";
    expectExact(*part.solid());
    EXPECT_NEAR(volumeOf(*part.solid()), 1.5 * kPi, 1.5 * kPi * 1e-9);
    expectMeshed(part, 1.5 * kPi);
    std::set<std::string> names = faceNames(*part.solid());
    for (const char* kept : {"imported_1/face:0", "imported_1/face:1", "imported_1/face:2"}) {
        EXPECT_EQ(names.erase(kept), 1u) << kept;
    }
    EXPECT_EQ(names.size(), 2u) << "the cut's floor and wall";
    for (const auto& name : names) EXPECT_EQ(name.rfind("extrude_1/", 0), 0u) << name;
    const auto built = part.featureTree().build();
    ASSERT_NE(built, nullptr);
    EXPECT_EQ(faceNames(*part.solid()), faceNames(*built));

    Document joined;
    importInto(joined, read(hz::step_text::externalStyleCylinder()));
    auto again = imported(read(hz::step_text::cClip()));
    again->setOperation(BodyOperation::Join);
    joined.featureTree().addFeature(std::move(again));
    ASSERT_TRUE(joined.rebuildModel()) << joined.lastBuildMessage();
    ASSERT_NE(joined.solid(), nullptr) << joined.partNote();
    EXPECT_EQ(joined.solid()->shellCount(), 1u);

    // A datum is no change to the part.
    Document datum;
    importInto(datum, read(hz::step_text::externalStyleCylinder()));
    datum.featureTree().addFeature(hz::doc::DatumFeature::makePlane(
        hz::model::DatumPlane{Vec3(0, 0, 5), Vec3(0, 0, 1), Vec3(1, 0, 0)}));
    ASSERT_TRUE(datum.rebuildModel()) << datum.lastBuildMessage();
    EXPECT_NE(datum.solid(), nullptr) << datum.partNote();
}

// Two bodies imported as new bodies are both exact, each named for its own
// feature. One is a C-shaped clip whose corners wind against its faces: it is gathered facing
// out, as its faces say, so the two measure their sum.
TEST(PartShape, TwoImportedBodiesAreBothExact) {
    Document part;
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    part.featureTree().addFeature(
        imported(read(hz::step_text::cClip(Vec3(10, 0, 0))), "clip.step"));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->faceCount(), 9u);
    EXPECT_EQ(part.solid()->shellCount(), 2u);
    expectExact(*part.solid());
    std::set<std::string> features;
    for (const auto& name : faceNames(*part.solid())) {
        features.insert(name.substr(0, name.find('/')));
    }
    EXPECT_EQ(features.size(), 2u);
    EXPECT_NEAR(volumeOf(*part.solid()), 4.5 * kPi, 4.5 * kPi * 1e-9);
    expectMeshed(part, 4.5 * kPi);
}

// A face that cannot be meshed (its side's half-edge with no pcurve to lay it out by) is left out
// of the drawing, the note naming it and why. The part has it all the same, and the rest is drawn;
// a body beside it is, whole, and says nothing.
TEST(PartShape, AFaceThatCannotBeMeshedIsSaidAndTheRestDrawn) {
    auto body = read(hz::step_text::externalStyleCylinder());
    ASSERT_NE(body, nullptr);
    for (auto& face : body->faces()) {
        if (face.exactSurface->kind() != hz::geo::SurfaceKind::Cylinder) continue;
        face.outerLoop->halfEdge->pcurve = nullptr;
    }
    Document part;
    importInto(part, std::move(body));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    ASSERT_NE(part.mesh(), nullptr);
    const std::set<std::string> drawn(part.mesh()->faceTags.begin(), part.mesh()->faceTags.end());
    EXPECT_FALSE(part.mesh()->indices.empty()) << "its ends are drawn";
    EXPECT_EQ(part.partNoteKind(), PartNoteKind::NotDrawn);
    const std::string said = part.featureTree().feature(0)->featureID() + "/face:";
    EXPECT_EQ(part.partNote().rfind(said, 0), 0u) << part.partNote();
    const std::string note = part.partNote();

    auto beside = hz::doc::PrimitiveFeature::makeBox(1.0, 1.0, 1.0);
    beside->setOperation(BodyOperation::NewBody);
    ASSERT_TRUE(beside->setVector("basePoint", Vec3(20, 0, 0)));
    part.featureTree().addFeature(std::move(beside));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const hz::doc::PartShape& both = shapeOf(part);
    ASSERT_EQ(both.bodies.size(), 2u);
    EXPECT_EQ(both.bodiesMeshed, 1u) << "the box alone";
    EXPECT_EQ(both.bodies[0].notDrawn, note) << "kept with the cylinder";
    EXPECT_TRUE(both.bodies[1].notDrawn.empty()) << both.bodies[1].notDrawn;
    EXPECT_EQ(part.partNote(), note);
}

// A part with a face turned inside out by its flag alone, whose loop runs against its sense, has no
// measure, which says so.
TEST(PartShape, AFaceThatRunsAgainstItsSenseIsSaid) {
    auto flipped = read(hz::step_text::externalStyleCylinder());
    ASSERT_NE(flipped, nullptr);
    for (auto& face : flipped->faces()) {
        if (face.exactSurface->kind() == hz::geo::SurfaceKind::Cylinder) {
            face.reversed = !face.reversed;
        }
    }
    Document one;
    importInto(one, std::move(flipped));
    ASSERT_TRUE(one.rebuildModel()) << one.lastBuildMessage();
    const auto measured = hz::model::MassPropertiesCalculator::compute(*one.solid());
    EXPECT_FALSE(measured.valid);
    EXPECT_NE(measured.problem.find("runs against its sense"), std::string::npos)
        << measured.problem;
}

namespace {

/// A part of the import @p body alone, saved and opened in @p opened, and built; what opening it
/// said in @p report.
void saveAndOpen(std::unique_ptr<hz::doc::ImportedBodyFeature> body, Document& opened,
                 hz::io::ImportReport& report) {
    ASSERT_NE(body, nullptr);
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(std::move(body));
    std::string error;
    ASSERT_TRUE(hz::io::NativeFormat::documentFromJson(
        hz::io::NativeFormat::documentToJson(original, false), opened, &error, &report))
        << error;
    ASSERT_TRUE(opened.rebuildModel()) << opened.lastBuildMessage();
}

}  // namespace

// Stage 7, Task 13: a part whose imported body's STEP is not exact has it in flat faces, and says
// so: the import's own note, for as long as it is in the part.
TEST(PartShape, AnImportThatIsNotExactIsInFlatFacesAndSaysSo) {
    Document opened;
    hz::io::ImportReport report;
    ASSERT_NO_FATAL_FAILURE(saveAndOpen(hz::in_facets::importedFlat(), opened, report));
    ASSERT_NE(opened.solid(), nullptr) << opened.partNote();
    EXPECT_TRUE(opened.mesh());
    EXPECT_NEAR(volumeOf(*opened.solid()), hz::in_facets::kFlatBodysVolume, 1e-9);
    EXPECT_EQ(opened.partNoteKind(), PartNoteKind::ImportedInFlatFaces);
    ASSERT_EQ(report.converted.size(), 1u);
    EXPECT_EQ(opened.partNote(), report.converted.front());

    // A rebuild of the same takes it as it was, note and all.
    const auto* shown = opened.solid();
    opened.featureTree().markChanged();
    ASSERT_TRUE(opened.rebuildModel()) << opened.lastBuildMessage();
    EXPECT_EQ(opened.solid(), shown);
    EXPECT_EQ(opened.partNoteKind(), PartNoteKind::ImportedInFlatFaces);

    // Cut, it is said still; suppressed, no more.
    auto block = hz::doc::PrimitiveFeature::makeBox(4.0, 4.0, 40.0);
    block->setOperation(hz::doc::BodyOperation::Cut);
    opened.featureTree().addFeature(std::move(block));
    ASSERT_TRUE(opened.rebuildModel()) << opened.lastBuildMessage();
    ASSERT_NE(opened.solid(), nullptr) << opened.partNote();
    EXPECT_NE(opened.solid(), shown);
    EXPECT_EQ(opened.partNoteKind(), PartNoteKind::ImportedInFlatFaces);
    opened.featureTree().feature(0)->setSuppressed(true);
    opened.featureTree().feature(1)->setOperation(hz::doc::BodyOperation::NewBody);
    ASSERT_TRUE(opened.rebuildModel()) << opened.lastBuildMessage();
    EXPECT_NE(opened.solid(), nullptr);
    EXPECT_EQ(opened.partNoteKind(), PartNoteKind::None) << opened.partNote();
}

// One with a face that cannot be cut where its surface is has been flat between its edges since it
// was imported, and is written so: an old part keeps the shape it had. (A file with such a face is
// not imported any more: test_FlatImports.)
TEST(PartShape, AnOldPartsBodyWithAStraySideKeepsItsShape) {
    Document opened;
    hz::io::ImportReport report;
    ASSERT_NO_FATAL_FAILURE(saveAndOpen(
        hz::in_facets::importedAt(hz::in_facets::bodyIn(hz::in_facets::boxFileWithAStraySide()),
                                  Vec3(1, 2, 3)),
        opened, report));
    ASSERT_NE(opened.solid(), nullptr) << opened.partNote();
    EXPECT_EQ(opened.solid()->faceCount(), 6u);
    EXPECT_NEAR(volumeOf(*opened.solid()), 7.0 * 11.0 * 13.0, 1e-9);
}

// The part follows the history through undo and redo.
TEST(PartShape, AnUndoAfterAFeatureBringsItBack) {
    Document part;
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const auto names = faceNames(*part.solid());

    const double whole = volumeOf(*part.solid());

    part.undoStack().push(
        std::make_unique<hz::doc::AddFeatureCommand>(part, cut(0, -2, 2, 2, 1.0)));
    ASSERT_TRUE(part.needsBuild());
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const auto cutNames = faceNames(*part.solid());
    EXPECT_NE(cutNames, names);
    EXPECT_NEAR(volumeOf(*part.solid()), 0.75 * whole, 1e-9);

    part.undoStack().undo();
    ASSERT_TRUE(part.needsBuild());
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_EQ(faceNames(*part.solid()), names);
    EXPECT_NEAR(volumeOf(*part.solid()), whole, 1e-9);
    expectMeshed(part, whole);

    part.undoStack().redo();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_EQ(faceNames(*part.solid()), cutNames);
    EXPECT_NEAR(volumeOf(*part.solid()), 0.75 * whole, 1e-9);
    expectMeshed(part, 0.75 * whole);
}

// Ruling 51: the part's shape is made once, and reused while the bodies it was made from are as
// they were. A rebuild for anything else (a datum added, an edit marked) gives the same object. A
// changed import makes it again.
TEST(PartShape, ARebuildWithItsImportsUnchangedReusesIt) {
    Document part;
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    part.featureTree().addFeature(imported(read(hz::step_text::cClip(Vec3(10, 0, 0))), "clip"));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const hz::topo::Solid* made = part.solid();
    ASSERT_NE(made, nullptr) << part.partNote();
    const auto* mesh = part.mesh().get();
    ASSERT_NE(mesh, nullptr);

    part.featureTree().markChanged();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_EQ(part.solid(), made) << "made again for no change to its imports";
    EXPECT_EQ(part.mesh().get(), mesh);

    part.featureTree().addFeature(hz::doc::DatumFeature::makePlane(
        hz::model::DatumPlane{Vec3(0, 0, 5), Vec3(0, 0, 1), Vec3(1, 0, 0)}));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_EQ(part.solid(), made);

    // A worker builds a copy, its imports read again from the part's STEP text. The first such
    // read may define them a little otherwise than the import did (a frame renormalised in its
    // last bit, a scale folded in), so its build may make the shape again; the document
    // takes that build, and every later copy reads them as that one did, and reuses it.
    const auto workerBuild = [&part](Document& copy) {
        std::string error;
        ASSERT_TRUE(hz::io::NativeFormat::documentFromJson(
            hz::io::NativeFormat::documentToJson(part, false), copy, &error))
            << error;
        hz::doc::BuildOptions given;
        given.previous = part.shape();
        ASSERT_TRUE(part.applyBuild(copy.buildWithDiagnostics(nullptr, given)))
            << part.lastBuildMessage();
    };
    Document firstCopy;
    workerBuild(firstCopy);
    const hz::topo::Solid* fromCopy = part.solid();
    ASSERT_NE(fromCopy, nullptr) << part.partNote();
    Document secondCopy;
    workerBuild(secondCopy);
    EXPECT_EQ(part.solid(), fromCopy) << "made again for a copy of the same imports";
    std::string error;
    hz::doc::BuildOptions options;

    // Another body under the same feature's name is not taken for it.
    Document other;
    importInto(other, read(hz::step_text::block(false)));
    other.featureTree().feature(0)->restoreFeatureID(part.featureTree().feature(0)->featureID());
    Document cylinder;
    importInto(cylinder, read(hz::step_text::externalStyleCylinder()));
    cylinder.featureTree().feature(0)->restoreFeatureID(part.featureTree().feature(0)->featureID());
    ASSERT_TRUE(cylinder.rebuildModel()) << cylinder.lastBuildMessage();
    ASSERT_NE(cylinder.solid(), nullptr) << cylinder.partNote();
    options.previous = cylinder.shape();
    ASSERT_TRUE(other.applyBuild(other.buildWithDiagnostics(nullptr, options)))
        << other.lastBuildMessage();
    ASSERT_NE(other.solid(), nullptr) << other.partNote();
    EXPECT_NE(other.solid(), cylinder.solid());
    EXPECT_EQ(other.solid()->faceCount(), 6u);

    // Nor one with the same counts, senses and corners whose surfaces are not the same: the
    // block with two of its faces' planes swapped. It goes on to make one of its own, and is
    // cancelled here as it begins (a body no exact form holds is refused, but only after the
    // mesher has searched for seconds).
    Document block;
    importInto(block, read(hz::step_text::block(false)));
    ASSERT_TRUE(block.rebuildModel()) << block.lastBuildMessage();
    ASSERT_NE(block.solid(), nullptr) << block.partNote();
    auto swapped = read(hz::step_text::block(false));
    ASSERT_NE(swapped, nullptr);
    std::swap(swapped->faces()[2].exactSurface, swapped->faces()[3].exactSurface);
    const auto wrongBody = imported(std::move(swapped));
    wrongBody->restoreFeatureID(block.featureTree().feature(0)->featureID());
    for (const bool wrong : {false, true}) {
        SCOPED_TRACE(wrong);
        const hz::doc::Feature& feature = wrong ? *wrongBody : *block.featureTree().feature(0);
        const auto built = ready(feature);
        hz::doc::BuildControl control;
        control.cancel = true;
        const auto made = hz::doc::makeShape(*built, {}, block.shape(), &control);
        EXPECT_EQ(made == nullptr, wrong) << "taken for the block";
        EXPECT_EQ(control.total.load(), wrong ? 1 : 0) << "its step begun";
    }

    // Nor a B-spline cap whose net differs inside its rim, its corners the same.
    const auto cap = [](double spread) {
        return read(hz::step_text::seamedHemisphere(
            "#20,#21,#22", hz::step_text::splineSphereSurface(10.0, spread)));
    };
    Document dome;
    importInto(dome, cap(0.0));
    ASSERT_TRUE(dome.rebuildModel()) << dome.lastBuildMessage();
    ASSERT_NE(dome.solid(), nullptr) << dome.partNote();
    Document revised;
    importInto(revised, cap(1e-6));
    revised.featureTree().feature(0)->restoreFeatureID(dome.featureTree().feature(0)->featureID());
    options.previous = dome.shape();
    ASSERT_TRUE(revised.applyBuild(revised.buildWithDiagnostics(nullptr, options)))
        << revised.lastBuildMessage();
    EXPECT_NE(revised.solid(), dome.solid()) << "taken for the first dome";

    // A document read in place of what it held forgets its shape.
    ASSERT_TRUE(hz::io::NativeFormat::documentFromJson(
        hz::io::NativeFormat::documentToJson(block, false), dome, &error))
        << error;
    EXPECT_EQ(dome.solid(), nullptr);
    EXPECT_EQ(dome.shape(), nullptr);

    // The clip suppressed: the cylinder alone, made again; and back, made again with both.
    part.featureTree().feature(1)->setSuppressed(true);
    part.featureTree().markChanged();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_NE(part.solid(), made);
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    part.featureTree().feature(1)->setSuppressed(false);
    part.featureTree().markChanged();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->faceCount(), 9u);
    expectExact(*part.solid());
}

// Ruling 51: a cancel that comes once the features are built leaves the build cancelled, with no
// part. The cancel comes from the last import as its body is asked for, so it falls there every
// time, in any build: no race. One that comes after stops the drawing before it meshes. (That
// meshing stops between faces is TrimmedFaceMesher.ACancelStopsItBetweenFaces.)
TEST(PartShape, ACancelOnceItsFeaturesAreBuiltStopsIt) {
    hz::doc::BuildControl control;
    Document part;
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    auto last =
        std::make_unique<Cancelling>(read(hz::step_text::cClip(Vec3(10, 0, 0))), control, 1);
    const Cancelling* cancelling = last.get();
    part.featureTree().addFeature(std::move(last));
    const hz::doc::BuildResult result = part.buildWithDiagnostics(&control);
    EXPECT_EQ(cancelling->reads(), 1);
    EXPECT_TRUE(result.cancelled);
    EXPECT_EQ(result.solid.get(), nullptr) << "a cancelled build has no part";
    EXPECT_EQ(result.shape.get(), nullptr);

    const auto built = ready(*part.featureTree().feature(0));
    hz::doc::BuildControl after;
    after.total = 1;
    after.done = 1;
    after.cancel = true;
    EXPECT_EQ(hz::doc::makeShape(*built, {}, nullptr, &after), nullptr);
    EXPECT_EQ(after.total.load(), 2) << "the drawing a step of its own, after the feature";
    EXPECT_EQ(after.done.load(), 2);
}

// Ruling 53: a build whose feature fails on the part it has taken builds the part again up to it. A
// cancel during that replay leaves it cancelled, with no part, as a cancel anywhere else does. (A
// feature that fails on the part, as a cut does that leaves nothing, leaves it as it was, and
// nothing is built again.)
TEST(PartShape, ACancelWhileTheFailedFeaturesPartIsReplayedLeavesNoPart) {
    for (const bool taken : {true, false}) {
        SCOPED_TRACE(taken);
        hz::doc::BuildControl control;
        Document part;
        part.setType(DocumentType::Part);
        auto first =
            std::make_unique<Cancelling>(read(hz::step_text::externalStyleCylinder()), control, 2);
        const Cancelling* cancelling = first.get();
        part.featureTree().addFeature(std::move(first));
        if (taken) {
            part.featureTree().addFeature(std::make_unique<Spoils>());
        } else {
            part.featureTree().addFeature(cut(-5, -5, 5, 5, 5.0));  // the whole of it
        }
        const hz::doc::BuildResult result = part.buildWithDiagnostics(&control);
        ASSERT_EQ(result.failedFeatureIndex, 1) << result.failureMessage;
        EXPECT_EQ(cancelling->reads(), taken ? 2 : 1) << "read again in the replay";
        EXPECT_EQ(result.cancelled, taken);
        EXPECT_EQ(result.solid != nullptr, !taken) << "a cancelled build has no part";
        EXPECT_EQ(result.shape != nullptr, !taken);
    }
}

// The part of a build that fails is what it was before the feature that did, that feature having
// taken it or not.
TEST(PartShape, APartIsWhatItWasBeforeTheFeatureThatFailed) {
    Document part;
    importInto(part, read(hz::step_text::externalStyleCylinder()));
    part.featureTree().addFeature(std::make_unique<Spoils>());
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.failedFeatureIndex(), 1);
    EXPECT_EQ(part.lastBuildMessage(), "Feature 'Spoils' failed: it was told to");
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(volumeOf(*part.solid()), 2.0 * kPi, 2.0 * kPi * 1e-9);
    expectMeshed(part, 2.0 * kPi);
}

// A part is built alike whether a tab shows it or only an assembly places it.
TEST(PartShape, APartIsBuiltWithItInATabOrPlaced) {
    const auto loader = [](const std::string& /*path*/, Document& doc) {
        importInto(doc, read(hz::step_text::externalStyleCylinder()));
        return true;
    };
    const auto file = [](const std::string& name) {
        const std::string path = (std::filesystem::temp_directory_path() / name).string();
        std::ofstream(path) << "{}";
        return path;
    };

    // Open in a tab, not yet built, then placed: built as the tab shows it.
    hz::doc::DocumentManager first;
    first.setPartLoader(loader);
    const std::string shownPath = file("hz_part_shape_tab.hzpart");
    const auto shown = first.openPart(shownPath);
    ASSERT_NE(shown, nullptr);
    hz::doc::ComponentInstance placed;
    placed.partPath = shownPath;
    ASSERT_TRUE(first.resolveComponent(placed, hz::doc::ComponentState::Resolved));
    EXPECT_EQ(placed.resolvedPart, shown);
    EXPECT_NE(shown->solid(), nullptr) << shown->partNote();
    EXPECT_FALSE(shown->needsBuild());

    // Placed first, then opened in a tab: the same part, with nothing to build again.
    hz::doc::DocumentManager second;
    second.setPartLoader(loader);
    const std::string placedPath = file("hz_part_shape_component.hzpart");
    hz::doc::ComponentInstance component;
    component.partPath = placedPath;
    ASSERT_TRUE(second.resolveComponent(component, hz::doc::ComponentState::Resolved));
    ASSERT_NE(component.resolvedPart, nullptr);
    ASSERT_NE(component.resolvedPart->solid(), nullptr);
    EXPECT_NE(component.resolvedPart->solid(), nullptr);
    const auto opened = second.openPart(placedPath);
    EXPECT_EQ(opened, component.resolvedPart);
    EXPECT_FALSE(opened->needsBuild());

    std::filesystem::remove(shownPath);
    std::filesystem::remove(placedPath);
}

// The owner's display tolerance: the part is meshed for the display, and so for its part
// file's cache, to 0.1 up to about 793 across, and beyond that to 1.5e-4 of its size (its
// diagonal, topo::exactExtent), stepped down to a quarter octave (Ruling 29: 1.5e-4 of the size
// passes 0.1 at about 667, but the first step above 0.1, 0.1 x 2^(1/4), is reached at about 793). A
// cylinder of radius 200 and height 200, written as STEP and imported, is 600 across; one of radius
// 1000 and height 2000 is 2000 sqrt 3 across, meshed to 0.1 x 2^(9/4) = 0.476 (0.52 by the owner's
// formula). (Re-baselined for Ruling 29: it was meshed to 0.52.)
TEST(PartShape, ALargePartIsMeshedToItsSizeASmallOneToATenth) {
    struct Case {
        double radius;
        double height;
        double across;
        double tolerance;
    };
    const double across = 2000.0 * std::sqrt(3.0);
    for (const Case& c :
         {Case{200.0, 200.0, 600.0, 0.1}, Case{1000.0, 2000.0, across, 0.1 * std::exp2(2.25)}}) {
        SCOPED_TRACE(c.radius);
        const auto cylinder = hz::model::exact::makeCylinder(
            hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), c.radius, c.height);
        ASSERT_NE(cylinder, nullptr);
        Document part;
        importInto(part, read(hz::io::StepFormat::toString({cylinder.get()})));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr) << part.partNote();
        EXPECT_NEAR(hz::topo::exactExtent(*part.solid()), c.across, 1e-9 * c.across);
        ASSERT_NE(part.mesh(), nullptr);
        EXPECT_EQ(part.mesh()->indices,
                  hz::model::SolidTessellator::tessellate(*part.solid(), c.tolerance).indices);
    }
}

// Ruling 20: each build copies an import's body as read once.
TEST(PartShape, AnImportsBodyIsCopiedOnceByABuildThatWorksOnIt) {
    Document part;
    part.setType(DocumentType::Part);
    auto first = std::make_unique<Counting>(read(hz::step_text::externalStyleCylinder()));
    const Counting* cylinder = first.get();
    part.featureTree().addFeature(std::move(first));

    ASSERT_NE(part.featureTree().build(), nullptr);
    EXPECT_EQ(cylinder->copies(), 1);

    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_EQ(cylinder->copies(), 2);
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    EXPECT_FALSE(part.needsBuild());

    // After a cut, one more body of the part.
    part.featureTree().addFeature(cut(0, -2, 2, 2, 1.0));
    auto later = std::make_unique<Counting>(read(hz::step_text::cClip(Vec3(10, 0, 0))));
    const Counting* clip = later.get();
    part.featureTree().addFeature(std::move(later));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->shellCount(), 2u);
    EXPECT_EQ(cylinder->copies(), 3);
    EXPECT_EQ(clip->copies(), 1);
}

// Review Focus 5 (Task 8): the part keeps each body's mesh, so editing one body meshes it
// alone, however large the others (an import may be). An import and a primitive, each a new body:
// the first build meshes both. The primitive's radius changed, the rebuild, given the shape
// before it (as every rebuild of a document is, and a worker's is given its document's), meshes
// the primitive alone and keeps the import's mesh as it was, cut out of the part's. The part's mesh
// is the bodies' meshes one after the other: their vertices, their triangles (their corners and
// faces counted on from the bodies before), their faces' names as they are, distinct, and their
// edges.
TEST(PartShape, EditingOneBodyMeshesOnlyIt) {
    Document part;
    hz::doc::PrimitiveFeature* primitive = nullptr;
    importBesidePrimitive(part, primitive);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const auto first = part.shape();
    ASSERT_NE(first, nullptr);
    ASSERT_EQ(first->bodies.size(), 2u);
    EXPECT_EQ(first->bodiesMeshed, 2u);
    expectMeshed(part, 2.0 * kPi + 2.0 * kPi);

    ASSERT_TRUE(primitive->setParameter("radius", 1.5));
    part.featureTree().markChanged();
    hz::doc::BuildOptions given;
    given.previous = first;
    ASSERT_TRUE(part.applyBuild(part.buildWithDiagnostics(nullptr, given)))
        << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const hz::doc::PartShape& edited = shapeOf(part);
    ASSERT_EQ(edited.bodies.size(), 2u);
    EXPECT_EQ(edited.bodiesMeshed, 1u);
    EXPECT_TRUE(sameMesh(edited.meshOf(0), first->meshOf(0))) << "the import's, as it was";
    EXPECT_EQ(edited.bodies[0].fingerprint, first->bodies[0].fingerprint);
    ASSERT_NE(edited.meshOf(1), nullptr) << edited.bodies[1].notDrawn;
    EXPECT_FALSE(sameMesh(edited.meshOf(1), first->meshOf(1)));
    EXPECT_NE(edited.bodies[1].fingerprint, first->bodies[1].fingerprint);
    expectMeshed(part, 2.0 * kPi + 2.25 * 2.0 * kPi);

    const hz::geo::MeshData& mesh = *part.mesh();
    const auto import = edited.meshOf(0);
    const auto cylinder = edited.meshOf(1);
    const hz::geo::MeshData& ofImport = *import;
    const hz::geo::MeshData& ofCylinder = *cylinder;
    std::vector<float> positions = ofImport.positions;
    positions.insert(positions.end(), ofCylinder.positions.begin(), ofCylinder.positions.end());
    EXPECT_EQ(mesh.positions, positions);
    std::vector<float> normals = ofImport.normals;
    normals.insert(normals.end(), ofCylinder.normals.begin(), ofCylinder.normals.end());
    EXPECT_EQ(mesh.normals, normals);
    std::vector<std::uint32_t> indices = ofImport.indices;
    for (const std::uint32_t i : ofCylinder.indices) {
        indices.push_back(i + static_cast<std::uint32_t>(ofImport.positions.size() / 3));
    }
    EXPECT_EQ(mesh.indices, indices);
    std::vector<std::uint32_t> triangleFaces = ofImport.triangleFaces;
    for (const std::uint32_t f : ofCylinder.triangleFaces) {
        triangleFaces.push_back(f + static_cast<std::uint32_t>(ofImport.faceTags.size()));
    }
    EXPECT_EQ(mesh.triangleFaces, triangleFaces);
    std::vector<std::string> tags = ofImport.faceTags;
    tags.insert(tags.end(), ofCylinder.faceTags.begin(), ofCylinder.faceTags.end());
    EXPECT_EQ(mesh.faceTags, tags);
    EXPECT_EQ(std::set<std::string>(tags.begin(), tags.end()).size(), tags.size())
        << "a pick names one face";
    EXPECT_EQ(mesh.edges.size(), ofImport.edges.size() + ofCylinder.edges.size());
}

// A part of several bodies holds its triangles once, in its mesh, and each body says where its own
// are in it (stage 5: they were held twice): cut out, they are those of the body meshed alone. A
// part of one body has the one mesh.
TEST(PartShape, APartsTrianglesAreHeldOnce) {
    Document part;
    hz::doc::PrimitiveFeature* primitive = nullptr;
    importBesidePrimitive(part, primitive);
    auto third = hz::doc::PrimitiveFeature::makeBox(1.0, 2.0, 3.0);
    third->setOperation(BodyOperation::NewBody);
    ASSERT_TRUE(third->setVector("basePoint", Vec3(20, 0, 0)));
    part.featureTree().addFeature(std::move(third));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const hz::doc::PartShape& made = shapeOf(part);
    ASSERT_EQ(made.bodies.size(), 3u);
    const auto bodies = hz::model::Pattern::separate(*part.solid());
    ASSERT_EQ(bodies.size(), 3u);
    const double tolerance = hz::model::SolidTessellator::displayTolerance(*part.solid());
    for (std::size_t k = 0; k < 3; ++k) {
        SCOPED_TRACE(k);
        EXPECT_EQ(made.bodies[k].mesh, nullptr);
        const auto alone = std::make_shared<const hz::geo::MeshData>(
            hz::model::SolidTessellator::tessellate(*bodies[k], tolerance));
        EXPECT_TRUE(sameMesh(made.meshOf(k), alone));
    }

    Document one;
    importInto(one, read(hz::step_text::externalStyleCylinder()));
    ASSERT_TRUE(one.rebuildModel()) << one.lastBuildMessage();
    EXPECT_EQ(shapeOf(one).bodies[0].mesh, one.mesh());
    EXPECT_EQ(shapeOf(one).meshOf(0), one.mesh());
}

// Bodies built in another order are meshed no more, and the part's mesh follows their new order;
// one alike in all but its names (another feature's, just like it) is meshed again, under them.
TEST(PartShape, AReorderMeshesNothingAndARenameTheOneBody) {
    Document part;
    hz::doc::PrimitiveFeature* primitive = nullptr;
    importBesidePrimitive(part, primitive);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const auto first = part.shape();
    ASSERT_NE(first, nullptr);
    part.featureTree().moveFeature(1, 0);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const auto moved = part.shape();
    ASSERT_NE(moved, nullptr);
    ASSERT_EQ(moved->bodies.size(), 2u);
    EXPECT_EQ(moved->bodiesMeshed, 0u);
    EXPECT_TRUE(sameMesh(moved->meshOf(0), first->meshOf(1)));
    EXPECT_TRUE(sameMesh(moved->meshOf(1), first->meshOf(0)));
    expectMeshed(part, 2.0 * kPi + 2.0 * kPi);

    auto alike = hz::doc::PrimitiveFeature::makeCylinder(1.0, 2.0);
    alike->setOperation(BodyOperation::NewBody);
    ASSERT_TRUE(alike->setVector("basePoint", Vec3(5, 0, 0)));
    const std::string was = part.featureTree().feature(0)->featureID();
    part.featureTree().removeFeature(0);
    part.featureTree().insertFeature(0, std::move(alike));
    const std::string now = part.featureTree().feature(0)->featureID();
    ASSERT_NE(now, was);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const hz::doc::PartShape& renamed = shapeOf(part);
    EXPECT_EQ(renamed.bodiesMeshed, 1u);
    const auto itsMesh = renamed.meshOf(0);
    ASSERT_NE(itsMesh, nullptr);
    ASSERT_FALSE(itsMesh->faceTags.empty());
    for (const std::string& tag : itsMesh->faceTags) {
        EXPECT_EQ(tag.rfind(now + "/", 0), 0u) << tag;
    }
    EXPECT_TRUE(sameMesh(renamed.meshOf(1), first->meshOf(0)));
}

// Task 8: a rebuild with nothing changed meshes no body: its shape is the last one's solid, mesh
// and bodies, the same objects.
TEST(PartShape, AnUnchangedRebuildMeshesNothing) {
    Document part;
    hz::doc::PrimitiveFeature* primitive = nullptr;
    importBesidePrimitive(part, primitive);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const auto first = part.shape();
    ASSERT_NE(first, nullptr);
    EXPECT_EQ(first->bodiesMeshed, 2u);

    part.featureTree().markChanged();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const hz::doc::PartShape& again = shapeOf(part);
    EXPECT_EQ(again.bodiesMeshed, 0u);
    EXPECT_EQ(again.solid, first->solid);
    EXPECT_EQ(again.mesh, first->mesh);
    ASSERT_EQ(again.bodies.size(), 2u);
    EXPECT_TRUE(sameMesh(again.meshOf(0), first->meshOf(0)));
    EXPECT_TRUE(sameMesh(again.meshOf(1), first->meshOf(1)));
    EXPECT_EQ(again.madeFrom, first->madeFrom);
}

// Ruling 29: a large part's display tolerance steps by quarter octaves, so a body nudged a few
// millimetres, the part's size changing by well under a step, leaves every other body's mesh as it
// was. An imported cylinder of radius 400 and height 800, a primitive cylinder beside it, the part
// about 1441 across: drawn to 0.2 (the owner's formula, 0.216, changes with every millimetre). The
// primitive moved 5 mm out, the part 0.2% larger: the import keeps its mesh.
TEST(PartShape, ASmallSizeChangeOfALargePartKeepsTheOtherBodiesMeshes) {
    const auto large = hz::model::exact::makeCylinder(
        hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 400.0, 800.0);
    ASSERT_NE(large, nullptr);
    Document part;
    importInto(part, read(hz::io::StepFormat::toString({large.get()})));
    auto cylinder = hz::doc::PrimitiveFeature::makeCylinder(1.0, 2.0);
    cylinder->setOperation(BodyOperation::NewBody);
    ASSERT_TRUE(cylinder->setVector("basePoint", Vec3(500, 0, 0)));
    hz::doc::PrimitiveFeature* primitive = cylinder.get();
    part.featureTree().addFeature(std::move(cylinder));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const double before = hz::topo::exactExtent(*part.solid());
    EXPECT_GT(before, 667.0);
    EXPECT_DOUBLE_EQ(hz::model::SolidTessellator::displayTolerance(*part.solid()), 0.2);
    const auto first = part.shape();
    ASSERT_NE(first, nullptr);
    ASSERT_EQ(first->bodies.size(), 2u);
    EXPECT_EQ(first->bodiesMeshed, 2u);

    ASSERT_TRUE(primitive->setVector("basePoint", Vec3(505, 0, 0)));
    part.featureTree().markChanged();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const double after = hz::topo::exactExtent(*part.solid());
    EXPECT_GT(after, before);
    EXPECT_LT(after, 1.01 * before) << "under 1% larger";
    EXPECT_NE(1.5e-4 * after, 1.5e-4 * before) << "the owner's formula alone would mesh it again";
    EXPECT_DOUBLE_EQ(hz::model::SolidTessellator::displayTolerance(*part.solid()), 0.2);
    const hz::doc::PartShape& nudged = shapeOf(part);
    ASSERT_EQ(nudged.bodies.size(), 2u);
    EXPECT_EQ(nudged.bodiesMeshed, 1u) << "the primitive alone";
    EXPECT_TRUE(sameMesh(nudged.meshOf(0), first->meshOf(0))) << "the import's, as it was";
    expectMeshed(part, kPi * 400.0 * 400.0 * 800.0 + 2.0 * kPi);
}

// The controller's ruling (Task 8): each body is meshed at the part's display tolerance, not its
// own, so a body that grows the part past a step of it (here from under about 793 across, where
// it is 0.1, to the step 0.1 sqrt 2, Ruling 29) changes every body's tolerance, and every
// body is meshed again, as it must be: the import too, though it is as it was. Its mesh is the one
// the part's new tolerance gives it.
TEST(PartShape, AToleranceChangeRemeshesEveryBody) {
    Document part;
    hz::doc::PrimitiveFeature* primitive = nullptr;
    importBesidePrimitive(part, primitive);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(hz::model::SolidTessellator::displayTolerance(*part.solid()), 0.1);
    const auto first = part.shape();
    ASSERT_NE(first, nullptr);
    ASSERT_EQ(first->bodies.size(), 2u);

    ASSERT_TRUE(primitive->setVector("basePoint", Vec3(1000, 0, 0)));
    part.featureTree().markChanged();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const double tolerance = hz::model::SolidTessellator::displayTolerance(*part.solid());
    EXPECT_DOUBLE_EQ(tolerance, 0.1 * std::sqrt(2.0));
    const hz::doc::PartShape& grown = shapeOf(part);
    ASSERT_EQ(grown.bodies.size(), 2u);
    EXPECT_EQ(grown.bodiesMeshed, 2u) << "the import meshed again at the part's new tolerance";
    EXPECT_NE(grown.bodies[0].fingerprint, first->bodies[0].fingerprint);
    const auto* cylinder = dynamic_cast<const ImportedBodyFeature*>(part.featureTree().feature(0));
    ASSERT_NE(cylinder, nullptr);
    const auto body = cylinder->body({});
    ASSERT_NE(body, nullptr);
    const auto remeshed = grown.meshOf(0);
    ASSERT_NE(remeshed, nullptr) << grown.bodies[0].notDrawn;
    EXPECT_EQ(remeshed->indices, hz::model::SolidTessellator::tessellate(*body, tolerance).indices);
    EXPECT_EQ(remeshed->positions,
              hz::model::SolidTessellator::tessellate(*body, tolerance).positions);
    expectMeshed(part, 4.0 * kPi);
}

namespace {

using hz::drawn::chordsOf;
using hz::drawn::isClosed;

/// The largest distance from the axis's side of the cylinder of radius @p radius about z of a
/// corner of the triangles of @p mesh's face @p tag, or of the middle of a side of one.
double farthestFromCylinder(const hz::geo::MeshData& mesh, const std::string& tag, double radius) {
    double farthest = 0.0;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        if (mesh.faceTags[mesh.triangleFaces[t / 3]] != tag) continue;
        for (std::size_t k = 0; k < 3; ++k) {
            const auto corner = [&mesh](std::uint32_t i) {
                return Vec2(mesh.positions[3 * i], mesh.positions[3 * i + 1]);
            };
            const Vec2 a = corner(mesh.indices[t + k]);
            const Vec2 b = corner(mesh.indices[t + (k + 1) % 3]);
            farthest = std::max(farthest, radius - ((a + b) * 0.5).length());
            farthest = std::max(farthest, std::abs(radius - a.length()));
        }
    }
    return farthest;
}

/// A part of a pin of radius 10 and height 20 about z.
hz::doc::PrimitiveFeature* pinIn(Document& part) {
    part.setType(DocumentType::Part);
    auto pin = hz::doc::PrimitiveFeature::makeCylinder(10.0, 20.0);
    pin->restoreFeatureID("pin");
    hz::doc::PrimitiveFeature* made = pin.get();
    part.featureTree().addFeature(std::move(pin));
    return made;
}

}  // namespace

// A part is its exact bodies, and a build makes nothing else of it: a plate extruded with a hundred
// holes in it, and a corner cut off that takes four of them, is as many faces as it has, each on
// its surface. (It was 3,206 flat ones too, and most of a build was their making: 0.3 s of it,
// where the whole takes 0.02 s.)
TEST(PartShape, ABuildMakesTheExactFacesAndNoMore) {
    auto sketch = std::make_shared<hz::doc::Sketch>();
    const std::array<Vec2, 4> corners{Vec2(0, 0), Vec2(210, 0), Vec2(210, 210), Vec2(0, 210)};
    for (std::size_t i = 0; i < 4; ++i) {
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
    }
    for (int i = 0; i < 100; ++i) {
        sketch->addEntity(std::make_shared<hz::draft::DraftCircle>(
            Vec2(15.0 + 20.0 * (i % 10), 15.0 + 20.0 * (i / 10)), 5.0));
    }
    Document part;
    part.setType(DocumentType::Part);
    part.addSketch(sketch);
    part.featureTree().addFeature(
        std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 10.0));
    auto corner = hz::doc::PrimitiveFeature::makeBox(50, 50, 20);
    ASSERT_TRUE(corner->setVector("basePoint", Vec3(-8, -8, -5)));
    corner->setOperation(BodyOperation::Cut);
    part.featureTree().addFeature(std::move(corner));

    const auto start = std::chrono::steady_clock::now();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_EQ(part.solid()->faceCount(), 6u + 2u + 96u);
    for (const auto& face : part.solid()->faces()) {
        EXPECT_TRUE(face.exactSurface != nullptr) << face.topoId.tag();
    }
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume,
                10.0 * (210.0 * 210.0 - 42.0 * 42.0 - 96.0 * 25.0 * kPi), 1e-6);
#if HZ_TIME_LIMITS
#ifdef NDEBUG
    EXPECT_LT(took.count(), 0.5);
#else
    EXPECT_LT(took.count(), 5.0 * HZ_UNOPTIMIZED_SLOWDOWN);
#endif
#endif
}

// Stage 7: a feature's count of chords, or how far one may stand off, says how finely its faces are
// drawn, and nothing else: the part is the same, and so is what it measures. One that is coarser
// than a part is drawn with is as none: no feature is drawn coarser than the others.
TEST(PartShape, AFeaturesCountIsHowFinelyItIsDrawn) {
    const std::string rim = "pin/edge:side|top";
    for (const int count : {3, 4, 8, 12, 25, 26, 32, 33, 64, 200, 1000}) {
        SCOPED_TRACE(count);
        Document part;
        hz::doc::PrimitiveFeature* pin = pinIn(part);
        ASSERT_TRUE(pin->setParameter("segments", count));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_EQ(part.solid()->faceCount(), 3u);
        EXPECT_NEAR(volumeOf(*part.solid()), 2000.0 * kPi, 1e-6);
        EXPECT_TRUE(part.partNote().empty()) << part.partNote();
        const hz::geo::MeshData& mesh = *part.mesh();
        EXPECT_TRUE(isClosed(mesh));
        const std::size_t chords = chordsOf(mesh, rim);
        if (count <= 32) {
            EXPECT_TRUE(part.isDrawnAlike());
            EXPECT_GE(chords, 26u);
            EXPECT_LE(chords, 32u);
            continue;
        }
        EXPECT_FALSE(part.isDrawnAlike());
        EXPECT_GE(chords, static_cast<std::size_t>(count));
        EXPECT_LE(chords, static_cast<std::size_t>(2 * count));
        // No chord of the side farther off than so many are.
        EXPECT_LE(farthestFromCylinder(mesh, "pin/side", 10.0),
                  10.0 * (1.0 - std::cos(kPi / count)) + 1e-5);
    }
    std::size_t usual = 0;
    for (const double tolerance : {0.0, 1000.0, 1.0, 0.05, 0.001}) {
        SCOPED_TRACE(tolerance);
        Document part;
        hz::doc::PrimitiveFeature* pin = pinIn(part);
        ASSERT_TRUE(pin->setParameter("chordTolerance", tolerance));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_NEAR(volumeOf(*part.solid()), 2000.0 * kPi, 1e-6);
        EXPECT_TRUE(isClosed(*part.mesh()));
        const std::size_t chords = chordsOf(*part.mesh(), rim);
        if (tolerance == 0.0) usual = chords;
        EXPECT_GE(chords, usual);
        if (tolerance > 0.0) {
            EXPECT_LE(farthestFromCylinder(*part.mesh(), "pin/side", 10.0), tolerance + 1e-5);
        }
    }
}

// Each face is drawn by its own feature's count, the others' as they were; an edge two of them
// share is drawn once, by the finer, and a flat face takes a round one's as that has it. A
// feature's change draws only the bodies with a face of it again.
TEST(PartShape, EachFaceIsDrawnByItsOwnFeature) {
    Document part;
    hz::doc::PrimitiveFeature* pin = pinIn(part);
    auto collar = hz::doc::PrimitiveFeature::makeCylinder(15.0, 5.0);
    collar->restoreFeatureID("collar");
    collar->setOperation(BodyOperation::Join);
    part.featureTree().addFeature(std::move(collar));
    auto away = hz::doc::PrimitiveFeature::makeCylinder(3.0, 5.0);
    away->restoreFeatureID("away");
    away->setOperation(BodyOperation::NewBody);
    ASSERT_TRUE(away->setVector("basePoint", Vec3(50, 0, 0)));
    part.featureTree().addFeature(std::move(away));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_EQ(part.solid()->shellCount(), 2u);
    const auto chords = [&part](const std::string& tag) { return chordsOf(*part.mesh(), tag); };
    const std::size_t usual = chords("collar/edge:side|top");
    const std::size_t ofAway = chords("away/edge:side|top");
    ASSERT_GE(usual, 26u);
    ASSERT_GE(ofAway, 26u);

    for (const int count : {50, 100}) {
        SCOPED_TRACE(count);
        ASSERT_TRUE(pin->setParameter("segments", count));
        part.featureTree().markChanged();
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_EQ(shapeOf(part).bodiesMeshed, 1u) << "the one it is in";
        EXPECT_TRUE(isClosed(*part.mesh()));
        EXPECT_EQ(chords("collar/edge:side|top"), usual);
        EXPECT_EQ(chords("away/edge:side|top"), ofAway);
        const std::size_t top = chords("pin/edge:side|top");
        const std::size_t foot = chords("edge:collar/top|pin/side");
        EXPECT_GE(top, static_cast<std::size_t>(count));
        EXPECT_LE(top, static_cast<std::size_t>(2 * count));
        EXPECT_EQ(foot, top) << "on the collar's flat top";
    }
}

// A count so fine that a face cannot be drawn by it is not asked of it: it is drawn as near to it
// as it can be, and says nothing.
TEST(PartShape, NoCountLeavesAFaceUndrawn) {
    struct Case {
        const char* what;
        std::unique_ptr<hz::doc::Feature> feature;
        std::vector<int> counts;
    };
    std::vector<Case> cases;
    cases.push_back({"a ball", hz::doc::PrimitiveFeature::makeSphere(10.0), {3, 5, 32, 300}});
    cases.push_back(
        {"a cone", hz::doc::PrimitiveFeature::makeCone(10.0, 0.0, 20.0), {3, 5, 32, 300}});
    cases.push_back({"a ring", hz::doc::PrimitiveFeature::makeTorus(20.0, 5.0), {3, 5, 32, 200}});
    cases.push_back(
        {"a thin ring", hz::doc::PrimitiveFeature::makeTorus(1000.0, 0.5), {3, 5, 32, 200}});
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        Document part;
        part.setType(DocumentType::Part);
        hz::doc::Feature* feature = c.feature.get();
        part.featureTree().addFeature(std::move(c.feature));
        std::size_t triangles = 0;
        for (const int count : c.counts) {
            SCOPED_TRACE(count);
            ASSERT_TRUE(feature->setParameter("segments", count));
            part.featureTree().markChanged();
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            EXPECT_EQ(part.partNoteKind(), PartNoteKind::None) << part.partNote();
            EXPECT_TRUE(isClosed(*part.mesh()));
            EXPECT_GE(part.mesh()->indices.size() / 3, triangles) << "no coarser for more";
            triangles = part.mesh()->indices.size() / 3;
        }
    }
}
