#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/AssemblyMates.h"
#include "horizon/document/BillOfMaterials.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Quaternion.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/ReferenceGeometry.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

using namespace hz::doc;
using hz::math::Mat4;
using hz::math::Vec3;

// ---------------------------------------------------------------------------
// AddComponentAssignsUniqueIds
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, AddComponentAssignsUniqueIds) {
    AssemblyDocument asmDoc;

    ComponentInstance a;
    a.name = "bolt-1";
    a.partPath = "bolt.hzpart";
    uint64_t idA = asmDoc.addComponent(a);

    ComponentInstance b;
    b.name = "bolt-2";
    b.partPath = "bolt.hzpart";
    uint64_t idB = asmDoc.addComponent(b);

    EXPECT_NE(idA, 0u);
    EXPECT_NE(idB, 0u);
    EXPECT_NE(idA, idB);
    EXPECT_EQ(asmDoc.components().size(), 2u);
}

// ---------------------------------------------------------------------------
// ExplicitIdIsKeptAndCounterAdvances
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, ExplicitIdIsKeptAndCounterAdvances) {
    AssemblyDocument asmDoc;

    ComponentInstance a;
    a.id = 42;
    EXPECT_EQ(asmDoc.addComponent(a), 42u);

    // The next auto-assigned id must not collide with the explicit one.
    ComponentInstance b;
    uint64_t idB = asmDoc.addComponent(b);
    EXPECT_GT(idB, 42u);
}

// ---------------------------------------------------------------------------
// FindAndRemoveComponent
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, FindAndRemoveComponent) {
    AssemblyDocument asmDoc;

    ComponentInstance a;
    a.name = "bracket";
    uint64_t id = asmDoc.addComponent(a);

    ComponentInstance* found = asmDoc.component(id);
    ASSERT_NE(found, nullptr);
    EXPECT_EQ(found->name, "bracket");

    EXPECT_TRUE(asmDoc.removeComponent(id));
    EXPECT_EQ(asmDoc.component(id), nullptr);
    EXPECT_FALSE(asmDoc.removeComponent(id));
}

// ---------------------------------------------------------------------------
// TransformIsStored
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, TransformIsStored) {
    AssemblyDocument asmDoc;

    ComponentInstance a;
    a.transform = Mat4::translation(Vec3(10, 20, 30));
    uint64_t id = asmDoc.addComponent(a);

    const ComponentInstance* found = asmDoc.component(id);
    ASSERT_NE(found, nullptr);
    EXPECT_DOUBLE_EQ(found->transform.at(0, 3), 10.0);
    EXPECT_DOUBLE_EQ(found->transform.at(1, 3), 20.0);
    EXPECT_DOUBLE_EQ(found->transform.at(2, 3), 30.0);
}

// ---------------------------------------------------------------------------
// DefaultStateIsLightweight
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, DefaultStateIsLightweight) {
    ComponentInstance a;
    EXPECT_EQ(a.state, ComponentState::Lightweight);
    EXPECT_EQ(a.cachedMesh, nullptr);
    EXPECT_EQ(a.resolvedPart, nullptr);
    EXPECT_FALSE(a.suppressed);
}

// ---------------------------------------------------------------------------
// DirtyTracking
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, DirtyTracking) {
    AssemblyDocument asmDoc;
    EXPECT_FALSE(asmDoc.isDirty());

    ComponentInstance a;
    uint64_t id = asmDoc.addComponent(a);
    EXPECT_TRUE(asmDoc.isDirty());

    asmDoc.setDirty(false);
    asmDoc.removeComponent(id);
    EXPECT_TRUE(asmDoc.isDirty());
}

// ---------------------------------------------------------------------------
// ClearResetsEverything
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, ClearResetsEverything) {
    AssemblyDocument asmDoc;
    asmDoc.setFilePath("/tmp/a.hzasm");

    ComponentInstance a;
    asmDoc.addComponent(a);
    asmDoc.clear();

    EXPECT_TRUE(asmDoc.components().empty());
    EXPECT_FALSE(asmDoc.isDirty());
    EXPECT_TRUE(asmDoc.filePath().empty());

    // Ids restart from 1 after clear.
    ComponentInstance b;
    EXPECT_EQ(asmDoc.addComponent(b), 1u);
}

// ---------------------------------------------------------------------------
// MateManagement
// ---------------------------------------------------------------------------

TEST(AssemblyDocumentTest, MateManagement) {
    AssemblyDocument asmDoc;

    ComponentInstance base;
    uint64_t baseId = asmDoc.addComponent(base);
    ComponentInstance lid;
    uint64_t lidId = asmDoc.addComponent(lid);

    Mate m;
    m.type = MateType::Coincident;
    m.a = {baseId, hz::topo::TopologyID::make("extrude_1", "cap_top")};
    m.b = {lidId, hz::topo::TopologyID::make("extrude_2", "cap_bottom")};
    uint64_t mateId = asmDoc.addMate(m);
    EXPECT_NE(mateId, 0u);

    Mate* found = asmDoc.mate(mateId);
    ASSERT_NE(found, nullptr);
    EXPECT_EQ(found->type, MateType::Coincident);
    EXPECT_EQ(found->a.componentId, baseId);
    EXPECT_EQ(found->b.faceId.tag(), "extrude_2/cap_bottom");

    // Explicit ids advance the counter.
    Mate m2;
    m2.id = 50;
    EXPECT_EQ(asmDoc.addMate(m2), 50u);
    Mate m3;
    EXPECT_GT(asmDoc.addMate(m3), 50u);

    EXPECT_TRUE(asmDoc.removeMate(mateId));
    EXPECT_EQ(asmDoc.mate(mateId), nullptr);
    EXPECT_FALSE(asmDoc.removeMate(mateId));

    asmDoc.clear();
    EXPECT_TRUE(asmDoc.mates().empty());
}

// A component removed takes its mates with it (Phase 143): one left behind
// referred to nothing, and every later solve failed. The others stay.
TEST(AssemblyDocumentTest, RemovingAComponentRemovesItsMates) {
    AssemblyDocument asmDoc;
    const uint64_t base = asmDoc.addComponent(ComponentInstance{});
    const uint64_t lid = asmDoc.addComponent(ComponentInstance{});
    const uint64_t pin = asmDoc.addComponent(ComponentInstance{});
    Mate onBase;
    onBase.a = {base, hz::topo::TopologyID::make("p", "top")};
    onBase.b = {lid, hz::topo::TopologyID::make("p", "bottom")};
    Mate onPin;
    onPin.a = {lid, hz::topo::TopologyID::make("p", "top")};
    onPin.b = {pin, hz::topo::TopologyID::make("p", "bottom")};
    asmDoc.addMate(onBase);
    const uint64_t kept = asmDoc.addMate(onPin);

    const auto before = asmDoc.snapshot();
    EXPECT_TRUE(asmDoc.removeComponent(base));
    ASSERT_EQ(asmDoc.mates().size(), 1u);
    EXPECT_EQ(asmDoc.mates().front().id, kept);

    asmDoc.restore(before);
    EXPECT_EQ(asmDoc.components().size(), 3u);
    EXPECT_EQ(asmDoc.mates().size(), 2u) << "put back, mates and all";
}

// An undo puts back where components were, not the geometry they had then:
// a part changed since shows changed (Phase 144).
TEST(AssemblyDocumentTest, RestoringKeepsTheGeometryLoadedNow) {
    AssemblyDocument asmDoc;
    ComponentInstance c;
    c.partPath = "bolt.hzpart";
    c.cachedMesh = std::make_shared<hz::geo::MeshData>();
    const uint64_t id = asmDoc.addComponent(c);
    const auto before = asmDoc.snapshot();

    auto* now = asmDoc.component(id);
    ASSERT_NE(now, nullptr);
    now->transform = Mat4::translation(Vec3(5, 0, 0));
    const auto newer = std::make_shared<hz::geo::MeshData>();
    now->cachedMesh = newer;
    now->state = ComponentState::Resolved;

    asmDoc.restore(before);
    const auto* back = asmDoc.component(id);
    ASSERT_NE(back, nullptr);
    EXPECT_EQ(back->transform.transformPoint(Vec3(0, 0, 0)).x, 0.0) << "the placement goes back";
    EXPECT_EQ(back->cachedMesh, newer) << "the geometry stays as it is now";
    EXPECT_EQ(back->state, ComponentState::Resolved);

    // A component the undo brings back has the geometry it had.
    const auto kept = before.components.front().cachedMesh;
    asmDoc.removeComponent(id);
    asmDoc.restore(before);
    EXPECT_EQ(asmDoc.component(id)->cachedMesh, kept);
}

// ---------------------------------------------------------------------------
// Interference (Phase 96).  The checker existed in the modeling layer (Phase
// 48) and nothing in the document or the UI called it.
// ---------------------------------------------------------------------------

namespace {

std::shared_ptr<Document> boxPart(double w, double h, double d) {
    auto part = std::make_shared<Document>();
    part->setType(DocumentType::Part);
    part->featureTree().addFeature(PrimitiveFeature::makeBox(w, h, d));
    part->rebuildModel();
    return part;
}

uint64_t place(AssemblyDocument& asmDoc, const std::shared_ptr<Document>& part,
               const hz::math::Vec3& at) {
    ComponentInstance c;
    c.resolvedPart = part;
    c.state = ComponentState::Resolved;
    c.transform = hz::math::Mat4::translation(at);
    return asmDoc.addComponent(c);
}

}  // namespace

TEST(AssemblyDocumentTest, FindInterferenceMeasuresPlacedComponents) {
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    const uint64_t a = place(asmDoc, block, hz::math::Vec3(0, 0, 0));
    const uint64_t b = place(asmDoc, block, hz::math::Vec3(8, 0, 0));   // 2 into a
    const uint64_t c = place(asmDoc, block, hz::math::Vec3(18, 0, 0));  // touches b
    (void)c;

    const auto report = asmDoc.findInterference();
    EXPECT_TRUE(report.unchecked.empty());
    ASSERT_EQ(report.pairs.size(), 1u) << "face contact is not interference";
    const auto& pair = report.pairs.front();
    EXPECT_TRUE((pair.componentA == a && pair.componentB == b) ||
                (pair.componentA == b && pair.componentB == a));
    EXPECT_TRUE(pair.volumeResolved);
    EXPECT_NEAR(pair.volume, 200.0, 1e-9);
}

TEST(AssemblyDocumentTest, FindInterferenceSkipsSuppressedAndListsUnresolved) {
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    place(asmDoc, block, hz::math::Vec3(0, 0, 0));
    const uint64_t hidden = place(asmDoc, block, hz::math::Vec3(5, 0, 0));
    asmDoc.component(hidden)->suppressed = true;

    ComponentInstance lightweight;  // no resolved part
    const uint64_t light = asmDoc.addComponent(lightweight);

    const auto report = asmDoc.findInterference();
    EXPECT_TRUE(report.pairs.empty()) << "a suppressed component takes no part";
    ASSERT_EQ(report.unchecked.size(), 1u);
    EXPECT_EQ(report.unchecked.front(), light);
}

TEST(AssemblyDocumentTest, InterferenceIsMeasuredFromCopiesTheAssemblyCanChangeUnder) {
    // Phase 114: the measuring runs on a worker, so it reads copies of the
    // placed solids taken beforehand, not the assembly itself.
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    place(asmDoc, block, hz::math::Vec3(0, 0, 0));
    const uint64_t moved = place(asmDoc, block, hz::math::Vec3(8, 0, 0));
    const auto input = asmDoc.interferenceInput();
    EXPECT_EQ(input.faceCount(), 2u * 6u * 40u) << "exact faces, each counted as forty facets";

    // Moved clear after the input was taken: the measurement is of the input.
    asmDoc.component(moved)->transform = hz::math::Mat4::translation(hz::math::Vec3(50, 0, 0));
    const auto report = AssemblyDocument::measureInterference(input);
    ASSERT_EQ(report.pairs.size(), 1u);
    EXPECT_NEAR(report.pairs.front().volume, 200.0, 1e-9);
    EXPECT_TRUE(asmDoc.findInterference().pairs.empty()) << "and the assembly as it is now";
}

// Task 10: a pair the checker found but could not work out says why, as the
// checker said it (InterferencePair::problem): here an exact cylinder whose
// side the read point cannot mesh (a half-edge of it with no pcurve), placed
// across a box. Reported, with no volume, never passed as clear.
TEST(AssemblyDocument, AnInterferenceSaysWhyItWasNotMeasured) {
    auto cylinder =
        hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0, 4.0);
    std::string side;
    for (auto& face : cylinder->faces()) {
        if (face.topoId.tag().find("side") == std::string::npos) continue;
        face.outerLoop->halfEdge->pcurve = nullptr;
        side = face.topoId.tag();
    }
    ASSERT_FALSE(side.empty());
    // The broad phase boxes a solid by its vertices: the cylinder's two lie on its seam, x = 2,
    // y = 0, at z = 0 and 4. The box straddles that line.
    AssemblyDocument::InterferenceInput input;
    input.placed.push_back(std::move(cylinder));
    input.placed.push_back(hz::model::PrimitiveFactory::makeBox(2, 2, 2));
    for (auto& vertex : input.placed.back()->vertices()) {
        vertex.point = vertex.point + Vec3(1, -1, 1);
    }
    input.ids = {7, 9};

    const InterferenceReport report = AssemblyDocument::measureInterference(input);
    ASSERT_EQ(report.pairs.size(), 1u);
    const ComponentInterference& pair = report.pairs.front();
    EXPECT_EQ(std::min(pair.componentA, pair.componentB), 7u);
    EXPECT_EQ(std::max(pair.componentA, pair.componentB), 9u);
    EXPECT_FALSE(pair.volumeResolved);
    EXPECT_EQ(pair.problem.rfind("face " + side + ": ", 0), 0u) << pair.problem;
}

namespace {

/// A 20 x 20 x 10 block, its corner at the origin, bored through at (10, 10) to a radius of 4.
std::shared_ptr<Document> boredPart() {
    auto part = std::make_shared<Document>();
    part->setType(DocumentType::Part);
    part->featureTree().addFeature(PrimitiveFeature::makeBox(20, 20, 10));
    auto bore = PrimitiveFeature::makeCylinder(4.0, 12.0);
    bore->setOperation(BodyOperation::Cut);
    EXPECT_TRUE(bore->setVector("basePoint", Vec3(10, 10, -1)));
    part->featureTree().addFeature(std::move(bore));
    EXPECT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
    EXPECT_NE(part->exactSolid(), nullptr) << part->exactNote();
    return part;
}

/// A pin of @p radius, 10 long, up from the origin.
std::shared_ptr<Document> pinPart(double radius) {
    auto part = std::make_shared<Document>();
    part->setType(DocumentType::Part);
    part->featureTree().addFeature(PrimitiveFeature::makeCylinder(radius, 10.0));
    EXPECT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
    return part;
}

/// @p inner, its geometry read, placed at @p at in @p assembly: a subassembly.
uint64_t placeAssembly(AssemblyDocument& assembly, const std::shared_ptr<AssemblyDocument>& inner,
                       const Mat4& at) {
    ComponentInstance c;
    c.partPath = "inner.hzasm";
    c.resolvedAssembly = inner;
    c.assemblySolid =
        inner->drawingSolid([](const ComponentInstance& child) { return child.ownSolid(); });
    c.state = ComponentState::Resolved;
    c.transform = at;
    return assembly.addComponent(c);
}

}  // namespace

// Stage 5 Task 16: components are checked on their parts' exact faces. A pin as large as its bore
// is in it without interfering, however it is turned there, where its facets and the bore's
// crossed; one a hundredth of a millimetre larger shares just the ring it is larger by.
TEST(AssemblyDocumentTest, APinInItsBoreDoesNotInterfere) {
    const auto block = boredPart();
    const Mat4 turned = Mat4::translation(Vec3(10, 10, 0)) *
                        Mat4::rotation(hz::math::Quaternion::fromAxisAngle(Vec3(0, 0, 1), 0.37));
    AssemblyDocument fits;
    place(fits, block, Vec3(0, 0, 0));
    fits.component(place(fits, pinPart(4.0), Vec3(0, 0, 0)))->transform = turned;
    EXPECT_TRUE(fits.findInterference().pairs.empty());

    AssemblyDocument tight;
    place(tight, block, Vec3(0, 0, 0));
    tight.component(place(tight, pinPart(4.01), Vec3(0, 0, 0)))->transform = turned;
    const auto report = tight.findInterference();
    ASSERT_EQ(report.pairs.size(), 1u);
    EXPECT_TRUE(report.pairs[0].volumeResolved) << report.pairs[0].problem;
    const double ring = std::numbers::pi * (4.01 * 4.01 - 16.0) * 10.0;
    EXPECT_NEAR(report.pairs[0].volume, ring, 1e-8 * ring);
}

// Each part a subassembly places is checked, on its exact faces, against what is outside the
// subassembly, wherever in it it is: not against the others in it. What they share with one other
// component is one pair, its volume theirs together.
TEST(AssemblyDocumentTest, ASubassemblysPartsAreCheckedEachButNotAgainstOneAnother) {
    const auto block = boxPart(10, 10, 10);
    auto innermost = std::make_shared<AssemblyDocument>();
    place(*innermost, block, Vec3(0, 0, 0));
    place(*innermost, block, Vec3(10, 0, 0));
    place(*innermost, block, Vec3(4, 0, 9));  // 1 into both
    auto inner = std::make_shared<AssemblyDocument>();
    placeAssembly(*inner, innermost, Mat4::translation(Vec3(0, 5, 0)));
    AssemblyDocument outer;
    const uint64_t sub = placeAssembly(outer, inner, Mat4::translation(Vec3(100, 0, 0)));
    EXPECT_TRUE(outer.findInterference().pairs.empty()) << "it is placed as it is";

    const uint64_t rod = place(outer, pinPart(2.0), Vec3(0, 0, 0));
    // Along +x at y = 10, z = 5, from x = 105 on: 5 long in each of the two below.
    outer.component(rod)->transform =
        Mat4::translation(Vec3(105, 10, 5)) *
        Mat4::rotation(hz::math::Quaternion::fromAxisAngle(Vec3(0, 1, 0), std::numbers::pi / 2));
    const auto input = outer.interferenceInput();
    EXPECT_EQ(input.placed.size(), 4u);
    const auto report = outer.findInterference();
    ASSERT_EQ(report.pairs.size(), 1u);
    EXPECT_EQ(std::min(report.pairs[0].componentA, report.pairs[0].componentB), std::min(sub, rod));
    EXPECT_EQ(std::max(report.pairs[0].componentA, report.pairs[0].componentB), std::max(sub, rod));
    EXPECT_TRUE(report.pairs[0].volumeResolved) << report.pairs[0].problem;
    EXPECT_NEAR(report.pairs[0].volume, 40.0 * std::numbers::pi, 1e-7);
}

// What an assembly's triangles are exported from: each part as it is, exact where it is, named and
// placed as in the drawing's solid, at every depth.
TEST(AssemblyDocumentTest, ThePlacedPartsAreExact) {
    auto inner = std::make_shared<AssemblyDocument>();
    const uint64_t pin = place(*inner, pinPart(2.0), Vec3(1, 0, 0));
    AssemblyDocument outer;
    const uint64_t block = place(outer, boredPart(), Vec3(0, 0, 0));
    const uint64_t sub = placeAssembly(outer, inner, Mat4::translation(Vec3(50, 0, 0)));
    ComponentInstance lightweight;
    const uint64_t light = outer.addComponent(lightweight);

    std::vector<uint64_t> missing;
    const auto placed = outer.placedParts(&missing);
    ASSERT_NE(placed, nullptr);
    EXPECT_EQ(missing, std::vector<uint64_t>{light});
    EXPECT_EQ(placed->faceCount(), 7u + 3u);
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*placed).volume,
                4000.0 - 160.0 * std::numbers::pi + 40.0 * std::numbers::pi, 1e-6);
    const std::string prefix =
        AssemblyDocument::namePrefix(sub) + AssemblyDocument::namePrefix(pin);
    const auto drawn = outer.drawingSolid([](const ComponentInstance& c) { return c.ownSolid(); });
    ASSERT_NE(drawn, nullptr);
    for (const auto* solid : {placed.get(), drawn.get()}) {
        EXPECT_TRUE(std::any_of(solid->faces().begin(), solid->faces().end(), [&](const auto& f) {
            return f.topoId.tag().rfind(prefix, 0) == 0;
        }));
    }
    const auto alone = outer.placedParts(nullptr, block);
    ASSERT_NE(alone, nullptr);
    EXPECT_EQ(alone->faceCount(), 7u);
    EXPECT_EQ(outer.placedParts(nullptr, light), nullptr);
}

// An assembly drawn is its components as one solid: each part placed, its
// names its own (two instances of one part told apart), a suppressed one
// left out, and one with no solid listed as missing.
TEST(AssemblyDocumentTest, TheDrawingSolidIsTheComponentsEachNamedApart) {
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    const uint64_t a = place(asmDoc, block, hz::math::Vec3(0, 0, 0));
    const uint64_t b = place(asmDoc, block, hz::math::Vec3(30, 0, 0));
    const uint64_t hidden = place(asmDoc, block, hz::math::Vec3(60, 0, 0));
    asmDoc.component(hidden)->suppressed = true;
    ComponentInstance lightweight;
    const uint64_t light = asmDoc.addComponent(lightweight);

    std::vector<uint64_t> missing;
    const auto solid = asmDoc.drawingSolid(
        [](const ComponentInstance& c) {
            return c.resolvedPart ? c.resolvedPart->solid() : nullptr;
        },
        &missing);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(solid->faces().size(), 2 * block->solid()->faces().size());
    EXPECT_EQ(missing, std::vector<uint64_t>{light});

    int ofA = 0;
    int ofB = 0;
    for (const auto& e : solid->edges()) {
        const std::string& tag = e.topoId.tag();
        ofA += tag.rfind(AssemblyDocument::namePrefix(a), 0) == 0 ? 1 : 0;
        ofB += tag.rfind(AssemblyDocument::namePrefix(b), 0) == 0 ? 1 : 0;
    }
    EXPECT_EQ(ofA, static_cast<int>(block->solid()->edges().size()));
    EXPECT_EQ(ofB, ofA) << "each instance's edges named for it";
    double maxX = -1e300;
    for (const auto& v : solid->vertices()) maxX = std::max(maxX, v.point.x);
    EXPECT_NEAR(maxX, 40.0, 1e-9) << "placed where its component is";

    AssemblyDocument empty;
    EXPECT_EQ(empty.drawingSolid([](const ComponentInstance&) { return nullptr; }), nullptr);
}

// Phase 158: an assembly's mates gathered once and solved as a drag moves: a
// component held where the drag puts it; what grounds the assembly without a
// hold (here its first component) grounds it still.
TEST(AssemblyMatesTest, AComponentIsHeldWhereADragPutsIt) {
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    const uint64_t base = place(asmDoc, block, Vec3(0, 0, 0));
    const uint64_t lid = place(asmDoc, block, Vec3(12, 0, 10));
    const std::string feature = block->featureTree().feature(0)->featureID();
    Mate on;
    on.type = MateType::Coincident;
    on.a = {base, hz::topo::TopologyID::fromTag(feature + "/top")};
    on.b = {lid, hz::topo::TopologyID::fromTag(feature + "/bottom")};
    asmDoc.addMate(on);

    std::string why;
    auto mates = AssemblyMates::gather(asmDoc, &why);
    if (!mates) FAIL() << why;
    EXPECT_EQ(mates->solve().status, hz::model::AssemblySolveStatus::Success);

    // Along the base's top: held there, and the base where it is.
    const Mat4 along = Mat4::translation(Vec3(30, 5, 10));
    auto result = mates->solve({AssemblyMates::Hold{lid, along}, false});
    ASSERT_EQ(result.status, hz::model::AssemblySolveStatus::Success) << result.message;
    EXPECT_NEAR(result.transforms.at(lid).transformPoint(Vec3()).x, 30.0, 1e-9);
    EXPECT_NEAR((result.transforms.at(base).transformPoint(Vec3())).length(), 0.0, 1e-9);

    // Up off it: the mate cannot be met with the lid held there; the base is
    // not lifted to meet it.
    const Mat4 up = Mat4::translation(Vec3(30, 5, 25));
    result = mates->solve({AssemblyMates::Hold{lid, up}, false});
    EXPECT_NE(result.status, hz::model::AssemblySolveStatus::Success);

    // Let go from there, it comes back down onto the top.
    mates->place({{lid, up}});
    result = mates->solve({std::nullopt, false});
    ASSERT_EQ(result.status, hz::model::AssemblySolveStatus::Success) << result.message;
    EXPECT_NEAR(result.transforms.at(lid).transformPoint(Vec3()).z, 10.0, 1e-6);
    EXPECT_NEAR(result.transforms.at(lid).transformPoint(Vec3()).x, 30.0, 1e-6);
}

TEST(AssemblyMatesTest, AMateOnAFaceThatIsGoneIsSaidSo) {
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    const uint64_t base = place(asmDoc, block, Vec3(0, 0, 0));
    const uint64_t lid = place(asmDoc, block, Vec3(12, 0, 10));
    Mate on;
    on.type = MateType::Coincident;
    on.a = {base, hz::topo::TopologyID::fromTag("nosuch/top")};
    on.b = {lid, hz::topo::TopologyID::fromTag("nosuch/bottom")};
    const uint64_t id = asmDoc.addMate(on);
    std::string why;
    EXPECT_FALSE(AssemblyMates::gather(asmDoc, &why).has_value());
    EXPECT_EQ(why,
              "mate " + std::to_string(id) + " references geometry that could not be resolved");
}

// Every mate whose geometry is not found is said, in the mates' order, as gather() says the first
// it stops at; one that finds its faces, and a Fixed one, which names none, are not.
TEST(AssemblyMatesTest, EveryMateThatFindsNothingIsSaid) {
    AssemblyDocument asmDoc;
    auto block = boxPart(10, 10, 10);
    const uint64_t base = place(asmDoc, block, Vec3(0, 0, 0));
    const uint64_t lid = place(asmDoc, block, Vec3(12, 0, 10));
    const std::string top = block->solid()->faces().front().topoId.tag();
    const auto mated = [&asmDoc](MateType type, uint64_t a, const std::string& onA, uint64_t b,
                                 const std::string& onB) {
        Mate mate;
        mate.type = type;
        mate.a = {a, hz::topo::TopologyID::fromTag(onA)};
        mate.b = {b, hz::topo::TopologyID::fromTag(onB)};
        return asmDoc.addMate(mate);
    };
    const uint64_t first = mated(MateType::Coincident, base, "nosuch/top", lid, top);
    mated(MateType::Fixed, base, "nosuch/any", base, "");
    mated(MateType::Parallel, base, top, lid, top);
    const uint64_t last = mated(MateType::Coincident, base, top, lid, "nosuch/bottom");

    const auto said = [](uint64_t id) {
        return "mate " + std::to_string(id) + " references geometry that could not be resolved";
    };
    EXPECT_EQ(AssemblyMates::unresolved(asmDoc),
              (std::vector<std::string>{said(first), said(last)}));
    std::string why;
    EXPECT_FALSE(AssemblyMates::gather(asmDoc, &why).has_value());
    EXPECT_EQ(why, said(first));
}

namespace {

/// A one-triangle mesh in the XY plane at @p z, with its normals (+z) or
/// without.
std::shared_ptr<hz::geo::MeshData> triangleAt(float z, bool withNormals) {
    auto mesh = std::make_shared<hz::geo::MeshData>();
    mesh->positions = {0, 0, z, 1, 0, z, 0, 1, z};
    if (withNormals) mesh->normals = {0, 0, 1, 0, 0, 1, 0, 0, 1};
    mesh->indices = {0, 1, 2};
    return mesh;
}

}  // namespace

// Phase 159: a subassembly's mesh is its components' merged. One whose mesh
// has no normals (a part's cached tessellation may have none) gets them
// from its triangles, so every vertex after it keeps its own.
TEST(AssemblyDocumentTest, TheDrawingMeshKeepsANormalForEveryVertex) {
    AssemblyDocument asmDoc;
    for (const bool normals : {true, false, true}) {
        ComponentInstance c;
        c.cachedMesh = triangleAt(0.0f, normals);
        c.transform = Mat4::rotationX(std::numbers::pi);  // upside down: normals -z
        asmDoc.addComponent(c);
    }
    const auto merged = asmDoc.drawingMesh();
    ASSERT_NE(merged, nullptr);
    ASSERT_EQ(merged->normals.size(), merged->positions.size());
    for (size_t i = 0; i + 2 < merged->normals.size(); i += 3) {
        EXPECT_NEAR(merged->normals[i + 2], -1.0f, 1e-6f) << "vertex " << i / 3;
    }
    EXPECT_EQ(merged->indices.size(), 9u);
    EXPECT_EQ(merged->indices[8], 8u) << "the third triangle's own vertices";
}

// An undo keeps what a subassembly component has resolved since, as it
// keeps a part's.
TEST(AssemblyDocumentTest, RestoringKeepsASubassemblysResolvedGeometry) {
    AssemblyDocument asmDoc;
    ComponentInstance c;
    c.partPath = "pair.hzasm";
    const uint64_t id = asmDoc.addComponent(c);
    const AssemblyState before = asmDoc.snapshot();
    auto* comp = asmDoc.component(id);
    comp->resolvedAssembly = std::make_shared<AssemblyDocument>();
    comp->assemblySolid = std::make_shared<hz::topo::Solid>();
    comp->state = ComponentState::Resolved;
    asmDoc.restore(before);
    comp = asmDoc.component(id);
    ASSERT_NE(comp, nullptr);
    EXPECT_NE(comp->resolvedAssembly, nullptr);
    EXPECT_NE(comp->assemblySolid, nullptr);
    EXPECT_EQ(comp->state, ComponentState::Resolved);
}

// Phase 160: a mate on a datum of its part, and on an edge: the part's datum
// axis and the other block's upright edge made one line.
TEST(AssemblyMatesTest, ADatumAxisAndAnEdgeAreMadeOneLine) {
    AssemblyDocument asmDoc;
    auto withAxis = boxPart(10, 10, 10);
    withAxis->featureTree().addFeature(
        hz::doc::DatumFeature::makeAxis(hz::model::DatumAxis{Vec3(5, 5, 0), Vec3(0, 0, 1)}));
    const std::string datum = withAxis->featureTree().feature(1)->featureID();
    auto block = boxPart(10, 10, 10);
    ASSERT_NE(block->solid(), nullptr);
    std::string upright;
    for (const auto& e : block->solid()->edges()) {
        const auto* he = e.halfEdge;
        if (he == nullptr || he->origin == nullptr || he->next == nullptr) continue;
        const Vec3 p = he->origin->point;
        const Vec3 q = he->next->origin->point;
        if (p.x == 0.0 && p.y == 0.0 && q.x == 0.0 && q.y == 0.0) {
            upright = hz::model::wholeEdgeName(e.topoId.tag());
        }
    }
    ASSERT_FALSE(upright.empty());
    const uint64_t base = place(asmDoc, withAxis, Vec3(0, 0, 0));
    const uint64_t other = place(asmDoc, block, Vec3(30, 20, 0));

    Mate line;
    line.type = MateType::Coincident;
    line.a = {base, hz::topo::TopologyID::fromTag(datum), hz::doc::ReferenceKind::Datum};
    line.b = {other, hz::topo::TopologyID::fromTag(upright), hz::doc::ReferenceKind::Edge};
    asmDoc.addMate(line);
    std::string why;
    const auto mates = AssemblyMates::gather(asmDoc, &why);
    if (!mates) FAIL() << why;
    const auto result = mates->solve();
    ASSERT_EQ(result.status, hz::model::AssemblySolveStatus::Success) << result.message;
    const Vec3 corner = result.transforms.at(other).transformPoint(Vec3(0, 0, 0));
    EXPECT_NEAR(corner.x, 5.0, 1e-6) << "its upright edge on the axis";
    EXPECT_NEAR(corner.y, 5.0, 1e-6);
}

// A datum of a mirrored component is mirrored with it, as its faces and
// edges are: the datum was taken from the part as it is made, so a mate on
// it put the other component where the unmirrored part's datum would be.
TEST(AssemblyMatesTest, ADatumOfAMirroredComponentIsMirroredWithIt) {
    AssemblyDocument asmDoc;
    auto withDatums = boxPart(10, 10, 10);
    withDatums->featureTree().addFeature(
        hz::doc::DatumFeature::makeAxis(hz::model::DatumAxis{Vec3(5, 5, 0), Vec3(0, 0, 1)}));
    withDatums->featureTree().addFeature(hz::doc::DatumFeature::makePlane(
        hz::model::DatumPlane{Vec3(2, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0)}));
    const std::string axis = withDatums->featureTree().feature(1)->featureID();
    const std::string plane = withDatums->featureTree().feature(2)->featureID();
    const uint64_t base = place(asmDoc, withDatums, Vec3(0, 0, 0));
    asmDoc.component(base)->mirrored = true;
    const uint64_t other = place(asmDoc, withDatums, Vec3(30, 20, 0));  // the part as it is

    for (const std::string& datum : {axis, plane}) {
        Mate mate;
        mate.type = MateType::Coincident;
        mate.a = {base, hz::topo::TopologyID::fromTag(datum), hz::doc::ReferenceKind::Datum};
        mate.b = {other, hz::topo::TopologyID::fromTag(datum), hz::doc::ReferenceKind::Datum};
        asmDoc.addMate(mate);
    }
    std::string why;
    const auto mates = AssemblyMates::gather(asmDoc, &why);
    if (!mates) FAIL() << why;
    ASSERT_EQ(mates->mates().size(), 2u);
    const auto& onAxis = mates->mates()[0];
    EXPECT_NEAR(onAxis.frameA.origin.x, -5.0, 1e-12) << "the axis mirrored";
    EXPECT_NEAR(onAxis.frameA.origin.y, 5.0, 1e-12);
    EXPECT_NEAR(onAxis.frameB.origin.x, 5.0, 1e-12) << "and not where it is not";
    const auto& onPlane = mates->mates()[1];
    EXPECT_NEAR(onPlane.frameA.origin.x, -2.0, 1e-12);
    EXPECT_NEAR(onPlane.frameA.direction.x, -1.0, 1e-12) << "its normal mirrored";
    EXPECT_NEAR(onPlane.frameB.direction.x, 1.0, 1e-12);
}

// Phase 161: an exploded view moves where a component is drawn, by each of
// its steps the component is in, and never where it is placed. Undo puts a
// view back; a component removed leaves its steps.
TEST(AssemblyDocumentTest, AnExplodedViewMovesWhereAComponentIsDrawn) {
    AssemblyDocument asmDoc;
    ComponentInstance base;
    base.partPath = "base.hzpart";
    const uint64_t baseId = asmDoc.addComponent(base);
    ComponentInstance lid;
    lid.partPath = "lid.hzpart";
    lid.transform = Mat4::translation(Vec3(0, 0, 10));
    const uint64_t lidId = asmDoc.addComponent(lid);
    const AssemblyState before = asmDoc.snapshot();

    ExplodedView view;
    view.name = "Apart";
    view.steps.push_back({{lidId}, Vec3::UnitZ, 20.0});
    view.steps.push_back({{lidId, baseId}, Vec3::UnitX, 5.0});
    const uint64_t viewId = asmDoc.addExplodedView(view);
    EXPECT_NE(viewId, 0u);
    const auto drawnAt = [&](uint64_t id) {
        return asmDoc.displayTransform(*asmDoc.component(id)).transformPoint(Vec3());
    };
    EXPECT_NEAR(drawnAt(lidId).z, 10.0, 1e-12) << "not shown: where it is";

    ASSERT_TRUE(asmDoc.setShownView(viewId));
    EXPECT_NEAR(drawnAt(lidId).x, 5.0, 1e-12);
    EXPECT_NEAR(drawnAt(lidId).z, 30.0, 1e-12) << "up 20, and across 5";
    EXPECT_NEAR(drawnAt(baseId).x, 5.0, 1e-12) << "the base in the second step only";
    EXPECT_NEAR(drawnAt(baseId).z, 0.0, 1e-12);
    EXPECT_NEAR(asmDoc.component(lidId)->transform.transformPoint(Vec3()).z, 10.0, 1e-12)
        << "placed where it was";
    EXPECT_FALSE(asmDoc.setShownView(viewId + 1)) << "no such view";
    EXPECT_EQ(asmDoc.shownView(), viewId);

    // A second view given the first's id gets one of its own.
    ExplodedView twin;
    twin.id = viewId;
    EXPECT_NE(asmDoc.addExplodedView(twin), viewId);

    // Removed, the lid leaves the steps; the base still moves.
    asmDoc.removeComponent(lidId);
    EXPECT_EQ(asmDoc.explodedView(viewId)->steps[0].components.size(), 0u);
    EXPECT_NEAR(drawnAt(baseId).x, 5.0, 1e-12);

    // Back as it was: no views, none shown.
    asmDoc.restore(before);
    EXPECT_TRUE(asmDoc.explodedViews().empty());
    EXPECT_EQ(asmDoc.shownView(), 0u) << "the view shown is gone";
    EXPECT_NEAR(drawnAt(lidId).z, 10.0, 1e-12);
    // Ids are not handed out again.
    EXPECT_GT(asmDoc.addExplodedView({}), viewId + 1);
}

namespace {

Vec3 placedAt(const AssemblyDocument& asmDoc, uint64_t id) {
    return asmDoc.component(id)->transform.transformPoint(Vec3());
}

/// The instances of pattern @p id, by index.
std::map<int, const ComponentInstance*> instancesOf(const AssemblyDocument& asmDoc, uint64_t id) {
    std::map<int, const ComponentInstance*> out;
    for (const auto& comp : asmDoc.components()) {
        if (comp.patternId == id) out[comp.patternIndex] = &comp;
    }
    return out;
}

}  // namespace

// Phase 161: a linear pattern's instances are components placed from their
// seed, named after it; they follow it as it moves, keep their ids, and one
// removed is left out, not made again. The seed removed takes them with it.
TEST(AssemblyDocumentTest, APatternsInstancesFollowTheirSeed) {
    AssemblyDocument asmDoc;
    ComponentInstance bolt;
    bolt.name = "bolt";
    bolt.partPath = "bolt.hzpart";
    const uint64_t seed = asmDoc.addComponent(bolt);
    ComponentPattern row;
    row.name = "Row";
    row.seeds = {seed, seed, 999};  // once each; 999 is none
    row.direction = Vec3::UnitX;
    row.spacing = 20.0;
    row.count = 3;
    const uint64_t id = asmDoc.addPattern(row);
    EXPECT_TRUE(asmDoc.updatePatterns());
    ASSERT_EQ(asmDoc.pattern(id)->seeds, std::vector<uint64_t>{seed});
    auto instances = instancesOf(asmDoc, id);
    ASSERT_EQ(instances.size(), 2u);
    EXPECT_EQ(instances[1]->name, "bolt (2)");
    EXPECT_EQ(instances[2]->partPath, "bolt.hzpart");
    EXPECT_NEAR(placedAt(asmDoc, instances[2]->id).x, 40.0, 1e-12);
    const uint64_t third = instances[2]->id;
    EXPECT_FALSE(asmDoc.updatePatterns()) << "nothing to change";

    // The seed moved: they follow, the same components.
    asmDoc.component(seed)->transform = Mat4::translation(Vec3(0, 5, 0));
    EXPECT_TRUE(asmDoc.updatePatterns());
    EXPECT_NEAR(placedAt(asmDoc, third).x, 40.0, 1e-12);
    EXPECT_NEAR(placedAt(asmDoc, third).y, 5.0, 1e-12);

    // One removed: its index left out, and it stays out.
    ASSERT_TRUE(asmDoc.removeComponent(instances[1]->id));
    EXPECT_EQ(asmDoc.pattern(id)->skipped, std::vector<int>{1});
    asmDoc.updatePatterns();
    EXPECT_EQ(instancesOf(asmDoc, id).size(), 1u);
    EXPECT_EQ(asmDoc.pattern(id)->kept(), 2);
    EXPECT_NE(asmDoc.component(third), nullptr) << "the other kept";

    // The seed removed: the pattern goes, and its instances.
    ASSERT_TRUE(asmDoc.removeComponent(seed));
    EXPECT_TRUE(asmDoc.patterns().empty());
    EXPECT_TRUE(asmDoc.components().empty());
}

// A circular pattern turns its seed about the axis, step by step.
TEST(AssemblyDocumentTest, ACircularPatternTurnsAboutItsAxis) {
    AssemblyDocument asmDoc;
    ComponentInstance pin;
    pin.name = "pin";
    pin.partPath = "pin.hzpart";
    pin.transform = Mat4::translation(Vec3(15, 5, 2));
    const uint64_t seed = asmDoc.addComponent(pin);
    ComponentPattern ring;
    ring.kind = ComponentPattern::Kind::Circular;
    ring.seeds = {seed};
    ring.direction = Vec3::UnitZ;
    ring.axisPoint = Vec3(5, 5, 0);
    ring.spacing = std::numbers::pi / 2.0;
    ring.count = 4;
    const uint64_t id = asmDoc.addPattern(ring);
    asmDoc.updatePatterns();
    auto instances = instancesOf(asmDoc, id);
    ASSERT_EQ(instances.size(), 3u);
    const Vec3 quarter = placedAt(asmDoc, instances[1]->id);
    EXPECT_NEAR(quarter.x, 5.0, 1e-9);
    EXPECT_NEAR(quarter.y, 15.0, 1e-9);
    EXPECT_NEAR(quarter.z, 2.0, 1e-9);
    const Vec3 half = placedAt(asmDoc, instances[2]->id);
    EXPECT_NEAR(half.x, -5.0, 1e-9);
    EXPECT_NEAR(half.y, 5.0, 1e-9);
}

// An instance is not solved: the mates hold its seed, and a mate on it is
// refused, said so. Undo puts a pattern back with its instances.
TEST(AssemblyMatesTest, APatternsInstanceIsNotMated) {
    AssemblyDocument asmDoc;
    ComponentInstance a;
    a.name = "a";
    const uint64_t first = asmDoc.addComponent(a);
    ComponentInstance b;
    b.name = "b";
    const uint64_t second = asmDoc.addComponent(b);
    const AssemblyState before = asmDoc.snapshot();
    ComponentPattern row;
    row.seeds = {second};
    row.count = 2;
    const uint64_t id = asmDoc.addPattern(row);
    asmDoc.updatePatterns();
    const uint64_t instance = instancesOf(asmDoc, id).at(1)->id;

    Mate fixed;
    fixed.type = MateType::Fixed;
    fixed.a = {instance, {}};
    asmDoc.addMate(fixed);
    std::string why;
    EXPECT_FALSE(AssemblyMates::gather(asmDoc, &why).has_value());
    EXPECT_NE(why.find("b (2)"), std::string::npos) << why;
    EXPECT_NE(why.find("mate its seed"), std::string::npos) << why;

    const AssemblyState after = asmDoc.snapshot();
    asmDoc.restore(before);
    EXPECT_TRUE(asmDoc.patterns().empty());
    EXPECT_EQ(asmDoc.components().size(), 2u);
    asmDoc.restore(after);
    EXPECT_EQ(instancesOf(asmDoc, id).size(), 1u);
    EXPECT_NE(asmDoc.component(first), nullptr);
}

namespace {

double enclosed(const hz::topo::Solid& solid) {
    double v = 0.0;
    for (const auto& shell : solid.shells()) v += hz::topo::signedVolume(shell);
    return v;
}

/// The volume a mesh's triangles enclose, signed by their winding.
double enclosed(const hz::geo::MeshData& mesh) {
    double v = 0.0;
    const auto at = [&mesh](uint32_t i) {
        return Vec3(mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]);
    };
    for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        v += at(mesh.indices[t]).dot(at(mesh.indices[t + 1]).cross(at(mesh.indices[t + 2]))) / 6.0;
    }
    return v;
}

}  // namespace

// Phase 162: a mirrored component places its part mirrored in its own YZ
// plane, rigidly: its solid and its mesh are the part's mirror images,
// facing out as the part's do; the drawing's solid mirrors it too; and the
// bill of materials lists it as a part of its own.
TEST(AssemblyDocumentTest, AMirroredComponentIsItsPartMirrored) {
    auto part = std::make_shared<Document>();
    part->setType(DocumentType::Part);
    part->featureTree().addFeature(PrimitiveFeature::makeBox(10, 4, 2));
    ASSERT_TRUE(part->rebuildModel());
    AssemblyDocument asmDoc;
    ComponentInstance plain;
    plain.name = "block";
    plain.partPath = "block.hzpart";
    plain.resolvedPart = part;
    plain.state = ComponentState::Resolved;
    plain.cachedMesh = std::make_shared<const hz::geo::MeshData>(
        hz::model::SolidTessellator::tessellate(*part->solid()));
    asmDoc.addComponent(plain);
    ComponentInstance image = plain;
    image.mirrored = true;
    // Mirrored in x = 20: R I S is a move of 40 along x.
    image.transform = Mat4::translation(Vec3(40, 0, 0));
    const uint64_t id = asmDoc.addComponent(image);
    const ComponentInstance& placed = *asmDoc.component(id);

    const hz::topo::Solid* solid = placed.solid();
    ASSERT_NE(solid, nullptr);
    ASSERT_NE(solid, part->solid()) << "its own mirror";
    EXPECT_EQ(placed.ownSolid(), part->exactSolid());
    EXPECT_NEAR(enclosed(*solid), 80.0, 1e-9) << "facing out";
    for (const auto& v : solid->vertices()) {
        EXPECT_LE(v.point.x, 1e-9);
        EXPECT_GE(v.point.x, -10.0 - 1e-9);
    }
    EXPECT_EQ(placed.solid(), solid) << "made once";

    const auto mesh = placed.mesh();
    ASSERT_NE(mesh, nullptr);
    EXPECT_NEAR(enclosed(*mesh), enclosed(*plain.cachedMesh), 1e-6) << "its triangles face out";
    for (size_t i = 0; i < mesh->positions.size(); i += 3) EXPECT_LE(mesh->positions[i], 1e-6f);

    // The drawing's solid: the block where it is, and its image at x 30..40.
    const auto drawn = asmDoc.drawingSolid([](const ComponentInstance& c) { return c.ownSolid(); });
    ASSERT_NE(drawn, nullptr);
    // Both facing out, the image as much as the block: gathered into one
    // solid, each copy is wound facing out, whichever way the part is (a box
    // primitive is wound in).
    EXPECT_NEAR(enclosed(*drawn), 2.0 * std::abs(enclosed(*part->solid())), 1e-9);
    double far = 0.0;
    for (const auto& v : drawn->vertices()) far = std::max(far, v.point.x);
    EXPECT_NEAR(far, 40.0, 1e-9);

    const auto bom = BomGenerator::generate(asmDoc);
    ASSERT_EQ(bom.lines.size(), 2u);
    EXPECT_EQ(bom.lines[0].partName, "block");
    EXPECT_EQ(bom.lines[1].partName, "block (mirrored)");

    // The part rebuilt wider: its mirror is made again, whatever address
    // the new solid has (a freed one's may be reused).
    ASSERT_TRUE(part->featureTree().feature(0)->setParameter("width", 20.0));
    ASSERT_TRUE(part->rebuildModel());
    double widest = 0.0;
    for (const auto& v : placed.solid()->vertices()) widest = std::min(widest, v.point.x);
    EXPECT_NEAR(widest, -20.0, 1e-9) << "the new part, mirrored";
}

// ---------------------------------------------------------------------------
// An old assembly's mates checked when it opens (stage 3, Task 12)
// ---------------------------------------------------------------------------

namespace {

/// A folder of a test's own, gone with it.
class TempFolder {
public:
    explicit TempFolder(const std::string& name)
        : m_path(std::filesystem::temp_directory_path() / ("hz_old_mates_" + name)) {
        std::filesystem::remove_all(m_path);
        std::filesystem::create_directories(m_path);
    }
    ~TempFolder() {
        std::error_code ignored;
        std::filesystem::remove_all(m_path, ignored);
    }
    TempFolder(const TempFolder&) = delete;
    TempFolder& operator=(const TempFolder&) = delete;
    std::string file(const std::string& name) const { return (m_path / name).string(); }

private:
    std::filesystem::path m_path;
};

/// @p text, a part's or an assembly's JSON, written at @p path as a file of format @p version.
void writeAsFormat(const std::string& text, const std::string& path, int version) {
    nlohmann::json root = nlohmann::json::parse(text);
    root["version"] = version;
    std::ofstream(path) << root.dump();
}

/// A cylinder of radius 5 and height 10, `primitive_1`, 32 facets round as master built it,
/// named @p naming: the part.
std::unique_ptr<Document> cylinderPart(hz::model::NamingScheme naming) {
    auto part = std::make_unique<Document>();
    part->setType(DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(5.0, 10.0);
    cylinder->restoreFeatureID("primitive_1");
    cylinder->setNaming(naming);
    part->featureTree().addFeature(std::move(cylinder));
    return part;
}

/// Two components of the part at @p partPath, 20 apart along x, and a concentric mate of face
/// @p a of the first and face @p b of the second: an assembly at @p path, of format @p version.
/// The mate's id.
uint64_t writeMated(const std::string& path, const std::string& partPath, const std::string& a,
                    const std::string& b, int version) {
    AssemblyDocument assembly;
    ComponentInstance first;
    first.name = "first";
    first.partPath = partPath;
    const uint64_t one = assembly.addComponent(first);
    ComponentInstance second;
    second.name = "second";
    second.partPath = partPath;
    second.transform = Mat4::translation(Vec3(20, 0, 0));
    const uint64_t two = assembly.addComponent(second);
    Mate mate;
    mate.type = MateType::Concentric;
    mate.a = {one, hz::topo::TopologyID::fromTag(a)};
    mate.b = {two, hz::topo::TopologyID::fromTag(b)};
    const uint64_t id = assembly.addMate(mate);
    writeAsFormat(hz::io::NativeFormat::assemblyToJson(assembly, path), path, version);
    return id;
}

/// Parts and assemblies read as the window reads them.
void readNatively(DocumentManager& documents) {
    documents.setPartLoader([](const std::string& path, Document& part) {
        return hz::io::NativeFormat::load(path, part);
    });
    documents.setAssemblyLoader([](const std::string& path, AssemblyDocument& assembly) {
        return hz::io::NativeFormat::loadAssembly(path, assembly);
    });
}

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const auto& line : lines) all += line + "\n";
    return all;
}

}  // namespace

// Review Focus 4, assembly side: an assembly saved before format 33, its mate on one facet of a
// cylinder, `primitive_1/side/facet:7`, of a part saved then too. A mate takes the cylinder that
// the facet is of, and a part's side is one face now: the mate is on it, nothing is reported, and
// it is gathered. So is one that names a facet in a file of today's format.
TEST(AssemblyDocument, AnOldMateOnAFacetResolves) {
    const TempFolder folder("facet");
    const std::string part = folder.file("cylinder.hzpart");
    writeAsFormat(
        hz::io::NativeFormat::documentToJson(*cylinderPart(hz::model::NamingScheme::Stable), false),
        part, 31);
    const std::string path = folder.file("old.hzasm");
    const std::string facet = "primitive_1/side/facet:7";
    writeMated(path, part, facet, "primitive_1/side/facet:3", 31);

    DocumentManager documents;
    readNatively(documents);
    const auto assembly = documents.openAssembly(path);
    ASSERT_NE(assembly, nullptr);
    EXPECT_TRUE(assembly->migrated());
    EXPECT_TRUE(assembly->leftOut().empty()) << joined(assembly->leftOut());
    EXPECT_FALSE(assembly->readInPart());
    std::string why;
    EXPECT_TRUE(AssemblyMates::gather(*assembly, &why).has_value()) << why;

    const ComponentInstance& first = assembly->components().front();
    ASSERT_NE(first.solid(), nullptr) << "read whole, to find what its mate names";
    const hz::doc::MateReference& now = assembly->mates().front().a;
    EXPECT_EQ(now.faceId.tag(), "primitive_1/side");
    EXPECT_EQ(now.named, hz::doc::NameAge::Now);
    EXPECT_NE(hz::model::MateGeometry::findFace(*first.solid(), now.faceId), nullptr);

    const std::string current = folder.file("current.hzasm");
    writeMated(current, part, facet, "primitive_1/side/facet:3", 36);
    const auto newer = documents.openAssembly(current);
    ASSERT_NE(newer, nullptr);
    std::string dir = folder.file("");
    for (auto& comp : newer->components()) {
        documents.resolveComponent(comp, hz::doc::ComponentState::Resolved, dir);
    }
    const auto mates = AssemblyMates::gather(*newer, &why);
    if (!mates) FAIL() << why;
    EXPECT_NEAR(mates->mates().front().frameA.radius, 5.0, 1e-12) << "the side's own";
}

// A mate's frames are those of the part's own faces and edges, whatever facets it is drawn in: the
// wall and the rim of a hole drilled in eight, and the plate's top with the hole in it.
TEST(AssemblyMatesTest, AMateIsOnTheExactPart) {
    auto plate = std::make_shared<Document>();
    plate->setType(DocumentType::Part);
    auto block = PrimitiveFeature::makeBox(40.0, 20.0, 5.0);
    block->restoreFeatureID("plate");
    plate->featureTree().addFeature(std::move(block));
    auto drill = PrimitiveFeature::makeCylinder(3.0, 10.0);
    drill->restoreFeatureID("drill");
    ASSERT_TRUE(drill->setParameter("segments", 8));
    ASSERT_TRUE(drill->setVector("basePoint", Vec3(10, 7, -1)));
    drill->setOperation(BodyOperation::Cut);
    plate->featureTree().addFeature(std::move(drill));
    ASSERT_TRUE(plate->rebuildModel()) << plate->lastBuildMessage();
    ASSERT_NE(plate->exactSolid(), nullptr);
    std::string rim;
    for (const auto& e : plate->exactSolid()->edges()) {
        const Vec3 p = e.halfEdge->origin->point;
        if (std::abs(p.z - 5.0) < 1e-9 && std::abs(std::hypot(p.x - 10, p.y - 7) - 3.0) < 1e-9 &&
            e.exactCurve->kind() == hz::geo::CurveKind::Circle) {
            rim = hz::model::wholeEdgeName(e.topoId.tag());
        }
    }
    ASSERT_FALSE(rim.empty());

    AssemblyDocument assembly;
    const uint64_t one = place(assembly, plate, Vec3(0, 0, 0));
    const uint64_t two = place(assembly, plate, Vec3(3, 4, 30));
    assembly.component(two)->mirrored = true;
    const auto mateOn = [&](MateType type, const std::string& name, hz::doc::ReferenceKind kind) {
        Mate mate;
        mate.type = type;
        mate.a = {one, hz::topo::TopologyID::fromTag(name), kind};
        mate.b = {two, hz::topo::TopologyID::fromTag(name), kind};
        assembly.addMate(mate);
    };
    mateOn(MateType::Concentric, "drill/side", hz::doc::ReferenceKind::Face);
    mateOn(MateType::Coincident, rim, hz::doc::ReferenceKind::Edge);
    mateOn(MateType::Parallel, "plate/top", hz::doc::ReferenceKind::Face);
    std::string why;
    const auto mates = AssemblyMates::gather(assembly, &why);
    if (!mates) FAIL() << why;
    const auto& wall = mates->mates()[0];
    EXPECT_NEAR(wall.frameA.radius, 3.0, 1e-12);
    EXPECT_NEAR(wall.frameA.origin.x, 10.0, 1e-12);
    EXPECT_NEAR(wall.frameA.origin.y, 7.0, 1e-12);
    EXPECT_NEAR(wall.frameB.origin.x, -10.0, 1e-12) << "mirrored";
    const auto& edge = mates->mates()[1];
    EXPECT_EQ(edge.frameA.kind, hz::model::MateFrameKind::Circle);
    EXPECT_NEAR(edge.frameA.radius, 3.0, 1e-12);
    EXPECT_NEAR(edge.frameA.origin.z, 5.0, 1e-12);
    EXPECT_NEAR(edge.frameB.origin.x, -10.0, 1e-12);
    const auto& top = mates->mates()[2];
    for (const auto* frame : {&top.frameA, &top.frameB}) {
        EXPECT_EQ(frame->kind, hz::model::MateFrameKind::Planar);
        EXPECT_NEAR(frame->direction.z, 1.0, 1e-12);
        EXPECT_NEAR(frame->origin.z, 5.0, 1e-12);
    }
    // Held together: the second turned over on its x, one hole on the other and rim on rim.
    const auto held = mates->solve();
    ASSERT_EQ(held.status, hz::model::AssemblySolveStatus::Success) << held.message;
    const Vec3 at = held.transforms.at(two).transformPoint(edge.frameB.origin);
    EXPECT_NEAR(at.distanceTo(edge.frameA.origin), 0.0, 1e-6);
}

// The axis that facets gave a round face pointed either way along it. An angle to one, in a file of
// before the exact part was read, is measured the way that the components are at; of today's it is
// what it says.
TEST(AssemblyDocument, AnOldAngleToAnAxisIsMeasuredAsItWas) {
    const TempFolder folder("angle");
    const std::string part = folder.file("cylinder.hzpart");
    ASSERT_TRUE(hz::io::NativeFormat::save(part, *cylinderPart(hz::model::NamingScheme::Stable)));
    constexpr double kDegree = std::numbers::pi / 180.0;
    struct Case {
        int version;
        double value;
        std::optional<double> least, most;
        double wanted;
        std::optional<double> wantedLeast, wantedMost;
        bool says = true;  ///< whether the file says that its angles are to true axes
    };
    // The second leans 30 degrees from the first.
    const std::vector<Case> cases{
        {35, 150.0, {}, {}, 30.0, {}, {}},
        {35, 30.0, {}, {}, 30.0, {}, {}},
        {35, 150.0, 140.0, 165.0, 30.0, 15.0, 40.0},
        {35, 150.0, 140.0, {}, 30.0, {}, 40.0},
        {35, 90.0, 20.0, 120.0, 90.0, 20.0, 120.0},
        {36, 150.0, {}, {}, 150.0, {}, {}},
        // Lofts were of format 36 before mates were read from true faces.
        {36, 150.0, {}, {}, 30.0, {}, {}, false},
    };
    for (std::size_t i = 0; i < cases.size(); ++i) {
        SCOPED_TRACE(i);
        const Case& c = cases[i];
        AssemblyDocument assembly;
        ComponentInstance comp;
        comp.name = "pin";
        comp.partPath = part;
        const uint64_t one = assembly.addComponent(comp);
        comp.transform = Mat4::translation(Vec3(20, 0, 0)) * Mat4::rotationX(30.0 * kDegree);
        const uint64_t two = assembly.addComponent(comp);
        Mate mate;
        mate.type = MateType::Angle;
        mate.a = {one, hz::topo::TopologyID::fromTag("primitive_1/side")};
        mate.b = {two, hz::topo::TopologyID::fromTag("primitive_1/side")};
        mate.value = c.value * kDegree;
        if (c.least) mate.minimum = *c.least * kDegree;
        if (c.most) mate.maximum = *c.most * kDegree;
        assembly.addMate(mate);
        const std::string path = folder.file("angle" + std::to_string(i) + ".hzasm");
        auto text = nlohmann::json::parse(hz::io::NativeFormat::assemblyToJson(assembly, path));
        EXPECT_EQ(text["mates"][0].value("ownAxes", false), true);
        if (!c.says) text["mates"][0].erase("ownAxes");
        writeAsFormat(text.dump(), path, c.version);
        DocumentManager documents;
        readNatively(documents);
        const auto opened = documents.openAssembly(path);
        ASSERT_NE(opened, nullptr);
        const Mate& now = opened->mates().front();
        EXPECT_NEAR(now.value, c.wanted * kDegree, 1e-12);
        ASSERT_EQ(now.minimum.has_value(), c.wantedLeast.has_value());
        ASSERT_EQ(now.maximum.has_value(), c.wantedMost.has_value());
        EXPECT_NEAR(now.minimum.value_or(0.0), c.wantedLeast.value_or(0.0) * kDegree, 1e-12);
        EXPECT_NEAR(now.maximum.value_or(0.0), c.wantedMost.value_or(0.0) * kDegree, 1e-12);
    }
}

// An assembly saved before format 33 is checked once its components are read: a mate on a face
// its part, migrated (built exactly, its features named Stable), no longer has (the part's
// cylinder named the old way, by position, then) is said, as a mate that cannot be placed is
// (AssemblyDocument::unresolvedMates); never solved on another face. The assembly keeps the mate,
// and saving over its file loses nothing, so it is not read in part (Ruling 52, Ruling 41's
// treatment for sheets; re-baselined: the mate was left out and the assembly read in part). The
// same assembly saved at format 35 is not checked: a mate that cannot be placed says so when it is
// placed, as before.
TEST(AssemblyDocument, AnOldMateThatResolvesToNothingIsReported) {
    const TempFolder folder("gone");
    const auto old = cylinderPart(hz::model::NamingScheme::Positional);
    ASSERT_TRUE(old->rebuildModel()) << old->lastBuildMessage();
    // A face of its side as the old way named it, which Stable names do not.
    std::string side;
    for (const auto& face : old->solid()->faces()) {
        if (face.topoId.tag().rfind("primitive_1/", 0) != 0) side = face.topoId.tag();
    }
    ASSERT_FALSE(side.empty()) << "named the old way";
    const std::string part = folder.file("cylinder.hzpart");
    writeAsFormat(hz::io::NativeFormat::documentToJson(*old, false), part, 31);

    const std::string path = folder.file("old.hzasm");
    const uint64_t mate = writeMated(path, part, side, "primitive_1/side/facet:3", 31);
    const std::string line =
        "mate " + std::to_string(mate) + " references geometry that could not be resolved";
    {
        DocumentManager documents;
        readNatively(documents);
        const auto assembly = documents.openAssembly(path);
        ASSERT_NE(assembly, nullptr);
        EXPECT_EQ(assembly->unresolvedMates(), std::vector<std::string>{line});
        EXPECT_TRUE(assembly->leftOut().empty()) << joined(assembly->leftOut());
        EXPECT_FALSE(assembly->readInPart()) << "its file loses nothing";
        EXPECT_EQ(assembly->mates().size(), 1u) << "kept, to be saved as it was";
        std::string why;
        EXPECT_FALSE(AssemblyMates::gather(*assembly, &why).has_value());
        EXPECT_EQ(why, line);
    }

    const std::string current = folder.file("current.hzasm");
    writeMated(current, part, side, "primitive_1/side/facet:3", 36);
    DocumentManager documents;
    readNatively(documents);
    const auto assembly = documents.openAssembly(current);
    ASSERT_NE(assembly, nullptr);
    EXPECT_FALSE(assembly->migrated());
    EXPECT_TRUE(assembly->leftOut().empty()) << joined(assembly->leftOut());
    EXPECT_TRUE(assembly->unresolvedMates().empty()) << joined(assembly->unresolvedMates());
}

// Format 33: an assembly of 32 or older keeps its faces and edges by names of when its parts' cuts
// were done on facets, each a part's name now or one it cannot tell. A mate takes the plane, the
// axis or the line of what it names, so a facet of a hole's wall, every one numbered anew, is the
// wall, and a piece of a face is the face: both parts where they were, on the very same frames. A
// flat facet's is no other's, so of one that is gone nothing is told: the mate is kept as it was,
// marked as an old name in the assembly's file too, and finds nothing, though that name is another
// facet's now.
TEST(AssemblyDocument, AnOldMateOnAHolesWallIsOnTheWall) {
    const TempFolder folder("wall");
    Document plate;
    plate.setType(DocumentType::Part);
    auto block = PrimitiveFeature::makeBox(40.0, 20.0, 5.0);
    block->restoreFeatureID("plate");
    plate.featureTree().addFeature(std::move(block));
    auto drill = PrimitiveFeature::makeCylinder(3.0, 10.0);
    drill->restoreFeatureID("drill");
    ASSERT_TRUE(drill->setParameter("segments", 8));
    ASSERT_TRUE(drill->setVector("basePoint", Vec3(10, 10, -1)));
    drill->setOperation(BodyOperation::Cut);
    plate.featureTree().addFeature(std::move(drill));
    const std::string part = folder.file("plate.hzpart");

    for (const int version : {31, 32}) {
        SCOPED_TRACE(version);
        writeAsFormat(hz::io::NativeFormat::documentToJson(plate, false), part, version);
        const std::string path = folder.file("old" + std::to_string(version) + ".hzasm");
        writeMated(path, part, "drill/side/facet:2", "drill/side/facet:5", version);
        DocumentManager documents;
        readNatively(documents);
        const auto assembly = documents.openAssembly(path);
        ASSERT_NE(assembly, nullptr);
        EXPECT_TRUE(assembly->unresolvedMates().empty()) << joined(assembly->unresolvedMates());
        const auto& mate = assembly->mates().front();
        EXPECT_EQ(mate.a.faceId.tag(), "drill/side");
        EXPECT_EQ(mate.a.named, hz::doc::NameAge::Now);
        const auto wall = hz::model::MateGeometry::findFace(*assembly->components().front().solid(),
                                                            mate.a.faceId);
        ASSERT_NE(wall, nullptr);
        const auto frame = hz::model::MateGeometry::frameForFace(*wall);
        ASSERT_TRUE(frame.has_value());
        EXPECT_EQ(frame->kind, hz::model::MateFrameKind::Cylindrical);
        EXPECT_NEAR(frame->radius, 3.0, 1e-9);
        EXPECT_NEAR(frame->origin.x, 10.0, 1e-9);
        EXPECT_NEAR(frame->origin.y, 10.0, 1e-9);
        std::string why;
        EXPECT_TRUE(AssemblyMates::gather(*assembly, &why).has_value()) << why;

        // A piece of the top, whole again, and of its edge; saved then, by its name now.
        writeMated(path, part, "plate/top/piece:1", "plate/bottom/piece:0", version);
        DocumentManager later;
        readNatively(later);
        const auto second = later.openAssembly(path);
        ASSERT_NE(second, nullptr);
        EXPECT_TRUE(second->unresolvedMates().empty()) << joined(second->unresolvedMates());
        EXPECT_EQ(second->mates().front().a.faceId.tag(), "plate/top");
        EXPECT_EQ(second->mates().front().b.faceId.tag(), "plate/bottom");
        EXPECT_EQ(hz::io::NativeFormat::assemblyToJson(*second, path).find("formerName"),
                  std::string::npos);
    }

    // A seam of the wall is a number of no one's now: kept, and nothing found by it.
    writeAsFormat(hz::io::NativeFormat::documentToJson(plate, false), part, 32);
    const std::string path = folder.file("lost.hzasm");
    AssemblyDocument lost;
    ComponentInstance comp;
    comp.name = "plate";
    comp.partPath = part;
    const uint64_t one = lost.addComponent(comp);
    comp.transform = Mat4::translation(Vec3(0, 0, 9));
    const uint64_t two = lost.addComponent(comp);
    Mate mate;
    mate.type = MateType::Coincident;
    mate.a = {one, hz::topo::TopologyID::fromTag("drill/side/seam:1")};
    mate.a.kind = hz::doc::ReferenceKind::Edge;
    mate.b = {two, hz::topo::TopologyID::fromTag("plate/top")};
    const uint64_t id = lost.addMate(mate);
    writeAsFormat(hz::io::NativeFormat::assemblyToJson(lost, path), path, 32);
    DocumentManager documents;
    readNatively(documents);
    const auto assembly = documents.openAssembly(path);
    ASSERT_NE(assembly, nullptr);
    EXPECT_EQ(assembly->unresolvedMates(),
              std::vector<std::string>{"mate " + std::to_string(id) +
                                       " references geometry that could not be resolved"});
    EXPECT_EQ(assembly->mates().front().a.faceId.tag(), "drill/side/seam:1");
    EXPECT_FALSE(assembly->readInPart());
    // Saved so, and opened again, by this format: an old name still.
    ASSERT_TRUE(hz::io::NativeFormat::saveAssembly(path, *assembly));
    DocumentManager again;
    readNatively(again);
    const auto reopened = again.openAssembly(path);
    ASSERT_NE(reopened, nullptr);
    EXPECT_FALSE(reopened->migrated());
    EXPECT_EQ(reopened->mates().front().a.named, hz::doc::NameAge::BeforeBooleans);
    EXPECT_EQ(reopened->mates().front().b.named, hz::doc::NameAge::Now)
        << "a whole face's was its name";
    std::string why;
    EXPECT_FALSE(AssemblyMates::gather(*reopened, &why).has_value());
}

// Format 34: an assembly of 33 keeps the faces and edges of its parts' fillets by names of when
// those were made on facets. A mate on one flat of a fillet is on the fillet, with its axis and
// radius; one on a chord of its end finds nothing, and is kept as a name of 33, not of 32; and an
// assembly of 33 that kept a name of 32 still keeps it as that.
TEST(AssemblyDocument, AnOldMateOnAFlatOfAFilletIsOnTheFillet) {
    using hz::doc::NameAge;
    const TempFolder folder("rounded");
    Document plate;
    plate.setType(DocumentType::Part);
    auto block = PrimitiveFeature::makeBox(40.0, 20.0, 5.0);
    block->restoreFeatureID("plate");
    plate.featureTree().addFeature(std::move(block));
    auto round = std::make_unique<hz::doc::FilletFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("plate/edge:front|right")},
        3.0);
    round->restoreFeatureID("round");
    plate.featureTree().addFeature(std::move(round));
    const std::string part = folder.file("plate.hzpart");
    writeAsFormat(hz::io::NativeFormat::documentToJson(plate, false), part, 33);

    const std::string fillet = "round/fillet/plate/edge:front|right";
    const std::string path = folder.file("old.hzasm");
    writeMated(path, part, fillet + "/facet:2", fillet + "/facet:0", 33);
    DocumentManager documents;
    readNatively(documents);
    const auto assembly = documents.openAssembly(path);
    ASSERT_NE(assembly, nullptr);
    EXPECT_TRUE(assembly->migrated());
    EXPECT_TRUE(assembly->unresolvedMates().empty()) << joined(assembly->unresolvedMates());
    const auto& mate = assembly->mates().front();
    EXPECT_EQ(mate.a.faceId.tag(), fillet);
    EXPECT_EQ(mate.b.faceId.tag(), fillet);
    EXPECT_EQ(mate.a.named, NameAge::Now);
    const auto face =
        hz::model::MateGeometry::findFace(*assembly->components().front().solid(), mate.a.faceId);
    ASSERT_NE(face, nullptr);
    const auto frame = hz::model::MateGeometry::frameForFace(*face);
    ASSERT_TRUE(frame.has_value());
    EXPECT_EQ(frame->kind, hz::model::MateFrameKind::Cylindrical);
    EXPECT_NEAR(frame->radius, 3.0, 1e-9);
    EXPECT_NEAR(frame->origin.x, 37.0, 1e-9);
    EXPECT_NEAR(frame->origin.y, 3.0, 1e-9);

    AssemblyDocument lost;
    ComponentInstance comp;
    comp.name = "plate";
    comp.partPath = part;
    const uint64_t one = lost.addComponent(comp);
    comp.transform = Mat4::translation(Vec3(0, 0, 9));
    const uint64_t two = lost.addComponent(comp);
    Mate chords;
    chords.type = MateType::Coincident;
    chords.a = {one, hz::topo::TopologyID::fromTag("edge:plate/bottom|" + fillet + "/chord:1")};
    chords.a.kind = hz::doc::ReferenceKind::Edge;
    chords.b = chords.a;
    chords.b.componentId = two;
    chords.b.named = NameAge::BeforeBooleans;
    lost.addMate(chords);
    writeAsFormat(hz::io::NativeFormat::assemblyToJson(lost, path), path, 33);
    for (const bool saved : {false, true}) {
        SCOPED_TRACE(saved ? "saved again" : "as it was");
        DocumentManager again;
        readNatively(again);
        const auto opened = again.openAssembly(path);
        ASSERT_NE(opened, nullptr);
        EXPECT_EQ(opened->migrated(), !saved);
        EXPECT_EQ(opened->mates().front().a.named, NameAge::BeforeBlends);
        EXPECT_EQ(opened->mates().front().b.named, NameAge::BeforeBooleans);
        std::string why;
        EXPECT_FALSE(AssemblyMates::gather(*opened, &why).has_value());
        ASSERT_TRUE(hz::io::NativeFormat::saveAssembly(path, *opened));
    }
}

// Format 35: an assembly of 34 keeps the faces of its parts' shells by names of when those were
// made on facets. A mate on one flat of a hollow's wall is on the wall, with its axis and radius.
TEST(AssemblyDocument, AnOldMateOnAFlatOfAHollowIsOnItsWall) {
    using hz::doc::NameAge;
    const TempFolder folder("hollow");
    Document cup;
    cup.setType(DocumentType::Part);
    auto rod = PrimitiveFeature::makeCylinder(5.0, 10.0);
    rod->restoreFeatureID("rod");
    ASSERT_TRUE(rod->setParameter("segments", 8));
    cup.featureTree().addFeature(std::move(rod));
    auto shell = std::make_unique<hz::doc::ShellFeature>(
        1.0, std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("rod/top")});
    shell->restoreFeatureID("shell");
    cup.featureTree().addFeature(std::move(shell));
    const std::string part = folder.file("cup.hzpart");
    writeAsFormat(hz::io::NativeFormat::documentToJson(cup, false), part, 34);

    const std::string wall = "shell/inner:rod/side";
    const std::string path = folder.file("old.hzasm");
    writeMated(path, part, wall + "/facet:2", wall + "/facet:0", 34);
    DocumentManager documents;
    readNatively(documents);
    const auto assembly = documents.openAssembly(path);
    ASSERT_NE(assembly, nullptr);
    EXPECT_TRUE(assembly->migrated());
    EXPECT_TRUE(assembly->unresolvedMates().empty()) << joined(assembly->unresolvedMates());
    const auto& mate = assembly->mates().front();
    EXPECT_EQ(mate.a.faceId.tag(), wall);
    EXPECT_EQ(mate.b.faceId.tag(), wall);
    EXPECT_EQ(mate.a.named, NameAge::Now);
    const auto face =
        hz::model::MateGeometry::findFace(*assembly->components().front().solid(), mate.a.faceId);
    ASSERT_NE(face, nullptr);
    const auto frame = hz::model::MateGeometry::frameForFace(*face);
    ASSERT_TRUE(frame.has_value());
    EXPECT_EQ(frame->kind, hz::model::MateFrameKind::Cylindrical);
    EXPECT_NEAR(frame->radius, 4.0, 1e-9);
}

// The solid an assembly is drawn from has its parts' names after each component's `c<id>/`: a face
// flush with another that took it in goes by both names there too, and so does an edge of it.
TEST(AssemblyDocument, AFlushFaceIsFoundByEitherNameInAnAssembly) {
    auto part = std::make_shared<Document>();
    part->setType(DocumentType::Part);
    for (const double x : {0.0, 10.0}) {
        auto box = PrimitiveFeature::makeBox(10.0, 10.0, 10.0);
        box->restoreFeatureID(x == 0.0 ? "one" : "two");
        ASSERT_TRUE(box->setVector("basePoint", Vec3(x, 0, 0)));
        if (x != 0.0) box->setOperation(BodyOperation::Join);
        part->featureTree().addFeature(std::move(box));
    }
    ASSERT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
    AssemblyDocument assembly;
    std::vector<std::string> prefixes;
    for (const double x : {0.0, 50.0}) {
        ComponentInstance comp;
        comp.name = "bar";
        comp.resolvedPart = part;
        comp.state = ComponentState::Resolved;
        comp.transform = Mat4::translation(Vec3(x, 0, 0));
        prefixes.push_back(AssemblyDocument::namePrefix(assembly.addComponent(comp)));
    }
    const auto drawn = assembly.drawingSolid([](const ComponentInstance& c) { return c.solid(); });
    ASSERT_NE(drawn, nullptr);
    for (const std::string& prefix : prefixes) {
        SCOPED_TRACE(prefix);
        const auto* top = hz::model::findFace(*drawn, prefix + "one/top");
        ASSERT_NE(top, nullptr);
        EXPECT_EQ(hz::model::findFace(*drawn, prefix + "two/top"), top);
        const auto rail = hz::model::findEdges(*drawn, prefix + "one/edge:front|top");
        ASSERT_EQ(rail.size(), 1u);
        EXPECT_EQ(hz::model::findEdges(*drawn, prefix + "two/edge:front|top"), rail);
    }
    EXPECT_NE(hz::model::findFace(*drawn, prefixes[0] + "two/top"),
              hz::model::findFace(*drawn, prefixes[1] + "two/top"));
    EXPECT_TRUE(hz::model::findEdges(*drawn, "c99/two/edge:front|top").empty());
}

// Ruling 54 (the re-review's m4): what a component's part left out when it was read for an
// assembly is said when an assembly opens (DocumentManager::componentsLeftOut). Saved again at
// format 33 in the same session, the part's file carries its mesh, which the next resolve reads
// without reading the part: it has nothing left out, and an assembly opened then says nothing of
// it, not the lines of the earlier read.
TEST(AssemblyDocument, APartReadFromItsCacheKeepsNoLinesOfAnEarlierRead) {
    const TempFolder folder("cache");
    const std::string part = folder.file("block.hzpart");
    std::ofstream(part) << "{}";  // a file, for its time; the loaders below stand for its contents
    const std::string line =
        "feature 2 (Fillet): its reference to e, an edge it rounds, is not carried over (named "
        "the old way)";
    bool cached = false;  // the file as saved again: its mesh in it
    DocumentManager documents;
    documents.setPartLoader([&line](const std::string&, Document& read) {
        read.setType(DocumentType::Part);
        read.featureTree().addFeature(PrimitiveFeature::makeBox(1.0, 2.0, 3.0));
        read.setLeftOut({line});
        return true;
    });
    documents.setMeshLoader([&cached](const std::string&) -> std::shared_ptr<hz::geo::MeshData> {
        if (!cached) return nullptr;
        return std::make_shared<hz::geo::MeshData>();
    });
    const auto placing = [&part] {
        AssemblyDocument assembly;
        ComponentInstance comp;
        comp.name = "block";
        comp.partPath = part;
        assembly.addComponent(comp);
        return assembly;
    };

    AssemblyDocument first = placing();
    ASSERT_TRUE(
        documents.resolveComponent(first.components().front(), ComponentState::Lightweight));
    EXPECT_EQ(documents.componentsLeftOut(first),
              std::vector<std::string>{"component 'block' (block.hzpart): " + line});

    cached = true;
    std::filesystem::last_write_time(
        part, std::filesystem::last_write_time(part) + std::chrono::seconds(2));
    AssemblyDocument later = placing();
    ASSERT_TRUE(
        documents.resolveComponent(later.components().front(), ComponentState::Lightweight));
    EXPECT_TRUE(documents.componentsLeftOut(later).empty())
        << "its mesh read from its file, nothing of the part read";
}
