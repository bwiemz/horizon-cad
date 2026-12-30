// An import with a face that cannot be read exactly is flat faces throughout (stage 7, Task 13):
// exact ones, that a part cuts, copies, measures, mates and writes as it does any other.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "BodyInFacets.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/AssemblyStepExport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::doc::ExactNoteKind;
using hz::doc::ImportedBodyFeature;
using hz::doc::PatternFeature;
using hz::doc::PrimitiveFeature;
using hz::io::ImportReport;
using hz::io::StepFormat;
using hz::math::kPi;
using hz::math::Vec3;
using hz::topo::Solid;

double volumeOf(const Solid& solid) {
    const auto measured = hz::model::MassPropertiesCalculator::compute(solid);
    EXPECT_TRUE(measured.valid) << measured.problem;
    return measured.volume;
}

/// What a prism of @p sides sides, its corners on a circle of radius 1, 2 high, encloses.
double prismOf(int sides) {
    return sides * std::sin(2.0 * kPi / sides);
}

/// How many of @p solid's faces have a name that begins with @p start.
int facesNamed(const Solid& solid, const std::string& start) {
    int count = 0;
    for (const auto& face : solid.faces()) {
        if (face.alive && face.topoId.tag().rfind(start, 0) == 0) ++count;
    }
    return count;
}

/// @p feature, `imported_1`.
std::unique_ptr<ImportedBodyFeature> named(std::unique_ptr<ImportedBodyFeature> feature) {
    if (feature) feature->restoreFeatureID("imported_1");
    return feature;
}

/// Makes @p part one of that cylinder (hz::in_facets), imported.
void addCylinder(Document& part) {
    part.setType(hz::doc::DocumentType::Part);
    auto cylinder = named(hz::in_facets::importedCylinder());
    ASSERT_NE(cylinder, nullptr);
    part.featureTree().addFeature(std::move(cylinder));
}

/// @p part's exact solid, built, clean and every face of it exact.
const Solid* built(Document& part) {
    EXPECT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const Solid* exact = part.exactSolid();
    EXPECT_NE(exact, nullptr) << part.exactNote();
    if (exact == nullptr) return nullptr;
    EXPECT_TRUE(hz::topo::hasExactFaces(*exact));
    for (const auto& issue : hz::topo::validateExact(*exact, hz::topo::exactTolerance(*exact))) {
        ADD_FAILURE() << issue.detail;
    }
    return exact;
}

}  // namespace

// The import says how it came in, and why.
TEST(FlatImports, TheReportSaysThatAndWhy) {
    ImportReport report;
    const auto solids = StepFormat::fromString(hz::in_facets::cylinderOffItsRims(), &report);
    ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
    EXPECT_TRUE(report.skipped.empty()) << report.skipped.front();
    ASSERT_EQ(report.approximated.size(), 1u);
    const std::string& said = report.approximated.front();
    EXPECT_EQ(said.rfind("solid 1: in ", 0), 0u) << said;
    EXPECT_NE(said.find(" flat faces, since it could not be made exact: "), std::string::npos)
        << said;
    EXPECT_NE(said.find("beyond the limit"), std::string::npos) << said;
}

// A part of it is a prism, exactly: its side in facets, by the names they had, each of which knows
// the cylinder it stands for; and the part says that it is not what its file has.
TEST(FlatImports, APartOfOneIsFlatFacesExactly) {
    Document part;
    ASSERT_NO_FATAL_FAILURE(addCylinder(part));
    const Solid* exact = built(part);
    ASSERT_NE(exact, nullptr);
    const int sides = facesNamed(*exact, "imported_1/face:0/facet:");
    EXPECT_GE(sides, 12);
    EXPECT_EQ(static_cast<int>(exact->faceCount()), sides + 2);
    EXPECT_NEAR(volumeOf(*exact), prismOf(sides), 1e-9);
    for (const auto& face : exact->faces()) {
        EXPECT_EQ(face.exactSurface->kind(), hz::geo::SurfaceKind::Plane);
    }
    EXPECT_EQ(part.exactNoteKind(), ExactNoteKind::ImportedInFlatFaces);
    EXPECT_NE(part.exactNote().find("off.step"), std::string::npos) << part.exactNote();
    // Its facets are its faces: by the same names, on the same corners.
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_EQ(part.solid()->faceCount(), exact->faceCount());
    std::set<std::string> flat, facets;
    for (const auto& face : exact->faces()) flat.insert(face.topoId.tag());
    for (const auto& face : part.solid()->faces()) facets.insert(face.topoId.tag());
    EXPECT_EQ(flat, facets);
    EXPECT_NEAR(hz::topo::signedVolume(*part.solid()), prismOf(sides), 1e-9);
}

// Cut, copied and mirrored, it is measured to the closed form.
TEST(FlatImports, OneIsCutAndCopiedAsAnyOther) {
    Document part;
    ASSERT_NO_FATAL_FAILURE(addCylinder(part));
    const Solid* exact = built(part);
    ASSERT_NE(exact, nullptr);
    const int sides = facesNamed(*exact, "imported_1/face:0/facet:");

    auto drill = PrimitiveFeature::makeCylinder(0.5, 4.0);
    drill->restoreFeatureID("drill");
    drill->setVector("basePoint", Vec3(0, 0, -1));
    drill->setOperation(BodyOperation::Cut);
    part.featureTree().addFeature(std::move(drill));
    exact = built(part);
    ASSERT_NE(exact, nullptr);
    const double drilled = prismOf(sides) - 0.25 * kPi * 2.0;
    EXPECT_NEAR(volumeOf(*exact), drilled, 1e-9);
    EXPECT_EQ(facesNamed(*exact, "drill/side"), 1) << "round";
    EXPECT_EQ(part.exactNoteKind(), ExactNoteKind::ImportedInFlatFaces);

    auto pattern = PatternFeature::makeLinear(Vec3(1, 0, 0), 5.0, 3);
    pattern->restoreFeatureID("row");
    part.featureTree().addFeature(std::move(pattern));
    exact = built(part);
    ASSERT_NE(exact, nullptr);
    EXPECT_NEAR(volumeOf(*exact), 3.0 * drilled, 1e-9);
    int round = 0;
    for (const auto& face : exact->faces()) round += face.analyticSurface ? 1 : 0;
    EXPECT_EQ(round, 3 * sides) << "each of each copy knows the cylinder it stands for";
}

// A mate, a dimension or a sketch asks a facet for the round face it stands for, as before: it is
// on the cylinder's axis, and no plane to draw on. Cut, it is still.
TEST(FlatImports, AFlatFaceIsMatedAsTheRoundOneItStandsFor) {
    Document part;
    ASSERT_NO_FATAL_FAILURE(addCylinder(part));
    for (const bool cut : {false, true}) {
        SCOPED_TRACE(cut);
        if (cut) {
            auto block = PrimitiveFeature::makeBox(4.0, 4.0, 1.0);
            block->setVector("basePoint", Vec3(-2, -2, 1));
            block->setOperation(BodyOperation::Cut);
            part.featureTree().addFeature(std::move(block));
        }
        const Solid* exact = built(part);
        ASSERT_NE(exact, nullptr);
        const auto* facet = hz::model::findFace(*exact, "imported_1/face:0/facet:3");
        ASSERT_NE(facet, nullptr);
        const auto side = hz::model::MateGeometry::frameForFace(*facet);
        ASSERT_TRUE(side);
        EXPECT_EQ(side->kind, hz::model::MateFrameKind::Cylindrical);
        EXPECT_NEAR(side->radius, 1.01, 1e-9);
        EXPECT_NEAR(std::abs(side->direction.z), 1.0, 1e-12);
        EXPECT_NEAR(std::hypot(side->origin.x, side->origin.y), 0.0, 1e-9);
        EXPECT_FALSE(hz::model::planeOf(*facet, 1.0)) << "it is no flat face of the part's design";
        // Its rim, of chords, is the circle through them.
        for (const auto& edge : exact->edges()) {
            if (edge.analyticCurve == nullptr) continue;
            const auto rim = hz::model::MateGeometry::frameForEdge(
                *exact, hz::model::wholeFaceName(hz::model::logicalEdge(edge.topoId.tag())));
            ASSERT_TRUE(rim) << edge.topoId.tag();
            EXPECT_EQ(rim->kind, hz::model::MateFrameKind::Circle) << edge.topoId.tag();
            EXPECT_NEAR(rim->radius, 1.0, 1e-9) << edge.topoId.tag();
        }
    }
}

// Beside another in an assembly, what the two share is what the closed form says.
TEST(FlatImports, WhatOneSharesWithAnotherIsMeasured) {
    hz::doc::DocumentManager documents;
    documents.setPartLoader([&](const std::string& path, Document& part) {
        part.setType(hz::doc::DocumentType::Part);
        if (path.find("round") != std::string::npos) {
            auto ball = PrimitiveFeature::makeCylinder(0.5, 10.0);
            part.featureTree().addFeature(std::move(ball));
        } else {
            addCylinder(part);
        }
        return true;
    });
    hz::doc::AssemblyDocument assembly;
    std::vector<std::uint64_t> ids;
    for (const char* name : {"flat", "round"}) {
        hz::doc::ComponentInstance component;
        component.name = name;
        component.partPath = std::string("/parts/") + name + ".hzpart";
        ids.push_back(assembly.addComponent(component));
        ASSERT_TRUE(documents.resolveComponent(*assembly.component(ids.back()),
                                               hz::doc::ComponentState::Resolved));
    }
    const auto& flat = assembly.component(ids[0])->resolvedPart;
    ASSERT_NE(flat, nullptr);
    ASSERT_NE(flat->exactSolid(), nullptr) << flat->exactNote();
    const int sides = facesNamed(*flat->exactSolid(), "imported_1/face:0/facet:");
    auto report = assembly.findInterference();
    ASSERT_EQ(report.pairs.size(), 1u);
    EXPECT_TRUE(report.pairs[0].volumeResolved) << report.pairs[0].problem;
    EXPECT_NEAR(report.pairs[0].volume, 0.25 * kPi * 2.0, 1e-9) << "all of the pin in it";
    // Beside its flat by a thousandth of a millimetre, and into it by five, where the sliver they
    // share is narrower than the flat.
    double flatAt = 0.0;  // how far the first is from the axis
    double at = 0.0;      // and which way it faces
    for (const auto& face : flat->exactSolid()->faces()) {
        if (face.topoId.tag() != "imported_1/face:0/facet:0") continue;
        Vec3 out = face.exactSurface->normal(0, 0);
        if (face.reversed) out = out * -1.0;
        at = std::atan2(out.y, out.x);
        flatAt = out.dot(face.exactSurface->evaluate(0, 0));
    }
    EXPECT_NEAR(flatAt, std::cos(kPi / sides), 1e-6);
    for (const double off : {1e-3, -5e-3}) {
        const double reach = flatAt + 0.5 + off;
        assembly.component(ids[1])->transform =
            hz::math::Mat4::translation(Vec3(reach * std::cos(at), reach * std::sin(at), 0.0));
        report = assembly.findInterference();
        ASSERT_EQ(report.pairs.size(), off < 0.0 ? 1u : 0u) << off;
        if (off > 0.0) continue;
        const double across = std::acos(1.0 + 2.0 * off);  // of the pin's circle, half the arc
        const double sliver = 0.25 * (across - std::sin(across) * std::cos(across)) * 2.0;
        EXPECT_NEAR(report.pairs[0].volume, sliver, 1e-9);
    }
}

// Written as a STEP file, by itself or in an assembly, it is planes, and reads back exactly.
TEST(FlatImports, OneIsWrittenAsPlanesThatReadBackExactly) {
    Document part;
    ASSERT_NO_FATAL_FAILURE(addCylinder(part));
    const Solid* exact = built(part);
    ASSERT_NE(exact, nullptr);
    const std::string text = StepFormat::toString({exact});
    EXPECT_EQ(text.find("CYLINDRICAL_SURFACE"), std::string::npos);
    EXPECT_EQ(text.find("B_SPLINE"), std::string::npos);
    ImportReport report;
    const auto again = StepFormat::fromString(text, &report);
    ASSERT_EQ(again.size(), 1u) << StepFormat::lastError();
    EXPECT_TRUE(report.approximated.empty()) << report.approximated.front();
    EXPECT_TRUE(hz::topo::hasExactFaces(*again.front()));
    EXPECT_EQ(again.front()->faceCount(), exact->faceCount());
    EXPECT_NEAR(volumeOf(*again.front()), volumeOf(*exact), 1e-9);
}

// Saved in its part's file and opened, it is what it was, by the same names; and so is one whose
// corner is off its faces, cut, where the cut goes through the face that is divided for it.
TEST(FlatImports, APartOfOneOpensAsItWasSaved) {
    for (const bool boxed : {false, true}) {
        SCOPED_TRACE(boxed);
        Document part;
        if (boxed) {
            part.setType(hz::doc::DocumentType::Part);
            part.featureTree().addFeature(named(hz::in_facets::importedFlat()));
            auto block = PrimitiveFeature::makeBox(3.0, 3.0, 30.0);
            block->setVector("basePoint", Vec3(2, 4, -5));
            block->setOperation(BodyOperation::Cut);
            part.featureTree().addFeature(std::move(block));
        } else {
            ASSERT_NO_FATAL_FAILURE(addCylinder(part));
        }
        const Solid* exact = built(part);
        ASSERT_NE(exact, nullptr);
        Document opened;
        std::string error;
        ImportReport report;
        ASSERT_TRUE(hz::io::NativeFormat::documentFromJson(
            hz::io::NativeFormat::documentToJson(part, false), opened, &error, &report))
            << error;
        const Solid* again = built(opened);
        ASSERT_NE(again, nullptr);
        const auto namesOf = [](const Solid& solid) {
            std::set<std::string> names;
            for (const auto& face : solid.faces()) names.insert(face.topoId.tag());
            for (const auto& edge : solid.edges()) names.insert(edge.topoId.tag());
            return names;
        };
        EXPECT_EQ(namesOf(*again), namesOf(*exact));
        EXPECT_NEAR(volumeOf(*again), volumeOf(*exact), 1e-9);
        EXPECT_EQ(opened.exactNoteKind(), ExactNoteKind::ImportedInFlatFaces);
        EXPECT_NE(opened.exactNote().find(boxed ? "old.step" : "beyond the limit"),
                  std::string::npos)
            << opened.exactNote();
    }
}

// Its flat faces are made once and kept, by the names it has: renamed, it is made again.
TEST(FlatImports, ARenamedOneIsNamedAnew) {
    const auto body = hz::in_facets::importedFlat();
    ASSERT_NE(body, nullptr);
    for (const std::string id : {"one", "one", "two"}) {
        body->restoreFeatureID(id);
        const auto exact = body->exactBody();
        const auto facets = body->execute(nullptr);
        ASSERT_NE(exact, nullptr);
        ASSERT_NE(facets, nullptr);
        EXPECT_EQ(exact->faceCount(), 7u);
        EXPECT_EQ(facesNamed(*exact, id + "/face:"), 7);
        EXPECT_EQ(facesNamed(*facets, id + "/face:"), 7);
    }
}

// An edge may stand off its face by a hundredth of the body's size: here, of 2 by 2 by 2, by
// 0.0346. Further off, its surface and its edges describe two bodies, and it is left out.
TEST(FlatImports, HowFarOffItsFaceAnEdgeMayStand) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    ImportReport report;
    const auto near = StepFormat::fromString(hz::step_text::bandCylinder("1.034"), &report, nullptr,
                                             inMillimetres);
    ASSERT_EQ(near.size(), 1u) << StepFormat::lastError();
    ASSERT_EQ(report.approximated.size(), 1u);
    EXPECT_NE(report.approximated.front().find("its curve stands 0.034 off"), std::string::npos)
        << report.approximated.front();
    EXPECT_TRUE(StepFormat::fromString(hz::step_text::bandCylinder("1.035"), nullptr, nullptr,
                                       inMillimetres)
                    .empty());
    EXPECT_NE(StepFormat::lastError().find("nor in flat faces: a round face of it cannot be cut"),
              std::string::npos)
        << StepFormat::lastError();
}

// What no flat faces bound where the file has them is left out, with both reasons: a side whose
// surface is far off its edges, and one whose edges cross.
TEST(FlatImports, WhatCannotBeFlatEitherIsLeftOutWithWhy) {
    const std::string crossed = hz::in_facets::boxFileWith("(7.,11.,13.)", "(-3.,5.,13.)");
    for (const auto& [text, why] :
         {std::pair{
              hz::in_facets::boxFileWithAStraySide(),
              std::string("; nor in flat faces: a round face of it cannot be cut where it is")},
          std::pair{crossed, std::string("; nor in flat faces: face ")}}) {
        SCOPED_TRACE(why);
        EXPECT_TRUE(StepFormat::fromString(text).empty());
        EXPECT_NE(StepFormat::lastError().find(why), std::string::npos) << StepFormat::lastError();
    }
}
