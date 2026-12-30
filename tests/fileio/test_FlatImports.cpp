// An import with a face that cannot be read exactly is flat faces throughout (stage 7, Task 13):
// exact ones, that a part cuts, copies, measures, mates and writes as it does any other.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../InFacets.h"
#include "../Solids.h"
#include "BodyInFacets.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/AssemblyStepExport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::doc::ImportedBodyFeature;
using hz::doc::PartNoteKind;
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
    const Solid* exact = part.solid();
    EXPECT_NE(exact, nullptr) << part.partNote();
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
    EXPECT_EQ(part.partNoteKind(), PartNoteKind::ImportedInFlatFaces);
    EXPECT_NE(part.partNote().find("off.step"), std::string::npos) << part.partNote();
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
    EXPECT_EQ(part.partNoteKind(), PartNoteKind::ImportedInFlatFaces);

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
        EXPECT_FALSE(hz::model::planeOf(*facet)) << "it is no flat face of the part's design";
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
    ASSERT_NE(flat->solid(), nullptr) << flat->partNote();
    const int sides = facesNamed(*flat->solid(), "imported_1/face:0/facet:");
    auto report = assembly.findInterference();
    ASSERT_EQ(report.pairs.size(), 1u);
    EXPECT_TRUE(report.pairs[0].volumeResolved) << report.pairs[0].problem;
    EXPECT_NEAR(report.pairs[0].volume, 0.25 * kPi * 2.0, 1e-9) << "all of the pin in it";
    // Beside its flat by a thousandth of a millimetre, and into it by five, where the sliver they
    // share is narrower than the flat.
    double flatAt = 0.0;  // how far the first is from the axis
    double at = 0.0;      // and which way it faces
    for (const auto& face : flat->solid()->faces()) {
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
        EXPECT_EQ(opened.partNoteKind(), PartNoteKind::ImportedInFlatFaces);
        EXPECT_NE(opened.partNote().find(boxed ? "old.step" : "beyond the limit"),
                  std::string::npos)
            << opened.partNote();
    }
}

// Its flat faces are made once and kept, by the names it has: renamed, it is made again.
TEST(FlatImports, ARenamedOneIsNamedAnew) {
    const auto body = hz::in_facets::importedFlat();
    ASSERT_NE(body, nullptr);
    for (const std::string id : {"one", "one", "two"}) {
        body->restoreFeatureID(id);
        const auto exact = body->body({});
        ASSERT_NE(exact, nullptr);
        EXPECT_EQ(exact->faceCount(), 7u);
        EXPECT_EQ(facesNamed(*exact, id + "/face:"), 7);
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

// So may a corner off the plane of a flat face, or off the end of an edge's curve; further off it
// has no say in where the body is.
TEST(FlatImports, HowFarACornerMayStandOff) {
    const auto read = [](const std::string& corner) {
        return StepFormat::fromString(hz::in_facets::boxFileWith("(7.,11.,13.)", corner));
    };
    EXPECT_EQ(read("(7.,11.,13.18)").size(), 1u) << StepFormat::lastError();
    for (const std::string corner : {"(7.,11.,13.2)", "(7.,11.,25.)", "(7.,11.,5.)"}) {
        SCOPED_TRACE(corner);
        EXPECT_TRUE(read(corner).empty());
        EXPECT_NE(StepFormat::lastError().find(" (a hundredth of its size)"), std::string::npos)
            << StepFormat::lastError();
    }

    // A cylinder whose top and its rim are 18 above the corner on it.
    std::string text = hz::step_text::externalStyleCylinder();
    const std::string top = "#8 = CARTESIAN_POINT('',(0.,0.,2.));";
    ASSERT_NE(text.find(top), std::string::npos);
    text.replace(text.find(top), top.size(), "#8 = CARTESIAN_POINT('',(0.,0.,20.));");
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    EXPECT_TRUE(StepFormat::fromString(text, nullptr, nullptr, inMillimetres).empty());
    EXPECT_NE(StepFormat::lastError().find("nor in flat faces: an edge of it ends 18 from its"),
              std::string::npos)
        << StepFormat::lastError();
}

namespace {

/// A closed tin of radius 1000 and height 3000, its wall 4 thick, @p turned between the seams of
/// its wall's two faces, written as a STEP file with a bottom 6 off its edges.
std::string tinsFile(double turned) {
    const auto round = [](double radius, double from, double to, double at, const char* name) {
        auto solid = hz::model::exact::makeCylinder(
            hz::geo::Frame::fromAxis({0, 0, from}, {0, 0, 1}, {std::cos(at), std::sin(at), 0}),
            radius, to - from);
        hz::model::scopeToFeature(*solid, name);
        hz::model::nameEdgesLogically(*solid);
        return solid;
    };
    const auto made = hz::model::exact::combine(*round(1000, 0, 3000, 0, "out"),
                                                *round(996, 4, 2996, turned, "in"),
                                                hz::model::BooleanType::Subtract);
    EXPECT_EQ(made.bodies.size(), 1u) << made.reason;
    if (made.bodies.size() != 1) return {};
    return hz::in_facets::withPlaneMoved(StepFormat::toString({made.bodies.front().get()}),
                                         {0, 0, 1}, 6.0);
}

}  // namespace

// Flat faces are cut as fine as the body needs: a thin wall's two sides, their seams apart, go
// through each other where each is cut in 32. (They were, and a hole through it was made of two
// bodies that shared what they enclosed.)
TEST(FlatImports, AThinWallIsCutFineEnoughToHoldApart) {
    for (const auto& [turned, sides] : {std::pair{0.0, 32}, {0.098, 64}}) {
        SCOPED_TRACE(turned);
        auto solids = StepFormat::fromString(tinsFile(turned));
        ASSERT_EQ(solids.size(), 1u) << StepFormat::lastError();
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(named(std::make_unique<ImportedBodyFeature>(
            std::shared_ptr<const Solid>(std::move(solids.front())), "tin.step")));
        const auto prism = [sides = sides](double radius) {
            return 0.5 * radius * radius * prismOf(sides);
        };
        const double whole = prism(1000) * 3000 - prism(996) * 2992;
        const Solid* exact = built(part);
        ASSERT_NE(exact, nullptr);
        EXPECT_NEAR(volumeOf(*exact), whole, 1e-9 * whole);
        EXPECT_EQ(hz::topo::GeometryValidator::check(*exact, 1e-6).crossingFaces, 0);
        auto window = PrimitiveFeature::makeBox(400, 200, 200);
        window->setVector("basePoint", Vec3(800, -103, 1000));
        window->setOperation(BodyOperation::Cut);
        part.featureTree().addFeature(std::move(window));
        exact = built(part);
        ASSERT_NE(exact, nullptr);
        // About 4 thick, and 200 square.
        EXPECT_NEAR(volumeOf(*exact), whole - 200 * 200 * 4.0, 200 * 200 * 0.1);
        EXPECT_EQ(hz::topo::GeometryValidator::check(*exact, 1e-6).crossingFaces, 0);
    }
}

// A body whose file has a shell inside out, among others that are not, is as large as they are.
TEST(FlatImports, AShellThatIsInsideOutIsTurned) {
    const auto text = [] {
        const auto box = hz::model::exact::makeBlock({0, 0, 0}, {10, 10, 10});
        const auto other = hz::model::exact::makeBlock({50, 0, 0}, {58, 8, 8});
        hz::topo::Solid both;
        hz::model::Pattern::append(both, *box, hz::math::Mat4::identity());
        hz::model::Pattern::append(both, *other, hz::math::Mat4::identity());
        return hz::in_facets::withPlaneMoved(StepFormat::toString({&both}), {0, 0, 1}, 0.3);
    }();
    const auto volumesOf = [](const std::string& file) {
        std::vector<double> volumes;
        for (auto& solid : StepFormat::fromString(file)) {
            ImportedBodyFeature body(std::shared_ptr<const Solid>(std::move(solid)), "two.step");
            const auto exact = body.body({});
            EXPECT_NE(exact, nullptr);
            if (exact) volumes.push_back(volumeOf(*exact));
        }
        std::sort(volumes.begin(), volumes.end());
        return volumes;
    };
    const std::vector<double> asTheyAre = volumesOf(text);
    ASSERT_FALSE(asTheyAre.empty()) << StepFormat::lastError();
    for (const std::size_t shell : {0u, 1u}) {
        SCOPED_TRACE(shell);
        const std::vector<double> turned = volumesOf(hz::in_facets::withShellTurned(text, shell));
        ASSERT_EQ(turned.size(), asTheyAre.size()) << StepFormat::lastError();
        for (std::size_t k = 0; k < turned.size(); ++k) EXPECT_NEAR(turned[k], asTheyAre[k], 1e-9);
    }
}

// A fold between two flat faces of a round one is an edge as any: rounded, in a part that is saved
// and opened, it stays so.
TEST(FlatImports, AFoldOfOneIsRounded) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(named(hz::in_facets::importedPlate()));
    const Solid* exact = built(part);
    ASSERT_NE(exact, nullptr);
    const double before = volumeOf(*exact);
    std::vector<hz::topo::TopologyID> folds;
    for (const auto& edge : exact->edges()) {
        const Vec3 from = edge.halfEdge->origin->point, to = edge.halfEdge->next->origin->point;
        const bool isInHole = std::hypot(from.x - 20, from.y - 15) < 5.1;
        if (isInHole && std::abs(from.z - to.z) > 1.0) folds.push_back(edge.topoId);
    }
    ASSERT_GT(folds.size(), 5u);
    part.featureTree().addFeature(
        std::make_unique<hz::doc::FilletFeature>(std::vector<hz::topo::TopologyID>{folds[5]}, 0.3));
    exact = built(part);
    ASSERT_NE(exact, nullptr);
    const double after = volumeOf(*exact);
    EXPECT_GT(std::abs(after - before), 1e-6);

    const std::string saved = hz::io::NativeFormat::documentToJson(part, false);
    // And as the release before last kept it, whose folds were a facet's all the same.
    nlohmann::json older = nlohmann::json::parse(saved);
    older["version"] = 35;
    for (const std::string& file : {saved, older.dump()}) {
        SCOPED_TRACE(file == saved ? "now" : "format 35");
        Document opened;
        std::string error;
        ImportReport report;
        ASSERT_TRUE(hz::io::NativeFormat::documentFromJson(file, opened, &error, &report)) << error;
        const Solid* again = built(opened);
        ASSERT_NE(again, nullptr);
        EXPECT_NEAR(volumeOf(*again), after, 1e-9 * after);
        EXPECT_TRUE(opened.leftOut().empty()) << opened.leftOut().front();
    }
}

// Opened, one is what it was even where its surfaces could be made exact by then: it is the body
// that the part was made on, by the names it had.
TEST(FlatImports, OneThatReadsExactlyLaterStaysInFlatFaces) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(named(hz::in_facets::importedPlate()));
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
    EXPECT_EQ(again->faceCount(), exact->faceCount());
    EXPECT_EQ(facesNamed(*again, "imported_1/face:"), facesNamed(*exact, "imported_1/face:"));
    EXPECT_NEAR(volumeOf(*again), volumeOf(*exact), 1e-9);
    EXPECT_EQ(opened.partNoteKind(), PartNoteKind::ImportedInFlatFaces);
}

// The build is stopped while the flat faces are made, and what is not finished is not kept.
TEST(FlatImports, MakingOneIsStopped) {
    const auto body = named(hz::in_facets::importedPlate());
    ASSERT_NE(body, nullptr);
    std::atomic<bool> stopped{true};
    {
        const hz::model::BooleanCancellation stop(&stopped);
        std::string reason;
        EXPECT_EQ(body->body({}, &reason), nullptr);
    }
    EXPECT_NE(body->body({}), nullptr);
    std::string text = hz::in_facets::platesFile();
    EXPECT_TRUE(StepFormat::fromString(text, nullptr, &stopped).empty());
}

// A block pressed flat, its top folded onto its bottom: each face reads exactly and no two go
// through each other, but there is no body. One that is a hair thick is one.
TEST(FlatImports, ABodyFoldedFlatIsLeftOut) {
    for (const double thick : {1e-3, 0.0}) {
        const auto block = hz::test::inFacets(*hz::test::makeBox(10, 10, 10));
        for (auto& vertex : block->vertices()) {
            if (vertex.point.z < 5.0) continue;
            vertex.point = {2.5 + 0.5 * vertex.point.x, 2.5 + 0.5 * vertex.point.y, thick};
        }
        const auto flat = hz::model::exact::flatFaced(*block);
        ASSERT_NE(flat, nullptr);
        ImportReport report;
        const auto read = StepFormat::fromString(StepFormat::toString({flat.get()}), &report);
        if (thick > 0.0) {
            ASSERT_EQ(read.size(), 1u) << StepFormat::lastError();
            EXPECT_TRUE(hz::model::exact::hasExactForm(*read.front()));
            EXPECT_NEAR(volumeOf(*read.front()), 175.0 / 3.0 * thick, 1e-9);
            EXPECT_TRUE(report.skipped.empty());
        } else {
            EXPECT_TRUE(read.empty());
            const std::string error = StepFormat::lastError();
            EXPECT_NE(error.find("exact: its flat faces enclose nothing"), std::string::npos)
                << error;
            EXPECT_EQ(error.find("nor in flat faces"), std::string::npos) << "said once";
        }
    }
}

// What no flat faces bound where the file has them is left out, with both reasons: a side whose
// surface is far off its edges, a corner that is far off its faces, and one far off a rim's end.
TEST(FlatImports, WhatCannotBeFlatEitherIsLeftOutWithWhy) {
    const std::string moved = hz::in_facets::boxFileWith("(7.,11.,13.)", "(-3.,5.,13.)");
    const auto cylinder = hz::test::makeCylinder(5.0, 12.0);
    std::string torn = StepFormat::toString({cylinder.get()});
    const std::string corner = "(5.,0.,12.)";
    ASSERT_NE(torn.find(corner), std::string::npos);
    torn.replace(torn.find(corner), corner.size(), "(9.,0.,12.)");
    for (const auto& [text, why] :
         {std::pair{
              hz::in_facets::boxFileWithAStraySide(),
              std::string("; nor in flat faces: a round face of it cannot be cut where it is")},
          std::pair{moved, std::string(" off its plane, beyond the limit of ")},
          std::pair{torn, std::string("; nor in flat faces: an edge of it ends 4 ")}}) {
        SCOPED_TRACE(why);
        EXPECT_TRUE(StepFormat::fromString(text).empty());
        EXPECT_NE(StepFormat::lastError().find(why), std::string::npos) << StepFormat::lastError();
    }
}
