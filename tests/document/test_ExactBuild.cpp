// The build of a part (stage 5): joins, cuts, intersections and holes are Booleans on its exact
// bodies, what a feature reads of the part is read from them, and the part is drawn from them,
// once, at the end.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../DrawnMesh.h"
#include "../TimeLimits.h"
#include "BuiltPart.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/ModelCommands.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::doc::ExtrudeFeature;
using hz::doc::HoleFeature;
using hz::doc::MirrorFeature;
using hz::doc::PatternFeature;
using hz::doc::PrimitiveFeature;
using hz::doc::RevolveFeature;
using hz::doc::Sketch;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

std::shared_ptr<Sketch> outline(const std::vector<Vec2>& corners) {
    auto sketch = std::make_shared<Sketch>();
    for (std::size_t i = 0; i < corners.size(); ++i) {
        sketch->addEntity(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    return sketch;
}

std::shared_ptr<Sketch> polygon(const std::vector<Vec2>& corners) {
    auto sketch = std::make_shared<Sketch>();
    for (std::size_t i = 0; i < corners.size(); ++i) {
        sketch->addEntity(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    return sketch;
}

std::shared_ptr<Sketch> rectangle(double x0, double y0, double x1, double y1) {
    return outline({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
}

std::shared_ptr<Sketch> circle(double x, double y, double r) {
    auto sketch = std::make_shared<Sketch>();
    sketch->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(x, y), r));
    return sketch;
}

std::unique_ptr<ExtrudeFeature> extrude(std::shared_ptr<Sketch> profile, double height,
                                        BodyOperation operation) {
    auto feature = std::make_unique<ExtrudeFeature>(std::move(profile), Vec3(0, 0, 1), height);
    feature->setOperation(operation);
    return feature;
}

std::unique_ptr<RevolveFeature> revolve(std::shared_ptr<Sketch> profile, double angle,
                                        BodyOperation operation) {
    auto feature =
        std::make_unique<RevolveFeature>(std::move(profile), Vec3(), Vec3(0, 1, 0), angle);
    feature->setOperation(operation);
    return feature;
}

/// Adds @p feature to @p part, a sketch it draws on with it, and gives it back.
template <typename F>
F* add(Document& part, std::unique_ptr<F> feature) {
    F* added = feature.get();
    for (const auto& sketch : feature->sketches()) part.addSketch(sketch);
    part.featureTree().addFeature(std::move(feature));
    return added;
}

/// @p sketch on the plane @p z above the ground.
std::shared_ptr<Sketch> on(std::shared_ptr<Sketch> sketch, double z) {
    sketch->setPlane(hz::draft::SketchPlane(Vec3(0, 0, z), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    return sketch;
}

/// The mass properties as the window shows them.
double massOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

/// The edges named @p names, for a fillet or a chamfer.
std::vector<hz::topo::TopologyID> named(const std::vector<std::string>& names) {
    std::vector<hz::topo::TopologyID> ids;
    for (const std::string& name : names) ids.push_back(hz::topo::TopologyID::fromTag(name));
    return ids;
}

std::set<std::string> faceNames(const hz::topo::Solid& solid) {
    std::set<std::string> names;
    for (const auto& face : solid.faces()) names.insert(face.topoId.tag());
    return names;
}

/// The exact part @p part builds, drawn whole.
const hz::topo::Solid& exactPart(Document& part) {
    static const hz::topo::Solid kNone;
    const bool built = part.rebuildModel();
    EXPECT_TRUE(built) << part.lastBuildMessage();
    EXPECT_NE(part.solid(), nullptr) << part.partNote();
    if (!built || part.solid() == nullptr) return kNone;
    const hz::topo::Solid& exact = *part.solid();
    const auto issues = hz::topo::validateExact(exact, hz::topo::exactTolerance(exact));
    EXPECT_TRUE(issues.empty()) << issues.size() << " issues, the first: "
                                << (issues.empty() ? "" : issues.front().detail);
    EXPECT_EQ(faceNames(exact).size(), exact.faceCount()) << "two faces of one name";
    EXPECT_NE(part.partNoteKind(), hz::doc::PartNoteKind::NotDrawn) << part.partNote();
    EXPECT_NE(part.mesh(), nullptr);
    if (part.mesh() != nullptr) {
        EXPECT_TRUE(hz::drawn::isClosed(*part.mesh())) << "its triangles leave a gap";
    }
    return exact;
}

/// A 40 x 30 plate, 10 thick, its corner at the origin.
const hz::doc::Feature* plate(Document& part) {
    part.setType(hz::doc::DocumentType::Part);
    return add(part, extrude(rectangle(0, 0, 40, 30), 10.0, BodyOperation::NewBody));
}

}  // namespace

// A plate with a hole through it: seven faces, the hole one cylinder, and the mass the window
// shows its closed form.
TEST(ExactBuild, APlateWithAHoleStaysExact) {
    Document part;
    const std::string id = plate(part)->featureID();
    auto hole = HoleFeature::make(id + "/cap_top", Vec3(15, 12, 10), 6.0, 5.0);
    ASSERT_TRUE(hole->setParameter("extent", 1));
    const std::string drill = add(part, std::move(hole))->featureID();
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.faceCount(), 7u);
    EXPECT_EQ(exact.shellCount(), 1u);
    const double volume = 12000.0 - kPi * 9.0 * 10.0;
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    const hz::topo::Face* wall = hz::model::findFace(exact, drill + "/wall");
    ASSERT_NE(wall, nullptr);
    const auto* cylinder = dynamic_cast<const hz::geo::Cylinder*>(wall->exactSurface.get());
    ASSERT_NE(cylinder, nullptr);
    EXPECT_NEAR(cylinder->radius(), 3.0, 1e-12);
}

// Each kind of hole, blind and through, on a flat face of the plate and on the floor of a pocket
// cut before it, to its closed form.
TEST(ExactBuild, EveryHoleKind) {
    const double r = 2.0;
    const double point = kPi * r * r * (r / std::tan(59.0 * kPi / 180.0)) / 3.0;
    for (const bool inPocket : {false, true}) {
        for (int type = 0; type < 3; ++type) {
            for (const bool through : {false, true}) {
                SCOPED_TRACE((inPocket ? "in a pocket, type " : "type ") + std::to_string(type) +
                             (through ? ", through" : ", blind"));
                Document part;
                std::string face = plate(part)->featureID() + "/cap_top";
                double volume = 12000.0;
                double top = 10.0;
                if (inPocket) {
                    auto pocket = extrude(rectangle(5, 5, 30, 25), 2.0, BodyOperation::Cut);
                    pocket->sketch()->setPlane(
                        hz::draft::SketchPlane(Vec3(0, 0, 8), Vec3(0, 0, 1), Vec3(1, 0, 0)));
                    face = add(part, std::move(pocket))->featureID() + "/cap_bottom";
                    volume -= 25.0 * 20.0 * 2.0;
                    top = 8.0;
                }
                auto hole = HoleFeature::make(face, Vec3(15, 12, top), 2 * r, 5.0);
                ASSERT_TRUE(hole->setParameter("type", type));
                ASSERT_TRUE(hole->setParameter("extent", through ? 1 : 0));
                ASSERT_TRUE(hole->setParameter("boreDiameter", 7.0));
                ASSERT_TRUE(hole->setParameter("boreDepth", 3.0));
                ASSERT_TRUE(hole->setParameter("sinkDiameter", 8.0));
                ASSERT_TRUE(hole->setParameter("sinkAngle", kPi / 2));
                add(part, std::move(hole));
                const double depth = through ? top : 5.0;
                double drilled = kPi * r * r * depth + (through ? 0.0 : point);
                if (type == 1) drilled += kPi * (3.5 * 3.5 - r * r) * 3.0;
                if (type == 2) {
                    drilled += kPi * 2.0 * (4.0 * 4.0 + 4.0 * r + r * r) / 3.0 - kPi * r * r * 2.0;
                }
                volume -= drilled;
                const hz::topo::Solid& exact = exactPart(part);
                EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
                const std::size_t own = (type == 0   ? 1u
                                         : type == 1 ? 3u
                                                     : 2u) +
                                        (through ? 0u : 1u);
                EXPECT_EQ(exact.faceCount(), 6u + (inPocket ? 5u : 0u) + own);
            }
        }
    }
}

TEST(ExactBuild, JoinCutAndIntersectOfExtrudesAndRevolves) {
    // A disc and a post on it, a groove turned in the post, and a slab that keeps half.
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    add(part, revolve(rectangle(0, 0, 10, 4), 2 * kPi, BodyOperation::NewBody));
    add(part, revolve(rectangle(0, 2, 5, 20), 2 * kPi, BodyOperation::Join));
    double volume = kPi * (100.0 * 4.0 + 25.0 * 16.0);
    EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
    EXPECT_EQ(part.solid()->shellCount(), 1u);
    add(part, revolve(rectangle(4, 10, 6, 12), 2 * kPi, BodyOperation::Cut));
    volume -= kPi * (25.0 - 16.0) * 2.0;
    EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
    // x above 0 alone.
    auto half = std::make_unique<ExtrudeFeature>(rectangle(0, -20, 20, 40), Vec3(0, 0, 1), 60.0);
    half->sketch()->setPlane(hz::draft::SketchPlane(Vec3(0, 0, -30), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    half->setOperation(BodyOperation::Intersect);
    add(part, std::move(half));
    EXPECT_NEAR(massOf(exactPart(part)), volume / 2, volume * 1e-9);
}

// BodyOperationsTest's parts of several bodies, on their exact bodies: a cut takes from each body
// it meets, a join takes in each it meets and leaves the others, an intersection keeps each one's
// share; and where bodies combined each alone have faces of one name, each has a name of its own.
TEST(ExactBuild, SeveralBodies) {
    const auto overlapping = [](Document& part) {
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(0, 0, 10, 10), 10.0, BodyOperation::NewBody));
        add(part, extrude(rectangle(5, 0, 15, 10), 10.0, BodyOperation::NewBody));
    };
    Document cut;
    overlapping(cut);
    add(cut, extrude(rectangle(1, -1, 3, 11), 10.0, BodyOperation::Cut));
    EXPECT_NEAR(massOf(exactPart(cut)), 1800.0, 1e-6);
    EXPECT_EQ(cut.solid()->shellCount(), 3u) << "the slot cuts the first body in two";

    Document pocketed;
    overlapping(pocketed);
    add(pocketed, extrude(rectangle(6, 2, 8, 4), 5.0, BodyOperation::Cut));
    EXPECT_NEAR(massOf(exactPart(pocketed)), 2000.0 - 2 * 20.0, 1e-6) << "taken from both";
    EXPECT_EQ(pocketed.solid()->shellCount(), 2u);

    Document joined;
    overlapping(joined);
    add(joined, extrude(rectangle(30, 0, 40, 10), 10.0, BodyOperation::NewBody));
    add(joined, extrude(rectangle(2, 2, 12, 4), 20.0, BodyOperation::Join));
    EXPECT_NEAR(massOf(exactPart(joined)), 1500.0 + 1000.0 + 200.0, 1e-6);
    EXPECT_EQ(joined.solid()->shellCount(), 2u) << "the two it met, and the one apart";

    Document common;
    overlapping(common);
    add(common, extrude(rectangle(8, 0, 9, 10), 10.0, BodyOperation::Intersect));
    EXPECT_NEAR(massOf(exactPart(common)), 200.0, 1e-6);
    EXPECT_EQ(common.solid()->shellCount(), 2u) << "each body's share, a body each";

    // A cut that takes one body whole leaves the other; one that takes both fails.
    Document one;
    one.setType(hz::doc::DocumentType::Part);
    add(one, extrude(rectangle(0, 0, 10, 10), 10.0, BodyOperation::NewBody));
    add(one, extrude(rectangle(20, 0, 30, 10), 10.0, BodyOperation::NewBody));
    add(one, extrude(rectangle(-1, -1, 11, 11), 12.0, BodyOperation::Cut));
    EXPECT_NEAR(massOf(exactPart(one)), 1000.0, 1e-6);
    add(one, extrude(rectangle(19, -1, 31, 11), 12.0, BodyOperation::Cut));
    EXPECT_FALSE(one.rebuildModel());
    EXPECT_NE(one.lastBuildMessage().find("the cut removes the whole body"), std::string::npos)
        << one.lastBuildMessage();
    EXPECT_NEAR(massOf(*one.solid()), 1000.0, 1e-6) << "the part as it was before it";

    // A row of blocks, each meeting the next, and a bar over the first two alone: joined with
    // the bar, those two are one body, which the third meets and is not joined to.
    Document row;
    row.setType(hz::doc::DocumentType::Part);
    for (int k = 0; k < 3; ++k) {
        add(row, extrude(rectangle(9 * k, 0, 9 * k + 10, 10), 10.0, BodyOperation::NewBody));
    }
    add(row, extrude(rectangle(2, 2, 12, 4), 20.0, BodyOperation::Join));
    exactPart(row);
    double most = 0.0;
    double all = 0.0;
    for (const auto& shell : hz::model::MassPropertiesCalculator::shellVolumes(*row.solid())) {
        most = std::max(most, shell.volume);
        all += shell.volume;
    }
    // Which it is joined to is all that it, or what it has joined, overlaps.
    EXPECT_NEAR(all, 2800.0 + 200.0, 1e-6);
    EXPECT_NEAR(most, 2800.0 + 200.0, 1e-6);
}

// FeatureTree::build(), buildBodies(), a document's build and the replay a failed one ends with
// give one solid.
TEST(ExactBuild, EveryBuildPathAgrees) {
    Document part;
    const std::string id = plate(part)->featureID();
    add(part, HoleFeature::make(id + "/cap_top", Vec3(15, 12, 10), 6.0, 5.0));
    add(part, extrude(circle(30, 15, 4), 25.0, BodyOperation::Join));
    exactPart(part);
    const auto same = [&part](const hz::topo::Solid& other, const char* what) {
        EXPECT_EQ(faceNames(other), faceNames(*part.solid())) << what;
        EXPECT_EQ(other.edges().size(), part.solid()->edges().size()) << what;
        ASSERT_EQ(other.vertices().size(), part.solid()->vertices().size()) << what;
        auto mine = part.solid()->vertices().begin();
        for (const auto& vertex : other.vertices()) {
            EXPECT_EQ((vertex.point - (mine++)->point).length(), 0.0) << what;
        }
    };
    const auto built = part.featureTree().build();
    ASSERT_NE(built, nullptr);
    same(*built, "build()");

    // A chamfer that fails leaves the exact part as it was, after another that works too.
    const std::string side =
        "/side:e" + std::to_string(part.sketches().front()->entities()[0]->id());
    const auto chamfer = [](const std::string& edge) {
        return std::make_unique<hz::doc::ChamferFeature>(
            std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(edge)}, 1.0);
    };
    add(part, chamfer(id + "/no_such_edge"));
    const auto failed = part.featureTree().buildWithDiagnostics();
    EXPECT_EQ(failed.failedFeatureIndex, 3);
    ASSERT_NE(failed.solid, nullptr);
    same(*failed.solid, "the part a failed feature leaves");
    add(part, chamfer(hz::model::edgeNameBetween(id + "/cap_bottom", id + side)));
    part.featureTree().moveFeature(4, 3);
    const auto replayed = part.featureTree().buildWithDiagnostics();
    EXPECT_EQ(replayed.failedFeatureIndex, 4) << replayed.failureMessage;
    ASSERT_NE(replayed.solid, nullptr);
    EXPECT_NEAR(massOf(*replayed.solid), massOf(*part.solid()) - 0.5 * 40.0, 1e-6);
}

// Fillets and chamfers are made on the part's true faces, and it is exact after them: for the hole
// drilled through a rounded edge, the chamfer of a hole's rim, and copies of it all.
TEST(ExactBuild, APartStaysExactThroughFilletsAndChamfers) {
    Document part;
    const std::string id = plate(part)->featureID();
    const std::string side =
        "side:e" + std::to_string(part.sketches().front()->entities()[0]->id());
    add(part, HoleFeature::make(id + "/cap_top", Vec3(15, 12, 10), 6.0, 5.0));
    const double drilled = massOf(exactPart(part));
    const std::string edge = hz::model::edgeNameBetween(id + "/cap_top", id + "/" + side);
    const auto* round = add(part, std::make_unique<hz::doc::FilletFeature>(named({edge}), 2.0));
    double volume = drilled - (1.0 - kPi / 4) * 4.0 * 40.0;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    // The hole's rim, r = 3, bevelled by 1.
    const std::string hole = part.featureTree().feature(1)->featureID();
    const std::string rim = hz::model::edgeNameBetween(id + "/cap_top", hole + "/wall");
    add(part, std::make_unique<hz::doc::ChamferFeature>(named({rim}), 1.0));
    volume -= kPi * 10.0 / 3.0;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    // A peg through the rounded edge, and copies of the part.
    add(part, extrude(rectangle(30, -1, 34, 4), 12.0, BodyOperation::Cut));
    volume -= 4.0 * (4.0 * 10.0 - (1.0 - kPi / 4) * 4.0);
    const hz::topo::Solid& cut = exactPart(part);
    EXPECT_NEAR(massOf(cut), volume, 1e-9 * volume);
    std::size_t pieces = 0;
    for (const std::string& face : faceNames(cut)) {
        if (face.rfind(round->featureID() + "/fillet/", 0) == 0) ++pieces;
    }
    EXPECT_EQ(pieces, 2u) << "the round either side of the notch";
    add(part, PatternFeature::makeLinear(Vec3(0, 1, 0), 40.0, 3));
    EXPECT_NEAR(massOf(exactPart(part)), 3.0 * volume, 3e-9 * volume);
}

// A blend is of the body each of its edges is of. The others stay as they were, and an inner edge
// filled up to one that stands in it overlaps it, as the two may.
TEST(ExactBuild, BlendsOfSeveralBodies) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const auto box = [&part](const char* id, const Vec3& at, const Vec3& size, BodyOperation by) {
        auto made = PrimitiveFeature::makeBox(size.x, size.y, size.z);
        made->restoreFeatureID(id);
        EXPECT_TRUE(made->setVector("basePoint", at));
        made->setOperation(by);
        add(part, std::move(made));
    };
    box("floor", Vec3(0, 0, 0), Vec3(20, 10, 5), BodyOperation::NewBody);
    box("wall", Vec3(0, 0, 5), Vec3(5, 10, 10), BodyOperation::Join);
    box("peg", Vec3(5.5, 4, 5.5), Vec3(1, 1, 1), BodyOperation::NewBody);
    box("apart", Vec3(40, 0, 0), Vec3(10, 10, 10), BodyOperation::NewBody);
    const double before = massOf(exactPart(part));
    add(part, std::make_unique<hz::doc::FilletFeature>(
                  named({"edge:floor/top|wall/right", "apart/edge:right|top"}), 3.0));
    const hz::topo::Solid& rounded = exactPart(part);
    EXPECT_EQ(rounded.shellCount(), 3u);
    EXPECT_NEAR(massOf(rounded), before, 1e-9 * before) << "as much filled in as taken off";
    // Joined, what the peg and the fill share is counted once.
    add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Union));
    const double least = std::sqrt(9.0 - 2.5 * 2.5);  // of 1.5 to 2.5 from the ball's centre
    const auto under = [](double u) {
        return 0.5 * u * std::sqrt(9.0 - u * u) + 4.5 * std::asin(u / 3.0);
    };
    const double shared = 2.5 * (2.5 - least) - (under(2.5) - under(least));
    EXPECT_NEAR(massOf(exactPart(part)), before - shared, 1e-9 * before);
}

// A post a cut has left standing in a corner, which a fillet fills up: a small one stays clear of
// it, and a large one would run into it. The two are one body, and count nothing twice.
TEST(ExactBuild, AFilletDoesNotReachAnotherPieceOfItsBody) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    add(part, extrude(rectangle(0, 0, 20, 20), 10.0, BodyOperation::NewBody));
    auto round = rectangle(5, 5, 25, 25);
    round->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(7.5, 7.5), 1.5));
    const auto side = [&](std::size_t k) {
        return "/side:e" + std::to_string(round->entities()[k]->id());
    };
    const std::string cut = add(part, extrude(round, 10.0, BodyOperation::Cut))->featureID();
    const double before = (400.0 - 225.0 + kPi * 1.5 * 1.5) * 10.0;
    EXPECT_NEAR(massOf(exactPart(part)), before, 1e-9 * before);
    ASSERT_EQ(part.solid()->shellCount(), 2u);
    auto* fillet =
        add(part, std::make_unique<hz::doc::FilletFeature>(
                      named({hz::model::edgeNameBetween(cut + side(0), cut + side(3))}), 4.0));
    const double filled = (1.0 - kPi / 4) * 4.0 * 4.0 * 10.0;
    EXPECT_NEAR(massOf(exactPart(part)), before + filled, 1e-9 * before);
    ASSERT_TRUE(fillet->setParameter("radius", 6.0));  // as far as 2.485 from the corner
    part.featureTree().markChanged();
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage(),
              "Feature 'Fillet' failed: two pieces of the part would run into one another");
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(massOf(*part.solid()), before, 1e-9 * before);
}

// How finely a fillet is drawn, by its count of chords across or by how far one may be off, changes
// nothing of the part.
TEST(ExactBuild, AFilletIsDrawnAsFinelyAsItAsks) {
    Document part;
    auto box = PrimitiveFeature::makeBox(20, 20, 10);
    box->restoreFeatureID("box");
    part.setType(hz::doc::DocumentType::Part);
    add(part, std::move(box));
    auto* fillet =
        add(part, std::make_unique<hz::doc::FilletFeature>(named({"box/edge:front|top"}), 2.0));
    const auto across = [&] {
        part.featureTree().markChanged();
        EXPECT_NEAR(massOf(exactPart(part)), 4000.0 - (1.0 - kPi / 4) * 4.0 * 20.0, 1e-8);
        std::size_t chords = 0;
        for (const auto& edge : part.mesh()->edges) {
            if (edge.tag.find(fillet->featureID() + "/fillet/") == std::string::npos) continue;
            chords = std::max(chords, edge.points.size() / 3 - 1);
        }
        return chords;
    };
    const std::size_t usual = across();
    EXPECT_GE(usual, 7u);
    EXPECT_LE(usual, 8u);
    for (const std::size_t count : {3u, 1u, 30u}) {
        SCOPED_TRACE(count);
        ASSERT_TRUE(fillet->setParameter("arcSegments", static_cast<double>(count)));
        const std::size_t chords = across();
        EXPECT_GE(chords, count);
        // An edge is drawn with eight or as few again.
        EXPECT_LE(chords, std::max<std::size_t>(8, 2 * count));
    }
    ASSERT_TRUE(fillet->setParameter("chordTolerance", 0.0001));
    EXPECT_GT(across(), 60u);
}

// A fillet goes round a smooth corner with its edge, and the build says which edges it took in.
TEST(ExactBuild, AFilletFollowsItsEdgeRoundASlot) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto slot = std::make_shared<Sketch>();
    slot->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(12, 0)));
    slot->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(12, 4), 4.0, -kPi / 2, kPi / 2));
    slot->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(12, 8), Vec2(0, 8)));
    slot->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 4), 4.0, kPi / 2, 3 * kPi / 2));
    const std::string first = "/side:e" + std::to_string(slot->entities()[0]->id());
    const std::string id = add(part, extrude(slot, 6.0, BodyOperation::NewBody))->featureID();
    const std::string edge = hz::model::edgeNameBetween(id + "/cap_top", id + first);
    const auto* fillet = add(part, std::make_unique<hz::doc::FilletFeature>(named({edge}), 1.0));
    EXPECT_NEAR(massOf(exactPart(part)), 867.350103795, 1e-7);
    const hz::doc::BuildResult built = part.buildWithDiagnostics();
    ASSERT_EQ(built.followed.count(fillet->featureID()), 1u);
    const std::vector<std::string>& took = built.followed.at(fillet->featureID());
    EXPECT_EQ(took.size(), 3u);
    EXPECT_EQ(std::count(took.begin(), took.end(), edge), 0);
    const auto stored = part.featureTree().feature(1)->storedReferences();
    EXPECT_EQ(stored.size(), 1u) << "it keeps what was chosen, no more";
}

// What cannot be rounded fails the feature, which names the edge and why, and says what would fit;
// the part is as it was.
TEST(ExactBuild, ARefusedBlendNamesItsEdge) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(5.0, 10.0);
    cylinder->restoreFeatureID("rod");
    add(part, std::move(cylinder));
    auto* fillet =
        add(part, std::make_unique<hz::doc::FilletFeature>(named({"rod/edge:side|top"}), 6.0));
    EXPECT_FALSE(part.rebuildModel());
    const std::string why = part.lastBuildMessage();
    EXPECT_EQ(why.rfind("Feature 'Fillet' failed: ", 0), 0u) << why;
    EXPECT_NE(why.find("rod/edge:side|top"), std::string::npos) << why;
    EXPECT_NE(why.find("; 5 would fit"), std::string::npos) << why;
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(massOf(*part.solid()), 250.0 * kPi, 1e-9);
    ASSERT_TRUE(fillet->setParameter("radius", 5.0));
    part.featureTree().markChanged();
    EXPECT_NEAR(massOf(exactPart(part)), 125.0 * kPi + 250.0 * kPi / 3.0, 1e-9);
}

// A cone's end too narrow to tell from a point is one, and two radii too near to tell apart are a
// cylinder's.
TEST(ExactBuild, AConesNarrowEndIsAPoint) {
    struct Case {
        double bottom, top;
        std::size_t faces;
    };
    for (const Case& c : {Case{5, 0, 2}, Case{5, 1e-11, 2}, Case{5, 1e-7, 2}, Case{5, 1e-3, 3},
                          Case{1e-7, 5, 2}, Case{5, 5 - 1e-7, 3}}) {
        SCOPED_TRACE(std::to_string(c.bottom) + " to " + std::to_string(c.top));
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, PrimitiveFeature::makeCone(c.bottom, c.top, 10.0));
        const hz::topo::Solid& cone = exactPart(part);
        EXPECT_EQ(cone.faceCount(), c.faces);
        const double volume =
            kPi * 10.0 / 3.0 * (c.bottom * c.bottom + c.bottom * c.top + c.top * c.top);
        EXPECT_NEAR(massOf(cone), volume, 2e-5);
    }
}

namespace {

/// A box of @p size with a corner at @p at, `id`.
hz::doc::Feature* addBox(Document& part, const char* id, const Vec3& size, const Vec3& at,
                         BodyOperation by = BodyOperation::NewBody) {
    part.setType(hz::doc::DocumentType::Part);
    auto box = PrimitiveFeature::makeBox(size.x, size.y, size.z);
    box->restoreFeatureID(id);
    EXPECT_TRUE(box->setVector("basePoint", at));
    box->setOperation(by);
    return add(part, std::move(box));
}

/// A shell of @p thickness with the faces named @p open open, `id`.
hz::doc::ShellFeature* addShell(Document& part, const char* id, double thickness,
                                const std::vector<std::string>& open) {
    auto shell = std::make_unique<hz::doc::ShellFeature>(thickness, named(open));
    shell->restoreFeatureID(id);
    return add(part, std::move(shell));
}

/// A draft along z, neutral at height @p z, of @p lean out for each unit up.
hz::doc::DraftFeature* addDraft(Document& part, double lean, double z = 0.0) {
    return add(part, std::make_unique<hz::doc::DraftFeature>(Vec3(0, 0, 1), Vec3(0, 0, z),
                                                             std::atan(lean)));
}

/// What rounding by @p r the rim of a hole of radius @p hole takes off: the corner a quarter disc
/// leaves of its square, its centroid (10 - 3 pi) / (12 - 3 pi) r from the hole's wall.
double offARim(double hole, double r) {
    return 2 * kPi * (1 - kPi / 4) * r * r * (hole + r * (10 - 3 * kPi) / (12 - 3 * kPi));
}

/// The widest any corner or edge of @p solid says it may lie off its faces.
double loosestOf(const hz::topo::Solid& solid) {
    double widest = hz::topo::exactTolerance(solid).linear;
    for (const auto& vertex : solid.vertices()) widest = std::max(widest, vertex.tolerance);
    for (const auto& edge : solid.edges()) widest = std::max(widest, edge.tolerance);
    return widest;
}

}  // namespace

// Shells and drafts leave a part exact, whatever is done to it before them and after: each volume
// is its closed form.
TEST(ExactBuild, APartStaysExactThroughShellsAndDrafts) {
    // A tray: a box leaning out by a tenth, then hollowed. Every section is a rectangle, so
    // Simpson's rule is exact.
    Document tray;
    addBox(tray, "box", Vec3(40, 30, 20), Vec3());
    addDraft(tray, 0.1);
    const auto between = [](double low, double high, double in) {
        const auto section = [in](double z) {
            return (40 + 0.2 * z - 2 * in) * (30 + 0.2 * z - 2 * in);
        };
        return (high - low) / 6 * (section(low) + 4 * section(0.5 * (low + high)) + section(high));
    };
    double volume = between(0, 20, 0);
    EXPECT_NEAR(massOf(exactPart(tray)), volume, 1e-9 * volume);
    addShell(tray, "shell", 2.0, {"box/top"});
    volume -= between(2, 20, 2 * std::sqrt(1.01));
    EXPECT_NEAR(massOf(exactPart(tray)), volume, 1e-9 * volume);
    // A hole through its floor, along the sides' lean, and copies of it all.
    add(tray, HoleFeature::make("shell/inner:box/bottom", Vec3(20, 15, 2), 6.0, 2.0));
    volume -= 18.0 * kPi;
    EXPECT_NEAR(massOf(exactPart(tray)), volume, 1e-9 * volume);
    add(tray, PatternFeature::makeLinear(Vec3(1, 0, 0), 60.0, 2));
    EXPECT_NEAR(massOf(exactPart(tray)), 2 * volume, 2e-9 * volume);

    // A cup, its rim rounded over after it was hollowed: a half circle on a ring 10 to 8 across.
    Document cup;
    cup.setType(hz::doc::DocumentType::Part);
    auto rod = PrimitiveFeature::makeCylinder(10.0, 12.0);
    rod->restoreFeatureID("rod");
    add(cup, std::move(rod));
    addShell(cup, "shell", 2.0, {"rod/top"});
    volume = kPi * (100 * 12 - 64 * 10);
    EXPECT_NEAR(massOf(exactPart(cup)), volume, 1e-9 * volume);
    add(cup, std::make_unique<hz::doc::ChamferFeature>(
                 named({"rod/edge:side|top", "edge:rod/top|shell/inner:rod/side"}), 0.5));
    // Pappus's: triangles of 1/8, their centroids a sixth in from either edge.
    volume -= 2 * kPi * 0.125 * ((10 - 1.0 / 6) + (8 + 1.0 / 6));
    EXPECT_NEAR(massOf(exactPart(cup)), volume, 1e-9 * volume);
}

// Review Focus 5: a long chain. Fillet, drill, fillet the hole's rim, shell, draft, pattern: the
// volume is the closed form's all along, and what the part is told apart by does not grow.
TEST(ExactBuild, ALongChainKeepsItsVolumeAndItsTolerance) {
    Document part;
    addBox(part, "plate", Vec3(40, 30, 10), Vec3());
    add(part, std::make_unique<hz::doc::FilletFeature>(named({"plate/edge:front|top"}), 3.0));
    auto drill = PrimitiveFeature::makeCylinder(4.0, 20.0);
    drill->restoreFeatureID("drill");
    ASSERT_TRUE(drill->setVector("basePoint", Vec3(20, 17, -5)));
    drill->setOperation(BodyOperation::Cut);
    add(part, std::move(drill));
    add(part, std::make_unique<hz::doc::FilletFeature>(named({"edge:drill/side|plate/top"}), 2.0));
    double volume = 40 * 30 * 10 - (1 - kPi / 4) * 9 * 40 - 16 * kPi * 10 - offARim(4, 2);
    const hz::topo::Solid& drilled = exactPart(part);
    EXPECT_NEAR(massOf(drilled), volume, 1e-9 * volume);
    const double tolerance = loosestOf(drilled);

    // The hollow is the plate a unit in all round: the round of 3 is one of 2, the hole wider and
    // its rim's round of 2 one of 1.
    addShell(part, "shell", 1.0, {"plate/bottom"});
    volume -= 38 * 28 * 9 - (1 - kPi / 4) * 4 * 38 - 25 * kPi * 9 - offARim(5, 1);
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-8 * volume);

    // Leaning out and back again it is what it was, though both made every round along it anew.
    addDraft(part, 0.05);
    const double leaning = massOf(exactPart(part));
    EXPECT_GT(std::abs(leaning - volume), 1.0);
    addDraft(part, -0.05);
    const hz::topo::Solid& back = exactPart(part);
    EXPECT_NEAR(massOf(back), volume, 1e-7 * volume);
    EXPECT_LE(loosestOf(back), 10 * tolerance);

    add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), 50.0, 3));
    addBox(part, "bar", Vec3(140, 2, 1), Vec3(0, 28.5, 0), BodyOperation::Join);
    const hz::topo::Solid& row = exactPart(part);
    EXPECT_EQ(row.shellCount(), 1u);
    // Of the bar, 2 by 1, each plate has 40 already in its back wall and 1 in its end walls.
    const double bar = 140 * 2 - 3 * (40 + 1);
    EXPECT_NEAR(massOf(row), 3 * volume + bar, 1e-7 * volume);
    EXPECT_LE(loosestOf(row), 10 * tolerance);
}

// Fillet then shell, or shell then the two fillets that come to the same: one part, whichever way.
// The outside cannot be rounded first there: at the corner its ball, 3 across, would reach through
// the wall to the hollow's square corner, which one of 1 / (1 - 1 / sqrt 3) just does.
TEST(ExactBuild, TheOrderOfAShellAndItsRoundsDoesNotMatter) {
    const std::vector<std::string> outside{"box/edge:front|left", "box/edge:bottom|front",
                                           "box/edge:bottom|left"};
    const std::vector<std::string> inside{"shell/edge:inner:box/front|inner:box/left",
                                          "shell/edge:inner:box/bottom|inner:box/front",
                                          "shell/edge:inner:box/bottom|inner:box/left"};
    const auto round = [](Document& part, const std::vector<std::string>& edges, double radius) {
        add(part, std::make_unique<hz::doc::FilletFeature>(named(edges), radius));
    };
    Document before;
    addBox(before, "box", Vec3(20, 16, 10), Vec3());
    round(before, outside, 3.0);
    addShell(before, "shell", 1.0, {"box/top"});
    const double one = massOf(exactPart(before));

    Document after;
    addBox(after, "box", Vec3(20, 16, 10), Vec3());
    addShell(after, "shell", 1.0, {"box/top"});
    round(after, inside, 2.0);
    round(after, outside, 3.0);
    EXPECT_NEAR(massOf(exactPart(after)), one, 1e-9 * one);
    EXPECT_EQ(before.solid()->faceCount(), after.solid()->faceCount());

    Document through;
    addBox(through, "box", Vec3(20, 16, 10), Vec3());
    addShell(through, "shell", 1.0, {"box/top"});
    round(through, outside, 3.0);
    EXPECT_FALSE(through.rebuildModel());
    EXPECT_NE(through.lastBuildMessage().find("; 2.366 would fit"), std::string::npos)
        << through.lastBuildMessage();
}

// A shell hollows each body it opens a face of, and leaves the others. A draft leans every body
// that has sides, and leaves a ball beside them as it was; a part of balls alone it cannot draft.
TEST(ExactBuild, ShellsAndDraftsOfSeveralBodies) {
    Document part;
    addBox(part, "one", Vec3(10, 10, 10), Vec3());
    addBox(part, "two", Vec3(10, 10, 10), Vec3(20, 0, 0));
    addBox(part, "three", Vec3(10, 10, 10), Vec3(40, 0, 0));
    addShell(part, "shell", 1.0, {"one/top", "three/front"});
    EXPECT_NEAR(massOf(exactPart(part)), 3000 - 2 * 8 * 8 * 9, 1e-6);
    EXPECT_EQ(part.solid()->shellCount(), 3u);
    // A face that is of none of them is named, and the part is as it was.
    addShell(part, "again", 1.0, {"one/lid"});
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage(), "Feature 'Shell' failed: the part has no face one/lid");

    Document sides;
    sides.setType(hz::doc::DocumentType::Part);
    auto ball = PrimitiveFeature::makeSphere(5.0);
    ASSERT_TRUE(ball->setVector("basePoint", Vec3(0, 0, 50)));
    add(sides, std::move(ball));
    addDraft(sides, 0.1);
    EXPECT_FALSE(sides.rebuildModel());
    EXPECT_EQ(sides.lastBuildMessage(),
              "Feature 'Draft' failed: no face of it stands along the pull");
    auto box = PrimitiveFeature::makeBox(10, 10, 6);
    sides.featureTree().insertFeature(1, std::move(box));
    const double ballVolume = 500.0 * kPi / 3;
    const double boxVolume = 6.0 / 6 * (100 + 4 * 10.6 * 10.6 + 11.2 * 11.2);
    EXPECT_NEAR(massOf(exactPart(sides)), ballVolume + boxVolume, 1e-6);
}

// An edge that an earlier feature has since cut in two, and one of its halves run on by a body
// joined flush with it: a reference to the edge is to both halves. It was to the one that ran on.
TEST(ExactBuild, BothHalvesOfAnEdgeWhereOneRunsOn) {
    const auto of = [](Document& part, bool endFirst, double at) {
        part.setType(hz::doc::DocumentType::Part);
        const auto box = [&part](const char* id, const Vec3& corner, const Vec3& size,
                                 BodyOperation by) {
            auto made = PrimitiveFeature::makeBox(size.x, size.y, size.z);
            made->restoreFeatureID(id);
            EXPECT_TRUE(made->setVector("basePoint", corner));
            made->setOperation(by);
            add(part, std::move(made));
        };
        const Vec3 end(10, 20, 10);
        if (endFirst) box("end", Vec3(at, 0, 0), end, BodyOperation::NewBody);
        box("base", Vec3(0, 0, 0), Vec3(40, 20, 10), BodyOperation::NewBody);
        box("tower", Vec3(15, -1, -1), Vec3(10, 22, 12), BodyOperation::Join);
        if (endFirst) {
            add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Union));
        } else {
            box("end", Vec3(at, 0, 0), end, BodyOperation::Join);
        }
    };
    for (const bool endFirst : {false, true}) {
        for (const double at : {-10.0, 40.0}) {
            SCOPED_TRACE((endFirst ? "joined to the end at " : "the end joined at ") +
                         std::to_string(at));
            Document part;
            of(part, endFirst, at);
            const hz::topo::Solid& before = exactPart(part);
            const double volume = massOf(before);
            EXPECT_EQ(hz::model::findFaces(before, "base/top").size(), 2u);
            for (const char* edge : {"base/edge:back|top", "base/edge:front|top"}) {
                SCOPED_TRACE(edge);
                EXPECT_EQ(hz::model::findEdges(before, edge).size(), 2u);
                Document bevelled;
                of(bevelled, endFirst, at);
                add(bevelled, std::make_unique<hz::doc::ChamferFeature>(named({edge}), 1.0));
                EXPECT_NEAR(massOf(exactPart(bevelled)), volume - 0.5 * 40, 1e-6);
                Document rounded;
                of(rounded, endFirst, at);
                add(rounded, std::make_unique<hz::doc::FilletFeature>(named({edge}), 1.0));
                EXPECT_NEAR(massOf(exactPart(rounded)), volume - (1 - kPi / 4) * 40, 1e-6);
                // Nor is half of it drawn in a sketch as if it were all.
                std::string why;
                const hz::draft::SketchPlane flat(Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(1, 0, 0));
                EXPECT_EQ(hz::model::projectEdge(before, edge, flat, &why), nullptr);
                EXPECT_EQ(why, "is in pieces");
            }
            // A piece that is not there is none of those that are.
            EXPECT_TRUE(hz::model::findFaces(before, "base/top/piece:2").empty());
            EXPECT_TRUE(hz::model::findEdges(before, "base/edge:back|top/piece:2").empty());
        }
    }
}

// What is chosen of a body that a pattern copied is chosen of it alone, or of the copy it is of:
// whether the copies are bodies of their own or one with it.
TEST(ExactBuild, WhatIsChosenIsNoneOfItsCopies) {
    const double fillet = (1 - kPi / 4) * 4 * 10;
    const std::string edge = "block/edge:front|left";
    for (const double step : {30.0, 10.0, 5.0}) {
        SCOPED_TRACE("copies " + std::to_string(step) + " apart");
        // Apart, the copies have fronts of their own; else theirs are one with the block's.
        const std::vector<std::string> of =
            step > 10 ? std::vector<std::string>{"", "/pattern:1"} : std::vector<std::string>{""};
        for (const std::string& copy : of) {
            SCOPED_TRACE(copy);
            const auto row = [step] {
                auto part = std::make_unique<Document>();
                addBox(*part, "block", Vec3(10, 10, 10), Vec3());
                auto pattern = PatternFeature::makeLinear(Vec3(1, 0, 0), step, 3);
                add(*part, std::move(pattern));
                return part;
            };
            const double whole = step > 10 ? 3000 : 100 * (10 + 2 * step);
            const auto round = row();
            add(*round, std::make_unique<hz::doc::FilletFeature>(named({edge + copy}), 2.0));
            EXPECT_NEAR(massOf(exactPart(*round)), whole - fillet, 1e-6);
            const auto bevelled = row();
            add(*bevelled, std::make_unique<hz::doc::ChamferFeature>(named({edge + copy}), 2.0));
            EXPECT_NEAR(massOf(exactPart(*bevelled)), whole - 20, 1e-6);
            const auto hollow = row();
            addShell(*hollow, "shell", 1.0, {"block/top" + copy});
            const double inside = step > 10 ? 8 * 8 * 9 : (8 + 2 * step) * 8 * 9;
            EXPECT_NEAR(massOf(exactPart(*hollow)), whole - inside, 1e-6);
        }
    }
}

// Of a shell, the faces opened are those named on a body with copies of them on it, too.
TEST(ExactBuild, AShellOpensNoCopyOfAFace) {
    const auto posts = [](const std::vector<std::string>& open) {
        Document part;
        addBox(part, "plate", Vec3(100, 20, 10), Vec3());
        addBox(part, "post", Vec3(10, 10, 10), Vec3(5, 5, 10), BodyOperation::Join);
        auto pattern = PatternFeature::makeLinear(Vec3(1, 0, 0), 30.0, 3);
        pattern->restoreFeatureID("row");
        pattern->setTargets({"post"});
        add(part, std::move(pattern));
        addShell(part, "shell", 1.0, open);
        return massOf(exactPart(part));
    };
    // The plate's hollow, and each post's down to it; and one lid less for each that is open.
    const double closed = 23000 - 98 * 18 * 8 - 3 * 8 * 8 * 10;
    EXPECT_NEAR(posts({"post/top"}), closed - 64, 1e-6);
    EXPECT_NEAR(posts({"post/top/row:2"}), closed - 64, 1e-6);
    EXPECT_NEAR(posts({"post/top", "post/top/row:1", "post/top/row:2"}), closed - 3 * 64, 1e-6);
}

// A slit through a block leaves two pieces of it, whose walls lean toward one another as they go
// up: they may come near, and not run into one another.
TEST(ExactBuild, PiecesOfABodyDoNotLeanIntoOneAnother) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    add(part, extrude(rectangle(0, 0, 21, 10), 10.0, BodyOperation::NewBody));
    add(part, extrude(rectangle(10, -1, 11, 11), 10.0, BodyOperation::Cut));
    EXPECT_NEAR(massOf(exactPart(part)), 2000.0, 1e-6);
    ASSERT_EQ(part.solid()->shellCount(), 2u);
    auto* draft = addDraft(part, 0.04);
    exactPart(part);
    EXPECT_EQ(part.solid()->shellCount(), 2u);
    ASSERT_TRUE(draft->setParameter("angle", std::atan(0.06)));
    part.featureTree().markChanged();
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage(),
              "Feature 'Draft' failed: two pieces of the part would run into one another");
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(massOf(*part.solid()), 2000.0, 1e-6);
}

// What cannot be hollowed or leaned fails its feature with the reason, and the part before it is
// as it was.
TEST(ExactBuild, ARefusedShellOrDraftSaysWhy) {
    Document part;
    addBox(part, "box", Vec3(20, 10, 10), Vec3());
    auto* shell = addShell(part, "shell", 6.0, {"box/top"});
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage().rfind("Feature 'Shell' failed: ", 0), 0u)
        << part.lastBuildMessage();
    EXPECT_NE(part.lastBuildMessage().find("thick"), std::string::npos) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(massOf(*part.solid()), 2000.0, 1e-9);
    ASSERT_TRUE(shell->setParameter("thickness", 2.0));
    part.featureTree().markChanged();
    EXPECT_NEAR(massOf(exactPart(part)), 2000.0 - 16 * 6 * 8, 1e-9);

    // Its sides lean in until they meet below its top.
    addDraft(part, -0.7);
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.lastBuildMessage().rfind("Feature 'Draft' failed: ", 0), 0u)
        << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(massOf(*part.solid()), 2000.0 - 16 * 6 * 8, 1e-9);
}

// The wall of a hollow is drawn as finely as the face it stands inside: how finely a feature was
// asked to be drawn is how finely all that is made of its faces is.
TEST(ExactBuild, AHollowsWallIsDrawnAsFinelyAsItsPart) {
    for (const std::size_t segments : {48u, 90u}) {
        SCOPED_TRACE(segments);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        auto rod = PrimitiveFeature::makeCylinder(10.0, 12.0);
        rod->restoreFeatureID("rod");
        ASSERT_TRUE(rod->setParameter("segments", static_cast<double>(segments)));
        add(part, std::move(rod));
        addShell(part, "shell", 2.0, {"rod/top"});
        addDraft(part, 0.05);
        exactPart(part);
        std::size_t rims = 0;
        for (const auto& edge : part.mesh()->edges) {
            if (edge.tag.find("side") == std::string::npos) continue;
            ++rims;
            const std::size_t chords = edge.points.size() / 3 - 1;
            EXPECT_GE(chords, segments) << edge.tag;
            EXPECT_LE(chords, 2 * segments) << edge.tag;
        }
        EXPECT_EQ(rims, 4u) << "each wall's two";
    }
}

// A loft is exact, and so is what is rounded of it (stage 7).
TEST(ExactBuild, AFilletOfALoftIsExact) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto low = rectangle(0, 0, 10, 10);
    auto high = rectangle(2, 2, 8, 8);
    high->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 10), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    add(part, std::make_unique<hz::doc::LoftFeature>(
                  std::vector<std::shared_ptr<Sketch>>{std::move(low), std::move(high)}));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const double before = massOf(exactPart(part));
    EXPECT_NEAR(before, 10.0 / 3.0 * (100 + 36 + 60), 1e-9);
    std::string edge;
    for (const auto& e : part.solid()->edges()) {
        const Vec3& a = e.halfEdge->origin->point;
        const Vec3& b = e.halfEdge->twin->origin->point;
        if (a.z == 0.0 && b.z == 0.0 && a.y == 0.0 && b.y == 0.0) edge = e.topoId.tag();
    }
    add(part, std::make_unique<hz::doc::FilletFeature>(named({edge}), 1.0));
    // The section of the edge's blend, along the 10 of it at least and no more than its ends lean
    // in by.
    const double lean = std::atan2(2.0, 10.0);
    const double turn = kPi / 2 + lean;
    const double removed = std::tan(turn / 2) - turn / 2;
    const double after = massOf(exactPart(part));
    EXPECT_LT(after, before - 9.0 * removed);
    EXPECT_GT(after, before - 10.0 * removed);
}

// A loft along guides follows them when they are drawn anew, and what is made of it follows that:
// a hole down its middle, and its hollow.
TEST(ExactBuild, ALoftFollowsItsGuides) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    // Out by 5 halfway, and in by as much: turned round the axis, as round as the ends are.
    const double r = 42.5;
    const double half = std::asin(20.0 / r);
    const auto arc = [&](double way, bool isOut) {
        const double beyond = isOut ? 27.5 : 47.5;
        const bool isRight = (way > 0.0) == isOut;
        return std::make_shared<hz::draft::DraftArc>(
            Vec2(isOut ? -way * beyond : way * beyond, 20.0), r, (isRight ? 0.0 : kPi) - half,
            (isRight ? 0.0 : kPi) + half);
    };
    const auto guides = std::make_shared<Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    for (const double way : {1.0, -1.0}) guides->addEntity(arc(way, true));
    auto loft = std::make_unique<hz::doc::LoftFeature>(
        std::vector<std::shared_ptr<Sketch>>{on(circle(0, 0, 10), 0), on(circle(0, 0, 10), 40)},
        std::vector<std::shared_ptr<Sketch>>{guides});
    loft->restoreFeatureID("vase");
    add(part, std::move(loft));
    // The integral of the square of how far out it is, c + sqrt(r^2 - z^2), or that taken from c.
    const auto within = [&](double c, double way, double wall) {
        const double by = r - way * wall;  // of its hollow, whose sides are as far from it all over
        const double under = 20 * std::sqrt(by * by - 400) + by * by * std::asin(20 / by);
        return kPi * (40 * c * c + way * 2 * c * under + 40 * by * by - 2 * 8000.0 / 3.0);
    };
    const double vase = within(-27.5, 1.0, 0.0), waist = within(47.5, -1.0, 0.0);
    EXPECT_NEAR(massOf(exactPart(part)), vase, 1e-6 * vase);
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    add(part, HoleFeature::make("vase/cap_top", Vec3(0, 0, 40), 4.0, 40.0));
    EXPECT_NEAR(massOf(exactPart(part)), vase - 160 * kPi, 1e-6 * vase);

    // Drawn anew, in the place of the others.
    while (!guides->entities().empty()) guides->removeEntity(guides->entities().front()->id());
    for (const double way : {1.0, -1.0}) guides->addEntity(arc(way, false));
    EXPECT_NEAR(massOf(exactPart(part)), waist - 160 * kPi, 1e-6 * waist);

    // Hollowed by 1, open at both ends.
    part.featureTree().removeFeature(1);
    using hz::topo::TopologyID;
    add(part, std::make_unique<hz::doc::ShellFeature>(
                  1.0, std::vector<TopologyID>{TopologyID::fromTag("vase/cap_top"),
                                               TopologyID::fromTag("vase/cap_bottom")}));
    EXPECT_NEAR(massOf(exactPart(part)), waist - within(47.5, -1.0, 1.0), 1e-5 * waist);

    // One that no longer reaches a section says so.
    guides->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(3, 0), Vec2(3, 40)));
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_NE(part.lastBuildMessage().find("guide 1 (curve 3)"), std::string::npos)
        << part.lastBuildMessage();
}

// A part with a loft and a sweep is exact through every feature after them, as before them: each
// volume is its closed form.
TEST(ExactBuild, APartStaysExactThroughLoftsAndSweeps) {
    // A plate, a pyramid's frustum on it, and a handle beside that, half a ring.
    Document part;
    addBox(part, "plate", Vec3(60, 40, 10), Vec3());
    auto loft = std::make_unique<hz::doc::LoftFeature>(std::vector<std::shared_ptr<Sketch>>{
        on(rectangle(5, 10, 25, 30), 10), on(rectangle(10, 15, 20, 25), 25)});
    loft->setOperation(BodyOperation::Join);
    loft->restoreFeatureID("boss");
    add(part, std::move(loft));
    double volume = 24000 + 15.0 / 3.0 * (400 + 100 + 200);
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    const auto ring = std::make_shared<Sketch>(
        hz::draft::SketchPlane(Vec3(45, 20, 10), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    ring->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 6.0, 0.0, kPi));
    auto handle = std::make_unique<hz::doc::SweepFeature>(on(circle(51, 20, 1), 10), ring);
    handle->setOperation(BodyOperation::Join);
    handle->restoreFeatureID("handle");
    add(part, std::move(handle));
    volume += kPi * 6 * kPi;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    // A hole down through the frustum and the plate, a round and a bevel, a slot swept out of the
    // plate, and a second one of it all.
    add(part, HoleFeature::make("boss/cap_top", Vec3(15, 20, 25), 4.0, 25.0));
    volume -= 100 * kPi;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    add(part, std::make_unique<hz::doc::FilletFeature>(named({"plate/edge:front|left"}), 2.0));
    volume -= (4 - kPi) * 10;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    add(part, std::make_unique<hz::doc::ChamferFeature>(named({"plate/edge:back|right"}), 2.0));
    volume -= 20;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    const auto across = std::make_shared<Sketch>(
        hz::draft::SketchPlane(Vec3(35, -1, 0), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    across->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(0, 42)));
    auto tenon = rectangle(-1, 8, 1, 12);
    tenon->setPlane(hz::draft::SketchPlane(Vec3(35, -1, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    auto slot = std::make_unique<hz::doc::SweepFeature>(tenon, across);
    slot->setOperation(BodyOperation::Cut);
    add(part, std::move(slot));
    volume -= 2 * 2 * 40;
    EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    add(part, PatternFeature::makeLinear(Vec3(0, 1, 0), 50.0, 2));
    EXPECT_NEAR(massOf(exactPart(part)), 2 * volume, 2e-9 * volume);

    // A frustum hollowed, open at its top: its walls lean by a third, so within them it is one too.
    Document cup;
    cup.setType(hz::doc::DocumentType::Part);
    auto body = std::make_unique<hz::doc::LoftFeature>(std::vector<std::shared_ptr<Sketch>>{
        on(rectangle(-10, -10, 10, 10), 0), on(rectangle(-5, -5, 5, 5), 15)});
    body->restoreFeatureID("body");
    add(cup, std::move(body));
    addShell(cup, "shell", 1.0, {"body/cap_top"});
    const auto section = [](double z) {
        const double wide = 2 * (10 - z / 3 - std::sqrt(10.0) / 3);
        return wide * wide;
    };
    volume = 3500 - 14.0 / 6.0 * (section(1) + 4 * section(8) + section(15));
    EXPECT_NEAR(massOf(exactPart(cup)), volume, 1e-9 * volume);
}

// A loft through three sections or more is smooth, unless it is set to go straight from each to the
// next: a choice that through two changes nothing, there being one way.
TEST(ExactBuild, ALoftGoesSmoothlyOrStraight) {
    const std::vector<std::shared_ptr<Sketch>> sections{on(rectangle(-5, -5, 5, 5), 0),
                                                        on(rectangle(-10, -10, 10, 10), 15),
                                                        on(rectangle(-5, -5, 5, 5), 30)};
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto* loft = add(part, std::make_unique<hz::doc::LoftFeature>(sections));
    EXPECT_EQ(loft->between(), hz::model::exact::Between::Smooth);
    EXPECT_EQ(loft->parameterKind("between"), hz::doc::Feature::ParameterKind::Choice);
    const std::vector<std::string> choices = loft->parameterChoices("between");
    ASSERT_EQ(choices.size(), 2u);
    EXPECT_EQ(choices.at(static_cast<std::size_t>(loft->parameters().at("between"))), "Smooth");
    const hz::topo::Solid& smooth = exactPart(part);
    EXPECT_EQ(smooth.faceCount(), 6u);
    // Its half width is the parabola 5 + 5 (1 - t^2), t from -1 to 1 up it: 25 (2 - t^2)^2 * 4.
    const double curved = 100.0 * 15.0 * 2.0 * (4.0 - 4.0 / 3.0 + 1.0 / 5.0);
    EXPECT_NEAR(massOf(smooth), curved, 1e-9 * curved);

    EXPECT_FALSE(loft->setParameter("between", 0.5));
    EXPECT_FALSE(loft->setParameter("between", 2.0));
    ASSERT_TRUE(loft->setParameter("between", 0.0));
    EXPECT_EQ(loft->between(), hz::model::exact::Between::Straight);
    EXPECT_EQ(choices.at(static_cast<std::size_t>(loft->parameters().at("between"))),
              "Straight between sections");
    const hz::topo::Solid& straight = exactPart(part);
    EXPECT_EQ(straight.faceCount(), 10u);
    EXPECT_NEAR(massOf(straight), 7000.0, 1e-9 * 7000.0);

    EXPECT_TRUE(loft->usesParameter("between", loft->parameters()));
    const hz::doc::LoftFeature through({sections[0], sections[1]});
    EXPECT_FALSE(through.usesParameter("between", through.parameters()));
}

// A loft goes to a point past its last section, or from one before its first, and with one of those
// through a single section: a pyramid, a dome where it is rounded, and a tip drawn aside. Which it
// is, and where the point is, are parameters that are set in any order and undone at once.
TEST(ExactBuild, ALoftComesToAPoint) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto* loft = add(part, std::make_unique<hz::doc::LoftFeature>(
                               std::vector<std::shared_ptr<Sketch>>{rectangle(0, 0, 10, 10)}));
    loft->restoreFeatureID("spire");
    const auto set = [&](const std::map<std::string, double>& values) {
        part.undoStack().push(std::make_unique<hz::doc::EditFeatureCommand>(part, loft, values));
    };
    const auto volumeIs = [&](double volume) {
        EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
    };
    const auto uses = [&](const char* name) {
        return loft->usesParameter(name, loft->parameters());
    };
    EXPECT_FALSE(part.rebuildModel()) << "one section and no point";
    EXPECT_FALSE(uses("stopHeight"));
    EXPECT_EQ(loft->parameterKind("stop"), hz::doc::Feature::ParameterKind::Choice);
    EXPECT_EQ(loft->parameterKind("stopHeight"), hz::doc::Feature::ParameterKind::Length);
    EXPECT_EQ(loft->parameterChoices("start").front(), "At the first section");
    EXPECT_EQ(loft->parameterChoices("stop"),
              (std::vector<std::string>{"At the last section", "At a sharp point",
                                        "At a rounded point"}));

    set({{"stop", 1}, {"stopHeight", 12}});
    volumeIs(100 * 12 / 3.0);
    EXPECT_TRUE(uses("stopHeight"));
    EXPECT_FALSE(uses("startHeight"));
    EXPECT_FALSE(uses("between"));
    for (const std::string& name : faceNames(*part.solid())) {
        EXPECT_TRUE(name == "spire/cap_bottom" || (name.rfind("spire/lofted:e", 0) == 0 &&
                                                   name.find("/level:end") != std::string::npos))
            << name;
    }
    EXPECT_EQ(part.solid()->faceCount(), 5u);
    // Aside it is as large, with its tip there.
    set({{"stopX", 3}, {"stopY", -2}});
    volumeIs(100 * 12 / 3.0);
    double off = 1.0;
    for (const auto& v : part.solid()->vertices()) {
        off = std::min(off, (v.point - Vec3(8, 3, 12)).length());
    }
    EXPECT_LT(off, 1e-9);
    // Each outline of a dome is smaller by the root of 1 - t^2, t the way up it.
    set({{"stop", 2}});
    volumeIs(100 * 12 * 2 / 3.0);
    set({{"between", 0}, {"start", 1}, {"startHeight", 6}});
    volumeIs(100 * 12 * 2 / 3.0 + 100 * 6 / 3.0);
    EXPECT_EQ(part.solid()->faceCount(), 8u) << "and no cap";
    EXPECT_TRUE(uses("between"));
    EXPECT_TRUE(loft->ends().start && loft->ends().end && loft->ends().end->isRounded);
    for (const double volume : {800.0, 400.0, 400.0}) {
        part.undoStack().undo();
        volumeIs(volume);
    }
    part.undoStack().undo();
    EXPECT_FALSE(loft->ends().end);
    EXPECT_FALSE(part.rebuildModel());

    const auto before = loft->parameters();
    EXPECT_EQ(hz::doc::refusedParameters(*loft, {{"start", 3},
                                                 {"startHeight", 0},
                                                 {"startX", std::nan("")},
                                                 {"stop", 0.5},
                                                 {"stopZ", 1},
                                                 {"stopY", 4}}),
              (std::vector<std::string>{"start", "startHeight", "startX", "stop", "stopZ"}));
    EXPECT_EQ(loft->parameters(), before);
}

// What is made of a loft that comes to a point is as exact: a tube with a round end, hollowed from
// its flat one, is a smaller one within it; and a dimple of half a ball in a plate, filled again.
TEST(ExactBuild, APartStaysExactThroughALoftToAPoint) {
    const auto round = [](double r, double height) {
        return kPi * r * r * height + 2.0 / 3.0 * kPi * r * r * r;
    };
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto loft = std::make_unique<hz::doc::LoftFeature>(
        std::vector<std::shared_ptr<Sketch>>{on(circle(0, 0, 5), 0), on(circle(0, 0, 5), 20)});
    loft->setEnds({{}, hz::model::LoftPoint{5.0, {}, true}});
    loft->restoreFeatureID("tube");
    add(part, std::move(loft));
    EXPECT_NEAR(massOf(exactPart(part)), round(5, 20), 1e-9 * round(5, 20));
    EXPECT_EQ(part.solid()->faceCount(), 3u);
    addShell(part, "shell", 1.0, {"tube/cap_bottom"});
    const double wall = round(5, 20) - round(4, 20);
    EXPECT_NEAR(massOf(exactPart(part)), wall, 1e-9 * wall);

    Document plate;
    addBox(plate, "plate", Vec3(40, 40, 10), Vec3());
    auto dimple = std::make_unique<hz::doc::LoftFeature>(
        std::vector<std::shared_ptr<Sketch>>{on(circle(20, 20, 6), 10)});
    dimple->setEnds({{}, hz::model::LoftPoint{-6.0, {}, true}});
    dimple->setOperation(BodyOperation::Cut);
    dimple->restoreFeatureID("dimple");
    add(plate, std::move(dimple));
    EXPECT_NEAR(massOf(exactPart(plate)), 16000 - 144 * kPi, 1e-9 * 16000);
    auto fill = std::make_unique<hz::doc::LoftFeature>(
        std::vector<std::shared_ptr<Sketch>>{on(circle(20, 20, 6), 10)});
    fill->setEnds({hz::model::LoftPoint{6.0, {}, true}, {}});
    fill->setOperation(BodyOperation::Join);
    fill->restoreFeatureID("fill");
    add(plate, std::move(fill));
    EXPECT_NEAR(massOf(exactPart(plate)), 16000, 1e-9 * 16000);
}

// A sweep goes along every curve of its path, a spline too, in whatever order and whichever way
// round they were drawn, and is refused where the path has a gap, which it names.
TEST(ExactBuild, ASweepFollowsItsWholePath) {
    const Vec2 a(0, 0), b(0, 12), c(10, 30), d(10, 40);
    const std::vector<std::shared_ptr<hz::draft::DraftEntity>> curves{
        std::make_shared<hz::draft::DraftLine>(a, b),
        std::make_shared<hz::draft::DraftSpline>(
            std::vector<Vec2>{{0, 6}, b, {0, 18}, {10, 24}, c, {10, 36}}),
        std::make_shared<hz::draft::DraftLine>(d, c)};
    double first = 0.0;
    std::vector<std::vector<std::size_t>> orders{{0, 1, 2}, {2, 0, 1}, {1, 2, 0}, {0, 2}};
    for (const auto& order : orders) {
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        const auto path =
            std::make_shared<Sketch>(hz::draft::SketchPlane(Vec3(), Vec3(0, -1, 0), Vec3(1, 0, 0)));
        for (const std::size_t i : order) path->addEntity(curves[i]);
        add(part, std::make_unique<hz::doc::SweepFeature>(on(rectangle(-1, -1, 1, 1), 0), path));
        if (order.size() < curves.size()) {
            EXPECT_FALSE(part.rebuildModel());
            EXPECT_NE(part.lastBuildMessage().find("(0, 12)"), std::string::npos)
                << part.lastBuildMessage();
            continue;
        }
        const double volume = massOf(exactPart(part));
        // Each section of the profile's middle on the path: its area times the path's length.
        if (first == 0.0) first = volume;
        EXPECT_NEAR(volume, first, 1e-9 * first);
        EXPECT_GT(volume, 4 * (22 + std::hypot(10.0, 18.0)));
        EXPECT_LT(volume, 4 * (22 + 28));
    }
}

// A sweep is drawn as finely as it asks, by its count of chords a turn or by how far one may be
// off; its faces, and its volume, are the same.
TEST(ExactBuild, ASweepIsDrawnAsFinelyAsItAsks) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const auto path =
        std::make_shared<Sketch>(hz::draft::SketchPlane(Vec3(), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    path->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(0, 10)));
    auto* sweep = add(part, std::make_unique<hz::doc::SweepFeature>(on(circle(0, 0, 5), 0), path));
    sweep->restoreFeatureID("sweep");
    const auto round = [&](const std::string& parameter, double value) {
        EXPECT_TRUE(sweep->setParameter(parameter, value));
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_EQ(exact.faceCount(), 3u);
        EXPECT_NEAR(massOf(exact), 250 * kPi, 1e-9 * 250 * kPi);
        std::size_t chords = 0;
        for (const auto& edge : part.mesh()->edges) {
            chords = std::max(chords, edge.points.size() / 3 - 1);
        }
        return chords;
    };
    for (const std::size_t count : {16u, 48u}) {
        const std::size_t chords = round("segments", static_cast<double>(count));
        EXPECT_GE(chords, count);
        EXPECT_LE(chords, std::max<std::size_t>(32, 2 * count));
    }
    const std::size_t fine = round("chordTolerance", 1e-3);
    EXPECT_GT(fine, 100u);
    EXPECT_LE(5 * (1 - std::cos(kPi / static_cast<double>(fine))), 1e-3);
}

// A sketch on the floor of a pocket follows it.
TEST(ExactBuild, ASketchOnACutFace) {
    Document part;
    plate(part);
    auto pocket = extrude(rectangle(5, 5, 35, 25), 4.0, BodyOperation::Cut);
    pocket->sketch()->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 6), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    ExtrudeFeature* cut = add(part, std::move(pocket));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const std::string floor = cut->featureID() + "/cap_bottom";
    const auto plane = hz::model::planeOfFace(*part.solid(), floor);
    ASSERT_TRUE(plane.has_value());
    EXPECT_NEAR(plane->origin.z, 6.0, 1e-12);
    auto boss = std::make_unique<ExtrudeFeature>(circle(0, 0, 3), Vec3(0, 0, 1), 10.0);
    boss->sketch()->setPlane(hz::draft::SketchPlane(plane->origin, plane->normal, Vec3(1, 0, 0)));
    boss->sketch()->setFace(floor);
    boss->setOperation(BodyOperation::Join);
    add(part, std::move(boss));
    EXPECT_NEAR(massOf(exactPart(part)), 12000.0 - 30.0 * 20.0 * 4.0 + kPi * 9.0 * 10.0, 1e-6);
    // The pocket deeper, its floor lower: the boss goes with it.
    cut->sketch()->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 4), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    ASSERT_TRUE(cut->setParameter("distance", 6.0));
    part.featureTree().markChanged();
    EXPECT_NEAR(massOf(exactPart(part)), 12000.0 - 30.0 * 20.0 * 6.0 + kPi * 9.0 * 10.0, 1e-6);
    double top = 0.0;
    for (const auto& v : part.solid()->vertices()) top = std::max(top, v.point.z);
    EXPECT_NEAR(top, 14.0, 1e-9);
}

// The rim of a hole projected into a sketch is the circle it is, whatever the hole's fineness;
// and on a slanted plane, where it is no circle, a line of points on it.
TEST(ExactBuild, AProjectedRimIsACircle) {
    for (const int segments : {8, 32, 512}) {
        SCOPED_TRACE(segments);
        Document part;
        const std::string id = plate(part)->featureID();
        auto hole = HoleFeature::make(id + "/cap_top", Vec3(15, 12, 10), 6.0, 5.0);
        ASSERT_TRUE(hole->setParameter("extent", 1));
        ASSERT_TRUE(hole->setParameter("segments", segments));
        const std::string drill = add(part, std::move(hole))->featureID();
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        const std::string rim = hz::model::edgeNameBetween(id + "/cap_top", drill + "/wall");
        std::string why;
        const auto drawn = hz::model::projectEdge(std::vector<const hz::topo::Solid*>{part.solid()},
                                                  rim, hz::draft::SketchPlane(), &why);
        ASSERT_NE(drawn, nullptr) << why;
        const auto* ring = dynamic_cast<const hz::draft::DraftCircle*>(drawn.get());
        ASSERT_NE(ring, nullptr);
        EXPECT_NEAR(ring->radius(), 3.0, 1e-12);
        EXPECT_NEAR(ring->center().x, 15.0, 1e-12);
        EXPECT_NEAR(ring->center().y, 12.0, 1e-12);

        // In a build: a ring of the rim's circle and one drawn round it, stood on the plate.
        auto sketch = std::make_shared<Sketch>();
        auto projected = drawn->clone();
        projected->setSourceEdge(rim);
        sketch->addEntity(std::move(projected));
        sketch->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(15, 12), 5.0));
        add(part, extrude(sketch, 20.0, BodyOperation::Join));
        const double volume = 12000.0 - kPi * 90.0 + kPi * (25.0 - 9.0) * 10.0;
        EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
    }
}

// The exact part is one at any fineness of its features: its faces, their names, its mass, bit for
// bit; and the time its Booleans take is one too.
TEST(ExactBuild, SegmentsDoNotChangeTheResult) {
    struct Made {
        std::set<std::string> faces;
        std::set<std::string> edges;
        double mass = 0.0;
        double seconds = 1e300;
    };
    const auto made = [](int segments) {
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        const auto named = [segments](auto feature, const char* id) {
            feature->restoreFeatureID(id);
            EXPECT_TRUE(feature->setParameter("segments", segments));
            return feature;
        };
        // One sketch line's id is as good as another's: the profiles are the same in each part.
        static const auto turned = rectangle(0, 0, 10, 4);
        static const auto post = circle(0, 0, 3);
        add(part, named(revolve(turned, 2 * kPi, BodyOperation::NewBody), "revolve_1"));
        auto up = std::make_unique<ExtrudeFeature>(post, Vec3(0, 0, 1), 20.0);
        up->setOperation(BodyOperation::Join);
        add(part, named(std::move(up), "extrude_1"));
        auto ball = PrimitiveFeature::makeSphere(4.0);
        ball->setOperation(BodyOperation::Cut);
        EXPECT_TRUE(ball->setVector("basePoint", Vec3(9, 2, 3)));
        add(part, named(std::move(ball), "primitive_1"));

        Made out;
        for (int k = 0; k < 5; ++k) {
            hz::doc::BuiltPart built;
            const auto start = std::chrono::steady_clock::now();
            for (std::size_t f = 0; f < part.featureTree().featureCount(); ++f) {
                const auto& feature = *part.featureTree().feature(f);
                std::string why;
                auto body = feature.body(built.context(), &why);
                EXPECT_EQ(built.combine(feature, std::move(body), &why), hz::doc::Applied::Done)
                    << why;
            }
            const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
            out.seconds = std::min(out.seconds, took.count());
            if (k > 0) continue;
            for (const hz::topo::Solid* body : built.bodies()) {
                out.mass += massOf(*body);
                for (const auto& face : body->faces()) out.faces.insert(face.topoId.tag());
                for (const auto& edge : body->edges()) out.edges.insert(edge.topoId.tag());
            }
        }
        return out;
    };
    const Made coarse = made(8);
    const Made fine = made(512);
    EXPECT_EQ(coarse.faces, fine.faces);
    EXPECT_EQ(coarse.edges, fine.edges);
    EXPECT_EQ(coarse.mass, fine.mass);
    EXPECT_GT(coarse.mass, 0.0);
#if HZ_TIME_LIMITS
    EXPECT_LT(fine.seconds, 2.0 * coarse.seconds);
#endif
}

// What the exact Boolean refuses fails with its reason, at the feature that asked for it, and the
// part is as it was before it: here a join whose cylinder comes out of the box's side by a few
// millionths of its size, and what a block shares with one it meets by as little.
TEST(ExactBuild, ARefusalNamesTheFeatureAndTheReason) {
    struct Case {
        BodyOperation operation;
        std::shared_ptr<Sketch> profile;
        const char* what;
    };
    for (const Case& c :
         {Case{BodyOperation::Join, circle(7 + 5e-6, 5, 3), "the join"},
          Case{BodyOperation::Intersect, rectangle(10 - 5e-6, 0, 20, 10), "the intersection"}}) {
        SCOPED_TRACE(c.what);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(0, 0, 10, 10), 10.0, BodyOperation::NewBody));
        add(part, extrude(c.profile, 10.0, c.operation));
        EXPECT_FALSE(part.rebuildModel());
        EXPECT_EQ(part.failedFeatureIndex(), 1);
        const std::string said = "Feature 'Extrude' failed: " + std::string(c.what) +
                                 " could not be made: a part of face ";
        EXPECT_EQ(part.lastBuildMessage().rfind(said, 0), 0u) << part.lastBuildMessage();
        EXPECT_NE(
            part.lastBuildMessage().find("/cap_bottom is thinner than can be told, near (10, 5, "),
            std::string::npos)
            << part.lastBuildMessage();
        ASSERT_NE(part.solid(), nullptr) << "the part before it";
        EXPECT_NEAR(massOf(*part.solid()), 1000.0, 1e-9);
    }
}

// Bosses and bores that touch the edge of the face they are on: as wide as their bar, tangent to
// one side of it or to a round rim, or to each other.
TEST(ExactBuild, WhatTouchesAnEdgeIsBuilt) {
    const auto at = [](std::shared_ptr<Sketch> sketch, double z, double height,
                       BodyOperation operation) {
        sketch->setPlane(hz::draft::SketchPlane(Vec3(0, 0, z), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        return extrude(std::move(sketch), height, operation);
    };
    const auto check = [](Document& part, double volume, const std::string& what) {
        SCOPED_TRACE(what);
        EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
        ASSERT_NE(part.mesh(), nullptr);
        EXPECT_FALSE(part.mesh()->indices.empty());
    };
    constexpr BodyOperation kJoin = BodyOperation::Join;
    constexpr BodyOperation kCut = BodyOperation::Cut;
    // On a bar 10 wide: touching one side of it, and both.
    for (const double r : {3.0, 5.0}) {
        const std::string of = ", radius " + std::to_string(r);
        const auto barWith = [&](double z, double height, BodyOperation operation, double change,
                                 const std::string& what) {
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            add(part, extrude(rectangle(0, 0, 40, 10), 10.0, BodyOperation::NewBody));
            add(part, at(circle(20, 10 - r, r), z, height, operation));
            check(part, 4000.0 + change, what + of);
        };
        const double disc = kPi * r * r;
        barWith(10, 5, kJoin, disc * 5, "a boss on a bar");
        barWith(0, 15, kJoin, disc * 5, "a post through a bar");
        barWith(-1, 12, kCut, -disc * 10, "a bore through a bar");
        barWith(0, 10, kCut, -disc * 10, "a bore as deep as its bar");
        barWith(5, 5, kCut, -disc * 5, "a pocket in a bar");
    }
    // On a disc: at its rim, wherever the rim's chords meet, and next to one another.
    for (const double r : {2.0, 5.0, 8.0}) {
        for (const double turn : {0.0, 0.9273, 2.0}) {
            const std::string of =
                ", radius " + std::to_string(r) + ", turned " + std::to_string(turn);
            const auto discWith = [&](double z, double height, BodyOperation operation,
                                      double change, const std::string& what) {
                Document part;
                part.setType(hz::doc::DocumentType::Part);
                add(part, extrude(circle(0, 0, 10), 10.0, BodyOperation::NewBody));
                add(part, at(circle((10 - r) * std::cos(turn), (10 - r) * std::sin(turn), r), z,
                             height, operation));
                check(part, kPi * 1000.0 + change, what + of);
            };
            const double disc = kPi * r * r;
            discWith(10, 5, kJoin, disc * 5, "a pin at a rim");
            discWith(-1, 12, kCut, -disc * 10, "a bore at a rim");
            discWith(5, 5, kCut, -disc * 5, "a pocket at a rim");
        }
    }
    for (const BodyOperation operation : {kJoin, kCut}) {
        Document part;
        plate(part);
        add(part, at(circle(12, 15, 5), operation == kJoin ? 10 : 6, 4, operation));
        add(part, at(circle(20, 15, 3), operation == kJoin ? 10 : 6, 4, operation));
        check(part, 12000.0 + (operation == kJoin ? 1 : -1) * kPi * 34.0 * 4.0, "two that touch");
    }
}

namespace {

/// The chords a turn that a face is drawn with whose feature asks for @p perTurn: never fewer than
/// any other's, 32 at most.
double drawnWith(double perTurn) {
    return std::max(perTurn, 32.0);
}

/// @p shape stood at @p at along @p axis, doing @p operation, drawn with @p perTurn chords a turn.
std::unique_ptr<PrimitiveFeature> stood(std::unique_ptr<PrimitiveFeature> shape, const Vec3& at,
                                        const Vec3& axis, BodyOperation operation,
                                        double perTurn = 0.0) {
    shape->setVector("basePoint", at);
    shape->setVector("axisDirection", axis);
    shape->setOperation(operation);
    if (perTurn > 0.0) shape->setParameter("segments", perTurn);
    return shape;
}

}  // namespace

// Pointed a hair off straight down, as a turned part's axis comes out: it stands below its base.
TEST(ExactBuild, AShapePointedAHairOffDownStandsBelowItsBase) {
    for (const double off : {0.0, 5e-8, 1e-5}) {
        SCOPED_TRACE(off);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, stood(PrimitiveFeature::makeCylinder(2, 5), {0, 0, 0}, {off, 0, -1},
                        BodyOperation::NewBody));
        exactPart(part);
        ASSERT_NE(part.solid(), nullptr);
        for (const auto& corner : part.solid()->vertices()) {
            EXPECT_LE(corner.point.z, 1e-4);
            EXPECT_GE(corner.point.z, -5.0 - 1e-4);
        }
    }
}

// Pockets whose corners just reach a round skin: it is not drawn finer and finer for them.
TEST(ExactBuild, APocketWhoseCornersReachTheSkin) {
    const Vec3 up(0, 0, 1);
    const auto check = [&](std::unique_ptr<PrimitiveFeature> body, const Vec3& size, const Vec3& at,
                           double volume, std::size_t most) {
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, stood(std::move(body), {0, 0, 0}, up, BodyOperation::NewBody));
        add(part,
            stood(PrimitiveFeature::makeBox(size.x, size.y, size.z), at, up, BodyOperation::Cut));
        EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
        ASSERT_NE(part.solid(), nullptr);
        EXPECT_LT(hz::drawn::triangles(*part.mesh()), most);
        EXPECT_NE(part.mesh(), nullptr);
    };
    const double rod = kPi * 50.0 * 50.0 * 40.0;
    {
        SCOPED_TRACE("one corner");
        check(PrimitiveFeature::makeCylinder(50, 40), {30, 40, 40}, {0, 0, 10}, rod - 36000.0, 400);
    }
    {
        SCOPED_TRACE("all four");
        check(PrimitiveFeature::makeCylinder(50, 40), {60, 80, 40}, {-30, -40, 10}, rod - 144000.0,
              400);
    }
    {
        SCOPED_TRACE("a hollow in a ball");
        check(PrimitiveFeature::makeSphere(30), {10, 10, 20}, {10, 10, -10}, 36000.0 * kPi - 2000.0,
              5000);
    }
}

// What touches a round skin from inside, at one point of it: the part and what the cut took are the
// whole body again, and drawn as such at any fineness.
TEST(ExactBuild, AHoleThatTouchesASkinFromInside) {
    struct Case {
        const char* what;
        std::function<std::unique_ptr<PrimitiveFeature>()> body;
        double volume, radius;
        Vec3 at;
    };
    const double ball = kPi * 500.0 / 3.0;
    const std::vector<Case> cases = {
        {"a ball's side", [] { return PrimitiveFeature::makeSphere(5); }, ball, 2.0, {3, 0, 0}},
        {"its pole", [] { return PrimitiveFeature::makeSphere(5); }, ball, 1.0, {0, 0, -4}},
        {"its side, from end to end",
         [] { return PrimitiveFeature::makeSphere(5); },
         ball,
         2.0,
         {3, -8, 0}},
    };
    for (const Case& c : cases) {
        for (const double perTurn : {16.0, 32.0, 90.0}) {
            SCOPED_TRACE(std::string(c.what) + ", at " + std::to_string(perTurn));
            const auto with = [&](BodyOperation operation) {
                Document part;
                part.setType(hz::doc::DocumentType::Part);
                add(part, stood(c.body(), {0, 0, 0}, {0, 0, 1}, BodyOperation::NewBody, perTurn));
                add(part, stood(PrimitiveFeature::makeCylinder(c.radius, 16), c.at, {0, 1, 0},
                                operation, perTurn));
                const double volume = massOf(exactPart(part));
                EXPECT_LT(hz::drawn::triangles(*part.mesh()),
                          static_cast<std::size_t>(4.0 * drawnWith(perTurn) * drawnWith(perTurn)));
                return volume;
            };
            const double left = with(BodyOperation::Cut);
            const double taken = with(BodyOperation::Intersect);
            EXPECT_NEAR(left + taken, c.volume, c.volume * 1e-7);
        }
    }
}

// A hole at a rod's skin whose lowest line touches the rod's foot: its edge runs along the foot's
// rim nearer than the two can be told apart for a good way, on either side of it by the edge's own
// fit. It is drawn so at any fineness.
TEST(ExactBuild, AHoleThatRunsAlongARim) {
    for (const bool cone : {false, true}) {
        for (const double perTurn : {32.0, 100.0, 128.0, 180.0, 256.0, 1000.0}) {
            SCOPED_TRACE(std::string(cone ? "a cone" : "a rod") + " at " + std::to_string(perTurn));
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            if (cone) {
                add(part, stood(PrimitiveFeature::makeCone(3, 2, 3), {4, 3, 4}, {0, 0, -1},
                                BodyOperation::NewBody, perTurn));
                add(part, stood(PrimitiveFeature::makeCylinder(2, 2), {1, 2, 2}, {0, 1, 0},
                                BodyOperation::Join, perTurn));
            } else {
                add(part, stood(PrimitiveFeature::makeCylinder(4, 12), {0, 0, 0}, {0, 0, 1},
                                BodyOperation::NewBody, perTurn));
                add(part, stood(PrimitiveFeature::makeCylinder(2, 16), {4, -8, 2}, {0, 1, 0},
                                BodyOperation::Cut, perTurn));
            }
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            const double volume = cone ? 78.1298737387 : 574.599105767;
            EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-6 * volume);
            EXPECT_NE(part.mesh(), nullptr) << part.partNote();
            EXPECT_NEAR(hz::drawn::volume(*part.mesh()), volume,
                        volume * 25.0 / (perTurn * perTurn));
            EXPECT_LT(hz::drawn::triangles(*part.mesh()),
                      static_cast<std::size_t>(20 * drawnWith(perTurn)));
        }
    }
}

// A pocket that just reaches a rod's side, and a body joined to the rod flush with the pocket's
// floor: at the floor's height the pocket's rim and the joint round the rod touch at one point,
// which both are cut at.
TEST(ExactBuild, ABodyFlushWithAPocketThatReachesTheSide) {
    const Vec3 up(0, 0, 1);
    const double rod = 17000.0 * kPi;
    const double beside = 900.0 * std::acos(1.0 / 3.0) - 10.0 * std::sqrt(800.0);
    const double apart = std::sqrt(2000.0);
    const double lens =
        1800.0 * std::acos(apart / 60.0) - 0.5 * apart * std::sqrt(3600.0 - apart * apart);
    for (const double perTurn : {16.0, 32.0, 64.0, 180.0}) {
        for (const bool round : {false, true}) {
            SCOPED_TRACE(std::string(round ? "a round body, " : "a block, ") +
                         std::to_string(perTurn));
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            add(part, stood(PrimitiveFeature::makeCylinder(30, 20), {0, 0, 0}, up,
                            BodyOperation::NewBody, perTurn));
            add(part, stood(PrimitiveFeature::makeCylinder(10, 20), {0, 20, 10}, up,
                            BodyOperation::Cut, perTurn));
            if (round) {
                add(part, stood(PrimitiveFeature::makeCylinder(30, 10), {20, 40, 0}, up,
                                BodyOperation::Join, perTurn));
            } else {
                add(part, stood(PrimitiveFeature::makeBox(100, 40, 10), {-50, 10, 0}, up,
                                BodyOperation::Join, perTurn));
            }
            const double volume =
                round ? rod + 9000.0 * kPi - 10.0 * lens : rod + 40000.0 - 10.0 * beside;
            EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
            ASSERT_NE(part.solid(), nullptr);
            EXPECT_LT(hz::drawn::triangles(*part.mesh()),
                      static_cast<std::size_t>(24 * drawnWith(perTurn)));
        }
    }
}

// A pin that starts on a ring's own circle and goes straight on where the ring turns away: the two
// faces leave that circle along one another, nearer beside it than the chords they are drawn with
// are deep, however fine those are. They are drawn as one there, and do not cross.
TEST(ExactBuild, APinOnARingsOwnCircle) {
    const double ring = 2.0 * kPi * kPi * 10.0 * 9.0;
    for (const double perTurn : {16.0, 32.0, 48.0, 64.0, 100.0}) {
        for (const BodyOperation operation :
             {BodyOperation::Cut, BodyOperation::Join, BodyOperation::Intersect}) {
            const bool cut = operation == BodyOperation::Cut;
            SCOPED_TRACE((cut                                ? "cut, "
                          : operation == BodyOperation::Join ? "joined, "
                                                             : "shared, ") +
                         std::to_string(perTurn));
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            add(part, stood(PrimitiveFeature::makeTorus(10, 3), {0, 0, 0}, {0, 0, 1},
                            BodyOperation::NewBody, perTurn));
            add(part, stood(PrimitiveFeature::makeCylinder(3, 12), {10, 0, 0}, {0, 1, 0}, operation,
                            perTurn));
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            const double shared = 198.500239;
            const double volume = cut                                ? ring - shared
                                  : operation == BodyOperation::Join ? ring + 108.0 * kPi - shared
                                                                     : shared;
            EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-6 * ring);
            EXPECT_NE(part.mesh(), nullptr) << part.partNote();
            EXPECT_NEAR(hz::drawn::volume(*part.mesh()), volume,
                        volume * 40.0 / (perTurn * perTurn));
            // Not drawn finer for it: a ring of n by n is all there is to it.
            EXPECT_LT(hz::drawn::triangles(*part.mesh()),
                      static_cast<std::size_t>(4.0 * drawnWith(perTurn) * drawnWith(perTurn)));
        }
    }
}

// A groove turned into a plate from below whose sharp tip just reaches the plate's top, all along
// a circle: a disc and a frame that touch there, and are one body no more.
TEST(ExactBuild, AGrooveWhoseTipReachesAFace) {
    for (const double perTurn : {16.0, 32.0, 100.0}) {
        SCOPED_TRACE(perTurn);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, stood(PrimitiveFeature::makeCylinder(20, 10), {0, 0, 0}, {0, 1, 0},
                        BodyOperation::NewBody, perTurn));
        auto groove = revolve(outline({{8, -1}, {14, -1}, {11, 10}}), 2 * kPi, BodyOperation::Cut);
        groove->setParameter("segments", perTurn);
        add(part, std::move(groove));
        // The triangle less what is below the plate, by Pappus: of its sides 11 high and 3 in.
        const double base = 6.0 * 10.0 / 11.0;
        const double volume = 4000.0 * kPi - 2.0 * kPi * 11.0 * 0.5 * base * 10.0;
        EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9 * volume);
        EXPECT_NE(part.mesh(), nullptr) << part.partNote();
        EXPECT_NEAR(hz::drawn::volume(*part.mesh()), volume, volume * 10.0 / (perTurn * perTurn));
    }
}

// What a drill that barely takes a wall leaves at its tip: a cone's sliver whose rim and whose cut
// are one line of the cone's (u, v), each a chord of it.
TEST(ExactBuild, TheSliverADrillsTipLeavesIsShown) {
    for (const double by : {0.04, 0.004}) {
        SCOPED_TRACE(by);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(0, 0, 40, 30), 17.0, BodyOperation::NewBody));
        add(part, stood(PrimitiveFeature::makeCone(2.7, 0.0, 1.6), {20, by - 2.7, 8.5}, {0, 0, -1},
                        BodyOperation::Cut, 32.0));
        exactPart(part);
        EXPECT_NE(part.mesh(), nullptr) << part.partNote();
    }
}

// A cone, a pin and a ring joined, the ring touching the pin's end at one point of its rim.
TEST(ExactBuild, ARimThatTouchesARing) {
    for (const double perTurn : {16.0, 32.0, 100.0}) {
        SCOPED_TRACE(perTurn);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, stood(PrimitiveFeature::makeCone(3, 0, 4), {1, 3, 1}, {0, 0, 1},
                        BodyOperation::NewBody, perTurn));
        add(part, stood(PrimitiveFeature::makeCylinder(1, 1), {1, 4, 4}, {0, -1, 0},
                        BodyOperation::Join, perTurn));
        add(part, stood(PrimitiveFeature::makeTorus(5, 3), {2, 4, 4}, {0, 1, 0},
                        BodyOperation::Join, perTurn));
        const double volume = massOf(exactPart(part));
        ASSERT_NE(part.solid(), nullptr);
        EXPECT_NEAR(hz::drawn::volume(*part.mesh()), volume, volume * 40.0 / (perTurn * perTurn));
        EXPECT_LT(hz::drawn::triangles(*part.mesh()),
                  static_cast<std::size_t>(4.0 * drawnWith(perTurn) * drawnWith(perTurn)));
    }
}

// A rod with a row of holes across it: the corners of each on lines along the rod with the others',
// to within the edges' own fit, and it is drawn with no more triangles for that.
TEST(ExactBuild, ARowOfHolesAcrossARod) {
    struct Row {
        double radius, pitch;
        int count;
    };
    for (const Row& row : {Row{2.0, 5.0, 8}, Row{3.0, 9.0, 15}, Row{3.0, 10.0, 25}}) {
        const double radius = row.radius;
        const double pitch = row.pitch;
        const int count = row.count;
        SCOPED_TRACE(std::to_string(count) + " of radius " + std::to_string(radius));
        const auto rod = [&](int holes) {
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            add(part, extrude(circle(0, 0, 10), pitch * holes, BodyOperation::NewBody));
            auto drawn = std::make_shared<Sketch>(
                hz::draft::SketchPlane(Vec3(0, -20, 0), Vec3(0, 1, 0), Vec3(1, 0, 0)));
            const double way = drawn->plane().localToWorld(Vec2(0, 1)).z;
            for (int i = 0; i < holes; ++i) {
                drawn->addEntity(std::make_shared<hz::draft::DraftCircle>(
                    Vec2(0, way * pitch * (i + 0.5)), radius));
            }
            auto cut = std::make_unique<ExtrudeFeature>(drawn, Vec3(0, 1, 0), 40.0);
            cut->setOperation(BodyOperation::Cut);
            add(part, std::move(cut));
            const double volume = massOf(exactPart(part));
            EXPECT_LT(hz::drawn::triangles(*part.mesh()), static_cast<std::size_t>(600 * holes));
            return volume;
        };
        const double one = rod(1);
        EXPECT_NEAR(rod(count), one * count, one * count * 1e-7);
    }
}

// A tool's face through the line in which a body touches itself: both the faces that touch there
// cross it, in one line of the three.
TEST(ExactBuild, AFaceThroughTheLineABodyTouchesItselfIn) {
    constexpr BodyOperation kJoin = BodyOperation::Join;
    constexpr BodyOperation kCut = BodyOperation::Cut;
    const Vec3 up(0, 0, 1);
    struct Shape {
        std::function<std::unique_ptr<PrimitiveFeature>()> make;
        Vec3 at, axis;
        BodyOperation operation = BodyOperation::Join;
    };
    struct Case {
        const char* what;
        std::vector<Shape> body;
        Shape tool;
        double volume, tools, shared;  ///< of the body, the tool, and both; below 0 where not known
    };
    const auto box = [](double x, double y, double z) {
        return [=] { return PrimitiveFeature::makeBox(x, y, z); };
    };
    const auto rod = [](double r, double h) {
        return [=] { return PrimitiveFeature::makeCylinder(r, h); };
    };
    const auto ring = [](double r, double tube) {
        return [=] { return PrimitiveFeature::makeTorus(r, tube); };
    };
    const double disc = kPi * 900.0;
    const std::vector<Shape> rods = {{rod(30, 100), {0, 0, 0}, up}, {rod(30, 100), {60, 0, 0}, up}};
    const double hoop = 40.0 * kPi * kPi + 90.0 * kPi;
    const std::vector<Case> cases = {
        {"a plate whose hole touches its side, halved through the hole",
         {{box(100, 60, 30), {0, 0, 0}, up}, {rod(20, 60), {50, 20, -10}, up, kCut}},
         {box(200, 100, 100), {50, -20, -20}, up},
         180000.0 - 12000.0 * kPi,
         2e6,
         90000.0 - 6000.0 * kPi},
        {"a tube bored to its side, halved through it",
         {{rod(30, 100), {0, 0, 0}, up}, {rod(20, 120), {0, 10, -10}, up, kCut}},
         {box(200, 100, 200), {0, -50, -50}, up},
         disc * 100.0 - 40000.0 * kPi,
         4e6,
         disc * 50.0 - 20000.0 * kPi},
        {"two rods side by side, halved through both",
         rods,
         {box(200, 100, 200), {-100, 0, -20}, up},
         disc * 200.0,
         4e6,
         disc * 100.0},
        {"two rods side by side, a web from their middle",
         rods,
         {box(60, 30, 50), {0, 0, 20}, up},
         disc * 200.0,
         90000.0,
         disc * 25.0},
        {"two rods side by side, a rod through the line they touch in",
         rods,
         {rod(45, 40), {30, 45, 30}, up},
         disc * 200.0,
         81000.0 * kPi,
         -1.0},
        {"a box and a rod that touches it, halved",
         {{box(60, 60, 60), {0, 0, 0}, up}, {rod(20, 60), {80, 30, 0}, up}},
         {box(200, 60, 100), {-10, -30, -10}, up},
         216000.0 + 24000.0 * kPi,
         1.2e6,
         108000.0 + 12000.0 * kPi},
        {"a pin in a ring's hole, halved where they touch",
         {{ring(5, 2), {0, 0, 0}, up}, {rod(3, 10), {0, 0, -5}, up}},
         {box(20, 20, 20), {-10, -10, 0}, up},
         hoop,
         8000.0,
         0.5 * hoop},
        {"a pin in a ring's hole, turned over, halved where they touch",
         {{ring(5, 2), {0, 0, 0}, up}, {rod(3, 10), {0, 0, 5}, {0, 0, -1}}},
         {box(20, 20, 20), {-10, -10, 0}, up},
         hoop,
         8000.0,
         0.5 * hoop},
        {"a bored rod, a pin on it, and a box flush with where they meet",
         {{rod(30, 20), {30, 30, 40}, {0, 1, 0}},
          {rod(30, 40), {20, 20, 30}, up, kCut},
          {rod(10, 30), {10, 40, 40}, {0, -1, 0}}},
         {box(10, 30, 40), {10, 20, 0}, up},
         -1.0,
         12000.0,
         -1.0},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto with = [&](std::optional<BodyOperation> operation) {
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            for (const Shape& shape : c.body) {
                add(part, stood(shape.make(), shape.at, shape.axis, shape.operation));
            }
            if (operation) add(part, stood(c.tool.make(), c.tool.at, c.tool.axis, *operation));
            SCOPED_TRACE(operation ? static_cast<int>(*operation) : -1);
            return massOf(exactPart(part));
        };
        const double body = with(std::nullopt);
        const double shared = with(BodyOperation::Intersect);
        const double near = 1e-7 * (body + c.tools);
        if (c.volume >= 0.0) {
            EXPECT_NEAR(body, c.volume, near);
        }
        if (c.shared >= 0.0) {
            EXPECT_NEAR(shared, c.shared, near);
        }
        EXPECT_NEAR(with(kCut), body - shared, near);
        EXPECT_NEAR(with(kJoin), body + c.tools - shared, near);
    }
}

// What a cylinder shares with the block it barely runs into: a sliver between two edges, both
// nearer their chords than the display's tolerance.
TEST(ExactBuild, ASliverBetweenTwoEdgesIsShown) {
    for (const double by : {1e-2, 1e-4}) {
        SCOPED_TRACE(by);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(0, 0, 10, 10), 10.0, BodyOperation::NewBody));
        add(part, extrude(circle(13 - by, 5, 3), 10.0, BodyOperation::Intersect));
        const double half = std::acos((3.0 - by) / 3.0);
        const double volume = 10.0 * 9.0 * (half - std::sin(half) * std::cos(half));
        EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-9);
        EXPECT_EQ(part.solid()->faceCount(), 4u);
        EXPECT_NE(part.mesh(), nullptr);
    }
}

// A bore near a round rim leaves a wall thinner than the rim's chords are deep: the rim is drawn
// finer there, or it would show a slit.
TEST(ExactBuild, AWallThinnerThanItsChordsIsKept) {
    for (const double wall : {0.3, 0.03, 0.001}) {
        for (const bool through : {false, true}) {
            SCOPED_TRACE(std::to_string(wall) + (through ? ", through" : ", blind"));
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            add(part, extrude(circle(0, 0, 100), 10.0, BodyOperation::NewBody));
            const double out = 100.0 - wall - 5.0;
            auto bore = circle(out * 0.6, out * 0.8, 5);
            bore->setPlane(
                hz::draft::SketchPlane(Vec3(0, 0, through ? -1 : 5), Vec3(0, 0, 1), Vec3(1, 0, 0)));
            add(part, extrude(std::move(bore), 12.0, BodyOperation::Cut));
            const double volume = kPi * (1e5 - 25.0 * (through ? 10.0 : 5.0));
            EXPECT_NEAR(massOf(exactPart(part)), volume, volume * 1e-9);
            EXPECT_NE(part.mesh(), nullptr);
            // Round it whole: as it is drawn it encloses 1% less at most.
            EXPECT_GT(hz::drawn::volume(*part.mesh()), volume * 0.99);
        }
    }
}

namespace {

/// The exact form of a box from the origin, @p size each way, as an import has it.
std::shared_ptr<const hz::topo::Solid> exactBox(double size) {
    return PrimitiveFeature::makeBox(size, size, size)->body({});
}

}  // namespace

// Part 2's second reading: a sketch of two profiles makes two bodies, and each meets the part on
// its own. They went into the Boolean as one, and where one was clear of the part the Join held it
// twice.
TEST(ExactBuild, EachProfileOfASketchIsABodyOfItsOwn) {
    const auto two = [](double x0, double x1, double y0, double y1, double apart) {
        auto sketch = rectangle(x0, y0, x1, y1);
        const auto second = rectangle(x0 + apart, y0, x1 + apart, y1);
        for (const auto& line : second->entities()) {
            sketch->addEntity(line);
        }
        return sketch;
    };
    const auto at = [](std::shared_ptr<Sketch> sketch, double z) {
        sketch->setPlane(hz::draft::SketchPlane(Vec3(0, 0, z), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        return sketch;
    };
    const auto start = [](Document& part, std::shared_ptr<Sketch> sketch) {
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(std::move(sketch), 10.0, BodyOperation::NewBody));
    };
    Document oneClear;
    start(oneClear, rectangle(0, 0, 10, 10));
    add(oneClear, extrude(at(two(2, 8, 2, 8, 18), 5), 10.0, BodyOperation::Join));
    EXPECT_NEAR(massOf(exactPart(oneClear)), 1000.0 + 180.0 + 360.0, 1e-6);
    EXPECT_EQ(oneClear.solid()->shellCount(), 2u);

    Document onOne;
    start(onOne, two(0, 10, 0, 10, 20));
    add(onOne, extrude(at(rectangle(2, 2, 8, 8), 5), 10.0, BodyOperation::Join));
    EXPECT_NEAR(massOf(exactPart(onOne)), 2000.0 + 180.0, 1e-6);
    EXPECT_EQ(onOne.solid()->shellCount(), 2u);

    Document onEach;
    start(onEach, two(0, 10, 0, 10, 20));
    add(onEach, extrude(at(two(2, 8, 2, 8, 20), 5), 10.0, BodyOperation::Join));
    EXPECT_NEAR(massOf(exactPart(onEach)), 2000.0 + 360.0, 1e-6);
    EXPECT_EQ(onEach.solid()->shellCount(), 2u);

    // A bridge between the two, and a mirror image of what one of them carries.
    Document bridged;
    start(bridged, two(0, 10, 0, 10, 20));
    add(bridged, extrude(at(rectangle(5, 4, 25, 6), 2), 3.0, BodyOperation::Join));
    EXPECT_NEAR(massOf(exactPart(bridged)), 2000.0 + 10.0 * 2.0 * 3.0, 1e-6);
    EXPECT_EQ(bridged.solid()->shellCount(), 1u);
}

// The bodies of one import are joined and cut each on its own too.
TEST(ExactBuild, EachBodyOfAnImportIsABodyOfItsOwn) {
    const auto first = exactBox(10.0);
    ASSERT_NE(first, nullptr);
    auto both = hz::model::Pattern::transformed(*first, hz::math::Mat4::identity());
    hz::model::Pattern::append(*both, *first, hz::math::Mat4::translation(Vec3(20, 0, 0)));
    int number = 0;
    for (auto& face : both->faces()) {
        face.topoId = hz::topo::TopologyID::make("import", "face:" + std::to_string(number++));
    }
    hz::model::nameEdgesLogically(*both);
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    add(part, std::make_unique<hz::doc::ImportedBodyFeature>(
                  std::shared_ptr<const hz::topo::Solid>(std::move(both)), "part.step"));
    add(part, extrude(rectangle(2, 2, 8, 8), 15.0, BodyOperation::Join));
    EXPECT_NEAR(massOf(exactPart(part)), 2000.0 + 36.0 * 5.0, 1e-6);
    EXPECT_EQ(part.solid()->shellCount(), 2u);
    add(part, extrude(rectangle(-1, 4, 31, 6), 4.0, BodyOperation::Cut));
    EXPECT_NEAR(massOf(exactPart(part)), 2180.0 - 2.0 * 10.0 * 2.0 * 4.0, 1e-6);
    EXPECT_EQ(part.solid()->shellCount(), 2u);
}

namespace {

/// A box that counts how often it is made.
class CountsBodies : public hz::doc::ImportedBodyFeature {
public:
    CountsBodies(std::shared_ptr<const hz::topo::Solid> body, int& made)
        : ImportedBodyFeature(std::move(body), "part.step"), m_made(made) {}

    std::unique_ptr<hz::topo::Solid> body(const hz::doc::BuildContext& context,
                                          std::string* reason) const override {
        ++m_made;
        return ImportedBodyFeature::body(context, reason);
    }

private:
    int& m_made;
};

}  // namespace

// A feature's body is made once for it and once for all its copies, however many there are.
TEST(ExactBuild, AFeatureIsNotMadeForEachCopy) {
    const auto body = exactBox(5.0);
    ASSERT_NE(body, nullptr);
    for (const int copies : {2, 12, 60}) {
        SCOPED_TRACE(copies);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        int made = 0;
        auto post = std::make_unique<CountsBodies>(body, made);
        const std::string id = post->featureID();
        add(part, std::move(post));
        auto row = PatternFeature::makeLinear(Vec3(1, 0, 0), 10.0, copies);
        row->setTargets({id});
        add(part, std::move(row));
        EXPECT_NEAR(massOf(exactPart(part)), copies * 125.0, 1e-6);
        EXPECT_EQ(part.solid()->shellCount(), static_cast<std::size_t>(copies));
        EXPECT_LE(made, 2);
    }
}

// A cancel stops a Boolean, and no part is left of the build.
TEST(ExactBuild, ACancelStopsIt) {
    class CancelsAsItIsBuilt : public ExtrudeFeature {
    public:
        CancelsAsItIsBuilt(std::shared_ptr<Sketch> sketch, hz::doc::BuildControl& control)
            : ExtrudeFeature(std::move(sketch), Vec3(0, 0, 1), 20.0), m_control(control) {}
        std::unique_ptr<hz::topo::Solid> body(const hz::doc::BuildContext& context,
                                              std::string* reason) const override {
            auto out = ExtrudeFeature::body(context, reason);
            m_control.cancel = true;
            return out;
        }

    private:
        hz::doc::BuildControl& m_control;
    };
    Document part;
    plate(part);
    hz::doc::BuildControl control;
    auto cut = std::make_unique<CancelsAsItIsBuilt>(circle(15, 12, 3), control);
    cut->setOperation(BodyOperation::Cut);
    add(part, std::move(cut));
    add(part, extrude(circle(30, 12, 3), 20.0, BodyOperation::Cut));
    const auto result = part.featureTree().buildWithDiagnostics(&control);
    EXPECT_TRUE(result.cancelled);
    EXPECT_EQ(result.solid, nullptr);
    EXPECT_EQ(result.shape, nullptr);
}

// Where two bodies overlap, a Boolean of each alone gives them faces of one name: one of the two
// has the next piece's, and a name kept for the first still finds it.
TEST(ExactBuild, BodiesCutApartHaveNamesOfTheirOwn) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    add(part, extrude(rectangle(0, 0, 10, 10), 10.0, BodyOperation::NewBody));
    add(part, extrude(rectangle(5, 0, 15, 10), 10.0, BodyOperation::NewBody));
    const std::string pocket =
        add(part, extrude(rectangle(6, 2, 8, 4), 5.0, BodyOperation::Cut))->featureID();
    const hz::topo::Solid& exact = exactPart(part);
    std::set<std::string> floors;
    for (const std::string& name : faceNames(exact)) {
        if (name.rfind(pocket + "/cap_top", 0) == 0) floors.insert(name);
    }
    EXPECT_EQ(floors.size(), 2u);
    std::set<std::string> edges;
    for (const auto& edge : exact.edges()) {
        EXPECT_TRUE(edges.insert(edge.topoId.tag()).second) << edge.topoId.tag();
    }
}

// ---------------------------------------------------------------------------
// Patterns, mirror and Combine Bodies
// ---------------------------------------------------------------------------

namespace {

/// What @p part builds, in a row's @p count copies of its feature @p of, @p spacing apart along x.
PatternFeature* repeat(Document& part, const std::string& of, double spacing, int count,
                       std::vector<int> left = {}) {
    auto pattern = PatternFeature::makeLinear(Vec3(1, 0, 0), spacing, count, std::move(left));
    if (!of.empty()) pattern->setTargets({of});
    return add(part, std::move(pattern));
}

/// The area a row of @p n circles of radius @p r, @p apart from one to the next, covers.
double rowOfCircles(int n, double r, double apart) {
    const double lens =
        2 * r * r * std::acos(apart / (2 * r)) - apart / 2 * std::sqrt(4 * r * r - apart * apart);
    return n * kPi * r * r - (n - 1) * lens;
}

}  // namespace

// A hundred holes: one cylinder each, named for its place in the grid, and the volume in closed
// form. They are cut together: one at a time, every cut goes through all the plate has by then.
TEST(ExactBuild, AGridOfHoles) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const std::string id =
        add(part, extrude(rectangle(0, 0, 200, 200), 10.0, BodyOperation::NewBody))->featureID();
    auto hole = HoleFeature::make(id + "/cap_top", Vec3(10, 10, 10), 4.0, 5.0);
    ASSERT_TRUE(hole->setParameter("extent", 1));
    const std::string drill = add(part, std::move(hole))->featureID();
    auto* pattern = repeat(part, drill, 20.0, 10);
    ASSERT_TRUE(pattern->setSecondDirection(Vec3(0, 1, 0), 20.0, 10));
    const auto began = std::chrono::steady_clock::now();
    const hz::topo::Solid& exact = exactPart(part);
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - began;
    EXPECT_EQ(exact.faceCount(), 106u);
    EXPECT_EQ(exact.shellCount(), 1u);
    const double volume = 400000.0 - 4000.0 * kPi;
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    // Instance 37 of the grid: column 7 of row 3.
    const std::string copy = "/" + pattern->featureID() + ":37";
    const hz::topo::Face* wall = hz::model::findFace(exact, drill + "/wall" + copy);
    ASSERT_NE(wall, nullptr);
    const auto* cylinder = dynamic_cast<const hz::geo::Cylinder*>(wall->exactSurface.get());
    ASSERT_NE(cylinder, nullptr);
    EXPECT_NEAR(cylinder->frame().origin.x, 150.0, 1e-9);
    EXPECT_NEAR(cylinder->frame().origin.y, 70.0, 1e-9);
#if HZ_TIME_LIMITS
#ifdef NDEBUG
    EXPECT_LT(took.count(), 5.0);
#endif
#endif
}

// Nine hundred holes, and four hundred plates that overlap: what each costs grows with how many
// there are, not with how many pairs of them. (The bridging of a face's holes, the check that they
// do not cross, and joining the plates one by one, took 45 s and 29 s of it.)
TEST(ExactBuild, ManyCopies) {
    struct Case {
        const char* what;
        double apart;
        int across;
        std::size_t faces;
        double volume;
    };
    constexpr double kSide = 30 * 6.0 + 2.0;
    for (const Case& c : {Case{"holes", 6.0, 30, 906, 5.0 * (kSide * kSide - 900 * 4.0 * kPi)},
                          Case{"plates", 3.0, 20, 406, 3.0 * (61.0 * 61.0 - 400 * kPi * 0.25)}}) {
        SCOPED_TRACE(c.what);
        const bool holes = c.across == 30;
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(0, 0, holes ? kSide : 4.0, holes ? kSide : 4.0),
                          holes ? 5.0 : 3.0, BodyOperation::NewBody));
        auto drill = extrude(holes ? circle(4, 4, 2) : circle(2, 2, 0.5), 5.0, BodyOperation::Cut);
        ASSERT_TRUE(drill->setParameter("segments", 16));
        const std::string id = add(part, std::move(drill))->featureID();
        auto* pattern = repeat(part, holes ? id : std::string(), c.apart, c.across);
        ASSERT_TRUE(pattern->setSecondDirection(Vec3(0, 1, 0), c.apart, c.across));
        const auto began = std::chrono::steady_clock::now();
        const hz::topo::Solid& exact = exactPart(part);
        const std::chrono::duration<double> took = std::chrono::steady_clock::now() - began;
        EXPECT_EQ(exact.shellCount(), 1u);
        EXPECT_EQ(exact.faceCount(), c.faces);
        EXPECT_NEAR(massOf(exact), c.volume, c.volume * 1e-9);
#if HZ_TIME_LIMITS
#ifdef NDEBUG
        EXPECT_LT(took.count(), 15.0);
#endif
#endif
    }
}

// Bodies a cut leaves clear of one another, though the box of each holds some of the other: what
// joins or cuts both meets them as one part.
TEST(ExactBuild, BodiesClearOfOneAnotherWhoseBoxesMeet) {
    Document part;
    plate(part);
    // A channel from corner to corner leaves two triangles.
    const std::vector<Vec2> channel{{-1, -1}, {3, -1}, {41, 27.5}, {41, 31}, {37, 31}, {-1, 2.5}};
    add(part, extrude(polygon(channel), 10.0, BodyOperation::Cut));
    ASSERT_EQ(exactPart(part).shellCount(), 2u);
    const double halves = massOf(*part.solid());
    add(part, extrude(circle(20, 15, 6), 10.0, BodyOperation::Join));
    EXPECT_EQ(exactPart(part).shellCount(), 1u);
    const double joined = massOf(*part.solid());
    EXPECT_GT(joined, halves);
    EXPECT_LT(joined, halves + 360.0 * kPi);
    // Down the middle, both ways: four corners, and nothing of the round.
    add(part, extrude(rectangle(13, -1, 27, 31), 10.0, BodyOperation::Cut));
    EXPECT_EQ(exactPart(part).shellCount(), 4u);
    add(part, extrude(rectangle(0, 0, 40, 30), 10.0, BodyOperation::Join));
    const hz::topo::Solid& whole = exactPart(part);
    EXPECT_EQ(whole.shellCount(), 1u);
    EXPECT_EQ(whole.faceCount(), 6u);
    EXPECT_NEAR(massOf(whole), 12000.0, 1e-5);
}

// Holes that run into one another make a slot with a scalloped wall, whether each reaches only the
// next or several on.
TEST(ExactBuild, OverlappingHolesInARow) {
    for (const double apart : {4.0, 2.5, 1.0}) {
        SCOPED_TRACE(apart);
        Document part;
        plate(part);
        const std::string drill =
            add(part, extrude(circle(4, 15, 3), 10.0, BodyOperation::Cut))->featureID();
        repeat(part, drill, apart, 9);
        const hz::topo::Solid& exact = exactPart(part);
        const double volume = 12000.0 - 10.0 * rowOfCircles(9, 3.0, apart);
        EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
        // The first and the last are one wall each, the others two.
        EXPECT_EQ(exact.faceCount(), 6u + 2u + 2u * 7u);
    }
}

TEST(ExactBuild, ABoltCircleOnAFlange) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const std::string id =
        add(part, extrude(circle(0, 0, 50), 10.0, BodyOperation::NewBody))->featureID();
    add(part, extrude(circle(0, 0, 15), 10.0, BodyOperation::Cut));
    auto hole = HoleFeature::make(id + "/cap_top", Vec3(35, 0, 10), 8.0, 5.0);
    ASSERT_TRUE(hole->setParameter("extent", 1));
    ASSERT_TRUE(hole->setParameter("type", 1));
    ASSERT_TRUE(hole->setParameter("boreDiameter", 14.0));
    ASSERT_TRUE(hole->setParameter("boreDepth", 4.0));
    const std::string drill = add(part, std::move(hole))->featureID();
    auto bolts = PatternFeature::makeCircular(Vec3(), Vec3(0, 0, 1), kPi / 3, 6);
    bolts->setTargets({drill});
    add(part, std::move(bolts));
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.faceCount(), 3u + 1u + 6u * 3u);
    const double volume =
        kPi * ((2500.0 - 225.0) * 10.0 - 6.0 * (16.0 * 10.0 + (49.0 - 16.0) * 4.0));
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
}

TEST(ExactBuild, AGridWithInstancesLeftOut) {
    Document part;
    plate(part);
    const std::string drill =
        add(part, extrude(circle(4, 4, 1.5), 10.0, BodyOperation::Cut))->featureID();
    // Five by four, less the second, the last of the first row, and one inside.
    auto* pattern = repeat(part, drill, 8.0, 5, {1, 4, 12});
    ASSERT_TRUE(pattern->setSecondDirection(Vec3(0, 1, 0), 7.0, 4));
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.faceCount(), 6u + 17u);
    const double volume = 12000.0 - 17.0 * kPi * 2.25 * 10.0;
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    const std::string of = "/" + pattern->featureID() + ":";
    std::set<int> there;
    for (const std::string& name : faceNames(exact)) {
        const std::size_t at = name.find(of);
        if (at != std::string::npos) there.insert(std::stoi(name.substr(at + of.size())));
    }
    std::set<int> meant;
    for (int k = 1; k < 20; ++k) {
        if (k != 1 && k != 4 && k != 12) meant.insert(k);
    }
    EXPECT_EQ(there, meant);
}

// What each operation repeated gives: copies joined where they reach the part and bodies of their
// own where they do not, one more body each for a new body, and what all have in common.
TEST(ExactBuild, CopiesCombineAsTheirFeatureDoes) {
    const double post = kPi * 4.0 * 20.0;
    {
        // Posts from the plate's foot up: the last two stand clear of it, one across its edge.
        Document part;
        plate(part);
        const std::string id =
            add(part, extrude(circle(10, 15, 2), 20.0, BodyOperation::Join))->featureID();
        repeat(part, id, 10.0, 6);
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_EQ(exact.shellCount(), 3u);
        const double volume = 12000.0 + 3 * post / 2 + (post - post / 4) + 2 * post;
        EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    }
    {
        Document part;
        plate(part);
        const std::string id =
            add(part, extrude(circle(10, 15, 2), 20.0, BodyOperation::NewBody))->featureID();
        repeat(part, id, 10.0, 4);
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_EQ(exact.shellCount(), 5u);
        EXPECT_NEAR(massOf(exact), 12000.0 + 4 * post, 12000.0 * 1e-9);
    }
    {
        // Each copy keeps what it has in common with what the last left.
        Document part;
        plate(part);
        const std::string id =
            add(part, extrude(rectangle(0, 5, 20, 25), 20.0, BodyOperation::Intersect))
                ->featureID();
        repeat(part, id, 5.0, 3);
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_NEAR(massOf(exact), 10.0 * 20.0 * 10.0, 2000.0 * 1e-9);
    }
    {
        // Cuts that miss the part leave it as it is.
        Document part;
        plate(part);
        const std::string id =
            add(part, extrude(circle(10, 15, 2), 10.0, BodyOperation::Cut))->featureID();
        repeat(part, id, 25.0, 40);
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_NEAR(massOf(exact), 12000.0 - 2 * post / 2, 12000.0 * 1e-9);
    }
}

// A pattern of the whole part: bodies of their own where they are clear of one another, one where
// they meet, each copy's faces the part's own, moved.
TEST(ExactBuild, ThePartRepeated) {
    for (const double apart : {50.0, 40.0, 30.0}) {
        SCOPED_TRACE(apart);
        Document part;
        const std::string id = plate(part)->featureID();
        auto hole = HoleFeature::make(id + "/cap_top", Vec3(20, 15, 10), 6.0, 5.0);
        ASSERT_TRUE(hole->setParameter("extent", 1));
        const std::string drill = add(part, std::move(hole))->featureID();
        exactPart(part);
        const double drawnOne = hz::drawn::volume(*part.mesh());
        add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), apart, 3));
        const hz::topo::Solid& exact = exactPart(part);
        const double bored = kPi * 9.0 * 10.0;
        const double one = 12000.0 - bored;
        const std::string wall = drill + "/wall";
        if (apart == 50.0) {
            EXPECT_EQ(exact.shellCount(), 3u);
            EXPECT_EQ(exact.faceCount(), 21u);
            EXPECT_NEAR(massOf(exact), 3 * one, 3 * one * 1e-9);
            EXPECT_NEAR(hz::drawn::volume(*part.mesh()), 3 * drawnOne, 3 * drawnOne * 1e-6);
        } else {
            // End to end, or a quarter over one another and clear of the holes: one plate.
            EXPECT_EQ(exact.shellCount(), 1u);
            EXPECT_EQ(exact.faceCount(), 9u);
            const double volume = 300.0 * (40.0 + 2 * apart) - 3 * bored;
            EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
        }
        for (const char* copy : {"/pattern:1", "/pattern:2"}) {
            EXPECT_NE(hz::model::findFace(exact, wall + copy), nullptr) << copy;
        }
    }
}

// A face that is two features' at once goes by both names, and so does each copy of it by its own.
TEST(ExactBuild, ACopysFaceGoesByEachOfItsNames) {
    Document part;
    const std::string first = plate(part)->featureID() + "/cap_top";
    const std::string second =
        add(part, extrude(rectangle(40, 0, 50, 30), 10.0, BodyOperation::Join))->featureID() +
        "/cap_top";
    add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), 60.0, 3));
    const hz::topo::Solid& exact = exactPart(part);
    ASSERT_EQ(exact.shellCount(), 3u);
    std::set<const hz::topo::Face*> tops;
    for (const char* copy : {"", "/pattern:1", "/pattern:2"}) {
        const hz::topo::Face* top = hz::model::findFace(exact, first + copy);
        ASSERT_NE(top, nullptr) << copy;
        EXPECT_EQ(hz::model::findFace(exact, second + copy), top) << copy;
        EXPECT_TRUE(tops.insert(top).second) << copy;
    }
}

// Without its first, and with bodies of which some are what a Boolean left and others are not.
TEST(ExactBuild, SeveralBodiesRepeated) {
    Document part;
    plate(part);
    add(part, extrude(circle(20, 15, 5), 20.0, BodyOperation::Cut));
    add(part, extrude(circle(20, 15, 3), 25.0, BodyOperation::NewBody));
    add(part, PatternFeature::makeLinear(Vec3(0, 1, 0), 35.0, 3, {0}));
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.shellCount(), 4u);
    const double volume = 2 * (12000.0 - 250.0 * kPi + 225.0 * kPi);
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    for (const std::string& name : faceNames(exact)) {
        EXPECT_NE(name.find("/pattern:"), std::string::npos) << name;
    }
    // A cut through all of them: each body on its own.
    add(part, extrude(rectangle(18, -100, 22, 200), 3.0, BodyOperation::Cut));
    EXPECT_NEAR(massOf(exactPart(part)), volume - 2 * 3.0 * (4.0 * 30.0), volume * 0.02);
}

// Repeated along x, then along y: the second's copy of the first body would go by the name of the
// first's. Each face and edge has a name of its own.
TEST(ExactBuild, ThePartRepeatedTwice) {
    for (const double apart : {50.0, 38.0}) {
        SCOPED_TRACE(apart);
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(circle(0, 0, 20), 5.0, BodyOperation::NewBody));
        add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), apart, 2));
        add(part, PatternFeature::makeLinear(Vec3(0, 1, 0), apart, 2));
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_EQ(exact.shellCount(), apart == 50.0 ? 4u : 1u);
        std::set<std::string> edges;
        for (const auto& edge : exact.edges()) {
            EXPECT_TRUE(edges.insert(edge.topoId.tag()).second) << edge.topoId.tag();
        }
    }
}

// Copies where the original is, or where another copy is, are the one body; and a pattern with
// every instance left out says so.
TEST(ExactBuild, CopiesInOnePlace) {
    Document part;
    plate(part);
    const std::string cut =
        add(part, extrude(circle(10, 15, 3), 10.0, BodyOperation::Cut))->featureID();
    auto round = PatternFeature::makeCircular(Vec3(20, 15, 0), Vec3(0, 0, 1), kPi / 2, 9);
    round->setTargets({cut});
    add(part, std::move(round));
    add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), 0.0, 1000));
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.faceCount(), 10u);
    EXPECT_EQ(exact.shellCount(), 1u);
    const double volume = 12000.0 - 4 * 90.0 * kPi;
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);

    add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), 50.0, 2, {0, 1}));
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_NE(part.lastBuildMessage().find("every instance of it is left out"), std::string::npos)
        << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
}

// Half a part mirrored in the face it was cut at is one body: no edge is left at the plane, and
// the faces either side of it, flat and round, are one.
TEST(ExactBuild, AMirroredHalfIsOnePart) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const auto* half = add(part, extrude(rectangle(0, 0, 30, 20), 8.0, BodyOperation::NewBody));
    add(part, extrude(circle(20, 10, 4), 8.0, BodyOperation::Cut));
    // Half a boss, on the plane.
    auto boss = std::make_shared<Sketch>();
    boss->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 10), 6.0, -kPi / 2, kPi / 2));
    boss->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 16), Vec2(0, 4)));
    add(part, extrude(boss, 15.0, BodyOperation::Join));
    std::string side;
    for (const auto& face : exactPart(part).faces()) {
        const auto* plane = dynamic_cast<const hz::geo::Plane*>(face.exactSurface.get());
        if (plane && std::abs(plane->frame().origin.x) < 1e-9 &&
            std::abs(plane->frame().z.x) > 0.5) {
            side = face.topoId.tag();
        }
    }
    ASSERT_NE(side, "");
    auto mirror = MirrorFeature::make(Vec3(), Vec3(1, 0, 0));
    ASSERT_TRUE(mirror->setReference("planeFace", side));
    const std::string image = "/" + add(part, std::move(mirror))->featureID() + ":1";
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.shellCount(), 1u);
    // The plate's six, two holes, and the boss's side and top.
    EXPECT_EQ(exact.faceCount(), 10u);
    const double volume = 60.0 * 20.0 * 8.0 - 2 * kPi * 16.0 * 8.0 + kPi * 36.0 * 7.0;
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    for (const auto& edge : exact.edges()) {
        const Vec3 a = edge.halfEdge->origin->point;
        const Vec3 b = edge.halfEdge->twin->origin->point;
        const bool seam = edge.halfEdge->face == edge.halfEdge->twin->face;
        EXPECT_TRUE(seam || std::abs(a.x) > 1e-9 || std::abs(b.x) > 1e-9 || (a - b).length() < 1e-9)
            << edge.topoId.tag();
    }
    // The plate's top goes by its own name and by its image's.
    const std::string top = half->featureID() + "/cap_top";
    ASSERT_NE(hz::model::findFace(exact, top), nullptr);
    EXPECT_EQ(hz::model::findFace(exact, top), hz::model::findFace(exact, top + image));
}

// A drilled cone and a ring, mirrored clear of themselves: each image is valid and the right way
// out, and measures as what it is the image of.
TEST(ExactBuild, MirroredCurvedFaces) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    add(part,
        revolve(outline({{0, 0}, {8, 0}, {3, 12}, {0, 12}}), 2 * kPi, BodyOperation::NewBody));
    auto across = extrude(circle(0, 5, 2), 30.0, BodyOperation::Cut);
    across->sketch()->setPlane(
        hz::draft::SketchPlane(Vec3(0, 0, -15), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    add(part, std::move(across));
    add(part, revolve(circle(14, 3, 2), 2 * kPi, BodyOperation::NewBody));
    const double volume = massOf(exactPart(part));
    const std::size_t faces = part.solid()->faceCount();
    const double ring = 2 * kPi * 14.0 * kPi * 4.0;
    EXPECT_GT(volume, ring);
    // In a slanted plane, well off.
    add(part, MirrorFeature::make(Vec3(40, 10, 0), Vec3(2, 1, 0.5)));
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.shellCount(), 4u);
    EXPECT_EQ(exact.faceCount(), 2 * faces);
    EXPECT_NEAR(massOf(exact), 2 * volume, 2 * volume * 1e-9);
}

TEST(ExactBuild, AMirroredFeature) {
    Document part;
    const std::string id = plate(part)->featureID();
    const std::string drill =
        add(part, HoleFeature::make(id + "/cap_top", Vec3(8, 12, 10), 6.0, 5.0))->featureID();
    const std::string boss =
        add(part, extrude(circle(8, 24, 3), 16.0, BodyOperation::Join))->featureID();
    auto mirror = MirrorFeature::make(Vec3(20, 0, 0), Vec3(1, 0, 0));
    mirror->setTargets({drill, boss});
    const std::string image = "/" + add(part, std::move(mirror))->featureID() + ":1";
    const hz::topo::Solid& exact = exactPart(part);
    EXPECT_EQ(exact.shellCount(), 1u);
    const double point = kPi * 9.0 * (3.0 / std::tan(59.0 * kPi / 180.0)) / 3.0;
    const double volume = 12000.0 + 2 * (kPi * 9.0 * 6.0 - kPi * 9.0 * 5.0 - point);
    EXPECT_NEAR(massOf(exact), volume, volume * 1e-9);
    EXPECT_NE(hz::model::findFace(exact, drill + "/wall" + image), nullptr);
}

TEST(ExactBuild, CombineBodies) {
    const auto three = [](Document& part, hz::model::BooleanType type) {
        plate(part);
        add(part, extrude(circle(10, 15, 5), 20.0, BodyOperation::NewBody));
        add(part, extrude(circle(12, 15, 4), 30.0, BodyOperation::NewBody));
        add(part, std::make_unique<hz::doc::BooleanFeature>(type));
        return massOf(exactPart(part));
    };
    // The third's section less the second's, and the two together.
    const double inBoth = 2.0 * 0.0 + [] {
        const double d = 2, r = 5, s = 4;
        const double a = std::acos((d * d + r * r - s * s) / (2 * d * r));
        const double b = std::acos((d * d + s * s - r * r) / (2 * d * s));
        return r * r * (a - std::sin(2 * a) / 2) + s * s * (b - std::sin(2 * b) / 2);
    }();
    const double both = kPi * 41.0 - inBoth;
    {
        Document part;
        const double volume = 12000.0 + 10.0 * both + 10.0 * kPi * 16.0;
        EXPECT_NEAR(three(part, hz::model::BooleanType::Union), volume, volume * 1e-9);
        EXPECT_EQ(part.solid()->shellCount(), 1u);
    }
    {
        Document part;
        const double volume = 12000.0 - 10.0 * both;
        EXPECT_NEAR(three(part, hz::model::BooleanType::Subtract), volume, volume * 1e-9);
    }
    {
        Document part;
        const double volume = 10.0 * inBoth;
        EXPECT_NEAR(three(part, hz::model::BooleanType::Intersect), volume, volume * 1e-9);
    }
}

// A body that a cut has left in pieces is one body still to Combine Bodies. The shells of the part
// were its bodies: "the first less the others" was then one piece of the first, whichever came
// first, and its other pieces were gone, and what a new body has in common with it was nothing.
TEST(ExactBuild, ABodyInPiecesIsStillOneToCombine) {
    const auto slotted = [](Document& part) {
        plate(part);
        add(part, extrude(rectangle(10, -1, 14, 31), 10.0, BodyOperation::Cut));
    };
    struct Case {
        hz::model::BooleanType type;
        double volume;
        std::size_t shells;
    };
    for (const Case& c : {Case{hz::model::BooleanType::Union, 10800.0, 2},
                          Case{hz::model::BooleanType::Subtract, 9800.0, 2},
                          Case{hz::model::BooleanType::Intersect, 1000.0, 1}}) {
        SCOPED_TRACE(static_cast<int>(c.type));
        Document part;
        slotted(part);
        EXPECT_EQ(exactPart(part).shellCount(), 2u);
        EXPECT_EQ(part.bodyCount(), 1u) << "one, in two pieces";
        add(part, extrude(rectangle(20, 10, 30, 20), 10.0, BodyOperation::NewBody));
        EXPECT_EQ(exactPart(part).shellCount(), 3u);
        EXPECT_EQ(part.bodyCount(), 2u);
        add(part, std::make_unique<hz::doc::BooleanFeature>(c.type));
        const hz::topo::Solid& exact = exactPart(part);
        EXPECT_NEAR(massOf(exact), c.volume, 1e-6);
        EXPECT_EQ(exact.shellCount(), c.shells);
        EXPECT_EQ(part.bodyCount(), 1u);
    }
    {
        SCOPED_TRACE("alone, it is left as it is");
        Document part;
        slotted(part);
        add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Subtract));
        EXPECT_NEAR(massOf(exactPart(part)), 10800.0, 1e-6);
    }
    {
        SCOPED_TRACE("cut from a body begun before it");
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(5, 10, 20, 20), 20.0, BodyOperation::NewBody));
        add(part, extrude(rectangle(0, 0, 40, 30), 10.0, BodyOperation::NewBody));
        // Two slots that miss the first body, and leave the second in three pieces.
        add(part, extrude(rectangle(-1, 1, 41, 2), 10.0, BodyOperation::Cut));
        add(part, extrude(rectangle(-1, 28, 41, 29), 10.0, BodyOperation::Cut));
        EXPECT_EQ(exactPart(part).shellCount(), 4u);
        EXPECT_EQ(part.bodyCount(), 2u);
        add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Subtract));
        EXPECT_NEAR(massOf(exactPart(part)), 1500.0, 1e-6);
    }
    {
        SCOPED_TRACE("pieces that touch along a line, one body to an older build");
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(rectangle(0, 0, 40, 30), 20.0, BodyOperation::NewBody));
        auto rod = PrimitiveFeature::makeCylinder(8, 60);
        ASSERT_TRUE(rod->setVector("basePoint", Vec3(-5, 7.5, 8)));
        ASSERT_TRUE(rod->setVector("axisDirection", Vec3(1, 0, 0)));
        rod->setOperation(BodyOperation::Cut);
        add(part, std::move(rod));
        const double left = massOf(exactPart(part));
        EXPECT_EQ(part.solid()->shellCount(), 2u);
        add(part, extrude(rectangle(10, 20, 20, 40), 20.0, BodyOperation::NewBody));
        add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Subtract));
        EXPECT_NEAR(massOf(exactPart(part)), left - 2000.0, 1e-6);
    }
}

// Which body a piece is of, whatever has been done to it since.
TEST(ExactBuild, PiecesKeepTheirBody) {
    const auto bodies = [](Document& part) {
        exactPart(part);
        return part.bodyCount();
    };
    {
        SCOPED_TRACE("joined to another body, a piece is of the one begun first");
        Document part;
        plate(part);
        add(part, extrude(rectangle(10, -1, 14, 31), 10.0, BodyOperation::Cut));
        add(part, extrude(rectangle(50, 0, 60, 30), 10.0, BodyOperation::NewBody));
        EXPECT_EQ(bodies(part), 2u);
        add(part, extrude(rectangle(35, 10, 55, 20), 10.0, BodyOperation::Join));
        EXPECT_EQ(bodies(part), 1u);
        EXPECT_EQ(part.solid()->shellCount(), 2u);
        add(part, extrude(rectangle(70, 0, 80, 30), 10.0, BodyOperation::Join));
        EXPECT_EQ(bodies(part), 2u) << "joined to nothing, a body of its own";
    }
    {
        SCOPED_TRACE("copies of a part are bodies as many as it has");
        Document part;
        plate(part);
        add(part, extrude(rectangle(10, -1, 14, 31), 10.0, BodyOperation::Cut));
        add(part, PatternFeature::makeLinear(Vec3(1, 0, 0), 50.0, 3));
        EXPECT_EQ(bodies(part), 3u);
        EXPECT_EQ(part.solid()->shellCount(), 6u);
        add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Subtract));
        EXPECT_NEAR(massOf(exactPart(part)), 10800.0, 1e-6);
    }
    {
        SCOPED_TRACE("a piece all inside what is joined to it");
        Document part;
        plate(part);
        add(part, extrude(rectangle(10, -1, 14, 31), 10.0, BodyOperation::Cut));
        add(part, extrude(rectangle(50, 0, 60, 30), 10.0, BodyOperation::NewBody));
        add(part, extrude(rectangle(-5, -5, 12, 35), 15.0, BodyOperation::Join));
        EXPECT_EQ(bodies(part), 2u);
        EXPECT_EQ(part.solid()->shellCount(), 3u);
        // And two at once, of two bodies.
        auto two = rectangle(13, -5, 45, 35);
        const auto other = rectangle(48, -5, 65, 35);
        for (const auto& line : other->entities()) two->addEntity(line);
        add(part, extrude(two, 15.0, BodyOperation::Join));
        EXPECT_EQ(bodies(part), 2u);
        EXPECT_EQ(part.solid()->shellCount(), 3u);
    }
    {
        SCOPED_TRACE("nothing left of its skin");
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        // One in the notch of the other, and what each has in common with a rod inside it.
        add(part, extrude(polygon({{0, 0}, {40, 0}, {40, 10}, {10, 10}, {10, 40}, {0, 40}}), 10.0,
                          BodyOperation::NewBody));
        add(part, extrude(rectangle(12, 12, 40, 40), 10.0, BodyOperation::NewBody));
        auto rods = circle(5, 30, 2);
        rods->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(30, 30), 2.0));
        const auto up = std::make_shared<Sketch>(
            hz::draft::SketchPlane(Vec3(0, 0, 2), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        for (const auto& round : rods->entities()) up->addEntity(round);
        add(part, extrude(up, 6.0, BodyOperation::Intersect));
        EXPECT_EQ(bodies(part), 2u);
        EXPECT_NEAR(massOf(*part.solid()), 2 * kPi * 4.0 * 6.0, 1e-6);
    }
}

// Which of the bodies would not combine, by its number, and why; the part before it stays.
TEST(ExactBuild, CombineSaysWhichBodyFailed) {
    Document part;
    plate(part);
    add(part, extrude(circle(10, 15, 5), 20.0, BodyOperation::NewBody));
    add(part, extrude(circle(100, 15, 5), 20.0, BodyOperation::NewBody));
    add(part, std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Intersect));
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_NE(part.lastBuildMessage().find("combining body 3 failed: the bodies do not overlap"),
              std::string::npos)
        << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_EQ(part.solid()->shellCount(), 3u);
}

// A pattern that fails at its second feature, its first already repeated, leaves the part as it
// was before the pattern.
TEST(ExactBuild, APatternThatFailsLeavesThePartAsItWas) {
    Document part;
    plate(part);
    const std::string cut =
        add(part, extrude(circle(5, 15, 3), 10.0, BodyOperation::Cut))->featureID();
    const double volume = massOf(exactPart(part));
    auto* pattern = repeat(part, cut, 10.0, 3);
    pattern->setTargets({cut, "not_there"});
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_NE(part.lastBuildMessage().find("the feature to repeat (not_there) is not before the "
                                           "pattern, or is suppressed"),
              std::string::npos)
        << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(massOf(*part.solid()), volume, volume * 1e-12);
    EXPECT_EQ(part.solid()->faceCount(), 7u);
}

// Holes and posts that touch the next in a row, or in a grid: each two share one line, where both
// have the seam their own faces begin at. Four in a row or more were refused.
TEST(ExactBuild, RowsAndGridsThatTouch) {
    const double each = kPi * 4.0;
    for (const auto& [across, up] :
         std::vector<std::pair<int, int>>{{2, 1}, {4, 1}, {8, 1}, {4, 4}}) {
        for (const bool holes : {true, false}) {
            SCOPED_TRACE(std::to_string(across) + " by " + std::to_string(up) +
                         (holes ? " holes" : " posts"));
            Document part;
            part.setType(hz::doc::DocumentType::Part);
            if (holes) {
                add(part,
                    extrude(rectangle(-4, -4, 4 * across, 4 * up), 10.0, BodyOperation::NewBody));
            }
            for (int j = 0; j < up; ++j) {
                const auto* one =
                    add(part, extrude(circle(0, 4 * j, 2), 10.0,
                                      holes ? BodyOperation::Cut : BodyOperation::Join));
                auto row = PatternFeature::makeLinear(Vec3(1, 0, 0), 4.0, across);
                row->setTargets({one->featureID()});
                add(part, std::move(row));
            }
            const double all = across * up * each * 10.0;
            const double want = holes ? (4.0 * across + 4.0) * (4.0 * up + 4.0) * 10.0 - all : all;
            EXPECT_NEAR(massOf(exactPart(part)), want, 1e-7 * want);
        }
    }
}

// Bars across two posts that touch: the bar's top has a boundary that comes to the touch twice,
// which it was refused for.
TEST(ExactBuild, ABarAcrossPostsThatTouch) {
    // Of a post of radius 2, what is within 1 of its middle.
    const double within = 2.0 * (std::sqrt(3.0) + 4.0 * std::asin(0.5));
    for (const bool joined : {true, false}) {
        SCOPED_TRACE(joined ? "joined" : "cut");
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        add(part, extrude(circle(0, 0, 2), 10.0, BodyOperation::Join));
        add(part, extrude(circle(4, 0, 2), 10.0, BodyOperation::Join));
        auto bar = rectangle(-3, -1, 7, 1);
        bar->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 3), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        add(part, extrude(bar, 3.0, joined ? BodyOperation::Join : BodyOperation::Cut));
        const double posts = 2.0 * kPi * 4.0 * 10.0;
        const double want = posts + (joined ? 60.0 : 0.0) - 2.0 * within * 3.0;
        EXPECT_NEAR(massOf(exactPart(part)), want, 1e-7 * want);
    }
}

// Which way a part's faces face was told by their outlines alone, so that a thin tube on a base,
// most of whose ends are holes, was taken for inside out: it was shelled outwards, a sketch or a
// mate on its underside faced into it, and an edge was rounded as a hollow is.
TEST(ExactBuild, AThinTubeOnABaseFacesOut) {
    std::vector<double> shelled;
    std::vector<double> rounded;
    for (const bool fromFarEnd : {false, true}) {
        SCOPED_TRACE(fromFarEnd ? "sketched at its far end" : "sketched at its near end");
        const auto tube = [&](Document& part) {
            part.setType(hz::doc::DocumentType::Part);
            auto wall = rectangle(-20, -20, 20, 20);
            const auto inside = rectangle(-18, -18, 18, 18);
            for (const auto& line : inside->entities()) wall->addEntity(line);
            const double foot = fromFarEnd ? 300.0 : 0.0;
            wall->setPlane(hz::draft::SketchPlane(Vec3(0, 0, foot), Vec3(0, 0, 1), Vec3(1, 0, 0)));
            add(part, std::make_unique<ExtrudeFeature>(wall, Vec3(0, 0, fromFarEnd ? -1 : 1), 300));
            auto base = extrude(rectangle(-40, -40, 40, 40), 6.0, BodyOperation::Join);
            base->restoreFeatureID("base");
            add(part, std::move(base));
        };
        const double volume = 294.0 * (40.0 * 40.0 - 36.0 * 36.0) + 6.0 * 80.0 * 80.0;
        Document part;
        tube(part);
        EXPECT_NEAR(massOf(exactPart(part)), volume, 1e-6);
        const auto under = hz::model::planeOfFace(*part.solid(), "base/cap_bottom");
        ASSERT_TRUE(under.has_value());
        EXPECT_NEAR(under->normal.z, -1.0, 1e-12);

        add(part, std::make_unique<hz::doc::ShellFeature>(
                      0.5, std::vector<hz::topo::TopologyID>{
                               hz::topo::TopologyID::fromTag("base/cap_bottom")}));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        shelled.push_back(massOf(*part.solid()));
        for (const auto& vertex : part.solid()->vertices()) {
            EXPECT_LE(std::abs(vertex.point.x), 40.0 + 1e-9);
        }

        Document blended;
        tube(blended);
        ASSERT_TRUE(blended.rebuildModel()) << blended.lastBuildMessage();
        const auto corner = std::find_if(
            blended.solid()->edges().begin(), blended.solid()->edges().end(), [](const auto& e) {
                const Vec3 a = e.halfEdge->origin->point;
                const Vec3 b = e.halfEdge->twin->origin->point;
                return a.x > 39.0 && a.y > 39.0 && b.x > 39.0 && b.y > 39.0;
            });
        ASSERT_NE(corner, blended.solid()->edges().end());
        add(blended, std::make_unique<hz::doc::FilletFeature>(
                         std::vector<hz::topo::TopologyID>{corner->topoId}, 4.0));
        ASSERT_TRUE(blended.rebuildModel()) << blended.lastBuildMessage();
        rounded.push_back(volume - massOf(*blended.solid()));
    }
    EXPECT_NEAR(shelled[0], 48762.5, 1e-6);
    EXPECT_NEAR(shelled[1], shelled[0], 1e-6);
    // Off the corner, within what its lean leaves.
    EXPECT_NEAR(rounded[0], (1.0 - kPi / 4.0) * 16.0 * 6.0, 0.5);
    EXPECT_NEAR(rounded[1], rounded[0], 1e-7);
}

// Two cylinders end to end are one round face, and the edge between them is gone: a fillet of it is
// refused.
TEST(ExactBuild, AnEdgeInsideOneFaceIsNoEdge) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const auto post = [&part](const std::string& id, double radius, double z) {
        auto cylinder = PrimitiveFeature::makeCylinder(radius, 10.0);
        cylinder->restoreFeatureID(id);
        EXPECT_TRUE(cylinder->setVector("basePoint", Vec3(0, 0, z)));
        cylinder->setOperation(BodyOperation::Join);
        return add(part, std::move(cylinder));
    };
    post("low", 5.0, 0.0);
    auto* high = post("high", 4.0, 5.0);
    const std::string edge = "edge:high/side|low/top";
    add(part, std::make_unique<hz::doc::FilletFeature>(
                  std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(edge)}, 0.5));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_TRUE(high->setParameter("radius", 5.0));
    part.featureTree().markChanged();
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_NE(part.lastBuildMessage().find("the part has no edge " + edge), std::string::npos)
        << part.lastBuildMessage();

    Document sides;
    sides.setType(hz::doc::DocumentType::Part);
    for (const double z : {0.0, 10.0}) {
        auto cylinder = PrimitiveFeature::makeCylinder(5.0, 10.0);
        cylinder->restoreFeatureID(z > 0.0 ? "high" : "low");
        ASSERT_TRUE(cylinder->setVector("basePoint", Vec3(0, 0, z)));
        cylinder->setOperation(BodyOperation::Join);
        add(sides, std::move(cylinder));
    }
    exactPart(sides);
    for (const auto& e : sides.solid()->edges()) {
        EXPECT_FALSE(hz::model::isFlushEdge(e, "edge:high/side|low/side")) << e.topoId.tag();
    }
}

// A fillet's fineness is along its edge as well as across it: round a rim, what it takes goes by
// the square of it. Finer than a face may be drawn, it is drawn as finely as that, and all of it.
TEST(ExactBuild, AVeryFineFilletIsDrawnAsFinelyAsAFaceMayBe) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto rod = PrimitiveFeature::makeCylinder(20.0, 30.0);
    rod->restoreFeatureID("rod");
    add(part, std::move(rod));
    auto* round = add(
        part,
        std::make_unique<hz::doc::FilletFeature>(
            std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("rod/edge:side|top")},
            5.0));
    const auto triangles = [&part] {
        part.featureTree().markChanged();
        const double volume = massOf(exactPart(part));
        EXPECT_NEAR(hz::drawn::volume(*part.mesh()), volume, 1e-2 * volume);
        return hz::drawn::triangles(*part.mesh());
    };
    ASSERT_TRUE(round->setParameter("chordTolerance", 1e-2));
    EXPECT_GT(triangles(), 1000u);
    for (const double tolerance : {1e-5, 1e-7}) {
        ASSERT_TRUE(round->setParameter("chordTolerance", tolerance));
        const std::size_t count = triangles();
        EXPECT_LE(count, 1000000u) << tolerance;
        EXPECT_GT(count, 20000u) << tolerance;
    }
    // By the count across it too, where no tolerance is given.
    ASSERT_TRUE(round->setParameter("chordTolerance", 0.0));
    ASSERT_TRUE(round->setParameter("arcSegments", 256));
    const std::size_t count = triangles();
    EXPECT_LE(count, 1000000u);
    EXPECT_GT(count, 20000u);
}
