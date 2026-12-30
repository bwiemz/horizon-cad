// Fillets whose radius changes along an edge, as features of a part: which end of the edge the
// radii start at whatever is done to the part before, their parameters, and what is refused.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/ModelCommands.h"
#include "horizon/document/Sketch.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/EdgeWay.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PartPicks.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::doc::EdgeRadii;
using hz::doc::Feature;
using hz::doc::FilletFeature;
using hz::doc::PrimitiveFeature;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::topo::TopologyID;
using Radii = std::vector<hz::model::exact::RadiusAt>;

/// What a square edge loses for each unit of its length and of the radius times itself.
constexpr double kSquare = 1.0 - kPi / 4;

std::unique_ptr<PrimitiveFeature> box(const std::string& id, const Vec3& at, const Vec3& size,
                                      BodyOperation operation = BodyOperation::NewBody) {
    auto made = PrimitiveFeature::makeBox(size.x, size.y, size.z);
    made->restoreFeatureID(id);
    EXPECT_TRUE(made->setVector("basePoint", at));
    made->setOperation(operation);
    return made;
}

/// A box of 20 by 20 by 10, "a".
std::unique_ptr<Document> boxPart() {
    auto part = std::make_unique<Document>();
    part->setType(hz::doc::DocumentType::Part);
    part->featureTree().addFeature(box("a", {0, 0, 0}, {20, 20, 10}));
    EXPECT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
    return part;
}

template <typename F>
F* add(Document& part, std::unique_ptr<F> feature) {
    F* added = feature.get();
    part.featureTree().addFeature(std::move(feature));
    return added;
}

/// Puts @p feature before the last one of @p part, as a change to what that is made on.
void addBeforeLast(Document& part, std::unique_ptr<Feature> feature) {
    hz::doc::FeatureTree& tree = part.featureTree();
    tree.addFeature(std::move(feature));
    const int last = static_cast<int>(tree.featureCount()) - 1;
    tree.moveFeature(last, last - 1);
}

const hz::topo::Solid& built(Document& part) {
    static const hz::topo::Solid kNone;
    part.featureTree().markChanged();
    EXPECT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    return part.solid() != nullptr ? *part.solid() : kNone;
}

/// Why the last feature of @p part cannot be built.
std::string refusalOf(Document& part) {
    part.featureTree().markChanged();
    EXPECT_FALSE(part.rebuildModel());
    const std::string why = part.lastBuildMessage();
    const std::string before = "Feature 'Fillet' failed: ";
    EXPECT_EQ(why.substr(0, before.size()), before);
    return why.substr(std::min(why.size(), before.size()));
}

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

/// @p radii along the edge of @p part named @p edge, the first where it is nearest to @p start.
EdgeRadii from(const Document& part, const std::string& edge, const Vec3& start, Radii radii) {
    for (const auto& pick : hz::model::edgePicks(*part.solid())) {
        if (pick.name != edge) continue;
        if (pick.to.distanceTo(start) < pick.from.distanceTo(start)) {
            std::reverse(radii.begin(), radii.end());
            for (auto& each : radii) each.at = 1.0 - each.at;
        }
        return *EdgeRadii::along(*part.solid(), edge, radii);
    }
    ADD_FAILURE() << "no edge " << edge;
    return {};
}

FilletFeature* addFillet(Document& part, std::vector<EdgeRadii> changing,
                         const std::vector<std::string>& constant = {}, double radius = 1.0) {
    std::vector<TopologyID> edges;
    for (const std::string& name : constant) edges.push_back(TopologyID::fromTag(name));
    return add(part, std::make_unique<FilletFeature>(edges, radius, std::move(changing)));
}

/// The radius of the round that @p part has along the edge from @p corner on, which runs along
/// @p along between a face square to @p a and one square to @p b, both out of the part: by where
/// the round is at its middle. 0 where the edge is sharp there.
double radiusAt(const hz::topo::Solid& part, const Vec3& corner, const Vec3& a, const Vec3& b) {
    // From the corner the round is (sqrt(2) - 1) r away, in between the two.
    const Vec3 in = (a + b).normalized() * -1.0;
    double nearest = 1e9;
    for (const auto& face : part.faces()) {
        if (face.topoId.tag().find("/fillet/") == std::string::npos) continue;
        // Along the ray from the corner into the part, by halving: which side of it the ray is on.
        const auto off = [&](double t) {
            const Vec3 at = corner + in * t;
            const Vec2 uv = face.exactSurface->invert(at);
            const Vec3 out = face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
            return (at - face.exactSurface->evaluate(uv.x, uv.y)).dot(out);
        };
        double lo = 0.0, hi = 4.0;
        if (!(off(lo) > 0.0) || !(off(hi) < 0.0)) continue;
        for (int i = 0; i < 60; ++i) (off(0.5 * (lo + hi)) > 0.0 ? lo : hi) = 0.5 * (lo + hi);
        const Vec3 at = corner + in * lo;
        const Vec2 uv = face.exactSurface->invert(at);
        if (face.exactSurface->evaluate(uv.x, uv.y).distanceTo(at) > 1e-6) continue;
        nearest = std::min(nearest, lo);
    }
    return nearest < 1e8 ? nearest / (std::sqrt(2.0) - 1.0) : 0.0;
}

const std::string kTopRight = "a/edge:right|top";  // from (20, 0, 10) to (20, 20, 10)
const Vec3 kFront(20, 0, 10);
const Vec3 kBack(20, 20, 10);

/// The radii of the round of that edge a tenth of the way from its front end and from its back.
std::pair<double, double> nearEnds(const hz::topo::Solid& part) {
    return {radiusAt(part, {20, 2, 10}, Vec3::UnitX, Vec3::UnitZ),
            radiusAt(part, {20, 18, 10}, Vec3::UnitX, Vec3::UnitZ)};
}

}  // namespace

TEST(ChangingFillet, HasTheRadiiAlongTheEdge) {
    for (const bool isFromFront : {true, false}) {
        SCOPED_TRACE(isFromFront);
        const auto part = boxPart();
        addFillet(*part, {from(*part, kTopRight, isFromFront ? kFront : kBack, {{0, 1}, {1, 3}})});
        const hz::topo::Solid& made = built(*part);
        EXPECT_NEAR(volumeOf(made), 4000.0 - kSquare * 20.0 * (1.0 + 3.0 + 9.0) / 3.0, 1e-8);
        const auto [front, back] = nearEnds(made);
        EXPECT_NEAR(front, isFromFront ? 1.2 : 2.8, 1e-9);
        EXPECT_NEAR(back, isFromFront ? 2.8 : 1.2, 1e-9);
    }
}

// A radius that is the same all along may be asked for beside others that change, and an edge is
// rounded where only its radii are given.
TEST(ChangingFillet, GoesWithEdgesOfOneRadius) {
    const auto part = boxPart();
    const auto* fillet = addFillet(*part, {from(*part, kTopRight, kFront, {{0, 1}, {1, 3}})},
                                   {"a/edge:left|top"}, 2);
    ASSERT_EQ(fillet->edgeIds().size(), 2u);
    EXPECT_EQ(fillet->edgeIds()[1].tag(), kTopRight);
    EXPECT_NEAR(volumeOf(built(*part)), 4000.0 - kSquare * 20.0 * (4.0 + 13.0 / 3.0), 1e-8);
}

// ---- Which end is which

// What is done to the part before may have the edge run the other way, or be between other faces
// at its ends: the radii stay where they were.
TEST(ChangingFillet, KeepsItsEndsThroughChangesBefore) {
    struct Change {
        const char* what;
        std::function<std::unique_ptr<Feature>()> make;
    };
    const auto cut = [](const Vec3& at, const Vec3& size) {
        return [=] { return box("c", at, size, BodyOperation::Cut); };
    };
    const std::vector<Change> changes = {
        {"a pocket", cut({5, 5, 5}, {5, 5, 10})},
        {"the front corner gone", cut({15, -1, 5}, {10, 2, 10})},
        {"the back corner gone", cut({15, 19, 5}, {10, 2, 10})},
        {"the whole front gone", cut({-1, -1, -1}, {30, 2, 30})},
        {"both corners gone", cut({15, -1, 5}, {10, 22, 1})},  // under them: the edge stands
        {"the top in two", cut({5, -1, 5}, {5, 30, 10})},
        {"the right side in two", cut({15, -1, 2}, {10, 30, 2})},
        {"something joined to it",
         [] {
             return box("c", {-5, 0, 0}, {5, 20, 10}, BodyOperation::Join);
         }},
    };
    for (const bool isFromFront : {true, false}) {
        for (const Change& change : changes) {
            SCOPED_TRACE(std::string(change.what) + (isFromFront ? ", from the front" : ""));
            const auto part = boxPart();
            addFillet(*part,
                      {from(*part, kTopRight, isFromFront ? kFront : kBack, {{0, 1}, {1, 3}})});
            built(*part);
            addBeforeLast(*part, change.make());
            const auto [front, back] = nearEnds(built(*part));
            const double first = isFromFront ? front : back;
            const double last = isFromFront ? back : front;
            EXPECT_GT(first, 0.9);
            EXPECT_LT(first, 1.5);
            EXPECT_GT(last, 2.5);
            EXPECT_LT(last, 3.1);
        }
    }
}

// An extrusion turned to go down has the edges round its foot run the other way: each end is still
// between the same two sides.
TEST(ChangingFillet, KeepsItsEndsWhenAnExtrusionIsTurned) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto sketch = std::make_shared<hz::doc::Sketch>();
    const std::vector<Vec2> corners = {{0, 0}, {20, 0}, {20, 20}, {0, 20}};
    for (std::size_t i = 0; i < 4; ++i) {
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
    }
    part.addSketch(sketch);
    auto* plate = add(part, std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3::UnitZ, 10.0));
    built(part);
    const std::string id = plate->featureID();
    const std::string foot = hz::model::edgeNameBetween(
        id + "/cap_bottom", id + "/side:e" + std::to_string(sketch->entities()[1]->id()));
    const auto wayOfFoot = [&] {
        const auto found = hz::model::findEdges(*part.solid(), foot);
        return found.size() == 1 ? found.front()->halfEdge->origin->point : Vec3();
    };
    const Vec3 start = wayOfFoot();
    const Vec3 corner(20, 0, 0);
    addFillet(part, {from(part, foot, corner, {{0, 1}, {1, 3}})});
    const auto near = [&](double y, double down) {
        return radiusAt(built(part), {20, y, 0}, Vec3::UnitX, Vec3(0, 0, down));
    };
    EXPECT_NEAR(near(2, -1), 1.2, 1e-9);
    EXPECT_NEAR(near(18, -1), 2.8, 1e-9);

    ASSERT_TRUE(plate->setVector("direction", Vec3(0, 0, -1)));
    EXPECT_NEAR(near(2, 1), 1.2, 1e-9);
    EXPECT_NEAR(near(18, 1), 2.8, 1e-9);
    part.featureTree().setRollbackIndex(0);
    built(part);
    EXPECT_GT(wayOfFoot().distanceTo(start), 19.0) << "the edge is not turned: another example?";
}

// Where the same face is at both ends, or others are, the face on the left tells.
TEST(ChangingFillet, TellsTheEndsByTheFaceOnTheLeftToo) {
    const auto part = boxPart();
    const hz::topo::Solid& solid = *part->solid();
    const hz::topo::Edge& edge = *hz::model::findEdges(solid, kTopRight).front();
    const std::vector<const hz::topo::Solid*> bodies = {&solid};
    const hz::model::EdgeWay way = hz::model::edgeWayOf(edge);
    EXPECT_EQ(way.left, "a/top");
    EXPECT_EQ(way.atStart, std::vector<std::string>{"a/front"});
    EXPECT_EQ(way.atEnd, std::vector<std::string>{"a/back"});
    const auto runs = [&](const hz::model::EdgeWay& kept) {
        return hz::model::runsThatWay(bodies, edge, kept);
    };
    using Way = hz::model::EdgeWay;
    EXPECT_EQ(runs(way), std::optional(true));
    EXPECT_EQ(runs(Way{{"a/back"}, {"a/front"}, "a/right"}), std::optional(false));
    // The ends say more than the side does.
    EXPECT_EQ(runs(Way{{"a/back"}, {"a/front"}, "a/top"}), std::optional(false));
    // One end is enough.
    EXPECT_EQ(runs(Way{{"a/front"}, {"gone/x"}, ""}), std::optional(true));
    EXPECT_EQ(runs(Way{{"gone/x"}, {"a/front"}, ""}), std::optional(false));
    EXPECT_EQ(runs(Way{{"gone/x", "a/back"}, {}, "gone/y"}), std::optional(false));
    // The side, where they do not say, or say both.
    EXPECT_EQ(runs(Way{{}, {}, "a/top"}), std::optional(true));
    EXPECT_EQ(runs(Way{{}, {}, "a/right"}), std::optional(false));
    EXPECT_EQ(runs(Way{{"a/front"}, {"a/front"}, "a/right"}), std::optional(false));
    EXPECT_EQ(runs(Way{{"a/front", "a/back"}, {"gone/x"}, "a/top"}), std::optional(true));
    // A piece that is another now is of the same face.
    EXPECT_EQ(runs(Way{{"a/back/piece:3"}, {}, ""}), std::optional(false));
    EXPECT_EQ(runs(Way{{}, {}, "a/top/piece:1"}), std::optional(true));
    // Nothing tells.
    EXPECT_EQ(runs(Way{}), std::nullopt);
    EXPECT_EQ(runs(Way{{"gone/x"}, {"gone/y"}, "gone/z"}), std::nullopt);
    EXPECT_EQ(runs(Way{{}, {}, "a/front"}), std::nullopt);
}

// The faces a round falls into where its radius grows and shrinks are numbered as the radii go,
// whichever way the edge runs.
TEST(ChangingFillet, NumbersItsFacesAsItsRadiiGo) {
    for (const bool isFromFront : {true, false}) {
        SCOPED_TRACE(isFromFront);
        const auto part = boxPart();
        EdgeRadii radii = from(*part, kTopRight, kFront, {{0, 1}, {0.25, 3}, {1, 2}});
        if (!isFromFront) {
            // The same, for an edge that ran the other way when it was given.
            radii.radii = {{0, 2}, {0.75, 3}, {1, 1}};
            radii.way = {radii.way.atEnd, radii.way.atStart, "a/right"};
        }
        const auto* fillet = addFillet(*part, {radii});
        const std::string round = fillet->featureID() + "/fillet/" + kTopRight + "/";
        std::map<std::string, double> middles;
        for (const auto& face : hz::model::facePicks(built(*part))) {
            if (face.name.rfind(round, 0) == 0) middles[face.name] = face.middle.y;
        }
        ASSERT_EQ(middles.size(), 2u);
        const double first = middles.at(round + "0"), second = middles.at(round + "1");
        if (isFromFront) {
            EXPECT_NEAR(first, 2.5, 1e-6);
            EXPECT_NEAR(second, 12.5, 1e-6);
        } else {
            EXPECT_NEAR(first, 12.5, 1e-6);
            EXPECT_NEAR(second, 2.5, 1e-6);
        }
    }
}

// ---- Parameters

TEST(ChangingFillet, ItsRadiiAreParameters) {
    const auto part = boxPart();
    auto* fillet =
        addFillet(*part, {from(*part, kTopRight, kFront, {{0, 1}, {0.75, 2}, {0.5, 1}, {1, 3}}),
                          from(*part, "a/edge:left|top", {0, 0, 10}, {{0, 1}, {1, 2}})});
    const std::map<std::string, double> expected = {
        {"arcSegments", 32.0},      {"chordTolerance", 0.0},     {"radius1Start", 1.0},
        {"radius1Step1", 2.0},      {"radius1Step1Place", 0.75}, {"radius1Step2", 1.0},
        {"radius1Step2Place", 0.5}, {"radius1Stop", 3.0},        {"radius2Start", 2.0},
        {"radius2Stop", 1.0}};
    // No edge has the one radius, and it is no parameter then.
    std::map<std::string, double> all = fillet->parameters();
    all["arcSegments"] = 32.0;
    EXPECT_EQ(all, expected);
    using Kind = Feature::ParameterKind;
    EXPECT_EQ(fillet->parameterKind("radius1Step1Place"), Kind::Number);
    for (const char* length : {"radius1Start", "radius1Step1", "radius1Stop", "radius", "other"}) {
        EXPECT_EQ(fillet->parameterKind(length), Kind::Length) << length;
    }
    EXPECT_EQ(fillet->parameterKind("arcSegments"), Kind::Count);

    // The places may be in any order.
    const auto lost = [](double a, double b, double length) {
        return kSquare * length * (a * a + a * b + b * b) / 3.0;
    };
    const double left = lost(1, 2, 20);
    EXPECT_NEAR(volumeOf(built(*part)),
                4000.0 - left - lost(1, 1, 10) - lost(1, 2, 5) - lost(2, 3, 5), 1e-8);
    EXPECT_TRUE(fillet->setParameter("radius1Step1Place", 0.25));  // past the other
    EXPECT_TRUE(fillet->setParameter("radius1Stop", 1.5));
    EXPECT_NEAR(volumeOf(built(*part)),
                4000.0 - left - lost(1, 2, 5) - lost(2, 1, 5) - lost(1, 1.5, 10), 1e-8);

    const auto before = fillet->parameters();
    for (const double none : {0.0, -1.0, std::nan(""), HUGE_VAL}) {
        for (const char* name : {"radius1Start", "radius1Step1", "radius1Step1Place"}) {
            EXPECT_FALSE(fillet->setParameter(name, none)) << name << " " << none;
        }
    }
    EXPECT_FALSE(fillet->setParameter("radius1Step1Place", 1.0));
    EXPECT_FALSE(fillet->setParameter("radius3Start", 1.0));
    EXPECT_FALSE(fillet->setParameter("radius1Step3", 1.0));
    EXPECT_FALSE(fillet->setParameter("radius1StartPlace", 0.5));
    EXPECT_EQ(fillet->parameters(), before);

    // Two in one place, which only the build can tell.
    EXPECT_TRUE(fillet->setParameter("radius1Step1Place", 0.5));
    EXPECT_EQ(refusalOf(*part),
              "the places a radius is given at are to be one after another along the edge");
}

TEST(ChangingFillet, IsEditedByNumberAndByExpressionAndTakenBack) {
    const auto part = boxPart();
    part->parameterRegistry().setDefinitions({{"r", "2 mm"}});
    auto* fillet = addFillet(*part, {from(*part, kTopRight, kFront, {{0, 1}, {1, 3}})});
    const double first = volumeOf(built(*part));
    using Edit = hz::doc::EditFeatureCommand;
    part->undoStack().push(
        std::make_unique<Edit>(*part, fillet, std::map<std::string, double>{{"radius1Stop", 2.0}}));
    EXPECT_NEAR(volumeOf(built(*part)), 4000.0 - kSquare * 20.0 * 7.0 / 3.0, 1e-8);
    part->undoStack().push(std::make_unique<Edit>(
        *part, fillet, std::map<std::string, double>{}, std::nullopt, std::map<std::string, Vec3>{},
        std::map<std::string, std::string>{{"radius1Start", "(r * 2)"}}));
    EXPECT_NEAR(volumeOf(built(*part)), 4000.0 - kSquare * 20.0 * 28.0 / 3.0, 1e-8);
    EXPECT_DOUBLE_EQ(fillet->parameters().at("radius1Start"), 4.0);
    part->undoStack().undo();
    part->undoStack().undo();
    EXPECT_DOUBLE_EQ(volumeOf(built(*part)), first);
}

// A chord tolerance is for the largest radius there is.
TEST(ChangingFillet, IsDrawnAsFinelyAsItsLargestRadiusNeeds) {
    const auto part = boxPart();
    auto* fillet = addFillet(*part, {from(*part, kTopRight, kFront, {{0, 1}, {0.5, 4}, {1, 2}})});
    FilletFeature four({TopologyID::fromTag(kTopRight)}, 4.0);
    FilletFeature small({TopologyID::fromTag(kTopRight)}, 1.0);
    for (FilletFeature* each : {fillet, &four, &small}) {
        ASSERT_TRUE(each->setParameter("chordTolerance", 0.001));
    }
    EXPECT_EQ(fillet->arcSegments(), four.arcSegments());
    EXPECT_GT(fillet->arcSegments(), small.arcSegments());
}

// ---- Edges that carry on

// The straight side of a slot with radii of its own: the round ends of it keep the radius that each
// of its ends has.
TEST(ChangingFillet, EdgesThatCarryOnKeepTheRadiusTheyStartWith) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    // A box with one of its upright edges rounded: the top's border goes round it smoothly.
    part.featureTree().addFeature(box("a", {0, 0, 0}, {20, 20, 10}));
    add(part, std::make_unique<FilletFeature>(
                  std::vector<TopologyID>{TopologyID::fromTag("a/edge:back|right")}, 5.0));
    built(part);
    addFillet(part, {from(part, kTopRight, kFront, {{0, 1}, {1, 2}})});
    const hz::topo::Solid& made = built(part);
    // Along the right side it grows to 2, and has that round the corner and along the back.
    EXPECT_NEAR(radiusAt(made, {20, 1.5, 10}, Vec3::UnitX, Vec3::UnitZ), 1.1, 1e-9);
    EXPECT_NEAR(radiusAt(made, {5, 20, 10}, Vec3::UnitY, Vec3::UnitZ), 2.0, 1e-9);
}

// ---- What is refused

TEST(ChangingFillet, AnEdgeInPiecesIsRefused) {
    const auto part = boxPart();
    addFillet(*part, {from(*part, kTopRight, kFront, {{0, 1}, {1, 3}})});
    built(*part);
    addBeforeLast(*part, box("c", {15, 5, 5}, {10, 5, 10}, BodyOperation::Cut));
    EXPECT_EQ(refusalOf(*part),
              "the edge a/edge:right|top is in 2 pieces, and the radii along it are those of one "
              "edge: round each piece with radii of its own");
}

TEST(ChangingFillet, AnEdgeThatIsGoneOrCannotBeToldIsRefused) {
    const auto part = boxPart();
    EdgeRadii radii = from(*part, kTopRight, kFront, {{0, 1}, {1, 3}});
    radii.way = {{"gone/x"}, {"gone/y"}, "gone/z"};
    addFillet(*part, {radii});
    EXPECT_EQ(refusalOf(*part),
              "which end of the edge a/edge:right|top its radii start at cannot be told any more: "
              "none of the faces that were about it is there");
    part->featureTree().removeFeature(1);
    radii.edge = TopologyID::fromTag("a/edge:none");
    addFillet(*part, {radii});
    EXPECT_EQ(refusalOf(*part), "the part has no edge a/edge:none");
    EXPECT_FALSE(EdgeRadii::along(*boxPart()->solid(), "a/edge:none", {{0, 1}, {1, 2}}));
}

TEST(ChangingFillet, AnEdgeGivenTwiceIsRefused) {
    // In a slot's two halves, each with an edge of its own, which are one once the slot is gone.
    const auto part = boxPart();
    auto* slot = add(*part, box("c", {15, 5, 5}, {10, 5, 10}, BodyOperation::Cut));
    built(*part);
    const std::string zero = kTopRight + "/piece:0", one = kTopRight + "/piece:1";
    addFillet(*part, {from(*part, zero, kFront, {{0, 1}, {1, 2}})}, {one});
    built(*part);
    slot->setSuppressed(true);
    EXPECT_EQ(refusalOf(*part),
              "the edge a/edge:right|top is chosen twice, once with a radius that changes along "
              "it");
}

TEST(ChangingFillet, RadiiGivenTwiceForAnEdgeAreRefused) {
    // Not the one of them left out: both are sizes of the fillet, to be edited.
    const auto part = boxPart();
    addFillet(*part, {from(*part, kTopRight, kFront, {{0, 1}, {1, 2}}),
                      from(*part, kTopRight, kFront, {{0, 3}, {1, 1}})});
    EXPECT_EQ(refusalOf(*part), "the edge a/edge:right|top has radii along it given twice");
}

TEST(ChangingFillet, RadiiThatAreNoneAreRefused) {
    const std::string whole =
        "a radius that changes is to be given from where the edge starts, at 0, to where it ends, "
        "at 1";
    const std::vector<std::pair<Radii, std::string>> none = {
        {{}, "the fillet's radius must be more than 0"},
        {{{0, 1}}, whole},
        {{{0.5, 1}, {1, 2}}, whole},
        {{{0, 1}, {1, 0}}, "the fillet's radius must be more than 0"},
        {{{0, 1}, {std::nan(""), 1}, {1, 1}}, "a place along an edge is to be a number"}};
    for (const auto& [radii, why] : none) {
        const auto part = boxPart();
        auto* fillet = addFillet(*part, {*EdgeRadii::along(*part->solid(), kTopRight, radii)});
        EXPECT_EQ(refusalOf(*part), why);
        EXPECT_GE(fillet->arcSegments(), 1);
        fillet->parameters();
    }
}

// The rim of a rod is one edge, which ends where it starts.
TEST(ChangingFillet, AnEdgeThatClosesEndsAsItStarts) {
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto rod = PrimitiveFeature::makeCylinder(5.0, 10.0);
    rod->restoreFeatureID("rod");
    part.featureTree().addFeature(std::move(rod));
    const std::string rim = "rod/edge:side|top";
    const double before = volumeOf(built(part));
    ASSERT_EQ(hz::model::findEdges(*part.solid(), rim).size(), 1u);
    auto* fillet = addFillet(part, {from(part, rim, {5, 0, 10}, {{0, 1}, {1, 2}})});
    EXPECT_NE(refusalOf(part).find("closes, and its radius at its end is not the one at its start"),
              std::string::npos);
    ASSERT_TRUE(fillet->setParameter("radius1Stop", 1.0));
    const double even = volumeOf(built(part));
    EXPECT_LT(even, before);
    part.featureTree().removeFeature(1);
    built(part);
    addFillet(part, {from(part, rim, {5, 0, 10}, {{0, 1}, {0.5, 2}, {1, 1}})});
    EXPECT_LT(volumeOf(built(part)), even);
}

// ---- The names it keeps

TEST(ChangingFillet, KeepsTheNamesOfItsEdgesAndOfTheFacesThatTellTheirEnds) {
    const auto part = boxPart();
    FilletFeature fillet({TopologyID::fromTag("a/edge:left|top")}, 1.0,
                         {from(*part, kTopRight, kFront, {{0, 1}, {1, 3}}),
                          from(*part, "a/edge:front|left", {0, 0, 0}, {{0, 1}, {1, 2}})});
    std::vector<std::string> names;
    for (const auto& reference : fillet.storedReferences()) {
        const bool isEdge = names.size() < 3;
        EXPECT_EQ(reference.kind, isEdge ? hz::doc::StoredReference::Kind::Edge
                                         : hz::doc::StoredReference::Kind::Face);
        EXPECT_EQ(reference.isListed, isEdge);
        names.push_back(reference.name);
    }
    ASSERT_EQ(names, (std::vector<std::string>{"a/edge:left|top", kTopRight, "a/edge:front|left",
                                               "a/front", "a/back", "a/top", "a/top", "a/bottom",
                                               "a/front"}));
    fillet.setStoredReference(4, "b/back");
    fillet.setStoredReference(8, "b/front");
    EXPECT_EQ(fillet.changing()[0].way.atEnd, std::vector<std::string>{"b/back"});
    EXPECT_EQ(fillet.changing()[1].way.left, "b/front");
    // The radii go with the edge, and go where it does.
    fillet.setStoredReference(1, "b/edge");
    EXPECT_EQ(fillet.edgeIds()[1].tag(), "b/edge");
    EXPECT_EQ(fillet.changing()[0].edge.tag(), "b/edge");
    fillet.setStoredReference(1, "");
    ASSERT_EQ(fillet.edgeIds().size(), 2u);
    ASSERT_EQ(fillet.changing().size(), 1u);
    EXPECT_EQ(fillet.changing()[0].edge.tag(), "a/edge:front|left");
}
