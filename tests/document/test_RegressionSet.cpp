// Stage 3's regression set (the spec's stage 3 regression list): what master built that stage 3
// refuses, or builds but cannot show exactly, as a user makes it. Each case is built as master
// built it (a feature named the older ways builds master's faceted construction) and as stage 3
// builds it (Stable, exactly). Decision 1b: where the exact build fails, the feature fails with
// its reason, and master's construction never runs in its place. Measured against master just
// before stage 3 (6e822892, Ruling 42). At the end, stage 5's: what a fillet or a chamfer made of
// the facets that the Boolean on facets left, and does not of those of the exact one's result,
// and a cut that was lost and is mended, found by building 2,000 random parts with both
// (test_RandomParts).

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/Solid.h"

using hz::doc::Document;
using hz::doc::DocumentType;
using hz::doc::ExactNoteKind;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

constexpr double kPi = hz::math::kPi;

using Profile = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

std::shared_ptr<hz::draft::DraftEntity> line(Vec2 a, Vec2 b) {
    return std::make_shared<hz::draft::DraftLine>(a, b);
}

std::shared_ptr<hz::draft::DraftEntity> arc(Vec2 centre, double radius, double from, double to) {
    return std::make_shared<hz::draft::DraftArc>(centre, radius, from, to);
}

Profile rectangle(double x0, double y0, double x1, double y1) {
    return {line({x0, y0}, {x1, y0}), line({x1, y0}, {x1, y1}), line({x1, y1}, {x0, y1}),
            line({x0, y1}, {x0, y0})};
}

/// A part of one revolve of @p profile about the sketch's Y axis through @p angle, its feature
/// named @p naming; built.
struct Revolved {
    Document part;
    bool built = false;
};

std::unique_ptr<Revolved> revolved(const Profile& profile, double angle,
                                   hz::model::NamingScheme naming) {
    auto out = std::make_unique<Revolved>();
    out->part.setType(DocumentType::Part);
    auto sketch = std::make_shared<hz::doc::Sketch>();
    for (const auto& entity : profile) sketch->addEntity(entity);
    out->part.addSketch(sketch);
    auto revolve =
        std::make_unique<hz::doc::RevolveFeature>(sketch, Vec3(0, 0, 0), Vec3(0, 1, 0), angle);
    revolve->setNaming(naming);
    out->part.featureTree().addFeature(std::move(revolve));
    out->built = out->part.rebuildModel();
    return out;
}

/// Master built @p profile turned through @p angle, and stage 3 refuses it with @p why after
/// "could not be built exactly: ", leaving no part, faceted or exact.
void expectRefusedWhereMasterBuilt(const Profile& profile, double angle, const std::string& why) {
    const auto masters = revolved(profile, angle, hz::model::NamingScheme::FromGeometry);
    EXPECT_TRUE(masters->built) << "master's construction built it: "
                                << masters->part.lastBuildMessage();
    EXPECT_NE(masters->part.solid(), nullptr);

    const auto exact = revolved(profile, angle, hz::model::NamingScheme::Stable);
    EXPECT_FALSE(exact->built);
    EXPECT_EQ(exact->part.lastBuildMessage(),
              "Feature 'Revolve' failed: could not be built exactly: " + why);
    EXPECT_EQ(exact->part.solid(), nullptr) << "master's construction never runs in its place";
    EXPECT_EQ(exact->part.exactSolid(), nullptr);
}

}  // namespace

// A revolve whose profile's arc reaches the axis between its ends turns into a surface pinched to
// a cusp on the axis inside the face: a circle that touches the axis (a horn torus), an arc
// through the axis closed by a line (a D whose round side touches it), and a ring's inner side
// bulging to the axis. The exact faces have no topology for a pole inside a face's region, so
// the revolve is refused; master faceted each, a whole turn and a quarter.
TEST(RegressionSet, AnArcThatReachesTheAxisBetweenItsEndsIsRefused) {
    for (const double angle : {2 * kPi, kPi / 2}) {
        SCOPED_TRACE(angle);
        expectRefusedWhereMasterBuilt({std::make_shared<hz::draft::DraftCircle>(Vec2(1, 0), 1.0)},
                                      angle,
                                      "an arc of the profile about (1, 0) reaches the axis "
                                      "between its ends");
        expectRefusedWhereMasterBuilt({arc({1, 0}, 1, kPi / 2, 3 * kPi / 2), line({1, -1}, {1, 1})},
                                      angle,
                                      "an arc of the profile about (1, 0) reaches the axis "
                                      "between its ends");
        expectRefusedWhereMasterBuilt({line({2, -2}, {4, -2}), line({4, -2}, {4, 2}),
                                       line({4, 2}, {2, 2}), arc({2, 0}, 2, kPi / 2, 3 * kPi / 2)},
                                      angle,
                                      "an arc of the profile about (2, 0) reaches the axis "
                                      "between its ends");
    }
}

// A revolve whose profile has regions on both sides of the axis: master turned each region and
// joined them with its Boolean. Stages 3 and 4 refused it; the exact Boolean joins what the two
// sides make (stage 5), whether the regions' turns overlap (a whole turn, or regions whose radii
// overlap) or not.
TEST(RegressionSet, RegionsOnBothSidesOfTheAxisAreJoined) {
    Profile apart = rectangle(1, 0, 2, 3);
    for (auto& entity : rectangle(-3, 0, -2, 3)) apart.push_back(entity);
    Profile overlapping = rectangle(1, 0, 3, 3);
    for (auto& entity : rectangle(-2, 1, -1.5, 2)) overlapping.push_back(entity);
    struct Case {
        const char* what;
        const Profile& profile;
        double angle, volume;
        std::size_t shells;
    };
    for (const Case& c : {Case{"side by side", apart, 2 * kPi, 24 * kPi, 1},
                          Case{"side by side, a quarter turn", apart, kPi / 2, 6 * kPi, 2},
                          Case{"one within the other", overlapping, 2 * kPi, 24 * kPi, 1},
                          Case{"one within the other, a quarter turn", overlapping, kPi / 2,
                               kPi / 4 * (24 + 1.75), 2}}) {
        SCOPED_TRACE(c.what);
        const auto masters = revolved(c.profile, c.angle, hz::model::NamingScheme::FromGeometry);
        EXPECT_TRUE(masters->built) << masters->part.lastBuildMessage();
        const auto exact = revolved(c.profile, c.angle, hz::model::NamingScheme::Stable);
        ASSERT_TRUE(exact->built) << exact->part.lastBuildMessage();
        ASSERT_NE(exact->part.exactSolid(), nullptr) << exact->part.exactNote();
        EXPECT_EQ(exact->part.exactSolid()->shellCount(), c.shells);
        const auto props = hz::model::MassPropertiesCalculator::compute(*exact->part.exactSolid());
        ASSERT_TRUE(props.valid) << props.problem;
        EXPECT_NEAR(props.volume, c.volume, 1e-9 * c.volume);
    }
}

// What two sides of an axis make can leave a step thinner than the facets of a coarse revolve are
// deep. The facets either side of it passed through one another, and the revolve failed for it: it
// is cut finer there.
TEST(RegressionSet, AThinStepBetweenTheTwoSidesOfACoarseRevolveIsBuilt) {
    const auto polygon = [](const std::vector<Vec2>& corners) {
        Profile out;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            out.push_back(line(corners[i], corners[(i + 1) % corners.size()]));
        }
        return out;
    };
    struct Case {
        std::vector<Vec2> one, other;
        double angle;
    };
    for (const Case& c :
         {Case{{{1.433, 2.011}, {5.580, 2.011}, {5.234, 6.535}},
               {{-5.207, 5.856}, {-7.615, 5.856}, {-10.146, 6.911}},
               2 * kPi},
          // Its facets fold over on the way finer.
          Case{{{4.65178, 2.08046}, {9.50882, 2.08046}, {9.50882, 4.11645}, {4.65178, 4.11645}},
               {{-1.59409, 0.972267}, {-4.10921, 0.972267}, {-6.09187, 5.4687}},
               5.25751}}) {
        SCOPED_TRACE(c.angle);
        Profile profile = polygon(c.one);
        for (auto& entity : polygon(c.other)) profile.push_back(entity);
        Document part;
        part.setType(DocumentType::Part);
        auto sketch = std::make_shared<hz::doc::Sketch>();
        for (const auto& entity : profile) sketch->addEntity(entity);
        part.addSketch(sketch);
        auto revolve = std::make_unique<hz::doc::RevolveFeature>(sketch, Vec3(0, 0, 0),
                                                                 Vec3(0, 1, 0), c.angle);
        ASSERT_TRUE(revolve->setParameter("segments", 7));
        part.featureTree().addFeature(std::move(revolve));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_NE(part.exactSolid(), nullptr);
        ASSERT_NE(part.solid(), nullptr);
        EXPECT_TRUE(hz::topo::GeometryValidator::isGeometricallyValid(*part.solid()))
            << hz::topo::GeometryValidator::report(*part.solid());
    }
}

// Built, but shown and measured from its facets, as master showed it: a revolve whose face comes
// to a cusp at a pole, its surface opening from the pole at under 30 degrees and wider further
// out (Ruling 9). The read point refuses such a pole at once, saying why, and the part's exact
// counterpart is dropped with that note. An apple (the part of a circle outside the axis it
// crosses) with R/r 0.87 has one; 0.86 does not, and is exact. So has an arc that meets the axis
// tangentially at its end. Their faceted parts are master's: the counts master's Stable revolve
// gave at 6e822892.
TEST(RegressionSet, ACuspAtAPoleIsShownFromItsFacets) {
    const auto apple = [](double R) {
        const double h = std::sqrt(1 - R * R);
        const double a = std::acos(-R);
        return Profile{arc({R, 0}, 1, -a, a), line({0, h}, {0, -h})};
    };
    struct Case {
        const char* what;
        Profile profile;
        std::size_t faces, edges, vertices;
    };
    const std::vector<Case> cases = {
        {"an apple of R/r 0.87", apple(0.87), 864, 1696, 834},
        {"an arc tangent to the axis at its end",
         {arc({1, 0}, 1, kPi, 3 * kPi / 2), line({1, -1}, {1, 0}), line({1, 0}, {0, 0})},
         289,
         576,
         289}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto masters = revolved(c.profile, 2 * kPi, hz::model::NamingScheme::FromGeometry);
        EXPECT_TRUE(masters->built) << masters->part.lastBuildMessage();
        const auto exact = revolved(c.profile, 2 * kPi, hz::model::NamingScheme::Stable);
        ASSERT_TRUE(exact->built) << exact->part.lastBuildMessage();
        ASSERT_NE(exact->part.solid(), nullptr);
        EXPECT_EQ(exact->part.solid()->faceCount(), c.faces);
        EXPECT_EQ(exact->part.solid()->edgeCount(), c.edges);
        EXPECT_EQ(exact->part.solid()->vertexCount(), c.vertices);
        EXPECT_EQ(exact->part.exactSolid(), nullptr) << "shown and measured from its facets";
        EXPECT_EQ(exact->part.exactNoteKind(), ExactNoteKind::ShownFromFacets);
        EXPECT_NE(exact->part.exactNote().find("the face comes to a cusp at a pole"),
                  std::string::npos)
            << exact->part.exactNote();
    }
    const auto clear = revolved(apple(0.86), 2 * kPi, hz::model::NamingScheme::Stable);
    ASSERT_TRUE(clear->built) << clear->part.lastBuildMessage();
    EXPECT_NE(clear->part.exactSolid(), nullptr) << clear->part.exactNote();
}

// Not refused, and lost for a while: a plate extruded with a hole in its profile, an outer edge of
// it chamfered. Its caps are faces with holes in them since stage 3, where master cut each in two,
// and the chamfer left the holes out: "Chamfer produced non-manifold topology".
TEST(RegressionSet, AHoledExtrusionChamfersAsOnMaster) {
    for (const auto naming :
         {hz::model::NamingScheme::FromGeometry, hz::model::NamingScheme::Stable}) {
        SCOPED_TRACE(naming == hz::model::NamingScheme::Stable ? "exact" : "master's");
        Document part;
        part.setType(DocumentType::Part);
        auto sketch = std::make_shared<hz::doc::Sketch>();
        for (const auto& entity : rectangle(0, 0, 40, 30)) sketch->addEntity(entity);
        sketch->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(20, 15), 5.0));
        part.addSketch(sketch);
        auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 10.0);
        extrude->setNaming(naming);
        part.featureTree().addFeature(std::move(extrude));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        const double before = hz::model::MassPropertiesCalculator::compute(*part.solid()).volume;

        // The top edge at the front, by its name.
        std::vector<hz::topo::TopologyID> front;
        for (const auto& e : part.solid()->edges()) {
            const Vec3 a = e.halfEdge->origin->point;
            const Vec3 b = e.halfEdge->twin->origin->point;
            if (std::abs(a.y) < 1e-9 && std::abs(b.y) < 1e-9 && std::abs(a.z - 10) < 1e-9 &&
                std::abs(b.z - 10) < 1e-9) {
                front.push_back(e.topoId);
            }
        }
        ASSERT_EQ(front.size(), 1u);
        auto chamfer = std::make_unique<hz::doc::ChamferFeature>(front, 1.0);
        chamfer->setNaming(naming);
        part.featureTree().addFeature(std::move(chamfer));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume,
                    before - 20.0, 1e-8);
        EXPECT_EQ(part.solid()->genus(), 1) << "the hole is still there";
    }
}

// An edge that runs into a round wall at a slant: a post that stands through a block's front edge,
// its axis behind the front, and the edge up to it rounded or bevelled. The post's exact side has a
// corner there, where it meets the top and the front, so its facets do too, and four faces meet
// where the edge ends. Of the facets that the old Boolean left it was one facet, and three. A
// fillet or a chamfer on facets ends only where one flat face closes it off, and is refused, saying
// so; the exact ones of stage 6 end on the round wall itself. Ten of 1,148 random parts' fillets,
// chamfers and shells were lost so, where 52 that failed before are built.
TEST(RegressionSet, AnEdgeThatRunsIntoARoundWallAtASlantIsNotRoundedYet) {
    using hz::doc::PrimitiveFeature;
    const auto edgeBesideThePost = [](const hz::topo::Solid& solid) {
        std::vector<hz::topo::TopologyID> found;
        for (const auto& edge : solid.edges()) {
            const Vec3& a = edge.halfEdge->origin->point;
            const Vec3& b = edge.halfEdge->twin->origin->point;
            const auto on = [](const Vec3& p) {
                return std::abs(p.y) < 1e-9 && std::abs(p.z - 20.0) < 1e-9 && p.x < 20.0;
            };
            if (on(a) && on(b)) found.push_back(edge.topoId);
        }
        return found;
    };
    struct Case {
        const char* what;
        bool chamfer, slanting;
        const char* why;
    };
    const char* const filletsWhy =
        "a fillet cannot end yet where more than three faces meet, as where an edge runs into a "
        "round wall at a slant: edge block/edge:front|top/piece:0";
    const char* const chamfersWhy =
        "a chamfer cannot end yet where more than three faces meet, as where an edge runs into a "
        "round wall at a slant: edge block/edge:front|top/piece:0";
    for (const Case& c :
         {Case{"a fillet", false, true, filletsWhy}, Case{"a chamfer", true, true, chamfersWhy},
          Case{"a fillet, the wall square to it", false, false, nullptr},
          Case{"a chamfer, the wall square to it", true, false, nullptr}}) {
        SCOPED_TRACE(c.what);
        for (const bool exact : {false, true}) {
            SCOPED_TRACE(exact ? "exact" : "as before");
            Document part;
            part.setType(DocumentType::Part);
            auto block = PrimitiveFeature::makeBox(40, 30, 20);
            block->restoreFeatureID("block");
            // A post through the edge; or one as wide as the block is deep, a flat side for a wall.
            auto post = c.slanting ? PrimitiveFeature::makeCylinder(10, 40)
                                   : PrimitiveFeature::makeBox(20, 20, 40);
            post->restoreFeatureID("post");
            ASSERT_TRUE(
                post->setVector("basePoint", c.slanting ? Vec3(20, 5, 0) : Vec3(10, -5, 0)));
            post->setOperation(hz::doc::BodyOperation::Join);
            if (!exact) {
                block->setNaming(hz::model::NamingScheme::FromGeometry);
                post->setNaming(hz::model::NamingScheme::FromGeometry);
            }
            part.featureTree().addFeature(std::move(block));
            part.featureTree().addFeature(std::move(post));
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            const double before =
                hz::model::MassPropertiesCalculator::compute(*part.solid()).volume;
            auto edges = edgeBesideThePost(*part.solid());
            ASSERT_EQ(edges.size(), 1u);
            if (c.chamfer) {
                part.featureTree().addFeature(
                    std::make_unique<hz::doc::ChamferFeature>(std::move(edges), 1.0));
            } else {
                part.featureTree().addFeature(
                    std::make_unique<hz::doc::FilletFeature>(std::move(edges), 1.0));
            }
            const bool built = part.rebuildModel();
            if (exact && c.slanting) {
                EXPECT_FALSE(built);
                EXPECT_EQ(part.lastBuildMessage(), std::string("Feature '") +
                                                       (c.chamfer ? "Chamfer" : "Fillet") +
                                                       "' failed: " + c.why);
                continue;
            }
            ASSERT_TRUE(built) << part.lastBuildMessage();
            // What is taken off along it, some 11 long to the post, 10 to the flat wall.
            const double off =
                before - hz::model::MassPropertiesCalculator::compute(*part.solid()).volume;
            const double section = c.chamfer ? 0.5 : 1.0 - kPi / 4;
            EXPECT_NEAR(off, section * (c.slanting ? 11.34 : 10.0), 0.1);
        }
    }
}

// A bore that touches the inside of the rod it is in, along a line: a wall of no thickness, which
// the exact part has and the facets either side of it must not cross. Where a cut leaves the rod's
// ends and the plate's sides cut at places of their own, they did: the cut failed, and master built
// it. Found as seed 1971 of the random parts.
TEST(RegressionSet, AWallOfNoThicknessIsCutIntoFacets) {
    struct Case {
        const char* what;
        double rod, bore, height;  ///< the rod's axis, over the plate's bottom
        int segments;
        double wide, from;  ///< the box cut from below, along y
    };
    for (const Case& c : {Case{"out of the plate's bottom", 4.5, 3.5, 4, 32, 10, 17.5},
                          Case{"beyond the rod", 4.5, 3.5, 4, 32, 25, 17.5},
                          Case{"right through", 4.5, 3.5, 4, 64, 60, -5},
                          // What the Boolean on facets lost.
                          Case{"inside the plate", 6, 2, 5, 32, 10, 17.5}}) {
        SCOPED_TRACE(c.what);
        Document part;
        part.setType(DocumentType::Part);
        const auto add = [&part, &c](std::unique_ptr<hz::doc::PrimitiveFeature> feature, Vec3 at,
                                     Vec3 axis, hz::doc::BodyOperation operation) {
            EXPECT_TRUE(feature->setVector("basePoint", at));
            EXPECT_TRUE(feature->setVector("axisDirection", axis));
            feature->setOperation(operation);
            if (feature->parameters().count("segments") != 0) {
                feature->setParameter("segments", c.segments);
            }
            part.featureTree().addFeature(std::move(feature));
        };
        using hz::doc::BodyOperation;
        using hz::doc::PrimitiveFeature;
        add(PrimitiveFeature::makeBox(45, 40, 10), {0, 0, 0}, {0, 0, 1}, BodyOperation::NewBody);
        add(PrimitiveFeature::makeCylinder(c.rod, 55), {-5, 20, c.height}, {1, 0, 0},
            BodyOperation::Join);
        add(PrimitiveFeature::makeCylinder(c.bore, 55), {-5, 20, c.height + c.rod - c.bore},
            {1, 0, 0}, BodyOperation::Cut);
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        add(PrimitiveFeature::makeBox(10, c.wide, 8), {7.5, c.from, -1}, {0, 0, 1},
            BodyOperation::Cut);
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.exactSolid(), nullptr) << part.exactNote();
        EXPECT_TRUE(hz::topo::GeometryValidator::isGeometricallyValid(*part.solid()))
            << hz::topo::GeometryValidator::report(*part.solid());
        const double exact =
            hz::model::MassPropertiesCalculator::compute(*part.exactSolid()).volume;
        EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume, exact,
                    0.01 * exact);
        // Finer beside the wall, not all over.
        EXPECT_LT(part.solid()->faceCount(), 1500u);
    }
}
