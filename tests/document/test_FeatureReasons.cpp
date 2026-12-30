// A failing feature says why, in the user's terms — not "Feature 'X' failed
// to execute".

#include <gtest/gtest.h>

#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include "../Solids.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

using hz::doc::Document;
using hz::doc::Sketch;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

std::shared_ptr<Sketch> polyline(std::initializer_list<Vec2> points, bool close) {
    auto sketch = std::make_shared<Sketch>();
    std::vector<Vec2> pts(points);
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(pts[i], pts[i + 1]));
    }
    if (close) sketch->addEntity(std::make_shared<hz::draft::DraftLine>(pts.back(), pts.front()));
    return sketch;
}

bool contains(const std::string& haystack, const std::string& needle) {
    return haystack.find(needle) != std::string::npos;
}

/// Rebuild; require failure at `index` and return the message.
std::string failureAt(Document& doc, int index) {
    EXPECT_FALSE(doc.rebuildModel());
    EXPECT_EQ(doc.failedFeatureIndex(), index);
    return doc.lastBuildMessage();
}

}  // namespace

TEST(FeatureReasonsTest, AnOpenProfileSaysWhereItIsOpen) {
    // Three sides of a square: the ends at (0, 0) and (0, 10) do not meet.
    auto open = polyline({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, false);
    std::string why;
    EXPECT_EQ(
        hz::model::exact::extrude(open->entities(), open->plane(), Vec3(0, 0, 1), 5.0, "x", &why),
        nullptr);
    EXPECT_TRUE(contains(why, "open")) << why;
    EXPECT_TRUE(contains(why, "(0, 0)")) << why;
    EXPECT_TRUE(contains(why, "(0, 10)")) << why;

    Document doc;
    doc.featureTree().addFeature(
        std::make_unique<hz::doc::ExtrudeFeature>(open, Vec3(0, 0, 1), 5.0));
    const std::string message = failureAt(doc, 0);
    EXPECT_TRUE(contains(message, "Extrude")) << message;
    EXPECT_TRUE(contains(message, "open")) << message;
}

TEST(FeatureReasonsTest, AnExtrusionAlongItsOwnPlaneSweepsNoVolume) {
    auto square = polyline({{0, 0}, {1, 0}, {1, 1}, {0, 1}}, true);
    std::string why;
    EXPECT_EQ(hz::model::exact::extrude(square->entities(), square->plane(), Vec3(1, 0, 0), 5.0,
                                        "x", &why),
              nullptr);
    EXPECT_TRUE(contains(why, "sketch plane")) << why;
    EXPECT_EQ(hz::model::exact::extrude(square->entities(), square->plane(), Vec3(0, 0, 1), 0.0,
                                        "x", &why),
              nullptr);
    EXPECT_TRUE(contains(why, "distance")) << why;
}

TEST(FeatureReasonsTest, ARevolveAcrossItsAxisSaysSo) {
    // A rectangle straddling the Y axis: revolving it would self-intersect.
    auto straddle = polyline({{-2, 0}, {2, 0}, {2, 5}, {-2, 5}}, true);
    std::string why;
    EXPECT_EQ(hz::model::exact::revolve(straddle->entities(), straddle->plane(), Vec3(0, 0, 0),
                                        Vec3(0, 1, 0), hz::math::kPi, "x", &why),
              nullptr);
    EXPECT_TRUE(contains(why, "one side of the axis")) << why;
}

TEST(FeatureReasonsTest, AFilletOnAMissingEdgeNamesIt) {
    Document doc;
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    doc.featureTree().addFeature(std::make_unique<hz::doc::FilletFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::make("box", "no_such_edge")}, 1.0));
    const std::string message = failureAt(doc, 1);
    EXPECT_TRUE(contains(message, "no_such_edge"))
        << "the fillet's own message is not dropped: " << message;
}

TEST(FeatureReasonsTest, ImpossiblePrimitiveDimensionsSaySo) {
    Document doc;
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeSphere(0.0));
    const std::string message = failureAt(doc, 0);
    EXPECT_TRUE(contains(message, "dimensions")) << message;
}

// A feature that works on what the part has, with nothing there yet: it says that.
TEST(FeatureReasonsTest, AFeatureWithNoBodyToWorkOnSaysSo) {
    using hz::topo::TopologyID;
    using Made = std::unique_ptr<hz::doc::Feature>;
    std::vector<std::pair<Made, const char*>> all;
    const auto add = [&all](Made made, const char* why) { all.emplace_back(std::move(made), why); };
    const auto edge = [] {
        return std::vector<TopologyID>{TopologyID::fromTag("box/edge:front|top")};
    };
    add(std::make_unique<hz::doc::DraftFeature>(Vec3(0, 0, 1), Vec3(0, 0, 0),
                                                5.0 * hz::math::kDegToRad),
        "there is no body to draft");
    add(std::make_unique<hz::doc::ShellFeature>(1.0, std::vector<TopologyID>{}),
        "there is no body to shell");
    add(std::make_unique<hz::doc::ShellFeature>(
            1.0, std::vector<TopologyID>{TopologyID::fromTag("box/top")}),
        "there is no body to shell");
    add(std::make_unique<hz::doc::FilletFeature>(edge(), 1.0), "there is no body to fillet");
    add(std::make_unique<hz::doc::ChamferFeature>(edge(), 1.0), "there is no body to chamfer");
    add(hz::doc::HoleFeature::make("box/top", Vec3(1, 1, 1), 1.0, 1.0), "");
    add(hz::doc::MirrorFeature::make(Vec3(0, 0, 0), Vec3(1, 0, 0)), "there is no body to mirror");
    add(hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), 5.0, 3), "there is no body to pattern");
    add(std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Union),
        "there are no bodies to combine");
    for (auto& [feature, why] : all) {
        SCOPED_TRACE(feature->name());
        Document doc;
        doc.featureTree().addFeature(std::move(feature));
        const std::string message = failureAt(doc, 0);
        EXPECT_TRUE(contains(message, std::string(" failed: ") + why)) << message;
    }
}

TEST(FeatureReasonsTest, ASweepWithoutAPathSaysSo) {
    Document doc;
    doc.featureTree().addFeature(
        std::make_unique<hz::doc::SweepFeature>(polyline({{0, 0}, {1, 0}, {1, 1}}, true), nullptr));
    const std::string message = failureAt(doc, 0);
    EXPECT_TRUE(contains(message, "missing")) << message;
}

TEST(FeatureReasonsTest, BooleanReasonsDistinguishEmptyFromFailed) {
    auto a = hz::test::makeBox(10, 10, 10);
    auto b = hz::test::makeBox(10, 10, 10);
    std::string why;
    EXPECT_EQ(hz::test::combined(*a, *b, hz::model::BooleanType::Subtract, &why), nullptr);
    EXPECT_TRUE(contains(why, "removes the whole body")) << why;

    auto far = hz::model::Pattern::transformed(*b, hz::math::Mat4::translation(Vec3(100, 0, 0)));
    EXPECT_EQ(hz::test::combined(*a, *far, hz::model::BooleanType::Intersect, &why), nullptr);
    EXPECT_TRUE(contains(why, "do not overlap")) << why;
}

namespace {

/// A feature whose kernel returns a malformed solid: a box with a stray
/// vertex that belongs to no edge or face, which no solid can have; or,
/// @p offItsEdges, one with a corner that is off the edges that end at it.
class MalformedFeature : public hz::doc::Feature {
public:
    explicit MalformedFeature(bool offItsEdges = false) : m_offItsEdges(offItsEdges) {}
    std::string name() const override { return "Malformed"; }
    std::string featureID() const override { return "malformed_1"; }
    bool createsNewBody() const override { return true; }
    std::unique_ptr<hz::topo::Solid> body(const hz::doc::BuildContext& /*context*/,
                                          std::string* /*reason*/) const override {
        auto box = hz::model::exact::makeBlock({0, 0, 0}, {1, 1, 1});
        if (m_offItsEdges) {
            box->vertices().front().point.x -= 0.01;
        } else {
            box->allocVertex()->point = Vec3(5, 5, 5);
        }
        return box;
    }

private:
    bool m_offItsEdges;
};

}  // namespace

TEST(FeatureReasonsTest, AMalformedResultStopsAtTheFeatureThatMadeIt) {
    Document doc;
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    doc.featureTree().addFeature(std::make_unique<MalformedFeature>());
    const std::string message = failureAt(doc, 1);
    EXPECT_TRUE(contains(message, "not a valid solid")) << message;
}

// Nor is one whose counts are right and whose geometry is not: it stops there too, and says what of
// it is wrong.
TEST(FeatureReasonsTest, AResultThatIsOffItsEdgesStopsAtTheFeatureThatMadeIt) {
    Document doc;
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    doc.featureTree().addFeature(std::make_unique<MalformedFeature>(/*offItsEdges=*/true));
    const std::string message = failureAt(doc, 1);
    EXPECT_TRUE(contains(message, "the result is not a valid solid: ")) << message;
    EXPECT_TRUE(contains(message, "0.01")) << "how far off: " << message;
}
