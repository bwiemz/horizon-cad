// Phase 157: a flat face's plane, found by its name as a sketch keeps it.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "horizon/math/Mat4.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/TopologyID.h"

using hz::math::Mat4;
using hz::math::Vec3;
using hz::model::planeOfFace;
using hz::model::PrimitiveFactory;
using hz::model::wholeFaceName;

TEST(FacePlaneTest, AFaceIsNamedWholeWithoutItsPieces) {
    EXPECT_EQ(wholeFaceName("extrude_1/cap_top"), "extrude_1/cap_top");
    EXPECT_EQ(wholeFaceName("extrude_1/cap_top/piece:0"), "extrude_1/cap_top");
    EXPECT_EQ(wholeFaceName("extrude_1/cap_top/piece:0/piece:3"), "extrude_1/cap_top");
    EXPECT_EQ(wholeFaceName("box/top/pattern_2:1/piece:0"), "box/top/pattern_2:1")
        << "a pattern's copy is a face of its own";
    EXPECT_EQ(wholeFaceName("box/top/piece:1/pattern_2:1"), "box/top/pattern_2:1");
    EXPECT_EQ(wholeFaceName("revolve_1/side:e4/facet:2"), "revolve_1/side:e4/facet:2");
    // An edge's, each of its faces in pieces or not: the other face's name after one's piece went
    // with the number, and all a cut face's edges had one name.
    EXPECT_EQ(wholeFaceName("box/edge:bottom/piece:1|left"), "box/edge:bottom|left");
    EXPECT_EQ(wholeFaceName("box/edge:front/piece:10|top/piece:0/piece:2"), "box/edge:front|top");
    EXPECT_EQ(wholeFaceName("edge:box/top/piece:0|cut/wall/chord:3"),
              "edge:box/top|cut/wall/chord:3");
}

TEST(FacePlaneTest, ABoxsFacesFaceOutOfIt) {
    const auto box = PrimitiveFactory::makeBox(10, 20, 30);
    const auto top = planeOfFace(*box, "box/top");
    if (!top) FAIL() << "no plane for the top";
    EXPECT_NEAR(top->normal.z, 1.0, 1e-12);
    EXPECT_NEAR(top->origin.x, 5.0, 1e-12);
    EXPECT_NEAR(top->origin.y, 10.0, 1e-12);
    EXPECT_NEAR(top->origin.z, 30.0, 1e-12);
    const auto bottom = planeOfFace(*box, "box/bottom");
    if (!bottom) FAIL() << "no plane for the bottom";
    EXPECT_NEAR(bottom->normal.z, -1.0, 1e-12) << "out of the part, not along the loop";
    EXPECT_NEAR(bottom->origin.z, 0.0, 1e-12);
}

// A part far from the origin for its size faces out as it does at the
// origin. Its winding was measured about the origin, where the rounding of
// each term outweighed the part's own volume and turned the sign.
TEST(FacePlaneTest, APartFarFromTheOriginFacesOut) {
    const auto near = PrimitiveFactory::makeBox(1, 1, 1);
    const Mat4 turn = Mat4::rotationX(0.3) * Mat4::rotationZ(0.7);
    for (const double far : {1e6, 1e7}) {
        const Mat4 place = Mat4::translation(Vec3(0.3, 0.7, 0.1) * far) * turn;
        const auto moved = hz::model::Pattern::transformed(*near, place);
        EXPECT_EQ(hz::model::outwardSign(*moved), hz::model::outwardSign(*near)) << far;
        const auto top = planeOfFace(*moved, "box/top");
        if (!top) FAIL() << "no plane for the top";
        EXPECT_NEAR(top->normal.dot(turn.transformDirection(Vec3::UnitZ)), 1.0, 1e-9) << far;
    }
}

TEST(FacePlaneTest, AFaceThatIsGoneOrCurvedIsSaidSo) {
    const auto box = PrimitiveFactory::makeBox(10, 20, 30);
    std::string why;
    EXPECT_FALSE(planeOfFace(*box, "box/nosuch", &why).has_value());
    EXPECT_EQ(why, "is not there");

    const auto cylinder = PrimitiveFactory::makeCylinder(5.0, 12.0);
    why.clear();
    EXPECT_FALSE(planeOfFace(*cylinder, "cylinder/side0", &why).has_value())
        << "a facet of its side is flat, and a facet of a curved face";
    EXPECT_EQ(why, "is no longer flat");
    EXPECT_TRUE(planeOfFace(*cylinder, "cylinder/top").has_value());
}

// A groove cut across a block's top splits it in two: the face named whole
// is both pieces, in one plane.
TEST(FacePlaneTest, ASplitFaceIsFoundWhole) {
    const auto block = PrimitiveFactory::makeBox(10, 10, 5);
    auto cutter = hz::model::Pattern::transformed(*PrimitiveFactory::makeBox(2, 12, 5),
                                                  Mat4::translation(Vec3(4, -1, 3)));
    int k = 0;
    for (auto& face : cutter->faces()) {
        face.topoId = hz::topo::TopologyID::fromTag("cutter/f" + std::to_string(k++));
    }
    const auto grooved =
        hz::model::BooleanOp::execute(*block, *cutter, hz::model::BooleanType::Subtract, nullptr,
                                      hz::model::NamingScheme::FromGeometry);
    ASSERT_NE(grooved, nullptr);
    int pieces = 0;
    for (const auto& face : grooved->faces()) {
        if (wholeFaceName(face.topoId.tag()) == "box/top") ++pieces;
    }
    ASSERT_EQ(pieces, 2) << "the top in two";
    const auto top = planeOfFace(*grooved, "box/top");
    if (!top) FAIL() << "no plane for the top in two";
    EXPECT_NEAR(top->normal.z, 1.0, 1e-9);
    EXPECT_NEAR(top->origin.z, 5.0, 1e-9);
}

// A part in several exact bodies: the face named whole is the pieces in all of them; one that took
// another in, flush with it, is found by either's name; and a curved one has no plane.
TEST(FacePlaneTest, AFaceOfSeveralBodiesIsFoundWhole) {
    using hz::model::BooleanType;
    namespace exact = hz::model::exact;
    const auto block = [](const Vec3& lo, const Vec3& hi, const std::string& feature) {
        auto solid = exact::makeBlock(lo, hi);
        hz::model::scopeToFeature(*solid, feature);
        hz::model::nameEdgesLogically(*solid);
        return solid;
    };
    const auto bar = block({0, 0, 0}, {10, 4, 5}, "bar");
    const auto cut =
        exact::combine(*bar, *block({4, -1, -1}, {6, 5, 6}, "saw"), BooleanType::Subtract);
    ASSERT_EQ(cut.bodies.size(), 2U) << cut.reason;
    std::string top;
    std::string side;
    for (const auto& face : bar->faces()) {
        const auto plane = planeOfFace(*bar, face.topoId.tag());
        ASSERT_TRUE(plane.has_value());
        if (plane->normal.z > 0.5) top = face.topoId.tag();
        if (plane->normal.x > 0.5) side = face.topoId.tag();
    }
    const std::vector<const hz::topo::Solid*> parts{cut.bodies[0].get(), cut.bodies[1].get()};
    const auto whole = planeOfFace(parts, top);
    if (!whole) FAIL() << "no plane for the top in two bodies";
    EXPECT_NEAR(whole->normal.z, 1.0, 1e-12);
    EXPECT_NEAR(whole->origin.z, 5.0, 1e-12);
    const auto end = planeOfFace(parts, side);
    if (!end) FAIL() << "no plane for a face one body has";
    EXPECT_NEAR(end->origin.x, 10.0, 1e-12);
    std::string why;
    EXPECT_FALSE(planeOfFace(parts, "bar/none", &why).has_value());
    EXPECT_EQ(why, "is not there");

    // Joined to a block as high beside it, the two tops are one, by either's name.
    const auto beside = block({10, 0, 0}, {20, 4, 5}, "beside");
    const auto joined = exact::combine(*bar, *beside, BooleanType::Union);
    ASSERT_EQ(joined.bodies.size(), 1U) << joined.reason;
    EXPECT_EQ(joined.bodies[0]->faceCount(), 6U);
    for (const std::string feature : {"bar", "beside"}) {
        const auto one = planeOfFace({joined.bodies[0].get()}, feature + top.substr(3));
        if (!one) FAIL() << "no plane for the top by its name in " << feature;
        EXPECT_NEAR(one->normal.z, 1.0, 1e-12);
        EXPECT_NEAR(one->origin.z, 5.0, 1e-12);
    }
    auto round = exact::makeCylinder(hz::geo::Frame{}, 3.0, 5.0);
    hz::model::scopeToFeature(*round, "pin");
    for (const auto& face : round->faces()) {
        EXPECT_EQ(planeOfFace({round.get()}, face.topoId.tag()).has_value(),
                  face.topoId.tag().find("side") == std::string::npos)
            << face.topoId.tag();
    }
}

// A mirror image's faces are laid out the other way round: its planes face out of it as well, in
// facets and exact.
TEST(FacePlaneTest, AMirrorImagesFacesFaceOutOfIt) {
    const Mat4 mirror = Mat4::scale(Vec3(-1, 1, 1));
    const auto exact = hz::model::exact::makeBox({}, 10, 20, 30);
    ASSERT_TRUE(exact);
    const auto facets = PrimitiveFactory::makeBox(10, 20, 30);
    const std::vector<std::pair<std::string, Vec3>> faces{
        {"box/top", {0, 0, 1}},  {"box/bottom", {0, 0, -1}}, {"box/right", {-1, 0, 0}},
        {"box/left", {1, 0, 0}}, {"box/front", {0, -1, 0}},  {"box/back", {0, 1, 0}},
    };
    for (const auto* box : {exact.get(), facets.get()}) {
        const auto image = hz::model::Pattern::transformed(*box, mirror);
        ASSERT_TRUE(image);
        for (const auto& [name, out] : faces) {
            const auto plane = planeOfFace(*image, name);
            if (!plane) {
                ADD_FAILURE() << "no plane for " << name;
                continue;
            }
            EXPECT_NEAR(plane->normal.dot(out), 1.0, 1e-12) << name;
        }
    }
}
