#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>

#include "horizon/geometry/Frame.h"
#include "horizon/modeling/ExactBuild.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using namespace hz;
using SolidPtr = std::unique_ptr<topo::Solid>;

namespace {

SolidPtr rod(std::string& /*why*/) {
    return model::exact::makeCylinder(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
}

}  // namespace

// Whatever goes wrong in a feature's construction, said or thrown, is said as the feature's reason,
// by which part of the construction it went wrong in, and neither body is given.
TEST(ExactBuild, WhatGoesWrongIsSaid) {
    const model::FacetPlan plan{model::FacetResolution{}, {}, false};
    const model::ExactBuilder says = [](std::string& why) -> SolidPtr {
        why = "it is Tuesday";
        return nullptr;
    };
    const model::ExactBuilder throws = [](std::string&) -> SolidPtr {
        throw std::runtime_error("out of luck");
    };
    std::string reason;
    EXPECT_EQ(model::buildExactly(says, &reason), nullptr);
    EXPECT_EQ(reason, "could not be built exactly: it is Tuesday");
    EXPECT_EQ(model::buildExactly(throws, &reason), nullptr);
    EXPECT_EQ(reason, "could not be built exactly: out of luck");
    EXPECT_EQ(model::buildExactly(says, nullptr), nullptr);

    const auto expectNeither = [](const model::ExactAndBridge& built) {
        EXPECT_EQ(built.exact, nullptr);
        EXPECT_EQ(built.faceted, nullptr);
    };
    expectNeither(model::buildWithBridge(says, plan, {}, &reason));
    EXPECT_EQ(reason, "could not be built exactly: it is Tuesday");

    // Master's own faceted construction, where a feature gives one.
    expectNeither(model::buildWithBridge(rod, plan, {}, &reason, says));
    EXPECT_EQ(reason, "its faceted copy could not be built as master built it: it is Tuesday");
    expectNeither(model::buildWithBridge(rod, plan, {}, &reason, throws));
    EXPECT_EQ(reason, "its faceted copy could not be built as master built it: out of luck");

    // The exact form cut into facets, where it gives none: a half-edge without its course.
    const model::ExactBuilder bare = [](std::string& why) {
        SolidPtr made = rod(why);
        for (auto& face : made->faces()) face.outerLoop->halfEdge->pcurve = nullptr;
        return made;
    };
    expectNeither(model::buildWithBridge(bare, plan, {}, &reason));
    EXPECT_EQ(reason.rfind("its exact form could not be cut into facets: ", 0), 0u) << reason;

    const auto built = model::buildWithBridge(rod, plan, {}, &reason);
    ASSERT_NE(built.exact, nullptr) << reason;
    ASSERT_NE(built.faceted, nullptr) << reason;
}
