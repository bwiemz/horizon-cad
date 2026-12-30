#pragma once

// Shafts with holes drilled across them: in a view along one its own rims, and those of all the
// holes, lie on one circle, and a hole's rounded rim turns from the viewer in many ways.

#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <vector>

#include "ExactBooleanCases.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"

namespace hz::view_cases {

/// A shaft of @p radius along x from 0 to @p length, with a hole of radius @p bore along z through
/// it at each of @p places, whose rims are rounded by @p round where that is above 0.
inline boolean_cases::SolidPtr drilledShaft(double length, double radius, double bore,
                                            const std::vector<double>& places, double round = 0.0) {
    using math::Vec3;
    using namespace model::exact;
    auto part = boolean_cases::renamed(
        boolean_cases::rod({0, 0, 0}, {length, 0, 0}, radius, {0, 1, 0}), "shaft");
    for (std::size_t i = 0; i < places.size(); ++i) {
        const double far = 2.0 * radius;
        const auto drill = boolean_cases::renamed(
            boolean_cases::rod({places[i], 0, -far}, {places[i], 0, far}, bore, {1, 0, 0}),
            "hole" + std::to_string(i));
        BooleanResult made = combine(*part, *drill, model::BooleanType::Subtract);
        EXPECT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
        part = gather(made.bodies);
    }
    if (!(round > 0.0)) return part;
    std::vector<BlendEdge> rims;
    for (const topo::Edge& edge : part->edges()) {
        const std::string name = edge.topoId.tag();
        if (name.find("/side|") != std::string::npos && name.find("hole") != std::string::npos &&
            name.find("shaft/side") != std::string::npos) {
            rims.push_back({edge.topoId, round, {}});
        }
    }
    BlendResult made = fillet(*part, rims, "round");
    EXPECT_FALSE(made.bodies.empty()) << made.reason;
    return made.bodies.empty() ? nullptr : gather(made.bodies);
}

}  // namespace hz::view_cases
