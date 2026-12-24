#pragma once

// What the tests of exact fillets and chamfers ask for and look at.

#include <gtest/gtest.h>

#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBooleanResults.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::blend_cases {

using model::exact::BlendResult;
using model::exact::BooleanOutcome;

/// An edge to round, by a point of it.
struct Rounded {
    Vec3 on;
    double radius;
};

inline BlendResult rounded(const topo::Solid& part, std::initializer_list<Rounded> edges) {
    std::vector<model::exact::BlendEdge> chosen;
    for (const Rounded& each : edges) {
        chosen.push_back({edgeAt(part, each.on).topoId, each.radius});
    }
    return model::exact::fillet(part, chosen, "round");
}

/// @p part with the edges through @p on bevelled, @p left from each on its own left face and
/// @p right on its right one.
inline BlendResult bevelled(const topo::Solid& part, std::initializer_list<Vec3> on, double left,
                            double right) {
    std::vector<topo::TopologyID> chosen;
    for (const Vec3& at : on) chosen.push_back(edgeAt(part, at).topoId);
    return model::exact::chamfer(part, chosen, left, right, "bevel");
}

/// Expects @p result to be one sound body, and gives it.
inline SolidPtr expectOne(BlendResult result) {
    model::exact::BooleanResult as;
    as.outcome = result.outcome;
    as.reason = result.reason;
    as.bodies = std::move(result.bodies);
    boolean_cases::expectSound(as, 1);
    return as.bodies.empty() ? nullptr : SolidPtr(std::move(as.bodies[0]));
}

/// Expects @p result to be refused, with nothing made, and gives why.
inline std::string expectRefused(const BlendResult& result) {
    EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
    EXPECT_TRUE(result.bodies.empty());
    EXPECT_NE(result.reason, "");
    return result.reason;
}

/// What a refusal says the size can be at most, the first where it says two; 0 where it says none.
inline double mostOf(const std::string& reason) {
    const std::string says = "it can be at most ";
    const std::size_t at = reason.find(says);
    return at == std::string::npos ? 0.0 : std::stod(reason.substr(at + says.size()));
}

}  // namespace hz::blend_cases
