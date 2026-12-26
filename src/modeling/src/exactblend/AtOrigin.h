#pragma once

// Work on a part that is far from the origin for its size, done at the origin.

#include <memory>
#include <optional>

#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// @p part moved to the origin where it is far from it for its size: a place there has fewer digits
/// than what is fitted and followed needs. @p back is then the way back. Null where it is not far,
/// or cannot be moved.
std::unique_ptr<topo::Solid> atOrigin(const topo::Solid& part, math::Vec3& back);

/// @p solid moved by @p by; null where it cannot be with its exact geometry.
std::unique_ptr<topo::Solid> moved(const topo::Solid& solid, const math::Vec3& by);

/// What @p run gives of @p part, where that is far from the origin: from there, and moved back. It
/// is given the part there and the way back. Nothing where it is not far.
template <class Result, class Run>
std::optional<Result> runAtOrigin(const topo::Solid& part, const Run& run) {
    math::Vec3 back;
    const std::unique_ptr<topo::Solid> near = atOrigin(part, back);
    if (!near) return std::nullopt;
    Result result = run(*near, back);
    for (auto& body : result.bodies) {
        body = moved(*body, back);
        if (!body) return std::nullopt;
        const auto issues = topo::validateExact(*body, topo::exactTolerance(*body));
        if (issues.empty()) continue;
        Result refused;
        refused.outcome = BooleanOutcome::Refused;
        refused.reason =
            "the part is too far from the origin for its size: " + issues.front().detail;
        return refused;
    }
    return result;
}

}  // namespace hz::model::exact
