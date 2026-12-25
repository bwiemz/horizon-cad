// Fuzz target: Booleans of exact solids, one after another. The bytes decode to two to four solids
// (primitives, prisms and turned profiles), each placed on a grid, on one before it, or anywhere,
// and moved a few tolerances off that or not, and to what each does to what the ones before it
// made. A Boolean may be refused, with its reason; one that is not must be named throughout, hold
// just the points that the solids' closed forms say, and have the volume that its parts add up to.
// (Each body is validated by combine() itself.) A violation aborts.
//
// generate_seeds.cpp writes the seeds in this order of bytes.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <string>

#include "ExactBooleanOracle.h"
#include "ExactShapes.h"
#include "FuzzSolids.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace {

using namespace hz::fuzz;
using hz::boolean_cases::Recipe;
using hz::math::ModelTolerance;
using hz::model::BooleanType;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;

/// One Boolean, looked at from every side. Empty where it was refused.
std::optional<BooleanResult> combined(const hz::topo::Solid& a, const hz::topo::Solid& b,
                                      BooleanType type) {
    BooleanResult result = hz::model::exact::combine(a, b, type);
    switch (result.outcome) {
        case BooleanOutcome::Refused:
            if (result.reason.empty()) fail("refused without a reason");
            return std::nullopt;
        case BooleanOutcome::Cancelled:
            fail("cancelled by nobody");
        case BooleanOutcome::Empty:
            if (!result.bodies.empty()) fail("a body in nothing");
            return result;
        case BooleanOutcome::Made:
            break;
    }
    if (result.bodies.empty()) fail("no body in what was made");
    checkNames(result.bodies);
    return result;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    if (size > 256) return 0;
    Reader in{data, size};
    const int solids = 2 + in.byte() % 3;
    std::mt19937 rng(static_cast<unsigned>(size));

    const std::optional<Shape> first = shape(in, nullptr);
    if (!first) return 0;
    Recipe recipe{*first, {}};
    SolidPtr current = named(*first, 0);
    if (current == nullptr) return 0;
    double coarsest = 0.0;
    for (int k = 1; k < solids; ++k) {
        const std::optional<Shape> next =
            shape(in, recipe.then.empty() ? &recipe.first : &recipe.then.back().shape);
        if (!next) return 0;
        const auto type = static_cast<BooleanType>(in.byte() % 3);
        const SolidPtr tool = named(*next, k);
        if (tool == nullptr) return 0;
        recipe.then.push_back({type, *next});

        coarsest = std::max(
            coarsest,
            ModelTolerance::forExtent(hz::topo::exactExtent({current.get(), tool.get()})).linear);
        const std::optional<BooleanResult> made = combined(*current, *tool, type);
        if (!made) return 0;
        const std::string wrong = hz::boolean_cases::disagreement(
            recipe, made->bodies, ModelTolerance{coarsest}, rng, 64 / (k + 1));
        if (!wrong.empty()) fail(wrong);

        // The other side of it: what they share and what is left of the first add up to that, and
        // what they share and what they come to together, to both.
        const BooleanType other =
            type == BooleanType::Intersect ? BooleanType::Subtract : BooleanType::Intersect;
        if (const std::optional<BooleanResult> rest = combined(*current, *tool, other)) {
            const Size a = measure(*current);
            const Size b = measure(*tool);
            const Size one = measure(made->bodies);
            const Size two = measure(rest->bodies);
            const double whole = type == BooleanType::Union ? a.volume + b.volume : a.volume;
            // What is thinner than the tolerance between two of their faces is in neither.
            const double within = 1e-9 * (a.volume + b.volume) +
                                  4.0 * coarsest * (a.area + b.area) +
                                  4.0 * (a.error + b.error + one.error + two.error);
            if (!(std::abs(one.volume + two.volume - whole) <= within)) {
                fail("the volumes do not add up: " + std::to_string(one.volume) + " and " +
                     std::to_string(two.volume) + " of " + std::to_string(whole));
            }
        }
        current = hz::model::exact::gather(made->bodies);
        if (current == nullptr) return 0;  // nothing is left to go on with
    }
    return 0;
}
