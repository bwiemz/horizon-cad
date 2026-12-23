#include "horizon/modeling/ExactBoolean.h"

#include <array>
#include <exception>
#include <optional>
#include <utility>

#include "exactboolean/Assemble.h"
#include "exactboolean/Classify.h"
#include "exactboolean/Imprint.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Poles.h"
#include "exactboolean/Section.h"
#include "exactboolean/Split.h"
#include "exactboolean/Work.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model::exact {

namespace {

BooleanResult refused(std::string why) {
    BooleanResult result;
    result.reason = std::move(why);
    return result;
}

/// What the operation leaves of two solids laid out. With @p touches, the faces are divided where
/// they touch too, if they face as it says. @p touched, by Facing, tells whether any do.
BooleanResult once(const Operand& first, const Operand& second, BooleanType type,
                   const math::ModelTolerance& tolerance, std::optional<Facing> touches,
                   std::array<bool, 2>& touched) {
    Imprint imprinted = imprint(first, second, tolerance);
    if (!imprinted.problem.empty()) return refused(imprinted.problem);
    const Sections crossed = sections(first, second, imprinted, tolerance, touches);
    touched = crossed.touch;
    if (!crossed.problem.empty()) return refused(crossed.problem);
    const Split one = split(first, kFirst, imprinted, crossed, tolerance);
    if (!one.problem.empty()) return refused(one.problem);
    const Split two = split(second, kSecond, imprinted, crossed, tolerance);
    if (!two.problem.empty()) return refused(two.problem);
    const Classified classified = classify(first, second, imprinted, crossed, one, two, tolerance);
    if (!classified.problem.empty()) return refused(classified.problem);
    Assembled made =
        assemble(first, second, imprinted, crossed, one, two, classified, type, tolerance);
    if (!made.problem.empty()) return refused(made.problem);
    BooleanResult result;
    result.bodies = std::move(made.bodies);
    result.outcome = result.bodies.empty() ? BooleanOutcome::Empty : BooleanOutcome::Made;
    if (result.bodies.empty()) {
        result.reason = type == BooleanType::Subtract ? "the cut removes the whole body"
                                                      : "the bodies do not overlap";
    }
    return result;
}

/// The same, with what only touches itself along a curve parted there where that makes it more
/// bodies than one: a channel as deep as its plate leaves two.
BooleanResult attempt(const Operand& first, const Operand& second, BooleanType type,
                      const math::ModelTolerance& tolerance) {
    std::array<bool, 2> touched{};
    BooleanResult made = once(first, second, type, tolerance, std::nullopt, touched);
    // Nothing is left between two faces that touch where the cut comes to the body's skin from
    // within, or where a hollow of one body comes to the other's skin. Joining thins nothing.
    if (made.outcome != BooleanOutcome::Made || type == BooleanType::Union) return made;
    const Facing facing = type == BooleanType::Subtract ? Facing::SameWay : Facing::OppositeWays;
    if (!touched[static_cast<std::size_t>(facing)]) return made;
    BooleanResult parted = once(first, second, type, tolerance, facing, touched);
    const bool more =
        parted.outcome == BooleanOutcome::Made && parted.bodies.size() > made.bodies.size();
    return more ? std::move(parted) : std::move(made);
}

BooleanResult combineOrThrow(const topo::Solid& a, const topo::Solid& b, BooleanType type) {
    const math::ModelTolerance tolerance =
        math::ModelTolerance::forExtent(topo::exactExtent({&a, &b}));
    const Operand first = prepare(a, tolerance);
    if (!first.problem.empty()) return refused(first.problem);
    const Operand second = prepare(b, tolerance);
    if (!second.problem.empty()) return refused(second.problem);
    const WorkScope work(first.faces.size() + second.faces.size());
    BooleanResult made = attempt(first, second, type, tolerance);
    if (made.outcome != BooleanOutcome::Refused || BooleanCancellation::requested()) return made;
    // It may be only for where a ball's poles are, which is nobody's choice: an edge that passes
    // within a tolerance or two of one goes half round it in no length. With them elsewhere there
    // is none.
    const auto otherFirst = withPolesClear(first, second, tolerance);
    const auto otherSecond = withPolesClear(second, first, tolerance);
    if (otherFirst == nullptr && otherSecond == nullptr) return made;
    const Operand one = prepare(otherFirst != nullptr ? *otherFirst : a, tolerance);
    const Operand two = prepare(otherSecond != nullptr ? *otherSecond : b, tolerance);
    if (!one.problem.empty() || !two.problem.empty()) return made;
    BooleanResult again = attempt(one, two, type, tolerance);
    return again.outcome == BooleanOutcome::Refused ? std::move(made) : std::move(again);
}

}  // namespace

BooleanResult combine(const topo::Solid& a, const topo::Solid& b, BooleanType type) {
    BooleanResult result;
    try {
        result = combineOrThrow(a, b, type);
    } catch (const std::exception& e) {
        result = refused(std::string("the bodies could not be combined: ") + e.what());
    }
    if (!BooleanCancellation::requested()) return result;
    BooleanResult cancelled;
    cancelled.outcome = BooleanOutcome::Cancelled;
    cancelled.reason = "cancelled";
    return cancelled;
}

std::unique_ptr<topo::Solid> gather(const std::vector<std::unique_ptr<topo::Solid>>& solids) {
    std::unique_ptr<topo::Solid> all;
    for (const auto& solid : solids) {
        if (solid == nullptr) continue;
        if (all == nullptr) all = std::make_unique<topo::Solid>();
        append(*all, *solid);
    }
    return all;
}

}  // namespace hz::model::exact
