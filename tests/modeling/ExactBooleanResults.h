#pragma once

// What the exact Boolean's tests ask of its results.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace hz::boolean_cases {

using model::exact::BooleanOutcome;
using model::exact::BooleanResult;

/// Volume and area, and the relative error the integration estimates of itself.
struct Measure {
    double volume = 0.0;
    double area = 0.0;
    double error = 0.0;
};

inline Measure measure(const topo::Solid& solid) {
    const auto found = model::MassPropertiesCalculator::computeIdeal(solid);
    EXPECT_TRUE(found.properties.valid) << found.properties.problem;
    return {found.properties.volume, found.properties.surfaceArea, found.estimatedError};
}

inline Measure measure(const BooleanResult& result) {
    Measure sum;
    for (const auto& body : result.bodies) {
        const Measure one = measure(*body);
        sum.volume += one.volume;
        sum.area += one.area;
        sum.error = std::max(sum.error, one.error);
    }
    return sum;
}

/// The names of a result's faces, and of its edges.
struct Names {
    std::multiset<std::string> faces, edges;
};

inline void addNames(const topo::Solid& solid, Names& names) {
    for (const auto& face : solid.faces()) names.faces.insert(face.topoId.tag());
    for (const auto& edge : solid.edges()) names.edges.insert(edge.topoId.tag());
}

inline Names namesOf(const topo::Solid& solid) {
    Names names;
    addNames(solid, names);
    return names;
}

inline Names namesOf(const BooleanResult& result) {
    Names names;
    for (const auto& body : result.bodies) addNames(*body, names);
    return names;
}

/// Expects each to have a name, its own; and one that is in pieces to be called so in each: what
/// has the bare name would be taken for all of it.
inline void expectNamesApart(const Names& names) {
    for (const auto* all : {&names.faces, &names.edges}) {
        EXPECT_EQ(all->count(""), 0U);
        for (const std::string& name : *all) {
            EXPECT_EQ(all->count(name), 1U) << name;
            const std::size_t piece = name.rfind("/piece:");
            if (piece == std::string::npos || name.find_first_of("/|", piece + 1) != name.npos) {
                continue;
            }
            EXPECT_EQ(all->count(name.substr(0, piece)), 0U) << name;
        }
    }
}

/// Expects @p result to be @p count sound bodies: exact all over, nothing dead in them, each name
/// once.
inline void expectSound(const BooleanResult& result, std::size_t count) {
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    EXPECT_EQ(result.reason, "");
    EXPECT_EQ(result.bodies.size(), count);
    for (const auto& body : result.bodies) {
        EXPECT_TRUE(body->isValid()) << body->validationReport();
        EXPECT_TRUE(body->checkEulerFormula());
        for (const auto& issue : model::checkExact(*body, topo::exactTolerance(*body))) {
            ADD_FAILURE() << issue.detail;
        }
        for (const auto& face : body->faces()) EXPECT_TRUE(face.alive);
        const double linear = topo::exactTolerance(*body).linear;
        for (const auto& edge : body->edges()) {
            EXPECT_TRUE(edge.alive);
            // One within the resolution has none of its own.
            EXPECT_TRUE(edge.tolerance == 0.0 || edge.tolerance > linear) << edge.tolerance;
        }
        for (const auto& vertex : body->vertices()) {
            EXPECT_TRUE(vertex.alive);
            EXPECT_TRUE(vertex.tolerance == 0.0 || vertex.tolerance > linear) << vertex.tolerance;
        }
    }
    expectNamesApart(namesOf(result));
}

/// Expects @p result to be @p count sound bodies of @p volume and @p area in all.
inline void expectBodies(const BooleanResult& result, std::size_t count, double volume, double area,
                         double within = 1e-9) {
    expectSound(result, count);
    if (result.outcome != BooleanOutcome::Made) return;
    const Measure found = measure(result);
    EXPECT_NEAR(found.volume, volume, within * volume);
    EXPECT_NEAR(found.area, area, within * area);
}

/// The part of a volume or an area that a solid with fitted edges may measure off by: the edges
/// stand off by a ten-millionth of the solid's size, what is integrated between does not.
inline constexpr double kFitted = 1e-9;

inline std::vector<std::string> sorted(const std::multiset<std::string>& names) {
    return {names.begin(), names.end()};
}

/// @p across by as many pins, 4 apart, as one tool: each from @p foot, @p high.
inline SolidPtr pinsAcross(int across, double radius, double foot, double high) {
    std::vector<SolidPtr> pins;
    for (int i = 0; i < across; ++i) {
        for (int j = 0; j < across; ++j) {
            pins.push_back(renamed(pin(math::Vec3(4 * i + 2, 4 * j + 2, foot), radius, high),
                                   "p" + std::to_string(i * across + j)));
        }
    }
    return model::exact::gather(pins);
}

/// The three Booleans of @p a and @p b, expected sound, and to add up: V(A) + V(B) = V(A or B) +
/// V(A and B), and V(A) = V(A less B) + V(A and B); their areas like their volumes, less twice what
/// faces of the two that lie against one another cancel, where they may be @p flush. How many
/// bodies were made; why any was refused is counted in @p refused.
inline int expectAddsUp(const topo::Solid& a, const topo::Solid& b,
                        std::map<std::string, int>& refused, bool flush = false) {
    using model::BooleanType;
    const Measure one = measure(a);
    const Measure two = measure(b);
    std::map<BooleanType, Measure> of;
    int made = 0;
    double error = 0.0;
    for (const BooleanType type :
         {BooleanType::Union, BooleanType::Subtract, BooleanType::Intersect}) {
        const BooleanResult result = model::exact::combine(a, b, type);
        if (result.outcome == BooleanOutcome::Refused) {
            ++refused[result.reason];
            continue;
        }
        if (result.outcome == BooleanOutcome::Made) {
            expectSound(result, result.bodies.size());
            of[type] = measure(result);
            error = std::max(error, of[type].error);
            ++made;
        } else {
            EXPECT_EQ(result.outcome, BooleanOutcome::Empty);
            of[type] = {};
        }
    }
    if (of.size() < 3) return made;
    const Measure& joined = of[BooleanType::Union];
    const Measure& less = of[BooleanType::Subtract];
    const Measure& common = of[BooleanType::Intersect];
    error = kFitted + 4 * error;
    const double size = one.volume + two.volume;
    EXPECT_NEAR(joined.volume + common.volume, size, error * size);
    EXPECT_NEAR(less.volume + common.volume, one.volume, error * size);
    const double skin = one.area + two.area;
    const double cancelled = skin - joined.area - common.area;
    EXPECT_GE(cancelled, -error * skin);
    if (!flush) {
        EXPECT_LE(cancelled, error * skin);
    }
    return made;
}

inline int genusOf(const BooleanResult& result) {
    int genus = 0;
    for (const auto& body : result.bodies) genus += body->genus();
    return genus;
}

}  // namespace hz::boolean_cases
