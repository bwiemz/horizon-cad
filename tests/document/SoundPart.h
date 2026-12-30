#pragma once

// What every part built is held to in the tests.

#include <gtest/gtest.h>

#include <string>

#include "../DrawnMesh.h"
#include "horizon/document/Document.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace hz::sound {

/// @p solid is a sound solid, by its counts and by its geometry.
inline void expectSound(const topo::Solid& solid) {
    EXPECT_TRUE(solid.isValid()) << solid.validationReport();
    const auto issues = topo::validateExact(solid, topo::exactTolerance(solid));
    EXPECT_TRUE(issues.empty()) << issues.size() << " issues, the first: "
                                << (issues.empty() ? "" : issues.front().detail);
}

/// @p part, as it was last built, is a sound solid, and is drawn whole: its mesh is closed, and
/// what that encloses is the part's volume within @p share of it.
inline void expectSound(const doc::Document& part, double share = 0.05) {
    ASSERT_NE(part.solid(), nullptr) << part.lastBuildMessage();
    expectSound(*part.solid());
    EXPECT_EQ(part.partNoteKind(), doc::PartNoteKind::None) << part.partNote();
    ASSERT_NE(part.mesh(), nullptr);
    EXPECT_TRUE(drawn::isClosed(*part.mesh()));
    const auto measured = model::MassPropertiesCalculator::compute(*part.solid());
    ASSERT_TRUE(measured.valid) << measured.problem;
    EXPECT_NEAR(drawn::volume(*part.mesh()), measured.volume, share * measured.volume);
}

}  // namespace hz::sound
