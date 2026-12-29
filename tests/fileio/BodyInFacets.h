#pragma once

// A body no exact form holds, which leaves a part it is imported into in facets: of a file of
// before the exact kernel, whose faces are not quite where its corners are.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <utility>

#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"

namespace hz::in_facets {

/// A box 7 by 11 by 13 whose far corner is 0.2 above its top, as a part file keeps it as it was
/// read; null, with a failed test, where that could not be made.
inline std::unique_ptr<topo::Solid> body() {
    const auto box = model::PrimitiveFactory::makeBox(7.0, 11.0, 13.0);
    std::string text = io::StepFormat::toString({box.get()});
    const std::string corner = "(7.,11.,13.)";
    const std::size_t at = text.find(corner);
    EXPECT_NE(at, std::string::npos);
    if (at == std::string::npos) return nullptr;
    text.replace(at, corner.size(), "(7.,11.,13.2)");
    io::StepReadOptions keep;
    keep.keepWhenNotExact = true;
    auto solids = io::StepFormat::fromString(text, nullptr, nullptr, keep);
    EXPECT_EQ(solids.size(), 1u) << io::StepFormat::lastError();
    return solids.size() == 1 ? std::move(solids.front()) : nullptr;
}

/// That box imported, its first corner at @p at.
inline std::unique_ptr<doc::ImportedBodyFeature> imported(const math::Vec3& at = {}) {
    const auto box = body();
    if (!box) return nullptr;
    return std::make_unique<doc::ImportedBodyFeature>(
        std::shared_ptr<const topo::Solid>(
            model::Pattern::transformed(*box, math::Mat4::translation(at))),
        "old.step");
}

}  // namespace hz::in_facets
