#pragma once

// The plate of the budgets (docs/superpowers/plans), 200 by 100, with 40 holes of radius 4.

#include <array>
#include <cstddef>
#include <memory>
#include <vector>

#include "ExactShapes.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactExtrude.h"

namespace hz::view_cases {

inline boolean_cases::SolidPtr plate(double thick) {
    using math::Vec2;
    std::vector<std::shared_ptr<draft::DraftEntity>> profile;
    const std::array<Vec2, 4> corners = {Vec2(0, 0), Vec2(200, 0), Vec2(200, 100), Vec2(0, 100)};
    for (std::size_t i = 0; i < 4; ++i) {
        profile.push_back(std::make_shared<draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
    }
    for (int i = 0; i < 40; ++i) {
        const Vec2 centre(15.0 + 20.0 * (i % 8) + 3.0 * (i / 8), 12.0 + 19.0 * (i / 8));
        profile.push_back(std::make_shared<draft::DraftCircle>(centre, 4.0));
    }
    return boolean_cases::named(
        model::exact::extrude(profile, draft::SketchPlane(), math::Vec3(0, 0, 1), thick, "plate"));
}

}  // namespace hz::view_cases
