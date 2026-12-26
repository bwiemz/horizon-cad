#include "AtOrigin.h"

#include <string>

#include "../exactboolean/Operand.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/Pattern.h"

namespace hz::model::exact {

namespace {

/// A part farther from the origin than so many times its size is worked on there.
constexpr double kFar = 10.0;

}  // namespace

std::unique_ptr<topo::Solid> moved(const topo::Solid& solid, const math::Vec3& by) {
    std::string problem;
    auto copy = Pattern::transformed(solid, math::Mat4::translation(by), &problem);
    return problem.empty() ? std::move(copy) : nullptr;
}

std::unique_ptr<topo::Solid> atOrigin(const topo::Solid& part, math::Vec3& back) {
    const math::BoundingBox bounds = boundsOf(part);
    back = bounds.center();
    if (!(back.length() > kFar * bounds.diagonal())) return nullptr;
    return moved(part, back * -1.0);
}

}  // namespace hz::model::exact
