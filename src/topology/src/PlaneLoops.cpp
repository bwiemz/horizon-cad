#include "horizon/topology/PlaneLoops.h"

#include <utility>

#include "ExactLoopGeometry.h"
#include "horizon/math/Vec3.h"

namespace hz::topo {

struct PlaneLoop::Laid {
    explicit Laid(LoopPolygon all) : chords(std::move(all)), index(chords) {}

    const LoopPolygon chords;
    detail::LoopIndex index;
};

PlaneLoop::PlaneLoop(LoopPolygon chords) : laid_(std::make_unique<Laid>(std::move(chords))) {}
PlaneLoop::~PlaneLoop() = default;
PlaneLoop::PlaneLoop(PlaneLoop&&) noexcept = default;
PlaneLoop& PlaneLoop::operator=(PlaneLoop&&) noexcept = default;

math::BoundingBox PlaneLoop::box() const {
    const detail::UvExtent& extent = laid_->index.extent();
    return {math::Vec3(extent.x0, extent.y0, 0.0), math::Vec3(extent.x1, extent.y1, 0.0)};
}

std::optional<math::Vec2> PlaneLoop::meets(PlaneLoop& other, double near) {
    return laid_->index.meets(other.laid_->index, near);
}

std::optional<math::Vec2> PlaneLoop::meetsItself(double near) {
    return laid_->index.meetsItself(near);
}

std::optional<bool> PlaneLoop::goesRound(const math::Vec2& point, double near) {
    const std::optional<int> turns = laid_->index.winding(point, near);
    if (!turns) return std::nullopt;
    return *turns != 0;
}

}  // namespace hz::topo
