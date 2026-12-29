#pragma once

#include <memory>
#include <optional>

#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::topo {

/// A closed loop of curves in a plane, as the outline of a sketch: where it meets another, or
/// itself, and what it goes round. What it says is told by the curves themselves, however coarse
/// their chords are.
class PlaneLoop {
public:
    /// The loop of @p chords, each of a curve that the caller keeps and going on where the one
    /// before it ends, or, after the last chord of a curve, no farther from there than its @c join.
    explicit PlaneLoop(LoopPolygon chords);
    ~PlaneLoop();
    PlaneLoop(PlaneLoop&&) noexcept;
    PlaneLoop& operator=(PlaneLoop&&) noexcept;
    PlaneLoop(const PlaneLoop&) = delete;
    PlaneLoop& operator=(const PlaneLoop&) = delete;

    /// A box round its curves, in the plane z = 0.
    math::BoundingBox box() const;

    /// A place where this and @p other come within @p near of one another; nothing where they are
    /// apart.
    std::optional<math::Vec2> meets(PlaneLoop& other, double near);

    /// A place where a chord's curve comes within @p near of one that neither goes on from it nor
    /// leads up to it, or where two that do cross somewhere else than at the corner between them;
    /// nothing where the loop is apart from itself.
    std::optional<math::Vec2> meetsItself(double near);

    /// Whether it goes round @p point; nothing where it passes within @p near of that.
    std::optional<bool> goesRound(const math::Vec2& point, double near);

private:
    struct Laid;
    std::unique_ptr<Laid> laid_;
};

}  // namespace hz::topo
