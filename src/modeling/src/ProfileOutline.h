#pragma once

// Where the loops of a profile lie in its plane: whether one crosses itself or meets another, and
// which is inside which. Private to the modeling library.

#include <memory>
#include <optional>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/PlaneLoops.h"

namespace hz::model {

/// A closed loop of a profile's curves. What it says is told by the curves themselves: a hole that
/// comes over the edge of a plate by less than a drawing of either would show is over it.
class ProfileOutline {
public:
    /// Of the curves @p edges, a profile's (ProfileCurves.h), in their order: each goes on, one way
    /// round or the other, where the one before it ends, to within @p tolerance.
    ProfileOutline(std::vector<std::shared_ptr<draft::DraftEntity>> edges, double tolerance);

    /// Where it starts.
    const math::Vec2& start() const { return m_corners.front(); }
    /// A box round it.
    const math::BoundingBox& box() const { return m_box; }

    /// A place where it crosses or touches itself, if it does.
    std::optional<math::Vec2> meetsItself();
    /// A place where it and @p other, of the same tolerance, meet, if they do.
    std::optional<math::Vec2> meets(ProfileOutline& other);
    /// Whether it goes round @p point, which is not on it.
    bool holds(const math::Vec2& point);

private:
    void layOut();
    /// Its curves laid out, which one of lines alone has where another asks for them.
    topo::PlaneLoop& loop();

    std::vector<std::shared_ptr<draft::DraftEntity>> m_edges;
    double m_tolerance;
    bool m_isStraight = true;           ///< of lines alone
    std::vector<math::Vec2> m_corners;  ///< where each of its curves starts
    math::BoundingBox m_box;
    std::vector<std::shared_ptr<const geo::Curve2D>> m_curves;  ///< those of m_loop
    std::unique_ptr<topo::PlaneLoop> m_loop;
};

}  // namespace hz::model
