#pragma once

// How a loft comes round to a point past its first or its last section.

#include <optional>
#include <vector>

#include "../exactblend/Body.h"
#include "Rows.h"
#include "Sides.h"
#include "Through.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// Something of the section that a dome stands on, as control points, and by each of them another
/// that the loft comes to it from: it goes on that way from there.
struct Foot {
    std::vector<Weighted> at, from;
};

/// A dome from a section to its top. From each place of the section it sets out the way that the
/// loft comes there, and turns to the top, where it goes along the plane that is parallel to the
/// section: by a quarter of an ellipse where that is within the plane of the two.
///
/// Over a circle that is half a sphere, or half an ellipsoid; and over any outline that the loft
/// comes to at right angles, at each height that outline, as much smaller as a quarter of an
/// ellipse is nearer to its axis there.
class Dome {
public:
    /// One over a section with the normal @p normal, whose top is @p top and goes on from there by
    /// @p far times what the loft comes from and is there. @p isUp where the loft ends at it, and
    /// not where it starts at it. A dome that is nearer than @p near to a sphere is that.
    Dome(const math::Vec3& top, const math::Vec3& normal, double far, bool isUp, double near)
        : m_top(top), m_normal(normal), m_far(far), m_isUp(isUp), m_near(near) {}

    /// The side of it over @p part, which is @p foot along @p round. Null where a weight of it
    /// would be none.
    std::optional<SweptSide> sideOver(const Reach& part, const Foot& foot,
                                      const Along& round) const;

    /// The edge of it that goes up from @p foot, a corner; without a curve where a weight of it
    /// would be none.
    Stretch edgeOver(const Foot& foot, double tolerance) const;

private:
    math::Vec3 m_top, m_normal;
    double m_far;
    bool m_isUp;
    double m_near;

    /// Where it turns to the top over the @p i th of @p foot.
    Weighted shoulder(const Foot& foot, std::size_t i) const;
    /// The control points over each of @p foot, in the order that the loft goes; none where a
    /// weight would be none.
    std::vector<std::vector<Weighted>> over(const Foot& foot) const;
    /// The sphere that it is over @p part.
    std::shared_ptr<const geo::Surface> ballOver(const Reach& part, const Foot& foot) const;
};

}  // namespace hz::model::exact
