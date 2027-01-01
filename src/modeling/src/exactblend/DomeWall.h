#pragma once

// A dome told by the wall that stands under it, which nothing of comes together to a point.

#include <memory>
#include <optional>
#include <vector>

#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// The wall under a B-spline that comes round to a tip from a flat curve, by one and the same conic
/// from each place of it, whose shoulders are in the plane through the tip that is parallel to the
/// curve's: straight from the curve to them.
///
/// The dome is as high at each parameter that goes up it all round, and what it is there is what
/// the wall is at some height of its own, drawn towards the tip's place. So two places of such
/// domes over one plane and with one tip are one only where the two of their walls are, and the
/// walls are as far from one another next to the tip as anywhere.
class DomeWall {
public:
    /// The wall under @p surface; none where that is no such dome, by its weights and its tip.
    static std::optional<DomeWall> under(const geo::NurbsSurface& surface);

    /// It, which goes round along u, by the dome's own parameter for that, and up along v.
    const geo::NurbsSurface& wall() const { return *m_wall; }
    /// Whether that is u of the dome too, or v.
    bool isRoundU() const { return m_isRoundU; }

    /// Whether @p domes are over one plane, with one tip, and go up alike, all to within @p near.
    static bool areLevel(const std::vector<const DomeWall*>& domes, double near);

private:
    DomeWall() = default;

    std::shared_ptr<const geo::NurbsSurface> m_wall;
    math::Vec3 m_tip;
    /// The weight of the shoulders against those of the ends: which conic it is.
    double m_fullness = 0.0;
    bool m_isRoundU = true;
};

}  // namespace hz::model::exact
