#pragma once

// The sections of a loft as closed outlines, and which places of one go with which of the next.

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "../ExactProfile.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A place on a closed outline is how much of its length lies before it: from 0, where its first
/// curve starts, to 1. It may go on past 1, round once more. Along an ellipse or a B-spline it goes
/// as that one's own parameter does.
double wrapped(double place);

/// How far a curve may turn, in radians, where another goes on from it as it came.
inline constexpr double kSmoothTurn = 1e-3;

/// A closed outline on a plane, which it goes round counter-clockwise as seen from the side its
/// @c way points to.
class LoftOutline {
public:
    /// @p loop goes round @p plane counter-clockwise as seen from its normal's side, and here the
    /// other way where @p isTurned.
    /// @p name is what it is called where something is said of it: "section 1".
    LoftOutline(const draft::SketchPlane& plane, Loop loop, bool isTurned, std::string name);

    /// The point @p at that a loft comes to from @p next, the section next to it. It is that
    /// outline once more, moved so that its middle is there: what goes with what round it is as it
    /// is round that, and all of it is at the point (placeAt()).
    static LoftOutline pointFrom(const LoftOutline& next, const math::Vec3& at, bool isRounded,
                                 std::string name);

    const std::string& name() const { return m_name; }
    bool isPoint() const { return m_point.has_value(); }
    /// Whether the loft comes round to the point that it is, and not straight.
    bool isRounded() const { return m_isRounded; }

    const draft::SketchPlane& plane() const { return m_plane; }
    const Loop& loop() const { return m_loop; }
    const math::Vec3& way() const { return m_way; }
    /// Where each of the loop's curves starts, and last a 1.
    const std::vector<double>& starts() const { return m_starts; }
    double length() const { return m_length; }
    /// The middle of the outline, each part of it counting for its length.
    const math::Vec2& centre() const { return m_centre; }
    /// What it encloses, along its way; of a point, what the outline that it is does.
    math::Vec3 area() const;

    /// Whether it is one curve with no corner.
    bool isWhole() const { return m_loop.curves.front().isWhole; }
    /// The places of its corners; none of a whole one.
    std::vector<double> corners() const;

    /// The curve that @p place, up to 2, is on: the one that starts there, at a corner.
    std::size_t curveAt(double place) const;
    /// How far along that curve @p place is, from 0 to 1 as its own parameter goes; past 1 where it
    /// is on a whole one's second time round.
    double along(std::size_t curve, double place) const;
    /// Where @p place is, in the sketch's (x, y), and which way the outline runs there, as fast as
    /// its place goes: as long as the whole of it is, along lines and arcs.
    math::Vec2 at(double place) const;
    math::Vec2 runs(double place) const;
    /// Where @p place is in space: at the point, of one that is that.
    math::Vec3 placeAt(double place) const;
    /// The place of it that is nearest to @p point.
    double nearestTo(const math::Vec2& point) const;
    /// Whether it turns at @p place by more than kSmoothTurn: at a corner of it, and there only.
    bool isSharpAt(double place) const;

private:
    draft::SketchPlane m_plane;
    Loop m_loop;
    math::Vec3 m_way;
    std::vector<double> m_starts;
    double m_length = 0.0;
    math::Vec2 m_centre;
    std::string m_name;
    std::optional<math::Vec3> m_point;
    bool m_isRounded = false;
};

/// Places of one section and the places of the next that they go with, in order round them. The
/// next one's go up from the first's, past 1 where they come round. Between two of them a place
/// goes with the one that is as far along.
using Pairs = std::vector<std::array<double, 2>>;

/// What @p place of the section @p from (0 or 1, the next) goes with on the other one.
double across(const Pairs& pairs, double place, std::size_t from);

/// Which places of @p a go with which of @p b, which follows it: at least one pair. @p marks are
/// places of @p a, in order: its corners, and where it is divided for the section before it.
///
/// Where both have as many corners, those go together, all of them; of two ways that bring them as
/// near to one another, the one that turns counter-clockwise as seen from its far end. Else a mark
/// and a corner do that are each other's nearest, and at least twice as near as any other; and one
/// that lies between some of the other section's which are all nearest to it goes with the middle
/// of these.
Pairs matched(const LoftOutline& a, const std::vector<double>& marks, const LoftOutline& b);

/// The same where @p held go together, one pair or more, no two of them at one place of either and
/// each in the same order round both. Between two of those the marks go with the corners one by one
/// where there are as many of either, and else as they do above, as if the two sections went on as
/// evenly from the one to the other.
Pairs matchedThrough(Pairs held, const std::vector<double>& marks, const LoftOutline& b);

}  // namespace hz::model::exact
