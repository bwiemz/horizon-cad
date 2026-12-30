#pragma once

// Internal to the exact validator: the 2D geometry of a face's loops in (u, v), once they are
// unwrapped (horizon/topology/LoopUnwrap.h).

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/RobustPredicates.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::topo::detail {

/// How far apart two (u, v) points may be and still be the same point of the surface, at a
/// given point.
using UvTolerance = std::function<double(const math::Vec2&)>;

/// The loops of a face laid out in lengths: u and v each multiplied by the most a point of the
/// surface goes for it, anywhere along them. Raw, a radian of a wide cylinder's u is as much as a
/// millimetre of its v, and no one distance is the tolerance both ways.
class LoopChart {
public:
    /// The chart for @p loops, unwrapped on @p surface, which must outlive it and what it gives.
    LoopChart(const geo::Surface& surface, const std::vector<const LoopPolygon*>& loops);

    /// @p loop in the chart. a and b are the curves' own points there, to rounding.
    LoopPolygon inLengths(const LoopPolygon& loop) const;

    /// The model tolerance @p linear at a point of the chart: over how far the surface goes there
    /// for either coordinate, the more, so that it is a distance on the surface whichever way a
    /// point is displaced.
    UvTolerance tolerance(double linear) const;

private:
    const geo::Surface& surface_;
    math::Vec2 scale_{1.0, 1.0};
};

/// A chord of a loop with the curve it stands for; or, with no curve, the straight way from one
/// chord's end to the next one's start (a rounding, or a run along a pole or an apex).
struct Stretch {
    LoopSegment chord;
    std::array<math::Vec2, 3> at;  ///< the curve a quarter, half and three quarters along
    double band = 0.0;             ///< the farthest it strays from the chord
};

/// A box in (u, v).
struct UvExtent {
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
    bool meets(const UvExtent& other) const {
        return x0 <= other.x1 && other.x0 <= x1 && y0 <= other.y1 && other.y0 <= y1;
    }
};

/// A part of a loop, in chords from its start.
struct LoopPart {
    double from = 0.0, to = 0.0;
};

/// Where a loop is near another, or near itself.
struct NearParts {
    std::vector<LoopPart> all;      ///< in no order, and overlapping
    std::vector<LoopPart> longest;  ///< of each two chords that are near one another
};

/// One loop, ready for what the validator asks of it, each stretch found by the heights it spans.
///
/// What it says of the loop it says of the curves themselves, however coarsely they are sampled,
/// and holds beyond the tolerance: curves that touch, or lie across one another by no more than
/// four tolerances, do not cross. Of a loop with a coordinate that is not finite it says nothing
/// (such a loop's pcurves do not join, or stray from their edges). It refers to @p loop, which
/// must outlive it unchanged.
class LoopIndex {
public:
    explicit LoopIndex(const LoopPolygon& loop);

    /// Whether the loop crosses itself.
    bool selfIntersects(const UvTolerance& tolerance);
    /// Whether the loop and @p other's cross.
    bool crosses(LoopIndex& other, const UvTolerance& tolerance);

    /// A place where the loop and @p other come within @p near of one another, crossing or not;
    /// nothing where they are apart.
    std::optional<math::Vec2> meets(LoopIndex& other, double near);
    /// A place where two of its chords' curves come within @p near of one another that do not
    /// follow one another, or where the loop crosses itself (selfIntersects); nothing where it
    /// does neither.
    std::optional<math::Vec2> meetsItself(double near);

    /// Whether @p point is on the @p side of the loop, Inside or Outside, and clear of it.
    bool clearly(math::Containment side, const math::Vec2& point, const UvTolerance& tolerance);

    /// How often the loop goes round @p point, counter-clockwise; nothing where it passes within
    /// @p clear of it.
    std::optional<int> winding(const math::Vec2& point, double clear);

    /// Where the loop is near itself: along a part that comes back beside another, and at corners
    /// sharper than square.
    const NearParts& nearItself(const UvTolerance& tolerance);

    const LoopPolygon& loop() const { return loop_; }
    /// Which way it runs, by its area: 1 counter-clockwise, -1 clockwise.
    int way() const { return way_; }
    /// Around the loop's curves.
    const UvExtent& extent() const { return extent_; }

private:
    int bucketOf(double y) const;
    void fillBuckets();
    /// Calls @p look with each stretch whose box meets @p box, once, until it returns true.
    template <class Look>
    bool anyBeside(const UvExtent& box, const Look& look);
    /// Where the loop is at @p place, in chords from its start.
    math::Vec2 at(double place) const;

    const LoopPolygon& loop_;
    bool finite_ = true;
    int way_ = 1;
    std::vector<Stretch>
        stretches_;                ///< the loop's chords, in its order, and then the ways between
    std::vector<UvExtent> boxes_;  ///< around each of them
    UvExtent extent_;
    /// The stretches by the heights they span, evenly spaced ones from extent_.y0 up: those of
    /// height b are inBuckets_[starts_[b]] to before inBuckets_[starts_[b + 1]].
    std::vector<std::size_t> starts_;
    std::vector<int> inBuckets_;
    double perHeight_ = 0.0;
    std::optional<NearParts> own_;  ///< nearItself's, once asked for
    std::vector<int> seen_;         ///< of each stretch, the last search that met it
    int searches_ = 0;
};

/// Calls @p look with every two of @p boxes that meet (their places, the lower first), once and in
/// no order of note. Boxes far apart are never compared.
void eachMeeting(const std::vector<UvExtent>& boxes,
                 const std::function<void(std::size_t, std::size_t)>& look);

}  // namespace hz::topo::detail
