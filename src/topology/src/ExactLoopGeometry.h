#pragma once

// Internal to the exact validator: the 2D geometry of a face's loops in (u, v), once they are
// unwrapped (horizon/topology/LoopUnwrap.h).

#include <array>
#include <functional>
#include <utility>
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

/// A chord of a loop with the curve it stands for.
struct Stretch {
    LoopSegment chord;
    std::array<math::Vec2, 3> at;  ///< the curve a quarter, half and three quarters along
    double band = 0.0;             ///< the farthest it strays from the chord
};

/// True when two chords of the loop cross for real: their curves do, looked for wherever these
/// may meet and not only where the chords do, so that neither the sag of a coarse sampling makes
/// a crossing nor hides one; and they are then on either side of one another round it by more
/// than the tolerance, so that touching does not count.
bool selfIntersects(const LoopPolygon& loop, const UvTolerance& tolerance);

/// True when a chord of @p p and one of @p q cross for real (confirmed as above).
bool loopsCross(const LoopPolygon& p, const LoopPolygon& q, const UvTolerance& tolerance);

/// True when @p point lies outside @p outer by more than each chord's band there and the
/// tolerance, so that neither the chord approximation nor the loop's touching the point can be
/// what puts it there.
bool clearlyOutside(const LoopPolygon& outer, const math::Vec2& point,
                    const UvTolerance& tolerance);

/// True when @p point lies inside @p loop by more than that.
bool clearlyInside(const LoopPolygon& loop, const math::Vec2& point, const UvTolerance& tolerance);

/// One loop, indexed for the questions the validator asks of it many times: its chords and its
/// polygon's edges (from corner to corner, as clearlyInside's polygon) bucketed by
/// height, and each chord's band, once. Every answer is the one the plain functions above give:
/// curves whose chords' boxes, grown by their bands, do not meet cannot cross, a polygon edge that
/// does not span a point's height adds nothing to its winding, and a point outside such a box (and
/// a margin far above rounding) is outside the band; only those are skipped.
/// A loop with a coordinate that is not finite is asked plainly. It refers to @p loop, which
/// must outlive it unchanged.
class LoopIndex {
public:
    explicit LoopIndex(const LoopPolygon& loop);

    /// selfIntersects(loop, tolerance).
    bool selfIntersects(const UvTolerance& tolerance) const;
    /// loopsCross(loop, other's loop, tolerance).
    bool crosses(const LoopIndex& other, const UvTolerance& tolerance) const;
    /// clearlyInside(loop, point, tolerance) for Inside, clearlyOutside(...) for Outside.
    bool clearly(math::Containment side, const math::Vec2& point, const UvTolerance& tolerance);

private:
    /// Indices of boxes, bucketed by the heights they span.
    struct Buckets {
        double lo = 0.0;
        double scale = 0.0;
        int count = 1;
        std::vector<std::vector<int>> members;
        /// The bucket of height @p y: monotone in y, so a box spanning y is in its bucket.
        int of(double y) const;
        void build(double ylo, double yhi, std::size_t items);
        void add(int item, double ylo, double yhi);
        /// Each item i registered over its heights ranges[i] (an empty or NaN range: none), in
        /// as many buckets of [ylo, yhi] as keeps the registrations a few per item, whatever
        /// the items' spans (a hostile file's long chords cannot fill memory).
        void fill(double ylo, double yhi, const std::vector<std::pair<double, double>>& ranges);
    };
    struct Box {
        double x0, y0, x1, y1;
    };

    math::Containment classify(const math::Vec2& point) const;
    bool inBand(const math::Vec2& point) const;
    void layBands();
    template <class Look>
    bool anyBeside(const Box& box, std::vector<int>& seen, int turn, const Look& look) const;

    const LoopPolygon& loop_;
    bool finite_ = true;
    std::vector<math::Vec2> corners_;  ///< the polygon's: the chords' starts, and where a run along
                                       ///< a pole leaves one's end, that end
    Box extent_{};                     ///< of the corners
    Buckets edges_;
    std::vector<Stretch> stretches_;
    std::vector<Box> bandBox_;
    Buckets bands_;
    /// The chords whose band has no end: each is always looked at.
    std::vector<int> alwaysBand_;
};

}  // namespace hz::topo::detail
