#pragma once

// A spline of a sweep's path, and what goes along beside it.

#include <memory>
#include <optional>
#include <vector>

#include "Path.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

/// Where a spline of a path is, and its first three derivatives, by the part of it from 0 to 1.
struct Jet {
    math::Vec2 at, d1, d2, d3;

    /// The same @p by farther on, if it goes on from there as these say.
    Jet on(double by) const;
};

/// @p curve, a spline, at @p along; past an end, as it would go on from there.
Jet jetAt(const PathCurve& curve, double along);

/// How the way of what is @p left of such a place all along bends there: the size of its second
/// derivative by its own length, which is as much as it may speed up or turn, the more so.
double bendBeside(const Jet& jet, double left);

/// Where a path is bent the most for what is beside it.
struct Tightest {
    math::Vec2 at;
    double radius = 0.0;  ///< of the path there
    double reach = 0.0;   ///< how far the profile goes to the inside of the turn
};

/// Where @p curve, a spline, has no room for a profile from @p least to @p most to its left: where
/// that comes within @p near of the middle of the turn. Nothing where it has room all along. The
/// tightest such place that is found.
std::optional<Tightest> tooTight(const PathCurve& curve, double least, double most, double near);

/// A spline of a path and the way to its left as B-splines over one row of knots, so that whatever
/// is beside it all along is one too: each place of a profile (to the left, up) goes along
/// `at + left * p.x + up * p.y`. They run from 0 to 1 as the path does, and past that as far as is
/// asked.
class Winding {
public:
    /// Of @p curve, and on by @p before what it starts at and @p after what it ends at, so that
    /// what is up to @p reach beside it is right to within @p close. Refused (Refusal, Places.h)
    /// where the spline stops somewhere, or so many spans as are allowed are not enough.
    Winding(const PathCurve& curve, const draft::SketchPlane& plane, double before, double after,
            double reach, double close);

    /// Where the place @p p of the profile goes.
    std::shared_ptr<const geo::NurbsCurve> beside(const math::Vec2& p) const;
    /// The flat strip between what is @p least and what is @p most to the left of the path: it
    /// folds over or crosses itself where anything between them does.
    geo::NurbsSurface strip(double least, double most) const;
    /// What @p across, a curve of the profile whose x is to the left and whose y is up, sweeps: u
    /// along it, and v along the path.
    geo::NurbsSurface sweptBy(const geo::NurbsCurve& across) const;

private:
    math::Vec3 placeOf(std::size_t i, const math::Vec3& p) const;

    draft::SketchPlane m_plane;
    std::vector<double> m_knots;
    std::vector<math::Vec2> m_at, m_left;  ///< control points
};

}  // namespace hz::model::exact
