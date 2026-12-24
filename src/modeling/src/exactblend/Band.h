#pragma once

// The band a blend leaves along an edge: what a ball rolled along it leaves, or a cut straight
// across it.

#include <array>
#include <functional>
#include <memory>
#include <string>

#include "../exactboolean/Operand.h"
#include "Across.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A line along an edge, from the plane across it at its start to the one at its end. Where it
/// has no length, on the axis the edge turns about, there is no curve.
struct Line {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0, to = 0.0;  ///< its parameters there, from < to
    math::Vec3 point;             ///< where it is, when it has no curve
};

/// Which of a surface's parameters runs across a band on it, from its left line to its right one.
/// Neither does on a flat ring round an axis.
enum class RunsAcross { U, V, Neither };

/// A blend's band, in the direction of one of its edge's half-edges.
struct Band {
    bool convex = false;  ///< the edge sticks out, and the band is in the material
    std::shared_ptr<const geo::Surface> surface;
    bool facesEdge = true;  ///< whether its normal is on the edge's side of it
    RunsAcross across = RunsAcross::U;
    /// Where it meets the left face, and the right one.
    std::array<Line, 2> touches;
    bool rolled = false;  ///< whether a ball leaves it
    Line path;            ///< of that ball's centre
    /// Why there is none; empty where there is.
    std::string problem;
    /// The largest size on the left, of those in the same proportion, that there is one of, where
    /// there is none of this one and one can be told: a ball's radius, or how far a line is from
    /// the edge.
    double largest = 0.0;
    /// Whether that is only because the faces are of no kind a closed form is known for.
    bool otherKind = false;
};

/// What is as near an axis as this is on it.
double onAxis(const math::ModelTolerance& tolerance);

/// The line that @p place runs along, over the length of the edge.
Line lineAt(const EdgeSection& section, const math::Vec2& place);

/// Whether @p line is on @p face all along, its border included.
bool staysOn(const FaceDomain& face, const Line& line, const math::ModelTolerance& tolerance);

/// The largest size up to @p size that @p fits, to a billionth of @p size; 0 where none does. What
/// fits at one size is taken to fit at every smaller one.
double largestThat(const std::function<bool(double)>& fits, double size);

}  // namespace hz::model::exact
