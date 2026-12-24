#pragma once

// Whether two faces, or two edges, are parts of one surface or one curve (stage 5, Task 6), told by
// measuring them: the same surface can be written with another origin, turned, or the other way up.

#include <memory>
#include <optional>

#include "Operand.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"

namespace hz::model::exact {

/// Whether all of @p face lies on @p surface, to within @p reach. An analytic surface is never
/// taken for one of another kind, however small the face. Of two B-spline surfaces with so many
/// spans that they would take too long to compare the answer is no.
bool liesOn(const FaceDomain& face, const geo::Surface& surface, double reach);

/// A stretch of a curve, run from @c from to @c to.
struct Run {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0, to = 0.0;
    double tolerance = 0.0;  ///< how far what it stands for strays from it
};

/// @p one and then @p two, which goes on from its end, as one stretch of the curve of either: a
/// line, a circle or an ellipse that the other keeps to within @p reach, or, of two arcs of a
/// hyperbola or a parabola, one arc made of both. Nothing where they are no one curve, or run
/// together more than once round it.
std::optional<Run> goesOn(const Run& one, const Run& two, double reach);

}  // namespace hz::model::exact
