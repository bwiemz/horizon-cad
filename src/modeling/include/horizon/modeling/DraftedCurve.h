#pragma once

#include <memory>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/geometry/curves/Curve3.h"

namespace hz::model {

/// The stretch of @p flat, a curve in the (x, y) of a sheet or of a sketch with z = 0, from its
/// parameter @p t0 to @p t1 (t0 < t1), as the entity that draws it exactly: a line, a circle or an
/// arc, an ellipse or a part of one, or a spline on knots of its own; or short lines along it,
/// within a hundred-thousandth of its size, where its degree is too high for a drawing (see
/// draft::DraftSpline::kMaxDegree). Null for a curve whose numbers are not finite.
std::shared_ptr<draft::DraftEntity> draftedCurve(const geo::Curve3& flat, double t0, double t1);

}  // namespace hz::model
