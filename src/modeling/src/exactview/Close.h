#pragma once

// Where two curves of a view come close, for those of which geo::intersect cannot tell whether they
// cross or run together: a fitted curve and the circle that it was fitted to, say.

#include <vector>

#include "Flat.h"

namespace hz::model::exact {

/// A stretch of one picture within some distance of another.
struct CloseStretch {
    double from = 0.0, to = 0.0;            ///< by the parameter of the one's, from <= to
    double otherFrom = 0.0, otherTo = 0.0;  ///< the nearest places on the other's
    /// Whether the two run on together until one of them ends. Otherwise they cross there, or
    /// touch.
    bool together = false;
};

/// The stretches of @p a within @p near of @p b, in order, for each stretch of @p b that does not
/// turn far. A B-spline is taken to end where its stretch does (NurbsCurve::segment). None is
/// missed, however short, and what is farther than @p near by more than that again is in none.
std::vector<CloseStretch> closeStretches(const FlatPiece& a, const FlatPiece& b, double near);

}  // namespace hz::model::exact
