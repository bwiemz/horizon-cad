#pragma once

// The free curves of a sketch, its splines and ellipses, as the B-splines that they draw exactly,
// for a profile and for a path. Private to the modeling library.

#include <string>
#include <vector>

#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

/// A part of a spline, in the (x, y) of its sketch with z = 0. One of degree 1 is a line from its
/// first point to its last.
struct SplinePart {
    geo::NurbsCurve curve;
    /// The spline's own name, or "<name>.<k>" for its part k where it has more than one.
    std::string source;
};

/// What @p drawn draws, of the name @p source, for a path: the B-spline that
/// DraftSpline::evaluate() runs along, uniform and cubic, or the lines between its points where it
/// has too few for one; and one on knots of its own in parts between the places where it is less
/// than twice smooth, for it may turn there.
///
/// Refuses (Refusal, Places.h) a weight that is not above 0.
std::vector<SplinePart> pathPartsOf(const draft::DraftSpline& drawn, const std::string& source);

/// The same for a profile, clamped, each of whose parts sweeps a face: divided at its corners, the
/// places where it goes on another way or faster than it came, and nowhere else. One that ends
/// where it starts and has a corner there is divided halfway too, so that no face meets itself in
/// an edge.
///
/// Refuses as well one that comes to a stop between its corners, with the place.
std::vector<SplinePart> profilePartsOf(const draft::DraftSpline& drawn, const std::string& source);

/// What is drawn of @p drawn, a whole one from an end of its long axis on, as parabolas of a
/// quarter turn at most, all of one length: that makes it as smooth from one to the next as it is
/// along them.
geo::NurbsCurve splineOf(const draft::DraftEllipse& drawn);

/// The parameters between the ends of @p curve, which is flat in z, at which it turns back along
/// @p way, in order: where it is farthest that way, or least far, of the places beside it.
std::vector<double> turnsAlong(const geo::NurbsCurve& curve, const math::Vec2& way);

/// @p curve from the parameter @p from to @p to, which may be past its end where it is one that
/// ends where it starts, and goes on there as it came: from its start again.
geo::NurbsCurve roundOf(const geo::NurbsCurve& curve, double from, double to);

/// @p curve with its parameter from 0 to 1.
geo::NurbsCurve fromZeroToOne(const geo::NurbsCurve& curve);

/// @p curve from its end to its start, its parameter over the same range.
geo::NurbsCurve otherWay(const geo::NurbsCurve& curve);

/// @p parts, each clamped, as one curve: of the highest degree of them, with a knot of that
/// multiplicity where one follows another, which starts where the one before it ended, however
/// near that it did. Where two go on the same way, as fast too.
geo::NurbsCurve endToEnd(const std::vector<geo::NurbsCurve>& parts);

}  // namespace hz::model::exact
