#pragma once

// Internal to the geometry library: the analytic surfaces' implicit equations, substituted into a
// curve whose coordinates are rational in one parameter (a line, or a conic by the half-angle
// substitution). The result is a polynomial in that parameter, with a bound on the rounding in
// each of its coefficients.

#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/Surface.h"

namespace hz::geo::intersect::detail {

/// A polynomial in power order, with, per coefficient, the sum of the magnitudes of the terms that
/// make it: the scale its rounding is measured against (a coefficient that cancels to far below
/// it is rounding, not geometry).
struct Poly {
    std::vector<double> c;  ///< coefficients, power order
    std::vector<double> m;  ///< sum of the magnitudes of the terms of each coefficient
};

Poly constantPoly(double value);
Poly operator+(const Poly& a, const Poly& b);
Poly operator-(const Poly& a, const Poly& b);
Poly operator*(const Poly& a, const Poly& b);
Poly scaled(const Poly& a, double k);

/// Zeroes each coefficient that is no more than rounding of the terms it was made of.
void clean(Poly& p);
/// True when every coefficient is rounding (after clean(), all of them are zero).
bool isRoundingZero(const Poly& p);

/// A curve in a surface's frame: its coordinates are x/d, y/d and z/d.
struct RationalCurve {
    Poly x, y, z, d;
};

/// The frame of a typed analytic surface; null for a NURBS surface.
const Frame* frameOf(const Surface& s);

/// F(x, y, z, d), the surface's implicit equation in its own frame made homogeneous in d (so that
/// substituting a rational curve leaves a polynomial: its zeros are the curve's meetings with the
/// surface, and it is the equation's value times d^degree). Returns false for a surface with no
/// implicit form here (a NURBS surface).
bool implicitEquation(const Surface& s, const RationalCurve& curve, Poly& out);

}  // namespace hz::geo::intersect::detail
