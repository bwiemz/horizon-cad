#pragma once

// Internal to the geometry library: the analytic surfaces' implicit equations, substituted into a
// curve whose coordinates are rational in one parameter (a line, or a conic by the half-angle
// substitution). The result is a polynomial in that parameter, with a bound on the rounding in
// each of its coefficients. The curve's rational form, in chunks, and the nodes the roots of the
// chunks' polynomials give are here too: what the closed forms of curve/surface (CurveSurface.cpp)
// and curve/curve (CurveCurve.cpp) intersection share.

#include <string>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec3.h"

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

/// The derivative of @p p in its variable, with the magnitudes of its terms.
Poly derivative(const Poly& p);

/// A line, circle or ellipse in the form a closed form substitutes into an implicit equation:
/// origin + b cos s + e sin s (a conic, s its own parameter) or a + b tau (a line, in the
/// parameter tau of the range's own middle).
struct CurveForm {
    bool line = false;
    math::Vec3 a, b, e;
    double mid = 0.0;   ///< a line's t at tau = 0
    double half = 0.0;  ///< a line's t per unit tau
};

/// One piece of the curve with its own rational form: a line (one piece), or a half-turn of a
/// conic about a multiple of pi.
struct Chunk {
    double a = 0.0, b = 0.0;    ///< its range in t
    double lo = 0.0, hi = 0.0;  ///< its range in its polynomial's variable
    int turn = 0;               ///< a conic's centre is turn * pi
    Poly f;                     ///< the implicit equation substituted, cleaned
    bool zero = false;          ///< it came out as rounding: the curve lies on the other operand
};

/// The form of the line, circle or ellipse @p c over [t0, t1]: empty where it has one, else why
/// not (the curve is not finite or has no size; "no closed form" for any other kind).
std::string curveFormOf(const Curve3& c, double t0, double t1, CurveForm& form);

/// The chunks of [t0, t1], their polynomials not yet set: one for a line, a half turn about each
/// multiple of pi for a conic, none for a single parameter. False where a conic's range needs more
/// chunks than a period does (the range is too wide).
bool chunksOf(const CurveForm& form, double t0, double t1, std::vector<Chunk>& out);

/// The chunk's coordinates in the frame @p f: a rational curve in its polynomial's variable.
RationalCurve rationalIn(const CurveForm& form, const Chunk& ch, const Frame& f);

/// Puts @p f in the chunk, cleaned, and marks the chunk zero where it is all rounding; false where
/// a coefficient is not finite.
bool setPolynomial(Chunk& ch, Poly f);

/// The nodes along [t0, t1], increasing, each once (kNodeMerge): the range's ends, the chunks'
/// joins, and in each chunk the roots of its polynomial (@p ofDerivative false) or of its
/// polynomial's derivative (true: its critical points). Each chunk looks a little past its own
/// ends, so that a root exactly at a join is found; what falls outside the range is dropped.
std::vector<double> chunkNodes(const CurveForm& form, const std::vector<Chunk>& chunks, double t0,
                               double t1, bool ofDerivative);

}  // namespace hz::geo::intersect::detail
