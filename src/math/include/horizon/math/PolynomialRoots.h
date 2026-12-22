#pragma once

#include <span>
#include <vector>

namespace hz::math {

/// A real root of a polynomial.
struct PolynomialRoot {
    double x = 0.0;
    /// The polynomial's derivative also vanishes here (within the tolerance, scaled by the
    /// coefficients): a double or higher root, such as a tangency's.
    bool multiple = false;
};

/// The real roots of the polynomial sum(coefficients[i] x^i) on [@p lo, @p hi], in increasing
/// order, each once.
///
/// The polynomial is put in Bernstein form on the interval and subdivided, an interval whose
/// coefficients are all of one sign being dropped (the convex hull holds the polynomial) and one
/// whose coefficients change sign once holding exactly one root, which is then polished by
/// Newton's method on the polynomial itself, evaluated in compensated arithmetic (so a root of a
/// polynomial whose coefficients are exact is found to the rounding of x, not to the rounding of
/// the evaluation). An interval that stays ambiguous down to a width of about 1e-5 of the whole
/// holds a double root or a pair too close to part: the root of the derivative there is returned
/// as one root, @c multiple, if the polynomial vanishes at it within @p tolerance.
///
/// @p tolerance is relative: a value counts as zero when it is within @p tolerance of the
/// magnitude of the terms that make it (sum |a_i| |x|^i; for the derivative's, at the farthest the
/// root may stand from x by rounding). It decides @c multiple and whether a near-double root is a
/// root. @p zero, when given, is set true exactly when every coefficient
/// is zero (the polynomial is zero everywhere: no roots are returned); a caller that has
/// rounding in its coefficients decides that itself, and passes the polynomial cleaned.
///
/// Non-finite coefficients, a non-finite or reversed interval, or no coefficients give no roots.
/// Work is bounded; nothing throws except for running out of memory.
std::vector<PolynomialRoot> rootsIn(std::span<const double> coefficients, double lo, double hi,
                                    double tolerance, bool* zero = nullptr);

}  // namespace hz::math
