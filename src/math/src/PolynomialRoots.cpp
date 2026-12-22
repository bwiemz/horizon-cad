#include "horizon/math/PolynomialRoots.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace hz::math {

namespace {

/// Where an ambiguous interval is split: not 1/2, so that a root at a dyadic point (0, 1/2, an
/// end of a power-of-two interval, where test polynomials and round numbers put theirs) is not
/// a root exactly on a split, where a Bernstein coefficient is exactly zero.
constexpr double kSplitFraction = 0.41421356237309503;
/// An interval narrower than this fraction of the whole that still changes sign more than once is
/// a cluster (a double root, or roots too close to part for the Bernstein coefficients, whose own
/// rounding is ~1e-16 of the polynomial's size, to tell), not subdivided further: the roots of
/// the derivative in it settle what is there.
constexpr double kClusterWidth = 1e-5;
/// Ceilings: a polynomial of degree d needs about 2 d intervals at once and ~50 levels to reach
/// kClusterWidth, so these are never reached by a finite polynomial; they only bound a hostile one.
constexpr int kMaxDepth = 100;
constexpr std::size_t kMaxIntervals = 20000;
constexpr int kMaxNewtonSteps = 200;
/// Two roots closer than this (relative to the interval's size) are one found twice, from two
/// neighbouring intervals or an end.
constexpr double kSameRoot = 1e-12;
/// The most coefficients taken: a degree this high is beyond double precision anyway, and the
/// binomials stay finite.
constexpr std::size_t kMaxCoefficients = 64;
/// How near zero (relative to the size of its terms) a critical value must be to be taken as a
/// double root rather than as two roots, or none, either side of it: a few dozen units in the last
/// place, what the compensated evaluation of exact coefficients leaves, and what a polynomial
/// whose coefficients were rounded leaves of a double root. Looser than that, two roots
/// 1e-6 apart (a critical value of 1e-13) would be called one.
constexpr double kFlatRelative = 64.0 * 2.220446049250313e-16;

struct Sum {
    double hi;
    double lo;
};

/// Knuth's error-free sum: hi + lo == a + b exactly.
Sum twoSum(double a, double b) {
    const double s = a + b;
    const double bb = s - a;
    return {s, (a - (s - bb)) + (b - bb)};
}

/// The error-free product: hi + lo == a * b exactly (std::fma is correctly rounded everywhere).
Sum twoProduct(double a, double b) {
    const double p = a * b;
    return {p, std::fma(a, b, -p)};
}

/// The polynomial at x, as accurate as if computed in twice the precision (the compensated
/// Horner scheme).
double evaluate(const std::vector<double>& a, double x) {
    const std::size_t n = a.size();
    double s = a[n - 1];
    double c = 0.0;
    for (std::size_t i = n - 1; i-- > 0;) {
        const Sum p = twoProduct(s, x);
        const Sum t = twoSum(p.hi, a[i]);
        s = t.hi;
        c = c * x + (p.lo + t.lo);
    }
    return s + c;
}

/// sum |a_i| |x|^i: the size of the terms the polynomial's value is made of.
double magnitude(const std::vector<double>& a, double x) {
    double s = 0.0;
    const double ax = std::abs(x);
    for (std::size_t i = a.size(); i-- > 0;) {
        s = s * ax + std::abs(a[i]);
    }
    return s;
}

std::vector<double> derivativeOf(const std::vector<double>& a) {
    std::vector<double> d(a.size() - 1);
    for (std::size_t i = 1; i < a.size(); ++i) {
        d[i - 1] = static_cast<double>(i) * a[i];
    }
    return d;
}

int signOf(double v) {
    return v > 0.0 ? 1 : (v < 0.0 ? -1 : 0);
}

/// A root of @p p in [a, b], where it changes sign (bracketed), by Newton's method kept inside
/// the bracket (bisection where a step leaves it).
double polish(const std::vector<double>& p, const std::vector<double>& dp, double a, double b) {
    double fa = evaluate(p, a);
    if (fa == 0.0) return a;
    if (evaluate(p, b) == 0.0) return b;
    double x = 0.5 * (a + b);
    for (int i = 0; i < kMaxNewtonSteps; ++i) {
        const double f = evaluate(p, x);
        if (f == 0.0) return x;
        if (signOf(f) == signOf(fa)) {
            a = x;
            fa = f;
        } else {
            b = x;
        }
        const double d = evaluate(dp, x);
        double next = x - f / d;
        if (!std::isfinite(next) || next <= a || next >= b) next = 0.5 * (a + b);
        if (next == x || (next == a && x == b) || (next == b && x == a)) return x;
        x = next;
        if (b - a <= 0.0 || x == a || x == b) {
            return x;
        }
    }
    return x;
}

/// Bernstein coefficients on [0, 1] of q(t) = p(lo + (hi - lo) t). Plain double throughout, so the
/// same bits come out on every platform (long double is 80 bits on one and 64 on another). The
/// two end coefficients are the polynomial's values at the ends, evaluated in compensated
/// arithmetic: a root exactly at an end must not be decided by the rounding of the conversion.
/// The inner ones only steer the subdivision; every root is polished on the polynomial itself.
std::vector<double> bernsteinOn(const std::vector<double>& a, double lo, double hi) {
    const std::size_t n = a.size();
    const std::size_t d = n - 1;
    std::vector<std::vector<double>> binom(n, std::vector<double>(n, 0.0));
    for (std::size_t i = 0; i < n; ++i) {
        binom[i][0] = 1.0;
        for (std::size_t j = 1; j <= i; ++j) {
            binom[i][j] = binom[i - 1][j - 1] + (j < i ? binom[i - 1][j] : 0.0);
        }
    }
    const double length = hi - lo;
    // q_j = L^j sum_{i >= j} a_i C(i, j) lo^(i - j)
    std::vector<double> q(n, 0.0);
    for (std::size_t j = 0; j < n; ++j) {
        double sum = 0.0;
        double power = 1.0;
        for (std::size_t i = j; i < n; ++i) {
            sum += a[i] * binom[i][j] * power;
            power *= lo;
        }
        double lj = 1.0;
        for (std::size_t k = 0; k < j; ++k) lj *= length;
        q[j] = sum * lj;
    }
    std::vector<double> b(n);
    for (std::size_t i = 0; i < n; ++i) {
        double sum = 0.0;
        for (std::size_t j = 0; j <= i; ++j) {
            sum += binom[i][j] / binom[d][j] * q[j];
        }
        b[i] = sum;
    }
    b[0] = evaluate(a, lo);
    b[d] = evaluate(a, hi);
    return b;
}

/// The Bernstein coefficients of the two parts of a polynomial split at @p s (de Casteljau).
void split(const std::vector<double>& b, double s, std::vector<double>& left,
           std::vector<double>& right) {
    const std::size_t n = b.size();
    left.assign(n, 0.0);
    right.assign(n, 0.0);
    std::vector<double> level = b;
    left[0] = level[0];
    right[n - 1] = level[n - 1];
    for (std::size_t k = 1; k < n; ++k) {
        for (std::size_t i = 0; i + k < n; ++i) {
            level[i] = (1.0 - s) * level[i] + s * level[i + 1];
        }
        left[k] = level[0];
        right[n - 1 - k] = level[n - 1 - k];
    }
}

/// The number of sign changes among the nonzero coefficients.
int signChanges(const std::vector<double>& b) {
    int count = 0;
    int last = 0;
    for (const double v : b) {
        const int s = signOf(v);
        if (s == 0) continue;
        if (last != 0 && s != last) ++count;
        last = s;
    }
    return count;
}

struct Interval01 {
    std::vector<double> b;
    double ta;
    double tb;
    int depth;
};

}  // namespace

std::vector<PolynomialRoot> rootsIn(std::span<const double> coefficients, double lo, double hi,
                                    double tolerance, bool* zero) {
    if (zero != nullptr) *zero = false;
    std::vector<PolynomialRoot> result;
    if (coefficients.empty() || coefficients.size() > kMaxCoefficients) return result;
    if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi || !std::isfinite(tolerance)) {
        return result;
    }
    for (const double c : coefficients) {
        if (!std::isfinite(c)) return result;
    }

    std::vector<double> p(coefficients.begin(), coefficients.end());
    while (!p.empty() && p.back() == 0.0) p.pop_back();
    if (p.empty()) {
        if (zero != nullptr) *zero = true;
        return result;
    }
    if (p.size() == 1) return result;  // a nonzero constant
    const std::vector<double> dp = derivativeOf(p);

    const double rel = std::abs(tolerance);
    const auto vanishesAt = [&](double x) {
        return std::abs(evaluate(p, x)) <= rel * magnitude(p, x);
    };
    // A root is known to about kSameRoot, and at zero the derivative's terms are no larger than it
    // is: they are measured as far off as that.
    const double scale = std::max({1.0, std::abs(lo), std::abs(hi)});
    const auto isMultiple = [&](double x) {
        return std::abs(evaluate(dp, x)) <= rel * magnitude(dp, std::abs(x) + kSameRoot * scale);
    };

    if (lo == hi) {
        if (vanishesAt(lo)) result.push_back({lo, isMultiple(lo)});
        return result;
    }

    std::vector<PolynomialRoot> found;
    // The ends are roots by themselves where the polynomial is exactly zero there: Bernstein
    // coefficients that are zero are skipped when counting sign changes.
    if (evaluate(p, lo) == 0.0) found.push_back({lo, false});
    if (evaluate(p, hi) == 0.0) found.push_back({hi, false});

    // A cluster of roots (or a double root) in [xa, xb]: too narrow for the Bernstein coefficients
    // to be told from their own rounding, but the polynomial itself is still evaluated exactly.
    // Its critical points part [xa, xb] into pieces where it is monotone: one with a sign change
    // holds one simple root; a critical point where it vanishes is one multiple root.
    const auto cluster = [&](double xa, double xb) {
        std::vector<double> nodes{xa};
        std::vector<bool> flat{false};
        for (const PolynomialRoot& c : rootsIn(dp, xa, xb, tolerance)) {
            if (c.x <= nodes.back() || c.x >= xb) continue;
            nodes.push_back(c.x);
            flat.push_back(std::abs(evaluate(p, c.x)) <=
                           std::min(rel, kFlatRelative) * magnitude(p, c.x));
        }
        nodes.push_back(xb);
        flat.push_back(false);
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (flat[i]) found.push_back({nodes[i], true});
        }
        for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
            if (flat[i] || flat[i + 1]) continue;  // a multiple root's neighbours are it
            const double fa = evaluate(p, nodes[i]);
            const double fb = evaluate(p, nodes[i + 1]);
            if (signOf(fa) * signOf(fb) < 0) {
                found.push_back({polish(p, dp, nodes[i], nodes[i + 1]), false});
            }
        }
    };

    std::vector<Interval01> stack;
    stack.push_back({bernsteinOn(p, lo, hi), 0.0, 1.0, 0});
    std::size_t visited = 0;
    std::vector<double> left;
    std::vector<double> right;
    while (!stack.empty() && visited < kMaxIntervals) {
        Interval01 cur = std::move(stack.back());
        stack.pop_back();
        ++visited;
        const int changes = signChanges(cur.b);
        const double xa = lo + (hi - lo) * cur.ta;
        const double xb = lo + (hi - lo) * cur.tb;
        if (changes == 0) {
            // The convex hull excludes a root, but beside a triple one, a hair to one side of a
            // split, the coefficients are less than their rounding: the polynomial's own values at
            // the ends say whether it passes zero between them.
            const double fb = evaluate(p, xb);
            if (signOf(evaluate(p, xa)) * signOf(fb) < 0) {
                found.push_back({polish(p, dp, xa, xb), false});
            } else if (fb == 0.0) {
                found.push_back({xb, false});
            }
            continue;
        }
        if (changes == 1) {
            const double fa = evaluate(p, xa);
            const double fb = evaluate(p, xb);
            if (signOf(fa) * signOf(fb) < 0) {
                found.push_back({polish(p, dp, xa, xb), false});
                continue;
            }
            // One change but no sign change at the ends: a root sits exactly on an end (and the
            // one counted is between), or it is rounding. Split on.
        }
        if (cur.tb - cur.ta <= kClusterWidth || cur.depth >= kMaxDepth) {
            cluster(xa, xb);
            continue;
        }
        split(cur.b, kSplitFraction, left, right);
        const double mid = cur.ta + (cur.tb - cur.ta) * kSplitFraction;
        // Pushed right first so the left part is taken first: the work is the same either way.
        stack.push_back({right, mid, cur.tb, cur.depth + 1});
        stack.push_back({left, cur.ta, mid, cur.depth + 1});
    }

    std::sort(found.begin(), found.end(),
              [](const PolynomialRoot& l, const PolynomialRoot& r) { return l.x < r.x; });
    for (const PolynomialRoot& r : found) {
        if (r.x < lo || r.x > hi) continue;
        if (!result.empty() && r.x - result.back().x <= kSameRoot * scale) {
            result.back().multiple = result.back().multiple || r.multiple;
            continue;
        }
        result.push_back(r);
    }
    for (PolynomialRoot& r : result) {
        r.multiple = r.multiple || isMultiple(r.x);
    }
    return result;
}

}  // namespace hz::math
