// Real roots of a polynomial on an interval (exact kernel, stage 4).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/math/PolynomialRoots.h"

namespace {

using hz::math::PolynomialRoot;
using hz::math::rootsIn;

std::vector<double> multiply(const std::vector<double>& a, const std::vector<double>& b) {
    std::vector<long double> r(a.size() + b.size() - 1, 0.0L);
    for (std::size_t i = 0; i < a.size(); ++i) {
        for (std::size_t j = 0; j < b.size(); ++j) {
            r[i + j] += static_cast<long double>(a[i]) * b[j];
        }
    }
    return {r.begin(), r.end()};
}

void expectRoots(const std::vector<double>& poly, double lo, double hi,
                 const std::vector<double>& expected, const std::vector<bool>& multiple,
                 double accuracy = 1e-12) {
    const std::vector<PolynomialRoot> roots = rootsIn(poly, lo, hi, 1e-12);
    ASSERT_EQ(roots.size(), expected.size());
    for (std::size_t i = 0; i < roots.size(); ++i) {
        EXPECT_NEAR(roots[i].x, expected[i], accuracy) << "root " << i;
        EXPECT_EQ(roots[i].multiple, multiple[i]) << "root " << i;
    }
}

}  // namespace

TEST(PolynomialRoots, FindsSimpleAndDoubleRoots) {
    // (x - 1)(x - 2)(x - 3)
    expectRoots({-6.0, 11.0, -6.0, 1.0}, 0.0, 4.0, {1.0, 2.0, 3.0}, {false, false, false});

    // (x - 1)^2 (x + 2) = x^3 - 3x + 2: the double root is flagged.
    expectRoots({2.0, -3.0, 0.0, 1.0}, -3.0, 3.0, {-2.0, 1.0}, {false, true});

    // x^8 - 1
    expectRoots({-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}, -2.0, 2.0, {-1.0, 1.0},
                {false, false});

    // Roots 2^-20 (about 1e-6) apart at 0.5, both coefficients exact in a double.
    const double gap = std::ldexp(1.0, -20);
    expectRoots({0.25 + gap / 2.0, -(1.0 + gap), 1.0}, 0.0, 1.0, {0.5, 0.5 + gap}, {false, false});

    // Roots at both ends of the interval, and one between.
    expectRoots({-6.0, 11.0, -6.0, 1.0}, 1.0, 3.0, {1.0, 2.0, 3.0}, {false, false, false});
}

TEST(PolynomialRoots, ADegreeEightProductOfQuadraticsIsSolved) {
    std::vector<double> poly = {1.0};
    std::vector<double> expected;
    for (const double k : {2.1, 3.0, 5.0, 7.0}) {
        poly = multiply(poly, {1.0, -k, 1.0});
        const double s = std::sqrt(k * k - 4.0);
        expected.push_back((k - s) / 2.0);
        expected.push_back((k + s) / 2.0);
    }
    std::sort(expected.begin(), expected.end());
    const std::vector<PolynomialRoot> roots = rootsIn(poly, 0.0, 10.0, 1e-12);
    ASSERT_EQ(roots.size(), expected.size());
    for (std::size_t i = 0; i < roots.size(); ++i) {
        EXPECT_NEAR(roots[i].x, expected[i], 1e-12) << i;
        EXPECT_FALSE(roots[i].multiple) << i;
    }
}

TEST(PolynomialRoots, RootsOutsideTheIntervalAreNotReturned) {
    const std::vector<PolynomialRoot> roots =
        rootsIn(std::vector<double>{-6.0, 11.0, -6.0, 1.0}, 1.5, 2.5, 1e-12);
    ASSERT_EQ(roots.size(), 1u);
    EXPECT_NEAR(roots[0].x, 2.0, 1e-12);
    EXPECT_TRUE(rootsIn(std::vector<double>{1.0, 0.0, 1.0}, -5.0, 5.0, 1e-12).empty());
}

TEST(PolynomialRoots, ZeroEverywhereIsSaid) {
    bool zero = false;
    EXPECT_TRUE(rootsIn(std::vector<double>{0.0, 0.0, 0.0}, -1.0, 1.0, 1e-12, &zero).empty());
    EXPECT_TRUE(zero);

    zero = true;
    EXPECT_TRUE(rootsIn(std::vector<double>{0.0, 1.0}, -1.0, 1.0, 1e-12, &zero).size() == 1u);
    EXPECT_FALSE(zero);
}

TEST(PolynomialRoots, HostileInputsGiveNothingAndDoNotThrow) {
    const double nan = std::nan("");
    EXPECT_TRUE(rootsIn(std::vector<double>{nan, 1.0}, 0.0, 1.0, 1e-12).empty());
    EXPECT_TRUE(rootsIn(std::vector<double>{-1.0, 1.0}, nan, 1.0, 1e-12).empty());
    EXPECT_TRUE(rootsIn(std::vector<double>{-1.0, 1.0}, 2.0, 1.0, 1e-12).empty());
    EXPECT_TRUE(rootsIn(std::vector<double>{}, 0.0, 1.0, 1e-12).empty());
    EXPECT_TRUE(rootsIn(std::vector<double>{5.0}, 0.0, 1.0, 1e-12).empty());
}

TEST(PolynomialRoots, RandomRootsAreAllRecovered) {
    std::mt19937 rng(20261130u);
    const hz::test::Uniform where(-3.0, 3.0);
    const hz::test::UniformInt degree(2, 8);
    for (int round = 0; round < 300; ++round) {
        // Roots at least 0.05 apart.
        std::vector<double> roots;
        const int n = static_cast<int>(degree(rng));
        while (static_cast<int>(roots.size()) < n) {
            const double x = where(rng);
            if (std::none_of(roots.begin(), roots.end(),
                             [&](double r) { return std::abs(r - x) < 0.05; })) {
                roots.push_back(x);
            }
        }
        std::sort(roots.begin(), roots.end());
        std::vector<double> poly = {1.0};
        for (const double r : roots) poly = multiply(poly, {-r, 1.0});
        const std::vector<PolynomialRoot> found = rootsIn(poly, -3.0, 3.0, 1e-12);
        ASSERT_EQ(found.size(), roots.size()) << "round " << round;
        for (std::size_t i = 0; i < roots.size(); ++i) {
            EXPECT_NEAR(found[i].x, roots[i], 1e-8) << "round " << round;
        }
    }
}

TEST(PolynomialRoots, RootsAtNonDyadicEndsOfTheIntervalAreFound) {
    // (x - a)(x - b) on [a, b]: both roots are at the ends, which are not exact in binary, so
    // the polynomial's value there is rounding of the coefficients, found by the compensated
    // evaluation and not by a conversion whose precision depends on the platform's long double.
    // Checked once with PolynomialRoots.cpp built with -mlong-double-64 as well (same result).
    int checked = 0;
    for (int i = 1; i < 200; ++i) {
        for (int j = i + 1; j < 200; j += 7) {
            const double a = i * 0.01;
            const double b = j * 0.013;
            if (!(b > a)) continue;
            const std::vector<double> poly = {a * b, -(a + b), 1.0};
            const std::vector<PolynomialRoot> roots = rootsIn(poly, a, b, 1e-12);
            // The coefficients are rounded, so the ends may sit a rounding outside the roots: at
            // least the roots that are inside are all found, and none is outside.
            for (const PolynomialRoot& r : roots) {
                EXPECT_GE(r.x, a);
                EXPECT_LE(r.x, b);
                EXPECT_TRUE(std::abs(r.x - a) < 1e-12 || std::abs(r.x - b) < 1e-12)
                    << a << " " << b;
            }
            ++checked;
            // Which roots of the rounded coefficients are inside [a, b], in extended precision
            // where the platform has it (where it does not, only the checks above run).
            if (sizeof(long double) > sizeof(double)) {
                const long double q = poly[0];  // the rounded coefficients are the polynomial
                const long double sum = -poly[1];
                const long double disc = std::sqrt(sum * sum - 4.0L * q);
                // A root nearer an end than a few units in the last place is not told from it.
                const long double margin = 4.0L * 2.3e-16L * b;
                const int expectedInside = ((sum - disc) / 2.0L >= a + margin ? 1 : 0) +
                                           ((sum + disc) / 2.0L <= b - margin ? 1 : 0);
                EXPECT_GE(static_cast<int>(roots.size()), expectedInside) << a << " " << b;
            }
        }
    }
    EXPECT_GT(checked, 500);
}

TEST(PolynomialRoots, ATripleRootBesideASplitIsFound) {
    // Beside a triple root the coefficients of a part are less than their rounding: where the
    // interval was split a hair to one side of it, neither part had it. Both polynomials are the
    // slope of a torus's equation along a circle that is deepest in it at x = 0.
    const std::vector<double> slope = {0.0, 0.0, 0.0, 8.0000000000000568, 0.0, 0.0, 0.0, -8.0};
    const std::vector<PolynomialRoot> three = rootsIn(slope, -1.000001, 1.000001, 1e-12);
    ASSERT_EQ(three.size(), 3u);
    EXPECT_NEAR(three[1].x, 0.0, 1e-12);
    EXPECT_TRUE(three[1].multiple);
    // Two simple roots beside zero, however near, are not one.
    for (const PolynomialRoot& r : rootsIn(std::vector<double>{0.0, 1e-9, 1.0}, -1.0, 1.1, 1e-12)) {
        EXPECT_FALSE(r.multiple) << r.x;
    }

    for (int i = -15; i <= 15; ++i) {
        // 8 (x - r)^3 (2 + x), exact.
        const double r = i / 16.0;
        const std::vector<double> cube = {-r * r * r, 3 * r * r, -3 * r, 1.0};
        std::vector<double> p(5, 0.0);
        for (std::size_t k = 0; k < cube.size(); ++k) {
            p[k] += 16.0 * cube[k];
            p[k + 1] += 8.0 * cube[k];
        }
        for (const double past : {0.0, 1e-6, 1e-3}) {
            const std::vector<PolynomialRoot> found = rootsIn(p, -1.0 - past, 1.0 + past, 1e-12);
            ASSERT_FALSE(found.empty()) << r << " " << past;
            for (const PolynomialRoot& f : found) EXPECT_NEAR(f.x, r, 1e-4) << r << " " << past;
        }
    }
}
