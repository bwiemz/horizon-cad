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
        // The coefficients are rounded to a double: a root moves by that rounding over |p'|.
        EXPECT_NEAR(roots[i].x, expected[i], 1e-11 * std::max(1.0, expected[i])) << i;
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
