#pragma once

// How long something takes, against what it may: for the tests of budgets, which are run by hand in
// a Release build on an idle machine.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace hz::bench {

/// How long @p work takes, in milliseconds: the median of @p runs.
inline double milliseconds(const std::function<void()>& work, int runs = 9) {
    std::vector<double> took;
    for (int i = 0; i < runs; ++i) {
        const auto start = std::chrono::steady_clock::now();
        work();
        const std::chrono::duration<double, std::milli> one =
            std::chrono::steady_clock::now() - start;
        took.push_back(one.count());
    }
    std::sort(took.begin(), took.end());
    return took[took.size() / 2];
}

inline void expectWithin(const std::string& name, double took, double budget) {
    std::printf("%-52s %8.2f ms   budget %4.0f\n", name.c_str(), took, budget);
    EXPECT_LE(took, budget) << name;
}

}  // namespace hz::bench
