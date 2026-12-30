#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

namespace hz::math {

/// Finds which of many intervals of a line a place, or a stretch of it, may lie in: they are kept
/// in evenly spaced bands of the line, each with those that reach into it. Two of them, across one
/// another, find boxes in a plane by whichever takes the fewer looks.
class IntervalBands {
public:
    struct Interval {
        double lo = 0.0;
        double hi = 0.0;
    };

    IntervalBands() = default;

    /// Of @p intervals, all finite, each found by its place among them.
    explicit IntervalBands(const std::vector<Interval>& intervals) {
        if (intervals.empty()) return;
        m_from = std::numeric_limits<double>::infinity();
        double to = -m_from;
        for (const Interval& one : intervals) {
            m_from = std::min(m_from, one.lo);
            to = std::max(to, one.hi);
        }
        std::size_t count = std::clamp<std::size_t>(intervals.size() / 2, 1, kMostBands);
        for (;; count = (count + 1) / 2) {
            m_starts.assign(count + 1, 0);
            m_perLength = static_cast<double>(count) / (to - m_from);
            std::size_t entries = 0;
            for (const Interval& one : intervals) {
                entries += bandAt(one.hi) - bandAt(one.lo) + 1;
            }
            if (entries <= kEntriesEach * intervals.size() || count == 1) break;
        }
        // How many each band has, then where each ends, then each filled from its end down.
        const auto eachOf = [&](const Interval& one, const auto& f) {
            const std::size_t last = bandAt(one.hi);
            for (std::size_t b = bandAt(one.lo); b <= last; ++b) f(m_starts[b]);
        };
        for (const Interval& one : intervals) eachOf(one, [](std::size_t& at) { ++at; });
        std::partial_sum(m_starts.begin(), m_starts.end(), m_starts.begin());
        m_in.resize(m_starts.back());
        for (std::size_t i = intervals.size(); i-- > 0;) {
            eachOf(intervals[i], [&](std::size_t& at) { m_in[--at] = i; });
        }
    }

    bool empty() const { return m_in.empty(); }

    /// How many looks anyIn(@p lo, @p hi) takes at the most.
    std::size_t looksIn(double lo, double hi) const {
        return empty() ? 0 : m_starts[bandAt(hi) + 1] - m_starts[bandAt(lo)];
    }

    /// Calls @p look with every interval that reaches into [@p lo, @p hi], and some beside it,
    /// until it returns true, and returns whether it did. One that is in several bands is looked at
    /// in each of them: of a single place, once.
    template <class Look>
    bool anyIn(double lo, double hi, const Look& look) const {
        if (empty()) return false;
        const std::size_t end = m_starts[bandAt(hi) + 1];
        for (std::size_t at = m_starts[bandAt(lo)]; at < end; ++at) {
            if (look(m_in[at])) return true;
        }
        return false;
    }

private:
    /// The most bands, and how many entries for each interval there may be before there are fewer
    /// of them (long ones reach into many).
    static constexpr std::size_t kMostBands = 1024;
    static constexpr std::size_t kEntriesEach = 16;

    /// The band @p at is in: monotone, whatever the rounding, and past the ends the end one.
    std::size_t bandAt(double at) const {
        const double f = std::floor((at - m_from) * m_perLength);
        const auto last = static_cast<double>(m_starts.size() - 2);
        return f > 0.0 ? static_cast<std::size_t>(std::min(f, last)) : 0;
    }

    double m_from = 0.0;
    double m_perLength = 0.0;
    std::vector<std::size_t> m_starts;  ///< band b's are m_in[m_starts[b]] to m_in[m_starts[b + 1]]
    std::vector<std::size_t> m_in;
};

}  // namespace hz::math
