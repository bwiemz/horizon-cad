#pragma once

// How much the operations on solids may do on a thread before they give up, and when they are to
// stop: set round them, by what they are run for.

#include <atomic>
#include <cstddef>

namespace hz::model {

/// How much each Boolean run on this thread may do while it lives, in place of the default: for a
/// preview that should give up sooner, and for tests. One past it fails, saying so, rather than
/// going on for an hour. @p work is in no unit of time: about 60 million of it take a second.
class BooleanWorkLimits {
public:
    explicit BooleanWorkLimits(std::size_t work);
    ~BooleanWorkLimits();
    BooleanWorkLimits(const BooleanWorkLimits&) = delete;
    BooleanWorkLimits& operator=(const BooleanWorkLimits&) = delete;

private:
    std::size_t m_saved;
};

/// While it lives, the Booleans run on this thread share one budget of work as well as each having
/// its own: a pattern of 10,000 copies that overlap one another joins them a few at a time, each
/// join well within its limits, and all of them for hours. Past it, a Boolean fails saying the
/// copies are too many to combine. @p work: what they may do together, zero for the default.
/// Within another series, it is that series that counts.
class BooleanSeries {
public:
    explicit BooleanSeries(std::size_t work = 0);
    ~BooleanSeries();
    BooleanSeries(const BooleanSeries&) = delete;
    BooleanSeries& operator=(const BooleanSeries&) = delete;

    /// The work charged to it so far (none within another series).
    [[nodiscard]] std::size_t work() const { return m_work; }

private:
    std::size_t m_work = 0;
    bool m_outermost = false;
};

/// While it lives, each operation run on this thread stops as soon as @p cancelled is set, failing
/// with the reason "cancelled", rather than at its end: a rebuild could run for minutes after the
/// user had moved on, and the window waited for it.
class BooleanCancellation {
public:
    explicit BooleanCancellation(const std::atomic<bool>* cancelled);
    ~BooleanCancellation();
    BooleanCancellation(const BooleanCancellation&) = delete;
    BooleanCancellation& operator=(const BooleanCancellation&) = delete;

    /// Whether what this thread runs for has been cancelled: for work between operations and
    /// around them (copying a pattern's instances) to stop at too.
    [[nodiscard]] static bool requested();

    /// What is set to cancel it, for what takes that itself; null where nothing can.
    [[nodiscard]] static const std::atomic<bool>* flag();

private:
    const std::atomic<bool>* m_saved;
};

}  // namespace hz::model
