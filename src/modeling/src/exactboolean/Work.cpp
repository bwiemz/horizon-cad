#include "Work.h"

#include <algorithm>
#include <atomic>
#include <limits>

#include "Places.h"
#include "horizon/geometry/Evaluations.h"
#include "horizon/modeling/BooleanWork.h"

namespace hz::model {

namespace {

/// What is set on this thread: zero where it is the default, null where there is none.
struct Allowed {
    std::size_t work = 0;                          ///< BooleanWorkLimits
    std::size_t* seriesWork = nullptr;             ///< BooleanSeries: what it has come to
    std::size_t seriesLimit = 0;                   ///< and may
    const std::atomic<bool>* cancelled = nullptr;  ///< BooleanCancellation
};
thread_local Allowed t_allowed;

}  // namespace

BooleanWorkLimits::BooleanWorkLimits(std::size_t work) : m_saved(t_allowed.work) {
    if (work != 0) t_allowed.work = work;
}

BooleanWorkLimits::~BooleanWorkLimits() {
    t_allowed.work = m_saved;
}

BooleanSeries::BooleanSeries(std::size_t work) {
    if (t_allowed.seriesWork != nullptr) return;  // the outer series counts
    m_outermost = true;
    t_allowed.seriesWork = &m_work;
    t_allowed.seriesLimit = work;
}

BooleanSeries::~BooleanSeries() {
    if (!m_outermost) return;
    t_allowed.seriesWork = nullptr;
    t_allowed.seriesLimit = 0;
}

BooleanCancellation::BooleanCancellation(const std::atomic<bool>* cancelled)
    : m_saved(t_allowed.cancelled) {
    t_allowed.cancelled = cancelled;
}

BooleanCancellation::~BooleanCancellation() {
    t_allowed.cancelled = m_saved;
}

const std::atomic<bool>* BooleanCancellation::flag() {
    return t_allowed.cancelled;
}

bool BooleanCancellation::requested() {
    const std::atomic<bool>* cancelled = flag();
    return cancelled != nullptr && cancelled->load(std::memory_order_relaxed);
}

namespace exact {

namespace {

/// How much one operation may do, at least: a minute or two of work.
constexpr std::size_t kLimit = 4'000'000'000;
/// And those of one series together: a few minutes.
constexpr std::size_t kSeriesLimit = 2 * kLimit;
/// What solids of so many faces take where each meets a few of the other's, several times over.
constexpr std::size_t kLimitPerFace = 40 * kWorkPerFace;

/// What is charged against the limits is that many times what it comes to in workSoFar(), where the
/// B-splines it takes are counted by themselves.
constexpr std::size_t kChargedPerDone = 10;
/// A step of where two surfaces meet (surfacesMeet()), in the unit of workSoFar().
constexpr std::size_t kWorkPerStep = 13;

struct Work {
    std::size_t done = 0;
    std::size_t limit = std::numeric_limits<std::size_t>::max();
    bool ofSeries = false;  ///< the limit is what the series has left
};
thread_local Work t_work;
thread_local std::size_t t_soFar = 0;

}  // namespace

WorkScope::WorkScope(std::size_t faces)
    : savedWork_(t_work.done), savedLimit_(t_work.limit), savedOfSeries_(t_work.ofSeries) {
    const Allowed& set = t_allowed;
    const std::size_t own = set.work != 0 ? set.work : std::max(kLimit, kLimitPerFace * faces);
    std::size_t left = own;
    if (set.seriesWork != nullptr) {
        series_ = set.seriesWork;
        const std::size_t cap = set.seriesLimit != 0
                                    ? set.seriesLimit
                                    : std::max(kSeriesLimit, 2 * kLimitPerFace * faces);
        left = cap - std::min(cap, *series_);
    }
    t_work = {kWorkPerFace * faces, std::min(own, left), left < own};
    t_soFar += t_work.done / kChargedPerDone;
}

WorkScope::~WorkScope() {
    if (series_ != nullptr) *series_ += t_work.done;
    t_work = {savedWork_, savedLimit_, savedOfSeries_};
}

void charge(std::size_t work) {
    stopIfCancelled();
    t_work.done += work;
    t_soFar += work / kChargedPerDone;
    if (t_work.done <= t_work.limit) return;
    throw Refusal{t_work.ofSeries ? "combining them all would take far longer than any part needs"
                                  : "combining them would take far longer than any part needs"};
}

void tally(std::size_t work) {
    t_soFar += work;
}

void stopIfCancelled() {
    if (BooleanCancellation::requested()) throw Refusal{"cancelled"};
}

geo::intersect::SurfaceIntersection surfacesMeet(const std::shared_ptr<const geo::Surface>& a,
                                                 const geo::intersect::UvBox& boxA,
                                                 const std::shared_ptr<const geo::Surface>& b,
                                                 const geo::intersect::UvBox& boxB,
                                                 const math::ModelTolerance& tolerance) {
    geo::intersect::Options options;
    options.cancelled = BooleanCancellation::flag();
    auto met = geo::intersect::intersect(a, boxA, b, boxB, tolerance, options);
    tally(kWorkPerStep * met.steps);
    return met;
}

std::size_t workSoFar() {
    return t_soFar + geo::splineEvaluations();
}

}  // namespace exact
}  // namespace hz::model
