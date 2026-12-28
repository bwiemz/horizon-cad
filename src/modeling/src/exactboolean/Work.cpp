#include "Work.h"

#include <algorithm>
#include <limits>

#include "../MeshCsg.h"
#include "Places.h"
#include "horizon/geometry/Evaluations.h"
#include "horizon/modeling/BooleanOp.h"

namespace hz::model::exact {

namespace {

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
    const CsgLimits& set = csgLimitsOnThisThread();
    const std::size_t own =
        set.work != 0 ? set.work : std::max(kCsgWorkLimit, kLimitPerFace * faces);
    std::size_t left = own;
    if (set.seriesWork != nullptr) {
        series_ = set.seriesWork;
        const std::size_t cap = set.seriesLimit != 0
                                    ? set.seriesLimit
                                    : std::max(kCsgSeriesWorkLimit, 2 * kLimitPerFace * faces);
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

}  // namespace hz::model::exact
