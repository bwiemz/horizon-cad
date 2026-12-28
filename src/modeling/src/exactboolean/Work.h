#pragma once

// How much an exact Boolean may do before it gives up, and when it is to stop.

#include <cstddef>
#include <memory>

#include "horizon/geometry/intersect/Intersect.h"

namespace hz::model::exact {

/// The work of an exact Boolean, counted in the unit of the faceted one's limits
/// (BooleanWorkLimits): about as many corners of polygons are tested against a plane in the time.
inline constexpr std::size_t kWorkPerFace = 10'000;   ///< laid out, divided, built and checked
inline constexpr std::size_t kWorkPerPair = 2'000;    ///< of faces or edges that may meet
inline constexpr std::size_t kWorkPerBranch = 5'000;  ///< a curve that two faces cross in
inline constexpr std::size_t kWorkPerFit = 100'000;   ///< one of no closed form

/// Holds the work done on this thread while it lives to what one Boolean of solids of @p faces
/// faces in all may do, and to what is left of the series it is part of (BooleanSeries), which it
/// is charged to.
class WorkScope {
public:
    explicit WorkScope(std::size_t faces);
    ~WorkScope();
    WorkScope(const WorkScope&) = delete;
    WorkScope& operator=(const WorkScope&) = delete;

private:
    std::size_t* series_ = nullptr;
    std::size_t savedWork_, savedLimit_;
    bool savedOfSeries_;
};

/// Counts @p work more. Throws a Refusal past the limit, and once the operation is cancelled
/// (BooleanCancellation), which combine() knows is none.
void charge(std::size_t work);

/// Counts @p work in workSoFar() alone, and in its unit: of what has a limit of its own.
void tally(std::size_t work);

/// Throws a Refusal once the operation is cancelled, for loops that count nothing.
void stopIfCancelled();

/// Where @p a and @p b meet over their boxes (geo::intersect::intersect), for an operation: stopped
/// with it, with the problem "cancelled", and its steps counted (workSoFar()). They are held to no
/// limit here, for it has its own.
geo::intersect::SurfaceIntersection surfacesMeet(const std::shared_ptr<const geo::Surface>& a,
                                                 const geo::intersect::UvBox& boxA,
                                                 const std::shared_ptr<const geo::Surface>& b,
                                                 const geo::intersect::UvBox& boxB,
                                                 const math::ModelTolerance& tolerance);

/// All that has been done on this thread, by every operation on it: what one took is how much more
/// it is after it, in places on B-splines evaluated (geo::splineEvaluations()), which most of the
/// time goes on, or what takes as long. Within a factor of two of the time it took (a million is
/// about a sixth of a second), and about the same everywhere.
std::size_t workSoFar();

}  // namespace hz::model::exact
