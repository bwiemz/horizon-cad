#pragma once

#include <cstddef>

namespace hz::geo {

/// How many times a place on a B-spline has been evaluated on this thread, all told: once for a
/// curve, twice for a surface. What is done with B-splines takes about as long as this grows by
/// meanwhile, and that is the same on every machine: for a search that is to stop after so much.
std::size_t splineEvaluations();

}  // namespace hz::geo
