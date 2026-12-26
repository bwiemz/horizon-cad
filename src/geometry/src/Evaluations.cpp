#include "horizon/geometry/Evaluations.h"

#include "NurbsKnots.h"

namespace hz::geo {

std::size_t splineEvaluations() {
    return detail::t_spansFound;
}

}  // namespace hz::geo
