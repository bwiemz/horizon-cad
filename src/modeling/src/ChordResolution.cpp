#include "horizon/modeling/ChordResolution.h"

#include <algorithm>
#include <cmath>

#include "horizon/math/Constants.h"

namespace hz::model {

int ChordResolution::forTolerance(double radius, double tolerance) {
    if (!(radius > 0.0) || !(tolerance > 0.0)) return kUsual;
    const double ratio = 1.0 - tolerance / radius;
    if (ratio <= -1.0) return 3;  // more than the diameter: any polygon will do
    const double n = math::kPi / std::acos(std::min(1.0, ratio));
    // A tolerance too fine to tell from nothing at this radius (ratio rounds to 1) makes n
    // infinite, which as an int was the least count, not the most.
    if (!(n < 4096.0)) return 4096;
    return std::clamp(static_cast<int>(std::ceil(n)), 3, 4096);
}

int ChordResolution::stepsFor(double radius, double sweep) const {
    const int perTurn =
        chordTolerance > 0.0 ? forTolerance(radius, chordTolerance) : segmentsPerTurn;
    const double steps = sweep / math::kTwoPi * static_cast<double>(std::max(perTurn, 3));
    return std::max(1, static_cast<int>(std::ceil(steps - 1e-9)));
}

}  // namespace hz::model
