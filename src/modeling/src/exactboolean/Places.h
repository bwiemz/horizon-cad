#pragma once

// The shared vertices of a Boolean while they are gathered: one for each place, however many pairs
// of entities find it.

#include <string>
#include <vector>

#include "Operand.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model::exact {

/// One place, whatever meets there.
struct SharedVertex {
    math::Vec3 point;
    /// The farthest it stands from an edge or a face it is on, and no less than the tolerance of
    /// any corner it stands for. At or below the model's resolution, that is what holds.
    double tolerance = 0.0;
};

/// Thrown inside a step of the Boolean with what stopped it; the step's function catches it and
/// returns it as its problem.
struct Refusal {
    std::string why;
};

/// The vertices of @c vertices, found by where they are.
class Places {
public:
    /// Over @p vertices, which it adds to, for the solids @p a and @p b.
    Places(std::vector<SharedVertex>& vertices, const Operand& a, const Operand& b,
           const math::ModelTolerance& tolerance);

    /// A new vertex at @p point. Refused where that is not finite.
    int add(const math::Vec3& point, double tolerance);

    /// The vertex nearest @p point within reachOf() of it, @p own being the tolerance of what is
    /// there; -1 where there is none.
    int near(const math::Vec3& point, double own) const;

    /// Makes vertex @p v's tolerance at least @p distance. Refused past what a solid's may grow to
    /// (topo::ToleranceGrowth).
    void grow(int v, double distance);

private:
    void index(int v);

    std::vector<SharedVertex>& vertices_;
    math::ModelTolerance tolerance_;
    topo::ToleranceGrowth growth_;
    math::RTree<int> tree_;
    double widest_ = 0.0;  ///< the largest of their tolerances
};

}  // namespace hz::model::exact
