#include "Places.h"

#include <algorithm>
#include <cstddef>

#include "horizon/math/BoundingBox.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec3;

namespace {

/// How far past the distance it has to reach a vertex's tolerance is set, in resolutions.
constexpr double kMargin = 1e-3;

}  // namespace

Places::Places(std::vector<SharedVertex>& vertices, const Operand& a, const Operand& b,
               const math::ModelTolerance& tolerance)
    : vertices_(vertices),
      tolerance_(tolerance),
      growth_(topo::exactExtent(std::vector<const topo::Solid*>{a.solid, b.solid})) {
    for (std::size_t v = 0; v < vertices_.size(); ++v) index(static_cast<int>(v));
}

void Places::index(int v) {
    const SharedVertex& vertex = vertices_[static_cast<std::size_t>(v)];
    BoundingBox box;
    box.expand(vertex.point);
    tree_.insert(v, box);
    widest_ = std::max(widest_, vertex.tolerance);
}

int Places::add(const Vec3& point, double tolerance) {
    if (!isFinite(point)) throw Refusal{"a place where they meet is not finite"};
    const int made = static_cast<int>(vertices_.size());
    vertices_.push_back({point, tolerance});
    index(made);
    return made;
}

int Places::near(const Vec3& point, double own) const {
    BoundingBox box;
    box.expand(point);
    int nearest = -1;
    double least = 0.0;
    for (const int v : tree_.query(grown(box, reachOf(tolerance_, own, widest_)))) {
        const SharedVertex& vertex = vertices_[static_cast<std::size_t>(v)];
        const double distance = (vertex.point - point).length();
        if (distance > reachOf(tolerance_, own, vertex.tolerance)) continue;
        if (nearest < 0 || distance < least || (distance == least && v < nearest)) {
            nearest = v;
            least = distance;
        }
    }
    return nearest;
}

void Places::grow(int v, double distance) {
    SharedVertex& vertex = vertices_[static_cast<std::size_t>(v)];
    if (distance <= vertex.tolerance) return;
    if (!(distance <= tolerance_.linear) && !(distance <= growth_.limit)) {  // nor is a NaN near
        throw Refusal{"what meets near " + placeOf(vertex.point) +
                      " stands too far apart to be one corner"};
    }
    vertex.tolerance = distance;
    if (distance > tolerance_.linear) {
        // What it grew for is within it by more than rounding: the same distance may be measured
        // again, and comes out the other side of it on one machine and not on another.
        const double past = std::min(distance + kMargin * tolerance_.linear, growth_.limit);
        vertex.tolerance = std::max(distance, past);
    }
    widest_ = std::max(widest_, vertex.tolerance);
}

}  // namespace hz::model::exact
