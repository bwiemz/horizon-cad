#pragma once

// Internal to the geometry library: where two surfaces may meet, by subdivision of both boxes
// (exact kernel, stage 4). It gives a place of each branch that closes on itself inside both boxes
// (one that ends does so at a box's edge, found by curve/surface intersection), and the places
// where the surfaces are parallel as they meet.
//
// - A cell is a piece of a surface over a part of its box, with a box that holds it and a cone
//   that holds its normals, exact for a typed surface and from its control net for a NURBS.
// - A pair of cells whose boxes, or whose extents along either's normal, are apart by more than
//   the tolerance does not meet.
// - A pair whose normal cones, each with its opposite, share no direction holds no closed branch
//   (Sederberg and Meyers): along the cross product of the cones' axes the common curve of the
//   two pieces, continued, only goes forward. Its curve is one arc, nearly straight in a small
//   pair, and where it passes through both cells is found by a line and one Newton's search.
// - Every other pair is split, the cell whose normals turn the more.

#include <string>
#include <vector>

#include "March.h"
#include "Side.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// What the subdivision found.
struct Found {
    /// A place on each arc through a pair of cells, by its spots on the two surfaces.
    struct Seed {
        Spot a, b;
    };
    std::vector<Seed> seeds;
};

/// Subdivides both boxes. The branches at the places @p known (poles, apexes) are known. What it
/// could not finish is added to @p problem.
Found subdivide(const Side& a, const Side& b, const std::vector<math::Vec3>& known,
                std::string& problem);

}  // namespace hz::geo::intersect::detail
