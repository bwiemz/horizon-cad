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
// - A pair of nearly parallel cells whose separation has one critical point at most, near them, is
//   what that point is, and one whose separation is a valley what that is (Singular.h,
//   Touching.h). One without a critical point holds one arc, as above.
// - Every other pair is split, the cell whose normals turn the more.

#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "March.h"
#include "Side.h"
#include "Singular.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A place, or a stretch from one to another, whose branches are known or which has none: what lies
/// within @c radius of it is its own.
struct Known {
    math::Vec3 p, q;
    double radius = 0.0;
    double distance(const math::Vec3& x) const;
};

/// What the subdivision found.
struct Found {
    /// A place on each arc through a pair of cells, by its spots on the two surfaces.
    struct Seed {
        Spot a, b;
    };
    std::vector<Seed> seeds;
    /// The points where the surfaces touch, and those where branches cross.
    std::vector<Critical> points;
    /// The curves the surfaces touch along; their start and end points are among @c points.
    std::vector<Trace> touching;
    /// Whether the surfaces coincide somewhere, with places of that inside both boxes.
    bool same = false;
    std::vector<Critical> shared;
    /// The pairs of cells that are one surface as far as both go: no branch crosses there.
    std::vector<std::pair<UvBox, UvBox>> one;
    /// The places that branches pass by on either side, or go round, and nearer than that none.
    std::vector<Known> between;
};

/// The radius of a pole, an apex or a crossing, in tolerances.
inline constexpr double kBeside = 8.0;
/// A touching's region, where the surfaces are within the tolerance of one another on either side,
/// is this much of what its Hessian says.
inline constexpr double kRegion = 1.2;
/// Whether @p p is beside one of @p known.
bool beside(const std::vector<Known>& known, const math::Vec3& p);

/// Subdivides both boxes. The branches at the places @p known (poles, apexes) are known; the points
/// found are added to them. @p tracer follows the valleys' spines. What it could not finish is
/// added to @p problem. It stops where the surfaces coincide at a place
/// @p partly says is of a region that is not bounded by the boxes.
Found subdivide(const Side& a, const Side& b, Tracer& tracer, std::vector<Known>& known,
                const std::function<bool()>& partly, std::string& problem);

}  // namespace hz::geo::intersect::detail
