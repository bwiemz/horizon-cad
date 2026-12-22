#pragma once

// Internal to the geometry library: where two surfaces are parallel as they meet, or nearly do
// (exact kernel, stage 4).
//
// Two pieces whose normals stay near one direction are two graphs over one plane. Their separation
// h, the second's height over the first along the first's normal, has the gradient
// n_B - (n_B . n_A) n_A (over -n_B . n_A) and at a critical point the Hessian II_B - II_A, the
// second fundamental forms on one normal. Where the Hessian varies over the piece by less than
// half its smaller eigenvalue the gradient is one to one, so the piece holds one critical point at
// most, and what the surfaces do there is what the Hessian says:
// - definite, its extremum within the tolerance: the surfaces touch at a point (the touching rule:
//   one that passes through the other by no more and comes back touches it);
// - definite, its extremum past the tolerance: one small closed branch around it, or none;
// - indefinite, the separation zero to rounding: two branches cross there, along the two
//   directions the Hessian vanishes in;
// - indefinite otherwise: two branches pass on either side of it.

#include <array>
#include <vector>

#include "Side.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A piece of a surface, as the subdivision has it.
struct Piece {
    UvBox box;
    Spot middle;
    double size = 0.0;
};

/// What two flat pieces hold.
struct Critical {
    enum class Kind {
        Unknown,   ///< the Hessian varies too much, or vanishes in a direction
        None,      ///< no critical point near
        Apart,     ///< an extremum the surfaces do not reach one another at: they do not meet
        Touching,  ///< the surfaces touch at the point
        Crossing,  ///< branches cross at the point
        Beside     ///< branches pass near the point, at the seeds
    };
    Kind kind = Kind::Unknown;
    Spot a, b;     ///< the point's places on the two surfaces
    math::Vec3 p;  ///< midway between them
    double separation = 0.0;
    double least = 0.0;           ///< the Hessian's smaller eigenvalue, its size
    std::vector<math::Vec3> out;  ///< the directions the branches leave it by, or lie in from it
    std::vector<double> at;       ///< how far along each a branch passes; 0 where they cross
};

/// The critical point of the separation of two pieces nearly parallel to one another.
class Contacts {
public:
    /// @p size is the largest coordinate of the two boxes' surfaces.
    Contacts(const Side& a, const Side& b, double size) : a_(a), b_(b), size_(size) {}
    Critical find(const Piece& a, const Piece& b) const;

private:
    /// The separation at a place of A, and its derivatives in the basis @c e.
    struct Height {
        Spot a, b;
        double h = 0.0;
        double off = 0.0;  ///< how far B's place stands from A's normal
        math::Vec2 g;
        double xx = 0.0, xy = 0.0, yy = 0.0;
        std::array<math::Vec3, 2> e;
        bool good = false;
    };
    Height heightAt(const Spot& a, const Spot& near, const math::Vec3& ex) const;
    static Spot land(const Side& s, Spot from, const math::Vec3& p);

    const Side& a_;
    const Side& b_;
    double size_;
};

}  // namespace hz::geo::intersect::detail
