#pragma once

// Internal to the geometry library: where two surfaces are parallel as they meet, or nearly do
// (exact kernel, stage 4).
//
// Two pieces whose normals stay near one direction have the separation h, the second's height over
// the first along the first's normal. Its gradient is n_B - (n_B . n_A) n_A (over -n_B . n_A), and
// at a critical point where they meet its Hessian is II_B - II_A, the second fundamental forms on
// one normal (Singular.cpp has it where they stand apart). Where the Hessian varies over the piece
// by less than half its smaller eigenvalue the gradient is one to one, so the piece holds one
// critical point at most, and what the surfaces do there is what the Hessian says:
// - definite, its extremum within the tolerance: the surfaces touch at a point (the touching rule:
//   one that passes through the other by no more and comes back touches it);
// - definite, its extremum past the tolerance: one small closed branch around it, or none;
// - indefinite, the separation zero to rounding: two branches cross there, along the two
//   directions the Hessian vanishes in;
// - indefinite otherwise: two branches pass on either side of it.
// Three things more a pair may show:
// - the gradient is farther from zero than the Hessian can bring it over the piece: there is no
//   critical point, and one arc at most, as in a pair whose normals share no direction;
// - only one of the Hessian's eigenvalues is held: the separation has one extremum across that
//   eigenvector everywhere on the piece, and those make a curve, the spine of a valley, which says
//   what the surfaces do (Touching.h);
// - the separation is within the tolerance all over the piece: the surfaces coincide there.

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
        Beside,    ///< branches pass near the point, at the seeds
        Clear,     ///< no critical point: one arc, turning by @c turn at most
        Valley,    ///< one extremum across @c out[0] everywhere, @c out[1] the way along them
        Same       ///< the surfaces coincide over the pair
    };
    Kind kind = Kind::Unknown;
    Spot a, b;     ///< the point's places on the two surfaces
    math::Vec3 p;  ///< midway between them
    double separation = 0.0;
    double least = 0.0;           ///< the Hessian's smaller eigenvalue, its size
    std::vector<math::Vec3> out;  ///< the directions the branches leave it by, or lie in from it
    std::vector<double> at;       ///< how far along each a branch passes; 0 where they cross
    double turn = 0.0;
    bool shared = false;  ///< of Same: a and b are a place inside both boxes
    /// Of Crossing: branches end here, and are not to be started from here: where two turn into one
    /// too sharply to follow, or leave the end of a curve the surfaces touch along.
    bool ends = false;
    /// Of Crossing: two branches leave it each way nearly as one, and part by their bends alone.
    /// They are followed to it, from where they are apart, and counted.
    bool together = false;
    double reach = 0.0;  ///< how far a branch that ends here may pass from the surfaces
};

/// A place of a valley's spine: where the separation is least across the valley.
struct Ridge {
    Spot a, b;
    math::Vec3 p;              ///< midway between them
    math::Vec3 across, along;  ///< unit eigenvectors of the Hessian, the second along the spine
    double h = 0.0;            ///< the separation, B's height over A
    double slope = 0.0;        ///< its rate along @c along
    double most = 0.0;         ///< the eigenvalues
    double least = 0.0;
};

/// The critical point of the separation of two pieces nearly parallel to one another.
class Contacts {
public:
    /// @p size is the largest coordinate of the two boxes' surfaces.
    Contacts(const Side& a, const Side& b, double size) : a_(&a), b_(&b), size_(size) {}
    Critical find(const Piece& a, const Piece& b) const;
    /// The spine's place in the plane through @p through square to @p along, by Newton's method
    /// from the spots @p a and @p b near it; false where it finds none.
    bool ridge(const Spot& a, const Spot& b, const math::Vec3& through, const math::Vec3& along,
               Ridge& out) const;
    /// The same, the valley's own way at the spots taken.
    bool ridgeNear(const Spot& a, const Spot& b, Ridge& out) const;
    /// How far to either side of a touching curve, at its place @p r, the surfaces are within the
    /// tolerance of one another: by its curvature, or, where that says farther than @p most, by
    /// measuring.
    double reachAside(const Ridge& r, double most) const;
    /// What the surfaces do at the critical point next to @p r on its spine: Unknown where there
    /// is none within @p reach.
    Critical onSpine(const Ridge& r, double reach) const;
    /// Whether the branches to either side of the spine cannot be told apart at its place @p r, nor
    /// turn into one there: past it the surfaces pass through one another.
    bool together(const Ridge& r) const;
    /// The crossing at such a place, of two branches that run along the spine.
    Critical crossingAt(const Ridge& r) const;
    /// The separation's curvature across @p along, a direction the surfaces touch along, at a
    /// place. Not a number where there is none.
    double bendAcross(const Spot& a, const Spot& b, const math::Vec3& along) const;
    /// The crossing at a place where that curvature passes zero, the surfaces changing sides: a
    /// branch runs through it, its two ways found from the curvature @p step to each side.
    Critical changingSides(const Spot& a, const Spot& b, const math::Vec3& along,
                           double step) const;
    /// Whether a separation is within the tolerance.
    bool within(double h) const;

private:
    /// The separation at a place of A, and its derivatives in the basis @c e.
    struct Height {
        Spot a, b;
        double h = 0.0;
        double off = 0.0;  ///< how far B's place stands from A's normal
        math::Vec2 g;
        double xx = 0.0, xy = 0.0, yy = 0.0;
        double bends =
            0.0;  ///< the size of the two surfaces' curvatures these are the difference of
        std::array<math::Vec3, 2> e;
        bool good = false;
    };
    struct Axes {
        double most = 0.0, least = 0.0;  ///< across the spine, and along it
        math::Vec3 across, along;
    };
    Height heightAt(const Spot& a, const Spot& near, const math::Vec3& ex) const;
    static Spot land(const Side& s, Spot from, const math::Vec3& p);
    Critical classify(const Height& x, double reach) const;
    /// How far apart the surfaces may be where two branches of a separation this curved cross.
    double neck(double curvature) const;
    /// The Hessian's eigenvalues and vectors at a place of a spine that runs along @p along nearly:
    /// @c y the vector along it. False where neither runs near it.
    bool axesAt(const Height& x, const math::Vec3& along, Axes& out) const;
    bool coincident(const Piece& a, const Piece& b, Critical& out) const;

    const Side* a_;
    const Side* b_;
    double size_;
};

}  // namespace hz::geo::intersect::detail
