#pragma once

// Internal to the geometry library: one of the two surfaces of a surface/surface intersection, as
// the general path (exact kernel, stage 4) meets it: its points with their derivatives, normals and
// curvatures, a parameter followed from one point to the next, and the lines of its parameters a
// branch must stop at.

#include <cmath>
#include <memory>
#include <vector>

#include "CurveSurface.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A place on a surface.
struct Spot {
    math::Vec2 uv;
    SurfaceDerivatives d;
    math::Vec3 n;  ///< the unit normal, along du x dv; zero where there is none (a cone's apex)
};

/// A line of one parameter a branch is stopped or marked at.
struct Edge {
    enum class Kind {
        Box,   ///< the box's edge: the branch ends
        Seam,  ///< the box's edge where the box is a whole period: it goes on at the other end
        Knot   ///< an interior knot of a NURBS surface: a derivative may jump there
    };
    bool alongV = false;  ///< u is fixed on it (it runs along v), otherwise v
    double value = 0.0;
    /// Which side is out of the box: +1 past the value, -1 before it; 0 for a knot.
    int out = 0;
    Kind kind = Kind::Box;
};

/// A place where a surface's u means nothing (a sphere's pole, a cone's apex, a NURBS surface's
/// edge that is one point): every branch through it is parted there.
struct Pole {
    math::Vec3 point;
    /// The edge of the parameters it is: v fixed at @c value over all of u where not @c alongV.
    bool alongV = false;
    double value = 0.0;
    /// Whether the surface is smooth there (a sphere's pole; not an apex).
    bool smooth = false;
};

class Side {
public:
    Side(std::shared_ptr<const Surface> s, const UvBox& box, double tol);

    const Surface& surface() const { return *s_; }
    const std::shared_ptr<const Surface>& shared() const { return s_; }
    const UvBox& box() const { return box_; }
    const Placer& placer() const { return placer_; }
    double tolerance() const { return tol_; }

    /// The surface at @p uv. A NURBS surface is continued past the ends of its domain (where it
    /// does not close) by its end spans' own polynomials (NurbsSurface::continued; by its
    /// second-order expansion there where it has none), so that a search near its edge is not
    /// stopped by it, and two parts of one surface side by side are seen to be one. @p towards,
    /// where a component is not zero, takes the derivatives of the side of a knot at @p uv it
    /// points to.
    Spot at(const math::Vec2& uv, const math::Vec2& towards = {0.0, 0.0}) const;
    /// The point at @p uv, continued as at() continues it.
    math::Vec3 point(const math::Vec2& uv) const;
    /// Whether @p uv is past the end of a NURBS surface, where only the continued one is.
    bool pastEnd(const math::Vec2& uv) const;

    /// The parameters of the surface's place nearest @p to, followed from the nearby @p from: exact
    /// on a typed surface (in the period of @p from's), one Gauss-Newton step on a NURBS.
    math::Vec2 follow(const Spot& from, const math::Vec3& to) const;
    /// The parameters of the point of the surface nearest @p p, exactly, from the start @p near.
    math::Vec2 foot(const math::Vec3& p, const math::Vec2& near) const;

    /// The rates of u and v along the tangent vector @p t; u's is NaN at a pole.
    math::Vec2 rates(const Spot& at, const math::Vec3& t) const;
    /// The second fundamental form: n . C'' of a curve on the surface, as a bilinear form of its
    /// tangents.
    double bend(const Spot& at, const math::Vec3& s, const math::Vec3& t) const;

    /// @p uv moved by whole periods to be nearest @p near.
    math::Vec2 bring(math::Vec2 uv, const math::Vec2& near) const;

    /// The lines a branch is stopped at.
    const std::vector<Edge>& edges() const { return edges_; }
    /// Whether the surface is bent along the line where u (or, where not @p alongV, v) is
    /// @p value: a branch turns there.
    bool bentAlong(bool alongV, double value) const;
    /// Whether it is bent along a line between @p box and the place @p uv, which is out of it.
    bool bentBetween(const UvBox& box, const math::Vec2& uv) const;
    /// The places the box's u means nothing at.
    const std::vector<Pole>& poles() const { return poles_; }
    /// The margin of a parameter at a place: what moves its point by the tolerance.
    double margin(const Spot& at, bool alongV) const;
    /// Whether @p uv is in the box, to the margins at @p at.
    bool inside(const Spot& at) const;

private:
    /// The curvature of a NURBS by its derivatives.
    double bendOf(const Spot& at, const math::Vec3& s, const math::Vec3& t) const;
    /// The normal at a place where all of u (@p collapsedU), or all of v, is one point.
    math::Vec3 normalAtPole(double u, double v, bool collapsedU) const;
    void findEdges();
    void findPoles();
    void findBends();

    std::shared_ptr<const Surface> s_;
    UvBox box_;
    double tol_;
    Placer placer_;
    bool nurbs_ = false;
    Interval domainU_, domainV_;
    std::vector<Edge> edges_;
    std::vector<Edge> bends_;  ///< the knots and seams the surface is bent along
    std::vector<Pole> poles_;
};

/// The direction the surface leaves its pole by at the fraction @p f of the way round it (away from
/// the pole on the side of larger parameters), and the parameters there.
math::Vec3 outward(const Side& s, const Pole& p, double f, math::Vec2& uv);

/// The parameters @p uv a curve leaves the place @p at by along @p out: those of the place, but at
/// a pole the u of the line it leaves along. False at a pole where no line of the box leaves so.
bool leaving(const Side& s, const Spot& at, const math::Vec3& out, math::Vec2& uv);

/// The places round a pole a function of the direction is looked at in.
inline constexpr int kRoundPole = 72;
/// A direction's sine no larger than this is zero as it is.
inline constexpr double kAtRoot = 1e-13;

/// Calls @p found at every root of @p value round a pole.
template <typename Value, typename FoundAt>
void roundPole(const Value& value, const FoundAt& found) {
    double f0 = 0.0;
    double g0 = value(f0);
    if (std::abs(g0) <= kAtRoot) found(f0);
    for (int i = 1; i <= kRoundPole; ++i) {
        const double f1 = static_cast<double>(i) / kRoundPole;
        const double g1 = value(f1);
        if (std::abs(g1) <= kAtRoot) {
            found(f1);
        } else if (std::abs(g0) > kAtRoot && (g0 < 0.0) != (g1 < 0.0)) {
            double lo = f0;
            double hi = f1;
            const bool below = g0 < 0.0;
            for (int k = 0; k < 60; ++k) {
                const double mid = 0.5 * (lo + hi);
                if (mid <= lo || mid >= hi) break;
                ((value(mid) < 0.0) == below ? lo : hi) = mid;
            }
            found(0.5 * (lo + hi));
        }
        f0 = f1;
        g0 = g1;
    }
}

}  // namespace hz::geo::intersect::detail
