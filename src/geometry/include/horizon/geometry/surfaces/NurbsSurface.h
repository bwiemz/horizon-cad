#pragma once

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

class NurbsCurve;

/// Result of surface tessellation: triangle mesh with positions and normals.
struct TessellationResult {
    std::vector<float> positions;   ///< 3 floats per vertex (x, y, z).
    std::vector<float> normals;     ///< 3 floats per vertex (nx, ny, nz).
    std::vector<uint32_t> indices;  ///< Triangle list (3 indices per triangle).
};

/// A point of a surface with its first partial derivatives.
struct SurfacePoint {
    math::Vec3 point;
    math::Vec3 du;  ///< dS/du
    math::Vec3 dv;  ///< dS/dv
};

/// Non-uniform rational B-spline (NURBS) tensor-product surface.
///
/// Stores a 2D grid of control points with per-point weights, knot vectors in
/// U and V directions, and polynomial degrees in U and V.  Evaluation uses a
/// two-pass De Boor algorithm: evaluate each row in V, then combine the results
/// in U.
///
/// It is a Surface too, of kind Nurbs. Its parameters are its knot domain
/// (uRange() is [uMin(), uMax()]), and it is periodic in a direction where it
/// closes on itself (closedU(), closedV()).
class NurbsSurface : public Surface {
public:
    /// Construct a NURBS surface.
    /// @param controlPoints  2D grid [row_u][col_v] of control points.
    /// @param weights        2D grid of weights matching the control point layout.
    /// @param knotsU         Knot vector in the U direction (length = numU + degreeU + 1).
    /// @param knotsV         Knot vector in the V direction (length = numV + degreeV + 1).
    /// @param degreeU        Polynomial degree in U.
    /// @param degreeV        Polynomial degree in V.
    NurbsSurface(std::vector<std::vector<math::Vec3>> controlPoints,
                 std::vector<std::vector<double>> weights, std::vector<double> knotsU,
                 std::vector<double> knotsV, int degreeU, int degreeV);

    // -- Accessors -----------------------------------------------------------

    int degreeU() const;
    int degreeV() const;
    int controlPointCountU() const;
    int controlPointCountV() const;

    const std::vector<std::vector<math::Vec3>>& controlPoints() const;
    const std::vector<std::vector<double>>& weights() const;
    const std::vector<double>& knotsU() const;
    const std::vector<double>& knotsV() const;

    /// Start of the parameter domain in U: knotsU[degreeU].
    double uMin() const;

    /// End of the parameter domain in U: knotsU[numU].
    double uMax() const;

    /// Start of the parameter domain in V: knotsV[degreeV].
    double vMin() const;

    /// End of the parameter domain in V: knotsV[numV].
    double vMax() const;

    // -- Evaluation ----------------------------------------------------------

    /// Evaluate the surface at parameters (u, v) using tensor-product De Boor. Along a
    /// direction that closes (periodicU, periodicV) a parameter past either end is taken a
    /// period back, round the seam, as a periodic Surface's are; along one that does not, it
    /// is clamped to the domain.
    math::Vec3 evaluate(double u, double v) const override;

    // -- Derivatives & Normal (Task 2) ----------------------------------------

    /// Partial derivative with respect to U at (u, v): evaluateWithDerivatives'.
    math::Vec3 derivativeU(double u, double v) const;

    /// Partial derivative with respect to V at (u, v): evaluateWithDerivatives'.
    math::Vec3 derivativeV(double u, double v) const;

    /// Unit surface normal at (u, v): normalize(dS/du x dS/dv).
    math::Vec3 normal(double u, double v) const override;

    /// The point at (u, v) and its partial derivatives, exactly: the rational
    /// basis differentiated. Allocates nothing up to degree 15 in each
    /// direction (beyond, it differences evaluate() 1e-7 apart, as
    /// derivativeU and derivativeV once did everywhere). (u, v) is clamped to
    /// the domain, or taken round the seam, as evaluate() takes it.
    SurfacePoint evaluateWithDerivatives(double u, double v) const;

    // -- Surface interface ----------------------------------------------------

    SurfaceKind kind() const override { return SurfaceKind::Nurbs; }

    /// The point and its first and second partial derivatives, exactly: the
    /// quotient rule on the homogeneous surface, from the basis functions'
    /// derivatives. (u, v) is clamped to the domain, or taken round the seam, as
    /// evaluate() takes it. Beyond degree 15 in
    /// either direction the derivatives are differences of evaluate().
    SurfaceDerivatives derivatives(double u, double v) const override;

    /// derivatives(), but past an end of the domain (where the surface does not close) on the end
    /// span's own polynomials rather than at the edge: two parts of one surface, cut inside a
    /// span, continue each as the other. Nullopt where a weight passes through nothing out there,
    /// or beyond degree 15.
    std::optional<SurfaceDerivatives> continued(double u, double v) const;

    Interval uRange() const override { return {uMin(), uMax()}; }
    Interval vRange() const override { return {vMin(), vMax()}; }
    bool periodicU() const override { return m_closedU; }
    bool periodicV() const override { return m_closedV; }

    /// The parameters of the point of the surface nearest @p point: locate().
    math::Vec2 invert(const math::Vec3& point) const override;

    /// The surface with its control points moved by @p m; weights and knots
    /// are kept (a NURBS surface is affine-invariant, so this holds for any
    /// affine @p m, a reflection included, which turns the normal).
    std::unique_ptr<Surface> transformed(const math::Mat4& m) const override;

    /// The part of this surface over the box, cut by knot insertion (splitU, splitV) and keeping
    /// its parameters; a box covering the whole domain gives a copy. Along a direction that does
    /// not close the box is held to the domain; along one that closes, a box across the seam is
    /// the surface cut to close at the box's start (startingAtU, startingAtV), its parameters
    /// running from there.
    /// @throws std::invalid_argument as Surface::toNurbs says, or where the surface closes with
    ///         its two ends of different weights (no one curve joins them).
    std::shared_ptr<NurbsSurface> toNurbs(double u0, double u1, double v0,
                                          double v1) const override;

    // -- Knot insertion and splitting -----------------------------------------

    /// The same surface with the knot @p u inserted once into the U knots
    /// (Boehm's algorithm in homogeneous coordinates, on each column of the
    /// control net): one more row of control points, and evaluate() unchanged.
    /// @throws std::invalid_argument if @p u is not strictly inside
    ///         (uMin(), uMax()), as the constructor does for invalid input.
    NurbsSurface insertKnotU(double u) const;

    /// insertKnotU, in V.
    NurbsSurface insertKnotV(double v) const;

    /// The surface cut at the iso-line @p u: the parts over [uMin, u] and
    /// [u, uMax], first and second. Each keeps the original parameters (it is
    /// not renormalised) and evaluates as the original over its range.
    /// @throws std::invalid_argument if @p u is not strictly inside
    ///         (uMin(), uMax()).
    std::pair<NurbsSurface, NurbsSurface> splitU(double u) const;

    /// splitU, in V.
    std::pair<NurbsSurface, NurbsSurface> splitV(double v) const;

    /// Whether the surface closes on itself in u (in v): its edges u = uMin
    /// and u = uMax coincide, as a cylinder's do at its seam.
    bool closedU() const { return m_closedU; }
    bool closedV() const { return m_closedV; }

    // -- Closest-Point & Iso-Curves (Task 3) ----------------------------------

    /// Find the parameter pair (u, v) of the closest point on the surface to @p point.
    /// Uses 2D Newton iteration on the gradient of distance-squared after an 8x8 grid search.
    std::pair<double, double> closestPoint(const math::Vec3& point, double tol = 1e-8) const;

    /// The (u, v) of the point of the surface nearest @p point, by Newton's
    /// method from (@p u, @p v): for a point near the surface and a start
    /// near its answer, where closestPoint's grid search, over the whole
    /// surface, is too slow to repeat for each of many points. Across a seam
    /// where the surface closes on itself the search goes on round, where
    /// elsewhere it stops at the edge. Converges to machine precision: it
    /// stops where a step in u and v is a 1e-15 of their ranges, or moves the
    /// point by no more than rounding makes of the gap (a few units in the
    /// last place of the points it is computed from; far from the origin
    /// that is the larger, and the search went on in rounding's width).
    /// @p at, where given, is evaluateWithDerivatives(@p u, @p v): its first
    /// step is taken from it rather than evaluating the surface there again,
    /// where (@p u, @p v) lies in the domain as given (elsewhere it is
    /// evaluated where the search starts), so the result is the same to the
    /// last bit. @p steps, where given, holds the most steps it may take (100
    /// otherwise) and is set to how many it took: a few beside a smooth
    /// surface, very many beside one bent sharply for the point's distance
    /// from it. A caller with a ceiling on its work counts them.
    std::pair<double, double> project(const math::Vec3& point, double u, double v,
                                      const SurfacePoint* at = nullptr, int* steps = nullptr) const;

    /// The (u, v) of the point of the surface nearest @p point, searched for
    /// over the whole surface: a grid of starts, the middles of its cells
    /// (never a pole or an apex, where project() cannot turn), then project()
    /// from the best few. What closestPoint() does, a hundred times faster:
    /// it evaluates exactly, without allocating. Where that finds no point of
    /// the surface at @p point, every part of it whose control points allow a
    /// nearer one by more than a millionth is looked at (nearerThan).
    std::pair<double, double> locate(const math::Vec3& point) const;

    /// The same from @p near, the (u, v) of a place where a search stopped that may have been
    /// stuck: the nearest place beside it, or one elsewhere that is nearer by a thousandth of the
    /// distance. (What is nearer by a millionth can take a thousand times as long to rule out,
    /// where a whole valley of the surface is about as near.) It halves parts of the surface, the
    /// likeliest first, until none can hold such a place: @p halvings, where given, is on entry
    /// how many it may halve, kMostHalvings else, and on return how many it did.
    std::pair<double, double> locate(const math::Vec3& point, const std::pair<double, double>& near,
                                     int* halvings = nullptr) const;

    static constexpr int kMostHalvings = 512;

    /// Extract an iso-parametric curve at constant U (returns a curve along V).
    /// The result is a degree-1 polyline through sampled surface points.
    NurbsCurve isoCurveU(double u, int numSamples = 32) const;

    /// Extract an iso-parametric curve at constant V (returns a curve along U).
    /// The result is a degree-1 polyline through sampled surface points.
    NurbsCurve isoCurveV(double v, int numSamples = 32) const;

    // -- Tessellation (Task 4) ------------------------------------------------

    /// Tessellate the surface to a triangle mesh within the given tolerance.
    TessellationResult tessellate(double tolerance = 0.01) const;

    // -- Factory Surfaces (Task 5) --------------------------------------------

    /// Create a planar bilinear surface.
    static NurbsSurface makePlane(const math::Vec3& origin, const math::Vec3& uDir,
                                  const math::Vec3& vDir, double uSize, double vSize);

    /// Create a cylindrical surface around @p axis with given radius and height.
    static NurbsSurface makeCylinder(const math::Vec3& center, const math::Vec3& axis,
                                     double radius, double height);

    /// Create a spherical surface centered at @p center with given radius.
    static NurbsSurface makeSphere(const math::Vec3& center, double radius);

    /// One eighth of a sphere: the points of the sphere around @p center where
    /// the orthonormal directions @p e1, @p e2 and @p e3 all point outward
    /// (every component non-negative). Exact: a rational biquadratic patch,
    /// the quarter arc from e1 to e3 revolved a quarter turn towards e2, with
    /// e3's pole a degenerate edge. Its normal points away from the center
    /// when (e1, e2, e3) is right-handed. The corner of a three-edge fillet.
    static NurbsSurface makeSphereOctant(const math::Vec3& center, double radius,
                                         const math::Vec3& e1, const math::Vec3& e2,
                                         const math::Vec3& e3);

    /// Create a toroidal surface centered at @p center around @p axis.
    static NurbsSurface makeTorus(const math::Vec3& center, const math::Vec3& axis,
                                  double majorRadius, double minorRadius);

    /// Create a conical surface with apex at @p apex along @p axis.
    static NurbsSurface makeCone(const math::Vec3& apex, const math::Vec3& axis, double halfAngle,
                                 double height);

    /// The surface @p c sweeps moved along @p offset, exactly: degree (p, 1), u along the curve
    /// (its knots), v from 0 at the curve to 1 at the curve moved by the offset. Its du x dv is
    /// the curve's direction crossed with the offset.
    static NurbsSurface makeExtrusion(const NurbsCurve& c, const math::Vec3& offset);

    /// The surface @p profile sweeps turned by @p angle about the axis through @p axisPoint
    /// along @p axisDir, exactly: a rational surface of degree (2, q), v along the profile (its
    /// knots), u round the axis from 0 (the profile) to |angle|, turning right-handed about
    /// @p axisDir (a negative angle turns the other way). A point of the profile on the axis
    /// stays there (a pole). Each quarter turn or less is one rational arc, meeting the angle at
    /// its knots; a whole turn closes in u.
    /// @throws std::invalid_argument for an angle that is 0, more than a turn either way or not
    ///         finite, or an axis direction that is zero or not finite.
    static NurbsSurface makeRevolution(const NurbsCurve& profile, const math::Vec3& axisPoint,
                                       const math::Vec3& axisDir, double angle);

    /// The same surface with its U direction reversed: rows and weights
    /// reversed, the U knots mirrored. Its normal points the other way.
    /// The kernel keeps a face's surface normal its outward normal, so a
    /// face reversed (a mirror, a STEP face of the other sense) reverses
    /// its surface with it.
    NurbsSurface reversedU() const;

    /// The same surface, closed in U, cut to close at the iso-line @p u
    /// instead: its U parameters run from @p u round to it again, a period
    /// on. A face cut along a line of a closed surface is bounded where the
    /// surface closes only when this is where it closes, as a reader that
    /// takes the surface for open needs. Nothing for a surface not closed
    /// in U, or whose two ends' weights differ, which no one curve joins.
    std::optional<NurbsSurface> startingAtU(double u) const;

    /// startingAtU, in V.
    std::optional<NurbsSurface> startingAtV(double v) const;

private:
    /// The derivatives by the polynomials of the span @p spanU, @p spanV at any (@p u, @p v), and
    /// the weight there.
    SurfaceDerivatives onSpan(int spanU, int spanV, double u, double v, double& weightOut) const;

    /// Down from (@p u, @p v) to where no point of the surface beside is nearer @p point, however
    /// far off that is: each step is nearer than the last, which project()'s, made for a point
    /// near the surface, need not be.
    std::pair<double, double> downTo(const math::Vec3& point, double u, double v) const;

    /// The (u, v) of the nearest point of the surface to @p point, or @p best, which is @p least
    /// from it, where none is nearer. By halving the surface's parts, the likeliest first, until
    /// one is found within @p onIt, or the control points of each part show that none is nearer by
    /// more than @p byPart of the distance, or @p halvings are made, which it leaves at how many
    /// were: half the surface may be as near as the other (a ball's from its centre).
    std::pair<double, double> nearerThan(const math::Vec3& point, std::pair<double, double> best,
                                         double least, double onIt, double byPart,
                                         int& halvings) const;

    std::vector<std::vector<math::Vec3>> m_controlPoints;  // [row_u][col_v]
    std::vector<std::vector<double>> m_weights;            // same layout
    std::vector<double> m_knotsU;
    std::vector<double> m_knotsV;
    int m_degreeU;
    int m_degreeV;
    bool m_closedU = false;
    bool m_closedV = false;
};

}  // namespace hz::geo
