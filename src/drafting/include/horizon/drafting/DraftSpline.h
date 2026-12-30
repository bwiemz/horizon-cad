#pragma once

#include <memory>
#include <vector>

#include "DraftEntity.h"
#include "horizon/geometry/curves/NurbsCurve.h"

namespace hz::draft {

/// B-spline entity defined by control points.
///
/// As drawn, the curve is a uniform cubic B-spline.  At least 4 control
/// points are required for a valid open spline; fewer points degenerate to
/// a simple polyline through the control points.
///
/// One made by onKnots() has a degree and knots of its own: an edge of a part,
/// or a curve from another program.
///
/// Optional per-control-point weights allow NURBS-style rational curves.
/// Default weight for every point is 1.0 (unweighted B-spline, backward
/// compatible).  When all weights equal 1.0 the curve is identical to the
/// previous non-weighted evaluation.
class DraftSpline : public DraftEntity {
public:
    /// The highest degree of a curve here, as in other CAD kernels: a point on one takes as long
    /// as the square of it, and a small file could ask for a degree of thousands.
    static constexpr int kMaxDegree = 25;

    explicit DraftSpline(const std::vector<math::Vec2>& controlPoints, bool closed = false);

    /// The B-spline of @p degree on @p knots (a knot for each control point and degree + 1 more,
    /// none less than the one before), running from knots[degree] to knots[number of points];
    /// @p weights, one above 0 for each point, or none. Null where these are not a curve in one
    /// piece, or the degree is above kMaxDegree.
    static std::shared_ptr<DraftSpline> onKnots(const std::vector<math::Vec2>& controlPoints,
                                                const std::vector<double>& weights, int degree,
                                                const std::vector<double>& knots);

    math::BoundingBox boundingBox() const override;
    bool hitTest(const math::Vec2& point, double tolerance) const override;
    std::vector<math::Vec2> snapPoints() const override;
    void translate(const math::Vec2& delta) override;
    std::shared_ptr<DraftEntity> clone() const override;
    void mirror(const math::Vec2& axisP1, const math::Vec2& axisP2) override;
    void rotate(const math::Vec2& center, double angle) override;
    void scale(const math::Vec2& center, double factor) override;

    const std::vector<math::Vec2>& controlPoints() const { return m_controlPoints; }
    /// Of another number than now, they are a uniform cubic's: knots of its own mean nothing then.
    void setControlPoints(const std::vector<math::Vec2>& points);

    /// Whether it has a degree and knots of its own. closed() is false then: whether it ends where
    /// it starts is in its points.
    bool hasKnots() const { return !m_knots.empty(); }
    int degree() const { return m_degree; }                       ///< 3 for one drawn
    const std::vector<double>& knots() const { return m_knots; }  ///< none for one drawn

    /// The curve; null for one drawn with too few points, which is lines.
    std::unique_ptr<geo::NurbsCurve> curve() const;

    /// Per-control-point rational weights (must match controlPoints().size()).
    /// Default is all 1.0. When any weight != 1.0 the evaluation uses
    /// rational (NURBS) blending.
    const std::vector<double>& weights() const { return m_weights; }
    void setWeights(const std::vector<double>& weights);

    /// Returns true if any weight differs from 1.0 by more than 1e-12.
    bool hasNonUniformWeights() const;

    bool closed() const { return m_closed; }
    /// Closed by going round its points again; not for one with knots of its own.
    void setClosed(bool closed) { m_closed = closed && !hasKnots(); }

    size_t controlPointCount() const { return m_controlPoints.size(); }

    /// Evaluate the B-spline to a polyline.
    /// @param segmentsPerSpan  Number of line segments per B-spline span.
    std::vector<math::Vec2> evaluate(int segmentsPerSpan = 16) const;

private:
    std::vector<math::Vec2> m_controlPoints;
    std::vector<double> m_weights;  ///< parallel to m_controlPoints, all 1.0 by default
    bool m_closed;
    int m_degree = 3;
    std::vector<double> m_knots;  ///< none for a uniform cubic

    /// Ensure m_weights is sized to match m_controlPoints, padding with 1.0.
    void syncWeights();
};

}  // namespace hz::draft
