#include "horizon/geometry/curves/IntersectionCurve.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace hz::geo {

namespace {

/// Newton's method for refined() is quadratic from a start within the fit's tolerance of the
/// curve, which is at most a handful of steps; this is a ceiling, not a count to expect. A curve
/// where the surfaces are nearly tangent converges slowly and is cut here: the best point
/// reached is returned, which is what the caller's tolerance() check is for.
constexpr int kRefineMaxIterations = 20;

/// The gap between the two surfaces' points (and the offset along the fit's direction) is
/// converged when it is this many units in the last place of the points' distance from the
/// origin: below that, rounding in the surfaces' own evaluation decides the answer, not the step.
constexpr double kRefineRoundingUnits = 8.0;

/// A pivot below this fraction of the largest entry of the step's matrix is rounding's, not a
/// direction: the surfaces are tangent, or at a pole, and the step is undefined.
constexpr double kSingularPivot = 1e-13;

using Matrix4 = std::array<std::array<double, 5>, 4>;  // 4 rows of [J | rhs]

/// Solves the 4 x 4 system in place by Gaussian elimination with partial pivoting; false when it
/// is singular (to kSingularPivot) or the answer is not finite.
bool solve(Matrix4& m, std::array<double, 4>& x) {
    double largest = 0.0;
    for (const auto& row : m) {
        for (int c = 0; c < 4; ++c)
            largest = std::max(largest, std::abs(row[static_cast<size_t>(c)]));
    }
    if (!(largest > 0.0) || !std::isfinite(largest)) return false;
    for (size_t col = 0; col < 4; ++col) {
        size_t pivot = col;
        for (size_t r = col + 1; r < 4; ++r) {
            if (std::abs(m[r][col]) > std::abs(m[pivot][col])) pivot = r;
        }
        if (!(std::abs(m[pivot][col]) > kSingularPivot * largest)) return false;
        std::swap(m[col], m[pivot]);
        for (size_t r = col + 1; r < 4; ++r) {
            const double f = m[r][col] / m[col][col];
            for (size_t c = col; c < 5; ++c) m[r][c] -= f * m[col][c];
        }
    }
    for (size_t i = 4; i-- > 0;) {
        double sum = m[i][4];
        for (size_t c = i + 1; c < 4; ++c) sum -= m[i][c] * x[c];
        x[i] = sum / m[i][i];
        if (!std::isfinite(x[i])) return false;
    }
    return true;
}

}  // namespace

IntersectionCurve::IntersectionCurve(std::shared_ptr<const Surface> a,
                                     std::shared_ptr<const Surface> b,
                                     std::shared_ptr<const NurbsCurve> fit,
                                     std::shared_ptr<const Curve2D> onA,
                                     std::shared_ptr<const Curve2D> onB, double tolerance)
    : a_(std::move(a)),
      b_(std::move(b)),
      fit_(std::move(fit)),
      onA_(std::move(onA)),
      onB_(std::move(onB)),
      tolerance_(tolerance) {
    if (!a_ || !b_ || !fit_ || !onA_ || !onB_) {
        throw std::invalid_argument(
            "IntersectionCurve needs both surfaces, the fit and both pcurves");
    }
}

math::Vec3 IntersectionCurve::refined(double t) const {
    const Interval r = fit_->range();
    t = std::clamp(t, r.min, r.max);
    const CurveDerivatives f = fit_->derivatives(t);
    const math::Vec3 q = f.point;
    const double speed = f.d1.length();
    if (!(speed > 0.0) || !std::isfinite(speed)) return q;
    const math::Vec3 dir = f.d1 / speed;

    const math::Vec2 startA = onA_->evaluate(t);
    const math::Vec2 startB = onB_->evaluate(t);
    std::array<double, 4> x = {startA.x, startA.y, startB.x, startB.y};

    double bestResidual = std::numeric_limits<double>::infinity();
    math::Vec3 best = q;
    // One more evaluation than steps: the last step's result is measured too.
    for (int iter = 0; iter <= kRefineMaxIterations; ++iter) {
        const SurfaceDerivatives da = a_->derivatives(x[0], x[1]);
        const SurfaceDerivatives db = b_->derivatives(x[2], x[3]);
        const math::Vec3 gap = da.point - db.point;
        const double along = dir.dot(da.point - q);
        const double residual = std::hypot(gap.length(), along);
        if (!std::isfinite(residual)) break;
        if (residual < bestResidual) {
            bestResidual = residual;
            best = (da.point + db.point) * 0.5;
        } else {
            break;  // Newton's method has stopped improving: the best point so far stands.
        }
        const double reach = std::max({1.0, da.point.length(), q.length()});
        if (residual <= kRefineRoundingUnits * std::numeric_limits<double>::epsilon() * reach) {
            break;
        }
        if (iter == kRefineMaxIterations) break;

        // J dx = -F, with F = (A - B, dir . (A - q)) and x = (uA, vA, uB, vB).
        Matrix4 m{};
        const math::Vec3 cols[4] = {da.du, da.dv, db.du * -1.0, db.dv * -1.0};
        const math::Vec3 rhs = gap * -1.0;
        for (size_t c = 0; c < 4; ++c) {
            m[0][c] = cols[c].x;
            m[1][c] = cols[c].y;
            m[2][c] = cols[c].z;
        }
        m[3][0] = dir.dot(da.du);
        m[3][1] = dir.dot(da.dv);
        m[0][4] = rhs.x;
        m[1][4] = rhs.y;
        m[2][4] = rhs.z;
        m[3][4] = -along;
        std::array<double, 4> dx{};
        if (!solve(m, dx)) break;
        for (size_t c = 0; c < 4; ++c) x[c] += dx[c];
    }
    return best;
}

CurveKind IntersectionCurve::kind() const {
    return CurveKind::Intersection;
}

math::Vec3 IntersectionCurve::evaluate(double t) const {
    return fit_->evaluate(t);
}

CurveDerivatives IntersectionCurve::derivatives(double t) const {
    return fit_->derivatives(t);
}

Interval IntersectionCurve::range() const {
    return fit_->range();
}

bool IntersectionCurve::periodic() const {
    return false;
}

double IntersectionCurve::closestParameter(const math::Vec3& point) const {
    return fit_->closestPoint(point);
}

std::unique_ptr<Curve3> IntersectionCurve::transformed(const math::Mat4& m) const {
    std::unique_ptr<Curve3> movedFit = fit_->transformed(m);
    if (dynamic_cast<NurbsCurve*>(movedFit.get()) == nullptr) {
        throw std::logic_error("NurbsCurve::transformed gave a curve that is not a NurbsCurve");
    }
    std::shared_ptr<const NurbsCurve> fit(static_cast<NurbsCurve*>(movedFit.release()));
    return std::make_unique<IntersectionCurve>(std::shared_ptr<const Surface>(a_->transformed(m)),
                                               std::shared_ptr<const Surface>(b_->transformed(m)),
                                               std::move(fit), onA_, onB_,
                                               tolerance_ * Frame::scaleOf(m));
}

std::shared_ptr<NurbsCurve> IntersectionCurve::toNurbs(double t0, double t1) const {
    return fit_->toNurbs(t0, t1);
}

}  // namespace hz::geo
