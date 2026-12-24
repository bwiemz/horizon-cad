// The nearest point of a B-spline curve, wherever on it that is (NurbsCurve::nearerThan).
//
// Each span that can come nearer is looked at in even steps, and the stretch round each place
// nearer than those beside it narrowed down. That finds the place, but for a turn sharper than the
// steps are wide. Whether there is one is then settled by halving the span: over a part of it, with
// the curve A / w, the distance is no less than L where |A - w point|^2 - (L w)^2, a polynomial, is
// nowhere below nothing, and that it is not where none of its Bernstein coefficients is. They come
// as near the polynomial as the square of the part is wide, so few parts have to be looked at.

#include <algorithm>
#include <array>
#include <cstddef>
#include <utility>
#include <vector>

#include "../BezierSpan.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

namespace {

using bezier::Weighted;
using math::Vec3;

/// How many even steps nearestParameter looks at a span of the curve in.
constexpr int kSpanSteps = 16;

/// How often nearestParameter narrows the stretch round a place it found by a third.
constexpr int kNarrowings = 30;

/// How much nearer a point the search may leave unfound can be, in parts of the distance found and
/// of the size of the curve.
constexpr double kNearerByDistance = 1e-9;
constexpr double kNearerBySize = 1e-10;

/// How many parts of one span are looked at, far more than any span needs.
constexpr int kMostParts = 4096;

/// A part of a span: its Bezier control points, @c at from the point the distance is to, times
/// their weights.
struct Part {
    double from = 0.0;
    double to = 0.0;
    std::vector<Weighted> net;
};

/// Whether the curve over @p part may come nearer than @p least. False is certain.
bool mayComeNearer(const Part& part, double least, const std::vector<double>& once,
                   const std::vector<double>& twice, std::vector<double>& g) {
    const std::size_t degree = part.net.size() - 1;
    g.assign(2 * degree + 1, 0.0);
    for (std::size_t i = 0; i <= degree; ++i) {
        const Weighted& a = part.net[i];
        for (std::size_t j = i; j <= degree; ++j) {
            const Weighted& b = part.net[j];
            const double both = a.at.dot(b.at) - least * least * a.weight * b.weight;
            g[i + j] += (i == j ? 1.0 : 2.0) * both * once[i] * once[j];
        }
    }
    for (std::size_t k = 0; k < g.size(); ++k) {
        if (!(g[k] / twice[k] >= 0.0)) return true;
    }
    return false;
}

/// The two halves of @p part, by de Casteljau's scheme.
std::pair<Part, Part> halvesOf(Part&& part) {
    const double middle = 0.5 * (part.from + part.to);
    Part first = part;
    Part second = std::move(part);
    first.to = middle;
    second.from = middle;
    const std::size_t degree = second.net.size() - 1;
    for (std::size_t r = 1; r <= degree; ++r) {
        for (std::size_t k = 0; k + r <= degree; ++k) {
            second.net[k] = bezier::between(second.net[k], second.net[k + 1], 0.5);
        }
        first.net[r] = second.net[0];
    }
    return {std::move(first), std::move(second)};
}

}  // namespace

double NurbsCurve::nearerThan(const math::Vec3& point, double best, double least) const {
    struct Span {
        double from, to;
        double atLeast;     // no point of the span is nearer
        std::size_t index;  // of the knot it starts at
    };
    std::vector<Span> spans;
    math::BoundingBox whole;
    for (const Vec3& p : m_controlPoints) whole.expand(p);
    for (size_t k = static_cast<size_t>(m_degree); k < m_controlPoints.size(); ++k) {
        if (!(m_knots[k + 1] > m_knots[k])) continue;
        math::BoundingBox box;
        for (size_t i = k - static_cast<size_t>(m_degree); i <= k; ++i) {
            box.expand(m_controlPoints[i]);
        }
        const math::Vec3 lo = box.min();
        const math::Vec3 hi = box.max();
        const math::Vec3 off{std::max({lo.x - point.x, 0.0, point.x - hi.x}),
                             std::max({lo.y - point.y, 0.0, point.y - hi.y}),
                             std::max({lo.z - point.z, 0.0, point.z - hi.z})};
        const double atLeast = off.length();
        if (atLeast < least) spans.push_back({m_knots[k], m_knots[k + 1], atLeast, k});
    }
    std::stable_sort(spans.begin(), spans.end(),
                     [](const Span& a, const Span& b) { return a.atLeast < b.atLeast; });
    const auto offer = [&](double t) {
        const double d = (evaluate(t) - point).length();
        if (d < least) {
            least = d;
            best = t;
        }
        return d;
    };
    for (const Span& span : spans) {
        if (!(span.atLeast < least)) break;
        const auto at = [&](int i) {
            return span.from + (span.to - span.from) * static_cast<double>(i) / kSpanSteps;
        };
        std::array<double, kSpanSteps + 1> gaps{};
        for (int i = 0; i <= kSpanSteps; ++i) gaps[static_cast<size_t>(i)] = offer(at(i));
        // From each place nearer than those beside it.
        for (int i = 0; i <= kSpanSteps; ++i) {
            const double here = gaps[static_cast<size_t>(i)];
            if (i > 0 && gaps[static_cast<size_t>(i - 1)] < here) continue;
            if (i < kSpanSteps && gaps[static_cast<size_t>(i + 1)] < here) continue;
            // Narrowed down first: uneven weights crowd a span's points to one of its ends, and
            // Newton's method alone goes past them.
            double lo = i > 0 ? at(i - 1) : span.from;
            double hi = i < kSpanSteps ? at(i + 1) : span.to;
            const double from = lo;
            const double to = hi;
            for (int n = 0; n < kNarrowings; ++n) {
                const double third = (hi - lo) / 3.0;
                if (offer(lo + third) <= offer(hi - third)) {
                    hi -= third;
                } else {
                    lo += third;
                }
            }
            offer(refineClosest(point, lo + 0.5 * (hi - lo), from, to, 1e-14));
        }
    }
    // Whether a sharper turn than those steps show comes nearer still.
    const double size = (whole.max() - whole.min()).length();
    const auto nearer = [&] {
        return least - std::max(kNearerByDistance * least, kNearerBySize * size);
    };
    const auto degree = static_cast<std::size_t>(m_degree);
    const std::vector<double> once = bezier::binomials(degree);
    const std::vector<double> twice = bezier::binomials(2 * degree);
    std::vector<double> g;
    for (const Span& span : spans) {
        if (!(span.atLeast < nearer())) break;
        std::vector<Weighted> net;
        net.reserve(degree + 1);
        for (std::size_t i = span.index - degree; i <= span.index; ++i) {
            net.push_back({(m_controlPoints[i] - point) * m_weights[i], m_weights[i]});
        }
        std::vector<Part> parts;
        parts.push_back({span.from, span.to, bezier::bezierOver(m_knots, span.index, degree, net)});
        for (int looked = 0; !parts.empty() && looked < kMostParts; ++looked) {
            Part part = std::move(parts.back());
            parts.pop_back();
            if (!(nearer() > 0.0)) break;
            if (!mayComeNearer(part, nearer(), once, twice, g)) continue;
            const double middle = 0.5 * (part.from + part.to);
            if (!(part.from < middle) || !(middle < part.to)) continue;
            const double before = least;
            offer(middle);
            if (least < before) offer(refineClosest(point, middle, part.from, part.to, 1e-14));
            auto [first, second] = halvesOf(std::move(part));
            parts.push_back(std::move(second));
            parts.push_back(std::move(first));
        }
    }
    return best;
}

}  // namespace hz::geo
