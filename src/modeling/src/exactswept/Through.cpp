#include "Through.h"

#include <algorithm>
#include <utility>

namespace hz::model::exact {

namespace {

/// Where a row of the band has what is on the diagonal.
constexpr std::size_t kMiddle = Through::kMostDegree;

/// The @p degree + 1 basis functions that are not 0 at @p at, in the span that starts at knot
/// @p span (Cox and de Boor).
std::array<double, Through::kMostDegree + 1> basisAt(const std::vector<double>& knots,
                                                     std::size_t span, int degree, double at) {
    std::array<double, Through::kMostDegree + 1> basis{1.0};
    for (std::size_t p = 1; p <= static_cast<std::size_t>(degree); ++p) {
        double carried = 0.0;
        for (std::size_t r = 0; r < p; ++r) {
            const double right = knots[span + r + 1], left = knots[span + 1 + r - p];
            const double part = basis[r] / (right - left);
            basis[r] = carried + (right - at) * part;
            carried = (at - left) * part;
        }
        basis[p] = carried;
    }
    return basis;
}

/// The knots of what goes through something at each of @p heights.
std::vector<double> knotsBetween(const std::vector<double>& heights) {
    const std::size_t n = heights.size();
    const std::size_t p = std::min<std::size_t>(n - 1, 3);
    std::vector<double> knots(p + 1, heights.front());
    // Each knot within is the mean of as many heights as the degree, so that every height is where
    // its own control point counts for something, and the band below can be solved as it is.
    for (std::size_t j = 1; j + p < n; ++j) {
        double sum = 0.0;
        for (std::size_t i = j; i < j + p; ++i) sum += heights[i];
        knots.push_back(sum / static_cast<double>(p));
    }
    knots.insert(knots.end(), p + 1, heights.back());
    return knots;
}

}  // namespace

Weighted weighted(const math::Vec3& point, double weight) {
    return {point.x * weight, point.y * weight, point.z * weight, weight};
}

math::Vec3 pointOf(const Weighted& at) {
    return {at[0] / at[3], at[1] / at[3], at[2] / at[3]};
}

Through::Through(std::vector<double> heights)
    : Through(heights, static_cast<int>(std::min<std::size_t>(heights.size() - 1, 3)),
              knotsBetween(heights), false) {}

Through Through::onKnots(std::vector<double> knots, int degree) {
    // Where each control point counts for the most, all in all (Greville): there it can be solved
    // too, and as well as anywhere.
    const auto p = static_cast<std::size_t>(degree);
    std::vector<double> heights;
    for (std::size_t i = 0; i + p + 1 < knots.size(); ++i) {
        double sum = 0.0;
        for (std::size_t r = 1; r <= p; ++r) sum += knots[i + r];
        heights.push_back(sum / degree);
    }
    heights.front() = knots.front();
    heights.back() = knots.back();
    return {std::move(heights), degree, std::move(knots), true};
}

Through::Through(std::vector<double> heights, int degree, std::vector<double> knots, bool setsOut)
    : m_heights(std::move(heights)), m_degree(degree), m_knots(std::move(knots)) {
    const std::size_t n = m_heights.size();
    const auto p = static_cast<std::size_t>(m_degree);
    m_rows.assign(n, {});
    for (std::size_t i = 0; i < n; ++i) {
        if (setsOut && (i == 1 || i + 2 == n)) {
            m_rows[i][kMiddle] = 1.0;
            continue;
        }
        const Counts counts = countsAt(m_heights[i]);
        // Column c of row i is at kMiddle + c - i.
        for (std::size_t r = 0; r <= p; ++r) {
            m_rows[i][kMiddle + counts.first + r - i] = counts.by[r];
        }
    }
    // Solved without exchanging rows, which such a matrix never needs (de Boor and Pinkus).
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t below = i + 1; below < std::min(n, i + p + 1); ++below) {
            const std::size_t at = kMiddle + i - below;
            const double factor = m_rows[below][at] / m_rows[i][kMiddle];
            m_rows[below][at] = factor;
            for (std::size_t c = 1; c <= p; ++c) {
                m_rows[below][at + c] -= factor * m_rows[i][kMiddle + c];
            }
        }
    }
}

Through::Counts Through::countsAt(double height) const {
    const auto p = static_cast<std::size_t>(m_degree);
    // The last knot of those no farther than it that something comes after.
    const auto last = m_knots.end() - m_degree - 1;
    const auto after = std::upper_bound(m_knots.begin() + m_degree + 1, last, height);
    const auto span = static_cast<std::size_t>(after - m_knots.begin()) - 1;
    return {span - p, basisAt(m_knots, span, m_degree, height)};
}

Weighted Through::Counts::of(const std::vector<Weighted>& controls) const {
    Weighted sum{};
    for (std::size_t r = 0; r < by.size() && first + r < controls.size(); ++r) {
        for (std::size_t c = 0; c < 4; ++c) sum[c] += by[r] * controls[first + r][c];
    }
    return sum;
}

std::vector<Weighted> Through::controls(std::vector<Weighted> points) const {
    const std::size_t n = m_heights.size();
    const auto p = static_cast<std::size_t>(m_degree);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t below = i + 1; below < std::min(n, i + p + 1); ++below) {
            const double factor = m_rows[below][kMiddle + i - below];
            for (std::size_t c = 0; c < 4; ++c) points[below][c] -= factor * points[i][c];
        }
    }
    for (std::size_t i = n; i-- > 0;) {
        for (std::size_t c = 0; c < 4; ++c) {
            double rest = points[i][c];
            for (std::size_t k = 1; k <= p && i + k < n; ++k) {
                rest -= m_rows[i][kMiddle + k] * points[i + k][c];
            }
            points[i][c] = rest / m_rows[i][kMiddle];
        }
    }
    return points;
}

}  // namespace hz::model::exact
