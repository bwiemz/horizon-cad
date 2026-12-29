#include "Through.h"

#include <algorithm>
#include <utility>

namespace hz::model::exact {

namespace {

/// The @p degree + 1 basis functions that are not 0 at @p at, in the span that starts at knot
/// @p span (Cox and de Boor).
std::array<double, 4> basisAt(const std::vector<double>& knots, std::size_t span, int degree,
                              double at) {
    std::array<double, 4> basis{1.0, 0.0, 0.0, 0.0};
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

}  // namespace

Weighted weighted(const math::Vec3& point, double weight) {
    return {point.x * weight, point.y * weight, point.z * weight, weight};
}

math::Vec3 pointOf(const Weighted& at) {
    return {at[0] / at[3], at[1] / at[3], at[2] / at[3]};
}

Through::Through(std::vector<double> heights)
    : m_heights(std::move(heights)),
      m_degree(static_cast<int>(std::min<std::size_t>(m_heights.size() - 1, 3))) {
    const std::size_t n = m_heights.size();
    const auto p = static_cast<std::size_t>(m_degree);
    m_knots.assign(p + 1, m_heights.front());
    // Each knot within is the mean of as many heights as the degree, so that every height is where
    // its own control point counts for something, and the band below can be solved as it is.
    for (std::size_t j = 1; j + p < n; ++j) {
        double sum = 0.0;
        for (std::size_t i = j; i < j + p; ++i) sum += m_heights[i];
        m_knots.push_back(sum / m_degree);
    }
    m_knots.insert(m_knots.end(), p + 1, m_heights.back());

    m_rows.assign(n, {});
    for (std::size_t i = 0; i < n; ++i) {
        std::size_t span = p;
        while (span + 1 < n && m_heights[i] >= m_knots[span + 1]) ++span;
        const auto basis = basisAt(m_knots, span, m_degree, m_heights[i]);
        // Column c of row i is at 3 + c - i.
        for (std::size_t r = 0; r <= p; ++r) m_rows[i][3 + span - p + r - i] = basis[r];
    }
    // Solved without exchanging rows, which such a matrix never needs (de Boor and Pinkus).
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t below = i + 1; below < std::min(n, i + 4); ++below) {
            const std::size_t at = 3 + i - below;
            const double factor = m_rows[below][at] / m_rows[i][3];
            m_rows[below][at] = factor;
            for (std::size_t c = 1; c <= 3; ++c) {
                if (at + c < 7) m_rows[below][at + c] -= factor * m_rows[i][3 + c];
            }
        }
    }
}

std::vector<Weighted> Through::controls(std::vector<Weighted> points) const {
    const std::size_t n = m_heights.size();
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t below = i + 1; below < std::min(n, i + 4); ++below) {
            const double factor = m_rows[below][3 + i - below];
            for (std::size_t c = 0; c < 4; ++c) points[below][c] -= factor * points[i][c];
        }
    }
    for (std::size_t i = n; i-- > 0;) {
        for (std::size_t c = 0; c < 4; ++c) {
            double rest = points[i][c];
            for (std::size_t k = 1; k <= 3 && i + k < n; ++k) {
                rest -= m_rows[i][3 + k] * points[i + k][c];
            }
            points[i][c] = rest / m_rows[i][3];
        }
    }
    return points;
}

}  // namespace hz::model::exact
