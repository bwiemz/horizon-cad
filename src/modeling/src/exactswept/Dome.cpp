#include "Dome.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// @p a and @p by times @p b.
Weighted added(Weighted a, const Weighted& b, double by) {
    for (std::size_t c = 0; c < a.size(); ++c) a[c] += by * b[c];
    return a;
}

Weighted times(Weighted a, double by) {
    for (double& c : a) c *= by;
    return a;
}

/// The knots of one piece of @p degree.
std::vector<double> knotsOfOne(int degree) {
    std::vector<double> knots(static_cast<std::size_t>(degree) + 1, 0.0);
    knots.resize(2 * knots.size(), 1.0);
    return knots;
}

}  // namespace

Weighted Dome::shoulder(const Foot& foot, std::size_t i) const {
    return added(times(foot.at[i], 1.0 + m_far), foot.from[i], -m_far);
}

std::vector<std::vector<Weighted>> Dome::over(const Foot& foot) const {
    std::vector<Weighted> shoulders;
    std::vector<double> offs;
    for (std::size_t i = 0; i < foot.at.size(); ++i) {
        shoulders.push_back(shoulder(foot, i));
        if (!(shoulders.back()[3] > 0.0)) return {};
        offs.push_back((pointOf(shoulders.back()) - m_top).dot(m_normal));
    }
    // Where all of them are in the top's plane, each goes up in one of its own. Else what it is
    // there, written as a cubic, has its last point but one brought to that.
    const bool isInPlane =
        std::all_of(offs.begin(), offs.end(), [&](double off) { return std::abs(off) <= m_near; });
    std::vector<std::vector<Weighted>> columns;
    for (std::size_t i = 0; i < foot.at.size(); ++i) {
        const Weighted &at = foot.at[i], top = weighted(m_top, at[3]);
        const Weighted turn = times(shoulders[i], std::sqrt(0.5));
        std::vector<Weighted> column{at, turn, top};
        if (!isInPlane) {
            const Weighted down =
                times(weighted(pointOf(shoulders[i]) - m_normal * offs[i], shoulders[i][3]),
                      std::sqrt(0.5));
            column = {at, times(added(at, turn, 2.0), 1.0 / 3.0),
                      times(added(top, down, 2.0), 1.0 / 3.0), top};
        }
        if (!m_isUp) std::reverse(column.begin(), column.end());
        columns.push_back(std::move(column));
    }
    return columns;
}

std::shared_ptr<const geo::Surface> Dome::ballOver(const Reach& part, const Foot& foot) const {
    if (!part.isRound) return nullptr;
    const Vec3 up = part.x.cross(part.y), rise = m_top - part.middle;
    const double height = rise.dot(up), r = part.radius;
    if (std::abs(part.other - r) > m_near || std::abs(std::abs(height) - r) > m_near ||
        (rise - up * height).length() > m_near) {
        return nullptr;
    }
    // It is to set out along its axis.
    for (std::size_t i = 0; i < foot.at.size(); ++i) {
        const Vec3 way = pointOf(shoulder(foot, i)) - pointOf(foot.at[i]);
        if ((way - rise).length() > m_near) return nullptr;
    }
    return std::make_shared<geo::Sphere>(
        geo::Frame::fromAxis(part.middle, height > 0.0 ? up : up * -1.0,
                             (part.from - part.middle) / r),
        r);
}

std::optional<SweptSide> Dome::sideOver(const Reach& part, const Foot& foot,
                                        const Along& round) const {
    if (auto ball = ballOver(part, foot)) {
        // Out of it, seen from the middle, but over an arc that turns the other way, or where the
        // loft goes back on itself.
        const Vec3 goes = (m_top - part.middle) * (m_isUp ? 1.0 : -1.0);
        const bool goesBack = goes.dot(part.x.cross(part.y)) < 0.0;
        return SweptSide{std::move(ball), (part.last < part.first) != goesBack};
    }
    const std::vector<std::vector<Weighted>> net = over(foot);
    if (net.empty()) return std::nullopt;
    const int degree = static_cast<int>(net.front().size()) - 1;
    auto surface = surfaceOn(net, round, {knotsOfOne(degree), degree});
    if (!surface) return std::nullopt;
    return SweptSide{std::move(surface)};
}

Stretch Dome::edgeOver(const Foot& foot, double tolerance) const {
    const std::vector<std::vector<Weighted>> net = over(foot);
    if (net.empty()) return {};
    const std::vector<Weighted>& column = net.front();
    const int degree = static_cast<int>(column.size()) - 1;
    if (degree == 2) {
        const Vec3 from = pointOf(column.front()), turn = pointOf(column[1]),
                   to = pointOf(column.back());
        const Vec3 x = turn - to, y = turn - from;
        const double r = x.length();
        if (std::abs(r - y.length()) <= m_near && std::abs(x.dot(y)) <= m_near * r) {
            return {std::make_shared<geo::CircleCurve>(
                        geo::Frame::fromAxis(from + to - turn, x.cross(y), x / r), r),
                    0.0, 0.5 * math::kPi, tolerance};
        }
    }
    std::vector<Vec3> points;
    std::vector<double> weights;
    for (const Weighted& at : column) {
        points.push_back(pointOf(at));
        weights.push_back(at[3]);
    }
    return {std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights),
                                              knotsOfOne(degree), degree),
            0.0, 1.0, tolerance};
}

}  // namespace hz::model::exact
