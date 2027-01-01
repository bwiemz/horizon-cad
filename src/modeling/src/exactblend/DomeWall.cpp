#include "DomeWall.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace hz::model::exact {

using math::Vec3;

std::optional<DomeWall> DomeWall::under(const geo::NurbsSurface& surface) {
    constexpr double kSame = 1e-12;  // of what is told apart by it
    const auto& points = surface.controlPoints();
    const auto& weights = surface.weights();
    const std::size_t rows = points.size(), columns = points.front().size();
    double size = 0.0;
    for (const auto& row : points) {
        for (const Vec3& p : row)
            size = std::max({size, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    }
    for (const bool isRoundU : {true, false}) {
        const std::size_t round = isRoundU ? rows : columns;
        const std::vector<double>& up = isRoundU ? surface.knotsV() : surface.knotsU();
        if ((isRoundU ? columns : rows) != 3 || round < 2 || up.size() != 6 || up[0] != up[2] ||
            up[3] != up[5]) {
            continue;  // not one piece of a conic
        }
        const auto at = [&](std::size_t i, std::size_t k) {
            return isRoundU ? points[i][k] : points[k][i];
        };
        const auto weightAt = [&](std::size_t i, std::size_t k) {
            return isRoundU ? weights[i][k] : weights[k][i];
        };
        for (const std::size_t top : {std::size_t{2}, std::size_t{0}}) {
            const std::size_t foot = 2 - top;
            bool isDome = true;
            for (std::size_t i = 1; i < round && isDome; ++i) {
                isDome = at(i, top).distanceTo(at(0, top)) <= kSame * size;
                for (const std::size_t k : {std::size_t{1}, top}) {
                    const double by = weightAt(i, k) / weightAt(i, foot);
                    const double first = weightAt(0, k) / weightAt(0, foot);
                    isDome = isDome && std::abs(by - first) <= kSame * first;
                }
            }
            if (!isDome) continue;
            DomeWall dome;
            std::vector<std::vector<Vec3>> net;
            std::vector<std::vector<double>> of;
            for (std::size_t i = 0; i < round; ++i) {
                net.push_back({at(i, foot), at(i, 1)});
                of.push_back({weightAt(i, foot), weightAt(i, foot)});
            }
            dome.m_wall = std::make_shared<geo::NurbsSurface>(
                std::move(net), std::move(of), isRoundU ? surface.knotsU() : surface.knotsV(),
                std::vector<double>{0.0, 0.0, 1.0, 1.0},
                isRoundU ? surface.degreeU() : surface.degreeV(), 1);
            dome.m_tip = at(0, top);
            dome.m_fullness = weightAt(0, 1) / std::sqrt(weightAt(0, foot) * weightAt(0, top));
            dome.m_isRoundU = isRoundU;
            return dome;
        }
    }
    return std::nullopt;
}

bool DomeWall::areLevel(const std::vector<const DomeWall*>& domes, double near) {
    const DomeWall& first = *domes.front();
    std::vector<Vec3> shoulders, feet;
    for (const DomeWall* dome : domes) {
        if (dome->m_tip.distanceTo(first.m_tip) > near ||
            std::abs(dome->m_fullness - first.m_fullness) > 1e-12 * first.m_fullness) {
            return false;
        }
        for (const auto& row : dome->m_wall->controlPoints()) {
            feet.push_back(row[0] - first.m_tip);
            shoulders.push_back(row[1] - first.m_tip);
        }
    }
    const auto longest = [](const std::vector<Vec3>& of) {
        return *std::max_element(of.begin(), of.end(), [](const Vec3& a, const Vec3& b) {
            return a.length() < b.length();
        });
    };
    const Vec3 out = longest(shoulders);
    std::vector<Vec3> across;
    across.reserve(shoulders.size());
    for (const Vec3& way : shoulders) across.push_back(out.cross(way));
    const Vec3 normal = longest(across);
    // All in one line with the tip they tell of no plane.
    if (!(normal.length() > 1e-6 * out.dot(out))) return false;
    const Vec3 up = normal / normal.length();
    const double foot = feet.front().dot(up);
    return std::abs(foot) > near &&
           std::all_of(shoulders.begin(), shoulders.end(),
                       [&](const Vec3& p) { return std::abs(p.dot(up)) <= near; }) &&
           std::all_of(feet.begin(), feet.end(),
                       [&](const Vec3& p) { return std::abs(p.dot(up) - foot) <= near; });
}

}  // namespace hz::model::exact
