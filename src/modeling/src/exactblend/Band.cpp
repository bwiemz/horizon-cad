#include "Band.h"

#include "../exactboolean/Probe.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// What is nearer the axis than this part of the tolerance is on it.
constexpr double kOnAxis = 0.05;
/// Halvings in the search for the largest size: to a billionth of what was asked.
constexpr int kHalvings = 30;
/// Places looked at along a line to see that it stays on its face.
constexpr int kLooks = 16;

}  // namespace

double onAxis(const math::ModelTolerance& tolerance) {
    return kOnAxis * tolerance.linear;
}

Line lineAt(const EdgeSection& section, const math::Vec2& place) {
    return {section.across.course(place), section.from, section.to,
            section.across.at(place, section.from)};
}

bool staysOn(const FaceDomain& face, const Line& line, const math::ModelTolerance& tolerance) {
    const geo::Surface& surface = *face.face->exactSurface;
    const auto on = [&](const Vec3& p) {
        return pointInFace(face, surface.invert(p), tolerance.linear) != Where::Outside;
    };
    if (!line.curve) return on(line.point);
    for (int i = 0; i <= kLooks; ++i) {
        const double t = line.from + (line.to - line.from) * i / kLooks;
        if (!on(line.curve->evaluate(t))) return false;
    }
    return true;
}

double largestThat(const std::function<bool(double)>& fits, double size) {
    if (fits(size)) return size;
    double least = 0.0;
    double most = size;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = 0.5 * (least + most);
        (fits(middle) ? least : most) = middle;
    }
    return least;
}

}  // namespace hz::model::exact
