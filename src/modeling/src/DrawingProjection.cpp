#include "horizon/modeling/DrawingProjection.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <vector>

#include "exactboolean/Extents.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"

namespace hz::model {

using hz::math::Vec2;
using hz::math::Vec3;

namespace {

/// Orthonormal 2D basis on the view plane plus the normalized view direction.
struct Basis {
    Vec3 right;
    Vec3 upn;
};

Basis makeBasis(const ViewProjection& view) {
    const Vec3 dir = view.dir.normalized();
    Vec3 right = dir.cross(view.up);
    if (right.length() < 1e-12) {
        // `up` is parallel to `dir`; pick any perpendicular reference instead.
        const Vec3 alt = (std::abs(dir.x) < 0.9) ? Vec3(1.0, 0.0, 0.0) : Vec3(0.0, 1.0, 0.0);
        right = dir.cross(alt);
    }
    right = right.normalized();
    return {right, right.cross(dir).normalized()};
}

Vec2 flat(const Vec3& p) {
    return {p.x, p.y};
}

}  // namespace

Vec2 ProjectedEdge::at(double part) const {
    return curve ? flat(curve->evaluate(t0 + part * (t1 - t0))) : a + (b - a) * part;
}

double ProjectedEdge::length() const {
    if (!curve) return (b - a).length();
    if (const auto circle = round()) return circle->radius * (t1 - t0);
    // By Gauss's rule on short stretches, none across a knot, where a spline's speed may jump.
    std::vector<double> ends{t0};
    if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(curve.get())) {
        std::copy_if(spline->knots().begin(), spline->knots().end(), std::back_inserter(ends),
                     [&](double knot) { return knot > ends.back() && knot < t1; });
    }
    ends.push_back(t1);
    const int stretches = std::max(4, 64 / static_cast<int>(ends.size() - 1));
    constexpr std::array<double, 3> kPlaces = {-0.7745966692414834, 0.0, 0.7745966692414834};
    constexpr std::array<double, 3> kWeights = {5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0};
    double sum = 0.0;
    for (std::size_t s = 0; s + 1 < ends.size(); ++s) {
        const double half = 0.5 * (ends[s + 1] - ends[s]) / stretches;
        for (int i = 0; i < stretches; ++i) {
            const double middle = ends[s] + (2 * i + 1) * half;
            for (std::size_t k = 0; k < kPlaces.size(); ++k) {
                sum +=
                    half * kWeights[k] * curve->derivatives(middle + kPlaces[k] * half).d1.length();
            }
        }
    }
    return sum;
}

std::pair<Vec2, Vec2> ProjectedEdge::bounds() const {
    if (curve) {
        const math::BoundingBox box = exact::curveBounds(*curve, t0, t1);
        if (box.isValid()) return {flat(box.min()), flat(box.max())};
    }
    return {{std::min(a.x, b.x), std::min(a.y, b.y)}, {std::max(a.x, b.x), std::max(a.y, b.y)}};
}

double ProjectedEdge::distanceTo(const Vec2& p) const {
    if (!curve) {
        const Vec2 along = b - a;
        const double square = along.dot(along);
        const double part = square > 0.0 ? std::clamp((p - a).dot(along) / square, 0.0, 1.0) : 0.0;
        return (a + along * part - p).length();
    }
    // The nearest of some places along it, and of those beside each that is nearer than its
    // neighbours, by thirds.
    constexpr int kPlaces = 48;
    constexpr int kThirds = 40;
    const auto apart = [&](double part) { return (at(part) - p).length(); };
    std::array<double, kPlaces + 1> away{};
    for (int i = 0; i <= kPlaces; ++i) {
        away[static_cast<std::size_t>(i)] = apart(static_cast<double>(i) / kPlaces);
    }
    double nearest = *std::min_element(away.begin(), away.end());
    for (int i = 0; i <= kPlaces; ++i) {
        const auto here = static_cast<std::size_t>(i);
        if (i > 0 && away[here - 1] < away[here]) continue;
        if (i < kPlaces && away[here + 1] < away[here]) continue;
        double low = static_cast<double>(std::max(i - 1, 0)) / kPlaces;
        double high = static_cast<double>(std::min(i + 1, kPlaces)) / kPlaces;
        for (int k = 0; k < kThirds; ++k) {
            const double third = (high - low) / 3.0;
            if (apart(low + third) < apart(high - third)) {
                high -= third;
            } else {
                low += third;
            }
        }
        nearest = std::min(nearest, apart(0.5 * (low + high)));
    }
    return nearest;
}

std::optional<ProjectedEdge::Round> ProjectedEdge::round() const {
    const auto* circle = dynamic_cast<const geo::CircleCurve*>(curve.get());
    if (circle == nullptr) return std::nullopt;
    const double turn = circle->range().max - circle->range().min;
    return Round{flat(circle->frame().origin), circle->radius(), t1 - t0 >= turn * (1.0 - 1e-12)};
}

ProjectedEdge ProjectedEdge::between(double from, double to) const {
    ProjectedEdge part = *this;
    part.a = at(from);
    part.b = at(to);
    if (curve) {
        part.t0 = t0 + from * (t1 - t0);
        part.t1 = t0 + to * (t1 - t0);
    }
    return part;
}

Vec2 DrawingProjection::toView(const ViewProjection& view, const Vec3& p) {
    const Basis basis = makeBasis(view);
    const Vec3 off = p - view.origin;
    return {off.dot(basis.right), off.dot(basis.upn)};
}

std::pair<Vec3, Vec3> DrawingProjection::axes(const ViewProjection& view) {
    const Basis basis = makeBasis(view);
    return {basis.right, basis.upn};
}

ViewProjection DrawingProjection::standardView(StandardView view) {
    switch (view) {
        case StandardView::Front:  // from the front (-Y), looking along +Y; Z is up
            return {Vec3(0, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1)};
        case StandardView::Top:  // look along -Z; Y is up
            return {Vec3(0, 0, 0), Vec3(0, 0, -1), Vec3(0, 1, 0)};
        case StandardView::Right:  // look along -X; Z is up
            return {Vec3(0, 0, 0), Vec3(-1, 0, 0), Vec3(0, 0, 1)};
        case StandardView::Isometric:  // look from (+,+,+) toward the origin
            return {Vec3(0, 0, 0), Vec3(-1, -1, -1), Vec3(0, 0, 1)};
    }
    return {};
}

}  // namespace hz::model
