#include "Nappe.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// How far past the apex, in parts of the patch's largest radius, its edge may be by rounding.
constexpr double kAtTheApex = 1e-9;

}  // namespace

std::optional<Nappe> Nappe::of(const Surface& s, const UvBox& box) {
    if (s.kind() != SurfaceKind::Cone) return std::nullopt;
    const auto& cone = static_cast<const Cone&>(s);
    const double slope = std::tan(cone.halfAngle());
    if (slope == 0.0 || !std::isfinite(slope)) return std::nullopt;  // a cylinder
    const double least = cone.radius() + box.v.min * cone.axialScale() * slope;
    const double most = cone.radius() + box.v.max * cone.axialScale() * slope;
    const double larger = std::abs(least) > std::abs(most) ? least : most;
    const double smaller = std::abs(least) > std::abs(most) ? most : least;
    if (!std::isfinite(larger) || !std::isfinite(smaller) || larger == 0.0) return std::nullopt;
    const double side = larger < 0.0 ? -1.0 : 1.0;
    const double size = std::max(std::abs(larger), std::abs(cone.radius()));
    if (side * smaller < -kAtTheApex * size) return std::nullopt;
    return Nappe(cone, side);
}

Nappe::Nappe(const Cone& cone, double side)
    : frame_(cone.frame()),
      radius_(cone.radius()),
      slope_(std::tan(cone.halfAngle())),
      secant_(std::sqrt(1.0 + slope_ * slope_)),
      axialScale_(cone.axialScale()),
      side_(side),
      sign_((frame_.x.cross(frame_.y).dot(frame_.z) < 0.0 ? -1.0 : 1.0) *
            (axialScale_ < 0.0 ? -1.0 : 1.0)),
      tip_(-radius_ / (axialScale_ * slope_)) {}

Nappe::Place Nappe::placeOf(const Vec3& p) const {
    const Vec3 d = p - frame_.origin;
    const double radial = std::hypot(d.dot(frame_.x), d.dot(frame_.y));
    const double out = side_ * (radius_ + d.dot(frame_.z) * slope_);
    // The generator runs by |slope| outward for each unit of height: the height from the apex is
    // out / |slope|.
    return {radial, out, (radial * std::abs(slope_) + out / std::abs(slope_)) / secant_};
}

double Nappe::distance(const Vec3& p) const {
    const Place at = placeOf(p);
    if (at.along < 0.0) return sign_ * std::hypot(at.radial, at.out / slope_);
    return sign_ * (at.radial - at.out) / secant_;
}

Vec3 Nappe::gradient(const Vec3& p) const {
    const Place at = placeOf(p);
    const Vec3 d = p - frame_.origin;
    // The way from the apex along the axis that the nappe opens.
    const Vec3 opens = frame_.z * (side_ * (slope_ < 0.0 ? -1.0 : 1.0));
    Vec3 out = frame_.x * d.dot(frame_.x) + frame_.y * d.dot(frame_.y);
    if (at.along < 0.0) {
        out += opens * (at.out / std::abs(slope_));
    } else {
        if (at.radial > 0.0) out = out * (1.0 / at.radial);
        out -= opens * std::abs(slope_);
    }
    const double length = out.length();
    return length > 0.0 ? out * (sign_ / length) : Vec3{};
}

Vec2 Nappe::foot(const Vec3& p) const {
    const Place at = placeOf(p);
    const Vec3 d = p - frame_.origin;
    // Where the signed radius is below zero the nappe's points are across the axis from (cos u,
    // sin u).
    double u = std::atan2(side_ * d.dot(frame_.y), side_ * d.dot(frame_.x));
    if (u < 0.0) u += 2.0 * std::numbers::pi;
    if (at.along <= 0.0) return {u, tip_};
    // The height from the apex, on the side of it the nappe is on.
    const double height = at.along / secant_ * side_ * (slope_ < 0.0 ? -1.0 : 1.0);
    return {u, tip_ + height / axialScale_};
}

double Nappe::reach(double tolerance) const {
    return tolerance * secant_;
}

Interval Nappe::within(const Interval& v) const {
    const bool above = (side_ < 0.0) == (slope_ * axialScale_ < 0.0);
    return above ? Interval{std::max(v.min, tip_), v.max} : Interval{v.min, std::min(v.max, tip_)};
}

}  // namespace hz::geo::intersect::detail
