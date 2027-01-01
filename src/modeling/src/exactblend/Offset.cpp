#include "Offset.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "Across.h"
#include "Through.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SurfaceRecognition.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How far a fit stands off at most what it is of, as a part of the tolerance, and how far its
/// normal is turned, in radians: as a blend's own.
constexpr double kShare = 0.02;
constexpr double kAngle = 0.2 * kSmooth;
/// How many places along each parameter tell whether a B-spline is too round to be moved.
constexpr int kLooks = 9;
/// Steps of Newton's method to the nearest place of a B-spline.
constexpr int kNewton = 20;
constexpr double kRounding = 1e-14;
/// How often a step that takes it farther is halved.
constexpr int kHalvings = 8;
/// How far past an end of a B-spline that is looked for on what it goes on as, as a part of it.
constexpr double kMostPast = 0.5;
/// How far off a plane, or another kind of surface, a B-spline may be to be one: a part of the
/// tolerance.
constexpr double kOffAKind = 0.05;
/// Of the longer of a surface's derivatives, how much across the other is nothing: at a pole.
constexpr double kPole = 1e-9;

/// Whether du x dv of a surface about @p frame points from its axis or its centre.
double outOf(const geo::Frame& frame) {
    return frame.x.cross(frame.y).dot(frame.z) > 0.0 ? 1.0 : -1.0;
}

/// How far from its axis @p cone is at @p v, less than 0 past its tip.
double radiusAt(const geo::Cone& cone, double v) {
    return cone.radius() + cone.axialScale() * v * std::tan(cone.halfAngle());
}

Offset gone() {
    Offset offset;
    offset.isGone = true;
    return offset;
}

Offset refused(std::string why) {
    Offset offset;
    offset.problem = std::move(why);
    return offset;
}

template <class Made, class... Args>
Offset made(Args&&... args) {
    Offset offset;
    offset.surface = std::make_shared<Made>(std::forward<Args>(args)...);
    return offset;
}

/// Whether a surface goes two ways where its derivatives are @p du and @p dv, as it doesn't at a
/// pole: but for rounding, they are none there, or along one another.
bool hasWays(const Vec3& du, const Vec3& dv) {
    const double most = std::max(du.length(), dv.length());
    return du.cross(dv).length() > kPole * most * most;
}

/// A B-spline moved along its normals.
class Moved {
public:
    Moved(const geo::NurbsSurface& surface, double by) : m_surface(surface), m_by(by) {}

    /// The place at (@p u, @p v), past the surface's ends on what it goes on as there; and how much
    /// longer a step across it is there than on the surface, the least of all ways across: less
    /// than 0 where it is folded.
    struct Place {
        geo::SurfacePoint at;
        double least = 1.0;
        bool isThere = true;
    };

    Place at(double u, double v) const {
        const auto s = m_surface.continued(u, v);
        if (!s) return {{}, 0.0, false};
        const Vec3 across = s->du.cross(s->dv);
        const double length = across.length();
        const bool isPole = !hasWays(s->du, s->dv);
        const Vec3 normal = isPole ? m_surface.normal(u, v) : across / length;
        Place place;
        place.at.point = s->point + normal * m_by;
        if (isPole) {
            place.isThere = normal.length() > 0.5;
            return place;  // at a pole: no derivatives to go by
        }
        const auto slope = [&](const Vec3& by) { return (by - normal * by.dot(normal)) / length; };
        const Vec3 nu = slope(s->duu.cross(s->dv) + s->du.cross(s->duv));
        const Vec3 nv = slope(s->duv.cross(s->dv) + s->du.cross(s->dvv));
        place.at.du = s->du + nu * m_by;
        place.at.dv = s->dv + nv * m_by;
        // The two curvatures, from the two forms.
        const double e = s->du.dot(s->du);
        const double f = s->du.dot(s->dv);
        const double g = s->dv.dot(s->dv);
        const double l = s->duu.dot(normal);
        const double m = s->duv.dot(normal);
        const double n = s->dvv.dot(normal);
        const double both = e * g - f * f;
        const double mean = (l * g - 2.0 * m * f + n * e) / (2.0 * both);
        const double product = (l * n - m * m) / both;
        const double apart = std::sqrt(std::max(mean * mean - product, 0.0));
        place.least = 1.0 - std::max(m_by * (mean + apart), m_by * (mean - apart));
        return place;
    }

private:
    const geo::NurbsSurface& m_surface;
    double m_by;
};

/// How a B-spline moved by @p by is folded within its own part of @p box: at how many of the
/// places looked at, and how many those are; none at all where it comes to a point.
struct Folds {
    std::size_t folded = 0;
    std::size_t looked = 0;
    bool isPointed = false;
};

Folds foldsOf(const geo::NurbsSurface& surface, double by, const geo::intersect::UvBox& box) {
    const Moved moved(surface, by);
    const auto partOf = [](const geo::Interval& all, const geo::Interval& part, bool closes) {
        const geo::Interval both{std::max(all.min, part.min), std::min(all.max, part.max)};
        return closes || !(both.max > both.min) ? all : both;
    };
    const geo::Interval u = partOf(surface.uRange(), box.u, surface.closedU());
    const geo::Interval v = partOf(surface.vRange(), box.v, surface.closedV());
    Folds folds;
    for (int i = 0; i < kLooks; ++i) {
        for (int j = 0; j < kLooks; ++j) {
            const double s = u.min + (u.max - u.min) * i / (kLooks - 1);
            const double t = v.min + (v.max - v.min) * j / (kLooks - 1);
            const Moved::Place place = moved.at(s, t);
            if (!place.isThere) folds.isPointed = true;
            const geo::SurfacePoint is = surface.evaluateWithDerivatives(s, t);
            if (!hasWays(is.du, is.dv)) continue;
            ++folds.looked;
            if (!(place.least > 1e-9)) ++folds.folded;
        }
    }
    return folds;
}

/// Whether all of @p surface is at one point at the start of v, or at the end of it, or of u.
bool isPole(const geo::NurbsSurface& surface, bool alongV, bool atEnd) {
    const std::vector<std::vector<Vec3>>& points = surface.controlPoints();
    const std::size_t rows = points.size();
    const std::size_t columns = points.front().size();
    const std::size_t end = !atEnd ? 0 : (alongV ? columns : rows) - 1;
    const auto pointAt = [&](std::size_t i) { return alongV ? points[i][end] : points[end][i]; };
    for (std::size_t i = 1; i < (alongV ? rows : columns); ++i) {
        if (pointAt(i).distanceTo(pointAt(0)) > kPole * pointAt(0).length()) return false;
    }
    return true;
}

/// @p part of @p surface along v, or along u, where it goes past no pole: there it would be on what
/// is there turned over. Nothing where one is as sharp as a cone's tip, by which it folds however
/// little it is moved, or comes apart.
std::optional<geo::Interval> upToPoles(const geo::NurbsSurface& surface, geo::Interval part,
                                       bool alongV) {
    const geo::Interval all = alongV ? surface.vRange() : surface.uRange();
    const geo::Interval across = alongV ? surface.uRange() : surface.vRange();
    for (const bool atEnd : {false, true}) {
        const double end = atEnd ? all.max : all.min;
        if ((atEnd ? part.max < end : part.min > end) || !isPole(surface, alongV, atEnd)) continue;
        const auto normalAt = [&](int look) {
            const double at = across.min + (across.max - across.min) * look / (kLooks - 1);
            return alongV ? surface.normal(at, end) : surface.normal(end, at);
        };
        const Vec3 first = normalAt(0);
        for (int look = 1; look < kLooks; ++look) {
            if (first.distanceTo(normalAt(look)) > kSmooth) return std::nullopt;
        }
        (atEnd ? part.max : part.min) = end;
    }
    return part;
}

Offset offsetOf(const geo::NurbsSurface& surface, double by, const geo::intersect::UvBox& box,
                const math::ModelTolerance& tolerance) {
    const Folds folds = foldsOf(surface, by, box);
    if (folds.isPointed) return refused("it comes to a point");
    if (folds.looked == 0) return refused("it has no size");
    if (folds.folded == folds.looked) return gone();
    if (folds.folded > 0) return refused("it is too round in places");
    const std::optional<geo::Interval> partU = upToPoles(surface, box.u, false);
    const std::optional<geo::Interval> partV = upToPoles(surface, box.v, true);
    if (!partU || !partV) return refused("it comes to a sharp point");
    const Course alongU = courseOff(surface, true, *partU);
    const Course alongV = courseOff(surface, false, *partV);
    const Moved moved(surface, by);
    Offset offset;
    offset.surface = surfaceThrough([&](double s, double t) { return moved.at(s, t).at; }, alongU,
                                    alongV, kShare * tolerance.linear, kAngle);
    if (!offset.surface) offset.problem = "it could not be followed closely enough";
    return offset;
}

/// A point by an axis or a centre: how far from the axis it is, and in which direction, and how far
/// along.
struct Polar {
    double across = 0.0, along = 0.0;
    Vec3 out;  ///< of no length on the axis

    Polar(const geo::Frame& frame, const Vec3& at) {
        const Vec3 from = at - frame.origin;
        along = from.dot(frame.z);
        const Vec3 off = from - frame.z * along;
        across = off.length();
        if (across > 0.0) out = off / across;
    }
};

/// The parameter @p t in @p range, or past an end of it by no more than @p more of it.
double heldIn(double t, const geo::Interval& range, double more) {
    const double by = more * (range.max - range.min);
    return std::clamp(t, range.min - by, range.max + by);
}

/// The place of @p surface nearest @p at, from @p near: of what it goes on as past its ends too,
/// where it @p goesOn.
Vec2 nearestTo(const geo::NurbsSurface& surface, const Vec3& at, const Vec2& near, bool goesOn) {
    const geo::Interval u = surface.uRange();
    const geo::Interval v = surface.vRange();
    const double more = goesOn ? kMostPast : 0.0;
    const auto held = [&](const Vec2& to) {
        return Vec2(surface.closedU() ? to.x : heldIn(to.x, u, more),
                    surface.closedV() ? to.y : heldIn(to.y, v, more));
    };
    const auto lookAt = [&](const Vec2& to) {
        const auto past = goesOn ? surface.continued(to.x, to.y) : std::nullopt;
        return past ? *past : surface.derivatives(to.x, to.y);
    };
    const auto isSame = [&](const Vec2& one, const Vec2& other) {
        return std::abs(one.x - other.x) <= kRounding * (u.max - u.min) &&
               std::abs(one.y - other.y) <= kRounding * (v.max - v.min);
    };
    Vec2 place = near;
    geo::SurfaceDerivatives s = lookAt(place);
    for (int step = 0; step < kNewton; ++step) {
        const Vec3 off = s.point - at;
        const double fu = off.dot(s.du);
        const double fv = off.dot(s.dv);
        double a = s.du.dot(s.du) + off.dot(s.duu);
        double b = s.du.dot(s.dv) + off.dot(s.duv);
        double c = s.dv.dot(s.dv) + off.dot(s.dvv);
        if (!(a > 0.0 && a * c - b * b > 0.0)) {  // not where the distance curves up
            a = s.du.dot(s.du);
            b = s.du.dot(s.dv);
            c = s.dv.dot(s.dv);
        }
        const double both = a * c - b * b;
        if (!(both > 0.0)) break;
        const Vec2 to(place.x - (c * fu - b * fv) / both, place.y - (a * fv - b * fu) / both);
        Vec2 next = held(to);
        // Where that is past an end, it goes to the end, and to the best place along it.
        const bool isPastU = next.x != to.x;
        const bool isPastV = next.y != to.y;
        if (isPastU || isPastV) {
            const Vec2 alongV = held(Vec2(next.x, place.y - (fv + b * (next.x - place.x)) / c));
            const Vec2 alongU = held(Vec2(place.x - (fu + b * (next.y - place.y)) / a, next.y));
            const auto far = [&](const Vec2& p) {
                const Vec2 by = p - place;
                return fu * by.x + fv * by.y +
                       0.5 * (a * by.x * by.x + 2.0 * b * by.x * by.y + c * by.y * by.y);
            };
            next = isPastU && (!isPastV || far(alongV) <= far(alongU)) ? alongV : alongU;
        }
        // No farther than it comes nearer.
        geo::SurfaceDerivatives there = lookAt(next);
        const double most = off.length() + kRounding * (at.length() + s.point.length());
        for (int i = 0; i < kHalvings && (there.point - at).length() > most; ++i) {
            next = (place + next) * 0.5;
            there = lookAt(next);
        }
        const bool isThere = isSame(next, place);
        place = next;
        s = there;
        if (isThere) break;
    }
    return place;
}

}  // namespace

Offset offsetOf(const std::shared_ptr<const geo::Surface>& surface, double by,
                const geo::intersect::UvBox& box, const math::ModelTolerance& tolerance) {
    if (by == 0.0) return {surface, false, {}};
    if (surface->kind() != geo::SurfaceKind::Nurbs && isGone(*surface, by, box, tolerance)) {
        return gone();
    }
    switch (surface->kind()) {
        case geo::SurfaceKind::Plane: {
            const auto& plane = static_cast<const geo::Plane&>(*surface);
            geo::Frame frame = plane.frame();
            frame.origin = frame.origin + frame.z * (outOf(frame) * by);
            return made<geo::Plane>(frame, plane.scale());
        }
        case geo::SurfaceKind::Cylinder: {
            const auto& cylinder = static_cast<const geo::Cylinder&>(*surface);
            const double radius = cylinder.radius() + outOf(cylinder.frame()) * by;
            return made<geo::Cylinder>(cylinder.frame(), radius, cylinder.axialScale());
        }
        case geo::SurfaceKind::Cone: {
            const auto& cone = static_cast<const geo::Cone&>(*surface);
            // Along its axis, so that what is before its tip at a v, and what past it, stays so.
            const double side = radiusAt(cone, 0.5 * (box.v.min + box.v.max)) < 0.0 ? -1.0 : 1.0;
            geo::Frame frame = cone.frame();
            frame.origin =
                frame.origin - frame.z * (side * outOf(frame) * by / std::sin(cone.halfAngle()));
            return made<geo::Cone>(frame, cone.radius(), cone.halfAngle(), cone.axialScale());
        }
        case geo::SurfaceKind::Sphere: {
            const auto& sphere = static_cast<const geo::Sphere&>(*surface);
            const double radius = sphere.radius() + outOf(sphere.frame()) * by;
            return made<geo::Sphere>(sphere.frame(), radius);
        }
        case geo::SurfaceKind::Torus: {
            const auto& torus = static_cast<const geo::Torus&>(*surface);
            const double radius = torus.minorRadius() + outOf(torus.frame()) * by;
            return made<geo::Torus>(torus.frame(), torus.majorRadius(), radius);
        }
        case geo::SurfaceKind::Nurbs:
            break;
    }
    return offsetOf(static_cast<const geo::NurbsSurface&>(*surface), by, box, tolerance);
}

bool isGone(const geo::Surface& surface, double by, const geo::intersect::UvBox& box,
            const math::ModelTolerance& tolerance) {
    const auto isLeft = [&](double radius) { return radius > tolerance.linear; };
    switch (surface.kind()) {
        case geo::SurfaceKind::Plane:
        case geo::SurfaceKind::Cone:
            return false;
        case geo::SurfaceKind::Cylinder: {
            const auto& cylinder = static_cast<const geo::Cylinder&>(surface);
            return !isLeft(cylinder.radius() + outOf(cylinder.frame()) * by);
        }
        case geo::SurfaceKind::Sphere: {
            const auto& sphere = static_cast<const geo::Sphere&>(surface);
            return !isLeft(sphere.radius() + outOf(sphere.frame()) * by);
        }
        case geo::SurfaceKind::Torus: {
            const auto& torus = static_cast<const geo::Torus&>(surface);
            return !isLeft(torus.minorRadius() + outOf(torus.frame()) * by +
                           std::min(torus.majorRadius(), 0.0));
        }
        case geo::SurfaceKind::Nurbs:
            break;
    }
    const Folds folds = foldsOf(static_cast<const geo::NurbsSurface&>(surface), by, box);
    return folds.looked > 0 && folds.folded == folds.looked;
}

Standing standingOf(const geo::Surface& surface, const Vec3& at, Vec2& near) {
    switch (surface.kind()) {
        case geo::SurfaceKind::Plane: {
            const geo::Frame& frame = static_cast<const geo::Plane&>(surface).frame();
            const Vec3 way = frame.z * outOf(frame);
            return {(at - frame.origin).dot(way), way};
        }
        case geo::SurfaceKind::Cylinder: {
            const auto& cylinder = static_cast<const geo::Cylinder&>(surface);
            const Polar p(cylinder.frame(), at);
            const double out = outOf(cylinder.frame());
            return {out * (p.across - cylinder.radius()), p.out * out};
        }
        case geo::SurfaceKind::Cone: {
            const auto& cone = static_cast<const geo::Cone&>(surface);
            const Polar p(cone.frame(), at);
            const double side = radiusAt(cone, near.y) < 0.0 ? -1.0 : 1.0;
            const double out = outOf(cone.frame());
            const double cosine = std::cos(cone.halfAngle());
            const double sine = side * std::sin(cone.halfAngle());
            return {out * ((p.across - side * cone.radius()) * cosine - p.along * sine),
                    (p.out * cosine - cone.frame().z * sine) * out};
        }
        case geo::SurfaceKind::Sphere: {
            const auto& sphere = static_cast<const geo::Sphere&>(surface);
            const Vec3 from = at - sphere.frame().origin;
            const double length = from.length();
            const double out = outOf(sphere.frame());
            return {out * (length - sphere.radius()),
                    length > 0.0 ? from * (out / length) : Vec3()};
        }
        case geo::SurfaceKind::Torus: {
            const auto& torus = static_cast<const geo::Torus&>(surface);
            const Polar p(torus.frame(), at);
            const double across = p.across - torus.majorRadius();
            const double length = std::hypot(across, p.along);
            const double out = outOf(torus.frame());
            const Vec3 from = p.out * across + torus.frame().z * p.along;
            return {out * (length - torus.minorRadius()),
                    length > 0.0 ? from * (out / length) : Vec3()};
        }
        case geo::SurfaceKind::Nurbs:
            break;
    }
    const auto& spline = static_cast<const geo::NurbsSurface&>(surface);
    near = nearestTo(spline, at, near, false);
    const Vec3 way = spline.normal(near.x, near.y);
    return {(at - spline.evaluate(near.x, near.y)).dot(way), way};
}

Standing standingOffset(const geo::NurbsSurface& surface, double by, const Vec3& at, Vec2& near) {
    near = nearestTo(surface, at, near, true);
    const auto there = surface.continued(near.x, near.y);
    if (!there) return {1e300, surface.normal(near.x, near.y)};
    const Vec3 across = there->du.cross(there->dv);
    const Vec3 way =
        hasWays(there->du, there->dv) ? across / across.length() : surface.normal(near.x, near.y);
    return {(at - there->point).dot(way) - by, way};
}

std::unique_ptr<geo::Surface> kindOf(const geo::NurbsSurface& spline,
                                     const math::ModelTolerance& tolerance) {
    const double far = kOffAKind * tolerance.linear;
    std::unique_ptr<geo::Surface> kind = geo::recognize(spline, far);
    if (kind == nullptr) return nullptr;
    // Between two knots it is one polynomial over another: what is on such a surface at more places
    // than its equation has roots there is on it throughout.
    const auto places = [](const std::vector<double>& knots, const geo::Interval& range,
                           int degree) {
        std::vector<double> at = {range.min};
        const int steps = 4 * degree;
        for (std::size_t k = 1; k < knots.size(); ++k) {
            const double from = std::max(knots[k - 1], range.min);
            const double to = std::min(knots[k], range.max);
            if (!(to > from)) continue;
            for (int i = 1; i <= steps; ++i) at.push_back(from + (to - from) * i / steps);
        }
        return at;
    };
    const std::vector<double> across = places(spline.knotsV(), spline.vRange(), spline.degreeV());
    for (const double u : places(spline.knotsU(), spline.uRange(), spline.degreeU())) {
        for (const double v : across) {
            const Vec3 at = spline.evaluate(u, v);
            const Vec2 uv = kind->invert(at);
            if (!(at.distanceTo(kind->evaluate(uv.x, uv.y)) <= far)) return nullptr;
        }
    }
    return kind;
}

}  // namespace hz::model::exact
