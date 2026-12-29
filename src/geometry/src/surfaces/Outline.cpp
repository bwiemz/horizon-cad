// The outlines of typed surfaces, in closed form, and the fit of those with none. See Outline.h.

#include "horizon/geometry/surfaces/Outline.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "../intersect/Fit.h"
#include "OutlineFit.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"

namespace hz::geo {

namespace {

using detail::fittedOutline;
using detail::kOutlineShare;
using detail::OutlinePlace;
using detail::OutlineStretch;
using detail::ViewAxes;
using intersect::UvBox;
using intersect::detail::hermite;
using intersect::detail::hermiteSlope;
using intersect::detail::Knot;
using math::kHalfPi;
using math::kPi;
using math::kTwoPi;
using math::Vec2;
using math::Vec3;

/// A direction this fraction of the tolerance from a special one, over the surface, is taken as
/// that: what is drawn is then so much off at most.
constexpr double kSpecial = 0.05;

/// A span of a fit is halved this often at most: past it the parameter's rounding is reached. No
/// fit has more places than this, whatever its tolerance.
constexpr int kMostHalvings = 48;
constexpr std::size_t kMostPlaces = 20000;
/// A place is about midway between two where it is no nearer to one than this part of its way to
/// the other.
constexpr double kEven = 0.3;
/// The direction of an outline turns by no more than this in one span.
constexpr double kMostTurned = 1.2;
/// Where two stretches meet and the one goes on another way than the other came by more than this,
/// there is a corner.
constexpr double kCorner = 1e-9;
/// The course of an outline is in step with it to within this many times what it is fitted to.
constexpr double kCourseSlack = 8.0;

double lengthOf(const Interval& range) {
    return range.max - range.min;
}

/// How the axis of a round surface lies to the viewer.
struct Lean {
    double along;   ///< the part of the unit way to the viewer that is along the axis, signed
    double across;  ///< the part square to it
    double u;       ///< the angle round the axis that the viewer is at

    Lean(const Frame& frame, const Vec3& toViewer)
        : along(toViewer.dot(frame.z)),
          across(std::hypot(toViewer.dot(frame.x), toViewer.dot(frame.y))),
          u(std::atan2(toViewer.dot(frame.y), toViewer.dot(frame.x))) {}
};

Vec3 roundAt(const Frame& frame, double u) {
    return frame.x * std::cos(u) + frame.y * std::sin(u);
}

/// The generator at the angle @p u of a cylinder or a cone whose radius is @p r at v = 0 and grows
/// by @p slope for each unit of its axis, over @p v: its parameter is v.
Outline generatorAt(const Frame& frame, double r, double slope, double scale, double u,
                    const Interval& v) {
    const Vec3 out = roundAt(frame, u);
    const Vec3 way = (frame.z + out * slope) * scale;
    Outline line;
    line.curve = std::make_shared<LineCurve>(frame.origin + out * r, way, way.length());
    line.t0 = v.min;
    line.t1 = v.max;
    return line;
}

/// The part of a circle from @p from to @p to, or all of it.
Outline circleOf(const Frame& frame, double radius, double from = 0.0, double to = kTwoPi) {
    Outline circle;
    circle.curve = std::make_shared<CircleCurve>(frame, radius);
    circle.t0 = from;
    circle.t1 = to;
    circle.closed = to - from >= kTwoPi;
    return circle;
}

void ofCylinder(const Cylinder& c, const UvBox& box, const Vec3& toViewer, double tolerance,
                Outlines& out) {
    const Lean lean(c.frame(), toViewer);
    if (lean.across * lengthOf(box.v) * std::abs(c.axialScale()) <= tolerance) {
        out.edgeOn = true;
        return;
    }
    for (const double u : {lean.u - kHalfPi, lean.u + kHalfPi}) {
        out.curves.push_back(generatorAt(c.frame(), c.radius(), 0.0, c.axialScale(), u, box.v));
    }
}

void ofCone(const Cone& c, const UvBox& box, const Vec3& toViewer, Outlines& out) {
    // The normal cos a e(u) - sin a z is square to the way where cos(u - u0) is this.
    const Lean lean(c.frame(), toViewer);
    const double slope = std::tan(c.halfAngle());
    if (!(std::abs(slope * lean.along) < lean.across)) return;
    const double off = std::acos(slope * lean.along / lean.across);
    for (const double u : {lean.u - off, lean.u + off}) {
        out.curves.push_back(generatorAt(c.frame(), c.radius(), slope, c.axialScale(), u, box.v));
    }
}

/// The outline of a ring whose places face @p n, from the one side of its tube or the other.
///
/// The normal of an outline goes once round the viewer's plane as the outline goes round the ring,
/// so it is the parameter: at each angle one place of the tube's outer side faces that way and one
/// of its inner side. Only where the normal passes along the axis do they go fast, from one side
/// of the ring to the other.
class RingOutline {
public:
    RingOutline(const Torus& ring, const Vec3& toViewer, bool outer)
        : frame_(ring.frame()),
          major_(outer ? ring.majorRadius() : -ring.majorRadius()),
          minor_(ring.minorRadius()),
          side_(outer ? 1.0 : -1.0) {
        // A quarter turn from where the normal is square to the axis it leans to it the most.
        Vec3 most = frame_.z - toViewer * frame_.z.dot(toViewer);
        lean_ = most.length();
        most_ = most / lean_;
        level_ = most_.cross(toViewer);
    }

    /// The most that its normals lean along the axis: the sine of the angle.
    double lean() const { return lean_; }

    /// Where the normal is a turn of @p angle from the way it leans to the axis the most.
    OutlinePlace at(double angle) const {
        const double c = std::cos(angle);
        const double s = std::sin(angle);
        const Vec3 n = most_ * c + level_ * s;
        const Vec3 dn = level_ * c - most_ * s;
        const double up = n.dot(frame_.z);
        const double x = n.dot(frame_.x);
        const double y = n.dot(frame_.y);
        const double flat = std::hypot(x, y);
        const double ex = x / flat;
        const double ey = y / flat;
        // How fast the direction round the axis turns: across itself.
        const double turn = (dn.dot(frame_.y) * ex - dn.dot(frame_.x) * ey) / flat;
        const Vec3 round = frame_.x * ex + frame_.y * ey;
        const Vec3 along = (frame_.y * ex - frame_.x * ey) * turn;
        OutlinePlace place;
        place.uv = {std::atan2(side_ * ey, side_ * ex), std::atan2(up, side_ * flat)};
        place.point = frame_.origin + round * major_ + n * minor_;
        const Vec3 speed = along * major_ + dn * minor_;
        const double fast = speed.length();
        if (fast > 0.0) {
            place.way = speed / fast;
            place.turns = {turn / fast, side_ * dn.dot(frame_.z) / flat / fast};
        }
        return place;
    }

private:
    Frame frame_;
    double major_, minor_, side_;
    double lean_ = 0.0;
    Vec3 most_, level_;
};

/// The stretches of the angle from 0 to 2 pi where a ring that reaches its axis has the place that
/// RingOutline gives: between its poles.
std::vector<std::pair<double, double>> withinPoles(const Torus& ring, double lean, bool outer) {
    std::vector<std::pair<double, double>> all{{0.0, kTwoPi}};
    if (!ring.reachesAxis()) return all;
    const double pole = ring.poleAngle();
    // The place's v is the normal's angle from the level, or what that lacks of a half turn.
    const double most = std::sin(pole);
    if (outer) {
        if (pole >= kHalfPi || lean <= most) return all;
        const double from = std::acos(most / lean);
        return {{from, kPi - from}, {kPi + from, kTwoPi - from}};
    }
    if (pole <= kHalfPi || lean <= most) return {};
    const double to = std::acos(most / lean);
    return {{-to, to}, {kPi - to, kPi + to}};
}

void ofRing(const Torus& ring, const Vec3& toViewer, double tolerance, Outlines& out) {
    const Frame& frame = ring.frame();
    const double major = ring.majorRadius();
    const double minor = ring.minorRadius();
    const Lean lean(frame, toViewer);
    const double snap = kSpecial * tolerance / (std::abs(major) + minor);
    const double pole = ring.reachesAxis() ? ring.poleAngle() : kPi;
    if (lean.across <= snap) {
        // Along its axis: the outer and the inner rim.
        out.curves.push_back(circleOf(frame, major + minor));
        if (!ring.reachesAxis()) out.curves.push_back(circleOf(frame, major - minor));
        return;
    }
    if (std::abs(lean.along) <= snap) {
        // Square to its axis: the tube cut through on either side, and the two circles that it is
        // highest and lowest along.
        for (const double u : {lean.u - kHalfPi, lean.u + kHalfPi}) {
            const Vec3 round = roundAt(frame, u);
            const Frame across{frame.origin + round * major, round, frame.z, round.cross(frame.z)};
            const double half = std::min(pole, kHalfPi);
            out.curves.push_back(circleOf(across, minor, -half, half));
            if (!ring.reachesAxis()) {
                out.curves.push_back(circleOf(across, minor, kHalfPi, 3.0 * kHalfPi));
            } else if (pole > kHalfPi) {
                out.curves.push_back(circleOf(across, minor, kHalfPi, pole));
                out.curves.push_back(circleOf(across, minor, -pole, -kHalfPi));
            }
        }
        if (!(major > 0.0)) return;
        for (const double side : {1.0, -1.0}) {
            Frame level = frame;
            level.origin = frame.origin + frame.z * (side * minor);
            out.curves.push_back(circleOf(level, major, lean.u - kHalfPi, lean.u + kHalfPi));
            out.curves.push_back(circleOf(level, major, lean.u + kHalfPi, lean.u + 3.0 * kHalfPi));
        }
        return;
    }
    for (const bool outer : {true, false}) {
        const auto followed = std::make_shared<const RingOutline>(ring, toViewer, outer);
        for (const auto& [from, to] : withinPoles(ring, followed->lean(), outer)) {
            // Cut where it goes fast, or a span might pass over that.
            std::vector<double> cuts{from};
            for (int k = static_cast<int>(std::floor(from / kHalfPi)) + 1; k * kHalfPi < to; ++k) {
                if (k * kHalfPi > from) cuts.push_back(k * kHalfPi);
            }
            cuts.push_back(to);
            std::vector<OutlineStretch> stretches;
            for (std::size_t i = 1; i < cuts.size(); ++i) {
                const double a = cuts[i - 1];
                const double b = cuts[i];
                OutlineStretch stretch;
                stretch.at = [followed, a, b](double f) { return followed->at(a + (b - a) * f); };
                stretches.push_back(std::move(stretch));
            }
            const bool closed = to - from >= kTwoPi;
            Outline curve = fittedOutline(stretches, closed, kOutlineShare * tolerance, nullptr);
            if (curve.curve != nullptr) out.curves.push_back(std::move(curve));
        }
    }
}

/// How far off @p p is from the cubic from @p a to @p b, about the fraction @p f of the way.
double offCubic(const Knot<Vec3>& a, const Knot<Vec3>& b, const Vec3& p, double f) {
    const double h = b.t - a.t;
    for (int k = 0; k < 4; ++k) {
        const Vec3 d = hermiteSlope(a, b, f);
        const double dd = d.dot(d);
        if (!(dd > 0.0)) break;
        f = std::clamp(f + (p - hermite(a, b, f)).dot(d) / dd / h, 0.0, 1.0);
    }
    return (hermite(a, b, f) - p).length();
}

/// Puts together the cubics of a fit, each by its length along the curve.
class Fitter {
public:
    /// @p surface, where the course on it is wanted too, is what that is on.
    Fitter(double tolerance, const Surface* surface) : tolerance_(tolerance), surface_(surface) {}

    /// Adds the stretch between two of its places, to be @p from on from the last one added.
    void follow(const OutlineStretch& stretch, double fromPart, const OutlinePlace& from,
                double toPart, const OutlinePlace& to, int halvings) {
        if (halvings < kMostHalvings && points.size() < kMostPlaces) {
            const auto [part, middle] = between(stretch, fromPart, from, toPart, to);
            // Its middle is where a cubic strays the most from an arc, but not from what turns
            // faster on one side of it.
            if (part > fromPart && part < toPart &&
                (!keeps(from, middle, to) ||
                 !keeps(from, between(stretch, fromPart, from, part, middle).second, to) ||
                 !keeps(from, between(stretch, part, middle, toPart, to).second, to))) {
                follow(stretch, fromPart, from, part, middle, halvings + 1);
                follow(stretch, part, middle, toPart, to, halvings + 1);
                return;
            }
        }
        add(from, to);
    }

    static OutlinePlace placeAt(const OutlineStretch& stretch, double part) {
        const double f = stretch.backward ? 1.0 - part : part;
        OutlinePlace place = stretch.at(f);
        if (!(place.way.length() > 0.5)) {
            // None can be told right there: the way to a place beside it.
            const double beside = f < 0.5 ? 1e-6 : -1e-6;
            const Vec3 step = (stretch.at(f + beside).point - place.point) * (beside > 0 ? 1 : -1);
            const double length = step.length();
            if (length > 0.0) place.way = step / length;
        }
        if (stretch.backward) {
            place.way = -place.way;
            place.turns = place.turns * -1.0;
        }
        place.uv = place.uv + stretch.shift;
        return place;
    }

    std::vector<Knot<Vec3>> points;
    std::vector<Knot<Vec2>> course;

private:
    /// A place about midway between two, in space: a stretch may run most of its way in a small
    /// part of its parameter, as it does past a pole.
    static std::pair<double, OutlinePlace> between(const OutlineStretch& stretch, double fromPart,
                                                   const OutlinePlace& from, double toPart,
                                                   const OutlinePlace& to) {
        double lo = fromPart;
        double hi = toPart;
        while (true) {
            const double part = 0.5 * (lo + hi);
            OutlinePlace middle = placeAt(stretch, part);
            const double before = (middle.point - from.point).length();
            const double after = (to.point - middle.point).length();
            const bool early = before < kEven * after;
            const bool late = after < kEven * before;
            if (!(early || late) || !(part > lo) || !(part < hi)) return {part, middle};
            (early ? lo : hi) = part;
        }
    }

    /// The length of the arc of a circle that has the two places' chord and turns as they do, as a
    /// cubic goes round it best.
    static double lengthBetween(const OutlinePlace& a, const OutlinePlace& b) {
        const double turned = turnBetween(a, b);
        const double c = std::cos(0.25 * turned);
        return (b.point - a.point).length() / (c * c);
    }
    static double turnBetween(const OutlinePlace& a, const OutlinePlace& b) {
        return std::atan2(a.way.cross(b.way).length(), a.way.dot(b.way));
    }

    bool keeps(const OutlinePlace& from, const OutlinePlace& middle, const OutlinePlace& to) const {
        const double before = (middle.point - from.point).length();
        const double after = (to.point - middle.point).length();
        if (std::max(before, after) <= tolerance_) return true;
        if (turnBetween(from, middle) + turnBetween(middle, to) > kMostTurned) return false;
        const Knot<Vec3> a{0.0, from.point, from.way};
        const Knot<Vec3> b{lengthBetween(from, to), to.point, to.way};
        if (!(b.t > 0.0)) return false;
        const double f = before / (before + after);
        if (offCubic(a, b, middle.point, f) > tolerance_) return false;
        if (surface_ == nullptr) return true;
        // Its course need only show the way, but beside a pole it may lose it.
        const Vec2 uv = hermite(Knot<Vec2>{0.0, from.uv, from.turns}, {b.t, to.uv, to.turns}, f);
        return (surface_->evaluate(uv.x, uv.y) - hermite(a, b, f)).length() <=
               kCourseSlack * tolerance_;
    }

    void add(const OutlinePlace& from, const OutlinePlace& to) {
        const double length = lengthBetween(from, to);
        const double start = points.empty() ? 0.0 : points.back().t;
        const double t = start + length;
        if (!(t > start)) return;
        if (points.empty()) {
            points.push_back({0.0, from.point, from.way});
            course.push_back({0.0, from.uv, from.turns});
        } else if ((points.back().slope - from.way).length() > kCorner) {
            points.push_back({start, points.back().value, from.way});
            course.push_back({start, course.back().value, from.turns});
        }
        points.push_back({t, to.point, to.way});
        course.push_back({t, to.uv, to.turns});
    }

    double tolerance_;
    const Surface* surface_;
};

}  // namespace

math::Vec2 Outline::at(const Surface& surface, double t) const {
    return course != nullptr ? course->evaluate(t) : surface.invert(curve->evaluate(t));
}

detail::ViewAxes::ViewAxes(const Vec3& toViewer) {
    const Frame frame = Frame::fromAxis({0.0, 0.0, 0.0}, toViewer);
    right = frame.x;
    up = frame.y;
}

Outline detail::fittedOutline(const std::vector<OutlineStretch>& stretches, bool closed,
                              double tolerance, const Surface* surface) {
    Fitter fitter(tolerance, surface);
    for (const OutlineStretch& stretch : stretches) {
        fitter.follow(stretch, 0.0, Fitter::placeAt(stretch, 0.0), 1.0,
                      Fitter::placeAt(stretch, 1.0), 0);
    }
    Outline out;
    if (fitter.points.size() < 2) return out;
    if (closed) fitter.points.back().value = fitter.points.front().value;
    out.t0 = fitter.points.front().t;
    out.t1 = fitter.points.back().t;
    out.closed = closed;
    out.curve = intersect::detail::splineOf(fitter.points);
    if (surface != nullptr) out.course = intersect::detail::splineOf(fitter.course);
    return out;
}

Outlines outlinesOf(const Surface& surface, const UvBox& box, const Vec3& toViewer,
                    const math::ModelTolerance& tolerance) {
    Outlines out;
    switch (surface.kind()) {
        case SurfaceKind::Plane: {
            const auto& plane = static_cast<const Plane&>(surface);
            const double wide =
                std::hypot(lengthOf(box.u), lengthOf(box.v)) * std::abs(plane.scale());
            const Vec3 normal = plane.frame().x.cross(plane.frame().y);
            out.edgeOn = std::abs(normal.dot(toViewer)) * wide <= tolerance.linear;
            break;
        }
        case SurfaceKind::Cylinder:
            ofCylinder(static_cast<const Cylinder&>(surface), box, toViewer, tolerance.linear, out);
            break;
        case SurfaceKind::Cone:
            ofCone(static_cast<const Cone&>(surface), box, toViewer, out);
            break;
        case SurfaceKind::Sphere: {
            const auto& ball = static_cast<const Sphere&>(surface);
            out.curves.push_back(circleOf(
                Frame::fromAxis(ball.frame().origin, toViewer, ball.frame().x), ball.radius()));
            break;
        }
        case SurfaceKind::Torus:
            ofRing(static_cast<const Torus&>(surface), toViewer, tolerance.linear, out);
            break;
        case SurfaceKind::Nurbs:
            return detail::outlinesOfSpline(static_cast<const NurbsSurface&>(surface), box,
                                            toViewer, tolerance);
    }
    return out;
}

}  // namespace hz::geo
