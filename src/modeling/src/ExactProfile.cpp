#include "ExactProfile.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

#include "Gauss.h"
#include "ProfileCurves.h"
#include "SketchSplines.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

Vec2 flat(const Vec3& p) {
    return {p.x, p.y};
}

/// Twice the area that @p spline sweeps about the origin from its start to its end, as good as
/// exactly.
double twiceSweptArea(const geo::NurbsCurve& spline) {
    double sum = 0.0;
    double from = spline.tMin();
    const auto add = [&](double t, double counts) {
        sum += counts * flat(spline.evaluate(t)).cross(flat(spline.derivative(t)));
    };
    for (const double knot : spline.knots()) {
        if (!(knot > from)) continue;
        const double middle = 0.5 * (from + knot);
        gaussBetween(from, middle, add);
        gaussBetween(middle, knot, add);
        from = knot;
    }
    return sum;
}

/// The loop @p loop chains, its corners in order: the first curve's start, then each curve's end
/// as the chain runs it, the last closing on the first's start. Nullopt with @p why for a curve
/// it cannot take.
std::optional<Loop> chained(const ProfileValidationResult& loop, std::string* why) {
    const auto refuse = [why](std::string reason) -> std::optional<Loop> {
        if (why) *why = std::move(reason);
        return std::nullopt;
    };
    Loop out;
    const auto& edges = loop.orderedEdges;
    if (edges.size() != loop.edgeSources.size()) return refuse("its profile lost track of a curve");
    out.curves.reserve(edges.size());
    Vec2 chainEnd;
    for (size_t k = 0; k < edges.size(); ++k) {
        std::optional<LoopCurve> drawn = curveOf(*edges[k], why);
        if (!drawn) return std::nullopt;
        LoopCurve& c = *drawn;
        c.source = loop.edgeSources[k];
        if (c.kind == LoopCurve::Kind::Circle && edges.size() != 1) {
            return refuse("a circle is joined to other curves");
        }
        c.isWhole = edges.size() == 1 && c.curved() && c.kind != LoopCurve::Kind::Arc;
        const Vec2 s = c.start;
        const Vec2 e = c.end;
        // Each curve continues the chain from the end the one before it reached: run backwards
        // where its end is the nearer.
        const bool reversed = k > 0 && (chainEnd - e).length() < (chainEnd - s).length();
        c.forward = !c.curved() || !reversed;
        c.start = k == 0 ? s : chainEnd;
        c.end = reversed ? s : e;
        chainEnd = c.end;
        out.curves.push_back(std::move(c));
    }
    if (out.curves.empty()) return refuse("its profile has an empty loop");
    out.curves.back().end = out.curves.front().start;
    for (const LoopCurve& c : out.curves) {
        if (c.kind == LoopCurve::Kind::Line && !((c.end - c.start).length() > 0.0)) {
            return refuse("a line of the profile at " + describePoint(c.start) + " has no length");
        }
    }
    return out;
}

/// @p loop with its material on its left: counter-clockwise for an outer loop, clockwise for a
/// hole. Nullopt with @p why where it encloses no area.
std::optional<Loop> oriented(const ProfileValidationResult& from, bool hole, std::string* why) {
    auto loop = chained(from, why);
    if (!loop) return std::nullopt;
    double twice = 0.0;
    for (const LoopCurve& c : loop->curves) twice += twiceSweptArea(c);
    if (!(std::abs(twice) > 0.0) || !std::isfinite(twice)) {
        if (why) {
            *why = "a loop of the profile at " + describePoint(loop->curves.front().start) +
                   " encloses no area";
        }
        return std::nullopt;
    }
    if ((twice > 0.0) == hole) reverse(*loop);
    return loop;
}

}  // namespace

double twiceSweptArea(const LoopCurve& curve) {
    if (!curve.curved()) return curve.start.x * curve.end.y - curve.end.x * curve.start.y;
    if (curve.kind == LoopCurve::Kind::Spline) {
        return twiceSweptArea(*curve.spline) * (curve.forward ? 1.0 : -1.0);
    }
    if (curve.kind == LoopCurve::Kind::Ellipse) {
        // As for a circle: center x (its step), and major x minor for each radian.
        const Vec2 from = curve.ownPoint(curve.ownAt(0.0)), to = curve.ownPoint(curve.ownAt(1.0));
        return curve.center.cross(to - from) +
               curve.major.cross(curve.minor) * (curve.forward ? curve.sweep : -curve.sweep);
    }
    // Along the circle from angle a to b (b - a the signed sweep): r cx (sin b - sin a)
    // - r cy (cos b - cos a) + r^2 (b - a).
    const double a = curve.forward ? curve.ownStart : curve.ownStart + curve.sweep;
    const double b = curve.forward ? curve.ownStart + curve.sweep : curve.ownStart;
    const double r = curve.radius;
    return r * curve.center.x * (std::sin(b) - std::sin(a)) -
           r * curve.center.y * (std::cos(b) - std::cos(a)) + r * r * (b - a);
}

std::optional<LoopCurve> curveOf(const draft::DraftEntity& entity, std::string* why) {
    const auto refuse = [why](std::string reason) -> std::optional<LoopCurve> {
        if (why) *why = std::move(reason);
        return std::nullopt;
    };
    LoopCurve c;
    if (const auto* line = dynamic_cast<const draft::DraftLine*>(&entity)) {
        c.start = line->start();
        c.end = line->end();
        return c;
    }
    if (const auto* arc = dynamic_cast<const draft::DraftArc*>(&entity)) {
        c.kind = LoopCurve::Kind::Arc;
        c.center = arc->center();
        c.radius = arc->radius();
        c.ownStart = arc->startAngle();
        c.sweep = arc->sweepAngle();
        c.start = arc->startPoint();
        c.end = arc->endPoint();
    } else if (const auto* circle = dynamic_cast<const draft::DraftCircle*>(&entity)) {
        c.kind = LoopCurve::Kind::Circle;
        c.center = circle->center();
        c.radius = circle->radius();
        c.sweep = math::kTwoPi;
        c.start = c.end = c.ownStartPoint();
    } else if (const auto* ellipse = dynamic_cast<const draft::DraftEllipse*>(&entity)) {
        c.kind = LoopCurve::Kind::Ellipse;
        const double turned = ellipse->rotation();
        c.center = ellipse->center();
        c.major = Vec2(std::cos(turned), std::sin(turned)) * ellipse->semiMajor();
        c.minor = Vec2(-std::sin(turned), std::cos(turned)) * ellipse->semiMinor();
        c.ownStart = ellipse->start();
        c.sweep = ellipse->sweep();
        c.start = c.ownStartPoint();
        c.end = ellipse->isWhole() ? c.start : c.ownEndPoint();
    } else if (const auto* spline = dynamic_cast<const draft::DraftSpline*>(&entity)) {
        const auto drawn = spline->curve();
        if (!drawn) return refuse("a spline of the profile has too few points");
        c.kind = LoopCurve::Kind::Spline;
        c.spline = std::make_shared<const geo::NurbsCurve>(
            fromZeroToOne(drawn->segment(drawn->tMin(), drawn->tMax())));
        c.sweep = 1.0;
        c.start = c.ownStartPoint();
        c.end = c.ownEndPoint();
    } else {
        return refuse(std::string("its profile has a curve that a face cannot be swept along: ") +
                      kindOf(entity));
    }
    if (c.isRound() && !(c.radius > 0.0 && std::isfinite(c.radius))) {
        return refuse("an arc of the profile at " + describePoint(c.center) + " has no radius");
    }
    return c;
}

void reverse(Loop& loop) {
    loop.againstChain = !loop.againstChain;
    std::reverse(loop.curves.begin(), loop.curves.end());
    for (LoopCurve& c : loop.curves) {
        std::swap(c.start, c.end);
        if (c.curved()) c.forward = !c.forward;
    }
}

double cornerGap(const Loop& loop, std::size_t j) {
    const std::size_t m = loop.curves.size();
    const LoopCurve& leaving = loop.curves[j];
    const LoopCurve& reaching = loop.curves[(j + m - 1) % m];
    const Vec2 corner = leaving.start;
    double gap = 0.0;
    if (leaving.curved()) {
        const Vec2 own = leaving.forward ? leaving.ownStartPoint() : leaving.ownEndPoint();
        gap = std::max(gap, (own - corner).length());
    }
    if (reaching.curved()) {
        const Vec2 own = reaching.forward ? reaching.ownEndPoint() : reaching.ownStartPoint();
        gap = std::max(gap, (own - corner).length());
    }
    return gap;
}

Vec2 LoopCurve::ownPoint(double t) const {
    switch (kind) {
        case Kind::Line:
            break;
        case Kind::Arc:
        case Kind::Circle:
            return {center.x + radius * std::cos(t), center.y + radius * std::sin(t)};
        case Kind::Ellipse:
            return center + major * std::cos(t) + minor * std::sin(t);
        case Kind::Spline:
            return flat(spline->evaluate(t));
    }
    return start;
}

Vec2 LoopCurve::ownRun(double t) const {
    switch (kind) {
        case Kind::Line:
            break;
        case Kind::Arc:
        case Kind::Circle:
            return Vec2(-std::sin(t), std::cos(t)) * radius;
        case Kind::Ellipse:
            return minor * std::cos(t) - major * std::sin(t);
        case Kind::Spline:
            return flat(spline->derivative(t));
    }
    return end - start;
}

std::vector<double> LoopCurve::turnsAlong(const Vec2& way) const {
    if (kind == Kind::Line) return {};
    if (kind == Kind::Spline) return exact::turnsAlong(*spline, way);
    // Where it is farthest that way, and half a turn on.
    const double farthest = kind == Kind::Ellipse ? std::atan2(way.dot(minor), way.dot(major))
                                                  : std::atan2(way.y, way.x);
    std::vector<double> turns;
    const double first = ownStart + std::remainder(farthest - ownStart, math::kPi);
    for (double t = first <= ownStart ? first + math::kPi : first; t < ownStart + sweep;
         t += math::kPi) {
        turns.push_back(t);
    }
    return turns;
}

Vec2 LoopCurve::ownStartPoint() const {
    return curved() ? ownPoint(ownStart) : start;
}

Vec2 LoopCurve::ownEndPoint() const {
    return curved() ? ownPoint(ownStart + sweep) : end;
}

void LoopCurve::startAt(double t) {
    if (kind == Kind::Spline) {
        spline =
            std::make_shared<const geo::NurbsCurve>(fromZeroToOne(roundOf(*spline, t, t + 1.0)));
    } else {
        ownStart = t;
    }
    start = end = ownStartPoint();
}

Course<geo::Curve2D> LoopCurve::pcurve(bool along) const {
    Course<geo::Curve2D> out;
    if (!curved()) {
        out.curve = std::make_shared<geo::Line2D>(along ? start : end, along ? end : start);
        out.start = 0.0;
        out.end = 1.0;
        return out;
    }
    if (isRound()) {
        out.curve = std::make_shared<geo::Circle2D>(center, radius);
    } else {
        const auto drawn = kind == Kind::Spline
                               ? spline
                               : std::shared_ptr<const geo::NurbsCurve>(
                                     curve(draft::SketchPlane(), Vec3{}, true)
                                         .curve->toNurbs(ownStart, ownStart + sweep));
        std::vector<Vec2> points;
        points.reserve(drawn->controlPoints().size());
        for (const Vec3& p : drawn->controlPoints()) points.push_back(flat(p));
        out.curve = std::make_shared<geo::Nurbs2D>(std::move(points), drawn->weights(),
                                                   drawn->knots(), drawn->degree());
    }
    const bool own = along == forward;
    out.start = own ? ownStart : ownStart + sweep;
    out.end = own ? ownStart + sweep : ownStart;
    return out;
}

geo::Frame LoopCurve::ownFrame(const draft::SketchPlane& plane, const Vec3& offset) const {
    geo::Frame f;
    f.origin = plane.localToWorld(center) + offset;
    f.x = plane.xAxis() * std::cos(ownStart) + plane.yAxis() * std::sin(ownStart);
    f.z = plane.normal();
    f.y = f.z.cross(f.x);
    return f;
}

Course<geo::Curve3> LoopCurve::curve(const draft::SketchPlane& plane, const Vec3& offset,
                                     bool along) const {
    Course<geo::Curve3> out;
    if (!curved()) {
        const Vec3 from = plane.localToWorld(along ? start : end) + offset;
        const Vec3 to = plane.localToWorld(along ? end : start) + offset;
        out.curve = std::make_shared<geo::LineCurve>(from, to - from);
        out.start = 0.0;
        out.end = (to - from).length();
        return out;
    }
    const bool own = along == forward;
    if (!isRound()) {
        if (kind == Kind::Ellipse) {
            geo::Frame f;
            f.origin = plane.localToWorld(center) + offset;
            f.x = (plane.xAxis() * major.x + plane.yAxis() * major.y).normalized();
            f.z = plane.normal();
            f.y = f.z.cross(f.x);
            out.curve = std::make_shared<geo::EllipseCurve>(f, major.length(), minor.length());
        } else {
            std::vector<Vec3> points;
            points.reserve(spline->controlPoints().size());
            for (const Vec3& p : spline->controlPoints()) {
                points.push_back(plane.localToWorld(flat(p)) + offset);
            }
            out.curve = std::make_shared<geo::NurbsCurve>(std::move(points), spline->weights(),
                                                          spline->knots(), spline->degree());
        }
        out.start = own ? ownStart : ownStart + sweep;
        out.end = own ? ownStart + sweep : ownStart;
        return out;
    }
    out.curve = std::make_shared<geo::CircleCurve>(ownFrame(plane, offset), radius);
    out.start = own ? 0.0 : sweep;
    out.end = own ? sweep : 0.0;
    return out;
}

std::optional<Region> regionOf(const ProfileRegion& region, std::string* why) {
    Region out;
    auto outer = oriented(region.outer, false, why);
    if (!outer) return std::nullopt;
    out.outer = std::move(*outer);
    for (const auto& hole : region.holes) {
        auto loop = oriented(hole, true, why);
        if (!loop) return std::nullopt;
        out.holes.push_back(std::move(*loop));
    }
    return out;
}

std::unique_ptr<topo::Solid> builtOrWhy(
    const std::function<std::unique_ptr<topo::Solid>(std::string& why)>& build,
    std::string* reason) {
    std::string why;
    try {
        if (auto solid = build(why)) return solid;
    } catch (const std::exception& e) {
        why = e.what();
    }
    if (reason) *reason = std::move(why);
    return nullptr;
}

}  // namespace hz::model::exact
