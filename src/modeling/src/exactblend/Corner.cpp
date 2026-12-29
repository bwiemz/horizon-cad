#include "Corner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../exactboolean/Work.h"
#include "Across.h"
#include "Canal.h"
#include "Chain.h"
#include "Changing.h"
#include "Mitre.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How far past its two lines a band's surface is taken when what it is cut by is looked for, as a
/// part of what is between them: the cut then runs through both.
constexpr double kPast = 0.1;
/// How far short of a corner a crossing may stop where it is hard to tell, in tolerances, and the
/// places looked at on the way there.
constexpr double kShort = 1000.0;
constexpr int kStepsShort = 8;
/// How wide a face between two blends is at least, in tolerances.
constexpr double kLeastFace = 10.0;
/// And the radius of the largest circle in one with three corners: just under half of that, as in
/// one that is long and as wide.
constexpr double kLeastRound = 4.75;
/// And where it would have to go on past the end of a B-spline, which there is no more of, but the
/// two blends touch the same faces all over it.
constexpr double kLeastTouching = 1000.0;
/// As much of a turn as is taken for a whole one, so that it is no more than one.
constexpr double kTurn = 1.0 - 1e-12;
/// Places looked at along a line to see whether it is on a surface.
constexpr int kLooks = 4;
/// Steps of Newton's method to where two curves meet: each doubles the digits, but from far off.
constexpr int kNewton = 30;

/// The unit way out of the material of @p face at @p point.
Vec3 outOf(const topo::Face& face, const Vec3& point) {
    const Vec2 uv = face.exactSurface->invert(point);
    return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
}

/// @p surface for @p reach round @p at, which is on it: half round where it closes, and on its own
/// side of a cone's tip.
geo::intersect::UvBox boxRound(const geo::Surface& surface, const Vec3& at, double reach) {
    const Vec2 uv = surface.invert(at);
    const geo::SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
    const auto along = [&](const geo::Interval& range, bool periodic, double x, const Vec3& speed) {
        const double width = range.max - range.min;
        if (periodic) return geo::Interval{x - 0.5 * kTurn * width, x + 0.5 * kTurn * width};
        if (std::isfinite(width)) return range;
        const double by = reach / speed.length();
        return geo::Interval{std::max(range.min, x - by), std::min(range.max, x + by)};
    };
    geo::intersect::UvBox box{along(surface.uRange(), surface.periodicU(), uv.x, d.du),
                              along(surface.vRange(), surface.periodicV(), uv.y, d.dv)};
    if (const auto* cone = dynamic_cast<const geo::Cone*>(&surface)) {
        const double tip = -cone->radius() / (cone->axialScale() * std::tan(cone->halfAngle()));
        if (std::isfinite(tip)) {
            if (uv.y > tip) box.v.min = std::max(box.v.min, tip);
            if (uv.y < tip) box.v.max = std::min(box.v.max, tip);
        }
    }
    return box;
}

/// The half-edge that leaves the corner @p in comes to along the next edge of its face that is not
/// that face's own seam.
const topo::HalfEdge* nextOn(const topo::HalfEdge& in) {
    const topo::HalfEdge* h = in.next;
    while (h != in.twin && h->twin->face == in.face) h = h->twin->next;
    return h;
}

/// The same, on the face on the other side of @p in.
const topo::HalfEdge* nextOnTwins(const topo::HalfEdge& in) {
    const topo::HalfEdge* h = in.twin->prev;  // it comes to the corner
    while (h != &in && h->twin->face == in.twin->face) h = h->twin->prev;
    return h->twin;
}

/// Where an edge leaves its corner, and to which parameter it runs from there.
struct Leaving {
    const topo::Edge* edge = nullptr;
    double from = 0.0, to = 0.0;
};

Leaving leaving(const topo::HalfEdge& h) {
    const topo::Edge& edge = *h.edge;
    const bool own = edge.halfEdge == &h;
    return {&edge, own ? edge.curveStart : edge.curveEnd, own ? edge.curveEnd : edge.curveStart};
}

Corner& failed(Corner& corner, std::size_t at, std::string why, bool tooLarge = false) {
    corner.problem = std::move(why);
    corner.at = at;
    corner.tooLarge = tooLarge;
    return corner;
}

/// What of @p line there is within @p reach of @p near, and no more than once round.
geo::Interval rangeRound(const geo::Curve3& line, double near, double reach) {
    const geo::Interval range = line.range();
    if (line.periodic()) {
        const double half = 0.5 * kTurn * (range.max - range.min);
        return {near - half, near + half};
    }
    const double half = reach / line.derivatives(near).d1.length();
    return {std::max(range.min, near - half), std::min(range.max, near + half)};
}

/// @p branch from @p from to @p to, within its own range; nothing where it is not through both,
/// each as wide as its tolerance says. Where the surfaces it is the crossing of touch one another
/// at one of the two, as two blends do on the face they share, it may stop short of that by more
/// than the resolution, but by nothing that is not on both of them to within that: @p isOnBoth says
/// what is.
std::optional<Stretch> between(const geo::intersect::Branch& branch, const Corner::Place& from,
                               const Corner::Place& to, const math::ModelTolerance& tolerance,
                               const std::function<bool(const Vec3&)>& isOnBoth = {}) {
    const geo::Curve3& curve = *branch.curve;
    const double period = curve.periodic() ? curve.range().max - curve.range().min : 0.0;
    const double off = 2.0 * reachOf(tolerance, branch.tolerance);
    std::array<double, 2> t{};
    for (const std::size_t i : {0u, 1u}) {
        const auto& [at, wide] = i == 0 ? from : to;
        t[i] = curve.closestParameter(at);
        if (period > 0.0) t[i] = intoWindow(t[i], branch.t0 - 1e-9 * period, period);
        t[i] = std::clamp(t[i], branch.t0, branch.t1);
        const Vec3 way = curve.evaluate(t[i]) - at;
        if (way.length() <= std::max(off, wide + tolerance.linear)) continue;
        if (!isOnBoth || way.length() > kShort * tolerance.linear) return std::nullopt;
        for (int k = 1; k < kStepsShort; ++k) {
            if (!isOnBoth(at + way * (static_cast<double>(k) / kStepsShort))) return std::nullopt;
        }
    }
    if (t[0] == t[1]) return std::nullopt;
    return Stretch{branch.curve, t[0], t[1], branch.tolerance};
}

/// The first place from where @p f leaves its corner, along its curve toward @p touch, that is on
/// both: on @p touch's line, where the surface of the face @p f is at crosses that.
struct Meeting {
    Vec3 at;
    double onLine = 0.0;
    Stretch run;
    bool pastEnd = false;   ///< of the edge
    bool backward = false;  ///< from the corner, off the edge
    std::string problem;
    bool tooLarge = false;
};

/// @p touch is on @p wall, the face on the other side of @p f.
Meeting meet(const Leaving& f, const topo::Face& face, const topo::Face& wall, const Line& touch,
             double near, const Vec3& corner, const Vec3& toward, double reach,
             const math::ModelTolerance& tolerance) {
    Meeting met;
    const geo::Curve3& curve = *f.edge->exactCurve;
    const double sense = f.to < f.from ? -1.0 : 1.0;
    const double lean = curve.derivatives(f.from).d1.normalized().dot(toward) * sense;
    if (std::abs(lean) <= kSmooth) {
        met.problem = "it runs along the face it ends at, " + nameOf(face);
        return met;
    }
    met.backward = lean < 0.0;
    const double on = met.backward ? -sense : sense;  // which way along the curve it is followed
    const double period = curve.periodic() ? curve.range().max - curve.range().min : 0.0;
    const double close = 2.0 * reachOf(tolerance, f.edge->tolerance);

    double best = std::numeric_limits<double>::infinity();
    const auto offer = [&](const Vec3& point, double onLine) {
        double t = curve.closestParameter(point);
        if (curve.evaluate(t).distanceTo(point) > close) return;
        double run = (t - f.from) * on;
        if (period > 0.0) run -= period * std::floor(run / period);
        if (run < 0.0 || run >= best) return;
        best = run;
        met.at = point;
        met.onLine = onLine;
        met.run = {f.edge->exactCurve, f.from, f.from + on * run, f.edge->tolerance};
    };
    std::vector<geo::intersect::CurvePoint> crossed;
    if (touch.curve == nullptr) {
        offer(touch.point, 0.0);
    } else {
        const geo::Curve3& line = *touch.curve;
        auto met2 =
            geo::intersect::intersect(line, rangeRound(line, near, reach), face.exactSurface,
                                      boxRound(*face.exactSurface, corner, reach), tolerance);
        if (!met2.problem.empty()) {
            met.problem =
                "where it ends on " + nameOf(face) + " could not be found: " + met2.problem;
            return met;
        }
        crossed = std::move(met2.points);
        for (const geo::intersect::CurvePoint& p : crossed) offer(p.point, p.t);
        if (!std::isfinite(best)) {
            // Where the two faces are nearly one, where the line comes from the one to the other is
            // hard to tell from those, but not from the edge between them.
            const auto met3 = geo::intersect::intersect(
                line, rangeRound(line, near, reach), curve,
                {std::min(f.from, f.to), std::max(f.from, f.to)}, tolerance);
            for (const geo::intersect::CurveCurvePoint& p : met3.points) {
                offer(line.evaluate(p.tA), p.tA);
            }
        }
    }
    if (!std::isfinite(best) && met.backward && period == 0.0 && !crossed.empty()) {
        // A curve that was fitted ends where its edge does; the two surfaces go on.
        const auto carried =
            surfacesMeet(wall.exactSurface, boxRound(*wall.exactSurface, corner, reach),
                         face.exactSurface, boxRound(*face.exactSurface, corner, reach), tolerance);
        for (const geo::intersect::Branch& branch : carried.branches) {
            for (const geo::intersect::CurvePoint& p : crossed) {
                const auto run = between(branch, {corner}, {p.point}, tolerance);
                if (!run) continue;
                const Vec3 way = run->curve->derivatives(run->from).d1.normalized() *
                                 (run->to < run->from ? -1.0 : 1.0);
                const double far = run->end().distanceTo(corner);
                if (way.dot(toward) <= kSmooth || far >= best) continue;
                best = far;
                met.at = p.point;
                met.onLine = p.t;
                met.run = *run;
            }
        }
    }
    if (!std::isfinite(best)) {
        met.problem = "it does not come to the face it ends at, " + nameOf(face);
        met.tooLarge = true;
        return met;
    }
    met.pastEnd = !met.backward && best > std::abs(f.to - f.from) &&
                  curve.evaluate(f.to).distanceTo(met.at) > close;
    return met;
}

/// Whether the band @p after, which goes on from another on @p surface, is on that all over.
bool isOn(const geo::Surface& surface, const Band& after, const math::ModelTolerance& tolerance) {
    const double side = after.facesEdge ? 1.0 : -1.0;
    const auto facing = [](const geo::Surface& on, const Vec3& at) {
        const Vec2 uv = on.invert(at);
        return std::pair(on.evaluate(uv.x, uv.y), on.normal(uv.x, uv.y));
    };
    for (const Line& line : after.touches) {
        for (int i = 0; i <= kLooks; ++i) {
            const double t = line.from + (line.to - line.from) * i / kLooks;
            const Vec3 at = line.curve ? line.curve->evaluate(t) : line.point;
            const auto [there, way] = facing(surface, at);
            const Vec3 own = facing(*after.surface, at).second * side;
            if (there.distanceTo(at) > tolerance.linear || way.cross(own).length() > kSmooth) {
                return false;
            }
            if (line.curve == nullptr) break;
        }
    }
    return true;
}

Vec3 placeOf(const Line& line, double t) {
    return line.curve ? line.curve->evaluate(t) : line.point;
}

const topo::Face& faceOf(const Arrival& end, std::size_t side) {
    return *(side == 0 ? end.along->face : end.along->twin->face);
}

/// The half-edge that leaves the corner next to @p end's own edge, on the face on that side of it.
const topo::HalfEdge& nextTo(const Arrival& end, std::size_t side) {
    return *((side == 0) == end.atStart ? nextOnTwins(end.in()) : nextOn(end.in()));
}

/// Where a line of @p end's band is at the corner, before it is stopped.
double nearOf(const Arrival& end, const Line& line) {
    return end.atStart ? line.from : line.to;
}

/// Which way @p end's half-edge runs at the corner.
Vec3 wayOf(const Arrival& end) {
    const Leaving own = leaving(*end.in().twin);
    return own.edge->exactCurve->derivatives(own.from).d1.normalized() *
           ((own.to < own.from) == end.atStart ? -1.0 : 1.0);
}

/// Into the face on that side of @p end's edge, square to it.
Vec3 into(const Arrival& end, std::size_t side, const Vec3& corner) {
    return outOf(faceOf(end, side), corner).cross(wayOf(end)) * (side == 0 ? 1.0 : -1.0);
}

/// Where a line of one band and a line of another's cross.
struct Crossed {
    double on = 0.0, other = 0.0;
    Vec3 at;
    double off = 0.0;
};

/// Where the two curves cross that at @p near run by each other so near that they are taken to
/// touch: ahead of there along the first, or behind it. Nothing where they do not.
std::optional<geo::intersect::CurveCurvePoint> crossedBeside(
    const geo::Curve3& one, const geo::Curve3& two, const geo::intersect::CurveCurvePoint& near,
    bool isAhead) {
    const geo::CurveDerivatives a = one.derivatives(near.tA);
    const geo::CurveDerivatives b = two.derivatives(near.tB);
    const double speed = a.d1.length();
    const Vec3 way = a.d1 / speed;
    // Square to the way, by its length: how far the second is from the first, and how it bends
    // away from it.
    const auto bend = [](const geo::CurveDerivatives& d) {
        return d.d2 / d.d1.lengthSquared() - d.d1 * (d.d2.dot(d.d1) / std::pow(d.d1.length(), 4));
    };
    const Vec3 gap = b.point - a.point;
    const Vec3 bends = bend(b) - bend(a);
    const double by = -2.0 * gap.dot(bends) / bends.lengthSquared();
    if (!(by > 0.0) || !std::isfinite(by)) return std::nullopt;
    const double far = std::sqrt(by) * (isAhead ? 1.0 : -1.0);
    geo::intersect::CurveCurvePoint p = near;
    p.tA += far / speed;
    p.tB += far / (b.d1.dot(way));
    for (int i = 0; i < kNewton; ++i) {
        const geo::CurveDerivatives c = one.derivatives(p.tA);
        const geo::CurveDerivatives d = two.derivatives(p.tB);
        const Vec3 off = d.point - c.point;
        const double cc = c.d1.dot(c.d1);
        const double cd = c.d1.dot(d.d1);
        const double dd = d.d1.dot(d.d1);
        const double all = cc * dd - cd * cd;
        if (!(all > 0.0)) return std::nullopt;
        const double stepA = (off.dot(c.d1) * dd - off.dot(d.d1) * cd) / all;
        const double stepB = (off.dot(c.d1) * cd - off.dot(d.d1) * cc) / all;
        p.tA += stepA;
        p.tB += stepB;
        // It is no farther than twice as far, on the same side.
        const double went = (p.tA - near.tA) * speed / far;
        if (!(went > 0.0 && went < 2.0)) return std::nullopt;
        if (std::abs(stepA) * speed <= 1e-6 * std::abs(far)) {
            p.point = one.evaluate(p.tA);
            return p;
        }
    }
    return std::nullopt;
}

/// The one nearest @p corner of those that @p turn is right for, of the two lines' directions; or
/// of all, where it is for none.
std::optional<Crossed> crossed(
    const Line& one, double nearOne, const Line& two, double nearTwo, const Vec3& corner,
    double reach, const math::ModelTolerance& tolerance,
    const std::function<bool(const Vec3&, const Vec3&)>& turn = nullptr) {
    if (one.curve == nullptr || two.curve == nullptr) return std::nullopt;
    const auto met =
        geo::intersect::intersect(*one.curve, rangeRound(*one.curve, nearOne, reach), *two.curve,
                                  rangeRound(*two.curve, nearTwo, reach), tolerance);
    std::optional<Crossed> best;
    bool isRight = false;
    // Two crossings within the tolerance of each other are found as one place where they touch.
    std::vector<geo::intersect::CurveCurvePoint> points;
    for (const geo::intersect::CurveCurvePoint& p : met.points) {
        const Vec3 a = one.curve->derivatives(p.tA).d1;
        const Vec3 b = two.curve->derivatives(p.tB).d1;
        const bool touches = a.cross(b).length() <= kSmooth * a.length() * b.length();
        const auto behind =
            touches ? crossedBeside(*one.curve, *two.curve, p, false) : std::nullopt;
        const auto ahead = touches ? crossedBeside(*one.curve, *two.curve, p, true) : std::nullopt;
        if (behind && ahead) {
            points.insert(points.end(), {*behind, *ahead});
        } else {
            points.push_back(p);
        }
    }
    for (const geo::intersect::CurveCurvePoint& p : points) {
        const geo::CurveDerivatives a = one.curve->derivatives(p.tA);
        const geo::CurveDerivatives b = two.curve->derivatives(p.tB);
        const bool turns = turn != nullptr && turn(a.d1, b.d1);
        if (best &&
            (turns != isRight ? isRight
                              : !(p.point.distanceTo(corner) < best->at.distanceTo(corner)))) {
            continue;
        }
        best = {p.tA, p.tB, a.point, a.point.distanceTo(b.point)};
        isRight = turns;
    }
    return best;
}

Corner::Place ownPlace(const Arrival& end) {
    const topo::Vertex& corner = *end.in().twin->origin;
    return {corner.point, corner.tolerance};
}

std::size_t add(Corner& corner, const Vec3& at, double tolerance = 0.0) {
    corner.places.push_back({at, tolerance});
    return corner.places.size() - 1;
}

std::size_t add(Corner& corner, Corner::Run run) {
    corner.runs.push_back(std::move(run));
    return corner.runs.size() - 1;
}

/// Which sides of two blends face one another at a corner: a face they share, and the two on
/// either side of the one edge between them.
struct Sides {
    std::array<std::size_t, 2> shared = {};   ///< of each
    bool bothShared = false;                  ///< the other two are one face as well
    const topo::HalfEdge* between = nullptr;  ///< else the edge between those, leaving the corner
};

std::optional<Sides> sidesOf(const Arrival& one, const Arrival& two) {
    for (const std::size_t i : {0u, 1u}) {
        const topo::HalfEdge& a = nextTo(one, i);
        if (a.edge != two.along->edge) continue;
        for (const std::size_t j : {0u, 1u}) {
            if (nextTo(two, j).edge != one.along->edge || &faceOf(one, i) != &faceOf(two, j)) {
                continue;
            }
            const topo::HalfEdge& past = nextTo(one, 1 - i);
            const topo::HalfEdge& back = nextTo(two, 1 - j);
            const bool closes = past.edge == two.along->edge && back.edge == one.along->edge;
            if (closes) return Sides{{i, j}, true, nullptr};
            if (past.edge == back.edge) return Sides{{i, j}, false, &past};
        }
    }
    return std::nullopt;
}

/// Round @p centre from @p from to @p to, the short way.
Stretch arcRound(const Vec3& centre, const Vec3& from, const Vec3& to, double off) {
    const Vec3 out = from - centre;
    const Vec3 last = to - centre;
    const geo::Frame round = geo::Frame::fromAxis(centre, out.cross(last), out);
    return {std::make_shared<geo::CircleCurve>(round, out.length()), 0.0,
            std::atan2(last.dot(round.y), last.dot(round.x)), off};
}

Stretch straight(const Vec3& from, const Vec3& to, double off) {
    const Vec3 way = to - from;
    return {std::make_shared<geo::LineCurve>(from, way.normalized()), 0.0, way.length(), off};
}

/// The names of the faces round the corner @p ends come to.
std::string facesRound(const std::vector<Arrival>& ends) {
    std::set<std::string> names;
    for (const Arrival& end : ends) {
        for (const std::size_t i : {0u, 1u}) names.insert(nameOf(faceOf(end, i)));
    }
    std::string all;
    for (const std::string& name : names) all += (all.empty() ? "" : ", ") + name;
    return all;
}

/// @p band's surface between its two lines, which @p one and @p two are on, and @p past of that
/// width more on either side; along it for @p reach round @p one.
geo::intersect::UvBox bandBox(const Band& band, const Vec3& one, const Vec3& two, double past,
                              double reach) {
    const geo::Surface& surface = *band.surface;
    geo::intersect::UvBox box = boxRound(surface, one, reach);
    if (band.across == RunsAcross::Neither) return box;
    const Vec2 from = surface.invert(one);
    const Vec2 to = surface.invert(two);
    const bool isU = band.across == RunsAcross::U;
    const bool turns = isU ? surface.periodicU() : surface.periodicV();
    const double a = isU ? from.x : from.y;
    double b = isU ? to.x : to.y;
    if (turns) b += math::kTwoPi * std::round((a - b) / math::kTwoPi);
    const double by = past * std::abs(a - b);
    geo::Interval& across = isU ? box.u : box.v;
    // What is not periodic keeps to its range, and a cone to its side of its tip.
    const geo::Interval within = across;
    across = {std::min(a, b) - by, std::max(a, b) + by};
    if (!turns) across = {std::max(across.min, within.min), std::min(across.max, within.max)};
    return box;
}

/// The side of @p band whose border @p at, on its surface, is past by more than @p tolerance;
/// nothing where it is between the two.
std::optional<std::size_t> borderPassed(const Band& band, const Vec3& at, double tolerance) {
    std::array<Vec3, 2> on;
    for (const std::size_t side : {0u, 1u}) {
        const Line& line = band.touches[side];
        on[side] = line.curve ? line.curve->evaluate(line.curve->closestParameter(at)) : line.point;
    }
    const Vec3 over = on[1] - on[0];
    const double width = over.length();
    if (!(width > tolerance)) return std::nullopt;
    const double along = (at - on[0]).dot(over) / width;
    if (along < -tolerance) return 0;
    if (along > width + tolerance) return 1;
    return std::nullopt;
}

}  // namespace

Corner stopOf(const Arrival& end, double reach, const math::ModelTolerance& tolerance) {
    Corner corner;
    corner.places.push_back(ownPlace(end));
    corner.ends.resize(1);
    const topo::HalfEdge& in = end.in();
    const topo::HalfEdge* onLeft = nextOn(in);
    const topo::HalfEdge* onRight = nextOnTwins(in);
    // The faces between, round the corner, and the edges between those.
    std::vector<const topo::Face*> faces = {onLeft->twin->face};
    std::vector<const topo::HalfEdge*> inner;
    if (onLeft == in.twin || onRight == &in || faces.front() == in.twin->face) {
        return failed(corner, 0, "it ends at a corner with no face there to end at");
    }
    for (const topo::HalfEdge* h = onLeft->twin->next; h->edge != onRight->edge;
         h = h->twin->next) {
        if (h->twin->face == h->face) continue;  // its own seam
        inner.push_back(h);
        faces.push_back(h->twin->face);
    }

    const Leaving own = leaving(*in.twin);
    const Vec3 at = own.edge->exactCurve->evaluate(own.from);
    const Vec3 way = wayOf(end) * (end.atStart ? -1.0 : 1.0);  // out of the blend
    std::vector<bool> reversed;
    for (const topo::Face* face : faces) {
        const Vec2 uv = face->exactSurface->invert(at);
        const double through = face->exactSurface->normal(uv.x, uv.y).dot(way);
        if (std::abs(through) <= kSmooth) {
            return failed(corner, 0, "it runs along the face it ends at, " + nameOf(*face));
        }
        reversed.push_back(through < 0.0);
        if (inner.empty()) continue;
        // What sticks out ends within the part, and an inner edge outside it.
        if ((through > 0.0) == (face->reversed == end.band->convex)) {
            return failed(corner, 0,
                          "it ends where several faces meet, and the part goes on past it at " +
                              nameOf(*face) + ", which is not supported yet");
        }
    }

    // From the left of the way it comes to the right: of the blend's own half-edge, which `in` may
    // run against, that is the other way round.
    const std::array<std::size_t, 2> side = {end.atStart ? 1u : 0u, end.atStart ? 0u : 1u};
    const std::array<const topo::HalfEdge*, 2> next = {onLeft, onRight};
    std::array<std::size_t, 2> touch{};
    std::array<std::size_t, 2> along{};
    Corner::Ending& ending = corner.ends.front();
    for (const std::size_t i : {0u, 1u}) {
        const Line& line = end.band->touches[side[i]];
        const topo::Face& face = i == 0 ? *faces.front() : *faces.back();
        const Meeting met = meet(leaving(*next[i]), face, faceOf(end, side[i]), line,
                                 nearOf(end, line), at, into(end, side[i], at), reach, tolerance);
        if (!met.problem.empty()) return failed(corner, 0, met.problem, met.tooLarge);
        if (met.pastEnd) {
            return failed(corner, 0,
                          "it would run past the end of the edge " + nameOf(*next[i]->edge) +
                              ", which it ends at",
                          true);
        }
        if (met.backward && !inner.empty()) {
            return failed(corner, 0,
                          "it ends where several faces meet, and the part goes on past it at " +
                              nameOf(faceOf(end, side[i])) + ", which is not supported yet");
        }
        touch[i] = add(corner, met.at);
        along[i] = add(
            corner,
            Corner::Run{met.run, 0, touch[i], met.backward ? &faceOf(end, side[i]) : nullptr, {}});
        ending.stop[side[i]] = met.onLine;
        ending.at[side[i]] = touch[i];
        ending.out[side[i]] = {{along[i], true}};
    }

    std::size_t place = touch[0];
    std::size_t edge = along[0];
    for (std::size_t k = 0; k < faces.size(); ++k) {
        const bool last = k + 1 == faces.size();
        std::size_t next = touch[1];
        std::size_t on = along[1];
        if (!last) {
            // The first place where the edge to the next face comes out of the blend.
            const Leaving f = leaving(*inner[k]);
            const geo::Interval range = {std::min(f.from, f.to), std::max(f.from, f.to)};
            const Line& line = end.band->touches[0];
            const auto met = geo::intersect::intersect(
                *f.edge->exactCurve, range, end.band->surface,
                boxRound(*end.band->surface, placeOf(line, nearOf(end, line)), reach), tolerance);
            const geo::intersect::CurvePoint* first = nullptr;
            for (const geo::intersect::CurvePoint& p : met.points) {
                if (first == nullptr || std::abs(p.t - f.from) < std::abs(first->t - f.from)) {
                    first = &p;
                }
            }
            if (first == nullptr) {
                return failed(corner, 0,
                              "it would run past the end of the edge " + nameOf(*f.edge) +
                                  ", which it ends at",
                              true);
            }
            if (const auto past =
                    borderPassed(*end.band, first->point, first->tolerance + tolerance.linear)) {
                return failed(corner, 0,
                              "it ends where several faces meet, and the part goes on past it at " +
                                  nameOf(faceOf(end, *past)) + ", which is not supported yet",
                              true);
            }
            next = add(corner, first->point, first->tolerance);
            on = add(corner, Corner::Run{{f.edge->exactCurve, f.from, first->t, f.edge->tolerance},
                                         0,
                                         next,
                                         nullptr,
                                         {}});
        }
        const std::size_t cut =
            add(corner, Corner::Run{{}, place, next, nullptr, {0, 0, faces[k]}});
        corner.caps.push_back(
            {faces[k]->exactSurface, reversed[k], {{edge, false}, {on, true}, {cut, false}}, 0});
        ending.across.push_back({cut, true});
        place = next;
        edge = on;
    }
    if (end.atStart) {
        std::reverse(ending.across.begin(), ending.across.end());
        for (Corner::Step& step : ending.across) step = step.back();
    }
    return corner;
}

namespace {

/// The parameter of @p line, looked for from @p near, where it comes to the edge @p f leaves by, or
/// to that one's curve where that goes on; nothing where it does not.
std::optional<double> comesTo(const Line& line, double near, const Leaving& f,
                              const math::ModelTolerance& tolerance) {
    if (line.curve == nullptr) return near;
    const geo::Curve3& edge = *f.edge->exactCurve;
    const auto within = [](const geo::Curve3& curve, double t) {
        return curve.periodic() ? t : std::clamp(t, curve.range().min, curve.range().max);
    };
    double t = near;
    double s = edge.closestParameter(line.curve->evaluate(t));
    double last = std::numeric_limits<double>::infinity();
    for (int i = 0; i < kNewton; ++i) {
        const geo::CurveDerivatives a = line.curve->derivatives(t);
        const geo::CurveDerivatives b = edge.derivatives(s);
        const Vec3 gap = b.point - a.point;
        const double aa = a.d1.dot(a.d1);
        const double bb = b.d1.dot(b.d1);
        const double ab = a.d1.dot(b.d1);
        const double det = aa * bb - ab * ab;
        if (!(det > kSmooth * kSmooth * aa * bb)) return std::nullopt;
        const double by = (gap.dot(a.d1) * bb - gap.dot(b.d1) * ab) / det;
        t = within(*line.curve, t + by);
        s = within(edge, s + (gap.dot(a.d1) * ab - gap.dot(b.d1) * aa) / det);
        const double moved = std::abs(by) * std::sqrt(aa);
        if (moved == 0.0 || (moved >= 0.5 * last && moved < tolerance.linear)) break;
        last = moved;
    }
    const double off = line.curve->evaluate(t).distanceTo(edge.evaluate(s));
    if (off > 2.0 * reachOf(tolerance, f.edge->tolerance)) return std::nullopt;
    return t;
}

/// A place of a band: the parameter its lines and its ball's path have there, where it is known by
/// that, or how each comes to the corner.
using Halt = std::optional<double>;

double stopOn(const Arrival& end, const Line& line, const Halt& stop) {
    return stop && line.curve ? *stop : nearOf(end, line);
}

/// By how much the places are off one another where @p from stops at @p stop[0], and @p to at the
/// other.
double offAt(const Arrival& from, const Arrival& to, const std::array<Halt, 2>& stop) {
    const auto apart = [&](const Line& a, const Line& b) {
        return placeOf(a, stopOn(from, a, stop[0])).distanceTo(placeOf(b, stopOn(to, b, stop[1])));
    };
    return std::max({apart(from.band->touches[0], to.band->touches[0]),
                     apart(from.band->touches[1], to.band->touches[1]),
                     apart(from.band->path, to.band->path)});
}

/// The places where @p from goes over into @p to at @p own, each at its @p stop, and by how much
/// they are off one another there.
double goOver(Corner& corner, const Arrival& from, const Arrival& to, const Corner::Place& own,
              const std::array<Halt, 2>& stop, const math::ModelTolerance& tolerance) {
    corner.places.push_back(own);
    corner.ends.resize(2);
    const double off = offAt(from, to, stop);
    if (off > tolerance.linear || from.band->convex != to.band->convex) {
        failed(corner, 1,
               "it does not go over from one to the other of " + nameOf(*from.along->edge) +
                   " and " + nameOf(*to.along->edge));
        return off;
    }
    const std::array<const Arrival*, 2> of = {&from, &to};
    for (const std::size_t i : {0u, 1u}) {
        const Line& line = from.band->touches[i];
        const std::size_t place = add(corner, placeOf(line, stopOn(from, line, stop[0])), off);
        for (const std::size_t e : {0u, 1u}) {
            corner.ends[e].at[i] = place;
            corner.ends[e].stop[i] = stopOn(*of[e], of[e]->band->touches[i], stop[e]);
        }
    }
    return off;
}

/// The run across, where @p from and @p to go over into one another at @p stop, but where they are
/// on one surface.
void layAcross(Corner& corner, const Arrival& from, const Arrival& to,
               const std::array<Halt, 2>& stop, double off, const math::ModelTolerance& tolerance) {
    if (isOn(*from.band->surface, *to.band, tolerance)) return;
    const std::array<Vec3, 2> at = {corner.places[corner.ends[0].at[0]].at,
                                    corner.places[corner.ends[0].at[1]].at};
    Stretch across;
    if (from.band->rolled) {
        const Line& path = from.band->path;
        across = arcRound(placeOf(path, stopOn(from, path, stop[0])), at[0], at[1], off);
    } else {
        across = straight(at[0], at[1], off);
    }
    const std::size_t over =
        add(corner, Corner::Run{across, corner.ends[0].at[0], corner.ends[0].at[1], nullptr, {}});
    for (Corner::Ending& ending : corner.ends) ending.across = {{over, true}};
}

/// The edge @p h from its corner to @p at, which two blends that go over into one another come to;
/// @p both are they.
std::optional<Stretch> downTo(Corner& corner, const topo::HalfEdge& h, const Vec3& at,
                              const std::string& both, const math::ModelTolerance& tolerance) {
    const Leaving leaves = leaving(h);
    const geo::Curve3& curve = *leaves.edge->exactCurve;
    const double sense = leaves.to < leaves.from ? -1.0 : 1.0;
    const double period = curve.periodic() ? curve.range().max - curve.range().min : 0.0;
    const double t = curve.closestParameter(at);
    double run = (t - leaves.from) * sense;
    if (period > 0.0) run -= period * std::floor(run / period);
    const double close = 2.0 * reachOf(tolerance, leaves.edge->tolerance);
    if (curve.evaluate(t).distanceTo(at) > close || run < 0.0) {
        failed(corner, 1,
               "it does not go over from one to the other of " + both + " along the edge " +
                   nameOf(*leaves.edge));
        return std::nullopt;
    }
    if (run > std::abs(leaves.to - leaves.from) &&
        curve.evaluate(leaves.to).distanceTo(at) > close) {
        failed(
            corner, 1,
            "it would run past the end of the edge " + nameOf(*leaves.edge) + ", which it crosses",
            true);
        return std::nullopt;
    }
    return Stretch{leaves.edge->exactCurve, leaves.from, leaves.from + sense * run,
                   leaves.edge->tolerance};
}

/// Where the chamfers @p from and @p to, of @p size, go over into one another at @p own, where the
/// edge @p leans between their faces on @p side leans over the one or the other, which come to it
/// at @p stop; @p beside is the edge between those on the other side, if there is one.
Corner overLeaning(const Arrival& from, const Arrival& to, const Sizes& size,
                   const Corner::Place& own, std::size_t side, const topo::HalfEdge& leans,
                   const topo::HalfEdge* beside, const std::array<double, 2>& stop,
                   const math::ModelTolerance& tolerance) {
    Corner corner;
    corner.places.push_back(own);
    corner.ends.resize(2);
    const std::string both = nameOf(*from.along->edge) + " and " + nameOf(*to.along->edge);
    const std::array<const Arrival*, 2> of = {&from, &to};
    // It leans over the second where the first comes to it past its own end. What is between is
    // along the edge it leans over, on the other one's face.
    const bool onward = stop[0] > nearOf(from, from.band->touches[side]);
    const std::size_t e = onward ? 1 : 0;
    const Arrival& over = *of[e];
    const Arrival& other = *of[1 - e];
    const auto placeAt = [](const Arrival& end, std::size_t i, const Halt& at) {
        const Line& line = end.band->touches[i];
        return placeOf(line, stopOn(end, line, at));
    };
    const Vec3 meets = placeAt(over, side, stop[e]);
    const Measured measured(*over.along);
    double t = over.along->edge->exactCurve->closestParameter(meets);
    const double done = measured.reachedAt(meets, t).far / measured.length();
    if (!(done > 0.0 && done < 1.0)) {
        return failed(corner, e, "the edge is too short for it", true);
    }
    Part part;
    part.at = onward ? std::array{0.0, std::min(1.0, done * (1.0 + kPast))}
                     : std::array{std::max(0.0, done - (1.0 - done) * kPast), 1.0};
    std::array<const topo::Face*, 2> walls{};
    walls[side] = &faceOf(other, side);
    const Band band = strikeAnywhere(*over.along, size, tolerance, part, walls);
    if (!band.problem.empty()) return failed(corner, e, band.problem, true);

    // From where the other one ends, to where this one comes to its own face.
    const Line& line = band.touches[side];
    const std::array<double, 2> at = {onward ? line.from : line.to,
                                      line.curve->closestParameter(meets)};
    std::array<std::array<std::size_t, 2>, 2> place{};  // of each end of it, on each side
    const std::array<Halt, 2> stops = {std::nullopt, stop[e]};
    double off = 0.0;
    for (const std::size_t k : {0u, 1u}) {
        const Arrival& end = k == 0 ? other : over;
        const Halt& there = stops[k];
        std::array<double, 2> apart{};
        for (const std::size_t i : {0u, 1u}) {
            const Vec3 is = placeAt(end, i, there);
            apart[i] = is.distanceTo(band.touches[i].curve->evaluate(at[k]));
            place[k][i] = add(corner, is, apart[i]);
        }
        off = std::max({off, apart[0], apart[1]});
        Corner::Ending& ending = corner.ends[k == 0 ? 1 - e : e];
        ending.at = place[k];
        for (const std::size_t i : {0u, 1u}) {
            ending.stop[i] = stopOn(end, end.band->touches[i], there);
        }
        ending.across = {{add(corner, Corner::Run{straight(corner.places[place[k][0]].at,
                                                           corner.places[place[k][1]].at, off),
                                                  place[k][0],
                                                  place[k][1],
                                                  nullptr,
                                                  {}}),
                          true}};
    }
    if (off > tolerance.linear || band.convex != from.band->convex) {
        return failed(corner, 1, "it does not go over from one to the other of " + both);
    }
    const std::size_t round = 1 - side;
    const auto lineOn = [&](std::size_t i, std::size_t a, std::size_t b, const topo::Face& face) {
        return add(
            corner,
            Corner::Run{
                {band.touches[i].curve, at[a], at[b], 0.0}, place[a][i], place[b][i], &face, {}});
    };
    const std::size_t left = lineOn(side, 1, 0, *walls[side]);
    const std::size_t on = lineOn(round, 0, 1, faceOf(over, round));
    const auto down = downTo(corner, leans, meets, both, tolerance);
    if (!down) return corner;
    const std::size_t edge = add(corner, Corner::Run{*down, 0, place[1][side], nullptr, {}});
    corner.ends[e].out[side] = {{edge, true}};
    corner.ends[1 - e].out[side] = {{edge, true}, {left, true}};
    corner.ends[e].out[round] = {{on, true}};
    if (beside != nullptr) {
        const auto along =
            downTo(corner, *beside, corner.places[place[0][round]].at, both, tolerance);
        if (!along) return corner;
        const std::size_t next = add(corner, Corner::Run{*along, 0, place[0][round], nullptr, {}});
        corner.ends[1 - e].out[round] = {{next, true}};
        corner.ends[e].out[round] = {{next, true}, {on, true}};
    }
    Corner::Cap cap;
    cap.kind = Corner::Cap::Kind::Over;
    cap.surface = band.surface;
    cap.reversed = band.facesEdge;
    cap.of = e;
    // As a band has its border: its left line onward, its right one back.
    cap.round = {{left, (side == 0) != onward},
                 {on, (round == 0) == onward},
                 {corner.ends[e].across.front().run, onward},
                 {corner.ends[1 - e].across.front().run, !onward}};
    corner.caps.push_back(std::move(cap));
    return corner;
}

}  // namespace

Corner jointOf(const Arrival& from, const Arrival& to, const Sizes& size, double reach,
               const math::ModelTolerance& tolerance) {
    Corner corner;
    const std::string both = nameOf(*from.along->edge) + " and " + nameOf(*to.along->edge);

    // On each side the faces are one, or there is one edge between them.
    const topo::HalfEdge& a = *from.along;
    const topo::HalfEdge& b = *to.along;
    std::array<const topo::HalfEdge*, 2> between = {
        a.next == &b ? nullptr : a.next, a.twin->prev == b.twin ? nullptr : b.twin->next};
    const std::array<const topo::HalfEdge*, 2> meets = {&b,
                                                        a.twin};  // what follows that edge round
    for (const std::size_t i : {0u, 1u}) {
        if (between[i] == nullptr) continue;
        if (between[i]->twin->next != meets[i]) {
            return failed(corner, 1,
                          "several edges lie between " + both +
                              " where they meet, which is not supported yet");
        }
        if (between[i]->face == between[i]->twin->face) between[i] = nullptr;  // its own seam
    }

    // Where the two come to the corner, or past it, or before it, to an edge that leans.
    std::array<Halt, 2> stop;
    std::array<std::optional<std::array<double, 2>>, 2> ends;  // on one side alone
    const auto isOnEdges = [&] {
        for (const std::size_t i : {0u, 1u}) {
            if (between[i] == nullptr) continue;
            const Line& line = from.band->touches[i];
            const topo::Edge& edge = *between[i]->edge;
            const Vec3 at = placeOf(line, line.to);
            const Vec3 on = edge.exactCurve->evaluate(edge.exactCurve->closestParameter(at));
            // Well within what a face's border is taken to be as wide as.
            if (at.distanceTo(on) > 0.5 * std::max(tolerance.linear, edge.tolerance)) return false;
        }
        return true;
    };
    if (offAt(from, to, stop) > tolerance.linear || !isOnEdges()) {
        for (const std::size_t i : {0u, 1u}) {
            if (between[i] == nullptr) continue;
            const Leaving leans = leaving(*between[i]);
            const Halt one = comesTo(from.band->touches[i], nearOf(from, from.band->touches[i]),
                                     leans, tolerance);
            const Halt other =
                comesTo(to.band->touches[i], nearOf(to, to.band->touches[i]), leans, tolerance);
            if (!one || !other) continue;
            if (from.band->rolled) {
                stop = {one, other};
                break;
            }
            // A chamfer's is where the line on its other side does not come to an edge that leans.
            const Line& line = from.band->touches[i];
            const double leaning = placeOf(line, *one).distanceTo(placeOf(line, line.to));
            if (leaning <= kLeastFace * tolerance.linear) {
                // What it leans over by is thinner than can be told: they end at a slant instead.
                ends[i] = {*one, *other};
                continue;
            }
            return overLeaning(from, to, size, ownPlace(to), i, *between[i], between[1 - i],
                               {*one, *other}, tolerance);
        }
    }
    if (offAt(from, to, stop) > tolerance.linear && canMitre(from, to)) {
        return mitreOf(from, to, reach, tolerance);
    }
    double off = goOver(corner, from, to, ownPlace(to), stop, tolerance);
    if (!corner.problem.empty()) return corner;
    for (const std::size_t i : {0u, 1u}) {
        const auto& end = ends[i];
        if (!end) continue;
        const auto [first, last] = *end;
        const Vec3 at = placeOf(from.band->touches[i], first);
        Corner::Place& place = corner.places[corner.ends[0].at[i]];
        place = {at, at.distanceTo(placeOf(to.band->touches[i], last))};
        off = std::max(off, place.tolerance);
        corner.ends[0].stop[i] = first;
        corner.ends[1].stop[i] = last;
    }
    for (const std::size_t i : {0u, 1u}) {
        if (between[i] == nullptr) continue;
        const std::size_t place = corner.ends[0].at[i];
        const auto down = downTo(corner, *between[i], corner.places[place].at, both, tolerance);
        if (!down) return corner;
        const std::size_t side = add(corner, Corner::Run{*down, 0, place, nullptr, {}});
        for (Corner::Ending& ending : corner.ends) ending.out[i] = {{side, true}};
    }

    layAcross(corner, from, to, stop, off, tolerance);
    return corner;
}

Corner jointWithin(const Arrival& from, const Arrival& to, const Corner::Place& at,
                   const math::ModelTolerance& tolerance) {
    Corner corner;
    const double off = goOver(corner, from, to, at, {}, tolerance);
    if (corner.problem.empty()) layAcross(corner, from, to, {}, off, tolerance);
    return corner;
}

Corner ringOf(const Arrival& end) {
    Corner corner;
    corner.places.push_back(ownPlace(end));
    corner.ends.resize(2);
    for (const std::size_t i : {0u, 1u}) {
        const Line& touch = end.band->touches[i];
        const std::size_t place = add(corner, placeOf(touch, touch.from));
        corner.ends[0].at[i] = corner.ends[1].at[i] = place;
        corner.ends[0].stop[i] = touch.to;
        corner.ends[1].stop[i] = touch.from;
    }
    return corner;
}

bool canMitre(const Arrival& one, const Arrival& two) {
    return sidesOf(one, two).has_value();
}

const topo::HalfEdge* edgeBetween(const Arrival& one, const Arrival& two) {
    const auto sides = sidesOf(one, two);
    return sides ? sides->between : nullptr;
}

/// Round which way one goes over from @p one's side face to @p two's, at the edge @p between those
/// and as deep as the blends come to it: nothing (no length) where they are as good as one there.
///
/// Where that edge's crease fades to nothing at the corner, the blends' two lines on the face they
/// share start out as one, and may cross twice: there and back. But at one of the two they turn as
/// the faces do, which is where the part's border goes over from the one to the other.
Vec3 turnAt(const Arrival& one, const Arrival& two, std::array<std::size_t, 2> side,
            const topo::HalfEdge& between) {
    constexpr double kNoTurn = 1e-7;
    const Line& line = one.band->touches[side[0]];
    if (line.curve == nullptr) return {};
    const Leaving down = leaving(between);
    const geo::Curve3& curve = *down.edge->exactCurve;
    const double t = curve.closestParameter(line.curve->evaluate(nearOf(one, line)));
    const Vec3 at = curve.evaluate(curve.periodic() ? t
                                                    : std::clamp(t, std::min(down.from, down.to),
                                                                 std::max(down.from, down.to)));
    const Vec3 turn = outOf(faceOf(one, side[0]), at).cross(outOf(faceOf(two, side[1]), at));
    return turn.length() > kNoTurn ? turn : Vec3{};
}

namespace {

/// The radius of the circle in the triangle between @p a, @p b and @p c.
double roundIn(const Vec3& a, const Vec3& b, const Vec3& c) {
    const double round = a.distanceTo(b) + b.distanceTo(c) + c.distanceTo(a);
    return round > 0.0 ? (b - a).cross(c - a).length() / round : 0.0;
}

}  // namespace

Corner mitreOf(const Arrival& one, const Arrival& two, double reach,
               const math::ModelTolerance& tolerance) {
    Corner corner;
    corner.places.push_back(ownPlace(one));
    corner.ends.resize(2);
    const Vec3 own = corner.places.front().at;
    const std::array<const Arrival*, 2> of = {&one, &two};
    const auto sides = sidesOf(one, two);
    if (!sides) return failed(corner, 0, "it meets another with more than one edge between them");

    const std::array<std::size_t, 2> other = {1 - sides->shared[0], 1 - sides->shared[1]};
    const Vec3 round = sides->bothShared ? Vec3{} : turnAt(one, two, other, *sides->between);
    const auto isRound = [&](const Vec3& a, const Vec3& b) {
        return a.cross(b).dot(round) * (one.atStart == two.atStart ? -1.0 : 1.0) > 0.0;
    };
    // On a face they share their two lines cross.
    const auto share = [&](std::array<std::size_t, 2> side) -> std::optional<std::size_t> {
        const Line& a = one.band->touches[side[0]];
        const Line& b = two.band->touches[side[1]];
        const auto met =
            crossed(a, nearOf(one, a), b, nearOf(two, b), own, reach, tolerance, isRound);
        if (!met) {
            failed(corner, 0,
                   "it does not come to the blend of the edge " + nameOf(*two.along->edge) +
                       " on " + nameOf(faceOf(one, side[0])),
                   true);
            return std::nullopt;
        }
        const std::size_t place = add(corner, met->at, met->off);
        corner.ends[0].stop[side[0]] = met->on;
        corner.ends[1].stop[side[1]] = met->other;
        corner.ends[0].at[side[0]] = corner.ends[1].at[side[1]] = place;
        return place;
    };
    const auto top = share(sides->shared);
    if (!top) return corner;
    // The runs from there across the blends, and from which of its sides each blend has them.
    const auto across = [&](std::size_t e, std::vector<Corner::Step> steps) {
        if (sides->shared[e] == 1) {
            std::reverse(steps.begin(), steps.end());
            for (Corner::Step& step : steps) step = step.back();
        }
        corner.ends[e].across = std::move(steps);
    };
    if (sides->bothShared) {
        const auto bottom = share(other);
        if (!bottom) return corner;
        const std::size_t seam = add(corner, Corner::Run{{}, *top, *bottom, nullptr, {0, 1, {}}});
        for (const std::size_t e : {0u, 1u}) across(e, {{seam, true}});
        return corner;
    }

    // Between the two others each comes to the edge there, at the surface of the other's face.
    const Leaving down = leaving(*sides->between);
    std::array<Meeting, 2> met;
    std::array<double, 2> run{};
    for (const std::size_t e : {0u, 1u}) {
        const Line& line = of[e]->band->touches[other[e]];
        met[e] = meet(down, faceOf(*of[1 - e], other[1 - e]), faceOf(*of[e], other[e]), line,
                      nearOf(*of[e], line), own, into(*of[e], other[e], own), reach, tolerance);
        if (!met[e].problem.empty()) {
            return failed(corner, e, met[e].problem, met[e].tooLarge);
        }
        if (met[e].backward) {
            return failed(corner, e,
                          "it does not come to the edge " + nameOf(*down.edge) +
                              " where it meets another blend");
        }
        if (met[e].pastEnd) {
            return failed(corner, e,
                          "it would run past the end of the edge " + nameOf(*down.edge) +
                              ", which it ends at",
                          true);
        }
        run[e] = std::abs(met[e].run.to - met[e].run.from);
        corner.ends[e].stop[other[e]] = met[e].onLine;
    }
    const std::size_t deep = run[1] > run[0] ? 1 : 0;
    const std::size_t high = 1 - deep;
    const double off = met[0].at.distanceTo(met[1].at);
    const topo::Face& face = faceOf(*of[high], other[high]);
    // Both to one place, half as far from each.
    const auto atOnePlace = [&](double wide) {
        Stretch along = met[deep].run;
        if (off > tolerance.linear) along.to = 0.5 * (met[0].run.to + met[1].run.to);
        const std::size_t bottom = add(corner, along.end(), wide);
        const std::size_t edge = add(corner, Corner::Run{along, 0, bottom, nullptr, {}});
        const std::size_t seam = add(corner, Corner::Run{{}, *top, bottom, nullptr, {0, 1, {}}});
        for (const std::size_t e : {0u, 1u}) {
            corner.ends[e].at[other[e]] = bottom;
            corner.ends[e].out[other[e]] = {{edge, true}};
            across(e, {{seam, true}});
        }
        return corner;
    };
    // What is between them otherwise would be thinner than can be told, or past the end of a
    // B-spline.
    const auto isOn = [&](std::size_t e, const Vec3& p) {
        const geo::Surface& surface = *of[e]->band->surface;
        const Vec2 uv = surface.invert(p);
        return surface.evaluate(uv.x, uv.y).distanceTo(p) <= tolerance.linear;
    };
    if (off <= kLeastFace * tolerance.linear ||
        (face.exactSurface->kind() == geo::SurfaceKind::Nurbs &&
         off <= kLeastTouching * tolerance.linear && isOn(0, met[1].at) && isOn(1, met[0].at))) {
        return atOnePlace(off);
    }

    // The one that comes higher ends at the deeper one, in the line it touches its face in or in
    // that carried on past the edge.
    const Line& line = of[high]->band->touches[other[high]];
    if (line.curve == nullptr) {
        return failed(corner, high, "it comes to a point where it meets another blend");
    }
    const auto ends = geo::intersect::intersect(
        *line.curve, rangeRound(*line.curve, met[high].onLine, reach), of[deep]->band->surface,
        bandBox(*of[deep]->band, corner.places[*top].at, met[deep].at, 0.0, reach), tolerance);
    const geo::intersect::CurvePoint* nearest = nullptr;
    for (const geo::intersect::CurvePoint& p : ends.points) {
        if (nearest == nullptr ||
            std::abs(p.t - met[high].onLine) < std::abs(nearest->t - met[high].onLine)) {
            nearest = &p;
        }
    }
    const Stretch below{met[deep].run.curve, met[high].run.to, met[deep].run.to,
                        met[deep].run.tolerance};
    // How far the edge between the two is from the deeper one.
    const auto missOf = [&](const Stretch& along) {
        const geo::Surface& surface = *of[deep]->band->surface;
        double most = 0.0;
        for (int k = 0; k <= kStepsShort; ++k) {
            const Vec3 p = along.curve->evaluate(along.from + (along.to - along.from) * k /
                                                                  static_cast<double>(kStepsShort));
            const Vec2 uv = surface.invert(p);
            most = std::max(most, surface.evaluate(uv.x, uv.y).distanceTo(p));
        }
        return most;
    };
    // Where the part goes round the corner, what is between them past the edge is a face there.
    // That may be too thin for one where they are farther apart, too: then the deeper one goes on
    // down the edge itself, which is as wide there as that is.
    const bool before = nearest != nullptr && (nearest->t > met[high].onLine) == of[high]->atStart;
    const bool isThin =
        nearest != nullptr && !before &&
        roundIn(nearest->point, met[high].at, met[deep].at) <= kLeastRound * tolerance.linear;
    if (isThin) {
        const double most = 2.0 * kLeastFace * tolerance.linear;
        const double miss = missOf(below);
        const double wide = std::max(miss, nearest->point.distanceTo(met[high].at));
        if (wide <= most) {
            if (off <= most) return atOnePlace(wide + 0.5 * off);
            const std::size_t side = add(corner, met[high].at, wide);
            const std::size_t bottom = add(corner, met[deep].at);
            const std::size_t edge = add(corner, Corner::Run{met[high].run, 0, side, nullptr, {}});
            Stretch along = below;
            along.tolerance = std::max(along.tolerance, miss);
            const std::size_t on = add(corner, Corner::Run{along, side, bottom, nullptr, {}});
            const std::size_t seam = add(corner, Corner::Run{{}, *top, side, nullptr, {0, 1, {}}});
            corner.ends[high].at[other[high]] = side;
            corner.ends[deep].at[other[deep]] = bottom;
            corner.ends[high].out[other[high]] = {{edge, true}};
            corner.ends[deep].out[other[deep]] = {{edge, true}, {on, true}};
            across(high, {{seam, true}});
            across(deep, {{seam, true}, {on, true}});
            return corner;
        }
    }
    if (nearest == nullptr) {
        return failed(corner, high,
                      "it does not come to the blend of the edge " +
                          nameOf(*of[deep]->along->edge) + " on " + nameOf(face),
                      true);
    }
    const std::size_t bottom = add(corner, met[deep].at);
    corner.ends[deep].at[other[deep]] = bottom;
    const std::size_t end = add(corner, nearest->point, nearest->tolerance);
    const std::size_t seam = add(corner, Corner::Run{{}, *top, end, nullptr, {0, 1, {}}});
    const std::size_t cut =
        add(corner, Corner::Run{{}, end, bottom, before ? &face : nullptr, {deep, deep, &face}});
    across(deep, {{seam, true}, {cut, true}});
    if (before) {
        const std::size_t edge = add(corner, Corner::Run{met[deep].run, 0, bottom, nullptr, {}});
        corner.ends[deep].out[other[deep]] = {{edge, true}};
        corner.ends[high].out[other[high]] = {{edge, true}, {cut, false}};
        corner.ends[high].stop[other[high]] = nearest->t;
        corner.ends[high].at[other[high]] = end;
        across(high, {{seam, true}});
        return corner;
    }
    if (isThin) {
        return failed(corner, high,
                      "it is so nearly of one size with the blend of the edge " +
                          nameOf(*of[deep]->along->edge) +
                          " that what is between them, where the part goes round the corner, is"
                          " thinner than can be told");
    }
    const std::size_t side = add(corner, met[high].at);
    const std::size_t edge = add(corner, Corner::Run{met[high].run, 0, side, nullptr, {}});
    const std::size_t on = add(corner, Corner::Run{below, side, bottom, nullptr, {}});
    const std::size_t past =
        add(corner,
            Corner::Run{{line.curve, nearest->t, met[high].onLine, 0.0}, end, side, nullptr, {}});
    corner.ends[deep].out[other[deep]] = {{edge, true}, {on, true}};
    corner.ends[high].out[other[high]] = {{edge, true}};
    corner.ends[high].at[other[high]] = side;
    across(high, {{seam, true}, {past, true}});
    // Each the other way than the deeper blend, the higher one and the deeper one's side have it.
    Corner::Cap cap;
    cap.surface = face.exactSurface;
    cap.reversed = face.reversed != of[high]->band->convex;
    cap.of = high;
    const auto against = [&](std::size_t e, std::size_t run) {
        for (const Corner::Step& step : corner.ends[e].across) {
            if (step.run == run) cap.round.push_back({run, step.forward == of[e]->atStart});
        }
    };
    against(deep, cut);
    against(high, past);
    // On the left of the blend its side runs out along `out` where it ends, on the right back.
    cap.round.push_back({on, (other[deep] == 0) == of[deep]->atStart});
    corner.caps.push_back(std::move(cap));
    return corner;
}

Corner ballOf(const std::vector<Arrival>& ends, double radius, double reach,
              const math::ModelTolerance& tolerance) {
    Corner corner;
    corner.places.push_back(ownPlace(ends.front()));
    corner.ends.resize(ends.size());
    const Vec3 own = corner.places.front().at;
    // Which of them is next to each, on either side.
    std::vector<std::array<std::size_t, 2>> beside(ends.size());
    for (std::size_t e = 0; e < ends.size(); ++e) {
        for (const std::size_t i : {0u, 1u}) {
            const topo::HalfEdge& next = nextTo(ends[e], i);
            const auto found = std::find_if(ends.begin(), ends.end(), [&](const Arrival& each) {
                return each.along->edge == next.edge;
            });
            if (found == ends.end()) {
                return failed(corner, e,
                              "it meets others at a corner where the edge " + nameOf(*next.edge) +
                                  " is not blended, which is not supported yet");
            }
            beside[e][i] = static_cast<std::size_t>(found - ends.begin());
        }
    }

    // The ball's centre is where the paths along any two of them cross.
    const Line& path = ends.front().band->path;
    const Arrival& next = ends[beside[0][0]];
    const auto centre = crossed(path, nearOf(ends.front(), path), next.band->path,
                                nearOf(next, next.band->path), own, reach, tolerance);
    if (!centre) return failed(corner, 0, "there is no ball that large in the corner", true);
    const auto noBall = [&](std::size_t e) {
        return failed(corner, e,
                      "it meets others at a corner where no one ball touches all the faces: " +
                          facesRound(ends));
    };
    constexpr std::size_t kNone = static_cast<std::size_t>(-1);
    std::vector<std::array<std::size_t, 2>> touch(ends.size(), {kNone, kNone});
    Corner::Cap patch;
    patch.kind = Corner::Cap::Kind::Patch;
    for (std::size_t e = 0; e < ends.size(); ++e) {
        const Band& band = *ends[e].band;
        if (band.path.curve == nullptr) return noBall(e);
        const double near = nearOf(ends[e], band.path);
        double t = band.path.curve->closestParameter(centre->at);
        if (band.path.curve->periodic()) {
            const double period = band.path.curve->range().max - band.path.curve->range().min;
            t = intoWindow(t, near - 0.5 * period, period);
        }
        if (band.path.curve->evaluate(t).distanceTo(centre->at) > tolerance.linear) {
            return noBall(e);
        }
        for (const std::size_t i : {0u, 1u}) {
            const Line& line = band.touches[i];
            if (line.curve == nullptr) return noBall(e);
            // A line's places and its path's are at the same parameters, in one plane across.
            const Vec3 at = line.curve->evaluate(t);
            const std::size_t other = beside[e][i];
            const std::size_t j =
                beside[other][0] == e && &faceOf(ends[other], 0) == &faceOf(ends[e], i) ? 0 : 1;
            std::size_t& place = touch[e][i];
            if (touch[other][j] != kNone) {
                place = touch[other][j];
                const double off = corner.places[place].at.distanceTo(at);
                if (off > tolerance.linear) return noBall(e);
                corner.places[place].tolerance = std::max(corner.places[place].tolerance, off);
            } else {
                place = add(corner, at, centre->off);
            }
            corner.ends[e].stop[i] = t;
            corner.ends[e].at[i] = place;
        }
        const std::array<Vec3, 2> at = {corner.places[touch[e][0]].at,
                                        corner.places[touch[e][1]].at};
        const std::size_t arc =
            add(corner, Corner::Run{arcRound(centre->at, at[0], at[1], centre->off),
                                    touch[e][0],
                                    touch[e][1],
                                    nullptr,
                                    {}});
        corner.ends[e].across = {{arc, true}};
        patch.round.push_back({arc, ends[e].atStart});
    }
    // The poles and the seam on the far side of the corner, and the patch clear of them: all of it
    // is less than a quarter turn from the way to the corner.
    const Vec3 out = own - centre->at;
    const Vec3 up = out.cross(corner.places[touch[0][0]].at - centre->at);
    patch.surface =
        std::make_shared<geo::Sphere>(geo::Frame::fromAxis(centre->at, up, out), radius);
    patch.reversed = true;  // a ball's own way out is to the corner, whichever a band's is
    corner.caps.push_back(std::move(patch));
    return corner;
}

void findCrossings(Corner& corner, const std::vector<Arrival>& ends, double reach,
                   const math::ModelTolerance& tolerance) {
    for (Corner::Run& run : corner.runs) {
        if (run.along.curve != nullptr) continue;
        const Vec3 start = corner.places[run.from].at;
        const Vec3 stop = corner.places[run.to].at;
        // Across a band it runs from the one line to the other, round a ball less than half way;
        // along it, anywhere.
        const auto of = [&](std::size_t e) {
            const Corner::Ending& ending = corner.ends[e];
            return bandBox(*ends[e].band, corner.places[ending.at[0]].at,
                           corner.places[ending.at[1]].at, kPast, reach);
        };
        // On a flat ring round an axis: how far from it.
        const auto isBetween = [&](std::size_t e, const Vec3& point, double off) {
            if (ends[e].band->across != RunsAcross::Neither) return true;
            const auto out = [&](const Vec3& p) {
                return ends[e].band->surface->invert(p).length();
            };
            const double one = out(corner.places[corner.ends[e].at[0]].at);
            const double two = out(corner.places[corner.ends[e].at[1]].at);
            return out(point) >= std::min(one, two) - off && out(point) <= std::max(one, two) + off;
        };
        const Corner::Crossing& of2 = run.crossing;
        const topo::Face* face = of2.face;
        const std::string on =
            face != nullptr ? "the face it ends at, " + nameOf(*face) + ","
                            : "the blend of the edge " + nameOf(*ends[of2.other].along->edge);
        const std::shared_ptr<const geo::Surface>& past =
            face != nullptr ? face->exactSurface : ends[of2.other].band->surface;
        const auto isTraced = [&](Traced how) {
            const auto direct =
                mitreBetween(*ends[of2.one].band->surface, *past, start, stop, how, tolerance);
            if (direct) run.along = *direct;
            return direct.has_value();
        };
        // The two may be too nearly one where they meet to be searched for, and a search of a fit
        // takes long: what it would find is where the ends of it are.
        const bool isOfFit = ends[of2.one].band->surface->kind() == geo::SurfaceKind::Nurbs ||
                             past->kind() == geo::SurfaceKind::Nurbs;
        if (isTraced(Traced::NearlyOne) || (isOfFit && isTraced(Traced::Closely))) continue;
        // The face from the middle of the crossing on, and not from the corner: that may be at a
        // pole of it, which is on no side of itself.
        const auto crossed = surfacesMeet(
            ends[of2.one].band->surface, of(of2.one), past,
            face != nullptr ? boxRound(*face->exactSurface, (start + stop) * 0.5, reach)
                            : of(of2.other),
            tolerance);
        if (!crossed.problem.empty()) {
            if (isTraced(Traced::AtAll)) continue;
            failed(corner, of2.one,
                   "where it meets " + on + " could not be found: " + crossed.problem);
            return;
        }
        const geo::Surface& one = *ends[of2.one].band->surface;
        const geo::Surface& other = *past;
        const auto isOnBoth = [&](const Vec3& p) {
            const std::array<const geo::Surface*, 2> both = {&one, &other};
            return std::all_of(both.begin(), both.end(), [&](const geo::Surface* surface) {
                const Vec2 uv = surface->invert(p);
                return surface->evaluate(uv.x, uv.y).distanceTo(p) <= tolerance.linear;
            });
        };
        int found = 0;
        for (const geo::intersect::Branch& branch : crossed.branches) {
            const auto along = between(branch, corner.places[run.from], corner.places[run.to],
                                       tolerance, isOnBoth);
            if (!along) continue;
            const geo::Curve3& curve = *branch.curve;
            const double period = curve.periodic() ? curve.range().max - curve.range().min : 0.0;
            const double off = 2.0 * reachOf(tolerance, branch.tolerance);
            const auto offer = [&](double until) {
                const Vec3 middle = curve.evaluate(0.5 * (along->from + until));
                if (!isBetween(of2.one, middle, off)) return;
                if (face == nullptr && !isBetween(of2.other, middle, off)) return;
                ++found;
                run.along = {branch.curve, along->from, until, branch.tolerance};
            };
            offer(along->to);
            // A ring is crossed all round by what it may be crossed by only between its lines.
            const bool ring =
                ends[of2.one].band->across == RunsAcross::Neither ||
                (face == nullptr && ends[of2.other].band->across == RunsAcross::Neither);
            if (ring && period > 0.0 && branch.t1 - branch.t0 >= kTurn * period) {
                offer(along->to + (along->to < along->from ? period : -period));
            }
        }
        if (found != 1) {
            failed(corner, of2.one, on + " does not cross it in one curve from side to side", true);
            return;
        }
        for (const bool last : {false, true}) {
            Corner::Place& place = corner.places[last ? run.to : run.from];
            const Vec3 end = run.along.curve->evaluate(last ? run.along.to : run.along.from);
            const double off = end.distanceTo(place.at);
            // By as much more as the crossing, and its course on either surface, may be off a fit.
            if (off > 0.5 * tolerance.linear) {
                place.tolerance = std::max(place.tolerance, off + 0.5 * tolerance.linear);
            }
        }
    }
}

}  // namespace hz::model::exact
