#include "End.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "Across.h"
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
/// As much of a turn as is taken for a whole one, so that it is no more than one.
constexpr double kTurn = 1.0 - 1e-12;
/// Places looked at along a line to see whether it is on a surface.
constexpr int kLooks = 4;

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

End failed(End end, std::string why, bool tooLarge = false) {
    end.problem = std::move(why);
    end.tooLarge = tooLarge;
    return end;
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

Meeting meet(const Leaving& f, const topo::Face& face, const Line& touch, double near,
             const Vec3& corner, const Vec3& toward, double reach,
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
    if (touch.curve == nullptr) {
        offer(touch.point, 0.0);
    } else {
        const geo::Curve3& line = *touch.curve;
        const double half = line.periodic() ? 0.5 * kTurn * (line.range().max - line.range().min)
                                            : reach / line.derivatives(near).d1.length();
        const auto met2 =
            geo::intersect::intersect(line, {near - half, near + half}, face.exactSurface,
                                      boxRound(*face.exactSurface, corner, reach), tolerance);
        if (!met2.problem.empty()) {
            met.problem =
                "where it ends on " + nameOf(face) + " could not be found: " + met2.problem;
            return met;
        }
        for (const geo::intersect::CurvePoint& p : met2.points) offer(p.point, p.t);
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

}  // namespace

End endOf(const topo::HalfEdge& along, bool atStart, const Band& band, double reach,
          const math::ModelTolerance& tolerance) {
    const topo::HalfEdge& in = atStart ? *along.twin : along;  // it comes to the corner
    End end;
    end.corner = in.twin->origin;
    const topo::HalfEdge* onLeft = nextOn(in);
    const topo::HalfEdge* onRight = nextOnTwins(in);
    const topo::Face* face = onLeft->twin->face;
    if (onLeft == in.twin || onRight == &in || face == in.twin->face) {
        return failed(std::move(end), "it ends at a corner with no face there to end at");
    }
    for (const topo::HalfEdge* h = onLeft; h != onRight; h = h->twin->next) {
        if (h->twin->face != face) {
            return failed(std::move(end),
                          "it ends where several faces meet, which is not"
                          " supported yet");
        }
    }
    end.face = face;

    const Leaving own = leaving(*in.twin);
    const Vec3 corner = own.edge->exactCurve->evaluate(own.from);
    const Vec3 way = own.edge->exactCurve->derivatives(own.from).d1.normalized() *
                     (own.to < own.from ? 1.0 : -1.0);
    const Vec2 uv = face->exactSurface->invert(corner);
    const double through = face->exactSurface->normal(uv.x, uv.y).dot(way);
    if (std::abs(through) <= kSmooth) {
        return failed(std::move(end), "it runs along the face it ends at, " + nameOf(*face));
    }
    end.reversed = through < 0.0;

    // By the side of the blend's own half-edge, which `in` may run against.
    const std::array<const topo::HalfEdge*, 2> next = {atStart ? onRight : onLeft,
                                                       atStart ? onLeft : onRight};
    const std::array<const topo::Face*, 2> faces = {along.face, along.twin->face};
    const Vec3 blendWay = atStart ? way * -1.0 : way;
    for (const std::size_t i : {0u, 1u}) {
        const Line& touch = band.touches[i];
        // Into the face from the edge.
        const Vec3 toward = outOf(*faces[i], corner).cross(blendWay) * (i == 0 ? 1.0 : -1.0);
        const Meeting met = meet(leaving(*next[i]), *face, touch, atStart ? touch.from : touch.to,
                                 corner, toward, reach, tolerance);
        if (!met.problem.empty()) return failed(std::move(end), met.problem, met.tooLarge);
        if (met.pastEnd) {
            return failed(std::move(end),
                          "it would run past the end of the edge " + nameOf(*next[i]->edge) +
                              ", which it ends at",
                          true);
        }
        end.at[i] = met.at;
        end.stop[i] = met.onLine;
        end.side[i] = met.run;
        end.beyond[i] = met.backward;
    }
    return end;
}

End jointOf(const Taken& from, const Band& before, const Taken& to, const Band& after,
            const math::ModelTolerance& tolerance) {
    End end;
    end.corner = to.along->origin;
    const auto place = [](const Line& line, double t) {
        return line.curve ? line.curve->evaluate(t) : line.point;
    };
    const std::string both = nameOf(from.edge()) + " and " + nameOf(to.edge());
    double off = 0.0;
    for (const std::size_t i : {0u, 1u}) {
        end.at[i] = place(before.touches[i], before.touches[i].to);
        off = std::max(off, end.at[i].distanceTo(place(after.touches[i], after.touches[i].from)));
    }
    const Vec3 centre = place(before.path, before.path.to);
    off = std::max(off, centre.distanceTo(place(after.path, after.path.from)));
    if (off > tolerance.linear || before.convex != after.convex) {
        return failed(std::move(end), "it does not go over from one to the other of " + both);
    }

    // On each side the faces are one, or there is one edge between them.
    const std::array<const topo::HalfEdge*, 2> between = {
        from.along->next == to.along ? nullptr : from.along->next,
        from.along->twin->prev == to.along->twin ? nullptr : to.along->twin->next};
    const std::array<const topo::HalfEdge*, 2> meets = {
        to.along, from.along->twin};  // what follows that edge round the corner
    for (const std::size_t i : {0u, 1u}) {
        const topo::HalfEdge* h = between[i];
        if (h == nullptr) continue;
        if (h->twin->next != meets[i]) {
            return failed(std::move(end), "several edges lie between " + both +
                                              " where they meet, which is not supported yet");
        }
        if (h->face == h->twin->face) continue;  // its own seam
        const Leaving leaves = leaving(*h);
        const geo::Curve3& curve = *leaves.edge->exactCurve;
        const double sense = leaves.to < leaves.from ? -1.0 : 1.0;
        const double period = curve.periodic() ? curve.range().max - curve.range().min : 0.0;
        const double t = curve.closestParameter(end.at[i]);
        double run = (t - leaves.from) * sense;
        if (period > 0.0) run -= period * std::floor(run / period);
        const double close = 2.0 * reachOf(tolerance, leaves.edge->tolerance);
        if (curve.evaluate(t).distanceTo(end.at[i]) > close || run < 0.0) {
            return failed(std::move(end), "it does not go over from one to the other of " + both +
                                              " along the edge " + nameOf(*leaves.edge));
        }
        if (run > std::abs(leaves.to - leaves.from) &&
            curve.evaluate(leaves.to).distanceTo(end.at[i]) > close) {
            return failed(std::move(end),
                          "it would run past the end of the edge " + nameOf(*leaves.edge) +
                              ", which it crosses",
                          true);
        }
        end.side[i] = {leaves.edge->exactCurve, leaves.from, leaves.from + sense * run,
                       leaves.edge->tolerance};
    }

    if (isOn(*before.surface, after, tolerance)) return end;
    if (!before.rolled) {
        const Vec3 across = end.at[1] - end.at[0];
        end.across = {std::make_shared<geo::LineCurve>(end.at[0], across.normalized()), 0.0,
                      across.length(), off};
        return end;
    }
    const Vec3 out = end.at[0] - centre;
    const Vec3 last = end.at[1] - centre;
    const geo::Frame round = geo::Frame::fromAxis(centre, out.cross(last), out);
    end.across = {std::make_shared<geo::CircleCurve>(round, out.length()), 0.0,
                  std::atan2(last.dot(round.y), last.dot(round.x)), off};
    return end;
}

void crossAt(End& end, const Band& band, double reach, const math::ModelTolerance& tolerance) {
    const geo::Surface& surface = *band.surface;
    const std::array<Vec2, 2> uv = {surface.invert(end.at[0]), surface.invert(end.at[1])};
    // Across the band it runs from the one to the other, round a ball less than half way; along it,
    // anywhere.
    geo::intersect::UvBox box = boxRound(surface, end.at[0], reach);
    if (band.across != RunsAcross::Neither) {
        const bool isU = band.across == RunsAcross::U;
        const double a = isU ? uv[0].x : uv[0].y;
        double b = isU ? uv[1].x : uv[1].y;
        if (isU ? surface.periodicU() : surface.periodicV()) {
            b += math::kTwoPi * std::round((a - b) / math::kTwoPi);
        }
        const double past = kPast * std::abs(a - b);
        geo::Interval& across = isU ? box.u : box.v;
        // What is not periodic keeps to its range, and a cone to its side of its tip.
        const bool held = isU ? !surface.periodicU() : !surface.periodicV();
        const geo::Interval within = across;
        across = {std::min(a, b) - past, std::max(a, b) + past};
        if (held) {
            across = {std::max(across.min, within.min), std::min(across.max, within.max)};
        }
    }
    // Of a flat ring round an axis: how far from it.
    const double near = std::min(uv[0].length(), uv[1].length());
    const double far = std::max(uv[0].length(), uv[1].length());
    const auto isBetween = [&](const Vec3& point, double off) {
        if (band.across != RunsAcross::Neither) return true;
        const double out = surface.invert(point).length();
        return out >= near - off && out <= far + off;
    };

    const auto crossed = geo::intersect::intersect(
        band.surface, box, end.face->exactSurface,
        boxRound(*end.face->exactSurface, end.corner->point, reach), tolerance);
    if (!crossed.problem.empty()) {
        end.problem =
            "where it ends on " + nameOf(*end.face) + " could not be found: " + crossed.problem;
        return;
    }
    int found = 0;
    for (const geo::intersect::Branch& branch : crossed.branches) {
        const geo::Curve3& curve = *branch.curve;
        const double period = curve.periodic() ? curve.range().max - curve.range().min : 0.0;
        const double off = 2.0 * reachOf(tolerance, branch.tolerance);
        const auto at = [&](const Vec3& point) -> std::optional<double> {
            double t = curve.closestParameter(point);
            if (period > 0.0) t = intoWindow(t, branch.t0 - 1e-9 * period, period);
            t = std::clamp(t, branch.t0, branch.t1);
            if (curve.evaluate(t).distanceTo(point) > off) return std::nullopt;
            return t;
        };
        const std::optional<double> from = at(end.at[0]);
        const std::optional<double> to = at(end.at[1]);
        if (!from || !to || *from == *to) continue;
        const auto offer = [&](double until) {
            if (!isBetween(curve.evaluate(0.5 * (*from + until)), off)) return;
            ++found;
            end.across = {branch.curve, *from, until, branch.tolerance};
        };
        offer(*to);
        // A ring is crossed all round by what it may be crossed by only between its two lines.
        if (band.across == RunsAcross::Neither && period > 0.0 &&
            branch.t1 - branch.t0 >= kTurn * period) {
            offer(*to + (*to < *from ? period : -period));
        }
    }
    if (found != 1) {
        end.problem = "the face it ends at, " + nameOf(*end.face) +
                      ", does not cross it in one curve from side to side";
        end.tooLarge = true;
    }
}

}  // namespace hz::model::exact
