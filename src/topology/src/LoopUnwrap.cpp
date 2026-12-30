#include "horizon/topology/LoopUnwrap.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"

namespace hz::topo {

namespace {

using math::Vec2;
using math::Vec3;

Vec2 sampleAt(const HalfEdge& h, int i, int samples) {
    return h.pcurve->evaluate(loopSampleParameter(h, i, samples));
}

double periodOf(bool periodic, geo::Interval r) {
    const double p = r.max - r.min;
    return periodic && std::isfinite(p) ? p : 0.0;
}

/// A run along a pole or an apex this near a whole number of turns, in turns, is a whole turn: a
/// run of 0, between two edges that come to the point at one longitude, goes all the way round it,
/// for between them there is no face. So is a loop no wider than this no face as it is laid. A
/// guard on parameter arithmetic (the runs are differences of pcurve ends), not a geometric
/// tolerance, and far below one: across a ball it is a thirtieth of the resolution of a model of
/// that size.
constexpr double kWholeTurn = 1e-9;

/// Whether the ring comes to join @p k along one side of an edge and leaves it along the other: a
/// seam's two sides, or a slit's. Where the join is at a pole or an apex the face is all round
/// that, however its pcurves are written.
bool turnsBack(const std::vector<const HalfEdge*>& ring, std::size_t k) {
    const Edge* edge = ring[k]->edge;
    return edge != nullptr && ring.size() > 1 && ring[(k == 0 ? ring.size() : k) - 1]->edge == edge;
}

/// The join @p k of a ring laid out as @p out: from the end of half-edge k - 1 (the last for k = 0)
/// to the start of half-edge k.
struct Join {
    const LoopSegment& last;
    const LoopSegment& first;
    double allowance;
};
Join joinAt(const LoopPolygon& out, std::size_t k, std::size_t perEdge,
            const std::vector<double>& joinAllowance) {
    return {k == 0 ? out.back() : out[k * perEdge - 1], out[k * perEdge],
            joinAllowance[(k == 0 ? joinAllowance.size() : k) - 1]};
}

/// Whether @p join runs along a pole or an apex, u (or else v) running round it: the surface is one
/// point along the whole period line through the join, and the join moves along it.
bool runsRoundPoint(const Join& join, const geo::Surface& surface, bool alongU, double period) {
    const Vec2 turn = alongU ? Vec2(period, 0.0) : Vec2(0.0, period);
    return runsAlongPoint(surface, join.last.b, join.last.b + turn, join.allowance) &&
           runsAlongPoint(surface, join.last.b, join.first.a, join.allowance);
}

/// Lays each run of @p out, the loop of @p ring, along a pole or an apex round it the way
/// @p counterClockwise says, within a period, where the changes cancel (the loop still closes) and
/// the loop then runs that way; otherwise leaves @p out as it was.
void turnPoleRuns(LoopPolygon& out, const std::vector<const HalfEdge*>& ring, std::size_t perEdge,
                  const geo::Surface& surface, double periodU, double periodV,
                  const std::vector<double>& joinAllowance, bool counterClockwise) {
    const std::size_t joins = ring.size();
    const LoopPolygon before = out;
    for (const bool alongU : {true, false}) {
        const double period = alongU ? periodU : periodV;
        if (!(period > 0.0)) continue;
        std::vector<double> change(joins, 0.0);
        double total = 0.0;
        // Runs from a place near the pole to the same place, which may be no turn round it.
        std::vector<std::pair<std::size_t, double>> perhaps;
        for (std::size_t k = 0; k < joins; ++k) {
            const Join join = joinAt(out, k, perEdge, joinAllowance);
            if (!runsRoundPoint(join, surface, alongU, period)) continue;
            const LoopSegment& last = join.last;
            const LoopSegment& first = join.first;
            const Vec2 end = last.b;
            const Vec2 start = first.a;
            // The side of the pole's line the face lies on: where the chords beside the join go.
            const double line = alongU ? 0.5 * (end.y + start.y) : 0.5 * (end.x + start.x);
            // One that runs along the line, round the pole itself, says nothing of it.
            const auto d = surface.derivatives(end.x, end.y);
            const double speed = (alongU ? d.dv : d.du).length();
            const auto in = [&](double x) {
                return speed > 0.0 && std::fabs(x - line) * speed <= join.allowance ? 0.0
                                                                                    : x - line;
            };
            const double inBefore = in(alongU ? last.a.y : last.a.x);
            const double inAfter = in(alongU ? first.b.y : first.b.x);
            if (inBefore * inAfter < 0.0 || (inBefore == 0.0 && inAfter == 0.0)) continue;
            const double side = inBefore + inAfter > 0.0 ? 1.0 : -1.0;
            // Counter-clockwise, the face is on the run's left: a run along u goes toward +u
            // with the face above it (+v), a run along v toward +v with the face before it (-u).
            const double way = (alongU ? side : -side) * (counterClockwise ? 1.0 : -1.0);
            const double run = alongU ? start.x - end.x : start.y - end.y;
            const double whole = std::round(run / period) * period;
            double laid = 0.0;
            const bool back = turnsBack(ring, k);
            if (back || std::fabs(run - whole) <= kWholeTurn * period) {
                laid = way * period;  // a whole turn round the pole
                if (!back) perhaps.emplace_back(k, way * period);
            } else {
                laid = way > 0.0 ? run - std::floor(run / period) * period
                                 : run - std::ceil(run / period) * period;
            }
            change[k] = std::round((laid - run) / period) * period;
            total += change[k];
        }
        // They are none where the loop closes without them all: a seam that starts a hair off an
        // apex, and what goes round that between the seam's two sides.
        double turns = 0.0;
        for (const auto& [k, turn] : perhaps) turns += turn;
        if (!perhaps.empty() && std::round(total / period) != 0.0 &&
            std::round((total - turns) / period) == 0.0) {
            for (const auto& [k, turn] : perhaps) change[k] -= turn;
            total -= turns;
        }
        if (std::round(total / period) != 0.0) continue;  // the loop would no longer close
        // Each join's change moves every chord after it; the closing join (k = 0) takes the rest.
        for (std::size_t k = 1; k < joins; ++k) {
            if (change[k] == 0.0) continue;
            const Vec2 move = alongU ? Vec2(change[k], 0.0) : Vec2(0.0, change[k]);
            for (std::size_t c = k * perEdge; c < out.size(); ++c) {
                out[c].shift += move;
                out[c].a += move;
                out[c].b += move;
            }
        }
    }
    if (loopTurn(out, periodU, periodV) != (counterClockwise ? 1 : -1)) out = before;
}

/// Whether the loop of @p ring, laid out as @p out, comes to a pole or an apex along one side of an
/// edge and leaves it along the other without having gone round it.
bool missesATurn(const LoopPolygon& out, const std::vector<const HalfEdge*>& ring,
                 std::size_t perEdge, const geo::Surface& surface, double periodU, double periodV,
                 const std::vector<double>& joinAllowance) {
    for (std::size_t k = 0; k < ring.size(); ++k) {
        if (!turnsBack(ring, k)) continue;
        const Join join = joinAt(out, k, perEdge, joinAllowance);
        const Vec2 run = join.first.a - join.last.b;
        for (const bool alongU : {true, false}) {
            const double period = alongU ? periodU : periodV;
            if (period > 0.0 && std::fabs(alongU ? run.x : run.y) < 0.5 * period &&
                runsRoundPoint(join, surface, alongU, period)) {
                return true;
            }
        }
    }
    return false;
}

}  // namespace

LoopSense loopSense(const Face& face, bool outer) {
    return outer != face.reversed ? LoopSense::CounterClockwise : LoopSense::Clockwise;
}

bool runsAlongPoint(const geo::Surface& surface, const Vec2& from, const Vec2& to,
                    double allowance) {
    const math::Vec3 p = surface.evaluate(from.x, from.y);
    const math::Vec3 q = surface.evaluate(to.x, to.y);
    if (!((p - q).length() <= allowance)) return false;
    for (int i = 1; i + 1 < kLoopSamples; ++i) {
        const Vec2 m = from + (to - from) * (static_cast<double>(i) / (kLoopSamples - 1));
        const math::Vec3 x = surface.evaluate(m.x, m.y);
        if (!((x - p).length() <= allowance) || !((x - q).length() <= allowance)) return false;
    }
    return true;
}

bool joins(const geo::Surface& surface, const Vec2& a, const Vec2& b, double allowance) {
    const auto d = surface.derivatives(a.x, a.y);
    const auto close = [&](double x, double y, double speed, double period) {
        double diff = std::fabs(x - y);
        if (period > 0.0) {
            diff = std::fmod(diff, period);
            diff = std::min(diff, period - diff);
        }
        return speed <= 0.0 || diff * speed <= allowance;
    };
    if (close(a.x, b.x, d.du.length(), uPeriod(surface)) &&
        close(a.y, b.y, d.dv.length(), vPeriod(surface))) {
        return true;
    }
    return runsAlongPoint(surface, a, b, allowance);
}

bool mayComeToAPoint(const geo::Surface& surface) {
    switch (surface.kind()) {
        case geo::SurfaceKind::Plane:
        case geo::SurfaceKind::Cylinder:
            return false;
        case geo::SurfaceKind::Torus:
            return !surface.periodicV();  // where its tube reaches its axis it does not close
        case geo::SurfaceKind::Cone:
        case geo::SurfaceKind::Sphere:
        case geo::SurfaceKind::Nurbs:
            break;
    }
    return true;
}

std::optional<double> pointBeyond(const geo::Surface& surface, bool alongU, bool up,
                                  const Vec2& from, double allowance) {
    if (const auto* cone = dynamic_cast<const geo::Cone*>(&surface)) {
        const double rate = std::tan(cone->halfAngle()) * cone->axialScale();
        if (!alongU || rate == 0.0) return std::nullopt;
        const double apex = -cone->radius() / rate;
        return (apex > from.y) == up ? std::make_optional(apex) : std::nullopt;
    }
    if (!mayComeToAPoint(surface)) return std::nullopt;
    const geo::Interval range = alongU ? surface.vRange() : surface.uRange();
    const double end = up ? range.max : range.min;
    const Vec2 a = alongU ? Vec2(from.x, end) : Vec2(end, from.y);
    const Vec2 b = a + (alongU ? Vec2(uPeriod(surface), 0.0) : Vec2(0.0, vPeriod(surface)));
    return runsAlongPoint(surface, a, b, allowance) ? std::make_optional(end) : std::nullopt;
}

int loopSamplesFor(const std::vector<const HalfEdge*>& ring, const geo::Surface& surface) {
    // Its ends and three between: enough to see on which side of another loop one is that touches
    // it at a corner or half way.
    constexpr int kStraight = 5;
    const bool isStraight = surface.kind() == geo::SurfaceKind::Plane &&
                            std::all_of(ring.begin(), ring.end(), [](const HalfEdge* h) {
                                return dynamic_cast<const geo::Line2D*>(h->pcurve.get()) != nullptr;
                            });
    return isStraight ? kStraight : kLoopSamples;
}

double loopSampleParameter(const HalfEdge& h, int i, int samples) {
    return h.pcurveStart + (h.pcurveEnd - h.pcurveStart) * i / (samples - 1);
}

double uPeriod(const geo::Surface& surface) {
    return periodOf(surface.periodicU(), surface.uRange());
}

double vPeriod(const geo::Surface& surface) {
    return periodOf(surface.periodicV(), surface.vRange());
}

bool loopHalfEdges(const Face& face, const Wire& wire, std::vector<const HalfEdge*>& ring) {
    ring.clear();
    // One of those walked, farther on each time (Brent): met again, the rest goes round without
    // the wire's first.
    const HalfEdge* passed = nullptr;
    std::size_t until = 1;
    for (const HalfEdge* he = wire.halfEdge; he != nullptr && he->face == &face;) {
        ring.push_back(he);
        if (ring.size() == until) {
            passed = he;
            until *= 2;
        }
        he = he->next;
        if (he == wire.halfEdge) return true;
        if (he == passed) return false;
    }
    return false;
}

double joinAllowance(const HalfEdge& h, const math::ModelTolerance& tolerance) {
    return joinAllowance(h, *h.next, tolerance);
}

double joinAllowance(const HalfEdge& h, const HalfEdge& next,
                     const math::ModelTolerance& tolerance) {
    return tolerance.effective(std::max(h.edge->tolerance, next.origin->tolerance)) +
           tolerance.effective(std::max(next.edge->tolerance, next.origin->tolerance));
}

bool unwrapLoop(const std::vector<const HalfEdge*>& ring, int samples, const geo::Surface& surface,
                double periodU, double periodV, const std::vector<double>& joinAllowance,
                LoopPolygon& out, LoopSense sense) {
    out.clear();
    Vec2 prevEnd;
    for (size_t k = 0; k < ring.size(); ++k) {
        const HalfEdge* h = ring[k];
        Vec2 shift;
        const Vec2 start = sampleAt(*h, 0, samples);
        if (!out.empty()) {
            // A raw jump that is already the same point within the join's allowance (a rounding,
            // or a pole or apex, where a derivative vanishes) is not a wrap; nor is one that runs
            // along a point of the surface, though a pcurve ends a hair off the pole, where the
            // derivative at that end alone would call it one. Each is a move along the singular
            // side; the same measures the join check takes. Which way round it runs is the
            // loop's to say: see the closing check below, and the face's (turnPoleRuns).
            const double allowance = joinAllowance[k - 1];
            const auto d = surface.derivatives(prevEnd.x, prevEnd.y);
            const double dx = prevEnd.x - start.x;
            const double dy = prevEnd.y - start.y;
            const bool wrapU = periodU > 0.0 && std::fabs(dx) * d.du.length() > allowance;
            const bool wrapV = periodV > 0.0 && std::fabs(dy) * d.dv.length() > allowance;
            if ((wrapU || wrapV) && !runsAlongPoint(surface, prevEnd, start, allowance)) {
                if (wrapU) shift.x = std::round(dx / periodU) * periodU;
                if (wrapV) shift.y = std::round(dy / periodV) * periodV;
            }
        }
        Vec2 a = start + shift;
        for (int i = 1; i < samples; ++i) {
            const double t0 = loopSampleParameter(*h, i - 1, samples);
            const double t1 = loopSampleParameter(*h, i, samples);
            const Vec2 b = h->pcurve->evaluate(t1) + shift;
            out.push_back({h->pcurve.get(), t0, t1, shift, a, b});
            a = b;
        }
        prevEnd = a;
        const auto there = surface.derivatives(a.x, a.y);
        const double speed = std::max(there.du.length(), there.dv.length());
        if (speed > 0.0 && samples > 1) out.back().join = joinAllowance[k] / speed;
    }
    if (out.empty()) return true;
    const auto d = surface.derivatives(prevEnd.x, prevEnd.y);
    const double allowance = joinAllowance[ring.size() - 1];
    const auto winds = [&](double gap, double period, double speed) {
        return period > 0.0 && std::fabs(gap) * speed > allowance &&
               std::round(gap / period) != 0.0 &&
               !runsAlongPoint(surface, prevEnd, out.front().a, allowance);
    };
    // A loop through a pole or apex may take the whole periods it winds at the singular join
    // rather than at a regular one: a cone's loop that wraps at its rim runs, reversed (a mirrored
    // copy's), round the cone at its apex instead. Where the loop closes only after winding, the
    // periods are taken at the last join that is the same point with them added (it runs along a
    // point of the surface), and every chord after it is moved by them; with no such join the
    // loop winds round the surface.
    const std::size_t perEdge = static_cast<std::size_t>(samples - 1);
    const auto takeAtSingularJoin = [&](bool alongU) {
        const Vec2 gap = out.front().a - prevEnd;
        const double period = alongU ? periodU : periodV;
        const double whole = std::round((alongU ? gap.x : gap.y) / period) * period;
        const Vec2 move = alongU ? Vec2(whole, 0.0) : Vec2(0.0, whole);
        for (size_t k = ring.size(); k-- > 1;) {
            const Vec2 end = out[k * perEdge - 1].b;
            const Vec2 start = out[k * perEdge].a + move;
            if (!runsAlongPoint(surface, end, start, joinAllowance[k - 1])) continue;
            for (size_t c = k * perEdge; c < out.size(); ++c) {
                out[c].shift += move;
                out[c].a += move;
                out[c].b += move;
            }
            prevEnd = out.back().b;
            return true;
        }
        return false;
    };
    const Vec2 gap = out.front().a - prevEnd;
    if (winds(gap.x, periodU, d.du.length()) && !takeAtSingularJoin(true)) return false;
    const Vec2 left = out.front().a - prevEnd;
    if (winds(left.y, periodV, d.dv.length()) && !takeAtSingularJoin(false)) return false;
    if (sense != LoopSense::Either) {
        const bool counterClockwise = sense == LoopSense::CounterClockwise;
        const double most = *std::max_element(joinAllowance.begin(), joinAllowance.end());
        if (loopTurn(out, periodU, periodV) != (counterClockwise ? 1 : -1) ||
            spansPastPeriod(out, surface, most, periodU, periodV) ||
            missesATurn(out, ring, perEdge, surface, periodU, periodV, joinAllowance)) {
            turnPoleRuns(out, ring, perEdge, surface, periodU, periodV, joinAllowance,
                         counterClockwise);
        }
    }
    return true;
}

void alignLoop(LoopPolygon& loop, const LoopPolygon& reference, double periodU, double periodV) {
    if (loop.empty() || reference.empty()) return;
    const auto middle = [](const LoopPolygon& l) {
        Vec2 lo = l.front().a;
        Vec2 hi = lo;
        for (const auto& s : l) {
            lo = {std::min(lo.x, s.a.x), std::min(lo.y, s.a.y)};
            hi = {std::max(hi.x, s.a.x), std::max(hi.y, s.a.y)};
        }
        return (lo + hi) * 0.5;
    };
    const Vec2 gap = middle(reference) - middle(loop);
    Vec2 delta;
    if (periodU > 0.0) delta.x = std::round(gap.x / periodU) * periodU;
    if (periodV > 0.0) delta.y = std::round(gap.y / periodV) * periodV;
    for (auto& s : loop) {
        s.shift = s.shift + delta;
        s.a = s.a + delta;
        s.b = s.b + delta;
    }
}

bool spansPastPeriod(const LoopPolygon& loop, const geo::Surface& surface, double allowance,
                     double periodU, double periodV) {
    const auto spans = [&](double period, double Vec2::*along, Vec3 geo::SurfaceDerivatives::*way) {
        if (!(period > 0.0) || loop.empty()) return false;
        double lo = loop.front().a.*along;
        double hi = lo;
        for (const LoopSegment& s : loop) {
            for (const Vec2& p : {s.a, s.b}) {
                lo = std::min(lo, p.*along);
                hi = std::max(hi, p.*along);
            }
        }
        if (!(hi - lo > period)) return false;
        // Each point is known to within half the allowance where it is, so at a pole not at all.
        lo = std::numeric_limits<double>::infinity();
        hi = -lo;
        for (const LoopSegment& s : loop) {
            for (const Vec2& p : {s.a, s.b}) {
                const double speed = (surface.derivatives(p.x, p.y).*way).length();
                if (!(speed > 0.0)) continue;
                lo = std::min(lo, p.*along + 0.5 * allowance / speed);
                hi = std::max(hi, p.*along - 0.5 * allowance / speed);
            }
        }
        return hi - lo > period;
    };
    return spans(periodU, &Vec2::x, &geo::SurfaceDerivatives::du) ||
           spans(periodV, &Vec2::y, &geo::SurfaceDerivatives::dv);
}

bool leavesRange(const LoopPolygon& loop, const geo::Surface& surface, double allowance) {
    const geo::Interval u = surface.uRange();
    const geo::Interval v = surface.vRange();
    const double pastU = surface.periodicU() ? 0.0 : 1.0;
    const double pastV = surface.periodicV() ? 0.0 : 1.0;
    return std::any_of(loop.begin(), loop.end(), [&](const LoopSegment& s) {
        const Vec2 inside(std::clamp(s.a.x, u.min, u.max), std::clamp(s.a.y, v.min, v.max));
        const Vec2 past((s.a.x - inside.x) * pastU, (s.a.y - inside.y) * pastV);
        if (past.x == 0.0 && past.y == 0.0) return false;
        const auto d = surface.derivatives(inside.x, inside.y);
        return std::fabs(past.x) * d.du.length() > allowance ||
               std::fabs(past.y) * d.dv.length() > allowance;
    });
}

namespace {

/// The places of @p along, a chord of @p spline, between its ends that the curve is to be seen at
/// where the chord goes past knots, in order: a curve of many spans may wind about within one.
std::vector<Vec2> betweenKnots(const LoopSegment& along, const geo::Nurbs2D& spline) {
    std::vector<Vec2> places;
    const double lo = std::min(along.t0, along.t1), hi = std::max(along.t0, along.t1);
    std::vector<double> stops{lo};
    for (const double knot : spline.curve().knots()) {
        if (knot > stops.back() && knot < hi) stops.push_back(knot);
    }
    if (stops.size() == 1) return places;
    stops.push_back(hi);
    constexpr int kEach = 4;
    for (std::size_t i = 0; i + 1 < stops.size(); ++i) {
        for (int k = i == 0 ? 1 : 0; k < kEach; ++k) {
            places.push_back(along.at(stops[i] + (stops[i + 1] - stops[i]) * k / kEach));
        }
    }
    if (along.t1 < along.t0) std::reverse(places.begin(), places.end());
    return places;
}

}  // namespace

double signedArea(const LoopPolygon& loop) {
    if (loop.empty()) return 0.0;
    // About the first point: far from the origin the products would lose their precision.
    const Vec2 o = loop.front().a;
    double twice = 0.0;
    // Asked once for the chords of one curve, which come one after the other.
    const geo::Curve2D* curve = nullptr;
    const geo::Nurbs2D* spline = nullptr;
    for (size_t i = 0; i < loop.size(); ++i) {
        if (loop[i].curve != curve) {
            curve = loop[i].curve;
            spline = dynamic_cast<const geo::Nurbs2D*>(curve);
        }
        Vec2 p = loop[i].a - o;
        const Vec2 q = loop[i].b - o;
        if (spline != nullptr) {
            for (const Vec2& between : betweenKnots(loop[i], *spline)) {
                const Vec2 next = between - o;
                twice += p.x * next.y - next.x * p.y;
                p = next;
            }
        }
        twice += p.x * q.y - q.x * p.y;
        // The jump from one pcurve's end to the next one's start: nothing but rounding on most
        // surfaces, a run along the pole or apex on others.
        const Vec2 r = loop[(i + 1) % loop.size()].a - o;
        twice += q.x * r.y - r.x * q.y;
    }
    return twice / 2.0;
}

int loopTurn(const LoopPolygon& loop, double periodU, double periodV) {
    if (loop.empty()) return 0;
    Vec2 lo = loop.front().a;
    Vec2 hi = lo;
    for (const LoopSegment& s : loop) {
        lo = {std::min(lo.x, s.a.x), std::min(lo.y, s.a.y)};
        hi = {std::max(hi.x, s.a.x), std::max(hi.y, s.a.y)};
    }
    const double u = hi.x - lo.x;
    const double v = hi.y - lo.y;
    constexpr double kOfItsBox = 1e-12;
    const double sliver =
        std::max({kWholeTurn * periodU * v, kWholeTurn * periodV * u, kOfItsBox * u * v});
    const double area = signedArea(loop);
    // Written so that an area that is not a number says nothing either.
    return area > sliver ? 1 : area < -sliver ? -1 : 0;
}

}  // namespace hz::topo
