#include "horizon/topology/ExactValidator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ExactLoopGeometry.h"
#include "Unchanged.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::topo {

namespace {

using math::Vec2;
using math::Vec3;

constexpr int kSamples = kLoopSamples;  // a pcurve's two ends and 15 between

/// A number for a detail string, with enough digits to read on parts of any size.
std::string num(double x) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.4g", x);
    return buf;
}

// A pcurve's sample at index i of kSamples, at the unwrapping's own parameters.
Vec2 sample(const HalfEdge& h, int i) {
    return h.pcurve->evaluate(loopSampleParameter(h, i, kSamples));
}

/// @p c as a straight segment its parameter runs along at one speed (a NURBS of degree 1,
/// two points of one weight, as Horizon writes its edges), or null. Along it a point's
/// distance has one minimum, at its projection held to the segment, which is where
/// NurbsCurve::closestParameter's search ends too (to rounding): Newton's step is exact on
/// it, from any start, unless the curve's speed squared is below its 1e-15, where it keeps a
/// sample of 21 instead; so a segment that slow is not one here.
const geo::NurbsCurve* straightSegment(const geo::Curve3& c) {
    const auto* n = dynamic_cast<const geo::NurbsCurve*>(&c);
    if (n == nullptr || n->degree() != 1 || n->controlPointCount() != 2) return nullptr;
    if (!(n->weights()[0] == n->weights()[1])) return nullptr;
    const double span = n->tMax() - n->tMin();
    const Vec3 d = n->controlPoints()[1] - n->controlPoints()[0];
    const double speed2 = d.dot(d) / (span * span);
    if (!std::isfinite(speed2) || !(speed2 > 1e-12)) return nullptr;
    return n;
}

/// The parameters @p h's pcurve is sampled at: its two ends and 15 between.
std::vector<double> sampleParameters(const HalfEdge& h) {
    std::vector<double> at;
    at.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) at.push_back(loopSampleParameter(h, i, kSamples));
    return at;
}

/// Whether checkPcurve's search, on an edge that is a straight segment, would find @p h's
/// pcurve on the curve and running with it: each sample's projection onto the segment, and the
/// peaks between them (geo::peakOfGap, the search's own way of finding them), are within the
/// tolerance by a margin far above rounding (the search's own point is the same one, to
/// rounding, so its distance is too), and the projections advance by the order test with half
/// its slack (rounding cannot move a step across the other half). It only ever accepts: anything
/// else is left to the search, so what is reported, and how far a pcurve strays, are the
/// search's, as ever.
bool passesOnASegment(const Edge& e, const HalfEdge& h, const math::ModelTolerance& tol) {
    const geo::NurbsCurve* seg = straightSegment(*e.exactCurve);
    if (seg == nullptr) return false;
    const geo::Surface& s = *h.face->exactSurface;
    const Vec3 p0 = seg->controlPoints()[0];
    const Vec3 d = seg->controlPoints()[1] - p0;
    const double len2 = d.dot(d);
    const double t0 = seg->tMin();
    const double span = seg->tMax() - t0;
    const double reach = p0.length() + seg->controlPoints()[1].length();
    // A point of the pcurve's distance from the segment, the parameter it projects to, and how
    // far from the origin it lies.
    const auto project = [&](double at, double& t, double& far) {
        const Vec2 uv = h.pcurve->evaluate(at);
        const Vec3 p = s.evaluate(uv.x, uv.y);
        t = t0 + std::clamp((p - p0).dot(d) / len2, 0.0, 1.0) * span;
        far = p.length();
        return (e.exactCurve->evaluate(t) - p).length();
    };
    const std::vector<double> at = sampleParameters(h);
    std::vector<double> params;
    std::vector<double> gaps;
    params.reserve(kSamples);
    gaps.reserve(kSamples);
    double most = 0.0;  // the largest margin
    double sampled = 0.0;
    for (const double a : at) {
        double t = 0.0;
        double far = 0.0;
        const double dist = project(a, t, far);
        const double margin = 1e-12 * (reach + far);
        if (!std::isfinite(dist) || !tol.within(dist + margin, e.tolerance)) return false;
        most = std::max(most, margin);
        sampled = std::max(sampled, dist);
        params.push_back(t);
        gaps.push_back(dist);
    }
    // The peaks between, pinned far within the margin (a thousandth of it, some units in the last
    // place of the points), where one could pass what is allowed: one found above the samples is
    // within by the largest margin.
    const double allowed = tol.effective(e.tolerance) - most;
    const double peak = geo::peakOfGap(
        at, gaps,
        [&project](double a) {
            double t = 0.0;
            double far = 0.0;
            return project(a, t, far);
        },
        1e-3 * most, allowed);
    if (peak > sampled && !(peak <= allowed)) return false;
    const bool forward = &h == e.halfEdge;
    params.front() = forward ? e.curveStart : e.curveEnd;
    params.back() = forward ? e.curveEnd : e.curveStart;
    const double dir = ((e.curveEnd >= e.curveStart) ? 1.0 : -1.0) * (forward ? 1.0 : -1.0);
    double sum = 0.0;
    double slackSum = 0.0;
    for (size_t i = 0; i + 1 < params.size(); ++i) {
        const double step = (params[i + 1] - params[i]) * dir;
        const double speed = e.exactCurve->derivatives(params[i]).d1.length();
        const double slack = speed > 0.0 ? tol.effective(e.tolerance) / speed : 0.0;
        if (!(step >= -0.5 * slack)) return false;
        sum += step;
        slackSum += slack;
    }
    return std::fabs(sum - std::fabs(e.curveEnd - e.curveStart)) <= 0.5 * slackSum;
}

/// How far @p h's pcurve's ends, on its face's surface, lie from its vertices (pcurveGaps' start
/// and end; strays is left 0).
PcurveGaps pcurveEnds(const HalfEdge& h) {
    const geo::Surface& s = *h.face->exactSurface;
    PcurveGaps gaps;
    const Vec2 a = sample(h, 0);
    const Vec2 b = sample(h, kSamples - 1);
    gaps.start = (s.evaluate(a.x, a.y) - h.origin->point).length();
    gaps.end = (s.evaluate(b.x, b.y) - h.next->origin->point).length();
    return gaps;
}

/// What checkPcurve measures on @p h's pcurve (pcurveGaps), and, where it searched the curve for
/// each sample's nearest point (not on a segment the fast path accepts), the parameters found
/// in @p params, in sample order. How far the pcurve strays is geo::pcurveGap's measure, the one
/// pcurveOn measures a closed form by: at the samples, and at the peaks between them that could
/// pass the edge's tolerance (one that cannot changes no verdict).
PcurveGaps measurePcurve(const Edge& e, const HalfEdge& h, const math::ModelTolerance& tol,
                         std::vector<double>& params) {
    const geo::Surface& s = *h.face->exactSurface;
    PcurveGaps gaps = pcurveEnds(h);
    params.clear();
    if (!e.exactCurve || passesOnASegment(e, h, tol)) return gaps;
    geo::PcurveGap measured = geo::pcurveGap(s, *h.pcurve, sampleParameters(h), *e.exactCurve,
                                             tol.effective(e.tolerance));
    params = std::move(measured.params);
    gaps.strays = measured.strays;
    return gaps;
}

/// How many units in the last place of the magnitudes it is computed from two measures of one gap
/// may part by in rounding alone (pcurveRounding).
constexpr double kRoundingUlps = 16.0;

/// How far from the origin the terms @p s is evaluated from reach: its frame's origin and its
/// radii, or its farthest control point.
double reachOf(const geo::Surface& s) {
    switch (s.kind()) {
        case geo::SurfaceKind::Plane:
            return static_cast<const geo::Plane&>(s).frame().origin.length();
        case geo::SurfaceKind::Cylinder: {
            const auto& c = static_cast<const geo::Cylinder&>(s);
            return c.frame().origin.length() + std::fabs(c.radius());
        }
        case geo::SurfaceKind::Cone: {
            const auto& c = static_cast<const geo::Cone&>(s);
            return c.frame().origin.length() + std::fabs(c.radius());
        }
        case geo::SurfaceKind::Sphere: {
            const auto& c = static_cast<const geo::Sphere&>(s);
            return c.frame().origin.length() + std::fabs(c.radius());
        }
        case geo::SurfaceKind::Torus: {
            const auto& c = static_cast<const geo::Torus&>(s);
            return c.frame().origin.length() + std::fabs(c.majorRadius()) +
                   std::fabs(c.minorRadius());
        }
        case geo::SurfaceKind::Nurbs: {
            double far = 0.0;
            if (const auto* n = dynamic_cast<const geo::NurbsSurface*>(&s)) {
                for (const auto& row : n->controlPoints()) {
                    for (const Vec3& p : row) far = std::max(far, p.length());
                }
            }
            return far;
        }
    }
    return 0.0;
}

/// How far from the origin the terms @p c is evaluated from reach: its point, or its centre and
/// radius, or its farthest control point (an intersection curve's, its fit's).
double reachOf(const geo::Curve3& c) {
    switch (c.kind()) {
        case geo::CurveKind::Line:
            if (const auto* l = dynamic_cast<const geo::LineCurve*>(&c)) {
                return l->origin().length();
            }
            return 0.0;
        case geo::CurveKind::Circle:
            if (const auto* k = dynamic_cast<const geo::CircleCurve*>(&c)) {
                return k->frame().origin.length() + std::fabs(k->radius());
            }
            return 0.0;
        case geo::CurveKind::Ellipse:
            if (const auto* k = dynamic_cast<const geo::EllipseCurve*>(&c)) {
                return k->frame().origin.length() + std::fabs(k->majorRadius()) +
                       std::fabs(k->minorRadius());
            }
            return 0.0;
        case geo::CurveKind::Nurbs: {
            double far = 0.0;
            if (const auto* n = dynamic_cast<const geo::NurbsCurve*>(&c)) {
                for (const Vec3& p : n->controlPoints()) far = std::max(far, p.length());
            }
            return far;
        }
        case geo::CurveKind::Intersection: {
            double far = 0.0;
            if (const auto* i = dynamic_cast<const geo::IntersectionCurve*>(&c)) {
                for (const Vec3& p : i->fit()->controlPoints()) far = std::max(far, p.length());
            }
            return far;
        }
    }
    return 0.0;
}

/// How far from the origin @p solid's points lie: its farthest live vertex's distance and its size.
double reachOf(const Solid& solid) {
    double farthest = 0.0;
    for (const Vertex& v : solid.vertices()) {
        if (v.alive) farthest = std::max(farthest, v.point.length());
    }
    return farthest + exactExtent(solid);
}

/// pcurveRounding, with its solid's reach (reachOf) @p solidReach.
double roundingAt(const HalfEdge& h, double solidReach) {
    if (!h.pcurve || h.face == nullptr || !h.face->exactSurface) return 0.0;
    const geo::Surface& s = *h.face->exactSurface;
    double magnitude = solidReach + reachOf(s);
    // A parameter of magnitude |u| is itself known only to a unit in its last place, which moves
    // its point by that times the surface's (or the curve's) speed: a cylinder placed far along
    // its own axis, a B-spline whose knots are large.
    double moved = 0.0;
    for (const int i : {0, kSamples / 2, kSamples - 1}) {
        const Vec2 uv = sample(h, i);
        const geo::SurfaceDerivatives d = s.derivatives(uv.x, uv.y);
        moved = std::max(moved, std::fabs(uv.x) * d.du.length() + std::fabs(uv.y) * d.dv.length());
    }
    if (h.edge != nullptr && h.edge->exactCurve) {
        const geo::Curve3& c = *h.edge->exactCurve;
        magnitude += reachOf(c);
        for (const double t : {h.edge->curveStart, h.edge->curveEnd}) {
            moved = std::max(moved, std::fabs(t) * c.derivatives(t).d1.length());
        }
    }
    const double rounding =
        kRoundingUlps * std::numeric_limits<double>::epsilon() * (magnitude + moved);
    return std::isfinite(rounding) ? rounding : 0.0;
}

struct Checker {
    const Solid& solid;
    const math::ModelTolerance& tol;
    /// What was checked before and need not be again; null where all is to be.
    const detail::Unchanged* unchanged = nullptr;
    std::vector<ExactIssue> issues;

    void report(ExactIssueKind kind, const Face* f, const Edge* e, std::string detail,
                const HalfEdge* h = nullptr) {
        issues.push_back({kind, f, e, std::move(detail), h});
    }

    /// Every check of @p e; or, not @p whole, only those its vertices' tolerances enter (its
    /// curve's ends and its pcurves' ends at them), the rest reading its own tolerance alone.
    void checkEdge(const Edge& e, bool whole = true) {
        const HalfEdge* const h = e.halfEdge;
        const HalfEdge* const twin = h->twin;
        // A closed edge has one corner. Two half-edges of an open one that start at the same corner
        // run the same way.
        const bool closed = h->next->origin == h->origin;
        const bool sameWay = !closed && twin->origin == h->origin;
        if (sameWay) reportDisagreement(e);
        if (!e.exactCurve) {
            report(ExactIssueKind::MissingGeometry, nullptr, &e, "edge has no exact curve");
        } else {
            const struct {
                double t;
                const Vertex* v;
            } ends[] = {{e.curveStart, h->origin},
                        {e.curveEnd, sameWay ? h->next->origin : twin->origin}};
            for (const auto& end : ends) {
                const double d = (e.exactCurve->evaluate(end.t) - end.v->point).length();
                if (!tol.coincident(d, e.tolerance, end.v->tolerance)) {
                    report(ExactIssueKind::VertexOffCurve, nullptr, &e,
                           "curve end is " + num(d) + " from its vertex");
                }
            }
        }
        if (whole) checkEdgeRange(e);
        std::array<Way, 2> way{Way::Unknown, Way::Unknown};
        for (const HalfEdge* side : {h, twin}) {
            if (!side->face || !side->alive) continue;
            if (!side->pcurve) {
                report(ExactIssueKind::MissingGeometry, side->face, &e, "half-edge has no pcurve");
                continue;
            }
            // A face without a surface is reported once, by checkFace.
            if (!side->face->exactSurface) continue;
            way[side == h ? 0 : 1] = checkPcurve(e, *side, side == h || sameWay, whole);
        }
        // A closed edge's corner does not say which way either face runs round it: their pcurves
        // do. Where one runs as its half-edge does and the other against it, the faces run the
        // same way; where both run against theirs, it is the curve that is turned.
        const bool one = way[0] == Way::Against;
        const bool other = way[1] == Way::Against;
        if (closed && ((one && way[1] == Way::With) || (other && way[0] == Way::With))) {
            reportDisagreement(e);
            return;
        }
        for (const HalfEdge* side : {h, twin}) {
            if (side == h ? !one : !other) continue;
            reportAgainst(e, *side);
        }
    }

    void reportDisagreement(const Edge& e) {
        report(ExactIssueKind::FacesDisagree, e.halfEdge->face, &e,
               "both of its faces run along the edge the same way, so one of them faces the other "
               "way than its neighbour");
    }

    void reportAgainst(const Edge& e, const HalfEdge& h) {
        report(ExactIssueKind::PcurveOffCurve, h.face, &e,
               "pcurve runs against, or winds differently round, the edge's curve", &h);
    }

    /// A periodic curve's edge covers at most one period, plus its parametric tolerance (the
    /// effective tolerance over the curve's speed). Reported once per edge.
    void checkEdgeRange(const Edge& e) {
        if (!e.exactCurve || !e.exactCurve->periodic()) return;
        const geo::Interval range = e.exactCurve->range();
        const double period = range.max - range.min;
        if (!std::isfinite(period) || !(period > 0.0)) return;
        const double speed = e.exactCurve->derivatives(e.curveStart).d1.length();
        const double slack = speed > 0.0 ? tol.effective(e.tolerance) / speed : 0.0;
        const double span = std::fabs(e.curveEnd - e.curveStart);
        if (span > period + slack) {
            report(ExactIssueKind::RangeTooLong, nullptr, &e,
                   "curve range " + num(span) + " exceeds its period " + num(period));
        }
    }

    /// Which way a pcurve runs along its edge's curve: as its half-edge does, or against it.
    enum class Way { Unknown, With, Against };

    /// @p h's pcurve's ends at its vertices, and, @p whole, how far it strays from its edge's
    /// curve and which way it runs along it (which read the edge's own tolerance alone). @p forward
    /// is set where @p h runs from the curve's start to its end. One that runs all along the curve
    /// but against @p h is the caller's to report.
    Way checkPcurve(const Edge& e, const HalfEdge& h, bool forward, bool whole) {
        std::vector<double> params;
        const PcurveGaps gaps = whole ? measurePcurve(e, h, tol, params) : pcurveEnds(h);
        if (!tol.within(gaps.start, std::max(e.tolerance, h.origin->tolerance)) ||
            !tol.within(gaps.end, std::max(e.tolerance, h.next->origin->tolerance))) {
            report(ExactIssueKind::PcurveOffVertex, h.face, &e,
                   "pcurve ends are " + num(gaps.start) + " and " + num(gaps.end) +
                       " from their vertices",
                   &h);
        }
        if (params.empty()) return Way::Unknown;  // no curve, or the segment's fast path accepts it
        if (!tol.within(gaps.strays, e.tolerance)) {
            report(ExactIssueKind::PcurveOffCurve, h.face, &e,
                   "pcurve strays " + num(gaps.strays) + " from the edge's curve", &h);
            return Way::Unknown;
        }
        // The ends are known: the vertices (checked above) sit at curveStart and curveEnd. Using
        // them, not projections, keeps a closed curve's end samples from projecting to the other
        // end of its range.
        const auto runs = [&](bool along) {
            params.front() = along ? e.curveStart : e.curveEnd;
            params.back() = along ? e.curveEnd : e.curveStart;
            return advancesWithCurve(e, along, params);
        };
        if (runs(forward)) return Way::With;
        if (runs(!forward)) return Way::Against;
        reportAgainst(e, h);
        return Way::Unknown;
    }

    /// True when the projected parameters advance along the curve (curveStart to curveEnd where
    /// @p forward is set, backward else) and cover it exactly once: the steps sum to |curveEnd -
    /// curveStart|. Only order and extent are compared, not the values, as a pcurve and its curve
    /// need not share parameters. On a periodic curve each step is taken modulo the period. Each
    /// step is slack by the model tolerance in parameter units (tolerance over the curve's speed).
    bool advancesWithCurve(const Edge& e, bool forward, const std::vector<double>& params) const {
        const double dir = ((e.curveEnd >= e.curveStart) ? 1.0 : -1.0) * (forward ? 1.0 : -1.0);
        const geo::Interval range = e.exactCurve->range();
        const double period = range.max - range.min;
        const bool wraps = e.exactCurve->periodic() && std::isfinite(period) && period > 0.0;
        double sum = 0.0;
        double slackSum = 0.0;
        for (size_t i = 0; i + 1 < params.size(); ++i) {
            double step = (params[i + 1] - params[i]) * dir;
            if (wraps) {
                step = std::fmod(step, period);
                if (step > 0.5 * period) step -= period;
                if (step < -0.5 * period) step += period;
            }
            const double speed = e.exactCurve->derivatives(params[i]).d1.length();
            const double slack = speed > 0.0 ? tol.effective(e.tolerance) / speed : 0.0;
            if (step < -slack) return false;
            sum += step;
            slackSum += slack;
        }
        return std::fabs(sum - std::fabs(e.curveEnd - e.curveStart)) <= slackSum;
    }

    // ---- faces and loops ----

    void checkFace(const Face& f) {
        if (!f.exactSurface) {
            report(ExactIssueKind::MissingGeometry, &f, nullptr, "face has no exact surface");
            return;
        }
        const std::vector<const Face*> before = facesBefore(f);
        if (!before.empty() && before.front() != nullptr &&
            std::all_of(before.begin(), before.end(),
                        [&](const Face* one) { return one == before.front(); })) {
            return;
        }
        std::vector<LoopInfo> loops;
        const auto check = [&](const Wire* w, bool outer) {
            loops.push_back(
                checkLoop(f, w, outer, before.empty() ? nullptr : before[loops.size()]));
        };
        check(f.outerLoop, true);
        for (const Wire* w : f.innerLoops) check(w, false);
        checkLoopRelations(f, loops);
    }

    /// Of each loop of @p f, the outer first, the face that had it before; empty where nothing was
    /// before.
    std::vector<const Face*> facesBefore(const Face& f) const {
        std::vector<const Face*> faces;
        if (unchanged == nullptr) return faces;
        std::vector<const HalfEdge*> ring;
        const auto add = [&](const Wire* w, bool outer) {
            ring.clear();
            const bool closed =
                w != nullptr && w->halfEdge != nullptr && loopHalfEdges(f, *w, ring);
            faces.push_back(closed ? unchanged->faceOf(ring, outer) : nullptr);
        };
        add(f.outerLoop, true);
        for (const Wire* w : f.innerLoops) add(w, false);
        return faces;
    }

    struct LoopInfo {
        const Wire* wire = nullptr;
        const Face* before = nullptr;  ///< the face that had it before, where one did
        bool usable = false;           // closed, joined and fully carrying pcurves
        LoopPolygon poly;
    };

    /// The loop @p w of @p f, checked but where @p before, a face that had it, was already.
    LoopInfo checkLoop(const Face& f, const Wire* w, bool outer, const Face* before) {
        LoopInfo info;
        info.wire = w;
        info.before = before;
        if (!w || !w->halfEdge) {
            report(ExactIssueKind::LoopNotClosed, &f, nullptr, "face has no loop");
            return info;
        }
        std::vector<const HalfEdge*> ring;
        if (!loopHalfEdges(f, *w, ring)) {
            report(ExactIssueKind::LoopNotClosed, &f, w->halfEdge->edge,
                   "the half-edge cycle does not return to its start");
            return info;
        }
        for (const HalfEdge* h : ring) {
            if (!h->pcurve) return info;  // already reported as MissingGeometry
        }
        const geo::Surface& s = *f.exactSurface;
        bool joined = true;
        std::vector<double> allowances;
        for (const HalfEdge* h : ring) {
            const double allowance = joinAllowance(*h, tol);
            allowances.push_back(allowance);
            if (before == nullptr &&
                !joins(s, sample(*h, kSamples - 1), sample(*h->next, 0), allowance)) {
                joined = false;
                report(ExactIssueKind::LoopNotClosed, &f, h->edge,
                       "pcurve does not join the next one in (u, v)");
            }
        }
        if (!joined) return info;
        // The loop as chords of its pcurves' own (u, v) values, unwrapped so that it is
        // continuous: a periodic surface's seam must not collapse the rectangle, and a loop
        // written inside [0, 2 pi) must not break where it crosses the seam.
        if (!unwrapLoop(ring, loopSamplesFor(ring, s), s, uPeriod(s), vPeriod(s), allowances,
                        info.poly, loopSense(f, outer))) {
            report(ExactIssueKind::LoopNotClosed, &f, w->halfEdge->edge,
                   "loop closes only after winding round the surface");
            return info;
        }
        info.usable = true;
        if (before != nullptr) return info;
        const double most = *std::max_element(allowances.begin(), allowances.end());
        if (spansPastPeriod(info.poly, s, most, uPeriod(s), vPeriod(s))) {
            report(ExactIssueKind::RangeTooLong, &f, w->halfEdge->edge,
                   "loop spans more than one period of the surface");
        }
        if (leavesRange(info.poly, s, most)) {
            report(ExactIssueKind::RangeTooLong, &f, w->halfEdge->edge,
                   "loop runs past the end of the surface");
        }
        // Outer loops run counter-clockwise unless the face is reversed; inner loops the
        // other way.
        const int wanted = outer != f.reversed ? 1 : -1;
        if (loopTurn(info.poly, uPeriod(s), vPeriod(s)) != wanted) {
            report(ExactIssueKind::LoopWrongOrientation, &f, w->halfEdge->edge,
                   "loop has signed area " + num(signedArea(info.poly)) + " in (u, v)");
        }
        const detail::LoopChart chart(s, {&info.poly});
        const LoopPolygon laidOut = chart.inLengths(info.poly);
        if (detail::LoopIndex(laidOut).selfIntersects(chart.tolerance(tol.linear))) {
            report(ExactIssueKind::LoopSelfIntersects, &f, w->halfEdge->edge,
                   "loop crosses itself");
        }
        return info;
    }

    void checkLoopRelations(const Face& f, std::vector<LoopInfo>& loops) {
        const geo::Surface& surface = *f.exactSurface;
        // Each loop was unwrapped from its own first pcurve, so a loop may sit a period away
        // from the others: bring them into the window of the first usable one (the outer loop
        // when it is) before comparing, so that a broken outer loop hides nothing between
        // the rest.
        const auto ref =
            std::find_if(loops.begin(), loops.end(), [](const LoopInfo& l) { return l.usable; });
        // A loop alone has no other to cross or contain: no pair below, nothing to index.
        if (std::count_if(loops.begin(), loops.end(), [](const LoopInfo& l) { return l.usable; }) <
            2) {
            return;
        }
        for (auto j = loops.begin(); j != loops.end(); ++j) {
            if (!j->usable || j == ref) continue;
            alignLoop(j->poly, ref->poly, uPeriod(surface), vPeriod(surface));
        }
        std::vector<const LoopPolygon*> usable;
        for (const LoopInfo& loop : loops) {
            if (loop.usable) usable.push_back(&loop.poly);
        }
        const detail::LoopChart chart(surface, usable);
        const detail::UvTolerance uvTol = chart.tolerance(tol.linear);
        // Each usable loop laid out and indexed once, for the pairs below.
        std::vector<LoopPolygon> laidOut(loops.size());
        std::vector<std::unique_ptr<detail::LoopIndex>> index(loops.size());
        std::vector<std::size_t> holes;
        std::vector<detail::UvExtent> extents;
        for (std::size_t k = 0; k < loops.size(); ++k) {
            if (!loops[k].usable) continue;
            laidOut[k] = chart.inLengths(loops[k].poly);
            index[k] = std::make_unique<detail::LoopIndex>(laidOut[k]);
            if (k == 0) continue;
            holes.push_back(k);
            extents.push_back(index[k]->extent());
        }
        // What is found of a pair, by its loops: reported in their order.
        std::map<std::pair<std::size_t, std::size_t>, std::pair<ExactIssueKind, std::string>> found;
        const auto areAsBefore = [&loops](std::size_t i, std::size_t j) {
            return loops[i].before != nullptr && loops[i].before == loops[j].before;
        };
        if (index[0]) {
            for (const std::size_t j : holes) {
                if (areAsBefore(0, j)) continue;
                if (index[0]->crosses(*index[j], uvTol)) {
                    found[{0, j}] = {ExactIssueKind::LoopsCross, "two loops of the face cross"};
                } else if (anySample(laidOut[j], math::Containment::Outside, *index[0], uvTol)) {
                    found[{0, j}] = {ExactIssueKind::HoleOutsideOuterLoop,
                                     "inner loop lies outside the outer loop"};
                }
            }
        }
        // Two holes that do not cross are apart or nested; the mesher needs them apart. Only
        // those whose boxes meet can be either.
        detail::eachMeeting(extents, [&](std::size_t one, std::size_t two) {
            const std::size_t i = holes[one];
            const std::size_t j = holes[two];
            if (areAsBefore(i, j)) return;
            if (index[i]->crosses(*index[j], uvTol)) {
                found[{i, j}] = {ExactIssueKind::LoopsCross, "two loops of the face cross"};
            } else if (anySample(laidOut[j], math::Containment::Inside, *index[i], uvTol) ||
                       anySample(laidOut[i], math::Containment::Inside, *index[j], uvTol)) {
                found[{i, j}] = {ExactIssueKind::HoleInsideHole,
                                 "inner loops " + std::to_string(i - 1) + " and " +
                                     std::to_string(j - 1) + " lie one inside the other"};
            }
        });
        for (auto& [pair, what] : found) {
            report(what.first, &f, loops[pair.second].wire->halfEdge->edge, std::move(what.second));
        }
    }

    /// Whether a sample of @p loop is clearly on the @p side of @p other.
    static bool anySample(const LoopPolygon& loop, math::Containment side, detail::LoopIndex& other,
                          const detail::UvTolerance& tolerance) {
        return std::any_of(loop.begin(), loop.end(), [&](const LoopSegment& seg) {
            return other.clearly(side, seg.a, tolerance);
        });
    }
};

std::vector<ExactIssue> validate(const Solid& solid, const math::ModelTolerance& tolerance,
                                 const detail::Unchanged* unchanged,
                                 const std::atomic<bool>* cancelled) {
    const auto stop = [cancelled] {
        return cancelled != nullptr && cancelled->load(std::memory_order_relaxed);
    };
    Checker c{solid, tolerance, unchanged, {}};
    for (const Edge& e : solid.edges()) {
        if (stop()) break;
        if (!e.alive || !e.halfEdge || !e.halfEdge->twin) continue;
        if (unchanged == nullptr || !unchanged->isAsBefore(e)) c.checkEdge(e);
    }
    for (const Face& f : solid.faces()) {
        if (stop()) break;
        if (f.alive) c.checkFace(f);
    }
    std::vector<ExactIssue> out = std::move(c.issues);
    return out;
}

}  // namespace

std::vector<ExactIssue> validateExact(const Solid& solid, const math::ModelTolerance& tolerance,
                                      const std::atomic<bool>* cancelled) {
    return validate(solid, tolerance, nullptr, cancelled);
}

CheckedBefore::CheckedBefore(const std::vector<const Solid*>& solids)
    : m_unchanged(std::make_unique<const detail::Unchanged>(solids)) {}

CheckedBefore::~CheckedBefore() = default;

std::vector<ExactIssue> validateChanged(const Solid& solid, const CheckedBefore& before,
                                        const math::ModelTolerance& tolerance,
                                        const std::atomic<bool>* cancelled) {
    return validate(solid, tolerance, &before.unchanged(), cancelled);
}

PcurveGaps pcurveGaps(const HalfEdge& h, const math::ModelTolerance& tolerance) {
    if (!h.pcurve || h.edge == nullptr || h.face == nullptr || !h.face->exactSurface) return {};
    std::vector<double> params;
    return measurePcurve(*h.edge, h, tolerance, params);
}

double pcurveRounding(const Solid& solid, const HalfEdge& h) {
    return roundingAt(h, reachOf(solid));
}

RoundingTakeUp roundingShortfalls(const Solid& solid, const std::vector<ExactIssue>& issues,
                                  const math::ModelTolerance& tolerance) {
    RoundingTakeUp out;
    double solidReach = 0.0;
    bool reached = false;
    const auto refuse = [&out](const ExactIssue& issue) {
        out.shortfalls.clear();
        out.beyond = &issue;
        return out;
    };
    for (const ExactIssue& issue : issues) {
        const bool offCurve = issue.kind == ExactIssueKind::PcurveOffCurve;
        if ((!offCurve && issue.kind != ExactIssueKind::PcurveOffVertex) ||
            issue.halfEdge == nullptr || issue.halfEdge->edge == nullptr) {
            return refuse(issue);
        }
        const HalfEdge& h = *issue.halfEdge;
        Edge& e = *h.edge;
        const PcurveGaps gaps = pcurveGaps(h, tolerance);
        if (!reached) {  // once, at the first issue measured
            solidReach = reachOf(solid);
            reached = true;
        }
        const double rounding = roundingAt(h, solidReach);
        // What the check compared, with what, and the tolerance that bound it: an end's is its
        // vertex's where that is the larger, so the vertex's grows (by rounding), not the edge's.
        struct Compared {
            double measured;
            double* bound;
        };
        std::vector<Compared> compared;
        if (offCurve) {
            compared.push_back({gaps.strays, &e.tolerance});
        } else {
            for (const auto& end : {std::pair<double, Vertex*>{gaps.start, h.origin},
                                    std::pair<double, Vertex*>{gaps.end, h.next->origin}}) {
                compared.push_back({end.first, end.second->tolerance > e.tolerance
                                                   ? &end.second->tolerance
                                                   : &e.tolerance});
            }
        }
        bool explained = false;
        for (const Compared& c : compared) {
            const double allowed = tolerance.effective(*c.bound);
            if (c.measured <= allowed) continue;
            if (!(c.measured - allowed <= rounding)) return refuse(issue);  // NaN too
            out.shortfalls.push_back({c.bound, c.measured, &issue});
            explained = true;
        }
        // An issue of these kinds whose measures are within (a pcurve running against its curve).
        if (!explained) return refuse(issue);
    }
    return out;
}

std::vector<ExactIssue> validateTakenUp(const Solid& solid, const math::ModelTolerance& tolerance,
                                        const RoundingTakeUp& takeUp) {
    // What the take-up grew, by the tolerance each shortfall names: its issue's edge's, or a
    // vertex's at one of the edge's ends. One that names neither, or a take-up that took up
    // nothing for an issue beyond rounding, is validated whole, as validateExact validates it.
    if (takeUp.beyond != nullptr) return validateExact(solid, tolerance);
    std::unordered_set<const Edge*> grownEdges;
    std::unordered_set<const Vertex*> grownVertices;
    for (const RoundingShortfall& s : takeUp.shortfalls) {
        const HalfEdge* h = s.issue != nullptr ? s.issue->halfEdge : nullptr;
        if (h == nullptr || h->edge == nullptr) return validateExact(solid, tolerance);
        if (s.tolerance == &h->edge->tolerance) {
            grownEdges.insert(h->edge);
        } else if (s.tolerance == &h->origin->tolerance) {
            grownVertices.insert(h->origin);
        } else if (s.tolerance == &h->next->origin->tolerance) {
            grownVertices.insert(h->next->origin);
        } else {
            return validateExact(solid, tolerance);
        }
    }
    // validateExact's own order (its edges, then its faces), each check made that a grown
    // tolerance enters: a grown edge's every check, an edge at a grown vertex its ends there, and
    // the faces either bounds, whose loops' joins read both.
    Checker c{solid, tolerance, nullptr, {}};
    std::unordered_set<const Face*> faces;
    for (const Edge& e : solid.edges()) {
        if (!e.alive || !e.halfEdge || !e.halfEdge->twin) continue;
        const bool grown = grownEdges.count(&e) != 0;
        if (!grown && grownVertices.count(e.halfEdge->origin) == 0 &&
            grownVertices.count(e.halfEdge->twin->origin) == 0) {
            continue;
        }
        c.checkEdge(e, grown);
        for (const HalfEdge* h : {e.halfEdge, e.halfEdge->twin}) faces.insert(h->face);
    }
    for (const Face& f : solid.faces()) {
        if (f.alive && faces.count(&f) != 0) c.checkFace(f);
    }
    std::vector<ExactIssue> out = std::move(c.issues);
    return out;
}

}  // namespace hz::topo
