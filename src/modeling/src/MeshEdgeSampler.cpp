#include "MeshEdgeSampler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model::detail {

namespace {

constexpr int kCurveSamples = 33;        // along an edge, to find its tightest bend
constexpr int kSurfaceSamples = 9;       // a side of the (u, v) lattice the grid is spaced from
constexpr int kGradings = 40;            // halvings of an edge to follow a sharp bend in it
constexpr double kInStep = 0.25;         // chords: how near a sample its share of a pcurve is taken
constexpr double kShortest = 16.0;       // resolutions: no step of an edge need be shorter
constexpr double kUneven = 4.0;          // equal steps this many times too many are graded instead
constexpr int kEdgeRounds = 30;          // halvings of an edge segment to suit its faces
constexpr int kGoldenSteps = 80;         // narrows a bracket by 0.618^80, below 1e-16
constexpr double kMarchSteps = 8.0;      // steps of the pcurve search per edge segment
constexpr std::size_t kScanSteps = 512;  // and of what is left of it, where that finds nothing
constexpr int kMostOff = 3;           // points of an edge off its pcurve that say it is not its own
constexpr double kRowSpacing = 32.0;  // rows across a surface bent one way, in its bent steps
constexpr double kMaxRows = 16.0;     // and at most this many bands between them
constexpr double kLean = 0.25;        // a side's sag across a row, in columns' width there
constexpr double kNothing = 0.05;     // a width that is none, of where a face is widest
constexpr int kThinHalvings = 40;     // to where a surface is as thin as that
constexpr double kSquashed = 0.25;    // the least a strip's length is measured at, to its width
constexpr std::size_t kMostGraded = 256;  // rows graded from one place
constexpr double kUnevenColumns = 1.25;   // equal columns this many times too many are graded
constexpr int kBetweenKnots = 2;          // places a span of a B-spline is looked at in
constexpr int kNarrowSamples = 32;        // rows looked at for where a surface narrows
constexpr double kNarrow = 0.25;          // and how narrow it is there, of its widest
constexpr double kEven = 0.5;             // columns whose least width is this much of their widest
// Where a cone's rows differ in radius, a (u, v) diagonal between two of them strays sideways along
// the surface from its chord, by |S_uv| du dv / 4 for steps du and dv. Its staggered rows reach
// half a step across: |S_uv| du dv is held to kConeStray times the tolerance, so they stray 15/16
// of it.
constexpr double kConeStray = 7.5;
// Where a row is saddle-shaped (it curves one way along u and the other along v, as on the inner
// side of a torus), a cell's diagonal and centroid stray less than its sides, the two curvatures
// taking from each other: its row's curve may sag this much of the tolerance, not half.
constexpr double kSaddleSag = 0.9;
constexpr double kBeside = 0.35;     // how far a row strays towards the next (rowSteps)
constexpr double kRoundAPole = 0.7;  // radians a step turns by round one: nine of them or more
constexpr double kLeansBy = 0.25;    // and its triangles lean, of maxAngle
constexpr int kPoleSamples = 32;     // along a pole, to see that the surface stays at its point

std::string num(double x) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.4g", x);
    return buf;
}

/// The angle a chord may turn through on a curve of curvature @p kappa: @p maxAngle, or less
/// where its sag, r (1 - cos(angle / 2)) = 2 r sin^2(angle / 4), would pass @p tolerance. The
/// half-angle form keeps its precision where the curvature is tiny.
double allowedTurn(double kappa, double tolerance, double maxAngle) {
    const double x = 0.5 * tolerance * kappa;
    return x < 1.0 ? std::min(maxAngle, 4.0 * std::asin(std::sqrt(x))) : maxAngle;
}

/// The curvature of a surface with the derivatives @p d the way it bends most there (the larger of
/// its principal curvatures, from the mean and the Gaussian); infinite where du and dv run along
/// one another.
double mostCurvature(const geo::SurfaceDerivatives& d) {
    const Vec3 n = d.du.cross(d.dv);
    const double area2 = n.lengthSquared();
    if (!(area2 > 0.0)) return kInfinity;
    const double area = std::sqrt(area2);
    const double l = n.dot(d.duu) / area;
    const double m = n.dot(d.duv) / area;
    const double k = n.dot(d.dvv) / area;
    const double mean =
        std::fabs(d.du.lengthSquared() * k - 2.0 * d.du.dot(d.dv) * m + d.dv.lengthSquared() * l) /
        (2.0 * area2);
    return mean + std::sqrt(std::max(0.0, mean * mean - (l * k - m * m) / area2));
}

/// How many steps a stretch of a curve needs, as reals: they may be beyond any count that can be
/// built.
struct Steps {
    double equal = 1.0;  ///< of one length, as short as its tightest bend asks
    double least = 0.0;  ///< each as long as the curve allows where it is
};

/// What the chords of a curve are held to.
struct Chords {
    double tolerance = 0.0;  ///< the most they sag
    double maxAngle = 0.0;   ///< the most they turn
    double shortest = 0.0;   ///< none need be shorter, however the curve turns
};

/// The steps from t0 to t1 that keep every chord of @p c within allowedTurn, read from the bends
/// met along it.
Steps stepsFor(const geo::Curve3& c, double t0, double t1, const Chords& chords) {
    double most = 0.0;  // allowed turns per unit parameter
    double sum = 0.0;
    for (int i = 0; i < kCurveSamples; ++i) {
        const auto d = c.derivatives(t0 + (t1 - t0) * i / (kCurveSamples - 1));
        const double speed2 = d.d1.lengthSquared();
        const double bend = d.d1.cross(d.d2).length();
        if (!(speed2 > 0.0) || !(bend > 0.0)) continue;
        const double speed = std::sqrt(speed2);
        const double kappa = bend / (speed2 * speed);
        const double perUnit =
            std::min(bend / speed2 / allowedTurn(kappa, chords.tolerance, chords.maxAngle),
                     speed / chords.shortest);
        most = std::max(most, perUnit);
        sum += perUnit;
    }
    const double span = std::fabs(t1 - t0);
    return {std::max(1.0, std::ceil(most * span)), sum / kCurveSamples * span};
}

/// Adds to @p t the parameters past @p t0 up to @p t1 of steps that keep every chord of @p c within
/// allowedTurn, at least @p least of them: of one length, but where that would be kUneven times
/// finer than the curve needs on the whole (one that passes beside a cone's tip turns sharply
/// there and hardly at all elsewhere), each half by itself. False where that is more than @p cap
/// in all; @p needed is then how many it takes.
bool addSteps(const geo::Curve3& c, double t0, double t1, const Chords& chords, double least,
              double cap, int depth, std::vector<double>& t, double& needed) {
    const Steps steps = stepsFor(c, t0, t1, chords);
    const double middle = 0.5 * (t0 + t1);
    if (steps.equal >= 2.0 * kUneven && steps.equal >= kUneven * std::max(steps.least, least) &&
        depth < kGradings && middle != t0 && middle != t1) {
        return addSteps(c, t0, middle, chords, 0.5 * least, cap, depth + 1, t, needed) &&
               addSteps(c, middle, t1, chords, 0.5 * least, cap, depth + 1, t, needed);
    }
    const double n = std::max(steps.equal, std::ceil(least));
    needed = static_cast<double>(t.size()) + n;
    if (!(needed <= cap)) return false;
    const auto count = static_cast<std::size_t>(n);
    for (std::size_t j = 1; j < count; ++j) {
        t.push_back(t0 + (t1 - t0) * (static_cast<double>(j) / n));
    }
    t.push_back(t1);
    return true;
}

/// Where between @p before and @p after @p dist is least, by golden section.
template <typename Distance>
double nearestBetween(const Distance& dist, double before, double after) {
    constexpr double kRatio = 0.6180339887498949;
    const auto at = [&](double f) { return before + (after - before) * f; };
    double lo = 0.0;
    double hi = 1.0;
    double x1 = hi - kRatio * (hi - lo);
    double x2 = lo + kRatio * (hi - lo);
    double f1 = dist(at(x1));
    double f2 = dist(at(x2));
    for (int i = 0; i < kGoldenSteps; ++i) {
        if (f1 <= f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - kRatio * (hi - lo);
            f1 = dist(at(x1));
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + kRatio * (hi - lo);
            f2 = dist(at(x2));
        }
    }
    return at(0.5 * (lo + hi));
}

/// The first place between @p from and @p to at which @p dist is no more than @p enough, looked for
/// about each of kScanSteps places that is nearer than its neighbours; or the nearest found, or
/// @p best where none is nearer than that.
template <typename Distance>
double scanned(const Distance& dist, double from, double to, double best, double enough) {
    const auto placeOf = [&](std::size_t i) {
        return from + (to - from) * (static_cast<double>(i) / kScanSteps);
    };
    std::array<double, kScanSteps + 1> off{};
    for (std::size_t i = 0; i < off.size(); ++i) off[i] = dist(placeOf(i));
    double least = dist(best);
    for (std::size_t i = 1; i < kScanSteps && least > enough; ++i) {
        // Between two places it is no farther off than from the one to the other: where that would
        // not be nearer than what there is, nothing about here is.
        const double fall = std::max(off[i - 1], off[i + 1]) - off[i];
        if (off[i] > off[i - 1] || off[i] > off[i + 1] || off[i] - fall > least) continue;
        const double found = nearestBetween(dist, placeOf(i - 1), placeOf(i + 1));
        if (const double d = dist(found); d < least) {
            least = d;
            best = found;
        }
    }
    return best;
}

/// The parameters on @p h's pcurve at which @p s comes nearest each of @p pts (in h's
/// direction): pcurveStart and pcurveEnd at the ends, each other one as far along the pcurve as it
/// is along the edge (@p along, from 0 to 1) where that is the point, to @p resolution, and
/// searched for onward from the one before where it is not: a pcurve and its edge's curve agree
/// in shape, not always in parameter. None where kMostOff of the points are farther than @p most
/// from all of it: it is another curve's, and no finer samples are on it.
std::optional<std::vector<double>> pcurveParameters(const HalfEdge& h, const geo::Surface& s,
                                                    const std::vector<Vec3>& pts,
                                                    const std::vector<double>& along,
                                                    double resolution, double most) {
    const geo::Curve2D& c = *h.pcurve;
    const double s1 = h.pcurveEnd;
    std::vector<double> out(pts.size(), h.pcurveStart);
    out.back() = s1;
    const double span = s1 - h.pcurveStart;
    if (span == 0.0 || !std::isfinite(span)) return out;
    // The march visits start + span * (k / total) for whole k, not a running sum: a step under
    // half an ulp of a far-offset parameter (1e16 and a few segments) would add nothing. Nor
    // is a step worth less than a few ulps (the grid would repeat one parameter for many k), so
    // total stops where steps do.
    const double ulps = 4.0 * std::numeric_limits<double>::epsilon() *
                        std::max(std::fabs(h.pcurveStart), std::fabs(s1));
    const double total = std::clamp(kMarchSteps * static_cast<double>(pts.size() - 1), 1.0,
                                    std::max(1.0, std::floor(std::fabs(span) / ulps)));
    const auto gridAt = [&](double k) {
        return k >= total ? s1 : h.pcurveStart + span * (k / total);
    };
    int off = 0;
    for (std::size_t j = 1; j + 1 < pts.size(); ++j) {
        const auto dist = [&](double x) {
            const Vec2 q = c.evaluate(x);
            return (s.evaluate(q.x, q.y) - pts[j]).length();
        };
        // Most pcurves run in step with their edge: the point is then as far along the one as the
        // other, and there is nothing to look for. Nor can a search go astray there, as one in
        // steps longer than a sharp turn does (it goes past the turn, and stays there).
        const double share = h.pcurveStart + span * along[j];
        const double chord =
            std::min((pts[j] - pts[j - 1]).length(), (pts[j + 1] - pts[j]).length());
        if ((share - out[j - 1]) * span > 0.0 &&
            dist(share) <= std::min(resolution, kInStep * chord)) {
            out[j] = share;
            continue;
        }
        // March on while the distance falls: the nearest point is then within a step of the
        // best on either side.
        double before = out[j - 1];
        double best = before;
        double nearest = dist(best);
        double after = s1;
        // On from the first grid point more than half a step past where the last one was found
        // (nearer, a rounding of the distance could end the march before it began).
        double first =
            std::clamp(std::floor((before - h.pcurveStart) / span * total), 0.0, total) + 1.0;
        if (std::fabs(gridAt(first) - before) < 0.5 * std::fabs(span) / total) first += 1.0;
        const auto steps = static_cast<std::int64_t>(total - first);
        for (std::int64_t i = 0; i <= steps; ++i) {
            const double k = first + static_cast<double>(i);
            const double next = gridAt(k);
            const double d = dist(next);
            if (d > nearest) {
                after = next;
                break;
            }
            before = best;
            best = next;
            nearest = d;
        }
        out[j] = nearestBetween(dist, before, after);
        // Round a hairpin the way to a point on its far side leads away from it at first, and past
        // a sharp turn the march can go on to where the curve comes by again. All that is left of
        // it is looked at then, and the first place that is the point is it, or else the nearest.
        const double enough = kInStep * chord;
        if (dist(out[j]) > enough) out[j] = scanned(dist, out[j - 1], s1, out[j], enough);
        if (dist(out[j]) > most && dist(scanned(dist, h.pcurveStart, s1, out[j], most)) > most &&
            ++off == kMostOff) {
            return std::nullopt;
        }
    }
    return out;
}

}  // namespace

Join joinOf(const geo::Surface& s, const Spacing& sp, const Vec2& end, const Vec2& start,
            const Vec3& vertex, double allowance, double near) {
    const Vec2 d = start - end;
    // Its length in w, near its length on the surface where the surface does not collapse along it
    // (and longer where it does).
    if (!(std::hypot(d.x * sp.su, d.y * sp.sv) > allowance)) return Join::Meets;
    for (int k = 0; k <= kPoleSamples; ++k) {
        const Vec2 q = end + d * (static_cast<double>(k) / kPoleSamples);
        if (!((s.evaluate(q.x, q.y) - vertex).length() <= near)) return Join::Jumps;
    }
    return Join::Pole;
}

void EdgeSampler::sampleEdges() {
    tol_ = topo::exactTolerance(solid_);
    const auto cancelled = [this] {
        return opt_.cancelled != nullptr && opt_.cancelled->load(std::memory_order_relaxed);
    };
    for (const Face& f : solid_.faces()) {
        if (cancelled()) return;
        if (!f.alive || !f.exactSurface) continue;
        suitOptionsTo(f);
        planFace(f);
    }
    for (const Edge& e : solid_.edges()) {
        if (cancelled()) return;
        if (!e.alive || !e.halfEdge) continue;
        if (!e.halfEdge->twin) {
            edges_[&e].problem = "an edge of the face has no twin";
            continue;
        }
        suitOptionsTo(e);
        sampleEdge(e, edges_[&e]);
    }
}

void EdgeSampler::suitOptionsTo(const Face& f) {
    if (finenessOf_.empty()) return;
    const auto own = finenessOf_.find(&f);
    static_cast<MeshFineness&>(opt_) = own == finenessOf_.end() ? all_ : own->second;
}

void EdgeSampler::suitOptionsTo(const Edge& e) {
    if (finenessOf_.empty()) return;
    static_cast<MeshFineness&>(opt_) = finenessOfEdge(e, [this](const Face& f) {
        const auto own = finenessOf_.find(&f);
        return own == finenessOf_.end() ? all_ : own->second;
    });
}

/// Halves the given segments of each edge, for both its faces, and suits the edge to them
/// again. The faces whose boundaries changed, in no particular order.
std::vector<const Face*> EdgeSampler::halveSegments(const std::vector<Halving>& halvings) {
    std::unordered_map<const Edge*, std::map<std::size_t, int, std::greater<>>> byEdge;
    for (const auto& [segment, times] : halvings) {
        int& most = byEdge[segment.first][segment.second];
        most = std::max(most, times);
    }
    std::vector<const Face*> changed;
    for (auto& [e, ks] : byEdge) {
        EdgeSamples& es = edges_.at(e);
        if (!es.problem.empty()) continue;
        // From the last to the first: each moves those after it.
        for (const auto& [k, times] : ks) {
            if (k + 1 >= es.t.size()) continue;
            const double from = es.t[k];
            const double to = es.t[k + 1];
            const int parts = 1 << times;
            std::vector<double> between;
            for (int i = 1; i < parts; ++i) between.push_back(from + (to - from) * i / parts);
            es.t.insert(es.t.begin() + static_cast<std::ptrdiff_t>(k + 1), between.begin(),
                        between.end());
        }
        suitOptionsTo(*e);
        suitEdge(*e, es);
        for (const HalfEdge* h : {static_cast<const HalfEdge*>(e->halfEdge),
                                  static_cast<const HalfEdge*>(e->halfEdge->twin)}) {
            if (h->face) changed.push_back(h->face);
        }
    }
    return changed;
}

/// Plans @p f's grid over its outer loop's box in (u, v), the loop laid out as boundaryOf
/// lays it out from the same samples. A face that cannot be laid out gets no plan, and
/// boundaryOf says why.
void EdgeSampler::planFace(const Face& f) {
    const geo::Surface& s = *f.exactSurface;
    std::vector<const HalfEdge*> ring;
    if (!f.outerLoop || !topo::loopHalfEdges(f, *f.outerLoop, ring)) {
        return;
    }
    std::vector<double> allowances;
    for (const HalfEdge* h : ring) {
        if (!h->pcurve || !h->edge || !h->next->edge) return;
        allowances.push_back(topo::joinAllowance(*h, tol_));
    }
    topo::LoopPolygon poly;
    if (!topo::unwrapLoop(ring, topo::kLoopSamples, s, topo::uPeriod(s), topo::vPeriod(s),
                          allowances, poly, topo::loopSense(f, true)) ||
        poly.empty()) {
        return;
    }
    Plan p;
    p.lo = p.hi = poly.front().a;
    for (const auto& seg : poly) {
        p.lo = {std::min(p.lo.x, seg.a.x), std::min(p.lo.y, seg.a.y)};
        p.hi = {std::max(p.hi.x, seg.a.x), std::max(p.hi.y, seg.a.y)};
    }
    // A full-period band: no holes, and an outer loop of rims (along u, at the box's bottom and
    // top, both there) and the seam (along v, its twin in this face too).
    bool band = f.innerLoops.empty() && p.lo.y < p.hi.y;
    bool bottom = false;
    bool top = false;
    for (const HalfEdge* h : ring) {
        const Vec2 a = h->pcurve->evaluate(h->pcurveStart);
        const Vec2 m = h->pcurve->evaluate(0.5 * (h->pcurveStart + h->pcurveEnd));
        const Vec2 b = h->pcurve->evaluate(h->pcurveEnd);
        const bool rim = a.y == m.y && m.y == b.y && (a.y == p.lo.y || a.y == p.hi.y);
        const bool seam = a.x == m.x && m.x == b.x && h->twin && h->twin->face == &f;
        bottom = bottom || (rim && a.y == p.lo.y);
        top = top || (rim && a.y == p.hi.y);
        band = band && (rim || seam);
    }
    // A side of the box along which the surface is one point (a cone's apex, which the loop runs
    // along from one side of its seam to the other) ends a band as a rim does.
    const auto point = [&](double v) {
        const Vec3 first = s.evaluate(p.lo.x, v);
        for (int i = 1; i < kSurfaceSamples; ++i) {
            const double u = p.lo.x + (p.hi.x - p.lo.x) * i / (kSurfaceSamples - 1);
            if (!((s.evaluate(u, v) - first).length() <= sideTolerance())) return false;
        }
        return true;
    };
    bottom = bottom || point(p.lo.y);
    top = top || point(p.hi.y);
    p.spacing = spacingOf(s, p.lo, p.hi, band && bottom && top);
    // The poles the loop runs along, each with its disc, as boundaryOf finds them.
    constexpr auto kPer = static_cast<std::size_t>(topo::kLoopSamples - 1);
    for (std::size_t k = 0; k < ring.size(); ++k) {
        const std::size_t k1 = (k + 1) % ring.size();
        const topo::Vertex* at = ring[k1]->origin;
        if (at == nullptr) continue;
        const double near = std::max(allowances[k], opt_.chordTolerance);
        const topo::LoopSegment& arriving = poly[k * kPer + kPer - 1];
        const topo::LoopSegment& leaving = poly[k1 * kPer];
        if (joinOf(s, p.spacing, arriving.b, leaving.a, at->point, allowances[k], near) ==
            Join::Pole) {
            p.poles.push_back({at->point, near});
        }
    }
    for (const bool up : {false, true}) {
        if (s.kind() != geo::SurfaceKind::Cone) break;
        if (const auto apex = topo::pointBeyond(s, true, up, p.lo, 0.0)) {
            p.tip = Pole{s.evaluate(p.lo.x, *apex), opt_.chordTolerance};
        }
    }
    plans_[&f] = p;
}

/// How many segments a half-edge along a planned face's flat direction needs to meet each
/// of its rows; 0 for any other half-edge. Along means its pcurve keeps the bent parameter
/// exactly (a ruling of a cylinder or cone), at its ends and its middle.
double EdgeSampler::rowsAlong(const HalfEdge& h) const {
    if (!h.face || !h.pcurve) return 0.0;
    const auto it = plans_.find(h.face);
    if (it == plans_.end() || it->second.spacing.flat < 0) return 0.0;
    const Plan& p = it->second;
    const bool flatU = p.spacing.flat == 0;
    const auto bent = [&](const Vec2& q) { return flatU ? q.y : q.x; };
    const auto along = [&](const Vec2& q) { return flatU ? q.x : q.y; };
    const Vec2 a = h.pcurve->evaluate(h.pcurveStart);
    const Vec2 m = h.pcurve->evaluate(0.5 * (h.pcurveStart + h.pcurveEnd));
    const Vec2 b = h.pcurve->evaluate(h.pcurveEnd);
    if (bent(a) != bent(m) || bent(m) != bent(b)) return 0.0;
    const double span = along(p.hi) - along(p.lo);
    const double rows = std::ceil(span / (flatU ? p.spacing.du : p.spacing.dv));
    return std::max(1.0, std::round(std::fabs(along(b) - along(a)) / (span / rows)));
}

/// True when @p s's normal turns by more than maxAngle from (u, v) @p a through @p c to
/// @p b. Where the surface has no normal (a pole, an apex), in the disc of a pole of @p plan's, or
/// where its spacing says the surface is next to nothing wide, nothing is measured.
bool EdgeSampler::turns(const geo::Surface& s, const Plan* plan, const Vec2& a, const Vec2& c,
                        const Vec2& b) const {
    const Vec3 na = s.normal(a.x, a.y);
    const Vec3 nc = s.normal(c.x, c.y);
    const Vec3 nb = s.normal(b.x, b.y);
    if (na.lengthSquared() == 0.0 || nc.lengthSquared() == 0.0 || nb.lengthSquared() == 0.0) {
        return false;
    }
    if (!(angleBetween(na, nc) + angleBetween(nc, nb) > opt_.maxAngle)) return false;
    if (plan == nullptr) return true;
    const std::array<Vec2, 2> ends = {a, b};
    if (plan->spacing.areThin(ends.data(), ends.size())) return false;
    for (const Vec2& q : {a, c, b}) {
        const Vec3 at = s.evaluate(q.x, q.y);
        if (inPoleDisc(plan->poles, &at, 1)) return false;
        if (plan->tip && (at - plan->tip->point).length() <= plan->tip->radius) return false;
    }
    return true;
}

/// Whether an edge's chord from @p a to @p b crosses more than one space between rows that are
/// nearer one another than elsewhere on the face: it then needs a point between.
bool EdgeSampler::spansRows(const Plan* plan, const Vec2& a, const Vec2& b) {
    if (plan == nullptr || plan->spacing.lines.empty()) return false;
    const Spacing& sp = plan->spacing;
    const auto across = [&sp](const Vec2& p) { return sp.byColumns ? p.x : p.y; };
    const std::array<Vec2, 2> ends = {a, b};
    if (sp.areThin(ends.data(), ends.size())) return false;
    const double from = sp.lined(across(a));
    const double to = sp.lined(across(b));
    if (!(std::fabs(to - from) > 1.0 + 1e-6)) return false;
    // As many rows as that apart equally would be further than this.
    return std::fabs(across(b) - across(a)) < 0.9 * sp.apart * std::fabs(to - from);
}

void EdgeSampler::sampleEdge(const Edge& e, EdgeSamples& es) {
    if (!e.exactCurve) {
        es.problem = "an edge has no exact curve";
        return;
    }
    const geo::Curve3& c = *e.exactCurve;
    const HalfEdge* fwd = e.halfEdge;
    const double cap = static_cast<double>(opt_.maxTrianglesPerFace) + 2.0;
    const bool closed = fwd->origin == fwd->twin->origin;
    const double least = std::max({closed ? 3.0 : 1.0, rowsAlong(*fwd), rowsAlong(*fwd->twin)});
    es.t.push_back(e.curveStart);
    double needed = 0.0;
    // A bend smaller than the model's resolution is none: what it is there is noise.
    const Chords chords{sideTolerance(), stepAngle(),
                        std::min(sideTolerance(), kShortest * tol_.linear)};
    if (!addSteps(c, e.curveStart, e.curveEnd, chords, least, cap + 1.0, 0, es.t, needed)) {
        es.problem = "an edge needs " + num(needed) + " segments, more than the triangle cap";
        return;
    }
    suitEdge(e, es);
}

/// Halves @p es's segments until each suits both of @p e's faces, then records each
/// half-edge's pcurve parameters at the samples.
void EdgeSampler::suitEdge(const Edge& e, EdgeSamples& es) {
    const geo::Curve3& c = *e.exactCurve;
    const HalfEdge* fwd = e.halfEdge;
    const double cap = static_cast<double>(opt_.maxTrianglesPerFace) + 2.0;
    for (int round = 0;; ++round) {
        es.points.clear();
        for (const double t : es.t) es.points.push_back(c.evaluate(t));
        es.points.front() = fwd->origin->point;
        es.points.back() = fwd->twin->origin->point;
        // A segment is halved where, on either face, its (u, v) midpoint strays from its
        // chord or the surface's normal turns by more than maxAngle along it: a face cannot
        // split its boundary, so the edge must be fine enough for both.
        std::vector<bool> halve(es.t.size() - 1, false);
        bool any = false;
        // Below the model's resolution the solid's geometry is noise: a segment that would be
        // halved there never will suit its faces, however many rounds are spent on it.
        bool belowResolution = false;
        for (const HalfEdge* h : {fwd, static_cast<const HalfEdge*>(fwd->twin)}) {
            if (!h->alive || !h->face || !h->face->exactSurface || !h->pcurve) continue;
            const bool forward = h == fwd;
            std::vector<Vec3> pts = es.points;
            if (!forward) std::reverse(pts.begin(), pts.end());
            const geo::Surface& s = *h->face->exactSurface;
            const Plan* facePlan = plan(h->face);
            std::vector<double> along(pts.size());
            for (std::size_t k = 0; k < along.size(); ++k) {
                along[k] = (es.t[k] - es.t.front()) / (es.t.back() - es.t.front());
            }
            if (!forward) {
                std::reverse(along.begin(), along.end());
                for (double& a : along) a = 1.0 - a;
            }
            auto found = pcurveParameters(*h, s, pts, along, tol_.linear,
                                          std::max(sideTolerance(), 2.0 * e.tolerance));
            if (!found) {
                es.problem = "an edge is not where its face says it is";
                return;
            }
            std::vector<double> ps = *std::move(found);
            for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
                const Vec2 a = h->pcurve->evaluate(ps[k]);
                const Vec2 b = h->pcurve->evaluate(ps[k + 1]);
                const Vec2 c = h->pcurve->evaluate(0.5 * (ps[k] + ps[k + 1]));
                const Vec2 m = (a + b) * 0.5;
                // The points are the edge's, which may be as far off the face as its tolerance.
                if (distanceToSegment(s.evaluate(m.x, m.y), pts[k], pts[k + 1]) >
                        sideTolerance() + e.tolerance ||
                    turns(s, facePlan, a, c, b) || spansRows(facePlan, a, b)) {
                    halve[forward ? k : pts.size() - 2 - k] = true;
                    any = true;
                    belowResolution =
                        belowResolution || !((pts[k + 1] - pts[k]).length() >= tol_.linear);
                }
            }
            params_[h] = std::move(ps);
        }
        if (!any) return;
        if (round == kEdgeRounds) {
            es.problem = "an edge cannot be sampled within the tolerance on its faces";
            return;
        }
        if (belowResolution) {
            es.problem =
                "an edge cannot be sampled within the tolerance on its faces above the model's "
                "resolution";
            return;
        }
        std::vector<double> t;
        for (std::size_t k = 0; k < es.t.size(); ++k) {
            t.push_back(es.t[k]);
            if (k < halve.size() && halve[k]) t.push_back(0.5 * (es.t[k] + es.t[k + 1]));
        }
        es.t = std::move(t);
        if (static_cast<double>(es.t.size() - 1) > cap) {
            es.problem = "an edge needs more segments than the triangle cap";
            return;
        }
    }
}

/// The u step of a row at @p v over [u0, u1], the rows @p dv apart; with @p byColumns, a column's v
/// step instead, u and v changing places throughout.
///
/// Its own radius sets it, not the largest row's. The row's curve sags no more off the surface than
/// sideTolerance between steps, or kSaddleSag of the tolerance where the surface curves the other
/// way across it, and turns no more than stepAngle. It strays no further sideways along the surface
/// than kBeside of the way to the next row, and turns no more than kRoundAPole along it: beside a
/// ball's pole a row is a small circle, and what bounds its steps is that. A diagonal to the next
/// row strays no more than a quarter of the tolerance for the surface's twist.
///
/// Rows of different steps do not line up: a triangle on a step of one, with its third corner on
/// the next, leans by how far that step sags off the surface against the way between the rows, and
/// the triangle beside it the other way. RowSteps::own holds that to kLeansBy of maxAngle.
/// RowSteps::same is for rows that do line up, where nothing leans.
EdgeSampler::RowSteps EdgeSampler::rowSteps(const geo::Surface& s, double u0, double u1, double v,
                                            double dv, bool byColumns) const {
    RowSteps steps;
    const auto bound = [&steps](double step) {
        steps.own = std::min(steps.own, step);
        steps.same = std::min(steps.same, step);
    };
    for (int i = 0; i < kSurfaceSamples; ++i) {
        const double u = u0 + (u1 - u0) * i / (kSurfaceSamples - 1);
        auto d = byColumns ? s.derivatives(v, u) : s.derivatives(u, v);
        if (byColumns) {
            std::swap(d.du, d.dv);
            std::swap(d.duu, d.dvv);
        }
        const double lu = d.du.length();
        const Vec3 cross = d.du.cross(d.dv);
        const double area = cross.length();
        if (!(lu > 0.0) || !(area > 0.0)) continue;
        const Vec3 n = cross / area;
        const double apart = area / lu * dv;  // the way to the next row
        const double off = n.dot(d.duu) / (lu * lu);
        const double beside = std::fabs(n.cross(d.du).dot(d.duu)) / (lu * lu * lu);
        const double twist = std::fabs(n.dot(d.duv));
        if (off != 0.0) {
            const double kappa = std::fabs(off);
            const bool saddle = off * n.dot(d.dvv) < 0.0;
            const double sag = saddle ? kSaddleSag * opt_.chordTolerance : sideTolerance();
            const double lean = kLeansBy * opt_.maxAngle * apart;
            const auto along = [&](double most) {
                return allowedTurn(kappa, most, stepAngle()) / (kappa * lu);
            };
            steps.same = std::min(steps.same, along(sag));
            steps.own = std::min(steps.own, along(std::min(sag, lean)));
        }
        if (beside > 0.0) {
            bound(std::min(std::sqrt(8.0 * kBeside * apart / beside), kRoundAPole / beside) / lu);
        }
        if (twist > 0.0) bound(opt_.chordTolerance / (twist * dv));
    }
    return steps;
}

/// Gives each row of @p sp's grid over [@p lo, @p hi] its own u step (Spacing::rowSteps), or all of
/// them the least that any needs where that takes fewer points; with @p byColumns, each column its
/// own v step.
void EdgeSampler::ownSteps(const geo::Surface& s, const Vec2& lo, const Vec2& hi, bool byColumns,
                           Spacing& sp) const {
    const auto along = [byColumns](const Vec2& p) { return byColumns ? p.y : p.x; };
    const auto across = [byColumns](const Vec2& p) { return byColumns ? p.x : p.y; };
    const double step = byColumns ? sp.dv : sp.du;   // along a row
    const double apart = byColumns ? sp.du : sp.dv;  // between rows
    if (!std::isfinite(step) || !std::isfinite(apart)) return;
    const double n = std::ceil((across(hi) - across(lo)) / apart);
    // As many rows as the grid makes, checked before the cast: none for a box with no height,
    // and none past the cap (gridPoints fails there, saying so), a count that is not finite
    // included.
    if (!(n > 1.0) || !(n - 1.0 <= 0.5 * static_cast<double>(opt_.maxTrianglesPerFace))) return;
    sp.byColumns = byColumns;
    // A ball's rows have fewer points the nearer they are to a pole, and need be no nearer another.
    if (s.kind() != geo::SurfaceKind::Sphere) sp.lines = gradedLines(s, lo, hi, sp);
    sp.apart = (across(hi) - across(lo)) / n;
    if (sp.lines.empty()) {
        for (double j = 0.0; j < n; j += 1.0) sp.lines.push_back(across(lo) + sp.apart * j);
        sp.lines.push_back(across(hi));
    }
    const double most = along(hi) - along(lo);
    const auto stepsAt = [&](double at) {
        RowSteps steps = rowSteps(s, along(lo), along(hi), at, sp.apart, byColumns);
        for (double* one : {&steps.own, &steps.same}) *one = std::min(std::max(step, *one), most);
        return steps;
    };
    const std::size_t rows = sp.lines.size() - 2;
    double same = most;
    double points = 0.0;
    sp.rowSteps.reserve(rows);
    for (std::size_t j = 1; j <= rows; ++j) {
        const RowSteps steps = stepsAt(sp.lines[j]);
        sp.rowSteps.push_back(steps.own);
        points += most / steps.own;
        same = std::min(same, steps.same);
    }
    const bool alike = static_cast<double>(rows) * most / same <= points;
    if (alike) sp.rowSteps.assign(rows, same);
    // Rows as far apart in w as their points are: a cell is as high as it is wide wherever it is,
    // and Delaunay joins each row to the next. Where a cell is in space much longer than it is
    // high, as on a thin ring or the round of a wide rim, the rows are nearer: beside a small cut
    // in it, Delaunay would join the cut's edge to points far along the row, which it turns too far
    // from, and the edge would be halved again and again for them.
    constexpr double kLong = 5.0;     // times as long as high, from which they are nearer
    constexpr double kNearest = 2.0;  // times as near, at most
    const double scale = byColumns ? sp.sv : sp.su;
    sp.lineW.assign(1, 0.0);
    for (std::size_t j = 1; j < sp.lines.size(); ++j) {
        const double gap = sp.lines[j] - sp.lines[j - 1];
        const double mid = sp.lines[j - 1] + 0.5 * gap;
        const double wide = alike ? same : stepsAt(mid).own;
        const auto d = byColumns ? s.derivatives(mid, along(lo)) : s.derivatives(along(lo), mid);
        const double length = (byColumns ? d.dv : d.du).length() * wide;
        const double height = (byColumns ? d.du : d.dv).length() * gap;
        const double nearer =
            height > 0.0 ? std::clamp(length / (kLong * height), 1.0, kNearest) : 1.0;
        sp.lineW.push_back(sp.lineW.back() + scale * wide * gap / (sp.apart * nearer));
    }
}

/// Half the width of @p s along its row at @p at over [@p lo, @p hi]; with @p byColumns, along the
/// column there.
double EdgeSampler::rowRadius(const geo::Surface& s, const Vec2& lo, const Vec2& hi, bool byColumns,
                              double at) {
    const auto point = [&](int i) {
        const double f = static_cast<double>(i) / (kSurfaceSamples - 1);
        return byColumns ? s.evaluate(at, lo.y + (hi.y - lo.y) * f)
                         : s.evaluate(lo.x + (hi.x - lo.x) * f, at);
    };
    const Vec3 first = point(0);
    double most = 0.0;
    for (int i = 1; i < kSurfaceSamples; ++i) {
        most = std::max(most, (point(i) - first).length());
    }
    return 0.5 * most;
}

/// Lays the lines of @p sp's grid of a B-spline surface over [@p lo, @p hi] as near one another at
/// each place as the surface bends there, whichever way it is the most uneven: one fitted
/// along an edge has that edge's parameter, which may run a hundred times faster at one place than
/// at another. As they were, where equal steps are not kUnevenColumns times too many.
void EdgeSampler::unevenLines(const geo::NurbsSurface& s, const Vec2& lo, const Vec2& hi,
                              Spacing& sp) const {
    double most = kUnevenColumns;
    for (const bool byColumns : {true, false}) {
        if (!std::isfinite(byColumns ? sp.du : sp.dv)) continue;
        const double from = byColumns ? lo.x : lo.y;
        const double to = byColumns ? hi.x : hi.y;
        const Vec2 side = byColumns ? Vec2{lo.y, hi.y} : Vec2{lo.x, hi.x};
        // The steps a unit of the parameter needs at @p at, and how long it is there.
        const auto look = [&](double at) {
            std::pair<double, double> out{0.0, 0.0};
            for (int i = 0; i < kSurfaceSamples; ++i) {
                const double other = side.x + (side.y - side.x) * i / (kSurfaceSamples - 1);
                const auto d = byColumns ? s.derivatives(at, other) : s.derivatives(other, at);
                const Vec3& along = byColumns ? d.du : d.dv;
                const double speed = along.length();
                const Vec3 n = d.du.cross(d.dv);
                const double ln = n.length();
                out.second = std::max(out.second, speed);
                if (!(ln > 0.0)) continue;
                const double bend = std::fabs(n.dot(byColumns ? d.duu : d.dvv)) / ln;
                if (!(bend > 0.0)) continue;
                out.first =
                    std::max(out.first, bend / (speed * allowedTurn(bend / (speed * speed),
                                                                    sideTolerance(), stepAngle())));
            }
            return out;
        };
        // At each knot, and between them: a fit has them where it had to follow most.
        std::vector<double> places{from};
        for (const double knot : byColumns ? s.knotsU() : s.knotsV()) {
            if (!(knot > places.back()) || !(knot < to)) continue;
            const double last = places.back();
            for (int i = 1; i <= kBetweenKnots; ++i) {
                places.push_back(last + (knot - last) * i / kBetweenKnots);
            }
        }
        const double last = places.back();
        for (int i = 1; i <= kBetweenKnots; ++i) {
            places.push_back(last + (to - last) * i / kBetweenKnots);
        }
        std::vector<double> steps{0.0};  // from the first place to each
        double length = 0.0;
        double densest = 0.0;
        std::pair<double, double> was = look(from);
        for (std::size_t k = 1; k < places.size(); ++k) {
            const std::pair<double, double> is = look(places[k]);
            const double apart = places[k] - places[k - 1];
            steps.push_back(steps.back() + 0.5 * (was.first + is.first) * apart);
            length += 0.5 * (was.second + is.second) * apart;
            densest = std::max({densest, was.first, is.first});
            was = is;
        }
        const double count = std::ceil(steps.back());
        const double uneven = densest * (to - from) / steps.back();
        if (!(count >= 2.0) || !(uneven > most) ||
            !(count <= 0.5 * static_cast<double>(opt_.maxTrianglesPerFace))) {
            continue;
        }
        most = uneven;
        sp.byColumns = byColumns;
        sp.lines.assign(1, from);
        std::size_t k = 1;
        for (double j = 1.0; j < count; j += 1.0) {
            const double at = steps.back() * j / count;
            while (k + 1 < steps.size() && steps[k] < at) ++k;
            const double share = (at - steps[k - 1]) / (steps[k] - steps[k - 1]);
            sp.lines.push_back(places[k - 1] + share * (places[k] - places[k - 1]));
        }
        sp.lines.push_back(to);
        // Square cells in w, or nearer it: a strip's would else be many times longer than high. Not
        // all the way, or a strip much longer than wide is as good as folded up, and its triangles
        // are judged by lengths that they have not.
        const double high = byColumns ? sp.dv * sp.sv : sp.du * sp.su;
        const double spaced = length / count;
        const double step =
            std::isfinite(high) && high > 0.0 ? std::max(high, kSquashed * spaced) : spaced;
        sp.apart = (to - from) / count;
        sp.lineW.clear();
        for (std::size_t j = 0; j < sp.lines.size(); ++j) {
            sp.lineW.push_back(step * static_cast<double>(j));
        }
    }
}

/// Where the rows of @p sp's grid over [@p lo, @p hi] go (the columns, with its byColumns), where
/// the surface narrows, at an end of them or between: empty where they are well enough equally
/// apart.
///
/// A triangle whose corners are on three rows leans by the sag of its side across the middle one
/// against its width there, and is turned right round where the surface is narrower than that sag,
/// as it is near a point it comes to, the more so at a cusp. Rows are as near one another as keeps
/// the sag to kLean of a column's width. Where it is thinner than the chord tolerance no triangle
/// can stray from it, and there are no more than anywhere: beside a point it comes to, or a neck,
/// next to nothing wide by where it is widest (kNothing). A strip as thin as that from end to end
/// is judged all the way: its sides, cut as the tolerance alone asks, sag by more than its width.
std::vector<double> EdgeSampler::gradedLines(const geo::Surface& s, const Vec2& lo, const Vec2& hi,
                                             Spacing& sp) const {
    const bool byColumns = sp.byColumns;
    const double from = byColumns ? lo.y : lo.x;
    const double to = byColumns ? hi.y : hi.x;
    const double bottom = byColumns ? lo.x : lo.y;
    const double top = byColumns ? hi.x : hi.y;
    const double apart = (top - bottom) / std::ceil((top - bottom) / (byColumns ? sp.du : sp.dv));
    const double step = byColumns ? sp.dv : sp.du;
    const auto radius = [&](double at) { return rowRadius(s, lo, hi, byColumns, at); };
    // How far from the row at @p at the next may be.
    const auto reach = [&](double at) {
        double wide = 0.0;
        double bend = 0.0;
        for (int i = 0; i < kSurfaceSamples; ++i) {
            const double u = from + (to - from) * i / (kSurfaceSamples - 1);
            auto d = byColumns ? s.derivatives(at, u) : s.derivatives(u, at);
            if (byColumns) {
                std::swap(d.du, d.dv);
                std::swap(d.duu, d.dvv);
            }
            const double speed = d.dv.length();
            wide = std::max(wide, d.du.length());
            if (speed > 0.0) bend = std::max(bend, d.dv.cross(d.dvv).length() / speed);
        }
        if (!(bend > 0.0)) return apart;
        const double column = std::max(step, rowSteps(s, from, to, at, apart, byColumns).own);
        return std::min(apart, std::sqrt(2.0 * kLean * wide * column / bend));
    };
    // The narrow places: the ends, and wherever between it is narrower than on both sides.
    std::vector<double> narrow{bottom};
    std::array<double, kNarrowSamples + 1> sampled{};
    const auto placeOf = [&](std::size_t k) {
        return bottom + (top - bottom) * static_cast<double>(k) / kNarrowSamples;
    };
    for (std::size_t k = 0; k < sampled.size(); ++k) sampled[k] = radius(placeOf(k));
    const double nothing =
        std::min(opt_.chordTolerance, kNothing * *std::max_element(sampled.begin(), sampled.end()));
    for (std::size_t k = 1; k + 1 < sampled.size(); ++k) {
        if (!(sampled[k] < sampled[k - 1]) || !(sampled[k] <= sampled[k + 1])) continue;
        double a = placeOf(k - 1);
        double b = placeOf(k + 1);
        for (int i = 0; i < kThinHalvings; ++i) {
            const double third = (b - a) / 3.0;
            (radius(a + third) <= radius(b - third) ? b : a) =
                radius(a + third) <= radius(b - third) ? b - third : a + third;
        }
        narrow.push_back(0.5 * (a + b));
    }
    narrow.push_back(top);

    // The rows from the narrow place @p at towards @p end, up to where they are as far apart as
    // anywhere: the first at the place itself, or where the surface is no longer thin.
    const auto fromPlace = [&](double at, double end) {
        const double way = end > at ? 1.0 : -1.0;
        if (radius(at) <= nothing) {
            double in = 0.0;
            double past = 1.0;
            for (int i = 0; i < kThinHalvings; ++i) {
                const double f = 0.5 * (in + past);
                (radius(at + (end - at) * f) <= nothing ? in : past) = f;
            }
            at += (end - at) * past;
        }
        std::vector<double> out{at};
        while (out.size() < kMostGraded) {
            const double h = reach(at);
            if (!(h < apart) || !(h > 0.0)) break;
            at += way * h;
            if (!((end - at) * way > 0.0)) break;
            out.push_back(at);
        }
        return out;
    };
    std::vector<double> out{bottom};
    std::size_t graded = 0;
    for (std::size_t k = 0; k + 1 < narrow.size(); ++k) {
        const double middle = 0.5 * (narrow[k] + narrow[k + 1]);
        const std::vector<double> up = fromPlace(narrow[k], middle);
        const std::vector<double> down = fromPlace(narrow[k + 1], middle);
        // A stretch where it is thin, on both sides of a place between the ends.
        if (up.front() != narrow[k]) {
            if (k > 0 && !sp.thin.empty() && sp.thin.back().second == narrow[k]) {
                sp.thin.back().second = up.front();
            } else {
                sp.thin.emplace_back(narrow[k], up.front());
            }
        }
        if (down.front() != narrow[k + 1]) sp.thin.emplace_back(down.front(), narrow[k + 1]);
        graded += up.size() + down.size() - 2;
        out.insert(out.end(), up.begin(), up.end());
        const double span = down.back() - up.back();
        const double between = std::max(1.0, std::ceil(span / apart));
        for (double j = 1.0; j < between; j += 1.0) out.push_back(up.back() + span * j / between);
        out.insert(out.end(), down.rbegin(), down.rend());
    }
    out.push_back(top);
    if (graded == 0 && sp.thin.empty()) return {};
    // Each beyond the last: ends that meet in the middle give one line twice, as does a place the
    // rows go from both ways.
    out.erase(std::unique(out.begin(), out.end(), [](double a, double b) { return !(b > a); }),
              out.end());
    // No two further apart than anywhere: a stretch where it is thin may be all of a long strip.
    std::vector<double> lines{out.front()};
    for (std::size_t k = 1; k < out.size(); ++k) {
        const double span = out[k] - out[k - 1];
        const double between = std::ceil(span / apart - 1e-9);
        for (double j = 1.0; j < between; j += 1.0)
            lines.push_back(out[k - 1] + span * j / between);
        lines.push_back(out[k]);
    }
    return lines.size() > 2 ? lines : std::vector<double>{};
}

/// The u step at which @p s's u-line at @p v, over [lo.x, hi.x], sags no more than sideTolerance
/// and turns no more than stepAngle, by its whole curvature: as segmentsFor samples a rim along
/// it.
double EdgeSampler::uLineStep(const geo::Surface& s, const Vec2& lo, const Vec2& hi,
                              double v) const {
    const auto d = s.derivatives(0.5 * (lo.x + hi.x), v);
    const double lu = d.du.length();
    const double kappa = d.du.cross(d.duu).length() / (lu * lu * lu);
    return lu > 0.0 && kappa > 0.0 ? allowedTurn(kappa, sideTolerance(), stepAngle()) / (kappa * lu)
                                   : kInfinity;
}

/// How finely the surface bends over [lo, hi] in (u, v), from a lattice of samples, for grid
/// sides that sag no more than sideTolerance; @p band for a face that is a full-period band.
Spacing EdgeSampler::spacingOf(const geo::Surface& s, const Vec2& lo, const Vec2& hi,
                               bool band) const {
    const double half = sideTolerance();
    Spacing sp;
    double su = 0.0;
    double sv = 0.0;
    double leastU = kInfinity;
    double leastV = kInfinity;
    double twist = 0.0;       // the largest |S_uv|
    double bend = kInfinity;  // the largest curvature at the place where that is least
    // The steps that each line of the lattice needs by itself.
    std::array<double, kSurfaceSamples> columnSteps{};
    std::array<double, kSurfaceSamples> rowSteps{};
    columnSteps.fill(kInfinity);
    rowSteps.fill(kInfinity);
    // A plane is the same all over.
    const int samples = s.kind() == geo::SurfaceKind::Plane ? 1 : kSurfaceSamples;
    for (int i = 0; i < samples; ++i) {
        for (int j = 0; j < samples; ++j) {
            const auto d = s.derivatives(lo.x + (hi.x - lo.x) * i / (kSurfaceSamples - 1),
                                         lo.y + (hi.y - lo.y) * j / (kSurfaceSamples - 1));
            const double lu = d.du.length();
            const double lv = d.dv.length();
            su = std::max(su, lu);
            sv = std::max(sv, lv);
            leastU = std::min(leastU, lu);
            leastV = std::min(leastV, lv);
            twist = std::max(twist, d.duv.length());
            const Vec3 n = d.du.cross(d.dv);
            const double ln = n.length();
            if (!(ln > 0.0)) continue;
            bend = std::min(bend, mostCurvature(d));
            // Turning per unit parameter is |n . S''| / |S'|, curvature that over |S'|.
            const double bu = std::fabs(n.dot(d.duu)) / ln;
            const double bv = std::fabs(n.dot(d.dvv)) / ln;
            if (bu > 0.0) {
                const double step = allowedTurn(bu / (lu * lu), half, stepAngle()) * lu / bu;
                columnSteps[static_cast<std::size_t>(i)] =
                    std::min(columnSteps[static_cast<std::size_t>(i)], step);
                sp.du = std::min(sp.du, step);
            }
            if (bv > 0.0) {
                const double step = allowedTurn(bv / (lv * lv), half, stepAngle()) * lv / bv;
                rowSteps[static_cast<std::size_t>(j)] =
                    std::min(rowSteps[static_cast<std::size_t>(j)], step);
                sp.dv = std::min(sp.dv, step);
            }
        }
    }
    sp.sag = bend > 0.0
                 ? std::min(opt_.chordTolerance, opt_.maxAngle * opt_.maxAngle / (8.0 * bend))
                 : opt_.chordTolerance;
    if (su > 0.0 && std::isfinite(su)) sp.su = su;
    if (sv > 0.0 && std::isfinite(sv)) sp.sv = sv;
    // A sharp place on a B-spline surface asks for lines the rest has no use for: refinement sees
    // to it, and the grid is as fine as kUneven times what half its lines need.
    if (s.kind() == geo::SurfaceKind::Nurbs) {
        const auto suited = [](std::array<double, kSurfaceSamples> steps, double least) {
            const auto middle = steps.begin() + kSurfaceSamples / 2;
            std::nth_element(steps.begin(), middle, steps.end());
            return std::isfinite(*middle) ? std::max(least, *middle / kUneven) : least;
        };
        sp.du = suited(columnSteps, sp.du);
        sp.dv = suited(rowSteps, sp.dv);
    }
    // A surface bent one way only (a cylinder, a cone) gets rows the other way too,
    // kRowSpacing of its bent steps apart in space, so that its triangles are not needles
    // between two far boundaries. The rows make bands of two triangles a column, as many as its
    // rims alone would make: at most kMaxRows bands, so the grid adds at most kMaxRows times the
    // triangles of the boundary alone, and no more than fit under the triangle cap; no rows
    // where even two bands would not fit. Its straight edges that way are sampled at the rows
    // (rowsAlong; a cone's, between them).
    //
    // A cone's full-period band may have nearer rows: its diagonals between rows stray sideways
    // (kConeStray), and rows that are staggered, every other one half a step along, halve that.
    // Its rows start half a row in from each end: the rims' samples do not line up with the first
    // row's, and the diagonals there reach up to a whole step across. Any other cone face keeps
    // these rows: staggered rows meeting a slanted or curved boundary stopped refinement
    // converging there.
    const auto rows = [&](double bent, double bentScale, double flatScale, double bentSpan,
                          double flatSpan, double nearest) {
        const double columns = std::max(1.0, std::ceil(bentSpan / bent));
        const double bands = std::min(
            kMaxRows, std::floor(static_cast<double>(opt_.maxTrianglesPerFace) / (2.0 * columns)));
        // Half a band short, so that the grid's ceil(span / step) never makes one band more.
        return bands < 2.0 ? kInfinity
                           : std::max(std::min(kRowSpacing * bent * bentScale / flatScale, nearest),
                                      flatSpan / (bands - 0.5));
    };
    if (std::isfinite(sp.du) && !std::isfinite(sp.dv)) {
        sp.dv = rows(sp.du, sp.su, sp.sv, hi.x - lo.x, hi.y - lo.y, kInfinity);
        if (std::isfinite(sp.dv)) sp.flat = 1;
        if (band && sp.flat == 1 && s.kind() == geo::SurfaceKind::Cone && twist > 0.0) {
            // A cone's full-period band (Ruling 7), by the columns it is meshed with: its grid's
            // step or its rims' samples, whichever is finer (on a flat cone the angle samples the
            // rims far finer than its bending spaces the grid). Staggered rows only where its rows
            // as they are, or the strip between its rims, stray too far for whole-step diagonals.
            const double bottomRim = uLineStep(s, lo, hi, lo.y);
            const double topRim = uLineStep(s, lo, hi, hi.y);
            const double column = std::min({sp.du, bottomRim, topRim});
            const double nearest = kConeStray * opt_.chordTolerance / (twist * column);
            const double span = hi.y - lo.y;
            if (span / std::ceil(span / sp.dv) > 0.5 * nearest) {
                const double dv = rows(column, sp.su, sp.sv, hi.x - lo.x, span, nearest);
                if (std::isfinite(dv)) {
                    sp.du = column;
                    sp.dv = dv;
                    sp.staggered = true;
                    // A rim sampled at the columns' own step has its samples on the column
                    // lines: the row beside it is the one shifted half a step from them.
                    const double rowCount = std::ceil(span / dv);
                    sp.shiftFirst = column == bottomRim ||
                                    (column == topRim && std::fmod(rowCount - 1.0, 2.0) == 0.0);
                    // Square cells in w: with rows far apart in w for their steps, a point that
                    // refinement puts between them joins row points many steps along, and
                    // those diagonals stray.
                    sp.su = sp.sv * sp.dv / sp.du;
                }
            }
        }
        // Square cells in w: a boundary point between two rows then joins the points beside it,
        // not one far across the bend, which turns too far. Not where the columns narrow, as they
        // do towards a cone's tip.
        if (sp.flat == 1 && !sp.staggered && leastU > kEven * su) {
            sp.su = sp.sv * sp.dv / sp.du;
        }
    } else if (std::isfinite(sp.dv) && !std::isfinite(sp.du)) {
        sp.du = rows(sp.dv, sp.sv, sp.su, hi.y - lo.y, hi.x - lo.x, kInfinity);
        if (std::isfinite(sp.du)) sp.flat = 0;
        if (sp.flat == 0 && leastV > kEven * sv) sp.sv = sp.su * sp.du / sp.dv;
    } else if ((s.kind() == geo::SurfaceKind::Torus || s.kind() == geo::SurfaceKind::Sphere) &&
               std::isfinite(sp.du) && std::isfinite(sp.dv)) {
        ownSteps(s, lo, hi, false, sp);
    } else if (s.kind() == geo::SurfaceKind::Nurbs) {
        // One that narrows across its rows, or its columns, is meshed as a torus is.
        std::array<bool, 2> narrows{};
        for (const bool byColumns : {false, true}) {
            double least = kInfinity;
            double most = 0.0;
            const double from = byColumns ? lo.x : lo.y;
            const double span = (byColumns ? hi.x : hi.y) - from;
            for (int k = 0; k <= kNarrowSamples; ++k) {
                const double r = rowRadius(s, lo, hi, byColumns, from + span * k / kNarrowSamples);
                least = std::min(least, r);
                most = std::max(most, r);
            }
            narrows[byColumns ? 1 : 0] = least < kNarrow * most;
        }
        if (narrows[0] != narrows[1]) ownSteps(s, lo, hi, narrows[1], sp);
    }
    const auto* spline = dynamic_cast<const geo::NurbsSurface*>(&s);
    if (spline != nullptr && sp.lines.empty() && sp.rowSteps.empty()) {
        unevenLines(*spline, lo, hi, sp);
    }
    return sp;
}

}  // namespace hz::model::detail
