#include "horizon/modeling/SeamInsertion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/RobustPredicates.h"
#include "horizon/topology/EulerOps.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model {

namespace {

using math::Vec2;
using math::Vec3;
using topo::Edge;
using topo::Face;
using topo::HalfEdge;
using topo::Solid;
using topo::Vertex;
using topo::Wire;

/// The chords each pcurve is unwrapped into: the validator's samples.
constexpr int kChords = topo::kLoopSamples - 1;
/// The lines a seam may take, tried in turn: u0, then the middles of the widest gaps.
constexpr std::size_t kLines = 16;
/// How often one loop may meet a line that a seam runs along from hole to hole.
constexpr std::size_t kMostMeetings = 64;
/// Two loops nearer each other than this, in tolerances, on a line a seam may take touch there or
/// nearly: any other line is taken before it.
constexpr double kApart = 100.0;
/// The cosine of ten degrees: a curve that leaves a corner nearer than this to the way a seam would
/// go from there leaves a sliver between the two that no mesh of the face can fill (none at all
/// where it leaves along the seam, as a wall's curve does on a ball centred on the rim): any other
/// line is taken before it.
constexpr double kAlong = 0.98480775301220806;
/// Bisection and golden-section steps: enough to reach the last bit of a double.
constexpr int kSteps = 200;

const std::string kNoSeam = "no seam can be laid on it: ";

double coord(const Vec2& p, int dir) {
    return dir == 0 ? p.x : p.y;
}

/// The point of (u, v) where parameter @p dir is @p at and the other is @p along.
Vec2 isoPoint(int dir, double at, double along) {
    return dir == 0 ? Vec2{at, along} : Vec2{along, at};
}

double periodOf(const geo::Surface& s, int dir) {
    return dir == 0 ? topo::uPeriod(s) : topo::vPeriod(s);
}

/// How fast @p s moves along parameter @p dir at (u, v).
double speedAlong(const geo::Surface& s, int dir, const Vec2& uv) {
    const auto d = s.derivatives(uv.x, uv.y);
    return (dir == 0 ? d.du : d.dv).length();
}

Vec3 pointOf(const geo::Surface& s, const HalfEdge& h, double t) {
    const Vec2 uv = h.pcurve->evaluate(t);
    return s.evaluate(uv.x, uv.y);
}

// ---- a face's loops, as the validator reads them ----

/// Where a loop turns back in u or in v between two samples: by how much it goes past them.
struct Turn {
    std::size_t chord = 0;  ///< of the chain
    double t = 0.0;         ///< the pcurve parameter
    double at = 0.0;        ///< the chain's u or v there
};

/// One loop of a face: its half-edges from its wire's first, and its chain in (u, v), unwrapped
/// as the validator unwraps it (kChords chords for each half-edge, in ring order).
struct Loop {
    Wire* wire = nullptr;
    std::vector<HalfEdge*> ring;
    std::vector<double> allowances;  ///< each half-edge's join to the next, as joinAllowance
    double touches = 0.0;            ///< how far past a line a curve may lean and only touch it
    topo::LoopPolygon chain;
    std::array<double, 2> winds{};  ///< whole periods its chain ends from its start, in u and v
    std::array<std::vector<Turn>, 2> turns;  ///< in u and in v, along the chain
};

/// Where @p chain's curves turn back in parameter @p dir, but for turns at its samples.
std::vector<Turn> turnsOf(const topo::LoopPolygon& chain, int dir) {
    std::vector<Turn> turns;
    for (std::size_t k = 0; k < chain.size(); ++k) {
        const topo::LoopSegment& seg = chain[k];
        const auto rate = [&](double t) { return coord(seg.curve->derivative(t, 1), dir); };
        const double mid = 0.5 * (seg.t0 + seg.t1);
        const std::array<double, 3> ends{seg.t0, mid, seg.t1};
        for (std::size_t half = 0; half < 2; ++half) {
            double before = ends[half];
            double after = ends[half + 1];
            const double way = rate(before);
            if (!(way * rate(after) < 0.0)) continue;
            for (int i = 0; i < kSteps; ++i) {
                const double t = 0.5 * (before + after);
                if (t == before || t == after) break;
                (way * rate(t) > 0.0 ? before : after) = t;
            }
            turns.push_back({k, before, coord(seg.curve->evaluate(before) + seg.shift, dir)});
        }
    }
    return turns;
}

/// The half-edges of the loop through @p first, following next; empty where the cycle leaves
/// @p face or does not come back within @p limit half-edges.
std::vector<HalfEdge*> ringFrom(const Face& face, HalfEdge* first, std::size_t limit) {
    std::vector<HalfEdge*> ring;
    HalfEdge* h = first;
    while (h != nullptr && h->face == &face && ring.size() <= limit) {
        ring.push_back(h);
        h = h->next;
        if (h == first) return ring;
    }
    return {};
}

/// The whole periods @p chain winds round @p s in u and v: its end's distance from its start,
/// where unwrapLoop finds it a wrap (beyond the last join's allowance), in periods.
std::array<double, 2> windingOf(const topo::LoopPolygon& chain, const geo::Surface& s,
                                double allowance) {
    std::array<double, 2> winds{};
    if (chain.empty()) return winds;
    const Vec2 end = chain.back().b;
    const Vec2 gap = end - chain.front().a;
    const auto d = s.derivatives(end.x, end.y);
    const double speeds[2] = {d.du.length(), d.dv.length()};
    for (int dir = 0; dir < 2; ++dir) {
        const double period = periodOf(s, dir);
        if (period > 0.0 && std::fabs(coord(gap, dir)) * speeds[dir] > allowance) {
            winds[static_cast<std::size_t>(dir)] = std::round(coord(gap, dir) / period);
        }
    }
    return winds;
}

/// @p face's loops, its outer loop first where it has one; nullopt where one cannot be read (a
/// cycle that does not close, a half-edge without a pcurve), which the validator reports.
std::optional<std::vector<Loop>> loopsOf(const Solid& solid, const Face& face,
                                         const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    const std::size_t limit = 2 * solid.edges().size() + 1;
    std::vector<Wire*> wires = face.innerLoops;
    if (face.outerLoop != nullptr) wires.insert(wires.begin(), face.outerLoop);
    std::vector<Loop> loops;
    for (Wire* w : wires) {
        if (w == nullptr || w->halfEdge == nullptr) return std::nullopt;
        Loop loop;
        loop.wire = w;
        loop.ring = ringFrom(face, w->halfEdge, limit);
        if (loop.ring.empty()) return std::nullopt;
        std::vector<const HalfEdge*> walk;
        for (HalfEdge* h : loop.ring) {
            if (!h->pcurve || h->edge == nullptr || h->twin == nullptr || h->next == nullptr ||
                h->origin == nullptr) {
                return std::nullopt;
            }
            walk.push_back(h);
            loop.allowances.push_back(topo::joinAllowance(*h, tolerance));
        }
        topo::unwrapLoop(walk, topo::kLoopSamples, s, topo::uPeriod(s), topo::vPeriod(s),
                         loop.allowances, loop.chain);
        loop.touches = tolerance.linear;
        loop.winds = windingOf(loop.chain, s, loop.allowances.back());
        for (const int dir : {0, 1}) {
            loop.turns[static_cast<std::size_t>(dir)] = turnsOf(loop.chain, dir);
        }
        loops.push_back(std::move(loop));
    }
    return loops;
}

/// Whether some half-edge of @p face has its twin on @p face too: a seam of its own.
bool hasSeam(const Solid& solid, const Face& face) {
    const std::size_t limit = 2 * solid.edges().size() + 1;
    std::vector<Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    for (Wire* w : wires) {
        if (w == nullptr) continue;
        for (const HalfEdge* h : ringFrom(face, w->halfEdge, limit)) {
            if (h->twin != nullptr && h->twin->face == &face) return true;
        }
    }
    return false;
}

// ---- rims read the wrong way round ----

/// Whether @p e is a rim: a closed edge alone in its loop on each of two faces, each on its pcurve.
bool isRim(const Edge& e) {
    const HalfEdge* h = e.halfEdge;
    if (!e.alive || h == nullptr || h->twin == nullptr || !e.exactCurve) return false;
    const HalfEdge* t = h->twin;
    return h->origin != nullptr && h->origin == t->origin && h->next == h && t->next == t &&
           h->face != nullptr && t->face != nullptr && h->face != t->face && h->pcurve && t->pcurve;
}

/// Turns @p e, a rim, the other way round on both its faces: each half-edge runs its pcurve the
/// other way, from the same vertex, and the other one runs with the edge's curve.
void turnRim(Edge& e) {
    HalfEdge* h = e.halfEdge;
    std::swap(h->pcurveStart, h->pcurveEnd);
    std::swap(h->twin->pcurveStart, h->twin->pcurveEnd);
    e.halfEdge = h->twin;
}

/// What a face says of two of its loops: turned either both or neither (@p differ false), or one
/// of them (true). A loop that is not a rim is held as written, its index kNotARim.
struct Tie {
    std::size_t a = 0;
    std::size_t b = 0;
    bool differ = false;
};
constexpr std::size_t kNotARim = std::numeric_limits<std::size_t>::max();

/// The ties @p face's loops make, into @p ties, each loop's rim's index from @p rimOf (kNotARim
/// for a loop that is not a rim): a band's two loops wind opposite ways, and an inner loop of a
/// face whose surface wraps neither way runs against its outer loop. Any other loop but the outer
/// loop of a face that is no band (a band's hole, a hole in a face that wraps, a hole whose area
/// says nothing) is held as written: nothing here says which way it must run. The outer loop of a
/// face that is no band is not held: its face takes its sense from it, or says it runs against it.
void tiesOf(const Solid& solid, const Face& face, const math::ModelTolerance& tolerance,
            const std::function<std::size_t(const Loop&)>& rimOf, std::vector<Tie>& ties) {
    if (!face.alive || !face.exactSurface || face.outerLoop == nullptr) return;
    std::optional<std::vector<Loop>> read;
    try {
        read = loopsOf(solid, face, tolerance);
    } catch (const std::exception&) {
        return;  // its loops cannot be read: insertSeams and the validator say why
    }
    if (!read) return;
    const std::vector<Loop>& loops = *read;
    const geo::Surface& s = *face.exactSurface;
    std::vector<bool> tied(loops.size(), false);
    bool band = false;
    if (!(topo::uPeriod(s) > 0.0) && !(topo::vPeriod(s) > 0.0)) {
        const int outside = topo::loopTurn(loops.front().chain, 0.0, 0.0);
        for (std::size_t k = 1; k < loops.size(); ++k) {
            const int inside = topo::loopTurn(loops[k].chain, 0.0, 0.0);
            if (outside == 0 || inside == 0) continue;  // says nothing
            ties.push_back({rimOf(loops.front()), rimOf(loops[k]), inside == outside});
            tied[k] = true;
        }
    } else if (!hasSeam(solid, face)) {
        // A band: two loops once round along one parameter, and none round any other way.
        std::vector<std::size_t> winding;
        int dir = -1;
        bool alone = true;
        for (std::size_t k = 0; k < loops.size(); ++k) {
            const bool u = loops[k].winds[0] != 0.0;
            const bool v = loops[k].winds[1] != 0.0;
            if (!u && !v) continue;
            if ((u && v) || (dir >= 0 && dir != (u ? 0 : 1))) alone = false;
            dir = u ? 0 : 1;
            winding.push_back(k);
        }
        if (alone && winding.size() == 2) {
            const double wa = loops[winding[0]].winds[static_cast<std::size_t>(dir)];
            const double wb = loops[winding[1]].winds[static_cast<std::size_t>(dir)];
            if (std::fabs(wa) == 1.0 && std::fabs(wb) == 1.0) {
                ties.push_back({rimOf(loops[winding[0]]), rimOf(loops[winding[1]]), wa == wb});
                tied[winding[0]] = tied[winding[1]] = true;
                band = true;
            }
        }
    }
    for (std::size_t k = band ? 0 : 1; k < loops.size(); ++k) {
        if (!tied[k]) ties.push_back({kNotARim, rimOf(loops[k]), false});
    }
}

// ---- where a loop crosses a seam's line ----

/// Where a loop's chain meets one of the lines c + j period of parameter dir.
struct Crossing {
    std::size_t index = 0;  ///< the half-edge of the ring it is on
    bool atOrigin = false;  ///< at that half-edge's origin; else inside its pcurve
    double lo = 0.0;        ///< the pcurve parameters it lies between, inside
    double hi = 0.0;
    double level = 0.0;  ///< the chain's value there
};

/// Where @p loop's chain meets the lines @p c + j @p period of parameter @p dir: at a vertex
/// whose value is within its join's allowance of one, otherwise inside a pcurve where it passes
/// a line between two of its samples, or a sample and a turn (or lands on one). One that turns
/// back within the resolution of a line only touches it: farther past, it would cross a seam laid
/// there, however loose its ends are. Past @p enough, more are not looked for.
std::vector<Crossing> crossingsOf(const Loop& loop, const geo::Surface& s, int dir, double c,
                                  double period, std::size_t enough = 2) {
    const std::size_t n = loop.ring.size();
    const auto nearest = [&](double x) { return c + std::round((x - c) / period) * period; };
    std::vector<Crossing> found;
    std::vector<char> onLine(n, 0);
    for (std::size_t k = 0; k < n; ++k) {
        const topo::LoopSegment& first = loop.chain[k * kChords];
        const double x = coord(first.a, dir);
        const double speed = speedAlong(s, dir, first.a - first.shift);
        if (speed > 0.0 && std::fabs(x - nearest(x)) * speed <= loop.allowances[(k + n - 1) % n]) {
            onLine[k] = 1;
            found.push_back({k, true, 0.0, 0.0, nearest(x)});
        }
    }
    const std::vector<Turn>& turns = loop.turns[static_cast<std::size_t>(dir)];
    auto turn = turns.begin();
    for (std::size_t k = 0; k < n && found.size() <= enough; ++k) {
        const HalfEdge& h = *loop.ring[k];
        // In periods from c, so that a line is a whole number of them, and a vertex on one is that
        // number and no rounding more: past it, the line would be met again beside it.
        std::array<double, kChords + 1> x{};
        for (int i = 0; i < kChords; ++i) {
            x[static_cast<std::size_t>(i)] =
                (coord(loop.chain[k * kChords + i].a, dir) - c) / period;
        }
        x[kChords] = (coord(loop.chain[k * kChords + kChords - 1].b, dir) - c) / period;
        if (onLine[k] != 0) x[0] = std::round(x[0]);
        if (onLine[(k + 1) % n] != 0) x[kChords] = std::round(x[kChords]);
        for (int i = 0; i < kChords; ++i) {
            const double a = x[static_cast<std::size_t>(i)];
            const double b = x[static_cast<std::size_t>(i) + 1];
            const double ta = topo::loopSampleParameter(h, i, topo::kLoopSamples);
            const double tb = topo::loopSampleParameter(h, i + 1, topo::kLoopSamples);
            if (!std::isfinite(a) || !std::isfinite(b) || std::fabs(b - a) > 2.0) {
                return std::vector<Crossing>(enough + 1);  // not a chain that tells anything
            }
            if (i > 0 && a == std::round(a)) found.push_back({k, false, ta, ta, c + a * period});
            // The lines strictly between one place and the next.
            const auto between = [&](double from, double to, double tFrom, double tTo) {
                const double most = std::max(from, to);
                for (double j = std::floor(std::min(from, to)) + 1.0;
                     j < most && found.size() <= enough; j += 1.0) {
                    found.push_back({k, false, tFrom, tTo, c + j * period});
                }
            };
            double at = a;
            double tAt = ta;
            const std::size_t chord = k * kChords + static_cast<std::size_t>(i);
            for (; turn != turns.end() && turn->chord <= chord; ++turn) {
                if (turn->chord < chord) continue;
                double x1 = (turn->at - c) / period;
                const double speed = speedAlong(s, dir, h.pcurve->evaluate(turn->t));
                if (std::fabs(x1 - std::round(x1)) * period * speed <= loop.touches) {
                    x1 = std::round(x1);
                }
                between(at, x1, tAt, turn->t);
                at = x1;
                tAt = turn->t;
            }
            between(at, b, tAt, tb);
        }
    }
    return found;
}

/// The range of parameter @p dir that @p loop covers.
std::pair<double, double> spanOf(const Loop& loop, int dir) {
    double lo = std::numeric_limits<double>::infinity();
    double hi = -lo;
    for (const topo::LoopSegment& seg : loop.chain) {
        for (const Vec2& p : {seg.a, seg.b}) {
            lo = std::min(lo, coord(p, dir));
            hi = std::max(hi, coord(p, dir));
        }
    }
    for (const Turn& turn : loop.turns[static_cast<std::size_t>(dir)]) {
        lo = std::min(lo, turn.at);
        hi = std::max(hi, turn.at);
    }
    return {lo, hi};
}

/// The lines of parameter @p dir a seam joining the loops @p joined may take, in the order tried:
/// @p first, then the middles of the gaps between those loops' vertices and the ends of the other
/// loops' spans, widest first; kLines at most. Of gaps as wide as one another the first after
/// @p first goes first, not the one that rounding makes the wider.
std::vector<double> seamLines(double first, const std::vector<const Loop*>& joined,
                              const std::vector<const Loop*>& others, int dir, double period) {
    std::vector<double> lines{first};
    std::vector<double> marks;
    const auto mark = [&](double x) {
        if (std::isfinite(x)) marks.push_back(x - period * std::floor(x / period));
    };
    for (const Loop* l : joined) {
        for (std::size_t k = 0; k < l->ring.size(); ++k) mark(coord(l->chain[k * kChords].a, dir));
    }
    for (const Loop* o : others) {
        const auto [lo, hi] = spanOf(*o, dir);
        mark(lo);
        mark(hi);
    }
    std::sort(marks.begin(), marks.end());
    marks.erase(std::unique(marks.begin(), marks.end()), marks.end());
    struct Gap {
        double width, middle, after;  // after: how far past the first line
    };
    const double same = 1e-9 * period;
    std::vector<Gap> gaps;
    gaps.reserve(marks.size());
    for (std::size_t i = 0; i < marks.size(); ++i) {
        const double next = i + 1 < marks.size() ? marks[i + 1] : marks.front() + period;
        const double middle = marks[i] + (next - marks[i]) / 2.0;
        const double after = middle - first - period * std::floor((middle - first) / period);
        gaps.push_back({next - marks[i], middle, after > period - same ? 0.0 : after});
    }
    std::sort(gaps.begin(), gaps.end(),
              [](const Gap& p, const Gap& q) { return p.width > q.width; });
    for (auto from = gaps.begin(); from != gaps.end();) {
        auto to = std::next(from);
        while (to != gaps.end() && std::prev(to)->width - to->width <= same) ++to;
        std::sort(from, to, [](const Gap& p, const Gap& q) { return p.after < q.after; });
        from = to;
    }
    for (const Gap& gap : gaps) {
        if (lines.size() == kLines) break;
        lines.push_back(gap.middle);
    }
    return lines;
}

/// Whether the line @p c of parameter @p dir runs clear of @p others: outside each one's span,
/// a millionth of a period clear.
bool clearOf(double c, const std::vector<const Loop*>& others, int dir, double period) {
    const double margin = 1e-6 * period;
    for (const Loop* o : others) {
        const auto [lo, hi] = spanOf(*o, dir);
        if (!(hi - lo < period - 2.0 * margin)) return false;
        // The line's copy at or above the span's low end.
        const double copy = c + std::ceil((lo - margin - c) / period) * period;
        if (copy <= hi + margin) return false;
    }
    return true;
}

// ---- splitting an edge where the seam's line crosses it ----

/// A split of an edge, worked out before anything is changed.
struct Split {
    HalfEdge* h = nullptr;  ///< the face's half-edge it falls on
    Vertex* at = nullptr;   ///< an end vertex it falls on after all: no split
    double sOwn = 0.0;      ///< h's pcurve parameter there
    double sTwin = 0.0;     ///< its twin's
    double t = 0.0;         ///< the edge's curve parameter there
    Vec3 point;             ///< the new vertex
    double vertexTolerance = 0.0;
    std::shared_ptr<geo::NurbsCurve> carrierFirst;   ///< from the edge's start to the split
    std::shared_ptr<geo::NurbsCurve> carrierSecond;  ///< from the split to its end
};

/// The parameter of @p h's pcurve whose point on @p s is nearest @p p: from each of 65 samples that
/// is nearer than its neighbours, golden section between those, then Gauss-Newton steps that only
/// ever come nearer. From the nearest sample alone it would be on the wrong stretch of a pcurve
/// that comes back past itself, closer than its samples are to one another.
double nearestOnPcurve(const HalfEdge& h, const geo::Surface& s, const Vec3& p) {
    constexpr int kScan = 64;
    const double a = h.pcurveStart;
    const double b = h.pcurveEnd;
    const auto at = [&](int i) { return a + (b - a) * i / kScan; };
    const auto far = [&](double t) { return (pointOf(s, h, t) - p).lengthSquared(); };
    const auto nearestAbout = [&](int sample) {
        double lo = at(std::max(sample - 1, 0));
        double hi = at(std::min(sample + 1, kScan));
        const double golden = (std::sqrt(5.0) - 1.0) / 2.0;
        double x1 = hi - golden * (hi - lo);
        double x2 = lo + golden * (hi - lo);
        double f1 = far(x1);
        double f2 = far(x2);
        for (int i = 0; i < kSteps && x1 != x2; ++i) {
            if (f1 < f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - golden * (hi - lo);
                f1 = far(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + golden * (hi - lo);
                f2 = far(x2);
            }
        }
        double t = f1 < f2 ? x1 : x2;
        double tFar = std::min(f1, f2);
        const double low = std::min(a, b);
        const double high = std::max(a, b);
        for (int i = 0; i < 8; ++i) {
            const Vec2 uv = h.pcurve->evaluate(t);
            const auto d = s.derivatives(uv.x, uv.y);
            const Vec2 dp = h.pcurve->derivative(t, 1);
            const Vec3 along = d.du * dp.x + d.dv * dp.y;
            const double speed2 = along.lengthSquared();
            if (!(speed2 > 0.0)) break;
            const double next = std::clamp(t - (d.point - p).dot(along) / speed2, low, high);
            const double nextFar = far(next);
            if (!(nextFar < tFar)) break;
            t = next;
            tFar = nextFar;
        }
        return std::make_pair(tFar, t);
    };
    std::array<double, kScan + 1> sampled{};
    for (int i = 0; i <= kScan; ++i) sampled[static_cast<std::size_t>(i)] = far(at(i));
    std::pair<double, double> best{std::numeric_limits<double>::infinity(), a};
    for (int i = 0; i <= kScan; ++i) {
        const auto k = static_cast<std::size_t>(i);
        if (i > 0 && sampled[k - 1] < sampled[k]) continue;
        if (i < kScan && sampled[k + 1] < sampled[k]) continue;
        const std::pair<double, double> found = nearestAbout(i);
        if (found.first < best.first) best = found;
    }
    return best.second;
}

/// @p curve split at its parameter nearest @p point into the parts before and after it, or
/// nullopt where that parameter is at an end.
std::optional<std::pair<geo::NurbsCurve, geo::NurbsCurve>> cut(const geo::NurbsCurve& curve,
                                                               const Vec3& point) {
    const double t = curve.closestPoint(point);
    const double domain = curve.tMax() - curve.tMin();
    if (!(t - curve.tMin() > 1e-9 * domain) || !(curve.tMax() - t > 1e-9 * domain)) {
        return std::nullopt;
    }
    return std::make_pair(curve.segment(curve.tMin(), t), curve.segment(t, curve.tMax()));
}

/// The distance from @p p to @p curve.
double distanceTo(const geo::NurbsCurve& curve, const Vec3& p) {
    return (curve.evaluate(curve.closestPoint(p)) - p).length();
}

/// How far apart the ends of @p curve are from @p a and @p b, whichever way round it runs.
double endsFrom(const geo::NurbsCurve& curve, const Vec3& a, const Vec3& b) {
    const Vec3 c0 = curve.evaluate(curve.tMin());
    const Vec3 c1 = curve.evaluate(curve.tMax());
    return std::min(std::max((c0 - a).length(), (c1 - b).length()),
                    std::max((c0 - b).length(), (c1 - a).length()));
}

/// Works out the split of @p h's edge at its pcurve parameter @p s: the edge's curve parameter
/// nearest the pcurve's point there, the vertex on the curve at it, the twin's matching pcurve
/// parameter, and the carrier's two parts. Empty on success; else why.
std::string planSplit(HalfEdge& h, double s, const math::ModelTolerance& tolerance, Split& out) {
    Edge& e = *h.edge;
    const HalfEdge& twin = *h.twin;
    if (!e.exactCurve || !twin.pcurve || twin.face == nullptr || !twin.face->exactSurface) {
        return kNoSeam +
               "an edge its seam crosses has no exact curve, or no pcurve on its other "
               "face";
    }
    const geo::Curve3& curve = *e.exactCurve;
    Vertex* start = e.halfEdge->origin;
    Vertex* end = e.halfEdge->twin->origin;
    const Vec3 own = pointOf(*h.face->exactSurface, h, s);
    const double lo = std::min(e.curveStart, e.curveEnd);
    const double hi = std::max(e.curveStart, e.curveEnd);
    double t = curve.closestParameter(own);
    if (curve.periodic()) {
        const geo::Interval range = curve.range();
        const double period = range.max - range.min;
        t += period * std::ceil((lo - t) / period);
    }
    if (!(t >= lo && t <= hi)) {
        return kNoSeam + "where its seam crosses an edge is not on the edge's curve";
    }
    out = Split{};
    out.h = &h;
    out.point = curve.evaluate(t);
    for (Vertex* v : {start, end}) {
        if ((out.point - v->point).length() <=
            tolerance.effective(std::max(e.tolerance, v->tolerance))) {
            out.at = v;
            return {};
        }
    }
    out.t = t;
    out.sOwn = s;
    out.sTwin = nearestOnPcurve(twin, *twin.face->exactSurface, out.point);
    const double ownGap = (own - out.point).length();
    const double twinGap =
        (pointOf(*twin.face->exactSurface, twin, out.sTwin) - out.point).length();
    if (!(std::max(ownGap, twinGap) <= 2.0 * tolerance.effective(e.tolerance))) {
        return kNoSeam + "where its seam crosses an edge, the edge's pcurves part by " +
               std::to_string(std::max(ownGap, twinGap));
    }
    const double gap = std::max(ownGap, twinGap);
    out.vertexTolerance = gap > tolerance.linear ? gap : 0.0;
    if (e.curve) {
        const auto parts = cut(*e.curve, out.point);
        if (!parts) return kNoSeam + "an edge its seam crosses has a carrier it cannot be split on";
        // The part along the edge's curve from its start to the split is the first.
        const Vec3 middle = curve.evaluate((e.curveStart + t) / 2.0);
        const bool firstFirst =
            distanceTo(parts->first, middle) <= distanceTo(parts->second, middle);
        out.carrierFirst =
            std::make_shared<geo::NurbsCurve>(firstFirst ? parts->first : parts->second);
        out.carrierSecond =
            std::make_shared<geo::NurbsCurve>(firstFirst ? parts->second : parts->first);
        const double near = 2.0 * tolerance.effective(std::max(e.tolerance, out.vertexTolerance));
        if (!(endsFrom(*out.carrierFirst, start->point, out.point) <= near) ||
            !(endsFrom(*out.carrierSecond, out.point, end->point) <= near)) {
            return kNoSeam +
                   "an edge its seam crosses has a carrier that does not end at its "
                   "vertices";
        }
    }
    return {};
}

/// The number @p digits spells, or nullopt where it is not all digits or has more than nine.
std::optional<int> pieceNumber(const std::string& digits) {
    if (digits.empty() || digits.size() > 9) return std::nullopt;
    int k = 0;
    for (const char c : digits) {
        if (c < '0' || c > '9') return std::nullopt;
        k = k * 10 + (c - '0');
    }
    return k;
}

/// The edge a name `<edge>/piece:<k>` is a piece of, or nullopt for a name of no piece.
std::optional<std::string> pieceOf(const std::string& tag) {
    const std::size_t at = tag.rfind("/piece:");
    if (at == std::string::npos || !pieceNumber(tag.substr(at + 7))) return std::nullopt;
    return tag.substr(0, at);
}

/// The names of the two parts a split of @p e leaves, the part from its start first: pieces of
/// the edge it was (`<edge>/piece:<k>`), as the kernel names what an operation cuts in pieces,
/// so a reference to the edge has no exact match left and takes them all as its descendants. A
/// piece cut again keeps its name, and its new part is the edge's next piece. Nameless where @p e
/// is.
std::pair<topo::TopologyID, topo::TopologyID> pieceNames(const Solid& solid, const Edge& e) {
    if (!e.topoId.isValid()) return {};
    const std::optional<std::string> whole = pieceOf(e.topoId.tag());
    if (!whole) {
        return {e.topoId.child("piece", 0), e.topoId.child("piece", 1)};
    }
    const std::string prefix = *whole + "/piece:";
    int next = 1;
    for (const Edge& other : solid.edges()) {
        const std::string& tag = other.topoId.tag();
        if (tag.compare(0, prefix.size(), prefix) != 0) continue;
        if (const auto k = pieceNumber(tag.substr(prefix.size())); k && *k >= next) next = *k + 1;
    }
    return {e.topoId, topo::TopologyID::fromTag(*whole).child("piece", next)};
}

/// Splits the edge of @p plan's half-edge as planned: the edge keeps its start to the new
/// vertex, a new edge runs on from it, and each half-edge's pcurve is split at its parameter.
/// Returns the half-edge of the planned half-edge's loop that leaves the new vertex.
HalfEdge* applySplit(Solid& solid, const Split& plan) {
    HalfEdge* h = plan.h;
    Edge& e = *h->edge;
    HalfEdge* forward = e.halfEdge;  // from the edge's start, at curveStart
    HalfEdge* backward = forward->twin;
    const double sForward = h == forward ? plan.sOwn : plan.sTwin;
    const double sBackward = h == forward ? plan.sTwin : plan.sOwn;

    auto [first, second] = pieceNames(solid, e);

    Vertex* v = solid.allocVertex();
    v->point = plan.point;
    v->tolerance = plan.vertexTolerance;
    if (second.isValid()) v->topoId = second.child("start", 0);

    Edge* rest = solid.allocEdge();
    e.topoId = std::move(first);
    rest->topoId = std::move(second);
    rest->exactCurve = e.exactCurve;
    rest->curveStart = plan.t;
    rest->curveEnd = e.curveEnd;
    rest->tolerance = e.tolerance;
    rest->analyticCurve = e.analyticCurve;
    rest->curve = plan.carrierSecond;
    e.curveEnd = plan.t;
    if (plan.carrierFirst) e.curve = plan.carrierFirst;

    HalfEdge* forwardOn = solid.allocHalfEdge();  // from v to the edge's end, beside forward
    forwardOn->origin = v;
    forwardOn->face = forward->face;
    forwardOn->edge = rest;
    forwardOn->pcurve = forward->pcurve;
    forwardOn->pcurveStart = sForward;
    forwardOn->pcurveEnd = forward->pcurveEnd;
    forward->pcurveEnd = sForward;

    HalfEdge* backwardOn = solid.allocHalfEdge();  // from v back to the edge's start
    backwardOn->origin = v;
    backwardOn->face = backward->face;
    backwardOn->edge = &e;
    backwardOn->pcurve = backward->pcurve;
    backwardOn->pcurveStart = sBackward;
    backwardOn->pcurveEnd = backward->pcurveEnd;
    backward->pcurveEnd = sBackward;
    backward->edge = rest;

    forwardOn->next = forward->next;
    forwardOn->next->prev = forwardOn;
    forward->next = forwardOn;
    forwardOn->prev = forward;
    backwardOn->next = backward->next;
    backwardOn->next->prev = backwardOn;
    backward->next = backwardOn;
    backwardOn->prev = backward;

    forward->twin = backwardOn;
    backwardOn->twin = forward;
    forwardOn->twin = backward;
    backward->twin = forwardOn;
    rest->halfEdge = forwardOn;
    v->halfEdge = forwardOn;
    return h == forward ? forwardOn : backwardOn;
}

/// Where @p loop meets the seam's line at @p x: the half-edge of its loop that will leave the
/// meeting point, found now where it is a vertex, else planned as a split into @p split.
std::string placeCrossing(Loop& loop, const Crossing& x, int dir,
                          const math::ModelTolerance& tolerance, HalfEdge*& leaving,
                          std::optional<Split>& split) {
    HalfEdge* h = loop.ring[x.index];
    leaving = nullptr;
    split.reset();
    if (x.atOrigin) {
        leaving = h;
        return {};
    }
    // The pcurve's parameter where its chain value is the line's: by bisection.
    const double shift = coord(loop.chain[x.index * kChords].shift, dir);
    const auto value = [&](double t) {
        return coord(h->pcurve->evaluate(t), dir) + shift - x.level;
    };
    double lo = x.lo;
    double hi = x.hi;
    if (lo != hi) {
        // By both ends: where the line is a rounding from one of them, that may read as past it.
        const bool rising = value(lo) < value(hi);
        for (int i = 0; i < kSteps; ++i) {
            const double mid = lo + (hi - lo) / 2.0;
            if (mid == lo || mid == hi) break;
            if ((value(mid) < 0.0) == rising) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
    }
    Split plan;
    if (std::string why = planSplit(*h, lo, tolerance, plan); !why.empty()) return why;
    if (plan.at != nullptr) {
        leaving = plan.at == h->origin ? h : h->next;
        return {};
    }
    split = plan;
    return {};
}

/// Where @p loop meets the seam's line at @p x, before anything is split there; nothing where it
/// cannot be told.
std::optional<Vec3> meetingPlace(Loop& loop, const Crossing& x, int dir,
                                 const math::ModelTolerance& tolerance) {
    HalfEdge* leaving = nullptr;
    std::optional<Split> split;
    if (!placeCrossing(loop, x, dir, tolerance, leaving, split).empty()) return std::nullopt;
    return split ? split->point : leaving->origin->point;
}

/// Whether @p loop, where it meets a line of parameter @p dir at @p x, leaves there or comes there
/// along the way a seam would go on it (kAlong): up the other parameter where @p up, else down it.
bool runsAlong(const Loop& loop, const Crossing& x, const geo::Surface& s, int dir, bool up) {
    const HalfEdge& leaving = *loop.ring[x.index];
    const auto along = [&](const HalfEdge& h, double t, double sign) {
        const Vec2 uv = h.pcurve->evaluate(t);
        const Vec2 d = h.pcurve->derivative(t) * sign;
        const auto on = s.derivatives(uv.x, uv.y);
        const Vec3 way = on.du * d.x + on.dv * d.y;
        const Vec3 seam = (dir == 0 ? on.dv : on.du) * (up ? 1.0 : -1.0);
        return way.dot(seam) > kAlong * way.length() * seam.length();
    };
    if (!x.atOrigin) {
        const double t = 0.5 * (x.lo + x.hi);
        const double on = leaving.pcurveEnd >= leaving.pcurveStart ? 1.0 : -1.0;
        return along(leaving, t, on) || along(leaving, t, -on);
    }
    const HalfEdge& coming = *leaving.prev;
    return along(leaving, leaving.pcurveStart,
                 leaving.pcurveEnd >= leaving.pcurveStart ? 1.0 : -1.0) ||
           along(coming, coming.pcurveEnd, coming.pcurveEnd >= coming.pcurveStart ? -1.0 : 1.0);
}

// ---- the seam ----

/// The B-spline basis of @p degree on @p knots at @p t, for @p count control points: the index
/// of the first function that is not zero there, and the degree + 1 values from it.
std::pair<int, std::vector<double>> basisAt(const std::vector<double>& knots, int degree, int count,
                                            double t) {
    int span = degree;
    for (int i = degree; i < count; ++i) {
        if (knots[static_cast<std::size_t>(i)] <= t) span = i;
    }
    while (span > degree &&
           !(knots[static_cast<std::size_t>(span)] < knots[static_cast<std::size_t>(span) + 1])) {
        --span;
    }
    const auto p = static_cast<std::size_t>(degree);
    const auto k = static_cast<std::size_t>(span);
    std::vector<double> n(p + 1, 0.0);
    std::vector<double> left(p + 1, 0.0);
    std::vector<double> right(p + 1, 0.0);
    n[0] = 1.0;
    for (std::size_t j = 1; j <= p; ++j) {
        left[j] = t - knots[k + 1 - j];
        right[j] = knots[k + j] - t;
        double saved = 0.0;
        for (std::size_t r = 0; r < j; ++r) {
            const double temp = n[r] / (right[r + 1] + left[j - r]);
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    return {span - degree, n};
}

/// The iso-curve of @p s where its parameter @p dir is @p at, exactly: the net's rows (or
/// columns) combined by the basis at @p at, in homogeneous coordinates, on the other
/// direction's knots. Null where a weight comes out not positive.
std::shared_ptr<const geo::Curve3> nurbsIsoCurve(const geo::NurbsSurface& s, int dir, double at) {
    const auto& net = s.controlPoints();
    const auto& weights = s.weights();
    const int count = dir == 0 ? s.controlPointCountU() : s.controlPointCountV();
    const int degree = dir == 0 ? s.degreeU() : s.degreeV();
    const double lo = dir == 0 ? s.uMin() : s.vMin();
    const double hi = dir == 0 ? s.uMax() : s.vMax();
    const double period = hi - lo;
    double t = at;
    if ((dir == 0 ? s.periodicU() : s.periodicV()) && period > 0.0) {
        t = lo + (t - lo) - period * std::floor((t - lo) / period);
    }
    t = std::clamp(t, lo, hi);
    const auto [first, basis] = basisAt(dir == 0 ? s.knotsU() : s.knotsV(), degree, count, t);
    const int across = dir == 0 ? s.controlPointCountV() : s.controlPointCountU();
    std::vector<Vec3> points;
    std::vector<double> w;
    for (int j = 0; j < across; ++j) {
        Vec3 sum;
        double weight = 0.0;
        for (std::size_t r = 0; r < basis.size(); ++r) {
            const auto i = static_cast<std::size_t>(first) + r;
            const auto jj = static_cast<std::size_t>(j);
            const Vec3& p = dir == 0 ? net[i][jj] : net[jj][i];
            const double wi = dir == 0 ? weights[i][jj] : weights[jj][i];
            sum = sum + p * (basis[r] * wi);
            weight += basis[r] * wi;
        }
        if (!(weight > 0.0) || !std::isfinite(weight)) return nullptr;
        points.push_back(sum / weight);
        w.push_back(weight);
    }
    return std::make_shared<geo::NurbsCurve>(std::move(points), std::move(w),
                                             dir == 0 ? s.knotsV() : s.knotsU(),
                                             dir == 0 ? s.degreeV() : s.degreeU());
}

/// The curve of @p s along which its parameter @p dir is @p at, parametrised by the other: a
/// cylinder's or a cone's generator, a sphere's or a torus's meridian, a torus's parallel, a
/// B-spline's exact iso-curve. Null where @p s has none this way.
std::shared_ptr<const geo::Curve3> isoCurve(const geo::Surface& s, int dir, double at) {
    const auto radial = [&](const geo::Frame& f) {
        return f.x * std::cos(at) + f.y * std::sin(at);
    };
    if (const auto* cyl = dynamic_cast<const geo::Cylinder*>(&s); cyl != nullptr && dir == 0) {
        return std::make_shared<geo::LineCurve>(s.evaluate(at, 0.0), cyl->frame().z,
                                                cyl->axialScale());
    }
    if (const auto* cone = dynamic_cast<const geo::Cone*>(&s); cone != nullptr && dir == 0) {
        const Vec3 d = radial(cone->frame()) * std::tan(cone->halfAngle()) + cone->frame().z;
        return std::make_shared<geo::LineCurve>(s.evaluate(at, 0.0), d,
                                                cone->axialScale() * d.length());
    }
    if (const auto* sphere = dynamic_cast<const geo::Sphere*>(&s); sphere != nullptr && dir == 0) {
        geo::Frame f;
        f.origin = sphere->frame().origin;
        f.x = radial(sphere->frame());
        f.y = sphere->frame().z;
        f.z = f.x.cross(f.y);
        return std::make_shared<geo::CircleCurve>(f, sphere->radius());
    }
    if (const auto* torus = dynamic_cast<const geo::Torus*>(&s); torus != nullptr) {
        const geo::Frame& t = torus->frame();
        geo::Frame f;
        if (dir == 0) {
            f.x = radial(t);
            f.origin = t.origin + f.x * torus->majorRadius();
            f.y = t.z;
            f.z = f.x.cross(f.y);
            return std::make_shared<geo::CircleCurve>(f, torus->minorRadius());
        }
        const double rho = torus->majorRadius() + torus->minorRadius() * std::cos(at);
        if (!(rho > 0.0)) return nullptr;
        f.origin = t.origin + t.z * (torus->minorRadius() * std::sin(at));
        f.x = t.x;
        f.y = t.y;
        f.z = t.z;
        return std::make_shared<geo::CircleCurve>(f, rho);
    }
    if (const auto* nurbs = dynamic_cast<const geo::NurbsSurface*>(&s); nurbs != nullptr) {
        return nurbsIsoCurve(*nurbs, dir, at);
    }
    return nullptr;
}

/// isoCurve for a stretch of it from @p from to @p to, each held to its range. A B-spline's runs
/// over its knots, not round: the stretch is moved whole periods to start on them, and where it
/// then runs on past where the surface closes, the curve is that of the surface cut to close where
/// the stretch starts instead (NurbsSurface::toNurbs). Null, too, where the surface is not closed
/// that way and ends before the stretch does.
std::shared_ptr<const geo::Curve3> isoCurveOver(const geo::Surface& s, int dir, double at,
                                                double& from, double& to) {
    auto curve = isoCurve(s, dir, at);
    const auto* surface = dynamic_cast<const geo::NurbsSurface*>(&s);
    if (curve == nullptr || surface == nullptr) return curve;
    geo::Interval range = curve->range();
    const double slop = 1e-9 * (range.max - range.min);
    if (const double period = periodOf(s, 1 - dir); period > 0.0) {
        const double shift = period * std::ceil((range.min - slop - std::min(from, to)) / period);
        from += shift;
        to += shift;
        const double lo = std::max(std::min(from, to), range.min);
        const double hi = std::max(from, to);
        if (hi > range.max + slop && hi - lo <= period + slop) {
            try {
                const auto moved = dir == 0 ? surface->toNurbs(surface->uMin(), surface->uMax(), lo,
                                                               std::min(hi, lo + period))
                                            : surface->toNurbs(lo, std::min(hi, lo + period),
                                                               surface->vMin(), surface->vMax());
                curve = nurbsIsoCurve(*moved, dir, at);
            } catch (const std::invalid_argument&) {
                return nullptr;  // its two ends are of different weights
            }
            if (curve == nullptr) return nullptr;
            range = curve->range();
        }
    }
    if (std::min(from, to) < range.min - slop || std::max(from, to) > range.max + slop) {
        return nullptr;
    }
    from = std::clamp(from, range.min, range.max);
    to = std::clamp(to, range.min, range.max);
    return curve;
}

/// A carrier for a seam on @p curve from @p w0 to @p w1, between @p a and @p b: the line between
/// them, the circle's arc as a rational B-spline, or the B-spline's own part.
std::shared_ptr<geo::NurbsCurve> seamCarrier(const geo::Curve3& curve, double w0, double w1,
                                             const Vec3& a, const Vec3& b) {
    if (curve.kind() == geo::CurveKind::Line) {
        return std::make_shared<geo::NurbsCurve>(std::vector<Vec3>{a, b},
                                                 std::vector<double>{1.0, 1.0},
                                                 std::vector<double>{0.0, 0.0, 1.0, 1.0}, 1);
    }
    if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(&curve); circle != nullptr) {
        const geo::NurbsCurve flat = geo::NurbsCurve::makeArc({0.0, 0.0, 0.0}, circle->radius(),
                                                              std::min(w0, w1), std::max(w0, w1));
        const geo::Frame& f = circle->frame();
        std::vector<Vec3> points;
        for (const Vec3& p : flat.controlPoints())
            points.push_back(f.origin + f.x * p.x + f.y * p.y);
        return std::make_shared<geo::NurbsCurve>(std::move(points), flat.weights(), flat.knots(),
                                                 flat.degree());
    }
    if (const auto* nurbs = dynamic_cast<const geo::NurbsCurve*>(&curve); nurbs != nullptr) {
        return std::make_shared<geo::NurbsCurve>(nurbs->segment(w0, w1));
    }
    return nullptr;
}

/// @p curve run backwards over the same domain: its points and weights reversed, its knots
/// mirrored.
geo::NurbsCurve reversedCurve(const geo::NurbsCurve& curve) {
    std::vector<Vec3> points(curve.controlPoints().rbegin(), curve.controlPoints().rend());
    std::vector<double> weights(curve.weights().rbegin(), curve.weights().rend());
    const std::vector<double>& knots = curve.knots();
    std::vector<double> mirrored;
    mirrored.reserve(knots.size());
    for (auto k = knots.rbegin(); k != knots.rend(); ++k) {
        mirrored.push_back(knots.front() + knots.back() - *k);
    }
    return {std::move(points), std::move(weights), std::move(mirrored), curve.degree()};
}

/// Turns the carrier of @p e, a closed edge, to run the way the edge does (its curve from
/// curveStart to curveEnd). A closed carrier's ends cannot say which way round it runs, so the
/// faceted copy samples one its own way: a seamed loop is one rectangle there, whose sides must
/// all run the way the loop does, where a band's rims could each run either way.
void carrierWithItsEdge(Edge& e) {
    if (!e.curve || !e.exactCurve || e.halfEdge == nullptr || e.halfEdge->twin == nullptr ||
        e.halfEdge->origin != e.halfEdge->twin->origin) {
        return;
    }
    const Vec3 along =
        e.exactCurve->derivatives(e.curveStart).d1 * (e.curveEnd >= e.curveStart ? 1.0 : -1.0);
    const Vec3 carried = e.curve->derivative(e.curve->tMin(), 1);
    if (along.dot(carried) < 0.0)
        e.curve = std::make_shared<geo::NurbsCurve>(reversedCurve(*e.curve));
}

/// topo::joinAllowance for each half-edge of @p ring, joining the next in the ring: for a ring
/// not linked yet.
std::vector<double> allowancesOf(const std::vector<const HalfEdge*>& ring,
                                 const math::ModelTolerance& tolerance) {
    std::vector<double> out;
    out.reserve(ring.size());
    for (std::size_t k = 0; k < ring.size(); ++k) {
        out.push_back(topo::joinAllowance(*ring[k], *ring[(k + 1) % ring.size()], tolerance));
    }
    return out;
}

/// The wire of @p face whose loop is @p ring; null where it has none.
Wire* wireOf(const Face& face, const std::vector<HalfEdge*>& ring) {
    std::vector<Wire*> wires = face.innerLoops;
    if (face.outerLoop != nullptr) wires.push_back(face.outerLoop);
    for (Wire* wire : wires) {
        if (std::find(ring.begin(), ring.end(), wire->halfEdge) != ring.end()) return wire;
    }
    return nullptr;
}

/// Where a seam along parameter dir runs: from @c from to @c to of the other parameter, with dir
/// at @c upAt on its side that runs so, and at @c downAt on the one that runs back.
struct SeamRun {
    double upAt = 0.0, downAt = 0.0;
    double from = 0.0, to = 0.0;
};

/// Joins the loops of @p face through @p ha and @p hb by a seam along parameter @p dir, from
/// @p ha's origin to @p hb's, or, where there is no @p hb, to @p vb, a new vertex at a pole or an
/// apex. The two loops are one; where it was one loop, it is two. Empty on success; else why.
std::string sewSeam(Solid& solid, Face& face, int dir, const SeamRun& run, HalfEdge* ha,
                    HalfEdge* hb, Vertex* vb, const topo::TopologyID& name,
                    const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    Vertex* va = ha->origin;
    const std::size_t limit = 2 * solid.edges().size() + 1;
    const std::vector<HalfEdge*> ringA = ringFrom(face, ha, limit);
    const std::vector<HalfEdge*> ringB =
        hb != nullptr ? ringFrom(face, hb, limit) : std::vector<HalfEdge*>();
    Wire* wireA = wireOf(face, ringA);
    Wire* wireB = hb != nullptr ? wireOf(face, ringB) : nullptr;
    if (wireA == nullptr || (hb != nullptr && wireB == nullptr)) {
        return kNoSeam + "a loop it joins does not close";
    }
    double from = run.from;
    double to = run.to;
    const auto curve = isoCurveOver(s, dir, run.downAt, from, to);
    if (curve == nullptr) return kNoSeam + "its surface gives no exact curve along a seam";
    // The curve is the surface's own iso-curve, to rounding, all along the seam.
    for (int k = 0; k <= 8; ++k) {
        const double w = from + (to - from) * k / 8.0;
        const Vec2 uv = isoPoint(dir, run.downAt, w);
        if (!((curve->evaluate(w) - s.evaluate(uv.x, uv.y)).length() <= tolerance.linear)) {
            return kNoSeam + "its surface gives no exact curve along a seam";
        }
    }
    auto carrier = seamCarrier(*curve, from, to, va->point, vb->point);

    // Its sides' pcurves, and its tolerance: how far their ends, sampled where the validator
    // samples them, and its curve's ends lie from the vertices it joins.
    const std::shared_ptr<const geo::Curve2D> upCurve =
        std::make_shared<geo::Line2D>(isoPoint(dir, run.upAt, from), isoPoint(dir, run.upAt, to));
    const std::shared_ptr<const geo::Curve2D> downCurve = std::make_shared<geo::Line2D>(
        isoPoint(dir, run.downAt, to), isoPoint(dir, run.downAt, from));
    double gap = std::max((curve->evaluate(from) - va->point).length(),
                          (curve->evaluate(to) - vb->point).length());
    const auto endsOf = [&](const std::shared_ptr<const geo::Curve2D>& pcurve, const Vertex& first,
                            const Vertex& last) {
        HalfEdge side;
        side.pcurve = pcurve;
        side.pcurveEnd = 1.0;
        for (const int i : {0, topo::kLoopSamples - 1}) {
            const Vec2 uv =
                pcurve->evaluate(topo::loopSampleParameter(side, i, topo::kLoopSamples));
            const Vertex& v = i == 0 ? first : last;
            gap = std::max(gap, (s.evaluate(uv.x, uv.y) - v.point).length());
        }
    };
    endsOf(upCurve, *va, *vb);
    endsOf(downCurve, *vb, *va);

    // Joined: a from its crossing round to it, up the seam's far side to b, b round, and down
    // its near side back to a's start.
    HalfEdge* up = solid.allocHalfEdge();
    HalfEdge* down = solid.allocHalfEdge();
    Edge* seam = solid.allocEdge();
    seam->topoId = name;
    seam->halfEdge = up;
    seam->exactCurve = curve;
    seam->curveStart = from;
    seam->curveEnd = to;
    seam->tolerance = gap > tolerance.linear ? gap : 0.0;
    seam->curve = std::move(carrier);
    up->origin = va;
    down->origin = vb;
    up->twin = down;
    down->twin = up;
    up->edge = down->edge = seam;
    up->face = down->face = &face;
    up->pcurve = upCurve;
    up->pcurveEnd = 1.0;
    down->pcurve = downCurve;
    down->pcurveEnd = 1.0;
    HalfEdge* beforeA = ha->prev;
    HalfEdge* beforeB = hb != nullptr ? hb->prev : nullptr;
    beforeA->next = up;
    up->prev = beforeA;
    down->next = ha;
    ha->prev = down;
    if (hb != nullptr) {
        up->next = hb;
        hb->prev = up;
        beforeB->next = down;
        down->prev = beforeB;
    } else {
        up->next = down;
        down->prev = up;
        vb->halfEdge = down;
    }

    for (const std::vector<HalfEdge*>* ring : {&ringA, &ringB}) {
        for (HalfEdge* h : *ring) carrierWithItsEdge(*h->edge);
    }

    auto& inner = face.innerLoops;
    Wire* outer = face.outerLoop;
    std::erase(inner, wireA);
    if (wireB != wireA) std::erase(inner, wireB);
    if (outer != nullptr && outer != wireA && outer != wireB) inner.push_back(outer);
    face.outerLoop = wireA;
    wireA->halfEdge = ha;
    if (wireB == wireA) {
        // Both its ends were on one loop, which is now two.
        Wire* rest = solid.allocWire();
        rest->halfEdge = hb;
        inner.push_back(rest);
    }
    return {};
}

/// The far end of a seam: another loop of the face and where it crosses the seam's line, or a pole
/// or an apex, at @c pole of the parameter the seam runs along.
struct FarEnd {
    Loop* loop = nullptr;
    Crossing crossing;
    double pole = 0.0;
};

/// Lays the seam of @p face along parameter @p dir, from where @p a crosses its line, as @p xa
/// finds, to @p far. Empty on success; else why.
std::string laySeam(Solid& solid, Face& face, int dir, double period, Loop& a, const Crossing& xa,
                    const FarEnd& far, const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    HalfEdge* ha = nullptr;
    HalfEdge* hb = nullptr;
    std::optional<Split> splitA;
    std::optional<Split> splitB;
    // The chain's value at the crossing, in the raw (u, v) of the half-edge it is on.
    const double levelA = xa.level - coord(a.chain[xa.index * kChords].shift, dir);
    if (std::string why = placeCrossing(a, xa, dir, tolerance, ha, splitA); !why.empty()) {
        return why;
    }
    if (far.loop != nullptr) {
        if (std::string why = placeCrossing(*far.loop, far.crossing, dir, tolerance, hb, splitB);
            !why.empty()) {
            return why;
        }
    }
    // The two sides of a seam the other way round are split together.
    const bool sides = splitA && splitB && splitA->h->twin == splitB->h;
    if (splitA) ha = applySplit(solid, *splitA);
    if (sides) {
        hb = ha->prev->twin;
    } else if (splitB) {
        hb = applySplit(solid, *splitB);
    }
    Vertex* va = ha->origin;
    Vertex* vb = nullptr;
    if (hb != nullptr) {
        vb = hb->origin;
    } else {
        const Vec2 uv = isoPoint(dir, levelA, far.pole);
        vb = solid.allocVertex();
        vb->point = s.evaluate(uv.x, uv.y);
    }
    // Where the face has a seam the other way round, this one leaves it and comes back to it.
    const bool round = va == vb && periodOf(s, 1 - dir) > 0.0 &&
                       (ha->twin->face == &face || ha->prev->twin->face == &face);
    if (!round && (va->point - vb->point).length() <=
                      tolerance.effective(std::max(va->tolerance, vb->tolerance))) {
        return kNoSeam + "its two loops meet where its seam would run";
    }

    const std::size_t limit = 2 * solid.edges().size() + 1;
    const std::vector<HalfEdge*> ringA = ringFrom(face, ha, limit);
    const std::vector<HalfEdge*> ringB =
        hb != nullptr ? ringFrom(face, hb, limit) : std::vector<HalfEdge*>();
    if (ringA.empty() || (hb != nullptr && ringB.empty())) {
        return kNoSeam + "a loop it joins does not close";
    }

    // The seam's line, at the crossing's value where it leaves a's start, and a's winding on.
    const double atNear = levelA;
    const double atFar = levelA + a.winds[static_cast<std::size_t>(dir)] * period;
    const int other = 1 - dir;
    const double w0 = coord(ha->pcurve->evaluate(ha->pcurveStart), other);
    double w1 = hb != nullptr ? coord(hb->pcurve->evaluate(hb->pcurveStart), other) : far.pole;
    const auto curve = isoCurve(s, dir, atNear);
    if (curve == nullptr) return kNoSeam + "its surface gives no exact curve along a seam";

    // How far its line passes from the vertices it joins: bounded here, and measured for the
    // seam's tolerance once its pcurves are laid.
    const auto onLine = [&](double w) {
        const Vec2 uv = isoPoint(dir, atNear, w);
        return s.evaluate(uv.x, uv.y);
    };
    const double gapA = (onLine(w0) - va->point).length();
    const double gapB = (onLine(w1) - vb->point).length();
    double near = std::max(va->tolerance, vb->tolerance);
    for (const HalfEdge* h : {ha, hb}) {
        if (h != nullptr) near = std::max({near, h->edge->tolerance, h->prev->edge->tolerance});
    }
    // How far the line may miss: it becomes the seam's own tolerance (probe, below), measured and
    // then validated with the face, so this bound is what a seam may take on: no more than four
    // times the largest tolerance already at its ends (the vertices' and the edges' that meet
    // there). A line that misses by more is no seam through those vertices (the final review's
    // K M9: stated).
    if (!(std::max(gapA, gapB) <= 4.0 * tolerance.effective(near))) {
        return kNoSeam + "its seam's line passes " + std::to_string(std::max(gapA, gapB)) +
               " from a vertex it joins";
    }
    Edge probe;
    probe.tolerance = std::max(gapA, gapB) > tolerance.linear ? std::max(gapA, gapB) : 0.0;

    // Which way round: where the other parameter wraps too, the seam can run either way from
    // a to b, and runs the way that leaves the face on the side its sense says.
    const double otherPeriod = periodOf(s, other);
    std::vector<double> ends{w1};
    if (round) {
        ends = {w0 + otherPeriod, w0 - otherPeriod};
    } else if (otherPeriod > 0.0 && hb != nullptr) {
        const double up = w1 + otherPeriod * std::ceil((w0 - w1) / otherPeriod);
        ends = {up == w0 ? up + otherPeriod : up, (up == w0 ? up + otherPeriod : up) - otherPeriod};
    }
    std::optional<double> chosen;
    for (const double end : ends) {
        HalfEdge probeUp;
        probeUp.origin = va;
        probeUp.edge = &probe;
        probeUp.pcurve =
            std::make_shared<geo::Line2D>(isoPoint(dir, atFar, w0), isoPoint(dir, atFar, end));
        probeUp.pcurveEnd = 1.0;
        HalfEdge probeDown;
        probeDown.origin = vb;
        probeDown.edge = &probe;
        probeDown.pcurve =
            std::make_shared<geo::Line2D>(isoPoint(dir, atNear, end), isoPoint(dir, atNear, w0));
        probeDown.pcurveEnd = 1.0;
        std::vector<const HalfEdge*> ring(ringA.begin(), ringA.end());
        ring.push_back(&probeUp);
        ring.insert(ring.end(), ringB.begin(), ringB.end());
        ring.push_back(&probeDown);
        topo::LoopPolygon chain;
        if (!topo::unwrapLoop(ring, topo::kLoopSamples, s, topo::uPeriod(s), topo::vPeriod(s),
                              allowancesOf(ring, tolerance), chain)) {
            continue;
        }
        const int turn = topo::loopTurn(chain, topo::uPeriod(s), topo::vPeriod(s));
        if (turn == 0) continue;
        if (otherPeriod > 0.0 && (turn > 0) == face.reversed) continue;
        chosen = end;
        break;
    }
    if (!chosen) {
        return kNoSeam + (otherPeriod > 0.0 ? "neither way round does its seam leave the face on "
                                              "the side it faces"
                                            : "its loops do not close with a seam between them");
    }
    w1 = *chosen;

    return sewSeam(solid, face, dir, {atFar, atNear, w0, w1}, ha, hb, vb,
                   face.topoId.child("seam", dir), tolerance);
}

/// The other parameter than @p dir, in @p loop's unwrapped chain, of where it meets a line of
/// @p dir at @p x: at a vertex, its value there; inside a pcurve, the pcurve's at the split
/// @p split plans; at an end vertex the split fell on (@p leaving, from placeCrossing), that
/// vertex's.
double crossingAlong(const Loop& loop, const Crossing& x, int dir,
                     const std::optional<Split>& split, const HalfEdge* leaving) {
    const int other = 1 - dir;
    const std::size_t first = x.index * kChords;
    if (split) {
        return coord(loop.ring[x.index]->pcurve->evaluate(split->sOwn), other) +
               coord(loop.chain[first].shift, other);
    }
    if (x.atOrigin || leaving == loop.ring[x.index]) return coord(loop.chain[first].a, other);
    return coord(loop.chain[first + kChords - 1].b, other);
}

/// What a seam that runs from hole to hole starts and ends at.
struct Ends {
    const Loop* first = nullptr;   ///< the loop it starts at; else the pole @c low, or a hole
    const Loop* second = nullptr;  ///< the loop it ends at; else the pole @c high, or that hole
    std::optional<double> low, high;
    bool up = true;  ///< it runs along the other parameter, not against it
};

/// A range of a parameter.
struct Span {
    double least = 0.0, most = 0.0;

    void take(double x) {
        least = std::min(least, x);
        most = std::max(most, x);
    }
};

/// What parameter @p dir runs over along @p loop from where it crosses a line of it at @p a
/// to where it does at @p b, and on from there to where it started, both against that line. Where
/// the two are one, all of it, from there round, and nothing.
std::array<Span, 2> spansBetween(const Loop& loop, int dir, const Crossing& a, const Crossing& b) {
    // The chord each is on, or starts.
    const auto chordOf = [&](const Crossing& x) {
        std::size_t k = x.index * kChords;
        if (x.atOrigin) return k;
        for (int i = 0; i + 1 < kChords; ++i, ++k) {
            const auto [least, most] = std::minmax(loop.chain[k].t0, loop.chain[k].t1);
            if (std::min(x.lo, x.hi) >= least && std::max(x.lo, x.hi) <= most &&
                !(x.lo == x.hi && x.lo == loop.chain[k].t1)) {
                break;
            }
        }
        return k;
    };
    const std::size_t n = loop.chain.size();
    const std::size_t first = chordOf(a);
    const std::size_t past = (chordOf(b) + n - first) % n;  // from the first
    const double round = coord(loop.chain.back().b, dir) - coord(loop.chain.front().a, dir);
    std::vector<Span> turnsOn(n);
    std::vector<char> turns(n, 0);
    for (const Turn& turn : loop.turns[static_cast<std::size_t>(dir)]) {
        if (turns[turn.chord] == 0) turnsOn[turn.chord] = {turn.at, turn.at};
        turnsOn[turn.chord].take(turn.at);
        turns[turn.chord] = 1;
    }
    std::array<Span, 2> spans;
    for (std::size_t i = 1; i <= n; ++i) {
        const std::size_t k = (first + i) % n;
        // Unwrapped on from where it starts.
        const double by = (first + i >= n ? round : 0.0) - a.level;
        const std::size_t part = past == 0 || past >= i ? 0 : 1;
        if (i < n || past != 0) spans[part].take(coord(loop.chain[k].a, dir) + by);
        // What turns back on the chords the line itself crosses is on both sides of it: neither's.
        if (turns[k] != 0 && i != n && i != past) {
            const std::size_t its = past == 0 || past > i ? 0 : 1;
            spans[its].take(turnsOn[k].least + by);
            spans[its].take(turnsOn[k].most + by);
        }
    }
    return spans;
}

/// A stretch of such a seam's line inside the face, by the other parameter where it starts and
/// ends, as the loops there have it. A loop is where its wire is; none is a pole.
struct Stretch {
    const Wire* fromLoop = nullptr;
    const Wire* toLoop = nullptr;
    double from = 0.0, to = 0.0;
    double length = 0.0;
    bool back = false;      ///< the seam comes to it at its end, and goes on from where it starts
    Crossing fromAt, toAt;  ///< of its loops

    /// Where the seam comes to it, and where it leaves it.
    const Crossing& first() const { return back ? toAt : fromAt; }
    const Crossing& last() const { return back ? fromAt : toAt; }
    const Wire* lastLoop() const { return back ? fromLoop : toLoop; }
};

/// Whether @p loop crosses the seam's line where it meets it at @p x; false where it only touches
/// it, or runs along it.
bool passes(const Loop& loop, const Crossing& x, int dir) {
    if (!x.atOrigin && x.lo != x.hi) return true;
    const std::size_t n = loop.chain.size();
    std::size_t after = x.index * kChords;
    if (!x.atOrigin) {
        while (after + 1 < n && loop.chain[after].t0 != x.lo) ++after;
    }
    const double before = coord(loop.chain[(after + n - 1) % n].a, dir) -
                          coord(loop.chain[(after + n - 1) % n].b, dir);
    const double next = coord(loop.chain[after].b, dir) - coord(loop.chain[after].a, dir);
    return before * next < 0.0;
}

/// The other parameter than @p dir where @p loop crosses the line @p c of it, each time and in
/// order, as the loop's chain has it; nothing where one cannot be placed, where it touches the
/// line without crossing it, or where they lie on two copies of the line.
std::optional<std::vector<std::pair<double, Crossing>>> placesOn(
    Loop& loop, const geo::Surface& s, int dir, double c, double period,
    const math::ModelTolerance& tolerance) {
    const std::vector<Crossing> xs = crossingsOf(loop, s, dir, c, period, kMostMeetings);
    if (xs.size() > kMostMeetings) return std::nullopt;
    const bool simple = xs.size() <= 2;
    std::vector<std::pair<double, Crossing>> places;
    for (const Crossing& x : xs) {
        HalfEdge* leaving = nullptr;
        std::optional<Split> split;
        if (std::abs(x.level - xs.front().level) > 0.5 * period ||
            (!simple && !passes(loop, x, dir)) ||
            !placeCrossing(loop, x, dir, tolerance, leaving, split).empty()) {
            return std::nullopt;
        }
        places.emplace_back(crossingAlong(loop, x, dir, split, leaving), x);
    }
    std::sort(places.begin(), places.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    return places;
}

/// The stretches of the line @p c of parameter @p dir that lead from one end to the other, from
/// hole to hole among @p loops, as few as do: one that runs from a loop back to itself is not
/// among them, for a seam there would cut the face in two. Nothing where none lead there, or a
/// loop does not cross the line as one of its kind does: a hole goes out as often as in, and an
/// end that winds round crosses it once more one way than the other.
std::optional<std::vector<Stretch>> stretchesOn(std::vector<Loop>& loops, const Ends& ends,
                                                const geo::Surface& s, int dir, double c,
                                                const math::ModelTolerance& tolerance) {
    const double period = periodOf(s, dir);
    const double other = periodOf(s, 1 - dir);
    // Measured the way the seam runs. Each time a loop crosses the line, the face starts there or
    // ends; the copies of a loop a period on are other places of the line.
    const double way = ends.up ? 1.0 : -1.0;
    struct Met {
        const Wire* wire = nullptr;
        std::vector<double> at;    ///< in order, the way the seam runs
        std::vector<Crossing> by;  ///< the same
    };
    struct Place {
        double at = 0.0;
        std::size_t node = 0;
        Crossing by;
    };
    std::optional<Met> first;
    std::optional<Met> second;
    std::vector<Met> holes;
    if (ends.low) first = Met{nullptr, {way * *ends.low}, {Crossing{}}};
    if (ends.high) second = Met{nullptr, {way * *ends.high}, {Crossing{}}};
    for (Loop& loop : loops) {
        const auto places = placesOn(loop, s, dir, c, period, tolerance);
        if (!places) return std::nullopt;
        Met met{loop.wire, {}, {}};
        for (const auto& [x, by] : *places) {
            met.at.push_back(way * x);
            met.by.push_back(by);
        }
        if (!ends.up) {
            std::reverse(met.at.begin(), met.at.end());
            std::reverse(met.by.begin(), met.by.end());
        }
        const bool end = &loop == ends.first || &loop == ends.second;
        if ((met.at.size() % 2 == 1) != end) return std::nullopt;
        if (end) {
            (&loop == ends.first ? first : second) = std::move(met);
        } else if (!met.at.empty()) {
            holes.push_back(std::move(met));
        }
    }
    const bool round = !first;  // from one hole round to itself
    if (round) {
        if (holes.empty() || !(other > 0.0)) return std::nullopt;
        first = holes.front();
        holes.erase(holes.begin());
        second = first;
    }
    if (!second) return std::nullopt;
    // The end is the copy of it next after the start; the two sides of a seam the other way round
    // are one place: from the one all round to the other.
    const auto moved = [other](Met met, double periods) {
        for (double& x : met.at) x += periods * other;
        return met;
    };
    if (other > 0.0) {
        const double gap = first->at.back() - second->at.back();
        double periods = std::ceil(gap / other);
        if (second->at.back() + periods * other - first->at.back() < 1e-9 * other) periods += 1.0;
        second = moved(*second, periods);
    }
    // Every place on the line from the start to the end, by the loop that is there.
    std::vector<const Wire*> nodes{first->wire, second->wire};
    std::vector<Place> places;
    const auto place = [&](const Met& met, std::size_t node) {
        for (std::size_t k = 0; k < met.at.size(); ++k) {
            places.push_back({met.at[k], node, met.by[k]});
        }
    };
    place(*first, 0);
    place(*second, 1);
    const double from = first->at.front();
    const double to = second->at.back();
    for (const Met& hole : holes) {
        const double periods = other > 0.0 ? std::ceil((from - hole.at.front()) / other) : 0.0;
        for (double k = periods;; k += 1.0) {
            const Met copy = moved(hole, k);
            if (copy.at.front() > to) break;
            place(copy, nodes.size());
            nodes.push_back(hole.wire);
            if (!(other > 0.0)) break;
        }
    }
    std::sort(places.begin(), places.end(),
              [](const Place& a, const Place& b) { return a.at < b.at; });
    // From a hole's first place the line is in the hole, from any other start in the face.
    struct Way {
        std::size_t from = 0, to = 0;  ///< places
    };
    std::vector<Way> ways;
    bool inside = !round;
    for (std::size_t k = 0; k + 1 < places.size(); ++k) {
        if (!(places[k + 1].at > places[k].at)) return std::nullopt;
        if (inside && places[k].node != places[k + 1].node) ways.push_back({k, k + 1});
        inside = !inside;
    }
    // The fewest that lead from the first loop to the second, and of as many the shortest.
    using Cost = std::pair<std::size_t, double>;
    const Cost never{std::numeric_limits<std::size_t>::max(), 0.0};
    std::vector<Cost> cost(nodes.size(), never);
    std::vector<std::optional<Stretch>> by(nodes.size());
    std::vector<std::size_t> cameFrom(nodes.size(), 0);
    cost[0] = {0, 0.0};
    for (bool changed = true; std::exchange(changed, false);) {
        for (const Way& w : ways) {
            const Place& a = places[w.from];
            const Place& b = places[w.to];
            const double length = b.at - a.at;
            for (const bool back : {false, true}) {
                const std::size_t start = back ? b.node : a.node;
                const std::size_t end = back ? a.node : b.node;
                if (cost[start] == never) continue;
                const Cost there{cost[start].first + 1, cost[start].second + length};
                if (!(there < cost[end])) continue;
                cost[end] = there;
                cameFrom[end] = start;
                by[end] = Stretch{nodes[a.node], nodes[b.node], way * a.at, way * b.at,
                                  length,        back,          a.by,       b.by};
                changed = true;
            }
        }
    }
    if (cost[1] == never) return std::nullopt;
    std::vector<Stretch> stretches;
    for (std::size_t node = 1; node != 0; node = cameFrom[node]) {
        const std::optional<Stretch>& stretch = by[node];
        if (!stretch) return std::nullopt;
        stretches.push_back(*stretch);
    }
    std::reverse(stretches.begin(), stretches.end());
    return stretches;
}

/// By how much more than a period of parameter @p dir the face with @p loops runs over once it is
/// opened along @p seam, a line of that parameter: along each loop the seam runs to, by how much it
/// comes past the line on the side that is not its own.
double spanPast(const std::vector<Loop>& loops, const std::vector<Stretch>& seam, int dir,
                double period) {
    const auto loopOf = [&](const Wire* wire) {
        return std::find_if(loops.begin(), loops.end(),
                            [&](const Loop& loop) { return loop.wire == wire; });
    };
    Span past;
    const auto take = [&](const Wire* wire, const Crossing& comes, const Crossing& leaves) {
        const auto loop = loopOf(wire);
        if (loop == loops.end()) return;  // a pole
        const auto spans = spansBetween(*loop, dir, comes, leaves);
        if (loop->winds[static_cast<std::size_t>(dir)] != 0.0) {
            // Once round, from the line to it a period on.
            const bool on = loop->winds[static_cast<std::size_t>(dir)] > 0.0;
            past.least = std::min(past.least, on ? spans[0].least : -spans[0].most);
            past.most = std::max(past.most, (on ? spans[0].most : -spans[0].least) - period);
            return;
        }
        // One part of it is on one side of the line and one on the other: which, as they lie.
        const Span one{std::min(0.0, spans[0].least), std::max(0.0, spans[1].most)};
        const Span other{std::min(0.0, spans[1].least), std::max(0.0, spans[0].most)};
        const Span& least = one.most - one.least < other.most - other.least ? one : other;
        past.take(least.least);
        past.take(least.most);
    };
    const Stretch& first = seam.front();
    const Stretch& last = seam.back();
    const Wire* start = first.back ? first.toLoop : first.fromLoop;
    if (start != nullptr && start == last.lastLoop()) {
        take(start, last.last(), first.first());
    } else {
        take(start, first.first(), first.first());
        take(last.lastLoop(), last.last(), last.last());
    }
    for (std::size_t k = 0; k + 1 < seam.size(); ++k) {
        take(seam[k].lastLoop(), seam[k].last(), seam[k + 1].first());
    }
    return past.most - past.least;
}

/// The vertex where the loop of @p wire crosses the line @p c of parameter @p dir nearest
/// @p place of the other, its edge split there where it has none. Null where it cannot be split.
Vertex* vertexOn(Solid& solid, Face& face, const Wire* wire, int dir, double c, double place,
                 const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    auto loops = loopsOf(solid, face, tolerance);
    if (!loops) return nullptr;
    const auto loop =
        std::find_if(loops->begin(), loops->end(), [&](const Loop& l) { return l.wire == wire; });
    if (loop == loops->end()) return nullptr;
    const double other = periodOf(s, 1 - dir);
    HalfEdge* nearest = nullptr;
    std::optional<Split> splitThere;
    double least = std::numeric_limits<double>::infinity();
    for (const Crossing& x : crossingsOf(*loop, s, dir, c, periodOf(s, dir), kMostMeetings)) {
        HalfEdge* leaving = nullptr;
        std::optional<Split> split;
        if (!placeCrossing(*loop, x, dir, tolerance, leaving, split).empty()) return nullptr;
        double off = crossingAlong(*loop, x, dir, split, leaving) - place;
        if (other > 0.0) off -= std::round(off / other) * other;
        if (!(std::abs(off) < least)) continue;
        least = std::abs(off);
        nearest = leaving;
        splitThere = split;
    }
    if (splitThere) nearest = applySplit(solid, *splitThere);
    return nearest != nullptr ? nearest->origin : nullptr;
}

/// The half-edge of @p face's loop @p wire that leaves @p v; null where there is none, or more
/// than one.
HalfEdge* leavingOn(const Face& face, const Wire* wire, const Vertex* v, std::size_t limit) {
    HalfEdge* found = nullptr;
    for (HalfEdge* h : ringFrom(face, wire->halfEdge, limit)) {
        if (h->origin != v) continue;
        if (found != nullptr) return nullptr;
        found = h;
    }
    return found;
}

/// Lays a seam of @p face along parameter @p dir through its holes, where no line is clear of
/// them (a tube pierced all round): on the one of @p lines that runs through the fewest, in a
/// piece from each to the next; where none of those will do, or each leaves the face running over
/// more than a period, on one of as many more spread evenly round. Empty on success; else why.
std::string seamThrough(Solid& solid, Face& face, int dir, std::vector<Loop>& loops,
                        const Ends& ends, const std::vector<double>& lines,
                        const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    std::vector<Stretch> best;
    // Whether the face runs over more than a period then; whether two of the loops touch on it, or
    // nearly; and how many pieces it is in.
    std::tuple<bool, bool, std::size_t> least{true, true, 0};
    double line = 0.0;
    const double all = periodOf(s, dir);
    const auto tryLine = [&](double c) {
        auto stretches = stretchesOn(loops, ends, s, dir, c, tolerance);
        if (!stretches) return;
        const bool meets =
            std::any_of(stretches->begin(), stretches->end(), [&](const Stretch& stretch) {
                const double speed = speedAlong(s, 1 - dir, isoPoint(dir, c, stretch.from));
                return stretch.length * speed <= kApart * tolerance.linear;
            });
        const bool past = spanPast(loops, *stretches, dir, all) > 1e-9 * all;
        const std::tuple<bool, bool, std::size_t> its{past, meets, stretches->size()};
        if (!best.empty() && its >= least) return;
        best = std::move(*stretches);
        least = its;
        line = c;
    };
    for (const double c : lines) tryLine(c);
    if (best.empty() || std::get<0>(least)) {
        // By the golden section, which no corner is at for being at a half or a third.
        constexpr double kGolden = 0.6180339887498949;
        for (std::size_t k = 1; k <= kLines; ++k) {
            const double part = kGolden * static_cast<double>(k);
            tryLine(lines.front() + all * (part - std::floor(part)));
        }
    }
    if (best.empty()) {
        return kNoSeam + "no line round it leads from one end of a seam to the other";
    }
    // Into the surface's own window: a B-spline has nothing past its knots.
    const geo::Interval range = dir == 0 ? s.uRange() : s.vRange();
    const double period = periodOf(s, dir);
    line -= std::floor((line - range.min) / period) * period;
    const auto poleAt = [&](double w) {
        Vertex* v = solid.allocVertex();
        const Vec2 uv = isoPoint(dir, line, w);
        v->point = s.evaluate(uv.x, uv.y);
        return v;
    };
    std::vector<std::array<Vertex*, 2>> joins;
    for (const Stretch& stretch : best) {
        std::array<Vertex*, 2> join{};
        if (stretch.fromLoop != nullptr) {
            join[0] = vertexOn(solid, face, stretch.fromLoop, dir, line, stretch.from, tolerance);
            if (join[0] == nullptr) return kNoSeam + "a hole it runs to cannot be cut";
        }
        if (stretch.toLoop != nullptr) {
            join[1] = vertexOn(solid, face, stretch.toLoop, dir, line, stretch.to, tolerance);
            if (join[1] == nullptr) return kNoSeam + "a hole it runs to cannot be cut";
        }
        joins.push_back(join);
    }
    // What is joined so far is one loop, the first one's.
    const Stretch& begun = best.front();
    const Wire* sewn = begun.back || begun.fromLoop == nullptr ? begun.toLoop : begun.fromLoop;
    for (std::size_t k = 0; k < best.size(); ++k) {
        // From a loop, always: the first piece from a pole is laid from the hole to it.
        const bool turned = best[k].back || joins[k][0] == nullptr;
        Vertex* from = joins[k][turned ? 1 : 0];
        Vertex* to = joins[k][turned ? 0 : 1];
        const double w0 = turned ? best[k].to : best[k].from;
        const double w1 = w0 + (ends.up != turned ? 1.0 : -1.0) * best[k].length;
        if (to == nullptr) to = poleAt(w1);
        const std::size_t limit = 2 * solid.edges().size() + 1;
        HalfEdge* ha = leavingOn(face, sewn, from, limit);
        const Wire* next = turned ? best[k].fromLoop : best[k].toLoop;
        const bool toPole = next == nullptr;
        HalfEdge* hb = toPole ? nullptr : leavingOn(face, next, to, limit);
        if (ha == nullptr || (!toPole && hb == nullptr)) {
            return kNoSeam + "a loop it joins does not close";
        }
        const double least = tolerance.effective(std::max(from->tolerance, to->tolerance));
        // From one side of a seam the other way round to its other side is all round.
        const double other = periodOf(s, 1 - dir);
        const bool round = other > 0.0 && best[k].length > other / 2.0;
        if (!round && (from == to || (from->point - to->point).length() <= least)) {
            return kNoSeam + "two of its loops meet where its seam would run";
        }
        topo::TopologyID name = face.topoId.child("seam", dir);
        if (best.size() > 1) name = name.child("piece", static_cast<int>(k));
        if (std::string why =
                sewSeam(solid, face, dir, {line, line, w0, w1}, ha, hb, to, name, tolerance);
            !why.empty()) {
            return why;
        }
    }
    return {};
}

/// Gives @p face, whose @p loops wind round its surface along parameter @p dir only, a seam that
/// way, joining the two that wind, or the one that does to the pole or the apex it goes round.
std::string seamAlong(Solid& solid, Face& face, int dir, std::vector<Loop>& loops,
                      const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    const double period = periodOf(s, dir);
    std::vector<std::size_t> winding;
    for (std::size_t k = 0; k < loops.size(); ++k) {
        if (loops[k].winds[static_cast<std::size_t>(dir)] != 0.0) winding.push_back(k);
    }
    if (winding.empty()) return {};
    if (winding.size() > 2) {
        return kNoSeam + std::to_string(winding.size()) +
               " of its loops wind round it, and a seam joins two";
    }
    // a is the outer loop where it winds (u0 is its first vertex's), else the first that does.
    Loop& a = loops[winding[0]];
    FarEnd far;
    if (winding.size() == 2) far.loop = &loops[winding[1]];
    const double wa = a.winds[static_cast<std::size_t>(dir)];
    const double wb = far.loop != nullptr ? far.loop->winds[static_cast<std::size_t>(dir)] : -wa;
    if (std::fabs(wa) != 1.0 || std::fabs(wb) != 1.0) {
        return kNoSeam + "a loop winds round it more than once";
    }
    if (wa == wb) return kNoSeam + "its two loops wind round it the same way";
    // A loop along +u has the face above it, one along +v before it, seen against du x dv.
    const bool up = ((dir == 0) == (wa > 0.0)) != face.reversed;
    if (far.loop == nullptr) {
        const auto pole = topo::pointBeyond(s, dir == 0, up, a.chain.front().a, tolerance.linear);
        if (!pole) {
            return kNoSeam +
                   "one of its loops winds round it and no other does, so a seam has "
                   "nothing to join it to";
        }
        far.pole = *pole;
    }
    std::vector<const Loop*> joined{&a};
    if (far.loop != nullptr) joined.push_back(far.loop);
    std::vector<const Loop*> others;
    for (const Loop& loop : loops) {
        if (std::find(joined.begin(), joined.end(), &loop) == joined.end()) others.push_back(&loop);
    }
    const std::vector<double> lines =
        seamLines(coord(a.chain.front().a, dir), joined, others, dir, period);
    std::optional<std::pair<Crossing, FarEnd>> meeting;
    for (const double c : lines) {
        if (!clearOf(c, others, dir, period)) continue;
        const auto xa = crossingsOf(a, s, dir, c, period);
        if (xa.size() != 1) continue;
        if (far.loop != nullptr) {
            const auto xb = crossingsOf(*far.loop, s, dir, c, period);
            if (xb.size() != 1) continue;
            far.crossing = xb.front();
            // Not where the two loops touch, where any other will do; the two sides of a seam the
            // other way round are one place, and all round from one another.
            const auto one = meetingPlace(a, xa.front(), dir, tolerance);
            const auto two = meetingPlace(*far.loop, far.crossing, dir, tolerance);
            const HalfEdge& leaves = *a.ring[xa.front().index];
            const bool round = periodOf(s, 1 - dir) > 0.0 &&
                               (leaves.twin->face == &face || leaves.prev->twin->face == &face);
            if (!round && one && two && (*one - *two).length() <= kApart * tolerance.linear) {
                if (!meeting) meeting = std::make_pair(xa.front(), far);
                continue;
            }
        }
        // Nor along a curve that leaves the corner it starts from, where any other will do.
        if (runsAlong(a, xa.front(), s, dir, up) ||
            (far.loop != nullptr && runsAlong(*far.loop, far.crossing, s, dir, !up))) {
            if (!meeting) meeting = std::make_pair(xa.front(), far);
            continue;
        }
        return laySeam(solid, face, dir, period, a, xa.front(), far, tolerance);
    }
    if (meeting) {
        return laySeam(solid, face, dir, period, a, meeting->first, meeting->second, tolerance);
    }
    Ends ends;
    ends.first = &a;
    ends.second = far.loop;
    if (far.loop == nullptr) ends.high = far.pole;
    ends.up = up;
    return seamThrough(solid, face, dir, loops, ends, lines, tolerance);
}

/// A seam of @p face by itself: an edge along the surface's iso-curve where parameter @p dir is
/// @p line, from @p from to @p to of the other, between @p start and @p end, with the course of the
/// half-edge that runs forward where @p dir is @p atForward, and of the other at @p atBack. Null
/// where the surface has no exact curve there.
Edge* ownSeam(Solid& solid, Face& face, int dir, double line, double from, double to, Vertex* start,
              Vertex* end, double atForward, double atBack) {
    const auto curve = isoCurveOver(*face.exactSurface, dir, line, from, to);
    if (curve == nullptr) return nullptr;
    Edge* seam = solid.allocEdge();
    seam->topoId = face.topoId.child("seam", dir);
    seam->exactCurve = curve;
    seam->curveStart = from;
    seam->curveEnd = to;
    seam->curve = seamCarrier(*curve, from, to, start->point, end->point);
    HalfEdge* forward = solid.allocHalfEdge();
    HalfEdge* back = solid.allocHalfEdge();
    seam->halfEdge = forward;
    forward->origin = start;
    back->origin = end;
    forward->twin = back;
    back->twin = forward;
    forward->edge = back->edge = seam;
    forward->face = back->face = &face;
    forward->pcurve =
        std::make_shared<geo::Line2D>(isoPoint(dir, atForward, from), isoPoint(dir, atForward, to));
    back->pcurve =
        std::make_shared<geo::Line2D>(isoPoint(dir, atBack, to), isoPoint(dir, atBack, from));
    forward->pcurveEnd = back->pcurveEnd = 1.0;
    if (start->halfEdge == nullptr) start->halfEdge = forward;
    if (end->halfEdge == nullptr) end->halfEdge = back;
    return seam;
}

/// Gives @p face, the whole of a closed surface but for its holes, @p loops, the seams it has an
/// outer loop by: a sphere's (or a B-spline's between two poles) from pole to pole, a torus's (or
/// a B-spline's closed both ways) both ways round; each clear of the holes where a line is, else
/// from hole to hole.
std::string seamsRound(Solid& solid, Face& face, std::vector<Loop>& loops,
                       const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    std::vector<const Loop*> holes;
    holes.reserve(loops.size());
    for (const Loop& hole : loops) holes.push_back(&hole);
    const auto linesOf = [&](int dir) {
        const double first = dir == 0 ? s.uRange().min : s.vRange().min;
        return seamLines(first, {}, holes, dir, periodOf(s, dir));
    };
    // The first line along parameter dir that no hole touches.
    const auto clearLine = [&](int dir) -> std::optional<double> {
        for (const double c : linesOf(dir)) {
            if (clearOf(c, holes, dir, periodOf(s, dir))) return c;
        }
        return std::nullopt;
    };
    const auto vertexAt = [&](const Vec2& uv) {
        Vertex* v = solid.allocVertex();
        v->point = s.evaluate(uv.x, uv.y);
        return v;
    };
    const auto close = [&](const std::vector<HalfEdge*>& ring) {
        for (std::size_t k = 0; k < ring.size(); ++k) {
            ring[k]->next = ring[(k + 1) % ring.size()];
            ring[k]->next->prev = ring[k];
        }
        Wire* wire = solid.allocWire();
        wire->halfEdge = ring.front();
        return wire;
    };
    std::string noCurve = kNoSeam + "its surface gives no exact curve along a seam";
    const std::array<double, 2> periods{periodOf(s, 0), periodOf(s, 1)};

    if (periods[0] > 0.0 && periods[1] > 0.0) {
        // One seam round, which leaves a band between its two sides, and then the band's own.
        int dir = 1;
        std::optional<double> line = clearLine(1);
        if (!line) {
            line = clearLine(0);
            if (line) dir = 0;
        }
        if (line) {
            const geo::Interval range = dir == 0 ? s.vRange() : s.uRange();
            Vertex* v = vertexAt(isoPoint(dir, *line, range.min));
            const Edge* seam =
                ownSeam(solid, face, dir, *line, range.min, range.max, v, v, *line, *line);
            if (seam == nullptr) return noCurve;
            face.outerLoop = close({seam->halfEdge});
            face.innerLoops.push_back(close({seam->halfEdge->twin}));
        } else {
            std::string why = seamThrough(solid, face, 1, loops, {}, linesOf(1), tolerance);
            if (!why.empty()) return why;
        }
        auto band = loopsOf(solid, face, tolerance);
        if (!band) return kNoSeam + "a loop it joins does not close";
        return seamAlong(solid, face, 1 - dir, *band, tolerance);
    }

    const int dir = periods[0] > 0.0 ? 0 : 1;
    const geo::Interval across = dir == 0 ? s.vRange() : s.uRange();
    const auto poleAt = [&](double line, bool high) {
        return topo::pointBeyond(s, dir == 0, high,
                                 isoPoint(dir, line, 0.5 * (across.min + across.max)),
                                 tolerance.linear);
    };
    const auto line = clearLine(dir);
    const auto low = poleAt(line.value_or(0.0), false);
    const auto high = poleAt(line.value_or(0.0), true);
    if (!low || !high) return kNoSeam + "it has nothing round it, and does not close";
    if (!line) {
        Ends ends;
        ends.low = low;
        ends.high = high;
        return seamThrough(solid, face, dir, loops, ends, linesOf(dir), tolerance);
    }
    // Up the far side and down the near one has the face on its left seen against du x dv
    // where the line is one of u, and on its right where it is one of v.
    const bool farUp = (dir == 0) != face.reversed;
    const double far = *line + periods[static_cast<std::size_t>(dir)];
    const Edge* seam =
        ownSeam(solid, face, dir, *line, *low, *high, vertexAt(isoPoint(dir, *line, *low)),
                vertexAt(isoPoint(dir, *line, *high)), farUp ? far : *line, farUp ? *line : far);
    if (seam == nullptr) return noCurve;
    face.outerLoop = close({seam->halfEdge, seam->halfEdge->twin});
    return {};
}

/// Where a face is cut in two across: from one place on its loop to another.
struct Across {
    double line = 0.0;    ///< of the parameter the cut keeps
    bool closed = false;  ///< its two places are one, on a seam of the face the cut goes round from
    std::array<HalfEdge*, 2> leaving{};
    std::array<std::optional<Split>, 2> splits;
    std::array<double, 2> at{};  ///< the other parameter, at each
};

/// Works out the cut of @p face, whose outer loop is @p loop, along the line @p c of parameter
/// @p dir between where the loop crosses it at @p xs. Empty on success; else why it cannot go
/// there.
std::string planBetween(const Face& face, Loop& loop, int dir, double c,
                        const std::array<Crossing, 2>& xs, const math::ModelTolerance& tolerance,
                        Across& out) {
    out = Across{};
    out.line = c;
    const std::array<const HalfEdge*, 2> on{loop.ring[xs[0].index], loop.ring[xs[1].index]};
    if (on[0]->twin == on[1] && !xs[0].atOrigin && !xs[1].atOrigin) {
        // It leaves the face's own seam and comes back to it from the other side.
        out.closed = true;
        if (std::string why =
                placeCrossing(loop, xs[0], dir, tolerance, out.leaving[0], out.splits[0]);
            !why.empty()) {
            return why;
        }
        if (!out.splits[0]) {
            return kNoSeam + "the line across it that halves it meets an end of its seam";
        }
        for (std::size_t k = 0; k < 2; ++k) {
            out.at[k] = coord(loop.chain[xs[k].index * kChords].a, 1 - dir);
        }
        return {};
    }
    for (std::size_t k = 0; k < 2; ++k) {
        if (on[k]->twin->face == &face) {
            return kNoSeam + "the line across it that halves it runs along its seam";
        }
        if (std::string why =
                placeCrossing(loop, xs[k], dir, tolerance, out.leaving[k], out.splits[k]);
            !why.empty()) {
            return why;
        }
        out.at[k] = crossingAlong(loop, xs[k], dir, out.splits[k], out.leaving[k]);
    }
    // Each read through a reference: an element of an array of optionals is not one the
    // unchecked-optional-access check can tie a test to.
    const std::optional<Split>& first = out.splits[0];
    const std::optional<Split>& second = out.splits[1];
    if (first && second && first->h->edge == second->h->edge) {
        return kNoSeam + "the line across it that halves it meets one edge twice";
    }
    std::array<const Vertex*, 2> ends{};
    std::array<Vec3, 2> points;
    for (std::size_t k = 0; k < 2; ++k) {
        const std::optional<Split>& split = out.splits[k];
        ends[k] = split ? nullptr : out.leaving[k]->origin;
        points[k] = split ? split->point : ends[k]->point;
    }
    const double near = std::max(first ? first->vertexTolerance : ends[0]->tolerance,
                                 second ? second->vertexTolerance : ends[1]->tolerance);
    if ((points[0] - points[1]).length() <= tolerance.effective(near)) {
        return kNoSeam + "its two loops meet where it would be cut";
    }
    return {};
}

/// Where @p loop crosses the line @p c of parameter @p dir: this one line, and not its copies a
/// period away, which the loop may meet too.
std::vector<Crossing> crossingsAcross(const Loop& loop, const geo::Surface& s, int dir, double c,
                                      std::size_t enough = 2) {
    const std::pair<double, double> span = spanOf(loop, dir);
    return crossingsOf(loop, s, dir, c, 4.0 * (span.second - span.first), enough);
}

/// planBetween where the line @p c crosses @p loop twice, in and out.
std::string planAcross(const Face& face, Loop& loop, int dir, double c,
                       const math::ModelTolerance& tolerance, Across& out) {
    const std::vector<Crossing> xs = crossingsAcross(loop, *face.exactSurface, dir, c);
    if (xs.size() != 2) {
        return kNoSeam + "the line across it that halves it meets its loop " +
               (xs.size() < 2 ? "less" : "more") + " than twice";
    }
    return planBetween(face, loop, dir, c, {xs[0], xs[1]}, tolerance, out);
}

/// Works out the cut of @p face, whose outer loop is @p loop, along a part of one of @p lines of
/// parameter @p dir, where each meets the loop more often than twice, or a hole: of the stretches
/// inside the face, clear of its other loops @p holes, the one that leaves the wider piece the
/// narrowest. False where none leaves both narrower than the face.
bool planPartAcross(const Face& face, Loop& loop, std::vector<Loop*>& holes, int dir,
                    const std::vector<double>& lines, const math::ModelTolerance& tolerance,
                    Across& out) {
    const geo::Surface& s = *face.exactSurface;
    const double other = periodOf(s, 1 - dir);
    const std::pair<double, double> span = spanOf(loop, dir);
    double least = (1.0 - 1e-6) * (span.second - span.first);
    bool found = false;
    for (const double c : lines) {
        const std::vector<Crossing> xs = crossingsAcross(loop, s, dir, c, kMostMeetings);
        if (xs.size() % 2 != 0 || xs.size() > kMostMeetings ||
            !std::all_of(xs.begin(), xs.end(),
                         [&](const Crossing& x) { return passes(loop, x, dir); })) {
            continue;
        }
        std::vector<std::pair<double, Crossing>> along;
        for (const Crossing& x : xs) {
            HalfEdge* leaving = nullptr;
            std::optional<Split> split;
            if (!placeCrossing(loop, x, dir, tolerance, leaving, split).empty()) break;
            along.emplace_back(crossingAlong(loop, x, dir, split, leaving), x);
        }
        if (along.size() != xs.size()) continue;
        std::sort(along.begin(), along.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        std::vector<double> taken;
        bool placed = true;
        for (Loop* hole : holes) {
            const auto places = placesOn(*hole, s, dir, c, periodOf(s, dir), tolerance);
            placed = placed && places.has_value();
            if (!places) continue;
            for (const auto& at : *places) taken.push_back(at.first);
        }
        if (!placed) continue;
        for (std::size_t k = 0; k + 1 < along.size(); k += 2) {
            const auto& [from, a] = along[k];
            const auto& [to, b] = along[k + 1];
            const bool clear =
                std::none_of(taken.begin(), taken.end(), [from = from, to = to, other](double x) {
                    if (other > 0.0) x += std::ceil((from - x) / other) * other;
                    return x >= from && x <= to;
                });
            const auto [one, rest] = spansBetween(loop, dir, a, b);
            const double width = std::max(one.most - one.least, rest.most - rest.least);
            Across plan;
            if (!clear || !(width < least) ||
                !planBetween(face, loop, dir, c, {a, b}, tolerance, plan).empty()) {
                continue;
            }
            least = width;
            out = plan;
            found = true;
        }
    }
    return found;
}

/// Where a loop comes to a pole or an apex and leaves it again.
struct AtPole {
    std::size_t join = 0;  ///< the half-edge that leaves it, in its loop's ring
    int dir = 0;           ///< the parameter that runs along it
    Vec2 comes, leaves;    ///< where, as the loop's chain has it
};

/// Where @p loop comes to a pole or an apex of @p s.
std::vector<AtPole> polesOn(const Loop& loop, const geo::Surface& s) {
    std::vector<AtPole> found;
    const std::size_t n = loop.ring.size();
    const std::size_t perEdge = loop.chain.size() / n;
    for (std::size_t k = 0; k < n; ++k) {
        const std::size_t before = k == 0 ? n - 1 : k - 1;
        const Vec2 comes = loop.chain[(before + 1) * perEdge - 1].b;
        const Vec2 leaves = loop.chain[k * perEdge].a;
        for (const int dir : {0, 1}) {
            const double period = periodOf(s, dir);
            if (!(period > 0.0)) continue;
            const double allowance = loop.allowances[before];
            if (topo::runsAlongPoint(s, comes, comes + isoPoint(dir, period, 0.0), allowance) &&
                topo::runsAlongPoint(s, comes, leaves, allowance)) {
                found.push_back({k, dir, comes, leaves});
                break;
            }
        }
    }
    return found;
}

/// @p loop's chain again from its half-edge @p first, the way round @p sense says.
topo::LoopPolygon chainFrom(const Loop& loop, std::size_t first, const geo::Surface& s,
                            topo::LoopSense sense) {
    std::vector<const HalfEdge*> walk(loop.ring.begin(), loop.ring.end());
    std::vector<double> allowances = loop.allowances;
    const auto by = static_cast<std::ptrdiff_t>(first);
    std::rotate(walk.begin(), walk.begin() + by, walk.end());
    std::rotate(allowances.begin(), allowances.begin() + by, allowances.end());
    topo::LoopPolygon chain;
    topo::unwrapLoop(walk, topo::kLoopSamples, s, topo::uPeriod(s), topo::vPeriod(s), allowances,
                     chain, sense);
    return chain;
}

/// The loops of @p face as loopsOf() has them, the outer one, where it comes to a pole, the way
/// round that a face's must run there: in (u, v) nothing else says which way it turns at it.
std::optional<std::vector<Loop>> loopsAsTheyRun(const Solid& solid, const Face& face,
                                                const math::ModelTolerance& tolerance) {
    auto loops = loopsOf(solid, face, tolerance);
    if (!loops || face.outerLoop == nullptr) return loops;
    Loop& outer = loops->front();
    if (!polesOn(outer, *face.exactSurface).empty()) {
        outer.chain = chainFrom(outer, 0, *face.exactSurface, topo::loopSense(face, true));
    }
    return loops;
}

/// Whether @p loop's chain spans more than a period in parameter @p dir, as the validator has it:
/// by more than the loop's own joins are allowed.
bool spansMoreThanAPeriod(const Loop& loop, const geo::Surface& s, int dir) {
    const double period = periodOf(s, dir);
    if (!(period > 0.0) || loop.chain.empty()) return false;
    const double allowance = *std::max_element(loop.allowances.begin(), loop.allowances.end());
    return topo::spansPastPeriod(loop.chain, s, allowance, dir == 0 ? period : 0.0,
                                 dir == 0 ? 0.0 : period);
}

/// Whether @p loop, moved by some whole periods, lies in the region @p around goes round. Most of a
/// few points of it say so: a hole may touch the edge of the region it is in, or of the one beside.
bool liesIn(const Loop& loop, const Loop& around, const geo::Surface& s) {
    std::vector<Vec2> corners;
    for (std::size_t i = 0; i < around.chain.size(); ++i) {
        corners.push_back(around.chain[i].a);
        const Vec2& end = around.chain[i].b;
        const Vec2& next = around.chain[(i + 1) % around.chain.size()].a;
        if (end.x != next.x || end.y != next.y) corners.push_back(end);
    }
    // Every copy of a point within the region's span.
    const auto copies = [&](const Vec2& p, int dir) {
        const double period = periodOf(s, dir);
        const double x = coord(p, dir);
        if (!(period > 0.0)) return std::vector<double>{x};
        const auto [lo, hi] = spanOf(around, dir);
        std::vector<double> all;
        for (double c = x + std::ceil((lo - x) / period) * period; c <= hi; c += period) {
            all.push_back(c);
        }
        return all;
    };
    const auto isIn = [&](const Vec2& p) {
        const std::vector<double> all = copies(p, 1);
        for (const double u : copies(p, 0)) {
            if (std::any_of(all.begin(), all.end(), [&](double v) {
                    return math::classifyPoint(corners, {u, v}) == math::Containment::Inside;
                })) {
                return true;
            }
        }
        return false;
    };
    constexpr std::size_t kPoints = 5;
    std::size_t in = 0;
    for (std::size_t k = 0; k < kPoints; ++k) {
        in += isIn(loop.chain[k * loop.chain.size() / kPoints].a) ? 1 : 0;
    }
    return 2 * in > kPoints;
}

/// The name of a cut across @p face along parameter @p dir: `<face>/seam:<dir>`, or where the face
/// has a seam that goes by it, the next number of the same parity that none has.
topo::TopologyID cutNameOf(const Face& face, int dir) {
    std::vector<const Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    const auto isTaken = [&](const std::string& name) {
        for (const Wire* wire : wires) {
            const HalfEdge* h = wire->halfEdge;
            do {
                const std::string& tag = h->edge->topoId.tag();
                if (tag.compare(0, name.size(), name) == 0 &&
                    (tag.size() == name.size() || tag[name.size()] == '/')) {
                    return true;
                }
                h = h->next;
            } while (h != wire->halfEdge);
        }
        return false;
    };
    for (int k = dir;; k += 2) {
        topo::TopologyID name = face.topoId.child("seam", k);
        if (!isTaken(name.tag())) return name;
    }
}

/// Cuts @p face, whose loop spans more than a period in parameter @p dir (a band whose loops
/// wound round its surface both ways, seamed along u; a strip that runs on past where it
/// started), in two along an iso-curve of that parameter: the one that halves its span, or where
/// that will not do another that leaves each piece less than a period, as every face's region must
/// be. The cut is a new edge between the two (topo::euler::makeEdgeFace), on the surface's own
/// iso-curve, as a seam is; the pieces share the face's surfaces and sense, and are its pieces,
/// `<face>/piece:0` and `/piece:1`; the cut is named by cutNameOf(). Its holes go to the piece they
/// are in. Empty on success; else why.
std::string cutAcross(Solid& solid, Face& face, int dir, const math::ModelTolerance& tolerance) {
    const geo::Surface& s = *face.exactSurface;
    const double period = periodOf(s, dir);
    auto read = loopsAsTheyRun(solid, face, tolerance);
    if (!read) return kNoSeam + "its loop does not close with its seam";
    Loop& loop = read->front();
    std::vector<const Loop*> holes;
    for (std::size_t k = 1; k < read->size(); ++k) holes.push_back(&(*read)[k]);
    const std::pair<double, double> span = spanOf(loop, dir);
    // The lines that leave less than a period on each side, or, where it is longer than two, on
    // the near side: the middle one, and then the others from there out.
    const double low = std::max(span.first, span.second - period);
    const double high = std::min(span.second, span.first + period);
    const auto [from0, to0] =
        low <= high ? std::make_pair(low, high) : std::make_pair(span.first, span.first + period);
    Across cutAt;
    std::string why;
    std::vector<double> lines;
    for (std::size_t k = 0; k < kLines; ++k) {
        const std::size_t steps = (k + 1) / 2;
        const double off = static_cast<double>(steps) / static_cast<double>(kLines + 1);
        const double part = 0.5 + (k % 2 == 0 ? off : -off);
        const double c = from0 + (to0 - from0) * part;
        lines.push_back(c);
        std::string whyNot =
            clearOf(c, holes, dir, period)
                ? planAcross(face, loop, dir, c, tolerance, cutAt)
                : kNoSeam + "every line across it that halves it runs through a hole";
        if (whyNot.empty()) {
            why.clear();
            break;
        }
        if (k == 0) why = std::move(whyNot);
    }
    if (!why.empty()) {
        std::vector<Loop*> others;
        for (std::size_t k = 1; k < read->size(); ++k) others.push_back(&(*read)[k]);
        if (!planPartAcross(face, loop, others, dir, lines, tolerance, cutAt)) return why;
    }
    const double c = cutAt.line;
    std::array<HalfEdge*, 2>& leaving = cutAt.leaving;
    const std::array<double, 2>& at = cutAt.at;
    for (std::size_t k = 0; k < 2; ++k) {
        const std::optional<Split>& split = cutAt.splits[k];
        if (split) leaving[k] = applySplit(solid, *split);
    }
    // The other side of a seam leaves the place it is split at the other way.
    if (cutAt.closed) leaving[1] = leaving[0]->prev->twin;
    Vertex* va = leaving[0]->origin;
    Vertex* vb = leaving[1]->origin;

    // The cut's curve, the surface's own iso-curve all along it.
    double from = at[0];
    double to = at[1];
    const auto curve = isoCurveOver(s, dir, c, from, to);
    if (curve == nullptr) return kNoSeam + "its surface gives no exact curve across it";
    for (int k = 0; k <= 8; ++k) {
        const Vec2 uv = isoPoint(dir, c, at[0] + (at[1] - at[0]) * k / 8.0);
        const double w = from + (to - from) * k / 8.0;
        if (!((curve->evaluate(w) - s.evaluate(uv.x, uv.y)).length() <= tolerance.linear)) {
            return kNoSeam + "its surface gives no exact curve across it";
        }
    }

    // Its sides' pcurves, and its tolerance: how far their ends, sampled where the validator
    // samples them, and its curve's ends lie from the vertices it joins.
    const std::shared_ptr<const geo::Curve2D> along =
        std::make_shared<geo::Line2D>(isoPoint(dir, c, at[0]), isoPoint(dir, c, at[1]));
    const std::shared_ptr<const geo::Curve2D> back =
        std::make_shared<geo::Line2D>(isoPoint(dir, c, at[1]), isoPoint(dir, c, at[0]));
    double gap = std::max((curve->evaluate(from) - va->point).length(),
                          (curve->evaluate(to) - vb->point).length());
    for (const auto& [value, end] : {std::make_pair(at[0], va), std::make_pair(at[1], vb)}) {
        const Vec2 uv = isoPoint(dir, c, value);
        gap = std::max(gap, (s.evaluate(uv.x, uv.y) - end->point).length());
    }
    double near = std::max(va->tolerance, vb->tolerance);
    for (const HalfEdge* h : {leaving[0], leaving[0]->prev, leaving[1], leaving[1]->prev}) {
        near = std::max(near, h->edge->tolerance);
    }
    // As laySeam bounds its line's miss, and for the same reason: the miss becomes the cut's own
    // tolerance, no more than four times the largest already at its ends.
    if (!(gap <= 4.0 * tolerance.effective(near))) {
        return kNoSeam + "the line across it passes " + std::to_string(gap) +
               " from a vertex it joins";
    }

    // Cut: the face keeps the side from b's crossing round to a's, the new face the rest.
    const topo::TopologyID whole = face.topoId;
    const topo::TopologyID name = whole.isValid() ? cutNameOf(face, dir) : topo::TopologyID();
    const topo::MEFResult made = topo::euler::makeEdgeFace(solid, leaving[0], leaving[1]);
    Edge* cut = made.edge;
    Face* piece = made.newFace;
    cut->topoId = name;
    cut->exactCurve = curve;
    cut->curveStart = from;
    cut->curveEnd = to;
    cut->tolerance = gap > tolerance.linear ? gap : 0.0;
    cut->curve = seamCarrier(*curve, from, to, va->point, vb->point);
    HalfEdge* forward = cut->halfEdge;  // from a's crossing to b's, on the face
    forward->pcurve = along;
    forward->pcurveStart = 0.0;
    forward->pcurveEnd = 1.0;
    forward->twin->pcurve = back;
    forward->twin->pcurveStart = 0.0;
    forward->twin->pcurveEnd = 1.0;
    piece->exactSurface = face.exactSurface;
    piece->surface = face.surface;
    piece->analyticSurface = face.analyticSurface;
    piece->reversed = face.reversed;
    piece->alsoNamed = face.alsoNamed;
    if (whole.isValid()) {
        face.topoId = whole.child("piece", 0);
        piece->topoId = whole.child("piece", 1);
    }
    if (holes.empty()) return {};
    const auto rest = loopsAsTheyRun(solid, *piece, tolerance);
    if (!rest) return kNoSeam + "a piece of it does not close where it was cut";
    for (const Loop* hole : holes) {
        if (!liesIn(*hole, rest->front(), s)) continue;
        std::erase(face.innerLoops, hole->wire);
        piece->innerLoops.push_back(hole->wire);
        for (HalfEdge* h : hole->ring) h->face = piece;
    }
    return {};
}

/// Cuts @p face across (cutAcross) until no piece of it spans more than a period, either way.
/// Empty on success, or where it spans less; else why.
std::string cutToPeriods(Solid& solid, Face& face, const math::ModelTolerance& tolerance) {
    constexpr std::size_t kMostPieces = 64;  // each cut leaves pieces narrower than it had
    std::vector<Face*> pieces{&face};
    for (std::size_t cuts = 0; !pieces.empty();) {
        Face& piece = *pieces.back();
        const auto loops = loopsAsTheyRun(solid, piece, tolerance);
        if (!loops) return kNoSeam + "a piece of it does not close where it was cut";
        const geo::Surface& s = *piece.exactSurface;
        const bool wide = spansMoreThanAPeriod(loops->front(), s, 0);
        if (!wide && !spansMoreThanAPeriod(loops->front(), s, 1)) {
            pieces.pop_back();
            continue;
        }
        if (++cuts > kMostPieces) return kNoSeam + "it runs round its surface too many times";
        const std::size_t count = solid.faces().size();
        if (std::string why = cutAcross(solid, piece, wide ? 0 : 1, tolerance); !why.empty()) {
            return why;
        }
        pieces.push_back(&solid.faces()[count]);
    }
    return {};
}

/// Gives @p face, a band whose two loops each wind once round its surface both ways and
/// opposite ways (a helical band on a torus), a seam along u, which leaves its region over more
/// than a period in v, then cuts it in two across that (cutAcross).
std::string seamAndCut(Solid& solid, Face& face, std::vector<Loop>& loops,
                       const math::ModelTolerance& tolerance) {
    if (loops.size() == 1) {
        // No hole: a face cut off by one loop winding both ways (the final review's K l.105).
        return kNoSeam +
               "its one loop winds round it both ways, and only a band between two such loops, "
               "winding opposite ways, is seamed and cut in two";
    }
    if (loops.size() != 2) {
        return kNoSeam +
               "a band whose loops wind round it both ways is cut in two only where "
               "it has no hole";
    }
    const std::array<double, 2>& wa = loops[0].winds;
    const std::array<double, 2>& wb = loops[1].winds;
    if (std::fabs(wa[0]) != 1.0 || std::fabs(wa[1]) != 1.0 || wb[0] != -wa[0] || wb[1] != -wa[1]) {
        return kNoSeam + "its two loops do not each wind once round it both ways, opposite ways";
    }
    if (std::string why = seamAlong(solid, face, 0, loops, tolerance); !why.empty()) return why;
    return cutAcross(solid, face, 1, tolerance);
}

/// A hole of a face that comes to a pole its outer loop comes to.
struct HoleAtPole {
    std::vector<HalfEdge*> ring;  ///< from the half-edge that leaves the pole
    std::vector<Vec2> shifts;     ///< how far each one's pcurve is to be moved
    double along = 0.0;           ///< how far along the outer loop's run it is
};

/// Gives each fan of faces at a pole its own vertex: @p out are the half-edges that leave it,
/// @p corners the vertices they had, those of the holes joined there first. The fan of @p leaving,
/// which the outer loop left the pole by, is given its vertex last: where there are fans enough it
/// is the outer loop's own.
void giveCorners(Solid& solid, const std::vector<HalfEdge*>& out,
                 const std::vector<Vertex*>& corners, const HalfEdge* leaving) {
    std::vector<std::vector<HalfEdge*>> fans;
    std::unordered_set<const HalfEdge*> placed;
    for (HalfEdge* start : out) {
        if (placed.count(start) != 0) continue;
        std::vector<HalfEdge*> fan;
        for (HalfEdge* h = start; placed.insert(h).second; h = h->prev->twin) fan.push_back(h);
        fans.push_back(std::move(fan));
    }
    std::stable_partition(fans.begin(), fans.end(), [&](const std::vector<HalfEdge*>& fan) {
        return std::find(fan.begin(), fan.end(), leaving) == fan.end();
    });
    std::vector<Vertex*> own;
    double tolerance = 0.0;
    for (Vertex* v : corners) {
        tolerance = std::max(tolerance, v->tolerance);
        if (std::find(own.begin(), own.end(), v) == own.end()) own.push_back(v);
    }
    while (own.size() < fans.size()) {
        Vertex* v = solid.allocVertex();
        v->point = own.front()->point;
        v->topoId = own.front()->topoId;
        own.push_back(v);
    }
    for (std::size_t k = 0; k < own.size(); ++k) {
        own[k]->tolerance = tolerance;
        own[k]->alive = k < fans.size();
        if (k >= fans.size()) continue;
        own[k]->halfEdge = fans[k].front();
        for (HalfEdge* h : fans[k]) h->origin = own[k];
    }
}

/// Makes each hole of @p face that comes to a pole or an apex where the outer loop does part of
/// that loop: there the two are one point, and in (u, v) the hole stands on the outer loop's run
/// along the pole. Empty on success; else why.
std::string joinHolesAtPoles(Solid& solid, Face& face, const math::ModelTolerance& tolerance) {
    if (face.outerLoop == nullptr || face.innerLoops.empty()) return {};
    const geo::Surface& s = *face.exactSurface;
    const auto kind = s.kind();
    if (kind != geo::SurfaceKind::Sphere && kind != geo::SurfaceKind::Cone &&
        kind != geo::SurfaceKind::Nurbs) {
        return {};
    }
    auto loops = loopsOf(solid, face, tolerance);
    if (!loops) return {};
    Loop& outer = loops->front();
    const topo::LoopSense sense = topo::loopSense(face, true);
    outer.chain = chainFrom(outer, 0, s, sense);
    for (const AtPole& pole : polesOn(outer, s)) {
        const double period = periodOf(s, pole.dir);
        const double run = coord(pole.leaves - pole.comes, pole.dir);
        const double way = run < 0.0 ? -1.0 : 1.0;
        HalfEdge* leaving = outer.ring[pole.join];
        std::vector<HoleAtPole> holes;
        for (std::size_t l = 1; l < loops->size(); ++l) {
            const Loop& loop = (*loops)[l];
            for (const AtPole& at : polesOn(loop, s)) {
                const double allowance =
                    loop.allowances[at.join == 0 ? loop.ring.size() - 1 : at.join - 1];
                if (at.dir != pole.dir ||
                    !topo::runsAlongPoint(s, pole.comes, at.comes, allowance)) {
                    continue;
                }
                const topo::LoopPolygon chain =
                    chainFrom(loop, at.join, s, topo::loopSense(face, false));
                const double from = coord(chain.front().a, pole.dir);
                const double wide = (coord(chain.back().b, pole.dir) - from) * way;
                double along = std::fmod((from - coord(pole.comes, pole.dir)) * way, period);
                if (along < 0.0) along += period;
                if (!(wide >= 0.0 && along + wide <= std::fabs(run))) continue;
                HoleAtPole hole;
                hole.along = along;
                hole.ring = loop.ring;
                std::rotate(hole.ring.begin(),
                            hole.ring.begin() + static_cast<std::ptrdiff_t>(at.join),
                            hole.ring.end());
                const double move =
                    std::round((coord(pole.comes, pole.dir) + along * way - from) / period);
                const std::size_t perEdge = chain.size() / hole.ring.size();
                for (std::size_t k = 0; k < hole.ring.size(); ++k) {
                    hole.shifts.push_back(chain[k * perEdge].shift +
                                          isoPoint(pole.dir, move * period, 0.0));
                }
                holes.push_back(std::move(hole));
                break;
            }
        }
        std::sort(holes.begin(), holes.end(),
                  [](const HoleAtPole& a, const HoleAtPole& b) { return a.along < b.along; });
        if (holes.empty()) continue;
        // All of it in one window, so that nothing about it has to be told again.
        std::vector<std::pair<HalfEdge*, Vec2>> moves;
        const std::size_t perEdge = outer.chain.size() / outer.ring.size();
        for (std::size_t k = 0; k < outer.ring.size(); ++k) {
            moves.emplace_back(outer.ring[k], outer.chain[k * perEdge].shift);
        }
        for (const HoleAtPole& hole : holes) {
            for (std::size_t k = 0; k < hole.ring.size(); ++k) {
                moves.emplace_back(hole.ring[k], hole.shifts[k]);
            }
        }
        for (const auto& [h, by] : moves) {
            if (by.x == 0.0 && by.y == 0.0) continue;
            auto moved = geo::shiftedPcurve(*h->pcurve, by);
            if (moved == nullptr) return kNoSeam + "a hole at its pole could not be laid there";
            h->pcurve = std::move(moved);
        }
        std::vector<Vertex*> corners;
        corners.reserve(holes.size() + 1);
        for (const HoleAtPole& hole : holes) corners.push_back(hole.ring.front()->origin);
        corners.push_back(leaving->origin);
        std::vector<HalfEdge*> out;  // every half-edge that leaves the pole
        for (const topo::Edge& e : solid.edges()) {
            if (!e.alive) continue;
            for (HalfEdge* h : {e.halfEdge, e.halfEdge->twin}) {
                if (std::find(corners.begin(), corners.end(), h->origin) != corners.end()) {
                    out.push_back(h);
                }
            }
        }
        for (const HoleAtPole& hole : holes) {
            HalfEdge* last = hole.ring.back();
            HalfEdge* first = hole.ring.front();
            first->prev = leaving->prev;
            leaving->prev->next = first;
            last->next = leaving;
            leaving->prev = last;
            const auto its = [&](const Wire* w) {
                return std::find(hole.ring.begin(), hole.ring.end(), w->halfEdge) !=
                       hole.ring.end();
            };
            face.innerLoops.erase(
                std::remove_if(face.innerLoops.begin(), face.innerLoops.end(), its),
                face.innerLoops.end());
        }
        giveCorners(solid, out, corners, leaving);
        // The other pole's holes are looked for in the loops as they are now.
        return joinHolesAtPoles(solid, face, tolerance);
    }
    return {};
}

/// insertSeams for @p face, but for the holes that touch a pole.
std::string layItsSeams(Solid& solid, Face& face, const math::ModelTolerance& tolerance) {
    if (!face.alive || !face.exactSurface) return {};
    const geo::Surface& s = *face.exactSurface;
    if (!(topo::uPeriod(s) > 0.0) && !(topo::vPeriod(s) > 0.0)) return {};
    if (hasSeam(solid, face)) return {};
    try {
        auto loops = loopsOf(solid, face, tolerance);
        if (!loops) return {};
        // The way its loops wind round, if any: each the one way (a band, seamed that way), or
        // each both ways (a helical band on a torus, seamed along u and cut in two along v).
        int dir = -1;
        bool both = false;
        for (const Loop& loop : *loops) {
            const bool u = loop.winds[0] != 0.0;
            const bool v = loop.winds[1] != 0.0;
            if (!u && !v) continue;
            const int way = u && v ? 2 : (u ? 0 : 1);
            if (dir >= 0 && dir != way) {
                return "its loops wind round the surface different ways, which no seam this "
                       "stage lays can open";
            }
            dir = way;
            both = way == 2;
        }
        if (face.outerLoop == nullptr) {
            if (dir >= 0) return kNoSeam + "a loop winds round it, and it has no outer loop";
            if (std::string why = seamsRound(solid, face, *loops, tolerance); !why.empty()) {
                return why;
            }
            return cutToPeriods(solid, face, tolerance);
        }
        if (dir < 0) return cutToPeriods(solid, face, tolerance);
        if (both) return seamAndCut(solid, face, *loops, tolerance);
        if (std::string why = seamAlong(solid, face, dir, *loops, tolerance); !why.empty()) {
            return why;
        }
        return cutToPeriods(solid, face, tolerance);
    } catch (const std::exception& e) {
        return kNoSeam + e.what();
    }
}

}  // namespace

std::string insertSeams(Solid& solid, Face& face, const math::ModelTolerance& tolerance) {
    if (!face.alive || !face.exactSurface) return {};
    const std::size_t before = solid.faces().size();
    if (std::string why = layItsSeams(solid, face, tolerance); !why.empty()) return why;
    try {
        std::string why = joinHolesAtPoles(solid, face, tolerance);
        // A face that had to be cut across has pieces, at the end.
        for (std::size_t f = before; why.empty() && f < solid.faces().size(); ++f) {
            why = joinHolesAtPoles(solid, solid.faces()[f], tolerance);
        }
        return why;
    } catch (const std::exception& e) {
        return kNoSeam + e.what();
    }
}

std::string insertSeams(Solid& solid, const math::ModelTolerance& tolerance) {
    // By index: a band cut in two adds a face, and a deque's iterators do not outlive that.
    for (std::size_t k = 0; k < solid.faces().size(); ++k) {
        if (std::string why = insertSeams(solid, solid.faces()[k], tolerance); !why.empty()) {
            return why;
        }
    }
    return {};
}

std::vector<Face*> turnBackwardRims(Solid& solid, const math::ModelTolerance& tolerance) {
    // The rims, and what each face's loops say of them.
    std::vector<Edge*> rims;
    std::unordered_map<const HalfEdge*, std::size_t> rimAt;
    for (Edge& e : solid.edges()) {
        if (!isRim(e)) continue;
        rimAt[e.halfEdge] = rimAt[e.halfEdge->twin] = rims.size();
        rims.push_back(&e);
    }
    if (rims.empty()) return {};
    const auto rimOf = [&rimAt](const Loop& loop) {
        if (loop.ring.size() != 1) return kNotARim;
        const auto it = rimAt.find(loop.ring.front());
        return it == rimAt.end() ? kNotARim : it->second;
    };
    std::vector<Tie> ties;
    std::unordered_set<const Face*> seen;
    for (const Edge* e : rims) {
        for (const Face* f : {e->halfEdge->face, e->halfEdge->twin->face}) {
            if (seen.insert(f).second) tiesOf(solid, *f, tolerance, rimOf, ties);
        }
    }

    // Each rim tied to others, and each held to a loop taken as written: whether it is turned.
    struct Link {
        std::size_t to = 0;
        bool differ = false;
    };
    std::vector<std::vector<Link>> links(rims.size());
    std::vector<std::vector<bool>> held(rims.size());  // turned exactly where true
    for (const Tie& t : ties) {
        if (t.a == kNotARim && t.b == kNotARim) continue;  // nothing to turn: insertSeams says
        if (t.a == kNotARim || t.b == kNotARim) {
            held[t.a == kNotARim ? t.b : t.a].push_back(t.differ);
        } else {
            links[t.a].push_back({t.b, t.differ});
            links[t.b].push_back({t.a, t.differ});
        }
    }

    // Each set of rims tied together, turned as its ties say: one way round where a rim is held,
    // else the fewer turns; none where its ties cannot all hold, or as many could turn either way.
    std::vector<int> turn(rims.size(), -1);
    std::vector<Face*> turned;
    std::unordered_set<Face*> listed;
    for (std::size_t first = 0; first < rims.size(); ++first) {
        if (turn[first] >= 0) continue;
        std::vector<std::size_t> group{first};
        turn[first] = 0;
        bool holds = true;
        for (std::size_t i = 0; i < group.size(); ++i) {
            const std::size_t r = group[i];
            for (const Link& l : links[r]) {
                const int want = turn[r] ^ (l.differ ? 1 : 0);
                if (turn[l.to] < 0) {
                    turn[l.to] = want;
                    group.push_back(l.to);
                } else if (turn[l.to] != want) {
                    holds = false;
                }
            }
        }
        // Flipping every rim of the group satisfies the same ties: which of the two is decided by
        // the rims held as written, else by the fewer turns (-1 until one is).
        int flip = -1;
        std::size_t turns = 0;
        for (const std::size_t r : group) {
            turns += static_cast<std::size_t>(turn[r]);
            for (const bool h : held[r]) {
                const int want = turn[r] ^ (h ? 1 : 0);
                if (flip >= 0 && flip != want) holds = false;
                flip = want;
            }
        }
        if (!holds) continue;
        if (flip < 0) {
            if (2 * turns == group.size()) continue;  // as many either way: which cannot be told
            flip = 2 * turns > group.size() ? 1 : 0;
        }
        for (const std::size_t r : group) {
            if ((turn[r] ^ flip) == 0) continue;
            turnRim(*rims[r]);
            for (Face* f : {rims[r]->halfEdge->face, rims[r]->halfEdge->twin->face}) {
                if (listed.insert(f).second) turned.push_back(f);
            }
        }
    }
    return turned;
}

}  // namespace hz::model
