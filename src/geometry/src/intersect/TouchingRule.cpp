// The one touching rule of the intersection library (exact kernel, stage 4), over the separation
// along a curve: what curve/surface and curve/curve intersection, on their closed forms and their
// general paths, all decide a crossing, a touching and an overlap by. See TouchingRule.h.

#include "TouchingRule.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace hz::geo::intersect::detail {

namespace {

using math::Vec3;

/// The general path's runs that lie along the surface (Ruling 20). A run of shallow nodes is a
/// touching (or a crossing) when the separation dips into the band of the tolerance and leaves it
/// again, and an overlap when the curve follows the surface. Over the stretch where the curve is
/// in the band, with side * separation running from its least up to the tolerance at the band's
/// edges (its depth the difference):
/// - The plateau: where side * separation is within a 64th of the depth of its least. A dip of
///   the second order (a tangency) spends an eighth of the stretch there, one of the fourth order
///   about 0.35 of it (64^(-1/4)); a curve that lies on the surface, nearly all of it. More than
///   0.55 of it is an overlap.
constexpr double kPlateauDepth = 1.0 / 64.0;
/// The share is 64^(-1/m) for a contact of order m: 1/8 for order 2, 0.35 for 4, exactly 0.5 for
/// 6 and about 0.59 for 8. A contact of finite order is a point, so the bound lies strictly
/// between orders 6 and 8 (Ruling 22): 0.5 itself would flip order 6 with the offset.
constexpr double kPlateauShare = 0.55;
/// - The wiggles: a dip turns once (down to its extremum and up again), a crossing not at all; a
///   curve that follows the surface within the tolerance turns as often as it wiggles. Three turns
///   or more, each beyond the rounding of the separation, is an overlap.
constexpr int kWiggleTurns = 3;
/// A distance without a side (curves in no common plane) folds each crossing of a dip into a turn:
/// a dip through the other curve and back turns three times (down to the first crossing, up to
/// the dip's bottom, down to the second), so a run of it wiggles at two turns more.
constexpr int kFoldedTurns = 2;
/// A run that comes no deeper into the band than this fraction of the tolerance is a touching at
/// the band's edge for the plateau: its depth is too small to tell a plateau by.
constexpr double kFlatHeadroom = 1.0 / 16.0;
/// A run no longer than this many tolerances is a point, whatever the separation does over it: a
/// curve that crosses at 15 degrees is in the band as long.
constexpr double kLeastOverlap = 8.0;
/// Samples of the separation over a run's stretch in the band, for its plateau and its wiggles.
constexpr int kRunSamples = 129;
/// The closed forms' touching point is a critical point of the implicit equation's polynomial,
/// F = g * separation for a smooth positive g, which is not quite one of the separation where its
/// second derivative is small (a line along a torus's top tilted by 1e-6 puts them 5e-7 apart;
/// for a plane, a sphere and a cylinder the two coincide). It is polished to the separation's
/// own by a secant on the separation's slope along the curve, where that slope (a unit tangent on
/// a unit normal) is above this rounding there.
constexpr double kSlopeRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// The secant's second point, relative to 1 + |t|, and its most rounds.
constexpr double kSecantStart = 1e-7;
constexpr int kPolishRounds = 20;
/// Beside a closed form's node that reads this part of the tolerance or more, and not past it, the
/// separation may peak past it.
constexpr double kNearlyPast = 0.5;
/// Whether a touching's extremum can be placed (Ruling 21: one decision, both paths'). The root
/// of the separation's slope is uncertain by the slope's rounding over its derivative (the
/// separation's second derivative): placed where that, in space, is within this fraction of the
/// tolerance. At a contact of the fourth order or more the second derivative vanishes and the
/// separation is level to rounding over a stretch (a line along a torus's top tilted by 1e-8 has
/// it at 0.027 of the tolerance): no point of it is the extremum, and the touching is met at the
/// centre of its stretch in the band.
constexpr double kExtremumResolution = 1e-2;
/// The second derivative is a central difference of the slope this far either side (relative to
/// 1 + |t|).
constexpr double kCurvatureStep = 1e-6;
/// The rounding of a separation, in units of the larger coordinate of the point it is measured
/// at: a few units in the last place of each of the sums it is made of. Critical points whose
/// separations are within it of each other cannot be told apart.
constexpr double kSeparationRounding = 64.0 * std::numeric_limits<double>::epsilon();

/// Samples, then rounds of golden section, with which a probe looks for the separation leaving
/// the tolerance between two neighbouring nodes within it.
constexpr int kProbeSamples = 3;
constexpr int kProbeRounds = 40;
/// Where the separation has no side, a distance within this fraction of the tolerance is a
/// meeting: the curves pass through each other there. At a crossing at the small angle theta of a
/// dip through and back, the slope's sign is read only where the points' difference outgrows its
/// rounding by 1 / theta (4e-13 for theta = 4e-4 at a size of 5); a thousandth of the tolerance,
/// the offset below which two curves are taken to lie in one plane (kCoplanar).
constexpr double kMeeting = 1e-3;
/// Samples that confirm a polynomial that came out as rounding really is a curve on its surface.
constexpr int kConfirmSamples = 33;
/// Chords along which the length of an overlap's stretch at a closed turn's seam is measured
/// (overlapAcrossSeam), as an overlap's pieces' are (CurveCurve.cpp's kEndChecks).
constexpr int kSeamChords = 8;
/// Where the separation has no side, the even pieces of a run's stretch in the band at whose ends
/// its meetings are looked for (meetingsIn): each place the distance is least among them refined
/// by golden section. A dip through and back at a small angle meets twice a third of its stretch
/// apart or more.
constexpr int kMeetingSamples = 32;

/// The least of @p f over [a, b], by golden section (to where the bracket cannot shrink): the
/// middle of the last bracket.
template <class F>
double leastByGoldenSection(F&& f, double a, double b) {
    const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
    double lo = a;
    double hi = b;
    double x1 = hi - golden * (hi - lo);
    double x2 = lo + golden * (hi - lo);
    double f1 = f(x1);
    double f2 = f(x2);
    for (int k = 0; k < kBisectionRounds && x2 > x1; ++k) {
        if (f1 <= f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - golden * (hi - lo);
            f1 = f(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + golden * (hi - lo);
            f2 = f(x2);
        }
    }
    return 0.5 * (lo + hi);
}

}  // namespace

void addProblem(std::string& problem, const std::string& what) {
    constexpr std::size_t kMost = 3;
    const std::string between = "; ";
    const std::string more = "and more";
    if (problem.empty()) {
        problem = what;
        return;
    }
    if ((between + problem + between).find(between + what + between) != std::string::npos) return;
    std::size_t said = 1;
    for (std::size_t at = problem.find(between); at != std::string::npos;
         at = problem.find(between, at + between.size())) {
        ++said;
    }
    if (said < kMost) {
        problem += between + what;
    } else if (problem.find(more) == std::string::npos) {
        problem += between + more;
    }
}

TouchingRule::TouchingRule(const Curve3& c, Interval range, const math::ModelTolerance& tol,
                           std::string& problem)
    : c_(c), t0_(range.min), t1_(range.max), tol_(tol), problem_(problem) {}

bool TouchingRule::fail(const std::string& why) {
    addProblem(problem_, why);
    return false;
}

bool TouchingRule::validateRange() {
    if (!(tol_.linear > 0.0) || !std::isfinite(tol_.linear)) {
        return fail("the tolerance is not positive and finite");
    }
    if (!std::isfinite(t0_) || !std::isfinite(t1_)) return fail("the curve's range is not finite");
    if (t1_ < t0_) return fail("the curve's range is empty");
    if (c_.periodic()) {
        const Interval natural = c_.range();
        if (t1_ - t0_ > (natural.max - natural.min) * (1.0 + kPeriodSlack)) {
            return fail("the curve's range is wider than its period");
        }
    }
    return true;
}

// --- Classifier: the touching rule -----------------------------------------------------------

double TouchingRule::crossing(double a, double b, double va) const {
    // The bracket is narrowed to two parameters side by side, where bisection alone would end, but
    // by the secant through its ends' values (Illinois's rule: an end that stays twice counts for
    // half its value, so that it moves too), each step kept clear of the ends by a few roundings,
    // so that one from an end on the root passes it. One round in three halves: that bounds the
    // work where the secant does badly.
    constexpr int kHalvingEvery = 3;
    constexpr double kClearOfEnd = 4.0 * std::numeric_limits<double>::epsilon();
    struct End {
        double t = 0.0;
        double value = 0.0;
        double weight = 1.0;
    };
    End lo{a, sd(a)};
    End hi{b, sd(b)};
    const bool lowNegative = va < 0.0;  // va may be the side alone
    int stayed = 0;                     // the end that stayed last: 1 for hi, -1 for lo
    for (int i = 1; i <= kHalvingEvery * kBisectionRounds; ++i) {
        const double mid = 0.5 * (lo.t + hi.t);
        if (mid <= lo.t || mid >= hi.t) break;
        double t = mid;
        const double clear = kClearOfEnd * std::max(std::abs(lo.t), std::abs(hi.t));
        if (i % kHalvingEvery != 0 && hi.t - lo.t > 2.0 * clear) {
            const double low = lo.value * lo.weight;
            const double secant = lo.t + (hi.t - lo.t) * (low / (low - hi.value * hi.weight));
            if (secant >= lo.t && secant <= hi.t) {
                t = std::clamp(secant, lo.t + clear, hi.t - clear);
            }
        }
        const double v = sd(t);
        if (v == 0.0) return t;
        const bool low = (v < 0.0) == lowNegative;
        End& moves = low ? lo : hi;
        End& stays = low ? hi : lo;
        const int side = low ? 1 : -1;
        if (stayed == side) stays.weight *= 0.5;
        stayed = side;
        moves = {t, v, 1.0};
    }
    return std::abs(lo.value) <= std::abs(hi.value) ? lo.t : hi.t;
}

double TouchingRule::bandEdge(double deep, double shallow, double* outside) const {
    // |separation| <= tol at `shallow`, above it at `deep`: the last place inside the band.
    for (int i = 0; i < kBisectionRounds; ++i) {
        const double mid = 0.5 * (deep + shallow);
        if (mid <= std::min(deep, shallow) || mid >= std::max(deep, shallow)) break;
        if (std::abs(sd(mid)) <= tol_.linear) {
            shallow = mid;
        } else {
            deep = mid;
        }
    }
    if (outside != nullptr) *outside = deep;
    return shallow;
}

bool TouchingRule::flatStretch(double before, double first, double last, double after, double& a,
                               double& b, double& worst) const {
    // The band's edges about the run: where the curve enters it (or the range's start, for a run
    // the range starts in) and where it leaves it; the side it is on outside, where it leaves.
    double outA = before;
    double outB = after;
    a = before < first ? bandEdge(before, first, &outA) : first;
    b = after > last ? bandEdge(after, last, &outB) : last;
    if (!(b > a)) return false;
    double side = 1.0;
    if (before < first) {
        side = sd(outA) < 0.0 ? -1.0 : 1.0;
    } else if (after > last) {
        side = sd(outB) < 0.0 ? -1.0 : 1.0;
    }
    std::vector<double> along(kRunSamples);
    double least = std::numeric_limits<double>::infinity();
    double scale = 1.0;
    double length = 0.0;
    Vec3 from;
    worst = 0.0;
    for (int i = 0; i < kRunSamples; ++i) {
        // The last is the band's edge itself: a hair past it may be outside.
        const double t = i + 1 == kRunSamples ? b : a + (b - a) * i / (kRunSamples - 1);
        const double v = sd(t);
        if (!std::isfinite(v)) return false;
        along[static_cast<std::size_t>(i)] = side * v;
        least = std::min(least, side * v);
        worst = std::max(worst, std::abs(v));
        const Vec3 p = c_.evaluate(t);
        scale = std::max({scale, 1.0 + std::abs(p.x), 1.0 + std::abs(p.y), 1.0 + std::abs(p.z)});
        if (i > 0) length += (p - from).length();
        from = p;
    }
    if (worst > tol_.linear || length <= kLeastOverlap * tol_.linear) return false;
    // The plateau.
    const double depth = tol_.linear - least;
    if (depth >= kFlatHeadroom * tol_.linear) {
        int level = 0;
        for (const double x : along) {
            if (x <= least + kPlateauDepth * depth) ++level;
        }
        if (level > kPlateauShare * kRunSamples) return true;
    }
    // The wiggles: turns of the sampled separation, each by more than its rounding.
    const double rounding = kSeparationRounding * scale;
    int turns = 0;
    int heading = 0;  // +1 rising, -1 falling, 0 not yet moved
    double extreme = along.front();
    for (std::size_t i = 1; i < along.size(); ++i) {
        const double x = along[i];
        if (heading == 0) {
            if (x > extreme + rounding) heading = 1;
            if (x < extreme - rounding) heading = -1;
            if (heading != 0) extreme = x;
        } else if (heading > 0) {
            if (x > extreme) {
                extreme = x;
            } else if (x < extreme - rounding) {
                ++turns;
                heading = -1;
                extreme = x;
            }
        } else {
            if (x < extreme) {
                extreme = x;
            } else if (x > extreme + rounding) {
                ++turns;
                heading = 1;
                extreme = x;
            }
        }
    }
    return turns >= kWiggleTurns + (unsignedSeparation() ? kFoldedTurns : 0);
}

void TouchingRule::classify(const std::vector<Node>& nodes, bool general) {
    const std::size_t n = nodes.size();
    for (const Node& node : nodes) {
        if (!std::isfinite(node.value)) {
            addProblem(problem_, "a distance is not finite");
            return;
        }
    }
    // The curve stays within the tolerance of the surface all along: it lies on it.
    const std::vector<char> band = inBand(nodes);
    bool allShallow = true;
    double worst = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        allShallow = allShallow && band[i] != 0;
        worst = std::max(worst, std::abs(nodes[i].value));
    }
    if (allShallow && n > 1) {
        overlap(t0_, t1_, worst);
        return;
    }
    std::vector<Raw> found;
    if (unsignedSeparation()) {
        unsignedRuns(nodes, band, general, found);
    } else if (general) {
        generalRuns(nodes, band, found);
    } else {
        closedRuns(nodes, band, found);
    }
    std::stable_sort(found.begin(), found.end(),
                     [](const Raw& l, const Raw& r) { return l.t < r.t; });
    for (const Raw& r : found) addPoint(r);
}

bool TouchingRule::probe(double a, double b, Node& deep) const {
    if (!(b - a > kNodeMerge * (1.0 + std::abs(a)))) return false;
    const auto deepAt = [&](double t) {
        deep.t = t;
        deep.value = sd(t);
        deep.critical = false;
        deep.crossing = false;
        return true;
    };
    double best = -1.0;
    int bestK = 0;
    for (int k = 1; k <= kProbeSamples; ++k) {
        const double t = a + (b - a) * k / (kProbeSamples + 1);
        const double v = sd(t);
        if (!std::isfinite(v)) return false;
        if (std::abs(v) > tol_.linear) return deepAt(t);
        if (std::abs(v) > best) {
            best = std::abs(v);
            bestK = k;
        }
    }
    // Golden section for the largest |separation| in the bracket about the best sample.
    const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
    double lo = a + (b - a) * (bestK - 1) / (kProbeSamples + 1);
    double hi = a + (b - a) * (bestK + 1) / (kProbeSamples + 1);
    double x1 = hi - golden * (hi - lo);
    double x2 = lo + golden * (hi - lo);
    double f1 = std::abs(sd(x1));
    double f2 = std::abs(sd(x2));
    for (int k = 0; k < kProbeRounds; ++k) {
        if (!std::isfinite(f1) || !std::isfinite(f2)) return false;
        if (f1 > tol_.linear) return deepAt(x1);
        if (f2 > tol_.linear) return deepAt(x2);
        if (!(x2 > x1)) break;
        if (f1 >= f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - golden * (hi - lo);
            f1 = std::abs(sd(x1));
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + golden * (hi - lo);
            f2 = std::abs(sd(x2));
        }
    }
    return false;
}

void TouchingRule::confirmLying(const std::string& lost) {
    double worst = 0.0;
    for (int i = 0; i < kConfirmSamples; ++i) {
        const double t = t0_ + (t1_ - t0_) * i / (kConfirmSamples - 1);
        const double v = sd(t);
        if (!std::isfinite(v)) {
            addProblem(problem_, "a distance is not finite");
            return;
        }
        worst = std::max(worst, std::abs(v));
    }
    if (worst > tol_.linear) {
        addProblem(problem_, lost);
        return;
    }
    overlap(t0_, t1_, worst);
}

double TouchingRule::extremumOf(const std::vector<Node>& nodes, std::size_t from, std::size_t to,
                                double side, Among among) const {
    // The least side * separation, and the nodes within the rounding of it.
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t k = from; k < to; ++k) {
        if (!counted(nodes[k], among)) continue;
        least = std::min(least, side * nodes[k].value);
    }
    double first = std::numeric_limits<double>::infinity();
    double last = -first;
    for (std::size_t k = from; k < to; ++k) {
        if (!counted(nodes[k], among)) continue;
        if (side * nodes[k].value <= least + separationRounding(nodes[k].t)) {
            first = std::min(first, nodes[k].t);
            last = std::max(last, nodes[k].t);
        }
    }
    return 0.5 * (first + last);
}

bool TouchingRule::placeable(double t) const {
    const double h = kCurvatureStep * (1.0 + std::abs(t));
    const double second = (slope(t + h) - slope(t - h)) / (2.0 * h);
    const double speed = c_.derivatives(t).d1.length();
    if (!std::isfinite(second) || !(std::abs(second) > 0.0) || !std::isfinite(speed)) return false;
    return (kSlopeRounding + slopeNoise(t)) / std::abs(second) * speed <=
           kExtremumResolution * tol_.linear;
}

double TouchingRule::touchingAt(const std::vector<Node>& nodes, std::size_t a, std::size_t b,
                                double side, Among among, double inA, double inB) const {
    const double t = polished(extremumOf(nodes, a + 1, b, side, among), inA, inB);
    return placeable(t) ? t : bandCentre(inA, inB);
}

double TouchingRule::polished(double t, double lo, double hi) const {
    // A secant on the slope from t, held to [lo, hi]; taken only where the slope at t is above its
    // rounding and the secant at least halves it. (At a cone's apex the separation has a corner,
    // and its slope no zero: the secant would find the separation's next peak, however far off.)
    const double f0 = slope(t);
    if (!std::isfinite(f0) || std::abs(f0) <= kSlopeRounding) return t;
    double a = t;
    double fa = f0;
    double b = t + kSecantStart * (1.0 + std::abs(t)) * (f0 > 0.0 ? -1.0 : 1.0);
    double fb = slope(b);
    for (int i = 0; i < kPolishRounds && std::isfinite(fb) && fb != fa; ++i) {
        const double next = std::clamp(b - fb * (b - a) / (fb - fa), lo, hi);
        a = b;
        fa = fb;
        b = next;
        fb = slope(b);
        if (!std::isfinite(fb) || std::abs(fb) <= kSlopeRounding || b == a) break;
    }
    return std::isfinite(fb) && std::abs(fb) <= 0.5 * std::abs(f0) && b > lo && b < hi ? b : t;
}

void TouchingRule::addPeaks(std::vector<Node>& nodes) const {
    const auto nearlyPast = [&](const Node& n) {
        const double off = std::abs(n.value);
        return off <= tol_.linear && off >= kNearlyPast * tol_.linear;
    };
    std::vector<Node> out;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        out.push_back(nodes[i]);
        if (i + 1 == nodes.size()) break;
        const Node& a = nodes[i];
        const Node& b = nodes[i + 1];
        const bool first = nearlyPast(a);
        if (!first && !nearlyPast(b)) continue;
        const double side = (first ? a : b).value < 0.0 ? -1.0 : 1.0;
        // It rises from the one and falls to the other: the peak is where the slope passes zero.
        if (!(side * slope(a.t) > 0.0) || !(side * slope(b.t) < 0.0)) continue;
        double lo = a.t;
        double hi = b.t;
        for (int k = 0; k < kBisectionRounds; ++k) {
            const double mid = 0.5 * (lo + hi);
            if (mid <= lo || mid >= hi) break;
            (side * slope(mid) > 0.0 ? lo : hi) = mid;
        }
        const Node peak{lo, sd(lo)};
        if (side * peak.value > tol_.linear) out.push_back(peak);
    }
    nodes = std::move(out);
}

void TouchingRule::closedRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                              std::vector<Raw>& found) {
    const std::size_t n = nodes.size();
    const auto value = [&](std::size_t i) { return nodes[i].value; };
    const auto shallow = [&](std::size_t i) { return band[i] != 0; };
    const auto sign = [](double v) { return v < 0.0 ? -1.0 : 1.0; };
    // The point of the inner run of `ns` between its deep nodes a and b, if it has one.
    const auto inner = [&](const std::vector<Node>& ns, std::size_t a, std::size_t b, Raw& r) {
        if ((ns[a].value < 0.0) != (ns[b].value < 0.0)) {
            r = {crossing(ns[a].t, ns[b].t, ns[a].value), Contact::Crossing, false};
            return true;
        }
        if (b == a + 1) return false;
        // Dips into the tolerance and returns: one touching point, at the run's extremum where it
        // can be placed, else at the centre of its stretch in the band in space (touchingAt, the
        // general path's own).
        const double inA = bandEdge(ns[a].t, ns[a + 1].t);
        const double inB = bandEdge(ns[b].t, ns[b - 1].t);
        r = {touchingAt(ns, a, b, sign(ns[a].value), Among::All, inA, inB), Contact::Touching,
             false};
        return true;
    };

    std::size_t firstDeep = 0;
    while (firstDeep < n && shallow(firstDeep)) ++firstDeep;
    std::size_t lastDeep = n;
    while (lastDeep > 0 && shallow(lastDeep - 1)) --lastDeep;
    // A closed range's two ends are one point and the curve goes on through it: the shallow run
    // at the end and the one at the start are one run, the inner run it would be without the seam.
    const bool joinedRun = closedTurn() && firstDeep > 0 && firstDeep < n && lastDeep < n;
    if (firstDeep < n) {
        if (firstDeep > 0 && !joinedRun) {
            // The curve starts on the surface.
            const std::size_t b = firstDeep;
            found.push_back(endRun(nodes, 0, b, 0, sign(value(b)), Among::All, t0_,
                                   bandEdge(nodes[b].t, nodes[b - 1].t)));
        }
        std::size_t a = firstDeep;
        while (true) {
            std::size_t b = a + 1;
            while (b < n && shallow(b)) ++b;
            if (b >= n) {
                if (a + 1 < n && !joinedRun) {
                    // And ends on it.
                    found.push_back(endRun(nodes, a + 1, n, n - 1, sign(value(a)), Among::All,
                                           bandEdge(nodes[a].t, nodes[a + 1].t), t1_));
                }
                break;
            }
            Raw r{};
            if (inner(nodes, a, b, r)) found.push_back(r);
            a = b;
        }
        if (joinedRun) {
            const std::vector<Node> seam = acrossTheSeam(nodes, firstDeep, lastDeep);
            Raw r{};
            if (inner(seam, 0, seam.size() - 1, r)) {
                r.t = intoRange(r.t);
                found.push_back(r);
            }
        }
    } else if (n == 1) {
        found.push_back({nodes[0].t, Contact::Crossing, true});  // a single parameter, on it
    }
}

void TouchingRule::generalRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                               std::vector<Raw>& found) {
    const std::size_t n = nodes.size();
    const auto value = [&](std::size_t i) { return nodes[i].value; };
    const auto shallow = [&](std::size_t i) { return band[i] != 0; };
    // A run the range starts or ends in: an overlap stretch if it lies flat along the surface,
    // else its point by the closed forms' own endRun, its side read near the surface.
    const auto endRunOf = [&](std::size_t from, std::size_t to) {
        Stretch st;
        if (flatRun(nodes, from, to, st)) {
            overlap(st.a, st.b, st.worst);
            return;
        }
        if (from == 0) {
            const Side after = sideOf(nodes, to, to - 1);
            found.push_back(endRun(nodes, from, to, 0, after.sign, Among::Critical, t0_, after.in));
        } else {
            const Side before = sideOf(nodes, from - 1, from);
            found.push_back(
                endRun(nodes, from, to, n - 1, before.sign, Among::Critical, before.in, t1_));
        }
    };
    // The point of the run of `ns` between its deep nodes a and b, if it has one.
    const auto innerPoint = [&](const std::vector<Node>& ns, std::size_t a, std::size_t b, Raw& r) {
        const Side before = sideOf(ns, a, a + 1);
        const Side after = sideOf(ns, b, b - 1);
        std::size_t roots = 0;
        std::size_t transversal = 0;
        std::size_t critical = 0;
        bool lies = false;
        std::size_t root = a;
        for (std::size_t k = a + 1; k < b; ++k) {
            if (ns[k].crossing) {
                ++roots;
                root = k;
            }
            if (ns[k].crossing && ns[k].transversal) ++transversal;
            if (ns[k].critical) ++critical;
            lies = lies || ns[k].lying;
        }
        // A run whose one feature is a root certified transversal: the curve passes through.
        const bool through = roots == 1 && transversal == 1 && critical == 0 && !lies;
        if (through || before.sign != after.sign) {
            const double t = roots == 1 ? ns[root].t : crossing(before.out, after.out, before.sign);
            r = {t, Contact::Crossing, false};
            return std::abs(sd(t)) <= tol_.linear;
        }
        // At the run's extremum, by the closed forms' own touchingAt: among its critical nodes
        // where it can be placed, else at the centre of the band's stretch in space. Where
        // Newton's method found no extremum, among all the run's nodes alike: its deepest,
        // polished to the separation's own extremum, where that can be placed (a corner of the
        // curve touching the surface, met at the corner, whose slope never halves), else that
        // centre (a flat contact, met exactly or dipping through and back, whose roots are
        // strewn along the stretch or where it crosses, never where it touches).
        const double t =
            touchingAt(ns, a, b, before.sign, critical > 0 ? Among::Critical : Among::All,
                       before.in, after.in);
        r = {t, Contact::Touching, false};
        return true;
    };
    // A run between the deep nodes a and b.
    const auto innerRun = [&](std::size_t a, std::size_t b) {
        Stretch st;
        if (flatRun(nodes, a + 1, b, st)) {
            overlap(st.a, st.b, st.worst);  // lies along the surface between
            return;
        }
        Raw r{};
        if (innerPoint(nodes, a, b, r)) found.push_back(r);
    };

    std::size_t firstDeep = 0;
    while (firstDeep < n && shallow(firstDeep)) ++firstDeep;
    std::size_t lastDeep = n;
    while (lastDeep > 0 && shallow(lastDeep - 1)) --lastDeep;
    // A closed range's two ends are one point, as in closedRuns; a joined run that is flat at both
    // ends is the two stretches of an overlap the range's ends cut.
    const bool joinedRun = closedTurn() && firstDeep > 0 && firstDeep < n && lastDeep < n;
    Stretch head;
    Stretch tail;
    const bool joinedFlat =
        joinedRun && flatRun(nodes, 0, firstDeep, head) && flatRun(nodes, lastDeep, n, tail);
    if (firstDeep < n) {
        if (firstDeep > 0 && !joinedRun) {
            endRunOf(0, firstDeep);  // the curve starts on the surface
        }
        std::size_t a = firstDeep;
        while (true) {
            std::size_t b = a + 1;
            while (b < n && shallow(b)) ++b;
            if (b >= n) {
                if (a + 1 < n && !joinedRun) endRunOf(a + 1, n);  // and ends on it
                break;
            }
            if (b > a + 1) {
                innerRun(a, b);
            } else if ((value(a) < 0.0) != (value(b) < 0.0)) {
                // Two deep nodes of opposite signs with nothing found between: a crossing the
                // subdivision did not see, or a sign that is not a meeting (a NURBS surface's
                // nearest point jumping, far off it), which is no point.
                const double t = crossing(nodes[a].t, nodes[b].t, value(a));
                if (std::abs(sd(t)) <= tol_.linear) found.push_back({t, Contact::Crossing, false});
            }
            a = b;
        }
        if (joinedFlat) {
            // The two stretches of one overlap the range's ends cut: from the tail on through the
            // seam to the head's end.
            overlapAcrossSeam(tail.a, head.b, std::max(head.worst, tail.worst));
        } else if (joinedRun) {
            const std::vector<Node> across = acrossTheSeam(nodes, firstDeep, lastDeep);
            Raw r{};
            if (innerPoint(across, 0, across.size() - 1, r)) {
                r.t = intoRange(r.t);
                found.push_back(r);
            }
        }
    } else if (n == 1) {
        found.push_back({nodes[0].t, Contact::Crossing, true});  // a single parameter, on it
    }
}

// Where the separation has no side (two curves in no common plane, Ruling 26), a run of nodes
// within the tolerance is one meeting: nothing tells a crossing that comes back from a near miss,
// or the two from a pass at an angle, but the geometry where they meet (unsignedContact). Where
// the curves meet in the run (the distance within kMeeting of the tolerance of zero), its point is
// where they meet, found by one search of the run's stretch in the band on both paths
// (meetingsIn), not at the path's own nodes: two curves crossing at a small angle read as met
// along a stretch of many tolerances. Where they meet twice or more (a dip through and back), it
// is at the middle in space of the first and the last (bandCentre), a touching where they meet
// tangent at any (approachOf). Else the run's point is its nearest approach: the least distance
// among its critical nodes (extremumOf towards the other operand), the middle of those equal to
// their rounding; where that extremum cannot be placed (placeable: a contact too flat to resolve,
// as a near miss square to the curves' relative curvature is), at the centre of the run's stretch
// in the band, the middle in space of its two ends (bandCentre: the same point however a curve is
// parametrised). Its contact is decided at the nearest approach itself (Ruling 28), where the
// curves are nearest, not where the point is placed: at the band's centre their tangents stand
// nearer parallel. Where the range starts or ends in the run, the meeting is at the range's end, a
// crossing (Ruling 11: one side cannot show a touch), unless the run comes nearer inside the range
// by more than the rounding. A closed turn's run across its seam is the inner run it is. On the
// general path a run that lies flat along the other operand is an overlap stretch, as in
// generalRuns. The closed forms' nodes are the distance's own critical points, the general path's
// the critical points it found and samples, so both meet a run at the same nearest approach.
void TouchingRule::unsignedRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                                bool general, std::vector<Raw>& found) {
    const std::size_t n = nodes.size();
    const auto shallow = [&](std::size_t i) { return band[i] != 0; };
    const Among among = general ? Among::Critical : Among::All;
    // The point of the inner run of `ns` between its deep nodes a and b, if it has one.
    const auto inner = [&](const std::vector<Node>& ns, std::size_t a, std::size_t b, Raw& r) {
        if (b == a + 1) return false;
        const Approach ap = approachOf(ns, a + 1, b, among, bandEdge(ns[a].t, ns[a + 1].t),
                                       bandEdge(ns[b].t, ns[b - 1].t));
        r = {ap.at, ap.contact, false};
        return true;
    };
    const auto endPoint = [&](std::size_t from, std::size_t to, std::size_t end) {
        return unsignedEnd(nodes, from, to, end, among);
    };
    // A run the range starts or ends in: an overlap stretch if it lies flat along the operand,
    // else its point.
    const auto endRunOf = [&](std::size_t from, std::size_t to, std::size_t end) {
        Stretch st;
        if (general && flatRun(nodes, from, to, st)) {
            overlap(st.a, st.b, st.worst);
            return;
        }
        found.push_back(endPoint(from, to, end));
    };

    std::size_t firstDeep = 0;
    while (firstDeep < n && shallow(firstDeep)) ++firstDeep;
    std::size_t lastDeep = n;
    while (lastDeep > 0 && shallow(lastDeep - 1)) --lastDeep;
    // A closed range's two ends are one point, as in closedRuns; a joined run that is flat at both
    // ends is the two stretches of an overlap the range's ends cut, as in generalRuns.
    const bool joinedRun = closedTurn() && firstDeep > 0 && firstDeep < n && lastDeep < n;
    Stretch head;
    Stretch tail;
    const bool joinedFlat = general && joinedRun && flatRun(nodes, 0, firstDeep, head) &&
                            flatRun(nodes, lastDeep, n, tail);
    if (firstDeep < n) {
        if (firstDeep > 0 && !joinedRun) {
            endRunOf(0, firstDeep, 0);  // the curve starts within the tolerance
        }
        std::size_t a = firstDeep;
        while (true) {
            std::size_t b = a + 1;
            while (b < n && shallow(b)) ++b;
            if (b >= n) {
                if (a + 1 < n && !joinedRun) endRunOf(a + 1, n, n - 1);  // and ends within it
                break;
            }
            Stretch st;
            if (general && b > a + 1 && flatRun(nodes, a + 1, b, st)) {
                overlap(st.a, st.b, st.worst);  // lies along the operand between
            } else {
                Raw r{};
                if (inner(nodes, a, b, r)) found.push_back(r);
            }
            a = b;
        }
        if (joinedFlat) {
            // The two stretches of one overlap the range's ends cut: from the tail on through the
            // seam to the head's end.
            overlapAcrossSeam(tail.a, head.b, std::max(head.worst, tail.worst));
        } else if (joinedRun) {
            const std::vector<Node> across = acrossTheSeam(nodes, firstDeep, lastDeep);
            Raw r{};
            if (inner(across, 0, across.size() - 1, r)) {
                r.t = intoRange(r.t);
                found.push_back(r);
            }
        }
    } else if (n == 1) {
        found.push_back({nodes[0].t, Contact::Crossing, true});  // a single parameter, on it
    }
}

double TouchingRule::nearestApproach(const std::vector<Node>& ns, std::size_t from, std::size_t to,
                                     Among among) const {
    bool any = false;
    for (std::size_t k = from; k < to; ++k) any = any || counted(ns[k], among);
    std::vector<Node> zeroed(ns.begin() + static_cast<std::ptrdiff_t>(from),
                             ns.begin() + static_cast<std::ptrdiff_t>(to));
    for (Node& node : zeroed) {
        if (node.value <= kMeeting * tol_.linear) node.value = 0.0;
    }
    return extremumOf(zeroed, 0, zeroed.size(), 1.0, any ? among : Among::All);
}

bool TouchingRule::met(double t) const {
    return std::abs(sd(t)) <= kMeeting * tol_.linear;
}

TouchingRule::Raw TouchingRule::unsignedEnd(const std::vector<Node>& nodes, std::size_t from,
                                            std::size_t to, std::size_t end, Among among) const {
    const double tEnd = nodes[end].t;
    const double edge = end == 0 ? bandEdge(nodes[to].t, nodes[to - 1].t)
                                 : bandEdge(nodes[from - 1].t, nodes[from].t);
    const Approach ap = approachOf(nodes, from, to, among, tEnd, edge);
    if (!std::isfinite(ap.least) || ap.nearest == tEnd ||
        std::abs(nodes[end].value) <= ap.least + separationRounding(ap.nearest)) {
        return {tEnd, Contact::Crossing, true};
    }
    return {ap.at, ap.contact, false};
}

double TouchingRule::placedApproach(double t, double edgeA, double edgeB) const {
    if (met(t) || placeable(t)) return t;
    return bandCentre(edgeA, edgeB);
}

double TouchingRule::bandCentre(double a, double b) const {
    // The middle in space of the two ends of the stretch, and the curve's point nearest it (golden
    // section over the stretch: a short arc of a smooth curve, its distance from a point near its
    // chord's middle unimodal).
    if (b < a) std::swap(a, b);
    const Vec3 m = (c_.evaluate(a) + c_.evaluate(b)) * 0.5;
    const double t =
        leastByGoldenSection([&](double x) { return (c_.evaluate(x) - m).lengthSquared(); }, a, b);
    return std::isfinite(t) ? t : 0.5 * (a + b);
}

std::vector<double> TouchingRule::meetingsIn(double lo, double hi) const {
    std::vector<double> meetings;
    if (!(hi > lo)) return meetings;
    std::vector<double> ts(kMeetingSamples + 1);
    std::vector<double> ds(kMeetingSamples + 1);
    for (int i = 0; i <= kMeetingSamples; ++i) {
        const auto k = static_cast<std::size_t>(i);
        ts[k] = i == kMeetingSamples ? hi : lo + (hi - lo) * i / kMeetingSamples;
        ds[k] = std::abs(sd(ts[k]));
        if (!std::isfinite(ds[k])) return {};
    }
    const auto distance = [&](double t) {
        const double d = std::abs(sd(t));
        return std::isfinite(d) ? d : std::numeric_limits<double>::infinity();
    };
    for (std::size_t k = 0; k < ts.size(); ++k) {
        if ((k > 0 && ds[k] > ds[k - 1]) || (k + 1 < ts.size() && !(ds[k] < ds[k + 1]))) continue;
        const double m = leastByGoldenSection(distance, ts[k > 0 ? k - 1 : k],
                                              ts[k + 1 < ts.size() ? k + 1 : k]);
        if (!met(m)) continue;
        // One meeting within the tolerance of the last is that one.
        if (!meetings.empty() &&
            (c_.evaluate(m) - c_.evaluate(meetings.back())).length() <= tol_.linear) {
            continue;
        }
        meetings.push_back(m);
    }
    return meetings;
}

TouchingRule::Approach TouchingRule::approachOf(const std::vector<Node>& ns, std::size_t from,
                                                std::size_t to, Among among, double edgeA,
                                                double edgeB) const {
    const std::vector<double> meetings = meetingsIn(std::min(edgeA, edgeB), std::max(edgeA, edgeB));
    if (!meetings.empty()) {
        Approach ap;
        ap.nearest = meetings.front();
        ap.at =
            meetings.size() == 1 ? meetings.front() : bandCentre(meetings.front(), meetings.back());
        ap.least = std::numeric_limits<double>::infinity();
        ap.contact = Contact::Crossing;
        for (const double m : meetings) {
            const double d = std::abs(sd(m));
            if (d < ap.least) {
                ap.least = d;
                ap.nearest = m;
            }
            if (unsignedContact(m) == Contact::Touching) ap.contact = Contact::Touching;
        }
        return ap;
    }
    Approach ap;
    ap.nearest = nearestApproach(ns, from, to, among);
    ap.at = placedApproach(ap.nearest, edgeA, edgeB);
    ap.least = std::abs(sd(ap.nearest));
    ap.contact = unsignedContact(ap.nearest);
    return ap;
}

TouchingRule::Raw TouchingRule::endOfRun(const std::vector<Node>& nodes, bool atStart) {
    // As closedRuns and unsignedRuns meet a run the range starts or ends in, its nodes being the
    // range's end, the run's own, and the deep node past it.
    const std::size_t n = nodes.size();
    if (unsignedSeparation()) {
        return atStart ? unsignedEnd(nodes, 0, n - 1, 0, Among::All)
                       : unsignedEnd(nodes, 1, n, n - 1, Among::All);
    }
    const auto sign = [](double v) { return v < 0.0 ? -1.0 : 1.0; };
    if (atStart) {
        const std::size_t b = n - 1;
        return endRun(nodes, 0, b, 0, sign(nodes[b].value), Among::All, t0_,
                      bandEdge(nodes[b].t, nodes[b - 1].t));
    }
    return endRun(nodes, 1, n, n - 1, sign(nodes[0].value), Among::All,
                  bandEdge(nodes[0].t, nodes[1].t), t1_);
}

TouchingRule::Side TouchingRule::sideOf(const std::vector<Node>& ns, std::size_t deep,
                                        std::size_t edge) const {
    Side side;
    side.in = bandEdge(ns[deep].t, ns[edge].t, &side.out);
    side.sign = sd(side.out) < 0.0 ? -1.0 : 1.0;
    return side;
}

bool TouchingRule::flatRun(const std::vector<Node>& nodes, std::size_t from, std::size_t to,
                           Stretch& st) const {
    const std::size_t n = nodes.size();
    bool lies = false;
    for (std::size_t k = from; k < to; ++k) lies = lies || nodes[k].lying;
    if (!lies) return false;
    if (from > 0 || to < n) {
        bool edged = true;
        st.a = t0_;
        st.b = t1_;
        if (from > 0) {
            const Side side = sideOf(nodes, from - 1, from);
            edged = pastEdge(side.out);
            st.a = side.in;
        }
        if (edged && to < n) {
            const Side side = sideOf(nodes, to, to - 1);
            edged = pastEdge(side.out);
            st.b = side.in;
        }
        if (edged) {
            st.worst = 0.0;
            for (std::size_t k = from; k < to; ++k) {
                st.worst = std::max(st.worst, std::abs(nodes[k].value));
            }
            return true;
        }
    }
    const double before = from > 0 ? nodes[from - 1].t : nodes[from].t;
    const double after = to < n ? nodes[to].t : nodes[to - 1].t;
    return flatStretch(before, nodes[from].t, nodes[to - 1].t, after, st.a, st.b, st.worst);
}

void TouchingRule::overlapAcrossSeam(double from, double to, double tolerance) {
    // A seam is no end: a stretch it cuts off no longer than the tolerance joins the other (a
    // point with that one's end, left), never a point; of two such, the tail is kept, the point
    // the overlap is.
    const auto lengthOf = [&](double a, double b) {
        double length = 0.0;
        Vec3 prev = c_.evaluate(a);
        for (int i = 1; i <= kSeamChords; ++i) {
            const Vec3 q = c_.evaluate(a + (b - a) * i / kSeamChords);
            length += (q - prev).length();
            prev = q;
        }
        return length;
    };
    const bool headShort = !(lengthOf(t0_, to) > tol_.linear);
    const bool tailShort = !(lengthOf(from, t1_) > tol_.linear);
    if (!headShort) overlap(t0_, to, tolerance);
    if (!tailShort || headShort) overlap(from, t1_, tolerance);
}

bool TouchingRule::counted(const Node& node, Among among) {
    return among == Among::All || (among == Among::Critical && node.critical) ||
           (among == Among::Roots && node.crossing);
}

TouchingRule::Raw TouchingRule::endRun(const std::vector<Node>& nodes, std::size_t from,
                                       std::size_t to, std::size_t end, double side, Among among,
                                       double inA, double inB) const {
    const double tEnd = nodes[end].t;
    const Raw atEnd{tEnd, Contact::Crossing, true};
    // Whether the run has an extremum inside the range: the separation, signed towards the run's
    // deep side, rising into the range's end (falling from its start) by more than the slope's
    // rounding. Else the run only falls to the end, or the end is its extremum (a tangent line
    // that ends where it touches): the curve ends on the surface. The slope is one function both
    // paths evaluate alike, where the nodes they have about the end are not (the closed forms'
    // critical point of the implicit equation stands beside the separation's own, and the
    // general path merges an extremum within a node's rounding of the end into the end).
    const bool atStart = end == 0;
    const double inward = atStart ? -1.0 : 1.0;
    if (!(side * inward * slope(tEnd) > kSlopeRounding)) return atEnd;
    // The extremum, as an inner run's: polished from the closed forms' critical point of the
    // implicit equation to the separation's own. Where the run has none (that critical point may
    // lie past the range's end while the separation's own lies inside it, or Newton's method may
    // not have settled on it), polished from the range's end.
    const std::size_t a = atStart ? from + 1 : from;
    const std::size_t b = atStart ? to : to - 1;
    bool any = false;
    for (std::size_t k = a; k < b; ++k) any = any || counted(nodes[k], among);
    const double t = polished(any ? extremumOf(nodes, a, b, side, among) : tEnd, inA, inB);
    if (t == tEnd) {
        // Too flat to polish from the end: the extremum cannot be placed. Unless the end is the
        // nearer: beside a cone's apex the separation comes to a corner, not to rest, and the
        // middle of the band may lie past it, on the cone's other half.
        const double centre = bandCentre(inA, inB);
        if (std::abs(nodes[end].value) < std::abs(sd(centre)) - separationRounding(centre)) {
            return atEnd;
        }
        return {centre, Contact::Touching, false};
    }
    // The end is the nearer only past the rounding (a dip through the surface that the range ends
    // in before it comes back).
    const double there = std::abs(sd(t));
    if (!std::isfinite(there) || std::abs(nodes[end].value) < there - separationRounding(t)) {
        return atEnd;
    }
    return {placeable(t) ? t : bandCentre(inA, inB), Contact::Touching, false};
}

std::vector<Node> TouchingRule::acrossTheSeam(const std::vector<Node>& nodes, std::size_t firstDeep,
                                              std::size_t lastDeep) const {
    const double p = period();
    std::vector<Node> seam;
    // The deep node before the run and the run's nodes up to (not with) t1, a period back. One
    // within the slack of a period of t1 is the seam itself, which t0 is.
    for (std::size_t k = lastDeep - 1; k + 1 < nodes.size(); ++k) {
        Node node = nodes[k];
        node.t -= p;
        if (k > lastDeep - 1 && node.t >= t0_) break;
        seam.push_back(node);
    }
    for (std::size_t k = 0; k <= firstDeep; ++k) seam.push_back(nodes[k]);
    return seam;
}

double TouchingRule::intoRange(double t) const {
    if (std::abs(t - t0_) <= kNodeMerge * (1.0 + std::abs(t0_))) return t0_;
    return t < t0_ ? std::min(t + period(), t1_) : t;
}

std::vector<char> TouchingRule::inBand(const std::vector<Node>& nodes) const {
    const std::size_t n = nodes.size();
    std::vector<char> within(n, 0);
    std::vector<char> beyond(n, 0);
    std::vector<char> near(n, 0);  // within the separation's rounding of the tolerance, either side
    for (std::size_t k = 0; k < n; ++k) {
        const double v = std::abs(nodes[k].value);
        within[k] = v <= tol_.linear ? 1 : 0;
        beyond[k] = beyondBand(nodes[k].t, nodes[k].value) ? 1 : 0;
        near[k] = beyond[k] == 0 && v >= tol_.linear - separationRounding(nodes[k].t) ? 1 : 0;
    }
    // A node past the tolerance by no more than its rounding, with the nodes nearest it on each
    // side that are not such nodes both within the tolerance, may be in the band.
    std::vector<char> between(n, 0);
    for (std::size_t i = 0; i < n;) {
        if (within[i] != 0 || beyond[i] != 0) {
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j < n && within[j] == 0 && beyond[j] == 0) ++j;
        if (i > 0 && within[i - 1] != 0 && j < n && within[j] != 0) {
            for (std::size_t k = i; k < j; ++k) between[k] = 1;
        }
        i = j;
    }
    // It is, but at a dip's bottom (Ruling 24). The nodes that read within the rounding of the
    // tolerance, above or below it, make stretches. One that ends on a side at a node past the
    // tolerance by more than its rounding, or at the range's end, is at the run's edge, where the
    // separation passes the tolerance once and its reading flickers about it: its nodes past the
    // tolerance are in the band. (A line along a NURBS torus's top, tilted by 4.62e-8 and 0.9
    // tolerances above it: about the band's edge the separation changes by 1.5e-6 per unit of t,
    // and two nodes 1.2e-10 apart read 1e-7 - 3.5e-18 and 1e-7 + 2.2e-17, with nodes past the
    // tolerance by 8.7e-14 and more beyond them; the rounding allowed there, 64 units in the last
    // place of the point's 3.4, is 6.3e-14.) One that ends at nodes deeper in the band on both
    // sides is a dip's bottom past the tolerance (or a bump between two touchings): the curve
    // leaves the band there, at its node past the tolerance farthest (the earliest of equals),
    // as the closed forms' lone critical node at the bottom says, however many samples flank it
    // on the general path; its other nodes past the tolerance flicker about the bottom's edges.
    std::vector<char> in = within;
    for (std::size_t i = 0; i < n;) {
        if (near[i] == 0) {
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j < n && near[j] != 0) ++j;
        const bool edge = i == 0 || beyond[i - 1] != 0 || j == n || beyond[j] != 0;
        std::size_t bottom = n;
        if (!edge) {
            for (std::size_t k = i; k < j; ++k) {
                if (within[k] != 0) continue;
                if (bottom == n || std::abs(nodes[k].value) > std::abs(nodes[bottom].value)) {
                    bottom = k;
                }
            }
        }
        for (std::size_t k = i; k < j; ++k) {
            if (between[k] != 0 && k != bottom) in[k] = 1;
        }
        i = j;
    }
    return in;
}

double TouchingRule::separationRounding(double t) const {
    const Vec3 p = c_.evaluate(t);
    return kSeparationRounding * (1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}));
}

bool TouchingRule::beyondBand(double t, double value) const {
    return !(std::abs(value) <= tol_.linear + separationRounding(t));
}

bool TouchingRule::closedTurn() const {
    return c_.periodic() && t1_ - t0_ >= period() * (1.0 - kPeriodSlack);
}

double TouchingRule::period() const {
    return c_.range().max - c_.range().min;
}

}  // namespace hz::geo::intersect::detail
