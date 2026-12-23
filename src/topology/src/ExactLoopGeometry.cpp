#include "ExactLoopGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "horizon/math/Constants.h"
#include "horizon/math/RobustPredicates.h"

namespace hz::topo::detail {

namespace {

using math::Vec2;

constexpr int kMaxRefinement = 30;
/// Within this many tolerances of one another curves touch.
constexpr double kClear = 4.0;

/// How far the curve strays from the chord at the chord's parameter midpoint.
double sag(const LoopSegment& s) {
    const Vec2 m = s.curve->evaluate(0.5 * (s.t0 + s.t1)) + s.shift;
    return (m - (s.a + s.b) * 0.5).length();
}

bool properlyCross(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    return math::orient2d(a, b, c) * math::orient2d(a, b, d) < 0 &&
           math::orient2d(c, d, a) * math::orient2d(c, d, b) < 0;
}

bool chordsCross(const LoopSegment& s, const LoopSegment& t) {
    return properlyCross(s.a, s.b, t.a, t.b);
}

void bisect(const LoopSegment& s, LoopSegment halves[2]) {
    const double tm = 0.5 * (s.t0 + s.t1);
    const Vec2 m = s.curve->evaluate(tm) + s.shift;
    halves[0] = {s.curve, s.t0, tm, s.shift, s.a, m};
    halves[1] = {s.curve, tm, s.t1, s.shift, m, s.b};
}

/// The greater of the width and the height of @p loop's corners.
double widthOf(const LoopPolygon& loop) {
    Vec2 lo = loop.front().a;
    Vec2 hi = lo;
    for (const LoopSegment& s : loop) {
        lo = {std::min(lo.x, s.a.x), std::min(lo.y, s.a.y)};
        hi = {std::max(hi.x, s.a.x), std::max(hi.y, s.a.y)};
    }
    return std::max(hi.x - lo.x, hi.y - lo.y);
}

/// Two stretches of loops whose chords cross, both so near their curves that these cannot pass
/// between them.
using Met = std::pair<LoopSegment, LoopSegment>;

/// Chords that cross tell of a crossing only once both are so close to their curves that the
/// curves cannot pass between them; until then bisect and look again. Depth exhausted counts as
/// close. Blind spot: a crossing is missed whenever one curve's sample point lies exactly on the
/// other's straight chord (the touching pairs are not proper crossings), as at a bisection
/// point; that needs the curves to meet at a sampled parameter, which sagging chords do not do.
std::optional<Met> meet(const LoopSegment& s, const LoopSegment& t, const UvTolerance& tol,
                        int depth) {
    if (!chordsCross(s, t)) return std::nullopt;
    if (depth >= kMaxRefinement || (sag(s) <= tol(s.a) && sag(t) <= tol(t.a))) return Met{s, t};
    LoopSegment hs[2];
    LoopSegment ht[2];
    bisect(s, hs);
    bisect(t, ht);
    for (const auto& x : hs) {
        for (const auto& y : ht) {
            if (auto met = meet(x, y, tol, depth + 1)) return met;
        }
    }
    return std::nullopt;
}

constexpr int kHalvings = 50;

/// The parameter of the curve of @p s, which its chord is all but on, beside @p point of the chord.
double parameterBeside(const LoopSegment& s, const Vec2& point) {
    const Vec2 along = s.b - s.a;
    double before = s.t0;
    double after = s.t1;
    for (int i = 0; i < kHalvings; ++i) {
        const double mid = 0.5 * (before + after);
        const Vec2 here = s.curve->evaluate(mid) + s.shift;
        ((here - point).dot(along) < 0.0 ? before : after) = mid;
    }
    return 0.5 * (before + after);
}

/// Where @p loop, followed from parameter @p t of its chord @p from, forward or back, first is
/// @p radius from @p centre. Nothing where it comes round without.
std::optional<Vec2> leaves(const LoopPolygon& loop, std::size_t from, double t, bool forward,
                           const Vec2& centre, double radius) {
    constexpr int kSteps = 8;
    const std::size_t n = loop.size();
    for (std::size_t k = 0; k < n; ++k) {
        const LoopSegment& s = loop[(forward ? from + k : from + n - k) % n];
        const double end = forward ? s.t1 : s.t0;
        const double start = k == 0 ? t : (forward ? s.t0 : s.t1);
        const auto offset = [&](double x) { return s.curve->evaluate(x) + s.shift - centre; };
        double before = start;
        for (int i = 1; i <= kSteps; ++i) {
            const double here = i == kSteps ? end : start + (end - start) * i / kSteps;
            if (offset(here).length() < radius) {
                before = here;
                continue;
            }
            double out = here;
            for (int j = 0; j < kHalvings; ++j) {
                const double mid = 0.5 * (before + out);
                (offset(mid).length() < radius ? before : out) = mid;
            }
            return offset(out);
        }
    }
    return std::nullopt;
}

/// How wide what @p loop goes round is on average, from parameter @p t of its chord @p i on to
/// @p u of its chord @p j, where it is back: its area to half its length.
double widthBetween(const LoopPolygon& loop, std::size_t i, double t, std::size_t j, double u) {
    constexpr std::array<double, 5> kAt{0.0, 0.5384693101056831, -0.5384693101056831,
                                        0.9061798459386640, -0.9061798459386640};
    constexpr std::array<double, 5> kWeight{0.5688888888888889, 0.4786286704993665,
                                            0.4786286704993665, 0.2369268850561891,
                                            0.2369268850561891};
    const Vec2 centre = loop[i].curve->evaluate(t) + loop[i].shift;
    double twice = 0.0;
    double length = 0.0;
    for (std::size_t k = i;; k = (k + 1) % loop.size()) {
        const LoopSegment& s = loop[k];
        const double from = k == i ? t : s.t0;
        const double to = k == j ? u : s.t1;
        const double half = 0.5 * (to - from);
        for (std::size_t g = 0; g < kAt.size(); ++g) {
            const double at = from + half * (1.0 + kAt[g]);
            const Vec2 here = s.curve->evaluate(at) + s.shift - centre;
            const Vec2 step = s.curve->derivative(at) * half;
            twice += kWeight[g] * here.cross(step);
            length += kWeight[g] * step.length();
        }
        if (k == j) break;
        // The run along a pole from one chord's end to the next one's start.
        const Vec2 end = s.b - centre;
        const Vec2 next = loop[(k + 1) % loop.size()].a - centre;
        twice += end.cross(next);
        length += (next - end).length();
    }
    return length > 0.0 ? std::fabs(twice) / length : 0.0;
}

/// Whether chord @p i of @p p and chord @p j of @p q, which may be of one loop, cross: their curves
/// go to the other side of one another by more than the tolerance. Curves that touch, or that lie
/// across one another by no more than the points of either may be off, do not.
bool crossesForReal(const LoopPolygon& p, std::size_t i, const LoopPolygon& q, std::size_t j,
                    const UvTolerance& tol) {
    const auto met = meet(p[i], q[j], tol, 0);
    if (!met) return false;
    // Which way each runs from there, in and out, on circles round it: on the first where the one
    // is clear of the other, they cross where the ends of the one part the ends of the other.
    constexpr double kWidest = 0.5;  // of the smaller loop
    const auto& [one, two] = *met;
    const Vec2 along = one.b - one.a;
    const double part =
        (two.a - one.a).cross(two.b - two.a) / along.cross(two.b - two.a);  // they cross: not 0
    const Vec2 centre = one.a + along * part;
    const double t = parameterBeside(one, centre);
    const double other = parameterBeside(two, centre);
    const double least = kClear * tol(centre);
    // A loop's own two sides, which run into a corner of no width, lie across one another there.
    if (&p == &q &&
        (widthBetween(p, i, t, j, other) <= least || widthBetween(p, j, other, i, t) <= least)) {
        return false;
    }
    const double widest = kWidest * std::min(widthOf(p), widthOf(q));
    for (double radius = 2.0 * least; radius <= widest; radius *= 2.0) {
        const auto in = leaves(p, i, t, false, centre, radius);
        const auto out = leaves(p, i, t, true, centre, radius);
        const auto otherIn = leaves(q, j, other, false, centre, radius);
        const auto otherOut = leaves(q, j, other, true, centre, radius);
        if (!in || !out || !otherIn || !otherOut) return true;
        const double gap = std::min({(*in - *otherIn).length(), (*in - *otherOut).length(),
                                     (*out - *otherIn).length(), (*out - *otherOut).length()});
        if (!(gap > least)) continue;
        const auto turn = [&](const Vec2& way) {
            const double angle = std::atan2(in->cross(way), in->dot(way));
            return angle < 0.0 ? angle + 2.0 * math::kPi : angle;
        };
        const double to = turn(*out);
        return (turn(*otherIn) < to) != (turn(*otherOut) < to);
    }
    return true;
}

double distanceToSegment(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 ab = b - a;
    const double len2 = ab.dot(ab);
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    return (p - (a + ab * t)).length();
}

}  // namespace

bool selfIntersects(const LoopPolygon& loop, const UvTolerance& tolerance) {
    const size_t n = loop.size();
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 2; j < n; ++j) {
            if (i == 0 && j == n - 1) continue;  // adjacent across the closing chord
            if (crossesForReal(loop, i, loop, j, tolerance)) return true;
        }
    }
    return false;
}

bool loopsCross(const LoopPolygon& p, const LoopPolygon& q, const UvTolerance& tolerance) {
    for (std::size_t i = 0; i < p.size(); ++i) {
        for (std::size_t j = 0; j < q.size(); ++j) {
            if (crossesForReal(p, i, q, j, tolerance)) return true;
        }
    }
    return false;
}

namespace {

/// The corners of @p loop: where each chord starts, and where one ends elsewhere than the next
/// starts (a run along a pole or an apex, which may be a whole period long), that end too.
std::vector<Vec2> cornersOf(const LoopPolygon& loop) {
    std::vector<Vec2> corners;
    corners.reserve(loop.size());
    for (std::size_t i = 0; i < loop.size(); ++i) {
        corners.push_back(loop[i].a);
        const Vec2& end = loop[i].b;
        const Vec2& next = loop[(i + 1) % loop.size()].a;
        if (end.x != next.x || end.y != next.y) corners.push_back(end);
    }
    return corners;
}

/// Whether @p point may be on one of @p loop's curves, or on the other side of it than of its
/// chord. Each chord has its own band: the curve it stands for may lie its sag from it, measured
/// at its middle and so a little more elsewhere, and a point that touches it the tolerance from
/// that. One margin for the whole loop would let a big arc hide holes beside every other side.
bool touches(const LoopPolygon& loop, const Vec2& point, const UvTolerance& tolerance) {
    constexpr double kMostSag = 1.25;
    const double near = kClear * tolerance(point);
    return std::any_of(loop.begin(), loop.end(), [&](const LoopSegment& s) {
        return distanceToSegment(point, s.a, s.b) <= kMostSag * sag(s) + near;
    });
}

/// True when @p point lies on the @p side of @p loop's chords and beyond every chord's band.
bool clearly(math::Containment side, const LoopPolygon& loop, const Vec2& point,
             const UvTolerance& tolerance) {
    if (math::classifyPoint(cornersOf(loop), point) != side) return false;
    return !touches(loop, point, tolerance);
}

}  // namespace

bool clearlyOutside(const LoopPolygon& outer, const Vec2& point, const UvTolerance& tolerance) {
    return clearly(math::Containment::Outside, outer, point, tolerance);
}

bool clearlyInside(const LoopPolygon& loop, const Vec2& point, const UvTolerance& tolerance) {
    return clearly(math::Containment::Inside, loop, point, tolerance);
}

// ---------------------------------------------------------------------------------------------
// LoopIndex
// ---------------------------------------------------------------------------------------------

namespace {

bool finitePoint(const Vec2& p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

/// The most buckets an index uses, and how many registrations per item it allows before it
/// uses fewer (long items, such as an outer loop's long sides, span many).
constexpr int kMaxBuckets = 1024;
constexpr std::size_t kRegistrationsPerItem = 16;

/// What a point must be beyond a chord's box grown by its sag before its band is not looked at:
/// distanceToSegment rounds by a few units in the last place of the coordinates it is given,
/// and this is a thousand times more.
double bandMargin(const LoopSegment& s, double sagOfIt) {
    return 1e-12 * (1.0 + std::abs(s.a.x) + std::abs(s.a.y) + std::abs(s.b.x) + std::abs(s.b.y) +
                    std::abs(sagOfIt));
}

}  // namespace

int LoopIndex::Buckets::of(double y) const {
    const double f = std::floor((y - lo) * scale);
    // Monotone in y (a difference and a product by a positive constant never reorder), and
    // whatever it is past the ends, the end bucket: so a box spanning y is in y's bucket.
    if (!(f > 0.0)) return 0;
    if (!(f < static_cast<double>(count - 1))) return count - 1;
    return static_cast<int>(f);
}

void LoopIndex::Buckets::build(double ylo, double yhi, std::size_t items) {
    count = static_cast<int>(std::clamp<std::size_t>(items / 2, 1, kMaxBuckets));
    lo = ylo;
    scale = yhi > ylo ? count / (yhi - ylo) : 0.0;
    members.assign(static_cast<std::size_t>(count), {});
}

void LoopIndex::Buckets::add(int item, double ylo, double yhi) {
    const int last = of(yhi);
    for (int b = of(ylo); b <= last; ++b) members[static_cast<std::size_t>(b)].push_back(item);
}

void LoopIndex::Buckets::fill(double ylo, double yhi,
                              const std::vector<std::pair<double, double>>& ranges) {
    const std::size_t n = ranges.size();
    const auto registered = [](const std::pair<double, double>& r) { return r.first <= r.second; };
    build(ylo, yhi, n);
    for (int tries = 0; tries < 16; ++tries) {
        std::size_t total = 0;
        for (const auto& r : ranges) {
            if (registered(r)) total += static_cast<std::size_t>(of(r.second) - of(r.first) + 1);
        }
        if (total <= kRegistrationsPerItem * n + kMaxBuckets || count == 1) break;
        build(ylo, yhi, std::max<std::size_t>(2, static_cast<std::size_t>(count)));
    }
    for (std::size_t i = 0; i < n; ++i) {
        if (registered(ranges[i])) add(static_cast<int>(i), ranges[i].first, ranges[i].second);
    }
}

LoopIndex::LoopIndex(const LoopPolygon& loop) : loop_(loop) {
    const std::size_t n = loop.size();
    if (n == 0) return;
    for (const LoopSegment& s : loop) {
        if (!finitePoint(s.a) || !finitePoint(s.b)) {
            finite_ = false;
            return;
        }
    }
    corners_ = cornersOf(loop);
    extent_ = {loop[0].a.x, loop[0].a.y, loop[0].a.x, loop[0].a.y};
    for (const Vec2& c : corners_) {
        extent_ = {std::min(extent_.x0, c.x), std::min(extent_.y0, c.y), std::max(extent_.x1, c.x),
                   std::max(extent_.y1, c.y)};
    }
    Box all = extent_;
    chordBox_.reserve(n);
    for (const LoopSegment& s : loop) {
        const Box b{std::min(s.a.x, s.b.x), std::min(s.a.y, s.b.y), std::max(s.a.x, s.b.x),
                    std::max(s.a.y, s.b.y)};
        chordBox_.push_back(b);
        all = {std::min(all.x0, b.x0), std::min(all.y0, b.y0), std::max(all.x1, b.x1),
               std::max(all.y1, b.y1)};
    }
    std::vector<std::pair<double, double>> ranges(n);
    for (std::size_t i = 0; i < n; ++i) ranges[i] = {chordBox_[i].y0, chordBox_[i].y1};
    chords_.fill(all.y0, all.y1, ranges);
    ranges.resize(corners_.size());
    for (std::size_t i = 0; i < corners_.size(); ++i) {
        const Vec2& a = corners_[i];
        const Vec2& b = corners_[(i + 1) % corners_.size()];
        ranges[i] = {std::min(a.y, b.y), std::max(a.y, b.y)};
    }
    edges_.fill(extent_.y0, extent_.y1, ranges);
}

void LoopIndex::prepareBands() {
    if (bandsReady_ || !finite_) return;
    bandsReady_ = true;
    const std::size_t n = loop_.size();
    sag_.reserve(n);
    bandBox_.reserve(n);
    double ylo = std::numeric_limits<double>::infinity();
    double yhi = -ylo;
    for (std::size_t i = 0; i < n; ++i) {
        const double s = sag(loop_[i]);
        sag_.push_back(s);
        const double r = s + bandMargin(loop_[i], s);
        const Box& b = chordBox_[i];
        // A sag that is not a number reads as no band, and one that is infinite as all of it:
        // either way the chord is always looked at, so its own comparison decides.
        const Box grown = std::isfinite(r) ? Box{b.x0 - r, b.y0 - r, b.x1 + r, b.y1 + r}
                                           : Box{-std::numeric_limits<double>::infinity(),
                                                 -std::numeric_limits<double>::infinity(),
                                                 std::numeric_limits<double>::infinity(),
                                                 std::numeric_limits<double>::infinity()};
        bandBox_.push_back(grown);
        if (std::isfinite(r)) {
            ylo = std::min(ylo, grown.y0);
            yhi = std::max(yhi, grown.y1);
        }
    }
    if (!(ylo <= yhi)) {
        ylo = 0.0;
        yhi = 0.0;
    }
    std::vector<std::pair<double, double>> ranges(n);
    for (std::size_t i = 0; i < n; ++i) {
        const Box& g = bandBox_[i];
        if (std::isfinite(g.y0) && std::isfinite(g.y1)) {
            ranges[i] = {g.y0, g.y1};
        } else {
            ranges[i] = {1.0, 0.0};  // registered nowhere: always looked at
            alwaysBand_.push_back(static_cast<int>(i));
        }
    }
    bands_.fill(ylo, yhi, ranges);
}

math::Containment LoopIndex::classify(const Vec2& point) const {
    const std::size_t n = corners_.size();
    if (n == 0) return math::Containment::Outside;
    // A point beyond the polygon's box is on no edge and wound round by none.
    if (point.x < extent_.x0 || point.x > extent_.x1 || point.y < extent_.y0 ||
        point.y > extent_.y1) {
        return math::Containment::Outside;
    }
    // math::classifyPoint, edge for edge, over the edges whose heights span the point's: the
    // others are not on it and add nothing to its winding.
    int winding = 0;
    for (const int i : edges_.members[static_cast<std::size_t>(edges_.of(point.y))]) {
        const Vec2& a = corners_[static_cast<std::size_t>(i)];
        const Vec2& b = corners_[(static_cast<std::size_t>(i) + 1) % n];
        const int side = math::orient2d(a, b, point);
        if (side == 0 && point.x >= std::min(a.x, b.x) && point.x <= std::max(a.x, b.x) &&
            point.y >= std::min(a.y, b.y) && point.y <= std::max(a.y, b.y)) {
            return math::Containment::OnBoundary;
        }
        if (a.y <= point.y) {
            if (b.y > point.y && side > 0) ++winding;
        } else if (b.y <= point.y && side < 0) {
            --winding;
        }
    }
    return winding != 0 ? math::Containment::Inside : math::Containment::Outside;
}

bool LoopIndex::inBand(const Vec2& point) const {
    for (const int i : bands_.members[static_cast<std::size_t>(bands_.of(point.y))]) {
        const auto k = static_cast<std::size_t>(i);
        const Box& g = bandBox_[k];
        if (point.x < g.x0 || point.x > g.x1 || point.y < g.y0 || point.y > g.y1) continue;
        if (distanceToSegment(point, loop_[k].a, loop_[k].b) <= sag_[k]) return true;
    }
    for (const int i : alwaysBand_) {
        const auto k = static_cast<std::size_t>(i);
        if (distanceToSegment(point, loop_[k].a, loop_[k].b) <= sag_[k]) return true;
    }
    return false;
}

bool LoopIndex::clearly(math::Containment side, const Vec2& point, const UvTolerance& tolerance) {
    if (!finite_ || !finitePoint(point)) return detail::clearly(side, loop_, point, tolerance);
    if (classify(point) != side) return false;
    prepareBands();
    return !inBand(point) && !touches(loop_, point, tolerance);
}

bool LoopIndex::crosses(const LoopIndex& other, const UvTolerance& tolerance) const {
    if (!finite_ || !other.finite_) return loopsCross(loop_, other.loop_, tolerance);
    if (loop_.empty() || other.loop_.empty()) return false;
    std::vector<int> seen(other.loop_.size(), -1);
    for (std::size_t i = 0; i < loop_.size(); ++i) {
        const Box& s = chordBox_[i];
        const int last = other.chords_.of(s.y1);
        for (int bucket = other.chords_.of(s.y0); bucket <= last; ++bucket) {
            for (const int k : other.chords_.members[static_cast<std::size_t>(bucket)]) {
                const auto kk = static_cast<std::size_t>(k);
                if (seen[kk] == static_cast<int>(i)) continue;
                seen[kk] = static_cast<int>(i);
                const Box& t = other.chordBox_[kk];
                // Chords that cross properly meet at a point inside both their boxes.
                if (s.x0 > t.x1 || t.x0 > s.x1 || s.y0 > t.y1 || t.y0 > s.y1) continue;
                if (crossesForReal(loop_, i, other.loop_, kk, tolerance)) return true;
            }
        }
    }
    return false;
}

bool LoopIndex::selfIntersects(const UvTolerance& tolerance) const {
    if (!finite_) return detail::selfIntersects(loop_, tolerance);
    const std::size_t n = loop_.size();
    std::vector<int> seen(n, -1);
    for (std::size_t i = 0; i < n; ++i) {
        const Box& s = chordBox_[i];
        const int last = chords_.of(s.y1);
        for (int bucket = chords_.of(s.y0); bucket <= last; ++bucket) {
            for (const int k : chords_.members[static_cast<std::size_t>(bucket)]) {
                const auto j = static_cast<std::size_t>(k);
                // The pairs selfIntersects tries: later and not adjacent, nor across the close.
                if (j < i + 2 || (i == 0 && j == n - 1)) continue;
                if (seen[j] == static_cast<int>(i)) continue;
                seen[j] = static_cast<int>(i);
                const Box& t = chordBox_[j];
                if (s.x0 > t.x1 || t.x0 > s.x1 || s.y0 > t.y1 || t.y0 > s.y1) continue;
                if (crossesForReal(loop_, i, loop_, j, tolerance)) return true;
            }
        }
    }
    return false;
}

}  // namespace hz::topo::detail
