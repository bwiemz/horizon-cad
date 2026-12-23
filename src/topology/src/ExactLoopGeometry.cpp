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

double distanceToSegment(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 ab = b - a;
    const double len2 = ab.dot(ab);
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    return (p - (a + ab * t)).length();
}

bool properlyCross(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    return math::orient2d(a, b, c) * math::orient2d(a, b, d) < 0 &&
           math::orient2d(c, d, a) * math::orient2d(c, d, b) < 0;
}

bool chordsCross(const LoopSegment& s, const LoopSegment& t) {
    return properlyCross(s.a, s.b, t.a, t.b);
}

/// The stretch that @p chord stands for, the curve at whose middle is @p middle. A curve that goes
/// from side to side of its chord is told by its quarters, where its middle may be on it.
Stretch stretchOf(const LoopSegment& chord, const Vec2& middle) {
    constexpr double kMore = 1.25;  // than at the places looked at, elsewhere
    const auto along = [&](double part) {
        return chord.curve->evaluate(chord.t0 + part * (chord.t1 - chord.t0)) + chord.shift;
    };
    Stretch s{chord, {along(0.25), middle, along(0.75)}, 0.0};
    for (const Vec2& p : s.at) {
        const double off = distanceToSegment(p, chord.a, chord.b);
        s.band = std::isfinite(off) ? std::max(s.band, kMore * off)
                                    : std::numeric_limits<double>::infinity();
    }
    return s;
}

Stretch stretchOf(const LoopSegment& chord) {
    return stretchOf(chord, chord.curve->evaluate(0.5 * (chord.t0 + chord.t1)) + chord.shift);
}

/// Whether the curves of @p s and @p t cannot meet: their chords are farther apart than both stray.
bool apart(const Stretch& s, const Stretch& t) {
    const LoopSegment& p = s.chord;
    const LoopSegment& q = t.chord;
    const double most = s.band + t.band;
    const auto beside = [&](double a, double b, double c, double d) {
        return std::min(a, b) - std::max(c, d) > most || std::min(c, d) - std::max(a, b) > most;
    };
    if (beside(p.a.x, p.b.x, q.a.x, q.b.x) || beside(p.a.y, p.b.y, q.a.y, q.b.y)) return true;
    return !chordsCross(p, q) && distanceToSegment(p.a, q.a, q.b) > most &&
           distanceToSegment(p.b, q.a, q.b) > most && distanceToSegment(q.a, p.a, p.b) > most &&
           distanceToSegment(q.b, p.a, p.b) > most;
}

/// Half of @p s, its first or its second.
Stretch halfOf(const Stretch& s, bool second) {
    const LoopSegment& all = s.chord;
    const double mid = 0.5 * (all.t0 + all.t1);
    LoopSegment half = all;
    (second ? half.t0 : half.t1) = mid;
    (second ? half.a : half.b) = s.at[1];
    return stretchOf(half, s.at[second ? 2 : 0]);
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

/// Whether what @p loop goes round, from parameter @p t of its chord @p i on to @p u of its chord
/// @p j, where it is back, has no width: on average, its area to half its length, no more than
/// @p least. Where it is two half-edges' ends about the corner they meet in, no more than that
/// corner's own tolerance allows (LoopSegment::join).
bool hasNoWidth(const LoopPolygon& loop, std::size_t i, double t, std::size_t j, double u,
                double least) {
    constexpr std::array<double, 5> kAt{0.0, 0.5384693101056831, -0.5384693101056831,
                                        0.9061798459386640, -0.9061798459386640};
    constexpr std::array<double, 5> kWeight{0.5688888888888889, 0.4786286704993665,
                                            0.4786286704993665, 0.2369268850561891,
                                            0.2369268850561891};
    const Vec2 centre = loop[i].curve->evaluate(t) + loop[i].shift;
    double twice = 0.0;
    double length = 0.0;
    int corners = 0;
    double join = 0.0;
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
        if (s.join > 0.0) {
            ++corners;
            join = s.join;
        }
        // The run along a pole from one chord's end to the next one's start.
        const Vec2 end = s.b - centre;
        const Vec2 next = loop[(k + 1) % loop.size()].a - centre;
        twice += end.cross(next);
        length += (next - end).length();
    }
    return std::fabs(twice) <= length * (corners == 1 ? std::max(least, join) : least);
}

/// Whether chord @p i of @p p and chord @p j of @p q, which may be of one loop, cross where their
/// stretches @p one and @p two do, each as good as its chord: their curves go to the other side of
/// one another by more than the tolerance. Curves that touch, or that lie across one another by no
/// more than the points of either may be off, do not.
bool crossesForReal(const LoopPolygon& p, std::size_t i, const LoopPolygon& q, std::size_t j,
                    const LoopSegment& one, const LoopSegment& two, const UvTolerance& tol) {
    // Which way each runs from there, in and out, on circles round it: on the first where the one
    // is clear of the other, they cross where the ends of the one part the ends of the other.
    constexpr double kWidest = 0.5;  // of the smaller loop
    const Vec2 along = one.b - one.a;
    const double part =
        (two.a - one.a).cross(two.b - two.a) / along.cross(two.b - two.a);  // they cross: not 0
    const Vec2 centre = one.a + along * part;
    const double t = parameterBeside(one, centre);
    const double other = parameterBeside(two, centre);
    const double least = kClear * tol(centre);
    // A loop's own two sides, which run into a corner of no width, lie across one another there.
    if (&p == &q &&
        (hasNoWidth(p, i, t, j, other, least) || hasNoWidth(p, j, other, i, t, least))) {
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

/// Looks for where chords of two loops, or of one, cross for real: wherever their curves may meet,
/// by the bands round their chords, halved until each is as good as its chord. What crosses there
/// crosses, however shallowly, unless it only touches (crossesForReal). Bounded: two curves that
/// lie along one another are looked at in so many places and no more.
class CrossingSearch {
public:
    CrossingSearch(const LoopPolygon& p, const LoopPolygon& q, const UvTolerance& tolerance)
        : p_(p), q_(q), tol_(tolerance) {}

    /// Whether chord @p i of the one, @p s, and chord @p j of the other, @p t, cross. Of one loop
    /// the later is given second.
    bool cross(std::size_t i, const Stretch& s, std::size_t j, const Stretch& t) {
        i_ = i;
        j_ = j;
        looks_ = kLooks;
        if (&p_ == &q_) {
            // Two that follow one another and go on one way do not come back to one another.
            const bool after = j == i + 1 && samePlace(s.chord.b, t.chord.a);
            const bool before = i == 0 && j + 1 == p_.size() && samePlace(s.chord.a, t.chord.b);
            if (after != before && (after ? goOn(s, t) : goOn(t, s))) return false;
        }
        return look(s, t, 0);
    }

private:
    static constexpr int kLooks = 4096;  ///< at pairs of stretches, for each two chords
    static constexpr int kJudged = 256;  ///< places where chords cross and curves only touch

    static bool samePlace(const Vec2& a, const Vec2& b) { return a.x == b.x && a.y == b.y; }

    static bool goOn(const Stretch& s, const Stretch& t) {
        const Vec2 way = t.chord.b - s.chord.a;
        const auto along = [&](const Stretch& x) {
            Vec2 at = x.chord.a;
            for (const Vec2& next : {x.at[0], x.at[1], x.at[2], x.chord.b}) {
                if (!((next - at).dot(way) > 0.0)) return false;
                at = next;
            }
            return true;
        };
        return along(s) && along(t);
    }

    bool look(const Stretch& s, const Stretch& t, int depth) {
        if (apart(s, t)) return false;
        const bool flatS = s.band <= tol_(s.chord.a);
        const bool flatT = t.band <= tol_(t.chord.a);
        if ((flatS && flatT) || depth >= 2 * kMaxRefinement) {
            // Two that follow one another meet at a corner of both, which is no crossing.
            if (!chordsCross(s.chord, t.chord) || judged_ == kJudged) return false;
            ++judged_;
            return crossesForReal(p_, i_, q_, j_, s.chord, t.chord, tol_);
        }
        if (--looks_ < 0) return false;
        const bool first = flatT || (!flatS && s.band >= t.band);
        for (const bool second : {false, true}) {
            const Stretch half = halfOf(first ? s : t, second);
            if (look(first ? half : s, first ? t : half, depth + 1)) return true;
        }
        return false;
    }

    const LoopPolygon& p_;
    const LoopPolygon& q_;
    const UvTolerance& tol_;
    std::size_t i_ = 0;
    std::size_t j_ = 0;
    int looks_ = 0;
    int judged_ = 0;
};

std::vector<Stretch> stretchesOf(const LoopPolygon& loop) {
    std::vector<Stretch> all;
    all.reserve(loop.size());
    for (const LoopSegment& s : loop) all.push_back(stretchOf(s));
    return all;
}

}  // namespace

bool selfIntersects(const LoopPolygon& loop, const UvTolerance& tolerance) {
    const auto stretches = stretchesOf(loop);
    CrossingSearch search(loop, loop, tolerance);
    for (std::size_t i = 0; i < loop.size(); ++i) {
        for (std::size_t j = i + 1; j < loop.size(); ++j) {
            if (search.cross(i, stretches[i], j, stretches[j])) return true;
        }
    }
    return false;
}

bool loopsCross(const LoopPolygon& p, const LoopPolygon& q, const UvTolerance& tolerance) {
    const auto one = stretchesOf(p);
    const auto two = stretchesOf(q);
    CrossingSearch search(p, q, tolerance);
    for (std::size_t i = 0; i < p.size(); ++i) {
        for (std::size_t j = 0; j < q.size(); ++j) {
            if (search.cross(i, one[i], j, two[j])) return true;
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
/// chord. Each chord has its own band, as far as its curve strays from it, and a point that
/// touches it may be the tolerance from that. One margin for the whole loop would let a big arc
/// hide holes beside every other side.
bool touches(const LoopPolygon& loop, const Vec2& point, const UvTolerance& tolerance) {
    const double near = kClear * tolerance(point);
    return std::any_of(loop.begin(), loop.end(), [&](const LoopSegment& s) {
        return distanceToSegment(point, s.a, s.b) <= stretchOf(s).band + near;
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

/// What a point must be beyond a chord's box grown by its band before it is not looked at:
/// distanceToSegment rounds by a few units in the last place of the coordinates it is given,
/// and this is a thousand times more.
double bandMargin(const Stretch& s) {
    const LoopSegment& c = s.chord;
    return 1e-12 * (1.0 + std::abs(c.a.x) + std::abs(c.a.y) + std::abs(c.b.x) + std::abs(c.b.y) +
                    std::abs(s.band));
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
    layBands();
    std::vector<std::pair<double, double>> ranges(corners_.size());
    for (std::size_t i = 0; i < corners_.size(); ++i) {
        const Vec2& a = corners_[i];
        const Vec2& b = corners_[(i + 1) % corners_.size()];
        ranges[i] = {std::min(a.y, b.y), std::max(a.y, b.y)};
    }
    edges_.fill(extent_.y0, extent_.y1, ranges);
}

void LoopIndex::layBands() {
    const std::size_t n = loop_.size();
    stretches_ = stretchesOf(loop_);
    bandBox_.reserve(n);
    double ylo = std::numeric_limits<double>::infinity();
    double yhi = -ylo;
    for (const Stretch& s : stretches_) {
        const double r = s.band + bandMargin(s);
        const auto [x0, x1] = std::minmax(s.chord.a.x, s.chord.b.x);
        const auto [y0, y1] = std::minmax(s.chord.a.y, s.chord.b.y);
        // One whose band has no end is always looked at.
        const Box grown = std::isfinite(r) ? Box{x0 - r, y0 - r, x1 + r, y1 + r}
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
        if (distanceToSegment(point, loop_[k].a, loop_[k].b) <= stretches_[k].band) return true;
    }
    for (const int i : alwaysBand_) {
        const auto k = static_cast<std::size_t>(i);
        if (distanceToSegment(point, loop_[k].a, loop_[k].b) <= stretches_[k].band) return true;
    }
    return false;
}

bool LoopIndex::clearly(math::Containment side, const Vec2& point, const UvTolerance& tolerance) {
    if (!finite_ || !finitePoint(point)) return detail::clearly(side, loop_, point, tolerance);
    if (classify(point) != side) return false;
    return !inBand(point) && !touches(loop_, point, tolerance);
}

/// Calls @p look with each chord whose band's box meets @p box, once; true as soon as one is.
template <class Look>
bool LoopIndex::anyBeside(const Box& box, std::vector<int>& seen, int turn,
                          const Look& look) const {
    const auto lookAt = [&](int k) {
        const auto kk = static_cast<std::size_t>(k);
        if (seen[kk] == turn) return false;
        seen[kk] = turn;
        const Box& b = bandBox_[kk];
        if (box.x0 > b.x1 || b.x0 > box.x1 || box.y0 > b.y1 || b.y0 > box.y1) return false;
        return look(kk);
    };
    const int last = bands_.of(box.y1);
    for (int bucket = bands_.of(box.y0); bucket <= last; ++bucket) {
        const auto& members = bands_.members[static_cast<std::size_t>(bucket)];
        if (std::any_of(members.begin(), members.end(), lookAt)) return true;
    }
    return std::any_of(alwaysBand_.begin(), alwaysBand_.end(), lookAt);
}

bool LoopIndex::crosses(const LoopIndex& other, const UvTolerance& tolerance) const {
    if (!finite_ || !other.finite_) return loopsCross(loop_, other.loop_, tolerance);
    if (loop_.empty() || other.loop_.empty()) return false;
    CrossingSearch search(loop_, other.loop_, tolerance);
    std::vector<int> seen(other.loop_.size(), -1);
    for (std::size_t i = 0; i < loop_.size(); ++i) {
        const auto look = [&](std::size_t k) {
            return search.cross(i, stretches_[i], k, other.stretches_[k]);
        };
        if (other.anyBeside(bandBox_[i], seen, static_cast<int>(i), look)) return true;
    }
    return false;
}

bool LoopIndex::selfIntersects(const UvTolerance& tolerance) const {
    if (!finite_) return detail::selfIntersects(loop_, tolerance);
    CrossingSearch search(loop_, loop_, tolerance);
    std::vector<int> seen(loop_.size(), -1);
    for (std::size_t i = 0; i < loop_.size(); ++i) {
        const auto look = [&](std::size_t k) {
            return k > i && search.cross(i, stretches_[i], k, stretches_[k]);
        };
        if (anyBeside(bandBox_[i], seen, static_cast<int>(i), look)) return true;
    }
    return false;
}

}  // namespace hz::topo::detail
