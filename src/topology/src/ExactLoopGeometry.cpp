#include "ExactLoopGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

#include "horizon/math/RobustPredicates.h"

namespace hz::topo::detail {

namespace {

using math::Vec2;

constexpr int kMaxRefinement = 30;
/// Within this many tolerances of a loop a point is not said to be on either side of it.
constexpr double kClear = 4.0;
/// Within this many tolerances of one another curves touch.
constexpr double kTouch = 5.0;

double distanceToSegment(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 ab = b - a;
    const double len2 = ab.dot(ab);
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    return (p - (a + ab * t)).length();
}

/// Whether each of two chords goes from one side of the other to the other side.
bool chordsCross(const LoopSegment& s, const LoopSegment& t) {
    return math::orient2d(s.a, s.b, t.a) * math::orient2d(s.a, s.b, t.b) < 0 &&
           math::orient2d(t.a, t.b, s.a) * math::orient2d(t.a, t.b, s.b) < 0;
}

/// The stretch that @p chord stands for, the curve at whose middle is @p middle. A curve that goes
/// from side to side of its chord is told by its quarters, where its middle may be on it.
Stretch stretchOf(const LoopSegment& chord, const Vec2& middle) {
    constexpr double kMore = 1.25;  // than at the places looked at, elsewhere
    const auto along = [&](double part) {
        return chord.at(chord.t0 + part * (chord.t1 - chord.t0));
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
    return stretchOf(chord, chord.at(0.5 * (chord.t0 + chord.t1)));
}

/// Whether the curves of @p s and @p t cannot come within @p touch of one another: their chords are
/// farther apart than that and both stray.
bool apart(const Stretch& s, const Stretch& t, double touch) {
    const LoopSegment& p = s.chord;
    const LoopSegment& q = t.chord;
    const double most = s.band + t.band + touch;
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

/// The part of chord @p s, from 0 at its start to 1 at its end, that is within @p touch of chord
/// @p t; the second less than the first where none is.
std::pair<double, double> partBeside(const LoopSegment& s, const LoopSegment& t, double touch) {
    const Vec2 along = s.b - s.a;
    const Vec2 other = t.b - t.a;
    const double length2 = along.dot(along);
    const double other2 = other.dot(other);
    std::pair<double, double> part{1.0, 0.0};
    // What is within touch of a chord is a disc about either end and the oblong between them,
    // and of a line as much as all three are.
    const auto add = [&part](double from, double to) {
        from = std::max(from, 0.0);
        to = std::min(to, 1.0);
        if (!(from <= to)) return;
        part = part.second < part.first
                   ? std::make_pair(from, to)
                   : std::make_pair(std::min(part.first, from), std::max(part.second, to));
    };
    for (const Vec2& end : {t.a, t.b}) {
        const Vec2 off = s.a - end;
        if (!(length2 > 0.0)) {
            if (off.length() <= touch) add(0.0, 1.0);
            continue;
        }
        const double middle = -off.dot(along) / length2;
        const double left = touch * touch - (off + along * middle).dot(off + along * middle);
        if (left >= 0.0)
            add(middle - std::sqrt(left / length2), middle + std::sqrt(left / length2));
    }
    if (!(other2 > 0.0)) return part;
    double from = 0.0;
    double to = 1.0;
    // Where lo <= start + x * rate <= hi.
    const auto within = [&](double start, double rate, double lo, double hi) {
        if (rate == 0.0) {
            if (!(start >= lo && start <= hi)) to = -1.0;
            return;
        }
        const double one = (lo - start) / rate;
        const double two = (hi - start) / rate;
        from = std::max(from, std::min(one, two));
        to = std::min(to, std::max(one, two));
    };
    const double wide = touch * std::sqrt(other2);
    within(other.cross(s.a - t.a), other.cross(along), -wide, wide);
    within(other.dot(s.a - t.a), other.dot(along), 0.0, other2);
    add(from, to);
    return part;
}

constexpr int kHalvings = 50;

/// The parameter of the curve of @p s, which its chord is all but on, beside @p point of the chord,
/// to within @p near.
double parameterBeside(const LoopSegment& s, const Vec2& point, double near) {
    const Vec2 along = s.b - s.a;
    if (!((point - s.a).dot(along) > 0.0)) return s.t0;
    if (!((point - s.b).dot(along) < 0.0)) return s.t1;
    double before = s.t0;
    double after = s.t1;
    Vec2 from = s.a;
    Vec2 to = s.b;
    for (int i = 0; i < kHalvings && (to - from).length() > near; ++i) {
        const double mid = 0.5 * (before + after);
        const Vec2 here = s.at(mid);
        const bool isBefore = (here - point).dot(along) < 0.0;
        (isBefore ? before : after) = mid;
        (isBefore ? from : to) = here;
    }
    return 0.5 * (before + after);
}

/// How far apart, by the corner between them, chord @p i of @p loop and chord @p j may lie across
/// one another: the corner's own tolerance (LoopSegment::join), where there is one and no other;
/// two half-edges run into it, and may end past one another. Else 0.
double cornerBetween(const LoopPolygon& loop, std::size_t i, std::size_t j) {
    double join = 0.0;
    int corners = 0;
    for (std::size_t k = i; k != j; k = (k + 1) % loop.size()) {
        if (!(loop[k].join > 0.0)) continue;
        if (++corners > 1) return 0.0;
        join = loop[k].join;
    }
    return join;
}

/// What the straight line from @p a to @p b adds to the turns round @p p, by the ray from @p p
/// along u: 1 where it crosses the ray upward, -1 downward.
int turnsOf(const Vec2& a, const Vec2& b, const Vec2& p) {
    if (a.y <= p.y) return b.y > p.y && math::orient2d(a, b, p) > 0 ? 1 : 0;
    return b.y <= p.y && math::orient2d(a, b, p) < 0 ? -1 : 0;
}

/// The same of the curve of @p s; nothing where it passes within @p clear of @p p. Its chord goes
/// round a point farther from it than the curve strays as the curve does.
std::optional<int> turnsOf(const Stretch& s, const Vec2& p, double clear, int halvings) {
    const double off = distanceToSegment(p, s.chord.a, s.chord.b);
    if (off > s.band + clear) return turnsOf(s.chord.a, s.chord.b, p);
    if (off + s.band <= clear || halvings == 0) return std::nullopt;
    const auto one = turnsOf(halfOf(s, false), p, clear, halvings - 1);
    if (!one) return std::nullopt;
    const auto two = turnsOf(halfOf(s, true), p, clear, halvings - 1);
    if (!two) return std::nullopt;
    return *one + *two;
}

/// Looks for the parts of two loops, or of one and itself, that are within a touch of one another,
/// by the bands round their chords, halved until each is as good as its chord. Bounded: two curves
/// that lie along one another are looked at in so many places and no more.
class NearSearch {
public:
    NearSearch(const LoopPolygon& p, const LoopPolygon& q, const UvTolerance& tolerance)
        : loops_{&p, &q}, itself_(&p == &q), tol_(tolerance) {}

    /// Looks at chord @p i of the one, @p s, and chord @p j of the other, @p t. Of one loop the
    /// later is given second.
    void add(std::size_t i, const Stretch& s, std::size_t j, const Stretch& t) {
        chords_ = {i, j};
        corner_ = 0.0;
        if (itself_) {
            // Two that follow one another and go on one way do not come back to one another.
            const LoopPolygon& loop = *loops_[0];
            const bool after = j == i + 1 && samePlace(s.chord.b, t.chord.a);
            const bool before = i == 0 && j + 1 == loop.size() && samePlace(s.chord.a, t.chord.b);
            if (after != before && (after ? goOn(s, t) : goOn(t, s))) return;
            corner_ = std::max(cornerBetween(loop, i, j), cornerBetween(loop, j, i));
        }
        looks_ = std::min(kLooksEach, left_);
        left_ -= looks_;
        longest_ = {};
        look(s, t, 0);
        left_ += looks_;
        for (const std::size_t k : {0U, 1U}) {
            if (longest_[k].to > longest_[k].from) near_[k].longest.push_back(longest_[k]);
        }
    }

    /// Whether any two parts were near one another.
    bool isFound() const { return !near_[0].all.empty(); }

    /// The parts of the first loop and of the second.
    std::array<NearParts, 2> take() { return std::move(near_); }

private:
    static constexpr int kLooksEach = 1 << 14;   ///< at pairs of stretches, for each two chords
    static constexpr int kLooksInAll = 1 << 20;  ///< and for all

    /// Whether a chord that starts at @p b goes on from one that ends at @p a: a circle comes back
    /// to its start but for a rounding.
    bool samePlace(const Vec2& a, const Vec2& b) const {
        return (a.x == b.x && a.y == b.y) || (b - a).length() <= 1e-3 * tol_(a);
    }

    /// Whether @p t follows @p s the same way on, with no corner sharper than square between them;
    /// of two straight ones, which meet nowhere else, than half as sharp again.
    bool goOn(const Stretch& s, const Stretch& t) const {
        const double tolerance = tol_(t.chord.a);
        if (s.band <= tolerance && t.band <= tolerance) {
            const Vec2 one = s.chord.b - s.chord.a;
            const Vec2 two = t.chord.b - t.chord.a;
            return one.dot(two) > -0.5 * one.length() * two.length();
        }
        if (!((s.chord.b - s.at[2]).dot(t.at[0] - t.chord.a) > 0.0)) return false;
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

    void look(const Stretch& s, const Stretch& t, int depth) {
        const double tolerance = tol_(s.chord.a);
        const double touch = std::max(kTouch * tolerance, corner_);
        if (apart(s, t, touch)) return;
        const bool flatS = s.band <= tolerance;
        const bool flatT = t.band <= tolerance;
        if ((flatS && flatT) || depth >= 2 * kMaxRefinement) {
            note(0, s.chord, t.chord, touch);
            note(1, t.chord, s.chord, touch);
            return;
        }
        if (--looks_ < 0) {
            looks_ = 0;
            return;
        }
        const bool first = flatT || (!flatS && s.band >= t.band);
        for (const bool second : {false, true}) {
            const Stretch half = halfOf(first ? s : t, second);
            look(first ? half : s, first ? t : half, depth + 1);
        }
    }

    /// Notes the part of @p s, a piece of the chord looked at of loop @p k, that is within
    /// @p touch of @p t, of the other.
    void note(std::size_t k, const LoopSegment& s, const LoopSegment& t, double touch) {
        const auto [from, to] = partBeside(s, t, touch);
        if (to < from) return;
        const LoopSegment& all = (*loops_[k])[chords_[k]];
        const auto along = [&](double part) {
            const Vec2 point = s.a + (s.b - s.a) * part;
            const double at = parameterBeside(s, point, tol_(point) / 16.0);
            const double length = all.t1 - all.t0;  // 0 where a course stands still
            return static_cast<double>(chords_[k]) + (length != 0.0 ? (at - all.t0) / length : 0.0);
        };
        const LoopPart part{along(from), along(to)};
        near_[k].all.push_back(part);
        if (part.to - part.from > longest_[k].to - longest_[k].from) longest_[k] = part;
    }

    std::array<const LoopPolygon*, 2> loops_;
    const bool itself_;
    const UvTolerance& tol_;
    std::array<NearParts, 2> near_;
    std::array<std::size_t, 2> chords_{};  ///< those looked at
    double corner_ = 0.0;                  ///< how far apart the corner between them lets them lie
    std::array<LoopPart, 2> longest_{};    ///< the longest part of each that is near the other
    int looks_ = 0;
    int left_ = kLooksInAll;
};

/// Tells whether two loops, or one and itself, cross, by points beside them.
///
/// Along a loop, between one part that is near the other, or near the loop itself, and the next,
/// nothing comes near it: so that what lies to its left is one place throughout, for how often the
/// loops go round it, and so is what lies to its right. One point on either side says which. Where
/// loops run along one another it is what lies to the outer side of each.
///
/// The points that lie where none does unless the loops cross are a proof that they do: a loop
/// that does not cross itself goes round no point twice, nor round one the wrong way, and of two
/// that do not cross either one is within the other, or neither has a part of the other in it.
/// Curves that touch, or lie across one another by no more than the points of either may be off,
/// leave no such point.
class BesideSearch {
public:
    BesideSearch(LoopIndex& p, LoopIndex& q, const UvTolerance& tolerance)
        : p_(p), q_(q), itself_(&p == &q), tol_(tolerance) {}

    /// Whether a point beside @p loop, one of the two, says that they cross, with those before it.
    /// @p near are the parts of it that are near the other or itself.
    bool crossesBeside(const LoopPolygon& loop, NearParts near) {
        std::vector<LoopPart>& all = near.all;
        if (all.empty()) return false;
        std::sort(all.begin(), all.end(),
                  [](const LoopPart& a, const LoopPart& b) { return a.from < b.from; });
        double from = all.front().to;
        all.push_back({all.front().from + static_cast<double>(loop.size()), 0.0});
        for (const LoopPart& part : all) {
            if (part.from > from && besideStretch(loop, {from, part.from})) return true;
            from = std::max(from, part.to);
        }
        return std::any_of(near.longest.begin(), near.longest.end(),
                           [&](const LoopPart& part) { return besidePlace(loop, part); });
    }

private:
    /// How far beside a loop a point is taken, and how clear of both it must be, in tolerances:
    /// one beside a stretch where nothing touches it is clear of the other too. Loops that lie
    /// across one another by no more than twice that leave no such point.
    static constexpr double kBeside = 2.5;
    static constexpr double kPointClear = 2.0;

    /// Beside a stretch of @p loop that nothing is near: midway along the longest chord in it, or
    /// the longest part of one, where a corner is furthest.
    bool besideStretch(const LoopPolygon& loop, const LoopPart& stretch) {
        LoopPart longest;
        double length = 0.0;
        for (LoopPart part = stretch; part.from < stretch.to; part.from = part.to) {
            part.to = std::min(stretch.to, std::floor(part.from) + 1.0);
            const LoopSegment& chord = loop[static_cast<std::size_t>(part.from) % loop.size()];
            const double size = (part.to - part.from) * (chord.b - chord.a).length();
            if (size > length) {
                length = size;
                longest = part;
            }
        }
        return length > 0.0 && besidePlace(loop, longest);
    }

    /// Whether a point beside @p loop midway along @p part of a chord, to its left or its right,
    /// says that they cross.
    bool besidePlace(const LoopPolygon& loop, const LoopPart& part) {
        const LoopSegment& s = loop[static_cast<std::size_t>(part.from) % loop.size()];
        const double along = 0.5 * (part.from + part.to) - std::floor(part.from);
        const double t = s.t0 + along * (s.t1 - s.t0);
        const Vec2 at = s.at(t);
        const Vec2 way = s.wayAt(t);
        const double tolerance = tol_(at);
        const Vec2 aside = Vec2(-way.y, way.x) * (kBeside * tolerance / way.length());
        return isCrossed(at + aside, kPointClear * tolerance) ||
               isCrossed(at - aside, kPointClear * tolerance);
    }

    /// Whether @p point says that they cross, with those before it. One that is not @p clear of
    /// both loops says nothing.
    bool isCrossed(const Vec2& point, double clear) {
        const std::optional<int> one = p_.winding(point, clear);
        if (!one) return false;
        if (itself_) return *one != 0 && *one != p_.way();
        const std::optional<int> other = q_.winding(point, clear);
        if (!other) return false;
        inBoth_ = inBoth_ || (*one != 0 && *other != 0);
        inOne_ = inOne_ || (*one != 0 && *other == 0);
        inOther_ = inOther_ || (*one == 0 && *other != 0);
        return inBoth_ && inOne_ && inOther_;
    }

    LoopIndex& p_;
    LoopIndex& q_;
    const bool itself_;
    const UvTolerance& tol_;
    /// Points clear of both loops have been found in both of them, or in one alone.
    bool inBoth_ = false, inOne_ = false, inOther_ = false;
};

void addTo(NearParts& all, const NearParts& more) {
    all.all.insert(all.all.end(), more.all.begin(), more.all.end());
    all.longest.insert(all.longest.end(), more.longest.begin(), more.longest.end());
}

bool finitePoint(const Vec2& p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

/// The box round the curve of @p s: its chord's, grown by as far as it strays, and by a thousand
/// times what distanceToSegment rounds by.
UvExtent boxOf(const Stretch& s) {
    const Vec2& a = s.chord.a;
    const Vec2& b = s.chord.b;
    const double most =
        s.band + 1e-12 * (1.0 + std::abs(a.x) + std::abs(a.y) + std::abs(b.x) + std::abs(b.y));
    return {std::min(a.x, b.x) - most, std::min(a.y, b.y) - most, std::max(a.x, b.x) + most,
            std::max(a.y, b.y) + most};
}

/// The box round the curve of @p s and all that may touch it.
UvExtent boxOfTouch(const Stretch& s, const UvTolerance& tolerance) {
    const UvExtent box = boxOf(s);
    const double touch = kTouch * tolerance(s.chord.a);
    return {box.x0 - touch, box.y0 - touch, box.x1 + touch, box.y1 + touch};
}

/// The most heights an index is parted into, and how many entries for each stretch it allows
/// before it is parted into fewer (long ones, such as an outer loop's sides, span many).
constexpr std::size_t kMaxBuckets = 1024;
constexpr std::size_t kEntriesPerStretch = 16;

/// How far a point of a surface goes, at the most, for how far it goes in a chart of @p scale, its
/// derivatives there being @p d.
double speedIn(const geo::SurfaceDerivatives& d, const Vec2& scale) {
    return std::max(d.du.length() / scale.x, d.dv.length() / scale.y);
}

}  // namespace

LoopChart::LoopChart(const geo::Surface& surface, const std::vector<const LoopPolygon*>& loops)
    : surface_(surface) {
    if (surface.kind() == geo::SurfaceKind::Plane) return;
    Vec2 most;
    for (const LoopPolygon* loop : loops) {
        for (const LoopSegment& s : *loop) {
            const geo::SurfaceDerivatives d = surface.derivatives(s.a.x, s.a.y);
            most = {std::max(most.x, d.du.length()), std::max(most.y, d.dv.length())};
        }
    }
    if (most.x > 0.0 && std::isfinite(most.x)) scale_.x = most.x;
    if (most.y > 0.0 && std::isfinite(most.y)) scale_.y = most.y;
}

LoopPolygon LoopChart::inLengths(const LoopPolygon& loop) const {
    const auto scaled = [this](const Vec2& p) { return Vec2(p.x * scale_.x, p.y * scale_.y); };
    LoopPolygon out = loop;
    for (LoopSegment& s : out) {
        if (s.join > 0.0) {
            const geo::SurfaceDerivatives d = surface_.derivatives(s.b.x, s.b.y);
            const double speed = speedIn(d, scale_);
            if (speed > 0.0) s.join *= speedIn(d, {1.0, 1.0}) / speed;
        }
        s.scale = scale_;
        s.shift = scaled(s.shift);
        s.a = scaled(s.a);
        s.b = scaled(s.b);
    }
    return out;
}

UvTolerance LoopChart::tolerance(double linear) const {
    return [surface = &surface_, scale = scale_, linear](const Vec2& p) {
        const double speed = speedIn(surface->derivatives(p.x / scale.x, p.y / scale.y), scale);
        return speed > 0.0 ? linear / speed : std::numeric_limits<double>::infinity();
    };
}

LoopIndex::LoopIndex(const LoopPolygon& loop) : loop_(loop) {
    const std::size_t n = loop.size();
    stretches_.reserve(n);
    for (const LoopSegment& s : loop) stretches_.push_back(stretchOf(s));
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& end = loop[i].b;
        const Vec2& next = loop[(i + 1) % n].a;
        if (end.x == next.x && end.y == next.y) continue;
        LoopSegment way;
        way.a = end;
        way.b = next;
        stretches_.push_back({way, {end, (end + next) * 0.5, next}, 0.0});
    }
    finite_ = std::all_of(stretches_.begin(), stretches_.end(), [](const Stretch& s) {
        return finitePoint(s.chord.a) && finitePoint(s.chord.b) && std::isfinite(s.band);
    });
    if (!finite_ || stretches_.empty()) return;
    boxes_.reserve(stretches_.size());
    for (const Stretch& s : stretches_) boxes_.push_back(boxOf(s));
    extent_ = boxes_.front();
    for (const UvExtent& box : boxes_) {
        extent_ = {std::min(extent_.x0, box.x0), std::min(extent_.y0, box.y0),
                   std::max(extent_.x1, box.x1), std::max(extent_.y1, box.y1)};
    }
    way_ = signedArea(loop) < 0.0 ? -1 : 1;
    fillBuckets();
    seen_.assign(stretches_.size(), 0);
}

int LoopIndex::bucketOf(double y) const {
    const double f = std::floor((y - extent_.y0) * perHeight_);
    const auto last = static_cast<double>(starts_.size() - 2);
    // Monotone in y, whatever the rounding; past the ends, the end one.
    return f > 0.0 ? static_cast<int>(std::min(f, last)) : 0;
}

void LoopIndex::fillBuckets() {
    const double height = extent_.y1 - extent_.y0;
    std::size_t count = std::clamp<std::size_t>(stretches_.size() / 2, 1, kMaxBuckets);
    for (;; count = (count + 1) / 2) {
        starts_.assign(count + 1, 0);
        perHeight_ = static_cast<double>(count) / height;
        std::size_t entries = 0;
        for (const UvExtent& box : boxes_) {
            entries += static_cast<std::size_t>(bucketOf(box.y1) - bucketOf(box.y0) + 1);
        }
        if (entries <= kEntriesPerStretch * boxes_.size() || count == 1) break;
    }
    // How many each has, then where each ends, then each filled from its end down.
    const auto eachOf = [&](std::size_t i, const auto& f) {
        const int last = bucketOf(boxes_[i].y1);
        for (int b = bucketOf(boxes_[i].y0); b <= last; ++b)
            f(starts_[static_cast<std::size_t>(b)]);
    };
    for (std::size_t i = 0; i < boxes_.size(); ++i) eachOf(i, [](std::size_t& at) { ++at; });
    std::partial_sum(starts_.begin(), starts_.end(), starts_.begin());
    inBuckets_.resize(starts_.back());
    for (std::size_t i = boxes_.size(); i-- > 0;) {
        eachOf(i, [&](std::size_t& at) { inBuckets_[--at] = static_cast<int>(i); });
    }
}

template <class Look>
bool LoopIndex::anyBeside(const UvExtent& box, const Look& look) {
    if (!box.meets(extent_)) return false;
    const int search = ++searches_;
    const int last = bucketOf(box.y1);
    for (int b = bucketOf(box.y0); b <= last; ++b) {
        const auto bucket = static_cast<std::size_t>(b);
        for (std::size_t at = starts_[bucket]; at < starts_[bucket + 1]; ++at) {
            const auto k = static_cast<std::size_t>(inBuckets_[at]);
            if (seen_[k] == search) continue;
            seen_[k] = search;
            if (box.meets(boxes_[k]) && look(k)) return true;
        }
    }
    return false;
}

std::optional<int> LoopIndex::winding(const Vec2& point, double clear) {
    if (!finite_ || !finitePoint(point)) return std::nullopt;
    if (stretches_.empty()) return 0;
    // What lies on the ray from the point along u, or within its clearance.
    const UvExtent ray = {point.x - clear, point.y - clear, std::numeric_limits<double>::infinity(),
                          point.y + clear};
    int turns = 0;
    const bool near = anyBeside(ray, [&](std::size_t k) {
        const auto own = turnsOf(stretches_[k], point, clear, kMaxRefinement);
        turns += own.value_or(0);
        return !own;
    });
    if (near) return std::nullopt;
    return turns;
}

bool LoopIndex::clearly(math::Containment side, const Vec2& point, const UvTolerance& tolerance) {
    const std::optional<int> round = winding(point, kClear * tolerance(point));
    return round && (*round != 0 ? math::Containment::Inside : math::Containment::Outside) == side;
}

const NearParts& LoopIndex::nearItself(const UvTolerance& tolerance) {
    if (own_) return *own_;
    NearSearch search(loop_, loop_, tolerance);
    for (std::size_t i = 0; finite_ && i < loop_.size(); ++i) {
        anyBeside(boxOfTouch(stretches_[i], tolerance), [&](std::size_t k) {
            if (k > i && k < loop_.size()) search.add(i, stretches_[i], k, stretches_[k]);
            return false;
        });
    }
    std::array<NearParts, 2> found = search.take();
    addTo(found[0], found[1]);
    return own_.emplace(std::move(found[0]));
}

bool LoopIndex::selfIntersects(const UvTolerance& tolerance) {
    return BesideSearch(*this, *this, tolerance).crossesBeside(loop_, nearItself(tolerance));
}

bool LoopIndex::crosses(LoopIndex& other, const UvTolerance& tolerance) {
    if (!finite_ || !other.finite_) return false;
    // The one of fewer chords is gone through, and the other searched.
    if (other.loop_.size() < loop_.size()) return other.crosses(*this, tolerance);
    NearSearch search(loop_, other.loop_, tolerance);
    for (std::size_t i = 0; i < loop_.size(); ++i) {
        other.anyBeside(boxOfTouch(stretches_[i], tolerance), [&](std::size_t k) {
            if (k < other.loop_.size()) search.add(i, stretches_[i], k, other.stretches_[k]);
            return false;
        });
    }
    std::array<NearParts, 2> near = search.take();
    if (near[0].all.empty()) return false;
    addTo(near[0], nearItself(tolerance));
    addTo(near[1], other.nearItself(tolerance));
    BesideSearch beside(*this, other, tolerance);
    return beside.crossesBeside(loop_, std::move(near[0])) ||
           beside.crossesBeside(other.loop_, std::move(near[1]));
}

Vec2 LoopIndex::at(double place) const {
    const double whole = std::floor(place);
    const LoopSegment& s = loop_[static_cast<std::size_t>(whole) % loop_.size()];
    return s.at(s.t0 + (place - whole) * (s.t1 - s.t0));
}

std::optional<Vec2> LoopIndex::meets(LoopIndex& other, double near) {
    if (!finite_ || !other.finite_) return std::nullopt;
    if (other.loop_.size() < loop_.size()) return other.meets(*this, near);
    const UvTolerance tolerance = [near](const Vec2&) { return near / kTouch; };
    NearSearch search(loop_, other.loop_, tolerance);
    for (std::size_t i = 0; i < loop_.size(); ++i) {
        const bool isNear =
            other.anyBeside(boxOfTouch(stretches_[i], tolerance), [&](std::size_t k) {
                if (k < other.loop_.size()) search.add(i, stretches_[i], k, other.stretches_[k]);
                return search.isFound();
            });
        if (isNear) return at(search.take()[0].all.front().from);
    }
    return std::nullopt;
}

std::optional<Vec2> LoopIndex::meetsItself(double near) {
    if (!finite_) return std::nullopt;
    const UvTolerance tolerance = [near](const Vec2&) { return near / kTouch; };
    const std::size_t n = loop_.size();
    NearSearch search(loop_, loop_, tolerance);
    for (std::size_t i = 0; i < n; ++i) {
        const bool isNear = anyBeside(boxOfTouch(stretches_[i], tolerance), [&](std::size_t k) {
            const bool follows = k == i + 1 || (i == 0 && k + 1 == n);
            if (k > i && k < n && !follows) search.add(i, stretches_[i], k, stretches_[k]);
            return search.isFound();
        });
        if (isNear) return at(search.take()[0].all.front().from);
    }
    own_.reset();  // it may be another tolerance's
    if (!selfIntersects(tolerance)) return std::nullopt;
    // Chords that follow one another: they cross away from the corner between them.
    const std::vector<LoopPart>& all = nearItself(tolerance).all;
    const auto away = std::find_if(all.begin(), all.end(), [&](const LoopPart& part) {
        const auto isCorner = [&](double place) {
            const double corner = std::round(place);
            const auto last = static_cast<std::size_t>(corner) + n - 1;
            return place == corner && loop_[last % n].join > 0.0;
        };
        return !isCorner(part.from) && !isCorner(part.to);
    });
    return at((away != all.end() ? *away : all.front()).from);
}

void eachMeeting(const std::vector<UvExtent>& boxes,
                 const std::function<void(std::size_t, std::size_t)>& look) {
    if (boxes.empty()) return;
    // Swept along the way in which they are the narrower, for the whole they take up.
    double wide = 0.0;
    double high = 0.0;
    UvExtent all = boxes.front();
    for (const UvExtent& b : boxes) {
        wide += b.x1 - b.x0;
        high += b.y1 - b.y0;
        all = {std::min(all.x0, b.x0), std::min(all.y0, b.y0), std::max(all.x1, b.x1),
               std::max(all.y1, b.y1)};
    }
    const bool alongX = wide * (all.y1 - all.y0) <= high * (all.x1 - all.x0);
    const auto from = [&](std::size_t i) { return alongX ? boxes[i].x0 : boxes[i].y0; };
    const auto to = [&](std::size_t i) { return alongX ? boxes[i].x1 : boxes[i].y1; };
    std::vector<std::size_t> order(boxes.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t i, std::size_t j) { return from(i) < from(j); });
    for (std::size_t a = 0; a < order.size(); ++a) {
        for (std::size_t b = a + 1; b < order.size() && from(order[b]) <= to(order[a]); ++b) {
            if (!boxes[order[a]].meets(boxes[order[b]])) continue;
            look(std::min(order[a], order[b]), std::max(order[a], order[b]));
        }
    }
}

}  // namespace hz::topo::detail
