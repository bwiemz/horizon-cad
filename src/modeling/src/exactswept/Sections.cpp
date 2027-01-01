#include "Sections.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <utility>

#include "../Gauss.h"
#include "../exactboolean/Work.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How far along @p curve, from 0 to 1, something changes: at its ends, eight times each time round
/// a curve that goes round something, and at a B-spline's knots and midway between them.
std::vector<double> partsOf(const LoopCurve& curve) {
    std::vector<double> parts{0.0};
    if (curve.kind == LoopCurve::Kind::Spline) {
        for (const double knot : curve.spline->knots()) {
            if (!(knot > parts.back())) continue;
            parts.push_back(0.5 * (parts.back() + knot));
            parts.push_back(knot);
        }
        if (!curve.forward) {
            for (double& part : parts) part = 1.0 - part;
            std::reverse(parts.begin(), parts.end());
        }
        return parts;
    }
    const int n = curve.curved()
                      ? std::max(1, static_cast<int>(std::ceil(curve.sweep / (math::kPi / 4.0))))
                      : 1;
    for (int k = 1; k <= n; ++k) parts.push_back(static_cast<double>(k) / n);
    return parts;
}

/// Has @p add take places along @p curve, an ellipse or a B-spline, with how much of its length
/// each counts for.
template <class Add>
void alongFree(const LoopCurve& curve, const Add& add) {
    const std::vector<double> parts = partsOf(curve);
    for (std::size_t i = 1; i < parts.size(); ++i) {
        gaussBetween(parts[i - 1], parts[i], [&](double f, double counts) {
            const double own = curve.ownAt(f);
            add(curve.ownPoint(own), curve.ownRun(own).length() * curve.sweep * counts);
        });
    }
}

double lengthOf(const LoopCurve& curve) {
    if (!curve.curved()) return (curve.end - curve.start).length();
    if (curve.isRound()) return curve.radius * curve.sweep;
    double length = 0.0;
    alongFree(curve, [&](const Vec2&, double counts) { length += counts; });
    return length;
}

/// The middle of @p curve, by length.
Vec2 middleOf(const LoopCurve& curve) {
    if (!curve.curved()) return (curve.start + curve.end) * 0.5;
    if (!curve.isRound()) {
        Vec2 moment;
        double length = 0.0;
        alongFree(curve, [&](const Vec2& at, double counts) {
            moment += at * counts;
            length += counts;
        });
        return moment / length;
    }
    const double half = 0.5 * curve.sweep;
    const double mid = curve.ownStart + half;
    return curve.center +
           Vec2(std::cos(mid), std::sin(mid)) * (curve.radius * std::sin(half) / half);
}

/// Two sections as seen side by side: from the middle of each, with the line that their planes meet
/// in, or one like it, for the first axis.
struct Side {
    const LoftOutline& of;
    Vec2 first, second;

    Side(const LoftOutline& section, const Vec3& axis, double counts) : of(section) {
        const draft::SketchPlane& plane = section.plane();
        const Vec3 up = section.way().cross(axis) * counts;
        first = {axis.dot(plane.xAxis()), axis.dot(plane.yAxis())};
        second = {up.dot(plane.xAxis()), up.dot(plane.yAxis())};
    }

    Vec2 seen(const Vec2& by) const { return {by.dot(first), by.dot(second)}; }
    Vec2 at(double place) const { return seen(of.at(place) - of.centre()); }
    Vec2 runs(double place) const { return seen(of.runs(place)); }
};

/// How far @p a and @p b are apart round an outline.
double apart(double a, double b) {
    const double d = wrapped(a - b);
    return std::min(d, 1.0 - d);
}

/// The one of @p places, which are in order, that is nearest to @p place, and how near it and the
/// next one are.
struct Nearest {
    std::size_t which = 0;
    double by = 1.0, next = 1.0;
};

Nearest nearestTo(const std::vector<double>& places, double place) {
    Nearest found;
    const std::size_t n = places.size();
    const auto after = std::lower_bound(places.begin(), places.end(), wrapped(place));
    const std::size_t from = static_cast<std::size_t>(after - places.begin()) + n;
    // Of so many round it, the two nearest are among the two before it and the two after.
    const std::size_t reach = std::min<std::size_t>(n, 4);
    for (std::size_t k = 0; k < reach; ++k) {
        const std::size_t i = (from + k + n - reach / 2) % n;
        const double by = apart(places[i], place);
        if (by < found.by) {
            found.next = found.by;
            found.by = by;
            found.which = i;
        } else {
            found.next = std::min(found.next, by);
        }
    }
    return found;
}

/// How far @p to is on from @p from: back where that is less far.
double onFrom(double from, double to) {
    const double by = wrapped(to - from);
    return by > 0.5 ? by - 1.0 : by;
}

/// Adds to @p pairs each of @p places, the places of the section @p from, that lies between two or
/// more of @p others which it is the nearest to of all: with the middle of these, as a corner goes
/// with the middle of what rounds it. @p turn is how far on the others are.
void pairWithMiddles(const std::vector<double>& places, const std::vector<double>& others,
                     double turn, std::size_t from, Pairs& pairs) {
    std::vector<std::array<double, 2>> reach(places.size(), {0.0, 0.0});
    for (const double other : others) {
        const Nearest nearest = nearestTo(places, other - turn);
        if (nearest.next - nearest.by <= 1e-9) continue;  // halfway between two of them
        const std::size_t i = nearest.which;
        const double by = onFrom(places[i], other - turn);
        reach[i] = {std::min(reach[i][0], by), std::max(reach[i][1], by)};
    }
    for (std::size_t i = 0; i < places.size(); ++i) {
        if (!(reach[i][0] < 0.0 && reach[i][1] > 0.0)) continue;
        std::array<double, 2> pair{};
        pair[from] = places[i];
        pair[1 - from] = wrapped(places[i] + 0.5 * (reach[i][0] + reach[i][1]) + turn);
        pairs.push_back(pair);
    }
}

/// Adds to @p pairs which of @p marks go with which of @p corners, places of the next section whose
/// @p turn is how far on they are: those that are the middle of some of the others, and those that
/// are each other's nearest.
void pairNearest(const std::vector<double>& marks, const std::vector<double>& corners, double turn,
                 Pairs& pairs) {
    pairWithMiddles(marks, corners, turn, 0, pairs);
    pairWithMiddles(corners, marks, -turn, 1, pairs);
    const Pairs middles = pairs;
    for (const double corner : corners) {
        const Nearest mark = nearestTo(marks, corner - turn);
        const Nearest back = nearestTo(corners, marks[mark.which] + turn);
        if (corners[back.which] != corner || 2.0 * mark.by > std::min(mark.next, back.next) ||
            std::any_of(middles.begin(), middles.end(), [&](const auto& pair) {
                return pair[0] == marks[mark.which] || pair[1] == corner;
            })) {
            continue;
        }
        pairs.push_back({marks[mark.which], corner});
    }
}

/// The places where something changes on @p section: its corners, and between them those of
/// partsOf().
std::vector<double> breaksOf(const LoftOutline& section) {
    std::vector<double> breaks;
    const auto& curves = section.loop().curves;
    for (std::size_t i = 0; i < curves.size(); ++i) {
        const double from = section.starts()[i], to = section.starts()[i + 1];
        const std::vector<double> parts = partsOf(curves[i]);
        for (std::size_t k = 0; k + 1 < parts.size(); ++k) {
            breaks.push_back(from + (to - from) * parts[k]);
        }
    }
    return breaks;
}

/// How far on @p b starts, against @p a, where the two lie best on one another: where the mean of
/// what a place of one and that of the other have in common, |a|.|b| cos of the angle between them,
/// is most.
double turnBetween(const Side& a, const Side& b) {
    constexpr int kTurns = 360;
    std::vector<Vec2> onA, onB;
    for (int i = 0; i < kTurns; ++i) {
        onA.push_back(a.at(static_cast<double>(i) / kTurns));
        onB.push_back(b.at(static_cast<double>(i) / kTurns));
    }
    int best = 0;
    double most = 0.0;
    for (int turn = 0; turn < kTurns; ++turn) {
        double sum = 0.0;
        for (int i = 0; i < kTurns; ++i) {
            sum += onA[static_cast<std::size_t>(i)].dot(
                onB[static_cast<std::size_t>((i + turn) % kTurns)]);
        }
        // Of two as good but for rounding, the first.
        if (turn == 0 || sum > most + 1e-9 * std::abs(most)) {
            most = sum;
            best = turn;
        }
    }
    // Then where its slope is none, each part of it where nothing changes integrated exactly, or as
    // good as.
    const std::vector<double> breaksA = breaksOf(a.of), breaksB = breaksOf(b.of);
    const auto slope = [&](double turn) {
        stopIfCancelled();
        std::vector<double> breaks = breaksA;
        for (const double place : breaksB) breaks.push_back(wrapped(place - turn));
        std::sort(breaks.begin(), breaks.end());
        breaks.push_back(breaks.front() + 1.0);
        double sum = 0.0;
        for (std::size_t i = 0; i + 1 < breaks.size(); ++i) {
            if (!(breaks[i + 1] > breaks[i])) continue;
            gaussBetween(breaks[i], breaks[i + 1], [&](double at, double counts) {
                sum += counts * a.at(wrapped(at)).dot(b.runs(wrapped(at + turn)));
            });
        }
        return sum;
    };
    double low = static_cast<double>(best - 1) / kTurns,
           high = static_cast<double>(best + 1) / kTurns;
    double atLow = slope(low), atHigh = slope(high);
    if (!(atLow > 0.0 && atHigh < 0.0)) return static_cast<double>(best) / kTurns;
    double turn = 0.5 * (low + high);
    for (int i = 0; i < 60 && high - low > 1e-15; ++i) {
        // By the chord, the end that stays counting for half each time (Illinois).
        turn = (low * atHigh - high * atLow) / (atHigh - atLow);
        if (!(turn > low && turn < high)) turn = 0.5 * (low + high);
        const double here = slope(turn);
        if (here == 0.0) break;
        if (here > 0.0) {
            low = turn;
            atLow = here;
            atHigh *= 0.5;
        } else {
            high = turn;
            atHigh = here;
            atLow *= 0.5;
        }
    }
    return turn;
}

/// The corner of @p b that goes with the first of @p a, both having as many: the one with which all
/// of them lie nearest to one another.
std::size_t firstOf(const Side& a, const Side& b) {
    const std::vector<double> cornersA = a.of.corners(), cornersB = b.of.corners();
    const std::size_t n = cornersA.size();
    std::vector<Vec2> onA, onB;
    for (std::size_t j = 0; j < n; ++j) {
        onA.push_back(a.at(cornersA[j]));
        onB.push_back(b.at(cornersB[j]));
    }
    double sizeA = 0.0, sizeB = 0.0;
    for (std::size_t j = 0; j < n; ++j) {
        sizeA += onA[j].dot(onA[j]);
        sizeB += onB[j].dot(onB[j]);
    }
    const double same = 1e-9 * std::sqrt(sizeA * sizeB);
    std::size_t best = 0;
    double most = 0.0, turned = 0.0;
    for (std::size_t first = 0; first < n; ++first) {
        stopIfCancelled();
        // The sum of the squares of how far they are apart is least where this is most.
        double sum = 0.0, turns = 0.0;
        for (std::size_t j = 0; j < n; ++j) {
            const Vec2& to = onB[(j + first) % n];
            sum += onA[j].dot(to);
            turns += onA[j].cross(to);
        }
        // Of two as good but for rounding, as for a square over one turned by an eighth, the one
        // that turns counter-clockwise: which is drawn first says nothing.
        if (first == 0 || sum > most + same || (sum >= most - same && turns > turned + same)) {
            most = sum;
            turned = turns;
            best = first;
        }
    }
    return best;
}

/// @p pairs in order of the first section's places, the next one's going up from the first's.
Pairs inOrder(Pairs pairs) {
    std::sort(pairs.begin(), pairs.end());
    for (auto& pair : pairs) {
        pair[1] = pairs.front()[1] + wrapped(pair[1] - pairs.front()[1]);
    }
    return pairs;
}

}  // namespace

double wrapped(double place) {
    const double rest = place - std::floor(place);
    return rest < 1.0 ? rest : 0.0;
}

LoftOutline::LoftOutline(const draft::SketchPlane& plane, Loop loop, bool isTurned,
                         std::string name)
    : m_plane(plane), m_loop(std::move(loop)), m_way(plane.normal()), m_name(std::move(name)) {
    if (isTurned) {
        reverse(m_loop);
        m_way = m_way * -1.0;
    }
    m_starts.push_back(0.0);
    Vec2 moment;
    for (const LoopCurve& curve : m_loop.curves) {
        const double length = lengthOf(curve);
        moment += middleOf(curve) * length;
        m_length += length;
        m_starts.push_back(m_length);
    }
    for (double& start : m_starts) start /= m_length;
    m_centre = moment / m_length;
}

LoftOutline LoftOutline::pointFrom(const LoftOutline& next, const Vec3& at, bool isRounded,
                                   std::string name) {
    LoftOutline point = next;
    const draft::SketchPlane& plane = next.plane();
    const Vec3 by = at - plane.localToWorld(next.centre());
    point.m_plane = draft::SketchPlane(plane.origin() + by, plane.normal(), plane.xAxis());
    point.m_name = std::move(name);
    point.m_point = at;
    point.m_isRounded = isRounded;
    return point;
}

Vec3 LoftOutline::placeAt(double place) const {
    return m_point ? *m_point : m_plane.localToWorld(at(place));
}

Vec3 LoftOutline::area() const {
    double area = 0.0;
    for (const LoopCurve& curve : m_loop.curves) {
        area += 0.5 * (curve.start - m_centre).cross(curve.end - m_centre);
        if (!curve.curved()) continue;
        if (!curve.isRound()) {
            area += 0.5 * (twiceSweptArea(curve) - curve.start.cross(curve.end));
            continue;
        }
        const double beyond =
            0.5 * curve.radius * curve.radius * (curve.sweep - std::sin(curve.sweep));
        area += curve.forward ? beyond : -beyond;
    }
    return m_way * std::abs(area);
}

std::vector<double> LoftOutline::corners() const {
    if (isWhole()) return {};
    return {m_starts.begin(), m_starts.end() - 1};
}

std::size_t LoftOutline::curveAt(double place) const {
    const auto after = std::upper_bound(m_starts.begin(), m_starts.end(), wrapped(place));
    const auto i = static_cast<std::size_t>(std::distance(m_starts.begin(), after));
    return std::min(i - 1, m_loop.curves.size() - 1);
}

double LoftOutline::along(std::size_t curve, double place) const {
    return (place - m_starts[curve]) / (m_starts[curve + 1] - m_starts[curve]);
}

Vec2 LoftOutline::at(double place) const {
    place = wrapped(place);
    const std::size_t i = curveAt(place);
    const LoopCurve& curve = m_loop.curves[i];
    const double f = along(i, place);
    if (!curve.curved()) return curve.start + (curve.end - curve.start) * f;
    return curve.ownPoint(curve.ownAt(f));
}

Vec2 LoftOutline::runs(double place) const {
    const std::size_t i = curveAt(place);
    const LoopCurve& curve = m_loop.curves[i];
    if (!curve.curved()) {
        const Vec2 by = curve.end - curve.start;
        return by * (m_length / by.length());
    }
    const Vec2 way =
        curve.ownRun(curve.ownAt(along(i, wrapped(place)))) * (curve.forward ? 1.0 : -1.0);
    return way * (curve.isRound() ? m_length / curve.radius
                                  : curve.sweep / (m_starts[i + 1] - m_starts[i]));
}

double LoftOutline::nearestTo(const Vec2& point) const {
    double best = 0.0, least = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < m_loop.curves.size(); ++i) {
        const LoopCurve& curve = m_loop.curves[i];
        const auto offer = [&](double f, const Vec2& at) {
            const double by = at.distanceTo(point);
            if (by >= least) return;
            least = by;
            best = m_starts[i] + f * (m_starts[i + 1] - m_starts[i]);
        };
        if (!curve.curved()) {
            const Vec2 run = curve.end - curve.start;
            const double f =
                std::clamp((point - curve.start).dot(run) / run.lengthSquared(), 0.0, 1.0);
            offer(f, curve.start + run * f);
            continue;
        }
        // From where it comes nearer to where it goes farther, between places that are closer than
        // it turns.
        const auto away = [&](double f) {
            const double own = curve.ownAt(f);
            return (curve.ownPoint(own) - point).dot(curve.ownRun(own)) *
                   (curve.forward ? 1.0 : -1.0);
        };
        std::vector<double> places{0.0};
        const std::vector<double> parts = partsOf(curve);
        for (std::size_t k = 1; k < parts.size(); ++k) {
            constexpr int kEach = 8;
            for (int n = 1; n <= kEach; ++n) {
                places.push_back(parts[k - 1] + (parts[k] - parts[k - 1]) * n / kEach);
            }
        }
        double before = away(0.0);
        offer(0.0, curve.ownPoint(curve.ownAt(0.0)));
        for (std::size_t k = 1; k < places.size(); ++k) {
            const double after = away(places[k]);
            offer(places[k], curve.ownPoint(curve.ownAt(places[k])));
            if (before < 0.0 && after > 0.0) {
                double low = places[k - 1], high = places[k];
                for (int n = 0; n < 60 && high - low > 1e-16; ++n) {
                    const double mid = 0.5 * (low + high);
                    (away(mid) < 0.0 ? low : high) = mid;
                }
                offer(low, curve.ownPoint(curve.ownAt(low)));
            }
            before = after;
        }
    }
    return wrapped(best);
}

bool LoftOutline::isSharpAt(double place) const {
    const std::size_t after = curveAt(place);
    if (isWhole() || m_starts[after] != wrapped(place)) return false;
    const auto way = [&](std::size_t i, bool isEnd) {
        const LoopCurve& curve = m_loop.curves[i];
        if (!curve.curved()) return curve.end - curve.start;
        return curve.ownRun(curve.ownAt(isEnd ? 1.0 : 0.0)) * (curve.forward ? 1.0 : -1.0);
    };
    const std::size_t n = m_loop.curves.size();
    const Vec2 to = way((after + n - 1) % n, true), from = way(after, false);
    return std::abs(std::atan2(to.cross(from), to.dot(from))) > kSmoothTurn;
}

double across(const Pairs& pairs, double place, std::size_t from) {
    const std::size_t to = 1 - from;
    const double start = pairs.front()[from];
    const double at = start + wrapped(place - start);
    std::size_t i = pairs.size() - 1;
    while (i > 0 && pairs[i][from] > at) --i;
    const bool isLast = i + 1 == pairs.size();
    const double nextFrom = isLast ? start + 1.0 : pairs[i + 1][from];
    const double nextTo = isLast ? pairs.front()[to] + 1.0 : pairs[i + 1][to];
    const double f = (at - pairs[i][from]) / (nextFrom - pairs[i][from]);
    return wrapped(pairs[i][to] + (nextTo - pairs[i][to]) * f);
}

Pairs matched(const LoftOutline& a, const std::vector<double>& marks, const LoftOutline& b) {
    // The two side by side. What lies across the line that the planes meet in counts for less the
    // more they lean, as one sees it from the other, but no less than half.
    const Vec3 meets = a.way().cross(b.way());
    const double lean = meets.length();
    const Vec3 axis = lean > 1e-9 ? meets / lean : a.plane().xAxis();
    const Side sideA(a, axis, 1.0);
    const Side sideB(b, axis, std::max(a.way().dot(b.way()), 0.5));

    const std::vector<double> cornersA = a.corners(), cornersB = b.corners();
    Pairs pairs;
    if (!cornersA.empty() && cornersA.size() == cornersB.size()) {
        const std::size_t first = firstOf(sideA, sideB);
        for (std::size_t j = 0; j < cornersA.size(); ++j) {
            pairs.push_back({cornersA[j], cornersB[(j + first) % cornersB.size()]});
        }
        return inOrder(std::move(pairs));
    }
    const double turn = turnBetween(sideA, sideB);
    if (!marks.empty() && !cornersB.empty()) pairNearest(marks, cornersB, turn, pairs);
    if (pairs.empty()) pairs.push_back({0.0, wrapped(turn)});
    return inOrder(std::move(pairs));
}

Pairs matchedThrough(Pairs held, const std::vector<double>& marks, const LoftOutline& b) {
    held = inOrder(std::move(held));
    // Both as places of the first, from the first held one on, and beside those of the next what
    // they are there.
    const double start = held.front()[0];
    std::vector<double> ends, ours, theirs;
    std::map<double, double> onNext;
    for (const auto& pair : held) {
        ends.push_back(wrapped(pair[0] - start));
        onNext.emplace(ends.back(), wrapped(pair[1]));
    }
    ours = theirs = ends;
    for (const double place : marks) {
        const double at = wrapped(place - start);
        if (std::find(ends.begin(), ends.end(), at) == ends.end()) ours.push_back(at);
    }
    for (const double place : b.corners()) {
        if (std::any_of(held.begin(), held.end(),
                        [&](const auto& pair) { return wrapped(pair[1]) == place; })) {
            continue;
        }
        const double at = wrapped(across(held, place, 1) - start);
        if (onNext.emplace(at, place).second) theirs.push_back(at);
    }
    std::sort(ours.begin(), ours.end());
    std::sort(theirs.begin(), theirs.end());
    Pairs nearest;
    pairNearest(ours, theirs, 0.0, nearest);
    std::sort(nearest.begin(), nearest.end());

    Pairs pairs = held;
    for (std::size_t i = 0; i < ends.size(); ++i) {
        const double from = ends[i], to = i + 1 < ends.size() ? ends[i + 1] : 1.0;
        const auto within = [&](const std::vector<double>& places) {
            return std::vector<double>(std::upper_bound(places.begin(), places.end(), from),
                                       std::lower_bound(places.begin(), places.end(), to));
        };
        const std::vector<double> one = within(ours), other = within(theirs);
        const auto add = [&](double at, double on) {
            const auto known = onNext.find(on);
            pairs.push_back({wrapped(start + at), known != onNext.end()
                                                      ? known->second
                                                      : across(held, wrapped(start + on), 0)});
        };
        if (one.size() == other.size()) {
            for (std::size_t k = 0; k < one.size(); ++k) add(one[k], other[k]);
            continue;
        }
        double last = from;
        for (const auto& pair : nearest) {
            // In order round both, or not at all.
            if (!(pair[0] > from && pair[0] < to && pair[1] > last && pair[1] < to)) continue;
            add(pair[0], pair[1]);
            last = pair[1];
        }
    }
    return inOrder(std::move(pairs));
}

}  // namespace hz::model::exact
