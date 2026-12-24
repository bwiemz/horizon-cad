// Valleys of the separation, and what the surfaces do along their spines. See Touching.h.

#include "Touching.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "Fit.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// A spine is looked at in this many places over a pair of pieces, this far either way from the
/// middle in the smaller piece's size.
constexpr std::size_t kLooks = 5;
constexpr double kAlong = 0.6;
/// A spine farther than this from the middle, in the piece's size, is another pair's.
constexpr double kAside = 1.0;
/// Between two places the separation bends from the line through them by no more than this much of
/// what its curvature at them says.
constexpr double kBends = 1.5;
/// Rounds of the search for the place of a spine that is farthest inside the boxes.
constexpr int kInsideRounds = 40;
/// The rounding in a separation, relative to the largest coordinate.
constexpr double kSeparationRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// What rounding does leave of one between surfaces that touch: a few last places.
constexpr double kLastPlaces = 4.0 * std::numeric_limits<double>::epsilon();
/// A stretch is flat, and no bowl, where the separation stays within the first part of the
/// tolerance of its extremum over more than the second part of its length (a parabola does over a
/// tenth of it).
constexpr double kLevel = 0.01;
constexpr double kFlatPart = 0.5;
/// Past a box's edge a spine is looked at by steps from this part of its length inside, each longer
/// than the last by this factor.
constexpr double kPastEdge = 0.25;
constexpr double kPastGrowth = 1.25;
/// A place moved into a box by more than this part of the tolerance is another place.
constexpr double kMovedIn = 1e-3;
/// Two branches that turn into one with a radius under this many tolerances end at the turn.
constexpr double kSharp = 5.0;
/// Rounds of the search for that place.
constexpr int kTurnRounds = 40;
/// Rounds of the search for the ends of the stretch rounding hides two branches along.
constexpr int kStretchRounds = 10;
/// Two branches this many times as far from their middle as they are as one at are clear of one
/// another.
constexpr double kClear = 8.0;
/// Such a place is looked for by steps that start as this part of the way to where rounding hides
/// them no more.
constexpr double kClearStep = 0.25;
/// The branches that leave the end of a touching curve start as far apart as the surfaces are
/// within the tolerance there, and end at it by legs no farther than this part of the tolerance
/// from either.
constexpr double kLeaves = 0.9;
/// The curvature's rates where a touching changes sides are found by steps of this part of the
/// spine's between two places it is looked at.
constexpr double kRateStep = 3e-3;
/// The region of that place, over what the surfaces are within the tolerance of one another in
/// beside it: along the branch through it they are so farther out, all over a small pair of cells.
constexpr double kAboutChange = 2.5;
/// Rounds of the search for that place, and how near the end of such a stretch it is that end, in
/// tolerances.
constexpr int kChangeRounds = 60;
constexpr double kAtEnd = 0.1;
/// The places of a leg of a stretch it is measured at.
constexpr int kLegPlaces = 4;

}  // namespace

bool Valleys::inBoxes(const Ridge& r) const {
    Vec2 on;
    return a_.placer().placeUv(r.a.uv, on) && b_.placer().placeUv(r.b.uv, on);
}

bool Valleys::middleOfBowl(const Ridge& front, const Ridge& back, double length, double* bottom) {
    const Contacts& contacts = tracer_.contacts();
    const auto over = [](const Ridge& r) { return r.most > 0.0 ? r.h : -r.h; };
    double least = std::min(over(front), over(back));
    const double flat = least + kLevel * a_.tolerance();
    double level = length;
    double whole = length;
    int parted = 0;
    std::vector<Known> region;
    for (const double way : {-1.0, 1.0}) {
        Ridge at = way < 0.0 ? front : back;
        double aside = contacts.reachAside(at, tracer_.reach());
        double gone = 0.0;
        for (double step = kPastEdge * length; gone < tracer_.reach(); step *= kPastGrowth) {
            const Vec3 along = at.along;
            Ridge next;
            if (!contacts.ridge(at.a, at.b, at.p + along * (way * step), along, next)) break;
            if (!contacts.within(next.h)) {
                ++parted;
                break;
            }
            gone += step;
            whole += step;
            if (over(next) <= flat) level += step;
            least = std::min(least, over(next));
            const double after = contacts.reachAside(next, tracer_.reach());
            region.push_back({at.p, next.p, kRegion * std::max(aside, after)});
            aside = after;
            at = next;
        }
    }
    if (parted < 2 || level > kFlatPart * whole) return false;
    known_.insert(known_.end(), region.begin(), region.end());
    if (bottom != nullptr) *bottom = least;
    return true;
}

double Valleys::outside(const Ridge& r) const {
    double most = -std::numeric_limits<double>::infinity();
    for (const bool onB : {false, true}) {
        const Side& side = onB ? b_ : a_;
        const Spot& at = onB ? r.b : r.a;
        const UvBox& box = side.box();
        const Vec2 middle{0.5 * (box.u.min + box.u.max), 0.5 * (box.v.min + box.v.max)};
        const Vec2 uv = side.bring(at.uv, middle);
        for (const Edge& e : side.edges()) {
            if (e.kind != Edge::Kind::Box) continue;
            const double past = e.out * ((e.alongV ? uv.x : uv.y) - e.value);
            most = std::max(most, past * (e.alongV ? at.d.du : at.d.dv).length());
        }
    }
    return most;
}

bool Valleys::settle(const Critical& v, double size) {
    const Contacts& contacts = tracer_.contacts();
    const double tol = a_.tolerance();
    const Vec3 along = v.out[1];
    const Vec3 middle = v.a.d.point;
    std::array<Ridge, kLooks> at;
    constexpr std::size_t kMiddle = kLooks / 2;
    if (!contacts.ridge(v.a, v.b, middle, along, at[kMiddle])) return false;
    if ((at[kMiddle].a.d.point - middle).length() > kAside * size) return false;
    const double apart = kAlong * size / static_cast<double>(kMiddle);
    for (std::size_t i = 1; i <= kMiddle; ++i) {
        for (const bool on : {true, false}) {
            const Ridge& from = at[on ? kMiddle + i - 1 : kMiddle - i + 1];
            Ridge& to = at[on ? kMiddle + i : kMiddle - i];
            const Vec3 through = middle + along * (static_cast<double>(i) * (on ? apart : -apart));
            if (!contacts.ridge(from.a, from.b, through, along, to)) return false;
        }
    }
    enum class State { Apart, Within, Through };
    const auto stateOf = [&](const Ridge& r) {
        if (contacts.within(r.h)) return State::Within;
        return (r.h > 0.0) == (r.most > 0.0) ? State::Apart : State::Through;
    };
    // What may hide between two places.
    for (std::size_t i = 0; i + 1 < kLooks; ++i) {
        const State s = stateOf(at[i]);
        if (s != stateOf(at[i + 1])) continue;
        const double bend = kBends * 0.125 * apart * apart *
                            std::max(std::abs(at[i].least), std::abs(at[i + 1].least));
        const double least = std::min(std::abs(at[i].h), std::abs(at[i + 1].h));
        const double most = std::max(std::abs(at[i].h), std::abs(at[i + 1].h));
        if (s == State::Apart && least - bend <= tol) return false;
        if (s == State::Through && least - bend <= 0.0) return false;
        if (s == State::Within && bend > 0.1 * tol && most + bend > tol) return false;
    }
    bool inside = false;
    for (const Ridge& r : at) {
        switch (stateOf(r)) {
            case State::Apart:
                break;
            case State::Through:
                branchesBeside(r);
                break;
            case State::Within:
                inside = inside || inBoxes(r);
                if (inBoxes(r) && !beside(known_, r.p) && !tracer_.on(followed_, r)) follow(r);
                break;
        }
    }
    if (inside) return true;
    // Between two places it may pass through a corner of the boxes, or touch an edge of one: the
    // place of it that is farthest inside them, where that is not farther off than the next.
    std::array<double, kLooks> off;
    std::transform(at.begin(), at.end(), off.begin(), [&](const Ridge& r) { return outside(r); });
    const auto nearest =
        static_cast<std::size_t>(std::min_element(off.begin(), off.end()) - off.begin());
    if (!(off[nearest] <= apart)) return true;
    const auto placeOf = [&](std::size_t i) {
        return (static_cast<double>(i) - static_cast<double>(kMiddle)) * apart;
    };
    double lo = placeOf(nearest > 0 ? nearest - 1 : nearest);
    double hi = placeOf(nearest + 1 < kLooks ? nearest + 1 : nearest);
    Ridge best = at[nearest];
    const auto look = [&](double s) {
        Ridge r;
        if (!contacts.ridge(best.a, best.b, middle + along * s, along, r)) {
            return std::numeric_limits<double>::infinity();
        }
        const double o = outside(r);
        if (o < outside(best)) best = r;
        return o;
    };
    constexpr double kGolden = 0.6180339887498949;
    double x0 = hi - kGolden * (hi - lo);
    double x1 = lo + kGolden * (hi - lo);
    double o0 = look(x0);
    double o1 = look(x1);
    for (int i = 0; i < kInsideRounds && !(outside(best) < 0.0); ++i) {
        if (o0 < o1) {
            hi = x1;
            x1 = x0;
            o1 = o0;
            x0 = hi - kGolden * (hi - lo);
            o0 = look(x0);
        } else {
            lo = x0;
            x0 = x1;
            o0 = o1;
            x1 = lo + kGolden * (hi - lo);
            o1 = look(x1);
        }
    }
    if (stateOf(best) == State::Within && inBoxes(best) && !beside(known_, best.p) &&
        !tracer_.on(followed_, best)) {
        follow(best);
    }
    return true;
}

void Valleys::branchesBeside(const Ridge& r) {
    const double aside = std::sqrt(2.0 * std::abs(r.h / r.most));
    for (const double side : {aside, -aside}) {
        const Vec3 p = r.p + r.across * side;
        Found::Seed s{a_.at(a_.follow(r.a, p)), b_.at(b_.follow(r.b, p))};
        Vec3 on;
        if (!meetNearest(a_, b_, s.a, s.b, on)) continue;
        Vec2 placed;
        if (!a_.placer().placeUv(s.a.uv, placed) || !b_.placer().placeUv(s.b.uv, placed)) continue;
        if (!beside(known_, on)) found_.seeds.push_back(s);
    }
}

void Valleys::addPoint(const Critical& c, double radius) {
    if (beside(known_, c.p)) return;
    known_.push_back({c.p, c.p, radius});
    found_.points.push_back(c);
}

void Valleys::branchesLeave(const Spine::Left& end, std::vector<Trace>& pieces) {
    const Station& at = end.last;
    const int index = static_cast<int>(found_.points.size());
    bool any = false;
    for (Trace& t : pieces) {
        const auto is = [&](const Station& s) { return (s.p - at.p).length() <= a_.tolerance(); };
        if (t.startPoint < 0 && is(t.stations.front())) {
            t.startPoint = index;
            any = true;
        } else if (t.endPoint < 0 && is(t.stations.back())) {
            t.endPoint = index;
            any = true;
        }
        if (any) break;
    }
    if (!any) return;
    Critical c;
    c.kind = Critical::Kind::Crossing;
    c.ends = true;
    c.reach = kLeaves * a_.tolerance();
    c.a = at.a;
    c.b = at.b;
    c.p = at.p;
    c.separation = at.h;
    c.out.push_back(at.t * ((end.past.p - at.p).dot(at.t) < 0.0 ? -1.0 : 1.0));
    found_.points.push_back(c);
}

void Valleys::changesSides(const Trace& t, double from, double to, std::vector<Tracer::Cut>& cuts) {
    const Contacts& contacts = tracer_.contacts();
    const double tol = a_.tolerance();
    const auto bendAt = [&](double at) {
        const Station s = tracer_.stationAlong(t, at);
        return contacts.bendAcross(s.a, s.b, s.t);
    };
    const double start = from;
    const double run = to - from;
    double first = bendAt(from);
    double last = bendAt(to);
    // Nearer an end than the tolerance's part it is the end: at a seam it is on neither side of it.
    const double most = kAtEnd * tol / run * std::abs(last - first);
    if (std::abs(first) <= most) first = 0.0;
    if (std::abs(last) <= most) last = 0.0;
    if (!(first * last <= 0.0) || (first == 0.0 && last == 0.0)) return;
    for (int i = 0; i < kChangeRounds && first != 0.0; ++i) {
        const double mid = last == 0.0 ? to : 0.5 * (from + to);
        if (!(mid > from) || !(mid < to)) break;
        ((bendAt(mid) < 0.0) == (first < 0.0) ? from : to) = mid;
    }
    const double at = first == 0.0 ? from : to;
    const Station s = tracer_.stationAlong(t, at);
    Critical c = contacts.changingSides(s.a, s.b, s.t, kRateStep * run);
    if (c.kind != Critical::Kind::Crossing) return;
    // The branch passes the place by as much as the surfaces stand apart there.
    if (std::abs(c.separation) > kSeparationRounding * (1.0 + tracer_.size())) {
        c.reach = kLeaves * tol;
    }
    const auto same = std::find_if(found_.points.begin(), found_.points.end(),
                                   [&](const auto& p) { return (p.p - c.p).length() <= tol; });
    cuts.push_back({at, same == found_.points.end() ? c.p : same->p,
                    static_cast<int>(same - found_.points.begin())});
    if (same != found_.points.end()) return;
    // They part from the place as the cube of the distance, more slowly than from the touching to
    // either side of it; and from that the more slowly the nearer the place, where the stretch that
    // holds it is known only by its ends.
    const auto aside = [&](const Station& on) {
        Ridge r;
        r.a = on.a;
        r.b = on.b;
        r.p = on.p;
        r.along = on.t / on.t.length();
        r.across = on.a.n.cross(r.along);
        r.most = contacts.bendAcross(on.a, on.b, on.t);
        return kRegion * contacts.reachAside(r, tracer_.reach());
    };
    const double about = kAboutChange * aside(s);
    known_.push_back({c.p, c.p, about});
    for (const bool back : {false, true}) {
        const auto off = [&](double x) { return tracer_.stationAlong(t, back ? at - x : at + x); };
        const double left = back ? at - start : start + run - at;
        for (double x = about; x < left; x *= 2.0) {
            const Station near = off(x);
            known_.push_back({near.p, off(std::min(2.0 * x, left)).p, aside(near)});
        }
    }
    found_.points.push_back(std::move(c));
}

bool Valleys::turning(const Ridge& x, const Ridge& y, Ridge& out) const {
    if ((x.slope < 0.0) == (y.slope < 0.0)) return false;
    double lo = 0.0;
    double hi = (y.p - x.p).length();
    const Vec3 way = (y.p - x.p) / hi;
    bool found = false;
    Ridge at = x;
    for (int i = 0; i < kTurnRounds && hi - lo > kAtEnd * a_.tolerance(); ++i) {
        const double mid = 0.5 * (lo + hi);
        if (!tracer_.contacts().ridge(at.a, at.b, x.p + way * mid, x.along, at)) break;
        found = true;
        out = at;
        ((at.slope < 0.0) == (x.slope < 0.0) ? lo : hi) = mid;
    }
    return found;
}

bool Valleys::hiddenTo(const Ridge& r, double step, Ridge& in, Ridge& past) const {
    const Contacts& contacts = tracer_.contacts();
    const auto next = [&](Ridge& to) {
        return std::abs(step) < tracer_.reach() &&
               contacts.ridge(in.a, in.b, in.p + in.along * step, in.along, to);
    };
    in = r;
    step *= a_.tolerance();
    while (true) {
        if (!next(past)) return false;
        if (!contacts.together(past)) break;
        in = past;
        step *= 2.0;
    }
    for (int i = 0; i < kStretchRounds; ++i) {
        step *= 0.5;
        Ridge half;
        if (!next(half)) return false;
        if (contacts.together(half)) in = half;
    }
    return true;
}

bool Valleys::branchesTogether(const Ridge& r, bool* end) {
    const Contacts& contacts = tracer_.contacts();
    const double tol = a_.tolerance();
    if (!contacts.together(r)) return false;
    // How far either branch is from the spine, and how far it is as the other for all one can tell.
    const auto aside = [](const Ridge& at) { return std::sqrt(2.0 * std::abs(at.h / at.most)); };
    const double unseen = 2.0 * kLastPlaces * (1.0 + tracer_.size()) / std::abs(r.most);
    const double asOne = std::max(0.5 * tol, std::sqrt(unseen));
    // The next place of the spine, a step on or back from one.
    const auto next = [&](const Ridge& from, double step, Ridge& to) {
        return contacts.ridge(from.a, from.b, from.p + from.along * step, from.along, to);
    };
    const auto through = [](const Ridge& at) { return (at.h > 0.0) != (at.most > 0.0); };
    // Rounding hides the separation this far either way.
    std::array<Ridge, 2> hidden;
    for (const bool on : {false, true}) {
        Ridge past;
        if (!hiddenTo(r, on ? 1.0 : -1.0, hidden[on ? 1 : 0], past)) return false;
        // Past it they pass through one another, or it is no crossing.
        if (!through(past)) {
            if (end != nullptr) *end = true;
            return false;
        }
    }
    // Which of its places they cross at is rounding's too: where the separation turns, or the
    // middle one; where a box ends or a seam parts them while they are as one, that.
    Ridge at;
    if (!turning(hidden[0], hidden[1], at) &&
        !contacts.ridge(r.a, r.b, (hidden[0].p + hidden[1].p) * 0.5, r.along, at)) {
        return false;
    }
    const auto put = [&](const auto& past) {
        const double before = past(hidden[0]);
        const double after = past(hidden[1]);
        if (!(std::min(std::abs(before), std::abs(after)) > kAtEnd * tol) ||
            (before > 0.0) == (after > 0.0)) {
            return false;
        }
        Ridge in = before > 0.0 ? hidden[1] : hidden[0];
        Vec3 out = before > 0.0 ? hidden[0].p : hidden[1].p;
        for (int i = 0; i < kTurnRounds; ++i) {
            Ridge half;
            if (!contacts.ridge(in.a, in.b, (in.p + out) * 0.5, r.along, half)) break;
            if (past(half) > 0.0) {
                out = half.p;
            } else {
                in = half;
            }
        }
        if (aside(in) > asOne) return false;
        at = in;
        return true;
    };
    bool placed = put([&](const Ridge& on) { return outside(on); });
    for (const bool onB : {false, true}) {
        const Side& side = onB ? b_ : a_;
        for (const Edge& e : side.edges()) {
            if (placed || e.kind != Edge::Kind::Seam) continue;
            placed = put([&](const Ridge& on) {
                const Spot& spot = onB ? on.b : on.a;
                const Vec2 uv = side.bring(
                    spot.uv, e.alongV ? Vec2{e.value, spot.uv.y} : Vec2{spot.uv.x, e.value});
                return ((e.alongV ? uv.x : uv.y) - e.value) *
                       (e.alongV ? spot.d.du : spot.d.dv).length();
            });
        }
    }
    if (beside(known_, at.p)) return true;
    found_.points.push_back(contacts.crossingAt(at));
    // Each is traced from where it is clear of the other: at a box's edge near by one place may
    // stand for both.
    known_.push_back({at.p, at.p, kBeside * tol});
    std::array<std::optional<Ridge>, 2> clear;
    for (const std::size_t way : {0u, 1u}) {
        const double first = std::max(kClearStep * (hidden[way].p - at.p).length(), tol);
        double step = way == 0 ? -first : first;
        Ridge from = at;
        double widest = 0.0;
        for (Ridge to; next(from, step, to) && !(outside(to) > 0.0); from = to) {
            // Past where they are widest apart they come to their next crossing.
            if (aside(to) < widest) break;
            if (aside(to) <= 2.0 * asOne) {
                // The spine bends away from the leg's chord by an eighth of its turn.
                const double leg = (to.p - from.p).length();
                const double turn = (to.along - from.along).length();
                known_.push_back({from.p, to.p, kBeside * tol + 0.125 * leg * turn});
            } else {
                if (!through(to)) break;
                clear[way] = to;
                widest = aside(to);
                if (aside(to) > kClear * asOne) break;
            }
            step *= kPastGrowth;
        }
    }
    for (const std::optional<Ridge>& place : clear) {
        if (place) branchesBeside(*place);
    }
    return true;
}

void Valleys::branchesMeet(const Ridge& x, const Ridge& y) {
    // The separation turns once at most where its curvature keeps one sign. Between two places it
    // is taken as a quartic, of the values, the slopes and the curvatures at them: about a place
    // where the two branches touch, each bending its own way, it grows with the fourth power of
    // the distance, and where they cross at two places close together it turns at each of those
    // and between them.
    const double run = (y.p - x.p).length();
    const double middle = 0.25 * (6.0 * (y.slope - x.slope) / run - x.least - y.least);
    const double a = 2.0 * (x.least - 2.0 * middle + y.least);
    const double b = -3.0 * x.least + 4.0 * middle - y.least;
    std::vector<double> bends;
    const double root = b * b - 4.0 * a * x.least;
    if (root > 0.0) {
        const double q = -0.5 * (b + std::copysign(std::sqrt(root), b));
        bends = {q / a, x.least / q};
        std::sort(bends.begin(), bends.end());
    }
    Ridge from = x;
    for (const double f : bends) {
        Ridge at;
        if (!(f > 0.0 && f < 1.0) ||
            !tracer_.contacts().ridge(from.a, from.b, x.p + (y.p - x.p) * f, x.along, at) ||
            !((at.p - from.p).length() > 0.0)) {
            continue;
        }
        branchesMeetBetween(from, at);
        from = at;
    }
    if ((y.p - from.p).length() > 0.0) branchesMeetBetween(from, y);
}

void Valleys::branchesMeetBetween(const Ridge& x, const Ridge& y) {
    const Contacts& contacts = tracer_.contacts();
    const double tol = a_.tolerance();
    if (branchesTogether(x) || branchesTogether(y)) return;
    const double run = (y.p - x.p).length();
    // They cross where the separation turns at zero. A seam that runs through that place parts the
    // spine there: of an end that is on it, the slope is rounding.
    const auto toTurn = [](const Ridge& r) { return std::abs(r.slope / r.least); };
    Ridge nearest = toTurn(y) < toTurn(x) ? y : x;
    const bool turns = (x.slope < 0.0) != (y.slope < 0.0);
    if (turns && turning(x, y, nearest) && branchesTogether(nearest)) return;
    if (turns || toTurn(nearest) <= tol) {
        const Critical c = contacts.onSpine(nearest, 2.0 * run + tol);
        Ridge at;
        if (c.kind == Critical::Kind::Crossing) {
            bool end = false;
            if (contacts.ridge(c.a, c.b, c.p, x.along, at) && branchesTogether(at, &end)) return;
            // One that rounding makes where they turn into one is none: that is found below.
            if (!end) addPoint(c, kBeside * tol);
        }
    }
    // They turn into one where it passes zero, round a circle of its slope over its curvature.
    if ((x.h < 0.0) == (y.h < 0.0)) return;
    if (std::min(std::abs(x.slope / x.most), std::abs(y.slope / y.most)) > kSharp * tol) return;
    Ridge at = x;
    double lo = 0.0;
    double hi = run;
    for (int i = 0; i < kTurnRounds; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (mid <= lo || mid >= hi) break;
        const Vec3 through = x.p + (y.p - x.p) * (mid / run);
        if (!contacts.ridge(at.a, at.b, through, x.along, at)) return;
        ((at.h < 0.0) == (x.h < 0.0) ? lo : hi) = mid;
    }
    if (std::abs(at.slope / at.most) > kSharp * tol) return;
    Critical c;
    c.kind = Critical::Kind::Crossing;
    c.ends = true;
    c.a = at.a;
    c.b = at.b;
    c.p = at.p;
    c.separation = at.h;
    // Toward where the one passes through the other.
    c.out.push_back(at.along * ((at.slope > 0.0) == (at.most > 0.0) ? -1.0 : 1.0));
    if (beside(known_, c.p)) return;
    found_.points.push_back(c);
    // Where rounding hides them, every place looks like the one they do it at.
    Known known{at.p, at.p, kBeside * tol};
    if (contacts.together(at)) {
        for (const bool on : {false, true}) {
            Ridge in;
            Ridge past;
            hiddenTo(at, on ? 1.0 : -1.0, in, past);
            (on ? known.q : known.p) = in.p;
        }
    }
    known_.push_back(known);
}

void Valleys::follow(const Ridge& r) {
    const Contacts& contacts = tracer_.contacts();
    const double tol = a_.tolerance();
    // Within the boxes' margins it is moved into them.
    Vec3 by;
    const auto placed = [&](Ridge& at) {
        Vec2 onA;
        Vec2 onB;
        if (!a_.placer().placeUv(at.a.uv, onA) || !b_.placer().placeUv(at.b.uv, onB)) return false;
        const Vec3 a = at.a.d.point;
        const Vec3 b = at.b.d.point;
        at.a = a_.at(onA);
        at.b = b_.at(onB);
        const Vec3 aBy = at.a.d.point - a;
        const Vec3 bBy = at.b.d.point - b;
        by = aBy.length() > bBy.length() ? aBy : bBy;
        return true;
    };
    Ridge start = r;
    if (!placed(start)) return;
    if (by.length() > kMovedIn * tol) {
        // The spine's place goes with it, along the spine, where that leads there.
        Ridge moved;
        if (contacts.ridge(start.a, start.b, r.p + by, r.along, moved) && placed(moved) &&
            by.length() <= kMovedIn * tol) {
            start = moved;
        }
    }
    const Spine spine = tracer_.spine(start);
    followed_.insert(followed_.end(), spine.pieces.begin(), spine.pieces.end());
    const auto ridgeOf = [](const Station& s) {
        Ridge x;
        x.a = s.a;
        x.b = s.b;
        x.p = s.p;
        x.along = s.t;
        x.across = s.a.n.cross(s.t);
        x.h = s.h;
        x.slope = s.slope;
        x.most = s.most;
        x.least = s.least;
        return x;
    };
    // The spine's places, legs' ends and between them, with the length each stands for.
    struct Place {
        Ridge r;
        double length = 0.0;
        std::size_t piece = 0;
        double at = 0.0;  ///< its parameter on it
    };
    std::vector<Place> places;
    double length = 0.0;
    for (std::size_t n = 0; n < spine.pieces.size(); ++n) {
        const Trace& t = spine.pieces[n];
        for (std::size_t i = 0; i + 1 < t.stations.size(); ++i) {
            const Station& x = t.stations[i];
            const Station& y = t.stations[i + 1];
            const double leg = t.at[i + 1] - t.at[i];
            length += leg;
            const Knot<Vec3> k0{0.0, x.p, x.t};
            const Knot<Vec3> k1{leg, y.p, y.t};
            for (int k = 0; k <= kLegPlaces; ++k) {
                const double f = static_cast<double>(k) / kLegPlaces;
                Place p;
                p.piece = n;
                p.at = t.at[i] + f * leg;
                const bool end = k == 0 || k == kLegPlaces;
                p.length = leg / kLegPlaces * (end ? 0.5 : 1.0);
                if (end) {
                    p.r = ridgeOf(k == 0 ? x : y);
                } else {
                    const Station& near = f < 0.5 ? x : y;
                    const Vec3 on = hermite(k0, k1, f);
                    if (!contacts.ridge(a_.at(a_.follow(near.a, on)), b_.at(b_.follow(near.b, on)),
                                        on, near.t, p.r)) {
                        continue;
                    }
                }
                places.push_back(p);
            }
        }
    }
    if (places.empty()) {
        // The boxes hold no more of it than a place: at a bowl's bottom they touch there, and at a
        // saddle's middle branches cross, as where a wall and the round edge of the next one do at
        // the corner of both.
        const std::size_t known = known_.size();
        Critical c = contacts.onSpine(r, tol);
        if (c.kind == Critical::Kind::Crossing) {
            addPoint(c, kBeside * tol);
            return;
        }
        double bottom = 0.0;
        if (c.kind != Critical::Kind::Touching && middleOfBowl(r, r, tol, &bottom) &&
            std::abs(r.h) <= std::abs(bottom) + kSeparationRounding * (1.0 + tracer_.size())) {
            c.kind = Critical::Kind::Touching;
            c.a = r.a;
            c.b = r.b;
            c.p = r.p;
            c.separation = r.h;
        }
        Vec2 on;
        if (c.kind == Critical::Kind::Touching && a_.placer().placeUv(c.a.uv, on) &&
            b_.placer().placeUv(c.b.uv, on)) {
            // Its own region is known by now, and is no reason against it.
            const std::vector<Known> before(known_.begin(),
                                            known_.begin() + static_cast<std::ptrdiff_t>(known));
            if (!beside(before, c.p)) found_.points.push_back(c);
            known_.push_back({c.p, c.p, 2.0 * tol});
        }
        return;
    }
    // The extremum, and how much of the spine is level with it.
    const auto over = [](const Place& p) { return p.r.most > 0.0 ? p.r.h : -p.r.h; };
    std::size_t lowest = 0;
    for (std::size_t i = 1; i < places.size(); ++i) {
        if (over(places[i]) < over(places[lowest])) lowest = i;
    }
    // The middle one of those that rounding makes no difference between.
    const double same = over(places[lowest]) + kSeparationRounding * (1.0 + tracer_.size());
    std::vector<std::size_t> low;
    for (std::size_t i = 0; i < places.size(); ++i) {
        if (over(places[i]) <= same) low.push_back(i);
    }
    lowest = low[low.size() / 2];
    // Where they pass through one another at an end, how much of it is level with none.
    const bool crossed = !spine.crossed.empty();
    double level = 0.0;
    for (const Place& p : places) {
        const double off = crossed ? std::abs(p.r.h) : over(p) - over(places[lowest]);
        if (off <= kLevel * tol) level += p.length;
    }
    const bool flat = level > kFlatPart * length;
    if (crossed) {
        for (const Spine::Left& e : spine.crossed) branchesBeside(ridgeOf(e.past));
        if (!flat) {
            for (std::size_t i = 0; i + 1 < places.size(); ++i) {
                if (places[i].piece != places[i + 1].piece) continue;
                branchesMeet(places[i].r, places[i + 1].r);
            }
            return;
        }
    }
    // On either side of it the surfaces are within the tolerance of one another so far.
    const double size = tracer_.reach();
    double before = contacts.reachAside(places.front().r, size);
    for (std::size_t i = 0; i + 1 < places.size(); ++i) {
        const double after = contacts.reachAside(places[i + 1].r, size);
        if ((places[i + 1].r.p - places[i].r.p).length() > 0.0) {
            known_.push_back({places[i].r.p, places[i + 1].r.p, kRegion * std::max(before, after)});
        }
        before = after;
    }
    const bool bowl =
        flat && !crossed && spine.boxes && middleOfBowl(places.front().r, places.back().r, length);
    if ((spine.parted.empty() || flat) && !bowl) {
        std::vector<std::vector<Tracer::Cut>> cuts(spine.pieces.size());
        for (std::size_t i = 0; i + 1 < places.size(); ++i) {
            const Place& x = places[i];
            const Place& y = places[i + 1];
            if (x.piece != y.piece || !(y.at > x.at)) continue;
            changesSides(spine.pieces[x.piece], x.at, y.at, cuts[x.piece]);
        }
        std::vector<Trace> pieces;
        for (std::size_t n = 0; n < spine.pieces.size(); ++n) {
            for (Trace& t : tracer_.cut(spine.pieces[n], cuts[n])) pieces.push_back(std::move(t));
        }
        for (const Spine::Left& e : spine.crossed) branchesLeave(e, pieces);
        found_.touching.insert(found_.touching.end(), pieces.begin(), pieces.end());
        return;
    }
    // A bowl: they touch at its bottom. One whose bottom is past a box's edge touches nowhere.
    Critical c = contacts.onSpine(places[lowest].r, length);
    if (c.kind != Critical::Kind::Touching) {
        const bool atEnd = spine.boxes && (lowest == 0 || lowest + 1 == places.size());
        if (atEnd) return;
        const Ridge& bottom = places[lowest].r;
        c.kind = Critical::Kind::Touching;
        c.a = bottom.a;
        c.b = bottom.b;
        c.p = bottom.p;
        c.separation = bottom.h;
    }
    found_.points.push_back(c);
}

}  // namespace hz::geo::intersect::detail
