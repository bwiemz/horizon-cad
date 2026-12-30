#include "Strands.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

#include "../SketchSplines.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

Vec2 flat(const Vec3& p) {
    return {p.x, p.y};
}

}  // namespace

Vec2 Strand::at(double along) const {
    if (isStraight()) return from + (to - from) * along;
    const double own = first + (last - first) * along;
    if (spline) return flat(spline->evaluate(own));
    return middle + x * std::cos(own) + y * std::sin(own);
}

Vec2 Strand::out(double along) const {
    Vec2 way = to - from;
    if (!isStraight()) {
        const double own = first + (last - first) * along;
        way = spline ? flat(spline->derivative(own)) : y * std::cos(own) - x * std::sin(own);
        way = way * (last - first);
    }
    return {way.y, -way.x};
}

double Strand::leastAlong(const Vec2& way) const {
    double least = std::min(way.dot(at(0.0)), way.dot(at(1.0)));
    if (spline) {
        const auto [lo, hi] = std::minmax(first, last);
        for (const double own : turnsAlong(*spline, way)) {
            if (own > lo && own < hi) least = std::min(least, way.dot(flat(spline->evaluate(own))));
        }
    }
    if (!isRound) return least;
    // It is least where the angle is opposite that of the way, if that is on the arc.
    const double cosine = way.dot(x), sine = way.dot(y);
    const double angle = std::atan2(-sine, -cosine);
    const double lo = std::min(first, last), hi = std::max(first, last);
    const double turned = angle + math::kTwoPi * std::ceil((lo - angle) / math::kTwoPi);
    if (turned <= hi) least = way.dot(middle) - std::hypot(cosine, sine);
    return least;
}

std::vector<double> Strand::zerosOf(const Vec2& way, double near) const {
    std::vector<double> zeros;
    if (isStraight()) {
        const double a = way.dot(from), b = way.dot(to);
        if ((a < 0.0) != (b < 0.0)) zeros.push_back(a / (a - b));
        return zeros;
    }
    const double turn = last - first;
    if (spline) {
        const auto off = [&](double own) { return way.dot(flat(spline->evaluate(own))); };
        // Between where it turns back that way it only goes up, or only down.
        std::vector<double> places{std::min(first, last)};
        for (const double own : turnsAlong(*spline, way)) {
            if (own > places.front() && own < std::max(first, last)) places.push_back(own);
        }
        places.push_back(std::max(first, last));
        for (std::size_t i = 1; i < places.size(); ++i) {
            double lo = places[i - 1], hi = places[i];
            const double atLo = off(lo), atHi = off(hi);
            if (std::min(std::abs(atLo), std::abs(atHi)) > near && (atLo < 0.0) != (atHi < 0.0)) {
                constexpr int kHalvings = 60;
                for (int k = 0; k < kHalvings; ++k) {
                    const double half = 0.5 * (lo + hi);
                    ((off(half) < 0.0) == (atLo < 0.0) ? lo : hi) = half;
                }
                zeros.push_back((0.5 * (lo + hi) - first) / turn);
            }
            if (i + 1 < places.size() && std::abs(atHi) <= near) {
                zeros.push_back((places[i] - first) / turn);
            }
        }
        std::sort(zeros.begin(), zeros.end());
        return zeros;
    }
    const double off = way.dot(middle), byX = way.dot(x), byY = way.dot(y);
    const double most = std::hypot(byX, byY), toward = std::atan2(byY, byX);
    const auto add = [&](double angle) {
        double goes = std::remainder(angle - first, math::kTwoPi);
        if (goes * turn < 0.0) goes += std::copysign(math::kTwoPi, turn);
        const double along = goes / turn;
        if (along > 0.0 && along < 1.0) zeros.push_back(along);
    };
    if (std::abs(off + most) <= near) {
        add(toward);
    } else if (std::abs(off - most) <= near) {
        add(toward + math::kPi);
    } else if (std::abs(off) < most) {
        const double by = std::acos(-off / most);
        add(toward - by);
        add(toward + by);
    }
    std::sort(zeros.begin(), zeros.end());
    return zeros;
}

double Strands::leastAlong(const Vec2& way) const {
    double least = std::numeric_limits<double>::infinity();
    for (const auto& region : regions) {
        for (const Strand& strand : region.front().strands) {
            least = std::min(least, strand.leastAlong(way));
        }
    }
    return least;
}

namespace {

/// Starts @p round, which is whole, at a place of its own rather than where its drawing has an
/// angle of 0: on the line up from the path, or as near to that as it comes. Every corner of the
/// path parts its inside from its outside there, so that neither is in two pieces. It is the top of
/// that line, or the bottom where the profile, @p lean of it farther on, is farther on there.
///
/// One that leans more to the side than up is started where it is farthest on: on that line is, or
/// all but is, where such an end is as far on as the path, and is divided for that.
void startAbove(Strand& round, const Vec2& lean) {
    const bool isByTheSide = std::abs(lean.x) > std::abs(lean.y) + 1e-9;
    if (round.spline) {
        // Where it is on that line, or turns back to either side.
        const Vec2 across{1.0, 0.0};
        std::vector<double> places = turnsAlong(*round.spline, isByTheSide ? lean : across);
        places.push_back(round.spline->tMin());
        if (!isByTheSide) {
            for (const double along : round.zerosOf(across, 0.0)) {
                places.push_back(round.first + (round.last - round.first) * along);
            }
        }
        double size = 0.0;
        for (const Vec3& p : round.spline->controlPoints()) size = std::max(size, flat(p).length());
        // How good a place is: how near the line first, and then how high.
        const auto goodness = [&](double own) {
            const Vec2 at = flat(round.spline->evaluate(own));
            if (isByTheSide) return std::pair(0.0, lean.dot(at));
            const double off = std::abs(at.x);
            return std::pair(off <= 1e-9 * size ? 0.0 : -off, lean.y < -1e-9 ? -at.y : at.y);
        };
        const double start =
            *std::max_element(places.begin(), places.end(),
                              [&](double a, double b) { return goodness(a) < goodness(b); });
        if (start > round.spline->tMin() && start < round.spline->tMax()) {
            round.spline = std::make_shared<const geo::NurbsCurve>(
                fromZeroToOne(roundOf(*round.spline, start, start + 1.0)));
        }
        round.from = round.to = round.at(0.0);
        return;
    }
    const double turn = round.last - round.first;
    const auto startAt = [&](double angle) {
        round.first = angle;
        round.last = angle + turn;
        round.from = round.to = round.at(0.0);
    };
    if (isByTheSide) {
        startAt(std::atan2(lean.dot(round.y), lean.dot(round.x)));
        return;
    }
    const double most = std::hypot(round.x.x, round.y.x), off = -round.middle.x;
    const double toLeft = std::atan2(round.y.x, round.x.x);
    const double by = std::acos(std::clamp(off / most, -1.0, 1.0));
    const auto heightAt = [&](double a) {
        const double height = round.x.y * std::cos(a) + round.y.y * std::sin(a);
        return lean.y < -1e-9 ? -height : height;
    };
    const double one = toLeft + by, other = toLeft - by;
    startAt(heightAt(one) >= heightAt(other) ? one : other);
}

}  // namespace

Strands strandsOf(std::vector<Region> regions, const draft::SketchPlane& plane,
                  const Station& station) {
    const Vec3 normal = plane.normal();
    const auto across = [&](const Vec3& way) {
        return Vec2(way.dot(station.left), way.dot(station.up));
    };
    const Vec2 x = across(plane.xAxis()), y = across(plane.yAxis());
    const Vec2 origin = across(plane.origin() - station.at);
    const auto wayOf = [&](const Vec2& way) { return x * way.x + y * way.y; };
    const auto seen = [&](const Vec2& p) { return origin + wayOf(p); };
    const double through = normal.dot(station.along);

    Strands strands;
    strands.lean = across(normal) * (-1.0 / through);
    const auto add = [&](Loop loop, std::string suffix) {
        // Seen from its other side, it goes round the other way.
        if (through < 0.0) reverse(loop);
        StrandLoop out;
        out.suffix = std::move(suffix);
        for (std::size_t i = 0; i < loop.curves.size(); ++i) {
            const LoopCurve& curve = loop.curves[i];
            out.gaps.push_back(curve.isWhole ? 0.0 : cornerGap(loop, i));
            Strand strand;
            strand.source = curve.source;
            strand.from = seen(curve.start);
            strand.to = seen(curve.end);
            if (curve.kind == LoopCurve::Kind::Spline) {
                std::vector<Vec3> points = curve.spline->controlPoints();
                for (Vec3& point : points) {
                    const Vec2 at = seen(flat(point));
                    point = {at.x, at.y, 0.0};
                }
                strand.spline = std::make_shared<const geo::NurbsCurve>(
                    std::move(points), curve.spline->weights(), curve.spline->knots(),
                    curve.spline->degree());
            } else if (curve.curved()) {
                strand.isRound = true;
                strand.middle = seen(curve.center);
                strand.x = curve.isRound() ? x * curve.radius : wayOf(curve.major);
                strand.y = curve.isRound() ? y * curve.radius : wayOf(curve.minor);
            }
            if (curve.curved()) {
                strand.first = curve.ownStart;
                strand.last = curve.ownStart + curve.sweep;
                if (!curve.forward) std::swap(strand.first, strand.last);
                if (curve.isWhole) startAbove(strand, strands.lean);
            }
            out.strands.push_back(std::move(strand));
        }
        strands.regions.back().push_back(std::move(out));
    };
    int holes = 0;
    for (std::size_t r = 0; r < regions.size(); ++r) {
        strands.regions.emplace_back();
        add(std::move(regions[r].outer), r == 0 ? "" : "~region" + std::to_string(r));
        for (Loop& hole : regions[r].holes) {
            add(std::move(hole), "~hole" + std::to_string(holes++));
        }
    }
    return strands;
}

}  // namespace hz::model::exact
