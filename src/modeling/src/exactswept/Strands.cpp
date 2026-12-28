#include "Strands.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

Vec2 Strand::at(double along) const {
    if (!isRound) return from + (to - from) * along;
    const double angle = first + (last - first) * along;
    return middle + x * std::cos(angle) + y * std::sin(angle);
}

Vec2 Strand::out(double along) const {
    Vec2 way = to - from;
    if (isRound) {
        const double angle = first + (last - first) * along;
        way = (y * std::cos(angle) - x * std::sin(angle)) * (last - first);
    }
    return {way.y, -way.x};
}

double Strand::leastAlong(const Vec2& way) const {
    double least = std::min(way.dot(at(0.0)), way.dot(at(1.0)));
    if (!isRound) return least;
    // It is least where the angle is opposite that of the way, if that is on the arc.
    const double cosine = way.dot(x), sine = way.dot(y);
    const double angle = std::atan2(-sine, -cosine);
    const double lo = std::min(first, last), hi = std::max(first, last);
    const double turned = angle + math::kTwoPi * std::ceil((lo - angle) / math::kTwoPi);
    if (turned <= hi) least = way.dot(middle) - std::hypot(cosine, sine);
    return least;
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

Strands strandsOf(std::vector<Region> regions, const draft::SketchPlane& plane,
                  const Station& station) {
    const Vec3 normal = plane.normal();
    const auto across = [&](const Vec3& way) {
        return Vec2(way.dot(station.left), way.dot(station.up));
    };
    const Vec2 x = across(plane.xAxis()), y = across(plane.yAxis());
    const Vec2 origin = across(plane.origin() - station.at);
    const auto seen = [&](const Vec2& p) { return origin + x * p.x + y * p.y; };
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
            out.gaps.push_back(curve.kind == LoopCurve::Kind::Circle ? 0.0 : cornerGap(loop, i));
            Strand strand;
            strand.source = curve.source;
            strand.from = seen(curve.start);
            strand.to = seen(curve.end);
            strand.isRound = curve.curved();
            if (strand.isRound) {
                strand.middle = seen(curve.center);
                strand.x = x * curve.radius;
                strand.y = y * curve.radius;
                strand.first = curve.ownStart;
                strand.last = curve.ownStart + curve.sweep;
                if (!curve.forward) std::swap(strand.first, strand.last);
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
