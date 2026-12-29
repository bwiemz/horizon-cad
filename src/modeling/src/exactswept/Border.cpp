#include "Border.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <utility>

#include "../exactboolean/Apart.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How many times a curve is cut in halves for each part of it to go on one way.
constexpr int kMostHalves = 20;

/// A part of a loop that does not come back to itself: some way, all of it goes along that.
struct BorderPart {
    std::size_t loop = 0;
    std::size_t at = 0;  ///< which part of the loop it is
    const InParts* part = nullptr;
    Vec3 start, end;  ///< as its curve runs, or the loop: the two are the same places
    math::BoundingBox box;
};

/// The parts of a curve that go on one way, in order, in @p parts; false where there is no such
/// form of it, as where it stops and comes back.
bool cutUp(const InParts& curve, std::vector<const InParts*>& parts, int cuts = 0) {
    // Beside a knot, rounding may make two points of what is one.
    double least = 0.0;
    for (const Vec3& p : curve.hull()) {
        least = std::max({least, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    }
    least *= 1e-14;
    std::vector<Vec3> ways;
    for (std::size_t i = 1; i < curve.hull().size(); ++i) {
        const Vec3 by = curve.hull()[i] - curve.hull()[i - 1];
        const double length = by.length();
        if (length > least) ways.push_back(by / length);
    }
    if (ways.empty()) return false;
    if (goTogether(ways)) {
        parts.push_back(&curve);
        return true;
    }
    if (cuts == kMostHalves) return false;
    const std::vector<InParts>& halves = curve.halves();
    return std::all_of(halves.begin(), halves.end(),
                       [&](const InParts& half) { return cutUp(half, parts, cuts + 1); });
}

}  // namespace

bool isBorderClear(const std::vector<std::vector<Stretch>>& loops, double margin) {
    const Vec3 reach{margin, margin, margin};
    std::deque<InParts> curves;
    std::vector<BorderPart> all;
    std::vector<std::size_t> counts;  // of each loop's parts
    for (const std::vector<Stretch>& loop : loops) {
        std::size_t count = 0;
        for (const Stretch& along : loop) {
            curves.emplace_back(*along.curve, along.from, along.to);
            std::vector<const InParts*> parts;
            if (!cutUp(curves.back(), parts)) return false;
            if (along.to < along.from) std::reverse(parts.begin(), parts.end());
            for (const InParts* part : parts) {
                BorderPart one{counts.size(),       count++, part, part->hull().front(),
                               part->hull().back(), {}};
                if (along.to < along.from) std::swap(one.start, one.end);
                for (const Vec3& p : part->hull()) {
                    one.box.expand(p + reach);
                    one.box.expand(p - reach);
                }
                all.push_back(one);
            }
        }
        counts.push_back(count);
    }
    // Only those side by side along x can have anything in common.
    std::sort(all.begin(), all.end(), [](const BorderPart& a, const BorderPart& b) {
        return a.box.min().x < b.box.min().x;
    });
    for (std::size_t a = 0; a < all.size(); ++a) {
        for (std::size_t b = a + 1; b < all.size(); ++b) {
            const BorderPart &one = all[a], &other = all[b];
            if (other.box.min().x > one.box.max().x) break;
            if (!one.box.intersects(other.box)) continue;
            std::vector<Vec3> shared;
            if (one.loop == other.loop) {
                const std::size_t count = counts[one.loop];
                if (other.at == (one.at + 1) % count) shared.push_back(one.end);
                if (one.at == (other.at + 1) % count) shared.push_back(one.start);
            }
            if (!areInPartsApart(*one.part, *other.part, shared, margin)) return false;
        }
    }
    return true;
}

}  // namespace hz::model::exact
