#include "Border.h"

#include <cstddef>
#include <utility>

#include "../exactboolean/Apart.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How many times a curve is cut in halves to tell that it does not come back to itself.
constexpr int kMostHalves = 10;

/// Whether @p part of a curve does not come back to itself, but for its two ends being one place
/// where it @p isClosed.
bool goesOnOnly(const InParts& part, bool isClosed, double margin, int cuts = 0) {
    std::vector<Vec3> ways;
    for (std::size_t i = 1; i < part.hull().size(); ++i) {
        const Vec3 by = part.hull()[i] - part.hull()[i - 1];
        const double length = by.length();
        if (length > 0.0) ways.push_back(by / length);
    }
    if (ways.empty()) return false;
    if (!isClosed && goTogether(ways)) return true;
    if (cuts == kMostHalves) return false;
    const InParts &one = part.halves().front(), &other = part.halves().back();
    if (!goesOnOnly(one, false, margin, cuts + 1) || !goesOnOnly(other, false, margin, cuts + 1)) {
        return false;
    }
    std::vector<Vec3> shared{other.hull().front()};
    if (isClosed) shared.push_back(one.hull().front());
    return areInPartsApart(one, other, shared, margin);
}

/// A stretch of a loop, and which that is.
struct BorderPart {
    std::size_t loop, at;
    Vec3 start, end;
    InParts parts;
    math::BoundingBox box;
};

}  // namespace

bool isBorderClear(const std::vector<std::vector<Stretch>>& loops, double margin) {
    const Vec3 reach{margin, margin, margin};
    std::vector<BorderPart> all;
    for (std::size_t l = 0; l < loops.size(); ++l) {
        for (std::size_t i = 0; i < loops[l].size(); ++i) {
            const Stretch& along = loops[l][i];
            BorderPart part{
                l, i, along.start(), along.end(), InParts(*along.curve, along.from, along.to), {}};
            for (const Vec3& p : part.parts.hull()) {
                part.box.expand(p + reach);
                part.box.expand(p - reach);
            }
            if (!goesOnOnly(part.parts, loops[l].size() == 1, margin)) return false;
            all.push_back(std::move(part));
        }
    }
    for (std::size_t a = 0; a < all.size(); ++a) {
        for (std::size_t b = a + 1; b < all.size(); ++b) {
            const BorderPart &one = all[a], &other = all[b];
            if (!one.box.intersects(other.box)) continue;
            std::vector<Vec3> shared;
            if (one.loop == other.loop) {
                if (other.at == one.at + 1) shared.push_back(one.end);
                if (one.at == 0 && other.at + 1 == loops[one.loop].size()) {
                    shared.push_back(one.start);
                }
            }
            if (!areInPartsApart(one.parts, other.parts, shared, margin)) return false;
        }
    }
    return true;
}

}  // namespace hz::model::exact
