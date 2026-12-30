#include "Close.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "../exactboolean/Extents.h"
#include "../exactboolean/Operand.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// The most of a conic that is taken at once, in radians: no more than has one nearest place to
/// what is close to it.
constexpr double kMostTurned = 2.0;
/// Each stretch is halved so often at least, so that places here and there do not make it close.
constexpr int kLeastHalvings = 3;
constexpr int kMostHalvings = 50;

/// @p piece in stretches that do not turn far.
std::vector<FlatPiece> parts(const FlatPiece& piece) {
    const auto kind = piece.curve->kind();
    const bool isConic = kind == geo::CurveKind::Circle || kind == geo::CurveKind::Ellipse;
    const double wide = piece.hi - piece.lo;
    const int count = isConic ? std::max(1, static_cast<int>(std::ceil(wide / kMostTurned))) : 1;
    std::vector<FlatPiece> all;
    for (int k = 0; k < count; ++k) {
        FlatPiece part = piece;
        part.lo = piece.lo + wide * k / count;
        part.hi = k + 1 == count ? piece.hi : piece.lo + wide * (k + 1) / count;
        all.push_back(part);
    }
    return all;
}

class Search {
public:
    Search(const FlatPiece& a, const FlatPiece& b, double near) : a_(a), b_(b), near_(near) {}

    std::vector<CloseStretch> find() {
        halve(a_.lo, a_.hi, 0);
        for (CloseStretch& one : found_) {
            one.otherFrom = nearest(one.from).t;
            one.otherTo = nearest(one.to).t;
            one.together =
                isLong(one) && ends(one.from, one.otherFrom) && ends(one.to, one.otherTo);
        }
        return std::move(found_);
    }

private:
    Nearest nearest(double s) const {
        return nearestOn(*b_.curve, b_.lo, b_.hi, a_.curve->evaluate(s));
    }

    /// What all of a stretch is.
    enum class Is { Close, Apart, Either };

    /// What all of @p from to @p to is, by places along it. Curves that run side by side at a
    /// little more than near_ are told apart, or are close, as they are: halving them until no
    /// more than a point is left would take for ever.
    Is whatIs(double from, double to) const {
        constexpr int kPlaces = 4;
        double least = 0.0;
        double most = 0.0;
        for (int k = 0; k <= kPlaces; ++k) {
            const double apart = nearest(from + (to - from) * k / kPlaces).distance;
            least = k == 0 ? apart : std::min(least, apart);
            most = std::max(most, apart);
        }
        if (most <= 2.0 * near_) return Is::Close;
        // One that came near between two of the places would be nine times as far off at the next
        // as at these.
        if (least > 1.1 * near_ && most <= 1.5 * least) return Is::Apart;
        return Is::Either;
    }

    void halve(double from, double to, int times) {
        const double middle = 0.5 * (from + to);
        const math::BoundingBox box = curveBounds(*a_.curve, from, to);
        const double reach = box.diagonal();
        // No place on it is farther from the middle than its box is long.
        if (nearest(middle).distance > near_ + reach) return;
        const bool isPoint = !(reach > near_) || !(middle > from && middle < to);
        const Is is = isPoint || times == kMostHalvings ? Is::Close
                      : times >= kLeastHalvings         ? whatIs(from, to)
                                                        : Is::Either;
        if (is == Is::Apart) return;
        if (is == Is::Close) {
            if (!found_.empty() && found_.back().to == from) {
                found_.back().to = to;
            } else {
                found_.push_back({from, to, 0.0, 0.0, false});
            }
            return;
        }
        halve(from, middle, times + 1);
        halve(middle, to, times + 1);
    }

    bool isLong(const CloseStretch& one) const {
        const Vec3 start = a_.curve->evaluate(one.from);
        return (a_.curve->evaluate(one.to) - start).length() > 10.0 * near_ ||
               (a_.curve->evaluate(0.5 * (one.from + one.to)) - start).length() > 10.0 * near_;
    }

    /// Whether one of the curves ends at @p s of the one, @p t of the other.
    bool ends(double s, double t) const {
        const auto isAt = [&](const FlatPiece& piece, double place, double end) {
            return (piece.curve->evaluate(place) - piece.curve->evaluate(end)).length() <=
                   4.0 * near_;
        };
        return isAt(a_, s, a_.lo) || isAt(a_, s, a_.hi) || isAt(b_, t, b_.lo) || isAt(b_, t, b_.hi);
    }

    const FlatPiece& a_;
    const FlatPiece& b_;
    double near_;
    std::vector<CloseStretch> found_;
};

}  // namespace

std::vector<CloseStretch> closeStretches(const FlatPiece& a, const FlatPiece& b, double near) {
    std::vector<CloseStretch> all;
    const std::vector<FlatPiece> others = parts(b);
    for (const FlatPiece& one : parts(a)) {
        for (const FlatPiece& other : others) {
            const std::vector<CloseStretch> some = Search(one, other, near).find();
            all.insert(all.end(), some.begin(), some.end());
        }
    }
    std::stable_sort(all.begin(), all.end(),
                     [](const CloseStretch& x, const CloseStretch& y) { return x.from < y.from; });
    return all;
}

}  // namespace hz::model::exact
