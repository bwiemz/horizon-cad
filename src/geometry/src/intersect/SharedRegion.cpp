// The regions two coincident surfaces share (exact kernel, stage 4): on each, its box less what the
// other's box leaves of it. See Clip.h's addOverlaps.
//
// A region's boundary is made of pieces of the two boxes' edges: those of each that lie in the
// other. So its bounds are reached on them, and which of them bound one region is told by where
// they meet, however narrow the region or the gap to the next. Only one boundary inside another (a
// box's edges round a hole, or a seam that ends inside) meets nothing: whether the two bound one
// region is then told by a way from the one to the other through a grid of the region.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <numeric>
#include <utility>
#include <vector>

#include "Clip.h"
#include "CurveSurface.h"
#include "Roots.h"
#include "horizon/math/Vec2.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// Samples along a box's edge, and of a box's cells across it.
constexpr int kEdgeSamples = 64;
constexpr int kCells = 24;
/// Rounds of bisection for where an edge enters the other box, and of golden section for the
/// farthest an edge reaches.
constexpr int kRounds = 80;
/// Two places along an edge no farther apart than this are one.
constexpr double kSamePlace = 1e-13;
/// The places looked at on the way from a piece of the boundary to a cell.
constexpr int kOnTheWay = 24;

/// One surface and its box, with how a point of it is placed on the other.
struct OneSide {
    const Surface& s;
    UvBox box;
    const Placer& own;
    const Surface& other;
    UvBox otherBox;
    const Placer& onOther;
    math::ModelTolerance tol;
    const std::atomic<bool>* cancelled;
    SurfaceIntersection& out;

    /// The foot of @p p on the other surface, found from all over it (Placer::foot) or from the
    /// place @p near (Placer::footBeside).
    Vec2 foot(const Vec3& p, const Vec2& near) const {
        return counted([&] { return onOther.foot(p, &near); });
    }
    Vec2 footBeside(const Vec3& p, const Vec2& near) const {
        return counted([&] { return onOther.footBeside(p, near); });
    }
    template <typename Find>
    Vec2 counted(const Find& find) const {
        const long before = onOther.halvings();
        const Vec2 found = find();
        const auto halvings = static_cast<std::size_t>(onOther.halvings() - before);
        const std::size_t steps = other.kind() == SurfaceKind::Nurbs ? 1 + halvings : 0;
        countSteps(out, cancelled, steps);
        return found;
    }

    /// Whether the point at a place is beside the other surface's box, or how it stands to it.
    enum class Stands { Beside, On, Off };
    /// @p there: on entry a foot beside it, where one is known (Placer::foot).
    Stands stands(const Vec2& uv, Vec2& there) const {
        const Vec3 p = s.evaluate(uv.x, uv.y);
        return standsBy(p, foot(p, there), there);
    }
    /// The same where @p there is the foot of a place close by: nothing farther off is looked for.
    Stands standsBeside(const Vec2& uv, Vec2& there) const {
        const Vec3 p = s.evaluate(uv.x, uv.y);
        return standsBy(p, footBeside(p, there), there);
    }
    /// The point @p p by its foot on the other surface; @p there stays where that is no place of
    /// it.
    Stands standsBy(const Vec3& p, const Vec2& foot, Vec2& there) const {
        Vec2 at;
        if (!onOther.placeExactly(p, foot, at)) return Stands::Beside;
        there = at;
        const double off = (other.evaluate(there.x, there.y) - p).length();
        const double size = std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
        return withinTolerance(off, tol, size) ? Stands::On : Stands::Off;
    }
    /// The (u, v) on the other surface of the point at @p uv; false outside its box.
    bool across(const Vec2& uv, Vec2& there) const { return stands(uv, there) == Stands::On; }

    Vec2 centre(int i, int j) const {
        return {box.u.min + (box.u.max - box.u.min) * (i + 0.5) / kCells,
                box.v.min + (box.v.max - box.v.min) * (j + 0.5) / kCells};
    }
    /// Whether the surfaces part from one another inside both boxes.
    bool curved() const {
        const auto index = [](int i, int j) {
            return static_cast<std::size_t>(i) * kCells + static_cast<std::size_t>(j);
        };
        std::vector<Stands> at(static_cast<std::size_t>(kCells) * kCells);
        // Row by row, back and forth, so that each cell is beside the one before it.
        Vec2 there = noFoot();
        for (int i = 0; i < kCells; ++i) {
            for (int along = 0; along < kCells; ++along) {
                const int j = i % 2 == 0 ? along : kCells - 1 - along;
                at[index(i, j)] = stands(centre(i, j), there);
            }
        }
        const auto parted = [&](std::size_t x, std::size_t y) {
            return (at[x] == Stands::On && at[y] == Stands::Off) ||
                   (at[y] == Stands::On && at[x] == Stands::Off);
        };
        for (int i = 0; i < kCells; ++i) {
            for (int j = 0; j < kCells; ++j) {
                if (i + 1 < kCells && parted(index(i, j), index(i + 1, j))) return true;
                if (j + 1 < kCells && parted(index(i, j), index(i, j + 1))) return true;
            }
        }
        return false;
    }
};

/// An edge of a box, from f = 0 to 1, and where it is broken.
struct BoxEdge {
    Vec2 from, to;
    std::vector<double> breaks{0.0, 1.0};
    Vec2 at(double f) const {
        // Its end is the box's corner to the last bit.
        return f >= 1.0 ? to : from + (to - from) * f;
    }
};

std::array<BoxEdge, 4> edgesOf(const UvBox& b) {
    std::array<BoxEdge, 4> out;
    out[0].from = {b.u.min, b.v.min};
    out[0].to = {b.u.max, b.v.min};
    out[1].from = {b.u.min, b.v.max};
    out[1].to = {b.u.max, b.v.max};
    out[2].from = {b.u.min, b.v.min};
    out[2].to = {b.u.min, b.v.max};
    out[3].from = {b.u.max, b.v.min};
    out[3].to = {b.u.max, b.v.max};
    return out;
}

/// A piece of the boundary: a stretch of an edge that lies in the other box, by its places on both
/// surfaces, in order along it.
struct BoundaryPiece {
    std::vector<Vec2> onA, onB;
};

/// Sets joined two at a time.
class Joined {
public:
    explicit Joined(std::size_t n) : parent_(n) {
        std::iota(parent_.begin(), parent_.end(), std::size_t{0});
    }
    std::size_t of(std::size_t i) const {
        while (parent_[i] != i) i = parent_[i];
        return i;
    }
    void join(std::size_t i, std::size_t j) {
        parent_[std::max(of(i), of(j))] = std::min(of(i), of(j));
    }

private:
    std::vector<std::size_t> parent_;
};

class SharedRegions {
public:
    SharedRegions(const Operands& ops, SurfaceIntersection& out)
        : ops_(ops),
          out_(out),
          onA_(*ops.a, ops.boxA, ops.tol.linear),
          onB_(*ops.b, ops.boxB, ops.tol.linear),
          a_{*ops.a, ops.boxA, onA_, *ops.b, ops.boxB, onB_, ops.tol, ops.cancelled, out},
          b_{*ops.b, ops.boxB, onB_, *ops.a, ops.boxA, onA_, ops.tol, ops.cancelled, out},
          edgesA_(edgesOf(ops.boxA)),
          edgesB_(edgesOf(ops.boxB)) {}

    bool run() {
        if (a_.curved() || b_.curved()) return false;
        // An edge is broken where it enters the other box or leaves it, where it passes the other's
        // seam, and where the other's edges come to it at such a place.
        for (BoxEdge& e : edgesA_) findBreaks(a_, e, edgesB_);
        for (BoxEdge& e : edgesB_) findBreaks(b_, e, edgesA_);
        for (BoxEdge& e : edgesA_) takePieces(a_, e, false);
        for (BoxEdge& e : edgesB_) takePieces(b_, e, true);
        const std::vector<std::size_t> partA = parts(a_, false);
        const std::vector<std::size_t> partB = parts(b_, true);
        std::map<std::pair<std::size_t, std::size_t>, Overlap> regions;
        for (std::size_t i = 0; i < pieces_.size(); ++i) {
            const auto [found, fresh] = regions.try_emplace({partA[i], partB[i]});
            if (fresh) {
                found->second.onA = startingAt(pieces_[i].onA.front());
                found->second.onB = startingAt(pieces_[i].onB.front());
            }
            for (const Vec2& uv : pieces_[i].onA) grow(found->second.onA, uv);
            for (const Vec2& uv : pieces_[i].onB) grow(found->second.onB, uv);
        }
        for (auto& region : regions) {
            Overlap& o = region.second;
            if (!wide(*ops_.a, o.onA) || !wide(*ops_.b, o.onB)) continue;
            o.sameSense = sameSense(o.onA);
            out_.overlaps.push_back(o);
        }
        return true;
    }

private:
    static UvBox startingAt(const Vec2& uv) { return {{uv.x, uv.x}, {uv.y, uv.y}}; }
    static void grow(UvBox& b, const Vec2& uv) {
        b.u.min = std::min(b.u.min, uv.x);
        b.u.max = std::max(b.u.max, uv.x);
        b.v.min = std::min(b.v.min, uv.y);
        b.v.max = std::max(b.v.max, uv.y);
    }

    /// Breaks @p e at the place @p f, and the edges of the other box there, the place's (u, v) on
    /// it
    /// @p there on one side or the other of a seam.
    void breakAt(const OneSide& s, BoxEdge& e, double f, const Vec2& there,
                 std::array<BoxEdge, 4>& others) const {
        e.breaks.push_back(f);
        const Vec2 margin = s.onOther.margins(there);
        const UvBox& b = s.otherBox;
        const double alongU = (there.x - b.u.min) / (b.u.max - b.u.min);
        const double alongV = (there.y - b.v.min) / (b.v.max - b.v.min);
        // A place on the seam is on both of its edges.
        const auto on = [](double x, double edge, double slack, double period) {
            const double off = std::abs(x - edge);
            return off <= slack || (period > 0.0 && std::abs(off - period) <= slack);
        };
        const double periodU = s.onOther.periodicU() ? s.onOther.periodOfU() : 0.0;
        const double periodV = s.onOther.periodicV() ? s.onOther.periodOfV() : 0.0;
        if (on(there.y, b.v.min, margin.y, periodV)) others[0].breaks.push_back(alongU);
        if (on(there.y, b.v.max, margin.y, periodV)) others[1].breaks.push_back(alongU);
        if (on(there.x, b.u.min, margin.x, periodU)) others[2].breaks.push_back(alongV);
        if (on(there.x, b.u.max, margin.x, periodU)) others[3].breaks.push_back(alongV);
    }

    /// The places along @p e to look at: even ones, those where it passes the other box's bounds
    /// (@p bounds, too) and the middle between them, and one between each two of these. Between two
    /// of them it enters or leaves the other box once at most, however narrow that is.
    static std::vector<double> looksAlong(const OneSide& s, const BoxEdge& e,
                                          const std::vector<Vec2>& feet,
                                          std::vector<double>& bounds) {
        std::vector<double> looks;
        for (int i = 0; i <= kEdgeSamples; ++i) {
            looks.push_back(static_cast<double>(i) / kEdgeSamples);
        }
        // Where it is off the surface, and not past the end of one that ends.
        std::vector<char> clear;
        for (std::size_t i = 0; i < feet.size(); ++i) {
            const Vec2 uv = e.at(static_cast<double>(i) / kEdgeSamples);
            const Vec3 p = s.s.evaluate(uv.x, uv.y);
            const double off = (s.other.evaluate(feet[i].x, feet[i].y) - p).length();
            const double size = std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
            clear.push_back(
                !withinTolerance(off, s.tol, size) &&
                        !(s.other.kind() == SurfaceKind::Nurbs && s.onOther.besideEdge(p, feet[i]))
                    ? 1
                    : 0);
        }
        for (const bool alongV : {false, true}) {
            const Interval& r = alongV ? s.otherBox.v : s.otherBox.u;
            const bool periodic = alongV ? s.onOther.periodicV() : s.onOther.periodicU();
            const double period = alongV ? s.onOther.periodOfV() : s.onOther.periodOfU();
            const double rounding = Placer::rounding(r);
            const auto from = [&](double x) {
                return periodic ? x - period * std::round(x / period) : x;
            };
            // An edge along one of the other's own lines passes none of these.
            const bool still = std::all_of(feet.begin(), feet.end(), [&](const Vec2& uv) {
                return std::abs(from(alongV ? uv.y - feet[0].y : uv.x - feet[0].x)) <= rounding;
            });
            if (still) continue;
            const double middle = 0.5 * (r.min + r.max);
            for (const double bound : {r.min, middle, r.max}) {
                const auto past = [&](const Vec2& uv) {
                    return from((alongV ? uv.y : uv.x) - bound);
                };
                std::vector<double> at(feet.size());
                for (std::size_t i = 0; i < at.size(); ++i) at[i] = past(feet[i]);
                const auto value = [&](double f) {
                    const Vec2 uv = e.at(f);
                    return past(s.footBeside(s.s.evaluate(uv.x, uv.y), near(feet, f)));
                };
                const auto found = [&](double f) {
                    looks.push_back(f);
                    if (bound != middle) bounds.push_back(f);
                };
                for (std::size_t i = 0; i < kEdgeSamples;) {
                    // A step that stands clear of the surface at both its ends has no bound in it.
                    std::size_t to = i;
                    while (to < kEdgeSamples && !(clear[to] && clear[to + 1])) ++to;
                    if (to > i) {
                        everyRoot({at.begin() + static_cast<std::ptrdiff_t>(i),
                                   at.begin() + static_cast<std::ptrdiff_t>(to) + 1},
                                  static_cast<double>(i) / kEdgeSamples,
                                  static_cast<double>(to) / kEdgeSamples, false, rounding, value,
                                  found);
                    }
                    i = to + 1;
                }
            }
        }
        std::sort(looks.begin(), looks.end());
        looks.erase(std::unique(looks.begin(), looks.end(),
                                [](double x, double y) { return y - x <= kSamePlace; }),
                    looks.end());
        if (looks.size() > kEdgeSamples + 1) {
            for (std::size_t i = looks.size() - 1; i > 0; --i) {
                looks.push_back(0.5 * (looks[i - 1] + looks[i]));
            }
            std::sort(looks.begin(), looks.end());
        }
        return looks;
    }

    /// The foot of the sample nearest the place @p f along an edge.
    static const Vec2& near(const std::vector<Vec2>& feet, double f) {
        return feet[static_cast<std::size_t>(std::lround(f * kEdgeSamples))];
    }

    void findBreaks(const OneSide& s, BoxEdge& e, std::array<BoxEdge, 4>& others) const {
        // The whole of the other surface is searched for the feet of these places only: of any
        // between them, from the nearest of theirs.
        std::vector<Vec2> feet(kEdgeSamples + 1);
        for (std::size_t i = 0; i < feet.size(); ++i) {
            const Vec2 uv = e.at(static_cast<double>(i) / kEdgeSamples);
            const Vec2 before = i > 0 ? feet[i - 1] : noFoot();
            feet[i] = s.foot(s.s.evaluate(uv.x, uv.y), before);
        }
        const auto across = [&](double f, Vec2& there) {
            return s.standsBeside(e.at(f), there) == OneSide::Stands::On;
        };
        std::vector<double> bounds;
        const std::vector<double> looks = looksAlong(s, e, feet, bounds);
        for (const double f : bounds) {
            Vec2 there = near(feet, f);
            if (across(f, there)) breakAt(s, e, f, there, others);
        }
        std::vector<char> in(looks.size(), 0);
        std::vector<Vec2> there(looks.size());
        for (std::size_t i = 0; i < in.size(); ++i) {
            there[i] = near(feet, looks[i]);
            in[i] = across(looks[i], there[i]) ? 1 : 0;
        }
        // Between a place in the other box and one outside it.
        const auto edgeOf = [&](double inside, double outside, Vec2 uv) {
            for (int r = 0; r < kRounds; ++r) {
                const double mid = 0.5 * (inside + outside);
                if (mid == inside || mid == outside) break;
                Vec2 at = uv;
                if (across(mid, at)) {
                    inside = mid;
                    uv = at;
                } else {
                    outside = mid;
                }
            }
            breakAt(s, e, inside, uv, others);
        };
        for (std::size_t i = 0; i + 1 < in.size(); ++i) {
            if (in[i] == in[i + 1]) continue;
            const std::size_t inside = in[i] != 0 ? i : i + 1;
            edgeOf(looks[inside], looks[in[i] != 0 ? i + 1 : i], there[inside]);
        }
    }

    void takePieces(const OneSide& s, BoxEdge& e, bool swapped) {
        for (double& f : e.breaks) f = std::isfinite(f) ? std::clamp(f, 0.0, 1.0) : 0.0;
        std::sort(e.breaks.begin(), e.breaks.end());
        for (std::size_t i = 0; i + 1 < e.breaks.size(); ++i) {
            const double from = e.breaks[i];
            const double to = e.breaks[i + 1];
            if (to - from <= kSamePlace) continue;
            const double mid = 0.5 * (from + to);
            // It bounds a region where the place a tolerance in from it is shared too, and is on
            // that one's side of a seam it runs along; else the two boxes only meet there.
            Vec2 there = noFoot();
            if (!s.across(inwards(s, e, mid), there)) continue;
            there = beside(s, e.at(mid), there);
            BoundaryPiece piece;
            std::vector<Vec2>& own = swapped ? piece.onB : piece.onA;
            std::vector<Vec2>& far = swapped ? piece.onA : piece.onB;
            // Out from the middle each way, so that both its ends are on the middle's side of a
            // seam it runs up to, or along.
            const auto half = static_cast<int>(std::ceil(0.5 * kEdgeSamples * (to - from))) + 2;
            const std::size_t n = static_cast<std::size_t>(half) * 2 + 1;
            const auto middle = static_cast<std::size_t>(half);
            const auto placeOf = [&](std::size_t k) {
                if (k == 0) return from;
                return k + 1 == n ? to
                                  : from + (to - from) * static_cast<double>(k) /
                                               static_cast<double>(n - 1);
            };
            own.resize(n);
            far.resize(n);
            own[middle] = e.at(mid);
            far[middle] = there;
            for (std::size_t k = middle; k-- > 0;) {
                own[k] = e.at(placeOf(k));
                far[k] = beside(s, own[k], far[k + 1]);
            }
            for (std::size_t k = middle + 1; k < n; ++k) {
                own[k] = e.at(placeOf(k));
                far[k] = beside(s, own[k], far[k - 1]);
            }
            reach(s, e, placeOf, own, far);
            pieces_.push_back(std::move(piece));
        }
    }

    /// The place a tolerance into its own box from the edge @p e's place @p f.
    static Vec2 inwards(const OneSide& s, const BoxEdge& e, double f) {
        const Vec2 uv = e.at(f);
        const Vec2 margin = s.own.margins(uv);
        const Vec2 middle{0.5 * (s.box.u.min + s.box.u.max), 0.5 * (s.box.v.min + s.box.v.max)};
        const auto into = [](double x, double to, double by) {
            return x + std::copysign(std::min(by, 0.5 * std::abs(to - x)), to - x);
        };
        if (e.from.x == e.to.x) return {into(uv.x, middle.x, margin.x), uv.y};
        return {uv.x, into(uv.y, middle.y, margin.y)};
    }

    /// The other's (u, v) of the place @p uv, on the side of a seam that @p near is.
    static Vec2 beside(const OneSide& s, const Vec2& uv, const Vec2& near) {
        Vec2 there = near;
        if (!s.across(uv, there)) return near;  // an end, out by rounding
        const auto turn = [](double x, double to, const Interval& r, double period) {
            return std::clamp(x + period * std::round((to - x) / period), r.min, r.max);
        };
        if (s.onOther.periodicU()) {
            there.x = turn(there.x, near.x, s.otherBox.u, s.onOther.periodOfU());
        }
        if (s.onOther.periodicV()) {
            there.y = turn(there.y, near.y, s.otherBox.v, s.onOther.periodOfV());
        }
        return there;
    }

    /// The farthest an edge reaches on the other surface may lie between two samples: adds it.
    template <class PlaceOf>
    static void reach(const OneSide& s, const BoxEdge& e, const PlaceOf& placeOf,
                      std::vector<Vec2>& own, std::vector<Vec2>& far) {
        // What is added goes at the end, past the piece's own: its ends are told by the first two.
        const std::size_t n = own.size();
        std::vector<Vec2> ownMore;
        std::vector<Vec2> farMore;
        for (std::size_t k = 1; k + 1 < n; ++k) {
            for (const bool alongV : {false, true}) {
                const auto value = [&](const Vec2& uv) { return alongV ? uv.y : uv.x; };
                const double before = value(far[k]) - value(far[k - 1]);
                const double after = value(far[k + 1]) - value(far[k]);
                if (!(before * after < 0.0)) continue;
                const double f =
                    farthest(placeOf(k - 1), placeOf(k + 1), before > 0.0 ? 1.0 : -1.0,
                             [&](double x) { return value(beside(s, e.at(x), far[k])); });
                ownMore.push_back(e.at(f));
                farMore.push_back(beside(s, ownMore.back(), far[k]));
            }
        }
        // Between the two ends, which stay first and last.
        own.insert(own.end() - 1, ownMore.begin(), ownMore.end());
        far.insert(far.end() - 1, farMore.begin(), farMore.end());
    }

    template <class Value>
    static double farthest(double lo, double hi, double sign, const Value& value) {
        const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
        double x1 = hi - golden * (hi - lo);
        double x2 = lo + golden * (hi - lo);
        double f1 = sign * value(x1);
        double f2 = sign * value(x2);
        for (int r = 0; r < kRounds && x1 < x2; ++r) {
            if (f1 > f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - golden * (hi - lo);
                f1 = sign * value(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + golden * (hi - lo);
                f2 = sign * value(x2);
            }
        }
        return 0.5 * (lo + hi);
    }

    /// Which part of the shared region in the box of @p s each piece bounds.
    std::vector<std::size_t> parts(const OneSide& s, bool onB) const {
        const auto of = [&](std::size_t i) -> const std::vector<Vec2>& {
            return onB ? pieces_[i].onB : pieces_[i].onA;
        };
        const std::size_t n = pieces_.size();
        Joined sets(n);
        const auto same = [&](const Vec2& x, const Vec2& y) {
            const Vec2 margin = s.own.margins(x);
            return std::abs(x.x - y.x) <= margin.x && std::abs(x.y - y.y) <= margin.y;
        };
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = i + 1; j < n; ++j) {
                for (const Vec2& x : {of(i).front(), of(i).back()}) {
                    if (same(x, of(j).front()) || same(x, of(j).back())) sets.join(i, j);
                }
            }
        }
        const auto labels = [&](const Joined& in) {
            std::vector<std::size_t> out(n);
            for (std::size_t i = 0; i < n; ++i) out[i] = in.of(i);
            return out;
        };
        std::vector<std::size_t> first = labels(sets);
        if (std::all_of(first.begin(), first.end(), [&](std::size_t l) { return l == first[0]; })) {
            return first;
        }
        return throughCells(s, onB, first);
    }

    /// @p known with the parts one of which lies inside another made one.
    std::vector<std::size_t> throughCells(const OneSide& s, bool onB,
                                          const std::vector<std::size_t>& known) const {
        const std::size_t n = pieces_.size();
        const auto of = [&](std::size_t i) -> const std::vector<Vec2>& {
            return onB ? pieces_[i].onB : pieces_[i].onA;
        };
        // Even lines, and one through every end of a piece: a region between the boxes' own lines
        // has a cell of its own.
        std::vector<double> us;
        std::vector<double> vs;
        for (int i = 0; i <= kCells; ++i) {
            const double f = static_cast<double>(i) / kCells;
            us.push_back(s.box.u.min + (s.box.u.max - s.box.u.min) * f);
            vs.push_back(s.box.v.min + (s.box.v.max - s.box.v.min) * f);
        }
        for (std::size_t i = 0; i < n; ++i) {
            for (const Vec2& x : {of(i).front(), of(i).back()}) {
                us.push_back(x.x);
                vs.push_back(x.y);
            }
        }
        const auto settle = [](std::vector<double>& x, const Interval& r) {
            std::sort(x.begin(), x.end());
            const double least = 1e-9 * (r.max - r.min);
            x.erase(
                std::unique(x.begin(), x.end(), [&](double a, double b) { return b - a <= least; }),
                x.end());
        };
        settle(us, s.box.u);
        settle(vs, s.box.v);
        const std::size_t nu = us.size() - 1;
        const std::size_t nv = vs.size() - 1;
        const auto index = [&](std::size_t i, std::size_t j) { return i * nv + j; };
        const auto centre = [&](std::size_t i, std::size_t j) {
            return Vec2{0.5 * (us[i] + us[i + 1]), 0.5 * (vs[j] + vs[j + 1])};
        };
        std::vector<char> in(nu * nv, 0);
        std::vector<Vec2> there(nu * nv);
        Vec2 foot = noFoot();
        for (std::size_t i = 0; i < nu; ++i) {
            for (std::size_t along = 0; along < nv; ++along) {
                const std::size_t j = i % 2 == 0 ? along : nv - 1 - along;
                in[index(i, j)] = s.across(centre(i, j), foot) ? 1 : 0;
                there[index(i, j)] = foot;
            }
        }
        // Looking the closer the nearer @p x, which is where another region may be next to it.
        const auto clear = [&](const Vec2& x, const Vec2& y, Vec2 near, int looks) {
            for (double f = 0.5; looks > 0; --looks, f *= 0.5) {
                if (!s.across(x + (y - x) * f, near)) return false;
            }
            return true;
        };
        // The cells and the pieces, joined.
        Joined sets(n + nu * nv);
        for (std::size_t i = 0; i < n; ++i) sets.join(i, known[i]);
        for (std::size_t i = 0; i < nu; ++i) {
            for (std::size_t j = 0; j < nv; ++j) {
                if (in[index(i, j)] == 0) continue;
                const auto next = [&](std::size_t a, std::size_t b) {
                    if (in[index(a, b)] == 0) return;
                    if (clear(centre(i, j), centre(a, b), there[index(i, j)], 1)) {
                        sets.join(n + index(i, j), n + index(a, b));
                    }
                };
                if (i + 1 < nu) next(i + 1, j);
                if (j + 1 < nv) next(i, j + 1);
            }
        }
        const auto cellOf = [](const std::vector<double>& lines, double x) {
            const auto above = std::upper_bound(lines.begin(), lines.end(), x);
            const auto i =
                static_cast<std::size_t>(std::max<std::ptrdiff_t>(above - lines.begin() - 1, 0));
            return std::min(i, lines.size() - 2);
        };
        for (std::size_t i = 0; i < n; ++i) {
            const std::vector<Vec2>& along = of(i);
            bool joined = false;
            for (const double f : {0.5, 0.25, 0.75, 0.0, 1.0}) {
                const Vec2& x =
                    along[static_cast<std::size_t>(f * static_cast<double>(along.size() - 1))];
                const std::size_t cu = cellOf(us, x.x);
                const std::size_t cv = cellOf(vs, x.y);
                for (std::size_t a = cu > 0 ? cu - 1 : 0; a <= cu + 1 && a < nu && !joined; ++a) {
                    for (std::size_t b = cv > 0 ? cv - 1 : 0; b <= cv + 1 && b < nv; ++b) {
                        if (in[index(a, b)] == 0) continue;
                        if (!clear(x, centre(a, b), there[index(a, b)], kOnTheWay)) continue;
                        sets.join(i, n + index(a, b));
                        joined = true;
                        break;
                    }
                }
                if (joined) break;
            }
        }
        std::vector<std::size_t> out(n);
        for (std::size_t i = 0; i < n; ++i) out[i] = sets.of(i);
        return out;
    }

    /// Whether the region is wider than the tolerance both ways on @p s.
    bool wide(const Surface& s, const UvBox& b) const {
        double alongU = 0.0;
        double alongV = 0.0;
        for (const double f : {0.25, 0.5, 0.75}) {
            const SurfaceDerivatives d =
                s.derivatives(b.u.min + f * (b.u.max - b.u.min), b.v.min + f * (b.v.max - b.v.min));
            alongU = std::max(alongU, d.du.length() * (b.u.max - b.u.min));
            alongV = std::max(alongV, d.dv.length() * (b.v.max - b.v.min));
        }
        return alongU > ops_.tol.linear && alongV > ops_.tol.linear;
    }

    bool sameSense(const UvBox& onA) const {
        double sum = 0.0;
        for (const double f : {0.5, 0.3, 0.7}) {
            const Vec2 uv{onA.u.min + f * (onA.u.max - onA.u.min),
                          onA.v.min + f * (onA.v.max - onA.v.min)};
            const Vec2 there = ops_.b->invert(ops_.a->evaluate(uv.x, uv.y));
            sum += ops_.a->normal(uv.x, uv.y).dot(ops_.b->normal(there.x, there.y));
        }
        return sum >= 0.0;
    }

    const Operands& ops_;
    SurfaceIntersection& out_;
    Placer onA_, onB_;
    OneSide a_, b_;
    std::array<BoxEdge, 4> edgesA_, edgesB_;
    std::vector<BoundaryPiece> pieces_;
};

}  // namespace

bool addOverlaps(const Operands& ops, SurfaceIntersection& out) {
    return SharedRegions(ops, out).run();
}

}  // namespace hz::geo::intersect::detail
