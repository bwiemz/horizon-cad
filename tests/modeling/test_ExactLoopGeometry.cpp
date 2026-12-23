// The geometry the exact validator judges a face's loops by: loops that touch, or whose own two
// sides run into a corner together, are sound, and loops that cross are not, however shallowly.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactLoopGeometry.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/math/RobustPredicates.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/LoopUnwrap.h"

namespace {

namespace detail = hz::topo::detail;
using hz::geo::Circle2D;
using hz::geo::Line2D;
using hz::math::Containment;
using hz::math::Vec2;
using hz::topo::LoopPolygon;

constexpr double kPi = std::numbers::pi;
constexpr double kTolerance = 1e-6;
double tolerance(const Vec2& /*at*/) {
    return kTolerance;
}

/// A loop put together from lines and arcs, turned and moved, its chords started anywhere in it.
class Drawing {
public:
    Drawing(double turn, Vec2 by, std::size_t start) : turn_(turn), by_(by), start_(start) {}

    struct Arc {
        Vec2 centre;
        double radius, from, to;  ///< angles; backwards where @c to is the less
    };
    static Arc whole(const Vec2& centre, double radius, double from = 0.0) {
        return {centre, radius, from, from + 2.0 * kPi};
    }

    void line(const Vec2& a, const Vec2& b) {
        pieces_.push_back({std::make_shared<Line2D>(placed(a), placed(b)), 0.0, 1.0});
    }
    void polygon(const std::vector<Vec2>& corners) {
        for (std::size_t i = 0; i < corners.size(); ++i) {
            line(corners[i], corners[(i + 1) % corners.size()]);
        }
    }
    void arc(const Arc& a) {
        pieces_.push_back(
            {std::make_shared<Circle2D>(placed(a.centre), a.radius), a.from + turn_, a.to + turn_});
    }

    LoopPolygon loop() const {
        LoopPolygon chords;
        constexpr int kChords = hz::topo::kLoopSamples - 1;
        for (const Piece& p : pieces_) {
            for (int k = 0; k < kChords; ++k) {
                hz::topo::LoopSegment s;
                s.curve = p.curve.get();
                s.t0 = p.from + (p.to - p.from) * k / kChords;
                s.t1 = p.from + (p.to - p.from) * (k + 1) / kChords;
                s.a = p.curve->evaluate(s.t0);
                s.b = p.curve->evaluate(s.t1);
                chords.push_back(s);
            }
        }
        std::rotate(chords.begin(),
                    chords.begin() + static_cast<std::ptrdiff_t>(start_ % chords.size()),
                    chords.end());
        return chords;
    }

    Vec2 placed(const Vec2& p) const {
        const double c = std::cos(turn_);
        const double s = std::sin(turn_);
        return {by_.x + p.x * c - p.y * s, by_.y + p.x * s + p.y * c};
    }

private:
    struct Piece {
        std::shared_ptr<const hz::geo::Curve2D> curve;
        double from, to;
    };
    double turn_;
    Vec2 by_;
    std::size_t start_;
    std::vector<Piece> pieces_;
};

/// Runs @p check with drawings turned and moved every way.
template <class Check>
void everyWay(const Check& check) {
    std::mt19937 rng(20261223);
    const auto uniform = [&](double lo, double hi) {
        return lo + (hi - lo) * (static_cast<double>(rng()) / 4294967296.0);
    };
    for (int k = 0; k < 60; ++k) {
        SCOPED_TRACE(k);
        const double turn = k == 0 ? 0.0 : uniform(0.0, 2.0 * kPi);
        const double x = k == 0 ? 0.0 : uniform(-20.0, 20.0);
        const double y = k == 0 ? 0.0 : uniform(-20.0, 20.0);
        const auto drawing = [&] { return Drawing(turn, {x, y}, k == 0 ? 0 : rng()); };
        check(drawing, uniform);
    }
}

void expectCross(const LoopPolygon& p, const LoopPolygon& q, bool cross) {
    EXPECT_EQ(detail::loopsCross(p, q, tolerance), cross);
    EXPECT_EQ(detail::loopsCross(q, p, tolerance), cross);
    EXPECT_EQ(detail::LoopIndex(p).crosses(detail::LoopIndex(q), tolerance), cross);
}
void expectItself(const LoopPolygon& p, bool cross) {
    EXPECT_EQ(detail::selfIntersects(p, tolerance), cross);
    EXPECT_EQ(detail::LoopIndex(p).selfIntersects(tolerance), cross);
}

TEST(ExactLoopGeometry, SidesThatOverrunTheirCorner) {
    // Two sides whose ends run past one another at the corner they meet in: no crossing where the
    // corner is no better known than that, and one where it is, or where they cross elsewhere.
    const double over = 100.0 * tolerance({0.0, 0.0});
    const std::vector<std::pair<Vec2, Vec2>> sides = {
        {{0, 0}, {3.0 + over, 0}}, {{3.0, -over}, {3.0, 3.0}}, {{3.0, 3.0}, {0, 0}}};
    for (std::size_t first = 0; first < sides.size(); ++first) {
        for (const double join : {0.0, 0.1 * over, over}) {
            SCOPED_TRACE(std::to_string(first) + ", " + std::to_string(join / over));
            std::vector<std::shared_ptr<const hz::geo::Curve2D>> curves;
            LoopPolygon loop;
            for (std::size_t k = 0; k < sides.size(); ++k) {
                const auto& [from, to] = sides[(first + k) % sides.size()];
                curves.push_back(std::make_shared<hz::geo::Line2D>(from, to));
                const auto& line = *curves.back();
                hz::topo::LoopSegment side{&line, line.tMin(), line.tMax(), {}, from, to};
                side.join = join;
                loop.push_back(side);
            }
            expectItself(loop, join < over);
            // The corner across from it says nothing of this one.
            for (std::size_t k = 0; k < sides.size(); ++k) {
                loop[k].join = (first + k) % sides.size() == 0 ? 0.0 : over;
            }
            expectItself(loop, true);
        }
    }
}

TEST(ExactLoopGeometry, CirclesThatTouch) {
    everyWay([](const auto& drawing, const auto& uniform) {
        const double r = uniform(0.5, 4.0);
        const double way = uniform(0.0, 2.0 * kPi);
        const Vec2 out(std::cos(way), std::sin(way));
        for (const double inside : {1.0, -1.0}) {
            // From beside it or from within, off by half the tolerance either way.
            for (const double deep : {0.0, 0.5, -0.5}) {
                SCOPED_TRACE(deep);
                Drawing big = drawing();
                big.arc(Drawing::whole({0, 0}, 5.0, uniform(0.0, 6.0)));
                Drawing small = drawing();
                const double apart = 5.0 + inside * r - inside * deep * kTolerance;
                small.arc(Drawing::whole(out * apart, r, uniform(0.0, 6.0)));
                expectCross(big.loop(), small.loop(), false);
            }
        }
    });
}

TEST(ExactLoopGeometry, CirclesThatCrossByLittle) {
    // By from the whole of the smaller one down to ten tolerances: most of these are less than
    // the chords they are sampled by stray, so that the chords do not cross at all.
    everyWay([](const auto& drawing, const auto& uniform) {
        for (int k = 0; k < 20; ++k) {
            const double r = uniform(0.5, 4.0);
            const double way = uniform(0.0, 2.0 * kPi);
            const double deep = std::pow(10.0, uniform(-5.0, 0.0)) * r;
            SCOPED_TRACE(deep);
            const double inside = k % 2 == 0 ? 1.0 : -1.0;
            Drawing big = drawing();
            big.arc(Drawing::whole({0, 0}, 5.0, uniform(0.0, 6.0)));
            const double apart = 5.0 + inside * r - inside * std::max(deep, 10 * kTolerance);
            Drawing small = drawing();
            small.arc(
                Drawing::whole(Vec2(std::cos(way), std::sin(way)) * apart, r, uniform(0.0, 6.0)));
            expectCross(big.loop(), small.loop(), true);
        }
    });
}

/// A line from (0, 0) to (10, 0) that waves about it once between each two of its samples, so that
/// these and the places midway between them are all on the line.
class Wave : public hz::geo::Curve2D {
public:
    Vec2 evaluate(double t) const override { return {10 * t, 0.05 * std::sin(kRate * t)}; }
    Vec2 derivative(double t, int /*order*/) const override {
        return {10, 0.05 * kRate * std::cos(kRate * t)};
    }
    double tMin() const override { return 0.0; }
    double tMax() const override { return 1.0; }
    bool isClosed() const override { return false; }

private:
    static constexpr double kRate = 2.0 * kPi * (hz::topo::kLoopSamples - 1);
};

TEST(ExactLoopGeometry, AWaveIsToldByItsQuarters) {
    const Wave wave;
    LoopPolygon outer;
    const std::vector<Vec2> corners{{10, 0}, {10, 10}, {0, 10}, {0, 0}};
    Drawing rest(0.0, {0, 0}, 0);
    for (std::size_t i = 0; i + 1 < corners.size(); ++i) rest.line(corners[i], corners[i + 1]);
    constexpr int kChords = hz::topo::kLoopSamples - 1;
    for (int k = 0; k < kChords; ++k) {
        hz::topo::LoopSegment s;
        s.curve = &wave;
        s.t0 = static_cast<double>(k) / kChords;
        s.t1 = static_cast<double>(k + 1) / kChords;
        s.a = wave.evaluate(s.t0);
        s.b = wave.evaluate(s.t1);
        outer.push_back(s);
    }
    const LoopPolygon sides = rest.loop();
    outer.insert(outer.end(), sides.begin(), sides.end());
    // A corner under a crest crosses it, and one clear of the wave does not.
    const double crest = 10.0 * (3 + 0.25) / kChords;
    for (const double low : {0.02, 0.051}) {
        Drawing hole(0.0, {0, 0}, 0);
        hole.polygon({{crest, low}, {crest + 1, 3}, {crest - 1, 3}});
        expectCross(outer, hole.loop(), low < 0.05);
    }
}

TEST(ExactLoopGeometry, ALoopThatCrossesItselfByLittle) {
    everyWay([](const auto& drawing, const auto& uniform) {
        const double deep = std::pow(10.0, uniform(-5.0, -1.0));
        SCOPED_TRACE(deep);
        // The bar whose long sides bend in, past one another.
        const double r = uniform(3.0, 8.0);
        const double y = r - 0.5 * deep;
        const double half = 0.8;
        const double end = r * std::sin(half);
        const double low = y - r * std::cos(half);
        Drawing bar = drawing();
        bar.arc({{0, -y}, r, 0.5 * kPi + half, 0.5 * kPi - half});
        bar.line({end, -low}, {end, low});
        bar.arc({{0, y}, r, -0.5 * kPi + half, -0.5 * kPi - half});
        bar.line({-end, low}, {-end, -low});
        expectItself(bar.loop(), true);
        // Two sides that leave a corner and cross again before either's first sample: a line, and
        // an arc that starts below it and comes up through it.
        const double long1 = uniform(5.0, 10.0);
        const double chord = uniform(0.02, 0.06) * long1;
        const double radius = 4.0;
        const double turn = std::asin(chord / (2 * radius));
        const Vec2 centre(chord / 2, radius * std::cos(turn));
        Drawing wedge = drawing();
        wedge.line({long1, 0}, {0, 0});
        wedge.arc({centre, radius, -0.5 * kPi - turn, 0.5 * kPi});
        wedge.line({centre.x, centre.y + radius}, {long1, centre.y + radius});
        wedge.line({long1, centre.y + radius}, {long1, 0});
        expectItself(wedge.loop(), true);
        // And one that leaves the corner upward crosses nothing.
        Drawing sound = drawing();
        sound.line({long1, 0}, {0, 0});
        sound.arc({{0, radius}, radius, -0.5 * kPi, 0.5 * kPi});
        sound.line({0, 2 * radius}, {long1, 2 * radius});
        sound.line({long1, 2 * radius}, {long1, 0});
        expectItself(sound.loop(), false);
    });
}

TEST(ExactLoopGeometry, ACornerThatTouchesASide) {
    everyWay([](const auto& drawing, const auto& uniform) {
        Drawing plate = drawing();
        plate.polygon({{0, 0}, {10, 0}, {10, 10}, {0, 10}});
        const LoopPolygon outer = plate.loop();
        const double at = uniform(3.0, 7.0);
        for (const double deep : {0.0, 0.5, -0.5, 20.0, 5000.0}) {
            SCOPED_TRACE(deep);
            Drawing hole = drawing();
            hole.polygon({{at, -deep * kTolerance}, {at + 1.5, 2}, {at, 5}, {at - 2, 2}});
            const LoopPolygon inner = hole.loop();
            expectCross(outer, inner, deep > 1.0);
            if (deep > 1.0) continue;
            // The corner is on the side: clearly neither within it nor without. The others are in.
            const Vec2 corner = hole.placed({at, -deep * kTolerance});
            detail::LoopIndex index(outer);
            for (const Containment side : {Containment::Inside, Containment::Outside}) {
                EXPECT_FALSE(index.clearly(side, corner, tolerance));
            }
            EXPECT_FALSE(detail::clearlyInside(outer, corner, tolerance));
            EXPECT_FALSE(detail::clearlyOutside(outer, corner, tolerance));
            EXPECT_TRUE(detail::clearlyInside(outer, hole.placed({at, 5}), tolerance));
            EXPECT_TRUE(detail::clearlyOutside(outer, hole.placed({at, -0.01}), tolerance));
        }
    });
}

TEST(ExactLoopGeometry, ALoopThatTouchesItself) {
    everyWay([](const auto& drawing, const auto& uniform) {
        // A bar whose two long sides bend in to touch one another midway.
        for (const double deep : {0.0, 0.5, -0.5}) {
            SCOPED_TRACE(deep);
            const double r = uniform(3.0, 8.0);
            const double y = r - 0.5 * deep * kTolerance;
            const double half = 0.8;
            const double end = r * std::sin(half);
            const double low = y - r * std::cos(half);
            Drawing bar = drawing();
            bar.arc({{0, -y}, r, 0.5 * kPi + half, 0.5 * kPi - half});
            bar.line({end, -low}, {end, low});
            bar.arc({{0, y}, r, -0.5 * kPi + half, -0.5 * kPi - half});
            bar.line({-end, low}, {-end, -low});
            expectItself(bar.loop(), false);
        }
    });
}

TEST(ExactLoopGeometry, ACornerOfNoWidth) {
    everyWay([](const auto& drawing, const auto& uniform) {
        // The crescent between two circles that touch: its two sides leave the corner along one
        // another, and rounding puts either on either side of the other.
        const double r = uniform(1.0, 4.0);
        for (const double off : {0.0, 0.3 * kTolerance, -0.3 * kTolerance}) {
            Drawing crescent = drawing();
            crescent.arc({{0, 0}, 5.0, 0.0, kPi});
            crescent.line({-5, 0}, {5 - 2 * r + off, 0});
            crescent.arc({{5 - r + off, 0}, r, kPi, 0.0});
            expectItself(crescent.loop(), false);
        }
        // A loop crossed once is that wherever, though what is beyond the crossing is small.
        const double beyond = uniform(1e-3, 1.0);
        Drawing bow = drawing();
        bow.polygon({{0, 0}, {5 + beyond, beyond}, {5 + beyond, -beyond}, {0, 10}});
        expectItself(bow.loop(), true);
    });
}

}  // namespace
