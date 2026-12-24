// The geometry the exact validator judges a face's loops by: loops that touch, or whose own two
// sides run into a corner together, are sound, and loops that cross are not, however shallowly.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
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
    detail::LoopIndex one(p);
    detail::LoopIndex two(q);
    EXPECT_EQ(one.crosses(two, tolerance), cross);
    EXPECT_EQ(two.crosses(one, tolerance), cross);
}
void expectItself(const LoopPolygon& p, bool cross) {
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
            EXPECT_TRUE(index.clearly(Containment::Inside, hole.placed({at, 5}), tolerance));
            EXPECT_TRUE(index.clearly(Containment::Outside, hole.placed({at, -0.01}), tolerance));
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

/// A straight side run at an uneven pace: slow at its start, fast at its end.
class Hurried : public hz::geo::Curve2D {
public:
    Hurried(const Vec2& from, const Vec2& to) : from_(from), way_(to - from) {}
    Vec2 evaluate(double t) const override { return from_ + way_ * (t * t * t); }
    Vec2 derivative(double t, int /*order*/) const override { return way_ * (3.0 * t * t); }
    double tMin() const override { return 0.0; }
    double tMax() const override { return 1.0; }
    bool isClosed() const override { return false; }

private:
    Vec2 from_, way_;
};

TEST(ExactLoopGeometry, SidesRunAtAnUnevenPace) {
    // A corner pushed through a side by from a tenth down to ten tolerances: where along either
    // they meet is not where a chord of theirs would have it by its parameter.
    std::vector<std::shared_ptr<const hz::geo::Curve2D>> curves;
    const auto triangle = [&](const Vec2& a, const Vec2& b, const Vec2& c) {
        const std::array<Vec2, 3> corners{a, b, c};
        LoopPolygon loop;
        for (std::size_t k = 0; k < 3; ++k) {
            curves.push_back(std::make_shared<Hurried>(corners[k], corners[(k + 1) % 3]));
            const auto& side = *curves.back();
            loop.push_back({&side, 0.0, 1.0, {}, side.evaluate(0.0), side.evaluate(1.0)});
        }
        return loop;
    };
    for (const double deep : {1e-1, 1e-2, 1e-3, 1e-4, 1e-5}) {
        for (const double at : {1.0, 3.3, 5.0, 8.7}) {
            SCOPED_TRACE(std::to_string(deep) + " at " + std::to_string(at));
            const LoopPolygon side = triangle({0, 0}, {10, 0}, {5, 8});
            for (const std::array<double, 2>& feet :
                 {std::array{-4.0, 1.0}, std::array{-0.5, 6.0}}) {
                const Vec2 left(at + feet[0], -3), right(at + feet[1], -3);
                expectCross(side, triangle({at, deep}, left, right), true);
                expectCross(side, triangle(left, right, {at, deep}), true);
                expectCross(side, triangle({at, -deep}, left, right), false);
            }
        }
    }
}

TEST(ExactLoopGeometry, WhatEndsJustBeyondASide) {
    everyWay([](const auto& drawing, const auto& uniform) {
        Drawing wall = drawing();
        wall.polygon({{-5, 0}, {5, 0}, {5, 10}, {-5, 10}});
        const double at = uniform(-2.0, 2.0);
        // A peg whose end is eight tolerances out, where only its end is clear of its corners.
        const double out = 8 * kTolerance;
        Drawing peg = drawing();
        peg.polygon({{at, -out}, {at + 2, -out}, {at + 2, 4}, {at, 4}});
        expectCross(wall.loop(), peg.loop(), true);
        // A needle whose point is a chord and a half out, and ten tolerances wide at the wall:
        // too narrow to look within beside the chords at the point itself.
        const double chord = 3.0 / (hz::topo::kLoopSamples - 1);
        const double half = 5 * kTolerance * 3.0 / (1.5 * chord);
        Drawing needle = drawing();
        needle.polygon(
            {{at, -1.5 * chord}, {at + half, 3 - 1.5 * chord}, {at - half, 3 - 1.5 * chord}});
        expectCross(wall.loop(), needle.loop(), true);
        // Two whose shared part is ten tolerances high and has a corner six from either end, by
        // which there is no room beside them.
        const Vec2 end = Vec2(0.5, std::sqrt(0.75)) * (6 * kTolerance);
        const auto trough = [&](double up) {
            Drawing d = drawing();
            d.polygon({{-1, up * 2 * std::sqrt(0.75)},
                       {end.x, -up * end.y},
                       {3 - end.x, -up * end.y},
                       {4, up * 2 * std::sqrt(0.75)}});
            return d;
        };
        const Drawing below = trough(1), above = trough(-1);
        expectCross(below.loop(), above.loop(), true);
    });
}

TEST(ExactLoopGeometry, ALoopThatGoesRoundTwice) {
    // Over itself all the way, so that nowhere along it is it alone.
    everyWay([](const auto& drawing, const auto& uniform) {
        const double r = uniform(0.5, 5.0);
        Drawing twice = drawing();
        twice.arc({{0, 0}, r, 0.0, 4.0 * kPi});
        expectItself(twice.loop(), true);
        Drawing again = drawing();
        for (int k = 0; k < 2; ++k) again.arc({{0, 0}, r, 2.0 * kPi, 0.0});
        expectItself(again.loop(), true);
        // Two that run along one another, and beside each other or one within the other there.
        Drawing one = drawing();
        one.arc({{0, 0}, r, 0.0, kPi});
        one.line({-r, 0}, {r, 0});
        Drawing other = drawing();
        other.arc({{0, 0}, r, 0.0, kPi});
        other.arc({{0, 0}, r, kPi, 2.0 * kPi});
        expectCross(one.loop(), other.loop(), false);
        Drawing below = drawing();
        below.arc({{0, 0}, r, kPi, 2.0 * kPi});
        below.line({r, 0}, {-r, 0});
        expectCross(one.loop(), below.loop(), false);
    });
}

/// How often the polygon of @p corners goes round @p p, counter-clockwise.
int turnsRound(const std::vector<Vec2>& corners, const Vec2& p) {
    int turns = 0;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2& a = corners[i];
        const Vec2& b = corners[(i + 1) % corners.size()];
        const double side = (b - a).cross(p - a);
        if (a.y <= p.y && b.y > p.y && side > 0.0) ++turns;
        if (a.y > p.y && b.y <= p.y && side < 0.0) --turns;
    }
    return turns;
}

/// A place in each of the parts that the sides of @p polygons, drawn on as lines, cut the plane
/// into: each part has a corner where two of the lines meet, and is between two of them there.
std::vector<Vec2> placeInEachPart(const std::vector<std::vector<Vec2>>& polygons) {
    std::vector<std::pair<Vec2, Vec2>> lines;
    std::vector<double> ways;
    for (const std::vector<Vec2>& corners : polygons) {
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const Vec2 along = corners[(i + 1) % corners.size()] - corners[i];
            lines.emplace_back(corners[i], along);
            const double way = std::atan2(along.y, along.x);
            ways.push_back(way);
            ways.push_back(way > 0.0 ? way - kPi : way + kPi);
        }
    }
    std::sort(ways.begin(), ways.end());
    ways.push_back(ways.front() + 2.0 * kPi);
    std::vector<Vec2> places;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            const double across = lines[i].second.cross(lines[j].second);
            if (across == 0.0) continue;
            const double part = (lines[j].first - lines[i].first).cross(lines[j].second) / across;
            const Vec2 at = lines[i].first + lines[i].second * part;
            for (std::size_t k = 0; k + 1 < ways.size(); ++k) {
                if (ways[k + 1] - ways[k] < 1e-9) continue;
                const double way = 0.5 * (ways[k] + ways[k + 1]);
                places.push_back(at + Vec2(std::cos(way), std::sin(way)) * 1e-4);
            }
        }
    }
    return places;
}

// Corners on a few whole numbers put corners on sides and on one another, sides along sides and
// crossings on samples. A loop that crosses itself goes round a place twice or the wrong way, and
// two that cross share some places and have others each to itself.
TEST(ExactLoopGeometry, PolygonsWithWholeNumberedCorners) {
    std::mt19937 rng(9);
    const auto polygon = [&] {
        std::vector<Vec2> corners(3 + rng() % 4);
        for (std::size_t i = 0; i < corners.size(); ++i) {
            do {
                corners[i] = {static_cast<double>(rng() % 7), static_cast<double>(rng() % 7)};
            } while ((i > 0 && (corners[i] - corners[i - 1]).length() == 0.0) ||
                     (i + 1 == corners.size() && (corners[i] - corners[0]).length() == 0.0));
        }
        return corners;
    };
    const auto areaOf = [](const std::vector<Vec2>& corners) {
        double twice = 0.0;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            twice += corners[i].cross(corners[(i + 1) % corners.size()]);
        }
        return twice;
    };
    // Its corners off by up to half the tolerance, and started from the @p start of them.
    const auto drawn = [&](const std::vector<Vec2>& corners, std::size_t start) {
        const auto off = [&] {
            return (static_cast<double>(rng()) / 4294967296.0 - 0.5) * kTolerance;
        };
        std::vector<Vec2> moved;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const Vec2 by = start == 0 ? Vec2(0.0, 0.0) : Vec2(off(), off());
            moved.push_back(corners[(start + i) % corners.size()] + by);
        }
        Drawing drawing(0.0, {0.0, 0.0}, 0);
        drawing.polygon(moved);
        return drawing;
    };
    const auto check = [&](const std::vector<Vec2>& one, const std::vector<Vec2>& two) {
        std::string trace;
        for (const auto* all : {&one, &two}) {
            for (const Vec2& c : *all) {
                trace += " (" + std::to_string(static_cast<int>(c.x)) + ", " +
                         std::to_string(static_cast<int>(c.y)) + ")";
            }
            trace += ";";
        }
        SCOPED_TRACE(trace);
        bool sound = true;
        for (const auto* all : {&one, &two}) {
            const int way = areaOf(*all) > 0.0 ? 1 : -1;
            const std::vector<Vec2> places = placeInEachPart({*all});
            const bool crosses = std::any_of(places.begin(), places.end(), [&](const Vec2& p) {
                const int turns = turnsRound(*all, p);
                return turns != 0 && turns != way;
            });
            for (std::size_t start = 0; start < 3; ++start) {
                const Drawing drawing = drawn(*all, start);
                expectItself(drawing.loop(), crosses);
            }
            sound = sound && !crosses;
        }
        if (!sound) return false;
        bool both = false, first = false, second = false;
        for (const Vec2& p : placeInEachPart({one, two})) {
            const bool inOne = turnsRound(one, p) != 0;
            const bool inTwo = turnsRound(two, p) != 0;
            both = both || (inOne && inTwo);
            first = first || (inOne && !inTwo);
            second = second || (!inOne && inTwo);
        }
        for (std::size_t start = 0; start < 3; ++start) {
            const Drawing a = drawn(one, start);
            const Drawing b = drawn(two, start);
            expectCross(a.loop(), b.loop(), both && first && second);
        }
        return true;
    };
    // A side along another that crosses at one of its ends, where only that end tells; loops whose
    // sides meet on samples of both; one with a sharp corner midway between two crossings; one
    // that goes round twice; and two that each run back along themselves, so that what is beside
    // them changes where the other is not near.
    const std::vector<Vec2> square = {{0, 0}, {6, 0}, {6, 6}, {0, 6}};
    check({{2, 4}, {4, 2}, {2, 5}, {5, 1}, {0, 6}, {3, 1}}, square);
    check({{6, 6}, {4, 0}, {0, 0}, {2, 5}}, {{3, 3}, {1, 3}, {0, 0}, {0, 3}, {4, 3}, {4, 2}});
    check({{2, 3}, {0, 4}, {0, 2}, {1, 2}, {2, 2}, {0, 3}},
          {{5, 5}, {0, 4}, {0, 3}, {2, 3}, {5, 1}});
    check({{3, 1}, {3, 6}, {0, 0}, {4, 3}, {6, 0}}, square);
    check({{5, 5}, {2, 1}, {5, 1}, {5, 5}, {2, 1}, {5, 1}}, square);
    check({{0, 1}, {2, 0}, {3, 2}, {2, 2}, {4, 2}, {1, 3}},
          {{6, 0}, {0, 1}, {4, 5}, {0, 5}, {1, 5}, {5, 5}});
    check({{2, 2}, {2, 3}, {4, 2}, {0, 4}, {0, 1}, {0, 2}},
          {{1, 3}, {2, 2}, {1, 3}, {3, 5}, {4, 4}, {3, 0}});
    std::vector<Vec2> last = square;
    int pairs = 0;
    for (int k = 0; k < 1500; ++k) {
        const std::vector<Vec2> next = polygon();
        if (areaOf(next) == 0.0) continue;
        if (check(next, last)) ++pairs;
        last = next;
    }
    EXPECT_GT(pairs, 300);
}

}  // namespace
