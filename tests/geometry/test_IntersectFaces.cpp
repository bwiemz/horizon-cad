// Faces as solids have them (exact kernel, stage 4): two cones on one apex, a pipe that ends just
// short of where it crosses another, a window that ends on the contact, a surface with sharp
// creases, a window turns away from its surface's own, two windows of one surface. Each of these
// once came back wrong, or was refused.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "IntersectCases.h"
#include "horizon/math/Mat4.h"

namespace {

using hz::geo::Interval;
using hz::geo::intersect::intersect;
using hz::math::Mat4;
using namespace hz::test;

const Vec3 kX{1, 0, 0};
const Vec3 kY{0, 1, 0};
const Vec3 kZ{0, 0, 1};

double lengthOf(const SurfaceIntersection& r, Contact contact) {
    double sum = 0.0;
    for (const Branch& b : r.branches) {
        if (b.contact == contact) sum += hz::test::lengthOf(b);
    }
    return sum;
}

Face over(Face f, double u0, double u1, double v0, double v1) {
    f.box = {{u0, u1}, {v0, v1}};
    return f;
}

/// The result of the path a caller gets, checked.
SurfaceIntersection found(const Face& a, const Face& b, const ModelTolerance& tol = {}) {
    SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, tol);
    expectSound(r, *a.s, a.box, *b.s, b.box, tol.linear);
    return r;
}

/// A cone whose apex is at @p apex, opening along the unit vector @p axis: v is the height over
/// the circle a unit from the apex.
Face coneFrom(const Vec3& apex, const Vec3& axis, double angle, double v1 = 2.0) {
    return cone(at(apex + axis, axis), std::tan(angle), angle, -1.0, v1);
}

/// A surface of degree 1 round the points @p at, 4 high, its knots at the whole numbers.
Face folded(const std::vector<Vec3>& at) {
    std::vector<std::vector<Vec3>> points;
    std::vector<double> knots{0.0};
    for (std::size_t i = 0; i < at.size(); ++i) {
        points.push_back({at[i] - kZ * 2.0, at[i] + kZ * 2.0});
        knots.push_back(static_cast<double>(i));
    }
    knots.push_back(static_cast<double>(at.size() - 1));
    const std::vector<std::vector<double>> weights(at.size(), {1.0, 1.0});
    return {std::make_shared<NurbsSurface>(points, weights, knots, std::vector<double>{0, 0, 1, 1},
                                           1, 1),
            {{0.0, static_cast<double>(at.size() - 1)}, {0.0, 1.0}}};
}

std::vector<Vec3> ring(int sides, double radius) {
    std::vector<Vec3> out;
    for (int i = 0; i <= sides; ++i) {
        const double a = kTwoPi * (i % sides) / sides + kPi / sides;
        out.push_back(kX * (radius * std::cos(a)) + kY * (radius * std::sin(a)));
    }
    return out;
}

/// Numbers in [from, to), the same with every library.
class Dice {
public:
    explicit Dice(unsigned seed) : bits_(seed) {}
    double operator()(double from, double to) {
        return from + (to - from) * (static_cast<double>(bits_()) / 4294967296.0);
    }
    bool once(double in) { return (*this)(0.0, in) < 1.0; }
    /// A stretch of @p whole: all of it, most of it, some, or a hundredth.
    Interval window(double whole) {
        const double r = (*this)(0.0, 4.0);
        const double width = r < 1.0   ? whole
                             : r < 2.0 ? whole * (*this)(0.95, 1.0)
                             : r < 3.0 ? whole * (*this)(0.05, 0.95)
                                       : whole * (*this)(0.001, 0.02);
        const double from = whole * (*this)(-0.5, 0.5);
        return {from, from + width};
    }

private:
    std::mt19937 bits_;
};

/// A part of a plane: o + u a + v b.
struct Facet {
    Vec3 o, a, b;
    Interval u, v;
};

/// The length two facets, not parallel, have in common.
double shared(const Facet& x, const Facet& y) {
    const Vec3 nx = x.a.cross(x.b);
    const Vec3 ny = y.a.cross(y.b);
    const Vec3 d = nx.cross(ny);
    const double len = d.length();
    const Vec3 t = d / len;
    const Vec3 p = (ny.cross(d) * nx.dot(x.o) + d.cross(nx) * ny.dot(y.o)) / (len * len);
    double lo = -1e9;
    double hi = 1e9;
    for (const Facet* f : {&x, &y}) {
        const Vec3 n = f->a.cross(f->b);
        const Vec3 rates[2] = {f->b.cross(n) / n.dot(n), n.cross(f->a) / n.dot(n)};
        const Interval* ranges[2] = {&f->u, &f->v};
        for (int k = 0; k < 2; ++k) {
            const double at = rates[k].dot(p - f->o);
            const double per = rates[k].dot(t);
            const double e0 = (ranges[k]->min - at) / per;
            const double e1 = (ranges[k]->max - at) / per;
            lo = std::max(lo, std::min(e0, e1));
            hi = std::min(hi, std::max(e0, e1));
        }
    }
    return std::max(hi - lo, 0.0);
}

/// The facets of folded(@p at) in the box of @p f.
std::vector<Facet> facetsOf(const Face& f, const std::vector<Vec3>& at) {
    std::vector<Facet> out;
    const int n = static_cast<int>(at.size()) - 1;
    for (int i = static_cast<int>(std::floor(f.box.u.min)); i < f.box.u.max; ++i) {
        const auto j = static_cast<std::size_t>(((i % n) + n) % n);
        const Interval u{std::max(f.box.u.min - i, 0.0), std::min(f.box.u.max - i, 1.0)};
        if (u.max > u.min)
            out.push_back({at[j] - kZ * 2.0, at[j + 1] - at[j], kZ * 4.0, u, f.box.v});
    }
    return out;
}

}  // namespace

TEST(IntersectFaces, TwoConesOnOneApex) {
    // They share the lines that lie on both, and one apex.
    const Vec3 tilted = Vec3{0.5, 0.2, 1.0} / Vec3{0.5, 0.2, 1.0}.length();
    const Vec3 aside = Vec3{3.0, 0.2, 0.1} / Vec3{3.0, 0.2, 0.1}.length();
    for (const double off : {0.0, 1e-8}) {
        const Face a = coneFrom({}, kZ, 0.5);
        const Face b = coneFrom(kX * off, tilted, 0.5);
        for (const auto& [p, q] : {std::pair{a, b}, std::pair{b, a}, std::pair{a, asNurbs(b)},
                                   std::pair{asNurbs(a), asNurbs(b)}}) {
            const SurfaceIntersection r = found(p, q);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_EQ(r.points[0].contact, Contact::Crossing);
            EXPECT_EQ(r.branches.size(), 2u);
            // Each line runs from the apex to the nearer end circle: 3 / cos 0.5 long on both.
            EXPECT_NEAR(lengthOf(r, Contact::Crossing), 6.0 / std::cos(0.5), 1e-6);
            for (const Branch& x : r.branches) EXPECT_TRUE(x.startPoint == 0 || x.endPoint == 0);
        }
    }
    // Apart but for the apex; one inside the other; and both nappes.
    const SurfaceIntersection apart = found(coneFrom({}, kZ, 0.5), coneFrom({}, aside, 0.5));
    EXPECT_TRUE(apart.problem.empty()) << apart.problem;
    EXPECT_EQ(apart.points.size(), 1u);
    EXPECT_TRUE(apart.branches.empty());
    const SurfaceIntersection inside = found(coneFrom({}, kZ, 1.0), coneFrom({}, tilted, 0.2));
    EXPECT_EQ(inside.points.size(), 1u);
    EXPECT_TRUE(inside.branches.empty());
    Face a = coneFrom({}, kZ, 0.5);
    Face b = coneFrom({}, tilted, 0.5);
    a.box.v.min = b.box.v.min = -4.0;
    const SurfaceIntersection both = found(a, b);
    EXPECT_TRUE(both.problem.empty()) << both.problem;
    EXPECT_EQ(both.points.size(), 1u);
    EXPECT_EQ(both.branches.size(), 4u);
    EXPECT_NEAR(lengthOf(both, Contact::Crossing), 12.0 / std::cos(0.5), 1e-6);
}

TEST(IntersectFaces, APipeThatEndsJustShortOfACrossing) {
    // Two equal pipes cross in two ellipses, which cross each other where the axes' plane is
    // farthest. One pipe that ends within a hair of that has halves of both, each once.
    for (const double degrees : {20.0, 45.0, 60.0, 75.0}) {
        const double a = degrees * kPi / 180.0;
        const Vec3 along{std::sin(a), 0.0, std::cos(a)};
        const Vec3 across{std::cos(a), 0.0, -std::sin(a)};
        const Face one =
            over(cylinder(Frame::fromAxis({}, kZ, kX), 2.0), -kPi / 4, 7 * kPi / 4, -12.0, 12.0);
        const auto until = [&](double end) {
            return over(cylinder(Frame::fromAxis({}, along, across), 2.0), 0.0, kTwoPi, -3.0, end);
        };
        const double want = lengthOf(found(one, until(0.0)), Contact::Crossing);
        for (const double short_ : {1e-6, 1e-5, 1e-4}) {
            SCOPED_TRACE(std::to_string(degrees) + " degrees, short by " + std::to_string(short_));
            const Face two = until(-short_);
            const SurfaceIntersection r = found(one, two);
            if (!r.problem.empty()) continue;  // refused is not wrong
            EXPECT_NEAR(lengthOf(r, Contact::Crossing), want, 0.05);
        }
    }
}

TEST(IntersectFaces, AHalfBallCutByThePlaneOfItsEdge) {
    // The plane through a ball's axis cuts it in the circle its straight edges run along.
    Placing random(3);
    for (const double far : {1.0, 100.0, 10000.0}) {
        for (int i = 0; i < 60; ++i) {
            SCOPED_TRACE(std::to_string(far) + ", case " + std::to_string(i));
            const Frame f = random.frame(far);
            const double from = i % 2 == 0 ? 0.0 : random.unit() * 3.0;
            const Vec3 e = f.x * std::cos(from) + f.y * std::sin(from);
            const Face half = over(sphere(f, 1.0), from, from + kPi, -kPi / 2, kPi / 2);
            const Face cut = plane(Frame::fromAxis(f.origin, e.cross(f.z), e), 3.0);
            const SurfaceIntersection r = found(half, cut);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            EXPECT_NEAR(lengthOf(r, Contact::Crossing), kTwoPi, 1e-3);
        }
    }
}

TEST(IntersectFaces, ATubesOuterHalfCutThroughItsAxis) {
    // The window ends on the tube's top and bottom, where the cut circle's tangent runs along them.
    Placing random(4);
    for (const double far : {1.0, 100.0, 10000.0}) {
        for (int i = 0; i < 60; ++i) {
            SCOPED_TRACE(std::to_string(far) + ", case " + std::to_string(i));
            const Frame f = random.frame(far);
            const Face tube = over(torus(f, 2.0, 0.75), -0.75 * kPi, 0.75 * kPi, -kPi / 2, kPi / 2);
            const Face cut = plane(Frame::fromAxis(f.origin + f.x * 2.0, f.x.cross(f.z), f.x), 3.0);
            const SurfaceIntersection r = found(tube, cut);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            EXPECT_NEAR(lengthOf(r, Contact::Crossing), 0.75 * kPi, 1e-3);
        }
    }
}

TEST(IntersectFaces, BSplineBallsFromAnyAngle) {
    // A B-spline copy's knots are a rounding from the middles of its window as often as on them.
    Placing random(5);
    int refused = 0;
    for (int i = 0; i < 300; ++i) {
        const Frame f = random.frame(1.0);
        const double from = 4.0 * random.unit();
        const Face ball = asNurbs(over(sphere(f, 1.0), from, from + kTwoPi, -kPi / 2, kPi / 2));
        const Vec3 n = random.frame(1.0).z;
        const Vec3 off = random.frame(0.4).origin;
        const SurfaceIntersection r = intersect(plane(at(f.origin + off, n), 3.0).s,
                                                {{-3.0, 3.0}, {-3.0, 3.0}}, ball.s, ball.box, {});
        if (!r.problem.empty()) {
            ++refused;
            continue;
        }
        const double d = off.dot(n);
        EXPECT_NEAR(lengthOf(r, Contact::Crossing), kTwoPi * std::sqrt(1.0 - d * d), 1e-3);
    }
    EXPECT_EQ(refused, 0);
}

TEST(IntersectFaces, AWindowARoundingPastAKnot) {
    const Frame f = at({0.3, -0.2, 0.1}, {0.2, 0.5, 1.0});
    const Face whole = asNurbs(sphere(f, 1.0));
    const Face cut = plane(at(f.origin + Vec3{0.1, 0.2, 0.3}, {0.4, -0.3, 1.0}), 3.0);
    const Face typed = sphere(f, 1.0);
    for (const double knot : {kPi / 2, kPi}) {
        for (const double off : {0.0, 1e-16, 4e-16, 1e-14, 1e-12, 1e-9, -4e-16, -1e-14, -1e-13,
                                 -4e-13, -1e-12, -1e-9}) {
            SCOPED_TRACE(std::to_string(knot) + " and " + std::to_string(off * 1e16) + "e-16");
            const double from = knot + off;
            const SurfaceIntersection want =
                found(cut, over(typed, from, knot + kPi, -kPi / 2, kPi / 2));
            const SurfaceIntersection r =
                found(cut, over(whole, from, knot + kPi, -kPi / 2, kPi / 2));
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            EXPECT_NEAR(lengthOf(r, Contact::Crossing), lengthOf(want, Contact::Crossing), 1e-6);
        }
    }
}

TEST(IntersectFaces, ABranchTurnsACornerOfItsSurface) {
    // A sheet folded along a line by any angle, and a square tube held as one surface: the branch
    // is parted at the fold and goes on.
    const Face cut = plane(at(kZ * 0.1, {0.2, 0.3, 1.0}), 6.0);
    for (const double degrees : {5.0, 28.0, 30.0, 40.0, 60.0, 90.0, 120.0}) {
        SCOPED_TRACE(degrees);
        const double a = degrees * kPi / 180.0;
        const Face sheet =
            folded({kX * -2.0, {}, kX * (2.0 * std::cos(a)) + kY * (2.0 * std::sin(a))});
        const SurfaceIntersection r = found(sheet, cut);
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        EXPECT_EQ(r.branches.size(), 2u);
    }
    for (const int sides : {3, 4, 5, 6}) {
        SCOPED_TRACE(std::to_string(sides) + " sides");
        for (const double from : {0.0, 0.3}) {
            Face tube = folded(ring(sides, 1.0));
            tube.box.u = {from, from + sides};
            const SurfaceIntersection r = found(tube, cut);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            EXPECT_EQ(r.branches.size(), static_cast<std::size_t>(sides) + (from > 0.0 ? 1 : 0));
        }
    }
}

TEST(IntersectFaces, ALoopRoundAFoldBesideALongBranch) {
    // A ridge and, farther on, a slope, in a valley across them: the valley's sides cut the ridge
    // off in a loop of four, with the long branch up the slope in line with two of them.
    for (const double height : {0.02, 0.05, 0.1, 0.4}) {
        for (const double steep : {0.3, 1.0}) {
            for (const double bottom : {-0.2, 0.0, 0.15}) {
                SCOPED_TRACE(std::to_string(height) + ", " + std::to_string(steep) + ", " +
                             std::to_string(bottom));
                // folded() runs along z: the ridge's lines along y, the valley's along x.
                Face ridge = folded({{-1, height, 0},
                                     {0, -height, 0},
                                     {1, height, 0},
                                     {1.5, height, 0},
                                     {2.5, -1, 0}});
                ridge.s = ridge.s->transformed(Mat4::rotationX(-0.5 * kPi));
                Face valley = folded({{-steep, -2, 0}, {0, 0, 0}, {-steep, 2, 0}});
                valley.s = valley.s->transformed(Mat4::translation({0, bottom, 0}) *
                                                 Mat4::rotationY(0.5 * kPi));
                for (const auto& [p, q] : {std::pair{ridge, valley}, std::pair{valley, ridge}}) {
                    const SurfaceIntersection r = found(p, q);
                    EXPECT_TRUE(r.problem.empty()) << r.problem;
                    EXPECT_EQ(r.branches.size(), 6u);
                }
            }
        }
    }
}

TEST(IntersectFaces, FoldedTubesFacetByFacet) {
    // Tubes of any few sides in any window, through a plane and through one another: every side's
    // part, against the facets cut by hand, and a branch to each.
    Dice dice(5);
    const auto tubeOf = [&](std::vector<Vec3>& points) {
        const int sides = static_cast<int>(dice(3.0, 9.0));
        points.clear();
        for (int i = 0; i < sides; ++i) {
            const double a = kTwoPi * (i + dice(0.0, 0.7)) / sides;
            points.push_back(kX * std::cos(a) + kY * (0.8 * std::sin(a)));
        }
        points.push_back(points.front());
        Face f = folded(points);
        // From a corner or between two, all the way round or not.
        const double from = dice.once(2.0) ? std::floor(dice(0.0, sides)) : dice(0.0, sides);
        f.box.u = {from, from + (dice.once(2.0) ? sides : dice(0.3, 1.0) * sides)};
        return f;
    };
    for (int i = 0; i < 60; ++i) {
        SCOPED_TRACE(i);
        std::vector<Vec3> ours;
        std::vector<Vec3> theirs;
        const Face tube = tubeOf(ours);
        const Vec3 through = kZ * dice(-0.2, 0.2);
        const Vec3 square{dice(-0.6, 0.6), dice(-0.6, 0.6), 1.0};
        Face other = plane(at(through, square), 6.0);
        std::vector<Facet> cut;
        if (i % 2 == 0) {
            const Frame& f = static_cast<const Plane&>(*other.s).frame();
            cut = {{f.origin, f.x, f.y, other.box.u, other.box.v}};
        } else {
            // Lying across it.
            other = tubeOf(theirs);
            cut = facetsOf(other, theirs);
            Mat4 turn = Mat4::rotationX(dice(0.8, 1.6));
            turn = Mat4::translation({dice(-0.3, 0.3), dice(-0.3, 0.3), dice(-0.3, 0.3)}) * turn;
            other.s = other.s->transformed(turn);
            for (Facet& x : cut) {
                const Vec3 o = turn.transformPoint(x.o);
                x = {o, turn.transformPoint(x.o + x.a) - o, turn.transformPoint(x.o + x.b) - o, x.u,
                     x.v};
            }
        }
        double want = 0.0;
        std::size_t parts = 0;
        for (const Facet& x : facetsOf(tube, ours)) {
            for (const Facet& y : cut) {
                const double length = shared(x, y);
                want += length;
                parts += length > 1e-6 ? 1 : 0;
            }
        }
        for (const auto& [p, q] : {std::pair{tube, other}, std::pair{other, tube}}) {
            const SurfaceIntersection r = intersect(p.s, p.box, q.s, q.box, ModelTolerance{});
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            EXPECT_EQ(r.branches.size(), parts);
            EXPECT_NEAR(lengthOf(r, Contact::Crossing), want, 1e-6);
        }
    }
}

TEST(IntersectFaces, AWindowTurnsAwayFromItsSurfaces) {
    // A surface that closes may be asked for from anywhere: every turn is the first.
    const Face cut = plane(at(kZ * 0.1, {0.2, 0.3, 1.0}), 6.0);
    double want = 0.0;
    for (const int turn : {0, 1, 2, 3, 5, -3, -4, 40}) {
        SCOPED_TRACE(turn);
        Face tube = folded(ring(16, 1.0));
        tube.box.u = {0.3 + 16.0 * turn, 15.1 + 16.0 * turn};
        const SurfaceIntersection r = found(tube, cut);
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        EXPECT_EQ(r.branches.size(), 16u);
        const double length = lengthOf(r, Contact::Crossing);
        if (turn == 0) want = length;
        EXPECT_NEAR(length, want, 1e-9);
    }
}

TEST(IntersectFaces, NearlyOneSurfaceIsNotNothing) {
    // Two cones a tolerance apart over part of their boxes: what they share is bounded by a curve,
    // which is said, by either path.
    const ModelTolerance tol;
    const Face a = cone(Frame::fromAxis({}, kZ, kX), 1.0, 0.3, 0.0, 1.0);
    const Face b = cone(Frame::fromAxis(kX * 0.04e-7, kZ, kX), 1.0 + 1.03e-7, 0.3, 0.0, 1.0);
    for (const bool closed : {true, false}) {
        Options o;
        o.closedForms = closed;
        const SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, tol, o);
        EXPECT_FALSE(r.problem.empty() && r.branches.empty() && r.overlaps.empty());
        EXPECT_NE(r.problem.find("bounded by a curve"), std::string::npos) << r.problem;
    }
}

TEST(IntersectFaces, EveryRegionSharedIsItsOwn) {
    // Two windows of one pipe that share a wide strip and a narrow one: both, and neither runs
    // over what is between.
    const Face pipe = cylinder(Frame::fromAxis({}, kZ, kX), 1.0);
    const Face a = over(pipe, 0.0, 1.9 * kPi, 0.0, 1.0);
    for (const double past : {0.1, 0.02, 0.005, 0.0001}) {
        for (const Face& b : {over(pipe, 1.5 * kPi, (2.0 + past) * kPi, 0.0, 1.0),
                              over(pipe, 1.5 * kPi, (2.0 + past) * kPi, 0.2, 0.7)}) {
            SCOPED_TRACE(past);
            for (const auto& [p, q] :
                 {std::pair{a, b}, std::pair{b, a}, std::pair{asNurbs(a), b}}) {
                for (const SurfaceIntersection& r : {found(p, q), run(p, q)}) {
                    EXPECT_TRUE(r.problem.empty()) << r.problem;
                    ASSERT_EQ(r.overlaps.size(), 2u);
                    // On the typed one, whose u is the angle.
                    std::vector<double> widths;
                    for (const auto& o : r.overlaps) {
                        const auto& on = q.s == pipe.s ? o.onB : o.onA;
                        widths.push_back(on.u.max - on.u.min);
                    }
                    std::sort(widths.begin(), widths.end());
                    EXPECT_NEAR(widths[0], past * kPi, 1e-6);
                    EXPECT_NEAR(widths[1], 0.4 * kPi, 1e-6);
                }
            }
        }
    }
}

TEST(IntersectFaces, TwoWindowsOfATorusShareWhatTheirIntervalsDo) {
    // Whole turns, near whole ones and slivers, from anywhere: the area shared, by both paths.
    Dice dice(3);
    const Frame f = at({0.1, 0.2, 0.3}, {0.2, -0.4, 1.0});
    const auto common = [](const Interval& x, const Interval& y) {
        double sum = 0.0;
        for (int turn = -2; turn <= 2; ++turn) {
            sum += std::max(0.0, std::min(x.max, y.max + turn * kTwoPi) -
                                     std::max(x.min, y.min + turn * kTwoPi));
        }
        return sum;
    };
    for (int i = 0; i < 400; ++i) {
        SCOPED_TRACE(i);
        Face a = torus(f, 3.0, 1.0);
        Face b = a;
        a.box = {dice.window(kTwoPi), dice.window(kTwoPi)};
        b.box = {dice.window(kTwoPi), dice.window(kTwoPi)};
        const double want = common(a.box.u, b.box.u) * common(a.box.v, b.box.v);
        const SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, ModelTolerance{});
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        double onA = 0.0;
        double onB = 0.0;
        for (const auto& o : r.overlaps) {
            onA += (o.onA.u.max - o.onA.u.min) * (o.onA.v.max - o.onA.v.min);
            onB += (o.onB.u.max - o.onB.u.min) * (o.onB.v.max - o.onB.v.min);
        }
        EXPECT_NEAR(onA, want, 1e-6);
        EXPECT_NEAR(onB, want, 1e-6);
    }
}

TEST(IntersectFaces, ASliverOfABSplineSharesWhatItHoldsOfACylinder) {
    // A strip a few thousandths high, as a B-spline that ends at its edges, and a window on the
    // same cylinder that reaches past them.
    Dice dice(11);
    const Frame f = at({0.1, 0.2, 0.3}, {0.2, -0.4, 1.0});
    for (int i = 0; i < 8; ++i) {
        SCOPED_TRACE(i);
        Face typed = cylinder(f, 1.0, 5.0);
        Face strip = typed;
        // The first is a window all but none of the strip's pieces lie wholly in.
        const Interval turn = i == 0 ? Interval{0.0, kTwoPi} : dice.window(kTwoPi);
        const double low = i == 0 ? 2.295274 : dice(0.5, 3.0);
        const double high = low + (i == 0 ? 0.004026 : dice(0.001, 0.012));
        strip.box = {turn, {low, high}};
        strip.s = strip.s->toNurbs(turn.min, turn.max, low, high);
        typed.box.u = i == 0 ? Interval{0.0, 0.08119} : dice.window(kTwoPi);
        typed.box.v = {low - dice(0.1, 2.0), high + dice(0.1, 2.0)};
        double want = 0.0;
        for (int k = -2; k <= 2; ++k) {
            want += std::max(0.0, std::min(turn.max, typed.box.u.max + k * kTwoPi) -
                                      std::max(turn.min, typed.box.u.min + k * kTwoPi));
        }
        want *= high - low;
        for (const bool swapped : {false, true}) {
            const Face& a = swapped ? typed : strip;
            const Face& b = swapped ? strip : typed;
            const SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, ModelTolerance{});
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            double area = 0.0;
            for (const auto& o : r.overlaps) {
                const auto& on = swapped ? o.onA : o.onB;
                area += (on.u.max - on.u.min) * (on.v.max - on.v.min);
            }
            EXPECT_NEAR(area, want, 1e-6);
        }
    }
}

TEST(IntersectFaces, AThinStripAcrossAPlaneIsOneRegion) {
    // Wherever it lies and however thin.
    const Face floor = plane(Frame::fromAxis({}, kZ, kX), 10.0);
    for (const double degrees : {0.0, 10.0, 45.0, 80.0}) {
        for (const double half : {1.0, 0.2, 0.01}) {
            SCOPED_TRACE(std::to_string(degrees) + " degrees, " + std::to_string(half));
            const double a = degrees * kPi / 180.0;
            const Vec3 x{std::cos(a), std::sin(a), 0.0};
            const Face strip =
                over(plane(Frame::fromAxis({0.3, 0.1, 0.0}, kZ, x)), -7.0, 7.0, -half, half);
            for (const auto& [p, q] : {std::pair{floor, strip}, std::pair{strip, floor}}) {
                for (const SurfaceIntersection& r : {found(p, q), run(p, q)}) {
                    EXPECT_TRUE(r.problem.empty()) << r.problem;
                    ASSERT_EQ(r.overlaps.size(), 1u);
                    const auto& on = p.s == strip.s ? r.overlaps[0].onA : r.overlaps[0].onB;
                    EXPECT_NEAR(on.u.min, -7.0, 1e-6);
                    EXPECT_NEAR(on.u.max, 7.0, 1e-6);
                    EXPECT_NEAR(on.v.min, -half, 1e-6);
                    EXPECT_NEAR(on.v.max, half, 1e-6);
                }
            }
        }
    }
}

TEST(IntersectFaces, AContactOnTheEdgeOfAWindow) {
    // A bent tube rests on a rod, and the rod's window starts at the contact, or holds it, or ends
    // there: the point is in it each time.
    const Face tube = over(torus(Frame::fromAxis({}, kZ, kX), 2.0, 0.75), 0.0, kTwoPi, -2.0, 1.5);
    const Face rod = cylinder(Frame::fromAxis({0.0, 2.0, -1.0}, kX, kY), 0.25);
    for (const double from : {0.0, -0.5, -1.0}) {
        SCOPED_TRACE(from);
        const Face part = over(rod, kPi / 2 + from, kPi / 2 + from + 1.0, -1.0, 1.0);
        for (const auto& [p, q] : {std::pair{tube, part}, std::pair{part, tube}}) {
            const SurfaceIntersection r = found(p, q);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_EQ(r.points[0].contact, Contact::Touching);
            EXPECT_LE((r.points[0].point - Vec3{0.0, 2.0, -0.75}).length(), 0.02);
        }
    }
}

TEST(IntersectFaces, AShortTouchingArcInAWindowsCorner) {
    // A ball that fits in a ring touches it along the tube's circle, of which the windows leave a
    // short arc: the closed form gives it, and so does the general path.
    const Face ring =
        over(torus(Frame::fromAxis({}, kZ, kX), 2.0, 0.5), -kPi / 4, kPi / 2, 0.0, kTwoPi);
    const double t = kPi * 105.0 / 180.0;
    Frame f;
    f.x = {std::cos(t), 0.0, std::sin(t)};
    f.y = kY;
    f.z = {-std::sin(t), 0.0, std::cos(t)};
    const Face ball = over(sphere(f, 1.5), -kPi / 4, 7 * kPi / 4, -kPi / 4, kPi / 3);
    const SurfaceIntersection want = found(ring, ball);
    ASSERT_TRUE(want.problem.empty()) << want.problem;
    ASSERT_GT(lengthOf(want, Contact::Touching), 0.0);
    for (const auto& [p, q] :
         {std::pair{ring, ball}, std::pair{asNurbs(ring), ball}, std::pair{ring, asNurbs(ball)}}) {
        const SurfaceIntersection r = run(p, q);
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        EXPECT_NEAR(lengthOf(r, Contact::Touching), lengthOf(want, Contact::Touching), 1e-3);
    }
}

TEST(IntersectFaces, ATouchingLineInAnyWindow) {
    // A ball in a ring and a pipe on a pipe, over windows that leave what they like of the line
    // they touch along: the closed form's length, by the general path.
    Dice dice(7);
    int some = 0;
    for (int i = 0; i < 120; ++i) {
        SCOPED_TRACE(i);
        const Vec3 axis{dice(-1.0, 1.0), dice(-1.0, 1.0), 0.7};
        const Frame f = at({0.4, 0.2, -0.1}, axis);
        const double r = dice(0.3, 1.2);
        Face a = torus(f, 2.0, r);
        Face b = sphere(at(f.origin, {dice(-1.0, 1.0), dice(-1.0, 1.0), 0.6}), 2.0 - r);
        if (i % 2 != 0) {
            a = cylinder(f, r);
            b = cylinder(Frame::fromAxis(f.origin + f.x * (r + 0.5), f.z, f.y), 0.5);
        }
        a.box = {dice.window(kTwoPi),
                 i % 2 != 0 ? Interval{-1.0, dice(-0.9, 1.0)} : dice.window(kTwoPi)};
        const double low = dice(-1.5, 1.0);
        b.box = {dice.window(kTwoPi), {low, std::min(low + dice(0.05, 2.0), 1.5)}};
        const SurfaceIntersection want = intersect(a.s, a.box, b.s, b.box, ModelTolerance{});
        const SurfaceIntersection got = run(a, b);
        EXPECT_TRUE(want.problem.empty()) << want.problem;
        EXPECT_TRUE(got.problem.empty()) << got.problem;
        const double length = lengthOf(want, Contact::Touching);
        EXPECT_NEAR(lengthOf(got, Contact::Touching), length, 1e-4 * (1.0 + length));
        some += length > 0.0 ? 1 : 0;
    }
    EXPECT_GT(some, 20);
}

TEST(IntersectFaces, EveryBranchNamesThePointItLeaves) {
    // Two rings side by side cross in curves that cross each other, at a point on one's seam.
    const Face a =
        over(torus(Frame::fromAxis({}, kZ, kX), 2.0, 0.75), 0.75 * kPi, 2.75 * kPi, 0.0, kTwoPi);
    for (const double seam : {-kPi, 0.0, 1.0}) {
        SCOPED_TRACE(seam);
        const Face b = over(torus(Frame::fromAxis(kX * 1.5, kZ, kX), 2.0, 0.75), seam,
                            seam + kTwoPi, 0.0, kTwoPi);
        for (const auto& [p, q] : {std::pair{a, b}, std::pair{b, a}}) {
            const SurfaceIntersection r = found(p, q);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            ASSERT_FALSE(r.points.empty());
            for (std::size_t i = 0; i < r.points.size(); ++i) {
                int ends = 0;
                int named = 0;
                for (const Branch& x : r.branches) {
                    for (const bool start : {true, false}) {
                        const Vec3 at = x.curve->evaluate(start ? x.t0 : x.t1);
                        if ((at - r.points[i].point).length() > 1e-6) continue;
                        ++ends;
                        named += (start ? x.startPoint : x.endPoint) == static_cast<int>(i) ? 1 : 0;
                    }
                }
                EXPECT_EQ(ends, 4);
                EXPECT_EQ(named, ends);
            }
        }
    }
}
