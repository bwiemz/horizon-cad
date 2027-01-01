#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Arc2D.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

using namespace hz::geo;
namespace math = hz::math;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
/// A length that stands for the model's size in the relative bounds.
constexpr double kSize = 10.0;

Frame tilted() {
    return Frame::fromAxis({1.0, -2.0, 0.5}, {0.3, -0.5, 1.0}, {1.0, 0.2, 0.0});
}

/// The pcurve lands on the curve: its ends map onto C(t0) and C(t1), every point of it
/// stays on the curve, and its own deviation is as small as a closed form's.
void expectFollows(const Surface& s, const Curve3& c, double t0, double t1, const Pcurve& pc,
                   double bound) {
    ASSERT_TRUE(pc.problem.empty()) << pc.problem;
    ASSERT_NE(pc.curve, nullptr);
    EXPECT_LE(pc.deviation, bound);
    const math::Vec2 a = pc.curve->evaluate(pc.start);
    const math::Vec2 b = pc.curve->evaluate(pc.end);
    EXPECT_LE((s.evaluate(a.x, a.y) - c.evaluate(t0)).length(), bound);
    EXPECT_LE((s.evaluate(b.x, b.y) - c.evaluate(t1)).length(), bound);
    for (int k = 0; k <= 40; ++k) {
        const double f = k / 40.0;
        const math::Vec2 uv = pc.curve->evaluate(pc.start + f * (pc.end - pc.start));
        const math::Vec3 p = s.evaluate(uv.x, uv.y);
        const math::Vec3 q = c.evaluate(c.closestParameter(p));
        EXPECT_LE((p - q).length(), bound);
    }
}

template <class T>
const T* as(const Pcurve& pc) {
    return dynamic_cast<const T*>(pc.curve.get());
}

/// The distance from @p p to the curve, found independently of the code under test: the nearest
/// of a dense table of the curve's points, polished by Newton's method.
class DenseCurve {
public:
    explicit DenseCurve(const Curve3& c, int count = 600) : c_(c) {
        const Interval r = c.range();
        lo_ = r.min;
        hi_ = r.max;
        for (int i = 0; i <= count; ++i) {
            ts_.push_back(lo_ + (hi_ - lo_) * i / count);
            pts_.push_back(c.evaluate(ts_.back()));
        }
    }
    double distance(const math::Vec3& p) const {
        size_t best = 0;
        for (size_t i = 1; i < pts_.size(); ++i) {
            if ((pts_[i] - p).lengthSquared() < (pts_[best] - p).lengthSquared()) best = i;
        }
        double t = ts_[best];
        for (int it = 0; it < 40; ++it) {
            const CurveDerivatives d = c_.derivatives(t);
            const double denom = d.d1.dot(d.d1) + (d.point - p).dot(d.d2);
            if (!(denom > 0.0)) break;
            const double next = std::clamp(t - (d.point - p).dot(d.d1) / denom, lo_, hi_);
            const bool done = std::abs(next - t) <= 1e-13 * (hi_ - lo_);
            t = next;
            if (done) break;
        }
        return std::min((c_.evaluate(t) - p).length(), (pts_[best] - p).length());
    }

private:
    const Curve3& c_;
    double lo_ = 0.0;
    double hi_ = 0.0;
    std::vector<double> ts_;
    std::vector<math::Vec3> pts_;
};

/// The largest distance from the pcurve's image (8000 points of it) to the curve.
double denseDeviation(const Surface& s, const Curve3& c, const Pcurve& pc) {
    const DenseCurve table(c);
    double worst = 0.0;
    constexpr int kN = 8000;
    for (int k = 0; k <= kN; ++k) {
        const math::Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / kN);
        worst = std::max(worst, table.distance(s.evaluate(uv.x, uv.y)));
    }
    return worst;
}

/// The largest distance from the pcurve's image (8000 points of it) to the curve, by the curve's
/// own closestParameter: for a circle, exact across its seam, where denseDeviation's search,
/// held to the curve's range, stops short.
double closestDeviation(const Surface& s, const Curve3& c, const Pcurve& pc) {
    double worst = 0.0;
    constexpr int kN = 8000;
    for (int k = 0; k <= kN; ++k) {
        const math::Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / kN);
        const math::Vec3 p = s.evaluate(uv.x, uv.y);
        worst = std::max(worst, (c.evaluate(c.closestParameter(p)) - p).length());
    }
    return worst;
}

/// v stays inside the surface's v range all along the pcurve.
void expectVInRange(const Surface& s, const Pcurve& pc) {
    const Interval r = s.vRange();
    for (int k = 0; k <= 50; ++k) {
        const double v = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / 50.0).y;
        EXPECT_GE(v, r.min - 1e-12);
        EXPECT_LE(v, r.max + 1e-12);
    }
}

Frame leftHanded(Frame f) {
    f.y = -f.y;
    return f;
}

}  // namespace

TEST(Pcurve, EachClosedFormIsExact) {
    const double bound = 1e-12 * kSize;
    const double tol = 1e-6;
    const Frame f = tilted();

    {  // A line on a plane, of scale 1.5.
        const Plane s(f, 1.5);
        const math::Vec3 a = s.evaluate(0.5, -1.0);
        const math::Vec3 b = s.evaluate(3.0, 2.0);
        const LineCurve c(a, b - a, 1.0);
        const double len = (b - a).length();
        const Pcurve pc = pcurveOn(s, c, 0.0, len, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 0.0, len, pc, bound);
    }
    for (const double dir : {1.0, -1.0}) {  // A circle on a plane, either way round.
        const Plane s(f, 1.5);
        const CircleCurve c(Frame::fromAxis(s.evaluate(1.0, 2.0), f.z * dir, {0.3, 1.0, 0.1}), 3.0);
        const Pcurve pc = pcurveOn(s, c, 0.4, 5.0, tol);
        EXPECT_NE(as<Circle2D>(pc), nullptr);
        expectFollows(s, c, 0.4, 5.0, pc, bound);
    }
    {  // An ellipse on a plane.
        const Plane s(f, 1.5);
        const EllipseCurve c(Frame::fromAxis(s.evaluate(1.0, 2.0), -f.z, {0.3, 1.0, 0.1}), 4.0,
                             2.0);
        const Pcurve pc = pcurveOn(s, c, 0.4, 5.5, tol);
        EXPECT_NE(as<Nurbs2D>(pc), nullptr);
        expectFollows(s, c, 0.4, 5.5, pc, bound);
    }
    {  // A generator of a cylinder, with an axial scale.
        const Cylinder s(f, 2.0, 1.5);
        const math::Vec3 a = s.evaluate(0.7, -1.0);
        const math::Vec3 b = s.evaluate(0.7, 2.0);
        const LineCurve c(a, b - a, 1.0);
        const double len = (b - a).length();
        const Pcurve pc = pcurveOn(s, c, 0.0, len, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 0.0, len, pc, bound);
    }
    for (const double dir : {1.0, -1.0}) {  // A parallel of a cylinder.
        const Cylinder s(f, 2.0, 1.5);
        const CircleCurve c(Frame::fromAxis(f.origin + f.z * 1.5, f.z * dir, {0.2, 1.0, 0.0}), 2.0);
        const Pcurve pc = pcurveOn(s, c, 0.3, 4.0, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 0.3, 4.0, pc, bound);
    }
    {  // A generator of a cone.
        const Cone s(f, 2.0, 0.4, 1.0);
        const math::Vec3 a = s.evaluate(2.0, 0.0);
        const math::Vec3 b = s.evaluate(2.0, 3.0);
        const LineCurve c(a, b - a, 1.0);
        const double len = (b - a).length();
        const Pcurve pc = pcurveOn(s, c, 0.0, len, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 0.0, len, pc, bound);
    }
    {  // A parallel of a cone, at v = 1.5.
        const Cone s(f, 2.0, 0.4, 1.0);
        const CircleCurve c(Frame::fromAxis(f.origin + f.z * 1.5, f.z, {1.0, 0.0, 0.3}),
                            2.0 + 1.5 * std::tan(0.4));
        const Pcurve pc = pcurveOn(s, c, 0.0, 6.0, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 0.0, 6.0, pc, bound);
    }
    {  // A parallel of a sphere.
        const Sphere s(f, 3.0);
        const CircleCurve c(
            Frame::fromAxis(f.origin + f.z * (3.0 * std::sin(0.5)), -f.z, {0.0, 1.0, 0.3}),
            3.0 * std::cos(0.5));
        const Pcurve pc = pcurveOn(s, c, 1.0, 4.0, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 1.0, 4.0, pc, bound);
    }
    for (const double t0 : {0.4, kPi / 2.0}) {  // A meridian of a sphere: over the pole, and
                                                // leaving the south pole (in range).
        const Sphere s(f, 3.0);
        const double u0 = 0.7;
        const math::Vec3 e1 = f.x * std::cos(u0) + f.y * std::sin(u0);
        const CircleCurve c(Frame::fromAxis(f.origin, f.z.cross(e1), e1), 3.0);
        const Pcurve pc = pcurveOn(s, c, t0, t0 + 2.0, tol);
        const Line2D* line = as<Line2D>(pc);
        ASSERT_NE(line, nullptr);
        EXPECT_NEAR(line->start().x, line->end().x, 1e-13);
        expectFollows(s, c, t0, t0 + 2.0, pc, bound);
        if (t0 > 1.0) expectVInRange(s, pc);
    }
    {  // A parallel of a torus.
        const Torus s(f, 4.0, 1.5);
        const CircleCurve c(Frame::fromAxis(f.origin + f.z * (1.5 * std::sin(1.0)), f.z, {1, 0, 0}),
                            4.0 + 1.5 * std::cos(1.0));
        const Pcurve pc = pcurveOn(s, c, 0.5, 3.0, tol);
        EXPECT_NE(as<Line2D>(pc), nullptr);
        expectFollows(s, c, 0.5, 3.0, pc, bound);
    }
    {  // A meridian of a torus.
        const Torus s(f, 4.0, 1.5);
        const double u0 = 2.0;
        const math::Vec3 e1 = f.x * std::cos(u0) + f.y * std::sin(u0);
        const CircleCurve c(Frame::fromAxis(f.origin + e1 * 4.0, f.z.cross(e1), e1), 1.5);
        const Pcurve pc = pcurveOn(s, c, 0.2, 5.0, tol);
        const Line2D* line = as<Line2D>(pc);
        ASSERT_NE(line, nullptr);
        EXPECT_NEAR(line->start().x, line->end().x, 1e-13);
        expectFollows(s, c, 0.2, 5.0, pc, bound);
    }
}

TEST(Pcurve, ARimAcrossTheSeamIsContinuous) {
    const Cylinder s(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0);
    const CircleCurve c(Frame::fromAxis({0, 0, 3}, {0, 0, 1}), 2.0);
    const Pcurve pc = pcurveOn(s, c, 3.0 * kPi / 2.0, 5.0 * kPi / 2.0, 1e-6);
    expectFollows(s, c, 3.0 * kPi / 2.0, 5.0 * kPi / 2.0, pc, 1e-11);
    double prev = pc.curve->evaluate(pc.start).x;
    EXPECT_NEAR(prev, 3.0 * kPi / 2.0, 1e-12);
    for (int k = 1; k <= 100; ++k) {
        const double u = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / 100.0).x;
        EXPECT_NEAR(u - prev, kPi / 100.0, 1e-12);
        prev = u;
    }
    EXPECT_NEAR(prev, 5.0 * kPi / 2.0, 1e-12);
}

TEST(Pcurve, ASeamGeneratorSitsAtTheWindowOfItsStartPoint) {
    // The window is the start point's inverted u, wrapped into [0, 2 pi): a generator on the
    // seam is at u = 0, or at 2 pi where the start point inverts there.
    const Cylinder s(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0);
    const LineCurve c({2.0, 0.0, 0.0}, {0, 0, 1}, 1.0);
    const Pcurve pc = pcurveOn(s, c, 0.0, 5.0, 1e-6);
    const Line2D* line = as<Line2D>(pc);
    ASSERT_NE(line, nullptr);
    const double u = line->start().x;
    EXPECT_EQ(u, s.invert(c.evaluate(0.0)).x);
    EXPECT_TRUE(std::abs(u) < 1e-12 || std::abs(u - kTwoPi) < 1e-9) << u;
    EXPECT_EQ(line->end().x, u);
    expectFollows(s, c, 0.0, 5.0, pc, 1e-11);
}

namespace {

/// A bi-quadratic patch, gently curved.
NurbsSurface makePatch() {
    const double z[3][3] = {{0.0, 0.3, 0.1}, {0.2, 0.8, 0.2}, {0.0, 0.4, 0.3}};
    std::vector<std::vector<math::Vec3>> pts(3);
    std::vector<std::vector<double>> w(3, std::vector<double>(3, 1.0));
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            pts[static_cast<size_t>(i)].emplace_back(2.0 * i, 2.0 * j, z[i][j]);
        }
    }
    const std::vector<double> k = {0, 0, 0, 1, 1, 1};
    return NurbsSurface(pts, w, k, k, 2, 2);
}

math::Vec2 curvedUV(double l) {
    return {0.15 + 0.6 * l + 0.15 * l * l, 0.2 + 0.3 * l + 0.3 * l * l};
}

/// The degree-8 Bezier that the patch's image of curvedUV is, exactly, found by interpolating
/// it at nine parameters.
std::vector<math::Vec3> imageControlPoints(const NurbsSurface& s) {
    constexpr int kN = 9;
    auto bern = [](int i, double l) {
        double c = 1.0;
        for (int k = 0; k < i; ++k) c = c * (kN - 1 - k) / (k + 1);
        return c * std::pow(l, i) * std::pow(1.0 - l, kN - 1 - i);
    };
    std::array<std::array<double, kN + 3>, kN> m{};
    for (int r = 0; r < kN; ++r) {
        const double l = r / double(kN - 1);
        for (int i = 0; i < kN; ++i) m[r][i] = bern(i, l);
        const math::Vec2 uv = curvedUV(l);
        const math::Vec3 p = s.evaluate(uv.x, uv.y);
        m[r][kN] = p.x;
        m[r][kN + 1] = p.y;
        m[r][kN + 2] = p.z;
    }
    for (int c = 0; c < kN; ++c) {
        int piv = c;
        for (int r = c + 1; r < kN; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[piv][c])) piv = r;
        }
        std::swap(m[c], m[piv]);
        for (int r = 0; r < kN; ++r) {
            if (r == c) continue;
            const double f = m[r][c] / m[c][c];
            for (int k = c; k < kN + 3; ++k) m[r][k] -= f * m[c][k];
        }
    }
    std::vector<math::Vec3> out;
    for (int r = 0; r < kN; ++r) {
        out.emplace_back(m[r][kN] / m[r][r], m[r][kN + 1] / m[r][r], m[r][kN + 2] / m[r][r]);
    }
    return out;
}

NurbsCurve bezier(const std::vector<math::Vec3>& pts) {
    std::vector<double> knots(9, 0.0);
    knots.insert(knots.end(), 9, 1.0);
    return NurbsCurve(pts, std::vector<double>(pts.size(), 1.0), knots, 8);
}

}  // namespace

TEST(Pcurve, ASplineOnASplineIsWithinTolerance) {
    const NurbsSurface s = makePatch();
    const NurbsCurve c = bezier(imageControlPoints(s));
    const double tol = 1e-6;
    for (const double t0 : {0.0, 1.0}) {
        const double t1 = 1.0 - t0;
        const Pcurve pc = pcurveOn(s, c, t0, t1, tol);
        EXPECT_NE(as<Nurbs2D>(pc), nullptr);
        EXPECT_LE(pc.deviation, tol);
        expectFollows(s, c, t0, t1, pc, tol);
        EXPECT_LE(denseDeviation(s, c, pc), tol);
        const math::Vec2 a = pc.curve->evaluate(pc.start);
        const math::Vec2 want = curvedUV(t0);
        EXPECT_NEAR(a.x, want.x, 1e-5);
        EXPECT_NEAR(a.y, want.y, 1e-5);
    }
}

TEST(Pcurve, ACurveOffTheSurfaceSaysSo) {
    const NurbsSurface s = makePatch();
    const double tol = 1e-6;
    std::vector<math::Vec3> pts = imageControlPoints(s);
    for (math::Vec3& p : pts) p.z += 10.0 * tol;
    const NurbsCurve c = bezier(pts);
    const Pcurve pc = pcurveOn(s, c, 0.0, 1.0, tol);
    EXPECT_FALSE(pc.problem.empty());
    EXPECT_NE(pc.problem.find("deviation"), std::string::npos) << pc.problem;
    EXPECT_GT(pc.deviation, tol);
}

TEST(Pcurve, AReversedRangeRunsTheOtherWay) {
    const Cylinder s(tilted(), 2.0);
    const CircleCurve c(Frame::fromAxis(tilted().origin + tilted().z * 1.0, tilted().z), 2.0);
    const Pcurve fwd = pcurveOn(s, c, 1.0, 2.5, 1e-6);
    const Pcurve rev = pcurveOn(s, c, 2.5, 1.0, 1e-6);
    expectFollows(s, c, 1.0, 2.5, fwd, 1e-11);
    expectFollows(s, c, 2.5, 1.0, rev, 1e-11);
    EXPECT_GT(rev.curve->evaluate(rev.start).x, rev.curve->evaluate(rev.end).x);
    EXPECT_LT(fwd.curve->evaluate(fwd.start).x, fwd.curve->evaluate(fwd.end).x);

    // The same on the general path.
    const NurbsSurface p = makePatch();
    const NurbsCurve g = bezier(imageControlPoints(p));
    const Pcurve back = pcurveOn(p, g, 1.0, 0.0, 1e-6);
    expectFollows(p, g, 1.0, 0.0, back, 2e-6);
}

TEST(Pcurve, AGeneralRimOverTheSeamIsUnwrappedAndContinuous) {
    // A NURBS circle is no closed form: sampled, inverted from each previous point, fitted.
    const Cylinder cyl(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0);
    const NurbsCurve rim = NurbsCurve::makeCircle({0, 0, 3}, 2.0);
    const Interval r = rim.range();
    // From 0.3 of the circle's range to its end.
    const double t0 = r.min + 0.3 * (r.max - r.min);
    const Pcurve pc = pcurveOn(cyl, rim, t0, r.max, 1e-6);
    expectFollows(cyl, rim, t0, r.max, pc, 2e-6);
    double prev = pc.curve->evaluate(pc.start).x;
    for (int k = 1; k <= 200; ++k) {
        const double u = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / 200.0).x;
        EXPECT_LT(std::abs(u - prev), 0.2);
        prev = u;
    }
    // From half way round to the end: u runs from pi to 2 pi.
    const Pcurve full = pcurveOn(cyl, rim, r.min + 0.5 * (r.max - r.min), r.max, 1e-6);
    EXPECT_TRUE(full.problem.empty()) << full.problem;
    const double u1 = full.curve->evaluate(full.end).x;
    const double u0 = full.curve->evaluate(full.start).x;
    EXPECT_NEAR(u0, kPi, 1e-5);
    EXPECT_NEAR(u1, kTwoPi, 1e-5);
}

TEST(Pcurve, AGeneralCurveOnASphereAndATorusFollows) {
    const Frame f = tilted();
    const Sphere sph(f, 3.0);
    // A tilted small circle on the sphere: not a parallel, not a meridian.
    const math::Vec3 axis = (f.z + f.x * 0.5).normalized();
    const double h = 1.2;
    const math::Vec3 center = f.origin + axis * h;
    const NurbsCurve small = NurbsCurve::makeCircle(center, std::sqrt(9.0 - h * h), axis);
    const Interval r = small.range();
    const Pcurve a = pcurveOn(sph, small, r.min, r.max, 1e-6);
    expectFollows(sph, small, r.min, r.max, a, 2e-6);

    const Torus tor(f, 4.0, 1.5);
    // The torus's own outer equator as a NURBS circle.
    const NurbsCurve eq = NurbsCurve::makeCircle(f.origin, 5.5, f.z);
    const Interval q = eq.range();
    const Pcurve b = pcurveOn(tor, eq, q.min, q.max, 1e-6);
    expectFollows(tor, eq, q.min, q.max, b, 2e-6);
}

namespace {

/// A circle through the sphere's poles: from the south pole, along the meridian at azimuth u0
/// (on the side @p dir of e1), to the north pole in t = 0..pi.
CircleCurve poleToPole(const Frame& f, double u0, double dir, double radius) {
    const math::Vec3 e1 = f.x * std::cos(u0) + f.y * std::sin(u0);
    Frame c;
    c.origin = f.origin;
    c.x = -f.z;
    c.y = e1 * dir;
    c.z = c.x.cross(c.y);
    return CircleCurve(c, radius);
}

}  // namespace

TEST(Pcurve, ATorusMeridianThatLeansGoesWhereItsCentreIs) {
    // Its plane is so little askew to the axis that it still passes for a meridian: off by what
    // that comes to at the tube, not at the axis.
    const double major = 30.0, minor = 3.0, tol = 1e-6;
    const Torus torus(Frame{}, major, minor);
    for (const double lean : {1e-9, 1e-7, 3e-7}) {
        const math::Vec3 along{std::sin(lean), std::cos(lean), 0.0};
        Frame frame;
        frame.origin = {major, 0.0, 0.0};
        frame.z = along;
        frame.x = {along.y, -along.x, 0.0};
        frame.y = frame.z.cross(frame.x);
        const CircleCurve circle(frame, minor);
        const Pcurve pc = pcurveOn(torus, circle, 0.3, 5.0, tol);
        ASSERT_EQ(pc.problem, "") << lean;
        double most = 0.0;
        for (const double part : {0.0, 0.2, 0.5, 0.7, 1.0}) {
            const math::Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * part);
            const math::Vec3 at = torus.evaluate(uv.x, uv.y);
            most = std::max(most, circle.evaluate(circle.closestParameter(at)).distanceTo(at));
        }
        EXPECT_LE(most, 1.01 * minor * lean + 1e-13) << lean;
    }
}

TEST(Pcurve, ASphereMeridianLeavingAPoleStaysInRange) {
    const double tol = 1e-6;
    for (const bool lh : {false, true}) {
        const Frame f = lh ? leftHanded(tilted()) : tilted();
        const Sphere s(f, 3.0);
        for (const double dir : {1.0, -1.0}) {
            const CircleCurve c = poleToPole(f, 0.0, dir, 3.0);
            // The seam, south pole to north pole, the way it runs and the way back; and a quarter.
            for (const auto& [t0, t1] : {std::pair{0.0, kPi}, std::pair{kPi, 0.0},
                                         std::pair{0.0, kPi / 2.0}, std::pair{kPi / 2.0, kPi}}) {
                const Pcurve pc = pcurveOn(s, c, t0, t1, tol);
                ASSERT_NE(as<Line2D>(pc), nullptr);
                expectFollows(s, c, t0, t1, pc, 1e-11);
                expectVInRange(s, pc);
            }
        }
    }
}

// One that may stand off the ball need start no nearer the pole than that: half a tolerance short
// of it, on the far side, its latitude ran on past the pole's for the whole of the arc.
TEST(Pcurve, ASphereMeridianLeavingAPlaceNearAPoleStaysInRange) {
    const Sphere sphere(Frame{}, 3.0);
    constexpr double kLimit = 1e-6;
    for (const double by : {-0.5, -0.2, 0.2, 0.5}) {
        SCOPED_TRACE(by);
        // In the xz plane, moved along x: its top is that far from the north pole.
        const CircleCurve circle(Frame::fromAxis({by * kLimit, 0, 0}, {0, 1, 0}, {0, 0, 1}), 3.0);
        for (const double turn : {-2.0, -1.0, 1.0, 2.0}) {
            SCOPED_TRACE(turn);
            const Pcurve pc = pcurveOn(sphere, circle, 0.0, turn, 0.1 * kLimit, kLimit);
            ASSERT_EQ(pc.problem, "");
            EXPECT_LE(pc.deviation, kLimit);
            for (int i = 0; i <= 8; ++i) {
                const math::Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * i / 8);
                EXPECT_LE(uv.y, 0.5 * kPi + kLimit);
                EXPECT_LE((sphere.evaluate(uv.x, uv.y) - circle.evaluate(turn * i / 8)).length(),
                          kLimit + 1e-12);
            }
        }
    }
}

// A curve that starts or ends at a pole comes to it along one meridian, whose u it has there: with
// its neighbour's instead it would swing round the pole over the last step, however short.
TEST(Pcurve, ACurveThatEndsAtAPoleIsFitted) {
    for (const double radius : {0.05, 5.0, 500.0}) {
        const Sphere ball(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), radius);
        for (int i = 1; i < 20; ++i) {
            // The circle where a plane through the pole, tilted from the level, cuts the ball.
            const double tilt = 0.075 * i;
            const double turn = 0.7 * i;
            const math::Vec3 normal(std::sin(tilt) * std::cos(turn),
                                    std::sin(tilt) * std::sin(turn), std::cos(tilt));
            const math::Vec3 pole(0, 0, i % 2 == 0 ? radius : -radius);
            const math::Vec3 centre = normal * pole.dot(normal);
            const CircleCurve circle(Frame::fromAxis(centre, normal, pole - centre),
                                     (pole - centre).length());
            for (const auto& [t0, t1] : {std::pair{0.0, kTwoPi}, std::pair{0.0, 1.3},
                                         std::pair{kTwoPi - 1.1, kTwoPi}, std::pair{1.3, 0.0}}) {
                SCOPED_TRACE(std::to_string(radius) + ", " + std::to_string(i) + ", " +
                             std::to_string(t0) + " to " + std::to_string(t1));
                expectFollows(ball, circle, t0, t1, pcurveOn(ball, circle, t0, t1, 1e-7), 1.01e-7);
            }
        }
    }
}

TEST(Pcurve, AConeGeneratorFromTheApexIsALine) {
    const double tol = 1e-6;
    const Frame f = tilted();
    const Cone s(f, 2.0, 0.4, 1.0);
    const double apexV = -2.0 / std::tan(0.4);
    for (const double u0 : {0.0, 2.0}) {  // on the seam, and off it
        const math::Vec3 apex = s.evaluate(u0, apexV);
        const math::Vec3 base = s.evaluate(u0, 3.0);
        const LineCurve c(apex, base - apex, 1.0);
        const double len = (base - apex).length();
        for (const auto& [t0, t1] : {std::pair{0.0, len}, std::pair{len, 0.0}}) {
            const Pcurve pc = pcurveOn(s, c, t0, t1, tol);
            const Line2D* line = as<Line2D>(pc);
            ASSERT_NE(line, nullptr);
            EXPECT_TRUE(std::abs(line->start().x - u0) < 1e-9 ||
                        std::abs(line->start().x - u0 - kTwoPi) < 1e-9)
                << line->start().x;
            EXPECT_EQ(line->start().x, line->end().x);
            expectFollows(s, c, t0, t1, pc, 1e-11);
        }
    }
}

namespace {

/// A helix on the cylinder of radius 5 and a pitch of 1.5: (R cos t, R sin t, pitch t / 2 pi).
class Helix : public Curve3 {
public:
    CurveKind kind() const override { return CurveKind::Nurbs; }
    math::Vec3 evaluate(double t) const override {
        return {5.0 * std::cos(t), 5.0 * std::sin(t), 1.5 * t / kTwoPi};
    }
    CurveDerivatives derivatives(double t) const override {
        return {evaluate(t),
                {-5.0 * std::sin(t), 5.0 * std::cos(t), 1.5 / kTwoPi},
                {-5.0 * std::cos(t), -5.0 * std::sin(t), 0.0}};
    }
    Interval range() const override { return {0.0, 40.0 * kTwoPi}; }
    bool periodic() const override { return false; }
    double closestParameter(const math::Vec3&) const override { return 0.0; }
    std::unique_ptr<Curve3> transformed(const math::Mat4&) const override { return nullptr; }
};

}  // namespace

TEST(Pcurve, AHelixOfManyTurnsKeepsItsTurnsApart) {
    const Cylinder s(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0);
    const Helix h;
    const double tol = 1e-6;
    for (const int turns : {10, 20}) {
        const double t1 = turns * kTwoPi;
        const Pcurve pc = pcurveOn(s, h, 0.0, t1, tol);
        ASSERT_TRUE(pc.problem.empty()) << turns << ": " << pc.problem;
        ASSERT_NE(pc.curve, nullptr);
        EXPECT_LE(pc.deviation, tol);
        // On the cylinder, the helix at parameter u is at height pitch u / 2 pi: the distance from
        // the pcurve's image to it is how far v is from that.
        double worst = 0.0;
        double prevU = pc.curve->evaluate(pc.start).x;
        for (int k = 0; k <= 40000; ++k) {
            const math::Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / 40000.0);
            worst = std::max(worst, std::abs(uv.y - 1.5 * uv.x / kTwoPi));
            EXPECT_LT(std::abs(uv.x - prevU), 0.05);
            prevU = uv.x;
        }
        EXPECT_LE(worst, tol);
        EXPECT_NEAR(pc.curve->evaluate(pc.end).x, t1, 1e-6);
    }
}

namespace {

/// A wavy planar Bezier of degree 6, @p length long, in the plane z = 0.
NurbsCurve wavy(double length) {
    std::vector<math::Vec3> pts;
    for (int i = 0; i <= 6; ++i) {
        pts.emplace_back(length * i / 6.0,
                         0.1 * length * ((i % 2) ? 1.0 : -0.6) * (i % 3 ? 1 : 0.4), 0.0);
    }
    std::vector<double> knots(7, 0.0);
    knots.insert(knots.end(), 7, 1.0);
    return NurbsCurve(pts, std::vector<double>(pts.size(), 1.0), knots, 6);
}

}  // namespace

TEST(Pcurve, TheReportedDeviationNeverReadsBelowTheTrueOne) {
    const Plane plane(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}));
    for (const auto& [length, tol] :
         {std::pair{100.0, 1e-7}, std::pair{1000.0, 1e-6}, std::pair{10000.0, 1e-7}}) {
        const NurbsCurve c = wavy(length);
        const Pcurve pc = pcurveOn(plane, c, 0.0, 1.0, tol);
        const double truth = denseDeviation(plane, c, pc);
        EXPECT_TRUE(pc.problem.empty()) << length << ": " << pc.problem;
        EXPECT_LE(truth, tol) << length;
        EXPECT_GE(pc.deviation, truth * 0.999) << length;
    }
}

TEST(Pcurve, AnExactLongStraightSplineNeedsFewControlPoints) {
    const Plane plane(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}));
    for (const double length : {1000.0, 5000.0, 10000.0}) {
        const NurbsCurve c({{0, 0, 0}, {length, 0.3 * length, 0}}, {1.0, 1.0}, {0, 0, 1, 1}, 1);
        const Pcurve pc = pcurveOn(plane, c, 0.0, 1.0, 1e-7);
        EXPECT_TRUE(pc.problem.empty()) << length << ": " << pc.problem;
        ASSERT_NE(as<Nurbs2D>(pc), nullptr);
        EXPECT_LE(as<Nurbs2D>(pc)->curve().controlPointCount(), 40);
        EXPECT_LE(denseDeviation(plane, c, pc), 1e-7);
    }
}

TEST(Pcurve, MirroredFramesKeepTheirClosedForms) {
    const double tol = 1e-6;
    const double bound = 1e-12 * kSize;
    for (const bool surfaceLH : {false, true}) {
        for (const bool circleLH : {false, true}) {
            const Frame f = surfaceLH ? leftHanded(tilted()) : tilted();
            auto circle = [&](const math::Vec3& center, const math::Vec3& axis,
                              const math::Vec3& hint, double r) {
                Frame cf = Frame::fromAxis(center, axis, hint);
                return CircleCurve(circleLH ? leftHanded(cf) : cf, r);
            };
            {
                const Plane s(f, 1.5);
                const CircleCurve c = circle(s.evaluate(1.0, 2.0), f.z, {0.3, 1.0, 0.1}, 3.0);
                const Pcurve pc = pcurveOn(s, c, 0.4, 5.0, tol);
                EXPECT_NE(as<Circle2D>(pc), nullptr) << surfaceLH << circleLH;
                expectFollows(s, c, 0.4, 5.0, pc, bound);
            }
            {
                const Cylinder s(f, 2.0, 1.5);
                const CircleCurve c = circle(f.origin + f.z * 1.5, f.z, {0.2, 1.0, 0.0}, 2.0);
                const Pcurve pc = pcurveOn(s, c, 0.3, 4.0, tol);
                EXPECT_NE(as<Line2D>(pc), nullptr) << surfaceLH << circleLH;
                expectFollows(s, c, 0.3, 4.0, pc, bound);
            }
            {
                const Sphere s(f, 3.0);
                const math::Vec3 e1 = f.x * std::cos(0.7) + f.y * std::sin(0.7);
                const CircleCurve c = circle(f.origin, f.z.cross(e1), e1, 3.0);
                const Pcurve pc = pcurveOn(s, c, 0.4, 2.4, tol);
                EXPECT_NE(as<Line2D>(pc), nullptr) << surfaceLH << circleLH;
                expectFollows(s, c, 0.4, 2.4, pc, bound);
            }
            {
                const Torus s(f, 4.0, 1.5);
                const CircleCurve c = circle(f.origin + f.z * (1.5 * std::sin(1.0)), f.z, {1, 0, 0},
                                             4.0 + 1.5 * std::cos(1.0));
                const Pcurve pc = pcurveOn(s, c, 0.5, 3.0, tol);
                EXPECT_NE(as<Line2D>(pc), nullptr) << surfaceLH << circleLH;
                expectFollows(s, c, 0.5, 3.0, pc, bound);
            }
        }
    }
}

TEST(Pcurve, AFailureHasNoCurveAndAnInfiniteDeviation) {
    const Plane plane(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const LineCurve c({0, 0, 0}, {1, 0, 0});
    const Pcurve bad = pcurveOn(plane, c, 0.0, 1.0, -1.0);
    EXPECT_EQ(bad.curve, nullptr);
    EXPECT_FALSE(bad.problem.empty());
    EXPECT_EQ(bad.problem.find("finite"), std::string::npos);
    EXPECT_TRUE(std::isinf(bad.deviation));
    const Pcurve nan = pcurveOn(plane, c, 0.0, std::nan(""), 1e-6);
    EXPECT_EQ(nan.curve, nullptr);
    EXPECT_TRUE(std::isinf(nan.deviation));
}

// A rim running back across a closed B-spline's seam, against u: its samples, a period below
// the range, are measured where they are on the surface, not clamped onto the seam (which read
// as the curve standing off the surface by the height of the cylinder).
TEST(Pcurve, ARimRunningBackAcrossAClosedSplinesSeamFollows) {
    const NurbsSurface cyl = NurbsSurface::makeCylinder({0, 0, 0}, {0, 0, 1}, 1.0, 2.0);
    ASSERT_TRUE(cyl.periodicU());
    const math::Vec3 seam = cyl.evaluate(cyl.uMin(), cyl.vMax());
    const Frame fr = Frame::fromAxis({0, 0, 2}, {0, 0, 1}, {seam.x, seam.y, 0});
    for (const Frame& frame : {fr, Frame::fromAxis(fr.origin, {0, 0, -1}, fr.x)}) {
        const CircleCurve rim(frame, 1.0);
        for (const auto& [t0, t1] : {std::pair{kTwoPi, 0.0}, std::pair{0.0, kTwoPi}}) {
            const Pcurve pc = pcurveOn(cyl, rim, t0, t1, 1e-7);
            EXPECT_TRUE(pc.problem.empty()) << pc.problem;
            expectFollows(cyl, rim, t0, t1, pc, 2e-7);
        }
    }
}

// A straight edge along a patch's own edge (a box's, as Horizon writes one) follows it, either
// way: the search for each sample, from the one before along that edge, finds it.
TEST(Pcurve, ALineAlongAPatchsEdgeFollowsIt) {
    const NurbsSurface patch({{{0, 0, 0}, {0, 20, 0}}, {{10, 0, 0}, {10, 20, 0}}}, {{1, 1}, {1, 1}},
                             {0, 0, 1, 1}, {0, 0, 1, 1}, 1, 1);
    const NurbsCurve edge({{0, 20, 0}, {0, 0, 0}}, {1, 1}, {0, 0, 1, 1}, 1);
    for (const auto& [t0, t1] : {std::pair{0.0, 1.0}, std::pair{1.0, 0.0}}) {
        const Pcurve pc = pcurveOn(patch, edge, t0, t1, 1e-7);
        expectFollows(patch, edge, t0, t1, pc, 1e-7);
    }
}

// An edge that is a side of its patch, by its control points, is the line along that side: where
// the patch comes to a point, a dome's tip, a search by the nearest places finds any of it.
TEST(Pcurve, ACurveThatIsASideOfItsPatchIsALine) {
    const double w = std::sqrt(0.5);
    const math::Vec3 tip(0, 0, 7);
    const std::vector<math::Vec3> feet = {{3, 0, 0}, {3, 3, 0}, {0, 3, 0}};
    std::vector<std::vector<math::Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (std::size_t i = 0; i < 3; ++i) {
        const double weight = i == 1 ? w : 1.0;
        points.push_back({feet[i], feet[i] + tip, tip});
        weights.push_back({weight, weight * w, weight});
    }
    const std::vector<double> knots{0, 0, 0, 1, 1, 1};
    const NurbsSurface dome(points, weights, knots, knots, 2, 2);
    const auto back = [](auto of) {
        std::reverse(of.begin(), of.end());
        return of;
    };
    for (const std::size_t i : {std::size_t{0}, std::size_t{2}}) {
        const double u = i == 0 ? 0.0 : 1.0;
        // As that is written, and with its weights all as many times as large, and the other way.
        std::vector<double> scaled = weights[i];
        for (double& weight : scaled) weight *= 3.0;
        for (const NurbsCurve& side : {NurbsCurve(points[i], weights[i], knots, 2),
                                       NurbsCurve(points[i], scaled, {2, 2, 2, 6, 6, 6}, 2)}) {
            const double t0 = side.tMin(), t1 = side.tMax();
            for (const auto& [from, to] : {std::pair{t0, t1}, std::pair{t1, t0}}) {
                const Pcurve pc = pcurveOn(dome, side, from, to, 1e-7);
                const Line2D* line = as<Line2D>(pc);
                ASSERT_NE(line, nullptr) << pc.problem;
                EXPECT_EQ(line->start().x, u);
                EXPECT_EQ(line->end().x, u);
                EXPECT_NEAR(line->start().y, from == t0 ? 0.0 : 1.0, 1e-15);
                EXPECT_NEAR(line->end().y, from == t0 ? 1.0 : 0.0, 1e-15);
                expectFollows(dome, side, from, to, pc, 1e-12);
            }
        }
        const NurbsCurve turned(back(points[i]), back(weights[i]), knots, 2);
        const Pcurve pc = pcurveOn(dome, turned, 0.0, 1.0, 1e-7);
        const Line2D* line = as<Line2D>(pc);
        ASSERT_NE(line, nullptr) << pc.problem;
        EXPECT_EQ(line->start().y, 1.0);
        expectFollows(dome, turned, 0.0, 1.0, pc, 1e-12);
    }
    const NurbsCurve foot(feet, {1.0, w, 1.0}, knots, 2);
    EXPECT_NE(as<Line2D>(pcurveOn(dome, foot, 0.0, 1.0, 1e-7)), nullptr);
}

// A curve that stands off its surface says how far it stands off, apart from how well any fit
// follows it: no pcurve comes nearer than that, so a caller that may allow the gap (an imported
// edge, its tolerance grown to cover it) fits again beyond it rather than chasing it. A closed
// form the same: a rim 1e-3 off its cylinder.
TEST(Pcurve, ACurveStandingOffItsSurfaceSaysHowFar) {
    const NurbsSurface s = makePatch();
    const double tol = 1e-6;
    std::vector<math::Vec3> pts = imageControlPoints(s);
    for (math::Vec3& p : pts) p.z += 10.0 * tol;
    const NurbsCurve c = bezier(pts);
    const Pcurve off = pcurveOn(s, c, 0.0, 1.0, tol);
    EXPECT_FALSE(off.problem.empty());
    EXPECT_GT(off.standOff, 5.0 * tol);
    EXPECT_LE(off.standOff, 10.0 * tol * (1.0 + 1e-9));
    EXPECT_LE(off.standOff, off.deviation);
    const Pcurve beyond = pcurveOn(s, c, 0.0, 1.0, 2.0 * off.standOff + tol);
    EXPECT_TRUE(beyond.problem.empty()) << beyond.problem;
    EXPECT_GE(beyond.deviation, off.standOff * (1.0 - 1e-9));
    EXPECT_LE(beyond.deviation, 2.0 * off.standOff + tol);

    const Cylinder cyl(tilted(), 2.0);
    const CircleCurve rim(Frame::fromAxis(tilted().origin + tilted().z * 1.5, tilted().z), 2.001);
    const Pcurve rimOff = pcurveOn(cyl, rim, 0.0, kTwoPi, tol);
    EXPECT_FALSE(rimOff.problem.empty());
    EXPECT_NEAR(rimOff.standOff, 1e-3, 1e-9);
    const Pcurve rimBeyond = pcurveOn(cyl, rim, 0.0, kTwoPi, 2.0 * rimOff.standOff + tol);
    EXPECT_TRUE(rimBeyond.problem.empty()) << rimBeyond.problem;
    EXPECT_NE(as<Line2D>(rimBeyond), nullptr) << "a parallel still, its closed form";
    EXPECT_NEAR(rimBeyond.deviation, 1e-3, 1e-9);
    EXPECT_NEAR(rimBeyond.standOff, 1e-3, 1e-9);
}

namespace {

/// A bilinear patch over [0, 1]^2 whose corners are @p o, @p o + a, @p o + b and
/// @p o + a + b + twist: a parallelogram where @p twist is zero, as Horizon writes a planar
/// face's patch.
NurbsSurface bilinear(const math::Vec3& o, const math::Vec3& a, const math::Vec3& b,
                      const math::Vec3& twist = {}) {
    return NurbsSurface({{o, o + b}, {o + a, o + a + b + twist}}, {{1, 1}, {1, 1}}, {0, 0, 1, 1},
                        {0, 0, 1, 1}, 1, 1);
}

/// A straight B-spline of degree 1 from @p a to @p b, as Horizon writes an edge.
NurbsCurve straight(const math::Vec3& a, const math::Vec3& b) {
    return NurbsCurve({a, b}, {1.0, 1.0}, {0, 0, 1, 1}, 1);
}

/// A skewed, tilted parallelogram 30 by 20, and a point of it at (u, v).
struct Skewed {
    math::Vec3 o{3.0, -1.0, 2.0};
    math::Vec3 a = math::Vec3(30.0, 4.0, 6.0);
    math::Vec3 b = math::Vec3(-5.0, 18.0, 7.0);
    math::Vec3 at(double u, double v) const { return o + a * u + b * v; }
};

}  // namespace

// A straight edge of a planar face that Horizon wrote as a bilinear patch (a parallelogram, to
// within the rounding of its corners) is a straight line in (u, v): its pcurve is the Line2D
// between its ends' (u, v), found from the patch's corners, not fitted.
TEST(Pcurve, AStraightEdgeOnAParallelogramPatchIsALine) {
    const Skewed sk;
    const double tol = 1e-7;
    // Exactly a parallelogram, and one whose fourth corner is off by rounding, as written.
    for (const math::Vec3& twist : {math::Vec3(), math::Vec3(3e-14, -2e-14, 4e-14)}) {
        const NurbsSurface patch = bilinear(sk.o, sk.a, sk.b, twist);
        const math::Vec3 p = sk.at(0.1, 0.2);
        const math::Vec3 q = sk.at(0.9, 0.7);
        const NurbsCurve edge = straight(p, q);
        const LineCurve line(p, q - p, 1.0);
        for (const auto& [t0, t1] : {std::pair{0.0, 1.0}, std::pair{1.0, 0.0}}) {
            const Pcurve pc = pcurveOn(patch, edge, t0, t1, tol);
            const Line2D* l2 = as<Line2D>(pc);
            ASSERT_NE(l2, nullptr) << pc.problem;
            expectFollows(patch, edge, t0, t1, pc, 1e-11);
            const math::Vec2 a = pc.curve->evaluate(pc.start);
            EXPECT_NEAR(a.x, t0 == 0.0 ? 0.1 : 0.9, 1e-12);
            EXPECT_NEAR(a.y, t0 == 0.0 ? 0.2 : 0.7, 1e-12);
        }
        // A LineCurve on it is the same line.
        const double len = (q - p).length();
        const Pcurve pl = pcurveOn(patch, line, 0.0, len, tol);
        ASSERT_NE(as<Line2D>(pl), nullptr) << pl.problem;
        expectFollows(patch, line, 0.0, len, pl, 1e-11);
    }
}

// A B-spline curve that lies in a plane, on a Plane or on a parallelogram patch, is its control
// points mapped into (u, v) with the same weights and knots: exact, and with the curve's own
// parameter.
TEST(Pcurve, ASplineInAPlaneIsItsControlPointsInUV) {
    const Skewed sk;
    const double tol = 1e-7;
    const std::vector<math::Vec2> uvs = {
        {0.1, 0.1}, {0.3, 0.8}, {0.5, 0.2}, {0.8, 0.9}, {0.9, 0.3}};
    std::vector<math::Vec3> pts;
    for (const math::Vec2& uv : uvs) pts.push_back(sk.at(uv.x, uv.y));
    const NurbsCurve c(pts, {1.0, 0.7, 1.3, 0.9, 1.0}, {0, 0, 0, 0, 0.4, 1, 1, 1, 1}, 3);
    const NurbsSurface patch = bilinear(sk.o, sk.a, sk.b);
    const Plane plane(Frame::fromAxis(sk.o, sk.a.cross(sk.b), sk.a), 2.5);
    for (const Surface* s :
         {static_cast<const Surface*>(&patch), static_cast<const Surface*>(&plane)}) {
        for (const auto& [t0, t1] : {std::pair{0.1, 0.85}, std::pair{1.0, 0.0}}) {
            const Pcurve pc = pcurveOn(*s, c, t0, t1, tol);
            const Nurbs2D* n2 = as<Nurbs2D>(pc);
            ASSERT_NE(n2, nullptr) << pc.problem;
            EXPECT_EQ(n2->curve().controlPointCount(), 5);
            EXPECT_EQ(pc.start, t0);
            EXPECT_EQ(pc.end, t1);
            expectFollows(*s, c, t0, t1, pc, 1e-11);
            EXPECT_LE(denseDeviation(*s, c, pc), 1e-11);
        }
    }
    // Off its plane by up to 4e-8 at its control points, it is still within the tolerance: the
    // deviation reported is never below the true one, nor above the farthest control point's
    // (and what rounding may add, some 1e-11 here).
    std::vector<math::Vec3> off = pts;
    const math::Vec3 n = sk.a.cross(sk.b).normalized();
    const double lift[] = {0.0, 4e-8, -3e-8, 2e-8, 0.0};
    for (size_t i = 0; i < off.size(); ++i) off[i] = off[i] + n * lift[i];
    const NurbsCurve near(off, {1.0, 0.7, 1.3, 0.9, 1.0}, {0, 0, 0, 0, 0.4, 1, 1, 1, 1}, 3);
    const Pcurve pn = pcurveOn(patch, near, 0.0, 1.0, tol);
    ASSERT_NE(as<Nurbs2D>(pn), nullptr) << pn.problem;
    EXPECT_GE(pn.deviation, denseDeviation(patch, near, pn));
    EXPECT_LE(pn.deviation, 4e-8 + 1e-10);
}

// A patch that is not a parallelogram (its fourth corner well out of the plane of the other
// three) is no plane: its edges are fitted as before, and a line along its boundary still
// follows it.
TEST(Pcurve, ATwistedPatchIsNotTakenForAPlane) {
    const NurbsSurface patch = bilinear({0, 0, 0}, {10, 0, 0}, {0, 8, 0}, {0, 0, 3});
    const NurbsCurve rim = straight({10, 0, 0}, {10, 8, 3});
    const Pcurve pc = pcurveOn(patch, rim, 0.0, 1.0, 1e-7);
    expectFollows(patch, rim, 0.0, 1.0, pc, 1e-7);
    // Its diagonal is no curve of it.
    const NurbsCurve diagonal = straight({0, 0, 0}, {10, 8, 3});
    const Pcurve pd = pcurveOn(patch, diagonal, 0.0, 1.0, 1e-7);
    EXPECT_FALSE(pd.problem.empty());
}

// A straight edge that runs past its patch (as Horizon wrote a face's true circle outside its
// facet polygon's patch) is not followed there: the patch ends, so the edge stands off it.
TEST(Pcurve, AnEdgeBeyondItsPatchStandsOffIt) {
    const Skewed sk;
    const NurbsSurface patch = bilinear(sk.o, sk.a, sk.b);
    const NurbsCurve edge = straight(sk.at(0.5, 0.5), sk.at(1.4, 0.5));
    const Pcurve pc = pcurveOn(patch, edge, 0.0, 1.0, 1e-7);
    EXPECT_FALSE(pc.problem.empty());
    EXPECT_GT(pc.standOff, 1.0);
}

// Given how far its curve may stand off the surface, one call fits a curve that stands off to
// its gap (as a reader that grows the edge's tolerance to cover it needs), where a caller once
// fitted to its tolerance, read the stand-off from the problem, and fitted again; a closed form
// whose deviation (its stand-off) is within the limit is taken at once. Past the limit, it says
// so as before.
TEST(Pcurve, ACurveStandingOffWithinItsLimitIsFittedToItsGapInOneCall) {
    const double tol = 1e-6;
    const NurbsSurface s = makePatch();
    std::vector<math::Vec3> pts = imageControlPoints(s);
    for (math::Vec3& p : pts) p.z += 10.0 * tol;
    const NurbsCurve c = bezier(pts);
    const Pcurve off = pcurveOn(s, c, 0.0, 1.0, tol, 1e-3);
    EXPECT_TRUE(off.problem.empty()) << off.problem;
    EXPECT_GT(off.standOff, 5.0 * tol);
    EXPECT_GE(off.deviation, off.standOff);
    EXPECT_LE(off.deviation, 2.0 * off.standOff + tol);
    EXPECT_GE(off.deviation, denseDeviation(s, c, off) * 0.999);
    // A limit below the gap allows nothing.
    const Pcurve beyond = pcurveOn(s, c, 0.0, 1.0, tol, 2.0 * tol);
    EXPECT_FALSE(beyond.problem.empty());
    EXPECT_GT(beyond.standOff, 2.0 * tol);

    const Cylinder cyl(tilted(), 2.0);
    const CircleCurve rim(Frame::fromAxis(tilted().origin + tilted().z * 1.5, tilted().z), 2.001);
    const Pcurve within = pcurveOn(cyl, rim, 0.0, kTwoPi, tol, 1e-2);
    EXPECT_TRUE(within.problem.empty()) << within.problem;
    EXPECT_NE(as<Line2D>(within), nullptr) << "a parallel, its closed form";
    EXPECT_NEAR(within.deviation, 1e-3, 1e-9);
    EXPECT_NEAR(within.standOff, 1e-3, 1e-9);
    const Pcurve past = pcurveOn(cyl, rim, 0.0, kTwoPi, tol, 5e-4);
    EXPECT_FALSE(past.problem.empty());
    EXPECT_NEAR(past.standOff, 1e-3, 1e-6);
}

namespace {

/// A wavy curve on the cylinder of radius L / 2 about z, L long: C(t) = S(u(t), v(t)) with
/// u = 1.2 t + 0.2 sin 6t and v = L (0.8 t + 0.05 sin 9t), t in [0, 1]. No closed form: the
/// general path fits it.
class WavyOnCylinder : public Curve3 {
public:
    explicit WavyOnCylinder(double length) : r_(0.5 * length), l_(length) {}
    CurveKind kind() const override { return CurveKind::Nurbs; }
    math::Vec3 evaluate(double t) const override { return derivatives(t).point; }
    CurveDerivatives derivatives(double t) const override {
        const double u = 1.2 * t + 0.2 * std::sin(6.0 * t);
        const double du = 1.2 + 1.2 * std::cos(6.0 * t);
        const double ddu = -7.2 * std::sin(6.0 * t);
        const double v = l_ * (0.8 * t + 0.05 * std::sin(9.0 * t));
        const double dv = l_ * (0.8 + 0.45 * std::cos(9.0 * t));
        const double ddv = -4.05 * l_ * std::sin(9.0 * t);
        const double c = std::cos(u);
        const double s = std::sin(u);
        return {{r_ * c, r_ * s, v},
                {-r_ * s * du, r_ * c * du, dv},
                {-r_ * c * du * du - r_ * s * ddu, -r_ * s * du * du + r_ * c * ddu, ddv}};
    }
    Interval range() const override { return {0.0, 1.0}; }
    bool periodic() const override { return false; }
    double closestParameter(const math::Vec3&) const override { return 0.0; }
    std::unique_ptr<Curve3> transformed(const math::Mat4&) const override { return nullptr; }

private:
    double r_;
    double l_;
};

}  // namespace

// The general path's own measure, as TheReportedDeviationNeverReadsBelowTheTrueOne pins it (whose
// planar splines now have their closed form): the deviation it reports is never below the true
// one, measured independently and densely.
TEST(Pcurve, TheGeneralPathsReportedDeviationNeverReadsBelowTheTrueOne) {
    const Cylinder s(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 1.0);
    for (const auto& [length, tol] :
         {std::pair{100.0, 1e-7}, std::pair{1000.0, 1e-6}, std::pair{10000.0, 1e-5}}) {
        const Cylinder cyl(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 0.5 * length);
        const WavyOnCylinder c(length);
        const Pcurve pc = pcurveOn(cyl, c, 0.0, 1.0, tol);
        ASSERT_NE(as<Nurbs2D>(pc), nullptr) << length << ": " << pc.problem;
        const double truth = denseDeviation(cyl, c, pc);
        EXPECT_TRUE(pc.problem.empty()) << length << ": " << pc.problem;
        EXPECT_LE(truth, tol) << length;
        EXPECT_GE(pc.deviation, truth * 0.999) << length;
    }
    (void)s;
}

// A curve that is a parameter line of its B-spline face (a rim of a cylinder written as a
// rational B-spline surface, as Horizon writes a curved face as designed, or a generator of
// one) is a straight line in (u, v): its pcurve is the Line2D along that line, from its start's
// (u, v) to its end's, unwrapped across the seam, and measured against the curve.
TEST(Pcurve, AParameterLineOfASplineFaceIsALine) {
    const double tol = 1e-7;
    const NurbsSurface cyl = NurbsSurface::makeCylinder({1, 2, 3}, {0, 0, 1}, 4.0, 10.0);
    ASSERT_TRUE(cyl.periodicU());
    // A rim: a circle at height 6 of the cylinder's 10, from part of the way round to past
    // its seam, both ways; and the whole of it.
    const CircleCurve rim(Frame::fromAxis({1, 2, 9}, {0, 0, 1}), 4.0);
    for (const auto& [t0, t1] :
         {std::pair{1.0, 5.5}, std::pair{5.5, 1.0}, std::pair{0.3, 0.3 + kTwoPi}}) {
        const Pcurve pc = pcurveOn(cyl, rim, t0, t1, tol);
        const Line2D* l2 = as<Line2D>(pc);
        ASSERT_NE(l2, nullptr) << t0 << " " << pc.problem;
        EXPECT_NEAR(l2->start().y, l2->end().y, 1e-12);
        // Measured as strictly as a fit, its deviation reads at most 1% of the tolerance (where
        // each check's Newton stops) and 3% over that: never below the truth, here about 0.
        expectFollows(cyl, rim, t0, t1, pc, 2e-9);
        EXPECT_GE(pc.deviation, closestDeviation(cyl, rim, pc) * 0.999);
    }
    // A generator, as a straight B-spline.
    const math::Vec3 a = cyl.evaluate(0.3, 1.0);
    const math::Vec3 b = cyl.evaluate(0.3, 8.0);
    const NurbsCurve gen({a, b}, {1.0, 1.0}, {0, 0, 1, 1}, 1);
    const Pcurve pg = pcurveOn(cyl, gen, 1.0, 0.0, tol);
    const Line2D* lg = as<Line2D>(pg);
    ASSERT_NE(lg, nullptr) << pg.problem;
    EXPECT_NEAR(lg->start().x, lg->end().x, 1e-12);
    expectFollows(cyl, gen, 1.0, 0.0, pg, 2e-9);
    // A circle that is not a parameter line (tilted) is fitted as before.
    const CircleCurve tiltedRim(Frame::fromAxis({1, 2, 6}, {0.05, 0, 1}), 4.0);
    const Pcurve pt = pcurveOn(cyl, tiltedRim, 0.0, 1.0, tol);
    EXPECT_EQ(as<Line2D>(pt), nullptr);
}

namespace {

/// A curve on the cylinder of radius 5 about z that stands off it by a gap that is nothing at
/// the 33 points a pcurve starts from, 1e-5 half way between them, and 1.05e-4 a quarter of
/// the way (gap = A sin^2 32 pi t + B sin^2 64 pi t): each denser sampling finds a larger gap.
class BumpyOnCylinder : public Curve3 {
public:
    static constexpr double kA = 1e-5;
    static constexpr double kB = 1e-4;
    CurveKind kind() const override { return CurveKind::Nurbs; }
    math::Vec3 evaluate(double t) const override { return derivatives(t).point; }
    CurveDerivatives derivatives(double t) const override {
        const double w1 = 32.0 * kPi;
        const double w2 = 64.0 * kPi;
        const double g = kA * std::pow(std::sin(w1 * t), 2) + kB * std::pow(std::sin(w2 * t), 2);
        const double dg = kA * w1 * std::sin(2.0 * w1 * t) + kB * w2 * std::sin(2.0 * w2 * t);
        const double ddg = 2.0 * kA * w1 * w1 * std::cos(2.0 * w1 * t) +
                           2.0 * kB * w2 * w2 * std::cos(2.0 * w2 * t);
        const double r = 5.0 + g;
        const double u = 1.5 * t;
        const double c = std::cos(u);
        const double s = std::sin(u);
        return {
            {r * c, r * s, 4.0 * t},
            {dg * c - 1.5 * r * s, dg * s + 1.5 * r * c, 4.0},
            {ddg * c - 3.0 * dg * s - 2.25 * r * c, ddg * s + 3.0 * dg * c - 2.25 * r * s, 0.0}};
    }
    Interval range() const override { return {0.0, 1.0}; }
    bool periodic() const override { return false; }
    double closestParameter(const math::Vec3&) const override { return 0.0; }
    std::unique_ptr<Curve3> transformed(const math::Mat4&) const override { return nullptr; }
};

}  // namespace

// The Onshape airframe's edge #100, in small: a curve whose gap from its surface peaks between
// the samples that first measured it. A caller that fitted again at twice the gap first measured
// had its denser samples find a larger gap, stopped there, and reported the unfinished fit's
// deviation (0.18 mm, for a true gap of 0.0006 mm) as the curve standing off. Fitted in one call,
// the target follows the gap as it is found, and the curve is taken, its deviation covering the
// gap.
TEST(Pcurve, AGapThatPeaksBetweenTheFirstSamplesIsFollowedNotStoppedAt) {
    const Cylinder cyl(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5.0);
    const BumpyOnCylinder c;
    const double tol = 1e-6;
    double gap = 0.0;
    for (int k = 0; k <= 200000; ++k) {
        const math::Vec3 p = c.evaluate(k / 200000.0);
        gap = std::max(gap, std::hypot(p.x, p.y) - 5.0);
    }
    ASSERT_GT(gap, 1e-4);
    const Pcurve pc = pcurveOn(cyl, c, 0.0, 1.0, tol, 1e-2);
    EXPECT_TRUE(pc.problem.empty()) << pc.problem;
    ASSERT_NE(pc.curve, nullptr);
    EXPECT_GE(pc.deviation, gap * 0.999);
    EXPECT_GE(pc.deviation, denseDeviation(cyl, c, pc) * 0.999);
    EXPECT_LE(pc.deviation, 2.0 * gap + tol);
    // Not allowed to stand off, it says by how much it does.
    const Pcurve tight = pcurveOn(cyl, c, 0.0, 1.0, tol);
    EXPECT_FALSE(tight.problem.empty());
    EXPECT_NE(tight.problem.find("stands"), std::string::npos) << tight.problem;
}

// A circle or an ellipse in the plane of a parallelogram patch (a hole's rim in a planar face
// Horizon wrote as a bilinear patch) is an ellipse in (u, v): the patch's affine map of the
// exact rational arc, as on a Plane, and bounded the same way as a line on the patch.
TEST(Pcurve, ACircleInAParallelogramPatchIsItsEllipseInUV) {
    const Skewed sk;
    const double tol = 1e-7;
    const NurbsSurface patch = bilinear(sk.o, sk.a, sk.b);
    const math::Vec3 n = sk.a.cross(sk.b).normalized();
    const math::Vec3 centre = sk.at(0.5, 0.45);
    const CircleCurve hole(Frame::fromAxis(centre, n, sk.a), 3.0);
    const EllipseCurve slot(Frame::fromAxis(centre, -n, sk.b), 4.0, 2.0);
    for (const auto& [t0, t1] : {std::pair{0.4, 0.4 + kTwoPi}, std::pair{2.0, -1.0}}) {
        const Pcurve pc = pcurveOn(patch, hole, t0, t1, tol);
        ASSERT_NE(as<Nurbs2D>(pc), nullptr) << pc.problem;
        expectFollows(patch, hole, t0, t1, pc, 1e-11);
        EXPECT_GE(pc.deviation, closestDeviation(patch, hole, pc) * 0.999);
        const Pcurve ps = pcurveOn(patch, slot, t0, t1, tol);
        ASSERT_NE(as<Nurbs2D>(ps), nullptr) << ps.problem;
        expectFollows(patch, slot, t0, t1, ps, 1e-11);
    }
    // A rim that leaves the patch is no closed form of it.
    const CircleCurve wide(Frame::fromAxis(centre, n, sk.a), 30.0);
    EXPECT_FALSE(pcurveOn(patch, wide, 0.0, 1.0, tol).problem.empty());
}

namespace {

/// The flat face S(u, v) = (100 u, 100 v, 0), of degree 2 both ways (so no bilinear patch).
NurbsSurface flatDegreeTwo() {
    std::vector<std::vector<math::Vec3>> net(3, std::vector<math::Vec3>(3));
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = 0; j < 3; ++j) {
            net[i][j] =
                math::Vec3(50.0 * static_cast<double>(i), 50.0 * static_cast<double>(j), 0.0);
        }
    }
    return NurbsSurface(net, std::vector<std::vector<double>>(3, std::vector<double>(3, 1.0)),
                        {0, 0, 0, 1, 1, 1}, {0, 0, 0, 1, 1, 1}, 2, 2);
}

/// A cubic of 256 uniform spans lying in that face along v = 0.5, but for its control point 9
/// raised @p h within the face: a bump peaking 2h/3 off the line between t = 6/256 and 10/256.
NurbsCurve bumpedLine(double h) {
    constexpr int kSpans = 256;
    std::vector<double> knots = {0, 0, 0};
    for (int k = 0; k <= kSpans; ++k) knots.push_back(static_cast<double>(k) / kSpans);
    knots.insert(knots.end(), {1, 1, 1});
    std::vector<math::Vec3> pts;
    for (int i = 0; i < kSpans + 3; ++i) {
        const auto k = static_cast<size_t>(i);
        const double g = (knots[k + 1] + knots[k + 2] + knots[k + 3]) / 3.0;
        pts.emplace_back(100.0 * g, 50.0 + (i == 9 ? h : 0.0), 0.0);
    }
    return NurbsCurve(pts, std::vector<double>(pts.size(), 1.0), knots, 3);
}

}  // namespace

// Review C1 (the reviewer's probe): a curve that lies in its B-spline face along a parameter line
// but for a narrow bump within the face is no parameter line: its pcurve follows the bump, and
// the deviation it reports is never below the true one.
TEST(Pcurve, ACurveThatLeavesAParameterLineBetweenItsPointsIsFollowed) {
    const NurbsSurface s = flatDegreeTwo();
    const NurbsCurve c = bumpedLine(0.1);
    ASSERT_GT(c.evaluate(8.0 / 256).y - 50.0, 0.06);
    for (const double tol : {1e-6, 1e-4}) {
        const Pcurve pc = pcurveOn(s, c, 0.0, 1.0, tol);
        EXPECT_TRUE(pc.problem.empty()) << tol << ": " << pc.problem;
        ASSERT_NE(pc.curve, nullptr);
        const double truth = denseDeviation(s, c, pc);
        EXPECT_LE(truth, tol) << tol;
        EXPECT_GE(pc.deviation, truth * 0.999) << tol;
    }
}

// Only a gap off the surface may use the limit, never error within it: a parameter line standing
// 1e-5 off its face is the line, its deviation its gap; the same bump 1e-5 high within the face
// is fitted to the tolerance, never taken as the line with its error allowed for.
TEST(Pcurve, AParameterLineIsTakenWithinTheLimitOnlyForItsGap) {
    const NurbsSurface s = flatDegreeTwo();
    const double tol = 1e-7;
    const NurbsCurve off({{10, 50, 1e-5}, {40, 50, 1e-5}, {90, 50, 1e-5}}, {1, 1, 1},
                         {0, 0, 0, 1, 1, 1}, 2);
    const Pcurve pc = pcurveOn(s, off, 0.0, 1.0, tol, 1e-2);
    EXPECT_TRUE(pc.problem.empty()) << pc.problem;
    EXPECT_NE(as<Line2D>(pc), nullptr);
    EXPECT_GE(pc.deviation, 1e-5 * (1.0 - 1e-9));
    EXPECT_LE(pc.deviation, 2e-5 + tol);

    const NurbsCurve bump = bumpedLine(1.5e-5);
    const Pcurve pb = pcurveOn(s, bump, 0.0, 1.0, tol, 1e-2);
    EXPECT_TRUE(pb.problem.empty()) << pb.problem;
    EXPECT_EQ(as<Line2D>(pb), nullptr);
    EXPECT_LE(pb.deviation, tol);
    EXPECT_GE(pb.deviation, denseDeviation(s, bump, pb) * 0.999);
}

// Re-review C1 (rv_iso2): a parameter line may be taken with its samples off it by up to the
// tolerance, and a fit, which passes through its samples, never needed them measured; the line
// does not. A bump within the face 1e-5 high whose peak lands on a sample (t = 8/256) keeps the
// samples within a tolerance of 1e-4 of the line: the line is taken, and the deviation it reports
// covers the true one, the peak included, with or without a stand-off limit.
TEST(Pcurve, AParameterLineIsMeasuredAtItsSamplesToo) {
    const NurbsSurface s = flatDegreeTwo();
    const NurbsCurve c = bumpedLine(1e-5);
    for (const double limit : {0.0, 1e-2}) {
        const Pcurve pc = pcurveOn(s, c, 0.0, 1.0, 1e-4, limit);
        EXPECT_TRUE(pc.problem.empty()) << limit << ": " << pc.problem;
        ASSERT_NE(pc.curve, nullptr);
        const double truth = denseDeviation(s, c, pc);
        EXPECT_GT(truth, 6e-6) << limit;
        EXPECT_GE(pc.deviation, truth * 0.999) << limit;
    }
}

namespace {

/// Ruling 23's rim: a band (a cylinder of radius 1 about z) whose top rim, a circle of radius 1 at
/// z = 2, is tilted 0.0008 off the cylinder's parallels, its axis leaning 0.27 rad round z, with
/// its vertex 6.06 rad round it, as test_StepExact's band writes it.
CircleCurve tiltedRim() {
    const double tilt = 8e-4;
    const double lean = 0.27;
    const math::Vec3 axis{std::sin(tilt) * std::cos(lean), std::sin(tilt) * std::sin(lean),
                          std::cos(tilt)};
    math::Vec3 x = math::Vec3{1, 0, 0} - axis * axis.x;
    x = x * (1.0 / x.length());
    return CircleCurve(Frame::fromAxis({0, 0, 2}, axis, x), 1.0);
}

}  // namespace

// The tilted rim's pcurve is the parallel through its vertex, a closed form, which stands up to
// 0.0015 off it, within the limit (a thousandth of the band's size). Its gap peaks between the
// points it is measured at: read at those alone (49 of them, as before) it was 0.0015042933,
// 3.7e-7 short of the peak, which the validator then found between its own points. The peak is
// found: the stand-off, and the deviation the reader grows the rim's tolerance to, are the peak's
// (to 1%, and in fact to rounding), not the samples'.
TEST(Pcurve, APeakBetweenSamplesIsFound) {
    const CircleCurve rim = tiltedRim();
    const Cylinder side(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 1.0);
    const double at = 6.06;  // the rim's vertex; the band's half-edge runs against the rim
    const double tol = 3.4645e-7;
    const Pcurve pc = pcurveOn(side, rim, at + kTwoPi, at, tol, 1e4 * tol);
    ASSERT_TRUE(pc.problem.empty()) << pc.problem;
    ASSERT_NE(as<Line2D>(pc), nullptr) << "the parallel, its closed form";

    // The true peak: the pcurve's image measured to the circle at 100,000 points.
    double truth = 0.0;
    constexpr int kN = 100000;
    for (int k = 0; k <= kN; ++k) {
        const math::Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * k / kN);
        const math::Vec3 p = side.evaluate(uv.x, uv.y);
        truth = std::max(truth, (rim.evaluate(rim.closestParameter(p)) - p).length());
    }
    constexpr double kAtSamples = 0.0015042933256460393;  // the old reading
    EXPECT_GT(truth - kAtSamples, 3.69e-7);
    EXPECT_NEAR(pc.standOff, truth, 0.01 * truth);
    EXPECT_GE(pc.standOff, truth - 1e-14) << "never below the peak";
    EXPECT_GE(pc.standOff - kAtSamples, 3.69e-7);
    EXPECT_EQ(pc.deviation, pc.standOff);
}

namespace {

/// A curve on the cylinder of radius 5 about z (u = 1.5 t, v = 4 t over t in [0, 1]) that stands
/// off it by a smooth bump, 1e-4 high, peaking at t = 9.5 / 32: half way between two of the 33
/// points a pcurve starts from, which read it 9% low.
class BumpOffCylinder : public Curve3 {
public:
    static constexpr double kHeight = 1e-4;
    static constexpr double kAt = 9.5 / 32.0;
    static constexpr double kWidth = 0.05;
    CurveKind kind() const override { return CurveKind::Nurbs; }
    math::Vec3 evaluate(double t) const override { return derivatives(t).point; }
    CurveDerivatives derivatives(double t) const override {
        const double s = (t - kAt) / kWidth;
        const double g = kHeight * std::exp(-s * s);
        const double dg = -2.0 * s / kWidth * g;
        const double ddg = (4.0 * s * s - 2.0) / (kWidth * kWidth) * g;
        const double r = 5.0 + g;
        const double u = 1.5 * t;
        const double c = std::cos(u);
        const double sn = std::sin(u);
        return {
            {r * c, r * sn, 4.0 * t},
            {dg * c - 1.5 * r * sn, dg * sn + 1.5 * r * c, 4.0},
            {ddg * c - 3.0 * dg * sn - 2.25 * r * c, ddg * sn + 3.0 * dg * c - 2.25 * r * sn, 0.0}};
    }
    Interval range() const override { return {0.0, 1.0}; }
    bool periodic() const override { return false; }
    double closestParameter(const math::Vec3&) const override { return 0.0; }
    std::unique_ptr<Curve3> transformed(const math::Mat4&) const override { return nullptr; }
};

}  // namespace

// On the general path the curve's stand-off is found at its peak between the samples too
// (Ruling 11): what pcurveOn says the curve stands off by is the bump's height, not the 9% less
// its samples read, and no more than the deviation. A limit between the two leaves it out, saying
// how far it stands.
TEST(Pcurve, TheGeneralPathsStandOffIsFoundAtItsPeak) {
    const Cylinder cyl(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5.0);
    const BumpOffCylinder c;
    const double tol = 1e-6;
    const double truth = BumpOffCylinder::kHeight;
    const Pcurve pc = pcurveOn(cyl, c, 0.0, 1.0, tol, 1e-2);
    ASSERT_TRUE(pc.problem.empty()) << pc.problem;
    ASSERT_NE(pc.curve, nullptr);
    EXPECT_EQ(as<Line2D>(pc), nullptr) << "no closed form: the general path";
    EXPECT_NEAR(pc.standOff, truth, 0.01 * truth);
    EXPECT_GE(pc.standOff, truth * (1.0 - 1e-9)) << "never below the peak";
    EXPECT_LE(pc.standOff, pc.deviation);

    const Pcurve past = pcurveOn(cyl, c, 0.0, 1.0, tol, 0.95 * truth);
    EXPECT_FALSE(past.problem.empty());
    EXPECT_GE(past.standOff, truth * (1.0 - 1e-9));
    EXPECT_NE(past.problem.find("stands"), std::string::npos) << past.problem;
}

namespace {

/// 10 - (x - at)^2 at each of @p xs, and a count of the points peakOfGap asks for between them.
struct Parabola {
    double at = 0.0;
    int asked = 0;
    double operator()(double x) {
        ++asked;
        return 10.0 - (x - at) * (x - at);
    }
    std::vector<double> sampled(const std::vector<double>& xs) const {
        std::vector<double> gaps;
        for (const double x : xs) gaps.push_back(10.0 - (x - at) * (x - at));
        return gaps;
    }
};

constexpr double kGapRounding = 4.0 * std::numeric_limits<double>::epsilon() * 10.0;

double peakOf(const std::vector<double>& xs, const std::vector<double>& gaps, Parabola& p,
              double within) {
    return peakOfGap(
        xs, gaps, [&p](double x) { return p(x); }, kGapRounding, within);
}

}  // namespace

// A peak in an end interval, 0.48 of the way from the end sample: the end sample rises only 0.04
// above the one beside it, though the peak is 0.23 above it. Its height is taken over the two
// samples on its inner side, so the peak is searched for even where it must pass 9.9 to count,
// and found to rounding. So at either end.
TEST(PeakOfGap, APeakInAnEndIntervalIsFound) {
    const std::vector<double> xs = {0, 1, 2, 3, 4};
    for (const double at : {0.48, 3.52}) {
        SCOPED_TRACE(at);
        Parabola p{at};
        EXPECT_NEAR(peakOf(xs, p.sampled(xs), p, 9.9), 10.0, 1e-13);
        EXPECT_GT(p.asked, 0);
    }
}

// Two equal samples either side of a peak are each a rise; samples taken the other way round
// find the same peak.
TEST(PeakOfGap, APlateauAndADescendingOrderFindThePeak) {
    const std::vector<double> xs = {0, 1, 2, 3, 4};
    Parabola plateau{1.5};
    const std::vector<double> flat = plateau.sampled(xs);
    ASSERT_EQ(flat[1], flat[2]);
    EXPECT_NEAR(peakOf(xs, flat, plateau, 0.0), 10.0, 1e-13);

    const std::vector<double> down = {4, 3, 2, 1, 0};
    Parabola back{2.3};
    EXPECT_NEAR(peakOf(down, back.sampled(down), back, 0.0), 10.0, 1e-13);
}

// A gap that is not a number is passed over: a peak away from it is still found, and the sample
// beside it is not searched about; what is found is a number.
TEST(PeakOfGap, AGapThatIsNotANumberIsPassedOver) {
    const std::vector<double> xs = {0, 1, 2, 3, 4, 5, 6};
    Parabola p{1.3};
    std::vector<double> gaps = p.sampled(xs);
    gaps[4] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NEAR(peakOf(xs, gaps, p, 0.0), 10.0, 1e-13);

    Parabola beside{1.3};
    std::vector<double> hidden = beside.sampled(xs);
    hidden[2] = std::numeric_limits<double>::quiet_NaN();
    const double found = peakOf(xs, hidden, beside, 0.0);
    EXPECT_TRUE(std::isfinite(found));
    EXPECT_LE(found, 10.0);
}

// A peak that cannot pass what it is measured against is not searched for: no point between the
// samples is asked for, and the largest sample is what is found. Below its reach, it is.
TEST(PeakOfGap, APeakThatCannotPassWithinIsNotSearchedFor) {
    const std::vector<double> xs = {0, 1, 2, 3, 4};
    Parabola p{2.3};
    const std::vector<double> gaps = p.sampled(xs);
    const double sampled = *std::max_element(gaps.begin(), gaps.end());
    EXPECT_EQ(peakOf(xs, gaps, p, 20.0), sampled);
    EXPECT_EQ(p.asked, 0);
    EXPECT_NEAR(peakOf(xs, gaps, p, 9.95), 10.0, 1e-13);
    EXPECT_GT(p.asked, 0);
}

// A pcurve's first sample placed from near its start (the end of the pcurve before it in a loop,
// at the vertex they share) is the point the search of the whole surface finds: a rim of a closed
// B-spline cylinder from part of the way round to past its seam, its start given a hair off, or a
// period off either way, is the same parameter line, starting in the surface's own range at the
// search's (u, v), as near as Newton's method settles, and measured alike. Given from the far side
// of the cylinder, where Newton's method lands a diameter off the point, or as no number, the
// search is made: the pcurve is the one without it, to the last bit.
TEST(Pcurve, AFirstSamplePlacedFromNearItsStartIsTheSearchesPoint) {
    const double tol = 1e-7;
    const NurbsSurface cyl = NurbsSurface::makeCylinder({1, -2, 0}, {0, 0, 1}, 1.5, 2.0);
    ASSERT_TRUE(cyl.periodicU());
    const double period = cyl.uMax() - cyl.uMin();
    const CircleCurve rim(Frame::fromAxis({1, -2, 1.2}, {0, 0, 1}), 1.5);
    const double t0 = 1.0;
    const double t1 = 1.0 + 0.9 * kTwoPi;
    const Pcurve searched = pcurveOn(cyl, rim, t0, t1, tol);
    ASSERT_NE(as<Line2D>(searched), nullptr) << searched.problem;
    const math::Vec2 start = searched.curve->evaluate(searched.start);
    for (const math::Vec2& near : {start + math::Vec2(1e-4, -1e-4), start + math::Vec2(period, 0.0),
                                   start + math::Vec2(-period, 1e-3)}) {
        SCOPED_TRACE(near.x);
        const Pcurve placed = pcurveOn(cyl, rim, t0, t1, tol, 0.0, &near);
        ASSERT_NE(as<Line2D>(placed), nullptr) << placed.problem;
        expectFollows(cyl, rim, t0, t1, placed, 2e-9);
        const math::Vec2 a = placed.curve->evaluate(placed.start);
        EXPECT_GE(a.x, cyl.uMin());
        EXPECT_LT(a.x, cyl.uMax());
        EXPECT_NEAR(a.x, start.x, 1e-12);
        EXPECT_NEAR(a.y, start.y, 1e-12);
        EXPECT_NEAR(placed.deviation, searched.deviation, 1e-12);
    }
    const auto sameBits = [](double x, double y) {
        return x == y && std::signbit(x) == std::signbit(y);
    };
    for (const math::Vec2& far : {start + math::Vec2(0.5 * period, 0.0),
                                  math::Vec2(std::numeric_limits<double>::quiet_NaN(), start.y)}) {
        const Pcurve placed = pcurveOn(cyl, rim, t0, t1, tol, 0.0, &far);
        ASSERT_NE(as<Line2D>(placed), nullptr) << placed.problem;
        for (const auto& ends :
             {std::pair{placed.start, searched.start}, std::pair{placed.end, searched.end}}) {
            const math::Vec2 p = placed.curve->evaluate(ends.first);
            const math::Vec2 q = searched.curve->evaluate(ends.second);
            EXPECT_TRUE(sameBits(p.x, q.x) && sameBits(p.y, q.y))
                << p.x << " " << p.y << " vs " << q.x << " " << q.y;
        }
        EXPECT_TRUE(sameBits(placed.deviation, searched.deviation));
    }
}

// A course that follows its curve through a sharp turn strays nowhere: the point of the curve
// nearest each of the course's is looked for all along it, not from a few even places, which can
// lie to either side of the turn.
TEST(Pcurve, AGapBesideASharpTurnIsMeasuredThere) {
    const Plane plane{Frame{}};
    const std::vector<double> knots = {0.0, 0.0, 0.51, 0.525, 0.54, 1.0, 1.0};
    const std::vector<double> weights(5, 1.0);
    const NurbsCurve curve({{0, 0, 0}, {10, 0, 0}, {10.5, 3, 0}, {11, 0, 0}, {20, 0, 0}}, weights,
                           knots, 1);
    const std::vector<double> at = {0.0, 0.2, 0.4, 0.52, 0.53, 0.6, 0.8, 1.0};
    const Nurbs2D same({{0, 0}, {10, 0}, {10.5, 3}, {11, 0}, {20, 0}}, weights, knots, 1);
    EXPECT_LT(pcurveGap(plane, same, at, curve, 1e-6).strays, 1e-9);
    // One that goes a tenth farther still reads as doing so.
    const Nurbs2D farther({{0, 0}, {10, 0}, {10.5, 3.1}, {11, 0}, {20, 0}}, weights, knots, 1);
    EXPECT_NEAR(pcurveGap(plane, farther, at, curve, 1e-6).strays, 0.1, 1e-3);
}

// A fitted course goes by its own length. In step with its curve, at the same part of the way the
// two are at one place: on round and freeform surfaces, up to a pole, either way round.
TEST(Pcurve, ACourseIsLaidOutInStepWithItsCurve) {
    const Sphere ball{tilted(), 3.0};
    const Cone cone{tilted(), 2.0, 0.4};
    // A circle of the ball that its axis does not turn about, and one through its pole.
    const math::Vec3 centre = tilted().origin;
    const Frame slanted =
        Frame::fromAxis(centre + math::Vec3(0.4, 0.8, 0.8), {0.4, 0.8, 0.8}, {1.0, 0.0, -0.5});
    const double off = (slanted.origin - centre).length();
    const CircleCurve across{slanted, std::sqrt(9.0 - off * off)};
    const math::Vec3 pole = ball.evaluate(0.0, kPi / 2);
    const math::Vec3 low = ball.evaluate(0.7, -0.4);
    const math::Vec3 side = ball.evaluate(1.9, 0.3);
    const math::Vec3 square = (low - pole).cross(side - pole).normalized();
    const math::Vec3 middle = centre + square * (pole - centre).dot(square);
    const CircleCurve through{Frame::fromAxis(middle, square, pole - middle),
                              (pole - middle).length()};
    // A straight line of the cone, by a parameter that runs quicker and quicker.
    const math::Vec3 from = cone.evaluate(1.0, 0.5);
    const math::Vec3 to = cone.evaluate(1.0, 4.0);
    const NurbsCurve quicker({from, from + (to - from) * 0.1, to}, {1, 1, 1}, {0, 0, 0, 1, 1, 1},
                             2);
    struct Case {
        const char* what;
        const Surface& surface;
        const Curve3& curve;
        double t0, t1;
    };
    const std::vector<Case> cases = {{"a circle of a ball", ball, across, 0.3, 0.3 + kTwoPi},
                                     {"the other way", ball, across, 5.0, 1.0},
                                     {"from a pole", ball, through, 0.0, 2.0},
                                     {"to a pole", ball, through, 2.0, 0.0},
                                     {"quicker and quicker", cone, quicker, 0.0, 1.0},
                                     {"and back", cone, quicker, 0.9, 0.2}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        const Pcurve fitted = pcurveOn(c.surface, c.curve, c.t0, c.t1, 1e-9);
        ASSERT_TRUE(fitted.problem.empty()) << fitted.problem;
        const auto apart = [&](const Pcurve& pc, double f) {
            const math::Vec2 uv = pc.curve->evaluate(pc.start + f * (pc.end - pc.start));
            return (c.surface.evaluate(uv.x, uv.y) - c.curve.evaluate(c.t0 + f * (c.t1 - c.t0)))
                .length();
        };
        double before = 0.0;
        for (int i = 0; i <= 500; ++i) before = std::max(before, apart(fitted, i / 500.0));
        EXPECT_GT(before, 1e-3);
        const Pcurve laid = pcurveInStep(c.surface, fitted, c.curve, c.t0, c.t1, 1e-8);
        ASSERT_TRUE(laid.problem.empty()) << laid.problem;
        EXPECT_EQ(laid.start, c.t0);
        EXPECT_EQ(laid.end, c.t1);
        for (int i = 0; i <= 500; ++i) EXPECT_LE(apart(laid, i / 500.0), 1.2e-8) << i;
        const math::Vec2 start = fitted.curve->evaluate(fitted.start);
        const math::Vec2 end = fitted.curve->evaluate(fitted.end);
        EXPECT_NEAR((laid.curve->evaluate(c.t0) - start).length(), 0.0, 1e-12);
        EXPECT_NEAR((laid.curve->evaluate(c.t1) - end).length(), 0.0, 1e-12);
        // And that one is in step.
        EXPECT_EQ(pcurveInStep(c.surface, laid, c.curve, c.t0, c.t1, 1e-8).curve, laid.curve);
    }
}

// A curve that stands off its surface, as another program's may by a hundredth of a millimetre,
// has its course where the surface is nearest it. As the surface bends away under it that place
// moves at a rate of its own, and by the right one a few cubics follow it.
TEST(Pcurve, ACourseInStepWithACurveOffItsSurfaceTakesFewCubics) {
    const Cylinder rod{tilted(), 5.0};
    const Sphere ball{tilted(), 5.0};
    const Torus ring{tilted(), 9.0, 5.0};
    for (const Surface* s : std::initializer_list<const Surface*>{&rod, &ball, &ring}) {
        SCOPED_TRACE(static_cast<int>(s->kind()));
        // A wave about it, up to 0.1 out of it and in it.
        std::vector<math::Vec3> points;
        std::vector<double> knots(4, 0.0);
        constexpr int kPoints = 14;
        for (int i = 0; i < kPoints; ++i) {
            const double u = 0.2 + 0.15 * i;
            const double v = 0.3 + 0.2 * std::sin(0.8 * i);
            const SurfaceDerivatives d = s->derivatives(u, v);
            points.push_back(d.point + d.du.cross(d.dv).normalized() * (i % 2 == 0 ? 0.1 : -0.1));
            if (i > 3) knots.push_back((i - 3.0) / (kPoints - 3));
        }
        knots.insert(knots.end(), 4, 1.0);
        const NurbsCurve wave(points, std::vector<double>(points.size(), 1.0), knots, 3);
        const Pcurve fitted = pcurveOn(*s, wave, 0.0, 1.0, 0.2);
        ASSERT_TRUE(fitted.problem.empty()) << fitted.problem;
        std::size_t before = 0;
        for (const double tolerance : {1e-5, 1e-7, 1e-9}) {
            SCOPED_TRACE(tolerance);
            const Pcurve laid = pcurveInStep(*s, fitted, wave, 0.0, 1.0, tolerance);
            ASSERT_TRUE(laid.problem.empty()) << laid.problem;
            const auto* spline = as<Nurbs2D>(laid);
            ASSERT_NE(spline, nullptr);
            const std::size_t count = spline->curve().controlPoints().size();
            // A hundredth of the error is a cubic's at a third of its length.
            if (before > 0) {
                EXPECT_LE(count, 5 * before);
            }
            before = count;
            for (int i = 1; i < 500; ++i) {
                const double t = i / 500.0;
                const math::Vec2 uv = laid.curve->evaluate(t);
                const SurfaceDerivatives d = s->derivatives(uv.x, uv.y);
                const math::Vec3 off = wave.evaluate(t) - d.point;
                EXPECT_LE(std::hypot(off.dot(d.du.normalized()), off.dot(d.dv.normalized())),
                          3.0 * tolerance)
                    << t;
            }
        }
    }
}

// An exact course is in step as it is; one of another curve is no course of this one.
TEST(Pcurve, OnlyACourseOfItsCurveIsLaidOutInStep) {
    const Cylinder rod{tilted(), 2.0};
    const Frame up{rod.evaluate(0.0, 1.5) - tilted().x * 2.0, tilted().x, tilted().y, tilted().z};
    const CircleCurve rim{up, 2.0};
    const Pcurve exact = pcurveOn(rod, rim, 0.5, 4.0, 1e-9);
    ASSERT_NE(as<Line2D>(exact), nullptr);
    EXPECT_EQ(pcurveInStep(rod, exact, rim, 0.5, 4.0, 1e-9).curve, exact.curve);
    // One that is right at even places and strays between them is not in step.
    const EllipseCurve cut{{tilted().origin, (tilted().x + tilted().z) * std::sqrt(0.5), tilted().y,
                            (tilted().z - tilted().x) * std::sqrt(0.5)},
                           2.0 * std::sqrt(2.0),
                           2.0};
    std::vector<math::Vec2> points;
    std::vector<double> knots = {0.0};
    constexpr int kSpans = 128;
    for (int i = 0; i <= kSpans; ++i) {
        const double t = kTwoPi * i / kSpans;
        points.push_back({t, 2.0 * std::cos(t)});
        knots.push_back(t);
    }
    knots.push_back(kTwoPi);
    const std::vector<double> weights(points.size(), 1.0);
    const Pcurve chords{
        std::make_shared<Nurbs2D>(points, weights, knots, 1), 0.0, kTwoPi, 0.0, 0.0, ""};
    const Pcurve laid = pcurveInStep(rod, chords, cut, 0.0, kTwoPi, 1e-5);
    ASSERT_NE(laid.curve, nullptr);
    for (int i = 0; i <= 1000; ++i) {
        const double t = kTwoPi * i / 1000;
        const math::Vec2 uv = laid.curve->evaluate(t);
        EXPECT_LE((rod.evaluate(uv.x, uv.y) - cut.evaluate(t)).length(), 1.2e-5) << i;
    }
    // Half the way does not come to its end.
    const Pcurve half = pcurveInStep(rod, exact, rim, 0.5, 2.0, 1e-9);
    EXPECT_EQ(half.curve, nullptr);
    EXPECT_FALSE(half.problem.empty());
    EXPECT_EQ(pcurveInStep(rod, exact, rim, 0.5, 0.5, 1e-9).curve, nullptr);
    EXPECT_EQ(pcurveInStep(rod, Pcurve{}, rim, 0.5, 4.0, 1e-9).curve, nullptr);
}

// A course moved in its surface's (u, v) is the same course there, whatever its kind.
TEST(Pcurve, AShiftedCourseIsTheSameCourseElsewhere) {
    const math::Vec2 by{kTwoPi, -0.5};
    const std::vector<std::shared_ptr<const Curve2D>> courses = {
        std::make_shared<Line2D>(math::Vec2{1, 2}, math::Vec2{3, -1}),
        std::make_shared<Arc2D>(math::Vec2{1, 2}, 3.0, 0.4, 2.2),
        std::make_shared<Circle2D>(math::Vec2{1, 2}, 3.0),
        std::make_shared<Nurbs2D>(std::vector<math::Vec2>{{0, 0}, {1, 2}, {3, 1}},
                                  std::vector<double>{1.0, 0.4, 2.0},
                                  std::vector<double>{0, 0, 0, 1, 1, 1}, 2)};
    for (const auto& course : courses) {
        const auto moved = shiftedPcurve(*course, by);
        ASSERT_NE(moved, nullptr);
        EXPECT_EQ(moved->tMin(), course->tMin());
        EXPECT_EQ(moved->tMax(), course->tMax());
        for (int i = 0; i <= 10; ++i) {
            const double t = course->tMin() + (course->tMax() - course->tMin()) * i / 10.0;
            const math::Vec2 gap = moved->evaluate(t) - course->evaluate(t) - by;
            EXPECT_NEAR(gap.length(), 0.0, 1e-12);
        }
    }
}
