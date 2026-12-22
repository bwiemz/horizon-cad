// Fuzz target: the intersection of two surfaces. The bytes decode to a tolerance, whether the
// closed forms are used, and two surfaces with their boxes: each a plane, a cylinder, a cone, a
// sphere or a torus with a frame and radii, or a NURBS of degree <= 3 and <= 6 x 6 control points,
// all finite and of modest size, so the fuzzer explores geometry and not overflow. Any input may be
// refused (a non-empty `problem`); when it is not, every branch and point must be finite, lie on
// both surfaces within the tolerance it carries, and stay in the boxes. A violation aborts.
//
// generate_seeds.cpp writes the seeds in this order of bytes.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <numbers>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::Interval;
using hz::geo::Surface;
using hz::geo::intersect::UvBox;
using hz::math::Vec2;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;

/// Reads bytes in order; past the end, zeros.
struct Reader {
    const uint8_t* data;
    size_t size;
    size_t pos = 0;

    uint8_t byte() { return pos < size ? data[pos++] : uint8_t{0}; }
    int upTo(int n) { return byte() % n; }
    uint16_t word() {
        const auto lo = static_cast<uint16_t>(byte());
        const auto hi = static_cast<uint16_t>(byte());
        return static_cast<uint16_t>(lo | (hi << 8));
    }
    /// A coordinate in [-8, 8), in steps of 1/4096.
    double coordinate() { return static_cast<double>(static_cast<int16_t>(word())) / 4096.0; }
    /// A part in (0, 1], in steps of 1/65536.
    double part() { return (static_cast<double>(word()) + 1.0) / 65536.0; }
    /// A direction's component in [-1, 1).
    double component() { return static_cast<double>(static_cast<int8_t>(byte())) / 128.0; }
    Vec3 point() {
        const double x = coordinate();
        const double y = coordinate();
        return {x, y, coordinate()};
    }
    Vec3 direction() {
        const double x = component();
        const double y = component();
        return {x, y, component()};
    }
};

struct Face {
    std::shared_ptr<const Surface> s;
    UvBox box;
};

/// The part of @p range that starts at the fraction @p from of it and takes @p of what is left.
Interval partOf(const Interval& range, double from, double of) {
    const double width = range.max - range.min;
    const double start = range.min + 0.999 * from * width;
    return {start, start + of * (range.max - start)};
}

std::shared_ptr<const Surface> nurbs(Reader& in) {
    const int degreeU = 1 + in.upTo(3);
    const int degreeV = 1 + in.upTo(3);
    const int countU = degreeU + 1 + in.upTo(6 - degreeU);
    const int countV = degreeV + 1 + in.upTo(6 - degreeV);
    const bool rational = in.upTo(2) == 1;
    const auto knots = [&](int degree, int count) {
        std::vector<double> inner;
        for (int i = 0; i < count - degree - 1; ++i) inner.push_back((in.byte() + 1.0) / 257.0);
        std::sort(inner.begin(), inner.end());
        std::vector<double> all(static_cast<size_t>(degree) + 1, 0.0);
        all.insert(all.end(), inner.begin(), inner.end());
        all.insert(all.end(), static_cast<size_t>(degree) + 1, 1.0);
        return all;
    };
    const std::vector<double> knotsU = knots(degreeU, countU);
    const std::vector<double> knotsV = knots(degreeV, countV);
    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (int i = 0; i < countU; ++i) {
        points.emplace_back();
        weights.emplace_back();
        for (int j = 0; j < countV; ++j) {
            points.back().push_back(in.point());
            weights.back().push_back(rational ? (in.byte() + 1.0) / 64.0 : 1.0);
        }
    }
    return std::make_shared<hz::geo::NurbsSurface>(points, weights, knotsU, knotsV, degreeU,
                                                   degreeV);
}

Face face(Reader& in) {
    const int kind = in.upTo(6);
    Face f;
    if (kind == 5) {
        f.s = nurbs(in);
        const double fromU = in.part();
        const double ofU = in.part();
        const double fromV = in.part();
        f.box = {partOf(f.s->uRange(), fromU, ofU), partOf(f.s->vRange(), fromV, in.part())};
        return f;
    }
    const Vec3 origin = in.point();
    Vec3 axis = in.direction();
    if (!(axis.length() > 0.0)) axis = {0.0, 0.0, 1.0};
    const hz::geo::Frame frame = hz::geo::Frame::fromAxis(origin, axis, in.direction());
    const double r1 = 4.0 * in.part();
    const double r2 = in.part();
    const double turn = in.coordinate();
    const Interval round{turn, turn + 2.0 * kPi * in.part()};
    const double low = in.coordinate();
    const double high = in.part();
    const Interval along{low, low + 8.0 * high};
    switch (kind) {
        case 0:
            f.s = std::make_shared<hz::geo::Plane>(frame);
            f.box = {{turn, turn + 4.0 * r1}, along};
            break;
        case 1:
            f.s = std::make_shared<hz::geo::Cylinder>(frame, r1);
            f.box = {round, along};
            break;
        case 2:
            f.s = std::make_shared<hz::geo::Cone>(frame, r1, 0.01 + 1.5 * r2);
            f.box = {round, along};
            break;
        case 3:
            f.s = std::make_shared<hz::geo::Sphere>(frame, r1);
            f.box = {round, partOf({-0.5 * kPi, 0.5 * kPi}, (low + 8.0) / 16.0, high)};
            break;
        default:
            f.s = std::make_shared<hz::geo::Torus>(frame, r1, r1 * r2);
            f.box = {round, {low, low + 2.0 * kPi * high}};
            break;
    }
    return f;
}

[[noreturn]] void fail(const char* what) {
    std::fprintf(stderr, "%s\n", what);
    std::abort();
}

double largest(const Vec3& p) {
    return std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
}

/// The rounding of a place computed twice by different ways.
double rounding(const Vec3& p) {
    return 1e-13 * (1.0 + largest(p));
}

/// Whether @p uv is in the box, or past it by no more than @p tol of the surface.
bool inBox(const Face& f, const Vec2& uv, double tol) {
    const hz::geo::SurfaceDerivatives d = f.s->derivatives(uv.x, uv.y);
    const auto within = [&](double x, const Interval& r, double speed, bool periodic,
                            const Interval& natural) {
        // On a pole any value will do.
        if (!(speed > 1e-6)) return true;
        const double slack = 1.01 * tol / speed + 1e-9;
        double y = x;
        if (periodic) {
            const double period = natural.max - natural.min;
            y += std::round((0.5 * (r.min + r.max) - x) / period) * period;
        }
        return y >= r.min - slack && y <= r.max + slack;
    };
    return within(uv.x, f.box.u, d.du.length(), f.s->periodicU(), f.s->uRange()) &&
           within(uv.y, f.box.v, d.dv.length(), f.s->periodicV(), f.s->vRange());
}

bool finite(const Vec2& uv, const Vec3& p) {
    return std::isfinite(uv.x) && std::isfinite(uv.y) && std::isfinite(p.x) && std::isfinite(p.y) &&
           std::isfinite(p.z);
}

/// @p p, whose foot is by @p near, is on the surface to within @p most. A NURBS surface's own
/// search for the foot may settle for another place on one bent double, so its foot is sought from
/// @p near too: either proves it on.
void checkOn(const Face& f, const Vec3& p, const Vec2& near, double most, double tol) {
    if (!finite(near, p)) fail("a place is not finite");
    const auto on = [&](const Vec2& uv) {
        return (f.s->evaluate(uv.x, uv.y) - p).length() <= most + 1e-3 * tol + rounding(p);
    };
    if (const auto* patch = dynamic_cast<const hz::geo::NurbsSurface*>(f.s.get())) {
        const auto uv = patch->project(p, near.x, near.y);
        if (on({uv.first, uv.second})) return;
    }
    if (!on(f.s->invert(p))) fail("a place is off its surface");
}

/// The pcurve's point at @p uv is in the box and on the curve to within @p most.
void checkPcurve(const Face& f, const hz::geo::Curve3& curve, const Vec2& uv, double most,
                 double tol) {
    const Vec3 p = f.s->evaluate(uv.x, uv.y);
    if (!finite(uv, p)) fail("a pcurve is not finite");
    if (!inBox(f, uv, tol)) fail("a pcurve is outside its box");
    const double off = (curve.evaluate(curve.closestParameter(p)) - p).length();
    if (!(off <= most + 1e-3 * tol + rounding(p))) fail("a pcurve is off its curve");
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    Reader in{data, size};
    const int flags = in.byte();
    hz::geo::intersect::Options options;
    options.closedForms = flags % 2 == 0;
    hz::math::ModelTolerance tol;
    tol.linear = std::pow(10.0, -7.0 + (flags / 2) % 4);
    Face a;
    Face b;
    try {
        a = face(in);
        b = face(in);
    } catch (const std::exception&) {
        return 0;  // no surface
    }

    const hz::geo::intersect::SurfaceIntersection r =
        hz::geo::intersect::intersect(a.s, a.box, b.s, b.box, tol, options);
    if (!r.problem.empty()) return 0;

    for (const hz::geo::intersect::Branch& br : r.branches) {
        if (!br.curve || !br.onA.curve || !br.onB.curve) fail("a branch without its curves");
        if (!std::isfinite(br.t0) || !std::isfinite(br.t1) || !(br.t0 < br.t1)) {
            fail("a branch without a range");
        }
        const Vec3 start = br.curve->evaluate(br.t0);
        const double across = (br.curve->evaluate(0.5 * (br.t0 + br.t1)) - start).length();
        for (const double t : {br.t0, br.t1}) {
            const double speed = br.curve->derivatives(t).d1.length();
            if (!(speed * (br.t1 - br.t0) > 1e-3 * across)) fail("a branch stands still at an end");
        }
        if (!(br.tolerance <= tol.linear * (1.0 + 1e-6) + rounding(start))) {
            fail("a branch past the tolerance");
        }
        constexpr int kSamples = 16;
        for (int i = 0; i <= kSamples; ++i) {
            const double f = static_cast<double>(i) / kSamples;
            const Vec3 p = br.curve->evaluate(br.t0 + (br.t1 - br.t0) * f);
            for (const bool onA : {true, false}) {
                const hz::geo::Pcurve& pc = onA ? br.onA : br.onB;
                const Vec2 uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * f);
                checkOn(onA ? a : b, p, uv, br.tolerance, tol.linear);
                checkPcurve(onA ? a : b, *br.curve, uv, br.tolerance, tol.linear);
            }
        }
        const auto endsAt = [&](int point, double t) {
            if (point < 0) return;
            if (static_cast<size_t>(point) >= r.points.size()) fail("a branch's end has no point");
            const Vec3 p = br.curve->evaluate(t);
            if (!((r.points[static_cast<size_t>(point)].point - p).length() <= rounding(p))) {
                fail("a branch does not end at its point");
            }
        };
        endsAt(br.startPoint, br.t0);
        endsAt(br.endPoint, br.t1);
    }
    for (const hz::geo::intersect::SurfacePoint& p : r.points) {
        if (!(p.tolerance <= tol.linear * (1.0 + 1e-6) + rounding(p.point))) {
            fail("a point past the tolerance");
        }
        for (const bool onA : {true, false}) {
            const Face& f = onA ? a : b;
            const Vec2& uv = onA ? p.onA : p.onB;
            if (!finite(uv, p.point)) fail("a point is not finite");
            if (!inBox(f, uv, tol.linear)) fail("a point is outside its box");
            if (!((f.s->evaluate(uv.x, uv.y) - p.point).length() <=
                  p.tolerance + 1e-3 * tol.linear + rounding(p.point))) {
                fail("a point is off its surface");
            }
        }
    }
    for (const hz::geo::intersect::Overlap& o : r.overlaps) {
        for (const UvBox& box : {o.onA, o.onB}) {
            if (!(box.u.min < box.u.max) || !(box.v.min < box.v.max)) fail("an empty overlap");
        }
    }
    return 0;
}
