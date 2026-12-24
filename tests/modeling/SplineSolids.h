#pragma once

// Solids with B-spline faces, as another system's file gives them: prisms over a ring of curves.

#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "PoleSolids.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::spline_solids {

/// The smooth closed cubic that @p control points draw in, one span to each, at height @p z.
inline std::shared_ptr<geo::NurbsCurve> closedCubic(const std::vector<math::Vec2>& control,
                                                    double z) {
    const std::size_t n = control.size();
    std::vector<math::Vec3> points;
    points.reserve(n + 3);
    for (std::size_t i = 0; i < n + 3; ++i) {
        points.emplace_back(control[i % n].x, control[i % n].y, z);
    }
    std::vector<double> knots;
    knots.reserve(n + 7);
    for (std::size_t i = 0; i < n + 7; ++i) knots.push_back(static_cast<double>(i) - 3.0);
    const geo::NurbsCurve open(points, std::vector<double>(points.size(), 1.0), knots, 3);
    return std::make_shared<geo::NurbsCurve>(open.segment(open.tMin(), open.tMax()));
}

/// The cubic of @p control points from the first to the last, at height @p z.
inline std::shared_ptr<geo::NurbsCurve> openCubic(const std::vector<math::Vec2>& control,
                                                  double z) {
    const std::size_t n = control.size();
    std::vector<math::Vec3> points;
    points.reserve(n);
    for (const math::Vec2& p : control) points.emplace_back(p.x, p.y, z);
    std::vector<double> knots(4, 0.0);
    for (std::size_t i = 4; i < n; ++i) knots.push_back(static_cast<double>(i) - 3.0);
    knots.insert(knots.end(), 4, static_cast<double>(n) - 3.0);
    return std::make_shared<geo::NurbsCurve>(points, std::vector<double>(n, 1.0), knots, 3);
}

/// One side of a prism's base: a curve in the plane z = const, over a range.
struct Side {
    std::shared_ptr<const geo::Curve3> curve;
    double from, to;
};

/// What the ring @p base of curves, counter-clockwise seen from above, sweeps @p height up: a
/// flat side over a line and a B-spline one over a B-spline, "side:<k>", "bottom" and "top".
inline std::unique_ptr<topo::Solid> prismOver(const std::vector<Side>& base, double height,
                                              const std::string& name) {
    const math::Vec3 up(0.0, 0.0, height);
    const std::size_t n = base.size();
    pole_solids::Assembly as;
    std::vector<topo::Vertex*> low;
    std::vector<topo::Vertex*> high;
    std::vector<std::shared_ptr<const geo::Curve3>> raised;
    low.reserve(n);
    high.reserve(n);
    raised.reserve(n);
    for (const Side& s : base) {
        const math::Vec3 at = s.curve->evaluate(s.from);
        low.push_back(as.vertex(at));
        high.push_back(as.vertex(at + up));
        raised.push_back(s.curve->transformed(math::Mat4::translation(up)));
    }
    // A half-edge along @p curve on @p surface, one way or the other.
    const auto along = [&](topo::Vertex* origin, const geo::Surface& surface,
                           const geo::Curve3& curve, double from, double to) {
        const geo::Pcurve course = geo::pcurveOn(surface, curve, from, to, 1e-9);
        topo::HalfEdge* h = as.halfEdge(origin, course.curve);
        h->pcurveStart = course.start;
        h->pcurveEnd = course.end;
        return h;
    };
    const math::Vec3 corner = low.front()->point;
    const auto floor = std::make_shared<geo::Plane>(
        geo::Frame::fromAxis(corner, {0.0, 0.0, -1.0}, {1.0, 0.0, 0.0}));
    const auto ceiling = std::make_shared<geo::Plane>(
        geo::Frame::fromAxis(corner + up, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}));
    topo::Face* bottom = as.face(name + "/bottom", floor);
    topo::Face* top = as.face(name + "/top", ceiling);
    std::vector<topo::HalfEdge*> under(n);
    std::vector<topo::HalfEdge*> over(n);
    std::vector<topo::HalfEdge*> rising(n);
    std::vector<topo::HalfEdge*> falling(n);
    for (std::size_t k = 0; k < n; ++k) {
        const Side& s = base[k];
        const std::size_t next = (k + 1) % n;
        std::shared_ptr<const geo::Surface> surface;
        double u0 = 0.0;
        double u1 = 0.0;
        double v1 = 1.0;
        if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(s.curve.get())) {
            surface =
                std::make_shared<geo::NurbsSurface>(geo::NurbsSurface::makeExtrusion(*spline, up));
            u0 = s.from;
            u1 = s.to;
        } else {
            const math::Vec3 way = low[next]->point - low[k]->point;
            surface = std::make_shared<geo::Plane>(
                geo::Frame::fromAxis(low[k]->point, way.cross(up).normalized(), way.normalized()));
            u1 = way.length();
            v1 = height;
        }
        topo::Face* side = as.face(name + "/side:" + std::to_string(k), surface);
        topo::HalfEdge* out = as.line(low[k], {u0, 0.0}, {u1, 0.0});
        rising[k] = as.line(low[next], {u1, 0.0}, {u1, v1});
        topo::HalfEdge* back = as.line(high[next], {u1, v1}, {u0, v1});
        falling[k] = as.line(high[k], {u0, v1}, {u0, 0.0});
        as.loop(side, {out, rising[k], back, falling[k]});
        under[k] = along(low[next], *floor, *s.curve, s.to, s.from);
        over[k] = along(high[k], *ceiling, *raised[k], s.from, s.to);
        as.edge(out, under[k], s.curve, s.from, s.to);
        as.edge(over[k], back, raised[k], s.from, s.to);
    }
    as.loop(bottom, {under.rbegin(), under.rend()});
    as.loop(top, over);
    for (std::size_t k = 0; k < n; ++k) as.straight(rising[k], falling[(k + 1) % n]);
    return as.take();
}

/// The prism whose base the cubic of @p control points draws at height @p z from the first of them
/// to the last, and a straight line back: its flat side meets the smooth one at two edges.
inline std::unique_ptr<topo::Solid> bowPrism(const std::vector<math::Vec2>& control, double z,
                                             double height, const std::string& name) {
    const auto bow = openCubic(control, z);
    const math::Vec3 from = bow->evaluate(bow->tMax());
    const math::Vec3 way = bow->evaluate(bow->tMin()) - from;
    const auto line = std::make_shared<geo::LineCurve>(from, way.normalized());
    return prismOver({{bow, bow->tMin(), bow->tMax()}, {line, 0.0, way.length()}}, height, name);
}

/// The prism whose base the closed cubic of @p control points draws at height @p z.
inline std::unique_ptr<topo::Solid> smoothPrism(const std::vector<math::Vec2>& control, double z,
                                                double height, const std::string& name) {
    const auto ring = closedCubic(control, z);
    return prismOver({{ring, ring->tMin(), ring->tMax()}}, height, name);
}

}  // namespace hz::spline_solids
