// The four consumers of CurveKind accept an IntersectionCurve (exact kernel, stage 4): the exact
// validator measures it through evaluate, and the STEP writer writes its fit as a B-spline.
// (Faceting and pcurveOn take it as a NURBS-evaluating curve and on their general path.)

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace {

namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::io::StepFormat;
using hz::math::Vec2;
using hz::math::Vec3;

std::unique_ptr<topo::Solid> box() {
    return hz::model::exact::makeBox(geo::Frame{}, 4.0, 3.0, 2.0);
}

/// A straight edge of @p solid whose two faces are both exact.
topo::Edge& aStraightEdge(topo::Solid& solid) {
    for (topo::Edge& e : solid.edges()) {
        if (e.alive && e.exactCurve && e.halfEdge->face->exactSurface &&
            e.halfEdge->twin->face->exactSurface) {
            return e;
        }
    }
    ADD_FAILURE() << "no edge with an exact curve and two exact faces";
    return solid.edges().front();
}

/// @p e's exact curve replaced by an IntersectionCurve of its two faces' surfaces: a degree-1 fit
/// from the edge's own curve over the edge's range, its pcurves the surfaces' inversions of the
/// ends, all at the edge's own parameters.
void makeItAnIntersectionCurve(topo::Edge& e) {
    const auto a = e.halfEdge->face->exactSurface;
    const auto b = e.halfEdge->twin->face->exactSurface;
    const double lo = std::min(e.curveStart, e.curveEnd);
    const double hi = std::max(e.curveStart, e.curveEnd);
    const Vec3 p0 = e.exactCurve->evaluate(lo);
    const Vec3 p1 = e.exactCurve->evaluate(hi);
    const auto fit =
        std::make_shared<geo::NurbsCurve>(std::vector<Vec3>{p0, p1}, std::vector<double>{1.0, 1.0},
                                          std::vector<double>{lo, lo, hi, hi}, 1);
    const auto pcurve = [&](const geo::Surface& s) {
        return std::make_shared<geo::Nurbs2D>(std::vector<Vec2>{s.invert(p0), s.invert(p1)},
                                              std::vector<double>{1.0, 1.0},
                                              std::vector<double>{lo, lo, hi, hi}, 1);
    };
    e.exactCurve = std::make_shared<geo::IntersectionCurve>(a, b, fit, pcurve(*a), pcurve(*b), 0.0);
}

size_t count(const std::string& text, const std::string& what) {
    size_t n = 0;
    for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) ++n;
    return n;
}

}  // namespace

TEST(ExactValidator, AcceptsAnIntersectionCurveEdge) {
    auto solid = box();
    ASSERT_TRUE(topo::validateExact(*solid, topo::exactTolerance(*solid)).empty());
    makeItAnIntersectionCurve(aStraightEdge(*solid));
    ASSERT_EQ(aStraightEdge(*solid).exactCurve->kind(), geo::CurveKind::Intersection);
    const auto issues = topo::validateExact(*solid, topo::exactTolerance(*solid));
    EXPECT_TRUE(issues.empty()) << (issues.empty() ? "" : issues.front().detail);
}

TEST(StepExport, WritesAnIntersectionCurveAsItsFit) {
    auto solid = box();
    const std::string before = StepFormat::toString({solid.get()});
    ASSERT_EQ(count(before, "B_SPLINE_CURVE_WITH_KNOTS"), 0u);

    topo::Edge& edge = aStraightEdge(*solid);
    makeItAnIntersectionCurve(edge);
    const Vec3 start = edge.halfEdge->origin->point;
    const Vec3 end = edge.halfEdge->twin->origin->point;
    const std::string text = StepFormat::toString({solid.get()});
    EXPECT_EQ(count(text, "B_SPLINE_CURVE_WITH_KNOTS"), 1u);

    // Read back, the solid is the box again and the edge on the fit runs between its vertices.
    const auto back = StepFormat::fromString(text);
    ASSERT_EQ(back.size(), 1u) << StepFormat::lastError();
    bool found = false;
    for (const topo::Edge& e : back[0]->edges()) {
        if (!e.alive || !e.exactCurve) continue;
        const Vec3 a = e.halfEdge->origin->point;
        const Vec3 b = e.halfEdge->twin->origin->point;
        const bool sameEdge = ((a - start).length() <= 1e-9 && (b - end).length() <= 1e-9) ||
                              ((a - end).length() <= 1e-9 && (b - start).length() <= 1e-9);
        if (!sameEdge) continue;
        found = true;
        for (int i = 0; i <= 10; ++i) {
            const double t = e.curveStart + (e.curveEnd - e.curveStart) * i / 10.0;
            const Vec3 p = e.exactCurve->evaluate(t);
            const Vec3 along = end - start;
            const double s = std::clamp((p - start).dot(along) / along.dot(along), 0.0, 1.0);
            EXPECT_LE((p - (start + along * s)).length(), 1e-9);
        }
    }
    EXPECT_TRUE(found);
    EXPECT_TRUE(topo::validateExact(*back[0], topo::exactTolerance(*back[0])).empty());
}
