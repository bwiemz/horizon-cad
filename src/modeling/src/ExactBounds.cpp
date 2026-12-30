#include "horizon/modeling/ExactBounds.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <string>
#include <vector>

#include "exactboolean/Extents.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Outline.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec2;
using math::Vec3;

namespace {

/// The places looked at in each span of an outline for where it turns back.
constexpr int kLooks = 12;
/// How often the stretch between two of them is halved to find it.
constexpr int kTurnHalvings = 60;
/// What a box may be too small by, of the size of the part, before a face is looked at.
constexpr double kNear = 1e-10;

std::array<double, 3> of(const Vec3& p) {
    return {p.x, p.y, p.z};
}

/// Whether @p box reaches past @p by, along any axis, by more than @p slack.
bool reachesPast(const BoundingBox& box, const BoundingBox& by, double slack) {
    const std::array<double, 3> low = of(box.min() - by.min());
    const std::array<double, 3> high = of(box.max() - by.max());
    return std::any_of(low.begin(), low.end(), [&](double d) { return d < -slack; }) ||
           std::any_of(high.begin(), high.end(), [&](double d) { return d > slack; });
}

/// The box of the curves that @p face ends at.
BoundingBox edgesOf(const FaceDomain& face) {
    BoundingBox box;
    for (const FaceSide& side : face.sides) {
        box.expand(curveBounds(*side.edge->exactCurve, side.edge->curveStart, side.edge->curveEnd));
    }
    return box;
}

/// Whether every place of @p own lies on a straight line of it from one end of the surface to the
/// other: then nothing inside a face of it reaches farther than its edges do.
bool isRuled(const geo::NurbsSurface& own) {
    const auto isOneLine = [](int degree, std::size_t points) {
        return degree == 1 && points == 2;
    };
    return isOneLine(own.degreeU(), static_cast<std::size_t>(own.controlPointCountU())) ||
           isOneLine(own.degreeV(), static_cast<std::size_t>(own.controlPointCountV()));
}

/// Takes the places of @p face, a face of a ball or a ring, that look along an axis into @p box, or
/// the tip of a cone.
void addTurns(const FaceDomain& face, double tolerance, BoundingBox& box) {
    const geo::Surface& surface = *face.face->exactSurface;
    const auto add = [&](const Vec3& at) {
        // A ring whose tube reaches over its axis has no surface beyond that.
        const Vec2 uv = surface.invert(at);
        if ((surface.evaluate(uv.x, uv.y) - at).length() > tolerance) return;
        if (pointInFace(face, uv, tolerance) != Where::Outside) box.expand(at);
    };
    if (const auto* cone = dynamic_cast<const geo::Cone*>(&surface)) {
        add(cone->frame().origin -
            cone->frame().z * (cone->radius() / std::tan(cone->halfAngle())));
        return;
    }
    const std::array<Vec3, 3> axes = {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1)};
    for (const Vec3& axis : axes) {
        if (const auto* ball = dynamic_cast<const geo::Sphere*>(&surface)) {
            for (const double way : {-1.0, 1.0}) {
                add(ball->frame().origin + axis * (way * ball->radius()));
            }
        } else if (const auto* ring = dynamic_cast<const geo::Torus*>(&surface)) {
            const geo::Frame& frame = ring->frame();
            Vec3 out = axis - frame.z * axis.dot(frame.z);
            // Along its own axis a ring looks that way all along a circle: one place of it will do,
            // since a face that has only some of the circle ends on it.
            out = out.length() > 1e-9 ? out / out.length() : frame.x;
            for (const double side : {-1.0, 1.0}) {
                for (const double way : {-1.0, 1.0}) {
                    add(frame.origin + out * (side * ring->majorRadius()) +
                        axis * (way * ring->minorRadius()));
                }
            }
        }
    }
}

/// Takes into @p box the places on @p outline, of @p face, where it turns back along @p axis.
void addTurnsOf(const geo::Outline& outline, const FaceDomain& face, const Vec3& axis,
                double tolerance, BoundingBox& box) {
    const auto rise = [&](double t) { return outline.curve->derivatives(t).d1.dot(axis); };
    const auto add = [&](double t) {
        const Vec2 uv = outline.at(*face.face->exactSurface, t);
        if (pointInFace(face, uv, tolerance) != Where::Outside) {
            box.expand(outline.curve->evaluate(t));
        }
    };
    std::vector<double> knots{outline.t0, outline.t1};
    if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(outline.curve.get())) {
        for (const double knot : spline->knots()) {
            if (knot > outline.t0 && knot < outline.t1) knots.push_back(knot);
        }
        std::sort(knots.begin(), knots.end());
        knots.erase(std::unique(knots.begin(), knots.end()), knots.end());
    }
    add(outline.t0);
    for (std::size_t k = 0; k + 1 < knots.size(); ++k) {
        double from = knots[k];
        double before = rise(from);
        for (int i = 1; i <= kLooks; ++i) {
            const double to = knots[k] + (knots[k + 1] - knots[k]) * i / kLooks;
            const double after = rise(to);
            if ((before > 0.0) != (after > 0.0)) {
                double lo = from;
                double hi = to;
                for (int n = 0; n < kTurnHalvings; ++n) {
                    const double middle = 0.5 * (lo + hi);
                    ((rise(middle) > 0.0) == (before > 0.0) ? lo : hi) = middle;
                }
                add(0.5 * (lo + hi));
            }
            from = to;
            before = after;
        }
    }
}

/// Takes into @p box how far @p face, of a B-spline surface, reaches: where it turns back along an
/// axis it is seen edge on from every way square to that, so it is on two outlines of it.
void addOutlines(const FaceDomain& face, const math::ModelTolerance& tolerance, BoundingBox& box) {
    const Vec3 x(1, 0, 0);
    const Vec3 y(0, 1, 0);
    const Vec3 z(0, 0, 1);
    struct Look {
        Vec3 from;
        std::vector<Vec3> along;
    };
    for (const Look& look : {Look{y, {x, z}}, Look{x, {y}}}) {
        const geo::Outlines seen =
            geo::outlinesOf(*face.face->exactSurface, face.box, look.from, tolerance);
        if (!seen.problem.empty()) box.expand(face.bounds);
        for (const geo::Outline& outline : seen.curves) {
            for (const Vec3& axis : look.along) {
                addTurnsOf(outline, face, axis, tolerance.linear, box);
            }
        }
    }
}

/// Grows @p box by @p face, but for what is not past @p around by more than @p slack.
void grow(BoundingBox& box, const FaceDomain& face, const math::ModelTolerance& tolerance,
          double slack) {
    const geo::Surface& surface = *face.face->exactSurface;
    if (!reachesPast(face.bounds, box, slack)) return;
    if (const auto* spline = dynamic_cast<const geo::NurbsSurface*>(&surface)) {
        if (!isRuled(*spline)) addOutlines(face, tolerance, box);
    } else {
        addTurns(face, tolerance.linear, box);
    }
}

/// @p face laid out, where it can be, at the resolution of its own size.
bool isLaidOut(const topo::Face& face, FaceDomain& domain, math::ModelTolerance& tolerance) {
    const BoundingBox around = boundsOf(face);
    if (!around.isValid()) return false;
    tolerance = math::ModelTolerance::forExtent(around.diagonal());
    std::string problem;
    domain = layOut(face, tolerance, problem);
    return problem.empty();
}

}  // namespace

BoundingBox smallestBoxOf(const topo::Face& face) {
    if (!face.exactSurface) return boundsOf(face);
    try {
        FaceDomain domain;
        math::ModelTolerance tolerance;
        if (!isLaidOut(face, domain, tolerance)) return {};
        BoundingBox box = edgesOf(domain);
        grow(box, domain, tolerance, kNear * domain.bounds.diagonal());
        return box;
    } catch (const std::exception&) {
        return {};
    }
}

BoundingBox smallestBoxOf(const topo::Solid& solid) {
    try {
        BoundingBox box;
        BoundingBox around;
        std::vector<FaceDomain> bent;
        std::vector<math::ModelTolerance> tolerances;
        for (const topo::Face& face : solid.faces()) {
            if (!face.alive) continue;
            if (!face.exactSurface) {
                const BoundingBox own = boundsOf(face);
                if (!own.isValid()) return {};
                box.expand(own);
                continue;
            }
            FaceDomain domain;
            math::ModelTolerance tolerance;
            if (!isLaidOut(face, domain, tolerance)) return {};
            box.expand(edgesOf(domain));
            around.expand(domain.bounds);
            if (face.exactSurface->kind() == geo::SurfaceKind::Plane) continue;
            bent.push_back(std::move(domain));
            tolerances.push_back(tolerance);
        }
        // Only a face that may stick out past every edge needs a closer look.
        const double slack = around.isValid() ? kNear * around.diagonal() : 0.0;
        for (std::size_t i = 0; i < bent.size(); ++i) grow(box, bent[i], tolerances[i], slack);
        return box;
    } catch (const std::exception&) {
        return {};
    }
}

}  // namespace hz::model::exact
