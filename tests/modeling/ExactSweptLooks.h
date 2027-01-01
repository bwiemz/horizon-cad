#pragma once

// What a loft or a sweep is looked at by: the kinds of its sides, how far a point is from them,
// and points along what it was drawn with. No GoogleTest.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "ExactSweptCases.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::swept_cases {

/// The kinds of the faces of @p solid but its two ends.
inline Faces sidesOf(const topo::Solid& solid) {
    Faces found;
    for (const topo::Face& face : solid.faces()) {
        if (face.topoId.tag().find("/cap_") != std::string::npos) continue;
        switch (face.exactSurface->kind()) {
            case geo::SurfaceKind::Plane:
                ++found.flat;
                break;
            case geo::SurfaceKind::Cylinder:
                ++found.cylinders;
                break;
            case geo::SurfaceKind::Cone:
                ++found.cones;
                break;
            case geo::SurfaceKind::Torus:
                ++found.rings;
                break;
            case geo::SurfaceKind::Sphere:
                ++found.balls;
                break;
            default:
                ++found.splines;
        }
    }
    return found;
}

/// How far @p point is from the nearest face of @p solid, its ends aside.
inline double fromSides(const topo::Solid& solid, const Vec3& point) {
    double least = 1e300;
    for (const topo::Face& face : solid.faces()) {
        if (face.topoId.tag().find("/cap_") != std::string::npos) continue;
        const auto uv = face.exactSurface->invert(point);
        least = std::min(least, face.exactSurface->evaluate(uv.x, uv.y).distanceTo(point));
    }
    return least;
}

/// Places along an entity of a section or a guide, its ends among them: @p parts apart and one.
inline std::vector<Vec2> alongOf(const draft::DraftEntity& entity, int parts = 8) {
    std::vector<Vec2> at;
    for (int i = 0; i <= parts; ++i) {
        const double f = static_cast<double>(i) / parts;
        const auto on = [&](Vec2 middle, double radius, double angle) {
            return middle + Vec2(std::cos(angle), std::sin(angle)) * radius;
        };
        if (const auto* line = dynamic_cast<const draft::DraftLine*>(&entity)) {
            at.push_back(line->start() + (line->end() - line->start()) * f);
        } else if (const auto* arc = dynamic_cast<const draft::DraftArc*>(&entity)) {
            at.push_back(
                on(arc->center(), arc->radius(), arc->startAngle() + arc->sweepAngle() * f));
        } else if (const auto* round = dynamic_cast<const draft::DraftCircle*>(&entity)) {
            at.push_back(on(round->center(), round->radius(), 2 * kPi * f));
        } else if (const auto* spline = dynamic_cast<const draft::DraftSpline*>(&entity)) {
            const std::vector<Vec2> all = spline->evaluate();
            at.push_back(all[(all.size() - 1) * static_cast<std::size_t>(i) / parts]);
        }
    }
    return at;
}

}  // namespace hz::swept_cases
