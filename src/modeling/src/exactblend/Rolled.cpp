#include "Rolled.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "../exactboolean/Probe.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How far the curvature of a B-spline's round may change over it, as a part of it.
constexpr double kSame = 1e-5;
/// A ball that goes along an edge is no nearer than this to going across it.
constexpr double kAcross = 0.1;
/// How many places on each piece of a face's border are looked at.
constexpr int kLooks = 3;

/// How a surface is curved at a place: about the side its normal points away from where that is
/// more than 0.
struct Curving {
    double least = 0.0, most = 0.0;  ///< of all ways across it
    bool isThere = false;
};

/// The two forms of a surface at a place.
struct Forms {
    double e, f, g, l, m, n;

    explicit Forms(const geo::SurfaceDerivatives& s) {
        const Vec3 cross = s.du.cross(s.dv);
        const double length = cross.length();
        const Vec3 normal = length > 0.0 ? cross / length : Vec3();
        e = s.du.dot(s.du);
        f = s.du.dot(s.dv);
        g = s.dv.dot(s.dv);
        l = -s.duu.dot(normal);
        m = -s.duv.dot(normal);
        n = -s.dvv.dot(normal);
    }

    Curving all() const {
        const double both = e * g - f * f;
        if (!(both > 0.0)) return {};
        const double mean = (l * g - 2.0 * m * f + n * e) / (2.0 * both);
        const double apart = std::sqrt(std::max(mean * mean - (l * n - m * m) / both, 0.0));
        return {mean - apart, mean + apart, true};
    }

    /// Along du * a + dv * b.
    double along(double a, double b) const {
        const double length = e * a * a + 2.0 * f * a * b + g * b * b;
        return length > 0.0 ? (l * a * a + 2.0 * m * a * b + n * b * b) / length : 0.0;
    }
};

/// The one curvature that all of @p places on @p surface have; 0 for none.
double sameAll(const geo::Surface& surface, const std::vector<Vec2>& places) {
    std::vector<Curving> all;
    for (const Vec2& uv : places) {
        const Curving here = Forms(surface.derivatives(uv.x, uv.y)).all();
        if (here.isThere) all.push_back(here);
    }
    if (all.size() < 2) return 0.0;
    for (const double k : {all.front().most, all.front().least}) {
        if (k == 0.0) continue;
        const double close = kSame * std::abs(k);
        if (std::all_of(all.begin(), all.end(), [&](const Curving& here) {
                return std::abs(here.most - k) <= close || std::abs(here.least - k) <= close;
            })) {
            return k;
        }
    }
    return 0.0;
}

}  // namespace

std::optional<double> rolledRadius(const FaceDomain& face, const math::ModelTolerance& tolerance) {
    const geo::Surface& surface = *face.face->exactSurface;
    const double way = face.face->reversed ? -1.0 : 1.0;
    const auto outOf = [&](const geo::Frame& frame) {
        return frame.x.cross(frame.y).dot(frame.z) > 0.0 ? way : -way;
    };
    switch (surface.kind()) {
        case geo::SurfaceKind::Plane:
        case geo::SurfaceKind::Cone:
            return std::nullopt;
        case geo::SurfaceKind::Cylinder: {
            const auto& cylinder = static_cast<const geo::Cylinder&>(surface);
            return cylinder.radius() * outOf(cylinder.frame());
        }
        case geo::SurfaceKind::Sphere: {
            const auto& sphere = static_cast<const geo::Sphere&>(surface);
            return sphere.radius() * outOf(sphere.frame());
        }
        case geo::SurfaceKind::Torus: {
            const auto& torus = static_cast<const geo::Torus&>(surface);
            return torus.minorRadius() * outOf(torus.frame());
        }
        case geo::SurfaceKind::Nurbs:
            break;
    }
    std::vector<Vec2> places;
    for (const UvPiece& piece : face.pieces) {
        if (piece.curve == nullptr) continue;
        for (int i = 0; i < kLooks; ++i) {
            const double t = piece.t0 + (piece.t1 - piece.t0) * (i + 0.5) / kLooks;
            places.push_back(piece.curve->evaluate(t) + piece.shift);
        }
    }
    for (const Vec3& p : placesIn(face, tolerance)) places.push_back(surface.invert(p));
    const double k = sameAll(surface, places);
    if (k == 0.0) return std::nullopt;
    return way / k;
}

bool wentAlong(const topo::HalfEdge& h, double radius) {
    if (!isSmooth(*h.edge)) return false;
    const geo::Surface& surface = *h.face->exactSurface;
    const double way = h.face->reversed ? -1.0 : 1.0;
    const double t = 0.5 * (h.pcurveStart + h.pcurveEnd);
    const Vec2 uv = h.pcurve->evaluate(t);
    const double step = 1e-4 * (h.pcurveEnd - h.pcurveStart);
    const Vec2 by = h.pcurve->evaluate(t + step) - h.pcurve->evaluate(t - step);
    const double k = way * Forms(surface.derivatives(uv.x, uv.y)).along(by.x, by.y);
    return std::abs(k * radius - 1.0) > kAcross;
}

}  // namespace hz::model::exact
