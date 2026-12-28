#include "Apart.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>

#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How many times a plane is turned toward what it does not clear yet. It takes a handful.
constexpr int kTurns = 64;

/// The place nearest to the origin in the hull of up to four points, which are left as those of
/// them that it is between; the origin itself where they hold it.
Vec3 nearestIn(std::vector<Vec3>& points) {
    if (points.size() == 4) {
        const auto isWithin = [&](std::size_t k) {
            const Vec3 &a = points[(k + 1) % 4], &b = points[(k + 2) % 4], &c = points[(k + 3) % 4];
            const Vec3 normal = (b - a).cross(c - a);
            return normal.dot(points[k] - a) * -normal.dot(a) > 0.0;
        };
        if (isWithin(0) && isWithin(1) && isWithin(2) && isWithin(3)) return {};
    }
    // Of the places nearest on each of the points, each line between two and each plane through
    // three that lie between those, the nearest.
    std::vector<Vec3> between{points.front()};
    Vec3 best = points.front();
    const auto consider = [&](const Vec3& at, std::vector<Vec3> those) {
        if (at.dot(at) >= best.dot(best)) return;
        best = at;
        between = std::move(those);
    };
    const std::size_t n = points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& a = points[i];
        consider(a, {a});
        for (std::size_t j = i + 1; j < n; ++j) {
            const Vec3& b = points[j];
            const Vec3 ab = b - a;
            const double s = -a.dot(ab), all = ab.dot(ab);
            if (s > 0.0 && s < all) consider(a + ab * (s / all), {a, b});
            for (std::size_t k = j + 1; k < n; ++k) {
                const Vec3& c = points[k];
                const Vec3 ac = c - a, normal = ab.cross(ac);
                const double area = normal.dot(normal);
                if (!(area > 0.0)) continue;
                const double u = normal.dot(ac.cross(a)), v = normal.dot(a.cross(ab));
                if (u > 0.0 && v > 0.0 && u + v < area) {
                    consider(normal * (normal.dot(a) / area), {a, b, c});
                }
            }
        }
    }
    points = std::move(between);
    return best;
}

/// The point of @p points that is least along @p way.
const Vec3& leastAlong(const std::vector<Vec3>& points, const Vec3& way) {
    return *std::min_element(points.begin(), points.end(),
                             [&](const Vec3& p, const Vec3& q) { return p.dot(way) < q.dot(way); });
}

/// Whether what is least along a way, by @p leastOf it, goes more than @p clear along some one: a
/// way is turned to the place of the hull of all so found that is nearest to the origin, until
/// there is one or the hull holds the origin (Gilbert, Johnson and Keerthi).
template <typename LeastOf>
bool isSomeWayClear(const LeastOf& leastOf, const Vec3& first, double clear) {
    std::vector<Vec3> hull{first};
    Vec3 on = first;
    for (int i = 0; i < kTurns; ++i) {
        const double length = on.length();
        if (length <= clear) return false;
        const Vec3 least = leastOf(on);
        if (least.dot(on) > clear * length) return true;
        // One that is there already is as near as it comes, but for rounding.
        if (std::any_of(hull.begin(), hull.end(),
                        [&](const Vec3& at) { return (at - least).length() == 0.0; })) {
            return false;
        }
        hull.push_back(least);
        on = nearestIn(hull);
    }
    return false;
}

bool isGapBetween(const std::vector<Vec3>& a, const std::vector<Vec3>& b, double margin) {
    return isSomeWayClear(
        [&](const Vec3& way) { return leastAlong(b, way) - leastAlong(a, way * -1.0); },
        b.front() - a.front(), margin);
}

/// How many times a thing is cut in halves both ways before it is given up.
constexpr int kCuts = 3;

/// A B-spline, or a part of one, and the points whose hull it is in.
class Part {
public:
    std::shared_ptr<const geo::NurbsCurve> curve;
    std::shared_ptr<const geo::NurbsSurface> surface;
    std::vector<Vec3> hull;

    explicit Part(std::shared_ptr<const geo::NurbsCurve> of) : curve(std::move(of)) {
        if (curve) hull = curve->controlPoints();
    }
    explicit Part(std::shared_ptr<const geo::NurbsSurface> of) : surface(std::move(of)) {
        if (!surface) return;
        for (const auto& row : surface->controlPoints()) {
            hull.insert(hull.end(), row.begin(), row.end());
        }
    }

    /// Its halves, or its quarters: cut once, however often they are asked for.
    const std::vector<Part>& parts() const {
        if (m_parts.empty()) m_parts = cutUp();
        return m_parts;
    }

    /// Whether @p place is one of its corners, which its control points there are.
    bool comesTo(const Vec3& place, double margin) const {
        return std::any_of(hull.begin(), hull.end(),
                           [&](const Vec3& p) { return p.distanceTo(place) <= margin; });
    }

private:
    mutable std::vector<Part> m_parts;

    std::vector<Part> cutUp() const {
        std::vector<Part> cut;
        if (curve) {
            const double from = curve->tMin(), to = curve->tMax(), mid = 0.5 * (from + to);
            cut.emplace_back(curve->toNurbs(from, mid));
            cut.emplace_back(curve->toNurbs(mid, to));
            return cut;
        }
        const geo::Interval u = surface->uRange(), v = surface->vRange();
        const std::array<double, 3> us{u.min, 0.5 * (u.min + u.max), u.max};
        const std::array<double, 3> vs{v.min, 0.5 * (v.min + v.max), v.max};
        for (std::size_t i = 0; i < 2; ++i) {
            for (std::size_t j = 0; j < 2; ++j) {
                cut.emplace_back(surface->toNurbs(us[i], us[i + 1], vs[j], vs[j + 1]));
            }
        }
        return cut;
    }
};

bool arePartsApart(const Part& a, const Part& b, const std::vector<Vec3>& shared, double margin,
                   int cuts) {
    if (a.hull.empty() || b.hull.empty()) return false;
    std::vector<Vec3> here;
    for (const Vec3& place : shared) {
        if (a.comesTo(place, margin) && b.comesTo(place, margin)) here.push_back(place);
    }
    if (isPlaneBetween(a.hull, b.hull, here, margin)) return true;
    if (cuts == 0) return false;
    for (const Part& one : a.parts()) {
        for (const Part& other : b.parts()) {
            if (!arePartsApart(one, other, here, margin, cuts - 1)) return false;
        }
    }
    return true;
}

Part partOf(const FaceDomain& face) {
    return Part(face.face->exactSurface->toNurbs(face.box.u.min, face.box.u.max, face.box.v.min,
                                                 face.box.v.max));
}

bool isFlat(const FaceDomain& face) {
    return face.face->exactSurface->kind() == geo::SurfaceKind::Plane;
}

/// Whether the surface of @p face is made of straight lines side by side, none of which ends within
/// it: the face is then in the hull of its edges, since each of the lines goes from one to another.
bool isOfLines(const FaceDomain& face) {
    const geo::Surface& on = *face.face->exactSurface;
    if (on.kind() == geo::SurfaceKind::Cylinder) return true;
    const auto* spline = dynamic_cast<const geo::NurbsSurface*>(&on);
    if (spline == nullptr) return false;
    const auto& points = spline->controlPoints();
    return points.size() == 2 || points.front().size() == 2;
}

}  // namespace

bool goTogether(const std::vector<Vec3>& ways) {
    constexpr double kLeast = 1e-6;  // of a radian
    return !ways.empty() && isSomeWayClear([&](const Vec3& way) { return leastAlong(ways, way); },
                                           ways.front(), kLeast);
}

std::vector<Vec3> hullOf(const EdgeDomain& edge) {
    const auto curve = edge.edge->exactCurve->toNurbs(edge.lo, edge.hi);
    return curve ? curve->controlPoints() : std::vector<Vec3>{};
}

std::vector<Vec3> hullOf(const FaceDomain& face, const Operand& body) {
    const bool isWithinEdges = isFlat(face) || isOfLines(face);
    if (!isWithinEdges) return partOf(face).hull;
    std::vector<Vec3> points;
    for (const int edge : body.edgesOf[static_cast<std::size_t>(&face - body.faces.data())]) {
        const EdgeDomain& side = body.edges[static_cast<std::size_t>(edge)];
        // One that is off the surface tells of a bent face only to within that.
        if (!isFlat(face) && side.edge->tolerance > 0.0) return partOf(face).hull;
        const std::vector<Vec3> of = hullOf(side);
        if (of.empty()) return {};
        points.insert(points.end(), of.begin(), of.end());
    }
    return points;
}

bool isPlaneBetween(const std::vector<Vec3>& a, const std::vector<Vec3>& b,
                    const std::vector<Vec3>& shared, double margin) {
    if (a.empty() || b.empty() || shared.size() > 2) return false;
    if (shared.empty()) return isGapBetween(a, b, margin);
    // From what they share: every point of one is to go on from there one way, and of the other
    // come from the other. A plane through two places goes along the line between them, so that
    // only what is across that counts.
    const Vec3 at = shared.front();
    Vec3 along = shared.back() - at;
    const double length = along.length();
    if (shared.size() == 2) {
        if (!(length > margin)) return false;
        along = along / length;
    }
    std::vector<Vec3> ways;
    const auto isClear = [&](const std::vector<Vec3>& points, double sign) {
        for (const Vec3& point : points) {
            Vec3 way = point - at;
            const double by = shared.size() == 2 ? way.dot(along) : 0.0;
            way = way - along * by;
            const double off = way.length();
            if (off > margin) {
                ways.push_back(way * (sign / off));
            } else if (by < -margin || by > length + margin) {
                return false;
            }
        }
        return true;
    };
    return isClear(a, -1.0) && isClear(b, 1.0) && goTogether(ways);
}

bool areInPartsApart(const EdgeDomain& edge, const FaceDomain& face,
                     const std::vector<Vec3>& shared, double margin) {
    if (isFlat(face)) return false;
    return arePartsApart(Part(edge.edge->exactCurve->toNurbs(edge.lo, edge.hi)), partOf(face),
                         shared, margin, kCuts);
}

bool areInPartsApart(const FaceDomain& a, const FaceDomain& b, const std::vector<Vec3>& shared,
                     double margin) {
    if (isFlat(a) || isFlat(b)) return false;
    return arePartsApart(partOf(a), partOf(b), shared, margin, kCuts);
}

}  // namespace hz::model::exact
