#include "Apart.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <utility>

#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/topology/LoopUnwrap.h"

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

/// How many times two things are cut in halves, the longer of them each time, before they are given
/// up; and how many pairs of their parts are looked at.
constexpr int kCuts = 16;
constexpr int kMostPairs = 2048;

bool arePartsApart(const InParts& a, const InParts& b, const std::vector<Vec3>& shared,
                   double margin, int cuts, int& pairs) {
    if (a.hull().empty() || b.hull().empty() || --pairs < 0) return false;
    std::vector<Vec3> here;
    for (const Vec3& place : shared) {
        if (a.comesTo(place, margin) && b.comesTo(place, margin)) here.push_back(place);
    }
    if (isPlaneBetween(a.hull(), b.hull(), here, margin)) return true;
    if (cuts == 0) return false;
    const bool isFirst = a.length() >= b.length();
    const std::vector<InParts>& halves = (isFirst ? a : b).halves();
    return std::all_of(halves.begin(), halves.end(), [&](const InParts& half) {
        return arePartsApart(isFirst ? half : a, isFirst ? b : half, here, margin, cuts - 1, pairs);
    });
}

/// How far it is along the rows of @p points, or across them, at the most.
double farthest(const std::vector<std::vector<Vec3>>& points, bool isAlong) {
    const std::size_t rows = points.size(), columns = points.front().size();
    double most = 0.0;
    for (std::size_t i = 0; i < (isAlong ? rows : columns); ++i) {
        double sum = 0.0;
        for (std::size_t k = 1; k < (isAlong ? columns : rows); ++k) {
            sum += isAlong ? points[i][k].distanceTo(points[i][k - 1])
                           : points[k][i].distanceTo(points[k - 1][i]);
        }
        most = std::max(most, sum);
    }
    return most;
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

std::shared_ptr<const geo::NurbsSurface> partOver(const geo::Surface& surface,
                                                  const geo::intersect::UvBox& box) {
    const auto endOf = [](const geo::Interval& part, double round) {
        return round > 0.0 ? std::min(part.max, part.min + round) : part.max;
    };
    try {
        return surface.toNurbs(box.u.min, endOf(box.u, topo::uPeriod(surface)), box.v.min,
                               endOf(box.v, topo::vPeriod(surface)));
    } catch (const std::invalid_argument&) {
        return nullptr;  // none that goes over its seam, or there
    }
}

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
    if (!isWithinEdges) return InParts(face).hull();
    std::vector<Vec3> points;
    for (const int edge : body.edgesOf[static_cast<std::size_t>(&face - body.faces.data())]) {
        const EdgeDomain& side = body.edges[static_cast<std::size_t>(edge)];
        // One that is off the surface tells of a bent face only to within that.
        if (!isFlat(face) && side.edge->tolerance > 0.0) return InParts(face).hull();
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

InParts::InParts(const EdgeDomain& edge) : InParts(*edge.edge->exactCurve, edge.lo, edge.hi) {}

InParts::InParts(const FaceDomain& face) : InParts(partOver(*face.face->exactSurface, face.box)) {}

InParts::InParts(const geo::Curve3& curve, double from, double to)
    : InParts(curve.toNurbs(std::min(from, to), std::max(from, to))) {}

InParts::InParts(std::shared_ptr<const geo::NurbsCurve> curve) : m_curve(std::move(curve)) {
    if (!m_curve) return;
    m_hull = m_curve->controlPoints();
    for (std::size_t i = 1; i < m_hull.size(); ++i) m_length += m_hull[i].distanceTo(m_hull[i - 1]);
}

InParts::InParts(std::shared_ptr<const geo::NurbsSurface> surface) : m_surface(std::move(surface)) {
    if (!m_surface) return;
    const auto& points = m_surface->controlPoints();
    for (const auto& row : points) m_hull.insert(m_hull.end(), row.begin(), row.end());
    const double alongU = farthest(points, false), alongV = farthest(points, true);
    m_isLongerInU = alongU > alongV;
    m_length = std::max(alongU, alongV);
}

const std::vector<InParts>& InParts::halves() const {
    if (!m_halves.empty()) return m_halves;
    if (m_curve) {
        const double from = m_curve->tMin(), to = m_curve->tMax(), mid = 0.5 * (from + to);
        m_halves.push_back(InParts(m_curve->toNurbs(from, mid)));
        m_halves.push_back(InParts(m_curve->toNurbs(mid, to)));
        return m_halves;
    }
    const geo::Interval u = m_surface->uRange(), v = m_surface->vRange();
    const double midU = 0.5 * (u.min + u.max), midV = 0.5 * (v.min + v.max);
    if (m_isLongerInU) {
        m_halves.push_back(InParts(m_surface->toNurbs(u.min, midU, v.min, v.max)));
        m_halves.push_back(InParts(m_surface->toNurbs(midU, u.max, v.min, v.max)));
    } else {
        m_halves.push_back(InParts(m_surface->toNurbs(u.min, u.max, v.min, midV)));
        m_halves.push_back(InParts(m_surface->toNurbs(u.min, u.max, midV, v.max)));
    }
    return m_halves;
}

bool InParts::comesTo(const Vec3& place, double margin) const {
    return std::any_of(m_hull.begin(), m_hull.end(),
                       [&](const Vec3& p) { return p.distanceTo(place) <= margin; });
}

bool areInPartsApart(const InParts& a, const InParts& b, const std::vector<Vec3>& shared,
                     double margin) {
    int pairs = kMostPairs;
    return arePartsApart(a, b, shared, margin, kCuts, pairs);
}

const InParts& Gaps::partsOfFace(std::size_t s, std::size_t f) {
    std::optional<InParts>& parts = m_faces[s][f];
    if (!parts) parts.emplace(m_of[s]->faces[f]);
    return *parts;
}

bool Gaps::areFacesApart(std::size_t f, std::size_t g, double margin) {
    const auto isSpline = [&](std::size_t s, std::size_t k) {
        return m_of[s]->faces[k].face->exactSurface->kind() == geo::SurfaceKind::Nurbs;
    };
    if (!isSpline(0, f) && !isSpline(1, g)) return false;
    return areInPartsApart(partsOfFace(0, f), partsOfFace(1, g), {}, margin);
}

bool Gaps::isEdgeApart(std::size_t s, std::size_t e, std::size_t f, double margin) {
    const EdgeDomain& edge = m_of[s]->edges[e];
    const geo::CurveKind kind = edge.edge->exactCurve->kind();
    if (kind != geo::CurveKind::Nurbs && kind != geo::CurveKind::Intersection &&
        m_of[1 - s]->faces[f].face->exactSurface->kind() != geo::SurfaceKind::Nurbs) {
        return false;
    }
    std::optional<InParts>& parts = m_edges[s][e];
    if (!parts) parts.emplace(edge);
    return areInPartsApart(*parts, partsOfFace(1 - s, f), {}, margin);
}

}  // namespace hz::model::exact
