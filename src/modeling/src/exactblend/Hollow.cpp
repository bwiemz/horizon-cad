#include "Hollow.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "../exactboolean/Places.h"
#include "Across.h"
#include "Net.h"
#include "Offset.h"
#include "Room.h"
#include "Through.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How far a wall's end is followed past what it is as deep as: so many times that.
constexpr double kDeep = 2.0;
/// How far a fit stands off at most, as a part of the tolerance, and how far its normal is turned.
constexpr double kShare = 0.02;
constexpr double kAngle = 1e-5;
/// Two directions nearer one another than this are one.
constexpr double kOneWay = 1e-12;
/// How many places along an edge tell whether the normal beside it turns with it, or how it meets
/// what is beyond it.
constexpr int kLooks = 7;
/// How much farther a surface is followed than its edges move by the angle they are at, for what
/// it bends; how far, in walls, where they hardly do; and the most that they are taken to.
constexpr double kSpare = 2.0;
constexpr double kNearly = 0.3;
constexpr double kFarthest = 10.0;
/// Two edges at a corner of a face cross there where the sine between them is more than this.
constexpr double kSameWay = 0.01;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// The surface through an edge and the normals of the face beside it there.
class End {
public:
    /// Of the edge of @p h, whose face it is square to, as far as @p deep along the normals.
    End(const topo::HalfEdge& h, double deep, const math::ModelTolerance& tolerance)
        : m_curve(*h.edge->exactCurve),
          m_surface(*h.face->exactSurface),
          m_way(h.face->reversed ? -1.0 : 1.0),
          m_deep(deep),
          m_close(kShare * tolerance.linear) {
        const topo::Edge& edge = *h.edge;
        m_from = edge.curveStart;
        m_to = edge.curveEnd;
        m_near = h.pcurve->evaluate(0.5 * (h.pcurveStart + h.pcurveEnd));
    }

    std::shared_ptr<const geo::Surface> made() {
        if (auto typed = this->typed()) return typed;
        Course along{std::min(m_from, m_to), std::max(m_from, m_to), {}, {}};
        const geo::NurbsCurve* spline = nullptr;
        if (m_curve.kind() == geo::CurveKind::Nurbs) {
            spline = static_cast<const geo::NurbsCurve*>(&m_curve);
        } else if (m_curve.kind() == geo::CurveKind::Intersection) {
            spline = static_cast<const geo::IntersectionCurve&>(m_curve).fit().get();
        }
        if (spline != nullptr) {
            for (const Bend& bend : courseOfKnots(spline->knots(), spline->degree(), 0).bends) {
                if (bend.at > along.from && bend.at < along.to) along.bends.push_back(bend);
            }
        }
        const auto place = [this](double t, double s) {
            const Vec3 normal = normalAt(m_curve.evaluate(t));
            const double step = 1e-4 * (std::abs(m_to - m_from));
            const Vec3 turn =
                (normalAt(m_curve.evaluate(t + step)) - normalAt(m_curve.evaluate(t - step))) /
                (2.0 * step);
            const geo::CurveDerivatives d = m_curve.derivatives(t);
            return geo::SurfacePoint{d.point + normal * s, d.d1 + turn * s, normal};
        };
        return surfaceThrough(place, along, {-m_deep, m_deep, {}, {}}, m_close, kAngle);
    }

    /// The normal out of the part by @p p, on the edge.
    Vec3 normalAt(const Vec3& p) { return standingOf(m_surface, p, m_near).way * m_way; }

private:
    const geo::Curve3& m_curve;
    const geo::Surface& m_surface;
    double m_way;
    double m_deep, m_close;
    double m_from = 0.0, m_to = 0.0;
    Vec2 m_near;

    /// The one with a closed form that it is; null where that is none.
    std::shared_ptr<const geo::Surface> typed() {
        const Vec3 start = m_curve.evaluate(m_from);
        const Vec3 normal = normalAt(start);
        if (m_curve.kind() == geo::CurveKind::Line) {
            const Vec3 way = static_cast<const geo::LineCurve&>(m_curve).direction();
            for (int i = 1; i < kLooks; ++i) {
                const Vec3 p = m_curve.evaluate(m_from + (m_to - m_from) * i / (kLooks - 1));
                if (!(normalAt(p).distanceTo(normal) <= kOneWay)) return nullptr;
            }
            return std::make_shared<geo::Plane>(
                geo::Frame::fromAxis(start, way.cross(normal), way));
        }
        if (m_curve.kind() != geo::CurveKind::Circle) return nullptr;
        const auto& circle = static_cast<const geo::CircleCurve&>(m_curve);
        geo::Frame frame = circle.frame();
        std::array<double, 2> lean = {};  // out from the axis, and along it
        for (int i = 0; i < kLooks; ++i) {
            const Vec3 p = m_curve.evaluate(m_from + (m_to - m_from) * i / (kLooks - 1));
            const Vec3 n = normalAt(p);
            const std::array<double, 2> here = {n.dot((p - frame.origin) / circle.radius()),
                                                n.dot(frame.z)};
            if (i == 0) lean = here;
            if (!(std::hypot(here[0], here[1]) >= 1.0 - kOneWay &&
                  std::hypot(here[0] - lean[0], here[1] - lean[1]) <= kOneWay)) {
                return nullptr;
            }
        }
        if (std::abs(lean[1]) <= kOneWay) return std::make_shared<geo::Plane>(frame);
        if (std::abs(lean[0]) <= kOneWay) {
            return std::make_shared<geo::Cylinder>(frame, circle.radius());
        }
        return std::make_shared<geo::Cone>(frame, circle.radius(), std::atan(lean[0] / lean[1]));
    }
};

/// A place on the border of a face, and how far the border of its inner side is off from there.
struct Rim {
    Vec2 uv;
    geo::SurfaceDerivatives here;
    Vec3 own;           ///< the way out of the part
    Vec3 out;           ///< out of the face, across the edge
    double by = 0.0;    ///< how far that way: less than 0 where it is in from it
    double most = 0.0;  ///< the most that it is taken to be
    bool isCreased = false;
};

/// The place at @p part of the edge of @p h.
Rim rimAt(const topo::HalfEdge& h, double part, double thickness, bool isByOpen) {
    const topo::Face& face = *h.face;
    const topo::Face& other = *h.twin->face;
    const geo::Surface& surface = *face.exactSurface;
    const topo::Edge& edge = *h.edge;
    Rim rim;
    rim.uv = h.pcurve->evaluate(h.pcurveStart + part * (h.pcurveEnd - h.pcurveStart));
    rim.here = surface.derivatives(rim.uv.x, rim.uv.y);
    const Vec2 there = other.exactSurface->invert(rim.here.point);
    rim.own = surface.normal(rim.uv.x, rim.uv.y) * (face.reversed ? -1.0 : 1.0);
    const Vec3 beyond =
        other.exactSurface->normal(there.x, there.y) * (other.reversed ? -1.0 : 1.0);
    const geo::Curve3& curve = *edge.exactCurve;
    const Vec3 way = curve.derivatives(curve.closestParameter(rim.here.point)).d1;
    const bool runsUp = (edge.halfEdge == &h) == (edge.curveEnd > edge.curveStart);
    rim.out = way.cross(rim.own) * ((runsUp ? 1.0 : -1.0) / way.length());
    // An edge may be smooth in places alone, as a square's corner that goes over into a circle is
    // by that.
    rim.isCreased = rim.own.distanceTo(beyond) > kSmooth;
    rim.most = kFarthest * thickness;
    if (!rim.isCreased) return rim;
    const double cosine = rim.own.dot(beyond);
    const double sine = rim.out.dot(beyond);
    const double by = thickness * (isByOpen ? cosine : cosine - 1.0);
    rim.by = std::abs(by) < rim.most * std::abs(sine) ? by / sine
             : by * sine > 0.0                        ? rim.most
                                                      : -rim.most;
    return rim;
}

/// Where the corner between @p one and @p two, at one place, goes to: to where the lines across
/// both, moved as those say, cross. Nothing where they run the same way.
std::optional<Vec3> cornerOf(const Rim& one, const Rim& two) {
    const double sine = one.out.cross(two.out).dot(one.own);
    if (!(std::abs(sine) > kSameWay)) return std::nullopt;
    const Vec3 by = (two.out.cross(one.own) * one.by + one.own.cross(one.out) * two.by) / sine;
    const double length = by.length();
    return length > one.most ? by * (one.most / length) : by;
}

/// The part of the surface of @p domain's face that the face's inner side may be on. It is no more
/// than the face's own where an edge of it sticks out or goes over into another smoothly; where one
/// turns in, or an open face is beyond it, it is as much more as the inner side can have there. And
/// a corner of it may go out along one edge, where the other goes in.
geo::intersect::UvBox neededOf(const FaceDomain& domain, double thickness,
                               const std::set<const topo::Face*>& open) {
    geo::intersect::UvBox box = domain.box;
    const topo::Face& face = *domain.face;
    if (face.exactSurface->kind() != geo::SurfaceKind::Nurbs) return box;
    // As far out as @p by from @p rim, and a little all round.
    const auto reach = [&](const Rim& rim, const Vec3& by) {
        const geo::SurfaceDerivatives& here = rim.here;
        const Vec2& uv = rim.uv;
        const double e = here.du.dot(here.du);
        const double f = here.du.dot(here.dv);
        const double g = here.dv.dot(here.dv);
        const double far = kSpare / (e * g - f * f);
        const Vec2 to(uv.x + far * (g * by.dot(here.du) - f * by.dot(here.dv)),
                      uv.y + far * (e * by.dot(here.dv) - f * by.dot(here.du)));
        const Vec2 round(kNearly * thickness / std::sqrt(e), kNearly * thickness / std::sqrt(g));
        if (!std::isfinite(to.x + round.x) || !std::isfinite(to.y + round.y)) return;
        box.u = {std::min(box.u.min, std::min(uv.x, to.x) - round.x),
                 std::max(box.u.max, std::max(uv.x, to.x) + round.x)};
        box.v = {std::min(box.v.min, std::min(uv.y, to.y) - round.y),
                 std::max(box.v.max, std::max(uv.y, to.y) + round.y)};
    };
    for (const auto& ring : domain.rings) {
        // The end of the edge before, where that is not one within the face: no optional, whose
        // value GCC 11 takes for one that may not be set.
        Rim last;
        bool isAfter = false;
        for (std::size_t i = 0; i <= ring.size(); ++i) {
            const topo::HalfEdge& h = *ring[i % ring.size()];
            const topo::Face& other = *h.twin->face;
            if (&other == &face) {
                isAfter = false;
                continue;
            }
            for (int look = 0; look < kLooks; ++look) {
                const Rim rim = rimAt(h, static_cast<double>(look) / (kLooks - 1), thickness,
                                      open.count(&other) != 0);
                if (look == 0 && isAfter && (last.isCreased || rim.isCreased)) {
                    if (const auto by = cornerOf(last, rim)) reach(rim, *by);
                }
                if (look == 0 && i == ring.size()) break;
                if (rim.isCreased && rim.by > -kNearly * thickness) {
                    reach(rim, rim.out * std::max(rim.by, 0.0));
                }
                last = rim;
                isAfter = true;
            }
        }
    }
    return box;
}

/// Which way round @p surface a face on it is whose way out by the middle of @p edge is @p out.
bool isReversed(const geo::Surface& surface, const Vec3& p, const Vec3& out) {
    const Vec2 uv = surface.invert(p);
    return surface.normal(uv.x, uv.y).dot(out) < 0.0;
}

}  // namespace

Refaced insideOf(const std::vector<const FaceDomain*>& faces, double thickness,
                 const std::set<const topo::Face*>& open, bool isSquare, const std::string& feature,
                 const math::ModelTolerance& tolerance) {
    const auto byOf = [&](const topo::Face& face) {
        return open.count(&face) != 0 ? 0.0 : face.reversed ? thickness : -thickness;
    };
    std::set<const topo::Face*> gone;
    for (const FaceDomain* domain : faces) {
        const topo::Face& face = *domain->face;
        if (isGone(*face.exactSurface, byOf(face), domain->box, tolerance)) gone.insert(&face);
    }
    // Each surface is moved once, as far as any of its faces needs; but a cone's two sides apart.
    std::map<const geo::Surface*, geo::intersect::UvBox> part;
    for (const FaceDomain* domain : faces) {
        const geo::intersect::UvBox own = neededOf(*domain, thickness, open);
        const auto [found, isNew] = part.emplace(domain->face->exactSurface.get(), own);
        if (isNew) continue;
        geo::intersect::UvBox& all = found->second;
        all.u = {std::min(all.u.min, own.u.min), std::max(all.u.max, own.u.max)};
        all.v = {std::min(all.v.min, own.v.min), std::max(all.v.max, own.v.max)};
    }
    std::vector<const topo::Face*> of;
    std::vector<NewFace> made;
    std::vector<bool> isOpen;
    std::map<std::pair<const geo::Surface*, bool>, Offset> moved;
    for (const FaceDomain* domain : faces) {
        const topo::Face& face = *domain->face;
        of.push_back(&face);
        isOpen.push_back(open.count(&face) != 0);
        NewFace& one = made.emplace_back();
        one.reversed = face.reversed;
        one.name = innerName(feature, nameOf(face));
        if (isOpen.back()) {
            one.surface = face.exactSurface;
            one.isMoved = false;
            continue;
        }
        if (gone.count(&face) != 0) continue;
        const std::shared_ptr<const geo::Surface>& surface = face.exactSurface;
        if (surface->kind() == geo::SurfaceKind::Cone) {
            one.surface = offsetOf(surface, byOf(face), domain->box, tolerance).surface;
            continue;
        }
        const auto [found, isNew] =
            moved.emplace(std::pair(surface.get(), face.reversed), Offset());
        Offset& to = found->second;
        if (isNew) to = offsetOf(surface, byOf(face), part.at(surface.get()), tolerance);
        if (!to.surface && !to.isGone) {
            throw Refusal{"the inner side of " + nameOf(face) + " cannot be made: " + to.problem};
        }
        if (!to.surface) return {nullptr, nameOf(face) + " is too round in places"};
        one.surface = to.surface;
        if (surface->kind() == geo::SurfaceKind::Nurbs) one.by = byOf(face);
    }
    Net net = netOf(of);
    const std::size_t count = net.edges.size();
    std::map<std::string, int> ends;  // how many there are by a face
    for (std::size_t e = 0; e < count; ++e) {
        const Net::Edge edge = net.edges[e];
        if (!edge.alive || !edge.smooth) continue;
        const std::array<bool, 2> is = {isOpen[at(edge.faces[0])], isOpen[at(edge.faces[1])]};
        if (is[0] == is[1]) continue;
        const int side = is[0] ? 0 : 1;
        const int wall = edge.faces[is[0] ? 1 : 0];
        const topo::HalfEdge& h = is[0] ? *edge.was.front() : *edge.was.front()->twin;
        // One with no inner side comes to an edge with what is beyond it.
        if (!made[at(wall)].surface && !isSquare) continue;
        End end(h, kDeep * thickness, tolerance);
        NewFace one;
        one.surface = end.made();
        if (!one.surface) {
            throw Refusal{"the end of the wall by " + nameOf(*of[at(wall)]) +
                          " could not be followed closely enough"};
        }
        one.isMoved = false;
        // Its border runs back along the open face's, and it goes in from there.
        const topo::Edge& old = *h.edge;
        const geo::CurveDerivatives d =
            old.exactCurve->derivatives(0.5 * (old.curveStart + old.curveEnd));
        const bool runsUp = (old.halfEdge == &h) == (old.curveEnd > old.curveStart);
        const Vec3 way = d.d1 * (runsUp ? -1.0 : 1.0);
        one.reversed = isReversed(*one.surface, d.point, way.cross(end.normalAt(d.point) * -1.0));
        const std::string name = nameOf(*of[at(wall)]);
        one.name = endName(feature, name, ends[name]++);
        net.open(static_cast<int>(e), side);
        made.push_back(std::move(one));
        isOpen.push_back(false);
    }
    return refaced(std::move(net), std::move(made), tolerance);
}

}  // namespace hz::model::exact
