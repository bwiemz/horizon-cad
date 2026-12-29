#pragma once

// Whether a fillet or a chamfer of any solid is what it should be, by the numbers of its flat,
// round, conical, ball and ring faces alone, and by the places on its B-splines nearest to others:
// for the random blends, the fuzzer and the comparison with OpenCASCADE. No GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactShapes.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::blend_cases {

using boolean_cases::SolidPtr;
using math::Vec2;
using math::Vec3;

/// A B-spline, and what it goes on as past its ends.
class SplineSkin {
public:
    explicit SplineSkin(std::shared_ptr<const geo::NurbsSurface> surface)
        : m_surface(std::move(surface)) {}

    struct Nearest {
        Vec3 at;
        Vec3 normal;
        double off = 0.0;  ///< along the normal
    };

    /// Looks for each place from the nearest of a grid that runs well past its ends from now on,
    /// and not from the nearest within them.
    void lookFromAfar() {
        m_isFromAfar = true;
        m_has = false;
        m_known.clear();
    }

    /// The place nearest @p p, by Newton's method: from the nearest of the ones found before where
    /// that is near, and otherwise from the nearest of those within its ends or of the grid.
    const Nearest& nearest(const Vec3& p) const {
        if (m_has && p.x == m_of.x && p.y == m_of.y && p.z == m_of.z) return m_nearest;
        const Known* near = nullptr;
        double least = 0.25;
        for (const Known& known : m_known) {
            const double far = p.distanceTo(known.of) / known.reach;
            if (far >= least) continue;
            least = far;
            near = &known;
        }
        std::optional<Vec2> found;
        if (near != nullptr) found = near->isNearest ? from(p, near->uv) : near->uv;
        const bool isNew = !found;
        bool isNearest = true;
        if (!found) {
            const Vec2 within = m_surface->invert(p);
            found = m_isFromAfar ? fromGrid(p) : from(p, within);
            isNearest = found.has_value();
            if (!found) found = within;
        }
        const geo::SurfaceDerivatives s = lookAt(*found);
        m_of = p;
        m_nearest.at = s.point;
        m_nearest.normal = s.du.cross(s.dv).normalized();
        m_nearest.off = (p - s.point).dot(m_nearest.normal);
        // As far as it may be taken for flat, or less where that is off by much already.
        const Vec3 along = s.du * (1.0 / s.du.length());
        const Vec3 across = s.dv * (1.0 / s.dv.length());
        const double bend = std::max(std::abs(s.duu.dot(m_nearest.normal)) / s.du.dot(s.du),
                                     std::abs(s.dvv.dot(m_nearest.normal)) / s.dv.dot(s.dv));
        const double twist =
            std::abs(s.duv.dot(m_nearest.normal)) / (s.du.length() * s.dv.length());
        const double wide = along.cross(across).length();
        const double reach = wide * wide / (bend + twist + 1e-12);
        if (isNew) {
            if (m_known.size() == kMost) m_known.clear();
            // Of a place that it has none for, only for those right beside it: they may have one.
            m_known.push_back(
                {p, *found, isNearest ? reach : 0.04 * p.distanceTo(s.point), isNearest});
        }
        m_has = true;
        return m_nearest;
    }

    /// How far @p p is off it, along the normal, at the place that the one nearest @p first comes
    /// to as that goes to @p p: another may be nearer, where it bulges.
    double offAlong(const Vec3& first, const Vec3& p) const {
        constexpr int kSteps = 8;
        const double nearest = this->nearest(p).off;
        std::optional<Vec2> uv = m_surface->invert(first);
        for (int i = 0; uv && i <= kSteps; ++i) {
            uv = from(first + (p - first) * (static_cast<double>(i) / kSteps), *uv);
        }
        if (!uv) return nearest;
        const geo::SurfaceDerivatives s = lookAt(*uv);
        return (p - s.point).dot(s.du.cross(s.dv).normalized());
    }

private:
    /// A place that was looked for, where it was found, and how far about it that may be taken for
    /// flat.
    struct Known {
        Vec3 of;
        Vec2 uv;
        double reach = 0.0;
        bool isNearest = true;  ///< not where it goes on past its ends without coming nearest
    };
    static constexpr std::size_t kMost = 1000;

    std::shared_ptr<const geo::NurbsSurface> m_surface;
    bool m_isFromAfar = false;
    mutable bool m_has = false;
    mutable Vec3 m_of;  ///< the last
    mutable Nearest m_nearest;
    mutable std::vector<Known> m_known;
    mutable std::vector<Known> m_grid;

    std::optional<Vec2> fromGrid(const Vec3& p) const {
        if (m_grid.empty()) {
            constexpr int kSteps = 30;
            const auto lay = [](const geo::Interval& range, bool closed, int i) {
                const double share = static_cast<double>(i) / kSteps;
                return range.min + (range.max - range.min) * (closed ? share : 3.0 * share - 1.0);
            };
            for (int i = 0; i <= kSteps; ++i) {
                for (int j = 0; j <= kSteps; ++j) {
                    const Vec2 uv(lay(m_surface->uRange(), m_surface->closedU(), i),
                                  lay(m_surface->vRange(), m_surface->closedV(), j));
                    m_grid.push_back({lookAt(uv).point, uv, 0.0, true});
                }
            }
        }
        // Where the two ways of it run at a slant, the nearest node need not be the one beside it.
        constexpr std::size_t kNear = 12;
        std::vector<std::pair<double, Vec2>> nodes;
        for (const Known& node : m_grid) nodes.emplace_back(p.distanceTo(node.of), node.uv);
        std::partial_sort(nodes.begin(), nodes.begin() + kNear, nodes.end(),
                          [](const auto& a, const auto& b) { return a.first < b.first; });
        std::optional<Vec2> best;
        double least = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < kNear; ++i) {
            const auto found = from(p, slidTo(p, nodes[i].second));
            if (!found) continue;
            const double far = lookAt(*found).point.distanceTo(p);
            if (far < least) best = found;
            least = std::min(least, far);
        }
        return best;
    }

    /// A few steps from @p uv to where @p p is over the plane that touches it there.
    Vec2 slidTo(const Vec3& p, Vec2 uv) const {
        for (int i = 0; i < 6; ++i) {
            const geo::SurfaceDerivatives s = lookAt(uv);
            const Vec3 off = p - s.point;
            const double a = s.du.dot(s.du);
            const double b = s.du.dot(s.dv);
            const double c = s.dv.dot(s.dv);
            const double all = a * c - b * b;
            if (!(all > 1e-12 * a * c)) break;
            const double x = off.dot(s.du);
            const double y = off.dot(s.dv);
            uv = uv + Vec2((c * x - b * y) / all, (a * y - b * x) / all);
        }
        return uv;
    }

    geo::SurfaceDerivatives lookAt(const Vec2& uv) const {
        const auto past = m_surface->continued(uv.x, uv.y);
        return past ? *past : m_surface->derivatives(uv.x, uv.y);
    }

    std::optional<Vec2> from(const Vec3& p, Vec2 uv) const {
        constexpr double kMostPast = 3.0;  // of the surface
        const geo::Interval u = m_surface->uRange();
        const geo::Interval v = m_surface->vRange();
        const auto isTooFar = [&](double t, const geo::Interval& range, bool closed) {
            const double past = kMostPast * (range.max - range.min);
            return !closed && (t < range.min - past || t > range.max + past);
        };
        // Never farther away than it was: past a bulge there is another one that is nearest.
        Vec2 last = uv;
        double least = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 60; ++i) {
            const geo::SurfaceDerivatives s = lookAt(uv);
            const Vec3 off = s.point - p;
            if (off.length() > least + 1e-13 * (1.0 + p.length())) {
                uv = last + (uv - last) * 0.5;
                continue;
            }
            least = off.length();
            last = uv;
            const double fu = off.dot(s.du);
            const double fv = off.dot(s.dv);
            const double a = s.du.dot(s.du) + off.dot(s.duu);
            const double b = s.du.dot(s.dv) + off.dot(s.duv);
            const double c = s.dv.dot(s.dv) + off.dot(s.dvv);
            const double all = a * c - b * b;
            if (!(a > 0.0 && all > 0.0)) return std::nullopt;  // it is no nearest there
            const Vec2 by((b * fv - c * fu) / all, (b * fu - a * fv) / all);
            uv = uv + by;
            if (!std::isfinite(uv.x + uv.y) || isTooFar(uv.x, u, m_surface->closedU()) ||
                isTooFar(uv.y, v, m_surface->closedV())) {
                return std::nullopt;
            }
            if ((s.du * by.x + s.dv * by.y).length() < 1e-14 * (1.0 + p.length())) return uv;
        }
        return std::nullopt;
    }
};

/// The surface of a face without end, as the numbers it is given by.
struct Skin {
    geo::SurfaceKind kind = geo::SurfaceKind::Plane;
    geo::Frame frame;
    double a = 0.0;    ///< a rod's or a ball's radius, a cone's at its origin, a ring's to its tube
    double b = 0.0;    ///< a cone's half-angle, a ring's tube's radius
    double way = 1.0;  ///< -1 where the solid is on the side away from the axis or the centre
    std::optional<SplineSkin> spline;

    static std::optional<Skin> of(const topo::Face& face) {
        Skin skin;
        const geo::Surface& surface = *face.exactSurface;
        skin.kind = surface.kind();
        if (const auto* plane = dynamic_cast<const geo::Plane*>(&surface)) {
            skin.frame = plane->frame();
        } else if (const auto* rod = dynamic_cast<const geo::Cylinder*>(&surface)) {
            skin.frame = rod->frame();
            skin.a = rod->radius();
        } else if (const auto* cone = dynamic_cast<const geo::Cone*>(&surface)) {
            skin.frame = cone->frame();
            skin.a = cone->radius();
            skin.b = cone->halfAngle();
        } else if (const auto* ball = dynamic_cast<const geo::Sphere*>(&surface)) {
            skin.frame = ball->frame();
            skin.a = ball->radius();
        } else if (const auto* ring = dynamic_cast<const geo::Torus*>(&surface)) {
            skin.frame = ring->frame();
            skin.a = ring->majorRadius();
            skin.b = ring->minorRadius();
        } else if (auto fit =
                       std::dynamic_pointer_cast<const geo::NurbsSurface>(face.exactSurface)) {
            skin.spline.emplace(std::move(fit));
            skin.way = face.reversed ? -1.0 : 1.0;
            return skin;
        } else {
            return std::nullopt;
        }
        // A place on it, off its axis, and the solid's way out there.
        const double u = 0.7;
        const double v = skin.kind == geo::SurfaceKind::Cone && skin.a == 0.0 ? 1.0 : 0.0;
        const Vec3 normal = surface.normal(u, v) * (face.reversed ? -1.0 : 1.0);
        skin.way = skin.out(surface.evaluate(u, v)).dot(normal) < 0.0 ? -1.0 : 1.0;
        return skin;
    }

    /// How far @p p is out of the solid's side of it; less than 0 within.
    double off(const Vec3& p) const {
        if (spline) return way * spline->nearest(p).off;
        const Vec3 at = boolean_cases::placeIn(frame, p);
        const double rho = std::hypot(at.x, at.y);
        switch (kind) {
            case geo::SurfaceKind::Plane:
                return way * at.z;
            case geo::SurfaceKind::Cylinder:
                return way * (rho - a);
            case geo::SurfaceKind::Cone:
                return way * ((rho - a) * std::cos(b) - at.z * std::sin(b));
            case geo::SurfaceKind::Sphere:
                return way * (at.length() - a);
            default:
                return way * (std::hypot(rho - a, at.z) - b);
        }
    }

    /// The same, at the place that the one nearest @p first comes to as that goes to @p p.
    double offAlong(const Vec3& first, const Vec3& p) const {
        return spline ? way * spline->offAlong(first, p) : off(p);
    }

    /// The way out of it at the place nearest @p p.
    Vec3 out(const Vec3& p) const {
        if (spline) return spline->nearest(p).normal * way;
        const Vec3 at = boolean_cases::placeIn(frame, p);
        const double rho = std::hypot(at.x, at.y);
        const Vec3 round = kind == geo::SurfaceKind::Plane || rho == 0.0
                               ? Vec3{}
                               : (frame.x * at.x + frame.y * at.y) * (1.0 / rho);
        switch (kind) {
            case geo::SurfaceKind::Plane:
                return frame.z * way;
            case geo::SurfaceKind::Cylinder:
                return round * way;
            case geo::SurfaceKind::Cone:
                return (round * std::cos(b) - frame.z * std::sin(b)) * way;
            case geo::SurfaceKind::Sphere:
                return (p - frame.origin).normalized() * way;
            default:
                return (round * (rho - a) + frame.z * at.z).normalized() * way;
        }
    }
};

/// Where @p one is @p a off, @p two is @p b off, and which is at @p on along @p along: from there
/// on, or from @p from where that is given.
inline std::optional<Vec3> meet(const Skin& one, double a, const Skin& two, double b,
                                const Vec3& on, const Vec3& along, const Vec3& from) {
    Vec3 at = from;
    for (int i = 0; i < 60; ++i) {
        const Vec3 n = one.out(at);
        const Vec3 m = two.out(at);
        const double all = n.dot(m.cross(along));
        if (std::abs(all) < 1e-9) return std::nullopt;
        const Vec3 step = (m.cross(along) * (a - one.off(at)) + along.cross(n) * (b - two.off(at)) +
                           n.cross(m) * along.dot(on - at)) *
                          (1.0 / all);
        at += step;
        if (step.length() < 1e-13 * (1.0 + at.length())) return at;
    }
    return std::nullopt;
}

/// A ball round @p centre, as a skin that is @p radius from it.
inline Skin ballRound(const Vec3& centre, double radius) {
    Skin ball;
    ball.kind = geo::SurfaceKind::Sphere;
    ball.frame.origin = centre;
    ball.a = radius;
    return ball;
}

/// An edge that was blended, with its two walls and the size on each.
struct Blended {
    const topo::Edge* edge = nullptr;
    Skin left, right;
    bool round = true;  ///< a fillet, by a ball of the radius @c onLeft
    double onLeft = 0.0, onRight = 0.0;
    std::vector<model::exact::RadiusAt> radii;  ///< of a fillet whose radius changes
    double side = 1.0;  ///< 1 where the edge sticks out, -1 where it turns in
    /// Where a chamfer goes over an edge between its wall there and the next one's before its own
    /// edge ends, or after, it is measured on that one.
    std::optional<Skin> leftOnto, rightOnto;
    const model::exact::Operand* part = nullptr;  ///< whose edge it is, where that is laid out
    math::ModelTolerance tolerance;

    static std::optional<Blended> of(const topo::Edge& edge, bool round, double onLeft,
                                     double onRight) {
        const auto left = Skin::of(*edge.halfEdge->face);
        const auto right = Skin::of(*edge.halfEdge->twin->face);
        if (!left || !right) return std::nullopt;
        Blended made;
        made.edge = &edge;
        made.left = *left;
        made.right = *right;
        made.round = round;
        made.onLeft = onLeft;
        made.onRight = onRight;
        const double t = 0.5 * (edge.curveStart + edge.curveEnd);
        const Vec3 at = edge.exactCurve->evaluate(t);
        made.side = right->out(at).dot(made.intoLeft(at, made.along(t))) < 0.0 ? 1.0 : -1.0;
        return made;
    }

    /// The same, with the walls' places looked for from afar: where it runs far past a wall's end,
    /// the way from there may lead to another place that is nearest about itself.
    Blended fromAfar() const {
        Blended other = *this;
        other.places.clear();
        for (Skin* skin : {&other.left, &other.right}) {
            if (skin->spline) skin->spline->lookFromAfar();
        }
        for (std::optional<Skin>* skin : {&other.leftOnto, &other.rightOnto}) {
            if (*skin && (*skin)->spline) (*skin)->spline->lookFromAfar();
        }
        return other;
    }

    /// The way its own half-edge runs at @p t.
    Vec3 along(double t) const {
        const Vec3 way = edge->exactCurve->derivatives(t).d1.normalized();
        return edge->curveEnd < edge->curveStart ? way * -1.0 : way;
    }
    /// The left face is on the left, seen from outside.
    Vec3 intoLeft(const Vec3& at, const Vec3& way) const { return left.out(at).cross(way); }
    Vec3 intoRight(const Vec3& at, const Vec3& way) const { return way.cross(right.out(at)); }

    /// A section of the blend, and where on the edge it is.
    struct Section {
        double t = 0.0;     ///< of the edge's place nearest it
        Vec3 on;            ///< the place where the walls meet in it, on the edge or past its ends
        Vec3 at;            ///< the ball's centre, or the same place
        Vec3 along;         ///< what it is square to
        Vec3 first, other;  ///< where it touches the two walls

        double wide() const { return std::max(first.distanceTo(on), other.distanceTo(on)); }
    };

    /// The section at @p at, square to @p way there; nothing where a wall has no place so far away.
    std::optional<Section> sectionAt(const Vec3& at, const Vec3& way) const {
        Section made;
        made.at = at;
        made.along = way;
        made.t = edge->exactCurve->closestParameter(at);
        made.on = edge->exactCurve->evaluate(made.t);
        // Where the walls meet beyond the ball: the edge's place nearest it may be on its other
        // side.
        const std::optional<Vec3> corner =
            round ? shrunkFrom(at, way) : meet(left, 0.0, right, 0.0, at, way, made.on);
        if (corner) {
            made.on = *corner;
            made.t = edge->exactCurve->closestParameter(made.on);
        }
        if (round) {
            made.first = at + left.out(at) * (side * onLeft);
            made.other = at + right.out(at) * (side * onLeft);
            return made;
        }
        const auto first = meet(leftOnto.value_or(left), 0.0, ballRound(at, onLeft), 0.0, at, way,
                                at + intoLeft(at, way) * onLeft);
        const auto other = meet(rightOnto.value_or(right), 0.0, ballRound(at, onRight), 0.0, at,
                                way, at + intoRight(at, way) * onRight);
        if (!first || !other) return std::nullopt;
        made.first = *first;
        made.other = *other;
        return made;
    }

    /// All those that @p p is in: from every place along the edge, or a little past its ends, where
    /// it goes from behind the section to before it.
    std::vector<Section> through(const Vec3& p) const {
        if (places.empty()) lay();
        const auto past = [&](const Place& place) { return (p - place.at).dot(place.way); };
        std::vector<Section> all;
        for (std::size_t i = 1; i < places.size(); ++i) {
            if (!places[i - 1] || !places[i]) continue;
            Place lo = *places[i - 1];
            Place hi = *places[i];
            double byLo = past(lo);
            double byHi = past(hi);
            if ((byLo < 0.0) == (byHi < 0.0)) continue;
            // Where a straight line between the two would pass it, and halfway now and then: one
            // that is off to the same side twice running stands for half of what it is.
            const double close = 1e-14 * (1.0 + p.length());
            int same = 0;
            for (int k = 0; k < 60 && lo.at.distanceTo(hi.at) > 10.0 * close; ++k) {
                const double share = k % 8 == 7 ? 0.5 : byLo / (byLo - byHi);
                const Vec3 at = lo.at + (hi.at - lo.at) * share;
                const auto middle =
                    centreAt(at, (lo.way + (hi.way - lo.way) * share).normalized(), at);
                if (!middle) break;
                const double by = past(*middle);
                if ((by < 0.0) == (byLo < 0.0)) {
                    lo = *middle;
                    byLo = by;
                    if (same < 0) byHi *= 0.5;
                    same = -1;
                } else {
                    hi = *middle;
                    byHi = by;
                    if (same > 0) byLo *= 0.5;
                    same = 1;
                }
                if (std::abs(by) <= close) {
                    lo = *middle;
                    break;
                }
            }
            const auto made = sectionAt(lo.at, lo.way);
            if (made) all.push_back(*made);
        }
        return all;
    }

    /// How far a face of the blend, at @p q with the way out @p out there, is from this edge's.
    double off(const Vec3& q, const Vec3& out) const {
        if (round) {
            const Vec3 centre = q - out * (side * onLeft);
            // It touches them beside q: what they come to farther up is not between the two.
            const auto touches = [&](const Skin& wall) {
                return std::min(std::abs(wall.off(centre) + side * onLeft),
                                std::abs(wall.offAlong(q, centre) + side * onLeft));
            };
            return std::max(touches(left), touches(right));
        }
        double least = std::numeric_limits<double>::infinity();
        for (const Section& section : through(q)) {
            const Vec3 across = section.other - section.first;
            const double t =
                std::clamp((q - section.first).dot(across) / across.dot(across), 0.0, 1.0);
            least = std::min(least, q.distanceTo(section.first + across * t));
        }
        return least;
    }

    /// The same of a fillet's face whose radius changes: from the balls that stand square to a
    /// place of the edge and are as large as it has them by its length, each leaving its round in
    /// the plane through its centre and where it touches the walls. 0 past the balls at its ends.
    double offChanging(const Vec3& q) const {
        constexpr int kPanels = 48;
        const double step = (edge->curveEnd - edge->curveStart) / kPanels;
        const auto length = [&](double from, double to) {  // of the edge, by Simpson's rule
            constexpr int kSteps = 8;
            double all = 0.0;
            for (int k = 0; k <= kSteps; ++k) {
                const double t = from + (to - from) * k / kSteps;
                const double weight = k == 0 || k == kSteps ? 1.0 : k % 2 == 1 ? 4.0 : 2.0;
                all += weight * edge->exactCurve->derivatives(t).d1.length();
            }
            return all * std::abs(to - from) / (3.0 * kSteps);
        };
        std::array<double, kPanels + 1> done{};
        for (int k = 0; k < kPanels; ++k) {
            const double from = edge->curveStart + k * step;
            done.at(k + 1) = done.at(k) + length(from, from + step);
        }
        // The ball at @p t of the panel @p k: how far @p q is before its plane, and off it.
        struct Ball {
            double before = 0.0, off = 0.0;
        };
        const auto ballAt = [&](int k, double t) -> std::optional<Ball> {
            const double at = (done.at(k) + length(edge->curveStart + k * step, t)) / done.back();
            std::size_t i = 1;
            while (i + 1 < radii.size() && radii[i].at < at) ++i;
            const auto& [from, one] = radii[i - 1];
            const auto& [to, two] = radii[i];
            Blended ball = *this;
            ball.places.clear();
            ball.onLeft = one + (two - one) * (at - from) / (to - from);
            const auto centre = ball.grownAt(edge->exactCurve->evaluate(t), along(t));
            if (!centre) return std::nullopt;
            const Vec3 across = centre->way;
            return Ball{(q - centre->at).dot(across),
                        std::abs(q.distanceTo(centre->at) - ball.onLeft)};
        };
        double least = std::numeric_limits<double>::infinity();
        std::optional<Ball> last = ballAt(0, edge->curveStart);
        const std::optional<Ball> end = ballAt(kPanels - 1, edge->curveEnd);
        if (!isClosed() && (!last || last->before < 0.0 || !end || end->before > 0.0)) return 0.0;
        // Where the edge closes, a place in the first ball's plane is before neither or both.
        for (const std::optional<Ball>& at : {last, end}) {
            if (at && std::abs(at->before) < 1e-12 * (1.0 + q.length())) {
                least = std::min(least, at->off);
            }
        }
        for (int k = 0; k < kPanels; ++k) {
            double lo = edge->curveStart + k * step;
            double hi = lo + step;
            const std::optional<Ball> next = ballAt(k, hi);
            if (last && next && (last->before < 0.0) != (next->before < 0.0)) {
                std::optional<Ball> middle = next;
                for (int i = 0; i < 50 && middle; ++i) {
                    const double t = 0.5 * (lo + hi);
                    middle = ballAt(k, t);
                    if (middle) ((middle->before < 0.0) == (last->before < 0.0) ? lo : hi) = t;
                }
                if (middle) least = std::min(least, middle->off);
            }
            last = next;
        }
        return least;
    }

    /// The same of a fillet's face where its ball rolls on over the round of @p first, which was
    /// made before it, and one of its own walls: it touches the ball that left that.
    double offOver(const Blended& first, const Vec3& q, const Vec3& out) const {
        const Vec3 centre = q - out * (side * onLeft);
        const double wall = std::min(std::abs(left.off(centre) + side * onLeft),
                                     std::abs(right.off(centre) + side * onLeft));
        const double apart = std::abs(side * onLeft - first.side * first.onLeft);
        double least = std::numeric_limits<double>::infinity();
        for (const Section& section : first.through(centre)) {
            least = std::min(least, std::abs(centre.distanceTo(section.at) - apart));
        }
        return std::max(wall, least);
    }

    enum class Holds { No, Unsure, Past, Yes };

    /// Whether the blend takes, or adds, @p p: Past where only what is beyond the edge's ends
    /// does, or nearer them than three times what it reaches there, for there others cut it off,
    /// or it runs on. Unsure within @p near of where that changes.
    Holds holds(const Vec3& p, double near) const {
        const double one = -side * left.off(p);
        const double two = -side * right.off(p);
        if (std::min(std::abs(one), std::abs(two)) < near) return Holds::Unsure;
        if (one < 0.0 || two < 0.0) return Holds::No;
        if (standsStill()) return Holds::Unsure;
        const std::vector<Section> sections = through(p);
        Holds found = Holds::No;
        Holds most = Holds::Yes;
        for (const Section& section : sections) {
            // Where the ball is there at any place along the edge, it is not held at another.
            const double within = onLeft - p.distanceTo(section.at);
            if (round && within > -near) {
                most = std::min(most, within < near       ? Holds::Unsure
                                      : isWithin(section) ? Holds::No
                                                          : Holds::Past);
            }
            const auto in = isIn(section, p, near);
            Holds here = Holds::Unsure;
            if (in) {
                here = !*in                                 ? Holds::No
                       : isWithin(section) && !isPastEnd(p) ? Holds::Yes
                                                            : Holds::Past;
            }
            found = std::max(found, here);
        }
        return std::min(found, most);
    }

    /// This chamfer's piece along its own edge, on the wall of @p next that goes on from its own
    /// where the two edges meet; nothing where they share both walls, or none does.
    std::optional<Blended> onto(const Blended& next) const {
        const std::array<const topo::Vertex*, 2> ends = {edge->halfEdge->origin,
                                                         edge->halfEdge->twin->origin};
        const std::array<const topo::Vertex*, 2> its = {next.edge->halfEdge->origin,
                                                        next.edge->halfEdge->twin->origin};
        const std::array<const topo::Face*, 2> faces = {edge->halfEdge->face,
                                                        edge->halfEdge->twin->face};
        const std::array<const topo::Face*, 2> others = {next.edge->halfEdge->face,
                                                         next.edge->halfEdge->twin->face};
        for (const topo::Vertex* at : ends) {
            if (at != its[0] && at != its[1]) continue;
            for (const std::size_t i : {0u, 1u}) {
                for (const std::size_t k : {0u, 1u}) {
                    if (faces[i] != others[k] || faces[1 - i] == others[1 - k]) continue;
                    const Skin& own = i == 0 ? right : left;
                    const Skin& on = k == 0 ? next.right : next.left;
                    if (own.out(at->point).dot(on.out(at->point)) < 1.0 - 1e-6) continue;
                    Blended made = *this;
                    made.places.clear();
                    (i == 0 ? made.rightOnto : made.leftOnto) = on;
                    return made;
                }
            }
        }
        return std::nullopt;
    }

    /// Whether the ball at a section @p p is in is through a wall of @p other.
    bool isThrough(const Vec3& p, const Blended& other, double near) const {
        for (const Section& section : through(p)) {
            for (const Skin* wall : {&other.left, &other.right}) {
                if (side * wall->off(section.at) > near - onLeft) return true;
            }
        }
        return false;
    }

    /// Whether a section @p p is in touches a wall where @p other, of an edge that turns the other
    /// way, has covered that or taken it: the ball rolls on over what is there instead.
    bool isCovered(const Vec3& p, const Blended& other, double near) const {
        if (other.side == side) return false;
        for (const Section& section : through(p)) {
            for (const auto& [wall, at] :
                 {std::pair{&left, section.first}, std::pair{&right, section.other}}) {
                const Vec3 beside = at - wall->out(at) * (other.side * 4.0 * near);
                if (other.holds(beside, near) != Holds::No) return true;
            }
        }
        return false;
    }

    /// Whether @p p, which is between the walls, is in no ball that keeps to its side of both: that
    /// is what is taken, or filled, by its definition. Of all centres within a radius of it, none
    /// is that far from both. The sections above do not tell where the walls come so close that no
    /// ball goes between them, as at the tip of a long flat cut.
    bool isInNoBall(const Vec3& p, double near) const {
        const auto deep = [&](const Vec3& at) {
            return std::min(-side * left.off(at), -side * right.off(at));
        };
        std::mt19937 rng(1);
        Vec3 best = p;
        double most = deep(p);
        for (double step = 0.5 * onLeft; step > 0.1 * near; step *= 0.6) {
            for (int k = 0; k < 40; ++k) {
                const Vec3 one = left.out(best) * -side;
                const Vec3 two = right.out(best) * -side;
                const Vec3 way = k == 0   ? (one + two).normalized()
                                 : k == 1 ? one
                                 : k == 2 ? two
                                          : boolean_cases::randomDirection(rng);
                Vec3 to = best + way * step - p;
                if (to.length() > onLeft) to = to * (onLeft / to.length());
                const double there = deep(p + to);
                if (there <= most) continue;
                most = there;
                best = p + to;
            }
        }
        return most < onLeft - near;
    }

private:
    bool isClosed() const { return edge->halfEdge->origin == edge->halfEdge->twin->origin; }

    /// Whether the ball only turns, as in the end of a rod as large as itself, or is not known
    /// anywhere: it has no sections.
    bool standsStill() const {
        if (!round) return false;
        if (places.empty()) lay();
        const auto known = [](const std::optional<Place>& place) { return place.has_value(); };
        const auto first = std::find_if(places.begin(), places.end(), known);
        const auto stays = [&](const std::optional<Place>& place) {
            return !place || place->at.distanceTo((*first)->at) <= 1e-6 * onLeft;
        };
        return first == places.end() || std::all_of(first, places.end(), stays);
    }

    /// The ball's centre, or a place where the walls cross, and which way that runs on.
    struct Place {
        Vec3 at, way;
    };

    /// The one in the plane at @p on square to @p way, from @p from on.
    std::optional<Place> centreAt(const Vec3& on, const Vec3& way, const Vec3& from) const {
        return centreAt(on, way, from, round ? -side * onLeft : 0.0);
    }
    /// The same, as far as @p deep from both walls.
    std::optional<Place> centreAt(const Vec3& on, const Vec3& way, const Vec3& from,
                                  double deep) const {
        const auto at = meet(left, deep, right, deep, on, way, from);
        if (!at) return std::nullopt;
        const Vec3 runs = left.out(*at).cross(right.out(*at)).normalized();
        return Place{*at, runs.dot(way) < 0.0 ? runs * -1.0 : runs};
    }

    /// The one of a ball grown from nothing at @p on, a place of the edge that runs along @p way:
    /// of two that touch both walls in that plane, the one that is come to so.
    std::optional<Place> grownAt(const Vec3& on, const Vec3& way) const {
        if (!round) return centreAt(on, way, on);
        const auto at = grown(on, 0.0, -side * onLeft, on, way);
        return at ? centreAt(on, way, *at) : std::nullopt;
    }

    /// Where the ball at @p centre comes to when it shrinks to nothing in the plane there across
    /// @p way.
    std::optional<Vec3> shrunkFrom(const Vec3& centre, const Vec3& way) const {
        return grown(centre, -side * onLeft, 0.0, centre, way);
    }

    /// Where the centre that is @p deep from both walls at @p at, in the plane at @p on across
    /// @p way, comes to as that goes to @p to: by steps that go about where the walls there say, so
    /// that it is not found on another path.
    std::optional<Vec3> grown(Vec3 at, double deep, double to, const Vec3& on,
                              const Vec3& way) const {
        constexpr int kHalvings = 16;
        double step = (to - deep) / 12.0;
        for (int halved = 0; deep != to;) {
            const double next = std::abs(to - deep) <= 1.5 * std::abs(step) ? to : deep + step;
            const Vec3 one = left.out(at);
            const Vec3 two = right.out(at);
            const Vec3 by =
                (two.cross(way) + way.cross(one)) * ((next - deep) / one.dot(two.cross(way)));
            const std::optional<Vec3> then = meet(left, next, right, next, on, way, at + by);
            if (then && then->distanceTo(at + by) <= 0.5 * by.length()) {
                at = *then;
                deep = next;
                if (halved > 0) --halved, step *= 2.0;
            } else if (++halved <= kHalvings) {
                step *= 0.5;
            } else {
                return std::nullopt;
            }
        }
        return at;
    }

    /// The place about @p step on along the path from @p last, or back where that is less than
    /// nothing: halved, until the path goes straight on but for a little.
    std::optional<Place> onwards(const Place& last, double& step) const {
        constexpr int kHalvings = 24;
        for (int halved = 0; halved < kHalvings; ++halved, step *= 0.5) {
            const Vec3 next = last.at + last.way * step;
            const std::optional<Place> at = centreAt(next, last.way, next);
            if (at && at->way.dot(last.way) > 0.98 &&
                at->at.distanceTo(last.at) < 1.1 * std::abs(step)) {
                return at;
            }
        }
        return std::nullopt;
    }

    /// Lays the places: evenly along the edge, and on past the ends of one that has any, a
    /// hundred times as far as the blend is wide there: where it ends at a face that is nearly
    /// along it, it comes far.
    void lay() const {
        constexpr int kPlaces = 96;
        constexpr int kPast = 124;
        for (int i = 0; i <= kPlaces; ++i) {
            const double t = edge->curveStart + (edge->curveEnd - edge->curveStart) * i / kPlaces;
            places.push_back(grownAt(edge->exactCurve->evaluate(t), along(t)));
        }
        if (isClosed()) {
            if (round && !goOn(places)) layAround();
            return;
        }
        for (const double sense : {1.0, -1.0}) {
            std::optional<Place> last = sense > 0.0 ? places.back() : places.front();
            const auto section = last ? sectionAt(last->at, last->way) : std::nullopt;
            if (!section) continue;
            std::vector<std::optional<Place>> on;
            double step = sense * section->wide() / 32;
            double turned = 0.0;  // once round is enough
            for (int i = 0; last && turned < 2.0 * std::numbers::pi && i < kPast; ++i) {
                step *= 1.04;
                const Vec3 was = last->way;
                last = onwards(*last, step);
                on.push_back(last);
                if (last) turned += std::acos(std::min(1.0, was.dot(last->way)));
            }
            if (sense > 0.0) {
                places.insert(places.end(), on.begin(), on.end());
            } else {
                places.insert(places.begin(), on.rbegin(), on.rend());
            }
        }
    }

    /// Whether each of @p all is there and is before the next one.
    static bool goOn(const std::vector<std::optional<Place>>& all) {
        for (std::size_t i = 1; i < all.size(); ++i) {
            const std::optional<Place>& one = all[i - 1];
            const std::optional<Place>& two = all[i];
            if (!one || !two || one->way.dot(two->way) < 0.5) return false;
            const Vec3 between = two->at - one->at;
            if (between.dot(one->way) < 0.0 || between.dot(two->way) < 0.0) return false;
        }
        return true;
    }

    /// Lays the places of an edge that closes along the ball's own path: the planes square to the
    /// edge miss that, or meet it more than once, where the ball is about as round as the edge.
    void layAround() const {
        // From where the path runs most as the edge does.
        std::optional<Place> first;
        double most = 0.0;
        for (std::size_t i = 0; i < places.size(); ++i) {
            const double t = edge->curveStart + (edge->curveEnd - edge->curveStart) *
                                                    static_cast<double>(i) /
                                                    static_cast<double>(places.size() - 1);
            const double as = places[i] ? places[i]->way.dot(along(t)) : 0.0;
            if (as > most) {
                most = as;
                first = places[i];
            }
        }
        places.assign(1, first);
        if (!first) return;
        constexpr std::size_t kMost = 20000;
        double step = 0.1 * onLeft;
        double done = 0.0;
        while (places.size() < kMost) {
            const Place last = *places.back();
            const std::optional<Place> at = onwards(last, step);
            if (!at) break;
            const double before = (last.at - first->at).dot(first->way);
            const double after = (at->at - first->at).dot(first->way);
            if (done > 0.0 && before < 0.0 && after >= 0.0) {  // round again, or past beside it
                const double part = before / (before - after);
                const std::optional<Place> there =
                    centreAt(first->at, first->way, last.at + (at->at - last.at) * part);
                if (there && there->at.distanceTo(first->at) < 1e-6 * onLeft) {
                    places.push_back(first);
                    return;
                }
            }
            places.push_back(at);
            done += step;
            step *= 1.3;
        }
        places.clear();
        places.push_back(std::nullopt);  // not known
    }

    /// Between the two places @p section touches the walls at, and beyond the ball or the line
    /// there.
    std::optional<bool> isIn(const Section& section, const Vec3& p, double near) const {
        if (p.distanceTo(section.on) > 1.1 * section.wide()) return false;
        const Vec3 from = p - section.at;
        const Vec3 a = section.first - section.at;
        const Vec3 b = section.other - section.at;
        const Vec3 up = a.cross(b);
        if (round) {
            if (std::abs(from.length() - onLeft) < near) return std::nullopt;
            // The edge is the farthest from the ball of all there is between it and the walls.
            if (from.length() < onLeft || from.length() > 1.02 * section.on.distanceTo(section.at))
                return false;
            const double all = up.dot(up);
            const double x = from.cross(b).dot(up) / all;
            const double y = a.cross(from).dot(up) / all;
            if (std::min(std::abs(x), std::abs(y)) * onLeft < near) return std::nullopt;
            return x > 0.0 && y > 0.0;
        }
        const Vec3 square = up.cross(b - a).normalized();
        const double beyond = (from - a).dot(square) * (a.dot(square) > 0.0 ? -1.0 : 1.0);
        if (std::abs(beyond) < near) return std::nullopt;
        if (beyond < 0.0) return false;
        // Past a foot of the flat, it is where it can be seen from that; it may be over a groove.
        const double along = (from - a).dot(b - a) / (b - a).dot(b - a);
        if (along >= 0.0 && along <= 1.0) return true;
        const Vec3& foot = along < 0.0 ? section.first : section.other;
        constexpr int kSteps = 16;
        for (int k = 1; k < kSteps; ++k) {
            const Vec3 between = foot + (p - foot) * (static_cast<double>(k) / kSteps);
            const double out = std::max(side * left.off(between), side * right.off(between));
            if (out > near) return std::nullopt;
        }
        return true;
    }

    bool isOnPart(const Vec3& at) const {
        const model::exact::Probed is = model::exact::pointInSolid(*part, at, tolerance);
        return is.problem.empty() && is.where == model::exact::Where::On;
    }

    /// Whether the surface of a face that the edge ends at is between @p p and the middle of the
    /// edge: that runs on where the edge ends at a corner that turns in, and the blend stops at it.
    bool isPastEnd(const Vec3& p) const {
        const Vec3 middle = edge->exactCurve->evaluate(0.5 * (edge->curveStart + edge->curveEnd));
        for (const topo::HalfEdge* from : {edge->halfEdge, edge->halfEdge->twin}) {
            const topo::HalfEdge* h = from;
            do {
                if (h->face != edge->halfEdge->face && h->face != edge->halfEdge->twin->face) {
                    const auto end = Skin::of(*h->face);
                    if (!end || end->off(p) * end->off(middle) <= 0.0) return true;
                }
                h = h->twin->next;
            } while (h != from);
        }
        return false;
    }

    bool isWithin(const Section& section) const {
        const topo::Vertex& first = *edge->halfEdge->origin;
        const topo::Vertex& last = *edge->halfEdge->twin->origin;
        const double lo = std::min(edge->curveStart, edge->curveEnd);
        const double hi = std::max(edge->curveStart, edge->curveEnd);
        double t = section.t;
        if (edge->exactCurve->periodic()) {
            const double period = edge->exactCurve->range().max - edge->exactCurve->range().min;
            t -= period * std::floor((t - lo) / period);
        }
        if (t < lo || t > hi) return false;
        // On a curve that ends, what is past its end is nearest that. The curve may be a fit.
        const double fit = std::max(tolerance.linear, edge->tolerance);
        if (edge->exactCurve->evaluate(t).distanceTo(section.on) > 1e-6 * section.wide() + fit) {
            return false;
        }
        if (!isClosed() && std::min(section.on.distanceTo(first.point),
                                    section.on.distanceTo(last.point)) <= 3.0 * section.wide()) {
            return false;
        }
        // Where another of the part's faces is before it comes to its walls, it ends at that.
        return part == nullptr || (isOnPart(section.first) && isOnPart(section.other));
    }

    /// Of sections along the edge.
    mutable std::vector<std::optional<Place>> places;
};

/// What was asked of a blend.
struct Asked {
    bool round = true;
    std::vector<model::exact::BlendEdge> edges;  ///< a chamfer's by their names alone
    double onLeft = 0.0, onRight = 0.0;          ///< a chamfer's

    model::exact::BlendResult of(const topo::Solid& part) const {
        if (round) return model::exact::fillet(part, edges, "f");
        std::vector<topo::TopologyID> names;
        names.reserve(edges.size());
        for (const model::exact::BlendEdge& each : edges) names.push_back(each.edge);
        return model::exact::chamfer(part, names, onLeft, onRight, "f");
    }
};

/// What is wrong with @p result, made of @p part by @p asked, by @p count places about each edge;
/// empty when nothing is. The faces of the blend are where they should be, the others on the
/// part's; and what was taken, or added, is what lies between the ball, or the cut, and the walls:
/// no more, and all of it along each edge.
inline std::string wrongWith(const topo::Solid& part, const Asked& asked,
                             const model::exact::BlendResult& result, std::mt19937& rng,
                             int count) {
    const math::ModelTolerance tolerance = topo::exactTolerance(part);
    const double near = 20.0 * tolerance.linear;
    const auto said = [](const char* what, const Vec3& p, double by) {
        std::array<char, 200> text{};
        std::snprintf(text.data(), text.size(), "%s (%.17g, %.17g, %.17g), %.3g", what, p.x, p.y,
                      p.z, by);
        return std::string(text.data());
    };
    // The edges, those that carry on from the chosen ones with the sizes either way round.
    std::vector<std::vector<Blended>> edges;
    bool changes = false;
    for (const topo::Edge& edge : part.edges()) {
        const model::exact::BlendEdge* chosen = nullptr;
        for (const auto& each : asked.edges) {
            if (each.edge == edge.topoId) chosen = &each;
        }
        const bool follows = std::find(result.followed.begin(), result.followed.end(),
                                       edge.topoId) != result.followed.end();
        if (chosen == nullptr && !follows) continue;
        std::vector<Blended>& ways = edges.emplace_back();
        const auto add = [&](double onLeft, double onRight) {
            const auto made = Blended::of(edge, asked.round, onLeft, onRight);
            if (made) ways.push_back(*made);
        };
        if (!asked.round) {
            add(asked.onLeft, asked.onRight);
            if (follows && asked.onLeft != asked.onRight) add(asked.onRight, asked.onLeft);
        } else {
            for (const auto& each : asked.edges) {
                if (chosen != nullptr && &each != chosen) continue;
                if (each.radii.empty()) {
                    add(each.radius, each.radius);
                    continue;
                }
                changes = true;
                if (chosen != nullptr) {
                    add(each.radii.front().radius, each.radii.front().radius);
                    if (!ways.empty()) ways.back().radii = each.radii;
                } else {  // it carries on from an end of that one
                    add(each.radii.front().radius, each.radii.front().radius);
                    add(each.radii.back().radius, each.radii.back().radius);
                }
            }
        }
        if (ways.empty()) return "";  // a B-spline's: not known here
    }

    // And the chamfers' pieces between those of two edges.
    std::vector<Blended> between;
    for (const std::vector<Blended>& ways : edges) {
        for (const std::vector<Blended>& others : edges) {
            if (asked.round || &ways == &others) continue;
            for (const Blended& way : ways) {
                if (auto made = way.onto(others.front())) between.push_back(*std::move(made));
            }
        }
    }

    const SolidPtr all = model::exact::gather(result.bodies);
    if (all == nullptr) return "nothing is made";
    const model::exact::Operand before = model::exact::prepare(part, tolerance);
    const model::exact::Operand after = model::exact::prepare(*all, tolerance);
    if (!before.problem.empty() || !after.problem.empty()) {
        return "it cannot be laid out: " + before.problem + after.problem;
    }
    for (const model::exact::FaceDomain& face : after.faces) {
        const std::string name = face.face->topoId.tag();
        const bool blend = name.rfind("f/", 0) == 0;
        for (const Vec3& q : model::exact::placesIn(face, tolerance)) {
            if (!blend) {
                double off = std::numeric_limits<double>::infinity();
                for (const topo::Face& old : part.faces()) {
                    if (const auto skin = Skin::of(old)) {
                        off = std::min(off, std::abs(skin->off(q)));
                    } else {
                        const Vec2 at = old.exactSurface->invert(q);
                        off = std::min(off, old.exactSurface->evaluate(at.x, at.y).distanceTo(q));
                    }
                }
                if (off > near)
                    return said(("a face, " + name + ", is off the part's at").c_str(), q, off);
                continue;
            }
            const Vec2 uv = face.face->exactSurface->invert(q);
            const Vec3 out =
                face.face->exactSurface->normal(uv.x, uv.y) * (face.face->reversed ? -1.0 : 1.0);
            double off = std::numeric_limits<double>::infinity();
            for (const std::vector<Blended>& ways : edges) {
                for (const Blended& way : ways) {
                    off = std::min(off, way.radii.empty() ? way.off(q, out) : way.offChanging(q));
                }
            }
            for (const Blended& way : between) off = std::min(off, way.off(q, out));
            for (const std::vector<Blended>& ways : edges) {
                for (const std::vector<Blended>& firsts : edges) {
                    if (off <= near || !asked.round || &ways == &firsts) continue;
                    for (const Blended& way : ways) {
                        off = std::min(off, way.offOver(firsts.front(), q, out));
                    }
                }
            }
            for (const std::vector<Blended>& ways : edges) {
                for (const Blended& way : ways) {
                    if (off <= near || !way.radii.empty()) continue;
                    off = std::min(off, way.fromAfar().off(q, out));
                }
            }
            if (off > near) return said("a face of the blend is off its place at", q, off);
        }
    }
    if (changes) return "";
    for (std::vector<Blended>& ways : edges) {
        for (Blended& way : ways) {
            way.part = &before;
            way.tolerance = tolerance;
        }
    }

    for (const std::vector<Blended>& ways : edges) {
        const topo::Edge& edge = *ways.front().edge;
        const double size = std::max(asked.onLeft, ways.front().onLeft);
        for (int i = 0; i < count; ++i) {
            const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) *
                                                   boolean_cases::uniform(rng, 0.0, 1.0);
            const Vec3 way = boolean_cases::randomDirection(rng);
            const Vec3 p =
                edge.exactCurve->evaluate(t) + way * (size * boolean_cases::uniform(rng, 0.0, 1.5));
            const model::exact::Probed was = model::exact::pointInSolid(before, p, tolerance);
            const model::exact::Probed is = model::exact::pointInSolid(after, p, tolerance);
            if (!was.problem.empty() || !is.problem.empty()) continue;
            if (was.where == model::exact::Where::On || is.where == model::exact::Where::On) {
                continue;
            }
            const bool changed = was.where != is.where;
            bool may = false, must = false;
            for (const std::vector<Blended>& each : edges) {
                bool all = true;
                for (const Blended& it : each) {
                    const Blended::Holds holds = it.holds(p, near);
                    may = may || holds != Blended::Holds::No;
                    all = all && holds == Blended::Holds::Yes;
                }
                must = must || all;
            }
            // Where the ball that touches two walls is through a third that is blended with them,
            // the one that touches all three has turned back: nothing is left there.
            for (const std::vector<Blended>& one : edges) {
                for (const std::vector<Blended>& other : edges) {
                    if (may || !changed || !asked.round || &one == &other) continue;
                    may = one.front().isThrough(p, other.front(), near);
                }
            }
            for (const std::vector<Blended>& other : edges) {
                must = must && !ways.front().isCovered(p, other.front(), near);
            }
            const bool in = was.where == model::exact::Where::Inside;
            // An edge that sticks out takes only what was there, and one that turns in adds only
            // what was not.
            if (must && in != (ways.front().side > 0.0)) must = false;
            for (const std::vector<Blended>& each : edges) {
                for (const Blended& it : each) {
                    if (may || !changed) continue;
                    may = it.fromAfar().holds(p, near) != Blended::Holds::No ||
                          (asked.round && it.isInNoBall(p, near));
                }
            }
            if (changed && !may) return said("it takes or adds what it should not,", p, size);
            if (!changed && must) return said("it leaves what it should not,", p, size);
        }
    }
    return "";
}

// ---- Random parts to blend

/// A part of two random solids, joined, cut or crossed, of about @p size: those of @p onGrid stand
/// on round numbers, flush, touching and round one axis. Null where the two make nothing.
inline SolidPtr randomPart(unsigned seed, bool onGrid, double size = 1.0) {
    std::mt19937 rng(seed);
    // Every other one of the grid's is turned, so that no round number stays one to the last bit.
    const geo::Frame frame =
        onGrid && seed % 2 != 0 ? boolean_cases::randomFrame(rng, 0.0) : geo::Frame{};
    const boolean_cases::ShapePair pair =
        onGrid ? boolean_cases::pairOnGrid(rng, frame, size) : boolean_cases::randomPair(rng, size);
    const auto type = static_cast<model::BooleanType>(rng() % 3);
    const SolidPtr a = boolean_cases::renamed(pair.a.made(), "a");
    const SolidPtr b = boolean_cases::renamed(pair.b.made(), "b");
    model::exact::BooleanResult made = model::exact::combine(*a, *b, type);
    if (made.outcome != model::exact::BooleanOutcome::Made) return nullptr;
    SolidPtr part = std::move(made.bodies[rng() % made.bodies.size()]);
    model::nameEdgesLogically(*part);
    return part;
}

/// Whether the two faces of @p edge go over into one another.
inline bool isSmooth(const topo::Edge& edge) {
    const Vec3 on = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
    const auto out = [&](const topo::HalfEdge& half) {
        const geo::Surface& surface = *half.face->exactSurface;
        const Vec2 at = surface.invert(on);
        return surface.normal(at.x, at.y) * (half.face->reversed ? -1.0 : 1.0);
    };
    const Vec3 one = out(*edge.halfEdge);
    const Vec3 other = out(*edge.halfEdge->twin);
    return one.cross(other).length() < 1e-3 && one.dot(other) > 0.0;
}

/// A fillet or a chamfer of up to four edges of @p part, from a third of its extent down to a
/// three-hundredth. Nothing where every edge of it is smooth.
inline std::optional<Asked> randomBlend(const topo::Solid& part, unsigned seed) {
    std::vector<const topo::Edge*> edges;
    for (const topo::Edge& edge : part.edges()) {
        if (edge.alive && edge.exactCurve && !isSmooth(edge)) edges.push_back(&edge);
    }
    if (edges.empty()) return std::nullopt;
    std::mt19937 rng(seed);
    Asked asked;
    asked.round = rng() % 3 != 0;
    int many = 1;
    if (rng() % 4 == 0) many = 2 + static_cast<int>(rng() % 3);
    const double extent = topo::exactTolerance(part).linear * 1e7;
    asked.onLeft = extent * std::pow(10.0, boolean_cases::uniform(rng, -2.5, -0.5));
    asked.onRight = asked.onLeft;
    if (rng() % 2 == 0) asked.onRight *= boolean_cases::uniform(rng, 0.3, 3.0);
    std::set<const topo::Edge*> picked;
    for (int i = 0; i < many; ++i) picked.insert(edges[rng() % edges.size()]);
    for (const topo::Edge* edge : edges) {
        if (picked.count(edge) != 0) asked.edges.push_back({edge->topoId, asked.onLeft});
    }
    return asked;
}

/// @p asked with its sizes times @p by.
inline Asked scaled(Asked asked, double by) {
    asked.onLeft *= by;
    asked.onRight *= by;
    for (model::exact::BlendEdge& edge : asked.edges) {
        edge.radius *= by;
        for (model::exact::RadiusAt& stop : edge.radii) stop.radius *= by;
    }
    return asked;
}

/// The size a refusal says would fit, the first where it says two; 0 where it says none.
inline double fittingOf(const std::string& reason) {
    const auto at = reason.rfind(" would fit");
    const auto from = at == std::string::npos ? at : reason.rfind("; ", at);
    return from == std::string::npos ? 0.0 : std::strtod(reason.c_str() + from + 2, nullptr);
}

/// @p part with a random edge of it blended, as large as fits; @p part itself where none does.
inline SolidPtr blended(SolidPtr part, unsigned seed) {
    std::optional<Asked> asked = randomBlend(*part, seed);
    if (!asked) return part;
    asked->onRight = asked->onLeft;
    auto result = asked->of(*part);
    if (const double most = fittingOf(result.reason); most > 0.0) {
        *asked = scaled(*asked, 0.99 * most / asked->onLeft);
        result = asked->of(*part);
    }
    if (result.outcome != model::exact::BooleanOutcome::Made || result.bodies.size() != 1)
        return part;
    return std::move(result.bodies[0]);
}

}  // namespace hz::blend_cases
