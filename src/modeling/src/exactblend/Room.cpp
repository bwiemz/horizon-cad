#include "Room.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>

#include "../exactboolean/Probe.h"
#include "../exactboolean/Work.h"
#include "Offset.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How many places across a face, each way, and along an edge.
constexpr int kAcross = 6;
constexpr int kAlong = 5;
/// How much deeper than the walls, or shallower, a place has to be to say so: a part of them.
constexpr double kClear = 1e-3;
/// How far in from where three inner sides meet there must be room for that to be some: a part of
/// a wall.
constexpr double kIn = 1e-2;
/// How far from a wall, in walls, its inner side is followed to where it meets others.
constexpr double kReach = 1.5;
/// How often a place between two others is looked for that is nearer still.
constexpr int kNarrowings = 12;
/// How often a place that three round faces meet in is brought nearer.
constexpr int kNewton = 20;
/// In how many steps the way from the inside to a wall is gone along.
constexpr int kOnTheWay = 8;
/// The least of |det| for three directions to meet in one place.
constexpr double kAslant = 1e-6;

math::BoundingBox boxRound(const Vec3& p, double by) {
    return {p - Vec3(by, by, by), p + Vec3(by, by, by)};
}

/// Places all over @p face, on its surface.
std::vector<Vec2> placesOn(const FaceDomain& face, const math::ModelTolerance& tolerance) {
    std::vector<Vec2> places;
    for (int i = 0; i < kAcross; ++i) {
        for (int j = 0; j < kAcross; ++j) {
            const Vec2 uv(face.box.u.min + (face.box.u.max - face.box.u.min) * (i + 0.5) / kAcross,
                          face.box.v.min + (face.box.v.max - face.box.v.min) * (j + 0.5) / kAcross);
            if (pointInFace(face, uv, tolerance.linear) == Where::Inside) places.push_back(uv);
        }
    }
    return places;
}

class Room {
public:
    Room(const Operand& part, const std::vector<const FaceDomain*>& faces,
         const std::set<const topo::Face*>& open, double thickness, const Operand& inside,
         const std::string& feature, const math::ModelTolerance& tolerance)
        : m_part(part),
          m_inside(inside),
          m_thickness(thickness),
          m_near(thickness * (1.0 - kClear) - 10.0 * tolerance.linear),
          m_tolerance(tolerance) {
        std::map<const topo::Face*, int> numbers;
        for (const FaceDomain* face : faces) {
            numbers.emplace(face->face, static_cast<int>(m_sides.size()));
            Side& side = m_sides.emplace_back();
            side.face = face;
            side.isOpen = open.count(face->face) != 0;
            side.isFlat = face->face->exactSurface->kind() == geo::SurfaceKind::Plane;
            side.out = face->face->reversed ? -1.0 : 1.0;
        }
        for (const EdgeDomain& edge : part.edges) addEdge(edge, numbers);
        std::map<std::string, const FaceDomain*> left;
        for (const FaceDomain& face : inside.faces) left.emplace(nameOf(*face.face), &face);
        for (std::size_t s = 0; s < m_sides.size(); ++s) {
            const std::string name = nameOf(*m_sides[s].face->face);
            const std::string inner = innerName(feature, name);
            if (left.count(inner) == 0) m_gone.push_back(static_cast<int>(s));
            m_of.emplace(inner, static_cast<int>(s));
            for (int number = 0;; ++number) {
                const auto end = left.find(endName(feature, name, number));
                if (end == left.end()) break;
                m_of.emplace(end->first, static_cast<int>(s));
                m_sides[s].ends.push_back(end->second);
            }
        }
        for (const EdgeDomain* edge : m_rims) leanOut(*edge);
    }

    std::string lost() const {
        if (std::string shut = leftShut(); !shut.empty()) return shut;
        if (m_gone.empty()) return {};
        if (std::string thin = tooThin(); !thin.empty()) return thin;
        return tooFull();
    }

private:
    /// A face of the part's.
    struct Side {
        const FaceDomain* face = nullptr;
        bool isOpen = false;
        bool isFlat = false;
        double out = 1.0;  ///< the way out of the part along its surface's normal
        /// Its edges with another wall; those with an open face are where it may end.
        std::vector<const EdgeDomain*> edges = {};
        std::set<int> smooth = {};                 ///< the walls that it goes over into
        std::set<int> open = {};                   ///< the open faces beside it
        std::vector<const FaceDomain*> ends = {};  ///< where it ends square, of the inside
    };
    /// An edge past which the inner sides of the faces beside it go on, that of an open one being
    /// itself: where it turns in, until they meet; and from a wall that leans out from an open
    /// face, to that.
    struct Turn {
        const EdgeDomain* edge = nullptr;
        std::vector<int> sides = {};
        double reach = 0.0;  ///< how far from it they may
    };

    const Operand& m_part;
    const Operand& m_inside;
    double m_thickness;
    double m_near;  ///< a wall is too thin that is no thicker
    math::ModelTolerance m_tolerance;
    std::vector<Side> m_sides;
    std::vector<Turn> m_turns;
    std::vector<Turn> m_past;  ///< of those, between a wall and an open face, where it turns in
    std::vector<const EdgeDomain*> m_rims;  ///< between a wall and an open face
    std::vector<int> m_gone;                ///< the sides with no face in the inside
    std::map<std::string, int> m_of;        ///< the side that a face of the inside is of, by name

    static std::size_t at(int i) { return static_cast<std::size_t>(i); }
    std::string nameAt(int side) const { return nameOf(*m_sides[at(side)].face->face); }

    void addEdge(const EdgeDomain& edge, const std::map<const topo::Face*, int>& numbers) {
        const auto one = numbers.find(edge.edge->halfEdge->face);
        const auto two = numbers.find(edge.edge->halfEdge->twin->face);
        if (one == numbers.end() || two == numbers.end() || one == two) return;
        Side& a = m_sides[at(one->second)];
        Side& b = m_sides[at(two->second)];
        if (a.isOpen && b.isOpen) {
            a.open.insert(two->second);
            b.open.insert(one->second);
            return;
        }
        const bool isSmoothOne = isSmooth(*edge.edge);
        const double turns = turnOf(edge);
        if (a.isOpen || b.isOpen) {
            m_rims.push_back(&edge);
            const int wall = (a.isOpen ? two : one)->second;
            const int open = (a.isOpen ? one : two)->second;
            m_sides[at(wall)].open.insert(open);
            if (isSmoothOne) return;
            const double reach = kReach * m_thickness / std::abs(turns);
            const std::array<Vec3, 2> out = outBeside(edge, 0.5 * (edge.lo + edge.hi));
            if (turns < 0.0) {
                m_turns.push_back({&edge, {wall, open}, reach});
                m_past.push_back({&edge, {wall, open}, reach});
            } else if (out[0].dot(out[1]) > 0.0) {
                m_turns.push_back({&edge, {wall}, reach});
            }
            return;
        }
        a.edges.push_back(&edge);
        b.edges.push_back(&edge);
        if (isSmoothOne) {
            a.smooth.insert(two->second);
            b.smooth.insert(one->second);
        } else if (turns < 0.0) {
            m_turns.push_back({&edge, {one->second, two->second}, reachAt(edge)});
        }
    }

    /// Where the wall at @p edge, the smooth rim of an open face, has no inner side: that of one
    /// it goes over into, which leans out from the open face, goes on to that.
    void leanOut(const EdgeDomain& edge) {
        if (!isSmooth(*edge.edge)) return;
        const double mid = 0.5 * (edge.lo + edge.hi);
        const Vec3 p = edge.edge->exactCurve->evaluate(mid);
        const Vec3 out = outBeside(edge, mid)[0];
        for (const int gone : m_gone) {
            const Side& wall = m_sides[at(gone)];
            if (wall.isOpen || (edge.edge->halfEdge->face != wall.face->face &&
                                edge.edge->halfEdge->twin->face != wall.face->face)) {
                continue;
            }
            for (const int beside : wall.smooth) {
                const Vec3 leans = depthOf(m_sides[at(beside)], p).way * -1.0;
                const double turns = leans.cross(out).length();
                if (leans.dot(out) > 0.0 && turns > 0.0) {
                    m_turns.push_back({&edge, {beside}, kReach * m_thickness / turns});
                }
            }
        }
    }

    /// The ways out of the two faces beside @p edge at @p t.
    static std::array<Vec3, 2> outBeside(const EdgeDomain& edge, double t) {
        const Vec3 p = edge.edge->exactCurve->evaluate(t);
        const auto out = [&](const topo::Face& face) {
            const Vec2 uv = face.exactSurface->invert(p);
            return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
        };
        return {out(*edge.edge->halfEdge->face), out(*edge.edge->halfEdge->twin->face)};
    }

    /// The sine of the angle that the part's surface turns by at @p edge, less than 0 where it
    /// turns in: the least along it.
    static double turnOf(const EdgeDomain& edge) {
        const bool runsUp = edge.edge->curveEnd > edge.edge->curveStart;
        double least = 1.0;
        for (const double part : {0.1, 0.5, 0.9}) {
            const double t = edge.lo + (edge.hi - edge.lo) * part;
            const std::array<Vec3, 2> out = outBeside(edge, t);
            const Vec3 way = edge.edge->exactCurve->derivatives(t).d1 * (runsUp ? 1.0 : -1.0);
            least = std::min(least, out[0].cross(out[1]).dot(way) / way.length());
        }
        return least;
    }

    /// How far from @p edge, which turns in, the inner sides of the walls beside it meet.
    double reachAt(const EdgeDomain& edge) const {
        double farthest = 0.0;
        for (const double part : {0.1, 0.5, 0.9}) {
            const std::array<Vec3, 2> out = outBeside(edge, edge.lo + (edge.hi - edge.lo) * part);
            const double half = std::sqrt(std::max(0.5 * (1.0 + out[0].dot(out[1])), 1e-12));
            farthest = std::max(farthest, kReach * m_thickness / half);
        }
        return farthest;
    }

    // ---- How far things are

    /// How deep @p p is under all that the surface of @p side goes on as, and the way in there.
    Standing depthOf(const Side& side, const Vec3& p) const {
        const geo::Surface& surface = *side.face->face->exactSurface;
        Vec2 near(0.5 * (side.face->box.u.min + side.face->box.u.max),
                  0.5 * (side.face->box.v.min + side.face->box.v.max));
        if (!side.isFlat && surface.kind() != geo::SurfaceKind::Cone) near = surface.invert(p);
        const Standing standing = standingOf(surface, p, near);
        return {-standing.off * side.out, standing.way * -side.out};
    }

    /// The place on @p side, but for its rim, nearest @p p, where that is nearer than @p least.
    std::optional<Vec3> nearestOf(const Side& side, const Vec3& p, double least) const {
        if (!boxRound(p, least).intersects(side.face->bounds)) return std::nullopt;
        const geo::Surface& surface = *side.face->face->exactSurface;
        if (side.isFlat && std::abs(depthOf(side, p).off) >= least) return std::nullopt;
        const Vec2 uv = surface.invert(p);
        const Vec3 foot = surface.evaluate(uv.x, uv.y);
        std::optional<Vec3> nearest;
        const double off = foot.distanceTo(p);
        if (off < least && pointInFace(*side.face, uv, m_tolerance.linear) != Where::Outside) {
            nearest = foot;
            least = off;
        }
        for (const EdgeDomain* edge : side.edges) {
            if (!boxRound(p, least).intersects(edge->bounds)) continue;
            const Nearest on = nearestOn(*edge->edge->exactCurve, edge->lo, edge->hi, p);
            if (on.distance >= least) continue;
            nearest = edge->edge->exactCurve->evaluate(on.t);
            least = on.distance;
        }
        return nearest;
    }

    /// Whether some wall's rim is as near to @p p as @p least.
    bool isByRim(const Vec3& p, double least) const {
        const math::BoundingBox box = boxRound(p, least);
        return std::any_of(m_rims.begin(), m_rims.end(), [&](const EdgeDomain* edge) {
            return box.intersects(edge->bounds) &&
                   nearestOn(*edge->edge->exactCurve, edge->lo, edge->hi, p).distance <= least;
        });
    }

    // ---- Open faces

    /// The open face at which the inside does not come out, nor at another beside it.
    std::string leftShut() const {
        std::vector<int> found;
        std::set<int> opened;
        for (std::size_t s = 0; s < m_sides.size(); ++s) {
            const int side = static_cast<int>(s);
            if (m_sides[s].isOpen &&
                std::find(m_gone.begin(), m_gone.end(), side) == m_gone.end()) {
                found.push_back(side);
                opened.insert(side);
            }
        }
        while (!found.empty()) {
            const int side = found.back();
            found.pop_back();
            for (const int beside : m_sides[at(side)].open) {
                if (m_sides[at(beside)].isOpen && opened.insert(beside).second) {
                    found.push_back(beside);
                }
            }
        }
        for (const int side : m_gone) {
            if (m_sides[at(side)].isOpen && opened.count(side) == 0) {
                return "there is no room to open " + nameAt(side) + " between the walls round it";
            }
        }
        return {};
    }

    // ---- Walls that are too thin

    /// Whether the wall of @p side may be thinner by @p p: one that turns up from an open face ends
    /// on what that goes on as, and so does what it goes over into; and the square end of one
    /// stands on it.
    bool mayEndBy(int side, const Vec3& p) const {
        const double near = 10.0 * m_tolerance.linear;
        for (const Turn& turn : m_past) {
            const Side& open = m_sides[at(turn.sides[1])];
            if (!goesOver(turn.sides[0], side) ||
                !boxRound(p, turn.reach).intersects(turn.edge->bounds)) {
                continue;
            }
            const Vec2 uv = open.face->face->exactSurface->invert(p);
            if (depthOf(open, p).off > -near &&
                pointInFace(*open.face, uv, m_tolerance.linear) != Where::Inside) {
                return true;
            }
        }
        for (std::size_t s = 0; s < m_sides.size(); ++s) {
            for (const FaceDomain* end : m_sides[s].ends) {
                if (!boxRound(p, near).intersects(end->bounds)) continue;
                const geo::Surface& surface = *end->face->exactSurface;
                const Vec2 uv = surface.invert(p);
                if (surface.evaluate(uv.x, uv.y).distanceTo(p) <= near &&
                    pointInFace(*end, uv, near) != Where::Outside &&
                    goesOver(static_cast<int>(s), side)) {
                    return true;
                }
            }
        }
        return false;
    }

    /// Whether the wall @p from goes over into @p to, or into one that does.
    bool goesOver(int from, int to) const {
        std::set<int> all = {from};
        std::vector<int> found = {from};
        while (!found.empty()) {
            const int next = found.back();
            found.pop_back();
            if (next == to) return true;
            for (const int beside : m_sides[at(next)].smooth) {
                if (all.insert(beside).second) found.push_back(beside);
            }
        }
        return false;
    }

    /// Whether the way from @p p to @p foot is all in the part.
    bool isSeen(const Vec3& p, const Vec3& foot) const {
        for (int i = 1; i < kOnTheWay; ++i) {
            const Vec3 between = p + (foot - p) * (static_cast<double>(i) / kOnTheWay);
            if (pointInSolid(m_part, between, m_tolerance).where == Where::Outside) return false;
        }
        return true;
    }

    /// Whether @p foot, the place on @p side nearest @p p, is where that wall ends at an open face,
    /// and would be farther on were the wall to go on.
    bool isPastItsEnd(int side, const Vec3& foot, const Vec3& p) const {
        const topo::Face* wall = m_sides[at(side)].face->face;
        return std::any_of(m_rims.begin(), m_rims.end(), [&](const EdgeDomain* edge) {
            const topo::HalfEdge* half = edge->edge->halfEdge;
            const bool isTwins = half->twin->face == wall;
            if (!isTwins && half->face != wall) return false;
            const Nearest on = nearestOn(*edge->edge->exactCurve, edge->lo, edge->hi, foot);
            if (on.distance > kClear * m_thickness) return false;
            const bool runsUp = edge->edge->curveEnd > edge->edge->curveStart;
            const Vec3 way =
                edge->edge->exactCurve->derivatives(on.t).d1 * (runsUp != isTwins ? 1.0 : -1.0);
            const Vec3 past = way.cross(outBeside(*edge, on.t)[isTwins ? 1 : 0]);
            return past.dot(p - foot) > kClear * m_thickness * past.length();
        });
    }

    /// Whether the wall of @p side is too thin by @p p, a place of the inside.
    bool isThinBy(int side, const Vec3& p) const {
        const std::optional<Vec3> foot = nearestOf(m_sides[at(side)], p, m_near);
        if (!foot || isPastItsEnd(side, *foot, p)) return false;
        // Nor where the place is before it, past an end of it.
        const Side& wall = m_sides[at(side)];
        const geo::Surface& surface = *wall.face->face->exactSurface;
        const Vec2 uv = surface.invert(*foot);
        if (surface.normal(uv.x, uv.y).dot(p - *foot) * wall.out > 0.0) return false;
        return !mayEndBy(side, p) && isSeen(p, *foot);
    }

    std::string tooThin() const {
        std::vector<int> walls;
        for (std::size_t s = 0; s < m_sides.size(); ++s) {
            if (!m_sides[s].isOpen) walls.push_back(static_cast<int>(s));
        }
        const auto why = [&](int side) { return "the wall would be too thin by " + nameAt(side); };
        // By the inside's corners.
        for (const topo::Vertex* corner : m_inside.vertices) {
            for (const int side : walls) {
                if (isThinBy(side, corner->point)) return why(side);
            }
        }
        // Along its edges.
        for (const EdgeDomain& edge : m_inside.edges) {
            stopIfCancelled();
            const math::BoundingBox near = grown(edge.bounds, m_thickness);
            for (const int side : walls) {
                if (!near.intersects(m_sides[at(side)].face->bounds)) continue;
                for (const Vec3& p : nearestAlong(edge, m_sides[at(side)])) {
                    if (isThinBy(side, p)) return why(side);
                }
            }
        }
        // By its faces: where a corner of a wall stands over one, or one of the two is round.
        for (const FaceDomain& face : m_inside.faces) {
            stopIfCancelled();
            const geo::Surface& surface = *face.face->exactSurface;
            const bool isFlat = surface.kind() == geo::SurfaceKind::Plane;
            const math::BoundingBox near = grown(face.bounds, m_thickness);
            const auto overIt = [&](const Vec3& p) -> std::optional<Vec3> {
                if (!near.contains(p)) return std::nullopt;
                const Vec2 uv = surface.invert(p);
                const Vec3 foot = surface.evaluate(uv.x, uv.y);
                if (foot.distanceTo(p) >= m_near ||
                    pointInFace(face, uv, m_tolerance.linear) != Where::Inside) {
                    return std::nullopt;
                }
                return foot;
            };
            std::vector<Vec3> places;
            for (const int side : walls) {
                const Side& wall = m_sides[at(side)];
                if (!near.intersects(wall.face->bounds)) continue;
                for (const EdgeDomain* edge : wall.edges) {
                    const geo::Curve3& curve = *edge->edge->exactCurve;
                    const bool isBent = !isFlat || curve.kind() != geo::CurveKind::Line;
                    for (int i = 0; i <= kAlong + 1; ++i) {
                        if (!isBent && i > 0 && i <= kAlong) continue;
                        const auto foot = overIt(
                            curve.evaluate(edge->lo + (edge->hi - edge->lo) * i / (kAlong + 1.0)));
                        if (foot && isThinBy(side, *foot)) return why(side);
                    }
                }
                if (isFlat && wall.isFlat) continue;
                if (places.empty()) {
                    for (const Vec2& uv : placesOn(face, m_tolerance)) {
                        places.push_back(surface.evaluate(uv.x, uv.y));
                    }
                }
                for (const Vec3& p : places) {
                    if (isThinBy(side, p)) return why(side);
                }
            }
        }
        return {};
    }

    /// Places along @p edge, of the inside, one of which is as near to @p side as any of it is.
    std::vector<Vec3> nearestAlong(const EdgeDomain& edge, const Side& side) const {
        const geo::Curve3& curve = *edge.edge->exactCurve;
        const auto placeAt = [&](double t) { return curve.evaluate(t); };
        std::vector<Vec3> places;
        const bool isStraight = curve.kind() == geo::CurveKind::Line;
        if (isStraight && side.isFlat) {
            // Nearest an end of its, or where it passes an edge.
            places.push_back(placeAt(0.5 * (edge.lo + edge.hi)));
            for (const EdgeDomain* other : side.edges) {
                if (other->edge->exactCurve->kind() != geo::CurveKind::Line) continue;
                for (const double t : passes(edge, *other)) places.push_back(placeAt(t));
            }
            if (std::all_of(side.edges.begin(), side.edges.end(), [](const EdgeDomain* other) {
                    return other->edge->exactCurve->kind() == geo::CurveKind::Line;
                })) {
                return places;
            }
        }
        // As far as that is told by places along it, and then nearer.
        const auto offAt = [&](double t) {
            const Vec3 p = placeAt(t);
            const auto foot = nearestOf(side, p, 2.0 * m_thickness);
            return foot ? foot->distanceTo(p) : 2.0 * m_thickness;
        };
        const double step = (edge.hi - edge.lo) / (kAlong + 1.0);
        double best = edge.lo;
        double least = 1e300;
        for (int i = 0; i <= kAlong + 1; ++i) {
            const double t = edge.lo + step * i;
            const double off = offAt(t);
            if (off < least) {
                least = off;
                best = t;
            }
        }
        const double apart = placeAt(edge.lo + step).distanceTo(placeAt(edge.lo));
        if (least - apart < m_near && least < 2.0 * m_thickness) {
            double from = std::max(edge.lo, best - step);
            double to = std::min(edge.hi, best + step);
            for (int i = 0; i < kNarrowings; ++i) {
                const double one = from + 0.382 * (to - from);
                const double two = from + 0.618 * (to - from);
                if (offAt(one) < offAt(two)) {
                    to = two;
                } else {
                    from = one;
                }
            }
            places.push_back(placeAt(0.5 * (from + to)));
        }
        places.push_back(placeAt(best));
        return places;
    }

    /// Where along @p edge it is nearest @p other, both straight, but for its ends.
    static std::vector<double> passes(const EdgeDomain& edge, const EdgeDomain& other) {
        const geo::Curve3& one = *edge.edge->exactCurve;
        const geo::Curve3& two = *other.edge->exactCurve;
        const Vec3 a = one.evaluate(edge.lo);
        const Vec3 along = one.evaluate(edge.hi) - a;
        const Vec3 b = two.evaluate(other.lo);
        const Vec3 beside = two.evaluate(other.hi) - b;
        const Vec3 between = a - b;
        const double aa = along.dot(along);
        const double bb = beside.dot(beside);
        const double ab = along.dot(beside);
        const double both = aa * bb - ab * ab;
        // The place on the other nearest it, or where they run beside one another either end.
        std::vector<double> on = {0.0, 1.0};
        if (both > 1e-12 * aa * bb) {
            on = {
                std::clamp((aa * beside.dot(between) - ab * along.dot(between)) / both, 0.0, 1.0)};
        }
        std::vector<double> places;
        for (const double t : on) {
            const double s = (beside * t - between).dot(along) / aa;
            if (s > 0.0 && s < 1.0) places.push_back(edge.lo + (edge.hi - edge.lo) * s);
        }
        return places;
    }

    // ---- Room that is left

    /// Whether @p p is farther than the thickness from every wall, in the part, and not in the
    /// inside; and not behind an inner side that goes on past its wall's end.
    bool isRoom(const Vec3& p) const {
        const double least = m_thickness * (1.0 + 0.5 * kClear);
        for (const Side& side : m_sides) {
            if (!side.isOpen && nearestOf(side, p, least)) return false;
        }
        if (isByRim(p, least)) return false;
        for (const Turn& turn : m_turns) {
            if (!boxRound(p, turn.reach).intersects(turn.edge->bounds)) continue;
            if (std::all_of(turn.sides.begin(), turn.sides.end(),
                            [&](int side) {
                                const Side& own = m_sides[at(side)];
                                return depthOf(own, p).off < depthAt(own);
                            }) &&
                nearestOn(*turn.edge->edge->exactCurve, turn.edge->lo, turn.edge->hi, p).distance <
                    turn.reach) {
                return false;
            }
        }
        return pointInSolid(m_part, p, m_tolerance).where == Where::Inside &&
               pointInSolid(m_inside, p, m_tolerance).where == Where::Outside;
    }

    double depthAt(const Side& side) const { return side.isOpen ? 0.0 : m_thickness; }

    /// The place from @p p where all of @p sides are as deep as they should be, or a step on into
    /// the room from there.
    std::optional<Vec3> inFrom(const std::array<const Side*, 3>& sides, Vec3 p) const {
        const bool isFlat =
            std::all_of(sides.begin(), sides.end(), [](const Side* side) { return side->isFlat; });
        for (int i = 0; i < kNewton; ++i) {
            std::array<Standing, 3> deep;
            std::array<double, 3> left = {};
            double most = 0.0;
            for (std::size_t s = 0; s < 3; ++s) {
                deep[s] = depthOf(*sides[s], p);
                left[s] = depthAt(*sides[s]) - deep[s].off;
                most = std::max(most, std::abs(left[s]));
            }
            const std::array<Vec3, 3> across = {deep[1].way.cross(deep[2].way),
                                                deep[2].way.cross(deep[0].way),
                                                deep[0].way.cross(deep[1].way)};
            const double all = deep[0].way.dot(across[0]);
            if (!(std::abs(all) > kAslant)) return std::nullopt;
            const auto moved = [&](const std::array<double, 3>& by) {
                return (across[0] * by[0] + across[1] * by[1] + across[2] * by[2]) / all;
            };
            if (most <= 1e-6 * m_thickness || (isFlat && i > 0)) {
                const double in = kIn * m_thickness;
                return p + moved({in, in, in});
            }
            p = p + moved(left);
        }
        return std::nullopt;
    }

    std::string tooFull() const {
        // Inside of a face that has none in the inside.
        for (const int number : m_gone) {
            stopIfCancelled();
            const Side& side = m_sides[at(number)];
            const geo::Surface& surface = *side.face->face->exactSurface;
            for (const Vec2& uv : placesOn(*side.face, m_tolerance)) {
                const Vec3 in = surface.normal(uv.x, uv.y) * -side.out;
                // Where it is open there is no wall to go through first.
                const double deep = side.isOpen ? kClear : 1.0 + kClear;
                if (isRoom(surface.evaluate(uv.x, uv.y) + in * (m_thickness * deep))) {
                    return lostBy(number);
                }
            }
        }
        // Behind the faces of the inside, where one goes on past the end of its wall.
        for (const FaceDomain& face : m_inside.faces) {
            stopIfCancelled();
            const geo::Surface& surface = *face.face->exactSurface;
            const auto of = m_of.find(nameOf(*face.face));
            const double way = (face.face->reversed ? -1.0 : 1.0) * kIn * m_thickness;
            std::vector<Vec2> places = placesOn(face, m_tolerance);
            addPlacesByEdges(face, places);
            for (const Vec2& uv : places) {
                if (isRoom(surface.evaluate(uv.x, uv.y) + surface.normal(uv.x, uv.y) * way)) {
                    return of != m_of.end() ? lostBy(of->second) : "some of its room would be lost";
                }
            }
        }
        // Where three of those meet that are by such a one.
        std::vector<int> near;
        std::vector<math::BoundingBox> round;
        const double reach = kReach * m_thickness;
        for (std::size_t s = 0; s < m_sides.size(); ++s) {
            const Side& side = m_sides[s];
            if (side.face->face->exactSurface->kind() == geo::SurfaceKind::Nurbs) continue;
            const math::BoundingBox box = grown(side.face->bounds, reach);
            const bool isBy = std::any_of(m_gone.begin(), m_gone.end(), [&](int gone) {
                return grown(m_sides[at(gone)].face->bounds, reach).intersects(box);
            });
            if (!isBy) continue;
            near.push_back(static_cast<int>(s));
            round.push_back(box);
        }
        const std::size_t count = near.size();
        for (std::size_t i = 0; i < count; ++i) {
            stopIfCancelled();
            for (std::size_t j = i + 1; j < count; ++j) {
                if (!round[i].intersects(round[j])) continue;
                for (std::size_t k = j + 1; k < count; ++k) {
                    if (!round[i].intersects(round[k]) || !round[j].intersects(round[k])) continue;
                    const std::array<const Side*, 3> sides = {
                        &m_sides[at(near[i])], &m_sides[at(near[j])], &m_sides[at(near[k])]};
                    for (const Vec3& from : startsOf(sides)) {
                        const std::optional<Vec3> p = inFrom(sides, from);
                        if (!p || !round[i].contains(*p) || !round[j].contains(*p) ||
                            !round[k].contains(*p) || !isRoom(*p)) {
                            continue;
                        }
                        return lostBy(near[i]);
                    }
                }
            }
        }
        return {};
    }

    /// Adds places in @p face by each of its edges.
    void addPlacesByEdges(const FaceDomain& face, std::vector<Vec2>& places) const {
        const geo::Surface& surface = *face.face->exactSurface;
        const double in = kIn * m_thickness;
        for (const auto& ring : face.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->pcurve == nullptr) continue;
                for (int i = 1; i <= kAlong; ++i) {
                    const double t =
                        h->pcurveStart + (h->pcurveEnd - h->pcurveStart) * i / (kAlong + 1.0);
                    const Vec2 uv = h->pcurve->evaluate(t);
                    const Vec2 way =
                        h->pcurve->derivative(t) * (h->pcurveEnd > h->pcurveStart ? 1.0 : -1.0);
                    const geo::SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
                    // Its face is to the left of it, as seen from outside.
                    const Vec3 along = d.du * way.x + d.dv * way.y;
                    const Vec3 out =
                        surface.normal(uv.x, uv.y) * (face.face->reversed ? -1.0 : 1.0);
                    const Vec3 left = out.cross(along) / along.length();
                    if (!std::isfinite(left.x)) continue;
                    const Vec2 by = surface.invert(d.point + left * in);
                    if (pointInFace(face, by, m_tolerance.linear) == Where::Inside) {
                        places.push_back(by);
                    }
                }
            }
        }
    }

    std::string lostBy(int side) const {
        return "some of the room by " + nameAt(side) + " would be lost";
    }

    /// Where to look from for the places in which the inner sides of @p sides meet: one will do
    /// where all are flat; round ones may have several.
    std::vector<Vec3> startsOf(const std::array<const Side*, 3>& sides) const {
        std::vector<Vec3> starts;
        const auto round = std::find_if(sides.begin(), sides.end(),
                                        [](const Side* side) { return !side->isFlat; });
        if (round == sides.end()) return {sides[0]->face->bounds.center()};
        const Side& side = **round;
        const geo::Surface& surface = *side.face->face->exactSurface;
        const geo::intersect::UvBox& box = side.face->box;
        for (const double u : {0.05, 0.35, 0.65, 0.95}) {
            for (const double v : {0.1, 0.9}) {
                const Vec2 uv(box.u.min + (box.u.max - box.u.min) * u,
                              box.v.min + (box.v.max - box.v.min) * v);
                starts.push_back(surface.evaluate(uv.x, uv.y) -
                                 surface.normal(uv.x, uv.y) * (side.out * depthAt(side)));
            }
        }
        return starts;
    }
};

}  // namespace

std::string innerName(const std::string& feature, const std::string& name) {
    return feature + "/inner:" + name;
}

std::string endName(const std::string& feature, const std::string& name, int number) {
    return feature + "/end:" + (number == 0 ? "" : std::to_string(number) + ":") + name;
}

std::string roomLostBy(const Operand& part, const std::vector<const FaceDomain*>& faces,
                       const std::set<const topo::Face*>& open, double thickness,
                       const Operand& inside, const std::string& feature,
                       const math::ModelTolerance& tolerance) {
    return Room(part, faces, open, thickness, inside, feature, tolerance).lost();
}

}  // namespace hz::model::exact
