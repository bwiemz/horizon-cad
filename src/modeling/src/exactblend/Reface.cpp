#include "Reface.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../exactboolean/Operand.h"
#include "../exactboolean/Work.h"
#include "Across.h"
#include "Offset.h"
#include "Through.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// The steps in which a place is followed from where it was to where it is to be, and those of
/// Newton's method in each.
constexpr int kSteps = 8;
constexpr int kNewton = 25;
/// It is there when it is off by no more than this part of the tolerance, and on the way when it is
/// by no more than this part of the way.
constexpr double kThere = 1e-4;
constexpr double kOnTheWay = 1e-3;
/// Two faces that are creased by less than this, a sine, by some place of their edge may cross more
/// than once by it, or all but touch: where it goes is told by where it was.
constexpr double kFading = 0.05;
/// At how many places along an edge, and one more, that is looked at.
constexpr int kFadeLooks = 8;
/// And along one that is not there all along, to see where it is.
constexpr int kLooks = 32;
/// By less than the first of these they do not tell where along both of them that is, and by more
/// than the second they do.
constexpr std::array<double, 2> kTells = {1e-5, 1e-4};
/// Two that are creased by less than about this, a sine, do not tell it well: a hair that either is
/// off makes much there.
constexpr double kHardly = 1e-2;
/// How far off both surfaces an edge that is told so is at most, in tolerances, and one that is to
/// be smooth.
constexpr double kOffFading = 0.25;
constexpr double kOffSmooth = 0.5;
/// The most of an edge's length that its course goes on by past an end of it, and the least.
constexpr double kMostPast = 0.5;
constexpr double kLeastPast = 1.0 / 256.0;
/// How near to where its surfaces end that is, as a part of it.
constexpr double kEndsAt = 1e-9;
/// A place is on a course that comes this near it, in tolerances.
constexpr double kNear = 4.0;
/// The most times that what has no place is taken out and the rest looked at again.
constexpr int kRounds = 24;
/// The most faces round a corner that may come apart into several.
constexpr std::size_t kMostRound = 7;
/// How far a curve that is fitted stands off at most, as a part of the tolerance.
constexpr double kShare = 0.02;
/// Two surfaces that touch, and are fitted, are both come to where that is to within this part.
constexpr double kFitted = 0.05;
/// A border that turns by more than this, in radians, goes back beside itself.
constexpr double kBack = 3.0;
/// How far past an edge its surfaces are looked at, as a part of it.
constexpr double kPast = 0.1;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// A surface a place is to come to, and where on it that is.
struct Bound {
    const geo::Surface* surface = nullptr;
    Vec2 near;
};

bool isFinite(const Vec3& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

/// How far @p p is off each of @p bounds, and in which direction that grows.
void standTo(std::vector<Bound>& bounds, const Vec3& p, Eigen::VectorXd& off,
             Eigen::MatrixXd& way) {
    for (std::size_t i = 0; i < bounds.size(); ++i) {
        const Standing s = standingOf(*bounds[i].surface, p, bounds[i].near);
        const auto row = static_cast<Eigen::Index>(i);
        off(row) = s.off;
        way.row(row) << s.way.x, s.way.y, s.way.z;
    }
}

/// How near a place has come to where it is to be.
enum class Come { Nowhere, Nearly, There };

/// Moves @p p to where it is as far off each of @p bounds as @p target says, to within @p enough,
/// or, where that @p isLast, as near as rounding lets it: nearly, where two touch and are fitted.
/// Two that are creased by no more than @p tells do not tell where along both of them it is.
Come moveTo(Vec3& p, std::vector<Bound>& bounds, const Eigen::VectorXd& target, double enough,
            bool isLast, double tells) {
    Eigen::VectorXd off(target.size());
    Eigen::MatrixXd way(target.size(), 3);
    double least = 1e300;
    double most = 1e300;
    for (int i = 0; i < kNewton; ++i) {
        standTo(bounds, p, off, way);
        const Eigen::VectorXd left = target - off;
        most = left.cwiseAbs().maxCoeff();
        if (!std::isfinite(most)) return Come::Nowhere;
        // On, as long as that brings it nearer.
        if (most <= enough && (!isLast || most >= 0.5 * least)) break;
        least = std::min(least, most);
        // Along those that do not tell it stays.
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> solver;
        solver.setThreshold(tells);
        const Eigen::Vector3d move = solver.compute(way).solve(left);
        p = p + Vec3(move.x(), move.y(), move.z());
        if (!isFinite(p)) return Come::Nowhere;
    }
    if (most <= enough) return Come::There;
    return isLast && most <= kFitted / kThere * enough ? Come::Nearly : Come::Nowhere;
}

/// The place on all of @p bounds that @p from goes to when it is as far from each of them, less and
/// less, as it is now, and how near them that is. As moveTo of what @p tells.
std::pair<Vec3, Come> settledBy(const Vec3& from, std::vector<Bound>& bounds, double close,
                                double tells) {
    Eigen::VectorXd first(static_cast<Eigen::Index>(bounds.size()));
    Eigen::MatrixXd way(first.size(), 3);
    standTo(bounds, from, first, way);
    const double far = first.cwiseAbs().maxCoeff();
    if (!std::isfinite(far)) return {from, Come::Nowhere};
    Vec3 p = from;
    Come come = Come::Nowhere;
    for (int step = 1; step <= kSteps; ++step) {
        const bool isLast = step == kSteps;
        const double enough = isLast ? kThere * close : std::max(kOnTheWay * far, kThere * close);
        const Eigen::VectorXd target = first * (1.0 - static_cast<double>(step) / kSteps);
        come = moveTo(p, bounds, target, enough, isLast, tells);
        if (come == Come::Nowhere) break;
    }
    return {p, come};
}

/// The same; nothing where there is none. Two that touch at a corner do tell where along both of
/// them that is, however little, unless one is fitted: by the hair that it is off it is anywhere.
/// Beside it one is near both all the same, by the square of how far. Two that run on into one
/// another do not tell, and what they seem to say may be far off.
std::optional<Vec3> settled(const Vec3& from, std::vector<Bound>& bounds, double close) {
    constexpr double kAllBut = 1e-12;
    constexpr double kBeside = 1000.0;
    constexpr std::size_t kCorner = 3;
    std::vector<Bound> again = bounds;
    const auto [p, come] = settledBy(from, bounds, close, kTells[0]);
    if (bounds.size() >= kCorner && std::none_of(bounds.begin(), bounds.end(), [](const Bound& b) {
            return b.surface->kind() == geo::SurfaceKind::Nurbs;
        })) {
        const auto [finer, isThere] = settledBy(from, again, close, kAllBut);
        if (isThere == Come::There &&
            (come != Come::There || finer.distanceTo(p) <= kBeside * close)) {
            bounds = std::move(again);
            return finer;
        }
    }
    return come == Come::Nowhere ? std::nullopt : std::optional<Vec3>(p);
}

/// Whether @p p is on the surface of @p bound itself, and not on what it would go on as past where
/// it ends.
bool isOn(Bound bound, const Vec3& p, double close) {
    if (bound.surface->kind() != geo::SurfaceKind::Nurbs) return true;
    standingOf(*bound.surface, p, bound.near);
    return bound.surface->evaluate(bound.near.x, bound.near.y).distanceTo(p) <= close;
}

/// Where the parameter @p t of a closed curve is nearest @p near, whole @p period s away.
double nearestTurn(double t, double near, double period) {
    return period > 0.0 ? t + period * std::round((near - t) / period) : t;
}

double periodOf(const geo::Curve3& curve) {
    return curve.periodic() ? curve.range().max - curve.range().min : 0.0;
}

class Refacing {
public:
    Refacing(Net net, std::vector<NewFace> faces, const math::ModelTolerance& tolerance,
             const RefaceRules& rules)
        : m_net(std::move(net)),
          m_faces(std::move(faces)),
          m_tolerance(tolerance),
          m_rules(rules) {}

    Refaced made() {
        Refaced result;
        result.problem = dropRoundings();
        for (int round = 0; result.problem.empty(); ++round) {
            if (round == kRounds) {
                result.problem = lost("it could not be told what is left of its inside");
                break;
            }
            stopIfCancelled();
            m_net.join();
            result.problem = place();
            if (!result.problem.empty()) break;
            if (m_isApart) continue;
            bool isAnyTurned = !m_turned.empty();
            for (std::size_t f = 0; f < m_net.faces.size() && result.problem.empty(); ++f) {
                const Passed passed = sidesOf(static_cast<int>(f));
                isAnyTurned = isAnyTurned || passed == Passed::All;
                if (passed == Passed::Some) {
                    result.problem =
                        "the sides of " + nameOf(static_cast<int>(f)) + " run into one another";
                }
            }
            if (!result.problem.empty() || !isAnyTurned) break;
            result.problem = dropTurned();
        }
        if (result.problem.empty()) result.body = body(result.problem);
        // A seam laid since may cut an edge that comes round on itself elsewhere than where it
        // starts: it is still one, and starts there.
        if (result.body && startAtSeams(*result.body)) {
            std::string problem;
            if (auto again = body(problem)) result.body = std::move(again);
        }
        if (result.body) result.fates = fatesIn(*result.body);
        result.isLost = !result.body && m_isLost;
        return result;
    }

private:
    Net m_net;
    std::vector<NewFace> m_faces;
    math::ModelTolerance m_tolerance;
    const RefaceRules& m_rules;
    std::vector<Vec3> m_corners;
    std::vector<Stretch> m_along;
    /// The edges that run the other way, or nowhere, now.
    std::set<int> m_turned;
    /// The edges whose course is told by where they were, though they are creased.
    std::set<int> m_told;
    /// Those of them whose faces do not go together all along where they were, but where their
    /// course says that it goes.
    std::set<int> m_shorter;
    /// Whether what stopped it is that it could not be found what stands there.
    bool m_isLost = false;

    std::string lost(std::string why) {
        m_isLost = true;
        return why;
    }
    /// A corner was made several, and nothing is placed.
    bool m_isApart = false;
    /// Curves that others were joined from.
    mutable std::vector<std::shared_ptr<const geo::IntersectionCurve>> m_kept;

    const NewFace& face(int number) const { return m_faces[at(number)]; }
    const std::string& nameOf(int number) const { return m_faces[at(number)].name; }
    std::string between(const Net::Edge& edge) const {
        return nameOf(edge.faces[0]) + " and " + nameOf(edge.faces[1]);
    }

    // ---- Faces that go

    /// Takes out the faces with no surface: across them their edges are as good as points.
    std::string dropRoundings() {
        std::set<int> gone;
        for (std::size_t f = 0; f < m_faces.size(); ++f) {
            if (!m_faces[f].surface) gone.insert(static_cast<int>(f));
        }
        std::set<int> across;
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive) continue;
            const std::size_t count = gone.count(edge.faces[0]) + gone.count(edge.faces[1]);
            // One that was put in lies along it.
            const bool isAlong = edge.smooth || m_net.faces[at(edge.faces[0])].was == nullptr ||
                                 m_net.faces[at(edge.faces[1])].was == nullptr;
            if (count == 2 || (count == 1 && !isAlong)) across.insert(static_cast<int>(e));
        }
        return drop(gone, across);
    }

    /// Takes out the faces that are turned over.
    std::string dropTurned() {
        std::set<int> across = std::move(m_turned);
        m_turned.clear();
        // One that was put in is a point where both faces beside it go over into the open one.
        for (auto it = across.begin(); it != across.end();) {
            if (m_net.edges[at(*it)].isLink) {
                m_net.collapse(*it);
                it = across.erase(it);
            } else {
                ++it;
            }
        }
        std::set<int> gone;
        for (std::size_t f = 0; f < m_net.faces.size(); ++f) {
            if (m_net.faces[f].alive && isTurned(static_cast<int>(f), across)) {
                gone.insert(static_cast<int>(f));
            }
        }
        keepCrossed(gone, across);
        if (m_rules.keepsAll && !gone.empty()) {
            return nameOf(*gone.begin()) + " would have no place left";
        }
        // One between two that stay goes to a corner, where what is at its ends meets instead.
        for (const int e : across) {
            const Net::Edge& edge = m_net.edges[at(e)];
            if (gone.count(edge.faces[0]) + gone.count(edge.faces[1]) == 0 &&
                (edge.smooth || edge.closes() || m_rules.keepsAll)) {
                return "there is no place left between " + between(edge);
            }
        }
        return drop(gone, across);
    }

    std::string drop(const std::set<int>& gone, const std::set<int>& across) {
        for (const int f : gone) {
            if (std::string why = passes(f, across); !why.empty()) return why;
        }
        // A loop that goes to a point is a hole that fills up, or all there was of its face.
        std::set<int> all = gone;
        for (std::size_t f = 0; f < m_net.faces.size(); ++f) {
            const int face = static_cast<int>(f);
            if (!m_net.faces[f].alive || gone.count(face) != 0) continue;
            for (const std::vector<Net::Way>& loop : m_net.faces[f].loops) {
                if (std::all_of(loop.begin(), loop.end(),
                                [&](const auto& way) { return across.count(way.edge) != 0; }) &&
                    isRound(face, loop)) {
                    all.insert(face);
                }
            }
        }
        for (const int e : across) m_net.collapse(e);
        for (const int f : all) {
            if (m_rules.keepsAll && m_net.closeToPoint(f)) continue;
            if (std::string why = m_net.close(f); !why.empty()) {
                return nameOf(f) + " has no place left: " + why;
            }
        }
        bool isAny = false;
        for (Net::Face& face : m_net.faces) {
            isAny = isAny || face.alive;
            face.loops.erase(std::remove_if(face.loops.begin(), face.loops.end(),
                                            [](const auto& loop) { return loop.empty(); }),
                             face.loops.end());
        }
        return isAny ? "" : "nothing is left of its inside";
    }

    /// Whether @p f is within @p loop, a small one, rather than round it.
    bool isRound(int f, const std::vector<Net::Way>& loop) const {
        std::vector<Vec3> places;
        for (const Net::Way& way : loop) {
            const std::vector<Net::Place>& along = m_net.edges[at(way.edge)].places;
            for (std::size_t i = 0; i + 1 < along.size(); ++i) {
                places.push_back(along[way.forward ? i : along.size() - 1 - i].at);
            }
        }
        Vec3 middle;
        for (const Vec3& p : places) middle = middle + p / static_cast<double>(places.size());
        Vec3 area;
        for (std::size_t i = 0; i < places.size(); ++i) {
            area = area + (places[i] - middle).cross(places[(i + 1) % places.size()] - middle);
        }
        const topo::Face* was = m_net.faces[at(f)].was;
        const geo::Surface& surface = was != nullptr ? *was->exactSurface : *face(f).surface;
        const Vec2 uv = surface.invert(middle);
        return surface.normal(uv.x, uv.y).dot(area) * (face(f).reversed ? -1.0 : 1.0) > 0.0;
    }

    /// Why @p f does not run from one of its sides to the other all along: an edge across it that
    /// comes back to the side it leaves is something else's that runs into it. Empty where it does.
    std::string passes(int f, const std::set<int>& across) const {
        for (const std::vector<Net::Way>& loop : m_net.faces[at(f)].loops) {
            const std::size_t count = loop.size();
            const auto goes = [&](std::size_t i) {
                return across.count(loop[i % count].edge) != 0;
            };
            for (std::size_t i = 0; i < count; ++i) {
                if (goes(i) || !goes(i + 1)) continue;
                std::size_t next = i + 1;
                while (goes(next)) ++next;
                if (next % count != i &&
                    m_net.beyond(loop[i]) == m_net.beyond(loop[next % count])) {
                    return nameOf(m_net.beyond(loop[i + 1 < count ? i + 1 : 0])) + " runs into " +
                           nameOf(f) + ", which has no place left";
                }
            }
        }
        return {};
    }

    /// Whether @p f is turned over, @p across being the edges that are: all those between its two
    /// sides, or, where it is a ring, each side past the other.
    bool isTurned(int f, const std::set<int>& across) const {
        const std::vector<std::vector<Net::Way>>& loops = m_net.faces[at(f)].loops;
        if (loops.size() == 2) return sidesOf(f) == Passed::All;
        if (loops.size() != 1) return false;
        const std::vector<Net::Way>& loop = loops.front();
        std::vector<int> beside;
        std::size_t turned = 0;
        for (const Net::Way& way : loop) {
            if (across.count(way.edge) != 0) {
                ++turned;
                continue;
            }
            const int beyond = m_net.beyond(way);
            if (beside.empty() || beside.back() != beyond) beside.push_back(beyond);
        }
        if (beside.size() > 1 && beside.front() == beside.back()) beside.pop_back();
        return turned > 0 && (beside.empty() || (beside.size() == 2 && turned > 1));
    }

    /// Whether the two loops of a ring have gone past one another: nowhere, here and there, or all
    /// along.
    enum class Passed { None, Some, All };

    /// That of @p f, None where it is no ring: whether from each place of the first the second is
    /// on the other side than it was.
    Passed sidesOf(int f) const {
        const Net::Face& own = m_net.faces[at(f)];
        // One that was put in had no width: it cannot have been the other way.
        if (!own.alive || own.was == nullptr || own.loops.size() != 2 || own.loops[0].empty() ||
            own.loops[1].empty()) {
            return Passed::None;
        }
        const auto [passed, count] = passedBy(own.loops[0], own.loops[1]);
        return passed == 0 ? Passed::None : passed == count ? Passed::All : Passed::Some;
    }

    /// From how many places of @p one side of a face the @p other is on the other side than it was,
    /// and of how many.
    std::pair<std::size_t, std::size_t> passedBy(const std::vector<Net::Way>& one,
                                                 const std::vector<Net::Way>& other) const {
        std::size_t passed = 0;
        std::size_t count = 0;
        for (const Net::Way& from : one) {
            for (const Net::Place& start : m_net.edges[at(from.edge)].places) {
                const Vec3 is = nearestOn(from.edge, start.at);
                Vec3 wasTo;
                int beyond = 0;
                double near = 1e300;
                for (const Net::Way& way : other) {
                    for (const Net::Place& place : m_net.edges[at(way.edge)].places) {
                        if (place.at.distanceTo(start.at) >= near) continue;
                        near = place.at.distanceTo(start.at);
                        wasTo = place.at;
                        beyond = way.edge;
                    }
                }
                if (near <= m_tolerance.linear) continue;  // they touched there
                ++count;
                if ((wasTo - start.at).dot(nearestOn(beyond, is) - is) <= 0.0) ++passed;
            }
        }
        return {passed, count};
    }

    /// Takes from @p gone the faces that others of them only end at. A strip that is turned over
    /// and what it runs between may have the same two edges between them, @p across both: it is
    /// the strip whose sides have passed one another all along, the other's near its ends at most.
    void keepCrossed(std::set<int>& gone, const std::set<int>& across) const {
        std::map<std::pair<int, int>, int> shared;
        for (const int e : across) {
            const auto [one, other] =
                std::minmax(m_net.edges[at(e)].faces[0], m_net.edges[at(e)].faces[1]);
            if (gone.count(one) + gone.count(other) == 2) ++shared[{one, other}];
        }
        for (const auto& [faces, count] : shared) {
            if (count < 2) continue;
            const double first = partPassed(faces.first, across);
            const double second = partPassed(faces.second, across);
            if (first < second) gone.erase(faces.first);
            if (second < first) gone.erase(faces.second);
        }
    }

    /// How much of the two sides of @p f between the edges @p across it has passed the other: a
    /// part of their places, all of them where it has no two sides.
    double partPassed(int f, const std::set<int>& across) const {
        std::map<int, std::vector<Net::Way>> sides;
        for (const Net::Way& way : m_net.faces[at(f)].loops.front()) {
            if (across.count(way.edge) == 0) sides[m_net.beyond(way)].push_back(way);
        }
        if (sides.size() != 2) return 1.0;
        const auto [passed, count] = passedBy(sides.begin()->second, sides.rbegin()->second);
        return count == 0 ? 1.0 : static_cast<double>(passed) / static_cast<double>(count);
    }

    /// The place on the new course of @p e nearest @p p; its corner's where it has shrunk to that.
    Vec3 nearestOn(int e, const Vec3& p) const {
        const Stretch& along = m_along[at(e)];
        if (along.curve == nullptr) return m_corners[at(m_net.edges[at(e)].from)];
        return along.curve->evaluate(exact::nearestOn(*along.curve, std::min(along.from, along.to),
                                                      std::max(along.from, along.to), p)
                                         .t);
    }

    // ---- Places

    /// The places of the corners and the courses of the edges, those that are turned in m_turned.
    /// Why there are none, else empty.
    std::string place() {
        m_isApart = false;
        m_corners.assign(m_net.corners.size(), {});
        m_along.assign(m_net.edges.size(), {});
        m_told.clear();
        m_shorter.clear();
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive || (!edge.smooth && !isFading(edge))) continue;
            std::string why = moveAlong(static_cast<int>(e));
            if (why.empty() && !edge.smooth) m_told.insert(static_cast<int>(e));
            if (!why.empty() && edge.smooth) return why;
            m_isLost = false;  // its faces tell where it goes
        }
        std::vector<std::vector<int>> there(m_net.corners.size());
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive) continue;
            there[at(edge.from)].push_back(static_cast<int>(e));
            if (!edge.closes()) there[at(edge.to)].push_back(static_cast<int>(e));
        }
        for (std::size_t c = 0; c < there.size(); ++c) {
            if (!m_net.corners[c].alive || there[c].empty()) continue;
            if (std::string why = placeCorner(c, there[c]); !why.empty()) return why;
        }
        if (m_isApart) return {};
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive) continue;
            const bool isFree = edge.closes() && there[at(edge.from)].size() == 1;
            if (std::string why = placeEdge(static_cast<int>(e), isFree); !why.empty()) return why;
        }
        return {};
    }

    Bound boundOf(int f, const Vec2& near, const Vec3& from) const {
        const geo::Surface& surface = *face(f).surface;
        const topo::Face* was = m_net.faces[at(f)].was;
        if (was == nullptr) return {&surface, surface.invert(from)};
        const geo::Surface& old = *was->exactSurface;
        if (surface.kind() != geo::SurfaceKind::Nurbs || old.kind() == surface.kind()) {
            return {&surface, near};
        }
        // One that is fitted is there over its face alone, in one of the old one's periods.
        const auto inside = [](double at, const geo::Interval& part, bool wraps,
                               const geo::Interval& all) {
            const double middle = 0.5 * (part.min + part.max);
            return wraps ? nearestTurn(at, middle, all.max - all.min) : at;
        };
        return {&surface, Vec2(inside(near.x, surface.uRange(), old.periodicU(), old.uRange()),
                               inside(near.y, surface.vRange(), old.periodicV(), old.vRange()))};
    }

    /// The way out of the body at @p p, on @p edge, which was at @p on on its first face.
    Vec3 outAt(const Net::Edge& edge, const Vec3& p, Vec2 on) const {
        const topo::Face& was = *m_net.faces[at(edge.faces[0])].was;
        return standingOf(*was.exactSurface, p, on).way * (was.reversed ? -1.0 : 1.0);
    }

    /// How much the two faces of @p edge, which both were there, are creased by at @p place, as a
    /// sine, or more: by their old surfaces.
    double creaseAt(const Net::Edge& edge, const Net::Place& place) const {
        const topo::Face& one = *m_net.faces[at(edge.faces[0])].was;
        const topo::Face& other = *m_net.faces[at(edge.faces[1])].was;
        const double same = one.reversed == other.reversed ? 1.0 : -1.0;
        return one.exactSurface->normal(place.on[0].x, place.on[0].y)
            .distanceTo(other.exactSurface->normal(place.on[1].x, place.on[1].y) * same);
    }

    /// How far @p edge ended from the corner that it came to, at its start or @p atEnd: where its
    /// faces all but touch, that is as sharp as it can be told.
    static double bluntness(const Net::Edge& edge, bool atEnd) {
        if (edge.was.empty()) return 0.0;
        const topo::HalfEdge& h = atEnd ? *edge.was.back() : *edge.was.front();
        const topo::Edge& old = *h.edge;
        const double t = (old.halfEdge == &h) == atEnd ? old.curveEnd : old.curveStart;
        const topo::Vertex& corner = atEnd ? *h.twin->origin : *h.origin;
        return old.exactCurve->evaluate(t).distanceTo(corner.point);
    }

    /// How far @p p, by the place @p on of the face that the @p side of @p edge was, was off that.
    double offWas(const Net::Edge& edge, std::size_t side, const Vec3& p, Vec2 on) const {
        const double off =
            standingOf(*m_net.faces[at(edge.faces[side])].was->exactSurface, p, on).off;
        const double most = kFitted * m_tolerance.linear;
        return std::clamp(off, -most, most);
    }

    /// Whether @p edge, by a surface that is fitted, hardly is creased somewhere, or turns from one
    /// that sticks out to one that does not.
    bool isFading(const Net::Edge& edge) const {
        if (edge.was.empty() || !(face(edge.faces[0]).by || face(edge.faces[1]).by) ||
            m_net.faces[at(edge.faces[0])].was == nullptr ||
            m_net.faces[at(edge.faces[1])].was == nullptr) {
            return false;
        }
        double before = 0.0;
        for (const topo::HalfEdge* h : edge.was) {
            const topo::HalfEdge& back = *h->twin;
            const bool own = h->edge->halfEdge == h;
            const double from = own ? h->edge->curveStart : h->edge->curveEnd;
            const double to = own ? h->edge->curveEnd : h->edge->curveStart;
            for (int i = 0; i <= kFadeLooks; ++i) {
                const double part = static_cast<double>(i) / kFadeLooks;
                const auto outOf = [part](const topo::HalfEdge& side, double start, double end) {
                    const Vec2 uv = side.pcurve->evaluate(start + part * (end - start));
                    return side.face->exactSurface->normal(uv.x, uv.y) *
                           (side.face->reversed ? -1.0 : 1.0);
                };
                const Vec3 one = outOf(*h, h->pcurveStart, h->pcurveEnd);
                const Vec3 other = outOf(back, back.pcurveEnd, back.pcurveStart);
                const Vec3 across = one.cross(other);
                const Vec3 way = h->edge->exactCurve->derivatives(from + part * (to - from)).d1;
                const double turn = across.dot(way) * (to > from ? 1.0 : -1.0);
                // As sharp as a knife is no such place, though it is as thin.
                if (one.dot(other) > 0.0 &&
                    (!(across.length() >= kFading) || turn * before < 0.0)) {
                    return true;
                }
                before = turn;
            }
        }
        return false;
    }

    /// Whether the course of the edge numbered @p e tells where it goes by its end at @p p: its
    /// faces do not, or not well.
    bool tells(int e, const Vec3& p) const {
        const Net::Edge& edge = m_net.edges[at(e)];
        if (edge.smooth) return true;
        if (m_told.count(e) == 0) return false;
        const Net::Place& start = edge.places.front();
        const Net::Place& end = edge.places.back();
        return creaseAt(edge, start.at.distanceTo(p) <= end.at.distanceTo(p) ? start : end) <
               kFading;
    }

    /// Where @p p, by the place numbered @p nearest of @p edge, is on its two faces: between that
    /// place and the next one on its side.
    static std::array<Vec2, 2> onFaces(const Net::Edge& edge, std::ptrdiff_t nearest,
                                       const Vec3& p) {
        const auto count = static_cast<std::ptrdiff_t>(edge.places.size());
        const Net::Place& place = edge.places[static_cast<std::size_t>(nearest)];
        std::array<Vec2, 2> on = place.on;
        for (const std::ptrdiff_t next : {nearest - 1, nearest + 1}) {
            if (next < 0 || next >= count) continue;
            const Net::Place& other = edge.places[static_cast<std::size_t>(next)];
            const Vec3 way = other.at - place.at;
            const double part = (p - place.at).dot(way) / way.dot(way);
            if (!(part > 0.0)) continue;
            for (const std::size_t side : {0U, 1U}) {
                on[side] = place.on[side] + (other.on[side] - place.on[side]) * std::min(part, 0.5);
            }
        }
        return on;
    }

    /// The course of @p edge as the old one tells it: each place of that moved as the rules say, or
    /// to where its two surfaces cross by there, and on past its ends as far as those go.
    std::string moveAlong(int e) {
        const Net::Edge& edge = m_net.edges[at(e)];
        Stretch& along = m_along[at(e)];
        if (edge.was.empty()) return lost(between(edge) + " are not smooth");
        const topo::HalfEdge& h = *edge.was.front();
        const topo::Edge& old = *h.edge;
        const bool own = old.halfEdge == &h;
        double from = own ? old.curveStart : old.curveEnd;
        double to = own ? old.curveEnd : old.curveStart;
        const geo::Curve3& curve = *old.exactCurve;
        for (std::size_t i = 1; i < edge.was.size(); ++i) {  // all on one curve
            const topo::Edge& next = *edge.was[i]->edge;
            const double run = std::abs(next.curveEnd - next.curveStart);
            to += to > from ? run : -run;
        }
        if (edge.was.size() > 1 && curve.kind() == geo::CurveKind::Line) {
            to = curve.closestParameter(edge.places.back().at);
        }
        if (!face(edge.faces[0]).isMoved && !face(edge.faces[1]).isMoved) {
            along = {old.exactCurve, from, to, old.tolerance,
                     edge.was.size() == 1 ? &old : nullptr};
            return {};
        }
        const double close = kShare * m_tolerance.linear;
        const geo::Interval range = curve.range();
        const auto oldAt = [&](double t) {
            const double end = curve.periodic() ? t : std::clamp(t, range.min, range.max);
            geo::CurveDerivatives d = curve.derivatives(end);
            d.point = d.point + d.d1 * (t - end) + d.d2 * (0.5 * (t - end) * (t - end));
            return d;
        };
        const auto standsTo = [&](std::size_t side, const Vec3& p, Vec2& near) {
            const NewFace& own = face(edge.faces[side]);
            if (!own.by) return standingOf(*own.surface, p, near);
            const geo::Surface& was = *m_net.faces[at(edge.faces[side])].was->exactSurface;
            return standingOffset(static_cast<const geo::NurbsSurface&>(was), *own.by, p, near);
        };
        // Where a place goes to, and how far off its two surfaces that is.
        const auto placed = [&](double t) {
            const geo::CurveDerivatives was = oldAt(t);
            Vec3 p = was.point;
            const auto nearest = std::min_element(
                edge.places.begin(), edge.places.end(), [&](const auto& a, const auto& b) {
                    return a.at.distanceTo(p) < b.at.distanceTo(p);
                });
            if (m_rules.along) p = m_rules.along(p, outAt(edge, p, nearest->on[0]));
            std::array<Vec2, 2> near = onFaces(edge, nearest - edge.places.begin(), p);
            // The old one may be a hair off its faces, by which two that hardly are creased cross
            // far away: so far off them it stays there, and past its ends as far as at those.
            const Vec3 known = oldAt(std::clamp(t, std::min(from, to), std::max(from, to))).point;
            const std::array<double, 2> before = {offWas(edge, 0, known, nearest->on[0]),
                                                  offWas(edge, 1, known, nearest->on[1])};
            const auto standsBy = [&](const Vec3& at) {
                std::array<Standing, 2> by = {standsTo(0, at, near[0]), standsTo(1, at, near[1])};
                const double turned =
                    by[0].way.distanceTo(by[1].way * (by[0].way.dot(by[1].way) < 0.0 ? -1.0 : 1.0));
                const double part = turned / kHardly;
                for (const std::size_t side : {0U, 1U}) {
                    by[side].off -= before[side] / (1.0 + part * part);
                }
                return by;
            };
            std::array<Standing, 2> stands = standsBy(p);
            // By the line that they cross in there, and as much off either.
            const double same = stands[0].way.dot(stands[1].way) < 0.0 ? -1.0 : 1.0;
            const Vec3 both = stands[0].way + stands[1].way * same;
            p = p - both * ((stands[0].off + stands[1].off * same) / both.dot(both));
            const double crease = stands[0].way.distanceTo(stands[1].way * same);
            if (!edge.smooth && crease > kTells[0]) {
                // On both, in the plane across the old edge: by as much as they tell where.
                const Vec3 on = p;
                const Vec3 way = was.d1 / was.d1.length();
                for (int i = 0; i < kNewton; ++i) {
                    stands = standsBy(p);
                    const Vec3 across = stands[0].way.cross(stands[1].way);
                    if (!(std::abs(across.dot(way)) > 0.1 * kTells[0])) break;
                    const Vec3 move =
                        (stands[1].way.cross(way) * stands[0].off +
                         way.cross(stands[0].way) * stands[1].off + across * (p - on).dot(way)) /
                        across.dot(way);
                    p = p - move;
                    if (!(move.length() > kThere * close)) break;
                }
                const double x = std::min((crease - kTells[0]) / (kTells[1] - kTells[0]), 1.0);
                p = on + (p - on) * (x * x * (3.0 - 2.0 * x));
            }
            double off = 0.0;
            const std::array<Vec2, 2> by = onFaces(edge, nearest - edge.places.begin(), was.point);
            for (const std::size_t side : {0U, 1U}) {
                Bound here = boundOf(edge.faces[side], by[side], was.point);
                const Standing stands2 = standingOf(*here.surface, p, here.near);
                off = std::max(off,
                               isOn(here, p, m_tolerance.linear) ? std::abs(stands2.off) : 1e300);
            }
            return std::pair(p, off);
        };
        const double most = (edge.smooth ? kOffSmooth : kOffFading) * m_tolerance.linear;
        double farthest = 0.0;
        const auto movedAt = [&](double t) {
            const auto [p, off] = placed(t);
            farthest = std::max(farthest, off);
            return p;
        };
        const Vec3 start = placed(from).first;
        const Vec3 end = placed(to).first;
        const auto isThere = [&](double t) { return placed(t).second <= most; };
        // The farthest from @p in, where it is, to @p out, where it is not.
        const auto lastThere = [&](double in, double out) {
            const double least = kEndsAt * std::abs(to - from);
            while (std::abs(out - in) > least) {
                const double half = 0.5 * (in + out);
                (isThere(half) ? in : out) = half;
            }
            return in;
        };
        // The middle of what of it is there, as far as that is looked at; its own if none is.
        const auto middleThere = [&] {
            const double middle = 0.5 * (from + to);
            if (isThere(middle)) return middle;
            int most = 0;
            double best = middle;
            for (int i = 0, run = 0; i <= kLooks; ++i) {
                run = isThere(from + (to - from) * i / kLooks) ? run + 1 : 0;
                if (run <= most) continue;
                most = run;
                best = from + (to - from) * (i - 0.5 * (run - 1)) / kLooks;
            }
            return best;
        };
        const auto isIt = [&](const geo::Curve3& made) {
            for (int i = 0; i <= 4; ++i) {
                const Vec3 p = movedAt(from + (to - from) * i / 4.0);
                if (!(made.evaluate(made.closestParameter(p)).distanceTo(p) <= close)) return false;
            }
            return true;
        };
        std::shared_ptr<const geo::Curve3> made;
        if (curve.kind() == geo::CurveKind::Line && end.distanceTo(start) > 0.0) {
            // As long as the old one's parameters, so that they are the new one's too.
            const auto& line = static_cast<const geo::LineCurve&>(curve);
            const Vec3 way = (end - start) * (to > from ? 1.0 : -1.0);
            made = std::make_shared<geo::LineCurve>(
                start - way * (from / std::abs(to - from)), way / way.length(),
                line.scale() * way.length() / (line.scale() * std::abs(to - from)));
        } else if (curve.kind() == geo::CurveKind::Circle) {
            const auto& circle = static_cast<const geo::CircleCurve&>(curve);
            geo::Frame frame = circle.frame();
            const Vec3 by = start - curve.evaluate(from);
            const Vec3 out = (curve.evaluate(from) - frame.origin) / circle.radius();
            const double radius = circle.radius() + by.dot(out);
            frame.origin = frame.origin + frame.z * by.dot(frame.z);
            if (!(radius > m_tolerance.linear)) {
                return "there is no place left between " + between(edge);
            }
            made = std::make_shared<geo::CircleCurve>(frame, radius);
        }
        if (made && !isIt(*made)) made.reset();
        if (!made) {
            farthest = 0.0;
            Course course{std::min(from, to), std::max(from, to), {}, {}};
            if (!edge.closes()) {
                // As far as its surfaces go.
                const double middle = middleThere();
                const auto reach = [&](double end) {
                    if (!isThere(end)) return lastThere(middle, end);
                    double in = end;
                    for (double part = kLeastPast; part <= kMostPast; part *= 2.0) {
                        const double out = end + 2.0 * part * (end - middle);
                        if (!isThere(out)) return lastThere(in, out);
                        in = out;  // on by twice as far each time
                    }
                    return in;
                };
                for (const double end : {course.from, course.to}) course.bends.push_back({end, 1});
                course.from = reach(course.from);
                course.to = reach(course.to);
                if (!(course.to > course.from)) return between(edge) + " do not cross";
            }
            const geo::NurbsCurve* spline = nullptr;
            if (curve.kind() == geo::CurveKind::Nurbs) {
                spline = static_cast<const geo::NurbsCurve*>(&curve);
            } else if (curve.kind() == geo::CurveKind::Intersection) {
                spline = static_cast<const geo::IntersectionCurve&>(curve).fit().get();
            }
            if (spline != nullptr) {
                const Course knots = courseOfKnots(spline->knots(), spline->degree(), 0);
                course.bends.insert(course.bends.end(), knots.bends.begin(), knots.bends.end());
            }
            std::sort(course.bends.begin(), course.bends.end(),
                      [](const Bend& a, const Bend& b) { return a.at < b.at; });
            course.bends.erase(
                std::remove_if(course.bends.begin(), course.bends.end(),
                               [&](const Bend& bend) {
                                   return !(bend.at > course.from && bend.at < course.to);
                               }),
                course.bends.end());
            made = curveThrough(movedAt, course, close);
            from = std::clamp(from, course.from, course.to);
            to = std::clamp(to, course.from, course.to);
            if (!made) {
                return lost("the edge between " + between(edge) +
                            " could not be followed closely enough");
            }
        }
        if (!(farthest <= most) && edge.smooth && !edge.closes()) {
            // Its corners may leave out where it is not: what of it is, till they are found.
            const double middle = middleThere();
            if (isThere(middle)) {
                if (!isThere(from)) from = lastThere(middle, from);
                if (!isThere(to)) to = lastThere(middle, to);
                farthest = 0.0;
                isIt(*made);
                m_shorter.insert(e);
            }
        }
        if (!(farthest <= most)) {
            return lost(between(edge) + (edge.smooth ? " are smooth no more" : " cross elsewhere"));
        }
        along = {std::move(made), from, to, std::max(farthest, close)};
        return {};
    }

    /// Finds the place of the corner numbered @p c, which @p edges come to. Where there is no one
    /// place it is made several corners, whose own are looked for next time.
    std::string placeCorner(std::size_t c, const std::vector<int>& edges) {
        const Net::Corner& corner = m_net.corners[c];
        std::vector<int> faces;
        for (const int e : edges) {
            for (const int f : m_net.edges[at(e)].faces) {
                if (std::find(faces.begin(), faces.end(), f) == faces.end()) faces.push_back(f);
            }
        }
        if (std::none_of(faces.begin(), faces.end(), [&](int f) { return face(f).isMoved; }) &&
            ((corner.on.size() >= faces.size() && !isMade(edges)) || isOnAll(corner, faces))) {
            m_corners[c] = corner.was;
            return {};
        }
        if (const std::optional<Vec3> top = topOf(corner, faces)) {
            m_corners[c] = *top;
            return {};
        }
        std::string problem;
        std::optional<Vec3> found = placeOf(corner, faces, edges, problem);
        if (!found && !m_told.empty()) {
            const std::set<int> told = std::exchange(m_told, {});
            found = placeOf(corner, faces, edges, problem);
            m_told = told;
        }
        if (found) {
            m_corners[c] = *found;
            return {};
        }
        return comeApart(static_cast<int>(c)) ? "" : problem;
    }

    /// Where @p corner goes if all of @p faces look one way there and are moved as far along it, as
    /// those of a dome at its top are: what they are then touches there, and tells nothing itself.
    std::optional<Vec3> topOf(const Net::Corner& corner, const std::vector<int>& faces) const {
        std::optional<Vec3> by;
        for (const int f : faces) {
            const auto known = corner.on.find(f);
            const topo::Face* was = m_net.faces[at(f)].was;
            const std::optional<double> far = face(f).by;
            if (!far || was == nullptr || known == corner.on.end()) return std::nullopt;
            const Vec3 own = was->exactSurface->normal(known->second.x, known->second.y) * *far;
            if (!by) by = own;
            if (!(by->distanceTo(own) <= kSmooth * std::abs(*far))) return std::nullopt;
        }
        return by ? std::optional<Vec3>(corner.was + *by) : std::nullopt;
    }

    /// Whether all of @p faces go through where @p corner was.
    bool isOnAll(const Net::Corner& corner, const std::vector<int>& faces) const {
        return std::all_of(faces.begin(), faces.end(), [&](int f) {
            Bound bound = boundAt(f, corner);
            return isOn(bound, corner.was, m_tolerance.linear) &&
                   std::abs(standingOf(*bound.surface, corner.was, bound.near).off) <=
                       kFitted * m_tolerance.linear;
        });
    }

    Bound boundAt(int f, const Net::Corner& corner) const {
        const auto known = corner.on.find(f);
        return boundOf(f, known == corner.on.end() ? Vec2() : known->second, corner.was);
    }

    /// Whether face @p f, which stays, ends at its place @p uv for its surface does: what moves
    /// away from there cannot be followed.
    bool endsBy(int f, const Vec2& uv) const {
        const geo::Surface& surface = *face(f).surface;
        if (face(f).isMoved || surface.kind() != geo::SurfaceKind::Nurbs) return false;
        const auto isEnd = [](double at, const geo::Interval& range, bool periodic) {
            const double close = 1e-9 * (range.max - range.min);
            return !periodic && (at <= range.min + close || at >= range.max - close);
        };
        return isEnd(uv.x, surface.uRange(), surface.periodicU()) ||
               isEnd(uv.y, surface.vRange(), surface.periodicV());
    }
    std::string noFarther(int f) const {
        return nameOf(f) + " cannot be carried on past its end, where the face next to it moves";
    }

    /// Where @p faces meet, by @p corner of the net; those of them that go over into one another
    /// there do so along @p edges, among others. Nothing, and why, where they do not.
    std::optional<Vec3> placeOf(const Net::Corner& corner, const std::vector<int>& faces,
                                const std::vector<int>& edges, std::string& problem) const {
        // Those that go over into one another are in one group.
        std::map<int, int> group;
        for (const int f : faces) group.emplace(f, f);
        std::vector<int> smooth;
        for (const int e : edges) {
            const Net::Edge& edge = m_net.edges[at(e)];
            if (!tells(e, corner.was) ||
                group.count(edge.faces[0]) + group.count(edge.faces[1]) < 2) {
                continue;
            }
            smooth.push_back(e);
            const int from = group.at(edge.faces[0]);
            const int to = group.at(edge.faces[1]);
            for (auto& [f, g] : group) {
                if (g == from) g = to;
            }
        }
        std::set<int> groups;
        for (const auto& [f, g] : group) groups.insert(g);
        std::string where;
        for (const int f : faces) {
            where += (where.empty() ? "" : f == faces.back() ? " and " : ", ") + nameOf(f);
        }
        const auto ended = std::find_if(faces.begin(), faces.end(), [&](int f) {
            const auto known = corner.on.find(f);
            return known != corner.on.end() && endsBy(f, known->second);
        });
        const auto boundTo = [&](int f) { return boundAt(f, corner); };
        std::vector<Bound> bounds;
        if (groups.size() < faces.size()) {
            for (const int g : groups) bounds.push_back(boundTo(g));
        } else {
            for (const int f : faces) bounds.push_back(boundTo(f));
        }
        std::optional<Vec3> found = settled(corner.was, bounds, m_tolerance.linear);
        if (found && !smooth.empty()) {  // on the courses of its smooth edges
            const geo::Curve3& curve = *m_along[at(smooth.front())].curve;
            if (groups.size() == 2) {
                const int own = group.at(m_net.edges[at(smooth.front())].faces[0]);
                const int other = *groups.begin() == own ? *groups.rbegin() : *groups.begin();
                found = crossing(curve, *found, boundTo(other));
            } else {
                const Vec3 on = curve.evaluate(curve.closestParameter(*found));
                if (on.distanceTo(*found) <= m_tolerance.linear) {
                    found = on;
                } else {
                    found.reset();
                }
            }
        }
        if (!found) {
            problem = ended != faces.end() ? noFarther(*ended)
                                           : "there is no place left where " + where + " meet";
            return std::nullopt;
        }
        for (const int f : faces) {
            Bound bound = boundTo(f);
            if (!isOn(bound, *found, m_tolerance.linear) ||
                !(std::abs(standingOf(*bound.surface, *found, bound.near).off) <=
                  m_tolerance.linear)) {
                problem = ended != faces.end() ? noFarther(*ended)
                                               : where + " do not meet at one point any more";
                return std::nullopt;
            }
        }
        // Two that hardly are creased may both be near a place that is far off where they cross.
        for (const int e : edges) {
            const Net::Edge& edge = m_net.edges[at(e)];
            if (group.count(edge.faces[0]) + group.count(edge.faces[1]) < 2) continue;
            if (!(offCourse(e, *found, boundTo(edge.faces[0]), boundTo(edge.faces[1])) <=
                  kNear * m_tolerance.linear)) {
                problem = ended != faces.end() ? noFarther(*ended)
                                               : where + " do not meet at one point any more";
                return std::nullopt;
            }
        }
        return found;
    }

    /// How far @p p, which is near both @p one and @p other, is off the edge @p e between them.
    double offCourse(int e, const Vec3& p, Bound one, Bound other) const {
        if (m_net.edges[at(e)].smooth || m_told.count(e) != 0) {
            const geo::Curve3& curve = *m_along[at(e)].curve;
            return curve.evaluate(curve.closestParameter(p)).distanceTo(p);
        }
        const Standing first = standingOf(*one.surface, p, one.near);
        const Standing second = standingOf(*other.surface, p, other.near);
        const double same = first.way.dot(second.way) < 0.0 ? -1.0 : 1.0;
        const double crease = first.way.distanceTo(second.way * same);
        const double apart = std::abs(first.off - second.off * same);
        // The ends of two walls have a line across both in common, whether they are creased or not;
        // and two that touch have no course there to be off, for they cross nowhere near.
        const bool isLoose = isBetweenEnds(m_net.edges[at(e)]) || !(crease > kTells[0]);
        const double close = isLoose ? kFitted : kThere;
        return apart <= close * m_tolerance.linear ? 0.0 : apart / crease;
    }

    /// Whether @p edge goes across the walls, between two of the faces they end at.
    bool isBetweenEnds(const Net::Edge& edge) const {
        return edge.isLink && m_net.faces[at(edge.faces[0])].was == nullptr &&
               m_net.faces[at(edge.faces[1])].was == nullptr;
    }

    /// The straight line from @p start to @p end where that is on both faces of @p edge; none where
    /// it is not. Two that touch along it cannot be crossed there.
    std::optional<Stretch> straight(const Net::Edge& edge, const Vec3& start,
                                    const Vec3& end) const {
        const Vec3 by = end - start;
        const double length = by.length();
        double farthest = 0.0;
        for (int i = 0; i <= kFadeLooks; ++i) {
            const Vec3 p = start + by * (static_cast<double>(i) / kFadeLooks);
            for (const int f : edge.faces) {
                Bound bound = boundOf(f, {}, p);
                if (!isOn(bound, p, m_tolerance.linear)) return std::nullopt;
                farthest =
                    std::max(farthest, std::abs(standingOf(*bound.surface, p, bound.near).off));
            }
        }
        if (!(farthest <= kFitted * m_tolerance.linear)) return std::nullopt;
        return Stretch{std::make_shared<geo::LineCurve>(start, by / length), 0.0, length, farthest};
    }

    /// Makes several corners of @p corner, each of three of its faces, such that the links between
    /// them run as the borders of the faces do, or places it where they all but are one. False
    /// where there is no way to.
    bool comeApart(int corner) {
        const std::vector<Net::Way> ways = m_net.star(corner);
        if (ways.size() < 4 || ways.size() > kMostRound) return false;
        const int count = static_cast<int>(ways.size());
        std::vector<int> edges;
        std::vector<int> faces;
        for (const Net::Way& way : ways) {
            edges.push_back(way.edge);
            faces.push_back(m_net.faceOf(way));
        }
        if (std::set<int>(faces.begin(), faces.end()).size() != faces.size()) return false;
        std::map<std::array<int, 3>, std::optional<Vec3>> places;
        const auto placeBy = [&](const std::array<int, 3>& t) -> const std::optional<Vec3>& {
            const auto [found, isNew] = places.emplace(t, std::nullopt);
            if (isNew) {
                std::string problem;
                found->second =
                    placeOf(m_net.corners[at(corner)],
                            {faces[at(t[0])], faces[at(t[1])], faces[at(t[2])]}, edges, problem);
            }
            return found->second;
        };
        // More than one way may run round: where the borders go in and out by turns, the piece of
        // space between its faces is in the body by one, and not by the other.
        std::vector<std::array<int, 3>> best;
        std::vector<Vec3> placed;
        double least = 0.0;
        int fewest = 0;
        for (const std::vector<std::array<int, 3>>& triangles : trianglesOf(0, count - 1)) {
            // Two parts of one surface have no edge between them.
            const bool isBetweenParts =
                std::any_of(triangles.begin(), triangles.end(), [&](const auto& t) {
                    return isOneSurface(faces[at(t[0])], faces[at(t[1])]) ||
                           isOneSurface(faces[at(t[1])], faces[at(t[2])]) ||
                           isOneSurface(faces[at(t[0])], faces[at(t[2])]);
                });
            if (isBetweenParts) continue;
            std::vector<Vec3> at3;
            for (const auto& t : triangles) {
                const std::optional<Vec3>& place = placeBy(t);
                if (!place) break;
                at3.push_back(*place);
            }
            if (at3.size() != triangles.size() || !runsRound(ways, triangles, at3)) continue;
            double off = 0.0;
            if (m_rules.strays) {
                for (const Vec3& p : at3) {
                    off = std::max(off, m_rules.strays(m_net.corners[at(corner)].was, p));
                }
            }
            const int out = linksOut(faces, triangles, at3);
            const bool isAsFar = std::abs(off - least) <= m_tolerance.linear;
            if (best.empty() || (isAsFar ? out < fewest : off < least)) {
                best = triangles;
                placed = std::move(at3);
                least = off;
                fewest = out;
            }
        }
        if (best.empty()) return false;
        // Several that are as near to one another as an edge may start to where it does are one.
        const Vec3 middle = std::accumulate(placed.begin(), placed.end(), Vec3()) /
                            static_cast<double>(placed.size());
        if (std::all_of(placed.begin(), placed.end(), [&](const Vec3& p) {
                return p.distanceTo(middle) <= 0.5 * kNear * m_tolerance.linear;
            })) {
            m_corners[at(corner)] = middle;
            return true;
        }
        m_net.split(corner, ways, best);
        m_isApart = true;
        return true;
    }

    /// How many of the links between the corners that @p triangles of @p faces are, at @p places,
    /// stick out of the body.
    int linksOut(const std::vector<int>& faces, const std::vector<std::array<int, 3>>& triangles,
                 const std::vector<Vec3>& places) const {
        const auto outOf = [&](int f, const Vec3& p) {
            const NewFace& own = face(f);
            const Vec2 uv = own.surface->invert(p);
            return own.surface->normal(uv.x, uv.y) * (own.reversed ? -1.0 : 1.0);
        };
        int count = 0;
        for (std::size_t a = 0; a < triangles.size(); ++a) {
            for (std::size_t b = 0; b < triangles.size(); ++b) {
                // The two that share a side, from the one outside of it to the one within.
                std::vector<int> both;
                std::set_intersection(triangles[a].begin(), triangles[a].end(),
                                      triangles[b].begin(), triangles[b].end(),
                                      std::back_inserter(both));
                if (a == b || both.size() != 2) continue;
                const int third =
                    triangles[b][0] + triangles[b][1] + triangles[b][2] - both[0] - both[1];
                if (third < both[0] || third > both[1]) continue;
                // The first face has the link on its left as it goes from the one to the other.
                const Vec3 link = places[b] - places[a];
                if (!(link.length() > m_tolerance.linear)) continue;
                const Vec3 one = outOf(faces[at(both[0])], places[a]);
                const Vec3 other = outOf(faces[at(both[1])], places[a]);
                if (one.cross(other).dot(link) > 0.0) ++count;
            }
        }
        return count;
    }

    bool isOneSurface(int f, int g) const {
        const topo::Face* one = m_net.faces[at(f)].was;
        const topo::Face* other = m_net.faces[at(g)].was;
        return one != nullptr && other != nullptr && one->exactSurface == other->exactSurface &&
               one->reversed == other->reversed;
    }

    /// All the ways to divide the polygon of the corners from @p a to @p b into triangles.
    static std::vector<std::vector<std::array<int, 3>>> trianglesOf(int a, int b) {
        if (b - a < 2) return {{}};
        std::vector<std::vector<std::array<int, 3>>> all;
        for (int c = a + 1; c < b; ++c) {
            for (const auto& before : trianglesOf(a, c)) {
                for (const auto& after : trianglesOf(c, b)) {
                    std::vector<std::array<int, 3>> one = before;
                    one.push_back({a, c, b});
                    one.insert(one.end(), after.begin(), after.end());
                    all.push_back(std::move(one));
                }
            }
        }
        return all;
    }

    /// Which way @p way sets out, or, @p isLast, comes in.
    Vec3 courseOf(const Net::Way& way, bool isLast) const {
        const Net::Edge& edge = m_net.edges[at(way.edge)];
        const bool atEnd = way.forward == isLast;
        const std::size_t last = edge.places.size() - 1;
        const Vec3 along = atEnd ? edge.places[last].at - edge.places[last - 1].at
                                 : edge.places[1].at - edge.places[0].at;
        return along * (way.forward ? 1.0 : -1.0);
    }

    /// Whether the border of each face of the corner with the star @p ways turns as far as it did
    /// when the corner is made those of @p triangles, at @p places, and not once more round.
    bool runsRound(const std::vector<Net::Way>& ways,
                   const std::vector<std::array<int, 3>>& triangles,
                   const std::vector<Vec3>& places) const {
        const int count = static_cast<int>(ways.size());
        for (int i = 0; i < count; ++i) {
            // The triangles round it, from the side of the face before it to that of the next.
            std::vector<Vec3> round;
            int before = (i - 1 + count) % count;
            const int next = (i + 1) % count;
            std::vector<bool> isUsed(triangles.size(), false);
            while (before != next) {
                std::size_t t = 0;
                for (; t < triangles.size(); ++t) {
                    const auto& each = triangles[t];
                    if (!isUsed[t] && std::count(each.begin(), each.end(), i) != 0 &&
                        std::count(each.begin(), each.end(), before) != 0) {
                        break;
                    }
                }
                if (t == triangles.size()) return false;
                isUsed[t] = true;
                before = triangles[t][0] + triangles[t][1] + triangles[t][2] - i - before;
                round.push_back(places[t]);
            }
            if (round.size() < 2) continue;
            const NewFace& own = face(m_net.faceOf(ways[at(i)]));
            const Vec2 uv = own.surface->invert(round.front());
            const Vec3 normal = own.surface->normal(uv.x, uv.y) * (own.reversed ? -1.0 : 1.0);
            const auto turn = [&](const Vec3& a, const Vec3& b) {
                return std::atan2(a.cross(b).dot(normal), a.dot(b) - a.dot(normal) * b.dot(normal));
            };
            const Vec3 in = courseOf(ways[at((i - 1 + count) % count)].back(), true);
            const Vec3 out = courseOf(ways[at(i)], false);
            double all = 0.0;
            Vec3 along = in;
            for (std::size_t k = 1; k < round.size(); ++k) {
                const Vec3 link = round[k] - round[k - 1];
                if (!(link.length() > m_tolerance.linear)) continue;
                all += turn(along, link);
                along = link;
            }
            all += turn(along, out);
            // One that goes back beside itself comes to the end of a strip there, on its left.
            double was = turn(in, out);
            if (was < -kBack) was += math::kTwoPi;
            if (std::abs(all - was) > 1.0) return false;
        }
        return true;
    }

    /// Whether any of @p edges is in the place of a face that went.
    bool isMade(const std::vector<int>& edges) const {
        return std::any_of(edges.begin(), edges.end(),
                           [&](int e) { return m_net.edges[at(e)].was.empty(); });
    }

    /// Where @p curve comes to @p bound, from its place nearest @p near.
    std::optional<Vec3> crossing(const geo::Curve3& curve, const Vec3& near, Bound bound) const {
        double t = curve.closestParameter(near);
        if (const auto touch = touching(curve, t, bound)) return touch;
        const geo::Interval range = curve.range();
        const bool isFree = curve.periodic();
        for (int i = 0; i < kNewton; ++i) {
            const geo::CurveDerivatives d = curve.derivatives(t);
            if (!isFinite(d.point)) return std::nullopt;  // it has run off along one without end
            const Standing s = standingOf(*bound.surface, d.point, bound.near);
            const double slope = d.d1.dot(s.way);
            if (std::abs(s.off) <= kThere * m_tolerance.linear) return d.point;
            if (!(std::abs(slope) > 0.0)) return std::nullopt;
            const double next = t - s.off / slope;
            t = isFree ? next : std::clamp(next, range.min, range.max);
        }
        return std::nullopt;
    }

    /// Where @p curve, which all but runs along @p bound at @p t, touches it by there, if it does:
    /// it is on it for a stretch that is much longer than it may be off.
    std::optional<Vec3> touching(const geo::Curve3& curve, double t, Bound bound) const {
        const geo::Interval range = curve.range();
        const auto slopeAt = [&](double at) {
            const geo::CurveDerivatives d = curve.derivatives(at);
            const Standing s = standingOf(*bound.surface, d.point, bound.near);
            return std::pair(d.d1.dot(s.way) / d.d1.length(), s.off);
        };
        // One without end, as a line is, is as long as the part is large, or nearly.
        constexpr double kLarge = 1e7;
        const double length = std::min(
            range.max - range.min, kLarge * m_tolerance.linear / curve.derivatives(t).d1.length());
        const double step = kTells[0] * length;
        const auto inside = [&](double at) {
            return curve.periodic() ? at : std::clamp(at, range.min, range.max);
        };
        for (int i = 0; i < kNewton; ++i) {
            const auto [slope, off] = slopeAt(t);
            if (!(std::abs(slope) < kFading)) return std::nullopt;
            const double before = inside(t - step);
            const double after = inside(t + step);
            const double bends = (slopeAt(after).first - slopeAt(before).first) / (after - before);
            const double move = -slope / bends;
            if (!std::isfinite(move)) return std::nullopt;
            const double next = inside(t + move);
            if (!isFinite(curve.evaluate(next))) return std::nullopt;
            const bool isThere = std::abs(next - t) <= kTells[0] * step;
            t = next;
            if (isThere) break;
        }
        const auto [slope, off] = slopeAt(t);
        if (!(std::abs(slope) <= kTells[0] && std::abs(off) <= kShare * m_tolerance.linear)) {
            return std::nullopt;
        }
        return curve.evaluate(t);
    }

    // ---- Edges

    std::string placeEdge(int e, bool isFree) {
        const Net::Edge& edge = m_net.edges[at(e)];
        Stretch& along = m_along[at(e)];
        const Vec3& start = m_corners[at(edge.from)];
        const Vec3& end = m_corners[at(edge.to)];
        if (edge.smooth || m_told.count(e) != 0) {
            if (isFree) {
                m_corners[at(edge.from)] = along.start();
                return {};
            }
            const double period = periodOf(*along.curve);
            const double from =
                nearestTurn(along.curve->closestParameter(start), along.from, period);
            const double to = nearestTurn(along.curve->closestParameter(end), along.to, period);
            const auto isNear = [&](double t, const Vec3& p, bool atEnd) {
                return along.curve->evaluate(t).distanceTo(p) <=
                       kNear * (m_tolerance.linear + bluntness(edge, atEnd));
            };
            if (m_shorter.count(e) != 0 && (to > from) == (along.to > along.from)) {
                const double by =
                    m_tolerance.linear / along.curve->derivatives(along.from).d1.length();
                const double least = std::min(along.from, along.to) - by;
                const double most = std::max(along.from, along.to) + by;
                if (std::min(from, to) < least || std::max(from, to) > most) {
                    return lost(between(edge) + " are smooth no more");
                }
            }
            if (edge.smooth || (isNear(from, start, false) && isNear(to, end, true))) {
                return set(e, along, from, to, along.to > along.from);
            }
        }
        const bool isKept = !face(edge.faces[0]).isMoved && !face(edge.faces[1]).isMoved;
        if (isKept && edge.was.size() == 1) {
            const topo::HalfEdge& h = *edge.was.front();
            const topo::Edge& old = *h.edge;
            const bool own = old.halfEdge == &h;
            along = {old.exactCurve, own ? old.curveStart : old.curveEnd,
                     own ? old.curveEnd : old.curveStart, old.tolerance, &old};
            if (isFree) {
                m_corners[at(edge.from)] = along.start();
                return {};
            }
            const auto moved = [&](double t, const Vec3& to) {
                if (along.curve->evaluate(t).distanceTo(to) <= m_tolerance.linear) return t;
                along.of = nullptr;
                return nearestTurn(along.curve->closestParameter(to), t, periodOf(*along.curve));
            };
            const bool runsUp = along.to > along.from;
            const double from = moved(along.from, start);
            const double to = moved(along.to, end);
            const auto isOn = [&](double t, const Vec3& p) {
                return along.curve->evaluate(t).distanceTo(p) <= m_tolerance.linear;
            };
            if (isOn(from, start) && isOn(to, end)) return set(e, along, from, to, runsUp);
            // It goes on past where its curve does: what that is of is crossed again.
        }
        return cross(e, isFree);
    }

    /// Makes @p along the course of edge @p e, from @p from to @p to on its curve, where it is to
    /// run up that if @p up. Why it cannot be: one that went nearly all round may do so more than
    /// once.
    std::string set(int e, Stretch along, double from, double to, bool up) {
        const Net::Edge& edge = m_net.edges[at(e)];
        const double period = periodOf(*along.curve);
        if (period > 0.0 && !edge.closes() && !(std::abs(to - from) < period)) {
            return "the ends of the edge between " + between(edge) + " run into one another";
        }
        const double speed = along.curve->derivatives(0.5 * (from + to)).d1.length();
        along.from = from;
        along.to = to;
        if (!((up ? to - from : from - to) * speed > m_tolerance.linear)) m_turned.insert(e);
        m_along[at(e)] = std::move(along);
        return {};
    }

    /// The course of @p e where its two surfaces cross.
    std::string cross(int e, bool isFree) {
        const Net::Edge& edge = m_net.edges[at(e)];
        std::string none = "there is no place left between " + between(edge);
        for (const Net::Place& place : edge.places) {
            for (const std::size_t side : {0U, 1U}) {
                if (endsBy(edge.faces[side], place.on[side])) none = noFarther(edge.faces[side]);
            }
        }
        // Where the old one's places go, and which way it ran by the last of them.
        std::vector<Vec3> places;
        Vec3 way;
        if (edge.isLink) places = {m_corners[at(edge.from)], m_corners[at(edge.to)]};
        for (std::size_t i = 0; i < edge.places.size() && !edge.isLink; ++i) {
            const Net::Place& place = edge.places[i];
            std::vector<Bound> bounds = {boundOf(edge.faces[0], place.on[0], place.at),
                                         boundOf(edge.faces[1], place.on[1], place.at)};
            const std::optional<Vec3> p = settled(place.at, bounds, m_tolerance.linear);
            // One by an end may be past where the new course ends, and its surfaces with it.
            const bool isThere =
                p && std::all_of(bounds.begin(), bounds.end(),
                                 [&](const Bound& b) { return isOn(b, *p, m_tolerance.linear); });
            if (!isThere) continue;
            places.push_back(*p);
            way = edge.places[std::min(i + 1, edge.places.size() - 1)].at -
                  edge.places[i > 0 ? i - 1 : 0].at;
        }
        if (places.empty()) return none;
        const Vec3 start = isFree ? places.front() : m_corners[at(edge.from)];
        const Vec3 end = isFree ? places.back() : m_corners[at(edge.to)];
        if (edge.isLink && start.distanceTo(end) <= m_tolerance.linear) {
            m_turned.insert(e);
            return {};
        }
        if (isBetweenEnds(edge)) {
            if (const auto line = straight(edge, start, end)) {
                return set(e, *line, line->from, line->to, true);
            }
        }
        std::array<geo::intersect::UvBox, 2> box;
        for (const std::size_t side : {0U, 1U}) {
            box[side] = windowOf(*face(edge.faces[side]).surface, places, start, end);
            // One past the end of its surface has no more of it.
            const geo::intersect::UvBox& window = box[side];
            if (!(window.u.max > window.u.min) || !(window.v.max > window.v.min)) return none;
        }
        const auto met = surfacesMeet(face(edge.faces[0]).surface, box[0],
                                      face(edge.faces[1]).surface, box[1], m_tolerance);
        if (met.problem == "cancelled") stopIfCancelled();
        // One that has a closed form goes on past the boxes.
        for (const geo::intersect::Branch& branch : met.branches) {
            if (!isTyped(*branch.curve) || !passes(*branch.curve, places)) continue;
            return follow(e, {branch.curve, branch.t0, branch.t1, branch.tolerance}, places,
                          isFree);
        }
        bool up = true;
        std::optional<Stretch> found =
            inParts(met.branches, places, way, start, end, {isFree, comesRound(edge)}, up);
        if (!found && !met.problem.empty()) {
            return lost("where " + between(edge) + " meet could not be found: " + met.problem);
        }
        if (!found) return none;
        if (isFree) m_corners[at(edge.from)] = found->start();
        const double from = found->from;
        const double to = found->to;
        return set(e, *std::move(found), from, to, up);
    }

    static bool isTyped(const geo::Curve3& curve) {
        return curve.kind() == geo::CurveKind::Line || curve.kind() == geo::CurveKind::Circle ||
               curve.kind() == geo::CurveKind::Ellipse;
    }

    bool passes(const geo::Curve3& curve, const std::vector<Vec3>& places) const {
        return std::all_of(places.begin(), places.end(), [&](const Vec3& p) {
            return curve.evaluate(curve.closestParameter(p)).distanceTo(p) <=
                   2.0 * m_tolerance.linear;
        });
    }

    /// Sets edge @p e to the part of @p along that goes past @p places, from its corner to its
    /// corner, or all round where it is @p isFree.
    std::string follow(int e, const Stretch& along, const std::vector<Vec3>& places, bool isFree) {
        const Net::Edge& edge = m_net.edges[at(e)];
        const geo::Curve3& curve = *along.curve;
        const double period = periodOf(curve);
        const double first = curve.closestParameter(places.front());
        double last = first;
        for (const Vec3& p : places) last = nearestTurn(curve.closestParameter(p), last, period);
        const bool up = last > first;
        double from = first;
        double to = last;
        if (isFree) {
            to = from + (up ? period : -period);
            m_corners[at(edge.from)] = curve.evaluate(from);
        } else {
            from = nearestTurn(curve.closestParameter(m_corners[at(edge.from)]), first, period);
            to = edge.closes()
                     ? from + (up ? period : -period)
                     : nearestTurn(curve.closestParameter(m_corners[at(edge.to)]), last, period);
        }
        return set(e, along, from, to, up);
    }

    /// The box of @p surface round @p places and the two ends, in one window.
    geo::intersect::UvBox windowOf(const geo::Surface& surface, const std::vector<Vec3>& places,
                                   const Vec3& start, const Vec3& end) const {
        const double periodU =
            surface.periodicU() ? surface.uRange().max - surface.uRange().min : 0;
        const double periodV =
            surface.periodicV() ? surface.vRange().max - surface.vRange().min : 0;
        std::vector<Vec3> all = {start};
        all.insert(all.end(), places.begin(), places.end());
        all.push_back(end);
        geo::Interval u{1e300, -1e300};
        geo::Interval v{1e300, -1e300};
        Vec2 last = surface.invert(all.front());
        for (const Vec3& p : all) {
            const Vec2 uv = surface.invert(p);
            last = {nearestTurn(uv.x, last.x, periodU), nearestTurn(uv.y, last.y, periodV)};
            u = {std::min(u.min, last.x), std::max(u.max, last.x)};
            v = {std::min(v.min, last.y), std::max(v.max, last.y)};
        }
        const Vec2 middle(0.5 * (u.min + u.max), 0.5 * (v.min + v.max));
        const geo::SurfaceDerivatives d = surface.derivatives(middle.x, middle.y);
        double length = 0.0;
        for (std::size_t i = 1; i < all.size(); ++i) length += all[i].distanceTo(all[i - 1]);
        const auto grow = [&](geo::Interval x, double speed, double period,
                              const geo::Interval& range) {
            const double by =
                kPast * (x.max - x.min) + (speed > 0.0 ? kPast * length / speed : 0.0);
            x = {x.min - by, x.max + by};
            if (period > 0.0) {
                if (x.max - x.min >= period) {
                    const double from = 0.5 * (x.min + x.max) - 0.5 * period;
                    x = {from, from + period};
                }
                return x;
            }
            return geo::Interval{std::max(x.min, range.min), std::min(x.max, range.max)};
        };
        if (surface.kind() == geo::SurfaceKind::Sphere) {  // u says nothing at its poles
            return {{middle.x - 0.5 * periodU, middle.x + 0.5 * periodU}, surface.vRange()};
        }
        return {grow(u, d.du.length(), periodU, surface.uRange()),
                grow(v, d.dv.length(), periodV, surface.vRange())};
    }

    /// Whether an edge has no corner but where it starts, and whether it comes round on itself.
    struct Ring {
        bool isFree = false, closes = false;
    };

    /// Whether @p edge comes round on itself: from a corner, or from one of several that one came
    /// apart into. One whose two corners were apart has shrunk to nothing where they no more are.
    bool comesRound(const Net::Edge& edge) const {
        return edge.closes() ||
               (m_corners[at(edge.from)].distanceTo(m_corners[at(edge.to)]) <= m_tolerance.linear &&
                m_net.corners[at(edge.from)].was.distanceTo(m_net.corners[at(edge.to)].was) <=
                    kNear * m_tolerance.linear);
    }

    /// The course past @p places from @p start to @p end along @p branches, and whether it is to
    /// run up its curve: as the old one did, @p way by the last of the places. What of them is on
    /// none of the branches is past where it ends now, for it goes on from one to the next without
    /// a gap.
    std::optional<Stretch> inParts(std::vector<geo::intersect::Branch> branches,
                                   std::vector<Vec3> places, const Vec3& way, const Vec3& start,
                                   const Vec3& end, Ring ring, bool& up) const {
        const double close = kNear * m_tolerance.linear;
        // One that comes round on itself is never on a part of one that does.
        const auto [isFree, closes] = ring;
        if (closes) joinRound(branches, close);
        const auto on = [&](const geo::intersect::Branch& branch, const Vec3& p) {
            const double t = std::clamp(branch.curve->closestParameter(p), branch.t0, branch.t1);
            return std::pair<double, double>(t, branch.curve->evaluate(t).distanceTo(p));
        };
        const auto isBy = [&](const geo::intersect::Branch& branch, const Vec3& p) {
            return on(branch, p).second <= close;
        };
        const auto isRound = [&](const geo::intersect::Branch& b) {
            return b.closed || b.curve->evaluate(b.t0).distanceTo(b.curve->evaluate(b.t1)) <= close;
        };
        // The one that it is on from end to end, and by the most of its places.
        const geo::intersect::Branch* whole = nullptr;
        std::size_t most = 0;
        for (const geo::intersect::Branch& each : branches) {
            const auto count = static_cast<std::size_t>(std::count_if(
                places.begin(), places.end(), [&](const Vec3& p) { return isBy(each, p); }));
            const bool isAll = count == places.size();
            if (count <= most || !isBy(each, start) || !isBy(each, end) ||
                (!isAll && (isFree || isRound(each))) || (closes && !isRound(each))) {
                continue;
            }
            whole = &each;
            most = count;
        }
        if (whole == nullptr) return joinedFrom(branches, std::move(places), start, end, isFree);
        const geo::intersect::Branch& branch = *whole;
        places.erase(std::remove_if(places.begin(), places.end(),
                                    [&](const Vec3& p) { return !isBy(branch, p); }),
                     places.end());
        // Which way it is gone along: by the places, each after the one before.
        const double span = isRound(branch) ? branch.t1 - branch.t0 : 0.0;
        double last = on(branch, places.front()).first;
        const double begin = last;
        for (const Vec3& p : places) last = nearestTurn(on(branch, p).first, last, span);
        up = places.size() > 1 ? last > begin : branch.curve->derivatives(begin).d1.dot(way) > 0.0;
        if (isFree) {
            return up ? Stretch{branch.curve, branch.t0, branch.t1, branch.tolerance}
                      : Stretch{branch.curve, branch.t1, branch.t0, branch.tolerance};
        }
        const double from = nearestTurn(on(branch, start).first, begin, span);
        double to = nearestTurn(on(branch, end).first, last, span);
        if (closes) {
            to = from + (up ? span : -span);
        } else if (span > 0.0 && !(std::abs(to - from) < span)) {
            return std::nullopt;  // its ends have gone past one another
        }
        const auto isIn = [&](double t) { return t >= branch.t0 && t <= branch.t1; };
        if (isIn(from) && isIn(to)) return Stretch{branch.curve, from, to, branch.tolerance};
        if (branch.curve->kind() != geo::CurveKind::Intersection) return std::nullopt;
        // Over where it starts and ends: as one curve from another place.
        const auto& curve = static_cast<const geo::IntersectionCurve&>(*branch.curve);
        const double here = std::clamp(nearestTurn(from, 0.5 * (branch.t0 + branch.t1), span),
                                       branch.t0, branch.t1);
        const double there =
            std::clamp(nearestTurn(to, 0.5 * (branch.t0 + branch.t1), span), branch.t0, branch.t1);
        auto one = up ? geo::joined({&curve, here, branch.t1}, {&curve, branch.t0, there}, close)
                      : geo::joined({&curve, here, branch.t0}, {&curve, branch.t1, there}, close);
        up = true;
        return allOf(std::move(one));
    }

    /// Makes one of those of @p branches that go on from one to the next and come round again:
    /// where one runs over a seam of its surface, it is cut there, and it can be so a hair further
    /// on.
    void joinRound(std::vector<geo::intersect::Branch>& branches, double close) const {
        const auto endOf = [&](std::size_t b, bool last) {
            return branches[b].curve->evaluate(last ? branches[b].t1 : branches[b].t0);
        };
        const auto isPart = [&](std::size_t b) {
            return !branches[b].closed &&
                   branches[b].curve->kind() == geo::CurveKind::Intersection &&
                   endOf(b, false).distanceTo(endOf(b, true)) > close;
        };
        const auto stretch = [&](std::size_t b, bool isBack) {
            const geo::intersect::Branch& it = branches[b];
            return geo::IntersectionStretch{&static_cast<const geo::IntersectionCurve&>(*it.curve),
                                            isBack ? it.t1 : it.t0, isBack ? it.t0 : it.t1};
        };
        for (std::size_t b = 0; b < branches.size(); ++b) {
            if (!isPart(b)) continue;
            std::set<std::size_t> on = {b};
            const Vec3 start = endOf(b, false);
            Vec3 here = endOf(b, true);
            geo::IntersectionStretch along = stretch(b, false);
            std::shared_ptr<const geo::IntersectionCurve> made;
            while (here.distanceTo(start) > close) {
                made = nullptr;
                for (std::size_t k = b + 1; k < branches.size() && !made; ++k) {
                    if (on.count(k) != 0 || !isPart(k)) continue;
                    for (const bool last : {false, true}) {
                        if (made || endOf(k, last).distanceTo(here) > close) continue;
                        made = geo::joined(along, stretch(k, last), close);
                        if (!made) continue;  // it turns there: another goes on from here
                        on.insert(k);
                        here = endOf(k, !last);
                    }
                }
                if (!made) break;
                m_kept.push_back(made);
                along = {made.get(), made->range().min, made->range().max};
            }
            if (!made) continue;
            geo::intersect::Branch& round = branches[b];
            round.curve = made;
            round.t0 = made->range().min;
            round.t1 = made->range().max;
            round.closed = true;
            round.tolerance = made->tolerance();
            for (auto k = on.rbegin(); *k != b; ++k) {
                branches.erase(branches.begin() + static_cast<std::ptrdiff_t>(*k));
            }
        }
    }

    static std::optional<Stretch> allOf(std::shared_ptr<const geo::IntersectionCurve> curve) {
        if (!curve) return std::nullopt;
        const geo::Interval range = curve->range();
        const double tolerance = curve->tolerance();
        return Stretch{std::move(curve), range.min, range.max, tolerance};
    }

    /// The same, where the course is on several, each going on from the one before.
    std::optional<Stretch> joinedFrom(const std::vector<geo::intersect::Branch>& branches,
                                      std::vector<Vec3> places, const Vec3& start, const Vec3& end,
                                      bool isFree) const {
        const double close = kNear * m_tolerance.linear;
        const auto off = [&](std::size_t b, const Vec3& p, double& t) {
            t = std::clamp(branches[b].curve->closestParameter(p), branches[b].t0, branches[b].t1);
            return branches[b].curve->evaluate(t).distanceTo(p);
        };
        if (!isFree) {
            places.erase(std::remove_if(places.begin(), places.end(),
                                        [&](const Vec3& p) {
                                            for (std::size_t b = 0; b < branches.size(); ++b) {
                                                double t = 0.0;
                                                if (off(b, p, t) <= close) return false;
                                            }
                                            return true;
                                        }),
                         places.end());
        }
        // The branches it is on, in order: each the one that it is on for the most of them from
        // there on. At a corner it may be as near to one that goes off the other way.
        std::vector<std::size_t> on;
        std::vector<Vec3> all;
        if (!isFree) all.push_back(start);
        all.insert(all.end(), places.begin(), places.end());
        if (!isFree) all.push_back(end);
        for (std::size_t i = 0; i < all.size();) {
            std::size_t most = 0;
            double least = 1e300;
            std::optional<std::size_t> best;
            for (std::size_t b = 0; b < branches.size(); ++b) {
                double t = 0.0;
                const double apart = off(b, all[i], t);
                if (!(apart <= close)) continue;
                std::size_t count = 1;
                while (i + count < all.size() && off(b, all[i + count], t) <= close) ++count;
                if (count < most || (count == most && !(apart < least))) continue;
                most = count;
                least = apart;
                best = b;
            }
            if (!best || branches[*best].curve->kind() != geo::CurveKind::Intersection) {
                return std::nullopt;
            }
            on.push_back(*best);
            i += most;
        }
        if (isFree && on.size() > 2 && on.front() == on.back()) on.pop_back();
        if (on.size() < 2) return std::nullopt;
        // Each from where it goes on from the one before to where the next one does.
        const auto endOf = [&](std::size_t b, bool last) {
            const geo::intersect::Branch& branch = branches[b];
            return branch.curve->evaluate(last ? branch.t1 : branch.t0);
        };
        const auto apart = [&](std::size_t a, bool lastOfA, std::size_t b, bool lastOfB) {
            return endOf(a, lastOfA).distanceTo(endOf(b, lastOfB));
        };
        bool leaves = true;  // whether the first is left where it ends
        bool comes = false;  // whether the next one is come to where it ends
        double least = 1e300;
        for (const bool a : {false, true}) {
            for (const bool b : {false, true}) {
                if (apart(on[0], a, on[1], b) < least) {
                    least = apart(on[0], a, on[1], b);
                    leaves = a;
                    comes = b;
                }
            }
        }
        const geo::intersect::Branch& first = branches[on[0]];
        double from = leaves ? first.t0 : first.t1;
        if (!isFree) off(on[0], start, from);
        std::shared_ptr<const geo::IntersectionCurve> made;
        geo::IntersectionStretch along{&static_cast<const geo::IntersectionCurve&>(*first.curve),
                                       from, leaves ? first.t1 : first.t0};
        for (std::size_t i = 1; i < on.size(); ++i) {
            const geo::intersect::Branch& next = branches[on[i]];
            const bool isLast = i + 1 == on.size();
            if (i > 1)
                comes =
                    apart(on[i - 1], !comes, on[i], true) < apart(on[i - 1], !comes, on[i], false);
            double to = comes ? next.t0 : next.t1;
            if (isLast && !isFree) off(on[i], end, to);
            made = geo::joined(along,
                               {&static_cast<const geo::IntersectionCurve&>(*next.curve),
                                comes ? next.t1 : next.t0, to},
                               close);
            if (!made) return std::nullopt;
            along = {made.get(), made->range().min, made->range().max};
            m_kept.push_back(made);
        }
        return allOf(std::move(made));
    }

    // ---- The body

    /// What became of each edge there was, and of each face that went, in @p body.
    std::vector<Fate> fatesIn(const topo::Solid& body) const {
        using Beside = std::pair<std::string, std::string>;
        const auto besideOf = [](std::string one, std::string other) {
            if (other < one) std::swap(one, other);
            return Beside(std::move(one), std::move(other));
        };
        std::map<Beside, std::vector<const topo::Edge*>> between;
        for (const topo::Edge& made : body.edges()) {
            if (!made.alive) continue;
            between[besideOf(made.halfEdge->face->topoId.tag(),
                             made.halfEdge->twin->face->topoId.tag())]
                .push_back(&made);
        }
        std::vector<Fate> all;
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive || (edge.was.empty() && edge.instead < 0)) continue;
            Fate fate;
            fate.instead = edge.instead;
            for (const topo::HalfEdge* h : edge.was) fate.was.push_back(h->edge);
            const Stretch& along = m_along[e];
            for (const topo::Edge* made :
                 between[besideOf(nameOf(edge.faces[0]), nameOf(edge.faces[1]))]) {
                const Vec3 middle =
                    made->exactCurve->evaluate(0.5 * (made->curveStart + made->curveEnd));
                if (exact::nearestOn(*along.curve, std::min(along.from, along.to),
                                     std::max(along.from, along.to), middle)
                        .distance <= m_tolerance.linear) {
                    fate.is.push_back(made);
                }
            }
            all.push_back(std::move(fate));
        }
        return all;
    }

    /// Has each edge that comes round on itself start where a seam of @p body, which body() made,
    /// comes to it, where none comes to its start. False where that is so of each already.
    bool startAtSeams(const topo::Solid& body) {
        bool isAny = false;
        int number = 0;  // of its corner in the body, where they are in the order of their edges
        std::vector<bool> isFound(m_net.corners.size(), false);
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive) continue;
            const int start = number;
            for (const int c : {edge.from, edge.to}) {
                if (!isFound[at(c)]) ++number;
                isFound[at(c)] = true;
            }
            if (!edge.closes() || number == start) continue;
            const topo::HalfEdge* out = body.vertices()[at(start)].halfEdge;
            const topo::HalfEdge* on = out->twin->next;
            if (on == out || on->edge == out->edge || on->twin->next != out) continue;
            const double middle =
                out->edge->halfEdge == out ? out->edge->curveEnd : out->edge->curveStart;
            Stretch& along = m_along[e];
            const double once = along.to - along.from;
            if (periodOf(*along.curve) > 0.0) {
                along = {along.curve, middle, middle + once, along.tolerance, nullptr};
            } else {
                const auto* fitted = dynamic_cast<const geo::IntersectionCurve*>(along.curve.get());
                if (fitted == nullptr) continue;
                const auto all = geo::joined({fitted, middle, along.to},
                                             {fitted, along.from, middle}, m_tolerance.linear);
                if (!all) continue;
                along = {all, all->range().min, all->range().max, along.tolerance, nullptr};
            }
            m_corners[at(edge.from)] = along.start();
            isAny = true;
        }
        return isAny;
    }

    std::unique_ptr<topo::Solid> body(std::string& problem) {
        Body body(false);
        std::vector<int> corner(m_net.corners.size(), -1);
        std::vector<int> number(m_net.edges.size(), -1);
        // A corner is as sharp as its edges come to it.
        std::vector<double> blunt(m_net.corners.size(), 0.0);
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive) continue;
            const Stretch& along = m_along[e];
            const auto comes = [&](int c, double t) {
                constexpr double kRoom = 1.25;
                const double off = kRoom * along.curve->evaluate(t).distanceTo(m_corners[at(c)]);
                if (off > m_tolerance.linear) blunt[at(c)] = std::max(blunt[at(c)], off);
            };
            comes(edge.from, along.from);
            comes(edge.to, along.to);
        }
        for (std::size_t e = 0; e < m_net.edges.size(); ++e) {
            const Net::Edge& edge = m_net.edges[e];
            if (!edge.alive) continue;
            for (const int c : {edge.from, edge.to}) {
                if (corner[at(c)] >= 0) continue;
                corner[at(c)] = body.corner(m_corners[at(c)], blunt[at(c)]);
            }
            number[e] = body.edge(m_along[e], corner[at(edge.from)], corner[at(edge.to)]);
        }
        for (std::size_t f = 0; f < m_net.faces.size(); ++f) {
            const Net::Face& face = m_net.faces[f];
            if (!face.alive) continue;
            const int made = body.face(m_faces[f].surface, m_faces[f].reversed, m_faces[f].name);
            // Its seam starts at the first that goes round it: as before, where it came to an edge
            // that comes round on itself, whose start that is.
            for (const bool isOneEdge : {true, false}) {
                for (const std::vector<Net::Way>& loop : face.loops) {
                    if (loop.empty() || (loop.size() == 1) != isOneEdge) continue;
                    std::vector<Net::Way> ways;
                    ways.reserve(loop.size());
                    for (const Net::Way& way : loop) {
                        ways.push_back({number[at(way.edge)], way.forward});
                    }
                    body.loop(made, std::move(ways));
                }
            }
        }
        std::string crossed;
        auto made = body.made(m_tolerance, problem, &crossed);
        if (made) return made;
        problem = crossed.empty() ? lost("what it would be is not sound: " + problem)
                                  : "the sides of " + crossed + " run into one another";
        return made;
    }
};

}  // namespace

Refaced refaced(Net net, std::vector<NewFace> faces, const math::ModelTolerance& tolerance,
                const RefaceRules& rules) {
    // A flat B-spline ends where its patch does; the plane it is goes on to where it meets others.
    for (NewFace& face : faces) {
        const auto* spline = dynamic_cast<const geo::NurbsSurface*>(face.surface.get());
        if (spline == nullptr) continue;
        const std::shared_ptr<const geo::Surface> kind = kindOf(*spline, tolerance);
        if (!kind || kind->kind() != geo::SurfaceKind::Plane) continue;
        const Vec2 uv(0.5 * (spline->uRange().min + spline->uRange().max),
                      0.5 * (spline->vRange().min + spline->vRange().max));
        const Vec3 way = kind->normal(0.0, 0.0);
        if (spline->normal(uv.x, uv.y).dot(way) < 0.0) face.reversed = !face.reversed;
        face.surface = kind;
        face.isMoved = true;
        face.by.reset();
    }
    return Refacing(std::move(net), std::move(faces), tolerance, rules).made();
}

}  // namespace hz::model::exact
