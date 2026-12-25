#pragma once

// The catalogue of stage 6 as cases
// (docs/superpowers/plans/2026-12-24-exact-kernel-stage6-blends.md, "The catalogue"): a part, the
// edges chosen on it, and what a fillet or a chamfer leaves, worked out here from formulas with
// nothing of the kernel's. For the tests, the fuzzer and the comparison with OpenCASCADE: no
// GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendDraft.h"
#include "ExactBlendWalls.h"
#include "ExactShapes.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::blend_cases {

using boolean_cases::kPi;
using boolean_cases::SolidPtr;
using math::Vec2;
using math::Vec3;
using model::BooleanType;

enum class Blend { Fillet, Chamfer };

/// The last of the plan's tasks that is built. A case due by then is made; a later one is refused.
inline constexpr int kBuiltTo = 10;

// ---- Volumes by formula

/// The integral of @p f from @p a to @p b, by Simpson's rule: for one smooth all along, to about
/// 1e-14 of it.
template <typename F>
double integral(const F& f, double a, double b) {
    constexpr int kSteps = 2000;
    const double h = (b - a) / kSteps;
    double sum = f(a) + f(b);
    for (int i = 1; i < kSteps; ++i) sum += (i % 2 == 1 ? 4.0 : 2.0) * f(a + h * i);
    return sum * h / 3.0;
}

/// What a blend takes off a square edge, for each unit of its length.
struct Sliver {
    double area = 0.0;
    /// Its first moment about either face's plane. Round an edge that turns with a radius R, the
    /// sliver sweeps R area - moment for each radian where the material is within the turn, and
    /// R area + moment where it is outside. Two at a corner share twice it: each is w(s) wide at a
    /// depth s below the face they share, and the integral of w w ds is twice that of w w / 2.
    double moment = 0.0;
};

inline Sliver sliverOf(Blend blend, double size) {
    if (blend == Blend::Chamfer) return {size * size / 2.0, size * size * size / 6.0};
    return {size * size * (1.0 - kPi / 4.0), size * size * size * (5.0 / 6.0 - kPi / 4.0)};
}

/// How much less the blends of a box's three edges at a corner take together than each would alone
/// along the whole of its edge: a ball's eighth is left of a fillet's corner, and three chamfers
/// run on until they cut one another.
inline double sharedAtCorner(Blend blend, double size) {
    const double cube = size * size * size;
    if (blend == Blend::Chamfer) return 0.75 * cube;
    return 3.0 * size * sliverOf(blend, size).area - cube * (1.0 - kPi / 6.0);
}

/// An edge between two planes that starts at @p from and runs along the unit @p way for @p length;
/// the planes' ways out of the material, which is less than half a turn round it. It ends on the
/// planes through its two ends whose normals are @p first and @p last, of two of the latter on
/// whichever comes sooner: these halve the sliver between them.
struct FlatEdge {
    Vec3 way;
    double length = 0.0;
    std::array<Vec3, 2> out;
    Vec3 first;
    std::vector<Vec3> last;

    /// What a blend takes off it.
    double removed(Blend blend, double size) const { return removed(blend, size, size); }

    /// The same of one that changes evenly from @p size, where the edge starts, to @p other at its
    /// end, and on past both.
    double removed(Blend blend, double size, double other) const {
        // From the edge to where the blend is, across it: along a ball's round between the two
        // places it touches the planes at, or a flat's line. How much longer or shorter the sliver
        // is than the edge grows with how far from that, for all the planes go through its ends.
        const Vec3 bisector = (out[0] + out[1]).normalized() * -1.0;
        const double sine = -bisector.dot(out[0]);  // of half the angle between the planes
        const Vec3 side = (out[0] - out[1]).normalized();
        const double half = kPi / 2 - std::asin(sine);  // that the ball's round turns
        const double cosine = std::sqrt(1.0 - sine * sine);
        const auto at = [&](double s) {  // -1 to 1
            if (blend == Blend::Chamfer) {
                return bisector * cosine + side * (s * sine);
            }
            return bisector * (1.0 / sine - std::cos(half * s)) + side * std::sin(half * s);
        };
        const auto along = [&](double s) {
            if (blend == Blend::Chamfer) return side * sine;
            return bisector * (half * std::sin(half * s)) + side * (half * std::cos(half * s));
        };
        const auto until = [&](const Vec3& q, const Vec3& plane) {
            return -q.dot(plane) / way.dot(plane);
        };
        // A ray from the edge out to the blend, moved along: between where the first plane cuts it
        // off and where the first of the last ones does. Each place on it counts by how far out.
        const double grows = (other - size) / length;
        const auto element = [&](double s) {
            const Vec3 q = at(s);
            double more = 1e300;
            for (const Vec3& plane : last) more = std::min(more, until(q, plane));
            const double less = until(q, first);
            const std::array<double, 2> far = {size / (1.0 - grows * less),
                                               other / (1.0 - grows * more)};
            const std::array<double, 2> reach = {far[0] * less, length + far[1] * more};
            const double moment =
                far[0] * far[0] * reach[0] +
                (far[0] * far[0] + far[0] * far[1] + far[1] * far[1]) * (reach[1] - reach[0]) +
                far[1] * far[1] * (length - reach[1]);
            return std::abs(q.cross(along(s)).dot(way)) * moment / 6.0;
        };
        return integral(element, -1.0, 0.0) + integral(element, 0.0, 1.0);
    }
};

/// What a ball takes off the tip at @p tip of planes whose ways out are @p out, in their order
/// round it, each of which it touches: from there to the planes across the edges through its
/// centre, which is @p centre.
inline double removedAtTip(const Vec3& tip, const std::vector<Vec3>& out, const Vec3& centre,
                           double radius) {
    double volume = 0.0;
    double angles = 0.0;  // between the edges, on the faces
    const std::size_t n = out.size();
    const auto edge = [&](std::size_t i) {  // between the planes i and i + 1, down from the tip
        const Vec3 way = out[i].cross(out[(i + 1) % n]).normalized();
        return way.dot(centre - tip) > 0.0 ? way : way * -1.0;
    };
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3 way = edge(i);
        const Vec3 foot = way * way.dot(centre - tip) + tip - centre;
        for (const std::size_t f : {i, (i + 1) % n}) {
            volume += std::abs((out[f] * radius).cross(foot).dot(tip - centre)) / 6.0;
        }
        angles += std::acos(std::clamp(way.dot(edge((i + 1) % n)), -1.0, 1.0));
    }
    return volume - radius * radius * radius / 3.0 * (2.0 * kPi - angles);
}

/// The outline of a section, run counter-clockwise from its first point and closed to it: what it
/// encloses, and what that sweeps turned about x = 0.
class Outline {
public:
    explicit Outline(const Vec2& start) : m_start(start), m_at(start) {}

    /// Straight on to @p p.
    Outline& to(const Vec2& p) {
        const double rise = p.y - m_at.y;
        m_area += 0.5 * (m_at.x + p.x) * rise;
        m_square += (m_at.x * m_at.x + m_at.x * p.x + p.x * p.x) / 3.0 * rise;
        m_at = p;
        return *this;
    }

    /// Round @p centre to @p p, counter-clockwise unless @p left is false.
    Outline& round(const Vec2& centre, const Vec2& p, bool left = true) {
        const Vec2 from = m_at - centre;
        const Vec2 way = p - centre;
        const double r = from.length();
        const double a = std::atan2(from.y, from.x);
        double b = std::atan2(way.y, way.x);
        if (left && b <= a) b += 2.0 * kPi;
        if (!left && b >= a) b -= 2.0 * kPi;
        // x = c + r cos t, and dy = r cos t dt.
        const auto one = [](double t) { return std::sin(t); };
        const auto two = [](double t) { return t / 2.0 + std::sin(2.0 * t) / 4.0; };
        const auto three = [](double t) { return std::sin(t) - std::pow(std::sin(t), 3) / 3.0; };
        const double c = centre.x;
        m_area += c * r * (one(b) - one(a)) + r * r * (two(b) - two(a));
        m_square += c * c * r * (one(b) - one(a)) + 2.0 * c * r * r * (two(b) - two(a)) +
                    r * r * r * (three(b) - three(a));
        m_at = p;
        return *this;
    }

    /// Straight on toward @p at and from it toward @p next, the corner there blended.
    Outline& blended(const Vec2& at, const Vec2& next, Blend blend, double size) {
        const Vec2 back = (m_at - at).normalized();
        const Vec2 on = (next - at).normalized();
        if (blend == Blend::Chamfer) return to(at + back * size).to(at + on * size);
        const double half = 0.5 * std::acos(back.dot(on));
        const Vec2 centre = at + (back + on).normalized() * (size / std::sin(half));
        const double setback = size / std::tan(half);
        to(at + back * setback);
        return round(centre, at + on * setback, on.cross(back) > 0.0);
    }

    double area() const { return closed().m_area; }
    double turned() const { return kPi * closed().m_square; }

private:
    Outline closed() const {
        Outline whole = *this;
        whole.to(m_start);
        return whole;
    }

    Vec2 m_start, m_at;
    double m_area = 0.0;    // the integral of x dy
    double m_square = 0.0;  // of x x dy
};

/// The point at a straight distance @p chord from @p from round @p centre: counter-clockwise from
/// it, or the other way where @p chord is negative.
inline Vec2 along(const Vec2& centre, const Vec2& from, double chord) {
    const Vec2 arm = from - centre;
    const double turn = 2.0 * std::asin(chord / 2.0 / arm.length());
    return centre + Vec2(arm.x * std::cos(turn) - arm.y * std::sin(turn),
                         arm.x * std::sin(turn) + arm.y * std::cos(turn));
}

// ---- Parts

using Profile = std::vector<std::shared_ptr<draft::DraftEntity>>;

inline Profile polygon(const std::vector<Vec2>& corners) {
    Profile lines;
    lines.reserve(corners.size());
    for (std::size_t i = 0; i < corners.size(); ++i) {
        lines.push_back(
            std::make_shared<draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    return lines;
}

inline Profile rectangle(const Vec2& lo, const Vec2& hi) {
    return polygon({lo, {hi.x, lo.y}, hi, {lo.x, hi.y}});
}

inline Profile circle(const Vec2& centre, double radius) {
    return {std::make_shared<draft::DraftCircle>(centre, radius)};
}

inline SolidPtr madeOr(SolidPtr made, const std::string& what, const std::string& why) {
    if (made == nullptr) throw std::runtime_error("the case's " + what + " was not made: " + why);
    return made;
}

/// @p profile swept @p height up from @p z, as a feature called @p name makes it.
inline SolidPtr upright(const std::string& name, const Profile& profile, double z, double height) {
    std::string why;
    return madeOr(model::Extrude::exact(profile, {{0, 0, z}, Vec3::UnitZ, Vec3::UnitX}, Vec3::UnitZ,
                                        height, name, &why),
                  name, why);
}

/// @p corners in x and z swept @p length along y from y = 0.
inline SolidPtr alongY(const std::string& name, const std::vector<Vec2>& corners, double length) {
    // The plane's axes are x and z, and so its normal is -y.
    std::string why;
    return madeOr(model::Extrude::exact(polygon(corners), {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX},
                                        Vec3::UnitY, length, name, &why),
                  name, why);
}

/// @p corners in x (never negative) and z, turned about z.
inline SolidPtr turned(const std::string& name, const std::vector<Vec2>& corners) {
    std::string why;
    return madeOr(model::Revolve::exact(polygon(corners), {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX},
                                        Vec3(), Vec3::UnitZ, 2.0 * kPi, name, &why),
                  name, why);
}

inline SolidPtr ball(const Vec3& centre, double radius) {
    geo::Frame frame;
    frame.origin = centre;
    return model::exact::makeSphere(frame, radius);
}

/// The one body of @p type done to @p a and @p b.
inline SolidPtr one(const SolidPtr& a, const SolidPtr& b, BooleanType type) {
    auto result = model::exact::combine(*a, *b, type);
    if (result.bodies.size() != 1) {
        throw std::runtime_error("the case's part was not made in one body: " + result.reason);
    }
    return std::move(result.bodies.front());
}

/// A rod of @p radius from @p at along the unit @p way for @p length.
inline SolidPtr rodAlong(const std::string& name, const Vec3& at, const Vec3& way, double radius,
                         double length) {
    const Vec3 x = std::abs(way.x) < 0.7 ? way.cross(Vec3::UnitX) : way.cross(Vec3::UnitY);
    std::string why;
    return madeOr(model::Extrude::exact(circle({0, 0}, radius), {at, way, x.normalized()}, way,
                                        length, name, &why),
                  name, why);
}

/// @p part scaled by @p by, unevenly: every face and edge of it is a B-spline then.
inline SolidPtr scaled(const SolidPtr& part, const Vec3& by) {
    std::string why;
    SolidPtr made = model::Pattern::transformed(*part, math::Mat4::scale(by), &why);
    if (!why.empty()) made = nullptr;
    return madeOr(std::move(made), "scaled part", why);
}

/// @p part as it is, but for its faces, which are B-splines.
inline SolidPtr asSplines(const SolidPtr& part) {
    return scaled(scaled(part, Vec3(1, 1, 2)), Vec3(1, 1, 0.5));
}

/// The edge of @p part that passes through @p at: within what a fitted one may be off, which is
/// more on a larger part.
inline const topo::Edge& edgeAt(const topo::Solid& part, const Vec3& at) {
    const double within = std::max(1e-6, topo::exactTolerance(part).linear);
    const topo::Edge* found = nullptr;
    for (const topo::Edge& edge : part.edges()) {
        if (!edge.alive || !edge.exactCurve) continue;
        double t = edge.exactCurve->closestParameter(at);
        if (edge.exactCurve->evaluate(t).distanceTo(at) > within) continue;
        const double from = std::min(edge.curveStart, edge.curveEnd);
        const double to = std::max(edge.curveStart, edge.curveEnd);
        if (edge.exactCurve->periodic()) {
            const geo::Interval range = edge.exactCurve->range();
            const double period = range.max - range.min;
            t += period * std::ceil((from - t) / period);
        }
        if (t < from || t > to) continue;
        if (found != nullptr) throw std::runtime_error("two of the case's edges pass there");
        found = &edge;
    }
    if (found == nullptr) throw std::runtime_error("no edge of the case's part passes there");
    return *found;
}

/// @p box, its foot's corner at the origin and its sides as x and y run.
inline SolidPtr drafted(const DraftedBox& box) {
    const double in = box.lean * box.height;
    const std::vector<Vec2> side = {
        {0, 0}, {box.side, 0}, {box.side - in, box.height}, {in, box.height}};
    std::string why;
    const SolidPtr sharp =
        one(alongY("roof", side, box.side),
            madeOr(model::Extrude::exact(polygon(side), {Vec3(), Vec3::UnitX, Vec3::UnitY},
                                         Vec3::UnitX, box.side, "gable", &why),
                   "gable", why),
            BooleanType::Intersect);
    std::vector<model::exact::BlendEdge> uprights;
    for (const double x : {0.0, box.side}) {
        for (const double y : {0.0, box.side}) {
            const Vec3 foot(x, y, 0);
            const Vec3 way(x > 0 ? -box.lean : box.lean, y > 0 ? -box.lean : box.lean, 1);
            uprights.push_back(
                {edgeAt(*sharp, foot + way * (box.height / 2)).topoId, box.radius, {}});
        }
    }
    auto made = model::exact::fillet(*sharp, uprights, "uprights");
    if (made.bodies.size() != 1) {
        throw std::runtime_error("the case's uprights were not rounded: " + made.reason);
    }
    return std::move(made.bodies.front());
}

// ---- The cases

/// What the faceted FilletOp and ChamferOp make of a case at their default fineness, as the
/// application measures it: what the exact blends are to do better than. A test holds this to them.
struct Faceted {
    bool made = false;
    double off = 0.0;  ///< by how much more it takes off or adds than it should, as a part of that
};

struct BlendCase {
    std::string name;
    std::string rows;  ///< of the plan's catalogue
    int task = 0;      ///< which of the plan's tasks builds it
    std::function<SolidPtr()> part;
    std::vector<Vec3> on;  ///< a point on each edge chosen, and on no other
    Blend blend = Blend::Fillet;
    double size = 0.0;  ///< the ball's radius, or the distance on both faces
    std::vector<model::exact::RadiusAt> radii;  ///< in place of it, where it changes
    double before = 0.0;
    double after = 0.0;     ///< the volume, by formula
    std::size_t faces = 0;  ///< how many the part has then
    Faceted faceted;

    std::vector<topo::TopologyID> edges(const topo::Solid& made) const {
        std::vector<topo::TopologyID> ids;
        ids.reserve(on.size());
        for (const Vec3& at : on) ids.push_back(edgeAt(made, at).topoId);
        return ids;
    }

    bool due() const { return task <= kBuiltTo; }

    model::exact::BlendResult made(const topo::Solid& of) const {
        if (blend == Blend::Chamfer) {
            return model::exact::chamfer(of, edges(of), size, size, "blend");
        }
        std::vector<model::exact::BlendEdge> chosen;
        for (const topo::TopologyID& id : edges(of)) chosen.push_back({id, size, radii});
        return model::exact::fillet(of, chosen, "blend");
    }
};

namespace detail {

inline SolidPtr box() {
    return upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
}
/// A pyramid 20 by 20 and 12 high.
inline SolidPtr pyramid() {
    const std::vector<Vec2> side = {{0, 0}, {20, 0}, {10, 12}};
    std::string why;
    return one(alongY("roof", side, 20),
               madeOr(model::Extrude::exact(polygon(side), {Vec3(), Vec3::UnitX, Vec3::UnitY},
                                            Vec3::UnitX, 20, "gable", &why),
                      "gable", why),
               BooleanType::Intersect);
}
inline SolidPtr plate() {
    return upright("plate", rectangle({-20, -20}, {20, 20}), -5, 5);
}
inline SolidPtr cylinder() {
    return upright("rod", circle({0, 0}, 5), 0, 10);
}

/// Two parallel rods, 5 round and 8 apart.
inline SolidPtr twoRods() {
    return one(upright("left", circle({0, 0}, 5), 0, 10),
               upright("right", circle({8, 0}, 5), 0, 10), BooleanType::Union);
}

inline SolidPtr slot() {
    std::string why;
    const Profile outline = {std::make_shared<draft::DraftLine>(Vec2(0, -4), Vec2(12, -4)),
                             std::make_shared<draft::DraftArc>(Vec2(12, 0), 4, -kPi / 2, kPi / 2),
                             std::make_shared<draft::DraftLine>(Vec2(12, 4), Vec2(0, 4)),
                             std::make_shared<draft::DraftArc>(Vec2(0, 0), 4, kPi / 2, 1.5 * kPi)};
    return upright("slot", outline, 0, 6);
}

inline const std::vector<Vec2>& ell() {
    static const std::vector<Vec2> kCorners = {{0, 0}, {20, 0}, {20, 5}, {8, 5}, {8, 20}, {0, 20}};
    return kCorners;
}

/// @p part with the edge at @p on blended before.
inline SolidPtr with(const SolidPtr& part, Blend blend, const Vec3& on, double size) {
    const topo::TopologyID edge = edgeAt(*part, on).topoId;
    model::exact::BlendResult result =
        blend == Blend::Chamfer ? model::exact::chamfer(*part, {edge}, size, size, "first")
                                : model::exact::fillet(*part, {{edge, size}}, "first");
    if (result.bodies.size() != 1) throw std::runtime_error("the first blend: " + result.reason);
    return std::move(result.bodies.front());
}

/// The volume of @p corners, in x and z, turned about z or swept @p length, that corner @p k of
/// them is blended.
inline Outline outlined(const std::vector<Vec2>& corners, std::size_t k, Blend blend, double size) {
    const std::size_t n = corners.size();
    Outline outline(corners[(k + n - 1) % n]);
    outline.blended(corners[k], corners[(k + 1) % n], blend, size);
    for (std::size_t i = 1; i + 1 < n; ++i) outline.to(corners[(k + i) % n]);
    return outline;
}

inline Outline plain(const std::vector<Vec2>& corners) {
    Outline outline(corners.front());
    for (const Vec2& corner : corners) outline.to(corner);
    return outline;
}

}  // namespace detail

namespace detail {

inline std::vector<BlendCase> allCases() {
    constexpr Blend kFillet = Blend::Fillet;
    constexpr Blend kChamfer = Blend::Chamfer;
    constexpr std::array<Blend, 2> kBoth = {kFillet, kChamfer};
    std::vector<BlendCase> cases;
    const auto add = [&cases](const std::string& name, const std::string& rows, int task,
                              std::function<SolidPtr()> part, std::vector<Vec3> on, Blend blend,
                              double size, double before, double after, std::size_t faces,
                              Faceted faceted) {
        cases.push_back({name + (blend == Blend::Fillet ? "Fillet" : "Chamfer"),
                         rows,
                         task,
                         std::move(part),
                         std::move(on),
                         blend,
                         size,
                         {},
                         before,
                         after,
                         faces,
                         faceted});
    };
    const auto fails = Faceted{};
    const auto off = [](double by) { return Faceted{true, by}; };  // off(0): right

    // A box 20 by 20 by 10: one edge, two and three at a corner, a face's four, and all twelve.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const Sliver s = sliverOf(blend, 2);
        const double corner = sharedAtCorner(blend, 2);
        const Vec3 x(10, 20, 10);
        const Vec3 y(20, 10, 10);
        const Vec3 z(20, 20, 5);
        add("BoxEdge", "E1 V1", round ? 4 : 5, box, {y}, blend, 2, 4000, 4000 - 20 * s.area, 7,
            off(0));
        add("BoxTwoAtACorner", "E1 V4", round ? 7 : 5, box, {x, y}, blend, 2, 4000,
            4000 - 40 * s.area + 2 * s.moment, 8, off(0));
        add("BoxThreeAtACorner", "E1 V5", round ? 7 : 5, box, {x, y, z}, blend, 2, 4000,
            4000 - 50 * s.area + corner, round ? 10 : 9, off(0));
        add("BoxTop", "E1 V4 R1", round ? 7 : 5, box, {x, y, {10, 0, 10}, {0, 10, 10}}, blend, 2,
            4000, 4000 - 80 * s.area + 8 * s.moment, 10, off(0));
        std::vector<Vec3> all;
        for (const double p : {0.0, 20.0}) {
            for (const double q : {0.0, 20.0}) {
                all.insert(all.end(), {{10, p, q / 2}, {p, 10, q / 2}, {p, q, 5}});
            }
        }
        add("BoxAllTwelve", "E1 V5", round ? 7 : 5, box, all, blend, 2, 4000,
            4000 - 200 * s.area + 8 * corner, round ? 26 : 18, off(0));
    }

    // A pyramid's tip, where four faces meet: one of the edges that go up to it, which ends on two
    // of them, and all four.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const double size = 1.5;
        const Vec3 tip(10, 10, 12);
        const std::vector<Vec3> out = {Vec3(-12, 0, 10).normalized(), Vec3(0, -12, 10).normalized(),
                                       Vec3(12, 0, 10).normalized(), Vec3(0, 12, 10).normalized()};
        const FlatEdge up{(tip - Vec3()).normalized(),
                          tip.length(),
                          {out[0], out[1]},
                          Vec3::UnitZ,
                          {out[2], out[3]}};
        add("PyramidEdge", "E1 V3", 7, pyramid, {{5, 5, 6}}, blend, size, 1600,
            1600 - up.removed(blend, size), 6, fails);
        if (!round) continue;
        // Its centre is right below the tip, and the edges end where that is across them.
        const Vec3 centre = tip - Vec3::UnitZ * (size / out[0].z);
        FlatEdge below = up;
        below.length -= up.way.dot(tip - centre);
        below.last = {up.way};
        add("PyramidTip", "E1 V7", 7, pyramid, {{5, 5, 6}, {15, 5, 6}, {15, 15, 6}, {5, 15, 6}},
            blend, size, 1600,
            1600 - 4 * below.removed(blend, size) - removedAtTip(tip, out, centre, size), 10,
            fails);
    }

    // A wedge's sharp edge, whose faces are 36.87 degrees apart; an L's inner edge; a notch's three
    // inner edges; and an L's inner edge with the two outer ones that meet it.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const std::vector<Vec2> wedge = {{0, 0}, {12, 0}, {0, 9}};
        add(
            "WedgeEdge", "E1 V1", round ? 4 : 5, [wedge] { return alongY("wedge", wedge, 20); },
            {{12, 10, 0}}, blend, 1, 54 * 20, outlined(wedge, 1, blend, 1).area() * 20, 6, off(0));
        const Sliver two = sliverOf(blend, 2);
        const auto bent = [] { return alongY("ell", ell(), 20); };
        add("EllInside", "E1 V1", round ? 4 : 5, bent, {{8, 10, 5}}, blend, 2, 4400,
            4400 + 20 * two.area, 9, off(0));
        const Sliver s = sliverOf(blend, 1);
        const auto notched = [] {
            return one(box(), upright("notch", rectangle({12, 12}, {25, 25}), 5, 10),
                       BooleanType::Subtract);
        };
        add("NotchThreeInside", "E1 V5", round ? 7 : 5, notched,
            {{12, 12, 7.5}, {12, 16, 5}, {16, 12, 5}}, blend, 1, 3680,
            3680 + 21 * s.area - sharedAtCorner(blend, 1), round ? 13 : 12, round ? fails : off(0));
        if (!round) continue;
        // The outer two go round the inner one, which is rolled first: a quarter turn of radius 1,
        // the material outside it.
        add("EllCorner", "E1 V6", 7, bent, {{8, 10, 5}, {14, 20, 5}, {8, 20, 12.5}}, blend, 1, 4400,
            4400 + 20 * s.area - 25 * s.area - kPi / 2 * (s.area + s.moment), 12, fails);
    }

    // Rims: a rod's, with a ball less than half as large, more than half, and as large as the rod;
    // a post's foot; a hole's rim, and a blind one's floor.
    const double rod = 250 * kPi;
    for (const double r : {2.0, 3.0, 5.0}) {
        const std::vector<Vec2> half = {{0, 0}, {5, 0}, {5, 10}, {0, 10}};
        const std::string name = r == 2 ? "RodRim" : r == 3 ? "RodRimOverHalf" : "RodDome";
        add(name, "E2 R1", 4, cylinder, {{-5, 0, 10}}, kFillet, r, rod,
            outlined(half, 2, kFillet, r).turned(), r == 5 ? 3 : 4,
            r == 5 ? fails : off(r == 3 ? 0.0264 : 0));
    }
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const int task = round ? 4 : 5;
        const Sliver two = sliverOf(blend, 2);
        const Sliver s = sliverOf(blend, 1);
        if (!round) {
            add("RodRim", "E2 R1", task, cylinder, {{-5, 0, 10}}, blend, 2, rod,
                rod - 2 * kPi * (5 * two.area - two.moment), 4, off(0.0162));
        }
        add(
            "PostFoot", "E2 R1", task, [] { return one(plate(), cylinder(), BooleanType::Union); },
            {{-5, 0, 0}}, blend, 2, 8000 + rod, 8000 + rod + 2 * kPi * (5 * two.area + two.moment),
            9, round ? off(0) : fails);
        add(
            "HoleRim", "E2 R1", task,
            [] {
                return one(plate(), upright("drill", circle({0, 0}, 5), -6, 8),
                           BooleanType::Subtract);
            },
            {{-5, 0, 0}}, blend, 2, 8000 - 125 * kPi,
            8000 - 125 * kPi - 2 * kPi * (5 * two.area + two.moment), 8, round ? off(0) : fails);
        add(
            "HoleFloor", "E2 R1", task,
            [] {
                return one(plate(), upright("drill", circle({0, 0}, 5), -3, 8),
                           BooleanType::Subtract);
            },
            {{-5, 0, -3}}, blend, 1, 8000 - 75 * kPi,
            8000 - 75 * kPi + 2 * kPi * (5 * s.area - s.moment), 9, off(round ? 0 : 0.0327));
        // A slot's rim, all of it: 12 between its ends' centres, 4 round, 6 high.
        const double whole = 96 * kPi + 576;
        add("SlotRim", "E1 E2 R1 R2", 6, slot, {{6, -4, 6}, {16, 0, 6}, {6, 4, 6}, {-4, 0, 6}},
            blend, 1, whole, whole - 24 * s.area - 2 * kPi * (4 * s.area - s.moment), 10,
            round ? fails : off(0.0128));
    }

    // Round faces about one axis that are not square to one another: a frustum's top, and where a
    // rod goes over into a cone. A ball cut flat, and two balls joined.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const int task = round ? 4 : 5;
        const std::vector<Vec2> frustum = {{0, 0}, {8, 0}, {4, 10}, {0, 10}};
        add(
            "FrustumRim", "E3 R1", task, [frustum] { return turned("frustum", frustum); },
            {{-4, 0, 10}}, blend, 1, plain(frustum).turned(),
            outlined(frustum, 2, blend, 1).turned(), 4, round ? off(0) : fails);
        const std::vector<Vec2> shaft = {{0, 0}, {5, 0}, {5, 6}, {2, 10}, {0, 10}};
        add(
            "ShaftShoulder", "E3 R1", task, [shaft] { return turned("shaft", shaft); },
            {{-5, 0, 6}}, blend, 1, plain(shaft).turned(), outlined(shaft, 2, blend, 1).turned(), 5,
            round ? fails : off(0.0929));

        const Vec2 rim(std::sqrt(27.0), 3);
        Outline cut({0, -6});
        if (round) {
            // The ball's centre is 5 from the large one's, and 1 below the flat.
            const Vec2 centre(std::sqrt(21.0), 2);
            cut.round({0, 0}, centre * 1.2).round(centre, {centre.x, 3});
        } else {
            cut.round({0, 0}, along({0, 0}, rim, -1)).to({rim.x - 1, 3});
        }
        add(
            "CutBallRim", "E4 R1", task,
            [] {
                return one(ball({0, 0, 0}, 6), upright("knife", rectangle({-9, -9}, {9, 9}), 3, 6),
                           BooleanType::Subtract);
            },
            {{-rim.x, 0, 3}}, blend, 1, Outline({0, -6}).round({0, 0}, rim).to({0, 3}).turned(),
            cut.to({0, 3}).turned(), 3, round ? off(0.2563) : fails);

        // Balls 5 and 4 round, their centres 6 apart: they meet 3.75 up from the first's.
        const Vec2 above(0, 6);
        const Vec2 neck(std::sqrt(25 - 3.75 * 3.75), 3.75);
        Outline joined({0, -5});
        if (round) {
            const double up = 47.0 / 12.0;  // 6 from the one centre and 5 from the other
            const Vec2 centre(std::sqrt(36 - up * up), up);
            joined.round({0, 0}, centre * (5.0 / 6.0))
                .round(centre, above + (centre - above) * 0.8, false);
        } else {
            joined.round({0, 0}, along({0, 0}, neck, -1)).to(along(above, neck, 1));
        }
        add(
            "TwoBallsNeck", "E4 R1", task,
            [] {
                return one(ball({0, 0, 0}, 5), ball({0, 0, 6}, 4), BooleanType::Union);
            },
            {{-neck.x, 0, neck.y}}, blend, 1,
            Outline({0, -5}).round({0, 0}, neck).round(above, {0, 10}).turned(),
            joined.round(above, {0, 10}).turned(), 3, fails);
    }

    // Edges along a cylinder: a rod with a flat, one of its long edges; two rods side by side, both
    // of the edges between them.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const int task = round ? 4 : 5;
        Outline flat({3, -4});
        if (round) {
            const Vec2 centre(2.5, std::sqrt(14.0));  // 4.5 from the axis
            flat.to({3, centre.y}).round(centre, centre * (10.0 / 9.0));
        } else {
            flat.to({3, 3.5}).to(along({0, 0}, {3, 4}, 0.5));
        }
        add(
            "FlatRodEdge", "E5 V1", task,
            [] {
                return one(upright("rod", circle({0, 0}, 5), 0, 20),
                           upright("knife", rectangle({3, -9}, {9, 9}), -1, 22),
                           BooleanType::Subtract);
            },
            {{3, 4, 10}}, blend, 0.5,
            Outline({3, -4}).to({3, 4}).round({0, 0}, {3, -4}).area() * 20,
            flat.round({0, 0}, {3, -4}).area() * 20, 5, off(round ? 0.4937 : 0.0887));

        const Vec2 right(8, 0);
        const auto between = [&](Outline outline, double way) {
            // From the one rod to the other over the place they cross at, (4, 3 way).
            const Vec2 from = way < 0 ? Vec2() : right;
            const Vec2 onto = way < 0 ? right : Vec2();
            if (round) {
                const Vec2 centre(4, way * std::sqrt(20.0));  // 6 from both axes
                outline.round(from, from + (centre - from) * (5.0 / 6.0));
                outline.round(centre, onto + (centre - onto) * (5.0 / 6.0), false);
            } else {
                outline.round(from, along(from, {4, 3 * way}, -1));
                outline.to(along(onto, {4, 3 * way}, 1));
            }
            return outline;
        };
        const Outline both =
            between(between(Outline({-5, 0}), -1).round(right, {13, 0}), 1).round({0, 0}, {-5, 0});
        add("TwoRodsBetween", "E5 V1", task, twoRods, {{4, 3, 5}, {4, -3, 5}}, blend, 1,
            Outline({4, -3}).round(right, {4, 3}).round({0, 0}, {4, -3}).area() * 10,
            both.area() * 10, 6, fails);
    }

    // The box with a post through it at (18, 14), 4 round, that stands out of one side: the top
    // edge there runs into the post's round wall at a slant, y = 14 - sqrt(16 - (x - 18)^2).
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const double d = 1.5;
        const auto reach = [](double x) { return 14 - std::sqrt(16 - (x - 18) * (x - 18)); };
        // How deep the sliver is at x, times how long: with x = 20 - d + d sin t for the round one,
        // so that what is integrated is smooth.
        const double removed =
            round ? integral(
                        [&](double t) {
                            return d * (1 - std::cos(t)) * reach(20 - d + d * std::sin(t)) * d *
                                   std::cos(t);
                        },
                        0, kPi / 2)
                  : integral([&](double x) { return (x - (20 - d)) * reach(x); }, 20 - d, 20);
        // What of the post is outside the box: 5 high on both ends, and a segment of it between,
        // which parts the side it comes out of in two.
        const double before = 4000 + 16 * kPi * 10 + (16 * kPi / 3 - 2 * std::sqrt(12.0)) * 10;
        add(
            "EdgeIntoPost", "E1 V1 V2", round ? 4 : 5,
            [] {
                return one(box(), upright("post", circle({18, 14}, 4), -5, 20), BooleanType::Union);
            },
            {{20, 5, 10}}, blend, d, before, before - removed, 11, fails);
    }
    // A rod 5 round out of one 8 round, from the middle of that at 90, 60 and 30 degrees to it, and
    // the hole it leaves right through it; a rod cut off at 45 degrees; one that stands out of a
    // cone, and one out of a ball beside its middle. The volumes before are what each line along
    // the rod has outside the other, or in it.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const auto change = [round](const EdgeRoundRod& edge) {
            return round ? edge.rounded(1) : edge.bevelled(1);
        };
        const Vec3 up = Vec3::UnitZ;
        for (const int degrees : {90, 60, 30}) {
            const double sine = std::sin(degrees * kPi / 180);
            const Vec3 way(sine, 0, std::cos(degrees * kPi / 180));
            const double within =
                overDisc(5, [&](double, double y) { return std::sqrt(64 - y * y); }) / sine;
            const double tall = 64 * kPi * 80;
            const Wall rod = Wall::rod({}, way, 5);
            const Wall other = Wall::rod({}, up, 8);
            const auto edge = [&](double side) {
                return EdgeRoundRod{rod, other, {1, side}, 8 / sine};
            };
            const std::string at = std::to_string(degrees);
            const auto post = [] { return upright("tall", circle({0, 0}, 8), -40, 80); };
            const double joined = tall + 25 * kPi * 38 - within;
            add(
                "RodsAt" + at, "E6 R1", 8,
                [post, way] {
                    return one(post(), rodAlong("side", {}, way, 5, 38), BooleanType::Union);
                },
                {edge(1).even(10, 0)}, blend, 1, joined, joined + change(edge(1)), 6, fails);
            const double bored = tall - 2 * within;
            add(
                "RodThroughRodAt" + at, "E6 R1", 8,
                [post, way] {
                    return one(post(), rodAlong("drill", way * -38, way, 5, 76),
                               BooleanType::Subtract);
                },
                {edge(-1).even(10, 0)}, blend, 1, bored, bored - change(edge(-1)), 5, fails);
        }

        const Vec3 slanted = Vec3(1, 0, 1).normalized();
        add(
            "RodCutAslant", "E6 R1", 8,
            [slanted] {
                return one(upright("rod", circle({0, 0}, 5), -10, 30),
                           rodAlong("knife", {}, slanted, 60, 60), BooleanType::Subtract);
            },
            {{0, 5, 0}}, blend, 1, 250 * kPi,
            250 * kPi - change({Wall::rod({}, up, 5), Wall::plane({}, slanted), {-1, -1}}), 4,
            fails);

        const double wide = 0.4;  // for each unit down from its tip, 25 up
        const double cone = kPi * wide * wide * 45 * 45 * 45 / 3 + 9 * kPi * 30 -
                            overDisc(3, [&](double up, double y) {
                                const double far = wide * (25 - up);
                                return std::sqrt(far * far - y * y);
                            });
        const Wall out = Wall::rod({}, Vec3::UnitX, 3);
        const EdgeRoundRod onCone{out, Wall::cone({0, 0, 25}, up * -1, std::atan(wide)), {1, 1}, 9};
        add(
            "RodOutOfCone", "E6 R1", 8,
            [wide] {
                return one(turned("cone", {{0, -20}, {45 * wide, -20}, {0, 25}}),
                           rodAlong("side", {}, Vec3::UnitX, 3, 30), BooleanType::Union);
            },
            {onCone.even(10, 0)}, blend, 1, cone, cone + change(onCone), 5, fails);
        const double balled = 4000 * kPi / 3 + 9 * kPi * 30 - overDisc(3, [](double x, double y) {
                                  return std::sqrt(100 - (4 + x) * (4 + x) - y * y);
                              });
        const EdgeRoundRod onBall{
            Wall::rod({0, 4, 0}, Vec3::UnitX, 3), Wall::ball({}, 10), {1, 1}, 9};
        add(
            "RodOutOfBall", "E6 R1", 8,
            [] {
                return one(ball({0, 0, 0}, 10), rodAlong("side", {0, 4, 0}, Vec3::UnitX, 3, 30),
                           BooleanType::Union);
            },
            {onBall.even(10, 0)}, blend, 1, balled, balled + change(onBall), 4, fails);
    }

    // B-splines. An oval rod 14 by 10, its rim, and its foot on a plate of flat faces: square to
    // the edge the sliver is the same all along, and it turns once. A box's corner and a slot's rim
    // with nothing but B-splines for faces.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const Sliver s = sliverOf(blend, 1);
        const double about =
            4 * integral([](double t) { return std::hypot(7 * std::sin(t), 5 * std::cos(t)); }, 0,
                         kPi / 2);
        const auto oval = [] { return scaled(cylinder(), Vec3(1.4, 1, 1)); };
        add("OvalRim", "E7 R1", 8, oval, {{-7, 0, 10}}, blend, 1, 350 * kPi,
            350 * kPi - about * s.area + 2 * kPi * s.moment, 4, fails);
        add(
            "OvalFoot", "E7 R1", 8, [oval] { return one(plate(), oval(), BooleanType::Union); },
            {{-7, 0, 0}}, blend, 1, 8000 + 350 * kPi,
            8000 + 350 * kPi + about * s.area + 2 * kPi * s.moment, 9,
            round ? off(-0.0649) : fails);
        for (const char* name : {"BoxThreeAtACorner", "SlotRim"}) {
            const std::string kind = round ? "Fillet" : "Chamfer";
            const auto same = std::find_if(cases.begin(), cases.end(), [&](const BlendCase& each) {
                return each.name == name + kind;
            });
            BlendCase bent = *same;
            bent.name += "OfSplines";
            bent.rows += " E7";
            bent.task = 8;
            bent.part = [flat = same->part] { return asSplines(flat()); };
            if (bent.name.starts_with("Slot")) bent.faceted = fails;
            cases.push_back(std::move(bent));
        }
    }

    // Blends on blends. A box with an upright edge rounded by 4, and its rim over that; one with a
    // top edge bevelled by 2, and the two edges that leaves; one with a top edge rounded by 6, and
    // the rim of a hole 1.5 round through it; and one with an upright edge rounded by 6 and a step
    // cut through that, whose inner edge and outer one both end on the round.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const Sliver s = sliverOf(blend, 1);
        const Vec3 corner(20, 20, 5);
        const Vec3 level(10, 20, 10);
        const auto left = [](double radius) { return sliverOf(kFillet, radius).area; };
        const double four = 4000 - 10 * left(4);
        add(
            "RimOverAFillet", "E8 R2", 9, [corner] { return with(box(), kFillet, corner, 4); },
            {level}, blend, 1, four, four - (32 + 2 * kPi) * s.area + kPi / 2 * s.moment, 10,
            fails);
        if (round) {
            const Sliver large = sliverOf(blend, 2);
            const double two = 4000 - 10 * left(2);
            add(
                "RimOverAFilletAsLarge", "E8 R2", 9,
                [corner] { return with(box(), kFillet, corner, 2); }, {level}, blend, 2, two,
                two - (36 + kPi) * large.area + kPi / 2 * large.moment, 10, fails);
        }

        const Vec3 slanted = Vec3(0, 1, 1).normalized();
        const FlatEdge above{Vec3::UnitX, 20, {Vec3::UnitZ, slanted}, Vec3::UnitX, {Vec3::UnitX}};
        const double bevelled = 4000 - 20 * sliverOf(kChamfer, 2).area;
        add(
            "BothEdgesOfAChamfer", "E8 V1", 9, [level] { return with(box(), kChamfer, level, 2); },
            {{10, 18, 10}, {10, 20, 8}}, blend, 0.5, bevelled,
            bevelled - 2 * above.removed(blend, 0.5), 9, off(0));

        const Vec3 at(10, 17, 0);
        const EdgeRoundRod rim{Wall::rod(at, Vec3::UnitZ, 1.5),
                               Wall::rod({0, 14, 4}, Vec3::UnitX, 6),
                               {1, -1},
                               4 + std::sqrt(27.0)};
        const double holed = 4000 - 20 * left(6) - overDisc(1.5, [](double, double y) {
                                 return 4 + std::sqrt(36 - (3 + y) * (3 + y));
                             });
        add(
            "HoleThroughAFillet", "E8 E6 R1", 9,
            [level, at] {
                return one(with(box(), kFillet, level, 6),
                           rodAlong("drill", at, Vec3::UnitZ, 1.5, 20), BooleanType::Subtract);
            },
            {rim.even(10, 0)}, blend, 0.4, holed,
            holed - (round ? rim.rounded(0.4) : rim.bevelled(0.4)), 9, fails);

        // How far the box goes at y, and how much of a blend 1 large is u from the wall of the step
        // at y = 17.
        const auto far = [](double y) { return 14 + std::sqrt(36 - (y - 14) * (y - 14)); };
        const auto deep = [round](double u) {
            return round ? 1 - std::sqrt(std::max(0.0, u * (2 - u))) : 1 - u;
        };
        // By u = t * t, in which the round one is smooth.
        const auto taken = [&](double side) {
            return integral([&](double t) { return deep(t * t) * far(17 + side * t * t) * 2 * t; },
                            0, 1);
        };
        const double stepped =
            4000 - 10 * left(6) -
            6 * integral([](double t) { return 6 * std::cos(t) * (14 + 6 * std::cos(t)); },
                         std::asin(0.5), kPi / 2);
        add(
            "StepThroughAFillet", "E1 V8", 9,
            [corner] {
                return one(with(box(), kFillet, corner, 6),
                           upright("step", rectangle({-1, 17}, {21, 21}), 4, 7),
                           BooleanType::Subtract);
            },
            {{10, 17, 4}, {10, 17, 10}}, blend, 1, stepped, stepped + taken(1) - taken(-1), 11,
            fails);
    }

    // The top and the foot of a box whose sides lean in, with its uprights rounded.
    for (const Blend blend : kBoth) {
        const bool round = blend == kFillet;
        const DraftedBox leaning;
        for (const bool top : {true, false}) {
            const Vec3 on(leaning.side / 2, top ? leaning.lean * leaning.height : 0.0,
                          top ? leaning.height : 0.0);
            // A chamfer has a piece of its own between two that go over into one another.
            add(
                top ? "DraftedRim" : "DraftedFoot", "E8 E6 R2", 10,
                [leaning] { return drafted(leaning); }, {on}, blend, 1, leaning.volume(),
                leaning.volume() - (round ? leaning.rounded(1, top) : leaning.bevelled(1, top)),
                round ? 18 : 26, fails);
        }
    }

    // Radii that change along an edge, evenly from 1 to 2, or up to 2 in the middle and back: what
    // is left of a square edge is as much at each place as with one ball of the size it has there,
    // so that r * r is a mean of 7 / 3, and r * r * r of 15 / 4.
    const auto changing = [&](const std::string& name, const std::string& rows,
                              const std::function<SolidPtr()>& part, const Vec3& on,
                              std::vector<model::exact::RadiusAt> radii, double before,
                              double after, std::size_t faces, Faceted faceted) {
        add(name, rows, 10, part, {on}, kFillet, 0, before, after, faces, faceted);
        cases.back().radii = std::move(radii);
    };
    const std::vector<model::exact::RadiusAt> up = {{0, 1}, {1, 2}};
    const std::vector<model::exact::RadiusAt> back = {{0, 1}, {0.5, 2}, {1, 1}};
    const Sliver each = sliverOf(kFillet, 1);
    const double square = each.area * 7 / 3;
    const double turned = each.moment * 15 / 4;
    changing("BoxEdgeChanging", "E1 V1 R3", box, {20, 10, 10}, up, 4000, 4000 - 20 * square, 7,
             off(0));
    changing("BoxEdgeUpAndDown", "E1 V1 R3", box, {20, 10, 10}, back, 4000, 4000 - 20 * square, 8,
             off(0));
    changing(
        "EllInsideChanging", "E1 V1 R3", [] { return upright("ell", polygon(ell()), 0, 10); },
        {8, 5, 5}, up, 2200, 2200 + 10 * square, 9, off(0));
    changing("RodRimChanging", "E2 R1 R3", cylinder, {-5, 0, 10}, back, 250 * kPi,
             250 * kPi - 2 * kPi * (5 * square - turned), 5, fails);
    changing(
        "HoleRimChanging", "E2 R1 R3",
        [] {
            return one(plate(), upright("drill", circle({0, 0}, 5), -6, 8), BooleanType::Subtract);
        },
        {-5, 0, 0}, back, 8000 - 125 * kPi, 8000 - 125 * kPi - 2 * kPi * (5 * square + turned), 9,
        fails);
    const auto slanted60 = std::find_if(cases.begin(), cases.end(), [](const BlendCase& each) {
        return each.name == "RodsAt60Fillet";
    });
    const Vec3 aslant(std::sin(kPi / 3), 0, std::cos(kPi / 3));
    const EdgeRoundRod between{
        Wall::rod({}, aslant, 5), Wall::rod({}, Vec3::UnitZ, 8), {1, 1}, 8 / aslant.x};
    BlendCase rods = *slanted60;
    rods.name = "RodsAt60ChangingFillet";
    rods.rows = "E6 R1 R3";
    rods.task = 10;
    rods.radii = {{0, 0.5}, {0.5, 1.5}, {1, 0.5}};  // the edge starts where the seam is, at 0
    rods.after = rods.before + between.rounded(0.5, 1.5, 0);
    rods.faces += 1;
    rods.faceted = fails;
    cases.push_back(std::move(rods));
    return cases;
}

}  // namespace detail

/// Every case. The rows of the plan's catalogue it has none for are test_ExactBlend.cpp's kToCome.
inline const std::vector<BlendCase>& catalogue() {
    static const std::vector<BlendCase> kCases = detail::allCases();
    return kCases;
}

/// A case by its name.
inline BlendCase named(const std::string& name) {
    for (const BlendCase& each : catalogue()) {
        if (each.name == name) return each;
    }
    throw std::runtime_error("no case " + name);
}

}  // namespace hz::blend_cases
