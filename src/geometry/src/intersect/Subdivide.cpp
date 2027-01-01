// Two boxes subdivided until every pair of their cells is known. See Subdivide.h.
//
// The bounds of a typed surface's cell. A surface of revolution is, along any unit direction d,
//
//     (P - origin) . d = R(v) rho(u) + h(v) dz,   rho(u) = d . (x cos u + y sin u),
//
// with dz = d . z, R the distance from the axis and h the height. rho runs over an interval whose
// ends are known (its cosine's extremes over the cell), R and h do not depend on u, and the
// expression is linear in rho: its extremes are at the interval's two ends, where a cylinder's and
// a cone's is linear in v and a sphere's and a torus's is a sinusoid in v. So a cell's extent
// along any direction is exact, and so is the angle from the normal at its middle to the farthest
// of its normals.

#include "Subdivide.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "Bounds.h"
#include "Touching.h"
#include "TouchingRule.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/BoundingBox.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
/// The pairs of cells looked at, at most, and the cells of one surface: three times and more what
/// the hardest of the tests' ordinary cases take (two wavy bicubics: 14 400 pairs, 2 400 cells of
/// each). It bounds the work.
constexpr std::size_t kMostPairs = 50000;
constexpr std::size_t kMostCells = 10000;
/// A pair of cells smaller than this many tolerances is not split.
constexpr double kLeastCell = 2.0;
/// Two cells' normals within this of one direction are nearly parallel.
constexpr double kFlat = 0.35;
/// Places of a region the surfaces coincide in that are kept, at most.
constexpr std::size_t kMostShared = 64;
/// The arc through a pair turns by its normals' cones over the sine of its surfaces' angle: below
/// this it is nearly straight.
constexpr double kStraight = 0.35;
/// A tangent this short, against the length of its cell, has no direction.
constexpr double kNoTangent = 1e-9;
/// Nor has a side of a net this short, against how far off the origin its points are.
constexpr double kNoSide = 1e-12;
/// A net of more than so many spans one way is looked at itself for how it turns.
constexpr int kManySpans = 8;
/// Two normals at an angle under this are parallel: two cells that end just short of where the
/// surfaces touch are known from that, though it is in neither.
constexpr double kParallel = 1e-6;
/// The rounding of a cell's extent, relative to its coordinates.
constexpr double kExtentRounding = 1e-14;
/// The steps that a look for the critical point of a pair counts as: it measures the separation at
/// nine places of it and more.
constexpr std::size_t kStepsOfFlat = 10;

struct Span {
    double min = std::numeric_limits<double>::infinity();
    double max = -std::numeric_limits<double>::infinity();
    void add(double x) {
        min = std::min(min, x);
        max = std::max(max, x);
    }
};

double width(const Interval& r) {
    return r.max - r.min;
}
double middle(const Interval& r) {
    return 0.5 * (r.min + r.max);
}

/// The extremes of a cos x + b sin x over @p r.
Span sinusoid(double a, double b, const Interval& r) {
    Span out;
    out.add(a * std::cos(r.min) + b * std::sin(r.min));
    out.add(a * std::cos(r.max) + b * std::sin(r.max));
    const double top = std::atan2(b, a);
    const double most = std::hypot(a, b);
    // Its top is at `top`, its bottom half a turn on, each once a turn.
    const auto passes = [&](double at) {
        return at + kTwoPi * std::ceil((r.min - at) / kTwoPi) <= r.max;
    };
    if (passes(top)) out.add(most);
    if (passes(top + kPi)) out.add(-most);
    return out;
}

/// How far the unit tangents of a net of many spans turn along u, or along v, the most of its
/// lines: a few places of it would miss how it waves between them.
double turnOf(const NurbsSurface& net, bool alongU) {
    const auto& pts = net.controlPoints();
    const std::size_t steps = alongU ? pts.size() : pts.front().size();
    const std::size_t lines = alongU ? pts.front().size() : pts.size();
    const auto at = [&](std::size_t line, std::size_t step) -> const Vec3& {
        return alongU ? pts[step][line] : pts[line][step];
    };
    // At a pole of a fitted one its points are as far apart as rounding has them, any way round.
    double farthest = 0.0;
    for (const std::vector<Vec3>& row : pts) {
        for (const Vec3& p : row) farthest = std::max(farthest, p.length());
    }
    const double none = kNoSide * farthest;
    double most = 0.0;
    for (std::size_t line = 0; line < lines; ++line) {
        Vec3 last[2];
        double sum = 0.0;
        for (std::size_t step = 0; step < steps; ++step) {
            const Vec3& p = at(line, step);
            const Vec3 ways[2] = {step + 1 < steps ? at(line, step + 1) - p : Vec3{},
                                  line + 1 < lines ? at(line + 1, step) - p : Vec3{}};
            for (int k = 0; k < 2; ++k) {
                const double length = ways[k].length();
                if (!(length > none)) continue;
                const Vec3 way = ways[k] / length;
                if (last[k].lengthSquared() > 0.0) sum += (way - last[k]).length();
                last[k] = way;
            }
        }
        most = std::max(most, sum);
    }
    return most;
}

struct Cell {
    UvBox box;
    math::BoundingBox bounds;
    DirectionCone cone;
    Spot middle;
    double size = 0.0;   ///< its diagonal
    double turnU = 0.0;  ///< how far its normals turn along u, and along v
    double turnV = 0.0;
    double longU = 0.0;  ///< its length along u, and along v
    double longV = 0.0;
    int first = -1, second = -1;  ///< its halves; -1 before it is split
    Patch patch;                  ///< a NURBS surface's
};

/// A surface's cells, split as they are asked for.
class Cells {
public:
    explicit Cells(const Side& side) : side_(side) {
        const bool nurbs = side.surface().kind() == SurfaceKind::Nurbs;
        cells_.push_back(make(
            side.box(), nurbs ? patchOf(side.surface(), side.box(), side.tolerance()) : Patch{}));
    }
    const Cell& operator[](int i) const { return cells_[static_cast<std::size_t>(i)]; }
    std::size_t count() const { return cells_.size(); }

    /// The halves of the cell @p i, split across the direction its normals turn the more in, or
    /// (@p bySize) across its longer one.
    std::pair<int, int> split(int i, bool bySize) {
        if (cells_[static_cast<std::size_t>(i)].first < 0) {
            const Cell& c = cells_[static_cast<std::size_t>(i)];
            bool alongU = bySize ? c.longU >= c.longV : c.turnU >= c.turnV;
            if (!bySize && std::max(c.turnU, c.turnV) == 0.0) alongU = c.longU >= c.longV;
            const Interval& r = alongU ? c.box.u : c.box.v;
            const double at = splitAt(c, r, alongU);
            UvBox lo = c.box;
            UvBox hi = c.box;
            (alongU ? lo.u : lo.v).max = at;
            (alongU ? hi.u : hi.v).min = at;
            std::pair<Patch, Patch> cut;
            if (side_.surface().kind() == SurfaceKind::Nurbs) cut = halves(c.patch, !alongU, at);
            const int first = static_cast<int>(cells_.size());
            cells_.push_back(make(lo, std::move(cut.first)));
            cells_.push_back(make(hi, std::move(cut.second)));
            cells_[static_cast<std::size_t>(i)].first = first;
            cells_[static_cast<std::size_t>(i)].second = first + 1;
        }
        const Cell& c = cells_[static_cast<std::size_t>(i)];
        return {c.first, c.second};
    }

    /// The cell's extent along the unit vector @p d.
    Span along(const Cell& c, const Vec3& d) const;

private:
    /// Where to split: a cone's apex first, where its normals turn round, then the middle.
    double splitAt(const Cell& c, const Interval& r, bool alongU) const {
        if (!alongU) {
            for (const Pole& p : side_.poles()) {
                const double edge = 1e-9 * width(r);
                if (!p.alongV && p.value > r.min + edge && p.value < r.max - edge) return p.value;
            }
        }
        if (!c.patch.net) return middle(r);
        const NurbsSurface& net = *c.patch.net;
        return alongU ? splitPoint(r, net.knotsU(), net.degreeU())
                      : splitPoint(r, net.knotsV(), net.degreeV());
    }
    Cell make(const UvBox& box, Patch patch) const;
    /// How far a NURBS surface's cell's tangents turn, by a few places of it. The cone comes from
    /// those of the two (Bounds.h), so what narrows it is a split across the direction they turn
    /// the more in, though its normals may not turn there at all.
    void turnAsLookedAt(Cell& c) const;
    /// The normals' cone of a typed surface's cell.
    DirectionCone coneOf(const UvBox& box, const Vec3& n) const;

    const Side& side_;
    std::vector<Cell> cells_;
};

Span Cells::along(const Cell& c, const Vec3& d) const {
    const Surface& s = side_.surface();
    Span out;
    const auto round = [&](const Frame& f, const auto& atRho) {
        const Span rho = sinusoid(d.dot(f.x), d.dot(f.y), c.box.u);
        const double dz = d.dot(f.z);
        const double base = d.dot(f.origin);
        for (const double r : {rho.min, rho.max}) {
            const Span at = atRho(r, dz);
            out.add(base + at.min);
            out.add(base + at.max);
        }
    };
    const Interval& v = c.box.v;
    switch (s.kind()) {
        case SurfaceKind::Plane:
            for (const double u : {c.box.u.min, c.box.u.max}) {
                for (const double w : {v.min, v.max}) out.add(s.evaluate(u, w).dot(d));
            }
            break;
        case SurfaceKind::Cylinder: {
            const auto& y = static_cast<const Cylinder&>(s);
            round(y.frame(), [&](double rho, double dz) {
                Span at;
                for (const double w : {v.min, v.max}) {
                    at.add(y.radius() * rho + w * y.axialScale() * dz);
                }
                return at;
            });
            break;
        }
        case SurfaceKind::Cone: {
            const auto& k = static_cast<const Cone&>(s);
            const double t = std::tan(k.halfAngle());
            round(k.frame(), [&](double rho, double dz) {
                Span at;
                for (const double w : {v.min, v.max}) {
                    const double z = w * k.axialScale();
                    at.add((k.radius() + z * t) * rho + z * dz);
                }
                return at;
            });
            break;
        }
        case SurfaceKind::Sphere: {
            const auto& b = static_cast<const Sphere&>(s);
            round(b.frame(), [&](double rho, double dz) {
                return sinusoid(b.radius() * rho, b.radius() * dz, v);
            });
            break;
        }
        case SurfaceKind::Torus: {
            const auto& t = static_cast<const Torus&>(s);
            round(t.frame(), [&](double rho, double dz) {
                Span at = sinusoid(t.minorRadius() * rho, t.minorRadius() * dz, v);
                at.min += t.majorRadius() * rho;
                at.max += t.majorRadius() * rho;
                return at;
            });
            break;
        }
        case SurfaceKind::Nurbs:
            if (c.patch.net) {
                for (const auto& row : c.patch.net->controlPoints()) {
                    for (const Vec3& p : row) out.add(p.dot(d));
                }
            }
            break;
    }
    return out;
}

DirectionCone Cells::coneOf(const UvBox& box, const Vec3& n) const {
    const Surface& s = side_.surface();
    DirectionCone c;
    c.axis = n;
    const double du = 0.5 * width(box.u);
    switch (s.kind()) {
        case SurfaceKind::Plane:
            c.halfAngle = 0.0;
            break;
        case SurfaceKind::Cylinder:
            c.halfAngle = du;
            break;
        case SurfaceKind::Cone: {
            // Its normals make one angle with the axis; the apex inside turns them round.
            const auto& k = static_cast<const Cone&>(s);
            const double t = std::tan(k.halfAngle());
            const double r0 = k.radius() + box.v.min * k.axialScale() * t;
            const double r1 = k.radius() + box.v.max * k.axialScale() * t;
            if (std::min(r0, r1) < -1e-12 * std::max(std::abs(r0), std::abs(r1)) &&
                std::max(r0, r1) > 1e-12 * std::max(std::abs(r0), std::abs(r1))) {
                c.halfAngle = kWholeSphere;
                break;
            }
            const double ca = std::cos(k.halfAngle());
            const double sa = std::sin(k.halfAngle());
            c.halfAngle =
                std::acos(std::clamp(ca * ca * std::cos(std::min(du, kPi)) + sa * sa, -1.0, 1.0));
            break;
        }
        case SurfaceKind::Sphere:
        case SurfaceKind::Torus: {
            // The normal at the angles (u, v) from that at the middle.
            const double vm = middle(box.v);
            const double cd = std::cos(std::min(du, kPi));
            double least = sinusoid(std::cos(vm) * cd, std::sin(vm), box.v).min;
            least = std::min(least, sinusoid(std::cos(vm), std::sin(vm), box.v).min);
            c.halfAngle = std::acos(std::clamp(least, -1.0, 1.0));
            break;
        }
        case SurfaceKind::Nurbs:
            break;
    }
    return c;
}

void Cells::turnAsLookedAt(Cell& c) const {
    const UvBox& box = c.box;
    const double du = width(box.u);
    const double dv = width(box.v);
    Vec3 ways[2][3][3];  // the unit tangents at 3 x 3 places of the cell, nothing for none
    const double lengths[2] = {c.longU, c.longV};
    for (int i = 0; i <= 2; ++i) {
        for (int j = 0; j <= 2; ++j) {
            const Vec2 uv{box.u.min + du * (0.5 * i), box.v.min + dv * (0.5 * j)};
            const geo::SurfacePoint d = static_cast<const NurbsSurface&>(side_.surface())
                                            .evaluateWithDerivatives(uv.x, uv.y);
            const Vec3 tangents[2] = {d.du * du, d.dv * dv};
            for (int k = 0; k < 2; ++k) {
                // At a pole there is no direction, only rounding's.
                const double len = tangents[k].length();
                if (len > kNoTangent * lengths[k]) ways[k][i][j] = tangents[k] / len;
            }
        }
    }
    const auto turn = [&](bool alongU) {
        double most = 0.0;
        for (int g = 0; g <= 2; ++g) {
            Vec3 last[2];
            double sum = 0.0;
            for (int i = 0; i <= 2; ++i) {
                for (int k = 0; k < 2; ++k) {
                    const Vec3& way = alongU ? ways[k][i][g] : ways[k][g][i];
                    if (!(way.lengthSquared() > 0.0)) continue;
                    if (last[k].lengthSquared() > 0.0) sum += (way - last[k]).length();
                    last[k] = way;
                }
            }
            most = std::max(most, sum);
        }
        return most;
    };
    c.turnU = turn(true);
    c.turnV = turn(false);
}

Cell Cells::make(const UvBox& box, Patch patch) const {
    const Surface& s = side_.surface();
    Cell c;
    c.box = box;
    c.middle = side_.at({middle(box.u), middle(box.v)});
    const double du = width(box.u);
    const double dv = width(box.v);
    if (s.kind() == SurfaceKind::Nurbs) {
        c.patch = std::move(patch);
        c.bounds = c.patch.bounds;
        c.cone.axis = c.patch.axis;
        c.cone.halfAngle = c.patch.halfAngle;
        if (c.patch.net) {
            c.longU = polygonLength(*c.patch.net, false);
            c.longV = polygonLength(*c.patch.net, true);
        }
        const NurbsSurface* net = c.patch.net.get();
        if (net != nullptr && std::max(net->controlPointCountU() - net->degreeU(),
                                       net->controlPointCountV() - net->degreeV()) > kManySpans) {
            c.turnU = turnOf(*net, true);
            c.turnV = turnOf(*net, false);
        } else {
            turnAsLookedAt(c);
        }
    } else {
        const Span x = along(c, {1.0, 0.0, 0.0});
        const Span y = along(c, {0.0, 1.0, 0.0});
        const Span z = along(c, {0.0, 0.0, 1.0});
        c.bounds.expand({x.min, y.min, z.min});
        c.bounds.expand({x.max, y.max, z.max});
        c.cone = coneOf(box, c.middle.n);
        const Spot& m = c.middle;
        // Lengths, for a sphere's and a cone's the widest circle of the cell.
        double speedU = m.d.du.length();
        for (const double v : {box.v.min, box.v.max}) {
            speedU = std::max(speedU, s.derivatives(m.uv.x, v).du.length());
        }
        c.longU = speedU * du;
        c.longV = m.d.dv.length() * dv;
        switch (s.kind()) {
            case SurfaceKind::Cylinder:
                c.turnU = du;
                break;
            case SurfaceKind::Cone:
                c.turnU = du * std::cos(static_cast<const Cone&>(s).halfAngle());
                if (c.cone.halfAngle >= kWholeSphere) c.turnV = kTwoPi;
                break;
            case SurfaceKind::Sphere:
            case SurfaceKind::Torus: {
                const Span q = sinusoid(1.0, 0.0, box.v);
                c.turnU = du * std::max(std::abs(q.min), std::abs(q.max));
                c.turnV = dv;
                break;
            }
            case SurfaceKind::Plane:
            case SurfaceKind::Nurbs:
                break;
        }
    }
    c.size = c.bounds.isValid() ? c.bounds.diagonal() : 0.0;
    return c;
}

class Subdivider {
public:
    Subdivider(const Side& a, const Side& b, Tracer& tracer, std::vector<Known>& known,
               const std::function<bool()>& partly, std::string& problem)
        : a_(a),
          b_(b),
          known_(known),
          contacts_(tracer.contacts()),
          tracer_(tracer),
          valleys_(a, b, tracer, known, found_),
          partly_(partly),
          problem_(problem),
          tol_(a.tolerance()),
          cellsA_(a),
          cellsB_(b) {}

    Found run() {
        // The larger pairs first: what the surfaces touch along is found from those, before the
        // many small ones about a place on it where they part more slowly, which it then owns.
        std::deque<std::pair<int, int>> queue{{0, 0}};
        std::size_t pairs = 0;
        while (!queue.empty()) {
            const std::pair<int, int> at = queue.front();
            queue.pop_front();
            tracer_.step();
            if (++pairs > kMostPairs || cellsA_.count() > kMostCells ||
                cellsB_.count() > kMostCells) {
                addProblem(problem_, "the surfaces take more subdivision than is allowed");
                break;
            }
            look(at.first, at.second, queue);
            if (stop_) break;
        }
        return std::move(found_);
    }

private:
    bool apart(const Cell& a, const Cell& b) const {
        if (!a.bounds.isValid() || !b.bounds.isValid()) return false;
        const Vec3& lo = a.bounds.min();
        const Vec3& hi = a.bounds.max();
        const Vec3& blo = b.bounds.min();
        const Vec3& bhi = b.bounds.max();
        const double big = std::max({std::abs(lo.x), std::abs(lo.y), std::abs(lo.z), std::abs(hi.x),
                                     std::abs(hi.y), std::abs(hi.z)});
        const double gap = tol_ + kExtentRounding * (1.0 + big);
        if (lo.x > bhi.x + gap || lo.y > bhi.y + gap || lo.z > bhi.z + gap || blo.x > hi.x + gap ||
            blo.y > hi.y + gap || blo.z > hi.z + gap) {
            return true;
        }
        for (const Cell* c : {&a, &b}) {
            if (!c->cone.convex()) continue;
            const Span sa = cellsA_.along(a, c->cone.axis);
            const Span sb = cellsB_.along(b, c->cone.axis);
            if (sa.min > sb.max + gap || sb.min > sa.max + gap) return true;
        }
        return false;
    }

    /// Whether no normal of the one is parallel to one of the other, or as good as.
    static bool transversal(const Cell& a, const Cell& b) {
        if (!a.cone.convex() || !b.cone.convex()) return false;
        const double across = a.cone.axis.cross(b.cone.axis).length();
        const double angle = std::asin(std::min(1.0, across));  // to the nearer of +-
        return angle > (a.cone.halfAngle + b.cone.halfAngle) * (1.0 + 1e-9) + kParallel;
    }

    static bool inBox(const Vec2& uv, const UvBox& box) {
        const double eu = 1e-9 * width(box.u);
        const double ev = 1e-9 * width(box.v);
        return uv.x >= box.u.min - eu && uv.x <= box.u.max + eu && uv.y >= box.v.min - ev &&
               uv.y <= box.v.max + ev;
    }

    /// Whether @p uv is in the side's box, past a seam or not.
    static bool held(const Side& s, Vec2 uv) {
        for (const Edge& e : s.edges()) {
            if (e.kind == Edge::Kind::Seam) (e.alongV ? uv.x : uv.y) = e.value;
        }
        return inBox(uv, s.box());
    }

    /// Whether an arc that turns by @p turn at most, and at @p at runs at @p rates, passes each
    /// corner line that bounds the cell once at most. Where it leaves the cell by one the branch
    /// turns away from it, and one that comes back to the cell is another.
    static bool passesOnce(const Side& side, const Cell& c, const Spot& at, const Vec2& rates,
                           double turn) {
        const double area = at.d.du.cross(at.d.dv).length();
        for (const bool alongV : {true, false}) {
            const Interval& r = alongV ? c.box.u : c.box.v;
            if (!side.bentAlong(alongV, r.min) && !side.bentAlong(alongV, r.max)) continue;
            const double line = (alongV ? at.d.dv : at.d.du).length();
            const double sine = std::abs(alongV ? rates.x : rates.y) * area / line;
            const double most = turn + (alongV ? c.turnV : c.turnU);
            if (!(std::asin(std::min(1.0, sine)) > most)) return false;
        }
        return true;
    }

    enum class Through { Yes, No, Unknown };
    /// Whether the one arc a pair without a critical point can hold passes through both cells, and
    /// where. It turns by @p bends at most, or where that is negative by the cells' cones over the
    /// sine its surfaces cross at. @p whole: whether a branch through that place takes in all of it
    /// the cells hold.
    Through arc(const Cell& a, const Cell& b, double bends, Found::Seed& seed, bool& whole) const {
        Spot sa = a.middle;
        Spot sb = b.middle;
        Vec3 p;
        if (!meetNearest(a_, b_, sa, sb, p)) return Through::Unknown;
        const Station s = stationAt(a_, b_, p, sa, sb);
        if (s.sine == 0.0) return Through::Unknown;
        // Nothing of the pair is farther from that place than this, and an arc whose surfaces'
        // normals turn by their cones' angles bends from its tangent by no more than that; where
        // the place is round a corner of a surface from the cells, by as much more as the normals
        // there are out of the cones.
        const double reach = std::max((s.p - a.middle.d.point).length() + a.size,
                                      (s.p - b.middle.d.point).length() + b.size);
        const auto beyond = [](const Side& side, const Cell& c, const Spot& at) {
            if (!side.bentBetween(c.box, at.uv)) return 0.0;
            const Vec3& axis = c.cone.axis;
            const double off = std::atan2(axis.cross(at.n).length(), axis.dot(at.n));
            return std::max(off - c.cone.halfAngle, 0.0);
        };
        const double more = (beyond(a_, a, s.a) + beyond(b_, b, s.b)) / s.sine;
        const double turn =
            more + (bends >= 0.0 ? bends : (a.cone.halfAngle + b.cone.halfAngle) / s.sine);
        const double bend = reach * turn + tol_;
        double lo = -reach;
        double hi = reach;
        double wideLo = -reach;
        double wideHi = reach;
        const auto clip = [&](double x, double rate, const Interval& r, double speed) {
            const auto cut = [&](double min, double max, double& from, double& to) {
                if (rate == 0.0) {
                    if (x < min || x > max) to = -std::numeric_limits<double>::infinity();
                    return;
                }
                const double s0 = (min - x) / rate;
                const double s1 = (max - x) / rate;
                from = std::max(from, std::min(s0, s1));
                to = std::min(to, std::max(s0, s1));
            };
            cut(r.min, r.max, lo, hi);
            if (speed > 0.0) cut(r.min - bend / speed, r.max + bend / speed, wideLo, wideHi);
        };
        for (const double rate : {s.ra.x, s.ra.y, s.rb.x, s.rb.y}) {
            if (!std::isfinite(rate)) return Through::Unknown;  // at a pole
        }
        clip(s.a.uv.x, s.ra.x, a.box.u, s.a.d.du.length());
        clip(s.a.uv.y, s.ra.y, a.box.v, s.a.d.dv.length());
        clip(s.b.uv.x, s.rb.x, b.box.u, s.b.d.du.length());
        clip(s.b.uv.y, s.rb.y, b.box.v, s.b.d.dv.length());
        if (wideHi < wideLo) return Through::No;
        const double mid = hi >= lo ? 0.5 * (lo + hi) : 0.5 * (wideLo + wideHi);
        if (mid != 0.0) {
            sa = a_.at(a_.follow(s.a, s.p + s.t * mid));
            sb = b_.at(b_.follow(s.b, s.p + s.t * mid));
            if (!meet(a_, b_, s.p + s.t * mid, s.t, sa, sb, p)) return Through::Unknown;
        }
        if (!inBox(sa.uv, a.box) || !inBox(sb.uv, b.box)) {
            // Where the arc is nearly straight there is no other near the pair, and any place of
            // it will do, in these cells or just beside them: an arc along a border of the cells is
            // not chased down it. One that leaves the boxes there does not close inside them: it
            // is found where it passes their edges.
            if (turn > kStraight) return Through::Unknown;
            if (!held(a_, sa.uv) || !held(b_, sb.uv)) return Through::No;
        }
        seed = {sa, sb};
        whole = passesOnce(a_, a, s.a, s.ra, turn) && passesOnce(b_, b, s.b, s.rb, turn);
        return Through::Yes;
    }

    /// Whether the pair lies in what a known place owns.
    bool owned(const Cell& a, const Cell& b) const {
        const Cell& c = a.size <= b.size ? a : b;
        return std::any_of(known_.begin(), known_.end(), [&](const Known& k) {
            return k.distance(c.middle.d.point) + 0.5 * c.size <= k.radius;
        });
    }

    void add(const Found::Seed& seed) {
        if (!beside(known_, seed.a.d.point)) found_.seeds.push_back(seed);
    }

    /// Whether the nearly parallel pair is known from its critical point, and what that holds is
    /// added.
    bool flat(const Cell& a, const Cell& b) {
        tracer_.step(kStepsOfFlat);
        const Critical c = contacts_.find({a.box, a.middle, a.size}, {b.box, b.middle, b.size});
        switch (c.kind) {
            case Critical::Kind::Unknown:
            case Critical::Kind::None:
                return false;
            case Critical::Kind::Apart:
                return true;
            case Critical::Kind::Same:
                found_.one.emplace_back(a.box, b.box);
                if (!found_.same || (c.shared && found_.shared.empty())) {
                    found_.same = true;
                    stop_ = partly_();
                }
                if (c.shared && found_.shared.size() < kMostShared) found_.shared.push_back(c);
                return true;
            case Critical::Kind::Clear: {
                Found::Seed seed;
                bool whole = true;
                const Through t = arc(a, b, c.turn, seed, whole);
                if (t == Through::Yes) add(seed);
                return t != Through::Unknown && whole;
            }
            case Critical::Kind::Valley:
                return valleys_.settle(c, std::min(a.size, b.size));
            case Critical::Kind::Touching:
            case Critical::Kind::Crossing: {
                const bool touching = c.kind == Critical::Kind::Touching;
                const double radius =
                    touching ? kRegion * 2.0 * std::sqrt(tol_ / c.least) : kBeside * tol_;
                // Every pair beside it finds it.
                if (std::any_of(known_.begin(), known_.end(), [&](const Known& k) {
                        return k.distance(c.p) <= std::max(tol_, 0.5 * radius);
                    })) {
                    return true;
                }
                known_.push_back({c.p, c.p, radius});
                found_.points.push_back(c);
                return true;
            }
            case Critical::Kind::Beside:
                break;
        }
        if (!c.at.empty()) {
            const double nearest = *std::min_element(c.at.begin(), c.at.end());
            found_.between.push_back({c.p, c.p, 0.5 * nearest});
        }
        for (std::size_t i = 0; i < c.out.size(); ++i) {
            const Vec3 p = c.p + c.out[i] * c.at[i];
            Found::Seed s{a_.at(a_.follow(c.a, p)), b_.at(b_.follow(c.b, p))};
            Vec3 on;
            if (!meetNearest(a_, b_, s.a, s.b, on)) return false;
            if (held(a_, s.a.uv) && held(b_, s.b.uv)) add(s);
        }
        return true;
    }

    void look(int i, int j, std::deque<std::pair<int, int>>& queue) {
        const Cell& a = cellsA_[i];
        const Cell& b = cellsB_[j];
        if (apart(a, b)) return;
        const double least = kLeastCell * tol_;
        const bool small = a.size <= least && b.size <= least;
        if (owned(a, b)) return;
        if (transversal(a, b)) {
            Found::Seed seed;
            bool whole = true;
            const Through t = arc(a, b, -1.0, seed, whole);
            if (t == Through::Yes) add(seed);
            // One that small and still not known is a corner an arc grazes.
            if ((t != Through::Unknown && whole) || small) return;
            splitLarger(i, j, a.size, b.size, true, queue);
            return;
        }
        const bool parallel = a.cone.halfAngle + b.cone.halfAngle <= kFlat;
        if (parallel && flat(a, b)) return;
        if (small) {
            const Vec3 p = a.middle.d.point;
            addProblem(problem_, "the surfaces come near touching at (" + std::to_string(p.x) +
                                     ", " + std::to_string(p.y) + ", " + std::to_string(p.z) + ")");
            return;
        }
        // Nearly parallel, the larger, across its longer side: a cylinder's sliver along its
        // generators is no piece to know a critical point by. Otherwise the cell whose normals turn
        // the more, and where neither's do, or neither is bounded, the larger.
        const double ta = a.cone.halfAngle;
        const double tb = b.cone.halfAngle;
        const bool larger = parallel || std::max(ta, tb) < 1e-9 || std::min(ta, tb) >= kWholeSphere;
        splitLarger(i, j, larger ? a.size : ta, larger ? b.size : tb, parallel, queue);
    }

    void splitLarger(int i, int j, double a, double b, bool bySize,
                     std::deque<std::pair<int, int>>& queue) {
        const double least = kLeastCell * tol_;
        const bool splitA =
            b == 0.0 || cellsB_[j].size <= least || (a >= b && cellsA_[i].size > least);
        if (splitA) {
            const std::pair<int, int> halves = cellsA_.split(i, bySize);
            queue.emplace_back(halves.second, j);
            queue.emplace_back(halves.first, j);
        } else {
            const std::pair<int, int> halves = cellsB_.split(j, bySize);
            queue.emplace_back(i, halves.second);
            queue.emplace_back(i, halves.first);
        }
    }

    const Side& a_;
    const Side& b_;
    std::vector<Known>& known_;
    const Contacts& contacts_;
    Found found_;
    const Tracer& tracer_;
    Valleys valleys_;
    const std::function<bool()>& partly_;
    bool stop_ = false;
    std::string& problem_;
    double tol_;
    Cells cellsA_, cellsB_;
};

}  // namespace

bool beside(const std::vector<Known>& known, const Vec3& p) {
    return std::any_of(known.begin(), known.end(),
                       [&](const Known& k) { return k.distance(p) <= k.radius; });
}

double Known::distance(const Vec3& x) const {
    const Vec3 run = q - p;
    const double l2 = run.lengthSquared();
    const double f = l2 > 0.0 ? std::clamp((x - p).dot(run) / l2, 0.0, 1.0) : 0.0;
    return (x - p - run * f).length();
}

Found subdivide(const Side& a, const Side& b, Tracer& tracer, std::vector<Known>& known,
                const std::function<bool()>& partly, std::string& problem) {
    return Subdivider(a, b, tracer, known, partly, problem).run();
}

}  // namespace hz::geo::intersect::detail
