#include "Poles.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <unordered_set>
#include <utility>

#include "Assemble.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/SeamInsertion.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// An edge nearer a pole than this (radians) turns too fast about it to be laid out well.
constexpr double kNear = 0.1;

/// Poles this far from every edge (radians) are far enough.
constexpr double kClear = 0.2;

/// Two frames whose poles are as far from the edges but for this part of it are as good.
constexpr double kAsFar = 1e-6;

/// A course that climbs by no more than this part of its run is level.
constexpr double kLevel = 1e-9;

/// The axes tried, in a ball's own frame: those of a cube through its faces, edges and corners,
/// and then ones between them, so that no point is more than about a fifth of a radian from one.
std::vector<Vec3> axesToTry() {
    std::vector<Vec3> axes{{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
    const auto add = [&](double x, double y, double z) {
        for (const double sy : {1.0, -1.0}) {
            for (const double sz : {1.0, -1.0}) {
                if ((y == 0.0 && sy < 0.0) || (z == 0.0 && sz < 0.0)) continue;
                // One with no x is as good as its opposite.
                if (x == 0.0 && sy < 0.0) continue;
                axes.push_back(Vec3(x, sy * y, sz * z).normalized());
            }
        }
    };
    add(0, 1, 1);
    add(1, 0, 1);
    add(1, 1, 0);
    add(1, 1, 1);
    for (const auto& [one, two, three] : {std::array<double, 3>{0, 1, 2}, {1, 1, 2}, {1, 2, 2}}) {
        std::array<double, 3> of{one, two, three};
        do {
            add(of[0], of[1], of[2]);
        } while (std::next_permutation(of.begin(), of.end()));
    }
    return axes;
}

/// How far the line through @p axis is from the stretch between @p a and @p b, all three on the
/// ball of radius one: about the angle between them.
double farFrom(const Vec3& axis, const Vec3& a, const Vec3& b) {
    double nearest = 2.0;
    const Vec3 along = b - a;
    const double length = along.dot(along);
    for (const double way : {1.0, -1.0}) {
        const Vec3 pole = axis * way;
        const double t = length > 0.0 ? std::clamp((pole - a).dot(along) / length, 0.0, 1.0) : 0.0;
        nearest = std::min(nearest, (a + along * t - pole).length());
    }
    return nearest;
}

/// The half-edges of @p face: those of its seams, which have the face on their other side too, or
/// the others.
std::vector<topo::HalfEdge*> halfEdgesOf(const topo::Face& face, bool seams) {
    std::vector<topo::HalfEdge*> found;
    const auto look = [&](const topo::Wire* wire) {
        if (wire == nullptr) return;
        topo::HalfEdge* h = wire->halfEdge;
        do {
            if ((h->twin->face == &face) == seams) found.push_back(h);
            h = h->next;
        } while (h != wire->halfEdge);
    };
    look(face.outerLoop);
    for (const topo::Wire* wire : face.innerLoops) look(wire);
    return found;
}

std::vector<BallEdge> edgesOn(const std::vector<topo::HalfEdge*>& around) {
    std::vector<BallEdge> edges;
    edges.reserve(around.size());
    for (const topo::HalfEdge* h : around) {
        BallEdge& edge = edges.emplace_back();
        edge.parallel = isParallel(*h->pcurve, h->pcurveStart, h->pcurveEnd);
        edge.points = pointsAlong(*h->edge->exactCurve, h->edge->curveStart, h->edge->curveEnd);
    }
    return edges;
}

/// Puts @p face of @p solid on @p surface, the same ball in another frame: its seams go, the
/// half-edges @p around it get courses on that, and it is given a seam there. False where one
/// cannot be laid.
bool putOn(topo::Solid& solid, topo::Face& face, const std::vector<topo::HalfEdge*>& around,
           std::shared_ptr<const geo::Surface> surface, const math::ModelTolerance& tolerance) {
    // What goes is marked first, and then passed over: a seam's far side goes on from its near.
    const std::vector<topo::HalfEdge*> seams = halfEdgesOf(face, true);
    for (topo::HalfEdge* h : seams) h->alive = h->edge->alive = h->origin->alive = false;
    for (topo::HalfEdge* h : around) {
        topo::HalfEdge* next = h->next;
        while (!next->alive) next = next->twin->next;
        h->next = next;
        next->prev = h;
        // Its corner stays, and may have been known by a seam.
        h->origin->alive = true;
        h->origin->halfEdge = h;
    }
    face.outerLoop = nullptr;
    face.innerLoops.clear();
    std::unordered_set<const topo::HalfEdge*> seen;
    for (topo::HalfEdge* h : around) {
        if (seen.count(h) != 0) continue;
        topo::Wire* wire = solid.allocWire();
        wire->halfEdge = h;
        face.innerLoops.push_back(wire);
        for (topo::HalfEdge* k = h; seen.insert(k).second; k = k->next) {
        }
    }
    for (topo::HalfEdge* h : around) {
        const topo::Edge& edge = *h->edge;
        const bool forward = edge.halfEdge == h;
        geo::Pcurve course =
            courseOn(*surface, *edge.exactCurve, forward ? edge.curveStart : edge.curveEnd,
                     forward ? edge.curveEnd : edge.curveStart, tolerance,
                     2.0 * reachOf(tolerance, edge.tolerance));
        if (!course.problem.empty()) return false;
        h->pcurve = std::move(course.curve);
        h->pcurveStart = course.start;
        h->pcurveEnd = course.end;
        h->edge->tolerance = std::max(edge.tolerance, course.deviation);
    }
    face.exactSurface = std::move(surface);
    orderLoops(face, tolerance);
    return insertSeams(solid, face, tolerance).empty();
}

}  // namespace

bool isParallel(const geo::Curve2D& course, double from, double to) {
    if (dynamic_cast<const geo::Line2D*>(&course) == nullptr) return false;
    const math::Vec2 run = course.evaluate(to) - course.evaluate(from);
    return std::abs(run.y) <= kLevel * std::abs(run.x);
}

std::vector<Vec3> pointsAlong(const geo::Curve3& curve, double from, double to) {
    std::vector<Vec3> points;
    points.reserve(topo::kLoopSamples);
    for (int i = 0; i < topo::kLoopSamples; ++i) {
        points.push_back(curve.evaluate(from + (to - from) * i / (topo::kLoopSamples - 1)));
    }
    return points;
}

std::shared_ptr<const geo::Surface> clearOfPoles(
    const geo::Sphere& ball, const std::vector<BallEdge>& edges,
    const std::function<double(const Vec3&)>& clearance) {
    const geo::Frame& own = ball.frame();
    // The edges as seen from the ball's middle, in its own frame.
    std::vector<std::vector<Vec3>> seen;
    seen.reserve(edges.size());
    for (const BallEdge& edge : edges) {
        std::vector<Vec3>& points = seen.emplace_back();
        points.reserve(edge.points.size());
        for (const Vec3& point : edge.points) {
            const Vec3 out = (point - own.origin).normalized();
            points.emplace_back(out.dot(own.x), out.dot(own.y), out.dot(own.z));
        }
    }
    const auto placed = [&](const Vec3& v) { return own.x * v.x + own.y * v.y + own.z * v.z; };
    const auto farthest = [&](const Vec3& axis, bool parallelsToo) {
        double nearest = 2.0;
        for (const double way : {1.0, -1.0}) {
            if (!clearance) break;
            const Vec3 pole = own.origin + placed(axis) * (way * ball.radius());
            nearest = std::min(nearest, clearance(pole) / ball.radius());
        }
        for (std::size_t e = 0; e < seen.size(); ++e) {
            if (!parallelsToo && edges[e].parallel) continue;
            for (std::size_t i = 1; i < seen[e].size(); ++i) {
                nearest = std::min(nearest, farFrom(axis, seen[e][i - 1], seen[e][i]));
            }
        }
        return nearest;
    };
    if (farthest({0, 0, 1}, false) >= kNear) return nullptr;

    const std::vector<Vec3> axes = axesToTry();
    std::vector<double> far;
    far.reserve(axes.size());
    for (const Vec3& axis : axes) far.push_back(std::min(farthest(axis, true), kClear));
    const double most = *std::max_element(far.begin(), far.end());
    const auto best = static_cast<std::size_t>(
        std::find_if(far.begin(), far.end(), [&](double f) { return f >= most * (1.0 - kAsFar); }) -
        far.begin());
    const Vec3& z = axes[best];
    // The seam is to be clear of where the old poles were too, as there may be an edge there: it
    // runs along the new x, a good half a radian from the old z's (or x's, where z is as it was).
    const Vec3 hint = best == 0 ? Vec3(1, 0, 0) : Vec3(0, 0, 1);
    const Vec3 toward = (hint - z * z.dot(hint)).normalized();
    const Vec3 x = (toward * 0.8 + z.cross(toward) * 0.6).normalized();
    const Vec3 y = z.cross(x);
    geo::Frame turned;
    turned.origin = own.origin;
    turned.x = placed(x);
    turned.y = placed(y);
    turned.z = placed(z);
    return std::make_shared<geo::Sphere>(turned, ball.radius());
}

std::unique_ptr<topo::Solid> withPolesClear(const Operand& solid, const Operand& other,
                                            const math::ModelTolerance& tolerance) {
    auto copy = std::make_unique<topo::Solid>();
    append(*copy, *solid.solid);
    bool turned = false;
    const std::size_t count = copy->faces().size();
    for (std::size_t f = 0; f < count; ++f) {
        topo::Face& face = copy->faces()[f];
        const auto* ball = dynamic_cast<const geo::Sphere*>(face.exactSurface.get());
        if (ball == nullptr) continue;
        const std::vector<topo::HalfEdge*> around = halfEdgesOf(face, false);
        // How far a point is from the other solid's faces, as far as it matters: their whole
        // surfaces, near where they are.
        const double far = kClear * ball->radius();
        const auto clearance = [&](const Vec3& point) {
            const Vec3 reach(far, far, far);
            double nearest = far;
            for (const std::size_t k :
                 other.index.query(math::BoundingBox(point - reach, point + reach))) {
                const geo::Surface& surface = *other.faces[k].face->exactSurface;
                const math::Vec2 foot = surface.invert(point);
                nearest = std::min(nearest, (surface.evaluate(foot.x, foot.y) - point).length());
            }
            return nearest;
        };
        auto surface = clearOfPoles(*ball, edgesOn(around), clearance);
        if (surface == nullptr) continue;
        if (!putOn(*copy, face, around, std::move(surface), tolerance)) return nullptr;
        turned = true;
    }
    return turned ? std::move(copy) : nullptr;
}

}  // namespace hz::model::exact
