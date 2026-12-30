#include "Probe.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <sstream>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/RobustPredicates.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec2;
using math::Vec3;

namespace {

/// How many times a piece of a loop is halved about a point before the point is taken to be on it.
constexpr int kMaxHalvings = 60;

/// A line that crosses a face at less than this (the sine of the angle) may be running along it.
constexpr double kGrazing = 1e-6;

/// How far @p point lies from @p edge.
double distanceTo(const topo::Edge& edge, const Vec3& point) {
    return nearestOn(*edge.exactCurve, std::min(edge.curveStart, edge.curveEnd),
                     std::max(edge.curveStart, edge.curveEnd), point)
        .distance;
}

/// Which way the ray goes from a point that turns round it are told by. Those of a whole loop are
/// the other way round along v, and as many.
enum class Ray { AlongU, AlongV };

/// The turns the straight line from @p a to @p b adds round @p p, by the ray from @p p along u:
/// +1 where it crosses it upward, -1 downward. @p on is set where @p p is on the line.
int turnsOf(const Vec2& a, const Vec2& b, const Vec2& p, bool& on) {
    const bool up = a.y <= p.y && b.y > p.y;
    const bool down = b.y <= p.y && a.y > p.y;
    if (!up && !down) {
        // Level with it, a horizontal line may still run through it.
        if (a.y == p.y && b.y == p.y && std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x)) {
            on = true;
        }
        return 0;
    }
    const int side = math::orient2d(a, b, p);
    if (side == 0) on = true;
    if (up) return side > 0 ? 1 : 0;
    return side < 0 ? -1 : 0;
}

/// The same of @p piece: of the chord between its ends where @p p is outside its box, for the
/// piece can then be drawn straight without passing over @p p; else of its halves.
int turnsOf(const UvPiece& piece, const Vec2& p, Ray ray, int halvings, bool& on) {
    if (on) return 0;
    if (!piece.box.holds(p) || piece.curve == nullptr ||
        dynamic_cast<const geo::Line2D*>(piece.curve) != nullptr) {
        if (ray == Ray::AlongU) return turnsOf(piece.a, piece.b, p, on);
        return turnsOf({piece.a.y, piece.a.x}, {piece.b.y, piece.b.x}, {p.y, p.x}, on);
    }
    const double middle = 0.5 * (piece.t0 + piece.t1);
    if (halvings == 0 || middle == piece.t0 || middle == piece.t1) {
        on = true;
        return 0;
    }
    const auto half = [&](double t0, double t1, const Vec2& a, const Vec2& b) {
        UvPiece part = piece;
        part.t0 = t0;
        part.t1 = t1;
        part.a = a;
        part.b = b;
        part.bound(UvPiece::kRoughly);
        return turnsOf(part, p, ray, halvings - 1, on);
    };
    const Vec2 at = piece.curve->evaluate(middle) + piece.shift;
    return half(piece.t0, middle, piece.a, at) + half(middle, piece.t1, at, piece.b);
}

/// Whether the line from @p from along @p direction, @p reach long, passes within @p by of @p box.
bool passes(const BoundingBox& box, double by, const Vec3& from, const Vec3& direction,
            double reach) {
    double lo = 0.0;
    double hi = reach;
    const auto slab = [&](double p, double d, double low, double high) {
        if (d == 0.0) return p >= low - by && p <= high + by;
        const double a = (low - by - p) / d;
        const double b = (high + by - p) / d;
        lo = std::max(lo, std::min(a, b));
        hi = std::min(hi, std::max(a, b));
        return lo <= hi;
    };
    return slab(from.x, direction.x, box.min().x, box.max().x) &&
           slab(from.y, direction.y, box.min().y, box.max().y) &&
           slab(from.z, direction.z, box.min().z, box.max().z);
}

/// Where a line goes through a face, and whether it leaves the solid there, by how that faces.
struct Passage {
    double t = 0.0;
    bool leaves = false;
};

/// What one line said.
struct Cast {
    bool clear = false;  ///< it met nothing doubtful
    std::vector<Passage> passages;
    std::string problem;  ///< what the intersection library could not do

    /// How often it leaves the solid, less how often it enters.
    int leaves() const {
        int all = 0;
        for (const Passage& at : passages) all += at.leaves ? 1 : -1;
        return all;
    }
};

Cast castLine(const Operand& operand, const Vec3& point, const Vec3& direction, double reach,
              const math::ModelTolerance& tolerance) {
    Cast cast;
    const geo::LineCurve line(point, direction);
    for (const FaceDomain& face : operand.faces) {
        if (!passes(face.bounds, tolerance.linear, point, direction, reach)) continue;
        const geo::Surface& surface = *face.face->exactSurface;
        const auto met = geo::intersect::intersect(line, {0.0, reach}, face.face->exactSurface,
                                                   face.box, tolerance);
        if (!met.problem.empty()) {
            cast.problem = "face " + nameOf(*face.face) + ": " + met.problem;
            return cast;
        }
        if (!met.overlaps.empty()) return cast;
        for (const auto& at : met.points) {
            const Where where = pointInFace(face, at.uv, tolerance.linear);
            if (where == Where::Outside) continue;
            if (where == Where::On || at.contact != geo::intersect::Contact::Crossing) return cast;
            const double across = surface.normal(at.uv.x, at.uv.y).dot(direction);
            if (std::abs(across) < kGrazing) return cast;
            cast.passages.push_back({at.t, (across > 0.0) != face.face->reversed});
        }
    }
    cast.clear = true;
    return cast;
}

/// The face @p point is on: one it is inside of, or else the first it is at the edge of; null
/// where it is on none.
const topo::Face* faceAt(const Operand& operand, const Vec3& point,
                         const math::ModelTolerance& tolerance) {
    const topo::Face* atEdge = nullptr;
    BoundingBox here;
    here.expand(point);
    std::vector<std::size_t> near = operand.index.query(grown(here, tolerance.linear));
    std::sort(near.begin(), near.end());
    for (const std::size_t i : near) {
        const FaceDomain& face = operand.faces[i];
        for (const FaceSide& side : face.sides) {
            const double own = tolerance.effective(side.edge->tolerance);
            if (atEdge == nullptr && grown(side.bounds, own).contains(point) &&
                distanceTo(*side.edge, point) <= own) {
                atEdge = face.face;
            }
        }
        const geo::Surface& surface = *face.face->exactSurface;
        const Vec2 uv = surface.invert(point);
        if (!((surface.evaluate(uv.x, uv.y) - point).length() <= tolerance.linear)) continue;
        const Where where = pointInFace(face, uv, tolerance.linear);
        if (where == Where::Inside) return face.face;
        if (where == Where::On && atEdge == nullptr) atEdge = face.face;
    }
    return atEdge;
}

}  // namespace

Where pointInFace(const FaceDomain& face, const Vec2& uv, double tolerance) {
    const geo::Surface& surface = *face.face->exactSurface;
    const Vec3 point = surface.evaluate(uv.x, uv.y);
    const auto isOn = [&](const FaceSide& side) {
        const double own = std::max(tolerance, side.edge->tolerance);
        if (!grown(side.bounds, own).contains(point)) return false;
        if (distanceTo(*side.edge, point) <= own) return true;
        const topo::HalfEdge* one = side.edge->halfEdge;
        if (one == nullptr) return false;
        for (const topo::HalfEdge* h : {one, static_cast<const topo::HalfEdge*>(one->twin)}) {
            if (h == nullptr || h->origin == nullptr) continue;
            if ((h->origin->point - point).length() <= std::max(tolerance, h->origin->tolerance)) {
                return true;
            }
        }
        return false;
    };
    const SideIndex* index = face.index.get();
    if (index == nullptr) {
        if (std::any_of(face.sides.begin(), face.sides.end(), isOn)) return Where::On;
    } else {
        BoundingBox here;
        here.expand(point);
        const std::vector<std::size_t> near = index->sides.query(grown(here, tolerance));
        if (std::any_of(near.begin(), near.end(),
                        [&](std::size_t k) { return isOn(face.sides[k]); })) {
            return Where::On;
        }
    }
    const Vec2 p(intoWindow(uv.x, face.box.u.min, topo::uPeriod(surface)),
                 intoWindow(uv.y, face.box.v.min, topo::vPeriod(surface)));
    int turns = 0;
    bool on = false;
    if (index == nullptr) {
        for (const UvPiece& piece : face.pieces) turns += turnsAround(piece, p, on);
    } else {
        // What the ray along u may cross reaches to the point's v, and along v to its u: whichever
        // is the fewer, which for the teeth of a comb is by far the one along them.
        const Ray ray = index->alongU.looksIn(p.x, p.x) < index->alongV.looksIn(p.y, p.y)
                            ? Ray::AlongV
                            : Ray::AlongU;
        const auto add = [&](std::size_t k) {
            turns += turnsOf(face.pieces[k], p, ray, kMaxHalvings, on);
            return on;
        };
        ray == Ray::AlongV ? index->alongU.anyIn(p.x, p.x, add)
                           : index->alongV.anyIn(p.y, p.y, add);
    }
    if (on) return Where::On;
    return turns != 0 ? Where::Inside : Where::Outside;
}

std::vector<Vec3> placesIn(const FaceDomain& face, const math::ModelTolerance& tolerance) {
    constexpr int kAcross = 5;
    std::vector<Vec3> places;
    for (int i = 0; i < kAcross; ++i) {
        for (int j = 0; j < kAcross; ++j) {
            const Vec2 uv(face.box.u.min + (face.box.u.max - face.box.u.min) * (i + 0.5) / kAcross,
                          face.box.v.min + (face.box.v.max - face.box.v.min) * (j + 0.5) / kAcross);
            if (pointInFace(face, uv, tolerance.linear) != Where::Inside) continue;
            places.push_back(face.face->exactSurface->evaluate(uv.x, uv.y));
        }
    }
    return places;
}

int turnsAround(const UvPiece& piece, const Vec2& p, bool& on) {
    return turnsOf(piece, p, Ray::AlongU, kMaxHalvings, on);
}

const std::array<Vec3, 16>& probeDirections() {
    // Spread over a half-space, none along an axis, a diagonal or a simple angle; made unit by one
    // square root each, which every platform rounds alike.
    static const std::array<Vec3, 16> directions = [] {
        std::array<Vec3, 16> made = {
            Vec3(523, 317, 791),   Vec3(-611, 283, 739),  Vec3(197, -683, 701),
            Vec3(-149, -521, 839), Vec3(883, 443, 157),   Vec3(-907, 397, 139),
            Vec3(431, 887, 167),   Vec3(-389, 911, 131),  Vec3(853, -127, 503),
            Vec3(-821, -211, 529), Vec3(113, 829, 547),   Vec3(-71, 349, 937),
            Vec3(673, -727, 137),  Vec3(-647, -751, 127), Vec3(293, -109, 953),
            Vec3(79, -941, 331),
        };
        for (Vec3& d : made) d = d * (1.0 / std::sqrt(d.dot(d)));
        return made;
    }();
    return directions;
}

Probed pointInSolid(const Operand& operand, const Vec3& point,
                    const math::ModelTolerance& tolerance) {
    Probed probed;
    try {
        if (!isFinite(point)) {
            probed.problem = "the point is not finite";
            return probed;
        }
        if (!grown(operand.bounds, 2.0 * tolerance.linear).contains(point)) return probed;
        if (const topo::Face* on = faceAt(operand, point, tolerance)) {
            probed.where = Where::On;
            probed.on = on;
            return probed;
        }
        // Past the far side of the solid from anywhere inside its box.
        const double reach = 1.25 * operand.bounds.diagonal() + 16.0 * tolerance.linear;
        for (const Vec3& direction : probeDirections()) {
            ++probed.lines;
            Cast cast = castLine(operand, point, direction, reach, tolerance);
            if (!cast.problem.empty()) probed.problem = std::move(cast.problem);
            if (!cast.clear) continue;
            if (cast.leaves() < 0) {
                probed.facesIn = true;
                continue;
            }
            probed.problem.clear();
            probed.facesIn = false;
            probed.where = cast.leaves() > 0 ? Where::Inside : Where::Outside;
            return probed;
        }
        std::ostringstream why;
        why << "it could not be told whether " << placeOf(point) << " is inside: "
            << (probed.facesIn ? "the solid's faces face into it"
                               : "every line from it meets an edge");
        if (!probed.problem.empty()) why << " (" << probed.problem << ")";
        probed.problem = why.str();
    } catch (const std::exception& e) {
        probed.problem = std::string("it could not be told whether a point is inside: ") + e.what();
    }
    return probed;
}

std::vector<Operand> shellsOf(Operand whole) {
    std::unordered_map<const topo::Shell*, std::size_t> placeOf;
    for (const topo::Shell& shell : whole.solid->shells()) placeOf.emplace(&shell, placeOf.size());
    std::vector<Operand> shells(placeOf.size());
    for (FaceDomain& face : whole.faces) {
        const auto place = placeOf.find(face.face->shell);
        if (place == placeOf.end()) continue;
        Operand& shell = shells[place->second];
        shell.bounds.expand(face.bounds);
        shell.faces.push_back(std::move(face));
    }
    for (Operand& shell : shells) {
        shell.solid = whole.solid;
        std::vector<std::pair<std::size_t, math::BoundingBox>> entries;
        entries.reserve(shell.faces.size());
        for (const FaceDomain& face : shell.faces) {
            entries.emplace_back(entries.size(), face.bounds);
        }
        shell.index.load(std::move(entries));
    }
    return shells;
}

std::optional<bool> isInside(const Operand& shell, const Operand& other,
                             const math::ModelTolerance& tolerance) {
    if (!shell.bounds.intersects(other.bounds)) return false;
    for (const FaceDomain& face : shell.faces) {
        for (const math::Vec3& p : placesIn(face, tolerance)) {
            const Probed probed = pointInSolid(other, p, tolerance);
            // Which way the other faces is not known yet either.
            if (probed.facesIn) return true;
            if (!probed.problem.empty() || probed.where == Where::On) continue;
            return probed.where == Where::Inside;
        }
    }
    return std::nullopt;
}

std::optional<bool> facesOut(const Operand& shell, const math::ModelTolerance& tolerance) {
    constexpr int kMostLines = 12;
    int lines = 0;
    const double reach = 1.25 * shell.bounds.diagonal() + 16.0 * tolerance.linear;
    for (const FaceDomain& face : shell.faces) {
        const geo::Surface& surface = *face.face->exactSurface;
        for (const Vec3& p : placesIn(face, tolerance)) {
            if (++lines > kMostLines) return std::nullopt;
            // The way most square to the face, so that it goes well through it.
            const Vec2 uv = surface.invert(p);
            const Vec3 normal = surface.normal(uv.x, uv.y);
            const auto& ways = probeDirections();
            const Vec3& way = *std::max_element(
                ways.begin(), ways.end(), [&normal](const Vec3& a, const Vec3& b) {
                    return std::abs(a.dot(normal)) < std::abs(b.dot(normal));
                });
            Cast cast = castLine(shell, p - way * reach, way, 2.0 * reach, tolerance);
            if (!cast.clear || cast.passages.empty() || cast.passages.size() % 2 != 0) continue;
            std::sort(cast.passages.begin(), cast.passages.end(),
                      [](const Passage& a, const Passage& b) { return a.t < b.t; });
            const bool out = !cast.passages.front().leaves;
            bool byTurns = true;
            for (std::size_t i = 1; i < cast.passages.size() && byTurns; ++i) {
                const Passage& last = cast.passages[i - 1];
                byTurns = cast.passages[i].leaves != last.leaves &&
                          cast.passages[i].t - last.t > tolerance.linear;
            }
            if (byTurns) return out;
        }
    }
    return std::nullopt;
}

}  // namespace hz::model::exact
