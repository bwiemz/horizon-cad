#include "horizon/modeling/TrimmedFaceMesher.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <numeric>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "MeshEdgeSampler.h"
#include "horizon/geometry/Triangulate2D.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/LoopUnwrap.h"
namespace hz::model {

namespace {

using detail::angleBetween;
using detail::distanceToSegment;
using detail::EdgeSamples;
using detail::Halving;
using detail::inPoleDisc;
using detail::Join;
using detail::Plan;
using detail::Pole;
using detail::Segment;
using detail::Spacing;
using math::Vec2;
using math::Vec3;
using topo::Face;
using topo::HalfEdge;

// Rounds of refinement. A front of splits can move one cell a round, all the way round a face (each
// split leaves a side too long in the next cell); a round costs what it changes.
constexpr int kRefineRounds = 1024;
constexpr double kKeepAway = 0.5;    // grid points nearer the boundary (in spacings) go
constexpr int kWaitRounds = 8;       // and rounds more once one is to be halved, for the others
constexpr int kMostAtOnce = 3;       // times a boundary segment is halved in one of these:
constexpr int kBoundaryRounds = 32;  // rounds of halving edges that faces ask to have halved
constexpr std::uint32_t kUnused = std::numeric_limits<std::uint32_t>::max();
constexpr int kFits = -1;     // a triangle that needs no point
constexpr int kCentroid = 3;  // one that needs its centroid; 0 to 2 name an edge to split
constexpr int kNoPole = -1;   // a boundary point that is not on a pole
/// How far a side's middle may be from what (u, v) has at it, of the side's length, to count as
/// near the surface by what is under it: no side reaches over to another part of the surface.
constexpr double kSlides = 0.5;
/// A triangle no higher than this many times the model's resolution faces no way that says
/// anything: corners on an edge are that edge's points, off the surface by up to its tolerance.
constexpr double kThin = 10.0;
/// Nor does how far one turns from the next, where it is no higher than this much of what a chord
/// may sag on its face (Spacing::sag).
constexpr double kNeedle = 1.0 / 4.0;
/// Nor where it is no higher than this many times what a corner of it stands off the face.
constexpr double kOffHigh = 8.0;
/// The surface hardly turns along a triangle's side where it turns less than this much of what it
/// does along another of the three: splitting that side leaves the triangle's turn as it was.
constexpr double kHardlyTurns = 1.0 / 4.0;
/// Rounds of moving boundary points where the boundary's segments cross (untangle); how far they
/// may move at any tolerance, and by how much they then clear one another, both in the model's
/// resolution.
constexpr int kUntangleRounds = 64;
constexpr double kStray = 8.0;
constexpr double kHair = 1e-3;
/// Steps of finding the point of a segment's curve nearest another, each leaving two thirds of
/// what is looked at; and of going from one curve to the other for where they are nearest.
constexpr int kNarrowings = 48;
constexpr int kNearings = 4;

std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b) {
    return (static_cast<std::uint64_t>(std::min(a, b)) << 32) | std::max(a, b);
}

using TriangleKey = std::array<std::uint32_t, 3>;

/// Whether the triangle whose sides' cross product is @p n is no higher than @p height.
bool isThin(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& n, double height) {
    const double longest =
        std::max({(b - a).lengthSquared(), (c - b).lengthSquared(), (a - c).lengthSquared()});
    return n.lengthSquared() <= height * height * longest;
}

/// The distance from @p p to the triangle abc. Written with cross products: the usual
/// barycentric form multiplies dot products together, and on a long thin triangle (a sliver
/// face's) that loses most of the precision.
double distanceToTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 n = (b - a).cross(c - a);
    const double ln = n.length();
    if (ln > 0.0 && (b - a).cross(p - a).dot(n) >= 0.0 && (c - b).cross(p - b).dot(n) >= 0.0 &&
        (a - c).cross(p - c).dot(n) >= 0.0) {
        return std::fabs((p - a).dot(n)) / ln;
    }
    return std::min(
        {distanceToSegment(p, a, b), distanceToSegment(p, b, c), distanceToSegment(p, c, a)});
}

/// A face's loops (outer first) in unwrapped (u, v), with each sample's position and the edge
/// segment from it to the next sample. Where a loop runs along a pole or an apex (a stretch of its
/// (u, v) along which the surface is one point), the stretch's points are in it too, each at the
/// vertex there, and the segment from each to the next has no edge.
struct Boundary {
    std::vector<std::vector<Vec2>> uv;
    std::vector<std::vector<Vec3>> xyz;
    std::vector<std::vector<Segment>> segment;
    /// Each sample's pole, by its index in poles; kNoPole for a sample on none. A stretch's points
    /// are the half-edge's end before it, its points between, and the next half-edge's start.
    std::vector<std::vector<int>> pole;
    std::vector<Pole> poles;  // each stretch's point and disc
};

/// Meshes the faces of a solid from its edges' samples.
class FaceMesher {
public:
    FaceMesher(const MeshOptions& options, const detail::EdgeSampler& edges)
        : opt_(options), edges_(edges) {}

    /// @p f meshed, or why not. With @p halve not empty, the face needs those boundary
    /// segments halved first and its mesh is to be made again.
    FaceMesh meshFace(const Face& f, std::vector<Halving>& halve) const {
        FaceMesh out;
        out.face = &f;
        if (!f.exactSurface) {
            out.problem = "the face has no exact surface";
            return out;
        }
        Boundary b;
        out.problem = boundaryOf(f, edges_.plan(&f), b);
        if (out.problem.empty()) out.problem = triangulate(f, b, out, halve);
        if (!out.problem.empty()) out = FaceMesh{&f, {}, {}, {}, out.problem};
        return out;
    }

private:
    /// The way a loop runs from @p end, where a half-edge's pcurve ends in (u, v), to @p start,
    /// where the next one's begins: into @p stretch, the points of a pole between them (end first,
    /// a grid step or less apart), or nothing where they meet within @p allowance (the join's, a
    /// distance on the surface: pcurves that end a rounding apart). A pole is a stretch along
    /// which @p s stays within @p near of @p vertex, the point both half-edges reach; one along
    /// which it does not is a jump no mesh can follow, and why is returned. A face with no plan
    /// has no pole: triangulate says why.
    std::string poleStretch(const geo::Surface& s, const Plan* plan, const Vec2& end,
                            const Vec2& start, const Vec3& vertex, double allowance, double near,
                            std::vector<Vec2>& stretch) const {
        stretch.clear();
        if (plan == nullptr) return {};
        const Spacing& sp = plan->spacing;
        const Join join = detail::joinOf(s, sp, end, start, vertex, allowance, near);
        if (join == Join::Meets) return {};
        if (join == Join::Jumps) {
            return "a loop of the face jumps in (u, v) between two of its edges along a "
                   "stretch where its surface does not come to a point";
        }
        const Vec2 d = start - end;
        // A point a grid step along it, or the stretch alone where the grid has no step that way
        // (a degenerate patch that is flat along its collapsed side). Each point makes two
        // triangles: one fanned to the pole, one that vanishes there.
        double alongU = sp.du;
        double alongV = sp.dv;
        if (!sp.rowSteps.empty()) {  // as the row beside it has them
            const bool first =
                sp.lined(sp.byColumns ? end.x : end.y) < 0.5 * static_cast<double>(sp.lines.size());
            (sp.byColumns ? alongV : alongU) = first ? sp.rowSteps.front() : sp.rowSteps.back();
        }
        const double steps =
            std::ceil(std::max(std::isfinite(alongU) ? std::fabs(d.x) / alongU : 0.0,
                               std::isfinite(alongV) ? std::fabs(d.y) / alongV : 0.0));
        const double n = std::max(1.0, steps);
        if (!(2.0 * n <= static_cast<double>(opt_.maxTrianglesPerFace))) {
            return "the face's pole needs more triangles than the cap of " +
                   std::to_string(opt_.maxTrianglesPerFace);
        }
        const auto count = static_cast<std::size_t>(n);
        stretch.reserve(count);
        for (std::size_t k = 0; k < count; ++k) {
            stretch.push_back(end + d * (static_cast<double>(k) / n));
        }
        return {};
    }

    /// The face's loops in (u, v), unwrapped and aligned as the validator does it, each sample
    /// at its pcurve parameter, and each stretch where a loop runs along a pole (poleStretch, by
    /// @p plan's grid steps) laid out along it; empty, or why the face cannot be laid out.
    std::string boundaryOf(const Face& f, const Plan* plan, Boundary& b) const {
        const geo::Surface& s = *f.exactSurface;
        const double pu = topo::uPeriod(s);
        const double pv = topo::vPeriod(s);
        std::vector<const topo::Wire*> wires{f.outerLoop};
        wires.insert(wires.end(), f.innerLoops.begin(), f.innerLoops.end());
        topo::LoopPolygon outer;
        for (std::size_t w = 0; w < wires.size(); ++w) {
            std::vector<const HalfEdge*> ring;
            if (!wires[w] || !topo::loopHalfEdges(f, *wires[w], ring)) {
                return "a loop of the face does not close";
            }
            std::vector<double> allowances;
            for (const HalfEdge* h : ring) {
                const EdgeSamples* es = edges_.samples(h->edge);
                if (es == nullptr) return "a half-edge of the face has no edge";
                if (!es->problem.empty()) return es->problem;
                if (!h->pcurve) return "a half-edge of the face has no pcurve";
                if (edges_.parameters(h) == nullptr)
                    return "a half-edge of the face was not sampled";
                allowances.push_back(topo::joinAllowance(*h, edges_.tolerance()));
            }
            topo::LoopPolygon poly;
            if (!topo::unwrapLoop(ring, topo::kLoopSamples, s, pu, pv, allowances, poly,
                                  topo::loopSense(f, w == 0))) {
                return "a loop of the face closes only after winding round the surface";
            }
            if (w == 0) {
                outer = poly;
            } else {
                topo::alignLoop(poly, outer, pu, pv);
            }
            std::vector<Vec2> uv;
            std::vector<Vec3> xyz;
            std::vector<Segment> segment;
            std::vector<int> pole;
            constexpr auto kPer = static_cast<std::size_t>(topo::kLoopSamples - 1);
            const auto shiftOf = [&poly](std::size_t k) { return poly[k * kPer].shift; };
            int arriving = kNoPole;  // the pole the next half-edge starts on
            for (std::size_t k = 0; k < ring.size(); ++k) {
                const HalfEdge* h = ring[k];
                const std::vector<Vec3>& pts = edges_.samples(h->edge)->points;
                const std::vector<double>& ps = *edges_.parameters(h);
                const std::size_t n = pts.size() - 1;
                const bool forward = h == h->edge->halfEdge;
                for (std::size_t j = 0; j < n; ++j) {  // the last is the next one's first
                    uv.push_back(h->pcurve->evaluate(ps[j]) + shiftOf(k));
                    xyz.push_back(pts[forward ? j : n - j]);
                    segment.emplace_back(h->edge, forward ? j : n - 1 - j);
                    pole.push_back(j == 0 ? arriving : kNoPole);
                }
                // Where this half-edge's end and the next one's start part in (u, v), a pole: both
                // as the unwrapped loop has them, as planFace judges them.
                const std::size_t k1 = (k + 1) % ring.size();
                const HalfEdge* next = ring[k1];
                const Vec3& vertex = pts[forward ? n : 0];
                std::vector<Vec2> stretch;
                const double near = std::max(allowances[k], opt_.chordTolerance);
                std::string problem =
                    poleStretch(s, plan, poly[k * kPer + kPer - 1].b, poly[k1 * kPer].a, vertex,
                                allowances[k], near, stretch);
                if (!problem.empty()) return problem;
                arriving = kNoPole;
                if (stretch.empty()) continue;
                // The pole is one vertex of the mesh: both half-edges must reach the same point.
                const std::vector<Vec3>& nextPts = edges_.samples(next->edge)->points;
                const Vec3& nextStart =
                    next == next->edge->halfEdge ? nextPts.front() : nextPts.back();
                if (nextStart.x != vertex.x || nextStart.y != vertex.y || nextStart.z != vertex.z) {
                    return "a loop of the face reaches a pole at two different points";
                }
                const int id = static_cast<int>(b.poles.size());
                for (const Vec2& p : stretch) {
                    uv.push_back(p);
                    xyz.push_back(vertex);
                    segment.emplace_back(nullptr, 0);
                    pole.push_back(id);
                }
                if (k1 == 0) {
                    pole.front() = id;  // the loop closes on the pole
                } else {
                    arriving = id;
                }
                b.poles.push_back({vertex, near});
            }
            b.uv.push_back(std::move(uv));
            b.xyz.push_back(std::move(xyz));
            b.segment.push_back(std::move(segment));
            b.pole.push_back(std::move(pole));
        }
        joinTouching(s, b);
        return {};
    }

    /// Where two loops touch, or one comes to a corner it has been at, each comes to the one point
    /// by curves of its own, a hair apart in (u, v): makes them one place there, the first's, which
    /// the triangulation then takes for one point.
    void joinTouching(const geo::Surface& s, Boundary& b) const {
        const auto hashOf = [](const Vec3& p) {
            std::size_t h = 0;
            for (const double c : {p.x, p.y, p.z}) {
                h = h * 1000003U + std::hash<double>{}(c + 0.0);  // -0.0 is 0.0
            }
            return h;
        };
        const double pu = topo::uPeriod(s);
        const double pv = topo::vPeriod(s);
        std::unordered_multimap<std::size_t, std::pair<std::size_t, std::size_t>> corners;
        for (std::size_t l = 0; l < b.uv.size(); ++l) {
            for (std::size_t i = 0; i < b.uv[l].size(); ++i) {
                // An edge's end: another edge's segment, or a closed one's first again.
                const Segment& here = b.segment[l][i];
                const Segment& before = b.segment[l][(i + b.uv[l].size() - 1) % b.uv[l].size()];
                const auto step = here.second > before.second ? here.second - before.second
                                                              : before.second - here.second;
                if (b.pole[l][i] != kNoPole || (here.first == before.first && step == 1)) continue;
                const Vec3& p = b.xyz[l][i];
                const std::size_t h = hashOf(p);
                const auto [from, to] = corners.equal_range(h);
                for (auto at = from; at != to; ++at) {
                    const auto [other, j] = at->second;
                    const Vec3& q = b.xyz[other][j];
                    if (p.x != q.x || p.y != q.y || p.z != q.z) continue;
                    // Not a seam's other side, a period away: nor one of a hole so narrow that
                    // what is between is within the tolerance too.
                    const Vec2 apart = b.uv[l][i] - b.uv[other][j];
                    if ((pu > 0.0 && std::fabs(apart.x) > 0.25 * pu) ||
                        (pv > 0.0 && std::fabs(apart.y) > 0.25 * pv)) {
                        continue;
                    }
                    const Vec2 between = (b.uv[l][i] + b.uv[other][j]) * 0.5;
                    if ((s.evaluate(between.x, between.y) - p).length() > opt_.chordTolerance) {
                        continue;
                    }
                    b.uv[l][i] = b.uv[other][j];
                    break;
                }
                corners.emplace(h, std::pair(l, i));
            }
        }
    }

    /// Interior points (in w) on a grid of the spacing over [lo, hi], without those within
    /// kKeepAway spacings of a boundary segment, which would make slivers along it. A ball's or a
    /// torus's rows each take their own u step (Spacing::rowSteps); a cone's are staggered
    /// (Spacing::staggered).
    std::string gridPoints(const Spacing& sp, const Vec2& lo, const Vec2& hi,
                           const std::vector<std::vector<Vec2>>& loopsW,
                           std::vector<Vec2>& out) const {
        if (sp.byColumns) {  // rows, with u and v changed about
            Spacing turned = sp;
            turned.byColumns = false;
            std::swap(turned.su, turned.sv);
            std::swap(turned.du, turned.dv);
            std::vector<std::vector<Vec2>> loops = loopsW;
            for (std::vector<Vec2>& loop : loops) {
                for (Vec2& p : loop) std::swap(p.x, p.y);
            }
            std::string problem = gridPoints(turned, {lo.y, lo.x}, {hi.y, hi.x}, loops, out);
            for (Vec2& p : out) std::swap(p.x, p.y);
            return problem;
        }
        const double nu = std::ceil((hi.x - lo.x) / sp.du);
        const bool graded = !sp.lines.empty();
        const double nv =
            graded ? static_cast<double>(sp.lines.size() - 1) : std::ceil((hi.y - lo.y) / sp.dv);
        // Checked before any count is cast or stored: a box that is not a number, and a step of 0
        // (a tolerance too fine for doubles) or a huge count, fail here and say why.
        if (std::isnan(nu) || std::isnan(nv)) return "the face's grid spacing is not a number";
        if (!(nu > 1.0) || !(nv > 1.0)) return {};
        const double cap = 0.5 * static_cast<double>(opt_.maxTrianglesPerFace);
        if (!(nu - 1.0 <= cap) || !((sp.staggered ? nv : nv - 1.0) <= cap)) {
            return "the face's grid alone needs more triangles than the cap";
        }
        // Row j is at rowAt(j + rowFirst) in w, stepW from the next; its point i at u = lo.x +
        // step (i + first), for i below count.
        const double stepV = (hi.y - lo.y) / nv;
        const double stepW = stepV * sp.sv;  // where they are equally apart
        const auto rowAt = [&](double j) {
            return graded ? sp.lineW[static_cast<std::size_t>(j)] : lo.y * sp.sv + stepW * j;
        };
        const double rowFirst = sp.staggered ? 0.5 : 1.0;
        const auto cv = static_cast<std::size_t>(sp.staggered ? nv : nv - 1.0);
        struct Row {
            double step;
            double first;
            std::size_t count;
        };
        std::vector<Row> rows;
        rows.reserve(cv);
        double points = 0.0;
        for (std::size_t j = 0; j < cv; ++j) {
            const double n = j < sp.rowSteps.size()
                                 ? std::clamp(std::ceil((hi.x - lo.x) / sp.rowSteps[j]), 1.0, nu)
                                 : nu;
            const bool shifted = sp.staggered && (j % 2 == 1) != sp.shiftFirst;
            rows.push_back({(hi.x - lo.x) / n, shifted ? 0.5 : 1.0,
                            static_cast<std::size_t>(shifted ? n : n - 1.0)});
            points += static_cast<double>(rows.back().count);
        }
        if (!(points <= cap)) return "the face's grid alone needs more triangles than the cap";
        const auto pointAt = [&](std::size_t i, std::size_t j) {
            const Row& r = rows[j];
            return Vec2{(lo.x + r.step * (static_cast<double>(i) + r.first)) * sp.su,
                        rowAt(static_cast<double>(j) + rowFirst)};
        };
        // A staggered row's ends are half a step from the face's side by design.
        const double keepAway = sp.staggered ? 0.5 * kKeepAway : kKeepAway;
        std::vector<std::vector<bool>> keep(cv);
        std::vector<double> away(cv);  // how far each row's points keep, and the furthest
        double widest = 0.0;
        for (std::size_t j = 0; j < cv; ++j) {
            keep[j].assign(rows[j].count, true);
            const double apart =
                graded ? std::min(sp.lineW[j + 1] - sp.lineW[j], sp.lineW[j + 2] - sp.lineW[j + 1])
                       : stepW;
            away[j] = keepAway * std::min(rows[j].step * sp.su, apart);
            widest = std::max(widest, away[j]);
        }
        // The grid indices whose lines lie within [x0, x1] (in w) or a line beyond, clamped,
        // before any cast: ends that are NaN or infinite (a loop that is not finite) included.
        const auto lines = [](double x0, double x1, double from, double step, std::size_t count) {
            const double floorAt = std::floor((x0 - from) / step) - 2.0;
            const double ceilAt = std::ceil((x1 - from) / step);
            const double first = floorAt >= 0.0 ? floorAt : 0.0;
            const double top = static_cast<double>(count) - 1.0;
            const double last = ceilAt <= top ? ceilAt : top;
            if (!(first <= last)) return std::pair<std::size_t, std::size_t>{0, 0};
            return std::pair<std::size_t, std::size_t>{static_cast<std::size_t>(first),
                                                       static_cast<std::size_t>(last) + 1};
        };
        const auto rowsWithin = [&](double y0, double y1) {
            if (!graded) return lines(y0, y1, rowAt(rowFirst - 1.0), stepW, cv);
            // The first and the last line are the box's ends, and no rows.
            const auto begin = sp.lineW.begin() + 1;
            const auto end = sp.lineW.end() - 1;
            const auto first = std::lower_bound(begin, end, y0);
            return std::pair<std::size_t, std::size_t>{
                static_cast<std::size_t>(first - begin),
                static_cast<std::size_t>(std::upper_bound(first, end, y1) - begin)};
        };
        for (const auto& loop : loopsW) {
            for (std::size_t k = 0; k < loop.size(); ++k) {
                const Vec2& a = loop[k];
                const Vec2& b = loop[(k + 1) % loop.size()];
                const auto [j0, j1] =
                    rowsWithin(std::min(a.y, b.y) - widest, std::max(a.y, b.y) + widest);
                for (std::size_t j = j0; j < j1; ++j) {
                    const Row& r = rows[j];
                    const auto [i0, i1] =
                        lines(std::min(a.x, b.x) - away[j], std::max(a.x, b.x) + away[j],
                              (lo.x + r.step * (r.first - 1.0)) * sp.su, r.step * sp.su, r.count);
                    for (std::size_t i = i0; i < i1; ++i) {
                        if (distanceToSegment(pointAt(i, j), a, b) < away[j]) keep[j][i] = false;
                    }
                }
            }
        }
        // Column by column, as a grid of equal rows always was: the triangulation's insertion
        // order, and so its choice among cocircular points, follows the input's.
        std::size_t columns = 0;
        for (const Row& r : rows) columns = std::max(columns, r.count);
        for (std::size_t i = 0; i < columns; ++i) {
            for (std::size_t j = 0; j < cv; ++j) {
                if (i < rows[j].count && keep[j][i]) out.push_back(pointAt(i, j));
            }
        }
        return {};
    }

    /// Whether a triangle on @p s, or the part of @p s under it however the triangle leans, is no
    /// higher than @p height: the second one between two edges that run along one another, each on
    /// its own chords.
    static bool isNeedle(const geo::Surface& s, const std::array<Vec2, 3>& uv,
                         const std::array<Vec3, 3>& p, const Vec3& normal, double height) {
        if (isThin(p[0], p[1], p[2], normal, height)) return true;
        const Vec2 c = (uv[0] + uv[1] + uv[2]) / 3.0;
        const auto d = s.derivatives(c.x, c.y);
        const Vec3 n = d.du.cross(d.dv) * (uv[1] - uv[0]).cross(uv[2] - uv[0]);
        return isThin(p[0], p[1], p[2], n, height);
    }

    /// The place on @p s, from @p uv on, that @p p is within @p allowed of, and nullopt where it
    /// is not, or not within @p reach of where @p uv is.
    static std::optional<Vec2> under(const geo::Surface& s, const Vec3& p, Vec2 uv, double reach,
                                     double allowed) {
        const auto off = [&](const Vec2& at) { return (s.evaluate(at.x, at.y) - p).length(); };
        if (!(off(uv) <= reach)) return std::nullopt;
        if (s.kind() != geo::SurfaceKind::Nurbs) {
            uv = s.invert(p);
            return off(uv) <= allowed ? std::optional(uv) : std::nullopt;
        }
        constexpr int kSteps = 4;  // of Newton's, from a place as near as that
        for (int i = 0; i < kSteps; ++i) {
            const auto d = s.derivatives(uv.x, uv.y);
            const Vec3 way = p - d.point;
            const double e = d.du.dot(d.du);
            const double f = d.du.dot(d.dv);
            const double g = d.dv.dot(d.dv);
            const double det = e * g - f * f;
            if (!(det > 0.0)) return std::nullopt;
            const double a = way.dot(d.du);
            const double b = way.dot(d.dv);
            uv = uv + Vec2{(g * a - f * b) / det, (e * b - f * a) / det};
            if (off(uv) <= allowed) return uv;
        }
        return std::nullopt;
    }

    /// kFits when the triangle's centroid, and the middles of its sides that are not boundary
    /// segments, are within the chord tolerance of the surface, and it faces the way the surface's
    /// du x dv does under its centroid (or lies in the disc of one of @p poles, or where @p sp says
    /// the surface is next to nothing wide, or is too thin itself to face any way). A place counts
    /// as near where what (u, v) has at it is near the triangle, or it is itself near what is under
    /// it: a side across two rows may be right on the surface while the middle that (u, v) gives it
    /// is well to one side. Corners that stand up to @p off from the face leave it that much
    /// further.
    /// Otherwise where it needs a point: an edge k (from vertex k to
    /// k + 1) whose midpoint strays, as the centroid would leave that edge in place, or kCentroid.
    int misfit(const geo::Surface& s, const Spacing& sp, const std::array<Vec2, 3>& uv,
               const std::array<Vec3, 3>& p, const std::array<bool, 3>& onBoundary,
               const std::vector<Pole>& poles, double off) const {
        const Vec3 n = (p[1] - p[0]).cross(p[2] - p[0]);
        const double ln = n.length();
        if (!(ln > 0.0)) return kCentroid;
        const double allowed = opt_.chordTolerance + off;
        // Moves @p q to what is under @p middle where that is what is near.
        const auto isNear = [&](Vec2& q, const Vec3& middle, double size) {
            if (distanceToTriangle(s.evaluate(q.x, q.y), p[0], p[1], p[2]) <= allowed) return true;
            const auto found = under(s, middle, q, kSlides * size, allowed);
            if (found) q = *found;
            return found.has_value();
        };
        // Middles as w has them, where the triangle would be split: rows that are graded are not
        // equally apart in (u, v).
        const bool graded = !sp.lines.empty();
        const std::array<Vec2, 3> w =
            graded ? std::array<Vec2, 3>{sp.toW(uv[0]), sp.toW(uv[1]), sp.toW(uv[2])} : uv;
        const auto at = [&](const Vec2& q) { return graded ? sp.fromW(q) : q; };
        for (int k = 0; k < 3; ++k) {
            // A boundary segment's midpoint was held to its chord when the edge was sampled.
            const auto a = static_cast<std::size_t>(k);
            if (onBoundary[a]) continue;
            const std::size_t b = (a + 1) % 3;
            Vec2 middle = at((w[a] + w[b]) * 0.5);
            if (!isNear(middle, (p[a] + p[b]) * 0.5, (p[a] - p[b]).length())) return k;
        }
        Vec2 c = at((w[0] + w[1] + w[2]) / 3.0);
        const double size =
            std::sqrt(std::max({(p[1] - p[0]).lengthSquared(), (p[2] - p[1]).lengthSquared(),
                                (p[0] - p[2]).lengthSquared()}));
        if (!isNear(c, (p[0] + p[1] + p[2]) / 3.0, size)) return kCentroid;
        const Vec3 sn = s.normal(c.x, c.y);  // zero at a pole or apex: nothing to keep to
        if (sn.lengthSquared() == 0.0 || n.dot(sn) > 0.0) return kFits;
        if (isNeedle(s, uv, p, n, kThin * edges_.tolerance().linear)) return kFits;
        return sp.areThin(uv.data(), uv.size()) || inPoleDisc(poles, p.data(), p.size())
                   ? kFits
                   : kCentroid;
    }

    /// How far each of @p b's points, in order, may stand off the face: its edges' tolerances,
    /// which an import's may have, and which no triangle beside it can make up for. Empty where
    /// none is above the model's resolution.
    std::vector<double> standOff(const Boundary& b) const {
        std::vector<double> out;
        std::size_t base = 0;
        for (const std::vector<Segment>& loop : b.segment) {
            for (std::size_t k = 0; k < loop.size(); ++k) {
                for (const Segment& side : {loop[k], loop[(k + loop.size() - 1) % loop.size()]}) {
                    if (side.first == nullptr) continue;
                    const double tolerance = side.first->tolerance;
                    if (!(tolerance > edges_.tolerance().linear)) continue;
                    out.resize(std::max(out.size(), base + k + 1), 0.0);
                    out[base + k] = std::max(out[base + k], tolerance);
                }
            }
            base += loop.size();
        }
        return out;
    }

    /// Whether @p loop is a line there and back in (u, v), to a thousandth of the model's
    /// resolution: two chords, or a cone's rim and the chord of a cut that just takes some of it.
    /// Not where it has many points, which more would not part.
    bool isLine(const geo::Surface& s, const std::vector<Vec2>& loop) const {
        constexpr std::size_t kMany = 64;
        if (loop.size() <= 2 || loop.size() > kMany) return loop.size() <= 2;
        Vec2 scale;  // to lengths on the surface, where it is widest: at a pole u has none
        for (const Vec2& p : loop) {
            const auto d = s.derivatives(p.x, p.y);
            scale = {std::max(scale.x, d.du.length()), std::max(scale.y, d.dv.length())};
        }
        Vec2 along;
        for (const Vec2& p : loop) {
            const Vec2 way{(p.x - loop[0].x) * scale.x, (p.y - loop[0].y) * scale.y};
            if (way.length() > along.length()) along = way;
        }
        const double length = along.length();
        return std::all_of(loop.begin(), loop.end(), [&](const Vec2& p) {
            const Vec2 way{(p.x - loop[0].x) * scale.x, (p.y - loop[0].y) * scale.y};
            return std::fabs(along.cross(way)) <= kHair * edges_.tolerance().linear * length;
        });
    }

    /// The one triangle a face is, counter-clockwise in (u, v): flat, of three straight sides, and
    /// as misfit asks. Triangulating it finds nothing else, and an import in flat faces has
    /// thousands of them.
    std::optional<std::array<std::uint32_t, 3>> onlyTriangle(const geo::Surface& s,
                                                             const Spacing& sp,
                                                             const Boundary& b) const {
        if (s.kind() != geo::SurfaceKind::Plane || b.uv.size() != 1 || b.uv[0].size() != 3 ||
            !b.poles.empty()) {
            return std::nullopt;
        }
        const std::vector<Vec2>& uv = b.uv[0];
        const std::vector<Vec3>& xyz = b.xyz[0];
        const Vec2 one = uv[1] - uv[0];
        const Vec2 two = uv[2] - uv[0];
        const double across = one.cross(two);
        // One as thin as this is the triangulation's to judge.
        if (!(std::fabs(across) > 1e-6 * std::max(one.dot(one), two.dot(two)))) return std::nullopt;
        const std::array<std::uint32_t, 3> tri = across > 0.0
                                                     ? std::array<std::uint32_t, 3>{0, 1, 2}
                                                     : std::array<std::uint32_t, 3>{0, 2, 1};
        const int m = misfit(s, sp, {uv[tri[0]], uv[tri[1]], uv[tri[2]]},
                             {xyz[tri[0]], xyz[tri[1]], xyz[tri[2]]}, {true, true, true}, {}, 0.0);
        return m == kFits ? std::optional(tri) : std::nullopt;
    }

    /// Triangulates the face's region, refining until every triangle fits, into @p out; or
    /// stops at the first round that needs boundary segments halved, listed in @p halve. Each
    /// round's points go into the triangulation in place; a halving changes the boundary, and
    /// meshSolid then meshes the face again from its grid.
    std::string triangulate(const Face& f, Boundary& b, FaceMesh& out,
                            std::vector<Halving>& halve) const {
        const geo::Surface& s = *f.exactSurface;
        // A sliver between two edges, each within the tolerance of its chord, has nothing between
        // them: its curves are cut until it does.
        for (std::size_t l = 0; l < b.uv.size(); ++l) {
            if (!isLine(s, b.uv[l])) continue;
            for (const Segment& segment : b.segment[l]) {
                if (segment.first != nullptr && segment.first->exactCurve &&
                    segment.first->exactCurve->kind() != geo::CurveKind::Line) {
                    halve.push_back({segment, 1});
                }
            }
        }
        if (!halve.empty()) return "a loop of the face has nothing between its edges";
        const Plan* planned = edges_.plan(&f);
        if (planned == nullptr) return "the face's grid was not planned";
        const Vec2& lo = planned->lo;
        const Vec2& hi = planned->hi;
        const Spacing& sp = planned->spacing;
        if (const auto tri = onlyTriangle(s, sp, b)) {
            geo::Triangulation2D region;
            region.points = b.uv[0];
            region.triangles = {*tri};
            emit(f, region, {0, 1, 2}, {}, b.uv[0], b.xyz[0], out);
            return {};
        }
        std::vector<std::vector<Vec2>> loopsW = inW(b, sp);
        std::vector<Vec2> interior;
        std::string problem = gridPoints(sp, lo, hi, loopsW, interior);
        if (!problem.empty()) return problem;

        const auto regionOf = [&loopsW, &interior] {
            return geo::RegionTriangulation(loopsW[0], {loopsW.begin() + 1, loopsW.end()},
                                            interior);
        };
        geo::RegionTriangulation region = regionOf();
        for (int round = 0; !region.result().problem.empty(); ++round) {
            partChords(s, b, region.result(), halve);
            if (!halve.empty() || round == kUntangleRounds || !untangle(s, region.result(), b)) {
                return "the face's (u, v) region: " + region.result().problem;
            }
            loopsW = inW(b, sp);
            region = regionOf();
        }
        const geo::Triangulation2D& t = region.result();
        std::vector<Vec2> uvs;
        std::vector<Vec3> xyzs;
        std::vector<int> poles;
        for (std::size_t l = 0; l < b.uv.size(); ++l) {
            uvs.insert(uvs.end(), b.uv[l].begin(), b.uv[l].end());
            xyzs.insert(xyzs.end(), b.xyz[l].begin(), b.xyz[l].end());
            poles.insert(poles.end(), b.pole[l].begin(), b.pole[l].end());
        }
        const std::size_t boundaryCount = uvs.size();
        for (std::size_t i = 0; i < boundaryCount; ++i) {
            const Vec3& a = xyzs[i];
            const Vec3& c = xyzs[t.boundaryVertex[i]];
            if (a.x != c.x || a.y != c.y || a.z != c.z) {
                return "two boundary points of the face meet in (u, v) at different positions";
            }
        }
        std::unordered_map<std::uint64_t, Segment> walls;  // boundary segments
        std::size_t base = 0;
        for (std::size_t l = 0; l < loopsW.size(); ++l) {
            const std::size_t n = loopsW[l].size();
            for (std::size_t i = 0; i < n; ++i) {
                walls.emplace(
                    edgeKey(t.boundaryVertex[base + i], t.boundaryVertex[base + (i + 1) % n]),
                    b.segment[l][i]);
            }
            base += n;
        }
        // Each point's vertex in space: its own, but the points of a pole are one, the first of
        // them. A triangle with two vertices on one pole vanishes there: it is neither measured
        // nor kept, and the triangles either side of it meet across it in the mesh.
        std::vector<std::uint32_t> same(t.points.size());
        std::iota(same.begin(), same.end(), 0U);
        std::vector<std::uint32_t> first(b.poles.size(), kUnused);  // each pole's one point
        for (std::size_t i = 0; i < boundaryCount; ++i) {
            if (poles[i] == kNoPole) continue;
            std::uint32_t& at = first[static_cast<std::size_t>(poles[i])];
            if (at == kUnused) at = t.boundaryVertex[i];
            same[t.boundaryVertex[i]] = at;
        }
        const bool poled = !b.poles.empty();  // a face with no pole pays for none
        std::vector<Pole> discs = b.poles;
        if (planned->tip) discs.push_back(*planned->tip);
        const auto vanishes = [&same](const std::array<std::uint32_t, 3>& tri) {
            return same[tri[0]] == same[tri[1]] || same[tri[1]] == same[tri[2]] ||
                   same[tri[2]] == same[tri[0]];
        };
        std::vector<Vec2> uv(uvs);
        std::vector<Vec3> xyz(xyzs);
        // Below the model's resolution the solid's geometry is noise: a side shorter than it that
        // would be split (or a boundary segment halved), or a triangle with all its sides so
        // that would take its centroid, never will be refined to fit. The face fails there, at
        // once, rather than refine towards whatever it is (a degeneracy within tolerance) until
        // the triangle cap.
        // Shorter than it along each axis: plain arithmetic, as it is asked of every triangle
        // that needs a point.
        const double floor = edges_.tolerance().linear;
        const auto shortSide = [&xyz, floor](std::uint32_t a, std::uint32_t c) {
            const Vec3& p = xyz[a];
            const Vec3& q = xyz[c];
            return !(std::fabs(p.x - q.x) >= floor || std::fabs(p.y - q.y) >= floor ||
                     std::fabs(p.z - q.z) >= floor);
        };
        // How far each point of the face's edges may stand off it.
        std::vector<double> off;  // none where none does
        const std::vector<double> apart = standOff(b);
        for (std::size_t i = 0; i < apart.size(); ++i) {
            off.resize(boundaryCount, 0.0);
            off[t.boundaryVertex[i]] = std::max(off[t.boundaryVertex[i]], apart[i]);
        }
        const auto offOf = [&off](const std::array<std::uint32_t, 3>& tri) {
            double most = 0.0;
            if (off.empty()) return most;
            for (const std::uint32_t corner : tri) {
                if (corner < off.size()) most = std::max(most, off[corner]);
            }
            return most;
        };
        const char* const kBelowFloor = "refining the face would go below the model's resolution";
        // Whether how far a triangle turns is judged: not in the disc of a pole or a cone's tip,
        // nor where the surface is next to nothing wide, or the triangle too thin to say.
        const auto isJudged = [&](const std::array<std::uint32_t, 3>& tri, const Vec3& normal) {
            const std::array<Vec3, 3> q = {xyz[tri[0]], xyz[tri[1]], xyz[tri[2]]};
            const std::array<Vec2, 3> at = {uv[tri[0]], uv[tri[1]], uv[tri[2]]};
            if (inPoleDisc(discs, q.data(), q.size()) || sp.areThin(at.data(), at.size())) {
                return false;
            }
            const double low = std::max({kNeedle * sp.sag, kThin * floor, kOffHigh * offOf(tri)});
            return !isNeedle(s, at, q, normal, low);
        };
        // What each triangle needs depends on its vertices alone, and on its neighbours'. One that
        // a round's points leave in place, and that needed nothing, is not looked at again, but
        // beside one that they changed: a round costs what it changes.
        enum class Look : std::uint8_t { New, Again, Done };
        std::vector<TriangleKey> seen;  // each triangle as the last round had it
        std::vector<Look> look;
        std::vector<Vec3> normals;  // each side's cross product
        std::vector<int> marked;    // each vertex: the last round one of its triangles was new in
        std::size_t kept = 0;
        // Where each segment to be halved is in halve, and the rounds since the first of them.
        std::unordered_map<std::uint64_t, std::size_t> asked;
        int waited = 0;
        for (int round = 0;; ++round) {
            if (t.triangles.size() > opt_.maxTrianglesPerFace) {
                return "the face needs more triangles than the cap of " +
                       std::to_string(opt_.maxTrianglesPerFace);
            }
            if (round > 0 && t.points.size() <= kept) return "refining the face stalled";
            kept = t.points.size();
            for (std::size_t i = uv.size(); i < t.points.size(); ++i) {
                uv.push_back(sp.fromW(t.points[i]));
                xyz.push_back(s.evaluate(uv.back().x, uv.back().y));
            }
            for (std::size_t i = same.size(); i < t.points.size(); ++i) {
                same.push_back(static_cast<std::uint32_t>(i));
            }
            const std::size_t before = seen.size();
            seen.resize(t.triangles.size());
            look.resize(t.triangles.size(), Look::New);
            normals.resize(t.triangles.size());
            marked.resize(t.points.size(), -1);
            for (std::size_t i = 0; i < t.triangles.size(); ++i) {
                const auto& tri = t.triangles[i];
                if (i >= before || tri != seen[i]) {
                    seen[i] = tri;
                    look[i] = Look::New;
                    normals[i] = (xyz[tri[1]] - xyz[tri[0]]).cross(xyz[tri[2]] - xyz[tri[0]]);
                }
                if (look[i] == Look::Done) continue;
                for (const std::uint32_t corner : tri) marked[same[corner]] = round;
            }
            std::vector<Vec2> added;
            std::unordered_set<std::uint64_t> split;
            for (std::size_t i = 0; i < t.triangles.size(); ++i) {
                if (look[i] == Look::Done) continue;
                const auto& tri = t.triangles[i];
                look[i] = Look::Done;
                if (poled && vanishes(tri)) continue;
                const std::array<Vec2, 3> tuv = {uv[tri[0]], uv[tri[1]], uv[tri[2]]};
                const std::array<Vec3, 3> txyz = {xyz[tri[0]], xyz[tri[1]], xyz[tri[2]]};
                std::array<bool, 3> onBoundary{};
                for (std::size_t k = 0; k < 3; ++k) {
                    onBoundary[k] = walls.count(edgeKey(tri[k], tri[(k + 1) % 3])) != 0;
                }
                const int m = misfit(s, sp, tuv, txyz, onBoundary, discs, offOf(tri));
                if (m == kFits) continue;
                look[i] = Look::Again;
                if (m == kCentroid) {
                    if (shortSide(tri[0], tri[1]) && shortSide(tri[1], tri[2]) &&
                        shortSide(tri[2], tri[0])) {
                        return kBelowFloor;
                    }
                    added.push_back((t.points[tri[0]] + t.points[tri[1]] + t.points[tri[2]]) / 3.0);
                } else {
                    const std::uint32_t a = tri[static_cast<std::size_t>(m)];
                    const std::uint32_t b = tri[static_cast<std::size_t>(m + 1) % 3];
                    if (shortSide(a, b)) return kBelowFloor;
                    if (split.insert(edgeKey(a, b)).second) {
                        added.push_back((t.points[a] + t.points[b]) * 0.5);
                    }
                }
            }
            // Triangles that share an edge turn by no more than maxAngle. Two that turn more are
            // each made smaller by splitting their longest edge (the edge they share may be
            // short), as (u, v) has it, but not one with no length in space (beside a cone's tip,
            // where a loop turns half round the cone in none). A boundary segment is split by
            // halving its edge for both its faces: a face cannot split its boundary alone, and
            // refining beside a curved chord instead only makes slivers that lean towards the
            // curve's osculating plane. The triangle beside it waits, and what turns from it with
            // it, while the rest is refined: the halvings that asks for too are found at once.
            // A triangle's longest edge, as (u, v) has it, of those along which the surface turns:
            // where the face is a needle, the ones along it are the longest by far, and halving
            // them helps nothing. None where it has none with a length.
            const auto longestOf = [&](std::size_t i) {
                const auto& tri = t.triangles[i];
                std::array<double, 3> turning{};
                for (std::size_t k = 0; k < 3; ++k) {
                    const Vec2 d = uv[tri[(k + 1) % 3]] - uv[tri[k]];
                    turning[k] = std::hypot(d.x / sp.du, d.y / sp.dv);  // in steps of the grid
                }
                const double most = *std::max_element(turning.begin(), turning.end());
                double longest = -1.0;
                std::optional<std::uint64_t> pick;
                for (std::size_t k = 0; k < 3; ++k) {
                    if (turning[k] < kHardlyTurns * most) continue;
                    if (shortSide(tri[k], tri[(k + 1) % 3])) continue;
                    const double length = (t.points[tri[k]] - t.points[tri[(k + 1) % 3]]).length();
                    if (length > longest) {
                        longest = length;
                        pick = edgeKey(tri[k], tri[(k + 1) % 3]);
                    }
                }
                return pick;
            };
            // Edges are keyed by their vertices in space: at a pole, the triangles either side of
            // one that vanishes share an edge.
            std::unordered_map<std::uint64_t, std::size_t> sides;
            for (std::size_t i = 0; i < t.triangles.size(); ++i) {
                const auto& tri = t.triangles[i];
                // With a side of one that was looked at.
                const auto atMarked = std::count_if(
                    tri.begin(), tri.end(),
                    [&](std::uint32_t corner) { return marked[same[corner]] == round; });
                if (atMarked < 2 || (poled && vanishes(tri))) continue;
                for (std::size_t k = 0; k < 3; ++k) {
                    const std::uint32_t a = tri[k];
                    const std::uint32_t c = tri[(k + 1) % 3];
                    const std::uint64_t key = edgeKey(a, c);
                    if (walls.count(key) != 0) continue;
                    const auto [other, first] =
                        sides.emplace(poled ? edgeKey(same[a], same[c]) : key, i);
                    const double turn =
                        first ? 0.0 : angleBetween(normals[other->second], normals[i]);
                    if (turn <= opt_.maxAngle || !isJudged(tri, normals[i]) ||
                        !isJudged(t.triangles[other->second], normals[other->second])) {
                        continue;
                    }
                    look[i] = Look::Again;
                    look[other->second] = Look::Again;
                    bool waits = false;
                    std::array<std::uint64_t, 2> picks{};
                    for (std::size_t n = 0; n < 2; ++n) {
                        const auto pick = longestOf(n == 0 ? other->second : i);
                        if (!pick) return kBelowFloor;
                        picks[n] = *pick;
                        // A pole's stretch is no edge's to halve; only a triangle that vanishes
                        // has one for a side.
                        const auto wall = walls.find(*pick);
                        if (wall == walls.end()) continue;
                        waits = true;
                        if (wall->second.first == nullptr) continue;
                        // About half the length turns by half as much.
                        const int times =
                            std::clamp(static_cast<int>(std::ceil(std::log2(turn / opt_.maxAngle))),
                                       1, kMostAtOnce);
                        const auto [place, isNew] = asked.emplace(*pick, halve.size());
                        if (isNew) {
                            halve.push_back({wall->second, times});
                        } else {
                            halve[place->second].times =
                                std::max(halve[place->second].times, times);
                        }
                    }
                    if (waits) continue;
                    for (const std::uint64_t pick : picks) {
                        if (!split.insert(pick).second) continue;
                        added.push_back((t.points[static_cast<std::size_t>(pick >> 32)] +
                                         t.points[static_cast<std::size_t>(pick & 0xFFFFFFFFULL)]) *
                                        0.5);
                    }
                }
            }
            if (!halve.empty() && (added.empty() || ++waited == kWaitRounds)) {
                return "halving the face's boundary did not meet the angle";
            }
            if (added.empty()) {
                emit(f, t, same, first, uv, xyz, out);
                return {};
            }
            if (round == kRefineRounds) return "refining the face did not meet the tolerance";
            // A point the triangulation refuses (on a boundary segment, or on a point) is dropped,
            // as before; a round that keeps none has stalled.
            for (const Vec2& p : added) region.insert(p);
        }
    }

    /// @p b's loops in w.
    static std::vector<std::vector<Vec2>> inW(const Boundary& b, const Spacing& sp) {
        std::vector<std::vector<Vec2>> out;
        for (const std::vector<Vec2>& loop : b.uv) {
            out.emplace_back();
            for (const Vec2& p : loop) out.back().push_back(sp.toW(p));
        }
        return out;
    }

    /// The side of each of @p b's loops its region is on, as (u, v) has it: 1 the left.
    static std::vector<double> innerSides(const Boundary& b) {
        std::vector<double> out;
        for (std::size_t l = 0; l < b.uv.size(); ++l) {
            const std::vector<Vec2>& loop = b.uv[l];
            double area = 0.0;
            for (std::size_t k = 0; k < loop.size(); ++k) {
                area += (loop[k] - loop[0]).cross(loop[(k + 1) % loop.size()] - loop[0]);
            }
            out.push_back((area > 0.0) == (l == 0) ? 1.0 : -1.0);
        }
        return out;
    }

    /// Moves points of @p b in (u, v), and there alone, where its segments cross, as @p t found
    /// them, though the boundary does not: by less than the mesh may stray. Edges that touch, and
    /// one that ends at another, are within their tolerances of one another there, and along the
    /// surfaces, where those touch too, further: which is where is noise. False where nothing is
    /// as near as that.
    bool untangle(const geo::Surface& s, const geo::Triangulation2D& t, Boundary& b) const {
        const auto placeOf = [&b](std::size_t index) {
            std::size_t l = 0;
            while (index >= b.uv[l].size()) index -= b.uv[l++].size();
            return std::pair(l, index);
        };
        const std::vector<double> inner = innerSides(b);
        bool any = false;
        for (const auto& [one, other] : t.crossings) {
            const auto [l, i] = placeOf(one);
            const auto [m, j] = placeOf(other);
            const auto d = s.derivatives(b.uv[l][i].x, b.uv[l][i].y);
            const Vec2 scale{d.du.length(), d.dv.length()};  // to lengths on the surface
            if (!(scale.x > 0.0) || !(scale.y > 0.0)) continue;
            if (l == m && (cutLoop(scale, i, j, b.uv[l]) || cutLoop(scale, j, i, b.uv[l]))) {
                any = true;
                continue;
            }
            any = layInside(scale, {l, i}, {m, j}, inner, b) || any;
        }
        return any;
    }

    /// How far untangle may move a point.
    double stray() const {
        return std::max(kStray * edges_.tolerance().linear, 0.125 * opt_.chordTolerance);
    }

    /// Cuts off the small loop that @p loop makes from its segment @p i to where @p j crosses it,
    /// if it is as small as that: its points go along a hair's length across the crossing.
    bool cutLoop(const Vec2& scale, std::size_t i, std::size_t j, std::vector<Vec2>& loop) const {
        const std::size_t n = loop.size();
        const auto at = [&](std::size_t k) {
            return Vec2{loop[k % n].x * scale.x, loop[k % n].y * scale.y};
        };
        const std::size_t count = (j + n - i) % n;  // points from i + 1 to j
        if (count == 0 || count > n / 2) return false;
        const Vec2 first = at(i + 1) - at(i);
        const Vec2 second = at(j + 1) - at(j);
        const double turn = first.cross(second);
        if (!(std::fabs(turn) > 1e-9 * first.length() * second.length())) return false;
        const Vec2 crossing = at(i) + first * ((at(j) - at(i)).cross(second) / turn);
        for (std::size_t k = 1; k <= count; ++k) {
            if (!((at(i + k) - crossing).length() <= stray())) return false;
        }
        const double hair = kHair * edges_.tolerance().linear;
        const Vec2 from = crossing - first * (std::min(hair / first.length(), 0.5));
        const Vec2 to = crossing + second * (std::min(hair / second.length(), 0.5));
        for (std::size_t k = 1; k <= count; ++k) {
            const double f =
                count == 1 ? 0.5 : static_cast<double>(k - 1) / static_cast<double>(count - 1);
            const Vec2 p = from + (to - from) * f;
            loop[(i + k) % n] = {p.x / scale.x, p.y / scale.y};
        }
        return true;
    }

    /// Lays one end of the segments @p one and @p other of @p b, each a loop and its point, that
    /// is beside the other segment but not on its loop's inner side (@p inner) a hair to it: the
    /// nearest, if one is near enough.
    bool layInside(const Vec2& scale, const std::pair<std::size_t, std::size_t>& one,
                   const std::pair<std::size_t, std::size_t>& other,
                   const std::vector<double>& inner, Boundary& b) const {
        const double hair = kHair * edges_.tolerance().linear;
        double least = detail::kInfinity;
        Vec2* moved = nullptr;
        Vec2 to;
        for (const bool swapped : {false, true}) {
            const auto [l, i] = swapped ? other : one;
            const auto [m, j] = swapped ? one : other;
            const std::vector<Vec2>& loop = b.uv[m];
            const std::size_t next = (j + 1) % loop.size();
            const Vec2 from{loop[j].x * scale.x, loop[j].y * scale.y};
            const Vec2 along = Vec2{loop[next].x * scale.x, loop[next].y * scale.y} - from;
            const double length = along.length();
            if (!(length > 0.0)) continue;
            const Vec2 in = Vec2{-along.y, along.x} * (inner[m] / length);
            for (const std::size_t k : {i, (i + 1) % b.uv[l].size()}) {
                // Its own ends are where they are.
                if (l == m && (k == j || k == next)) continue;
                const Vec2 p{b.uv[l][k].x * scale.x, b.uv[l][k].y * scale.y};
                const double off = distanceToSegment(p, from, from + along);
                const double side = (p - from).dot(in);
                if (off > stray() || off >= least || side >= hair) continue;
                least = off;
                moved = &b.uv[l][k];
                to = p + in * (2.0 * hair - side);
            }
        }
        if (moved == nullptr) return false;
        *moved = {to.x / scale.x, to.y / scale.y};
        return true;
    }

    /// A boundary segment's chord, as (u, v) has it on the surface, against the curve behind it.
    struct Chord {
        const Segment* segment = nullptr;
        const geo::Curve3* curve = nullptr;
        geo::Interval range;  ///< of the curve, between the segment's ends
        Vec3 middle;          ///< on the surface, half way along the chord
        Vec3 left;            ///< along the surface there, from the chord, unit
        double inner = 0.0;   ///< 1 where the region is to the left of it, -1 to the right

        /// How far off the curve, to its left, the chord runs.
        double stray() const { return (middle - nearest(middle)).dot(left); }

        /// The curve's point nearest @p p, between the segment's ends: along a chord's length a
        /// curve turns too little to have two.
        Vec3 nearest(const Vec3& p) const {
            double lo = range.min;
            double hi = range.max;
            for (int n = 0; n < kNarrowings; ++n) {
                const double third = (hi - lo) / 3.0;
                const bool isLower = (curve->evaluate(lo + third) - p).lengthSquared() <
                                     (curve->evaluate(hi - third) - p).lengthSquared();
                (isLower ? hi : lo) += isLower ? -third : third;
            }
            return curve->evaluate(0.5 * (lo + hi));
        }
    };

    /// The chord of @p b's segment @p index, as geo::Triangulation2D counts them; nothing where it
    /// is of no edge's curve.
    std::optional<Chord> chordAt(const geo::Surface& s, const Boundary& b,
                                 const std::vector<double>& inner, std::size_t index) const {
        std::size_t l = 0;
        while (index >= b.uv[l].size()) index -= b.uv[l++].size();
        const std::vector<Vec2>& loop = b.uv[l];
        const std::size_t next = (index + 1) % loop.size();
        const Segment& segment = b.segment[l][index];
        if (segment.first == nullptr || !segment.first->exactCurve) return std::nullopt;
        const std::vector<double>& cut = edges_.samples(segment.first)->t;
        const Vec2 along = loop[next] - loop[index];
        const Vec2 half = (loop[index] + loop[next]) * 0.5;
        const auto at = s.derivatives(half.x, half.y);
        const Vec3 left = at.du.cross(at.dv).cross(at.du * along.x + at.dv * along.y);
        const double length = left.length();
        if (!(length > 0.0)) return std::nullopt;
        return Chord{&segment,
                     segment.first->exactCurve.get(),
                     {cut[segment.second], cut[segment.second + 1]},
                     at.point,
                     left * (1.0 / length),
                     inner[l]};
    }

    /// The boundary segments to halve where the chords of @p b cross though their curves do not,
    /// as @p t found them, into @p halve: those that stray from their curves toward the other's.
    /// A round rim's do beside a bore near it, whose own keep clear of the rim; so do those of the
    /// sides of a thin gap in the face. Where the curves are within the model's resolution of one
    /// another it is those that cut into the region. None where no chord strays by more than that.
    void partChords(const geo::Surface& s, const Boundary& b, const geo::Triangulation2D& t,
                    std::vector<Halving>& halve) const {
        const double floor = edges_.tolerance().linear;
        const std::vector<double> inner = innerSides(b);
        for (const auto& [first, second] : t.crossings) {
            const auto one = chordAt(s, b, inner, first);
            const auto other = chordAt(s, b, inner, second);
            if (!one || !other) continue;
            // Where the curves are nearest one another, or as good as.
            Vec3 onOther = other->nearest(one->middle);
            Vec3 onOne = one->nearest(onOther);
            for (int n = 0; n < kNearings; ++n) {
                onOther = other->nearest(onOne);
                onOne = one->nearest(onOther);
            }
            const Vec3 across = onOther - onOne;
            const bool isApart = across.length() > floor;
            const auto part = [&](const Chord& chord, const Vec3& toOther) {
                const double stray = chord.stray();
                const double side = isApart ? toOther.dot(chord.left) : chord.inner;
                if (std::fabs(stray) > floor && (stray > 0.0) == (side > 0.0)) {
                    halve.push_back({*chord.segment, 1});
                }
            };
            part(*one, across);
            part(*other, across * -1.0);
        }
    }

    /// The triangles' vertices, compacted, with the surface's outward normals; triangles wound
    /// outward. Each point is taken as @p same has it, so a pole is one vertex (@p poles, each
    /// pole's point), and the triangles that vanish there are left out.
    void emit(const Face& f, const geo::Triangulation2D& t, const std::vector<std::uint32_t>& same,
              const std::vector<std::uint32_t>& poles, const std::vector<Vec2>& uv,
              const std::vector<Vec3>& xyz, FaceMesh& out) const {
        const geo::Surface& s = *f.exactSurface;
        const double sign = f.reversed ? -1.0 : 1.0;
        std::vector<std::uint32_t> index(t.points.size(), kUnused);
        for (const auto& tri : t.triangles) {
            const std::array<std::uint32_t, 3> p = {same[tri[0]], same[tri[1]], same[tri[2]]};
            if (p[0] == p[1] || p[1] == p[2] || p[2] == p[0]) continue;  // it vanishes at a pole
            std::array<std::uint32_t, 3> v{};
            for (std::size_t k = 0; k < 3; ++k) {
                if (index[p[k]] == kUnused) {
                    index[p[k]] = static_cast<std::uint32_t>(out.points.size());
                    out.points.push_back(xyz[p[k]]);
                    out.normals.push_back(s.normal(uv[p[k]].x, uv[p[k]].y) * sign);
                }
                v[k] = index[p[k]];
            }
            // Counter-clockwise in (u, v) faces along du x dv: outward unless reversed.
            if (f.reversed) std::swap(v[1], v[2]);
            out.triangles.push_back(v);
        }
        // Where the surface has no normal (an apex), the triangles' own. So too at a pole whose
        // surface normal turns more than maxAngle from theirs: in the pole's disc the normal is
        // noise (a B-spline row that collapses only within tolerance).
        const auto fan = [&out](std::size_t i) {
            Vec3 sum;
            for (const auto& tri : out.triangles) {
                if (tri[0] != i && tri[1] != i && tri[2] != i) continue;
                sum += (out.points[tri[1]] - out.points[tri[0]])
                           .cross(out.points[tri[2]] - out.points[tri[0]]);
            }
            const double len = sum.length();
            return len > 0.0 ? sum / len : Vec3{};
        };
        for (std::size_t i = 0; i < out.normals.size(); ++i) {
            if (out.normals[i].lengthSquared() > 0.0) continue;
            const Vec3 mean = fan(i);
            if (mean.lengthSquared() > 0.0) out.normals[i] = mean;
        }
        for (const std::uint32_t p : poles) {
            if (p == kUnused || index[p] == kUnused) continue;
            const std::size_t i = index[p];
            const Vec3 mean = fan(i);
            if (mean.lengthSquared() > 0.0 &&
                !(angleBetween(out.normals[i], mean) <= opt_.maxAngle)) {
                out.normals[i] = mean;
            }
        }
    }

    const MeshOptions& opt_;
    const detail::EdgeSampler& edges_;
};

/// Every one of @p faces meshed, its edges sampled once for all of them: meshSolid's work, once
/// its options are found sound.
std::vector<FaceMesh> meshFaces(const topo::Solid& solid, const MeshOptions& options,
                                const std::vector<const Face*>& faces) {
    const auto cancelled = [&options] {
        return options.cancelled != nullptr && options.cancelled->load(std::memory_order_relaxed);
    };
    const auto stopped = [&faces] {
        std::vector<FaceMesh> out;
        out.reserve(faces.size());
        for (const Face* f : faces) out.push_back(FaceMesh{f, {}, {}, {}, "cancelled"});
        return out;
    };
    if (cancelled()) return stopped();
    detail::EdgeSampler::FinenessOf finenessOf;
    if (options.finenessOf) {
        for (const Face* f : faces) finenessOf.emplace(f, options.finenessOf(*f));
    }
    detail::EdgeSampler edges(solid, options, finenessOf);
    edges.sampleEdges();
    MeshOptions own = options;  // of the face at hand
    const FaceMesher mesher(own, edges);
    std::vector<FaceMesh> out(faces.size());
    // A face may ask for boundary segments to be halved; that changes the faces on both sides
    // of each, which are meshed again, until none asks.
    std::unordered_set<const Face*> todo(faces.begin(), faces.end());
    for (int round = 0;; ++round) {
        std::vector<detail::Halving> halve;
        for (std::size_t i = 0; i < faces.size(); ++i) {
            if (todo.count(faces[i]) == 0) continue;
            if (cancelled()) return stopped();
            if (const auto at = finenessOf.find(faces[i]); at != finenessOf.end()) {
                static_cast<MeshFineness&>(own) = at->second;
            }
            std::vector<detail::Halving> segments;
            out[i] = mesher.meshFace(*faces[i], segments);
            if (!segments.empty()) {
                halve.insert(halve.end(), segments.begin(), segments.end());
            }
        }
        if (halve.empty()) break;
        if (round == kBoundaryRounds) break;  // each face still asking says why
        const std::vector<const Face*> changed = edges.halveSegments(halve);
        todo = std::unordered_set<const Face*>(changed.begin(), changed.end());
    }
    return out;
}

}  // namespace

MeshFineness finenessOfEdge(const topo::Edge& edge,
                            const std::function<MeshFineness(const topo::Face&)>& of) {
    const auto isFlat = [](const topo::Face& face) {
        return face.exactSurface != nullptr && face.exactSurface->kind() == geo::SurfaceKind::Plane;
    };
    const Face* a = edge.halfEdge != nullptr ? edge.halfEdge->face : nullptr;
    const Face* b = edge.halfEdge != nullptr && edge.halfEdge->twin != nullptr
                        ? edge.halfEdge->twin->face
                        : nullptr;
    if (a == nullptr) std::swap(a, b);
    if (a == nullptr) return {};
    if (b == nullptr) return of(*a);
    if (isFlat(*a) != isFlat(*b)) return of(isFlat(*a) ? *b : *a);
    const MeshFineness ofA = of(*a);
    const MeshFineness ofB = of(*b);
    return {std::min(ofA.chordTolerance, ofB.chordTolerance), std::min(ofA.maxAngle, ofB.maxAngle)};
}

std::vector<FaceMesh> TrimmedFaceMesher::meshSolid(const topo::Solid& solid,
                                                   const MeshOptions& options) {
    std::vector<const Face*> faces;
    for (const Face& f : solid.faces()) {
        if (f.alive) faces.push_back(&f);
    }
    const auto every = [&faces](const std::string& why) {
        std::vector<FaceMesh> out;
        out.reserve(faces.size());
        for (const Face* f : faces) out.push_back(FaceMesh{f, {}, {}, {}, why});
        return out;
    };
    std::vector<MeshFineness> all{options};
    if (options.finenessOf) {
        for (const Face* f : faces) all.push_back(options.finenessOf(*f));
    }
    for (const MeshFineness& each : all) {
        if (!(each.chordTolerance > 0.0) || !std::isfinite(each.chordTolerance)) {
            return every("the chord tolerance must be positive and finite");
        }
        if (!(each.maxAngle > 0.0) || !(each.maxAngle <= math::kPi)) {
            return every("the angle must be above 0 and at most pi");
        }
    }
    if (options.maxTrianglesPerFace == 0) return every("the triangle cap must be above 0");
    // A surface or curve that throws (a fault in a file's geometry) stops the solid: every face
    // says why, as no face's mesh is left partial.
    try {
        return meshFaces(solid, options, faces);
    } catch (const std::exception& e) {
        return every(std::string("the solid could not be meshed: ") + e.what());
    } catch (...) {
        return every("the solid could not be meshed: an unknown fault");
    }
}

}  // namespace hz::model
