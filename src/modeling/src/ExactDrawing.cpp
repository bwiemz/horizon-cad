#include "horizon/modeling/ExactDrawing.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <memory>
#include <utility>

#include "exactboolean/Extents.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactview/Flat.h"
#include "exactview/Hidden.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

using hz::math::BoundingBox;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

/// How far the block that is cut away reaches past a body, of the body's size.
constexpr double kPast = 0.1;
/// How many tolerances from the cutting plane a face's corners may be for it to lie in the plane.
constexpr double kInPlane = 4.0;
/// How far off its plane's direction such a face may lean, as a sine.
constexpr double kLevel = 1e-6;
/// A line across a section no longer than so many tolerances is left out.
constexpr double kShortest = 50.0;
/// The most lines across one section.
constexpr double kMostLines = 5000.0;

/// @p piece as a line of a view.
ProjectedEdge lineOf(const FlatPiece& piece) {
    ProjectedEdge line;
    const Vec3 a = piece.curve->evaluate(piece.lo);
    const Vec3 b = piece.curve->evaluate(piece.hi);
    line.a = {a.x, a.y};
    line.b = {b.x, b.y};
    if (piece.curve->kind() != geo::CurveKind::Line) {
        line.curve = piece.curve;
        line.t0 = piece.lo;
        line.t1 = piece.hi;
    }
    return line;
}

ProjectedEdge lineOf(const ViewLine& seen) {
    ProjectedEdge line = lineOf(seen.piece);
    line.sourceEdge = seen.source;
    line.visibility =
        seen.visible ? ProjectedEdge::Visibility::Visible : ProjectedEdge::Visibility::Hidden;
    line.kind = seen.kind;
    line.body = seen.body;
    line.covered = seen.covered;
    line.span = seen.span;
    return line;
}

/// Bodies ready to be drawn, at the tolerance of all of them together.
struct Prepared {
    std::vector<Operand> bodies;
    ModelTolerance tolerance;
    std::string problem;
};

Prepared prepared(const std::vector<const topo::Solid*>& solids) {
    Prepared all;
    BoundingBox box;
    for (const topo::Solid* solid : solids) {
        const BoundingBox one = solid != nullptr ? boundsOf(*solid) : BoundingBox{};
        if (one.isValid()) box.expand(one);
    }
    all.tolerance = ModelTolerance::forExtent(box.isValid() ? box.diagonal() : 1.0);
    for (const topo::Solid* solid : solids) {
        if (solid == nullptr) {
            all.problem = "there is no body to draw";
            return all;
        }
        all.bodies.push_back(prepare(*solid, all.tolerance));
        if (!all.bodies.back().problem.empty()) {
            all.problem = all.bodies.back().problem;
            return all;
        }
    }
    return all;
}

/// The faces of a body that lie in the plane of a section and look at the viewer.
std::vector<const FaceDomain*> facesInPlane(const Operand& body, const ViewPlane& plane,
                                            double tolerance) {
    std::vector<const FaceDomain*> found;
    for (const FaceDomain& face : body.faces) {
        const geo::Surface& surface = *face.face->exactSurface;
        if (surface.kind() != geo::SurfaceKind::Plane) continue;
        const Vec3 out = surface.normal(0.0, 0.0) * (face.face->reversed ? -1.0 : 1.0);
        if (out.dot(plane.toViewer) < 0.0 || out.cross(plane.toViewer).length() > kLevel) continue;
        const bool isIn = std::all_of(face.rings.begin(), face.rings.end(), [&](const auto& ring) {
            return std::all_of(ring.begin(), ring.end(), [&](const topo::HalfEdge* half) {
                return std::abs(plane.height(half->origin->point)) <= kInPlane * tolerance;
            });
        });
        if (isIn) found.push_back(&face);
    }
    return found;
}

/// What a plane cuts of one body: the faces that it left in the plane, less those that the body had
/// there before.
class Cut {
public:
    Cut(const std::vector<const Operand*>& left, const Operand& whole, const ViewPlane& plane,
        const ModelTolerance& tolerance)
        : plane_(plane), tolerance_(tolerance) {
        for (const Operand* body : left) {
            for (const FaceDomain* face : facesInPlane(*body, plane, tolerance.linear)) {
                faces_.push_back(face);
            }
        }
        flush_ = facesInPlane(whole, plane, tolerance.linear);
    }

    bool empty() const { return faces_.empty(); }

    /// Whether the cut goes through the body at @p at of the view, clear of all edges.
    bool holds(const Vec3& at) const {
        const Vec3 place = plane_.place(at, 0.0);
        return isIn(faces_, place) && !isIn(flush_, place);
    }

    /// Whether the edge @p edge of what is left, drawn as @p piece, runs round the cut.
    bool isRound(const topo::Edge* edge, const FlatPiece& piece) const {
        const bool isOfFace = std::any_of(faces_.begin(), faces_.end(), [&](const FaceDomain* f) {
            return std::any_of(f->sides.begin(), f->sides.end(),
                               [&](const FaceSide& side) { return side.edge == edge; });
        });
        return isOfFace && (flush_.empty() || isBeside(piece));
    }

    /// The edges between the cut and a face that lay in the plane before. The Boolean makes one
    /// face of the two, so they are in the body alone.
    std::vector<ProjectedEdge> besideFlush() const {
        std::vector<ProjectedEdge> lines;
        for (const FaceDomain* face : flush_) {
            for (const FaceSide& side : face->sides) {
                for (const FlatPiece& piece : flatOf(*side.edge)) {
                    const Vec3 middle = plane_.place(middleOf(piece), 0.0);
                    if (!isIn(faces_, middle) || !isBeside(piece)) continue;
                    lines.push_back(lineOf(piece));
                    lines.back().sourceEdge = side.edge->topoId;
                    lines.back().onCut = true;
                }
            }
        }
        return lines;
    }

    /// The lines across the cut: at each whole multiple of @p spacing from the origin of the view,
    /// so that those of all its parts are in step.
    std::vector<std::pair<Vec2, Vec2>> hatch(double spacing, std::string& problem) const {
        std::vector<std::pair<Vec2, Vec2>> lines;
        if (faces_.empty() || !(spacing > 0.0) || !std::isfinite(spacing)) return lines;
        const std::vector<Side> sides = sidesAll();
        double least = sides.front().least, most = sides.front().most;
        for (const Side& side : sides) {
            least = std::min(least, side.least);
            most = std::max(most, side.most);
        }
        const double step =
            spacing * std::max(1.0, std::ceil((most - least) / spacing / kMostLines));
        for (double k = std::ceil(least / step); k * step < most; k += 1.0) {
            across(sides, k * step, faces_, lines, problem);
        }
        // A part of it that is too narrow for one has one all the same.
        const std::size_t count = lines.size();
        for (const FaceDomain* face : faces_) {
            const bool hasOne = std::any_of(
                lines.begin(), lines.begin() + static_cast<std::ptrdiff_t>(count), [&](auto& line) {
                    const Vec2 middle = (line.first + line.second) * 0.5;
                    return isIn({face}, plane_.place({middle.x, middle.y, 0.0}, 0.0));
                });
            if (!hasOne) acrossOnce(sides, *face, lines, problem);
        }
        return lines;
    }

    /// Whether the plane goes through the body, and does not only touch it.
    bool goesThrough() const {
        if (flush_.empty()) return !faces_.empty();
        const std::vector<Side> sides = sidesAll();
        return std::any_of(sides.begin(), sides.end(),
                           [&](const Side& side) { return isBeside(side.piece); });
    }

private:
    /// A curve round the cut or round a face that lay in the plane, and how far it reaches across
    /// the hatching.
    struct Side {
        FlatPiece piece;
        double least = 0.0, most = 0.0;
    };

    /// The hatching's own axes: along its lines, and across them.
    static Vec3 along() { return Vec3(1.0, 1.0, 0.0) * std::sqrt(0.5); }
    static Vec3 acrossIt() { return Vec3(-1.0, 1.0, 0.0) * std::sqrt(0.5); }

    static Vec3 middleOf(const FlatPiece& piece) {
        return piece.curve->evaluate(0.5 * (piece.lo + piece.hi));
    }

    bool isIn(const std::vector<const FaceDomain*>& faces, const Vec3& place) const {
        return std::any_of(faces.begin(), faces.end(), [&](const FaceDomain* face) {
            const Vec2 uv = face->face->exactSurface->invert(place);
            return pointInFace(*face, uv, tolerance_.linear) == Where::Inside;
        });
    }

    /// Whether the cut lies along either side of @p piece.
    bool isBeside(const FlatPiece& piece) const {
        const auto at = piece.curve->derivatives(0.5 * (piece.lo + piece.hi));
        const double fast = at.d1.length();
        if (!(fast > 0.0)) return false;
        const Vec3 left = Vec3(-at.d1.y, at.d1.x, 0.0) / fast * (10.0 * tolerance_.linear);
        return holds(at.point + left) || holds(at.point - left);
    }

    std::vector<FlatPiece> flatOf(const topo::Edge& edge) const {
        return flattened(edge.exactCurve, std::min(edge.curveStart, edge.curveEnd),
                         std::max(edge.curveStart, edge.curveEnd), plane_, tolerance_.linear);
    }

    std::vector<Side> sidesOf(const std::vector<const FaceDomain*>& faces) const {
        std::vector<Side> sides;
        for (const FaceDomain* face : faces) {
            for (const FaceSide& side : face->sides) {
                for (FlatPiece& piece : flatOf(*side.edge)) sides.push_back(reaching(piece));
            }
        }
        return sides;
    }

    std::vector<Side> sidesAll() const {
        std::vector<Side> sides = sidesOf(faces_);
        for (Side& side : sidesOf(flush_)) sides.push_back(std::move(side));
        return sides;
    }

    static Side reaching(FlatPiece piece) {
        // A box square to the view's axes holds the curve; its corners are farthest across.
        const BoundingBox box = curveBounds(*piece.curve, piece.lo, piece.hi);
        Side side{std::move(piece), 0.0, 0.0};
        side.least = (box.min().y - box.max().x) * std::sqrt(0.5);
        side.most = (box.max().y - box.min().x) * std::sqrt(0.5);
        return side;
    }

    /// Adds what of the line @p high up across the hatching is in the cut, in one of @p faces.
    void across(const std::vector<Side>& sides, double high,
                const std::vector<const FaceDomain*>& faces,
                std::vector<std::pair<Vec2, Vec2>>& lines, std::string& problem) const {
        const Vec3 origin = acrossIt() * high;
        // Where it meets the curves; between two such places it is in the cut all along, or not.
        std::vector<double> places;
        for (const Side& side : sides) {
            const double slack = 2.0 * tolerance_.linear;
            if (side.least > high + slack || side.most < high - slack) continue;
            meet(side.piece, origin, places, problem);
        }
        std::sort(places.begin(), places.end());
        double from = 0.0;  // where the line entered, while it is in
        bool inside = false;
        for (std::size_t i = 0; i + 1 < places.size(); ++i) {
            const double middle = 0.5 * (places[i] + places[i + 1]);
            const bool isShort = !(places[i + 1] - places[i] > 2.0 * tolerance_.linear);
            if (isShort) continue;
            const Vec3 at = origin + along() * middle;
            const bool in = holds(at) && isIn(faces, plane_.place(at, 0.0));
            if (in && !inside) from = places[i];
            if (!in && inside) add(lines, origin, from, places[i]);
            inside = in;
        }
        if (inside) add(lines, origin, from, places.back());
    }

    /// Adds a line across what of @p face is cut: in the middle of it, or, where that is between
    /// two parts of it, in the middle of one of the curves round it.
    void acrossOnce(const std::vector<Side>& sides, const FaceDomain& face,
                    std::vector<std::pair<Vec2, Vec2>>& lines, std::string& problem) const {
        std::vector<Side> round = sidesOf({&face});
        for (Side& side : sidesOf(flush_)) {
            if (isIn({&face}, plane_.place(middleOf(side.piece), 0.0))) {
                round.push_back(std::move(side));
            }
        }
        if (!flush_.empty()) {
            round.erase(std::remove_if(round.begin(), round.end(),
                                       [&](const Side& side) { return !isBeside(side.piece); }),
                        round.end());
        }
        if (round.empty()) return;
        double least = round.front().least, most = round.front().most;
        for (const Side& side : round) {
            least = std::min(least, side.least);
            most = std::max(most, side.most);
        }
        std::vector<double> places{0.5 * (least + most)};
        for (const Side& side : round) places.push_back(0.5 * (side.least + side.most));
        const std::size_t before = lines.size();
        for (const double place : places) {
            across(sides, place, {&face}, lines, problem);
            if (lines.size() > before) return;
        }
    }

    void add(std::vector<std::pair<Vec2, Vec2>>& lines, const Vec3& origin, double from,
             double to) const {
        if (!(to - from > kShortest * tolerance_.linear)) return;
        const Vec3 a = origin + along() * from;
        const Vec3 b = origin + along() * to;
        lines.push_back({{a.x, a.y}, {b.x, b.y}});
    }

    void meet(const FlatPiece& piece, const Vec3& origin, std::vector<double>& places,
              std::string& problem) const {
        const BoundingBox box = curveBounds(*piece.curve, piece.lo, piece.hi);
        const double middle = (box.center() - origin).dot(along());
        const double reach = box.diagonal() + tolerance_.linear;
        const geo::LineCurve line(origin, along());
        const auto met = geo::intersect::intersect(line, {middle - reach, middle + reach},
                                                   *piece.curve, {piece.lo, piece.hi}, tolerance_);
        if (!met.problem.empty() && problem.empty()) problem = "hatching: " + met.problem;
        for (const auto& p : met.points) places.push_back(p.tA);
        for (const auto& o : met.overlaps) {
            places.push_back(o.onA.min);
            places.push_back(o.onA.max);
        }
    }

    ViewPlane plane_;
    ModelTolerance tolerance_;
    std::vector<const FaceDomain*> faces_;  ///< of what is left
    std::vector<const FaceDomain*> flush_;  ///< of the body as it was
};

/// What is behind the plane of a section, of one body.
struct Behind {
    std::vector<std::unique_ptr<topo::Solid>> cut;  ///< where it goes through
    const topo::Solid* whole = nullptr;             ///< where all of it is behind
    std::string problem;
};

Behind behind(const topo::Solid& body, const ViewPlane& plane) {
    Behind left;
    const auto reach = reachAlong(body, plane.toViewer);
    const auto wide = reachAlong(body, plane.right);
    const auto tall = reachAlong(body, plane.up);
    if (!reach || !wide || !tall) {
        left.problem = "a body has no size";
        return left;
    }
    const double from = plane.origin.dot(plane.toViewer);
    const double x = plane.origin.dot(plane.right);
    const double y = plane.origin.dot(plane.up);
    const double size = std::hypot(reach->second - reach->first, wide->second - wide->first,
                                   tall->second - tall->first);
    const double near = kInPlane * ModelTolerance::forExtent(size).linear;
    if (reach->second <= from + near) {
        left.whole = &body;
        return left;
    }
    if (reach->first >= from - near) return left;

    const double past = kPast * size;
    geo::Frame frame;
    frame.origin =
        plane.origin + plane.right * (wide->first - past - x) + plane.up * (tall->first - past - y);
    frame.x = plane.right;
    frame.y = plane.up;
    frame.z = plane.toViewer;
    const auto block =
        makeBox(frame, wide->second - wide->first + 2.0 * past,
                tall->second - tall->first + 2.0 * past, reach->second - from + past);
    if (block == nullptr) {
        left.problem = "a body has no size";
        return left;
    }
    for (topo::Face& face : block->faces()) {
        const bool isPlane = face.topoId.tag() == "box/bottom";
        face.topoId = topo::TopologyID::make("section", isPlane ? "plane" : face.topoId.tag());
    }
    BooleanResult result = combine(body, *block, BooleanType::Subtract);
    if (result.outcome == BooleanOutcome::Made) {
        left.cut = std::move(result.bodies);
        std::vector<topo::Solid*> bodies;
        std::transform(left.cut.begin(), left.cut.end(), std::back_inserter(bodies),
                       [](const auto& one) { return one.get(); });
        nameApart(bodies);
    } else if (result.outcome != BooleanOutcome::Empty) {
        left.problem = result.reason.empty() ? "a body could not be cut" : result.reason;
    }
    return left;
}

}  // namespace

LineDrawing drawn(const std::vector<const topo::Solid*>& bodies, const ViewProjection& view) {
    LineDrawing drawing;
    const Prepared all = prepared(bodies);
    drawing.problem = all.problem;
    if (!all.problem.empty()) return drawing;
    const ViewLines lines = linesOf(all.bodies, ViewPlane(view), all.tolerance);
    drawing.problem = lines.problem;
    drawing.edges.reserve(lines.lines.size());
    for (const ViewLine& line : lines.lines) drawing.edges.push_back(lineOf(line));
    return drawing;
}

SectionDrawing drawnCut(const std::vector<const topo::Solid*>& bodies, const Vec3& point,
                        const Vec3& normal, double spacing) {
    SectionDrawing section;
    section.view.origin = point;
    section.view.dir = normal * -1.0;
    const double length = normal.length();
    section.view.up = std::abs(normal.z) < 0.9 * length ? Vec3(0.0, 0.0, 1.0) : Vec3(0.0, 1.0, 0.0);
    if (!(length > 0.0) || !std::isfinite(length) || !std::isfinite(point.length())) {
        section.problem = "the plane of the section has no direction or place";
        return section;
    }
    const ViewPlane plane(section.view);

    std::vector<Behind> left;
    std::vector<const topo::Solid*> solids;
    std::vector<std::size_t> owner;  // of each of solids, by its place in bodies
    const Prepared before = prepared(bodies);
    section.problem = before.problem;
    if (!section.problem.empty()) return section;
    for (std::size_t b = 0; b < bodies.size(); ++b) {
        left.push_back(behind(*bodies[b], plane));
        const Behind& one = left.back();
        if (!one.problem.empty()) {
            section.problem = one.problem;
            return section;
        }
        if (one.whole != nullptr) solids.push_back(one.whole);
        for (const auto& solid : one.cut) solids.push_back(solid.get());
        owner.resize(solids.size(), b);
    }

    const Prepared all = prepared(solids);
    section.problem = all.problem;
    if (!section.problem.empty()) return section;

    std::vector<Cut> cuts;
    for (std::size_t b = 0; b < bodies.size(); ++b) {
        std::vector<const Operand*> own;
        for (std::size_t k = 0; k < solids.size(); ++k) {
            if (owner[k] == b && !left[b].cut.empty()) own.push_back(&all.bodies[k]);
        }
        cuts.emplace_back(own, before.bodies[b], plane, all.tolerance);
    }

    const ViewLines lines = linesOf(all.bodies, plane, all.tolerance);
    section.problem = lines.problem;
    for (const ViewLine& line : lines.lines) {
        if (!line.visible) continue;
        const std::size_t body = owner[line.body];
        section.edges.push_back(lineOf(line));
        section.edges.back().body = body;
        section.edges.back().onCut =
            line.edge != nullptr && cuts[body].isRound(line.edge, line.piece);
    }
    for (std::size_t b = 0; b < cuts.size(); ++b) {
        if (cuts[b].empty()) continue;
        for (ProjectedEdge& line : cuts[b].besideFlush()) {
            line.body = b;
            section.edges.push_back(std::move(line));
        }
        auto across = cuts[b].hatch(spacing, section.problem);
        section.cuts = section.cuts || cuts[b].goesThrough();
        section.hatch.insert(section.hatch.end(), across.begin(), across.end());
    }
    return section;
}

}  // namespace hz::model::exact
