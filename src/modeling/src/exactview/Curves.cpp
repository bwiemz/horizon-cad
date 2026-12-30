#include "Curves.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../exactboolean/Extents.h"
#include "../exactboolean/Probe.h"
#include "Close.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Outline.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/HoleCallout.h"
#include "horizon/modeling/Naming.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Faces whose normals are closer than this go over into one another: a degree.
constexpr double kSmoothTurn = 1.0 * math::kDegToRad;
/// Where along an edge that is asked.
constexpr std::array<double, 3> kSmoothPlaces = {0.17, 0.5, 0.83};
/// Curves that stay within so many tolerances of one another are one where it cannot be told
/// otherwise: a fitted curve stands off by up to one.
constexpr double kClose = 4.0;
/// Two curves that meet run along one another there where they are as close still so much of the
/// one farther on.
constexpr double kAlong = 0.01;
constexpr std::array<double, 2> kBothWays = {1.0, -1.0};
/// The count of a face's outlines begins at this angle.
constexpr double kCountFrom = -157.5 * math::kDegToRad;
/// What a face leans to the viewer by less than this is rounding.
constexpr double kLevel = 1e-12;

Vec3 outward(const topo::Face& face, const Vec2& uv) {
    return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
}

/// How much a face looks at the viewer at a place, and by how much more a step from there.
struct Lean {
    double here = 0.0, more = 0.0;
};

/// That of @p face at its place @p uv, for a step of @p reach along @p into, a unit direction in
/// it.
Lean leanAt(const topo::Face& face, const Vec2& uv, const Vec3& into, const Vec3& toViewer,
            double reach) {
    const geo::Surface& surface = *face.exactSurface;
    const auto lean = [&](const Vec2& at) { return outward(face, at).dot(toViewer); };
    Lean at{lean(uv), 0.0};
    const geo::SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
    const double uu = d.du.dot(d.du);
    const double vv = d.dv.dot(d.dv);
    const double both = d.du.dot(d.dv);
    const double area = uu * vv - both * both;
    if (!(area > 1e-20 * uu * vv)) return at;
    const double a = into.dot(d.du);
    const double b = into.dot(d.dv);
    const Vec2 by = Vec2((a * vv - b * both) / area, (b * uu - a * both) / area) * reach;
    // Past the end of a surface there is nothing: there, how it changes up to its end.
    const auto isOn = [](double x, const geo::Interval& range, bool periodic) {
        return periodic || (x >= range.min && x <= range.max);
    };
    const Vec2 on = uv + by;
    const bool goesOn = isOn(on.x, surface.uRange(), surface.periodicU()) &&
                        isOn(on.y, surface.vRange(), surface.periodicV());
    at.more = goesOn ? lean(on) - at.here : at.here - lean(uv - by);
    return at;
}

/// How much @p face looks at the viewer beside its place @p uv, a step from there along @p into, a
/// unit direction in it: above 0 where it does, below where it looks away, 0 where it is seen edge
/// on. Where it turns from the viewer within the tolerance of @p uv it is what comes after that.
double leanOf(const topo::Face& face, const Vec2& uv, const Vec3& into, const Vec3& toViewer,
              double tolerance) {
    // Where a B-spline has three control points in a row or more it is all but flat, and bends
    // farther off: the last step is less than a hundredth of the part (a tolerance is 1e-7 of it).
    constexpr std::array<double, 5> kFarther = {1.0, 10.0, 100.0, 1e3, 1e4};
    constexpr double kStep = 4.0;  // tolerances
    for (const double farther : kFarther) {
        const Lean at = leanAt(face, uv, into, toViewer, kStep * farther * tolerance);
        const double change = at.more / kStep;
        const double lead = std::abs(at.here) > std::abs(change) ? at.here : change;
        if (std::abs(lead) > kLevel) return lead;
    }
    return 0.0;
}

/// leanOf() where @p face turns from the viewer so near @p uv that it is taken to do so there: what
/// comes after that.
double leanPast(const topo::Face& face, const Vec2& uv, const Vec3& into, const Vec3& toViewer,
                double tolerance) {
    constexpr double kStep = 16.0;  // tolerances
    const Lean at = leanAt(face, uv, into, toViewer, kStep * tolerance);
    const double lean = at.here + at.more;
    return std::abs(lean) > kLevel ? lean : 0.0;
}

/// The middle of a stretch that is not at a round part of it, where a knot is likely.
double middleOf(double a, double b) {
    return a + 0.4871 * (b - a);
}

/// A stretch of an edge, along which its faces look the same way.
struct Beside {
    double from = 0.0, to = 0.0;
    int own = 0, other = 0;  ///< how the faces of its half-edge and of that one's twin look

    bool like(const Beside& next) const { return own == next.own && other == next.other; }
};

/// A part of an outline that is in its face.
struct Kept {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0, to = 0.0;
    std::size_t line = 0;  ///< which of its face's outlines
    bool onSeam = false;   ///< whether it runs along a line that cuts the face open
};

class Finder {
public:
    Finder(const Operand& part, const ViewPlane& plane, const math::ModelTolerance& tolerance)
        : part_(part),
          plane_(plane),
          tolerance_(tolerance),
          cuts_(part.edges.size()),
          alongEdge_(part.faces.size()) {
        for (std::size_t f = 0; f < part.faces.size(); ++f) places_[part.faces[f].face] = f;
    }

    ViewCurves find() {
        out_.edgeOn.assign(part_.faces.size(), 0);
        smooth_.reserve(part_.edges.size());
        inFace_.reserve(part_.edges.size());
        for (const EdgeDomain& edge : part_.edges) {
            inFace_.push_back(isBetweenFacets(edge) ? 1 : 0);
            smooth_.push_back(inFace_.back() != 0 || isSmoothEdge(edge) ? 1 : 0);
        }
        std::vector<ViewCurve> outlines;
        for (std::size_t f = 0; f < part_.faces.size(); ++f) addOutlines(f, outlines);
        for (std::size_t e = 0; e < part_.edges.size(); ++e) addEdge(e);
        for (ViewCurve& outline : outlines) out_.curves.push_back(std::move(outline));
        return std::move(out_);
    }

private:
    void note(const std::string& problem) {
        if (out_.problem.empty()) out_.problem = problem;
    }

    static bool onOneFace(const EdgeDomain& edge) {
        return edge.edge->halfEdge->face == edge.edge->halfEdge->twin->face;
    }

    /// Whether @p edge is between two facets of one round face, or two parts of one facet.
    static bool isBetweenFacets(const EdgeDomain& edge) {
        const std::string& own = edge.edge->halfEdge->face->topoId.tag();
        const std::string& other = edge.edge->halfEdge->twin->face->topoId.tag();
        if (own == other || own.find("/facet:") == std::string::npos ||
            other.find("/facet:") == std::string::npos) {
            return false;
        }
        return withoutPiece(logicalFace(own)) == withoutPiece(logicalFace(other));
    }

    /// Whether the faces beside @p edge go over into one another all along it.
    bool isSmoothEdge(const EdgeDomain& edge) const {
        const topo::HalfEdge& own = *edge.edge->halfEdge;
        return std::all_of(kSmoothPlaces.begin(), kSmoothPlaces.end(), [&](double part) {
            const double t = edge.lo + part * (edge.hi - edge.lo);
            const Vec3 a = outward(*own.face, placeOn(own, t, tolerance_.linear).uv);
            const Vec3 b = outward(*own.twin->face, placeOn(*own.twin, t, tolerance_.linear).uv);
            return std::atan2(a.cross(b).length(), a.dot(b)) <= kSmoothTurn;
        });
    }

    /// Whether @p e is a line on one face, there to cut it open and no edge of the part.
    bool isSeam(std::size_t e) const { return smooth_[e] != 0 && onOneFace(part_.edges[e]); }

    /// Where the point of face @p f at @p uv is. A seam of it is no border: it is inside there, and
    /// @p onSeam is set.
    Where whereIn(std::size_t f, const Vec2& uv, bool& onSeam) const {
        const FaceDomain& face = part_.faces[f];
        const Where where = pointInFace(face, uv, tolerance_.linear);
        if (where != Where::On) return where;
        const Vec3 point = face.face->exactSurface->evaluate(uv.x, uv.y);
        for (const int e : part_.edgesOf[f]) {
            const EdgeDomain& edge = part_.edges[static_cast<std::size_t>(e)];
            const double own = tolerance_.effective(edge.edge->tolerance);
            if (!grown(edge.bounds, own).contains(point)) continue;
            if (nearestOn(*edge.edge->exactCurve, edge.lo, edge.hi, point).distance > own) continue;
            if (!isSeam(static_cast<std::size_t>(e))) return Where::On;
            onSeam = true;
        }
        return onSeam ? Where::Inside : Where::On;
    }

    /// Whether @p next, which runs along a seam, is one of @p kept: a B-spline surface that closes
    /// on itself has such an outline at both its ends.
    bool isThere(const Kept& next, const std::vector<Kept>& kept) const {
        const Vec3 middle = next.curve->evaluate(middleOf(next.from, next.to));
        return std::any_of(kept.begin(), kept.end(), [&](const Kept& other) {
            return other.onSeam && other.line != next.line &&
                   nearestOn(*other.curve, other.from, other.to, middle).distance <=
                       2.0 * tolerance_.linear;
        });
    }

    /// Where two curves in space meet: the parameters of each.
    struct Met {
        std::vector<double> a, b;
    };

    /// Where @p a and @p b meet, and where they begin and end to run together, within @p near.
    /// Where they run along one another from there on, or it cannot be told whether they cross or
    /// run together, also where they come close and part again: a place too many does no harm.
    Met meet(const std::shared_ptr<const geo::Curve3>& a, const geo::Interval& onA,
             const std::shared_ptr<const geo::Curve3>& b, const geo::Interval& onB,
             const math::ModelTolerance& near) const {
        Met all;
        const auto met = geo::intersect::intersect(*a, onA, *b, onB, near);
        for (const auto& p : met.points) {
            all.a.push_back(p.tA);
            all.b.push_back(p.tB);
        }
        for (const auto& o : met.overlaps) {
            all.a.insert(all.a.end(), {o.onA.min, o.onA.max});
            all.b.insert(all.b.end(), {o.onB.min, o.onB.max});
        }
        const double close = kClose * near.linear;
        const auto runOn = [&](const auto& p) {
            return std::any_of(kBothWays.begin(), kBothWays.end(), [&](double way) {
                const double t = p.tA + way * kAlong * (onA.max - onA.min);
                return t >= onA.min && t <= onA.max &&
                       nearestOn(*b, onB.min, onB.max, a->evaluate(t)).distance <= close;
            });
        };
        if (met.problem.empty() && std::none_of(met.points.begin(), met.points.end(), runOn)) {
            return all;
        }
        const auto cutTo = [](const std::shared_ptr<const geo::Curve3>& curve,
                              const geo::Interval& range) {
            FlatPiece piece;
            piece.curve = curve;
            if (curve->kind() == geo::CurveKind::Nurbs) {
                piece.curve = curve->toNurbs(range.min, range.max);
            }
            piece.lo = range.min;
            piece.hi = range.max;
            return piece;
        };
        for (const CloseStretch& one : closeStretches(cutTo(a, onA), cutTo(b, onB), close)) {
            all.a.insert(all.a.end(), {one.from, one.to});
            all.b.insert(all.b.end(), {one.otherFrom, one.otherTo});
        }
        return all;
    }

    /// Where each of @p outlines, of one face, meets another: past that the face may look the other
    /// way beside it.
    std::vector<std::vector<double>> crossings(const std::vector<geo::Outline>& outlines) const {
        std::vector<std::vector<double>> at(outlines.size());
        std::vector<math::BoundingBox> reach;
        reach.reserve(outlines.size());
        for (const geo::Outline& one : outlines) {
            reach.push_back(grown(curveBounds(*one.curve, one.t0, one.t1), tolerance_.linear));
        }
        for (std::size_t i = 0; i < outlines.size(); ++i) {
            for (std::size_t k = i + 1; k < outlines.size(); ++k) {
                const geo::Outline& one = outlines[i];
                const geo::Outline& other = outlines[k];
                const bool areLines = one.curve->kind() == geo::CurveKind::Line &&
                                      other.curve->kind() == geo::CurveKind::Line;
                if (areLines || !reach[i].intersects(reach[k])) continue;
                const Met met = meet(one.curve, {one.t0, one.t1}, other.curve, {other.t0, other.t1},
                                     tolerance_);
                at[i].insert(at[i].end(), met.a.begin(), met.a.end());
                at[k].insert(at[k].end(), met.b.begin(), met.b.end());
            }
        }
        return at;
    }

    /// The parts of @p outline, the one numbered @p line of the face @p f, that are inside the
    /// face, cut at the places @p at too. The edges of the face that it meets are cut there.
    void addKept(std::size_t f, std::size_t line, const geo::Outline& outline,
                 std::vector<double> at, std::vector<Kept>& kept) {
        const FaceDomain& face = part_.faces[f];
        const math::BoundingBox reach = curveBounds(*outline.curve, outline.t0, outline.t1);
        for (const int e : part_.edgesOf[f]) {
            const auto place = static_cast<std::size_t>(e);
            const EdgeDomain& edge = part_.edges[place];
            if (isSeam(place)) continue;
            // They pass as far from one another as the edge stands off its face, and the outline.
            math::ModelTolerance near = tolerance_;
            near.linear = tolerance_.effective(edge.edge->tolerance) + 0.1 * tolerance_.linear;
            if (!reach.intersects(grown(edge.bounds, near.linear))) continue;
            const Met met = meet(outline.curve, {outline.t0, outline.t1}, edge.edge->exactCurve,
                                 {edge.lo, edge.hi}, near);
            at.insert(at.end(), met.a.begin(), met.a.end());
            cuts_[place].insert(cuts_[place].end(), met.b.begin(), met.b.end());
        }
        std::sort(at.begin(), at.end());
        const bool turns = outline.closed && outline.curve->periodic();
        if (turns && !at.empty()) {
            at.push_back(at.front() + (outline.t1 - outline.t0));
        } else {
            at.insert(at.begin(), outline.t0);
            at.push_back(outline.t1);
        }
        for (std::size_t i = 0; i + 1 < at.size(); ++i) {
            const double from = at[i];
            const double to = at[i + 1];
            if (!isLong(*outline.curve, from, to)) continue;
            double middle = middleOf(from, to);
            if (turns && middle > outline.t1) middle -= outline.t1 - outline.t0;
            Kept next{outline.curve, from, to, line, false};
            const Where where =
                whereIn(f, outline.at(*face.face->exactSurface, middle), next.onSeam);
            if (where == Where::On) alongEdge_[f].push_back(next);
            if (where != Where::Inside) continue;
            if (next.onSeam && isThere(next, kept)) continue;
            kept.push_back(std::move(next));
        }
    }

    /// Whether @p curve goes farther than the tolerance from @p from to @p to.
    bool isLong(const geo::Curve3& curve, double from, double to) const {
        if (!(to > from)) return false;
        const Vec3 a = curve.evaluate(from);
        const auto apart = [&](double t) { return (curve.evaluate(t) - a).length(); };
        return apart(to) > tolerance_.linear || apart(middleOf(from, to)) > tolerance_.linear;
    }

    void addOutlines(std::size_t f, std::vector<ViewCurve>& outlines) {
        const FaceDomain& face = part_.faces[f];
        const geo::Surface& surface = *face.face->exactSurface;
        const geo::Outlines found = geo::outlinesOf(surface, face.box, plane_.toViewer, tolerance_);
        if (!found.problem.empty()) {
            note("the outlines of face " + nameOf(*face.face) + ": " + found.problem);
        }
        out_.edgeOn[f] = found.edgeOn ? 1 : 0;
        std::vector<Kept> kept;
        std::vector<std::vector<double>> at = crossings(found.curves);
        for (std::size_t k = 0; k < found.curves.size(); ++k) {
            addKept(f, k, found.curves[k], std::move(at[k]), kept);
        }
        if (kept.empty()) return;
        const std::vector<int> numbers = numbered(f, found, kept);
        const std::size_t first = outlines.size();
        for (const Kept& part : kept) {
            const topo::TopologyID name = face.face->topoId.child("outline", numbers[part.line]);
            for (FlatPiece& piece :
                 flattened(part.curve, part.from, part.to, plane_, tolerance_.linear)) {
                ViewCurve curve;
                curve.piece = std::move(piece);
                curve.outlineOf = f;
                curve.source = name;
                curve.kind = ProjectedEdge::Kind::Silhouette;
                if (turnFrom(f, found.curves[part.line], curve)) {
                    outlines.push_back(std::move(curve));
                }
            }
        }
        std::map<std::string, std::vector<ViewCurve*>> named;
        for (std::size_t i = first; i < outlines.size(); ++i) {
            named[outlines[i].source.tag()].push_back(&outlines[i]);
        }
        for (const auto& [_, parts] : named) {
            const double span = spanOf(parts);
            for (ViewCurve* part : parts) part->span = span;
        }
    }

    /// How far apart the ends of the outline of which @p parts is all are in space, or in the view
    /// where it bends but is seen edge on; 0 where it bends in the view.
    static double spanOf(const std::vector<ViewCurve*>& parts) {
        const auto isStraight = [](const ViewCurve* c) {
            return c->piece.curve->kind() == geo::CurveKind::Line;
        };
        if (!std::all_of(parts.begin(), parts.end(), isStraight)) return 0.0;
        const bool isFolded = std::any_of(parts.begin(), parts.end(),
                                          [](const ViewCurve* c) { return c->piece.folded; });
        std::vector<Vec3> ends;
        ends.reserve(2 * parts.size());
        for (const ViewCurve* c : parts) {
            for (const double at : {c->piece.lo, c->piece.hi}) {
                ends.push_back(isFolded ? c->piece.curve->evaluate(at) : c->piece.placeAt(at));
            }
        }
        double span = 0.0;
        for (std::size_t i = 0; i < ends.size(); ++i) {
            for (std::size_t j = i + 1; j < ends.size(); ++j) {
                span = std::max(span, (ends[j] - ends[i]).length());
            }
        }
        return span;
    }

    /// The number of each of @p found, those of the face @p f, of which @p kept is left: its place
    /// among all that the surface has, however little of that is in the face. So an outline keeps
    /// its number when a cut takes another of its face away, and what a sheet has on the one that
    /// went is lost, and is said to be, where it would have moved to the one that is left.
    std::vector<int> numbered(std::size_t f, const geo::Outlines& found,
                              const std::vector<Kept>& kept) const {
        const FaceDomain& face = part_.faces[f];
        const geo::Surface& surface = *face.face->exactSurface;
        const auto isAllOf = [](const geo::Interval& range, const geo::Interval& of) {
            const double room = 1e-9 * (of.max - of.min);
            return range.min <= of.min + room && range.max >= of.max - room;
        };
        // Those of a typed surface are found whole, or are straight.
        if (surface.kind() != geo::SurfaceKind::Nurbs ||
            (isAllOf(face.box.u, surface.uRange()) && isAllOf(face.box.v, surface.vRange()))) {
            return placesOf(f, found.curves);
        }
        const geo::Outlines whole = geo::outlinesOf(surface, {surface.uRange(), surface.vRange()},
                                                    plane_.toViewer, tolerance_);
        const std::vector<int> places = placesOf(f, whole.curves);
        std::vector<int> numbers(found.curves.size(), 0);
        int next = static_cast<int>(places.size());
        for (const Kept& part : kept) {
            if (numbers[part.line] != 0) continue;
            const Vec3 middle = part.curve->evaluate(middleOf(part.from, part.to));
            double nearest = 10.0 * tolerance_.linear;
            for (std::size_t k = 0; k < whole.curves.size(); ++k) {
                const geo::Outline& other = whole.curves[k];
                const double away = nearestOn(*other.curve, other.t0, other.t1, middle).distance;
                if (!(away < nearest)) continue;
                nearest = away;
                numbers[part.line] = places[k];
            }
            if (numbers[part.line] == 0) numbers[part.line] = ++next;
        }
        return numbers;
    }

    /// The place of each of @p outlines, of the surface of the face @p f, from 1 on: by the way
    /// the surface looks at its middle, and those that close last, the longest first.
    std::vector<int> placesOf(std::size_t f, const std::vector<geo::Outline>& outlines) const {
        struct Line {
            bool closed = false;
            double by = 0.0;  ///< the angle of the way, from kCountFrom on, or less its length
            std::size_t line = 0;
        };
        const topo::Face& face = *part_.faces[f].face;
        std::vector<Line> order;
        order.reserve(outlines.size());
        for (std::size_t k = 0; k < outlines.size(); ++k) {
            const geo::Outline& outline = outlines[k];
            Line line{outline.closed, 0.0, k};
            if (outline.closed) {
                // In the parameter, as near as that is to a length.
                const double speed =
                    outline.curve->derivatives(middleOf(outline.t0, outline.t1)).d1.length();
                line.by = -(outline.t1 - outline.t0) * speed;
            } else {
                const double middle = 0.5 * (outline.t0 + outline.t1);
                const Vec3 way =
                    plane_.flatWay(outward(face, outline.at(*face.exactSurface, middle)));
                line.by = std::atan2(way.y, way.x) - kCountFrom;
                if (line.by < 0.0) line.by += math::kTwoPi;
            }
            order.push_back(line);
        }
        std::sort(order.begin(), order.end(), [](const Line& a, const Line& b) {
            if (a.closed != b.closed) return b.closed;
            return a.by < b.by;
        });
        // Those that rounding alone tells apart, by their places in the surface's own list.
        for (std::size_t i = 0; i < order.size();) {
            std::size_t end = i + 1;
            while (end < order.size() && order[end].closed == order[i].closed &&
                   order[end].by - order[end - 1].by <=
                       1e-9 * std::max(1.0, std::abs(order[i].by))) {
                ++end;
            }
            std::sort(order.begin() + static_cast<std::ptrdiff_t>(i),
                      order.begin() + static_cast<std::ptrdiff_t>(end),
                      [](const Line& a, const Line& b) { return a.line < b.line; });
            i = end;
        }
        std::vector<int> places(outlines.size(), 0);
        for (std::size_t i = 0; i < order.size(); ++i) {
            places[order[i].line] = static_cast<int>(i) + 1;
        }
        return places;
    }

    static double wrapped(const geo::Outline& outline, double t) {
        return outline.closed && t > outline.t1 ? t - (outline.t1 - outline.t0) : t;
    }

    /// On which side of @p curve, a piece of @p outline of the face @p f, the face looks at the
    /// viewer, and whether the material covers it. False where it does on neither, as at the end
    /// of a flat part that is seen edge on and beyond which the face looks away.
    bool turnFrom(std::size_t f, const geo::Outline& outline, ViewCurve& curve) const {
        const topo::Face& face = *part_.faces[f].face;
        const double t = middleOf(curve.piece.from, curve.piece.to);
        const Vec2 uv = outline.at(*face.exactSurface, wrapped(outline, t));
        const Vec3 along = curve.piece.space->derivatives(t).d1;
        const Vec3 normal = outward(face, uv);
        const Vec3 across = normal.cross(along / along.length());
        const auto lean = [&](const Vec3& into) {
            return leanOf(face, uv, into, plane_.toViewer, tolerance_.linear);
        };
        const double one = lean(across);
        const double two = lean(-across);
        if (!(std::max(one, two) > 0.0)) return false;
        // A face that looks at the viewer keeps its left and right.
        const bool onLeft = one > two;
        (onLeft ? curve.left : curve.right) = f;
        // The normal points off the face's image where the face bulges, and over it where it is
        // hollow.
        const Vec3 flat = plane_.flatWay(along);
        const double toLeft = flat.cross(plane_.flatWay(normal)).z;
        curve.covered = (toLeft > 0.0) == onLeft;
        return true;
    }

    void addEdge(std::size_t e) {
        const EdgeDomain& edge = part_.edges[e];
        if (isSeam(e)) return;
        const geo::Curve3& curve = *edge.edge->exactCurve;
        std::vector<double>& at = cuts_[e];
        std::sort(at.begin(), at.end());
        std::vector<Beside> stretches;
        double from = edge.lo;
        at.push_back(edge.hi);
        for (const double to : at) {
            if (!isLong(curve, from, to)) continue;
            Beside next{from, to, looksAt(*edge.edge->halfEdge, middleOf(from, to)),
                        looksAt(*edge.edge->halfEdge->twin, middleOf(from, to))};
            from = to;
            if (!stretches.empty() && stretches.back().like(next)) {
                stretches.back().to = to;
            } else {
                stretches.push_back(next);
            }
        }
        if (stretches.empty()) return;
        stretches.back().to = edge.hi;
        // Round the start of a closed one.
        if (stretches.size() > 1 && edge.atLo == edge.atHi && curve.periodic() &&
            stretches.front().like(stretches.back())) {
            stretches.back().to = stretches.front().to + (edge.hi - edge.lo);
            stretches.erase(stretches.begin());
        }
        for (const Beside& beside : stretches) addStretch(e, beside);
    }

    /// How the face of @p side looks beside it at @p t of its edge.
    int looksAt(const topo::HalfEdge& side, double t) const {
        const std::size_t f = faceOf(side);
        if (out_.edgeOn[f] != 0) return 0;
        const EdgePlace at = placeOn(side, t, tolerance_.linear);
        const Vec3 into = outward(*side.face, at.uv).cross(at.along);
        // An outline that runs along the edge is the edge, which has beside it what is past that.
        const double near = kClose * tolerance_.effective(side.edge->tolerance);
        const bool isOutline =
            std::any_of(alongEdge_[f].begin(), alongEdge_[f].end(), [&](const Kept& one) {
                return nearestOn(*one.curve, one.from, one.to, at.point).distance <= near;
            });
        const double lean = (isOutline ? leanPast : leanOf)(*side.face, at.uv, into,
                                                            plane_.toViewer, tolerance_.linear);
        return lean > 0.0 ? 1 : lean < 0.0 ? -1 : 0;
    }

    std::size_t faceOf(const topo::HalfEdge& side) const { return places_.at(side.face); }

    void addStretch(std::size_t e, const Beside& beside) {
        const EdgeDomain& edge = part_.edges[e];
        const topo::HalfEdge& own = *edge.edge->halfEdge;
        // A face is on the left of its half-edge, and the view keeps left and right of one that
        // looks at the viewer.
        const bool onward = edge.edge->curveEnd > edge.edge->curveStart;
        const std::optional<std::size_t> one =
            beside.own > 0 ? std::optional(faceOf(own)) : std::nullopt;
        const std::optional<std::size_t> two =
            beside.other > 0 ? std::optional(faceOf(*own.twin)) : std::nullopt;
        for (FlatPiece& piece :
             flattened(edge.edge->exactCurve, beside.from, beside.to, plane_, tolerance_.linear)) {
            ViewCurve curve;
            curve.piece = std::move(piece);
            curve.edge = edge.edge;
            curve.source = edge.edge->topoId;
            curve.left = onward ? one : two;
            curve.right = onward ? two : one;
            if (inFace_[e] != 0 && !curve.bounds()) continue;
            if (smooth_[e] != 0) {
                curve.kind =
                    curve.bounds() ? ProjectedEdge::Kind::Silhouette : ProjectedEdge::Kind::Tangent;
            }
            out_.curves.push_back(std::move(curve));
        }
    }

    const Operand& part_;
    const ViewPlane& plane_;
    const math::ModelTolerance tolerance_;
    std::vector<std::vector<double>> cuts_;     ///< of each edge, where an outline meets it
    std::vector<char> smooth_, inFace_;         ///< of each edge
    std::vector<std::vector<Kept>> alongEdge_;  ///< of each face, what of its outlines is an edge
    std::unordered_map<const topo::Face*, std::size_t> places_;
    ViewCurves out_;
};

/// The place on the course of @p side on its face nearest @p point, which the edge has a part
/// @p part of the way along: @p inStep, where the course goes in step with the edge.
Vec2 nearestOnCourse(const topo::HalfEdge& side, const Vec3& point, double part, const Vec2& inStep,
                     double tolerance) {
    const geo::Surface& surface = *side.face->exactSurface;
    const double near = 2.0 * std::max(tolerance, side.edge->tolerance);
    const auto apart = [&](const Vec2& uv) {
        return (surface.evaluate(uv.x, uv.y) - point).length();
    };
    double best = apart(inStep);
    if (best <= near) return inStep;
    // It goes the same way as the edge, at a pace of its own: the nearest of some places along it,
    // and of those between its neighbours, by thirds.
    constexpr int kPlaces = 64;
    constexpr int kThirds = 60;
    const auto at = [&](double p) {
        return side.pcurve->evaluate(side.pcurveStart + p * (side.pcurveEnd - side.pcurveStart));
    };
    double middle = part;
    for (int i = 0; i <= kPlaces; ++i) {
        const double p = static_cast<double>(i) / kPlaces;
        const double d = apart(at(p));
        if (d < best) {
            best = d;
            middle = p;
        }
    }
    double lo = std::max(0.0, middle - 1.0 / kPlaces);
    double hi = std::min(1.0, middle + 1.0 / kPlaces);
    for (int i = 0; i < kThirds; ++i) {
        const double a = lo + (hi - lo) / 3.0;
        const double b = hi - (hi - lo) / 3.0;
        if (apart(at(a)) < apart(at(b))) {
            hi = b;
        } else {
            lo = a;
        }
    }
    return at(0.5 * (lo + hi));
}

}  // namespace

EdgePlace placeOn(const topo::HalfEdge& side, double t, double tolerance) {
    const topo::Edge& edge = *side.edge;
    const double run = edge.curveEnd - edge.curveStart;
    double part = (t - edge.curveStart) / run;
    if (part > 1.0) part -= 1.0;  // round the start of a closed one
    if (part < 0.0) part += 1.0;
    const bool own = edge.halfEdge == &side;
    if (!own) part = 1.0 - part;
    EdgePlace at;
    const geo::CurveDerivatives d = edge.exactCurve->derivatives(t);
    at.point = d.point;
    const double fast = d.d1.length();
    if (fast > 0.0) at.along = d.d1 / ((run > 0.0) == own ? fast : -fast);
    const double from = side.pcurveStart;
    const double to = side.pcurveEnd;
    const Vec2 inStep = side.pcurve->evaluate(from + part * (to - from));
    at.uv = nearestOnCourse(side, at.point, part, inStep, tolerance);
    return at;
}

ViewCurves curvesOf(const Operand& part, const ViewPlane& plane,
                    const math::ModelTolerance& tolerance) {
    return Finder(part, plane, tolerance).find();
}

}  // namespace hz::model::exact
