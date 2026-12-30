#include "horizon/modeling/EdgeProjection.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

#include "SketchSplines.h"
#include "exactview/Flat.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/MathUtils.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/DraftedCurve.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Naming.h"

namespace hz::model {

using math::Vec2;
using math::Vec3;

namespace {

std::shared_ptr<draft::DraftEntity> nothing(std::string* why, const char* reason) {
    if (why != nullptr) *why = reason;
    return nullptr;
}

/// The circle through @p a, @p b and @p c: its centre; nullopt when they are
/// in a line.
std::optional<Vec2> circumcentre(const Vec2& a, const Vec2& b, const Vec2& c) {
    const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    const double scale = std::max({(b - a).length(), (c - a).length(), 1e-300});
    if (std::abs(d) < 1e-12 * scale * scale) return std::nullopt;
    const double a2 = a.x * a.x + a.y * a.y;
    const double b2 = b.x * b.x + b.y * b.y;
    const double c2 = c.x * c.x + c.y * c.y;
    return Vec2((a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d,
                (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d);
}

/// The pieces of an edge, by their two ends, in order end to end: from an end of the chain, or, for
/// one that closes, round from the first; each with whether it is walked from its second end.
/// Nullopt when they are not one chain (a curve a Boolean cut in two).
std::optional<std::vector<std::pair<size_t, bool>>> chain(
    const std::vector<std::pair<Vec3, Vec3>>& pieces, double tolerance) {
    const auto same = [tolerance](const Vec3& a, const Vec3& b) {
        return (a - b).length() <= tolerance;
    };
    // Begin at an end the chain has only one piece at, if it has one.
    size_t first = 0;
    bool fromSecond = false;
    for (size_t i = 0; i < pieces.size(); ++i) {
        for (const bool second : {false, true}) {
            const Vec3& end = second ? pieces[i].second : pieces[i].first;
            int touching = 0;
            for (const auto& [a, b] : pieces)
                touching += (same(a, end) ? 1 : 0) + (same(b, end) ? 1 : 0);
            if (touching == 1) {
                first = i;
                fromSecond = second;
                i = pieces.size();  // found: stop looking
                break;
            }
        }
    }
    std::vector<bool> used(pieces.size(), false);
    std::vector<std::pair<size_t, bool>> order;
    Vec3 at = fromSecond ? pieces[first].second : pieces[first].first;
    for (size_t taken = 0; taken < pieces.size(); ++taken) {
        bool moved = false;
        for (size_t i = 0; i < pieces.size() && !moved; ++i) {
            if (used[i]) continue;
            const bool backwards = !same(pieces[i].first, at);
            if (backwards && !same(pieces[i].second, at)) continue;
            at = backwards ? pieces[i].first : pieces[i].second;
            used[i] = true;
            order.emplace_back(i, backwards);
            moved = true;
        }
        if (!moved) return std::nullopt;  // a piece not joined to the rest
    }
    return order;
}

/// @p points, along an edge from one end of it to the other, as a line where they lie along one:
/// between the two furthest apart along it. Null where they do not.
std::shared_ptr<draft::DraftEntity> asLine(const std::vector<Vec2>& points, double flat) {
    const Vec2 base = points.front();
    Vec2 far = base;
    for (const Vec2& p : points) {
        if ((p - base).length() > (far - base).length()) far = p;
    }
    const Vec2 along = (far - base).normalized();
    const bool straight = std::all_of(points.begin(), points.end(), [&](const Vec2& p) {
        const Vec2 off = p - base;
        return std::abs(off.x * along.y - off.y * along.x) <= flat;
    });
    if (!straight) return nullptr;
    double lo = 0.0;
    double hi = 0.0;
    for (const Vec2& p : points) {
        const double t = (p - base).dot(along);
        lo = std::min(lo, t);
        hi = std::max(hi, t);
    }
    return std::make_shared<draft::DraftLine>(base + along * lo, base + along * hi);
}

double angleAbout(const Vec2& centre, const Vec2& p) {
    return std::atan2(p.y - centre.y, p.x - centre.x);
}

/// One piece of an exact edge, and the corners it runs between, which its curve ends beside to
/// within the edge's tolerance.
struct Arc {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0;
    double to = 0.0;
    std::string tag;
    Vec3 first;
    Vec3 last;
};

/// The parameters @p arc is drawn through as a polyline, both ends among them, by its curve alone:
/// a circle or an ellipse at 32 to a turn, a line at its ends, anything else wherever it has turned
/// as far.
std::vector<double> stepsOf(const Arc& arc) {
    constexpr int kPerTurn = 32;
    std::vector<double> steps{arc.from};
    const geo::CurveKind kind = arc.curve->kind();
    if (kind == geo::CurveKind::Circle || kind == geo::CurveKind::Ellipse) {
        const double turns = std::abs(arc.to - arc.from) / (2.0 * math::kPi);
        const int count = std::max(2, static_cast<int>(std::ceil(turns * kPerTurn - 1e-9)));
        for (int k = 1; k < count; ++k) {
            steps.push_back(arc.from + (arc.to - arc.from) * static_cast<double>(k) / count);
        }
    } else if (kind != geo::CurveKind::Line) {
        const double most = std::cos(2.0 * math::kPi / kPerTurn);
        const auto along = [&](double t) { return arc.curve->derivatives(t).d1.normalized(); };
        // Halved while it turns by more than a chord may.
        const std::function<void(double, double, int)> halve = [&](double a, double b, int depth) {
            const double middle = 0.5 * (a + b);
            const Vec3 half = along(middle);
            const bool turns = along(a).dot(half) < most || along(b).dot(half) < most;
            if (depth > 0 && turns) {
                halve(a, middle, depth - 1);
                steps.push_back(middle);
                halve(middle, b, depth - 1);
            }
        };
        constexpr int kParts = 4;  // so that an S is not taken for a line
        for (int k = 0; k < kParts; ++k) {
            const double a = arc.from + (arc.to - arc.from) * k / kParts;
            const double b = arc.from + (arc.to - arc.from) * (k + 1) / kParts;
            if (k > 0) steps.push_back(a);
            halve(a, b, 7);
        }
    }
    steps.push_back(arc.to);
    return steps;
}

/// The polyline of @p arcs, end to end, on @p plane.
std::shared_ptr<draft::DraftEntity> polylineOf(const std::vector<Arc>& arcs, bool closed,
                                               const draft::SketchPlane& plane) {
    std::vector<Vec2> points;
    for (const Arc& arc : arcs) {
        std::vector<double> steps = stepsOf(arc);
        if (!points.empty()) steps.erase(steps.begin());  // where the last one ended
        for (const double t : steps) points.push_back(plane.worldToLocal(arc.curve->evaluate(t)));
    }
    if (closed) points.pop_back();  // a closed polyline joins its last point to its first
    return std::make_shared<draft::DraftPolyline>(points, closed);
}

/// A stretch of a curve on the sketch's plane, from one parameter to another, which is less where
/// the edge goes the other way.
struct Seen {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0;
    double to = 0.0;
};

/// A circle or an ellipse, by its centre and its two axes; none for another curve.
struct Oval {
    Vec3 centre;
    Vec3 along;  ///< of its longer axis, unit
    double major = 0.0;
    double minor = 0.0;
    bool isOne = false;
};

Oval ovalOf(const geo::Curve3& curve) {
    if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(&curve)) {
        return {circle->frame().origin, circle->frame().x, circle->radius(), circle->radius(),
                true};
    }
    if (const auto* ellipse = dynamic_cast<const geo::EllipseCurve*>(&curve)) {
        return {ellipse->frame().origin, ellipse->frame().x, ellipse->majorRadius(),
                ellipse->minorRadius(), true};
    }
    return {};
}

/// Whether all of @p stretches run along one circle or one ellipse, to within @p tolerance.
bool isOneOval(const std::vector<Seen>& stretches, double tolerance) {
    const Oval first = ovalOf(*stretches.front().curve);
    return first.isOne && std::all_of(stretches.begin(), stretches.end(), [&](const Seen& stretch) {
               const Oval other = ovalOf(*stretch.curve);
               return other.isOne && (other.centre - first.centre).length() <= tolerance &&
                      std::abs(other.major - first.major) <= tolerance &&
                      std::abs(other.minor - first.minor) <= tolerance &&
                      other.along.cross(first.along).length() * (first.major - first.minor) <=
                          tolerance;
           });
}

/// @p stretches, end to end, as what draws them exactly: a circle, an ellipse or a part of one
/// where they are all on it, else a spline.
std::shared_ptr<draft::DraftEntity> curveAlong(const std::vector<Seen>& stretches, bool closed,
                                               double tolerance) {
    if (isOneOval(stretches, tolerance)) {
        const Seen& first = stretches.front();
        double turned = 0.0;
        for (const Seen& stretch : stretches) turned += std::abs(stretch.to - stretch.from);
        if (closed) turned = math::kTwoPi;
        const double start = first.to > first.from ? first.from : first.from - turned;
        return draftedCurve(*first.curve, start, start + turned);
    }
    std::vector<geo::NurbsCurve> parts;
    parts.reserve(stretches.size());
    for (const Seen& stretch : stretches) {
        const auto part = stretch.curve->toNurbs(std::min(stretch.from, stretch.to),
                                                 std::max(stretch.from, stretch.to));
        if (!part) return nullptr;
        parts.push_back(stretch.from < stretch.to ? *part : exact::otherWay(*part));
    }
    const geo::NurbsCurve all = exact::endToEnd(parts);
    return draftedCurve(all, all.tMin(), all.tMax());
}

/// The corners an edge runs between, seen on the sketch's plane, and where its curve ends.
struct Corners {
    bool isClosed = false;
    double tolerance = 0.0;
    Vec2 start;
    Vec2 first;
    Vec2 end;
    Vec2 last;

    /// The corner of the end of the curve that @p p is; @p p where it is neither.
    Vec2 of(const Vec2& p) const {
        if (p.distanceTo(start) <= tolerance) return first;
        return p.distanceTo(end) <= tolerance ? last : p;
    }
};

/// @p drawn, what draws an edge, from corner to corner of it, where the edges beside it end too: a
/// curve that was fitted ends within its tolerance of them. (An arc goes on round its centre, as
/// near as that comes to them.)
std::shared_ptr<draft::DraftEntity> endedAt(const std::shared_ptr<draft::DraftEntity>& drawn,
                                            const Corners& corners) {
    if (corners.isClosed) return drawn;
    if (const auto* line = dynamic_cast<const draft::DraftLine*>(drawn.get())) {
        return std::make_shared<draft::DraftLine>(corners.of(line->start()),
                                                  corners.of(line->end()));
    }
    if (const auto* arc = dynamic_cast<const draft::DraftArc*>(drawn.get())) {
        return std::make_shared<draft::DraftArc>(
            arc->center(), arc->radius(),
            math::normalizeAngle(angleAbout(arc->center(), corners.of(arc->startPoint()))),
            math::normalizeAngle(angleAbout(arc->center(), corners.of(arc->endPoint()))));
    }
    if (const auto* along = dynamic_cast<const draft::DraftPolyline*>(drawn.get())) {
        std::vector<Vec2> points = along->points();
        points.front() = corners.of(points.front());
        points.back() = corners.of(points.back());
        return std::make_shared<draft::DraftPolyline>(points, false);
    }
    if (const auto* spline = dynamic_cast<const draft::DraftSpline*>(drawn.get())) {
        std::vector<Vec2> points = spline->controlPoints();
        points.front() = corners.of(points.front());
        points.back() = corners.of(points.back());
        if (auto ended = draft::DraftSpline::onKnots(points, spline->weights(), spline->degree(),
                                                     spline->knots())) {
            return ended;
        }
    }
    return drawn;
}

/// projectEdge() of an edge held as @p arcs of its exact curves.
std::shared_ptr<draft::DraftEntity> projectExact(std::vector<Arc> arcs,
                                                 const draft::SketchPlane& plane, ProjectedAs as,
                                                 std::string* why) {
    // By their names, so that a closed one begins where it did whatever order they are kept in.
    std::stable_sort(arcs.begin(), arcs.end(), [](const Arc& a, const Arc& b) {
        return a.tag.size() != b.tag.size() ? a.tag.size() < b.tag.size() : a.tag < b.tag;
    });
    std::vector<std::pair<Vec3, Vec3>> ends;
    math::BoundingBox box;
    for (const Arc& arc : arcs) {
        ends.emplace_back(arc.curve->evaluate(arc.from), arc.curve->evaluate(arc.to));
        for (const Vec3& p : {ends.back().first, ends.back().second,
                              arc.curve->evaluate(0.5 * (arc.from + arc.to))}) {
            box.expand(p);
        }
    }
    const double size = box.isValid() ? (box.max() - box.min()).length() : 0.0;
    const double tolerance = math::ModelTolerance::forExtent(size).linear;
    // Exact edges meet within the model's tolerance, not to the last digit as chords do.
    const auto order = chain(ends, 10.0 * tolerance);
    if (!order) return nothing(why, "is in pieces");
    std::vector<Arc> walked;
    walked.reserve(arcs.size());
    for (const auto& [k, backwards] : *order) {
        walked.push_back(arcs[k]);
        if (backwards) {
            std::swap(walked.back().from, walked.back().to);
            std::swap(walked.back().first, walked.back().last);
        }
    }
    const Vec3 start = walked.front().curve->evaluate(walked.front().from);
    const Vec3 end = walked.back().curve->evaluate(walked.back().to);
    const bool closed = size > 0.0 && (end - start).length() <= 10.0 * tolerance;

    // Each as the plane shows it, and the places where what is seen as a line turns back.
    const exact::ViewPlane view = exact::ViewPlane::ofSketch(plane);
    std::vector<Seen> stretches;
    std::vector<Vec2> turns;
    bool isStraight = true;
    for (const Arc& arc : walked) {
        std::vector<exact::FlatPiece> pieces = exact::flattened(
            arc.curve, std::min(arc.from, arc.to), std::max(arc.from, arc.to), view, tolerance);
        const bool isForward = arc.from < arc.to;
        if (!isForward) std::reverse(pieces.begin(), pieces.end());
        for (const exact::FlatPiece& piece : pieces) {
            const double from = isForward ? piece.lo : piece.hi;
            const double to = isForward ? piece.hi : piece.lo;
            const bool isLine = piece.curve->kind() == geo::CurveKind::Line;
            isStraight = isStraight && isLine;
            if (isLine) {
                for (const double t : {from, to}) {
                    const Vec3 at = piece.curve->evaluate(t);
                    turns.emplace_back(at.x, at.y);
                }
            }
            if (!stretches.empty() && stretches.back().curve == piece.curve) {
                stretches.back().to = to;
            } else {
                stretches.push_back({piece.curve, from, to});
            }
        }
    }
    if (stretches.empty()) return nothing(why, "is seen end on");
    const auto seen = [&plane](const Vec3& p) { return plane.worldToLocal(p); };
    const Corners corners{closed,      tolerance,
                          seen(start), seen(walked.front().first),
                          seen(end),   seen(walked.back().last)};
    if (isStraight) {
        if (auto line = asLine(turns, tolerance)) return endedAt(line, corners);
    }
    auto drawn = curveAlong(stretches, closed, tolerance);
    const bool isRound = dynamic_cast<const draft::DraftCircle*>(drawn.get()) != nullptr ||
                         dynamic_cast<const draft::DraftArc*>(drawn.get()) != nullptr;
    if (!drawn || (as != ProjectedAs::Curve && !isRound)) drawn = polylineOf(walked, closed, plane);
    return endedAt(drawn, corners);
}

}  // namespace

std::string wholeEdgeName(const std::string& tag) {
    return wholeFaceName(logicalEdge(tag));
}

std::shared_ptr<draft::DraftEntity> projectEdge(const topo::Solid& solid, const std::string& edge,
                                                const draft::SketchPlane& plane, std::string* why,
                                                ProjectedAs as) {
    return projectEdge(std::vector<const topo::Solid*>{&solid}, edge, plane, why, as);
}

std::shared_ptr<draft::DraftEntity> projectEdge(const std::vector<const topo::Solid*>& solids,
                                                const std::string& edge,
                                                const draft::SketchPlane& plane, std::string* why,
                                                ProjectedAs as) {
    // The edge that goes by the name; or its pieces, and those of a face flush with one that was
    // beside it.
    std::vector<const topo::Edge*> found;
    std::vector<const topo::Edge*> flush;
    bool isWhole = false;
    for (const topo::Solid* solid : solids) {
        for (const topo::Edge& e : solid->edges()) {
            const topo::HalfEdge* he = e.halfEdge;
            if (!e.alive || !e.topoId.isValid() || he == nullptr || he->origin == nullptr ||
                he->next == nullptr || he->next->origin == nullptr) {
                continue;
            }
            const std::string logical = logicalEdge(e.topoId.tag());
            isWhole = isWhole || logical == edge;
            if (wholeEdgeName(logical) == edge) {
                found.push_back(&e);
            } else if (isFlushEdge(e, edge)) {
                flush.push_back(&e);
            }
        }
    }
    if (!isWhole) found.insert(found.end(), flush.begin(), flush.end());
    if (found.empty()) return nothing(why, "is not there");
    // Those that are straight chords of one curve are drawn as that is.
    const auto isChord = [](const topo::Edge* e) {
        return e->analyticCurve != nullptr && e->exactCurve->kind() == geo::CurveKind::Line;
    };
    if (std::all_of(found.begin(), found.end(),
                    [](const topo::Edge* e) { return e->exactCurve != nullptr; }) &&
        !std::all_of(found.begin(), found.end(), isChord)) {
        std::vector<Arc> arcs;
        arcs.reserve(found.size());
        for (const topo::Edge* e : found) {
            arcs.push_back({e->exactCurve, e->curveStart, e->curveEnd, e->topoId.tag(),
                            e->halfEdge->origin->point, e->halfEdge->next->origin->point});
        }
        return projectExact(std::move(arcs), plane, as, why);
    }

    // The chords, by their two ends.
    std::vector<std::pair<Vec3, Vec3>> chords;
    bool round = false;  // an ideal curve under the chords: a circle's
    double size = 0.0;
    for (const topo::Edge* e : found) {
        chords.emplace_back(e->halfEdge->origin->point, e->halfEdge->next->origin->point);
        size = std::max(size, (chords.back().first - chords.back().second).length());
        if (e->analyticCurve != nullptr) round = true;
    }
    const double tolerance = 1e-9 * std::max(1.0, size);
    const auto order = chain(chords, tolerance);
    if (!order) return nothing(why, "is in pieces");
    std::vector<Vec3> points3;
    points3.reserve(order->size() + 1);
    for (const auto& [k, backwards] : *order) {
        const auto& [a, b] = chords[k];
        if (points3.empty()) points3.push_back(backwards ? b : a);
        points3.push_back(backwards ? a : b);
    }

    std::vector<Vec2> points;
    points.reserve(points3.size());
    for (const Vec3& p : points3) points.push_back(plane.worldToLocal(p));
    const bool closed =
        points3.size() > 2 && (points3.front() - points3.back()).length() <= tolerance;
    double extent = 0.0;
    for (const Vec2& p : points) extent = std::max(extent, (p - points.front()).length());
    if (extent <= tolerance) return nothing(why, "is seen end on");
    const double flat = 1e-9 * std::max(1.0, extent);

    // A round edge in a plane parallel to the sketch is a circle there too.
    if (round && points.size() > 3) {
        double lo = (points3.front() - plane.origin()).dot(plane.normal());
        double hi = lo;
        for (const Vec3& p : points3) {
            const double along = (p - plane.origin()).dot(plane.normal());
            lo = std::min(lo, along);
            hi = std::max(hi, along);
        }
        // Three points well apart: a third of the way round each for a closed
        // one (its last point is its first), the ends and middle of an arc.
        const size_t count = closed ? points.size() - 1 : points.size();
        const size_t middle = closed ? count / 3 : count / 2;
        const size_t last = closed ? 2 * count / 3 : count - 1;
        const auto centre = hi - lo <= flat
                                ? circumcentre(points.front(), points[middle], points[last])
                                : std::nullopt;
        if (centre) {
            const Vec2 c = *centre;  // by value: what the lambdas below see
            const double radius = (points.front() - c).length();
            const bool onIt = std::all_of(points.begin(), points.end(), [&](const Vec2& p) {
                return std::abs((p - c).length() - radius) <= 1e-6 * std::max(1.0, radius);
            });
            if (onIt && closed) return std::make_shared<draft::DraftCircle>(c, radius);
            if (onIt) {
                // An arc runs counterclockwise from its start: the chain's
                // way round, or the other.
                const Vec2 a = points.front() - c;
                const Vec2 b = points[middle] - c;
                const bool counterclockwise = a.x * b.y - a.y * b.x > 0.0;
                const Vec2& from = counterclockwise ? points.front() : points.back();
                const Vec2& to = counterclockwise ? points.back() : points.front();
                return std::make_shared<draft::DraftArc>(c, radius, angleAbout(c, from),
                                                         angleAbout(c, to));
            }
        }
    }

    // Straight, however many chords it is in (a circle seen edge on is too).
    if (auto line = asLine(points, flat)) return line;
    if (closed) points.pop_back();  // a closed polyline joins its last point to its first
    return std::make_shared<draft::DraftPolyline>(points, closed);
}

}  // namespace hz::model
