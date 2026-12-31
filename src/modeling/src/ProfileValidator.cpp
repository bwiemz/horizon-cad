#include "horizon/modeling/ProfileValidator.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iomanip>
#include <locale>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ProfileCurves.h"
#include "ProfileOutline.h"
#include "SketchSplines.h"
#include "exactboolean/Places.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftDimension.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftHatch.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model {

using hz::math::Vec2;

// ---------------------------------------------------------------------------
// Helpers: extract start/end points from supported entity types.
// ---------------------------------------------------------------------------

struct EndpointPair {
    Vec2 start;
    Vec2 end;
    bool valid = false;
};

static EndpointPair getEndpoints(const std::shared_ptr<draft::DraftEntity>& entity) {
    if (auto* line = dynamic_cast<draft::DraftLine*>(entity.get())) {
        return {line->start(), line->end(), true};
    }
    if (auto* arc = dynamic_cast<draft::DraftArc*>(entity.get())) {
        return {arc->startPoint(), arc->endPoint(), true};
    }
    if (auto* ellipse = dynamic_cast<draft::DraftEllipse*>(entity.get())) {
        if (ellipse->isWhole()) return {ellipse->startPoint(), ellipse->startPoint(), true};
        return {ellipse->startPoint(), ellipse->endPoint(), true};
    }
    if (auto* spline = dynamic_cast<draft::DraftSpline*>(entity.get())) {
        // Clamped (smoothCurves).
        return {spline->controlPoints().front(), spline->controlPoints().back(), true};
    }
    // DraftCircle has no start/end — handled separately as a single-entity closed loop.
    return {{}, {}, false};
}

const char* kindOf(const draft::DraftEntity& entity) {
    if (dynamic_cast<const draft::DraftCircle*>(&entity)) return "a circle";
    if (dynamic_cast<const draft::DraftEllipse*>(&entity)) return "an ellipse";
    if (dynamic_cast<const draft::DraftSpline*>(&entity)) return "a spline";
    if (dynamic_cast<const draft::DraftText*>(&entity)) return "text";
    if (dynamic_cast<const draft::DraftBlockRef*>(&entity)) {
        return "a block reference (explode it first)";
    }
    return "an entity of this kind";
}

Curves asCurves(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities) {
    Curves out;
    out.curves.reserve(entities.size());
    out.sources.reserve(entities.size());
    for (const auto& entity : entities) {
        // Construction geometry guides the drawing; it is never the shape.
        if (!entity || entity->construction()) continue;
        const std::string name = "e" + std::to_string(entity->id());
        int side = 0;
        const auto addSegment = [&](const Vec2& a, const Vec2& b) {
            out.curves.push_back(std::make_shared<draft::DraftLine>(a, b));
            out.sources.push_back(name + "." + std::to_string(side++));
        };
        if (const auto* rect = dynamic_cast<const draft::DraftRectangle*>(entity.get())) {
            const Vec2 c1 = rect->corner1();
            const Vec2 c2 = rect->corner2();
            addSegment(c1, {c2.x, c1.y});
            addSegment({c2.x, c1.y}, c2);
            addSegment(c2, {c1.x, c2.y});
            addSegment({c1.x, c2.y}, c1);
        } else if (const auto* poly = dynamic_cast<const draft::DraftPolyline*>(entity.get())) {
            const auto& pts = poly->points();
            for (size_t i = 0; i + 1 < pts.size(); ++i) addSegment(pts[i], pts[i + 1]);
            if (poly->closed() && pts.size() > 2) addSegment(pts.back(), pts.front());
        } else {
            out.curves.push_back(entity);
            out.sources.push_back(name);
        }
    }
    return out;
}

Curves smoothCurves(const Curves& curves) {
    Curves out;
    for (size_t i = 0; i < curves.curves.size(); ++i) {
        const auto& curve = curves.curves[i];
        const std::string& source = curves.sources[i];
        if (const auto* ellipse = dynamic_cast<const draft::DraftEllipse*>(curve.get())) {
            const double wide = std::max(ellipse->semiMajor(), ellipse->semiMinor());
            const double narrow = std::min(ellipse->semiMajor(), ellipse->semiMinor());
            if (!(narrow > 1e-6 * wide)) {
                throw exact::Refusal{"an ellipse of the profile at " +
                                     describePoint(ellipse->center()) + " has no width"};
            }
        }
        const auto* spline = dynamic_cast<const draft::DraftSpline*>(curve.get());
        if (spline == nullptr) {
            out.curves.push_back(curve);
            out.sources.push_back(source);
            continue;
        }
        for (const exact::SplinePart& part : exact::profilePartsOf(*spline, source)) {
            std::vector<Vec2> points;
            points.reserve(part.curve.controlPoints().size());
            for (const math::Vec3& p : part.curve.controlPoints()) points.emplace_back(p.x, p.y);
            std::shared_ptr<draft::DraftEntity> made;
            if (part.curve.degree() == 1) {
                made = std::make_shared<draft::DraftLine>(points.front(), points.back());
            } else {
                made = draft::DraftSpline::onKnots(points, part.curve.weights(),
                                                   part.curve.degree(), part.curve.knots());
            }
            if (!made) {
                throw exact::Refusal{"a spline of the profile at " + describePoint(points.front()) +
                                     " is not a curve in one piece"};
            }
            out.curves.push_back(std::move(made));
            out.sources.push_back(part.source);
        }
    }
    return out;
}

bool isFreeCurve(const draft::DraftEntity& entity) {
    return dynamic_cast<const draft::DraftEllipse*>(&entity) != nullptr ||
           dynamic_cast<const draft::DraftSpline*>(&entity) != nullptr;
}

/// Why @p curve, one a profile is made of, is at no point: a number that places it (a line's
/// ends, an arc's centre, radius and angles, a circle's centre and radius, a spline's points) is
/// not finite, as a file may give one. Empty where it is placed.
static std::string unplaced(const draft::DraftEntity& curve) {
    const auto finite = [](const Vec2& p) { return std::isfinite(p.x) && std::isfinite(p.y); };
    if (const auto* line = dynamic_cast<const draft::DraftLine*>(&curve)) {
        if (finite(line->start()) && finite(line->end())) return {};
        return "a line of the profile has an end that is not a finite number";
    }
    if (const auto* arc = dynamic_cast<const draft::DraftArc*>(&curve)) {
        if (finite(arc->center()) && std::isfinite(arc->radius()) &&
            std::isfinite(arc->startAngle()) && std::isfinite(arc->endAngle())) {
            return {};
        }
        return "an arc of the profile has a centre, radius or angle that is not a finite number";
    }
    if (const auto* circle = dynamic_cast<const draft::DraftCircle*>(&curve)) {
        if (finite(circle->center()) && std::isfinite(circle->radius())) return {};
        return "a circle of the profile has a centre or radius that is not a finite number";
    }
    if (const auto* ellipse = dynamic_cast<const draft::DraftEllipse*>(&curve)) {
        if (finite(ellipse->center()) && finite(ellipse->startPoint()) &&
            finite(ellipse->endPoint()) && std::isfinite(ellipse->sweep()) &&
            std::isfinite(ellipse->semiMajor()) && std::isfinite(ellipse->semiMinor())) {
            return {};
        }
        return "an ellipse of the profile has a centre, radius or angle that is not a finite "
               "number";
    }
    if (const auto* spline = dynamic_cast<const draft::DraftSpline*>(&curve)) {
        const auto& points = spline->controlPoints();
        if (std::all_of(points.begin(), points.end(), finite)) return {};
        return "a spline of the profile has a point that is not a finite number";
    }
    return {};
}

/// Why @p curves are at no point (unplaced), the first that is not; empty where all are. Checked
/// before anything is indexed or chained: no point of a solid is at a number that is not one.
static std::string unplaced(const std::vector<std::shared_ptr<draft::DraftEntity>>& curves) {
    for (const auto& curve : curves) {
        std::string why = unplaced(*curve);
        if (!why.empty()) return why;
    }
    return {};
}

/// A note on the sketch rather than part of its shape.
static bool isAnnotation(const draft::DraftEntity& entity) {
    return dynamic_cast<const draft::DraftText*>(&entity) != nullptr ||
           dynamic_cast<const draft::DraftDimension*>(&entity) != nullptr ||  // leaders too
           dynamic_cast<const draft::DraftHatch*>(&entity) != nullptr;
}

std::vector<std::shared_ptr<draft::DraftEntity>> shapeOf(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& entities) {
    std::vector<std::shared_ptr<draft::DraftEntity>> shape;
    shape.reserve(entities.size());
    for (const auto& entity : entities) {
        if (entity && !isAnnotation(*entity) && !entity->construction()) shape.push_back(entity);
    }
    return shape;
}

static bool pointsMatch(const Vec2& a, const Vec2& b, double tolerance) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return (dx * dx + dy * dy) <= tolerance * tolerance;
}

namespace {

/// "(3, 4.5)": where a value is nothing but what the others' rounding leaves, 0 is said of it.
std::string describeValues(std::initializer_list<double> values) {
    double most = 0.0;
    for (const double value : values) most = std::max(most, std::abs(value));
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(6);
    const char* before = "(";
    for (const double value : values) {
        out << before << (std::abs(value) <= 1e-12 * most ? 0.0 : value);
        before = ", ";
    }
    out << ')';
    return out.str();
}

}  // namespace

std::string describePoint(const Vec2& p) {
    return describeValues({p.x, p.y});
}

std::string describePoint(const math::Vec3& p) {
    return describeValues({p.x, p.y, p.z});
}

// ---------------------------------------------------------------------------
// Joining a profile's curves within one tolerance
// ---------------------------------------------------------------------------

namespace {

/// @p input as one loop, joined within @p tolerance; @p isOpen where it is none for want of that.
ProfileValidationResult loopWithin(const std::vector<std::shared_ptr<draft::DraftEntity>>& input,
                                   double tolerance, bool& isOpen) {
    ProfileValidationResult result;
    result.joinedWithin = tolerance;
    // A dimension or a note is drawn into the sketch being edited, so a
    // profile swept or lofted from it carries them; they are not its shape.
    Curves curves = asCurves(shapeOf(input));
    if (curves.curves.empty()) {
        result.errorMessage = "the profile is empty";
        return result;
    }
    if (std::string why = unplaced(curves.curves); !why.empty()) {
        result.errorMessage = std::move(why);
        return result;
    }
    try {
        curves = smoothCurves(curves);
    } catch (const exact::Refusal& refusal) {
        result.errorMessage = refusal.why;
        return result;
    }
    const std::vector<std::shared_ptr<draft::DraftEntity>>& entities = curves.curves;

    // Special case: single circle is always a closed loop.
    if (entities.size() == 1) {
        if (dynamic_cast<draft::DraftCircle*>(entities[0].get()) != nullptr) {
            result.isClosed = true;
            result.orderedEdges = entities;
            result.edgeSources = curves.sources;
            return result;
        }
    }

    // Build an ordered chain from lines and arcs.
    // Start with the first entity; chain by matching endpoints.
    std::vector<bool> used(entities.size(), false);

    // Every curve in a chain must have two ends; a circle has none, so it is a
    // profile only on its own (handled above).
    for (const auto& entity : entities) {
        if (getEndpoints(entity).valid) continue;
        result.errorMessage =
            dynamic_cast<const draft::DraftCircle*>(entity.get())
                ? std::string(
                      "a circle cannot be joined to other curves in a profile; use it on "
                      "its own")
                : std::string(kindOf(*entity)) +
                      " cannot be used in a profile; profiles are made of lines, arcs, "
                      "rectangles, polylines, ellipses and splines, or a single circle";
        return result;
    }

    EndpointPair firstEP = getEndpoints(entities[0]);

    result.orderedEdges.push_back(entities[0]);
    result.edgeSources.push_back(curves.sources[0]);
    used[0] = true;

    Vec2 chainStart = firstEP.start;
    Vec2 chainEnd = firstEP.end;

    // Greedily chain entities.
    for (size_t iter = 1; iter < entities.size(); ++iter) {
        bool found = false;
        for (size_t i = 0; i < entities.size(); ++i) {
            if (used[i]) continue;
            EndpointPair ep = getEndpoints(entities[i]);
            if (!ep.valid) continue;

            if (pointsMatch(chainEnd, ep.start, tolerance)) {
                // Append: entity goes start→end.
                result.orderedEdges.push_back(entities[i]);
                result.edgeSources.push_back(curves.sources[i]);
                used[i] = true;
                chainEnd = ep.end;
                found = true;
                break;
            }
            if (pointsMatch(chainEnd, ep.end, tolerance)) {
                // Append reversed: entity goes end→start.
                result.orderedEdges.push_back(entities[i]);
                result.edgeSources.push_back(curves.sources[i]);
                used[i] = true;
                chainEnd = ep.start;
                found = true;
                break;
            }
        }
        if (!found) {
            isOpen = true;
            result.errorMessage =
                "the profile has a gap: nothing continues from " + describePoint(chainEnd);
            return result;
        }
    }

    // Check closure: does chainEnd meet chainStart?
    if (!pointsMatch(chainEnd, chainStart, tolerance)) {
        isOpen = true;
        result.errorMessage = "the profile is open: its ends at " + describePoint(chainStart) +
                              " and " + describePoint(chainEnd) + " do not meet";
        return result;
    }

    if (const auto where = ProfileOutline(result.orderedEdges, tolerance).meetsItself()) {
        result.errorMessage = "the profile crosses itself at " + describePoint(*where);
        return result;
    }
    result.isClosed = true;
    return result;
}

/// A closed loop found among the curves.
struct FoundLoop {
    ProfileValidationResult loop;
    ProfileOutline outline;
    std::vector<size_t> around;  ///< the other loops that it lies inside
};

/// The regions of @p input, joined within @p tolerance; @p isOpen where there are none for want of
/// that.
ProfileRegions regionsWithin(const std::vector<std::shared_ptr<draft::DraftEntity>>& input,
                             double tolerance, bool& isOpen) {
    ProfileRegions result;
    result.joinedWithin = tolerance;
    const std::vector<std::shared_ptr<draft::DraftEntity>> shape = shapeOf(input);
    if (shape.empty()) {
        result.errorMessage = "the profile is empty";
        return result;
    }
    Curves curves = asCurves(shape);
    if (std::string why = unplaced(curves.curves); !why.empty()) {
        result.errorMessage = std::move(why);
        return result;
    }
    try {
        curves = smoothCurves(curves);
    } catch (const exact::Refusal& refusal) {
        result.errorMessage = refusal.why;
        return result;
    }
    const auto& all = curves.curves;

    std::vector<FoundLoop> loops;
    std::vector<bool> used(all.size(), false);
    // Each curve by its two ends, for the chaining below to find the curve
    // that goes on from a point without trying every curve.
    std::vector<std::pair<size_t, math::BoundingBox>> endBoxes;
    endBoxes.reserve(2 * all.size());
    for (size_t k = 0; k < all.size(); ++k) {
        const EndpointPair ep = getEndpoints(all[k]);
        if (!ep.valid) continue;
        for (const Vec2& p : {ep.start, ep.end}) {
            endBoxes.emplace_back(
                k, math::BoundingBox(math::Vec3(p.x, p.y, 0.0), math::Vec3(p.x, p.y, 0.0)));
        }
    }
    math::RTree<size_t> ends;
    ends.load(std::move(endBoxes));
    for (size_t i = 0; i < all.size(); ++i) {
        if (used[i]) continue;
        const auto* circle = dynamic_cast<const draft::DraftCircle*>(all[i].get());
        if (circle != nullptr) {
            used[i] = true;
            ProfileValidationResult loop;
            loop.joinedWithin = tolerance;
            loop.isClosed = true;
            loop.orderedEdges = {all[i]};
            loop.edgeSources = {curves.sources[i]};
            loops.push_back({std::move(loop), ProfileOutline({all[i]}, tolerance), {}});
            continue;
        }
        if (!getEndpoints(all[i]).valid) {
            result.errorMessage = std::string(kindOf(*all[i])) +
                                  " cannot be used in a profile; profiles are made of lines, arcs, "
                                  "rectangles, polylines, circles, ellipses and splines";
            return result;
        }
        // Chain from this curve until the chain closes on itself.
        ProfileValidationResult loop;
        loop.joinedWithin = tolerance;
        loop.orderedEdges.push_back(all[i]);
        loop.edgeSources.push_back(curves.sources[i]);
        used[i] = true;
        const EndpointPair first = getEndpoints(all[i]);
        const Vec2 chainStart = first.start;
        Vec2 chainEnd = first.end;
        while (!pointsMatch(chainEnd, chainStart, tolerance)) {
            bool extended = false;
            // The curves with an end near the chain's, first in order, as
            // every curve was tried in order; the rest cannot match.
            std::vector<size_t> near = ends.query(
                math::BoundingBox(math::Vec3(chainEnd.x - tolerance, chainEnd.y - tolerance, 0.0),
                                  math::Vec3(chainEnd.x + tolerance, chainEnd.y + tolerance, 0.0)));
            std::sort(near.begin(), near.end());
            near.erase(std::unique(near.begin(), near.end()), near.end());
            for (size_t k : near) {
                if (extended) break;
                if (used[k]) continue;
                const EndpointPair ep = getEndpoints(all[k]);
                if (!ep.valid) continue;
                if (pointsMatch(chainEnd, ep.start, tolerance)) {
                    chainEnd = ep.end;
                } else if (pointsMatch(chainEnd, ep.end, tolerance)) {
                    chainEnd = ep.start;
                } else {
                    continue;
                }
                loop.orderedEdges.push_back(all[k]);
                loop.edgeSources.push_back(curves.sources[k]);
                used[k] = true;
                extended = true;
            }
            if (!extended) {
                isOpen = true;
                result.errorMessage =
                    loop.orderedEdges.size() == 1 ||
                            std::none_of(used.begin(), used.end(), [](bool u) { return !u; })
                        ? "the profile is open: its ends at " + describePoint(chainStart) +
                              " and " + describePoint(chainEnd) + " do not meet"
                        : "the profile has a gap: nothing continues from " +
                              describePoint(chainEnd);
                return result;
            }
        }
        loop.isClosed = true;
        ProfileOutline outline(loop.orderedEdges, tolerance);
        if (const auto where = outline.meetsItself()) {
            result.errorMessage = "the profile crosses itself at " + describePoint(*where);
            return result;
        }
        loops.push_back({std::move(loop), std::move(outline), {}});
    }

    // Loops may nest, but not cross or touch: that bounds no region cleanly.
    // Loops whose boxes are apart cannot meet, nor one lie inside the other:
    // a plate of a thousand holes is not checked hole against every hole.
    const auto apart = [&loops, tolerance](size_t i, size_t j) {
        const math::BoundingBox& box = loops[i].outline.box();
        const math::Vec3 grow(2.0 * tolerance, 2.0 * tolerance, 0.0);
        return !math::BoundingBox(box.min() - grow, box.max() + grow)
                    .intersects(loops[j].outline.box());
    };
    for (size_t i = 0; i < loops.size(); ++i) {
        for (size_t j = i + 1; j < loops.size(); ++j) {
            if (apart(i, j)) continue;
            if (const auto where = loops[i].outline.meets(loops[j].outline)) {
                result.errorMessage = "two loops of the profile meet at " + describePoint(*where) +
                                      "; loops must be apart, or one wholly inside another";
                return result;
            }
        }
    }
    for (size_t i = 0; i < loops.size(); ++i) {
        for (size_t j = 0; j < loops.size(); ++j) {
            if (i == j || apart(i, j)) continue;
            if (loops[j].outline.holds(loops[i].outline.start())) loops[i].around.push_back(j);
        }
    }

    // Even depth: a region's outer loop. Odd: a hole in the loop around it.
    std::vector<int> regionOf(loops.size(), -1);
    for (size_t i = 0; i < loops.size(); ++i) {
        if (loops[i].around.size() % 2 != 0) continue;
        regionOf[i] = static_cast<int>(result.regions.size());
        result.regions.push_back({loops[i].loop, {}});
    }
    for (size_t i = 0; i < loops.size(); ++i) {
        const std::vector<size_t>& around = loops[i].around;
        if (around.size() % 2 == 0) continue;
        // The innermost of those around it: the one that the most others are around.
        const size_t parent = *std::max_element(
            around.begin(), around.end(),
            [&](size_t a, size_t b) { return loops[a].around.size() < loops[b].around.size(); });
        const int region = regionOf[parent];
        result.regions[static_cast<size_t>(region)].holes.push_back(loops[i].loop);
    }
    return result;
}

/// The least that a model as large as @p input tells apart, from its curves' boxes.
double resolutionOf(const std::vector<std::shared_ptr<draft::DraftEntity>>& input) {
    math::BoundingBox box;
    for (const auto& entity : shapeOf(input)) box.expand(entity->boundingBox());
    if (!box.isValid()) return 0.0;
    const double size = box.min().distanceTo(box.max());
    return std::isfinite(size) ? math::ModelTolerance::forExtent(size).linear : 0.0;
}

}  // namespace

// ---------------------------------------------------------------------------
// ProfileValidator
// ---------------------------------------------------------------------------

ProfileValidationResult ProfileValidator::validate(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& entities, double tolerance) {
    bool isOpen = false;
    ProfileValidationResult result = loopWithin(entities, tolerance, isOpen);
    if (!isOpen) return result;
    const double wider = resolutionOf(entities);
    if (!(wider > tolerance)) return result;
    ProfileValidationResult joined = loopWithin(entities, wider, isOpen);
    return joined.isClosed ? joined : result;
}

ProfileRegions ProfileValidator::regions(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& entities, double tolerance) {
    bool isOpen = false;
    ProfileRegions result = regionsWithin(entities, tolerance, isOpen);
    if (!isOpen) return result;
    const double wider = resolutionOf(entities);
    if (!(wider > tolerance)) return result;
    ProfileRegions joined = regionsWithin(entities, wider, isOpen);
    return joined.ok() ? joined : result;
}

}  // namespace hz::model
