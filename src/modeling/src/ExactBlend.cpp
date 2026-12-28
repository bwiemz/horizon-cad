#include "horizon/modeling/ExactBlend.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactMass.h"
#include "exactblend/Chain.h"
#include "exactblend/Order.h"
#include "exactblend/Tool.h"
#include "exactblend/Web.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Places.h"
#include "exactboolean/Probe.h"
#include "exactboolean/Work.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

namespace {

/// How far two places a radius is given at are apart at least, as a part of the edge.
constexpr double kLeastApart = 1e-6;
/// How many sizes are tried at most to tell one that would fit from what does not.
constexpr std::size_t kTries = 12;
/// One that fits is sought to within this part of itself.
constexpr double kNearEnough = 0.01;
/// Of those tries so many may fail for something else than their size.
constexpr std::size_t kMostLost = 3;
/// A part is far from the origin at more than this many times its size.
constexpr double kFar = 10.0;

BlendResult refused(std::string why) {
    BlendResult result;
    result.reason = std::move(why);
    return result;
}

/// Why none of @p edges can be blended by any means; empty where that is not so.
std::string problemOf(const topo::Solid& part, const std::vector<topo::TopologyID>& edges) {
    if (edges.empty()) return "no edge is chosen";
    for (const topo::TopologyID& id : edges) {
        const auto found =
            std::find_if(part.edges().begin(), part.edges().end(),
                         [&id](const topo::Edge& e) { return e.alive && e.topoId == id; });
        if (!id.isValid() || found == part.edges().end()) {
            return "the part has no edge " +
                   (id.isValid() ? id.tag() : std::string("with no name"));
        }
        if (!found->exactCurve) return "the edge " + id.tag() + " has no exact curve";
    }
    return {};
}

bool isLength(double size) {
    return std::isfinite(size) && size > 0.0;
}

/// Why @p radii are none an edge can have; empty where they are, and where there are none.
std::string problemOf(const std::vector<RadiusAt>& radii) {
    if (radii.empty()) return {};
    if (radii.size() < 2 || radii.front().at != 0.0 || radii.back().at != 1.0) {
        return "a radius that changes is to be given from where the edge starts, at 0, to where it"
               " ends, at 1";
    }
    for (std::size_t k = 0; k < radii.size(); ++k) {
        if (!isLength(radii[k].radius)) return "the fillet's radius must be more than 0";
        if (k > 0 && !(radii[k].at - radii[k - 1].at >= kLeastApart)) {
            return "the places a radius is given at are to be one after another along the edge";
        }
    }
    return {};
}

/// The half-edges round @p face, and in how many loops.
struct Outline {
    std::vector<const topo::HalfEdge*> edges;
    std::size_t loops = 0;
};

Outline outlineOf(const topo::Face& face) {
    Outline outline;
    const auto walk = [&](const topo::Wire* wire) {
        if (wire == nullptr) return;
        ++outline.loops;
        const topo::HalfEdge* h = wire->halfEdge;
        do {
            outline.edges.push_back(h);
            h = h->next;
        } while (h != wire->halfEdge);
    };
    walk(face.outerLoop);
    for (const topo::Wire* wire : face.innerLoops) walk(wire);
    return outline;
}

/// What was tried, and where it was refused for a size that is too large, that.
struct Attempt {
    BlendResult result;
    std::optional<TooLarge> tooLarge;
    bool isLater = false;  ///< and that on what the blends of that size before it left
};

Attempt failed(std::string why, std::optional<TooLarge> tooLarge = std::nullopt,
               bool isLater = false) {
    return {refused(std::move(why)), tooLarge, isLater};
}

/// What is wrong with a blend that takes away what another is to be on, or is on it.
constexpr const char* kIntoAnother = " would run into the blend of another edge";

/// Whether @p at is on @p edge.
bool isOn(const topo::Edge& edge, const math::Vec3& at, double close) {
    const geo::Curve3& curve = *edge.exactCurve;
    const double from = std::min(edge.curveStart, edge.curveEnd);
    const double to = std::max(edge.curveStart, edge.curveEnd);
    double t = curve.closestParameter(at);
    if (curve.periodic()) t = intoWindow(t, from, curve.range().max - curve.range().min);
    return (t >= from && t <= to && curve.evaluate(t).distanceTo(at) <= close) ||
           curve.evaluate(from).distanceTo(at) <= close ||
           curve.evaluate(to).distanceTo(at) <= close;
}

/// Whether what @p corner starts at is a corner of @p face only by a seam of the face beside it,
/// which has to come to an edge somewhere.
bool isSeamsEnd(const topo::HalfEdge& corner, const topo::Face& face) {
    const topo::HalfEdge* h = &corner;
    do {
        const topo::Face* other = h->twin->face;
        if (h->face != &face && other != &face && h->face != other) return false;
        h = h->twin->next;
    } while (h != &corner);
    return true;
}

/// Whether @p made, a face of the part, is all of @p given, a tool's: with no corner that has not,
/// but where a seam ends, and the same border. Two edges of that may be one here, where the part's
/// own go on in them.
bool isWhole(const topo::Face& made, const topo::Face& given, double close) {
    const Outline is = outlineOf(made);
    const Outline was = outlineOf(given);
    if (is.loops != was.loops) return false;
    const auto isGiven = [&](const topo::HalfEdge* corner) {
        return isSeamsEnd(*corner, made) ||
               std::any_of(was.edges.begin(), was.edges.end(), [&](const topo::HalfEdge* each) {
                   return corner->origin->point.distanceTo(each->origin->point) <= close;
               });
    };
    const auto there = [&](const topo::HalfEdge* one) {
        const topo::Edge& edge = *one->edge;
        const math::Vec3 middle =
            edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
        const auto isBorder = [&](const math::Vec3& at) {
            return std::any_of(is.edges.begin(), is.edges.end(), [&](const topo::HalfEdge* each) {
                return isOn(*each->edge, at,
                            std::max({close, edge.tolerance, each->edge->tolerance}));
            });
        };
        return isBorder(one->origin->point) && isBorder(middle);
    };
    return std::all_of(is.edges.begin(), is.edges.end(), isGiven) &&
           std::all_of(was.edges.begin(), was.edges.end(), there);
}

const topo::Face* faceNamed(const topo::Solid& solid, const std::string& name) {
    for (const topo::Face& face : solid.faces()) {
        if (face.alive && face.topoId.tag() == name) return &face;
    }
    return nullptr;
}

/// Whether anything of @p tools is put on @p end, a face that is left where another of them, taken
/// off @p part, ends: that takes away what it is to be on. Else there is only the part behind it.
bool isBuiltOn(const topo::Face& end, const Operand& part, const std::vector<const Tool*>& tools,
               const math::ModelTolerance& tolerance) {
    std::string problem;
    const FaceDomain face = layOut(end, tolerance, problem);
    const std::vector<math::Vec3> places =
        problem.empty() ? placesIn(face, tolerance) : std::vector<math::Vec3>{};
    if (!places.empty()) {
        return std::any_of(places.begin(), places.end(), [&](const math::Vec3& at) {
            return pointInSolid(part, at, tolerance).where != Where::Inside;
        });
    }
    // Too narrow for any: by what is beside it.
    const Outline outline = outlineOf(end);
    return std::any_of(outline.edges.begin(), outline.edges.end(), [&](const topo::HalfEdge* h) {
        const std::string beside = h->twin->face->topoId.tag();
        return std::any_of(tools.begin(), tools.end(), [&](const Tool* tool) {
            return !tool->convex && faceNamed(*tool->body, beside) != nullptr;
        });
    });
}

std::vector<std::unique_ptr<topo::Solid>> applied(const Operand& laid,
                                                  const std::vector<const Tool*>& tools,
                                                  std::string& problem,
                                                  std::optional<TooLarge>& tooLarge);

/// Why @p bodies are not the part @p laid with every one of @p tools taken off it or put on it
/// whole, and by the size of which of them, if one is known; empty where they are.
std::string faultIn(const std::vector<std::unique_ptr<topo::Solid>>& bodies, const Operand& laid,
                    const std::vector<const Tool*>& tools, const math::ModelTolerance& tolerance,
                    std::optional<TooLarge>& tooLarge) {
    for (const Tool* each : tools) {
        const Tool& tool = *each;
        tooLarge = TooLarge{tool.size, std::nullopt};
        // What is wrong with one that is as it should be alone is another's doing.
        const auto faulty = [&](const std::string& name, const std::string& how) {
            std::string alone;
            std::optional<TooLarge> size;
            if (tools.size() > 1) applied(laid, {each}, alone, size);
            return name + (tools.size() > 1 && alone.empty() ? kIntoAnother : how);
        };
        for (const std::string& name : tool.blends) {
            bool whole = false;
            for (const auto& body : bodies) {
                const topo::Face* made = faceNamed(*body, name);
                whole = whole || (made != nullptr && isWhole(*made, *faceNamed(*tool.body, name),
                                                             4.0 * tolerance.linear));
                for (const topo::Face& face : body->faces()) {
                    if (!face.alive) continue;
                    if (face.topoId.tag().rfind(name + kOnPart, 0) == 0) {
                        return faulty(name, " would not lie on the part's faces all along");
                    }
                    if (tool.convex && face.topoId.tag().rfind(name + kAtEnd, 0) == 0 &&
                        isBuiltOn(face, laid, tools, tolerance)) {
                        return name + kIntoAnother;
                    }
                }
            }
            if (!whole) return faulty(name, " would run into something else of the part");
        }
    }
    // What the part has more or less is what the tools hold.
    std::vector<detail::Counted> solids = {{laid.solid, 1.0}};
    for (const Tool* tool : tools) {
        // Its sides may stand off the part's faces by as much as the model's resolution.
        solids.push_back({tool->body.get(), tool->convex ? -1.0 : 1.0, tolerance.linear});
    }
    for (const auto& body : bodies) solids.push_back({body.get(), -1.0});
    const detail::VolumeSum over = detail::sumOfVolumes(solids);
    if (!over.problem.empty()) return "what it holds could not be measured";
    if (std::abs(over.volume) > over.error) {
        return "it would take in more of the part than its edges";
    }
    tooLarge.reset();
    return {};
}

/// The part @p laid with what @p tools hold joined to it, and then cut from it: together where they
/// are clear of one another. Why not in @p problem, and in @p tooLarge if it is for a size.
std::vector<std::unique_ptr<topo::Solid>> applied(const Operand& laid,
                                                  const std::vector<const Tool*>& tools,
                                                  std::string& problem,
                                                  std::optional<TooLarge>& tooLarge) {
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    std::unique_ptr<topo::Solid> made;
    for (const bool convex : {false, true}) {
        std::vector<const Tool*> left;
        for (const Tool* tool : tools) {
            if (tool->convex == convex) left.push_back(tool);
        }
        while (!left.empty()) {
            std::vector<const topo::Solid*> now;
            Touching touching;
            std::vector<math::BoundingBox> taken;
            std::vector<const Tool*> later;
            for (const Tool* tool : left) {
                const math::BoundingBox box = boundsOf(*tool->body);
                const bool clear = std::none_of(taken.begin(), taken.end(), [&](const auto& other) {
                    return other.intersects(box);
                });
                if (clear) {
                    now.push_back(tool->body.get());
                    taken.push_back(box);
                    touching.insert(touching.end(), tool->touching.begin(), tool->touching.end());
                } else {
                    later.push_back(tool);
                }
            }
            const auto all = gather(now);
            BooleanResult next =
                combine(made ? *made : *laid.solid, *all,
                        convex ? BooleanType::Subtract : BooleanType::Union, touching);
            if (next.outcome != BooleanOutcome::Made) {
                problem = next.reason;
                return {};
            }
            bodies = std::move(next.bodies);
            made = gather(bodies);
            left = std::move(later);
        }
    }
    problem = faultIn(bodies, laid, tools, topo::exactTolerance(*laid.solid), tooLarge);
    return bodies;
}

/// @p part with @p edges, all of which it has, blended. What fits in place of a size that is too
/// large is looked for in @p search.
Attempt blended(const topo::Solid& part, const std::vector<Chosen>& edges, bool round,
                const std::string& feature, Search& search) {
    const math::ModelTolerance tolerance = topo::exactTolerance(part);
    Operand laid = prepare(part, tolerance);
    if (!laid.problem.empty()) return failed(laid.problem);
    Gathered gathered = gather(part, edges);
    if (!gathered.problem.empty()) return failed(gathered.problem);
    const Passes passes = passesOf(gathered.groups, round);
    if (!passes.problem.empty()) return failed(passes.problem);
    const std::vector<Cornered> corners =
        round ? cornersInOrder(gathered.groups, laid.bounds) : std::vector<Cornered>{};

    BlendResult result;
    std::set<std::string> taken;  // the part's edges that are blended
    for (const Group& group : gathered.groups) {
        for (const Taken& one : group.edges) {
            taken.insert(one.edge().topoId.tag());
            if (one.followed) result.followed.push_back(one.edge().topoId);
        }
    }
    std::unique_ptr<topo::Solid> made;  // what the passes so far leave
    for (std::size_t pass = 0; pass < passes.all.size(); ++pass) {
        const topo::Solid& now = made ? *made : part;
        if (made) {
            const Again again = chosenAgain(passes.all[pass], now);
            if (!again.problem.empty()) return failed(again.problem);
            laid = prepare(now, tolerance);
            if (!laid.problem.empty()) return failed(laid.problem);
            gathered = gather(now, again.edges);
        } else if (passes.all.size() > 1) {
            gathered = gather(now, chosenOf(passes.all[pass]));
        }
        if (!gathered.problem.empty()) return failed(gathered.problem);
        const Naming naming{feature, round, numbered(gathered.groups, corners, tolerance)};
        std::vector<Tool> tools;
        for (const Group& group : gathered.groups) {
            stopIfCancelled();
            Tools of = toolsOf(laid, group, naming, tolerance, search);
            if (!of.problem.empty()) return failed(of.problem, of.tooLarge, pass > 0);
            std::move(of.all.begin(), of.all.end(), std::back_inserter(tools));
        }
        // One of the part's that carries on only from what an earlier pass left.
        for (const Group& group : gathered.groups) {
            for (const Taken& one : group.edges) {
                const topo::TopologyID& id = one.edge().topoId;
                const bool isParts = std::any_of(
                    part.edges().begin(), part.edges().end(),
                    [&id](const topo::Edge& edge) { return edge.alive && edge.topoId == id; });
                if (made && one.followed && isParts && taken.insert(id.tag()).second) {
                    result.followed.push_back(id);
                }
            }
        }
        std::string problem;
        std::optional<TooLarge> tooLarge;
        std::vector<const Tool*> all;
        all.reserve(tools.size());
        for (const Tool& tool : tools) all.push_back(&tool);
        result.bodies = applied(laid, all, problem, tooLarge);
        if (!problem.empty()) return failed(std::move(problem), tooLarge, pass > 0);
        made = gather(result.bodies);
    }
    result.outcome = BooleanOutcome::Made;
    return {std::move(result), std::nullopt, false};
}

/// @p size turned to be on the other sides of an edge.
Sizes across(const Sizes& size) {
    return {size[1], size[0]};
}

/// @p size in four digits, no more than it is.
Sizes inFewDigits(const Sizes& size) {
    const auto shorter = [](double length) {
        const double unit = std::pow(10.0, std::floor(std::log10(length)) - 3);
        return std::floor(length / unit) * unit;
    };
    return {shorter(size[0]), shorter(size[1])};
}

/// The size @p part can have its @p edges blended by, where they cannot as in @p refusal: those of
/// that size by this, and the others as they are. It has been tried, and is about the largest of
/// those near it that do; none where none is found as long as @p search may go on. One the refusal
/// says would do is tried in any case.
std::optional<Sizes> fitting(const topo::Solid& part, const std::vector<Chosen>& edges, bool round,
                             const std::string& feature, const Attempt& refusal, Search& search) {
    if (!refusal.tooLarge) return std::nullopt;
    const TooLarge& tooLarge = *refusal.tooLarge;
    const Sizes own = tooLarge.size;
    const auto isOwn = [&](const Sizes& size) { return size == own || size == across(own); };
    if (std::none_of(edges.begin(), edges.end(),
                     [&](const Chosen& each) { return isOwn(each.size); })) {
        return std::nullopt;
    }
    std::optional<TooLarge> why;
    const auto fits = [&](const Sizes& size) {
        std::vector<Chosen> smaller = edges;
        for (Chosen& each : smaller) {
            if (isOwn(each.size)) each.size = each.size == own ? size : across(size);
        }
        Attempt attempt = search.of([&] { return blended(part, smaller, round, feature, search); });
        why = attempt.tooLarge;
        return attempt.result.outcome == BooleanOutcome::Made;
    };
    const auto mayTry = [&](std::size_t tries) {
        return tries < kTries && (search.mayGoOn() || (tries == 0 && tooLarge.smaller));
    };
    // Down to one that does, by what is said of each where that says anything, and else by half.
    std::optional<Sizes> found;
    Sizes over = own;
    Sizes next = tooLarge.smaller.value_or(inFewDigits({0.5 * own[0], 0.5 * own[1]}));
    std::size_t tries = 0;
    std::size_t lost = 0;  // of those that failed for something else than their size
    for (; mayTry(tries) && lost < kMostLost && !found; ++tries) {
        if (fits(next)) {
            found = next;
            break;
        }
        if (!why) ++lost;
        over = next;
        next = inFewDigits({0.5 * over[0], 0.5 * over[1]});
        if (why && why->smaller && why->size == over && (*why->smaller)[0] < over[0]) {
            next = *why->smaller;
        }
    }
    // And up again towards the last that does not, but from the largest there can be.
    const bool isTold = tries == 0 && tooLarge.smaller && !refusal.isLater;
    for (++tries; found && !isTold && mayTry(tries); ++tries) {
        const Sizes middle =
            inFewDigits({0.5 * ((*found)[0] + over[0]), 0.5 * ((*found)[1] + over[1])});
        if (!(middle[0] > (1.0 + 0.5 * kNearEnough) * (*found)[0])) break;
        if (fits(middle)) {
            found = middle;
        } else {
            over = middle;
        }
    }
    // As it was asked for, whichever way round the one that is too large was looked at.
    const bool isTurned = std::none_of(edges.begin(), edges.end(),
                                       [&](const Chosen& each) { return each.size == own; });
    return found && isTurned ? across(*found) : found;
}

/// @p solid moved by @p by; null where it cannot be with its exact geometry.
std::unique_ptr<topo::Solid> moved(const topo::Solid& solid, const math::Vec3& by) {
    std::string problem;
    auto copy = Pattern::transformed(solid, math::Mat4::translation(by), &problem);
    return problem.empty() ? std::move(copy) : nullptr;
}

/// As run(), of a part that is far from the origin for its size: a place there has fewer digits
/// than what is fitted and followed needs, so that is done at the origin. Nothing where it is not
/// far, or cannot be moved.
std::optional<BlendResult> runAtOrigin(const topo::Solid& part, const std::vector<Chosen>& edges,
                                       bool round, const std::string& feature);

BlendResult run(const topo::Solid& part, const std::vector<Chosen>& edges, bool round,
                const std::string& feature) {
    BlendResult result;
    try {
        if (auto there = runAtOrigin(part, edges, round, feature)) return std::move(*there);
        Search search;
        Attempt attempt = blended(part, edges, round, feature, search);
        if (attempt.result.outcome == BooleanOutcome::Refused) {
            const auto size = fitting(part, edges, round, feature, attempt, search);
            const std::string corner = size ? std::string() : nearlySmooth(part, edges);
            if (size) attempt.result.reason += "; " + sizeSaid(*size) + " would fit";
            if (!corner.empty()) attempt.result.reason += "; " + corner;
        }
        result = std::move(attempt.result);
    } catch (const Refusal& refusal) {
        result = refused(refusal.why);
    } catch (const std::exception& e) {
        result = refused(std::string("the edges could not be blended: ") + e.what());
    }
    if (!BooleanCancellation::requested()) return result;
    BlendResult cancelled = refused("cancelled");
    cancelled.outcome = BooleanOutcome::Cancelled;
    return cancelled;
}

std::optional<BlendResult> runAtOrigin(const topo::Solid& part, const std::vector<Chosen>& edges,
                                       bool round, const std::string& feature) {
    const math::BoundingBox bounds = boundsOf(part);
    const math::Vec3 middle = bounds.center();
    if (!(middle.length() > kFar * bounds.diagonal())) return std::nullopt;
    const auto near = moved(part, middle * -1.0);
    if (!near) return std::nullopt;
    BlendResult result = run(*near, edges, round, feature);
    for (auto& body : result.bodies) {
        body = moved(*body, middle);
        if (!body) return std::nullopt;
        const auto issues = topo::validateExact(*body, topo::exactTolerance(*body));
        if (!issues.empty()) {
            return refused("the part is too far from the origin for its size: " +
                           issues.front().detail);
        }
    }
    return result;
}

}  // namespace

BlendResult fillet(const topo::Solid& part, const std::vector<BlendEdge>& edges,
                   const std::string& feature) {
    std::vector<topo::TopologyID> ids;
    ids.reserve(edges.size());
    for (const BlendEdge& each : edges) ids.push_back(each.edge);
    if (std::string why = problemOf(part, ids); !why.empty()) return refused(std::move(why));
    std::vector<Chosen> chosen;
    chosen.reserve(edges.size());
    for (const BlendEdge& each : edges) {
        double largest = each.radii.empty() ? each.radius : 0.0;
        if (std::string why = problemOf(each.radii); !why.empty()) return refused(std::move(why));
        for (const RadiusAt& stop : each.radii) largest = std::max(largest, stop.radius);
        if (!isLength(largest)) return refused("the fillet's radius must be more than 0");
        Chosen& one = chosen.emplace_back(Chosen{each.edge, {largest, largest}});
        const bool even = std::all_of(each.radii.begin(), each.radii.end(),
                                      [&](const RadiusAt& stop) { return stop.radius == largest; });
        if (even) continue;
        for (const RadiusAt& stop : each.radii) {
            one.stops.push_back({stop.at, stop.radius / largest});
        }
    }
    return run(part, chosen, true, feature);
}

BlendResult chamfer(const topo::Solid& part, const std::vector<topo::TopologyID>& edges,
                    double onLeft, double onRight, const std::string& feature) {
    if (std::string why = problemOf(part, edges); !why.empty()) return refused(std::move(why));
    if (!isLength(onLeft) || !isLength(onRight)) {
        return refused("the chamfer's distances must be more than 0");
    }
    std::vector<Chosen> chosen;
    chosen.reserve(edges.size());
    for (const topo::TopologyID& edge : edges) chosen.push_back({edge, {onLeft, onRight}});
    return run(part, chosen, false, feature);
}

}  // namespace hz::model::exact
