#include "horizon/modeling/ExactReface.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <map>
#include <set>
#include <utility>

#include "ExactMass.h"
#include "exactblend/AtOrigin.h"
#include "exactblend/Crossing.h"
#include "exactblend/Hollow.h"
#include "exactblend/Room.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Places.h"
#include "exactboolean/Probe.h"
#include "exactboolean/Work.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"

namespace hz::model::exact {

namespace {

/// The least thickness of a wall, in the part's tolerances: its two sides are to be told apart.
constexpr double kLeastWall = 10.0;

RefaceResult refused(std::string why) {
    RefaceResult result;
    result.reason = std::move(why);
    return result;
}

/// The faces of @p part that @p ids name (findFaces): each the one of its own name and no copy of
/// it, as a pattern makes them. Refuses one it has not.
std::set<const topo::Face*> facesNamed(const topo::Solid& part,
                                       const std::vector<topo::TopologyID>& ids) {
    std::set<const topo::Face*> found;
    for (const topo::TopologyID& id : ids) {
        const std::vector<const topo::Face*> of = findFaces(part, id.tag());
        if (of.empty()) throw Refusal{"the part has no face " + id.tag()};
        found.insert(of.begin(), of.end());
    }
    return found;
}

/// The faces of the body of @p part that @p open are of, with those of the voids in it; none where
/// they are of several.
std::vector<const FaceDomain*> bodyOf(const Operand& part, const std::set<const topo::Face*>& open,
                                      const math::ModelTolerance& tolerance) {
    std::vector<const FaceDomain*> faces;
    faces.reserve(part.faces.size());
    for (const FaceDomain& face : part.faces) faces.push_back(&face);
    const std::size_t count = part.solid->shells().size();
    if (count < 2) return faces;
    const std::vector<Operand> shells = shellsOf(prepare(*part.solid, tolerance));
    // What each is in, and how deep: at an odd depth it bounds a void of what is round it there.
    std::vector<std::set<std::size_t>> within(count);
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t j = 0; j < count; ++j) {
            stopIfCancelled();
            if (i != j && isInside(shells[i], shells[j], tolerance).value_or(false)) {
                within[i].insert(j);
            }
        }
    }
    const auto bodyAt = [&](std::size_t i) {
        if (within[i].size() % 2 == 0) return i;
        return *std::max_element(
            within[i].begin(), within[i].end(),
            [&](std::size_t a, std::size_t b) { return within[a].size() < within[b].size(); });
    };
    std::map<const topo::Shell*, std::size_t> body;
    std::size_t number = 0;
    for (const topo::Shell& shell : part.solid->shells()) {
        body[&shell] = bodyAt(number);
        ++number;
    }
    std::set<std::size_t> opened;
    for (const topo::Face* face : open) opened.insert(body.at(face->shell));
    if (opened.size() != 1) return {};
    std::vector<const FaceDomain*> own;
    for (const FaceDomain* face : faces) {
        if (body.at(face->face->shell) == *opened.begin()) own.push_back(face);
    }
    return own;
}

/// Why @p bodies are not @p part less all of @p inside; empty where they are.
std::string faultIn(const std::vector<std::unique_ptr<topo::Solid>>& bodies,
                    const topo::Solid& part, const topo::Solid& inside,
                    const math::ModelTolerance& tolerance) {
    std::vector<detail::Counted> solids = {{&part, 1.0}, {&inside, -1.0, tolerance.linear}};
    for (const auto& body : bodies) solids.push_back({body.get(), -1.0});
    const detail::VolumeSum over = detail::sumOfVolumes(solids);
    if (!over.problem.empty()) return "what it holds could not be measured";
    if (std::abs(over.volume) > over.error) return "an inner side of it comes out of the part";
    return {};
}

RefaceResult shelled(const topo::Solid& part, double thickness,
                     const std::vector<topo::TopologyID>& ids, const std::string& feature) {
    const math::ModelTolerance tolerance = topo::exactTolerance(part);
    const std::set<const topo::Face*> open = facesNamed(part, ids);
    if (thickness < kLeastWall * tolerance.linear) {
        return refused("the wall is too thin for a part of this size");
    }
    const Operand laid = prepare(part, tolerance);
    if (!laid.problem.empty()) return refused(laid.problem);
    const std::vector<const FaceDomain*> faces = bodyOf(laid, open, tolerance);
    if (faces.empty()) return refused("the faces to open are of several bodies");
    if (std::all_of(faces.begin(), faces.end(),
                    [&](const FaceDomain* face) { return open.count(face->face) != 0; })) {
        return refused("every face is open: there is no wall left");
    }
    const std::string tooThick = "the wall is too thick for this part: ";
    const std::string lost = "the inner side of the wall could not be found: ";
    const math::BoundingBox box = boundsOf(part);
    if (thickness >= box.min().distanceTo(box.max())) return refused(tooThick + "it is all wall");
    std::string why;
    BooleanResult cut;
    // Beside a rounding that the wall is as thick as, the inner side comes up in the open face.
    // Where it leans so much that it would come up in the rounding, the wall ends square there too.
    for (const bool isSquare : {false, true}) {
        stopIfCancelled();
        const Refaced inside = insideOf(faces, thickness, open, isSquare, feature, tolerance);
        if (!inside.body && inside.isLost && why.empty()) return refused(lost + inside.problem);
        if (!inside.body) return refused(tooThick + (why.empty() ? inside.problem : why));
        const Operand hollow = prepare(*inside.body, tolerance);
        if (!hollow.problem.empty()) return refused(lost + hollow.problem);
        if (const std::string both = crossingIn(hollow, tolerance); !both.empty()) {
            return refused(tooThick + both + " run into one another");
        }
        why = roomLostBy(laid, faces, open, thickness, hollow, feature, tolerance);
        if (!why.empty()) continue;
        cut = combine(part, *inside.body, BooleanType::Subtract);
        if (cut.outcome == BooleanOutcome::Empty) {
            why = "there is no wall left";
            continue;
        }
        if (cut.outcome != BooleanOutcome::Made) return refused(cut.reason);
        why = faultIn(cut.bodies, part, *inside.body, tolerance);
        if (why.empty()) break;
    }
    if (!why.empty()) return refused(tooThick + why);
    RefaceResult result;
    result.outcome = BooleanOutcome::Made;
    result.bodies = std::move(cut.bodies);
    return result;
}

}  // namespace

RefaceResult shell(const topo::Solid& part, double thickness,
                   const std::vector<topo::TopologyID>& open, const std::string& feature) {
    if (!std::isfinite(thickness)) return refused("the wall's thickness must be a number");
    if (!(thickness > 0.0)) return refused("the wall's thickness must be more than 0");
    if (open.empty()) return refused("a shell needs a face to open");
    RefaceResult result;
    try {
        const auto made = [&](const topo::Solid& of) {
            RefaceResult one = shelled(of, thickness, open, feature);
            for (const auto& body : one.bodies) keepRounds(*body, {&of});
            return one;
        };
        auto there = runAtOrigin<RefaceResult>(
            part, [&](const topo::Solid& near, const math::Vec3&) { return made(near); });
        result = there ? std::move(*there) : made(part);
    } catch (const Refusal& refusal) {
        result = refused(refusal.why);
    } catch (const std::exception& e) {
        result = refused(std::string("the part could not be hollowed: ") + e.what());
    }
    if (!BooleanCancellation::requested()) return result;
    RefaceResult cancelled = refused("cancelled");
    cancelled.outcome = BooleanOutcome::Cancelled;
    return cancelled;
}

}  // namespace hz::model::exact
