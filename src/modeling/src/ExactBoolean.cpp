#include "horizon/modeling/ExactBoolean.h"

#include <array>
#include <cmath>
#include <exception>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include "exactboolean/Assemble.h"
#include "exactboolean/Classify.h"
#include "exactboolean/Imprint.h"
#include "exactboolean/Known.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Poles.h"
#include "exactboolean/Section.h"
#include "exactboolean/Split.h"
#include "exactboolean/Work.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Quaternion.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model::exact {

namespace {

BooleanResult refused(std::string why) {
    BooleanResult result;
    result.reason = std::move(why);
    return result;
}

/// What the operation leaves of two solids laid out. With @p touches, the faces are divided where
/// they touch too, if they face as it says. @p touched, by Facing, tells whether any do.
BooleanResult once(const Operand& first, const Operand& second, BooleanType type,
                   const math::ModelTolerance& tolerance, std::optional<Facing> touches,
                   std::array<bool, 2>& touched) {
    Imprint imprinted = imprint(first, second, tolerance);
    if (!imprinted.problem.empty()) return refused(imprinted.problem);
    const Sections crossed = sections(first, second, imprinted, tolerance, touches);
    touched = crossed.touch;
    if (!crossed.problem.empty()) return refused(crossed.problem);
    const Split one = split(first, kFirst, imprinted, crossed, tolerance);
    if (!one.problem.empty()) return refused(one.problem);
    const Split two = split(second, kSecond, imprinted, crossed, tolerance);
    if (!two.problem.empty()) return refused(two.problem);
    const Classified classified = classify(first, second, imprinted, crossed, one, two, tolerance);
    if (!classified.problem.empty()) return refused(classified.problem);
    Assembled made =
        assemble(first, second, imprinted, crossed, one, two, classified, type, tolerance);
    if (!made.problem.empty()) return refused(made.problem);
    BooleanResult result;
    result.bodies = std::move(made.bodies);
    result.origins = std::move(made.origins);
    result.outcome = result.bodies.empty() ? BooleanOutcome::Empty : BooleanOutcome::Made;
    if (result.bodies.empty()) {
        result.reason = type == BooleanType::Subtract ? "the cut removes the whole body"
                                                      : "the bodies do not overlap";
    }
    return result;
}

/// The same, with what only touches itself along a curve parted there where that makes it more
/// bodies than one: a channel as deep as its plate leaves two.
BooleanResult attempt(const Operand& first, const Operand& second, BooleanType type,
                      const math::ModelTolerance& tolerance) {
    std::array<bool, 2> touched{};
    BooleanResult made = once(first, second, type, tolerance, std::nullopt, touched);
    // Nothing is left between two faces that touch where the cut comes to the body's skin from
    // within, or where a hollow of one body comes to the other's skin. Joining thins nothing.
    if (made.outcome != BooleanOutcome::Made || type == BooleanType::Union) return made;
    const Facing facing = type == BooleanType::Subtract ? Facing::SameWay : Facing::OppositeWays;
    if (!touched[static_cast<std::size_t>(facing)]) return made;
    BooleanResult parted = once(first, second, type, tolerance, facing, touched);
    const bool more =
        parted.outcome == BooleanOutcome::Made && parted.bodies.size() > made.bodies.size();
    return more ? std::move(parted) : std::move(made);
}

/// Tells the faces of @p operand what they are known to have but an edge in common with.
void tell(Operand& operand, const Touching& touching) {
    if (touching.empty()) return;
    for (FaceDomain& face : operand.faces) {
        for (const auto& [one, other] : touching) {
            if (face.face->exactSurface == one) face.touches.push_back(other.get());
        }
    }
}

BooleanResult combineOrThrow(const topo::Solid& a, const topo::Solid& b, BooleanType type,
                             const Touching& touching) {
    const math::ModelTolerance tolerance =
        math::ModelTolerance::forExtent(topo::exactExtent({&a, &b}));
    Operand first = prepare(a, tolerance);
    if (!first.problem.empty()) return refused(first.problem);
    Operand second = prepare(b, tolerance);
    if (!second.problem.empty()) return refused(second.problem);
    tell(first, touching);
    tell(second, touching);
    const WorkScope work(first.faces.size() + second.faces.size());
    BooleanResult made = attempt(first, second, type, tolerance);
    if (made.outcome != BooleanOutcome::Refused || BooleanCancellation::requested()) return made;
    // It may be only for where a ball's poles are, which is nobody's choice: an edge that passes
    // within a tolerance or two of one goes half round it in no length. With them elsewhere there
    // is none.
    const auto otherFirst = withPolesClear(first, second, tolerance);
    const auto otherSecond = withPolesClear(second, first, tolerance);
    if (otherFirst == nullptr && otherSecond == nullptr) return made;
    Operand one = prepare(otherFirst != nullptr ? *otherFirst : a, tolerance);
    Operand two = prepare(otherSecond != nullptr ? *otherSecond : b, tolerance);
    one.given = &a;
    two.given = &b;
    if (!one.problem.empty() || !two.problem.empty()) return made;
    BooleanResult again = attempt(one, two, type, tolerance);
    return again.outcome == BooleanOutcome::Refused ? std::move(made) : std::move(again);
}

/// Gives each of @p named (what names there are, by body) that shares its name with another body's,
/// or whose name another body has pieces of, the next name of a piece of it. What it was and is
/// called goes into @p into's @p kind, by body.
void namePiecesApart(const std::vector<std::vector<topo::TopologyID*>>& named,
                     std::vector<NewNames>& into,
                     std::map<std::string, std::string> NewNames::*kind) {
    std::map<std::string, std::set<std::size_t>> bodiesOf;
    for (std::size_t b = 0; b < named.size(); ++b) {
        for (const topo::TopologyID* id : named[b]) bodiesOf[id->tag()].insert(b);
    }
    const auto elsewhere = [&](const std::string& name, std::size_t body) {
        const auto others = [&](const std::set<std::size_t>& in) {
            return in.size() > 1 || in.count(body) == 0;
        };
        if (others(bodiesOf.at(name))) return true;
        const std::string piece = name + "/piece:";
        for (auto it = bodiesOf.lower_bound(piece);
             it != bodiesOf.end() && it->first.compare(0, piece.size(), piece) == 0; ++it) {
            if (others(it->second)) return true;
        }
        return false;
    };
    struct Shared {
        topo::TopologyID* id;
        std::string name;
        std::size_t body;
    };
    std::vector<Shared> shared;
    for (std::size_t b = 0; b < named.size(); ++b) {
        for (topo::TopologyID* id : named[b]) {
            if (elsewhere(id->tag(), b)) shared.push_back({id, id->tag(), b});
        }
    }
    std::set<std::string> taken;
    for (const auto& [name, bodies] : bodiesOf) taken.insert(name);
    std::map<std::string, int> last;
    for (auto& [id, name, body] : shared) {
        int& k = last.emplace(name, -1).first->second;
        do {
            *id = topo::TopologyID::fromTag(name).child("piece", ++k);
        } while (!taken.insert(id->tag()).second);
        (into[body].*kind)[name] = id->tag();
    }
}

}  // namespace

std::optional<std::pair<double, double>> reachAlong(const topo::Solid& solid,
                                                    const math::Vec3& direction) {
    const auto along = [](const math::BoundingBox& box, double lo, double hi, double sense) {
        if (!box.isValid()) return std::optional<std::pair<double, double>>{};
        return std::optional(sense > 0.0 ? std::make_pair(lo, hi) : std::make_pair(-hi, -lo));
    };
    // Along an axis of the world, as it stands.
    if (std::abs(direction.x) == 1.0 || std::abs(direction.y) == 1.0 ||
        std::abs(direction.z) == 1.0) {
        const math::BoundingBox box = boundsOf(solid);
        if (std::abs(direction.x) == 1.0) {
            return along(box, box.min().x, box.max().x, direction.x);
        }
        if (std::abs(direction.y) == 1.0) {
            return along(box, box.min().y, box.max().y, direction.y);
        }
        return along(box, box.min().z, box.max().z, direction.z);
    }
    const math::Vec3 up(0.0, 0.0, 1.0);
    const math::Vec3 axis = direction.cross(up);
    // By its own length, however short: normalized() gives none for one a hair off the world's.
    const double length = axis.length();
    const math::Vec3 about = length > 0.0 ? axis / length : math::Vec3(1.0, 0.0, 0.0);
    const auto turned =
        Pattern::transformed(solid, math::Mat4::rotation(math::Quaternion::fromAxisAngle(
                                        about, std::atan2(length, direction.dot(up)))));
    const math::BoundingBox box = boundsOf(*turned);
    return along(box, box.min().z, box.max().z, 1.0);
}

BooleanResult combine(const topo::Solid& a, const topo::Solid& b, BooleanType type) {
    return combine(a, b, type, {});
}

BooleanResult combine(const topo::Solid& a, const topo::Solid& b, BooleanType type,
                      const Touching& touching) {
    BooleanResult result;
    try {
        result = combineOrThrow(a, b, type, touching);
        for (const auto& body : result.bodies) keepRounds(*body, {&a, &b});
    } catch (const std::exception& e) {
        result = refused(std::string("the bodies could not be combined: ") + e.what());
    }
    if (!BooleanCancellation::requested()) return result;
    BooleanResult cancelled;
    cancelled.outcome = BooleanOutcome::Cancelled;
    cancelled.reason = "cancelled";
    return cancelled;
}

std::unique_ptr<topo::Solid> gather(const std::vector<std::unique_ptr<topo::Solid>>& solids) {
    std::vector<const topo::Solid*> all;
    all.reserve(solids.size());
    for (const auto& solid : solids) all.push_back(solid.get());
    return gather(all);
}

std::unique_ptr<topo::Solid> gather(const std::vector<const topo::Solid*>& solids) {
    std::unique_ptr<topo::Solid> all;
    for (const topo::Solid* solid : solids) {
        if (solid == nullptr) continue;
        if (all == nullptr) all = std::make_unique<topo::Solid>();
        append(*all, *solid);
    }
    return all;
}

std::vector<NewNames> nameApart(const std::vector<topo::Solid*>& bodies) {
    std::vector<std::vector<topo::TopologyID*>> faces(bodies.size());
    std::vector<std::vector<topo::TopologyID*>> edges(bodies.size());
    std::vector<double> soundTo;  // names say nothing of the geometry
    for (std::size_t b = 0; b < bodies.size(); ++b) {
        soundTo.push_back(bodies[b]->soundTo());
        for (topo::Face& face : bodies[b]->faces()) {
            if (face.alive && face.topoId.isValid()) faces[b].push_back(&face.topoId);
        }
        for (topo::Edge& edge : bodies[b]->edges()) {
            if (edge.alive && edge.topoId.isValid()) edges[b].push_back(&edge.topoId);
        }
    }
    std::vector<NewNames> renamed(bodies.size());
    namePiecesApart(faces, renamed, &NewNames::faces);
    namePiecesApart(edges, renamed, &NewNames::edges);
    for (std::size_t b = 0; b < bodies.size(); ++b) bodies[b]->noteSound(soundTo[b]);
    return renamed;
}

}  // namespace hz::model::exact
