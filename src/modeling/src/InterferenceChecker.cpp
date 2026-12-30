#include "horizon/modeling/InterferenceChecker.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horizon/math/RTree.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model {

using hz::math::BoundingBox;
using hz::math::Vec3;

namespace {

BoundingBox overlapBox(const BoundingBox& a, const BoundingBox& b) {
    const Vec3 mn(std::max(a.min().x, b.min().x), std::max(a.min().y, b.min().y),
                  std::max(a.min().z, b.min().z));
    const Vec3 mx(std::min(a.max().x, b.max().x), std::min(a.max().y, b.max().y),
                  std::min(a.max().z, b.max().z));
    return BoundingBox(mn, mx);
}

/// A solid to be checked against others.
class Candidate {
public:
    explicit Candidate(const topo::Solid& solid)
        : m_solid(&solid), m_box(InterferenceChecker::solidBounds(solid)) {}

    const BoundingBox& box() const { return m_box; }

    struct Body {
        const topo::Solid* solid = nullptr;
        BoundingBox box;
    };
    /// Its bodies, each one solid: they may touch one another, which an operand of one exact
    /// Boolean may not. One in facets has them flat faces (exact::flatFaced). None, and problem()
    /// says why, where it can not. Taken apart once, when the first pair asks.
    const std::vector<Body>& bodies() {
        if (m_asked) return m_bodies;
        m_asked = true;
        const topo::Solid* whole = m_solid;
        if (!topo::hasExactFaces(*m_solid)) {
            m_flat = exact::flatFaced(*m_solid, &m_problem);
            whole = m_flat.get();
            if (whole == nullptr) return m_bodies;
        }
        if (whole->shells().size() > 1) m_apart = Pattern::separate(*whole);
        if (m_apart.size() < 2) return m_bodies = {{whole, m_box}};
        for (const auto& body : m_apart) {
            m_bodies.push_back({body.get(), InterferenceChecker::solidBounds(*body)});
        }
        return m_bodies;
    }
    const std::string& problem() const { return m_problem; }

private:
    const topo::Solid* m_solid;
    BoundingBox m_box;
    bool m_asked = false;
    std::unique_ptr<topo::Solid> m_flat;
    std::string m_problem;
    std::vector<std::unique_ptr<topo::Solid>> m_apart;
    std::vector<Body> m_bodies;
};

/// What two solids were found to share.
struct Shared {
    bool any = false;
    BoundingBox box;
    double volume = 0.0;
    bool resolved = false;
    std::string problem;
};

/// What two solids share, on their true faces: none where they only touch.
Shared sharedBy(Candidate& a, Candidate& b) {
    if (!a.box().intersects(b.box())) return {};
    // What cannot be worked out is reported, to be looked at: one pair of bodies not worked out
    // leaves the volume of the others a part of it.
    const auto unknown = [&](std::string why) {
        Shared shared;
        shared.any = true;
        shared.box = overlapBox(a.box(), b.box());
        shared.problem = std::move(why);
        return shared;
    };
    Shared shared;
    shared.resolved = true;
    for (Candidate* one : {&a, &b}) {
        if (one->bodies().empty()) return unknown(one->problem());
    }
    for (const Candidate::Body& of : a.bodies()) {
        for (const Candidate::Body& with : b.bodies()) {
            if (!of.box.intersects(with.box)) continue;
            const auto common = exact::combine(*of.solid, *with.solid, BooleanType::Intersect);
            if (common.outcome == exact::BooleanOutcome::Cancelled) return {};
            if (common.outcome == exact::BooleanOutcome::Refused) return unknown(common.reason);
            for (const auto& body : common.bodies) {
                shared.any = true;
                shared.box.expand(InterferenceChecker::solidBounds(*body));
                const MassProperties measured = MassPropertiesCalculator::compute(*body);
                shared.volume += measured.volume;
                shared.resolved = shared.resolved && measured.valid;
            }
        }
    }
    if (!shared.resolved) shared.volume = 0.0;
    return shared;
}

}  // namespace

BoundingBox InterferenceChecker::solidBounds(const topo::Solid& solid) {
    BoundingBox box;
    for (const auto& vtx : solid.vertices()) box.expand(vtx.point);
    if (!topo::hasExactFaces(solid)) return box;
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive || face.exactSurface == nullptr) continue;
        if (const BoundingBox around = exact::boundsOf(face); around.isValid()) box.expand(around);
    }
    return box;
}

bool InterferenceChecker::solidsInterfere(const topo::Solid& a, const topo::Solid& b,
                                          std::string* problem) {
    if (problem != nullptr) problem->clear();
    Candidate one(a);
    Candidate other(b);
    Shared shared = sharedBy(one, other);
    if (problem != nullptr) *problem = std::move(shared.problem);
    return shared.any;
}

std::vector<InterferencePair> InterferenceChecker::check(
    const std::vector<const topo::Solid*>& solids, const std::atomic<bool>* cancelled) {
    return check(solids, {}, cancelled);
}

std::vector<InterferencePair> InterferenceChecker::check(
    const std::vector<const topo::Solid*>& solids, const std::vector<std::size_t>& owners,
    const std::atomic<bool>* cancelled) {
    std::vector<InterferencePair> pairs;
    // A pair of many faces stops as soon as the check is cancelled.
    const BooleanCancellation stop(cancelled);
    const auto stopped = [cancelled] {
        return cancelled != nullptr && cancelled->load(std::memory_order_relaxed);
    };

    // Broad phase: index every valid solid's AABB in an R*-tree.
    std::deque<Candidate> candidates;
    std::vector<Candidate*> of(solids.size(), nullptr);
    math::RTree<size_t> tree;
    for (size_t i = 0; i < solids.size(); ++i) {
        if (stopped()) return pairs;
        if (!solids[i]) continue;
        Candidate& candidate = candidates.emplace_back(*solids[i]);
        if (!candidate.box().isValid()) continue;
        of[i] = &candidate;
        tree.insert(i, candidate.box());
    }

    std::set<std::pair<size_t, size_t>> tested;
    for (size_t i = 0; i < solids.size(); ++i) {
        if (of[i] == nullptr) continue;
        for (size_t j : tree.query(of[i]->box())) {
            if (stopped()) return pairs;
            if (j == i || of[j] == nullptr) continue;
            if (i < owners.size() && j < owners.size() && owners[i] == owners[j]) continue;
            const auto key = std::minmax(i, j);
            if (!tested.insert({key.first, key.second}).second) continue;  // dedup
            // Narrow phase.
            Shared shared = sharedBy(*of[key.first], *of[key.second]);
            if (!shared.any) continue;
            InterferencePair pair;
            pair.indexA = key.first;
            pair.indexB = key.second;
            pair.overlapBounds = shared.box;
            pair.volume = shared.volume;
            pair.volumeResolved = shared.resolved;
            pair.problem = std::move(shared.problem);
            pairs.push_back(std::move(pair));
        }
    }
    return pairs;
}

}  // namespace hz::model
