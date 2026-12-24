#include "horizon/modeling/InterferenceChecker.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "MeshCsg.h"
#include "horizon/math/RTree.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/BoundaryMesh.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model {

using hz::math::BoundingBox;
using hz::math::Vec3;

namespace {

/// Volume below which an intersection is treated as touching, not
/// interfering, per cube of the parts' extent (Phase 142: it was 1e-9
/// absolute, which is most of a hundredth-of-a-millimetre part).
constexpr double kMinInterferenceFraction = 1e-12;

BoundingBox overlapBox(const BoundingBox& a, const BoundingBox& b) {
    const Vec3 mn(std::max(a.min().x, b.min().x), std::max(a.min().y, b.min().y),
                  std::max(a.min().z, b.min().z));
    const Vec3 mx(std::min(a.max().x, b.max().x), std::min(a.max().y, b.max().y),
                  std::min(a.max().z, b.max().z));
    return BoundingBox(mn, mx);
}

/// Whether every face of @p solid has its exact surface: it is checked on them.
bool isExact(const topo::Solid& solid) {
    bool any = false;
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive) continue;
        if (face.exactSurface == nullptr) return false;
        any = true;
    }
    return any;
}

/// A solid to be checked against others.
class Candidate {
public:
    /// @p facets makes the facets of an exact one, or is empty.
    explicit Candidate(const topo::Solid& solid,
                       std::function<std::unique_ptr<topo::Solid>()> facets = {})
        : m_solid(&solid),
          m_box(InterferenceChecker::solidBounds(solid)),
          m_exact(isExact(solid)),
          m_makeFacets(std::move(facets)) {}

    const topo::Solid& solid() const { return *m_solid; }
    const BoundingBox& box() const { return m_box; }
    bool exact() const { return m_exact; }
    /// Itself, where it is faceted; else its facets, made once, when the first pair asks: the
    /// caller's, or cut here as finely as a feature is by default. The exact solid itself where it
    /// cannot be cut: its faces are read as their meshes then, or that says why it cannot be read.
    const topo::Solid& faceted() {
        if (!m_exact) return *m_solid;
        if (!m_asked) {
            m_asked = true;
            if (m_makeFacets) m_facets = m_makeFacets();
            if (!m_facets) m_facets = facetExact(*m_solid, FacetPlan{}).solid;
        }
        return m_facets ? *m_facets : *m_solid;
    }

    struct Body {
        const topo::Solid* solid = nullptr;
        BoundingBox box;
    };
    /// Its bodies, each one solid: they may touch one another, which an operand of one exact
    /// Boolean may not. Taken apart once, when the first pair asks.
    const std::vector<Body>& bodies() {
        if (!m_bodies.empty()) return m_bodies;
        if (m_solid->shells().size() > 1) m_apart = Pattern::separate(*m_solid);
        if (m_apart.size() < 2) return m_bodies = {{m_solid, m_box}};
        for (const auto& body : m_apart) {
            m_bodies.push_back({body.get(), InterferenceChecker::solidBounds(*body)});
        }
        return m_bodies;
    }

private:
    const topo::Solid* m_solid;
    BoundingBox m_box;
    bool m_exact;
    std::function<std::unique_ptr<topo::Solid>()> m_makeFacets;
    bool m_asked = false;
    std::unique_ptr<topo::Solid> m_facets;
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

/// What two exact solids share, on their true faces: none where they only touch.
Shared sharedExactly(Candidate& a, Candidate& b) {
    Shared shared;
    shared.resolved = true;
    for (const Candidate::Body& of : a.bodies()) {
        for (const Candidate::Body& with : b.bodies()) {
            if (!of.box.intersects(with.box)) continue;
            const auto common = exact::combine(*of.solid, *with.solid, BooleanType::Intersect);
            if (common.outcome == exact::BooleanOutcome::Cancelled) return {};
            if (common.outcome == exact::BooleanOutcome::Refused) {
                // One pair of bodies not worked out leaves the volume of the others a part of it.
                Shared unknown;
                unknown.any = true;
                unknown.box = overlapBox(a.box(), b.box());
                unknown.problem = common.reason;
                return unknown;
            }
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

/// Whether two solids, either of them faceted, share interior volume, by their facets.
bool facetsInterfere(Candidate& one, Candidate& other, std::string* problem) {
    // Interference = the Boolean intersection encloses real volume.  This
    // reuses the CSG face splitting and classification; the previous
    // edge-crosses-face heuristic missed exactly-grazing configurations
    // (crossing points landing on triangulation diagonals of symmetric
    // geometry), and surface touching must not count as interference.
    // An exact solid no facets can be cut from is read as the meshes of its
    // faces; one that cannot be meshed leaves the pair to be looked at, with
    // why, as one too fine to work out is.
    std::vector<BoundaryPolygon> polysA;
    std::vector<BoundaryPolygon> polysB;
    try {
        polysA = BoundaryMesh::extractFacePolygons(one.faceted());
        polysB = BoundaryMesh::extractFacePolygons(other.faceted());
    } catch (const std::runtime_error& e) {
        if (problem != nullptr) *problem = e.what();
        return true;
    }
    if (polysA.empty() || polysB.empty()) return false;

    // The tolerances of the parts' size, as BooleanOp takes them.
    BoundingBox both = one.box();
    both.expand(other.box());
    const CsgTolerance tol = CsgTolerance::of(both.min(), both.max());
    // Only the volume counts, not how the faces are cut up: convex faces go
    // in whole (csgPieces), and parts of many facets are checked in time.
    std::vector<CsgPolygon> fragments;
    try {
        fragments =
            csgExecute(csgPieces(polysA, true, tol.plane), csgPieces(polysB, false, tol.plane),
                       BooleanType::Intersect, tol.plane, CsgFragments::Fewest);
    } catch (const CsgCancelled&) {
        return false;  // the check stops before the next pair
    } catch (const CsgTooComplex&) {
        // Too finely faceted, through and through, to work out in time:
        // their boxes overlap, and they are reported, to be looked at, not
        // passed as clear.
        return true;
    }
    if (fragments.empty()) return false;
    const double extent = (both.max() - both.min()).length();
    return std::abs(csgVolume(fragments)) > kMinInterferenceFraction * extent * extent * extent;
}

/// What two solids share.
Shared sharedBy(Candidate& a, Candidate& b) {
    if (!a.box().intersects(b.box())) return {};
    if (a.exact() && b.exact()) return sharedExactly(a, b);
    Shared shared;
    shared.any = facetsInterfere(a, b, &shared.problem);
    if (!shared.any) return shared;
    shared.box = overlapBox(a.box(), b.box());
    // Not measured where it could not be worked out: the Boolean would fail alike.
    if (!shared.problem.empty()) return shared;
    if (const auto common = BooleanOp::execute(a.faceted(), b.faceted(), BooleanType::Intersect)) {
        shared.volume = MassPropertiesCalculator::compute(*common).volume;
        shared.resolved = true;
    }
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
    if (!one.box().intersects(other.box())) return false;
    if (!one.exact() || !other.exact()) return facetsInterfere(one, other, problem);
    Shared shared = sharedExactly(one, other);
    if (problem != nullptr) *problem = std::move(shared.problem);
    return shared.any;
}

std::vector<InterferencePair> InterferenceChecker::check(
    const std::vector<const topo::Solid*>& solids, const std::atomic<bool>* cancelled) {
    return check(solids, {}, cancelled);
}

std::vector<InterferencePair> InterferenceChecker::check(
    const std::vector<const topo::Solid*>& solids, const std::vector<std::size_t>& owners,
    const std::atomic<bool>* cancelled, const Facets& facets) {
    std::vector<InterferencePair> pairs;
    // A pair of many facets stops as soon as the check is cancelled.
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
        std::function<std::unique_ptr<topo::Solid>()> make;
        if (facets) make = [&facets, i] { return facets(i); };
        Candidate& candidate = candidates.emplace_back(*solids[i], std::move(make));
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
