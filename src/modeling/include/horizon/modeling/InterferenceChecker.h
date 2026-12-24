#pragma once

#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "horizon/math/BoundingBox.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// One interfering pair reported by the checker.
struct InterferencePair {
    size_t indexA;
    size_t indexB;
    /// Around the material they share, of two exact solids; else what their
    /// two boxes have in common, which it is in.
    math::BoundingBox overlapBounds;
    /// Volume of material the two solids share: their Boolean intersection,
    /// integrated.  How much two parts clash is what decides whether it is a
    /// press fit or a design error. Of two exact solids it is on their true
    /// faces, to 1e-9 of it. A solid of several bodies is taken body by body:
    /// what two of its own bodies both fill is counted twice, as its volume
    /// counts it.
    double volume = 0.0;
    /// False when the intersection Boolean could not resolve the overlap
    /// (a degenerate, near-touching configuration); the pair is still
    /// reported, because the narrow phase found it, but @c volume is 0.
    bool volumeResolved = false;
    /// Why the pair could not be worked out, when it could not: the exact
    /// Boolean's reason, or, where either is faceted, a face of the other that
    /// the read point cannot mesh, which face and why (BoundaryMesh's reason).
    /// Such a pair is reported, to be looked at, not passed as clear, with no
    /// volume. Empty otherwise.
    std::string problem;
};

/// Detects overlapping solids in an assembly (world-space input).
///
/// Broad phase: an R*-tree of AABBs yields O(n log n) candidate pairs.
///
/// Narrow phase, of two exact solids (every face with its exact surface): what
/// they have in common on their true faces (exact::combine), each body of one
/// with each of the other. A pin as large as its hole does not interfere, and
/// one a thousandth of a millimetre larger does, by just the ring it is larger
/// by.
///
/// Narrow phase, where either is faceted, both by their facets, an exact one's as the caller has
/// them or cut here: a robust triangle-mesh overlap test on each candidate — an edge of one mesh
/// crossing a face of the other, or one solid being contained in the other (point-in-solid by ray
/// parity). The test, not the Boolean, decides *whether* a pair interferes; the Boolean
/// intersection then measures *how much* (InterferencePair::volume).  Solids that only touch —
/// sharing a face or tangent along a line — do not interfere.
class InterferenceChecker {
public:
    /// Gives the facets of the solid at a place in the list checked, placed as it is, or null where
    /// they are not at hand. Asked for only where an exact solid is checked against a faceted one.
    using Facets = std::function<std::unique_ptr<topo::Solid>(std::size_t index)>;

    /// Find every interfering pair among @p solids (each already in world
    /// space). Once @p cancelled is set, the check stops before the next
    /// candidate pair and returns the pairs found by then.
    static std::vector<InterferencePair> check(const std::vector<const topo::Solid*>& solids,
                                               const std::atomic<bool>* cancelled = nullptr);
    /// The same, but for the pairs of one owner: @p owners says whose each of
    /// @p solids is, and two of one are not checked against each other (the
    /// parts of a subassembly that is placed as one).
    static std::vector<InterferencePair> check(const std::vector<const topo::Solid*>& solids,
                                               const std::vector<std::size_t>& owners,
                                               const std::atomic<bool>* cancelled = nullptr,
                                               const Facets& facets = {});

    /// True if two world-space solids share interior volume. True too where
    /// that cannot be worked out (InterferencePair::problem), with why in
    /// @p problem: reported, to be looked at, not passed as clear.
    static bool solidsInterfere(const topo::Solid& a, const topo::Solid& b,
                                std::string* problem = nullptr);

    /// The box round a solid: its vertices, and the bulge of its exact faces,
    /// which their vertices leave out (exact::boundsOf).
    static math::BoundingBox solidBounds(const topo::Solid& solid);
};

}  // namespace hz::model
