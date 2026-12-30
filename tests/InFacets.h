#pragma once

// Bodies in facets, and in the flat faces that an import is of which could not be read whole: what
// other systems' files bring, for the tests of what reads such a part. For no test of how an import
// comes to be in facets (tests/fileio/BodyInFacets.h has files for those).

#include <algorithm>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"
#include "horizon/topology/Solid.h"

namespace hz::test {

/// @p exact with each face's surface and each edge's curve as the splines that a STEP file's are
/// read as, beside its exact ones. Null where it has a face or an edge without.
inline std::unique_ptr<topo::Solid> withCarriers(const topo::Solid& exact) {
    auto read = model::Pattern::transformed(exact, math::Mat4::identity());
    const math::ModelTolerance tolerance = topo::exactTolerance(exact);
    for (topo::Edge& edge : read->edges()) {
        if (!edge.exactCurve) return nullptr;
        edge.curve = edge.exactCurve->toNurbs(std::min(edge.curveStart, edge.curveEnd),
                                              std::max(edge.curveStart, edge.curveEnd));
    }
    for (topo::Face& face : read->faces()) {
        if (!face.exactSurface) return nullptr;
        math::BoundingBox box;
        const auto add = [&](const topo::Wire* loop) {
            std::vector<const topo::HalfEdge*> ring;
            if (!topo::loopHalfEdges(face, *loop, ring)) return;
            std::vector<double> joins;
            for (const topo::HalfEdge* side : ring) {
                joins.push_back(topo::joinAllowance(*side, tolerance));
            }
            const geo::Surface& surface = *face.exactSurface;
            topo::LoopPolygon laid;
            topo::unwrapLoop(ring, topo::kLoopSamples, surface, topo::uPeriod(surface),
                             topo::vPeriod(surface), joins, laid);
            for (const topo::LoopSegment& chord : laid) {
                box.expand(math::Vec3(chord.a.x, chord.a.y, 0.0));
                box.expand(math::Vec3(chord.b.x, chord.b.y, 0.0));
            }
        };
        add(face.outerLoop);
        for (const topo::Wire* hole : face.innerLoops) add(hole);
        face.surface =
            face.exactSurface->toNurbs(box.min().x, box.max().x, box.min().y, box.max().y);
        // Facing out of the part, as a file's are read.
        if (face.reversed) {
            face.surface = std::make_shared<geo::NurbsSurface>(face.surface->reversedU());
        }
    }
    return read;
}

/// @p exact as one that was read and could not be made exact is: on its splines alone. Null where
/// it has a face or an edge without.
inline std::unique_ptr<topo::Solid> onCarriersAlone(const topo::Solid& exact) {
    auto read = withCarriers(exact);
    if (!read) return nullptr;
    for (topo::Face& face : read->faces()) face.exactSurface = nullptr;
    for (topo::Edge& edge : read->edges()) {
        edge.exactCurve = nullptr;
        for (topo::HalfEdge* side : {edge.halfEdge, edge.halfEdge->twin}) side->pcurve = nullptr;
    }
    return read;
}

/// @p exact cut into flat facets as an import is, @p perTurn to the turn: `<face>/facet:<k>`, each
/// knowing the surface it stands for, and `<edge>/chord:<k>`, each its curve. Null where it cannot
/// be.
inline std::unique_ptr<topo::Solid> inFacets(const topo::Solid& exact, int perTurn = 32) {
    const auto read = withCarriers(exact);
    if (!read) return nullptr;
    auto cut = model::facetCurved(*read, 2.0 * std::numbers::pi / perTurn);
    if (!cut.solid) return nullptr;
    model::nameEdgesLogically(*cut.solid);
    return std::move(cut.solid);
}

/// @p exact as an import is that could not be read whole: inFacets(), each facet an exact plane.
/// Null where it cannot be.
inline std::unique_ptr<topo::Solid> asFlatImport(const topo::Solid& exact) {
    const auto read = withCarriers(exact);
    return read ? model::exact::flatForm(*read, model::nameEdgesLogically).solid : nullptr;
}

}  // namespace hz::test
