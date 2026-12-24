#pragma once

// Where a blend stops, at one end of its edge: on the surface of the face it ends at, or where it
// carries on along the next.

#include <array>
#include <memory>
#include <string>

#include "../exactboolean/Operand.h"
#include "Band.h"
#include "Body.h"
#include "Chain.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// One end of a blend. What has a left and a right has them in that order, as the blend's own
/// half-edge has its faces.
struct End {
    const topo::Vertex* corner = nullptr;  ///< of the part, where the edge ends
    const topo::Face* face = nullptr;      ///< the one it ends at; null where it carries on
    /// Whether the way out of the blend there, on along the edge, is against the normal of that
    /// face's surface.
    bool reversed = false;
    std::array<math::Vec3, 2> at;     ///< where the band's two lines come to it
    std::array<double, 2> stop = {};  ///< and their parameters there, where it stops
    /// From the corner to each of those, along where its surface crosses the face there. Where it
    /// carries on: along the edge between the two faces there, and none where they are one.
    std::array<Stretch, 2> side;
    /// Whether that runs off the part's own edge there, into the face.
    std::array<bool, 2> beyond = {};
    /// From the left one to the right, where its surface crosses the band's, or where the one band
    /// goes over into the next: none where the two bands are one surface.
    Stretch across;
    std::string problem;    ///< why it cannot end there; empty where it can
    bool tooLarge = false;  ///< whether a smaller blend may, all the same
};

/// Where the blend @p band of @p along stops at the end of that half-edge, or where @p atStart at
/// its start: all but `across`. @p reach is how far the part reaches.
///
/// The face it ends at is the one between its two faces round the corner, and its surface is
/// followed past its own border where that face does not go on and one of the two does, as where an
/// edge comes to an inner corner. A blend stops nowhere on the way there, so where the band ends
/// is followed from the corner along the one crossing curve of each face with that surface.
///
/// Refused where several faces lie between the two, where the blend passes the end of the edge it
/// runs down there, and where the edge runs along the face it ends at.
End endOf(const topo::HalfEdge& along, bool atStart, const Band& band, double reach,
          const math::ModelTolerance& tolerance);

/// Where the blend @p before of @p from goes over into @p after, that of @p to, which carries on
/// from it: in the plane across them both at the corner between them.
///
/// Refused where the two do not come to the same there, and where they pass the end of an edge
/// between two faces that they go over.
End jointOf(const Taken& from, const Band& before, const Taken& to, const Band& after,
            const math::ModelTolerance& tolerance);

/// Finds @p end's `across`; why not in its problem.
void crossAt(End& end, const Band& band, double reach, const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
