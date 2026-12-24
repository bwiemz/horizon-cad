#pragma once

// Where a blend stops, at one end of its edge: on the surface of the face it ends at.

#include <array>
#include <memory>
#include <string>

#include "../exactboolean/Operand.h"
#include "Body.h"
#include "Roll.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// One end of a blend. What has a left and a right has them in that order, as the blend's own
/// half-edge has its faces.
struct End {
    const topo::Vertex* corner = nullptr;  ///< of the part, where the edge ends
    const topo::Face* face = nullptr;      ///< the one it ends at
    /// Whether the way out of the blend there, on along the edge, is against the normal of that
    /// face's surface.
    bool reversed = false;
    std::array<math::Vec3, 2> at;     ///< where the lines the ball touches along come to it
    std::array<double, 2> stop = {};  ///< and their parameters there
    /// From the corner to each of those, along where its surface crosses the face there.
    std::array<Stretch, 2> side;
    /// Whether that runs off the part's own edge there, into the face.
    std::array<bool, 2> beyond = {};
    /// From the left one to the right, where its surface crosses what the ball leaves.
    Stretch across;
    std::string problem;    ///< why it cannot end there; empty where it can
    bool tooLarge = false;  ///< whether a smaller ball may, all the same
};

/// Where the blend @p rolled of @p along stops at the end of that half-edge, or where @p atStart at
/// its start: all but `across`. @p reach is how far the part reaches.
///
/// The face it ends at is the one between its two faces round the corner, and its surface is
/// followed past its own border where that face does not go on and one of the two does, as where an
/// edge comes to an inner corner. A blend stops nowhere on the way there, so what the ball touches
/// is followed from the corner along the one crossing curve of each face with that surface.
///
/// Refused where several faces lie between the two, where the ball passes the end of the edge it
/// runs down there, and where the edge runs along the face it ends at.
End endOf(const topo::HalfEdge& along, bool atStart, const Rolled& rolled, double reach,
          const math::ModelTolerance& tolerance);

/// Finds @p end's `across`; why not in its problem.
void crossAt(End& end, const Rolled& rolled, double reach, const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
