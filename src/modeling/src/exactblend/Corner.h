#pragma once

// What lies round a corner of the part where blends stop, go over into one another or meet.

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Band.h"
#include "Body.h"
#include "Chain.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// A blend that comes to a corner: the half-edge it runs along, and whether that starts there.
struct Arrival {
    const topo::HalfEdge* along = nullptr;
    bool atStart = false;
    const Band* band = nullptr;

    /// The half-edge that comes to the corner.
    const topo::HalfEdge& in() const { return atStart ? *along->twin : *along; }
};

/// The places round a corner and the runs between them. Each is there once, for all the faces of
/// the tool that it bounds.
struct Corner {
    struct Place {
        math::Vec3 at;
        double tolerance = 0.0;
    };
    /// Where a blend's surface crosses another: of the arrival numbered first, and of the other
    /// one, or of a face of the part.
    struct Crossing {
        std::size_t one = 0, other = 0;
        const topo::Face* face = nullptr;
    };
    struct Run {
        Stretch along;                   ///< no curve until it is found (findCrossings)
        std::size_t from = 0, to = 0;    ///< places
        const topo::Face* on = nullptr;  ///< the part's face it is to lie on, off that one's edges
        Crossing crossing = {};
    };
    /// A run, as a face's border goes along it.
    struct Step {
        std::size_t run = 0;
        bool forward = true;

        Step back() const { return {run, !forward}; }
    };
    /// Where a blend ends. What has a left and a right has them in that order, as the blend's own
    /// half-edge has its faces.
    struct Ending {
        std::array<double, 2> stop = {};     ///< the parameters its two lines stop at
        std::array<std::size_t, 2> at = {};  ///< and the places
        /// From the corner to each of those, round the part's face on that side; none where that
        /// face goes on into the next blend's.
        std::array<std::vector<Step>, 2> out;
        /// From the left one to the right; none where its surface goes on into the next blend's.
        std::vector<Step> across;
    };
    /// A face of the tool that only this corner has.
    struct Cap {
        std::shared_ptr<const geo::Surface> surface;
        bool reversed = false;
        std::vector<Step> round;  ///< its border, in any order
        std::size_t of = 0;       ///< the arrival it goes by
        enum class Kind {
            End,    ///< on the surface of a face the blend ends at
            Patch,  ///< a piece of the ball
            Over    ///< of the blend itself, between two that go over into one another
        } kind = Kind::End;
    };

    std::vector<Place> places;  ///< the part's own corner first
    std::vector<Run> runs;
    std::vector<Ending> ends;  ///< of each arrival
    std::vector<Cap> caps;
    std::string problem;    ///< why there is none; empty where there is
    std::size_t at = 0;     ///< the arrival that has it
    bool tooLarge = false;  ///< whether there may be one for a smaller blend
};

/// Where the one blend @p end stops: on the faces that lie between its own two round the corner.
/// @p reach is how far the part reaches.
///
/// Where it stops on one face, that one's surface is followed past its own border where the face
/// does not go on and one of the blend's two does, as where an edge comes to an inner corner. A
/// blend stops nowhere on the way there, so where the band ends is followed from the corner along
/// the one crossing curve of each face with that surface. Where it stops on several, it is to come
/// out at each of them, across each edge between them.
///
/// Refused where the blend passes the end of an edge it crosses or runs down there, and where the
/// edge runs along a face it ends at.
Corner stopOf(const Arrival& end, double reach, const math::ModelTolerance& tolerance);

/// Where the blend @p from, which ends there, goes over into @p to, which starts there and carries
/// on from it, both of @p size: in the plane across them both, where the edge between two of their
/// faces is in that.
///
/// Where that edge leans over the one or the other, as on a part with a draft, a ball goes over
/// where its line comes to it. A chamfer is measured in the planes square to the part's edge: past
/// the corner, or before it, to the face it has not left there, or has come to already. That piece
/// is a face of its own, between the two.
///
/// Where that edge is a crease that comes to nothing at the corner, as where a side of a square
/// goes over into a part of a circle, the faces are smooth there and nowhere beside it: the two
/// then meet as they do at a corner that is none of a smooth line, see mitreOf.
///
/// Refused where the two do not come to the same there, as where edges on both their sides lean
/// each its own way, and where they pass the end of an edge between two faces that they go over.
Corner jointOf(const Arrival& from, const Arrival& to, const Sizes& size, double reach,
               const math::ModelTolerance& tolerance);

/// The same of two parts of one edge, at a place of that, @p at, which is no corner of the part.
Corner jointWithin(const Arrival& from, const Arrival& to, const Corner::Place& at,
                   const math::ModelTolerance& tolerance);

/// Where the blend of a ring, @p end, comes round to where it starts.
Corner ringOf(const Arrival& end);

/// Whether @p one and @p two have a face in common at the corner they both come to, and no more
/// than one edge between their other faces there.
bool canMitre(const Arrival& one, const Arrival& two);

/// The one edge between the two faces that @p one and @p two, which canMitre, do not share, as it
/// leaves the corner; null where they share both.
const topo::HalfEdge* edgeBetween(const Arrival& one, const Arrival& two);

/// Where @p one and @p two, which canMitre, meet: each runs on, past the corner where the part
/// goes round that, until the two surfaces cross. Where the one comes farther down the edge between
/// their other faces than the other, what is between is on the face there, or on its surface.
Corner mitreOf(const Arrival& one, const Arrival& two, double reach,
               const math::ModelTolerance& tolerance);

/// Where @p ends meet, all of them left by balls of @p radius: at the piece of the one ball that
/// touches all the faces there.
///
/// Refused where an edge of the corner is not among them, and where there is no such ball.
Corner ballOf(const std::vector<Arrival>& ends, double radius, double reach,
              const math::ModelTolerance& tolerance);

/// Finds the runs of @p corner, that of @p ends, that are where two surfaces cross. Why not is its
/// problem.
void findCrossings(Corner& corner, const std::vector<Arrival>& ends, double reach,
                   const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
