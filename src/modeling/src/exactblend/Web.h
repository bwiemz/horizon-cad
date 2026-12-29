#pragma once

// The blends of edges that go over into one another or meet, as one body: the bands along the
// edges, and the corners between them.

#include <array>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Band.h"
#include "Body.h"
#include "Chain.h"
#include "Changing.h"
#include "Corner.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// What the names of a tool's other faces end in: those that lie on the part's own, and those on
/// the surface of the face a blend ends at. None of the first is to be seen on the part.
inline constexpr const char* kOnPart = "/on:";
inline constexpr const char* kAtEnd = "/end:";
/// And what the name of a chamfer's piece between two of its edges ends in: `0` or `1`, by which
/// end of the edge it is named by it is at.
inline constexpr const char* kOver = "/over:";

/// The blends of one body.
struct Web {
    /// An edge of it.
    struct Piece {
        Taken one;
        Part part;       ///< of the edge
        Stretch course;  ///< the edge there
        Band band;
        /// The corner it starts at and the one it ends at, and which of the endings there is its.
        struct Tie {
            std::size_t corner = 0, ending = 0;
        };
        std::array<Tie, 2> ties = {};
    };
    std::vector<Piece> pieces;
    std::vector<Corner> corners;
    /// The part's, of each corner; null where that is within an edge, and the size changes there.
    std::vector<const topo::Vertex*> of;

    /// Why there is none; empty where there is. The piece that has it, and whether there may be
    /// one for smaller blends.
    std::string problem;
    std::size_t at = 0;
    bool tooLarge = false;

    /// Those that come to @p corner, as its endings are.
    std::vector<Arrival> arrivals(std::size_t corner) const;
};

/// What the blends of a web are made by.
struct Making {
    const Operand& part;
    bool round = false;  ///< fillets; else chamfers
    math::ModelTolerance tolerance;
    double reach = 0.0;  ///< how far the part reaches
};

/// The web of @p chains, each of the size of the same place in @p sizes, all edges of which stick
/// out or all of which are inner ones, as far as what makes it fit or not. Of those that end at one
/// corner two meet there in a mitre, and more at a ball's piece, unless @p alone has that corner:
/// there each stops as if the others were not.
///
/// It fits where every line of a band is on its face of the part from corner to corner, and none
/// comes to another there but at its ends.
Web webOf(const std::vector<Chain>& chains, const std::vector<Sizes>& sizes,
          const std::function<bool(const topo::Vertex&)>& alone, const Making& making);

/// What is known of @p face, one of @p part's.
const FaceDomain& domainOf(const Operand& part, const topo::Face& face);

/// Finds what costs more to find, once @p web is known to fit; why not in its problem.
void finish(Web& web, const Making& making);

/// The surface that the face of each piece of @p web is on in its body: one for those that go over
/// into one another on one.
std::vector<std::shared_ptr<const geo::Surface>> surfacesOf(const Web& web);

/// The names of a body's blends: `<feature>/fillet/<edge>` or `<feature>/chamfer/<edge>`, with
/// `/<k>` after it for each piece of an edge along which the size changes one way and then another,
/// and of a ball's piece `<feature>/blend/corner:<k>`.
struct Naming {
    std::string feature;
    bool round = false;
    std::map<const topo::Vertex*, std::size_t> corners;  ///< k of each that may have one

    std::string blend(const Taken& one) const;
    std::string patch(const topo::Vertex& corner) const;
};

/// The body of @p web; null, with why in @p problem, where it is not sound. The names of its blends
/// are put into @p names.
std::unique_ptr<topo::Solid> bodyOf(const Web& web, const Naming& naming,
                                    const math::ModelTolerance& tolerance,
                                    std::vector<std::string>& names, std::string& problem);

}  // namespace hz::model::exact
