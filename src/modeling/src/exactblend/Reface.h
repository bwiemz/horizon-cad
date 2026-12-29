#pragma once

// A body with its faces on other surfaces: its edges and corners are where those meet.

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "Net.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// The face a face of a net becomes.
struct NewFace {
    /// Null where there is none: its neighbours meet in its place, being smooth with it, as those
    /// of a rounding do.
    std::shared_ptr<const geo::Surface> surface;
    bool reversed = false;
    bool isMoved = true;  ///< @c surface is not the one it was on
    std::string name;
    /// How far @c surface, one that is fitted, is moved along the normals of the one it was on;
    /// nothing where it is no such one.
    std::optional<double> by = {};
};

/// What became of an edge of the body, or of a face that had no surface.
struct Fate {
    std::vector<const topo::Edge*> was;  ///< one after another; none where it is a face's
    int instead = -1;                    ///< the number of the face that it is in the place of
    std::vector<const topo::Edge*> is;   ///< in more than one where a seam comes to it
};

/// What refaced() gives.
struct Refaced {
    std::unique_ptr<topo::Solid> body;
    std::string problem;  ///< why there is none; empty where there is
    /// Whether that is no lack of room: what stands there could not be found.
    bool isLost = false;
    /// Of each edge there was that has a place still, and of each face that has none.
    std::vector<Fate> fates = {};
};

/// How faces are moved.
struct RefaceRules {
    /// Where a place goes that is on two faces that go over into one another smoothly, both of
    /// which are moved, by the way out of the body there; along that way, where this is none.
    std::function<math::Vec3(const math::Vec3& at, const math::Vec3& out)> along;
    /// None but those with no surface may go.
    bool keepsAll = false;
    /// How far from where it should be a corner @p at is that is one of several made of the one
    /// that was at @p was. Of all ways to divide that, one of the least is taken, and of those one
    /// that leaves the least inside; the latter alone, where this is none.
    std::function<double(const math::Vec3& was, const math::Vec3& at)> strays;
};

/// The body of @p net with its faces as @p faces has them, by their numbers.
///
/// Each corner goes to where its faces' new surfaces meet, being followed from where it was as
/// those go from where they were; and each edge along the curve its two surfaces cross in, past the
/// places its own have gone to. Where two faces go over into one another smoothly they do so still:
/// their edge is the old one, each place of it moved as @p rules say. So is one that they all but
/// go over at, somewhere along it, being creased elsewhere: where two such surfaces touch, or cross
/// more than once, that tells which crossing is the edge.
///
/// A face that is turned over by that, both its sides having crossed one another, as a bevel
/// narrower than a wall, goes: its neighbours meet in its place. So does one with no surface.
/// Anything else that is left no place is a problem, with the faces named.
Refaced refaced(Net net, std::vector<NewFace> faces, const math::ModelTolerance& tolerance,
                const RefaceRules& rules = {});

}  // namespace hz::model::exact
