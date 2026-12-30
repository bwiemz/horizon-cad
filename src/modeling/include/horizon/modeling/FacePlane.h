#pragma once

#include <optional>
#include <string>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// A flat face's plane (Phase 157): the middle of its outline, and the way
/// it faces, out of the part (unit length).
struct FacePlane {
    math::Vec3 origin;
    math::Vec3 normal;
};

/// @p face's plane, that of its exact surface, through the middle of its outline and facing out of
/// its solid. Nullopt when it is not flat, or stands for a round face it is a flat piece of
/// (topo::Face::analyticSurface).
std::optional<FacePlane> planeOf(const topo::Face& face);

/// A face's name as what refers to it keeps it: without the `/piece:<n>` a
/// Boolean gives each piece of a face it splits (or an edge it keeps: see
/// wholeEdgeName()), so it names the face whole, split or not, and the face
/// again once nothing splits it. In an edge's name, of each of its two faces.
std::string wholeFaceName(const std::string& tag);

/// The plane of the flat face named @p name in @p solid, a name as
/// wholeFaceName() gives it: every piece of the face, which must share one
/// plane. A facet of a face (`<face>/facet:<k>`), by a name from before parts
/// were exact, is that face where it is flat. Nullopt, and why in @p why ("is
/// not there", "is no longer flat"), otherwise.
std::optional<FacePlane> planeOfFace(const topo::Solid& solid, const std::string& name,
                                     std::string* why = nullptr);

/// planeOfFace() of a part in several solids, each with any of the face's pieces. An exact face
/// (topo::Face::exactSurface) is on its surface's own plane, whatever it is cut into for anything
/// else; and it is found by the names of the faces it took in, flush with it
/// (topo::Face::alsoNamed), where no face goes by the name itself.
std::optional<FacePlane> planeOfFace(const std::vector<const topo::Solid*>& solids,
                                     const std::string& name, std::string* why = nullptr);

}  // namespace hz::model
