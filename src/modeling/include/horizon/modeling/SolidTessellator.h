#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <vector>

#include "horizon/geometry/MeshData.h"
#include "horizon/modeling/TrimmedFaceMesher.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// Converts a solid into a triangle mesh (geo::MeshData), for the display: each face meshed on its
/// exact surface (TrimmedFaceMesher) at the display's angle, and shaded by its normals.
class SolidTessellator {
public:
    /// The least chord tolerance a part is drawn at, in model units: a part's own is
    /// displayTolerance(), which is this for a part up to about 793 across (Ruling 29's step).
    static constexpr double kDisplayTolerance = 0.1;
    /// A large part is drawn to this much of its size (topo::exactExtent, its diagonal), not to
    /// kDisplayTolerance: the owner's choice. The mesh is cached in the part file and loaded for
    /// every part of an assembly, and at 0.1 a part metres across was hundreds of thousands of
    /// triangles, whatever the angle (the Moon buggy, 4.49 m across: 329k, its wheels' spheres
    /// and tori alone 302k; 49k at 1.5e-4 of its diagonal, 50k at the quarter-octave step below
    /// it, displayTolerance()).
    static constexpr double kDisplayRelativeTolerance = 1.5e-4;
    /// How many steps an octave of the display tolerance is cut into (Ruling 29): a large part's
    /// tolerance is kDisplayTolerance x 2^(k / 4), the step at or below the owner's.
    static constexpr double kDisplayStepsPerOctave = 4.0;
    /// The angle an exact face's mesh is drawn at (MeshOptions::maxAngle, between neighbouring
    /// triangles' normals), in radians: the owner's choice, coarser than MeshOptions' own 0.35.
    /// The mesh is cached in the part file and loaded for every part of an assembly, so it is
    /// kept light; at 0.5 rad (about 29 degrees) it still shades smoothly by the surface's
    /// normals. Where the angle, not the tolerance, sets a round edge's chords, they turn by half
    /// of it: 26 a turn, where 0.35 made 36.
    static constexpr double kDisplayMaxAngle = 0.5;

    /// Tessellate all faces of @p solid and return a merged mesh: one entry of faceTags for each
    /// face, which each of its triangles names (triangleFaces), and the edges the part shows, along
    /// their curves.
    /// @param tolerance  Chord-height tolerance of the faces and the edges, absolute. The angle is
    ///                   kDisplayMaxAngle, whatever the tolerance.
    /// A face that cannot be meshed at @p tolerance is tried at a quarter of it, and at a quarter
    /// of that.
    /// Nothing is thrown for a face that cannot be meshed: it is left out of the mesh, and with
    /// @p problem given, that says which and why ("<tag>: <reason>"; empty when every face was
    /// meshed). A seam (an edge with the face on both sides) is not shown. @p cancelled is looked
    /// at between faces: once it is set, none is meshed, and the first's reason is "cancelled".
    /// Each face for which @p finenessOf is given is meshed at what that says in place of both, and
    /// so are the edges, each at the finer of its faces'.
    static geo::MeshData tessellate(
        const topo::Solid& solid, double tolerance, std::string* problem = nullptr,
        const std::atomic<bool>* cancelled = nullptr,
        const std::function<MeshFineness(const topo::Face&)>& finenessOf = {});

    /// As above, at displayTolerance(@p solid): the part as it is drawn.
    static geo::MeshData tessellate(const topo::Solid& solid);

    /// The chord tolerance a part of size @p extent (topo::exactExtent, its diagonal) is drawn at.
    /// The owner's choice is max(kDisplayTolerance, kDisplayRelativeTolerance x size): 0.1 up to
    /// about 667 across, where 1.5e-4 of the size passes it, so that a large part's mesh, cached
    /// in its part file and loaded for every part of an assembly, stays light. Above that it is
    /// stepped down to a quarter octave (Ruling 29): kDisplayTolerance x 2^(k / 4), the largest
    /// such step not above the owner's, so never coarser than it, and at most 19% finer. Each
    /// step spans 19% of size, so a part a little larger or smaller (a body moved, a radius
    /// edited) keeps its tolerance, and every other body of it its mesh (an exact part keeps each
    /// body's mesh while its tolerance holds). A part up to about 793 across (where the owner's
    /// choice reaches the first step above 0.1, 0.1 x 2^(1/4)), or one whose size is not a
    /// positive finite number, is drawn to kDisplayTolerance exactly.
    static double displayTolerance(double extent);

    /// The chord tolerance @p solid is drawn at: displayTolerance() of its size (topo::exactExtent,
    /// the diagonal of the box round its vertices and exact edges, the size its model tolerance
    /// comes from).
    static double displayTolerance(const topo::Solid& solid);

    /// The chord tolerance a part of @p bodies is drawn at: displayTolerance of the solid they are
    /// joined into, from the size of them all (topo::exactExtent of them together), found before
    /// they are joined, so that each can be meshed on its own at the part's tolerance.
    static double displayTolerance(const std::vector<const topo::Solid*>& bodies);
};

}  // namespace hz::model
