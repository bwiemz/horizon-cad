#pragma once

#include <memory>
#include <string>
#include <vector>

#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// Copies of solids, whole or by their bodies: what a pattern, a mirror, a part in several bodies
/// and a component in an assembly are made with. A copy keeps all its geometry, moved with
/// it, and every TopologyID; which copy of a pattern's it is is told by the feature that makes it
/// (`<name>/pattern:<k>`).
class Pattern {
public:
    /// Both solids' shells in one solid, as separate bodies: no Boolean, so
    /// shared material is not merged (exact::combine does that). Topology IDs
    /// are kept. A solid with exact faces faces out as they say
    /// (topo::Face::reversed), whichever way its corners wind, and is copied
    /// as it is; one with none is wound facing out, as `append` does it.
    static std::unique_ptr<topo::Solid> collect(const topo::Solid& a, const topo::Solid& b);

    /// @p source's bodies added to @p into, moved by the rigid @p xform, with
    /// all its geometry moved and every TopologyID kept: `collect`
    /// for many solids, each copied once (collecting pairwise copied what
    /// was gathered again for each one added).
    ///
    /// Exact geometry (Face::exactSurface/reversed, Edge::exactCurve and its range, pcurves,
    /// tolerances) is copied by `append` only when the matrix is a similarity: its upper-left
    /// 3x3 block M has MtM = s^2 I within a relative 1e-9, a reflection allowed. Tolerances scale
    /// by s. For any other matrix (a non-uniform scale or a shear) the copy's exact fields are
    /// left empty: null pointers, ranges 0, `reversed` false. (`transformed` carries them
    /// through any matrix.)
    static void append(topo::Solid& into, const topo::Solid& source, const math::Mat4& xform);

    /// The reverse of `collect`: each body of @p solid as a solid of its own,
    /// with its TopologyIDs. A body is an outer shell together with the
    /// cavities it encloses — an enclosed void is a second shell of the same
    /// body, facing into the void, and stays with it. Bodies come in shell
    /// order.
    static std::vector<std::unique_ptr<topo::Solid>> separate(const topo::Solid& solid);

    /// The shells of each of @p solid's bodies, as `separate` makes them:
    /// its outer shell first, then the cavities it encloses. A cavity that
    /// nothing encloses is a body of its own. For a writer that must say
    /// which shell is which (STEP's BREP_WITH_VOIDS).
    ///
    /// Which is which is told by the volume a shell's exact faces enclose, and
    /// which body a cavity is in by a point of it where more than one body's
    /// box is round it. A shell with a face that is not exact is measured on
    /// its facets or by its corners; so is one whose exact faces cannot be
    /// integrated, which @p notes, when given, is told of with why.
    static std::vector<std::vector<const topo::Shell*>> bodyShells(
        const topo::Solid& solid, std::vector<std::string>* notes = nullptr);

    /// A deep copy of @p source moved by @p xform, with all its
    /// geometry moved with it and every TopologyID kept.  This is how a component
    /// is placed in an assembly's world space. A mirror (Phase 162: a
    /// transform whose determinant is negative) reverses every loop and
    /// surface as it copies them, so the copy faces out as the original does;
    /// `append` does the same.
    ///
    /// Exact geometry is carried through a similarity as `append` carries it.
    /// Through any other affine matrix (a non-uniform scale, a shear) each
    /// typed surface and curve becomes the NURBS it is over its face's box or
    /// its edge's range (geo::Surface::toNurbs, geo::Curve3::toNurbs), which
    /// moves exactly; a NURBS one moves as it is. The pcurves on each face so
    /// converted are refitted with geo::pcurveOn, the tolerances grow to cover
    /// what is measured as the STEP reader's do (topo::ToleranceGrowth), and
    /// the copy is validated. Where any of that fails (a matrix that flattens
    /// the solid, a pcurve that cannot be fitted), the copy keeps no exact
    /// geometry, as for `append`, and @p problem (when given) says why; it is
    /// empty where the copy has it, or where @p source had none. Nothing is
    /// lost through a matrix that moves, turns, mirrors or scales evenly.
    static std::unique_ptr<topo::Solid> transformed(const topo::Solid& source,
                                                    const math::Mat4& xform,
                                                    std::string* problem = nullptr);

    /// Whether @p a and @p b move a point to the same place, to the last few
    /// digits: the same copy twice.
    static bool samePlace(const math::Mat4& a, const math::Mat4& b);
};

}  // namespace hz::model
