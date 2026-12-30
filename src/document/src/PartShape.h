#pragma once

// A part as a build made it and as it is drawn. Private to the document module: FeatureTree's build
// makes it from the bodies it built (BuiltPart), and the Document holds it for its accessors and
// the next build.

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "BuiltPart.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/topology/Solid.h"

namespace hz::doc {

/// One body of a part as a build meshed it, never changed after: what a later build reuses while
/// the body, and how finely it is drawn, are as they were.
struct BodyMesh {
    /// What it was made from, hashed: the body's definition and its faces' and edges' names (as
    /// PartShape::madeFrom has them, for one body), and how finely it was meshed, which is the
    /// part's display tolerance (model::SolidTessellator::displayTolerance of all its bodies) and
    /// what its features ask for (DrawnFineness). A body alike in a part whose tolerance has
    /// changed is meshed again, at the new one: a part that has grown past about 793 across, or one
    /// past it whose size has crossed a quarter-octave step of its tolerance (Ruling 29).
    std::uint64_t fingerprint = 0;
    /// Its mesh, as PartShape::mesh is made. Null where the part's mesh holds it, which says where
    /// (`within`): a part of many bodies keeps its triangles once (PartShape::meshOf cuts it out).
    std::shared_ptr<const geo::MeshData> mesh;
    /// A stretch of the part's mesh: how many vertices, indices, faces and edges come before it,
    /// and are in it.
    struct Stretch {
        std::size_t vertex = 0, vertices = 0;
        std::size_t index = 0, indices = 0;
        std::size_t face = 0, faces = 0;
        std::size_t edge = 0, edges = 0;
    };
    std::optional<Stretch> within;
    /// Which of its faces could not be drawn, and why. Empty where each was.
    std::string notDrawn;
};

/// A part as one build made it, never changed after: shared by the document that shows it and by
/// the later builds that reuse it.
struct PartShape {
    /// The part: its bodies, gathered.
    std::shared_ptr<const topo::Solid> solid;
    /// Its mesh, as the display draws it: its bodies' meshes (`bodies`) one after the other, each
    /// body's vertices, triangles and edges after those before it. Each body is meshed on its own
    /// (model::SolidTessellator::tessellate: each face's triangles, wound outward, their corners
    /// shared and shaded by the surface's normals; one faceTags entry a face, by its name; its
    /// edges but its seams, along their curves), at the part's display tolerance, but for the faces
    /// of a feature that asks for another fineness (DrawnFineness). A face that cannot be meshed is
    /// left out, as `note` says.
    std::shared_ptr<const geo::MeshData> mesh;
    /// Whether every face of it is as finely drawn as any other's.
    bool isDrawnAlike = true;
    /// What there is to say of it, as a kind (Document::partNoteKind), which the window words, and
    /// its detail: which faces are not drawn, body by body, joined by "; ", or
    /// BuiltPart::flatImports().
    PartNoteKind noteKind = PartNoteKind::None;
    std::string note;
    /// What it was made from: each body's definition (its counts, and each face's surface and each
    /// edge's curve, bit for bit) and its faces' and edges' names, in order, how finely each
    /// feature is drawn, and what was said of its flat imports. A build whose part says the same
    /// reuses it whole. Empty for one whose drawing failed for something that may not happen again
    /// (an exception): never reused.
    std::string madeFrom;
    std::vector<BodyMesh> bodies;  ///< each body of it, in order
    /// The mesh of the @p k-th of `bodies`, its own or cut out of the part's.
    std::shared_ptr<const geo::MeshData> meshOf(std::size_t k) const;
    /// How many of `bodies` the build that made it meshed: each other one was a previous shape's
    /// body (BodyMesh::fingerprint the same). 0 for one reused whole.
    std::size_t bodiesMeshed = 0;
};

/// The shape of @p part, which has bodies: @p previous when it was made from the same (madeFrom),
/// so that nothing is meshed again (its solid, mesh and bodies, with bodiesMeshed 0); otherwise
/// made now, from the part's bodies, which it takes. Made now, each body whose fingerprint
/// (BodyMesh::fingerprint) is one of @p previous's bodies' takes that body's mesh, and each other
/// is meshed on its own. @p fineness says, by featureID(), how finely a feature's faces are drawn
/// where that is not as any other's: a face that cannot be meshed so is as near it as it can be.
///
/// It is a step of the build's own on @p control (a meshing that takes seconds is not shown as
/// done), and it stops between faces when the build is cancelled: null then. One whose meshing
/// threw, whatever it threw, has the solid, no triangles and a note that says so; null where not
/// even that can be had. Never throws.
std::shared_ptr<const PartShape> makeShape(BuiltPart& part,
                                           const std::map<std::string, DrawnFineness>& fineness,
                                           const std::shared_ptr<const PartShape>& previous,
                                           BuildControl* control) noexcept;

}  // namespace hz::doc
