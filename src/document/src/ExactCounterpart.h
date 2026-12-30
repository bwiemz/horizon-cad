#pragma once

// The part's exact counterpart (stage 2; the part built exactly, stage 3) as builds make it and
// reuse it. Private to the document module: FeatureTree's build makes it from the exact bodies of
// the part it built (BuiltPart), and the Document holds it for its accessors and the next build.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "BuiltPart.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/topology/Solid.h"

namespace hz::doc {

/// One body of a part's exact counterpart (BuiltPart::bodies) as a build meshed it,
/// never changed after: what a later build reuses while the body, and the tolerance it is meshed
/// at, are as they were.
struct BodyMesh {
    /// What it was made from: the body's definition and its faces' and edges' names (as
    /// ExactCounterpart::madeFrom has them, for one body) and the tolerance it was meshed at, the
    /// part's (model::SolidTessellator::displayTolerance of all its bodies), hashed. A body alike
    /// in a part whose tolerance has changed is meshed again, at the new one: a part that has grown
    /// past about 793 across, or one past it whose size has crossed a quarter-octave step of its
    /// tolerance (Ruling 29); a part a little larger or smaller keeps it.
    std::uint64_t fingerprint = 0;
    /// Its mesh at that tolerance, as ExactCounterpart::mesh is made, its faces' names as they
    /// are. Null with a note; and where the part's mesh holds it, which says where (`within`):
    /// a part of many bodies keeps its triangles once (ExactCounterpart::meshOf cuts it out).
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
    /// Why it cannot be shown exactly, as ExactCounterpart's note says it for the body alone: its
    /// kind, and its detail: its mesh or its volume (ShownFromFacets: a face that cannot be
    /// meshed, or facing inward), its facets' (NotChecked: they cannot be measured, or one is named
    /// after no face of it), or the two disagreeing (Disagrees). None and empty with a mesh.
    ExactNoteKind kind = ExactNoteKind::None;
    std::string note;
};

/// A part's exact counterpart as one build made it, never changed after: shared by the document
/// that shows it and by the later builds that reuse it.
struct ExactCounterpart {
    /// The part built exactly: each body's exact form (a feature's, FeatureOutput::exact, or what
    /// exact Booleans made of several), gathered as the part gathers their facets; null when it
    /// could not be had, as `note` says.
    std::shared_ptr<const topo::Solid> solid;
    /// Its mesh, as the display draws it: its bodies' meshes (`bodies`) one after the other, each
    /// body's vertices, triangles and edges after those before it, its faces' names as they are
    /// (distinct, as the build keeps them). Each body is meshed through the read point on its
    /// own (model::SolidTessellator::tessellate: each face's triangles, wound outward, their
    /// corners shared and shaded by the surface's normals; one faceTags entry a face, by its name;
    /// its edges but its seams, along their curves), at the part's display tolerance
    /// (model::SolidTessellator::displayTolerance of all its bodies). A part of one body has that
    /// body's mesh itself. Set with `solid`, null with it.
    std::shared_ptr<const geo::MeshData> mesh;
    /// Why there is no `solid`, as a kind (Document::exactNoteKind), which the window words, and
    /// its detail, the technical reason: ShownFromFacets "<why>" ("the exact form faces inward (it
    /// encloses <volume>)" among them), NotChecked "<why>" or Disagrees "<exact> vs <faceted>".
    /// Each body is held to its facets on its own, and says its own (BodyMesh::kind and note);
    /// the part's detail is theirs, in order, joined by "; ", and its kind the first of theirs.
    /// With a solid, None and empty, or ImportedInFlatFaces and BuiltPart::flatImports().
    ExactNoteKind noteKind = ExactNoteKind::None;
    std::string note;
    /// What it was made from: each body's definition (its fingerprint: its counts, and each face's
    /// surface and each edge's curve, bit for bit) and its faces' and edges' names, in order, and
    /// what was said of its flat imports; for one an import not exact left without a solid, its
    /// note. A build whose part says the same
    /// reuses it whole. Empty for one that failed for something that may not happen again (an
    /// exception): never reused.
    std::string madeFrom;
    /// Each body of the exact part, in order: its mesh, or why it has none. Empty where there is no
    /// exact part to mesh (an import not exact, or a counterpart whose making threw).
    std::vector<BodyMesh> bodies;
    /// The mesh of the @p k-th of `bodies`, its own or cut out of the part's; null with a note.
    std::shared_ptr<const geo::MeshData> meshOf(std::size_t k) const;
    /// How many of `bodies` the build that made it meshed: each other one was a previous
    /// counterpart's body (BodyMesh::fingerprint the same). 0 for one reused whole.
    std::size_t bodiesMeshed = 0;
};

/// The exact counterpart of @p part, @p faceted its facets as part.facets() last made them:
/// @p previous when it was made from the same exact part (madeFrom), so that nothing is meshed
/// again (its part, mesh and bodies, with bodiesMeshed 0); otherwise made now, from the part's
/// exact bodies, which it takes. Made now, each body whose fingerprint (BodyMesh::fingerprint: the
/// body and the part's display tolerance) is one of @p previous's bodies' takes that body's mesh
/// and note, and each other is meshed on its own at the part's tolerance, measured (a body facing
/// inward is said to), and held to its facets alone: the shells of @p faceted made of it
/// (BuiltPart::bodyOfShell). The part's solid is its bodies gathered, and its mesh their meshes one
/// after the other, when no body has a note. Made now, it is a step of the build's own on
/// @p control (a meshing that takes seconds is not shown as done), and it stops between faces when
/// the build is cancelled: null then, with @p cancelled set. Null too when the part has none by
/// design (a feature worked on its facets). A counterpart that cannot be had is one with its note,
/// kept for reuse as one that can, an import's with no exact form (BuiltPart::note) among them; one
/// whose making threw, whatever it threw, says so in its note and is not kept for reuse. Never
/// throws.
std::shared_ptr<const ExactCounterpart> makeCounterpart(
    BuiltPart& part, const topo::Solid& faceted,
    const std::shared_ptr<const ExactCounterpart>& previous, BuildControl* control,
    bool& cancelled) noexcept;

}  // namespace hz::doc
