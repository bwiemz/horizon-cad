#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "horizon/fileio/StepFormat.h"

namespace hz::doc {
class AssemblyDocument;
class Document;
class DocumentManager;
struct PartShape;
}  // namespace hz::doc

namespace hz::io {

/// What a STEP export of an assembly writes (Phase 153): each part once, from
/// its file, and each unsuppressed component a use of it, placed; the
/// components whose part could not be read, by name. `held` holds the parts.
/// A subassembly's parts are placed in one level with the rest, their
/// transforms composed with its (Phase 159); a mirrored component's part is a
/// part of its own, its mirror (Phase 162).
struct AssemblyStepExport {
    std::vector<StepWritePart> parts;
    std::vector<StepOccurrence> occurrences;
    std::vector<std::string> unread;
    /// What a part written lost on the way (the final review's A-I1), by its file, in the order
    /// the parts were read: what its read left out (Document::leftOut: an old part's migration,
    /// "<file>: <line>"), and a build that failed, "<file>: written as built before feature <n>:
    /// <why>". A part is written as it was read and built; this says what that left out.
    std::vector<std::string> changed;
    /// The solids `parts` writes: a part's, shared (it is never changed), a
    /// copy's, or a mirror made of one.
    std::vector<std::shared_ptr<const topo::Solid>> held;
};

/// An assembly's STEP export made ready on the window's thread
/// (prepareAssemblyStep), to be built and gathered on any thread
/// (finishAssemblyStep): each part file once, as what it is written from, and
/// each use of it. It holds nothing of the parts the assembly places, so the
/// window may change them while it is finished.
struct AssemblyStepJob {
    /// One part file. Written as it is (`ready`: the part's solid, shared,
    /// where the part is built), or from `copy`, a document of the export's
    /// own read from the part (a snapshot of the part open, or its file read
    /// again), built when the job is finished. The part itself is never built
    /// for it (Ruling 20).
    struct Source {
        std::shared_ptr<const topo::Solid> ready;
        std::shared_ptr<doc::Document> copy;
        /// What is drawn of the part, reused by the copy's build.
        std::shared_ptr<const doc::PartShape> previous;
        /// Its file's name, and what the part's read left out and (where it is built already)
        /// its build's failure: AssemblyStepExport::changed's, as the copy's build adds to it.
        std::string file;
        std::vector<std::string> said;
    };
    /// One part written: its file's source, mirrored or not, by its name.
    struct Part {
        std::size_t source = 0;
        bool mirrored = false;
        std::string name;
    };
    std::vector<Source> sources;
    std::vector<Part> parts;
    /// Each use of a part: `part` an index into `parts`.
    std::vector<StepOccurrence> occurrences;
    std::vector<std::string> unread;
    /// How many copies finishing it builds: work for a worker, which may take
    /// as long as building the parts.
    std::size_t builds() const;
};

/// Ready @p assembly's STEP export, on the window's thread: each unsuppressed
/// component's part found open in @p documents (the component's, or a tab's)
/// or read again from its file (DocumentManager::readPart), and nothing
/// resolved but a subassembly not yet read, which is read as its drawing reads
/// it (Lightweight). A part is never built.
AssemblyStepJob prepareAssemblyStep(doc::AssemblyDocument& assembly,
                                    doc::DocumentManager& documents);

/// Finish @p job, on any thread: each copy built, and each part written, a
/// mirrored part as its mirror. A part none could be had for (its copy's build
/// made no solid) is left out, and its uses are unread. Once @p cancelled is
/// set, it stops between copies, and what it gathers is empty.
AssemblyStepExport finishAssemblyStep(AssemblyStepJob job,
                                      const std::atomic<bool>* cancelled = nullptr);

/// Prepare and finish @p assembly's export here, for StepFormat::saveAssembly.
/// The Assembly menu's STEP export (on a worker, where the rebuild mode sends
/// work there) and horizon-mcp's both write what this gathers.
AssemblyStepExport gatherAssemblyStep(doc::AssemblyDocument& assembly,
                                      doc::DocumentManager& documents);

}  // namespace hz::io
