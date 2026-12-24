#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/FeatureTree.h"

namespace hz::topo {
class Solid;
}

namespace hz::doc {

class AssemblyDocument;
class Document;
class Sketch;
struct ComponentInstance;

/// Reads the names of faces and edges kept in files of before format 33 (stage 5), when Booleans
/// were done on facets, as the parts built now have them: a feature's references, a sketch's, a
/// mate's, a sheet's. No name is ever taken for another face or edge than it was given to: one that
/// cannot be told is lost, and why is said.
///
/// - Where no Boolean has met the part, its names are as they were, but for the seams of a
///   primitive or a revolve not at the default fineness, which had a number of that fineness
///   (model::nameSeamsAs): read as what they are called now. A piece's is as it was too, and is
///   read again at the next build while a feature before the one that keeps it is suppressed: that
///   may be the Boolean that cut the face, whose pieces are numbered anew when it is back
///   (FeatureTree::readFormerNames).
/// - After one, a whole face's or edge's name is what it was. A piece's (`/piece:<k>`) is that of
///   the whole where that is in one piece now, as most are that facets had cut in two; the pieces
///   of one still in several are numbered anew, and lost, but for the only edge between two faces,
///   which is that edge whichever piece of a face it is on. A facet's (`/facet:<k>`) is kept while
///   that very facet is there, which has its number (model::nameAsTheirFeatures). The lines a
///   Boolean on facets numbered (`/chord:<k>`, `/seam:<k>`), on every face of the part, near the
///   cut or not, are lost.
class FormerNames {
public:
    /// Of a part no Boolean has met, with nothing round in it.
    FormerNames() = default;
    /// Of a part made of @p features, which a Boolean has met where @p renumbered
    /// (BuildResult::renumbered). Read while they are as they were built.
    FormerNames(bool renumbered, std::vector<const Feature*> features)
        : m_renumbered(renumbered), m_features(std::move(features)) {}

    struct Read {
        std::string name;            ///< what it is called now; empty where it is lost
        const char* lost = nullptr;  ///< why; null where it is not
    };
    /// The name @p kept has, as @p part has it now. A whole face's or edge's is given as it is,
    /// whether the part has it or not: what keeps it says so when it looks for it. So is that of
    /// the whole one of a piece, where any piece serves (StoredReference::anyPiece), and that of
    /// the round face of a facet no longer there: any facet of it is on the one surface.
    Read read(const StoredReference& kept, const BuildContext& part) const;

private:
    /// @p name with the seams in it by the names they have now.
    std::string withSeamsNow(const std::string& name) const;

    bool m_renumbered = false;
    std::vector<const Feature*> m_features;
};

/// What @p kept names, of @p part as it was last built, or nothing while it has no solid.
std::optional<FormerNames::Read> readFormerName(const Document& part, const StoredReference& kept);
/// What @p kept names, of the component's part, or, for a subassembly, of a part in it (`c<id>/…`,
/// by AssemblyDocument::namePrefix); nothing while that is not resolved.
std::optional<FormerNames::Read> readFormerName(const ComponentInstance& component,
                                                const StoredReference& kept);
/// What @p kept names, of a part placed in @p assembly (`c<id>/…`).
std::optional<FormerNames::Read> readFormerName(const AssemblyDocument& assembly,
                                                const StoredReference& kept);

/// Reads one name a feature or a sketch keeps.
using NameReader = std::function<FormerNames::Read(const StoredReference& kept)>;

/// What @p read makes of the names @p feature keeps (Feature::storedReferences()), and of those
/// @p sketch does (its face, and the edges projected into it), @p used by the feature that is
/// @p owner, or by none and its own; each that changes. What is lost is said in @p notCarried. Of
/// a list's that are one now, the first stays.
NamesRead readNames(const Feature& feature, const std::string& owner, const NameReader& read,
                    std::vector<std::string>& notCarried);
NamesRead readNames(const Sketch& sketch, const std::string& owner, bool used,
                    const NameReader& read, std::vector<std::string>& notCarried);

/// "feature <k> (<its name>)": feature @p index of @p tree, as a report names it; and "sketch
/// '<name>'", one no feature is made from.
std::string ownerName(const FeatureTree& tree, std::size_t index);
std::string ownerName(const Sketch& sketch);

/// "<owner>: its reference to <name>, <what>, is not carried over (<why>)": how a reference that is
/// lost is reported (io::migrateToExact, stage 5's first build).
std::string referenceNotCarried(const std::string& owner, const std::string& name,
                                const std::string& what, const std::string& why);

}  // namespace hz::doc
