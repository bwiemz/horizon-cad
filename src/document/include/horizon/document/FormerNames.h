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

/// Reads the names of faces and edges kept in older files, when Booleans (format 32 and before),
/// fillets and chamfers (format 33 and before), shells and drafts (format 34 and before) or lofts
/// and sweeps (format 35 and before) were made on facets, as the parts built now have them: a
/// feature's references, a sketch's, a mate's, a sheet's. No name is ever taken for another face or
/// edge than it was given to: one that cannot be told is lost, and why is said.
///
/// Of a file of before format 33:
///
/// - Where no Boolean has met the part, its names are as they were. A piece's is as it was too, and
/// is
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
///
/// In one of format 33 only a Boolean after a fillet or a chamfer was done on facets, and only
/// after one is its part read so. In either, where a fillet or a chamfer has met the part:
///
/// - The pieces of a face or an edge it did not cut are what they were; a facet of the blend, or
///   one numbered on by an exact Boolean, and every chord and seam, is lost.
/// - A corner's patch (`/blend/corner:<k>`) was numbered in no order, and its facets were its
///   pieces. It is that patch where the blend has one, else lost.
/// - What a blend made of a second body, and named for that (`<feature>/body:<k>/…`), it names as
///   the first's.
///
/// In all of them, and in one of format 34, where a shell or a draft has met the part:
///
/// - What was done after it was done on facets, and is read so: a Boolean, a fillet, and the shell
///   itself, whose hollow a Boolean cut out. What was before it has the names it had.
/// - Every chord and seam is lost, and each facet that leans now, or is of what the shell made.
/// - What a shell of before Phase 163 made, which named the part's own faces anew
///   (ShellFeature::Method::Prism), is lost.
///
/// In all of them, and in one of format 35, where a loft or a sweep has met the part:
///
/// - What was done after it was done on facets, and is read so: a Boolean, a fillet, a shell.
/// - A facet of one of its sides (`<feature>/lofted:<curve>/facet:<k>`, `<feature>/swept:<curve>/
///   facet:<k>`) is the face now that it was cut from: of a loft straight between more than two
///   sections that of the same stretch, of a sweep that along the same curve of the path.
/// - One of its sides named whole, or an edge between two, went all along the loft or the sweep: it
///   is each of what goes along it now (Read::others), one for each stretch or curve of the path.
///   What keeps one name only has lost an edge that is several, and was on the first facet of a
///   side: on the face that was cut from, or lost where that is gone and more than one is left.
/// - What is only on the plane of a face, as a sketch and a mate are, has lost a round side: it was
///   on one flat of it.
/// - The lines between the facets of one side are lost, those at a section between among them,
///   though they are edges now.
///
/// A feature that stood when the names were given may be gone since, or suppressed, or moved after
/// what keeps them (FeatureTree::changedSince). What it made is not to be told while it is, nor
/// which piece a name says of what is in one piece now, or that no Boolean has cut. And after a
/// Boolean the pieces are numbered anew: it may have been done on facets then for a blend that is
/// gone, or that came before it. So are the corners of a blend.
///
/// A part has no facets now, but those of an import that could not be read exactly. One facet of a
/// round face, for what is on its plane, is lost, and is the face for what takes its axis; one of a
/// flat face is that face. A line between two facets, and one chord of a round edge, is lost.
///
/// An edge that something is made all along (a blend's) was one chord of a curve where its name
/// said so (`/chord:<k>`). It is all of the curve now, on which no chord ends; and that is said.
class FormerNames {
public:
    /// Of a part nothing has met that an older build did otherwise, with nothing round in it.
    FormerNames() = default;
    /// Of a part made of @p features, which @p met has met (BuildResult::met), and @p since says
    /// what is otherwise than it was. Read while they are as they were built.
    FormerNames(const PartMet& met, std::vector<const Feature*> features, ChangedSince since)
        : m_met(met), m_features(std::move(features)), m_since(std::move(since)) {}

    struct Read {
        std::string name;            ///< what it is called now; empty where it is lost
        const char* lost = nullptr;  ///< why; null where it is not
        bool allRound = false;       ///< all of an edge, one chord of which it was before
        /// What else it is called, where it was one face or edge and is several now.
        std::vector<std::string> others = {};
    };
    /// The name @p kept has, as @p part has it now. A whole face's or edge's is given as it is,
    /// whether the part has it or not: what keeps it says so when it looks for it. So is that of
    /// the whole one of a piece, where any piece serves (StoredReference::anyPiece), that of the
    /// round face of a facet no longer there: any facet of it is on the one surface; and that of
    /// the edge of a chord, for what goes all round one (StoredReference::allRound).
    Read read(const StoredReference& kept, const BuildContext& part) const;
    /// Whether the pieces that a name given at @p age may say are numbered anew.
    bool piecesAnew(NameAge age) const {
        return m_met.piecesAnew(age) || (isOtherwise() && m_met.boolean());
    }
    /// Whether what a fillet or a chamfer made that one may say was cut from facets then.
    bool blendsAnew(NameAge age) const {
        return m_met.blendsAnew(age) || (isOtherwise() && m_met.blend());
    }
    /// Whether a feature is gone that stood when the names were given; and whether @p name is of
    /// what one made.
    bool hasGone() const { return !m_since.gone.empty(); }
    bool isOfGone(const std::string& name) const;

private:
    /// Whether what met the part before what is not to be told from what has met it now.
    bool isOtherwise() const { return hasGone() || m_since.moved; }
    /// @p name as a blend names what it makes now: whichever body of several it is on.
    std::string withoutBody(const std::string& name) const;
    /// @p name, where it is of a facet of a loft's or a sweep's side, as @p part has the face that
    /// was cut from.
    std::string withSideNow(const std::string& name,
                            const std::vector<const topo::Solid*>& part) const;
    /// @p read, unless what reads only the plane of the face that it names, @p kept, was on one
    /// flat of a loft's or a sweep's round side: that plane is gone.
    static Read onPlane(Read read, const StoredReference& kept, const BuildContext& part);
    /// What @p kept, one facet that @p part has no more, is now of the face it was cut from, which
    /// is called @p whole: that face where all of it is on the one plane, or its axis serves.
    static Read wholeOfFacet(std::string whole, const StoredReference& kept,
                             const BuildContext& part);
    /// Whether @p name is of what a blend made; and of what a shell did, or one that cut the hollow
    /// of a right prism only and named all of the part anew (ShellFeature::Method::Prism).
    bool isOfBlend(const std::string& name) const;
    bool isOfShell(const std::string& name) const;
    bool isOfPrism(const std::string& name) const;
    /// Whether @p name is that of a face or an edge of an import in flat faces, as it was read.
    bool isOfFlatImport(const std::string& name) const;

    PartMet m_met;
    std::vector<const Feature*> m_features;
    ChangedSince m_since;
};

/// What @p kept names, of @p part as it was last built; or nothing while it has no solid, or that
/// is not to be told for a feature that is not there now.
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

/// Whether the older build that @p given is of took with an edge or a face @p feature names the
/// copies a pattern or a mirror had made of it in the part, which @p met has met: a fillet those in
/// the part's other bodies, while it was cut from facets, and a shell all of them, while it was.
/// Each is for what it names alone now.
bool tookCopies(const Feature& feature, NameAge given, const PartMet& met);
/// Those of them @p part has, by their names, that @p feature does not name: what it is to name
/// too, for the part to be what it was.
std::vector<std::string> copiesTaken(const Feature& feature, const BuildContext& part);
/// Whether @p feature makes such copies.
bool makesCopies(const Feature& feature);

/// "feature <k> (<its name>)": feature @p index of @p tree, as a report names it; and "sketch
/// '<name>'", one no feature is made from.
std::string ownerName(const FeatureTree& tree, std::size_t index);
std::string ownerName(const Sketch& sketch);

/// "<owner>: its reference to <name>, <what>, is not carried over (<why>)": how a reference that is
/// lost is reported (io::migrateToExact, stage 5's first build).
std::string referenceNotCarried(const std::string& owner, const std::string& name,
                                const std::string& what, const std::string& why);

}  // namespace hz::doc
