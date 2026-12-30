#pragma once

// The part as a build stands (stage 5), and how a feature's body is combined with it. Private to
// the document module.

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "horizon/document/FeatureTree.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::doc {

/// @p solid where it is a valid solid; otherwise null, and why in @p reason. Every feature's result
/// in facets is held to this, so a malformed solid stops at the feature that made it instead of
/// corrupting everything built on it.
std::unique_ptr<topo::Solid> checked(std::unique_ptr<topo::Solid> solid, std::string* reason);

/// @p exact cut into facets that are a valid solid, by @p plan, finer where they would otherwise
/// pass through one another; its faces and edges named, and then as @p name does, where it is
/// given. Null with why in @p reason where that cannot be.
std::unique_ptr<topo::Solid> cutIntoFacets(const topo::Solid& exact, const model::FacetPlan& plan,
                                           const std::function<void(topo::Solid&)>& name,
                                           std::string* reason);

/// Whether no two of @p solids have boxes that meet: then none touches another, and together they
/// are one tool of separate skins.
bool apart(const std::vector<std::unique_ptr<topo::Solid>>& solids);

/// @p tool, the body a feature built, combined in facets with @p part, the part so far, as
/// @p operation says. Null, with @p reason, when the operation cannot be carried out: never an
/// empty part passed off as a result.
std::unique_ptr<topo::Solid> combineFacets(BodyOperation operation,
                                           std::unique_ptr<topo::Solid> part,
                                           std::unique_ptr<topo::Solid> tool, std::string* reason,
                                           model::NamingScheme naming);

/// How applying a feature to the part went.
enum class Applied {
    Done,
    NoBody,  ///< the feature built no body to combine: the part is as it was
    Failed,  ///< it could not be applied: the part is as it was, or gone
    NotCut   ///< the part before it, still exact and as it was, could not be cut into facets for it
};

/// A copy of what a feature made, or of the part: where it goes, and what it is named for.
struct CopyAt {
    math::Mat4 place;
    /// Each of its faces and edges is the original's child of this name and number
    /// (TopologyID::child).
    std::string name;
    int number = 0;
};

/// The part as a build stands: its exact bodies while every feature so far was exact, else its
/// facets. The facets of an exact part are made when they are asked for: a body no Boolean has
/// touched is its feature's own faceted copy, as that feature makes it, and any other is cut from
/// its exact form (model::facetExact), each feature's faces at that feature's fineness.
class BuiltPart {
public:
    /// No part, or one whose facets have been taken for a feature that then failed.
    bool empty() const { return m_bodies.empty() && m_facets == nullptr; }
    /// Whether there is a part, and it is in exact bodies.
    bool exact() const { return !m_bodies.empty(); }

    /// What a feature applied to it next is built against, and which form of its body is wanted:
    /// read while the part stands as it does, where it does.
    BuildContext context();
    /// What has met it that an older build did on facets, and named otherwise (FormerNames). It
    /// stays so once the part is in facets.
    const PartMet& met() const { return m_met; }

    /// The body @p made of @p feature is the part, which is empty, whatever the feature's
    /// operation.
    Applied start(const Feature& feature, FeatureOutput made, std::string* reason);
    /// Combines the body @p made of @p feature with the part, as the feature's operation says: on
    /// their exact forms while both have one (model::exact::combine), each body of the part that
    /// the tool's box meets, the others left as they are; else in facets, and the part is in facets
    /// from there on. The first body is the part, though it was to be joined to one.
    Applied combine(const Feature& feature, FeatureOutput made, std::string* reason);

    // What patterns, mirrors and Combine Bodies do to an exact part. Where one of these fails, with
    // why in @p reason, what it had done until then is still done: the part is no use after.

    /// Combines copies of the body @p made of @p feature with the part, as the feature's operation
    /// says: as if one after another, but those clear of one another at once. Joined, a copy that
    /// touches nothing is a body of its own; a cut that meets nothing does nothing.
    bool addCopies(const Feature& feature, FeatureOutput made, const std::vector<CopyAt>& copies,
                   std::string* reason);
    /// Joins copies of the whole part to it. One whose box meets neither the part's nor another's
    /// is bodies of its own, as many as the part has; what of the others meets is one. Without the
    /// part itself where @p original is not to stay.
    bool addCopiesOfPart(const std::vector<CopyAt>& copies, bool original, std::string* reason);
    /// The bodies combined into one, in their order: into the first, or cut from it, or what it has
    /// in common with each. The pieces a cut left of a body are that body still: a cut is from all
    /// of them, and with the pieces of another at once.
    bool combineBodies(model::BooleanType type, std::string* reason);
    /// Each of the bodies that has any of the edges @p edges are for (model::findEdges) blended
    /// along those of them it has by @p make, for @p feature, whose faces they are named for. A
    /// name is for its own edge, and not for a copy of that in another body; one with no edge fails
    /// it. What carried on smoothly from them, and so was blended with
    /// them, is kept (followed()).
    using Blend = std::function<model::exact::BlendResult(
        const topo::Solid& body, const std::vector<topo::TopologyID>& edges)>;
    bool blend(const Feature& feature, const std::vector<topo::TopologyID>& edges,
               const Blend& make, std::string* reason);
    /// What makes a body of the part another with the same faces, from it and those of them it is
    /// asked about.
    using Reface = std::function<model::exact::RefaceResult(
        const topo::Solid& body, const std::vector<topo::TopologyID>& faces)>;
    /// Each of the bodies that has any of the faces @p open are for (model::findFaces) hollowed by
    /// @p make, open where those of them it has are; the others stay solid. A name is for its own
    /// face, as for blend(); one with no face fails it.
    bool shell(const std::vector<topo::TopologyID>& open, const Reface& make, std::string* reason);
    /// Each of the bodies with its sides leaning, as @p make makes it; one that has none stays as
    /// it is, but for a part that has none at all, which fails it.
    bool draft(const Reface& make, std::string* reason);
    /// The bodies of @p other, an exact part, after this one's own.
    void absorb(BuiltPart other);

    /// The part in facets, made now for an exact one; null, with why in @p reason, where it cannot
    /// be cut into facets that are a valid solid. Null where there is no part.
    const topo::Solid* facets(std::string* reason);
    /// facets(), given away: an exact part is still what it was, any other is gone.
    std::unique_ptr<topo::Solid> takeFacets(std::string* reason);
    /// What a feature that works on facets does to them, as far as it names them anew.
    enum class ByFacets { Boolean, Blend, Else };
    /// The part is @p faceted now, what such a feature made of it.
    void become(std::unique_ptr<topo::Solid> faceted, ByFacets by);

    /// The exact bodies, in order; none where the part is not exact.
    std::vector<const topo::Solid*> bodies() const;
    /// The same, given away: there is no part after.
    std::vector<std::unique_ptr<topo::Solid>> takeBodies();
    /// How many bodies an exact part is, as Combine Bodies counts them: the pieces of one are one.
    std::size_t bodyCount() const;
    /// Whether the first of them, the one Combine Bodies takes the others from, is in pieces.
    bool firstBodyInPieces() const;
    /// Which of bodies() each shell of the facets last made of them is of.
    const std::vector<std::size_t>& bodyOfShell() const { return m_bodyOfShell; }

    /// By a blend's name, the edges it took in that it was not asked for (blend()).
    const std::map<std::string, std::vector<std::string>>& followed() const { return m_followed; }

    /// Why a part that would be exact is not: an import in it has no exact form. Said while every
    /// feature since made a new body; empty for a part in facets by design.
    const std::string& note() const { return m_note; }
    /// What there is to say of the imports in the exact part whose faces are flat since they could
    /// not be read exactly, joined by "; ". Empty without one.
    const std::string& flatImports() const { return m_flatImports; }

private:
    /// A body that went into the part: a feature's, or a copy of one, or of a body of the part's.
    struct Source {
        std::set<std::string> features;  ///< whose faces it has
        math::BoundingBox box;
        FeatureOutput::Facets facets;
    };
    /// The facets made of sources, by where each is among them: once for all the bodies they are
    /// in. Null for one that could not be.
    using SourceFacets = std::map<std::size_t, std::unique_ptr<topo::Solid>>;
    /// One connected body, as a Boolean makes them: a feature may make several at once.
    struct Body {
        std::unique_ptr<topo::Solid> exact;
        math::BoundingBox box;
        /// The source it is the whole of, untouched; none once a Boolean has made it.
        std::optional<std::size_t> own;
        /// Which of the part's bodies it is, or is a piece of, by when that was begun: a cut may
        /// leave several of one, and a sketch of several profiles makes them so. No two of them
        /// overlap.
        std::size_t whole = 0;
    };

    class Nearby;
    /// What a Boolean's tool is made of: bodies clear of one another.
    using Tool = std::vector<Body>;

    /// @p tool's bodies as one solid; null for one, which is that already.
    static std::unique_ptr<topo::Solid> gathered(const Tool& tool);
    /// The bodies @p of combined with those of @p tool, gathered in @p gathered where they are
    /// several, on their exact forms, each side as one operand: none may meet another of it.
    /// Nothing, and why in @p reason, where that is refused or cancelled; no bodies where nothing
    /// is left.
    std::optional<std::vector<Body>> boolean(BodyOperation operation,
                                             const std::vector<std::size_t>& of, const Tool& tool,
                                             const topo::Solid* gathered,
                                             std::string* reason) const;
    /// Tells which of the part's bodies each of @p made is a piece of, that a Boolean made of the
    /// bodies @p of and @p tool, of their shells that @p origins says: of those that went into it
    /// the one begun first; of @p tool's where none of the part's did.
    void tellWholes(BodyOperation operation, std::vector<Body>& made,
                    const std::vector<model::exact::BooleanResult::Origin>& origins,
                    const std::vector<std::size_t>& of, const Tool& tool) const;
    /// Which of the bodies @p face is of, which is of one of them.
    std::size_t bodyWith(const topo::Face& face) const;
    /// Puts what was @p made of each of the bodies, by its number, in its place. False, with why in
    /// @p reason, where two pieces of one body would then overlap: it runs into itself.
    bool replace(std::map<std::size_t, std::vector<std::unique_ptr<topo::Solid>>> made,
                 std::string* reason);
    /// Whether no piece of a body among @p bodies overlaps another of the same body's, those that
    /// @p isNew says having just been made anew: one that has grown (an inner edge filled up, a
    /// side that leans out) may have closed what a cut had left between the two. Why not in @p
    /// reason.
    static bool piecesApart(const std::vector<Body>& bodies, const std::vector<bool>& isNew,
                            std::string* reason);
    /// Adds @p more beside the bodies there are, whatever they overlap.
    void keepBeside(std::vector<Body> more);
    /// Each changes the bodies only once it has worked.
    Applied add(BodyOperation operation, const Feature& feature, FeatureOutput made,
                std::string* reason);
    bool combineExact(BodyOperation operation, Tool tool, std::string* reason);
    bool joinExact(Tool tool, std::string* reason);
    /// The same with each of @p copies, some of which may meet, in rounds of those that do not.
    bool combineInRounds(BodyOperation operation, std::vector<Tool> copies, std::string* reason);
    /// Copies of @p body, whose facets @p facets makes, a source of its own each.
    std::optional<std::vector<Body>> copiesOf(const topo::Solid& body, FeatureOutput::Facets facets,
                                              const std::vector<CopyAt>& copies,
                                              std::string* reason);
    /// What makes the facets of @p body as it is now, whatever becomes of the part.
    FeatureOutput::Facets facetsOf(const Body& body) const;
    /// The body @p exact, in @p box, that Booleans made of @p sources, cut into facets that are a
    /// valid solid. The sources' own go into @p made, or are there from another body.
    static std::unique_ptr<topo::Solid> cutAsSources(
        const topo::Solid& exact, const math::BoundingBox& box, const std::vector<Source>& sources,
        SourceFacets& made, const model::FacetPlan& plan, std::string* reason);
    /// Two bodies' faces of one name, after Booleans done on each alone, given names of their own.
    void nameBodiesApart();

    std::vector<Body> m_bodies;  ///< while the part is exact
    std::size_t m_begun = 0;     ///< how many bodies have been begun, for Body::whole
    PartMet m_met;
    /// Whether they are known to be clear of one another, though their boxes may meet: what one
    /// Boolean makes is. Those a feature kept beside others are where its box meets none of theirs.
    bool m_clear = true;
    std::vector<Source> m_sources;  ///< what they were made from
    model::FacetPlan m_plan;        ///< how finely each feature's faces are cut
    std::unique_ptr<topo::Solid> m_facets;
    std::vector<std::size_t> m_bodyOfShell;
    std::map<std::string, std::vector<std::string>> m_followed;
    std::string m_note;
    std::string m_flatImports;
};

}  // namespace hz::doc
