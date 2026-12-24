#pragma once

// The part as a build stands (stage 5), and how a feature's body is combined with it. Private to
// the document module.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "horizon/document/FeatureTree.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/topology/Solid.h"

namespace hz::doc {

/// @p solid where it is a valid solid; otherwise null, and why in @p reason. Every feature's result
/// in facets is held to this, so a malformed solid stops at the feature that made it instead of
/// corrupting everything built on it.
std::unique_ptr<topo::Solid> checked(std::unique_ptr<topo::Solid> solid, std::string* reason);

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
    Failed,  ///< it could not be applied: an exact part is as it was, one in facets may be gone
    NotCut   ///< the part before it, still exact and as it was, could not be cut into facets for it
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

    /// What a feature applied to it next is built against, and which form of its body is wanted.
    BuildContext context() const;

    /// The body @p made of @p feature is the part, which is empty, whatever the feature's
    /// operation.
    Applied start(const Feature& feature, FeatureOutput made, std::string* reason);
    /// Combines the body @p made of @p feature with the part, as the feature's operation says: on
    /// their exact forms while both have one (model::exact::combine), each body of the part that
    /// the tool's box meets, the others left as they are; else in facets, and the part is in facets
    /// from there on. The first body is the part, though it was to be joined to one.
    Applied combine(const Feature& feature, FeatureOutput made, std::string* reason);

    /// The part in facets, made now for an exact one; null, with why in @p reason, where it cannot
    /// be cut into facets that are a valid solid. Null where there is no part.
    const topo::Solid* facets(std::string* reason);
    /// facets(), given away: an exact part is still what it was, any other is gone.
    std::unique_ptr<topo::Solid> takeFacets(std::string* reason);
    /// The part is @p faceted now, what a feature that works on facets made of it.
    void become(std::unique_ptr<topo::Solid> faceted);

    /// The exact bodies, in order; none where the part is not exact.
    std::vector<const topo::Solid*> bodies() const;
    /// The same, given away: there is no part after.
    std::vector<std::unique_ptr<topo::Solid>> takeBodies();
    /// Which of bodies() each shell of the facets last made of them is of.
    const std::vector<std::size_t>& bodyOfShell() const { return m_bodyOfShell; }

    /// Why a part that would be exact is not: an import in it has no exact form. Said while every
    /// feature since made a new body; empty for a part in facets by design.
    const std::string& note() const { return m_note; }

private:
    /// A feature whose body went into the part.
    struct Source {
        std::string feature;
        model::FacetResolution resolution;
        FeatureOutput::Facets facets;
    };
    struct Body {
        std::unique_ptr<topo::Solid> exact;
        math::BoundingBox box;
        /// The source it is the whole of, untouched; none once a Boolean has made it.
        std::optional<std::size_t> own;
    };

    class Nearby;

    /// The bodies @p of combined with @p tool on their exact forms, as one operand: none may meet
    /// another. Nothing, and why in @p reason, where that is refused or cancelled; no bodies where
    /// nothing is left.
    std::optional<std::vector<Body>> boolean(BodyOperation operation,
                                             const std::vector<std::size_t>& of,
                                             const topo::Solid& tool, std::string* reason) const;
    /// Each changes the bodies only once it has worked.
    Applied add(BodyOperation operation, const Feature& feature, FeatureOutput made,
                std::string* reason);
    bool combineExact(BodyOperation operation, Body tool, std::string* reason);
    bool joinExact(Body tool, std::string* reason);
    std::unique_ptr<topo::Solid> cutIntoFacets(const Body& body, const model::FacetPlan& plan,
                                               std::string* reason) const;
    /// Two bodies' faces of one name, after Booleans done on each alone, given names of their own.
    void nameBodiesApart();

    std::vector<Body> m_bodies;     ///< while the part is exact
    std::vector<Source> m_sources;  ///< what they were made from
    std::unique_ptr<topo::Solid> m_facets;
    std::vector<std::size_t> m_bodyOfShell;
    std::string m_note;
};

}  // namespace hz::doc
