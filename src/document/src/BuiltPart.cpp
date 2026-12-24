#include "BuiltPart.h"

#include <algorithm>
#include <exception>
#include <iterator>
#include <map>
#include <set>
#include <utility>

#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/RTree.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/GeometryValidator.h"

namespace hz::doc {

namespace {

/// Why `solid` is not a valid solid, in the user's terms, or empty when it is.
/// Both kinds of check: the combinatorial ones (every edge between exactly two
/// faces, closed loops, counts Euler–Poincaré allows) and the geometric ones
/// (flat faces flat, no boundary crossing itself, no face through another, a
/// closed skin; see
/// GeometryValidator), at a tolerance that grows with the part.
std::string solidProblem(const topo::Solid& solid, bool* crossing = nullptr) {
    if (!solid.checkManifold()) {
        return "its faces do not close up: an edge is not shared by exactly two faces";
    }
    if (!solid.checkEulerFormula()) {
        return "it has vertex, edge and face counts no solid can have";
    }
    math::BoundingBox box;
    for (const auto& v : solid.vertices()) box.expand(v.point);
    const double size = box.isValid() ? (box.max() - box.min()).length() : 0.0;
    const double tol = std::max(topo::GeometryValidator::kDefaultTol, 1e-9 * size);
    const auto issues =
        topo::GeometryValidator::check(solid, tol, topo::GeometryValidator::Scope::FailingOnly);
    if (issues.selfIntersectingLoops > 0) return "a face's boundary crosses itself";
    if (issues.strayHoles > 0) return "a hole lies outside its face";
    if (issues.crossingFaces > 0) {
        if (crossing) *crossing = true;
        return "it runs into itself: two of its faces cross";
    }
    if (issues.nonPlanarLoops > 0) return "a flat face is not flat";
    if (issues.openShells > 0) return "its skin is not closed";
    if (issues.degenerateFaces > 0) return "a face has no area";
    if (issues.degenerateEdges > 0) return "an edge has no length";
    if (issues.vertexChainErrors > 0 || issues.twinCoincidenceErrors > 0) {
        return "its edges do not meet where they should";
    }
    return {};
}

math::BoundingBox boxOf(const topo::Solid& solid) {
    math::BoundingBox box;
    for (const auto& v : solid.vertices()) box.expand(v.point);
    return box;
}

model::BooleanType booleanFor(BodyOperation operation) {
    return operation == BodyOperation::Join  ? model::BooleanType::Union
           : operation == BodyOperation::Cut ? model::BooleanType::Subtract
                                             : model::BooleanType::Intersect;
}

/// Why @p operation cannot make the first body of a part; null where it can.
const char* nothingToCombineWith(BodyOperation operation) {
    if (operation == BodyOperation::Cut) return "there is no body to cut from";
    if (operation == BodyOperation::Intersect) return "there is no body to intersect with";
    return nullptr;
}

/// The reasons BooleanOp gives for a result that is empty, which is no
/// failure when the tool is combined with one body of several.
constexpr const char* kCutRemovesAll = "the cut removes the whole body";
constexpr const char* kNoOverlap = "the bodies do not overlap";

/// combineFacets() for a part whose bodies' boxes meet: the tool with each body on
/// its own. The CSG reads an operand as one skin, so with two bodies that
/// overlap, one body's faces inside the other were taken for the part's
/// outside: points inside the first body only were outside it, a cut through
/// the overlap lost its walls (and was refused), or was lost altogether.
std::unique_ptr<topo::Solid> combineBodyByBody(model::BooleanType type,
                                               std::vector<std::unique_ptr<topo::Solid>> bodies,
                                               std::unique_ptr<topo::Solid> tool,
                                               std::string* reason, model::NamingScheme naming) {
    const auto fail = [reason](std::string why) -> std::unique_ptr<topo::Solid> {
        if (reason) *reason = std::move(why);
        return nullptr;
    };
    std::vector<std::unique_ptr<topo::Solid>> kept;
    if (type == model::BooleanType::Union) {
        // The tool, grown by every body it meets, until it meets no more.
        bool grew = true;
        while (grew) {
            grew = false;
            for (auto& body : bodies) {
                if (!body || !boxOf(*tool).intersects(boxOf(*body))) continue;
                std::string why;
                auto joined = model::BooleanOp::execute(*tool, *body, type, &why, naming);
                if (!joined) return fail(why);
                tool = std::move(joined);
                body.reset();
                grew = true;
            }
        }
        for (auto& body : bodies) {
            if (body) kept.push_back(std::move(body));
        }
        kept.push_back(std::move(tool));
    } else {
        const math::BoundingBox toolBox = boxOf(*tool);
        for (auto& body : bodies) {
            if (!toolBox.intersects(boxOf(*body))) {
                // Untouched by a cut; outside an intersection.
                if (type == model::BooleanType::Subtract) kept.push_back(std::move(body));
                continue;
            }
            std::string why;
            auto result = model::BooleanOp::execute(*body, *tool, type, &why, naming);
            if (result) {
                kept.push_back(std::move(result));
            } else if (why != kCutRemovesAll && why != kNoOverlap) {
                return fail(why);
            }
        }
        if (kept.empty()) {
            return fail(type == model::BooleanType::Subtract ? kCutRemovesAll : kNoOverlap);
        }
    }
    auto result = std::make_unique<topo::Solid>();
    for (const auto& body : kept) model::Pattern::append(*result, *body, math::Mat4::identity());
    return result;
}

}  // namespace

std::unique_ptr<topo::Solid> checked(std::unique_ptr<topo::Solid> solid, std::string* reason) {
    if (!solid) return nullptr;
    const std::string problem = solidProblem(*solid);
    if (problem.empty()) return solid;
    if (reason) *reason = "the result is not a valid solid: " + problem;
    return nullptr;
}

bool apart(const std::vector<std::unique_ptr<topo::Solid>>& solids) {
    math::RTree<size_t> placed;
    for (size_t i = 0; i < solids.size(); ++i) {
        const math::BoundingBox box = boxOf(*solids[i]);
        if (!box.isValid() || !placed.query(box).empty()) return false;
        placed.insert(i, box);
    }
    return true;
}

std::unique_ptr<topo::Solid> combineFacets(BodyOperation operation,
                                           std::unique_ptr<topo::Solid> part,
                                           std::unique_ptr<topo::Solid> tool, std::string* reason,
                                           model::NamingScheme naming) {
    const auto fail = [reason](const char* why) -> std::unique_ptr<topo::Solid> {
        if (reason) *reason = why;
        return nullptr;
    };
    if (!part) {
        if (const char* none = nothingToCombineWith(operation)) return fail(none);
        return tool;  // the first body, whatever it was asked to join
    }
    if (operation == BodyOperation::NewBody) return model::Pattern::collect(*part, *tool);

    const model::BooleanType type = booleanFor(operation);
    std::unique_ptr<topo::Solid> result;
    std::string booleanReason;
    try {
        // Bodies whose boxes meet may overlap: each is combined on its own.
        // Bodies apart are one sound skin, combined as they always were.
        auto bodies = model::Pattern::separate(*part);
        bool meet = false;
        for (size_t i = 0; i < bodies.size() && !meet; ++i) {
            for (size_t j = i + 1; j < bodies.size() && !meet; ++j) {
                meet = boxOf(*bodies[i]).intersects(boxOf(*bodies[j]));
            }
        }
        if (meet) {
            result =
                combineBodyByBody(type, std::move(bodies), std::move(tool), &booleanReason, naming);
        } else {
            result = model::BooleanOp::execute(*part, *tool, type, &booleanReason, naming);
        }
    } catch (const std::exception& e) {
        if (reason) *reason = std::string("the Boolean failed: ") + e.what();
        return nullptr;
    }
    if (!result && reason) *reason = booleanReason;
    return checked(std::move(result), reason);
}

// ---------------------------------------------------------------------------
// BuiltPart
// ---------------------------------------------------------------------------

namespace {

/// What a failed Boolean is called.
const char* nameOf(BodyOperation operation) {
    return operation == BodyOperation::Join  ? "the join"
           : operation == BodyOperation::Cut ? "the cut"
                                             : "the intersection";
}

/// The feature a face is of, by its name: what stands before its first '/', or before the '~' of a
/// hole's in its profile.
std::string featureOf(const std::string& tag) {
    return tag.substr(0, tag.find_first_of("/~"));
}

}  // namespace

BuildContext BuiltPart::context() const {
    BuildContext context;
    context.part = m_facets && !exact() ? m_facets.get() : nullptr;
    context.bodies = bodies();
    // Beside an import with no exact form a feature is still asked for its own, which tells whether
    // the part would be exact but for that.
    context.form = empty() || exact() || !m_note.empty() ? BuildContext::Form::Exact
                                                         : BuildContext::Form::Facets;
    return context;
}

std::vector<const topo::Solid*> BuiltPart::bodies() const {
    std::vector<const topo::Solid*> all;
    all.reserve(m_bodies.size());
    for (const Body& body : m_bodies) all.push_back(body.exact.get());
    return all;
}

std::vector<std::unique_ptr<topo::Solid>> BuiltPart::takeBodies() {
    std::vector<std::unique_ptr<topo::Solid>> all;
    all.reserve(m_bodies.size());
    for (Body& body : m_bodies) all.push_back(std::move(body.exact));
    m_bodies.clear();
    m_sources.clear();
    m_facets.reset();
    return all;
}

void BuiltPart::become(std::unique_ptr<topo::Solid> faceted) {
    m_bodies.clear();
    m_sources.clear();
    m_note.clear();
    m_facets = std::move(faceted);
}

Applied BuiltPart::start(const Feature& feature, FeatureOutput made, std::string* reason) {
    return add(BodyOperation::NewBody, feature, std::move(made), reason);
}

Applied BuiltPart::combine(const Feature& feature, FeatureOutput made, std::string* reason) {
    if (!empty()) return add(feature.operation(), feature, std::move(made), reason);
    if (!made.exact && !made.faceted) return Applied::NoBody;
    if (const char* none = nothingToCombineWith(feature.operation())) {
        if (reason) *reason = none;
        return Applied::Failed;
    }
    return start(feature, std::move(made), reason);
}

Applied BuiltPart::add(BodyOperation operation, const Feature& feature, FeatureOutput made,
                       std::string* reason) {
    if (!made.exact && !made.faceted) return Applied::NoBody;
    const bool first = empty();
    if (made.exact && (first || exact())) {
        Body tool;
        tool.box = model::exact::boundsOf(*made.exact);
        tool.exact = std::move(made.exact);
        tool.own = m_sources.size();
        m_sources.push_back(
            {feature.featureID(), feature.facetResolution(), std::move(made.facets)});
        m_facets.reset();
        if (combineExact(operation, std::move(tool), reason)) return Applied::Done;
        m_sources.pop_back();
        return Applied::Failed;
    }

    // In facets, from here on. An import with no exact form is why, while nothing since has done
    // otherwise.
    std::string note;
    const auto* imported = dynamic_cast<const ImportedBodyFeature*>(&feature);
    if (operation == BodyOperation::NewBody && (made.exact || imported != nullptr)) {
        note = m_note;
        if (imported != nullptr && (first || exact())) {
            note = imported->note().empty()
                       ? "imported body \"" + imported->source() + "\" has no exact form"
                       : imported->note();
        }
    }
    auto tool = checked(made.faceted ? std::move(made.faceted) : made.facets(reason), reason);
    if (!tool) return Applied::NoBody;
    std::unique_ptr<topo::Solid> part;
    if (!first) {
        part = takeFacets(reason);
        if (!part) return Applied::NotCut;
    }
    auto combined =
        combineFacets(operation, std::move(part), std::move(tool), reason, feature.naming());
    if (!combined) return Applied::Failed;
    become(std::move(combined));
    m_note = std::move(note);
    return Applied::Done;
}

/// Which bodies' boxes meet, within a distance.
class BuiltPart::Nearby {
public:
    Nearby(const std::vector<Body>& bodies, const math::BoundingBox& tool) : m_bodies(bodies) {
        math::BoundingBox all = tool;
        for (const Body& body : bodies) all.expand(body.box);
        const double size = (all.max() - all.min()).length();
        const double near = 2.0 * math::ModelTolerance::forExtent(size).linear;
        m_by = math::Vec3(near, near, near);
    }

    /// The bodies @p box meets, in order.
    std::vector<std::size_t> to(const math::BoundingBox& box) const {
        std::vector<std::size_t> met;
        for (std::size_t b = 0; b < m_bodies.size(); ++b) {
            if (meets(box, b)) met.push_back(b);
        }
        return met;
    }

    bool meets(const math::BoundingBox& box, std::size_t body) const {
        return grown(box).intersects(m_bodies[body].box);
    }

    /// Whether no two of the bodies @p of meet.
    bool apart(const std::vector<std::size_t>& of) const {
        math::RTree<std::size_t> placed;
        for (const std::size_t b : of) {
            if (!placed.query(grown(m_bodies[b].box)).empty()) return false;
            placed.insert(b, m_bodies[b].box);
        }
        return true;
    }

    /// @p from, the bodies they meet, those they meet, and so on, in order.
    std::vector<std::size_t> reachedFrom(const std::vector<std::size_t>& from) const {
        std::vector<bool> reached(m_bodies.size(), false);
        for (const std::size_t b : from) reached[b] = true;
        std::vector<std::size_t> left = from;
        while (!left.empty()) {
            const std::vector<std::size_t> met = to(m_bodies[left.back()].box);
            left.pop_back();
            for (const std::size_t b : met) {
                if (!reached[b]) left.push_back(b);
                reached[b] = true;
            }
        }
        std::vector<std::size_t> all;
        for (std::size_t b = 0; b < reached.size(); ++b) {
            if (reached[b]) all.push_back(b);
        }
        return all;
    }

private:
    math::BoundingBox grown(const math::BoundingBox& box) const {
        return {box.min() - m_by, box.max() + m_by};
    }

    const std::vector<Body>& m_bodies;
    math::Vec3 m_by;
};

std::optional<std::vector<BuiltPart::Body>> BuiltPart::boolean(BodyOperation operation,
                                                               const std::vector<std::size_t>& of,
                                                               const topo::Solid& tool,
                                                               std::string* reason) const {
    std::unique_ptr<topo::Solid> several;
    if (of.size() > 1) {
        std::vector<const topo::Solid*> operands;
        operands.reserve(of.size());
        for (const std::size_t b : of) operands.push_back(m_bodies[b].exact.get());
        several = model::exact::gather(operands);
    }
    auto result = model::exact::combine(several ? *several : *m_bodies[of.front()].exact, tool,
                                        booleanFor(operation));
    if (result.outcome == model::exact::BooleanOutcome::Refused ||
        result.outcome == model::exact::BooleanOutcome::Cancelled) {
        if (reason) {
            *reason = result.outcome == model::exact::BooleanOutcome::Cancelled
                          ? result.reason
                          : nameOf(operation) + std::string(" could not be made: ") + result.reason;
        }
        return std::nullopt;
    }
    std::vector<Body> made;
    made.reserve(result.bodies.size());
    for (auto& body : result.bodies) {
        const math::BoundingBox box = model::exact::boundsOf(*body);
        made.push_back({std::move(body), box, std::nullopt});
    }
    return made;
}

bool BuiltPart::combineExact(BodyOperation operation, Body tool, std::string* reason) {
    if (operation == BodyOperation::NewBody) {
        m_bodies.push_back(std::move(tool));
        return true;
    }
    if (operation == BodyOperation::Join) return joinExact(std::move(tool), reason);

    // A cut leaves a body it does not meet as it is, and an intersection leaves nothing of it.
    const Nearby nearby(m_bodies, tool.box);
    const std::vector<std::size_t> met = nearby.to(tool.box);
    if (met.empty() && operation == BodyOperation::Cut) return true;
    // Bodies clear of one another are one operand; those that meet may overlap, and each is
    // combined on its own. By where each group's first body is.
    std::map<std::size_t, std::vector<std::size_t>> groups;
    if (nearby.apart(met)) {
        if (!met.empty()) groups[met.front()] = met;
    } else {
        for (const std::size_t b : met) groups[b] = {b};
    }
    std::map<std::size_t, std::vector<Body>> made;
    std::size_t left = operation == BodyOperation::Cut ? m_bodies.size() - met.size() : 0;
    for (const auto& [first, group] : groups) {
        auto bodies = boolean(operation, group, *tool.exact, reason);
        if (!bodies) return false;
        left += bodies->size();
        made[first] = std::move(*bodies);
    }
    if (left == 0) {
        // One body of several that a cut empties, or that has nothing in common with the tool, is
        // no failure; all of them are.
        if (reason) *reason = operation == BodyOperation::Cut ? kCutRemovesAll : kNoOverlap;
        return false;
    }
    std::vector<Body> bodies;
    bodies.reserve(left);
    for (std::size_t b = 0; b < m_bodies.size(); ++b) {
        if (!std::binary_search(met.begin(), met.end(), b)) {
            if (operation == BodyOperation::Cut) bodies.push_back(std::move(m_bodies[b]));
        } else if (const auto found = made.find(b); found != made.end()) {
            std::move(found->second.begin(), found->second.end(), std::back_inserter(bodies));
        }
    }
    m_bodies = std::move(bodies);
    nameBodiesApart();
    return true;
}

bool BuiltPart::joinExact(Body tool, std::string* reason) {
    const Nearby nearby(m_bodies, tool.box);
    const std::vector<std::size_t> met = nearby.to(tool.box);
    const std::vector<std::size_t> reached = nearby.reachedFrom(met);
    std::vector<bool> joined(m_bodies.size(), false);
    std::vector<Body> made;
    if (reached.size() == met.size() && nearby.apart(met)) {
        // Bodies clear of one another, and of the rest: one operand.
        if (!met.empty()) {
            auto bodies = boolean(BodyOperation::Join, met, *tool.exact, reason);
            if (!bodies) return false;
            // One more than there were: it touches none of them.
            if (bodies->size() <= met.size()) {
                made = std::move(*bodies);
                for (const std::size_t b : met) joined[b] = true;
            }
        }
    } else {
        // The tool grown by every body it meets, each on its own, until it meets no more: what it
        // has grown by may overlap others.
        std::vector<bool> clear(m_bodies.size(), false);
        for (std::size_t k = 0; k < reached.size();) {
            const std::size_t b = reached[k++];
            const Body& grown = made.empty() ? tool : made.front();
            if (joined[b] || clear[b] || !nearby.meets(grown.box, b)) continue;
            auto bodies = boolean(BodyOperation::Join, {b}, *grown.exact, reason);
            if (!bodies) return false;
            if (bodies->size() > 1) {
                clear[b] = true;
                continue;
            }
            made = std::move(*bodies);
            joined[b] = true;
            clear.assign(m_bodies.size(), false);
            k = 0;  // it may meet one now that it did not
        }
    }
    if (made.empty()) {
        m_bodies.push_back(std::move(tool));
        return true;
    }
    // In the place of the first of those it was joined to.
    std::vector<Body> bodies;
    bodies.reserve(m_bodies.size() + made.size());
    for (std::size_t b = 0; b < m_bodies.size(); ++b) {
        if (!joined[b]) {
            bodies.push_back(std::move(m_bodies[b]));
        } else {
            std::move(made.begin(), made.end(), std::back_inserter(bodies));
            made.clear();
        }
    }
    m_bodies = std::move(bodies);
    nameBodiesApart();
    return true;
}

void BuiltPart::nameBodiesApart() {
    if (m_bodies.size() < 2) return;
    std::vector<topo::Solid*> all;
    all.reserve(m_bodies.size());
    for (Body& body : m_bodies) all.push_back(body.exact.get());
    model::exact::nameApart(all);
}

std::unique_ptr<topo::Solid> BuiltPart::cutIntoFacets(const Body& body,
                                                      const model::FacetPlan& plan,
                                                      std::string* reason) const {
    if (body.own) return m_sources[*body.own].facets(reason);
    model::FacetedSolid cut = model::facetExact(*body.exact, plan);
    if (!cut.solid) {
        if (reason) *reason = "its exact form could not be cut into facets: " + cut.error;
        return nullptr;
    }
    if (!cut.copied) model::nameBridgeEdges(*cut.solid, *body.exact);
    // Named as the features it is made of name the same places in their own copies.
    std::set<std::string> features;
    for (const topo::Face& face : body.exact->faces()) {
        if (!face.alive) continue;
        features.insert(featureOf(face.topoId.tag()));
        for (const topo::TopologyID& id : face.alsoNamed) features.insert(featureOf(id.tag()));
    }
    std::vector<std::unique_ptr<topo::Solid>> copies;
    std::vector<const topo::Solid*> own;
    for (const Source& source : m_sources) {
        if (features.count(source.feature) == 0) continue;
        // One that cannot be made has no names to give; the part does without them.
        if (auto copy = source.facets(nullptr)) {
            own.push_back(copy.get());
            copies.push_back(std::move(copy));
        }
    }
    model::nameAsTheirFeatures(*cut.solid, *body.exact, own);
    return std::move(cut.solid);
}

const topo::Solid* BuiltPart::facets(std::string* reason) {
    if (m_facets || !exact()) return m_facets.get();
    const auto fail = [reason](std::string why) -> const topo::Solid* {
        if (reason) *reason = std::move(why);
        return nullptr;
    };
    try {
        model::FacetPlan plan;
        for (const Source& source : m_sources) plan.byFeature[source.feature] = source.resolution;
        std::unique_ptr<topo::Solid> whole;
        std::vector<std::size_t> bodyOfShell;
        for (std::size_t b = 0; b < m_bodies.size(); ++b) {
            if (model::BooleanCancellation::requested()) return fail("cancelled");
            std::string why;
            auto cut = cutIntoFacets(m_bodies[b], plan, &why);
            if (!cut) return fail(why);
            bool crossing = false;
            why = solidProblem(*cut, &crossing);
            if (crossing && !m_bodies[b].own) {
                // A wall thinner than the facets either side of it are deep: cut finer there.
                model::FacetPlan finer = plan;
                finer.apart = true;
                cut = cutIntoFacets(m_bodies[b], finer, &why);
                if (!cut) return fail(why);
                why = solidProblem(*cut);
            }
            if (!why.empty()) return fail("the result is not a valid solid: " + why);
            bodyOfShell.insert(bodyOfShell.end(), cut->shells().size(), b);
            if (m_bodies.size() == 1) {
                whole = std::move(cut);
            } else {
                if (!whole) whole = std::make_unique<topo::Solid>();
                model::Pattern::append(*whole, *cut, math::Mat4::identity());
            }
        }
        m_facets = std::move(whole);
        m_bodyOfShell = std::move(bodyOfShell);
        return m_facets.get();
    } catch (const std::exception& e) {
        return fail(e.what());
    }
}

std::unique_ptr<topo::Solid> BuiltPart::takeFacets(std::string* reason) {
    facets(reason);
    return std::move(m_facets);
}

}  // namespace hz::doc
