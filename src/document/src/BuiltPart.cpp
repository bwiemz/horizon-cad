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
/// @p crossing is set where it is that something of it crosses, which facets cut otherwise may not.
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
    if (issues.selfIntersectingLoops > 0) {
        if (crossing) *crossing = true;
        return "a face's boundary crosses itself";
    }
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

/// The features whose faces @p solid has.
std::set<std::string> featuresOf(const topo::Solid& solid) {
    std::set<std::string> features;
    for (const topo::Face& face : solid.faces()) {
        if (!face.alive) continue;
        features.insert(featureOf(face.topoId.tag()));
        for (const topo::TopologyID& id : face.alsoNamed) features.insert(featureOf(id.tag()));
    }
    return features;
}

/// The features whose faces the face, edge or line named @p tag is of: one, or those of the faces
/// either side of an edge. Those that can be told, of an edge between the edges' own faces.
std::set<std::string> featuresNamedIn(const std::string& tag) {
    static const std::string kEdge = "edge:";
    if (tag.rfind(kEdge, 0) != 0) return {featureOf(tag)};
    const std::string faces = tag.substr(kEdge.size());
    std::set<std::string> features{featureOf(faces)};
    const std::size_t between = faces.find('|');
    if (between != std::string::npos && faces.find('|', between + 1) == std::string::npos) {
        features.insert(featureOf(faces.substr(between + 1)));
    }
    return features;
}

/// What the names of the facets, chords and lines of @p facets that have a number are of: each the
/// features of one.
std::set<std::set<std::string>> numberedOf(const topo::Solid& facets) {
    std::set<std::set<std::string>> all;
    std::string last;  // the facets of a face come one after another
    const auto add = [&](const topo::TopologyID& id) {
        const std::string& tag = id.tag();
        for (const char* number : {"/facet:", "/chord:", "/seam:"}) {
            const std::size_t at = tag.find(number);
            if (at == std::string::npos) continue;
            if (tag.compare(0, at, last) == 0 && last.size() == at) return;
            last = tag.substr(0, at);
            all.insert(featuresNamedIn(last));
            return;
        }
    };
    for (const topo::Face& face : facets.faces()) {
        if (face.alive) add(face.topoId);
    }
    for (const topo::Edge& edge : facets.edges()) {
        if (edge.alive) add(edge.topoId);
    }
    return all;
}

/// One connected body of what a feature made, and what makes its facets.
struct Lump {
    std::unique_ptr<topo::Solid> exact;
    FeatureOutput::Facets facets;
};

/// @p exact, whose facets @p facets makes, in the bodies it is of: a sketch of two profiles makes
/// two. A Boolean gives each body it makes as one, and what went in must be counted alike.
std::vector<Lump> lumpsOf(std::unique_ptr<topo::Solid> exact, FeatureOutput::Facets facets) {
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    if (exact->shellCount() > 1) bodies = model::Pattern::separate(*exact);
    std::vector<Lump> lumps;
    if (bodies.size() < 2) {
        lumps.push_back({std::move(exact), std::move(facets)});
        return lumps;
    }
    // The facets of them all, made once, and each body's of those: the ones with its faces' names.
    // What of them has no body's goes with the first, and a body they leave out has none: such an
    // import is told of by holding each to its facets.
    struct Whole {
        FeatureOutput::Facets make;
        std::vector<std::set<std::string>> faces;          // of each body, by name
        std::vector<std::unique_ptr<topo::Solid>> facets;  // of each
    };
    const auto whole = std::make_shared<Whole>(Whole{std::move(facets), {}, {}});
    for (const auto& body : bodies) {
        std::set<std::string>& names = whole->faces.emplace_back();
        for (const topo::Face& face : body->faces()) names.insert(face.topoId.tag());
    }
    const auto facetsOfBody = [](Whole& all, std::size_t k,
                                 std::string* why) -> std::unique_ptr<topo::Solid> {
        if (all.facets.empty()) {
            const auto made = all.make(why);
            if (!made) return nullptr;
            for (std::size_t b = 0; b < all.faces.size(); ++b) {
                all.facets.push_back(std::make_unique<topo::Solid>());
            }
            for (const auto& one : model::Pattern::separate(*made)) {
                const std::string name = model::logicalFace(one->faces().front().topoId.tag());
                const auto of =
                    std::find_if(all.faces.begin(), all.faces.end(),
                                 [&](const auto& names) { return names.count(name) != 0; });
                const auto at = of == all.faces.end() ? 0 : of - all.faces.begin();
                model::Pattern::append(*all.facets[static_cast<std::size_t>(at)], *one,
                                       math::Mat4::identity());
            }
        }
        return model::Pattern::transformed(*all.facets[k], math::Mat4::identity());
    };
    for (std::size_t k = 0; k < bodies.size(); ++k) {
        lumps.push_back({std::move(bodies[k]), [whole, k, facetsOfBody](std::string* why) {
                             return facetsOfBody(*whole, k, why);
                         }});
    }
    return lumps;
}

/// Names @p copy, moved from its original, for the copy it is.
void nameCopy(topo::Solid& copy, const CopyAt& at) {
    const auto name = [&at](topo::TopologyID& id) {
        if (id.isValid()) id = id.child(at.name, at.number);
    };
    for (topo::Face& face : copy.faces()) {
        name(face.topoId);
        for (topo::TopologyID& id : face.alsoNamed) name(id);
    }
    for (topo::Edge& edge : copy.edges()) name(edge.topoId);
    for (topo::Vertex& vertex : copy.vertices()) name(vertex.topoId);
}

}  // namespace

BuildContext BuiltPart::context() {
    BuildContext context;
    context.part = m_facets && !exact() ? m_facets.get() : nullptr;
    context.bodies = bodies();
    if (exact()) context.facets = [this] { return facets(nullptr); };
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

std::size_t BuiltPart::bodyWith(const topo::Face& face) const {
    std::size_t b = 0;
    const auto has = [&face](const Body& body) {
        return std::any_of(body.exact->shells().begin(), body.exact->shells().end(),
                           [&face](const topo::Shell& shell) { return &shell == face.shell; });
    };
    while (b + 1 < m_bodies.size() && !has(m_bodies[b])) ++b;
    return b;
}

std::vector<std::unique_ptr<topo::Solid>> BuiltPart::takeBodies() {
    std::vector<std::unique_ptr<topo::Solid>> all;
    all.reserve(m_bodies.size());
    for (Body& body : m_bodies) all.push_back(std::move(body.exact));
    m_bodies.clear();
    m_clear = true;
    m_sources.clear();
    m_plan = {};
    m_facets.reset();
    return all;
}

void BuiltPart::become(std::unique_ptr<topo::Solid> faceted, ByFacets by) {
    // What is done on facets names what it makes as it did, but on those of a part that was not
    // exact by then in an older build.
    if (m_met.wasInFacets(NameAge::BeforeBlends)) {
        if (by == ByFacets::Boolean) m_met.addBoolean();
        if (by == ByFacets::Blend) m_met.addBlend();
    }
    m_bodies.clear();
    m_clear = true;
    m_sources.clear();
    m_plan = {};
    m_note.clear();
    m_flatImports.clear();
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
    const auto* imported = dynamic_cast<const ImportedBodyFeature*>(&feature);
    const bool isFlatImport = imported != nullptr && !imported->isReadExactly();
    if ((isFlatImport && made.exact) || dynamic_cast<const LoftFeature*>(&feature) != nullptr ||
        dynamic_cast<const SweepFeature*>(&feature) != nullptr) {
        m_met.addLoft();
    }
    if (made.exact && (first || exact())) {
        const std::size_t before = m_sources.size();
        const std::size_t whole = m_begun++;
        Tool tool;
        for (Lump& lump : lumpsOf(std::move(made.exact), std::move(made.facets))) {
            const math::BoundingBox box = model::exact::boundsOf(*lump.exact);
            tool.push_back({std::move(lump.exact), box, m_sources.size(), whole});
            m_sources.push_back({{feature.featureID()}, box, std::move(lump.facets)});
        }
        m_plan.byFeature[feature.featureID()] = feature.facetResolution();
        m_facets.reset();
        if (combineExact(operation, std::move(tool), reason)) {
            if (isFlatImport) {
                if (!m_flatImports.empty()) m_flatImports += "; ";
                m_flatImports += imported->note().empty()
                                     ? "imported body \"" + imported->source() +
                                           "\" could not be read exactly: its faces are flat"
                                     : imported->note();
            }
            return Applied::Done;
        }
        m_sources.resize(before);
        return Applied::Failed;
    }

    // In facets, from here on. An import with no exact form is why, while nothing since has done
    // otherwise.
    std::string note;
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
    become(std::move(combined),
           operation == BodyOperation::NewBody ? ByFacets::Else : ByFacets::Boolean);
    m_note = std::move(note);
    return Applied::Done;
}

/// Which bodies' boxes meet, within a distance.
class BuiltPart::Nearby {
public:
    Nearby(const std::vector<Body>& bodies, const Tool& tool) : m_bodies(bodies) {
        math::BoundingBox all;
        for (const Body& body : tool) all.expand(body.box);
        for (const Body& body : bodies) all.expand(body.box);
        const double near = distanceIn(all);
        m_by = math::Vec3(near, near, near);
        for (std::size_t b = 0; b < bodies.size(); ++b) m_placed.insert(b, bodies[b].box);
    }

    /// How near two boxes in a model of the size of @p all are taken to meet.
    static double distanceIn(const math::BoundingBox& all) {
        if (!all.isValid()) return 0.0;
        return 2.0 * math::ModelTolerance::forExtent((all.max() - all.min()).length()).linear;
    }

    /// The bodies @p box meets, in order.
    std::vector<std::size_t> to(const math::BoundingBox& box) const {
        std::vector<std::size_t> met = m_placed.query(grown(box));
        std::sort(met.begin(), met.end());
        return met;
    }

    /// The bodies any of @p tool meets, in order.
    std::vector<std::size_t> to(const Tool& tool) const {
        std::set<std::size_t> met;
        for (const Body& body : tool) {
            for (const std::size_t b : m_placed.query(grown(body.box))) met.insert(b);
        }
        return {met.begin(), met.end()};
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
    math::RTree<std::size_t> m_placed;
};

std::unique_ptr<topo::Solid> BuiltPart::gathered(const Tool& tool) {
    if (tool.size() < 2) return nullptr;
    std::vector<const topo::Solid*> all;
    all.reserve(tool.size());
    for (const Body& body : tool) all.push_back(body.exact.get());
    return model::exact::gather(all);
}

std::optional<std::vector<BuiltPart::Body>> BuiltPart::boolean(BodyOperation operation,
                                                               const std::vector<std::size_t>& of,
                                                               const Tool& tool,
                                                               const topo::Solid* gathered,
                                                               std::string* reason) const {
    std::unique_ptr<topo::Solid> several;
    if (of.size() > 1) {
        std::vector<const topo::Solid*> operands;
        operands.reserve(of.size());
        for (const std::size_t b : of) operands.push_back(m_bodies[b].exact.get());
        several = model::exact::gather(operands);
    }
    auto result = model::exact::combine(several ? *several : *m_bodies[of.front()].exact,
                                        gathered != nullptr ? *gathered : *tool.front().exact,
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
        made.push_back({std::move(body), box, std::nullopt, 0});
    }
    tellWholes(operation, made, result.origins, of, tool);
    return made;
}

void BuiltPart::tellWholes(BodyOperation operation, std::vector<Body>& made,
                           const std::vector<model::exact::BooleanResult::Origin>& origins,
                           const std::vector<std::size_t>& of, const Tool& tool) const {
    // Of each shell of the two operands, the body it is of.
    std::vector<const Body*> ofPart;
    std::vector<const Body*> ofTool;
    const auto addShells = [](std::vector<const Body*>& to, const Body& body) {
        to.insert(to.end(), body.exact->shellCount(), &body);
    };
    for (const std::size_t b : of) addShells(ofPart, m_bodies[b]);
    for (const Body& body : tool) addShells(ofTool, body);
    std::set<const Body*> unseen(ofPart.begin(), ofPart.end());
    const auto leastOf = [&](const std::vector<const Body*>& shells,
                             const std::vector<std::size_t>& seen) {
        std::optional<std::size_t> least;
        for (const std::size_t s : seen) {
            unseen.erase(shells[s]);
            least = std::min(least.value_or(shells[s]->whole), shells[s]->whole);
        }
        return least;
    };
    // Which of @p bodies @p inner, which does not reach the skin of any, lies in.
    const auto around = [](const Body& inner, const std::vector<const Body*>& bodies) {
        std::vector<std::size_t> near;
        for (std::size_t k = 0; k < bodies.size(); ++k) {
            if (bodies[k]->box.intersects(inner.box)) near.push_back(k);
        }
        if (near.empty()) return std::size_t{0};
        const auto holds = [&](std::size_t k) {
            return model::exact::combine(*bodies[k]->exact, *inner.exact,
                                         model::BooleanType::Intersect)
                       .outcome == model::exact::BooleanOutcome::Made;
        };
        const auto last = near.end() - 1;
        return *std::find_if(near.begin(), last, holds);  // the last if none of the others
    };
    for (std::size_t k = 0; k < made.size(); ++k) {
        if (const auto whole = leastOf(ofPart, origins[k].a)) {
            made[k].whole = *whole;
        } else if (operation == BodyOperation::Join) {
            made[k].whole = leastOf(ofTool, origins[k].b).value_or(tool.front().whole);
        } else {
            // All its skin is the tool's: it is inside one of the part's bodies.
            made[k].whole = ofPart[around(made[k], ofPart)]->whole;
        }
    }
    if (operation != BodyOperation::Join) return;
    // A body with none of its skin left is inside what it was joined into.
    std::vector<const Body*> joined;
    joined.reserve(made.size());
    for (const Body& body : made) joined.push_back(&body);
    for (const Body* body : std::vector<const Body*>(ofPart)) {
        if (unseen.erase(body) == 0) continue;
        Body& into = made[around(*body, joined)];
        into.whole = std::min(into.whole, body->whole);
    }
}

void BuiltPart::keepBeside(std::vector<Body> more) {
    const std::size_t before = m_bodies.size();
    std::move(more.begin(), more.end(), std::back_inserter(m_bodies));
    const Nearby nearby(m_bodies, {});
    // The pieces of one body do not overlap, though their boxes may meet: a ring's, and that of a
    // disc in it.
    for (std::size_t b = m_clear ? before : 0; b < m_bodies.size(); ++b) {
        for (const std::size_t other : nearby.to(m_bodies[b].box)) {
            if (m_bodies[other].whole == m_bodies[b].whole) continue;
            m_clear = false;
            return;
        }
    }
    m_clear = true;
}

bool BuiltPart::piecesApart(const std::vector<Body>& bodies, const std::vector<bool>& isNew,
                            std::string* reason) {
    const Nearby nearby(bodies, {});
    for (std::size_t b = 0; b < bodies.size(); ++b) {
        if (!isNew[b]) continue;
        for (const std::size_t other : nearby.to(bodies[b].box)) {
            const bool looked = other == b || (other < b && isNew[other]);
            if (looked || bodies[other].whole != bodies[b].whole) continue;
            const auto shared = model::exact::combine(*bodies[b].exact, *bodies[other].exact,
                                                      model::BooleanType::Intersect);
            if (shared.outcome == model::exact::BooleanOutcome::Empty) continue;
            if (reason) {
                *reason = shared.outcome == model::exact::BooleanOutcome::Made
                              ? "two pieces of the part would run into one another"
                              : shared.reason;
            }
            return false;
        }
    }
    return true;
}

bool BuiltPart::combineExact(BodyOperation operation, Tool tool, std::string* reason) {
    if (operation == BodyOperation::NewBody) {
        keepBeside(std::move(tool));
        return true;
    }
    if (!m_met.piecesAnew(NameAge::BeforeBooleans) ||
        (m_met.wasInFacets(NameAge::BeforeBlends) && !m_met.piecesAnew(NameAge::BeforeBlends)) ||
        (m_met.wasInFacets(NameAge::BeforeShells) && !m_met.piecesAnew(NameAge::BeforeShells)) ||
        (m_met.wasInFacets(NameAge::BeforeLofts) && !m_met.piecesAnew(NameAge::BeforeLofts))) {
        math::BoundingBox part;
        math::BoundingBox tools;
        for (const Body& body : m_bodies) part.expand(body.box);
        for (const Body& body : tool) tools.expand(body.box);
        math::BoundingBox both = part;
        both.expand(tools);
        const double near = Nearby::distanceIn(both);
        const math::Vec3 by(near, near, near);
        const bool meets = part.isValid() && tools.isValid() &&
                           part.intersects({tools.min() - by, tools.max() + by});
        if (meets) m_met.addBoolean();
    }
    if (operation == BodyOperation::Join) return joinExact(std::move(tool), reason);

    // A cut leaves a body it does not meet as it is, and an intersection leaves nothing of it.
    const Nearby nearby(m_bodies, tool);
    const std::vector<std::size_t> met = nearby.to(tool);
    if (met.empty() && operation == BodyOperation::Cut) return true;
    if (operation == BodyOperation::Cut) {
        std::erase_if(tool, [&](const Body& body) { return nearby.to(body.box).empty(); });
    }
    // Bodies clear of one another are one operand; those that may overlap are each combined on
    // their own. By where each group's first body is.
    std::map<std::size_t, std::vector<std::size_t>> groups;
    if (m_clear || nearby.apart(met)) {
        if (!met.empty()) groups[met.front()] = met;
    } else {
        for (const std::size_t b : met) groups[b] = {b};
    }
    const std::unique_ptr<topo::Solid> several = gathered(tool);
    std::map<std::size_t, std::vector<Body>> made;
    std::size_t left = operation == BodyOperation::Cut ? m_bodies.size() - met.size() : 0;
    for (const auto& [first, group] : groups) {
        auto bodies = boolean(operation, group, tool, several.get(), reason);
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
    m_clear = m_clear || m_bodies.size() == 1;
    nameBodiesApart();
    return true;
}

bool BuiltPart::joinExact(Tool tool, std::string* reason) {
    // What meets nothing is a body of its own.
    Tool touching;
    Tool clear;
    {
        const Nearby nearby(m_bodies, tool);
        for (Body& body : tool) {
            (nearby.to(body.box).empty() ? clear : touching).push_back(std::move(body));
        }
    }
    const auto addClear = [&] {
        std::move(clear.begin(), clear.end(), std::back_inserter(m_bodies));
        return true;
    };
    if (touching.empty()) return addClear();

    const Nearby nearby(m_bodies, touching);
    const std::vector<std::size_t> met = nearby.to(touching);
    std::vector<std::size_t> reached;
    if (!m_clear) reached = nearby.reachedFrom(met);
    std::vector<bool> joined(m_bodies.size(), false);
    std::vector<Body> made;
    if (m_clear || (reached.size() == met.size() && nearby.apart(met))) {
        // Bodies clear of one another, and of the rest: one operand.
        const std::unique_ptr<topo::Solid> several = gathered(touching);
        auto bodies = boolean(BodyOperation::Join, met, touching, several.get(), reason);
        if (!bodies) return false;
        // As many as there were: none touches another.
        if (bodies->size() < met.size() + touching.size()) {
            made = std::move(*bodies);
            for (const std::size_t b : met) joined[b] = true;
        }
    } else if (touching.size() > 1) {
        for (Body& body : touching) {
            Tool one;
            one.push_back(std::move(body));
            if (!joinExact(std::move(one), reason)) return false;
        }
        return addClear();
    } else {
        // The tool grown by every body it meets, each on its own, until it meets no more: what it
        // has grown by may overlap others.
        std::vector<bool> untouched(m_bodies.size(), false);
        for (std::size_t k = 0; k < reached.size();) {
            const std::size_t b = reached[k++];
            const Tool& grown = made.empty() ? touching : made;
            if (joined[b] || untouched[b] || !nearby.meets(grown.front().box, b)) continue;
            auto bodies = boolean(BodyOperation::Join, {b}, grown, nullptr, reason);
            if (!bodies) return false;
            if (bodies->size() > 1) {
                untouched[b] = true;
                continue;
            }
            bodies->front().whole = std::min(m_bodies[b].whole, grown.front().whole);
            made = std::move(*bodies);
            joined[b] = true;
            untouched.assign(m_bodies.size(), false);
            k = 0;  // it may meet one now that it did not
        }
    }
    if (made.empty()) {
        std::move(touching.begin(), touching.end(), std::back_inserter(m_bodies));
        return addClear();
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
    addClear();
    m_clear = m_clear || m_bodies.size() == 1;
    nameBodiesApart();
    return true;
}

bool BuiltPart::combineInRounds(BodyOperation operation, std::vector<Tool> copies,
                                std::string* reason) {
    if (operation == BodyOperation::NewBody) {
        Tool all;
        for (Tool& copy : copies) std::move(copy.begin(), copy.end(), std::back_inserter(all));
        combineExact(operation, std::move(all), reason);
        nameBodiesApart();
        return true;
    }
    math::BoundingBox all;
    for (const Tool& copy : copies) {
        for (const Body& body : copy) all.expand(body.box);
    }
    const double near = Nearby::distanceIn(all);
    const math::Vec3 by(near, near, near);
    std::vector<Tool> left = std::move(copies);
    while (!left.empty()) {
        if (model::BooleanCancellation::requested()) {
            if (reason) *reason = "cancelled";
            return false;
        }
        math::RTree<std::size_t> taken;
        Tool round;
        std::vector<Tool> later;
        for (Tool& copy : left) {
            const auto isClear = [&](const Body& body) {
                return taken.query({body.box.min() - by, body.box.max() + by}).empty();
            };
            // What two copies have in common with the part is not what each has.
            const bool alone = operation == BodyOperation::Intersect;
            if (round.empty() || (!alone && std::all_of(copy.begin(), copy.end(), isClear))) {
                for (Body& body : copy) {
                    taken.insert(round.size(), body.box);
                    round.push_back(std::move(body));
                }
            } else {
                later.push_back(std::move(copy));
            }
        }
        if (!combineExact(operation, std::move(round), reason)) return false;
        left = std::move(later);
    }
    nameBodiesApart();
    return true;
}

std::optional<std::vector<BuiltPart::Body>> BuiltPart::copiesOf(const topo::Solid& body,
                                                                FeatureOutput::Facets facets,
                                                                const std::vector<CopyAt>& copies,
                                                                std::string* reason) {
    // The original's facets, made once for all the copies.
    struct Original {
        FeatureOutput::Facets make;
        std::unique_ptr<topo::Solid> made;
    };
    const auto original = std::make_shared<Original>(Original{std::move(facets), nullptr});
    const std::set<std::string> features = featuresOf(body);
    std::vector<Body> all;
    all.reserve(copies.size());
    for (const CopyAt& at : copies) {
        if (model::BooleanCancellation::requested()) {
            if (reason) *reason = "cancelled";
            return std::nullopt;
        }
        std::string problem;
        Body copy;
        copy.exact = model::Pattern::transformed(body, at.place, &problem);
        if (!problem.empty()) {
            if (reason) *reason = "copy " + std::to_string(at.number) + " is not exact: " + problem;
            return std::nullopt;
        }
        nameCopy(*copy.exact, at);
        copy.box = model::exact::boundsOf(*copy.exact);
        copy.own = m_sources.size();
        copy.whole = m_begun++;
        m_sources.push_back(
            {features, copy.box, [original, at](std::string* why) -> std::unique_ptr<topo::Solid> {
                 if (!original->made) original->made = original->make(why);
                 if (!original->made) return nullptr;
                 auto moved = model::Pattern::transformed(*original->made, at.place);
                 nameCopy(*moved, at);
                 return moved;
             }});
        all.push_back(std::move(copy));
    }
    return all;
}

FeatureOutput::Facets BuiltPart::facetsOf(const Body& body) const {
    if (body.own) return m_sources[*body.own].facets;
    struct AsItIs {
        std::unique_ptr<topo::Solid> exact;
        math::BoundingBox box;
        std::vector<Source> sources;
        model::FacetPlan plan;
    };
    auto now = std::make_shared<AsItIs>();
    now->exact = model::Pattern::transformed(*body.exact, math::Mat4::identity());
    now->box = body.box;
    now->sources = m_sources;
    now->plan = m_plan;
    return [now](std::string* reason) {
        SourceFacets made;
        return cutAsSources(*now->exact, now->box, now->sources, made, now->plan, reason);
    };
}

bool BuiltPart::addCopies(const Feature& feature, FeatureOutput made,
                          const std::vector<CopyAt>& copies, std::string* reason) {
    if (!made.exact) {
        if (reason) *reason = "it has no exact form";
        return false;
    }
    m_facets.reset();
    std::vector<Tool> all(copies.size());
    for (Lump& lump : lumpsOf(std::move(made.exact), std::move(made.facets))) {
        auto each = copiesOf(*lump.exact, std::move(lump.facets), copies, reason);
        if (!each) return false;
        for (std::size_t k = 0; k < copies.size(); ++k) {
            if (!all[k].empty()) (*each)[k].whole = all[k].front().whole;
            all[k].push_back(std::move((*each)[k]));
        }
    }
    return combineInRounds(feature.operation(), std::move(all), reason);
}

bool BuiltPart::addCopiesOfPart(const std::vector<CopyAt>& copies, bool original,
                                std::string* reason) {
    m_facets.reset();
    // Each copy's bodies, and its box; the part's own the last, where it stays.
    std::vector<std::vector<Body>> made(copies.size());
    std::vector<math::BoundingBox> boxes(copies.size() + 1);
    // The pieces of a body are copied to pieces of one.
    std::map<std::pair<std::size_t, std::size_t>, std::size_t> wholeOf;
    for (const Body& body : m_bodies) {
        auto all = copiesOf(*body.exact, facetsOf(body), copies, reason);
        if (!all) return false;
        for (std::size_t k = 0; k < copies.size(); ++k) {
            std::size_t& whole = (*all)[k].whole;
            whole = wholeOf.emplace(std::pair{k, body.whole}, whole).first->second;
            boxes[k].expand((*all)[k].box);
            made[k].push_back(std::move((*all)[k]));
        }
        boxes.back().expand(body.box);
    }
    if (!original) {
        m_bodies.clear();
        boxes.pop_back();
    }
    math::BoundingBox whole;
    math::RTree<std::size_t> placed;
    for (std::size_t k = 0; k < boxes.size(); ++k) {
        whole.expand(boxes[k]);
        placed.insert(k, boxes[k]);
    }
    const double near = Nearby::distanceIn(whole);
    const math::Vec3 by(near, near, near);
    Tool clear;
    std::vector<Tool> meeting;  // each body on its own: a copy's may overlap, as the part's do
    for (std::size_t k = 0; k < copies.size(); ++k) {
        const math::BoundingBox grown(boxes[k].min() - by, boxes[k].max() + by);
        const bool meets = placed.query(grown).size() > 1;
        for (Body& body : made[k]) {
            Tool& to = meets ? meeting.emplace_back() : clear;
            to.push_back(std::move(body));
        }
    }
    if (!combineInRounds(BodyOperation::Join, std::move(meeting), reason)) return false;
    std::move(clear.begin(), clear.end(), std::back_inserter(m_bodies));
    nameBodiesApart();
    return true;
}

bool BuiltPart::combineBodies(model::BooleanType type, std::string* reason) {
    if (bodyCount() < 2) return true;
    m_facets.reset();
    const BodyOperation operation = type == model::BooleanType::Union ? BodyOperation::Join
                                    : type == model::BooleanType::Subtract
                                        ? BodyOperation::Cut
                                        : BodyOperation::Intersect;
    // Each with its pieces, in the order of the first of those.
    std::vector<std::size_t> order;
    std::map<std::size_t, std::vector<Body>> wholes;
    for (Body& body : m_bodies) {
        std::vector<Body>& pieces = wholes[body.whole];
        if (pieces.empty()) order.push_back(body.whole);
        pieces.push_back(std::move(body));
    }
    m_bodies = std::move(wholes[order.front()]);
    m_clear = true;
    for (std::size_t k = 1; k < order.size(); ++k) {
        std::string why;
        if (!combineExact(operation, std::move(wholes[order[k]]), &why)) {
            if (reason) *reason = "combining body " + std::to_string(k + 1) + " failed: " + why;
            return false;
        }
    }
    return true;
}

bool BuiltPart::blend(const Feature& feature, const std::vector<topo::TopologyID>& edges,
                      const Blend& make, std::string* reason) {
    // Those of each body, once each however many of the names are for it: a name is for the pieces
    // that are left of its edge, whichever bodies they are of.
    std::map<std::size_t, std::vector<topo::TopologyID>> chosen;
    std::set<const topo::Edge*> seen;
    const std::vector<const topo::Solid*> all = bodies();
    for (const topo::TopologyID& name : edges) {
        const auto found = model::findEdges(all, name.tag());
        if (found.empty()) {
            if (reason) *reason = "the part has no edge " + name.tag();
            return false;
        }
        for (const topo::Edge* edge : found) {
            if (seen.insert(edge).second) {
                chosen[bodyWith(*edge->halfEdge->face)].push_back(edge->topoId);
            }
        }
    }
    if (chosen.empty()) {
        if (reason) *reason = "no edge is chosen";
        return false;
    }
    m_plan.byFeature[feature.featureID()] = feature.facetResolution();
    std::vector<std::string>& followed = m_followed[feature.featureID()];
    std::map<std::size_t, std::vector<std::unique_ptr<topo::Solid>>> made;
    for (const auto& [b, of] : chosen) {
        model::exact::BlendResult result = make(*m_bodies[b].exact, of);
        if (result.outcome != model::exact::BooleanOutcome::Made) {
            if (reason) *reason = std::move(result.reason);
            return false;
        }
        for (const topo::TopologyID& edge : result.followed) followed.push_back(edge.tag());
        made[b] = std::move(result.bodies);
    }
    if (!replace(std::move(made), reason)) return false;
    m_met.addBlend();
    return true;
}

bool BuiltPart::shell(const std::vector<topo::TopologyID>& open, const Reface& make,
                      std::string* reason) {
    // Those of each body: a name is for the pieces that are left of its face, whichever bodies they
    // are of.
    std::map<std::size_t, std::vector<topo::TopologyID>> chosen;
    const std::vector<const topo::Solid*> all = bodies();
    for (const topo::TopologyID& name : open) {
        std::set<std::size_t> in;
        for (const topo::Face* face : model::findFaces(all, name.tag())) in.insert(bodyWith(*face));
        if (in.empty()) {
            if (reason) *reason = "the part has no face " + name.tag();
            return false;
        }
        for (const std::size_t b : in) chosen[b].push_back(name);
    }
    if (chosen.empty()) {
        if (reason) *reason = "no face is chosen to open";
        return false;
    }
    std::map<std::size_t, std::vector<std::unique_ptr<topo::Solid>>> made;
    for (const auto& [b, of] : chosen) {
        model::exact::RefaceResult result = make(*m_bodies[b].exact, of);
        if (result.outcome != model::exact::BooleanOutcome::Made) {
            if (reason) *reason = std::move(result.reason);
            return false;
        }
        made[b] = std::move(result.bodies);
    }
    if (!replace(std::move(made), reason)) return false;
    m_met.addShell();
    return true;
}

bool BuiltPart::draft(const Reface& make, std::string* reason) {
    std::map<std::size_t, std::vector<std::unique_ptr<topo::Solid>>> made;
    std::string none;
    for (std::size_t b = 0; b < m_bodies.size(); ++b) {
        model::exact::RefaceResult result = make(*m_bodies[b].exact, {});
        if (result.outcome == model::exact::BooleanOutcome::Made) {
            made[b] = std::move(result.bodies);
            continue;
        }
        // One that has no side stays as it is, beside others that have.
        if (!result.isWithoutSides) {
            if (reason) *reason = std::move(result.reason);
            return false;
        }
        none = std::move(result.reason);
    }
    if (made.empty()) {
        if (reason) *reason = std::move(none);
        return false;
    }
    if (!replace(std::move(made), reason)) return false;
    m_met.addDraft();
    return true;
}

bool BuiltPart::replace(std::map<std::size_t, std::vector<std::unique_ptr<topo::Solid>>> made,
                        std::string* reason) {
    m_facets.reset();
    std::vector<Body> bodies;
    std::vector<bool> isNew;
    for (std::size_t b = 0; b < m_bodies.size(); ++b) {
        const auto found = made.find(b);
        if (found == made.end()) {
            bodies.push_back(std::move(m_bodies[b]));
            isNew.push_back(false);
            continue;
        }
        for (auto& body : found->second) {
            const math::BoundingBox box = model::exact::boundsOf(*body);
            bodies.push_back({std::move(body), box, std::nullopt, m_bodies[b].whole});
            isNew.push_back(true);
        }
    }
    m_bodies.clear();
    // One that has grown (an inner edge filled up, a side that leans out) may reach another.
    if (!piecesApart(bodies, isNew, reason)) return false;
    keepBeside(std::move(bodies));
    nameBodiesApart();
    return true;
}

std::size_t BuiltPart::bodyCount() const {
    std::set<std::size_t> wholes;
    for (const Body& body : m_bodies) wholes.insert(body.whole);
    return wholes.size();
}

bool BuiltPart::firstBodyInPieces() const {
    return std::count_if(m_bodies.begin(), m_bodies.end(), [this](const Body& body) {
               return body.whole == m_bodies.front().whole;
           }) > 1;
}

void BuiltPart::absorb(BuiltPart other) {
    m_facets.reset();
    for (Body& body : other.m_bodies) {
        if (body.own) *body.own += m_sources.size();
        body.whole += m_begun;
    }
    m_begun += other.m_begun;
    keepBeside(std::move(other.m_bodies));
    std::move(other.m_sources.begin(), other.m_sources.end(), std::back_inserter(m_sources));
    m_plan.byFeature.merge(other.m_plan.byFeature);
    m_followed.merge(other.m_followed);
    m_met.take(other.m_met);
    nameBodiesApart();
}

void BuiltPart::nameBodiesApart() {
    if (m_bodies.size() < 2) return;
    std::vector<topo::Solid*> all;
    all.reserve(m_bodies.size());
    for (Body& body : m_bodies) all.push_back(body.exact.get());
    std::vector<model::exact::NewNames> renamed = model::exact::nameApart(all);
    for (std::size_t b = 0; b < m_bodies.size(); ++b) {
        const std::optional<std::size_t>& own = m_bodies[b].own;
        if (!own || (renamed[b].faces.empty() && renamed[b].edges.empty())) continue;
        // Its own faceted copy is to go by the new names too.
        FeatureOutput::Facets& facets = m_sources[*own].facets;
        facets = [make = std::move(facets), names = std::move(renamed[b])](std::string* reason) {
            auto made = make(reason);
            if (made) model::nameFacetsAnew(*made, names.faces, names.edges);
            return made;
        };
    }
}

std::unique_ptr<topo::Solid> cutIntoFacets(const topo::Solid& exact, const model::FacetPlan& plan,
                                           const std::function<void(topo::Solid&)>& name,
                                           std::string* reason) {
    const auto cut = [&](const model::FacetPlan& to) -> std::unique_ptr<topo::Solid> {
        model::FacetedSolid facets = model::facetExact(exact, to);
        if (!facets.solid) {
            if (reason) *reason = "its exact form could not be cut into facets: " + facets.error;
            return nullptr;
        }
        if (!facets.copied) model::nameBridgeEdges(*facets.solid, exact);
        if (name) name(*facets.solid);
        return std::move(facets.solid);
    };
    auto solid = cut(plan);
    if (!solid) return nullptr;
    bool crossing = false;
    std::string why = solidProblem(*solid, &crossing);
    if (crossing) {
        // A wall thinner than the facets either side of it are deep: cut finer there.
        model::FacetPlan finer = plan;
        finer.apart = true;
        solid = cut(finer);
        if (!solid) return nullptr;
        why = solidProblem(*solid);
    }
    if (why.empty()) return solid;
    if (reason) *reason = "the result is not a valid solid: " + why;
    return nullptr;
}

std::unique_ptr<topo::Solid> BuiltPart::cutAsSources(
    const topo::Solid& exact, const math::BoundingBox& box, const std::vector<Source>& sources,
    SourceFacets& made, const model::FacetPlan& plan, std::string* reason) {
    // Named as the features it is made of name the same places in their own copies: those of a
    // feature that has one with a number there, which is all that a copy is asked for. A block with
    // round holes in it has none.
    const auto copiesFor = [&](const topo::Solid& facets) {
        const std::set<std::set<std::string>> numbered = numberedOf(facets);
        std::vector<const topo::Solid*> own;
        for (std::size_t s = 0; s < sources.size(); ++s) {
            const Source& source = sources[s];
            const auto isOfIt = [&source](const std::set<std::string>& features) {
                return std::includes(source.features.begin(), source.features.end(),
                                     features.begin(), features.end());
            };
            if (!source.box.intersects(box) ||
                std::none_of(numbered.begin(), numbered.end(), isOfIt)) {
                continue;
            }
            // One that cannot be made has no names to give; the part does without them.
            const auto [copy, anew] = made.try_emplace(s);
            if (anew) copy->second = source.facets(nullptr);
            if (copy->second) own.push_back(copy->second.get());
        }
        return own;
    };
    return cutIntoFacets(
        exact, plan,
        [&](topo::Solid& facets) { model::nameAsTheirFeatures(facets, exact, copiesFor(facets)); },
        reason);
}

const topo::Solid* BuiltPart::facets(std::string* reason) {
    if (m_facets || !exact()) return m_facets.get();
    const auto fail = [reason](std::string why) -> const topo::Solid* {
        if (reason) *reason = std::move(why);
        return nullptr;
    };
    try {
        std::unique_ptr<topo::Solid> whole;
        std::vector<std::size_t> bodyOfShell;
        SourceFacets made;
        for (std::size_t b = 0; b < m_bodies.size(); ++b) {
            if (model::BooleanCancellation::requested()) return fail("cancelled");
            std::string why;
            const Body& body = m_bodies[b];
            auto cut = body.own
                           ? checked(m_sources[*body.own].facets(&why), &why)
                           : cutAsSources(*body.exact, body.box, m_sources, made, m_plan, &why);
            if (!cut) return fail(why);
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
