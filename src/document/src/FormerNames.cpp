#include "horizon/document/FormerNames.h"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <map>
#include <set>
#include <string_view>
#include <utility>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/Sketch.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::doc {

namespace {

// Why a name is lost.
constexpr const char* kPiecesAnew = "the pieces are numbered anew";
constexpr const char* kLinesAnew = "its chords and seams are numbered anew";
constexpr const char* kFacetsAnew = "its facets are cut anew";
constexpr const char* kGone = "it is there no more";

bool holds(const std::string& name, const char* part) {
    return name.find(part) != std::string::npos;
}

/// Whether @p edge, named @p logical, is all there is of the line between its two faces, the pieces
/// in its name being theirs, not its own.
bool wholeBetweenPieces(const topo::Edge& edge, const std::string& logical) {
    const topo::HalfEdge* h = edge.halfEdge;
    return h != nullptr && h->twin != nullptr && h->face != nullptr && h->twin->face != nullptr &&
           model::edgeNameBetween(model::logicalFace(h->face->topoId.tag()),
                                  model::logicalFace(h->twin->face->topoId.tag())) == logical;
}

/// What the edge between two faces that was named whole @p name, no piece in it, is called now:
/// that name, but where the part has no such edge and has one between those two faces. A Boolean on
/// facets named every edge anew by its faces, which a copy's own names are not (the copy's number
/// is of the edge, not of each face), nor a hole's (its faces are in the order it has them).
std::string edgeNow(const std::string& name, const std::vector<const topo::Solid*>& part) {
    std::set<std::string> between;
    for (const topo::Solid* solid : part) {
        for (const topo::Edge& edge : solid->edges()) {
            if (!edge.alive) continue;
            std::string whole = model::wholeFaceName(model::logicalEdge(edge.topoId.tag()));
            if (whole == name || model::isFlushEdge(edge, name)) return name;
            const topo::HalfEdge* h = edge.halfEdge;
            if (h == nullptr || h->twin == nullptr || h->face == nullptr ||
                h->twin->face == nullptr) {
                continue;
            }
            const auto faceName = [](const topo::Face& face) {
                return model::wholeFaceName(model::logicalFace(face.topoId.tag()));
            };
            if (model::edgeNameBetween(faceName(*h->face), faceName(*h->twin->face)) == name) {
                between.insert(std::move(whole));
            }
        }
    }
    return between.size() == 1 ? *between.begin() : name;
}

/// What the face or edge named whole @p name, no piece in it, is called now that is in one piece in
/// @p part, or why it cannot be told: its pieces are numbered anew, or the part has none of it.
FormerNames::Read inOnePiece(StoredReference::Kind kind, const std::string& name,
                             const std::vector<const topo::Solid*>& part) {
    std::set<std::string> pieces;  // by their names, which a curved one's facets or chords share
    bool each = true;              // each all there is between two faces
    for (const topo::Solid* solid : part) {
        if (kind == StoredReference::Kind::Face) {
            for (const topo::Face& face : solid->faces()) {
                if (!face.alive) continue;
                std::string logical = model::logicalFace(face.topoId.tag());
                const bool took = std::any_of(face.alsoNamed.begin(), face.alsoNamed.end(),
                                              [&name](const topo::TopologyID& id) {
                                                  return model::wholeFaceName(id.tag()) == name;
                                              });
                if (!took && model::wholeFaceName(logical) != name) continue;
                // It, or one that took it in, whole.
                if (model::wholeFaceName(logical) == logical) return {name, nullptr};
                pieces.insert(std::move(logical));
                each = false;
            }
        } else {
            for (const topo::Edge& edge : solid->edges()) {
                if (!edge.alive) continue;
                std::string logical = model::logicalEdge(edge.topoId.tag());
                if (model::wholeFaceName(logical) != name && !model::isFlushEdge(edge, name)) {
                    continue;
                }
                if (model::wholeFaceName(logical) == logical) return {name, nullptr};
                each = each && wholeBetweenPieces(edge, logical);
                pieces.insert(std::move(logical));
            }
        }
    }
    if (pieces.empty()) return {{}, kGone};
    // A groove's edge along a face it cut in two is the only one between the two: it is that one,
    // whichever number the piece it is on has now.
    if (pieces.size() == 1 && each) return {*pieces.begin(), nullptr};
    return {{}, kPiecesAnew};
}

/// Whether @p part has a facet, or an edge, of just that name.
bool has(StoredReference::Kind kind, const std::string& name,
         const std::vector<const topo::Solid*>& part) {
    return std::any_of(part.begin(), part.end(), [&](const topo::Solid* solid) {
        const auto named = [&name](const auto& item) {
            return item.alive && item.topoId.tag() == name;
        };
        return kind == StoredReference::Kind::Face
                   ? std::any_of(solid->faces().begin(), solid->faces().end(), named)
                   : std::any_of(solid->edges().begin(), solid->edges().end(), named);
    });
}

/// Whether @p part has a facet of the round face named @p whole: each is on that face's own
/// surface, whichever of its pieces it is of.
bool hasRound(const std::string& whole, const std::vector<const topo::Solid*>& part) {
    return std::any_of(part.begin(), part.end(), [&whole](const topo::Solid* solid) {
        return std::any_of(solid->faces().begin(), solid->faces().end(), [&](const auto& face) {
            return face.alive && face.analyticSurface != nullptr &&
                   model::wholeFaceName(model::logicalFace(face.topoId.tag())) == whole;
        });
    });
}

}  // namespace

FormerNames::Read FormerNames::read(const StoredReference& kept, const BuildContext& part) const {
    const std::string& name = kept.name;
    if (name.empty()) return {};
    if (!m_renumbered) return {withSeamsNow(name), nullptr};
    if (holds(name, "/chord:") || holds(name, "/seam:")) return {{}, kLinesAnew};
    const std::string whole = model::wholeFaceName(name);  // no `/piece:` in it, wherever it was
    if (holds(name, "/facet:")) {
        // A piece of a facet is no facet now: they are cut at the edges, not across them.
        if (whole == name && has(kept.kind, name, part.solidsWith(name))) return {name, nullptr};
        std::string round = model::wholeFaceName(model::logicalFace(whole));
        if (kept.anyPiece && hasRound(round, part.solids())) return {std::move(round), nullptr};
        return {{}, kFacetsAnew};
    }
    const std::string now =
        kept.kind == StoredReference::Kind::Edge ? edgeNow(whole, part.solids()) : whole;
    if (whole == name || kept.anyPiece) return {now, nullptr};
    return inOnePiece(kept.kind, now, part.solids());
}

std::string FormerNames::withSeamsNow(const std::string& name) const {
    static constexpr std::string_view kSeam = "/seam:";
    if (!holds(name, "/seam:")) return name;
    std::string now = name;
    for (const Feature* feature : m_features) {
        // Where a name of the feature's begins in it: `<id>/…`, not a longer id's end.
        const std::string source = feature->featureID() + "/";
        std::size_t at = now.find(source);
        while (at != std::string::npos && at > 0 &&
               std::string_view("/:|").find(now[at - 1]) == std::string_view::npos) {
            at = now.find(source, at + 1);
        }
        const std::size_t seam = at == std::string::npos ? at : now.find(kSeam, at);
        if (seam == std::string::npos) continue;
        std::size_t end = seam + kSeam.size();
        while (end < now.size() && std::isdigit(static_cast<unsigned char>(now[end])) != 0) ++end;
        const std::map<std::string, std::string> seams = feature->formerSeams();
        const auto found = seams.find(now.substr(at, end - at));
        if (found != seams.end()) now.replace(at, end - at, found->second);
    }
    return now;
}

std::optional<FormerNames::Read> readFormerName(const Document& part, const StoredReference& kept) {
    if (part.solid() == nullptr) return std::nullopt;
    BuildContext context;
    context.part = part.solid();
    return part.formerNames().read(kept, context);
}

std::optional<FormerNames::Read> readFormerName(const ComponentInstance& component,
                                                const StoredReference& kept) {
    if (component.resolvedPart) return readFormerName(*component.resolvedPart, kept);
    if (component.resolvedAssembly) return readFormerName(*component.resolvedAssembly, kept);
    return std::nullopt;
}

std::optional<FormerNames::Read> readFormerName(const AssemblyDocument& assembly,
                                                const StoredReference& kept) {
    // An edge between faces of one part has its prefix at its start too: a part's names are its
    // own, given the prefix whole.
    for (const ComponentInstance& component : assembly.components()) {
        const std::string prefix = AssemblyDocument::namePrefix(component.id);
        if (kept.name.compare(0, prefix.size(), prefix) != 0) continue;
        StoredReference own = kept;
        own.name = kept.name.substr(prefix.size());
        auto read = readFormerName(component, own);
        if (read && read->lost == nullptr) read->name = prefix + read->name;
        return read;
    }
    return FormerNames::Read{kept.name,
                             nullptr};  // of no component it has: found, or not, as it is
}

NamesRead readNames(const Feature& feature, const std::string& owner, const NameReader& read,
                    std::vector<std::string>& notCarried) {
    NamesRead names;
    names.feature = feature.featureID();
    const std::vector<StoredReference> references = feature.storedReferences();
    std::set<std::pair<std::string, std::string>> kept;  // what each is to it, and its name
    for (std::size_t r = 0; r < references.size(); ++r) {
        const StoredReference& reference = references[r];
        if (reference.name.empty()) continue;
        FormerNames::Read now = read(reference);
        if (now.lost != nullptr) {
            notCarried.push_back(
                referenceNotCarried(owner, reference.name, reference.what, now.lost));
        } else if (!kept.emplace(reference.what, now.name).second && now.name != reference.name) {
            now.name.clear();  // one now with another of the list
        }
        if (now.name != reference.name) names.references.emplace(r, std::move(now.name));
    }
    return names;
}

NamesRead readNames(const Sketch& sketch, const std::string& owner, bool used,
                    const NameReader& read, std::vector<std::string>& notCarried) {
    NamesRead names;
    names.sketch = sketch.id();
    const auto nowOf = [&](const StoredReference& kept) -> std::optional<std::string> {
        if (kept.name.empty()) return std::nullopt;
        FormerNames::Read now = read(kept);
        if (now.lost != nullptr) {
            notCarried.push_back(referenceNotCarried(owner, kept.name, kept.what, now.lost));
        }
        if (now.name == kept.name) return std::nullopt;
        return std::move(now.name);
    };
    names.face =
        nowOf({StoredReference::Kind::Face, sketch.face(),
               used ? "the face sketch '" + sketch.name() + "' is on" : "the face it is on",
               /*anyPiece=*/true});
    for (const auto& entity : sketch.entities()) {
        auto now = nowOf({StoredReference::Kind::Edge, entity->sourceEdge(),
                          used ? "an edge projected into sketch '" + sketch.name() + "'"
                               : "an edge projected into it",
                          /*anyPiece=*/false});
        if (now) names.edges.emplace(entity->id(), std::move(*now));
    }
    return names;
}

void NamesRead::applyTo(Feature& to) const {
    // From the last to the first: a list is one shorter after each it drops.
    for (auto it = references.rbegin(); it != references.rend(); ++it) {
        to.setStoredReference(it->first, it->second);
    }
    to.setFormerNames(false);
}

void NamesRead::applyTo(Sketch& to) const {
    // On a face no longer, it stays where its last build placed it; an edge no longer drawn again
    // from the part stays as it was last drawn.
    if (face) to.setFace(*face);
    for (const auto& entity : to.entities()) {
        const auto found = edges.find(entity->id());
        if (found != edges.end()) entity->setSourceEdge(found->second);
    }
    to.setFormerNames(false);
}

std::string ownerName(const FeatureTree& tree, std::size_t index) {
    return "feature " + std::to_string(index + 1) + " (" + tree.feature(index)->name() + ")";
}

std::string ownerName(const Sketch& sketch) {
    return "sketch '" + sketch.name() + "'";
}

std::string referenceNotCarried(const std::string& owner, const std::string& name,
                                const std::string& what, const std::string& why) {
    return owner + ": its reference to " + name + ", " + what + ", is not carried over (" + why +
           ")";
}

}  // namespace hz::doc
