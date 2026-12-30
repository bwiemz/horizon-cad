#include "horizon/document/FormerNames.h"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <iterator>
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
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::doc {

namespace {

// Why a name is lost.
constexpr const char* kPiecesAnew = "the pieces are numbered anew";
constexpr const char* kLinesAnew = "its chords and seams are numbered anew";
constexpr const char* kFacetsAnew = "its facets are cut anew";
constexpr const char* kCornersAnew = "the corners are numbered anew";
constexpr const char* kGone = "it is there no more";
constexpr const char* kSeveral = "it is several edges now";
constexpr const char* kSeveralFaces = "it is several faces now";
constexpr const char* kRoundNow = "it was on one flat of a side that is curved now";
constexpr const char* kShellAnew = "the shell names what it makes after the part's faces now";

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

/// Whether @p name is of a side of a loft or a sweep, or of an edge of one.
bool isOfSide(const std::string& name) {
    return holds(name, "/lofted:") || holds(name, "/swept:") || holds(name, ":lofted:") ||
           holds(name, ":swept:") || holds(name, "|lofted:") || holds(name, "|swept:");
}

/// @p name, a face's or an edge's, with each side of a loft or a sweep in it as an older build
/// called that: one all along, whichever of its stretches or of the path's curves the face is of.
std::string alongAll(std::string name) {
    if (!isOfSide(name)) return name;
    const auto endOf = [&name](std::size_t from) {
        return std::min(name.find_first_of("/|", from), name.size());
    };
    for (const std::string_view key : {"/level:", "/to:", "/part:", "/along:"}) {
        for (std::size_t at = name.find(key); at != std::string::npos; at = name.find(key, at)) {
            std::size_t end = endOf(at + key.size());
            // What goes on straight past an end of the path's curve.
            for (const std::string_view past : {"/before", "/after"}) {
                if (name.compare(end, past.size(), past) == 0) end = endOf(end + past.size());
            }
            name.erase(at, end - at);
        }
    }
    return name;
}

/// What the face that was named whole @p name, no piece in it, is called now: that name, but where
/// the part has none of it and has those of a loft's or a sweep's side that it was all of.
std::set<std::string> facesNow(const std::string& name,
                               const std::vector<const topo::Solid*>& part) {
    std::set<std::string> along;
    for (const topo::Solid* solid : part) {
        for (const topo::Face& face : solid->faces()) {
            if (!face.alive) continue;
            std::string whole = model::wholeFaceName(model::logicalFace(face.topoId.tag()));
            if (whole == name) return {name};
            if (alongAll(whole) == name) along.insert(std::move(whole));
        }
    }
    return along.empty() ? std::set<std::string>{name} : along;
}

/// What the edge between two faces that was named whole @p name, no piece in it, is called now:
/// that name, but where the part has no such edge and has one between those two faces, or, of the
/// sides of a loft or a sweep, one or more. A Boolean on facets named every edge anew by its faces,
/// which a copy's own names are not (the copy's number is of the edge, not of each face), nor a
/// hole's (its faces are in the order it has them).
std::set<std::string> edgesNow(const std::string& name,
                               const std::vector<const topo::Solid*>& part) {
    std::set<std::string> between;
    std::set<std::string> along;
    for (const topo::Solid* solid : part) {
        for (const topo::Edge& edge : solid->edges()) {
            if (!edge.alive) continue;
            std::string whole = model::wholeFaceName(model::logicalEdge(edge.topoId.tag()));
            if (whole == name || model::isFlushEdge(edge, name)) return {name};
            const topo::HalfEdge* h = edge.halfEdge;
            if (h == nullptr || h->twin == nullptr || h->face == nullptr ||
                h->twin->face == nullptr) {
                continue;
            }
            const auto faceName = [](const topo::Face& face) {
                return model::wholeFaceName(model::logicalFace(face.topoId.tag()));
            };
            const std::string a = faceName(*h->face);
            const std::string b = faceName(*h->twin->face);
            if (model::edgeNameBetween(a, b) == name) {
                between.insert(std::move(whole));
            } else if ((isOfSide(whole) || isOfSide(a) || isOfSide(b)) &&
                       (alongAll(whole) == name ||
                        model::edgeNameBetween(alongAll(a), alongAll(b)) == name)) {
                along.insert(std::move(whole));
            }
        }
    }
    if (between.size() == 1) return between;
    return !between.empty() || along.empty() ? std::set<std::string>{name} : along;
}

/// What the face or edge named whole @p name, no piece in it, is called now that is in one piece in
/// @p part, or why it cannot be told: its pieces are numbered anew, or the part has none of it.
FormerNames::Read inOnePiece(StoredReference::Kind kind, const std::string& name,
                             const std::vector<const topo::Solid*>& part) {
    std::set<std::string> found;  // by their names, which a curved one's facets or chords share
    bool each = true;             // each all there is between two faces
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
                if (logical == name) return {name, nullptr};
                found.insert(std::move(logical));
                each = false;
            }
        } else {
            for (const topo::Edge& edge : solid->edges()) {
                if (!edge.alive) continue;
                std::string logical = model::logicalEdge(edge.topoId.tag());
                if (model::wholeFaceName(logical) != name && !model::isFlushEdge(edge, name)) {
                    continue;
                }
                if (logical == name) return {name, nullptr};
                each = each && wholeBetweenPieces(edge, logical);
                found.insert(std::move(logical));
            }
        }
    }
    if (found.empty()) return {{}, kGone};
    if (found.size() > 1) return {{}, kPiecesAnew};
    // One that took it in, all of it.
    if (model::wholeFaceName(*found.begin()) == *found.begin()) return {name, nullptr};
    // A groove's edge along a face it cut in two is the only one between the two: it is that one,
    // whichever number the piece it is on has now.
    if (each) return {*found.begin(), nullptr};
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

/// Whether @p part has what @p name is for (model::findFaces, model::findEdges).
bool isThere(StoredReference::Kind kind, const std::string& name,
             const std::vector<const topo::Solid*>& part) {
    return std::any_of(part.begin(), part.end(), [&](const topo::Solid* solid) {
        return kind == StoredReference::Kind::Face ? !model::findFaces(*solid, name).empty()
                                                   : !model::findEdges(*solid, name).empty();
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

/// A blend's patch over a corner is `<feature>/blend/corner:<k>`.
constexpr const char* kCorner = "blend/corner:";

/// Whether the patch over a corner that @p name holds is the only one its blend has in @p part.
bool isOnlyCorner(const std::string& name, const std::vector<const topo::Solid*>& part) {
    const std::size_t corner = name.find(kCorner);
    // The feature is named before it, or, of an edge between two of its faces, before both.
    std::string blend = name.substr(0, name.find("/edge:"));
    if (corner > 0 && name[corner - 1] == '/') {
        const std::size_t before = name.find_last_of("|:", corner);
        const std::size_t from = before == std::string::npos ? 0 : before + 1;
        blend = name.substr(from, corner - 1 - from);
    }
    const std::string first = blend + "/" + kCorner;
    std::set<std::string> patches;
    for (const topo::Solid* solid : part) {
        for (const topo::Face& face : solid->faces()) {
            const std::string whole = model::wholeFaceName(model::logicalFace(face.topoId.tag()));
            if (face.alive && whole.rfind(first, 0) == 0) patches.insert(whole);
        }
    }
    return patches.size() == 1 &&
           name.find(patches.begin()->substr(blend.size() + 1)) != std::string::npos;
}

/// Whether a name of feature @p id's is in @p name: `<id>/…`, not the end of a longer one.
bool holdsNameOf(const std::string& id, const std::string& name) {
    const std::string source = id + "/";
    for (std::size_t at = name.find(source); at != std::string::npos;
         at = name.find(source, at + 1)) {
        if (at == 0 || std::string_view("/:|").find(name[at - 1]) != std::string_view::npos) {
            return true;
        }
    }
    return false;
}

}  // namespace

FormerNames::Read FormerNames::read(const StoredReference& kept, const BuildContext& part) const {
    if (kept.name.empty()) return {};
    if (kept.given == NameAge::Now) return {kept.name, nullptr};
    // The flat faces of one, and the edges between, are what they were.
    if (isOfFlatImport(kept.name) && has(kept.kind, kept.name, part.solidsWith(kept.name))) {
        return {kept.name, nullptr};
    }
    const bool anew = piecesAnew(kept.given);
    const bool blendsAnew = this->blendsAnew(kept.given);
    std::string name = blendsAnew ? withoutBody(kept.name) : kept.name;
    // No blend stops where a chord does.
    const bool allRound = kept.allRound && holds(name, "/chord:") && !holds(name, "/seam:");
    if (allRound) name = model::logicalEdge(name);
    if (m_met.refacesAnew(kept.given) && isOfPrism(name) &&
        !isThere(kept.kind, name, part.solidsWith(name))) {
        return {{}, kShellAnew};
    }
    if (!anew && !blendsAnew && !m_met.facesAnew(kept.given)) {
        if (kept.given == NameAge::BeforeBooleans) name = withSeamsNow(name);
        return {std::move(name), nullptr, allRound};
    }
    if (m_met.loft()) name = withSideNow(name, part.solids());
    if (holds(name, "/chord:") || holds(name, "/seam:")) return {{}, kLinesAnew};
    if (blendsAnew && holds(name, kCorner) && !isOnlyCorner(name, part.solids())) {
        return {{}, kCornersAnew};
    }
    const std::string whole = model::wholeFaceName(name);  // no `/piece:` in it, wherever it was
    if (holds(name, "/facet:")) {
        // A piece of a facet is no facet now: they are cut at the edges, not across them. One an
        // exact Boolean numbered on from its feature's own (model::nameAsTheirFeatures) has another
        // place once a blend has met its face, and one an exact blend did so once a shell or a
        // draft has. What a blend or a shell makes is cut into facets of its own.
        const bool numberedOn =
            (kept.given != NameAge::BeforeBooleans && m_met.boolean()) ||
            (kept.given == NameAge::BeforeShells && m_met.wasInFacets(NameAge::BeforeBlends));
        const bool same = whole == name && !numberedOn && !isOfBlend(name) && !isOfShell(name);
        if (same && has(kept.kind, name, part.solidsWith(name))) return {name, nullptr};
        std::string round = model::wholeFaceName(model::logicalFace(whole));
        if (kept.anyPiece && hasRound(round, part.solids())) return {std::move(round), nullptr};
        return {{}, kFacetsAnew};
    }
    const std::set<std::string> all = kept.kind == StoredReference::Kind::Edge
                                          ? edgesNow(whole, part.solids())
                                          : facesNow(whole, part.solids());
    if (all.size() > 1) {
        // One all along a loft or a sweep, that is several now.
        if (whole != name && !kept.anyPiece) return {{}, kPiecesAnew};
        if (allRound) return {{}, kLinesAnew};  // one chord of it, which is of one of them
        if (holds(kept.name, "/facet:")) return {{}, kSeveralFaces};  // one facet, of one of them
        if (kept.isListed) {
            return {*all.begin(), nullptr, false, {std::next(all.begin()), all.end()}};
        }
        if (kept.kind == StoredReference::Kind::Edge) return {{}, kSeveral};
        // One face alone was the first facet of them all, which a later one was only where that was
        // gone; and which of those is not to be told.
        std::string first = model::logicalFace(withSideNow(whole + "/facet:0", part.solids()));
        if (all.count(first) == 0) return {{}, kSeveralFaces};
        return onPlane({std::move(first), nullptr}, kept, part);
    }
    std::string now = *all.begin();
    if (whole != name && !kept.anyPiece) {
        // Pieces only blends have met since are numbered as they were, and those a draft has, where
        // the edge is still in as many; a corner's patch was cut in facets called its pieces.
        if (!anew && !(blendsAnew && holds(name, kCorner)) &&
            (!m_met.facesAnew(kept.given) || isThere(kept.kind, name, part.solidsWith(name)))) {
            return {std::move(name), nullptr, allRound};
        }
        Read read = inOnePiece(kept.kind, now, part.solids());
        read.allRound = allRound && read.lost == nullptr;
        return read;
    }
    if (kept.kind == StoredReference::Kind::Edge && !isThere(kept.kind, now, part.solids())) {
        // One of its faces is in pieces that facets had in one: it is still the edge between them.
        Read read = inOnePiece(kept.kind, now, part.solids());
        if (read.lost == nullptr) now = std::move(read.name);
    }
    return onPlane({std::move(now), nullptr, allRound}, kept, part);
}

FormerNames::Read FormerNames::onPlane(Read read, const StoredReference& kept,
                                       const BuildContext& part) {
    if (kept.kind != StoredReference::Kind::Face || !kept.anyPiece || !isOfSide(kept.name)) {
        return read;
    }
    for (const topo::Solid* solid : part.solids()) {
        const topo::Face* face = model::findFace(*solid, read.name);
        if (face == nullptr) continue;
        if (!model::planeOf(*face, model::outwardSign(*solid))) return {{}, kRoundNow};
        return read;
    }
    return read;
}

bool FormerNames::isOfGone(const std::string& name) const {
    return std::any_of(m_since.gone.begin(), m_since.gone.end(),
                       [&name](const std::string& id) { return holdsNameOf(id, name); });
}

bool FormerNames::isOfBlend(const std::string& name) const {
    return std::any_of(m_features.begin(), m_features.end(), [&name](const Feature* feature) {
        return feature->blends() && name.rfind(feature->featureID() + "/", 0) == 0;
    });
}

bool FormerNames::isOfShell(const std::string& name) const {
    return std::any_of(m_features.begin(), m_features.end(), [&name](const Feature* feature) {
        return dynamic_cast<const ShellFeature*>(feature) != nullptr &&
               name.rfind(feature->featureID() + "/", 0) == 0;
    });
}

bool FormerNames::isOfPrism(const std::string& name) const {
    return std::any_of(m_features.begin(), m_features.end(), [&name](const Feature* feature) {
        const auto* shell = dynamic_cast<const ShellFeature*>(feature);
        return shell != nullptr && shell->method() == ShellFeature::Method::Prism &&
               holdsNameOf(shell->featureID(), name);
    });
}

bool FormerNames::isOfFlatImport(const std::string& name) const {
    return !holds(name, "/piece:") &&
           std::any_of(m_features.begin(), m_features.end(), [&name](const Feature* feature) {
               const auto* imported = dynamic_cast<const ImportedBodyFeature*>(feature);
               return imported != nullptr && !imported->isReadExactly() &&
                      name.rfind(imported->featureID() + "/", 0) == 0;
           });
}

std::string FormerNames::withoutBody(const std::string& name) const {
    static constexpr std::string_view kBody = "body:";
    std::string now = name;
    // `<blend>/body:<k>/…`, or in the name of an edge between two of one blend's faces
    // `<blend>/edge:body:<k>/…|body:<k>/…`.
    if (std::none_of(m_features.begin(), m_features.end(), [&name](const Feature* feature) {
            return feature->blends() && name.find(feature->featureID() + "/") != std::string::npos;
        })) {
        return now;
    }
    for (std::size_t at = now.find(kBody); at != std::string::npos; at = now.find(kBody, at)) {
        std::size_t end = at + kBody.size();
        while (end < now.size() && std::isdigit(static_cast<unsigned char>(now[end])) != 0) ++end;
        const bool begins =
            at > 0 && std::string_view("/:|").find(now[at - 1]) != std::string_view::npos;
        if (begins && end > at + kBody.size() && end < now.size() && now[end] == '/') {
            now.erase(at, end + 1 - at);
        } else {
            at = end;
        }
    }
    return now;
}

std::string FormerNames::withSideNow(const std::string& name,
                                     const std::vector<const topo::Solid*>& part) const {
    static constexpr std::string_view kFacet = "/facet:";
    const std::size_t facet = name.find(kFacet);
    if (facet == std::string::npos) return name;
    for (const Feature* feature : m_features) {
        const std::string source = feature->featureID() + "/";
        if (name.rfind(source, 0) != 0) continue;
        const std::size_t number = facet + kFacet.size();
        const std::size_t end = std::min(name.find('/', number), name.size());
        std::string likeliest;
        for (const std::string& side :
             feature->formerSides(name.substr(source.size(), facet - source.size()),
                                  name.substr(number, end - number))) {
            std::string now = name.substr(0, facet) + side + name.substr(end);
            if (isThere(StoredReference::Kind::Face, model::wholeFaceName(now), part)) return now;
            if (likeliest.empty()) likeliest = std::move(now);
        }
        return likeliest.empty() ? name : likeliest;
    }
    return name;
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
    const FormerNames names = part.formerNames();
    // Which piece it is may be told again once what is gone is back.
    const bool waits = kept.given != NameAge::Now && !kept.anyPiece && names.hasGone() &&
                       holds(kept.name, "/piece:");
    if (kept.given != NameAge::Now && names.isOfGone(kept.name)) return std::nullopt;
    if (waits && !names.piecesAnew(kept.given)) return std::nullopt;
    BuildContext context;
    context.part = part.solid();
    FormerNames::Read now = names.read(kept, context);
    if (waits && now.lost == nullptr && !holds(now.name, "/piece:")) return std::nullopt;
    return now;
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
    // Of no component it has: found, or not, as it is.
    return FormerNames::Read{kept.name, nullptr};
}

NamesRead readNames(const Feature& feature, const std::string& owner, const NameReader& read,
                    std::vector<std::string>& notCarried) {
    NamesRead names;
    names.feature = feature.featureID();
    const std::vector<StoredReference> references = feature.storedReferences();
    std::set<std::pair<std::string, std::string>> kept;  // what each is to it, and its name
    for (std::size_t r = 0; r < references.size(); ++r) {
        StoredReference reference = references[r];
        if (reference.name.empty()) continue;
        reference.given = feature.namesGiven();
        FormerNames::Read now = read(reference);
        if (now.lost != nullptr) {
            notCarried.push_back(
                referenceNotCarried(owner, reference.name, reference.what, now.lost));
        } else if (!kept.emplace(reference.what, now.name).second && now.name != reference.name) {
            now.name.clear();  // one now with another of the list
        } else if (now.allRound) {
            notCarried.push_back(owner + ": " + reference.what + " is all of " + now.name +
                                 " now, one chord of it before");
        }
        if (now.name != reference.name) {
            names.references.emplace(r, NamesRead::Reference{reference.name, std::move(now.name)});
        }
        for (std::string& other : now.others) {
            if (kept.emplace(reference.what, other).second) names.also.push_back(std::move(other));
        }
    }
    return names;
}

NamesRead readNames(const Sketch& sketch, const std::string& owner, bool used,
                    const NameReader& read, std::vector<std::string>& notCarried) {
    NamesRead names;
    names.sketch = sketch.id();
    const auto nowOf = [&](StoredReference kept) -> std::optional<std::string> {
        if (kept.name.empty()) return std::nullopt;
        kept.given = sketch.namesGiven();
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

bool tookCopies(const Feature& feature, NameAge given, const PartMet& met) {
    // On what a loft or a sweep had met, both were made on facets until then.
    const bool onFacets = given != NameAge::Now && met.loft();
    if (dynamic_cast<const FilletFeature*>(&feature) != nullptr) {
        return onFacets || isOlder(given, NameAge::BeforeShells);
    }
    const auto* shell = dynamic_cast<const ShellFeature*>(&feature);
    return shell != nullptr && shell->method() == ShellFeature::Method::Offset &&
           (onFacets || isOlder(given, NameAge::BeforeLofts));
}

std::vector<std::string> copiesTaken(const Feature& feature, const BuildContext& part) {
    std::vector<const topo::Solid*> bodies = part.solids();
    std::vector<std::unique_ptr<topo::Solid>> separate;
    if (part.bodies.empty() && !bodies.empty()) {
        separate = model::Pattern::separate(*bodies.front());
        bodies.clear();
        for (const auto& body : separate) bodies.push_back(body.get());
    }
    std::vector<std::string> names;
    const bool ofShell = dynamic_cast<const ShellFeature*>(&feature) != nullptr;
    // One of several bodies was not hollowed.
    if (bodies.empty() || (ofShell && bodies.size() > 1)) return names;
    std::set<std::string> kept;
    const std::vector<StoredReference> references = feature.storedReferences();
    for (const StoredReference& reference : references) {
        if (ofShell) {
            for (const topo::Face* face : model::findFaces(bodies, reference.name)) {
                kept.insert(face->topoId.tag());
            }
        } else {
            for (const topo::Edge* edge : model::findEdges(bodies, reference.name)) {
                kept.insert(edge->topoId.tag());
            }
        }
    }
    const auto take = [&](const topo::TopologyID& id) {
        if (kept.insert(id.tag()).second) names.push_back(id.tag());
    };
    for (const StoredReference& reference : references) {
        if (!ofShell) {
            // As each body was rounded by itself.
            for (const topo::Solid* body : bodies) {
                for (const topo::Edge* edge : model::findEdges(*body, reference.name)) {
                    take(edge->topoId);
                }
            }
            continue;
        }
        const topo::TopologyID id = topo::TopologyID::fromTag(reference.name);
        for (const topo::Face& face : bodies.front()->faces()) {
            const bool isCopy =
                face.alive && (face.topoId.isDescendantOf(id) ||
                               std::any_of(face.alsoNamed.begin(), face.alsoNamed.end(),
                                           [&id](const topo::TopologyID& other) {
                                               return other.isDescendantOf(id);
                                           }));
            if (isCopy) take(face.topoId);
        }
    }
    return names;
}

bool makesCopies(const Feature& feature) {
    return dynamic_cast<const PatternFeature*>(&feature) != nullptr ||
           dynamic_cast<const MirrorFeature*>(&feature) != nullptr;
}

void NamesRead::applyTo(Feature& to) const {
    // What a build of the feature itself has kept already is left as it is.
    const std::vector<StoredReference> held = to.storedReferences();
    // From the last to the first: a list is one shorter after each it drops.
    for (auto it = references.rbegin(); it != references.rend(); ++it) {
        if (it->first < held.size() && held[it->first].name == it->second.was) {
            to.setStoredReference(it->first, it->second.now);
        }
    }
    for (const std::string& name : also) to.addStoredReference(name);
    if (!waits) to.setNamesGiven(NameAge::Now);
}

void NamesRead::applyTo(Sketch& to) const {
    // On a face no longer, it stays where its last build placed it; an edge no longer drawn again
    // from the part stays as it was last drawn.
    if (face) to.setFace(*face);
    for (const auto& entity : to.entities()) {
        const auto found = edges.find(entity->id());
        if (found != edges.end()) entity->setSourceEdge(found->second);
    }
    if (!waits) to.setNamesGiven(NameAge::Now);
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
