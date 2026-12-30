#include "horizon/modeling/Naming.h"

#include <algorithm>
#include <cctype>
#include <map>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horizon/math/BoundingBox.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model {

namespace {

/// @p tag without its `/<part>:<k>` component, if it has one, and the
/// `/piece:<n>` of any piece of it after that (a boolean appends it, after a
/// pattern copy's `/pattern:1` too): what else follows is kept, so a copy's
/// curve is its own.
std::string without(const std::string& tag, const char* part) {
    const size_t at = tag.find(part);
    if (at == std::string::npos) return tag;
    static constexpr std::string_view kPiece = "/piece:";
    std::string out = tag.substr(0, at);
    size_t from = tag.find('/', at + 1);
    while (from != std::string::npos) {
        const size_t next = tag.find('/', from + 1);
        if (tag.compare(from, kPiece.size(), kPiece) != 0) {
            out += tag.substr(from, next == std::string::npos ? std::string::npos : next - from);
        }
        from = next;
    }
    return out;
}

}  // namespace

std::string logicalFace(const std::string& faceTag) {
    return without(faceTag, "/facet:");
}

std::string logicalEdge(const std::string& edgeTag) {
    return without(edgeTag, "/chord:");
}

std::string edgeNameBetween(const std::string& faceA, const std::string& faceB) {
    const std::string* a = &faceA;
    const std::string* b = &faceB;
    if (*b < *a) std::swap(a, b);
    std::string bufferA;
    std::string bufferB;
    // A facet's logical face: its name less its `/facet:<k>`; any other face's is its name.
    const auto logical = [](const std::string& tag, std::string& buffer) -> const std::string& {
        if (tag.find("/facet:") == std::string::npos) return tag;
        buffer = logicalFace(tag);
        return buffer;
    };
    const std::string& la = logical(*a, bufferA);
    const std::string& lb = logical(*b, bufferB);
    std::string name;
    if (la == lb) {
        name.reserve(la.size() + 5);
        name.append(la).append("/seam");  // between two facets of one face
        return name;
    }
    const size_t slash = la.find('/');
    if (slash != std::string::npos && lb.compare(0, slash + 1, la, 0, slash + 1) == 0) {
        name.reserve(la.size() + lb.size() + 7);
        name.append(la, 0, slash)
            .append("/edge:")
            .append(la, slash + 1)
            .append("|")
            .append(lb, slash + 1);
    } else {
        name.reserve(la.size() + lb.size() + 6);
        name.append("edge:").append(la).append("|").append(lb);
    }
    return name;
}

void nameEdgesByFaces(topo::Solid& solid) {
    std::map<std::string, int> seen;
    for (auto& edge : solid.edges()) {
        const topo::HalfEdge* he = edge.halfEdge;
        if (he == nullptr || he->twin == nullptr || he->face == nullptr ||
            he->twin->face == nullptr || !he->face->topoId.isValid() ||
            !he->twin->face->topoId.isValid()) {
            continue;
        }
        std::string a = he->face->topoId.tag();
        std::string b = he->twin->face->topoId.tag();
        if (b < a) std::swap(a, b);

        // The source both faces share, if they share one.
        std::string tag;
        const size_t slash = a.find('/');
        if (slash != std::string::npos && b.compare(0, slash + 1, a, 0, slash + 1) == 0) {
            tag = a.substr(0, slash) + "/edge:" + a.substr(slash + 1) + "|" + b.substr(slash + 1);
        } else {
            tag = "edge:" + a + "|" + b;
        }
        const int k = seen[tag]++;
        if (k > 0) tag += "#" + std::to_string(k);
        edge.topoId = topo::TopologyID::fromTag(tag);
    }
}

void nameEdgesLogically(topo::Solid& solid) {
    // Each edge's base name, from its logical faces; how many share it. Hashed, and the faces'
    // names read where they are, not copied: a prism of 50,000 sides has 150,000 edges to name.
    std::vector<std::string> base(solid.edges().size());
    std::unordered_map<std::string_view, int> count;
    count.reserve(solid.edges().size());
    size_t i = 0;
    for (const auto& edge : solid.edges()) {
        std::string& name = base[i++];
        const topo::HalfEdge* he = edge.halfEdge;
        if (he == nullptr || he->twin == nullptr || he->face == nullptr ||
            he->twin->face == nullptr || !he->face->topoId.isValid() ||
            !he->twin->face->topoId.isValid()) {
            continue;
        }
        name = edgeNameBetween(he->face->topoId.tag(), he->twin->face->topoId.tag());
    }
    for (const std::string& name : base) {
        if (!name.empty()) ++count[name];
    }
    std::unordered_map<std::string_view, int> next;
    i = 0;
    for (auto& edge : solid.edges()) {
        const std::string& name = base[i++];
        if (name.empty()) continue;
        const bool seam = name.size() > 5 && name.compare(name.size() - 5, 5, "/seam") == 0;
        if (!seam && count.at(name) == 1) {
            edge.topoId = topo::TopologyID::fromTag(name);
            continue;
        }
        const int k = next[name]++;
        edge.topoId = topo::TopologyID::fromTag(seam ? name + ":" + std::to_string(k)
                                                     : name + "/chord:" + std::to_string(k));
    }
}

void scopeToFeature(topo::Solid& solid, const std::string& featureID) {
    const auto scoped = [&featureID](const topo::TopologyID& id) {
        const std::string& tag = id.tag();
        const size_t slash = tag.find('/');
        return topo::TopologyID::fromTag(
            featureID + "/" + (slash == std::string::npos ? tag : tag.substr(slash + 1)));
    };
    for (auto& face : solid.faces()) {
        if (face.topoId.isValid()) face.topoId = scoped(face.topoId);
        for (auto& name : face.alsoNamed) name = scoped(name);
        // One that was told apart by its source alone is the face's own now.
        face.alsoNamed.erase(std::remove(face.alsoNamed.begin(), face.alsoNamed.end(), face.topoId),
                             face.alsoNamed.end());
    }
    for (auto& edge : solid.edges()) {
        if (edge.topoId.isValid()) edge.topoId = scoped(edge.topoId);
    }
}

std::string wholeOf(const std::string& tag) {
    static constexpr std::string_view kPiece = "/piece:";
    const size_t at = tag.rfind('/');
    if (at == std::string::npos || tag.compare(at, kPiece.size(), kPiece) != 0) return {};
    return tag.substr(0, at);
}

bool isFlushEdge(const topo::Edge& edge, const std::string& name) {
    const topo::HalfEdge* h = edge.halfEdge;
    if (h == nullptr || h->twin == nullptr || h->face == nullptr || h->twin->face == nullptr ||
        (h->face->alsoNamed.empty() && h->twin->face->alsoNamed.empty())) {
        return false;
    }
    // Between two facets of one face, or along its seam: no edge of it, though the face has the
    // names of both that one was between.
    if (logicalFace(h->face->topoId.tag()) == logicalFace(h->twin->face->topoId.tag())) {
        return false;
    }
    // Each name of a face, and of the face it is a piece of.
    const auto namesOf = [](const topo::Face& face) {
        std::vector<std::string> names;
        const auto add = [&names](const std::string& tag) {
            names.push_back(tag);
            std::string whole = wholeFaceName(tag);
            if (whole != tag) names.push_back(std::move(whole));
        };
        add(face.topoId.tag());
        for (const topo::TopologyID& id : face.alsoNamed) add(id.tag());
        return names;
    };
    // An assembly's names are its parts' with `c<id>/` before each: an edge's too, whole.
    const auto between = [&name](const std::string& one, const std::string& other) {
        std::size_t at = 0;
        while (edgeNameBetween(one.substr(at), other.substr(at)) != name.substr(at)) {
            std::size_t end = at;
            if (end < name.size() && name[end] == 'c') ++end;
            while (end > at && end < name.size() && name[end] >= '0' && name[end] <= '9') ++end;
            if (end < at + 2 || end >= name.size() || name[end] != '/') return false;
            ++end;
            if (one.compare(at, end - at, name, at, end - at) != 0 ||
                other.compare(at, end - at, name, at, end - at) != 0) {
                return false;
            }
            at = end;
        }
        return true;
    };
    const std::vector<std::string> ones = namesOf(*h->face);
    const std::vector<std::string> others = namesOf(*h->twin->face);
    return std::any_of(ones.begin(), ones.end(), [&](const std::string& one) {
        return std::any_of(others.begin(), others.end(),
                           [&](const std::string& other) { return between(one, other); });
    });
}

namespace {

/// The bodies of a part, or the one there is.
using Bodies = std::vector<const topo::Solid*>;

/// Whether @p tag, a face's or an edge's, is that of a piece of what goes by @p name: its own, or
/// of an edge beside a piece of a face.
bool isPieceOf(const std::string& tag, const std::string& name) {
    if (tag.size() <= name.size()) return false;
    if (wholeFaceName(tag) == name) return true;
    return tag.compare(0, name.size(), name) == 0 && wholeFaceName(tag.substr(name.size())).empty();
}

/// Whether @p face took in one that went by @p name, or a facet of it.
bool tookIn(const topo::Face& face, const std::string& name) {
    return std::any_of(face.alsoNamed.begin(), face.alsoNamed.end(),
                       [&](const topo::TopologyID& id) {
                           return id.tag() == name || logicalFace(id.tag()) == name;
                       });
}

/// Whether @p face took in a piece of the one that went by @p name.
bool tookPieceOf(const topo::Face& face, const std::string& name) {
    return std::any_of(
        face.alsoNamed.begin(), face.alsoNamed.end(),
        [&](const topo::TopologyID& id) { return isPieceOf(logicalFace(id.tag()), name); });
}

/// The faces that are @p name whole: the one with that name, or its facets, or those that took it
/// in, or some of its pieces, with the pieces that are left.
std::vector<const topo::Face*> wholeFaces(const Bodies& bodies, const std::string& name) {
    std::vector<const topo::Face*> facets;
    std::vector<const topo::Face*> taken;
    bool isTaken = false;
    for (const topo::Solid* solid : bodies) {
        for (const topo::Face& face : solid->faces()) {
            if (!face.alive) continue;
            if (face.topoId.tag() == name) return {&face};
            const std::string logical = logicalFace(face.topoId.tag());
            if (logical == name) facets.push_back(&face);
            const bool took = tookIn(face, name) || tookPieceOf(face, name);
            isTaken = isTaken || took;
            if (took || isPieceOf(logical, name)) taken.push_back(&face);
        }
    }
    if (!facets.empty()) return facets;
    return isTaken ? taken : std::vector<const topo::Face*>{};
}

/// The edges that are @p name whole, as wholeFaces() has faces.
std::vector<const topo::Edge*> wholeEdges(const Bodies& bodies, const std::string& name) {
    std::vector<const topo::Edge*> chords;
    std::vector<const topo::Edge*> between;
    bool isBetween = false;
    for (const topo::Solid* solid : bodies) {
        for (const topo::Edge& edge : solid->edges()) {
            if (!edge.alive) continue;
            if (edge.topoId.tag() == name) return {&edge};
            const std::string logical = logicalEdge(edge.topoId.tag());
            if (logical == name) chords.push_back(&edge);
            const bool flush = isFlushEdge(edge, name);
            isBetween = isBetween || flush;
            if (flush || isPieceOf(logical, name)) between.push_back(&edge);
        }
    }
    if (!chords.empty()) return chords;
    return isBetween ? between : std::vector<const topo::Edge*>{};
}

}  // namespace

std::vector<const topo::Face*> findFaces(const topo::Solid& solid, const std::string& name) {
    return findFaces(Bodies{&solid}, name);
}

std::vector<const topo::Face*> findFaces(const Bodies& bodies, const std::string& name) {
    if (name.empty()) return {};
    std::vector<const topo::Face*> found = wholeFaces(bodies, name);
    if (!found.empty()) return found;
    const topo::TopologyID id = topo::TopologyID::fromTag(name);
    for (const topo::Solid* solid : bodies) {
        for (const topo::Face& face : solid->faces()) {
            if (face.alive && face.topoId.isDescendantOf(id)) found.push_back(&face);
        }
    }
    if (!found.empty()) return found;
    // A piece that is there no more: of a face in one piece now, never another of its pieces.
    const std::string whole = wholeFaceName(name);
    if (whole == name) return {};
    found = wholeFaces(bodies, whole);
    const bool pieces = std::any_of(found.begin(), found.end(), [&](const topo::Face* face) {
        const std::string tag = logicalFace(face->topoId.tag());
        return wholeFaceName(tag) != tag || (tag != whole && !tookIn(*face, whole));
    });
    return pieces ? std::vector<const topo::Face*>{} : found;
}

const topo::Face* findFace(const topo::Solid& solid, const std::string& name) {
    const std::vector<const topo::Face*> found = findFaces(solid, name);
    return found.empty() ? nullptr : found.front();
}

std::vector<const topo::Edge*> findEdges(const topo::Solid& solid, const std::string& name) {
    return findEdges(Bodies{&solid}, name);
}

std::vector<const topo::Edge*> findEdges(const Bodies& bodies, const std::string& name) {
    if (name.empty()) return {};
    std::vector<const topo::Edge*> found = wholeEdges(bodies, name);
    if (!found.empty()) return found;
    const topo::TopologyID id = topo::TopologyID::fromTag(name);
    for (const topo::Solid* solid : bodies) {
        for (const topo::Edge& edge : solid->edges()) {
            if (edge.alive && edge.topoId.isDescendantOf(id)) found.push_back(&edge);
        }
    }
    if (!found.empty()) return found;
    const std::string whole = wholeEdgeName(name);  // as findFaces() has a face's
    if (whole == name) return {};
    found = wholeEdges(bodies, whole);
    const bool pieces = std::any_of(found.begin(), found.end(), [](const topo::Edge* edge) {
        return wholeEdgeName(edge->topoId.tag()) != logicalEdge(edge->topoId.tag());
    });
    return pieces ? std::vector<const topo::Edge*>{} : found;
}

}  // namespace hz::model
