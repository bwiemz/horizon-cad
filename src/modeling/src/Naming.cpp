#include "horizon/modeling/Naming.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model {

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

namespace {

/// The two face names an edge parts, in order; empty when either face has none.
std::pair<std::string, std::string> facePair(const topo::Edge& edge) {
    const topo::HalfEdge* he = edge.halfEdge;
    if (he == nullptr || he->twin == nullptr || he->face == nullptr || he->twin->face == nullptr ||
        !he->face->topoId.isValid() || !he->twin->face->topoId.isValid()) {
        return {};
    }
    std::string a = he->face->topoId.tag();
    std::string b = he->twin->face->topoId.tag();
    if (b < a) std::swap(a, b);
    return {a, b};
}

}  // namespace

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

void nameBridgeEdges(topo::Solid& faceted, const topo::Solid& exact) {
    // Every name the exact solid's edges have: a chord of one keeps its name, and no line is
    // named so.
    std::unordered_set<std::string> exactNames;
    for (const auto& edge : exact.edges()) {
        if (edge.topoId.isValid()) exactNames.insert(edge.topoId.tag());
    }
    std::unordered_map<std::string, int> next;  // by face: the number its next seam may take
    // Each face's logical face, once: a face's grid lines are many.
    std::unordered_map<const topo::Face*, std::string> logical;
    const auto logicalOf = [&logical](const topo::Face* f) -> const std::string& {
        auto found = logical.find(f);
        if (found == logical.end()) found = logical.emplace(f, logicalFace(f->topoId.tag())).first;
        return found->second;
    };
    for (auto& edge : faceted.edges()) {
        if (edge.topoId.isValid()) {
            const std::string& tag = edge.topoId.tag();
            if (exactNames.count(tag) != 0 || (tag.find("/chord:") != std::string::npos &&
                                               exactNames.count(logicalEdge(tag)) != 0)) {
                continue;  // a chord of an exact edge
            }
        }
        const topo::HalfEdge* he = edge.halfEdge;
        if (he == nullptr || he->twin == nullptr || he->face == nullptr ||
            he->twin->face == nullptr || !he->face->topoId.isValid() ||
            !he->twin->face->topoId.isValid()) {
            continue;
        }
        const std::string& face = logicalOf(he->face);
        if (logicalOf(he->twin->face) != face) continue;  // not inside one face
        int& n = next[face];
        std::string name = face + "/seam:" + std::to_string(n++);
        while (exactNames.count(name) != 0) name = face + "/seam:" + std::to_string(n++);
        edge.topoId = topo::TopologyID::fromTag(name);
    }
}

namespace {

/// The name nameEdgesLogically gives an edge between faces named @p a and @p b (its base, before
/// any `/chord:<k>` or `:<k>` of a seam's), and whether it is a seam.
std::pair<std::string, bool> logicalBase(std::string a, std::string b) {
    if (b < a) std::swap(a, b);
    const std::string la = logicalFace(a);
    const std::string lb = logicalFace(b);
    if (la == lb) return {la + "/seam", true};
    const size_t slash = la.find('/');
    if (slash != std::string::npos && lb.compare(0, slash + 1, la, 0, slash + 1) == 0) {
        return {la.substr(0, slash) + "/edge:" + la.substr(slash + 1) + "|" + lb.substr(slash + 1),
                false};
    }
    return {"edge:" + la + "|" + lb, false};
}

/// @p masters' points, found again near where they are: each within @p within of one.
class PointIndex {
public:
    PointIndex(const std::vector<math::Vec3>& points, double within)
        : points_(points), within_(within), cell_(std::max(within, 1e-300) * 64.0) {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (finite(points[i])) grid_[keyOf(points[i])].push_back(i);
        }
    }

    /// The point nearest @p p within the distance given, if one is; none for a point with a
    /// coordinate that is not finite, which is near nothing.
    std::optional<std::size_t> find(const math::Vec3& p) const {
        if (!finite(p)) return std::nullopt;
        const Key k = keyOf(p);
        std::optional<std::size_t> best;
        double nearest = within_;
        // The cells a ball of the distance given about @p p reaches: its own, and a neighbour only
        // along an axis where it comes that near the cell's side (twice that, for the rounding of
        // where the side is).
        const auto reach = [this](double x, std::int64_t cell) {
            const double below = x - static_cast<double>(cell) * cell_;
            const double near = 2.0 * within_;
            return std::pair<std::int64_t, std::int64_t>{below <= near ? -1 : 0,
                                                         cell_ - below <= near ? 1 : 0};
        };
        const auto rx = reach(p.x, std::get<0>(k));
        const auto ry = reach(p.y, std::get<1>(k));
        const auto rz = reach(p.z, std::get<2>(k));
        for (std::int64_t dx = rx.first; dx <= rx.second; ++dx) {
            for (std::int64_t dy = ry.first; dy <= ry.second; ++dy) {
                for (std::int64_t dz = rz.first; dz <= rz.second; ++dz) {
                    const auto found =
                        grid_.find({std::get<0>(k) + dx, std::get<1>(k) + dy, std::get<2>(k) + dz});
                    if (found == grid_.end()) continue;
                    for (std::size_t i : found->second) {
                        const double d = (points_[i] - p).length();
                        if (d <= nearest) {
                            nearest = d;
                            best = i;
                        }
                    }
                }
            }
        }
        return best;
    }

private:
    using Key = std::tuple<std::int64_t, std::int64_t, std::int64_t>;
    /// Whether @p p's cell can be had: its coordinates finite, and within the cells' reach.
    bool finite(const math::Vec3& p) const {
        const double reach = 1e18 * cell_;
        return std::abs(p.x) < reach && std::abs(p.y) < reach && std::abs(p.z) < reach;
    }
    struct KeyHash {
        std::size_t operator()(const Key& k) const {
            const auto h = [](std::int64_t v) { return std::hash<std::int64_t>{}(v); };
            return h(std::get<0>(k)) * 73856093u ^ h(std::get<1>(k)) * 19349663u ^
                   h(std::get<2>(k)) * 83492791u;
        }
    };
    Key keyOf(const math::Vec3& p) const {
        return {static_cast<std::int64_t>(std::floor(p.x / cell_)),
                static_cast<std::int64_t>(std::floor(p.y / cell_)),
                static_cast<std::int64_t>(std::floor(p.z / cell_))};
    }
    const std::vector<math::Vec3>& points_;
    double within_;
    double cell_;
    std::unordered_map<Key, std::vector<std::size_t>, KeyHash> grid_;
};

using PointPair = std::pair<std::size_t, std::size_t>;

PointPair unordered(std::size_t a, std::size_t b) {
    return a < b ? PointPair{a, b} : PointPair{b, a};
}

struct PointPairHash {
    std::size_t operator()(const PointPair& p) const {
        return std::hash<std::size_t>{}(p.first) * 1000003u ^ std::hash<std::size_t>{}(p.second);
    }
};

/// Each of @p masters' edges' name, as nameEdgesLogically gave it: by the two faces it parts,
/// numbered in the order master made the edges.
std::unordered_map<PointPair, std::string, PointPairHash> mastersEdgeNames(
    const MastersFacets& masters) {
    /// The faces an edge parts: the first two, and how many.
    struct Parted {
        std::size_t first = 0;
        std::size_t second = 0;
        std::size_t count = 0;
    };
    std::unordered_map<PointPair, Parted, PointPairHash> facesOf;
    std::vector<PointPair> order;
    const auto walk = [&](const std::vector<std::size_t>& loop, std::size_t f) {
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const PointPair e = unordered(loop[i], loop[(i + 1) % loop.size()]);
            Parted& faces = facesOf[e];
            if (faces.count == 0 && masters.edges.empty()) order.push_back(e);
            if (faces.count == 0) faces.first = f;
            if (faces.count == 1) faces.second = f;
            ++faces.count;
        }
    };
    for (std::size_t f = 0; f < masters.faces.size(); ++f) {
        walk(masters.faces[f], f);
        if (f < masters.holes.size()) {
            for (const auto& hole : masters.holes[f]) walk(hole, f);
        }
    }
    if (!masters.edges.empty()) {
        for (const auto& e : masters.edges) order.push_back(unordered(e.first, e.second));
    }
    // Each edge's base (logicalBase), how many edges share it, and the number the next takes: had
    // once for each pair of faces (a curve's chords part the same two), and kept by name (a
    // face's seams part many pairs of its facets).
    struct Base {
        std::string name;
        bool seam = false;
        int count = 0;
        int next = 0;
    };
    std::vector<Base> bases;
    std::unordered_map<std::string, std::size_t> baseNamed;
    std::unordered_map<PointPair, std::size_t, PointPairHash> pairBase;
    constexpr std::size_t kNoBase = static_cast<std::size_t>(-1);
    std::vector<std::size_t> baseOf(order.size(), kNoBase);
    for (std::size_t i = 0; i < order.size(); ++i) {
        const auto found = facesOf.find(order[i]);
        if (found == facesOf.end() || found->second.count != 2) continue;
        const std::size_t a = found->second.first;
        const std::size_t b = found->second.second;
        auto known = pairBase.find(unordered(a, b));
        if (known == pairBase.end()) {
            auto made = logicalBase(masters.faceNames[a], masters.faceNames[b]);
            const auto named = baseNamed.emplace(made.first, bases.size());
            if (named.second) bases.push_back({std::move(made.first), made.second});
            known = pairBase.emplace(unordered(a, b), named.first->second).first;
        }
        baseOf[i] = known->second;
        ++bases[baseOf[i]].count;
    }
    std::unordered_map<PointPair, std::string, PointPairHash> names;
    names.reserve(order.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
        if (baseOf[i] == kNoBase) continue;
        Base& base = bases[baseOf[i]];
        if (!base.seam && base.count == 1) {
            names[order[i]] = base.name;
            continue;
        }
        const int k = base.next++;
        names[order[i]] = base.seam ? base.name + ":" + std::to_string(k)
                                    : base.name + "/chord:" + std::to_string(k);
    }
    return names;
}

/// Whether @p tag names a seam, a facet or a chord numbered `<prefix><k>`: its prefix, for
/// renumbering.
std::optional<std::string> numberedPrefix(const std::string& tag) {
    for (const char* part : {"/seam:", "/facet:", "/chord:"}) {
        const size_t at = tag.rfind(part);
        if (at == std::string::npos) continue;
        const size_t from = at + std::char_traits<char>::length(part);
        if (from < tag.size() &&
            std::all_of(tag.begin() + static_cast<std::ptrdiff_t>(from), tag.end(),
                        [](unsigned char c) { return std::isdigit(c) != 0; })) {
            return tag.substr(0, from);
        }
    }
    return std::nullopt;
}

}  // namespace

void nameAsMasters(topo::Solid& bridge, topo::Solid& exact, const MastersFacets& masters) {
    if (masters.points.empty()) return;
    // Each of the bridge's vertices, master's point there: they are master's vertices (to the
    // rounding of the curves they were evaluated on).
    // Within 1e-9 of the construction's reach: its size, or how far it lies from the origin.
    math::Vec3 lo(std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
                  std::numeric_limits<double>::infinity());
    math::Vec3 hi = lo * -1.0;
    double reach = 0.0;
    for (const math::Vec3& p : masters.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
        lo = math::Vec3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
        hi = math::Vec3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
        reach = std::max(reach, p.length());
    }
    const double size = std::max((hi - lo).length(), reach);
    const PointIndex points(masters.points, 1e-9 * std::max(size, 1e-300));
    std::unordered_map<const topo::Vertex*, std::size_t> at;
    for (const auto& v : bridge.vertices()) {
        if (!v.alive) continue;
        if (const auto i = points.find(v.point)) at.emplace(&v, *i);
    }
    const auto pointOf = [&at](const topo::Vertex* v) -> std::optional<std::size_t> {
        const auto found = at.find(v);
        if (found == at.end()) return std::nullopt;
        return found->second;
    };

    // Facets: master's face with the same corners.
    struct CornersHash {
        std::size_t operator()(const std::vector<std::size_t>& corners) const {
            std::size_t h = corners.size();
            for (const std::size_t c : corners) h = h * 1000003u ^ std::hash<std::size_t>{}(c);
            return h;
        }
    };
    std::unordered_map<std::vector<std::size_t>, std::size_t, CornersHash> faceAt;
    faceAt.reserve(masters.faces.size());
    for (std::size_t f = 0; f < masters.faces.size(); ++f) {
        std::vector<std::size_t> corners = masters.faces[f];
        std::sort(corners.begin(), corners.end());
        faceAt.emplace(std::move(corners), f);
    }
    // The names given, which nothing else may keep: gathered only where something is renumbered.
    std::vector<const topo::TopologyID*> given;
    std::vector<topo::Face*> unmatchedFaces;
    for (auto& face : bridge.faces()) {
        if (!face.alive || face.outerLoop == nullptr || !face.innerLoops.empty()) continue;
        std::vector<std::size_t> corners;
        bool all = true;
        const topo::HalfEdge* he = face.outerLoop->halfEdge;
        do {
            const auto p = pointOf(he->origin);
            if (!p) {
                all = false;
                break;
            }
            corners.push_back(*p);
            he = he->next;
        } while (he != face.outerLoop->halfEdge);
        std::sort(corners.begin(), corners.end());
        const auto found = all ? faceAt.find(corners) : faceAt.end();
        if (found == faceAt.end() ||
            logicalFace(masters.faceNames[found->second]) != logicalFace(face.topoId.tag())) {
            unmatchedFaces.push_back(&face);
            continue;
        }
        face.topoId = topo::TopologyID::fromTag(masters.faceNames[found->second]);
        given.push_back(&face.topoId);
    }

    // Edges: master's edge between the same points.
    const auto names = mastersEdgeNames(masters);
    static const std::string kNone;
    const auto mastersName = [&](const topo::Edge& e) -> const std::string& {
        const topo::HalfEdge* he = e.halfEdge;
        if (he == nullptr || he->twin == nullptr) return kNone;
        const auto a = pointOf(he->origin);
        const auto b = pointOf(he->twin->origin);
        if (!a || !b) return kNone;
        const auto found = names.find(unordered(*a, *b));
        return found == names.end() ? kNone : found->second;
    };
    std::unordered_map<std::string, topo::Edge*> exactByName;
    for (auto& e : exact.edges()) {
        if (e.alive && e.topoId.isValid()) exactByName[e.topoId.tag()] = &e;
    }
    // Each exact edge's chords on the bridge, in the exact solid's order; the rest are lines of a
    // grid.
    std::unordered_map<const topo::Edge*, std::size_t> exactOrder;
    std::vector<topo::Edge*> exactEdges;
    for (auto& e : exact.edges()) {
        if (!e.alive || !e.topoId.isValid()) continue;
        exactOrder.emplace(&e, exactEdges.size());
        exactEdges.push_back(&e);
    }
    std::vector<std::vector<topo::Edge*>> chordsOf(exactEdges.size());
    std::vector<topo::Edge*> lines;
    for (auto& e : bridge.edges()) {
        if (!e.alive || !e.topoId.isValid()) continue;
        // An exact edge's one chord has its name; each of several, `<its name>/chord:<k>`.
        auto found = exactByName.find(e.topoId.tag());
        if (found == exactByName.end() && e.topoId.tag().find("/chord:") != std::string::npos) {
            found = exactByName.find(logicalEdge(e.topoId.tag()));
        }
        if (found != exactByName.end()) {
            chordsOf[exactOrder.at(found->second)].push_back(&e);
        } else {
            lines.push_back(&e);
        }
    }
    std::vector<topo::Edge*> unmatchedEdges;
    const auto rename = [&given](topo::Edge& e, const std::string& name) {
        e.topoId = topo::TopologyID::fromTag(name);
        given.push_back(&e.topoId);
    };
    for (std::size_t x = 0; x < exactEdges.size(); ++x) {
        const std::vector<topo::Edge*>& chords = chordsOf[x];
        if (chords.empty()) continue;
        topo::Edge& exactEdge = *exactEdges[x];
        const std::string name = exactEdge.topoId.tag();
        const topo::HalfEdge* he = exactEdge.halfEdge;
        const bool seam =
            he != nullptr && he->twin != nullptr && he->face != nullptr &&
            he->twin->face != nullptr &&
            logicalFace(he->face->topoId.tag()) == logicalFace(he->twin->face->topoId.tag());
        if (!seam && chords.size() == 1 && chords.front()->topoId.tag() == name) {
            // An edge of one chord between two faces: where two or more part the same faces
            // (`<edge>/chord:<k>`, a half disc's lines along the offset), master numbered them
            // as it made them, and the exact edge takes its chord's number.
            const std::string& theirs = mastersName(*chords.front());
            if (!theirs.empty() && logicalEdge(theirs) == logicalEdge(name)) {
                exactEdge.topoId = topo::TopologyID::fromTag(theirs);
                rename(*chords.front(), theirs);
            } else {
                unmatchedEdges.push_back(chords.front());
            }
            continue;
        }
        if (!seam) {
            // A curve between two faces: master numbered its chords as it made them.
            for (topo::Edge* chord : chords) {
                const std::string& theirs = mastersName(*chord);
                if (!theirs.empty() && logicalEdge(theirs) == name) {
                    rename(*chord, theirs);
                } else {
                    unmatchedEdges.push_back(chord);
                }
            }
            continue;
        }
        // A seam: named after master's edge where its first chord lies.
        topo::Edge* first = chords.front();
        for (topo::Edge* chord : chords) {
            if (chord->topoId.tag() == name || chord->topoId.tag() == name + "/chord:0") {
                first = chord;
            }
        }
        const std::string& theirs = mastersName(*first);
        if (theirs.empty()) {
            for (topo::Edge* chord : chords) given.push_back(&chord->topoId);
            continue;
        }
        // Its first chord keeps master's name as it is, so a reference saved to that chord is to
        // it alone, as on master, not to the seam (Ruling 51); the chords after it are
        // `<seam>/chord:<k>`.
        exactEdge.topoId = topo::TopologyID::fromTag(theirs);
        for (topo::Edge* chord : chords) {
            const std::string& tag = chord->topoId.tag();
            rename(*chord, chord != first && tag.size() > name.size()
                               ? theirs + tag.substr(name.size())
                               : theirs);
        }
    }
    std::unordered_set<std::string> exactNames;  // as they are now, a seam renamed
    for (const topo::Edge* e : exactEdges) exactNames.insert(e->topoId.tag());
    for (topo::Edge* line : lines) {
        const std::string& theirs = mastersName(*line);
        if (theirs.empty() || exactNames.count(theirs) != 0) {
            unmatchedEdges.push_back(line);
        } else {
            rename(*line, theirs);
        }
    }

    // What has no place in master's construction keeps its name, renumbered past those taken: the
    // least number not taken. As names are only ever taken, that number never falls, and each
    // prefix's search goes on from where it stopped.
    if (unmatchedFaces.empty() && unmatchedEdges.empty()) return;
    std::unordered_set<std::string> taken(exactNames.begin(), exactNames.end());
    for (const topo::TopologyID* id : given) taken.insert(id->tag());
    std::unordered_map<std::string, int> from;
    const auto renumber = [&taken, &from](topo::TopologyID& id) {
        const std::string tag = id.tag();
        if (taken.count(tag) == 0) {
            taken.insert(tag);
            return;
        }
        const auto prefix = numberedPrefix(tag);
        if (!prefix) return;
        int& n = from[*prefix];
        std::string name = *prefix + std::to_string(n);
        while (taken.count(name) != 0) name = *prefix + std::to_string(++n);
        id = topo::TopologyID::fromTag(name);
        taken.insert(name);
    };
    for (topo::Face* face : unmatchedFaces) renumber(face->topoId);
    for (topo::Edge* edge : unmatchedEdges) renumber(edge->topoId);
}

namespace {

/// A facet's, a chord's or a seam line's numbered name: `<before><number><after>`.
struct NumberedName {
    std::string before;  ///< `<face>/facet:`, `<edge>/chord:`, or `<face>/seam:`
    long long number = 0;
    std::string after;  ///< what copies of it are named for since: `/pattern:2`

    /// What it is one of, however it is written: a copy's facets are `<face>/facet:<k>/pattern:2`
    /// where they are the original's, moved, and `<face>/pattern:2/facet:<k>` cut from the copy.
    std::string group() const {
        const std::size_t part = before.rfind('/');
        return before.substr(0, part) + after + before.substr(part);
    }
};

/// @p tag read as a numbered name: `<face>/facet:<k>` for a facet, `<edge>/chord:<k>` for a chord,
/// `<face>/seam:<k>` for a line inside a face and for a chord of a seam. (A facet of master's round
/// a pole is numbered `<k>.<i>`: k.) Nothing for a name with none.
std::optional<NumberedName> numberedAs(const std::string& tag) {
    const std::size_t chord = tag.rfind("/chord:");
    std::size_t from = std::string::npos;
    // A chord of a seam is numbered with its face's lines.
    for (const char* part : {"/seam:", "/chord:", "/facet:"}) {
        const std::size_t at = tag.rfind(part);
        if (at == std::string::npos) continue;
        from = at + std::char_traits<char>::length(part);
        break;
    }
    if (from == std::string::npos) return std::nullopt;
    NumberedName name;
    std::size_t end = from;
    while (end < tag.size() && std::isdigit(static_cast<unsigned char>(tag[end])) != 0 &&
           end - from < 18) {
        name.number = name.number * 10 + (tag[end++] - '0');
    }
    if (end == from) return std::nullopt;
    name.before = tag.substr(0, from);
    end = tag.find('/', end);
    if (end != std::string::npos && chord != std::string::npos && chord >= end) {
        // The seam's own copies' names, then those of the chord's.
        name.after = tag.substr(end, chord - end);
        end = tag.find('/', chord + 1);
    }
    if (end != std::string::npos) name.after += tag.substr(end);
    // Only a copy's name says nothing of which facet, chord or line it is.
    if (name.after.find("/piece:") != std::string::npos ||
        name.after.find("/facet:") != std::string::npos ||
        name.after.find("/seam:") != std::string::npos) {
        return std::nullopt;
    }
    return name;
}

/// The corners of @p face's outer loop, in order.
std::vector<const topo::Vertex*> cornersOf(const topo::Face& face) {
    std::vector<const topo::Vertex*> corners;
    const topo::HalfEdge* he = face.outerLoop->halfEdge;
    do {
        corners.push_back(he->origin);
        he = he->next;
    } while (he != face.outerLoop->halfEdge);
    return corners;
}

}  // namespace

void nameFacetsAnew(topo::Solid& facets, const std::map<std::string, std::string>& faces,
                    const std::map<std::string, std::string>& edges) {
    // The part of a numbered name that says which: `/facet:3`.
    const auto numberOf = [](const std::string& tag, const char* part) {
        const std::size_t at = tag.find(part);
        if (at == std::string::npos) return std::string();
        const std::size_t end = tag.find('/', at + 1);
        return tag.substr(at, end == std::string::npos ? end : end - at);
    };
    const auto anew = [](topo::TopologyID& id, const std::map<std::string, std::string>& names,
                         const std::string& was, const std::string& numbers) {
        const auto found = names.find(was);
        if (found == names.end()) return false;
        id = topo::TopologyID::fromTag(found->second + numbers);
        return true;
    };
    for (auto& face : facets.faces()) {
        if (!face.alive || !face.topoId.isValid()) continue;
        const std::string tag = face.topoId.tag();
        // A facet that is itself a face of the body (an import's in flat faces) is named as one.
        if (anew(face.topoId, faces, tag, {})) continue;
        anew(face.topoId, faces, logicalFace(tag), numberOf(tag, "/facet:"));
    }
    for (auto& edge : facets.edges()) {
        if (!edge.alive || !edge.topoId.isValid()) continue;
        const std::string tag = edge.topoId.tag();
        if (anew(edge.topoId, edges, tag, {})) continue;
        const std::string chord = numberOf(tag, "/chord:");
        const std::string whole = logicalEdge(tag);
        if (anew(edge.topoId, edges, whole, chord)) continue;
        const std::string line = numberOf(whole, "/seam:");
        if (!line.empty()) anew(edge.topoId, faces, without(whole, "/seam:"), line + chord);
    }
}

void nameAsTheirFeatures(topo::Solid& facets, const topo::Solid& exact,
                         const std::vector<const topo::Solid*>& own) {
    std::unordered_set<std::string> exactNames;
    for (const auto& edge : exact.edges()) {
        if (edge.alive && edge.topoId.isValid()) exactNames.insert(edge.topoId.tag());
    }
    // The exact edge a name says a chord lies on; none for a line inside a face.
    const auto edgeOf = [&exactNames](const std::string& tag) -> std::string {
        if (exactNames.count(tag) != 0) return tag;
        std::string whole = logicalEdge(tag);
        return exactNames.count(whole) != 0 ? whole : std::string();
    };
    // The facets that are faces of @p exact, an import's in flat faces, and the edges between them:
    // numbered since it was read, and no copy knows better.
    const auto isFacet = [](const topo::HalfEdge* h) {
        return h != nullptr && h->face != nullptr &&
               h->face->topoId.tag().find("/facet:") != std::string::npos;
    };
    std::unordered_set<std::string> flat;
    for (const auto& face : exact.faces()) {
        if (face.alive && face.topoId.tag().find("/facet:") != std::string::npos) {
            flat.insert(face.topoId.tag());
        }
    }
    for (const auto& edge : exact.edges()) {
        if (flat.empty() || !edge.alive || edge.halfEdge == nullptr) continue;
        if (isFacet(edge.halfEdge) || isFacet(edge.halfEdge->twin)) flat.insert(edge.topoId.tag());
    }
    // The facets', chords' and lines' names, by what they are numbered in.
    struct Numbered {
        std::vector<topo::Face*> faces;
        std::vector<topo::Edge*> edges;
        long long next = -1;  // past the copies' last; none has it numbered yet
        NumberedName as;      // how the copies write it
    };
    std::map<std::string, Numbered> groups;
    for (auto& face : facets.faces()) {
        if (!face.alive || face.outerLoop == nullptr) continue;
        if (flat.count(face.topoId.tag()) != 0) continue;
        if (const auto of = numberedAs(face.topoId.tag())) {
            groups[of->group()].faces.push_back(&face);
        }
    }
    for (auto& edge : facets.edges()) {
        if (!edge.alive || edge.halfEdge == nullptr || edge.halfEdge->twin == nullptr) continue;
        if (flat.count(edge.topoId.tag()) != 0) continue;
        if (const auto of = numberedAs(edge.topoId.tag())) {
            groups[of->group()].edges.push_back(&edge);
        }
    }
    std::unordered_map<topo::TopologyID*, std::string> named;
    std::unordered_set<std::string> taken;
    const auto take = [&](topo::TopologyID& id, const std::string& name) {
        if (named.count(&id) != 0 || !taken.insert(name).second) return;
        named.emplace(&id, name);
    };
    for (const topo::Solid* copy : own) {
        if (copy == nullptr) continue;
        // The copy's own, of the groups the facets have, each by its corners' points.
        struct Named {
            std::string group;
            std::vector<const topo::Vertex*> corners;
            const std::string* name;
        };
        std::vector<Named> theirs;
        std::set<std::string> shared;
        const auto add = [&](const std::string& tag, std::vector<const topo::Vertex*> corners) {
            const auto of = numberedAs(tag);
            if (!of) return;
            const auto group = groups.find(of->group());
            if (group == groups.end()) return;
            if (group->second.next < 0) group->second.as = *of;
            group->second.next = std::max(group->second.next, of->number + 1);
            shared.insert(group->first);
            theirs.push_back({group->first, std::move(corners), &tag});
        };
        for (const auto& face : copy->faces()) {
            if (!face.alive || face.outerLoop == nullptr || !face.innerLoops.empty()) continue;
            add(face.topoId.tag(), cornersOf(face));
        }
        for (const auto& edge : copy->edges()) {
            if (!edge.alive || edge.halfEdge == nullptr || edge.halfEdge->twin == nullptr) continue;
            add(edge.topoId.tag(), {edge.halfEdge->origin, edge.halfEdge->twin->origin});
        }
        if (theirs.empty()) continue;
        std::vector<math::Vec3> points;
        double reach = 0.0;
        math::BoundingBox box;
        for (const auto& v : copy->vertices()) {
            if (!v.alive) continue;
            points.push_back(v.point);
            reach = std::max(reach, v.point.length());
            box.expand(v.point);
        }
        const double within = 1e-9 * std::max(reach, 1e-300);
        const PointIndex index(points, within);
        // An import's own copy is cut along its splines' parameters, a little off where its exact
        // form is cut (2.5e-6 of a cylinder's radius): a corner that near one of the copy's is it,
        // while the facet is a thousand times larger.
        const double loosely = box.isValid() ? 1e-5 * (box.max() - box.min()).length() : 0.0;
        const PointIndex nearby(points, std::max(loosely, within));
        constexpr double kOfTheFacet = 1e-3;
        using Corners = std::pair<std::string, std::vector<std::size_t>>;
        const auto placed = [&](const std::string& group,
                                const std::vector<const topo::Vertex*>& corners) {
            std::optional<Corners> out(std::in_place, group, std::vector<std::size_t>());
            const std::size_t n = corners.size();
            for (std::size_t k = 0; k < n; ++k) {
                const math::Vec3& p = corners[k]->point;
                if (const auto found = index.find(p)) {
                    out->second.push_back(*found);
                    continue;
                }
                const math::Vec3 before = p - corners[(k + n - 1) % n]->point;
                const math::Vec3 after = corners[(k + 1) % n]->point - p;
                const auto near = nearby.find(p);
                if (near && (points[*near] - p).length() <=
                                kOfTheFacet * std::min(before.length(), after.length())) {
                    out->second.push_back(*near);
                    continue;
                }
                // One on a side of a facet, that the facet beside it has since, is no corner of it.
                if (n < 4 || !(before.dot(after) > 0.0) ||
                    before.cross(after).length() > within * (before + after).length()) {
                    return std::optional<Corners>();
                }
            }
            std::sort(out->second.begin(), out->second.end());
            return out;
        };
        std::map<Corners, const std::string*> at;
        for (const Named& one : theirs) {
            if (auto corners = placed(one.group, one.corners)) {
                at.emplace(std::move(*corners), one.name);
            }
        }
        for (const std::string& name : shared) {
            const Numbered& group = groups.at(name);
            for (topo::Face* face : group.faces) {
                if (!face->innerLoops.empty()) continue;
                const auto corners = placed(name, cornersOf(*face));
                const auto found = corners ? at.find(*corners) : at.end();
                if (found != at.end()) take(face->topoId, *found->second);
            }
            for (topo::Edge* edge : group.edges) {
                const auto corners =
                    placed(name, {edge->halfEdge->origin, edge->halfEdge->twin->origin});
                const auto found = corners ? at.find(*corners) : at.end();
                if (found == at.end()) continue;
                if (edgeOf(*found->second) == edgeOf(edge->topoId.tag())) {
                    take(edge->topoId, *found->second);
                }
            }
        }
    }
    // The rest, on from the copies' last; but a chord of a seam of the exact solid's is named for
    // the seam, whatever its number.
    for (auto& [name, group] : groups) {
        if (group.next < 0) continue;
        const auto rest = [&, &as = group.as, &next = group.next](topo::TopologyID& id) {
            if (named.count(&id) != 0) return;
            const auto another = [&] { return as.before + std::to_string(next++) + as.after; };
            std::string numbered = another();
            while (exactNames.count(numbered) != 0) numbered = another();
            named.emplace(&id, std::move(numbered));
        };
        for (topo::Face* face : group.faces) rest(face->topoId);
        for (topo::Edge* edge : group.edges) {
            const auto whole = numberedAs(edgeOf(edge->topoId.tag()));
            if (!whole || whole->group() != name) rest(edge->topoId);
        }
    }
    for (const auto& [id, name] : named) *id = topo::TopologyID::fromTag(name);
}

namespace {

/// Master's own construction of a body (Ruling 44), its vertices found by place and its edges
/// by the vertices they join: what an exact edge's chords are found along.
class OwnIndex {
public:
    OwnIndex(const OwnIndex&) = delete;  // its finder reads its points where they are
    OwnIndex& operator=(const OwnIndex&) = delete;
    explicit OwnIndex(topo::Solid& own) {
        double size = 0.0;
        for (auto& v : own.vertices()) {
            if (!v.alive) continue;
            index_.emplace(&v, vertices_.size());
            vertices_.push_back(&v);
            points_.push_back(v.point);
            size = std::max(size, v.point.length());
        }
        if (!points_.empty()) {
            math::Vec3 lo = points_.front();
            math::Vec3 hi = points_.front();
            for (const math::Vec3& p : points_) {
                lo = math::Vec3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
                hi = math::Vec3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
            }
            size = std::max(size, (hi - lo).length());
        }
        size_ = std::max(size, 1e-300);
        const double within = 1e-9 * size_;
        finder_ = std::make_unique<PointIndex>(points_, within);
        placeVertices(within);
        around_.resize(vertices_.size());
        for (auto& e : own.edges()) {
            if (!e.alive || e.halfEdge == nullptr || e.halfEdge->twin == nullptr) continue;
            const auto a = index_.find(e.halfEdge->origin);
            const auto b = index_.find(e.halfEdge->twin->origin);
            if (a == index_.end() || b == index_.end()) continue;
            const std::size_t pa = place_[a->second];
            const std::size_t pb = place_[b->second];
            around_[pa].push_back({&e, pb});
            around_[pb].push_back({&e, pa});
        }
    }

    /// The place of master's construction's vertices at @p p; none where it has none there.
    std::optional<std::size_t> at(const math::Vec3& p) const {
        const std::optional<std::size_t> found = finder_->find(p);
        if (!found.has_value()) return std::nullopt;
        return place_[found.value()];
    }

    /// The edge joining vertices @p a and @p b; null where none does.
    topo::Edge* between(std::size_t a, std::size_t b) const {
        for (const Step& s : around_[a]) {
            if (s.to == b) return s.edge;
        }
        return nullptr;
    }

    /// The chords of @p exact's edge @p edge in master's construction, from the edge's half-edge's
    /// origin to its end, as the bridge cut them (from that origin: Faceting's chords): each step
    /// the edge on to the next vertex along the edge's curve. Empty where its ends are not
    /// vertices of the construction, or the curve is left before its end.
    std::vector<topo::Edge*> chordsAlong(const topo::Edge& edge) const {
        std::vector<topo::Edge*> chords;
        const topo::HalfEdge* he = edge.halfEdge;
        if (he == nullptr || he->twin == nullptr || he->origin == nullptr ||
            he->twin->origin == nullptr) {
            return chords;
        }
        const std::optional<std::size_t> start = at(he->origin->point);
        const std::optional<std::size_t> end = at(he->twin->origin->point);
        if (!start.has_value() || !end.has_value()) return chords;
        if (!edge.exactCurve) {
            if (topo::Edge* only = between(start.value(), end.value())) chords.push_back(only);
            return chords;
        }
        const geo::Curve3& curve = *edge.exactCurve;
        const double from = edge.curveStart;
        const double span = edge.curveEnd - edge.curveStart;
        if (!(std::abs(span) > 0.0)) return chords;
        const geo::Interval range = curve.range();
        const double period = curve.periodic() ? range.max - range.min : 0.0;
        const double lo = std::min(edge.curveStart, edge.curveEnd);
        const double hi = std::max(edge.curveStart, edge.curveEnd);
        const double within = 1e-8 * size_;
        // How far along the edge the vertex @p v is, 0 at its origin and 1 at its end; none for
        // a vertex off its curve.
        const auto along = [&](std::size_t v) -> std::optional<double> {
            const math::Vec3& p = points_[v];
            double t = curve.closestParameter(p);
            if ((curve.evaluate(t) - p).length() > within) return std::nullopt;
            if (period > 0.0) {
                const double slack = 1e-9 * period;
                while (t < lo - slack) t += period;
                while (t > hi + slack) t -= period;
            }
            return (t - from) / span;
        };
        std::size_t current = start.value();
        double reached = 0.0;
        const std::size_t most = edgesCount();
        while (chords.size() <= most) {
            topo::Edge* best = nullptr;
            std::size_t next = 0;
            double nearest = std::numeric_limits<double>::infinity();
            for (const Step& s : around_[current]) {
                if (!chords.empty() && s.edge == chords.back()) continue;
                double f = 0.0;
                if (s.to == end.value() && (start.value() != end.value() || !chords.empty())) {
                    f = 1.0;  // its end (a closed edge's after a step)
                } else {
                    const std::optional<double> found = along(s.to);
                    if (!found.has_value()) continue;
                    f = found.value();
                    if (s.to == start.value()) continue;  // a closed edge's origin: its end
                }
                if (f > reached + 1e-12 && f < nearest) {
                    nearest = f;
                    best = s.edge;
                    next = s.to;
                }
            }
            if (best == nullptr) return {};
            chords.push_back(best);
            if (next == end.value() && nearest >= 1.0) return chords;
            current = next;
            reached = nearest;
        }
        return {};
    }

private:
    struct Step {
        topo::Edge* edge = nullptr;
        std::size_t to = 0;
    };

    /// Vertices at one place are one point (a revolve's axis point where two cones meet is a
    /// vertex of each, or two a rounding apart): each vertex's place is that of the first vertex
    /// before it in the construction's order within @p within of it, or its own. Found through a
    /// grid of cells @p within * 64 wide, searching each vertex's cell and its neighbours, so
    /// the order is the vertices', not the grid's.
    void placeVertices(double within) {
        using Key = std::tuple<std::int64_t, std::int64_t, std::int64_t>;
        struct KeyHash {
            std::size_t operator()(const Key& k) const {
                const auto h = [](std::int64_t v) { return std::hash<std::int64_t>{}(v); };
                return h(std::get<0>(k)) * 73856093u ^ h(std::get<1>(k)) * 19349663u ^
                       h(std::get<2>(k)) * 83492791u;
            }
        };
        const double cell = std::max(within, 1e-300) * 64.0;
        const double reach = 1e18 * cell;
        std::unordered_map<Key, std::vector<std::size_t>, KeyHash> grid;
        place_.resize(points_.size());
        for (std::size_t i = 0; i < points_.size(); ++i) {
            place_[i] = i;
            const math::Vec3& p = points_[i];
            if (!(std::abs(p.x) < reach && std::abs(p.y) < reach && std::abs(p.z) < reach)) {
                continue;  // not finite, or beyond the cells' reach: a place of its own
            }
            const Key key{static_cast<std::int64_t>(std::floor(p.x / cell)),
                          static_cast<std::int64_t>(std::floor(p.y / cell)),
                          static_cast<std::int64_t>(std::floor(p.z / cell))};
            std::size_t first = i;
            for (std::int64_t dx = -1; dx <= 1; ++dx) {
                for (std::int64_t dy = -1; dy <= 1; ++dy) {
                    for (std::int64_t dz = -1; dz <= 1; ++dz) {
                        const auto found = grid.find(Key{
                            std::get<0>(key) + dx, std::get<1>(key) + dy, std::get<2>(key) + dz});
                        if (found == grid.end()) continue;
                        for (const std::size_t j : found->second) {
                            if (j < first && (points_[j] - p).length() <= within) first = j;
                        }
                    }
                }
            }
            if (first != i) place_[i] = place_[first];
            grid[key].push_back(i);
        }
    }
    std::size_t edgesCount() const {
        std::size_t n = 0;
        for (const auto& steps : around_) n += steps.size();
        return n / 2;
    }
    std::vector<topo::Vertex*> vertices_;
    std::vector<math::Vec3> points_;
    std::unordered_map<const topo::Vertex*, std::size_t> index_;
    /// Each vertex's place: that of the first vertex before it within the tolerance, or its own
    /// (placeVertices).
    std::vector<std::size_t> place_;
    std::unique_ptr<PointIndex> finder_;  ///< made in the constructor, always
    std::vector<std::vector<Step>> around_;
    double size_ = 1.0;
};

/// Whether @p edge parts two facets of one logical face: a seam of it.
bool isSeam(const topo::Edge& edge) {
    const topo::HalfEdge* he = edge.halfEdge;
    return he != nullptr && he->twin != nullptr && he->face != nullptr &&
           he->twin->face != nullptr &&
           logicalFace(he->face->topoId.tag()) == logicalFace(he->twin->face->topoId.tag());
}

/// Renames each edge of @p own whose name an exact edge has, or whose curve's name it takes
/// (`<name>/chord:<k>`), but which is not that edge's (@p chords): a grid line inside a face
/// named as an exact seam is numbered past every name taken, so none masquerades as one (Ruling
/// 18).
void keepExactNamesTheirs(topo::Solid& own, const std::unordered_set<std::string>& exactNames,
                          const std::unordered_set<const topo::Edge*>& chords) {
    std::vector<topo::Edge*> clashing;
    std::unordered_set<std::string> taken(exactNames.begin(), exactNames.end());
    for (auto& e : own.edges()) {
        if (!e.alive || !e.topoId.isValid()) continue;
        taken.insert(e.topoId.tag());
        if (chords.count(&e) != 0) continue;
        const std::string& tag = e.topoId.tag();
        if (exactNames.count(tag) != 0 ||
            (tag.find("/chord:") != std::string::npos && exactNames.count(logicalEdge(tag)) != 0)) {
            clashing.push_back(&e);
        }
    }
    std::unordered_map<std::string, int> from;
    for (topo::Edge* e : clashing) {
        const std::optional<std::string> prefix = numberedPrefix(e->topoId.tag());
        const std::string stem = prefix.has_value() ? prefix.value() : e->topoId.tag() + "/line:";
        int& n = from[stem];
        std::string name = stem + std::to_string(n);
        while (taken.count(name) != 0) name = stem + std::to_string(++n);
        e->topoId = topo::TopologyID::fromTag(name);
        taken.insert(name);
    }
}

}  // namespace

void nameAsMastersNamed(topo::Solid& own, topo::Solid& exact) {
    const OwnIndex index(own);
    std::unordered_set<const topo::Edge*> chords;
    for (auto& e : exact.edges()) {
        if (!e.alive || !e.topoId.isValid()) continue;
        if (isSeam(e)) {
            // A seam: named after master's edge where its first chord lies. That chord keeps
            // master's name as it is, so a reference saved to it is to it alone, as on master, not
            // to the seam (Ruling 51); the chords after it are `<seam>/chord:<k>`.
            const std::vector<topo::Edge*> along = index.chordsAlong(e);
            if (along.empty() || !along.front()->topoId.isValid()) continue;
            const std::string theirs = along.front()->topoId.tag();
            e.topoId = topo::TopologyID::fromTag(theirs);
            for (std::size_t k = 0; k < along.size(); ++k) {
                chords.insert(along[k]);
                if (k > 0) {
                    along[k]->topoId =
                        topo::TopologyID::fromTag(theirs + "/chord:" + std::to_string(k));
                }
            }
            continue;
        }
        // An edge of one chord between two faces: where master numbered several between the same
        // faces (a half disc's lines along the offset), it takes its chord's number.
        const topo::HalfEdge* he = e.halfEdge;
        if (he == nullptr || he->twin == nullptr) continue;
        const std::optional<std::size_t> a = index.at(he->origin->point);
        const std::optional<std::size_t> b = index.at(he->twin->origin->point);
        if (!a.has_value() || !b.has_value() || a.value() == b.value()) continue;
        topo::Edge* only = index.between(a.value(), b.value());
        if (only == nullptr || !only->topoId.isValid()) continue;
        if (logicalEdge(only->topoId.tag()) == logicalEdge(e.topoId.tag())) {
            e.topoId = only->topoId;
            chords.insert(only);
        }
    }
    std::unordered_set<std::string> exactNames;
    for (const auto& e : exact.edges()) {
        if (e.alive && e.topoId.isValid() && isSeam(e)) exactNames.insert(e.topoId.tag());
    }
    keepExactNamesTheirs(own, exactNames, chords);
}

std::map<std::string, std::string> nameSeamsAs(topo::Solid& facets, topo::Solid& exact,
                                               const topo::Solid& named) {
    if (exact.edges().size() != named.edges().size()) return {};
    std::map<std::string, std::string> given;  // what each is named now, and shall be
    std::set<std::string> taken;
    auto other = named.edges().begin();
    for (auto& edge : exact.edges()) {
        const topo::TopologyID& name = (other++)->topoId;
        if (edge.topoId == name || !edge.topoId.isValid() || !name.isValid()) continue;
        given.emplace(edge.topoId.tag(), name.tag());
        taken.insert(name.tag());
        edge.topoId = name;
    }
    if (given.empty()) return given;
    // The names left free, for the lines of the facets whose own are taken.
    std::vector<std::string> left;
    for (const auto& [from, to] : given) {
        if (taken.count(from) == 0) left.push_back(from);
    }
    auto next = left.begin();
    for (const std::string& name : taken) {
        if (given.count(name) == 0 && next != left.end()) given.emplace(name, *next++);
    }
    for (auto& edge : facets.edges()) {
        if (!edge.topoId.isValid()) continue;
        const std::string& tag = edge.topoId.tag();
        const std::size_t chord = tag.rfind("/chord:");
        const auto found = given.find(tag.substr(0, chord));
        if (found == given.end()) continue;
        edge.topoId = topo::TopologyID::fromTag(
            chord == std::string::npos ? found->second : found->second + tag.substr(chord));
    }
    return given;
}

void nameChordsAsTheBridge(topo::Solid& own, const topo::Solid& exact) {
    const OwnIndex index(own);
    std::unordered_set<const topo::Edge*> chords;
    std::unordered_set<std::string> exactNames;
    for (const auto& e : exact.edges()) {
        if (!e.alive || !e.topoId.isValid()) continue;
        exactNames.insert(e.topoId.tag());
        const std::vector<topo::Edge*> along = index.chordsAlong(e);
        const std::string& name = e.topoId.tag();
        for (std::size_t k = 0; k < along.size(); ++k) {
            chords.insert(along[k]);
            along[k]->topoId = topo::TopologyID::fromTag(
                along.size() > 1 ? name + "/chord:" + std::to_string(k) : name);
        }
    }
    // A line between a face's facets k and k + 1 is its seam k.
    const auto facetOf = [](const std::string& tag) -> std::optional<std::pair<std::string, int>> {
        const std::size_t at = tag.rfind("/facet:");
        if (at == std::string::npos) return std::nullopt;
        const std::string number = tag.substr(at + 7);
        if (number.empty() || !std::all_of(number.begin(), number.end(),
                                           [](unsigned char c) { return std::isdigit(c) != 0; })) {
            return std::nullopt;
        }
        return std::make_pair(tag.substr(0, at), std::stoi(number));
    };
    for (auto& e : own.edges()) {
        if (!e.alive || chords.count(&e) != 0 || !isSeam(e)) continue;
        const std::optional<std::pair<std::string, int>> a =
            facetOf(e.halfEdge->face->topoId.tag());
        const std::optional<std::pair<std::string, int>> b =
            facetOf(e.halfEdge->twin->face->topoId.tag());
        if (!a.has_value() || !b.has_value() || a.value().first != b.value().first ||
            std::abs(a.value().second - b.value().second) != 1) {
            continue;
        }
        e.topoId =
            topo::TopologyID::fromTag(a.value().first + "/seam:" +
                                      std::to_string(std::min(a.value().second, b.value().second)));
    }
    keepExactNamesTheirs(own, exactNames, chords);
}

void nameEdges(topo::Solid& solid, NamingScheme naming) {
    if (naming == NamingScheme::Stable) {
        nameEdgesLogically(solid);
    } else if (naming == NamingScheme::FromGeometry) {
        nameEdgesByFaces(solid);
    }
}

void nameFacetsLogically(topo::Solid& solid) {
    std::map<const void*, std::vector<topo::Face*>> bySurface;
    for (auto& face : solid.faces()) {
        if (face.analyticSurface && face.topoId.isValid()) {
            bySurface[face.analyticSurface.get()].push_back(&face);
        }
    }
    for (auto& [surface, facets] : bySurface) {
        if (facets.size() < 2) continue;
        // What their names share, less the trailing digits and underscores
        // that tell them apart.
        std::string shared = facets.front()->topoId.tag();
        for (const topo::Face* f : facets) {
            const std::string& tag = f->topoId.tag();
            size_t n = 0;
            while (n < shared.size() && n < tag.size() && shared[n] == tag[n]) ++n;
            shared.resize(n);
        }
        while (!shared.empty() &&
               (std::isdigit(static_cast<unsigned char>(shared.back())) || shared.back() == '_')) {
            shared.pop_back();
        }
        if (shared.empty() || shared.back() == '/') shared += "surface";
        for (size_t k = 0; k < facets.size(); ++k) {
            facets[k]->topoId = topo::TopologyID::fromTag(shared + "/facet:" + std::to_string(k));
        }
    }
}

void keepEdgeNames(topo::Solid& result, const topo::Solid& input) {
    // The input's edges, by the faces they part: kept only where one edge
    // parts them.
    std::map<std::pair<std::string, std::string>, std::string> before;
    std::map<std::pair<std::string, std::string>, int> countBefore;
    for (const auto& edge : input.edges()) {
        const auto pair = facePair(edge);
        if (pair.first.empty() || !edge.topoId.isValid()) continue;
        before[pair] = edge.topoId.tag();
        ++countBefore[pair];
    }
    std::map<std::pair<std::string, std::string>, int> countAfter;
    for (const auto& edge : result.edges()) {
        const auto pair = facePair(edge);
        if (!pair.first.empty()) ++countAfter[pair];
    }
    nameEdgesLogically(result);
    for (auto& edge : result.edges()) {
        const auto pair = facePair(edge);
        if (pair.first.empty() || countAfter[pair] != 1 || countBefore[pair] != 1) continue;
        edge.topoId = topo::TopologyID::fromTag(before[pair]);
    }
}

void nameBlendFaces(topo::Solid& solid, const std::string& prefix) {
    // In storage order, which the operation's input fixes.
    std::map<std::string, std::vector<topo::Face*>> byCurve;
    for (auto& face : solid.faces()) {
        const std::string& tag = face.topoId.tag();
        if (!face.topoId.isValid() || tag.compare(0, prefix.size(), prefix) != 0) continue;
        const size_t colon = tag.rfind(':');
        if (colon == std::string::npos || colon <= prefix.size()) continue;
        byCurve[logicalEdge(tag.substr(prefix.size(), colon - prefix.size()))].push_back(&face);
    }
    for (auto& [curve, faces] : byCurve) {
        const std::string name = prefix + curve;
        for (size_t k = 0; k < faces.size(); ++k) {
            faces[k]->topoId = topo::TopologyID::fromTag(
                faces.size() == 1 ? name : name + "/facet:" + std::to_string(k));
        }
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

void nameFacePieces(topo::Solid& solid) {
    std::map<std::string, int> count;
    for (const auto& face : solid.faces()) {
        if (face.topoId.isValid()) ++count[face.topoId.tag()];
    }
    std::map<std::string, int> next;
    for (auto& face : solid.faces()) {
        if (!face.topoId.isValid() || count[face.topoId.tag()] < 2) continue;
        const int k = next[face.topoId.tag()]++;
        face.topoId = face.topoId.child("piece", k);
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
