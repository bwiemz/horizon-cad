#include "horizon/modeling/EdgeWay.h"

#include <algorithm>
#include <utility>

#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model {

namespace {

using FacesMet = std::vector<const topo::Face*>;

/// The faces round the corner that @p along starts at, but for the two beside it.
FacesMet metAtStartOf(const topo::HalfEdge& along) {
    FacesMet met;
    const topo::Face* left = along.face;
    const topo::Face* right = along.twin->face;
    for (const topo::HalfEdge* h = along.twin->next; h != nullptr && h != &along;
         h = h->twin != nullptr ? h->twin->next : nullptr) {
        const topo::Face* face = h->face;
        if (face == nullptr || face == left || face == right) continue;
        if (std::find(met.begin(), met.end(), face) == met.end()) met.push_back(face);
    }
    return met;
}

std::vector<std::string> namesOfFaces(const FacesMet& faces) {
    std::vector<std::string> names;
    for (const topo::Face* face : faces) {
        if (face->topoId.isValid()) names.push_back(logicalFace(face->topoId.tag()));
    }
    std::sort(names.begin(), names.end());
    names.erase(std::unique(names.begin(), names.end()), names.end());
    return names;
}

/// What a name of a face is for now.
class MeantFaces {
public:
    MeantFaces(const std::vector<const topo::Solid*>& bodies, const std::string& name)
        : m_found(name.empty() ? FacesMet{} : findFaces(bodies, name)),
          m_whole(wholeFaceName(logicalFace(name))) {}

    bool isAmong(const FacesMet& faces) const {
        return std::any_of(faces.begin(), faces.end(), [this](const topo::Face* face) {
            return std::find(m_found.begin(), m_found.end(), face) != m_found.end();
        });
    }
    /// Whether another piece is of the face it is for a piece of.
    bool hasPieceAmong(const FacesMet& faces) const {
        return !m_whole.empty() &&
               std::any_of(faces.begin(), faces.end(), [this](const topo::Face* face) {
                   return wholeFaceName(logicalFace(face->topoId.tag())) == m_whole;
               });
    }

private:
    FacesMet m_found;
    std::string m_whole;
};

/// Which of @p here and @p there has what one of @p names is for: true for the one, false for the
/// other, and nullopt for neither or both.
std::optional<bool> whichHas(const std::vector<const topo::Solid*>& bodies,
                             const std::vector<std::string>& names, const FacesMet& here,
                             const FacesMet& there) {
    std::vector<MeantFaces> meant;
    meant.reserve(names.size());
    for (const std::string& name : names) meant.emplace_back(bodies, name);
    for (const auto isThere : {&MeantFaces::isAmong, &MeantFaces::hasPieceAmong}) {
        const auto has = [&](const FacesMet& faces) {
            return std::any_of(meant.begin(), meant.end(),
                               [&](const MeantFaces& each) { return (each.*isThere)(faces); });
        };
        const bool isHere = has(here);
        if (isHere != has(there)) return isHere;
    }
    return std::nullopt;
}

bool hasFaces(const topo::Edge& edge) {
    const topo::HalfEdge* along = edge.halfEdge;
    return along != nullptr && along->twin != nullptr && along->face != nullptr &&
           along->twin->face != nullptr;
}

}  // namespace

EdgeWay edgeWayOf(const topo::Edge& edge) {
    if (!hasFaces(edge)) return {};
    const topo::HalfEdge& along = *edge.halfEdge;
    EdgeWay way;
    way.atStart = namesOfFaces(metAtStartOf(along));
    way.atEnd = namesOfFaces(metAtStartOf(*along.twin));
    way.left = logicalFace(along.face->topoId.tag());
    return way;
}

std::optional<bool> runsThatWay(const std::vector<const topo::Solid*>& bodies,
                                const topo::Edge& edge, const EdgeWay& way) {
    if (!hasFaces(edge)) return std::nullopt;
    const topo::HalfEdge& along = *edge.halfEdge;
    const FacesMet atStart = metAtStartOf(along);
    const FacesMet atEnd = metAtStartOf(*along.twin);
    const std::optional<bool> byStart = whichHas(bodies, way.atStart, atStart, atEnd);
    const std::optional<bool> byEnd = whichHas(bodies, way.atEnd, atEnd, atStart);
    if (byStart && byEnd && *byStart == *byEnd) return byStart;
    if (byStart.has_value() != byEnd.has_value()) return byStart ? byStart : byEnd;
    return whichHas(bodies, {way.left}, {along.face}, {along.twin->face});
}

}  // namespace hz::model
