#include "horizon/fileio/AssemblySheet.h"

#include <utility>

#include "horizon/modeling/Pattern.h"

namespace hz::io {

std::size_t AssemblySheet::partOf(const topo::Solid& solid, const doc::Document* document) {
    const auto [known, added] = m_known.emplace(&solid, m_parts.size());
    if (added) {
        m_parts.push_back(document != nullptr
                              ? document->sharedSolid()
                              : model::Pattern::transformed(solid, math::Mat4::identity()));
    }
    return known->second;
}

void AssemblySheet::place(const doc::ComponentInstance& component, const doc::Document& part) {
    if (part.solid() == nullptr) return;
    const math::Mat4 at = component.mirrored
                              ? component.transform * doc::ComponentInstance::ownMirror()
                              : component.transform;
    m_placed.push_back(
        {partOf(*part.solid(), &part), at, doc::AssemblyDocument::namePrefix(component.id)});
}

bool AssemblySheet::placeSubassembly(const doc::ComponentInstance& component) {
    const std::vector<doc::ComponentInstance::Placed> parts = component.parts();
    for (const auto& part : parts) {
        const bool known = part.document != nullptr && part.document->solid() != nullptr;
        const std::size_t at =
            known ? partOf(*part.document->solid(), part.document) : partOf(*part.solid, nullptr);
        m_placed.push_back({at, component.transform * part.at,
                            doc::AssemblyDocument::namePrefix(component.id) + part.within});
    }
    return !parts.empty();
}

std::vector<std::shared_ptr<const topo::Solid>> AssemblySheet::bodies() const {
    std::vector<std::shared_ptr<const topo::Solid>> bodies;
    bodies.reserve(m_placed.size());
    for (const Placed& placed : m_placed) {
        auto body = std::make_shared<topo::Solid>();
        doc::AssemblyDocument::appendNamed(*body, *m_parts[placed.part], placed.at, placed.prefix);
        bodies.push_back(std::move(body));
    }
    return bodies;
}

}  // namespace hz::io
