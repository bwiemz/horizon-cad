#include "horizon/fileio/AssemblySheet.h"

#include <algorithm>
#include <utility>

#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/modeling/Pattern.h"

namespace hz::io {

std::size_t AssemblySheet::partOf(const topo::Solid& faceted, const topo::Solid* exact,
                                  const std::string& name) {
    const auto [known, added] = m_known.emplace(&faceted, m_parts.size());
    if (added) {
        Part part;
        part.name = name;
        part.faceted = model::Pattern::transformed(faceted, math::Mat4::identity());
        if (exact != nullptr) {
            part.exact = model::Pattern::transformed(*exact, math::Mat4::identity());
        }
        m_parts.push_back(std::move(part));
    }
    return known->second;
}

void AssemblySheet::place(const doc::ComponentInstance& component, const doc::Document& part) {
    if (part.solid() == nullptr) return;
    const math::Mat4 at = component.mirrored
                              ? component.transform * doc::ComponentInstance::ownMirror()
                              : component.transform;
    m_placed.push_back({partOf(*part.solid(), part.exactSolid(), component.name), at,
                        doc::AssemblyDocument::namePrefix(component.id)});
}

bool AssemblySheet::placeSubassembly(const doc::ComponentInstance& component) {
    const std::vector<doc::ComponentInstance::Placed> parts = component.parts();
    for (const auto& part : parts) {
        const bool known = part.document != nullptr && part.document->solid() != nullptr;
        const std::size_t at =
            known ? partOf(*part.document->solid(), part.document->exactSolid(), component.name)
                  : partOf(*part.solid, nullptr, component.name);
        m_placed.push_back({at, component.transform * part.at,
                            doc::AssemblyDocument::namePrefix(component.id) + part.within});
    }
    return !parts.empty();
}

bool AssemblySheet::exact() const {
    return std::any_of(m_parts.begin(), m_parts.end(),
                       [](const Part& part) { return part.exact != nullptr; });
}

std::unique_ptr<topo::Solid> AssemblySheet::gather(
    const std::vector<std::shared_ptr<const topo::Solid>>& parts) const {
    if (m_placed.empty()) return nullptr;
    auto gathered = std::make_unique<topo::Solid>();
    for (const Placed& placed : m_placed) {
        doc::AssemblyDocument::appendNamed(*gathered, *parts[placed.part], placed.at,
                                           placed.prefix);
    }
    return gathered;
}

std::unique_ptr<topo::Solid> AssemblySheet::faceted() const {
    std::vector<std::shared_ptr<const topo::Solid>> parts;
    parts.reserve(m_parts.size());
    for (const Part& part : m_parts) parts.push_back(part.faceted);
    return gather(parts);
}

std::unique_ptr<topo::Solid> AssemblySheet::cutFor(double scale,
                                                   std::vector<std::string>* coarse) const {
    std::vector<std::shared_ptr<const topo::Solid>> parts;
    parts.reserve(m_parts.size());
    for (const Part& part : m_parts) {
        std::shared_ptr<const topo::Solid> cut = part.faceted;
        if (part.exact != nullptr) {
            std::string why;
            if (auto fine = DrawingDocumentIO::cutForSheet(*part.exact, scale, &why)) {
                cut = std::move(fine);
            } else if (coarse != nullptr) {
                coarse->push_back(part.name + ": " + why);
            }
        }
        parts.push_back(std::move(cut));
    }
    return gather(parts);
}

}  // namespace hz::io
