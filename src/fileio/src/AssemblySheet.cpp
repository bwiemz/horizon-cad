#include "horizon/fileio/AssemblySheet.h"

#include <optional>
#include <utility>

#include "horizon/modeling/FlatFaces.h"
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

std::vector<std::shared_ptr<const topo::Solid>> AssemblySheet::bodies(
    std::vector<std::string>* missing) const {
    std::vector<std::shared_ptr<const topo::Solid>> parts;
    parts.reserve(m_parts.size());
    for (const Part& part : m_parts) {
        const std::shared_ptr<const topo::Solid> given = part.exact ? part.exact : part.faceted;
        if (model::exact::hasExactForm(*given)) {
            parts.push_back(given);
            continue;
        }
        std::string why;
        parts.push_back(model::exact::flatFaced(*given, &why));
        if (!parts.back() && missing != nullptr) missing->push_back(part.name + ": " + why);
    }
    std::vector<std::shared_ptr<const topo::Solid>> bodies;
    bodies.reserve(m_placed.size());
    for (const Placed& placed : m_placed) {
        if (!parts[placed.part]) continue;
        auto body = std::make_shared<topo::Solid>();
        doc::AssemblyDocument::appendNamed(*body, *parts[placed.part], placed.at, placed.prefix);
        bodies.push_back(std::move(body));
    }
    return bodies;
}

DrawingDocumentIO::FormerLineReader AssemblySheet::formerLines() const {
    std::vector<DrawingDocumentIO::FormerLineReader> parts;
    parts.reserve(m_parts.size());
    for (const Part& part : m_parts) {
        parts.push_back(DrawingDocumentIO::formerLinesOf(part.exact.get(), part.faceted.get()));
    }
    return [this, parts = std::move(parts)](
               const std::string& edge) -> std::optional<DrawingDocumentIO::FormerLine> {
        // The component it names, the innermost.
        const Placed* of = nullptr;
        for (const Placed& placed : m_placed) {
            if (edge.compare(0, placed.prefix.size(), placed.prefix) != 0) continue;
            if (of == nullptr || placed.prefix.size() > of->prefix.size()) of = &placed;
        }
        if (of == nullptr) return std::nullopt;
        auto line = parts[of->part](edge.substr(of->prefix.size()));
        if (line) {
            line->from = of->at.transformPoint(line->from);
            line->middle = of->at.transformPoint(line->middle);
            line->to = of->at.transformPoint(line->to);
        }
        return line;
    };
}

}  // namespace hz::io
