#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/math/Mat4.h"
#include "horizon/topology/Solid.h"

namespace hz::io {

/// What an assembly's sheet is drawn from (stage 5): each part its components place, once, however
/// many place it; and where each goes. Copies: a part's tab may be edited, or closed, meanwhile.
class AssemblySheet {
public:
    /// Component @p component of the assembly drawn places @p part, at its transform and through
    /// its mirror if it has one. @p part is to last as long as others are placed: two components
    /// place one part where it is the same document.
    void place(const doc::ComponentInstance& component, const doc::Document& part);
    /// @p component, a Resolved subassembly, places each of its parts, at every depth, where that
    /// goes (ComponentInstance::parts). Whether it has any. It, too, is to last meanwhile.
    bool placeSubassembly(const doc::ComponentInstance& component);

    bool empty() const { return m_placed.empty(); }

    /// Each component's parts where they go, each a solid of its own, named as
    /// AssemblyDocument::drawingSolid names them: a part's exact solid, or its facets as flat faces
    /// (model::exact::flatFaced). One that has neither is left out, and why goes to @p missing,
    /// after the name of the first component that places it ("pin: ...").
    std::vector<std::shared_ptr<const topo::Solid>> bodies(std::vector<std::string>* missing) const;

    /// Finds the lines an older sheet of the assembly drew inside its faces
    /// (DrawingDocumentIO::readFormerLines). To be used while this lasts.
    DrawingDocumentIO::FormerLineReader formerLines() const;

private:
    struct Part {
        std::shared_ptr<const topo::Solid> faceted;
        std::shared_ptr<const topo::Solid> exact;  ///< null where the part has none
        std::string name;                          ///< of the first component that places it
    };
    struct Placed {
        std::size_t part = 0;
        math::Mat4 at;
        std::string prefix;
    };
    /// The part's place in m_parts, added the first time.
    std::size_t partOf(const topo::Solid& faceted, const topo::Solid* exact,
                       const std::string& name);

    std::vector<Part> m_parts;
    std::map<const topo::Solid*, std::size_t> m_known;  ///< by the faceted solid copied
    std::vector<Placed> m_placed;
};

}  // namespace hz::io
