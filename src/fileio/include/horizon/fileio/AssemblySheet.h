#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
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
    /// Whether any part has an exact part, so that the sheet's scale says how finely it is cut.
    bool exact() const;

    /// The components gathered (as AssemblyDocument::drawingSolid gathers and names them), each
    /// part its faceted solid: what the scale of a sheet laid out anew is chosen by. Null when
    /// empty.
    std::unique_ptr<topo::Solid> faceted() const;
    /// The same, each part cut from its exact faces for a sheet whose largest scale is @p scale
    /// (DrawingDocumentIO::cutForSheet), once however many components place it. A part with no
    /// exact part is its faceted solid; so is one that cannot be cut, and why goes to @p coarse,
    /// after the name of the first component that places it ("pin: ...").
    std::unique_ptr<topo::Solid> cutFor(double scale, std::vector<std::string>* coarse) const;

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
    std::unique_ptr<topo::Solid> gather(
        const std::vector<std::shared_ptr<const topo::Solid>>& parts) const;

    std::vector<Part> m_parts;
    std::map<const topo::Solid*, std::size_t> m_known;  ///< by the faceted solid copied
    std::vector<Placed> m_placed;
};

}  // namespace hz::io
