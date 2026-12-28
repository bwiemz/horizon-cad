#pragma once

// The body that makes a blend: the sliver between the ball and the edge, cut from the part where
// the edge sticks out and joined to it where it is an inner one.

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../exactboolean/Known.h"
#include "../exactboolean/Operand.h"
#include "../exactboolean/Work.h"
#include "Chain.h"
#include "Web.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

struct Tool {
    std::unique_ptr<topo::Solid> body;
    Sizes size = {};                  ///< the largest of its blends
    bool convex = false;              ///< it is to be cut; else joined
    std::vector<std::string> blends;  ///< the names of its faces that are to be the part's
    Touching touching;                ///< how those lie to the faces they are between
};

/// A size that is too large, and one that its edge and the faces beside that allow, if one is
/// known.
struct TooLarge {
    Sizes size = {};
    std::optional<Sizes> smaller;
};

struct Tools {
    std::vector<Tool> all;
    std::string problem;               ///< why there are none; empty where there are
    std::optional<TooLarge> tooLarge;  ///< where it is that
};

/// What an operation may spend on finding the size that would fit in place of one that does not:
/// as much as such a refusal is worth, for one try can take as long as the blend itself.
class Search {
public:
    /// Whether another try may be begun.
    bool mayGoOn() const { return m_spent < kMost; }
    /// Runs @p tried, whose work counts, but once where it searches for itself.
    template <class Tried>
    auto of(const Tried& tried) {
        const std::size_t before = workSoFar();
        const std::size_t spent = m_spent;
        auto found = tried();
        m_spent = spent + (workSoFar() - before);
        return found;
    }

private:
    static constexpr std::size_t kMost = 15'000'000;  ///< in the unit of workSoFar()
    std::size_t m_spent = 0;
};

/// The tools of @p group on @p part, all edges of which stick out where any two of them meet, or
/// all are inner ones: one for those that touch.
///
/// A tool's sides lie on the part's own faces, from the edges to the lines the bands meet them in;
/// the bands are between those; and where a blend stops its end lies on the faces it ends at
/// (Corner). It is refused where a side would not lie on its face all over, having an edge of that
/// in it or running past one, and where one blend would run into another it does not meet at a
/// corner.
///
/// Two that meet at a corner cross in a mitre there, also where the part goes round it. Of more,
/// fillets have a piece of the one ball that touches all the faces, and are refused where there is
/// none; and chamfers each run on as if they were alone, until the others cut them: the tool is all
/// of theirs joined.
///
/// Where one is too large, the largest that is not is looked for as long as @p search may go on.
Tools toolsOf(const Operand& part, const Group& group, const Naming& naming,
              const math::ModelTolerance& tolerance, Search& search);

/// @p size as a person would say it: one length, or two.
std::string sizeSaid(const Sizes& size);

}  // namespace hz::model::exact
