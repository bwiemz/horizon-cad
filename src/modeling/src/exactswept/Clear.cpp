#include "Clear.h"

#include "../exactblend/Crossing.h"
#include "../exactblend/Folds.h"
#include "../exactboolean/Operand.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/modeling/Naming.h"

namespace hz::model::exact {

std::unique_ptr<topo::Solid> clearOfItself(const Body& body, const math::ModelTolerance& tolerance,
                                           const KnownClear& known) {
    std::string problem, crossed;
    auto solid = body.made(tolerance, problem, &crossed);
    if (!crossed.empty()) throw RunsIntoItself{{crossed + " crosses itself"}, crossed};
    if (!solid) throw Refusal{"it could not be joined into a closed shape: " + problem};
    if (known.all) {
        nameEdgesLogically(*solid);
        return solid;
    }
    for (const topo::Face& face : solid->faces()) {
        const auto* spline = dynamic_cast<const geo::NurbsSurface*>(face.exactSurface.get());
        const std::string& name = face.topoId.tag();
        if (spline == nullptr || known.alone.count(name) != 0 ||
            isClearOfItself(*spline, 4.0 * tolerance.linear)) {
            continue;
        }
        throw RunsIntoItself{{name + " folds over or crosses itself"}, name};
    }
    const Operand laid = prepare(*solid, tolerance);
    if (!laid.problem.empty()) throw Refusal{laid.problem};
    const std::string both = crossingIn(laid, tolerance);
    if (!both.empty()) throw RunsIntoItself{{both + " cross"}, {}};
    nameEdgesLogically(*solid);
    return solid;
}

}  // namespace hz::model::exact
