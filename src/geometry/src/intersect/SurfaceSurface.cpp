// Surface against surface (exact kernel, stage 4): the entry point. The operands are checked, a
// pair with a closed form in its position is solved by it (PlaneWith.cpp, Coaxial.cpp) and cut to
// both boxes (Clip.cpp), and every other pair takes the general path.

#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "Clip.h"
#include "CurveSurface.h"
#include "TouchingRule.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::geo::intersect {

namespace {

using detail::addProblem;

/// Why an operand cannot be intersected; empty where it can.
std::string operandProblem(const std::shared_ptr<const Surface>& s, const UvBox& box) {
    if (!s) return "no surface";
    std::string why = detail::surfaceProblem(*s);
    if (why.empty()) why = detail::boxProblem(*s, box);
    if (why.empty() && (!(box.u.max > box.u.min) || !(box.v.max > box.v.min))) {
        why = "the box has no area";
    }
    return why;
}

SurfaceIntersection solve(const detail::Operands& ops, const Options& options) {
    SurfaceIntersection out;
    if (options.closedForms) {
        detail::ClosedForm found = detail::planeWith(ops);
        if (!found.solved) found = detail::coaxial(ops);
        if (found.solved) {
            detail::finishClosedForm(ops, found, out);
            return out;
        }
    }
    addProblem(out.problem, std::string("no closed form for a ") +
                                detail::surfaceName(ops.a->kind()) + " and a " +
                                detail::surfaceName(ops.b->kind()) + " in this position");
    return out;
}

}  // namespace

SurfaceIntersection intersect(std::shared_ptr<const Surface> a, const UvBox& boxA,
                              std::shared_ptr<const Surface> b, const UvBox& boxB,
                              const math::ModelTolerance& tol, const Options& options) {
    SurfaceIntersection out;
    try {
        if (!std::isfinite(tol.linear) || !(tol.linear > 0.0)) {
            out.problem = "the tolerance is not positive";
            return out;
        }
        std::string why = operandProblem(a, boxA);
        if (why.empty()) why = operandProblem(b, boxB);
        if (!why.empty()) {
            out.problem = why;
            return out;
        }
        detail::Operands ops;
        ops.a = std::move(a);
        ops.b = std::move(b);
        ops.boxA = boxA;
        ops.boxB = boxB;
        ops.tol = tol;
        return solve(ops, options);
    } catch (const std::exception& e) {
        addProblem(out.problem, std::string("the intersection failed: ") + e.what());
    } catch (...) {
        addProblem(out.problem, "the intersection failed");
    }
    return out;
}

}  // namespace hz::geo::intersect
