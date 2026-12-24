#pragma once

// What a Boolean of shapes made, asked against the shapes' numbers (ExactShapes.h).

#include <array>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "ExactShapes.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"

namespace hz::boolean_cases {

/// Asks @p bodies, what became of @p recipe worked at @p tolerance, about @p count points about
/// each of its shapes and some beside each of their own faces: each is in them when the recipe
/// holds it, and each face lies on the skin of one of the shapes. Points within 20 tolerances of a
/// skin are not asked about. Empty when all is so, else what is not.
inline std::string disagreement(const Recipe& recipe, const std::vector<SolidPtr>& bodies,
                                const math::ModelTolerance& tolerance, std::mt19937& rng,
                                int count) {
    const double near = 20.0 * tolerance.linear;
    const auto said = [](const char* what, const math::Vec3& p) {
        std::array<char, 160> text{};
        std::snprintf(text.data(), text.size(), "%s (%.17g, %.17g, %.17g)", what, p.x, p.y, p.z);
        return std::string(text.data());
    };
    const SolidPtr all = model::exact::gather(bodies);
    model::exact::Operand made;
    if (all != nullptr) {
        made = model::exact::prepare(*all, tolerance);
        if (!made.problem.empty()) return "the result cannot be laid out: " + made.problem;
    }
    const auto ask = [&](const math::Vec3& p) -> std::string {
        if (recipe.clear(p) <= near) return "";
        bool in = false;
        if (all != nullptr) {
            const model::exact::Probed found = model::exact::pointInSolid(made, p, tolerance);
            if (!found.problem.empty()) return said(found.problem.c_str(), p);
            in = found.where != model::exact::Where::Outside;
        }
        if (in == recipe.holds(p)) return "";
        return said(in ? "it holds what it should not," : "it does not hold", p);
    };
    std::vector<const Shape*> shapes = {&recipe.first};
    for (const Recipe::Step& step : recipe.then) shapes.push_back(&step.shape);
    for (int i = 0; i < count; ++i) {
        for (const Shape* shape : shapes) {
            const double x = uniform(rng, 0.0, 1.0);
            const double y = uniform(rng, 0.0, 1.0);
            const double z = uniform(rng, 0.0, 1.0);
            const std::string why = ask(shape->pointAbout(x, y, z));
            if (!why.empty()) return why;
        }
    }
    for (const model::exact::FaceDomain& face : made.faces) {
        const std::vector<math::Vec3> places = model::exact::placesIn(face, tolerance);
        for (std::size_t i = 0; i < places.size(); i += 5) {
            if (recipe.clear(places[i]) > 4.0 * tolerance.linear) {
                return said("a face of it is on no shape's skin at", places[i]);
            }
            for (const double far : {2.0 * near, 100.0 * near}) {
                const std::string why = ask(places[i] + randomDirection(rng) * far);
                if (!why.empty()) return why;
            }
        }
    }
    return "";
}

}  // namespace hz::boolean_cases
