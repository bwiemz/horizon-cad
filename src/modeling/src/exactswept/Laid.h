#pragma once

// A loft's sections side by side: where each is divided, and which places of one go with which of
// the next.

#include <cstddef>
#include <optional>
#include <vector>

#include "../exactblend/Body.h"
#include "Rows.h"
#include "Sections.h"

namespace hz::model::exact {

/// Where a guide touches each of the sections, and between which of them the sides are divided
/// along it.
struct Held {
    std::vector<double> places;  ///< one on each section
    std::vector<bool> divides;   ///< one for each section but the last
};

/// Places that go with one another, one on each of some sections: those of a line that goes up the
/// loft, for each of its lines, in order round it.
using Columns = std::vector<std::vector<double>>;

/// The sections, where each is divided, and which places of one go with which of the next.
class Laid {
public:
    /// What @p held holds together goes together. A place of it that is a corner is to be that
    /// corner's to the last bit.
    Laid(std::vector<LoftOutline> sections, double tolerance, std::vector<Held> held = {});

    const std::vector<LoftOutline>& sections() const { return m_sections; }
    const std::vector<Held>& held() const { return m_held; }
    /// The places where @p section is divided, in order.
    const std::vector<double>& marksOf(std::size_t section) const { return m_marks[section]; }
    /// What goes with what between the sections @p level and the next, all along both.
    const Pairs& between(std::size_t level) const { return m_between[level]; }

    /// The columns between each section and the next, where each is joined to the next at a corner
    /// of either, or along a guide that divides them: one place on each, in order. Of two that are
    /// smooth all round one, where nothing divides either.
    std::vector<Columns> join();
    /// The columns through all the sections: one place on each, in order. Each corner of any goes
    /// on to them all.
    Columns joinAll();

private:
    void match(std::size_t level);
    Columns joinAt(std::size_t level);
    std::vector<double> seamAt(std::size_t level, std::size_t from);
    std::optional<double> markNear(std::size_t section, double place) const;
    double mark(std::size_t section, double place);

    std::vector<LoftOutline> m_sections;
    double m_tolerance;
    std::vector<Held> m_held;
    std::vector<std::vector<double>> m_marks;
    std::vector<Pairs> m_between;
};

/// @p section from @p from to @p to, up to once round, which is within one of its curves.
Reach partOf(const LoftOutline& section, double from, double to);

/// @p part where all of it is at @p point, as a loft comes to that from it.
Reach drawnTo(Reach part, const math::Vec3& point);

/// The curve of @p section from @p from to @p to, as an edge runs along it.
Stretch stretchOf(const LoftOutline& section, double from, double to);

}  // namespace hz::model::exact
