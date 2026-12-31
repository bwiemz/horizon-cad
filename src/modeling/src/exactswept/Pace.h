#pragma once

// The planes between a loft's sections, as they go along its guides.

#include <cstddef>
#include <map>
#include <optional>
#include <vector>

#include "Guides.h"
#include "Sections.h"
#include "Through.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A plane that a loft goes through, seen from where it goes.
struct Slice {
    math::Vec3 at, x, y, normal;

    math::Vec2 flat(const math::Vec3& point) const {
        return {(point - at).dot(x), (point - at).dot(y)};
    }
    math::Vec3 place(const math::Vec2& point) const { return at + x * point.x + y * point.y; }
};

/// Some sections of a loft next to one another, and what goes through them all.
struct Span {
    const std::vector<LoftOutline>& sections;
    std::size_t first = 0;        ///< which of them is the first
    std::vector<double> heights;  ///< how far along each of them is, from 0 to 1
    /// The guides, in their order round the sections.
    std::vector<const Followed*> guides;

    std::size_t count() const { return heights.size(); }
    const LoftOutline& section(std::size_t k) const { return sections[first + k]; }
};

/// How the planes between some sections go along the guides that go through them all: smoothly from
/// the plane of each to that of the next, through their middles, and as fast as the guides go on,
/// all in all. So a guide may set out along a section, as one does that is an arc where a dome
/// starts, and still be gone along evenly.
class Pace {
public:
    explicit Pace(const Span& span);

    /// Where a plane is: how far along the sections (Span::heights), and where each guide goes
    /// through it, as a place on that.
    struct State {
        double height = 0.0;
        std::vector<double> at;
    };
    /// The plane @p along the guides, from 0 to 1. Refuses guides that turn back there, with where.
    const State& at(double along);
    Slice sliceAt(double height) const;

    /// How far along the guides each of the sections is.
    const std::vector<double>& sections() const { return m_sections; }
    /// Whether the planes of all the sections are parallel.
    bool isParallel() const;
    /// How what goes through something at each of the sections goes between them.
    const Through& between() const { return m_between; }

    /// How far along something changes, and how many derivatives go on evenly there: one where a
    /// guide goes on from one curve of it to the next, and two at a knot of one that is a spline,
    /// or of the way between the sections.
    struct Change {
        double along = 0.0;
        int smooth = 1;
    };
    std::vector<Change> changes();

private:
    double alongOf(const State& state) const;
    std::vector<double> placesOn(const Slice& slice, const State& low, const State& high) const;
    std::optional<State> stepTo(double along, const State& low, double from, const State& high,
                                double to) const;
    std::size_t before(double height) const;
    double heightAt(std::size_t guide, double place) const;
    [[noreturn]] void refuseTurn(const std::vector<double>& low,
                                 const std::vector<double>& high) const;

    const Span& m_span;
    Through m_between;
    std::vector<Weighted> m_middles, m_xs, m_normals;
    std::vector<double> m_starts;  ///< how long each guide is up to the first section
    double m_length = 0.0;         ///< and all of them from there to the last
    double m_size = 0.0;
    std::vector<double> m_sections;
    std::map<double, State> m_states;
};

}  // namespace hz::model::exact
