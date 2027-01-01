#include "Laid.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include "../SketchSplines.h"
#include "horizon/geometry/curves/NurbsCurve.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// @p curve, a B-spline of an outline on @p plane, from the part @p from of it to the part @p to as
/// the outline goes, which is past 1 on a whole one's second time round. Its parameter goes from 0
/// to 1.
std::shared_ptr<const geo::NurbsCurve> splineOn(const draft::SketchPlane& plane,
                                                const LoopCurve& curve, double from, double to) {
    double lo = curve.ownAt(from), hi = curve.ownAt(to);
    if (!curve.forward) {
        std::swap(lo, hi);
        // From the end on back, it is past the start where the other way is past the end.
        if (curve.isWhole && lo < 0.0) {
            lo += 1.0;
            hi += 1.0;
        }
    }
    geo::NurbsCurve part = fromZeroToOne(roundOf(*curve.spline, lo, hi));
    if (!curve.forward) part = otherWay(part);
    std::vector<Vec3> points;
    points.reserve(part.controlPoints().size());
    for (const Vec3& p : part.controlPoints()) points.push_back(plane.localToWorld({p.x, p.y}));
    return std::make_shared<const geo::NurbsCurve>(std::move(points), part.weights(), part.knots(),
                                                   part.degree());
}

}  // namespace

Laid::Laid(std::vector<LoftOutline> sections, double tolerance, std::vector<Held> held)
    : m_sections(std::move(sections)), m_tolerance(tolerance), m_held(std::move(held)) {
    for (const LoftOutline& section : m_sections) m_marks.push_back(section.corners());
}

std::vector<Columns> Laid::join() {
    std::vector<Columns> columns;
    for (std::size_t level = 0; level + 1 < m_sections.size(); ++level) {
        columns.push_back(joinAt(level));
    }
    // Round between two circles there is a seam, which may be anywhere. It comes last, and is
    // where one of them is divided already, so that it neither divides nor turns what is on.
    for (std::size_t level = columns.size(); level-- > 0;) {
        if (columns[level].empty() && !m_marks[level + 1].empty()) {
            columns[level].push_back(seamAt(level, 1));
        }
    }
    for (std::size_t level = 0; level < columns.size(); ++level) {
        if (columns[level].empty()) columns[level].push_back(seamAt(level, 0));
    }
    for (std::vector<double>& marks : m_marks) std::sort(marks.begin(), marks.end());
    return columns;
}

Columns Laid::joinAll() {
    Columns columns;
    for (const double place : m_sections.front().corners()) columns.push_back({place});
    for (const Held& one : m_held) {
        if (one.divides.front()) columns.push_back({mark(0, one.places.front())});
    }
    std::sort(columns.begin(), columns.end());
    columns.erase(std::unique(columns.begin(), columns.end()), columns.end());
    std::sort(m_marks.front().begin(), m_marks.front().end());
    for (std::size_t k = 0; k + 1 < m_sections.size(); ++k) {
        const LoftOutline& next = m_sections[k + 1];
        match(k);
        const Pairs& pairs = m_between.back();
        for (auto& column : columns) {
            column.push_back(mark(k + 1, across(pairs, column[k], 0)));
        }
        for (const double place : next.corners()) {
            if (std::any_of(columns.begin(), columns.end(),
                            [&](const auto& column) { return column.back() == place; })) {
                continue;
            }
            std::vector<double> column(k + 2, place);
            for (std::size_t j = k + 1; j-- > 0;) {
                column[j] = mark(j, across(m_between[j], column[j + 1], 1));
            }
            columns.push_back(std::move(column));
        }
        for (auto& marks : m_marks) std::sort(marks.begin(), marks.end());
    }
    if (columns.empty()) {
        // One smooth all round, with a seam that goes up along a guide where there is one.
        std::vector<double> column{m_held.empty() ? 0.0 : m_held.front().places.front()};
        for (std::size_t k = 0; k + 1 < m_sections.size(); ++k) {
            column.push_back(across(m_between[k], column.back(), 0));
        }
        for (std::size_t k = 0; k < column.size(); ++k) column[k] = mark(k, column[k]);
        columns.push_back(std::move(column));
    }
    std::sort(columns.begin(), columns.end());
    return columns;
}

void Laid::match(std::size_t level) {
    const LoftOutline &one = m_sections[level], &next = m_sections[level + 1];
    // A point is the outline next to it once more.
    if (one.isPoint() || next.isPoint()) {
        m_between.push_back({{0.0, 0.0}});
        return;
    }
    if (m_held.empty()) {
        m_between.push_back(matched(one, m_marks[level], next));
        return;
    }
    Pairs held;
    for (const Held& guide : m_held) {
        held.push_back({guide.places[level], guide.places[level + 1]});
    }
    m_between.push_back(matchedThrough(std::move(held), m_marks[level], next));
}

Columns Laid::joinAt(std::size_t level) {
    const LoftOutline& next = m_sections[level + 1];
    match(level);
    const Pairs& pairs = m_between.back();
    Columns columns;
    for (const Held& guide : m_held) {
        if (guide.divides[level]) columns.push_back({guide.places[level], guide.places[level + 1]});
    }
    for (const double place : m_sections[level].corners()) {
        columns.push_back({place, across(pairs, place, 0)});
    }
    for (const double place : next.corners()) {
        columns.push_back({across(pairs, place, 1), place});
    }
    if (columns.empty() && !m_held.empty()) {
        const Held& guide = m_held.front();
        columns.push_back({guide.places[level], guide.places[level + 1]});
    }
    for (auto& column : columns) {
        column[0] = mark(level, column[0]);
        column[1] = mark(level + 1, column[1]);
    }
    std::sort(columns.begin(), columns.end());
    columns.erase(std::unique(columns.begin(), columns.end()), columns.end());
    for (const std::size_t section : {level, level + 1}) {
        std::sort(m_marks[section].begin(), m_marks[section].end());
    }
    return columns;
}

/// The place on the section @p level and that on the next where the seam between them is: a mark of
/// the one or the next, as @p from is 0 or 1, and of both where that can be.
std::vector<double> Laid::seamAt(std::size_t level, std::size_t from) {
    const std::size_t other = level + 1 - from;
    const std::vector<double>& marks = m_marks[level + from];
    double place = marks.empty() ? 0.0 : marks.front();
    for (const double at : marks) {
        if (!markNear(other, across(m_between[level], at, from))) continue;
        place = at;
        break;
    }
    std::vector<double> seam(2);
    seam[from] = mark(level + from, place);
    seam[1 - from] = mark(other, across(m_between[level], place, from));
    return seam;
}

/// Where @p section is divided already no farther from @p place than the tolerance.
std::optional<double> Laid::markNear(std::size_t section, double place) const {
    const double near = m_tolerance / m_sections[section].length();
    for (const double other : m_marks[section]) {
        const double by = wrapped(place - other);
        if (std::min(by, 1.0 - by) <= near) return other;
    }
    return std::nullopt;
}

/// The place of @p section where it is divided at @p place: one that is there already, or that a
/// guide touches, where there is one as near as that.
double Laid::mark(std::size_t section, double place) {
    if (const auto there = markNear(section, place)) return *there;
    place = wrapped(place);
    const double near = m_tolerance / m_sections[section].length();
    for (const Held& guide : m_held) {
        const double by = wrapped(place - guide.places[section]);
        if (std::min(by, 1.0 - by) <= near) place = guide.places[section];
    }
    m_marks[section].push_back(place);
    return place;
}

Reach partOf(const LoftOutline& section, double from, double to) {
    const std::size_t which = section.curveAt(0.5 * (from + to));
    const LoopCurve& curve = section.loop().curves[which];
    // The curve as it is reached the second time round, where the part is past the start.
    const double turn = std::floor(0.5 * (from + to));
    const double a = section.along(which, curve.isWhole ? from : from - turn);
    const double b = section.along(which, curve.isWhole ? to : to - turn);
    const draft::SketchPlane& plane = section.plane();
    Reach part;
    if (curve.kind == LoopCurve::Kind::Spline) {
        part.spline = splineOn(plane, curve, a, b);
        part.from = part.spline->controlPoints().front();
        part.to = part.spline->controlPoints().back();
        return part;
    }
    part.isRound = curve.curved();
    if (!part.isRound) {
        part.from = plane.localToWorld(curve.start + (curve.end - curve.start) * a);
        part.to =
            plane.localToWorld(b == 1.0 ? curve.end : curve.start + (curve.end - curve.start) * b);
        return part;
    }
    // As it is seen from where the loft goes: turned over where that is the plane's back.
    const bool isFront = plane.normal().dot(section.way()) > 0.0;
    double start = curve.forward ? 0.0 : curve.sweep;
    if (curve.isRound()) {
        const geo::Frame own = curve.ownFrame(plane, Vec3{});
        part.middle = own.origin;
        part.radius = part.other = curve.radius;
        part.x = own.x;
        part.y = own.y;
    } else {
        part.middle = plane.localToWorld(curve.center);
        part.radius = curve.major.length();
        part.other = curve.minor.length();
        part.x = (plane.localToWorld(curve.center + curve.major) - part.middle) / part.radius;
        part.y = (plane.localToWorld(curve.center + curve.minor) - part.middle) / part.other;
        start += curve.ownStart;
    }
    if (!isFront) part.y = part.y * -1.0;
    const double turns = curve.forward ? curve.sweep : -curve.sweep;
    part.first = (start + turns * a) * (isFront ? 1.0 : -1.0);
    part.last = (start + turns * b) * (isFront ? 1.0 : -1.0);
    part.from = part.at(part.first);
    part.to = part.at(part.last);
    return part;
}

Reach drawnTo(Reach part, const Vec3& point) {
    part.from = part.to = part.middle = point;
    part.radius = part.other = 0.0;
    if (part.spline) {
        part.spline = std::make_shared<const geo::NurbsCurve>(
            std::vector<Vec3>(part.spline->controlPoints().size(), point), part.spline->weights(),
            part.spline->knots(), part.spline->degree());
    }
    return part;
}

Stretch stretchOf(const LoftOutline& section, double from, double to) {
    const std::size_t which = section.curveAt(0.5 * (from + to));
    const LoopCurve& curve = section.loop().curves[which];
    const double turn = curve.isWhole ? 0.0 : std::floor(0.5 * (from + to));
    const double a = section.along(which, from - turn), b = section.along(which, to - turn);
    if (curve.kind == LoopCurve::Kind::Spline && b > 1.0) {
        return {splineOn(section.plane(), curve, a, b), 0.0, 1.0};
    }
    const Course<geo::Curve3> course = curve.curve(section.plane(), Vec3{}, true);
    const double length = course.end - course.start;
    return {course.curve, course.start + length * a,
            b == 1.0 ? course.end : course.start + length * b};
}

}  // namespace hz::model::exact
