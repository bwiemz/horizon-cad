#include "horizon/modeling/ExactLoft.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <utility>

#include "ExactProfile.h"
#include "SketchSplines.h"
#include "exactblend/Body.h"
#include "exactboolean/Places.h"
#include "exactboolean/Work.h"
#include "exactswept/Clear.h"
#include "exactswept/Sections.h"
#include "exactswept/Sides.h"
#include "exactswept/Through.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/ProfileValidator.h"

namespace hz::model::exact {

namespace {

using math::Vec2;
using math::Vec3;

std::string numbered(std::size_t section) {
    return "section " + std::to_string(section + 1);
}

Loop outlineOf(const LoftSection& section, const std::string& which) {
    const ProfileRegions found = ProfileValidator::regions(section.profile);
    if (!found.ok()) throw Refusal{which + ": " + found.errorMessage};
    if (!found.isSingleLoop()) {
        throw Refusal{which + " has " +
                      (found.regions.size() > 1 ? "more than one outline" : "a hole in it") +
                      "; a loft joins one closed outline to the next"};
    }
    std::string why;
    auto region = regionOf(found.regions.front(), &why);
    if (!region) throw Refusal{which + ": " + why};
    return std::move(region->outer);
}

/// The sections, each going round the way the loft goes.
std::vector<LoftOutline> sectionsOf(const std::vector<LoftSection>& given) {
    std::vector<LoftOutline> sections;
    std::vector<Vec3> middles;
    for (std::size_t k = 0; k < given.size(); ++k) {
        sections.emplace_back(given[k].plane, outlineOf(given[k], numbered(k)), false);
        middles.push_back(given[k].plane.localToWorld(sections.back().centre()));
    }
    double size = 0.0;
    for (std::size_t k = 0; k < sections.size(); ++k) {
        size = std::max({size, sections[k].length(), (middles[k] - middles.front()).length()});
    }
    const double near = math::ModelTolerance::forExtent(size).linear;
    for (std::size_t k = 0; k + 1 < sections.size(); ++k) {
        const draft::SketchPlane& plane = sections[k].plane();
        const LoftOutline& next = sections[k + 1];
        const auto off = [&](const Vec3& at) {
            return std::abs((at - plane.origin()).dot(plane.normal()));
        };
        const Vec3 middle = next.plane().localToWorld(next.centre());
        if (off(middle) <= near &&
            next.plane().normal().cross(plane.normal()).length() * next.length() <= near) {
            throw Refusal{numbered(k + 1) + " is in the plane of " + numbered(k) +
                          "; a loft joins sections that are apart"};
        }
    }
    if ((middles.back() - middles.front()).length() <= near) {
        throw Refusal{
            "the last section is centred where the first is; a loft runs from one to the other"};
    }
    // Each goes round the way the one before it does, as seen from where the loft goes through
    // both; and what they enclose, all in all, is to come out as more than nothing.
    std::vector<bool> isTurned{false};
    std::vector<Vec3> areas{sections.front().area()};
    double volume = 0.0;
    for (std::size_t k = 0; k + 1 < sections.size(); ++k) {
        const Vec3 goes = middles[k + 1] - middles[k];
        const Vec3 &before = sections[k].plane().normal(),
                   &after = sections[k + 1].plane().normal();
        const double least = 1e-9 * goes.length();
        double sense = goes.dot(before) * goes.dot(after);
        if (std::abs(goes.dot(before)) <= least || std::abs(goes.dot(after)) <= least) {
            sense = before.dot(after);
            if (std::abs(sense) <= 1e-9) {
                throw Refusal{"the loft goes from " + numbered(k) + " to " + numbered(k + 1) +
                              " along the plane of one of them, not through it"};
            }
        }
        isTurned.push_back(isTurned.back() != (sense < 0.0));
        areas.push_back(sections[k + 1].area() * (isTurned.back() ? -1.0 : 1.0));
        volume += 0.5 * (areas[k] + areas[k + 1]).dot(goes);
    }
    for (std::size_t k = 0; k < sections.size(); ++k) {
        if (isTurned[k] != (volume < 0.0)) {
            sections[k] = LoftOutline(given[k].plane, sections[k].loop(), true);
        }
    }
    return sections;
}

/// The sections, where each is divided, and which places of one go with which of the next.
class Laid {
public:
    Laid(std::vector<LoftOutline> sections, double tolerance)
        : m_sections(std::move(sections)), m_tolerance(tolerance) {
        for (const LoftOutline& section : m_sections) m_marks.push_back(section.corners());
    }

    const std::vector<LoftOutline>& sections() const { return m_sections; }
    /// The places where @p section is divided, in order.
    const std::vector<double>& marksOf(std::size_t section) const { return m_marks[section]; }
    /// What goes with what between the sections @p level and the next, all along both.
    const Pairs& between(std::size_t level) const { return m_between[level]; }

    /// The columns between each section and the next, where each is joined to the next at a corner
    /// of either: one place on each, in order. Of two circles one, where neither has any.
    std::vector<Pairs> join() {
        std::vector<Pairs> columns;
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
    /// The columns through all the sections: one place on each, in order. Each corner of any goes
    /// on to them all.
    std::vector<std::vector<double>> joinAll() {
        std::vector<std::vector<double>> columns;
        for (const double place : m_sections.front().corners()) columns.push_back({place});
        for (std::size_t k = 0; k + 1 < m_sections.size(); ++k) {
            const LoftOutline& next = m_sections[k + 1];
            m_between.push_back(matched(m_sections[k], m_marks[k], next));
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
            std::vector<double> column{0.0};
            for (std::size_t k = 0; k + 1 < m_sections.size(); ++k) {
                column.push_back(across(m_between[k], column.back(), 0));
            }
            for (std::size_t k = 0; k < column.size(); ++k) mark(k, column[k]);
            columns.push_back(std::move(column));
        }
        std::sort(columns.begin(), columns.end());
        return columns;
    }

private:
    Pairs joinAt(std::size_t level) {
        const LoftOutline& next = m_sections[level + 1];
        m_between.push_back(matched(m_sections[level], m_marks[level], next));
        const Pairs& pairs = m_between.back();
        Pairs columns;
        for (const double place : m_sections[level].corners()) {
            columns.push_back({place, across(pairs, place, 0)});
        }
        for (const double place : next.corners()) {
            columns.push_back({across(pairs, place, 1), place});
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

    /// The place on the section @p level and that on the next where the seam between them is: a
    /// mark of the one or the next, as @p from is 0 or 1, and of both where that can be.
    std::array<double, 2> seamAt(std::size_t level, std::size_t from) {
        const std::size_t other = level + 1 - from;
        const std::vector<double>& marks = m_marks[level + from];
        double place = marks.empty() ? 0.0 : marks.front();
        for (const double at : marks) {
            if (!markNear(other, across(m_between[level], at, from))) continue;
            place = at;
            break;
        }
        std::array<double, 2> seam{};
        seam[from] = mark(level + from, place);
        seam[1 - from] = mark(other, across(m_between[level], place, from));
        return seam;
    }

    /// Where @p section is divided already no farther from @p place than the tolerance.
    std::optional<double> markNear(std::size_t section, double place) const {
        const double near = m_tolerance / m_sections[section].length();
        for (const double other : m_marks[section]) {
            const double by = wrapped(place - other);
            if (std::min(by, 1.0 - by) <= near) return other;
        }
        return std::nullopt;
    }

    /// The place of @p section where it is divided at @p place: one that is there already, where
    /// there is one as near as that.
    double mark(std::size_t section, double place) {
        if (const auto there = markNear(section, place)) return *there;
        m_marks[section].push_back(wrapped(place));
        return m_marks[section].back();
    }

    std::vector<LoftOutline> m_sections;
    double m_tolerance;
    std::vector<std::vector<double>> m_marks;
    std::vector<Pairs> m_between;
};

/// @p curve the other way round, its parameter from 0 to 1.
geo::NurbsCurve turnedRound(const geo::NurbsCurve& curve) {
    std::vector<Vec3> points(curve.controlPoints().rbegin(), curve.controlPoints().rend());
    std::vector<double> weights(curve.weights().rbegin(), curve.weights().rend());
    std::vector<double> knots(curve.knots().rbegin(), curve.knots().rend());
    for (double& knot : knots) knot = 1.0 - knot;
    return {std::move(points), std::move(weights), std::move(knots), curve.degree()};
}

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
    if (!curve.forward) part = turnedRound(part);
    std::vector<Vec3> points;
    points.reserve(part.controlPoints().size());
    for (const Vec3& p : part.controlPoints()) points.push_back(plane.localToWorld({p.x, p.y}));
    return std::make_shared<const geo::NurbsCurve>(std::move(points), part.weights(), part.knots(),
                                                   part.degree());
}

/// @p section from @p from to @p to, up to once round, which is within one of its curves.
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

/// The curve of @p section from @p from to @p to, as an edge runs along it.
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

/// The places on each of some sections where a side starts, and where it ends.
struct Column {
    std::vector<double> from, to;
};

/// The loft being put together.
class Build {
public:
    Build(Laid laid, const std::string& feature, const math::ModelTolerance& tolerance)
        : m_laid(std::move(laid)),
          m_feature(feature),
          m_tolerance(tolerance),
          m_rings(m_laid.sections().size()) {}

    std::unique_ptr<topo::Solid> straight() {
        const std::size_t levels = m_laid.sections().size() - 1;
        const std::vector<Pairs> columns = m_laid.join();
        keepSectionsApart();
        for (std::size_t k = 0; k <= levels; ++k) addRing(k);
        for (std::size_t k = 0; k < levels; ++k) {
            std::vector<Column> sides;
            const std::size_t n = columns[k].size();
            for (std::size_t i = 0; i < n; ++i) {
                const auto &one = columns[k][i], &other = columns[k][(i + 1) % n];
                sides.push_back({{one[0], one[1]}, {other[0], other[1]}});
            }
            addSides(k, sides, Through({0.0, 1.0}), levels > 1);
        }
        addCaps(levels);
        return made();
    }

    std::unique_ptr<topo::Solid> smooth() {
        const std::size_t last = m_laid.sections().size() - 1;
        const std::vector<std::vector<double>> columns = m_laid.joinAll();
        keepSectionsApart();
        addRing(0);
        addRing(last);
        std::vector<Column> sides;
        const std::size_t n = columns.size();
        for (std::size_t i = 0; i < n; ++i) {
            sides.push_back({columns[i], columns[(i + 1) % n]});
        }
        addSides(0, sides, Through(heightsOf(sides)), false);
        addCaps(last);
        return made();
    }

private:
    /// The solid, sound and clear of itself.
    std::unique_ptr<topo::Solid> made() const {
        try {
            return clearOfItself(m_body, m_tolerance);
        } catch (const RunsIntoItself& it) {
            std::string where;
            if (const auto level = m_levels.find(it.face); level != m_levels.end()) {
                where =
                    " between " + numbered(level->second) + " and " + numbered(level->second + 1);
            }
            throw RunsIntoItself{{"the loft runs into itself" + where + ": " + it.why}, it.face};
        } catch (const Refusal&) {
            // Why, in the words of what joins it, is about a face or a curve that nobody drew.
            throw Refusal{
                "its sides cannot be joined into a closed shape, as where it turns or narrows too "
                "much from one section to the next"};
        }
    }

    /// Refuses sections that come to one another where one goes on to the next: the side has no
    /// height there.
    void keepSectionsApart() const {
        const auto& sections = m_laid.sections();
        for (std::size_t k = 0; k + 1 < sections.size(); ++k) {
            const LoftOutline &one = sections[k], &next = sections[k + 1];
            const auto goesWith = [&](double place) {
                return across(m_laid.between(k), wrapped(place), 0);
            };
            const auto apart = [&](double place) {
                return one.plane()
                    .localToWorld(one.at(place))
                    .distanceTo(next.plane().localToWorld(next.at(goesWith(place))));
            };
            // From mark to mark it goes on smoothly.
            const std::vector<double>& marks = m_laid.marksOf(k);
            for (std::size_t i = 0; i < marks.size(); ++i) {
                constexpr int kPlaces = 32;
                const double to = i + 1 < marks.size() ? marks[i + 1] : marks.front() + 1.0;
                const double step = (to - marks[i]) / kPlaces;
                for (int n = 0; n < kPlaces; ++n) {
                    double low = marks[i] + step * n, high = low + step;
                    const double reach = one.length() * step +
                                         next.length() * wrapped(goesWith(high) - goesWith(low));
                    if (std::min(apart(low), apart(high)) > reach) continue;
                    // The least of it there, by thirds.
                    while (high - low > 1e-12) {
                        const double third = (high - low) / 3.0;
                        if (apart(low + third) < apart(high - third)) {
                            high -= third;
                        } else {
                            low += third;
                        }
                    }
                    if (apart(low) > m_tolerance.linear) continue;
                    throw Refusal{numbered(k) + " and " + numbered(k + 1) +
                                  " meet; a loft joins sections that are apart"};
                }
            }
        }
    }

    static Refusal tooNarrowAt(std::size_t section) {
        return {"a side of it would be too narrow at " + numbered(section)};
    }

    /// A corner or an edge of the body by where it is on its section.
    struct Ring {
        std::vector<int> corners, edges;  ///< one for each mark: there, and from there on
    };

    /// @p place as one comes to it from @p from: past 1 where that is over the start.
    static double past(double from, double place) { return place > from ? place : place + 1.0; }

    /// The place halfway along @p side on the @p section th section that it is on.
    static double middleOf(const Column& side, std::size_t section) {
        const double from = side.from[section];
        return 0.5 * (from + past(from, side.to[section]));
    }

    std::size_t markAt(std::size_t section, double place) const {
        const std::vector<double>& marks = m_laid.marksOf(section);
        const auto at = std::lower_bound(marks.begin(), marks.end(), place);
        return static_cast<std::size_t>(at - marks.begin());
    }

    /// The corner of @p section that its mark @p mark is, if it is one.
    std::optional<std::size_t> cornerAt(std::size_t section, std::size_t mark) const {
        const LoftOutline& on = m_laid.sections()[section];
        const double place = m_laid.marksOf(section)[mark];
        const std::size_t curve = on.curveAt(place);
        if (on.isWhole() || on.starts()[curve] != place) return std::nullopt;
        return curve;
    }

    Vec3 placeOf(std::size_t section, std::size_t mark) const {
        const LoftOutline& on = m_laid.sections()[section];
        // At a corner it is where the outline has that, which its curves may miss.
        const auto corner = cornerAt(section, mark);
        return on.plane().localToWorld(corner ? on.loop().curves[*corner].start
                                              : on.at(m_laid.marksOf(section)[mark]));
    }

    /// How far the curves that meet at a mark miss it.
    double gapAt(std::size_t section, std::size_t mark) const {
        const auto corner = cornerAt(section, mark);
        return corner ? cornerGap(m_laid.sections()[section].loop(), *corner) : 0.0;
    }

    void addRing(std::size_t section) {
        const LoftOutline& on = m_laid.sections()[section];
        const std::vector<double>& marks = m_laid.marksOf(section);
        const std::size_t n = marks.size();
        Ring& ring = m_rings[section];
        for (std::size_t i = 0; i < n; ++i) {
            ring.corners.push_back(m_body.corner(placeOf(section, i), gapAt(section, i)));
        }
        for (std::size_t i = 0; i < n; ++i) {
            const double to = past(marks[i], marks[(i + 1) % n]);
            if ((to - marks[i]) * on.length() <= 2.0 * m_tolerance.linear) {
                throw tooNarrowAt(section);
            }
            ring.edges.push_back(m_body.edge(stretchOf(on, marks[i], to), ring.corners[i],
                                             ring.corners[(i + 1) % n]));
        }
    }

    /// The edges of @p section from @p from on to @p to, in order: all of them where that is the
    /// same place.
    std::vector<Body::Way> waysAlong(std::size_t section, double from, double to) const {
        const std::size_t first = markAt(section, from), last = markAt(section, to);
        std::vector<Body::Way> ways;
        std::size_t i = first;
        do {
            ways.push_back({m_rings[section].edges[i], true});
            i = (i + 1) % m_laid.marksOf(section).size();
        } while (i != last);
        return ways;
    }

    static std::vector<Body::Way> back(std::vector<Body::Way> ways) {
        std::reverse(ways.begin(), ways.end());
        for (Body::Way& way : ways) way = way.back();
        return ways;
    }

    /// How far each section is along the loft: as far from the one before it as their places are
    /// from what they go with there, all in all.
    std::vector<double> heightsOf(const std::vector<Column>& sides) const {
        const auto& sections = m_laid.sections();
        std::vector<double> heights{0.0};
        for (std::size_t k = 0; k + 1 < sections.size(); ++k) {
            double sum = 0.0;
            for (const Column& side : sides) {
                constexpr int kPlaces = 4;
                for (int i = 0; i < kPlaces; ++i) {
                    const auto at = [&](std::size_t on) {
                        const double from = side.from[on];
                        const double place = from + (past(from, side.to[on]) - from) * i / kPlaces;
                        return sections[on].plane().localToWorld(sections[on].at(place));
                    };
                    sum += (at(k + 1) - at(k)).length();
                }
            }
            heights.push_back(heights.back() + sum);
        }
        for (double& height : heights) height /= heights.back();
        return heights;
    }

    /// The edge from section @p level's place to that of the last section that @p column is on.
    Stretch riser(std::size_t level, const std::vector<double>& column,
                  const Through& through) const {
        std::vector<Weighted> places;
        double gap = 0.0;
        for (std::size_t k = 0; k < column.size(); ++k) {
            const std::size_t mark = markAt(level + k, column[k]);
            places.push_back(weighted(placeOf(level + k, mark), 1.0));
            gap = std::max(gap, gapAt(level + k, mark));
        }
        Stretch along;
        // A curve through several sections may miss by more between them than at them.
        along.tolerance = column.size() > 2 ? 2.0 * gap : gap;
        if (column.size() == 2) {
            const Vec3 from = pointOf(places.front());
            const Vec3 by = pointOf(places.back()) - from;
            along.curve = std::make_shared<geo::LineCurve>(from, by);
            along.to = by.length();
            return along;
        }
        std::vector<Vec3> points;
        for (const Weighted& at : through.controls(std::move(places)))
            points.push_back(pointOf(at));
        std::vector<double> weights(points.size(), 1.0);
        along.curve = std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights),
                                                        through.knots(), through.degree());
        along.to = 1.0;
        return along;
    }

    void addSides(std::size_t level, const std::vector<Column>& sides, const Through& through,
                  bool isLevelNamed) {
        const auto& sections = m_laid.sections();
        const std::size_t last = level + sides.front().from.size() - 1;
        // Two places that are one, to within the tolerance, have nothing between them.
        for (const Column& side : sides) {
            for (std::size_t k = 0; k < side.from.size() && sides.size() > 1; ++k) {
                if (side.from[k] == side.to[k]) throw tooNarrowAt(level + k);
            }
        }
        // Round between two sections that have no corner, it has no edge that goes up.
        const bool isWhole = sides.size() == 1;
        std::vector<int> up;
        if (!isWhole) {
            for (const Column& side : sides) {
                const Stretch along = riser(level, side.from, through);
                up.push_back(m_body.edge(along,
                                         m_rings[level].corners[markAt(level, side.from.front())],
                                         m_rings[last].corners[markAt(last, side.from.back())]));
            }
        }
        const std::vector<std::string> names = namesOf(level, sides, isLevelNamed);
        for (std::size_t i = 0; i < sides.size(); ++i) {
            stopIfCancelled();
            const Column& side = sides[i];
            std::vector<Reach> parts;
            for (std::size_t k = 0; k < side.from.size(); ++k) {
                parts.push_back(
                    partOf(sections[level + k], side.from[k], past(side.from[k], side.to[k])));
            }
            const auto on = sideThrough(parts, through, m_tolerance);
            if (!on) {
                throw Refusal{
                    "its curves change too much from one section to the next to go through "
                    "smoothly"};
            }
            const int face = m_body.face(on->surface, on->reversed, names[i]);
            if (isLevelNamed) m_levels.emplace(names[i], level);
            std::vector<Body::Way> foot = waysAlong(level, side.from.front(), side.to.front());
            std::vector<Body::Way> top = back(waysAlong(last, side.from.back(), side.to.back()));
            if (isWhole) {
                m_body.loop(face, std::move(foot));
                m_body.loop(face, std::move(top));
                continue;
            }
            std::vector<Body::Way> round = std::move(foot);
            round.push_back({up[(i + 1) % sides.size()], true});
            round.insert(round.end(), top.begin(), top.end());
            round.push_back({up[i], false});
            m_body.loop(face, std::move(round));
        }
    }

    void addCaps(std::size_t last) {
        for (const std::size_t section : {std::size_t{0}, last}) {
            const LoftOutline& on = m_laid.sections()[section];
            const draft::SketchPlane& plane = on.plane();
            geo::Frame frame;
            frame.origin = plane.localToWorld(on.centre());
            frame.x = plane.xAxis();
            frame.y = plane.yAxis();
            frame.z = plane.normal();
            const bool isTop = section == last;
            const bool isFront = (on.way().dot(plane.normal()) > 0.0) == isTop;
            const int face = m_body.face(std::make_shared<geo::Plane>(frame), !isFront,
                                         m_feature + (isTop ? "/cap_top" : "/cap_bottom"));
            const double from = m_laid.marksOf(section).front();
            std::vector<Body::Way> ways = waysAlong(section, from, from);
            m_body.loop(face, isTop ? std::move(ways) : back(std::move(ways)));
        }
    }

    /// What each of @p sides is called, which start at the section @p level.
    std::vector<std::string> namesOf(std::size_t level, const std::vector<Column>& sides,
                                     bool isLevelNamed) const {
        const auto& sections = m_laid.sections();
        const auto sourceOf = [&](std::size_t section, double place) {
            const LoftOutline& on = sections[section];
            return on.loop().curves[on.curveAt(place)].source;
        };
        std::vector<std::string> names;
        std::map<std::string, std::vector<std::size_t>> called;
        for (std::size_t i = 0; i < sides.size(); ++i) {
            double place = middleOf(sides[i], 0);
            for (std::size_t k = level; k-- > 0;) place = across(m_laid.between(k), place, 1);
            std::string name = m_feature + "/lofted:" + sourceOf(0, place);
            if (isLevelNamed) name += "/level:" + std::to_string(level);
            called[name].push_back(i);
            names.push_back(std::move(name));
        }
        // Those that share a curve, by what tells them apart on a section after it.
        for (const auto& [name, those] : called) {
            if (those.size() < 2) continue;
            bool isTold = false;
            for (std::size_t k = 0; k < sides.front().from.size() && !isTold; ++k) {
                std::map<std::string, std::size_t> to;
                for (const std::size_t i : those) {
                    to.emplace(sourceOf(level + k, middleOf(sides[i], k)), i);
                }
                isTold = to.size() == those.size();
                if (!isTold) continue;
                for (const auto& [source, i] : to) names[i] += "/to:" + source;
            }
            for (std::size_t n = 0; n < those.size() && !isTold; ++n) {
                names[those[n]] += "/part:" + std::to_string(n);
            }
        }
        return names;
    }

    Laid m_laid;
    std::string m_feature;
    math::ModelTolerance m_tolerance;
    Body m_body{false};
    std::vector<Ring> m_rings;
    std::map<std::string, std::size_t> m_levels;  ///< after which section each side starts
};

/// How large what goes through @p sections is, corner to corner of the box round them.
double extentOf(const std::vector<LoftOutline>& sections) {
    math::BoundingBox box;
    for (const LoftOutline& section : sections) {
        constexpr int kPlaces = 64;
        for (int i = 0; i < kPlaces; ++i) {
            box.expand(section.plane().localToWorld(section.at(static_cast<double>(i) / kPlaces)));
        }
        for (const double place : section.corners()) {
            box.expand(section.plane().localToWorld(section.at(place)));
        }
    }
    return box.min().distanceTo(box.max());
}

std::unique_ptr<topo::Solid> lofted(const std::vector<LoftSection>& given, Between between,
                                    const std::string& feature) {
    if (given.size() < 2) throw Refusal{"a loft needs at least two sections"};
    std::vector<LoftOutline> sections = sectionsOf(given);
    const auto tolerance = math::ModelTolerance::forExtent(extentOf(sections));
    const auto built = [&](std::vector<LoftOutline> through) {
        return Build(Laid(std::move(through), tolerance.linear), feature, tolerance);
    };
    // Through two sections either way is the same.
    if (between == Between::Straight || given.size() == 2) {
        return built(std::move(sections)).straight();
    }
    const auto isStraightMade = [&] {
        try {
            return built(sections).straight() != nullptr;
        } catch (const Refusal&) {
            return false;
        }
    };
    try {
        return built(sections).smooth();
    } catch (const RunsIntoItself& refusal) {
        if (!isStraightMade()) throw;
        throw Refusal{refusal.why + "; straight between its sections it does not"};
    } catch (const Refusal& refusal) {
        if (!isStraightMade()) throw;
        throw Refusal{refusal.why + "; it can be made straight between its sections"};
    }
}

}  // namespace

std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections, Between between,
                                  const std::string& feature, std::string* reason) {
    std::string why;
    try {
        return lofted(sections, between, feature);
    } catch (const Refusal& refusal) {
        why = refusal.why;
    } catch (const std::exception& e) {
        why = std::string("the loft could not be built: ") + e.what();
    }
    if (reason) *reason = std::move(why);
    return nullptr;
}

}  // namespace hz::model::exact
