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
#include "ProfileCurves.h"
#include "exactblend/Body.h"
#include "exactboolean/Places.h"
#include "exactboolean/Work.h"
#include "exactswept/Clear.h"
#include "exactswept/Dome.h"
#include "exactswept/Guides.h"
#include "exactswept/Laid.h"
#include "exactswept/Pace.h"
#include "exactswept/Sections.h"
#include "exactswept/Sides.h"
#include "exactswept/Steered.h"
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

const char* const kStartPoint = "the point it starts at";
const char* const kEndPoint = "the point it ends at";

/// Which way a loft goes through two sections, one after the other.
struct Ways {
    const LoftOutline &before, &after;
    Vec3 goes;  ///< from the middle of the one to that of the other

    /// Whether the second goes round the other way than the first, as seen from there.
    bool areTurned() const {
        const Vec3 &one = before.plane().normal(), &other = after.plane().normal();
        const double least = 1e-9 * goes.length();
        if (std::abs(goes.dot(one)) > least && std::abs(goes.dot(other)) > least) {
            return goes.dot(one) * goes.dot(other) < 0.0;
        }
        const double sense = one.dot(other);
        if (std::abs(sense) > 1e-9) return sense < 0.0;
        throw Refusal{"the loft goes from " + before.name() + " to " + after.name() +
                      " along the plane of one of them, not through it"};
    }
};

/// The sections, and before and after them the points that it starts and ends at, each going round
/// the way the loft goes.
std::vector<LoftOutline> sectionsOf(const std::vector<LoftSection>& given, const LoftEnds& ends) {
    std::vector<LoftOutline> sections;
    std::vector<Vec3> middles;
    for (std::size_t k = 0; k < given.size(); ++k) {
        sections.emplace_back(given[k].plane, outlineOf(given[k], numbered(k)), false, numbered(k));
        middles.push_back(given[k].plane.localToWorld(sections.back().centre()));
    }
    double size = 0.0;
    for (std::size_t k = 0; k < sections.size(); ++k) {
        size = std::max({size, sections[k].length(), (middles[k] - middles.front()).length()});
    }
    for (const auto& point : {ends.start, ends.end}) {
        if (point) size = std::max(size, std::hypot(point->height, point->aside.length()));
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
    // Each goes round the way the one before it does, as seen from where the loft goes through
    // both; and what they enclose, all in all, is to come out as more than nothing.
    std::vector<bool> isTurned{false};
    std::vector<Vec3> areas{sections.front().area()};
    double volume = 0.0;
    for (std::size_t k = 0; k + 1 < sections.size(); ++k) {
        const Vec3 goes = middles[k + 1] - middles[k];
        isTurned.push_back(isTurned.back() != Ways{sections[k], sections[k + 1], goes}.areTurned());
        areas.push_back(sections[k + 1].area() * (isTurned.back() ? -1.0 : 1.0));
        volume += 0.5 * (areas[k] + areas[k + 1]).dot(goes);
    }
    // The points are past the first and the last, the way that it goes there; or, where that is
    // along the section, the way that has the loft hold more than nothing.
    const double whole = volume < 0.0 ? -1.0 : 1.0;
    const auto wayAt = [&](std::size_t k) {
        const Vec3& normal = sections[k].plane().normal();
        if (sections.size() == 1) return normal;
        const std::size_t to = std::max<std::size_t>(k, 1);
        const Vec3 goes = middles[to] - middles[to - 1];
        const double through = goes.dot(normal);
        if (std::abs(through) > 1e-9 * goes.length()) return normal * (through < 0.0 ? -1.0 : 1.0);
        return normal * (isTurned[k] ? -whole : whole);
    };
    const auto pointAt = [&](const LoftPoint& point, std::size_t k, double sense,
                             const char* name) {
        const draft::SketchPlane& plane = sections[k].plane();
        if (!(std::abs(point.height) > near)) {
            throw Refusal{std::string(name) + " is in the plane of " + numbered(k) +
                          "; it is to be above or below that"};
        }
        return middles[k] + plane.xAxis() * point.aside.x + plane.yAxis() * point.aside.y +
               wayAt(k) * (sense * point.height);
    };
    std::optional<Vec3> start, end;
    if (ends.start) {
        start = pointAt(*ends.start, 0, -1.0, kStartPoint);
        volume += 0.5 * areas.front().dot(middles.front() - *start);
    }
    if (ends.end) {
        end = pointAt(*ends.end, sections.size() - 1, 1.0, kEndPoint);
        volume += 0.5 * areas.back().dot(*end - middles.back());
    }
    const Vec3 from = start.value_or(middles.front()), to = end.value_or(middles.back());
    if ((to - from).length() <= near) {
        if (start && end) throw Refusal{"the point it ends at is the one that it starts at"};
        throw Refusal{
            "the last section is centred where the first is; a loft runs from one to the other"};
    }
    for (std::size_t k = 0; k < sections.size(); ++k) {
        if (isTurned[k] != (volume < 0.0)) {
            sections[k] = LoftOutline(given[k].plane, sections[k].loop(), true, numbered(k));
        }
    }
    if (start && ends.start) {
        const auto point =
            LoftOutline::pointFrom(sections.front(), *start, ends.start->isRounded, kStartPoint);
        sections.insert(sections.begin(), point);
    }
    if (end && ends.end) {
        sections.push_back(
            LoftOutline::pointFrom(sections.back(), *end, ends.end->isRounded, kEndPoint));
    }
    return sections;
}

/// The loft being put together.
class Build {
public:
    Build(const std::vector<LoftOutline>& sections, const std::vector<Followed>& guides,
          const std::string& feature, const math::ModelTolerance& tolerance)
        : m_guides(guides),
          m_laid(sections, tolerance.linear, heldBy(guides)),
          m_feature(feature),
          m_tolerance(tolerance),
          m_rings(sections.size()) {}

    std::unique_ptr<topo::Solid> straight() {
        const std::size_t last = m_laid.sections().size() - 1;
        const std::vector<Columns> columns = divided(true);
        keepSectionsApart();
        for (std::size_t k = 0; k <= last; ++k) addRing(k);
        for (std::size_t k = 0; k < last; ++k) {
            const std::vector<Column> sides = sidesOf(columns[k]);
            if (const auto tip = roundedAt(k)) {
                const std::size_t foot = *tip == k ? k + 1 : k;
                addDome(foot, *tip, sides, footsAlong(foot, *tip, sides, axisTo(foot, *tip)));
            } else {
                addSides(k, sides, {0.0, 1.0});
            }
        }
        addCaps(last);
        return made();
    }

    std::unique_ptr<topo::Solid> smooth() {
        const std::size_t last = m_laid.sections().size() - 1;
        const Columns columns = divided(false).front();
        keepSectionsApart();
        const std::vector<Column> all = sidesOf(columns);
        // To a rounded point it goes on from what goes through all the others.
        const std::size_t from = roundedAt(0) == std::size_t{0} ? 1 : 0;
        const std::size_t to = roundedAt(last - 1) == last ? last - 1 : last;
        addRing(from);
        if (to != from) {
            addRing(to);
            const std::vector<Column> sides = partsOf(all, from, to);
            addSides(from, sides, heightsOf(from, sides));
        }
        if (from != 0) addSmoothDome(1, 0, from, to, all);
        if (to != last) addSmoothDome(to, last, from, to, all);
        addCaps(last);
        return made();
    }

private:
    /// The point that the loft comes round to between the section @p level and the next, if it
    /// does. Guides tell themselves how it comes to one.
    std::optional<std::size_t> roundedAt(std::size_t level) const {
        if (!m_guides.empty()) return std::nullopt;
        for (const std::size_t at : {level, level + 1}) {
            if (m_laid.sections()[at].isRounded()) return at;
        }
        return std::nullopt;
    }

    static std::vector<Held> heldBy(const std::vector<Followed>& guides) {
        std::vector<Held> held;
        held.reserve(guides.size());
        for (const Followed& guide : guides) {
            held.push_back({guide.places, std::vector<bool>(guide.places.size() - 1, false)});
        }
        return held;
    }

    /// The sides between @p columns, each from one of them to the next.
    static std::vector<Column> sidesOf(const Columns& columns) {
        std::vector<Column> sides;
        for (std::size_t i = 0; i < columns.size(); ++i) {
            sides.push_back({columns[i], columns[(i + 1) % columns.size()]});
        }
        return sides;
    }

    /// What @p sides are between the sections @p from and @p to.
    static std::vector<Column> partsOf(const std::vector<Column>& sides, std::size_t from,
                                       std::size_t to) {
        const auto part = [&](const std::vector<double>& places) {
            return std::vector<double>(places.begin() + static_cast<std::ptrdiff_t>(from),
                                       places.begin() + static_cast<std::ptrdiff_t>(to) + 1);
        };
        std::vector<Column> parts;
        parts.reserve(sides.size());
        for (const Column& side : sides) parts.push_back({part(side.from), part(side.to)});
        return parts;
    }

    /// The columns between each section and the next, where the loft @p goesStraight there, and
    /// else those through them all; once the sides are divided along every guide that does not go
    /// along one evenly.
    std::vector<Columns> divided(bool goesStraight) {
        const std::vector<LoftOutline> sections = m_laid.sections();
        std::vector<Held> held = m_laid.held();
        for (;;) {
            m_laid = Laid(sections, m_tolerance.linear, held);
            std::vector<Columns> columns =
                goesStraight ? m_laid.join() : std::vector<Columns>{m_laid.joinAll()};
            if (m_guides.empty()) return columns;
            bool isDone = true;
            for (std::size_t level = 0; level < columns.size(); ++level) {
                const Span span = spanOf(level, std::vector<double>(columns[level].front().size()));
                for (const std::size_t j : strayFrom(span, sidesOf(columns[level]), m_tolerance)) {
                    held[static_cast<std::size_t>(span.guides[j] - m_guides.data())]
                        .divides[level] = true;
                    isDone = false;
                }
            }
            if (isDone) return columns;
        }
    }

    /// The sections from @p level on that are as far along as @p heights, and the guides.
    Span spanOf(std::size_t level, std::vector<double> heights) const {
        Span span{m_laid.sections(), level, std::move(heights), {}};
        for (const Followed& guide : m_guides) span.guides.push_back(&guide);
        std::sort(span.guides.begin(), span.guides.end(),
                  [&](const Followed* a, const Followed* b) {
                      return a->places[level] < b->places[level];
                  });
        return span;
    }

    /// The solid, sound and clear of itself.
    std::unique_ptr<topo::Solid> made() const {
        try {
            return clearOfItself(m_body, m_tolerance);
        } catch (const RunsIntoItself& it) {
            std::string where;
            if (const auto level = m_levels.find(it.face); level != m_levels.end()) {
                const auto& sections = m_laid.sections();
                where = " between " + sections[level->second].name() + " and " +
                        sections[level->second + 1].name();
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
            if (one.isPoint() || next.isPoint()) continue;
            const auto goesWith = [&](double place) {
                return across(m_laid.between(k), wrapped(place), 0);
            };
            const auto apart = [&](double place) {
                return one.placeAt(place).distanceTo(next.placeAt(goesWith(place)));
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
                    throw Refusal{one.name() + " and " + next.name() +
                                  " meet; a loft joins sections that are apart"};
                }
            }
        }
    }

    Refusal tooNarrowAt(std::size_t section) const {
        return {"a side of it would be too narrow at " + m_laid.sections()[section].name()};
    }

    /// A corner or an edge of the body by where it is on its section. A point is one corner, there
    /// for each of its marks, and has no edges; round one with no corner next to it, the seam that
    /// the side is given has it.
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

    /// Where the corner at a mark is; of a point, on the outline that this is.
    Vec3 placeOf(std::size_t section, std::size_t mark) const {
        const LoftOutline& on = m_laid.sections()[section];
        // At a corner it is where the outline has that, which its curves may miss.
        const auto corner = cornerAt(section, mark);
        return on.plane().localToWorld(corner ? on.loop().curves[*corner].start
                                              : on.at(m_laid.marksOf(section)[mark]));
    }

    /// How far the curves that meet at a mark miss it.
    double gapAt(std::size_t section, std::size_t mark) const {
        if (m_laid.sections()[section].isPoint()) return 0.0;
        const auto corner = cornerAt(section, mark);
        return corner ? cornerGap(m_laid.sections()[section].loop(), *corner) : 0.0;
    }

    void addRing(std::size_t section) {
        const LoftOutline& on = m_laid.sections()[section];
        const std::vector<double>& marks = m_laid.marksOf(section);
        const std::size_t n = marks.size();
        Ring& ring = m_rings[section];
        if (on.isPoint()) return;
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

    /// The corner that the point @p section is, where edges come to it.
    void addPoint(std::size_t section) {
        const LoftOutline& on = m_laid.sections()[section];
        if (!on.isPoint()) return;
        const int corner = m_body.corner(on.placeAt(0.0));
        m_rings[section].corners.assign(m_laid.marksOf(section).size(), corner);
    }

    /// The edges of @p section from @p from on to @p to, in order: all of them where that is the
    /// same place. None at a point.
    std::vector<Body::Way> waysAlong(std::size_t section, double from, double to) const {
        if (m_laid.sections()[section].isPoint()) return {};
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

    /// How far each section that @p sides are on is along the loft, of which the first is @p level:
    /// as far from the one before it as their places are from what they go with there, all in all.
    std::vector<double> heightsOf(std::size_t level, const std::vector<Column>& sides) const {
        const auto& sections = m_laid.sections();
        std::vector<double> heights{0.0};
        for (std::size_t k = 0; k + 1 < sides.front().from.size(); ++k) {
            double sum = 0.0;
            for (const Column& side : sides) {
                constexpr int kPlaces = 4;
                for (int i = 0; i < kPlaces; ++i) {
                    const auto at = [&](std::size_t on) {
                        const double from = side.from[on];
                        const double place = from + (past(from, side.to[on]) - from) * i / kPlaces;
                        return sections[level + on].placeAt(place);
                    };
                    sum += (at(k + 1) - at(k)).length();
                }
            }
            heights.push_back(heights.back() + sum);
        }
        for (double& height : heights) height /= heights.back();
        return heights;
    }

    /// Where the corners of @p column are, from the section @p level on, as control points; and the
    /// most that the curves which meet at one miss it.
    std::vector<Weighted> cornersOf(std::size_t level, const std::vector<double>& column,
                                    double& gap) const {
        std::vector<Weighted> places;
        for (std::size_t k = 0; k < column.size(); ++k) {
            const LoftOutline& on = m_laid.sections()[level + k];
            const std::size_t mark = markAt(level + k, column[k]);
            places.push_back(
                weighted(on.isPoint() ? on.placeAt(column[k]) : placeOf(level + k, mark), 1.0));
            gap = std::max(gap, gapAt(level + k, mark));
        }
        return places;
    }

    /// The edge from section @p level's place to that of the last section that @p column is on, as
    /// @p through goes.
    Stretch riser(std::size_t level, const std::vector<double>& column,
                  const Through& through) const {
        double gap = 0.0;
        std::vector<Weighted> places = cornersOf(level, column, gap);
        if (column.size() == 2) {
            const Vec3 from = pointOf(places.front()), by = pointOf(places.back()) - from;
            return {std::make_shared<geo::LineCurve>(from, by), 0.0, by.length(), gap};
        }
        // A curve through several sections may miss by more between them than at them.
        return curveOf(through.controls(std::move(places)), through.knots(), through.degree(),
                       2.0 * gap);
    }

    /// The same edge where guides steer the sides: @p controls on what these go up on.
    Stretch steeredRiser(std::size_t level, const std::vector<double>& column,
                         const std::vector<Weighted>& controls, const Through& through) const {
        double gap = 0.0;
        for (std::size_t k = 0; k < column.size(); ++k) {
            gap = std::max(gap, gapAt(level + k, markAt(level + k, column[k])));
        }
        return curveOf(controls, through.knots(), through.degree(), 2.0 * gap);
    }

    static Stretch curveOf(const std::vector<Weighted>& controls, const std::vector<double>& knots,
                           int degree, double tolerance) {
        std::vector<Vec3> points;
        std::vector<double> weights;
        for (const Weighted& at : controls) {
            points.push_back(pointOf(at));
            weights.push_back(at[3]);
        }
        return {
            std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights), knots, degree),
            0.0, 1.0, tolerance};
    }

    /// The @p sides as the guides steer them; none where there are no guides, or they run where
    /// the sides go without them.
    std::optional<SteeredSides> steered(std::size_t level, const std::vector<Column>& sides,
                                        const std::vector<double>& heights) const {
        if (m_guides.empty()) return std::nullopt;
        std::vector<std::vector<Vec3>> corners;
        for (const Column& side : sides) {
            std::vector<Vec3>& places = corners.emplace_back();
            for (std::size_t k = 0; k < side.from.size(); ++k) {
                places.push_back(placeOf(level + k, markAt(level + k, side.from[k])));
            }
        }
        SteeredSides made = steeredThrough(spanOf(level, heights), sides, corners, m_tolerance);
        if (made.isIdle) return std::nullopt;
        return made;
    }

    /// The parts of the sections from @p level on that @p side is on.
    std::vector<Reach> partsAlong(std::size_t level, const Column& side) const {
        std::vector<Reach> parts;
        for (std::size_t k = 0; k < side.from.size(); ++k) {
            const LoftOutline& section = m_laid.sections()[level + k];
            Reach part = partOf(section, side.from[k], past(side.from[k], side.to[k]));
            if (section.isPoint()) part = drawnTo(std::move(part), section.placeAt(0.0));
            parts.push_back(std::move(part));
        }
        return parts;
    }

    /// The sides between @p level and the last section that they are on, as far up as @p heights at
    /// each.
    void addSides(std::size_t level, const std::vector<Column>& sides,
                  const std::vector<double>& heights) {
        keepWide(level, sides);
        const std::optional<SteeredSides> steer = steered(level, sides, heights);
        const Through through(heights);
        addFaces(
            level, sides,
            [&](std::size_t i) {
                return steer ? steeredRiser(level, sides[i].from, steer->edges[i], *steer->through)
                             : riser(level, sides[i].from, through);
            },
            [&](std::size_t i) -> std::optional<SweptSide> {
                if (steer) return SweptSide{steer->sides[i]};
                return sideThrough(partsAlong(level, sides[i]), through, m_tolerance);
            });
    }

    /// What a dome stands on: of each side, and of the corner that each starts at.
    struct Foots {
        std::vector<Foot> sides, corners;
        std::vector<Along> rounds;  ///< how the places of each side's count
        double far = 1.0;           ///< see Dome
    };

    /// The way from the middle of the section @p foot to the point @p tip.
    Vec3 axisTo(std::size_t foot, std::size_t tip) const {
        const LoftOutline& on = m_laid.sections()[foot];
        return m_laid.sections()[tip].placeAt(0.0) - on.plane().localToWorld(on.centre());
    }

    /// Those of a dome to the point @p tip that sets out by @p way all over the section @p foot.
    Foots footsAlong(std::size_t foot, std::size_t tip, const std::vector<Column>& sides,
                     const Vec3& way) const {
        const auto comesTo = [&](std::vector<Weighted> at) {
            std::vector<Weighted> from = at;
            for (Weighted& one : from) one = weighted(pointOf(one) - way, one[3]);
            return Foot{std::move(at), std::move(from)};
        };
        const std::size_t k = foot < tip ? 0 : 1;
        Foots foots;
        for (const Column& side : sides) {
            std::optional<Rows> rows =
                rowsThrough({partsAlong(std::min(foot, tip), side)[k]}, false);
            if (!rows) throw tooUneven();
            foots.sides.push_back(comesTo(std::move(rows->of.front())));
            foots.rounds.push_back({std::move(rows->knots), rows->degree});
            foots.corners.push_back(
                comesTo({weighted(placeOf(foot, markAt(foot, side.from[k])), 1.0)}));
        }
        return foots;
    }

    /// Those of one that goes on from @p sides, which go up from the section @p from through all
    /// that they are on, and end or start at @p foot; none where the point @p tip is not past that.
    std::optional<Foots> footsAfter(std::size_t foot, std::size_t tip, std::size_t from,
                                    const std::vector<Column>& sides) const {
        const bool isUp = foot < tip;
        const auto footOf = [&](const std::vector<std::vector<Weighted>>& columns) {
            Foot at;
            for (const auto& column : columns) {
                const std::size_t n = column.size();
                at.at.push_back(isUp ? column.back() : column.front());
                at.from.push_back(isUp ? column[n - 2] : column[1]);
            }
            return at;
        };
        const Vec3& normal = m_laid.sections()[foot].plane().normal();
        const Through through(heightsOf(from, sides));
        Foots foots;
        double by = 0.0, count = 0.0, gap = 0.0;
        for (const Column& side : sides) {
            std::optional<SideNet> net = netThrough(partsAlong(from, side), through);
            if (!net) throw tooUneven();
            foots.sides.push_back(footOf(net->columns));
            foots.rounds.push_back(std::move(net->round));
            foots.corners.push_back(footOf({through.controls(cornersOf(from, side.from, gap))}));
            const Foot& at = foots.sides.back();
            for (std::size_t i = 0; i < at.at.size(); ++i) {
                by += (pointOf(at.at[i]) - pointOf(at.from[i])).dot(normal);
                count += 1.0;
            }
        }
        foots.far = axisTo(foot, tip).dot(normal) * count / by;
        if (!(foots.far > 0.0) || !std::isfinite(foots.far)) return std::nullopt;
        return foots;
    }

    /// The dome from the section @p foot to the point @p tip of a loft that goes smoothly from the
    /// section @p from to @p to, all of which @p all are on: with no crease at its foot, unless it
    /// goes back into the loft there.
    void addSmoothDome(std::size_t foot, std::size_t tip, std::size_t from, std::size_t to,
                       const std::vector<Column>& all) {
        const std::vector<Column> sides = partsOf(all, std::min(foot, tip), std::max(foot, tip));
        std::optional<Foots> foots;
        Vec3 way = axisTo(foot, tip);
        if (from != to) {
            foots = footsAfter(foot, tip, from, partsOf(all, from, to));
        } else if (m_laid.sections().size() == 3) {
            // A dome on either side of the only section: both go along the line between their tops.
            const auto& sections = m_laid.sections();
            const Vec3 line = sections[tip].placeAt(0.0) - sections[2 - tip].placeAt(0.0);
            const Vec3& normal = sections[foot].plane().normal();
            const double by = way.dot(normal) / line.dot(normal);
            if (by > 0.0 && by < 1.0) way = line * by;
        }
        if (!foots) foots = footsAlong(foot, tip, sides, way);
        addDome(foot, tip, sides, *foots);
    }

    /// The dome from the section @p foot to the point @p tip, on @p foots.
    void addDome(std::size_t foot, std::size_t tip, const std::vector<Column>& sides,
                 const Foots& foots) {
        const std::size_t level = std::min(foot, tip), k = foot < tip ? 0 : 1;
        keepWide(level, sides);
        const LoftOutline& on = m_laid.sections()[foot];
        const Dome dome(m_laid.sections()[tip].placeAt(0.0), on.plane().normal(), foots.far,
                        foot < tip, kSameKind * m_tolerance.linear);
        addFaces(
            level, sides,
            [&](std::size_t i) {
                const double gap = gapAt(foot, markAt(foot, sides[i].from[k]));
                Stretch edge = dome.edgeOver(foots.corners[i], 2.0 * gap);
                if (!edge.curve) throw tooUneven();
                return edge;
            },
            [&](std::size_t i) {
                return dome.sideOver(partsAlong(level, sides[i])[k], foots.sides[i],
                                     foots.rounds[i]);
            });
    }

    static Refusal tooUneven() {
        return {"its curves change too much from one section to the next to go through smoothly"};
    }

    /// Refuses @p sides, from the section @p level on, of which one has nothing between two places
    /// that are one, to within the tolerance.
    void keepWide(std::size_t level, const std::vector<Column>& sides) const {
        for (const Column& side : sides) {
            for (std::size_t k = 0; k < side.from.size() && sides.size() > 1; ++k) {
                if (side.from[k] == side.to[k]) throw tooNarrowAt(level + k);
            }
        }
    }

    /// The faces @p sideOf each of @p sides, from the section @p level to the last that they are
    /// on, and the edges between them: @p edgeOf where each starts.
    template <class EdgeOf, class SideOf>
    void addFaces(std::size_t level, const std::vector<Column>& sides, const EdgeOf& edgeOf,
                  const SideOf& sideOf) {
        const std::size_t last = level + sides.front().from.size() - 1;
        // Round between two sections that have no corner, it has no edge that goes up.
        const bool isWhole = sides.size() == 1;
        if (!isWhole) {
            for (const std::size_t end : {level, last}) addPoint(end);
        }
        std::vector<int> up;
        for (std::size_t i = 0; i < sides.size() && !isWhole; ++i) {
            const Column& side = sides[i];
            up.push_back(m_body.edge(edgeOf(i),
                                     m_rings[level].corners[markAt(level, side.from.front())],
                                     m_rings[last].corners[markAt(last, side.from.back())]));
        }
        const std::string stretch = stretchName(level, last);
        const std::vector<std::string> names = namesOf(level, sides, stretch);
        for (std::size_t i = 0; i < sides.size(); ++i) {
            stopIfCancelled();
            const Column& side = sides[i];
            const std::optional<SweptSide> on = sideOf(i);
            if (!on) throw tooUneven();
            const int face = m_body.face(on->surface, on->reversed, names[i]);
            if (!stretch.empty()) m_levels.emplace(names[i], level);
            std::vector<Body::Way> foot = waysAlong(level, side.from.front(), side.to.front());
            std::vector<Body::Way> top = back(waysAlong(last, side.from.back(), side.to.back()));
            if (isWhole) {
                // Round to a point there is one loop, which the seam goes from to that.
                if (!foot.empty()) m_body.loop(face, std::move(foot));
                if (!top.empty()) m_body.loop(face, std::move(top));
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
            if (on.isPoint()) continue;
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

    /// What the stretch between the sections @p level and @p last is called, beside the curve that
    /// each of its sides is of: none where it is all of the loft but the ends that come to a point.
    std::string stretchName(std::size_t level, std::size_t last) const {
        const auto& sections = m_laid.sections();
        const std::size_t first = sections.front().isPoint() ? 1 : 0;
        const std::size_t end = sections.size() - (sections.back().isPoint() ? 2 : 1);
        if (last == level + 1 && level < first) return "start";
        if (last == level + 1 && last > end) return "end";
        if (level <= first && last >= end) return {};
        return std::to_string(level - first);
    }

    /// What each of @p sides is called, which start at the section @p level and are of the
    /// @p stretch from there.
    std::vector<std::string> namesOf(std::size_t level, const std::vector<Column>& sides,
                                     const std::string& stretch) const {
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
            if (!stretch.empty()) name += "/level:" + stretch;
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

    const std::vector<Followed>& m_guides;
    Laid m_laid;
    std::string m_feature;
    math::ModelTolerance m_tolerance;
    Body m_body{false};
    std::vector<Ring> m_rings;
    std::map<std::string, std::size_t> m_levels;  ///< after which section each side starts
};

/// The box round all that goes through @p sections, along @p guides.
math::BoundingBox boxOf(const std::vector<LoftOutline>& sections,
                        const std::vector<Followed>& guides) {
    constexpr int kPlaces = 64;
    math::BoundingBox box;
    for (const LoftOutline& section : sections) {
        for (int i = 0; i < kPlaces; ++i) {
            box.expand(section.placeAt(static_cast<double>(i) / kPlaces));
        }
        for (const double place : section.corners()) box.expand(section.placeAt(place));
    }
    for (const Followed& one : guides) {
        const double from = one.at.front(), by = one.at.back() - from;
        for (int i = 1; i < kPlaces; ++i) box.expand(one.guide.at(from + by * i / kPlaces));
    }
    return box;
}

math::ModelTolerance toleranceOf(const math::BoundingBox& box) {
    return math::ModelTolerance::forExtent(box.min().distanceTo(box.max()));
}

/// The guides that @p given draw, as they go through @p sections. Where the loft @p mayTurn at a
/// section, they may have a corner there.
std::vector<Followed> guidesThrough(const std::vector<LoftGuide>& given,
                                    const std::vector<LoftOutline>& sections, bool mayTurn) {
    const double near = std::max(kSketchJoin, toleranceOf(boxOf(sections, {})).linear);
    std::vector<Followed> guides;
    for (std::size_t i = 0; i < given.size(); ++i) {
        const std::string name = "guide " + std::to_string(i + 1);
        for (Guide& guide : guidesOf(given[i].path, given[i].plane, name)) {
            for (Followed& one : followedThrough(guide, sections, near)) {
                guides.push_back(std::move(one));
            }
        }
    }
    for (const Followed& one : guides) {
        for (const double joint : one.guide.jointsBetween(one.at.front(), one.at.back())) {
            if (turnAt(one.guide, joint) <= kSmoothTurn) continue;
            if (mayTurn && std::find(one.at.begin(), one.at.end(), joint) != one.at.end()) continue;
            throw Refusal{one.guide.name() + " has a corner at " +
                          describePoint(one.guide.at(joint)) +
                          (mayTurn ? ", between two sections" : "") +
                          "; a guide goes on smoothly from one of its curves to the next"};
        }
    }
    keepGuidesApart(guides, sections, near);
    return guides;
}

std::unique_ptr<topo::Solid> lofted(const std::vector<LoftSection>& given, const LoftEnds& ends,
                                    const std::vector<LoftGuide>& along, Between between,
                                    const std::string& feature) {
    if (given.empty() || (given.size() < 2 && !ends.start && !ends.end)) {
        throw Refusal{"a loft needs at least two sections, or one and a point"};
    }
    const std::vector<LoftOutline> sections = sectionsOf(given, ends);
    // Through two sections either way is the same.
    const bool isStraight = between == Between::Straight || sections.size() == 2;
    const auto build = [&](bool goesStraight) {
        const std::vector<Followed> guides =
            guidesThrough(along, sections, goesStraight && sections.size() > 2);
        Build body(sections, guides, feature, toleranceOf(boxOf(sections, guides)));
        return goesStraight ? body.straight() : body.smooth();
    };
    if (isStraight) return build(true);
    const auto isStraightMade = [&] {
        try {
            return build(true) != nullptr;
        } catch (const Refusal&) {
            return false;
        }
    };
    try {
        return build(false);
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
    return loft(sections, std::vector<LoftGuide>{}, between, feature, reason);
}

std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections,
                                  const std::vector<LoftGuide>& guides, Between between,
                                  const std::string& feature, std::string* reason) {
    return loft(sections, LoftEnds{}, guides, between, feature, reason);
}

std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections, const LoftEnds& ends,
                                  const std::vector<LoftGuide>& guides, Between between,
                                  const std::string& feature, std::string* reason) {
    std::string why;
    try {
        return lofted(sections, ends, guides, between, feature);
    } catch (const Refusal& refusal) {
        why = refusal.why;
    } catch (const std::exception& e) {
        why = std::string("the loft could not be built: ") + e.what();
    }
    if (reason) *reason = std::move(why);
    return nullptr;
}

}  // namespace hz::model::exact
