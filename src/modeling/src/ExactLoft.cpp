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
        const std::size_t levels = m_laid.sections().size() - 1;
        const std::vector<Columns> columns = divided(true);
        keepSectionsApart();
        for (std::size_t k = 0; k <= levels; ++k) addRing(k);
        for (std::size_t k = 0; k < levels; ++k) {
            addSides(k, sidesOf(columns[k]), {0.0, 1.0}, levels > 1);
        }
        addCaps(levels);
        return made();
    }

    std::unique_ptr<topo::Solid> smooth() {
        const std::size_t last = m_laid.sections().size() - 1;
        const Columns columns = divided(false).front();
        keepSectionsApart();
        addRing(0);
        addRing(last);
        const std::vector<Column> sides = sidesOf(columns);
        addSides(0, sides, heightsOf(sides), false);
        addCaps(last);
        return made();
    }

private:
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

    /// The edge from section @p level's place to that of the last section that @p column is on; as
    /// @p steered has it, where guides steer the sides.
    Stretch riser(std::size_t level, const std::vector<double>& column, const Through& through,
                  const std::vector<Weighted>* steered) const {
        std::vector<Weighted> places;
        double gap = 0.0;
        for (std::size_t k = 0; k < column.size(); ++k) {
            const std::size_t mark = markAt(level + k, column[k]);
            places.push_back(weighted(placeOf(level + k, mark), 1.0));
            gap = std::max(gap, gapAt(level + k, mark));
        }
        Stretch along;
        // A curve through several sections may miss by more between them than at them.
        along.tolerance = column.size() > 2 || steered != nullptr ? 2.0 * gap : gap;
        if (column.size() == 2 && steered == nullptr) {
            const Vec3 from = pointOf(places.front());
            const Vec3 by = pointOf(places.back()) - from;
            along.curve = std::make_shared<geo::LineCurve>(from, by);
            along.to = by.length();
            return along;
        }
        std::vector<Vec3> points;
        for (const Weighted& at : steered ? *steered : through.controls(std::move(places))) {
            points.push_back(pointOf(at));
        }
        std::vector<double> weights(points.size(), 1.0);
        along.curve = std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights),
                                                        through.knots(), through.degree());
        along.to = 1.0;
        return along;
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

    void addSides(std::size_t level, const std::vector<Column>& sides,
                  const std::vector<double>& heights, bool isLevelNamed) {
        const auto& sections = m_laid.sections();
        const std::size_t last = level + sides.front().from.size() - 1;
        // Two places that are one, to within the tolerance, have nothing between them.
        for (const Column& side : sides) {
            for (std::size_t k = 0; k < side.from.size() && sides.size() > 1; ++k) {
                if (side.from[k] == side.to[k]) throw tooNarrowAt(level + k);
            }
        }
        const std::optional<SteeredSides> steer = steered(level, sides, heights);
        const Through through = steer ? *steer->through : Through(heights);
        // Round between two sections that have no corner, it has no edge that goes up.
        const bool isWhole = sides.size() == 1;
        std::vector<int> up;
        for (std::size_t i = 0; i < sides.size() && !isWhole; ++i) {
            const Column& side = sides[i];
            const Stretch along =
                riser(level, side.from, through, steer ? &steer->edges[i] : nullptr);
            up.push_back(m_body.edge(along,
                                     m_rings[level].corners[markAt(level, side.from.front())],
                                     m_rings[last].corners[markAt(last, side.from.back())]));
        }
        const std::vector<std::string> names = namesOf(level, sides, isLevelNamed);
        for (std::size_t i = 0; i < sides.size(); ++i) {
            stopIfCancelled();
            const Column& side = sides[i];
            std::optional<SweptSide> on;
            if (steer) {
                on = SweptSide{steer->sides[i]};
            } else {
                std::vector<Reach> parts;
                for (std::size_t k = 0; k < side.from.size(); ++k) {
                    parts.push_back(
                        partOf(sections[level + k], side.from[k], past(side.from[k], side.to[k])));
                }
                on = sideThrough(parts, through, m_tolerance);
            }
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
            box.expand(section.plane().localToWorld(section.at(static_cast<double>(i) / kPlaces)));
        }
        for (const double place : section.corners()) {
            box.expand(section.plane().localToWorld(section.at(place)));
        }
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
            guides.push_back(followedThrough(std::move(guide), sections, near));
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

std::unique_ptr<topo::Solid> lofted(const std::vector<LoftSection>& given,
                                    const std::vector<LoftGuide>& along, Between between,
                                    const std::string& feature) {
    if (given.size() < 2) throw Refusal{"a loft needs at least two sections"};
    const std::vector<LoftOutline> sections = sectionsOf(given);
    // Through two sections either way is the same.
    const bool isStraight = between == Between::Straight || given.size() == 2;
    const auto build = [&](bool goesStraight) {
        const std::vector<Followed> guides =
            guidesThrough(along, sections, goesStraight && given.size() > 2);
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
    return loft(sections, {}, between, feature, reason);
}

std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections,
                                  const std::vector<LoftGuide>& guides, Between between,
                                  const std::string& feature, std::string* reason) {
    std::string why;
    try {
        return lofted(sections, guides, between, feature);
    } catch (const Refusal& refusal) {
        why = refusal.why;
    } catch (const std::exception& e) {
        why = std::string("the loft could not be built: ") + e.what();
    }
    if (reason) *reason = std::move(why);
    return nullptr;
}

}  // namespace hz::model::exact
