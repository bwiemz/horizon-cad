#include "Steered.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <utility>

#include "../exactboolean/Places.h"
#include "../exactboolean/Work.h"
#include "Laid.h"
#include "Rows.h"
#include "Sides.h"
#include "horizon/geometry/curves/NurbsCurve.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How far what is between two sections may be from where the guides have it, and how near to that
/// a side is that they leave as it is, of the tolerance.
constexpr double kFits = 0.2, kSame = 0.01;

/// How far on @p to is from @p from round a section; once round where they are one place.
double onwards(double from, double to) {
    const double by = wrapped(to - from);
    return by > 0.0 ? by : 1.0;
}

/// The part of @p side, one of @p span, on the section @p k.
Reach partOn(const Span& span, const Column& side, std::size_t k) {
    const double from = side.from[k], to = side.to[k];
    return partOf(span.section(k), from, to > from ? to : to + 1.0);
}

std::optional<Rows> rowsOf(const Span& span, const Column& side) {
    std::vector<Reach> parts;
    for (std::size_t k = 0; k < span.count(); ++k) parts.push_back(partOn(span, side, k));
    return rowsThrough(parts, true);
}

/// Whether the guide @p guide starts @p side, on every section.
bool startsAt(const Span& span, const Column& side, std::size_t guide) {
    const Followed& one = *span.guides[guide];
    for (std::size_t k = 0; k < span.count(); ++k) {
        if (one.places[span.first + k] != side.from[k]) return false;
    }
    return true;
}

/// Whether it goes along @p side between its ends.
bool isWithin(const Span& span, const Column& side, std::size_t guide) {
    const double place = span.guides[guide]->places[span.first];
    const double by = wrapped(place - side.from.front());
    return by > 0.0 && by < onwards(side.from.front(), side.to.front());
}

/// The parameter of @p row, along which it goes evenly with the others, where @p point is on it.
double parameterOf(const Rows& rows, std::size_t row, const Vec3& point) {
    std::vector<Vec3> points;
    std::vector<double> weights;
    for (const Weighted& at : rows.of[row]) {
        points.push_back(pointOf(at));
        weights.push_back(at[3]);
    }
    const geo::NurbsCurve curve(std::move(points), std::move(weights), rows.knots, rows.degree);
    double at = curve.nearestParameter(point);
    for (int n = 0; n < 4; ++n) {
        const Vec3 run = curve.derivative(at);
        const double step = (point - curve.evaluate(at)).dot(run) / run.dot(run);
        if (!std::isfinite(step)) break;
        at = std::clamp(at + step, 0.0, 1.0);
    }
    return at;
}

/// Where the guide @p guide touches the section @p k; of a point, on the outline that this is.
Vec3 touchOf(const Span& span, std::size_t guide, std::size_t k) {
    const LoftOutline& on = span.section(k);
    return on.plane().localToWorld(on.at(span.guides[guide]->places[span.first + k]));
}

/// What @p rows have, a control point for each, at the parameter @p at.
std::vector<Weighted> acrossAt(const Rows& rows, double at) {
    std::vector<Weighted> across;
    // By inserting it until the row goes through one of its control points there.
    for (const std::vector<Weighted>& points : rows.of) {
        Row row{rows.degree, rows.knots, points};
        const auto [first, last] = std::equal_range(row.knots.begin(), row.knots.end(), at);
        const auto before = static_cast<std::size_t>(first - row.knots.begin());
        const auto more =
            static_cast<std::size_t>(std::max<std::ptrdiff_t>(row.degree - (last - first), 0));
        std::vector<double> knots = row.knots;
        knots.insert(knots.begin() + static_cast<std::ptrdiff_t>(before), more, at);
        across.push_back(onKnots(row, knots).points[before - 1]);
    }
    return across;
}

/// The outline at some height, moved.
struct Move {
    Slice slice;
    Through::Counts counts;    ///< of the sections' control points there
    Vec2 from, to;             ///< the middle of the outline's places, and of the guides'
    Vec2 x, y;                 ///< where a step along each axis goes
    std::vector<Vec2> left;    ///< from where each of the outline's places goes to the guide
    std::optional<Vec3> only;  ///< the point that all of it is at, where the loft comes to one

    Vec2 of(const Vec2& at) const {
        const Vec2 by = at - from;
        return to + x * by.x + y * by.y;
    }
};

/// Where the outline is moved to, as the guides go on.
class Moves {
public:
    Moves(const Span& span, Pace& pace, const std::vector<std::vector<Weighted>>& marks)
        : m_span(span), m_pace(pace) {
        for (std::size_t k = 0; k < span.count(); ++k) m_slices.push_back(slice(k));
        for (std::size_t j = 0; j < span.guides.size(); ++j) {
            std::vector<Weighted> mark, miss, alone;
            for (std::size_t k = 0; k < span.count(); ++k) {
                const Vec2 at = m_slices[k].flat(pointOf(marks[j][k]));
                // At a point it is to be there, which is where the plane has its middle.
                const Vec2 to = span.section(k).isPoint() ? Vec2() : at;
                const Followed& one = *span.guides[j];
                const Vec2 off = m_slices[k].flat(one.guide.at(one.at[span.first + k])) - to;
                mark.push_back(weighted({at.x, at.y, 0.0}, marks[j][k][3]));
                alone.push_back(weighted({to.x, to.y, 0.0}, marks[j][k][3]));
                miss.push_back(weighted({off.x, off.y, 0.0}, 1.0));
            }
            m_marks.push_back(pace.between().controls(std::move(mark)));
            m_alone.push_back(pace.between().controls(std::move(alone)));
            m_misses.push_back(pace.between().controls(std::move(miss)));
        }
        weigh();
    }

    /// The plane of the section @p k as Pace has it.
    const Slice& sliceOf(std::size_t k) const { return m_slices[k]; }

    Move at(double along) {
        const Pace::State& state = m_pace.at(along);
        Move move;
        move.slice = m_pace.sliceAt(state.height);
        move.counts = m_pace.between().countsAt(state.height);
        std::vector<Vec2> ours, theirs;
        for (std::size_t j = 0; j < m_marks.size(); ++j) {
            const Vec3 mark = pointOf(move.counts.of(m_marks[j]));
            const Vec3 miss = pointOf(move.counts.of(m_misses[j]));
            ours.emplace_back(mark.x, mark.y);
            theirs.push_back(move.slice.flat(m_span.guides[j]->guide.at(state.at[j])) -
                             Vec2(miss.x, miss.y));
        }
        // The figure through the outline's places, moved to where the guides are as nearly as it
        // can be (least squares).
        const Figure figure(ours);
        const auto n = static_cast<double>(ours.size());
        Vec2 to;
        for (const Vec2& at : theirs) to += at / n;
        double with = 0.0, aside = 0.0;
        double xx = 0.0, xy = 0.0, yx = 0.0, yy = 0.0;  // how far x goes for a step along x, ...
        for (std::size_t j = 0; j < ours.size(); ++j) {
            const Vec2 a = ours[j] - figure.middle, b = theirs[j] - to;
            with += a.dot(b);
            aside += a.cross(b);
            xx += b.x * a.x;
            xy += b.x * a.y;
            yx += b.y * a.x;
            yy += b.y * a.y;
        }
        move.from = figure.middle;
        move.to = to;
        const double turned = (1.0 - m_stretched) * m_turned;
        const double still = (1.0 - m_stretched) * (1.0 - m_turned);
        double large = 1.0;
        if (comesToPoint()) {
            // As large as it is about its middle where that suits the guides best.
            double along = 0.0, all = 0.0;
            for (std::size_t j = 0; j < ours.size(); ++j) {
                along += ours[j].dot(theirs[j]);
                all += ours[j].dot(ours[j]);
            }
            keepUp(all, m_reach);
            large = along / all;
            move.to = to * (1.0 - still) + figure.middle * (still * large);
        }
        move.x = Vec2(still * large, 0.0);
        move.y = Vec2(0.0, still * large);
        if (turned > 0.0) {
            keepUp(figure.size, m_size);
            const Vec2 by = Vec2(with, aside) * (turned / figure.size);
            move.x += by;
            move.y += Vec2(-by.y, by.x);
        }
        if (m_stretched > 0.0) {
            keepUp(figure.breadth(), m_breadth);
            const double by = m_stretched / figure.spread();
            move.x += Vec2(xx * figure.yy - xy * figure.xy, yx * figure.yy - yy * figure.xy) * by;
            move.y += Vec2(xy * figure.xx - xx * figure.xy, yy * figure.xx - yx * figure.xy) * by;
        }
        for (std::size_t j = 0; j < ours.size(); ++j) {
            move.left.push_back(theirs[j] - move.of(ours[j]));
        }
        const std::size_t end = along > 0.5 ? m_span.count() - 1 : 0;
        const LoftOutline& on = m_span.section(end);
        if (on.isPoint() && along == m_pace.sections()[end]) move.only = on.placeAt(0.0);
        return move;
    }

    /// Whether the guides are where a loft without them has them at every height, and nothing
    /// turns.
    bool areIdle(double near) {
        if (!m_pace.isParallel()) return false;
        return everywhere([&](double along) {
            const Pace::State& state = m_pace.at(along);
            const Slice slice = m_pace.sliceAt(state.height);
            const Through::Counts counts = m_pace.between().countsAt(state.height);
            for (std::size_t j = 0; j < m_alone.size(); ++j) {
                const Vec3 mark = pointOf(counts.of(m_alone[j]));
                const Vec3 miss = pointOf(counts.of(m_misses[j]));
                const Vec2 off = slice.flat(m_span.guides[j]->guide.at(state.at[j])) -
                                 Vec2(mark.x + miss.x, mark.y + miss.y);
                if (off.length() > near) return false;
            }
            return true;
        });
    }

    /// Whether the outline is moved to the guides as a whole, with nothing left to share out.
    bool areAllMoved(double near) {
        return everywhere([&](double along) {
            const Move move = at(along);
            return std::all_of(move.left.begin(), move.left.end(),
                               [&](const Vec2& by) { return by.length() <= near; });
        });
    }

private:
    /// Places as they lie about their middle.
    struct Figure {
        Vec2 middle;
        double xx = 0.0, xy = 0.0, yy = 0.0;
        double size = 0.0;

        explicit Figure(const std::vector<Vec2>& places) {
            for (const Vec2& at : places) middle += at / static_cast<double>(places.size());
            for (const Vec2& at : places) {
                const Vec2 by = at - middle;
                xx += by.x * by.x;
                xy += by.x * by.y;
                yy += by.y * by.y;
            }
            size = xx + yy;
        }
        double spread() const { return xx * yy - xy * xy; }
        /// How large they are the way that they are narrowest, as @c size is.
        double breadth() const { return size > 0.0 ? spread() / size : 0.0; }
    };

    Slice slice(std::size_t k) const { return m_pace.sliceAt(m_span.heights[k]); }

    bool comesToPoint() const {
        return m_span.section(0).isPoint() || m_span.section(m_span.count() - 1).isPoint();
    }

    /// Refuses an outline whose places come to nearly nothing between the sections: @p size, where
    /// they are @p least on them.
    static void keepUp(double size, double least) {
        if (size > 1e-4 * least) return;
        throw Refusal{
            "its guides turn the sections too far, or bring them to nothing, from one to the next; "
            "it needs another between them"};
    }

    template <class IsSo>
    bool everywhere(const IsSo& isSo) {
        constexpr int kPlaces = 48;
        for (int i = 1; i < kPlaces; ++i) {
            if (!isSo(static_cast<double>(i) / kPlaces)) return false;
        }
        return true;
    }

    /// How far the guides turn and stretch the outline: in full where nothing of it is moved by
    /// much more than they are, and less where it would be, down to not at all.
    void weigh() {
        const std::size_t n = m_marks.size();
        double turned = 0.0, stretched = 0.0;
        m_size = m_breadth = m_reach = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < m_span.count(); ++k) {
            const LoftOutline& section = m_span.section(k);
            std::vector<Vec2> marks;
            for (std::size_t j = 0; j < n; ++j) {
                marks.push_back(m_slices[k].flat(touchOf(m_span, j, k)));
            }
            const Figure figure(marks);
            double reach = 0.0;
            for (const Vec2& mark : marks) reach += mark.dot(mark);
            m_reach = std::min(m_reach, reach);
            m_size = std::min(m_size, figure.size);
            m_breadth = std::min(m_breadth, figure.breadth());
            constexpr int kPlaces = 64;
            std::vector<double> places = section.corners();
            for (int i = 0; i < kPlaces; ++i) places.push_back(static_cast<double>(i) / kPlaces);
            for (const double place : places) {
                const Vec2 at = m_slices[k].flat(section.plane().localToWorld(section.at(place))) -
                                figure.middle;
                // How much each guide's step counts for its own.
                double byTurn = 0.0, byStretch = 0.0;
                const double all = 1.0 / static_cast<double>(n);
                for (const Vec2& mark : marks) {
                    const Vec2 by = mark - figure.middle;
                    byTurn +=
                        Vec2(all + at.dot(by) / figure.size, at.cross(by) / figure.size).length();
                    const Vec2 to(figure.yy * by.x - figure.xy * by.y,
                                  figure.xx * by.y - figure.xy * by.x);
                    byStretch += std::abs(all + at.dot(to) / figure.spread());
                }
                turned = std::max(turned, byTurn);
                stretched = std::max(stretched, byStretch);
            }
        }
        // Three times it is where three guides are at corners of a rectangle, for the fourth.
        constexpr double kInFull = 3.5, kNotAtAll = 5.5;
        const auto much = [&](double most) {
            return std::clamp((kNotAtAll - most) / (kNotAtAll - kInFull), 0.0, 1.0);
        };
        if (n > 1) m_turned = much(turned);
        if (n > 2 && std::isfinite(stretched)) m_stretched = much(stretched);
    }

    const Span& m_span;
    Pace& m_pace;
    std::vector<Slice> m_slices;
    /// Where the outline has the guides, and by how much they miss it on the sections; and where a
    /// loft without them does, which is the same but where it comes to a point.
    std::vector<std::vector<Weighted>> m_marks, m_misses, m_alone;
    /// How much of how two guides would move the outline it is moved by, and of how three would.
    double m_turned = 0.0, m_stretched = 0.0;
    /// Of the guides' places, the least on any section; and how far they are from its middle.
    double m_size = 0.0, m_breadth = 0.0, m_reach = 0.0;
};

/// How far a control point is moved by what is left at one guide, and at the next one round.
struct Share {
    std::size_t one = 0, next = 0;
    double by = 0.0;  ///< how much of it by the next one's
};

/// Control points as they go up between the sections.
struct Net {
    std::vector<std::vector<Weighted>> base;  ///< each one over the sections' heights, on its plane
    std::vector<Share> shares;                ///< and what it has of what is left
    /// How each goes on from the first section, and back from the last.
    std::vector<std::array<Weighted, 2>> rates;
    std::vector<std::vector<Weighted>> made;  ///< and over the heights of the sides
};

/// Which of what is left the outline has where the sections have @p places, one for each.
Share shareAt(const Span& span, const std::vector<double>& places) {
    const std::size_t n = span.guides.size();
    const auto on = [&](std::size_t j, std::size_t k) {
        return span.guides[j]->places[span.first + k];
    };
    for (std::size_t j = 0; j < n; ++j) {
        const std::size_t next = (j + 1) % n;
        const double by = wrapped(places.front() - on(j, 0));
        if (by == 0.0) return {j, next, 0.0};
        if (by >= onwards(on(j, 0), on(next, 0))) continue;
        Share share{j, next, 0.0};
        for (std::size_t k = 0; k < places.size(); ++k) {
            const double part = wrapped(places[k] - on(j, k)) / onwards(on(j, k), on(next, k));
            share.by += std::min(part, 1.0) / static_cast<double>(places.size());
        }
        return share;
    }
    return {};
}

/// A place along a side from which what is left is shared out to the next such place: its ends, and
/// the guides that go along it. Where the outline goes on there as it came, so does the share.
struct Node {
    double at = 0.0;
    Share share;
    bool isSharp = false;
};

/// The rows of a side with control points enough for a share that is as smooth as they are: of
/// degree 3 or more, and one of them at each of @p nodes.
Rows divided(const Rows& rows, const std::vector<Node>& nodes) {
    Rows made;
    for (const std::vector<Weighted>& points : rows.of) {
        Row row{rows.degree, rows.knots, points};
        while (row.degree < 3) row = raised(row);
        std::vector<double> knots = row.knots;
        for (std::size_t i = 1; i + 1 < nodes.size(); ++i) {
            const auto [first, last] = std::equal_range(knots.begin(), knots.end(), nodes[i].at);
            const auto more = std::max<std::ptrdiff_t>(row.degree - (last - first), 0);
            knots.insert(first, static_cast<std::size_t>(more), nodes[i].at);
        }
        row = onKnots(row, knots);
        made.degree = row.degree;
        made.knots = std::move(row.knots);
        made.of.push_back(std::move(row.points));
    }
    return made;
}

/// The share of each control point of @p rows between @p nodes, which each have one there.
std::vector<Share> sharesOf(const Rows& rows, const std::vector<Node>& nodes) {
    const auto p = static_cast<std::size_t>(rows.degree);
    const std::size_t n = rows.of.front().size();
    // Where each control point counts for the most.
    std::vector<double> places(n);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t r = 1; r <= p; ++r) places[i] += rows.knots[i + r] / rows.degree;
    }
    const auto isCorner = [&](std::size_t i) {
        return i == 0 || i + 1 == n || rows.knots[i + 1] == rows.knots[i + p];
    };
    std::vector<Share> shares(n);
    std::size_t first = 0;
    for (std::size_t s = 0; s + 1 < nodes.size(); ++s) {
        const Node &from = nodes[s], &to = nodes[s + 1];
        std::size_t last = first + 1;
        while (last + 1 < n && !(isCorner(last) && rows.knots[last + 1] == to.at)) ++last;
        // The next guide has all of its own.
        const double end = to.share.one == from.share.one ? to.share.by : 1.0;
        std::vector<double> parts;
        for (std::size_t i = first; i <= last; ++i) {
            const double x = std::clamp((places[i] - from.at) / (to.at - from.at), 0.0, 1.0);
            double part = x;
            if (!from.isSharp && !to.isSharp) part = x * x * (3.0 - 2.0 * x);
            if (!from.isSharp && to.isSharp) part = x * x;
            if (from.isSharp && !to.isSharp) part = x * (2.0 - x);
            parts.push_back(part);
        }
        parts.front() = 0.0;
        parts.back() = 1.0;
        if (!from.isSharp) parts[1] = 0.0;
        if (!to.isSharp) parts[parts.size() - 2] = 1.0;
        // Where one piece of the rows meets the next in one of their control points, that is on a
        // line between those beside it, as far along as on this.
        for (std::size_t i = first + 1; i < last; ++i) {
            if (!isCorner(i)) continue;
            double along = 0.0;
            for (const std::vector<Weighted>& points : rows.of) {
                const double before = pointOf(points[i - 1]).distanceTo(pointOf(points[i]));
                const double after = pointOf(points[i]).distanceTo(pointOf(points[i + 1]));
                along += before / (before + after) / static_cast<double>(rows.of.size());
            }
            const std::size_t at = i - first;
            parts[at] = (1.0 - along) * parts[at - 1] + along * parts[at + 1];
        }
        for (std::size_t i = first; i <= last; ++i) {
            shares[i] = {from.share.one, from.share.next,
                         from.share.by + (end - from.share.by) * parts[i - first]};
        }
        first = last;
    }
    return shares;
}

/// The sides as they are put together.
class Steering {
public:
    Steering(const Span& span, const std::vector<Column>& sides,
             const std::vector<std::vector<Vec3>>& corners, const math::ModelTolerance& tolerance)
        : m_span(span),
          m_sides(sides),
          m_corners(corners),
          m_near(tolerance.linear),
          m_pace(span) {}

    SteeredSides made() {
        std::vector<Rows> rows;
        for (const Column& side : m_sides) {
            std::optional<Rows> along = rowsOf(m_span, side);
            if (!along) {
                throw Refusal{
                    "its curves change too much from one section to the next to go through "
                    "smoothly"};
            }
            rows.push_back(std::move(*along));
        }
        // Where the outline has each guide, as its control points do: so what it is between the
        // sections there is what the sides are.
        std::vector<std::vector<Weighted>> marks(m_span.guides.size());
        std::vector<std::vector<Node>> nodes;
        for (std::size_t i = 0; i < m_sides.size(); ++i)
            nodes.push_back(nodesOf(i, rows[i], marks));

        Moves moves(m_span, m_pace, marks);
        SteeredSides made;
        made.isIdle = moves.areIdle(kSame * m_near);
        if (made.isIdle) return made;
        const bool isShared = !moves.areAllMoved(0.1 * kSame * m_near);
        std::vector<Net> nets;
        for (std::size_t i = 0; i < m_sides.size(); ++i) {
            if (isShared && !std::all_of(nodes[i].begin(), nodes[i].end(),
                                         [](const Node& node) { return node.isSharp; })) {
                rows[i] = divided(rows[i], nodes[i]);
            }
            Net& side = nets.emplace_back();
            side.shares = isShared ? sharesOf(rows[i], nodes[i])
                                   : std::vector<Share>(rows[i].of.front().size());
            side.base.resize(side.shares.size());
            for (std::size_t c = 0; c < side.base.size(); ++c) {
                for (std::size_t k = 0; k < m_span.count(); ++k) {
                    side.base[c].push_back(onSlice(moves.sliceOf(k), rows[i].of[k][c]));
                }
                side.base[c] = m_pace.between().controls(std::move(side.base[c]));
            }
            Net& edge = nets.emplace_back();
            edge.shares = {isShared ? nodes[i].front().share : Share{}};
            for (std::size_t k = 0; k < m_span.count(); ++k) {
                if (k == 0) edge.base.emplace_back();
                edge.base[0].push_back(onSlice(moves.sliceOf(k), weighted(m_corners[i][k], 1.0)));
            }
            edge.base[0] = m_pace.between().controls(std::move(edge.base[0]));
        }
        made.through = fit(nets, moves);
        for (std::size_t i = 0; i < m_sides.size(); ++i) {
            made.sides.push_back(surfaceOf(nets[2 * i], rows[i], isStraight(i), *made.through));
            made.edges.push_back(std::move(nets[2 * i + 1].made.front()));
        }
        return made;
    }

private:
    /// Where @p at, a control point on a section, is on its plane.
    static Weighted onSlice(const Slice& slice, const Weighted& at) {
        const Vec2 flat = slice.flat(pointOf(at));
        return weighted({flat.x, flat.y, 0.0}, at[3]);
    }

    /// Whether the side @p i is a line on every section.
    bool isStraight(std::size_t i) const {
        for (std::size_t k = 0; k < m_span.count(); ++k) {
            if (!partOn(m_span, m_sides[i], k).isStraight()) return false;
        }
        return true;
    }

    bool isSharp(const std::vector<double>& places) const {
        for (std::size_t k = 0; k < m_span.count(); ++k) {
            if (m_span.section(k).isSharpAt(places[k])) return true;
        }
        return false;
    }

    /// Where the share of what is left is known along the side @p i, whose @p rows these are; and
    /// where the outline has the guides that start it or go along it, in @p marks.
    std::vector<Node> nodesOf(std::size_t i, const Rows& rows,
                              std::vector<std::vector<Weighted>>& marks) const {
        const Column& side = m_sides[i];
        std::vector<Node> nodes{{0.0, shareAt(m_span, side.from), isSharp(side.from)}};
        for (std::size_t j = 0; j < m_span.guides.size(); ++j) {
            if (startsAt(m_span, side, j)) {
                for (std::size_t k = 0; k < m_span.count(); ++k) {
                    marks[j].push_back(weighted(m_corners[i][k], 1.0));
                }
            } else if (isWithin(m_span, side, j)) {
                double at = parameterOf(rows, 0, touchOf(m_span, j, 0));
                for (const double knot : rows.knots) {
                    if (std::abs(knot - at) <= 1e-10) at = knot;
                }
                marks[j] = acrossAt(rows, at);
                nodes.push_back({at, {j, (j + 1) % m_span.guides.size(), 0.0}, false});
            }
        }
        std::sort(nodes.begin(), nodes.end(),
                  [](const Node& a, const Node& b) { return a.at < b.at; });
        nodes.push_back({1.0, shareAt(m_span, side.to), isSharp(side.to)});
        return nodes;
    }

    static Weighted moved(const Move& move, const std::vector<Weighted>& base, const Share& share) {
        const Weighted at = move.counts.of(base);
        if (move.only) return weighted(*move.only, at[3]);
        const Vec2 to = move.of({at[0] / at[3], at[1] / at[3]}) +
                        move.left[share.one] * (1.0 - share.by) + move.left[share.next] * share.by;
        return weighted(move.slice.place(to), at[3]);
    }

    /// Of what the sides are along the guides. How far that is off falls with the sixth power of
    /// how long a piece of it is.
    static constexpr int kDegree = 5;

    /// A place along the guides where the pieces of the sides meet, and how many derivatives go on
    /// evenly there.
    struct Break {
        double at = 0.0;
        int smooth = kDegree - 1;
    };

    std::vector<Break> firstBreaks() {
        std::vector<Break> breaks;
        for (const double along : m_pace.sections()) breaks.push_back({along});
        for (const Pace::Change& change : m_pace.changes()) {
            breaks.push_back({change.along, change.smooth});
        }
        std::sort(breaks.begin(), breaks.end(),
                  [](const Break& a, const Break& b) { return a.at < b.at; });
        std::vector<Break> all{breaks.front()};
        for (const Break& next : breaks) {
            // What is off by a knot that is not quite where the guide has its own falls with the
            // third power of how far that is, and where a joint is not, with the second.
            constexpr double kOneKnot = 3e-4, kOneJoint = 1e-6;
            Break& last = all.back();
            const bool isJoint = std::max(last.smooth, next.smooth) < 2;
            if (next.at - last.at <= (isJoint ? kOneJoint : kOneKnot)) {
                if (next.smooth < std::min(last.smooth, 2)) last.at = next.at;
                last.smooth = std::min(last.smooth, next.smooth);
                continue;
            }
            // Two pieces at least from each section to the next.
            const double most = 0.5 / static_cast<double>(m_span.count() - 1);
            const double from = all.back().at;
            const int pieces = std::max(1, static_cast<int>(std::ceil((next.at - from) / most)));
            for (int i = 1; i < pieces; ++i) {
                all.push_back({from + (next.at - from) * i / pieces});
            }
            all.push_back(next);
        }
        all.front().at = 0.0;
        all.back().at = 1.0;
        return all;
    }

    /// Puts control points through where all of @p nets are moved to, on heights enough that they
    /// stay as near to that between them too.
    std::shared_ptr<const Through> fit(std::vector<Net>& nets, Moves& moves) {
        const double near = kFits * m_near;
        std::map<double, Move> known;
        const auto moveAt = [&](double along) -> const Move& {
            const auto found = known.find(along);
            if (found != known.end()) return found->second;
            return known.emplace(along, moves.at(along)).first->second;
        };
        std::vector<Break> breaks = firstBreaks();
        // How a control point sets out from the first section, and comes to the last: by what it is
        // at five places near there.
        const auto rateAt = [&](const Net& net, std::size_t c, bool isStart) {
            const double width = isStart ? breaks[1].at : 1.0 - breaks[breaks.size() - 2].at;
            const double by = std::min(1e-3, 0.125 * width);
            constexpr std::array<double, 5> kCounts{-25.0, 48.0, -36.0, 16.0, -3.0};
            Weighted rate{};
            for (std::size_t n = 0; n < kCounts.size(); ++n) {
                const double off = by * static_cast<double>(n);
                const Weighted at =
                    moved(moveAt(isStart ? off : 1.0 - off), net.base[c], net.shares[c]);
                for (std::size_t x = 0; x < 4; ++x) rate[x] += kCounts[n] * at[x] / (12.0 * by);
            }
            return rate;
        };
        for (Net& net : nets) {
            for (std::size_t c = 0; c < net.base.size(); ++c) {
                net.rates.push_back({rateAt(net, c, true), rateAt(net, c, false)});
            }
        }
        for (;;) {
            stopIfCancelled();
            std::vector<double> knots(kDegree + 1, 0.0);
            for (std::size_t i = 1; i + 1 < breaks.size(); ++i) {
                const auto times = static_cast<std::size_t>(kDegree - breaks[i].smooth);
                knots.insert(knots.end(), times, breaks[i].at);
            }
            knots.insert(knots.end(), kDegree + 1, 1.0);
            auto through =
                std::make_shared<const Through>(Through::onKnots(std::move(knots), kDegree));
            const double first = breaks[1].at / kDegree;
            const double last = (1.0 - breaks[breaks.size() - 2].at) / kDegree;
            for (Net& net : nets) {
                net.made.assign(net.base.size(), {});
                for (std::size_t c = 0; c < net.base.size(); ++c) {
                    std::vector<Weighted>& made = net.made[c];
                    for (const double height : through->heights()) {
                        made.push_back(moved(moveAt(height), net.base[c], net.shares[c]));
                    }
                    for (std::size_t x = 0; x < 4; ++x) {
                        made[1][x] = made.front()[x] + first * net.rates[c][0][x];
                        made[made.size() - 2][x] = made.back()[x] + last * net.rates[c][1][x];
                    }
                    made = through->controls(std::move(made));
                }
            }
            std::vector<Break> finer{breaks.front()};
            for (std::size_t i = 1; i < breaks.size(); ++i) {
                const double from = breaks[i - 1].at, by = breaks[i].at - from;
                double most = 0.0;
                // Beside a much shorter piece, it is off by the most near that end.
                for (const double part : {0.06, 0.2, 0.35, 0.5, 0.65, 0.8, 0.94}) {
                    const double along = from + by * part;
                    const Move& move = moveAt(along);
                    const Through::Counts counts = through->countsAt(along);
                    for (const Net& net : nets) {
                        for (std::size_t c = 0; c < net.base.size(); ++c) {
                            const Vec3 to = pointOf(moved(move, net.base[c], net.shares[c]));
                            const double off = to.distanceTo(pointOf(counts.of(net.made[c])));
                            most = std::max(most, off);
                        }
                    }
                }
                if (!(most <= near)) {
                    const double times = std::ceil(1.1 * std::pow(most / near, 1.0 / 6.0));
                    const int pieces = times < 4.0 ? std::max(2, static_cast<int>(times)) : 4;
                    for (int n = 1; n < pieces; ++n) finer.push_back({from + by * n / pieces});
                }
                finer.push_back(breaks[i]);
            }
            if (finer.size() == breaks.size()) return through;
            constexpr std::size_t kMost = 2000;
            if (finer.size() > kMost) {
                throw Refusal{"its guides turn too sharply for its sides to follow"};
            }
            breaks = std::move(finer);
        }
    }

    std::shared_ptr<const geo::Surface> surfaceOf(const Net& net, const Rows& rows, bool isFlat,
                                                  const Through& through) const {
        if (isFlat) {
            if (auto plane = flatThrough(net.made, kSame * m_near)) return plane;
        }
        auto surface =
            surfaceOn(net.made, {rows.knots, rows.degree}, {through.knots(), through.degree()});
        if (surface) return surface;
        throw Refusal{
            "its curves change too much from one section to the next to go through smoothly"};
    }

    const Span& m_span;
    const std::vector<Column>& m_sides;
    const std::vector<std::vector<Vec3>>& m_corners;
    double m_near;
    Pace m_pace;
};

}  // namespace

SteeredSides steeredThrough(const Span& span, const std::vector<Column>& sides,
                            const std::vector<std::vector<Vec3>>& corners,
                            const math::ModelTolerance& tolerance) {
    return Steering(span, sides, corners, tolerance).made();
}

std::vector<std::size_t> strayFrom(const Span& span, const std::vector<Column>& sides,
                                   const math::ModelTolerance& tolerance) {
    std::vector<std::size_t> stray;
    for (const Column& side : sides) {
        std::vector<std::size_t> along;
        for (std::size_t j = 0; j < span.guides.size(); ++j) {
            if (!startsAt(span, side, j) && isWithin(span, side, j)) along.push_back(j);
        }
        if (along.empty()) continue;
        const std::optional<Rows> rows = rowsOf(span, side);
        for (const std::size_t j : along) {
            bool isStray = !rows;
            if (rows) {
                const double at = parameterOf(*rows, 0, touchOf(span, j, 0));
                const std::vector<Weighted> across = acrossAt(*rows, at);
                for (std::size_t k = 0; k < span.count(); ++k) {
                    const double by = pointOf(across[k]).distanceTo(touchOf(span, j, k));
                    isStray = isStray || by > kSame * tolerance.linear;
                }
            }
            if (isStray) stray.push_back(j);
        }
    }
    return stray;
}

}  // namespace hz::model::exact
