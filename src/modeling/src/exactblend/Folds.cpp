#include "Folds.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "DomeWall.h"
#include "Offset.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/BoundingBox.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How far off a plane something may be that is to be in it, of the margin.
constexpr double kLevel = 0.01;

/// All of @p surface.
geo::intersect::UvBox wholeOf(const geo::NurbsSurface& surface) {
    return {surface.uRange(), surface.vRange()};
}

/// The control points of a part of a B-spline in rows, with their weights.
class Net {
public:
    Net(std::size_t rows, std::size_t columns) : m_rows(rows), m_columns(columns) {
        m_points.resize(rows * columns);
        m_weights.resize(rows * columns);
    }

    /// That of @p surface over @p box: a row for each step along u, and none where it has no such
    /// part.
    static Net of(const geo::NurbsSurface& surface, const geo::intersect::UvBox& box) {
        const auto part = partOver(surface, box);
        if (!part) return Net(0, 0);
        const auto& points = part->controlPoints();
        Net net(points.size(), points.front().size());
        for (std::size_t i = 0; i < net.m_rows; ++i) {
            for (std::size_t j = 0; j < net.m_columns; ++j) {
                net.m_points[i * net.m_columns + j] = points[i][j];
                net.m_weights[i * net.m_columns + j] = part->weights()[i][j];
                const Vec3& p = points[i][j];
                net.m_least = std::max({net.m_least, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
            }
        }
        net.m_least *= 1e-14;
        return net;
    }

    /// The same with its columns as rows.
    Net turned() const {
        Net net(m_columns, m_rows);
        net.m_least = m_least;
        for (std::size_t i = 0; i < m_rows; ++i) {
            for (std::size_t j = 0; j < m_columns; ++j) {
                net.m_points[j * m_rows + i] = at(i, j);
                net.m_weights[j * m_rows + i] = weightAt(i, j);
            }
        }
        return net;
    }

    /// The same with its last row first.
    Net reversed() const {
        Net net(m_rows, m_columns);
        net.m_least = m_least;
        for (std::size_t i = 0; i < m_rows; ++i) {
            for (std::size_t j = 0; j < m_columns; ++j) {
                net.m_points[i * m_columns + j] = at(m_rows - 1 - i, j);
                net.m_weights[i * m_columns + j] = weightAt(m_rows - 1 - i, j);
            }
        }
        return net;
    }

    const std::vector<Vec3>& points() const { return m_points; }

    /// How far it is on through the rows, at the most.
    double length() const {
        double most = 0.0;
        for (std::size_t j = 0; j < m_columns; ++j) {
            double sum = 0.0;
            for (std::size_t i = 0; i + 1 < m_rows; ++i) sum += at(i + 1, j).distanceTo(at(i, j));
            most = std::max(most, sum);
        }
        return most;
    }

    /// Ways, as unit vectors, that make up whatever going on through the rows, at one place along
    /// them, comes to.
    std::vector<Vec3> across() const {
        std::vector<Vec3> ways;
        for (std::size_t i = 0; i + 1 < m_rows; ++i) {
            // A place along one row and the same along the next are each a mean of the points of
            // theirs. Where the weights of the one are not those of the other times something, the
            // means are not the same, and there are steps along the row in what is between.
            double least = weightAt(i + 1, 0) / weightAt(i, 0), most = least;
            for (std::size_t j = 1; j < m_columns; ++j) {
                const double by = weightAt(i + 1, j) / weightAt(i, j);
                least = std::min(least, by);
                most = std::max(most, by);
            }
            // Where both rows end at one point, all of that is towards it or away, by some share of
            // how far each point is from there: next to it there is as little as of the steps.
            const auto tip = tipOf(i);
            if (tip && most > least) {
                const Vec3& to = at(i, *tip);
                for (std::size_t j = 0; j < m_columns; ++j) {
                    if (j == *tip) continue;
                    const double grows = weightAt(i + 1, j) / weightAt(i, j);
                    const Vec3 by = at(i + 1, j) - at(i, j), off = at(i, j) - to;
                    add(by + off * (1.0 - most / grows), ways);
                    add(by + off * (1.0 - least / grows), ways);
                }
                continue;
            }
            const double ratio = std::sqrt(most / least);
            const double leeway =
                static_cast<double>(m_columns - 1) * (ratio - 1.0) / (ratio + 1.0);
            for (std::size_t j = 0; j < m_columns; ++j) {
                const Vec3 by = at(i + 1, j) - at(i, j);
                if (leeway <= 1e-12) {
                    add(by, ways);
                    continue;
                }
                for (std::size_t k = 0; k + 1 < m_columns; ++k) {
                    const Vec3 along = (at(i, k + 1) - at(i, k)) * leeway;
                    add(by + along, ways);
                    add(by - along, ways);
                }
            }
        }
        return ways;
    }

    /// The point that all of the first row is at, if it is one.
    std::optional<Vec3> firstPoint() const {
        for (std::size_t j = 1; j < m_columns; ++j) {
            if (at(0, j).distanceTo(at(0, 0)) > 1e3 * m_least) return std::nullopt;
        }
        return at(0, 0);
    }

    /// Ways that make up whatever going along the first row comes to.
    std::vector<Vec3> alongFirst() const {
        std::vector<Vec3> ways;
        for (std::size_t j = 0; j + 1 < m_columns; ++j) add(at(0, j + 1) - at(0, j), ways);
        return ways;
    }

private:
    std::size_t m_rows, m_columns;
    std::vector<Vec3> m_points;
    std::vector<double> m_weights;
    /// A step that is no longer than this is none, but what rounding made of points that are one:
    /// they are where a cell's side is beside a knot, and what is between the two has no length.
    double m_least = 0.0;

    const Vec3& at(std::size_t i, std::size_t j) const { return m_points[i * m_columns + j]; }
    double weightAt(std::size_t i, std::size_t j) const { return m_weights[i * m_columns + j]; }

    /// The column, of the first and the last, where the row @p i and the next are at one point.
    std::optional<std::size_t> tipOf(std::size_t i) const {
        for (const std::size_t j : {std::size_t{0}, m_columns - 1}) {
            if (at(i + 1, j).distanceTo(at(i, j)) <= m_least) return j;
        }
        return std::nullopt;
    }

    void add(const Vec3& by, std::vector<Vec3>& ways) const {
        const double length = by.length();
        if (length > m_least) ways.push_back(by / length);
    }
};

/// Whether no steps along @p ways, with any along @p others one way or the other, come back to
/// where they started.
bool goOn(const std::vector<Vec3>& ways, const std::vector<Vec3>& others) {
    for (const double sign : {1.0, -1.0}) {
        std::vector<Vec3> all = ways;
        for (const Vec3& way : others) all.push_back(way * sign);
        if (!goTogether(all)) return false;
    }
    return true;
}

/// Whether two parts, whose rows go away from an edge, meet only there: from where the one goes off
/// to where the other does is @p along that, or @p isEitherWay, as they are by the same stretch.
bool goApart(const Net& a, const Net& b, const std::vector<Vec3>& along, bool isEitherWay) {
    if (a.points().empty() || b.points().empty()) return false;
    std::vector<Vec3> ways = a.across();
    for (const Vec3& way : b.across()) ways.push_back(way * -1.0);
    if (isEitherWay) return goOn(ways, along);
    ways.insert(ways.end(), along.begin(), along.end());
    return goTogether(ways);
}

/// The same where their first rows are that stretch.
bool goApart(const Net& a, const Net& b) {
    return goApart(a, b, a.alongFirst(), true);
}

/// A B-spline over a box, cut into cells, and each of these into quarters as often as is asked.
class Cells {
public:
    struct Cell {
        int i = 0, j = 0;  ///< which it is along u and along v
        int cuts = 0;      ///< how many times it was cut
        geo::intersect::UvBox box;
        Net net;
        std::vector<Cell> quarters;  ///< once they are asked for
    };

    /// So many cells along u and along v to begin with.
    Cells(const geo::NurbsSurface& surface, const geo::intersect::UvBox& box, int alongU,
          int alongV)
        : m_on(surface), m_box(box), m_alongU(alongU), m_alongV(alongV) {
        for (int i = 0; i < alongU; ++i) {
            for (int j = 0; j < alongV; ++j) m_first.push_back(cell(i, j, 0));
        }
    }

    const geo::NurbsSurface& surface() const { return m_on; }
    std::vector<Cell>& first() { return m_first; }

    /// How many there are along u and along v after so many cuts.
    int alongU(int cuts) const { return m_alongU << cuts; }
    int alongV(int cuts) const { return m_alongV << cuts; }

    std::vector<Cell>& quartersOf(Cell& of) const {
        if (of.quarters.empty()) {
            for (int k = 0; k < 4; ++k) {
                of.quarters.push_back(cell(2 * of.i + k / 2, 2 * of.j + k % 2, of.cuts + 1));
            }
        }
        return of.quarters;
    }

private:
    const geo::NurbsSurface& m_on;
    geo::intersect::UvBox m_box;
    int m_alongU, m_alongV;
    std::vector<Cell> m_first;

    static geo::Interval part(const geo::Interval& range, int k, int count) {
        const double by = (range.max - range.min) / count;
        return {range.min + by * k, k + 1 == count ? range.max : range.min + by * (k + 1)};
    }

    Cell cell(int i, int j, int cuts) const {
        const geo::intersect::UvBox box{part(m_box.u, i, alongU(cuts)),
                                        part(m_box.v, j, alongV(cuts))};
        return {i, j, cuts, box, Net::of(m_on, box), {}};
    }
};
using Cell = Cells::Cell;

/// A B-spline over a box, one side of which an edge runs along: how far away from that and how far
/// along it are its parameters here.
class Sheet {
public:
    /// The sheet of @p face away from @p edge; none where it is no B-spline or the edge runs along
    /// no side of its box.
    static std::optional<Sheet> of(const FaceDomain& face, const topo::Edge& edge) {
        const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.face->exactSurface.get());
        const topo::HalfEdge* h =
            edge.halfEdge->face == face.face ? edge.halfEdge : edge.halfEdge->twin;
        if (on == nullptr || h->face != face.face || !h->pcurve) return std::nullopt;
        const math::Vec2 from = h->pcurve->evaluate(h->pcurveStart);
        const math::Vec2 mid = h->pcurve->evaluate(0.5 * (h->pcurveStart + h->pcurveEnd));
        const math::Vec2 to = h->pcurve->evaluate(h->pcurveEnd);
        for (const bool isAlongV : {true, false}) {
            const geo::Interval& range = isAlongV ? face.box.u : face.box.v;
            const geo::Interval& other = isAlongV ? face.box.v : face.box.u;
            const auto off = [&](const math::Vec2& uv) { return isAlongV ? uv.x : uv.y; };
            const auto along = [&](const math::Vec2& uv) { return isAlongV ? uv.y : uv.x; };
            const double near = 1e-9 * (range.max - range.min);
            const double all = 1e-9 * (other.max - other.min);
            for (const bool isAtMax : {false, true}) {
                const double side = isAtMax ? range.max : range.min;
                if (std::abs(off(from) - side) > near || std::abs(off(mid) - side) > near ||
                    std::abs(off(to) - side) > near ||
                    std::abs(std::min(along(from), along(to)) - other.min) > all ||
                    std::abs(std::max(along(from), along(to)) - other.max) > all) {
                    continue;
                }
                return Sheet(Cells(*on, face.box, 1, 1), face.box, isAlongV, isAtMax);
            }
        }
        return std::nullopt;
    }

    /// The sheet of @p dome's wall, which is under @p face, away from what is under @p edge there:
    /// all of it, or no more than the half of it on that side. None where the edge does not go up
    /// one of its sides. Not for longer than the dome.
    static std::optional<Sheet> under(const DomeWall& dome, const FaceDomain& face,
                                      const topo::Edge& edge, bool isHalf) {
        const topo::HalfEdge* h =
            edge.halfEdge->face == face.face ? edge.halfEdge : edge.halfEdge->twin;
        if (h->face != face.face || !h->pcurve) return std::nullopt;
        geo::intersect::UvBox box = wholeOf(dome.wall());
        const double near = 1e-9 * (box.u.max - box.u.min);
        for (const bool isAtMax : {false, true}) {
            const double side = isAtMax ? box.u.max : box.u.min;
            const auto isThere = [&](double t) {
                const math::Vec2 uv = h->pcurve->evaluate(t);
                return std::abs((dome.isRoundU() ? uv.x : uv.y) - side) <= near;
            };
            if (!isThere(h->pcurveStart) || !isThere(0.5 * (h->pcurveStart + h->pcurveEnd)) ||
                !isThere(h->pcurveEnd)) {
                continue;
            }
            const double middle = 0.5 * (box.u.min + box.u.max);
            if (isHalf) (isAtMax ? box.u.min : box.u.max) = middle;
            return Sheet(Cells(dome.wall(), box, 1, 1), box, true, isAtMax);
        }
        return std::nullopt;
    }

    /// Turns it round, so that it goes along the edge the other way.
    void turn() {
        m_isTurned = !m_isTurned;
        std::swap(m_tips[0], m_tips[1]);
    }

    Cells& cells() { return m_cells; }

    /// Where it is, @p along the edge, from 0 to 1.
    Vec3 onEdge(double along) const {
        const geo::Interval& away = m_isAlongV ? m_box.u : m_box.v;
        const geo::Interval& other = m_isAlongV ? m_box.v : m_box.u;
        const double by = m_isTurned ? 1.0 - along : along;
        const double s = m_isAtMax ? away.max : away.min;
        const double t = other.min + (other.max - other.min) * by;
        return m_isAlongV ? m_cells.surface().evaluate(s, t) : m_cells.surface().evaluate(t, s);
    }

    /// Whether @p cell is at the edge, and which it is along it.
    bool isThere(const Cell& cell) const {
        return (m_isAlongV ? cell.i : cell.j) == (m_isAtMax ? countOf(cell) - 1 : 0);
    }
    int alongOf(const Cell& cell) const {
        const int k = m_isAlongV ? cell.j : cell.i;
        return m_isTurned ? countOf(cell) - 1 - k : k;
    }

    /// The point that the whole of the sheet comes to where the edge ends, or starts, as at the tip
    /// of a cone, if it does and @p cell is there.
    std::optional<Vec3> tipOf(const Cell& cell) const {
        const int along = alongOf(cell);
        for (const bool isLast : {false, true}) {
            if (along == (isLast ? countOf(cell) - 1 : 0) && m_tips[isLast ? 1 : 0]) {
                return m_tips[isLast ? 1 : 0];
            }
        }
        return std::nullopt;
    }

    /// The net of @p cell with the edge's side of it first.
    Net netOf(const Cell& cell) const {
        const Net net = m_isAlongV ? cell.net : cell.net.turned();
        return m_isAtMax ? net.reversed() : net;
    }

    static int countOf(const Cell& cell) { return 1 << cell.cuts; }

    /// All of it that goes away from a stretch of the edge.
    struct Stretch {
        Net net;                         ///< with the edge's side of it first
        std::shared_ptr<InParts> parts;  ///< once they are asked for
    };

    /// That from the @p k th of so many stretches as so many cuts in halves make.
    Stretch& stretchOf(int k, int cuts) {
        const auto [at, isNew] = m_stretches.try_emplace({cuts, k}, Stretch{Net(0, 0), nullptr});
        if (isNew) {
            const Net net = Net::of(m_cells.surface(), boxOf(k, cuts));
            const Net rows = m_isAlongV ? net : net.turned();
            const Net first = m_isAtMax ? rows.reversed() : rows;
            at->second.net = m_isTurned ? first.turned().reversed().turned() : first;
        }
        return at->second;
    }

    const InParts& partsOf(int k, int cuts) {
        Stretch& stretch = stretchOf(k, cuts);
        if (!stretch.parts) {
            stretch.parts = std::make_shared<InParts>(partOver(m_cells.surface(), boxOf(k, cuts)));
        }
        return *stretch.parts;
    }

private:
    Sheet(Cells cells, const geo::intersect::UvBox& box, bool isAlongV, bool isAtMax)
        : m_cells(std::move(cells)), m_box(box), m_isAlongV(isAlongV), m_isAtMax(isAtMax) {
        const Net& all = m_cells.first().front().net;
        if (all.points().empty()) return;
        const Net rows = m_isAlongV ? all.turned() : all;
        m_tips = {rows.firstPoint(), rows.reversed().firstPoint()};
    }

    Cells m_cells;
    geo::intersect::UvBox m_box;
    bool m_isAlongV, m_isAtMax, m_isTurned = false;
    std::array<std::optional<Vec3>, 2> m_tips;  ///< where the edge starts, and where it ends
    std::map<std::pair<int, int>, Stretch> m_stretches;

    geo::intersect::UvBox boxOf(int k, int cuts) const {
        const int count = 1 << cuts;
        const int i = m_isTurned ? count - 1 - k : k;
        const geo::Interval& all = m_isAlongV ? m_box.v : m_box.u;
        const double by = (all.max - all.min) / count;
        const geo::Interval on{all.min + by * i, i + 1 == count ? all.max : all.min + by * (i + 1)};
        return m_isAlongV ? geo::intersect::UvBox{m_box.u, on} : geo::intersect::UvBox{on, m_box.v};
    }
};

/// Whether what goes away from the @p i th stretch of the edge on @p a and from the @p j th on @p
/// b, of so many as so many cuts make, meets only at the edge. They are cut along that only: so
/// however narrow they are for how long the edge is, those that are not beside one another along it
/// are soon apart.
bool meetOnlyAlong(Sheet& a, int i, Sheet& b, int j, int cuts, double margin) {
    constexpr int kMost = 8;  // times cut
    const int by = j - i;
    if (std::abs(by) > 1)
        return areInPartsApart(a.partsOf(i, cuts), b.partsOf(j, cuts), {}, margin);
    const Net &one = a.stretchOf(i, cuts).net, &other = b.stretchOf(j, cuts).net;
    if (one.points().empty() || other.points().empty()) return false;
    if (by == 0) {
        if (goApart(one, other)) return true;
    } else {
        // Where one is further along the edge than the other, there is but one way between them.
        std::vector<Vec3> along = one.alongFirst();
        const std::vector<Vec3> rest = other.alongFirst();
        along.insert(along.end(), rest.begin(), rest.end());
        if (by > 0) {
            for (Vec3& way : along) way = way * -1.0;
        }
        if (goApart(one, other, along, false)) return true;
    }
    if (cuts == kMost) return false;
    for (const int k : {0, 1}) {
        for (const int l : {0, 1}) {
            if (!meetOnlyAlong(a, 2 * i + k, b, 2 * j + l, cuts + 1, margin)) return false;
        }
    }
    return true;
}

/// Whether @p one of @p a and @p other of @p b, cut as often, meet only where both are at the edge.
bool meetOnlyThere(Sheet& a, Cell& one, Sheet& b, Cell& other, double margin) {
    constexpr int kMost = 3;  // times cut
    const bool areBothThere = a.isThere(one) && b.isThere(other);
    const int by = b.alongOf(other) - a.alongOf(one);
    if (areBothThere && by == 0) {
        if (goApart(a.netOf(one), b.netOf(other))) return true;
    } else {
        std::vector<Vec3> shared;
        if (areBothThere && std::abs(by) == 1) {
            shared.push_back(a.onEdge(static_cast<double>(a.alongOf(one) + (by > 0 ? 1 : 0)) /
                                      Sheet::countOf(one)));
        }
        // Two that come to the point where the edge ends meet there as well.
        const auto tip = a.tipOf(one);
        if (tip && b.tipOf(other)) shared.push_back(*tip);
        if (isPlaneBetween(one.net.points(), other.net.points(), shared, margin)) return true;
    }
    if (one.cuts == kMost) return false;
    for (Cell& part : a.cells().quartersOf(one)) {
        for (Cell& against : b.cells().quartersOf(other)) {
            if (!meetOnlyThere(a, part, b, against, margin)) return false;
        }
    }
    return true;
}

/// What a face on a B-spline is beside an edge that runs over its parameters as it likes, but on
/// along one of them: all of it is on one side of the edge, away from it along the other.
class Flap {
public:
    static constexpr int kMost = 3;  ///< times cut
    static constexpr int kSteps = 32;

    /// A part of it: a stretch of the edge, of so many as large, and how far away from it.
    struct Part {
        int along = 0, away = 0, cuts = 0;
    };

    /// None where it is no B-spline, or not so.
    static std::optional<Flap> of(const FaceDomain& face, const EdgeDomain& edge) {
        const auto* on = dynamic_cast<const geo::NurbsSurface*>(face.face->exactSurface.get());
        const topo::HalfEdge& own = *edge.edge->halfEdge;
        const topo::HalfEdge* h = own.face == face.face ? &own : own.twin;
        if (on == nullptr || h->face != face.face || h->twin->face == face.face || !h->pcurve) {
            return std::nullopt;
        }
        Flap flap(*on, face, edge, h->pcurve.get());
        const bool runsWith = (h == &own) == (edge.edge->curveEnd > edge.edge->curveStart);
        flap.m_atLo = h->pcurve->evaluate(runsWith ? h->pcurveStart : h->pcurveEnd);
        flap.m_atHi = h->pcurve->evaluate(runsWith ? h->pcurveEnd : h->pcurveStart);
        const math::Vec2 by = flap.m_atHi - flap.m_atLo;
        flap.m_isAlongV = std::abs(by.y) * (face.box.u.max - face.box.u.min) >
                          std::abs(by.x) * (face.box.v.max - face.box.v.min);
        flap.m_isRing = own.origin == own.twin->origin;
        const bool isClosed = on->closedU() || on->closedV();
        const bool isRound = flap.m_isAlongV ? on->closedV() : on->closedU();
        if (isClosed && !(isRound && flap.m_isRing)) return std::nullopt;
        return flap;
    }

    /// Whether the edge's curve has come past the end of the face by its @p t.
    bool isPast(double t, bool isAtHi) const {
        const bool isUp = along(m_atHi) > along(m_atLo);
        const geo::Interval& range = m_isAlongV ? m_face.box.v : m_face.box.u;
        const double at = along(placeOf(t));
        const double near = 1e-9 * (range.max - range.min);
        return isUp == isAtHi ? at >= range.max - near : at <= range.min + near;
    }

    /// Takes the edge's curve over all of the face, on past the edge's ends as far as that goes.
    /// False where it ends before, or turns back in between, or the face is on both its sides.
    bool take() {
        if (m_isRing) return take(m_edge.lo, m_edge.hi);
        const auto from = pastEnd(m_edge.lo, false);
        const auto to = pastEnd(m_edge.hi, true);
        return from && to && take(*from, *to);
    }

    double from() const { return m_from; }
    double to() const { return m_to; }

    /// Takes the face only as far as half the way to @p other, the flap by another edge of it.
    /// False where there is no line along both that is between them.
    bool endHalfwayTo(const Flap& other) {
        if (m_isAlongV != other.m_isAlongV || m_isDown == other.m_isDown) return false;
        const auto [least, most] = std::minmax_element(m_away.begin(), m_away.end());
        const auto [low, high] = std::minmax_element(other.m_away.begin(), other.m_away.end());
        m_far = 0.5 * (m_isDown ? *least + *high : *most + *low);
        return m_isDown ? *high < m_far && m_far < *least : *most < m_far && m_far < *low;
    }

    /// What of the face it covers, and somewhat more.
    geo::intersect::UvBox box() const {
        const auto [least, most] = std::minmax_element(m_away.begin(), m_away.end());
        const geo::Interval across = between(m_isDown ? *most : *least, m_far);
        const geo::Interval on = between(m_along.front(), m_along.back());
        return m_isAlongV ? geo::intersect::UvBox{across, on} : geo::intersect::UvBox{on, across};
    }

    const geo::NurbsSurface& surface() const { return m_on; }

    /// Whether the edge goes round to where it starts, and the face with it.
    bool isRing() const { return m_isRing; }

private:
    /// On from the edge's end at @p t to where its curve has come past the end of the face.
    std::optional<double> pastEnd(double t, bool isAtHi) const {
        constexpr int kMost = 128;
        const geo::Curve3& curve = *m_edge.edge->exactCurve;
        const geo::Interval range = curve.range();
        const double step = (isAtHi ? 1.0 : -1.0) * (m_edge.hi - m_edge.lo) / 64.0;
        for (int i = 0; i < kMost && !isPast(t, isAtHi); ++i) {
            const double next =
                curve.periodic() ? t + step : std::clamp(t + step, range.min, range.max);
            if (next == t) return std::nullopt;
            t = next;
        }
        return isPast(t, isAtHi) ? std::optional<double>(t) : std::nullopt;
    }

    bool take(double from, double to) {
        m_from = from;
        m_to = to;
        m_along.clear();
        m_away.clear();
        for (int i = 0; i <= kSteps; ++i) {
            const math::Vec2 uv = placeOf(from + (to - from) * i / kSteps);
            m_along.push_back(along(uv));
            m_away.push_back(away(uv));
        }
        const double run = m_along.back() - m_along.front();
        for (std::size_t i = 1; i < m_along.size(); ++i) {
            if (!((m_along[i] - m_along[i - 1]) * run > 0.0)) return false;
        }
        const geo::Interval& range = m_isAlongV ? m_face.box.u : m_face.box.v;
        const double near = 1e-6 * (range.max - range.min);
        bool isBelow = false;
        bool isAbove = false;
        for (const topo::LoopPolygon& loop : m_face.loops) {
            for (const topo::LoopSegment& chord : loop) {
                if (chord.curve == m_own) continue;
                const double off = away(chord.b) - awayAt(along(chord.b), from, to);
                isBelow = isBelow || off < -near;
                isAbove = isAbove || off > near;
            }
        }
        m_isDown = isBelow;
        m_far = isBelow ? range.min : range.max;
        return isBelow != isAbove;
    }

public:
    /// Takes the edge's curve over all of the other face as well, which @p other is.
    bool takeAsFarAs(const Flap& other) {
        return (m_from <= other.m_from && m_to >= other.m_to) ||
               take(std::min(m_from, other.m_from), std::max(m_to, other.m_to));
    }

    /// The net of @p part, going away from the edge. Nothing where that is not in the nearest of
    /// those of its stretch.
    std::optional<Net> netOf(const Part& part) const {
        const auto steps = static_cast<std::size_t>(kSteps >> part.cuts);
        const std::size_t first = static_cast<std::size_t>(part.along) * steps;
        double least = m_away[first], most = m_away[first];
        for (std::size_t i = first; i <= first + steps; ++i) {
            least = std::min(least, m_away[i]);
            most = std::max(most, m_away[i]);
        }
        // Between its places it is off the line through them by a part of what that bends there.
        double bend = 0.0;
        for (std::size_t i = std::max<std::size_t>(first, 1);
             i <= std::min(first + steps, m_away.size() - 2); ++i) {
            bend = std::max(bend, std::abs(m_away[i - 1] - 2.0 * m_away[i] + m_away[i + 1]));
        }
        const double start = m_isDown ? most + 0.25 * bend : least - 0.25 * bend;
        const double width = (m_far - start) / static_cast<double>(1 << part.cuts);
        if (!(std::abs(width) > most - least)) return std::nullopt;
        const geo::Interval across =
            between(start + width * part.away,
                    part.away + 1 == 1 << part.cuts ? m_far : start + width * (part.away + 1));
        const geo::Interval on = between(m_along[first], m_along[first + steps]);
        const Net net = Net::of(m_on, m_isAlongV ? geo::intersect::UvBox{across, on}
                                                 : geo::intersect::UvBox{on, across});
        if (net.points().empty()) return std::nullopt;
        const Net rows = m_isAlongV ? net : net.turned();
        return m_isDown ? rows.reversed() : rows;
    }

private:
    Flap(const geo::NurbsSurface& on, const FaceDomain& face, const EdgeDomain& edge,
         const geo::Curve2D* own)
        : m_on(on), m_face(face), m_edge(edge), m_own(own) {}

    const geo::NurbsSurface& m_on;
    const FaceDomain& m_face;
    const EdgeDomain& m_edge;
    const geo::Curve2D* m_own;  ///< the edge, over the face's parameters
    math::Vec2 m_atLo, m_atHi;
    bool m_isAlongV = true, m_isDown = false, m_isRing = false;
    /// Where the edge's curve is at each of its steps, and where the face ends away from it.
    std::vector<double> m_along, m_away;
    double m_from = 0.0, m_to = 0.0, m_far = 0.0;

    static geo::Interval between(double a, double b) { return {std::min(a, b), std::max(a, b)}; }

    double along(const math::Vec2& uv) const { return m_isAlongV ? uv.y : uv.x; }
    double away(const math::Vec2& uv) const { return m_isAlongV ? uv.x : uv.y; }

    math::Vec2 placeOf(double t) const {
        const double part = std::clamp((t - m_edge.lo) / (m_edge.hi - m_edge.lo), 0.0, 1.0);
        math::Vec2 near = m_atLo + (m_atHi - m_atLo) * part;
        standingOf(m_on, m_edge.edge->exactCurve->evaluate(t), near);
        return near;
    }

    /// How far away the edge's curve, taken from @p from to @p to, is where it is @p at along it.
    double awayAt(double at, double from, double to) const {
        const double sign = m_along.back() > m_along.front() ? 1.0 : -1.0;
        std::size_t i = 1;
        while (i + 1 < m_along.size() && (at - m_along[i]) * sign > 0.0) ++i;
        const double step = (to - from) / kSteps;
        const double slope = (m_along[i] - m_along[i - 1]) / step;
        double t = from + step * static_cast<double>(i - 1) + (at - m_along[i - 1]) / slope;
        math::Vec2 uv = placeOf(t);
        for (int k = 0; k < 3; ++k) {
            t += (at - along(uv)) / slope;
            uv = placeOf(t);
        }
        return away(uv);
    }
};

/// Two flaps by one edge, and the curve of that over all of both.
class Hinge {
public:
    Hinge(const Flap& a, const Flap& b, const geo::Curve3& curve, double margin)
        : m_a(a), m_b(b), m_curve(curve), m_from(a.from()), m_to(a.to()), m_margin(margin) {}

    /// Whether @p one of the first and @p other of the second, cut as often, meet only at it.
    bool meetOnlyThere(const Flap::Part& one, const Flap::Part& other) const {
        const std::optional<Net> a = m_a.netOf(one);
        const std::optional<Net> b = m_b.netOf(other);
        if (a && b && isTold(one, *a, other, *b)) return true;
        if (one.cuts == Flap::kMost) return false;
        for (int i = 0; i < 16; ++i) {
            const Flap::Part part{2 * one.along + (i & 1), 2 * one.away + (i >> 1 & 1),
                                  one.cuts + 1};
            const Flap::Part against{2 * other.along + (i >> 2 & 1), 2 * other.away + (i >> 3 & 1),
                                     other.cuts + 1};
            if (!meetOnlyThere(part, against)) return false;
        }
        return true;
    }

private:
    const Flap &m_a, &m_b;
    const geo::Curve3& m_curve;
    double m_from, m_to, m_margin;

    double at(int step, int cuts) const {
        return m_from + (m_to - m_from) * step / static_cast<double>(1 << cuts);
    }

    bool isTold(const Flap::Part& one, const Net& a, const Flap::Part& other, const Net& b) const {
        const int count = 1 << one.cuts;
        int by = other.along - one.along;
        if (m_a.isRing() && std::abs(by) == count - 1) {
            // Each is then beside the other at both its ends.
            if (count == 2) return false;
            by = by > 0 ? -1 : 1;
        }
        std::vector<Vec3> shared;
        if (one.away == 0 && other.away == 0 && std::abs(by) <= 1) {
            // Where one is further along the edge than the other, there is but one way between
            // them.
            std::vector<Vec3> along;
            for (const int k : {one.along, other.along}) {
                const auto stretch = m_curve.toNurbs(at(k, one.cuts), at(k + 1, one.cuts));
                if (!stretch) return false;
                const std::vector<Vec3>& points = stretch->controlPoints();
                for (std::size_t i = 1; i < points.size(); ++i) {
                    const Vec3 step = points[i] - points[i - 1];
                    if (step.length() > 0.0) {
                        along.push_back(step * ((by > 0 ? -1.0 : 1.0) / step.length()));
                    }
                }
                if (by == 0) break;
            }
            if (goApart(a, b, along, by == 0)) return true;
            if (by == 0) return false;
            shared.push_back(m_curve.evaluate(at((by > 0 ? other : one).along, one.cuts)));
        }
        return isPlaneBetween(a.points(), b.points(), shared, m_margin);
    }
};

/// Whether two cells of one surface meet where they have no side or corner in common.
class Folding {
public:
    Folding(const geo::NurbsSurface& surface, double margin)
        : m_cells(surface, {surface.uRange(), surface.vRange()}, alongFor(surface.closedU()),
                  alongFor(surface.closedV())),
          m_margin(margin) {
        const Net along = Net::of(surface, {surface.uRange(), surface.vRange()});
        if (along.points().empty()) return;
        const Net across = along.turned();
        for (const bool isAtMax : {false, true}) {
            for (const bool isAcrossU : {true, false}) {
                const Net& rows = isAcrossU ? along : across;
                const auto at = isAtMax ? rows.reversed().firstPoint() : rows.firstPoint();
                if (at) m_tips.push_back({*at, isAcrossU, isAtMax});
            }
        }
        for (const Tip& tip : m_tips) m_places.push_back(tip.at);
    }

    bool isClear() { return isClearAlong() || areClear(m_cells.first()); }

private:
    static constexpr int kMost = 10;  ///< times a cell is cut

    /// Six to begin with where it closes: none is then beside another twice, and two beside each
    /// other go less than half round.
    static int alongFor(bool isClosed) { return isClosed ? 6 : 1; }

    Cells m_cells;
    double m_margin;

    /// A point that a whole side of it is, as at the tip of a cone: whatever is at that side meets
    /// there.
    struct Tip {
        Vec3 at;
        bool isAcrossU = false;  ///< whether that is where u ends, or v
        bool isAtMax = false;
    };
    std::vector<Tip> m_tips;
    std::vector<Vec3> m_places;  ///< where they are

    /// A part of it from side to side, all of which goes on one way along it: the rows of its net
    /// do.
    struct Length {
        geo::Interval part;
        Net net;
        std::shared_ptr<const InParts> parts;
        math::BoundingBox box;
    };

    Length lengthOf(const geo::Interval& part, bool isAlongU) const {
        const geo::NurbsSurface& on = m_cells.surface();
        const geo::intersect::UvBox box{isAlongU ? part : on.uRange(),
                                        isAlongU ? on.vRange() : part};
        Net net = Net::of(on, box);
        return {part, isAlongU ? std::move(net) : net.turned(), nullptr, {}};
    }

    /// The same, told of one that is long for how wide it is, whose cells are ever narrower strips
    /// side by side: it is cut across only.
    bool isClearAlong() {
        const geo::NurbsSurface& on = m_cells.surface();
        const Net whole = Net::of(on, {on.uRange(), on.vRange()});
        if (whole.points().empty()) return false;
        const bool isAlongU = whole.length() > whole.turned().length();
        if (isAlongU ? on.closedV() : on.closedU()) return false;
        const bool isClosed = isAlongU ? on.closedU() : on.closedV();
        const geo::Interval range = isAlongU ? on.uRange() : on.vRange();
        std::vector<Length> lengths;
        const int first = alongFor(isClosed);
        for (int k = 0; k < first; ++k) {
            const double by = (range.max - range.min) / first;
            const geo::Interval part{range.min + by * k,
                                     k + 1 == first ? range.max : range.min + by * (k + 1)};
            if (!cutAcross(part, isAlongU, lengths, 0)) return false;
        }
        const Vec3 reach{m_margin, m_margin, m_margin};
        for (Length& one : lengths) {
            for (const Vec3& p : one.net.points()) {
                one.box.expand(p + reach);
                one.box.expand(p - reach);
            }
        }
        const std::size_t n = lengths.size();
        for (std::size_t a = 0; a < n; ++a) {
            for (std::size_t b = a + 1; b < n; ++b) {
                Length &one = lengths[a], &other = lengths[b];
                if (b == a + 1 || (isClosed && a == 0 && b + 1 == n)) {
                    if (!meetOnlyBetween(b == a + 1 ? one : other, b == a + 1 ? other : one,
                                         isAlongU, 0)) {
                        return false;
                    }
                } else if (one.box.intersects(other.box) &&
                           !areLengthsApart(one, other, isAlongU)) {
                    return false;
                }
            }
        }
        return true;
    }

    static constexpr int kMostAcross = 12;  ///< times one is cut across

    /// Adds the lengths of @p part that each go on one way; false where there is no end to them.
    bool cutAcross(const geo::Interval& part, bool isAlongU, std::vector<Length>& lengths,
                   int cuts) const {
        Length one = lengthOf(part, isAlongU);
        if (one.net.points().empty()) return false;
        if (goOn(one.net.across(), one.net.turned().across())) {
            lengths.push_back(std::move(one));
            return true;
        }
        if (cuts == kMostAcross) return false;
        const double middle = 0.5 * (part.min + part.max);
        return cutAcross({part.min, middle}, isAlongU, lengths, cuts + 1) &&
               cutAcross({middle, part.max}, isAlongU, lengths, cuts + 1);
    }

    /// Whether @p one and @p other, which follows it, meet only at the side between them.
    bool meetOnlyBetween(const Length& one, const Length& other, bool isAlongU, int cuts) const {
        if (goApart(one.net.reversed(), other.net)) return true;
        if (cuts == kMost) return false;
        const auto halvesOf = [&](const geo::Interval& part) {
            const double middle = 0.5 * (part.min + part.max);
            return std::array<Length, 2>{lengthOf({part.min, middle}, isAlongU),
                                         lengthOf({middle, part.max}, isAlongU)};
        };
        std::array<Length, 2> a = halvesOf(one.part), b = halvesOf(other.part);
        return meetOnlyBetween(a[1], b[0], isAlongU, cuts + 1) &&
               areLengthsApart(a[0], b[0], isAlongU) && areLengthsApart(a[0], b[1], isAlongU) &&
               areLengthsApart(a[1], b[1], isAlongU);
    }

    /// Whether @p one and @p other have nothing in common.
    bool areLengthsApart(Length& one, Length& other, bool isAlongU) const {
        const geo::NurbsSurface& on = m_cells.surface();
        for (Length* each : {&one, &other}) {
            if (each->parts) continue;
            each->parts = std::make_shared<const InParts>(partOver(
                on, {isAlongU ? each->part : on.uRange(), isAlongU ? on.vRange() : each->part}));
        }
        return areInPartsApart(*one.parts, *other.parts, m_places, m_margin);
    }

    bool areClear(std::vector<Cell>& cells) {
        for (std::size_t a = 0; a < cells.size(); ++a) {
            if (!isClear(cells[a])) return false;
            for (std::size_t b = a + 1; b < cells.size(); ++b) {
                if (!areApart(cells[a], cells[b])) return false;
            }
        }
        return true;
    }

    /// Whether no two places of @p cell are one.
    bool isClear(Cell& cell) {
        if (goOn(cell.net.across(), cell.net.turned().across())) return true;
        return cell.cuts < kMost && areClear(m_cells.quartersOf(cell));
    }

    /// How far @p b is on from @p a, in cells: 0 or 1 either way, or 2 for more. Round where it
    /// closes.
    static int onFrom(int a, int b, int count, bool isClosed) {
        int by = b - a;
        if (isClosed && by > count / 2) by -= count;
        if (isClosed && by < -count / 2) by += count;
        return std::clamp(by, -2, 2);
    }

    bool areApart(Cell& a, Cell& b) {
        const geo::NurbsSurface& on = m_cells.surface();
        const int byU = onFrom(a.i, b.i, m_cells.alongU(a.cuts), on.closedU());
        const int byV = onFrom(a.j, b.j, m_cells.alongV(a.cuts), on.closedV());
        bool isTold = false;
        if (std::abs(byU) + std::abs(byV) == 1) {
            const Net one = byU != 0 ? a.net : a.net.turned();
            const Net other = byU != 0 ? b.net : b.net.turned();
            isTold =
                byU + byV > 0 ? goApart(one.reversed(), other) : goApart(one, other.reversed());
        } else {
            std::vector<Vec3> shared;
            if (std::abs(byU) == 1 && std::abs(byV) == 1) {
                shared.push_back(on.evaluate(byU > 0 ? a.box.u.max : a.box.u.min,
                                             byV > 0 ? a.box.v.max : a.box.v.min));
            }
            for (const Tip& tip : m_tips) {
                const auto isThere = [&](const Cell& cell) {
                    const int count =
                        tip.isAcrossU ? m_cells.alongU(cell.cuts) : m_cells.alongV(cell.cuts);
                    return (tip.isAcrossU ? cell.i : cell.j) == (tip.isAtMax ? count - 1 : 0);
                };
                if (isThere(a) && isThere(b)) shared.push_back(tip.at);
            }
            isTold = isPlaneBetween(a.net.points(), b.net.points(), shared, m_margin);
        }
        if (isTold) return true;
        if (a.cuts == kMost) return false;
        for (Cell& one : m_cells.quartersOf(a)) {
            for (Cell& other : m_cells.quartersOf(b)) {
                if (!areApart(one, other)) return false;
            }
        }
        return true;
    }
};

/// The same as meetOnlyAt() of two B-splines with the edge along a side of both.
bool meetOnlyAtSide(Sheet& one, Sheet& other, double margin) {
    // Both are to be at the same place as far along the edge.
    const auto isInStep = [&] {
        constexpr int kPlaces = 4;
        for (int i = 0; i <= kPlaces; ++i) {
            const double along = static_cast<double>(i) / kPlaces;
            if (one.onEdge(along).distanceTo(other.onEdge(along)) > margin) return false;
        }
        return true;
    };
    if (!isInStep()) {
        other.turn();
        if (!isInStep()) return false;
    }
    return meetOnlyAlong(one, 0, other, 0, 0, margin) ||
           meetOnlyThere(one, one.cells().first().front(), other, other.cells().first().front(),
                         margin);
}

/// Whether two B-splines over these boxes have nothing in common.
bool areApart(const geo::NurbsSurface& a, const geo::intersect::UvBox& boxA,
              const geo::NurbsSurface& b, const geo::intersect::UvBox& boxB, double margin) {
    constexpr int kMost = 3;
    const auto apart = [&](const auto& again, Cells& one, Cell& part, Cells& other,
                           Cell& against) -> bool {
        if (isPlaneBetween(part.net.points(), against.net.points(), {}, margin)) return true;
        if (part.cuts == kMost) return false;
        for (Cell& p : one.quartersOf(part)) {
            for (Cell& q : other.quartersOf(against)) {
                if (!again(again, one, p, other, q)) return false;
            }
        }
        return true;
    };
    Cells one(a, boxA, 1, 1);
    Cells other(b, boxB, 1, 1);
    return apart(apart, one, one.first().front(), other, other.first().front());
}

/// Whether @p flap is all on one side of @p plane, which its edge is in, but for that.
bool goesOff(const Flap& flap, const geo::Plane& plane, double margin) {
    const math::Vec3& at = plane.frame().origin;
    const math::Vec3& normal = plane.frame().z;
    int side = 0;
    // Whether all of these are off to one side, and to that where others are.
    const auto areOff = [&](const std::vector<math::Vec3>& all, const math::Vec3& from,
                            double least) {
        return std::all_of(all.begin(), all.end(), [&](const math::Vec3& p) {
            const double off = (p - from).dot(normal);
            if (side == 0) side = off > 0.0 ? 1 : -1;
            return off * side > least;
        });
    };
    const auto isOff = [&](const auto& again, const Flap::Part& part) -> bool {
        constexpr double kLeast = 1e-6;  // of a step of one, for what rounding makes
        const std::optional<Net> net = flap.netOf(part);
        const int before = side;
        if (net && (part.away == 0 ? areOff(net->across(), {}, kLeast)
                                   : areOff(net->points(), at, margin))) {
            return true;
        }
        side = before;
        if (part.cuts == Flap::kMost) return false;
        for (int i = 0; i < 4; ++i) {
            if (!again(again, {2 * part.along + i / 2, 2 * part.away + i % 2, part.cuts + 1})) {
                return false;
            }
        }
        return true;
    };
    return isOff(isOff, Flap::Part{});
}

}  // namespace

bool meetOnlyAt(const std::vector<const topo::Edge*>& edges, const FaceDomain& a,
                const FaceDomain& b, double margin) {
    if (edges.empty() || edges.size() > 2) return false;
    if (edges.size() == 1) {
        std::optional<Sheet> one = Sheet::of(a, *edges.front());
        std::optional<Sheet> other = Sheet::of(b, *edges.front());
        if (one && other && meetOnlyAtSide(*one, *other, margin)) return true;
    }
    const auto* flatA = dynamic_cast<const geo::Plane*>(a.face->exactSurface.get());
    const auto* flatB = dynamic_cast<const geo::Plane*>(b.face->exactSurface.get());
    std::vector<EdgeDomain> domains;
    for (const topo::Edge* edge : edges) {
        EdgeDomain domain;
        domain.edge = edge;
        domain.lo = std::min(edge->curveStart, edge->curveEnd);
        domain.hi = std::max(edge->curveStart, edge->curveEnd);
        domains.push_back(domain);
    }
    // The flaps of a face by each of the edges, which make up all of it.
    const auto flapsOf = [&](const FaceDomain& face) {
        std::vector<Flap> flaps;
        for (const EdgeDomain& edge : domains) {
            std::optional<Flap> flap = Flap::of(face, edge);
            if (!flap || !flap->take()) return std::vector<Flap>{};
            flaps.push_back(std::move(*flap));
        }
        return flaps;
    };
    if (flatA != nullptr || flatB != nullptr) {
        if (flatA != nullptr && flatB != nullptr) return false;
        std::vector<Flap> flaps = flapsOf(flatA != nullptr ? b : a);
        return !flaps.empty() &&
               (flaps.size() == 1 ||
                (flaps[0].endHalfwayTo(flaps[1]) && flaps[1].endHalfwayTo(flaps[0]))) &&
               std::all_of(flaps.begin(), flaps.end(), [&](const Flap& flap) {
                   return goesOff(flap, flatA != nullptr ? *flatA : *flatB, margin);
               });
    }
    std::vector<Flap> one = flapsOf(a);
    if (one.empty()) return false;
    std::vector<Flap> other = flapsOf(b);
    if (other.empty()) return false;
    for (std::size_t i = 0; i < edges.size(); ++i) {
        if (!one[i].takeAsFarAs(other[i]) || !other[i].takeAsFarAs(one[i])) return false;
    }
    if (edges.size() == 2) {
        for (std::vector<Flap>* flaps : {&one, &other}) {
            if (!(*flaps)[0].endHalfwayTo((*flaps)[1]) || !(*flaps)[1].endHalfwayTo((*flaps)[0])) {
                return false;
            }
        }
        for (const std::size_t i : {0, 1}) {
            if (!areApart(one[i].surface(), one[i].box(), other[1 - i].surface(),
                          other[1 - i].box(), margin)) {
                return false;
            }
        }
    }
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const Hinge hinge(one[i], other[i], *edges[i]->exactCurve, margin);
        if (!hinge.meetOnlyThere({}, {})) return false;
    }
    return true;
}

bool goesOnAlong(const geo::NurbsSurface& strip) {
    constexpr int kMost = 20;  // times cut in halves
    const auto goesOn = [&](const auto& again, const geo::Interval& v, int cuts) -> bool {
        const Net net = Net::of(strip, {strip.uRange(), v});
        if (net.points().empty()) return false;
        if (goOn(net.across(), net.turned().across())) return true;
        if (cuts == kMost) return false;
        const double middle = 0.5 * (v.min + v.max);
        return again(again, {v.min, middle}, cuts + 1) && again(again, {middle, v.max}, cuts + 1);
    };
    return goesOn(goesOn, strip.vRange(), 0);
}

bool isClearOfItself(const geo::NurbsSurface& surface, double margin) {
    const std::optional<DomeWall> dome = DomeWall::under(surface);
    if (dome && DomeWall::areLevel({&*dome}, kLevel * margin)) {
        return Folding(dome->wall(), margin).isClear();
    }
    return Folding(surface, margin).isClear();
}

bool meetOnlyAtTip(const std::vector<const topo::Edge*>& edges, const FaceDomain& a,
                   const FaceDomain& b, double margin) {
    const auto* onA = dynamic_cast<const geo::NurbsSurface*>(a.face->exactSurface.get());
    const auto* onB = dynamic_cast<const geo::NurbsSurface*>(b.face->exactSurface.get());
    if (onA == nullptr || onB == nullptr || edges.size() > 2) return false;
    const std::optional<DomeWall> one = DomeWall::under(*onA), other = DomeWall::under(*onB);
    if (!one || !other || !DomeWall::areLevel({&*one, &*other}, kLevel * margin)) return false;
    if (edges.empty()) {
        return areInPartsApart(InParts(partOver(one->wall(), wholeOf(one->wall()))),
                               InParts(partOver(other->wall(), wholeOf(other->wall()))), {},
                               margin);
    }
    // The walls meet at a side for each of the edges, which goes up all of the dome.
    std::vector<Sheet> sheetsA, sheetsB;
    for (const topo::Edge* edge : edges) {
        std::optional<Sheet> ofA = Sheet::under(*one, a, *edge, edges.size() == 2);
        std::optional<Sheet> ofB = Sheet::under(*other, b, *edge, edges.size() == 2);
        if (!ofA || !ofB || !meetOnlyAtSide(*ofA, *ofB, margin)) return false;
        sheetsA.push_back(std::move(*ofA));
        sheetsB.push_back(std::move(*ofB));
    }
    for (std::size_t i = 0; i < edges.size() && edges.size() == 2; ++i) {
        // Each half of the one beside the half of the other that is at the other side.
        if (!areInPartsApart(sheetsA[i].partsOf(0, 0), sheetsB[1 - i].partsOf(0, 0), {}, margin)) {
            return false;
        }
    }
    return true;
}

}  // namespace hz::model::exact
