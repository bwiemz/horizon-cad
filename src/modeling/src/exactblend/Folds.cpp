#include "Folds.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/Curve2D.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// The control points of a part of a B-spline in rows, with their weights.
class Net {
public:
    Net(std::size_t rows, std::size_t columns) : m_rows(rows), m_columns(columns) {
        m_points.resize(rows * columns);
        m_weights.resize(rows * columns);
    }

    /// That of @p surface over @p box: a row for each step along u.
    static Net of(const geo::NurbsSurface& surface, const geo::intersect::UvBox& box) {
        const auto part = surface.toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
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

/// Whether two parts, whose first rows are the same stretch of an edge, meet only there.
bool goApart(const Net& a, const Net& b) {
    std::vector<Vec3> ways = a.across();
    for (const Vec3& way : b.across()) ways.push_back(way * -1.0);
    return goOn(ways, a.alongFirst());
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

    /// Turns it round, so that it goes along the edge the other way.
    void turn() { m_isTurned = !m_isTurned; }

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

    /// The net of @p cell with the edge's side of it first.
    Net netOf(const Cell& cell) const {
        const Net net = m_isAlongV ? cell.net : cell.net.turned();
        return m_isAtMax ? net.reversed() : net;
    }

    static int countOf(const Cell& cell) { return 1 << cell.cuts; }

private:
    Sheet(Cells cells, const geo::intersect::UvBox& box, bool isAlongV, bool isAtMax)
        : m_cells(std::move(cells)), m_box(box), m_isAlongV(isAlongV), m_isAtMax(isAtMax) {}

    Cells m_cells;
    geo::intersect::UvBox m_box;
    bool m_isAlongV, m_isAtMax, m_isTurned = false;
};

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

/// Whether two cells of one surface meet where they have no side or corner in common.
class Folding {
public:
    Folding(const geo::NurbsSurface& surface, double margin)
        : m_cells(surface, {surface.uRange(), surface.vRange()}, alongFor(surface.closedU()),
                  alongFor(surface.closedV())),
          m_margin(margin) {}

    bool isClear() { return areClear(m_cells.first()); }

private:
    static constexpr int kMost = 7;  ///< times a cell is cut

    /// Six to begin with where it closes: none is then beside another twice, and two beside each
    /// other go less than half round.
    static int alongFor(bool isClosed) { return isClosed ? 6 : 1; }

    Cells m_cells;
    double m_margin;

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

}  // namespace

bool meetOnlyAt(const topo::Edge& edge, const FaceDomain& a, const FaceDomain& b, double margin) {
    std::optional<Sheet> one = Sheet::of(a, edge);
    std::optional<Sheet> other = Sheet::of(b, edge);
    if (!one || !other) return false;
    // Both are to be at the same place as far along the edge.
    const auto isInStep = [&] {
        constexpr int kPlaces = 4;
        for (int i = 0; i <= kPlaces; ++i) {
            const double along = static_cast<double>(i) / kPlaces;
            if (one->onEdge(along).distanceTo(other->onEdge(along)) > margin) return false;
        }
        return true;
    };
    if (!isInStep()) {
        other->turn();
        if (!isInStep()) return false;
    }
    return meetOnlyThere(*one, one->cells().first().front(), *other, other->cells().first().front(),
                         margin);
}

bool isClearOfItself(const geo::NurbsSurface& surface, double margin) {
    return Folding(surface, margin).isClear();
}

}  // namespace hz::model::exact
