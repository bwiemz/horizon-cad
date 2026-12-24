#include "RegionFacets.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horizon/geometry/Triangulate2D.h"
#include "horizon/math/Constants.h"

namespace hz::model::detail {

using math::Vec2;
using math::Vec3;

namespace {

/// How near a line of the grid a corner is on it, and how near one another two corners are on one
/// line along the way the surface is straight, in cells: at the least, rounding (nearOnLine); and
/// at the most, on a cell far smaller than the part.
constexpr double kOnLine = 1e-9;
constexpr double kMostOnLine = 1e-4;

/// How much of a cell a direction the surface is straight along is drawn as: so little that the
/// triangulation, which keeps points apart by their distance, joins each point to its neighbours
/// round the surface, and no triangle reaches past the next one.
constexpr double kFlattened = 1e-3;

/// How near the outline, in cells, a point of the grid inside is left out: one nearer would make
/// slivers along it.
constexpr double kKeepAway = 0.35;

/// How near two corners of one point are for their loops to touch there, in cells.
constexpr double kTouching = 1e-6;

/// How far such corners are moved apart, of the shortest chord beside them: far less than the
/// curves there rise off one another by the next corner, and still more than rounding.
constexpr double kApart = 1e-10;

double distanceToChord(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 ab = b - a;
    const double length2 = ab.lengthSquared();
    const double t = length2 > 0.0 ? std::clamp((p - a).dot(ab) / length2, 0.0, 1.0) : 0.0;
    return (p - (a + ab * t)).length();
}

/// How near is on one line (kOnLine) for corners up to @p slack off where they should be on
/// @p surface: a row of holes across a rod has its corners on lines along it, each hole's as far
/// off them as its fitted edges are.
double nearOnLine(const geo::Surface& surface, const RegionGrid& grid, double slack) {
    if (grid.bends(0) == grid.bends(1)) return kOnLine;
    const std::size_t along = grid.bends(0) ? 1 : 0;
    double wide = 0.0;
    for (const int end : {0, grid.cells[along]}) {
        const Vec2 a = along == 1 ? grid.node(0, end) : grid.node(end, 0);
        const Vec2 b = along == 1 ? grid.node(1, end) : grid.node(end, 1);
        wide = std::max(wide, (surface.evaluate(b.x, b.y) - surface.evaluate(a.x, a.y)).length());
    }
    return wide > 0.0 ? std::clamp(slack / wide, kOnLine, kMostOnLine) : kOnLine;
}

/// @p loops in cells of @p grid, a corner within @p onOne of a line that bounds strips or cells
/// moved onto it, and the corners of a surface straight one way that are on one line that way (a
/// slot's straight side) all given that line's own place.
std::vector<std::vector<Vec2>> inCells(const RegionGrid& grid,
                                       const std::vector<std::vector<RegionCorner>>& loops,
                                       double onOne) {
    std::vector<std::vector<Vec2>> out;
    out.reserve(loops.size());
    const auto onLine = [onOne](double x) {
        const double line = std::round(x);
        return std::abs(x - line) <= onOne ? line : x;
    };
    for (const auto& loop : loops) {
        std::vector<Vec2>& to = out.emplace_back();
        to.reserve(loop.size());
        for (const RegionCorner& corner : loop) {
            Vec2 p = grid.at(corner.uv);
            if (grid.bends(0)) p.x = onLine(p.x);
            if (grid.bends(1)) p.y = onLine(p.y);
            to.push_back(p);
        }
    }
    if (grid.bends(0) == grid.bends(1)) return out;
    const bool alongU = grid.bends(0);
    std::vector<double*> places;
    for (auto& loop : out) {
        for (Vec2& p : loop) places.push_back(alongU ? &p.x : &p.y);
    }
    std::sort(places.begin(), places.end(),
              [](const double* a, const double* b) { return *a < *b; });
    for (std::size_t first = 0; first < places.size();) {
        std::size_t last = first;
        double line = *places[first];
        while (last < places.size() && *places[last] - *places[first] <= onOne) {
            if (*places[last] == std::round(*places[last])) line = *places[last];
            ++last;
        }
        for (; first < last; ++first) *places[first] = line;
    }
    for (auto& loop : out) {
        for (Vec2& p : loop) (alongU ? p.y : p.x) *= kFlattened;
    }
    return out;
}

/// Moves the corners of @p at that are one point of space at one place, where two loops of
/// @p loops touch or one passes it twice, apart by a hair (kApart). Two that each go round a gap in
/// the region there go into it: the region runs on between them, through facets that have two
/// corners at that one point, and vanish. Two that each go round a part of the region of their own,
/// which meet only there, go into that.
void openTouching(const std::vector<std::vector<RegionCorner>>& loops,
                  std::vector<std::vector<Vec2>>& at) {
    struct Place {
        std::size_t loop;
        std::size_t corner;
    };
    std::unordered_map<std::size_t, std::vector<Place>> placesOf;
    for (std::size_t w = 0; w < loops.size(); ++w) {
        for (std::size_t k = 0; k < loops[w].size(); ++k) {
            placesOf[loops[w][k].point].push_back({w, k});
        }
    }
    double area = 0.0;
    for (std::size_t k = 0; k < at.front().size(); ++k) {
        area += at.front()[k].cross(at.front()[(k + 1) % at.front().size()]);
    }
    const double turn = area < 0.0 ? -1.0 : 1.0;  // the region is on the loops' left, or right
    std::vector<std::pair<Place, Vec2>> moves;
    for (const auto& [point, places] : placesOf) {
        if (places.size() < 2) continue;
        // Those at one place: a seam's two sides are a period apart, and a pole's stretch goes on.
        std::vector<char> done(places.size(), 0);
        for (std::size_t first = 0; first < places.size(); ++first) {
            if (done[first] != 0) continue;
            const Vec2 from = at[places[first].loop][places[first].corner];
            struct Corner {
                Place place;
                double way = 0.0;     ///< half way round the region's side of it
                double inside = 0.0;  ///< the angle through the region
            };
            std::vector<Corner> together;
            double shortest = std::numeric_limits<double>::infinity();
            for (std::size_t other = first; other < places.size(); ++other) {
                const Place& here = places[other];
                const std::vector<Vec2>& loop = at[here.loop];
                const Vec2 p = loop[here.corner];
                if (done[other] != 0 || (p - from).length() > kTouching) continue;
                done[other] = 1;
                const Vec2 before = loop[(here.corner + loop.size() - 1) % loop.size()] - p;
                const Vec2 after = loop[(here.corner + 1) % loop.size()] - p;
                const double shorter = std::min(before.length(), after.length());
                if (!(shorter > kTouching)) continue;
                shortest = std::min(shortest, shorter);
                double inside = turn * std::atan2(after.cross(before), after.dot(before));
                if (inside <= 0.0) inside += math::kTwoPi;
                together.push_back(
                    {here, std::atan2(after.y, after.x) + turn * 0.5 * inside, inside});
            }
            if (together.size() < 2) continue;
            for (const Corner& corner : together) {
                // Two gaps have less than a whole turn between them, and so have two parts; two
                // that run on together from here, with nothing between them, just that.
                const bool roundGap =
                    std::any_of(together.begin(), together.end(), [&](const Corner& other) {
                        return &other != &corner &&
                               corner.inside + other.inside > math::kTwoPi - 1e-9;
                    });
                const double outward = roundGap ? 1.0 : -1.0;
                moves.emplace_back(corner.place,
                                   from - Vec2(std::cos(corner.way), std::sin(corner.way)) *
                                              (outward * kApart * shortest));
            }
        }
    }
    for (const auto& [place, to] : moves) at[place.loop][place.corner] = to;
}

/// The grid's points strictly inside its box and no nearer than kKeepAway to a chord of @p loops or
/// to one of @p chords, row by row.
std::vector<std::pair<int, int>> nodesInside(const RegionGrid& grid,
                                             const std::vector<std::vector<Vec2>>& loops,
                                             const std::vector<std::array<Vec2, 2>>& chords) {
    const int nu = grid.cells[0];
    const int nv = grid.cells[1];
    if (nu < 2 || nv < 2) return {};
    const auto columns = static_cast<std::size_t>(nu - 1);
    std::vector<char> near(columns * static_cast<std::size_t>(nv - 1), 0);
    const auto first = [](double x) {
        return std::max(1, static_cast<int>(std::ceil(std::max(x - kKeepAway, 0.0))));
    };
    const auto last = [](double x, int cells) {
        return static_cast<int>(
            std::floor(std::min(x + kKeepAway, static_cast<double>(cells) - 0.5)));
    };
    const auto keepAwayFrom = [&](const Vec2& a, const Vec2& b) {
        for (int j = first(std::min(a.y, b.y)); j <= last(std::max(a.y, b.y), nv); ++j) {
            for (int i = first(std::min(a.x, b.x)); i <= last(std::max(a.x, b.x), nu); ++i) {
                if (distanceToChord({static_cast<double>(i), static_cast<double>(j)}, a, b) <
                    kKeepAway) {
                    near[static_cast<std::size_t>(j - 1) * columns +
                         static_cast<std::size_t>(i - 1)] = 1;
                }
            }
        }
    };
    for (const auto& loop : loops) {
        for (std::size_t k = 0; k < loop.size(); ++k) {
            keepAwayFrom(loop[k], loop[(k + 1) % loop.size()]);
        }
    }
    for (const auto& [a, b] : chords) keepAwayFrom(a, b);
    std::vector<std::pair<int, int>> out;
    for (int j = 1; j < nv; ++j) {
        for (int i = 1; i < nu; ++i) {
            if (near[static_cast<std::size_t>(j - 1) * columns + static_cast<std::size_t>(i - 1)] ==
                0) {
                out.emplace_back(i, j);
            }
        }
    }
    return out;
}

/// A region's pins put into its triangulation.
class Pinned {
public:
    /// @p at are @p loops in @p grid's cells (inCells), and @p triangulation of them alone so far.
    Pinned(const RegionGrid& grid, const std::vector<std::vector<RegionCorner>>& loops,
           const std::vector<std::vector<Vec2>>& at, const RegionPins& pins,
           geo::RegionTriangulation& triangulation) {
        // Where each is in the triangulation: on both sides of a seam two; outside the region none.
        std::vector<std::vector<Spot>> spots;
        for (std::size_t k = 0; k < pins.corners.size(); ++k) {
            const RegionCorner& pin = pins.corners[k];
            std::vector<Spot>& here = spots.emplace_back();
            std::size_t index = 0;
            for (std::size_t w = 0; w < loops.size(); ++w) {
                for (std::size_t c = 0; c < loops[w].size(); ++c, ++index) {
                    if (loops[w][c].point != pin.point) continue;
                    here.push_back({at[w][c], triangulation.result().boundaryVertex[index]});
                }
            }
            if (here.empty()) {
                Vec2 p = grid.at(pin.uv);
                if (grid.bends(0) != grid.bends(1)) (grid.bends(0) ? p.y : p.x) *= kFlattened;
                if (!triangulation.insert(p)) continue;
                here.push_back(
                    {p, static_cast<std::uint32_t>(triangulation.result().points.size() - 1)});
                inside_.push_back(k);
            }
            for (const Spot& spot : here) chords_.push_back({spot.place, spot.place});
        }
        for (const auto& line : pins.lines) {
            const Spot* from = nullptr;
            const Spot* to = nullptr;
            for (const Spot& a : spots[line[0]]) {
                for (const Spot& b : spots[line[1]]) {
                    if (from == nullptr ||
                        (b.place - a.place).length() < (to->place - from->place).length()) {
                        from = &a;
                        to = &b;
                    }
                }
            }
            if (from == nullptr || from->vertex == to->vertex ||
                !triangulation.join(from->vertex, to->vertex)) {
                continue;
            }
            chords_.push_back({from->place, to->place});
            sides_.insert({from->vertex, to->vertex});
            sides_.insert({to->vertex, from->vertex});
        }
        for (const auto& [a, b, c] : pins.whole) {
            if (spots[a].size() != 1 || spots[b].size() != 1 || spots[c].size() != 1) continue;
            whole_.push_back(
                {spots[a].front().place, spots[b].front().place, spots[c].front().place});
        }
    }

    /// Whether @p p is inside one of the pins' triangles that are to be one facet.
    bool keepsWhole(const Vec2& p) const {
        return std::any_of(whole_.begin(), whole_.end(), [&](const std::array<Vec2, 3>& t) {
            const double turn = (t[1] - t[0]).cross(t[2] - t[0]);
            return turn * (t[1] - t[0]).cross(p - t[0]) > 0.0 &&
                   turn * (t[2] - t[1]).cross(p - t[1]) > 0.0 &&
                   turn * (t[0] - t[2]).cross(p - t[2]) > 0.0;
        });
    }

    /// Which of the pins are points inside the region, in the order the triangulation has them
    /// after its outline's.
    const std::vector<std::size_t>& inside() const { return inside_; }
    /// The lines between them and the pins themselves, in cells.
    const std::vector<std::array<Vec2, 2>>& chords() const { return chords_; }
    /// The lines that are sides of triangles, each both ways, by the triangulation's points.
    const std::set<std::pair<std::uint32_t, std::uint32_t>>& sides() const { return sides_; }

private:
    struct Spot {
        Vec2 place;  ///< in cells
        std::uint32_t vertex = 0;
    };

    std::vector<std::size_t> inside_;
    std::vector<std::array<Vec2, 2>> chords_;
    std::set<std::pair<std::uint32_t, std::uint32_t>> sides_;
    std::vector<std::array<Vec2, 3>> whole_;
};

/// Lines across the strips of a surface straight one way, each between a stretch of the outline
/// whose corners stand off the strips it crosses (a hole's) and one that has its corners on their
/// lines (a rim): beyond them the strips are flat.
class Fences {
public:
    /// @p loops are the outline in @p grid's cells (inCells).
    Fences(const geo::Surface& surface, const RegionGrid& grid,
           const std::vector<std::vector<Vec2>>& loops)
        : surface_(surface), grid_(grid), alongU_(grid.bends(0)), columns_(grid.cells[bent()]) {
        if (grid.bends(0) == grid.bends(1) || columns_ < 1) return;
        gaps_.resize(static_cast<std::size_t>(columns_));
        measure(loops);
        lay();
    }

    /// Puts them into @p triangulation, whose points are the outline's corners so far, and the
    /// places a corner is wanted at into @p wanted.
    void putInto(geo::RegionTriangulation& triangulation, std::vector<Vec2>& wanted) const {
        for (const Fence& fence : fences_) {
            const double y = across(fence);
            std::int64_t last = -1;
            for (int line = fence.first; line <= fence.last + 1; ++line) {
                std::int64_t here = -1;
                if (line == 0 || line == columns_) {
                    const auto corner = cornerAt(line, y);
                    if (corner != nullptr) {
                        here = triangulation.result().boundaryVertex[corner->index];
                    } else {
                        wanted.push_back(uvOf(line, y));
                    }
                } else if (opensAt(line - 1, y) && opensAt(line, y) &&
                           triangulation.insert(alongU_ ? Vec2(line, y) : Vec2(y, line))) {
                    here = static_cast<std::int64_t>(triangulation.result().points.size()) - 1;
                }
                if (here >= 0 && last >= 0) {
                    triangulation.join(static_cast<std::uint32_t>(last),
                                       static_cast<std::uint32_t>(here));
                }
                last = here;
            }
        }
    }

private:
    /// A stretch across a column with nothing of the outline in it, between two that have.
    struct Gap {
        double low = 0.0;
        double high = 0.0;
        bool offBelow = false;  ///< corners of the one below stand off the column's strip
        bool offAbove = false;
    };
    struct Fence {
        int first = 0;  ///< the columns it crosses
        int last = 0;
        double low = 0.0;  ///< it lies between these
        double high = 0.0;
        bool offBelow = false;
    };
    struct Corner {
        double y = 0.0;
        std::size_t index = 0;  ///< among the outline's
    };

    /// Of a strip's width: a gap shallower than this has no room for a line of its own.
    static constexpr double kShallow = 0.1;

    std::size_t bent() const { return alongU_ ? 0 : 1; }
    Vec2 uvOf(double line, double y) const {
        y /= kFlattened;
        const double x = alongU_ ? line : y;
        const double other = alongU_ ? y : line;
        return {grid_.origin.x + grid_.step.x * x, grid_.origin.y + grid_.step.y * other};
    }
    Vec3 placeOf(double line, double y) const {
        const Vec2 uv = uvOf(line, y);
        return surface_.evaluate(uv.x, uv.y);
    }

    /// Finds each column's gaps inside the region, and the corners on the box's two sides.
    void measure(const std::vector<std::vector<Vec2>>& loops) {
        struct Stretch {
            double low, high;
            bool off;
        };
        std::vector<std::vector<Stretch>> stretches(gaps_.size());
        std::vector<std::vector<double>> crossings(gaps_.size());  // of each column's middle
        std::size_t index = 0;
        for (const auto& loop : loops) {
            for (std::size_t k = 0; k < loop.size(); ++k, ++index) {
                const Vec2 a = alongU_ ? loop[k] : Vec2(loop[k].y, loop[k].x);
                const Vec2& end = loop[(k + 1) % loop.size()];
                const Vec2 b = alongU_ ? end : Vec2(end.y, end.x);
                if (a.x == 0.0) sides_[0].push_back({a.y, index});
                if (a.x == static_cast<double>(columns_)) sides_[1].push_back({a.y, index});
                const double lo = std::min(a.x, b.x);
                const double hi = std::max(a.x, b.x);
                if (lo == hi && lo == std::floor(lo)) continue;  // along a line
                const int from = std::clamp(static_cast<int>(std::floor(lo)), 0, columns_ - 1);
                const int to = std::clamp(static_cast<int>(std::ceil(hi)) - 1, from, columns_ - 1);
                const auto yAt = [&](double x) {
                    return a.x == b.x ? a.y : a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x);
                };
                for (int c = from; c <= to; ++c) {
                    const double left = std::max(lo, static_cast<double>(c));
                    const double right = std::min(hi, static_cast<double>(c) + 1.0);
                    const double one = lo == hi ? a.y : yAt(left);
                    const double two = lo == hi ? b.y : yAt(right);
                    const bool on =
                        lo == static_cast<double>(c) && hi == static_cast<double>(c + 1);
                    const auto column = static_cast<std::size_t>(c);
                    stretches[column].push_back({std::min(one, two), std::max(one, two), !on});
                    const double middle = static_cast<double>(c) + 0.5;
                    if ((a.x <= middle) != (b.x <= middle)) {
                        crossings[column].push_back(yAt(middle));
                    }
                }
            }
        }
        for (std::size_t c = 0; c < gaps_.size(); ++c) {
            auto& all = stretches[c];
            std::sort(all.begin(), all.end(),
                      [](const Stretch& a, const Stretch& b) { return a.low < b.low; });
            std::sort(crossings[c].begin(), crossings[c].end());
            for (std::size_t k = 0; k < all.size();) {
                Stretch together = all[k++];
                while (k < all.size() && all[k].low <= together.high) {
                    together.high = std::max(together.high, all[k].high);
                    together.off = together.off || all[k].off;
                    ++k;
                }
                if (!gaps_[c].empty()) {
                    gaps_[c].back().high = together.low;
                    gaps_[c].back().offAbove = together.off;
                }
                if (k < all.size()) gaps_[c].push_back({together.high, 0.0, together.off, false});
            }
            // Those outside the region are in none: an even number of its chords below.
            const auto outside = [&](const Gap& gap) {
                const auto below = std::lower_bound(crossings[c].begin(), crossings[c].end(),
                                                    0.5 * (gap.low + gap.high));
                return (below - crossings[c].begin()) % 2 == 0;
            };
            gaps_[c].erase(std::remove_if(gaps_[c].begin(), gaps_[c].end(), outside),
                           gaps_[c].end());
        }
    }

    /// One for each run of columns whose gaps have such a stretch on the same side only and overlap
    /// well.
    void lay() {
        std::vector<std::size_t> open;  // those that reach the column before
        for (int c = 0; c < columns_; ++c) {
            std::vector<std::size_t> still;
            for (const Gap& gap : gaps_[static_cast<std::size_t>(c)]) {
                if (gap.offBelow == gap.offAbove) continue;
                const double height = gap.high - gap.low;
                const Vec3 foot = placeOf(c, gap.low);
                if ((placeOf(c, gap.high) - foot).length() <
                    kShallow * (placeOf(c + 1, gap.low) - foot).length()) {
                    continue;
                }
                bool joined = false;
                for (const std::size_t f : open) {
                    Fence& fence = fences_[f];
                    const double low = std::max(fence.low, gap.low);
                    const double high = std::min(fence.high, gap.high);
                    if (fence.last != c - 1 || fence.offBelow != gap.offBelow ||
                        high - low < 0.5 * std::min(height, fence.high - fence.low)) {
                        continue;
                    }
                    fence.last = c;
                    fence.low = low;
                    fence.high = high;
                    still.push_back(f);
                    joined = true;
                    break;
                }
                if (joined) continue;
                still.push_back(fences_.size());
                fences_.push_back({c, c, gap.low, gap.high, gap.offBelow});
            }
            open = std::move(still);
        }
    }

    /// Where @p fence lies: as far from the corners that stand off as a strip is wide there, or
    /// half way to the other stretch; and, where it reaches a side of the box, at a corner there.
    double across(const Fence& fence) const {
        const double height = fence.high - fence.low;
        const double by = fence.offBelow ? fence.low : fence.high;
        const Vec3 at = placeOf(fence.first, by);
        const double wide = (placeOf(fence.first + 1, by) - at).length();
        const double high =
            (placeOf(fence.first, fence.offBelow ? fence.high : fence.low) - at).length();
        const double share = high > 0.0 ? std::min(0.5, wide / high) : 0.5;
        const double best = fence.offBelow ? by + share * height : by - share * height;
        std::optional<double> corner;
        for (const int side : {0, 1}) {
            if (side == 0 ? fence.first != 0 : fence.last != columns_ - 1) continue;
            for (const Corner& c : sides_[static_cast<std::size_t>(side)]) {
                if (c.y <= fence.low + 0.05 * height || c.y >= fence.high - 0.05 * height) continue;
                if (!corner || std::abs(c.y - best) < std::abs(*corner - best)) corner = c.y;
            }
        }
        return corner.value_or(best);
    }

    const Corner* cornerAt(int line, double y) const {
        for (const Corner& corner : sides_[line == 0 ? 0 : 1]) {
            if (corner.y == y) return &corner;
        }
        return nullptr;
    }

    bool opensAt(int column, double y) const {
        const auto& gaps = gaps_[static_cast<std::size_t>(column)];
        return std::any_of(gaps.begin(), gaps.end(),
                           [y](const Gap& gap) { return gap.low < y && y < gap.high; });
    }

    const geo::Surface& surface_;
    const RegionGrid& grid_;
    bool alongU_;
    int columns_;
    std::vector<std::vector<Gap>> gaps_;
    std::array<std::vector<Corner>, 2> sides_;
    std::vector<Fence> fences_;
};

using Triangle = std::array<std::uint32_t, 3>;

/// A triangle's height over its longest side.
double heightOf(const Vec3& a, const Vec3& b, const Vec3& c) {
    const double longest = std::max({(b - a).length(), (c - b).length(), (a - c).length()});
    return longest > 0.0 ? (b - a).cross(c - a).length() / longest : 0.0;
}

using PointPair = std::pair<std::size_t, std::size_t>;

/// Turns the longest side of each of @p triangles that is no more than @p flat high (three corners
/// on one line of a cone, one of them its apex) to run from its middle corner to the triangle
/// beyond, but where that side is an outline's: none of them then has a corner on another's side.
/// @p pointOf is which point of space each corner is and @p place where; @p outline the
/// outline's chords, by their points, the lower first.
template <typename PlaceOf>
void turnFlatOnes(std::vector<Triangle>& triangles, const std::vector<std::size_t>& pointOf,
                  const PlaceOf& place, const std::set<PointPair>& outline, double flat) {
    const auto isFlat = [&](const Triangle& t) {
        return heightOf(place(t[0]), place(t[1]), place(t[2])) <= flat;
    };
    std::vector<std::size_t> todo;
    for (std::size_t t = 0; t < triangles.size(); ++t) {
        if (isFlat(triangles[t])) todo.push_back(t);
    }
    if (todo.empty()) return;
    std::map<PointPair, std::size_t> sideOf;
    const auto side = [&](const Triangle& t, std::size_t s) {
        return PointPair{pointOf[t[s]], pointOf[t[(s + 1) % 3]]};
    };
    const auto note = [&](std::size_t t) {
        for (std::size_t s = 0; s < 3; ++s) sideOf[side(triangles[t], s)] = t;
    };
    for (std::size_t t = 0; t < triangles.size(); ++t) note(t);
    for (std::size_t turns = 0; !todo.empty() && turns < 4 * triangles.size(); ++turns) {
        const std::size_t t = todo.back();
        todo.pop_back();
        const Triangle here = triangles[t];
        if (!isFlat(here)) continue;
        std::size_t longest = 0;
        double length = -1.0;
        for (std::size_t s = 0; s < 3; ++s) {
            const double l = (place(here[(s + 1) % 3]) - place(here[s])).length();
            if (l > length) {
                length = l;
                longest = s;
            }
        }
        const PointPair ends = side(here, longest);
        const PointPair back{ends.second, ends.first};
        if (outline.count(std::min(ends, back)) != 0) continue;
        const auto beyond = sideOf.find(back);
        if (beyond == sideOf.end() || beyond->second == t) continue;
        const std::size_t other = beyond->second;
        const Triangle there = triangles[other];
        std::size_t s = 0;
        while (s < 3 && side(there, s) != back) ++s;
        if (s == 3) continue;
        const std::uint32_t middle = here[(longest + 2) % 3];
        const std::uint32_t far = there[(s + 2) % 3];
        if (pointOf[middle] == pointOf[far]) continue;
        for (std::size_t k = 0; k < 3; ++k) {
            sideOf.erase(side(here, k));
            sideOf.erase(side(there, k));
        }
        triangles[t] = {there[(s + 1) % 3], far, middle};
        triangles[other] = {far, there[s], middle};
        for (const std::size_t made : {t, other}) {
            note(made);
            todo.push_back(made);
        }
    }
}

/// Which two triangles each side inside the region is shared by, and what they make together.
class Pairs {
public:
    using Side = std::pair<std::uint32_t, std::uint32_t>;

    /// Those of @p kept, each both ways, stay sides.
    Pairs(const std::vector<Triangle>& triangles, const std::vector<Vec2>& at,
          const std::set<Side>& kept)
        : triangles_(triangles), at_(at), kept_(kept) {}

    /// The triangles of each strip across the grid together, and in pairs those of a cell of it,
    /// where @p flat says that four corners are in one plane; the rest as they are.
    /// Counter-clockwise.
    template <typename Flat>
    std::vector<std::vector<std::uint32_t>> merged(const RegionGrid& grid, const Flat& flat) const {
        Sides sideOf;
        std::vector<char> taken(triangles_.size(), 0);
        std::vector<std::vector<std::uint32_t>> out;
        for (std::size_t t = 0; t < triangles_.size(); ++t) {
            for (std::size_t s = 0; s < 3; ++s) {
                const Side side{triangles_[t][s], triangles_[t][(s + 1) % 3]};
                if (kept_.count(side) == 0) sideOf[side] = t;
            }
        }
        if (grid.bends(0) != grid.bends(1)) {
            for (std::size_t t = 0; t < triangles_.size(); ++t) {
                if (taken[t] != 0) continue;
                auto strip = stripFrom(t, grid.bends(0), sideOf, taken, flat);
                if (!strip.empty()) out.push_back(std::move(strip));
            }
        }
        for (std::size_t t = 0; t < triangles_.size(); ++t) {
            if (taken[t] != 0) continue;
            for (std::size_t s = 0; s < 3 && taken[t] == 0; ++s) {
                const std::uint32_t a = triangles_[t][s];
                const std::uint32_t b = triangles_[t][(s + 1) % 3];
                const std::uint32_t c = triangles_[t][(s + 2) % 3];
                const auto other = sideOf.find({b, a});
                if (other == sideOf.end() || taken[other->second] != 0) continue;
                const Triangle& next = triangles_[other->second];
                const std::uint32_t d = next[0] != a && next[0] != b   ? next[0]
                                        : next[1] != a && next[1] != b ? next[1]
                                                                       : next[2];
                if (!isCell(grid, a, b, c, d) || !flat(a, d, b, c)) continue;
                taken[t] = taken[other->second] = 1;
                out.push_back({a, d, b, c});
            }
            if (taken[t] == 0) {
                taken[t] = 1;
                out.push_back({triangles_[t][0], triangles_[t][1], triangles_[t][2]});
            }
        }
        return out;
    }

private:
    using Sides = std::map<Side, std::size_t>;

    /// The strip triangle @p t is of: all the triangles joined to it with their corners on the same
    /// two lines the surface is straight along, as one facet, and marks them taken. Empty, with
    /// none marked, where it is by itself or they are not in one plane.
    template <typename Flat>
    std::vector<std::uint32_t> stripFrom(std::size_t t, bool alongU, const Sides& sideOf,
                                         std::vector<char>& taken, const Flat& flat) const {
        const auto lineOf = [&](std::uint32_t k) { return alongU ? at_[k].x : at_[k].y; };
        const auto linesOf = [&](const Triangle& corners) {
            const auto [lo, hi] =
                std::minmax({lineOf(corners[0]), lineOf(corners[1]), lineOf(corners[2])});
            return std::pair{lo, hi};
        };
        const auto lines = linesOf(triangles_[t]);
        const auto between = [&](const Triangle& corners) {
            return linesOf(corners) == lines &&
                   std::all_of(corners.begin(), corners.end(), [&](std::uint32_t k) {
                       return lineOf(k) == lines.first || lineOf(k) == lines.second;
                   });
        };
        if (!between(triangles_[t])) return {};
        std::vector<std::size_t> strip{t};
        std::set<std::size_t> in{t};
        std::map<std::uint32_t, std::uint32_t> next;  // round it
        for (std::size_t i = 0; i < strip.size(); ++i) {
            const Triangle& here = triangles_[strip[i]];
            for (std::size_t s = 0; s < 3; ++s) {
                const std::uint32_t a = here[s];
                const std::uint32_t b = here[(s + 1) % 3];
                const auto other = sideOf.find({b, a});
                if (other != sideOf.end() && in.count(other->second) != 0) continue;
                if (other != sideOf.end() && taken[other->second] == 0 &&
                    between(triangles_[other->second])) {
                    in.insert(other->second);
                    strip.push_back(other->second);
                }
            }
        }
        if (strip.size() < 2) return {};
        for (const std::size_t one : strip) {
            for (std::size_t s = 0; s < 3; ++s) {
                const std::uint32_t a = triangles_[one][s];
                const std::uint32_t b = triangles_[one][(s + 1) % 3];
                const auto other = sideOf.find({b, a});
                if (other != sideOf.end() && in.count(other->second) != 0) continue;
                if (!next.emplace(a, b).second) return {};  // it touches itself
            }
        }
        // From a corner that turns, so that its first three are in no line.
        std::vector<std::uint32_t> corners;
        std::uint32_t at = next.begin()->first;
        do {
            corners.push_back(at);
            const auto on = next.find(at);
            if (on == next.end() || corners.size() > next.size()) return {};
            at = on->second;
        } while (at != corners.front());
        if (corners.size() != next.size()) return {};  // round a hole
        const std::size_t n = corners.size();
        std::size_t first = 0;
        while (first < n && lineOf(corners[first]) == lineOf(corners[(first + 1) % n]) &&
               lineOf(corners[first]) == lineOf(corners[(first + 2) % n])) {
            ++first;
        }
        if (first == n) return {};
        std::rotate(corners.begin(), corners.begin() + static_cast<std::ptrdiff_t>(first),
                    corners.end());
        for (std::size_t k = 3; k < n; ++k) {
            if (!flat(corners[0], corners[1], corners[2], corners[k])) return {};
        }
        for (const std::size_t one : strip) taken[one] = 1;
        return corners;
    }

    /// Whether triangles (a, b, c) and (b, a, d) are the two halves of one cell of @p grid, or of
    /// one strip between two lines the surface is straight along: a-b its diagonal.
    bool isCell(const RegionGrid& grid, std::uint32_t a, std::uint32_t b, std::uint32_t c,
                std::uint32_t d) const {
        const Vec2& pa = at_[a];
        const Vec2& pb = at_[b];
        const Vec2& pc = at_[c];
        const Vec2& pd = at_[d];
        const auto acrossU = [&] { return pa.x != pb.x && squareX(pa, pb, pc, pd); };
        const auto acrossV = [&] { return pa.y != pb.y && squareY(pa, pb, pc, pd); };
        if (grid.bends(0) && grid.bends(1)) return acrossU() && acrossV();
        return grid.bends(1) ? acrossV() : acrossU();
    }
    static bool squareX(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
        return (c.x == a.x && d.x == b.x) || (c.x == b.x && d.x == a.x);
    }
    static bool squareY(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
        return (c.y == a.y && d.y == b.y) || (c.y == b.y && d.y == a.y);
    }

    const std::vector<Triangle>& triangles_;
    const std::vector<Vec2>& at_;
    const std::set<Side>& kept_;
};

/// How far @p d is off the plane of @p a, @p b and @p c; none where they are in a line.
double offPlane(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    const Vec3 n = (b - a).cross(c - a);
    const double length = n.length();
    return length > 0.0 ? std::abs((d - a).dot(n)) / length : 0.0;
}

}  // namespace

std::string outlineProblem(const std::vector<std::vector<RegionCorner>>& loops) {
    if (loops.empty()) return "it has no outline";
    std::vector<std::vector<Vec2>> at;
    at.reserve(loops.size());
    for (const auto& loop : loops) {
        std::vector<Vec2>& to = at.emplace_back();
        to.reserve(loop.size());
        for (const RegionCorner& corner : loop) to.push_back(corner.uv);
    }
    openTouching(loops, at);
    return geo::triangulateRegion(at.front(), {at.begin() + 1, at.end()}).problem;
}

RegionFacets cutRegion(const geo::Surface& surface, const RegionGrid& grid,
                       const std::vector<std::vector<RegionCorner>>& loops,
                       const std::vector<Vec3>& points, const RegionPins& pins, double flat,
                       double slack) {
    RegionFacets out;
    if (loops.empty() || loops.front().size() < 3) {
        out.problem = "its outline has fewer than three corners";
        return out;
    }
    std::vector<std::vector<Vec2>> cells = inCells(grid, loops, nearOnLine(surface, grid, slack));
    openTouching(loops, cells);
    // The outline by itself first: the points inside are of use only where it is sound.
    const std::vector<std::vector<Vec2>> holes(cells.begin() + 1, cells.end());
    geo::RegionTriangulation triangulation(cells.front(), holes);
    if (!triangulation.result().problem.empty()) {
        out.problem = triangulation.result().problem;
        return out;
    }
    const Pinned pinned(grid, loops, cells, pins, triangulation);
    for (const auto& [i, j] : nodesInside(grid, cells, pinned.chords())) {
        const Vec2 node(static_cast<double>(i), static_cast<double>(j));
        if (!pinned.keepsWhole(node)) triangulation.insert(node);
    }
    Fences(surface, grid, cells).putInto(triangulation, out.wanted);
    const geo::Triangulation2D& made = triangulation.result();

    // Which point of space, and which (u, v), each of the triangulation's points is.
    std::vector<std::size_t> pointOf;
    std::vector<Vec2> uvOf;
    pointOf.reserve(made.points.size());
    uvOf.reserve(made.points.size());
    for (const auto& loop : loops) {
        for (const RegionCorner& corner : loop) {
            pointOf.push_back(corner.point);
            uvOf.push_back(corner.uv);
        }
    }
    for (const std::size_t pin : pinned.inside()) {
        pointOf.push_back(pins.corners[pin].point);
        uvOf.push_back(pins.corners[pin].uv);
    }
    for (std::size_t k = pointOf.size(); k < made.points.size(); ++k) {
        // On the grid's lines; a fence's anywhere along one.
        const auto cell = [&](int direction, double x) {
            return grid.bends(direction) || grid.bends(0) == grid.bends(1) ? std::round(x)
                                                                           : x / kFlattened;
        };
        const Vec2 on(cell(0, made.points[k].x), cell(1, made.points[k].y));
        const Vec2 uv(grid.origin.x + grid.step.x * on.x, grid.origin.y + grid.step.y * on.y);
        pointOf.push_back(points.size() + out.inside.size());
        uvOf.push_back(uv);
        out.inside.push_back(surface.evaluate(uv.x, uv.y));
    }
    const auto place = [&](std::uint32_t k) -> const Vec3& {
        const std::size_t p = pointOf[k];
        return p < points.size() ? points[p] : out.inside[p - points.size()];
    };

    // A triangle with two corners at a pole is a side of its neighbours'.
    std::vector<Triangle> triangles;
    triangles.reserve(made.triangles.size());
    for (const Triangle& t : made.triangles) {
        if (pointOf[t[0]] == pointOf[t[1]] || pointOf[t[1]] == pointOf[t[2]] ||
            pointOf[t[2]] == pointOf[t[0]]) {
            continue;
        }
        triangles.push_back(t);
    }
    std::set<PointPair> chords;
    for (const auto& loop : loops) {
        for (std::size_t k = 0; k < loop.size(); ++k) {
            const PointPair chord{loop[k].point, loop[(k + 1) % loop.size()].point};
            chords.insert(std::min(chord, PointPair{chord.second, chord.first}));
        }
    }
    for (const auto& [a, b] : pinned.sides()) {
        if (pointOf[a] < pointOf[b]) chords.insert({pointOf[a], pointOf[b]});
    }
    turnFlatOnes(triangles, pointOf, place, chords, flat);
    auto facets =
        Pairs(triangles, made.points, pinned.sides())
            .merged(grid, [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
                return offPlane(place(a), place(b), place(c), place(d)) <= flat;
            });

    // In the grid's order, by the cell each one's middle is in.
    struct Placed {
        std::tuple<double, double, double, double> order;
        std::vector<std::uint32_t> corners;
    };
    std::vector<Placed> placed;
    placed.reserve(facets.size());
    for (auto& facet : facets) {
        Vec2 middle;
        for (const std::uint32_t k : facet) middle = middle + uvOf[k];
        middle = middle * (1.0 / static_cast<double>(facet.size()));
        const Vec2 cell = grid.at(middle);
        // The surface under it: a facet's middle is never on a pole. One no higher than its corners
        // may be off their places faces neither way.
        const Vec3 up = surface.normal(middle.x, middle.y);
        const Vec3& a = place(facet[0]);
        Vec3 normal;
        double across = 0.0;
        for (std::size_t k = 1; k + 1 < facet.size(); ++k) {
            const Vec3 b = place(facet[k]) - a;
            const Vec3 c = place(facet[k + 1]) - a;
            normal = normal + b.cross(c);
            across = std::max({across, b.length(), c.length()});
        }
        if (normal.dot(up) < 0.0 && normal.length() > slack * across) {
            out.problem = "a facet of it would face the other way from its surface";
            out.inside.clear();
            return out;
        }
        placed.push_back(
            {{std::floor(cell.y), std::floor(cell.x), cell.y, cell.x}, std::move(facet)});
    }
    std::stable_sort(placed.begin(), placed.end(),
                     [](const Placed& a, const Placed& b) { return a.order < b.order; });
    out.facets.reserve(placed.size());
    for (const Placed& facet : placed) {
        std::vector<std::size_t>& corners = out.facets.emplace_back();
        corners.reserve(facet.corners.size());
        for (const std::uint32_t k : facet.corners) corners.push_back(pointOf[k]);
    }
    return out;
}

}  // namespace hz::model::detail
