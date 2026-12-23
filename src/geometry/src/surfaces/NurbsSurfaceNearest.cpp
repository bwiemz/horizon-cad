// The nearest point of a B-spline surface, wherever on it that is (NurbsSurface::nearerThan).
//
// A rational surface lies in the hull of its control points, its weights being positive, and so
// does each part of it in the hull of that part's own, which halving the part draws ever closer
// round it. No point of a part is nearer than the box of its control points, nor than the plane
// square to the way to it that all of them lie beyond. The plane is what makes this quick: where
// a part faces the point, the hull is thinner than the part is wide by the square of its width.
//
// Neither tells the nearest point found from the ones beside it but in parts far smaller than it is
// off the surface. There the square of the distance does (isLowestIn), which is a polynomial over
// the square of the weight.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

namespace {

using math::Vec3;

/// A control point times its weight, and the weight.
struct Weighted {
    Vec3 at;
    double weight;
};

Weighted between(const Weighted& a, const Weighted& b, double part) {
    return {a.at * (1.0 - part) + b.at * part, a.weight * (1.0 - part) + b.weight * part};
}

/// A part of the surface over a box of its parameters, by the Bezier control points of its own
/// polynomials: (p + 1) rows of (q + 1).
struct Part {
    double u0, u1, v0, v1;
    std::vector<Weighted> net;
    double atLeast = 0.0;    // no point of it is nearer
    std::size_t number = 0;  // which of two as likely is looked at first

    bool operator<(const Part& other) const {  // a heap's first is its greatest
        if (atLeast != other.atLeast) return atLeast > other.atLeast;
        return number > other.number;
    }
};

/// How near @p point a box may come.
double leastFrom(const Vec3& point, const math::BoundingBox& box) {
    const Vec3 lo = box.min();
    const Vec3 hi = box.max();
    return Vec3{std::max({lo.x - point.x, 0.0, point.x - hi.x}),
                std::max({lo.y - point.y, 0.0, point.y - hi.y}),
                std::max({lo.z - point.z, 0.0, point.z - hi.z})}
        .length();
}

/// How near @p point the hull of @p net may come.
double leastFrom(const Vec3& point, const std::vector<Weighted>& net) {
    math::BoundingBox box;
    Vec3 middle;
    for (const Weighted& c : net) {
        const Vec3 p = c.at * (1.0 / c.weight);
        box.expand(p);
        middle += p;
    }
    const double off = leastFrom(point, box);
    const Vec3 way = middle * (1.0 / static_cast<double>(net.size())) - point;
    const double length = way.length();
    if (!(length > 0.0)) return off;
    double beyond = length;
    for (const Weighted& c : net) {
        beyond = std::min(beyond, (c.at * (1.0 / c.weight) - point).dot(way) / length);
    }
    return std::max(off, beyond);
}

/// The Bezier control points, over the span of @p knots from @p k to k + 1, of the polynomial of
/// @p degree whose control points there are @p points: each a blossom, the span's start taken for
/// as many of its arguments as it is from the last.
std::vector<Weighted> bezierOver(const std::vector<double>& knots, std::size_t k,
                                 std::size_t degree, const std::vector<Weighted>& points) {
    std::vector<Weighted> out;
    out.reserve(degree + 1);
    for (std::size_t i = 0; i <= degree; ++i) {
        std::vector<Weighted> d = points;
        for (std::size_t r = 1; r <= degree; ++r) {
            const double x = r <= i ? knots[k + 1] : knots[k];
            for (std::size_t j = degree; j >= r; --j) {
                const double from = knots[k - degree + j];
                const double to = knots[k + 1 + j - r];
                d[j] = between(d[j - 1], d[j], (x - from) / (to - from));
            }
        }
        out.push_back(d[degree]);
    }
    return out;
}

/// The two halves of @p part, along u or v.
std::pair<Part, Part> halvesOf(Part&& part, bool alongV, std::size_t p, std::size_t q) {
    const double middle = alongV ? 0.5 * (part.v0 + part.v1) : 0.5 * (part.u0 + part.u1);
    Part first = part;
    Part second = std::move(part);
    (alongV ? first.v1 : first.u1) = middle;
    (alongV ? second.v0 : second.u0) = middle;
    const std::size_t lines = alongV ? p + 1 : q + 1;
    const std::size_t degree = alongV ? q : p;
    for (std::size_t line = 0; line < lines; ++line) {
        const auto at = [&](std::size_t k) {
            return alongV ? line * (q + 1) + k : k * (q + 1) + line;
        };
        // De Casteljau's scheme in place: the second half is what is left, the first its starts.
        for (std::size_t r = 1; r <= degree; ++r) {
            for (std::size_t k = 0; k + r <= degree; ++k) {
                second.net[at(k)] = between(second.net[at(k)], second.net[at(k + 1)], 0.5);
            }
            first.net[at(r)] = second.net[at(0)];
        }
    }
    return {std::move(first), std::move(second)};
}

/// The binomial coefficients of @p n.
std::vector<double> binomials(std::size_t n) {
    std::vector<double> c(n + 1, 1.0);
    for (std::size_t k = 1; k <= n; ++k) {
        c[k] = c[k - 1] * static_cast<double>(n + 1 - k) / static_cast<double>(k);
    }
    return c;
}

/// The value and the slope at @p t, from 0 to 1, of the polynomial with the Bernstein coefficients
/// @p c, two or more.
std::pair<double, double> valueAndSlope(std::vector<double> c, double t) {
    const std::size_t degree = c.size() - 1;
    for (std::size_t r = degree; r > 1; --r) {
        for (std::size_t k = 0; k < r; ++k) c[k] = c[k] * (1.0 - t) + c[k + 1] * t;
    }
    return {c[0] * (1.0 - t) + c[1] * t, static_cast<double>(degree) * (c[1] - c[0])};
}

/// Whether no point of the surface over @p part is nearer @p point than the one at @p found, in it,
/// which is @p least from it, but by less than @p slack of that. The surface being A / w, g =
/// |A - w point|^2 - (least w)^2 is below nothing where it is nearer: where g bends up every way
/// over the part it is nowhere lower than its slope at @p found lets it fall, which is nothing
/// where the distance comes to rest there. Its second differences, from its Bernstein coefficients
/// of twice the degrees, bound how it bends. False says only that they do not show it.
bool isLowestIn(const Part& part, const Vec3& point, std::pair<double, double> found, double least,
                double slack, std::size_t p, std::size_t q) {
    const std::vector<double> inU = binomials(p);
    const std::vector<double> inV = binomials(q);
    const std::vector<double> inUU = binomials(2 * p);
    const std::vector<double> inVV = binomials(2 * q);
    std::vector<std::vector<double>> g(2 * p + 1, std::vector<double>(2 * q + 1, 0.0));
    std::vector<Vec3> off;
    off.reserve(part.net.size());
    double largest = 0.0;
    double lightest = std::numeric_limits<double>::infinity();
    for (const Weighted& c : part.net) {
        off.push_back(c.at - point * c.weight);
        largest = std::max(largest, off.back().lengthSquared());
        lightest = std::min(lightest, c.weight);
    }
    for (std::size_t a = 0; a < off.size(); ++a) {
        const std::size_t i = a / (q + 1);
        const std::size_t j = a % (q + 1);
        for (std::size_t b = a; b < off.size(); ++b) {
            const std::size_t k = b / (q + 1);
            const std::size_t l = b % (q + 1);
            const double both =
                off[a].dot(off[b]) - least * least * part.net[a].weight * part.net[b].weight;
            g[i + k][j + l] += (a == b ? 1.0 : 2.0) * both * inU[i] * inU[k] / inUU[i + k] *
                               inV[j] * inV[l] / inVV[j + l];
        }
    }
    // The least it bends along u and along v, and the most it twists, to rounding, over the part
    // from 0 to 1 each way.
    const double rounding = 64.0 * std::numeric_limits<double>::epsilon() * largest;
    double bendU = std::numeric_limits<double>::infinity();
    double bendV = bendU;
    double twist = 0.0;
    for (std::size_t i = 0; i <= 2 * p; ++i) {
        for (std::size_t j = 0; j <= 2 * q; ++j) {
            if (i >= 2) bendU = std::min(bendU, g[i][j] - 2.0 * g[i - 1][j] + g[i - 2][j]);
            if (j >= 2) bendV = std::min(bendV, g[i][j] - 2.0 * g[i][j - 1] + g[i][j - 2]);
            if (i >= 1 && j >= 1) {
                twist = std::max(twist,
                                 std::fabs(g[i][j] - g[i - 1][j] - g[i][j - 1] + g[i - 1][j - 1]));
            }
        }
    }
    const auto m = static_cast<double>(2 * p);
    const auto n = static_cast<double>(2 * q);
    bendU = m * (m - 1.0) * (bendU - rounding);
    bendV = n * (n - 1.0) * (bendV - rounding);
    twist = m * n * (twist + rounding);
    const double both = bendU * bendV - twist * twist;
    if (!(bendU > 0.0) || !(bendV > 0.0) || !(both > 0.0)) return false;
    const double s = (found.first - part.u0) / (part.u1 - part.u0);
    const double t = (found.second - part.v0) / (part.v1 - part.v0);
    std::vector<double> values;
    std::vector<double> slopes;
    values.reserve(g.size());
    slopes.reserve(g.size());
    for (const std::vector<double>& row : g) {
        const auto [value, slope] = valueAndSlope(row, t);
        values.push_back(value);
        slopes.push_back(slope);
    }
    const auto [here, slopeU] = valueAndSlope(std::move(values), s);
    const double slopeV = valueAndSlope(std::move(slopes), s).first;
    // How far the slope one way lets it fall: no farther than there is room for in the part, nor
    // than half of what it bends by at least that way, whatever it does the other, leaves it.
    const auto falls = [both](double slope, double from, double otherBend) {
        const double room = slope > 0.0 ? from : 1.0 - from;
        return std::min(std::fabs(slope) * room, slope * slope * otherBend / both);
    };
    const double lowest = here - falls(slopeU, s, bendV) - falls(slopeV, t, bendU) - rounding;
    return lowest >= -2.0 * slack * least * least * lightest * lightest;
}

/// The longest row of @p net's control polygon along v, or along u.
double longest(const std::vector<Weighted>& net, bool alongV, std::size_t p, std::size_t q) {
    double most = 0.0;
    for (std::size_t line = 0; line <= (alongV ? p : q); ++line) {
        double length = 0.0;
        for (std::size_t k = 0; k < (alongV ? q : p); ++k) {
            const Weighted& a = net[alongV ? line * (q + 1) + k : k * (q + 1) + line];
            const Weighted& b = net[alongV ? line * (q + 1) + k + 1 : (k + 1) * (q + 1) + line];
            length += (b.at * (1.0 / b.weight) - a.at * (1.0 / a.weight)).length();
        }
        most = std::max(most, length);
    }
    return most;
}

/// The spans of @p knots of any length: the index each starts at.
std::vector<std::size_t> spansOf(const std::vector<double>& knots, std::size_t degree,
                                 std::size_t points) {
    std::vector<std::size_t> spans;
    for (std::size_t k = degree; k < points; ++k) {
        if (knots[k + 1] > knots[k]) spans.push_back(k);
    }
    return spans;
}

}  // namespace

std::pair<double, double> NurbsSurface::downTo(const math::Vec3& point, double u, double v) const {
    constexpr int kSteps = 60;
    constexpr int kHalvings = 40;
    constexpr double kRounding = 8.0 * std::numeric_limits<double>::epsilon();
    // A step past an edge stops at it, and an edge holds what leads out of it.
    const auto keep = [](double t, double lo, double hi, bool closed) {
        if (!closed) return std::clamp(t, lo, hi);
        const double r = std::fmod(t - lo, hi - lo);
        return r < 0.0 ? r + hi : lo + r;
    };
    const auto held = [](double t, double gradient, double lo, double hi, bool closed) {
        return !closed && ((t <= lo && gradient > 0.0) || (t >= hi && gradient < 0.0));
    };
    SurfaceDerivatives at = derivatives(u, v);
    double here = (at.point - point).lengthSquared();
    for (int step = 0; step < kSteps; ++step) {
        const math::Vec3 r = at.point - point;
        double gu = r.dot(at.du);
        double gv = r.dot(at.dv);
        const double a = at.du.dot(at.du);
        const double b = at.du.dot(at.dv);
        const double c = at.dv.dot(at.dv);
        const bool heldU = held(u, gu, uMin(), uMax(), m_closedU);
        const bool heldV = held(v, gv, vMin(), vMax(), m_closedV);
        if (heldU) gu = 0.0;
        if (heldV) gv = 0.0;
        // Newton's step where the distance bends up every way left to it, and otherwise Gauss's,
        // which leads down wherever it is. Each parameter is measured by its own speed: where one's
        // dies out, as along an edge that comes to rest at its corner, the other's would leave it
        // no step at all.
        constexpr double kBends = 1e-6;
        constexpr double kDamping = 1e-9;
        double huu = a + r.dot(at.duu);
        double huv = heldU || heldV ? 0.0 : b + r.dot(at.duv);
        double hvv = c + r.dot(at.dvv);
        if (!(heldU || huu > kBends * a) || !(heldV || hvv > kBends * c) ||
            !(heldU || heldV || huu * hvv - huv * huv > kBends * huu * hvv)) {
            const double none = 1e-30 * (a + c) + 1e-300;
            huu = (1.0 + kDamping) * a + none;
            huv = heldU || heldV ? 0.0 : b;
            hvv = (1.0 + kDamping) * c + none;
        }
        const double det = huu * hvv - huv * huv;
        const double du = heldU ? 0.0 : heldV ? -gu / huu : (huv * gv - hvv * gu) / det;
        const double dv = heldV ? 0.0 : heldU ? -gv / hvv : (huv * gu - huu * gv) / det;
        // A step that promises less than rounding makes of the distance is the last, taken whole:
        // whether it leads down cannot be told, and no part of it would show it better.
        const bool last = !(-(gu * du + gv * dv) > kRounding * here);
        double part = 1.0;
        bool down = false;
        for (int k = 0; !down && k < kHalvings; ++k, part *= 0.5) {
            const double toU = keep(u + part * du, uMin(), uMax(), m_closedU);
            const double toV = keep(v + part * dv, vMin(), vMax(), m_closedV);
            const SurfaceDerivatives there = derivatives(toU, toV);
            const double gap = (there.point - point).lengthSquared();
            if (last && gap <= (1.0 + kRounding) * here) return {toU, toV};
            if (last) return {u, v};
            if (!(gap < here)) continue;
            down = true;
            u = toU;
            v = toV;
            at = there;
            here = gap;
        }
        if (!down) break;
    }
    return {u, v};
}

std::pair<double, double> NurbsSurface::nearerThan(const math::Vec3& point,
                                                   std::pair<double, double> best, double least,
                                                   double onIt, double byPart,
                                                   int& halvings) const {
    const int most = halvings;
    halvings = 0;
    const auto p = static_cast<std::size_t>(m_degreeU);
    const auto q = static_cast<std::size_t>(m_degreeV);
    const auto near = [&](double atLeast) {
        return least > onIt && atLeast < (1.0 - byPart) * least;
    };
    const auto settle = [&](double u, double v) {
        best = downTo(point, u, v);
        least = (evaluate(best.first, best.second) - point).length();
    };
    settle(best.first, best.second);
    std::vector<Part> parts;  // a heap, the likeliest first
    std::size_t made = 0;
    const auto add = [&](Part part) {
        part.atLeast = std::max(part.atLeast, leastFrom(point, part.net));
        part.number = made++;
        if (!near(part.atLeast)) return;
        parts.push_back(std::move(part));
        std::push_heap(parts.begin(), parts.end());
    };
    // First by the boxes of the surface's own control points, each row's over each span in v and
    // then the rows of each span in u, then by the hull of each part's Bezier ones.
    const std::vector<std::size_t> alongU = spansOf(m_knotsU, p, m_controlPoints.size());
    const std::vector<std::size_t> alongV = spansOf(m_knotsV, q, m_controlPoints.front().size());
    std::vector<math::BoundingBox> rows;
    rows.reserve(m_controlPoints.size() * alongV.size());
    for (const std::vector<math::Vec3>& row : m_controlPoints) {
        for (const std::size_t b : alongV) {
            math::BoundingBox& box = rows.emplace_back();
            for (std::size_t j = b - q; j <= b; ++j) box.expand(row[j]);
        }
    }
    std::vector<Weighted> own((p + 1) * (q + 1));
    for (const std::size_t a : alongU) {
        for (std::size_t k = 0; k < alongV.size(); ++k) {
            math::BoundingBox box;
            for (std::size_t i = a - p; i <= a; ++i) box.expand(rows[i * alongV.size() + k]);
            const double atLeast = leastFrom(point, box);
            if (!near(atLeast)) continue;
            const std::size_t b = alongV[k];
            for (std::size_t i = 0; i <= p; ++i) {
                for (std::size_t j = 0; j <= q; ++j) {
                    const double w = m_weights[a - p + i][b - q + j];
                    own[i * (q + 1) + j] = {m_controlPoints[a - p + i][b - q + j] * w, w};
                }
            }
            Part part{m_knotsU[a], m_knotsU[a + 1], m_knotsV[b], m_knotsV[b + 1], own, atLeast};
            std::vector<Weighted> line;
            for (std::size_t i = 0; i <= p; ++i) {
                const auto row = part.net.begin() + static_cast<std::ptrdiff_t>(i * (q + 1));
                line.assign(row, row + static_cast<std::ptrdiff_t>(q + 1));
                line = bezierOver(m_knotsV, b, q, line);
                std::copy(line.begin(), line.end(), row);
            }
            for (std::size_t j = 0; j <= q; ++j) {
                line.clear();
                for (std::size_t i = 0; i <= p; ++i) line.push_back(part.net[i * (q + 1) + j]);
                line = bezierOver(m_knotsU, a, p, line);
                for (std::size_t i = 0; i <= p; ++i) part.net[i * (q + 1) + j] = line[i];
            }
            add(std::move(part));
        }
    }
    while (!parts.empty() && near(parts.front().atLeast) && halvings < most) {
        std::pop_heap(parts.begin(), parts.end());
        Part part = std::move(parts.back());
        parts.pop_back();
        const bool holdsBest = part.u0 <= best.first && best.first <= part.u1 &&
                               part.v0 <= best.second && best.second <= part.v1;
        if (holdsBest && isLowestIn(part, point, best, least, byPart, p, q)) continue;
        const double u = 0.5 * (part.u0 + part.u1);
        const double v = 0.5 * (part.v0 + part.v1);
        if ((evaluate(u, v) - point).length() < least) {
            settle(u, v);
            if (!near(part.atLeast)) continue;
        }
        ++halvings;
        const bool alongV = longest(part.net, true, p, q) > longest(part.net, false, p, q);
        auto [first, second] = halvesOf(std::move(part), alongV, p, q);
        add(std::move(first));
        add(std::move(second));
    }
    return best;
}

}  // namespace hz::geo
