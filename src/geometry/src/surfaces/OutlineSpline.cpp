// The outlines of a B-spline surface. See Outline.h.
//
// Seen by the viewer, the surface is a map from (u, v) to the plane, X(u, v) and Y(u, v), and its
// normal's part toward them is g = X_u Y_v - X_v Y_u: a polynomial over each pair of knot spans
// (times a power of the weight, which is positive, for a rational one). Its Bernstein coefficients
// bound it, and those of its derivatives bound them. So each span is halved until every part of it
// either has no root of g inside, or has g rise all the way across it one way, u or v: the roots
// are then one place at most on each line that way, found by halving, and they make as many
// stretches as g's roots along the part's two sides say. The stretches are joined end to end.
//
// What the coefficients cannot tell from 0 is 0. Where that is so along the line between two spans,
// or all over a span that is flat and seen edge on, the next coefficients beside the line say which
// way the surface faces there, and the line is an outline where its two sides differ.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "../BezierSpan.h"
#include "OutlineFit.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"

namespace hz::geo::detail {

namespace {

using bezier::bezierOver;
using bezier::binomials;
using bezier::Weighted;
using intersect::UvBox;
using math::Vec2;
using math::Vec3;

/// A coefficient this fraction of the largest that g could have is 0, but for rounding.
constexpr double kNoise = 1e-13;
/// A whole span is seen edge on where it covers a strip narrower than the tolerance and leans to
/// the viewer by less than this besides.
constexpr double kLevel = 0.02;
/// A box that is all of a closed surface's range but for this part of it goes round it.
constexpr double kWhole = 1e-8;
/// A part of a span that covers a strip narrower than this fraction of the tolerance has no outline
/// of its own, and one that goes through it is seen on the strip, whichever way it goes there.
constexpr double kSliver = 1e-3;
/// Where a part is halved: off its middle, where an outline of a surface that is the same on both
/// sides of it would run along the cut.
constexpr double kCut = 0.4837;
/// Two stretches whose ends are within this fraction of the tolerance of one another go on from
/// each other, unless that is seen to be back. (Where second derivatives jump, at a knot of a
/// surface of degree 2 say, an outline has a corner. Both its sides are square to the normal there,
/// and so the viewer sees it go straight on, or come back on itself: a cusp, where it ends.)
constexpr double kJoined = 0.5;
/// What goes along the line of sight but for less than this cannot be said to be seen going on or
/// back.
constexpr double kSeen = 1e-3;
constexpr double kMostJump = 0.05;
/// No more than this part of the surface's size, and of its range, is taken to be missing between
/// two stretches, and nothing where so many ends are loose.
constexpr double kMostMissing = 0.1;
/// Both go on that way within what this is the cosine of.
constexpr double kMissingBend = 0.9;
constexpr std::size_t kMostLoose = 400;
/// The most parts that are looked at before the surface is given up.
constexpr int kMostParts = 200000;

/// A polynomial of one variable from 0 to 1 by its Bernstein coefficients.
using Line = std::vector<double>;

double valueOf(Line c, double t) {
    for (std::size_t r = c.size() - 1; r > 0; --r) {
        for (std::size_t k = 0; k < r; ++k) c[k] = c[k] * (1.0 - t) + c[k + 1] * t;
    }
    return c[0];
}

/// A polynomial of two variables, each from 0 to 1, by its Bernstein coefficients: rows of u.
struct Net {
    std::size_t p = 0, q = 0;
    std::vector<double> c;

    Net(std::size_t inU, std::size_t inV) : p(inU), q(inV), c((inU + 1) * (inV + 1), 0.0) {}
    double& at(std::size_t i, std::size_t j) { return c[i * (q + 1) + j]; }
    double at(std::size_t i, std::size_t j) const { return c[i * (q + 1) + j]; }

    double least() const { return *std::min_element(c.begin(), c.end()); }
    double most() const { return *std::max_element(c.begin(), c.end()); }
    double largest() const { return std::max(-least(), most()); }

    /// Its coefficients along u = 0 or 1, @p in rows from there, or v.
    Line alongV(bool atEnd, std::size_t in = 0) const {
        Line line(q + 1);
        const std::size_t i = atEnd ? p - in : in;
        for (std::size_t j = 0; j <= q; ++j) line[j] = at(i, j);
        return line;
    }
    Line alongU(bool atEnd, std::size_t in = 0) const {
        Line line(p + 1);
        const std::size_t j = atEnd ? q - in : in;
        for (std::size_t i = 0; i <= p; ++i) line[i] = at(i, j);
        return line;
    }

    /// Its values along the line u = @p u, and v = @p v.
    Line atU(double u) const {
        Line line(q + 1);
        Line column(p + 1);
        for (std::size_t j = 0; j <= q; ++j) {
            for (std::size_t i = 0; i <= p; ++i) column[i] = at(i, j);
            line[j] = valueOf(column, u);
        }
        return line;
    }
    Line atV(double v) const {
        Line line(p + 1);
        for (std::size_t i = 0; i <= p; ++i) {
            line[i] = valueOf(Line(c.begin() + static_cast<std::ptrdiff_t>(i * (q + 1)),
                                   c.begin() + static_cast<std::ptrdiff_t>((i + 1) * (q + 1))),
                              v);
        }
        return line;
    }
};

Net byU(const Net& n) {
    Net d(n.p == 0 ? 0 : n.p - 1, n.q);
    if (n.p == 0) return d;
    for (std::size_t i = 0; i < n.p; ++i) {
        for (std::size_t j = 0; j <= n.q; ++j) {
            d.at(i, j) = static_cast<double>(n.p) * (n.at(i + 1, j) - n.at(i, j));
        }
    }
    return d;
}

Net byV(const Net& n) {
    Net d(n.p, n.q == 0 ? 0 : n.q - 1);
    if (n.q == 0) return d;
    for (std::size_t i = 0; i <= n.p; ++i) {
        for (std::size_t j = 0; j < n.q; ++j) {
            d.at(i, j) = static_cast<double>(n.q) * (n.at(i, j + 1) - n.at(i, j));
        }
    }
    return d;
}

Net operator*(const Net& a, const Net& b) {
    Net out(a.p + b.p, a.q + b.q);
    const auto au = binomials(a.p), av = binomials(a.q);
    const auto bu = binomials(b.p), bv = binomials(b.q);
    const auto ou = binomials(out.p), ov = binomials(out.q);
    for (std::size_t i = 0; i <= a.p; ++i) {
        for (std::size_t j = 0; j <= a.q; ++j) {
            const double x = a.at(i, j) * au[i] * av[j];
            for (std::size_t k = 0; k <= b.p; ++k) {
                for (std::size_t l = 0; l <= b.q; ++l) {
                    out.at(i + k, j + l) += x * b.at(k, l) * bu[k] * bv[l];
                }
            }
        }
    }
    for (std::size_t i = 0; i <= out.p; ++i) {
        for (std::size_t j = 0; j <= out.q; ++j) out.at(i, j) /= ou[i] * ov[j];
    }
    return out;
}

Net combined(Net a, const Net& b, double sign) {
    for (std::size_t k = 0; k < a.c.size(); ++k) a.c[k] += sign * b.c[k];
    return a;
}

/// The two parts of @p n either side of kCut, along u or v.
std::pair<Net, Net> cut(const Net& n, bool alongV) {
    Net first = n;
    Net second = n;
    const std::size_t lines = alongV ? n.p + 1 : n.q + 1;
    const std::size_t degree = alongV ? n.q : n.p;
    for (std::size_t line = 0; line < lines; ++line) {
        const auto at = [&](std::size_t k) {
            return alongV ? line * (n.q + 1) + k : k * (n.q + 1) + line;
        };
        for (std::size_t r = 1; r <= degree; ++r) {
            for (std::size_t k = 0; k + r <= degree; ++k) {
                second.c[at(k)] = second.c[at(k)] * (1.0 - kCut) + second.c[at(k + 1)] * kCut;
            }
            first.c[at(r)] = second.c[at(0)];
        }
    }
    return {std::move(first), std::move(second)};
}

/// The roots of @p line between @p lo and @p hi of its variable, in order, where it changes sign;
/// its coefficients no larger than @p zero are 0.
void rootsOf(const Line& line, double lo, double hi, double zero, std::vector<double>& roots) {
    int changes = 0;
    double last = 0.0;
    for (const double c : line) {
        if (std::abs(c) <= zero) continue;
        if (last != 0.0 && (c < 0.0) != (last < 0.0)) ++changes;
        last = c;
    }
    if (changes == 0) return;
    const double width = hi - lo;
    if (changes == 1 || width <= 1e-14) {
        // One, by halving.
        double a = 0.0;
        double b = 1.0;
        const bool rises = last > 0.0;
        for (int k = 0; k < 60; ++k) {
            const double m = 0.5 * (a + b);
            if (m <= a || m >= b) break;
            ((valueOf(line, m) > 0.0) == rises ? b : a) = m;
        }
        roots.push_back(lo + width * 0.5 * (a + b));
        return;
    }
    Line first = line;
    Line second = line;
    for (std::size_t r = 1; r < line.size(); ++r) {
        for (std::size_t k = 0; k + r < line.size(); ++k) {
            second[k] = second[k] * (1.0 - kCut) + second[k + 1] * kCut;
        }
        first[r] = second[0];
    }
    rootsOf(first, lo, lo + width * kCut, zero, roots);
    rootsOf(second, lo + width * kCut, hi, zero, roots);
}

/// Where @p line, which has one, is 0 between 0 and 1; it rises all the way where @p rises.
double rootOf(const Line& line, bool rises) {
    double a = 0.0;
    double b = 1.0;
    for (int k = 0; k < 60; ++k) {
        const double m = 0.5 * (a + b);
        if (m <= a || m >= b) break;
        ((valueOf(line, m) > 0.0) == rises ? b : a) = m;
    }
    return 0.5 * (a + b);
}

/// @p n without what makes it 0 all along a side: where the first row of it, or the last, is no
/// larger than @p zero, it is u, or 1 - u, times a polynomial of one degree less, which is what is
/// left. So with v. (Along a pole of the surface g is 0, whichever way that is looked at.)
Net withoutSides(Net n, double zero) {
    const auto none = [zero](const Line& line) {
        return std::all_of(line.begin(), line.end(),
                           [zero](double c) { return std::abs(c) <= zero; });
    };
    for (const bool atEnd : {false, true}) {
        while (n.p > 0 && none(n.alongV(atEnd))) {
            Net less(n.p - 1, n.q);
            for (std::size_t i = 0; i < n.p; ++i) {
                const double part =
                    static_cast<double>(n.p) / static_cast<double>(atEnd ? n.p - i : i + 1);
                for (std::size_t j = 0; j <= n.q; ++j) {
                    less.at(i, j) = n.at(atEnd ? i : i + 1, j) * part;
                }
            }
            n = std::move(less);
        }
        while (n.q > 0 && none(n.alongU(atEnd))) {
            Net less(n.p, n.q - 1);
            for (std::size_t j = 0; j < n.q; ++j) {
                const double part =
                    static_cast<double>(n.q) / static_cast<double>(atEnd ? n.q - j : j + 1);
                for (std::size_t i = 0; i <= n.p; ++i) {
                    less.at(i, j) = n.at(i, atEnd ? j : j + 1) * part;
                }
            }
            n = std::move(less);
        }
    }
    return n;
}

/// A part of the surface: g over a box of its parameters, inside one pair of spans.
struct Part {
    double u0, u1, v0, v1;
    Net g;
    double wide, tall;  ///< about how long it is along u, and along v
    double share;       ///< of the span's parameters
};

/// One pair of spans.
struct Patch {
    double u0, u1, v0, v1;
    Net g;
    double zero = 0.0;    ///< a coefficient of g no larger is 0
    double wide = 0.0;    ///< about how long it is along u
    double tall = 0.0;    ///< and along v
    bool edgeOn = false;  ///< all of it covers next to nothing
};

/// The place at @p uv of a course over @p surface that goes the way @p along there.
OutlinePlace placeOn(const NurbsSurface& surface, const Vec2& uv, const Vec2& along) {
    OutlinePlace place;
    place.uv = uv;
    const SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
    place.point = d.point;
    const Vec3 speed = d.du * along.x + d.dv * along.y;
    const double fast = speed.length();
    if (fast > 0.0) {
        place.way = speed / fast;
        place.turns = along * (1.0 / fast);
    }
    return place;
}

/// Finds the stretches of the outlines of one surface.
class Finder {
public:
    Finder(const NurbsSurface& surface, const NurbsSurface& net, const Vec3& toViewer,
           double tolerance)
        : surface_(surface), toViewer_(toViewer), axes_(toViewer), tolerance_(tolerance) {
        const std::vector<double> us = spansOf(net.knotsU(), net.degreeU());
        const std::vector<double> vs = spansOf(net.knotsV(), net.degreeV());
        columns_ = vs.size() - 1;
        for (std::size_t i = 0; i + 1 < us.size(); ++i) {
            for (std::size_t j = 0; j + 1 < vs.size(); ++j) {
                patches_.push_back(patchOf(net, us[i], us[i + 1], vs[j], vs[j + 1]));
            }
        }
        leaveOutHairs();
    }

    bool edgeOn() const {
        return std::all_of(patches_.begin(), patches_.end(),
                           [](const Patch& p) { return p.edgeOn; });
    }

    /// @p closedU, @p closedV: whether the surface's two ends are one line, no edge of it.
    void find(bool closedU, bool closedV) {
        for (const Patch& p : patches_) {
            if (p.edgeOn) continue;
            within({p.u0, p.u1, p.v0, p.v1, withoutSides(p.g, p.zero), p.wide, p.tall, 1.0},
                   p.zero);
        }
        const std::size_t rows = patches_.size() / columns_;
        for (std::size_t i = 0; i < rows; ++i) {
            for (std::size_t j = 0; j < columns_; ++j) {
                const Patch& p = patches_[i * columns_ + j];
                if (i + 1 < rows || (closedU && rows > 0)) {
                    between(p, patches_[((i + 1) % rows) * columns_ + j], false);
                }
                if (j + 1 < columns_ || closedV) {
                    between(p, patches_[i * columns_ + (j + 1) % columns_], true);
                }
            }
        }
    }

    /// About how large the surface is.
    double size() const {
        double most = 0.0;
        for (const Patch& p : patches_) most = std::max({most, p.wide, p.tall});
        return most;
    }

    std::vector<OutlineStretch> found;
    bool gaveUp = false;

private:
    /// Leaves out the spans that are as narrow as a hair all along, as one between a knot and the
    /// end of a box that rounding put beside it: an outline comes out of it where it went in, as
    /// near as can be told, and which way so little of a surface faces says nothing.
    void leaveOutHairs() {
        const std::size_t rows = patches_.size() / columns_;
        const double hair = kOutlineShare * tolerance_;
        std::vector<char> row(rows, 0);
        std::vector<char> column(columns_, 0);
        for (std::size_t i = 0; i < rows; ++i) {
            for (std::size_t j = 0; j < columns_; ++j) {
                const Patch& p = patches_[i * columns_ + j];
                if (p.wide > hair) row[i] = 1;
                if (p.tall > hair) column[j] = 1;
            }
        }
        const auto left = std::count(column.begin(), column.end(), 1);
        if (left == 0 || std::count(row.begin(), row.end(), 1) == 0) return;
        std::vector<Patch> some;
        for (std::size_t i = 0; i < rows; ++i) {
            for (std::size_t j = 0; j < columns_; ++j) {
                if (row[i] == 0 || column[j] == 0) continue;
                some.push_back(std::move(patches_[i * columns_ + j]));
            }
        }
        patches_ = std::move(some);
        columns_ = static_cast<std::size_t>(left);
    }

    static std::vector<double> spansOf(const std::vector<double>& knots, int degree) {
        std::vector<double> ends;
        for (std::size_t k = static_cast<std::size_t>(degree);
             k + static_cast<std::size_t>(degree) < knots.size(); ++k) {
            if (ends.empty() || knots[k] > ends.back()) ends.push_back(knots[k]);
        }
        return ends;
    }

    static std::size_t spanAt(const std::vector<double>& knots, double from) {
        const auto after = std::upper_bound(knots.begin(), knots.end(), from);
        return static_cast<std::size_t>(after - knots.begin()) - 1;
    }

    Patch patchOf(const NurbsSurface& net, double u0, double u1, double v0, double v1) const {
        const auto p = static_cast<std::size_t>(net.degreeU());
        const auto q = static_cast<std::size_t>(net.degreeV());
        const std::size_t ku = spanAt(net.knotsU(), u0);
        const std::size_t kv = spanAt(net.knotsV(), v0);
        // Along v for each row of the span's control points, and then along u.
        const Vec3 origin = net.controlPoints()[ku - p][kv - q];
        std::vector<std::vector<Weighted>> rows;
        for (std::size_t i = 0; i <= p; ++i) {
            std::vector<Weighted> points;
            for (std::size_t j = 0; j <= q; ++j) {
                const double w = net.weights()[ku - p + i][kv - q + j];
                points.push_back({(net.controlPoints()[ku - p + i][kv - q + j] - origin) * w, w});
            }
            rows.push_back(bezierOver(net.knotsV(), kv, q, points));
        }
        Net x(p, q), y(p, q), w(p, q);
        std::vector<std::vector<Vec3>> at(p + 1, std::vector<Vec3>(q + 1));
        double lightest = 1e300;
        double heaviest = 0.0;
        for (std::size_t j = 0; j <= q; ++j) {
            std::vector<Weighted> column;
            for (std::size_t i = 0; i <= p; ++i) column.push_back(rows[i][j]);
            const std::vector<Weighted> line = bezierOver(net.knotsU(), ku, p, column);
            for (std::size_t i = 0; i <= p; ++i) {
                x.at(i, j) = line[i].at.dot(axes_.right);
                y.at(i, j) = line[i].at.dot(axes_.up);
                w.at(i, j) = line[i].weight;
                at[i][j] = line[i].at * (1.0 / line[i].weight);
                lightest = std::min(lightest, line[i].weight);
                heaviest = std::max(heaviest, line[i].weight);
            }
        }
        Patch out{u0, u1, v0, v1, Net(0, 0)};
        for (std::size_t j = 0; j <= q; ++j) {
            double length = 0.0;
            for (std::size_t i = 0; i < p; ++i) length += (at[i + 1][j] - at[i][j]).length();
            out.wide = std::max(out.wide, length);
        }
        for (std::size_t i = 0; i <= p; ++i) {
            double length = 0.0;
            for (std::size_t j = 0; j < q; ++j) length += (at[i][j + 1] - at[i][j]).length();
            out.tall = std::max(out.tall, length);
        }
        const Net xu = byU(x), xv = byV(x), yu = byU(y), yv = byV(y);
        double times = 1.0;
        if (heaviest - lightest <= 1e-14 * heaviest) {
            out.g = combined(xu * yv, xv * yu, -1.0);
            times = heaviest * heaviest;
        } else {
            const Net wu = byU(w), wv = byV(w);
            out.g = w * combined(xu * yv, xv * yu, -1.0);
            out.g = combined(std::move(out.g), x * combined(wu * yv, wv * yu, -1.0), -1.0);
            out.g = combined(std::move(out.g), y * combined(wu * xv, wv * xu, -1.0), 1.0);
            times = heaviest * heaviest * heaviest;
        }
        // From here on it is as large as the area that the span covers.
        for (double& c : out.g.c) c /= times;
        out.zero = kNoise * static_cast<double>(p * q) * out.wide * out.tall;
        // A narrow one covers little whichever way it faces.
        out.edgeOn = !(out.g.largest() > tolerance_ * std::max(out.wide, out.tall)) &&
                     !(out.g.largest() > kLevel * out.wide * out.tall);
        return out;
    }

    /// Finds the stretches inside @p part, a coefficient of g no larger than @p zero being 0.
    void within(const Part& part, double zero) {
        const double least = part.g.least();
        const double most = part.g.most();
        if (least >= -zero || most <= zero) return;
        if (++parts_ > kMostParts) {
            gaveUp = true;
            return;
        }
        const Net gu = byU(part.g);
        const Net gv = byV(part.g);
        constexpr double kNoWay = std::numeric_limits<double>::infinity();
        // How steeply the outline may run against u where g rises along v, and the other way.
        const auto steepness = [](const Net& across, const Net& along) {
            const double lo = along.least();
            const double hi = along.most();
            if (!(lo > 0.0 || hi < 0.0)) return kNoWay;
            return across.largest() / std::min(std::abs(lo), std::abs(hi));
        };
        const double byUs = steepness(gu, gv) * part.tall;
        const double byVs = steepness(gv, gu) * part.wide;
        if (std::min(byUs, byVs) < kNoWay) {
            const bool alongU = byUs <= byVs;
            stretchesOf(part, alongU, (alongU ? gv : gu).least() > 0.0, zero);
            return;
        }
        const double area = part.g.largest() * part.share;
        if (!(area > kSliver * tolerance_ * std::max(part.wide, part.tall))) {
            through(part, zero);
            return;
        }
        const bool alongV = part.tall > part.wide;
        auto [first, second] = cut(part.g, alongV);
        Part a = part;
        Part b = part;
        a.g = std::move(first);
        b.g = std::move(second);
        a.share *= kCut;
        b.share *= 1.0 - kCut;
        if (alongV) {
            a.v1 = b.v0 = part.v0 + (part.v1 - part.v0) * kCut;
            a.tall *= kCut;
            b.tall *= 1.0 - kCut;
        } else {
            a.u1 = b.u0 = part.u0 + (part.u1 - part.u0) * kCut;
            a.wide *= kCut;
            b.wide *= 1.0 - kCut;
        }
        within(a, zero);
        within(b, zero);
    }

    /// Leads the outlines that enter @p part, which covers next to nothing, out of it again: those
    /// next to one another round it, which keeps the sides it faces the viewer on apart.
    void through(const Part& part, double zero) {
        std::vector<Vec2> crossed;  // round it
        std::vector<double> roots;
        const auto side = [&](const Line& line, auto&& place, bool back) {
            roots.clear();
            rootsOf(line, 0.0, 1.0, zero, roots);
            if (back) std::reverse(roots.begin(), roots.end());
            for (const double f : roots) crossed.push_back(place(f));
        };
        const auto u = [&part](double f) { return part.u0 + (part.u1 - part.u0) * f; };
        const auto v = [&part](double f) { return part.v0 + (part.v1 - part.v0) * f; };
        side(
            part.g.alongU(false), [&](double f) { return Vec2(u(f), part.v0); }, false);
        side(
            part.g.alongV(true), [&](double f) { return Vec2(part.u1, v(f)); }, false);
        side(
            part.g.alongU(true), [&](double f) { return Vec2(u(f), part.v1); }, true);
        side(
            part.g.alongV(false), [&](double f) { return Vec2(part.u0, v(f)); }, true);
        for (std::size_t i = 0; i + 1 < crossed.size(); i += 2) {
            const Vec2 from = crossed[i];
            const Vec2 to = crossed[i + 1];
            const Vec2 on = to - from;
            if (std::abs(on.x) <= 1e-12 * std::abs(from.x) &&
                std::abs(on.y) <= 1e-12 * std::abs(from.y)) {
                continue;
            }
            // Along the outline at both ends, and inside the part all the way: a cubic whose
            // control points are.
            const auto handle = [&](const Vec2& at, const Vec2& onward) {
                Vec2 way = placeAt(part, at, onward).turns;
                const double size = std::max(std::abs(way.x) / (part.u1 - part.u0),
                                             std::abs(way.y) / (part.v1 - part.v0));
                if (!(size > 0.0)) return at + onward * (1.0 / 3.0);
                way = way * (1.0 / (3.0 * size));
                const auto inside = [](double x, double lo, double hi) {
                    return x >= lo && x <= hi;
                };
                for (const double share : {1.0, 0.3, 0.1, 0.03}) {
                    const Vec2 p = at + way * share;
                    if (inside(p.x, part.u0, part.u1) && inside(p.y, part.v0, part.v1)) return p;
                }
                return at + onward * (1.0 / 3.0);
            };
            const Vec2 second = handle(from, on);
            const Vec2 third = handle(to, on * -1.0);
            OutlineStretch stretch;
            stretch.at = [this, from, second, third, to](double f) {
                const double e = 1.0 - f;
                const Vec2 uv = from * (e * e * e) + second * (3.0 * e * e * f) +
                                third * (3.0 * e * f * f) + to * (f * f * f);
                const Vec2 way = (second - from) * (e * e) + (third - second) * (2.0 * e * f) +
                                 (to - third) * (f * f);
                return placeOn(surface_, uv, way);
            };
            found.push_back(std::move(stretch));
        }
    }

    /// The stretches of a part where g @p rises, or falls, all the way across the one of its
    /// parameters that they do not run along.
    void stretchesOf(const Part& part, bool alongU, bool rises, double zero) {
        const Line low = alongU ? part.g.alongU(false) : part.g.alongV(false);
        const Line high = alongU ? part.g.alongU(true) : part.g.alongV(true);
        std::vector<double> ends{0.0, 1.0};
        rootsOf(low, 0.0, 1.0, zero, ends);
        rootsOf(high, 0.0, 1.0, zero, ends);
        std::sort(ends.begin(), ends.end());
        const auto held = std::make_shared<const Part>(part);
        const double sign = rises ? 1.0 : -1.0;
        const auto has = [&](double f) {
            return sign * valueOf(low, f) < 0.0 && sign * valueOf(high, f) > 0.0;
        };
        double from = 0.0;
        bool open = false;
        for (std::size_t i = 1; i < ends.size(); ++i) {
            if (!(ends[i] > ends[i - 1])) continue;
            const bool inside = has(0.5 * (ends[i - 1] + ends[i]));
            if (inside && !open) from = ends[i - 1];
            if (!inside && open) add(held, alongU, rises, from, ends[i - 1]);
            open = inside;
        }
        if (open) add(held, alongU, rises, from, 1.0);
    }

    void add(const std::shared_ptr<const Part>& part, bool alongU, bool rises, double from,
             double to) {
        if (!(to - from > 1e-12)) return;
        OutlineStretch stretch;
        stretch.at = [this, part, alongU, rises, from, to](double f) {
            const double s = from + (to - from) * f;
            const double r = rootOf(alongU ? part->g.atU(s) : part->g.atV(s), rises);
            const double u = part->u0 + (part->u1 - part->u0) * (alongU ? s : r);
            const double v = part->v0 + (part->v1 - part->v0) * (alongU ? r : s);
            return placeAt(*part, {u, v}, alongU ? Vec2{1.0, 0.0} : Vec2{0.0, 1.0});
        };
        found.push_back(std::move(stretch));
    }

    /// The outline's place at @p uv, one of @p part's, going on the way that has a part along
    /// @p onward.
    OutlinePlace placeAt(const Part& part, const Vec2& uv, const Vec2& onward) const {
        OutlinePlace place;
        place.uv = uv;
        // A surface's derivatives at a knot are those past it, and an outline may turn there.
        const auto inside = [](double x, double lo, double hi) {
            return x < hi ? x : std::nextafter(hi, lo);
        };
        const Vec2 on(inside(uv.x, part.u0, part.u1), inside(uv.y, part.v0, part.v1));
        const SurfaceDerivatives d = surface_.derivatives(on.x, on.y);
        place.point = on.x == uv.x && on.y == uv.y ? d.point : surface_.evaluate(uv.x, uv.y);
        const double gu = (d.duu.cross(d.dv) + d.du.cross(d.duv)).dot(toViewer_);
        const double gv = (d.duv.cross(d.dv) + d.du.cross(d.dvv)).dot(toViewer_);
        Vec2 way(-gv, gu);
        if (way.dot(onward) < 0.0) way = way * -1.0;
        const Vec3 speed = d.du * way.x + d.dv * way.y;
        const double fast = speed.length();
        const double steep = d.du.length() * std::abs(gv) + d.dv.length() * std::abs(gu);
        if (steep > 0.0 && fast > 1e-9 * steep) {
            place.way = speed / fast;
            place.turns = way * (1.0 / fast);
        }
        return place;
    }

    /// The sign of g beside a side of @p patch at the part @p f along it: the side at the end of
    /// u, or of v (@p alongU), or at its start.
    static int facing(const Patch& patch, bool alongU, bool atEnd, double f) {
        if (patch.edgeOn) return 0;
        const std::size_t degree = alongU ? patch.g.q : patch.g.p;
        for (std::size_t in = 0; in <= degree; ++in) {
            const Line line = alongU ? patch.g.alongU(atEnd, in) : patch.g.alongV(atEnd, in);
            const double value = valueOf(line, f);
            if (std::abs(value) > patch.zero) return value > 0.0 ? 1 : -1;
        }
        return 0;
    }

    /// Finds where the surface faces another way on @p a than on @p b, which begins where @p a
    /// ends along u, or along v (@p alongU: their common line then runs along u).
    void between(const Patch& a, const Patch& b, bool alongU) {
        const double lo = alongU ? a.u0 : a.v0;
        const double hi = alongU ? a.u1 : a.v1;
        std::vector<double> ends{0.0, 1.0};
        for (const bool atEnd : {true, false}) {
            const Patch& patch = atEnd ? a : b;
            const std::size_t degree = alongU ? patch.g.q : patch.g.p;
            for (std::size_t in = 0; in <= degree && !patch.edgeOn; ++in) {
                const Line line = alongU ? patch.g.alongU(atEnd, in) : patch.g.alongV(atEnd, in);
                const bool none = std::all_of(line.begin(), line.end(),
                                              [&](double c) { return std::abs(c) <= patch.zero; });
                if (none) continue;
                rootsOf(line, 0.0, 1.0, patch.zero, ends);
                break;
            }
        }
        std::sort(ends.begin(), ends.end());
        double from = 0.0;
        bool open = false;
        const auto close = [&](double to) {
            OutlineStretch stretch;
            const double at = alongU ? a.v1 : a.u1;
            stretch.at = [this, alongU, at, lo, hi, from, to](double f) {
                const double s = lo + (hi - lo) * (from + (to - from) * f);
                return alongU ? placeOn(surface_, {s, at}, {1.0, 0.0})
                              : placeOn(surface_, {at, s}, {0.0, 1.0});
            };
            found.push_back(std::move(stretch));
        };
        for (std::size_t i = 1; i < ends.size(); ++i) {
            // What rounding makes of one root found on both sides is no stretch.
            if (!(ends[i] - ends[i - 1] > 1e-7)) continue;
            const double middle = 0.5 * (ends[i - 1] + ends[i]);
            const bool differ = facing(a, alongU, true, middle) != facing(b, alongU, false, middle);
            if (differ && !open) from = ends[i - 1];
            if (!differ && open) close(ends[i - 1]);
            open = differ;
        }
        if (open) close(1.0);
    }

    const NurbsSurface& surface_;
    Vec3 toViewer_;
    ViewAxes axes_;
    double tolerance_;
    std::vector<Patch> patches_;  ///< rows of u
    std::size_t columns_ = 0;
    int parts_ = 0;
};

/// An end of a stretch: its place, and the way on from there past the end.
struct End {
    OutlinePlace place;
    Vec3 on;
    std::optional<std::size_t> next;  ///< the end that goes on from it, of ends
};

/// The way straight across (u, v) from @p a to @p b, @p along further on in all, where the surface
/// turns from the viewer on it to within @p tolerance as they see it; none where it does not.
///
/// Where one runs so near the line between two spans that rounding cannot tell on which side, a
/// stretch of it is missed that is far longer than the tolerance: but it is known where it goes.
std::optional<OutlineStretch> across(const NurbsSurface& surface, const Vec3& toViewer,
                                     const Vec2& a, const Vec2& along, double tolerance) {
    constexpr int kLooks = 8;
    for (int k = 1; k < kLooks; ++k) {
        const Vec2 uv = a + along * (static_cast<double>(k) / kLooks);
        const SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
        const double g = d.du.cross(d.dv).dot(toViewer);
        // The step from here to the outline, straight up or down g, and how much of it is seen:
        // next to nothing where it goes the viewer's way.
        const double gu = (d.duu.cross(d.dv) + d.du.cross(d.duv)).dot(toViewer) / d.du.length();
        const double gv = (d.duv.cross(d.dv) + d.du.cross(d.dvv)).dot(toViewer) / d.dv.length();
        const double steep = gu * gu + gv * gv;
        if (!(steep > 0.0)) return std::nullopt;
        const Vec3 step = (d.du * (gu / d.du.length()) + d.dv * (gv / d.dv.length())) * (g / steep);
        if (!((step - toViewer * step.dot(toViewer)).length() <= tolerance)) return std::nullopt;
    }
    OutlineStretch stretch;
    stretch.at = [&surface, a, along](double f) { return placeOn(surface, a + along * f, along); };
    return stretch;
}

/// Joins @p stretches end to end into curves. @p size is about how large the surface is.
std::vector<Outline> joined(std::vector<OutlineStretch> stretches, const NurbsSurface& surface,
                            const Vec3& toViewer, double size, double tolerance) {
    std::vector<End> ends;
    const auto addEnds = [&ends](const OutlineStretch& stretch) {
        for (const double f : {0.0, 1.0}) {
            End end;
            end.place = stretch.at(f);
            if (!(end.place.way.length() > 0.5)) {
                const Vec3 step = (stretch.at(std::abs(f - 1e-6)).point - end.place.point) *
                                  (f > 0.5 ? -1.0 : 1.0);
                if (step.length() > 0.0) end.place.way = step / step.length();
            }
            end.on = end.place.way * (f > 0.5 ? 1.0 : -1.0);
            ends.push_back(end);
        }
    };
    for (const OutlineStretch& stretch : stretches) addEnds(stretch);
    const double periodU = surface.periodicU() ? surface.uMax() - surface.uMin() : 0.0;
    const double periodV = surface.periodicV() ? surface.vMax() - surface.vMin() : 0.0;
    const auto whole = [](double gap, double period) {
        return period > 0.0 ? period * std::round(gap / period) : 0.0;
    };
    // How far it is from one place to another in (u, v) but for whole periods, as a part of its
    // range: across a pole that is a jump, which no one curve makes.
    const auto jump = [&](const Vec2& a, const Vec2& b) {
        const Vec2 gap = a - b;
        return std::max(
            std::abs(gap.x - whole(gap.x, periodU)) / (surface.uMax() - surface.uMin()),
            std::abs(gap.y - whole(gap.y, periodV)) / (surface.vMax() - surface.vMin()));
    };
    // The nearest first, and of those as near the straightest.
    struct Pair {
        std::size_t a, b;
        double apart, bend;
    };
    std::vector<Pair> pairs;
    std::vector<std::size_t> byX(ends.size());
    for (std::size_t i = 0; i < byX.size(); ++i) byX[i] = i;
    std::sort(byX.begin(), byX.end(), [&](std::size_t a, std::size_t b) {
        return ends[a].place.point.x < ends[b].place.point.x;
    });
    const double reach = kJoined * tolerance;
    for (std::size_t i = 0; i < byX.size(); ++i) {
        for (std::size_t j = i + 1; j < byX.size(); ++j) {
            const End& a = ends[byX[i]];
            const End& b = ends[byX[j]];
            if (b.place.point.x - a.place.point.x > reach) break;
            const double apart = (a.place.point - b.place.point).length();
            const double bend = a.on.dot(b.on);
            const Vec3 onA = a.on - toViewer * a.on.dot(toViewer);
            const Vec3 onB = b.on - toViewer * b.on.dot(toViewer);
            const bool seen = std::min(onA.length(), onB.length()) > kSeen;
            if (apart > reach || !((seen ? onA.dot(onB) : bend) < 0.0)) continue;
            if (jump(a.place.uv, b.place.uv) > kMostJump) continue;
            pairs.push_back({std::min(byX[i], byX[j]), std::max(byX[i], byX[j]), apart, bend});
        }
    }
    std::sort(pairs.begin(), pairs.end(), [&](const Pair& a, const Pair& b) {
        const double ta = std::floor(a.apart / (0.01 * reach));
        const double tb = std::floor(b.apart / (0.01 * reach));
        if (ta != tb) return ta < tb;
        if (a.bend != b.bend) return a.bend < b.bend;
        return std::pair{a.a, a.b} < std::pair{b.a, b.b};
    });
    for (const Pair& p : pairs) {
        if (ends[p.a].next || ends[p.b].next) continue;
        ends[p.a].next = p.b;
        ends[p.b].next = p.a;
    }
    // Then what is missing between two that go on toward one another.
    std::vector<std::size_t> loose;
    for (std::size_t i = 0; i < ends.size(); ++i) {
        if (!ends[i].next) loose.push_back(i);
    }
    pairs.clear();
    for (std::size_t i = 0; i < loose.size() && loose.size() <= kMostLoose; ++i) {
        for (std::size_t j = i + 1; j < loose.size(); ++j) {
            const End& a = ends[loose[i]];
            const End& b = ends[loose[j]];
            const Vec3 way = b.place.point - a.place.point;
            const double apart = way.length();
            if (!(apart > reach && apart <= kMostMissing * size)) continue;
            if (jump(a.place.uv, b.place.uv) > kMostMissing) continue;
            if (!(std::min(a.on.dot(way), -b.on.dot(way)) > kMissingBend * apart)) continue;
            pairs.push_back({loose[i], loose[j], apart, 0.0});
        }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
        return a.apart != b.apart ? a.apart < b.apart : std::pair{a.a, a.b} < std::pair{b.a, b.b};
    });
    for (const Pair& p : pairs) {
        if (ends[p.a].next || ends[p.b].next) continue;
        const Vec2 from = ends[p.a].place.uv;
        const Vec2 gap = ends[p.b].place.uv - from;
        const Vec2 along = gap - Vec2(whole(gap.x, periodU), whole(gap.y, periodV));
        std::optional<OutlineStretch> stretch =
            across(surface, toViewer, from, along, kOutlineShare * tolerance);
        if (!stretch) continue;
        const std::size_t first = ends.size();
        addEnds(*stretch);
        stretches.push_back(*std::move(stretch));
        ends[p.a].next = first;
        ends[first].next = p.a;
        ends[p.b].next = first + 1;
        ends[first + 1].next = p.b;
    }
    std::vector<Outline> curves;
    std::vector<bool> used(stretches.size(), false);
    const auto from = [&](std::size_t start, bool closed) {
        std::vector<OutlineStretch> run;
        Vec2 shift;
        std::size_t at = start;
        while (true) {
            const std::size_t k = at / 2;
            used[k] = true;
            OutlineStretch stretch = stretches[k];
            stretch.backward = at % 2 == 1;
            stretch.shift = shift;
            run.push_back(std::move(stretch));
            const std::size_t end = at ^ 1U;
            if (!ends[end].next || used[*ends[end].next / 2]) break;
            const std::size_t next = *ends[end].next;
            const Vec2 gap = ends[end].place.uv - ends[next].place.uv;
            shift = shift + Vec2(whole(gap.x, periodU), whole(gap.y, periodV));
            at = next;
        }
        Outline curve = fittedOutline(run, closed, kOutlineShare * tolerance, &surface);
        if (curve.curve != nullptr) curves.push_back(std::move(curve));
    };
    for (std::size_t i = 0; i < ends.size(); ++i) {
        if (!used[i / 2] && !ends[i].next) from(i, false);
    }
    for (std::size_t i = 0; i < ends.size(); i += 2) {
        if (!used[i / 2]) from(i, true);
    }
    return curves;
}

}  // namespace

Outlines outlinesOfSpline(const NurbsSurface& surface, const UvBox& box, const Vec3& toViewer,
                          const math::ModelTolerance& tolerance) {
    Outlines out;
    const std::shared_ptr<NurbsSurface> net =
        surface.toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
    Finder finder(surface, *net, toViewer, tolerance.linear);
    if (finder.edgeOn()) {
        out.edgeOn = true;
        return out;
    }
    const auto whole = [](const Interval& range, const Interval& all, bool closes) {
        return closes && range.max - range.min >= (all.max - all.min) * (1.0 - kWhole);
    };
    finder.find(whole(box.u, surface.uRange(), surface.periodicU()),
                whole(box.v, surface.vRange(), surface.periodicV()));
    if (finder.gaveUp) out.problem = "its outlines are too many to follow";
    out.curves =
        joined(std::move(finder.found), surface, toViewer, finder.size(), tolerance.linear);
    return out;
}

}  // namespace hz::geo::detail
