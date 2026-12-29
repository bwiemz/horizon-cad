#include "Canal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "../exactboolean/Work.h"
#include "Across.h"
#include "Chain.h"
#include "Changing.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// The work of one place along a fit, in the unit of workSoFar().
constexpr std::size_t kWorkPerSlice = 8;
/// How far a fit stands off at most what it is of, as a part of the tolerance: a blend is to keep a
/// twentieth of it from both its faces, whoever measures.
constexpr double kShare = 0.02;
/// How far its direction is off at most, in radians: well within what goes on smoothly.
constexpr double kAngle = 0.2 * kSmooth;
/// The most the path turns from one node to the next, in radians, and how many steps an edge is
/// gone along in at least.
constexpr double kTurn = 0.35;
constexpr int kSteps = 4;
/// How near a share of an edge, or of a ball's size, is taken for another.
constexpr double kNearShare = 1e-3;
/// A step is halved this often at most, and a span; and there are at most so many of either.
constexpr int kHalvings = 20;
constexpr std::size_t kMost = 4096;
/// The steps a ball grows to its size in at first.
constexpr int kGrowth = 4;
/// Steps of Newton's method; it ends where one is no more than rounding, of how far the places are
/// from the origin or from one another: or, of the tolerance, where they are at it.
constexpr int kNewton = 30;
constexpr double kRounding = 1e-14;
constexpr double kNearRounding = 1e-10;
constexpr double kOfTolerance = 1e7;
/// A surface that folds by less than this part of itself, moved by the ball's radius, is folded.
constexpr double kFold = 1e-6;
/// A B-spline is followed past its ends by half of what it has, or by so many times the ball or
/// flat.
constexpr double kPastWall = 0.5;
constexpr double kReach = 8.0;
/// How far past its two lines a band's surface goes, of what is between them, at most.
constexpr double kPast = 0.15;
/// It comes back to itself where it is off itself by less than this part of its length between.
constexpr double kCurl = 0.2;
/// The least slant at which a band is taken on to what it ends at.
constexpr double kLeastSlant = 0.1;
/// The most that an edge between a band's faces and the next one's leans, as a part of its length.
constexpr double kMostLean = 0.99;
/// Past an end that it grows less toward, a ball is followed down to this part of what it is there.
constexpr double kLeastShare = 0.05;

// ---- A face

/// The place of a face nearest a point.
struct Foot {
    Vec3 at, out;      ///< and the way out of the material there
    double off = 0.0;  ///< how far the point is from it, that way
    Vec2 uv;
};

/// One of the edge's two faces, as far as its surface goes.
class Side {
public:
    /// @p size is the part's, or less; @p blend that of what rolls or lies on it.
    Side(const topo::Face& face, double size, double blend)
        : m_surface(*face.exactSurface),
          m_size(size),
          m_reach(kReach * blend),
          m_sense(face.reversed ? -1.0 : 1.0),
          m_spline(dynamic_cast<const geo::NurbsSurface*>(&m_surface)),
          m_ball(dynamic_cast<const geo::Sphere*>(&m_surface)) {
        if (m_spline == nullptr) return;
        const auto put = [](Breaks& breaks, const std::vector<double>& knots,
                            const geo::Interval& range, bool closed) {
            breaks.range = range;
            breaks.closed = closed;
            std::copy_if(knots.begin(), knots.end(), std::back_inserter(breaks.at),
                         [&](double k) { return k >= range.min && k < range.max; });
            breaks.at.erase(std::unique(breaks.at.begin(), breaks.at.end()), breaks.at.end());
        };
        put(m_breaks[0], m_spline->knotsU(), m_spline->uRange(), m_spline->closedU());
        put(m_breaks[1], m_spline->knotsV(), m_spline->vRange(), m_spline->closedV());
    }

    /// How many of its knots there are from one place to the other, at the most either way.
    std::ptrdiff_t knotsBetween(const Vec2& a, const Vec2& b) const {
        return std::max(m_breaks[0].between(a.x, b.x), m_breaks[1].between(a.y, b.y));
    }

    /// The foot of @p p, on a B-spline the one that is searched for from @p near.
    std::optional<Foot> foot(const Vec3& p, const Vec2& near) const {
        Foot foot;
        if (m_spline == nullptr) {
            foot.uv = m_surface.invert(p);
            foot.at = m_surface.evaluate(foot.uv.x, foot.uv.y);
            foot.out = m_surface.normal(foot.uv.x, foot.uv.y) * m_sense;
        } else if (!footOnSpline(p, near, foot)) {
            return std::nullopt;
        }
        foot.off = (p - foot.at).dot(foot.out);
        if (!(foot.out.length() > 0.5) || !std::isfinite(foot.off)) return std::nullopt;
        return foot;
    }

    /// The foot of @p p, wherever on it that is.
    std::optional<Foot> foot(const Vec3& p) const { return foot(p, m_surface.invert(p)); }

    /// How the foot of a point, and the way out there, move as the point does.
    struct Moved {
        Vec3 at, out;
    };
    /// Of @p foot, for a point @p off from it that moves by @p by, square to the way out. Nothing
    /// where the surface moved that far is folded: it is rounder than a ball of that size.
    std::optional<Moved> moved(const Foot& foot, double off, const Vec3& by) const {
        if (m_ball != nullptr) {  // the same at its poles
            const double radius = m_ball->radius();
            const double bend = foot.out.dot(foot.at - m_ball->frame().origin) / (radius * radius);
            const double wide = 1.0 + off * bend;
            if (!(wide > kFold)) return std::nullopt;
            return Moved{by / wide, by * (bend / wide)};
        }
        const std::optional<geo::SurfaceDerivatives> of = derivatives(foot.uv);
        if (!of) return std::nullopt;
        const geo::SurfaceDerivatives& d = *of;
        const Vec3 across = d.du.cross(d.dv);
        const double size = across.length();
        if (!(size > 0.0)) return std::nullopt;
        const Vec3 n = across / size;
        const auto turn = [&](const Vec3& a, const Vec3& b) {
            const Vec3 change = a.cross(d.dv) + d.du.cross(b);
            return (change - n * n.dot(change)) * (m_sense / size);
        };
        const Vec3 outU = turn(d.duu, d.duv);
        const Vec3 outV = turn(d.duv, d.dvv);
        // The surface at that distance has these for its own derivatives.
        const Vec3 u = d.du + outU * off;
        const Vec3 v = d.dv + outV * off;
        const double area = u.cross(v).dot(n);
        const double both = 2.0 + off * (outU.cross(d.dv) + d.du.cross(outV)).dot(n) / size;
        if (!(area > kFold * size) || !(both > kFold)) return std::nullopt;
        const double a = by.cross(v).dot(n) / area;
        const double b = u.cross(by).dot(n) / area;
        return Moved{d.du * a + d.dv * b, outU * a + outV * b};
    }

private:
    /// The places where a B-spline goes on as another polynomial, one way.
    struct Breaks {
        std::vector<double> at;
        geo::Interval range;
        bool closed = false;

        std::ptrdiff_t between(double a, double b) const {
            if (at.empty()) return 0;
            const double period = range.max - range.min;
            if (closed) b += period * std::round((a - b) / period);
            const auto before = [&](double x) {
                const double turns = closed ? std::floor((x - range.min) / period) : 0.0;
                return static_cast<std::ptrdiff_t>(turns) * static_cast<std::ptrdiff_t>(at.size()) +
                       (std::lower_bound(at.begin(), at.end(), x - turns * period) - at.begin());
            };
            return std::abs(before(b) - before(a));
        }
    };

    std::optional<geo::SurfaceDerivatives> derivatives(const Vec2& uv) const {
        if (m_spline != nullptr) return m_spline->continued(uv.x, uv.y);
        return m_surface.derivatives(uv.x, uv.y);
    }

    /// By Newton's method, on past the surface's ends.
    bool footOnSpline(const Vec3& p, const Vec2& near, Foot& foot) const {
        const geo::Interval u = m_spline->uRange();
        const geo::Interval v = m_spline->vRange();
        foot.uv = near;
        double last = 0.0;
        for (int i = 0; i < kNewton; ++i) {
            const std::optional<geo::SurfaceDerivatives> of = derivatives(foot.uv);
            if (!of) return false;
            const geo::SurfaceDerivatives& d = *of;
            const Vec3 to = p - d.point;
            const double a = d.du.dot(to);
            const double b = d.dv.dot(to);
            double uu = d.du.dot(d.du) - to.dot(d.duu);
            double uv = d.du.dot(d.dv) - to.dot(d.duv);
            double vv = d.dv.dot(d.dv) - to.dot(d.dvv);
            double det = uu * vv - uv * uv;
            const double flat = d.du.cross(d.dv).lengthSquared();
            if (!(uu > 0.0) || !(det > kFold * flat)) {  // not toward the nearest: as if flat
                uu = d.du.dot(d.du);
                uv = d.du.dot(d.dv);
                vv = d.dv.dot(d.dv);
                det = flat;
            }
            if (!(det > 0.0)) return false;
            const Vec2 by((a * vv - b * uv) / det, (b * uu - a * uv) / det);
            const double step = (d.du * by.x + d.dv * by.y).length();
            const double size = std::max(p.length(), m_size);
            if (step <= kRounding * size ||
                (i > 2 && step >= 0.5 * last && step <= kNearRounding * size)) {
                foot.at = d.point;
                foot.out = unitOf(d.du.cross(d.dv)) * m_sense;
                return true;
            }
            last = step;
            foot.uv = foot.uv + by;
            const auto isFar = [](const geo::Interval& range, bool closed, double x, double rate,
                                  double reach) {
                const double past = std::max(kPastWall * (range.max - range.min), reach / rate);
                return !closed && (x < range.min - past || x > range.max + past);
            };
            if (isFar(u, m_spline->closedU(), foot.uv.x, d.du.length(), m_reach) ||
                isFar(v, m_spline->closedV(), foot.uv.y, d.dv.length(), m_reach)) {
                return false;
            }
        }
        return false;
    }

    const geo::Surface& m_surface;
    double m_size;  // of the part, at the least
    double m_reach;
    double m_sense;
    const geo::NurbsSurface* m_spline;
    const geo::Sphere* m_ball;
    std::array<Breaks, 2> m_breaks;
};

/// The x with a.x = r[0], b.x = r[1] and c.x = r[2], where det is a.(b x c).
Vec3 solved(const Vec3& a, const Vec3& b, const Vec3& c, const std::array<double, 3>& r,
            double det) {
    return (b.cross(c) * r[0] + c.cross(a) * r[1] + a.cross(b) * r[2]) / det;
}

// ---- Places along it

/// A plane across the edge, and how it moves on along it.
struct Cut {
    Vec3 at, way;
    Vec3 turns;  ///< how the way changes; the place moves by the way
};

/// A place of the edge itself: which way that runs there, and how that changes for each unit of its
/// length.
struct Own {
    Vec3 at, along, bends;
    std::array<Vec2, 2> uv;  ///< on its faces
    double t = 0.0;          ///< of its curve
};

/// A place as far from both faces as is asked, and which way such places run on from it.
struct Even {
    Vec3 at, along;
    std::array<Foot, 2> foot;
    double off = 0.0;  ///< how far that is, and how it changes with the place
    Vec3 grows;
    Own own;  ///< where the ball changes: the place of the edge it is square to
};

/// Where the band is in one plane across: what is fitted, and its derivatives.
struct Slice {
    /// The first line's place, the second's, the ball's centre; and the place where the tangents at
    /// the two lines meet, times its weight, and that weight.
    static constexpr std::size_t kParts = 13;
    static constexpr std::size_t kCentre = 6;
    static constexpr std::size_t kPeak = 9;

    double t = 0.0;
    std::array<double, kParts> value = {}, slope = {};
    std::array<Vec3, 2> out;  ///< of the material, where the lines are
    std::array<Vec2, 2> uv;   ///< of the feet, where the search from it begins
    std::array<Vec2, 2> on;   ///< of the lines

    void put(std::size_t from, const Vec3& at, const Vec3& by) {
        value[from] = at.x, value[from + 1] = at.y, value[from + 2] = at.z;
        slope[from] = by.x, slope[from + 1] = by.y, slope[from + 2] = by.z;
    }
};

using Parts = std::array<double, Slice::kParts>;

Vec3 placeIn(const Parts& parts, std::size_t from) {
    return {parts[from], parts[from + 1], parts[from + 2]};
}

/// Halfway across a round: of its two ends and its peak.
Vec3 middleOf(const Parts& parts) {
    const double weight = parts[Slice::kPeak + 3];
    return (placeIn(parts, 0) + placeIn(parts, 3) + placeIn(parts, Slice::kPeak) * 2.0) /
           (2.0 + 2.0 * weight);
}

// ---- A fit

/// A polynomial of degree 5 over the span between two slices, with the values and the derivatives
/// of those and of the one halfway: its error falls with the sixth power of the span's length, and
/// two that follow one another go on smoothly.
struct Quintic {
    std::array<Parts, 6> point;  ///< its Bezier points
    double from = 0.0, to = 0.0;

    Quintic(const Slice& a, const Slice& m, const Slice& b) : from(a.t), to(b.t) {
        const double h = to - from;
        for (std::size_t k = 0; k < Slice::kParts; ++k) {
            const double c0 = a.value[k];
            const double c5 = b.value[k];
            const double c1 = c0 + a.slope[k] * h / 5.0;
            const double c4 = c5 - b.slope[k] * h / 5.0;
            const double sum = (32.0 * m.value[k] - c0 - 5.0 * c1 - 5.0 * c4 - c5) / 10.0;
            const double difference = (3.2 * m.slope[k] * h + c0 + 3.0 * c1 - 3.0 * c4 - c5) / 2.0;
            point[0][k] = c0;
            point[1][k] = c1;
            point[2][k] = 0.5 * (sum - difference);
            point[3][k] = 0.5 * (sum + difference);
            point[4][k] = c4;
            point[5][k] = c5;
        }
    }

    /// Its value and its derivative at the fraction @p f of the way.
    std::pair<Parts, Parts> at(double f) const {
        std::array<Parts, 6> p = point;
        Parts slope{};
        for (std::size_t left = 5; left > 0; --left) {
            for (std::size_t k = 0; k < Slice::kParts; ++k) {
                if (left == 1) slope[k] = 5.0 * (p[1][k] - p[0][k]) / (to - from);
                for (std::size_t i = 0; i < left; ++i) p[i][k] += f * (p[i + 1][k] - p[i][k]);
            }
        }
        return {p[0], slope};
    }
};

// ---- The band

class Canal {
public:
    Canal(const topo::HalfEdge& along, const Part& part, const std::array<double, 2>& size,
          bool round, const math::ModelTolerance& tolerance,
          const std::array<const topo::Face*, 2>& walls = {})
        : m_along(along),
          m_part(part),
          m_large(kOfTolerance * tolerance.linear),
          m_side{Side(*along.face, m_large, size[0]), Side(*along.twin->face, m_large, size[1])},
          m_wall{walls[0] ? Side(*walls[0], m_large, size[0]) : m_side[0],
                 walls[1] ? Side(*walls[1], m_large, size[1]) : m_side[1]},
          m_others{walls[0] != nullptr, walls[1] != nullptr},
          m_size(size),
          m_round(round),
          m_tolerance(tolerance) {
        const topo::Edge& edge = *along.edge;
        const bool own = edge.halfEdge == &along;
        m_from = own ? edge.curveStart : edge.curveEnd;
        m_run = (own ? edge.curveEnd : edge.curveStart) - m_from;
        const bool whole = part.at[0] <= 0.0 && part.at[1] >= 1.0;
        m_closed = whole && along.origin == along.twin->origin;
        if (whole && !part.changes()) return;
        m_measured.emplace(along);
        const double to = m_measured->parameterAt(part.at[1]);
        m_from = m_measured->parameterAt(part.at[0]);
        m_run = to - m_from;
        const auto isPlane = [](const topo::Face& face) {
            return face.exactSurface->kind() == geo::SurfaceKind::Plane;
        };
        m_straight = part.changes() && edge.exactCurve->kind() == geo::CurveKind::Line &&
                     isPlane(*along.face) && isPlane(*along.twin->face);
    }

    Band band() {
        Band band;
        if (!walk()) {
            band.problem = m_problem;
            band.tooLarge = m_tooLarge;
            return band;
        }
        extend();
        lay(band);
        return band;
    }

private:
    /// A place of the path, or of the edge where nothing rolls, and the band there.
    struct Node {
        double t = 0.0;
        Even even;
        Slice slice;
    };
    using Spans = std::vector<Quintic>;

    bool fail(std::string why, bool tooLarge) {
        m_problem = std::move(why);
        m_tooLarge = tooLarge;
        return false;
    }
    bool noneThere() {
        return fail(m_round ? "no ball that large rolls along it on both its faces"
                            : "no flat that wide goes across it from one of its faces to the other",
                    true);
    }

    /// How far from the faces what is sought is, where the ball is of @p share of its size.
    double offset(double share) const {
        return !m_round ? 0.0 : (m_convex ? -m_size[0] : m_size[0]) * share;
    }

    /// How the edge's own way changes, for each unit of its length, at @p even, a place of it.
    std::optional<Vec3> bendAt(const Even& even) const {
        std::array<Vec3, 2> outBy;
        for (const std::size_t i : {0u, 1u}) {
            const auto moved = m_side[i].moved(even.foot[i], 0.0, even.along);
            if (!moved) return std::nullopt;
            outBy[i] = moved->out;
        }
        const Vec3 between = even.foot[0].out.cross(even.foot[1].out);
        const Vec3 change = outBy[0].cross(even.foot[1].out) + even.foot[0].out.cross(outBy[1]);
        return (change - even.along * even.along.dot(change)) *
               ((m_convex ? 1.0 : -1.0) / between.length());
    }

    std::optional<Own> ownAt(const Even& even, double t) const {
        const std::optional<Vec3> bends = bendAt(even);
        if (!bends) return std::nullopt;
        return Own{even.at, even.along, *bends, {even.foot[0].uv, even.foot[1].uv}, t};
    }

    /// Puts how large a ball about @p even is to be there, and how that changes: by the place of
    /// the edge that it is square to, looked for from the one it has.
    bool aim(Even& even) const {
        if (!m_part.changes() || !m_measured) {
            even.off = offset(m_part.share[0]);
            return true;
        }
        const double size = std::max(even.at.length(), m_large);
        double last = 0.0;
        double wide = 1.0;
        for (int i = 0;; ++i) {
            if (i == kNewton) return false;
            const Vec3 arm = even.at - even.own.at;
            wide = 1.0 - arm.dot(even.own.bends);
            if (!(wide > kFold)) return false;
            const double by = arm.dot(even.own.along) / wide;
            if (std::abs(by) <= kRounding * size ||
                (i > 2 && std::abs(by) >= 0.5 * last && std::abs(by) <= kNearRounding * size)) {
                break;
            }
            last = std::abs(by);
            const Vec3 guess = even.own.at + even.own.along * by;
            const std::optional<Even> on = evenIn(guess, even.own.along, 0.0, guess, even.own.uv);
            const std::optional<Own> own = on ? ownAt(*on, even.own.t) : std::nullopt;
            if (!own) return false;
            even.own = *own;
        }
        const double all = m_measured->length();
        const Measured::Reached reached = m_measured->reachedAt(even.own.at, even.own.t);
        const double f = (reached.far / all - m_part.at[0]) / (m_part.at[1] - m_part.at[0]);
        const double more = m_part.share[1] - m_part.share[0];
        const double share = m_part.share[0] + f * more;
        if (!(share > kLeastShare * std::min(m_part.share[0], m_part.share[1]))) return false;
        even.off = offset(share);
        // The place of the edge moves on by its own length, which is not what is measured where
        // that goes straight on and the edge bends.
        even.grows = even.own.along * (offset(more) * reached.grows.dot(even.own.along) /
                                       ((m_part.at[1] - m_part.at[0]) * all * wide));
        return true;
    }

    /// The place in the plane through @p at across @p way that is @p off from both faces, from
    /// @p guess.
    std::optional<Even> evenIn(const Vec3& at, const Vec3& way, double off, const Vec3& guess,
                               const std::array<Vec2, 2>& near) const {
        Even even;
        even.at = guess;
        even.off = off;
        return evenIn(at, way, even, near, false);
    }

    /// The same, as far as the ball is to be large there, from @p from.
    std::optional<Even> evenIn(const Vec3& at, const Vec3& way, const Vec3& guess,
                               const Even& from) const {
        Even even;
        even.at = guess;
        even.own = from.own;
        return evenIn(at, way, even, {from.foot[0].uv, from.foot[1].uv}, true);
    }

    std::optional<Even> evenIn(const Vec3& at, const Vec3& way, Even even, std::array<Vec2, 2> from,
                               bool aims) const {
        double last = 0.0;
        for (int i = 0; i < kNewton; ++i) {
            if (aims && !aim(even)) return std::nullopt;
            for (const std::size_t k : {0u, 1u}) {
                const std::optional<Foot> foot = m_side[k].foot(even.at, from[k]);
                if (!foot) return std::nullopt;
                even.foot[k] = *foot;
                from[k] = foot->uv;
            }
            const Vec3 between = even.foot[0].out.cross(even.foot[1].out);
            const double sine = between.length();
            const double det = between.dot(way);
            if (!(sine > kSmooth) || !(std::abs(det) > kSmooth * sine)) return std::nullopt;
            const std::array<Vec3, 2> to = {even.foot[0].out - even.grows,
                                            even.foot[1].out - even.grows};
            const Vec3 runs = to[0].cross(to[1]);
            if (!(runs.dot(way) * det > 0.0)) return std::nullopt;
            const Vec3 step = solved(
                to[0], to[1], way,
                {even.off - even.foot[0].off, even.off - even.foot[1].off, way.dot(at - even.at)},
                runs.dot(way));
            const double by = step.length();
            const double size = std::max(even.at.length(), m_large);
            if (by <= kRounding * size ||
                (i > 2 && by >= 0.5 * last && by <= kNearRounding * size)) {
                even.along = runs * ((det < 0.0 ? -1.0 : 1.0) / runs.length());
                // An edge that sticks out has its faces' ways out turn along it so.
                if ((det > 0.0) != m_convex) return std::nullopt;
                return even;
            }
            last = by;
            even.at += step;
        }
        return std::nullopt;
    }

    /// The ball grown to its size from nothing where the edge, at the parameter @p t, is at @p at
    /// and runs along @p runs.
    std::optional<Even> grownAt(double t, const Vec3& at, const Vec3& runs) {
        // The edge's own places on its faces are looked for anew: from the last ones, a quarter of
        // a turn back, a search may end elsewhere.
        const std::optional<Foot> one = m_side[0].foot(at);
        const std::optional<Foot> two = m_side[1].foot(at);
        if (!one || !two) {
            fail("a face of it has no way out at a place of it", false);
            return std::nullopt;
        }
        if (m_nodes.empty()) m_convex = one->out.cross(two->out).dot(runs) > 0.0;
        std::optional<Even> even = evenIn(at, runs, 0.0, at, {one->uv, two->uv});
        if (!even) {
            fail("its faces meet smoothly at a place of it", false);
            return std::nullopt;
        }
        // Square to both its faces it is known better than by its own curve, which may be a fit.
        const Vec3 way = even->along;
        Even last = *even;
        if (m_part.changes()) {
            const std::optional<Own> own = ownAt(*even, t);
            if (own) last.own = *own;
            if (!own || !aim(last)) {
                noneThere();
                return std::nullopt;
            }
        } else {
            last.off = offset(m_part.share[0]);
        }
        even = grownTo(*even, at, way, last.off);
        if (even && m_part.changes()) {  // the way it goes on is another
            last.foot = even->foot;
            even = evenIn(even->at, way, even->at, last);
        }
        if (!even) noneThere();
        return even;
    }

    /// @p even, in the plane through @p at across @p way, grown or shrunk until it is @p to off:
    /// step by step, each no farther than it goes on from the last.
    std::optional<Even> grownTo(Even even, const Vec3& at, const Vec3& way, double to) const {
        double step = (to - even.off) / kGrowth;
        for (int halved = 0; even.off != to;) {
            const double off = even.off;
            const double next = std::abs(to - off) <= 1.5 * std::abs(step) ? to : off + step;
            const Vec3& one = even.foot[0].out;
            const Vec3& two = even.foot[1].out;
            const Vec3 by =
                solved(one, two, way, {next - off, next - off, 0.0}, one.cross(two).dot(way));
            const std::optional<Even> then =
                evenIn(at, way, next, even.at + by, {even.foot[0].uv, even.foot[1].uv});
            if (then && (then->at - even.at - by).length() <= 0.5 * by.length() &&
                isRound(*then, next)) {
                even = *then;
                if (halved > 0) --halved, step *= 2.0;
            } else if (++halved <= kHalvings) {
                step *= 0.5;
            } else {
                return std::nullopt;
            }
        }
        return even;
    }

    /// Whether the ball is no less round than its faces where it is.
    bool isRound(const Even& even, double off) const {
        return m_side[0].moved(even.foot[0], off, even.along).has_value() &&
               m_side[1].moved(even.foot[1], off, even.along).has_value();
    }

    /// Whether the path goes on from @p before to @p after in one short bend.
    static bool goesOn(const Even& before, const Even& after) {
        const Vec3 way = unitOf(after.at - before.at);
        const double least = std::cos(kTurn);
        return way.dot(before.along) > least && way.dot(after.along) > least &&
               before.along.dot(after.along) > least;
    }

    std::optional<Node> nodeOf(double t, const Even& even) const {
        tally(kWorkPerSlice);
        const std::optional<Slice> slice = m_round ? roundAt(t, even, 1.0) : flatAt(t, even, 1.0);
        return slice ? std::optional<Node>(Node{t, even, *slice}) : std::nullopt;
    }

    /// The nodes along the edge, and the spans from each to the next.
    bool walk() {
        const geo::Curve3& curve = *m_along.edge->exactCurve;
        const double sense = m_run < 0.0 ? -1.0 : 1.0;
        const auto evenAt = [&](double f) {
            const double t = m_from + f * m_run;
            const geo::CurveDerivatives d = curve.derivatives(t);
            return grownAt(t, d.point, unitOf(d.d1) * sense);
        };
        const std::optional<Even> first = evenAt(0.0);
        if (!first) return false;
        const std::optional<Node> start = nodeOf(0.0, *first);
        if (!start) return noneThere();
        m_nodes.push_back(*start);
        m_start = 0;
        double f = 0.0;
        double step = 1.0 / kSteps;
        for (int halved = 0; f < 1.0;) {
            stopIfCancelled();
            const double next = 1.0 - f <= 1.5 * step ? 1.0 : f + step;
            std::optional<Even> even = evenAt(next);
            if (!even) return m_tooLarge && onItsOwn(evenAt);
            if (m_closed && next == 1.0) {
                if (even->at.distanceTo(first->at) > kShare * m_tolerance.linear ||
                    even->along.cross(first->along).length() > kAngle) {
                    return fail("it has a corner where it closes", false);
                }
                even = first;
            }
            if (goOnTo(*even)) {
                f = next;
                if (halved > 0) --halved, step *= 2.0;
            } else if (!m_problem.empty()) {
                return false;
            } else if (++halved <= kHalvings && m_nodes.size() < kMost) {
                step *= 0.5;
            } else {
                return onItsOwn(evenAt);
            }
        }
        m_end = m_nodes.size() - 1;
        return true;
    }

    /// Adds a node, and what is from the last one to it.
    bool goOnTo(const Even& even) {
        const Node& last = m_nodes.back();
        const std::optional<Node> next = nodeOf(last.t + even.at.distanceTo(last.even.at), even);
        if (!next) return false;
        std::optional<Spans> spans = spansOf(last, *next);
        if (!spans) return false;
        m_nodes.push_back(*next);
        m_spans.push_back(std::move(*spans));
        return true;
    }

    /// The nodes along the ball's own path from the edge's one end to its other. Where the edge
    /// bends closer than the ball's centre is to it, that goes back as the plane square to the edge
    /// goes on: nothing is wrong with the path.
    template <typename EvenAt>
    bool onItsOwn(const EvenAt& evenAt) {
        noneThere();
        if (!m_round || m_part.changes()) return false;
        m_nodes.erase(m_nodes.begin() + 1, m_nodes.end());
        m_spans.clear();
        const Even first = m_nodes.front().even;
        const std::optional<Even> end = m_closed ? first : evenAt(1.0);
        if (!end) return false;
        m_problem.clear();
        const double size = std::abs(first.off);
        const double most = 2.0 * Measured(m_along).length() + kReach * size;
        double step = size;
        for (int halved = 0; m_nodes.size() < kMost;) {
            stopIfCancelled();
            const Node& last = m_nodes.back();
            if (last.t > most) break;
            const Vec3 home = end->at - last.even.at;
            const bool ends =
                home.length() <= 1.5 * step && home.dot(last.even.along) > 0.5 * home.length();
            const std::optional<Even> even = ends ? end : onwards(last.even, step);
            if (even && goOnTo(*even)) {
                if (ends) {
                    m_end = m_nodes.size() - 1;
                    return goesAllAlong() || noneThere();
                }
                if (halved > 0) --halved, step *= 2.0;
            } else if (!m_problem.empty()) {
                return false;
            } else if (++halved <= kHalvings) {
                step *= 0.5;
            } else {
                break;
            }
        }
        return noneThere();
    }

    /// Whether the nodes go along all of the edge, and once. Where two stretches of it are so near
    /// each other that the ball does not go through between them, its path turns back along the
    /// other, and leaves the edge past there. (At the ends of one that is not closed, what the
    /// ball is beside is a little within them or past them: it stands across its own path.)
    bool goesAllAlong() const {
        const double length = Measured(m_along).length();
        std::optional<double> last = shareOf(m_nodes.front().even);
        double all = 0.0;
        for (std::size_t i = 1; last && i < m_nodes.size(); ++i) {
            const Even& one = m_nodes[i - 1].even;
            const Even& two = m_nodes[i].even;
            const std::optional<double> next = shareOf(two);
            const std::optional<double> by =
                next ? shareBetween(one, *last, two, *next, length) : std::nullopt;
            if (!by) return false;
            all += *by;
            last = next;
        }
        return last && (!m_closed || std::abs(all - 1.0) < kNearShare);
    }

    /// How far along the edge, as a share of its parameters, the ball at @p even stands beside: it
    /// is let shrink there until it is where the faces meet. An end, where that is past it.
    std::optional<double> shareOf(const Even& even) const {
        const std::optional<Even> corner = grownTo(even, even.at, even.along, 0.0);
        if (!corner) return std::nullopt;
        const double to = m_from + m_run;
        const Nearest nearest = nearestOn(*m_along.edge->exactCurve, std::min(m_from, to),
                                          std::max(m_from, to), corner->at);
        const double share = (nearest.t - m_from) / m_run;
        const bool atEnd = !m_closed && (share < kNearShare || share > 1.0 - kNearShare);
        const double fit = std::max(m_tolerance.linear, m_along.edge->tolerance);
        if (!atEnd && !(nearest.distance < fit + kNearShare * std::abs(even.off))) {
            return std::nullopt;
        }
        return share;
    }

    /// How much of the edge, @p length long, the ball goes by from @p one, which is beside @p from
    /// of it, to @p two, beside @p to; nothing where it leaves some out: however near one another
    /// two places of its path are, what is beside them is not.
    std::optional<double> shareBetween(const Even& one, double from, const Even& two, double to,
                                       double length) const {
        double by = to - from;
        if (m_closed) by -= std::round(by);
        const double size = std::abs(one.off);
        if (std::abs(by) * length <= 0.5 * size) return by;
        if (one.at.distanceTo(two.at) < 1e-6 * size) return std::nullopt;
        const Vec3 at = (one.at + two.at) * 0.5;
        const std::optional<Even> middle = evenIn(at, unitOf(one.along + two.along), at, one);
        if (!middle) return std::nullopt;
        const std::optional<double> beside = shareOf(*middle);
        if (!beside) return std::nullopt;
        const std::optional<double> before = shareBetween(one, from, *middle, *beside, length);
        if (!before) return std::nullopt;
        const std::optional<double> after = shareBetween(*middle, *beside, two, to, length);
        if (!after) return std::nullopt;
        return *before + *after;
    }

    /// The place on the path @p by on from @p last, or back where that is under nothing.
    std::optional<Even> onwards(const Even& last, double by) const {
        const Vec3 guess = last.at + last.along * by;
        std::optional<Even> even = evenIn(guess, last.along, guess, last);
        if (even && !isRound(*even, even->off)) even.reset();
        return even;
    }

    // ---- Past the ends

    /// How far past the end of the edge at @p start the band is to go.
    double pastEnd(bool atStart) const {
        const topo::HalfEdge& in = atStart ? *m_along.twin : m_along;  // it comes to the corner
        const Even& even = (atStart ? m_nodes.front() : m_nodes.back()).even;
        if (atStart ? m_part.at[0] > 0.0 : m_part.at[1] < 1.0) return std::abs(even.off);
        const Vec3& corner = in.twin->origin->point;
        double wide = std::max(m_size[0], m_size[1]);
        for (const Foot& foot : even.foot) wide = std::max(wide, foot.at.distanceTo(corner));
        double most = 0.0;
        if (const topo::HalfEdge* on = carriesOn(in)) {
            // It ends where it comes to an edge between its faces and the next one's, which may
            // lean on over that.
            const auto leaves = [](const topo::HalfEdge& h) {
                const topo::Edge& edge = *h.edge;
                const double t = edge.halfEdge == &h ? edge.curveStart : edge.curveEnd;
                return unitOf(edge.exactCurve->derivatives(t).d1);
            };
            const Vec3 way = leaves(*on);
            for (const topo::HalfEdge* h = in.next; h != in.twin; h = h->twin->next) {
                if (h == on) continue;
                const double lean = std::min(std::abs(leaves(*h).dot(way)), kMostLean);
                most = std::max(most, lean / std::sqrt(1.0 - lean * lean));
            }
            return wide * (1.0 + 2.0 * most);
        }
        for (const topo::HalfEdge* h = in.next->twin; h != &in; h = h->next->twin) {
            if (h->face == in.face || h->face == in.twin->face) continue;
            const Vec2 uv = h->face->exactSurface->invert(corner);
            const double through =
                std::abs(h->face->exactSurface->normal(uv.x, uv.y).dot(even.along));
            const double slant = std::max(through, kLeastSlant);
            most = std::max(most, std::sqrt(std::max(0.0, 1.0 - slant * slant)) / slant);
        }
        const double past = wide * (1.0 + 2.0 * most);
        // It is wider there if it grows on.
        const double more =
            even.grows.dot(even.along) * (atStart ? -1.0 : 1.0) * (even.off < 0.0 ? -1.0 : 1.0);
        return past / std::max(0.25, 1.0 - std::max(0.0, more) * (1.0 + 2.0 * most));
    }

    /// The band past one end of the edge.
    struct Past {
        bool atStart = false;
        double all = 0.0, done = 0.0;  ///< how far it is to go, and has gone
        double step = 0.0;
        int halved = 0;
        std::vector<Node> nodes;
        std::vector<Spans> spans;  ///< to each from the one before, or from each to that

        /// But for what the sum of so many steps is off by: a last step of that would be no span.
        bool isDone() const { return !(all - done > 1e-6 * all); }
    };

    /// The nodes past the edge's ends, as far as there are any: at both together, so that where it
    /// comes round to itself neither has it all.
    void extend() {
        if (m_closed) return;
        std::array<Past, 2> past;
        for (Past& each : past) {
            each.atStart = &each == past.data();
            each.all = each.step = pastEnd(each.atStart);
        }
        while (!past[0].isDone() || !past[1].isDone()) {
            const auto share = [](const Past& each) { return each.done / each.all; };
            const bool first =
                past[1].isDone() || (!past[0].isDone() && share(past[0]) <= share(past[1]));
            stepOn(past[first ? 0 : 1], past[first ? 1 : 0].nodes);
        }
        const Past& before = past[0];
        const Past& after = past[1];
        m_start = before.nodes.size();
        m_end += before.nodes.size();
        m_nodes.insert(m_nodes.begin(), before.nodes.rbegin(), before.nodes.rend());
        m_nodes.insert(m_nodes.end(), after.nodes.begin(), after.nodes.end());
        m_spans.insert(m_spans.begin(), before.spans.rbegin(), before.spans.rend());
        m_spans.insert(m_spans.end(), after.spans.begin(), after.spans.end());
    }

    /// Whether the band at @p node, which goes on from where @p already is, comes back to that.
    bool comesBack(const Node& node, const std::vector<Node>& already) const {
        for (std::size_t k = 0; k + 1 < already.size(); ++k) {
            const Vec3& from = already[k].even.at;
            const Vec3 chord = already[k + 1].even.at - from;
            const double f =
                std::clamp((node.even.at - from).dot(chord) / chord.lengthSquared(), 0.0, 1.0);
            // The path between two nodes, which turns no more than kTurn, is that near their chord.
            const double near = 2.0 * std::max(m_size[0], m_size[1]) + kTurn / 8.0 * chord.length();
            const double there = already[k].t + f * (already[k + 1].t - already[k].t);
            const double run = std::abs(node.t - there);
            const double off = node.even.at.distanceTo(from + chord * f);
            // Or in less than that, where it curls.
            if (off < near && (run > 2.0 * near || off < kCurl * run)) return true;
        }
        return false;
    }

    /// Takes the band one step on past an end, or halves the step; it is done there where the faces
    /// do not go on, or not so: what it ends at may be nearer. @p other is what is past the other.
    void stepOn(Past& past, const std::vector<Node>& other) {
        const Node& last = !past.nodes.empty() ? past.nodes.back()
                           : past.atStart      ? m_nodes.front()
                                               : m_nodes.back();
        const double sense = past.atStart ? -1.0 : 1.0;
        const double by = std::min(past.step, past.all - past.done);
        const std::optional<Even> even = onwards(last.even, sense * by);
        const std::optional<Node> next =
            even ? nodeOf(last.t + sense * even->at.distanceTo(last.even.at), *even) : std::nullopt;
        std::optional<Spans> spans;
        if (next && !comesBack(*next, m_nodes) && !comesBack(*next, past.nodes) &&
            !comesBack(*next, other)) {
            spans = past.atStart ? spansOf(*next, last) : spansOf(last, *next);
            m_problem.clear();
        }
        if (next && spans && past.nodes.size() < kMost) {
            past.done += by;
            past.nodes.push_back(*next);
            past.spans.push_back(std::move(*spans));
        } else if (!spans && ++past.halved <= kHalvings / 2) {
            past.step *= 0.5;
        } else {
            past.all = past.done;
        }
    }

    // ---- Slices

    /// The plane across at @p t, between the nodes @p a and @p b: square to the cubic through
    /// those. At a node the path is on it, so what goes on along the path does so smoothly there,
    /// though the cubic's own second derivative jumps.
    static Cut cutAt(const Node& a, const Node& b, double t) {
        const double h = b.t - a.t;
        const double f = (t - a.t) / h;
        const double g = 1.0 - f;
        const Vec3 chord = b.even.at - a.even.at;
        const Vec3& one = a.even.along;
        const Vec3& two = b.even.along;
        return {
            a.even.at * (g * g * (1.0 + 2.0 * f)) + one * (h * f * g * g) +
                b.even.at * (f * f * (3.0 - 2.0 * f)) - two * (h * f * f * g),
            chord * (6.0 * f * g / h) + one * (g * (1.0 - 3.0 * f)) + two * (f * (3.0 * f - 2.0)),
            chord * (6.0 * (1.0 - 2.0 * f) / (h * h)) + one * ((6.0 * f - 4.0) / h) +
                two * ((6.0 * f - 2.0) / h)};
    }

    std::optional<Slice> sliceAt(const Node& a, const Node& b, double t,
                                 const std::array<Vec2, 2>& near) const {
        tally(kWorkPerSlice);
        const Cut cut = cutAt(a, b, t);
        Even from = a.even;
        for (const std::size_t i : {0u, 1u}) from.foot[i].uv = near[i];
        const std::optional<Even> even = evenIn(cut.at, unitOf(cut.way), cut.at, from);
        if (!even) return std::nullopt;
        const double speed =
            (cut.way.lengthSquared() - cut.turns.dot(even->at - cut.at)) / cut.way.dot(even->along);
        if (!(speed > 0.0)) return std::nullopt;
        return m_round ? roundAt(t, *even, speed) : flatAt(t, *even, speed);
    }

    std::optional<Slice> roundAt(double t, const Even& even, double speed) const {
        Slice slice;
        slice.t = t;
        const Vec3 centreBy = even.along * speed;
        const double offBy = even.grows.dot(centreBy);
        std::array<Vec3, 2> arm, armBy;
        for (const std::size_t i : {0u, 1u}) {
            const Vec3& out = even.foot[i].out;
            const auto moved =
                m_side[i].moved(even.foot[i], even.off, centreBy - out * out.dot(centreBy));
            if (!moved) return std::nullopt;
            slice.out[i] = out;
            slice.uv[i] = slice.on[i] = even.foot[i].uv;
            // Straight from the centre, so that it is as far from it as it should be.
            arm[i] = out * -even.off;
            armBy[i] = moved->out * -even.off - out * offBy;
            slice.put(3 * i, even.at + arm[i], centreBy + armBy[i]);
        }
        slice.put(Slice::kCentre, even.at, centreBy);
        // In the plane of the round.
        const Vec3 between = unitOf(slice.out[0].cross(slice.out[1]));
        const Vec3 across = between * (between.dot(even.along) < 0.0 ? -1.0 : 1.0);
        if (!runsOn(arm, armBy, across, across.dot(centreBy))) return std::nullopt;
        // The weight is the cosine of half of what the round turns.
        const double square = even.off * even.off;
        const double cosine = arm[0].dot(arm[1]) / square;
        const double weight = std::sqrt(0.5 * (1.0 + cosine));
        const double weightBy = ((armBy[0].dot(arm[1]) + arm[0].dot(armBy[1])) / square -
                                 2.0 * cosine * offBy / even.off) /
                                (4.0 * weight);
        const Vec3 both = arm[0] + arm[1];
        slice.put(Slice::kPeak, even.at * weight + both / (2.0 * weight),
                  even.at * weightBy + centreBy * weight + (armBy[0] + armBy[1]) / (2.0 * weight) -
                      both * (weightBy / (2.0 * weight * weight)));
        slice.value[Slice::kPeak + 3] = weight;
        slice.slope[Slice::kPeak + 3] = weightBy;
        return slice;
    }

    /// Whether the round runs on across its plane, square to @p along, all over, and does not turn
    /// back on itself on the inside of a bend that is closer than the ball is round. Its centre
    /// goes on at @p speed that way.
    static bool runsOn(const std::array<Vec3, 2>& arm, const std::array<Vec3, 2>& armBy,
                       const Vec3& along, double speed) {
        if (!(speed > 0.0)) return false;
        // An arm falls back by the bend's part in it: a.b, where b is in the plane across.
        const std::array<double, 2> back = {-armBy[0].dot(along) / speed,
                                            -armBy[1].dot(along) / speed};
        if (!(back[0] < 1.0 - kFold) || !(back[1] < 1.0 - kFold)) return false;
        const double size = arm[0].lengthSquared();
        const double cross = arm[0].dot(arm[1]);
        const double det = size * size - cross * cross;
        const double x = (size * back[0] - cross * back[1]) / det;
        const double y = (size * back[1] - cross * back[0]) / det;
        if (!(x > 0.0) || !(y > 0.0)) return true;  // the most is at one end of the round
        return (arm[0] * x + arm[1] * y).length() * std::sqrt(size) < 1.0 - kFold;
    }

    std::optional<Slice> flatAt(double t, const Even& even, double speed) const {
        Slice slice;
        slice.t = t;
        const Vec3& on = even.at;
        const Vec3 onBy = even.along * speed;
        const std::optional<Vec3> bends = bendAt(even);
        if (!bends) return std::nullopt;
        const Vec3 alongBy = *bends * speed;
        const std::array<const Foot*, 2> foot = {&even.foot[0], &even.foot[1]};
        const double side = m_convex ? -1.0 : 1.0;  // of a face, which way the flat is
        std::array<Vec3, 2> at;
        std::array<Vec2, 2> near;
        for (const std::size_t i : {0u, 1u}) {
            const Vec3 into = foot[i]->out.cross(even.along) * (i == 0 ? 1.0 : -1.0);
            const std::optional<Foot> start =
                m_others[i] ? m_wall[i].foot(on) : std::optional<Foot>(*foot[i]);
            if (!start) return std::nullopt;
            near[i] = start->uv;
            const std::optional<Foot> found =
                placeOn(m_wall[i], *start, on, even.along, into, m_size[i], m_large);
            if (!found) return std::nullopt;
            at[i] = found->at;
            slice.out[i] = found->out;
            slice.uv[i] = foot[i]->uv;
            slice.on[i] = found->uv;
            const Vec3 arm = at[i] - on;
            const Vec3 by = solved(found->out, even.along, arm,
                                   {0.0, even.along.dot(onBy) - alongBy.dot(arm), arm.dot(onBy)},
                                   found->out.dot(even.along.cross(arm)));
            if (!(by.dot(even.along) > kFold * speed)) return std::nullopt;
            slice.put(3 * i, at[i], by);
        }
        // Each line is on the flat's side of the other's face, and the flat leaves each face to
        // that side.
        const Vec3 across = unitOf(at[1] - at[0]);
        for (const std::size_t i : {0u, 1u}) {
            const std::optional<Foot> other = m_wall[i].foot(at[1 - i], near[i]);
            if (!other || !(other->off * side > 0.0) ||
                !(slice.out[i].dot(across) * (i == 0 ? side : -side) > kSmooth)) {
                return std::nullopt;
            }
        }
        return slice;
    }

    /// The place on @p face that is @p away from @p on, straight, in the plane through that square
    /// to @p along: of those the one that is come to on the way @p into it. @p large: the part.
    static std::optional<Foot> placeOn(const Side& face, const Foot& from, const Vec3& on,
                                       const Vec3& along, const Vec3& into, double away,
                                       double large) {
        Vec3 at = on;
        Vec3 way = into;
        std::optional<Foot> foot = from;
        for (int part = kGrowth; part >= 0; --part) {
            const double far = std::ldexp(away, -part);
            at = on + way * far;
            double last = 0.0;
            for (int i = 0;; ++i) {
                if (i == kNewton) return std::nullopt;
                foot = face.foot(at, foot->uv);
                if (!foot) return std::nullopt;
                const Vec3 arm = at - on;
                const double wide = arm.length();
                const Vec3 unit = arm / wide;
                const double det = foot->out.dot(along.cross(unit));
                if (!(std::abs(det) > kSmooth)) return std::nullopt;
                const Vec3 step =
                    solved(foot->out, along, unit, {-foot->off, -along.dot(arm), far - wide}, det);
                const double by = step.length();
                const double size = std::max(at.length(), large);
                if (by <= kRounding * size ||
                    (i > 2 && by >= 0.5 * last && by <= kNearRounding * size)) {
                    break;
                }
                last = by;
                at += step;
            }
            way = unitOf(at - on);
        }
        return foot;
    }

    // ---- The fit

    /// What is between two nodes, in halves where one span is not enough. Nothing where the path
    /// does not go on so from one to the other, or not to a place that is looked at between them.
    std::optional<Spans> spansOf(const Node& a, const Node& b) {
        if (!goesOn(a.even, b.even)) return std::nullopt;
        Spans spans;
        if (m_straight) return spans;
        const std::optional<Slice> middle = sliceAt(a, b, 0.5 * (a.t + b.t), a.slice.uv);
        if (!middle || !fitted(a, b, {&a.slice, &*middle, &b.slice}, spans, 0)) return std::nullopt;
        return spans;
    }

    /// Fits what is from the first of three slices to the last.
    bool fitted(const Node& a, const Node& b, const std::array<const Slice*, 3>& at, Spans& spans,
                int depth) {
        stopIfCancelled();
        const auto [from, m, to] = at;
        const std::optional<Slice> one = sliceAt(a, b, 0.5 * (from->t + m->t), from->uv);
        const std::optional<Slice> two = sliceAt(a, b, 0.5 * (m->t + to->t), m->uv);
        if (!one || !two) return false;
        const Quintic span(*from, *m, *to);
        bool good = isOn(span, *one) && isOn(span, *two);
        const std::array<const Slice*, 5> all = {from, &*one, m, &*two, to};
        for (std::size_t i = 0; good && i + 1 < all.size(); ++i) {
            const std::optional<bool> is = isOnBetween(a, b, span, *all[i], *all[i + 1], 0);
            if (!is) return false;
            good = *is;
        }
        if (good) {
            spans.push_back(span);
            return true;
        }
        if (depth == kHalvings || spans.size() >= kMost) {
            return fail("its blend is too rough to be fitted", true);
        }
        return fitted(a, b, {from, &*one, m}, spans, depth + 1) &&
               fitted(a, b, {m, &*two, to}, spans, depth + 1);
    }

    /// Whether @p span is right between two slices wherever a wall has more than one knot from one
    /// place looked at to the next: what is between those may be anything. Nothing where a place
    /// is not found.
    std::optional<bool> isOnBetween(const Node& a, const Node& b, const Quintic& span,
                                    const Slice& from, const Slice& to, int depth) const {
        std::ptrdiff_t knots = 0;
        for (const std::size_t i : {0u, 1u}) {
            knots = std::max({knots, m_side[i].knotsBetween(from.uv[i], to.uv[i]),
                              m_wall[i].knotsBetween(from.on[i], to.on[i])});
        }
        if (knots <= 1 || depth == kHalvings) return true;
        const std::optional<Slice> middle = sliceAt(a, b, 0.5 * (from.t + to.t), from.uv);
        if (!middle) return std::nullopt;
        if (!isOn(span, *middle)) return false;
        const std::optional<bool> one = isOnBetween(a, b, span, from, *middle, depth + 1);
        return one && *one ? isOnBetween(a, b, span, *middle, to, depth + 1) : one;
    }

    /// Whether @p span is what @p slice, of a place between its ends, says.
    bool isOn(const Quintic& span, const Slice& slice) const {
        const auto [value, slope] = span.at((slice.t - span.from) / (span.to - span.from));
        const double within = kShare * m_tolerance.linear;
        for (const std::size_t from : {std::size_t{0}, std::size_t{3}, Slice::kCentre}) {
            if ((placeIn(value, from) - placeIn(slice.value, from)).length() > within) return false;
        }
        if (!m_round) return true;
        if ((middleOf(value) - middleOf(slice.value)).length() > within) return false;
        const auto isAcross = [](const Vec3& way, const Vec3& out) {
            return std::abs(way.dot(out)) <= kAngle * way.length();
        };
        const Vec3 peak = placeIn(value, Slice::kPeak) / value[Slice::kPeak + 3];
        for (const std::size_t i : {0u, 1u}) {
            if (!isAcross(placeIn(slope, 3 * i), slice.out[i]) ||
                !isAcross(peak - placeIn(value, 3 * i), slice.out[i])) {
                return false;
            }
        }
        return true;
    }

    // ---- What is made of it

    /// The degree along: between two planes, along a line, all of it is straight.
    int degree() const { return m_straight ? 1 : 5; }

    /// The B-spline points of all spans, each of which goes on smoothly in the next.
    std::vector<Parts> points() const {
        if (m_straight) return {m_nodes.front().slice.value, m_nodes.back().slice.value};
        std::vector<Parts> all = {m_spans.front().front().point.front()};
        for (const Spans& spans : m_spans) {
            for (const Quintic& span : spans) {
                all.insert(all.end(), span.point.begin() + 1, span.point.end() - 1);
            }
        }
        all.push_back(m_spans.back().back().point.back());
        return all;
    }

    std::vector<double> knots() const {
        const double from = m_nodes.front().t;
        const double to = m_nodes.back().t;
        if (m_straight) return {from, from, to, to};
        std::vector<double> knots(6, from);
        for (const Spans& spans : m_spans) {
            for (const Quintic& span : spans) {
                if (&spans != &m_spans.front() || &span != &spans.front()) {
                    knots.insert(knots.end(), 4, span.from);
                }
            }
        }
        knots.insert(knots.end(), 6, to);
        return knots;
    }

    void lay(Band& band) const {
        const std::vector<Parts> all = points();
        const std::vector<double> along = knots();
        const auto line = [&](std::size_t part) {
            std::vector<Vec3> places;
            places.reserve(all.size());
            for (const Parts& each : all) places.push_back(placeIn(each, part));
            Line made;
            if (m_straight) {
                const double from = m_nodes.front().t;
                const Vec3 by = (places[1] - places[0]) / (m_nodes.back().t - from);
                made.curve = std::make_shared<geo::LineCurve>(places[0] - by * from, unitOf(by),
                                                              by.length());
            } else {
                made.curve = std::make_shared<geo::NurbsCurve>(
                    std::move(places), std::vector<double>(all.size(), 1.0), along, degree());
            }
            made.from = m_nodes[m_start].t;
            made.to = m_nodes[m_end].t;
            made.point = made.curve->evaluate(made.from);
            return made;
        };
        band.convex = m_convex;
        band.touches = {line(0), line(3)};
        band.across = RunsAcross::V;
        band.rolled = m_round;
        if (m_round) band.path = line(Slice::kCentre);
        band.surface = m_round ? roundOver(all, along) : flatOver(all, along);
        const Node& start = m_nodes[m_start];
        const Vec3 normal =
            start.even.along.cross(placeIn(start.slice.value, 3) - placeIn(start.slice.value, 0));
        const Vec3 out = start.slice.out[0] + start.slice.out[1];
        band.facesEdge = (normal.dot(out) > 0.0) == m_convex;
    }

    /// From line to line at 0 and 1 across, and a little past them.
    std::shared_ptr<const geo::Surface> flatOver(const std::vector<Parts>& all,
                                                 const std::vector<double>& along) const {
        std::vector<std::vector<Vec3>> net;
        net.reserve(all.size());
        for (const Parts& each : all) {
            const Vec3 one = placeIn(each, 0);
            const Vec3 by = (placeIn(each, 3) - one);
            net.push_back({one - by * kPast, one + by * (1.0 + kPast)});
        }
        const std::vector<double> across = {-kPast, -kPast, 1.0 + kPast, 1.0 + kPast};
        return std::make_shared<geo::NurbsSurface>(
            std::move(net), std::vector<std::vector<double>>(all.size(), {1.0, 1.0}), along, across,
            5, 1);
    }

    std::shared_ptr<const geo::Surface> roundOver(const std::vector<Parts>& all,
                                                  const std::vector<double>& along) const {
        // A round that turns nearly half way is not taken so far past, for its weights stay well
        // over nothing.
        double least = 1.0;
        for (const Parts& each : all) least = std::min(least, each[Slice::kPeak + 3]);
        const double more = least < 1.0 ? least / (4.0 * (1.0 - least)) : 1.0;
        const double past = std::min(kPast, std::sqrt(0.25 + more) - 0.5);
        std::vector<std::vector<Vec3>> net;
        std::vector<std::vector<double>> weights;
        net.reserve(all.size());
        weights.reserve(all.size());
        for (const Parts& each : all) {
            const Vec3 one = placeIn(each, 0);
            const Vec3 two = placeIn(each, 3);
            const Vec3 peak = placeIn(each, Slice::kPeak);
            const double weight = each[Slice::kPeak + 3];
            std::vector<Vec3>& row = net.emplace_back();
            std::vector<double>& w = weights.emplace_back();
            // The same parabola in space and weight, between its places at a and at b.
            const auto add = [&](double a, double b) {
                const double x = (1.0 - a) * (1.0 - b);
                const double y = (1.0 - a) * b + a * (1.0 - b);
                const double z = a * b;
                w.push_back(x + y * weight + z);
                row.push_back((one * x + peak * y + two * z) / w.back());
            };
            add(-past, -past);
            add(-past, 1.0 + past);
            add(1.0 + past, 1.0 + past);
        }
        const std::vector<double> across = {-past,      -past,      -past,
                                            1.0 + past, 1.0 + past, 1.0 + past};
        return std::make_shared<geo::NurbsSurface>(std::move(net), std::move(weights), along,
                                                   across, degree(), 2);
    }

    const topo::HalfEdge& m_along;
    Part m_part;
    double m_large;  // how large the part is, or less
    std::array<Side, 2> m_side;
    std::array<Side, 2> m_wall;    // what a flat goes to: those, or others
    std::array<bool, 2> m_others;  // which are others
    std::array<double, 2> m_size;
    bool m_round;
    math::ModelTolerance m_tolerance;
    double m_from = 0.0, m_run = 0.0;    // the edge's own parameters, as the half-edge runs
    std::optional<Measured> m_measured;  // where it is not the whole edge, or the ball changes
    bool m_straight = false;             // it changes between two planes
    bool m_closed = false;
    bool m_convex = false;

    std::vector<Node> m_nodes;
    std::size_t m_start = 0, m_end = 0;  // the nodes at the edge's own ends
    std::vector<Spans> m_spans;          // from each node to the next; of none where it is straight
    std::string m_problem;
    bool m_tooLarge = false;
};

}  // namespace

Band rollAnywhere(const topo::HalfEdge& along, double radius, const math::ModelTolerance& tolerance,
                  const Part& part) {
    return Canal(along, part, {radius, radius}, true, tolerance).band();
}

Band strikeAnywhere(const topo::HalfEdge& along, const std::array<double, 2>& away,
                    const math::ModelTolerance& tolerance, const Part& part,
                    const std::array<const topo::Face*, 2>& walls) {
    return Canal(along, part, away, false, tolerance, walls).band();
}

}  // namespace hz::model::exact
