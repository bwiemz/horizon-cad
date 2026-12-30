#include "ProfileOutline.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <utility>

#include "ExactProfile.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/math/Constants.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec3.h"

namespace hz::model {

using math::Vec2;
using math::Vec3;

namespace {

/// Where segments ab and cd meet (touching counts), if they do.
std::optional<Vec2> segmentsMeet(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d,
                                 double tolerance) {
    const auto cross = [](const Vec2& u, const Vec2& v) { return u.x * v.y - u.y * v.x; };
    const Vec2 r = b - a;
    const Vec2 q = d - c;
    const double denom = cross(r, q);
    const double scale = std::max({r.length(), q.length(), 1e-300});
    if (std::abs(denom) > tolerance * scale) {
        const double t = cross(c - a, q) / denom;
        const double u = cross(c - a, r) / denom;
        const double slackT = tolerance / std::max(r.length(), 1e-300);
        const double slackU = tolerance / std::max(q.length(), 1e-300);
        if (t >= -slackT && t <= 1 + slackT && u >= -slackU && u <= 1 + slackU) {
            return a + r * std::clamp(t, 0.0, 1.0);
        }
        return std::nullopt;
    }
    // Parallel: they meet only if collinear and overlapping.
    if (std::abs(cross(c - a, r)) > tolerance * std::max(r.length(), 1e-300)) return std::nullopt;
    const double len2 = r.x * r.x + r.y * r.y;
    if (len2 <= 0.0) return std::nullopt;
    const auto along = [&](const Vec2& p) { return ((p - a).x * r.x + (p - a).y * r.y) / len2; };
    const double lo = std::max(0.0, std::min(along(c), along(d)));
    const double hi = std::min(1.0, std::max(along(c), along(d)));
    if (lo > hi + tolerance / std::sqrt(len2)) return std::nullopt;
    return a + r * lo;
}

/// The box of segment ab, grown by twice @p tolerance: two segments that
/// segmentsMeet finds meeting meet at a point within the tolerance of both,
/// so their boxes so grown overlap.
math::BoundingBox segmentReach(const Vec2& a, const Vec2& b, double tolerance) {
    const double grow = 2.0 * tolerance;
    return math::BoundingBox(Vec3(std::min(a.x, b.x) - grow, std::min(a.y, b.y) - grow, 0.0),
                             Vec3(std::max(a.x, b.x) + grow, std::max(a.y, b.y) + grow, 0.0));
}

/// The segments of a closed loop (i from loop[i] to the point after it), by
/// where they are: a loop is checked against a loop, or itself, in time
/// near its length, where every pair was tried, and a profile of 20,000
/// points took seconds to validate.
math::RTree<std::size_t> segmentIndex(const std::vector<Vec2>& loop, double tolerance) {
    std::vector<std::pair<std::size_t, math::BoundingBox>> segments;
    segments.reserve(loop.size());
    for (std::size_t i = 0; i < loop.size(); ++i) {
        segments.emplace_back(i, segmentReach(loop[i], loop[(i + 1) % loop.size()], tolerance));
    }
    // Packed at once: inserted one by one, a profile of 50,000 points took most of the time
    // its extrusion took (RTree::load).
    math::RTree<std::size_t> index;
    index.load(std::move(segments));
    return index;
}

/// Where the loop crosses or touches itself, if it does: a figure-eight, or a
/// boundary folded back onto itself, bounds no single region to extrude. The
/// first pair (i, j) in order that meets, as the pairs were tried.
std::optional<Vec2> selfCrossing(const std::vector<Vec2>& loop, double tolerance) {
    const std::size_t n = loop.size();
    if (n < 4) return std::nullopt;
    const math::RTree<std::size_t> index = segmentIndex(loop, tolerance);
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& a = loop[i];
        const Vec2& b = loop[(i + 1) % n];
        std::vector<std::size_t> near = index.query(segmentReach(a, b, tolerance));
        std::sort(near.begin(), near.end());
        for (const std::size_t j : near) {
            if (j < i + 2) continue;
            if (i == 0 && j == n - 1) continue;  // the closing segment meets the first
            const Vec2& c = loop[j];
            const Vec2& d = loop[(j + 1) % n];
            if (auto where = segmentsMeet(a, b, c, d, tolerance)) return where;
        }
    }
    return std::nullopt;
}

/// Where two loops' outlines meet, if they do: the first pair (i, j) in
/// order that meets.
std::optional<Vec2> loopsMeet(const std::vector<Vec2>& a, const std::vector<Vec2>& b,
                              double tolerance) {
    const math::RTree<std::size_t> index = segmentIndex(b, tolerance);
    for (std::size_t i = 0; i < a.size(); ++i) {
        const Vec2& p = a[i];
        const Vec2& q = a[(i + 1) % a.size()];
        std::vector<std::size_t> near = index.query(segmentReach(p, q, tolerance));
        std::sort(near.begin(), near.end());
        for (const std::size_t j : near) {
            if (auto where = segmentsMeet(p, q, b[j], b[(j + 1) % b.size()], tolerance)) {
                return where;
            }
        }
    }
    return std::nullopt;
}

/// Even-odd point in polygon.
bool inside(const Vec2& p, const std::vector<Vec2>& poly) {
    bool in = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[j];
        if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
            in = !in;
        }
    }
    return in;
}

/// The parameters @p at along @p curve, in order, without those that come within a few times
/// @p tolerance of the one before: chords as short as that, one after another, touch.
std::vector<double> wellApart(const exact::LoopCurve& curve, const std::vector<double>& at,
                              double tolerance) {
    const double least = 4.0 * tolerance;
    std::vector<double> kept{at.front()};
    Vec2 last = curve.ownPoint(at.front());
    for (std::size_t k = 1; k + 1 < at.size(); ++k) {
        const Vec2 here = curve.ownPoint(at[k]);
        if (here.distanceTo(last) <= least) continue;
        kept.push_back(at[k]);
        last = here;
    }
    const Vec2 end = curve.ownPoint(at.back());
    while (kept.size() > 1 && curve.ownPoint(kept.back()).distanceTo(end) <= least) kept.pop_back();
    kept.push_back(at.back());
    // A loop by itself has three chords or more: one no larger than that is left as it is.
    return !curve.isWhole || kept.size() > 3 ? kept : at;
}

/// The parameters that @p curve is parted at into chords, from its start to its end. A spline is
/// parted at its knots, in eight between them, and wherever it turns back in x or in y, so that no
/// chord of it crosses itself however small the loop it makes.
std::vector<double> partsOf(const exact::LoopCurve& curve, double tolerance) {
    using Kind = exact::LoopCurve::Kind;
    constexpr double kEach = math::kTwoPi / 32.0;
    std::vector<double> ends;
    int parts = 1;
    if (curve.kind == Kind::Spline) {
        parts = 8;  // to a polynomial, which a chord's quarters tell from one that turns back
        for (const double knot : curve.spline->knots()) {
            if (ends.empty() || knot > ends.back()) ends.push_back(knot);
        }
    } else {
        parts = std::clamp(static_cast<int>(std::ceil(curve.sweep / kEach)), 4, 64);
        ends = {curve.ownStart, curve.ownStart + curve.sweep};
    }
    std::vector<double> at;
    at.reserve((ends.size() - 1) * static_cast<std::size_t>(parts) + 1);
    for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
        for (int k = 0; k < parts; ++k) {
            at.push_back(ends[i] + (ends[i + 1] - ends[i]) * static_cast<double>(k) / parts);
        }
    }
    at.push_back(ends.back());
    if (curve.kind == Kind::Spline) {
        for (const Vec2& way : {Vec2(1.0, 0.0), Vec2(0.0, 1.0)}) {
            const std::vector<double> turns = curve.turnsAlong(way);
            at.insert(at.end(), turns.begin(), turns.end());
        }
        std::sort(at.begin(), at.end());
        at.erase(std::unique(at.begin(), at.end()), at.end());
        at = wellApart(curve, at, tolerance);
    }
    if (!curve.forward) std::reverse(at.begin(), at.end());
    return at;
}

}  // namespace

ProfileOutline::ProfileOutline(std::vector<std::shared_ptr<draft::DraftEntity>> edges,
                               double tolerance)
    : m_edges(std::move(edges)), m_tolerance(tolerance) {
    m_isStraight = std::all_of(m_edges.begin(), m_edges.end(), [](const auto& edge) {
        return dynamic_cast<const draft::DraftLine*>(edge.get()) != nullptr;
    });
    m_corners.reserve(m_edges.size());
    if (!m_isStraight) {
        layOut();
        m_box = m_loop->box();
        return;
    }
    Vec2 at;
    for (const auto& edge : m_edges) {
        const auto& line = static_cast<const draft::DraftLine&>(*edge);
        if (m_corners.empty()) at = line.start();
        m_corners.push_back(at);
        at = line.start().distanceTo(at) <= tolerance ? line.end() : line.start();
    }
    for (const Vec2& corner : m_corners) m_box.expand(Vec3(corner.x, corner.y, 0.0));
}

void ProfileOutline::layOut() {
    topo::LoopPolygon chords;
    const auto add = [&](std::shared_ptr<const geo::Curve2D> curve,
                         const std::vector<double>& parts) {
        Vec2 from = curve->evaluate(parts.front());
        for (std::size_t k = 0; k + 1 < parts.size(); ++k) {
            topo::LoopSegment chord;
            chord.curve = curve.get();
            chord.t0 = parts[k];
            chord.t1 = parts[k + 1];
            chord.a = from;
            chord.b = curve->evaluate(chord.t1);
            from = chord.b;
            chords.push_back(chord);
        }
        chords.back().join = m_tolerance;
        m_curves.push_back(std::move(curve));
    };
    if (m_isStraight) {
        for (std::size_t i = 0; i < m_corners.size(); ++i) {
            add(std::make_shared<geo::Line2D>(m_corners[i], m_corners[(i + 1) % m_corners.size()]),
                {0.0, 1.0});
        }
        m_loop = std::make_unique<topo::PlaneLoop>(std::move(chords));
        return;
    }
    Vec2 at;
    bool isPlaced = false;
    for (const auto& edge : m_edges) {
        std::optional<exact::LoopCurve> curve = exact::curveOf(*edge, nullptr);
        if (curve && !isPlaced) {
            at = curve->start;
            isPlaced = true;
        }
        m_corners.push_back(at);
        if (!curve) continue;  // an arc of no radius, which is one place
        const bool isForward = curve->start.distanceTo(at) <= m_tolerance;
        if (!curve->curved()) {
            const Vec2 to = isForward ? curve->end : curve->start;
            add(std::make_shared<geo::Line2D>(at, to), {0.0, 1.0});
        } else {
            curve->forward = isForward;
            add(curve->pcurve(true).curve, partsOf(*curve, m_tolerance));
        }
        at = isForward ? curve->end : curve->start;
    }
    m_loop = std::make_unique<topo::PlaneLoop>(std::move(chords));
}

topo::PlaneLoop& ProfileOutline::loop() {
    if (!m_loop) layOut();
    return *m_loop;
}

std::optional<Vec2> ProfileOutline::meetsItself() {
    return m_isStraight ? selfCrossing(m_corners, m_tolerance) : loop().meetsItself(m_tolerance);
}

std::optional<Vec2> ProfileOutline::meets(ProfileOutline& other) {
    return m_isStraight && other.m_isStraight ? loopsMeet(m_corners, other.m_corners, m_tolerance)
                                              : loop().meets(other.loop(), m_tolerance);
}

bool ProfileOutline::holds(const Vec2& point) {
    return m_isStraight ? inside(point, m_corners) : loop().goesRound(point, 0.0).value_or(false);
}

}  // namespace hz::model
