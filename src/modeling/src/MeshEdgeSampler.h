#pragma once

// Internal to TrimmedFaceMesher: each edge discretised once for both its faces, and each face's
// grid planned first so that straight edges along a surface bent one way meet its rows.

#include <algorithm>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/TrimmedFaceMesher.h"
#include "horizon/topology/Solid.h"

namespace hz::model::detail {

using math::Vec2;
using math::Vec3;
using topo::Edge;
using topo::Face;
using topo::HalfEdge;

inline constexpr double kInfinity = std::numeric_limits<double>::infinity();

template <typename V>  // Vec2 or Vec3
double distanceToSegment(const V& p, const V& a, const V& b) {
    const V ab = b - a;
    const double len2 = ab.lengthSquared();
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    return (p - (a + ab * t)).length();
}

/// The angle between two directions, neither of them zero.
inline double angleBetween(const Vec3& a, const Vec3& b) {
    return std::atan2(a.cross(b).length(), a.dot(b));
}

/// An edge discretised once for both its faces.
struct EdgeSamples {
    std::vector<double> t;     // curve parameters, curveStart to curveEnd
    std::vector<Vec3> points;  // the curve at t; at the ends, the vertices' own points
    std::string problem;
};

/// How the face's (u, v) is scaled for triangulating, and the grid steps its bending allows.
struct Spacing {
    double su = 1.0;  // w = (u su, v sv): near lengths on the surface, for Delaunay to judge
    double sv = 1.0;
    double du = kInfinity;
    double dv = kInfinity;
    int flat = -1;  // for a surface bent one way, the parameter (0 u, 1 v) it is flat along
    /// The grid of a ball, a torus, or a B-spline surface that narrows to a pole: each interior
    /// row's own u step (EdgeSampler::ownSteps), bottom row first. Empty for a grid of one u step.
    /// With byColumns, each interior column's own v step.
    std::vector<double> rowSteps;
    bool byColumns = false;
    /// Where the rows are (or the columns, with byColumns), the box's ends first and last, where
    /// they have steps of their own or are not equally apart: nearer where the surface narrows to a
    /// point, or where its parameter runs faster. Line k is at lineW[k] in w; equally apart, they
    /// would be @c apart from one another in (u, v).
    std::vector<double> lines;
    std::vector<double> lineW;
    double apart = 0.0;
    /// How far a chord on the face may sag where the surface bends least: the chord tolerance, or
    /// less where even there one that sagged so far would turn by more than maxAngle.
    double sag = 0.0;
    /// Where, across the lines, the surface is next to nothing wide, beside where it is widest,
    /// about a point it comes to: no normal is judged there, as in a pole's disc.
    std::vector<std::pair<double, double>> thin;
    /// A cone's full-period band whose rows would stray (Ruling 7): rows dv apart from half a row
    /// in at each end, every other one half a step along u. Its straight edges along v are
    /// sampled at multiples of dv, between the rows.
    bool staggered = false;
    /// Which staggered rows are shifted: the odd ones, or with shiftFirst the even ones.
    bool shiftFirst = false;

    /// (u, v) in w, and back.
    Vec2 toW(const Vec2& p) const {
        if (lines.empty()) return {p.x * su, p.y * sv};
        return byColumns ? Vec2{moved(lines, lineW, p.x), p.y * sv}
                         : Vec2{p.x * su, moved(lines, lineW, p.y)};
    }
    Vec2 fromW(const Vec2& w) const {
        if (lines.empty()) return {w.x / su, w.y / sv};
        return byColumns ? Vec2{moved(lineW, lines, w.x), w.y / sv}
                         : Vec2{w.x / su, moved(lineW, lines, w.y)};
    }
    /// How many lines up from the first @p at is; past the ends as in the last space.
    double lined(double at) const {
        const std::size_t k = spaceOf(lines, at);
        return static_cast<double>(k) + (at - lines[k]) / (lines[k + 1] - lines[k]);
    }
    /// Which space between two of @p ends @p at is in, or is nearest to.
    static std::size_t spaceOf(const std::vector<double>& ends, double at) {
        const auto after = std::upper_bound(ends.begin(), ends.end(), at) - ends.begin();
        return std::clamp<std::size_t>(static_cast<std::size_t>(after), 1, ends.size() - 1) - 1;
    }
    /// The place among the lines @p to that @p at has among the same lines @p from; past the ends
    /// as in the last space.
    static double moved(const std::vector<double>& from, const std::vector<double>& to, double at) {
        const std::size_t k = spaceOf(from, at);
        return to[k] + (at - from[k]) / (from[k + 1] - from[k]) * (to[k + 1] - to[k]);
    }
    /// Whether the @p count places from @p p on are all in one stretch where the surface is next to
    /// nothing wide (thin).
    bool areThin(const Vec2* p, std::size_t count) const {
        return std::any_of(thin.begin(), thin.end(), [&](const std::pair<double, double>& range) {
            return std::all_of(p, p + count, [&](const Vec2& q) {
                const double at = byColumns ? q.x : q.y;
                return at >= range.first && at <= range.second;
            });
        });
    }
};

/// Where a face's loop runs along a pole or an apex: the point the surface comes to there, and how
/// far round it the surface is that point to within the tolerance it was found by: its disc. No
/// normal is judged in the disc. The surface there is the point to within tolerance, and its normal
/// is noise (a B-spline row that collapses only within tolerance turns every way near it).
struct Pole {
    Vec3 point;
    double radius = 0.0;
};

/// Whether each of @p points lies in the disc of one of @p poles (the same one).
inline bool inPoleDisc(const std::vector<Pole>& poles, const Vec3* points, std::size_t count) {
    for (const Pole& pole : poles) {
        bool all = true;
        for (std::size_t i = 0; i < count && all; ++i) {
            all = (points[i] - pole.point).length() <= pole.radius;
        }
        if (all) return true;
    }
    return false;
}

/// How a loop runs between two of its half-edges in (u, v), from where one's pcurve ends to where
/// the next one's starts.
enum class Join {
    Meets,  // within the join's allowance, as every join off a pole does
    Pole,   // along a stretch where the surface stays at the vertex both reach
    Jumps,  // along one where it does not: no mesh can follow it
};

/// The join from @p end to @p start on @p s, measured in w by @p sp's scales: Meets within
/// @p allowance (NaN included; the tolerance has no say, or a pole on a face smaller than it would
/// be taken for a join); otherwise Pole where the surface stays within @p near of @p vertex all the
/// way along, sampled, and Jumps where it does not.
Join joinOf(const geo::Surface& s, const Spacing& sp, const Vec2& end, const Vec2& start,
            const Vec3& vertex, double allowance, double near);

/// A face's grid, planned before its edges are sampled so that straight edges along a surface
/// bent one way can be sampled at its rows; and the poles its outer loop runs along.
struct Plan {
    Vec2 lo;
    Vec2 hi;
    Spacing spacing;
    std::vector<Pole> poles;
    /// A cone's apex, with the chord tolerance for its disc, whether or not a loop comes there. One
    /// that passes beside it turns half round the cone in no length.
    std::optional<Pole> tip;
};

/// One segment of an edge's samples, by its index in the edge's own order.
using Segment = std::pair<const Edge*, std::size_t>;

/// A segment to be halved, and how many times over (each part again): 1 or more.
struct Halving {
    Segment segment;
    int times = 1;
};

/// Samples every edge of a solid once, for both its faces, and plans every face's grid.
class EdgeSampler {
public:
    /// @p options as they are for all its faces, and @p finenessOf those meshed otherwise
    /// (MeshOptions::finenessOf), which outlives it.
    using FinenessOf = std::unordered_map<const Face*, MeshFineness>;
    EdgeSampler(const topo::Solid& solid, const MeshOptions& options, const FinenessOf& finenessOf)
        : solid_(solid), opt_(options), all_(options), finenessOf_(finenessOf) {}

    /// Plans every live face's grid, then samples every live edge. Stops part way once
    /// MeshOptions::cancelled is set: the mesher then meshes nothing.
    void sampleEdges();

    /// Halves the given segments of each edge, for both its faces, as often as the most any asks
    /// for, and suits the edge to them again. The faces whose boundaries changed, in no particular
    /// order.
    std::vector<const Face*> halveSegments(const std::vector<Halving>& halvings);

    /// @p e's samples; null for an edge that was not sampled.
    const EdgeSamples* samples(const Edge* e) const {
        const auto it = edges_.find(e);
        return it == edges_.end() ? nullptr : &it->second;
    }
    /// @p h's pcurve parameter at each of its edge's samples, in its own direction; null for a
    /// half-edge that was not sampled.
    const std::vector<double>* parameters(const HalfEdge* h) const {
        const auto it = params_.find(h);
        return it == params_.end() ? nullptr : &it->second;
    }
    /// @p f's grid; null for a face that could not be planned.
    const Plan* plan(const Face* f) const {
        const auto it = plans_.find(f);
        return it == plans_.end() ? nullptr : &it->second;
    }
    /// The model tolerance loops are laid out with: topo::exactTolerance of the solid, set by
    /// sampleEdges.
    const math::ModelTolerance& tolerance() const { return tol_; }

private:
    /// How far one direction may sag: an edge's chords (also as their (u, v) midpoints map onto
    /// each face), a grid cell's sides. A triangle's error combines two directions, and near an
    /// edge its own; with each held to half the tolerance, refinement at a boundary converges
    /// (a triangle on a boundary chord errs by at most 8/9 of the chord's sag there).
    double sideTolerance() const { return 0.5 * opt_.chordTolerance; }

    /// How far one step may turn where the angle, not the tolerance, sets it: an edge's chord, a
    /// grid cell's side. Half maxAngle, so that the first mesh already keeps triangles that
    /// share an edge within maxAngle of one another (each within a half step's turn of the
    /// surface there). Steps at the whole angle left about a fifth of the triangles on a thin
    /// torus turned, and refining them cascaded to 15 times the triangles.
    double stepAngle() const { return 0.5 * opt_.maxAngle; }

    void planFace(const Face& f);
    double rowsAlong(const HalfEdge& h) const;
    /// The u steps a row of a grid may have: with the rows beside it at steps of their own, or all
    /// at the same.
    struct RowSteps {
        double own = kInfinity;
        double same = kInfinity;
    };
    RowSteps rowSteps(const geo::Surface& s, double u0, double u1, double v, double dv,
                      bool byColumns) const;
    void ownSteps(const geo::Surface& s, const Vec2& lo, const Vec2& hi, bool byColumns,
                  Spacing& sp) const;
    std::vector<double> gradedLines(const geo::Surface& s, const Vec2& lo, const Vec2& hi,
                                    Spacing& sp) const;
    void unevenLines(const geo::NurbsSurface& s, const Vec2& lo, const Vec2& hi, Spacing& sp) const;
    static double rowRadius(const geo::Surface& s, const Vec2& lo, const Vec2& hi, bool byColumns,
                            double at);
    bool turns(const geo::Surface& s, const Plan* plan, const Vec2& a, const Vec2& c,
               const Vec2& b) const;
    static bool spansRows(const Plan* plan, const Vec2& a, const Vec2& b);
    void sampleEdge(const Edge& e, EdgeSamples& es);
    void suitEdge(const Edge& e, EdgeSamples& es);
    Spacing spacingOf(const geo::Surface& s, const Vec2& lo, const Vec2& hi, bool band) const;
    double uLineStep(const geo::Surface& s, const Vec2& lo, const Vec2& hi, double v) const;

    /// Works from here on to what @p f, or @p e by the finer of its faces, is meshed at.
    void suitOptionsTo(const Face& f);
    void suitOptionsTo(const Edge& e);

    const topo::Solid& solid_;
    MeshOptions opt_;  ///< of the face or the edge at hand
    const MeshFineness all_;
    const FinenessOf& finenessOf_;
    math::ModelTolerance tol_;
    std::unordered_map<const Edge*, EdgeSamples> edges_;
    std::unordered_map<const Face*, Plan> plans_;
    /// Each sampled half-edge's pcurve parameter at each of its edge's samples, in its own
    /// direction.
    std::unordered_map<const HalfEdge*, std::vector<double>> params_;
};

}  // namespace hz::model::detail
