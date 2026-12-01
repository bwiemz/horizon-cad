#pragma once

// Internal to the geometry library: what the two paths of curve/surface intersection share. The
// closed forms (CurveSurface.cpp) and the general path (CurveSurfaceGeneral.cpp) find different
// nodes along the curve, but they place points in the box, apply the one touching rule to the
// separation at those nodes, and cut an overlap to the box in the same code, so that the two
// cannot part on what a point, a touching or an overlap is.

#include <string>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A curve parameter this close to another (relative to 1 + |t|) is the same node: a critical
/// point found in two neighbouring halves of a conic, at the end of the range, or by two pairs of
/// the general path's subdivision.
inline constexpr double kNodeMerge = 1e-10;
/// A periodic curve's or surface's range may exceed its period by this fraction (rounding in the
/// ends of a range that was computed as 2 pi), and a closed range's two ends are one point within
/// it.
inline constexpr double kPeriodSlack = 1e-9;

/// Appends @p what to a problem, "; " between two.
void addProblem(std::string& problem, const std::string& what);

/// "line", "circle", ... for a problem's text.
const char* curveName(CurveKind k);
/// "plane", "cylinder", ... for a problem's text.
const char* surfaceName(SurfaceKind k);

/// How a surface's box is met: the (u, v) of a point in the box's own window, or not at all.
class Placer {
public:
    Placer(const Surface& s, const UvBox& box, double tol);

    /// The point's parameters in the box's window, a point within the margin of an edge put on it.
    bool place(const math::Vec3& p, math::Vec2& out) const;

    /// As place(), from the surface's own parameters @p uv of the point's foot (Surface::invert's):
    /// for a caller that has them already.
    bool placeUv(const math::Vec2& uv, math::Vec2& out) const;

    /// As place(), but with only the rounding of the parameters as margin: where a stretch of a
    /// curve enters or leaves the box, the stretch is cut at the edge itself.
    bool placeExactly(const math::Vec3& p, math::Vec2& out) const;

    /// The surface's own parameters of the nearest point (in the surface's window, not the box's).
    math::Vec2 raw(const math::Vec3& p) const { return s_.invert(p); }

    /// How fast the surface moves with u at (u, v): zero at a pole or an apex.
    double speedU(const math::Vec2& uv) const;

    /// The rounding in a parameter near the box's edge: what invert() leaves of a value computed
    /// from the point (a few units in the last place, scaled by the size of the bounds).
    static double rounding(const Interval& box);

    /// The margin in each direction at a place: tol / speed.
    math::Vec2 margins(const math::Vec2& uv) const;

    /// The whole periods to add to a parameter @p x (a pcurve's, in the surface's own window) so
    /// that it is in the box's window, given the value @p want the curve has there in the window.
    double shift(double x, double want, const Interval& box, bool periodic, double period,
                 double slack) const;

    /// Whether @p p is beside a NURBS surface past its domain's edge where it does not close: its
    /// nearest point @p uv (the surface's own parameters) on the edge and the offset to it not
    /// along the normal.
    bool besideEdge(const math::Vec3& p, const math::Vec2& uv) const;

    bool periodicU() const { return periodU_; }
    bool periodicV() const { return periodV_; }
    double periodOfU() const { return periodOfU_; }
    double periodOfV() const { return periodOfV_; }

private:
    double margin(double speed) const;
    static bool fit(double x, const Interval& box, bool periodic, double period, double slack,
                    double& out);

    const Surface& s_;
    UvBox box_;
    double tol_;
    bool periodU_ = false, periodV_ = false;
    double periodOfU_ = 0.0, periodOfV_ = 0.0;
};

/// A place along the curve where the separation is measured, for the touching rule.
struct Node {
    double t = 0.0;
    /// The separation there: the signed distance to the surface (see the general path's in
    /// CurveSurfaceGeneral.cpp).
    double value = 0.0;
    /// A critical point of the separation, or an end of the range: a place a run of shallow nodes
    /// may be met at (the nearest approach of a touching). A node that is only a sample, or a
    /// crossing, is not one: a touching is at its extremum, not where it happens to be sampled.
    bool critical = true;
    /// A root of C(t) = S(u, v) that Newton's method converged to inside its pair: where its run
    /// crosses, when it is the run's only one.
    bool crossing = false;
    /// The root came from a pair whose cones show it meets at most once: the curve passes through
    /// the surface there, whatever the separation reads farther off.
    bool transversal = false;
    /// A sample of a stretch the general path found lying within the tolerance: a run with one may
    /// be an overlap of a stretch, and is tested for that.
    bool lying = false;
};

/// The curve, the surface, the box and the output that both paths write to: validation, the
/// separation along the curve, the touching rule over nodes, points placed in the box, and
/// overlaps cut to the box with their pcurves.
class Classifier {
public:
    Classifier(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
               const math::ModelTolerance& tol, CurveSurfaceIntersection& out);
    virtual ~Classifier() = default;
    Classifier(const Classifier&) = delete;
    Classifier& operator=(const Classifier&) = delete;
    Classifier(Classifier&&) = delete;
    Classifier& operator=(Classifier&&) = delete;

protected:
    struct Raw {
        double t;
        Contact contact;
        bool atEnd;
    };

    /// The separation of the curve's point at @p t from the surface, signed by the side du x dv
    /// points to; NaN where none can be measured. The closed forms' is Task 1's signedDistance.
    virtual double sd(double t) const;

    bool fail(const std::string& why);
    /// The tolerance, the range (finite, not empty, a periodic curve's at most a period).
    bool validateRange();
    /// The surface: a typed one's frame and sizes (a torus whose tube reaches its axis refused);
    /// a NURBS surface's degrees.
    bool validateSurface();
    /// The box: finite, not empty, at most a period wide in a periodic direction.
    bool validateBox();

    /// The touching rule over @p nodes (in increasing t, the range's ends among them): each run of
    /// shallow nodes (|separation| <= tol, to its rounding at a run's edge: inBand) is one point, a
    /// crossing where the separation has opposite signs either side of it and a touching where it
    /// has the same, and nodes all shallow are an overlap. The points and overlaps are then cut to
    /// the box. With
    /// @p general, the general path's runs (generalRuns).
    void classify(const std::vector<Node>& nodes, bool general);

    /// The surface's own parameters of the curve's point at @p t: where it is placed in the box.
    /// The closed forms' is Surface::invert; the general path's is its measured foot.
    virtual math::Vec2 footOf(double t) const;

    /// Whether the curve's point at @p t is past the surface's own edge, beside it (a NURBS
    /// surface's domain ending, the point farther than the tolerance from it and its nearest point
    /// on the edge, off to the side). Never, for a typed surface.
    virtual bool pastEdge(double t) const;

    /// The point at @p r.t, placed in the box (dropped outside it), with its measured tolerance.
    void addPoint(const Raw& r);

    /// The parameter in [a, b] where the separation changes sign (it has opposite signs at the
    /// two ends), to the rounding of t, and the end that is nearer the surface if it ends there.
    double crossing(double a, double b, double va) const;

    /// The curve over [a, b] lies on the surface within @p tolerance: its stretches inside the box,
    /// each with its pcurve, cut where a periodic parameter passes the box's edge or the curve
    /// passes a pole.
    void overlap(double a, double b, double tolerance);

    /// The rounding of the separation measured at the curve's point at @p t: a few units in the
    /// last place of the sums it is made of, in units of the point's larger coordinate. Two
    /// separations within it of each other cannot be told apart.
    double separationRounding(double t) const;

    /// A closed turn of a periodic curve (its range a whole period): its range's two ends are one
    /// point, and the curve goes on through it.
    bool closedTurn() const;

    /// The curve's period (a closed turn's).
    double period() const;

    const Curve3& c_;
    double t0_, t1_;
    const Surface& s_;
    UvBox box_;
    math::ModelTolerance tol_;
    CurveSurfaceIntersection& out_;
    Placer placer_;

private:
    /// Which nodes extremumOf looks among.
    enum class Among { All, Critical, Roots };
    /// Whether @p node is one of those @p among names.
    static bool counted(const Node& node, Among among);
    /// Which nodes are in the band of the tolerance, the runs' nodes: those whose separation is
    /// within it, and those past it by no more than its rounding (beyondBand) between such nodes,
    /// at a run's edge (Ruling 24): there the separation passes the tolerance once and changes
    /// slowly, nodes read above and below the tolerance by turns by rounding alone, and one that
    /// read above split a run of one node off the touching. Never a dip's bottom, the node
    /// farthest past the tolerance where the separation passes it at a local extremum, with the
    /// run deeper in the band on both sides: the curve leaves the band there.
    std::vector<char> inBand(const std::vector<Node>& nodes) const;
    /// Whether a separation @p value at @p t is past the tolerance by more than its rounding.
    bool beyondBand(double t, double value) const;
    /// The closed forms' runs: the sides of a run are the signs of the deep nodes either side of
    /// it (critical points of the separation, so nothing crosses between them and the run).
    void closedRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                    std::vector<Raw>& found);
    /// The general path's runs. A run's sides are measured just outside where it leaves the band
    /// of the tolerance, near the surface, not at the deep nodes (which may be far off it, where a
    /// NURBS surface's nearest point is not to be trusted); a crossing is placed at the run's one
    /// root of C = S, or by bisection between those near sides; a touching at its extremum, or by
    /// golden section inside the band; a run whose separation is flat is an overlap stretch; and
    /// a run whose one root is certified transversal crosses whatever its sides read.
    void generalRuns(const std::vector<Node>& nodes, const std::vector<char>& band,
                     std::vector<Raw>& found);
    /// The point of a run the range starts or ends in, both paths': the nodes [from, to), the
    /// range's end among them at @p end (0, the range's start, or the last node, its end), the
    /// run's deep side @p side. A crossing at the range's end (Ruling 11: the curve ends on the
    /// surface) where the run has no extremum inside the range (the separation's slope at the end
    /// says so), or where the end is nearer the surface than the extremum by more than the
    /// rounding; else the touching an inner run's is (touchingAt): the extremum (of the nodes
    /// @p among names, or from the end), polished in (@p lo, @p hi), where it can be placed, else
    /// the centre of the run's stretch in the band, [@p inA, @p inB], which the range's end bounds
    /// on its side.
    Raw endRun(const std::vector<Node>& nodes, std::size_t from, std::size_t to, std::size_t end,
               double side, Among among, double lo, double hi, double inA, double inB) const;
    /// A closed turn's run across its range's two ends, the inner run it is: the nodes from the
    /// deep node before it to the deep node after it (from @p lastDeep - 1 up to the range's end
    /// t1, all a period back and t1 itself left out; then from t0, which is t1's point, to
    /// @p firstDeep). Its parameters before t0 lie outside the range; intoRange brings what is
    /// found there back.
    std::vector<Node> acrossTheSeam(const std::vector<Node>& nodes, std::size_t firstDeep,
                                    std::size_t lastDeep) const;
    /// A parameter of a run across a closed turn's seam brought into the range: one before t0 a
    /// period on, to t1's end; one at the seam itself (t0 to the merging of nodes) at t0. Both
    /// paths report a touching or a crossing there at the same end of the range.
    double intoRange(double t) const;
    /// The separation's slope along the curve at @p t: its unit tangent on the unit normal at its
    /// nearest point.
    double slope(double t) const;
    /// The closed forms' touching point @p t (a critical point of the implicit equation)
    /// polished, in (lo, hi), to the separation's own extremum, where the two part.
    double polished(double t, double lo, double hi) const;
    /// Whether the separation's extremum at @p t can be placed inside the tolerance: its slope's
    /// rounding over its second derivative, in space. The one decision both paths take.
    bool placeable(double t) const;
    /// The touching point of the run [from, to) whose sides are on @p side (+1 or -1) of the
    /// surface: its extremum towards the other side, the nearest approach of a dip that stays on
    /// its side and the deepest point of one that crosses and comes back (Ruling 8: "at that
    /// extremum"). Where several nodes' separations are equal to their rounding (a contact too
    /// flat for rounding to tell its critical points apart, which an implicit equation's or a
    /// fit's own critical points crowd round), the middle of them: their extremum is not to be
    /// told, and the middle is the touching region's centre. Among the nodes @p among names.
    double extremumOf(const std::vector<Node>& nodes, std::size_t from, std::size_t to, double side,
                      Among among) const;
    /// The touching point of the run between the deep nodes @p a and @p b (both paths'): the
    /// extremum of the nodes @p among names (extremumOf), polished to the separation's own, where
    /// it can be placed (placeable); else the centre of the run's stretch in the band, from
    /// @p inA to @p inB.
    double touchingAt(const std::vector<Node>& nodes, std::size_t a, std::size_t b, double side,
                      Among among, double inA, double inB) const;

    bool inBox(double t) const;
    double edge(double outside, double inside) const;
    bool continuousAt(double t, const math::Vec2& ref, math::Vec2& out) const;
    int leftU(const math::Vec2& uv) const;
    int leftV(const math::Vec2& uv) const;
    void splitStretch(double a, double b, double tolerance);
    double leastSpeedU(double a, double b) const;
    bool pcurveInBox(const Pcurve& pc) const;
    void addStretch(double a, double b, double tolerance);

    /// The general path's run that lies along the surface: the stretch [a, b] where the curve
    /// stays within the tolerance about the run (its ends found by bisection on the distance),
    /// if over it the separation keeps to a plateau near its least for more than half the stretch,
    /// or turns three times or more (the curve following the surface): an overlap, not a touching
    /// (Ruling 20; the constants' comments give the numbers).
    bool flatStretch(double before, double first, double last, double after, double& a, double& b,
                     double& worst) const;
    /// Where |separation| passes the tolerance between @p deep and @p shallow: the last place
    /// inside the band, and (in @p outside, when asked) the first outside it.
    double bandEdge(double deep, double shallow, double* outside = nullptr) const;
};

/// The general path (CurveSurfaceGeneral.cpp): any curve against any surface, by subdivision of
/// curve segments against surface patches, Newton's method, the touching rule and overlaps.
void intersectGeneral(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
                      const math::ModelTolerance& tol, CurveSurfaceIntersection& out);

}  // namespace hz::geo::intersect::detail
