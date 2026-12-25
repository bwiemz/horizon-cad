#pragma once

// Internal to the geometry library: the one touching rule of the intersection library, over the
// separation along a curve. Curve/surface intersection (CurveSurface.h's Classifier: the
// separation is the signed distance to the surface) and curve/curve intersection (CurveCurve.h's
// Pair: the signed distance from the other curve in their common plane, or the distance between
// them where they lie in no common plane) both hand it their nodes along the curve, from their
// closed forms and from their general paths, so that no path can part from another on what a
// crossing, a touching or an overlap is. Each says what its separation is and how a point and an
// overlap it finds are cut to the other operand's bounds.

#include <string>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/ModelTolerance.h"

namespace hz::geo::intersect::detail {

/// A curve parameter this close to another (relative to 1 + |t|) is the same node: a critical
/// point found in two neighbouring halves of a conic, at the end of the range, or by two pairs of
/// the general path's subdivision.
inline constexpr double kNodeMerge = 1e-10;
/// A periodic curve's or surface's range may exceed its period by this fraction (rounding in the
/// ends of a range that was computed as 2 pi), and a closed range's two ends are one point within
/// it.
inline constexpr double kPeriodSlack = 1e-9;
/// Bisections end when the bracket cannot be halved; this only bounds a hostile input.
inline constexpr int kBisectionRounds = 200;

/// Appends @p what to a problem, "; " between two, unless that is said already; after three it only
/// says that there are more. A search can fail at a hundred places for one reason.
void addProblem(std::string& problem, const std::string& what);

/// A place along the curve where the separation is measured, for the touching rule.
struct Node {
    double t = 0.0;
    /// The separation there: the signed distance to the surface (see the general path's in
    /// CurveSurfaceGeneral.cpp), or to the other curve (CurveCurve.h).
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

/// The touching rule over the separation along a curve @c c_ over [@c t0_, @c t1_]: validation of
/// the range, the runs of nodes within the tolerance, a crossing, a touching or an overlap for
/// each, and where it is. A subclass gives the separation and its slope, and places what is found.
class TouchingRule {
public:
    TouchingRule(const Curve3& c, Interval range, const math::ModelTolerance& tol,
                 std::string& problem);
    virtual ~TouchingRule() = default;
    TouchingRule(const TouchingRule&) = delete;
    TouchingRule& operator=(const TouchingRule&) = delete;
    TouchingRule(TouchingRule&&) = delete;
    TouchingRule& operator=(TouchingRule&&) = delete;

protected:
    struct Raw {
        double t;
        Contact contact;
        bool atEnd;
    };

    /// The separation of the curve's point at @p t from the other operand, signed by its side;
    /// NaN where none can be measured.
    virtual double sd(double t) const = 0;
    /// The separation's slope along the curve at @p t: its unit tangent on the unit normal at its
    /// nearest point (the distance's gradient).
    virtual double slope(double t) const = 0;
    /// Whether the curve's point at @p t is past the other operand's own edge, beside it (a NURBS
    /// surface's domain ending, or a NURBS curve's: the point farther than the tolerance from it
    /// and its nearest point on the edge, off to the side). Never, for a typed operand.
    virtual bool pastEdge(double /*t*/) const { return false; }
    /// The point at @p r.t, placed in the other operand's bounds (dropped outside them), with its
    /// measured tolerance.
    virtual void addPoint(const Raw& r) = 0;
    /// The curve over [a, b] lies on the other operand within @p tolerance: its stretches inside
    /// the other's bounds.
    virtual void overlap(double a, double b, double tolerance) = 0;
    /// A closed turn's curve over [@p from, t1] and on through its seam over [t0, @p to] lies on
    /// the other operand: one overlap its range's two ends cut in two. A seam is no end: a piece
    /// it cuts off no longer than the tolerance joins the other across it (a point with that
    /// one's end, left), never a point. Here by the two stretches' lengths; curve/curve
    /// (CurveCurve.h's Pair) by its pieces in the other's range, the rule it keeps at the other
    /// curve's seam too.
    virtual void overlapAcrossSeam(double from, double to, double tolerance);
    /// Whether the separation has no side: a distance between two curves that lie in no common
    /// plane. Then each run of nodes within the tolerance is one point (unsignedRuns), on both
    /// paths, its contact from unsignedContact.
    virtual bool unsignedSeparation() const { return false; }
    /// The contact of a meeting at @p t where the separation has no side (unsignedRuns).
    virtual Contact unsignedContact(double /*t*/) const { return Contact::Crossing; }
    /// The rounding of the slope at @p t beyond the few units in the last place of a slope taken
    /// along unit vectors (placeable's): a slope taken along the direction of a difference of
    /// points only a tolerance long (a distance without side) carries that difference's rounding
    /// over its length.
    virtual double slopeNoise(double /*t*/) const { return 0.0; }

    bool fail(const std::string& why);
    /// The tolerance, the range (finite, not empty, a periodic curve's at most a period).
    bool validateRange();

    /// The touching rule over @p nodes (in increasing t, the range's ends among them): each run of
    /// shallow nodes (|separation| <= tol, to its rounding at a run's edge: inBand) is one point, a
    /// crossing where the separation has opposite signs either side of it and a touching where it
    /// has the same, and nodes all shallow are an overlap. The points and overlaps are then cut to
    /// the box. With
    /// @p general, the general path's runs (generalRuns).
    void classify(const std::vector<Node>& nodes, bool general);

    /// Adds to a closed form's nodes the separation's own peak beside one that reads just within
    /// the tolerance, where it is past it. The nodes are critical points of the surface's equation,
    /// which on a cone or a torus are not quite the separation's: where the separation is flat they
    /// read short of the peak, and a dip just past the tolerance would have no node outside it, to
    /// be called a touching or an overlap that stands too far off.
    void addPeaks(std::vector<Node>& nodes) const;

    /// A closed form whose polynomial came out as rounding all along: the curve lies on the other
    /// operand, an overlap of the whole range where its separation at kConfirmSamples places
    /// confirms it; else @p lost is the problem.
    void confirmLying(const std::string& lost);

    /// The point of a run the range starts (@p atStart) or ends in, from its nodes: the range's
    /// end first (atStart) or last, the run's own between, and a deep node (past the tolerance)
    /// at the other end. What classify gives such a run on the closed forms (endRun, or the
    /// unsigned rule's end): the one decision for a range's end, whichever operand's range it is
    /// (Ruling 27; CurveCurve.h's Pair hands it the end of the other curve's range).
    Raw endOfRun(const std::vector<Node>& nodes, bool atStart);

    /// Looks for a place between @p a and @p b (neighbouring nodes of a general path, both within
    /// the tolerance) where |separation| passes the tolerance: a few samples, then golden section
    /// about the farthest. True with that place as a (non-critical) node.
    bool probe(double a, double b, Node& deep) const;

    /// The parameter in [a, b] where the separation changes sign (it has opposite signs at the
    /// two ends), to the rounding of t, and the end that is nearer the surface if it ends there.
    double crossing(double a, double b, double va) const;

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
    math::ModelTolerance tol_;
    std::string& problem_;

private:
    /// Which nodes extremumOf looks among.
    enum class Among { All, Critical, Roots };
    /// The stretch of a run that lies along the other operand.
    struct Stretch {
        double a = 0.0, b = 0.0, worst = 0.0;
    };
    /// A run's side towards the deep node @c deep of its nodes, from its node @c edge: the sign of
    /// the separation just outside where the run leaves the band, near the other operand.
    struct Side {
        double in = 0.0;   ///< the last place inside the band
        double out = 0.0;  ///< the first outside it
        double sign = 1.0;
    };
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
    /// The runs of a separation with no side, both paths' (unsignedRuns' header in
    /// TouchingRule.cpp): each run one point, where the curves meet in it or else at its nearest
    /// approach (approachOf), its contact from unsignedContact; one the range starts or ends in a
    /// crossing at the range's end where the end is its nearest approach; one that lies flat
    /// along the other operand an overlap (on the general path, as in generalRuns).
    void unsignedRuns(const std::vector<Node>& nodes, const std::vector<char>& band, bool general,
                      std::vector<Raw>& found);
    /// The nearest approach of the nodes [from, to) of @p ns, where the separation has no side:
    /// among the nodes @p among names where the run has any, else among them all, a distance
    /// within kMeeting of the tolerance read as zero (the middle of tied ones: extremumOf).
    double nearestApproach(const std::vector<Node>& ns, std::size_t from, std::size_t to,
                           Among among) const;
    /// Whether the curves pass through each other at @p t (a distance within kMeeting of the
    /// tolerance): a root, placed as it is; an extremum is placed only where it can be.
    bool met(double t) const;
    /// Where the curves meet (met) in [lo, hi], a run's stretch in the band, where the separation
    /// has no side, in increasing t: the distance's least about each of kMeetingSamples even
    /// places where it is least among them, by golden section, those that meet kept, one within
    /// the tolerance of the last in space being that one. The same search on both paths, of the
    /// band alone: where two curves cross at the small angle theta, every place within kMeeting
    /// of the tolerance reads as met along a stretch kMeeting tol / theta long (many tolerances
    /// at theta = 1e-5), and a path's own nodes there are wherever it found them.
    std::vector<double> meetingsIn(double lo, double hi) const;
    /// A run's nearest approach where the separation has no side, and where its point is placed.
    struct Approach {
        double nearest = 0.0;  ///< the nearest approach (the meeting nearest, where it meets)
        double at = 0.0;       ///< where the point is placed
        double least = 0.0;    ///< the distance at the nearest approach
        Contact contact = Contact::Crossing;
    };
    /// The approach of the run of @p ns [from, to), its stretch in the band from @p edgeA to
    /// @p edgeB (the one decision of unsignedRuns and unsignedEnd, both paths'): where the curves
    /// meet in the stretch (meetingsIn), at the meeting, or where they meet twice or more (a dip
    /// through and back) at the middle in space of the first and the last (bandCentre), a
    /// touching where they meet tangent anywhere (unsignedContact); else at the nodes' nearest
    /// approach (nearestApproach), placed by placedApproach, its contact decided there.
    Approach approachOf(const std::vector<Node>& ns, std::size_t from, std::size_t to, Among among,
                        double edgeA, double edgeB) const;
    /// Where a meeting whose nearest approach is @p t is placed, where the separation has no side:
    /// at @p t where the curves meet there or its extremum can be placed (placeable), else at the
    /// centre of the run's stretch in the band, from @p edgeA to @p edgeB (bandCentre). Its
    /// contact is decided at @p t either way (Ruling 28).
    double placedApproach(double t, double edgeA, double edgeB) const;
    /// The centre of a stretch of the curve from @p a to @p b in space: its point nearest the
    /// middle of the two ends, the same point however the curve is parametrised (Ruling 28). The
    /// one place every rule puts a point it cannot put at an extremum (Ruling 30): the signed
    /// rule's touching too flat to place (touchingAt, endRun, the general path's runs), and the
    /// rule in space's nearest approach; in 2D the middle in the plane's own coordinates.
    double bandCentre(double a, double b) const;
    /// The point of a run [from, to) the range starts (@p end 0) or ends (@p end the last node)
    /// in, where the separation has no side: a crossing at the end where that is the run's
    /// nearest approach (to the rounding), else the nearest approach by unsignedContact.
    Raw unsignedEnd(const std::vector<Node>& nodes, std::size_t from, std::size_t to,
                    std::size_t end, Among among) const;
    /// The side of the run of @p ns towards its deep node @p deep, from its node @p edge.
    Side sideOf(const std::vector<Node>& ns, std::size_t deep, std::size_t edge) const;
    /// Whether the general path's run of @p nodes [from, to) is an overlap stretch, not a point,
    /// and the stretch @p st if so: where the curve lies along the other operand there. Where the
    /// run is bounded on each side (that is not the range's end) by the operand's own edge, the
    /// curve going on past a NURBS that ends (it does not rise away from the operand anywhere, so
    /// it lies on it wherever it is over it), or else where its separation is flat. Only a run
    /// where the subdivision found the curve lying along the operand can be one.
    bool flatRun(const std::vector<Node>& nodes, std::size_t from, std::size_t to,
                 Stretch& st) const;
    /// The point of a run the range starts or ends in, both paths': the nodes [from, to), the
    /// range's end among them at @p end (0, the range's start, or the last node, its end), the
    /// run's deep side @p side. A crossing at the range's end (Ruling 11: the curve ends on the
    /// surface) where the run has no extremum inside the range (the separation's slope at the end
    /// says so), or where the end is nearer the surface than the extremum by more than the
    /// rounding; else the touching an inner run's is (touchingAt): the extremum (of the nodes
    /// @p among names, or from the end), polished within the run's stretch in the band, [@p inA,
    /// @p inB], which the range's end bounds on its side, where it can be placed, else the centre
    /// of that stretch in space (bandCentre).
    Raw endRun(const std::vector<Node>& nodes, std::size_t from, std::size_t to, std::size_t end,
               double side, Among among, double inA, double inB) const;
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
    /// extremum of the nodes @p among names (extremumOf), polished to the separation's own within
    /// the run's stretch in the band, from @p inA to @p inB, where it can be placed (placeable);
    /// else the centre of that stretch in space (bandCentre: the same point however the curve is
    /// parametrised).
    double touchingAt(const std::vector<Node>& nodes, std::size_t a, std::size_t b, double side,
                      Among among, double inA, double inB) const;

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

}  // namespace hz::geo::intersect::detail
