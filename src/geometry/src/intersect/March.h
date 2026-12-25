#pragma once

// Internal to the geometry library: a branch where two surfaces cross, followed from a point of it
// on the true surfaces, both ways, to where it ends (exact kernel, stage 4).
//
// A branch runs along n_A x n_B, which does not vanish on it, so its direction at each station is
// known without memory of the last: a step that would jump across the neck between two branches
// finds the direction turned round and is taken shorter. A step is as long as the cubic through
// its two ends (their points, tangents and rates of (u, v), all exact) keeps to both surfaces:
// what bounds the step is the error of the curve the branch becomes.
//
// A valley's spine (Singular.h) is followed in the same way, by its own places: midway between the
// surfaces where their separation is least across the valley, and no farther than they stay within
// the tolerance of one another. Which way it runs is its start's to say.

#include <atomic>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "Fit.h"
#include "Side.h"
#include "Singular.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A place where both surfaces are, on a branch.
struct Station {
    math::Vec3 p;
    math::Vec3 t;       ///< the unit tangent, along n_A x n_B
    Spot a, b;          ///< the place on each surface
    math::Vec2 ra, rb;  ///< the rates of its (u, v) along t
    double sine = 0.0;  ///< the sine of the angle the surfaces cross at (1 on a spine)
    // On a spine:
    double h = 0.0;      ///< the separation, B's height over A
    double slope = 0.0;  ///< its rate along t
    double most = 0.0;   ///< its curvature across the spine, and along it
    double least = 0.0;
};

/// A place branches start from and end at exactly: a singular point, a pole or an apex.
struct Hub {
    /// A branch's direction out of it.
    struct Ray {
        math::Vec3 out;
        math::Vec2 a, b;  ///< the (u, v) on each surface as the hub is reached along the ray
        bool used = false;
        bool outside = false;  ///< a spine's: it leaves a box as soon as it leaves the hub
    };
    math::Vec3 p;
    Spot a, b;
    std::vector<Ray> rays;
    int point = -1;  ///< its index among the result's points; -1 for a pole passed through
    /// How many branches end at it, at the least and at the most, where that is to be so.
    int fewest = 0, most = std::numeric_limits<int>::max();
    double slack = 0.0;  ///< how far a branch that ends at it may pass from it
    Ridge ridge;         ///< a pole's on a spine, whose two rays are the spine's two ways
};

/// A branch, from its start to its end along n_A x n_B.
struct Trace {
    std::vector<Station> stations;
    std::vector<double> at;  ///< the parameter at each station: the length up to it
    int startPoint = -1, endPoint = -1;
    bool closed = false;
    math::BoundingBox bounds;
    Contact contact = Contact::Crossing;
};

/// A valley's spine as far as the surfaces stay within the tolerance of one another.
struct Spine {
    /// In pieces where a seam or a pole parts it.
    std::vector<Trace> pieces;
    bool boxes = false;  ///< it ends at a box's edge
    /// An end where the surfaces leave the tolerance: its last place, and one past it.
    struct Left {
        Station last, past;
    };
    /// Where they part from one another, and where they pass through one another.
    std::vector<Left> parted, crossed;
};

/// The place both surfaces and the plane through @p o square to @p m have in common, by Newton's
/// method from the spots @p a and @p b near it. False where it finds none.
bool meet(const Side& sideA, const Side& sideB, const math::Vec3& o, const math::Vec3& m, Spot& a,
          Spot& b, math::Vec3& p);
/// The place of both surfaces nearest the spots @p a and @p b (in the plane square to their common
/// line there).
bool meetNearest(const Side& sideA, const Side& sideB, Spot& a, Spot& b, math::Vec3& p);

/// The station at the place @p p of the spots @p a and @p b; its sine 0 where the surfaces are
/// tangent.
Station stationAt(const Side& sideA, const Side& sideB, const math::Vec3& p, const Spot& a,
                  const Spot& b);

/// Thrown out of an intersection that Options::cancelled stops.
struct Cancelled {};

/// The branches two surfaces' boxes hold, traced from the places found on them.
class Tracer {
public:
    Tracer(const Side& a, const Side& b, SurfaceIntersection& out,
           const std::atomic<bool>* cancelled = nullptr);

    /// Throws Cancelled once it is to stop.
    void stopIfCancelled() const {
        if (cancelled_ != nullptr && cancelled_->load(std::memory_order_relaxed)) throw Cancelled{};
    }

    /// The spine through the place of the surfaces next to @p r.
    Spine spine(const Ridge& r);
    /// Whether the place is on one of the traces.
    bool on(const std::vector<Trace>& traces, const Ridge& r);
    /// Adds a trace to the result's.
    void add(Trace t) { traces_.push_back(std::move(t)); }

    /// The trace's place at @p at, between two of its stations.
    Station stationAlong(const Trace& t, double at) const;
    /// Where a trace is to end: its parameter there, the point's place and its index.
    struct Cut {
        double at = 0.0;
        math::Vec3 p;
        int point = -1;
    };
    /// The pieces @p cuts leave of @p t. A closed one starts and ends at the first of them.
    std::vector<Trace> cut(Trace t, const std::vector<Cut>& cuts) const;

    const Contacts& contacts() const { return contacts_; }
    /// The smaller box's size.
    double reach() const { return reach_; }

    /// The hubs, to be set before anything is traced.
    std::vector<Hub>& hubs() { return hubs_; }

    /// Traces every ray of the hubs that no branch has come in by.
    void fromHubs();
    /// Traces the branch through the station, unless it is on one traced already.
    void from(const Station& found);
    /// Traces the branch through the place of both surfaces nearest the spots; false where there is
    /// none near.
    bool from(Spot a, Spot b);

    /// The largest coordinate of the two boxes' surfaces.
    double size() const { return size_; }

    const std::vector<Trace>& traces() const { return traces_; }

    /// The traces as branches, added to the result.
    void finish();

private:
    /// A trace's places, and their (u, v) on each surface, at its parameters.
    struct Knots {
        std::vector<Knot<math::Vec3>> p;
        std::vector<Knot<math::Vec2>> a, b;
    };
    static Knots knotsOf(const Trace& t);
    /// The same of its stations from @p first to before @p last only.
    static Knots knotsOf(const Trace& t, std::size_t first, std::size_t last);

    struct Leg {
        Station to;
        double length = 0.0;
    };
    struct End {
        enum class Kind { Box, Seam, Hub, Closed, Crease, Parted, Crossed, Stuck };
        Kind kind = Kind::Stuck;
        int hub = -1;
        int ray = -1;
        Station next;      ///< where the branch goes on, for a seam or a crease
        Station last;      ///< the last place of a spine that leaves the tolerance, @c next past it
        bool onB = false;  ///< which surface's a seam or a box's edge is
        Edge edge;
    };
    /// Something on the way from one station to the next.
    struct Event {
        double f = 2.0;  ///< the fraction of the step where it is; past 1: nothing
        enum class Kind { None, Edge, Closed, Hub } kind = Kind::None;
        bool onB = false;
        Edge edge;
        int hub = -1;
        int ray = -1;
    };
    struct Start {
        Station s;
        int d = 1;
        int hub = -1;  ///< the one it is at: it left that along a seam, or on the seam's other side
    };

    static Station stationOf(const Side& a, const Side& b, const Ridge& r, const math::Vec3& t);
    /// The spine's place in the plane through @p through square to the station's tangent.
    bool spineAt(const Station& near, const math::Vec3& through, Station& out) const;
    /// How far, scaled to the target, the leg's cubic is from the spine at its middle; infinite
    /// where the surfaces are not within the tolerance there.
    double offSpine(const Station& from, const Station& to, int d, double length) const;
    /// Cuts the step from @p from short where the surfaces leave the tolerance.
    bool cutShort(const Station& from, int d, double h, Station& to, double& length) const;
    /// Makes hubs of the poles the spines of the surfaces' valleys pass through.
    void polesOnSpines();
    /// Traces the branch or the spine from the hub at @p s, a place at one of its rays.
    void leave(std::size_t hub, const Station& s, int d);
    /// The station @p s at a seam's edge, at the edge at its other end.
    Station shifted(Station s, const Event& e) const;
    /// Whether the branch leaves a box, or goes on past a seam, right at @p s.
    bool leaves(const Station& s, int d, Event& e) const;
    /// @p s as it is inside the boxes, where it is on the edge of one that a surface is bent at.
    Station withinBoxes(Station s) const;
    /// Whether the boxes hold no more of what leaves the place @p s, where the surfaces are
    /// parallel, than the tolerance: they lie on either side of an edge of both.
    bool betweenEdges(const Station& s) const;
    /// Whether the place @p s is at a corner of a surface: a branch leaves it either way.
    bool atBend(const Station& s, Start& before, Start& after) const;
    /// Goes on past the seams and the creases the traces ended at.
    void onwards();
    /// A place about midway along @p legs, marched from @p start, to tell whether that way has been
    /// traced: not its end, which may be a corner where another ends.
    Station midwayOf(const Station& start, int d, const std::vector<Leg>& legs) const;

    double stray(const Station& from, const Station& to, int d, double length, double f) const;
    /// The parts of a leg halfway from each knot of the surfaces it passes to the next.
    std::vector<double> betweenKnots(const Station& from, const Station& to) const;
    bool step(const Station& from, int d, double h, Station& to, double& length) const;
    double firstStep(const Station& s) const;
    bool landing(const Station& from, int d, std::size_t hub, Station& to, double& length,
                 int& ray) const;
    /// Whether the branch passes the place @p s on the leg from @p from to @p to, and where.
    bool passes(const Station& from, const Station& to, int d, double length, const Station& s,
                double& f) const;
    Event firstEvent(const Station& from, const Station& to, int d, double length,
                     const Station* home) const;
    /// Whether a leg over @p k0 to @p k1, past the edge @p e from the part @p f of it on, is
    /// farther past it than the tolerance somewhere on its way.
    bool farPast(const Side& side, const Knot<math::Vec2>& k0, const Knot<math::Vec2>& k1,
                 const Edge& e, double f) const;
    bool stopAt(const Station& from, const Station& to, int d, double length, const Event& e,
                Station& at) const;
    /// The place at a surface's knot, by its derivatives on the side the parameter grows from
    /// (@p sign -1) or to (1).
    Station besideKnot(const Station& at, const Event& e, double sign) const;
    /// @p at from the side @p sign of the edge it is on, where the surface is bent there.
    Station bentAt(const Station& at, const Event& e, double sign) const;
    /// A step to the first knot, seam or box's edge ahead no farther than about @p h, where a
    /// surface may be bent: from this side of it. False where there is none, or it is not met.
    bool toKnot(const Station& from, int d, double h, Station& to, double& length, Event& e) const;
    /// Follows the branch from @p start, along n_A x n_B (@p d 1) or against it (-1), adding its
    /// legs; @p home, where given, is where a closed one comes round to.
    End march(const Station& start, int d, const Station* home, double slack,
              std::vector<Leg>& legs);
    /// The leg's own place at an edge it meets, or at a fraction of it, by its cubics.
    Station onLeg(const Station& from, const Station& to, int d, double length,
                  const Event& e) const;
    void cutBack(const Station& start, bool onB, const Edge& e, int d,
                 std::vector<Leg>& legs) const;
    bool traced(const Station& s) const { return onAny(traces_, s); }
    using Traces = std::span<const Trace>;
    bool onAny(const Traces& traces, const Station& s) const;
    /// Leaves out the stations of @p t that are one with the one before.
    void thin(Trace& t) const;
    bool keep(Trace t);
    /// Leaves out the branches that are part of another.
    void dropCovered();
    /// Says so where a hub has not the branches it is to have.
    void countAtHubs();
    void trace(const Station& s, bool again = false);
    /// Whether all of a branch between two meetings with one seam is within the tolerance of it.
    bool onlyBeside(const End& end, const End& begin, const std::vector<Leg>& ahead,
                    const std::vector<Leg>& behind) const;
    void onward(const End& e, int d, int hub = -1);

    const Side& a_;
    const Side& b_;
    SurfaceIntersection& out_;
    double tol_;
    double target_;  ///< how far a leg's cubic may stray from the surfaces
    double size_;    ///< the largest coordinate, for rounding
    double reach_;   ///< the smaller box's size, for the first steps
    double least_;   ///< the shortest step
    std::vector<Hub> hubs_;
    std::vector<Trace> traces_;
    std::vector<Start> pending_;
    std::size_t steps_ = 0;
    Contacts contacts_;
    const std::atomic<bool>* cancelled_ = nullptr;
    bool spine_ = false;  ///< a spine is followed, not a branch
    Spine found_;         ///< the ends of the one followed
};

}  // namespace hz::geo::intersect::detail
