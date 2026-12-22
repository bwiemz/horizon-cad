#pragma once

// Internal to the geometry library: a branch where two surfaces cross, followed from a point of it
// on the true surfaces, both ways, to where it ends (exact kernel, stage 4).
//
// A branch runs along n_A x n_B, which does not vanish on it, so its direction at each station is
// known without memory of the last: a step that would jump across the neck between two branches
// finds the direction turned round and is taken shorter. A step is as long as the cubic through
// its two ends (their points, tangents and rates of (u, v), all exact) keeps to both surfaces:
// what bounds the step is the error of the curve the branch becomes.

#include <cstddef>
#include <string>
#include <vector>

#include "Fit.h"
#include "Side.h"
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
    double sine = 0.0;  ///< the sine of the angle the surfaces cross at
};

/// A place branches start from and end at exactly: a singular point, a pole or an apex.
struct Hub {
    /// A branch's direction out of it.
    struct Ray {
        math::Vec3 out;
        math::Vec2 a, b;  ///< the (u, v) on each surface as the hub is reached along the ray
        bool used = false;
    };
    math::Vec3 p;
    Spot a, b;
    std::vector<Ray> rays;
    int point = -1;      ///< its index among the result's points; -1 for a pole passed through
    double slack = 0.0;  ///< how far a branch that ends at it may pass from it
};

/// A branch, from its start to its end along n_A x n_B.
struct Trace {
    std::vector<Station> stations;
    std::vector<double> at;  ///< the parameter at each station: the length up to it
    int startPoint = -1, endPoint = -1;
    bool closed = false;
    math::BoundingBox bounds;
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

/// The branches two surfaces' boxes hold, traced from the places found on them.
class Tracer {
public:
    Tracer(const Side& a, const Side& b, SurfaceIntersection& out);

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
    struct Leg {
        Station to;
        double length = 0.0;
    };
    struct End {
        enum class Kind { Box, Seam, Hub, Closed, Crease, Stuck };
        Kind kind = Kind::Stuck;
        int hub = -1;
        int ray = -1;
        Station next;  ///< where the branch goes on, for a seam or a crease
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
    };

    double stray(const Station& from, const Station& to, int d, double length, double f) const;
    bool step(const Station& from, int d, double h, Station& to, double& length) const;
    double firstStep(const Station& s) const;
    bool landing(const Station& from, int d, std::size_t hub, Station& to, double& length,
                 int& ray) const;
    /// Whether the branch passes the place @p s on the leg from @p from to @p to, and where.
    bool passes(const Station& from, const Station& to, int d, double length, const Station& s,
                double& f) const;
    Event firstEvent(const Station& from, const Station& to, int d, double length,
                     const Station* home) const;
    bool stopAt(const Station& from, const Station& to, int d, double length, const Event& e,
                Station& at) const;
    /// Follows the branch from @p start, along n_A x n_B (@p d 1) or against it (-1), adding its
    /// legs; @p home, where given, is where a closed one comes round to.
    End march(const Station& start, int d, const Station* home, double slack,
              std::vector<Leg>& legs);
    void cutBack(const Station& start, bool onB, const Edge& e, int d,
                 std::vector<Leg>& legs) const;
    bool traced(const Station& s) const;
    void keep(Trace t);
    void trace(const Station& s);
    void onward(const End& e, int d);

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
};

}  // namespace hz::geo::intersect::detail
