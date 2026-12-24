#pragma once

// A ball rolled along an edge, touching both its faces: what it leaves there.

#include <array>
#include <functional>
#include <memory>
#include <string>

#include "../exactboolean/Operand.h"
#include "Across.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// A line along an edge, from the plane across it at its start to the one at its end. Where it
/// has no length, on the axis the edge turns about, there is no curve.
struct Line {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0, to = 0.0;  ///< its parameters there, from < to
    math::Vec3 point;             ///< where it is, when it has no curve
};

/// What a ball that rolls along an edge leaves, in the direction of one of its half-edges.
struct Rolled {
    bool convex = false;  ///< the edge sticks out, and the ball is in the material
    double radius = 0.0;
    Line path;  ///< of the ball's centre
    /// What the ball leaves: a cylinder, a torus or a ball, its own normal out of the ball.
    std::shared_ptr<const geo::Surface> surface;
    std::array<Line, 2> touches;  ///< where it touches the left face, and the right one
    /// Why there is none; empty where there is.
    std::string problem;
    /// The largest ball that there is one of, where there is none of this one and one can be told.
    double largest = 0.0;
    /// Whether that is only because the faces are of no kind a closed form is known for.
    bool otherKind = false;
};

/// The ball of @p radius on both faces of the edge of @p along, in the direction of that half-edge.
/// Its path is where the two faces moved by the radius cross: away from the material where the edge
/// is an inner one, into it where it sticks out. Of the places they do so it is the one a ball
/// growing from nothing in the edge comes to.
///
/// Refused where a face is rounder than the ball that would roll in it, where no ball of that size
/// touches both, and where the edge turns about its axis more closely than the ball can follow.
Rolled roll(const topo::HalfEdge& along, double radius, const math::ModelTolerance& tolerance);

/// Whether @p line is on @p face all along, its border included.
bool staysOn(const FaceDomain& face, const Line& line, const math::ModelTolerance& tolerance);

/// The largest radius up to @p radius that @p fits, to a billionth of @p radius; 0 where none does.
/// What fits at one size is taken to fit at every smaller one.
double largestThat(const std::function<bool(double)>& fits, double radius);

}  // namespace hz::model::exact
