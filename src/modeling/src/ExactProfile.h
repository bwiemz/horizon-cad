#pragma once

// A sketch profile's loops as exact curves (stage 3): what the exact extrude builds its faces on.
// Private to the modeling library.

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ProfileValidator.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// A curve from one point to another along it: in the sketch's (x, y) (a pcurve on a plane whose
/// (u, v) are the sketch's), or in 3D.
template <typename Curve>
struct Course {
    std::shared_ptr<const Curve> curve;
    double start = 0.0;  ///< its parameter at the course's start
    double end = 0.0;    ///< and at its end (below the start where it runs backwards)
};

/// One curve of a profile loop, as the loop runs it: from the corner `start` to the corner `end`.
///
/// All but a line have a curve of their own, which the loop follows from the parameter `ownStart`
/// on through `sweep` of it, or back.
struct LoopCurve {
    enum class Kind { Line, Arc, Circle, Ellipse, Spline };
    Kind kind = Kind::Line;
    /// What its face is named after: its entity's source (ProfileValidationResult::edgeSources),
    /// "e<id>", or "e<id>.<k>" for side k of a rectangle or polyline.
    std::string source;
    math::Vec2 start;  ///< the corner it leaves, in the sketch's (x, y)
    math::Vec2 end;    ///< the corner it reaches; a closed curve's is its start
    /// An arc's or a circle's own circle, which it follows counter-clockwise from the angle
    /// `ownStart` by `sweep` radians (2 pi for a circle, whose own start is angle 0: on the
    /// sketch's x axis).
    math::Vec2 center;
    double radius = 0.0;
    /// An ellipse's two half axes from `center`: `major` to where its angle is 0, and `minor`, a
    /// quarter turn counter-clockwise from that, to where it is a quarter turn. It follows the
    /// ellipse, or a part of it, as an arc does its circle.
    math::Vec2 major, minor;
    /// A B-spline itself, clamped, in the sketch's (x, y) with z = 0, its parameter from 0 to 1.
    std::shared_ptr<const geo::NurbsCurve> spline;
    double ownStart = 0.0;
    double sweep = 0.0;
    /// Whether the loop runs its own curve that curve's way, an arc or an ellipse
    /// counter-clockwise; a line runs from `start` to `end` and is always forward.
    bool forward = true;
    /// Whether it is a loop by itself with no corner: a circle, an ellipse all round, or a
    /// B-spline that ends where it starts and goes on there as it came.
    bool isWhole = false;

    bool curved() const { return kind != Kind::Line; }
    /// Whether it goes round a circle: an arc or a circle itself.
    bool isRound() const { return kind == Kind::Arc || kind == Kind::Circle; }

    /// Where its own curve is at the parameter @p t, an angle but for a B-spline, and which way and
    /// how fast it goes there. Not of a line.
    math::Vec2 ownPoint(double t) const;
    math::Vec2 ownRun(double t) const;
    /// The parameter where the loop is after the part @p f of its own curve, from 0 to 1.
    double ownAt(double f) const { return ownStart + sweep * (forward ? f : 1.0 - f); }
    /// The parameters between its ends at which its own curve turns back along @p way, in order.
    /// None of a line.
    std::vector<double> turnsAlong(const math::Vec2& way) const;
    /// Its own start and end, in the sketch's (x, y): on its curve, where the corners the loop
    /// gives it may miss them by as much as the sketch's ends missed each other.
    math::Vec2 ownStartPoint() const;
    math::Vec2 ownEndPoint() const;
    /// Has a whole one start at the parameter @p t of its own curve instead.
    void startAt(double t);

    /// Its course in the sketch's (x, y), from `start` to `end` (@p along) or back: a Line2D, a
    /// Circle2D over its angles, or a Nurbs2D.
    Course<geo::Curve2D> pcurve(bool along) const;
    /// The frame of an arc's or a circle's own circle on @p plane moved by @p offset: centred on
    /// it, x toward its own start, z the plane's normal (so that the angle from x runs its own
    /// way).
    geo::Frame ownFrame(const draft::SketchPlane& plane, const math::Vec3& offset) const;
    /// Its course in 3D on @p plane moved by @p offset, from `start` to `end` (@p along) or back:
    /// a LineCurve between the corners (parameter the length along it), a CircleCurve in
    /// ownFrame() (parameter the angle from its own start, 0 to sweep), or an EllipseCurve or a
    /// NurbsCurve (parameter its own).
    Course<geo::Curve3> curve(const draft::SketchPlane& plane, const math::Vec3& offset,
                              bool along) const;
};

/// @p entity, a curve of a profile as the validator orders them (ProfileValidationResult), as it
/// is drawn, from its own start to its own end. Nullopt, with @p why, where it is no curve that a
/// profile is made of, or one of no size.
std::optional<LoopCurve> curveOf(const draft::DraftEntity& entity, std::string* why);

/// A closed loop of a profile, its material on its left: an outer loop runs counter-clockwise in
/// the sketch's (x, y), a hole clockwise. Curve i runs from corner i to corner i + 1.
struct Loop {
    std::vector<LoopCurve> curves;
    /// Whether it runs against the chain the profile validator made of it, which the names of
    /// its faces count along: then its curve i is the chain's curve n - 1 - i, and its corner i the
    /// chain's corner (n - i) mod n, n the number of curves.
    bool againstChain = false;
};

/// A region of a profile as exact loops: its outer loop and its holes.
struct Region {
    Loop outer;
    std::vector<Loop> holes;
};

/// Twice the area @p curve sweeps about the origin as the loop runs it: x dy - y dx along it.
double twiceSweptArea(const LoopCurve& curve);

/// @p loop run the other way round: its curves in the other order, each from its end to its start
/// (`forward` flipped, but a line's), and `againstChain` flipped.
void reverse(Loop& loop);

/// How far the curves of @p loop that meet at its corner @p j miss it: a curved one's own end may,
/// by as much as the sketch's ends missed each other (a line runs corner to corner).
double cornerGap(const Loop& loop, std::size_t j);

/// @p region's loops as exact curves, each oriented (Loop). The corners are the first curve's
/// start, then where each curve ends as the loop chains them. Nullopt, with @p why, where a curve
/// is none that a profile is made of, a line has no length or an arc no radius, or a loop encloses
/// no area.
std::optional<Region> regionOf(const ProfileRegion& region, std::string* why);

/// The solid that @p build makes, or null, with what it says or throws in @p reason.
std::unique_ptr<topo::Solid> builtOrWhy(
    const std::function<std::unique_ptr<topo::Solid>(std::string& why)>& build,
    std::string* reason);

}  // namespace hz::model::exact
