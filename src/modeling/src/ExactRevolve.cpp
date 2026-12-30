#include "horizon/modeling/ExactRevolve.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ExactProfile.h"
#include "ProfileCurves.h"
#include "SketchSplines.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/MathUtils.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/ProfileValidator.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

using namespace hz::topo;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

/// Rotate @p point around the axis through @p axisPoint along @p axisDir
/// (normalized) by @p angle radians.  Rodrigues' rotation formula.
Vec3 rotateAroundAxis(const Vec3& point, const Vec3& axisPoint, const Vec3& axisDir, double angle) {
    const Vec3 p = point - axisPoint;
    const double cosA = std::cos(angle);
    const double sinA = std::sin(angle);
    return axisPoint + p * cosA + axisDir.cross(p) * sinA +
           axisDir * (axisDir.dot(p) * (1.0 - cosA));
}

/// Tolerance on the profile-lies-in-a-half-plane test, relative to the
/// profile's own size so it means the same thing at any modelling scale.
constexpr double kPlanarityTol = 1e-9;
/// A circle this near touching the axis, in parts of the model's resolution, touches it: what its
/// centre and radius are rounded by.
constexpr double kTouching = 1e-3;

/// Why what @p found holds is not turned by @p angle about @p axisDirection, wherever it lies;
/// nullopt where it may be.
std::optional<std::string> turnRefusal(const ProfileRegions& found, const Vec3& axisDirection,
                                       double angle) {
    if (!(angle > 0.0) || angle > 2.0 * math::kPi + 1e-9) {
        return std::string("the revolve angle must be more than 0 and at most 360 degrees");
    }
    if (axisDirection.length() <= 0.0) return std::string("the revolve axis has no direction");
    if (!found.ok()) return found.errorMessage;
    return std::nullopt;
}

/// The radial vector from the axis through @p axisPoint along the unit @p axisDir to @p p.
Vec3 radialOf(const Vec3& p, const Vec3& axisPoint, const Vec3& axisDir) {
    const Vec3 rel = p - axisPoint;
    return rel - axisDir * rel.dot(axisDir);
}

/// The points of @p loop on @p plane that say where it lies about the axis: each curve's ends and,
/// along a curved one, its middle and its quarter points, then the points where it comes nearest
/// the axis and goes furthest from it.
std::vector<Vec3> keyPoints(const ProfileValidationResult& loop, const draft::SketchPlane& plane,
                            const Vec3& axisPoint, const Vec3& axisDir) {
    struct Round {
        Vec2 center;
        double radius = 0.0;
        double start = 0.0;
        double sweep = 0.0;
    };
    std::vector<Vec2> points;
    std::vector<Round> rounds;
    std::vector<LoopCurve> frees;  // ellipses and splines
    for (const auto& e : loop.orderedEdges) {
        if (const auto* l = dynamic_cast<const draft::DraftLine*>(e.get())) {
            points.push_back(l->start());
            points.push_back(l->end());
        } else if (const auto* a = dynamic_cast<const draft::DraftArc*>(e.get())) {
            points.push_back(a->startPoint());
            points.push_back(a->endPoint());
            rounds.push_back({a->center(), a->radius(), a->startAngle(), a->sweepAngle()});
        } else if (const auto* c = dynamic_cast<const draft::DraftCircle*>(e.get())) {
            rounds.push_back({c->center(), c->radius(), 0.0, math::kTwoPi});
        } else if (auto free = curveOf(*e, nullptr)) {
            for (int k = 0; k <= 4; ++k) points.push_back(free->ownPoint(free->ownAt(0.25 * k)));
            frees.push_back(std::move(*free));
        }
    }
    const auto on = [](const Round& r, double angle) {
        return Vec2(r.center.x + r.radius * std::cos(angle),
                    r.center.y + r.radius * std::sin(angle));
    };
    // Whether @p angle is within @p r's sweep, a whole turn round.
    const auto within = [](const Round& r, double angle) {
        const double d =
            std::fmod(std::fmod(angle - r.start, math::kTwoPi) + math::kTwoPi, math::kTwoPi);
        return d <= r.sweep;
    };
    for (const Round& r : rounds) {
        points.push_back(on(r, r.start + r.sweep / 2.0));
        for (int k = 0; k < 4; ++k) {
            const double q = math::kHalfPi * static_cast<double>(k);
            if (within(r, q)) points.push_back(on(r, q));
        }
    }
    std::vector<Vec3> out;
    out.reserve(points.size() + 2 * rounds.size());
    Vec3 widest;
    for (const Vec2& q : points) {
        out.push_back(plane.localToWorld(q));
        const Vec3 radial = radialOf(out.back(), axisPoint, axisDir);
        if (radial.length() > widest.length()) widest = radial;
    }
    // Along the side the profile lies to, in the sketch: an arc is furthest from the axis and
    // nearest it there and opposite.
    const double sx = widest.dot(plane.xAxis());
    const double sy = widest.dot(plane.yAxis());
    if (std::hypot(sx, sy) > 0.0) {
        const double side = std::atan2(sy, sx);
        for (const Round& r : rounds) {
            for (const double a : {side, side + math::kPi}) {
                if (within(r, a)) out.push_back(plane.localToWorld(on(r, a)));
            }
        }
        for (const LoopCurve& free : frees) {
            for (const double t : free.turnsAlong({sx, sy})) {
                out.push_back(plane.localToWorld(free.ownPoint(t)));
            }
        }
    }
    return out;
}

/// The side of the axis @p points lie to: the unit radial vector of the one furthest from the axis,
/// @p reach that distance.
Vec3 sideOf(const std::vector<Vec3>& points, const Vec3& axisPoint, const Vec3& axisDir,
            double& reach) {
    reach = 0.0;
    Vec3 widest;
    for (const Vec3& p : points) {
        const Vec3 radial = radialOf(p, axisPoint, axisDir);
        if (radial.length() > reach) {
            reach = radial.length();
            widest = radial;
        }
    }
    return reach > 0.0 ? widest / reach : Vec3();
}

/// Why the loop whose points are @p points is not in a half-plane bounded by the axis; nullopt
/// where it is.
std::optional<std::string> halfPlaneRefusal(const std::vector<Vec3>& points, const Vec3& axisPoint,
                                            const Vec3& axisDir) {
    double reach = 0.0;
    const Vec3 refDir = sideOf(points, axisPoint, axisDir, reach);
    if (reach <= 0.0) return std::string("the whole profile lies on the axis");
    const double tol = kPlanarityTol * reach;
    for (const Vec3& p : points) {
        const Vec3 radial = radialOf(p, axisPoint, axisDir);
        const double r = radial.dot(refDir);
        if (r < -tol || (radial - refDir * r).length() > tol) {
            return std::string(
                "the profile must lie on one side of the axis, in a plane the axis passes "
                "through");
        }
    }
    return std::nullopt;
}

/// Why @p found does not lie to one side of the axis loop by loop, a hole's after
/// "a hole in the profile: "; nullopt where it does.
std::optional<std::string> placementRefusal(const ProfileRegions& found,
                                            const draft::SketchPlane& plane, const Vec3& axisPoint,
                                            const Vec3& axisDir) {
    for (const ProfileRegion& region : found.regions) {
        if (auto why = halfPlaneRefusal(keyPoints(region.outer, plane, axisPoint, axisDir),
                                        axisPoint, axisDir)) {
            return why;
        }
        for (const auto& hole : region.holes) {
            if (auto why = halfPlaneRefusal(keyPoints(hole, plane, axisPoint, axisDir), axisPoint,
                                            axisDir)) {
                return "a hole in the profile: " + *why;
            }
        }
    }
    return std::nullopt;
}

/// What a curve of the profile sweeps, turned about the axis.
enum class Sweeps {
    Nothing,   ///< a line on the axis
    Plane,     ///< a line square to the axis: a disc, a ring or a sector of one
    Cylinder,  ///< a line along the axis
    Cone,      ///< any other line, to the apex where it meets the axis
    Sphere,    ///< an arc centred on the axis
    Torus,     ///< any other arc: a torus, or its part on this side of the axis
    /// An ellipse, a B-spline, or an arc that ends on the axis beside its circle's pole: a NURBS
    /// surface.
    Revolution,
};

/// A point of the half-plane the profile turns in: its distance from the axis and its height
/// along it.
struct RH {
    double r = 0.0;
    double h = 0.0;
};

/// Builds the exact revolve of a profile's regions by an angle about an axis in the profile's
/// plane: a shell for each region, and, through a whole turn, one for each hole (a cavity).
///
/// The profile lies in the half-plane at u = 0 spanned by refDir and the axis, where (r, h) are a
/// point's distance from the axis and height along it. Its loops run with their material on
/// their left in (r, h) (an outer loop counter-clockwise, a hole clockwise), so that a curve
/// from corner i to corner i + 1 has the solid to the left as it runs, and its face's outward
/// normal is its direction turned a quarter clockwise in (r, h). Each face lies on a surface
/// turned about the axis, u its angle (theta) round it, with the turn (sigma = +1) or against it
/// (-1, a cone whose frame's z points down the axis to its wider end: u = 2 pi - theta), and v
/// along the curve; it is reversed where v runs against the loop as u runs with the turn, or
/// with it as u runs against. Its outer loop, counter-clockwise in (theta, along the loop):
/// along the rim its first corner traces (u from theta 0 to the angle), along the curve turned
/// by the angle, back along the rim its second corner traces, and back along the curve at theta
/// 0. A corner on the axis traces no rim: the loop goes along the pole or the apex by a jump in
/// (u, v). Through a whole turn the curve at 0 and at the angle is one edge, the seam, and a
/// flat face is a disc or a ring (its wider rim its outer loop); through part of one, each is an
/// edge of a cap, and a line on the axis is the edge where the caps meet.
class ExactRevolution {
public:
    ExactRevolution(topo::Solid& solid, const draft::SketchPlane& plane, const Vec3& axisPoint,
                    const Vec3& axis, const Vec3& refDir, double angle, double flatTol,
                    double axisTol)
        : solid_(solid),
          plane_(plane),
          rotated_(plane),
          axisPoint_(axisPoint),
          axis_(axis),
          refDir_(refDir),
          yRot_(axis.cross(refDir)),
          whole_(std::abs(angle - math::kTwoPi) <= 1e-9),
          angle_(whole_ ? math::kTwoPi : angle),
          flatTol_(flatTol),
          axisTol_(axisTol) {
        const double xr = plane.xAxis().dot(refDir);
        const double xa = plane.xAxis().dot(axis);
        const double yr = plane.yAxis().dot(refDir);
        const double ya = plane.yAxis().dot(axis);
        mirrored_ = xr * ya - yr * xa < 0.0;
        if (!whole_) {
            rotated_ = draft::SketchPlane(turned(plane.origin()), turnedDirection(plane.normal()),
                                          turnedDirection(plane.xAxis()));
        }
    }

    /// Whether the sketch's (x, y) run the other way round to (r, h): then each loop is turned
    /// round to run with its material on its left in (r, h).
    bool mirrored() const { return mirrored_; }

    /// Adds @p region, its loops running as the class says: a shell of it (through a whole turn,
    /// a shell for it and one for each hole), its outer loop's faces named for @p source, each
    /// hole's for the source @p holeSources gives it. False, with @p why, where a curve has no
    /// exact sweep here.
    bool addRegion(const Region& region, const std::string& source,
                   const std::vector<std::string>& holeSources, std::string& why) {
        topo::Shell* shell = newShell();
        Face* start = nullptr;
        Face* end = nullptr;
        if (!whole_) {
            // The caps face away from the turn: the start's outward normal is -yRot (the way u
            // leaves theta 0 by, reversed), the end's yRot turned by the angle. Each is a plane in
            // its sketch's own frame, so its (u, v) are the sketch's (x, y), reversed where the
            // sketch's normal points the other way.
            const bool startReversed = plane_.normal().dot(yRot_) > 0.0;
            start = face(shell, source, "cap_start", std::make_shared<geo::Plane>(frameOf(plane_)),
                         startReversed);
            end = face(shell, source, "cap_end", std::make_shared<geo::Plane>(frameOf(rotated_)),
                       !startReversed);
        }
        if (!addLoop(region.outer, source, shell, start, end, true, why)) return false;
        for (size_t k = 0; k < region.holes.size(); ++k) {
            topo::Shell* holeShell = whole_ ? newShell() : shell;
            if (!addLoop(region.holes[k], holeSources[k], holeShell, start, end, false, why)) {
                return false;
            }
        }
        return true;
    }

    /// Where the profile's curves miss the corners they meet at by more than the model's
    /// resolution (a sketch's ends join within the profile's tolerance), the corner's vertices
    /// and the rim it traces are given that gap as their tolerance (topo::ToleranceGrowth: as far
    /// as a thousandth of the solid's size). False, with @p why, past that.
    bool coverGaps(std::string& why) {
        if (gaps_.empty()) return true;
        const topo::ToleranceGrowth growth(topo::exactExtent(solid_));
        for (const Gap& g : gaps_) {
            bool covered = true;
            for (Vertex* v : {g.start, g.end}) {
                if (v != nullptr) covered = covered && growth.grow(v->tolerance, g.gap);
            }
            for (Edge* e : g.edges) {
                if (e != nullptr) covered = covered && growth.grow(e->tolerance, g.gap);
            }
            if (!covered) {
                std::ostringstream out;
                out.imbue(std::locale::classic());
                out << "the profile's curves miss each other at (" << std::setprecision(6)
                    << g.where.x << ", " << g.where.y << ") by " << g.gap
                    << ", more than its exact form can take at its size";
                why = out.str();
                return false;
            }
        }
        return true;
    }

private:
    /// A corner where a curve's own end misses its vertices, or the axis that it is on.
    struct Gap {
        Vertex* start = nullptr;   ///< at theta 0
        Vertex* end = nullptr;     ///< at the angle, or its other one (null where there is none)
        std::vector<Edge*> edges;  ///< its rim, or on the axis what comes to it
        double gap = 0.0;
        Vec2 where;
    };

    /// The face a curve sweeps, and how its (u, v) run.
    struct Band {
        Sweeps kind = Sweeps::Nothing;
        std::shared_ptr<const geo::Surface> surface;
        bool reversed = false;
        int sigma = 1;    ///< u runs with the turn (+1) or against it (-1)
        double v0 = 0.0;  ///< v at the curve's first corner, as the loop runs it
        double v1 = 0.0;  ///< and at its second
        bool up = false;  ///< a plane's: its outward normal points up the axis
        double h = 0.0;   ///< a plane's height
        Face* face = nullptr;

        /// Whether it has a seam through a whole turn: any curved face.
        bool seamed() const { return kind != Sweeps::Nothing && kind != Sweeps::Plane; }
    };

    static geo::Frame frameOf(const draft::SketchPlane& plane) {
        geo::Frame f;
        f.origin = plane.origin();
        f.x = plane.xAxis();
        f.y = plane.yAxis();
        f.z = plane.normal();
        return f;
    }

    Vec3 turned(const Vec3& p) const { return rotateAroundAxis(p, axisPoint_, axis_, angle_); }

    Vec3 turnedDirection(const Vec3& d) const {
        return rotateAroundAxis(axisPoint_ + d, axisPoint_, axis_, angle_) - axisPoint_;
    }

    RH rh(const Vec2& q) const {
        const Vec3 rel = plane_.localToWorld(q) - axisPoint_;
        return {rel.dot(refDir_), rel.dot(axis_)};
    }

    /// The angle in (r, h) of the direction at angle @p alpha in the sketch's (x, y).
    double phiOf(double alpha) const {
        const Vec3 d = plane_.xAxis() * std::cos(alpha) + plane_.yAxis() * std::sin(alpha);
        return std::atan2(d.dot(axis_), d.dot(refDir_));
    }

    /// u at angle @p theta round the axis on a face whose u runs @p sigma.
    static double uAt(double theta, int sigma) { return sigma > 0 ? theta : math::kTwoPi - theta; }

    /// The frame of the circles about the axis at height @p h: x along refDir, z up the axis.
    geo::Frame rimFrame(double h) const {
        geo::Frame f;
        f.origin = axisPoint_ + axis_ * h;
        f.x = refDir_;
        f.y = yRot_;
        f.z = axis_;
        return f;
    }

    topo::Shell* newShell() {
        topo::Shell* shell = solid_.allocShell();
        shell->solid = &solid_;
        return shell;
    }

    Vertex* vertex(const Vec3& p) {
        Vertex* v = solid_.allocVertex();
        v->point = p;
        return v;
    }

    Face* face(topo::Shell* shell, const std::string& source, const std::string& role,
               std::shared_ptr<const geo::Surface> surface, bool reversed) {
        Face* f = solid_.allocFace();
        f->topoId = TopologyID::make(source, role);
        f->exactSurface = std::move(surface);
        f->reversed = reversed;
        f->shell = shell;
        shell->faces.push_back(f);
        return f;
    }

    HalfEdge* halfEdge(Vertex* origin) {
        HalfEdge* he = solid_.allocHalfEdge();
        he->origin = origin;
        if (origin->halfEdge == nullptr) origin->halfEdge = he;
        return he;
    }

    /// Closes @p hes into a loop of @p f: its outer loop, or one more inner loop.
    void close(Face* f, const std::vector<HalfEdge*>& hes, bool outer) {
        topo::Wire* w = solid_.allocWire();
        w->halfEdge = hes.front();
        for (size_t i = 0; i < hes.size(); ++i) {
            HalfEdge* he = hes[i];
            he->face = f;
            he->next = hes[(i + 1) % hes.size()];
            he->next->prev = he;
        }
        if (outer) {
            f->outerLoop = w;
        } else {
            f->innerLoops.push_back(w);
        }
    }

    /// Joins @p a and @p b as the two sides of an edge along @p course, which runs from a's
    /// origin to b's.
    Edge* edge(HalfEdge* a, HalfEdge* b, const Course<geo::Curve3>& course) {
        Edge* e = solid_.allocEdge();
        e->halfEdge = a;
        a->twin = b;
        b->twin = a;
        a->edge = b->edge = e;
        e->exactCurve = course.curve;
        e->curveStart = course.start;
        e->curveEnd = course.end;
        return e;
    }

    static void setPcurve(HalfEdge* he, std::shared_ptr<const geo::Curve2D> curve, double start,
                          double end) {
        he->pcurve = std::move(curve);
        he->pcurveStart = start;
        he->pcurveEnd = end;
    }

    static void setLinePcurve(HalfEdge* he, const Vec2& from, const Vec2& to) {
        setPcurve(he, std::make_shared<geo::Line2D>(from, to), 0.0, 1.0);
    }

    /// The angles in (r, h) @p c runs between, round its centre, as the loop runs it.
    std::pair<double, double> runOf(const LoopCurve& c) const {
        const double turn = (c.forward ? 1.0 : -1.0) * (mirrored_ ? -1.0 : 1.0);
        const double from = phiOf(c.forward ? c.ownStart : c.ownStart + c.sweep);
        return {from, from + turn * c.sweep};
    }

    /// Where @p c, an ellipse or a B-spline, comes to the axis between its ends.
    std::optional<double> touchOf(const LoopCurve& c) const {
        const Vec2 out(refDir_.dot(plane_.xAxis()), refDir_.dot(plane_.yAxis()));
        for (const double t : c.turnsAlong(out)) {
            const Vec2 at = c.ownPoint(t);
            if (rh(at).r <= axisTol_ && at.distanceTo(c.start) > axisTol_ &&
                at.distanceTo(c.end) > axisTol_) {
                return t;
            }
        }
        return std::nullopt;
    }

    /// @p loop with a whole curve that touches the axis started there: it sweeps one face, from
    /// cusp to cusp. Nullopt, with @p why, for an arc that comes to the axis between its ends: one
    /// that touches it was parted there (partedAtTheAxis), unless an end of it is on the axis too,
    /// with no more than the model's resolution between the two and it.
    std::optional<Loop> startedAtTheAxis(const Loop& loop, std::string& why) const {
        Loop out = loop;
        for (LoopCurve& c : out.curves) {
            if (!c.curved()) continue;
            if (!c.isRound()) {
                auto touch = touchOf(c);
                if (touch && c.isWhole) {
                    c.startAt(*touch);
                    touch = touchOf(c);
                }
                if (touch) {
                    why = "a curve of the profile reaches the axis between its ends, at " +
                          describePoint(c.ownPoint(*touch));
                    return std::nullopt;
                }
                continue;
            }
            const RH centre = rh(c.center);
            if (centre.r - c.radius > axisTol_ || std::abs(centre.r) <= axisTol_) continue;
            // Where it comes nearest the axis (phi = pi), if between its ends.
            const auto [phi0, phi1] = runOf(c);
            const double lo = std::min(phi0, phi1);
            const double hi = std::max(phi0, phi1);
            const double nearest =
                math::kPi + math::kTwoPi * std::ceil((lo - math::kPi) / math::kTwoPi);
            if (std::min(nearest - lo, hi - nearest) * c.radius <= axisTol_) continue;
            if (c.kind == LoopCurve::Kind::Circle) {
                c.ownStart += std::abs(nearest - (c.forward ? phi0 : phi1));
                c.start = c.end = c.ownStartPoint();
                continue;
            }
            std::ostringstream reason;
            reason.imbue(std::locale::classic());
            reason << "an arc of the profile about (" << std::setprecision(6) << c.center.x << ", "
                   << c.center.y << ") reaches the axis beside its end on it";
            why = reason.str();
            return std::nullopt;
        }
        return out;
    }

    /// What @p c sweeps as the B-spline that it is.
    void turnProfile(const LoopCurve& c, bool aOn, bool bOn, Band& out) const {
        out.kind = Sweeps::Revolution;
        const auto run = c.curve(plane_, Vec3{}, true);
        const auto profile = ontoAxis(
            *run.curve->toNurbs(std::min(run.start, run.end), std::max(run.start, run.end)),
            c.forward ? aOn : bOn, c.forward ? bOn : aOn);
        auto surface = std::make_shared<geo::NurbsSurface>(
            geo::NurbsSurface::makeRevolution(profile, axisPoint_, axis_, angle_));
        out.v0 = c.forward ? surface->vMin() : surface->vMax();
        out.v1 = c.forward ? surface->vMax() : surface->vMin();
        out.reversed = out.v1 < out.v0;
        out.surface = std::move(surface);
    }

    /// What @p c, from corner @p a to corner @p b (on the axis where @p aOn, @p bOn say), sweeps:
    /// a curve that comes to the axis at its ends only, if at all.
    void band(const LoopCurve& c, const RH& a, const RH& b, bool aOn, bool bOn, Band& out) const {
        if (!c.curved()) {
            if (aOn && bOn) {
                out.kind = Sweeps::Nothing;
                return;
            }
            if (std::abs(b.h - a.h) <= flatTol_) {
                // Square to the axis: a plane facing down where the line runs out from the axis.
                out.kind = Sweeps::Plane;
                out.up = b.r < a.r;
                out.h = a.h;
                out.surface = std::make_shared<geo::Plane>(geo::Frame::fromAxis(
                    axisPoint_ + axis_ * a.h, out.up ? axis_ : axis_ * -1.0, refDir_));
                return;
            }
            if (std::abs(b.r - a.r) <= flatTol_) {
                out.kind = Sweeps::Cylinder;
                out.surface = std::make_shared<geo::Cylinder>(
                    geo::Frame::fromAxis(axisPoint_, axis_, refDir_), a.r);
                out.v0 = a.h;
                out.v1 = b.h;
                out.reversed = out.v1 < out.v0;
                return;
            }
            // A cone from its narrower end (an apex where that is on the axis), its frame's z
            // toward its wider end, so that its half-angle is positive.
            const bool aNarrow = a.r < b.r;
            const RH& n = aNarrow ? a : b;
            const RH& w = aNarrow ? b : a;
            const double rn = (aNarrow ? aOn : bOn) ? 0.0 : n.r;
            const double s = w.h > n.h ? 1.0 : -1.0;
            out.kind = Sweeps::Cone;
            out.sigma = w.h > n.h ? 1 : -1;
            out.surface = std::make_shared<geo::Cone>(
                geo::Frame::fromAxis(axisPoint_ + axis_ * n.h, axis_ * s, refDir_), rn,
                std::atan2(w.r - rn, std::abs(w.h - n.h)));
            out.v0 = (a.h - n.h) * s;
            out.v1 = (b.h - n.h) * s;
            out.reversed = (out.v1 - out.v0) * s < 0.0;
            return;
        }
        if (!c.isRound()) {
            turnProfile(c, aOn, bOn, out);
            return;
        }
        const RH centre = rh(c.center);
        const double rho = c.radius;
        const auto [phi0, phi1] = runOf(c);
        const geo::Frame frame =
            geo::Frame::fromAxis(axisPoint_ + axis_ * centre.h, axis_, refDir_);
        if (std::abs(centre.r) <= axisTol_) {
            out.kind = Sweeps::Sphere;
            out.surface = std::make_shared<geo::Sphere>(frame, rho);
        } else if (const auto torus = torusOf(frame, centre, rho, a, b, aOn, bOn)) {
            out.kind = Sweeps::Torus;
            out.surface = torus;
            if (torus->reachesAxis()) {
                // It runs from pole to pole, and an arc that ends on the axis ends at one.
                const double turns = std::round(0.5 * (phi0 + phi1) / math::kTwoPi);
                out.v0 = phi0 - turns * math::kTwoPi;
                out.v1 = phi1 - turns * math::kTwoPi;
                if (aOn) out.v0 = std::copysign(torus->poleAngle(), out.v0);
                if (bOn) out.v1 = std::copysign(torus->poleAngle(), out.v1);
                out.reversed = out.v1 < out.v0;
                return;
            }
        } else {
            // An arc that comes to the axis along it, near enough: where it ends on it is not
            // where its circle does.
            turnProfile(c, aOn, bOn, out);
            return;
        }
        out.v0 = phi0;
        out.v1 = phi1;
        out.reversed = out.v1 < out.v0;
        return;
    }

    /// The torus an arc about @p centre of radius @p rho sweeps, from @p a to @p b (on the axis
    /// where @p aOn, @p bOn say): the part of its tube on the arc's side of the axis, where that
    /// reaches it. Null where the arc ends on the axis elsewhere than its circle meets it. A circle
    /// that touches the axis meets it at one place, and one within the model's resolution of it
    /// may meet it a good way from there.
    std::shared_ptr<const geo::Torus> torusOf(const geo::Frame& frame, const RH& centre, double rho,
                                              const RH& a, const RH& b, bool aOn, bool bOn) const {
        double major = centre.r;
        // It touches the axis, to rounding.
        if ((aOn || bOn) && std::abs(major - rho) <= kTouching * axisTol_) major = rho;
        auto torus = std::make_shared<const geo::Torus>(frame, major, rho);
        const auto endsAtAPole = [&](const RH& end) {
            if (!torus->reachesAxis()) return false;
            const double pole = std::sqrt(std::max(0.0, (rho - major) * (rho + major)));
            return std::abs(std::abs(end.h - centre.h) - pole) <= axisTol_;
        };
        if ((aOn && !endsAtAPole(a)) || (bOn && !endsAtAPole(b))) return nullptr;
        return torus;
    }

    /// The place on the axis nearest @p p.
    Vec3 onTheAxis(const Vec3& p) const { return axisPoint_ + axis_ * (p - axisPoint_).dot(axis_); }

    /// @p profile with its first end on the axis itself where @p first says that it is on it, and
    /// its last where @p last does: what it sweeps then comes to a point there, and not to a rim
    /// that is as wide as the end is off.
    geo::NurbsCurve ontoAxis(const geo::NurbsCurve& profile, bool first, bool last) const {
        std::vector<Vec3> points = profile.controlPoints();
        if (first) points.front() = onTheAxis(points.front());
        if (last) points.back() = onTheAxis(points.back());
        return {std::move(points), profile.weights(), profile.knots(), profile.degree()};
    }

    /// Point (u, v) of a plane's own coordinates at radius @p r and angle @p theta round the axis.
    static double circleAt(double theta, bool up) { return up ? theta : math::kTwoPi - theta; }

    /// The shell of each of the faces of a loop, @p shell the first of them. Through a whole turn
    /// what a loop sweeps between two places on the axis closes by itself, and is a shell of its
    /// own: of one that comes to the axis twice, the outside, and the void between the two.
    std::vector<topo::Shell*> shellsOf(const std::vector<Band>& bands,
                                       const std::vector<RH>& corner,
                                       const std::vector<bool>& onAxis, topo::Shell* shell) {
        const size_t m = bands.size();
        std::vector<topo::Shell*> shells(m, shell);
        if (!whole_) return shells;
        // The outside of an outer loop leaves the axis at its lowest place on it.
        size_t first = m;
        for (size_t j = 0; j < m; ++j) {
            if (onAxis[j] && (first == m || corner[j].h < corner[first].h)) first = j;
        }
        if (first == m) return shells;
        topo::Shell* now = shell;
        bool isUsed = false;
        for (size_t k = 0; k < m; ++k) {
            const size_t i = (first + k) % m;
            if (onAxis[i] && isUsed) now = nullptr;
            if (bands[i].kind == Sweeps::Nothing) continue;
            if (now == nullptr) now = newShell();
            shells[i] = now;
            isUsed = true;
        }
        return shells;
    }

    bool addLoop(const Loop& given, const std::string& source, topo::Shell* shell, Face* capStart,
                 Face* capEnd, bool outer, std::string& why) {
        const auto started = startedAtTheAxis(given, why);
        if (!started) return false;
        const Loop& loop = *started;
        const size_t m = loop.curves.size();
        std::vector<RH> corner(m);
        std::vector<bool> onAxis(m);
        std::vector<Vec3> at0(m);
        for (size_t j = 0; j < m; ++j) {
            corner[j] = rh(loop.curves[j].start);
            onAxis[j] = corner[j].r <= axisTol_;
            at0[j] = plane_.localToWorld(loop.curves[j].start);
            if (onAxis[j]) at0[j] = onTheAxis(at0[j]);
        }
        std::vector<Band> bands(m);
        for (size_t i = 0; i < m; ++i) {
            const size_t j = (i + 1) % m;
            band(loop.curves[i], corner[i], corner[j], onAxis[i], onAxis[j], bands[i]);
        }
        // A corner's vertex at theta 0 and at the angle: through a whole turn one, and none on
        // the axis where no seam ends. Where the seams on both sides of a corner end on the axis
        // the solid touches itself there, and each side has a vertex of its own.
        std::vector<Vertex*> v0(m, nullptr);
        std::vector<Vertex*> vA(m, nullptr);
        std::vector<Vertex*> before(m, nullptr);  // the curve's that comes to it, at theta 0
        for (size_t j = 0; j < m; ++j) {
            const bool endsBefore = bands[(j + m - 1) % m].seamed();
            const bool endsAfter = bands[j].seamed();
            if (whole_ && onAxis[j] && !endsBefore && !endsAfter) continue;
            v0[j] = vertex(at0[j]);
            vA[j] = whole_ || onAxis[j] ? v0[j] : vertex(turned(at0[j]));
            before[j] = whole_ && onAxis[j] && endsBefore && endsAfter ? vertex(at0[j]) : v0[j];
        }
        const std::vector<topo::Shell*> shells = shellsOf(bands, corner, onAxis, shell);
        for (size_t i = 0; i < m; ++i) {
            if (bands[i].kind == Sweeps::Nothing) continue;
            bands[i].face = face(shells[i], source, "revolved:" + loop.curves[i].source,
                                 bands[i].surface, bands[i].reversed);
        }

        std::vector<HalfEdge*> rimOut(m, nullptr);   // along a corner's rim, with the turn
        std::vector<HalfEdge*> rimBack(m, nullptr);  // and back
        std::vector<HalfEdge*> along(m, nullptr);    // along a curve turned by the angle
        std::vector<HalfEdge*> back(m, nullptr);     // back along it at theta 0
        std::vector<HalfEdge*> capStartHes(m, nullptr);
        std::vector<HalfEdge*> capEndHes(m, nullptr);
        for (size_t i = 0; i < m; ++i) {
            const LoopCurve& c = loop.curves[i];
            const Band& b = bands[i];
            const size_t j0 = i;
            const size_t j1 = (i + 1) % m;
            if (!whole_) {
                capStartHes[i] = halfEdge(v0[j0]);
                capEndHes[i] = halfEdge(vA[j1]);
                const auto forth = c.pcurve(true);
                const auto backward = c.pcurve(false);
                setPcurve(capStartHes[i], forth.curve, forth.start, forth.end);
                setPcurve(capEndHes[i], backward.curve, backward.start, backward.end);
            }
            if (b.kind == Sweeps::Nothing) continue;
            if (!onAxis[j0]) rimOut[j0] = halfEdge(v0[j0]);
            if (!onAxis[j1]) rimBack[j1] = halfEdge(vA[j1]);
            if (b.kind == Sweeps::Plane) {
                // In the plane's own (u, v): a rim is a circle about its origin, its angle theta
                // where the plane faces up the axis and 2 pi - theta where it faces down.
                const double t0 = circleAt(0.0, b.up);
                const double tA = circleAt(angle_, b.up);
                if (rimOut[j0] != nullptr) {
                    setPcurve(rimOut[j0],
                              std::make_shared<geo::Circle2D>(Vec2{0.0, 0.0}, corner[j0].r), t0,
                              tA);
                }
                if (rimBack[j1] != nullptr) {
                    setPcurve(rimBack[j1],
                              std::make_shared<geo::Circle2D>(Vec2{0.0, 0.0}, corner[j1].r), tA,
                              t0);
                }
                if (whole_) {
                    // A disc or a ring: the wider rim its outer loop, the other its hole.
                    HalfEdge* wide = corner[j0].r > corner[j1].r ? rimOut[j0] : rimBack[j1];
                    HalfEdge* narrow = wide == rimOut[j0] ? rimBack[j1] : rimOut[j0];
                    close(b.face, {wide}, true);
                    if (narrow != nullptr) close(b.face, {narrow}, false);
                    continue;
                }
            }
            along[i] = halfEdge(vA[j0]);
            back[i] = halfEdge(before[j1]);
            std::vector<HalfEdge*> hes;
            if (rimOut[j0] != nullptr) hes.push_back(rimOut[j0]);
            hes.push_back(along[i]);
            if (rimBack[j1] != nullptr) hes.push_back(rimBack[j1]);
            hes.push_back(back[i]);
            close(b.face, hes, true);
            if (b.kind == Sweeps::Plane) {
                const auto& plane = static_cast<const geo::Plane&>(*b.surface);
                setLinePcurve(along[i], plane.invert(vA[j0]->point), plane.invert(vA[j1]->point));
                setLinePcurve(back[i], plane.invert(v0[j1]->point), plane.invert(v0[j0]->point));
                continue;
            }
            const double u0 = uAt(0.0, b.sigma);
            const double uA = uAt(angle_, b.sigma);
            if (rimOut[j0] != nullptr) setLinePcurve(rimOut[j0], {u0, b.v0}, {uA, b.v0});
            setLinePcurve(along[i], {uA, b.v0}, {uA, b.v1});
            if (rimBack[j1] != nullptr) setLinePcurve(rimBack[j1], {uA, b.v1}, {u0, b.v1});
            setLinePcurve(back[i], {u0, b.v1}, {u0, b.v0});
        }
        if (!whole_) {
            std::vector<HalfEdge*> reversed(capEndHes.rbegin(), capEndHes.rend());
            close(capStart, capStartHes, outer);
            close(capEnd, reversed, outer);
        }

        // Edges: each corner's rim, and each curve at theta 0 and at the angle (one edge, the
        // seam, through a whole turn; the caps' edges through part of one).
        std::vector<Edge*> rims(m, nullptr);
        for (size_t j = 0; j < m; ++j) {
            if (onAxis[j]) continue;
            rims[j] = edge(rimOut[j], rimBack[j],
                           {std::make_shared<geo::CircleCurve>(rimFrame(corner[j].h), corner[j].r),
                            0.0, angle_});
        }
        std::vector<std::vector<Edge*>> sides(m);  // each curve's, at theta 0 and at the angle
        for (size_t i = 0; i < m; ++i) {
            const LoopCurve& c = loop.curves[i];
            const Band& b = bands[i];
            if (whole_) {
                if (b.seamed()) sides[i] = {edge(along[i], back[i], c.curve(plane_, Vec3{}, true))};
                continue;
            }
            if (b.kind == Sweeps::Nothing) {
                edge(capStartHes[i], capEndHes[i], c.curve(plane_, Vec3{}, true));
                continue;
            }
            sides[i] = {edge(capStartHes[i], back[i], c.curve(plane_, Vec3{}, true)),
                        edge(along[i], capEndHes[i], c.curve(rotated_, Vec3{}, true))};
        }
        for (size_t j = 0; j < m; ++j) {
            Gap gap{v0[j],
                    vA[j] == v0[j] ? nullptr : vA[j],
                    {rims[j]},
                    cornerGap(loop, j),
                    loop.curves[j].start};
            if (onAxis[j]) {
                if (before[j] != v0[j]) gap.end = before[j];
                // What comes to it ends on the axis, and its curve beside that.
                gap.gap = std::max(gap.gap, corner[j].r);
                gap.edges = sides[j];
                const std::vector<Edge*>& others = sides[(j + m - 1) % m];
                gap.edges.insert(gap.edges.end(), others.begin(), others.end());
            }
            if (gap.gap > 0.0) gaps_.push_back(std::move(gap));
        }
        return true;
    }

    topo::Solid& solid_;
    const draft::SketchPlane& plane_;
    draft::SketchPlane rotated_;  ///< the sketch's plane turned by the angle
    Vec3 axisPoint_;
    Vec3 axis_;
    Vec3 refDir_;  ///< from the axis toward the profile, at theta 0
    Vec3 yRot_;    ///< the way a point at theta 0 turns: axis x refDir
    bool whole_;
    double angle_;
    double flatTol_;  ///< a line within it of square to or along the axis is
    double axisTol_;  ///< the model's resolution: a corner within it of the axis is on it
    bool mirrored_ = false;
    std::vector<Gap> gaps_;
};

/// Where a profile's regions lie about the axis.
struct Sides {
    std::vector<Vec3> points;        ///< of all their loops (keyPoints)
    Vec3 refDir;                     ///< from the axis toward the furthest of them
    double reach = 0.0;              ///< how far that one is
    std::vector<size_t> regions[2];  ///< those on that side of the axis, and those on the other
};

/// Where the regions of @p found lie: each to one side, with its holes (placementRefusal()).
/// @p axisDir is a unit vector.
Sides sidesOf(const ProfileRegions& found, const draft::SketchPlane& plane, const Vec3& axisPoint,
              const Vec3& axisDir) {
    Sides out;
    std::vector<Vec3> ways;
    for (const ProfileRegion& region : found.regions) {
        auto points = keyPoints(region.outer, plane, axisPoint, axisDir);
        double own = 0.0;
        ways.push_back(sideOf(points, axisPoint, axisDir, own));
        out.points.insert(out.points.end(), points.begin(), points.end());
        for (const auto& hole : region.holes) {
            points = keyPoints(hole, plane, axisPoint, axisDir);
            out.points.insert(out.points.end(), points.begin(), points.end());
        }
    }
    out.refDir = sideOf(out.points, axisPoint, axisDir, out.reach);
    for (size_t r = 0; r < ways.size(); ++r) {
        out.regions[ways[r].dot(out.refDir) < 0.0 ? 1 : 0].push_back(r);
    }
    return out;
}

/// The resolution of a model of a profile that lies as @p sides says turned about the axis.
/// @p axisDir is a unit vector.
math::ModelTolerance resolutionOf(const Sides& sides, const Vec3& axisPoint, const Vec3& axisDir) {
    double lowest = std::numeric_limits<double>::infinity();
    double highest = -lowest;
    for (const Vec3& p : sides.points) {
        const double h = (p - axisPoint).dot(axisDir);
        lowest = std::min(lowest, h);
        highest = std::max(highest, h);
    }
    return math::ModelTolerance::forExtent(std::hypot(2.0 * sides.reach, highest - lowest));
}

/// Where along @p arc, as an angle from its start, it touches the axis between its ends; nullopt
/// where it does not, or an end of it is on the axis too (to @p tol, the model's resolution).
std::optional<double> touchOf(const draft::DraftArc& arc, const draft::SketchPlane& plane,
                              const Vec3& axisPoint, const Vec3& axisDir, double tol) {
    const auto offAxis = [&](const Vec2& p) {
        return radialOf(plane.localToWorld(p), axisPoint, axisDir);
    };
    const Vec3 out = offAxis(arc.center());
    const double off = out.length();
    if (off - arc.radius() > tol || off <= tol) return std::nullopt;
    if (offAxis(arc.startPoint()).length() <= tol || offAxis(arc.endPoint()).length() <= tol) {
        return std::nullopt;
    }
    const double towards = std::atan2(-out.dot(plane.yAxis()), -out.dot(plane.xAxis()));
    const double at = math::normalizeAngle(towards - arc.startAngle());
    return at < arc.sweepAngle() ? std::optional(at) : std::nullopt;
}

/// The parameters at which @p curve, an ellipse or a B-spline that is not a loop by itself, touches
/// the axis between its ends, in order.
std::vector<double> touchesOf(const LoopCurve& curve, const draft::SketchPlane& plane,
                              const Vec3& axisPoint, const Vec3& axisDir, double tol) {
    const auto offAxis = [&](const Vec2& p) {
        return radialOf(plane.localToWorld(p), axisPoint, axisDir);
    };
    Vec3 out;  // the way from the axis to where it is farthest from it
    for (int k = 0; k <= 8; ++k) {
        const Vec3 off = offAxis(curve.ownPoint(curve.ownAt(0.125 * k)));
        if (off.length() > out.length()) out = off;
    }
    std::vector<double> touches;
    for (const double t : curve.turnsAlong({out.dot(plane.xAxis()), out.dot(plane.yAxis())})) {
        const Vec2 at = curve.ownPoint(t);
        if (offAxis(at).length() <= tol && at.distanceTo(curve.start) > tol &&
            at.distanceTo(curve.end) > tol) {
            touches.push_back(t);
        }
    }
    return touches;
}

/// @p entity, an ellipse or a spline of a profile, in parts between its ends and the parameters
/// @p at of @p curve, which is that entity's.
std::vector<std::shared_ptr<draft::DraftEntity>> partedAt(const draft::DraftEntity& entity,
                                                          const LoopCurve& curve,
                                                          const std::vector<double>& at) {
    std::vector<std::shared_ptr<draft::DraftEntity>> parts;
    double from = curve.ownStart;
    for (std::size_t i = 0; i <= at.size(); ++i) {
        const double to = i < at.size() ? at[i] : curve.ownStart + curve.sweep;
        if (const auto* ellipse = dynamic_cast<const draft::DraftEllipse*>(&entity)) {
            auto part = std::make_shared<draft::DraftEllipse>(
                ellipse->center(), ellipse->semiMajor(), ellipse->semiMinor(), ellipse->rotation());
            part->setPart(from, to - from);
            parts.push_back(std::move(part));
        } else {
            const geo::NurbsCurve cut = curve.spline->segment(from, to);
            std::vector<Vec2> points;
            points.reserve(cut.controlPoints().size());
            for (const Vec3& p : cut.controlPoints()) points.emplace_back(p.x, p.y);
            parts.push_back(
                draft::DraftSpline::onKnots(points, cut.weights(), cut.degree(), cut.knots()));
        }
        from = to;
    }
    return parts;
}

/// @p loop with each curve that touches the axis between its ends as two that meet there, in the
/// loop's order, their sources `<source>/piece:<k>` in the curve's own: what it sweeps comes to a
/// cusp on both sides of that place, and is two faces.
ProfileValidationResult partedAtTheAxis(const ProfileValidationResult& loop,
                                        const draft::SketchPlane& plane, const Vec3& axisPoint,
                                        const Vec3& axisDir, double tol) {
    ProfileValidationResult out = loop;
    out.orderedEdges.clear();
    out.edgeSources.clear();
    Vec2 reached;  // where the loop has come to
    for (size_t k = 0; k < loop.orderedEdges.size(); ++k) {
        const auto& entity = loop.orderedEdges[k];
        Vec2 start = reached;
        Vec2 end = reached;
        const auto* arc = dynamic_cast<const draft::DraftArc*>(entity.get());
        if (arc != nullptr) {
            start = arc->startPoint();
            end = arc->endPoint();
        } else if (const auto* line = dynamic_cast<const draft::DraftLine*>(entity.get())) {
            start = line->start();
            end = line->end();
        }
        const auto free = isFreeCurve(*entity) ? curveOf(*entity, nullptr) : std::nullopt;
        if (free) {
            start = free->start;
            end = free->end;
        }
        const bool backwards = k > 0 && (reached - end).length() < (reached - start).length();
        reached = backwards ? start : end;
        std::vector<std::shared_ptr<draft::DraftEntity>> pieces;
        if (arc != nullptr) {
            if (const auto touch = touchOf(*arc, plane, axisPoint, axisDir, tol)) {
                const double middle = arc->startAngle() + *touch;
                pieces = {std::make_shared<draft::DraftArc>(arc->center(), arc->radius(),
                                                            arc->startAngle(), middle),
                          std::make_shared<draft::DraftArc>(arc->center(), arc->radius(), middle,
                                                            arc->endAngle())};
            }
        } else if (free) {
            const std::vector<double> touches = touchesOf(*free, plane, axisPoint, axisDir, tol);
            // One that is the whole loop, and touches it once, is started there instead, and is one
            // face from cusp to cusp (ExactRevolution).
            const bool isOnAxis =
                radialOf(plane.localToWorld(free->start), axisPoint, axisDir).length() <= tol;
            if (loop.orderedEdges.size() > 1 || touches.size() + (isOnAxis ? 1 : 0) > 1) {
                pieces = partedAt(*entity, *free, touches);
            }
        }
        if (pieces.size() < 2) {
            out.orderedEdges.push_back(entity);
            out.edgeSources.push_back(loop.edgeSources[k]);
            continue;
        }
        for (size_t i = 0; i < pieces.size(); ++i) {
            const size_t piece = backwards ? pieces.size() - 1 - i : i;
            out.orderedEdges.push_back(pieces[piece]);
            out.edgeSources.push_back(loop.edgeSources[k] + "/piece:" + std::to_string(piece));
        }
    }
    return out;
}

/// @p found with each curve that touches the axis between its ends as two that meet there.
/// @p axisDir is a unit vector.
ProfileRegions partedAtTheAxis(const ProfileRegions& found, const draft::SketchPlane& plane,
                               const Vec3& axisPoint, const Vec3& axisDir) {
    ProfileRegions out = found;
    const Sides sides = sidesOf(found, plane, axisPoint, axisDir);
    // An axis that is no finite line: what builds it says so.
    if (!(sides.reach > 0.0) || !std::isfinite(sides.reach)) return out;
    const double tol = resolutionOf(sides, axisPoint, axisDir).linear;
    for (ProfileRegion& region : out.regions) {
        region.outer = partedAtTheAxis(region.outer, plane, axisPoint, axisDir, tol);
        for (auto& hole : region.holes) {
            hole = partedAtTheAxis(hole, plane, axisPoint, axisDir, tol);
        }
    }
    return out;
}

/// The regions @p found turned by @p angle about the axis through @p axisPoint along
/// @p axisDirection, or null, with why in @p why. Those
/// on one side of the axis turn clear of one another; what each side makes is joined to the
/// other's (combine).
std::unique_ptr<topo::Solid> revolveExactly(const ProfileRegions& found,
                                            const draft::SketchPlane& plane, const Vec3& axisPoint,
                                            const Vec3& axisDirection, double angle,
                                            const std::string& featureID, std::string& why) {
    const Vec3 axis = axisDirection.normalized();
    if (!std::isfinite(axis.length()) || !std::isfinite(axisPoint.length()) ||
        !std::isfinite(angle)) {
        why = "its axis is not a finite line";
        return nullptr;
    }
    const Sides sides = sidesOf(found, plane, axisPoint, axis);
    const double reach = sides.reach;
    if (!(reach > 0.0)) {
        why = "the profile has no extent off the axis";
        return nullptr;
    }
    const math::ModelTolerance resolution = resolutionOf(sides, axisPoint, axis);

    // The first region is named for the feature, the others `<feature>~region<r>`, and each
    // hole's faces `<feature>~hole<k>`, counted through the regions.
    std::vector<size_t> holesBefore(found.regions.size() + 1, 0);
    for (size_t r = 0; r < found.regions.size(); ++r) {
        holesBefore[r + 1] = holesBefore[r] + found.regions[r].holes.size();
    }
    std::unique_ptr<topo::Solid> turned[2];
    for (int side = 0; side < 2; ++side) {
        if (sides.regions[side].empty()) continue;
        auto solid = std::make_unique<topo::Solid>();
        ExactRevolution build(*solid, plane, axisPoint, axis,
                              sides.refDir * (side == 0 ? 1.0 : -1.0), angle, kPlanarityTol * reach,
                              resolution.linear);
        for (const size_t r : sides.regions[side]) {
            auto region = regionOf(found.regions[r], &why);
            if (!region) return nullptr;
            if (build.mirrored()) {
                reverse(region->outer);
                for (Loop& hole : region->holes) reverse(hole);
            }
            std::vector<std::string> holeSources;
            holeSources.reserve(region->holes.size());
            for (size_t k = 0; k < region->holes.size(); ++k) {
                holeSources.push_back(featureID + "~hole" + std::to_string(holesBefore[r] + k));
            }
            if (!build.addRegion(*region,
                                 r == 0 ? featureID : featureID + "~region" + std::to_string(r),
                                 holeSources, why)) {
                return nullptr;
            }
        }
        if (!build.coverGaps(why)) return nullptr;
        nameEdgesLogically(*solid);
        turned[side] = std::move(solid);
    }
    if (!turned[1]) return std::move(turned[0]);
    BooleanResult joined = combine(*turned[0], *turned[1], BooleanType::Union);
    if (joined.outcome != BooleanOutcome::Made) {
        why = joined.outcome == BooleanOutcome::Cancelled
                  ? joined.reason
                  : "what its regions on the two sides of the axis make could not be joined: " +
                        joined.reason;
        return nullptr;
    }
    if (joined.bodies.size() == 1) return std::move(joined.bodies.front());
    return gather(joined.bodies);
}

}  // namespace

std::unique_ptr<topo::Solid> revolve(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
    const draft::SketchPlane& plane, const Vec3& axisPoint, const Vec3& axisDirection, double angle,
    const std::string& feature, std::string* reason) {
    const ProfileRegions found = ProfileValidator::regions(profile);
    auto refused = turnRefusal(found, axisDirection, angle);
    const Vec3 axis = axisDirection.normalized();
    if (!refused) refused = placementRefusal(found, plane, axisPoint, axis);
    if (refused) {
        if (reason) *reason = std::move(*refused);
        return nullptr;
    }
    const ProfileRegions parted = partedAtTheAxis(found, plane, axisPoint, axis);
    return builtOrWhy(
        [&](std::string& why) {
            return revolveExactly(parted, plane, axisPoint, axis, angle, feature, why);
        },
        reason);
}

double reachFrom(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                 const draft::SketchPlane& plane, const Vec3& axisPoint,
                 const Vec3& axisDirection) {
    const Vec3 axis = axisDirection.normalized();
    double furthest = 0.0;
    // The outer loops reach furthest: a hole is inside one.
    for (const ProfileRegion& region : ProfileValidator::regions(profile).regions) {
        double reach = 0.0;
        sideOf(keyPoints(region.outer, plane, axisPoint, axis), axisPoint, axis, reach);
        furthest = std::max(furthest, reach);
    }
    return furthest;
}

}  // namespace hz::model::exact
