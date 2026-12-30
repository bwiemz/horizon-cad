// Exact mass properties (stage 2 of the exact kernel): each exact face's share of the ten volume
// integrals and of the area, integrated on its own surface over its own trimmed region in (u, v).
//
// Coordinates are taken from a point near the solid and divided by its size, so every integrand
// is of the order of the face's area whatever the part's size and place, and one relative
// accuracy serves them all; the sums are scaled back at the end.

#include "ExactMass.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "MassIntegrals.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model::detail {

using math::Vec2;
using math::Vec3;
using topo::Face;
using topo::HalfEdge;

namespace {

/// The ten volume integrands, {1, x, y, z, x², y², z², xy, yz, zx} each as the flux of a field
/// whose divergence it is, and the area's.
constexpr std::size_t kTerms = 11;
constexpr std::size_t kArea = 10;
using Terms = std::array<double, kTerms>;

/// Each face's boundary integral is taken to this, relative to the face's own size: the largest
/// integral of the absolute value of any of its integrands along its boundary. Where the solid's
/// estimate summed over its faces is still above the tolerance asked for (a thin wall, whose
/// faces are large beside its volume), every face is taken again, tighter, as far as this floor:
/// some nine times the Gauss–Kronrod estimate's own (50 ulps of each span's magnitude, 1.1e-14),
/// which no refinement goes below, so that a face can always reach it.
constexpr double kRelativeAccuracy = 1e-11;
constexpr double kFinestAccuracy = 1e-13;

/// An edge's march: points along its course on the face's surface, from which each quadrature
/// point's Newton step starts. Each of its fitted pcurve's spans in two or more, at least so many
/// points in all; of a pcurve with more spans than so many, every second, third... knot is taken.
constexpr int kFewestMarchSteps = 16;
constexpr std::size_t kMostMarchSpans = 4096;
/// Newton steps finding the point of an edge nearest one of its pcurve's: from the last, a few do.
constexpr int kNearestSteps = 20;
/// Newton steps putting one point of an edge on its surface; it converges in two or three from
/// the march, and a point that has not settled by then is no nearer for more.
constexpr int kInversionSteps = 12;

/// What a search of the whole surface for a point counts as, in evaluations of it.
constexpr std::size_t kSearchEvaluations = 100;

/// What finding a point where two surfaces meet beside a fit's counts as, in evaluations of a
/// surface: two or three steps from the fit, each on both.
constexpr std::size_t kMeetingEvaluations = 5;

/// Two surfaces' points this near each other, in parts of the solid's size, are one to rounding.
constexpr double kMeets = 1e-14;

/// A solid this many times its size from the origin is measured where it would stand at it. So far
/// off, a point worked out on its surfaces is rounded by more than a face is integrated to, and
/// the direction of a fitted edge, a difference of points that stand close together, by far more.
constexpr double kFar = 4.0;

/// A point worked out on a surface is rounded by up to this many units in the last place.
constexpr double kPointRounding = 4.0;

/// The budget of one face. A face from a file is untrusted, so every refinement is bounded: the
/// stretches of boundary measured (a pcurve's knot spans and halvings), the surface evaluations
/// made, and how often one stretch may be halved. Past any of them the face says its integral
/// did not settle; nothing is guessed. The evaluations are kMaxEvaluations for a face of up to
/// kBudgetSpans knot spans (an analytic face has one), and proportionally more beyond: each of a
/// B-spline face's inner integrals crosses its knots, and its boundary is cut at them, so its
/// integral costs in proportion to its spans (a rational bicubic face of 150 by 150 more than
/// four million), up to kMostEvaluations (faceEvaluationBudget).
/// A face's stretches are so many and so many more for each edge it has: a plate with thousands of
/// holes has more edges than that to begin with.
constexpr std::size_t kMaxStretches = std::size_t{1} << 14;
constexpr std::size_t kStretchesOfAnEdge = 64;
constexpr std::size_t kMaxEvaluations = 4'000'000;
constexpr double kBudgetSpans = 64.0;
/// The most evaluations of its surface any one face may make, however many knot spans it has: a
/// face from a file is untrusted, and its spans are the file's to choose, so this bounds the work
/// one malformed or hostile B-spline face can ask for (about a minute at a debug build's rate),
/// whatever its budget in proportion to its spans would be. Faces of up to 1600 spans get their
/// full proportion beneath it.
constexpr std::size_t kMostEvaluations = 100'000'000;

/// What a solid's faces may spend between them, in evaluations of their surfaces.
struct Work {
    std::size_t most = kMostSolidEvaluations;
    std::size_t spent = 0;
    /// Whether an integral still refining when it is spent stops with the estimate it has; one
    /// that may not does not settle.
    bool stopsShort = true;
    bool stopped = false;  ///< one did
};
constexpr int kMaxHalvings = 48;

/// Where two surfaces all but touch, where they meet is lost in rounding: by up to what an edge
/// that is a fit of it was fitted within, whichever way at each point, and no refining finds it.
/// So a stretch of such an edge is halved this often without its error falling to a quarter, where
/// that error is no more than what lies between the fit and the meeting, and then kept: its error
/// is its share of the estimate.
constexpr int kMaxIdle = 4;

/// The least error an estimate is given (QUADPACK's), of the integral of the absolute value.
constexpr double kLeastError = 50.0 * std::numeric_limits<double>::epsilon();

/// An unwrapped loop lies within one period of its surface; a parameter this many periods from
/// its loop's start is no loop of the face, and is not integrated.
constexpr double kMaxPeriods = 4.0;

/// The most points a Gauss–Legendre rule here has.
constexpr int kMaxGaussPoints = 32;

/// The points of the 15-point Gauss–Kronrod rule on [-1, 1] (QUADPACK's qk15), largest first:
/// the odd ones, and the middle, are the 7-point Gauss rule's.
constexpr std::array<double, 8> kKronrodNodes = {
    0.991455371120812639206854697526329, 0.949107912342758524526189684047851,
    0.864864423359769072789712788640926, 0.741531185599394439863864773280788,
    0.586087235467691130294144845693013, 0.405845151377397166906606412076961,
    0.207784955007898467600689403773245, 0.000000000000000000000000000000000};
constexpr std::array<double, 8> kKronrodWeights = {
    0.022935322010529224963732008058970, 0.063092092629978553290700663189204,
    0.104790010322250183839876322541518, 0.140653259715525918745189590510238,
    0.169004726639267902826583426598550, 0.190350578064785409913256402421014,
    0.204432940075298892414161999234649, 0.209482141084727828012999174891714};
constexpr std::array<double, 4> kGaussWeights = {
    0.129484966168869693270611432679082, 0.279705391489276667901467771423780,
    0.381830050505118944950369775488975, 0.417959183673469387755102040816327};

/// The coarse pass (measureShellVolumes): the 7-point Kronrod rule on [-1, 1] that extends the
/// 3-point Gauss rule, largest node first (the middle last), its weights, and the Gauss rule's
/// (at the second node and the middle).
constexpr std::array<double, 4> kKronrod7Nodes = {0.960491268708020283423507092629080,
                                                  0.774596669241483377035853079956480,
                                                  0.434243749346802558002071502844628, 0.0};
constexpr std::array<double, 4> kKronrod7Weights = {
    0.104656226026467265193823857192073, 0.268488089868333440728569280666710,
    0.401397414775962222905051818618432, 0.450916538658474142345110087045571};
constexpr std::array<double, 2> kGauss3Weights = {0.555555555555555555555555555555556,
                                                  0.888888888888888888888888888888889};
/// The pieces, at most, the coarse pass cuts one fitted pcurve into, whatever its knots, and the
/// accuracy, relative to the face's size, it integrates each face to.
constexpr int kCoarsePieces = 4;
/// The spans, at most, that it takes a B-spline surface in each way, whatever its knots: one is
/// smooth across them, or it is seen by the error, and halved.
constexpr std::size_t kCoarseSpans = 8;
constexpr double kCoarseAccuracy = 1e-4;

/// An integral across a B-spline surface, from a loop's reference to one point of its boundary, is
/// taken until it is out by this part of what the face's whole integral may be, and cut in no more
/// than so many pieces beyond its knots' own: what is left then is counted in the face's error.
constexpr double kInnerShare = 0.1;
constexpr int kMostInnerHalvings = 200;

/// An estimate that is no more than this many times what no finer pass lessens is all that.
constexpr double kAllLost = 1.25;

/// The lines across a strip of a B-spline, between two of its knots, whose inner integrals the
/// others' there are read from: enough for what a fit's spans hold.
constexpr std::size_t kStripLines = 8;

/// The integrals in a strip that are worth as much: with those lines, and two more to tell whether
/// they do.
constexpr std::size_t kWorthAStrip = 3 * kStripLines;

/// The least whole spans of its knots a line crosses that are worth reading.
constexpr std::size_t kWorthReading = 3;

/// The most sums kept so for one face: some fifty megabytes.
constexpr std::size_t kMostKept = std::size_t{1} << 19;

struct GaussRule {
    std::vector<double> nodes;  ///< in [-1, 1]
    std::vector<double> weights;
};

/// The n-point Gauss–Legendre rule: the roots of P_n by Newton from Tricomi's estimates.
GaussRule makeGaussRule(int n) {
    GaussRule rule;
    rule.nodes.assign(static_cast<std::size_t>(n), 0.0);
    rule.weights.assign(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < (n + 1) / 2; ++i) {
        double x = std::cos(math::kPi * (i + 0.75) / (n + 0.5));
        double slope = 1.0;
        for (int step = 0; step < 100; ++step) {
            double p0 = 1.0;
            double p1 = x;
            for (int k = 2; k <= n; ++k) {
                const double p2 = ((2.0 * k - 1.0) * x * p1 - (k - 1.0) * p0) / k;
                p0 = p1;
                p1 = p2;
            }
            slope = n * (x * p1 - p0) / (x * x - 1.0);
            const double dx = p1 / slope;
            x -= dx;
            if (std::fabs(dx) <= 1e-16) break;
        }
        const double w = 2.0 / ((1.0 - x * x) * slope * slope);
        rule.nodes[static_cast<std::size_t>(i)] = -x;
        rule.nodes[static_cast<std::size_t>(n - 1 - i)] = x;
        rule.weights[static_cast<std::size_t>(i)] = w;
        rule.weights[static_cast<std::size_t>(n - 1 - i)] = w;
    }
    return rule;
}

/// The rules of 1 to kMaxGaussPoints points, made once (read-only after).
const GaussRule& gaussRule(int n) {
    static const std::vector<GaussRule> rules = [] {
        std::vector<GaussRule> made(kMaxGaussPoints + 1);
        for (int k = 1; k <= kMaxGaussPoints; ++k)
            made[static_cast<std::size_t>(k)] = makeGaussRule(k);
        return made;
    }();
    return rules[static_cast<std::size_t>(std::clamp(n, 1, kMaxGaussPoints))];
}

/// The widest stretch of an angle over which an n-point Gauss–Legendre rule integrates a
/// trigonometric polynomial of degree 4 to 1e-16 of it, by the rule's error term
/// h (4h)^2n (n!)^4 / ((2n + 1) ((2n)!)^3). A plane's, cylinder's, cone's, sphere's and torus's
/// integrands, taken from a point and divided by a size, are such polynomials in u: the point is
/// of degree 1 in (cos u, sin u), so its cube is of degree 3, and S_u × S_v of degree 1.
const std::array<double, kMaxGaussPoints + 1>& angleSpans() {
    static const std::array<double, kMaxGaussPoints + 1> spans = [] {
        std::array<double, 2 * kMaxGaussPoints + 2> logFactorial{};
        for (std::size_t k = 2; k < logFactorial.size(); ++k) {
            logFactorial[k] = logFactorial[k - 1] + std::log(static_cast<double>(k));
        }
        std::array<double, kMaxGaussPoints + 1> made{};
        for (int n = 1; n <= kMaxGaussPoints; ++n) {
            const auto un = static_cast<std::size_t>(n);
            const double bound = std::log(1e-16) + std::log(2.0 * n + 1.0) +
                                 3.0 * logFactorial[2 * un] - 4.0 * logFactorial[un];
            made[un] = std::exp(bound / (2.0 * n)) / 4.0;
        }
        return made;
    }();
    return spans;
}

/// The face's name, for a problem.
std::string nameOf(const Face& face) {
    return face.topoId.isValid() ? face.topoId.tag() : "face " + std::to_string(face.id);
}

std::string num(double v) {
    std::ostringstream out;
    out.precision(4);
    out << v;
    return out.str();
}

bool finite(const Vec2& p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

/// The distinct values of @p knots, in order.
std::vector<double> distinct(const std::vector<double>& knots) {
    std::vector<double> out;
    for (double k : knots) {
        if (std::isfinite(k) && (out.empty() || k > out.back())) out.push_back(k);
    }
    return out;
}

/// The breaks of one parameter of a surface: where its integrands are not smooth (a B-spline's
/// knots), repeated every period where it wraps.
struct Breaks {
    std::vector<double> knots;  ///< distinct, in order; empty where the integrands are smooth
    double period = 0.0;        ///< 0 where the parameter does not wrap

    /// Appends the breaks strictly between @p lo and @p hi (lo < hi), in order. False when the
    /// stretch reaches more than kMaxPeriods round, or would be cut into more than @p cap. Each
    /// call costs a search of the knots and the breaks it appends, however many knots there are.
    bool between(double lo, double hi, std::size_t cap, std::vector<double>& out) const {
        if (knots.empty()) return true;
        const auto append = [&](double from, double to, double offset) {
            auto k = std::upper_bound(knots.begin(), knots.end(), from);
            for (; k != knots.end() && *k < to; ++k) {
                if (out.size() >= cap) return false;
                out.push_back(*k + offset);
            }
            return true;
        };
        if (period <= 0.0) return append(lo, hi, 0.0);
        const double base = knots.front();
        if (!((hi - lo) / period <= kMaxPeriods)) return false;
        const double first = std::floor((lo - base) / period);
        const double last = std::floor((hi - base) / period);
        // Whole turns, counted exactly: a parameter so far out that adding one turn is lost to
        // rounding is no parameter of a loop.
        if (!(std::fabs(first) < 1e9 && std::fabs(last) < 1e9)) return false;
        for (double turn = first; turn <= last; turn += 1.0) {
            const double offset = turn * period;
            // The period's end is the next one's start: each turn's knots are [base, base + P).
            const double from = std::max(lo - offset, base - 1.0);
            const double to = std::min(hi - offset, base + period);
            if (from == base - 1.0) {
                if (base + offset > lo && base + offset < hi) {
                    if (out.size() >= cap) return false;
                    out.push_back(base + offset);
                }
                if (!append(base, to, offset)) return false;
            } else if (!append(from, to, offset)) {
                return false;
            }
        }
        return true;
    }

    /// How far apart the two breaks are that @p at lies between; without end where it lies between
    /// none.
    double spanAt(double at) const {
        if (knots.size() < 2) return std::numeric_limits<double>::infinity();
        if (period > 0.0) at -= std::floor((at - knots.front()) / period) * period;
        const auto after = std::clamp(std::upper_bound(knots.begin(), knots.end(), at),
                                      knots.begin() + 1, knots.end() - 1);
        return *after - *(after - 1);
    }
};

/// How a face's surface is integrated in its inner direction, from the reference to a point.
struct InnerRule {
    enum class Kind {
        Polynomial,  ///< a Gauss–Legendre rule between each pair of breaks, exact for the
                     ///< integrands
        Angle,       ///< a trigonometric polynomial: as many points as the stretch's length needs
        Spans,       ///< piecewise (a B-spline): two rules between each pair of knots, halved
                     ///< where they differ, for a quotient or an area's root is no polynomial
    };
    Kind kind = Kind::Polynomial;
    int points = 3;       ///< Polynomial: the rule's
    bool coarse = false;  ///< Spans: whether 7 points a span will do to begin with, not 15
    Breaks breaks;        ///< the knots in the inner direction; a cone's tip
};

/// A piece of an inner integral, by one rule, and how far another's is from it.
struct InnerPiece {
    double a = 0.0;
    double b = 0.0;
    Terms value{};
    Terms error{};
    double worst = 0.0;  ///< the most of the errors
    double noise = 0.0;  ///< what the surface's rounding leaves uncertain of any of them
};

/// One face's surface, and the integrands it gives.
class FaceSurface {
public:
    FaceSurface(const geo::Surface& surface, const Vec3& origin, double size)
        : surface_(surface),
          nurbs_(dynamic_cast<const geo::NurbsSurface*>(&surface)),
          origin_(origin),
          inverse_(1.0 / size),
          inverse2_(1.0 / (size * size)) {}

    /// The integrands at (u, v) into @p out: the point p taken from the origin and divided by
    /// the size, the normal n = S_u × S_v divided by its square. False when one is not finite.
    bool terms(double u, double v, Terms& out) {
        ++evaluations;
        Vec3 point;
        Vec3 du;
        Vec3 dv;
        if (nurbs_ != nullptr) {
            const geo::SurfacePoint sp = nurbs_->evaluateWithDerivatives(u, v);
            point = sp.point;
            du = sp.du;
            dv = sp.dv;
        } else {
            const geo::SurfaceDerivatives d = surface_.derivatives(u, v);
            point = d.point;
            du = d.du;
            dv = d.dv;
        }
        last = {du, dv};
        integrands((point - origin_) * inverse_, du.cross(dv) * inverse2_, out);
        return std::all_of(out.begin(), out.end(), [](double x) { return std::isfinite(x); });
    }

    /// The integrands over a strip of the surface at @p point, whose vector area is @p area and
    /// whose side is the surface's with the normal @p normal there.
    void stripTerms(const Vec3& point, const Vec3& area, const Vec3& normal, Terms& out) const {
        integrands((point - origin_) * inverse_, area * inverse2_, out);
        if (area.dot(normal) < 0.0) out[kArea] = -out[kArea];
    }

    /// The point and its derivatives at @p uv, the second ones on any surface.
    geo::SurfaceDerivatives secondDerivativesAt(const Vec2& uv) {
        ++evaluations;
        return surface_.derivatives(uv.x, uv.y);
    }

    /// The point and its first derivatives at @p uv (the second only for an analytic surface).
    geo::SurfaceDerivatives derivativesAt(const Vec2& uv) {
        ++evaluations;
        if (nurbs_ != nullptr) {
            const geo::SurfacePoint sp = nurbs_->evaluateWithDerivatives(uv.x, uv.y);
            geo::SurfaceDerivatives d;
            d.point = sp.point;
            d.du = sp.du;
            d.dv = sp.dv;
            return d;
        }
        return surface_.derivatives(uv.x, uv.y);
    }

    /// @p uv held to a B-spline's domain along a direction that does not wrap, where its
    /// evaluation clamps the parameter: a step beyond it would move nothing. Analytic surfaces
    /// evaluate everywhere (a sphere's meridian continues past its pole), and are not held.
    Vec2 withinDomain(const Vec2& uv) const {
        if (nurbs_ == nullptr) return uv;
        Vec2 held = uv;
        if (!nurbs_->periodicU()) held.x = std::clamp(held.x, nurbs_->uMin(), nurbs_->uMax());
        if (!nurbs_->periodicV()) held.y = std::clamp(held.y, nurbs_->vMin(), nurbs_->vMax());
        return held;
    }

    const geo::NurbsSurface* nurbs() const { return nurbs_; }

    std::size_t evaluations = 0;
    std::pair<Vec3, Vec3> last;  ///< the surface's derivatives where terms() was asked last

private:
    /// The integrands at @p p, taken from the origin and divided by the size, over the vector area
    /// @p n, divided by its square.
    static void integrands(const Vec3& p, const Vec3& n, Terms& out) {
        // The fields are the polygon formulas' (Eberly's), whose divergences are the ten
        // integrands: each sum is right only over a closed boundary, so a solid of exact and
        // plain faces needs one field for each integral on every face.
        out[0] = p.x * n.x;
        out[1] = 0.5 * p.x * p.x * n.x;
        out[2] = 0.5 * p.y * p.y * n.y;
        out[3] = 0.5 * p.z * p.z * n.z;
        out[4] = p.x * p.x * p.x * n.x / 3.0;
        out[5] = p.y * p.y * p.y * n.y / 3.0;
        out[6] = p.z * p.z * p.z * n.z / 3.0;
        out[7] = 0.5 * p.x * p.x * p.y * n.x;
        out[8] = 0.5 * p.y * p.y * p.z * n.y;
        out[9] = 0.5 * p.z * p.z * p.x * n.z;
        out[kArea] = n.length();
    }

    const geo::Surface& surface_;
    const geo::NurbsSurface* nurbs_;
    Vec3 origin_;
    double inverse_;
    double inverse2_;
};

/// What one face's integration came to.
struct FaceResult {
    Terms flux{};      ///< its share of the ten volume integrals and the area, divided by sizes
    Terms error{};     ///< the quadrature's estimated errors
    Terms lost{};      ///< the part of those that no finer pass lessens
    Terms boundary{};  ///< what its edges' tolerances beyond the resolution leave uncertain
    int pieces = 0;    ///< the most spans one stretch of its boundary was integrated in
    /// To within how much of its size it was integrated, as it came out: what asks for no more than
    /// that comes to the same.
    double reached = std::numeric_limits<double>::infinity();
    std::string problem;
};

/// The 15-point Gauss–Kronrod estimate of one stretch of a face's boundary integral.
struct Span {
    std::size_t stretch = 0;
    double t0 = 0.0;
    double t1 = 0.0;
    double knots = 0.0;  ///< how far apart, in the parameter, the knots it lies between are
    int halvings = 0;
    int idle = 0;  ///< those of them that gained little on an error of its strip's size
    Terms value{};
    Terms error{};
    Terms magnitude{};   ///< the integral of the absolute value
    Terms strip{};       ///< that of its strip alone (Strip)
    Terms rounding{};    ///< what of the error is the rounding of points and what the integrals
                         ///< across the surface leave, which no halving lessens
    Terms missed{};      ///< what the integrals across leave of that: less where more is asked
    double worst = 0.0;  ///< the most of the rest

    /// Whether its error is no more than what its strip comes to, or than what no halving lessens.
    bool ofTheStrip() const {
        for (std::size_t k = 0; k < kTerms; ++k) {
            const double least = std::max(rounding[k], kLeastError * magnitude[k]);
            if (!(error[k] <= std::max(strip[k], least))) return false;
        }
        return true;
    }
};

/// A point of an edge's course on the surface.
struct Marched {
    double t = 0.0;  ///< the edge's own parameter there
    Vec2 uv;
};

/// A piece of a loop's boundary in unwrapped (u, v): a pcurve moved by its shift, or a straight
/// jump between two pcurves' ends.
struct Stretch {
    const geo::Curve2D* curve = nullptr;  ///< null for a straight jump
    Vec2 shift;
    Vec2 from;  ///< a jump's ends
    Vec2 to;
    double reference = 0.0;  ///< where its loop's inner integrals start
    /// Where the pcurve is fitted: the edge's exact curve, integrated in its own parameter, each
    /// point put on the surface (Newton, from the march's (u, v) at that parameter).
    const geo::Curve3* edge = nullptr;
    const topo::Edge* edgeOf = nullptr;  ///< the topological edge whose curve that is
    /// That curve where it is a fit of where two surfaces meet: the strip between it and the
    /// meeting itself is added (IntersectionCurve::refined).
    const geo::IntersectionCurve* meeting = nullptr;
    int degree = 0;   ///< the edge's curve's, where that is a B-spline
    double t0 = 0.0;  ///< the edge's parameters it runs between
    double t1 = 0.0;
    std::vector<Marched> march;  ///< from t0 to t1
};

/// The strip of a face between an edge's fit and the meeting it is a fit of, at one point, by how
/// far the edge's parameter runs.
struct Strip {
    Vec3 point;
    Vec3 area;              ///< its vector area, on the right of the edge
    Vec3 normal;            ///< the surface's normal there
    double run = 0.0;       ///< how far the edge itself runs
    double inward = 0.0;    ///< and the surface, by its parameter in the inner direction
    double rounding = 0.0;  ///< of how fast (u, v) runs across the inner direction
};

/// A unit in the last place of the coordinates of a solid of @p size about @p origin.
double lastPlace(const Vec3& origin, double size) {
    return std::numeric_limits<double>::epsilon() *
           (std::max({std::fabs(origin.x), std::fabs(origin.y), std::fabs(origin.z)}) + size);
}

/// The boundary integral of one exact face.
class FaceIntegral {
public:
    /// With @p coarse, the face's integral to kCoarseAccuracy, by a lower-order rule on fewer
    /// stretches: its pcurves as they are (none replaced by its edge's curve), a fitted one cut
    /// into at most kCoarsePieces stretches whatever its knots, each stretch by the 7-point
    /// Kronrod rule, with the difference from its embedded 3-point Gauss rule for the estimate,
    /// and halved where that is the worst. A sign wants no more.
    ///
    /// With @p only, one of its loops, that loop's share of it: what they come to together is the
    /// face's.
    FaceIntegral(const Face& face, const Vec3& origin, double size,
                 const math::ModelTolerance& tolerance, double accuracy, Work& work,
                 const std::atomic<bool>* cancelled, bool coarse = false,
                 const topo::Wire* only = nullptr)
        : face_(face),
          only_(only),
          surface_(*face.exactSurface, origin, size),
          tolerance_(tolerance),
          size_(size),
          grain_(kPointRounding * lastPlace(origin, size) / size),
          accuracy_(accuracy),
          work_(work),
          cancelled_(cancelled),
          coarse_(coarse),
          wideU_(widthOf(face.exactSurface->uRange())),
          wideV_(widthOf(face.exactSurface->vRange())),
          sense_(face.reversed ? -1.0 : 1.0) {}

    FaceResult run() {
        FaceResult result;
        if (!chooseRule(result.problem) || !collectLoops(result.problem)) return result;
        layStrips();
        integrate(result);
        work_.spent += surface_.evaluations;
        result.boundary = boundary_;
        return result;
    }

private:
    static double widthOf(const geo::Interval& range) { return range.max - range.min; }

    /// Picks the inner direction and its rule: along u, except on a cylinder or a cone, whose
    /// integrands are polynomials along the axis, and on a B-spline that takes fewer places from
    /// end to end along v and has no pole.
    bool chooseRule(std::string& problem) {
        const geo::Surface& s = *face_.exactSurface;
        switch (s.kind()) {
            case geo::SurfaceKind::Plane:
                rule_.kind = InnerRule::Kind::Polynomial;  // degree 3 in each parameter
                rule_.points = 3;
                break;
            case geo::SurfaceKind::Cylinder:
            case geo::SurfaceKind::Cone:
                alongV_ = true;  // degree 3 (a cylinder) or 4 (a cone) along the axis
                rule_.kind = InnerRule::Kind::Polynomial;
                rule_.points = 3;
                if (const auto* cone = dynamic_cast<const geo::Cone*>(&s)) {
                    // The area is of the radius's size, which turns at the tip.
                    const double tip =
                        -cone->radius() / (cone->axialScale() * std::tan(cone->halfAngle()));
                    if (std::isfinite(tip)) rule_.breaks.knots = {tip};
                }
                break;
            case geo::SurfaceKind::Sphere:
            case geo::SurfaceKind::Torus:
                rule_.kind = InnerRule::Kind::Angle;
                break;
            case geo::SurfaceKind::Nurbs: {
                const geo::NurbsSurface* n = surface_.nurbs();
                if (n == nullptr) {
                    problem = "its B-spline surface cannot be read";
                    return false;
                }
                // Rational unless every weight is the first.
                bool rational = false;
                const double first = n->weights().empty() || n->weights().front().empty()
                                         ? 1.0
                                         : n->weights().front().front();
                for (const auto& row : n->weights()) {
                    for (double w : row) rational = rational || w != first;
                }
                // Each place on the border takes the whole way in from it, over all its knots.
                const auto placesAlong = [&](bool u) {
                    const int degree = u ? n->degreeU() : n->degreeV();
                    return breaksOf(u).knots.size() * (!rational && degree <= 2 ? 7 : 15);
                };
                // At a pole the border may go any way round in no length: only along u is that
                // nothing to the integral.
                alongV_ = placesAlong(false) < placesAlong(true) && !hasPole(*n, size_);
                const int degree = alongV_ ? n->degreeV() : n->degreeU();
                // Non-rational, the integrands but the area's are of degree 5q - 1 along a
                // direction of degree q: to 11 the 7-point rule integrates exactly. A coarse pass
                // takes it first in any case, and halves what it does not do for.
                rule_.kind = InnerRule::Kind::Spans;
                rule_.coarse = coarse_ || (!rational && degree <= 2);
                rule_.breaks = breaksOf(!alongV_);
                otherBreaks_ = breaksOf(alongV_);
                if (coarse_) {
                    thin(rule_.breaks.knots);
                    thin(otherBreaks_.knots);
                }
                budget_ = budgetFor(rule_.breaks, otherBreaks_);
                break;
            }
        }
        return true;
    }

    /// Leaves no more than kCoarseSpans spans between these, evenly.
    static void thin(std::vector<double>& knots) {
        const std::size_t spans = knots.empty() ? 0 : knots.size() - 1;
        if (spans <= kCoarseSpans) return;
        for (std::size_t i = 1; i <= kCoarseSpans; ++i) knots[i] = knots[i * spans / kCoarseSpans];
        knots.resize(kCoarseSpans + 1);
    }

    /// Whether @p n is one point all along u at either end of v, by the size @p size of the part.
    static bool hasPole(const geo::NurbsSurface& n, double size) {
        const auto& net = n.controlPoints();  // along u, and then v
        const auto isPoint = [&](std::size_t v) {
            return std::all_of(net.begin(), net.end(), [&](const auto& row) {
                return row[v].distanceTo(net.front()[v]) <= 1e-9 * size;
            });
        };
        return isPoint(0) || isPoint(net.front().size() - 1);
    }

    /// A B-spline surface's knots along u (@p u) or v.
    Breaks breaksOf(bool u) const {
        const geo::NurbsSurface& n = *surface_.nurbs();
        Breaks b;
        b.knots = distinct(u ? n.knotsU() : n.knotsV());
        const geo::Interval range = u ? n.uRange() : n.vRange();
        const bool periodic = u ? n.periodicU() : n.periodicV();
        // Only the knots of the domain: the clamped ends repeat its first and last.
        std::vector<double> inside;
        for (double k : b.knots) {
            if (k >= range.min && k <= range.max) inside.push_back(k);
        }
        b.knots = std::move(inside);
        b.period = periodic ? range.max - range.min : 0.0;
        return b;
    }

    /// Every loop of the face as stretches of boundary, each loop unwrapped as the validator
    /// unwraps it and checked to run as the face's sense says.
    bool collectLoops(std::string& problem) {
        if (face_.outerLoop == nullptr || face_.outerLoop->halfEdge == nullptr) {
            problem = "it has no loop";
            return false;
        }
        std::vector<const topo::Wire*> wires{face_.outerLoop};
        wires.insert(wires.end(), face_.innerLoops.begin(), face_.innerLoops.end());
        const geo::Surface& s = *face_.exactSurface;
        const double periodU = topo::uPeriod(s);
        const double periodV = topo::vPeriod(s);
        for (std::size_t w = 0; w < wires.size(); ++w) {
            const bool outer = w == 0;
            if (only_ != nullptr && wires[w] != only_) continue;
            if (wires[w] == nullptr || wires[w]->halfEdge == nullptr) {
                problem = "one of its inner loops is empty";
                return false;
            }
            std::vector<const HalfEdge*> ring;
            if (!topo::loopHalfEdges(face_, *wires[w], ring)) {
                problem = "a loop of it does not return to its start";
                return false;
            }
            std::vector<double> allowances;
            allowances.reserve(ring.size());
            for (const HalfEdge* h : ring) {
                if (!h->pcurve || h->edge == nullptr || h->next == nullptr ||
                    h->next->origin == nullptr || h->next->edge == nullptr) {
                    const std::string edge = h->edge != nullptr && h->edge->topoId.isValid()
                                                 ? " (along edge " + h->edge->topoId.tag() + ")"
                                                 : std::string();
                    problem = "a half-edge of its loop has no pcurve" + edge;
                    return false;
                }
                allowances.push_back(topo::joinAllowance(*h, tolerance_));
            }
            topo::LoopPolygon poly;
            if (!topo::unwrapLoop(ring, topo::loopSamplesFor(ring, s), s, periodU, periodV,
                                  allowances, poly, topo::loopSense(face_, outer))) {
                problem = "a loop of it closes only after winding round its surface";
                return false;
            }
            const int turn = topo::loopTurn(poly, periodU, periodV);
            if (turn != (outer != face_.reversed ? 1 : -1)) {
                problem = std::string(outer ? "its outer loop" : "an inner loop of it") +
                          " runs against its sense (signed area " + num(topo::signedArea(poly)) +
                          " in (u, v))";
                return false;
            }
            if (!addLoop(ring, poly, problem)) return false;
        }
        return true;
    }

    /// The stretches of one unwrapped loop: each pcurve between its ends, moved by its shift,
    /// and the jump from each one's end to the next one's start where it moves the outer
    /// parameter.
    bool addLoop(const std::vector<const HalfEdge*>& ring, const topo::LoopPolygon& poly,
                 std::string& problem) {
        const std::size_t perEdge = poly.size() / ring.size();
        // The loop's extent, and where its inner integrals start: its least inner parameter, so
        // that a side along that parameter line adds nothing.
        Vec2 lo = poly.front().a;
        Vec2 hi = lo;
        for (const auto& seg : poly) {
            for (const Vec2& p : {seg.a, seg.b}) {
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
            }
        }
        if (!finite(lo) || !finite(hi)) {
            problem = "a pcurve of it is not finite";
            return false;
        }
        const double reference = alongV_ ? lo.y : lo.x;
        const double outerExtent = alongV_ ? hi.x - lo.x : hi.y - lo.y;
        std::vector<Vec2> starts;
        std::vector<Vec2> ends;
        starts.reserve(ring.size());
        ends.reserve(ring.size());
        // Its pcurve's own ends, of an edge with a tolerance of its own that is followed itself.
        std::vector<std::optional<std::pair<Vec2, Vec2>>> own(ring.size());
        for (std::size_t k = 0; k < ring.size(); ++k) {
            const HalfEdge& h = *ring[k];
            const Vec2 shift = poly[k * perEdge].shift;
            starts.push_back(h.pcurve->evaluate(h.pcurveStart) + shift);
            ends.push_back(h.pcurve->evaluate(h.pcurveEnd) + shift);
            if (!finite(starts.back()) || !finite(ends.back()) || !std::isfinite(h.pcurveStart) ||
                !std::isfinite(h.pcurveEnd)) {
                problem = "a pcurve of it is not finite";
                return false;
            }
            Stretch stretch;
            stretch.curve = h.pcurve.get();
            stretch.shift = shift;
            stretch.reference = reference;
            // An edge with a tolerance of its own may stand off this surface, or may be the exact
            // curve on it that its fitted courses stray from.
            const bool loose = h.edge->tolerance > tolerance_.linear;
            bool followed = mayFollow(h) && (loose || isFitted(h));
            if (followed) {
                Stretch exact = stretch;
                followed = marchAlong(h, exact) && (!loose || liesOnSurface(exact));
                if (followed) {
                    stretch = std::move(exact);
                } else if (!loose) {
                    problem = why_;
                    return false;
                }
            }
            if (followed) {
                if (loose) own[k] = {starts.back(), ends.back()};
                starts.back() = stretch.march.front().uv;
                ends.back() = stretch.march.back().uv;
                if (!addSpans(stretch, stretch.t0, stretch.t1, problem)) return false;
            } else if (!addSpans(stretch, h.pcurveStart, h.pcurveEnd, problem)) {
                return false;
            }
            if (!followed && !addUncertainty(h, shift)) {
                problem = why_;
                return false;
            }
        }
        for (std::size_t k = 0; k < ring.size(); ++k) {
            // The way from one edge's end to the next one's start, by its pcurve's end where it has
            // one of its own: that is where the loop closes. An edge may come to a pole a little
            // beside it, and the face is all round the pole.
            const std::size_t next = (k + 1) % ring.size();
            std::vector<Vec2> way{ends[k]};
            if (const auto& last = own[k]) way.push_back(last->second);
            if (const auto& first = own[next]) way.push_back(first->first);
            way.push_back(starts[next]);
            for (std::size_t i = 0; i + 1 < way.size(); ++i) {
                // A jump that moves the outer parameter by a part of the face's extent adds as much
                // of the face: nothing where that is rounding.
                const double moves = alongV_ ? way[i + 1].x - way[i].x : way[i + 1].y - way[i].y;
                if (!(std::fabs(moves) > 1e-15 * outerExtent)) continue;
                Stretch jump;
                jump.from = way[i];
                jump.to = way[i + 1];
                jump.reference = reference;
                if (!addSpans(jump, 0.0, 1.0, problem)) return false;
            }
        }
        return true;
    }

    /// The point of @p s at @p t and its derivative in t; false (and why_) where a point of an
    /// edge cannot be put on the surface.
    ///
    /// @p strip, where wanted: what lies between an edge's fit and the meeting it is a fit of.
    bool at(const Stretch& s, double t, Vec2& uv, Vec2& d, Strip* strip = nullptr,
            double knots = 1.0) {
        if (s.edge != nullptr) {
            const geo::CurveDerivatives c = s.edge->derivatives(t);
            uv = marchAt(s, t);
            geo::SurfaceDerivatives here;
            if (!putOnSurface(*s.edgeOf, c.point, c.d1, uv, &d, &here)) return false;
            if (strip == nullptr) return true;
            strip->run = c.d1.length();
            strip->inward = (alongV_ ? here.dv : here.du).length();
            // A spline's direction is a difference of its points over the span between two knots.
            const double fast = alongV_ ? here.du.length() : here.dv.length();
            const double runs = std::fabs(alongV_ ? d.x : d.y);
            strip->rounding = std::min(runs, s.degree * grain_ * size_ / (knots * fast));
            if (s.meeting == nullptr) return true;
            // The fit's direction is known where the meeting's, of two surfaces that all but
            // touch, is not: it is the fit that is followed, as it runs on this surface, and the
            // strip up to the meeting, as thin as the fit is good, is taken along it.
            const Vec3 met = s.meeting->refined(t);
            surface_.evaluations += kMeetingEvaluations;
            strip->point = here.point;
            strip->area = (met - here.point).cross(here.du * d.x + here.dv * d.y);
            strip->normal = here.du.cross(here.dv);
            return true;
        }
        if (s.curve != nullptr) {
            uv = s.curve->evaluate(t) + s.shift;
            d = s.curve->derivative(t, 1);
        } else {
            uv = s.from + (s.to - s.from) * t;
            d = s.to - s.from;
        }
        if (strip != nullptr && rule_.kind == InnerRule::Kind::Spans) {
            const geo::SurfaceDerivatives here = surface_.derivativesAt(uv);
            strip->run = (here.du * d.x + here.dv * d.y).length();
            strip->inward = (alongV_ ? here.dv : here.du).length();
        }
        return true;
    }

    /// Whether the integral of term @p k is to be as good as is asked: of the coarse pass, which is
    /// for how much a shell encloses, that alone is wanted.
    bool isAsked(std::size_t k) const { return !coarse_ || k == 0; }

    /// Whether @p h's edge has an exact curve to integrate along, in the full pass.
    bool mayFollow(const HalfEdge& h) const { return !coarse_ && h.edge->exactCurve != nullptr; }

    /// Whether @p h's pcurve is fitted, not a closed form, and so integrated on its edge's exact
    /// curve instead: a B-spline pcurve on any surface but a plane (on a plane each is the exact
    /// image of its curve, as Line2D and Circle2D pcurves are everywhere; of an edge that is a fit
    /// itself, it is the fit's). An edge that stands off its surface by more than the resolution
    /// (its tolerance grown to cover a file's gap) is known only to that tolerance, which putting
    /// its points on the surface cannot remove, and where it runs along the surface's own edge its
    /// points would be put beyond it: it keeps its pcurve, fitted within its tolerance, and its
    /// uncertainty is added to the estimate (addUncertainty).
    bool isFitted(const HalfEdge& h) const {
        return (face_.exactSurface->kind() != geo::SurfaceKind::Plane ||
                h.edge->exactCurve->kind() == geo::CurveKind::Intersection) &&
               dynamic_cast<const geo::Nurbs2D*>(h.pcurve.get()) != nullptr;
    }

    /// Whether the edge whose march @p s holds lies on the surface to the resolution, at the
    /// march's points and halfway between.
    bool liesOnSurface(const Stretch& s) {
        const auto lies = [&](double t) {
            Vec2 uv = marchAt(s, t);
            geo::SurfaceDerivatives here;
            const Vec3 p = s.meeting != nullptr ? s.meeting->refined(t) : s.edge->evaluate(t);
            return putOnSurface(*s.edgeOf, p, Vec3{}, uv, nullptr, &here) &&
                   (here.point - p).length() <= tolerance_.linear;
        };
        for (std::size_t i = 0; i + 1 < s.march.size(); ++i) {
            if (!lies(s.march[i].t) || !lies(0.5 * (s.march[i].t + s.march[i + 1].t))) return false;
        }
        return lies(s.t1);
    }

    /// @p h's edge's exact curve as @p s: the parameters it runs between along @p h, and its march
    /// on the surface. That is the pcurve's own points, at its knots and halfway between, each with
    /// the edge's parameter nearest it: they stand close together wherever the edge's course turns
    /// sharply in (u, v), as beside a pole, however the two curves are parametrised. The first and
    /// the last are the edge's ends, put on the surface. False (and why_) where its curve is not
    /// finite.
    bool marchAlong(const HalfEdge& h, Stretch& s) {
        const topo::Edge& e = *h.edge;
        const bool along = e.halfEdge == &h;
        s.edge = e.exactCurve.get();
        s.edgeOf = &e;
        s.meeting = dynamic_cast<const geo::IntersectionCurve*>(s.edge);
        const geo::Curve3* const curve = s.meeting != nullptr ? s.meeting->fit().get() : s.edge;
        if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(curve)) {
            s.degree = spline->degree();
        }
        s.t0 = along ? e.curveStart : e.curveEnd;
        s.t1 = along ? e.curveEnd : e.curveStart;
        const double whole = h.pcurveEnd - h.pcurveStart;
        if (!std::isfinite(s.t0) || !std::isfinite(s.t1) || !std::isfinite(whole)) {
            why_ = "an edge of it has a range that is not finite";
            return false;
        }
        std::vector<double> knots = {h.pcurveStart};
        if (const auto* spline = dynamic_cast<const geo::Nurbs2D*>(h.pcurve.get())) {
            const double lo = std::min(h.pcurveStart, h.pcurveEnd);
            const double hi = std::max(h.pcurveStart, h.pcurveEnd);
            for (const double k : distinct(spline->curve().knots())) {
                if (k > lo && k < hi) knots.push_back(k);
            }
            if (h.pcurveEnd < h.pcurveStart) std::reverse(knots.begin() + 1, knots.end());
        }
        if (const std::size_t every = 1 + knots.size() / kMostMarchSpans; every > 1) {
            std::size_t kept = 0;
            for (std::size_t k = 0; k < knots.size(); k += every) knots[kept++] = knots[k];
            knots.resize(kept);
        }
        // A pcurve of no length has its two ends alone.
        if (whole != 0.0) knots.push_back(h.pcurveEnd);
        const int parts =
            std::max(2, kFewestMarchSteps / std::max(1, static_cast<int>(knots.size()) - 1));
        const auto uvAt = [&](double x) { return h.pcurve->evaluate(x) + s.shift; };
        s.march.clear();
        s.march.reserve(static_cast<std::size_t>(parts) * knots.size() + 2);
        Vec2 uv = uvAt(h.pcurveStart);
        if (!putOnSurface(e, s.edge->evaluate(s.t0), Vec3{}, uv, nullptr)) return false;
        s.march.push_back({s.t0, uv});
        const double way = s.t1 < s.t0 ? -1.0 : 1.0;
        const double allowed = tolerance_.effective(e.tolerance);
        double before = h.pcurveStart;  // where on the pcurve the march has come to
        double pace = whole != 0.0 ? (s.t1 - s.t0) / whole : 0.0;
        for (std::size_t k = 1; k < knots.size(); ++k) {
            for (int part = 1; part <= parts; ++part) {
                if (k + 1 == knots.size() && part == parts) break;  // its end
                const double x =
                    knots[k - 1] + (knots[k] - knots[k - 1]) * (static_cast<double>(part) / parts);
                const Vec2 here = uvAt(x);
                ++surface_.evaluations;
                const Vec3 p = face_.exactSurface->evaluate(here.x, here.y);
                const double last = s.march.back().t;
                // Most run in step; one that does not goes on from the last at the pace it came.
                double t = s.t0 + (s.t1 - s.t0) * ((x - h.pcurveStart) / whole);
                if (!((s.edge->evaluate(t) - p).length() <= allowed)) {
                    t = nearestOn(*s.edge, p, last + pace * (x - before), last, s.t1);
                }
                if (!((t - last) * way > 0.0 && (s.t1 - t) * way > 0.0)) continue;
                pace = (t - last) / (x - before);
                before = x;
                s.march.push_back({t, here});
            }
        }
        uv = uvAt(h.pcurveEnd);
        if (!putOnSurface(e, s.edge->evaluate(s.t1), Vec3{}, uv, nullptr)) return false;
        s.march.push_back({s.t1, uv});
        return true;
    }

    /// The parameter of @p curve between @p from and @p to nearest @p p, by Newton's method from
    /// @p t.
    static double nearestOn(const geo::Curve3& curve, const Vec3& p, double t, double from,
                            double to) {
        const double lo = std::min(from, to);
        const double hi = std::max(from, to);
        t = std::clamp(t, lo, hi);
        for (int i = 0; i < kNearestSteps; ++i) {
            const geo::CurveDerivatives d = curve.derivatives(t);
            const Vec3 r = d.point - p;
            double slope = d.d1.dot(d.d1) + r.dot(d.d2);
            if (!(slope > 0.0)) slope = d.d1.dot(d.d1);
            if (!(slope > 0.0)) break;
            const double next = std::clamp(t - r.dot(d.d1) / slope, lo, hi);
            if (next == t) break;
            t = next;
        }
        return t;
    }

    /// The march's (u, v) at the edge's parameter @p t, between its points.
    static Vec2 marchAt(const Stretch& s, double t) {
        const double way = s.t1 < s.t0 ? -1.0 : 1.0;
        const auto after =
            std::upper_bound(s.march.begin() + 1, s.march.end() - 1, t,
                             [way](double x, const Marched& m) { return x * way < m.t * way; });
        const Marched& b = *after;
        const Marched& a = *(after - 1);
        const double w = b.t == a.t ? 0.0 : std::clamp((t - a.t) / (b.t - a.t), 0.0, 1.0);
        return a.uv * (1.0 - w) + b.uv * w;
    }

    /// Steps from @p uv, with the surface there @p here and @p gap from it, to the point of the
    /// surface nearest @p p, as putOnSurface says.
    void settleOn(const Vec3& p, double allowed, Vec2& uv, geo::SurfaceDerivatives& here,
                  double& gap) {
        for (int step = 0; step < kInversionSteps && std::isfinite(gap); ++step) {
            const Vec3 r = here.point - p;
            Vec2 move = solveMetric(here, -here.du.dot(r), -here.dv.dot(r));
            // At a pole the point is there whatever the parameter that turns round it: the edge's
            // course says what it is, and rounding is not to move it.
            if (here.du.length() * wideU_ <= allowed) move.x = 0.0;
            if (here.dv.length() * wideV_ <= allowed) move.y = 0.0;
            const Vec2 next = surface_.withinDomain(uv + move);
            const geo::SurfaceDerivatives there = surface_.derivativesAt(next);
            const double nextGap = (there.point - p).length();
            // Beside the nearest point to one off the surface the distance is its own to rounding:
            // the last step is taken for where it goes, not for coming any nearer.
            if (!(nextGap <= gap + kMeets * size_)) break;
            const bool settled =
                !(nextGap < gap) || (here.du * move.x + here.dv * move.y).length() <= 1e-15 * size_;
            uv = next;
            here = there;
            gap = nextGap;
            if (settled) break;
        }
    }

    /// @p uv, moved by whole periods to the turn nearest @p to.
    Vec2 nearestTurn(Vec2 uv, const Vec2& to) const {
        const double u = topo::uPeriod(*face_.exactSurface);
        const double v = topo::vPeriod(*face_.exactSurface);
        if (u > 0.0) uv.x += std::round((to.x - uv.x) / u) * u;
        if (v > 0.0) uv.y += std::round((to.y - uv.y) / v) * v;
        return uv;
    }

    /// Puts @p p, a point of @p edge, on the surface: Gauss–Newton from @p uv, no step taken that
    /// leaves the surface farther, each solved on the surface's metric (solveMetric), and where
    /// that leaves it too far off, again from the surface's own search. With @p d,
    /// also how the nearest point's (u, v) moves as @p p moves by @p tangent; with @p found, the
    /// surface there. False (and why_) where the surface is not finite, or where the point is left
    /// farther off the surface than twice the edge's effective tolerance: an edge that lies on its
    /// surface is never that far, the reader having measured its gap at samples, which may read it
    /// short between them.
    bool putOnSurface(const topo::Edge& edge, const Vec3& p, const Vec3& tangent, Vec2& uv, Vec2* d,
                      geo::SurfaceDerivatives* found = nullptr) {
        const double allowed = 2.0 * tolerance_.effective(edge.tolerance);
        const Vec2 from = uv;
        geo::SurfaceDerivatives here = surface_.derivativesAt(uv);
        double gap = (here.point - p).length();
        settleOn(p, allowed, uv, here, gap);
        if (std::isfinite(gap) && gap > allowed) {
            // Beside a pole the edge may have gone half round it since the march's last point, and
            // the way to its other side leads over the pole, where no step leads on. The surface
            // is asked where the point is.
            surface_.evaluations += kSearchEvaluations;
            uv = nearestTurn(face_.exactSurface->invert(p), from);
            here = surface_.derivativesAt(uv);
            gap = (here.point - p).length();
            settleOn(p, allowed, uv, here, gap);
        }
        if (!std::isfinite(gap) || !finite(uv)) {
            why_ = notFiniteAt(uv);
            return false;
        }
        if (gap > allowed) {
            why_ = "a point of its edge " +
                   (edge.topoId.isValid() ? edge.topoId.tag() : std::to_string(edge.id)) +
                   " is left " + num(gap) + " off its surface, more than twice its tolerance (" +
                   num(allowed) + ")";
            return false;
        }
        if (d != nullptr) {
            *d = solveMetric(here, here.du.dot(tangent), here.dv.dot(tangent));
            if (gap > kMeets * size_) {
                // The nearest point of the surface to one off it moves by as much more or less as
                // the surface bends there.
                here = surface_.secondDerivativesAt(uv);
                const Vec3 r = here.point - p;
                const double uu = r.dot(here.duu);
                const double cross = r.dot(here.duv);
                const double vv = r.dot(here.dvv);
                *d = solveMetric(here, here.du.dot(tangent) - uu * d->x - cross * d->y,
                                 here.dv.dot(tangent) - cross * d->x - vv * d->y);
            }
            if (!finite(*d)) {
                why_ = notFiniteAt(uv);
                return false;
            }
        }
        if (found != nullptr) *found = here;
        return true;
    }

    /// The (x, y) with M (x, y) = (p, q), M the surface's metric at @p at ([S_u·S_u, S_u·S_v;
    /// S_u·S_v, S_v·S_v]). Solved exactly where M is well conditioned, whatever the proportions
    /// of u and v (an angle beside a length): no term may be biased by the other's scale. Where it
    /// is not (a pole or an apex, where S_u or S_v vanishes, or the two nearly parallel), each
    /// diagonal entry is held off zero by a millionth of a millionth of itself, and of the trace by
    /// 1e-30, so that a parameter that means nothing there takes no part.
    static Vec2 solveMetric(const geo::SurfaceDerivatives& at, double p, double q) {
        const double a = at.du.dot(at.du);
        const double b = at.du.dot(at.dv);
        const double c = at.dv.dot(at.dv);
        const double det = a * c - b * b;
        if (det > 1e-10 * a * c && det > 0.0) {
            return {(c * p - b * q) / det, (a * q - b * p) / det};
        }
        const double floor = 1e-30 * (a + c);
        const double ha = a + 1e-12 * a + floor;
        const double hc = c + 1e-12 * c + floor;
        const double held = ha * hc - b * b;
        if (!(held > 0.0)) return {};
        return {(hc * p - b * q) / held, (ha * q - b * p) / held};
    }

    /// What @p h's edge leaves uncertain of the face: an edge whose tolerance is beyond the
    /// resolution stands off its surface and keeps its pcurve, fitted to within that tolerance,
    /// so it bounds a region known only to that much, which no integration removes. Its
    /// tolerance, times the edge's length, times the largest of each integrand (over a unit
    /// normal) seen at five points along it, its ends among them, is added to the face's
    /// estimate: an estimate, as the largest is looked for, not found.
    ///
    /// The coarse pass integrates a fitted pcurve as it is, where the full one integrates its
    /// edge's exact curve, and the pcurve strays from that by up to the edge's tolerance, or the
    /// resolution it was fitted to: as much is added for it there.
    bool addUncertainty(const HalfEdge& h, const Vec2& shift) {
        const bool fittedAsItIs = coarse_ &&
                                  face_.exactSurface->kind() != geo::SurfaceKind::Plane &&
                                  dynamic_cast<const geo::Nurbs2D*>(h.pcurve.get()) != nullptr;
        const double tolerance =
            fittedAsItIs ? tolerance_.effective(h.edge->tolerance) : h.edge->tolerance;
        if (!fittedAsItIs && !(tolerance > tolerance_.linear)) return true;
        double length = 0.0;
        if (h.edge->exactCurve != nullptr) {
            const GaussRule& rule = gaussRule(16);
            const double half = 0.5 * (h.edge->curveEnd - h.edge->curveStart);
            const double mid = 0.5 * (h.edge->curveEnd + h.edge->curveStart);
            for (std::size_t i = 0; i < rule.nodes.size(); ++i) {
                length += std::fabs(half) * rule.weights[i] *
                          h.edge->exactCurve->derivatives(mid + half * rule.nodes[i]).d1.length();
            }
        } else {
            length = (h.next->origin->point - h.origin->point).length();
        }
        Terms most{};
        most[kArea] = 1.0;
        constexpr int kLooks = 5;
        for (int i = 0; i < kLooks; ++i) {
            const double f = static_cast<double>(i) / (kLooks - 1);
            const Vec2 uv =
                h.pcurve->evaluate(h.pcurveStart + (h.pcurveEnd - h.pcurveStart) * f) + shift;
            Terms t{};
            if (!surface_.terms(uv.x, uv.y, t)) {
                why_ = notFiniteAt(uv);
                return false;
            }
            if (!(t[kArea] > 0.0)) continue;
            for (std::size_t k = 0; k < kArea; ++k) {
                most[k] = std::max(most[k], std::fabs(t[k]) / t[kArea]);
            }
        }
        const double width = tolerance / size_ * (length / size_);
        if (!std::isfinite(width)) {
            why_ = "an edge of it has a tolerance or a length that is not finite";
            return false;
        }
        for (std::size_t k = 0; k < kTerms; ++k) boundary_[k] += width * most[k];
        return true;
    }

    /// Adds @p stretch from @p t0 to @p t1 (either way round) as its first spans: cut where the
    /// integrand is not smooth, at a B-spline pcurve's or edge curve's knots, and where a straight
    /// one crosses the surface's knots. A straight stretch along the inner direction moves the
    /// outer parameter not at all: its integrand is 0 throughout, and it is left out.
    bool addSpans(const Stretch& stretch, double t0, double t1, std::string& problem) {
        stretches_.push_back(stretch);
        const std::size_t index = stretches_.size() - 1;
        if (t0 == t1) return true;
        const double lo = std::min(t0, t1);
        const double hi = std::max(t0, t1);
        std::vector<double> cuts;
        const auto knotsOf = [&](const std::vector<double>& knots) {
            for (double k : distinct(knots)) {
                if (k > lo && k < hi) cuts.push_back(k);
            }
        };
        if (stretch.edge != nullptr) {
            const geo::Curve3* curve = stretch.edge;
            if (const auto* where = dynamic_cast<const geo::IntersectionCurve*>(curve)) {
                curve = where->fit().get();
            }
            if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(curve)) {
                knotsOf(spline->knots());
            }
        } else if (const auto* spline = dynamic_cast<const geo::Nurbs2D*>(stretch.curve)) {
            if (coarse_) {
                // Its pieces, not its knots: a fitted pcurve is smooth across its knots.
                const int pieces = std::min(
                    kCoarsePieces, static_cast<int>(distinct(spline->curve().knots()).size()) - 1);
                for (int i = 1; i < pieces; ++i) cuts.push_back(lo + (hi - lo) * i / pieces);
            } else {
                knotsOf(spline->curve().knots());
            }
        } else if (stretch.curve == nullptr ||
                   dynamic_cast<const geo::Line2D*>(stretch.curve) != nullptr) {
            Vec2 a;
            Vec2 b;
            Vec2 d;
            at(stretch, lo, a, d);
            if ((alongV_ ? d.x : d.y) == 0.0) return true;
            at(stretch, hi, b, d);
            if (surface_.nurbs() != nullptr) {
                const Breaks& uBreaks = alongV_ ? otherBreaks_ : rule_.breaks;
                const Breaks& vBreaks = alongV_ ? rule_.breaks : otherBreaks_;
                const auto crossings = [&](double from, double to, const Breaks& breaks) {
                    std::vector<double> values;
                    if (from == to) return true;
                    if (!breaks.between(std::min(from, to), std::max(from, to), kMaxStretches,
                                        values)) {
                        return false;
                    }
                    for (double v : values) {
                        cuts.push_back(lo + (hi - lo) * (v - from) / (to - from));
                    }
                    return true;
                };
                if (!crossings(a.x, b.x, uBreaks) || !crossings(a.y, b.y, vBreaks)) {
                    problem = "a stretch of its boundary crosses more than " +
                              std::to_string(kMaxStretches) +
                              " knots of its surface, or lies more than " + num(kMaxPeriods) +
                              " periods round it";
                    return false;
                }
            }
        }
        std::sort(cuts.begin(), cuts.end());
        if (pending_.size() + cuts.size() + 1 > mostStretches()) {
            problem = "its integral did not settle within " + std::to_string(mostStretches()) +
                      " stretches of its boundary";
            return false;
        }
        double from = lo;
        for (double cut : cuts) {
            if (cut > from && cut < hi) {
                pending_.push_back({index, from, cut, t1 < t0});
                from = cut;
            }
        }
        pending_.push_back({index, from, hi, t1 < t0});
        return true;
    }

    /// One piece of a B-spline's inner integral at @p across: by the 15-point Kronrod rule, or
    /// with @p coarse the 7-point one, its error by QUADPACK's estimate from the Gauss rule within
    /// it. Adds the integrals of the absolute values to @p magnitude.
    bool measurePiece(double across, bool coarse, InnerPiece& piece, Terms& magnitude) {
        if (surface_.evaluations >= budget_) {
            why_ = overBudget();
            return false;
        }
        const std::size_t centre = coarse ? 3 : 7;
        const double* nodes = coarse ? kKronrod7Nodes.data() : kKronrodNodes.data();
        const double* weights = coarse ? kKronrod7Weights.data() : kKronrodWeights.data();
        const double* gaussWeights = coarse ? kGauss3Weights.data() : kGaussWeights.data();
        const double half = 0.5 * (piece.b - piece.a);
        const double mid = 0.5 * (piece.a + piece.b);
        std::array<Terms, 15> f{};
        const std::size_t count = 2 * centre + 1;
        Terms kronrod{};
        Terms gauss{};
        Terms absolute{};
        double inward = 0.0;
        double outward = 0.0;
        for (std::size_t j = 0; j < count; ++j) {
            const std::size_t n = std::min(j, count - 1 - j);
            const double at = j < centre ? mid - half * nodes[n] : mid + half * nodes[n];
            if (!(alongV_ ? surface_.terms(across, at, f[j]) : surface_.terms(at, across, f[j]))) {
                why_ = notFiniteAt(alongV_ ? Vec2(across, at) : Vec2(at, across));
                return false;
            }
            const auto& [du, dv] = surface_.last;
            inward += weights[n] * (alongV_ ? dv : du).length();
            outward += weights[n] * (alongV_ ? du : dv).length();
            for (std::size_t k = 0; k < kTerms; ++k) {
                kronrod[k] += weights[n] * f[j][k];
                absolute[k] += weights[n] * std::fabs(f[j][k]);
                if (n % 2 == 1) gauss[k] += gaussWeights[n / 2] * f[j][k];
            }
        }
        // Each derivative is a difference of control points over a span of the knots its way.
        piece.noise = grain_ * half / size_ *
                      (inward / otherBreaks_.spanAt(across) + outward / rule_.breaks.spanAt(mid));
        piece.worst = 0.0;
        for (std::size_t k = 0; k < kTerms; ++k) {
            const double mean = 0.5 * kronrod[k];
            double spread = 0.0;
            for (std::size_t j = 0; j < count; ++j) {
                spread += weights[std::min(j, count - 1 - j)] * std::fabs(f[j][k] - mean);
            }
            spread *= half;
            double error = std::fabs((kronrod[k] - gauss[k]) * half);
            if (spread != 0.0 && error != 0.0) {
                error = spread * std::min(1.0, std::pow(200.0 * error / spread, 1.5));
            }
            piece.value[k] = kronrod[k] * half;
            piece.error[k] = error;
            if (isAsked(k)) piece.worst = std::max(piece.worst, error);
            magnitude[k] += absolute[k] * half;
        }
        return true;
    }

    /// A strip of a B-spline between two of its knots across the inner direction, with what the
    /// inner integrals come to from the first knot to each of the others along kStripLines lines
    /// that lie as Chebyshev's points do. They are smooth between: any other is read from those.
    struct StripSums {
        double a = 0.0;
        double b = 0.0;
        std::size_t asked = 0;  ///< how many integrals the first spans take in it
        bool isLaid = false;
        bool isUsed = false;          ///< whether what is read from it is as good as asked
        std::vector<Terms> sums;      ///< by line, and then by knot
        std::vector<double> reached;  ///< by knot: the least accuracy that would take what is read
        std::vector<Terms> off;       ///< by knot: how far what is read may be off

        /// Where line @p i lies, from -1 to 1.
        static double lineAt(double i) {
            return -std::cos(i * math::kPi / static_cast<double>(kStripLines - 1));
        }

        /// The integral at @p across from the first knot to knot @p k.
        void read(double across, std::size_t k, std::size_t knots, Terms& out) const {
            const double x = (2.0 * across - a - b) / (b - a);
            out.fill(0.0);
            double all = 0.0;
            for (std::size_t i = 0; i < kStripLines; ++i) {
                const Terms& line = sums[i * knots + k];
                const double by = x - lineAt(static_cast<double>(i));
                if (by == 0.0) {
                    out = line;
                    return;
                }
                const double half = i == 0 || i + 1 == kStripLines ? 0.5 : 1.0;
                const double weight = (i % 2 == 0 ? half : -half) / by;
                all += weight;
                for (std::size_t t = 0; t < kTerms; ++t) out[t] += weight * line[t];
            }
            for (double& each : out) each /= all;
        }
    };

    /// Lays out the strips of a B-spline whose border crosses many of its knots, and counts how
    /// many integrals its first spans take in each.
    void layStrips() {
        if (coarse_ || rule_.kind != InnerRule::Kind::Spans) return;
        double lo = std::numeric_limits<double>::infinity();
        double hi = -lo;
        double outerLo = lo;
        double outerHi = hi;
        std::vector<double> places;
        for (const Pending& p : pending_) {
            for (const double share : {0.1, 0.5, 0.9}) {
                const Stretch& s = stretches_[p.stretch];
                const double t = p.t0 + (p.t1 - p.t0) * share;
                const Vec2 uv = s.edge != nullptr    ? marchAt(s, t)
                                : s.curve != nullptr ? s.curve->evaluate(t) + s.shift
                                                     : s.from + (s.to - s.from) * t;
                if (!finite(uv)) return;
                places.push_back(alongV_ ? uv.x : uv.y);
                hi = std::max(hi, alongV_ ? uv.y : uv.x);
                lo = std::min(lo, s.reference);
            }
        }
        for (const double at : places) {
            outerLo = std::min(outerLo, at);
            outerHi = std::max(outerHi, at);
        }
        std::vector<double> across;
        if (!(lo < hi && outerLo < outerHi) ||
            !rule_.breaks.between(lo, hi, kMaxStretches, stripKnots_) ||
            !otherBreaks_.between(outerLo, outerHi, kMaxStretches, across) ||
            stripKnots_.size() <= kWorthReading) {
            stripKnots_.clear();
            return;
        }
        across.insert(across.begin(), outerLo);
        across.push_back(outerHi);
        for (std::size_t i = 0; i + 1 < across.size(); ++i) {
            strips_.emplace_back();
            strips_.back().a = across[i];
            strips_.back().b = across[i + 1];
        }
        for (const double at : places) {
            if (StripSums* strip = stripAt(at)) strip->asked += 5;
        }
    }

    /// The strip that @p across is in; null where it is in none.
    StripSums* stripAt(double across) {
        const auto after =
            std::upper_bound(strips_.begin(), strips_.end(), across,
                             [](double at, const StripSums& strip) { return at < strip.a; });
        if (after == strips_.begin() || !(across <= (after - 1)->b)) return nullptr;
        return &*(after - 1);
    }

    /// What the inner integrals at @p across come to from the first of stripKnots_ to each of the
    /// others, into @p sums, and how far each may be off into @p off. With @p noises, also what the
    /// surface's rounding leaves uncertain of each.
    bool sumsAlong(double across, std::vector<Terms>& sums, std::vector<Terms>& off,
                   std::vector<double>* noises = nullptr) {
        Terms sum{};
        Terms error{};
        double noise = 0.0;
        sums.push_back(sum);
        off.push_back(error);
        if (noises != nullptr) noises->push_back(noise);
        for (std::size_t k = 0; k + 1 < stripKnots_.size(); ++k) {
            const Terms held = sum;
            firsts_.assign(1, {stripKnots_[k], stripKnots_[k + 1]});
            if (!piecesOf(across, held, 1.0, sum, error, &noise)) return false;
            sums.push_back(sum);
            off.push_back(error);
            if (noises != nullptr) noises->push_back(noise);
        }
        return true;
    }

    /// Takes the integrals along @p strip's lines, and tells by two more, between two of those in
    /// the middle and at its end, how far off what is read from them is.
    bool lay(StripSums& strip) {
        strip.isLaid = true;
        const std::size_t knots = stripKnots_.size();
        if (kept_ + kStripLines * knots > kMostKept) return true;
        kept_ += kStripLines * knots;
        const auto acrossAt = [&](double line) {
            return 0.5 * (strip.a + strip.b) + 0.5 * (strip.b - strip.a) * StripSums::lineAt(line);
        };
        std::vector<Terms> off;
        for (std::size_t i = 0; i < kStripLines; ++i) {
            if (!sumsAlong(acrossAt(static_cast<double>(i)), strip.sums, off)) return false;
        }
        strip.off.assign(knots, Terms{});
        for (std::size_t i = 0; i < off.size(); ++i) {
            Terms& most = strip.off[i % knots];
            for (std::size_t t = 0; t < kTerms; ++t) most[t] = std::max(most[t], off[i][t]);
        }
        const double allowed = std::max(kInnerShare * accuracy_, kLeastError);
        strip.reached.assign(knots, 0.0);
        strip.isUsed = true;
        for (const double line : {0.5, 0.5 * static_cast<double>(kStripLines - 1)}) {
            const double across = acrossAt(line);
            std::vector<Terms> fresh;
            std::vector<double> noise;
            off.clear();
            if (!sumsAlong(across, fresh, off, &noise)) return false;
            for (std::size_t k = 0; k < knots; ++k) {
                Terms read{};
                strip.read(across, k, knots, read);
                double miss = 0.0;
                double size = 0.0;
                for (std::size_t t = 0; t < kTerms; ++t) {
                    const double by = std::fabs(read[t] - fresh[k][t]);
                    strip.off[k][t] = std::max(strip.off[k][t], by);
                    miss = std::max(miss, by);
                    size = std::max(size, std::fabs(fresh[k][t]));
                }
                if (miss > std::max(kLeastError * size, noise[k])) {
                    strip.reached[k] = std::max(strip.reached[k], miss / (kInnerShare * size));
                }
                if (!(miss <= std::max(allowed * size, noise[k]))) strip.isUsed = false;
            }
        }
        if (!strip.isUsed) {
            kept_ -= kStripLines * knots;
            strip.sums = {};
        }
        return true;
    }

    /// A B-spline's inner integral at @p across from @p lo to @p hi, between the breaks_ of its
    /// knots, signed by @p sign into @p out. What is left uncertain of it goes to @p off.
    bool spansOf(double across, double lo, double hi, double sign, Terms& out, Terms& off) {
        // What is read from a strip's sums, from one of its knots to another; none where both are
        // at the end.
        double readFrom = hi;
        double readTo = hi;
        Terms held{};
        const auto first = std::lower_bound(stripKnots_.begin(), stripKnots_.end(), lo);
        const auto last = std::upper_bound(stripKnots_.begin(), stripKnots_.end(), hi);
        if (last - first > static_cast<std::ptrdiff_t>(kWorthReading)) {
            StripSums* strip = stripAt(across);
            if (strip != nullptr && strip->asked >= kWorthAStrip) {
                if (!strip->isLaid && !lay(*strip)) return false;
                if (strip->isUsed) {
                    const auto from = static_cast<std::size_t>(first - stripKnots_.begin());
                    const auto to = static_cast<std::size_t>(last - stripKnots_.begin()) - 1;
                    readFrom = stripKnots_[from];
                    readTo = stripKnots_[to];
                    Terms before{};
                    strip->read(across, from, stripKnots_.size(), before);
                    strip->read(across, to, stripKnots_.size(), held);
                    for (std::size_t k = 0; k < kTerms; ++k) {
                        held[k] -= before[k];
                        out[k] += sign * held[k];
                        off[k] += strip->off[from][k] + strip->off[to][k];
                    }
                    innerReached_ =
                        std::max({innerReached_, strip->reached[from], strip->reached[to]});
                }
            }
        }
        firsts_.clear();
        for (const auto& [a, b] : {std::pair(lo, readFrom), std::pair(readTo, hi)}) {
            double from = a;
            for (const double knot : breaks_) {
                if (!(knot > a && knot < b)) continue;
                firsts_.emplace_back(from, knot);
                from = knot;
            }
            if (b > from) firsts_.emplace_back(from, b);
        }
        return piecesOf(across, held, sign, out, off);
    }

    /// Adds the inner integral at @p across over firsts_, signed by @p sign, to @p out: the piece
    /// whose two rules differ most is halved until all of them differ by less than the face's
    /// integral is to be out by, of which @p held is the rest, or by no more than the surface's
    /// rounding leaves of it: on a face as thin as a millionth of its solid that is far more, and
    /// measure() counts it. What is left of the difference goes to @p off, and with @p noises that
    /// rounding is added to it.
    bool piecesOf(double across, const Terms& held, double sign, Terms& out, Terms& off,
                  double* noises = nullptr) {
        pieces_.clear();
        Terms magnitude = held;
        for (double& x : magnitude) x = std::fabs(x);
        double noise = 0.0;
        for (const auto& [a, b] : firsts_) {
            InnerPiece piece;
            piece.a = a;
            piece.b = b;
            if (!measurePiece(across, rule_.coarse, piece, magnitude)) return false;
            noise += piece.noise;
            pieces_.push_back(piece);
        }
        if (noises != nullptr) *noises += noise;
        const double size = *std::max_element(magnitude.begin(), magnitude.end());
        const double allowed = std::max(
            std::max(kInnerShare * (coarse_ ? kCoarseAccuracy : accuracy_), kLeastError) * size,
            noise);
        for (int halving = 0; halving < kMostInnerHalvings; ++halving) {
            double total = 0.0;
            std::size_t worst = 0;
            for (std::size_t i = 0; i < pieces_.size(); ++i) {
                total += pieces_[i].worst;
                if (pieces_[i].worst > pieces_[worst].worst) worst = i;
            }
            if (total <= allowed) {
                if (total > std::max(kLeastError * size, noise)) {
                    innerReached_ = std::max(innerReached_, total / (kInnerShare * size));
                }
                break;
            }
            const InnerPiece whole = pieces_[worst];
            const double mid = 0.5 * (whole.a + whole.b);
            if (!(mid > whole.a && mid < whole.b)) break;
            Terms unused{};
            InnerPiece left;
            left.a = whole.a;
            left.b = mid;
            InnerPiece right;
            right.a = mid;
            right.b = whole.b;
            if (!measurePiece(across, false, left, unused) ||
                !measurePiece(across, false, right, unused)) {
                return false;
            }
            pieces_[worst] = left;
            pieces_.push_back(right);
        }
        for (const InnerPiece& piece : pieces_) {
            for (std::size_t k = 0; k < kTerms; ++k) {
                out[k] += sign * piece.value[k];
                off[k] += piece.error[k];
            }
        }
        return true;
    }

    /// The integral from the loop's reference to (u, v) along the inner direction, into @p out,
    /// and into @p off how far it may be out.
    bool inner(const Vec2& uv, double reference, Terms& out, Terms& off) {
        out.fill(0.0);
        off.fill(0.0);
        const double to = alongV_ ? uv.y : uv.x;
        const double across = alongV_ ? uv.x : uv.y;
        if (to == reference) return true;
        const double lo = std::min(reference, to);
        const double hi = std::max(reference, to);
        const double sign = to < reference ? -1.0 : 1.0;
        bool ok = true;
        const auto add = [&](double a, double b, int points) {
            if (!ok) return;
            if (surface_.evaluations >= budget_) {
                why_ = overBudget();
                ok = false;
                return;
            }
            const GaussRule& rule = gaussRule(points);
            const double half = 0.5 * (b - a);
            const double mid = 0.5 * (a + b);
            Terms t{};
            for (std::size_t i = 0; i < rule.nodes.size(); ++i) {
                const double s = mid + half * rule.nodes[i];
                if (!(alongV_ ? surface_.terms(across, s, t) : surface_.terms(s, across, t))) {
                    why_ = notFiniteAt(alongV_ ? Vec2(across, s) : Vec2(s, across));
                    ok = false;
                    return;
                }
                for (std::size_t k = 0; k < kTerms; ++k) {
                    out[k] += sign * half * rule.weights[i] * t[k];
                }
            }
        };
        const auto tooFar = [&] {
            why_ = "a stretch of its boundary lies more than " + num(kMaxPeriods) +
                   " periods round its surface";
            return false;
        };
        switch (rule_.kind) {
            case InnerRule::Kind::Polynomial: {
                double from = lo;
                for (double b : rule_.breaks.knots) {
                    if (b > from && b < hi) {
                        add(from, b, rule_.points);
                        from = b;
                    }
                }
                add(from, hi, rule_.points);
                break;
            }
            case InnerRule::Kind::Angle: {
                const double length = hi - lo;
                if (!(length <= kMaxPeriods * math::kTwoPi)) return tooFar();
                const auto& spans = angleSpans();
                const int pieces = static_cast<int>(std::ceil(length / spans[kMaxGaussPoints]));
                const double piece = length / pieces;
                int points = 1;
                while (points < kMaxGaussPoints &&
                       spans[static_cast<std::size_t>(points)] < piece) {
                    ++points;
                }
                for (int i = 0; i < pieces && ok; ++i) {
                    add(lo + piece * i, i + 1 == pieces ? hi : lo + piece * (i + 1), points);
                }
                break;
            }
            case InnerRule::Kind::Spans: {
                breaks_.clear();
                if (!rule_.breaks.between(lo, hi, kMaxStretches, breaks_)) {
                    why_ = "a stretch of its boundary lies more than " + num(kMaxPeriods) +
                           " periods round its surface, or across more than " +
                           std::to_string(kMaxStretches) + " of its knots";
                    return false;
                }
                return spansOf(across, lo, hi, sign, out, off);
            }
        }
        return ok;
    }

    /// The coarse pass's estimate of span @p s: the 7-point Kronrod rule, and as its error the
    /// difference from the embedded 3-point Gauss rule's (the Gauss rule's error, far more than
    /// the Kronrod rule's own).
    bool measureCoarse(Span& s) {
        const Stretch& stretch = stretches_[s.stretch];
        const double half = 0.5 * (s.t1 - s.t0);
        const double centre = 0.5 * (s.t0 + s.t1);
        Terms kronrod{};
        Terms gauss{};
        Terms absolute{};
        Terms missed{};  // by the inner integrals
        for (std::size_t j = 0; j < 7; ++j) {
            // Nodes -x0, -x1, -x2, 0, x2, x1, x0: the middle is j = 3.
            const std::size_t n = j < 4 ? j : 6 - j;
            const double x = j < 3 ? -kKronrod7Nodes[n] : (j == 3 ? 0.0 : kKronrod7Nodes[n]);
            const double t = centre + half * x;
            Vec2 uv;
            Vec2 d;
            if (!at(stretch, t, uv, d)) return false;
            const double multiplier = alongV_ ? -d.x : d.y;
            if (!finite(uv) || !std::isfinite(multiplier)) {
                why_ = notFiniteAt(uv);
                return false;
            }
            if (multiplier == 0.0) continue;
            Terms g{};
            Terms off{};
            if (!inner(uv, stretch.reference, g, off)) return false;
            const double gaussWeight =
                n == 1 ? kGauss3Weights[0] : (n == 3 ? kGauss3Weights[1] : 0);
            for (std::size_t k = 0; k < kTerms; ++k) {
                const double f = g[k] * multiplier;
                kronrod[k] += kKronrod7Weights[n] * f;
                gauss[k] += gaussWeight * f;
                absolute[k] += kKronrod7Weights[n] * std::fabs(f);
                missed[k] += kKronrod7Weights[n] * off[k] * std::fabs(multiplier);
            }
        }
        const double width = std::fabs(half);
        s.worst = 0.0;
        for (std::size_t k = 0; k < kTerms; ++k) {
            s.value[k] = kronrod[k] * half;
            s.rounding[k] = (grain_ * absolute[kArea] + missed[k]) * width;
            s.error[k] = std::fabs((kronrod[k] - gauss[k]) * half) + s.rounding[k] +
                         kLeastError * absolute[k] * width;
            s.magnitude[k] = absolute[k] * width;
            if (isAsked(k)) s.worst = std::max(s.worst, s.error[k] - s.rounding[k]);
        }
        if (!std::isfinite(s.worst)) {
            why_ = "its integral is not finite";
            return false;
        }
        return true;
    }

    /// Whether what is integrated along @p s is a polynomial of degree 4: across a plane it is one
    /// of 3, and @p s is a straight line.
    bool isStraight(const Stretch& s) const {
        return face_.exactSurface->kind() == geo::SurfaceKind::Plane && s.edge == nullptr &&
               (s.curve == nullptr || dynamic_cast<const geo::Line2D*>(s.curve) != nullptr);
    }

    /// The integral over span @p s of a plane's straight side (isStraight), by the 3-point Gauss
    /// rule: exact, but for rounding.
    bool measureStraight(Span& s) {
        const Stretch& stretch = stretches_[s.stretch];
        const GaussRule& rule = gaussRule(3);
        const double half = 0.5 * (s.t1 - s.t0);
        const double centre = 0.5 * (s.t0 + s.t1);
        Terms sum{};
        Terms absolute{};
        for (std::size_t i = 0; i < rule.nodes.size(); ++i) {
            Vec2 uv;
            Vec2 d;
            if (!at(stretch, centre + half * rule.nodes[i], uv, d)) return false;
            const double multiplier = alongV_ ? -d.x : d.y;
            if (!finite(uv) || !std::isfinite(multiplier)) {
                why_ = notFiniteAt(uv);
                return false;
            }
            if (multiplier == 0.0) continue;
            Terms g{};
            Terms off{};
            if (!inner(uv, stretch.reference, g, off)) return false;
            for (std::size_t k = 0; k < kTerms; ++k) {
                const double f = rule.weights[i] * g[k] * multiplier;
                sum[k] += f;
                absolute[k] += std::fabs(f);
            }
        }
        const double width = std::fabs(half);
        s.worst = 0.0;
        for (std::size_t k = 0; k < kTerms; ++k) {
            s.value[k] = sum[k] * half;
            s.magnitude[k] = absolute[k] * width;
            s.rounding[k] = grain_ * absolute[kArea] * width;
            s.error[k] = std::max(kLeastError * s.magnitude[k], s.rounding[k]);
            if (isAsked(k)) s.worst = std::max(s.worst, s.error[k] - s.rounding[k]);
        }
        if (!std::isfinite(s.worst)) {
            why_ = "its integral is not finite";
            return false;
        }
        return true;
    }

    /// The 15-point Gauss–Kronrod estimate of span @p s, with QUADPACK's error estimate.
    bool measure(Span& s) {
        if (isStraight(stretches_[s.stretch])) return measureStraight(s);
        if (coarse_) return measureCoarse(s);
        const Stretch& stretch = stretches_[s.stretch];
        const double half = 0.5 * (s.t1 - s.t0);
        const double centre = 0.5 * (s.t0 + s.t1);
        std::array<Terms, 15> f{};
        double length = 0.0;  // of the edge, where it is that or a B-spline's that is followed
        double inward = 0.0;  // of the lines to it, by how much of the span of its knots it runs
        Terms rounding{};
        Terms missed{};  // by the inner integrals
        for (std::size_t j = 0; j < 15; ++j) {
            const double x = j < 8 ? -kKronrodNodes[j] : kKronrodNodes[14 - j];
            const double t = centre + half * x;
            Vec2 uv;
            Vec2 d;
            Strip strip;
            if (!at(stretch, t, uv, d, &strip, s.knots)) return false;
            const double multiplier = alongV_ ? -d.x : d.y;
            if (!finite(uv) || !std::isfinite(multiplier)) {
                why_ = notFiniteAt(uv);
                return false;
            }
            f[j].fill(0.0);
            const double weight = kKronrodWeights[std::min(j, 14 - j)] * std::fabs(half);
            length += weight * strip.run;
            if (stretch.meeting != nullptr) {
                surface_.stripTerms(strip.point, strip.area, strip.normal, f[j]);
                for (std::size_t k = 0; k < kTerms; ++k) s.strip[k] += weight * std::fabs(f[j][k]);
            }
            if (multiplier == 0.0) continue;
            if (rule_.kind == InnerRule::Kind::Spans) {
                inward += weight * std::fabs(multiplier) * strip.inward *
                          std::fabs((alongV_ ? uv.y : uv.x) - stretch.reference) /
                          otherBreaks_.spanAt(alongV_ ? uv.x : uv.y);
            }
            Terms g{};
            Terms off{};
            if (!inner(uv, stretch.reference, g, off)) return false;
            for (std::size_t k = 0; k < kTerms; ++k) {
                f[j][k] += g[k] * multiplier;
                missed[k] += weight * off[k] * std::fabs(multiplier);
                rounding[k] += weight * strip.rounding * std::fabs(g[k]);
            }
        }
        // Points moved by their rounding move each integral by that over the area it is taken over,
        // and an edge's by that along its length. So do a B-spline's control points, whose
        // differences its derivatives are: on a face far narrower than it is long they leave more
        // of its area uncertain, whichever way it is narrow, than its own points do.
        double over = 0.0;
        for (std::size_t j = 0; j < 15; ++j) {
            over += kKronrodWeights[std::min(j, 14 - j)] * std::fabs(f[j][kArea] * half);
        }
        for (double& x : rounding) x += grain_ * (over + (length + inward) / size_);
        // f[j] at -x_j for j < 8 (j = 7 the middle), at +x_(14-j) for j > 7.
        s.worst = 0.0;
        for (std::size_t k = 0; k < kTerms; ++k) {
            const double fc = f[7][k];
            double kronrod = fc * kKronrodWeights[7];
            double gauss = fc * kGaussWeights[3];
            double absolute = std::fabs(kronrod);
            for (std::size_t j = 0; j < 7; ++j) {
                const double a = f[j][k];
                const double b = f[14 - j][k];
                kronrod += kKronrodWeights[j] * (a + b);
                absolute += kKronrodWeights[j] * (std::fabs(a) + std::fabs(b));
                if (j % 2 == 1) gauss += kGaussWeights[j / 2] * (a + b);
            }
            const double mean = 0.5 * kronrod;
            double spread = kKronrodWeights[7] * std::fabs(fc - mean);
            for (std::size_t j = 0; j < 7; ++j) {
                spread += kKronrodWeights[j] *
                          (std::fabs(f[j][k] - mean) + std::fabs(f[14 - j][k] - mean));
            }
            const double width = std::fabs(half);
            const double difference = std::fabs((kronrod - gauss) * half);
            double error = difference;
            spread *= width;
            absolute *= width;
            // Two rules that differ by no more than the points' rounding do not differ.
            if (spread != 0.0 && error > rounding[k]) {
                error = spread * std::min(1.0, std::pow(200.0 * error / spread, 1.5));
            }
            // That allows far more than they differ by, for what they both miss of a smooth
            // integrand: one no more than the strip, which rounding may make rough, is the strip's.
            if (difference <= s.strip[k]) error = std::min(error, s.strip[k]);
            error = std::max(error, kLeastError * absolute);
            s.value[k] = kronrod * half;
            s.error[k] = std::max(error, rounding[k]) + missed[k];
            s.rounding[k] = rounding[k] + missed[k];
            s.missed[k] = missed[k];
            s.magnitude[k] = absolute;
            s.worst = std::max(s.worst, s.error[k] - s.rounding[k]);
        }
        if (!std::isfinite(s.worst)) {
            why_ = "its integral is not finite";
            return false;
        }
        return true;
    }

    std::string notFiniteAt(const Vec2& uv) const {
        return "its surface or a pcurve is not finite at (u, v) = (" + num(uv.x) + ", " +
               num(uv.y) + ")";
    }

    /// The evaluations a B-spline face of the knots @p inner and @p outer may make
    /// (faceEvaluationBudget of its spans).
    static std::size_t budgetFor(const Breaks& inner, const Breaks& outer) {
        const auto spans = [](const Breaks& b) {
            return b.knots.size() > 1 ? static_cast<double>(b.knots.size() - 1) : 1.0;
        };
        return faceEvaluationBudget(spans(inner) * spans(outer));
    }

    /// How many stretches its boundary may be cut into, with the edges of it met so far.
    std::size_t mostStretches() const {
        return kMaxStretches + kStretchesOfAnEdge * stretches_.size();
    }

    std::string overBudget() const {
        return "its integral did not settle within " + std::to_string(budget_) +
               " evaluations of its surface";
    }

    /// Whether the solid's faces have spent @p share times what they may between them.
    bool solidSpent(double share) const {
        return static_cast<double>(work_.spent) + static_cast<double>(surface_.evaluations) >=
               share * static_cast<double>(work_.most);
    }

    std::string solidOverBudget() const {
        return "the solid's integrals did not settle within " + std::to_string(work_.most) +
               " evaluations of its surfaces";
    }

    bool stopped() const {
        return cancelled_ != nullptr && cancelled_->load(std::memory_order_relaxed);
    }

    /// The boundary integral, refined where its error is largest until it is within
    /// kRelativeAccuracy of the face's size or a budget is spent.
    void integrate(FaceResult& result) {
        const auto worse = [](const Span& a, const Span& b) { return a.worst < b.worst; };
        Terms value{};
        Terms error{};
        Terms magnitude{};
        Terms lost{};  // the part of the error that no refining lessens
        const auto take = [&](Span& s) {
            const bool idle = s.idle >= kMaxIdle;
            for (std::size_t k = 0; k < kTerms; ++k) {
                value[k] += s.value[k];
                error[k] += s.error[k];
                magnitude[k] += s.magnitude[k];
                lost[k] += idle ? s.error[k] : s.rounding[k];
            }
            if (idle) s.worst = 0.0;
            spans_.push_back(s);
            std::push_heap(spans_.begin(), spans_.end(), worse);
        };
        const auto failed = [&] { result.problem = why_; };
        for (std::size_t i = 0; i < pending_.size(); ++i) {
            if ((i & 63U) == 63U && stopped()) {
                result.problem = "stopped";
                return;
            }
            // Every face is looked at once, though the faces before it have spent all there is; as
            // much again is all that may take.
            if (solidSpent(work_.stopsShort ? 2.0 : 1.0)) {
                result.problem = solidOverBudget();
                return;
            }
            const Pending& p = pending_[i];
            Span s;
            s.stretch = p.stretch;
            s.t0 = p.reversed ? p.t1 : p.t0;
            s.t1 = p.reversed ? p.t0 : p.t1;
            s.knots = p.t1 - p.t0;
            if (!measure(s)) return failed();
            take(s);
        }
        const auto settled = [&] {
            const double size = *std::max_element(magnitude.begin(), magnitude.end());
            double worst = 0.0;
            for (std::size_t k = 0; k < kTerms; ++k) {
                if (isAsked(k)) worst = std::max(worst, error[k] - lost[k]);
            }
            if (!(worst <= (coarse_ ? kCoarseAccuracy : accuracy_) * size)) return false;
            result.reached = std::max(innerReached_, size > 0.0 ? worst / size : 0.0);
            return true;
        };
        std::size_t rounds = 0;
        while (!settled()) {
            if ((++rounds & 63U) == 0 && stopped()) {
                result.problem = "stopped";
                return;
            }
            const auto unsettled = [&](const std::string& why) {
                const double size = *std::max_element(magnitude.begin(), magnitude.end());
                const double worst = *std::max_element(error.begin(), error.end());
                result.problem = "its integral did not settle " + why + " (estimated error " +
                                 num(worst / size) + " of its size)";
            };
            if (solidSpent(1.0)) {
                if (!work_.stopsShort) return unsettled("within what its solid may take");
                work_.stopped = true;
                break;
            }
            if (spans_.size() >= mostStretches()) {
                return unsettled("within " + std::to_string(mostStretches()) +
                                 " stretches of its boundary");
            }
            std::pop_heap(spans_.begin(), spans_.end(), worse);
            const Span worst = spans_.back();
            if (worst.halvings >= kMaxHalvings) {
                return unsettled("with a stretch of its boundary halved " +
                                 std::to_string(kMaxHalvings) + " times");
            }
            spans_.pop_back();
            for (std::size_t k = 0; k < kTerms; ++k) {
                value[k] -= worst.value[k];
                error[k] -= worst.error[k];
                magnitude[k] -= worst.magnitude[k];
                lost[k] -= worst.rounding[k];
            }
            const double mid = 0.5 * (worst.t0 + worst.t1);
            Span left;
            left.stretch = worst.stretch;
            left.t0 = worst.t0;
            left.t1 = mid;
            left.knots = worst.knots;
            left.halvings = worst.halvings + 1;
            Span right = left;
            right.t0 = mid;
            right.t1 = worst.t1;
            if (!measure(left) || !measure(right)) return failed();
            const bool gained = left.worst + right.worst < 0.25 * worst.worst;
            left.idle = right.idle = worst.idle + (!gained && worst.ofTheStrip() ? 1 : 0);
            take(left);
            take(right);
        }
        // The sums afresh, free of what taking spans out and in left of rounding.
        result.flux.fill(0.0);
        result.error.fill(0.0);
        result.lost.fill(0.0);
        for (const Span& s : spans_) {
            for (std::size_t k = 0; k < kTerms; ++k) {
                result.flux[k] += s.value[k];
                result.error[k] += s.error[k];
                result.lost[k] += (s.idle >= kMaxIdle ? s.error[k] : s.rounding[k]) - s.missed[k];
            }
        }
        // The loops run as the face's sense says (checked), so the line integrals are the
        // region's integrals signed by `sense_`: the volume terms' flux is signed by `reversed`
        // as well, which is the same sign, and the area is the region's.
        result.flux[kArea] *= sense_;
        std::vector<int> pieces(stretches_.size(), 0);
        for (const Span& sp : spans_) ++pieces[sp.stretch];
        result.pieces = pieces.empty() ? 0 : *std::max_element(pieces.begin(), pieces.end());
    }

    struct Pending {
        std::size_t stretch;
        double t0;
        double t1;
        bool reversed;  ///< the stretch runs from t1 to t0
    };

    const Face& face_;
    const topo::Wire* only_ = nullptr;  ///< the one of its loops that is wanted; null for all
    FaceSurface surface_;
    const math::ModelTolerance& tolerance_;
    double size_;
    double grain_;  ///< the points' rounding, divided by the size
    double accuracy_;
    Work& work_;
    const std::atomic<bool>* cancelled_;
    bool coarse_ = false;
    double wideU_;  ///< how far the surface's parameters range (infinite on a cylinder's axis)
    double wideV_;
    Terms boundary_{};
    InnerRule rule_;
    Breaks otherBreaks_;  ///< a B-spline's knots in the outer direction
    bool alongV_ = false;
    double sense_ = 1.0;  ///< which way round its outer loop runs
    std::vector<Stretch> stretches_;
    std::vector<Pending> pending_;
    std::vector<Span> spans_;
    std::vector<double> breaks_;
    std::vector<InnerPiece> pieces_;
    std::vector<std::pair<double, double>> firsts_;  ///< what pieces_ start from
    std::vector<double> stripKnots_;  ///< the inner direction's, that the strips' sums are to
    std::vector<StripSums> strips_;   ///< in order
    std::size_t kept_ = 0;            ///< how many sums they hold
    double innerReached_ = 0.0;  ///< the least accuracy that would have asked no more of any inner
                                 ///< integral
    std::string why_;            ///< why measure() or inner() failed
    std::size_t budget_ = kMaxEvaluations;  ///< the evaluations of its surface it may make
};

/// The steps along each edge whose ends the box a solid is in is told by.
constexpr int kBoxSteps = 16;

/// The centre of the box round the solid's live vertices and exact edges: the point moments are
/// taken from. A disc has its one vertex on its rim, and what its faces' borders miss each other by
/// counts as many times as they are far from here.
Vec3 middleOf(const topo::Solid& solid) {
    math::BoundingBox box;
    const auto include = [&](const Vec3& p) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) box.expand(p);
    };
    for (const auto& v : solid.vertices()) {
        if (v.alive) include(v.point);
    }
    for (const topo::Edge& e : solid.edges()) {
        if (!e.alive || e.exactCurve == nullptr) continue;
        for (int k = 0; k <= kBoxSteps; ++k) {
            include(
                e.exactCurve->evaluate(e.curveStart + (e.curveEnd - e.curveStart) * k / kBoxSteps));
        }
    }
    return box.isValid() ? box.center() : Vec3{};
}

/// A solid that stands far from the origin for its size, moved to stand at it, and how far off its
/// coordinates may be.
struct Moved {
    std::unique_ptr<topo::Solid> solid;  ///< null where it stands near enough as it is
    double off = 0.0;                    ///< for being rounded where it stood
};

/// How many units in the last place a solid's faces may be off where it was made: what was cut
/// there has been rounded more than once.
constexpr double kRoundings = 4.0;

/// @p solid, of @p size about @p origin, moved so that its origin is there.
Moved broughtNear(const topo::Solid& solid, const Vec3& origin, double size) {
    if (!(std::max({std::fabs(origin.x), std::fabs(origin.y), std::fabs(origin.z)}) >
          kFar * size)) {
        return {};
    }
    Moved out;
    out.solid = Pattern::transformed(solid, math::Mat4::translation(-origin));
    out.off = kRoundings * lastPlace(origin, size);
    return out;
}

/// How long the live edges of @p solid's exact faces are, each once for each face it bounds: to a
/// tenth or so.
double boundaryLength(const topo::Solid& solid) {
    constexpr int kChords = 4;
    double length = 0.0;
    for (const topo::Edge& e : solid.edges()) {
        if (!e.alive || e.exactCurve == nullptr) continue;
        Vec3 before = e.exactCurve->evaluate(e.curveStart);
        for (int k = 1; k <= kChords; ++k) {
            const double part = static_cast<double>(k) / kChords;
            const Vec3 at =
                e.exactCurve->evaluate(e.curveStart + part * (e.curveEnd - e.curveStart));
            length += 2.0 * (at - before).length();
            before = at;
        }
    }
    return length;
}

/// The powers of the size each integral scales by (volume 3, first moments 4, second 5, area
/// 2), and the factors Measures::sums hold them by (finish() divides them out).
constexpr std::array<int, kTerms> kPowers = {3, 4, 4, 4, 5, 5, 5, 5, 5, 5, 2};
constexpr std::array<double, 10> kSumFactors = {6, 24, 24, 24, 60, 60, 60, 120, 120, 120};

ExactMeasure notValid(double density, std::string problem) {
    ExactMeasure out;
    out.properties.density = density;
    out.properties.problem = std::move(problem);
    return out;
}

/// One pass over the solid's faces, each exact one integrated to @p accuracy of its own size.
struct Pass {
    Measures measures;
    double volumeError = 0.0;  ///< the quadrature's, in the volume's units
    double areaError = 0.0;
    double volumeLost = 0.0;  ///< the part of those that no finer pass lessens
    double areaLost = 0.0;
    double volumeBoundary = 0.0;  ///< what the edges' tolerances leave uncertain
    double areaBoundary = 0.0;
    std::string problem;
};

/// How far @p s strays from a plane, where it is flat within @p within: 0 for a plane; for a
/// B-spline whose control points all lie within that of one plane (a bilinear patch, as
/// Horizon's writer wrote flat faces before the exact kernel), the farthest of them. Nullopt
/// where it is not flat.
std::optional<double> flatness(const geo::Surface& s, double within) {
    if (s.kind() == geo::SurfaceKind::Plane) return 0.0;
    const auto* nurbs = dynamic_cast<const geo::NurbsSurface*>(&s);
    if (nurbs == nullptr || nurbs->controlPoints().empty() ||
        nurbs->controlPoints().front().empty()) {
        return std::nullopt;
    }
    const auto& net = nurbs->controlPoints();
    // The plane of its net's four corners (Newell's normal round them).
    const Vec3 corners[4] = {net.front().front(), net.back().front(), net.back().back(),
                             net.front().back()};
    Vec3 normal;
    Vec3 middle;
    for (int i = 0; i < 4; ++i) {
        const Vec3& a = corners[i];
        const Vec3& b = corners[(i + 1) % 4];
        normal = normal + Vec3((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x),
                               (a.x - b.x) * (a.y + b.y));
        middle = middle + a * 0.25;
    }
    const double length = normal.length();
    if (!(length > 0.0) || !std::isfinite(length)) return std::nullopt;
    const Vec3 unit = normal * (1.0 / length);
    double farthest = 0.0;
    for (const auto& row : net) {
        for (const Vec3& p : row) farthest = std::max(farthest, std::fabs((p - middle).dot(unit)));
    }
    if (!(farthest <= within)) return std::nullopt;
    return farthest;
}

/// How far @p face strays from a polygon, where it is one: flat within @p within (flatness),
/// and bounded by straight edges alone (a line, or a degree-1 B-spline of two points), so that
/// the polygon formulas give its share, within that much times its area. Nullopt otherwise.
std::optional<double> polygonal(const Face& face, double within) {
    if (face.exactSurface == nullptr) return std::nullopt;
    const std::optional<double> strays = flatness(*face.exactSurface, within);
    if (!strays) return std::nullopt;
    std::vector<const topo::Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    for (const topo::Wire* wire : wires) {
        std::vector<const HalfEdge*> ring;
        if (wire == nullptr || !topo::loopHalfEdges(face, *wire, ring)) {
            return std::nullopt;
        }
        for (const HalfEdge* h : ring) {
            const geo::Curve3* c = h->edge != nullptr ? h->edge->exactCurve.get() : nullptr;
            const auto* spline = dynamic_cast<const geo::NurbsCurve*>(c);
            const bool straight = c != nullptr && (c->kind() == geo::CurveKind::Line ||
                                                   (spline != nullptr && spline->degree() == 1 &&
                                                    spline->controlPoints().size() == 2));
            if (!straight) return std::nullopt;
        }
    }
    return strays;
}

/// Adds @p face, which polygonal() has for one, to @p sums by the polygon formulas, and gives its
/// area. Its loops are cut in fans from one point of it, whose triangles count for and against as
/// they turn, so that they come to the face within its loops wherever the point is.
double addPolygon(Measures& sums, const Face& face) {
    const Vec3 hub = face.outerLoop->halfEdge->origin->point;
    Vec3 twiceArea;
    std::vector<const topo::Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    for (const topo::Wire* wire : wires) {
        const HalfEdge* h = wire->halfEdge;
        do {
            const Vec3& from = h->origin->point;
            const Vec3& to = h->next->origin->point;
            sums.addVolume(hub - sums.origin, from - sums.origin, to - sums.origin);
            twiceArea = twiceArea + (from - hub).cross(to - hub);
            h = h->next;
        } while (h != wire->halfEdge);
    }
    const double area = 0.5 * twiceArea.length();
    sums.area += area;
    return area;
}

/// Adds @p face to @p pass, integrated to @p accuracy of its own size about @p pass's origin. With
/// @p coarse, by FaceIntegral's coarse pass, and one that is a polygon (polygonal) by the polygon
/// formulas, which are exact for it.
/// False, with the pass's problem said, where the face cannot be integrated or @p cancelled is
/// set. What it comes to is kept in @p known, and taken from there where a pass before came as
/// close.
bool addFace(Pass& pass, const Face& face, double size, const math::ModelTolerance& tolerance,
             double accuracy, Work& work, const std::atomic<bool>* cancelled, bool coarse = false,
             FaceResult* known = nullptr, const topo::Wire* only = nullptr) {
    if (cancelled != nullptr && cancelled->load(std::memory_order_relaxed)) {
        pass.problem = "stopped";
        return false;
    }
    if (!face.alive) return true;
    const Vec3& origin = pass.measures.origin;
    if (const auto strays = coarse ? polygonal(face, tolerance.linear) : std::nullopt) {
        // Exact for a plane; a patch flat only within its strays is off by that times its area,
        // at most, and rounding.
        const double before = pass.measures.sums[0];
        const double area = addPolygon(pass.measures, face);
        pass.volumeError += *strays * area + 64.0 * std::numeric_limits<double>::epsilon() *
                                                 std::fabs(pass.measures.sums[0] - before) / 6.0;
        return true;
    }
    if (!face.exactSurface) {
        pass.problem = nameOf(face) + ": it has no exact surface";
        return false;
    }
    FaceResult fresh;
    FaceResult& r = known != nullptr ? *known : fresh;
    if (!(r.reached <= accuracy)) {
        r = FaceIntegral(face, origin, size, tolerance, accuracy, work, cancelled, coarse, only)
                .run();
    }
    if (!r.problem.empty()) {
        pass.problem = nameOf(face) + ": " + r.problem;
        return false;
    }
    for (std::size_t k = 0; k < 10; ++k) {
        pass.measures.sums[k] += r.flux[k] * std::pow(size, kPowers[k]) * kSumFactors[k];
    }
    pass.measures.area += r.flux[kArea] * size * size;
    pass.volumeError += r.error[0] * size * size * size;
    pass.areaError += r.error[kArea] * size * size;
    pass.volumeLost += r.lost[0] * size * size * size;
    pass.areaLost += r.lost[kArea] * size * size;
    pass.volumeBoundary += r.boundary[0] * size * size * size;
    pass.areaBoundary += r.boundary[kArea] * size * size;
    return true;
}

/// @p known holds what each face came to in the pass before, and does in this one.
Pass integrateFaces(const topo::Solid& solid, const Vec3& origin, double size,
                    const math::ModelTolerance& tolerance, double accuracy, Work& work,
                    const std::atomic<bool>* cancelled, std::vector<FaceResult>& known) {
    Pass pass;
    pass.measures.origin = origin;
    known.resize(solid.faces().size());
    std::size_t i = 0;
    for (const auto& face : solid.faces()) {
        if (!addFace(pass, face, size, tolerance, accuracy, work, cancelled, false, &known[i++])) {
            return pass;
        }
    }
    return pass;
}

/// Whether every sum is a number: a part so large that its moments pass the largest double is
/// not measured to infinities.
bool allFinite(const Measures& m) {
    return std::isfinite(m.area) &&
           std::all_of(m.sums.begin(), m.sums.end(), [](double x) { return std::isfinite(x); });
}

ExactMeasure measure(const topo::Solid& solid, const Material* material,
                     const std::atomic<bool>* cancelled, double target, std::size_t most) {
    const double density = material ? material->density : 1.0;
    const double size = topo::exactExtent(solid);
    if (!(size > 0.0) || !std::isfinite(size)) {
        return notValid(density, "the solid has no size to measure");
    }
    const Vec3 middle = middleOf(solid);
    const math::ModelTolerance tolerance = topo::exactTolerance(solid);
    const Moved moved = broughtNear(solid, middle, size);
    const topo::Solid& near = moved.solid != nullptr ? *moved.solid : solid;
    const Vec3 origin = moved.solid != nullptr ? Vec3{} : middle;

    // The quadrature's estimate relative to the volume and the area, the larger.
    const auto relative = [](const Pass& p, double volumeError, double areaError) {
        const double volume = std::fabs(p.measures.sums[0]) / 6.0;
        const double area = p.measures.area;
        return std::max(volume > 0.0 ? volumeError / volume : 0.0,
                        area > 0.0 ? areaError / area : 0.0);
    };
    Work work;
    work.most = most;
    std::vector<FaceResult> known;
    Pass pass =
        integrateFaces(near, origin, size, tolerance, kRelativeAccuracy, work, cancelled, known);
    if (!pass.problem.empty()) return notValid(density, pass.problem);
    // A face's estimate is relative to its own size; summed over faces far larger than the
    // volume they bound (a thin wall) it may still exceed the target. Taken again as much
    // tighter as that needs, to the floor (and, still short of the target above it, once more
    // at the floor): the last pass's estimate is what is said. A tighter pass that does not
    // settle (a budget spent) leaves the one before it, valid, its estimate as it was: asking for
    // more never makes a measured solid unmeasured. Where the estimate is still above the target
    // with every face at the floor, the result says where it stops, rather than leaving it to
    // read as near the request.
    // What is left is rounding where that is above the target by itself and all but the whole of
    // the estimate: no finer pass brings it nearer.
    const double lost = relative(pass, pass.volumeLost, pass.areaLost);
    bool atFloor =  // the pass whose estimate is said took every face to the floor, or as good as
        lost > target && relative(pass, pass.volumeError, pass.areaError) <= kAllLost * lost;
    bool kept = false;          // the last tighter pass settled, and is the one said
    bool spent = work.stopped;  // no more could be taken of it
    work.stopsShort = false;
    const auto tighten = [&](double accuracy) {
        Pass tighter =
            integrateFaces(near, origin, size, tolerance, accuracy, work, cancelled, known);
        if (cancelled != nullptr && cancelled->load(std::memory_order_relaxed)) return false;
        kept = tighter.problem.empty();
        if (kept) {
            pass = std::move(tighter);
            atFloor = !(accuracy > kFinestAccuracy);
        } else if (work.spent >= work.most) {
            spent = true;
        }
        return true;
    };
    const double quadrature = relative(pass, pass.volumeError, pass.areaError);
    if (!spent && !atFloor && quadrature > 0.5 * target && std::isfinite(quadrature)) {
        const double accuracy =
            std::max(kFinestAccuracy, kRelativeAccuracy * 0.25 * target / quadrature);
        if (accuracy < kRelativeAccuracy) {
            if (!tighten(accuracy)) return notValid(density, "stopped");
            if (kept && !atFloor && relative(pass, pass.volumeError, pass.areaError) > target &&
                !tighten(kFinestAccuracy)) {
                return notValid(density, "stopped");
            }
        }
    }
    const bool stopsShort =
        (atFloor || spent) && relative(pass, pass.volumeError, pass.areaError) > target;

    ExactMeasure out;
    if (!allFinite(pass.measures)) return notValid(density, "its mass properties are not finite");
    // Each face is signed by its own sense, so a void subtracts; the solid as a whole may face in,
    // and finish() normalises that sign.
    if (pass.measures.sums[0] == 0.0) return notValid(density, "its faces enclose no volume");
    if (moved.solid != nullptr) {
        pass.measures.origin = middle;
        pass.volumeBoundary += moved.off * pass.measures.area;
        pass.areaBoundary += moved.off * boundaryLength(near);
    }
    out.properties = finish(pass.measures, density);
    if (!out.properties.valid) {
        if (out.properties.problem.empty()) out.properties.problem = "its faces enclose no volume";
        return out;
    }
    out.properties.estimatedError =
        relative(pass, pass.volumeError + pass.volumeBoundary, pass.areaError + pass.areaBoundary);
    out.evaluations = work.spent;
    if (stopsShort) {
        out.properties.note = "its error estimate stops at " + num(out.properties.estimatedError);
        if (spent) {
            out.properties.note +=
                ", as far as " + std::to_string(work.most) + " evaluations of its surfaces took it";
        }
    }
    return out;
}

}  // namespace

std::size_t faceEvaluationBudget(double spans) {
    const double share = spans / kBudgetSpans;
    if (!(share > 1.0)) return kMaxEvaluations;  // a NaN too
    const double budget = static_cast<double>(kMaxEvaluations) * share;
    if (!(budget < static_cast<double>(kMostEvaluations))) return kMostEvaluations;
    return static_cast<std::size_t>(budget);
}

ShellVolumes measureShellVolumes(const topo::Solid& solid, bool coarse,
                                 const std::atomic<bool>* cancelled,
                                 const std::vector<bool>& which) {
    ShellVolumes out;
    try {
        const double size = topo::exactExtent(solid);
        if (!(size > 0.0) || !std::isfinite(size)) {
            out.problem = "the solid has no size to measure";
            return out;
        }
        const Vec3 middle = middleOf(solid);
        const math::ModelTolerance tolerance = topo::exactTolerance(solid);
        const Moved moved = coarse ? Moved{} : broughtNear(solid, middle, size);
        const topo::Solid& near = moved.solid != nullptr ? *moved.solid : solid;
        const Vec3 origin = moved.solid != nullptr ? Vec3{} : middle;
        Work work;
        std::size_t index = 0;
        for (const auto& shell : near.shells()) {
            if (!which.empty() && (index >= which.size() || !which[index])) {
                // Not asked for: no volume, and no bound on it.
                ++index;
                out.volumes.push_back(0.0);
                out.errors.push_back(std::numeric_limits<double>::infinity());
                continue;
            }
            ++index;
            Pass pass;
            pass.measures.origin = origin;
            for (const Face* face : shell.faces) {
                if (face == nullptr) continue;
                if (!addFace(pass, *face, size, tolerance, kRelativeAccuracy, work, cancelled,
                             coarse)) {
                    out.problem = pass.problem;
                    out.volumes.clear();
                    out.errors.clear();
                    return out;
                }
            }
            // The sums hold six times the volume (kSumFactors).
            const double volume = pass.measures.sums[0] / kSumFactors[0];
            const double error =
                pass.volumeError + pass.volumeBoundary + moved.off * pass.measures.area;
            if (!std::isfinite(volume) || !std::isfinite(error)) {
                out.problem = "a shell's volume is not finite";
                out.volumes.clear();
                out.errors.clear();
                return out;
            }
            out.volumes.push_back(volume);
            out.errors.push_back(error);
        }
    } catch (const std::exception& e) {
        out.volumes.clear();
        out.errors.clear();
        out.problem = std::string("the solid could not be measured: ") + e.what();
    } catch (...) {
        out.volumes.clear();
        out.errors.clear();
        out.problem = "the solid could not be measured: an unknown fault";
    }
    return out;
}

namespace {

/// What a loop of a face is: the surface it is on, and its course round what the surface's normal
/// has on its left.
struct Round {
    /// A half-edge's course and its edge's, from one parameter to another, one way or the other.
    using Side = std::tuple<const geo::Curve2D*, const geo::Curve3*, double, double, bool>;

    const geo::Surface* surface = nullptr;
    std::vector<Side> sides;

    bool operator<(const Round& other) const {
        return std::tie(surface, sides) < std::tie(other.surface, other.sides);
    }
};

/// Nothing where the loop @p wire of @p face has no such course.
std::optional<Round> roundOf(const Face& face, const topo::Wire& wire) {
    Round round;
    round.surface = face.exactSurface.get();
    std::vector<const HalfEdge*> ring;
    if (round.surface == nullptr || wire.halfEdge == nullptr ||
        !topo::loopHalfEdges(face, wire, ring)) {
        return std::nullopt;
    }
    for (const HalfEdge* h : ring) {
        if (h->pcurve == nullptr || h->edge == nullptr) return std::nullopt;
        const auto [low, high] = std::minmax(h->pcurveStart, h->pcurveEnd);
        round.sides.emplace_back(h->pcurve.get(), h->edge->exactCurve.get(), low, high,
                                 (h->pcurveStart < h->pcurveEnd) != face.reversed);
    }
    std::sort(round.sides.begin(), round.sides.end());
    return round;
}

/// What rounding leaves uncertain of a volume, for each unit of it.
constexpr double kVolumeRounding = 1e-12;

/// How many times what one solid far from the origin is off by two may differ by that are to have
/// an edge in common: where their faces all but touch, it is off along them by more than the faces
/// are, and by something else in each.
constexpr double kApartFar = 6.0;

VolumeSum sumOrThrow(const std::vector<Counted>& solids) {
    VolumeSum sum;
    if (solids.empty()) return sum;
    const double size = topo::exactExtent(*solids.front().solid);
    const Vec3 origin = middleOf(*solids.front().solid);
    if (std::max({std::fabs(origin.x), std::fabs(origin.y), std::fabs(origin.z)}) > kFar * size) {
        // Each is moved to be measured, and then no two have a face in common.
        for (const Counted& each : solids) {
            const ExactMeasure all =
                measure(*each.solid, nullptr, nullptr, 1e-10, kMostSolidEvaluations);
            if (!all.properties.valid) {
                sum.problem = all.properties.problem;
                return sum;
            }
            sum.volume += each.times * all.properties.volume;
            sum.error += std::fabs(each.times) *
                         ((kApartFar * all.properties.estimatedError + kVolumeRounding) *
                              all.properties.volume +
                          each.off * all.properties.surfaceArea);
        }
        return sum;
    }

    /// A loop of a face, how many times its share of what is behind that counts, and how far the
    /// face may stand off in all.
    struct Share {
        const Face* face;
        const topo::Wire* loop;  ///< null for the whole of a face that has none
        double times, off;
    };
    std::vector<Share> shares;
    std::map<Round, std::size_t> seen;
    for (const Counted& each : solids) {
        for (const Face& face : each.solid->faces()) {
            if (!face.alive) continue;
            const double off = std::fabs(each.times) * each.off;
            std::vector<const topo::Wire*> loops{face.outerLoop};
            loops.insert(loops.end(), face.innerLoops.begin(), face.innerLoops.end());
            if (std::find(loops.begin(), loops.end(), nullptr) != loops.end()) loops = {nullptr};
            for (const topo::Wire* loop : loops) {
                std::optional<Round> round =
                    loop != nullptr ? roundOf(face, *loop) : std::optional<Round>();
                if (round) {
                    const auto [at, fresh] = seen.emplace(*std::move(round), shares.size());
                    if (!fresh) {
                        Share& share = shares[at->second];
                        share.times +=
                            share.face->reversed == face.reversed ? each.times : -each.times;
                        share.off += off;
                        continue;
                    }
                }
                shares.push_back({&face, loop, each.times, off});
            }
        }
    }
    const math::ModelTolerance tolerance = topo::exactTolerance(*solids.front().solid);
    Work work;
    for (const Share& share : shares) {
        if (share.times == 0.0) continue;
        Pass pass;
        pass.measures.origin = origin;
        if (!addFace(pass, *share.face, size, tolerance, kRelativeAccuracy, work, nullptr, false,
                     nullptr, share.loop)) {
            sum.problem = pass.problem;
            return sum;
        }
        const double volume = pass.measures.sums[0] / kSumFactors[0];
        sum.volume += share.times * volume;
        sum.error += std::fabs(share.times) * (pass.volumeError + pass.volumeBoundary +
                                               kVolumeRounding * std::fabs(volume)) +
                     share.off * std::fabs(pass.measures.area);
    }
    if (!std::isfinite(sum.volume) || !std::isfinite(sum.error)) sum.problem = "it is not finite";
    return sum;
}

}  // namespace

VolumeSum sumOfVolumes(const std::vector<Counted>& solids) {
    VolumeSum sum;
    try {
        return sumOrThrow(solids);
    } catch (const std::exception& e) {
        sum.problem = std::string("the solids could not be measured: ") + e.what();
    } catch (...) {
        sum.problem = "the solids could not be measured: an unknown fault";
    }
    return sum;
}

std::optional<double> exactArea(const topo::Face& face) {
    const math::BoundingBox around = exact::boundsOf(face);
    if (!around.isValid()) return std::nullopt;
    const double size = (around.max() - around.min()).length();
    if (!(size > 0.0) || !std::isfinite(size)) return std::nullopt;
    const auto within = [&](const math::ModelTolerance& tolerance) -> std::optional<double> {
        Pass pass;
        pass.measures.origin = around.center();
        Work work;
        try {
            if (!addFace(pass, face, size, tolerance, kRelativeAccuracy, work, nullptr)) {
                return std::nullopt;
            }
        } catch (const std::exception&) {
            return std::nullopt;
        }
        return pass.measures.area;
    };
    // Its loops close within the resolution of its solid, which is coarser than its own.
    std::optional<double> area = within(math::ModelTolerance::forExtent(size));
    if (!area && face.shell != nullptr && face.shell->solid != nullptr) {
        area = within(topo::exactTolerance(*face.shell->solid));
    }
    return area;
}

ExactMeasure measureExact(const topo::Solid& solid, const Material* material,
                          const std::atomic<bool>* cancelled, double tolerance, std::size_t most) {
    const double density = material ? material->density : 1.0;
    try {
        return measure(solid, material, cancelled, tolerance, most);
    } catch (const std::exception& e) {
        return notValid(density, std::string("the solid could not be measured: ") + e.what());
    } catch (...) {
        return notValid(density, "the solid could not be measured: an unknown fault");
    }
}

}  // namespace hz::model::detail
