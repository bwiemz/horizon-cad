#pragma once

// Mass properties of a solid with exact faces (stage 2 of the exact kernel), integrated on each
// face's own surface over its own region in (u, v): no mesh is made for them. Private to the
// modeling library; MassPropertiesCalculator::compute and computeIdeal measure such a solid
// through it.

#include <atomic>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/Solid.h"

namespace hz::model::detail {

/// What measureExact gives.
struct ExactMeasure {
    /// Not valid, with its problem said, when a face could not be integrated, the faces enclose
    /// no volume or one that is not finite, or the request was stopped.
    MassProperties properties;
    /// The error the integration estimates, relative: the larger of the volume's and the area's.
    double estimatedError = 0.0;
    /// The live faces with no exact surface, by logical name, each once: summed by the polygon
    /// formulas, as modelled.
    std::vector<std::string> plainFaces;
    /// The most pieces one stretch of a face's boundary was integrated in.
    int pieces = 0;
    /// "its error estimate stops at <e>" (e the estimated error) where the quadrature's estimate
    /// is above the tolerance asked for with every face taken as far as Gauss–Kronrod's floor: no
    /// finer request brings it nearer. The same, and that the work was spent, where the solid's
    /// ceiling on it stopped it. Empty otherwise.
    std::string note;
    /// The evaluations of its surfaces it took.
    std::size_t evaluations = 0;
};

/// The most evaluations of its surfaces one solid's integrals are refined with, all its faces and
/// passes together: twice what any one face may take, some three hundred times what the heaviest
/// part of the STEP corpus does, and half a minute's work at most, optimized.
inline constexpr std::size_t kMostSolidEvaluations = 200'000'000;

/// The mass properties of @p solid, which has exact faces (topo::hasExactFaces).
///
/// By the divergence theorem each of the ten volume integrals {1, x, y, z, x², y², z², xy, yz,
/// zx} is a sum over the faces of an integral over the face's trimmed region R, in its unwrapped
/// parameters (topo::unwrapLoop), of g(S) · (S_u × S_v)_k, signed by the face's `reversed`; the
/// area is the same integral of |S_u × S_v|. By Green's theorem each reduces to a line integral
/// along the face's boundary of G(u, v) = ∫ g from a reference parameter to u, taken by
/// Gauss–Legendre between the surface's knots (in u, or in v where that is cheaper: a cylinder's
/// or a cone's axis); the line integral is adaptive Gauss–Kronrod (15 points), to 1e-11 of the
/// face. Where the estimate summed over the faces is still above @p tolerance relative to the
/// volume or the area (a thin wall), the faces that are not yet good enough for it are taken again
/// as much tighter as that needs, as far as Gauss–Kronrod's floor, or until all that is left of it
/// is what no finer pass lessens; an estimate still above it there says so (ExactMeasure::note).
/// Across a B-spline of many spans, the integrals from knot to knot are taken along a few lines of
/// each of its strips, and the others' read from those where that is as good.
///
/// The boundary is each half-edge's pcurve where that is a closed form (a line, a circle, any
/// B-spline on a plane); a fitted pcurve is replaced by its edge's exact curve, integrated in its
/// own parameter, each point put on the surface by Newton from a march along the edge started
/// from the pcurve, so a face bounded by closed forms is exact even where its pcurves are not.
/// An edge that is itself a fit of where two surfaces meet (geo::IntersectionCurve) stands off
/// both by up to what it was fitted within: the strip of the face between it and the meeting,
/// found from it at each point (IntersectionCurve::refined), is integrated along with it, so what
/// it was fitted within does not show in the result.
/// The jump from one stretch's end to the next one's start is a straight stretch of the
/// boundary: rounding on most surfaces, a run along the pole or the apex where a pcurve meets one.
/// An edge whose tolerance is beyond the resolution is followed the same way on a surface it lies
/// on; on one it stands off it bounds a region known only to that tolerance: the estimate adds that
/// width times the edge's length times the integrands' size along it. Faces with no exact surface
/// are summed by the polygon formulas. Each face is signed by its own sense, so a void subtracts
/// and a mirror image measures as its original; a solid whose every face faces in measures as the
/// solid they bound, its sign normalised as the polygon formulas' is (detail::finish).
///
/// A face that cannot be integrated (no loop, a half-edge with no pcurve, a loop that winds round
/// its surface or runs against the face's sense, a value that is not finite, an integral that
/// does not settle within its budget of evaluations, stretches or subdivisions: four million
/// evaluations of its surface for a face of up to 64 knot spans, proportionally more for a
/// B-spline face of more, whose every integral crosses its knots, and never more than a hundred
/// million, faceEvaluationBudget) leaves the result not valid, its problem "<face>: <why>"; so do
/// sums that are not finite. Nothing throws.
/// @p cancelled, when set, stops it between faces and within one, and the result is not valid.
///
/// All its faces together are refined with @p most evaluations of their surfaces: once they are
/// spent each face is integrated once over, as its boundary's own pieces cut it, and refined no
/// more. The estimate is what that comes to, and the note says so. A solid that has not had that
/// once over within twice @p most is not measured.
ExactMeasure measureExact(const topo::Solid& solid, const Material* material,
                          const std::atomic<bool>* cancelled, double tolerance = 1e-10,
                          std::size_t most = kMostSolidEvaluations);

/// The evaluations of its surface one face whose surface has @p spans knot spans (u spans times v
/// spans; 1 for an analytic surface) may make before its integral is said not to settle: four
/// million for up to 64 spans, in proportion beyond, and never more than a hundred million, which
/// bounds the work one untrusted face can ask for however many spans its file gives it.
std::size_t faceEvaluationBudget(double spans);

/// What measureShellVolumes gives: each shell's signed volume and the estimate of its error, in
/// the solid's shell order, or why there are none.
struct ShellVolumes {
    std::vector<double> volumes;
    std::vector<double> errors;
    std::string problem;
};

/// The volume each of @p solid's shells encloses, signed by which way its faces face, as
/// measureExact sums it but shell by shell and not normalised, with its estimated error (the
/// quadrature's, and what edges standing off their surfaces leave uncertain). With @p coarse,
/// each exact face is integrated to a ten-thousandth of its size by a lower-order rule on fewer
/// stretches, its pcurves as they are (FaceIntegral's coarse pass: several times cheaper, enough
/// to tell a sign beyond its estimate), and a flat one bounded by straight edges by the polygon
/// formulas; otherwise as measureExact integrates it. Each other face by its polygons. A shell
/// whose faces face out of what it encloses is positive; one facing into it (a void's) is negative.
/// Empty, with the problem said, where a face cannot be integrated, a sum is not finite, or @p
/// cancelled is set. With @p which (by shell index), only the shells it marks are measured; each
/// other is given volume 0 and an infinite error. Nothing throws.
ShellVolumes measureShellVolumes(const topo::Solid& solid, bool coarse,
                                 const std::atomic<bool>* cancelled,
                                 const std::vector<bool>& which = {});

/// A solid, and how many times what it holds is counted: less than none where it is taken off.
struct Counted {
    const topo::Solid* solid = nullptr;
    double times = 1.0;
    double off = 0.0;  ///< how far its faces may stand off where they are meant to be
};

/// What sumOfVolumes gives.
struct VolumeSum {
    double volume = 0.0;
    /// How far off that may be: by the quadrature's estimate, by what the edges' tolerances and
    /// the faces' leave uncertain, and by rounding.
    double error = 0.0;
    std::string problem;  ///< why there is none; empty where there is
};

/// The volumes of @p solids, all with exact faces that face out of them, summed as often as each
/// counts. A face that several have, on the one surface within the one border, is integrated once,
/// and not at all where it cancels: what an operation left as it was takes no time in what it
/// changed. Nothing throws.
VolumeSum sumOfVolumes(const std::vector<Counted>& solids);

/// The area of @p face, which has an exact surface, as measureExact() integrates it, to a billionth
/// of it; nullopt where it cannot be integrated.
std::optional<double> exactArea(const topo::Face& face);

}  // namespace hz::model::detail
