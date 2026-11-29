# Exact Kernel, Stage 4 (Exact Intersection) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An intersection library, `geo::intersect`. It covers surface/surface, curve/surface and curve/curve, in 3D and in a surface's parameters. Each result gives its points, curves and overlaps with their measured tolerances. Closed forms cover the analytic pairs. Marching covers the rest, through singular and touching points. Property tests and a fuzzer pin it all. This is a library only: nothing in the application calls it until stage 5's Booleans.

**Architecture:**
- **One entry point per pair of kinds.** Each takes the operands with a parameter box (a face's (u, v) bounds, or an edge's range) and the part's `ModelTolerance`.
- **Closed forms first.** Pairs that have one:
  - a plane with anything;
  - coaxial surfaces of revolution and two spheres, via their meridians;
  - parallel cylinders;
  - a line, circle or ellipse with any analytic surface, via its implicit equation.
- **The general path takes the rest:**
  - subdivide both operands (each sub-box made exact by `toNurbs`) until no closed loop can hide in a pair;
  - seed from the pairs' edges;
  - march on the true surfaces;
  - fit each branch into an `IntersectionCurve`, which keeps both surfaces so it can be refined.
- **Singular and touching points** are found where the normals are parallel, then classified by second-order contact.
- **The closed forms are the general path's oracle.** With `Options::closedForms = false`, every closed-form case also runs through the general path, and the two must agree.

**Tech Stack:** C++20, CMake (preset `linux-system-qt` locally), GoogleTest, libFuzzer (CI).

**Spec:** `docs/superpowers/specs/2026-11-24-exact-kernel-design.md`. This plan covers stage 4 ("Exact intersection") and stage 1's stage 4 item. Stage 3's rulings are in `docs/superpowers/notes/2026-11-26-exact-kernel-stage3-rulings.md`. The spec's "Left to the builder" leaves the library's data structures, step control and closed-form derivations open. This plan decides them where a task's tests depend on them, and leaves the rest to the implementer.

## Global Constraints

- C++20, in-house, GPL-3.0-or-later; no new third-party geometry library (spec: Constraints).
- Every CI gate stays green on the PR:
  - GCC 11, MSVC and Apple clang (libc++) builds;
  - ASan (`-Werror`) and TSan;
  - clang-tidy-15 (`--checks='-*,bugprone-*,performance-*'` with ci.yml's backlog exclusions);
  - clang-format-15 over `src` and `tests`;
  - coverage and fuzzing;
  - the OpenCASCADE STEP interop job.
- clang 15 rejects a structured binding named inside a lambda. Never capture or use one there; use `.first`/`.second` or named locals.
- No local `const` returned by value (CI's `performance-no-automatic-move`). No gtest macro as the unbraced body of an `if` (GCC 11's `-Werror=dangling-else`). Never clang-format a `CMakeLists.txt`.
- **Library only.** Nothing outside `src/geometry`, `src/math` and `tests` changes, with two exceptions:
  - Task 1 changes the four switches on `CurveKind` and the STEP writer's curve chain, so they accept `IntersectionCurve`;
  - Task 10 changes ci.yml's fuzz lists.
  No user-visible behaviour changes.
- **`hz_geometry` links only `Horizon::Math`.** The library never includes topology or modeling headers.
- **The kernel holds no global mutable state.** Intersections run on workers, so concurrent calls are safe (pinned under TSan, Task 10).
- **Deterministic.** The same inputs give the same results in the same order on every platform. Results never come from the iteration order of an unordered container, and nothing is random. Stage 5 names edges from them.
- **Tolerances come from the `math::ModelTolerance` passed in.** A numeric guard that is not a geometric tolerance (a Newton step limit, a determinant floor) is a named constant with a comment saying why. This is stage 3's Ruling 7 class.
- **Never silently partial (anti-goal: "Fallbacks that hide failure").** A result the library could not finish keeps what it found and sets `problem`, saying what and where. No exception escapes an `intersect` overload for any input, finite or not.
- **Every curve and point carries its measured tolerance.** That is the farthest it stands from either operand, measured by sampling plus `geo::peakOfGap`, the measure the validator and `pcurveOn` share (stage 2's lesson: one measure). A result that cannot be brought within `tol.linear` sets `problem`.
- **Work is bounded.** Subdivision depth, pair count, marching steps and refinement rounds each have a named ceiling. Reaching one sets `problem`; it never loops. Hostile inputs (fuzzed NURBS, huge degrees, NaN) end within the fuzzer's 10 s timeout.

## Conventions

- **Operands.**
  - A surface comes with a `UvBox`: the face's parameter bounds, closed and finite.
  - A periodic direction's interval may start anywhere and run past the range ("unwrapped", as `LoopUnwrap` gives a face). It is at most one period wide.
  - A curve comes with a finite `Interval`.
  - A non-finite or empty box, a box wider than a period, or an operand that is not finite sets `problem` and returns nothing else.
- **Windows.** Every parameter a result gives lies in its operand's box, in the box's own unwrapped window: a pcurve, a point's (u, v), a branch's range. A branch over a whole period's window that closes is one closed branch.
- **Direction.** A branch's curve runs along n_A × n_B, where n = du × dv of each surface, not a face's sense. A touching branch has no direction to keep. Stage 5 decides sides from this.
- **Touching (one rule for every path).**
  - Suppose the surfaces cross and come back within a region where they never stand apart by more than `tol.linear`. That region is one touching point or one touching curve, at its centre or spine, with `Contact::Touching`. It is not two crossings and not a small loop.
  - Surfaces that come within `tol.linear` of each other without crossing touch in the same way.
  - The closed forms decide this from their configuration, for example a plane at a distance from a sphere's centre within `tol.linear` of r. The general path decides it by measuring the separation over the region.
  - The two must agree. Task 10's near-tangent sweep pins it.
- **Meeting points.**
  - `SurfaceIntersection::points` lists every isolated touching point and every singular point where branches meet.
  - A branch that ends at one names it by index (`startPoint` and `endPoint`, -1 for none).
  - All the branches that meet at a singular point end exactly at its `point`.
- **Typed results.** A closed form returns a typed curve: `LineCurve`, `CircleCurve` or `EllipseCurve`, or an exact rational `NurbsCurve` for a parabola or hyperbola. The general path returns `IntersectionCurve`.
- **Pcurves** follow `geo::Pcurve`'s convention:
  - `start` and `end` are the pcurve's own parameters at the branch's `t0` and `t1`;
  - closed forms take theirs from `pcurveOn`, which recognises the exact 2D forms;
  - the general path fits its pcurves at the 3D curve's own parameters.
- **Spindle and horn tori** (R ≤ r) are refused: "a torus whose tube reaches its axis is not supported before stage 6". `Torus::invert` assumes a ring, and no typed torus of that shape is made (stage 3).

## Review Focus

1. **A plane through a cone's apex, and planes 1e-9 × size off it.** Each gives two generators, one touching generator or the apex point, or a slim hyperbola or ellipse beside it. No branch is lost, nothing is NaN, and results change continuously. *(Task 5)*
2. **Two equal cylinders whose axes cross (Steinmetz), and nearly cross** (offset 1e-8 × size). This gives four arcs through two singular points, then two close loops. Every branch is found and none is traced twice. *(Task 8)*
3. **A box whose periodic u runs past the seam** (u in [5, 8] on a cylinder, a torus and a NURBS ring). Branches come back in that window, continuous across 2π. *(Tasks 5–7)*
4. **A sphere a distance r ± 0.5 tol, ± 2 tol and ± 1000 tol from a plane, a cylinder and another sphere.** Touching point, small circle or nothing, decided the same by the closed form and the general path. *(Tasks 5, 6, 7 and 10)*
5. **Parts 1e-3 and 1e5 in size.** Results hold at `ModelTolerance::forExtent(size)`, with no fixed epsilon breaking at either end. *(Task 10)*

## Pull requests

- Open a draft PR after Task 1, so CI's compilers see the code early (stage 2's lesson).
- The owner merges green drafts. Keep every push shippable, and say in the PR body what is not yet there.
- Part 1 is Tasks 1–6: types, curves and closed forms. If it merges, Tasks 7–11 continue on a new branch as part 2.

---

### Task 1: Results, exact iso-curves, signed distance, `IntersectionCurve`

**Files:**
- Create: `src/geometry/include/horizon/geometry/intersect/Intersect.h` (the result types; each later task adds its functions here)
- Create: `src/geometry/include/horizon/geometry/curves/IntersectionCurve.h`, `src/geometry/src/curves/IntersectionCurve.cpp`
- Create: `src/geometry/include/horizon/geometry/surfaces/IsoCurve.h`, `src/geometry/include/horizon/geometry/surfaces/SignedDistance.h`, and their `.cpp` under `src/geometry/src/surfaces/`
- Modify: `src/geometry/include/horizon/geometry/curves/Curve3.h` (`CurveKind::Intersection`), `src/geometry/src/Pcurve.cpp`, `src/modeling/src/Faceting.cpp` (~2063), `src/topology/src/ExactValidator.cpp` (~219), `src/fileio/src/StepFormat.cpp` (~436–470)
- Test: `tests/geometry/test_IsoCurve.cpp`, `tests/geometry/test_SignedDistance.cpp`, `tests/geometry/test_IntersectionCurve.cpp` (new); `tests/fileio/test_IntersectionCurveConsumers.cpp` (new) for the validator and the STEP writer, since `hz_fileio_tests` links modeling, topology and fileio

**Interfaces:**
- Produces, in `namespace hz::geo::intersect` (Intersect.h):
  ```cpp
  struct UvBox { Interval u, v; };
  enum class Contact { Crossing, Touching };
  struct Options { bool closedForms = true; };  // false: the general path only (tests)
  struct SurfacePoint { math::Vec3 point; math::Vec2 onA, onB; Contact contact; double tolerance; };
  struct Branch {
      std::shared_ptr<const Curve3> curve;
      double t0 = 0.0, t1 = 0.0;           // inside both boxes, t0 < t1
      Pcurve onA, onB;                     // in each box's window
      bool closed = false;
      Contact contact = Contact::Crossing;
      double tolerance = 0.0;
      int startPoint = -1, endPoint = -1;  // into SurfaceIntersection::points
  };
  struct Overlap { UvBox onA, onB; bool sameSense = true; };  // bounds of the shared region
  struct SurfaceIntersection {
      std::vector<Branch> branches; std::vector<SurfacePoint> points;
      std::vector<Overlap> overlaps; std::string problem;
  };
  struct CurvePoint { math::Vec3 point; double t; math::Vec2 uv; Contact contact; double tolerance; };
  struct CurveOnSurface { double t0, t1; Pcurve pcurve; double tolerance; };
  struct CurveSurfaceIntersection {
      std::vector<CurvePoint> points; std::vector<CurveOnSurface> overlaps; std::string problem;
  };
  struct CurveCurvePoint { math::Vec3 point; double tA, tB; Contact contact; double tolerance; };
  struct CurveCurveOverlap { Interval onA, onB; bool sameDirection; double tolerance; };
  struct CurveCurveIntersection {
      std::vector<CurveCurvePoint> points; std::vector<CurveCurveOverlap> overlaps; std::string problem;
  };
  ```
  2D results reuse `CurveCurvePoint` with `point.z = 0`.
- Produces, in `namespace hz::geo`:
  - `std::shared_ptr<const Curve3> isoCurve(const Surface& s, bool alongV, double fixed)`. With `alongV` it is C(t) = S(fixed, t), otherwise C(t) = S(t, fixed), exactly and at the surface's own parameter. The typed surfaces give a `LineCurve` or `CircleCurve` (with `scale` and `axialScale` honoured). A NURBS surface gives the exact rational curve, its control points blended in homogeneous form by the fixed parameter's basis functions. `NurbsSurface::isoCurveU/V` (a sampled polyline) stays as it is for its callers.
  - `std::optional<double> signedDistance(const Surface& s, const math::Vec3& p)`. This is the true distance to the whole typed surface, positive on the du × dv side, and `nullopt` for NURBS. The cone counts both nappes. The torus requires R > r.
  - `class IntersectionCurve : public Curve3`, with `kind() == CurveKind::Intersection`:
    - Constructor: `IntersectionCurve(std::shared_ptr<const Surface> a, std::shared_ptr<const Surface> b, std::shared_ptr<const NurbsCurve> fit, std::shared_ptr<const Curve2D> onA, std::shared_ptr<const Curve2D> onB, double tolerance)`.
    - Accessors: `surfaceA()`, `surfaceB()`, `fit()`, `pcurveA()`, `pcurveB()`, `tolerance()`.
    - `evaluate`, `derivatives` and `toNurbs` are the fit's. `closestParameter` uses the fit.
    - `math::Vec3 refined(double t) const`: the point on both surfaces nearest the fit's, by Newton from the pcurves' (u, v).
    - `transformed(m)` moves both surfaces, the fit and nothing else.
  - The consumers accept it, each treating it as its fit:
    - `Faceting` chords it as a NURBS curve;
    - the validator measures it through `evaluate`;
    - `pcurveOn` takes its general path;
    - the STEP writer writes its fit as `B_SPLINE_CURVE_WITH_KNOTS`.

- [ ] **Step 1: Write the failing tests.**
  - `IsoCurve.EachKindIsItsSurfacesLine`: for a Plane (scale 2.5), Cylinder (axialScale 0.4), Cone (half-angle 0.3, axialScale 0.4), Sphere, Torus (R = 5, r = 1) and a bicubic rational NurbsSurface, in both directions at three fixed values, C(t) equals S within 1e-12 × size at 50 parameters.
  - `SignedDistance.EachKindMeasuresTheTrueDistance`: 1000 seeded random points per typed kind.
    - |d| equals |p − S(invert(p))| within 1e-12 × size.
    - The sign equals sign((p − foot) · normal).
    - The cone is measured on both nappes.
  - `IntersectionCurve.ItsRefinedPointsLieOnBothSurfaces`:
    - Fit 40 exact points of a plane–cylinder ellipse.
    - `refined(t)` lies within 1e-12 × size of both surfaces at 100 t.
    - `evaluate(t)` lies within `tolerance()`.
    - A rigid motion keeps both.
  - `ExactValidator.AcceptsAnIntersectionCurveEdge`: replace one edge's `exactCurve` of `exact::makeBox` by an `IntersectionCurve` of its two planes. `validateExact` stays empty.
  - `StepExport.WritesAnIntersectionCurveAsItsFit`: the same box written and read back has a `B_SPLINE_CURVE_WITH_KNOTS` on that edge, within 1e-9 of the fit.
- [ ] **Step 2: Run them, expect failure** (build errors on the new names).
- [ ] **Step 3: Implement.** Every existing `switch` on `CurveKind` handles `Intersection`, with no `default:` added, so `-Wswitch` keeps catching the next kind.
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): intersection results, exact iso-curves, signed distance, and a curve that keeps its two surfaces`. Then open the draft PR.

---

### Task 2: Roots of a polynomial; a line, circle or ellipse with an analytic surface

**Files:**
- Create: `src/math/include/horizon/math/PolynomialRoots.h`, `src/math/src/PolynomialRoots.cpp`
- Create: `src/geometry/src/intersect/Implicit.h`, `.cpp` (the analytic surfaces' implicit equations, substituted into a conic's rational parametrisation); `src/geometry/src/intersect/CurveSurface.cpp`
- Modify: `Intersect.h`
- Test: `tests/math/test_PolynomialRoots.cpp`, `tests/geometry/test_IntersectCurveSurface.cpp` (new)

**Interfaces:**
- Produces:
  - `struct PolynomialRoot { double x; bool multiple; };` and `std::vector<PolynomialRoot> math::rootsIn(std::span<const double> coefficients, double lo, double hi, double tolerance, bool* zero = nullptr)`.
    - Coefficients are in power order. Roots come in increasing order.
    - Method: Bernstein form on [lo, hi], subdivided (convex-hull exclusion), each root polished by Newton.
    - `multiple` marks a root where the polynomial's derivative also vanishes within `tolerance` scaled by the coefficients, such as a tangency's double root.
    - A polynomial that is zero everywhere returns no roots and sets `*zero`.
  - `CurveSurfaceIntersection intersect(const Curve3& c, Interval range, std::shared_ptr<const Surface> s, const UvBox& box, const math::ModelTolerance& tol, const Options& = {})`.
    - In this task it covers `LineCurve`, `CircleCurve` and `EllipseCurve` against each typed surface, in closed form.
    - The conic's rational quadratic form is substituted into the surface's implicit equation in its frame, which gives degree ≤ 4, or ≤ 8 for a torus. Each closed conic is taken in two halves, so the half-angle form never runs to infinity.
    - A double root is a touching point.
    - A polynomial that is identically zero is an overlap over the range and box (a circle on its sphere, a line on its plane).
    - Any other pair sets `problem = "no closed form for <curve> and <surface>"`. Task 3 replaces this.

- [ ] **Step 1: Write the failing tests.**
  - `PolynomialRoots.FindsSimpleAndDoubleRoots`, using the polynomials below. Each root must be found within 1e-12, and each multiple root flagged:
    - (x − 1)(x − 2)(x − 3);
    - (x − 1)²(x + 2);
    - x⁸ − 1;
    - roots 1e-6 apart at 0.5;
    - roots at both ends of [lo, hi];
    - a degree-8 product of the quadratics x² − kx + 1 for k = 2.1, 3, 5, 7.
  - `PolynomialRoots.ZeroEverywhereIsSaid`: the coefficients {0, 0, 0} set `zero`.
  - `CurveSurface.ALineMeetsEachQuadricAsItsEquationSays`: 500 seeded random lines per typed surface, with Plane scale 2.5 and axialScale 0.4 among them.
    - Every point lies within 1e-12 × size of both operands.
    - The count matches the discriminant: 0, 1 or 2, or up to 4 for the torus.
    - Each (u, v) lies in the box.
  - `CurveSurface.ALineThroughATorusMeetsItFourTimes`: the line y = 0, z = 0.2 through a torus with R = 5, r = 1 gives four points, at x = ±(5 ± √0.96).
  - `CurveSurface.TouchingFollowsTheRule`: a line at r and at r ± 0.5 tol from a sphere's centre gives one `Touching` point. At r − 100 tol it gives two `Crossing` points. At r + 100 tol it gives none.
  - `CurveSurface.ACurveOnItsSurfaceIsAnOverlap`, over the curve's whole range:
    - a sphere's parallel;
    - a circle in a plane;
    - a torus's tube circle;
    - a cylinder's generator.
  - `CurveSurface.TheRangeAndBoxLimitIt`: a circle crossing a cylinder windowed at u in [5, 8] returns only the points inside, each with u in [5, 8].
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): roots of a polynomial, and a conic against an analytic surface in closed form`.

---

### Task 3: Curve/surface, the general path

**Files:**
- Create: `src/geometry/src/intersect/Bounds.h`, `.cpp` (a patch or segment with its control-net box and normal or tangent cone, made exact by `toNurbs` over a sub-box or sub-range); `src/geometry/src/intersect/CurveSurfaceGeneral.cpp`
- Modify: `src/geometry/src/intersect/CurveSurface.cpp`
- Test: `tests/geometry/test_IntersectCurveSurface.cpp`

**Interfaces:**
- Consumes: `toNurbs` (stage 3), `isoCurve` (Task 1), `rootsIn` (Task 2).
- Produces:
  - Internal `struct Patch { const Surface* surface; UvBox box; std::shared_ptr<NurbsSurface> net; math::BoundingBox bounds; math::Vec3 axis; double halfAngle; };` and `Patch patchOf(const Surface&, const UvBox&)`.
    - `bounds` is the convex hull's box. All weights are positive, so it holds the patch.
    - The normal cone, `axis` and `halfAngle`, holds every normal of the patch. Bound it from the net's derivative differences, inflated for the weights' spread. Note the bound in the code.
    - `struct Segment` is the same for a curve, with a tangent cone.
  - `intersect(curve, range, surface, box, tol, options)` now answers every pair. Any curve or surface without a closed form, or every pair under `closedForms = false`, takes the general path:
    - **Subdivide.** Split segment and patch pairs, larger first, while their boxes, inflated by `tol.linear`, overlap. Stop when the curve's tangent cone and the patch's normal cone show at most one crossing in the pair, or when both are below the model's resolution.
    - **Solve.** Newton on (t, u, v) from each pair's centre.
    - **Merge and classify.** Merge duplicates within the tolerance. A point whose tangent is perpendicular to the normal within the touching rule is `Touching`.
    - **Overlaps.** A sub-range where the curve stays within `tol.linear` of the surface is an overlap. Its ends are found by bisection on the distance.

- [ ] **Step 1: Write the failing tests.**
  - `CurveSurfaceGeneral.MatchesTheClosedForms`: Task 2's random lines, circles and ellipses against every typed surface, under `closedForms = false`, give:
    - the same count;
    - each point within `tol.linear` of the closed form's;
    - the same `Contact`.
  - `CurveSurfaceGeneral.ANurbsCurveThroughABicubicPatch`, a NURBS curve against a bicubic patch:
    - every point lies on both within `tol.linear`;
    - every sign change of the patch's projected signed distance along 2000 curve samples lies within 10 × tol of a returned point (completeness).
  - `CurveSurfaceGeneral.AnIsoCurveIsAnOverlap`: `isoCurve` of a NURBS patch against the patch gives one overlap over the whole range.
  - `CurveSurfaceGeneral.AHostileCurveEndsInTime`: a degree-9 NURBS curve of 2000 control points zig-zagging through a plane ends within 2 s in Debug, with a result or a `problem`.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): any curve against any surface, by subdivision and Newton, with touching points and overlaps`.

---

### Task 4: Curve/curve, in 3D and in a surface's parameters

**Files:**
- Create: `src/geometry/src/intersect/CurveCurve.cpp`
- Modify: `Intersect.h`
- Test: `tests/geometry/test_IntersectCurveCurve.cpp` (new)

**Interfaces:**
- Consumes: `rootsIn`, `Segment` (Tasks 2–3).
- Produces:
  - `CurveCurveIntersection intersect(const Curve3& a, Interval ra, const Curve3& b, Interval rb, const math::ModelTolerance& tol, const Options& = {})`.
  - `CurveCurveIntersection intersect2d(const Curve2D& a, Interval ra, const Curve2D& b, Interval rb, double tolerance, const Options& = {})`.
    - Its tolerance is in the parameters' own units.
    - Stage 5 clips pcurves with it.
  - Closed forms:
    - line with line;
    - line with circle;
    - circle with circle, coplanar or not, the latter through the circle's plane and then on the other circle;
    - ellipses by substitution into the other conic's implicit form;
    - in 2D: `Line2D`, `Circle2D`, `Arc2D`.
  - Every other pair takes the general path: segment subdivision, then Newton on (tA, tB).
  - Overlaps: collinear lines, co-circular arcs, and a NURBS against its own sub-segment. Touching points follow the rule.

- [ ] **Step 1: Write the failing tests.**
  - `CurveCurve.LinesCirclesAndEllipses`: seeded random pairs of each closed-form kind. Points lie on both within 1e-12 × size, and counts match the geometry.
  - `CurveCurve.TouchingFollowsTheRule`:
    - a line at r ± 0.5 tol from a circle's centre, in its plane, gives one `Touching` point;
    - two coplanar circles at r1 + r2 ± 0.5 tol give one `Touching` point.
  - `CurveCurve.OverlapsAreRanges`: collinear segments, two arcs of one circle, and a NURBS curve against `segment(0.2, 0.7)` of itself each give one overlap, with the right ranges and `sameDirection`.
  - `CurveCurve.TheGeneralPathMatchesTheClosedForms`: the same pairs under `closedForms = false`.
  - `CurveCurve2d.APcurveCrossesABoxEdge`: a cubic `Nurbs2D` against a `Line2D` box edge, and against `Circle2D`. Points lie within 1e-12. A pcurve running along the edge is an overlap.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): curve against curve, in space and in a surface's parameters`.

---

### Task 5: Surface/surface, a plane with anything

**Files:**
- Create: `src/geometry/src/intersect/SurfaceSurface.cpp` (the entry point and dispatch), `src/geometry/src/intersect/PlaneWith.cpp`, `src/geometry/src/intersect/Clip.h`, `.cpp` (cutting a branch to both boxes), `src/geometry/src/intersect/Conic.h`, `.cpp` (an exact rational NURBS parabola or hyperbola arc between two points)
- Create: `tests/geometry/IntersectOracle.h`, `.cpp` (the oracle helpers below, shared by Tasks 5–10)
- Test: `tests/geometry/test_IntersectPlane.cpp` (new)

**Interfaces:**
- Consumes: Tasks 1–4.
- Produces:
  - `SurfaceIntersection intersect(std::shared_ptr<const Surface> a, const UvBox& boxA, std::shared_ptr<const Surface> b, const UvBox& boxB, const math::ModelTolerance& tol, const Options& = {})`.
    - Closed forms, with `Plane::scale()` and `axialScale()` read throughout (stage 1's carried item):
      - **plane with plane:** a line, nothing, or an overlap with its sense;
      - **plane with cylinder:** a circle, an ellipse, two generators, or one touching generator;
      - **plane with cone:** a circle, an ellipse, a parabola or a hyperbola (both branches, as exact NURBS within the box), or, through the apex, two generators, a touching generator or the apex point;
      - **plane with sphere:** a circle, a touching point, or nothing;
      - **plane with torus,** perpendicular to its axis or through it: circles, with touching circles at the top, the bottom and the inner and outer equators.
    - Any other pair sets `problem = "no closed form for <A> and <B> in this position"`. Task 7 replaces this.
  - **Clipping.** A branch is cut where its pcurve on either surface crosses that box's edges: `intersect2d` against the edge lines, Task 4. A branch leaving and re-entering a box becomes several branches.
  - **Oracle helpers** (`tests/geometry/IntersectOracle.h`):
    - `void expectOnBoth(const SurfaceIntersection&, const Surface&, const UvBox&, const Surface&, const UvBox&, double tol)`. Every branch sampled at 64 parameters, and every point, lies within its `tolerance` (≤ tol) of both surfaces. Its pcurves agree with its curve within that tolerance, and stay inside the boxes, allowing tol over |dS|.
    - `void expectComplete(...)`, same arguments. Along 64 iso-lines of each box in each direction, every sign change of the other surface's distance is found by bisection to 1e-12. Each such witness must lie within 10 × tol of a branch, a point or an overlap. The distance is `signedDistance` for a typed surface, or the projection's signed distance for NURBS.
    - `double hausdorff(const Branch&, const Branch&)`, sampled.

- [ ] **Step 1: Write the failing tests.** Each runs `expectOnBoth` and `expectComplete`. Each runs twice: with unit scales, and with Plane scale 2.5 and axialScale 0.4.
  - `IntersectPlane.WithAPlane`: crossing at 30° gives a line. Parallel gives nothing. Coincident gives an overlap with `sameSense` true, and false when one plane's frame is flipped.
  - `IntersectPlane.WithACylinder`:
    - perpendicular to the axis: a circle;
    - at 40°: an ellipse with the semi-axes r and r / sin 40°;
    - parallel at distance 0.5r: two generators;
    - at r and at r ± 0.5 tol: one `Touching` generator;
    - at r + 100 tol: nothing.
  - `IntersectPlane.WithACone`:
    - every conic, with its closed-form parameters checked (vertex, focus, semi-axes);
    - the apex cases: two generators, one touching generator, the apex point;
    - planes 1e-9 × size off the apex (Review Focus 1), where each result lies on both and is continuous with its neighbours.
  - `IntersectPlane.WithASphere`: a circle of radius √(r² − d²); at d = r ± 0.5 tol, one `Touching` point; at d = r + 100 tol, nothing.
  - `IntersectPlane.WithATorus`:
    - perpendicular at heights 0, 0.5r, r and r ± 0.5 tol, giving 2 circles, 2 circles, 1 touching circle and 1 touching circle;
    - through the axis: two circles of radius r.
  - `IntersectPlane.DirectionFollowsTheNormals`: each crossing branch's tangent at its middle has a positive dot with n_A × n_B.
  - `IntersectPlane.APeriodicWindowPastTheSeam` (Review Focus 3): an ellipse on a cylinder boxed at u in [5, 8]. The pcurve's u lies in [5, 8], and is continuous where the ellipse crosses 2π.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): a plane against any analytic surface in closed form, cut to both faces' boxes`.

---

### Task 6: Surface/surface, coaxial and parallel quadrics

**Files:**
- Create: `src/geometry/src/intersect/Coaxial.cpp`
- Modify: `src/geometry/src/intersect/SurfaceSurface.cpp`
- Test: `tests/geometry/test_IntersectCoaxial.cpp` (new)

**Interfaces:**
- Consumes: Task 5's entry point, clipping and oracle helpers.
- Produces closed forms for:
  - **Coaxial surfaces of revolution.** Cylinder, cone, sphere and torus whose axes coincide within the tolerances, and a sphere whose centre lies on the other's axis.
    - Each meridian, in the half-plane (ρ ≥ 0, z), is a line or a circle.
    - Their meetings give circles, or a point on the axis (a pole or an apex).
    - A meridian tangency gives a `Touching` circle.
    - Coincident meridians give an overlap.
  - **Two spheres,** whose axis is the line through their centres: a circle, a touching point, nothing, or an overlap.
  - **Parallel cylinders:** two generators, one touching generator, nothing, or an overlap when coaxial with equal radii.
- Every other quadric pair keeps Task 5's `problem` until Task 7.

- [ ] **Step 1: Write the failing tests.** Each runs `expectOnBoth` and `expectComplete`.
  - `IntersectCoaxial.EachPairOfRevolutions`: every pair of {cylinder, cone, sphere, torus} placed coaxially, with circle counts from the meridians' meetings. Among them:
    - a cone through a sphere: two circles;
    - a torus inside a cylinder touching its outer equator: one touching circle;
    - a cone whose apex is a sphere's pole: the apex point and one circle.
  - `IntersectCoaxial.TouchingCircles` (Review Focus 4): a sphere in a cylinder of radius r ± 0.5 tol gives one `Touching` circle. At ± 100 tol it gives two circles or none.
  - `IntersectCoaxial.TwoSpheres`: crossing, touching outside and inside at ± 0.5 tol, apart, and the same sphere, the last an overlap, in both senses.
  - `IntersectCoaxial.ParallelCylinders`: axis distances of 0.5(r1 + r2), r1 + r2, r1 + r2 ± 0.5 tol, and |r1 − r2|, which is internal touching, and coaxial equal.
  - `IntersectCoaxial.ATorusWindowPastBothSeams` (Review Focus 3): a torus boxed at u in [5, 8] and v in [−1, 2] against a coaxial cylinder.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): coaxial surfaces of revolution, two spheres and parallel cylinders in closed form`. Part 1 is complete. Mark the PR ready if it is to merge as part 1.

---

### Task 7: Surface/surface, the general path: seeds, marching, fitting

**Files:**
- Create: `src/geometry/src/intersect/Subdivide.h`, `.cpp`, `src/geometry/src/intersect/March.h`, `.cpp`, `src/geometry/src/intersect/Fit.h`, `.cpp`
- Modify: `src/geometry/src/intersect/SurfaceSurface.cpp`
- Test: `tests/geometry/test_IntersectGeneral.cpp` (new)

**Interfaces:**
- Consumes: `Patch` (Task 3), `isoCurve` (Task 1), curve/surface (Task 3), clipping and oracle helpers (Task 5).
- Produces: `intersect(a, boxA, b, boxB, tol, options)` answers every pair outside the closed forms, and every pair under `closedForms = false`. The method follows Patrikalakis and Maekawa, *Shape Interrogation for CAD/CAM* (2002), ch. 5:
  - **Subdivide.** Split the patch pair with the larger box while the boxes, inflated by `tol.linear`, overlap. A pair is done when the two normal cones are disjoint, taking each cone with its opposite (Sederberg and Meyers' loop test, so no closed branch lies inside the pair). A pair that reaches the model's resolution with overlapping cones goes to Task 8. Until Task 8, it sets `problem = "the surfaces come near touching at <point>"`.
  - **Seed.** Each finished pair's four edges, as `isoCurve`s, are intersected with the other patch by Task 3. Seeds within the tolerance of each other merge.
  - **March** from each unused seed, both ways, on the true surfaces:
    - Each step's length comes from the branch's curvature, which comes from the two surfaces' second derivatives, so that the chord sags at most `tol.linear / 4`.
    - The predictor follows n_A × n_B. The corrector is Newton on (uA, vA, uB, vB): S_A = S_B, plus the plane at the step's distance.
    - Marching stops at a box edge (located exactly with Task 4's `intersect2d`), at the branch's own start (closed), or where |n_A × n_B| falls to the touching threshold (to Task 8).
    - Seeds within the tolerance of a traced branch are used up.
  - **Fit.**
    - A cubic NURBS through the marched points by chord length, with each pcurve a cubic `Nurbs2D` at the same parameters.
    - The tolerance is measured as the Conventions say. Where it is above `tol.linear`, march again with half the steps, up to the refinement ceiling.
    - The result is an `IntersectionCurve`.

- [ ] **Step 1: Write the failing tests.** Each runs `expectOnBoth` and `expectComplete`.
  - `IntersectGeneral.MatchesEveryClosedForm`: every crossing case of Tasks 5 and 6 (not the touching ones) under `closedForms = false`, against the closed form, with:
    - the same branch count and closedness;
    - `hausdorff` ≤ tol between matched branches;
    - tangents with the same direction.
  - `IntersectGeneral.NurbsFormsMatchTheClosedForms`: the same cases with both surfaces replaced by `toNurbs` over their boxes.
  - `IntersectGeneral.PerpendicularPipes`: cylinders of r = 3 and 2 with perpendicular axes, offset 0.5, give two closed loops.
  - `IntersectGeneral.ATorusCutObliquely`: a plane at 30° through a torus's centre (R = 5, r = 1) gives the branches the witnesses find.
  - `IntersectGeneral.TwoBicubicBumps`: two seeded random bicubic NURBS height fields crossing, completeness by projection distance.
  - `IntersectGeneral.APeriodicWindowPastTheSeam` (Review Focus 3): a NURBS ring and a cylinder boxed past their seams. Pcurves stay in their windows and are continuous.
  - `IntersectGeneral.RandomPlacements`: 200 seeded placements each of cylinder–cylinder, cylinder–sphere, cone–torus and NURBS–plane.
  - `IntersectGeneral.TwoPrimitivesInTime`: perpendicular pipes take under 25 ms in Release, or 250 ms in Debug × `HZ_UNOPTIMIZED_SLOWDOWN`. These bounds are 5× the budget; Task 11 measures it. Skipped without time limits.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): any two surfaces meet by subdivision, seeding and marching, fitted into curves that keep both`.

---

### Task 8: Singular points: where branches cross, and touching points

**Files:**
- Create: `src/geometry/src/intersect/Singular.h`, `.cpp`
- Modify: `Subdivide.cpp`, `March.cpp`
- Test: `tests/geometry/test_IntersectSingular.cpp` (new)

**Interfaces:**
- Consumes: Task 7.
- Produces, in the general path:
  - **Find.** In each pair Task 7 hands over, Newton finds the critical points of separation, with (uA, vA, uB, vB) such that S_A − S_B ∥ n_A and n_A ∥ n_B. A critical point whose separation is ≤ `tol.linear` is a meeting point.
  - **Classify** by the difference of the two surfaces' second fundamental forms in a common tangent frame:
    - **definite:** an isolated touching point (`Contact::Touching`, in `points`);
    - **indefinite:** branches cross there. Their directions are the form's two null directions. Marching leaves the point both ways along each, and every branch arriving ends exactly at it (`startPoint` or `endPoint`).
    - **semi-definite:** the surfaces may touch along a curve (Task 9). Until Task 9, `problem = "the surfaces touch along a curve near <point>"`.
  - Task 7's "come near touching" problem is gone, except where Task 9's case remains.

- [ ] **Step 1: Write the failing tests.**
  - `IntersectSingular.Steinmetz` (Review Focus 2): cylinders of r = 1 whose axes cross at right angles give four branches meeting at two singular points. They match the closed-form ellipses in the planes x = ±z within tol, and each arc's ends are its points' `point` exactly.
  - `IntersectSingular.NearlySteinmetz` (Review Focus 2): axes offset 1e-8 × size give two loops close together. None is lost and none is traced twice (`expectComplete`, plus pairwise branch Hausdorff > 0 at their middles).
  - `IntersectSingular.Viviani`: a sphere of r = 2 and a cylinder of r = 1 through its centre and touching it inside give a figure eight. Its double point is at the touching place. Branches match Viviani's parametrisation within tol.
  - `IntersectSingular.TouchingPoints`:
    - crossed cylinders at axis distance r1 + r2, and at r1 + r2 ± 0.5 tol, give one `Touching` point;
    - at r1 + r2 − 100 tol they give one small loop;
    - a sphere on a torus's outer equator, from outside, gives one `Touching` point.
  - `IntersectSingular.NoProblemsLeft`: Task 7's random placements report no `problem`.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): singular points: branches cross at them, and surfaces touch at them`.

---

### Task 9: Touching along a curve; coincident NURBS

**Files:**
- Create: `src/geometry/src/intersect/Touching.cpp`
- Modify: `Singular.cpp`, `Subdivide.cpp`
- Test: `tests/geometry/test_IntersectTouching.cpp` (new)

**Interfaces:**
- Consumes: Task 8.
- Produces:
  - **A touching curve.** From a semi-definite point, trace the spine of least separation, using Task 8's critical-point conditions as the corrector and the form's null direction as the predictor. Tracing continues while the separation stays within `tol.linear`.
    - The result is a `Branch` with `Contact::Touching`.
    - Where the separation then passes the tolerance with a sign change, crossing branches leave from that end, which is a near-tangent crossing.
  - **Coincidence.** A patch pair whose separation stays within `tol.linear` over the whole of both patches is coincident. Coincident pairs merge into `Overlap`s, with their region's bounds in each box and their sense.
    - A coincident region bounded by a curve rather than the boxes' edges sets `problem = "the surfaces coincide over part of the boxes, bounded by a curve"` (owner decision 1b). Stage 5 lists it if a model meets it.

- [ ] **Step 1: Write the failing tests.**
  - `IntersectTouching.ANurbsCylinderOnAPlane`: `toNurbs` of a cylinder against a plane at distance r, and at r ± 0.5 tol, gives one `Touching` branch. It matches the closed form's generator within tol.
  - `IntersectTouching.ASphereInsideACylinderAsNurbs`: both as `toNurbs`, coaxial, with equal radii, give one `Touching` circle matching Task 6's.
  - `IntersectTouching.NearTangentCrossing`: a NURBS cylinder against a plane at r − 4 tol gives two `Crossing` generators, matching the closed form. The touching rule does not apply at 4 tol.
  - `IntersectTouching.CoincidentNurbs`: a patch against its own `splitU` half gives one overlap with that half's bounds. `toNurbs(cylinder)` against the `Cylinder` gives an overlap, in both senses.
  - `IntersectTouching.PartlyCoincidentIsRefused`: two patches sharing a region bounded by a curve set the `problem`, with no branch made up.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `feat(geometry): surfaces touching along a curve, and coincident NURBS, found and said`.

---

### Task 10: Fuzzing, the near-tangent sweep, scales and threads

**Files:**
- Create: `tests/fuzz/fuzz_intersect.cpp`, `tests/fuzz/corpus/intersect/` (seeds, from `generate_seeds.cpp`)
- Modify: `tests/fuzz/CMakeLists.txt`, `.github/workflows/ci.yml` (the fuzz job's target list and its `pair` list gain `intersect`)
- Test: `tests/geometry/test_IntersectRobust.cpp` (new)

**Interfaces:**
- Consumes: everything above.
- Produces: `hz_fuzz_intersect`. Its bytes decode to the following, each finite and of modest size, as `fuzz_triangulate` does:
  - two surfaces, each a typed kind with a frame and radii, or a NURBS of degree ≤ 3 and ≤ 6 × 6 control points;
  - their boxes;
  - a tolerance.

  Any input may be refused (`problem`). Otherwise every branch and point lies on both within its tolerance and inside the boxes, and nothing is NaN. A violation aborts.

- [ ] **Step 1: Write the failing tests.**
  - `IntersectRobust.NearTangentSweep` (Review Focus 4). The pairs are a sphere with a plane, a cylinder with a plane, parallel cylinders, a coaxial sphere in a cylinder, and crossed cylinders. Each is swept over separations of k × tol for k in {−1000, −100, −10, −4, −2, −1, −0.5, 0, 0.5, 1, 2, 4, 10, 100, 1000}. The closed form and the general path agree on the contact and the count at every k.
  - `IntersectRobust.ScalesFromAMillimetreToAHundredMetres` (Review Focus 5): Tasks 5–8's random suites at sizes 1e-3 and 1e5, each with `ModelTolerance::forExtent(size)`, pass `expectOnBoth` and `expectComplete`.
  - `IntersectRobust.ConcurrentCallsAgree`: 8 threads each intersect the same 50 pairs. Each result equals the serial one exactly. This runs under TSan in CI.
  - `IntersectRobust.SameInputsSameResults`: two runs of the random suites are identical, bit for bit.
  - `hz_fuzz_intersect_corpus` replays its seeds.
- [ ] **Step 2: Run them, expect failure.**
- [ ] **Step 3: Implement** whatever the sweep, scales or fuzzing expose. Fuzz locally with Clang for 10 minutes if Clang can build here. If it cannot, say so in the report, and let CI's job be the run. Add any crashing input to the corpus with its fix.
- [ ] **Step 4: Run them, then the full ctest.** Expect PASS.
- [ ] **Step 5: Commit:** `test(geometry): intersection fuzzer, near-tangent sweep, scales and threads`.

---

### Task 11: Budgets and the stage's record

**Files:**
- Create: `tests/geometry/test_IntersectBench.cpp`, whose tests are named `DISABLED_…` so ctest skips them. Run them in a Release build with `hz_geometry_tests --gtest_also_run_disabled_tests --gtest_filter='IntersectBench*'`. Earlier stages' harnesses were thrown away; this one is kept for stage 5 to re-run.
- Modify: `docs/superpowers/specs/2026-11-24-exact-kernel-design.md` (stage 4's *Landed* note and carried list), `CHANGELOG.md`, `README.md` (the Feature Maturity table's kernel row)
- Create: `docs/superpowers/notes/<date>-exact-kernel-stage4-rulings.md` (the ledger's rulings, verbatim, as stage 3's note)

**Interfaces:**
- Consumes: everything above.
- Produces: measured times, recorded in the spec and the PR. These are the targets, Release, on this machine, median of 10 back-to-back runs:

  | Case | Target |
  |---|---|
  | Any closed-form pair | ≤ 20 µs |
  | Perpendicular pipes by the general path | ≤ 5 ms |
  | Two 8 × 8 bicubic NURBS patches crossing in two loops | ≤ 20 ms |
  | A line against a torus | ≤ 5 µs |

  Stage 5's budget of "a Boolean of two exact primitives under 50 ms" on CI's runner, which is 2–7 × slower, needs the general pair at ≤ 5 ms here. Each overshoot is a ruling with its numbers and cause.

- [ ] **Step 1: Measure,** and put the table with the commit measured into the spec's stage 4 *Landed* note.
- [ ] **Step 2: Write the record:**
  - the spec's *Landed* note: what landed, what was refused and why, and the carried list for stages 5–7;
  - CHANGELOG, one line under the unreleased kernel heading: "The exact kernel's intersection library (no user-visible change yet)";
  - README's kernel row;
  - the rulings note.
- [ ] **Step 3: Run the full ctest and clang-format-15.** Expect PASS and clean.
- [ ] **Step 4: Commit:** `docs(kernel): stage 4's landed note, budgets and rulings`.
