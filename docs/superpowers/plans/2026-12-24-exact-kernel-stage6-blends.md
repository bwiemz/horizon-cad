# Exact Kernel, Stage 6 (Exact Blends) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Status:** approved by the owner on 2026-12-24, with the four choices at the end ("Decisions this plan makes"). A ticked box is done.

**Goal:** Fillets, chamfers, shells and drafts work on a part's true faces. A rounded edge is one smooth face that touches its neighbours exactly, a part stays exact after it, and a hole drilled through a fillet is round. Edges that cannot be rounded today can be: where two rods cross, all round a slot, a hole's rim with a chamfer, an edge that runs into a round wall.

**Architecture:**
- **A blend is a tool body, and the exact Boolean applies it.** For an edge that sticks out, the tool is the sliver between the two faces and the rolling ball, and is cut. For an inner edge it is the same sliver on the other side, and is joined. The Boolean of stage 5 already does this to the last digit (measured below), so nothing new divides, sews, names or checks faces.
- **One tool for each group of edges that touch.** `model::exact::blend(part, edges)` has five steps:
  1. *Gather.* Take the chosen edges and the edges that carry on smoothly from them, and group those that share a corner.
  2. *Roll.* For each edge find the ball's path, the two lines where it touches the faces, and the surface it leaves: a cylinder, a torus or a ball where there is a closed form, a fitted surface otherwise.
  3. *Fit.* Refuse a ball that does not fit: one too large for a face, for a hollow it rolls in, or for the corner it turns.
  4. *Build.* Make the group's tool as one solid: blend faces, corner patches, ends, and the sides that lie on the part's own faces. Its pieces share edges because they are made once for both, never because they are near.
  5. *Combine.* Cut or join it with `exact::combine`, and check that every side of the tool lay on the part.
- **Shell and draft share one other function,** `model::exact::reface(solid, surfaces)`. It gives each face a new surface and finds the edges and corners again where the new neighbours meet. A shell is the part less its own inside, each face moved in by the wall. A draft tilts the side faces.
- **The build carries the exact part through all four features.** After this stage only lofts, sweeps and imports with no exact form are in facets. The faceted `FilletOp`, `ChamferOp`, `Shell` and `Draft` stay for those until stage 7.

**Tech Stack:** C++20, CMake (preset `linux-system-qt` locally), GoogleTest, libFuzzer (CI), OpenCASCADE through `cadquery-ocp` (CI's interop job only).

**Spec:** `docs/superpowers/specs/2026-11-24-exact-kernel-design.md`. This plan covers stage 6 ("Exact blends") and what earlier stages carried to it ("What is carried here", below). Earlier rulings are in `docs/superpowers/notes/`.

## Where things stand

Measured for this plan at `6fdf912` (the end of stage 5), Release, on this machine.

**The exact Boolean already cuts a rolling ball's tool.** The tools here were made by hand from exact extrusions, revolves and balls:

| Part and blend | Off the closed form | Time |
|---|---|---|
| a box's edge, r = 2 | 3e-16 | 1.5 to 2.7 ms |
| a cylinder's rim, r = 2 of 5 (a torus) | 6e-16 | 2.0 ms |
| the same, r = 3 of 5 (a torus whose tube reaches its axis, as a B-spline) | 3e-16 | 29 ms |
| the same, r = 5 of 5 (a dome) | 5e-16 | 2.0 ms |
| a post's foot, joined | 4e-16 | 2.3 ms |
| a hole's rim | 2e-16 | 2.3 ms |
| a slot's whole rim: two lines and two arcs, one tool | 3e-16 | 42 ms, most of it the three Booleans that made the tool |
| a box, all 12 edges and 8 corners, one tool | 2e-16 | 11.6 ms |
| the same as 20 cuts, one after another | 2e-16 | 456 ms |
| an edge that runs into a round wall at a slant | agrees with a quadrature to 12 digits | 7 ms |
| a bore through two finished blends of that box | built, no fault found | 12.5 ms |

So the approach works, and one tool for a whole group is what makes it affordable.

**A fitted blend has to be fitted well.** Two rods, r = 8 and r = 5, crossing at right angles, with a ball of 1 between them. The blend's surface was fitted in spans round the smaller rod and intersected with each rod it touches. The model's tolerance there is 6e-6:

| Spans | Off the rods | What the intersection library finds |
|---|---|---|
| 32 | 7e-5 | dozens of scraps, and gives up |
| 128 | 3e-7 | one touching curve, whole, in 16 to 22 ms |
| 256 | 2e-8 | the same, in 18 to 25 ms |

The rule taken from this: **a fitted blend stays within a twentieth of the tolerance** of the ball and of both faces.

**Today's features** on facets, at their default fineness. "Off" is the material added or removed against the true amount:

| Case | Fillet | Chamfer |
|---|---|---|
| a box: one edge, three at a corner, all twelve | right | right |
| the inner edge of an L | right | right |
| an L, all its edges | **fails** | **fails** |
| a cylinder's rim | right | 1.6% off |
| a cylinder's rim, the ball as large as the cylinder | **fails** | **fails** |
| a post's foot | right | **fails** |
| a hole's rim | right | **fails** |
| a blind hole's floor | right | 3.3% off |
| the long edge of a rod with a flat | **49% off** | not compared |
| a slot's rim | **fails** | 1.3% off |
| a ball cut flat, its rim | **26% off** | **fails** |
| a rod crossing a rod | **fails** | **fails** |
| an edge into a round wall at a slant | **fails** | **fails** |
| an upright edge at r = 2, then the rim over it at 2 | **fails** | not run |

The two that are far off are built with nothing said. They round the edge between two facets, not between the faces the facets stand for.

Shells of a box, a cylinder, a holed plate, a plate with a post and a box with a rounded edge build today. A rod on a rod fails ("a face of the cavity crosses itself"). Drafts of a box, a cylinder, a holed plate and a plate with a post build.

## The catalogue

The spec bounds this stage by a list of cases, each with a test. What is not in it is refused with its reason and goes to a later stage.

**Edges.** Each convex and concave where both exist, as a fillet and as a chamfer:

| # | Between | The fillet's surface | The chamfer's | Task |
|---|---|---|---|---|
| E1 | two planes, at any angle | cylinder | plane | 4, 5 |
| E2 | a plane and a round face square to its axis: a rim, a hole's rim, a post's foot, a hole's floor | torus; a ball where the radii are equal | cone | 4, 5 |
| E3 | any two faces round one axis: cone, ball and ring among them | torus | cone | 4, 5 |
| E4 | a ball and a plane, or two balls | torus | cone | 4, 5 |
| E5 | a plane and a cylinder along its length; two parallel cylinders | cylinder | plane | 4, 5 |
| E6 | any other two typed faces: crossing rods, a slanted cut, a rod into a cone | fitted | fitted | 8 |
| E7 | a typed or a B-spline face with a B-spline face | fitted | fitted | 8 |
| E8 | a blend and any of these, so a fillet on a fillet | by its kind above | by its kind | 9 |

**Along an edge**

| # | Case | Task |
|---|---|---|
| R1 | one that closes on itself | 4 |
| R2 | edges that follow one another smoothly: a slot's rim, a plate's rim over rounded corners | 6 |
| R3 | a radius that changes along the edge | 10 |

**Where blends meet or end.** The tasks are the fillets'; chamfers have no patches, and all of theirs is Task 5:

| # | Case | Task |
|---|---|---|
| V1 | an end on a flat face, square to the edge or not | 4 |
| V2 | an end on a round wall, at a slant too | 4 |
| V3 | an end where several faces meet, all of which the ball's end crosses | 7 |
| V4 | two blends at a corner: they meet in an edge | 7 |
| V5 | three, one radius, all convex or all concave, at any angles: a piece of a ball | 7 |
| V6 | three, one of them the other way: an L's corner. That one is rolled first, and the other two go round it as R2 | 7 |
| V7 | four or more, where one ball touches all the faces, as at a square pyramid's tip | 7 |
| V8 | a blend that ends on another | 9 |

**Refused in this stage,** each with its reason:
- three or more blends at a corner with different radii, or whose faces no one ball touches (a patch with no closed form);
- a ball too large for its place: wider than a face it touches, rounder than the hollow it rolls in, or larger than the rounded corner it goes over;
- a blend that would run over an edge of its own face, as past a hole beside it;
- a blend that comes to nothing at a cone's tip or a ball's pole.

**Shells and drafts**

| # | Case | Task |
|---|---|---|
| S1 | flat, round and conical faces, balls and rings, any number of them open | 15 |
| S2 | a part with blends, whether the wall grows or shrinks them | 15 |
| S3 | a wall as thick as an outer rounding or thicker: the inside has a sharp edge there | 15 |
| S4 | fitted blends and B-spline faces | 15 |
| D1 | flat sides, and round ones along the pull, which become cones | 16 |
| D2 | sides with holes, posts and blends | 16 |

A shell whose wall is too thick for the part, and a draft that makes a face vanish, are refused.

## Global Constraints

Stage 5's all hold (its plan, "Global Constraints"): C++20 in-house with no new geometry library, every CI gate green, no fallback, one rule for "the same place", deterministic, bounded and cancellable work, no global mutable state, and no failure left untracked. For this stage:

- **No fallback.** Where a part is exact, only the exact blend, shell or draft runs. What it refuses fails the feature with the reason. The faceted one never runs in its place.
- **Never silently wrong.** Before it is returned, a blend is checked for more than the Boolean checks: every side of the tool lay on the part all over; each blend face meets its two neighbours smoothly, their normals within the angular resolution all along; and the volume changed the right way, by the tool's own.
- **A fitted surface stays within a twentieth of the tolerance** of what it stands for, and a contact line within the same of both faces. The numbers above are why.
- **A fault found in stage 5's code is mended there,** with a test of its own, not worked round in the blend.
- **Tests are never skipped, disabled or loosened to pass.**

## Conventions

- **Files.** The public header is `src/modeling/include/horizon/modeling/ExactBlend.h`. The steps live in `src/modeling/src/exactblend/`, private to the module. `Reface` goes beside them, with its header `ExactReface.h`.
- **Smooth edges.** An edge is smooth where its two faces' normals agree all along it, within the angular resolution. A blend's edges with its neighbours are, and so is a slot's rim edge's corner with the next.
- **A chamfer's distance** is measured straight from the edge to its line on each face, square to the edge. On flat faces that is today's meaning. On a cylinder's rim it is the same both ways.
- **An end lies on the surface of the face it ends at,** whether the part stops there or goes on. So a tool never reaches past its end into something else.
- **Names,** as the faceted features give them, less the facets:
  - a blend's face is `<feature>/fillet/<edge>` or `<feature>/chamfer/<edge>`, one for each edge of a smooth chain;
  - a corner's patch is `<feature>/blend/corner:<k>`, numbered by where the corner lies;
  - an edge is `edge:<a>|<b>`, and every face the blend only trimmed keeps its name;
  - a shell's inner face is `<feature>/inner:<face>`.
- **"Exact" in a test** means within 1e-9 of the closed form where the blend is typed, and within what `measureExact` estimates where it is fitted.

## What is carried here, and where it goes

| Carried item | Task |
|---|---|
| Tori whose tube reaches their axis: `Torus::invert`, the intersection library, the torus primitive (stages 1, 3, 4 and 5) | 2 |
| Two tori tangent to the fourth order, whose edge touches itself with no vertex there (stage 5) | 2 |
| Fillets and chamfers that end on a round wall at a slant (stage 5's regression list) | 4, 5 |
| Chamfers of a hole's rim (stage 5) | 5 |
| Everything after a fillet is in facets, holes through it among them (stage 5) | 11 |
| Cusps: faces with one, apples and tangent arcs shown from facets, the horn revolve refused, a torus bored through its pole (stages 3 and 5) | 12 |
| Very thin slices that take 200,000 triangles (stage 3) | 12 |
| A hole whose edge runs along a rim has no mesh; a groove's tip on a face, and a pin that ends on a ring's own circle, whose facets cross; the grid that takes its extent from 17 places (stage 5) | 12 |
| A fillet of fewer than 4 segments, reported when an old file opens (stage 3; the spec's Migration) | 13 |
| The cone's snap: one threshold for the exact cone and its faceted copy (stage 3) | 11 |
| STEP: the curves of edges on their faces (stage 5) | 13 |
| Quintic fits (stage 4's Ruling 45, stage 5) | 8, where the fitted blends need them |
| Checking and measuring only the faces an operation changed (stage 5's Ruling 1) | 10, if its budgets fail |
| A body pinched by one operation and cut by another; equal-sided triangles on cylinders; curves projected into sketches as polylines | not here: stage 7 or later |

## Review Focus

1. **Tangency at the limit of the tolerance.** A blend touches its neighbours by design. Radii from a thousandth of the part to as large as fits, at sizes of 0.001, 1 and 100,000. *(Tasks 4, 8 and 10)*
2. **A blend that removes the wrong thing.** A ball wider than a face, a hole beside the edge, a wall opposite, a thin gap past the end. Each is right or refused, never a part with a piece gone. *(Tasks 3, 4 and 7)*
3. **Order.** Three edges at once, one after another and in any order give the same part where the geometry is the same. *(Tasks 7 and 9)*
4. **Saved references.** A mate, a sketch or a second fillet that named something after a fillet finds it or is reported, never moved. *(Task 13)*
5. **Long chains.** Fillet, drill, fillet the hole's rim, shell, draft, pattern: tolerances do not creep and the volume still matches. *(Tasks 9, 14 and 17)*

## Pull requests

- **Part 1, Tasks 1–10: blends as a library.** Nothing in the application calls it. Draft after Task 1.
- **Part 2, Tasks 11–14: the switch for fillets and chamfers.** Shippable only as a whole from Task 11 on; the PR body says so until Task 14 is done.
- **Part 3, Tasks 15–18: shell and draft,** as a library and then the switch, with the stage's record.
- The owner merges. Each part has second readers over every task before it is called ready, as stage 5's had: they found wrong parts that its own tests had passed.

---

## Part 1: blends as a library

### Task 1: The catalogue as tests

**Files:** create `tests/modeling/ExactBlendCases.h` (each case: the part, the edges, the closed form or how it is got), `tests/modeling/test_ExactBlend.cpp`; modify `tests/interop/boolean_cases_main.cpp` and its OpenCASCADE checker, so that it also makes each case's blend with `BRepFilletAPI_MakeFillet` and `BRepFilletAPI_MakeChamfer`.

**Produces:** `ExactBlend.h`, with every case refused as "not supported yet" until its task:

```cpp
struct BlendEdge { topo::TopologyID edge; double radius; };           // a fillet's
struct BlendResult {                                                  // as BooleanResult
    BooleanOutcome outcome; std::vector<std::unique_ptr<topo::Solid>> bodies; std::string reason;
    std::vector<topo::TopologyID> followed;   // the smooth neighbours taken in, not chosen
};
/// Neither throws. @p part may hold several bodies.
BlendResult fillet(const topo::Solid& part, const std::vector<BlendEdge>& edges, const std::string& feature);
BlendResult chamfer(const topo::Solid& part, const std::vector<topo::TopologyID>& edges, double onLeft, double onRight, const std::string& feature);
```

- [x] Write the cases. The closed forms:

  | Part | Blend | Volume after |
  |---|---|---|
  | box 20 × 20 × 10, one edge of 20 | fillet 2 | 3,982.831853071796 |
  | the same, three edges at a corner | fillet 2 | 3,958.418866962737 |
  | the same, all twelve | fillet 2 | 3,839.032404984 |
  | cylinder r = 5, h = 10, its rim | fillet 2 | 760.839985708257 |
  | the same | fillet 3 | 732.852933595712 |
  | the same | fillet 5 | 654.498469497874 |
  | the same | chamfer 2 | 730.943890735225 |
  | plate 40 × 40 × 5 with that cylinder on it, the foot | fillet 2 | 8,814.775309973653 |
  | the same | chamfer 2 | 8,856.607596878817 |
  | the plate with a hole r = 5, its rim | fillet 2 | 7,577.923771725071 |
  | the same | chamfer 2 | 7,536.091484819907 |
  | slot 12 between centres, r = 4, h = 6, its rim | fillet 1 | 867.350103795 |
  | the same | chamfer 1 | 854.073721681458 |
  | ball r = 6 cut flat at z = 3, its rim | fillet 1 | 761.247125802848 |
  | rod r = 5, h = 20 with a flat at x = 3, one long edge | fillet 0.5 | 1,346.943605078 |
  | box 20 × 20 × 10 with a post r = 4 at (18, 14), the edge into it | fillet 1.5 | 5.009986505775 less |

- [x] Record what the faceted features make of each beside it, so that Task 14's list has a base.
- [x] Commit: `test(modeling): the catalogue of blends`.

**As built.** 43 cases in `ExactBlendCases.h`, 23 fillets and 20 chamfers, each with its volume worked out twice: there, and by OpenCASCADE in CI (`tools/interop/occt_blends.py`). A case names the task that builds it. Until `kBuiltTo` reaches that task it must be refused, and from then on it must be made, so none can be forgotten. E6, E7, E8, R3, V3, V7 and V8 have no case yet; a test lists the task that brings each.

- OpenCASCADE gives the formula's volume for 39 of the 43. It cuts the corner of three chamfers off with a flat patch, where ours run on until they cut one another, as they do today (three cases). It makes no chamfer of the frustum's rim.
- **What the faceted features make of them:** 20 right, 8 made but wrong, 15 refused. The wrong ones take off too much: the rod's flat 49 % (fillet) and 9 % (chamfer), the ball's flat 26 %, the shaft's shoulder 9 %, the blind hole's floor 3 %, a rim rounded by more than half its radius 3 %, the chamfered rims of a rod and a slot 1 to 2 %. This is the base for Task 14's list.

### Task 2: Tori whose tube reaches their axis

A rim rounded by more than half its radius is one, and is common. As a B-spline it costs 29 ms where a typed torus costs 2.

**Files:** `AnalyticSurfaces.{h,cpp}`, `SignedDistance.cpp`, `intersect/` (`CurveSurface`, `Coaxial`, `Side`, `PlaneWith`, `General`), `ExactPrimitives.cpp`, `SurfaceRecognition.cpp`.

- [x] Failing tests: `invert` returns every point of the outer part (R + r cos v > 0) for R/r of 0.999, 0.5, 0.1 and 0; plane, cylinder, cone, ball and torus against one, each against the B-spline form of it.
- [x] The surface of a typed `Torus` with R < r is one of its two parts. (As planned, the outer one alone. A lemon is a face, too: a revolve makes one, and so does the screw of the STEP corpus.) R > 0 is the outer part, the apple; R < 0 the inner, the lemon; what the closed forms find on the other part is dropped. R = r is a horn, whose one bad point is a pole.
- [x] The two tangent tori get a vertex where their edge touches itself, or are refused by name. (They get the vertex. A hair off, where the two crossings leave a sliver between them that lies within the tolerance of both, they are refused by name.)
- [x] The apple revolve makes a typed torus, and the lemon's. The torus primitive stays refused where it was.
- [x] STEP: each part is written as the `DEGENERATE_TOROIDAL_SURFACE` it is, and read from that or from a `TOROIDAL_SURFACE`, whose edges say which part it is.
- [x] Commit: `feat(geometry): tori whose tube reaches their axis`.

**As built, two tangent tori.** The section of two tori whose top circles touch has two branches that touch each other. The search for where they meet went by the sign of the separation's slope at the ends of each stretch, and missed the place when the slope changed twice in one: 278 of 400 random pairs came out with no point there, and nothing said so. Now a stretch is parted where the separation's curvature turns, and the place is found in 387 of the 400, one more a hair off it; the other 12 (tubes almost of one size) are refused. With the circles 3 to 10,000 tolerances off, both crossings are found or the pair is refused; nearer than that the two may count as one.

- A branch marched to the first crossing in the list within a step, not the nearest, and so past one to the other. It takes the nearest.
- A place on two surfaces that cross at a small angle is settled as much more closely as the sine is small: told apart from another branch, it had been off by more than the branches were.
- A branch's tolerance is measured at the peak between the places looked at, too: it was up to 3 % short.

### Task 3: The ball on two faces

**Files:** create `exactblend/Across.{h,cpp}`, `exactblend/Roll.{h,cpp}`, `exactblend/Chain.{h,cpp}`; test `test_ExactBlendRoll.cpp`.

```cpp
struct Rolled {                                    // along one edge, in the edge's direction
    std::shared_ptr<const geo::Curve3> path;       // of the ball's centre
    std::shared_ptr<const geo::Surface> surface;   // what it leaves
    std::array<geo::Pcurve, 2> onFace;             // where it touches the left and the right face
    bool convex; double tolerance; std::string problem;
};
Rolled roll(const topo::Edge& edge, double radius, const math::ModelTolerance& tolerance);
/// The edges that carry on smoothly from those chosen, then groups that share a corner.
std::vector<BlendGroup> gather(const Operand& part, const std::vector<BlendEdge>& edges);
```

- [x] Failing tests: for E1 to E5, a thousand random placements each. The path stands a radius from both faces, the contact lines lie on them, and the surface's normals there are the faces'.
- [x] Closed forms: the ball's centre is where the two faces' offsets meet, and the offset of a plane, cylinder, cone, ball or torus is another of its kind.
- [x] A chain follows an edge through a corner where exactly one edge carries on smoothly between the same kinds of side. `followed` names what it took in.
- [x] Refusals: too large for a hollow, for a face's width (the contact line leaves the face), or for the corner it turns. Each names the edge and the largest radius that fits, where that can be told.
- [x] Commit: `feat(kernel): a ball rolled along an edge`.

**As built.** E1 to E5 are one problem in the plane. Across the edge, in planes square to a line or in half-planes that end at an axis, each face is a straight line or a circle, and so is what it becomes moved by the radius. `sectionOf` finds those planes, and measures that they hold all along the edge; `roll` crosses the two moved faces in them. The lines the ball touches along are whole lines and circles with a stretch marked on them, not courses in (u, v): where a stretch ends is for the face the blend ends at to say (Task 4), and the tool lays the courses. So a face's width is looked at there too: `staysOn` and `largestThat` are what it takes. A chain is followed where the edge's way and the ways its two faces face all carry on. Two radii along one chain are refused.

### Task 4: Fillets with a closed form

**Files:** create `exactblend/Tool.{h,cpp}` (builds the tool body), `exactblend/End.{h,cpp}`, `src/modeling/src/ExactBlend.cpp`.

- [x] Failing tests: the catalogue's E1 to E5, R1, V1 and V2, convex and concave.
- [x] The tool: two sides on the part's own faces, trimmed by the contact lines and the old edge; the blend; two ends. Its edges are made once for both faces. It is checked by `checkExact`.
- [x] An end lies on the end face's surface, as the conventions say. Where that is no plane, the blend's end edge comes from `geo::intersect`.
- [x] Combine, then the checks under "Never silently wrong".
- [x] `RegressionSet.AnEdgeThatRunsIntoARoundWallAtASlantIsNotRoundedYet` has its library half here; the feature's follows in Task 11.
- [x] Commit: `feat(kernel): exact fillets between flat and round faces`.

**As built.** `Body` builds a sound solid from corners, stretches of curves and faces with loops, and lays the courses; the tool is one of those, mirrored for a concave edge. `End` says where an edge's blend ends: on the one other face at its corner, whose own edges it is trimmed to or runs on past. Every blend of the catalogue due here agrees with its formula to 1e-9, and with OpenCASCADE; so do 12,000 random parts of 0.1 to 10,000 with the section worked out apart, and 2,000 whose edge runs into a slanted plane, a ball, a rod, a cone or a ring.

- What is made is held to three things: each blend's face is whole, nothing of the tool's sides is left on the part, and the volume changed by what the tools hold. A hole, a pocket, a boss or a hollow beside the edge is so refused.
- A radius that is too large is refused with one that would fit. (At first with what it can be at most, as the edge and its faces allow; see Task 10.)
- An edge that is nearly smooth, or a radius so small that the blend would stand within twice the resolution of the edge, is refused in so many words.
- Tools whose boxes are clear of one another are applied in one Boolean.
- Two things in the geometry library came of it. Two circles that stand clear of one another are told apart before the closed form is worked out: a quarter to two thirds of the time of a round part's Boolean. A stretch that ends where a curve leaves the tolerance is no longer refused for a rounding more than it.
- A blend takes 4 to 7 ms on a small part, nearly all of it the Boolean's.

### Task 5: Chamfers

- [x] Failing tests: E1 to E5 with one distance and with two, V1, V2, V4 and V5, all twelve edges of a cube (18 faces, 32 corners), a hole's rim from both sides.
- [x] The two lines stand off the edge by the distance on each face, and the surface between them is a plane or a cone where it is one, else ruled and fitted (Task 8).
- [x] At a corner each chamfer runs on until the others cut it, as today: no patch.
- [x] Commit: `feat(kernel): exact chamfers`.

**As built.** `strike` puts a chamfer's two lines where `roll` puts a ball's, and lays a plane, a cone, a cylinder or a flat ring between them; the ends, the tool and what is checked afterwards are the fillets'. What both give is a `Band`. All 19 chamfers of the catalogue due here agree with their formulas, and with OpenCASCADE but for the known four; so do 12,000 random parts with the section, and 540 of 600 whose edge runs into something slanted or round, the rest refused.

- Where one distance is far more than the other, or the faces are round, the flat can leave a face to its wrong side. That is refused, with both distances as they can be at most in the same proportion.
- Chamfers at a corner are each made as if alone, and joined before they are cut. Of 3,000 random prisms with one to all of their edges bevelled, 2,486 were made, all as `ChamferOp` has them or as cutting by half-spaces does. `ChamferOp` made 946 of those, and none that is refused here.
- Refused until Task 7: a corner that the part goes round (an L's top edges at its inner corner), and one with both kinds of edge. Until Task 6, edges that carried on from one another were too.
- One in a hundred of them is refused because two bevels come to the edge between them all but at one point, as where a corner is square to within a few thousandths of a radian but not quite. What would be left there is too small to tell.

### Task 6: Smooth chains

- [x] Failing tests: the slot's rim; a plate's rim over corners rounded by 4 with a ball of 1, of 4 and of 5 (refused); a chain that closes and one that ends at two walls; one edge of a slot chosen gives the same part as all four.
- [x] One tool for the chain: neighbouring pieces share their cross-section edge, which goes when the two blend faces are one surface.
- [x] A budget test: the slot's rim within 12 ms, tool and all, where three Booleans to make the tool take it to 42.
- [x] Commit: `feat(kernel): fillets and chamfers along smooth edges`.

**As built.** A chain is one tool body: its bands lie end to end, and what lies between them where one goes over into the next (an arc of the ball, or a straight line for a chamfer) is an edge of the tool only where the two are on surfaces of their own. A ball as large as a rounded corner leaves an eighth of itself there. Of 12,000 random chains, over arcs and lines, some of them split, round posts and pockets, 6,658 were made, all as the formula has them; 4,612 come back to where they start at a sharp corner and are refused until Task 7; the rest were too large, and what was said to fit did.

- A chain that runs into itself is refused and says what fits: across a narrow place, from its one end to its other, and where the ball is just as wide as what it goes round. So the top of a slot cannot be rounded over in full, by half its width, but by a thousandth less it can.
- **The budget is not met.** The slot's rim takes 16.5 ms rounded and 13.0 ms bevelled, where 12 was asked (`ExactBlendBench`). The tool is 0.5 ms of that. The rest is the Boolean's, more than a third of it in confirming that edges of the one body lie on faces of the other, which here they do by the way the tool is made. That is for Task 10, with the other budgets. *(Met there: 5.1 and 3.4 ms.)*
- **Mended in the intersection library:**
  - Where a wall ends at a smooth corner, the next wall's round edge crosses it at the corner of both their boxes, at a point and no more. One in sixteen random chains was refused for it, since stage 4. Of 20,000 random pairs like that master refuses 4,878 and this 23, all with walls over 1,000 times as round as the blend; none gives a curve that is not there.
  - Where two curves come to a cusp and end. Task 3's own mending of branches that touch had made it worse: of 1,440 cusps it got 190 wrong, with a second point beside the cusp, where master had refused 419 and got none wrong. Now none is wrong and 9 are refused. A test caught it on macOS, whose compiler joins a product and a sum into one step, as the local build that does the same would have. **From here on every change to the geometry library is run in that build too, before it is pushed.**

### Task 7: Corners

- [x] Failing tests: V3 to V7. Every order of the same edges gives the same volume, faces and names. The box with all twelve edges has 26 faces and 48 edges.
- [x] V4: the two blends are cut where they meet. V5 and V7: the ball that touches all the faces, and the piece of it between the blends' ends. V6: the odd edge first, then the other two as a chain over it.
- [x] A group is one tool, built whole. Groups of both kinds of edge are two tools: the inner edges' is joined first.
- [x] What is outside the catalogue is refused by name, with the corner's faces.
- [x] Commit: `feat(kernel): fillets that meet at a corner`.

**As built.** Blends that go over into one another or meet are one body, a `Web`: the bands along the edges, and a `Corner` wherever one of them ends. A corner is one of three things: where a blend ends on the faces there, now one or several (`stopOf`); where two are cut by one another (`mitreOf`); or a piece of the ball that touches all the faces (`ballOf`), however many edges come to it. A box with all twelve edges rounded has its 26 faces and 48 edges. The same edges in any order give the same names: the ball's pieces are numbered by where they lie on the part. An L's corner is done in two passes (`Order`): the inner edge first, and the others on what that leaves, found again there by where they lie.

- All of the catalogue due here agrees with its formulas. So do three kinds of part beside it, each with a formula of its own:
  - random rims of posts and pockets with sharp and rounded corners, each piece with a size of its own where a corner allows it: 2,772 of 2,800 made, all of them right to 1e-10. The rest would leave a face between two blends that is too thin to tell, or are a few hundred resolutions in size;
  - random bodies with flat faces, all edges rounded, by Steiner's formula;
  - corners of two arcs, or of an arc and a line, where rings and rods are cut by one another.
- OpenCASCADE reads all 46 results of the catalogue as Horizon CAD measures them, and makes the same of them but for five that are known. The fifth is new: where four edges meet at a pyramid's tip it lays a fitted patch, and its area is 0.0016 short of the ball's. Worked out by hand, ours is right to ten digits.
- Task 6's chains that come back to where they start at a sharp corner are made now.
- **Refused, by the name of the edge, which has its two faces in it:** three or more radii at a corner that are not all the same, a corner where some edges are blended and one between them is not, both kinds of edge at a corner but for the L's, and an edge that comes to a corner another carries on through.
- **Mended in the intersection library:**
  - Two rods of one radius whose axes cross meet in two ellipses. That is a closed form now, where curves were fitted. Two equal fillets at a corner are such rods.
  - A line past the tip of a cone that is nearly flat could go through it and be said to miss it. The cone's other half is within the resolution there, and the meeting was put on that. CI's fuzzer found it, as a point under such a cone that counted as inside it. Curves are now measured against the half they are asked about.
- A box rounded all round takes 16.7 ms, where 25 is asked. **Bevelled it takes 44**: each chamfer is a body of its own, and they are joined one by one. That is for Task 10, with the slot's rim.

### Task 8: Fitted blends

**Files:** create `exactblend/Canal.{h,cpp}` (the surface a ball leaves along a curve, as a B-spline).

- [x] Failing tests: E6 and E7. Two rods r = 8 and 5 with a ball of 1, at 90, 60 and 30 degrees; a rod cut at 45 degrees; a rod into a cone; an imported B-spline face. Volumes against a quadrature made in the test, and against OpenCASCADE.
- [x] The path is `geo::intersect` of the offset faces where both are typed. Where one is a B-spline, march on the two faces' (u, v) from the edge.
- [x] Across, the surface is an exact arc. Along, it is fitted through the path's points and derivatives, halving where it is off by more than a twentieth of the tolerance. If that takes more than 200 spans on the rods, the fit goes to quintics.
- [x] Equal rods crossing, where the ball's path has a corner of its own, are refused by name if they do not come out.
- [x] Commit: `feat(kernel): fillets where no closed form is`.

**As built.** One way serves E6 and E7, fillets and chamfers. The ball is not found by crossing the offset faces: it is solved for at each place of the edge, touching both faces in the plane square to the two there, whatever they are. Across, the surface is an exact arc (a line for a chamfer); along, spans of degree five through the place, its slope and its bend, halved until they hold to a twentieth of the tolerance at two places between. The crossing rods take 46 to 71 spans (`ExactBlendCases.h`'s sizes), and the edges of B-spline faces that are planes or cylinders in truth come out as those do, to 1e-10.

- The catalogue has 72 cases now, 26 of them new: crossing rods, a rod cut aslant, a rod out of a cone and out of a ball, an oval rod's rim and foot, and a box's corner and a slot's rim with B-splines for faces, each rounded and bevelled. Their volumes are integrals the tests work out themselves (`ExactBlendWalls.h`), to 1e-9 of the part.
- Beside it: 24 random crossings of any size, tilt and place, by the same integral; 13 cases of the catalogue with every face turned into a B-spline; and seven parts written to STEP, read back, blended, written and read again.
- **Where OpenCASCADE differs, it is off.** It reads all 72 results as Horizon CAD measures them. It makes 14 of the new ones otherwise, and three chamfers at a corner as before. Its own fillet where rods cross at 30 degrees is off by a twentieth of itself. What a ball cannot reach there, counted place by place with neither program, is 66.799 at 30 degrees, 30.819 at 60 and 24.190 at 90; the integral says 66.798, 30.818 and 24.189, and OpenCASCADE 63.07, 30.75 and 24.60. Of an oval's rim and foot the volume is a closed form in the oval's length and area, and ours is that. They are listed as known in `occt_blends.py`, with why.
- **Two rods of one size** are refused by name: their edge comes to a corner of its own on either side.
- Crossing rods take 120 to 270 ms rounded and 70 to 175 bevelled, where 80 is asked. That too is for Task 10.
- **Refused still:** a fillet on a part that is all B-splines and has a fillet already (an L's corner), for what the surfaces take to cross. That is a blend on a blend, for Task 9.
- **Mended in the Boolean:**
  - A place where a blend only touches a face no longer makes it start again, unless it divides both. Every fitted blend was done twice for it.
  - An edge that leaves a border as a tangent of it is the farthest from it at its end, and was asked for everywhere but there. And beside a sharp corner it is near the next face too, whose border it was taken to be on. Two fillets that differ by half a percent at a corner leave such an edge, and were refused in the Boolean's words. CI's macOS build found it: the tests of Tasks 4 to 7 drew their random parts with the standard library's distributions, which are others on each platform. They are drawn alike everywhere now. Of 2,800 more random rims 53 are refused, all for the one reason of Task 7: a face between two blends that is too thin to tell.

### Task 9: Blends on blends

- [x] Failing tests: V8 and E8. Fillet an upright edge, then the rim over it, at (4, 1), (2, 2) and (1, 3: refused with its reason); a blend that ends on another; the rim of a hole drilled through a blend; a chamfer then a fillet of its edges; ten such steps in a chain.
- [x] An edge that is already smooth is not rounded: "its faces already meet smoothly there".
- [x] Commit: `test(kernel): fillets on fillets`.

**As built.** A blend's faces are faces like any other, so nothing had to be added for them. The catalogue has nine cases more, each by formula and by OpenCASCADE, and `test_ExactBlendOnBlend.cpp` a part of thirteen steps, eleven of them blends, each of which takes off what its formula says to 1e-9 of the part. Both edges of a crossing rods' bevel, which is a fitted face, are rounded too, alone, one after the other and together, to the same volume.

**As built, a sliver of a net.** One case was refused and should not have been: an L's corner with B-splines for faces ("the surfaces take more subdivision than is allowed"). The band's box started 5.6e-13 before a knot, and a span that short has control points whose differences are rounding's, so its normals point every way and no bound holds. Such a span was left out up to 1e-13 of its parameter; now it is by its length, up to a thousand times the rounding of its points and never more than a hundredth of the tolerance. A box that starts anywhere from 1e-15 to 1e-7 beside a knot is tested.

**As built, OpenCASCADE.** One new case differs: the rounded rim of a hole 1.5 round through a fillet of 6. What a ball of 0.4 cannot reach there, counted place by place with neither program, is 0.94159; the formula and this kernel have 0.941586, OpenCASCADE 0.959134.

**As built, a limit.** A rim as large as the round corner it goes over is made where the corner is a cylinder. Where it is a B-spline that only runs like one, the largest that fits is found by search, and "at most 1.999" is said of 2.

### Task 10: Changing radii, random parts and budgets

- [x] R3: a radius given at places along the edge, straight between them. Between two planes the surface is a cone and exact. Otherwise it is fitted. `FilletOp::executeVariable`'s tests pass on it.
- [x] Random blends on stage 5's random solids: 20,000 edges, each right by its own checks and by OpenCASCADE's volume for 500 of them, or refused by name. The grid seeds too, and three sizes of part.
- [x] A fuzz target, `fuzz_exact_blend`, beside the Boolean's.
- [x] Budgets, Release, on the machine stage 5's were set for:

  | Case | Budget |
  |---|---|
  | one straight edge, or one rim | 4 ms |
  | a slot's rim | 12 ms |
  | a box, all twelve edges | 25 ms |
  | two rods crossing | 80 ms |
  | one edge in a part of 500 faces | 45 ms |

  Each overshoot is a ruling with its numbers. If the last fails, check and measure only the faces that changed.
- [x] Second readers over Tasks 1 to 10. Commit: `test(kernel): random blends, and what they cost`.

**As built, changing radii.** `BlendEdge::radii` gives the radius at places along the edge, as parts of its length. What is left at each place is the round of the ball there, in the plane of the two faces' ways out, from where it touches the one to where it touches the other. It meets both faces smoothly, two stretches share one round where they meet, and between two planes the surface is a cone, exact with two rows of points. An edge has a face for each stretch along which the radius goes one way: `<feature>/fillet/<edge>/<k>` where there are several.

- The edges that carry on from one whose radius changes have the radius it ends with there. Where two such laws meet in different radii the edge is refused, and so is a closed edge that does not end with the radius it starts with.
- The catalogue has six cases more, a box's edge, an inner edge, two rims and crossing rods among them. The rods' volume is an integral over the walls and the round, worked out in the test from the edge's length and nothing of the kernel's: 3.048836646, and the kernel has 3.048836639. `test_ExactBlendChanging.cpp` adds slanted ends, an oval's rim, a slot with two lines that change, a mitre, and what `FilletOp::executeVariable`'s tests ask.
- **OpenCASCADE** lays a smooth law through the radii it is given, so it is given the straight one at 257 places. Along straight edges it comes to the same volume: 2e-7 of 10. Round a circle its radius does not run evenly with the length: the one its own law has at 22.5 degrees stands at 22.33. Those are listed as known, with why.
- **Not supported yet, by name:** a radius that changes at a corner where three or more edges are rounded, and along an edge that is done in passes with others (an L's corner).

**As built, the budgets.** All of them are met. A blend's Boolean spent most of its time finding again what the bodies say already, for a tool is made from the part it is applied to:

| Case | Budget | Before | Now |
|---|---|---|---|
| a box's edge, rounded / bevelled | 4 ms | 3.2 / 2.6 | 1.5 / 1.2 |
| a rod's rim, rounded / bevelled | 4 ms | 4.8 / not timed | 1.2 / 1.2 |
| a slot's rim, rounded / bevelled | 12 ms | 9.2 / 7.4 | 5.1 / 3.4 |
| a box, all twelve edges, rounded / bevelled | 25 ms | 16.8 / 43.9 | 10.8 / 20.5 |
| two rods crossing at 90, 60, 30 degrees, rounded | 80 ms | 162, 196, 262 | 41, 56, 63 |
| the same at 60, bevelled | 80 ms | 135 | 71 |
| one edge in a part of 500 faces | 45 ms | 93 | 43 |

- **On one surface.** An edge of the one solid beside a face on the very surface that a face of the other is on lies on that; two edges that are all of one curve are one; and two faces on one surface share what both have of it. Nothing of it is searched for. A course that an edge has already on a surface is not fitted again.
- **What only touches.** Whoever makes the tool tells the Boolean which of its faces have but an edge in common with which surfaces (`Known.h`): a fillet's with the planes, rods, balls and cones it rolls on, a chamfer's with planes. That search was the slowest there is, for two faces that go over into one another touch all along. Of 186 fillets with extreme changes of radius, eight more are made for it, and the slowest takes 0.6 s and not 3.4. Rings and B-splines are searched as before: a ball that rolls on such a one may meet it again.
- **The volumes that are to add up** are summed over all the faces at once (`detail::sumOfVolumes`), and a face that two of the solids have is left out where it cancels. That took two thirds of the time in the part of 500 faces.
- **Blends that run on into one another** are joined two by two and not one after another.

**From macOS.** Two of the random tests failed there on Task 9's head, and nowhere else: several draws in one call are taken in the order the compiler likes, so Clang had other parts than GCC. The parts were right. The one test compared with cuts by blocks ten times as large, whose resolution is coarser, and off by 8e-9 of 994; it now compares with what is behind the planes, to 1e-10. The other looked for an edge closer than the part's resolution. Every draw now has its place in the order, and the kernel's tests are run in a Clang build with fused arithmetic as well.

**As built, random blends.** 5,000 parts of two random solids each, joined, cut or crossed, half of them on round numbers: flush, touching and round one axis. Four blends are asked of each, fillets and chamfers of up to four edges, from a third of the part down to a three-hundredth: 15,864 blends of 20,700 edges. 11,099 are made as asked, and 3,685 more at the size that their refusal says would fit. None is wrong, and nothing crashes. `test_ExactBlendRobust.cpp` runs some 800 of them, and at three sizes of part, from 1e-3 to 1e5; the whole sweep takes seven minutes and is run by hand (`ExactBlendSweep`).

- **What a blend is held to** (`ExactBlendOracle.h`) uses none of the kernel's own finding: a place is taken where the ball that touches both walls does not come, or the flat cuts it off, by Newton's method on the walls' distances alone. Each face of the result is to lie where that says, and each random place about the edge is to be in or out as it says.
- **OpenCASCADE** makes 331 of 500 to the same volume. 128 it does not make, or not a solid that it finds valid. In 41 its volume is another; those were held to the definition at 5,000 places each, and ours are right. It reads all 500 of our files as we measure them but for one, where it is off in a torus's area: what its own edges enclose there is what we have. The interop job does this on every run, and fails if fewer than half are the same.
- **Some 130 of the 15,864** end in a refusal that says nothing of the part: a branch that cannot be followed, two surfaces that take more subdivision than is allowed. They are refused safely and left at that.

**As built, corners that lean.** The sweep's first finding: where the round of a corner leans, as an upright edge's does on a drafted box, two blends that go over into one another do not meet in one plane across them, and were refused or left a gap. Two fillets are now stopped where the ball touches the smooth edge between the walls. Two chamfers get a piece of their own between them (`<feature>/chamfer/<edge>/over:0` or `:1`). The catalogue has a drafted box's rim and foot, by an integral of their own (`ExactBlendDraft.h`). *A limit:* in a tight corner that leans strongly the largest fillet that is made is less than the ball that would fit: at a radius of 2 and a lean of 0.3 it is 1.68. It is refused with that size.

**As built, what a refusal says.** "7.5 would fit" is a size that has been made and checked, not only one that its bands and corners allow. It is not always the largest: "it can be at most" was said before, and was not always true. A blend that would run into itself says so, with the largest that does not, and no longer that its body is not sound. One refusal took half a minute: a missed step halved the ball's steps for good. It takes 0.15 s.

**As built, the fuzz target.** `hz_fuzz_exact_blend` reads a solid, or two joined, cut or crossed as `hz_fuzz_boolean` reads them (`FuzzSolids.h`), and one to three blends one after another, each of up to four edges of what the last one left: fillets of one radius or of one that changes, and chamfers. One that is refused is asked for again at the size it says would fit. What is made has to be named throughout, enclose something, and be what `ExactBlendOracle.h` says, which now holds a round whose radius changes to its definition too: each place of it on the round of the ball that the edge's length says is there. An input is up to a second in Release and near a minute in CI's sanitized build, so it has a time limit of its own there. It found:

- **A radius that changes along an arc** was refused far too soon, after ten seconds. Past the edge's end its length is measured straight on, but how fast the ball grows there went by the arc, which bends on. The band's ends said one thing and their slopes another, so no span was ever good enough: 5,000 of them for a wedge of a ball of 0.5, and nothing above a radius of 0.08. Now it is 40, takes a twentieth of the time, and goes up to 0.2.
- **Three quarters of a small chamfer's time** went into one question: whether its tool faces out. A sliver's volume is too small for the coarse integral to say, and the fine one integrates every fitted face to ten digits. A line through the tool tells (`facesOut`), and what it does not find right is measured as before.
- **A piece of a long B-spline** was cut out of a copy of all of it, for each knot put in, and that is done for each halving of a course round a place. Only the spans it is of are copied now.
- **A refusal could take three quarters of a minute.** On a bevelled free-form patch each blend takes three seconds, and the search for a size that fits made twelve, down to the last of four digits. It now ends within a hundredth of the largest, and begins no other once those before it have cost some three seconds of work. That is counted in the kernel's own steps (`workSoFar()`) and not by the clock, so what is said is the same on every computer. The intersection library counts its steps for it (`SurfaceIntersection::steps`), those of the search for a region that two surfaces share too, which had also not listened for a cancel.
- **A blend that was cancelled halfway** threw an error at its caller and did not say "cancelled". Only a cancel before it began had a test. It now has one from its beginning to its end.

**As built, the second readers.** Four read it, each with probes of their own: chains and closed forms, fitted blends, corners and order, and the library under them. What they found is mended and has its test, unless it is under the limits below. `test_ExactBlendMany.cpp` and `test_ExactBlendFitted.cpp` have most of them.

- **Made wrong, and not said:**
  - Where an edge comes near itself, at a neck too thin for the ball, the ball's path turns back along the edge's other side and closes. That was taken for the whole edge, and half the part was cut off. The ball now has to have gone by all of the edge.
  - Where another body's edge lies in the same place as a chosen one, the second step of a corner could round that instead. Edges are now looked for again by name and by their two faces.
  - What two surfaces had been found to do where they touch was remembered by their addresses, past the surfaces' lives. A new one at an old address took over the answer. That could leave faces of the blend standing in a bore's air.
  - A circle lying on a torus could be missed for a rounding of its last sample.
  - The error said of a very thin tapered disc's volume, and of a sum of volumes far from the origin, was less than what they were off by.
- **Refused, and should not have been:**
  - An L's corner at one end of a step and not at the other; two corners in one place; two blends that touch without a corner in common.
  - Rods cut aslant, and knobs of many lobes, whose edge bends closer than the ball's centre runs. The ball's path is now laid step by step, each halved where it cannot be fitted, and checked between the walls' knots.
  - A B-spline face that the ball leaves by more than half its width. It is followed as far as the ball needs.
  - Fitted blends of parts a thousandth in size, or far from the origin.
  - Two boxes that touch at one corner, and walls of many waves, both in the intersection library.
- **A reason said a hundred times.** A search that failed at many places for one reason named them all, over pages. It now names three.
- **A solid that touches itself.** A revolved profile with one corner on the axis, and a ring whose hole is a point, had one vertex there for both sides. It was not a sound solid, and every Boolean refused it. There are now two vertices in one place, and both can be cut, even by a plane through that point.
- **The checker had holes, and was mended too.** `ExactBlendOracle.h` said nothing of an edge with ends where the ball's path stopped short past one of them: all there was taken to be well. The neck above was found on an edge that closes, and with the holes stopped on edges with ends as well. A fitted edge's places counted as past its end. The sweep did not try the sizes that refusals offer. All of these are mended, and tests ask the checker itself, on both sides of a neck. Its false alarms are gone too: at a closed edge's seam, where one blend covers what another would have taken, where the ball is nearly as large as the pipe it is in, and across a groove from a flat.
- **A pole on a blend's or a cut's border** stays a corner. Joined into one smooth edge, the face could not be measured.

**Known limits, all refused with a reason and nothing made:**
- Edges that miss being smooth by 1e-6 to 1e-3 radians. A slot drawn so has to be drawn tangent.
- An edge through the pole of a ball that is a B-spline.
- A very wide flat beside a narrow B-spline strip, a wall whose waves are far finer than the ball, and one that waves right up to its corner.
- A cone with a cap of a radius of 1e-5, and a cut within a thousandth of a horn's cusp.
- A circle that touches the axis between its ends. Drawn to start there, it is made.
- Reasons for a part far from the origin give places from the part's middle.

**Mended on the way:**
- In the intersection library, a curve that closes only within the tolerance was not taken as closed. One that lay along it past that place was said to lie along all of it, 6 off in the test that has it now.
- The mass of a fitted face far narrower than it is long was said to be surer than it is: its control points' rounding was not in the estimate.

---

## Part 2: the switch for fillets and chamfers

### Task 11: The build

**Files:** `FeatureTree.cpp` (`FilletFeature` and `ChamferFeature::applyExactly`), `BuiltPart.{h,cpp}`, `ExactPrimitives.cpp`.

- [x] Failing tests: a part stays exact through a fillet and a chamfer, and through what follows; the bracket sample is exact; a fillet on a loft still runs on facets; a refused blend names its feature and its edge.
- [x] A blend's facets are cut across its arc as finely as the feature asks (`arcSegments`, `chordTolerance`), which no longer shapes the part.
- [x] A chain that took in edges says so in the feature's note.
- [x] The cone's one threshold.
- [x] Commit: `feat(document): exact fillets and chamfers`.

**As built.** `FilletFeature` and `ChamferFeature` hand their edges to `exact::fillet` and `exact::chamfer`, body by body (`BuiltPart::blend`), where the part is exact. A fillet's segments and tolerance say only how finely its facets are cut. A blend that is refused fails its feature with the kernel's reason, and the part before it stays. A fillet of a loft or a sweep runs on facets as it did.

- **A chain.** The feature tree says "OK, edges added: 2" of a fillet or a chamfer that took in the edges that run on smoothly from those chosen, with a line of explanation on the item.
- **The cone's threshold** is `PrimitiveFactory::coneRadii`, which the exact cone and the one in facets both ask.
- **The bracket sample** is exact through its fillet.
- **The view** draws a chamfered part from its exact faces. What still makes it change to facets is a loft, as its test now has it.

### Task 12: Cusps, and what still has no mesh

- [x] Failing tests: each item of the carried list's three rows on meshes, and the 8 random parts of stage 5 with a cusped face, shown from their exact faces.
- [x] The mesher grades toward a cusp, down to where the face is thinner than the chord tolerance, and stops there. A budget refuses a face that would take too many triangles, with the reason.
- [x] The horn revolve builds. `ExactConstruction`'s regression entry for it goes.
- [x] Commit: `feat(modeling): faces that come to a cusp are meshed`.

**As built, the mesher.**

- **Rows close up towards a point** as fast as the face narrows there, down to where it is thinner than the chord tolerance, and end there. Horns, apples, lemons, slices of all of them, and the cut faces whose two edges leave a corner along one another are meshed. A lemon slice that took 200,000 triangles and 23 s takes 308 and 3 ms.
- **A face too fine for its budget is refused before its first triangle,** with the reason.
- **Slivers:** where two of a face's edges are within their tolerances of one another, their points are laid so that they do not cross, and a face with nothing between its edges has them cut until it has. How far a triangle turns is not asked of one too thin to say.
- **A round of refinement costs what it changes.** It looked at every triangle, also where a front of splits went round a face a cell at a time. The same meshes are a sixth quicker. One that was given up after a minute, at a hundred-thousandth of its size, is made in 3 s.
- **Uneven parameters:** a face fitted along an edge has that edge's parameter, and that may run a hundred times faster in one place. Its columns are laid by what each place needs.
- **Measured** on the 10,552 solids and 51,253 faces that the random blends leave, at 1e-4 of their size: all meshed, where 90 were refused, watertight and right in volume. 158 million triangles for 174 million.
- *Left:* a ball's face takes two to seven times the triangles it needs. The mesher holds the surface at each side's middle in (u, v) to that triangle, also where that place lies over the next one. Asking instead how far the side is from the surface took 29% off the whole sweep, but that is another promise than the one it gives. It is for stage 7.

**As built, the facets.** What crossed where two faces leave a curve along one another:

- A touch that lands beside a corner already there is that corner.
- Arcs of one circle that overlap, each another face's, are cut at the same places.
- Where facets fold over, their edges are cut alike before they are cut finer.

So a groove whose tip reaches a face, a pin that ends on a ring's own circle and a hole along a rim build. *A limit:* a pin of 2.9 in a ring whose hole is 3, at 16 facets to the turn, is refused: "two of its faces cross". At 32 it builds.

**As built, revolves.** An arc that touches the axis, or starts there along it, is turned: a horn, each side of the touch a face (`…/piece:0` and `:1`). *A limit:* an arc that touches the axis and ends a hair past that, still on it to the model's resolution, says so.

**As built, the random parts.** All 2,000 are exact and shown from their exact faces: 14,216 steps, none noted. 877 steps are refused, each by a rule that says why. 17 shells are lost (they leave an open body); they are Task 15's. The parts that failed on the way are pinned in `test_RandomParts.cpp`.

**As built, the fuzzers** make horns too, and have one cut through its cusp among their seeds. The grid that takes its extent from 17 places along each edge stays: no fault is known from it.

### Task 13: Saved files, and everything that reads a part

- [x] Format 34 says that a file's names come from exact blends. In an older one, a part with a fillet or a chamfer is read once by the rules of format 33 (`FormerNames`): a whole face or edge is kept, a facet or a piece that is gone is reported, nothing is moved.
- [x] A fillet of fewer than 4 segments is reported when an old file opens, as the spec says.
- [x] An old fillet that now takes in smooth neighbours is reported too.
- [x] STEP writes blends as the cylinders, tori, balls and B-splines they are, and the curves of edges on their faces. OpenCASCADE reads back the same volume and area.
- [x] Drawings and the display show a blend's smooth edges as tangent edges, by the switch sheets already have. Mates, measuring and hole callouts read a rounded edge's radius.
- [x] Commit: `feat(fileio): format 34, and references across exact fillets`.

**As built, old files.** Beside what the plan lists, an old reference may be to an edge that is smooth now (two facets of one round met there), or to a line of a round face. Neither is an edge to blend. The blend leaves it out, says so, and goes on with its others. The names of 2,000 random parts of format 33 were read back and compared with where they were. No name went to another face or edge. 1,927 of the parts build. Of the other 73, 63 had a blend on nothing but folds between the facets of one round, 2 on an edge the blend before it takes all of now, or that a coarse rod of 8 sides alone had, and 8 are refused for what the reason says.

**As built, STEP.** Each edge of a curved face goes out as a `SURFACE_CURVE` with its course on that face, or a `SEAM_CURVE` with two. A course must be in step with the edge: at one parameter both are at one place. Ours go by their own length, so `geo::pcurveInStep` lays them out anew, from the edge itself, to 1e-7. A plane's have none; every reader finds those exactly.

| | Before | After |
|---|---|---|
| Farthest OpenCASCADE has an edge off its face, 1,657 files | 0.075 mm | 0.0000086 mm |
| Files with an edge farther off than 1e-6 | 482 | 2 |
| All those files | 44 MB | 93 MB |
| The impeller: size, time to write | 0.4 MB, 0.003 s | 2.1 MB, 0.15 s |

The first try wrote 20 MB for the impeller and took 3.2 s. An imported edge stands off its face by up to a few hundredths of a millimetre, and the place beside it on a bent face moves at a rate of its own; with the plain rate, the cubics had to be ten times as many for ten times the accuracy. *What it showed:* OpenCASCADE's own area of a torus is off by up to 2e-3 in four of the random blends. What its own edges enclose, by Green's theorem, is our number.

**As built, readers.** Nothing had to change. `test_BlendReaders.cpp` holds it: over five parts, every edge is drawn as a tangent edge just where it is smooth, a round edge's radius and centre are read exactly from a sheet and for a mate, and a hole with a rounded or bevelled rim can still be called out. *A limit:* a ring-shaped fillet has no frame for a mate; its round edges have.

### Task 14: The regression set, and part 2's gate

- [x] Every sample, old part, suite and the 2,000 random parts, on both kernels. Stage 5's list of ten lost blends is empty again. What built before and does not now is listed with its reason.
- [x] Volumes that moved are checked against the closed form or OpenCASCADE: the rod with a flat and the cut ball should move, by the amounts in the table above.
- [x] The bracket sample no slower than before stage 5 at 32 facets to the turn (8.4 ms). *Not met here; met to 0.2 ms in Task 17:* see below, and there.
- [x] Pictures: a rounded box, crossing rods, a slot, a bore through a fillet. Second readers. The CHANGELOG in a user's words.
- [x] Commit: `test: the regression set for exact fillets and chamfers`.

**As built, the regression set.** `test_RegressionSet.cpp` builds every sample and old part as before and exactly. What the facets had wrong is a test of its own now, `BlendsThatWereWrongOnFacets`: the rod with a flat, the cut ball, the rod's rim and a hole's rim, each to 1e-9 of its closed form. *What built before and does not now: nothing.* The ten blends that stage 5 lost are made.

**As built, the bracket.** A rebuild takes a quarter longer than before this part at 32 facets to the turn: 15.4 ms where part 1 took 12.2 on the same machine, which is about 10.8 ms by the budget's. At 256 it takes 54 ms where it took 119. Of its work, a fifth is the exact fillet, a fifth the two holes, and nearly another the facets of each hole and extrusion, which nothing reads once the part is exact. They are there for the shell and the draft. When those are exact (Task 17), a feature's facets are only made where something asks for them.

**As built, random parts.** They stopped at their fillet. Seven in ten now go on for up to four features more, and some of those are rounded again: 16,979 steps for 14,216. 15,934 end exact and none is noted. 1,026 steps are refused, each by a rule that says why, and 17 shells are lost, as they leave the part open (Task 15). It found:

- **A side that a hole just touches.** A bore or a round that comes up to a flat side touches it along a line. That line divides whatever is flush with the side, but was no edge of the side itself, so the two did not have the same regions. Every join and cut there was refused, and a mirror about that side. The line is on both faces now (`Flusher`).

**As built, what review found after part 1 was merged.**

- **The search for a size that fits** had its limit only once a whole blend was tried. What came before it, a surface fitted to every wall at each of forty sizes, had none, and took minutes on a rim of 32 spline faces. One limit holds for all of it now (`Search`), and the ball's steps count in it.
- **A short piece of a spline** came back as the whole of it, where its parameters ran over less than 1e-12.

**As built, rims of many spline faces.** Some were refused with "a branch cannot be followed past". Where one round goes over into the next it touches the next one's wall, along a stretch too short to be found by going along it. The Boolean is told of such contacts, but only for planes, cylinders and the like. A B-spline that is one of those everywhere, to a twentieth of the tolerance, counts as it now. All of 42 such rims are made, of 20 to 48 sides, in half the time. *A limit:* walls that are of no kind are still followed, and a rim of many short ones could be refused.

**As built, the pictures** are one file, `docs/superpowers/notes/images/exact-kernel-stage6.jpg`. OpenCASCADE reads all four from their STEP files as sound solids of our volume, to a hundred-thousandth of a cubic millimetre.

**As built, what part 2's second readers found.** Three read Tasks 11 to 14: old files and names, the mesher, and STEP with the kernel. Fifteen findings held up. Each is fixed and has a test.

- **A reference could move without a word** where the feature that had numbered the pieces was deleted or suppressed after the file was read, and the part was built again. A sheet's dimensions and an assembly's mates could too. A file now keeps the features it was saved with (`formerFeatures`), and a numbered piece waits, or is said to be lost, while one of them is gone.
- **A round that was 4 to 15 flats to the turn** was not said to be round now, where it had been a rod or a hole and not a fillet; and one that is still in facets was.
- **A very fine chord tolerance on a fillet** took minutes to cut into facets. A face is cut into 32,768 at most.
- **A fillet narrower than the chord tolerance** was drawn folded over itself, with thirty times its area, and one round the rims of a cross hole took up to seventy times the triangles it needs. Both came with Task 12's cusps: a strip that is thin all along was taken for one that comes to a point.
- **A horn of a thousandth** (a circle turned about its own tangent) could not be built: the sewer dropped the smallest facets beside its cusp.
- **STEP courses.** Three were written in the wrong place. Past the join of a closed B-spline wall one was up to 1.6 mm off. A closed edge that runs back down a B-spline with uneven knots was up to 1.4 mm off. And both sides of a ring's long seam were written in the same place once the ring had a hole.
- **A cut flush with a side that a hole touches** was refused where it reached less than a twentieth of the line of touch: the hole's wall and the side stand apart too little there, and were not looked at farther out.
- **The search for a size that fits** was limited by a count that followed neither the time nor the part: the rims of 64 plain holes were refused after a fifth of a second with no size, and those of a bore through a waved wall after ten seconds. It counts places on B-splines now, which is where the time goes: over 477 blends that is within a factor of two of the time taken.

Random parts, tried to confirm the fixes, showed five more:

- **A closed B-spline face came apart where it was moved** far from the origin: its two ends were compared more closely than a place there is rounded to, so it was closed no longer, and the part was wrong without a word. A fillet where two rods cross was, in three of 18 sizes, eighty metres out. Ends that meet are now one row of points, which no move can part, and a blend made at the origin is checked again where it goes back to.
- **A horn turned part of the way round** was refused in three cuts of four: its cusp was met from above and from below, and the two were put in one order round the corner.
- **Some horns had no poles where multiply and add are one step** (Apple's processors), and were not drawn. Part 1 has this too.
- **The mesh of a needle's tip** halved the long sides, which do not bend, until it was refused.
- **One ring in a thousand cut by a ball could not be drawn**: the edge's course on the ball turns sharply beside the pole, and the search for the edge's places on it stopped at the turn. A course that is not its edge's at all is said to be so at once, where that took minutes.

Two more came to light in part 3's work, and are mended here:

- **One slanted hole in two hundred could not be shown,** so its feature was refused. Its rim closes on itself, and the place of the rim's end on the hole's wall was looked for by the nearest of 64: its start is as near, a whole turn off. Stage 5 has this too.
- **A fillet could join up what a cut had parted.** The pieces of a body are rounded one by one, so one filled up its corner through another that stood there, and what they shared counted twice. It is refused.

**Found while part 3 was written, and fixed here:**

- **A blend took the copies of its edge too.** Where a pattern or a mirror had left copies as bodies of their own, each body was asked for the edge's name by itself, and a copy's goes on from it. So a fillet on one body rounded all of them, on `master` too. A chamfer did not until this part. Now a name is looked for in all the bodies at once. A fillet of an older file names the copies it rounded, so the part is what it was.
- **An old reference could still move.** One to a stretch of a cut edge was read as all of the edge while the cut was suppressed, if a fillet and another cut had met the part. One read when a feature had since been moved past another, or deleted between two saves, went by the order there is now. And one to half of the rim a shell leaves was the other half where an exact chamfer came first. The first waits for the cut to be back; the others are lost, and said to be.
- **Half an edge was taken for all of it,** on `master` too. Where a cut had left an edge or a face in two and a body joined flush ran one half on, a name for the whole found that half alone, so a chamfer was on half its edge with nothing said. It finds the half that ran on and the pieces that are left.

*Left as they are, and safe:* two rods of almost one size (8 and 7.99) refuse a small fillet with a message that helps nobody; a mesh beside a horn's cusp can be refused as facets where it is drawn; a handful of courses in a thousand cannot be laid out to a tenth of a nanometre on a part of a kilometre, and are left out of the STEP file, whose reader lays them out itself; a patch over one of several corners is numbered by its place, so it can be lost when a corner before it goes.

---

## Part 3: shell and draft

### Task 15: New surfaces under the same faces, and shells

**Files:** create `ExactReface.h`, `exactblend/Reface.{h,cpp}`, `exactblend/Offset.{h,cpp}`.

```cpp
/// @p solid with each face on the surface given for it, its edges and corners where the new neighbours
/// meet. A face left out is where it was. Refused where a face, an edge or a corner has no place left.
BlendResult reface(const topo::Solid& solid, const std::map<const topo::Face*, std::shared_ptr<const geo::Surface>>& surfaces);
```

- [x] Failing tests: S1 to S4. A box 20 × 20 × 10, wall 1, top open: 1,084. The same with an upright edge rounded by 4: 1,067.046450. A cylinder r = 5, h = 10, the same way: 106π = 333.008821. A rod on a rod, against OpenCASCADE's `BRepOffsetAPI_MakeThickSolid`.
- [x] Two faces that meet smoothly keep doing so: their new edge is the old one moved along the common normal, not looked for as a crossing.
- [x] An outer rounding the wall is as thick as, or thicker than, has no inside: its face goes, and its neighbours meet in an edge.
- [x] The shell is the part less its inside, by one exact Boolean. An open face's side of the inside stays where it is, so that the inside comes through flush. *(Not moved out, as this said: see below.)*
- [x] Too thick a wall is found by the new solid's own check and refused, naming the faces.
- [x] Commit: `feat(kernel): exact shells`.

**As built.** `exact::shell` moves every face that is not open in by the wall (`Offset`), finds where those meet now (`Reface`, on a `Net` of the body's faces, edges and corners), and cuts that out. A plane, cylinder, cone, ball or ring stays one, and a B-spline is fitted to a fiftieth of the tolerance. `test_ExactShell.cpp` has 41 shells, each with its volume by formula to 1e-9 of the part. The far side of a part is worked out at the origin, as a blend is.

**As built, what this plan had otherwise.**

- **An open face stays where it is.** Moved out, it had to be told how far, and the inside could come out of something else on the way. In place, the two are flush, which stage 5's Boolean is exact on.
- **A wall beside an open face that it goes over into smoothly** ends square to it, on a face of its own: `<feature>/end:<face>`. A rounding thinner than the wall has no inside, so there the wall beyond it comes up to the open face; where that would come out of the part, it ends square as well.
- **Where an open face meets a wall in an inner corner,** the wall ends on what the open face's surface goes on as.

**As built, what goes.** A face is taken out when it is turned over, both its sides having passed one another, and its neighbours meet in its place. Where that is a corner of four faces or more, it comes apart into several with a short edge between, whichever way round fits; and a ridge between two that shrinks past nothing turns the other way. OpenCASCADE confirms the two cases of it in the catalogue. That a face has gone rightly is checked: from places all over it, a wall's thickness in, there has to be a nearer wall or the hollow itself (`Room`).

**As built, random shells.** Random parts of the blends' sweep, half of them blended, hollowed from a three-hundredth of their size to a quarter. Each is compared with how far places all over it are from the part's own faces (`ExactShellOracle.h`). Of 11,316 shells, 5,998 are made, and none of them is wrong. Of the 5,318 refused, 3,613 leave no hollow at all, by the same measure. One that is made takes 9 ms at the median, 0.6 s at the ninety-ninth of a hundred, and 3.7 s at most. It found, all mended and pinned:

- four shells that were solid where they should be hollow, or had a hole in the wall, because a face had been taken out with some of its room still there;
- a crash where a corner comes apart in an edge of no length;
- later, in 2,743 more, two that were not open where asked: a bevel narrower than the wall, opened with the face beside its ends, took that face with it. The two have the same two edges between them; now only the one whose sides have passed one another more goes, and `Room` looks beside open faces as well.

*A limit:* of the shells that would leave a hollow, two in nine are refused: where faces that were no neighbours would come to meet, or the hollow would fall into two at a point or an edge. The reason names the faces.

**As built, OpenCASCADE.** `tools/interop/occt_shells.py` compares the catalogue and 300 random shells in CI, each made in a process of its own, as one of them did not come to an end in OpenCASCADE. Of the catalogue's, it makes 32 to our volume, some only when asked in one of three ways, and none to another that is right; the nine it does not make are listed with why. What it reads in our files is what we measure, in all 341. Of the random ones it makes 149 the same. In most of the others it gives back the part as it was.

### Task 16: Drafts

- [x] Failing tests: D1 and D2. A cylinder becomes a cone; a hole in a drafted side stays round where its own face is not drafted; a drafted side with a blend at its foot. The flat ones against OpenCASCADE's `BRepOffsetAPI_DraftAngle` too.
- [x] A side tilts about the line where it crosses the neutral plane, or, round, about its circle there. Which way is out counts the holes, as stage 5's `topo::signedVolume` does.
- [x] Commit: `feat(kernel): exact drafts`.

**As built.** `exact::draft` leans every side (`Slant`) and lets `Reface` find where the faces meet then, as a shell does. In each plane across the pull the outline of the sides grows by one distance all round, height × tan(angle), which is what the faceted `Draft` does. So a flat side stays flat, a cylinder or a cone along the pull is a cone, sides that go over into one another smoothly still do, and a hole gets narrower where the part gets wider. A side is a face that nowhere faces more than 30° up or down the pull. Any other side becomes a B-spline, fitted within the tolerance. `test_ExactDraft.cpp` has 31 drafts, each with its volume by formula to 1e-9 of the part.

**As built, what this plan had otherwise.**

- **The angle is added to the lean a side has,** as it was in the faceted draft, so that a part that is drafted twice leans by both. OpenCASCADE's angle is measured from upright instead, and with the other sign.
- **A fillet along a side is made again.** "A drafted side with a blend at its foot" cannot keep its face: the round is told by its shape (`Rolled`), whoever made it, taken out, and laid along the leaning sides with the radius it has. So it may be in more or fewer pieces than before, numbered as they are; saved references to such a piece are for Task 17's switch to report.
- **A round between two sides,** upright or not, is a side itself, and leans with them: its radius grows or shrinks.

**As built, the volume check.** A drafted spline side has many short knot spans one way and few the other; `ExactMass` now integrates along the way with fewer places, but for a face with a pole. A tilted rod's drafted fillet went from 2.4 s to 0.35 s.

**As built, random drafts.** The blends' random parts, half of them blended, each about three neutral planes and angles, compared place by place with what a draft is (`ExactDraftOracle.h`). Of 7,477 that are made one was wrong, and is mended: a ball cut exactly halfway faces 30° up at its rim, so rounding said whether it was a side. One that is made takes 12 ms at the median, 0.8 s at the ninety-ninth of a hundred, and 3.1 s at most. *A limit:* of what has a side to lean, three in ten are refused: a face or an edge would have no place left, a side goes over smoothly into a face that is neither side nor round, or a round cannot be laid again along the leaning sides. The reason names the faces.

**As built, OpenCASCADE.** `tools/interop/occt_drafts.py` compares the catalogue and 200 random drafts in CI, each made in a process of its own: OpenCASCADE ends the process on a cone with its tip, and on some parts. Of the catalogue's 52, it makes 19 to our volume and none to another that is right; the others are listed with why. It leans no side that a round goes over into at its end, and it keeps a corner in one that comes apart when its faces lean, so that its solid is not valid. Of the random ones it makes 142 the same. It found that a cone which narrows upwards was left out of the STEP file, with a report: `StepFormat` now writes any cone.

*A limit:* what it reads in our files is what we measure, but for one random draft in which a border passes 0.0005 mm from a ball's pole. Our own reader takes that file with a tolerance of 0.00046 mm.

### Task 17: The switch for shell and draft

- [x] `applyExactly` for both. `Shell::Method::Prism`, which files older than the offset shell carry, builds through the exact one too: the shape is the same, and its names are read once by format 34's rules. *(Its names are lost instead: see below.)*
- [x] The regression set again, with shells and drafts after blends and before them. The readers' chains from the Review Focus.
- [x] Budgets: a shelled box 8 ms; the shelled bracket 40 ms; the bracket itself 8.4 ms, carried from Task 14: no facets of a hole or an extrusion where nothing reads them.
- [x] Commit: `feat(document): exact shells and drafts`.

**As built, the switch.** `ShellFeature` and `DraftFeature` have an `applyExactly`, and `BuiltPart` does each to every body that has an open face, or a side. A part leaves the exact form now only for a loft or a sweep. A feature's facets are made only where something asks for them.

**As built, what this plan had otherwise.**

- **Files are format 35,** not 34: part 2's were already in the world when shells and drafts changed the names after them. A kept reference of format 34 is read once, by the table in the spec. A file with neither a shell nor a draft in it is not touched.
- **What a shell of before Phase 163 named is lost,** and said so. It had given every face of the part a name of its own, by its number; an exact one keeps the part's names.
- **A cut may leave a body in two pieces, and a draft or a fillet of each may bring them together again.** Each was worked on alone, so neither could see it: they overlapped, and what they shared counted twice. It is refused now, "two pieces of the part would run into one another". Part 2's fillets had this too, and it is mended there.

**As built, old files.** 3,200 random parts saved by the builds of formats 33 and 34 were opened again. No kept name is on another face or edge than before. Every volume that moved by more than the facets explain was looked into: the opening of a shell, which was cut one wall too far, and closed cavities, which leaned the wrong way. A hundred of the parts have a feature that cannot be built now, and each says why. Up to its first shell or draft a part of format 34 has every name it had: 3,368 steps, compared with that build.

**As built, random parts with shells and drafts among their features** (`castPartOf`, `CastPartSample`): 2,000 parts of 22,000 steps, with holes, cuts, joins, patterns, mirrors, fillets and chamfers before and after. All that is built stays exact, and nothing is lost or crashes. Against format 34's build, on 800 parts step by step up to where the two part ways:

| | Neither builds | Only the exact one | Only the old one | Both |
|---|---|---|---|---|
| Shells | 327 | 142 | 1 | 135 |
| Drafts | 432 | 260 | 10 | 200 |
| Fillets and chamfers | 60 | 16 | 2 | 80 |

The 13 that only the old one made are no loss: at the size asked, a corner or a face runs out, or a hole draws clear of the side it had come through. A little less than was asked builds (for four of the drafts nine tenths or more of the angle, for the least three tenths). Two of them had only balls and rings to lean, which have no side, and the old build leaned their facets. *A limit:* the shell is one that can be made at no thickness: a round boss's side touches the side of the part in one point there, and so would the insides of both. Where both build, the volumes that differ by more than a hundredth are the old build's, which leaned a ball's facets.

Over half the drafts asked for are refused, as the parts are full and the angles large. Of 735 drafts that were tried again smaller, 5 in a hundred can be made at no angle at all: where faces touch along a line, or several round ones meet in a point.

**As built, what those parts found,** in the facets and not in the exact form:

- **A slanted hole's rim came to be cut from the wrong end.** Where a rim that closes on itself came to its own start, the place for it on the hole's wall was looked for by the nearest of 64, and the start is as near as the end. One slanted hole in two hundred through a plain box was refused for it, and half of those that are drilled and then drafted. That is since stage 5, and is mended in part 2 as well.
- **A facet was held to the plane it is checked by with nothing to spare,** and the check has a plane of its own.
- **Cutting finer stopped too early** where facets still passed through one another and some folded over as well. It goes on now, once the two ways tried before have failed.

**As built, budgets.** On the machine the plan's own were measured on, a whole rebuild, 32 facets to the turn:

| | Asked | Is |
|---|---|---|
| A shelled box | 8 ms | 1.8 ms |
| The shelled bracket | 40 ms | 17 ms |
| The bracket | 8.4 ms | 8.7 ms |

The bracket is back where it was before part 2 (8.58 ms then, 10.87 with part 2). The 0.3 ms over is a ruling (Task 18). What got it there: no facets where nothing reads them; a flat face's bounds taken from its edges; a second stage in the in-circle test, so that few points need its exact sums; and fewer names read again to number the pieces.

### Task 18: The stage gate

- [x] Measure Task 10's and Task 17's tables again. Each overshoot is a ruling.
- [x] Second readers over part 3.
- [x] The record: the spec's *Landed* note with what is refused and what stage 7 inherits, the rulings, README's rows, the CHANGELOG.
- [x] The full ctest and clang-format-15.
- [x] Commit: `docs(kernel): stage 6's landed note, budgets and rulings`.

**As built, second readers.** Three read part 3 with nothing told them of what was thought right: one the shells, one the drafts, one the document and its old files. What they found that was wrong with nothing said is mended, each with a test that failed before:

- **Shells,** in about one random prism of 600. A wall thinner than asked, where a corner that turns in comes near another side, at a lip lower than the wall beside an open top, or beside a rounding that has gone. Part of the hollow filled up, by what stands behind an inner side. An opening too narrow for its walls, which left a hollow that did not come out. `Room` is written anew for it: it looks at the shell as it was made, from the wall's side and from the hollow's.
- **Shells, one name for several faces.** A pattern's copies of the open face were opened with it (Ruling 14). Blends had the same, and part 2 has the fix.
- **Drafts.** A hole with both its rims rounded did not lean. A corner of many faces came apart one way in a part and another in its mirror image. Names and radii slid to the next edge where the pull is slanted along them. A round that starts in the neutral plane was left where it was.
- **Old files.** A kept name could move where a feature was suppressed, or had been moved or deleted between two saves (part 2 has these as well). A plain box with fillets of two features was refused a draft.
- **Flat faces held as B-splines** were refused, or slow. They are planes now (Ruling 17).

After the last of it, on seeds not used before: 14,400 random prisms asked for a shell, and 1,675 shells and 1,541 drafts of random parts made. None was wrong.

*Left as it is, and safe:* a draft can take seconds to be refused, five at most; a part with 80 pieces lying at a slant beside one another takes 2.8 s to be told that none runs into another; a draft of less than a thousandth of a degree is refused where a side and a bevel end up nearly in one plane; and some three in ten random parts made of cubes are refused a thick wall, as faces that were no neighbours would meet.

---

## Decisions this plan makes (for the owner to check)

The first four change what a user sees, or what an old file means. The owner agreed to all four on 2026-12-24. The rest are the builder's, listed so they can be overruled.

1. **A fillet or chamfer follows its edge round smooth corners.** Choose one side of a slot's rim and the whole rim is rounded.
   - *Why:* a rolling ball cannot stop at a corner that is not there. OpenCASCADE does the same.
   - *Cost:* an older part where only some of a smooth rim was chosen gets all of it rounded. The file says so when it opens.
   - *The other way:* end the blend with a flat step at the smooth corner. It keeps those parts as they were, and is seldom what anyone wants.
2. **What the exact blend refuses, fails,** by the owner's decision 1. The list is under "The catalogue": mainly corners where fillets of different radii meet, and balls too large for their place. Task 14 lists any part that built before and does not after.
3. **Parts with fillets are rebuilt exactly, and format 34 marks them.** A hole after a fillet becomes round, and two kinds of fillet that were 26% and 49% off become right, so some old parts change volume. A saved reference to a facet, or to a numbered piece of a cut face, may be reported as lost when an older file opens. None is moved to something else.
4. **Fillets whose radius changes along the edge are built in the kernel, but get no dialog in this stage.** The faceted kernel has them today and nothing in the application offers them. A dialog can follow as a small change of its own.
5. **A blend is a tool body and a Boolean,** not a new kind of local edit. The measurements above are the reason.
6. **One tool for a group of edges,** not one after another: 12 ms for a box instead of 456.
7. **A fitted blend is a B-spline surface,** not a new kind of surface that every reader would have to learn.
8. **A chamfer's distance** is measured straight across, square to the edge.
9. **A wall as thick as an outer rounding** leaves a sharp inside edge, and does not fail.
10. **Three pull requests,** each read by second readers before it is called ready.
11. **Left out:** patches for corners of unequal radii, blends that swallow a face, face blends and full rounds, a radius that follows a curve, and deleting the faceted features (stage 7).
