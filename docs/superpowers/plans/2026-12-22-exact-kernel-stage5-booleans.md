# Exact Kernel, Stage 5 (Exact Booleans) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Status:** approved by the owner on 2026-12-23, with the four choices at the end ("Decisions this plan makes"). Part 1 is being built; a ticked box is done.

**Goal:** Join, Cut, Intersect, holes, Combine Bodies, patterns and mirror work on a part's true faces. A drilled plate keeps one flat top and one round bore instead of a polygon's. A part made of primitives, extrusions, revolves, holes and patterns stays exact to the end, so its mass, its STEP file, its drawings and its display come from true geometry. A Boolean takes the same time whatever the accuracy asked for.

**Architecture:**
- **One new function,** `model::exact::combine(a, b, type)`. It takes two exact solids and gives the bodies of the result, or a reason. It has five steps:
  1. *Imprint.* Find every place where a vertex or an edge of one solid meets the other. Each place becomes one shared vertex, and every edge through it is cut there.
  2. *Section.* Intersect each pair of faces whose boxes meet (`geo::intersect`, stage 4). Cut each branch at the shared vertices and keep the pieces inside both faces.
  3. *Split.* Lay each face's edges and sections out in its (u, v) and trace the regions they bound. A seam is no boundary: it is left out here, and a new one is laid afterwards where a region still needs it.
  4. *Classify.* Find each region inside, outside or on the other solid.
  5. *Assemble.* Keep the regions the operation wants and join them along their shared edges. Pieces that are one face again become one. Name everything and validate it.
- **Nothing is sewn by distance.** Two faces that meet share an edge because step 1 or 2 made that edge once for both. The tolerance decides only when two places are one, in one rule used by every step.
- **The build carries the exact part.** Today it drops the exact part at the first Boolean, transform or unconverted feature. After this stage it drops it only at a feature stages 6 and 7 convert (fillet, chamfer, shell, draft, loft, sweep) and at an import with no exact form.
- **The faceted copy comes from the exact part.** Features not yet converted still read facets. After an exact Boolean those facets are cut from the result (`model::facetExact`) and are made only when something asks for them. The BSP no longer runs on such a part.

**Tech Stack:** C++20, CMake (preset `linux-system-qt` locally), GoogleTest, libFuzzer (CI), OpenCASCADE through `cadquery-ocp` (CI's interop job only).

**Spec:** `docs/superpowers/specs/2026-11-24-exact-kernel-design.md`. This plan covers stage 5 ("Exact Booleans") and every item stages 1, 3 and 4 carried to it ("What is carried here", below). Earlier rulings are in `docs/superpowers/notes/` (stages 2, 3 and 4).

## Where things stand

Measured for this plan at `2c1e905`, Release, best of 3 or 5 runs on this machine. CI's Linux runner is 2 to 7 times slower.

| Today's Boolean (BSP) | 32 facets a turn | 128 | 512 | 2,048 |
|---|---|---|---|---|
| plate 20 × 20 × 10 less a pin of r = 4 | 2.2 ms | 9.2 ms | 52 ms | 400 ms |
| its volume against the true one | 9.2e-4 | 5.8e-5 | 3.6e-6 | 2.3e-7 |
| rod r = 8 less a crossing rod r = 5 | 4.5 ms | 43 ms | 565 ms | not run |

| Stage 4's library on the same kinds of pair | Pairs of faces | All pairs | Slowest pair |
|---|---|---|---|
| plate and pin | 18 | 0.11 ms | 0.09 ms |
| plate and ball | 6 | 0.07 ms | 0.05 ms |
| ball and crossing rod | 3 | 0.35 ms | 0.49 ms |
| rod and crossing rod | 9 | 2.1 ms | 2.7 ms |
| ring (torus) and plate | 6 | 5.4 ms | 1.5 ms |
| ring and crossing rod | 3 | 6.5 ms | 7.2 ms |

"All pairs" is the best run; "slowest pair" is the slowest seen in any run. So the intersections leave room for the rest within the spec's 50 ms.

Two flush boxes joined today keep two top faces with an edge between them, and a face with a hole cut in it becomes two pieces. Both change (Decisions 1 and 4).

What that second one means for the features that still read facets can be seen already. Since stage 3 a plate extruded with a hole in its profile has its facets cut from its exact body, as every part of this stage will, while a plate with a hole feature still has the BSP's. A 40 × 30 × 10 plate with a hole of r = 5 in its middle:

| Then | Hole in the profile (one face with a hole) | Hole feature (two pieces) | Hole in the profile, before stage 3 (`6e822892`) |
|---|---|---|---|
| fillet an outer edge | builds | builds | builds |
| chamfer an outer edge | **fails** | builds | builds |
| fillet the hole's rim | builds | fails | fails |
| chamfer the hole's rim | fails | fails | fails |
| shell, top open | builds | fails | fails |
| draft the sides | builds | fails | fails |

So the new facets let three features work that did not. They also break the chamfer, which does not know faces with holes (`ChamferOp` never reads `Face::innerLoops`): a regression of stage 3's that was in no list. It was mended on its own in #258.

## Global Constraints

- C++20, in-house, GPL-3.0-or-later; no new third-party geometry library (spec: Constraints). OpenCASCADE is a test tool in CI and never ships.
- Every CI gate stays green on the PR: GCC 11, MSVC and Apple clang builds; ASan (`-Werror`) and TSan; clang-tidy-15 with ci.yml's exclusions; clang-format-15 over `src` and `tests`; coverage; fuzzing; the OpenCASCADE interop job.
- clang 15 rejects a structured binding named inside a lambda. No local `const` returned by value. No gtest macro as the unbraced body of an `if`. Never clang-format a `CMakeLists.txt`.
- **No fallback** (owner's decision 1; anti-goal "Fallbacks that hide failure"). Where both operands are exact, `exact::combine` alone decides. What it refuses fails the feature with the reason. It never runs the BSP instead.
- **Never silently wrong.** A result is checked before it is returned: every edge is used exactly twice, the two ways of classifying a region agree, every changed face passes `topo::validateExact`, and each body's volume has the right sign. A result that fails any of these is refused, saying which and where. `exact::combine` never throws and never crashes on any input, finite or not.
- **One rule for "the same place".** Two places are one when `math::ModelTolerance::coincident` says so, with the tolerance of the two operands together (`ModelTolerance::forExtent(topo::exactExtent({&a, &b}))`) and each entity's own. A merged vertex's or edge's tolerance grows to what it measures, and `topo::ToleranceGrowth` limits the growth. No other distance is compared with a fixed epsilon.
- **Deterministic.** The same inputs give the same bodies, faces, edges and names in the same order on every platform. No order comes from an unordered container or an address, and nothing is random.
- **Work is bounded and can be cancelled.** Pairs, pieces and regions have named ceilings. `BooleanWorkLimits`, `BooleanSeries` and `BooleanCancellation` govern the exact Boolean as they do the BSP.
- **The kernel holds no global mutable state** beyond those thread-local helpers. Builds run on workers.
- **Failures nobody tracks are not allowed.** Every model that built before a task and fails after it goes into `tests/document/test_RegressionSet.cpp` and the PR body, with its reason. Tests are never skipped, disabled or loosened to pass. A changed expectation is a re-baseline with its cause written beside it.

## Conventions

- **Files.** The public header is `src/modeling/include/horizon/modeling/ExactBoolean.h`. The steps live in `src/modeling/src/exactboolean/` and are private to the module; tests reach them through that directory, as `ExactMass.h` is reached.
- **What is kept.** Regions of A and B, by where they lie on the other solid:

  | Region | Union | Subtract (A − B) | Intersect |
  |---|---|---|---|
  | of A, outside B | keep | keep | drop |
  | of A, inside B | drop | drop | keep |
  | of B, outside A | keep | drop | drop |
  | of B, inside A | drop | keep, turned over | keep |
  | shared, facing the same way | keep once | drop | keep once |
  | shared, facing opposite ways | drop | keep A's | drop |

- **Touching makes no edge.** Where two faces touch along a curve or at a point and do not cross, neither is split there, unless an edge of one of them already runs there. So a bore tangent to a plate's side leaves both faces whole, touching along a line, and the volume is right. The one exception (Task 10): where such a line is all that holds two parts of a result together, they are two bodies, by the next rule.
- **Bodies that touch along an edge, a line or at a point are separate bodies** and share nothing, as today (`BooleanRobustnessTest.BoxesMeetingAlongAnEdgeOrAtAPointAreTwoBodies`). Where four faces meet at one edge, each is paired with the next face round the edge through its own material (`SolidSewer`'s rule).
- **A region too thin to exist** (all of it within the tolerance of its own boundary) is not made. Its two sides become one edge.
- **Names.**
  - A face keeps its name while it is in one piece, whatever holes are cut in it.
  - A face left in several pieces has them named `<face>/piece:<k>`. They are numbered by where they lie on the face (the lower corner in (u, v) of the box round each, u first), not by the order the Boolean met them, so an edit elsewhere, or a hole in one of them, does not renumber them.
  - A new edge is `edge:<a>|<b>` after its two faces, and `/piece:<k>` where two faces meet in several.
  - The bore's face keeps the tool's name (`<hole>/bore`), turned over.
- **"Exact" in a test** means within 1e-9 of the closed form, relatively, for typed curves, and within what `measureExact` estimates for fitted ones until Task 9 brings those to 1e-9 too.

## What is carried here, and where it goes

| Carried item | Task |
|---|---|
| Stage 1: the validator's O(n²) checks, a crossing at a sample point, near-concentric loops, a global orientation check | 9 |
| Stage 3: mixed exact and faceted solids, the orientation of a faceted subset | none are made (Decision 3) |
| Stage 3: the faceted copy shaped by `segments`; `removeCollinear` and `mastersCapStarts` | 11, 12; the two workarounds stay for faceted parts until stage 7 |
| Stage 3: revolves with regions on both sides of the axis | 14 |
| Stage 3: poles, made by Booleans and by imports | 7 |
| Stage 3: transforms (Rulings 4 and 5) | 13 |
| Stage 3: assembly sheets draw faceted components (Ruling 20) | 16 |
| Stage 3: body or cavity measured by corners (K M10), no ceiling on exact mass (K M11), `kWholeTurn` (K M12), `meshBody`'s cost and doubled mesh memory (#12, #14), one solid named two ways (K M5), untested paths and tidy-ups | 9, 12, 16 |
| Stage 4: edges side by side on one surface (Ruling 38), branches ending on a corner line (59), ends that are always crossings (11), corners found by their vertices (55), strips under two tolerances (58) | 2, 3, 6 |
| Stage 4: coincidence bounded by a curve (Ruling 37) | 6: refused, with the reason |
| Stage 4: two tubes touching along a circle that changes sides | 3 |
| Stage 4: `IntersectionCurve` edges under a non-similar copy and in seam insertion; nearest points on splines | 8 |
| Stage 4: a spline copy at exactly one tolerance (Ruling 44); boxes ending one to three tolerances short of a crossing (Ruling 61) | 10 counts how often a Boolean meets them; refused, with the reason |
| Stage 4: quintic fits, for time (Ruling 45) | only if Task 10's budgets fail |
| Tori whose tube reaches their axis (R ≤ r) | stage 6; refused, with the reason |

## Review Focus

1. **Faces flush, or nearly.** Two boxes, a pin in a bore of its own radius, and two coaxial cylinders end to end, each off by 0, ±0.5, ±2 and ±1,000 tolerances. Every one gives a valid solid of the right volume or a refusal, and never a sliver face. *(Tasks 6 and 10)*
2. **Two equal cylinders crossing (Steinmetz).** Four branches meet at each of two points. Union, cut and intersect all close, and the intersection's volume is 16r³/3. *(Task 5)*
3. **Seams and poles.** A hole across a cylinder's seam, along it and tangent to it; a ball cut flat; a ball drilled at its pole, beside it and with the rim passing through it. No seam shows as an edge of the result where the face does not need one. *(Tasks 4 and 7)*
4. **Results as operands.** Thirty Booleans in a chain: tolerances do not creep to their ceiling, and the volume still matches. *(Tasks 8 and 10)*
5. **A saved reference must never move to another face in silence.** An old `/piece:1` either finds the face it meant or is reported. *(Task 15)*
6. **The feature that failed is the one named.** When a part's exact solid cannot be cut into facets, the message names the feature that made it so, not the last one. *(Task 12)*

## Pull requests

- **Part 1, Tasks 1–10: the Boolean as a library.** Nothing in the application calls it, so nothing a user sees changes. Open the draft after Task 1, so that CI's compilers see the code early.
- **Part 2, Tasks 11–18: the switch.** Its own draft PR, on top of part 1. It is shippable only as a whole from Task 12 on, and the PR body says so until Task 17 is done.
- The owner merges green drafts. Each part has a second reader over every task before it is called ready. Stage 4 showed why: thirteen defects were found only when its later tasks were read again.

---

## Part 1: the Boolean as a library

### Task 1: Operands, and whether a point is inside

**Files:**
- Create: `src/modeling/include/horizon/modeling/ExactBoolean.h`; `src/modeling/src/exactboolean/Extents.{h,cpp}` (boxes around curves), `Operand.{h,cpp}`, `Probe.{h,cpp}`
- Modify: `src/modeling/CMakeLists.txt`
- Test: `tests/modeling/test_ExactBooleanProbe.cpp` (new)

**Interfaces:**
- Consumes: `topo::unwrapLoop`, `topo::loopSense`, `geo::intersect::intersect` (curve with surface), `math::RTree`.
- Produces:
  ```cpp
  namespace hz::model::exact {
  /// Bounds of an exact solid or face: the bulge of its curved faces is included, which its
  /// vertices' box leaves out (a cylinder has two vertices).
  math::BoundingBox boundsOf(const topo::Solid& solid);
  math::BoundingBox boundsOf(const topo::Face& face);
  }
  // Operand.h, private
  struct FaceDomain {                       // one face, ready to be cut
      const topo::Face* face;
      geo::intersect::UvBox box;            // unwrapped, at most one period wide
      math::BoundingBox bounds;             // of the surface over that box
      std::vector<topo::LoopPolygon> loops; // outer first
  };
  struct Operand { const topo::Solid* solid; std::vector<FaceDomain> faces; math::RTree<std::size_t> index; std::string problem; };
  Operand prepare(const topo::Solid& solid, const math::ModelTolerance& tolerance);
  // Probe.h, private
  enum class Where { Outside, Inside, On };
  Where pointInFace(const FaceDomain& face, const math::Vec2& uv, double tolerance);
  struct Probed { Where where; const topo::Face* on; std::string problem; };
  Probed pointInSolid(const Operand& operand, const math::Vec3& point, const math::ModelTolerance& tolerance);
  ```
- A probe is a line cast through the solid along the first of 16 fixed directions that meets no edge, touches no face and passes no pole within the tolerance, counting crossings. If all 16 do, `problem` says so.
- `prepare` refuses (with `problem`) a solid with a face, edge or half-edge that has no exact form, and a torus with R ≤ r.

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanProbe.APrimitiveKnowsItsInside`: box, cylinder, cone, frustum, sphere, torus and sphere sector, each in a seeded random frame. 2,000 seeded points each agree with the closed form for that shape, leaving out points within 2 tolerances of the surface.
  - `ExactBooleanProbe.APointOnAFaceIsOn`: 200 points on each face, pushed off by 0 and ±0.5 tolerances, are `On` that face; pushed ±3 tolerances, they are not.
  - `ExactBooleanProbe.ACavityIsOutside`: an exact revolve whose profile has a hole.
  - `ExactBooleanProbe.LinesThroughEdgesAreCastAgain`: a point on a box's axis lines up with edges, corners and a cylinder's seam in several of the fixed directions, and is still right.
  - `ExactBooleanProbe.BoundsHoldTheBulge`: `boundsOf` a cylinder r = 5, h = 10 is 10 × 10 × 10 within 1e-9, and holds 10,000 points of each primitive's surface.
  - `ExactBooleanProbe.ScalesFromAMillimetreToAHundredMetres`: the first test at sizes 1e-3 and 1e5.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): exact operands and point classification`. Open the draft PR for part 1.

---

### Task 2: Shared vertices, and edges cut at them

**Files:**
- Create: `src/modeling/src/exactboolean/Imprint.{h,cpp}`
- Test: `tests/modeling/test_ExactBooleanImprint.cpp` (new)

**Interfaces:**
- Consumes: Task 1; `geo::intersect::intersect` (curve with surface, curve with curve).
- Produces:
  ```cpp
  struct SharedVertex { math::Vec3 point; double tolerance; };
  struct LyingOn { int solid; std::size_t face; geo::Pcurve course; };
  struct EdgePiece {                         // a stretch of an original edge, or of two that coincide
      std::shared_ptr<const geo::Curve3> curve; double t0, t1;
      int start, end;                        // into Imprint::vertices
      double tolerance;
      std::array<std::vector<int>, 2> of;    // the edges of each solid it is a stretch of
      std::vector<LyingOn> lyingOn;          // faces of the other solid it runs along, inside them
  };
  struct Imprint {
      std::vector<SharedVertex> vertices; std::vector<EdgePiece> pieces;
      std::array<std::vector<int>, 2> vertexOf;                // each solid's corners
      std::array<std::vector<std::vector<int>>, 2> piecesOf;   // each solid's edges, in order along them
      std::array<std::vector<std::vector<int>>, 2> onEdgesOf, insideOf;  // each face's vertices
      std::string problem;
  };
  Imprint imprint(const Operand& a, const Operand& b, const math::ModelTolerance& tolerance);
  ```
- Order of work: vertex with vertex, vertex with edge, edge with edge, vertex with face, edge with face. Each later step looks among the vertices already found before it makes one. This is what finds a face's corner on another face, which the library leaves out (Rulings 38 and 55).
- An edge's ends are crossings by the library's rule (Ruling 11). Here an end is a vertex already, so nothing new is made there.
- Two edges that coincide over a stretch become one piece with both sources.
- Vertices are merged in one pass over clusters. A cluster wider than `ToleranceGrowth` allows sets `problem`: "several corners lie within … of each other near (x, y, z)".

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanImprint.TwoBoxesCornerThroughCorner`: 10 mm cubes offset by (5, 5, 5): 6 new vertices, each on one edge of one box and one face of the other; 3 edges of each box cut in two and 9 left whole; positions exact to 1e-12 × size.
  - `ExactBooleanImprint.APlaceIsOneVertex`: an edge of B through a corner of A, an edge of B through an edge of A, and a corner of B on a face of A: one vertex each, although several pairs find it.
  - `ExactBooleanImprint.EdgesThatCoincide`: boxes sharing half an edge, a whole edge, and an edge and a corner. Pieces carry both sources, and no two pieces overlap.
  - `ExactBooleanImprint.AnEdgeLyingOnAFace`: a box standing on a larger box's top: its four bottom edges are `lyingOn` that top with exact pcurves.
  - `ExactBooleanImprint.CirclesAndSeams`: a pin through a plate cuts its rims nowhere; a rod's circle cutting a crossing rod gives its points on both; a seam is cut like any edge.
  - `ExactBooleanImprint.TolerancesHold`: each vertex lies within its tolerance of every edge and face it is on, over 500 seeded pairs of primitives.
  - `ExactBooleanImprint.ACrowdOfCornersIsRefused`: a chain of corners each 0.9 tolerances from the next, 200 long.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): imprint one exact solid's edges on another`.

**As built.** Solids, faces and edges are named by number, not by pointer, so that the same solids give the same imprint in the same order. Two things are one place where they are within the model's resolution of one another (plus whatever a solid's own tolerance adds), which is the distance the intersection library decides by. An edge that runs within the tolerance of a face and of its border, but not of the border's own edge, is refused.

A test of solids on a grid (every kind of coincidence, askew, from 1e-3 to 1e4 in size, and moved by up to a tolerance) found four faults in stage 4's library, fixed here with tests of their own:
- A line aimed at a circle's centre that stops on the circle was given a second point a diameter away.
- The same place at a circle's seam was given twice.
- A short stretch of a curve over a face's box was missed where it fell between two of 512 samples: 9 mm of a circle of radius 1000 mm, one time in four. The places where the curve meets the box's edges are now solved for.
- A point within the tolerance of a face's surface and of its edge's line, but not of the face, was reported with a problem. It is no meeting.

---

### Task 3: Sections: where faces cross

**Files:**
- Create: `src/modeling/src/exactboolean/Section.{h,cpp}`
- Modify: `src/geometry/src/intersect/` (the point where a touching circle changes sides)
- Test: `tests/modeling/test_ExactBooleanSection.cpp` (new), `tests/geometry/test_IntersectSingular.cpp`

**Interfaces:**
- Consumes: Tasks 1 and 2; `geo::intersect::intersect` (surface with surface).
- Produces:
  ```cpp
  struct Section {
      std::shared_ptr<const geo::Curve3> curve; double t0, t1;
      int start, end;                       // into Imprint::vertices; equal for a closed one
      const topo::Face* faceA; const topo::Face* faceB;
      geo::Pcurve onA, onB; double tolerance;
  };
  struct Sections { std::vector<Section> all; std::vector<SharedOverlap> overlaps; std::string problem; };
  Sections sections(const Operand& a, const Operand& b, Imprint& imprint, const math::ModelTolerance& tolerance);
  ```
  (`SharedOverlap` holds a pair of faces with a `geo::intersect::Overlap`. Task 6 uses it.)
- A crossing branch is cut at every shared vertex that lies on it. A piece is kept when its middle is inside both faces.
- A piece that runs along an edge already there is that edge's piece, not a new section.
- A branch's free end must be a shared vertex, a listed meeting point (which becomes one), or another branch's end on a seam or a corner line, where the two are joined (Ruling 59). Any other end inside both faces means a crossing was missed, and sets `problem`.
- Touching branches and points make nothing (Conventions).
- Any `problem` of the library's becomes this one's, naming both faces.
- In the library: where two tubes touch along a circle that changes sides, the place the crossing branch runs through is listed in `SurfaceIntersection::points`, and both branches end there.

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanSection.APinThroughAPlate`: two closed circles, r = 4 to 1e-12, at the plate's two faces.
  - `ExactBooleanSection.APinThroughAPlatesEdge`: the pin's circles become arcs that end on the plate's edges at Task 2's vertices, bit for bit.
  - `ExactBooleanSection.EqualRodsCrossing`: Steinmetz's four arcs, all ending at the same two vertices.
  - `ExactBooleanSection.ABranchAcrossASeamIsOneSection`: a hole through a cylinder's seam.
  - `ExactBooleanSection.ATouchMakesNoSection`: a bore tangent to a plate's side, a ball resting on a plate, parallel cylinders touching.
  - `ExactBooleanSection.AlongAnEdgeNothingIsNew`: a box whose face passes exactly through another's edge.
  - `ExactBooleanSection.ALostBranchIsSaid`: an imprint with one vertex removed gives the problem, not a section that ends in the air.
  - `IntersectSingular.TubesTouchingWhereTheyChangeSides`: both branches name the point.
  - Property: over 1,000 seeded pairs of primitives, every section lies within its tolerance of both faces and inside both, and no point of either solid's skin where the other's signed distance changes sign is farther than 2 tolerances from a section or an edge piece.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): sections between exact faces, cut at shared vertices`.

**As built.** `sections` may ask for a place the imprint missed. Where a curve comes to an edge that has no vertex there (the two touch, and each met the face a little way from the other), the imprint is made again with that place given, four times at most. A stretch that keeps within the tolerance of an edge all the way makes no section, since that edge divides the faces already. A curve's end within four tolerances of a vertex of both faces is that vertex: where a curve grazes an edge, the two solvers find their meeting that far apart. Faces are named by number, as in Task 2.

In the library, the place where a touching circle changes sides is a point: the touching is cut there, and the branch through it leaves by the direction the curvature's rates give. The larger pairs of cells are looked at first now, so that the touching is known before the many small cells about such a place.

Solids on a grid, random tubes through one circle and random freeform patches found these faults in stage 4's library, fixed here with tests of their own:
- A circle through a cone's apex was refused.
- A piece of a touching circle between two seams close together was given twice.
- A branch that grazes a box's edge to the fourth order was cut off behind its last station and ran back over itself; one that ends where the surfaces are tangent took its direction there from rounding.
- A circle that touches a ball's seam at the middle of a piece was placed a whole turn off.

What is still refused, with the faces named: no pair in 25,000 of boxes and rods on a grid, 3 where one solid is a ball, a cone or a ring, and 8 where both are. These are cones that share a generator or an apex, and rings that graze one another to a high order. Freeform patches that touch along a curve and cross at a small angle to it run out of subdivision, about one in four of the random ones. None of these gave a wrong result.

---

### Task 4: Splitting faces

**Files:**
- Create: `src/modeling/src/exactboolean/Split.{h,cpp}`
- Test: `tests/modeling/test_ExactBooleanSplit.cpp` (new)

**Interfaces:**
- Consumes: Tasks 1–3.
- Produces:
  ```cpp
  struct RegionLoop { std::vector<std::pair<int, bool>> sides;  // an edge piece or section, and which way
                      int windingU, windingV; };
  struct Region { const topo::Face* source; std::vector<RegionLoop> loops;   // material on the left
                  math::Vec2 uv; math::Vec3 inside; };       // a point well inside
  struct Split { std::vector<Region> regions; std::string problem; };
  Split split(const FaceDomain& face, const Imprint& imprint, const Sections& sections, const math::ModelTolerance& tolerance);
  ```
- **Seams are left out.** On a face whose surface closes, the seam's two uses are dropped before the regions are traced, unless the other solid needs that line. Loops are followed by the order of the edges round each vertex, on the surface's tangent plane, so no unwrapping is needed. Each loop then says how often it winds round u and v.
- **Order round a vertex:** by the angle of each edge's tangent. Where two tangents are the same to 1e-6, by which edge lies to the left a little further on, where they stand more than two tolerances apart. Where none do, they are one edge and should have been merged: `problem`.
- **Which loops go together:** a loop with no winding and positive area bounds a region. One with negative area is a hole in the smallest region around it. Loops that wind once round pair up, one each way, as the two ends of a band; a pole closes a band that has one end (Task 7). A closed surface with no loops is one region.
- `inside` is a point far from the region's edges: the best of a few candidates by distance to the boundary, and always more than 4 tolerances from it. A region with none that far is thinner than the tolerance and is not made (Conventions).

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanSplit.AHoleInAFace`: a plate's top by a circle: two regions, the outer with one hole.
  - `ExactBooleanSplit.AFaceInTwo`: a groove: three regions; the two that remain are apart.
  - `ExactBooleanSplit.AHoleAcrossASeam`, `.AHoleTangentToASeam` and `.AHoleAwayFromTheSeam`: the side of a rod r = 5, cut by a crossing rod r = 3, with the first rod's seam at 0°, 36.87° and 90° from the crossing rod's axis. Each time the two patches inside the crossing rod and one band with two holes, the same areas to 1e-9, and no seam among the loops.
  - `ExactBooleanSplit.ABandCutAcross`: a cylinder cut by a plane square to it, one at 30° and one along its axis.
  - `ExactBooleanSplit.ARingCutFourWays`: a torus by its equator, by a plane through its axis, by an offset plane and by a small bore.
  - `ExactBooleanSplit.EdgesThatLeaveTogether`: a line and two circles tangent to one another at one vertex, in all orders.
  - `ExactBooleanSplit.NestedHoles`: an island in a hole in a face.
  - Property: over 1,000 seeded pairs, the regions' areas add up to the face's to 1e-9, and each random point of a face is in exactly one region.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): split exact faces along their sections`.

**As built.** `split` takes a whole solid and gives its faces' regions by number, as Tasks 2 and 3 do. Four things differ from the plan:

- **Order round a vertex.** Two edges that leave within a tenth of a radian of each other, not 1e-6, are ordered by which lies to the left where they first stand clear, and where they never do by the farthest they stand apart. An edge's direction is read a few tolerances out from its vertex: closer in, a fitted curve may run any way. At a pole the order is by the parameter that turns round it.
- **Thin regions** (no point of them more than four tolerances from an edge) are returned apart from the others, for Task 5 to leave out.
- **A face that nothing divides** keeps its own loops, its seams among them, and is marked `undivided`.
- **What divides nothing is dropped**: a piece of the other solid's edges with one region on both its sides. A section like that does not close, and the solids are refused.

The point inside a region is found by crossing it from the middles of its sides, on the curves themselves; between two arcs side by side their chords cross.

Its tests found two more faults in earlier stages, fixed here: the intersection library gave one curve twice where it had come upon it from two places, and a curve that starts or ends at a ball's pole could not be laid out on the ball (`pcurveOn`).

---

### Task 5: Classify, choose, assemble: the Boolean of crossing solids

**Files:**
- Create: `src/modeling/src/exactboolean/Classify.{h,cpp}`, `Assemble.{h,cpp}`, `src/modeling/src/ExactBoolean.cpp`
- Test: `tests/modeling/test_ExactBoolean.cpp` (new)

**Interfaces:**
- Consumes: Tasks 1–4; `insertSeams`; `topo::validateExact`; `Naming.h`.
- Produces, in `ExactBoolean.h`:
  ```cpp
  enum class BooleanOutcome { Made, Empty, Refused, Cancelled };
  struct BooleanResult {
      BooleanOutcome outcome = BooleanOutcome::Refused;
      std::vector<std::unique_ptr<topo::Solid>> bodies;  // each one connected body with its cavities
      std::string reason;  // Empty: BooleanOp's own words; Refused: what, and between which faces
  };
  /// Never throws. Either operand may hold several bodies that do not meet one another.
  BooleanResult combine(const topo::Solid& a, const topo::Solid& b, BooleanType type);
  ```
- **Classifying.** Regions joined by an edge that is not a section lie on the same side of the other solid, so each such group is probed once, at its best `inside` point. At each section the angles of the four sheets round it say independently which side each region is on. The two must agree; otherwise the Boolean is refused.
- **Assembling.**
  - Kept regions become faces: B's turned over for Subtract.
  - An edge piece whose two sides are regions of one source face is dissolved, so pieces that are connected are one face. Two pieces of one original edge with nothing else at the vertex between them become one edge again.
  - Faces that wind round their surface get a seam (`insertSeams`).
  - Bodies are the connected parts. A body whose volume is negative is a cavity and goes to the body around it, found by a probe.
- **Fast ways out:** boxes apart, or no imprint, no section and no overlap. Then one probe each way says whether one solid is inside the other or they are apart.
- `Empty` uses today's sentences ("the cut removes the whole body", "the bodies do not overlap").

- [x] **Step 1: Write the failing tests.** Each checks the volume and area against the closed form to 1e-9 where the curves are typed, `validateExact` empty, the Euler characteristic, and the face and edge names.

  | Test | Expected |
  |---|---|
  | `ExactBoolean.APlateLessAPin` (20 × 20 × 10, r = 4) | volume 3,497.345175425633, area 1,750.79644737231, 7 faces: the plate's 6 names unchanged, and the pin's side |
  | `ExactBoolean.TwoCubesCornerToCorner` (10, offset 5) | union 1,875, cut 875, intersect 125 |
  | `ExactBoolean.TwoBalls` (r = 10, 10 apart) | intersect 1,308.996938995747, union 7,068.583470577035 |
  | `ExactBoolean.EqualRodsCrossing` (r = 5) | intersect 2,000/3 |
  | `ExactBoolean.UnequalRodsCrossing` (r = 5 and 3) | intersect 269.370327528061, within the estimate |
  | `ExactBoolean.ABallDrilledOffItsAxis` (Viviani: r = 10, bore r = 5, centre 5 off) | removed 1,205.506213504307, within the estimate |
  | `ExactBoolean.ARingCutInHalf` (R = 10, r = 3, by a box at its equator) | 888.264396098042 |

  And:
  - `ExactBoolean.ACavityAndAnIsland`: a ball cut from inside a box is one body with a cavity; a smaller ball joined inside that cavity is a second body.
  - `ExactBoolean.OneInsideTheOther` and `.Apart`: all three operations, with today's reasons where nothing is left.
  - `ExactBoolean.ACutThatSplitsABody`: two bodies, and `/piece:0` and `/piece:1` where a face is in two.
  - `ExactBoolean.PiecesKeepTheirNumbers`: the same groove, after a hole is added elsewhere and after the box grows by 10%.
  - `ExactBoolean.WhatCannotBeDoneIsSaid`: a face with no exact surface, R ≤ r, and a hand-made pair whose two classifications disagree.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): exact Booleans of crossing solids`.

**As built.** Four things differ from the plan:

- **Edges made whole.** A curve over a face's seam is found in two or three stretches, each fitted by itself. `geo::joined` makes one curve of two that follow one another, so a hole's rim is one edge wherever the seam lies.
- **Seams.** `insertSeams` had to learn four kinds of face, all of which an import can hold too: a loop that winds round a pole or an apex with nothing beyond it (from Task 7), a ball or a ring with nothing but holes in it, a strip that goes round more than once, and a face pierced all round, whose seam goes from hole to hole.
- **Fast ways out** are left to Task 10, with the budgets: the general path gives the same answers.
- **Cancelling** is asked between the steps and between the bodies, through `BooleanCancellation`, as the faceted Boolean does it.

Its tests found a fault in the exact validator, fixed here: a hole near a ball's pole read as lying outside its face, since the polygon the hole is looked for in left out a corner at the pole.

In 4,650 random operations on boxes, rods, cones, balls and rings none is refused and none is wrong. On a grid, where faces lie flush and surfaces touch, none of 7,200 is wrong. What is refused there is named, and goes to:

| Refused | Task |
|---|---|
| a face that lies on another | 6 |
| a face with a loop that touches itself or another at one point (a rod tangent inside another's end, a ring that rests on a face) | 6 |
| a section that passes through or beside a pole or an apex | 7 |

One result on the grid is right but cannot be measured: a ball whose pole is a thousandth from a ring's skin (cones, balls and rings, seed 365). The integrator loses the edge where it whips past the pole. Task 9 has it.

**The last digit.** A failure on macOS alone led to a new kind of check: each grid pair again with the last digits of its frame moved, in both kinds of arithmetic (with and without fused multiply-add). It found four places where rounding alone decided, three fixed here and tested by `TheLastDigitDecidesNothing`:

- a curve that grazes a box's edge where it passes a seam was not always parted at the seam;
- a plane that touches an open conic could leave a sliver inside the box, or throw a root far off;
- a seam did not always start at the corner it could have started from, since a loop's end counted as a second crossing of the line it began on (196 of 720 angles).

The fourth is a face whose loop touches itself at a point, which the validator passes or refuses by rounding: Task 6. Its pairs, in `gridSolid`/`gridRound` with a random frame: with one round solid seed 107, with two seeds 29, 55, 62, 65 and 138.


---

### Task 6: Coincident and flush faces

**Files:**
- Modify: `src/modeling/src/exactboolean/Section.cpp`, `Split.cpp`, `Classify.cpp`, `Assemble.cpp`; `src/topology/include/horizon/topology/HalfEdge.h` (`Face`); `src/modeling/include/horizon/modeling/Naming.h`
- Test: `tests/modeling/test_ExactBooleanCoincident.cpp` (new)

**Interfaces:**
- Consumes: Tasks 1–5; `SharedOverlap`.
- Produces:
  - Two faces on one surface are cut by each other's edges (Task 2's `lyingOn` pieces), and a region both hold is `On`, facing the same way or the opposite one. It is kept once or dropped by the table in Conventions.
  - Surfaces that are the same but written differently (another origin, a turned frame, an opposite normal, another axial scale) are recognised by measure, not by their fields.
  - **Flush faces become one.** Where two kept faces of different sources lie on one surface and share an edge, the edge goes and they are one face. It keeps A's name (the part's). The name it took in is remembered: `std::vector<TopologyID> Face::alsoNamed`. Copies of the solid, its facets and its mirror image carry it.
  - `const topo::Face* findFace(const topo::Solid& solid, const std::string& name)` in `Naming.h`: by its name, then by `alsoNamed`, then, for a `/piece:` of a face now in one piece, by that face's own name. `findEdges` does the same for `edge:<a>|<b>`.
  - Surfaces that coincide only up to a curve (Ruling 37) are refused in the library's own words, with both faces' names.
  - **A loop that touches itself or another at one point** (from Task 5) is two loops with a vertex each, as bodies that touch at a point are two bodies. `TheLastDigitDecidesNothing` then takes in every pair of the grid.

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanCoincident.BoxesFlushSideBySide` (20 × 20 × 10, moved 20 in x): the union is one box of 6 faces and volume 8,000, and `findFace` finds its top by either name. Moved 10: the same with 6,000.
  - `ExactBooleanCoincident.ABossOnAPlate`: the shared disc is gone; the plate's top has one hole; the volumes add up.
  - `ExactBooleanCoincident.CylindersEndToEnd` (r = 5, 10 long, moved 6 and 10): one side face, volumes 1,256.637061435917 and 1,570.796326794897.
  - `ExactBooleanCoincident.APinInItsOwnHole`: the cut plate joined with the pin is the plate again: 6 faces, 4,000. The pin intersected with the cut plate is `Empty`.
  - `ExactBooleanCoincident.ConesSpheresAndRings`: the same three checks on a shared cone, sphere and torus.
  - `ExactBooleanCoincident.IdenticalSolids`: union and intersect give the solid, cut is `Empty`, for each primitive and for a drilled plate, with the second one turned about its axis so that its seam lies elsewhere.
  - `ExactBooleanCoincident.OffByAFewTolerances` (Review Focus 1): the listed cases at 0, ±0.5, ±2 and ±1,000 tolerances. Within one tolerance they are flush. Past two they are not, and the volume is right to the area × the offset.
  - `ExactBooleanCoincident.OppositeSensesCancel`: the shared face between two joined boxes is gone, and an intersect of boxes that only share a face is `Empty`.
  - `ExactBooleanCoincident.AStripUnderTwoTolerances` (Ruling 58): one edge, no face.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): exact Booleans of solids with coincident faces`.

**As built.**

- **The strip under two tolerances.** A part of the result thinner than can be told is not drawn together into one edge, as the plan had it: the operation is refused, naming the face. Within one tolerance two solids are flush, and from about five on they are not. Between those about two operations in three still go through. None is wrong, in 18 kinds of pair, 3 operations, 5 frames and offsets of 0 to 1,000 tolerances (`OffByAFewTolerances`, `AStripUnderTwoTolerances`).
- **Names.** Besides `alsoNamed`: a face put together from the last pieces of one face has that face's own name again, and so has an edge. A slot filled again leaves the part as it was, name for name.
- **Touching loops** are parted in `assemble`, not in `split`. The exact validator now tells loops that touch from loops that cross by the order in which they stand round the place, on circles that grow from it, where it went by the chords they are sampled with. A hole may touch its face's outer loop. The two sides of a corner of no width may lie across one another there, by rounding.
- **Seams** keep clear of the places where loops touch, where there is any other line for them.
- **Copies** keep `alsoNamed`: patterns and mirror images, facets (`<name>/facet:<k>`), and, for the faceted features still to come after, fillets and chamfers.

Found and fixed on the way:

- `pcurveOn` was asked for no better than the tolerance an edge already stood off by, so a curve laid out a second time on a face went farther from it each time. `courseOn` asks for a tenth of the resolution, whatever the curve stands off.
- The intersection library cut a line at a face's box by the middle of each stretch alone. One that ran a tolerance or two past a corner, or left slowly beside an edge, was kept whole and then refused by its own check ("its pcurve leaves the box"), so that two boxes half a tolerance from flush in two directions were refused in a tilted frame.
- Of two lines that would do as well for a seam, rounding chose. The body was the same, but the seam split one edge or the other, and with it the names went: a part made on another machine could have lost what was picked on it. The tests that move the last digits now compare every name too (`TheLastDigitDecidesNothing`).

On the grid of whole sizes (`gridSolid`, `gridRound`), where a quarter of the operations on boxes and rods had been refused, none of 9,600 is. With cones, balls and rings about one in forty still is, all of them on a ball's face at its pole or beside it (Task 7). One more pair is right but cannot be measured there, as in Task 5 (seed 1173; Task 9).

A gap in the exact validator, older than this stage, came up as well, and is closed in a commit of its own. It looked for a crossing only where the chords of two loops cross, so two arcs that cross by less than their sampling's sag were not seen to, nor some that cross by more: 2,126 of 4,000 random pairs of circles that cross. It now looks wherever the curves may meet, by the bands round their chords, halved until each is as good as its chord, and misses none. Next to a corner it looks as well. It takes about a quarter more time.

What it then found: `insertSeams` knew a loop by its samples too, and could lay a seam through the bulge between two of them. Three of 27,000 operations on the grid had come out so, and passed. It now knows where each edge turns back between its samples.

---

### Task 7: Poles and apexes

**Files:**
- Modify: `src/modeling/src/exactboolean/Split.cpp`, `Assemble.cpp`; `src/modeling/src/SeamInsertion.cpp`; `src/modeling/src/TrimmedFaceMesher.cpp`; `src/topology/src/LoopUnwrap.cpp`; `src/fileio/src/StepFormat.cpp` (what the reader leaves out)
- Test: `tests/modeling/test_ExactBooleanPoles.cpp` (new), `tests/modeling/test_SeamInsertion.cpp`, `tests/modeling/test_TrimmedFaceMesher.cpp`, `tests/interop/` (the corpus's expectations)

**Interfaces:**
- Consumes: Tasks 1–6.
- Produces:
  - A region that holds a pole or an apex, bounded by one rim that winds round it, gets a vertex at the pole and a seam from the rim to it, as `exact::makeSphereSector` has.
  - **A ball's frame is free.** Where a loop passes within a tolerance of a sphere's pole, or a hole lies so near one that its image spreads over more than half a turn, the result's face is given the same sphere in a frame whose poles are away from every loop, and its pcurves are made again (`geo::pcurveOn`). The mesher and the integrator then never meet that case on a sphere.
  - A cone's apex and a B-spline's pole cannot be moved. There the read point learns a hole that touches the pole, a zero-length edge along it, and an edge a hair past an apex. What still cannot be meshed is refused with its reason.
  - The STEP reader's faces that hold a pole take the same path, and its list of what is left out is shortened by what now opens.

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanPoles.ABallCutFlat` (r = 10, flat 6 above the centre): volume 3,753.156023488606, 2 faces; also square to the seam, at 30°, and through a pole.
  - `ExactBooleanPoles.ABallDrilled` (bore r = 6 through the centre): 2,144.660584850632 along the pole axis, along x and at 45° to both.
  - `ExactBooleanPoles.ARimThroughAPole`: a bore whose edge passes exactly through the pole, and 0.5, 2 and 1,000 tolerances to each side.
  - `ExactBooleanPoles.AConesTip`: cut off, drilled along its axis, drilled across it, cut by a plane through the apex.
  - `ExactBooleanPoles.EachIsMeshedClosed`: every solid above is watertight at three tolerances, and its mesh's volume converges to the exact one.
  - The STEP corpus: every body that opens exactly today still does, and the new ones are listed in the commit message.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): exact Booleans over poles and apexes`.

**As built.** Five things differ from the plan:

- **A ball is turned only where it has to be** (`exactboolean/Poles`). A face of the result with an edge too near a pole is laid on the same ball with its poles clear of every edge. Where the Boolean is refused, it is made once more with the balls of both solids turned first.
- **A hole that touches a pole or an apex** is joined to the face's outer loop there by `insertSeams`, so that the Boolean and the STEP reader take one path. A body that comes to the point in several parts gets a vertex for each.
- **The volume beside a pole.** An edge that passes a hair from a pole turns half round it in almost no length. The integrator followed the edge in even steps, and could take a point near the pole for one across it. It now follows the edge's own course on the face, whose points stand closest together where it turns. This settles `ExactMass.AnEdgeThatWhipsPastAPole` of Task 9 (grid seeds 365, 1173 and 1176).
- **The mesh beside a pole.** An edge there is sampled in steps graded towards the pole, and in step with its course on the face.
- **The corpus.** Every body of it is read as it was: none is lost and none newly opens. `StepExact.AHoleAtAConesApexComesInWithTheVolumeItHas` and `StepExact.ConesCutAtAndBesideTheirApexesComeBackAsTheyWere` stand for such files.

These faults were found on the way, in code already released, and are fixed here with tests of their own:

- A face of a STEP file whose edge comes to an apex or a pole more than once could be read as the inside of its hole, and the part came in with a volume far too small and no warning.
- A B-spline's nearest point was looked for from 21 even places, which miss a sharp turn between two of them. A sound face beside an apex was refused for a gap that was not there. `NurbsCurve::nearestParameter` looks at every span.
- A loop that starts at a pole was never found to run past a whole turn.
- A seam that met a rim at one of the rim's sampled points was put in the wrong place.

What is still refused, with its reason: an edge within a few tolerances of a cone's tip, in some positions; the mesh of a ring whose tube is fatter than it is wide, where it is bored exactly through one of its poles (the body itself is right); and, on reading it back from STEP, a ball bored one tolerance from its pole.

Three guards in `Assemble.cpp` have no test that fails without them: putting the loops of a face on a cone in order, keeping the second vertex of a body that touches itself at a pole, and laying a merged edge's course where the edge's was. They cost nothing where they are not needed.

On a grid, 3,600 operations in each of six modes, 21,600 in all, with balls, cones and rings among the solids: none refused, none wrong. Before this task about one in forty was refused.

---

### Task 8: Booleans of Booleans: fitted edges and spline faces

**Files:**
- Modify: `src/geometry/src/curves/IntersectionCurve.cpp`, `src/geometry/src/curves/NurbsCurve.cpp`, `src/geometry/src/surfaces/NurbsSurface.cpp`; `src/modeling/src/SeamInsertion.cpp`, `src/modeling/src/Pattern.cpp`; `src/modeling/src/exactboolean/`
- Test: `tests/modeling/test_ExactBooleanChains.cpp` (new), `tests/geometry/test_NurbsSurface.cpp`, `tests/geometry/test_IntersectionCurve.cpp`

**Interfaces:**
- Consumes: Tasks 1–7.
- Produces:
  - An edge on an `IntersectionCurve` can be cut, merged again, given a seam and copied. Cutting keeps the one curve and narrows the range. A copy that is no similarity keeps both surfaces, each as the B-spline it becomes.
  - Two fits of one curve (the same two surfaces met in two Booleans) are recognised as one edge by measure.
  - `NurbsCurve::closestPoint` and `NurbsSurface::locate` find the nearest point, not a nearby one: they start from every span that could hold it, bounded by its control points.
  - Extrusions with spline sides and imports with B-spline faces are operands like any other.
  - A face untouched by the Boolean is carried over as it is, not rebuilt, so the cost follows what is cut and not the size of the part.

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanChains.AHoleThroughAHolesEdge`: a rod with a crossing bore, then a second bore through the first one's rim.
  - `ExactBooleanChains.ThirtyInARow` (Review Focus 4): seeded boxes, pins and balls joined and cut in turn. At every step V(A ∪ B) + V(A ∩ B) = V(A) + V(B) to 1e-7, the solid is valid, and the largest tolerance at the end is under a tenth of the ceiling.
  - `ExactBooleanChains.OrderDoesNotMatter`: five separate holes cut in every order give the same faces, names and volume.
  - `ExactBooleanChains.CutAndPutBack`: a rod less a crossing rod, joined with what was removed, is the rod again: 3 faces.
  - `ExactBooleanChains.ASplineRingPiercedAllRound` (from Task 5): a closed B-spline ring with holes that leave no straight line round it. Its seam runs from hole to hole, and has to be brought into the surface's own knots, which no typed surface shows.
  - `ExactBooleanChains.ASplineSidedExtrusionDrilled`: against the faceted answer at 128, 512 and 2,048 facets, which converges to it.
  - `NurbsSurface.LocateFindsTheNearest` and `NurbsCurve.ClosestPointFindsTheNearest`: 500 strongly bent seeded shapes against a dense sample.
  - `IntersectionCurve.ACopyThatIsNoSimilarityKeepsItsSurfaces`.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): exact Booleans of Booleans' results`.

**As built.** What was asked for, with these to add:

- **The nearest point is certain, not likely.** Starting from every span still missed a few on strongly bent shapes. Where the quick look does not end on the curve or the surface, a search by halves follows: a part is put aside only when its control points show that nothing in it is nearer. A point that is on the shape costs what it did, and where the old answer was right it is the same to the last bit.
- **A face that goes on all round.** A ball or a ring with nothing but holes in it has no loop that holds the rest. Its own loops, with the seams left out, now say whether it is such a face. A seam that runs from hole to hole had hidden it.
- **A seam across where a B-spline closes.** The surface is written again so that it closes somewhere else, and the seam is laid on that. Before, the face was refused.
- **Mass along a fitted edge** is cut at the fit's own knots (this was Task 9's). Without that the integral of a ring with forty holes did not settle.
- **Two edges that overrun the corner they meet in**, by less than that corner's tolerance, were taken for a loop that crosses itself.
- **What is cut out and put back leaves no trace on the edges.** Two stretches of fits join whichever way each runs, on the same two surfaces in either order, so a rim cut by a second bore is one edge again when that is filled in. A curve that closes has one end, not two within the tolerance: it is by its ends that it is taken for a closed one. A stretch's end is used as it stands; worked out again it was a last digit off, and the third piece of an edge did not join.
- **A new piece's number is one that is free.** The pieces that are left keep theirs, so counting new ones from nought gave two edges one name.
- **A seam's place on the edge it crosses** is looked for on every stretch of the edge that comes near, not on the nearest of 65 samples: where an edge comes back past itself that was on the wrong stretch.
- **A curve that starts a rounding past a cone's tip** or a ball's pole meets the surface there in a point, not in a stretch shorter than the tolerance.
- **A copy shares its curves as the solid it is a copy of does,** stretched or not. A stretched copy's fitted edges are on B-spline forms of their surfaces, made for each curve; two of them that are not of one curve do not join, so filling a cut in again there can leave a corner on an edge.

These faults were in code already released, and are fixed with tests of their own:

- A partial ball, scaled by different amounts along each axis, lost its exact shape at about one angle in ten.
- A STEP file's band whose seam crosses the place where its B-spline closes came in as facets. The Moon buggy's body 15 is one, and is now exact.

In random runs, none was refused and none was wrong: 5,400 operations in chains of thirty on a block; 2,880 in chains of twelve on balls, rings, cones, frustums and rods, half of them stretched; and 1,800 on solids with B-spline faces. Before this task one in twelve of the first was refused.

Parts cut three times and then put back together, in another order, are harder. Of 2,234 on every kind of solid none was wrong and three were refused, each on a ring; of 2,287 on balls none was refused. The three are left open, for Task 10's record:

- a face left of a ring that no straight seam opens, as every line round it crosses one of its loops more than once, or a hole more than twice (mended in Task 17);
- a ring and a plane whose crossing takes more steps than are allowed;
- an edge on a ring whose course by the edge of its face cannot be laid to the tolerance.

For part 2: `ExactCounterpart` tells one curve from another by its definition, but knows an `IntersectionCurve` by three points alone. It should take the fit's control points before exact Booleans reach a document.

---

### Task 9: Mass on fitted edges, and the validator's carried checks

**Files:**
- Modify: `src/modeling/src/ExactMass.cpp`, `ExactMass.h`; `src/topology/src/ExactValidator.cpp` and its header; `src/topology/src/LoopUnwrap.cpp`
- Test: `tests/modeling/test_ExactMass.cpp`, `tests/modeling/test_ExactValidator.cpp`

**Interfaces:**
- Consumes: Tasks 5–8; `IntersectionCurve::refined`.
- Produces:
  - `measureExact` integrates along an `IntersectionCurve` at its refined points, so a fitted edge between typed faces costs no accuracy (spec, goal 6). Where refining does not converge (the surfaces are tangent there) the estimate widens by what it leaves, and says so.
  - A ceiling on one solid's integration work (K M11), past which the estimate is what was reached and says so.
  - `validateExact` finds crossings with a sweep instead of every pair, finds a crossing that falls exactly on a sample point, and tells near-concentric loops from crossing ones.
  - `ExactIssueKind::InsideOut`: a shell whose signed volume is against its role (stage 1's global orientation check). `ExactIssueKind::FacesDisagree`: two faces that use a shared edge the same way.
  - `LoopUnwrap::kWholeTurn` (K M12) is settled: one constant, with a test at its limit.

- [x] **Step 1: Write the failing tests.**
  - `ExactMass.UnequalRodsToNineDigits`: 269.370327528061 within 1e-9, and the same solid's area against a quadrature of its own.
  - `ExactMass.VivianiToNineDigits`: 1,205.506213504307 within 1e-9, with the two surfaces tangent at one point.
  - `ExactMass.ItsEstimateIsHonest`: over 200 seeded Booleans of primitives, V(A) = V(A − B) + V(A ∩ B) within the sum of the estimates.
  - `ExactMass.AnEdgeThatWhipsPastAPole` (from Task 5): a ball of 3 at (3, 1, 0) and a ring of 5 and 4 about (1, 0, 4), whose skin passes 0.0012 from the ball's pole.
  - `ExactMass.StopsAtItsCeiling`.
  - `ExactValidator.ACrossingAtASamplePoint`, `.NearConcentricLoops` (0.5, 2 and 1,000 tolerances apart), `.AShellInsideOut`, `.TwoFacesTheSameWayRound`.
  - `ExactValidator.AFaceOfTenThousandHolesInASecond` (in Release; allowed more in an unoptimized build).
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): mass to nine digits on fitted edges; the validator's global checks`.

**As built.** Three commits: two for the mass, one for the validator. What was asked for, with these to add:

- **The strip between a fitted edge and the meeting it stands for** is integrated along with the edge, so the volumes come out to 12 digits and more where they had 7 or 8. Points are not moved to their refined places, as the plan had it: the edge stays where the solid has it, and what it leaves out is added. An edge with a tolerance of its own is followed on whichever of its two surfaces it lies on.
- **Where two surfaces all but touch along an edge**, where they meet is lost in rounding, by up to what the edge was fitted within. Halving does not settle that, so a stretch whose error is no more than its strip is halved four times to no gain and then kept, its error in the estimate. One body in 21,600 of the grid had no volume for want of it.
- **One ceiling for a solid**, 200 million evaluations of its surfaces (half a minute at most in an optimized build). Past it each face is integrated once and no finer, and the estimate is what that comes to.
- **Crossing loops are told by winding numbers.** A loop that does not cross itself goes round no point twice, and round none the wrong way. Two loops that do not cross are apart, or one is in the other. The validator finds the parts of each loop that come within 5 tolerances of the other or of the loop itself. Between two such parts nothing is near, so what lies beside the loop there is one place, and one point on either side tells which. A point that lies where none can unless the loops cross is a proof that they do. The rule it replaces compared the order of the edges round each place: it called a fifth of nearly concentric circles crossing, and missed a crossing exactly at a sample.
- **How sure that is.** Checked against winding numbers worked out apart from it, with no crossing missed and none made up:
  - 110,000 polygons with whole-numbered corners and 66,000 pairs of them, and all again with their corners moved by up to half a tolerance. No answer changed by the move, by where a loop starts, or by which of the two is asked.
  - 5,400 loops of lines, quarter and half circles, and 2,900 pairs.
  - 56,000 polygons and 33,000 pairs with corners 3 to 40 tolerances apart. Every overlap with room for a circle of 4 tolerances' radius was found.
  - 5,400 pairs of nearly concentric circles, 30 to 100 million tolerances in radius. None of the 1,800 that are apart is called crossing, nor any that lie across one another by 4 tolerances or less. Every one that does by more than 8 is.
- **A sweep over the holes** looks only at those whose boxes meet. A face with 10,000 took 20 s, and takes 0.12 s.
- **`FacesDisagree`** tells an open edge by its corners and a closed one, which has one corner, by the ways its two courses run. It is reported once, where such an edge had been reported as off its corner or its course.
- **`InsideOut` is `model::checkExact`'s**, not `validateExact`'s, which cannot measure a volume from where it is. What a shell should be, a body's or a void's, is told by how many of the others it lies in, whichever way those face. The STEP reader, which knows what each shell should be, finds its shells written inside out by the same code. The Boolean tests check every body with it.
- **Whole turns.** A face that has both sides of one edge at a pole goes all round it, by topology and not by a number. A ball whose seam was written with its two sides a hundred-millionth of a turn apart had been a sliver. `kWholeTurn` is left for two different edges at one longitude, and is tested on both sides of its limit.

For part 2: `ExactCounterpart` has its own check that a body faces outward, by its whole volume. `checkExact` finds one shell among several.

---

### Task 10: Property tests, the fuzzer, OpenCASCADE and the library's budgets

**Files:**
- Create: `tests/modeling/test_ExactBooleanRobust.cpp`, `tests/modeling/test_ExactBooleanBench.cpp` (tests named `DISABLED_…`), `tests/fuzz/fuzz_boolean.cpp`, `tests/fuzz/corpus/boolean/`, `tests/interop/boolean_cases_main.cpp`, `tools/interop/occt_booleans.py`, `tests/interop/test_occt_booleans.py`
- Modify: `tests/fuzz/CMakeLists.txt`, `tests/fuzz/generate_seeds.cpp`, `tests/interop/CMakeLists.txt`, `.github/workflows/ci.yml` (the fuzz lists; two steps in the interop job)

**Interfaces:**
- Consumes: everything above.
- Produces:
  - `hz_fuzz_boolean`: two to four solids (primitives, prisms and turned profiles, with placements that snap to round numbers and to one another's faces) and the operations between them. Any may be refused. Otherwise the result is valid, its names are unique, 64 random points are in it exactly when the operands say so, and the volumes add up.
  - `hz_boolean_cases`: writes 300 cases to a folder, each as its operands and its result in STEP with a JSON summary. `occt_booleans.py` reads the operands with OpenCASCADE, does the same Boolean, and compares volume and area to 1e-6, the number of solids, and the number of faces after `ShapeUpgrade_UnifySameDomain`. It also checks that our result file is a valid closed solid there. A case OpenCASCADE itself gets wrong is listed by name in the script with the closed form that shows it.

  Budgets, in Release:

  | Case | Here | CI's Linux runner |
  |---|---|---|
  | a plate less a pin | ≤ 2 ms | < 50 ms |
  | any two exact primitives, no torus | ≤ 7 ms | < 50 ms |
  | a torus and any primitive | ≤ 12 ms | < 50 ms |
  | a hole through a plate in a 500-face part | ≤ 30 ms | < 200 ms |
  | a plate less 100 pins that are apart, as one tool | ≤ 60 ms | recorded |

- [x] **Step 1: Write the failing tests.**
  - `ExactBooleanRobust.TheSameVolumesEitherWay`: 3,000 seeded pairs from 7 primitives in random frames. The volume identities hold; each result agrees with 200 random points asked of the operands' closed forms; refusals are counted and named, and stay under 1 in 1,000.
  - `ExactBooleanRobust.OnRoundNumbers`: 3,000 pairs placed as models are: on a 1 mm grid, square to the axes, with radii that make faces flush, tangent and concentric. The same checks; under 5 in 1,000 refused, each kind in the PR body. (Stage 4's defects were nearly all here.)
  - `ExactBooleanRobust.NearlyFlush`: Review Focus 1's sweep over every pair of kinds.
  - `ExactBooleanRobust.ScalesAndFarFromTheOrigin`: sizes 1e-3 and 1e5, and 1e6 from the origin.
  - `ExactBooleanRobust.SameInputsSameResult` and `.ConcurrentCallsAgree` (8 threads, under TSan).
  - `ExactBooleanRobust.StopsWhenCancelled` and `.StopsAtItsLimits`: within 50 ms of the cancel in Release.
  - `ExactBooleanRobust.FacetsConvergeToIt`: the BSP at 32, 128 and 512 facets approaches the exact volume as the facets do.
  - `StepExact.EveryImportCanBeDrilled` (in `tests/interop`, with the STEP corpus): each body of the corpus that opens exactly is drilled through its middle and cut in half by a plane. Imported edges carry far larger tolerances than ours, so this is where an exact Boolean is likeliest to refuse what the BSP did. Each refusal is listed with its reason.
  - The scenarios of `test_BooleanOp`, `test_BooleanRobustness` and `test_AdversarialModels` made from exact solids, against their closed forms.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement** whatever they expose. Fuzz locally for 10 minutes if Clang can build here; otherwise say so and let CI be the run. Each crashing input joins the corpus with its fix. If a budget fails, stage 4's quintic fits (Ruling 45) are the first thing to try.
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `test(kernel): property tests, fuzzer, OpenCASCADE and budgets for exact Booleans`. Part 1 is then ready for its second reader.

**As built.** What was asked for, with these to add:

- **A line that is all that joins two parts** parts them. A round channel cut exactly as deep as its plate is thick left one body, its halves pinched together along a line, where the conventions say two. OpenCASCADE's count showed it. Where a cut or an intersect sees such a touch, it is done again with the touches as edges, and that is taken if it makes more bodies. A touch that parts nothing leaves no edge.
- **It stops when told to**, all through: the splitting, the seams, the validator and the measuring count their work against the faceted Boolean's limits and look at the cancel flag. A search for the nearest point of a squeezed B-spline patch shares one budget between its looks.
- **`StepExact.EveryImportCanBeDrilled`** drills each distinct exact body of the corpus and halves it: some eighty cuts. Five were refused at first, and one is now (below). What was wrong:
  - a corner made on an edge that stands off its faces by more than the resolution did not reach those faces, so the curves along them ended in mid-air;
  - the reader laid a seam's other side out as a curve of a kind of its own, which nothing in the kernel could bound. A whole ball was refused.

  The parts of a body add up to it within the error each gives and a hundred-millionth of the volume. An imported edge may stand off its faces by nearly the resolution and say nothing of it, and such a body closes a little differently where it is cut.
- **The older suites' scenarios** (`test_ExactBooleanScenarios.cpp`) give their closed forms and the number of faces a person would count. A stack of 32 KB is enough; the test asks for 256.
- **`hz_boolean_cases`** writes 100 pairs, each cut three ways, for 300 Booleans.

**Random operations.** Over 100,000, on and off a grid, nearly flush, from 1e-3 to 1e5 in size and to 1e6 from the origin, held against closed forms and against points: none wrong. The fuzzer has run for about half an hour here besides CI's runs. It found one Boolean that never ended (a course with no finite reach) and one that took too long, both fixed.

**OpenCASCADE.** 3,000 pairs, 9,000 Booleans. They differ in 193, and each was traced. About 15 were the fault above. The others are OpenCASCADE's:

- its volume is wrong in about 20 pairs. Ours was confirmed there with 8 million points and by V(A) + V(B) = V(A or B) + V(A and B);
- it calls 62 of our files not valid: 61 for a face that touches itself at a corner, which it does not take or its reader's repair spoils, and one for a course of its own that misses a corner by 1.9e-7;
- its integration sticks on one ring.

STEP holds no pcurves as we write it, so each reader lays the edges out for itself. Writing them would spare it that error (stage 6).

**Budgets**, on the machine they were set for, in Release:

| Case | Budget | Measured |
|---|---|---|
| a plate less a pin | 2 ms | 0.5 ms |
| any two primitives, no torus | 7 ms | 6 ms at most (two sectors of a ball); most take 1 to 4 |
| a torus and any primitive | 12 ms | **12.4 ms** with a sector of a ball; 6.4 at most with the rest |
| a hole in a part of 500 faces | 30 ms | **32 ms** |
| a plate less 100 pins | 60 ms | 23 ms |
| a random pair, 0.001, 1 and 100,000 in size | 7 ms | 3 ms on average, at each |

The last row is there for a fault of this task's own. A box may be a little too large where it only tells what is clear of an edge, and how much was taken from the whole of the edge's course: an angle one way, a length the other. At 100,000 mm that boxed out nothing, and a Boolean took sixty times as long, with the right result. It is taken along each axis now. Every test had passed; only how long one took showed it.

*Ruling 1 (this stage).* A ring with a sector of a ball misses its budget by 3 %, and the hole in 500 faces by 5 to 9 %. That is accepted. They stood at 13.3 and 39 ms, and what could be had without tangling the parts of the Boolean has been. Half of the first goes on laying fitted edges out on their faces, which quintic fits (stage 4's Ruling 45) would shorten; they would change every fitted edge there is, for half a millisecond. In the second nothing stands out: a third is the validator and a quarter the volume, over all 500 faces for one new one. Checking only what changed is the next thing to do there, and part 2's builds will show whether it matters.

**What is refused**, always with the reason and the faces' names:

- faces between one and about five tolerances from flush, and parts of a result thinner than about eight;
- two planes about 0.07 degrees apart that share an edge;
- surfaces that touch to the second order, about a third of exact cusps, and a point where two curves touch that lies very near a face's edge or a seam;
- cuts within a few tolerances of a cone's tip, a ball a few tolerances across on a very wide disc, and a meridian that starts just past a pole;
- rings: horn tori (up to 3.5 s before it is said), rings a tolerance from sharing a circle (up to 6 s), a face left of one that no straight seam opens, and a plane that crosses one in more steps than are allowed;
- B-spline patches squeezed to a few tolerances;
- pairs that touch on a grid turned at 1e6 sizes from the origin;
- a drill through the KiCad board's first part (`kRefused` in `test_StepExact.cpp`). The file writes it as four solids, one standing on another's floor face to face, and `combine` takes bodies that do not meet one another.

Right, but with something left over: a spindle ring bored exactly through its pole may have no mesh, and says so; a ball bored within a tolerance of its pole is not read back from STEP; and where the second pass of a parting touch is refused, the one pinched body stands.

For part 2: imported parts whose bodies touch are common, and the faceted Boolean cuts them. Task 12's body by body takes care of a cut or an intersect, as long as one solid read with several bodies in it is taken apart first.

### The second reading of part 1

Four readers went over Tasks 1 to 10, each over a part of them, with programs of their own and no word of what was thought to be right. What they found was reproduced before it was mended, and each mend has a test that fails without it.

**Wrong, and said to be right:**

- **Two rings that only touch became one body.** Tori with tubes and holes of one size, linked, touch along two circles, which cross. Where the seam of one ended the one circle at that place, the intersection library took it for a place where the surfaces change sides, and half of the other circle for a crossing. It now looks to both sides of such a place. A touching along a seam through it was not reported at all, and is. Of 480 ways to place the two, 158 were right, 316 refused and 6 wrong; all are right now. Classify also refuses two faces that cross at either edge of a part too thin to exist on both of them, which is what a crossing that is none looks like: with the library as it was, that alone turns the 6 into refusals.
- **A ball or a dome read from STEP could have a volume far off**, or be left out, by the last digits its file writes. (`test_StepRounded.cpp`: files written with 4 to 9 decimals.)
- **Curves that meet, of which the intersection library said nothing.** None of them led to a wrong Boolean in some 17,000 tried, but the Booleans go by them. Two curves that end at one point, all but along one another there, gave no point (one in twelve of a sweep; new in this stage). Two arcs of one circle that share both ends gave one of the two. A curve that starts a hair off a cone's tip gave none, or one elsewhere, in up to one case in five.
- **The nearest point of a B-spline curve could be on the wrong bend**, for curves of degree 5 and more that turn sharply between the places looked at: 11 of 18,000 hard ones. Each span is now halved until no part of it can hold a nearer point.
- **The mass of a B-spline face with uneven weights, and of a steep dome, was farther off than its estimate said**, and a cone through its own tip had the area of one side. The inner integral is adaptive now, and what it leaves is in the estimate.

**Refused, crashed or never done:**

- a solid whose edges stand off its slanted faces by 1 to 20 resolutions (up to 6 in 100 Booleans on such parts): a section now reaches a corner that stands off;
- a part much smaller than what cuts it: its seams were laid by the resolution of the two together, and it was judged by its own. Where it is not sound with the first they are laid by the second;
- damaged solids: an edge without a face on its other side, faces that do not close up and courses that run round thousands of times are refused, where they were followed into a crash or for minutes;
- rings a tolerance or less from sharing a circle took up to a minute to be refused, for each step of a trace went over all of it, and 400,000 steps were allowed where the hardest pair that comes out takes 2,500. It takes 2 to 6 seconds now, and a cancel stops an intersection as it stops the rest;
- a cone's loop whose seam starts a hair off the apex could not be laid out at a coarser resolution than its own;
- a turned or moved solid could fall out of its own tolerances by a rounding: they are given a thousandth of the resolution to spare.

**Names.** Pieces were numbered by a point inside each, which moves when a hole is cut in one, and that point's place was rounded to a grid, so that level pieces changed numbers by the last digit. They are numbered by the lower corner of the box round each, places nearer than a millionth of the face are level wherever they are, and level ones go by how far they reach and where their middle is.

**Left over:** a hyperbola or a parabola cut in two by a seam that is gone is one edge again, and so are the pieces of a new seam; a corner that two edges have at their other ends no longer keeps them apart.

**Known, and left:**

- a body pinched along a line by one operation, and then cut so that the pinch is all that joins it, stays one body: (A - B) - C where A - (B + C) gives two. Only the touches between the two solids of an operation are looked for, not those of one with itself. Its volume and faces are right;
- a branch that keeps within the tolerance of a seam may be given on both sides of it. Of 44,000 cuts through a seam none was wrong or refused for it;
- a curve that starts less than a tenth of the tolerance off a cone's tip and runs nearly along the cone may be said to touch it a little farther on, or not at all;
- a tool some 300 times longer than the part is wide makes the resolution so coarse that a cut that grazes an edge of the part may be refused.

---

## Part 2: the switch

### Task 11: Facets from any exact solid

**Files:**
- Modify: `src/modeling/include/horizon/modeling/Faceting.h`, `FacetResolution.h`, `src/modeling/src/Faceting.cpp`, `src/modeling/src/ChamferOp.cpp`
- Test: `tests/modeling/test_FacetExact.cpp`, `tests/modeling/test_ChamferOp.cpp`

**Interfaces:**
- Consumes: part 1.
- Produces:
  - `facetExact` takes every face an exact Boolean makes. Today it refuses a curved face that has holes or whose outline is no rectangle in (u, v). Such a face keeps its flat strips where no edge crosses them, and is cut into flat triangles beside its holes and slanted edges, every corner on the surface.
  - **Each face at its own feature's fineness:**
    ```cpp
    struct FacetPlan {
        FacetResolution standard;
        std::map<std::string, FacetResolution> byFeature;  // the name before a face's first '/'
    };
    FacetedSolid facetExact(const topo::Solid& exact, const FacetPlan& plan);
    ```
    An edge between two faces is cut to the finer of the two.
  - A flat face with holes stays one face with inner loops, as stage 3's holed extrusions have.
  - `ChamferOp` keeps the holes of the faces it changes, as `FilletOp` does.

- [x] **Step 1: Write the failing tests.**
  - `FacetExact.ADrilledRod`, `.ASlantedCut`, `.ABallWithABore`, `.ARingWithABore`, `.AConeWithoutItsTip`: watertight, `Solid::isValid`, every face flat to its tolerance, every corner within tolerance of its surface, volumes that converge as the facets are refined, and names `<face>/facet:<k>` and `<edge>/chord:<k>`.
  - `FacetExact.EachFeatureAtItsOwnFineness`: a 64-segment pin in a 16-segment rod.
  - `FacetExact.UntouchedFacesAreCutAsBefore`: a face the Boolean left whole has the corners and the facet numbers of its feature's own faceted copy (stage 3's Rulings 44 and 45), for every primitive, extrusion, revolve and hole tool. Any it cannot match is listed, and Task 15 then reports references to it.
  - `FacetExact.WhatStillReadsFacetsWorks`: chamfer, fillet, shell and draft on a plate with a hole, a bracket with a boss, a drilled rod and a plate with 20 holes. Each builds wherever it builds on today's BSP result, and all six rows of the table above but the rim's chamfer build.
  - The chamfer of the holed extrusion that stage 3 broke is mended and pinned already (#258).
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** Expect PASS.
- [x] **Step 5: Commit:** `feat(kernel): cut any exact solid into facets, each face at its feature's fineness`.

---

### Task 12: The build carries the exact part: Join, Cut, Intersect and holes

**Files:**
- Modify: `src/document/src/FeatureTree.cpp`, `src/document/include/horizon/document/FeatureTree.h`, `src/document/src/ExactCounterpart.{h,cpp}`, `src/document/include/horizon/document/Document.h`; `src/modeling/src/FacePlane.cpp`, `EdgeProjection.cpp`
- Test: `tests/document/test_ExactBuild.cpp` (new), `tests/document/test_BodyOperations.cpp`, `tests/document/test_FeatureTree.cpp`

**Interfaces:**
- Consumes: Tasks 5–11.
- Produces:
  ```cpp
  /// The part as a build stands: its exact bodies while every feature so far was exact, else its
  /// facets. Facets of an exact part are made when first asked for, once: by facetExact after an
  /// exact Boolean, and as today (master's own construction) for bodies no Boolean has touched.
  class BuiltPart {
  public:
      bool exact() const;
      const std::vector<std::unique_ptr<topo::Solid>>& bodies() const;  // exact ones
      const topo::Solid* facets(std::string* reason);                   // null, and why, where they cannot be cut
  };
  ```
  - A feature's own faceted copy is made only when asked for as well. Today every one is built, and its cost grows with `segments`.
  - `applyFeature` takes and gives a `BuiltPart`, and every build path (`build`, `buildBodies`, `buildWithDiagnostics`, `replayUpTo`) goes through it. `BuildContext` gains the part's exact bodies.
  - Join, Cut and Intersect with an exact tool on an exact part run `exact::combine` body by body: those whose `boundsOf` meet the tool's. The rules of `combineBodyByBody` stay (a cut that empties one body of several is no failure).
  - **Reads during a build use the exact part:** the plane of a named face, an edge projected into a sketch (a circle as a circle, a fitted curve as a spline), the depth of a through-all cut, the face an extrusion goes up to.
  - A feature not yet converted takes `facets()`, and the part is faceted from there on, as today.
  - The final faceted copy is made once, at the end. If it cannot be cut, the features are run again with that check after each, and the first that fails is the one reported (Review Focus 6).
  - Components of an assembly are built with their exact bodies too (Ruling 20), but not meshed or measured. `BuildOptions::exactCounterpart` then only says whether to mesh.
  - `ExactFollower` keeps bodies through Booleans. A body whose fingerprint is unchanged keeps its mesh, now also after a rename or a reorder (stage 3's #12); `meshBody` no longer walks every body's vertices for each one.
  - A failure reads: "Feature 'Extrude' failed: the cut could not be made: <reason>".

- [x] **Step 1: Write the failing tests.**
  - `ExactBuild.APlateWithAHoleStaysExact`: `exactSolid()` is not null after a hole, has 7 faces, and its mass is exact to 1e-9 through the properties the window shows.
  - `ExactBuild.EveryHoleKind`: simple, counterbored and countersunk, blind and through, on a flat face and on a face made by an earlier cut, each to its closed form.
  - `ExactBuild.JoinCutAndIntersectOfExtrudesAndRevolves`; `.SeveralBodies`: today's `BodyOperationsTest` cases, exact.
  - `ExactBuild.EveryBuildPathAgrees`: all four paths give the same solid.
  - `ExactBuild.AFilletAfterAHoleStillBuilds`: the part is faceted from the fillet on, and says so as it does now.
  - `ExactBuild.ASketchOnACutFace` and `.AProjectedRimIsACircle`: radius to 1e-12, whatever `segments` is.
  - `ExactBuild.SegmentsDoNotChangeTheResult`: 8 and 512 segments give the same exact solid, and the Boolean takes the same time within a factor of 2 (Release).
  - `ExactBuild.ARefusalNamesTheFeatureAndTheReason`; `.FacetsThatFailNameTheirFeature`; `.ACancelStopsIt`.
  - `ExactBuild.NoBspRunsOnAnExactPart`: a counter in `BooleanOp` stays at 0 through a build of extrudes, holes and cuts.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest.** The suites that pin the BSP's numbers fail from here to Task 17. List them in the commit message and change none of them yet.
- [x] **Step 5: Commit:** `feat(document): exact Joins, Cuts, Intersects and holes`. Open part 2's draft PR.

**As built.** What was asked for, with these to add:

- **A curve that is not a circle projects into a sketch as a polyline,** 32 to the turn, not as a spline: a profile can be drawn with one, and it is what the facets gave.
- **A seam's name does not change with `segments`.** Master numbered some seams (a ball's, a hole's in a revolve) by the facets before them, so the exact body's names moved with a setting that no longer shapes it. They are the ones it has at the default fineness (`nameSeamsAs`). A file saved at another fineness has the old number: Task 15 maps it.
- **What touches is built.** The BSP joined or cut a boss, bore or pocket that touches an edge of its face, and the exact Boolean does too, but nothing after it could read a face two of whose loops meet at a point. The triangulator, the validator of facets and the display's mesher now can, where both loops have a vertex there. Loops that cross there, or run along one another, are still faults.
- **Walls thinner than chords are deep.** The facets either side of such a wall pass through one another. The build looks for that in the facets it made, and cuts them again (`FacetPlan::apart`) with only the faces finer whose facets run through the material. The display's mesher halves only the boundary chords that cut across another.
- **The facets of a face with holes** were joined to them by a bridge that could run through another hole's corner and fill it (`BoundaryMesh::keyholePolygon`). A hole on a square plate's diagonal was enough. That was so on master, wherever a plate extruded with a hole met another feature.
- **An assembly's component** copies each imported body once a build. A cancel while the facets are cut is seen before the counterpart's step.
- **Refused:** what a tool runs into, or out of, by less than about a millionth of the part's size.
- **Window tests changed here,** since they said that any second feature turns a part into facets: `ExactDisplay.FeaturesAfterAnImportAreDrawnExactlyUntilOneIsFacets` and `GuiThreadFreeTest.TheModelIsTessellatedOnceForEachBuild`.

---

### Task 13: Combine Bodies, patterns and mirror

**Files:**
- Modify: `src/document/src/FeatureTree.cpp` (`BooleanFeature`, `PatternFeature`, `MirrorFeature`), `src/modeling/src/Pattern.cpp`, `src/modeling/include/horizon/modeling/Pattern.h`
- Test: `tests/document/test_ExactBuild.cpp`, `tests/modeling/test_Pattern.cpp`, `tests/modeling/test_ExactTransform.cpp`

**Interfaces:**
- Consumes: Task 12.
- Produces:
  - Combine Bodies folds the exact bodies. `BooleanFeature::executeMulti`, which today drops an operand whose Boolean fails and says nothing, fails with the reason.
  - A pattern of features copies their exact tools. Instances whose bounds are apart go in as one tool; those that meet are joined first. A pattern of the whole part and a mirror copy the exact bodies and join them.
  - Copies are named as today (`Pattern`'s instance names, `nameImage`).
  - `Pattern::transformed` always says why a copy lost its exact form (Rulings 4 and 5), and a sheared sphere keeps one, through Task 7's poles.

- [x] **Step 1: Write the failing tests.**
  - `ExactBuild.AGridOfHoles`: 10 × 10 holes of r = 2 in a 200 × 200 × 10 plate: 106 faces, volume 400,000 − 4,000π, in one Boolean.
  - `ExactBuild.OverlappingHolesInARow`: a slot made of 9 overlapping holes; volume by the closed form for a row of overlapping circles.
  - `ExactBuild.ABoltCircleOnAFlange`, `.AGridWithInstancesLeftOut`.
  - `ExactBuild.AMirroredHalfIsOnePart`: a half mirrored in its own cut face is one body with no edge at the plane, and its flush faces are one.
  - `ExactBuild.MirroredCurvedFaces`: a drilled cone and a ring; valid, the right way out, the same volume.
  - `ExactBuild.CombineSaysWhichBodyFailed`.
  - `ExactTransform.ACopyThatLosesItsFormSaysWhy`, `.AShearedBallStaysExact`.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest** (as Task 12).
- [x] **Step 5: Commit:** `feat(document): exact Combine Bodies, patterns and mirror`.

**As built.** What was asked for, with these to add:

- **Rounds, not joins first.** Copies that meet one another are not joined into one tool before they go in: they go in in rounds, each of copies clear of one another, as one tool each. Four rounds do for a grid that overlaps both ways, and a tool of joined copies would be a second part as large as the first.
- **Whole-part patterns.** A copy whose bounds meet no other instance's keeps the part's bodies as they are, as many as it has. The bodies of the others are joined where they meet.
- **Two whole-part patterns in a row** would name two copies `/pattern:1`. They are kept apart as `/piece:<k>`, facets, chords and seam lines too (`nameApart` says what it renamed, `nameFacetsAnew` renames the facets).
- **A copy's facets keep their old names**, `X/facet:3/pattern_1:2`, though the face they are cut from is `X/pattern_1:2`.
- **A pattern, mirror or Combine Bodies that fails** may have done some of its work. The part it was given is gone then, and the build makes it again without it.
- **Copies in one place** are one: a pattern of no spacing, or right round a circle and on, costs what one copy does. A pattern whose every instance is left out fails and says so.
- **The part knows its bodies are clear of one another** when one Boolean made them, though their boxes meet, and combines them as one operand. Joining 400 overlapping plates one by one took 29 s, and takes 4 s.
- **Many holes.** What each of a face's holes cost grew with how many there were: bridging them into one loop (`BoundaryMesh::keyholePolygon`), the check that they do not cross (`GeometryValidator`), where each lies (`RegionTriangulation`), and finding the faces of two solids that are one place (`Classify`). A plate with 900 holes took 45 s to build and check, and takes 2; with 3,600 it takes 12. The volume of a face with more than some 4,000 round holes was given up, its boundary having more pieces than any face was allowed; it is allowed 64 for each edge now.
- **A sheared ball already kept its form,** and so did cones, tubes and rings, but for one matrix in 400: fitting an edge to the moved surface could settle in the wrong place, from a pole above all. It looks again where a point lands suddenly far off (`Pcurve.cpp`).
- **Red until Task 17:** `PersistentNamingTest.ACutPatternCopyIsStillOneSide` joins `ACutCylinderIsStillOneSide`. Both want the pieces the BSP cut a facet into.

---

### Task 14: Revolves on both sides of the axis

**Files:**
- Modify: `src/modeling/src/Revolve.cpp`, `src/modeling/src/ExactProfile.cpp`
- Test: `tests/modeling/test_ExactRevolve.cpp`, `tests/document/test_RegressionSet.cpp`

**Interfaces:**
- Consumes: Task 6.
- Produces: a profile with regions on both sides of the axis is turned side by side and joined by `exact::combine`. One region that itself crosses the axis is still refused, as today.

- [x] **Step 1: Write the failing tests.** `RegressionSet.RegionsOnBothSidesOfTheAxisAreRefused` becomes `…AreJoined`. A square at 5 to 8 on one side and one at 6 to 9 on the other, turned 360°, 180° and 90°, each to its closed form; mirror images of each other turned 360° are one ring.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest** (as Task 12).
- [x] **Step 5: Commit:** `feat(kernel): revolve regions on both sides of the axis`.

**As built.** What was asked for, with these to add:

- **Two Booleans' operands, not one for each region.** The regions of one side turn clear of one another, as they did, so each side is one operand (`Revolve.cpp`, `sidesOf`), and there is one Boolean however many regions there are.
- **`ExactProfile.cpp` did not change.** It gives the regions; which side each lies to is the revolve's to say.
- **Names** are the regions' own (`<feature>~region<r>/…`), counted in the profile's order, whichever side they lie to. Flush faces of the two sides are one, with the name of the side that reaches furthest.
- **A step thinner than chords are deep.** The facets of the two sides start from opposite sides of the axis, so at 7 segments they need not line up, and a thin step between the two could pass through itself and fail the revolve. Such a revolve is cut with `FacetPlan::apart`. That gave up where the facets folded over on the way finer; it goes on now (`FacetExact.cpp`).
- **Checked** on 3,600 random profiles, a shape on either side, by closed form. 14 were refused, all because the two shapes touch on the axis, which the check of the sketch says of any two loops that meet. The rest were right.

---

### Task 15: Saved references and format 33

**Files:**
- Modify: `src/fileio/src/NativeFormat.cpp`, `src/fileio/src/Migration.cpp`, `src/fileio/include/horizon/fileio/Migration.h`; every reader that looks a face or an edge up by name (`FeatureTree.cpp`, `MateGeometry.cpp`, `FilletOp.cpp`, `ChamferOp.cpp`, `Shell.cpp`, `OffsetShell.cpp`, `HoleCallout.cpp`, `DrawingDimension.cpp`, `DrawingDocumentIO.cpp`, `DrawingWorkbench.cpp`, `AssemblyWorkbench.cpp`, the AI tools)
- Test: `tests/fileio/test_Migration.cpp`, `tests/integration/test_PersistentNaming.cpp`, `tests/document/test_ExactBuild.cpp`

**Interfaces:**
- Consumes: `findFace` and `findEdges` (Task 6).
- Produces:
  - All those readers go through `findFace` and `findEdges`, so a flush face is found by either name.
  - Format 33 says that names after a Boolean are the exact Boolean's. In a file of format 32 or older, each kept reference is judged on the first build:

    | A reference kept as | After the exact build |
    |---|---|
    | a whole face or edge | kept |
    | a `/piece:` of a face that is now one | kept, as the whole face |
    | a `/piece:` of a face still in several | reported and dropped: the pieces are numbered anew |
    | a `/facet:`, `/chord:` or `/seam:` of a face or edge that a Boolean made or cut | reported and dropped |
    | the same, on a face no Boolean touched | kept (Task 11 cuts it as before) |

  - The report is the one stage 3 made ("Not Everything Was Read"), and a part read in part is not saved over its file without asking, as now.
  - Mates and dimensions kept in assemblies and drawings are found by the same functions. One that is not found is reported, as now.

- [x] **Step 1: Write the failing tests.**
  - One file of format 32 and one of 31 for each row of the table, written by hand from today's names, with the feature, mate, dimension, hole callout and GD&T that keep them.
  - `Migration.APieceNeverMovesToAnother` (Review Focus 5): a grooved plate whose pieces today's build numbers the other way round.
  - `PersistentNaming.*`: names hold when a hole moves, grows until it breaks an edge, and is suppressed and brought back.
  - `Migration.AFileOfFormat33IsNotMigrated`; a build of format 32 refuses a file of 33 as it does any newer one.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest** (as Task 12).
- [x] **Step 5: Commit:** `feat(fileio): format 33, and references across exact Booleans`.

**As built.** What was asked for, with these to add:

- **Judged where it is kept, not all at once.** Only the build knows what a Boolean made of a face, and a suppressed feature, or one after the rollback bar, is not built. So each feature, sketch, mate and view that keeps old names is marked, and read when the part it names has been built (`doc::FormerNames`, `FeatureTree::readFormerNames`). The mark is saved, so a file saved before that is read right later.
- **Any chord or seam is lost once a Boolean has met the part,** on faces it never touched too: the BSP numbered the lines of the whole part in one go. A facet is kept where that very facet is still there. Where no Boolean met the part, every name is kept, and a seam numbered at another fineness than the default is mapped (`Feature::formerSeams`; Task 12's note).
- **More is kept than the table says.** What takes only the plane, axis or line of what it names is served by any piece of it (`StoredReference::anyPiece`): a hole, a mirror, a sketch's plane, a mate. A mate on one facet of a hole's wall is on the wall. Without that, every such mate in an old assembly would have been lost, since a hole's facets are all numbered anew. And an edge that is the only one between two faces is that edge, whichever piece of a face it is on.
- **Assemblies and sheets keep what they lose,** marked, and it finds nothing (Rulings 41 and 52). A sheet has a list of its own for them (`former`), and says which part format its names are of (`partFormat`). Its own version did not change: an older build opens no part of format 33 anyway.
- **`wholeFaceName` was wrong on master.** It dropped what followed a piece's number up to the next `/`, so `plate/edge:bottom/piece:1|left` became `plate/edge:bottom`, as did the edges of that piece with every other face. A mate or a projected edge on one of them could find another.
- **Taken at its word:** a chord's name in a part whose Boolean has since been taken out, in a build before this one. No Boolean met the part, so it is kept, though it was numbered by one.

---

### Task 16: Everything that reads a part

**Files:**
- Modify: `src/modeling/src/InterferenceChecker.cpp`, `src/modeling/src/Pattern.cpp` (`bodyShells`), `src/fileio/src/StepFormat.cpp`, `AssemblyStepExport.cpp`, `DrawingDocumentIO.cpp`; `src/modeling/src/Extrude.cpp`, `ExactBuild.cpp`; the window's and the AI tools' readers of `exactSolid()`
- Test: `tests/modeling/test_InterferenceChecker.cpp`, `tests/fileio/test_StepExact.cpp`, `tests/fileio/test_DrawingExact.cpp`, `tests/fileio/test_HoleCallouts.cpp`, `tests/integration/test_Pipeline.cpp`, `tests/interop/`

**Interfaces:**
- Consumes: Tasks 11–15.
- Produces:
  - **Interference** between two exact solids is an exact Intersect: its volume to 1e-9, and touching is not interference. `solidBounds` holds the bulge of curved faces. A Boolean that is refused is reported as "could not be checked", as today. A pair with a faceted solid is checked as today.
  - **STEP export** of a part with Booleans is written from its exact faces. The note that its bores are facets goes.
  - **Assembly sheets** are drawn from their components' exact parts (Ruling 20).
  - **Body or cavity** is told by exact volume, and by a probe where one body lies in another (K M10).
  - **Drawings:** hole callouts, diameters and centre marks read exact cylinders. A sheet no longer shows an edge between flush faces.
  - The leftovers of stage 3's list: `Extrude::exact()` and `exactAndBridge().exact` give one naming (K M5), a mesh is held once and not twice (#14), and the kernel paths it lists as untested have tests.

- [x] **Step 1: Write the failing tests.**
  - `InterferenceChecker.SharedVolumeIsExact` (two rods crossing: 269.370327528061); `.APinInItsHoleDoesNotInterfere` at equal radii, and does at 1e-3 more.
  - `StepExact.ADrilledBracketComesBack`: written and read again: the same faces, names of surfaces and volume to 1e-9. The interop job reads it with OpenCASCADE as one valid closed solid.
  - `StepExact.AFittedEdgeIsWithinItsTolerance`, read back.
  - `DrawingExact.ComponentsAreDrawnExactly`; `DrawingExact.AFlushFaceHasNoLine`; `HoleCallouts.AfterAnExactCut`.
  - `Pattern.ACavityIsToldByItsVolume`.
- [x] **Step 2: Run them, expect failure.**
- [x] **Step 3: Implement.**
- [x] **Step 4: Run them, then the full ctest** (as Task 12).
- [x] **Step 5: Commit:** `feat: interference, export and drawings read exact Boolean results`.

**As built.** What was asked for, with these to add:

- **A subassembly is checked part by part.** Each part in it is held against what is outside it, on its exact faces, and what they share is one pair with their volumes together. Gathered into one solid, parts that overlap inside the subassembly would have been refused. A solid of several bodies is taken body by body for the same reason, so where its own bodies overlap, what they share counts twice, as it does in its volume.
- **A fit within the resolution may still not be measured.** Between a millionth and a hundred-thousandth of a millimetre of play the exact Intersect sometimes refuses, and the pair is listed as not checked, with why. Of 400 random plates and bolts none was refused, at 6 ms a pair; on their facets a pair took 54 ms and a third could not be measured.
- **Components are always built with their exact part.** The option to build one without it is gone: nothing used it once assemblies were drawn, checked and exported exactly.
- **An assembly's sheet is cut part by part** (`fileio::AssemblySheet`), each part once for each scale however often it is placed. One that cannot be cut is drawn from its facets, and named with why.
- **The mesh is held once** (#14): a part of several bodies keeps the joined mesh and where each body is in it. The volumes of all its bodies are measured in one pass (#12).
- **Which body a cavity is in** is asked of the shells themselves: a point of it is tried against each body whose box is round it, on their exact faces where they have them, else on their triangles. A shell whose exact faces cannot be measured is measured by its corners, and a STEP export's report says so.
- **One naming** (K M5) had come with stage 3's own fixes; `ExactExtrude.ItsNamesAreTheSameBothWays` now pins it.
- **The untested paths:** most of stage 3's list has had tests since stage 4's fixes; line coverage of the kernel's own tests was read to find the rest. New tests hold a stretched copy that fails late, what a failed construction says, a sketch's gap too wide for its size, and the rounding allowance of every kind of surface and curve far from the origin. What stays untested in `Pattern::transformed` is its taking up of a rounding shortfall, which none of 60,000 random stretches of the primitives needed; the reader's tests hold the same call. Two of those 60,000 could not be stretched exactly and said why (a ball's and a cone's refitted course). Nothing in the application stretches an exact part unevenly.
- **OpenCASCADE** reads and checks four brackets too, each already the result of two Booleans, joined with, cut by and intersected with a crossing drill, one as wide as the bore, a boss round the bore and a pin that fits it. All 312 Booleans agree.

---

### Task 17: The regression set

**Files:**
- Modify: `tests/document/test_RegressionSet.cpp`, `test_DownstreamNumbering.cpp`; the suites Task 12 listed; `docs/superpowers/specs/2026-11-24-exact-kernel-design.md` (its regression list)

**Interfaces:**
- Consumes: everything above.
- Produces: a green ctest, and the list the owner's decision 1 asks for.

- [x] **Step 1: Run every model there is,** before and after: the samples (`hz_make_samples`), `tests/interop/old_parts`, every part the suites build, and 2,000 seeded feature trees of 3 to 12 features (extrude, revolve, primitive, hole, pattern, mirror, combine, then fillet, chamfer or shell). For each keep whether it builds, its volume against the BSP's at 512 facets, and its failure's reason.
- [x] **Step 2: Each model that built and now fails** is fixed, or listed in the spec's regression list and pinned in `RegressionSet` with its reason. A fillet, chamfer or shell that worked on the BSP's facets and fails on the new ones counts.
- [x] **Step 3: Re-baseline.** For each changed expectation the comment says what it was and why it moved: a face in one piece, a flush edge gone, a volume no longer from below, a chord numbered by its edge. `DownstreamNumbering`'s tables for joins, cuts and patterns are recorded again. Those for faces no Boolean touches must not change.
- [x] **Step 4: Run the full ctest.** Expect PASS, with nothing skipped or disabled.
- [x] **Step 5: Commit:** `test: the regression set and re-baselines for exact Booleans`.

**As built.** One class is refused that was built before, and is in the spec's list. The rest that failed was mended. The numbers:

- **2,000 random parts,** each built by both kernels a feature at a time (`tests/document/RandomParts.h`, 17 minutes of one core on the new one, 20 on the old). Of 13,148 steps that change the body, 23 that failed before are built, and none is lost. Of 1,148 fillets, chamfers and shells, 52 that failed are built and 10 are lost, each a fillet or chamfer whose edge runs into a round wall at a slant. No facets came out unsound, but one part's at a tolerance finer than its own. The slowest part takes 20 s, where it took 40.
- **What still fails** of the body steps, 237, says why, and failed before as well: 152 repeat or mirror a Combine Bodies, which adds or cuts nothing by itself; 58 share nothing with the part; 25 are counterbores or countersinks deeper than their hole. Two are a groove whose sharp tip just reaches a flat face, all along a circle: sound exactly, but the two sides' facets cross on that circle.
- **What the set found wrong** lay in the seams, the crossings of two surfaces, the cutting into facets and the sewing. Thirty-two parts that showed it are pinned in `test_RandomParts`, with every step's volume, and the smallest forms of them in the kernel's own tests.
- **Combine Bodies goes by bodies, not pieces.** A sawn body less another lost its second piece, on master as well; which piece stayed was the Boolean's order, and the exact one's order differs in a third of ordinary cuts. The build now says which body each piece is of (`exact::BooleanResult::origins`). A part in facets has no such record: there each piece is still a body.
- **A wall of no thickness** (a bore that touches the inside of its rod along a line) was the last of them. Both sides are cut alike along the line, and their facets paired each with its own face's.
- **Re-baselined** with the reason beside each: `DownstreamNumbering` (a groove leaves a side whole, and a cut right through numbers its pieces by place), `BridgeNumbering` (one seam's number) and `PersistentNaming` (a cut cylinder's side is one face until it is cut in two). The tables of faces no Boolean touches did not change.
- **Left for later:** a face with a cusp is shown from facets (8 of the 2,000 parts), for stage 6 with cusp meshing; a fillet that ends on a round wall at a slant, which is stage 6 itself; and that groove, whose two edges on one circle would have to be cut alike.

---

### Task 18: The stage gate

**Files:**
- Modify: `docs/superpowers/specs/2026-11-24-exact-kernel-design.md` (stage 5's *Landed* note and carried list), `CHANGELOG.md`, `README.md` (the kernel, Booleans, primitives, STEP and assembly rows), the samples if their names moved
- Create: `docs/superpowers/notes/<date>-exact-kernel-stage5-rulings.md`

**Interfaces:**
- Consumes: everything above.
- Produces: the stage's record.

- [x] **Step 1: Measure** Task 10's table again, then in the application's build: the bracket sample at 32 facets a turn against `2c1e905` (no slower), the same at 1e-4 relative accuracy (faster), and a plate drilled by 100 separate hole features. The sample is filleted before it is drilled, so its holes are still the BSP's (Decision 3). Measure it with its holes made first as well. Each overshoot is a ruling with its numbers.
- [x] **Step 2: See it.** Run the window offscreen and take pictures of a drilled rod, a flush join, a patterned plate and a ball cut flat, each shaded with its edges. Check that no seam, facet or flush edge shows. Put them in the PR.
- [x] **Step 3: Second reader** over all of part 2, as part 1 had.
- [x] **Step 4: Write the record:** the spec's *Landed* note, with what is refused and what stage 6 inherits; the CHANGELOG in a user's words; README's rows; the rulings.
- [x] **Step 5: Run the full ctest and clang-format-15.** Expect PASS and clean.
- [x] **Step 6: Commit:** `docs(kernel): stage 5's landed note, budgets and rulings`.

**As built.** What was asked for, with these to add:

- **Measured** on an idle machine, twice each. Two of Task 10's 34 cases are over, as they were (Ruling 1); the bracket sample is 2.4 % slower (Ruling 30). At an accuracy of a ten-thousandth, the bracket without its fillet takes 7.5 ms where the old kernel, which needs 50 facets to the turn for that, takes 9.0. A plate with 100 holes, each a feature, takes 1.2 s for 10.3.
- **The pictures** are one file, `docs/superpowers/notes/images/exact-kernel-stage5.jpg`. The four parts' volumes are the closed forms'.
- **Second reading.** Four readers, by layer. What they found is in the rulings, each mended in a commit of its own with a test, or carried in the spec.
- **After it,** the readers' own programs were run again on fresh seeds: 65,000 Booleans and 75,000 steps of random parts, none wrong. Each refusal left was one before too.

---

## Decisions this plan makes (for the owner to check)

The first four change what a user sees, or what an old file means. They need the owner's word. The rest are the builder's, listed so they can be overruled.

1. **After an exact Boolean, the facets come from the exact result, and the old Boolean no longer runs on such a part.**
   - *Why:* it follows the owner's decision 1 (each operation replaces the faceted one), and it is the only way a Boolean stops slowing with accuracy. It also lets a drilled plate be shelled, drafted and filleted round its hole, which fails today.
   - *Cost:* a face with a hole is one face, no longer two pieces, and the facets beside a cut are numbered anew. A saved fillet, sketch or mate that names a whole face or edge is kept. One that names a single piece or facet of a face a Boolean cut may not be; it is then reported when the file opens, never moved (Task 15).
   - *The other way:* run both Booleans side by side until stage 7. Nothing saved would move. But every cut would cost both, slow with accuracy as now, and fail when either fails.
2. **What the exact Boolean refuses, fails.** This is the owner's decision 1 again, repeated because Booleans are used far more than anything converted so far. The known refusals are surfaces that coincide only up to a curve, tori whose tube reaches their axis, and a few near-tangent placements. Task 10 measures how often it happens, and Task 17 lists every model that stops building.
3. **Once a fillet, chamfer, shell, draft, loft or sweep has made a part faceted, later Booleans on it stay faceted, as today,** until stages 6 and 7 convert those. So a hole drilled after a fillet is still a polygon for now, and one drilled before it stays exact only up to the fillet.
   - *The other way:* let the exact Boolean cut faceted parts too, each facet a small plane. A hole after a fillet would then be round. But a pin put back into a bore made of facets would meet hundreds of nearly coincident slivers, where exact and faceted kernels are both weakest, and the work would be thrown away when stage 6 lands.
4. **Flush faces of joined bodies become one face,** as the spec's "coincident faces merged" is read here and as SolidWorks does. The part's name stays, and the joined body's name still finds it. Today they stay two, with a line between them.
5. **Format 33,** so that a file says which Boolean its names came from. Older files are judged once, on opening. Files saved between stages were agreed to be best effort (the owner's decision 2), so this is more than was promised.
6. **Pieces of a split face are numbered by where they lie on it,** not by the order the Boolean met them.
7. **Touching is not cutting,** and bodies that only touch stay separate bodies.
8. **A ball's poles are moved out of the way** rather than handled where they fall.
9. **Two pull requests,** the first with no change a user can see, each read by a second reader before it is called ready.
10. **Left out:** several Booleans at once on several cores, faster curve fitting unless a budget fails, tori whose tube reaches their axis (stage 6), and deleting the BSP (stage 7).
