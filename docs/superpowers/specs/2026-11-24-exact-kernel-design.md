# An exact B-rep kernel — design

Horizon CAD's solids are faceted today: every curved face is a set of flat
polygons, with the true surface carried beside them as a label. This design
replaces that with an exact boundary representation, built in-house, in
stages, each of which ships.

## Intent

To compete with SolidWorks, a part's geometry must be the geometry the user
designed, not an approximation of it that every operation then works on. The
faceted kernel shows its limits where SolidWorks users push hardest:

- complex fillet intersections, and fillets on curved faces;
- tangential intersections of curved surfaces;
- small features on large models, and thin walls;
- STEP round trips at high precision;
- Boolean time as resolution rises (a 2,048-facet cylinder takes seconds);
- chains of operations on curved faces, each adding error.

The owner has chosen to build the exact kernel in-house rather than adopt
OpenCASCADE, and accepts that it is long work. Done well, it is the part of
Horizon that matters most and that no one else's code decides.

## What exists today

Mapped from the code (November 2026):

- **Geometry.** Every surface is a `geo::NurbsSurface` and every 3D curve a
  `geo::NurbsCurve`; planes, cylinders, cones, spheres and tori are NURBS made
  by factories, and nothing records which kind a surface is. NURBS curves are
  fairly complete (knot insertion, segment, degree elevation); NURBS surfaces
  evaluate with first derivatives and invert points, but have no knot
  insertion, splitting, second derivatives or trimming.
- **Topology.** A half-edge B-rep (`topo::Solid`, `Face`, `Edge`, `Vertex`,
  `HalfEdge`, `Wire`), soft-deleted, with Euler operators. A face's boundary
  is its 3D loop; `Face::surface` is a planar patch for kernel-made faces, and
  `Face::analyticSurface` the ideal surface, shared by the facets of one
  cylinder. There are no trimming curves in a surface's parameters (pcurves)
  and no per-entity tolerance.
- **Operations.** Primitives, extrude, revolve (and so holes), loft and sweep
  build facets at construction (32 per turn by default; the count is a saved
  parameter). Booleans triangulate the loops and run a BSP CSG in doubles,
  then sew; fragments keep their ideal surface, new intersection edges lose
  theirs. Fillets and chamfers work between flat faces only, with an exact
  blend surface kept as the label of its facets. Shell and draft work on
  loops.
- **Consumers.** Rendering, mass properties, interference, drawings (hidden
  lines) and Booleans read faces through one function,
  `BoundaryMesh::extractFacePolygons`. Mates, silhouettes, STEP export and
  `IdealMassProperties` also read the ideal labels.
- **Robustness.** Tolerances are global constants (`math/Tolerance.h`).
  `ExactPredicates` is tolerance arithmetic, not exact predicates.
  `SurfaceSurfaceIntersection` intersects triangles and nothing uses it.
- **STEP import** reads exact faces and then facets them on purpose
  (`Faceting::facetCurved`), because nothing downstream could use them.
- **Naming.** Names are genealogy strings; facets are `<face>/facet:<k>`,
  chords `<edge>/chord:<k>`, Boolean pieces `/piece:<k>`, and
  `logicalFace`/`logicalEdge` strip those suffixes. Three naming schemes are
  kept for old files. Native files are format 31.

## Goals

1. **Faces are exact.** A face is a region of an exact surface, bounded by
   exact edges; a cylinder is three faces (side, two caps), not 34.
2. **Exact intersections.** Surface/surface, curve/surface and curve/curve
   intersection: closed form for the analytic pairs, robust marching for
   NURBS, including tangent and overlapping cases.
3. **Exact Booleans.** Union, subtract and intersect of exact solids, giving
   exact solids, replacing the BSP CSG.
4. **Exact blends.** Constant and variable radius fillets and chamfers between
   any faces the kernel supports, vertex blends where three or more meet.
5. **Every existing feature keeps working at the end**: extrude, revolve,
   hole, loft, sweep, patterns, mirror, shell, draft, sheet metal, assemblies,
   drawings, STEP, mates, the AI tools. During the stages an exact operation
   may fail on a model master builds (see the owner's decisions below), but
   never without saying why.
6. **Exact numbers.** Volumes, areas and centres of mass to 1e-9 relative
   for solids bounded by closed-form geometry, not from below as facets give
   them. Where a boundary is a fitted intersection curve, mass properties
   integrate against it refined on demand to that accuracy (an
   `IntersectionCurve` keeps its two surfaces so it can be). An imported solid
   is exact to the tolerance its file gives its edges, and the report says
   which. *(Builder check; my call.)*
7. **Exact exchange.** STEP import keeps faces exact; export writes them
   exactly. A round trip keeps each surface's shape within the modelling
   resolution and its kind as the file gave it: a `CYLINDRICAL_SURFACE` comes
   back as one, and a `B_SPLINE_SURFACE` as the same B-spline, even when it is
   a quadric. Recognising a NURBS as a typed surface applies to surfaces
   Horizon makes, not to imported B-splines. *(Builder check; my call.)*
8. **One kernel at the end.** The BSP CSG, the facet-at-construction code and
   the ideal labels are deleted once nothing needs them.

## Non-goals

- Adopting OpenCASCADE or any other kernel as a dependency. (OpenCASCADE stays
  a test oracle in CI, as it is today for STEP.)
- Exact (rational or multi-precision) arithmetic throughout. Geometry is
  doubles with a tolerance model; only topological decisions use robust
  predicates.
- Faster rendering, GPU tessellation, or new modelling features beyond what
  the exact kernel needs. (They may follow.)
- Changing sketches or the 2D drafting entities.

## Anti-goals

These would make the work a failure even if it compiled and ran:

- **Fallbacks that hide failure.** An exact operation that fails says why; it
  never quietly runs the faceted code instead.
- **Failures nobody tracks.** An operation switched to exact may fail on
  models the faceted one built (owner's decision 1, below); each such model
  in the regression set is listed when its stage switches over, with why it
  fails, and worked down. A failure outside the list is a bug.
- **Silent changes to saved parts.** An old part opened after a change says
  what changed (references that could not be carried over), never drops them
  quietly.
- **Unbounded slowdowns.** An exact operation may be slower than its faceted
  counterpart at 32 facets per turn, but not by more than the budgets below,
  and it must be faster at the accuracy the user asked for.

## Constraints

- C++20, in-house, under GPL-3.0-or-later; no new third-party geometry library.
- Every CI gate stays green on every PR: GCC 11, MSVC and Apple clang builds,
  AddressSanitizer, ThreadSanitizer, clang-tidy-15, clang-format-15, coverage,
  fuzzing, the OpenCASCADE STEP interop job.
- Existing tests keep passing, or are re-baselined on purpose: about a hundred
  assert facet counts (n + 2 faces for a cylinder) or volumes from below, and
  change when faces stop being facets. Each such change is named in its PR.
- Old native files (formats 1 to 31) and their three naming schemes still
  open (see Migration). Files saved while the stages land are best effort
  (owner's decision 2, below).
- Kernel code runs on workers (rebuilds, imports): it stays free of global
  mutable state.

## Approaches considered

1. **Replace in place, a layer at a time (chosen by the owner).** Exact
   representation first, then each operation converted, with two bridges that
   keep everything working meanwhile. Every stage ships something visible.
2. **A separate exact kernel, built to completion, then switched to.** More
   freedom in its design, but nothing visible for a long time and one large,
   risky switch at the end.
3. **Exact operations falling back to faceted ones on failure.** Safer at
   first, but two kernels forever, and the fallback hides exactly the failures
   that must be fixed.

**Old parts (chosen by the owner): one kernel.** Parts made by the faceted
kernel are rebuilt exactly when opened; their facet-level names map to whole
faces; what cannot be mapped is reported. Volumes move toward their true
values. Horizon is unreleased (0.1.0), so few such files exist.

**When an operation goes exact (owner's decision 1, after the builder check):
at its stage, for everyone.** Each converted operation replaces the faceted one
when its stage lands, not behind an opt-in. A model it cannot handle fails
with the reason, never by falling back to the faceted code. The regression set
(every test, the samples, the STEP interop corpus, the adversarial models, the
beta tasks) is run at each switch, and every model that built on master and
fails now is listed, with why, in the stage's PR and worked down after.

**Files saved during the stages (owner's decision 2): best effort.** Only parts
made by the final kernel, and those from before the change (format 31 and
older), are promised to open as they were. A part saved mid-way may lose
references when a later stage changes what its operations produce; they are
reported by the same "Not Everything Was Read" mechanism, but no per-stage
format versions or mappers are kept for them.

## The design

### Geometry

- **Typed surfaces.** A `geo::Surface` interface with `Plane`, `Cylinder`,
  `Cone`, `Sphere`, `Torus` (closed-form evaluation, derivatives to second
  order, point inversion, parameter ranges and periodicity) and `NurbsSurface`
  (today's class, extended with knot insertion, splitting, second
  derivatives). Later, `OffsetSurface` and swept/extruded surfaces as fillets
  and sweeps need them. A NURBS that is exactly a quadric (as STEP files and
  today's factories make them) is recognised and kept as its typed surface.
- **Typed curves.** `Line`, `Circle`, `Ellipse` and `NurbsCurve` in 3D;
  2D curves for pcurves (`Line2`, `Circle2`, `Nurbs2`). An `IntersectionCurve`
  holds the two surfaces it lies on and a fitted NURBS within tolerance of
  both, so it can be refined later.
- **Intersection library** (`geo::intersect`): surface/surface,
  curve/surface, curve/curve, each returning points, curves and overlap
  regions with their tolerances. Closed forms for the analytic pairs
  (plane with anything; coaxial and parallel quadrics); marching from seeded
  start points for the rest, with step control by curvature, singular and
  tangent points found and walked through, and loops closed.

### Topology

- The half-edge structure stays. A `Face` gets its surface as the carrier
  (no separate ideal), a sense (normal with or against the surface), and a
  pcurve for each of its edge uses. An `Edge` gets its 3D curve and a
  tolerance; a `Vertex` gets a tolerance. Tolerances grow only where an
  operation needs them to (tolerant modelling), and the validator checks every
  edge lies on its faces within them.
- `topo::Solid::isValid` keeps its combinatorial checks; a new exact
  validator checks geometry: pcurves agree with 3D curves, loops are closed
  and oriented in parameter space, faces do not self-intersect.

### Predicates and tolerances

- A tolerance model in one place: the modelling resolution (1e-7 of the part's
  size, scaled as `CsgTolerance` scales today), angular resolution, and how
  tolerances combine when entities meet.
- Robust orientation predicates (adaptive-precision, Shewchuk style) where a
  topological decision depends on a sign: point in 2D loop, ordering along a
  curve, side of a plane.

### The two bridges

- **Faceted copies for unconverted operations.** `Faceting::facetCurved`,
  generalised to any exact solid at a chord tolerance, gives an operation not
  yet converted the faceted solid it understands, labelled as today. Removed
  when the last such operation is converted.
- **Meshing at the read point.** `BoundaryMesh::extractFacePolygons` meshes an
  exact face (its trimmed surface, to the display or analysis tolerance) and
  hands consumers polygons as today, with each polygon's face. Rendering,
  interference, drawings and the CSG keep working unchanged. Mass properties
  move to exact integration over trimmed surfaces as soon as faces are exact.

### Naming

- A face keeps the name its feature gives it (`cylinder/side`, an extrude's
  `side:<entity>`), with no facet suffix: one face, one name.
- Faces split by a Boolean are named as pieces of their source, as now, but
  pieces of one face that end up connected are one face again.
- Edges made by intersecting two faces are named from those faces
  (`edge:<a>|<b>`), as `nameEdgesLogically` names them today, so a rim keeps
  its name through a rebuild.

### Migration

- Native format 32 records that a part is exact. A part of format 31 or older
  is rebuilt exactly on open. (One migration, from the faceted kernel; parts
  saved between stages get none, per decision 2.) References kept in
  assemblies and drawings are re-found by the same logical names when their
  part is rebuilt, and those that are not found are reported, as they are
  today. Each reference stored in it (sketch on a face,
  mates, dimensions, GD&T, hole callouts) is carried to the exact face or
  edge by `logicalFace`/`logicalEdge`, which already strip facet and chord
  suffixes. A reference that maps to nothing is listed in the "Not Everything
  Was Read" report, and the part is not saved over its old file without
  asking (the read-in-part rule).
- A feature's `segments` and `chordTolerance` parameters stop shaping the
  solid. They become its display tolerance, kept so old files read and so a
  user can still ask for a coarse display. A count low enough to look like
  intent (under 12 segments per turn, or a fillet of fewer than 4 arc
  segments) is rounded off too, and each such feature is listed in the
  report: "drawn as a 6-sided prism before; round now". *(Builder check; my
  call: few such files exist, and a polygon the user means is drawn as a
  polygon in the sketch.)*
- References stored under the two older naming schemes (Positional:
  `lateral_<i>`, `edge<N>`; FromGeometry: `side:<e>.f<k>`) cannot be mapped
  reliably: an exact rebuild has fewer faces, so `lateral_5` could name a
  different, real face. Every reference in such a feature is reported as not
  carried over, never guessed. *(Builder check; my call: a wrong face silently
  chosen is worse than one reported, and these schemes predate the Stable one
  every current feature uses.)*

- Native format 33 (stage 5) records that a part's Booleans are exact, and
  its names after one are theirs. A Boolean on facets cut a face in two along
  the planes of a tool's facets and numbered the pieces, and it numbered the
  lines of the whole part anew. So a name kept in a part, an assembly or a
  sheet of format 32 or older is marked as a former one (`formerNames`,
  `formerName`, a sheet's `former`) and read once, when the part that it
  names has been built (`doc::FormerNames`):

  | A reference kept as | After the exact build |
  |---|---|
  | a whole face or edge | kept |
  | a piece of one that is whole now | the whole one |
  | the only edge between two faces, one of them in pieces | that edge, by its name now |
  | a piece of one still in several | lost: the pieces are numbered anew |
  | a facet that is still there | kept |
  | any other facet, and any chord or seam | lost where a Boolean met the part |
  | any name, where none did | kept |

  What only takes the plane, axis or line of the face it names (a hole, a
  mirror, a mate, a sketch's plane) is served by any piece of it, or any facet
  of a round one, and is kept. What is lost is said when the file opens. A
  part leaves it out and is read in part. An assembly's mate and a sheet's
  dimension stay in the file as they were, marked as former names, and find
  nothing (Rulings 41 and 52).

- Native format 34 (stage 6) records the same of fillets and chamfers. In
  format 33 those were still cut from facets, and so was every Boolean after
  one. A part of format 33 with neither is what this build makes, and is not
  migrated. One with either is read as above, once, and so are the names an
  assembly or a sheet of format 33 keeps. Each kept name says which format it
  is of (`formerNames`, `formerName`: 32 or 33; a sheet's `former` and
  `former33`), since the two are read differently:

  | A reference in a part of format 33 kept as | After the exact build |
  |---|---|
  | a whole face or edge | kept |
  | a piece, no Boolean since the first fillet or chamfer | kept: numbered as it was |
  | a piece, after such a Boolean | as in the table above |
  | a facet of a face no blend made, no Boolean at all | kept if it is still there |
  | any other facet, and any chord or seam | lost |
  | a chord a fillet or a chamfer is on | the whole edge, and said |
  | a line of a round face, or an edge that is smooth now, one is on | lost, and the blend goes on without it |
  | the patch over a blend's only corner, or a facet of it | the patch |
  | the patch over one of several corners | lost: they were numbered in no order |
  | what a blend made of a second body (`/body:<k>/`) | the same, without the number |

  What numbered the pieces may be gone when a part is built: deleted, suppressed
  or rolled back since. A file that was read from format 33 or older keeps the
  features it had then (`formerFeatures`), and while one of them that stood before
  a reference is not built, a piece there cannot be told: it waits, and is not
  moved to another.

  A fillet or a chamfer goes round all the edges that run smoothly on from the
  ones chosen for it, where one on facets stopped. An old part's says how many
  it took on. What was cut in fewer than 4 flats to the quarter turn (a rod, a
  hole, a revolve or a fillet) is said to be round now. A blend of a part that is
  in facets still (a loft, until stage 7) is made on them as before, and keeps
  its chord.

- Native format 35 (stage 6) records the same of shells and drafts. In format 34
  those were still made of facets, and so was everything after one. A part of
  format 34 with neither is not migrated. One with either is read once, and its
  kept names say 34 (a sheet's, `former34`):

  | A reference in a part of format 34 kept as | After the exact build |
  |---|---|
  | anything, before the first shell or draft | kept |
  | a whole face or edge | kept |
  | a piece of one that is whole now, as a round part's open face is | the whole one |
  | the only edge between two faces, one of them in pieces now | that edge, by its name now |
  | a piece, no Boolean and no shell since the first of them | kept: numbered as it was |
  | a piece, after one | as in the first table |
  | a facet that leans now, or is of what a shell made; any chord or seam | lost |
  | a chord a fillet or a chamfer is on | the whole edge, and said |
  | what a shell of before Phase 163 named | lost: it named the part's faces anew, and an exact one keeps their names |

  A shell counts as a Boolean: on facets its hollow was cut out by one, which
  numbered the pieces anew.

### Stages

Each stage ends with master green, nothing worse than before, and something
a user can see. Each is several PRs.

1. **Foundations.** Typed surfaces and curves, pcurves, the tolerance model,
   robust predicates, the exact validator, meshing of trimmed faces at the read
   point. Nothing in the app changes yet; everything is tested on its own.
   *Landed:* typed analytic and NURBS surfaces and curves, pcurves, one
   tolerance model, exact predicates, the exact validator, Pattern copies that
   keep exact geometry, constrained Delaunay triangulation, and watertight
   meshing of trimmed faces at `BoundaryMesh`'s read point; nothing reads exact
   faces yet.

   Carried to later stages:
   - *Stage 2, performance:* cones and tori mesh heavily at the read point (a
     frustum 9.5k triangles, ~235 ms; a one-vertex torus 21k); refine in the live
     triangulation, grade by local radius, cache each face's mesh.
   - *Stage 2, importer:* seamless periodic faces (a band between two rims) are
     `LoopNotClosed` under the one-seam convention; the importer inserts seams.
   - *Stage 2, callers:* `BooleanOp`, `InterferenceChecker` and `SolidTessellator`
     catch `extractFacePolygons`' `std::runtime_error`; `SolidTessellator` tags one
     face per `topoId`.
   - *Stage 2, mass:* `MassProperties` surfaces the mesher's reason when props are invalid.
   - *Stage 2, validator:* a periodic edge over one period and an unwrapped
     loop's extent are unbounded; imported data is the first source.
   - *Stage 2, `triangulateRegion`:* a lower spread guard (~1e-60) and a fuzzer, as STEP pcurves are adversarial.
   - *Stage 2, transforms:* a non-similar transform (Ruling 9) converts the copy
     to NURBS instead of emptying its exact fields.
   - *Stage 2, STEP:* the writer folds Plane/Cylinder/Cone/Line scale factors (Ruling 5) into the parametrisation.
   - *Stage 2, mixed solids:* test or orient the faceted subset of an exact plus faceted solid.
   - *Stage 2, tolerance:* `ModelTolerance::forExtent(DBL_MAX)` gives an infinite tolerance.
   - *Stage 3:* pole and apex topology (degenerate edges or not, a loop's jump
     round a pole, `sameUv`'s arc-vs-chord there, a recognised sphere's frame z);
     exact primitives name their edges and vertices.
   - *Stage 4:* closed-form intersections read the surfaces' scale and axialScale.
   - *Stage 5:* the validator's O(n²) self-intersection and hole checks, a crossing
     at a sample point, near-concentric loops, and a global orientation check.
   - *Stage 6:* `Torus::invert` assumes R >= r; fillets can make spindle tori.
2. **Exact exchange.** STEP import keeps exact faces (no `facetCurved`);
   operations reach them through the faceted bridge; STEP export writes exact
   faces as they are; rendering and mass properties use the exact faces.
   *Seen:* an imported part's mass is exact, and a STEP round trip changes no
   surface.
   *Landed:* the STEP reader keeps each solid's exact faces beside their
   carriers: typed planes, cylinders, cones, spheres and tori, the file's own
   B-splines, and an extrusion as a B-spline (goal 7's one exception). It
   builds every pcurve itself, never reading the file's; lays a seam on a
   periodic face that has none; grows each edge's tolerance to the gaps it
   measures, up to a thousandth of the solid's size, and says "exact to" that;
   turns a shell written inside out; and leaves out, with why, a solid it
   cannot make exact. Mass properties are integrated over the trimmed faces,
   with an error estimate that counts tolerant edges. The read point meshes
   faces that come to a pole or an apex. The writer writes typed surfaces,
   LINE, CIRCLE and ELLIPSE, a truthful `same_sense`, and scale factors folded
   in. A part made only of imported bodies carries an exact counterpart beside
   its facets, checked against their volume, meshed once and kept across
   rebuilds; the display, the mass dialog, the AI and MCP mass tools and STEP
   export read it, and the first other feature drops it. 62 of the interop
   corpus's 64 solids come in exact; OpenCASCADE's volumes agree with theirs
   to 2.4e-6 or better, and each export reads back exact, within its solid's
   own error estimate. Old part files still open: a body whose exact form
   fails opens as it did, and the load says so.

   Stage 1's carries closed here: the read point refines in place and grades
   tori (cones are staggered instead), seams, the callers' catches and one tag
   per face, the mass reason, the validator's period bounds, the
   triangulator's spread guard and fuzzer, the writer's scale factors and
   `forExtent`'s huge extents. Three go on to stage 3 (below).

   *Budgets,* measured once at the gate (Ruling 45): master's reader at
   `7b381819` and stage 2's, built alike (Debug, the same flags), timed with
   the same harness on the same texts, back to back, best of 3, twice.
   - Importing each corpus file is within 2× master: the worst is IronCAD at
     ×1.27, and the Moon buggy takes a tenth of master's time.
   - Reading back the STEP Horizon wrote before stage 2 (its faceted part,
     read as an import reads it) is within 2× master for 15 of the corpus's 18
     parts. KiCad (×2.73), Shapr3D (×2.42) and ProE (×2.11) are over. The
     time is the exact pass on B-spline faces: general-path pcurves (29–48% of
     the read) and the validator (15–25%), which runs twice on these three
     because its first pass finds last-bit rounding to take up (Ruling 66).
   - An old part file holds each imported body as it was read, one B-spline
     face per face, not that faceted export. Master's open parsed each body
     and built its carriers, and faceted it in the build after. Stage 2's
     open makes each body exact, at up to ×6.4 master's read per part (×3.7
     over all 64 bodies): ProE's 14 bodies take 0.95 s (master 0.18 s),
     IronCAD's 0.39 s (0.06 s). Only irnas (×1.97) and the emblem, which
     fails at once, are within 2×. 60 of the 64 bodies reopen exact, and four
     as they were (below). Stage 3 could not reproduce master's side of this
     comparison: with its harness, `7b381819` reads ProE's 14 bodies in
     1.75 s, not 0.18 s (stage 3's budgets, below).
   - No ctest takes over 60 s; the slowest takes 35 s.

   *Regression list,* 2 corpus solids and 12 shape classes: what master read
   faceted and stage 2 leaves out, each with its reason (anti-goal "failures
   nobody tracks"). The two solids are in 2 of the corpus's 20 files (the
   manifest's `exact_failures`):
   - `occt_euclid_screw`, solid #12: face #709 is a spindle torus (minor
     radius 54.87, major 8.25), and `Torus::invert` takes every torus for a
     ring. Stage 6, as stage 1 carried it: since its Task 2 the screw reads
     exact, with OpenCASCADE's volume, and is off the list.
   - `creo_opencellular_emblem`, solid #119: Creo writes edge #2008's end
     vertex 0.374 mm off its line, beyond the limit of 0.0853. The emblem's
     twelve shells are one surface model, so all twelve bodies master read are
     left out.

   The classes, found by the stage's tests and probes. The first two are the
   corpus solids'; the last is the corpus parts' own exports from before
   stage 2:
   - a spindle torus (stage 6);
   - an edge, vertex or seam standing off its face beyond the limit, a
     thousandth of the solid's size;
   - a sphere, torus or closed B-spline face whose region holds a pole or
     wraps the surface, so that its loops run against its `same_sense`: a
     Parasolid-style ball with a flat, a torus cut into a patch and the rest
     (Ruling 17);
   - a ball split into two faces by two meridians;
   - a hole within about 0.03 rad of a sphere's pole ("inner loop lies outside
     the outer loop");
   - a B-spline ball bounded by one pole-to-pole seam;
   - a B-spline face whose pole row spreads 3e-6 or more ("closes only after
     winding round");
   - a B-spline sphere or torus face, or a B-spline face narrower than a
     thousandth of its part, written with a careless `same_sense` (the reason
     names both possibilities);
   - a torus band whose loops wind round it both ways, as a helix does
     (Ruling 29);
   - a closed B-spline band on which no seam can be laid: its two loops wind
     round it the same way, or its seam would cross where it closes (Ruling
     27; old part files hold Onshape's and Solid Edge's bands so, below);
   - a band rim tilted so that its gap peaks between the pcurve's samples
     (Ruling 23's aliasing: a rim tilted 8e-4 strays 3.7e-7 past its
     tolerance);
   - STEP that Horizon exported before stage 2, wherever a round face's
     radius is large beside its part: plain primitives as well as parts. The
     old writer wrote each flat face as a bilinear B-spline patch sized to its
     facet polygon, the 32-gon's oriented bounding box, whose half-side is
     r·cos(π/32). A cap's true circular rim bulges past that patch by the
     sagitta, r(1 − cos(π/32)) ≈ 0.0048 r, and the solid is left out once that
     passes the limit, a thousandth of the solid's size: for a radius more
     than about a fifth of the part's diagonal. A cylinder of radius 10 and
     height 20 is left out ("its curve stands 0.0482 off its face's surface,
     beyond the limit of 0.0346"), and so are a frustum (radius 6 to 2, height
     9) and a tube; a box with a hole, a boss, a sphere, a torus and an apex
     cone read. A pcurve straying from its edge on such a patch leaves a solid
     out too. 5 of the 18 corpus parts' exports are left out so (Alibre,
     build123d, FreeCAD, Fusion, the Moon buggy, the last 4.5 off at a limit
     of 4.49). Such a file is a fresh STEP import, so decision 1b holds: left
     out, with why. Old part files do not hold this text; they hold each body
     as it was read (Ruling 10).

   Changed, not left out: the faceted copy of a body, which features work on.
   A band's changes with its new seam: Onshape's faceted volume is now 0.81%
   under its exact one (it was 0.61%), Alibre's 0.63% (0.61%), and IronCAD's
   shrinks too. This holds for old part files on open as well, so a saved
   part's features rebuild on a different copy than they did. Of the corpus's
   64 old-part bodies, 8 read exact with a faceted copy of another volume
   (master's, then stage 2's):
   - IronCAD, 7.0216778e7 → 7.0213538e7 (−4.6e-5);
   - Alibre, 43.903179 → 43.895323 (−1.8e-4);
   - the Prusa hinge, 8541.6114 → 8542.0277 (+4.9e-5);
   - the NX plate, 35698.440 → 35698.696 (+7.2e-6);
   - four Moon buggy bodies, 1022987.76 → 1023026.43 and 869544.08 →
     869572.47 (+3.8e-5 and +3.3e-5), and two of 19181081.8 → 19181745.6
     (+3.5e-5).
   The Moon buggy bodies and the NX plate change with their new seams alone.
   The hinge changes with the B-spline fixes alone: `NurbsSurface::locate`
   and `project` (Ruling 12) place its facets' points otherwise. IronCAD and
   Alibre change with both. The other 56 bodies' faceted copies keep their
   volumes to 8.8e-8 or better, and the same edges and facets. Among them are
   the two bodies kept as they were, Onshape's and Solid Edge's, which move
   by the B-spline fixes alone (708529.956 → 708529.894, 684.443891 →
   684.443858).

   Carried to later stages:
   - *Stage 3, transforms:* a non-similar transform converts the copy to NURBS
     (stage 1's; no stage-2 path transforms an exact solid other than
     similarly).
   - *Stage 3, mixed solids:* orient the faceted subset of an exact plus
     faceted solid (stage 1's; stage 2 makes none).
   - *Stage 3, mesh cache:* each face's mesh cached (stage 1's). The display
     meshes once per build and keeps the counterpart across rebuilds; exact
     construction is what re-meshes faces.
   - *Stage 3, bridge:* `facetCurved` for faces with no carrier (every
     imported exact face keeps its carrier). `Pattern::bodyShells` tells voids
     by their polygons or carriers, so a carrier-less exact solid with a void
     could be misread.
   - *Stage 3, poles* (stage 1's pole topology, now with its cost on the
     regression list): faces whose region holds a pole or wraps the surface,
     a ball of two meridian faces, a hole near a pole, a pole-to-pole seam on a
     B-spline ball, spread pole rows. The mesher knows poles on the outer loop
     only: a hole touching a pole, a zero-length edge along one, or an edge a
     hair past an apex fails to mesh, saying so.
   - *Stage 3, seams:* a torus band winding round both ways needs both seams,
     which the joined loop's cancelling winding cannot place (Ruling 29).
   - *Stage 3, pcurves:* a gap that peaks between `pcurveOn`'s samples reads up
     to ~28% low, so an "exact to" can read low and a tilted band rim is left
     out (Rulings 23 and 64); the fix belongs with the tolerance model.
   - *Stage 3, assemblies:* exact STEP export of an assembly. Its components
     are built without their counterparts, so it writes facets, as master does
     (Ruling 56).
   - *Stage 3, mirror:* `Pattern::transformed` with a reflection leaves a
     cone's exact solid failing the validator ("closes only after winding
     round the surface"). Stage 2 never reaches it, since a mirror drops the
     counterpart (Ruling 47).
   - *Stage 3, callers:* a script's mass properties are still faceted (the
     dialog, the AI and MCP read the counterpart); an interference pair's
     reason is not shown; the status line's exact note is not translated;
     exact mass is integrated on the GUI thread under `RebuildMode::Always`
     (IronCAD 391 ms, Debug); STL export meshes the kept counterpart again.
   - *Stage 3, mass:* a dense B-spline face (~150 × 150 knots) can run out of
     its evaluation budget; a thin part's estimate stops at Gauss–Kronrod's
     floor.
   - *Stage 3, old parts:* a body whose exact form fails opens from facets
     with a note until format 32's migration (Ruling 10). Four of the
     corpus's 64 bodies do: Onshape's and Solid Edge's seamless bands, which
     the old writer wrote as closed B-splines ("its two loops wind round it
     the same way"), a Moon buggy body ("its seam would cross where its
     surface closes"), and the emblem (its vertex off its line).
   - *Stage 3, speed:* the overshoot of budget 2, and of opening an old part,
     is accepted for stage 2 (Ruling 67). Fresh imports, the main path, meet
     budget 1 (the worst is ×1.27). Opening the corpus's largest old part takes
     under 1 s in Debug, and the added time is the exact pass that is this
     stage's purpose. The speed work goes to stage 3: general-path pcurves on
     B-spline faces, the validator, and its second validation (Ruling 66 runs
     it twice on six of the 18 old exports). Stage 3 migrates every old part
     on open, so it meets this cost first. Two more costs, measured in Debug
     with the same harness:
     - *Open to display.* The first build after opening a part made of imports
       also meshes and integrates its exact counterpart, where it faceted the
       part alone before: the Moon buggy 1.35 → 4.83 s, IronCAD 0.23 → 1.35 s,
       ProE 3.11 → 4.57 s, Shapr3D 0.20 → 0.29 s. Each later build reuses the
       counterpart while the imports are as they were.
     - *Each rebuild.* A worker's rebuild copied the part by writing its
       imported bodies as STEP and reading them again through the exact pass,
       and the copy, a last bit otherwise, meshed the counterpart again
       whenever a build changed threads (Ruling 51's key). The copy now shares
       the document's bodies, which nothing changes once read, so a rebuild
       reads no STEP and either thread reuses the other's counterpart. Per
       rebuild of an import-only part (copy, read and build, the document's
       counterpart offered): IronCAD 1656 → 229 ms (master 478), the Moon
       buggy 4991 → 1385 ms (master 9599), ProE 3484 → 3216 ms (master
       3785), Shapr3D 338 → 201 ms (master 277), and IronCAD's old part
       2050 → 228 ms (master 477).
   - *Stage 3, platforms:* two results can differ by the last bits a
     platform's maths library gives.
     - A body's faceted copy can differ by one column of a band's facet grid
       where the band's width divided by its column spacing is a whole number
       but for rounding (`trimmedFacets`, as on master). The Solid Edge old
       part gives 3,796 faces on one platform and 3,868 on another, its volume
       1.7e-5 apart, within the facets' own error. Making the grid
       deterministic would move the faceted copies of a dozen corpus bodies,
       so it waits until the bridge's last users go; stage 7 deletes it.
     - An edge whose stray sits on Ruling 66's rounding bound (16 units in the
       last place of what its measure is computed from) can be taken up on
       one platform and reported on another. No corpus file sits there: the
       manifest, whose `exact_failures` is strict both ways, reads alike on
       Linux, Windows and macOS.
   - *Stage 5:* still no geometric orientation check in the validator; the
     counterpart's volume check against its facets stands in for it.
   - *Stage 6:* the spindle torus, unchanged (the screw is on the regression
     list).
   - *For the owner, settled after stage 2 (2026-11-26):* the display's
     weight on a large part was its chord tolerance, not its angle. The Moon
     buggy drew 329,308 triangles, its cache 26.5 MB (5.8 MB on master), and
     302k of them were its four wheels: spheres of radius 254 and tori of
     127 about 254, meshed to 0.1 on a part 4488 across. The angle did not
     move it (329,324 at 0.5 rad, 329,436 with no angle limit at all). The
     owner chose 0.5 rad between neighbouring triangles (26 chords a turn
     where the angle sets them, where 0.35 made 36) and a chord tolerance of
     max(0.1, 1.5e-4 × the part's diagonal). Triangles and cache, stage 2 →
     the owner's tolerance: the Moon buggy 329,308 → 49,462 (26.5 → 3.9 MB);
     IronCAD (1263 across) 41,242 → 20,892 (3.9 → 2.1 MB); ProE (1235
     across) 76,238 → 43,430 (7.9 → 4.7 MB); irnas (112 across, at 0.1
     still) 10,000 → 5,568 (1.3 → 0.8 MB).

     Stage 3 steps the part-relative tolerance down to a quarter octave
     (stage 3's Ruling 29; `SolidTessellator::displayTolerance`): 0.1 ×
     2^(k/4), the largest such step not above 1.5e-4 of the diagonal, so
     never coarser than the owner's and at most 19% finer. A part up to
     about 793 across is drawn to 0.1, and a small edit to a larger one
     keeps its tolerance, and so its bodies' meshes. Measured in stage 3,
     the owner's → stepped: the Moon buggy 49,460 → 50,452 triangles
     (3.95 → 4.02 MB), IronCAD 20,878 → 23,844 (2.07 → 2.34 MB), ProE
     43,430 → 46,410 (4.71 → 5.10 MB); irnas, at 0.1, 5,608 either way.

   For the owner to check, the decisions stage 2's plan made:
   - *The exact counterpart, not exact parts everywhere.* Operations and every
     reader of ideal labels (mates, silhouettes, sketch on a face, fillets,
     drawings) keep getting the faceted part; only rendering, mass and export
     read the counterpart. It widens stage by stage until the faceted part is
     deleted in stage 7.
   - *The bridge stays `facetCurved` of the carriers,* since every imported
     exact face keeps its carrier.
   - *Pcurves are built, never read from the file:* one code path, as
     exporters parametrise analytic surfaces' pcurves differently.
   - *SURFACE_OF_LINEAR_EXTRUSION round-trips as a B-spline;* there is no
     typed extrusion surface yet.
   - *Old part files' embedded STEP is NURBS only,* so an imported body saved
     before stage 2 reopens with exact B-spline faces, not typed ones: still
     exact, and files saved between stages are best effort (decision 2).
   - *Deferred to stage 3:* non-similar transforms, mixed solids and the
     per-face mesh cache (above).
3. **Exact construction.** Primitives, extrude, revolve (and with it holes,
   sheet metal's bends) build exact faces; migration of old parts; naming
   without facets. *Seen:* exact volumes, a cylinder of three faces, smooth
   silhouettes in drawings at any zoom. (A part with a Boolean is still
   faceted after it until stage 5.)
   *Landed:* primitives, extrusions, revolves, holes' tools and sheet-metal
   flanges build exact faces, each named as master named its facets, less
   the facet (`<feature>/side`, `side:<entity>`), and their edges by
   `nameEdgesLogically`. A cylinder is three faces. A cone runs to its apex
   and a sphere to its poles with no degenerate edge: a loop jumps along the
   pole in (u, v). A torus is typed; one whose tube reaches its axis is
   refused, as master refused it (Ruling 2). An extrusion's side is a plane
   for a line, a cylinder for an arc swept square to its sketch, and a NURBS
   extrusion otherwise; a hole in its profile is an inner loop of each cap,
   not a Boolean, and each region is a shell of its own. A revolve turns
   each curve of its profile into a plane, a cylinder, a cone, a sphere, a
   torus or a NURBS surface of revolution. A hole's tool is its half-section
   turned exactly. A sheet's bend is two cylinders, its inside at the bend
   radius and its outside a thickness further, and the sheet's faces are
   named after its sketch, the same in every build, where master's changed
   with each (Ruling 28). Volumes are their closed forms to 1e-9: the pin
   sample is 270π (848.230016), where its 32 facets enclosed 842.790191. The
   rulings named in this entry are stage 3's
   (`docs/superpowers/notes/2026-11-26-exact-kernel-stage3-rulings.md`).

   A part is exact while every body in it came, as a new body, from one of
   these features or from an exact import. The build carries that exact part
   beside the faceted one, as stage 2 carried an import's counterpart. The
   display, the mass dialog (on a worker, under the rebuild mode's rule),
   scripts, the AI and MCP mass tools, and STEP, STL and glTF export read
   it, and an assembly's STEP export builds copies of its parts to write
   each exact. A Join, a Cut, an Intersect, a hole (which is a cut) and every
   feature not yet converted drop it: the part is faceted from the first of
   them on, until stages 5 and 6 convert them.

   Every operation not yet converted reads the faceted copy, as in stage 2.
   Where master built a feature's body by one construction (a primitive, an
   extrusion or revolve of one loop, a hole's tool, a sheet's flange), the
   copy is master's own construction, named by master's own pass (Rulings 44
   and 45). Its faces, loops and edges are in master's order, so an
   operation after it numbers pieces and chords as master did and gives
   master's result. An extrusion or revolve of several loops is cut from its
   exact solid instead (`facetExact`, Ruling 23). `segments` and
   `chordTolerance` shape only the copy now. A picked or hovered face of an
   exact part is highlighted from the copy's facets, masked by the face as
   drawn, so a coarse part shows the facets a click picks (owner A1, Ruling
   39).

   The display meshes each body on its own and keeps its mesh while the body
   and the part's tolerance hold: a primitive added to the IronCAD impeller
   and edited rebuilds in 248 ms, where it took 1006 ms (Debug). A large
   part's display tolerance steps by quarter octaves (Ruling 29; stage 2's
   settled display, above), so a small edit keeps it.

   A sheet of an exact part is drawn from a copy cut from its exact faces at
   0.01 mm on paper for the sheet's views, details aside (Ruling 35). A
   cylinder's outline on a 1:1 sheet lies within 0.01 mm of its silhouette,
   where a 45-sided faceted part's lay 0.12 mm inside. Projected edges are
   still chords, and a detail's sag up to 0.01 mm times its scale over its
   view's.
   A line inside a face of the copy is named for the cut it is part of
   (`<face>/line:<n>/of:<m>/at:<k>`, Rulings 31, 34 and 36), so a dimension
   on one is reported lost after a change of scale, or an edit that cuts its
   face again, and is never measured on another line. An assembly's sheet
   draws its components' faceted parts.

   Old parts are migrated when they open, and written as format 32. Every
   feature is named Stable. A stored reference that can no longer mean what
   it meant is left out and listed, never guessed: one that a feature named
   the old ways made, one into a sheet's faces (Ruling 28), and a piece,
   region, chord or seam of an extrusion or revolve of several loops (Ruling
   23). Facet and chord references are kept as written, since the copy
   numbers facets and chords as master did, and mapping a chord to its edge
   would widen it (Ruling 40). A part that loses a reference is read in
   part: Save becomes Save As, and saving over the original asks first
   (owner A2). A feature drawn with fewer than 12 chords a turn is listed as
   approximated ("drawn as a 6-sided prism before; round now"), which does
   not stop a save. A migrated part whose first exact build fails says so,
   and is read in part. An old assembly's mates that find nothing are
   reported when it opens, and so are a sheet's dimensions that find no
   edge ("Not drawn:"), which do not make the sheet read in part (Ruling
   41). The cached mesh of a part of format 31 or older, master's facets, is
   not read.

   The kernel under them: typed surfaces and curves convert to exact NURBS
   (`toNurbs`), so a non-similar copy stays exact and a mirrored cone
   validates. A ball of two meridian faces reads exact. A cusp at a pole is
   refused at once, saying why, where the read point failed after about
   12 s (Ruling 9). A pcurve's gap is measured at its peak, not only at its
   samples, so a tilted band rim reads exact, to the peak of its gap. A
   B-spline face's mass budget grows with its spans, to a ceiling of 1e8
   evaluations (Ruling 10). A torus band whose loops wind round both ways
   gets one seam and is cut in two across it, so a STEP round trip writes it
   as two faces (Ruling 12). Rims the old writer wrote the wrong way round
   are turned, so Onshape's and Solid Edge's old-part bodies open exact
   (Solid Edge's volume 684.683542908, OpenCASCADE's 684.683543).

   Stage 2's carries closed here: non-similar transforms and the mirrored
   cone; the bridge for faces with no carrier (`facetExact`, which refuses a
   face with no surface rather than outline it); voids beside a body built
   exactly (once a shell has no carriers, `Pattern::bodyShells` measures
   every shell whose faces are all exact by its exact mass); the ball of two
   meridian faces; bands winding round both ways; gaps that peak between
   samples; exact STEP export of assemblies; the callers (a script's mass,
   an interference's reason, the exact note's kind translated, exact mass
   off the GUI thread, STL and glTF from the kept mesh where it was made at
   their tolerance); a dense face's mass budget and the thin part's floor,
   where the dialog now gives the accuracy reached ("its volume and area to
   within" so much) rather than plain "Exact"; and the speed of opening old
   parts (below).
   Settled otherwise:
   - mixed solids go to stage 5 (below): a part is exact only while every
     body is, so this stage makes none;
   - the mesh cache is per body, not per face, since the read point samples
     an edge from both its faces, so a face's mesh depends on its
     neighbours';
   - the other pole cases go to stage 5 (below): only imports make them
     now;
   - a body whose exact form fails still opens from its facets, with a
     note, after migration: two of the corpus's 64 old-part bodies.

   Stage 1's stage-3 carries are closed too. Poles and apexes have no
   degenerate edges; a loop's jump along a pole is laid round it the way the
   face's sense says; `sameUv` reads the arc along a pole, not its chord;
   and a recognised sphere's frame z is moot, since construction sets every
   frame and imports are never recognised (goal 7). Exact primitives name
   their edges. Vertices are not named, since nothing refers to one; one is
   named the day something does.

   *Budgets,* each measured when the work it times landed: the build and its
   reference built alike, timed with one harness on the same machine, back
   to back, best of 3, twice.
   - Rebuilding the bracket sample at 32 facets a turn, in Release (the
     budget above), measured again after the final review's fix wave
     (Ruling 47) at `3fec8079`: 4.330 and 4.270 ms, against master's 4.386
     and 4.343 at `6e822892` (×0.987 and ×0.983). Three sessions back to
     back gave ×0.969 to ×0.987, at a load of 15 to 16 with other
     projects' builds running. At `10c36506` (Ruling 45) it was 4.273 and
     4.256 ms against 4.409 and 4.375 (×0.969 and ×0.973). The exact
     builds add about 0.02 ms on the extrusion and 0.003 ms on a hole's
     tool, and the sewer's speed-ups make master's own construction faster
     than at `6e822892`.
     The budget's second half, faster than master at 1e-4 relative
     accuracy, waits for stages 5 and 6: the bracket is faceted after its
     fillet on both builds.
   - Reading the STEP Horizon wrote before stage 2 (stage 2's budget 2) is
     within 2× of `7b381819` for all 18 of the corpus's parts, in Debug.
     After construction landed, the two nearest the limit read at ×1.98
     (KiCad) and ×1.94 (Fusion).
   - Opening an old part. Its bodies' reads, summed over the corpus's 18
     old parts in Debug, take 2.23 s, where `7b381819` takes 8.20 s (×0.27)
     and stage 2's reader 2.77 s; every part's bodies read faster than on
     `7b381819`. ProE's 14 bodies take 0.69 s (`7b381819` 1.75 s, stage 2
     0.95 s), over the plan's 0.5 s target, and accepted (Ruling 15): they
     take 107 ms in Release, where the owner asked for well under 0.25 s,
     and what is left is the measuring itself (pcurves 42% of the read, the
     validator 18%, parsing 16%, the shell-sign check 12%).
   - Stage 2's comparison of this open with master's read ("up to ×6.4
     master's read per part"; ProE "master 0.18 s") does not reproduce.
     With the same texts and one harness, `7b381819` reads ProE's 14 bodies
     in 1.75 s, and stage 2's reader read every one of the 18 parts' bodies
     faster than `7b381819` did (2.77 s against 8.20 s in all). Master's
     side of that comparison measured something else.
   - The validator's quadratic checks, in Release (owner A4, Ruling 14):
     at most 2.6% of an old part's open and 1.6% of an import, 6.4–6.9% of
     an old faceted export (ProE 86 of 1357 ms). None passes 10% or 100 ms,
     so no prefilter.
   - A sheet of a corpus body and a primitive, drawn from the exact faces in
     Debug, within max(1 s, 3× master's sheet) (Ruling 30): the Thor base
     656 ms, the Shapr3D lid 611 ms, the Inventor hinge 983 ms. The IronCAD
     impeller's takes 1.72 s, over, and is accepted (Ruling 33): each
     B-spline face is cut by its largest curvature throughout.
   - No ctest takes over 60 s; the slowest takes 38 s. 3,122 tests pass
     after the final review's fix wave (3,109 before it); 20
     skip here, 10 that need a GL context and 10 a comma-decimal locale.
   - *Regression list,* 3 shape classes refused and 1 shown from its facets,
     a sheet refused at a scale master drew at, two classes of a sheet's
     dimension lost, and one known slow case: what master built and stage 3
     does not, each with its reason (anti-goal "failures nobody tracks"). Master is the commit just before stage 3,
     `6e822892` (Ruling 42). The regression set, run on both:
     - every test: master's 2,897 against the branch's 3,109. None of
       master's was dropped or changed for a refusal. The four it no longer
       has were renamed for what stage 3 now builds or migrates;
     - the samples. Each builds as on master. The bracket and the plate are
       faceted after their fillet and holes: master's counts, volumes and
       names. The pin is exact: 3 faces and 848.230016 (270π), where its 32
       facets enclose 842.790191. The assembly is placed by its mates, and
       the sheet is drawn as master drew it;
     - the STEP corpus: the manifest is unchanged, and every file reads as
       it says;
     - `test_AdversarialModels`: unchanged, 9 of 9. Its kinds of operand (a
       box, an L-shaped extrude), built as features, are exact, with master's
       faceted copies;
     - the beta tasks in `docs/BETA.md`, scripted through the document API,
       come out as on master:
       - task 1: a part with a hole and a fillet, edited, measured, saved and
         reopened;
       - task 2: two of it in an assembly with a coincident and a concentric
         mate, saved, reopened, and following the part when it changes;
       - task 3: a sheet with a length, saved, reopened and written as DXF.

       What a person does with the mouse, and opening the exports in other
       programs, was not scripted;
     - 124 probe models, built as a user builds them: primitives, extrudes,
       revolves, holes, sheet metal, and operations after them.

     Each refused or shown class is pinned in
     `tests/document/test_RegressionSet.cpp`, or in the test named with it.

     Refused. The feature fails with `could not be built exactly: <why>`, and
     master's construction never runs in its place (decision 1b):
     - *A revolve whose profile has an arc reaching the axis between its
       ends:* a circle touching the axis (a horn torus), an arc through the
       axis, or a ring whose inner side bulges to it. The reason is "an arc
       of the profile about (x, y) reaches the axis between its ends". Its
       surface pinches to a cusp on the axis inside the face. The exact faces
       have no topology for a pole there, and the read point would not mesh
       it. A torus primitive whose tube reaches its axis is refused as master
       refused it (Ruling 2). Carried to stage 6 with cusp meshing (Ruling
       9; below), whose Task 12 builds them, each side of the touch a face.
       What is left is an arc that touches the axis and ends a hair past that,
       still on it to the model's resolution: "an arc of the profile about
       (x, y) reaches the axis beside its end on it".
     - *A revolve whose profile has regions on both sides of the axis.* The
       reason is "its regions lie on both sides of the axis". Master turned
       each region and joined them with its Boolean. Two regions turned from
       both sides of one axis give shells that meet or overlap, which needs
       an exact Boolean: stage 5, which joins them (its Task 14).
     - *A sketch whose curves meet within the profile's join tolerance
       (1e-6) but miss by more than a thousandth of the part's size,*
       extruded or revolved. Only parts under about a micrometre are
       affected; the test is a slot 0.3 µm across missing by 0.9 nm. The
       reason is "the profile's curves miss each other at (x, y) by g, more
       than its exact form can take at its size". The limit is the tolerance
       model's (`topo::ToleranceGrowth`), the same for imports. No stage moves
       it (`ExactConstruction.AFailedExactExtrudeFailsTheFeature`).

     Built, but shown and measured from its facets as master showed it, with
     a "shown from facets" note:
     - *A revolve whose face comes to a cusp at a pole:* its surface opens
       from the pole at under 30 degrees and wider further out. Two shapes
       do this: an apple (the part of a circle outside the axis it crosses,
       R/r above about 0.866), and an arc meeting the axis tangentially at
       its end. The read point refuses the pole at once (Ruling 9), and the
       exact counterpart is dropped with why. A cone's apex and a lemon's
       tip still mesh. Carried to stage 6 with cusp meshing, and shown exactly
       since its Task 12.

     A sheet refused (the final review's I2):
     - *A sheet whose scale would cut a curved face of an exact part into
       more than 640,000 facets* (`DrawingDocumentIO::kMostFacetsPerFace`,
       four times an import's grid), is not opened: a torus 100 mm across
       (radii 40 and 10) is refused above about 54:1 (cut 1257 by 562 at
       55:1; 594,948 facets at 50:1, drawn). It says which face, how many facets and the chord tolerance:
       "face <tag> would be cut into <u> by <v> facets, more than the 640000
       a face may be: a chord tolerance of <t> is too fine for it". Master
       drew it from its faceted part. That torus drawn 841 mm across, A0's
       short side, at 8.41:1 is 105,245 facets, about a sixth of the budget,
       and the copy is never cut
       finer than the part's model resolution. Before the budget, a file's
       scale (up to just under 1e6) cut a torus 4096 by 4096 and the app ran
       out of memory with no reason given
       (`DrawingExact.ASheetAtAMillionToOneSaysWhyWithinASecond`). A
       feature's own faceted copy keeps master's counts, with no budget.

     Lost without being listed, found after stage 4 and mended:
     - *A chamfer of a plate extruded with a hole in its sketch.* Its caps
       are faces with holes since this stage (Ruling 23), where master's
       Boolean cut each in two, and the chamfer did not carry a face's holes
       through: any edge of such a plate failed with "Chamfer produced
       non-manifold topology". The set's operations after an extrude had been
       run on a drilled plate, not on one with the hole in its sketch
       (`RegressionSet.AHoledExtrusionChamfersAsOnMaster`).

     A known slow case (Task 6; the final review's T17-I1):
     - *A very thin partial revolve of a face reaching the axis,* a 0.01 rad
       lemon slice: the read point meshes it into about 200,000 triangles,
       about 23 s in Debug, with no budget to stop it. It builds; it is slow
       to show. Carried to stage 6 with cusp meshing: the mesher's grading,
       or a fail-fast budget with a reason. Since its Task 12 it takes 308
       triangles and 3 ms.

     *The faceted copy is master's own construction* wherever master's
     construction of the body was one construction (Ruling 44). That holds for
     primitives, a single loop's extrude and revolve, a hole's tool and a
     sheet's flange. Its faces, loops and edges are in master's order and
     winding. Its names are master's own, with no copy cut for them (Ruling
     45). The exceptions: an exact seam's chords after its first are named
     after the seam, the first keeping master's name (Rulings 18 and 51),
     and a sheet's names come from its sketch (Ruling 28). So
     what an operation after it numbers by the order it meets them is
     master's:
     - the pieces of a face a Boolean splits (`<face>/piece:<n>`);
     - the chords and seams that a Boolean, shell or pattern names again.

     The regression set found that the bridge, stored otherwise, moved those
     numbers silently. A sheet's length saved on master on a drilled box's
     `…/edge:bottom/piece:0|front` read 6 where master read 14. The set's
     downstream cases are now named as master named them at the same places
     (`DownstreamNumbering`, tables recorded at `6e822892`): a join, a cut, a
     shell, a pattern, an extrude with arcs, a revolve and a hole. So are
     the bracket and plate samples, sheet and all. A partial turn's flat
     faces are master's quads again, and every bend is cut into its
     `bendSegments` chords, whatever its angle.

     Changed, not refused. An old part says so when it opens, wherever a
     reference of its depends on one of the first two (Rulings 23, 28 and
     40):
     - *Faceted copies that are not master's:* an extrude or revolve of
       several loops (holes, islands, regions). It is its exact solid's
       facets, numbered its own way (Ruling 23), not master's Boolean of its
       loops. A plate with two holes has 70 faces (master 72). A washer
       turned 90° encloses 80.399405, the facets' own volume; master's
       Boolean cut 5e-5 of it more (80.395175). Its pieces, regions, chords
       and seams, and the pieces an operation after it makes, are reported
       when an old part opens. A facet named by master's Boolean may stand
       for a part of the bridge's facet of that name, the same facet uncut.
     - *Names that are new:* sheet metal's (Ruling 28).
     - *Seam chords, renamed and not reported.* An exact seam (a sphere's
       meridian, a torus's circles, a revolved arc's seam) takes master's
       name for its first chord, and that chord keeps it: a saved reference
       to it still finds that one chord, as on master, not the whole seam
       (Ruling 51; `Migration.ABlendOnASeamsFirstChordStaysOnThatChord`). The
       chords after it are `<that name>/chord:<k>` (Ruling 18), and master's
       names for them are gone: a reference to one fails at the first build,
       saying so. A grid line inside a curved face keeps master's name,
       unless that name is now an exact seam's; then it is numbered past the
       names taken (Ruling 45). A pick of the seam names that first chord,
       so a fillet or chamfer made from it is on that chord alone, as
       master's pick of it was.
     - *A sheet's dimension on a face's outline* (the final review's A-I2).
       A sheet of an exact part names the lines inside a face
       `<face>/line:<n>/of:<m>/at:<k>` (Rulings 31, 34 and 36), so a
       dimension on a cylinder's outline is lost after a change of the
       sheet's scale, or after an edit that cuts the face into another
       number of lines (its radius). Master kept it: its 32-sided part's
       `<face>/seam:<n>` stayed at the same angle through both. It is said,
       "on <face>'s outline, which this sheet now draws at another place
       (its scale, or the face's size, changed): place it again", and never
       measured on another line. Carried to stage 7.
     - *An old sheet's dimension on a line between a faceted part's facets,*
       `<face>/seam:<n>`, is lost once, at migration (Ruling 31): "on a line
       between <face>'s facets, which a sheet of the exact part does not
       draw: place it again". Carried to stage 7.
     - A part file of format 31 or older has its cached mesh, master's
       facets, left unread: an assembly reads and builds the part instead.
     - A primitive whose dimensions master refused is refused as before,
       now in the exact build's words ("could not be built exactly: these
       dimensions do not make a solid ...").

     Imports keep stage 2's list (above), now shorter: two of the corpus's 64
     old-part bodies open from their facets, the Moon buggy's body 15 ("its
     seam would cross where its surface closes") and the emblem. Onshape's
     and Solid Edge's bands now open exact. (Since stage 5 the Moon buggy's
     body 15 does too, and the emblem alone is left.)

   Carried to later stages:
   - *Stage 4:* closed-form intersections read the surfaces' scale and
     axialScale (stage 1's, unchanged).
   - *Stage 5, mixed solids:* a part is exact only while every body is, so
     no part yet holds exact and faceted bodies together. Stage 5's
     Booleans make the first, and stage 1's orientation of the faceted
     subset goes with them.
   - *Stage 5, the faceted copy:* every operation not yet converted reads
     it, so `segments` and `chordTolerance` still shape it until Booleans
     are exact, and an operation after a converted feature gives master's
     result. `BooleanOp`'s result depends on where a face's loop starts
     (`FragmentMerge`'s `removeCollinear`;
     `LargeProfileTest.AFinelyFacetedPrismsCapMeetsItsSidesCornerToCorner`),
     and the exact extrusion starts its caps' loops where master's prism did
     for it (`mastersCapStarts`). Both go when Booleans are exact.
   - *Stage 5, revolves across the axis:* a profile with regions on both
     sides of the axis is refused (above). Its two shells meet or overlap,
     which needs an exact Boolean.
   - *Stage 5, poles:* only imports make these now, and stage 5's Booleans
     make them too (a ball cut flat, a ball drilled at its pole). On import,
     a face whose region holds a pole or wraps its surface, a hole near a
     pole, a pole-to-pole seam on a B-spline ball and spread pole rows are
     left out (stage 2's list). The read point knows poles on a face's outer
     loop only: a hole touching a pole, a zero-length edge along one, or an
     edge a hair past an apex fails to mesh, saying so.
   - *Stage 5, transforms:* patterns and mirror, which stage 5 makes exact,
     copy exact solids by `Pattern::transformed`. Its old overload drops a
     non-similar copy's exact form without saying why (Ruling 4), and a
     sheared sphere's copy drops it with why, since its pole-to-pole seam
     needs a pcurve that knows poles (Ruling 5). Nothing in the application
     transforms an exact solid non-similarly yet.
   - *Stage 5, the validator:* its O(n²) self-intersection and hole checks
     (at most 2.6% of an old part's open in Release, above), a crossing at a
     sample point, near-concentric loops, and a global orientation check, as
     stage 1 carried them. The exact part's volume check against its facets
     stands in for the last.
   - *Stage 5, assembly sheets:* they draw their components' faceted parts,
     since a component is built without its exact part (Ruling 20). Most
     parts are faceted after a hole or a cut until stage 5, so few
     components have an exact part to draw before it.
   - *Stage 5, body or cavity:* where a shell cannot be measured exactly,
     `Pattern::bodyShells` (`measureShellVolumes`) measures shells by their
     corners without saying so, all or nothing across an import's shells; a
     carrier-less exact cavity (a revolve whose profile has a hole) would
     measure about 0, and a STEP export could write it as a body. The
     fallback should leave a note (the final review's K M10).
   - *Stage 5, exact mass:* each face has a ceiling of 1e8 evaluations, with
     up to three passes, and a solid none: a hostile file whose faces each
     settle just under it costs faces × minutes, on a worker and cancellable
     (K M11).
   - *Stage 5, whole turns:* `LoopUnwrap`'s `kWholeTurn` takes a pole run
     within 1e-9 of a period for a whole turn, where a run joining the two
     sides of one seam edge is one by topology; only a loop whose sense
     contradicts its face reaches it today (K M12).
   - *Stage 5, the counterpart's meshes:* `meshBody`'s per-body shell
     volumes are O(bodies × vertices), a multi-body part's mesh memory is
     doubled, and a remesh on a rename or a reorder is untested (the final
     review's application triage, #12 and #14).
   - *Stage 5, one solid named two ways:* `Extrude::exact()` and
     `Extrude::exactAndBridge().exact` name the same solid differently: the
     second's seams are renamed after master's edge at their first chord
     (Rulings 18, 45 and 51), the first's keep `nameEdgesLogically`'s
     names. Sheet metal builds from the first, every other caller the
     second; `Extrude::exact`'s doc says so (K M5). One naming, before a
     caller pairs one's names with the other's solid (the kernel triage's
     l.223).
   - *Stage 5, the kernel's tests and tidy-ups:* untested are the late
     failure's clean-up and the sheared sphere, Ruling 6's B-spline path,
     `unwrapLoop` at an apex or a pole, `turnPoleRuns`' run along v and
     `runsAlongPoint`, the fast path's peak rejection and `measureAlong`'s
     peak search, a reader-level pin for stage 2's Ruling 64, left-handed
     helical bands, the seam vertex's `startNear` hint, the fast paths, the
     coverage of `validateTakenUp`, the D-profile's `logicalEdge` collapse,
     and a check that a chord's name is unique; to tidy are one refit, grow
     and validate helper for `threeFigures` and `finish()`, `NonSimilarCarry`
     in a file of its own, the chord-shift loop and `loopSense` written
     twice, `cutAcross` against `laySeam`, `tiesOf` for a face's front loop
     that is no band's, lines and planes kept typed under a non-similar
     matrix (Ruling 8), `turnAbout`'s re-cut of a merged body at a revolve's
     resolution, and the epsilons with the lone corner's test (the kernel
     triage of the final review).
   - *Stage 6, the spindle torus and cusps:* `Torus::invert` takes every
     torus for a ring (stage 1's; the screw stays on stage 2's list). A
     typed `Torus` is made only where its ring is wider than its tube: a
     revolve's apple, an arc of a circle that crosses the axis, is a NURBS
     surface of revolution, and a torus primitive whose tube reaches its
     axis is refused as master refused it, so nothing new reaches that
     limit. An apple is only the part of its circle outside the axis; the
     lemon inside is a second face, added when it is wanted (Ruling 2). The
     read point refuses a cusp at a pole at once (Ruling 9): one opening
     under 30 degrees, a threshold not scaled with the chord tolerance; it
     looks for poles on the outer loop only. With it go the horn revolve
     refused above and the apple and tangent arc shown from facets. Fillets
     make spindle tori, so these go with stage 6's blends.
   - *Stage 6, fillets' segments:* a fillet of fewer than 4 arc segments is
     not reported at migration (spec: Migration), since fillets are not
     exact yet and their segments still shape them.
   - *Stage 6, thin slices:* the read point's mesher has no grading and no
     budget for a very thin partial revolve of a face reaching the axis
     (the lemon slice above, about 200,000 triangles); it gets one, or fails
     fast with a reason, with cusp meshing.
   - *Stage 6, the cone's snap:* `exact::makeCone` snaps a radius, or a
     difference of radii, within the model's resolution (about 1e-7 of the
     size) to an apex or a cylinder, where master's faceted cone, the
     faceted copy, caps any ring wider than `kRingEps`, 1e-12. Between the
     two, the copy's `cone/bottom` has no exact face for A1 or the
     cross-check. One threshold for both (the final review's K M13).
   - *Stage 7, drawings:* a sheet is drawn from a faceted copy cut at
     0.01 mm on paper, so projected edges are chords, not arcs and
     ellipses, in views and in a sheet's DXF export. A detail view is drawn
     from its view's copy (Ruling 35). A B-spline face is cut by its largest
     curvature throughout (Ruling 33). The grid's cap of 400 chords a
     direction, a bound against hostile files, leaves an imported rim over
     about 325 mm in radius sagging a little more than 0.01 mm on a 1:1
     sheet (Ruling 32). Stage 7 deletes the faceted bridge, so drawings
     project exact edges by then.
   - *Stage 7, picks:* picks, mates, sketches on a face and the AI's face
     lists read the faceted copy. An exact part's face highlight is drawn
     from it (owner A1) in a part's tab only; an assembly's component is
     highlighted from its exact mesh. They read exact faces when the faceted
     copy goes.
   - *Stage 7, coarse display:* `segments` and `chordTolerance` shape only
     the faceted copy. A feature's coarse display (spec: Migration) waits
     until the bridge's last user goes.
   - *Stage 7, naming:* the Positional and FromGeometry builders stay for
     the code and tests that set those schemes, and master's Stable pass
     names the faceted copy beside the exact solid's own naming (Ruling 45).
     Both go with the faceted kernel.
   - *Stage 7, platforms:* the facet grid in `trimmedFacets` can differ by a
     column between platforms (stage 2's), and goes with the bridge. An edge
     on stage 2's Ruling 66 rounding bound stays as stage 2 left it: no
     corpus file sits there.
   - *Stage 7, outline dimensions:* a sheet's dimension on a face's outline
     is lost after a change of scale or an edit that cuts the face anew,
     and an old sheet's on a line between facets at migration (the
     regression list above). Stage 7 draws exact edges and names an outline
     by its face and the view (`<face>/outline:<side>`), so the dimension
     follows the edit, as on master.
   - *Stage 7, a sheet's copy cut again:* `DrawingWorkbench::sourceFor`
     cuts the exact part again on any change of the sheet's scale, even
     within one tolerance step, whose cut is the same, on the window's
     thread (the IronCAD impeller's about 1.7 s in Debug; the final
     review's A M8).
   - *Stage 7, one naming:* five routines name a faceted copy
     (`nameBridgeEdges`, `nameAsMasters`, `nameAsMastersNamed`,
     `nameChordsAsTheBridge` and the sheet's `nameForSheet`), with two rules
     for a clash (`keepExactNamesTheirs`' `/line:` stem and `nameAsMasters`'
     `numberedPrefix`), and a spindle's chords follow master's order only.
     They become one (K M6).
   - *Stage 7, one welder:* four hash grids weld points, each its own way
     (`PointIndex`, `OwnIndex::placeVertices`, the revolve's `Welder`,
     `SolidSewer`'s `VertexWelder`) (K M7).
   - *Stage 7, file sizes:* `Faceting.cpp` is about 3,100 lines, and
     `Revolve.cpp` and `Extrude.cpp` about 1,500 each; the exact extrusion
     wants a file of its own (K M14).
   - *Stage 7, the bridge's leftovers,* which go with it: `facetCurved`'s
     untested paths; a chord's `analyticCurve` is its whole edge's; sheet
     metal's own bridge sequence, its two facet numberings (`lineRoles`'
     overwritten by `numberBendFacets`) and its untested failure paths;
     `flatCopy`'s dropped guards; `Faceting.h`'s "as the sewing would make
     it"; `piecesAcross` past 400 on the tolerance-0 path (`gridFacets`'
     refusal backs it); facetExact's build-time check, gone for single
     constructions (an exact solid that cannot be cut says so when it is
     drawn); `PartCommands`' probe, about twice as slow on huge profiles;
     and `facetedHighlight`'s hole path, untested.
   - *A localisation pass:* `ImportReport::summary()`, a report's main line,
     is English built in fileio, untranslated (the final review's A M10).
4. **Exact intersection.** The intersection library, analytic pairs first,
   then NURBS marching with tangencies and overlaps; property tests and
   fuzzing. Library only.
   *Landed:* `geo::intersect` (`src/geometry/.../intersect/Intersect.h`), four
   functions: a surface against a surface, a curve against a surface, a curve
   against a curve, and two curves in a surface's parameters. Each takes its
   operands with their boxes or ranges and the part's `ModelTolerance`, and
   gives points, curves and overlaps, each with the farthest it was measured
   to stand from either operand. Nothing in the application calls it yet. The
   rulings named in this entry are stage 4's
   (`docs/superpowers/notes/2026-12-22-exact-kernel-stage4-rulings.md`).

   In closed form: a plane with any analytic surface (a torus where it is
   square to its axis or holds it), surfaces of revolution about one axis, two
   spheres, parallel cylinders, two of one kind that are one surface, and a
   line, circle or ellipse against any analytic surface or one another. The
   curves are lines, circles, ellipses and exact rational conics. Every other
   pair takes the general path: both surfaces are cut into cells, each made
   exact by `toNurbs`, until each pair of cells is apart, holds one nearly
   straight arc, or is known from the one critical point of the separation
   near it. The arcs are marched on the true surfaces, their steps held by the
   error of the cubic they become (Ruling 31), and each branch is an
   `IntersectionCurve`, which keeps both its surfaces and can be refined on
   them. Where the surfaces are parallel the difference of their second
   fundamental forms says whether they touch at a point, touch along a curve,
   cross in branches that end exactly at the point, or pass. Coincident
   surfaces, NURBS among them, give the region they share. The general path
   answers the closed forms' cases too (`Options::closedForms`), and the two
   agree; an oracle that samples the surfaces, and knows neither path, checks
   both.

   Three rules hold on every path. Surfaces that cross and come back without
   standing the tolerance apart touch; they do not cross twice. The same
   inputs give the same results in the same order, however many threads call
   at once. A result that could not be finished says so in `problem`, with
   what was found.

   Refused, each with its reason:
   - a torus whose tube reaches its axis (stage 6), a cylinder or a sphere of
     negative radius, and a B-spline curve of degree past 32;
   - two surfaces that are one over a region a curve bounds, not the boxes'
     edges (Ruling 37);
   - a B-spline cone whose face runs through its apex onto the other nappe, or
     that touches a plane along a line through its apex (the typed cone is
     answered);
   - two tubes that touch along a circle which changes sides, where another
     branch runs through it: an elbow and its pipe, overlapping rather than end
     to end, in some placements (end to end they share their circle). Where one
     is answered, the place where the two branches meet is not listed as a
     point;
   - a curve that crosses itself exactly on the edge of a torus's window, in
     some placements, and one that crosses itself one to three tolerances past
     the end of a face (Ruling 61);
   - two faces of one surface that end on the same line, where one, all but
     closed, leaves a gap narrower than a sample of the other's edge (some 3 in
     1 000 random strips and windows held as B-splines);
   - a patch folded along a curve or shrunk to a point, and anything else that
     reaches a ceiling. The ceilings are about three times what the hardest
     ordinary case takes, or more (Rulings 40 and 54).

   *Budgets,* in Release, at `6b7e644`, by `IntersectBench` in
   `hz_geometry_tests` (disabled in ctest; run with
   `--gtest_also_run_disabled_tests`). Each run takes the median of ten calls;
   the table has the median of twelve runs. They were taken on a shared machine
   whose speed varied by a factor of two, so the range matters as much:

   | Case                                     | Target | Measured | Fastest – slowest run |
   | ---------------------------------------- | ------ | -------- | --------------------- |
   | two planes                               | 20 µs  | 8.9 µs   | 5.7 – 11 µs           |
   | plane square to a cylinder               | 20 µs  | 24 µs    | 16 – 30 µs            |
   | plane along a cylinder, two lines        | 20 µs  | 24 µs    | 16 – 29 µs            |
   | plane square to a cone                   | 20 µs  | 26 µs    | 18 – 34 µs            |
   | parallel cylinders, two lines            | 20 µs  | 29 µs    | 18 – 36 µs            |
   | plane square to a torus, two circles     | 20 µs  | 40 µs    | 35 – 65 µs            |
   | sphere on a cylinder's axis, two circles | 20 µs  | 40 µs    | 34 – 65 µs            |
   | torus on a cylinder's axis, two circles  | 20 µs  | 46 µs    | 36 – 67 µs            |
   | plane across a cylinder, an ellipse      | 20 µs  | 103 µs   | 77 – 136 µs           |
   | plane across a cone, an ellipse          | 20 µs  | 146 µs   | 99 – 196 µs           |
   | plane and sphere, a circle               | 20 µs  | 144 µs   | 112 – 210 µs          |
   | two spheres, a circle cut by a seam      | 20 µs  | 621 µs   | 506 – 950 µs          |
   | a line through a torus, four points      | 5 µs   | 8.5 µs   | 6.2 – 10 µs           |
   | perpendicular pipes                      | 5 ms   | 4.5 ms   | 3.9 – 6.8 ms          |
   | two 8 x 8 bicubics, two loops            | 20 ms  | 11.2 ms  | 8.8 – 16.8 ms         |

   The general path keeps its budgets, and goes past the pipes' in a slow run.
   Seven closed forms are over 20 µs in every run, the four before them in a
   slow one, and a line through a torus takes 6 to 10 µs, not 5. The slowest are
   those whose curve has no exact image in a surface's (u, v): the image is
   fitted, by a hundred cubics or more, to a twentieth of the tolerance (Ruling
   45). CI's runner is 2 to 7 times slower. A Boolean of two primitives has some
   20 pairs of faces, most of them planes, so its 50 ms stands.

   Carried to later stages:
   - *Reviewed after it landed:* Tasks 5 to 11, which had gone without the
     second reader Tasks 1 to 4 had, were read once more before stage 5 builds
     on them. Thirteen defects were found and fixed, most of them where a face
     ends exactly at a contact, a crossing or a corner; the notes list them.
   - *Stage 5, what a Boolean must do itself:* find the edges two faces share
     where they lie side by side on one surface (Ruling 38); join the branches
     that end at a surface's corner line, which no point is given for (Ruling
     59); trim edges at their ends, where a meeting is always a crossing
     (Ruling 11); and refuse a Boolean whose faces coincide over a region a
     curve bounds, or find the curve (Ruling 37).
   - *Stage 5, two tubes that touch along a circle which changes sides:* the
     place where a crossing branch runs through the circle should be a point
     both end at. A Boolean of two overlapping pipes needs it.
   - *Stage 5, `IntersectionCurve` edges:* a copy under a transform that is no
     similarity turns one into a plain spline, which loses its surfaces, and
     seam insertion does not take this kind of curve. Nothing makes such an
     edge before stage 5.
   - *Stage 5, nearest points on splines:* `NurbsSurface::locate` and
     `NurbsCurve::closestPoint` can settle on a local minimum of the distance
     on a strongly bent shape. The library projects from a place it knows; the
     validator's pcurve measure, faceting and seam insertion do not, and will
     meet such shapes once Booleans make them.
   - *Stage 5, a spline copy at one tolerance exactly:* a line level along a
     torus's top between 1 and 1.0002 tolerances from it takes the general
     path to its ceiling when the torus is a spline (Ruling 44).
   - *Stage 5, time:* a quintic through the second derivatives, which are
     known, would take far fewer spans than the cubics the fits use now
     (Ruling 45).
   - *Stage 6:* tori whose tube reaches their axis; `Torus::invert` takes a
     ring for granted.
5. **Exact Booleans.** Face/face intersection into edges on both faces,
   splitting faces in parameter space, classifying pieces in, out or on, and
   sewing within tolerance; coincident faces (co-planar, co-cylindrical)
   merged. Replaces the BSP CSG for exact operands, then everywhere; holes,
   patterns, combine bodies and mirror become exact. *Seen:* clean holes in
   curved parts, Booleans that do not slow with accuracy.

   *Landed:* `model::exact::combine` (`modeling/ExactBoolean.h`) takes two
   exact solids of any number of bodies and gives their union, difference or
   intersection as exact bodies, each with which bodies it came from. The
   build carries a part's exact bodies through Join, Cut, Intersect, holes,
   Combine Bodies, patterns and mirrors, and through revolves with regions on
   both sides of the axis. The part's facets are cut from the exact result
   once, at the end (`model::facetExact`), each face as finely as its own
   feature asks, for the features that still work on facets. The rulings
   named in this entry are stage 5's
   (`docs/superpowers/notes/2026-12-24-exact-kernel-stage5-rulings.md`).

   How one goes: the two solids' vertices, edges and faces are laid on one
   another, and what is within the resolution is one place; the curves where
   their faces cross come from stage 4's library and end only at those places;
   each face is divided along its sections; each region is told in, out or on
   by one point; and the regions kept are joined along the edges they share.
   Flush faces become one, with one name that answers to both. Seams are laid
   anew where a face needs one, and a ball's poles are turned away from any
   edge. A face nothing divides is carried over as it is. Every result is
   checked (`model::checkExact`) before it is given: its loops, its edges'
   tolerances, its shells' sides and its volume.

   What reads a part reads its exact faces: mass, STEP, the display,
   projection into sketches, mates, interference, drawings of parts and of
   assemblies, and the assistant's meshes. Format 33 says that a file's names
   are the exact Booleans'. An older file's are read once by the build, each
   kept where it can be told what it means and reported where it cannot; none
   is moved to another face.

   *Seen:* a drilled rod, a flush join, a patterned plate and a ball cut flat,
   drawn by the application with no seam, facet or flush edge
   (`docs/superpowers/notes/images/exact-kernel-stage5.jpg`).

   *Checked:* more than 100,000 Booleans on random and on round-number solids
   against closed forms, points and sums of volumes; 9,000 against
   OpenCASCADE, every difference traced; a fuzzer in CI; and part 2 against
   the kernel before it (the regression list). Second readers went over both
   parts. After part 2's, 65,000 more on random solids of up to four shapes
   each, checked the same way: none wrong, one in 2,000 refused. And 75,000
   steps of random parts on a coarse grid, where shapes touch one another
   more often than not: one in 7,000 refused.

   Refused by the Boolean, each with its reason and the faces' names:
   - faces between one and some five resolutions from flush (millionths of a
     millimetre on an ordinary part), and parts of a result thinner than some
     eight;
   - surfaces that touch to the second order, about a third of exact cusps,
     two planes some 0.07 degrees apart that share an edge, and a touch very
     near an edge or a seam;
   - cuts within a few resolutions of a cone's tip;
   - tori whose tube reaches their axis (stage 6), two tori a resolution from
     sharing a circle, and B-spline patches squeezed to a few resolutions;
   - surfaces that are one over a region a curve bounds (stage 4's Ruling 37);
   - a part whose own bodies meet, as some imports' do, where it is not cut
     body by body;
   - a cut through a point, not a line, where the part touches itself, as
     through the pole of a ball that just reaches a block's side.

   *Time,* in Release on the machine the budgets were set for: two simple
   solids 0.7 to 6 ms (7), with a ring 3.9 to 7.3 ms (12), a plate less a pin
   0.6 ms (2) or 100 pins as one tool 24 ms (60), the same at 0.001, 1 and
   100,000 in size. Two are over: a ring with a sector of a ball at 12.7 ms
   (12), and a hole in a part of 500 faces at 32 ms (30) (Ruling 1). Whole
   parts, rebuilt: a plate with 100 holes, each a feature, 1.2 s, where the
   old Boolean took 10.3 s; the bracket sample without its fillet 7.5 ms,
   exact, where the old took 9.0 ms to be right to a ten-thousandth; the
   sample as it is 8.6 ms against 8.4 ms (Ruling 30).

   Carried to later stages:
   - *Stage 6, blends that end on the wall itself:* the one class in the
     regression list; chamfers of a hole's rim, which never worked; and
     everything after a fillet, which is still in facets, holes drilled
     through it among them.
   - *Stage 6, faces with a cusp* have no mesh of their own and are shown from
     facets (8 of 2,000 random parts), as is a torus bored exactly through its
     pole. Since its Task 12 they have, and all 2,000 are shown exactly.
   - *Stage 6, two tori tangent to the fourth order* leave an edge that
     touches itself where no vertex is. Since its Task 2 they have the vertex.
   - *Stage 6, STEP:* the curves of edges on their faces are not written, so
     each reader lays them out for itself, and OpenCASCADE misses a corner by
     2e-7 now and then. Since its Task 13 they are.
   - *A body pinched by one operation and cut by another* so that the pinch
     is all that joins it stays one body: (A - B) - C where A - (B + C) gives
     two. Its volume and faces are right.
   - *A groove whose sharp tip just reaches a flat face* along a circle is
     exact, but its facets cross there, and the feature fails (2 of 13,148
     steps; before stage 5 too). It builds since stage 6's Task 12.
   - *A pin whose end circle is a circle of the ring it cuts* is the same: the
     two faces leave that circle along one another. So does it, but for a pin
     a thirtieth narrower than the ring's hole at 16 facets to the turn.
   - *A hole whose edge runs along a rim* within the fit of that edge is exact
     and has sound facets, but no mesh of its own yet, and is shown from its
     facets. It has one since then.
   - *The grid a trimmed face is cut on* takes its extent from 17 places along
     each edge, not from the edge's own extremes. No fault is known from it,
     and stage 6 left it so: what is past the grid is cut as what is beside an
     outline is.
   - *Sketch curves:* a projected edge that is no line or circle is a polyline
     of 32 lines to the turn (Ruling 17), until profiles can hold splines.
   - *Time:* checking and measuring only the faces an operation changed
     (Ruling 1), quintic fits for edges (stage 4's Ruling 45), and equal-sided
     triangles for trimmed cylinders, whose meshes are long and thin.

   *Regression list,* one class refused: what the Boolean on facets built and
   the exact one does not, with its reason. Before is the end of part 1
   (`117b14b`), whose parts still ran the Boolean on facets. The set, run on
   both:
   - 2,000 random parts of 3 to 12 features (`tests/document/RandomParts.h`):
     extrudes, revolves, primitives, holes, patterns, mirrors and combined
     bodies, then a fillet, a chamfer or a shell. Half of them stand on round
     numbers, so that faces are flush and walls are tangent. Neither kernel
     crashed. Of 13,148 steps that change the body, 23 that failed before are
     built and none is lost. Of 1,148 fillets, chamfers and shells, 52 that failed
     are built and 10 are lost, all of the class below. Where the two differ in
     volume by more than 0.4%, the new one is the nearer to the exact value
     each time there is one to tell by. The parts that came out wrong on the
     way are pinned in `tests/document/test_RandomParts.cpp`;
   - the samples: each opens in both, whichever saved it. The bracket and the
     pin are as they were. The plate is exact now (58262.306563, 15 faces);
     its facets enclose what they did in 201 faces for 206;
   - `tests/interop/old_parts` and the interop suite: 62 of 62;
   - every test. What was expected otherwise is recorded where it moved.

   Refused. The feature fails with its reason:
   - *A fillet or a chamfer of an edge that runs into a round wall at a
     slant,* as where a post stands through a block's front edge, off its
     axis. The reason is "a fillet cannot end yet where more than three faces
     meet, as where an edge runs into a round wall at a slant". The wall is one
     face now and has a corner where it meets the edge, so its facets have
     one there too, and four of them meet. Before, the edge ended inside one
     flat of the post. Fillets are cut from facets until stage 6, whose
     blends end on the wall itself
     (`RegressionSet.AnEdgeThatRunsIntoARoundWallAtASlantIsNotRoundedYet`).

   Built, but shown and measured from its facets, with a note:
   - *A face with a cusp:* two of its edges leave a corner along one another,
     as where a cut only just touches a rim (8 of the 2,000 parts). The read
     point's mesher cannot fill it. Carried to stage 6 with cusp meshing, whose
     Task 12 fills it: none of the 2,000 has the note now.

   Lost on the way, and mended before it landed:
   - *A wall of no thickness.* A bore that touches the inside of the rod it is
     in, along a line, is sound exactly; the facets either side of the line
     crossed when a later cut left the rod's ends cut at other places than
     the bore's. Each edge that touches a face it is not on has a corner
     there now, and what leaves such a line is cut alike along it
     (`RegressionSet.AWallOfNoThicknessIsCutIntoFacets`).
   - *A body in pieces, combined.* "Less the second" takes the part's second
     body, and took a piece of the first for it, in the order the Boolean gave
     them: the exact one gives them in another. A body is now one body to
     Combine Bodies however many pieces a cut leaves of it, for as long as the
     part is exact (`ExactBuild.ABodyInPiecesIsStillOneToCombine`). Before,
     the pieces it took were lost with nothing said, so an old part that
     combined such a body is another part now: it has all of the body.
6. **Exact blends.** Constant radius fillets between any two supported faces
   (rolling ball: cylinders and tori for analytic pairs, NURBS within
   tolerance otherwise), chamfers, vertex blends, variable radius; then shell,
   draft and offset on exact faces. *Seen:* fillets on curved edges and where
   fillets meet. The stage is bounded by a catalogue of blend cases written at
   its start (plane/plane, plane/cylinder, cylinder/cylinder, convex and
   concave, tangent chains, three- and four-edge vertex blends, a fillet
   meeting a fillet), each with a test; what is outside it is a later stage.
   *(Builder check; my call.)*

   *Landed:* `model::exact::fillet` and `model::exact::chamfer`
   (`modeling/ExactBlend.h`) round and bevel any edges of an exact solid, and
   `model::exact::shell` and `model::exact::draft` (`modeling/ExactReface.h`)
   hollow one and lean its sides. All four give exact bodies, or refuse with
   the reason and the names of the faces and edges. The build carries a part
   through them, so that only a loft or a sweep still puts one in facets. The
   rulings named in this entry are stage 6's
   (`docs/superpowers/notes/2026-12-28-exact-kernel-stage6-rulings.md`).

   How a blend goes: a ball is rolled along the edges chosen and those that go
   on smoothly from them; what it leaves is a cylinder, a cone, a torus or a
   ball where that is what it is, and a B-spline fitted to a twentieth of the
   tolerance where it is not; and one tool body for each group of edges that
   meet is joined or cut by stage 5's Boolean. How a shell or a draft goes:
   every face is put on its new surface, moved in by the wall or leaned about
   the neutral plane, and its edges and corners are looked for anew where the
   new neighbours meet. A shell then cuts the part so made out of the old one.

   What reads a part had nothing to change but STEP, which writes the course of
   each edge on its faces now, and the mesher, which meshes faces that come to
   a cusp. Formats 34 and 35 say that a file's names are the exact blends', and
   the exact shells' and drafts'.

   *Seen:* a rounded box, crossing rods, a slot and a bore through a fillet
   (`docs/superpowers/notes/images/exact-kernel-stage6.jpg`).

   *Checked:* 81 blends, 41 shells and 52 drafts against formulas and
   OpenCASCADE; 15,864 random blends, 7,600 random shells and 9,000 random
   drafts, each held to what one is by definition, by a checker that shares
   nothing with the kernel's own search; shells of 28,000 random prisms, each
   against its outline moved in, in the plane; fuzzers for blends in CI; and 4,000
   random parts of 39,000 features with all of them. Files of 5,200 random
   parts from the versions before were opened again: no reference is on another
   face or edge than it was.

   Refused, each with its reason:
   - three or more fillets of unequal radii at a corner, or whose faces no one
     ball touches; both kinds of edge at a corner but for an L's; a radius that
     changes at such a corner;
   - a ball too large for its place. It says one that fits, not always the
     largest;
   - edges that miss being smooth by 1e-6 to 1e-3 radians;
   - a wall that leaves a face, an edge or a corner no place inside, or whose
     hollow would fall into two at a point or an edge: two in nine of the
     random shells that would leave a hollow. A hollow with no face opened. A
     wall that would be thinner than asked, as at a lip lower than the wall
     beside an open face; an opening too narrow for the walls round it;
   - of shells, a few more by their shape: a cone, half a ball or a bowl held as
     a B-spline, opened where it is cut off; a slot opened at a rod's end; two
     sides that meet opened together under a rounded rim; a fillet opened by
     itself;
   - a draft that leaves a face, an edge or a corner no place, that has a side
     go over smoothly into a face that is neither a side nor a round, or whose
     fillets cannot be laid again along the leaning sides: three in ten of the
     random drafts;
   - a draft or a fillet that has two pieces of one body run into one another.

   *Time,* in Release on the machine the budgets were set for: a box's edge
   1.5 ms (4), a slot's rim 5.1 ms (12), a box all round 11 ms rounded and
   21 ms bevelled (25), two rods that cross 41 to 71 ms (80), one edge in a part
   of 500 faces 43 ms (45); a shelled box rebuilt 1.8 ms (8), the shelled
   bracket 17 ms (40), and the bracket 8.7 ms (8.4: Ruling 13).

   Carried to stage 7, beside what it had:
   - *Balls take two to seven times the triangles they need,* as the mesher
     holds the middle of each side in (u, v) to the triangle.
   - *Checking and measuring only the faces an operation changed:* doing it for
     all of them is an eighth of a small part's rebuild. And a blend on a part
     of 2,000 faces takes 2.8 s, where one of 600 takes 0.3 s.
   - *A fillet whose radius changes* has no dialog.
   - *Some 1 % of refusals say nothing of the part,* only what the
     intersection library could not finish.
   - *A pin a thirtieth narrower than the ring's hole it ends in* is refused at
     16 facets to the turn. It builds at 32, and needs no facets at all once
     the bridge is gone.
7. **Freeform and clean-up.** Loft and sweep make NURBS surfaces exactly
   (skinning, sweeping along curves); the faceted bridge, the BSP CSG and the
   ideal labels are deleted.

   *Landed:* `model::exact::loft` and `model::exact::sweep`
   (`modeling/ExactLoft.h`, `modeling/ExactSweep.h`) put a loft and a sweep
   together directly, each edge made once for the two faces beside it, and the
   build has no facets left in it: every part is its exact bodies, from the
   first feature to the last.
   The rulings named here are stage 7's
   (`docs/superpowers/notes/2026-12-30-exact-kernel-stage7-rulings.md`).

   How a loft goes: the corners of its sections are matched, the sparser
   section divided where the other has a corner, and each side is a plane, a
   cylinder or a cone where that is what it is, and otherwise a B-spline that
   has both sections in it exactly. Through three sections or more it is smooth,
   or straight from each to the next where that is asked for. How a sweep goes:
   along lines and arcs each side is a plane, a cylinder, a cone or a ring;
   along a spline the way of the profile's points is fitted, to a twentieth of
   the tolerance, and the section is exact everywhere. A sharp corner is mitred.
   Profiles may have holes, ellipses and splines, and a path may close.

   What reads a part reads its true faces: drawings, sections and their
   dimensions, picks, mates, projected edges, sketches on faces, interference,
   and every export. An import with a face that cannot be read exactly is flat
   faces throughout, each of them an exact plane, and no kernel of its own is
   needed for it. A count of segments says only how finely a feature is drawn,
   where that is finer than the rest.

   The faceted kernel is deleted: the BSP Boolean, the faceted extrusion,
   revolve, loft, sweep, fillet, chamfer, shell and draft, the bridge that cut
   an exact part into facets, `BoundaryMesh`, the ideal labels and their mass
   properties. The last part of the stage takes 45,500 lines out, tests
   included, and puts 10,400 in. What stays of it cuts such an import into its
   flat faces (Ruling 39).

   *Seen:* a bent pipe with its flanges, a hollow vase through five circles, a
   duct from a square to a circle and a handle along a spline
   (`docs/superpowers/notes/images/exact-kernel-stage7.jpg`).

   *Checked:* a catalogue of lofts and sweeps, and 300 random ones, against
   formulas and OpenCASCADE; 7,500 random lofts and 2,569 random sweeps by
   themselves, and some 9,000 steps of cuts, blends and shells after them;
   21,000 views of random parts against lines of sight, and 4,210 against fine
   meshes; and 2,669 random parts of format 35 with a loft or a sweep, built by
   this kernel and by the one that wrote them.

   Refused, each with its reason:
   - a turn of the path tighter than the profile reaches to its inside, a path
     with a gap or a fork, and a spline with a corner in it;
   - a loft or a sweep that runs into itself, and sections that touch;
   - a loft of a spline beside an arc of more than a quarter turn that would
     have a crease between its sections;
   - some fillets, shells and drafts of twisted lofts, and of tubes whose two
     sides touch at a mitre (Ruling 13).

   *Time,* in Release, and beside it what the build before took on the same
   machine: the bracket sample rebuilds in 3.6 ms (6.2), the plate sample in
   2.2 ms (9.0), a plate with 400 holes in its sketch in 29 ms (610), and with a
   corner cut off it in 68 ms (2,070). One edge rounded on a part of 2,000 faces
   takes 0.12 s, where it took 2.8 s.

   Beside their budgets: a loft up to 9 ms (15), a sweep along lines and arcs up
   to 8 ms (10), or 14 ms where an edge of a corner has to be fitted (40), one
   along a spline up to 21 ms (40), a twisted loft's rim rounded 0.16 s (0.5), and
   the loft hollowed 0.09 s (0.4), three views of a plate with 584 lines in them
   33 ms (75), a cut in 4,000 flat faces 0.2 s (0.25). Two primitives take 0.5 to
   8 ms, and one pair 13 ms, a ring with a sector of a ball: still over the 12 it
   was given in stage 5, and well within the 50 ms of this specification. A hole
   in a part of 500 faces takes 29 ms (30; 200 here).

   *What is left,* and no stage is to come for it:
   - a twist or a change of size along a path, and sections with holes. Each is
     a feature of its own. Three were on this list and are there now: a fillet
     whose radius changes, since 2026-12-30, a loft along guide curves, since
     2026-12-31, and a loft to a point, since 2027-01-01 (below);
   - refusals that a user would not expect: fillets of unequal radii at a
     corner, hollows that fall into two, drafts that leave a face no place.
     Each names the face or the edge, and is where the kernel grows next.

### Lofts along guide curves (added 2026-12-31)

`model::exact::loft` takes guides (`modeling/ExactLoft.h`): chains of lines,
arcs, polylines and splines on sketch planes, each of which the sides hold from
the first section to the last. `modeling/src/exactswept/` has the parts of it.

- **Reading** (`Path`, `Guides`). A guide is read as a sweep's path is, and has
  to touch every section's outline within the tolerance, smoothly, in order. It
  may be drawn either way and go on past the ends. It may turn a corner exactly
  at a section, where the loft is straight between more than two.
- **Matching** (`Sections`). The places where one guide touches the sections go
  together, before anything else is matched. The sides are divided there where
  that is needed, and only there.
- **Going along** (`Pace`). Between two sections there is a plane for every
  distance along the guides, all in all, and not for every height: a guide that
  sets out along its section, as an arc at the foot of a dome does, is gone along
  evenly. Newton's method finds the plane and where each guide goes through it.
- **Moving** (`Steered`). On that plane the outline is as it would be without
  guides, and moved by the affine map that takes it nearest to all of them: one
  guide shifts it, two turn and size it, three or more stretch it. What they are
  still off by is shared out along the outline, from each guide to the next.
  Guides so near to one another that they would swing what is far from them count
  for less in the map; nothing moves by more than about twice what its guides do.
- **Fitting** (`Through`, `Steered`). The sections' own curves stay as they are
  along the outline, so every section is exact. From section to section the
  control points are fitted by fifth-degree pieces, finer until each is within a
  share of the tolerance. The ends' tangents are put in as they are, or a shell
  and a view would find a crease at a rim. Knots of two guides that are nearly at
  one place are taken for one.
- Guides that run where the loft goes anyway change nothing: a cone stays a cone.

The offsets of shells learnt from it. A side can bend otherwise at once, with no
crease, and then its offset has a kink in how fast it goes along, which the fit
took for smooth and never came near to. It now looks at each such place.

*Checked:* 15 kinds against closed forms, at a thousandth, one and a hundred
thousand times the size, with every fillet, bevel, shell, draft, view, section
and sheet that the catalogue of lofts and sweeps goes through; 2,400 random ones,
of which 21 are refused, each with a reason; cuts, blends and shells one after
another on 80 random ones against point oracles; and 75 read by OpenCASCADE, with
the same volume, area and topology, and the drawn curves on them. One takes 0.2
to 3 ms, and along four winding splines 12 ms (budgets 15 and 60).

*Refused:* a guide that misses a section, has a corner between them, closes, or
turns back; guides that meet, or go round in another order; and guides that turn
the outline to nothing between two sections. The hollow of one along wild splines
is refused where it would kink.

### Lofts to a point (added 2027-01-01)

`model::exact::loft` takes `LoftEnds`: a point before the first section, one past
the last, or both, each told from the section next to it, and sharp or rounded.
One section is enough then.

- **A point is a section drawn to nothing** (`Sections`): every place of the
  outline next to it, and every corner, is there at once. So what goes with what
  needs no more rules, and a smooth loft goes on to a sharp point as through any
  section. A side that comes to one is closed up there, a pole of its surface, or
  an apex where it is a cone; the corner is one and there is no cap.
- **A rounded one is a dome** (`Dome`), one rational patch over each side of the
  section: a quarter of an ellipse from every place of it, so at each height the
  outline itself, made smaller about the axis. Over a circle as wide as the dome
  is high that is a sphere, and is one. A straight loft's leaves along the axis.
- **A smooth loft's dome goes on from it.** The body is what it would be without
  the rounded point. Each place of the dome sets out the way the loft comes there,
  so that there is no crease, and turns to the tip in the plane parallel to the
  section: by a conic where that is in the plane of the two, and by a cubic where
  not.
- **Guides** go through the point, all of them, and tell how the loft comes to it.
  One that goes over it from side to side is two.
- **Names.** What is there without the points keeps its names, so that a point can
  be put on a part already built on. The sides to one are `/level:start` or
  `/level:end`.

*What it asked of the rest of the kernel.* Faces that meet at a tip at no angle
are hard to tell from ones that cross there. Two sides of a dome are told by the
walls that stand under them instead (`DomeWall`), which come as near to one another
by the tip as anywhere else. A B-spline's normal at a pole is the limit there, where
it was that of a place close by. An offset goes up to a pole and is flat at it, a
corner where every face looks one way moves along that way, and the subdivision of
two surfaces is not led by the rounding noise of a side that is no more than a
point. With those a dome can be hollowed, its wall as thick at the tip.

*Checked:* 30 kinds against closed forms, at a thousandth, one and a hundred
thousand times the size, and through the fillets, bevels, shells, drafts, views,
hidden lines and sections that the rest of the catalogue goes through; 150 random
ones in the tests and 300 beside them; cuts, blends and shells one after another
on 160 random ones against point oracles; and 130 read by OpenCASCADE, with the
same volume, area and topology, the points on them. Hollowed domes are held to an
integral of their own. One takes 0.1 to 2 ms (budget 20).

*Refused:* a point in the plane of its section; one that the loft runs into itself
on the way to, as a hollow deeper than what it is in; and a guide that misses it.
Shell refuses a curved side that comes to a sharp point, what is within its wall
ending in no point, but in an edge that crosses itself; and a dome over an outline
that turns inwards, whose arms are as thin as you like by the tip. Draft refuses a
side that goes over smoothly into a dome, and a curved one to a sharp point.

### The exact kernel, against its goals

The seven stages took from 2026-11-24 to 2026-12-30.

1. **Faces are exact.** Met. A cylinder is three faces, and so is every part's
   and every import's that can be read; of one that cannot, each flat face is.
2. **Exact intersections.** Met: closed forms for the pairs of planes,
   cylinders, cones, balls and rings that have one, and one general search for
   the rest, those that touch and those that overlap among them. What it cannot
   finish it says. Its list of cases it refuses is stage 4's, less what the
   stages since have made of it.
3. **Exact Booleans.** Met, and the BSP is gone.
4. **Exact blends.** Met for a constant radius between any two faces, with the
   corners where they meet, and for bevels. A radius that changes along an edge
   was made by the library alone when the stages ended, and is asked for in the
   Fillet form since. At a corner of three or more, unequal radii are refused.
5. **Every existing feature keeps working.** Met. What was built before and is
   refused now is listed where each operation was switched over, and says why.
6. **Exact numbers.** Met: every catalogue is held to 1e-9 of its closed forms
   in CI. An edge that is fitted is followed on demand. An import is as exact as
   its file, and the report says how exact that is.
7. **Exact exchange.** Met, for STEP. OpenCASCADE reads what is written, in CI,
   and finds the volume, the area and the topology that are measured here.
8. **One kernel at the end.** Met.

### Testing

- **Oracles, not snapshots.** Results are checked against what is known:
  closed-form volumes and areas, points lying on both surfaces of an
  intersection within tolerance, Euler characteristic, and the faceted
  kernel's answer converging to the exact one as facets grow.
- **OpenCASCADE as an independent check** in CI, extending the STEP interop
  job: the same Booleans and fillets compared by volume, area and topology.
  It is a test tool, never shipped.
- **Property tests and fuzzing** for the intersection library and Booleans
  (random placements of primitives, near-tangent and coincident cases), with
  every failure kept in a corpus, as the file readers' are.
- **Adversarial models** (`test_AdversarialModels`) and the existing modelling
  suites, re-baselined where facet counts or volumes from below were asserted.

### Performance budgets

Measured in Release on CI's Linux runner, recorded in the PR that sets them:

- a Boolean of two exact primitives under 50 ms;
- a hole through a plate in a 500-face part under 200 ms;
- rebuild of the bracket sample no slower than on master at 32 facets per
  turn, and faster than master at 1e-4 relative accuracy.

## Left to the builder

- The order of PRs within a stage, and their size.
- The data structures inside the intersection library and Booleans
  (spatial indices, marching step control, classification method).
- How each analytic pair's closed form is derived, and when marching takes
  over.
- How meshing of trimmed faces is done (as long as it is watertight across
  shared edges, which the renderer and interference check rely on).
- The exact numbers of the tolerance model, within the bounds above.

## Risks

- **Tangent and near-tangent intersections** are where exact kernels fail.
  Mitigation: tested first and hardest in stage 4, with a fuzzing corpus.
- **Tolerance stacking** across chained operations. Mitigation: per-entity
  tolerances that grow visibly, and the validator run after every operation in
  tests.
- **Naming instability** when faces stop being facets. Mitigation: the
  migration maps through logical names and reports what it cannot carry.
- **Scope.** Seven stages are years of work. Mitigation: each stage stands on
  its own and ships; the plan is revisited at the end of each.
