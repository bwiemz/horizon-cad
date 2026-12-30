# Exact Kernel, Stage 7 (One Kernel) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Status:** approved by the owner on 2026-12-28, with the four choices at the end ("Decisions this plan makes"). A ticked box is done.

**Goal:** Lofts and sweeps work on true faces, everything that reads a part reads its true faces, and the faceted kernel is deleted. A bent pipe is a cylinder, a ring and a cylinder. A drawing's circle is a circle, on the sheet and in its DXF file. This is the last stage of the exact kernel.

**Architecture:**
- **A loft or a sweep is put together directly, each edge made once for the two faces beside it,** as the tools of stage 6 are (`exactblend/Body`). A face is a plane, a cylinder, a cone or a ring where that is what it is, and a B-spline otherwise. No Boolean is needed to build one, except where a path starts at a slant or has a sharp corner on a curve.
- **Every part has exact faces, always.** Lofts and sweeps were the last features to make facets. What is left is an import with a face that cannot be read exactly: its flat facets become exact planes. So there is one kind of part, and one way to work on it.
- **Then the readers move over one at a time,** while the faceted copy still exists: drawings first, being the largest, then picks, mates, sketches on faces, interference and the rest.
- **Then the faceted copy has no reader, and it goes,** with the BSP Boolean, the faceted fillet, chamfer, shell and draft, the bridge that cut exact parts into facets, and the ideal labels: about 14,000 lines.

**Tech Stack:** C++20, CMake (preset `linux-system-qt` locally), GoogleTest, libFuzzer (CI), OpenCASCADE through `cadquery-ocp` (CI's interop job only).

**Spec:** `docs/superpowers/specs/2026-11-24-exact-kernel-design.md`. This plan covers stage 7 ("Freeform and clean-up") and what earlier stages carried to it ("What is carried here", below). Earlier rulings are in `docs/superpowers/notes/`.

## Where things stand

Measured for this plan at `a1425dd` (the end of stage 6), Release, on this machine.

**The exact kernel already works on lofts and sweeps.** These were put together by hand from exact pieces, and then cut, rounded and hollowed with what stage 6 left:

| Body | Its volume, off the formula | Made in | A hole across | All sharp edges rounded | Shelled (a loft's top open, a sweep's ends) |
|---|---|---|---|---|---|
| loft, square to a smaller square | 3e-16 | 0.1 ms | 1.0 ms | 12 ms | 1.6 ms |
| the same, turned 17° | 2e-16 | 0.5 ms | 3.9 ms | 0.62 s | **refused** |
| the same, turned 69° | 0 | 0.6 ms | 7.0 ms | 0.85 s | **refused** |
| loft through three squares, straight between them | 2e-16 | 1.1 ms | 9.2 ms | **refused** | **refused** |
| loft through three squares, smooth | no formula | 1.5 ms | 5.5 ms | 0.90 s | **refused** |
| loft, circle to ellipse | 2e-16 | 0.5 ms | 6.5 ms | 0.22 s | 0.20 s |
| loft, circle to a circle set off its axis | 7e-16 | 0.5 ms | 7.2 ms | **refused** | 0.15 s |
| sweep of a circle: line, 90° arc, line | 2e-16 | 27 ms | 3.7 ms | 2.5 ms | 2.7 ms |
| sweep of a square, the same path | 4e-16 | 5.7 ms | 1.0 ms | 22 ms | 3.4 ms |
| sweep of a slot, the same path | 2e-16 | 29 ms | 1.4 ms | 14 ms | 6.4 ms |

The sweeps' times are those of three pieces and the two Booleans that joined them. Task 5 makes them in one go.

What is refused is refused through faults that Task 7 mends. An imported part with such faces can hit them today:
- **A shell of a twisted loft fails at any wall, even 0.01,** and says "the wall is too thick for this part". That is not so. The new edge between two inner sides is found, with both its corners on it to 1e-9, and then thrown away, because a point that was to guide the search lies past the new corner, where the face has ended (`Reface.cpp`, `cross`). With such points left out, in a trial, eight twisted shells and the one of three straight squares are all made, in 0.1 to 0.32 s. The smooth loft's then fails on something else.
- **A rounded rim on a face held as a B-spline that closes on itself** can fail at the face's own seam.
- **One rounded edge at the end of a twisted face** fails, though rounding its whole rim works: the curve where the blend meets that face cannot be followed to its end.
- **A straight loft whose sides fold in at the middle section** has corners where an edge that sticks out meets one that does not, or where an edge runs on past the chosen one's end. Blends refuse both there as "not supported yet".

**A sweep along a spline needs a fitted surface, and a good one is cheap.** A circle of 2 along a cubic with two bends, 40 high; the tolerance there is 4e-6 and a twentieth of it 2e-7. Only the paths of the profile's control points are fitted, so the section is exact everywhere:

| Spans | Off the true surface | Volume off | A hole across | Both rims rounded | Shelled |
|---|---|---|---|---|---|
| 8 | 3e-4 | 3e-5 | 9 ms | 0.24 s | 0.83 s |
| 32 | 1.2e-6 | 1e-7 | 11 ms | 0.37 s | 0.38 s |
| **64** | **8e-8** | **6e-9** | 19 ms | 0.30 s | 0.61 s |
| 128 | 5e-9 | 2e-10 | 20 ms | 0.37 s | 1.15 s |

**An import in flat facets can go through the exact Boolean.** A ball as a mesh of flat triangles, each made an exact plane, and a block cut from it. Both kernels give the same volume:

| Facets | Exact | The BSP | A round hole, exact |
|---|---|---|---|
| 224 | 12 ms | 6 ms | 26 ms |
| 960 | 42 ms | 25 ms | 61 ms |
| 3,968 | 132 ms | 94 ms | 208 ms |

So the old kernel is not needed for them, at one and a half to two times its time. Of the 64 bodies of old parts in the test corpus, one has no exact form.

**A sheet is drawn from thousands of short lines.** A plate with 40 holes has 46 faces. Cut fine enough for a sheet it is 1,566 facets, and one view of it is 3,128 straight pieces, in its DXF file too. Its exact edges are 12 lines and 80 circles:

| Plate with 40 holes | At 1:1 | At 10:1 |
|---|---|---|
| Cutting it into facets | 26 ms | 99 ms |
| A front, a top and an isometric view | 41, 53 and 65 ms | 194, 294 and 378 ms |
| Pieces in the isometric view | 3,212 | 10,492 |

**The faceted copy is a third of a rebuild.** That plate rebuilds in 47 ms, of which 16 ms makes the copy. Drilled into a block instead, the 40 holes take 10 ms, and the copy afterwards 20 ms.

**Today's lofts and sweeps,** as the application builds them:

| Case | Today |
|---|---|
| anything round | short by what the facets leave out: 0.6 % for a circle |
| a path with a spline in it | **wrong, and nothing said:** the spline is skipped, and the sweep goes straight across |
| a path with a gap | **wrong, and nothing said:** the gap is bridged, and the next line's start left out |
| a path whose lines were not drawn in order, or a first line drawn toward the start | refused, for a reason that is not the real one ("the path doubles back on itself") |
| a path that is only a spline | refused: "the path has no length" |
| a closed path, as a frame's | refused: "the path crosses itself" |
| a profile with a hole (a tube), or of two outlines | refused, by both features |
| a loft from a circle to a square | refused: the sections must have as many corners |
| a loft through three or more sections | straight from each to the next, with a crease at each |

**Old files need nothing of the old kernel.** Every feature is switched to today's names when an old file opens, and its saved references are read by rules (`FormerNames`), not by building the part the old way. The two oldest naming schemes are left for tests alone.

## The catalogue

This stage is bounded by a list of cases, each with a test. What is not in it is refused with its reason.

**Lofts**

| # | Case | A side's surface | Task |
|---|---|---|---|
| L1 | sections with as many corners, straight | plane, or a B-spline ruled between the two edges | 2 |
| L2 | two circles on one axis; two equal profiles | cone or cylinder; as an extrusion's | 2 |
| L3 | circles and arcs that are not: off the axis, tilted, onto lines | ruled B-spline, exact | 2 |
| L4 | sections with different numbers of corners: a circle to a square | as L3, the sparser one divided | 2 |
| L5 | three or more sections, straight between them | as above, one face for each stretch | 2 |
| L6 | three or more sections, smooth through all of them | one B-spline from end to end | 3 |

**Sweeps**

| # | Case | A side's surface | Task |
|---|---|---|---|
| S1 | along a line | as an extrusion's | 5 |
| S2 | lines that meet at a corner | the same, mitred | 5 |
| S3 | arcs that run on smoothly | as a revolve's: ring, cylinder, cone or plane | 5 |
| S4 | an arc or a spline that meets its neighbour at an angle | outside the corner each goes on straight to the mitre's plane; inside it each place stops where its two ways cross | 5 |
| S5 | a profile that is not square to the path | the same, cut at the profile's own plane | 5 |
| S6 | a profile with holes, or of several outlines | the same | 5 |
| S7 | a closed path: a frame, a gasket | the same, with no ends | 5 |
| S8 | along a spline | fitted; a plane where it is flat | 6 |

**What must work on them**

| # | Case | Task |
|---|---|---|
| W1 | holes, cuts and joins; patterns and mirrors | 2, 3, 5, 6 |
| W2 | fillets and chamfers of their rims and side edges | 7 |
| W3 | shells with one or both ends open | 7 |
| W4 | drafts of their flat sides | 7 |

**Refused in this stage,** each with its reason:
- a turn tighter than the profile reaches to its inside, on an arc or a spline;
- a body that runs into itself, as a path that crosses itself or a loft twisted too far;
- a path that branches, or has a gap wider than a sketch's own tolerance;
- a profile whose plane the path starts along;
- loft sections with holes or of several outlines, two sections in one plane, and a loft that ends where it began;
- guide curves, a twist or a change of size along a path, a loft to a point, and a loft that leaves its ends at a chosen angle. None exists today.

## Global Constraints

Stage 5's all hold (its plan, "Global Constraints"): C++20 in-house with no new geometry library, every CI gate green, no fallback, one rule for "the same place", deterministic, bounded and cancellable work, no global mutable state, and no failure left untracked. For this stage:

- **Never silently wrong.** A path or a section that cannot be read in full is refused by name. Nothing is skipped or bridged.
- **A fitted surface stays within a twentieth of the tolerance** of what it stands for.
- **A reader moves over whole.** Once it reads exact faces it never asks for the facets again, and it has a test on a part whose two forms differ.
- **Nothing is deleted before its last reader has moved,** and a deleted test is named in the PR with the test that covers what it checked. A test of behaviour moves to the exact operation. A test of the old code's insides goes with it. None is skipped, disabled or loosened.
- **A fault found in an earlier stage's code is mended there,** with a test of its own.

## Conventions

- **Files.** `ExactLoft.{h,cpp}`, `ExactSweep.{h,cpp}` and `SweepPath.{h,cpp}` in the modeling module. The features' old headers `Loft.h` and `Sweep.h` go in part 3.
- **Names.** Ends stay `cap_bottom` and `cap_top`. An edge is `edge:<a>|<b>`.
  - A loft's side is `lofted:<element of the first section>`, and `/level:<k>` after it where the loft is straight through three sections or more.
  - A sweep's side is `swept:<profile element>/along:<path element>`. Sides of several stretches that lie on one surface are one face, with the first one's name, found by the others' too.
  - An outline in a drawing is `<face>/outline:<k>`. It is counted by the way it faces in the view, starting from a slanted direction, so that level and upright outlines never sit on the border between two numbers.
- **Smooth lofts.** One set of heights for the whole loft, spaced by how far apart the sections are, and a cubic through all of them (a parabola through three). So every side meets its neighbour along one curve.
- **"Exact" in a test** means within 1e-9 of the closed form where the faces are typed or ruled, and within what `measureExact` estimates where they are fitted.

## What is carried here, and where it goes

| Carried item | Task |
|---|---|
| Edges projected into a sketch come as polylines (stage 5) | 12 |
| Drawings: chords for arcs, the 400-chord cap, a detail drawn from its view's copy, B-spline faces cut by their largest curvature (stage 3) | 9, 10 |
| Dimensions on a face's outline lost after a change of scale or of the part; old sheets' dimensions between facets (stage 3) | 11 |
| A sheet's copy cut again at any change of scale, on the window's thread (stage 3) | 11 |
| Picks, mates, sketches on a face, the AI's face lists and highlights read the faceted copy (stage 3) | 12 |
| `segments` and `chordTolerance` as a feature's display fineness (the spec's Migration) | 14 |
| The older naming schemes' builders; master's naming pass (stage 3) | 15 |
| The facet grid that differs between platforms; the bridge's leftovers (stages 2 and 3) | 15 |
| One naming routine instead of five; one welder instead of four; the long files (stage 3) | 15 |
| Balls take two to seven times the triangles they need; equal-sided triangles on cylinders (stages 5 and 6) | 16 |
| Checking and measuring only the faces an operation changed; a blend on 2,000 faces takes 2.8 s (stages 5 and 6) | 16 |
| About 1 % of refusals say nothing of the part (stage 6) | 7, 16 |
| A pin narrower than the ring's hole it ends in, refused at 16 facets (stage 6) | gone with the facets: 15 |
| A changing-radius fillet has no dialog; a body pinched by one operation and cut by another; translating an import's report | not here: small changes of their own after the stage |

## Review Focus

1. **Sections matched wrongly.** A loft whose corners are joined to the wrong ones is a valid solid of the wrong shape. Sections drawn the other way round, started elsewhere, mirrored, with different corners. *(Task 2)*
2. **Bodies that run into themselves.** Neither the topology nor the volume tells. Sweeps that turn tightly or cross their own way, lofts twisted half round. *(Tasks 2, 5 and 6)*
3. **Hidden lines.** A line shown that is hidden, or missing where it is not, on a sheet that someone makes a part from. *(Tasks 9 and 10)*
4. **Saved references.** Sheets and mates on lofts, sweeps and outlines find the same place or are reported, never moved. *(Tasks 8, 11 and 12)*
5. **What goes with the old kernel.** Something that quietly depended on it: a check it made, a reason it gave, a file it could read. *(Tasks 13 to 15)*

## Pull requests

- **Part 1, Tasks 1–8: lofts and sweeps,** as a library and then the switch.
- **Part 2, Tasks 9–13: the readers.** From Task 11 on each task can ship by itself.
- **Part 3, Tasks 14–17: the deletion,** the speed that it frees, and the record.
- The owner merges. Each part has second readers over every task before it is called ready. In stages 5 and 6 they found wrong parts that the stage's own tests had passed.

---

## Part 1: lofts and sweeps

### Task 1: The catalogue as tests

**Files:** create `tests/modeling/ExactSweptCases.h` (each case: the sections or the path, the closed form or how it is got) and `tests/modeling/test_ExactLoft.cpp`, `test_ExactSweep.cpp`; create `tools/interop/occt_swept.py`; modify `tests/interop/boolean_cases_main.cpp`.

**Produces:** the two headers, with every case refused as "not supported yet" until its task:

```cpp
// ExactLoft.h
enum class Between { Straight, Smooth };
/// Null with why in @p reason. Neither throws.
std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections, Between between,
                                  const std::string& feature, std::string* reason);
// ExactSweep.h
std::unique_ptr<topo::Solid> sweep(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                                   const draft::SketchPlane& plane, const SweepPath& path,
                                   const std::string& feature, std::string* reason);
```

- [x] Write the cases. The closed forms:
  - *Straight lofts* between parallel sections: `h/6 (A₀ + 4 Aₘ + A₁)`, exact for any ruled side, twisted or not.
  - *Sweeps:* the profile's area times the way its centre goes. That is the path's length, less, for a centre that lies x to the inside of a turn by θ, xθ at an arc and 2x tan(θ/2) at a mitre.
  - *Smooth lofts:* a quadrature of the sections, worked out in the test with nothing of the kernel's; and each section must come out on the surface.
- [x] Record what today's features make of each beside it, for Task 8's list.
  - *Of the 98, as `a1425dd` builds them:* 31 are refused, 17 are exact, 11 are within a thousandth and 25 within 1.3 %, short by what the facets leave out. Fourteen are farther off. Nine of those are lofts that are smooth now, or go round a bend, by 1.2 to 18 %, or a bar cut at a slant just before one. Five have a spline in the path that was left out, by 4 to 73 %, with nothing said.
- [x] OpenCASCADE makes the same in CI: `BRepOffsetAPI_ThruSections` (ruled) for the straight lofts and `BRepOffsetAPI_MakePipeShell` for the sweeps. Its smooth loft is another surface through the same sections, so for those only the sections are compared.
  - *`tools/interop/occt_swept.py`* holds the catalogue, 150 random lofts and 150 random sweeps to OpenCASCADE. Of all 398 it reads the volume, the area and the solids that are measured here, finds each valid, and finds each section on it. Two areas it reads a millionth off: by Gauss's rule on the drawing's own formula it is OpenCASCADE's that are.
  - *What it makes itself* is asked only where it is to be the same: a loft with the same curves round each section, straight between them, and a sweep whose profile is square to its path. It divides a sparser section elsewhere, and runs through an arc otherwise than through the line that it goes to. Of the catalogue's, all agree but six with a mitre between a round side and a bent one: it makes nothing of five, and of the sixth a solid that it does not find valid. Of the 141 random ones, 130 agree, 5 have another volume, and 6 are not made or not valid; each of ours has the formula's volume.
- [x] Commit: `test(modeling): the catalogue of lofts and sweeps`.

### Task 2: Straight lofts

**Files:** `ExactLoft.{h,cpp}`; `ExactProfile` (sections as loops of exact curves, as the exact extrusion has them); `SurfaceRecognition` for L2.

- [x] Failing tests: L1 to L5, at sizes of 0.001, 1 and 100,000.
- [x] *Match.* Bring the sections to one way round. Where they have as many corners, start each where its corners lie nearest the last one's. Where they do not, divide the sparser at the places that lie nearest the other's corners, seen from both centres. A circle starts opposite the corner it meets.
- [x] *Build.* One ruled face for each pair of elements: both as B-splines of one degree and one set of knots, lines straight between them. Typed where it is a plane, a cylinder or a cone.
- [x] *Refuse* a loft that runs into itself, by the check the shells use, and name the two sides.
- [x] Holes, cuts, patterns and mirrors of them (W1).
- [x] Commit: `feat(modeling): exact lofts`.

### Task 3: Smooth lofts

- [x] Failing tests: L6 through three, four and ten sections; the sections lie on the result within the resolution; no crease at any of them; sections equal and evenly spaced give the straight loft.
- [x] One set of heights and knots for all sides, and the cubic through all sections on the control points.
- [x] A side that bulges past its sections so far that the body runs into itself is refused, and the text says to make it straight between them.
- [x] Commit: `feat(modeling): lofts that are smooth through their sections`.

### Task 4: Paths

**Files:** `exactswept/Path.{h,cpp}`; `FeatureTree.cpp` (`extractPathPoints` goes, with the switch in Task 8).

- [x] Failing tests: every row of "Today's lofts and sweeps" that is about a path.
- [x] Chain the sketch's lines, arcs, polylines and splines by their ends, in whatever order and direction they were drawn. The path starts at the end nearer the profile, or goes both ways from it where it goes through it (ruling 11).
- [x] Refuse a gap with its width and place, a branch, a second path beside the first, and any entity that is not one of these, by name. A construction line is no path.
- [x] Commit: `feat(modeling): a sweep's path is read whole or refused`.

### Task 5: Sweeps along lines and arcs

- [x] Failing tests: S1 to S7.
- [x] Each stretch's section is the profile as seen along the path. A line's side is an extrusion's face, an arc's a revolve's; a mitre cuts them at the plane that halves the corner. All in one body, each edge made once.
- [x] S4 and S5 in the same body: tails that go on straight outside the corner, and inside it the curve that the two ways of each place cross in (ruling 5).
- [x] Refuse a turn too tight for the profile, with its radius and how far the profile reaches.
- [x] Commit: `feat(modeling): exact sweeps along lines and arcs`.

### Task 6: Sweeps along splines

- [x] Failing tests: S8, open and closed, alone and between lines; a path that is a circle drawn as a spline agrees with S3.
- [x] Fit the ways of the profile's control points, in as many spans as a twentieth of the tolerance needs, so that the section stays exact. A side that stays in one plane is that plane.
- [x] Refuse a bend tighter than the profile reaches, with its place.
- [x] Commit: `feat(modeling): exact sweeps along splines`.

### Task 7: What comes after a loft or a sweep

- [x] Failing tests: W2 to W4, the four faults under "Where things stand" first.
- [x] *Shells:* a guide point past an edge's new corner is no reason to drop the edge; then what stops the smooth loft's. A search that gives up says that, and not that the wall is too thick.
  - *Every part of the catalogue that has an end to open can be hollowed,* with one end open and with two: the wall is as thick as asked wherever it is looked at. Only the two bars side by side are refused, for a shell opens one body at a time.
  - *At random,* with walls of a two-thousandth to a six-hundredth of the part's size: 98 % of the sweeps and 93 % of the lofts, wild ones among them. No wall came out wrong. The rest are refused, each with its reason.
  - *What it took:* an edge that is a crease in some places and smooth in others, or turns from one to the other; a fit that is cut finer only the way, and only where, it is off, which also has far fewer points; the nearest place on a surface that ends there; a corner that comes apart into two that are as good as one; a circle that starts a hair off its seam.
  - *Known limit:* where a sweep starts or ends at a slant to its profile, a small face fills the wedge between the two. A wall so thick that this face would not be there inside is refused.
- [x] *Rims:* a blend that runs over the seam of a closed B-spline face; one that ends on a twisted face; the corners of a loft that folds in.
  - *The rims of all 86 parts of the catalogue that have one* are rounded and bevelled by 0.2, but for one bevel that is too wide for its corner, and says what would fit. From a fortieth of that to three times it, at least 75 of the 86 are; the rest are refused with their reasons.
  - *What it took:* the two flats or rounds of a corner may cross in a curve that leaves the corner hardly at all, or goes on past it. That is followed place by place now (`exactblend/Mitre.{h,cpp}`), and not guessed from the corner's three walls.
  - *Known limits:* an edge that comes to nothing on the way; a corner of several faces that the part goes on past; a radius a hundredth of the default at a corner where four sharp twisted edges meet.
- [x] *Drafts* lean the flat and round sides, and leave a twisted one with its reason. Of the catalogue's 98 parts, 14 have no such side, 64 lean by 0.03, and 20 say why they do not.
- [x] 4,000 random lofts and sweeps, each with a cut, a fillet or a chamfer, and a shell after it; `fuzz_exact_blend` takes them as parts too.
  - *Some 9,000 were made,* each step looked at by the validator, by what the two parts of a cut hold together, and by the oracles of the blends and shells. Two were wrong, and are fixed: a bevel that ended where four faces meet went on 0.017 past its own border, and a shell's volume did not settle where a flat side runs smoothly into a fitted one. In sixteen more it was the oracle that was wrong, and each was measured by hand before that was said.
  - *Blends:* three quarters are made, as large as fits; the others say why not. *Shells:* two in five, with walls of a thousandth to a sixteenth of the part's size. One in six of the refused ones has no end left to open, after a cut across it. The rest are mostly too thick for a part so drawn, cut and rounded; that this is no excuse was seen by asking for thinner ones.
  - *A wall of a thousandth of the size,* open at both ends, for 228 random parts: 97 % are made as drawn, 93 % after a cut, and 81 % after a fillet or a chamfer too (at first it was 51 of 76). None came out wrong, looked at in and just past the walls. What was in the way was no thickness: a span of no length, where a fit's box ended a hair from one of its knots; inner sides that ended before their own new corners; walls that touch at their ends; a corner that came apart, taken for sides that cross; and two rounds that touch where they meet a side, whose crossing a hair decides.
  - *Known limits of those:* a bevel along an edge that turns more tightly than the wall is thick; one whose corner lies so far past its end that it cannot be followed there; and a side that leaves its end's plane flat somewhere along the edge between them.
  - *Volumes* of shelled lofts took up to twenty seconds, as every place of a border took all the knots across a fit by itself. Those are taken once for each strip now, and a face that is good enough is not taken again: two seconds.
- [x] Budgets, each a test: a loft or a sweep of up to 20 faces 5 ms; one along a spline 30 ms; a shelled pipe 10 ms (3.9); the twisted loft's rim rounded 0.5 s (0.20), and its shell 0.4 s (0.12).
- [x] Commit: `fix(modeling): blends, shells and drafts on lofted and swept faces`.

### Task 8: The switch, saved files, and part 1's gate

**Files:** `FeatureTree.cpp`, `PartCommands.cpp`, `CadAdvancedTools.cpp`, `NativeFormat.cpp`, `Migration.cpp`, `FormerNames.cpp`, `NameAge.h`.

- [x] Failing tests: a part with a loft and a sweep is exact through every feature; an old file with each opens as it was, or says what changed.
- [x] The loft's dialog and the AI's tool offer "Smooth" and "Straight between sections", smooth by default. The help says what each does. Both show it for three sections or more alone: through two there is one way.
- [x] Format 36. A loft from an older file is straight. A saved reference to a facet (`lofted:…/facet:…`, `swept:…/facet:…`) goes to the face it was cut from; one between two facets of one face is reported. A path that used to be bridged or skipped is reported, with its feature.
- [x] The regression set: every part of the corpus and 1,600 random old ones built before and after, each difference explained.
  - *2,669 random parts of format 35,* 887 of them drawn in fine facets, each with a loft or a sweep, or both, and features after it, built by `a1425dd` and by this build. 2,578 are built exactly. 91 have a feature that is refused, each with its reason: 73 drafts of twisted or leaning lofts, or of bends that run smoothly from a flat side; 9 shells "too thick"; and 9 fillets, most with "no edge is chosen", for their one edge was a chord, or is smooth now.
  - *Volumes,* of the fine ones step by step: 1,802 within a ten-thousandth of what they were, 397 within a thousandth, 152 within three, and 310 within a hundredth, which are round sweeps of 32 chords. The other 34 are sweeps in coarser chords, drafts that lean by a side's true face now, and one where the old build's join of a sweep took material away (2,224.6 to 2,181.7) and the exact one adds the 44.4 that it should.
  - *Names:* no reference was found on another face or edge than before. Where the place was elsewhere, it was a twisted side, which passes elsewhere than its facets did; a rod of 8 to 12 sides, round now; or a sweep's end after an arc, which was up to a step of the arc off square to its path, and is square now.
- [x] Second readers over Tasks 1 to 7. The full ctest, the fuzzers, OpenCASCADE.
  - *Second readers:* what they found is in rulings 12 and 13. 800 random plain parts, blended, hollowed and drafted, came out no worse than the build before in any of 2,900 results, and up to 34 more were made.
  - *Tests:* 5,034. Four need a display, and run in CI.
  - *OpenCASCADE:* 591 blends, 312 Booleans, 341 shells, 252 drafts, and 398 lofts and sweeps. None differs that is not known.
  - *1,900 new random lofts and sweeps,* each cut, rounded or bevelled, and hollowed: two had a face whose volume was not worked out (ruling 14). Nothing else was wrong.
  - *A macOS build* was refused a wall that the others make. It had drawn another part from the same number: which of a call's arguments is worked out first is the compiler's to say, and three sizes were drawn in one call. They are drawn one after another now, and Clang and GCC make the same 67 parts of 67.
  - *The sanitizers in CI* found that Eigen's general solver binds a reference to a block with nothing in it from 256 unknowns on, which no fit had had before. A fit's equations are 0 but for six numbers each, so they are solved by an elimination of their own (`exactblend/Through.cpp`), in half the time and as exactly: 800 parts are as they were to 1e-11.
  - *CI's time.* Part 1 doubled the time of the jobs that run the whole suite unoptimised, and one runner is up to 1.7 times slower than another: Windows was stopped at its three hours with nothing failed. The Ubuntu Debug job builds with `-O1` now (a sample of the kernel's tests took 124 s instead of 678 s, its asserts on) and the Windows one expands inline functions, with all of its run-time checks. The four jobs have five hours.
  - *The fuzzers,* with the sanitizers: three rounds of blends, shells and drafts by four fuzzers each, 1,578 Booleans, 2,630 intersections, 338,000 files and 981,000 faces to mesh. No crash, and nothing wrong.
- [x] Commit: `feat(document): exact lofts and sweeps`.

---

## Part 2: everything that reads a part

### Task 9: A part's edges in a view

**Files:** new: `Outline.{h,cpp}`, `OutlineSpline.cpp` and `OutlineFit.{h,cpp}` in `geometry/surfaces`, `exactview/Flat.{h,cpp}` and `exactview/Curves.{h,cpp}` in `modeling`. `DrawingProjection` takes them up in Task 10.

- [x] Failing tests: each kind of edge and of outline against its formula; a view of the plate has 12 lines, 80 circles and their outlines, and not 3,128 pieces.
- [x] A projected edge is one curve: a line, an arc, an ellipse's arc or a B-spline. All of them project exactly.
- [x] *Outlines,* where a round face turns away: closed forms for cylinders, cones, balls and rings, and a traced curve for B-splines, fitted like any other.
- [x] What is beside each curve, which Task 10 asks for, is checked by a line of sight just beside it: 120 random parts, and every sweep and loft of the catalogue from three sides.
- [x] Commit: `feat(modeling): exact edges and outlines in a view`.

### Task 10: Hidden lines and sections

**Files:** new: `exactview/Hidden.{h,cpp}`, `exactview/Close.{h,cpp}` and `ExactDrawing.{h,cpp}` in `modeling`. The old projection goes in Task 11, with its last reader.

- [x] Failing tests: parts whose hidden stretches are known by formula; 500 random parts against a fine picture of the same view.
- [x] An edge changes from seen to hidden only where it passes behind an outline or another edge, or goes through a face. Divide it there, and test each stretch once with a line of sight to the exact faces.
- [x] A section is the part cut by an exact Boolean at the plane, its outline the new face's loops, its hatching clipped to them.
- [x] Budgets: the plate's three views in 75 ms at any scale. With the cut, they took 185 ms at 1:1 and 965 ms at 10:1. They take 30 ms now, and a section of it 13 to 20 ms.
- [x] Commit: `feat(modeling): exact hidden lines and sections`.

### Task 11: Sheets

**Files:** `DrawingView`, `DrawingWorkbench.cpp`, `DrawingExport.cpp`, `DrawingDocumentIO.cpp`, `AssemblySheet.cpp`, the PDF and SVG writers.

- [x] Failing tests: a DXF of the plate has 40 circles in its top view; a radius dimension reads the circle; a dimension on a cylinder's outline follows a change of scale and of radius.
- [x] Views keep curves. DXF writes `LINE`, `ARC`, `CIRCLE`, `ELLIPSE` and `SPLINE`; PDF and SVG draw them as curves. Nothing is cut for a sheet's scale any more, so a change of scale does no work.
- [x] Old sheets: a dimension on a numbered line of a face (`<face>/line:<n>/of:<m>…`, `<face>/seam:<n>`) goes to the outline that lies where the number says. Where none does, it is reported, as today.
- [x] A sheet of an assembly draws its components' exact parts.
- [x] Commit: `feat(fileio): sheets drawn from the exact part`.

### Task 12: Picks, mates, sketches on faces

**Files:** `ModelPicks.cpp`, `ViewportWidget.cpp`, `MateGeometry.cpp`, `FacePlane.cpp`, `EdgeProjection.cpp`, `Measure.cpp`, `PartCommands.cpp`, `ScriptContext.cpp`, the AI's query and model tools.

- [x] Failing tests, for each: a round face, a fitted one and one with a hole.
- [x] A pick, a highlight, a mate and a list of faces read the exact part. A cylinder is one face to all of them, with its true axis and radius.
- [x] An edge projected into a sketch is an arc, an ellipse or a spline, and not a polyline. Sketches that hold polylines from before keep them until they are projected again.
- [x] Commit: `feat(ui): picks, mates and sketches read the exact part`.

### Task 13: Flat bodies, the other readers, and part 2's gate

- [x] Failing tests: a STEP file with one face that cannot be read exactly; interference, mass, a pattern and an export of it.
- [x] Such an import becomes a body of exact flat faces, one for each facet, with today's names so that references hold. A facet whose corners are not in one plane is divided into triangles. The report says which face it was, and why.
- [x] Interference, mass properties, the simulation's mesher and assembly exports read the exact part only.
- [x] Budgets: a cut in 4,000 flat faces 250 ms. It took 345: each straight edge on a plane was read as 16 chords, by the Boolean and by the validator after it, where a few are all of it. It takes 230, and a side taken off the same body 170.
- [x] A search for anything that still asks for facets finds the build alone.
- [x] Second readers over Tasks 9 to 13 (rulings 34 to 36).
- [x] Commit: `feat(fileio): every import has exact faces`.

---

## Part 3: one kernel

### Task 14: The build without facets

- [x] Failing tests: a rebuild makes no facets; the plate's rebuild is a third shorter.
- [x] `BuiltPart` holds exact bodies and nothing else. `Document` has one solid and one mesh. A feature makes its exact body, and `executeWithExact`, `ExactBuild` and the notes on why a part is not exact go.
- [x] `segments` and `chordTolerance` set how finely a feature's faces are drawn, and nothing else. They stay in files and in the dialogs, under a name that says so.
- [x] Commit: `refactor(document): a part is its exact bodies`.

### Task 15: The deletion

- [x] List every test that names the old code (19 files for the Boolean, 9 for the fillet, 16 for the bridge, and so on), and give each its place: moved to the exact operation, covered by a named test, or a test of the old code's insides.
- [x] Delete `BooleanOp`'s BSP, `MeshCsg`, `FragmentMerge`, `SolidSewer`, `FilletOp`, `ChamferOp`, `Shell`, `OffsetShell`, `Draft`, `Loft`, `Sweep`, `RingStack`, `Faceting`, `FacetExact`, `RegionFacets`, `IdealMassProperties`, and `BoundaryMesh` and `GeometryValidator` if nothing reads them then.
- [x] Delete the faceted builders in `Extrude`, `Revolve`, `PrimitiveFactory` and sheet metal, the two older naming schemes, and a face's and an edge's old carriers and ideal labels.
- [x] One naming routine, one welder. The exact extrusion and revolve in files of their own.
- [x] Commit in steps, each building and passing: `refactor(modeling): the faceted kernel goes`.

### Task 16: Speed

- [x] Check and measure only the faces an operation changed, and those they touch. The full check still runs in tests after every operation, and when a file is read.
- [x] A blend on 2,000 faces in 0.6 s (2.8 s before): 0.12 s.
- [x] The mesher asks how far a triangle's sides are from the surface, and not from the middle in (u, v): balls and rings in at most one and a half times the triangles they need. A ball takes 1.3 to 1.4 times as many, and a ring 1.4 to 1.5.
- [x] The refusals that say nothing of the part name its face or edge.
- [x] Commit: `perf(modeling): check and mesh only what an operation changed`.

### Task 17: The stage gate

- [ ] Measure the spec's budgets and this plan's again. Each overshoot is a ruling.
- [ ] Second readers over part 3, one of them on nothing but old files.
- [ ] The record: the spec's *Landed* note for the stage and for the exact kernel as a whole against its eight goals, the rulings, README's rows, the CHANGELOG.
- [ ] The full ctest, the fuzzers, OpenCASCADE and clang-format-15.
- [ ] Commit: `docs(kernel): stage 7's landed note, and the exact kernel's`.

---

## Decisions this plan makes (for the owner to check)

The first four change what a user sees, or what an old file means. The owner agreed to all four on 2026-12-28. The rest are the builder's, listed so they can be overruled.

1. **A new loft through three or more sections is smooth, and an old one stays as it was.** The dialog offers "Straight between sections" too.
   - *Why:* a loft through several sections is drawn to get a flowing shape, and today's has a crease at each. A loft of two sections is the same either way.
   - *The other way:* keep straight as the default, with smooth as the choice.
2. **A sweep follows its whole path, or is refused.** Splines are followed, lines may be drawn in any order, and a gap is refused with its place.
   - *Why:* today a spline is skipped and a gap is bridged with nothing said, and the part is wrong.
   - *Cost:* an old part with such a path changes shape or fails when it opens. The file says which feature it is.
3. **An import with a face that cannot be read exactly becomes flat faces throughout,** and the old kernel is deleted.
   - *Why:* it leaves one kernel, and every operation works on such a part. Its round faces are flat facets today as well.
   - *Cost:* cutting such a part takes one and a half to two times as long. One body in 64 of the old parts here is one.
   - *The other way:* keep the old kernel, 14,000 lines, for these alone.
4. **Drawings are made from the true edges, and format 36 marks new parts.** A circle in a view is one circle, on screen and in DXF, PDF and SVG.
   - *Cost:* a dimension on an old sheet that hung on a line between two facets goes to the outline at that place, or is reported as lost. A part saved in format 36 cannot be opened by an older Horizon.
5. **A loft may join sections with different numbers of corners,** as a circle and a square. Old parts that lofted a circle to a polygon of 32 sides need it, and it is what most ducts are.
6. **Lofts and sweeps are built directly,** not joined from pieces by Booleans, which takes 6 to 29 ms where a body put together by hand takes about one.
7. **A sweep takes profiles with holes, and closed paths.** Both come nearly free, and both are refused today.
8. **Only the ways of the profile's points are fitted** along a spline, so its section is exact everywhere.
9. **The readers move before anything is deleted,** one at a time, so that each step can be tested against the old one.
10. **Three pull requests,** each read by second readers before it is called ready.
11. **Left out:** guide curves, twist and change of size along a path, lofts to a point or with chosen end angles, loft sections with holes, and a dialog for fillets whose radius changes.

## Rulings while building

1. **What a corner goes with** (Task 2). Dividing the sparser section at the places nearest the other's corners joined a rectangle's corner to one end of the arc that rounds the other's, or twisted the loft by a corner where arcs counted eightfold. Now only corners count, seen along the loft; and a corner that several of the other's are all nearest to goes with their middle, so a rectangle's corner goes with the middle of the arc. A second reader found two places where how a section was drawn still decided it. The seam of a circle that follows another was taken for a corner, and twisted a loft from there to a square (1,784 for 1,891). And of two ways that bring the corners as near to one another, as for a square over one turned by an eighth, it was the first by where the sketch began. A seam is laid last now, and divides nothing. Of two such ways it is the one that turns counter-clockwise, seen from where the loft goes.
2. **An arc in a smooth loft** (Task 3). An arc of more than a quarter turn is several parabolas end to end. Through sections whose arcs do not turn alike these have a crease up the middle of the side, though each section is right. Such a side takes each arc in one piece, of degree 5.
3. **Whether a body runs into itself** (Tasks 2 and 3). The shells' check looked for a crossing of every two faces that are near one another, which took most of a second for a loft's. It now first looks for a plane between them, or between their parts, and only what has none is intersected. A B-spline side is checked against itself too: it may fold over without meeting any other face. Of 2,000 random lofts, each that was made has the volume of an independent formula, and each that was refused crosses itself: 156 out of 163 where a mesh of it shows that, and the rest within a hundredth of an edge that two sides share, where they change places. A second reader found sides that were refused though they were clear, all long and narrow or within three degrees of folding, and lofts through eight or twelve sections that took 3 and 10 s. Two sides that share an edge, and a narrow side by itself, are cut up along their length only now, before they are cut both ways: 23 and 70 ms, and no such side is refused in 7,500 random lofts. Sections that touch at one place were made, as nothing looked at a side of no height there. They are refused, by name.
4. **Budgets.** A loft of up to 20 faces takes 0.2 to 4 ms through three sections. Through more, each a span of every side, it takes up to 10 ms: 15 ms is allowed. A sweep along lines and arcs takes 0.1 to 8 ms, and one with a fitted edge at a corner 1 to 12 ms: 10 and 40 ms are allowed. Along a spline it takes 3 to 16 ms, within the 30 ms there were for it, but for a ring with a hollow all round, which takes 31: 40 ms are allowed.
5. **Corners at a curve** (Task 5). They were to be made longer, cut at the mitre's plane and joined by a Boolean. That leaves a step inside the corner, which runs out to nothing where the profile meets the path: one in ten random sweeps was refused for it, and three of 1,200 came out wrong. A stiff wire carried round the corner leaves no such step: each place stops where its way before the corner crosses its way after it. The two sides meet there in one edge, fitted where it is no line, and nothing is cut.
6. **Corners that are nearly smooth** (Task 5). At an angle too small for a curve to bend away from its tangent before it reaches the mitre, each surface goes on as it is up to that plane. No edge has to bridge a gap. Checked over 2,184 corners and slanted ends of a ten-millionth to a fifth of a radian, at each of three sizes.
7. **What is swept along a spline** (Task 6). Each place of the profile keeps its distance to the left of the path and its height, so only the path and the way to its left are fitted: in pieces of degree 5 that agree with both, and their first two derivatives, at each end. The section is exact everywhere. A spline with a corner or a stop in it, where three of its points are one, is refused: there is no one way to its left there. At its ends that is how it is drawn to a point, and it starts there evenly.
8. **Whether a sweep runs into itself** (Task 6). At each height the profile only comes to one strip of the path's plane, between what is farthest to its left and to its right. No turn is tighter than that reaches, so the strip nowhere folds over, and it covers no place twice where its border does not cross itself: a few curves are looked at, and not every two faces. Only where the border does cross are the faces met with one another, as for a loft: a profile with flanges at different heights may still pass over itself. Of 2,569 random sweeps that were made, 1,415 of them with splines, the check of every two faces found nothing in any. The border is cut into parts that each go one way, and every two of these that are near are compared: a second reader's coil of 100 points took 54 s and was refused, and takes 0.13 s.
9. **Names of what facets were called** (Task 8). A loft's facet was numbered by its chord and its stretch, and a sweep's by its stretch alone or, on a flat side that ran on in one plane, not at all. Those numbers say which stretch: `/facet:1` of a line's side is `/level:1`, and `/along:` the path's curve for a sweep. A chord or a seam (`/chord:`, `/seam:`) is lost, and said to be: it is not an edge any more, and its number says nothing of where it was. A list, as a fillet's, that named a whole side or edge takes every stretch of it.
10. **A path that was read otherwise** (Task 8). What the old build left out of a path, or went straight across, is worked out again from the sketch when a file of format 35 or older opens, and listed with the feature's name. It is said even where the sweep is refused now. A second reader found more that was read otherwise: a closed path, one drawn towards its profile, one through it, and one that starts some way off it with an arc (ruling 12).
11. **A path through its profile** (Tasks 4 and 8). It was followed from the profile to one end, and what was on the other side left out with nothing said, though the plan promised the whole path or a refusal. It is swept both ways now, all of it. The profile is at the place where the path meets its plane that is nearest to the profile's middle. A second reader found that otherwise: with the profile at a corner of the path, or a hair more than a millionth from its end, rounding said which leg it was on, or the path was joined at a far crossing.
12. **What a facet's name is read as** (Task 8), after a second reader:
    - *A sweep's facets were numbered by the chords its path was cut into.* How the path was followed is kept with the sweep when an old file opens. Counted again from the sketch, each later change of its fineness or its path moved what was on a face to another.
    - *A whole side was its first facet* to a mate, a hole or a sketch. Where a side is several faces now it is the first of them, or lost where that one is gone.
    - *A mate, a sketch or an extrusion up to a face needs a flat one.* One that was on a flat of a round side is lost, and said to be.
    - *One facet of a side that has other flats now,* as of a circle that a loft takes to a square, is lost. It was taken for all of them, so a shell that opened one opened every one.
13. **Blends, shells and drafts** (Task 7), after a second reader who held them to the build before on plain parts too. Four things that build made were refused, or took a corner to the wrong place:
    - *A bevel that is rounded at one end* could not be hollowed. The edge where it runs smoothly into the round ends sooner on the inside, and was looked for all the way to where the old one ended. What is there of it is kept now, if its corners are within that.
    - *A round or a bevel along a rim* whose next wall bends away smoothly. Between the two blends there is a face that narrows to nothing, and it was judged by its width. It is judged by the largest circle in it now, and where it is too thin the deeper blend goes on down the edge. Rims that go round radii of 5 to 3,000 are made at each of 31 sizes, which the build before was not able to do either.
    - *A draft of a part with a groove that just touches its top:* where two faces touch at a corner, both are near a place that is beside it, by the square of how far. The corner was accepted there, 5e-5 off.
    - *A shell in which a face shrinks to nothing:* an edge whose two ends had come together was taken for one that goes all the way round.
    - *Across a smooth joint* two rounds may touch a face that they do not reach. A plane and a large cylinder are asked for that now, as a B-spline was.
    - *Known limits:* two inner tubes that touch where they are mitred. A rod out of a spline at an angle, 5 across, is hollowed with walls up to 1.7 and from 2.5, and between those is refused, for a branch there cannot be followed. And a tube with a bore, drafted across it, says "no seam can be laid on it".
14. **The volume of a face a millionth of its part across,** which the gate's random parts found. Where a rounded edge is all but flat, its rounding is so thin that the points of its surface, true to a unit in their last place, leave its area uncertain in the tenth digit. Each line across it was cut finer and finer for the twelfth, until the face had spent all it may, and the part had no volume. A line is now taken as far as that rounding allows. What is left is said in the estimate, as it was: 4,700 other volumes are as they were to 4e-15, and take 40% less time.

    *The check of the blends,* too, was wrong of one kind of face, and not the kernel: where a bevel goes over to the next wall at a corner at which both of its walls change, it was held against one new wall, and not both.
15. **What counts as an outline** (Task 9). A face may be seen edge on along a stretch, and beyond that look away: nothing changes there for the viewer, so it has no outline there. Only a line with the face in view on one side is one. An outline that runs along an edge is that edge, and one along the line that cuts a round face open is one, though a B-spline has it at both its ends. A span no wider than a hair, as where the box round a face ends just past a knot, has no say in where a surface turns: it had added false outlines to rods along splines and to those cut at a slant.
16. **Lines over one another** (Task 10). A drawing puts one line where several lie: the nearest that is seen, and the others are marked, not left out, so that a dimension on one of them still finds it. Along a round part's axis all of its rims and cuts lie on one circle, and many of these are fitted curves that run along it to a fraction of the tolerance. Whether such a pair crosses or runs together cannot be told from the curves alone, and one section in thirty of parts on a grid was refused for it. Where the two are that close, every place is now taken where they come within a few tolerances of each other. A place too many costs a line of sight and changes nothing. In 5,342 views of such parts none is refused.
17. **What a section cuts** (Task 10). It cuts a body where that goes on both before the plane and behind it. A face that lies in the plane is not cut, though the Boolean may join it to what is: a step in the part level with the cut keeps its own outline and is not hatched. Hidden lines are left out of a section, as drawings do. Where the Boolean refuses a cut, the section says so and has no lines. That happened in one of 607 sections through the faces, axes and corners of parts on a grid.
18. **What the pictures showed** (Task 10). 4,210 random parts were held against meshes of the same view, up to 400 times finer where the two did not agree. A line of sight taken where an edge starts just as its own face turns away had called it hidden, and another sheet of the same face had been taken for the edge's own. Both are kept as tests. What disagreed after that was the picture: something lies in front by less than a mesh can tell, or touches the line, which an exact line of sight confirms.
19. **What a sheet keeps of an outline** (Task 11). An outline is no edge of the part, so its size comes from the view. Each line of a straight one says how far apart the ends of all of it are in space, whatever of it is hidden, cropped by a detail or seen aslant. A round one is a circle of the view. Dimensions state that size, and an edge's own length, where they stated the length drawn on the sheet. An outline is numbered by its place among all that its surface has, not among those that are left in the face: a second reader cut off the side of a cylinder that a length and a datum were on, and both moved to the other side, 25 for 40, with nothing said.
20. **Old numbered lines** (Task 11). `<face>/line:<n>/of:<m>/at:<step>` says how finely the part was cut, so the part is cut so once more to see where that line lay, and the outline of the same face that runs along it, to within 2 % of the face's size, takes the dimension. A line with another count, or a face that turns elsewhere now, gives nothing, and the dimension is reported. The names in the tests are what the code before this drew.
21. **Views once made are kept** (Task 11). A sheet keeps the lines of its views by their camera, so a change of scale or a dimension added makes none again. A section is cut again after a change of scale, since its hatch is spaced on the paper: 20 ms for the plate.
22. **Bodies in facets** (Task 11). Until Task 13 a part with an import in facets has no exact form. Its sheet is drawn from its facets as flat faces, which shows the same edges as before, but no centre lines, since a flat face has no axis. The rim of a hole in one is a round of chords, and a tolerance frame or a datum stands on it as on a circle: a second reader found them inside the hole, on one chord.
23. **Profiles of ellipses and splines** (Task 12). An edge projected into a sketch is to be an ellipse or a spline, and neither could be used in a profile, where the polyline that it was could. So extrusions, revolves, sweeps and lofts take them first. A spline sweeps one face from corner to corner. In a smooth loft, one beside an arc of more than a quarter turn takes the arc's weights along its length, and stays as it is drawn. Where weights of its own would leave a crease between the sections, the loft is refused, as it is straight between them.
24. **Whether loops cross is told by the curves** (Task 12). It was told by a polygon along each, 32 chords to an arc. A hole over the edge of its plate by a thousandth of its size was cut into a face whose loops cross, with nothing said, and a ring thinner than that was refused as crossing itself. Both are found now by the curves themselves, with the search the exact validator has for a face's loops. A loop's size no longer says which loop it is in, but how many others are round it.
25. **What a projected edge is drawn as** (Task 12). A line, a circle or an arc as before, and else an ellipse, a part of one or a spline. An edge that a Boolean left in several pieces is one part of the ellipse they are on, or one spline that turns where they do. A build draws a projected edge again each time, and a sketch from before is made of its polyline's sides, so an entity that is a polyline stays one and any other becomes the curve. Files need no mark for that. A constraint can hold on to a projected curve's middle and its ends, as it could to a polyline's corners.
26. **A highlight is what is drawn** (Task 12). Since stage 1 the highlight of a round face was made of its facets, because the commands worked on those. They work on the face now, so it is the face's own triangles, and the stencil and the second set of triangles go.
27. **The way an axis points** (Task 12). The axis of a round face was worked out from its facets and pointed either way along itself, as they fell. It points as the surface's own does now. An angle mate of an older assembly measures the same angle from the other side where that turned it round, so it is changed to that when the file opens, and the parts stay where they were.
28. **Two rims between the same two faces** (Task 12). A hole through a pipe leaves two edges of one name. They are listed as two edges of two faces and take a fillet together, and projecting them is refused as before, since they are not one curve.
29. **What comes in as flat faces** (Task 13). A body with one face that cannot be read exactly is flat faces throughout, cut at 32 steps a turn as before stage 2 and with the names it had then. A face whose corners are not in one plane is divided into triangles. An exact body's edges may lie a thousandth of its size off their surfaces; one in flat faces may have them a hundredth off, or the bodies with the largest gaps would be left out, which are most of those this is for. A round face that cannot be cut where it is, or a face that crosses itself, still leaves its body out of an import, with both reasons. A part saved with a round face that cannot be cut has had it flat between its edges ever since, and keeps that shape, as flat faces with a note. The size is that of the body's edges, not of its corners, of which a cylinder has two.
30. **A flat face knows its round one** (Task 13). A mate, a dimension or a hole's callout on a facet read the axis and the radius of the round face it stood for, so the flat faces say so too, and what an operation makes of them does. A sketch is not started on one, and a drawing leaves out the lines between two that stand for one face. Measures and exports are of the flat faces as they are, and Mass Properties and the status bar say so.
31. **Interference by exact faces alone** (Task 13). A part in facets is checked as its flat faces. A flat across a hole stands a little inside it, so an exact pin of the hole's size is now said to clash with an import in flat faces, by the slivers between them. It was so before wherever the two were not cut at the same places.
32. **Old parts with such a body** (Task 13). Up to format 35 such an import left the whole part in facets. The part is exact now, so its blends, shells and drafts are read as those of any part that was in facets then: the names they hold are changed to today's, and the file's report says what is round now.
33. **A facet that is a face** (Task 13). A name `<face>/facet:<k>` meant a piece of a round face wherever it was met. Now it may be a face of the body itself. The numbering of facets after a cut and the check of a part against its facets look for a face of the whole name first. Both had refused every part with such a body, and left it in facets with nothing but a note.
34. **What second readers found of flat bodies** (Task 13).
    - Saved in a part and opened again, one could come back exact, since its edges had been moved onto its faces by then, and every name that the part had for its flat faces was lost. The file says `"exact": false` of it now, and it is made flat again, with the same faces.
    - The hundredth of its size was held for round faces alone. A box with a corner 12 above its place came in as a body nobody drew. It is held for a flat face's edges and for the ends of every edge too.
    - A tank's wall, 4 thick at a radius of 1000, is thinner than a flat stands off the round at 32 steps a turn. Its two sides went through each other where their steps did not match, which nothing looked for between a body and its cavity. Such a body is cut at 64 steps, or 128, and left out if it still crosses.
    - A body whose file has one of its shells inside out is put right, as an exact one is.
    - Making one can take seconds, so it can be stopped, and what the window made is not made again by a rebuild beside it.
    - A line between two flats is an edge of the body, so a fillet that an older part has on one stays.
35. **What second readers found of picks and profiles** (Task 12).
    - An angle mate is changed for the way an axis points (Ruling 27) by a mark of its own, "ownAxes". The part format alone does not say it, since the same format was written both ways while this was built.
    - The size of a part, as a script or the assistant is told it, and the middle of a face in the lists were taken from a B-spline's control points, which are outside it. They are of the surface itself now.
    - A fitted edge ends within a tolerance of its corner, and a sketch's curves had to meet within a millionth, so from a size of about 20 on the outline of a cut face, projected into a sketch on it, was refused for a gap. A projected edge is drawn from corner to corner, and any profile's ends may be as far apart as a model of its size tells apart, a ten-millionth of it.
    - A profile that touches its axis at two places sweeps an outside and a void that meet at points. They were one shell, which is no valid solid, so the next cut was refused. Each is a shell of its own.
    - A spline is divided where it turns back, so a loop in it is found however small it is.
36. **What second readers found of views and sections** (Tasks 9 and 10).
    - Whether a face turns from the viewer beside a curve was asked at one place, 4 tolerances off. A spline whose side is flat for a stretch had no outline there. It is asked farther off, up to a ten-thousandth of the size, until the face leans one way.
    - Outlines of one face can cross one another, as those of a stretched ring do, and past the crossing each may be a border or not. They are cut there. Nearly 200 of 360 such views had lost a part of their border.
    - What is in front of a face by no more than the tolerance is one with it, which was held of the height. Of a wall that is all but edge on that is far too much room, and it hid what is behind it or not by chance. The height counts by how much the steeper of the two leans.
    - Where two curves run together for a part of the way, `intersect` refuses them. Such a pair is followed by `closeStretches`, which stops now where two lie side by side a little farther apart than it was asked for: it halved them without end.
    - A cut leg narrower than the spacing had no hatch line. Each part of a cut has one at least.
    - A stretch was judged by one line of sight beside it. Near a corner, or where a border all but touches the curve, that place tells another thing than the rest. Two are asked, both faces beside the curve count, and where the places differ sixteen more are asked and the curve is divided between them. What cannot be told from beside is looked at straight, off the seams.
    - **In the library:** `intersect` lost the crossings of a part of a thin ellipse with a spline or another ellipse, and said nothing: up to half of them where it is no thicker than some tolerances, as a circle is when seen all but edge on. The nearest place was sought on the whole ellipse, whose other side is as near, and was then outside the part. `EllipseCurve::closestBetween` seeks it on the part, for `intersect` and for the Boolean's `nearestOn`.
    - A view of a shaft from its end took 20 s with 16 holes across it, since every rim lies on one circle there. Curves that are one all along are found out first: 1.7 s.
    - Held against lines of sight at 21,000 views of random parts, some of them a hair off a standard one, and at the blends, shells and sweeps of the catalogues, no line is wrong.
37. **A count only draws** (Task 14). `segments`, `arcSegments`, `bendSegments` and `chordTolerance` say how finely a feature's faces are drawn, where that is finer than the display draws everything; a coarser one is as none. Up to format 35 a part was cut by them and drawn with the display's fineness all the same, so an old part looks as it did. A file's own counts stay as they are, for the facets that an older name numbers are counted by them. A face that cannot be drawn as finely as is asked is drawn at the nearest that can, and nothing is said. A hollow's walls are drawn as the faces they stand inside.
38. **An old sheet's numbered line** (Task 14). `<face>/line:<n>/of:<m>` and `<face>/seam:<n>` were a line between two facets of a round face, drawn for its outline. It is read as that face's outline in the same view, without cutting the part again. A length is kept only where it is sure to be the same: the face is a cylinder or a cone with nothing cut out of it, so that every line along it is as long, and it would be cut into as many facets as the name says. Of any other the dimension is lost and said. The number tells the side as nearly as it can; a datum, a tolerance and a callout are the face's on either. Of 4,464 lengths on 92 sheets of random parts none says another value than it did, but for two whose part has changed; 1,131 are kept, and of a face with something cut out of it none is.
39. **What is kept of the old kernel** (Task 15). `exact::flatForm` cuts an import that cannot be read exactly into flat faces, so `facetCurved`, `SolidSewer`, `VertexFans` and `GeometryValidator` stay, for that alone, with the names `<face>/facet:<k>`. Such a face keeps `analyticSurface` and `analyticCurve`, by which a mate knows the axis (Ruling 30). An import read exactly keeps the carriers its file gave beside its exact form.
40. **What an operation vouches for** (Task 16). A solid notes the resolution it was last found sound to, and forgets it when it is opened to be changed. A Boolean of solids so noted checks the faces it cut or joined, and those they touch, and what it left as it was only against those; of any other it checks everything. A build with assertions checks the whole of it as well each time, and so does a test over random pairs with faults put in. The rough measure that tells which way each shell faces still goes over every face: it is a tenth of the time, and a figure kept from before could be out of date.
41. **What a mesh is held to** (Task 16). A triangle was held to the surface at the (u, v) middles of its sides, though it may lie on it and only slide along it there. Now it is held by how far it is from the surface: at its middle and those of its sides, by what lies under them. Each row of a ball or a ring has steps of its own, or all have the least one where that takes fewer points. A thin ring at a coarse tolerance, which failed at the cap after 8 s, takes 7,080 triangles and 17 ms. Where the angle decides, a ball's rim keeps its 36 chords a turn, for its outline is what is seen of it. The meshes are as near to the surface as was asked, and no nearer than they need be: a drawn volume may be off by more than it was, within that.
42. **What a refusal says** (Task 16). Of 1,296 random blends, shells and drafts 400 are refused. Ten said only that what it would be is not sound, and by what: they say which face that is of. The rest name an edge or a face, but where it is the whole part: every face is open, or the wall is too thick for it.
43. **What second readers found of part 3** (Task 17). One read nothing but old files, one the drawing of faces, and one the rest.
    - *Old files:* a count coarser than the display's drew an old part coarser than it was, and a dimension on a numbered line could come to say another length. Rulings 37 and 38 say how each is read now. A facet's name on a round face, where a flat one is needed, as for a mate, a hole or a sketch, is said to be of a side that is curved now. A mate on one was solved for some place on it, with nothing said.
    - *A thin cut across a round side* was not drawn. Where the chords of its two edges cross, both were halved on and on. The one that strays from its curve towards the other's is halved now. Cuts from 0.002 to 0.05 wide across a rod of 20 are drawn at every tolerance from 0.4 to 0.03.
    - *An edge that stands off its face* by more than the tolerance it is drawn at, as in a poor import: the mesh was cut finer and finer to reach it, until it failed after 14 s. A face is held to the tolerance and to how far its own edges stand off it. The same part takes 2 ms.
    - *A hole as thin as a pin in a ring as thin as the tolerance* may still have no mesh at that tolerance: nine of 2,263 random ones. A face without one is tried at a quarter of the tolerance, where each of the nine has one, and at a sixteenth.
    - *Exports:* a part with a face that could not be drawn was written to STL, 3MF and GLB with a hole there, from the mesh on the screen. It is refused, with the face.
    - *A flipped sheet-metal flange* had its outline the other way round, so the halves of a cut edge had changed places, and with them what was on each.
    - *A join of several bodies at once* that failed on a later one left the earlier ones joined. It leaves the part as it was.
    - *With no body yet,* a draft, a shell, a fillet, a chamfer, a pattern, a mirror and Combine Bodies say that. Most named a face or an edge that is not there.
    - *Left as they are:* a component is still set beside the others by the box of its drawn mesh, for one that is loaded light has nothing else, so a finer count may set it down elsewhere by less than the drawing's tolerance. A few triangles beside a ring's throat, no higher than a quarter of what a chord may sag, turn by more than the angle asked for, or face the other way.
