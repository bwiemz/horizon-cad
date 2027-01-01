# Changelog

All notable changes to Horizon CAD are recorded here. The project was built
phase-by-phase against the roadmap in
[docs/superpowers/specs/2026-04-05-horizon-cad-roadmap-design.md](docs/superpowers/specs/2026-04-05-horizon-cad-roadmap-design.md);
this file summarizes that work by era. Each phase shipped as an honest core
slice — where the roadmap named a heavy third-party dependency, an in-house
implementation was built instead to keep CI lean and the code testable
headless. Those deviations (STEPcode/OCCT, Embree, OpenCAMLib) are documented
in [the era findings note](docs/superpowers/notes/2026-07-03-era2-roadmap-findings.md).

**Versions.** The version is set in one place, `project()` in the top-level
`CMakeLists.txt`, and everything else reads it from there: the About box,
`horizon --version`, the log and the installer. It is **0.1.0**, and no
version has been released yet. The 80-phase roadmap was recorded here under
"1.0.0", but nothing was ever built or shipped as 1.0.0: that section now
carries the version the code had, and the work after it is post-roadmap
work, not "post-1.0".

## Unreleased — Toward a beta

- **Lofts that end at a point.** A spire, a nose cone or a cap with a round end: in
  the Loft form, set **Starts** or **Ends** to a sharp or a rounded point, and say
  how high it is and how far aside. One sketch is enough then. A height below 0
  makes a hollow, like the dimple under a bottle. Any loft can be given a point, or
  have it taken off, in its Edit form, which shows only the sizes that apply. The
  assistant makes such lofts too.
- **A straight loft can turn back into itself.** One that goes up the outside of a
  cup and down its inside is made now; it was refused.
- **Domes can be hollowed.** Shell keeps the wall as thick at the top as anywhere.
- **The Edit form speaks your language throughout.** The names of its choices, such
  as how far a hole goes, were always in English.
- **Lofts along guide curves.** Draw the outline of a bottle or the edge of a hull
  as a sketch, check it under **Along guide curves** in the Loft form, and the
  sides go along it from the first section to the last. One guide moves the
  outline, two also turn it and change its size, and three or more stretch it. A
  sketch may hold several. The loft follows when a guide is redrawn, and says
  which guide is wrong, and where, if one misses a section or turns back. The
  assistant makes such lofts too.
- **More curved parts can be hollowed.** A side whose bend changes all at once, as
  one through curves drawn on end to end does, was often refused by Shell with
  "it could not be followed closely enough".
  A bent tube could also be hollowed with one wall and refused with a wall a hair
  thicker, as if there were no place left in it.
- **Fillets whose radius changes along an edge.** Tick **The radius changes
  along the edges** in the Fillet form. Each chosen edge then has a radius where
  it starts and one where it ends, and the form says where on the part each is.
  **+** adds one on the way. The radii are sizes like any other: edited by a
  double-click, given by variables, and saved with the part. They stay at their
  own ends when something before the fillet is changed. The assistant makes
  such fillets too.
- **Scripts can round edges.** `doc.edges()` lists the edges of the solid, each
  with its name, ends, middle and length, and `doc.add_fillet()` rounds those it
  is given, with one radius, one for each, or radii along them.
- **A number typed over an expression stays.** A count, a sheet's K-factor or a
  place along a fillet's edge that a variable gave went back to the variable's
  value at the next rebuild after it was edited in the Edit form.
- **Parts rebuild several times faster.** Each feature used to make its body
  twice, once exactly and once in flat facets, and the facets are gone. A plate
  with 400 holes in its sketch rebuilds in 0.03 s, where it took 0.6 s, and with a
  corner cut off it in 0.07 s, where that took 2. An operation checks what it
  changed and no more, so a fillet on one edge of a part with 2,000 faces takes
  an eighth of a second, where it took nearly three.
- **Segments and chord tolerance say how finely a feature is drawn**, and the
  dialogs call them so. They change neither the part nor its volume, and none
  makes a feature coarser to look at than the rest of the part. An older part
  keeps the ones it has, and looks as it did.
- **A dimension on the outline of a round face** of an older drawing keeps its
  place where the face has nothing cut out of it. Of any other face the file
  does not say how long the line was, so the sheet says that the dimension is
  to be placed again.
- **Balls and rings are drawn with half the triangles**, as near to their true
  shape as before, and so are the STL, 3MF and GLB files made of them. A thin
  ring at a coarse tolerance could not be drawn at all, and is now.
- **Faces that could not be drawn.** A round face with a cut thinner than the
  tolerance across it, and an import whose edges stand well off its faces, are
  drawn at every tolerance. A part with a face that still cannot be drawn is not
  exported to STL, 3MF or GLB, and the reason names the face. It was written
  with a hole there.
- **A join of several bodies that fails half-way** leaves the part as it was,
  and not some of them joined.
- **A fillet, a pattern, a mirror or a cut of nothing** says that there is no
  body yet.
- **A blend, a shell or a draft that is refused says where.** Some said only
  what was wrong with the part they would have made. Now each names the face or
  the edge, unless it is about the whole part.
- **Parts with more than 16,000 sides** can be measured, and so be cut.
- **Tiny parts that touch, far from the origin,** are no longer said to run into
  one another.
- **A cavity stays in its own body.** In a STEP file with several bodies it
  could be given to another of them.
- **Every import has exact faces.** A STEP body with a face that cannot be read
  exactly comes in with flat faces throughout, and the import's report says
  which face it was and why. It used to be left out. A part saved with such a
  body was in facets altogether; now it is exact like any other, and so is all
  that is done to it after: a cut, a pattern, a drawing or a STEP file. While
  the body is in the part, the status bar says "Imported in flat faces", and
  Mass Properties says that it measures those. A mate still finds the axis of a
  round face that came in flat. A body with thin walls is cut finer, so that the
  flats of one side do not go through the other's. A body is left out only where
  no flat faces would bound it either, where they would enclose nothing, or
  where its faces are more than a hundredth of its size off their edges.
- **Interference on true shapes alone.** An assembly with a part in facets
  checked all that it touched by facets. It is checked by its own flat faces
  now, and every other part by its true ones.
- **Ellipses and splines in profiles.** Extrude, revolve, sweep and loft take
  a profile with ellipses, parts of them, and splines, alone or among lines and
  arcs. Each sweeps one true surface, or one from corner to corner where a
  spline has corners. They used to be refused.
- **A large profile closes over a small gap.** Its ends may be apart by a
  ten-millionth of its size, where a millionth of a millimetre was all. So the
  outline of a face cut at a slant can be projected into a sketch and extruded.
- **A revolve may touch its axis twice.** What it makes was no valid solid, and
  the next cut was refused.
- **Holes close to an edge.** A round hole that ran over the edge of its plate
  by less than a thousandth of its size was cut, into a face that crossed
  itself. It is refused with the place, and a wall as thin as that beside a hole
  is made, where it was refused.
- **A round face is one face, with its axis and its radius.** Picking a face or
  an edge, mates, measuring, scripts and the assistant read the part's true
  shape. They worked on the flats that stood for it. What changes:
  - The lists of a part's faces and edges say what each is, such as "a cylinder
    of radius 5" or "a circle of radius 3 around (8, 9, 5)".
  - An axis made from a round face or a rim that you clicked goes through its
    own middle. It went through the origin.
  - A concentric or tangent mate sits on the true axis and radius. An angle
    from a round part in an older assembly is held as it was.
  - The face under the cursor is highlighted as it is drawn, round edges too.
  - A script's `solid_face_count` counts a cylinder's side as one face.
- **A projected edge is a true curve.** Project Edges draws a rim seen aslant as
  an ellipse, and any other curve as a spline, and both can be part of a
  profile. They were chains of 32 lines to a turn. A sketch drawn before keeps
  its lines, since the part is built from them.
- **Lofts and sweeps are exact.** A swept rod is a true cylinder, with a true
  ring round each bend, and a lofted side is one true surface from section to
  section. The part stays exact after them, so a hole, a fillet, a shell, a
  mate or a STEP file works on its true shape. What changes:
  - A loft through three or more sections is smooth. Choose "Straight between
    sections", in its form or later under Edit, for an edge at each of them.
  - The sections of a loft need not have as many corners: a circle can go to a
    square.
  - A sweep follows its whole path: lines, arcs and splines, drawn in any
    order. A spline used to be left out, and a gap gone straight across, with
    nothing said. A path with a gap or a branch is refused now, with the place.
  - A path that goes through its profile is followed both ways from there. It
    was followed on one side only.
  - A swept profile may have holes, as a tube has, and a path may close on
    itself, as a frame's does.
  - A bend tighter than the profile reaches is refused, with the place, and so
    is a loft or a sweep that would run into itself.
- **Old parts with lofts and sweeps are rebuilt exactly.** A loft in an older
  file stays straight between its sections. Volumes change a little, as the
  facets go: by about 1 % for a round sweep. A sweep that did not follow its
  path as drawn changes shape, or fails, and is listed when the file opens. Its
  path has a spline or a gap, closes, goes through the profile, was drawn
  towards it, or starts some way off it with an arc. What a fillet, a mate or a
  sketch was on is kept where it is still there. A mate, a hole or a sketch on
  one flat of what is a round side now has to be placed again. Of 2,669 random
  old parts, 91 have a feature that cannot be built exactly, and says
  why: most are drafts of twisted or leaning lofts. Files are saved as format
  36, which earlier versions refuse to open.
- **Drawing sheets are made of true curves.** A hole is a circle in the DXF, PDF
  and SVG of a sheet, and an arc, an ellipse or a spline is what it is, at any
  scale. They were short lines, up to 0.01 mm off on paper. What changes:
  - A dimension on the outline of a round part stays when the sheet's scale or
    the part's size changes. It used to be lost, and had to be placed again. An
    older sheet's is moved to the outline that is where it was. If there is none,
    it is listed when the sheet opens, as before.
  - The outline of a ball can be given a radius or a diameter.
  - A length says how long the edge is in the part, also in a view that sees it
    aslant and in a detail that shows only some of it. It gave the length drawn
    there, so an edge of 40 mm could read 32.66 in the isometric view.
  - A dimension on an edge that its view does not show is listed as not drawn.
    It was left out with nothing said.
  - A sheet of any scale opens. A round face at a very large one was refused.
  - Changing a large sheet's scale, or adding to it, takes less time.
- **Views that are tilted by a hair.** Such a view of a part, and one of a ring
  or a spline that turns back on itself, could miss a part of the outline, or
  draw a line that is behind the part as if it were seen. A narrow part of a
  section had no hatching. A view along a shaft with many holes through it takes
  seconds where it took twenty.
- **Parts of ellipses, and splines on their own knots, are kept from DXF.** They
  were read as many short lines, or as a spline near them. They are written back
  as they came, drawn as true curves in PDF and SVG, and a sweep can follow
  them. Drag an ellipse's ends to change the part of it that is drawn.
- **A sketch, a hole or a mate on a mirrored flat face points out of the part.**
  It pointed into it, so a boss was lost in the part and a hole cut nothing.
- **A part with a hair-thin rounding has a mass.** Where the edge it follows is
  all but flat, a rounding can be a millionth of the part across. Its volume was
  not worked out, and so neither was the part's.
- **Shells and drafts are exact.** The inside of a shelled part has true round
  walls, and so have the sides of a drafted one: cones where they were
  cylinders. The part stays exact after them, so a hole, a fillet, a mate or a
  STEP file works on its true shape. What changes:
  - Any faces can be hollowed, rings, balls and splines too, and every body
    that has an open face at once.
  - A shell opens a part at the face chosen and no farther. It used to cut on
    by the wall's thickness, into walls beside the opening.
  - It opens only that face, and not the copies a pattern has made of it. A
    shell in an older file names the copies it opened, so the part stays as it
    was.
  - A draft leaves a fillet along a leaning side its radius, and a chamfer its
    slope. A closed cavity gets narrower where the part gets wider, as a hole
    does: it leaned the other way.
  - A wall too thick for the part is refused, with the face, the edge or the
    corner that would have no place inside. So is one that would come out
    thinner than you asked, and an opening too narrow for the walls round it.
- **Old parts with shells and drafts are rebuilt exactly.** Their volumes change
  a little, as the facets go, and by more where the opening was cut too far.
  What a fillet, a mate or a sketch was on is kept where it is still there, and
  the rest is listed when the file opens. In 3,200 random parts of the two
  formats before, no name was found on another face or edge than before. About
  one part in thirty has a feature that cannot be built exactly, and says why.
  Files are saved as format 35, which earlier versions refuse to open.
- **Fillets and chamfers are exact.** A rounded edge is a true cylinder, a
  rounded rim a true ring, a rounded corner part of a ball, and where two
  curved faces meet the rounding is fitted to a ten-millionth of a millimetre.
  The part stays exact after it: a hole drilled through a fillet is round, and
  the volume and the STEP file are of the true shape. What changes:
  - A fillet or a chamfer goes on round smooth corners. Choose one side of a
    slot's rim and all of it is rounded, or bevelled.
  - It may end on a round wall, at any angle. That was refused for a while.
  - One that does not fit says which edge is in the way, and the size that
    would fit.
  - Edges beside one another can have fillets of different sizes, but three
    that meet in a corner cannot yet. That is refused, with the reason.
- **Old parts with fillets are rebuilt exactly.** Their volumes can change a
  little, as the facets go, and by more where a fillet on a rod with a flat or
  a cut ball was wrong. What a fillet, a mate or a sketch was on is kept where
  it is still there. A single flat of a rounding, or a line between two of
  them, is not, and is listed when the file opens, and so is a fillet that now
  goes on round a smooth corner.
- **Slanted holes are cut whatever way they lean.** About one in two hundred
  through a plain block was refused, as it could not be shown.
- **A fillet cannot fill the gap a cut left between two pieces of a body** any
  more, so that they overlap and what they share is counted twice. It is
  refused, and says so.
- **A fillet rounds only the edge you choose.** Where a pattern or a mirror had
  made bodies of their own, it rounded the copies of the edge too. A fillet in
  an older file now names the copies it rounded, so the part stays as it was.
- **A fillet or chamfer keeps to the whole edge you chose** when an earlier
  feature later cuts that edge in two and another body is joined flush with one
  end. Only half of it stayed rounded, and nothing said so.
- **STEP files say where each edge runs on its faces.** Other programs worked
  that out for themselves, and could be up to 0.07 mm off on a ball or a ring.
  Read by OpenCASCADE, such an edge is now within a hundred-thousandth of a
  millimetre.
- **Faces of splines stay whole far from the origin.** One that closes on
  itself, as round a post whose outline is a closed spline, could come apart
  when its part was moved or repeated tens of metres out, and the part was
  wrong with nothing said.
- **A part can be joined to a side that a hole just touches.** Where a bore or
  a rounding ran up to a flat side and no farther, whatever was joined flush
  to that side, or cut flush from it, was refused. So was a mirror about it.
- **Apples and lemons are true torus faces.** Turn an arc whose circle
  crosses the axis, and the face is a torus, not a spline fitted to one. STEP
  files carry it as that, and OpenCASCADE reads its volume to a millionth. A
  file with such a face comes in again: the head of EUCLID's screw is one, and
  the whole screw was left out.
- **A revolve that touches its axis at one point can be worked on.** A
  triangle given a whole turn about one of its corners looked right, but every
  cut, join or hole after it was refused.
- **Joins, cuts, holes, patterns and mirrors are exact.** A part built from
  sketches, primitives and STEP bodies stays exact through Join, Cut, Keep
  the intersection, Combine Bodies, Pattern, Mirror and every kind of hole. A
  bore is one round face, not a ring of flats: it looks round, the part's
  volume is the true one, its rim projects into a sketch as a real circle, and
  STEP gets a cylinder. A face cut by a hole stays one face, and the flush
  faces of two joined bodies become one. How many segments a feature has no
  longer changes the part, or how long a cut takes. When one of them cannot be
  made, its feature says why.
- **Interference is found on the true shapes.** A pin as large as its hole
  now fits: before, the flats of one cut into the flats of the other, and
  every such fit was reported as a clash. Where two components do clash, the
  volume they share is exact, however small the overlap is. A motion study
  checks each step the same way, and a pair that cannot be checked is listed
  with the reason. A ball beside a shelled housing took most of a minute, and
  takes a moment.
- **Assemblies are drawn and exported from their exact parts.** A drawing of
  an assembly is as smooth as its scale needs, as a drawing of one part
  already was, and so are STL, 3MF and GLB files the AI assistant exports of
  one.
- **A hollow part inside another keeps its hollow.** A shaft with a closed
  hollow, gathered with a sleeve round it, could lose the hollow to the sleeve
  when bodies were separated, patterned or written to STEP.
- **Old files keep what they refer to.** A hole or a cut used to split the
  faces and edges beside it in two, and a fillet, a sketch, a mate, a
  dimension, a hole callout or a tolerance could be on one of the halves. When
  such a file is opened, each is now on the whole face or edge. One that
  cannot be told is never put on another face. That is a piece of a face
  still in several pieces, or a single flat or line of a round face that a
  cut has changed. A part leaves it out, and an assembly or a sheet keeps it
  without using it. Either way it is listed when the file opens. Parts,
  assemblies and 2D drawings are now saved as format 33, which earlier
  versions refuse to open.
- **Edges of a face that a cut has split are told apart.** Some of them went
  by one name in mates and projected edges, so the wrong edge, or none, could
  be used.
- **A revolve of shapes on both sides of the axis** is built, and exact. What
  the two sides make is joined where it meets: two squares, one on either
  side, turn into one ring. One shape that crosses the axis itself is still
  refused.
- **Thousands of holes.** A plate with 900 holes in a pattern takes about 2
  seconds to rebuild, a fifth of what it did, and one with 3,600 takes 12,
  where it took more than three minutes. A plate extruded with thousands of
  holes in its sketch has its volume again: past some 4,000 it was given up.
- **Combine Bodies keeps a body that a cut left in pieces.** A body sawn in
  two is still one body to it. "Less the second" used to take one of its own
  pieces for the second body, and the part lost it with nothing said. Now all
  of the first body's pieces stay, and a part of one body in pieces has
  nothing to combine. An older part that this changes says so when it opens.
- **Bosses, bores and pockets at the very edge.** One that just touches a side
  of its face or the rim of a round part, or leaves a wall thinner than its
  facets are deep, or of no thickness along a line, is now built, shown and
  exported right. Such a thin wall could come out with a slit in it. What is
  cut or joined afterwards may go straight through the line where the part
  touches itself, as a cut that halves two rods standing side by side does.
- **A shape pointed almost straight down goes down.** An extrusion, a hole or
  a primitive less than a ten-millionth off straight down, as an axis worked
  out from other numbers can be, was built upwards from its base.
- **A hole on a plate's diagonal is not filled in.** In a plate extruded with
  holes in its sketch, a hole whose corners line up with the plate's could be
  closed when the next feature read the plate, and the cut after it gave a
  broken part.
- **Round parts from STEP files written with few decimals.** Many programs
  write six decimals or fewer, which puts the end of a ball's seam a hair
  beside its pole, and a cone's a hair beside its tip. A ball, a dome or a
  round hollow in a block could then come in with a volume far off, the
  hollow even lost with nothing said, or be left out, by the last digit of a
  number. Such ends are now put where they belong, and the part comes in
  whole. A ball that a file runs over twice is left out, with the reason.
  An exact part that is turned or moved stays as sound as it was: one just
  within its tolerance could be refused after.
- **Volumes of unevenly weighted B-spline faces and steep domes.** They could
  be farther off than the accuracy given with them says, as could the area of
  a cone that runs through its own tip. They are now worked out as finely as
  the face needs.
- **Wide round faces and parts far from the origin.** The check that an exact
  part is sound could take the edge of a wide round face, from about 100 mm in
  radius up, for one that crosses itself, and the part was then left out of an
  import. The volume of an exact part a kilometre from the origin was good to
  fewer digits than the same part's at it, and could be given up; it now
  measures the same. A curved face with a hole that touches its border is
  opened in the right place.
- **A plate extruded with a hole in its sketch can be chamfered again.** Any
  chamfer of such a part failed with "Chamfer produced non-manifold topology"
  since extrusions became exact: the chamfer left the holes out of the faces
  it rewrote. A chamfer also keeps what its other faces are now, so a round
  hole elsewhere on the part still measures as round, has an axis to mate to
  and is written to STEP as one bore, not as 32 flats.
- **A file with an absurdly large coordinate is read the same everywhere.** A
  point more than some 10¹² mm out, as a damaged STEP file can hold, overflowed
  the count that corners are joined by, and what came of it was up to the
  machine. Such points are now joined, checked and compared as any others.
- **More curved faces of a STEP file stay exact.** A dome or a cone's tip that
  the file closes at its pole or apex without an edge there, a ball or a ring
  with nothing but holes in it, a strip that goes round its cylinder more than
  once, and a tube pierced all round are now opened by seams of their own, as
  a plain cylinder's side is, where a part that held one was left out of the
  import before. A hole beside a ball's pole no longer reads as lying outside
  its face, nor one that touches its face's edge, or another hole, at a point
  as crossing it.
- **Parts cut at the tip of a cone or the pole of a ball.** A face of a STEP
  file whose edge comes to a cone's tip, or a ball's pole, more than once (a
  notch cut down to the tip, a hole whose edge touches it) could come in as
  the inside of that hole, and the part with a volume far too small, with
  nothing said. It now comes in as it is; where the file writes the hole as
  a loop of its own, the part was left out, and now opens. So do parts with an
  edge that passes a few thousandths of a millimetre from a cone's tip. Such
  edges are shaded with short steps at the tip alone, not all along, and the
  volume of a part with one is found where it had been given up.
- **B-spline faces hold on to their exact shape in more places.** A band or a
  ring of a STEP file drawn with B-splines came in as flat facets where the
  seam it is opened by crosses the place where the B-spline closes; it now
  comes in exact. A piece of a ball scaled by different amounts along each
  axis lost its exact shape at some angles, and keeps it. The nearest point of
  a strongly bent B-spline curve or surface is now always the nearest: it
  could be one on another bend, and an edge then seem to miss its face.
- **Edges that cross by a hair are found.** The check that an exact part is
  sound could miss two edges of a face that cross between the points it looked
  at. A body of a STEP file with such a face came in as sound, and could be
  shaded or measured wrongly. It is now left out of the import with the
  reason, as other unsound bodies are. The seam laid on a curved face with
  many holes could itself cut across the edge of one, and no longer does.
- **Plates with thousands of holes open sooner.** Checking a face of a STEP
  file with ten thousand holes in it took twenty seconds, and takes a fraction
  of one. The same check no longer takes two edges that run side by side a
  hair apart for edges that cross, as it did at times, and finds two that
  cross exactly where it looks at them.
- **Auxiliary views on drawing sheets.** Drawing ▸ Add Auxiliary View: click
  a straight edge of a front, top or side view (a slanted face seen edge-on)
  and the part is drawn seen square to it, so that face shows at its true
  size and shape, as no standard view shows it. The view is folded out about
  the edge as third-angle projection folds the standard views out of the
  front (from the front view's top edge it is the top view), seen from
  beyond the edge or, if asked, from the view's middle; it is captioned
  VIEW A, with an arrow and its letter on the view it came from, at that
  view's scale, and goes with that view when it is removed. The AI assistant
  has `add_auxiliary_view` (a view and an edge's name). A sheet with one is
  saved as `.hzdwg` format 6; one without is still written as the older
  format it needs.
- **The AI assistant writes notes on drawing sheets.** Its sheet tools have
  `add_note` (text, lines between `\n`, where its first line's baseline is,
  its letters' height on the paper, 3.5 mm unless asked, and its alignment)
  and `remove_note`; `get_sheet_info` lists the notes written on a sheet,
  numbered. A note is text on layer "0", as one drawn by hand: saved with the
  sheet, moved with a view it lies in, and one undo step. The sheet's own
  texts (title block, captions, dimensions) are not notes, and cannot be
  removed as one.

- **The release packages open DWG files.** The Windows installer, the macOS
  disk image and the Linux AppImage and tarball are built with
  `HZ_ENABLE_DWG`, so they ship GNU LibreDWG's `dwg2dxf` beside the
  application, and File ▸ Open reads AutoCAD's DWG without an installed
  LibreDWG. `horizon --self-test` checks a package that ships it has it beside
  the application, and reads the DWG named in `HZ_SELF_TEST_DWG` through it;
  the install check gives it one from the source tree on every clean
  machine, and fails a package that runs no DWG step.

- **3MF export, for 3D printing.** File ▸ Export ▸ 3MF writes the part as a
  3MF package (core specification), the format slicers such as PrusaSlicer,
  Bambu Studio and Cura read in preference to STL: one mesh object in
  millimetres, each corner once and shared by the triangles that meet there,
  as the format requires (an exact part's faces are meshed one at a time, so
  their shared edges are welded), with the part's name as its title. Like
  STL it writes the part's kept mesh when there is one. `horizon-mcp`'s
  `export_document` writes `.3mf` for parts and assemblies, an assembly as an
  object for each component, welded on its own, so components that touch
  stay closed surfaces rather than sharing corners. The package is a
  ZIP archive deflated with zlib, already a dependency; every entry is dated
  1980-01-01, so the same part always gives the same bytes.

- **The AI assistant adds section and detail views.** Its sheet tools have
  `add_section_view` (a vertical or horizontal cut through a front, top or
  side view, at an offset from its centre, seen from either side) and
  `add_detail_view` (a circle of a view, given by its centre on the sheet
  and its radius on the part, drawn larger: twice the view's scale unless
  another is asked for). Each is the Drawing menu's command, now taking
  values rather than a form or clicks, so each is one undo step, and the
  model is told the view's number and the letter it was given. A section's
  or detail's letter is now one no other view on the sheet has: the menu's
  forms and the assistant are both refused a letter in use, and told the
  next free one.

- **Exact kernel, stage 4: exact intersection.** The exact kernel's
  intersection library (no user-visible change yet): the curves, points and
  shared regions where two surfaces meet, in closed form for planes,
  cylinders, cones, spheres and tori where one exists, and by marching for
  every other pair, B-spline surfaces among them. The exact Booleans of stage
  5 will be built on it. See
  [the exact kernel spec](docs/superpowers/specs/2026-11-24-exact-kernel-design.md).

- **Exact kernel, stage 3: exact construction.** A part built of
  primitives, extrusions, revolves and sheet-metal base flanges, each a new
  body, is exact: a cylinder is three faces, not 34, and a part's volume,
  area and centre of mass are integrated over its true faces (the pin
  sample is 270π, 848.230016, where its facets gave 842.790191). It is
  drawn, measured (the mass dialog, scripts, the AI's and MCP's tools) and
  exported (STEP, STL, glTF, and each part of an assembly's STEP) from those
  faces, and its drawing sheets are drawn from them, smooth to 0.01 mm on
  paper. A hole's tool is exact too, but a hole is a cut: a Join, Cut or
  Intersect, a hole, and every other feature (fillet, chamfer, shell, draft,
  pattern, mirror) work on the part's faceted copy, and the part is faceted
  from the first of them on, until later stages. That copy is built and
  named as before, so those features give the results they gave; `segments`
  and `chordTolerance` now shape only it. A sheet's faces are named after
  its sketch, the same in every build, so a hole on a flange no longer fails
  on the next rebuild. A part of format 31 or
  older is rebuilt exactly when it opens, and the report of what was not
  read says what changed: a feature drawn with fewer than 12 sides a
  turn ("drawn as a 6-sided prism before; round now"), and every stored
  reference that can no longer mean what it meant, which is left out, never
  guessed (one kept by a feature named the old ways, one into a sheet's
  faces, and a piece, region, chord or seam of an extrusion or revolve of
  several loops). A part that loses a reference is saved elsewhere, or over
  its file only once you confirm. An old assembly's mates that find nothing,
  and a sheet's dimensions that find no edge, are reported when they open,
  and neither keeps the file from being saved over, since it keeps them;
  what an old part placed in an assembly lost is said in the assembly's
  report, after the component's name, and in its STEP export's, after the
  part's file. A dimension on a curved face's outline is reported lost,
  with why, after the sheet's scale changes or an edit cuts the face anew
  (its radius), and an old sheet's dimension on a line between a faceted
  part's facets once, when it opens, where earlier versions kept both;
  neither is measured on another line. Refused, where earlier versions built them from facets, each "could
  not be built exactly" with why: a revolve whose profile has an arc
  reaching the axis between its ends (a horn torus), and a sketch whose
  curves miss each other by more than a thousandth of the part's size
  (parts under about a micrometre). A sheet whose scale would cut a curved face of an exact part
  into more than 640,000 facets (above about 54:1 for a torus 100 mm
  across) is not opened, and says which face and why. A revolve whose face
  comes to a cusp at a pole is built, and shown and measured from its
  facets, saying so. The spec lists each with its reason. Design:
  [the exact kernel spec](docs/superpowers/specs/2026-11-24-exact-kernel-design.md).

- **Exact kernel, stage 2: exact exchange.** A STEP import keeps its faces
  exact: typed planes, cylinders, cones, spheres and tori, and the file's own
  B-splines, each edge's tolerance grown to the gaps the file gives it, which
  the import states ("exact to 0.00299 mm, as the file gives its edges"). An
  imported part is drawn, measured and exported from those faces: its mass
  properties are integrated over them, and a STEP round trip writes each
  surface back as it came. Features still work on its faceted copy. A solid
  that cannot be made exact yet is left out and the import says why: two of
  the interop corpus's 64 solids are, and the spec lists them with every
  other shape this stage leaves out, STEP that Horizon CAD exported before
  this stage among them (below). Part files saved before this stage still
  open, each imported body as it was. Parts are drawn lighter: an exact
  part's faces at 0.5 rad between neighbouring triangles, and a part above
  about 793 across to about 1.5e-4 of its diagonal rather than 0.1. That
  tolerance moves in steps a quarter octave apart (0.1 × 2^(k/4)), the step
  at or below 1.5e-4 of the diagonal, so a small edit to a large part keeps
  it, and keeps the part's meshes. Part-file caches and glTF exports shrink
  with them (the Moon buggy's cache from 26.5 MB to 4.0 MB); STL keeps 0.1.
  Design:
  [the exact kernel spec](docs/superpowers/specs/2026-11-24-exact-kernel-design.md).

- **STEP that Horizon CAD exported before the exact kernel may not import.**
  A STEP file Horizon CAD wrote before stage 2, wherever a round face is large
  beside its part (a radius over about a fifth of the part's diagonal, as a
  plain cylinder of radius 10 and height 20 has), is left out on import, and
  the import says why ("its curve stands 0.0482 off its face's surface"). The
  old exporter wrote each flat face as a patch sized to its facets, too small
  to hold its round edges: a cap's circular rim stands outside its patch by up
  to half a percent of its radius. The reader does not stretch a file's
  surface to reach edges that lie off it, so such a file is not read as it is.
  The part file (`.hzpart`) it was exported from still opens, and exported
  again, it writes STEP that imports.

- **Exact kernel, stage 1.** The foundations of an in-house exact B-rep kernel,
  with nothing in the application reading them yet: typed analytic and NURBS
  surfaces and curves, pcurves, one tolerance model, exact predicates, an exact
  validator, Pattern copies that keep exact geometry, constrained Delaunay
  triangulation and watertight meshing of trimmed faces. Design:
  [the exact kernel spec](docs/superpowers/specs/2026-11-24-exact-kernel-design.md).

- **Motion studies.** **Assembly ▸ Motion Study...** drives a Distance or
  Angle mate from one value to another in steps, every other mate solved at
  each from where the last left the components, so a hinge turns, a slide
  slides and a linkage works as it would by hand. It says where the mates
  bind and the mechanism stops, and which parts clash where; its positions
  play in a window beside the main one (a slider, Play), shown without
  moving anything, until Keep This Position places the components there and
  holds the mate at its value, as one undo step. The AI assistant's
  `study_motion` answers the same in words. Design:
  `docs/superpowers/specs/2026-11-23-assembly-motion-design.md`.
- **DWG files open.** **File ▸ Open** opens AutoCAD's own format as a
  drawing, and **File ▸ Import ▸ DWG into This Drawing** adds one to the
  drawing open, as DXF does: GNU LibreDWG's `dwg2dxf` turns it into DXF,
  which is read as any DXF is, with the same report of what was left out. It
  runs as a program of its own, so a file it cannot read, or that crashes it
  or runs past five minutes, fails with why and costs nothing else. Tested
  against drawings AutoCAD saved in the 2000, 2004, 2007, 2010, 2013 and 2018
  formats, by the values AutoCAD itself reported. Horizon CAD does not write
  DWG: Save asks where, as DXF or `.hcad`, and refuses a DWG's name. A build
  option, `HZ_ENABLE_DWG` (off until it is proven on every platform; CI builds
  it on all three), has vcpkg build `dwg2dxf` and ships it beside the
  application; without it, an installed LibreDWG's is used.
- **DXF splines given by the points they run through.** A SPLINE with fit
  points and no control points, as AutoCAD keeps a spline drawn through
  points and as LibreDWG writes it, came in as nothing; it now comes in as
  the uniform cubic through those points, reported as approximated.
- **GD&T on drawings.** **Drawing ▸ Add Datum Feature...** makes an edge's
  face a datum (a triangle on the edge, its letter boxed), and **Drawing ▸ Add
  Geometric Tolerance...** puts a feature control frame on edges: any of the
  twelve characteristics, its tolerance, a cylindrical (⌀) zone, MMC or LMC,
  and up to three datums, drawn as the standards draw it (a row of boxes, the
  symbol drawn in lines so it prints and exports whatever the fonts). What
  ASME Y14.5 does not allow is refused with why (a form tolerance with a
  datum, a position without one, MMC on flatness, a datum letter I, O or Q,
  one the sheet does not have). A hole's frame hangs under its callout. Each
  follows its edge as the part changes, is one undo step, and goes with
  Remove Dimension. The AI assistant has `add_datum` and
  `add_geometric_tolerance`. A sheet with them is drawing format 5; without,
  the format it was.
- **Hole callouts read left to right and clear the part.** A callout's lines
  were centred on the end of its leader, across it, and a short leader left
  them over the part on a small view; they now start at the leader's
  shoulder, above the view.

- **Hole callouts on drawings.** **Drawing ▸ Add Hole Callout**, then a
  click on a hole made with **Hole**, calls it out as a shop drawing does: its
  size and depth as the Hole feature says them ("⌀6.6 THRU", "⌀5 × 10 DEEP"),
  a counterbore's or countersink's on a second line ("CBORE ⌀11 × 6.4 DEEP",
  "CSK ⌀12 × 90°"), and how many of it the part has when a pattern or mirror
  repeats it ("3× ⌀6.6 THRU"), on a leader from the hole, in the dimension
  style's unit and precision. A callout follows its hole as the part changes,
  is one undo step, and is removed with Remove Dimension. The AI assistant's
  sheet tools have `add_hole_callout`, and `list_view_edges` marks the edges a
  hole made. A sheet with callouts is written as drawing format 4; one
  without stays format 3, so it still opens in earlier versions.

- **The AI assistant changes drawing sheets.** On a sheet's tab, where it
  was switched off, it now has the sheet's tools: what the sheet shows
  (`get_sheet_info`), the edges a view shows by name (`list_view_edges`),
  and the Drawing menu's changes (title block and paper, scale, moving and
  removing views, what a view shows, adding and removing dimensions). Each
  is made by the same code as the menu's command, now taking values rather
  than a form or clicks, so each is one undo step, and a response is taken
  back whole. A change to nothing takes no step and is said to.

- **Changes to a drawing sheet can be undone.** A sheet's title block,
  paper, scale, views (added, moved, removed, their settings) and
  dimensions were changed outside the undo stack: Undo did nothing, and the
  guide said so. Each change is now one undo step, made by the same command
  whatever made the change. Undone back to where the sheet was saved, it is
  no longer marked modified. Notes drawn by hand inside a view, which move
  with it, go back exactly as far as they went, and a note lying where the
  view went is left where it is. This is what the AI assistant's sheet
  tools will build on.

- **Sheet metal: a base flange, and its flat pattern for cutting.** The
  sheet-metal maths (bends, K-factor, bend allowance) was a library no user
  could reach. **3D ▸ Sheet Metal ▸ Base Flange** now folds an open sketch of
  lines (an L, a U, a Z; lines or an open polyline) into a sheet of a
  thickness, each corner a bend of an inside radius, extruded to a width: a
  feature in the history, edited, saved and built on like any other.
  **Flat Pattern** (and File ▸ Export ▸ Flat Pattern) writes the blank as a
  DXF at full size, each bend marked with its direction and angle. The AI
  assistant has `add_base_flange` and `get_flat_pattern`. A feature's
  parameter can now be a plain number (the K-factor), edited as one. The
  developed length of a strip whose bends turn both ways (a Z, a flange with
  its material on the other side) counted only the bends one way; a bend
  takes its allowance whichever way it turns.

- **The AI assistant makes drawings.** Asked for a drawing of the part or the
  assembly, it makes the sheet the Drawing menu makes (front, top, right and
  isometric views over a title block) with the paper, orientation, scale and
  title block it was asked for (`make_drawing`). The sheet opens in a tab of
  its own behind the part's (a tab switch would have stopped the request),
  unsaved, for the user to look at and save. A part never saved is refused,
  since the sheet refers to its file; one with unsaved changes is drawn as
  its tab has it, and the user is told to save it too. Changing a sheet once
  made is not the assistant's yet: its edits are not undo steps.

- **The assistant's replies appear as they are written.** The panel showed
  nothing until a whole round trip was over, so a model thinking for a
  minute, or a local model writing slowly, looked like a hang. Replies now
  stream from Anthropic, OpenAI, Gemini and OpenAI-compatible servers
  (server-sent events), and the text shows as it comes; it is shown as
  Markdown once the reply is in. Each provider's stream is put back together
  as the reply it would have sent whole and read by the same code, so tool
  calls, thinking sent back with its signature, Anthropic's server-side
  fallback and refusals mean what they did. Text a model writes before
  declining is taken back; a stream cut off part-way is an error, not a
  reply. A server that ignores the request to stream still works, and
  **Show replies as they are written** in the settings turns it off.

- **`horizon-mcp` ships in the macOS application.** It was installed beside
  Horizon CAD on Windows and Linux only; on a Mac it had to be built from
  source. It is now inside the bundle, at
  `HorizonCAD.app/Contents/MacOS/horizon-mcp`, using the bundle's Qt, and
  signed with it. The release build and the install check start it from the
  disk image and have it answer an MCP client (initialize, then the list of
  its tools).

- **A DXF ellipse over more than a turn is read whole.** An ELLIPSE whose
  end parameter was 60 million radians (found by the DXF fuzzer) was drawn
  as a polyline of 600 million points, asking for 9.8 GB. Parameters more
  than a turn apart, or so far apart their difference overflows, now bring
  the ellipse in whole, and the import report says so; an axis long enough
  to overflow is not read. The input is in the DXF fuzz corpus, replayed by
  every build.

- **The assistant names an assembly's components safely.** Telling a
  component's name from its id read the characters from the start of one
  copy of the name to the end of another: undefined on every platform, and
  Windows's debug build stopped two of the assembly tools' tests there. It
  reads the name itself.

- **The AI assistant works on assemblies.** In an assembly's tab it has
  assembly tools instead of the part's: what the assembly holds (components,
  mates, patterns, the part files in its folder), inserting a part or a
  subassembly by its file, placing and turning a component, mates of every
  kind between the faces, edges and datums it lists (or top, bottom, front,
  back, left and right, and what is selected), editing and deleting them,
  component patterns, the interference check and the bill of materials. Each
  change is one undo step, its mates solved as the Assembly menu solves them,
  and a change they cannot hold is not made. Fixed: a Fixed mate added as an
  assembly's first mate was refused as "did not converge".
- **The AI sees what it made.** A `get_view_image` tool draws the part
  or assembly from any side or in iso: shaded, its edges dark, the axes
  marked. It is drawn in software, so the same model always gives the same
  picture, with no GPU. A model that reads images looks at it to check its
  work, and the panel shows the user each picture the model saw. Each
  provider is sent the picture in the form it takes: inside the tool result
  for Claude, in a following user message for OpenAI and compatible
  servers, beside the function response for Gemini, and as image content
  over MCP. Only the newest three pictures go with each request. The
  assistant's settings turn it on or off per provider; it starts off for a
  local server, whose model may read no images.
- **`horizon-mcp` builds assemblies.** `new_document` makes an assembly,
  `open_document` and `--open` read a `.hzasm`, `save_document` writes one,
  and `export_document` writes it as STEP with its parts and placements, or
  as STL or glTF; the assembly tools take the part tools' place. An unsaved
  assembly takes its parts from the server's folder. An assembly placing a
  part from outside the folder is not opened by a tool, checked from its
  files before any part is read.
- **A first extrude asked to go "through all"** (which small local models do
  again and again) is made blind by its distance, and says so; a missing
  distance is asked for with an example.
- **The AI tools reach the rest of the modeller.** Loft (profiles on
  parallel planes), sweep (a profile along a path), draft, combining separate
  bodies (union, subtract, intersect), datum planes, axes and points (and
  sketches on a datum plane), and `measure`: distances and angles between
  points, straight edges and flat faces, so a model checks what it made.

- **`horizon-mcp`: Horizon CAD over the Model Context Protocol.** A headless
  executable, installed beside `horizon` on Windows and Linux, that serves the
  CAD tools over MCP (JSON-RPC 2.0 on stdio; protocol versions 2025-06-18,
  2025-03-26, 2024-11-05) to Claude Desktop, Claude Code, Cursor and other
  clients, with `get_session_info`, `new_document`, `open_document`,
  `save_document` and `export_document` (STEP, STL, glTF, DXF) for its one
  document. Tools carry read-only and open-world hints. Setup:
  `docs/ai/mcp.md`.

- **The translation check finishes again.** CI's check that every
  translation catalog has every string ran lupdate over the sources, and
  lupdate 6.4 never finishes reading a `translate()` whose count is a call
  given a string, as four in the AI Assistant panel's summaries were: the
  check ran out of its 15 minutes on every Release build. Each count is
  read into a variable first, and the check takes a second. And the
  AddressSanitizer build links its window tests again: the AI Assistant's
  tests told LeakSanitizer of Qt's singletons a second time. The Windows
  build compiles the main window again: the assistant's selection callback,
  returning a JSON value, was declared as a Qt slot, and MSVC could not
  describe its type. And `horizon-mcp`'s session tests pass on macOS and
  Windows, whose temporary folders are named through a link (/var) and in
  short names (RUNNER~1), where the session reports the files it saves by
  their real paths.

- **The AI Assistant panel.** Home ▸ AI Assistant (Ctrl+Shift+A) opens a
  chat beside Properties and Layers that builds and changes the active part or
  drawing. Settings choose the provider (Anthropic, OpenAI, Gemini, or a local
  or OpenAI-compatible server), the server, the model (Fetch Models lists the
  server's), the key, and for Anthropic the effort and the fallback on
  refusal. Keys come from the environment or a file only their user can read,
  never QSettings or a document; the first request to a provider on the
  internet asks first. Every step the assistant takes is listed as it goes;
  Stop ends a request and Undo This Response takes back its changes, never the
  user's. Requests follow same-origin redirects only, so a key never reaches a
  host the user did not choose. The panel follows the active tab, and stays
  out of assemblies. Qt Network joins the build (vcpkg: `network`, with
  OpenSSL on Linux; Schannel on Windows; the TLS plugin is deployed in each
  package). A user-guide page, *The AI assistant*, and translations of its
  strings in all six languages (machine translations, marked for review).

- **An AI assistant's core (`hz::ai`).** A model can build and edit parts
  and drawings through 27 tools: sketches on planes or faces, extrude,
  revolve, primitives, fillet, chamfer, shell, hole, patterns and mirror,
  feature edits, design variables, 2D shapes and layers, and queries of the
  document, the feature tree, the solid's faces and edges with their geometry,
  and its mass. Every change is one undo step through the window's own
  commands; a feature that fails to build is withdrawn and its reason given
  back to the model. Providers: Anthropic Claude (API version 2026-10-21,
  thinking blocks replayed, refusals handled, server-side fallback), OpenAI
  GPT, Google Gemini (thought signatures replayed), and any OpenAI-compatible
  server, local or hosted. "Undo this response" takes back all of a request's
  changes at once, and never the user's. The library has no network code; the
  window's assistant panel follows.

- **Hatches are drawn at any size.** A hatch too fine for 2,000 lines
  across drew nothing but its outline, in the view and in PDF and SVG
  plots: a solid fill more than 200 wide (its lines a tenth of a unit
  apart), or lines a hundredth apart across 100. It is drawn at the finest
  that keeps to 2,000 lines. A small solid fill is at least fifty lines
  across, where a unit square was one. A hatch far from the origin (survey
  coordinates) is measured from its own outline: at 1e17 a fine one never
  finished drawing. And a boundary of many points is swept, each line
  meeting only the edges that span it.

- **Sketches of hundreds of constrained lines stay quick.** The solver
  factored a dense matrix of every parameter by every other at each step,
  and it solves at every move and edit: a closed chain of 200 lines, equal
  and joined end to end, took 1.5 s, 400 lines 13 s, and a thousand four
  minutes. A sketch of more than 200 parameters is now solved sparsely, a
  thousand constrained lines in a few hundredths of a second, to the same
  answer; a smaller one is solved as before. Counting a sketch's free
  directions, which colours it after every edit, no longer takes seconds
  for one long chain of constraints either, and finds a redundant
  constraint in it as a dense count does.

- **A pattern of thousands of overlapping copies stops, saying why.** Each
  join to the growing body stayed within its own limits, and all of them
  together could run for hours: a circular pattern of 10,000 copies, each
  crossing every other, never finished. A pattern's joins now share one
  budget, which counts the body each join reads and sews back as well as
  what it cuts; past it, the pattern fails saying the copies are too many
  to combine where they overlap, and that fewer copies, or copies clear of
  one another, take far less. It is about five times what a pattern of
  eight overlapping cylinders of 4,096 facets needs.

- **Review fixes.** A two-direction pattern's second count is a count in
  any unit (in an inch document, 2 rows were read as 50.8). The work of
  building a convex body's tree counts against a Boolean's limit and stops
  when it is cancelled, as its cuts do. Exploding a polyline or rectangle
  takes its constraints with it. Delete Duplicates finds a copy within the
  tolerance however its numbers round, and a closed outline drawn from
  another corner or the other way round. A whole-part pattern that cannot
  be joined says why. A DXF value with junk after its number ("12.5oops")
  is damage, not 12.5, and an entity whose width is no number is left out
  of a DXF export and said, not written narrower.

- **A rebuild stops when you move on.** A build stopped only between
  features, and the window waited for the feature it was in: a pattern of
  overlapping cylinders of many facets could hold it for many minutes after
  an edit. A Boolean now stops within moments of its build being cancelled,
  and so does an interference check. So does the work around a Boolean:
  a pattern's copying of its instances, and the merging and sewing of a
  result, ran on for seconds after the cancel in a debug build (a grid of
  40 cylinders of 1,024 facets, cancelled while it copied them, stopped
  after 6 s on macOS).

- **Whole-part patterns whose copies overlap join faster.** The copies were
  joined one at a time, each time to all that had been joined: they are now
  joined in rounds, each round every copy clear of the others in it at once,
  and a copy exactly where another is (a pattern of no spacing) is left out.
  A grid of 40 overlapping cylinders of 1,024 facets takes half the time,
  the same body. As for copies cut together, a pattern from an older file is
  joined as it was.

- **Linear patterns in two directions.** A Linear Pattern can have a second
  direction, with its own spacing and number of instances, as SolidWorks'
  Direction 2: each row repeated along it, for a grid. A plate of holes is
  one hole and one pattern; a pattern could not repeat another, so a grid
  could not be made at all. The edit form shows the second direction's count
  and spacing as any other parameter.

- **Patterns of many copies are fast.** A pattern cut or joined each copy to
  the part in turn, rebuilding, merging and sewing all of it each time: a
  plate of 100 holes took 13 s, and 400 minutes. Copies clear of one another
  are now combined with the part in one go: 100 holes in 0.6 s, 400 in 5 s.
  The part is the same, but the faces the copies split are cut into other
  pieces, so a pattern read from an older file still combines its copies in
  turn, and what refers to its faces' pieces and edges finds them as before.
  Files are now written as version 31: an older build would build one row of
  a grid.

- **Delete Duplicates.** Edit ▸ Delete Duplicates takes out every entity
  that repeats one before it, as AutoCAD's OVERKILL does: the same kind,
  layer, colour, width and line type, and the same shape whichever way round
  it was drawn. It works on the selection, or the whole drawing when nothing
  is selected, in one step to undo; a line drawn twice, which a DXF from
  elsewhere often holds, broke the closed outline a sketch needs to extrude.

- **Purge Unused.** Edit ▸ Purge Unused takes out every layer nothing is on
  and every block nothing inserts, as AutoCAD's PURGE does, in one step to
  undo: a DXF from elsewhere often carries thousands of empty layers. A
  block only an unused block inserts goes with it, and so does a layer only
  such a block's entities are on; layer "0" and the current layer stay.

- **The view's pointer far off the view.** The orbit and pan measured the
  pointer's move in whole pixels, which overflowed for a point far out of
  the view (found by the tool-sequence walk under UBSan, 80 seeds of 1,000
  steps); they measure it in fractions of a pixel now.

- **Patterns and mirrors of finely faceted bodies.** Each instance of a
  pattern was joined by cutting every face of the part along the planes of
  the next instance, however far off: a pattern of eight cylinders of 4,096
  facets took most of two minutes. A face clear of every face of the other
  body is now kept or left out whole, by where one point of it lies, and
  only faces near it are cut; a face with a notch in it goes in as a few
  convex pieces, not a triangle for each corner. The pattern takes a third
  of the time. Where two such bodies overlap through and through (that
  pattern and its mirror image), the cut could run for hours and use
  gigabytes until memory ran out; past many times the work any part in the
  tests needs, it now stops, and the feature fails saying that the bodies
  have too many facets to combine and that a coarser chord tolerance makes
  fewer. An interference check that cannot finish reports the pair rather
  than passing it.

- **A drag from far off the view.** The Select tool measured how far the
  pointer had moved in whole pixels squared, which overflowed for a point
  tens of thousands of pixels away (a click put far out of the view).

- **Match Properties.** Tools ▸ Match Properties (Modify on the ribbon), as
  AutoCAD's MATCHPROP: click an entity, then each entity that is to look
  like it, and each takes its layer, colour, width and line type in one
  step to undo. A click to select used to search the whole drawing for each
  entity near the pointer; it now finds them by their id, as this does.

- **Select All.** Edit ▸ Select All (**Ctrl+A**) selects everything in the
  drawing on a layer that is shown and unlocked, as a box round all of it
  would; there was no way to select everything but to drag round it.

- **Undoing a large copy is quick.** Undoing Duplicate, Mirror, Rotate or
  Scale with copies, or a block's Explode, took the copies out one at a
  time, each sought through the drawing: undoing a copy of 50,000 entities
  took seconds, and of 200,000 most of a minute. They are taken out
  together now, in a fraction of a second.

- **Zoom by command.** View ▸ Zoom to Selection (**Shift+F**) fits the
  view to what is selected in the drawing, however small or far off; Zoom
  In and Zoom Out (**Ctrl++**, **Ctrl+-**) zoom a step at a time about the
  middle of the view. Only the wheel and Fit All zoomed before.

- **Explode takes a polyline or a rectangle apart.** Block ▸ Explode took
  apart only block references; it now also turns selected polylines and
  rectangles into the lines of their sides, as AutoCAD's EXPLODE does, each
  with the outline's layer, colour and line style, in one step to undo.

- **A DXF entity with a value that is not a number is reported, not
  moved.** A coordinate, radius or scale written as "nan", "inf" or a word
  was read as 0, and the entity drawn where it never was (a line from the
  origin, a circle of no size). It is now left out as damaged, and the
  import says so. A value that is missing is still its default.

- **Polygon.** A regular polygon of 3 to 1,024 sides, as AutoCAD's POLYGON
  and SolidWorks' sketch Polygon draw one (Draw ▸ Polygon, **Shift+P**):
  the centre, then a corner, which sets its size and how it is turned, each
  clicked or typed. **Up** and **Down** add and take away a side (with
  **Shift**, ten); the next polygon has as many. It is one closed polyline,
  so a hexagon extrudes into a nut.

- **No feature takes a size that is not a finite number.** An extrusion's
  distance, a revolve's angle, a shell's thickness, a fillet's radius and a
  chamfer's distance were held only to be more than nothing, so infinity
  passed; a draft's angle, a pattern's spacing and every primitive's sizes
  were not held to anything. A value from a file, a design table or a
  script that was not a finite number built a part whose every point was
  undefined, and saved, a part that could not be read back. Each now
  refuses it, as an expression already did.

- **A DXF export opens in other CAD programs, whatever the drawing holds.**
  Layer names went out as they were, and DXF refuses some: those with
  `< > / \ " : ; ? * | = `` or control characters, an empty name, two names
  that differ only in case, a name over 255 bytes. A file with one is
  refused by AutoCAD and others. Each is now written under the nearest name
  DXF takes, apart from the rest, and the export says which. Entities DXF
  cannot hold (a circle or arc with no radius, a polyline or spline of one
  point, an ellipse with no width), and any value that is not a finite
  number, written as "nan" or "inf", which readers take for a damaged file,
  are left out and listed, where they were written. Saving a drawing as DXF
  says what it left out; a layer renamed is noted in the status bar. A
  layer an entity names that the drawing does not hold is written to the
  file's table, not left to the reader to make up.

- **A number saved as nothing says so.** JSON has no NaN or infinity, so a
  value that was one when saved is written as null, and the entity holding
  it was left out of the load with JSON's "type must be number, but is
  null". The report now says a number in it was not a finite number when it
  was saved.

- **A part of tens of thousands of facets is modelled in seconds.** A
  profile traced from a scan or a DXF contour, a spline flattened finely, a
  cylinder of 4,096 facets: every step from the sketch to the cut solid took
  time in the square of the point count or worse, and memory with it.
  - Extruding a profile of 50,000 points took 221 s, and checking the result
    142 s more; it now takes under a second. Building the prism looked up
    each half-edge by walking the whole face and told the large face its
    half-edges at every cut (`makeEdgeFaceUnlabelled` now leaves that to one
    pass at the end); the profile's checks compared every segment with every
    other, and found each next curve by trying all of them; `Solid::isValid`
    walked each face's loop once from each of its half-edges.
  - A hole through a cylinder of 4,096 facets took 48 s; it takes about 3.
    Each cap, fanned into slivers, was cut by every plane of the other into
    1.9 million fragments, merged back after. A convex face now goes into the
    cut whole, what lies clear of the other operand's box is not cut, and
    what is left is not cut again along the first operand's planes.
  - A prism of 10,000 sides with a wavy outline less a box took 291 s, and
    one of 30,000 ran out of memory; they take 2 s and 15 s. The cut's tree
    tested every node for convexity, at a cost in the square of its size,
    and the side faces' planes cut through every sliver of the triangulated
    cap. The largest faces now go into the tree first, and convexity is
    tested again only once a list has halved.
  - A face of 30,000 corners is triangulated in a second, not in minutes,
    into exactly the triangles it was: each ear is tested against the points
    that could lie in it, found on a grid.
  - Those cuts gave the same parts, and give them still: the faster paths
    are taken only where the pieces of each face are merged back after. A
    document saved before persistent naming, whose references were made
    against the pieces, has them cut as before.

- **A face of many facets meets the face beside it corner to corner.** A
  curve faceted finely turns so little at each corner, near where it bends
  from one way to the other, that a merged face's outline ran straight
  through the corners within the tolerance and dropped them. The facets
  beside it then met the middle of its edges, and the cut did not sew: a
  prism of 25,000 sides less a box failed. A corner that another face keeps
  is now kept.

- **The view shows a part of any size, zoomed however far.** The clip planes
  were fixed at 0.1 and 10,000, so a part larger than about ten metres, or
  smaller than a tenth of a millimetre, vanished as soon as it was fitted,
  and a drawing vanished when zoomed far enough out; they now follow the
  view. A wheel turned fast enough zoomed by a factor of nothing or less,
  and the view collapsed or turned inside out; each notch now zooms by a
  tenth, compounded, within the limits a view projects at. The grid is
  drawn in powers of ten that suit the zoom, instead of a plane solid with
  lines zoomed out and none zoomed in; and text is drawn at its size, where
  it was held between 8 and 200 points, so a drawing zoomed out was covered
  in text and one zoomed in had text smaller than its dimension lines.

- **A surface's normal at a pole or an apex is the one it comes to.** Where
  a surface comes to a point, as a sphere does at its poles and a cone at its
  apex, its two tangents vanish or lie along each other and give no normal,
  and `NurbsSurface::normal` answered a fixed +Z there: right at a sphere's
  north pole, backwards at its south pole, and off by about 75° at a cone's
  apex. It now takes the normal a step into the surface. It also judges a
  point degenerate against the tangents' own size, not a fixed 1e-12, so a
  very small surface is no longer taken to come to a point everywhere.

- **A solid an Euler kill has worked on counts and checks what is left.**
  The kill operators (`killEdgeVertex`, `killEdgeFace`) leave what they
  remove in the solid's storage, because erasing it would move everything
  after it and every pointer into that. But the solid's counts read the
  storage's size, and its checks read every entity in it, so after any kill
  `checkManifold()` was false for good, and a face split and joined again
  counted 13 edges and 7 faces where the box has 12 and 6, its taken face
  read as degenerate. A removed vertex was also the first a new shell's
  first edge could start from. What a kill takes is now marked dead: the
  counts, the manifold and Euler checks, the validation report and the
  geometric validator skip it, and a first edge starts at a live vertex. No
  feature uses the kill operators yet; this is what one will need.

- **Sewing a solid no longer depends on the order its faces arrive in.**
  Welding asked each position whether it was within the tolerance of the ones
  already seen, which is not the same question as whether two positions are
  the same vertex: A and B within the tolerance, and B and C within it, and
  A and C not, welded A to B and left C on its own — while arriving in another
  order left two pairs. A Boolean hands faces to the sewer in whatever order
  its split produced them, so the same two solids could sew to different
  vertex counts. Every position is now gathered first and joined by union-find,
  so which of them are one vertex is settled by the set and not by the order,
  and each joined group takes its position from its first member. Three
  positions a tolerance apart from their neighbours now make one vertex rather
  than one, two or three of them.

- **The spatial index builds as well for a flat model as for a spread one.**
  The R-tree chose where to put an entry by the room a node takes, measured
  in x and y and not at all in z. For a model flat in one axis — a part in a
  plane, a section view's cut, a drawing — every node measured zero, so every
  candidate looked the same and entries went wherever they came first rather
  than wherever they fitted. It now measures all three axes, which for the
  same 20,000 points takes 2,250 nodes against 2,272 for the same points
  spread in x. The three sizes are summed rather than multiplied, and the
  comment says why: multiplying looks right and is not, since every 2D entity
  is flat in z by construction, so the product is zero for a whole drawing's
  index at once — measured at nearly three times the nodes needed, and two
  and a half times the time to answer a query.

- **Walking a loop that is not yet closed does not take the application
  down.** Every walk of a half-edge loop followed `next` to the end of the
  list without looking, so a loop with a break in it read through a null
  pointer, and one that ran on into itself was followed forever — the
  application stopped, with nothing on screen and no way to stop it. Both
  are ordinary states of a kernel part way through a feature or after an
  undo: a loop only partly built, or a half-edge a kill left with no `next`.
  All four walks — a loop's size, the vertices of a face, the faces beside
  it, the edges at a vertex — now end at the ring's own end, at the break,
  or at a half-edge met twice, and report what they have.
- **A sound loop is walked as cheaply as it was before.** Ending a walk at
  a half-edge met twice noted every half-edge it passed in a set built
  afresh for each walk, and a drawing's projection asks for the normal of a
  face once per edge on its rim: a 2048-facet cylinder's projection went
  from 0.7 s to 2.7 s in a Linux debug build, and from 2.8 s to 16 s in a
  Windows one, past the test's limit. Two walkers, one twice as fast, now
  tell whether a chain ends by itself, with nothing allocated; only one
  that runs on into itself is read with a set, as before.
- **Looking at a part from directly above draws it.** `lookAt` built its
  right-hand axis by crossing the view direction with the up, which for a top
  view are the same vector, and the axis came out of that as zero: the basis
  collapsed and every point landed on the eye, so a top view was empty. It
  now picks an axis across them when they are parallel. A view with no `up`,
  or with the eye on its target, is answered the same way.
- **A collapsed scale is not inverted by dividing by it.** A scale with an
  axis at zero has no inverse, and dividing by it gave infinity one way and
  not-a-number the other, which went on into a feature's rebuild, where every
  vertex of its mesh read nan and nothing drew at all. A collapsed axis now
  stands for itself, and the answer is finite. A mirror still inverts exactly.

- **A file read in part is not saved over (#163).** A native, DXF or
  drawing file with items this version could not read opens marked
  "(incomplete)", and says what was left out. Save goes to Save As, and
  replacing the file it was read from, by saving or exporting, asks first.
  Items that used to be dropped silently are now reported.
- **A STEP file's length unit is not guessed (#164).** A file that names no
  unit this version reads was taken as millimetres, so a part in inches came
  in 25.4 times too small. You are now asked which unit it is in.
- **Mass properties say how precise they are (#166).** "Exact" is gone. The
  dialog gives the estimated error, and says when the tolerance was not
  reached.
- **A STEP assembly imports on a worker (#167, #170).** Its parts are built
  and written there, with progress and Cancel, whatever the file's size. A
  failed or cancelled import leaves no files behind.
- **Undoing a constraint** leaves the drawing as saved (#165).
- **Sketch constraints that failed for no reason now solve.**
  - A constraint on an arc's start or end could only move the arc's
    centre, so most were reported over-constrained. The arc is now turned
    and sized to meet it.
  - A tangent may be picked circle first. Picked that way, or between two
    lines, or with Equal between a line and an arc, the constraint used to
    break every solve after it: moving anything, editing a value, the
    colours that show what is free. A pair that cannot be held is now
    refused, and the prompt says why; a file holding one opens without it,
    and says so.
  - Distances, equal lengths, tangents and right angles are met at any
    size. A distance of 1000, or a line tangent to a circle of radius 50,
    was often reported as failing to converge, or as inconsistent, and the
    sketch was left unsolved. A sketch drawn far from the origin, in survey
    coordinates, solves too.
- **Installed on clean machines before release.** `horizon --self-test` now
  does what a beta tester is asked to do. It models, edits, saves and reads
  back a part, sends it through STEP, places it in an assembly, and draws and
  exports a sheet; the samples must open and the catalogs load. The Release
  workflow installs each package on machines that never built it and runs
  the self-test there:
  - Linux: Ubuntu 22.04 and 24.04 and Fedora containers;
  - Windows: a silent install, then an uninstall that must leave nothing;
  - macOS 14 and 15, checking no library comes from Homebrew.
  A tag `vX.Y.Z-beta.N` makes a pre-release.
  [docs/INSTALL.md](docs/INSTALL.md) is new. [docs/BETA.md](docs/BETA.md)
  gives testers three tasks, and a Beta report issue form takes the results.
- **CI.** clang-tidy runs one file at a time, with a time limit (it hung
  for hours). A master run is no longer cancelled by the next merge
  (#162, #168).
- **STEP solids with voids are read (#177).** A `BREP_WITH_VOIDS` comes in
  as a body with a cavity, the way a Boolean leaves one, and a body with a
  cavity goes out as one `BREP_WITH_VOIDS`: it used to go out as two
  solids, which another reader takes for two bodies. A void written facing
  the wrong way, as SolidWorks does, is turned round by what it measures.
  The SolidWorks assembly in the STEP corpus now reads as OpenCASCADE reads
  it: 6 bodies, not 4.
- **Linux packages read fonts with the system's fontconfig (#182).** The
  fontconfig built into them warned about 45 times at every start on a
  newer distribution: its configuration used rules that copy did not know.
  fontconfig and FreeType now come from the system, as an AppImage expects,
  so fonts are found and drawn as the rest of the desktop's are. A
  fontconfig warning now fails the install check.
- **An IronCAD part with B-spline faces builds (#179).** 24 of its faces
  came in as one facet each, and its Imported feature failed. Its edges lie
  up to 20 micrometres off surfaces 600 mm across, which is now close
  enough on a surface that large. An edge whose curve runs past its
  vertices, as IronCAD writes a blade's, now takes only the part of the
  curve between them.
- **A spindle torus is read (#181).** A torus whose tube is wider than its
  ring, as EUCLID rounds a screw's head with, was refused, and the whole
  file with it. It is read now, and its face is cut into facets: points
  found on a surface along one of its iso-lines are only nearly in line,
  and cutting the face treats them as in line.
- **A Unigraphics assembly reads whole (#180).** It placed its parts by
  MAPPED_ITEM, which was not read, so they came in where drawn. Placements
  by MAPPED_ITEM are now read, and so are faces bounded by a point alone
  (a VERTEX_LOOP: a whole ball, a ring, a cone's apex) and surfaces swept
  along a line (SURFACE_OF_LINEAR_EXTRUSION). The Unigraphics buggy in the
  STEP corpus reads as OpenCASCADE reads it: 19 bodies, not 9.
- **A surface model's closed shells are read as solids (#178).** Creo
  writes solids as a surface model's open shells, which close: they were
  refused ("no MANIFOLD_SOLID_BREP"), and are read now, turned outward
  where they face in. Shells that do not close are said to be open
  surfaces, not solids, instead of the file being refused without a
  reason. A flat face whose edges stray off its plane (Creo's, by 0.75 mm)
  is cut into flat triangles, so the part is valid.
- **STEP exports measure as their parts to OpenCASCADE (#184).** It
  measured the exports of several corpus parts up to 1% off, for three
  reasons. A cylinder's or cone's side goes out as one face on a closed
  B-spline surface, and was cut along the first ruling of its facets found,
  not where the surface closes; OpenCASCADE, which takes a closed B-spline
  surface for open, trims such a face across that join. A side is now cut
  where its surface closes, or written on its surface cut to close where it
  is cut. A side whose facets are a grid, with rows of them between its
  rims, has no one edge from rim to rim, and went out in its facets; it is
  now cut along a line of its edges. And the check measured with
  OpenCASCADE's default, a Gauss rule of fixed points, exact on an analytic
  surface but not on a B-spline one: it put the Shapr3D lid's export 1.1%
  short, which, integrated adaptively, measures as the part. The corpus
  harness also now exports what File ▸ Export writes, the imported part's
  model, not the solids as read; holds each file to how many curved faces
  its export keeps in facets; and, when an export measures otherwise, lists
  the faces that differ.
- **DXF files read back as they were saved, and as other programs drew
  them.**
  - Reals were written to six decimals, so every ellipse saved came back an
    open polyline, said to be partial: its whole turn, 2π, read back a little
    short. Reals are now written so they read back exactly. An ellipse of a
    whole turn that another program wrote to six decimals is whole too.
  - A file of blocks nested 20,000 deep crashed the import. Blocks are
    flattened 64 deep, and an insert deeper than that is reported.
  - Anonymous blocks, such as a dynamic block's instance or an array
    (`*U1`), are read. Their inserts were reported with their block missing.
  - A layout's paper space, its border, title block and viewports, is left
    out and reported. It was drawn over the model.
  - A spline is written as the curve Horizon draws. Other programs drew it
    through its end points, a closed one open, and without its weights. A
    spline from another program that is not a uniform cubic, as most are not,
    is still drawn as one on its control points, and is now reported; one of
    degree 1 comes in as a polyline.
  - A polyline bulge too large for an arc comes in as a straight segment,
    not an arc with no centre.
- **Numbers typed with a point read the same in every language.** Under
  a German or French locale, where the C library's decimal separator is a
  comma, an expression read "1.5" as 1 and "x * 2.75" as x * 2, with no
  error; Scale's typed factor did the same. Numbers are read with a point
  whatever the locale.
- **What an expression field keeps reads back.** A plain-number variable
  given the document's unit was kept as "(count in)", a function as
  "(sqrt(2) in)" and a small number as "5.0000000000000002e-05", none of
  which the next build could read: the dialog accepted them and the feature
  failed. A unit may now follow a name or a call ("count in", "sqrt(2) cm"),
  numbers are written as plain decimals that read back exactly ("0.00005"),
  and a long sum is written as one bracket, not one per term, so it reads
  back however long it is. A variable's plain value is written the same way
  in Edit ▸ Variables.
- **A matrix of small scale has an inverse.** Inverting took any matrix
  whose determinant was under 1e-15 for singular, so a scale of a
  millionth, or an orthographic view hundreds of metres across, inverted to
  the identity. Singular is now judged against the matrix's own size.
- **Curves and surfaces differentiate exactly.** A curve's derivatives
  were finite differences, and at an end of the curve the second one was
  wrong by a factor of about a hundred thousand: a straight edge's came
  out a million. Finding the point of a curve nearest another point then
  stopped at the end for anything within 2.5% of it, so an edge's own
  endpoints could fail to lie on it, in drawings and in the mass
  properties of the part as designed. A surface's normal was good to about
  1e-7, the size of the test that decides whether a face is flat. Both are
  now worked out from the basis functions' derivatives, and the nearest
  point is refined from the two best starting points, so a point just
  before a closed curve's seam is found where it is.
- **Curves and surfaces refuse what they cannot be.** A weight of zero or
  less, a NaN in a control point, knots that go backwards or a domain of no
  length made a curve that evaluated to NaN, which spread silently; a
  surface given fewer rows of weights than of points read past the end of
  them. All are refused when the curve or surface is made, which an
  imported file's report says. Knots closer together than a ten-millionth
  are two knots, not one; an arc of any finite angle is made at once (an
  angle of 1e20 never finished); a tessellation tolerance too fine to
  count is the finest mesh, not the coarsest.
- **A block keeps everything it was made from.** A block made from a
  selection with a dimension, a leader or another block in it lost them
  when it was saved, and its file reopened marked incomplete. They are
  saved now, and so is whether each entity in a block is construction
  geometry, and its group. Files are saved as format version 30.
- **glTF exports are the right size.** glTF is in metres, and a part went
  out in millimetres: a 50 mm part opened 50 m across in other viewers. It
  now opens at its size.
- **A sheet's radii and diameters are written as its lengths are.** They
  were in millimetres to two places, whatever the dimension style said,
  and with a comma on a German system ("R12,50") beside lengths written
  with a point. They now take the style's unit and precision, and a point.
  A scale such as 2.5:1 is written with a point too.
- **A view's label keeps its letters.** A label is up to eight characters
  as it is typed, but was read back as eight bytes: "Détail-A" lost its A,
  and "断面図A" came back broken. A label is now eight characters both
  where it is typed and where it is read.
- **A drawing sheet from a newer version is refused**, as a part or a 2D
  drawing from one is, and says which version wrote it. It was read
  without a word as this version reads it, and saving it destroyed what
  the newer version had written.
- **SVG exports open whatever their text holds.** A DXF's text can hold
  control characters, which XML has none of: the SVG was not well-formed,
  and a browser showed none of it. They are left out now, and anything
  else that is not text becomes U+FFFD.
- **Damaged numbers in a STEP file or a part's cached mesh are refused.**
  A B-spline's degree of 1E300, or a mesh index of 1e300, was converted to
  an integer it does not fit, which is undefined behaviour. Such a curve
  or surface is now refused, and such a cached mesh is not used (the part
  is built instead). The native fuzz target now reads the cached mesh too.
- **Modeling fixes.**
  - Sweep and Loft take a sketch with a dimension, text or a hatch on it,
    as Extrude and Revolve do. A circle with its radius dimensioned was
    refused ("a circle cannot be joined to other curves"), and so was a
    profile with a note.
  - Draft drops the cylinders and circles a part had before it. Shelled, a
    drafted cylinder's wall was thinner at the top than at the bottom, and
    mates and the ideal mass properties saw the cylinder as it was.
  - Tangent, Distance and Angle mates on a flat face measure from its
    outside. On a box's bottom, back and left faces, an extrusion's bottom
    cap and the sides of a profile drawn clockwise they measured from the
    inside: a cylinder made tangent to a box's left face went into the box.
    A saved Distance or Angle mate on such a face now measures the other
    way.
  - A very fine chord tolerance gives the finest facets. One under about
    1e-16 of the radius gave the coarsest: a cylinder of three facets, a
    fillet of one chord.
  - Extrude through all at a slant goes through the part. It could say the
    part was not in front of the sketch, or, both ways, stop short of it.
  - A loft whose sections lie in one plane is refused, and says which: it
    made a closed shape of no volume.
  - A fillet's chord tolerance holds at an edge of any angle. Each blend was
    cut as if it turned a quarter circle; at a 45° edge it turns 135°, and
    sagged twice the tolerance.
  - A cone with a negative radius is refused, as a negative cylinder is. It
    was built with a point there, and recorded a cone with the wrong apex
    and angle.
- **A rectangle turned or mirrored keeps its shape.** Rotate, Mirror, a
  polar array and exploding a block turned two opposite corners and drew
  a box across them: a 4 x 2 rectangle turned 45 degrees came out
  1.4 x 4.2. Turned off the axes, a rectangle now becomes a closed
  polyline through its four corners; a quarter turn, or a mirror in a line
  along an axis or a diagonal, leaves it a rectangle.
- **Hatching stays inside its boundary.** A hatch line through a corner of
  the boundary counted the corner twice: it could run across a notch, or
  be left out.
- **A short arc's centre snaps.** The snap looked only at entities that
  reached the cursor, so a point beyond an entity's extent, such as the
  centre of a short arc or a block's insertion point, could not be snapped
  to.
- **Fillet and Chamfer keep the parts of the lines clicked.** Of two lines
  that cross, each kept the part nearer the crossing, whatever was
  clicked, so the lines ran away from the arc or the cut.
- **A linear dimension turned or mirrored measures the same.** A horizontal
  dimension turned a quarter read the vertical distance, 0 for a level
  edge. A quarter turn now makes it a vertical one; turned or mirrored off
  the axes, it is aligned to the turned direction.
- **A long, thin ellipse is picked where it is.** A click half a unit off
  an ellipse 200 long and 20 wide was taken to be 2.4 units off, and
  missed: it is now measured to the nearest point of the curve.
- **A line touching a circle meets it once.** Most lines that touched a
  circle were found to miss it, or to cross it twice at the same point,
  which Trim, Break, Extend and the intersection snap then used.
- **Offset takes the side of an ellipse the cursor is on.** A cursor
  beside a long, thin ellipse was taken to be inside it, and the offset
  collapsed it.
- **Dimension and leader arrows point the right way.** A linear or angular
  dimension's arrows were drawn outside its extension lines, pointing in
  (>|---|<), and a leader's away from what it points at. They now point
  out to the extension lines (|<--->|), and a leader's at what it points
  at; drawing sheets and exports show them so too. An angular dimension
  can also be picked on its extension lines, not only near its arc.
- **A cut through bodies that overlap cuts each of them.** A part's bodies
  may overlap until a Boolean combines them, but a cut, a join or an
  intersection took the whole part for one skin, and one body's faces
  inside the other for its outside: a cut through the overlap lost its
  walls and was refused, and a pocket there was lost without a word. Where
  bodies overlap, the feature's body is now combined with each of them on
  its own; a join takes in every body it reaches.
- **Bodies that meet only along an edge or at a point stay two bodies.**
  Joining two boxes that touch along an edge sewed their four faces there
  together as they were found, as often across the boxes as within one: a
  part that every check passed as one closed body, and was not. At a
  corner they shared a vertex, and the part was refused with counts "no
  solid can have". Each face is now paired with its own body's, by the way
  round the edge the material lies, and each body keeps its own vertices:
  two sound bodies, touching. A linear pattern of boxes corner to corner
  builds.
- **Bodies of different kinds measure as both.** A box primitive's faces
  are wound inward and a cylinder's outward, and a part holding one of each
  as separate bodies measured as the box less the cylinder (Mass
  Properties said 875 mm³ for a 1000 mm³ box and a 125 mm³ cylinder), and
  took the cylinder for a cavity in the box, as a STEP export would write
  it. Bodies gathered into one part, a pattern or an assembly's drawing are
  now each brought in facing out.
- **A face with a hole survives a Boolean that does not reach it.** Joined
  with, or cut by, a body whose box does not meet it, a part with a washer's
  flat face (or any face with a hole) was refused for "a face's boundary
  crosses itself": the face went to the sewer as one outline bridged out to
  the hole and back. It goes as itself, with its hole.
- **A solid that runs into itself is refused.** The geometric checks each
  looked at one face or edge at a time, so a solid whose faces pass through
  each other passed them all: a sweep along a path that crosses itself
  away from any one turn, or a shell whose cavity's faces cross. Every
  feature's result is now checked for an edge passing through a face of
  its own body, and refused with "it runs into itself: two of its faces
  cross". Bodies that overlap are not compared: a part's bodies may
  overlap until a Boolean combines them.
- **A face's holes are checked.** A hole off its face's plane, crossing
  the face's outline or another hole, or outside the face altogether
  passed every check; each is now caught, and a hole outside its face is
  refused by name.
- **A large part's faces are held to a tolerance of their size.** The
  feature gate's tolerance grows with the part, and the face checks grew it
  again with the face: a plate 100 m by 10 m and 10 mm thick was refused as
  its first feature ("a face's boundary crosses itself", its two long
  edges 10 mm apart read as one), and a face a kilometre across could be
  two metres out of flat. A face is now held to a ten-millionth of its
  size, as a small part's always were.
- **An entity's constraints go with it.** Trim, Extend, Break, Fillet,
  Chamfer, Cut, Create Block and joining polylines took an entity away and
  left its constraints behind, naming what was gone: the next Move or grip
  edit stopped part way through its solve, stayed moved with nothing to
  undo, and left the Move tool stuck in its drag. Whatever takes an entity
  away now takes its constraints with it, as Delete did, and undo brings
  them back. A constraint on an entity that is not there, as an older file
  may have, is left out of the solve.
- **Stretch on constrained geometry undoes and redoes whole.** It solved
  the constraints after each stretched entity in turn: undo left the second
  of two joined lines stretched, and redo broke the constraints. The
  stretch is now solved once, after all of it.
- **Undoing a layer's rename or removal** puts back on it an entity edited
  since by its grips or in the property panel. The entity stayed on the new
  name, or on 0, a layer that no longer existed, and could not be picked.
- **Explode undone and redone gives back the same pieces**, so a step after
  it (a Move of a piece) is redone too: it did nothing. Undone, the block is
  back where it was in the drawing order, not on top; and two references to
  one block, exploded, are two groups, not one.
- **A group made in a sketch of a reopened file is a group of its own.** The
  sketch handed out group IDs from 1 again, so the new group took the ID of
  one read from the file, and the two were selected as one.
- **Undo or redo in the middle of a drag** puts the drag back first, as
  Escape does: a grip, a Move, a Stretch, a polyline's vertex. Released
  after the undo, a grip drag recorded a step from before it, which put back
  what was undone and lost what could be redone. A tool part way through
  what it makes starts it again.
- **The sketch Extrude or Revolve makes of the drawing is a copy of it.** It
  shared the drawing's entities: moving one in the drawing changed the
  feature's profile with no rebuild, while a grip edit did not. Extruding
  the drawing unchanged again still takes that sketch, now also after the
  file is reopened.
- **Paste into another drawing brings the layers and blocks of what was
  copied.** A layer the drawing lacks is added, and so is a block, renamed
  where the drawing has a different block of that name. Pasted entities
  stayed on layers the drawing did not have, and could not be picked; a
  block reference pointed at the other drawing's block, and was lost, or
  shown as another block, when the file was read again. Undo takes it all
  away in one step.
- **A feature taken away while its edit form is open is not edited.** A
  build that finishes meanwhile can withdraw a feature just added that
  fails; the form then edited the freed feature. Linear and Circular
  Pattern and Mirror are not added when a feature checked in their form is
  gone, and say so.
- **A mate on a datum of a mirrored component** takes the datum mirrored, as
  the component's faces and edges are. It took the part's own datum, so the
  other component went where the unmirrored part would have it; Add Mate's
  list described it so too.

## Unreleased — Professional workflows, Milestone 19 (Phases 166–169)

- **Every string translated (166a).**
  - The whole interface is in German, Spanish, French, Japanese, Korean
    and Chinese: 1,107 strings each, where 18 were before.
  - They are machine translations. The catalogs mark them unreviewed, so
    Qt Linguist shows a native speaker which ones still need checking.
  - Strings that could not be translated well are fixed: a label was
    lowercased into a sentence, "Center" and "Linear" each meant two
    things, and one sentence was split in two (166c).
  - 36 main-window labels (Hole, Mirror Components, Show Exploded View
    and others) were never translated: their context was wrong. Fixed.
  - Every build checks the catalogs: each language at least 95%
    translated, placeholders and mnemonics as in the English, and no
    string in the sources missing from them.

- **Accessible names (166b).**
  - Every control a screen reader reaches has a name. The feature,
    layer, assembly and sketch lists, the constraint list, the colour
    button and the viewport had none.
  - A document tab's close button says which document it closes.
  - The names are translated with the rest of the window.
  - A test walks the whole window, and a feature form, and fails on any
    control without a name.

- **Crash reports (167).**
  - A crash in native code leaves a report on this computer: what
    happened, where, a backtrace, the version and the platform. On
    Windows a minidump goes beside it. A stack overflow is caught too.
  - At the next start, before recovery, it is offered with the log's last
    lines: save it to attach to an issue, delete it, or keep it. Nothing
    is ever sent.
  - The log is written line by line, so it holds what led up to a crash.

- **A user guide (168a).**
  - Help ▸ User Guide (F1) opens a guide in its own window, at the page
    for what you are working on: a drawing, a sketch, a part or an
    assembly.
  - It covers getting started, 2D drafting, sketches and constraints,
    parts, assemblies, drawing sheets, files and recovery, settings, and
    the keyboard shortcuts. It is part of the application, so it works
    offline.
  - Polyline Edit's A, D and C keys (add a vertex, delete one, close the
    polyline) switched to the Arc, Linear dimension and Circle tools
    instead. They now work.

- **Samples (168b).**
  - File ▸ Open Sample lists samples to open and learn from: an L-shaped
    bracket, a plate with a row of counterbored holes, a pin, an assembly
    of the plate and the pin held by mates, a drawing sheet of the bracket,
    and a 2D gasket.
  - A sample opens as a copy in "Horizon CAD Samples" in your documents,
    so you can change and save it; a copy you have changed is kept.

- **Getting started (168c).**
  - The first time Horizon CAD starts, a short tour points at each part of
    the window (the ribbon, the feature tree, the view, the properties,
    the status bar) and says what it is for. Help ▸ Getting Started shows
    it again.

- **macOS (169).**
  - Horizon CAD builds and is tested on macOS (Apple silicon) in CI.
  - A release now includes a macOS disk image. The application is a proper
    bundle, with its icon, and a document opened from the Finder or dropped
    on the Dock icon opens in it.
  - Found by the first macOS builds: the file readers used a number parser
    that Apple's C++ library does not have, and the check that judges a
    Boolean's result was wrong for very small parts and, on Apple silicon,
    for parts far from the origin. All fixed.
  - Release packages are signed when the project has the certificates:
    the Windows installer, and the macOS disk image, which is notarized
    too. Until then the release notes say which are not, and how to open
    them.

## Unreleased — Professional workflows, Milestone 18 (Phases 162–165)

- **Booleans at scale (165).**
  - A Boolean with a finely faceted round operand (a pin, a cylinder of
    thousands of facets) is about two and a half times quicker: a convex
    operand's tree is built in one pass. Results are unchanged.
  - Drilling a plate that already has many holes still slows as the holes
    add up; that needs a different Boolean core, left for later.


- **Fillets on curved faces (164).**
  - A revolve's rim can be filleted: a solid of revolution's, and a ring's
    outer rim. A revolve's flat end is now one face, holes kept, and
    Fillet keeps a face's holes.
  - A rim's fillet is the true one at every corner, so it is inscribed in
    the design's torus as a cylinder's facets are in its cylinder. Its
    bands record that one torus, and its tangent lines their circles. The
    part's measured volume is as designed.
  - A tight fillet on a coarse rim that was refused before is now made.
  - A counterbored hole's floor no longer spoils its STEP export.

- **Shell, part 2 (163).**
  - Shell hollows any single body whose faces are flat, or on cylinders,
    cones and spheres. It works with holes, bosses and curved walls, and
    opens as many faces as are checked. It used to take only a plain
    prism with one open face.
  - The part keeps its faces and their names, so a fillet or a mate on
    them still finds them. The walls inside lie on true surfaces (a
    cylinder's inside is a cylinder).
  - A shell in a file from before this is built as it was.
  - Files are saved as format version 29.

- **Mirrored components (162, part 3).**
  - Assembly ▸ Mirror Components adds each checked component's mirror
    image in a plane: its part mirrored, placed as any component is, so
    it can be mated, dragged and checked for interference.
  - The bill of materials lists a mirrored part as its own line, and STEP
    export writes it as its own part.
  - Files are saved as format version 28.

- **Hole (162, part 2).**
  - Model ▸ Hole drills a simple, counterbored or countersunk hole into a
    flat face of the part at a point: as deep as its depth (with a drill
    point, or flat), through all, or up to a parallel face.
  - Its walls are true cylinders and cones, so it goes to STEP as designed
    and a drawing draws its centre line.
  - It follows its face when the part changes, and a pattern or a mirror
    of it repeats it.
  - Files are saved as format version 27.

- **Mirror (162, part 1).**
  - Model ▸ Mirror mirrors the part in a base plane or one of its flat
    faces, and joins the image to it: a part mirrored in its own side is
    one solid twice its size. It follows the face when the part changes.
  - Checked features mirror only what they add or cut, each combined as it
    combines: a hole mirrored to the other side.
  - A mirror image faces out as the original does. Before, the kernel
    would have turned a mirrored copy inside out, and nothing noticed.
  - Files are saved as format version 26.

## Unreleased — Professional workflows, Milestone 17 (Phases 158–161)

- **Component patterns (161, part 2).**
  - Assembly ▸ Pattern Components repeats the components checked along a
    direction, or about an axis through a point, as a part's pattern
    repeats a body.
  - Each instance is a component of its own, named after its seed
    ("bolt (2)"): it can be clicked, is checked for interference, is
    counted in the bill of materials, and is drawn and exported.
  - The instances are placed from their seeds, and follow them when they
    are moved, dragged or mated. An instance isn't moved, turned,
    suppressed or mated on its own; the status bar says to edit the
    pattern or its seed.
  - Removing an instance leaves its number out of the pattern. Edit
    Component Pattern changes the count, the spacing or which are left
    out, and the tree lists the patterns.

- **Exploded views (161, part 1).**
  - Assembly ▸ Explode Components moves the components checked along an
    axis, as a step of a named exploded view, and shows it. Steps add up.
  - Show Exploded View shows one, or none. A view changes only how the
    assembly is drawn: nothing is placed there, and the mates and the
    file keep where each component is.
  - While a view is shown, nothing is dragged.
  - Files are saved as format version 25, with the views and patterns.
  - Mirrored components move to Phase 162, which brings the mirrored body
    they need.

- **More to mate (160).**
  - Add Mate takes clicked edges as well as faces, and lists each
    component's straight and round edges and its part's datum planes, axes
    and points.
  - Spheres and cones can be mated.
  - Mates relate the pairs that make sense: a point on a plane, a line in a
    plane, collinear lines, concentric spheres. A pair a mate type doesn't
    relate is refused, and the message says why.
  - A Distance or Angle mate can be held between limits and is free within
    them. Edit Mate changes the limits, and the tree shows them.
  - An angle held at 0 or 180 degrees now solves.
  - A frustum's ideal cone was wrong. Now it's right, so a frustum goes to
    STEP as designed: 3 faces, not 34.
  - A file with a mate type this build doesn't know leaves that mate out
    and says so; it used to be read as Coincident.
  - Files are saved as format version 24.

- **Subassemblies (159).**
  - Insert Component takes an assembly: it's placed whole, and its faces
    can be mated.
  - An assembly placed inside itself, at any depth, is refused, and the
    message names the chain.
  - The assembly tree lists a subassembly's own components under it.
  - The Bill of Materials shows the top level, an indented list (2.1,
    2.2...), or every part with its quantities multiplied through.
  - Interference, drawings and STEP export take subassemblies too; STEP
    places their parts in one level.
  - A part changed deep inside, or the subassembly saved, updates every
    assembly it's in.
  - Files are saved as format version 23.

- **The triad (158, part 2).**
  - A component chosen in an assembly shows a triad: an arrow along each of
    its axes, and a ring about each.
  - Drag an arrow to move the component along that axis only, or a ring to
    turn it about that axis through its middle. The mates are solved as it
    moves, as for a free drag.

- **Drag with the mates (158, part 1).**
  - In an assembly, drag a component in the view: it goes where the cursor
    takes it, and its mates are solved as it moves.
  - Where the mates can't follow (a lid pulled up off its base), it slides
    as far as they let it.
  - A component held by a Fixed mate isn't dragged, and the status bar says
    why.
  - Release is one undo step. Escape puts everything back. A click without
    moving still selects the component.

## Unreleased — Professional workflows, Milestone 16 (Phases 154–157)

- **Extrude up to a face (157, part 3).**
  - Extrude's "Goes" has "Up to a face": the extrusion goes as far as a
    flat face of the part parallel to the sketch, wherever the part puts
    that face. A hole cut from the top face up to the bottom face stays a
    through hole when the part is made taller.
  - Edit Feature shows the face and can change it.
  - A face at a slant is refused, and the message says so.
  - Files are saved as format version 22.

- **Part edges projected into a sketch; construction geometry (157, part 2).**
  - Model ▸ Project Edges draws the part's chosen edges into the sketch
    being edited: a line, a circle or arc when seen square on, otherwise a
    polyline.
  - Each follows its edge: when the part changes, it is drawn again where
    the edge now is. The constraint solver never moves it, so lines tied
    to it move to it.
  - Model ▸ Construction makes the selected sketch entities construction
    geometry, drawn dashed and never part of a profile, or makes them part
    of the profile again.
  - Files are saved as format version 21.

- **Sketches that follow their face (157, part 1).**
  - A sketch made with Sketch on a Face now follows that face when the part
    changes. Make the box taller, and the sketch on its top, with the boss
    drawn there, goes up with it; undo brings both back exactly.
  - An extrusion's direction and a revolve's axis move with their sketch.
  - If the face is gone, or is no longer flat, the feature made from the
    sketch fails, and says which sketch and which face.
  - The sketch list marks a sketch that is on a face.
  - Files are saved as format version 20, which older builds refuse to
    open, since they would build a different part.

- **Configurations (156).**
  - Edit ▸ Configurations keeps a design table: each configuration gives
    some variables other values ("Thin": wall = 1 mm; "Thick": wall = 5 mm).
  - Choose a configuration above the feature tree, and the part and its
    constraints are built in it. Choose none, and it is built as the part
    itself, since no configuration writes its values into the variables.
  - Each choice is one undo step, and the table is saved with the part.

- **Variables (155, part 1).**
  - Edit ▸ Variables keeps a document's named values: "wall" = "3 mm",
    "width" = "10 * wall", "count" = "4".
  - Each value is worked out as it is typed.
  - A bad name, an expression that depends on itself, or one that measures
    nothing ("2 mm + 1") is refused, with the reason.
  - Expressions take units (mm, cm, m, in, ft, deg, rad), and a length is
    only added to a length.
- **Feature sizes as expressions (155, part 2).**
  - In Edit Feature, a length or an angle can be "=wall * 2". It is worked
    out every time the part is built, so changing a variable changes the
    part.
  - A plain number is kept in the unit it was typed in ("wall + 1" typed in
    inches is kept as "wall + 1 in"), so changing the document's unit
    changes nothing.
  - An expression that can't be worked out fails its feature, with the
    reason.
  - Files keep the value beside the expression, and an older version reads
    the value.

- **Document units (154, part 1).**
  - Each part, drawing, sheet and assembly has its own unit: millimetres,
    centimetres, metres, inches or feet. It is saved with the file and set
    with Edit ▸ Document Units, which you can undo.
  - The model itself stays in millimetres, so changing the unit changes
    nothing modelled.
  - A new document takes the unit set in Preferences. Files saved before
    this open in millimetres.
  - The cursor coordinates, Measure Distance, Area and Angle, Mass
    Properties, mate distances and interference volumes are all shown in
    the document's unit. Mass Properties used to show millimetres whatever
    the unit.
- **Fields that take units (154, part 2).**
  - Every length field shows the document's unit: feature dialogs, Edit
    Feature, assembly moves and mates, the property panel, arrays and
    constraint values.
  - Each accepts a value typed in any unit: "2 in", "50.8 mm", "1' 6\"",
    "3/4 in". A bare number is in the document's unit.
  - Angle fields show degrees and also accept "0.5 rad".
  - Add Mate has its own distance and angle fields. One field used to
    serve both.
- **Typing in the view takes units (154, part 3).**
  - A typed point may give its unit: "2in,3in", "@50 mm<30",
    "@1' 6\",0", "@1<0.5 rad".
  - So may a fillet or chamfer size ("1 cm"), and Rotate's typed angle
    ("0.5 rad").
  - The prompts show the unit a bare number is in: "Point (in): 2,3",
    "[radius=0.75 mm]".

## Unreleased — Professional workflows, Milestone 15 (Phases 151–153) — complete

- **STEP export as designed (151).**
  - A cylinder now reaches another CAD system as a cylinder. Its side is one
    face on the cylinder, its rims circles. It used to be a 34-faced prism.
  - Bosses, holes and extrusions go out the same way.
  - Faces that cannot yet (spheres, cone tips) go out as facets, and the
    export says which and why.
- **STEP import of trimmed curved faces (152).** A curved face from another
  CAD system is built on its surface whatever its outline: a cylinder cut on
  a slant, a side with a pocket or a hole in it. Such faces used to come in
  as one flat facet, and measured wrong.
- **STEP assemblies (153).**
  - An assembly from another CAD system comes in with each part where the
    assembly puts it, and as many times as it uses it. Every part used to
    come in once, where it was drawn, whatever the assembly said.
  - File ▸ Import ▸ STEP as an Assembly keeps it as an assembly: each part
    a part file, in a folder beside it, and the assembly opened.
  - An assembly exports to STEP as an assembly: each part once, and each
    component a use of it where it is placed. It could not be exported.
- **Moved parts keep their curved faces whole.** A part moved, patterned
  or placed in an assembly had each facet of a curved face on a surface of
  its own.

## Unreleased — Professional workflows, Milestones 13–14 (Phases 145–150)

- **The Linux build opens a window (145).** It was built with a Qt that had
  no platform plugin and no font engine: every headless test passed, and the
  application could not start. Qt is now built with FreeType, HarfBuzz and,
  on Linux, fontconfig and xcb. The release starts the application with
  `horizon --self-test` before packaging it.
- **`horizon --self-test`** checks that the window opens and the viewport
  draws, and says what it found.
- **Polyline Edit's Join** no longer leaves a segment of no length where
  the two polylines met.
- **Tab cycles the kind of dimension** being placed (horizontal, vertical,
  aligned; radius or diameter), as the tools always meant it to. The view
  no longer loses the keyboard to it.
- **Clean drawing views (147).** A drawing of a part no longer draws the
  seams between a curved face's facets. It draws a curved face's outline as
  its silhouette, a rim on its circle, and marks where a fillet meets a face
  as a tangent edge. Views of finely faceted parts are drawn up to 40 times
  faster. The Front view now looks from the front: it showed the part from
  behind, mirrored.
- **The assembly commands are their own workbench (146).** They moved out
  of the 5,600-line main window into `AssemblyWorkbench`. It reaches the
  window through a narrow `WorkbenchHost` and is tested without one. No
  behaviour changes. The part commands follow.
- **CI now runs what it claimed to.** It ran no window test (181), none in
  the Linux Release job, and no OpenGL test. All of them run now, each job
  counts what it ran, and coverage floors hold.
- **Drawing sheets (148).**
  - Drawing ▸ New Drawing from Part opens a tab with the part's four
    standard views on paper, at the largest standard scale that fits, with
    a border and a title block.
  - Save it as a `.hzdwg`. It names the part, so it opens again drawn from
    the part as it is then.
  - Set the title block, the paper and the scale in forms.
  - An open sheet is drawn again when its part is saved, or changed by
    another program.
  - PDF and SVG export of a sheet start on its paper at 1:1.
  - A view drawn at a scale states its lengths at 1:1.
- **Sections and details on a sheet (149).**
  - Drawing ▸ Add Section View cuts through a view where you say. The
    section is hatched, captioned "SECTION A-A", and its cut is drawn on the
    view with arrows and letters.
  - Drawing ▸ Add Detail View: click the centre and the radius on a view.
    The detail is circled there and drawn larger, at a standard scale.
  - New views go where the sheet has room. Move View moves one by two
    clicks. Remove View removes one, with the views taken from it.
  - Choosing another scale keeps the sections and details.
- **Dimensions and centre lines on a sheet (149).**
  - Drawing ▸ Add Dimension: click edges to dimension them. You get a
    circle's diameter, an arc's radius, or an edge's length, stated at full
    size.
  - They are measured from the part each time the sheet is drawn. When
    the part changes, they change with it. One whose edge is gone is said.
  - A partly hidden edge is dimensioned end to end. The dimension used to
    cover only its first visible run.
  - Holes and bosses get centre lines: a cross seen end-on, the axis seen
    side-on.
  - Drawing ▸ View Properties shows or leaves out each view's hidden edges,
    tangent edges and centre lines.
- **Notes stay on a sheet, and with their view (150).**
  - What you draw on a drawing sheet (notes, lines, your own layers and
    the dimension style) is saved with it. It used to last only for the
    session.
  - A note drawn in a view moves with the view: when you move the view,
    when you change the scale or paper, and when the part changes size.
- **Assembly drawings (150).**
  - Drawing ▸ New Drawing from Part or Assembly draws an assembly: its
    components together, a numbered balloon on each part, and a parts list
    above the title block counting them.
  - It is drawn again when the assembly or any of its parts changes.
## Unreleased — Product completeness, Milestone 12 (Phases 143–144)

- **Placing components (143).**
  - An Assembly menu, and an assembly tree beside the feature tree, listing
    the components and mates.
    - From the tree: remove, suppress, rename; edit a mate's distance or
      angle, or remove it.
    - Removing a component takes its mates with it. A mate left behind made
      every later move fail.
  - Move and Rotate Component, each one undo step, with the mates solved
    again. A component held by a Fixed mate stays put, and says so.
  - A component is placed beside the others when inserted, not on top of
    them at the origin.
  - A component can be clicked as soon as it is inserted. Add Mate lists
    each face once, said by what it is, and takes the faces clicked. A
    clicked cylinder's side used to be matched to whichever of its facets
    came first.

- **Living assemblies (144).**
  - A part saved in its tab, or changed on disk by another program, shows
    changed in every open assembly that places it. The mates are solved
    again, so what sits on it moves with it. Before, an assembly showed a
    part as it was when the assembly opened it.
  - A part edited in its tab and closed without saving leaves the
    assemblies as its file is. Its unsaved edits used to stay in the
    components that shared its document.
  - An undo in an assembly keeps the parts as they are now, and only puts
    back where they were.
  - A part or drawing open in a tab and changed by another program is read
    again. If it has unsaved changes, you are asked first, and keeping them
    is the default.
  - Open Part opens the clicked or chosen component's part in its tab.
  - Bill of Materials lists each part with its count and exports CSV. A
    file spelled two ways is one line.

## Unreleased — Product completeness, Milestone 11 (Phases 139–142)

- **Stable names (139).**
  - A fillet, chamfer or mate stays on its edge or face through edits
    elsewhere.
    - Two boxes in one part no longer share names.
    - A fillet or chamfer leaves the names of other edges as they were, so
      a second fillet finds its edge.
    - Revolve, Sweep and Loft faces are named after the profile element
      they come from, and keep their names when the facet count changes.
  - A curve is one edge and a curved face one face. Clicking a cylinder's
    rim picks the whole rim, and filleting it rounds all of it. The edge
    and face lists show one row for each, and no hidden seams.
    - A rounded or chamfered rim is one face, and a cylinder a cut parts
      in two is still one side.
  - Documents saved before keep their names. A document saved now needs
    this version or later (format 19).

- **Fillet and chamfer at any angle (140).**
  - Fillet and chamfer work on edges between flat faces at any angle, where
    only square corners worked. On a concave (inside) edge they add
    material. The volumes are exact.
  - A fillet or chamfer that ends on a slanted face now meets it. The
    chamfer was refused there, and the fillet built a face that was not
    flat.
  - A part made of several bodies can be filleted; it failed. Chamfers
    already worked.
  - A three-edge corner that is not square, or a chain of fillets across
    edges at different angles, is refused with the reason.

- **Curved faces measured as curved (141).**
  - Mass Properties reports the part as modelled, which is its facets and
    what Booleans and export use, and as designed. The designed values
    measure each face on the curved surface it approximates. A 32-sided
    cylinder read 0.6 % light; now the cylinder is exact.
    - A cylinder, cone, sphere, torus, revolve and filleted box match their
      closed forms to 1e-9.
    - Where a face has no curved surface recorded (a mesh), or two faces'
      surfaces do not meet, the dialog says so.
    - A large part is measured in the background, and closing the dialog
      stops it.
  - STEP cones, spheres and tori are read; they were refused. A cone's
    angle in degrees is read as degrees.
  - An imported cylinder's caps, each bounded by one circle, had no
    polygon, so its volume and Booleans were wrong. Imported curved faces
    are now built in facets that record their surface, like the kernel's
    own.

- **Boolean robustness (142).**
  - A Boolean either gives a valid solid that conserves volume or says why
    it cannot. Tests cover random placements, parts a million millimetres
    from the origin, very small and very large parts, and faces in exact
    contact.
    - Far from the origin, a Boolean could turn a part inside out:
      Subtract gave the intersection.
    - A very small part's Boolean could fail to join up.
  - Tolerances scale with the parts.
  - A Boolean on a finely faceted part no longer risks overflowing the
    stack.
  - A face cut by more than 60 holes is put back together, where it was
    left in hundreds of fragments.

## Unreleased — Product completeness, Milestone 10 (Phases 136–138)

- **A 2D view that scales (136).**
  - Large drawings pan and zoom without rebuilding anything. What is drawn
    is built once and kept until the drawing changes. It is drawn in one
    batch per colour and line style, circles and arcs included, and only
    the part in view is drawn.
    - Measured on 140,000 entities in a debug build: a frame that only moves
      the view took 0.37 s to prepare, and now takes 0.08 ms.
  - Text over the view is painted again only when it changes.
  - Fixed:
    - The grid could hide the drawing. Lines on the drawing plane lost to
      the grid wherever its lines were close together; on Linux with NVIDIA,
      everywhere. The axis indicator in the corner shows again for the same
      reason.
    - Text over the view was drawn upside down, mirrored across the view
      from what it labels, and the view cube and view name were upside down
      at the bottom.
    - Stretch undid itself as it was made; the stretch showed only after an
      undo and a redo.
    - Choosing another tool in the middle of a drag left what was dragged
      moved, with nothing to undo it.

- **The window stays free (137).**
  - Adding a feature builds the part once, and on a worker when builds are
    slow. It was built twice, the first time always while the window
    waited. A feature that fails, such as a cut that would leave nothing, is
    still refused and leaves nothing to undo or redo.
  - A part you open is built in the background, so a large part no longer
    freezes the window as it opens.
  - A part or DXF file of 1 MB or more is read in the background, and its
    tab appears when it has been read.
  - Opening or closing a sketch, or switching tabs, no longer tessellates
    the part again.

- **Bounded memory (138).**
  - Large constrained sketches stay responsive. The analysis behind the
    constraint colours took 33 s after every edit of a 400-line chain (in
    a debug build), and now takes 7 ms. It no longer runs while the view is
    drawn.
  - The constraint colours are per cluster. An over-constrained corner no
    longer turns the whole sketch red, and a free one no longer turns it all
    green.
  - Preferences ▸ Undo steps limits the history each document keeps
    (default 1,000).
  - A move in a constrained sketch keeps, for undo, only what the solve
    moved. It kept two copies of every constrained entity.
  - Every instance of a part in an assembly shares one mesh, and the GPU
    holds it once. A part opened only for an assembly is released when no
    component uses it.

## Unreleased — Product completeness, Milestone 9 (Phases 131–135)

- **Sketches on planes (131).**
  - Model ▸ New Sketch makes a sketch on the XY, XZ or YZ plane, on a flat
    face of the part, or on a datum plane. While you edit it, the view looks
    straight at it and every drawing tool draws into it, in its own
    coordinates. Model ▸ Finish Sketch, or Extrude or Revolve, ends it.
  - The feature tree lists the sketches: double-click one to edit it again.
    The one chosen there is what Extrude and Revolve use.
  - A profile can have holes, and several separate regions. A plate with
    holes extrudes in one step, and a revolve's section can have a window
    in it.
  - Text, dimensions and hatches in a sketch or drawing no longer stop
    Extrude; they are notes, not part of the shape.
  - Revolve turns about the sketch's own vertical or horizontal axis. It
    was always the world's Y.
  - Sketches are saved with their constraints; they were lost. Documents no
    longer carry an empty "Default Sketch", and scripts see no sketches in a
    new document (`sketch_count()` is 0, not 1).
  - Renaming or removing a layer reaches entities in every sketch.
  - Shell's face list named faces by their inside: "facing up" was the
    bottom. It opened the wrong face of any part not the same both ways.
- **Picking in 3D (132).**
  - Click a face or an edge of the part to choose it, and Shift-click to
    add or take one away. What the cursor is over is highlighted as you
    move.
  - Fillet, Chamfer and Shell start with what you clicked. New Sketch on a
    Face uses the face you clicked. Add Mate starts from faces clicked on
    two components.
  - The part now shows its own edges, not every triangle's, and a cylinder
    no longer shows a line between every facet.
- **The missing commands (133).**
  - Model ▸ Loft… and Sweep…, and Model ▸ Datum ▸ Plane, Axis and Point.
    Datums are drawn, and sketches can go on datum planes.
  - When a loft or sweep fails, you are told why: which section has too few
    corners, or where the path turns too tightly.
  - Editing a feature shows angles in degrees (a full revolve used to show
    as 6.2832), counts as whole numbers, and labels in words. Directions and
    axes can be changed too: an extrusion reversed, a revolve's axis moved,
    or along the face or edge you clicked.
  - Roll Back to Here and Roll Forward in the feature tree. Each is one undo
    step, and a saved part keeps where it was rolled back to.
- **Extrude and pattern options (134).**
  - Extrude goes to a distance, both ways (half each), through all of the
    part, or through all both ways, and can be reversed.
  - A pattern can repeat chosen features (a hole, a boss) rather than the
    whole part.
  - Primitives are placed: a base point and the way their axis points,
    both editable afterwards. They always stood at the origin.
- **Finding and seeing the part (135).**
  - Every modelling command is in the Model menu, so Ctrl+K finds it:
    primitives, Extrude, Revolve, the booleans, Fillet, Chamfer, Shell,
    Draft and the patterns were on the ribbon only. Extrude, Revolve,
    Fillet, Chamfer, Shell and Mass Properties have Ctrl+Shift shortcuts
    (E, R, F, C, H, M). The 2D Fillet and Chamfer say "(2D)".
  - Fit All frames the part. It looked only at the drawing, so a solid with
    no drawing was left out of view. In a narrow window it no longer cuts
    the part off at the sides.
  - View ▸ Orthographic, which stays orthographic when the window is
    resized, and Back, Bottom and Left views.
  - View ▸ Display: shaded, shaded with edges, or wireframe.
  - View ▸ Section Plane… cuts the view across X, Y or Z at an offset,
    edges included.
  - Model ▸ Mass Properties… gives the volume, surface area, centre of mass
    and inertia, and the mass for a chosen material.

## Unreleased — Product completeness, Milestone 8 (Phases 127–130)

- **Drawings to PDF and SVG (127).**
  - File ▸ Export ▸ PDF… and SVG… plot the drawing on a chosen paper and
    orientation, fitted or at a scale from 1:200 to 10:1, with line weights
    in millimetres, dash patterns, and text at its height. White lines,
    drawn on the dark screen, plot black; or everything can plot black. If
    the drawing does not fit the paper at the scale chosen, you are told
    before anything is cut off. Printing waits on adding Qt's print support.
  - Blocks now draw everything they hold, on screen too: text, hatches,
    dimensions and blocks inside blocks were left out.
  - Mirroring a block reference mirrors it. It was turned half round
    instead, so a door mirrored to swing the other way could come out
    unchanged. The mirror is kept in saved drawings and in DXF, where a
    mirrored INSERT now comes in as a block reference rather than exploded.
    Explode puts the pieces where the mirrored block drew them.
  - A block scaled by a negative number draws its arcs and text turned with
    it; they kept their angles.
  - Mirrored text reads left to right over the place its mirror image
    covers. It came out upside down, on the wrong side of its point.
- **Drawing to exact sizes (128).**
  - While a drawing tool waits for a point, type one and press Enter:
    `x,y`; `@dx,dy` from the last point; `@length<angle`; or a length alone,
    which goes toward the cursor. The status bar shows what is typed, and
    says why when it is not a point. Escape drops the typing, then the tool.
    Line, polyline, rectangle, circle, arc, ellipse and spline take them.
  - The line tool chains: each line starts where the last ended, until Enter
    or Escape.
  - Object snap (F3), grid snap (F9), ortho (F8) and polar tracking (F10)
    can be switched on and off, from Tools ▸ Drafting Aids or the status bar,
    and are kept between sessions. The status bar used to say "SNAP GRID"
    whatever was on.
  - A selected line's ends, length and angle, a circle's centre and radius,
    and an arc's centre, radius and angles can be typed into the property
    panel. Each is one undo step.
  - Selecting one ellipse (or text, spline or hatch) after another pushed
    "edits" of it onto the undo stack and marked the drawing modified. It no
    longer does.
  - Choosing a tool from the ribbon now puts the keyboard on the drawing, so
    typing reaches the tool.

- **Dimensions and text (129).**
  - Dimension ▸ Style… edits the dimension style: text height, arrow size
    and angle, extension gap and overshoot, decimal places, and the unit
    dimensions are shown in (mm, cm, m, in or ft), with or without it
    ("25.40 mm", `1.00"`). The model stays in millimetres. It is one undo
    step, and it is saved with the drawing. The style could not be changed
    before.
  - Dimension ▸ Continue goes on from the last horizontal or vertical
    dimension, each new one starting where the one before ended. Dimension ▸
    Baseline measures each from the first one's first point, a step further
    out. Enter picks another dimension to go on from.
  - The linear dimension takes typed points.
  - Text can have several lines: the text tool asks for them, the property
    panel edits them (the edit is taken when you leave the field), and they
    draw, select, plot and export one below the other.
  - A text of several lines is saved to DXF as one MTEXT and read back as one
    text. An MTEXT from another program comes in as one text too, unless its
    lines are spaced other than usual; then it is still one text per line,
    grouped.

- **Layers and blocks (130).**
  - Layers can be renamed from the layer panel. Everything on the layer,
    inside blocks too, goes with it, as does the current layer. A layer's
    line weight can be set by double-clicking its Width.
  - Create Block asks for the base point, offering the centre of the
    selection. Undoing it puts the entities back where they were in the
    drawing order (they went to the end), and redoing it brings back the
    same block reference rather than a new one.
  - The README's feature list claimed a few things the product does not do
    (custom hatch patterns, the system clipboard, a dimension style editor,
    shortcuts for every tool). It now says what it does.

## Unreleased — Product completeness, Milestone 7 (Phases 122–126)

The [product-completeness roadmap](docs/superpowers/specs/2026-09-24-product-completeness-roadmap.md)
continues from a fresh audit after Phase 121.

- **Crashes and hangs in 2D (122).**
  - Starting Insert Block while it was already active destroyed the running
    tool and then called it. It no longer does.
  - Removing an entity rebuilt the whole spatial index, so undoing a large
    DXF import could take minutes, and deleting a big selection seconds.
    Entities are now removed from the index in place.
  - Undoing a deletion put the entities back at the end of the drawing,
    drawn over everything else. They now go back where they were.
  - Finding an entity by its id meant scanning the whole drawing. Box
    selection, the grips drawn every frame, most editing commands and
    snapping did it once per entity. It is now a direct lookup.
  - Changing a text's height, content or alignment, closing a spline, or
    changing an ellipse left picking and box selection working from the old
    outline.
- **Operations that gave a wrong part without saying so (123).**
  - Shell rebuilt the part as a new cup made from two of its faces. Every
    hole, boss or pocket was dropped, and only the first of several open
    faces was used. It now hollows only a plain prism (two caps and straight
    sides) and refuses anything else, with the reason.
  - Shell, Draft and Chamfer decided which side was inside by looking at a
    centroid, which is wrong on L-shaped and other non-convex parts: a
    shelled L broke through its own wall. They now use the direction the
    faces are wound in.
  - When one feature failed, the whole part disappeared, and the window
    rebuilt the failing model on every redraw. The part now stays as it was
    before the failing feature, which is marked, and is rebuilt only when
    something changes.
  - Saving a part while it was being rebuilt in the background wrote the
    mesh of the part before the last change into the file, and assemblies
    loading it lightweight showed that. Save now builds the part first.
  - The surface area of non-convex faces was too high: a U-shaped cap
    counted 116 instead of 52.
  - Every three-edge fillet corner carried a whole sphere, which STL and
    glTF exports wrote out. They now write the corner alone.
- **Files that came in wrong, or could not be opened at all (124).**
  - A DXF hatch with islands, or one bounded by arcs, came in as one garbled
    outline: every coordinate in it, the islands' and the seed points'
    included, was read as a single polygon. Its boundary is now read path by
    path; the outer one is kept, arcs and curves are followed, and any
    islands are reported. A spline edge's fit data no longer ends its path.
  - A DXF of blocks inserting blocks, ten at a time and a few levels deep,
    could ask for a hundred million entities from a few kilobytes and run
    out of memory. Flattening now stops after 2,000,000 placements and says
    so, counting blocks within blocks as well as what they place.
  - DXF lineweights were written as any number (a width of 1.5 as 150),
    which strict readers reject. They are now the nearest of the 24 values
    DXF allows (never the hairline 0, which reads back as no width), and
    layers carry their widths too.
  - A native file holding two entities with the same ID made one of them
    impossible to select or delete. The second is now given a new ID that
    no other entity in the file holds, and the report says so.
- **Background work that did not stop, and failures nobody saw (125).**
  - Cancel did not stop a STEP import or an interference check running in
    the background: they ran to the end, and quitting waited for them. Both
    now stop.
  - If the system could not start a thread for background work, the work
    was never done and was waited for forever, along with every rebuild
    after it. It is now done in the foreground instead.
  - An autosave that could not be written (a full disk, a folder that is
    not writable), or could not start at all, was recorded only in the log.
    The status bar now says so until autosave works again.
  - A recovered document that crashed Horizon CAD was offered again at
    every start, with Recover as the default. When a document's recovery
    was followed by another crash, Recover is no longer the default and the
    message says why.
  - Recovered documents were not autosaved until the next autosave, and the
    crashed session's copies were deleted at once, so a crash in between
    lost them. They are now saved in the new session first.
  - On a graphics driver older than OpenGL 3.3, the viewport reported the
    problem and then made OpenGL 3 calls anyway. It now only clears the
    background.
  - A fillet radius or chamfer distance typed as "1.2.3" was taken as 1.2,
    and one typed as "." was dropped without a word. Both are now refused,
    and the prompt says so. The fillet prompt now shows the radius.
  - Seven empty `catch (...)` blocks that swallowed errors are gone.
- **A safety net that catches (126).**
  - CI runs the tests under ThreadSanitizer, now that models rebuild on a
    worker while the window is being edited.
  - CI measures line coverage and shows it by module in each run's summary.
  - CI fuzzes every reader of untrusted input with libFuzzer, a minute each,
    where it only replayed the seed files before. New fuzz targets cover the
    binary part format, plugin manifests, and the PDM's revision archive and
    check-out locks.
  - The Windows build counts its /W4 warnings, by code, in each run.
  - Packages must carry the translations. They were compiled only when Qt's
    own Linguist tools were found, which the release build never had; now
    any lrelease will do, a package build without one fails, and every
    build checks the catalogs are where the application looks for them.
  - The vcpkg cache is kept when a later step fails, so the next run does not
    rebuild Qt. Every job has a time limit, tests run in parallel, and the
    workflow can only read the repository.

## Unreleased — Production readiness, Milestone 6 (Phases 119–121)

- **The vault could give one document to two users, and lose a history
  (119).**
  - A check-out rewrote a shared lock file, so two users checking out at the
    same moment were both given the lock. Each lock is now a file of its own,
    created exclusively, and exactly one user wins.
  - A lock file that could not be read made every document look free. A
    revision archive that could not be read looked empty, and the next
    commit wrote over its history. Both now fail closed: an unreadable lock
    counts as held, and an unreadable archive refuses commits.
  - Revisions are hashed with SHA-256, and content is checked against its
    hash whenever it is read, pushed or fetched. Archives written with the
    old FNV-1a hash still load, verify and sync.
  - A second handle on an archive appends after the first's commit instead
    of overwriting it.
- **A script could reach a document after it was gone (120).**
  - The `doc` a script was given stayed in the interpreter after its run,
    pointing at a document the caller might already have destroyed. It is
    now removed when the run ends, and any copy the script kept raises an
    error if used later.
  - Scripting is off by default (`HZ_ENABLE_SCRIPTING`), because nothing
    sandboxes a script.
  - A plugin is checked again when it is loaded, not only when it is found.
    One that changed since the user enabled it, such as by adding a
    permission, has to be enabled again.
- **G-code that could hurt a machine, and FEA that analysed the wrong shape
  (121).**
  - A program now starts from a known state, loads its tool, and starts the
    spindle before it moves. Its first rapid climbs before it crosses. Every
    later rapid climbs before it crosses, or crosses before it descends, so
    none moves diagonally through the part. It stops the spindle at the end.
  - A program that could rapid through the cut, cut with the spindle
    stopped, or carries a feed of zero or a number that is not finite is
    refused, with the reason. So are toolpath parameters that would make one.
  - The analyses meshed a solid's bounding box, so a cylinder was analysed
    as the bar around it. They now refuse any solid that is not an
    axis-aligned box, and say why.
  - The maturity table in the README says which modules the application
    can reach.

## Unreleased — Production readiness, Milestone 5 (Phases 115–118)

- **The version was not one number, and the installer was never configured
  (115).**
  - The version is now set only in `project()`. It reaches the code through
    a generated header (the About box, `--version`, the log) and the
    installer through CPack.
  - The source revision is kept current on every build.
  - `cmake/CPack.cmake` shadowed CMake's own CPack module, so
    `include(CPack)` never wrote an installer configuration. The settings
    are now `CPackSettings.cmake`, included first.
  - The CHANGELOG's "1.0.0" is now 0.1.0, the version the code has always
    had.
- **A package that installs like an application (116).**
  - Horizon CAD has an icon: on the window, the executable, the installer
    and the Linux desktop.
  - On Linux it has a desktop entry, AppStream metadata and MIME types for
    its files.
  - A package now carries its translations, its licence, the third-party
    notices and the licence text of every library in it; on Windows, the Qt
    runtime too.
  - A script builds an AppImage with linuxdeploy.
  - A test installs the build and checks what a package would hold.
- **A release pipeline, and CI that no longer rebuilds Qt every time
  (117).**
  - The vcpkg binary cache restored nothing. It now keeps built packages
    between runs.
  - CI adds a Linux Release build with `-Werror`. It turned up a GCC false
    positive, now avoided.
  - A tag `vX.Y.Z` builds, tests and packages Windows and Linux (installer,
    AppImage and tarball), with SHA-256 checksums, into a draft release.
  - Dependabot keeps the workflows' actions current.
  - `docs/RELEASING.md` says how to cut a release.
- **How to take part (118).**
  - A security policy: vulnerabilities are reported privately, and the
    policy says that scripts and plugins are not sandboxed.
  - A code of conduct, the Contributor Covenant.
  - Issue forms for bugs and feature requests, and a pull request template
    with the CI gates as a checklist.
  - CONTRIBUTING describes the current build, tool API and tests, and how to
    pass every CI gate locally.
  - The licence is the GNU GPL v3 or later. `LICENSE` held only a fragment
    of it and now holds the full text; the README said MIT and now states
    the GPL. The About box and the Linux desktop metadata say so too.

## Unreleased — Production readiness, Milestone 4 (Phases 111–114)

- **Ten common shortcuts did nothing (111).** Ctrl+Z, Ctrl+Y, Ctrl+S,
  Ctrl+O, Ctrl+N, Ctrl+C, Ctrl+V, Ctrl+D, Ctrl+G and Ctrl+Shift+G were each
  bound twice, once to the menu and once to the ribbon, which Qt treats as
  ambiguous and ignores. Each is now one action, and a test checks every
  shortcut in the window.
- **The application forgot everything between sessions (111):**
  - File ▸ Open Recent lists the ten newest files;
  - the window's size and dock layout are kept;
  - Edit ▸ Preferences sets:
    - the autosave interval;
    - the language;
    - the grid snap spacing;
    - the snap reach;
    - the unit coordinates and measurements are shown in.
  - Help ▸ About shows the version, revision and build.
  - `horizon file...` opens files from the command line.
  - View reaches every dock.
- **Every command is exercised (112).** A smoke test triggers each of the
  window's 166 commands on an empty drawing, part and assembly, and on a
  selection, dismissing whatever dialog it opens. The drawing tools are
  tested through the viewport's own mouse handling: draw, select, delete,
  undo.
- **The viewport leaked GPU memory and did per-frame work it did not need
  (113).**
  - Every model change left the previous model's meshes on the GPU.
  - The constraint solver ran on every mouse move.
  - A picking pass that nothing read was drawn every frame.
  - On a high-DPI screen, dimension text was drawn at half resolution and
    scaled up.

  All four are fixed.
- **Long work froze the window (114).**
  - A model rebuild that takes seconds, such as a Boolean on a finely
    faceted part, used to freeze the window after every edit. It now runs
    on a worker thread, with a progress bar and a Cancel button, and its
    result is used only if the part has not changed meanwhile.
  - Large STEP imports and interference checks also run in the background.
  - Every ID counter is now atomic, so objects made on two threads never
    share an ID.

## Unreleased — Production readiness, Milestone 3 (Phases 107–110)

- **2D snapping and picking depended on zoom, and ignored hidden layers (110).**
  - Snapping reached a fixed 0.5 units: thousands of pixels when zoomed in,
    under one pixel when zoomed out. Picking had a 0.15-unit floor with the
    same effect. Both now reach 10 pixels on screen at any zoom.
  - Hidden and locked layers were snapped to, and Trim cut at them. Both
    now leave them alone.
  - Every snap was called an endpoint, and a line's midpoint was no snap at
    all. Snaps are now typed: endpoint, midpoint, centre, quadrant, and a
    new intersection snap.
  - An object snap in reach now beats the grid.
  - Trim's pieces lost their line type and group; Break, Extend, Chamfer
    and Fillet lost the group. All of these are kept now.
- **STEP files came in at the wrong size, all-or-nothing, with holes filled
  in (109).**
  - The length unit was ignored, so a part in inches came in 25.4 times
    too small and one in metres 1000 times too small.
  - One solid the reader could not rebuild refused the whole file.
  - A face with a hole was drawn over it, counted as solid in mass
    properties, and cut through by Booleans.

  Solids now come in in millimetres, and the conversion is noted. A bad
  solid is reported and the rest come in. Holes are holes.
- **DXF text, colour and units came in wrong (108b).**
  - MTEXT chunks were joined back to front. Its lines ran together into
    one. Formatting codes such as `\pxi-3;` were left in the text.
  - Centred and right-aligned TEXT came in at the wrong point.
  - `%%d`, `%%c` and `\U+00B0` came in as they are written, not as °, ⌀
    and the character.
  - Only ten colours were known, so index 12 came in white; true colour
    was ignored.
  - Pre-2007 files in Windows-1252 or 1251 came in as broken UTF-8.
  - A drawing in inches came in 25.4 times too small.

  All of these are read correctly now. Saving writes true colour, escapes
  text so it reads back, and declares millimetres. Formatting the drawing
  cannot show, such as underline or a height change inside a text, is
  reported.
- **DXF geometry came in wrong in several common cases (108a).**
  - A polyline's arc segments (bulges) came in as straight lines.
  - Mirrored entities (an extrusion of (0, 0, −1)) came in unmirrored.
  - The old POLYLINE / VERTEX form was not read at all.
  - A partial ellipse came in whole.
  - A block inserted with unequal scales was drawn at their average: (2, 1)
    became 1.5. A mirrored insert lost its mirror.
  - A block inside a block was dropped.

  All of these are now read as the file means them. Where the drawing model
  cannot hold something as it was, the import report says what was
  approximated:
  - a polyline with arcs comes in as grouped lines and arcs;
  - a stretched block comes in exploded;
  - a partial ellipse comes in as a polyline.

  Entities out of the drawing's plane, and 3D polylines, are reported rather
  than flattened.
- **Mirroring an arc across an axis that missed its centre put it in the
  wrong place (108a).** The 2D Mirror tool was affected. Fixed.

- **STEP, STL and glTF could not be reached from the window (107).** STEP
  import and export and glTF export existed in code, but no menu reached
  them, and there was no STL export at all. File ▸ Import and File ▸ Export
  now cover all four:
  - **STEP** imports as a new part. Each body is kept inside the part, so the
    part no longer depends on the STEP file.
  - **DXF** imports into the drawing you are working on, as one undoable
    step.
  - **Exports:** STEP, STL (new) and glTF for a part's body, and DXF for a
    drawing.
- **Opening a file silently lost what could not be read.** Since Phase 100 a
  malformed item is skipped instead of failing the whole file, but nothing
  said so, and the next save dropped it for good. A DXF's unread entity types
  vanished the same way. Opening or importing such a file now lists what was
  left out, and why ("entity 7 (spline): …", "3 3DFACE entities not read"),
  before you can save over it. A feature whose sketch is missing now says so.

## Unreleased — Production readiness, Milestone 2 (Phases 102–106b) — complete

- **Every Boolean result was a heap of triangles, which Fillet refused
  (106b).** The CSG triangulates both parts and splits the triangles along
  the other part's planes, then kept the pieces apart. A groove across a block
  came out as more than 20 triangles for 10 faces, and even faces the cut
  never reached came out in pieces. Every corner had extra edges meeting at
  it, so Fillet refused any edge of a part that had been through a Boolean
  ("non box-like corner"). A plate with a hole could not be filleted.

  Each face's pieces are now put back together after the Boolean. A face with
  a hole through it is cut through the hole into two, since a face here has a
  single loop; the cut meets the outer edge part-way along, so the corners are
  unaffected. The grooved block has its 10 faces, and names survive a
  Boolean that doesn't touch them. **A plate with a hole can now be filleted,
  undone, saved and reopened through the window**, which was the goal of
  Milestone 2. Files saved earlier rebuild exactly as before.

- **An edit to a sketch could move a fillet to a different edge (106).** An
  extrusion numbered its side faces in profile order and its edges in storage
  order, and a fillet stores the name of the edge it rounds. Adding a vertex
  anywhere in the sketch renumbered the edges, so the fillet silently rounded
  whichever edge now had its old number.

  New extrusions name their side faces after the sketch entities they come
  from (a line, a side of a rectangle, a facet of an arc) and their edges
  after the two faces they separate. An edit elsewhere in the sketch leaves
  those names alone.

  Boolean results follow the same rule:
  - A face a Boolean splits gets a name for each piece; pieces used to share
    one name.
  - Fillet, Chamfer, Shell and mates that refer to the whole face or edge find
    its pieces.

  Files saved before this keep the old names for every feature and every
  Boolean result, since their references were made against those names. The
  format moves to version 18, so older builds refuse the new files.

  (Boolean results were still left in fragments, which renamed edges beside
  an unrelated cut; 106b, above, puts them back together.)

- **Parts with a hole through them failed validation (105).** The
  Euler–Poincaré check read `V − E + F = 2(S − R)`: the face-hole count was on
  the wrong side, doubled, and the formula had no genus term. So every torus,
  and every part with a hole through it, was "invalid". That was not just a
  label:
  - STEP import refused such parts.
  - Fillet refused to round any edge on one.

  The check is now `V − E + F − R = 2(S − G)`, and `Solid::genus()` reports
  the number of through-holes.

  Every feature's result is now held to the full set of solid checks: every
  edge between two faces, counts Euler allows, flat faces flat, no boundary
  crossing itself, and a closed skin. The same goes for every Join, Cut and
  Intersect result. A malformed solid stops at the feature that made it, with
  a reason ("the result is not a valid solid: …"), instead of corrupting the
  features built on it.

  A profile that crosses or touches itself, such as a figure-eight, is refused
  with the point named. It bounds no single region.

- **Most 3D ribbon commands were demos (104b).** Box, Cylinder, Sphere, Cone,
  Torus, Union, Subtract, Intersect, Fillet and Chamfer each dropped a fixed
  mesh into the viewport, outside the document: the mesh was never saved or
  undone, and it ignored the part entirely. (A fillet was always "one edge of
  a 10 mm box".) Shell, Draft and Pattern had no command at all.

  Each command now asks for its inputs and adds a feature to the part, as one
  undoable step:
  - **Primitives** ask for their sizes and how the body combines with the
    part.
  - **Union / Subtract / Intersect** combine the part's separate bodies.
  - **Fillet and Chamfer** take the edges you choose. **Shell** takes the
    faces to open and a wall thickness. Until the viewport can pick edges and
    faces, they are chosen from lists: edges by their end points, faces by
    which way they face and where their middle is.
  - **Draft** takes a pull direction, a neutral plane and an angle.
  - **Linear and Circular Pattern** take a direction or axis, a spacing or
    angle, and a count.

  A feature that fails on the spot, such as a fillet too big for its edge,
  is refused with its reason rather than added.

  **Loft and Sweep have no command yet.** They need sketches on more than one
  plane, and the window can sketch only on XY; that is the next step
  (Phase 104c).

- **Changes to a part's history could not be undone, and one was not even
  saved (104a).** Undo covered 2D drawing only. Adding, reordering and editing
  features went around the undo stack, and **editing a feature's values
  (double-click) did not mark the document modified**, so closing the window
  discarded the edit without asking. Features could not be deleted or
  suppressed at all. Inserting a component or adding a mate could not be
  undone either, and a mate solve moved components with no way back.

  Every one of these is now a command on the undo stack:
  - adding a feature (with the profile sketch made for it);
  - editing a feature's values and how its body combines with the part, in
    one dialog instead of one prompt per value;
  - reordering, deleting and suppressing a feature, from the feature panel's
    menu and the Delete key;
  - inserting a component, and adding a mate together with the moves its solve
    made.

  Undo rebuilds the model or assembly it changed. The document's modified
  marker follows the undo stack, so undoing back to the saved state clears it.
  Script edits go through the same commands.

  A suppressed feature stays in the history but is left out of the build.
  It is saved as `"featureSuppressed"`, and the file format moves to version
  17: a build from before body operations (102) or suppression would ignore
  both and silently build a different part, so it now refuses the file
  instead.

- **A failed feature said "failed to execute" (103).** Extrude, Revolve,
  Loft, Sweep, Draft, the primitives, patterns and `BooleanOp` returned a bare
  null pointer; Shell, Fillet and Chamfer produced messages that their
  features then dropped; `ProfileValidator` explained a bad profile and
  Extrude threw the explanation away; and the Extrude command guessed "profile
  is not a closed loop" for every failure. `Feature::execute` now takes an
  optional reason, and every feature fills it, so the feature tree and status
  bar say, for example, "the profile is open: its ends at (0, 0) and (0, 10)
  do not meet", "Edge not found: box/no_such_edge", or "the cut removes the
  whole body". Boolean failures now distinguish an empty result (a cut
  through everything, an intersection of bodies that do not touch) from one
  that could not be sewn. Extrude also refuses two inputs it used to turn
  into zero-volume solids without complaint: a zero distance, and a direction
  lying in the sketch plane.

  Writing those messages turned up a larger gap: the profile reader
  understood lines, arcs and a lone circle only, so **a shape drawn with the
  Rectangle or Polyline tool — the usual way to draw one — could not be
  extruded, revolved, lofted or swept**, and was reported as a circle
  problem. Rectangles and polylines (and so imported LWPOLYLINEs) now count as
  the line segments they are drawn with; anything still unsupported is named
  ("an ellipse cannot be used in a profile yet").

- **A part could hold only one feature's geometry (102).** The rebuild
  threaded a single solid through the feature tree, and every feature that
  builds geometry — Extrude, Revolve, Loft, Sweep, the primitives — ignored the
  solid it was handed: a second extrude *replaced* the first, and a hole could
  not be cut. `buildBodies()` knew about separate bodies but only the tests
  called it, and the Boolean feature was a no-op on the product path.

  Each creating feature now has a body operation. *Join*, *Cut* and
  *Intersect* combine its body with the part through `BooleanOp`; *New body*
  keeps it as a separate shell of the part's solid, which rendering, the
  tessellation cache, mates and mass properties already handle. A cut or
  intersect with nothing to act on, a cut that would leave nothing, and a
  Boolean that fails are feature failures with a reason, never an empty part.
  All three build paths share one rule. The Extrude and Revolve commands ask
  for the operation (Join once the part has a body, New body for the first)
  and refuse — rather than add — a feature that fails on the spot. Stored as
  `"bodyOperation"`; files written before load every body as its own, so a
  part that showed only its last extrude now shows all of them.

  Two transforms assumed one body, which a spaced pattern could already
  break and New body now makes routine. Shell rebuilt its cup from one body's
  caps and dropped every other body without a word; it now refuses a part
  with several bodies. Draft oriented every face against the centroid of the
  whole solid, which for two bodies lies between them, outside both — so the
  sides facing each other were drafted the wrong way; each face is now
  oriented against its own body.

## Unreleased — Production readiness (Phases 97–101) — Milestone 1 complete

Work against the [production-readiness roadmap](docs/superpowers/specs/2026-09-23-production-readiness-roadmap.md).

- **The warning and sanitizer gates did not gate (97).** `cmake/CompilerWarnings.cmake`
  and `cmake/Sanitizers.cmake` defined `hz_set_warnings()` and
  `hz_enable_sanitizers()`, and nothing called either. The whole project built
  with no warning flags, and the CI job named "AddressSanitizer" configured
  `-DHZ_ENABLE_SANITIZERS=ON` into a plain Debug build — its log contains no
  `-fsanitize` at all. Both functions are now applied from the root
  `CMakeLists.txt` to every first-party target, so a new module is covered
  without opting in. GCC/Clang build with `-Wall -Wextra -Wpedantic
  -Wconversion` (MSVC `/W4 /permissive-`), and `HZ_WARNINGS_AS_ERRORS` fails
  the Linux CI jobs on any warning. UBSan is built with
  `-fno-sanitize-recover`, since by default it reports and carries on, which
  lets a test pass straight over undefined behaviour. The full suite is clean
  under ASan + UBSan + LeakSanitizer. `-Wsign-conversion` (about 560 size/index
  sites) is left off as a tracked burn-down rather than suppressed site by
  site, and clang-tidy is told the same, because Clang reads GCC's
  `-Wconversion` as including it.

  The warnings found about 25 sites, mostly dead code: unused variables, a
  lambda nothing called, an unused `flipped` flag in the angular dimension's
  arrowheads, `Eigen::Index` narrowed to `int`, a Qt signal deprecated in 6.9,
  and `Solid` forward-declared as a `struct` but defined as a `class` — legal,
  but the tag is part of the MSVC-mangled name.
- **Building on Linux without compiling Qt.** Qt is now a default-on `qt`
  feature of the vcpkg manifest; the new `linux-system-qt` preset turns it off,
  so vcpkg provides only the small libraries and the build uses an installed
  Qt 6. C++20 module scanning is off (no modules are used), which also stops
  CMake ≥ 3.28 with GCC ≥ 14 writing flags into `compile_commands.json` that
  clang-tidy cannot parse.
- **Line endings.** A checkout copied from Windows to Linux showed all 559
  files as modified — CRLF in the working tree, LF in the index.
  `.gitattributes` now pins LF everywhere.
- **Quitting lost unsaved work (98).** There was no `closeEvent`: File ▸ Exit
  and the window's close button discarded every open document without a
  word. And a drawing never became "modified" in the first place — the 2D
  commands edit `DraftDocument`, which had no dirty flag, and
  `Document::m_dirty` was only set by two methods the UI never calls, so the
  tab-close prompt that did exist could not fire for 2D work.

  The modified state now comes from the undo stack: it records which state was
  last saved, so every command marks the document modified, undoing back to
  the saved state clears the mark, and a push that discards the redo history
  holding the saved state leaves it unreachable. Changes made outside the undo
  stack (feature edits, until they become commands) still mark the document
  explicitly. Quitting walks every modified tab and asks Save / Discard /
  Cancel; closing a tab offers Save as well (it offered only Close and
  Cancel); modified tabs show `*` and the title bar Qt's modified marker. A
  new offscreen test binary drives the real `MainWindow` through each of these.
- **Saves could destroy the file they replaced (98).** Every writer opened the
  target with `std::ofstream`, truncating it, *then* serialized. `json::dump()`
  throws on invalid UTF-8 — which DXF-imported text carries whenever its source
  used a legacy code page — so saving such a drawing as `.hcad` left a 0-byte
  file and threw out of the Qt event loop. `file.good()` was also checked
  before `close()`, so a failed final flush (disk full) reported success. All
  writers now build their output in memory and replace the target through
  `io::writeFileAtomically`: temporary file in the same directory, flushed to
  disk, renamed over the target, permissions kept, symlinks followed, and on
  any failure the original untouched and the temporary removed. Invalid UTF-8
  is written as U+FFFD instead of throwing.
- **Non-ASCII paths on Windows (98).** Paths are UTF-8 strings throughout, but
  `std::ifstream(std::string)` reads a narrow path in the Windows code page, so
  a file under `C:\Users\José` could not be opened or saved. Readers and
  writers now open paths as UTF-8, and the executable declares UTF-8 as its
  active code page.
- `~ViewportWidget` dereferenced the current GL context unconditionally and
  crashed when the viewport had never been shown.
- **An error left no trace and no reason (99).** The whole code base made two
  spdlog calls, both to stdout — which a Windows GUI-subsystem executable
  discards — so a problem in the field left nothing behind. Logging now goes
  to a rotating file in the platform's app-data directory (`…/logs/horizon.log`,
  3 × 5 MB), Qt's own warnings are routed into it, warnings flush immediately,
  and start-up records the version, Qt version, OS and OpenGL driver.

  An exception escaping a slot or event handler terminated the application,
  and every open document with it; a kernel op that throws (the NURBS
  constructors do, on invalid input) during a rebuild would do exactly that.
  `hz::ui::Application::notify()` now contains it: the failing command is
  abandoned, the user is told once (not once per repaint), and the session
  survives to save. Feature execution catches too, so a throwing feature is a
  failed feature whose reason appears in the tree. `std::terminate` logs its
  cause before the process goes.

  Files that failed to open or save said "Failed to open file." and nothing
  more. The loaders and savers now return the reason — "the file does not
  exist", "it is a folder, not a file", "parse error at line 3, column 5: …",
  "this is not a Horizon document", the write error — and never throw; a
  wrong-typed field that used to throw `json::type_error` out of `load()` is
  now "the file is damaged: …". A viewport that cannot draw (no OpenGL 3.3,
  shaders that fail to compile, or no context at all) says so instead of
  staying blank.
- **Hostile input could crash, hang or quietly misread the app (100).**
  - *Native files.* The reader indexed `const json` objects with `[]`, which
    for a missing key or an empty array is an assertion in Debug and
    undefined behaviour in Release — no `try` can catch it. Every access in
    the readers is now checked. Integer and enum fields are range-checked (a
    float where an integer belongs went through a plain `static_cast`; a line
    type out of range would index past the dash-pattern table). A file from a
    newer format version is refused with both version numbers instead of
    loading with its unknown content dropped, ready to be destroyed by the
    next save. Counts that cost memory on every rebuild are clamped:
    `segments` at 4096 steps per turn (the cap the tolerance path already
    used), fillet chords at 1024, pattern instances at 10 000 — a pattern
    count of 2e9 in a file tried to allocate that many copies on open, and
    `static_cast<int>` of an infinite parameter was undefined behaviour.
  - *DXF.* A file cut short hung the application: the entity loop re-read its
    last pair forever at end of input. Every section now reads through one
    function that treats the end of input as "the file ends before the end of
    a section (it may be truncated)", a group code without a value and a
    non-numeric code line are errors naming the line, and numbers are parsed
    with `std::from_chars` — `std::stod` follows the C locale, which Qt sets
    from the environment on Unix, so under de_DE "1.5" read as 1.
  - *STEP.* Exceptions from the NURBS constructors (a degree-0 B-spline passes
    the reader's own checks) became the import error instead of escaping;
    `#` entity numbers are overflow-checked; reals are written and read with
    `to_chars`/`from_chars`, which ignore the locale and round-trip exactly
    (`%.15g` did neither), and a malformed number is an error rather than a
    silent prefix.
  - *Expressions* read from files recursed without limit: 200 000 minus signs
    overflowed the stack. Parsing is bounded to 64 levels of nesting and 1024
    nodes (a long flat sum parses in a loop but builds a tree evaluation must
    recurse through), and `Expression::fromJson` now honours its "nullptr on
    any error" contract instead of throwing on a wrong-typed field.
  - *Fuzzing.* libFuzzer targets for the native, DXF and STEP readers and for
    expressions (`HZ_BUILD_FUZZERS=ON`, Clang). The same targets always build
    as corpus replays registered with CTest, so the seed corpus — real
    documents from the real writers, plus every crashing input above — runs
    in every build, including the sanitizer job.
- **A crash lost everything since the last save (101).** Every two minutes
  (`autosave/intervalSeconds` in the settings; 0 turns it off) each modified
  document that changed since its last snapshot is written — atomically, in
  native format even for a DXF drawing — to a recovery directory owned by the
  running session and removed when it exits cleanly. After a crash, the next
  start finds the session whose lock's process is gone and offers its
  documents back: Recover reopens them modified, pointing at where they were
  saved and marked "(recovered)" until saved again; Discard deletes them;
  Later keeps them for the next start. A second instance running at the same
  time is never mistaken for a crashed one, and two instances starting
  together cannot both recover the same documents.

## Unreleased — Post-roadmap kernel work, continued (Phases 89–96)

Continues against the "Not yet addressed" list in the
[post-roadmap kernel findings note](docs/superpowers/notes/2026-09-01-post-1.0-kernel-findings.md).

- **Sweep collapsed on any turning path (89).** `Sweep` carried the profile
  along the path by translation only, which the header described as a
  fidelity limit — "the profile keeps its orientation". For a turning path it
  was a correctness defect: an XY-plane square swept up and then along +X was
  translated edge-on for the second leg, so that leg was a zero-thickness
  sheet. The L-shaped sweep integrated to 40 against 72, with two degenerate
  faces the geometric validator reports and the topology-only test never
  asked about. Separately, `SweepFeature` reduced every arc in a path sketch
  to its chord, so a bent path was swept as one straight segment.

  The profile is now carried by a rotation-minimizing frame: at every interior
  path point the section is the cut of the incoming prism by the miter plane
  bisecting the turn, which makes the cross-section perpendicular to each
  segment the profile turned by the smallest rotation between consecutive
  directions, and the far cap the profile's plane carried through the same
  turns. Every lateral face is exactly planar (its corners lie on two lines
  parallel to the segment), and with the profile's centroid on the path the
  volume is *exactly* normal-section area × path length — which the tests
  assert on a path turning in three planes. A path that doubles back, a
  profile whose plane contains the sweep direction, a turn tight enough that
  the inside of the profile would travel backwards, and any result the
  geometric validator rejects are refused instead of returned.

  Path arcs are sampled at `segments` steps per turn — a `SweepFeature`
  parameter, editable and persisted like the Phase 88 resolutions — so a bent
  sweep converges to area × arc length from below.
- **Accuracy is a distance, not a count (90).** Phase 88 made the facet count
  a feature property, but a count is the wrong unit: a fixed n sags
  r(1 − cos(π/n)), so the default 32 facets are within 0.024 on a radius-5
  cylinder and 0.48 on a radius-100 one. `segmentsForTolerance()` existed on
  `PrimitiveFactory` and `Revolve` and nothing outside the tests called it.
  Curved primitives, revolves, sweeps and fillets now take a `chordTolerance`
  parameter: when positive, the count is re-derived from it and the governing
  radius on every rebuild — the widest circle of a cone or torus, the profile
  vertex farthest from a revolve's axis, each path arc's own radius, and the
  fillet radius over the quarter arc its blend spans (new
  `FilletOp::arcSegmentsForTolerance()`). A radius edit therefore keeps the
  accuracy rather than the count. Setting the count explicitly returns to
  count mode; 0 turns the tolerance off; the tolerance is persisted and
  reloads as a tolerance, not as the count it produced. The feature parameter
  dialog's 0.001 floor would have silently switched a tolerance of 0 on for
  anyone clicking through it, so that field now accepts 0.
- **Rational NURBS surfaces were evaluated off their surface (91).**
  `NurbsSurface::evaluate` runs De Boor in two passes — each row in V, then
  across the rows in U — and gave the second pass unit weights. That discards
  the U-direction rationality, so every point of a cylinder, sphere, torus or
  cone *between* knots sat off the surface: up to 0.30 on a radius-5 cylinder,
  0.18 on a radius-3 sphere, 0.42 on a torus (about 6% of the radius), while
  every knot value was exact. The geometry tests had tolerated this in
  comments ("the two-pass evaluation loses some rational precision", "~5%")
  with tolerances of 0.2–0.5. The second pass now carries each row's weight
  sum Σⱼ Nⱼ(v)·wᵢⱼ, which makes it the exact tensor-product rational surface;
  those tests assert 1e-12, including off-knot samples on all four quadrics
  and the weighted-surface centre against the closed-form homogeneous value.
  Mate frames were unaffected only because they happen to sample at knots.
- **Extrude turned circles into squares (92).** Phase 84 found the curved
  primitives were box topology wearing a curved surface. Extrude, the most
  used feature in the product, had the same disease and was not in that
  sweep: a circle profile was extruded through box topology from four points
  on the circle, with a cylinder surface pasted onto the four flat sides, so a
  radius-5 disc extruded 10 integrated to **500 against 785**. Every arc in a
  line/arc profile was taken as its chord — a slot's round ends vanished (80
  against 111.4). Profile extraction was shared, so Revolve, Sweep and Loft
  chorded arcs the same way, and a circle section made Loft return nothing.

  Profiles are now faceted by one shared sampler: arcs are followed along
  their curve and a circle becomes an N-gon, at `segments` chords per turn or
  at the count each arc's own radius needs under `chordTolerance`, recording
  which chords came from which arc. The extrusion is an exact inscribed prism
  (the tests assert the N-gon volume to 1e-9) that converges to the exact
  solid from below. The lateral facets of an arc record their cylinder on
  `Face::analyticSurface` (for extrusions along the sketch normal) and every
  arc chord its circle on `Edge::analyticCurve`, so mates and radial
  dimensions still resolve from a single pick. A half disc now revolves to a
  sphere, two circles loft to the inscribed frustum, and a circle sweeps a
  pipe. `ExtrudeFeature` gains `segments` and `chordTolerance`, reported only
  when the profile has an arc or circle; Sweep's `segments` now also facets
  its profile. Documents that extrude a circle rebuild as the faceted cylinder
  on open, which changes their edge numbering: a fillet or chamfer that
  referenced one of the old square's edges by TopologyID no longer finds it.
- **Patterns stacked overlapping instances; Booleans and patterns dropped
  the ideals (93).** A pattern cloned every instance into its own shell
  whatever the spacing — the header called the merge "deferred" — so three
  10mm boxes 5 apart integrated to 3000 against the 2000 they occupy, and the
  six copies of a unit square patterned about its own corner were six
  interpenetrating shells that a document test asserted as correct. Every
  structural and geometric check passed. Instances whose bounds touch or
  overlap are now merged with `BooleanOp::Union` (a merge that fails refuses
  the pattern instead of returning interpenetrating shells); instances that
  stay apart remain separate bodies with no Boolean.

  Separately, the ideal geometry Phases 84–92 record was lost by the next
  operation. The pattern clone copied carriers but not `analyticSurface` or
  `analyticCurve`, and Boolean fragments were sewn without them, so a bored
  cylinder's bore — or any instance of a patterned boss — no longer resolved
  to a cylinder for a concentric mate or radial dimension. Pattern now moves
  the ideals with each instance; `BoundaryMesh` and `SolidSewer` carry
  `analyticSurface`, Boolean fragments recover it from their source face
  (looked up per operand, since two primitives of one kind share face IDs),
  and result edges lying along a source edge inherit its ideal curve.
- **Filleting a cylinder rim (94).** The open item Phases 85–86 left: a
  faceted cylinder's rim is a closed chain of chords, every vertex of which
  has two of them, and FilletOp refused any vertex with two selected edges
  ("exactly three are required for a corner blend"). So did two adjacent top
  edges of a box. Where two selected edges meet at a three-edge vertex, share
  one face, and the unselected third edge joins their other faces, the blends
  now meet on the plane bisecting the turn in the shared face: each blend's
  end section is carried along its edge onto that plane, the construction
  Phase 89 used for sweeps. The bands stay planar, the cap receives the inset
  polygon and the side edge is shortened by one radius, and no patch is
  needed. The removed material is exactly the blend cross-section times the
  length of its centroid path, which the tests assert to 1e-9 for a corner
  pair, an open chain, a square rim, a miter turned in a side face, and a
  32-chord cylinder rim. A turn too tight for the radius is refused.
- **Twisted lofts integrated the wrong solid (95).** A loft between a square
  and the same square turned 0.6 rad has lateral bands whose four corners are
  not coplanar. Such a loop encloses no well-defined volume, so each path in
  the kernel picked its own: mass properties and Booleans fanned it along one
  diagonal and got **180.8**, while the renderer drew the ruled patch, which
  encloses **150.7** — 20% apart. A level with any non-planar band is now cut
  along its rulings into strips, each non-planar strip into two triangles
  with the diagonal alternating from strip to strip. Every facet is flat, so
  the display and the computation see the same solid; and because the volume
  a bilinear patch bounds is exactly the mean of its two triangulations,
  alternating diagonals make the faceted volume equal the ruled loft's
  exactly — asserted to 1e-9 against Simpson's rule, which is exact for the
  quadratic section area. `twistSegments` (default 8, rounded up to even)
  only sets how closely the facets follow the curved patch, which each facet
  records on `analyticSurface`. Planar bands stay single quads, so aligned
  and similar sections build exactly as before.
- **Interference checking was unreachable (96).** `InterferenceChecker`
  (Phase 48) had no caller outside its tests: no assembly API, no command.
  It also reported only *whether* two solids clash — its header deferred the
  volume because the intersection Boolean was "not yet robust enough", which
  predates the kernel hardening. Each interfering pair now carries the
  volume of material the two share, from the Boolean intersection (flagged
  if that cannot be resolved); `AssemblyDocument::findInterference()` places
  every resolved, unsuppressed component by its transform and reports
  interfering pairs by component id, listing unresolved components as
  unchecked rather than passing them silently; and assemblies gain a
  **Check Interference** command. Mated faces and tangent cylinders touch
  without interfering. `Pattern::transformed()` exposes the placement copy,
  which moves carriers and ideals with the solid.

## Unreleased — Geometric validation, faceted geometry, working blends (Phases 81–88)

Post-roadmap kernel work, continuing from the review response below. Where kernel
hardening fixed what the Booleans *did*, this pass fixes what the kernel could
not *see*.

- **Geometric B-Rep validation (81).** `Solid::isValid()` walks twin/next/prev
  linkage and counts entities — it never reads a coordinate, so a solid can
  pass every structural check while its loops are self-intersecting,
  non-planar, or spanning positions its twin half-edges disagree about. The
  new `hz::topo::GeometryValidator` checks vertex-chain consistency
  (`he->next->origin == he->twin->origin`), twin positional coincidence,
  degenerate edges and faces, loop planarity against the face's own carrier
  (curved carriers are skipped rather than guessed at), loop
  self-intersection, and closed-shell area-vector balance — with advisory,
  non-failing reports for edge curves that miss their vertices and for
  distinct vertices at the same position.
- **Sharp cones were degenerate (81).** `makeCone` built box topology from two
  4-point rings; with `topRadius = 0` that ring collapses to a point, giving
  four zero-length edges around a zero-area cap. The Cone command asks for
  exactly that shape, so every cone inserted from the UI passed Euler and
  manifold while being geometric nonsense. Sharp cones now build apex topology
  (5V/8E/5F) with the analytic conical carrier; a cone with both radii or zero
  height is refused rather than returning a degenerate solid.
- **ChamferOp rebuilt on `SolidSewer` (82).** This closes the defect pinned in
  `test_AdversarialModels`: a 20mm box with two 2mm edge chamfers integrated
  to 3200 instead of 7920. Two things were wrong — loop construction pushed
  the original vertex back into the loop at corners the chamfer had already
  replaced, and reconstruction replayed the soup through Euler operators with
  a convergence loop that terminated on valid linkage that was not the linkage
  the polygons described. Loops are now vertex-driven and the soup is sewn by
  the same pipeline `BooleanOp` uses, so original faces keep their carriers
  and TopologyIDs. FilletOp needed no rebuild — its Phase-61 strict half-edge
  assembly already produced consistent loops — and both ops now refuse
  geometrically invalid output instead of returning it.
- **Chamfer vertex blends (83).** Two or three selected edges meeting at a
  corner used to be refused outright. The material a chamfer removes is the
  half-space beyond its chamfer plane, so a corner is just that corner clipped
  by the planes of every chamfer meeting there — blends fall out of the
  single-chamfer code path, with no invented corner patch, which is the
  standard planar-chamfer result. Validated against inclusion–exclusion
  volumes of the union of cutting prisms; chamfering all twelve edges of a
  cube yields the chamfered cube (18 faces, 32 vertices) at its exact volume.

Remaining known limits in this area are documented in the headers: chamfers
are for straight edges of planar-faced solids with orthogonal, convex corners
(oblique corners are refused by the geometric gate, not silently mis-built),
and inner face loops are not carried through the chamfer rewrite.

### Faceted curved primitives (84)

The kernel evaluates a solid from its face loops everywhere that matters —
Boolean classification, interference, mass properties, drawing projection,
export. The curved primitives leaned on that being invisible: `makeCylinder`
built box topology (8V/12E/6F) and bound a cylindrical NURBS patch to its four
lateral faces, so the solid *was* a square prism to every computation and only
the renderer disagreed. A cylinder's volume came out 500 against π·r²·h = 785,
a sphere's 192 against 524, and a torus — genus 0 with eight vertices —
enclosed no volume at all. Subtracting one cylinder from another gave 320
where the answer is 503.

- **Curved primitives are now faceted at construction**, built on `SolidSewer`
  from a polygon soup with a tunable `segments` count;
  `PrimitiveFactory::segmentsForTolerance()` inverts a chord-sag budget when
  you want to pick it from a tolerance instead. Facets carry planar patches
  that match their loops, so the B-Rep is exactly what the rest of the kernel
  treats it as. Volumes converge from below — at the default 32 segments a
  cylinder is within 0.65% and at 128 within 0.04% — and Booleans on curved
  solids work: boring a cylinder yields a real tube, correct to the facet
  error rather than 36% light. The torus is now a genuine genus-1 shell.
- **Facets remember what they approximate.** `topo::Face::analyticSurface` and
  `topo::Edge::analyticCurve` record the ideal geometry a facet stands in for,
  distinct from the carrier that actually bounds it. That is what keeps a
  cylindrical mate frame and a radial dimension resolvable from a single pick
  on one facet; binding the cylinder to a planar quad instead would put
  display and computation straight back out of step.
- **A rendering defect fell out of the same diagnosis.** `SolidTessellator`
  emits a face's whole *untrimmed* carrier whenever that carrier is curved, so
  faces sharing a surface each re-emitted all of it: a sphere drew six
  overlapping spheres at 480,000 triangles, and the resulting mesh enclosed
  three times the solid's volume. Faceted primitives take the loop path, so
  each face is emitted once — 960 triangles for that sphere, 124 for a
  cylinder — and the display mesh and the mass-properties integrator now
  agree. Both bounds are pinned by tests.

Two consequences are deliberate and pinned rather than papered over. A torus
is genus 1, so `V - E + F` is 0 and `Solid::checkEulerFormula()` — which has
no genus term — rejects it; `checkManifold()` and the geometric validator both
pass, and the tests assert exactly that. And a faceted cylinder exports to
STEP as planar B-spline faces rather than a rational cylindrical surface: the
written file is exactly the model in memory. Emitting analytic faces would
mean un-faceting on export, which is a separate feature, not a property of the
round trip.

### Blends that work on faceted geometry (85–86)

Faceting the primitives exposed that neither blend operation could act on
them, and checking why turned up defects rather than missing features.

- **Chamfer capacity measured the wrong thing.** It capped the distance at
  half the shortest edge of the adjacent face — a proxy that holds for a box
  and means nothing once faces are faceted. On a 32-sided cylinder the
  shortest edge is the facet chord, so every chamfer over 0.49 was refused
  where the geometry is exact past 4.9; it also rejected a 6mm chamfer on a
  10mm cube that builds correctly. Capacity is now how far the face reaches
  along the offset direction — a necessary condition that never rejects a
  distance that would have worked, with the geometric gate doing the real
  guaranteeing. A cylinder rim now chamfers to the exact truncated cone it
  removes, at any distance up to the cap's inradius: ten times the old range,
  bounded by geometry rather than a heuristic.
- **Vertex identity was inconsistent across the pipeline.** The clip
  deduplicated at 1e-9 × scale, the sewer welds at an absolute 1e-7, and the
  geometric validator judges a loop degenerate relative to its own extent. A
  1.075e-7 segment therefore sewed as legal and validated as degenerate, which
  is what the "self-intersecting loops" refusals actually were. Clipping now
  deduplicates against the loop's extent so all three agree; intersections are
  snapped to the endpoint they land on, since a cut through an existing vertex
  recomputes it with cancellation; and a segment nearly parallel to the clip
  plane no longer has an intersection computed at all, the denominator there
  being the difference of two nearly equal distances. `SolidSewer`'s weld
  tolerance is a named constant so the two cannot drift apart again.
- **A fillet's boundary was the chord, not the arc.** The blend was one flat
  quad joining the two tangent lines, carrying the correct rational-quadratic
  arc surface — the Phase 84 disease in a second place. Every loop-based path
  integrated a chamfer while the renderer drew a fillet: `(1/2)r²L` removed
  instead of `r²(1 − π/4)L`, 2.33 times too much, at every radius. Blends are
  faceted across the arc now, sampled by spherical interpolation between the
  two tangent radii so the points are exact on the arc, with the arc patch
  kept on `Face::analyticSurface`. Corner blends follow the same samples, so
  the spherical patch matches the arcs it joins instead of spanning them
  flat. Volume converges quadratically — inside 0.001% at 16 chords — and
  `analyticSurface` now survives a later operation, which it did not before.
- **Revolve enclosed zero volume (87).** The builder handled exactly one
  input: a four-vertex profile turned a full 360°. For it, it rotated the four
  profile corners to 0° and 180° and built an eight-vertex box from the two
  quads — which are mirror images of each other through the axis, so the box
  is inside-out against itself and encloses nothing. It passed every check the
  suite made (Euler, manifold, `isValid()`, a NURBS surface on all six faces),
  because no test asked for a volume. A torus surface was pasted on all six
  faces, including the two that were the profile itself. Every other input
  returned `nullptr`: any partial angle, any profile that was not a
  quadrilateral. The UI's Revolve command offers 1–360°, so 359 of its 360
  settings silently produced nothing.

  Revolve is now a swept ring stack sewn by `SolidSewer`, the same pipeline as
  the Phase 84 primitives: any closed profile, any angle in (0, 2π], angular
  resolution tunable per call and derivable from a chord-sag budget with
  `Revolve::segmentsForTolerance()`. Partial turns are capped at both ends
  (genus 0); a full turn clear of the axis closes on itself as a genus-1
  torus, which is manifold but which the genus-free Euler check rejects — the
  same documented caveat as `makeTorus`. Profile vertices sitting *on* the
  axis do not move, so their bands collapse to triangles and a profile
  touching the axis sweeps a proper cone. A profile crossing the axis, or one
  whose plane the axis does not lie in, is refused rather than swept through
  itself — one test on the radial vectors catches both.

  Volume converges quadratically to the Pappus value: −9.97% at 8 steps,
  −2.55% at 16, −0.64% at 32, −0.16% at 64, −0.04% at 128, and a partial turn
  carries the same relative error as a full one at equal angular resolution.
  Every band is *exactly* planar — rotating two points about a shared axis
  leaves all four corners on the plane whose normal combines the angular
  bisector with the axis — so unlike the fillet blends, no face here needs an
  approximate carrier. Only the ideals go on the side: the cylinder or cone
  each curved band approximates on `Face::analyticSurface`, the circle each
  profile vertex traces on `Edge::analyticCurve`. A band sweeping a flat
  annulus records neither, because its planar carrier is already exact.
- **Faceting resolution was unreachable from the document (88).** Phases 84–87
  made resolution the knob that decides how close a faceted solid's volume
  gets to the exact one — a cylinder at 32 segments is 0.64% under, at 128
  it is 0.04% — and then left it as a kernel call argument.
  `PrimitiveFeature`, `RevolveFeature` and `FilletFeature` each hard-coded the
  default, so no model could ask for a tighter one, no parameter edit could
  change it, and every reopened file replayed at whatever the build-time
  default happened to be. Accuracy was, in effect, a compile-time constant.

  The count is now a parameter of the feature that owns it: `segments` on
  curved primitives and on revolves, `arcSegments` on fillets, reported by
  `parameters()` and validated by `setParameter()` (three steps is the fewest
  that bounds a volume; one chord is the degenerate blend that removes a
  chamfer's worth of material). That is the path the UI's parameter editor and
  the save format already went through, so it became editable and persistent
  in one move rather than two. A box is exact, so it reports no resolution and
  refuses one.

  It is written into the JSON envelope and rides the FlatBuffers container
  with it. Files written before the field existed simply lack the key and load
  at the feature's default, which is what they were built with.

## Unreleased — Kernel hardening (post-roadmap review response)

Response to the external senior review: fix the Boolean/kernel reality gap
first, then the architecture boundary, interop pinning, and CI enforcement.

- **Boolean rework (the headline).** `BooleanOp` is now a BSP-tree CSG
  pipeline: the trimmed boundary is extracted from face loops
  (`BoundaryMesh`, with ear-clip triangulation of non-convex faces and
  global outward orientation), faces are split along the other solid's face
  planes with exact fragment classification and coplanar-face resolution
  (`MeshCsg`), and selected fragments are welded, T-junction-freed, and sewn
  into a manifold half-edge solid (`SolidSewer`).  Results carry TopologyID
  provenance, chain into further Booleans, and round-trip through STEP.
  Volumes are closed-form-exact for planar-faced solids (unions, subtracts,
  intersects, cavities, through-holes, multi-shell operands).  Curved faces
  participate as their loop polyhedra — analytic surface–surface
  intersection remains future work.
- **Faithful boundary evaluation everywhere.**
  `ExactPredicates::tessellateSolid` and `SolidTessellator` no longer
  tessellate the over-covering bounding-rectangle surface patches for planar
  faces (or re-emit shared curved surfaces once per face) — classification,
  display, interference, and export now agree with the actual solid.
- **CSG-exact interference.** `InterferenceChecker`'s narrow phase is now
  "does the Boolean intersection enclose volume", replacing edge-crossing
  heuristics that missed exactly-grazing symmetric configurations; surface
  touching no longer counts as interference, and cavities are respected.
- **Modeling kernel decoupled from render.** The mesh POD moved to
  `hz::geo::MeshData`; `render::MeshData` is an alias.  `hz_modeling` and
  `hz_document` no longer link `Horizon::Render`.
- **STEP interop pinned by fixtures.** Hand-authored third-party-style
  Part-21 fixtures (FreeCAD/OCC and SolidWorks formatting, analytic
  PLANE/LINE geometry, assembly product structure, `BREP_WITH_VOIDS`) with a
  drop-in directory contract for real vendor exports; documented
  limitations are enforced as tests, and restyled-reimport tests pin parser
  robustness (comments, reflow, entity reordering).
- **Adversarial model suite.** Hole patterns against multi-shell operands,
  nested pockets, non-convex bracket extrudes, shelled containers, Boolean
  volume-conservation fuzzing, and long feature chains — all with
  closed-form expected volumes.  The suite exposed and pins a real
  `ChamferOp` defect (combinatorially valid topology with geometrically
  inconsistent loops; volume integrator undercounts) for a future rebuild on
  `SolidSewer`.
- **clang-tidy is now a gate.** CI fails on any `bugprone-*`/`performance-*`
  finding outside a 10-check known-dirty backlog (which stays visible as
  advisory warnings).
- **Honest maturity documentation.** README gained a per-module Feature
  Maturity table (stable / experimental / prototype) and no longer implies
  1.0 production readiness.

Adversarial-review follow-ups (self-verified from code after the review's
automated verify pass was cut short):

- Fixed a self-inflicted regression: `ExactPredicates::tessellateSolid` (the
  `DrawingProjection` hidden-line occluder) had been switched to pure
  loop triangulation, which collapses curved solids — a torus's eight ring
  corners are coplanar — to a flat, zero-volume mesh.  It now delegates to
  `SolidTessellator`, keeping smooth surface tessellation for curved faces
  and restoring the `tessTol` control.
- The `checkManifold()` output contract now applies on **every** `BooleanOp`
  path, including the disjoint fast paths (previously only the CSG path was
  gated).
- Tolerance stack made consistent: the CSG on-plane epsilon is exported as
  `kCsgPlaneEps`, and `BooleanOp` welds CSG fragments at that tolerance so
  seams the splitter is allowed to open are always reconcilable during
  sewing.
- `SolidSewer`'s degenerate-face area test is now computed relative to the
  loop's first vertex, so a far-from-origin loop's true zero area no longer
  drowns in `R²` cancellation noise.
- Documented (in headers) the remaining known limitations the review
  surfaced: unbalanced BSP recursion depth, discarded face inner-loops on
  inputs, greedy twin pairing at non-manifold edges, and Booleans against
  coarse-box-topology curved primitives (torus/revolve).

## 0.1.0 — The 80-phase roadmap (not released)

All 80 roadmap phases (plus the 61b sheet-metal insert) delivered. ~900
automated regression tests pass across the Windows, Ubuntu, and
AddressSanitizer CI gates, with clang-format and clang-tidy checks. GPU paths
were verified on an RTX 5070 Ti via headless Vulkan.

### Era 0 — Foundation (Phases 1–30)

2D drafting application: math library, OpenGL 3.3 renderer, camera/grid/Qt
shell; document model with undo/redo, selection, snapping, native `.hcad` JSON
format and DXF I/O. Full drawing toolset (line, arc, circle, rectangle,
polyline, ellipse, spline, text, hatch), editing tools (offset, trim, fillet,
chamfer, break, extend, stretch, mirror, rotate, scale, arrays), dimensions and
annotations, a Newton–Raphson/LM constraint solver, blocks/components, layers
with ByLayer inheritance, line types via GPU shader, box selection, grouping,
UI modernization (dark theme, ribbon), an R\*-tree spatial index, parametric
sketch solving, an expression engine, and Linux CI.

### Era 1 — Geometry kernel (Phases 31–40)

NURBS curves and surfaces with adaptive tessellation; a half-edge B-Rep with
TopologyID genealogy and Euler operators; primitives; extrude and revolve;
Boolean operations; fillet/chamfer; feature-tree UI; viewport polish; kernel
hardening.

### Era 2 — Assemblies, interop & scripting (Phases 41–52)

Multi-document architecture with FlatBuffers `.hzpart`/`.hzasm` formats and
lightweight/resolved assembly loading; assembly mates (8 types, 6-DOF solver);
loft and sweep; shell and draft; linear/circular patterns; reference geometry;
Python scripting (embedded CPython via pybind11); collision detection;
measurement and mass properties (Eberly integrals); STEP AP242 import/export
(in-house ISO 10303-21); native binary format with zero-copy tessellation
cache; stabilization (sparse assembly solve, Boolean robustness, memory
guards).

### Era 3 — Professional workflow (Phases 53–64)

2D drawing generation (hidden-line projection, standard/section/detail views,
`.hzdwg`); GD&T feature control frames; BOM and balloons; sheets and title
blocks; in-house FEA (linear static and steady-state thermal); PDM local
version control and multi-user vault locking; advanced fillets (variable-radius
+ spherical corner blends) and drawing section views (61); sheet-metal core
(bend allowance/K-factor/flat pattern, 62) and 3D flange bodies (61b); Python
API phase 2; end-to-end stabilization.

### Era 4 — Cloud, rendering & market parity (Phases 65–80)

Rendering abstraction layer (`RenderBackend`) with OpenGL and staged Vulkan
backends; GPU compute NURBS tessellation (SPIR-V, verified GPU≡CPU); PBR
material library with IBL-lite ambient; an in-house CPU Monte Carlo path tracer;
local-first cloud sync of vault revisions; live-collaboration sessions with
feature-level token locking; CAM (2.5-axis toolpaths + G-code); kinematics
(forward + CCD inverse); advanced simulation (modal + stress-life fatigue);
configuration management (design tables); surfacing (Coons patches, 75); glTF
2.0 GLB export (76); localization infrastructure with starter catalogs (77);
large-assembly instancing + frustum culling (78); a zero-code-execution plugin
registry with a fail-closed permission model (79); and 1.0 release prep (80).

### Notable deviations from the roadmap (in-house instead of a dependency)

- **STEP** — in-house ISO 10303-21 Part-21 reader/writer rather than
  STEPcode/OCCT.
- **Ray tracing** — in-house Monte Carlo path tracer rather than Embree.
- **CAM** — closed-form 2.5-axis toolpaths rather than OpenCAMLib (general
  free-form pocketing/waterline staged behind that integration).

### Deferred beyond the 1.0 code kernel

Phase 73's CFD (deferred by the roadmap itself), and the productization tail of
Phase 80 — signed installers (MSI/AppImage/DMG), the hosted plugin marketplace,
and published SolidWorks/FreeCAD benchmarks — are future work, not code slices.
