# Parts

A part (File ▸ New Part) is built from features, in order: sketches made
solid, holes drilled, edges rounded, and so on. The Feature Tree lists them.
Change any feature and the part is built again from it.

## How features are made

Choose a feature from the **Model** menu or the ribbon's **3D** tab. A form
asks for its values; lengths and angles take units ("2 in", "0.5 rad") and
show the document's unit.

Faces and edges clicked with the Select tool before you choose a command are
checked in its lists already. Click a face or edge on the model to select
it; **Shift**+click adds more.

**Result** says what a feature does to the part: Join the part, Cut from the
part, Keep the intersection, or New body. A feature that would leave nothing
(a cut through everything) is not added, and the status bar says why.

## Features

A profile is made of lines, arcs, circles, rectangles, polylines, ellipses and
splines that join end to end. Outlines inside others are holes, and separate
ones are all made. A spline sweeps one smooth face from corner to corner of
it.

| Feature | What it asks |
|---|---|
| **Box, Cylinder, Sphere, Cone, Torus** | Their sizes; where they stand (x, y, z) and which way they point. |
| **Extrude** (**Ctrl+Shift+E**) | The distance, and how far it goes: to the distance, both ways, through all, or up to a face. Which way (out of the sketch or reversed). |
| **Revolve** (**Ctrl+Shift+R**) | The angle (up to 360°), and the axis: the sketch's vertical (Y) or horizontal (X) axis through its origin. |
| **Loft...** | Two or more sketches, in order; the solid passes through each. It may start or end at a point instead, and one sketch will do then (see *A loft to a point* below). They need not have as many corners: a circle can go to a square. Through three or more, how it goes between them: **Smooth**, in one flowing shape, or **Straight between sections**, with an edge at each. Where the part has a sketch that is no closed outline, the curves it goes **along** (see *A loft along guide curves* below). |
| **Sweep...** | A profile sketch and a path sketch; the profile is carried along the path, square to it, with any holes it has. The path may have lines, arcs and splines, drawn in any order, that join end to end; it may close on itself, as a frame does, or go through the profile, which is then carried both ways from there. One with a gap or a branch is refused, with the place; so is a bend tighter than the profile reaches. |
| **Hole** | The face and the point (the point is moved onto the face), the type (simple, counterbored or countersunk), how far (to a depth, through all, or up to a face), the diameter and depth, and the drill point's angle (0 for a flat bottom). |
| **Base Flange** (Sheet Metal) | An open sketch of lines (an L, a U, a Z: lines or an open polyline, end to end), and the sheet's thickness, its inside bend radius, its K-factor (where the neutral axis lies, 0 to 1; 0.44 suits most steel), its width along the sketch's normal, and which side of the lines the material is on. Each corner becomes a bend. The lines are one surface of the sheet: the outside of a bend that turns toward the material. |
| **Fillet** (**Ctrl+Shift+F**) | The radius, and the edges. The radius may change along them (see *A fillet whose radius changes* below). |
| **Chamfer** (**Ctrl+Shift+C**) | The distance, and the edges. |
| **Shell** (**Ctrl+Shift+H**) | The wall thickness, and the faces to leave open: one or more (a closed hollow is not made yet). |
| **Draft** | The pull direction, the neutral plane, and the angle. |
| **Linear Pattern** | The direction, the spacing and the number of instances, and the features to repeat (none repeats the whole part). A second direction, with its own spacing and number, repeats each row along it, for a grid: a plate of holes is one hole and one pattern. One instance along it is none. |
| **Circular Pattern** | The axis, the number of instances, and the angle they span. A full turn spaces them evenly. |
| **Mirror** | The plane (YZ, ZX, XY, or a flat face), and the features to mirror (none mirrors the whole part). |
| **Union, Subtract, Intersect** | No form: they combine the part's bodies (made with Result: New body). Subtract cuts every later body from the first. |

**Flat Pattern** (Sheet Metal) writes the base flange unfolded as a DXF at
full size for cutting: the blank's outline, and a dash-dot line across it at
each bend with its direction and angle ("UP 90°"). It is also File ▸ Export ▸
Flat Pattern (DXF). The blank is the flange's own: holes and cuts made
after it are not in it yet.

### A fillet whose radius changes

Tick **The radius changes along the edges** in the Fillet form. A table then
lists each edge you chose, with the radius where it starts and where it ends,
and the coordinates of both.

- A radius you have not typed is the one at the top of the form. So an edge that
  needs no change needs no typing, and each edge can have a radius of its own.
- **+** adds a radius on the way. Its place is the part of the edge's length
  before it: 0.5 is half-way. **−** takes it away again.
- From one place to the next the radius changes evenly.
- An edge that closes on itself, such as a rim, has one radius where it starts
  and ends.
- Edges that run smoothly on from one you chose are rounded too, with the radius
  it ends with there.

Double-click the fillet in the Feature Tree to change any of the radii and
places. The radius cannot change at a corner where three or more rounded edges
meet; the fillet then says which edge it is.

### A loft to a point

A loft can come together at a point past its first or its last sketch: a spire, a
pencil's tip, a nose cone, a cap with a round end. In the Loft form, set
**Starts** or **Ends** to one of these:

- **At a sharp point**: straight to it, as a cone or a pyramid goes. In a smooth
  loft through two or more sketches, the sides curve on to the point as they do
  through a section.
- **At a rounded point**: round to it, as a dome does. Over a circle, a point as
  high as the radius makes half a ball. After other sections the sides run into
  the dome without an edge, if the loft is smooth.

Three sizes then say where the point is:

- **Height** is how far past the sketch it is, the way the loft goes. Below 0 it
  goes back into the loft, which makes a hollow, like the dimple under a bottle.
  Through a single sketch, the end is on the side the sketch faces and the start
  is behind it.
- **Aside, x** and **y** move it along the sketch's axes from over the middle of
  the outline. Leave both at 0 to have it over the middle.

To put a point on a loft you already have, or take it off, double-click the loft
in the Feature Tree. Guide curves, if there are any, have to go through the point
too, and then they say how the sides come to it.

Shell can hollow a cone, a pyramid and a rounded end. It cannot hollow curved
sides that come to a sharp point yet: round the point, or make the shell first
and join the tip to it. Nor can it hollow a dome over an L or a channel, whose
arms become too thin for a wall on the way up.

### A loft along guide curves

A loft goes from section to section by itself. To say where its sides are to be
in between, draw them: a **guide** is a curve that a side goes along, such as
the outline of a bottle seen from the front, or the edge of a hull.

1. Make the sections, each a closed outline on a plane of its own.
2. On a plane that crosses them all, sketch the guide: an arc, a spline, or lines
   and arcs that run smoothly into one another. It has to touch the outline of
   every section, and may go on past the first and the last. **Project Edges**
   and the snaps help to put its ends on them.
3. **Model ▸ Loft...**, check the sections, and check the sketch under **Along
   guide curves**.

A sketch may hold several guides that do not touch, so the left and right side of
a vase can be one sketch.

- **One** guide takes the outline along with it, at the size it has.
- **Two** also turn it and make it larger or smaller: a circle between them
  stays a circle.
- **Three or more** stretch it too, so a circle becomes an oval where they say
  so.
- Guides also say what goes with what: the places where one touches the sections
  are joined to one another.

A guide may turn a corner only at a section, in a loft that is straight between
its sections. If a guide misses a section, turns back or meets another, the loft
says which guide and where. Change a guide's sketch, and the loft follows.

**Model ▸ Datum** adds reference geometry: a plane (from a face or a
principal plane, offset and turned), an axis or a point. Datums are drawn
dashed in orange, and sketches and mates can use them.

## The Feature Tree

- The Status column says OK, Suppressed or Rolled back. A feature that
  failed is shown in red, with the reason in its tooltip.
- **Double-click** a feature (or **Edit...** in its right-click menu) to
  change any of its values. A direction can be set from a face or edge
  clicked in the view.
- **Right-click** to Suppress or Unsuppress a feature, Roll Back to Here
  (build the part only up to it), Roll Forward to the End, or Delete.
- **Drag** a feature to move it in the order.
- Every change is one step of **Undo**.

A part that takes a while to build is built in the background: you can keep
working, and the status bar shows its progress with a **Cancel** button.

## Measuring

**Model ▸ Mass Properties...** (**Ctrl+Shift+M**) shows the part's volume,
surface area, centre of mass, and, for a material you choose (steel,
aluminium, titanium, ABS), its mass and moments of inertia.

**View ▸ Section Plane...** cuts the view across X, Y or Z at a position,
keeping one side; **View ▸ No Section** removes it.
