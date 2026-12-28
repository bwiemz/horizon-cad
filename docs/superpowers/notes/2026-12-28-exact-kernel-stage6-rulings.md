# Exact kernel, stage 6: the builder's rulings

These are the decisions taken on the owner's behalf while stage 6, exact fillets, chamfers, shells and drafts, was built, each with its cost if wrong. The plan is `docs/superpowers/plans/2026-12-24-exact-kernel-stage6-blends.md`, approved with its four choices: a blend goes round smooth corners; what the exact blend refuses fails its feature; older parts are rebuilt exactly, and lose a reference sooner than move it; a radius that changes has no dialog yet. Its other seven decisions stand as written there and are not repeated.

Stage 6 was built in three parts: #260 (Tasks 1–10, blends as a library), #261 (Tasks 11–14, the switch for fillets and chamfers) and the last (Tasks 15–18, shells and drafts). The plan's "As built" notes tell what was done and what was found. This file has only what was decided.

## Rulings 1–6, blends (Tasks 1–14)

- Ruling 1 (Task 2): a torus whose tube reaches its axis is one of its two parts, and the sign of its ring radius says which — cost if wrong: a file read by another reader of this format takes a lemon for an apple. No other reads it, and STEP has a form of its own for the two.
- Ruling 2 (Task 10): a refusal names a size that has been made and checked, within a hundredth of the largest, and stops looking once it has cost some three seconds of work, counted in steps and not by the clock — cost if wrong: the size said is smaller than need be, or none is said.
- Ruling 3 (Task 10): blends are held to what a rolled ball leaves, place by place, and not to OpenCASCADE where the two differ — cost if wrong: a volume that differs from OpenCASCADE's is ours to explain. Each that did was, by a count that uses neither.
- Ruling 4 (Task 12): a face is cut into 32,768 facets at most for a fillet's chord tolerance — cost if wrong: a finer one is asked for and not given, in the facets alone. The shape is exact.
- Ruling 5 (Task 13): STEP files are twice as long, with the course of each edge on its faces in them — cost if wrong: larger files. Without, OpenCASCADE put edges up to 0.075 mm off their faces.
- Ruling 6 (Task 13): a numbered piece in an older file waits while a feature that numbered it is suppressed or gone, and is said to be lost then, and is never guessed at — cost if wrong: a reference has to be picked again.

## Rulings 7–12, shells and drafts (Tasks 15–17)

- Ruling 7 (Task 15): a shell or a draft keeps the part's topology but for faces that go with all of their room. What would have faces meet that were no neighbours is refused — cost if wrong: two in nine of the random shells that would leave a hollow are refused, and three in ten of the drafts. Nothing is made that is not checked.
- Ruling 8 (Task 15): an open face stays where it is, and the wall ends flush with it. The older shell cut on through it by the wall's thickness — cost if wrong: an old part whose opening stood beside another wall changes its volume, and says so when it is opened.
- Ruling 9 (Task 16): a draft's angle is added to the lean a side has, and a hole gets narrower where the part gets wider, as the draft on facets had it. OpenCASCADE measures from upright, with the other sign — cost if wrong: a part drafted twice leans by both.
- Ruling 10 (Task 16): a fillet along a leaning side is made again with its radius; a chamfer's face stays where it is — cost if wrong: a round may come in other pieces than before, and what was on one of them is reported.
- Ruling 11 (Task 17): shells and drafts are format 35 and not 34. Files of format 34 with either were saved with names from facets — cost if wrong: one more format number.
- Ruling 12 (Task 17): two pieces of a body that a draft or a fillet makes run into one another are refused, not joined up — cost if wrong: such a part has to have the gap wider. Joined up, a slit would close with nothing said.

## Rulings 13–20, the stage gate (Task 18)

- Ruling 13: the bracket sample at 32 facets to the turn is rebuilt in 8.7 ms, where 8.4 was asked and the kernel on facets took 8.37 — cost if wrong: a third of a millisecond a rebuild. It is exact throughout now, and at 256 facets takes less than half of what it did.
- Ruling 14: a name is for one edge or face, and not for the copies a pattern or a mirror made of it, in the same body or in others. Facets took the copies too — cost if wrong: to round every copy, each has to be chosen, or the fillet put before the pattern. Older parts keep what they had: their features name the copies when the file is opened.
- Ruling 15: no wall may be thinner than was asked, but where it ends on what an open face goes on as. A lip lower than the wall is thick, beside an open face, is refused for that — cost if wrong: a shell that others make with a thin place is refused here, and says by how much.
- Ruling 16: an open face that would stay shut, its opening too narrow for the walls round it, is refused. OpenCASCADE gives a hollow nobody can see — cost if wrong: such a part has to be cut in two steps.
- Ruling 17: a flat face held as a B-spline is taken for the plane it is, in shells and drafts — cost if wrong: its parameters change, which nothing keeps.
- Ruling 18: an upright round between two leaning sides leans with them, as a cone. Where it has no room as one, beside other rounds, it is made again with the radius it has — cost if wrong: which of the two a part gets depends on its size, and a small change can turn the one into the other.
- Ruling 19: a corner that comes apart is divided as a stack of outlines is, each moved by its height times the angle — cost if wrong: none found. It is what the faceted draft did, and does not depend on which hand the part is of.
- Ruling 20: two bodies of one part may overlap after a draft or a fillet, as they may when they are made, and each counts whole in the part's volume — cost if wrong: a volume that is counted twice until they are combined.
