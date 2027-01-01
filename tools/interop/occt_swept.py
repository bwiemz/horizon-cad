#!/usr/bin/env python3
"""Compare Horizon CAD's exact lofts and sweeps with OpenCASCADE's.

    occt_swept.py <work dir> [--jobs n] [--out occt.json] [--kept occt.json]

hz_boolean_cases wrote the catalogue of lofts and sweeps to <work dir>: what
is drawn of each, its volume worked out by formula, and what Horizon CAD makes
of it. This (it needs OpenCASCADE's Python binding, OCP: `pip install
cadquery-ocp`) makes the same of the drawings with OpenCASCADE, and compares,
as occt_blends.py does:

- "theirs": the volume of what OpenCASCADE makes with the formula's, to a
  millionth of it, and that it is valid;
- "ours": Horizon CAD's volume with the formula's;
- "area": its area with that of what OpenCASCADE makes;
- "on": that all that is drawn of its sections, but the inner ones of a
  sweep, and of the guides of the catalogue's lofts that have any, is on the
  solid in Horizon CAD's file, and the points that a loft starts and ends at;
- "result": that file read by OpenCASCADE, with the volume, area and solids
  Horizon CAD found;
- "valid": that OpenCASCADE finds that file's solids valid.

OpenCASCADE is asked for the same shape where it has one: a loft straight from
section to section, each with the same curves round it, and a sweep whose
profile is square to its path, each outline of it by itself. Its smooth loft is
another surface through the same sections; it divides a section with fewer
corners elsewhere, and runs through an arc otherwise than through the line it
goes to; it carries a profile at a slant along at that slant; and it has no
loft along guides, nor one that comes round to a point, as a dome does.

Each is made in a process of its own, as occt_shells.py does and says why.

After the catalogue come random ones, whose volumes are by formula too, but for
lofts along guides, and smooth ones that come round to a point, which are read
as Horizon CAD finds them. What
OpenCASCADE makes of those is counted, and fails only where fewer than a third
of them are the same in both.

The differences in KNOWN, by case and which of the above, are reported with
why and not failed, and fail once they are gone. Exits 1 on any other, or a
refusal by Horizon CAD.

--out writes what OpenCASCADE found; --kept takes that in place of reading
with it: the same comparison on a machine without OCP.
"""

# OCP is installed in CI's STEP interop job alone, and imported only where OpenCASCADE works:
# elsewhere its imports cannot be resolved, by design.
# pyright: reportMissingImports=false

from __future__ import annotations

import argparse
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from typing import Any

from occt_blends import counted, reads_otherwise
from occt_booleans import TOLERANCE, Reading, explore, measure, read
from occt_shells import apart, check

NOTHING = (
    "OpenCASCADE's solid of a mitre between a round side and one that is bent has nothing in it: it "
    "says that it makes a mitre only where the two sides cross in a plane"
)
CROSSES = "OpenCASCADE's solid of a mitre between two bent round sides is not valid"
AREA = (
    "OpenCASCADE's integral of the area of a fitted side is off by a millionth: by Gauss's rule on "
    "the drawing's own formula it is what Horizon CAD measures, to ten digits"
)
KNOWN: dict[str, dict[str, str]] = {
    "a rod into an arc that bends back": {"theirs": NOTHING},
    "a rod into an arc that bends on": {"theirs": NOTHING},
    "a pipe into an arc": {"theirs": NOTHING},
    "a rod from an arc to an arc": {"theirs": NOTHING},
    "a rod round a D": {"theirs": CROSSES},
    "a rod from a spline to a spline": {"theirs": NOTHING},
    "random-loft-136": {"result": AREA},
    "random-loft-150": {"result": AREA},
}

# How far from the solid a place that is drawn may be, for the size of what is drawn.
NEAR = 1e-6
# At how many places of each curve that is looked at.
PLACES = 7


def asked_for(swept: dict[str, Any]) -> bool:
    """Whether what OpenCASCADE makes of @swept's drawing is to be the same."""
    if swept["kind"] == "guided":
        return False
    if swept["kind"] == "sweep":
        return not swept["slanted"]
    if any(swept[end]["rounded"] for end in ("start", "end") if end in swept):
        return False
    # The kinds of the curves round each section: "arc", "circle" or "line" comes first of their keys.
    kinds = [[min(curve) for curve in section["outlines"][0]] for section in swept["sections"]]
    return not swept["smooth"] and all(each == kinds[0] for each in kinds)


def edge_of(entity: dict[str, Any], plane: Any) -> Any:
    """What @entity draws on the plane of the axes @plane."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCP.collections import Array1_double, Array1_gp_Pnt, Array1_int
    from OCP.Geom import Geom_BSplineCurve
    from OCP.gp import gp_Ax2, gp_Circ, gp_Pnt, gp_Vec

    across, up = gp_Vec(plane.XDirection()), gp_Vec(plane.YDirection())

    def at(point: list[float]) -> Any:
        return gp_Pnt(plane.Location().XYZ()).Translated(
            across.Multiplied(point[0]).Added(up.Multiplied(point[1]))
        )

    if "line" in entity:
        return BRepBuilderAPI_MakeEdge(*(at(point) for point in entity["line"])).Edge()
    if "circle" in entity or "arc" in entity:
        middle = at(entity.get("circle") or entity["arc"])
        round_it = gp_Circ(gp_Ax2(middle, plane.Direction(), plane.XDirection()), entity["radius"])
        ends = (entity["from"], entity["to"]) if "arc" in entity else ()
        return BRepBuilderAPI_MakeEdge(round_it, *ends).Edge()
    # Uniform and cubic, its first and last points no places of its own; a closed one goes on to its
    # first three.
    points = entity["spline"] + (entity["spline"][:3] if entity["closed"] else [])
    poles = Array1_gp_Pnt(1, len(points))
    for i, point in enumerate(points, 1):
        poles.SetValue(i, at(point))
    count = len(points) + 4
    knots, each = Array1_double(1, count), Array1_int(1, count)
    for i in range(1, count + 1):
        knots.SetValue(i, float(i))
        each.SetValue(i, 1)
    curve = Geom_BSplineCurve(poles, knots, each, 3)
    return BRepBuilderAPI_MakeEdge(curve, 4.0, float(len(points) + 1)).Edge()


def edges_of(drawn: dict[str, Any], outline: int) -> list[Any]:
    """The curves of one outline that is drawn, in their order."""
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    plane = gp_Ax2(gp_Pnt(*drawn["origin"]), gp_Dir(*drawn["normal"]), gp_Dir(*drawn["x"]))
    return [edge_of(entity, plane) for entity in drawn["outlines"][outline]]


def wire_of(drawn: dict[str, Any], outline: int) -> Any:
    """That outline in one."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeWire

    maker = BRepBuilderAPI_MakeWire()
    for edge in edges_of(drawn, outline):
        maker.Add(edge)
    return maker.Wire()


def vertex_at(point: list[float]) -> Any:
    """A vertex at @point."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.gp import gp_Pnt

    return BRepBuilderAPI_MakeVertex(gp_Pnt(*point)).Vertex()


def lofted(swept: dict[str, Any]) -> Any:
    """What OpenCASCADE makes of a loft; None where it makes nothing."""
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

    maker = BRepOffsetAPI_ThruSections(True, True, 1e-7)
    if "start" in swept:
        maker.AddVertex(vertex_at(swept["start"]["at"]))
    for section in swept["sections"]:
        maker.AddWire(wire_of(section, 0))
    if "end" in swept:
        maker.AddVertex(vertex_at(swept["end"]["at"]))
    maker.Build()
    return maker.Shape() if maker.IsDone() else None


def carried(swept: dict[str, Any], outline: int) -> Any:
    """What it makes of one outline that is swept: the side of it that is up from the path's plane
    stays up, and corners are mitred."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_TransitionMode
    from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
    from OCP.gp import gp_Dir

    maker = BRepOffsetAPI_MakePipeShell(wire_of(swept["path"], 0))
    maker.SetMode(gp_Dir(*swept["path"]["normal"]))
    maker.SetTransitionMode(BRepBuilderAPI_TransitionMode.BRepBuilderAPI_RightCorner)
    maker.SetTolerance(1e-7, 1e-7, 1e-6)
    maker.Add(wire_of(swept["sections"][0], outline), False, False)
    maker.Build()
    return maker.Shape() if maker.IsDone() and maker.MakeSolid() else None


def their(swept: dict[str, Any]) -> Reading:
    """What OpenCASCADE makes of the drawing of @swept."""
    whole = Reading()
    outlines = len(swept["sections"][0]["outlines"])
    for outline in range(outlines):
        try:
            shape = lofted(swept) if swept["kind"] == "loft" else carried(swept, outline)
            if shape is None:
                return Reading(valid=False, error="it was not made")
            part = measure(shape)
        except Exception as error:  # OpenCASCADE's have no base of their own in Python
            return Reading(valid=False, error=f"it failed: {error}".split("\n")[0])
        if part.volume < 0.0:  # its faces look in
            part.volume = -part.volume
        if outline > 0 and swept.get("holed"):
            whole.volume -= part.volume
        else:
            whole.volume += part.volume
            whole.solids += part.solids
        whole.area += part.area
        whole.area_off += part.area_off
        whole.volume_off += part.volume_off
        whole.valid = whole.valid and part.valid
    return whole


def off_the_solid(swept: dict[str, Any], shape: Any) -> float:
    """How far what is drawn of @swept's sections and guides, and the points that it starts and ends
    at, are from the outside of @shape, where most."""
    from OCP.BRep import BRep_Builder
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS_Compound

    # Its faces: a place in the solid is no way from that.
    faces = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(faces)
    for face in explore(shape, TopAbs_FACE):
        builder.Add(faces, face)
    most = 0.0
    for end in ("start", "end"):
        if end in swept:
            vertex = vertex_at(swept[end]["at"])
            most = max(most, BRepExtrema_DistShapeShape(vertex, faces).Value())
    for each in [*swept["sections"], *swept.get("guides", [])]:
        for outline in range(len(each["outlines"])):
            for edge in edges_of(each, outline):
                curve = BRepAdaptor_Curve(edge)
                first, last = curve.FirstParameter(), curve.LastParameter()
                for i in range(PLACES):
                    place = curve.Value(first + (last - first) * i / PLACES)
                    vertex = BRepBuilderAPI_MakeVertex(place).Vertex()
                    most = max(most, BRepExtrema_DistShapeShape(vertex, faces).Value())
    return most


def of_swept(work: Path, swept: dict[str, Any]) -> dict[str, Any]:
    """OpenCASCADE's own of @swept, and its reading of Horizon CAD's."""
    out: dict[str, Any] = {}
    if asked_for(swept):
        out["theirs"] = asdict(apart(their, swept))
    if swept["result"]["outcome"] == "made":
        shape = read(work / swept["result"]["file"])
        out["ours"] = asdict(
            Reading(valid=False, error="not read") if shape is None else measure(shape)
        )
        if shape is not None and not swept.get("slanted"):
            out["off"] = off_the_solid(swept, shape)
    return out


def differences(swept: dict[str, Any], found: dict[str, Any]) -> list[tuple[str, str]]:
    """Where @found, OpenCASCADE's of @swept, is not the formula's or Horizon CAD's: which of the
    comparisons, and what it says."""
    volume = swept["after"]
    least = TOLERANCE * volume
    ours = swept["result"]
    off: list[tuple[str, str]] = []
    if ours["outcome"] != "made":
        off.append(("refused", f"refused: {ours.get('reason', ours['outcome'])}"))
    if "theirs" in found and not swept.get("random"):
        theirs = Reading(**found["theirs"])
        if theirs.error:
            off.append(("theirs", theirs.error))
        else:
            if abs(theirs.volume - volume) > least:
                off.append(("theirs", f"volume {theirs.volume:.12g}, not {volume:.12g}"))
            elif not swept.get("holed") and ours["outcome"] == "made":
                small = TOLERANCE * ours["area"] + theirs.area_off
                if abs(theirs.area - ours["area"]) > small:
                    off.append(("area", f"{ours['area']:.12g}, not {theirs.area:.12g}"))
            if not theirs.valid:
                off.append(("theirs", "not valid"))
    if ours["outcome"] != "made":
        return off
    if abs(ours["volume"] - volume) > least:
        off.append(("ours", f"volume {ours['volume']:.12g}, not {volume:.12g}"))
    if found.get("off", 0.0) > NEAR * volume ** (1 / 3):
        off.append(("on", f"what is drawn is {found['off']:.3g} off it"))
    return [*off, *reads_otherwise({**swept, "before": volume}, found)]


def counts(swept: dict[str, Any], found: dict[str, Any]) -> str | None:
    """What came of the random @swept in OpenCASCADE; None where it was not asked."""
    if "theirs" not in found:
        return None
    return counted({**swept, "before": swept["after"]}, Reading(**found["theirs"]))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("work", type=Path)
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--kept", type=Path)
    args = parser.parse_args()
    swept = json.loads((args.work / "swept.json").read_text())["swept"]
    if args.kept:
        found = json.loads(args.kept.read_text())
    else:
        with ProcessPoolExecutor(args.jobs) as pool:
            all_found = pool.map(of_swept, [args.work] * len(swept), swept)
            found = {each["name"]: one for each, one in zip(swept, all_found)}
    if args.out:
        args.out.write_text(json.dumps(found, indent=1) + "\n")
    return 1 if check(swept, found, KNOWN, "lofts and sweeps", differences, counts) else 0


if __name__ == "__main__":
    sys.exit(main())
